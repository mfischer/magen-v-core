// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Formal verification harness for ratified RISC-V IOPMP v1.0 (rv_iopmp).
// Uses a full independent shadow reference model (zero hierarchical probes)
// verifying APB4 register offsets, WID-0-only config protection, W1SS enable,
// sticky locks, RRID->MD->Entry lookup (TOR/NA4/NAPOT), partial hits,
// outbound WID tagging, 2-cycle AHB5 ERROR vs RAZ/WI, and IRQ semantics.

module fv_rv_iopmp (
  input logic                clk,
  input logic                rst,
  input ahb5_pkg::ahb5_m2s_t in_ahb_m2s_i,
  input ahb5_pkg::ahb5_s2m_t out_ahb_s2m_i,
  input ahb5_pkg::apb_m2s_t  apb_m2s_i
);

  import ahb5_pkg::AHB_IDLE;
  import ahb5_pkg::AHB_RESP_ERROR;
  import ahb5_pkg::AHB_RESP_OKAY;
  import ahb5_pkg::ahb5_is_active;

  localparam int unsigned NUM_RRIDS   = 2;
  localparam int unsigned NUM_MDS     = 2;
  localparam int unsigned NUM_ENTRIES = 4;

  ahb5_pkg::ahb5_s2m_t in_ahb_s2m_o;
  ahb5_pkg::ahb5_m2s_t out_ahb_m2s_o;
  ahb5_pkg::apb_s2m_t  apb_s2m_o;
  logic                iopmp_irq_o;
  logic                fi_fsm_err_o;

  rv_iopmp #(
    .NUM_RRIDS    (NUM_RRIDS),
    .NUM_MDS      (NUM_MDS),
    .NUM_ENTRIES  (NUM_ENTRIES),
    .FI_HARDEN_EN (1'b0)
  ) u_dut (
    .clk           (clk),
    .rst           (rst),
    .in_ahb_m2s_i  (in_ahb_m2s_i),
    .in_ahb_s2m_o  (in_ahb_s2m_o),
    .out_ahb_m2s_o (out_ahb_m2s_o),
    .out_ahb_s2m_i (out_ahb_s2m_i),
    .apb_m2s_i     (apb_m2s_i),
    .apb_s2m_o     (apb_s2m_o),
    .iopmp_irq_o   (iopmp_irq_o),
    .fi_fsm_err_o  (fi_fsm_err_o)
  );

  logic f_past_valid;
  initial f_past_valid = 1'b0;
  always_ff @(posedge clk) f_past_valid <= 1'b1;

  always_comb begin
    assume (rst == !f_past_valid);
  end

  // Shadow architectural state
  localparam logic [1:0] S_PASS = 2'd0;
  localparam logic [1:0] S_ERR1 = 2'd1;
  localparam logic [1:0] S_ERR2 = 2'd2;
  localparam logic [1:0] S_RAZ  = 2'd3;

  logic [1:0]       ref_st_q;
  logic [NUM_MDS:0] ref_mdlck_q;
  logic             ref_en_q;
  logic             ref_ecfg_l_q;
  logic             ref_ecfg_ie_q;
  logic             ref_ecfg_rs_q;
  logic             ref_ev_q;
  logic [1:0]       ref_ttype_q;
  logic [3:0]       ref_etype_q;
  logic [29:0]      ref_eaddr_q;
  logic [15:0]      ref_eent_q;
  logic [15:0]      ref_errid_q;
  logic [15:0]      ref_mdcfg_q  [0:NUM_MDS-1];
  logic             ref_srcl_q   [0:NUM_RRIDS-1];
  logic [NUM_MDS-1:0] ref_srcmd_q [0:NUM_RRIDS-1];
  logic             ref_srcwid_q [0:NUM_RRIDS-1];
  logic [29:0]      ref_ea_q     [0:NUM_ENTRIES-1];
  logic [7:0]       ref_ec_q     [0:NUM_ENTRIES-1];

  function automatic logic ref_ent_locked(
    input logic [15:0] idx,
    input logic [NUM_MDS:0] mdlck,
    input logic [15:0] mdcfg [0:NUM_MDS-1]
  );
    logic lk;
    logic [15:0] lo;
    lk = mdlck[0];
    for (int m = 0; m < NUM_MDS; m++) begin
      lo = (m == 0) ? 16'd0 : mdcfg[m - 1];
      if ((idx >= lo) && (idx < mdcfg[m]) && mdlck[m + 1]) begin
        lk = 1'b1;
      end
    end
    return lk;
  endfunction

  function automatic logic [1:0] ref_match(
    input logic [31:0] s_addr,
    input logic [31:0] e_addr,
    input logic [29:0] ent_a,
    input logic [29:0] prev_a,
    input logic [1:0]  amode
  );
    logic [31:0] lo;
    logic [31:0] hi;
    logic [31:0] mask;
    logic [31:0] base;
    logic        si;
    logic        ei;
    logic        z;
    lo   = 32'd0;
    hi   = 32'd0;
    mask = 32'hFFFF_FFF8;
    base = 32'd0;
    si   = 1'b0;
    ei   = 1'b0;
    z    = 1'b0;
    case (amode)
      2'b00: return 2'b00;
      2'b01: begin
        lo = {prev_a, 2'b00};
        hi = {ent_a, 2'b00};
        if (hi <= lo) return 2'b00;
        si = (s_addr >= lo) && (s_addr < hi);
        ei = (e_addr >= lo) && (e_addr < hi);
      end
      2'b10: begin
        lo = {ent_a, 2'b00};
        hi = {ent_a, 2'b00} + 32'd3;
        si = (s_addr >= lo) && (s_addr <= hi);
        ei = (e_addr >= lo) && (e_addr <= hi);
      end
      default: begin
        for (int b = 0; b < 30; b++) begin
          if (!z) begin
            if (ent_a[b]) mask = mask << 1;
            else z = 1'b1;
          end
        end
        base = {ent_a, 2'b00} & mask;
        si   = ((s_addr & mask) == base);
        ei   = ((e_addr & mask) == base);
      end
    endcase
    if (si && ei) return 2'b10;
    if (si || ei) return 2'b01;
    return 2'b00;
  endfunction

  // Evaluate incoming transaction against shadow model
  logic        apb_acc;
  logic        apb_w0;
  logic        apb_wr;
  logic [13:0] apb_off;
  logic [31:0] exp_prdata;

  assign apb_acc = apb_m2s_i.psel && apb_m2s_i.penable;
  assign apb_w0  = (apb_m2s_i.pprot[1] == 1'b0);
  assign apb_wr  = apb_acc && apb_m2s_i.pwrite && apb_w0;
  assign apb_off = {apb_m2s_i.paddr[13:2], 2'b00};

  always_comb begin
    exp_prdata = 32'd0;
    if (apb_w0) begin
      case (apb_off)
        14'h0000: exp_prdata = 32'h0000_0100;
        14'h0004: exp_prdata = 32'h0000_4D56;
        14'h0008: exp_prdata = {ref_en_q, 1'b0, NUM_MDS[5:0], 24'h00_0001};
        14'h000C: exp_prdata = {NUM_ENTRIES[15:0], NUM_RRIDS[15:0]};
        14'h0010: exp_prdata = {NUM_ENTRIES[15:0], 16'h0000};
        14'h0014: exp_prdata = 32'h0000_2000;
        14'h0040: exp_prdata = {{(31 - NUM_MDS){1'b0}}, ref_mdlck_q};
        14'h0044: exp_prdata = 32'h0000_0000;
        14'h0060: exp_prdata = {29'd0, ref_ecfg_rs_q, ref_ecfg_ie_q, ref_ecfg_l_q};
        14'h0064: exp_prdata = {24'd0, ref_etype_q, 1'b0, ref_ttype_q, ref_ev_q};
        14'h0068: exp_prdata = {2'b00, ref_eaddr_q};
        14'h006C: exp_prdata = 32'h0000_0000;
        14'h0070: exp_prdata = {ref_eent_q, ref_errid_q};
        default: begin
          for (int m = 0; m < NUM_MDS; m++) begin
            if (apb_off == (14'h0800 + (m[13:0] << 2))) begin
              exp_prdata = {16'd0, ref_mdcfg_q[m]};
            end
          end
          for (int r = 0; r < NUM_RRIDS; r++) begin
            if (apb_off == (14'h1000 + (r[13:0] << 5))) begin
              exp_prdata = {
                ref_srcwid_q[r],
                {(30 - NUM_MDS){1'b0}},
                ref_srcmd_q[r],
                ref_srcl_q[r]
              };
            end
          end
          for (int i = 0; i < NUM_ENTRIES; i++) begin
            if (apb_off == (14'h2000 + (i[13:0] << 4))) begin
              exp_prdata = {2'b00, ref_ea_q[i]};
            end else if (apb_off == (14'h2008 + (i[13:0] << 4))) begin
              exp_prdata = {24'd0, ref_ec_q[i]};
            end
          end
        end
      endcase
    end
  end

  logic        ahb_req;
  logic        ahb_wr;
  logic        ahb_ex;
  logic [1:0]  ahb_ttype;
  logic [31:0] ahb_end;
  logic        ref_denied;
  logic        ref_out_wid;
  logic [3:0]  ref_etype;
  logic [15:0] ref_hit_e;
  logic        ref_supp;
  logic        ref_evt_deny;
  logic [1:0]  last_mres;
  logic [1:0]  last_amode;

  assign ahb_req   = ahb5_is_active(in_ahb_m2s_i.htrans);
  assign ahb_wr    = in_ahb_m2s_i.hwrite;
  assign ahb_ex    = !in_ahb_m2s_i.hprot[0];
  assign ahb_ttype = ahb_wr ? 2'd2 : (ahb_ex ? 2'd3 : 2'd1);

  always_comb begin
    case (in_ahb_m2s_i.hsize)
      3'b000:  ahb_end = in_ahb_m2s_i.haddr;
      3'b001:  ahb_end = in_ahb_m2s_i.haddr + 32'd1;
      default: ahb_end = in_ahb_m2s_i.haddr + 32'd3;
    endcase
  end

  always_comb begin
    logic        found;
    logic        in_md;
    logic [15:0] lo_i;
    logic [1:0]  mr;
    logic [29:0] pa;
    logic        pok;
    ref_denied  = 1'b0;
    ref_out_wid = in_ahb_m2s_i.hnonsec;
    ref_etype   = 4'd0;
    ref_hit_e   = 16'd0;
    ref_supp    = 1'b0;
    last_mres   = 2'b00;
    last_amode  = 2'b00;
    found       = 1'b0;
    in_md       = 1'b0;
    lo_i        = 16'd0;
    mr          = 2'b00;
    pa          = 30'd0;
    pok         = 1'b0;

    if (ref_en_q) begin
      if ({28'd0, in_ahb_m2s_i.hmaster} >= NUM_RRIDS) begin
        ref_denied = 1'b1;
        ref_etype  = 4'd6;
      end else begin
        ref_out_wid = ref_srcwid_q[in_ahb_m2s_i.hmaster[0]];
        for (int i = 0; i < NUM_ENTRIES; i++) begin
          if (!found) begin
            in_md = 1'b0;
            for (int m = 0; m < NUM_MDS; m++) begin
              lo_i = (m == 0) ? 16'd0 : ref_mdcfg_q[m - 1];
              if ((i[15:0] >= lo_i) && (i[15:0] < ref_mdcfg_q[m]) &&
                  ref_srcmd_q[in_ahb_m2s_i.hmaster[0]][m]) begin
                in_md = 1'b1;
              end
            end
            if (in_md) begin
              pa = (i == 0) ? 30'd0 : ref_ea_q[i - 1];
              mr = ref_match(in_ahb_m2s_i.haddr, ahb_end, ref_ea_q[i], pa, ref_ec_q[i][4:3]);
              if (mr == 2'b01) begin
                found      = 1'b1;
                last_mres  = 2'b01;
                last_amode = ref_ec_q[i][4:3];
                ref_denied = 1'b1;
                ref_etype  = 4'd4;
                ref_hit_e  = i[15:0];
                ref_supp   = ahb_wr ? ref_ec_q[i][6] : (ahb_ex ? ref_ec_q[i][7] : ref_ec_q[i][5]);
              end else if (mr == 2'b10) begin
                found      = 1'b1;
                last_mres  = 2'b10;
                last_amode = ref_ec_q[i][4:3];
                ref_hit_e  = i[15:0];
                pok       = ahb_wr ? ref_ec_q[i][1] : (ahb_ex ? ref_ec_q[i][2] : ref_ec_q[i][0]);
                if (!pok) begin
                  ref_denied = 1'b1;
                  ref_etype  = ahb_wr ? 4'd2 : (ahb_ex ? 4'd3 : 4'd1);
                  ref_supp   = ahb_wr ? ref_ec_q[i][6] :
                               (ahb_ex ? ref_ec_q[i][7] : ref_ec_q[i][5]);
                end
              end
            end
          end
        end
        if (!found) begin
          ref_denied = 1'b1;
          ref_etype  = 4'd5;
        end
      end
    end
  end

  assign ref_evt_deny = ((ref_st_q == S_PASS) || (ref_st_q == S_RAZ)) &&
                        out_ahb_s2m_i.hready && ahb_req && ref_denied;

  always_ff @(posedge clk) begin
    if (rst) begin
      ref_st_q      <= S_PASS;
      ref_mdlck_q   <= '0;
      ref_en_q      <= 1'b0;
      ref_ecfg_l_q  <= 1'b0;
      ref_ecfg_ie_q <= 1'b0;
      ref_ecfg_rs_q <= 1'b0;
      ref_ev_q      <= 1'b0;
      ref_ttype_q   <= 2'd0;
      ref_etype_q   <= 4'd0;
      ref_eaddr_q   <= 30'd0;
      ref_eent_q    <= 16'd0;
      ref_errid_q   <= 16'd0;
      for (int m = 0; m < NUM_MDS; m++) ref_mdcfg_q[m] <= 16'd0;
      for (int r = 0; r < NUM_RRIDS; r++) begin
        ref_srcl_q[r]   <= 1'b0;
        ref_srcmd_q[r]  <= '0;
        ref_srcwid_q[r] <= 1'b0;
      end
      for (int i = 0; i < NUM_ENTRIES; i++) begin
        ref_ea_q[i] <= 30'd0;
        ref_ec_q[i] <= 8'd0;
      end
    end else begin
      case (ref_st_q)
        S_PASS: if (ref_evt_deny) ref_st_q <= ref_ecfg_rs_q ? S_RAZ : S_ERR1;
        S_ERR1: ref_st_q <= S_ERR2;
        S_ERR2: ref_st_q <= S_PASS;
        S_RAZ: begin
          if (ref_evt_deny) ref_st_q <= ref_ecfg_rs_q ? S_RAZ : S_ERR1;
          else if (out_ahb_s2m_i.hready) ref_st_q <= S_PASS;
        end
        default: ref_st_q <= S_PASS;
      endcase

      if (ref_evt_deny && (!ref_ev_q) && (!ref_supp)) begin
        ref_ev_q    <= 1'b1;
        ref_ttype_q <= ahb_ttype;
        ref_etype_q <= ref_etype;
        ref_eaddr_q <= in_ahb_m2s_i.haddr[31:2];
        ref_eent_q  <= ref_hit_e;
        ref_errid_q <= {12'd0, in_ahb_m2s_i.hmaster};
      end

      if (apb_wr) begin
        case (apb_off)
          14'h0008: ref_en_q <= ref_en_q | apb_m2s_i.pwdata[31];
          14'h0040: if (!ref_mdlck_q[0]) ref_mdlck_q <= ref_mdlck_q | apb_m2s_i.pwdata[NUM_MDS:0];
          14'h0060: if (!ref_ecfg_l_q) begin
            ref_ecfg_l_q  <= apb_m2s_i.pwdata[0];
            ref_ecfg_ie_q <= apb_m2s_i.pwdata[1];
            ref_ecfg_rs_q <= apb_m2s_i.pwdata[2];
          end
          14'h0064: if (apb_m2s_i.pwdata[0]) ref_ev_q <= 1'b0;
          default: begin
            for (int m = 0; m < NUM_MDS; m++) begin
              if ((apb_off == (14'h0800 + (m[13:0] << 2))) &&
                  (!ref_mdlck_q[0]) && (!ref_mdlck_q[m + 1])) begin
                ref_mdcfg_q[m] <= apb_m2s_i.pwdata[15:0];
              end
            end
            for (int r = 0; r < NUM_RRIDS; r++) begin
              if ((apb_off == (14'h1000 + (r[13:0] << 5))) && (!ref_srcl_q[r])) begin
                ref_srcl_q[r]   <= apb_m2s_i.pwdata[0];
                ref_srcmd_q[r]  <= apb_m2s_i.pwdata[NUM_MDS:1];
                ref_srcwid_q[r] <= apb_m2s_i.pwdata[31];
              end
            end
            for (int i = 0; i < NUM_ENTRIES; i++) begin
              if (!ref_ent_locked(i[15:0], ref_mdlck_q, ref_mdcfg_q)) begin
                if (apb_off == (14'h2000 + (i[13:0] << 4))) begin
                  ref_ea_q[i] <= apb_m2s_i.pwdata[29:0];
                end else if (apb_off == (14'h2008 + (i[13:0] << 4))) begin
                  ref_ec_q[i] <= apb_m2s_i.pwdata[7:0];
                end
              end
            end
          end
        endcase
      end
    end
  end

`ifndef FV_MODE_COVER
  // Inductive invariant linking DUT state to shadow model
  always_comb begin
    if (!rst) begin
      assert (apb_s2m_o.pready  == 1'b1);
      assert (apb_s2m_o.pslverr == (apb_acc && !apb_w0));
      assert (apb_s2m_o.prdata  == exp_prdata);
      assert (iopmp_irq_o       == (ref_ev_q && ref_ecfg_ie_q));
      assert (fi_fsm_err_o      == 1'b0);

      if (ref_st_q == S_PASS) begin
        assert (in_ahb_s2m_o == out_ahb_s2m_i);
        assert (out_ahb_m2s_o.hnonsec == ref_out_wid);
        if (ahb_req && ref_denied) begin
          assert (out_ahb_m2s_o.htrans == AHB_IDLE);
        end else begin
          assert (out_ahb_m2s_o.htrans == in_ahb_m2s_i.htrans);
        end
      end else if (ref_st_q == S_ERR1) begin
        assert (out_ahb_m2s_o.htrans == AHB_IDLE);
        assert (in_ahb_s2m_o.hready == 1'b0);
        assert (in_ahb_s2m_o.hresp  == AHB_RESP_ERROR);
      end else if (ref_st_q == S_ERR2) begin
        assert (out_ahb_m2s_o.htrans == AHB_IDLE);
        assert (in_ahb_s2m_o.hready == 1'b1);
        assert (in_ahb_s2m_o.hresp  == AHB_RESP_ERROR);
      end else begin
        assert (in_ahb_s2m_o.hrdata == 32'd0);
        assert (in_ahb_s2m_o.hready == out_ahb_s2m_i.hready);
        assert (in_ahb_s2m_o.hresp  == AHB_RESP_OKAY);
      end
    end
  end
`else
  always_comb begin
    if (!rst) begin
      // WID-1 APB access rejected
      cover (apb_acc && !apb_w0 && apb_s2m_o.pslverr);
      // Enable set via HWCFG0[31] and outbound WID=1 tagged transfer permitted
      cover (ref_en_q && ahb_req && !ref_denied && (out_ahb_m2s_o.hnonsec == 1'b1));
      // Unknown RRID (etype=6)
      cover (ref_en_q && ref_evt_deny && (ref_etype == 4'd6));
      // Not hit (etype=5)
      cover (ref_en_q && ref_evt_deny && (ref_etype == 4'd5));
      // Partial hit (etype=4)
      cover (ref_en_q && ref_evt_deny && (ref_etype == 4'd4));
      // Illegal write (etype=2)
      cover (ref_en_q && ref_evt_deny && (ref_etype == 4'd2));
      // 2-cycle ERROR response + IRQ asserted
      cover ((ref_st_q == S_ERR2) && iopmp_irq_o);
      // RAZ/WI response
      cover (ref_st_q == S_RAZ);
      // Sticky MDLCK lock active
      cover (ref_mdlck_q[0]);
      // TOR / NA4 / NAPOT full hits
      cover (ref_en_q && ahb_req && !ref_denied && (last_mres == 2'b10) &&
             (last_amode == 2'b01));
      cover (ref_en_q && ahb_req && !ref_denied && (last_mres == 2'b10) &&
             (last_amode == 2'b10));
      cover (ref_en_q && ahb_req && !ref_denied && (last_mres == 2'b10) &&
             (last_amode == 2'b11));
    end
  end
`endif

endmodule
