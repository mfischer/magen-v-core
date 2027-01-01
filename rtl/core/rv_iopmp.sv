// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Standard RISC-V IOPMP v1.0 Checker + Worlds Outbound WID Tagger (AHB5):
//   - Guards non-CPU AHB5 masters (e.g., Debug Module SBA on sba_m2s)
//   - RRID (hmaster) -> MD (MDCFG) -> Prioritized Entry (TOR/NA4/NAPOT)
//   - Full-size span check reporting partial-hit violations (etype = 4)
//   - Per-RRID outbound WID (hnonsec) tagging via SRCMD_EN[r][31]
//   - Sticky locking via MDLCK, HWCFG0.enable (W1SS), SRCMD_EN.l, ERR_CFG.l
//   - Trusted WID-0-only APB4 config slave (0x4009_0000..0x4009_3FFF, 16 KB)
//   - Exact 2-cycle AMBA AHB5 ERROR or RAZ/WI response on denied transfers
//   - Optional Hamming-(8,4) FI-hardened response FSM (FI_HARDEN_EN=1)
//
// SV-2012 subset rules:
//   - Active-high synchronous reset on control/config registers only.
//   - Zero combinational loops (in_ahb_s2m_o.hready depends only on FFs /
//     downstream out_ahb_s2m_i.hready).
//   - No wildcard imports, no wire, no '{...}, no / or %.

module rv_iopmp #(
  parameter int unsigned NUM_RRIDS    = 4,
  parameter int unsigned NUM_MDS      = 4,
  parameter int unsigned NUM_ENTRIES  = 8,
  parameter bit          FI_HARDEN_EN = 1'b0
) (
  input  logic                clk,
  input  logic                rst,

  // Upstream AHB5 Slave Port (from non-CPU master, e.g., rv_dm SBA)
  input  ahb5_pkg::ahb5_m2s_t in_ahb_m2s_i,
  output ahb5_pkg::ahb5_s2m_t in_ahb_s2m_o,

  // Downstream AHB5 Master Port (to AHB5 matrix)
  output ahb5_pkg::ahb5_m2s_t out_ahb_m2s_o,
  input  ahb5_pkg::ahb5_s2m_t out_ahb_s2m_i,

  // APB4 Configuration Slave Port (Trusted WID 0 only: pprot[1] == 0)
  /* verilator lint_off UNUSEDSIGNAL */
  input  ahb5_pkg::apb_m2s_t  apb_m2s_i,
  /* verilator lint_on UNUSEDSIGNAL */
  output ahb5_pkg::apb_s2m_t  apb_s2m_o,

  // Violation Interrupt & FI Hardened FSM Status
  output logic                iopmp_irq_o,
  output logic                fi_fsm_err_o
);

  import ahb5_pkg::AHB_IDLE;
  import ahb5_pkg::AHB_RESP_ERROR;
  import ahb5_pkg::AHB_RESP_OKAY;
  import ahb5_pkg::ahb5_is_active;
  import magen_v_fsm_pkg::FSM_CW_1;
  import magen_v_fsm_pkg::FSM_CW_2;
  import magen_v_fsm_pkg::FSM_CW_3;
  import magen_v_fsm_pkg::FSM_CW_4;

  // -------------------------------------------------------------------------
  // Response FSM (Extended Hamming-(8,4), pairwise distance >= 4)
  // -------------------------------------------------------------------------
  typedef enum logic [7:0] {
    ST_PASS = FSM_CW_1,
    ST_ERR1 = FSM_CW_2,
    ST_ERR2 = FSM_CW_3,
    ST_RAZ  = FSM_CW_4
  } iopmp_state_e;

  iopmp_state_e state_q;
  logic         fi_fsm_err_q;
  logic         state_illegal;

  // -------------------------------------------------------------------------
  // IOPMP Architectural Configuration Registers
  // -------------------------------------------------------------------------
  logic [NUM_MDS:0] mdlck_q;
  logic             enable_q;

  logic             err_cfg_l_q;
  logic             err_cfg_ie_q;
  logic             err_cfg_rs_q;
  logic             err_v_q;
  logic [1:0]       err_ttype_q;
  logic [3:0]       err_etype_q;
  logic [29:0]      err_reqaddr_q;
  logic [15:0]      err_entry_q;
  logic [15:0]      err_rrid_q;

  logic [15:0]      mdcfg_t_q    [0:NUM_MDS-1];
  logic             srcmd_l_q    [0:NUM_RRIDS-1];
  logic [NUM_MDS-1:0] srcmd_md_q [0:NUM_RRIDS-1];
  logic             srcmd_wid_q  [0:NUM_RRIDS-1];
  logic [29:0]      entry_addr_q [0:NUM_ENTRIES-1];
  logic [7:0]       entry_cfg_q  [0:NUM_ENTRIES-1];

  // Register address offsets (ratified RISC-V IOPMP v1.0, 16 KB window)
  localparam logic [13:0] OFF_VERSION      = 14'h0000;
  localparam logic [13:0] OFF_IMP          = 14'h0004;
  localparam logic [13:0] OFF_HWCFG0       = 14'h0008;
  localparam logic [13:0] OFF_HWCFG1       = 14'h000C;
  localparam logic [13:0] OFF_HWCFG2       = 14'h0010;
  localparam logic [13:0] OFF_ENTRYOFFSET  = 14'h0014;
  localparam logic [13:0] OFF_MDLCK        = 14'h0040;
  localparam logic [13:0] OFF_MDLCKH       = 14'h0044;
  localparam logic [13:0] OFF_ERR_CFG      = 14'h0060;
  localparam logic [13:0] OFF_ERR_INFO     = 14'h0064;
  localparam logic [13:0] OFF_ERR_REQADDR  = 14'h0068;
  localparam logic [13:0] OFF_ERR_REQADDRH = 14'h006C;
  localparam logic [13:0] OFF_ERR_REQID    = 14'h0070;

  localparam logic [31:0] HWCFG1_VAL = {NUM_ENTRIES[15:0], NUM_RRIDS[15:0]};
  localparam logic [31:0] HWCFG2_VAL = {NUM_ENTRIES[15:0], 16'h0000};

  // -------------------------------------------------------------------------
  // APB4 Configuration Decode (Trusted WID 0 only: pprot[1] == 0)
  // -------------------------------------------------------------------------
  logic        apb_access;
  logic        apb_wid0_ok;
  logic        apb_wr_ok;
  logic [13:0] apb_off14;

  assign apb_access  = apb_m2s_i.psel && apb_m2s_i.penable;
  assign apb_wid0_ok = (apb_m2s_i.pprot[1] == 1'b0);
  assign apb_wr_ok   = apb_access && apb_m2s_i.pwrite && apb_wid0_ok;
  assign apb_off14   = {apb_m2s_i.paddr[13:2], 2'b00};

  always_comb begin
    apb_s2m_o.pready  = 1'b1;
    apb_s2m_o.pslverr = apb_access && (!apb_wid0_ok);
    apb_s2m_o.prdata  = 32'h0000_0000;

    if (apb_wid0_ok) begin
      case (apb_off14)
        OFF_VERSION:      apb_s2m_o.prdata = 32'h0000_0100;
        OFF_IMP:          apb_s2m_o.prdata = 32'h0000_4D56;
        OFF_HWCFG0:       apb_s2m_o.prdata = {enable_q, 1'b0, NUM_MDS[5:0], 24'h00_0001};
        OFF_HWCFG1:       apb_s2m_o.prdata = HWCFG1_VAL;
        OFF_HWCFG2:       apb_s2m_o.prdata = HWCFG2_VAL;
        OFF_ENTRYOFFSET:  apb_s2m_o.prdata = 32'h0000_2000;
        OFF_MDLCK:        apb_s2m_o.prdata = {{(31 - NUM_MDS){1'b0}}, mdlck_q};
        OFF_MDLCKH:       apb_s2m_o.prdata = 32'h0000_0000;
        OFF_ERR_CFG:      apb_s2m_o.prdata = {29'd0, err_cfg_rs_q, err_cfg_ie_q, err_cfg_l_q};
        OFF_ERR_INFO:     apb_s2m_o.prdata = {24'd0, err_etype_q, 1'b0, err_ttype_q, err_v_q};
        OFF_ERR_REQADDR:  apb_s2m_o.prdata = {2'b00, err_reqaddr_q};
        OFF_ERR_REQADDRH: apb_s2m_o.prdata = 32'h0000_0000;
        OFF_ERR_REQID:    apb_s2m_o.prdata = {err_entry_q, err_rrid_q};
        default: begin
          apb_s2m_o.prdata = 32'h0000_0000;
          for (int m = 0; m < NUM_MDS; m++) begin
            if (apb_off14 == (14'h0800 + (m[13:0] << 2))) begin
              apb_s2m_o.prdata = {16'd0, mdcfg_t_q[m]};
            end
          end
          for (int r = 0; r < NUM_RRIDS; r++) begin
            if (apb_off14 == (14'h1000 + (r[13:0] << 5))) begin
              apb_s2m_o.prdata = {
                srcmd_wid_q[r],
                {(30 - NUM_MDS){1'b0}},
                srcmd_md_q[r],
                srcmd_l_q[r]
              };
            end
          end
          for (int i = 0; i < NUM_ENTRIES; i++) begin
            if (apb_off14 == (14'h2000 + (i[13:0] << 4))) begin
              apb_s2m_o.prdata = {2'b00, entry_addr_q[i]};
            end else if (apb_off14 == (14'h2008 + (i[13:0] << 4))) begin
              apb_s2m_o.prdata = {24'd0, entry_cfg_q[i]};
            end
          end
        end
      endcase
    end
  end

  // Helper: check whether entry i is locked by any owning MD or global MDLCK[0]
  function automatic logic entry_is_locked(
    input logic [15:0] idx,
    input logic [NUM_MDS:0] mdlck,
    input logic [15:0] mdcfg_t [0:NUM_MDS-1]
  );
    logic locked;
    logic [15:0] lo;
    locked = mdlck[0];
    for (int m = 0; m < NUM_MDS; m++) begin
      lo = (m == 0) ? 16'd0 : mdcfg_t[m - 1];
      if ((idx >= lo) && (idx < mdcfg_t[m]) && mdlck[m + 1]) begin
        locked = 1'b1;
      end
    end
    return locked;
  endfunction

  // -------------------------------------------------------------------------
  // Combinational Address-Range Matching (OFF / TOR / NA4 / NAPOT)
  // -------------------------------------------------------------------------
  function automatic logic [1:0] match_entry_span(
    input logic [31:0] req_start,
    input logic [31:0] req_end,
    input logic [29:0] ent_addr,
    input logic [29:0] prev_addr,
    input logic [1:0]  ent_amode
  );
    // Returns: 2'b00 = miss, 2'b01 = partial hit, 2'b10 = full hit
    logic [31:0] lo_bound;
    logic [31:0] hi_bound;
    logic [31:0] napot_mask;
    logic [31:0] napot_base;
    logic [31:0] addr_word;
    logic        start_in;
    logic        end_in;
    logic        seen_zero;

    lo_bound   = 32'd0;
    hi_bound   = 32'd0;
    napot_mask = 32'hFFFF_FFFF;
    napot_base = 32'd0;
    addr_word  = {ent_addr, 2'b00};
    start_in   = 1'b0;
    end_in     = 1'b0;
    seen_zero  = 1'b0;

    case (ent_amode)
      2'b00: begin // OFF
        return 2'b00;
      end
      2'b01: begin // TOR: [prev_addr<<2, ent_addr<<2)
        lo_bound = {prev_addr, 2'b00};
        hi_bound = {ent_addr, 2'b00};
        if (hi_bound <= lo_bound) begin
          return 2'b00;
        end
        start_in = (req_start >= lo_bound) && (req_start < hi_bound);
        end_in   = (req_end   >= lo_bound) && (req_end   < hi_bound);
      end
      2'b10: begin // NA4: 4-byte aligned word
        lo_bound = addr_word;
        hi_bound = addr_word + 32'd3;
        start_in = (req_start >= lo_bound) && (req_start <= hi_bound);
        end_in   = (req_end   >= lo_bound) && (req_end   <= hi_bound);
      end
      default: begin // NAPOT
        // Find trailing 1s in ent_addr[29:0]: k trailing 1s => size 2^(k+3) bytes
        napot_mask = 32'hFFFF_FFF8;
        seen_zero  = 1'b0;
        for (int b = 0; b < 30; b++) begin
          if (!seen_zero) begin
            if (ent_addr[b]) begin
              napot_mask = napot_mask << 1;
            end else begin
              seen_zero = 1'b1;
            end
          end
        end
        napot_base = addr_word & napot_mask;
        start_in   = ((req_start & napot_mask) == napot_base);
        end_in     = ((req_end   & napot_mask) == napot_base);
      end
    endcase

    if (start_in && end_in) begin
      return 2'b10;
    end else if (start_in || end_in) begin
      return 2'b01;
    end else begin
      return 2'b00;
    end
  endfunction

  // -------------------------------------------------------------------------
  // AHB5 Transfer Evaluation & Priority Lookup
  // -------------------------------------------------------------------------
  logic        in_ahb_req;
  logic        in_ahb_is_exec;
  logic        in_ahb_is_write;
  logic [1:0]  req_ttype;
  logic [31:0] req_end_addr;
  logic [3:0]  req_rrid;
  logic        req_rrid_ok;
  logic        req_allow;
  logic        req_denied;
  logic        req_out_wid;
  logic [3:0]  req_etype;
  logic [15:0] req_hit_entry;
  logic        req_suppress;
  logic        req_evt_deny;
  logic        downstream_ready;

  assign in_ahb_req       = ahb5_is_active(in_ahb_m2s_i.htrans);
  assign in_ahb_is_exec   = !in_ahb_m2s_i.hprot[0];
  assign in_ahb_is_write  = in_ahb_m2s_i.hwrite;
  assign req_ttype        = in_ahb_is_write ? 2'd2 : (in_ahb_is_exec ? 2'd3 : 2'd1);
  assign req_rrid         = in_ahb_m2s_i.hmaster;
  assign req_rrid_ok      = ({28'd0, req_rrid} < NUM_RRIDS);
  assign downstream_ready = (state_q == ST_PASS) || (state_q == ST_RAZ);
  assign req_evt_deny     = downstream_ready && out_ahb_s2m_i.hready && in_ahb_req && req_denied;

  always_comb begin
    case (in_ahb_m2s_i.hsize)
      3'b000:  req_end_addr = in_ahb_m2s_i.haddr;
      3'b001:  req_end_addr = in_ahb_m2s_i.haddr + 32'd1;
      3'b010:  req_end_addr = in_ahb_m2s_i.haddr + 32'd3;
      default: req_end_addr = in_ahb_m2s_i.haddr + 32'd3;
    endcase
  end

  always_comb begin
    logic        found;
    logic        in_md;
    logic [15:0] lo_idx;
    logic [1:0]  mres;
    logic [29:0] prev_a;
    logic        perm_ok;

    req_allow     = 1'b1;
    req_denied    = 1'b0;
    req_out_wid   = in_ahb_m2s_i.hnonsec;
    req_etype     = 4'd0;
    req_hit_entry = 16'h0000;
    req_suppress  = 1'b0;
    found         = 1'b0;
    in_md         = 1'b0;
    lo_idx        = 16'd0;
    mres          = 2'b00;
    prev_a        = 30'd0;
    perm_ok       = 1'b0;

    if (enable_q) begin
      if (!req_rrid_ok) begin
        req_allow  = 1'b0;
        req_denied = 1'b1;
        req_etype  = 4'd6; // unknown RRID
      end else begin
        req_out_wid = srcmd_wid_q[req_rrid[$clog2(NUM_RRIDS)-1:0]];
        for (int i = 0; i < NUM_ENTRIES; i++) begin
          if (!found) begin
            in_md = 1'b0;
            for (int m = 0; m < NUM_MDS; m++) begin
              lo_idx = (m == 0) ? 16'd0 : mdcfg_t_q[m - 1];
              if ((i[15:0] >= lo_idx) && (i[15:0] < mdcfg_t_q[m]) &&
                  srcmd_md_q[req_rrid[$clog2(NUM_RRIDS)-1:0]][m]) begin
                in_md = 1'b1;
              end
            end

            if (in_md) begin
              prev_a = (i == 0) ? 30'd0 : entry_addr_q[i - 1];
              mres   = match_entry_span(
                in_ahb_m2s_i.haddr,
                req_end_addr,
                entry_addr_q[i],
                prev_a,
                entry_cfg_q[i][4:3]
              );
              if (mres == 2'b01) begin
                found         = 1'b1;
                req_allow     = 1'b0;
                req_denied    = 1'b1;
                req_etype     = 4'd4; // partial hit
                req_hit_entry = i[15:0];
                req_suppress  = in_ahb_is_write ? entry_cfg_q[i][6] :
                                (in_ahb_is_exec ? entry_cfg_q[i][7] : entry_cfg_q[i][5]);
              end else if (mres == 2'b10) begin
                found         = 1'b1;
                req_hit_entry = i[15:0];
                perm_ok       = in_ahb_is_write ? entry_cfg_q[i][1] :
                                (in_ahb_is_exec ? entry_cfg_q[i][2] : entry_cfg_q[i][0]);
                if (perm_ok) begin
                  req_allow  = 1'b1;
                  req_denied = 1'b0;
                end else begin
                  req_allow    = 1'b0;
                  req_denied   = 1'b1;
                  req_etype    = in_ahb_is_write ? 4'd2 : (in_ahb_is_exec ? 4'd3 : 4'd1);
                  req_suppress = in_ahb_is_write ? entry_cfg_q[i][6] :
                                 (in_ahb_is_exec ? entry_cfg_q[i][7] : entry_cfg_q[i][5]);
                end
              end
            end
          end
        end

        if (!found) begin
          req_allow  = 1'b0;
          req_denied = 1'b1;
          req_etype  = 4'd5; // not hit
        end
      end
    end
  end

  // -------------------------------------------------------------------------
  // Hamming-(8,4) FSM Legality Check & AHB5 Pass-Through / Error Response
  // -------------------------------------------------------------------------
  always_comb begin
    case (state_q)
      ST_PASS, ST_ERR1, ST_ERR2, ST_RAZ: state_illegal = 1'b0;
      default:                           state_illegal = 1'b1;
    endcase
  end

  always_comb begin
    out_ahb_m2s_o = in_ahb_m2s_i;
    in_ahb_s2m_o  = out_ahb_s2m_i;

    case (state_q)
      ST_PASS: begin
        out_ahb_m2s_o.hnonsec = req_out_wid;
        if (in_ahb_req && req_denied) begin
          out_ahb_m2s_o.htrans = AHB_IDLE;
        end
      end
      ST_ERR1: begin
        out_ahb_m2s_o.htrans = AHB_IDLE;
        in_ahb_s2m_o.hrdata  = 32'h0000_0000;
        in_ahb_s2m_o.hready  = 1'b0;
        in_ahb_s2m_o.hresp   = AHB_RESP_ERROR;
        in_ahb_s2m_o.hexokay = 1'b0;
      end
      ST_ERR2: begin
        out_ahb_m2s_o.htrans = AHB_IDLE;
        in_ahb_s2m_o.hrdata  = 32'h0000_0000;
        in_ahb_s2m_o.hready  = 1'b1;
        in_ahb_s2m_o.hresp   = AHB_RESP_ERROR;
        in_ahb_s2m_o.hexokay = 1'b0;
      end
      ST_RAZ: begin
        out_ahb_m2s_o.hnonsec = req_out_wid;
        if (in_ahb_req && req_denied) begin
          out_ahb_m2s_o.htrans = AHB_IDLE;
        end
        in_ahb_s2m_o.hrdata  = 32'h0000_0000;
        in_ahb_s2m_o.hready  = out_ahb_s2m_i.hready;
        in_ahb_s2m_o.hresp   = AHB_RESP_OKAY;
        in_ahb_s2m_o.hexokay = 1'b0;
      end
      default: begin
        out_ahb_m2s_o.htrans = AHB_IDLE;
        in_ahb_s2m_o.hrdata  = 32'h0000_0000;
        in_ahb_s2m_o.hready  = 1'b1;
        in_ahb_s2m_o.hresp   = AHB_RESP_OKAY;
        in_ahb_s2m_o.hexokay = 1'b0;
      end
    endcase
  end

  // -------------------------------------------------------------------------
  // Sequential State & APB4 Register Updates
  // -------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      state_q         <= ST_PASS;
      fi_fsm_err_q    <= 1'b0;
      mdlck_q         <= {(NUM_MDS + 1){1'b0}};
      enable_q        <= 1'b0;
      err_cfg_l_q     <= 1'b0;
      err_cfg_ie_q    <= 1'b0;
      err_cfg_rs_q    <= 1'b0;
      err_v_q         <= 1'b0;
      err_ttype_q     <= 2'd0;
      err_etype_q     <= 4'd0;
      err_reqaddr_q   <= 30'd0;
      err_entry_q     <= 16'd0;
      err_rrid_q      <= 16'd0;
      for (int m = 0; m < NUM_MDS; m++) begin
        mdcfg_t_q[m] <= 16'd0;
      end
      for (int r = 0; r < NUM_RRIDS; r++) begin
        srcmd_l_q[r]   <= 1'b0;
        srcmd_md_q[r]  <= {NUM_MDS{1'b0}};
        srcmd_wid_q[r] <= 1'b0;
      end
      for (int i = 0; i < NUM_ENTRIES; i++) begin
        entry_addr_q[i] <= 30'd0;
        entry_cfg_q[i]  <= 8'd0;
      end
    end else begin
      // Hamming-(8,4) FSM fault detection
      if (FI_HARDEN_EN && state_illegal) begin
        fi_fsm_err_q <= 1'b1;
        state_q      <= ST_PASS;
      end else begin
        case (state_q)
          ST_PASS: begin
            if (req_evt_deny) begin
              state_q <= err_cfg_rs_q ? ST_RAZ : ST_ERR1;
            end
          end
          ST_ERR1: begin
            state_q <= ST_ERR2;
          end
          ST_ERR2: begin
            state_q <= ST_PASS;
          end
          ST_RAZ: begin
            if (req_evt_deny) begin
              state_q <= err_cfg_rs_q ? ST_RAZ : ST_ERR1;
            end else if (out_ahb_s2m_i.hready) begin
              state_q <= ST_PASS;
            end
          end
          default: begin
            state_q <= ST_PASS;
          end
        endcase
      end

      // Capture first unacknowledged violation (respects per-entry suppress bits)
      if (req_evt_deny && (!err_v_q) && (!req_suppress)) begin
        err_v_q       <= 1'b1;
        err_ttype_q   <= req_ttype;
        err_etype_q   <= req_etype;
        err_reqaddr_q <= in_ahb_m2s_i.haddr[31:2];
        err_entry_q   <= req_hit_entry;
        err_rrid_q    <= {12'd0, req_rrid};
      end

      // APB4 register writes (WID 0 only; sticky locks enforced)
      if (apb_wr_ok) begin
        case (apb_off14)
          OFF_HWCFG0: begin
            enable_q <= enable_q | apb_m2s_i.pwdata[31]; // W1SS
          end
          OFF_MDLCK: begin
            if (!mdlck_q[0]) begin
              mdlck_q <= mdlck_q | apb_m2s_i.pwdata[NUM_MDS:0];
            end
          end
          OFF_ERR_CFG: begin
            if (!err_cfg_l_q) begin
              err_cfg_l_q  <= apb_m2s_i.pwdata[0];
              err_cfg_ie_q <= apb_m2s_i.pwdata[1];
              err_cfg_rs_q <= apb_m2s_i.pwdata[2];
            end
          end
          OFF_ERR_INFO: begin
            if (apb_m2s_i.pwdata[0]) begin
              err_v_q <= 1'b0;
            end
          end
          default: begin
            for (int m = 0; m < NUM_MDS; m++) begin
              if ((apb_off14 == (14'h0800 + (m[13:0] << 2))) &&
                  (!mdlck_q[0]) && (!mdlck_q[m + 1])) begin
                mdcfg_t_q[m] <= apb_m2s_i.pwdata[15:0];
              end
            end
            for (int r = 0; r < NUM_RRIDS; r++) begin
              if ((apb_off14 == (14'h1000 + (r[13:0] << 5))) && (!srcmd_l_q[r])) begin
                srcmd_l_q[r]   <= apb_m2s_i.pwdata[0];
                srcmd_md_q[r]  <= apb_m2s_i.pwdata[NUM_MDS:1];
                srcmd_wid_q[r] <= apb_m2s_i.pwdata[31];
              end
            end
            for (int i = 0; i < NUM_ENTRIES; i++) begin
              if (!entry_is_locked(i[15:0], mdlck_q, mdcfg_t_q)) begin
                if (apb_off14 == (14'h2000 + (i[13:0] << 4))) begin
                  entry_addr_q[i] <= apb_m2s_i.pwdata[29:0];
                end else if (apb_off14 == (14'h2008 + (i[13:0] << 4))) begin
                  entry_cfg_q[i] <= apb_m2s_i.pwdata[7:0];
                end
              end
            end
          end
        endcase
      end
    end
  end

  assign iopmp_irq_o  = err_v_q && err_cfg_ie_q;
  assign fi_fsm_err_o = FI_HARDEN_EN ? (fi_fsm_err_q || state_illegal) : 1'b0;

  /* verilator lint_off UNUSEDSIGNAL */
  logic _unused_iopmp;
  assign _unused_iopmp = &{1'b0, req_allow};
  /* verilator lint_on UNUSEDSIGNAL */

endmodule
