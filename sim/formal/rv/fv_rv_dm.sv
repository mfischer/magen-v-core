// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Formal Harness: RISC-V Debug Module (rv_dm) & Sdtrig Triggers (rv_triggers)
//   - rv_dm (FI_HARDEN_EN=1): Hamming-(8,4) FSM illegal-state detection,
//     dmactive=0 reset, DMI handshake, SBA AHB5 safety.
//   - rv_triggers: debug_mode_i suppression, M/U priv gating, dmode lock,
//     action=0/1, exact/NAPOT matching.

module fv_rv_dm #(
  parameter int unsigned NUM_TRIGGERS = 4
) (
  input  logic                          clk,
  input  logic                          in_rst,

  // DM inputs
  input  logic                          dmi_req_i,
  input  logic                          dmi_wr_i,
  input  logic [6:0]                    dmi_addr_i,
  input  logic [31:0]                   dmi_wdata_i,
  input  rv_isa_pkg::rv_dm_core_resp_t  core_resp_i,
  input  ahb5_pkg::ahb5_s2m_t           ahb_s2m_i,

  // Trigger inputs
  input  logic                          trig_csr_wr_i,
  input  logic [11:0]                   trig_csr_addr_i,
  input  logic [31:0]                   trig_csr_wdata_i,
  input  rv_isa_pkg::rv_priv_e          trig_priv_i,
  input  logic                          trig_debug_mode_i,
  input  logic                          trig_if_valid_i,
  input  logic [31:0]                   trig_if_pc_i,
  input  logic                          trig_lsu_valid_i,
  input  logic                          trig_lsu_wr_i,
  input  logic [31:0]                   trig_lsu_addr_i
);

  import rv_isa_pkg::CSR_TDATA1;
  import rv_isa_pkg::CSR_TDATA2;
  import rv_isa_pkg::CSR_TINFO;
  import rv_isa_pkg::CSR_TSELECT;
  import rv_isa_pkg::RV_PRIV_M;
  import rv_isa_pkg::RV_PRIV_U;
  import rv_isa_pkg::rv_dm_core_req_t;
  import rv_isa_pkg::rv_trig_hit_t;

  logic f_past_valid = 1'b0;
  always_ff @(posedge clk) f_past_valid <= 1'b1;

  // =========================================================================
  // Part 1: rv_dm (FI_HARDEN_EN = 1)
  // =========================================================================
`ifdef FV_MODE_DM_BMC
`define FV_HAVE_DM 1
`endif
`ifdef FV_MODE_DM_FI
`define FV_HAVE_DM 1
`endif
`ifdef FV_HAVE_DM
  import magen_v_fsm_pkg::FSM_CW_1;
  import magen_v_fsm_pkg::FSM_CW_2;
  import magen_v_fsm_pkg::FSM_CW_3;
  import magen_v_fsm_pkg::FSM_CW_4;
  import magen_v_fsm_pkg::fsm_codeword_is_valid;
  import ahb5_pkg::AHB_IDLE;
  import ahb5_pkg::AHB_MSTR_SBA;
  import ahb5_pkg::AHB_NONSEQ;
  import ahb5_pkg::AHB_RESP_ERROR;
  import ahb5_pkg::AHB_SINGLE;
  import ahb5_pkg::AHB_SZ_WORD;
  import ahb5_pkg::ahb5_m2s_t;

  logic            dmi_ready_o;
  logic [31:0]     dmi_rdata_o;
  logic [1:0]      dmi_resp_o;
  rv_dm_core_req_t core_req_o;
  ahb5_m2s_t       ahb_m2s_o;
  logic            ndmreset_o;
  logic            fi_fsm_err_o;

  rv_dm #(
    .FI_HARDEN_EN (1'b1)
  ) u_dm (
    .clk          (clk),
    .rst          (in_rst),
    .dmi_req_i    (dmi_req_i),
    .dmi_wr_i     (dmi_wr_i),
    .dmi_addr_i   (dmi_addr_i),
    .dmi_wdata_i  (dmi_wdata_i),
    .dmi_ready_o  (dmi_ready_o),
    .dmi_rdata_o  (dmi_rdata_o),
    .dmi_resp_o   (dmi_resp_o),
    .core_req_o   (core_req_o),
    .core_resp_i  (core_resp_i),
    .ahb_m2s_o    (ahb_m2s_o),
    .ahb_s2m_i    (ahb_s2m_i),
    .ndmreset_o   (ndmreset_o),
    .fi_fsm_err_o (fi_fsm_err_o)
  );

  // Pairwise Hamming distance helper.
  function automatic logic [3:0] popcount8(input logic [7:0] x);
    logic [3:0] c;
    c = 4'd0;
    for (int i = 0; i < 8; i = i + 1) begin
      c = c + {3'd0, x[i]};
    end
    return c;
  endfunction

`ifdef FV_MODE_DM_FI
  // Prove illegal-state detection and 1-cycle safe recovery from ANY arbitrary
  // 8-bit fsm_q codeword (including all 1-, 2-, and 3-bit faults from valid codewords).
  // No reset assumption at cycle 0 so every possible state vector is checked.
  logic        fi_prev_rst;
  logic [7:0]  fi_prev_fsm;
  logic        fi_prev_dmactive_clr;
  logic        fi_prev_fsm_bad;

  assign fi_prev_fsm_bad = (fi_prev_fsm != FSM_CW_1) && (fi_prev_fsm != FSM_CW_2) &&
                           (fi_prev_fsm != FSM_CW_3) && (fi_prev_fsm != FSM_CW_4);

  always_ff @(posedge clk) begin
    fi_prev_rst          <= in_rst;
    fi_prev_fsm          <= u_dm.fsm_q;
    fi_prev_dmactive_clr <= dmi_req_i && !dmi_ready_o && dmi_wr_i &&
                            (dmi_addr_i == 7'h10) && !dmi_wdata_i[0];
  end

  always_comb begin
    // Hamming-(8,4) codebook validity and distance >= 4 between active DM states.
    assert(fsm_codeword_is_valid(FSM_CW_1));
    assert(fsm_codeword_is_valid(FSM_CW_2));
    assert(fsm_codeword_is_valid(FSM_CW_3));
    assert(fsm_codeword_is_valid(FSM_CW_4));
    assert(popcount8(FSM_CW_1 ^ FSM_CW_2) >= 4'd4);
    assert(popcount8(FSM_CW_1 ^ FSM_CW_3) >= 4'd4);
    assert(popcount8(FSM_CW_1 ^ FSM_CW_4) >= 4'd4);
    assert(popcount8(FSM_CW_2 ^ FSM_CW_3) >= 4'd4);
    assert(popcount8(FSM_CW_2 ^ FSM_CW_4) >= 4'd4);
    assert(popcount8(FSM_CW_3 ^ FSM_CW_4) >= 4'd4);

    // Any illegal FSM state immediately asserts fi_fsm_err_o combinationally.
    if ((u_dm.fsm_q != FSM_CW_1) && (u_dm.fsm_q != FSM_CW_2) &&
        (u_dm.fsm_q != FSM_CW_3) && (u_dm.fsm_q != FSM_CW_4)) begin
      assert(fi_fsm_err_o);
    end
  end

  always @(posedge clk) begin
    if (f_past_valid && !fi_prev_rst && fi_prev_fsm_bad) begin
      // Safe recovery to DM_IDLE with core_reg_req deasserted.
      assert(u_dm.fsm_q == FSM_CW_1);
      assert(!core_req_o.reg_req);
      // Sticky fault latch asserts unless explicitly cleared by dmactive=0 reset.
      if (!fi_prev_dmactive_clr) begin
        assert(u_dm.fi_fsm_err_q);
        assert(fi_fsm_err_o);
      end
    end
  end
`endif // FV_MODE_DM_FI

`ifdef FV_MODE_DM_BMC
  always_comb begin
    if (!f_past_valid) assume(in_rst);
  end

  logic        prev_rst;
  logic        prev_dmi_req;
  logic        prev_dmi_wr;
  logic [6:0]  prev_dmi_addr;
  logic [31:0] prev_dmi_wdata;
  logic        prev_dmi_ready;
  logic        prev_dmactive;
  logic [7:0]  prev_fsm;
  logic        prev_sba_busy;
  logic        prev_sba_wr;
  logic [31:0] prev_sba_addr;
  logic [31:0] prev_sba_wdata;
  logic        prev_hready;
  logic [0:0]  prev_hresp;
  logic        prev_autoinc;
  ahb5_m2s_t   prev_ahb_m2s;

  always_ff @(posedge clk) begin
    prev_rst       <= in_rst;
    prev_dmi_req   <= dmi_req_i;
    prev_dmi_wr    <= dmi_wr_i;
    prev_dmi_addr  <= dmi_addr_i;
    prev_dmi_wdata <= dmi_wdata_i;
    prev_dmi_ready <= dmi_ready_o;
    prev_dmactive  <= u_dm.dmactive_q;
    prev_fsm       <= u_dm.fsm_q;
    prev_sba_busy  <= u_dm.sba_busy;
    prev_sba_wr    <= u_dm.sba_wr_q;
    prev_sba_addr  <= u_dm.sba_cur_addr_q;
    prev_sba_wdata <= u_dm.sba_wdata_q;
    prev_hready    <= ahb_s2m_i.hready;
    prev_hresp     <= ahb_s2m_i.hresp;
    prev_autoinc   <= u_dm.sbautoincrement_q;
    prev_ahb_m2s   <= ahb_m2s_o;
  end

`ifndef FV_MODE_COVER
  always_comb begin
    if (f_past_valid) begin
      // Normal operation keeps FSM in valid Hamming-(8,4) states and fi_fsm_err_o low.
      assert((u_dm.fsm_q == FSM_CW_1) || (u_dm.fsm_q == FSM_CW_2) ||
             (u_dm.fsm_q == FSM_CW_3) || (u_dm.fsm_q == FSM_CW_4));
      assert(!fi_fsm_err_o);
      assert(dmi_resp_o == 2'd0);

      // AHB5 SBA safety invariants.
      if (u_dm.fsm_q == FSM_CW_3) begin
        assert(ahb_m2s_o.htrans    == AHB_NONSEQ);
        assert(ahb_m2s_o.haddr[1:0] == 2'b00);
        assert(ahb_m2s_o.hsize     == AHB_SZ_WORD);
        assert(ahb_m2s_o.hburst    == AHB_SINGLE);
        assert(ahb_m2s_o.hmaster   == AHB_MSTR_SBA);
        assert(!ahb_m2s_o.hmastlock);
        assert(!ahb_m2s_o.hexcl);
      end else begin
        assert(ahb_m2s_o.htrans == AHB_IDLE);
      end

      // Core abstract register request matches DM_ABS_REQ state.
      assert(core_req_o.reg_req == (u_dm.fsm_q == FSM_CW_2));
    end
  end

  always @(posedge clk) begin
    if (f_past_valid) begin
      if (prev_rst) begin
        assert(!u_dm.dmactive_q);
        assert(!ndmreset_o);
        assert(!dmi_ready_o);
        assert(u_dm.fsm_q == FSM_CW_1);
        assert(!core_req_o.halt_req);
        assert(!core_req_o.reg_req);
        assert(u_dm.cmderr_q == 3'd0);
        assert(u_dm.sberror_q == 3'd0);
        assert(!u_dm.sbbusyerror_q);
      end else begin
        // DMI handshake: 1-cycle registered pulse on dmi_req_i && !dmi_ready_o.
        assert(dmi_ready_o == (prev_dmi_req && !prev_dmi_ready));
        if (prev_dmi_ready) assert(!dmi_ready_o);

        // dmactive=0 write resets DM control, error, SBA config, and FSM state.
        if (prev_dmi_req && !prev_dmi_ready && prev_dmi_wr &&
            (prev_dmi_addr == 7'h10) && !prev_dmi_wdata[0]) begin
          assert(!u_dm.dmactive_q);
          assert(!ndmreset_o);
          assert(!core_req_o.halt_req);
          assert(!core_req_o.resume_req);
          assert(!core_req_o.hart_reset);
          assert(!u_dm.resumeack_q);
          assert(u_dm.cmderr_q == 3'd0);
          assert(!core_req_o.reg_req);
          assert(!u_dm.sbbusyerror_q);
          assert(!u_dm.sbreadonaddr_q);
          assert(u_dm.sbaccess_q == 3'd2);
          assert(!u_dm.sbautoincrement_q);
          assert(!u_dm.sbreadondata_q);
          assert(u_dm.sberror_q == 3'd0);
          assert(u_dm.fsm_q == FSM_CW_1);
        end

        // AHB5 hold-while-wait in DM_SBA_ADDR.
        if ((prev_fsm == FSM_CW_3) && !prev_hready &&
            !(prev_dmi_req && !prev_dmi_ready && prev_dmi_wr &&
              (prev_dmi_addr == 7'h10) && !prev_dmi_wdata[0])) begin
          assert(u_dm.fsm_q        == FSM_CW_3);
          assert(ahb_m2s_o.htrans  == AHB_NONSEQ);
          assert(ahb_m2s_o.haddr   == prev_ahb_m2s.haddr);
          assert(ahb_m2s_o.hwrite  == prev_ahb_m2s.hwrite);
          assert(ahb_m2s_o.hwdata  == prev_ahb_m2s.hwdata);
        end

        // SBA data phase completion updates sberror or auto-increments sbaddr.
        if ((prev_fsm == FSM_CW_4) && prev_hready &&
            !(prev_dmi_req && !prev_dmi_ready && prev_dmi_wr &&
              (prev_dmi_addr == 7'h10) && !prev_dmi_wdata[0])) begin
          assert(u_dm.fsm_q == FSM_CW_1);
          if (prev_hresp == AHB_RESP_ERROR) begin
            if (!(prev_dmi_req && !prev_dmi_ready && prev_dmi_wr &&
                  (prev_dmi_addr == 7'h38) && prev_dmactive)) begin
              assert(u_dm.sberror_q == 3'd2);
            end
          end else if (prev_autoinc) begin
            if (!(prev_dmi_req && !prev_dmi_ready && prev_dmi_wr &&
                  (prev_dmi_addr == 7'h39) && prev_dmactive)) begin
              assert(u_dm.sbaddr_q == (prev_sba_addr + 32'd4));
            end
          end
        end

        // sbbusyerror asserted on SBADDR0/SBDATA0 access while SBA busy.
        if (prev_dmactive && prev_sba_busy && prev_dmi_req && !prev_dmi_ready &&
            !(prev_dmi_wr && (prev_dmi_addr == 7'h10) && !prev_dmi_wdata[0])) begin
          if ((prev_dmi_wr && ((prev_dmi_addr == 7'h39) || (prev_dmi_addr == 7'h3C))) ||
              (!prev_dmi_wr && (prev_dmi_addr == 7'h3C))) begin
            assert(u_dm.sbbusyerror_q);
          end
        end
      end
    end
  end
`endif // !FV_MODE_COVER

`ifdef FV_MODE_COVER
  always @(posedge clk) begin
    if (f_past_valid && !in_rst) begin
      cover(u_dm.fsm_q == FSM_CW_2);
      cover((u_dm.fsm_q == FSM_CW_3) && (ahb_m2s_o.htrans == AHB_NONSEQ) && ahb_m2s_o.hwrite);
      cover((u_dm.fsm_q == FSM_CW_4) && ahb_s2m_i.hready && (ahb_s2m_i.hresp == AHB_RESP_ERROR));
      cover(prev_dmactive && !u_dm.dmactive_q && prev_dmi_ready);
      cover(u_dm.sbbusyerror_q);
    end
  end
`endif
`endif // FV_MODE_DM_BMC
`endif // FV_HAVE_DM

  // =========================================================================
  // Part 2: rv_triggers (Sdtrig mcontrol6)
  // =========================================================================
`ifdef FV_MODE_TRIG
  logic [31:0]   trig_csr_rdata_o;
  logic          trig_csr_illegal_o;
  rv_trig_hit_t  trig_hit_o;

  rv_triggers #(
    .NUM_TRIGGERS (NUM_TRIGGERS)
  ) u_trig (
    .clk           (clk),
    .rst           (in_rst),
    .csr_wr_i      (trig_csr_wr_i),
    .csr_addr_i    (trig_csr_addr_i),
    .csr_wdata_i   (trig_csr_wdata_i),
    .csr_rdata_o   (trig_csr_rdata_o),
    .csr_illegal_o (trig_csr_illegal_o),
    .priv_i        (trig_priv_i),
    .debug_mode_i  (trig_debug_mode_i),
    .if_valid_i    (trig_if_valid_i),
    .if_pc_i       (trig_if_pc_i),
    .lsu_valid_i   (trig_lsu_valid_i),
    .lsu_wr_i      (trig_lsu_wr_i),
    .lsu_addr_i    (trig_lsu_addr_i),
    .trig_hit_o    (trig_hit_o)
  );

  always_comb begin
    if (!f_past_valid) assume(in_rst);
  end

  function automatic logic ref_trig_match(
    input logic [31:0] addr,
    input logic [31:0] tval,
    input logic [3:0]  mmode
  );
    logic [31:0] mask;
    if (mmode == 4'd1) begin
      mask = ~(tval ^ (tval + 32'd1));
      return ((addr & mask) == (tval & mask));
    end else if (mmode == 4'd0) begin
      return (addr == tval);
    end else begin
      return 1'b0;
    end
  endfunction

`ifndef FV_MODE_COVER
  logic        prev_tr_rst;
  logic        prev_tr_wr;
  logic [11:0] prev_tr_addr;
  logic        prev_tr_dbg;
  logic [1:0]  prev_tr_priv;
  logic [31:0] prev_tsel;
  logic        prev_dmode  [0:NUM_TRIGGERS-1];
  logic [3:0]  prev_action [0:NUM_TRIGGERS-1];
  logic [3:0]  prev_match  [0:NUM_TRIGGERS-1];
  logic        prev_m_en   [0:NUM_TRIGGERS-1];
  logic        prev_u_en   [0:NUM_TRIGGERS-1];
  logic [31:0] prev_tdata2 [0:NUM_TRIGGERS-1];

  always_ff @(posedge clk) begin
    prev_tr_rst  <= in_rst;
    prev_tr_wr   <= trig_csr_wr_i;
    prev_tr_addr <= trig_csr_addr_i;
    prev_tr_dbg  <= trig_debug_mode_i;
    prev_tr_priv <= trig_priv_i;
    prev_tsel    <= u_trig.tselect_q;
    for (int i = 0; i < NUM_TRIGGERS; i = i + 1) begin
      prev_dmode[i]  <= u_trig.dmode_q[i];
      prev_action[i] <= u_trig.action_q[i];
      prev_match[i]  <= u_trig.match_q[i];
      prev_m_en[i]   <= u_trig.m_en_q[i];
      prev_u_en[i]   <= u_trig.u_en_q[i];
      prev_tdata2[i] <= u_trig.tdata2_q[i];
    end
  end

  always_comb begin
    if (f_past_valid) begin
      // debug_mode_i suppresses ALL trigger hits.
      if (trig_debug_mode_i) begin
        assert(trig_hit_o == 4'b0000);
      end

      // Illegal CSR access when non-M and non-debug targets trigger CSRs.
      if ((trig_csr_addr_i == CSR_TSELECT) || (trig_csr_addr_i == CSR_TDATA1) ||
          (trig_csr_addr_i == CSR_TDATA2)  || (trig_csr_addr_i == CSR_TINFO)) begin
        assert(trig_csr_illegal_o == ((trig_priv_i != RV_PRIV_M) && !trig_debug_mode_i));
      end else begin
        assert(!trig_csr_illegal_o);
      end

      // action=1 (debug mode) requires dmode=1, and is only set when some trigger hits.
      for (int i = 0; i < NUM_TRIGGERS; i = i + 1) begin
        if (u_trig.action_q[i] == 4'd1) begin
          assert(u_trig.dmode_q[i]);
        end
        assert((u_trig.action_q[i] == 4'd0) || (u_trig.action_q[i] == 4'd1));
        assert((u_trig.match_q[i]  == 4'd0) || (u_trig.match_q[i]  == 4'd1));
      end

      if (trig_hit_o.action_dmode) begin
        assert(trig_hit_o.if_hit || trig_hit_o.ld_hit || trig_hit_o.st_hit);
      end

      // Reference match evaluation (priv gating, exact/NAPOT, action=0/1).
      begin
        logic exp_if, exp_ld, exp_st, exp_act;
        exp_if  = 1'b0;
        exp_ld  = 1'b0;
        exp_st  = 1'b0;
        exp_act = 1'b0;
        for (int i = 0; i < NUM_TRIGGERS; i = i + 1) begin
          logic pok, m_if, m_ld, m_st;
          pok  = ((trig_priv_i == RV_PRIV_M) && u_trig.m_en_q[i]) ||
                 ((trig_priv_i == RV_PRIV_U) && u_trig.u_en_q[i]);
          m_if = !trig_debug_mode_i && pok && trig_if_valid_i && u_trig.exec_en_q[i] &&
                 ref_trig_match(trig_if_pc_i, u_trig.tdata2_q[i], u_trig.match_q[i]);
          m_ld = !trig_debug_mode_i && pok && trig_lsu_valid_i && !trig_lsu_wr_i && u_trig.ld_en_q[i] &&
                 ref_trig_match(trig_lsu_addr_i, u_trig.tdata2_q[i], u_trig.match_q[i]);
          m_st = !trig_debug_mode_i && pok && trig_lsu_valid_i && trig_lsu_wr_i && u_trig.st_en_q[i] &&
                 ref_trig_match(trig_lsu_addr_i, u_trig.tdata2_q[i], u_trig.match_q[i]);
          exp_if  = exp_if  | m_if;
          exp_ld  = exp_ld  | m_ld;
          exp_st  = exp_st  | m_st;
          exp_act = exp_act | ((m_if || m_ld || m_st) && (u_trig.action_q[i] == 4'd1));
        end
        assert(trig_hit_o.if_hit       == exp_if);
        assert(trig_hit_o.ld_hit       == exp_ld);
        assert(trig_hit_o.st_hit       == exp_st);
        assert(trig_hit_o.action_dmode == exp_act);
      end
    end
  end

  always @(posedge clk) begin
    if (f_past_valid && !prev_tr_rst) begin
      // M-mode cannot modify a trigger owned by debug mode (dmode=1).
      for (int i = 0; i < NUM_TRIGGERS; i = i + 1) begin
        if (prev_dmode[i] && !prev_tr_dbg) begin
          assert(u_trig.dmode_q[i]  == prev_dmode[i]);
          assert(u_trig.action_q[i] == prev_action[i]);
          assert(u_trig.match_q[i]  == prev_match[i]);
          assert(u_trig.m_en_q[i]   == prev_m_en[i]);
          assert(u_trig.u_en_q[i]   == prev_u_en[i]);
          assert(u_trig.tdata2_q[i] == prev_tdata2[i]);
        end
      end
    end
  end
`endif // !FV_MODE_COVER

`ifdef FV_MODE_COVER
  always @(posedge clk) begin
    if (f_past_valid && !in_rst) begin
      cover(trig_hit_o.if_hit && trig_hit_o.action_dmode && (trig_priv_i == RV_PRIV_M));
      cover(trig_hit_o.st_hit && !trig_hit_o.action_dmode && (trig_priv_i == RV_PRIV_U) &&
            (u_trig.match_q[0] == 4'd1));
      cover(trig_debug_mode_i && u_trig.exec_en_q[0] && trig_if_valid_i &&
            (trig_if_pc_i == u_trig.tdata2_q[0]) && (trig_hit_o == 4'b0000));
    end
  end
`endif
`endif // FV_MODE_TRIG

endmodule
