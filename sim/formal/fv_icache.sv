// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Formal Verification Harness: 2-Way Set-Associative Instruction Cache (magen_v_icache_2way)
// Properties:
//   - IC_01: HNONSEC / World-ID tag isolation (WID 0 never hits WID 1; WID 1 never hits WID 0)
//   - IC_02: inv_all / inv_va invalidation completeness (invalidated lines miss until refilled)
//   - IC_03: C-AHB5 refill protocol & HNONSEC propagation + bypass forwarding
//   - IC_04: 2-way PLRU allocation & hit/miss data integrity against shadow cache/memory

module fv_icache (
  input  logic        clk,
  input  logic        in_rst,

  input  logic        icache_en_i,
  input  logic        cacheable_i,
  input  logic        inv_all_i,
  input  logic        inv_va_valid_i,
  input  logic [31:0] inv_va_i,

  input  logic [31:0] cpu_haddr_i,
  input  logic [1:0]  cpu_htrans_i,
  input  logic        cpu_hwrite_i,
  input  logic [2:0]  cpu_hsize_i,
  input  logic [2:0]  cpu_hburst_i,
  input  logic [6:0]  cpu_hprot_i,
  input  logic        cpu_hmastlock_i,
  input  logic        cpu_hnonsec_i,
  input  logic        cpu_hexcl_i,
  input  logic [3:0]  cpu_hmaster_i,
  input  logic [31:0] cpu_hwdata_i,

  input  logic [31:0] mem_hrdata_i,
  input  logic        mem_hready_i,
  input  logic        mem_hresp_i,
  input  logic        mem_hexokay_i,

  input  logic [31:0] sym_salt_i,
  input  logic        watch_nonsec_i,
  input  logic [31:5] watch_line_i,
  input  logic        watch_ver_flip_i,
  input  logic [3:0]  obs_set_i,
  input  logic [20:0] obs_tag_hi_i
);

  import ahb5_pkg::*;
  import magen_v_fsm_pkg::*;

  localparam int unsigned DUT_ICACHE_KB = 1;
`ifdef FV_MODE_BMC_ECC1
  localparam bit DUT_ECC_EN = 1'b1;
`else
  localparam bit DUT_ECC_EN = 1'b0;
`endif

  localparam int unsigned NUM_SETS   = 16;
  localparam int unsigned SET_W      = 4;
  localparam int unsigned LINE_OFF_W = 5;
  localparam int unsigned SET_MSB    = LINE_OFF_W + SET_W - 1; // 8
  localparam int unsigned TAG_LSB    = LINE_OFF_W + SET_W;     // 9
  localparam int unsigned ADDR_TAG_W = 32 - TAG_LSB;           // 23
  localparam int unsigned TAG_BITS   = 1 + ADDR_TAG_W;         // 24

  logic f_past_valid = 1'b0;
  always_ff @(posedge clk) f_past_valid <= 1'b1;

  always_comb begin
    if (!f_past_valid) assume(in_rst);
  end

  // Pack inputs to DUT structs
  ahb5_m2s_t cpu_m2s;
  ahb5_s2m_t cpu_s2m;
  ahb5_m2s_t mem_m2s;
  ahb5_s2m_t mem_s2m;

  always_comb begin
    cpu_m2s           = AHB5_M2S_IDLE;
    cpu_m2s.haddr     = cpu_haddr_i;
    cpu_m2s.htrans    = ahb5_trans_e'(cpu_htrans_i);
    cpu_m2s.hwrite    = cpu_hwrite_i;
    cpu_m2s.hsize     = ahb5_size_e'(cpu_hsize_i);
    cpu_m2s.hburst    = ahb5_burst_e'(cpu_hburst_i);
    cpu_m2s.hprot     = cpu_hprot_i;
    cpu_m2s.hmastlock = cpu_hmastlock_i;
    cpu_m2s.hnonsec   = cpu_hnonsec_i;
    cpu_m2s.hexcl     = cpu_hexcl_i;
    cpu_m2s.hmaster   = cpu_hmaster_i;
    cpu_m2s.hwdata    = cpu_hwdata_i;

    mem_s2m           = AHB5_S2M_IDLE;
    mem_s2m.hrdata    = mem_hrdata_i;
    mem_s2m.hready    = mem_hready_i;
    mem_s2m.hresp     = ahb5_resp_e'(mem_hresp_i);
    mem_s2m.hexokay   = mem_hexokay_i;
  end

  logic fi_ecc_sbe, fi_ecc_dbe, fi_fsm_err;

  magen_v_icache_2way #(
    .ICACHE_KB (DUT_ICACHE_KB),
    .ECC_EN    (DUT_ECC_EN)
  ) u_dut (
    .clk            (clk),
    .rst            (in_rst),
    .icache_en_i    (icache_en_i),
    .cacheable_i    (cacheable_i),
    .inv_all_i      (inv_all_i),
    .inv_va_valid_i (inv_va_valid_i),
    .inv_va_i       (inv_va_i),
    .cpu_m2s_i      (cpu_m2s),
    .cpu_s2m_o      (cpu_s2m),
    .mem_m2s_o      (mem_m2s),
    .mem_s2m_i      (mem_s2m),
    .fi_ecc_sbe_o   (fi_ecc_sbe),
    .fi_ecc_dbe_o   (fi_ecc_dbe),
    .fi_fsm_err_o   (fi_fsm_err)
  );

  // -------------------------------------------------------------------------
  // Helpers
  // -------------------------------------------------------------------------
  function automatic logic [2:0] ref_cwf_word(
    input logic [2:0] crit_word,
    input logic [2:0] beat
  );
    if (crit_word == 3'd0) begin
      return beat;
    end else if (!beat[2]) begin
      return {crit_word[2], (crit_word[1:0] + beat[1:0])};
    end else begin
      return {~crit_word[2], beat[1:0]};
    end
  endfunction

  // Symbolic backing-memory constants & watch-line version
  logic [31:0]          sym_salt_q = 32'h0;
  logic                 watch_nonsec_q = 1'b0;
  logic [31:LINE_OFF_W] watch_line_q = '0;
  logic                 watch_ver_q = 1'b0;
  logic [SET_W-1:0]     obs_set_q = '0;
  logic [ADDR_TAG_W-3:0] obs_tag_hi_q = '0;

  function automatic logic [31:0] ref_mem_word(
    input logic        nonsec,
    input logic [31:2] word_addr,
    input logic        ver
  );
    logic is_watch;
    logic [31:0] raw;
    is_watch = (nonsec == watch_nonsec_q) && (word_addr[31:5] == watch_line_q);
    raw = {nonsec, word_addr, (is_watch ? ver : 1'b0)};
    return raw ^ sym_salt_q;
  endfunction

  // -------------------------------------------------------------------------
  // Independent Shadow Reference State
  // -------------------------------------------------------------------------
  typedef enum logic [2:0] {
    SH_IDLE        = 3'd0,
    SH_LOOKUP      = 3'd1,
    SH_MISS_REQ    = 3'd2,
    SH_REFILL      = 3'd3,
    SH_REFILL_WAIT = 3'd4,
    SH_INVAL       = 3'd5,
    SH_BYPASS_REQ  = 3'd6,
    SH_BYPASS_WAIT = 3'd7
  } sh_state_e;

  sh_state_e            sh_state_q = SH_IDLE;
  logic [NUM_SETS-1:0]  sh_valid [0:1];
  logic [NUM_SETS-1:0]  sh_plru_q = '0;
  // Unreset shadow tag+ver memories (valid bits are reset, keeping SMT arrays compact)
  // Format: {ver (1b), nonsec (1b), tag_addr (ADDR_TAG_W)}
  localparam int unsigned SH_TAG_W = 2 + ADDR_TAG_W;
  logic [SH_TAG_W-1:0]  sh_tag_mem_0 [0:NUM_SETS-1];
  logic [SH_TAG_W-1:0]  sh_tag_mem_1 [0:NUM_SETS-1];

  // CPU bus stability / protocol shadow
  logic      sh_rst_prev_q = 1'b1;
  logic      sh_cpu_hready_prev_q = 1'b1;
  ahb5_resp_e sh_cpu_hresp_prev_q = AHB_RESP_OKAY;
  ahb5_m2s_t sh_cpu_m2s_prev_q = AHB5_M2S_IDLE;
  logic      sh_cpu_dp_active_q = 1'b0;
  logic      sh_cpu_dp_write_q = 1'b0;
  logic [31:0] sh_cpu_hwdata_prev_q = 32'h0;
  logic      sh_cpu_err_cyc1_q = 1'b0;
  logic      sh_cpu_saw_mem_q = 1'b0;
  logic [31:0] sh_dp_addr_q = 32'h0;
  logic      sh_dp_nonsec_q = 1'b0;
  logic      sh_dp_write_q = 1'b0;
  ahb5_size_e sh_dp_size_q = AHB_SZ_WORD;
  logic      sh_dp_bypass_q = 1'b0;

  // Memory bus shadow
  logic      sh_mem_hready_prev_q = 1'b1;
  ahb5_resp_e sh_mem_hresp_prev_q = AHB_RESP_OKAY;
  ahb5_m2s_t sh_mem_m2s_prev_q = AHB5_M2S_IDLE;
  logic      sh_mem_dp_active_q = 1'b0;
  logic [31:0] sh_mem_dp_addr_q = 32'h0;
  logic      sh_mem_dp_nonsec_q = 1'b0;
  logic      sh_mem_dp_write_q = 1'b0;
  logic      sh_mem_err_cyc1_q = 1'b0;

  // Independent icache FSM shadow
  ahb5_m2s_t            sh_req_q = AHB5_M2S_IDLE;
  logic                 sh_req_bypass_q = 1'b0;
  ahb5_m2s_t            sh_hold_q = AHB5_M2S_IDLE;
  logic                 sh_hold_valid_q = 1'b0;
  logic                 sh_hold_bypass_q = 1'b0;
  logic                 sh_inv_pend_q = 1'b0;
  logic [31:LINE_OFF_W] sh_inv_pend_addr_q = '0;
  logic [31:LINE_OFF_W] sh_inv_exec_addr_q = '0;
  logic [1:0]           sh_err_cyc_q = 2'b00;
  logic                 sh_resp_active_q = 1'b0;
  logic                 sh_resp_hexokay_q = 1'b0;
  logic [31:0]          sh_resp_rdata_q = 32'h0;
  logic [31:0]          sh_cwf_rdata_q = 32'h0;
  logic [31:0]          sh_bypass_wdata_q = 32'h0;
  logic                 sh_refill_way_q = 1'b0;
  logic [2:0]           sh_refill_addr_beat_q = 3'd0;
  logic [2:0]           sh_refill_data_beat_q = 3'd0;
  logic                 sh_refill_aborted_q = 1'b0;
  logic                 sh_refill_ver_q = 1'b0;

  logic                 sh_prev_inv_all_q = 1'b0;
  logic                 sh_prev_was_inval_q = 1'b0;
  logic [SET_W-1:0]     sh_prev_inv_set_q = '0;
  logic [ADDR_TAG_W-1:0] sh_prev_inv_tag_q = '0;
  logic [NUM_SETS-1:0]  sh_pre_inv_v0_q = '0;
  logic [NUM_SETS-1:0]  sh_pre_inv_v1_q = '0;

  // Black-box invalidation tracking for IC_02
  // sh_watch_must_miss_q: set on inv_all or on posedge after inv_va pulse
  // (plus immediately when inv_va preempts into IC_INVAL).
  // sh_dp_must_miss_q captures whether the currently completing CPU fetch
  // was accepted after an invalidation without an intervening clean refill.
  logic sh_watch_must_miss_q = 1'b1;
  logic sh_watch_inv_va_seen_q = 1'b0;
  logic sh_dp_must_miss_q = 1'b1;

  // Combinational helpers for shadow model & assumptions
  logic cpu_active;
  logic cpu_is_bypass;
  logic sh_launch_inval_idle;
  logic sh_launch_inval_hit;
  logic sh_v0, sh_v1, sh_hit0, sh_hit1, sh_hit, sh_victim;
  logic [SET_W-1:0] sh_req_set;
  logic [ADDR_TAG_W-1:0] sh_req_tag;
  logic [2:0] sh_req_word;
  logic [SET_W-1:0] sh_inv_set;
  logic [ADDR_TAG_W-1:0] sh_inv_tag;
  logic sh_watch_refill_active;

  assign cpu_active    = ahb5_is_active(cpu_m2s.htrans);
  assign cpu_is_bypass = (!icache_en_i) || (!cacheable_i) ||
                         cpu_m2s.hwrite || (cpu_m2s.hsize != AHB_SZ_WORD);

  logic [SH_TAG_W-1:0] sh_req_t0, sh_req_t1, sh_inv_t0, sh_inv_t1, sh_obs_t0, sh_obs_t1;
  logic [SH_TAG_W-1:0] sh_dp_t0, sh_dp_t1;
  logic [SET_W-1:0]    sh_dp_set;
  logic [ADDR_TAG_W-1:0] sh_dp_tag;

  assign sh_req_set  = sh_req_q.haddr[SET_MSB:LINE_OFF_W];
  assign sh_req_tag  = sh_req_q.haddr[31:TAG_LSB];
  assign sh_req_word = sh_req_q.haddr[4:2];
  assign sh_inv_set  = sh_inv_exec_addr_q[SET_MSB:LINE_OFF_W];
  assign sh_inv_tag  = sh_inv_exec_addr_q[31:TAG_LSB];
  assign sh_dp_set   = sh_dp_addr_q[SET_MSB:LINE_OFF_W];
  assign sh_dp_tag   = sh_dp_addr_q[31:TAG_LSB];

  assign sh_req_t0   = sh_tag_mem_0[sh_req_set];
  assign sh_req_t1   = sh_tag_mem_1[sh_req_set];
  assign sh_inv_t0   = sh_tag_mem_0[sh_inv_set];
  assign sh_inv_t1   = sh_tag_mem_1[sh_inv_set];
  assign sh_obs_t0   = sh_tag_mem_0[obs_set_q];
  assign sh_obs_t1   = sh_tag_mem_1[obs_set_q];
  assign sh_dp_t0    = sh_tag_mem_0[sh_dp_set];
  assign sh_dp_t1    = sh_tag_mem_1[sh_dp_set];

  assign sh_v0   = sh_valid[0][sh_req_set];
  assign sh_v1   = sh_valid[1][sh_req_set];
  assign sh_hit0 = sh_v0 && (sh_req_t0[ADDR_TAG_W] == sh_req_q.hnonsec) &&
                   (sh_req_t0[ADDR_TAG_W-1:0] == sh_req_tag);
  assign sh_hit1 = sh_v1 && (sh_req_t1[ADDR_TAG_W] == sh_req_q.hnonsec) &&
                   (sh_req_t1[ADDR_TAG_W-1:0] == sh_req_tag) && (!sh_hit0);
  assign sh_hit  = sh_hit0 || sh_hit1;
  assign sh_victim = (!sh_v0) ? 1'b0 : ((!sh_v1) ? 1'b1 : sh_plru_q[sh_req_set]);

  assign sh_launch_inval_idle = (sh_state_q == SH_IDLE) && (sh_err_cyc_q != 2'b01) &&
                                (sh_inv_pend_q || (!cpu_active && inv_va_valid_i));
  assign sh_launch_inval_hit  = (sh_state_q == SH_LOOKUP) && sh_hit &&
                                (sh_inv_pend_q || inv_va_valid_i);

  assign sh_watch_refill_active =
    ((sh_state_q == SH_MISS_REQ) || (sh_state_q == SH_REFILL) || (sh_state_q == SH_REFILL_WAIT)) &&
    (sh_req_q.hnonsec == watch_nonsec_q) && (sh_req_q.haddr[31:5] == watch_line_q);

  // -------------------------------------------------------------------------
  // Protocol & Environment Assumptions (AMBA AHB5 Master/Slave + 1-deep inv_va)
  // -------------------------------------------------------------------------
  always_comb begin
    if (f_past_valid && !in_rst) begin
      // 1. AMBA AHB5 CPU master alignment & supported bus sizes (32-bit bus)
      if (cpu_active) begin
        assume((cpu_m2s.hsize == AHB_SZ_BYTE) ||
               (cpu_m2s.hsize == AHB_SZ_HALF) ||
               (cpu_m2s.hsize == AHB_SZ_WORD));
        if (cpu_m2s.hsize == AHB_SZ_WORD) assume(cpu_m2s.haddr[1:0] == 2'b00);
        if (cpu_m2s.hsize == AHB_SZ_HALF) assume(cpu_m2s.haddr[0]   == 1'b0);
      end

      // 2. AMBA AHB5 CPU master wait-state stability
      if (!sh_cpu_hready_prev_q) begin
        if (ahb5_is_active(sh_cpu_m2s_prev_q.htrans)) begin
          if (sh_cpu_hresp_prev_q == AHB_RESP_OKAY) begin
            assume(cpu_m2s.htrans    == sh_cpu_m2s_prev_q.htrans);
            assume(cpu_m2s.haddr     == sh_cpu_m2s_prev_q.haddr);
            assume(cpu_m2s.hwrite    == sh_cpu_m2s_prev_q.hwrite);
            assume(cpu_m2s.hsize     == sh_cpu_m2s_prev_q.hsize);
            assume(cpu_m2s.hburst    == sh_cpu_m2s_prev_q.hburst);
            assume(cpu_m2s.hprot     == sh_cpu_m2s_prev_q.hprot);
            assume(cpu_m2s.hmastlock == sh_cpu_m2s_prev_q.hmastlock);
            assume(cpu_m2s.hnonsec   == sh_cpu_m2s_prev_q.hnonsec);
            assume(cpu_m2s.hexcl     == sh_cpu_m2s_prev_q.hexcl);
            assume(cpu_m2s.hmaster   == sh_cpu_m2s_prev_q.hmaster);
          end else begin
            // On Cycle 2 of ERROR, master may hold or cancel to IDLE
            assume((cpu_m2s.htrans == AHB_IDLE) ||
                   ((cpu_m2s.htrans    == sh_cpu_m2s_prev_q.htrans) &&
                    (cpu_m2s.haddr     == sh_cpu_m2s_prev_q.haddr) &&
                    (cpu_m2s.hwrite    == sh_cpu_m2s_prev_q.hwrite) &&
                    (cpu_m2s.hsize     == sh_cpu_m2s_prev_q.hsize) &&
                    (cpu_m2s.hburst    == sh_cpu_m2s_prev_q.hburst) &&
                    (cpu_m2s.hprot     == sh_cpu_m2s_prev_q.hprot) &&
                    (cpu_m2s.hmastlock == sh_cpu_m2s_prev_q.hmastlock) &&
                    (cpu_m2s.hnonsec   == sh_cpu_m2s_prev_q.hnonsec) &&
                    (cpu_m2s.hexcl     == sh_cpu_m2s_prev_q.hexcl) &&
                    (cpu_m2s.hmaster   == sh_cpu_m2s_prev_q.hmaster)));
          end
        end else if (sh_cpu_m2s_prev_q.htrans == AHB_BUSY) begin
          assume(cpu_m2s.htrans == AHB_BUSY);
          assume(cpu_m2s.haddr  == sh_cpu_m2s_prev_q.haddr);
          assume(cpu_m2s.hwrite == sh_cpu_m2s_prev_q.hwrite);
          assume(cpu_m2s.hsize  == sh_cpu_m2s_prev_q.hsize);
        end
        if (sh_cpu_dp_write_q) begin
          assume(cpu_m2s.hwdata == sh_cpu_hwdata_prev_q);
        end
      end

      // 3. AMBA AHB5 Memory slave protocol & backing memory data
      if (!sh_mem_dp_active_q) begin
        assume(mem_s2m.hresp == AHB_RESP_OKAY);
      end else if (sh_mem_err_cyc1_q) begin
        assume((mem_s2m.hresp == AHB_RESP_ERROR) && mem_s2m.hready);
      end else if (mem_s2m.hresp == AHB_RESP_ERROR) begin
        assume(!mem_s2m.hready);
      end

`ifndef FV_MODE_PROVE
      if (sh_mem_dp_active_q && !sh_mem_dp_write_q && mem_s2m.hready &&
          (mem_s2m.hresp == AHB_RESP_OKAY)) begin
        assume(mem_s2m.hrdata == ref_mem_word(sh_mem_dp_nonsec_q, sh_mem_dp_addr_q[31:2], watch_ver_q));
      end

      // Do not overwrite an unconsumed pending inv_va (no ready backpressure port in RTL)
      if (sh_inv_pend_q && !sh_launch_inval_idle && !sh_launch_inval_hit) begin
        assume(!inv_va_valid_i);
      end

      // Do not mutate backing memory for watch_line_q mid-refill of watch_line_q
      if (sh_watch_refill_active) begin
        assume(!watch_ver_flip_i);
      end

`ifdef FV_MODE_BMC_PLRU
      // Single reset at cycle 0, OKAY memory beats, pipelined NONSEQ stream, and collision-focused
      // Set 0 + 2 tags x 2 security states (4 lines in 2-way set) so depth 37
      // proves 3+ refill 2-way PLRU allocation, eviction & post-eviction lookup quickly (<3 min).
      assume(mem_s2m.hready && (mem_s2m.hresp == AHB_RESP_OKAY));
      assume(icache_en_i && cacheable_i && !inv_all_i && !inv_va_valid_i && !watch_ver_flip_i);
      assume(inv_va_i == 32'h0);
      assume(watch_line_i == 27'h0);
      assume(watch_nonsec_i == 1'b0);
      assume(obs_set_i == 4'h0);
      assume(obs_tag_hi_i == 21'h0);
      assume(sym_salt_i == 32'h0);
      assume(mem_hexokay_i == 1'b0);
      assume(cpu_hwdata_i == 32'h0);
      assume(cpu_m2s.htrans == AHB_NONSEQ);
      assume(!cpu_m2s.hwrite);
      assume(cpu_m2s.hsize == AHB_SZ_WORD);
      assume(cpu_m2s.hburst == AHB_SINGLE);
      assume(cpu_m2s.hprot == 7'b000_0010);
      assume(!cpu_m2s.hmastlock);
      assume(!cpu_m2s.hexcl);
      assume(cpu_m2s.hmaster == 4'h0);
      assume(cpu_m2s.haddr[4:2] == 3'd0);
      assume(cpu_m2s.haddr[SET_MSB:LINE_OFF_W] == 4'd0);
      assume(cpu_m2s.haddr[31:TAG_LSB+1] == 22'd0);
`endif
`ifdef FV_MODE_BMC_PLRU_ERR
      // Error-injected 2-way eviction test: allows AHB_RESP_ERROR on any refill beat
      if (mem_s2m.hresp == AHB_RESP_OKAY) begin
        assume(mem_s2m.hready);
      end
      assume(icache_en_i && cacheable_i && !inv_all_i && !inv_va_valid_i && !watch_ver_flip_i);
      assume(inv_va_i == 32'h0);
      assume(watch_line_i == 27'h0);
      assume(watch_nonsec_i == 1'b0);
      assume(obs_set_i == 4'h0);
      assume(obs_tag_hi_i == 21'h0);
      assume(sym_salt_i == 32'h0);
      assume(mem_hexokay_i == 1'b0);
      assume(cpu_hwdata_i == 32'h0);
      assume((cpu_m2s.htrans == AHB_NONSEQ) || (sh_cpu_hresp_prev_q == AHB_RESP_ERROR));
      if (cpu_active) begin
        assume(!cpu_m2s.hwrite);
        assume(cpu_m2s.hsize == AHB_SZ_WORD);
        assume(cpu_m2s.hburst == AHB_SINGLE);
        assume(cpu_m2s.hprot == 7'b000_0010);
        assume(!cpu_m2s.hmastlock);
        assume(!cpu_m2s.hexcl);
        assume(cpu_m2s.hmaster == 4'h0);
        assume(cpu_m2s.haddr[4:2] == 3'd0);
        assume(cpu_m2s.haddr[SET_MSB:LINE_OFF_W] == 4'd0);
        assume(cpu_m2s.haddr[31:TAG_LSB+1] == 22'd0);
      end
`endif
`ifdef FV_MODE_BMC_ECC1
      if (mem_s2m.hresp == AHB_RESP_OKAY) begin
        assume(mem_s2m.hready);
      end
`endif
`else
      // In inductive prove mode, also assume 1-deep inv_va using DUT pending state
      if (u_dut.inv_va_pend_q && !u_dut.launch_inval_from_idle && !u_dut.launch_inval_from_hit) begin
        assume(!inv_va_valid_i);
      end
`endif
    end
`ifdef FV_MODE_BMC_PLRU
    if (f_past_valid) assume(!in_rst);
`endif
`ifdef FV_MODE_BMC_PLRU_ERR
    if (f_past_valid) assume(!in_rst);
`endif
`ifdef FV_MODE_BMC_ECC1
    if (f_past_valid) assume(!in_rst);
`endif
  end

  // -------------------------------------------------------------------------
  // Shadow State & Golden Cache Model Updates
  // -------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (!f_past_valid) begin
      sym_salt_q     <= sym_salt_i;
      watch_nonsec_q <= watch_nonsec_i;
      watch_line_q   <= watch_line_i;
      obs_set_q      <= obs_set_i;
      obs_tag_hi_q   <= obs_tag_hi_i;
    end

    sh_rst_prev_q <= in_rst;

    if (in_rst) begin
      sh_cpu_hready_prev_q <= 1'b1;
      sh_cpu_hresp_prev_q  <= AHB_RESP_OKAY;
      sh_cpu_m2s_prev_q    <= AHB5_M2S_IDLE;
      sh_cpu_hwdata_prev_q <= 32'h0;

      sh_mem_hready_prev_q <= 1'b1;
      sh_mem_hresp_prev_q  <= AHB_RESP_OKAY;
      sh_mem_m2s_prev_q    <= AHB5_M2S_IDLE;

      watch_ver_q          <= 1'b0;
      sh_state_q           <= SH_IDLE;
      sh_valid[0]          <= {NUM_SETS{1'b0}};
      sh_valid[1]          <= {NUM_SETS{1'b0}};
      sh_plru_q            <= {NUM_SETS{1'b0}};

      sh_cpu_dp_active_q   <= 1'b0;
      sh_cpu_dp_write_q    <= 1'b0;
      sh_cpu_err_cyc1_q    <= 1'b0;
      sh_cpu_saw_mem_q     <= 1'b0;
      sh_dp_addr_q         <= 32'h0;
      sh_dp_nonsec_q       <= 1'b0;
      sh_dp_write_q        <= 1'b0;
      sh_dp_size_q         <= AHB_SZ_WORD;
      sh_dp_bypass_q       <= 1'b0;

      sh_mem_dp_active_q   <= 1'b0;
      sh_mem_dp_addr_q     <= 32'h0;
      sh_mem_dp_nonsec_q   <= 1'b0;
      sh_mem_dp_write_q    <= 1'b0;
      sh_mem_err_cyc1_q    <= 1'b0;

      sh_req_q             <= AHB5_M2S_IDLE;
      sh_req_bypass_q      <= 1'b0;
      sh_hold_q            <= AHB5_M2S_IDLE;
      sh_hold_valid_q      <= 1'b0;
      sh_hold_bypass_q     <= 1'b0;
      sh_inv_pend_q        <= 1'b0;
      sh_inv_pend_addr_q   <= '0;
      sh_inv_exec_addr_q   <= '0;
      sh_err_cyc_q         <= 2'b00;
      sh_resp_active_q     <= 1'b0;
      sh_resp_hexokay_q    <= 1'b0;
      sh_resp_rdata_q      <= 32'h0;
      sh_cwf_rdata_q       <= 32'h0;
      sh_bypass_wdata_q    <= 32'h0;
      sh_refill_way_q      <= 1'b0;
      sh_refill_addr_beat_q <= 3'd0;
      sh_refill_data_beat_q <= 3'd0;
      sh_refill_aborted_q  <= 1'b0;
      sh_refill_ver_q      <= 1'b0;

      sh_prev_inv_all_q    <= 1'b0;
      sh_prev_was_inval_q  <= 1'b0;
      sh_prev_inv_set_q    <= '0;
      sh_prev_inv_tag_q    <= '0;
      sh_pre_inv_v0_q      <= '0;
      sh_pre_inv_v1_q      <= '0;
      sh_watch_must_miss_q    <= 1'b1;
      sh_watch_inv_va_seen_q <= 1'b0;
      sh_dp_must_miss_q       <= 1'b1;
    end else begin
      sh_cpu_hready_prev_q <= cpu_s2m.hready;
      sh_cpu_hresp_prev_q  <= cpu_s2m.hresp;
      sh_cpu_m2s_prev_q    <= cpu_m2s;
      sh_cpu_hwdata_prev_q <= cpu_m2s.hwdata;

      sh_mem_hready_prev_q <= mem_s2m.hready;
      sh_mem_hresp_prev_q  <= mem_s2m.hresp;
      sh_mem_m2s_prev_q    <= mem_m2s;

      if (watch_ver_flip_i) begin
        watch_ver_q <= ~watch_ver_q;
      end

      sh_prev_inv_all_q   <= inv_all_i;
      sh_prev_was_inval_q <= (u_dut.state_q == IC_INVAL);
      sh_prev_inv_set_q   <= u_dut.inv_set;
      sh_prev_inv_tag_q   <= u_dut.inv_tag;
      sh_pre_inv_v0_q     <= u_dut.valid_q[0];
      sh_pre_inv_v1_q     <= u_dut.valid_q[1];

      // CPU data-stage tracker (purely from external cpu_m2s / cpu_s2m / mem_m2s)
      sh_cpu_err_cyc1_q <= sh_cpu_dp_active_q && (cpu_s2m.hresp == AHB_RESP_ERROR) && (!cpu_s2m.hready);
      if (cpu_s2m.hready) begin
        sh_cpu_dp_active_q <= cpu_active;
        sh_cpu_dp_write_q  <= cpu_active && cpu_m2s.hwrite;
        sh_cpu_saw_mem_q   <= 1'b0;
        if (cpu_active) begin
          sh_dp_addr_q      <= cpu_m2s.haddr;
          sh_dp_nonsec_q    <= cpu_m2s.hnonsec;
          sh_dp_write_q     <= cpu_m2s.hwrite;
          sh_dp_size_q      <= cpu_m2s.hsize;
          sh_dp_bypass_q    <= cpu_is_bypass;
          // Must miss if invalidated via inv_all (same cycle or earlier) or strictly after inv_va pulse
          sh_dp_must_miss_q <= sh_watch_must_miss_q || inv_all_i || sh_watch_inv_va_seen_q;
        end
      end else if (sh_cpu_dp_active_q && ahb5_is_active(mem_m2s.htrans)) begin
        sh_cpu_saw_mem_q <= 1'b1;
      end else if (inv_all_i) begin
        sh_dp_must_miss_q <= 1'b1;
      end

      // Memory data-stage tracker (purely from mem_m2s / mem_s2m)
      sh_mem_err_cyc1_q <= sh_mem_dp_active_q && (mem_s2m.hresp == AHB_RESP_ERROR) && (!mem_s2m.hready);
      if (mem_s2m.hready) begin
        sh_mem_dp_active_q <= ahb5_is_active(mem_m2s.htrans);
        if (ahb5_is_active(mem_m2s.htrans)) begin
          sh_mem_dp_addr_q   <= mem_m2s.haddr;
          sh_mem_dp_nonsec_q <= mem_m2s.hnonsec;
          sh_mem_dp_write_q  <= mem_m2s.hwrite;
        end
      end

      // Black-box watch_line invalidation / refill tracker
      if (inv_all_i) begin
        sh_watch_must_miss_q    <= 1'b1;
        sh_watch_inv_va_seen_q <= 1'b0;
      end else begin
        if ((sh_state_q == SH_REFILL_WAIT) && mem_s2m.hready &&
            (mem_s2m.hresp == AHB_RESP_OKAY) && (!sh_refill_aborted_q) &&
            !(sh_inv_pend_q && (sh_inv_pend_addr_q == watch_line_q)) &&
            (sh_req_q.hnonsec == watch_nonsec_q) && (sh_req_q.haddr[31:5] == watch_line_q)) begin
          sh_watch_must_miss_q <= 1'b0;
        end
        if ((sh_state_q == SH_INVAL) && (sh_inv_exec_addr_q == watch_line_q)) begin
          sh_watch_must_miss_q    <= 1'b1;
          sh_watch_inv_va_seen_q <= 1'b0;
        end
        if (inv_va_valid_i && (inv_va_i[31:LINE_OFF_W] == watch_line_q)) begin
          sh_watch_inv_va_seen_q <= 1'b1;
        end
      end

      // Shadow cache invalidations
      if (inv_all_i) begin
        sh_valid[0] <= {NUM_SETS{1'b0}};
        sh_valid[1] <= {NUM_SETS{1'b0}};
      end

      if (sh_launch_inval_idle || sh_launch_inval_hit) begin
        sh_inv_pend_q      <= sh_inv_pend_q && inv_va_valid_i;
        sh_inv_exec_addr_q <= sh_inv_pend_q ? sh_inv_pend_addr_q : inv_va_i[31:LINE_OFF_W];
      end else if (inv_va_valid_i) begin
        sh_inv_pend_q <= 1'b1;
      end

      if (inv_va_valid_i) begin
        sh_inv_pend_addr_q <= inv_va_i[31:LINE_OFF_W];
      end

      if ((sh_state_q == SH_MISS_REQ) || (sh_state_q == SH_REFILL) || (sh_state_q == SH_REFILL_WAIT)) begin
        if (inv_all_i) sh_refill_aborted_q <= 1'b1;
      end

      // Independent Shadow FSM
      case (sh_state_q)
        SH_IDLE: begin
          if (sh_err_cyc_q == 2'b01) begin
            sh_err_cyc_q <= 2'b10;
          end else begin
            sh_err_cyc_q     <= 2'b00;
            sh_resp_active_q <= 1'b0;
            if (sh_launch_inval_idle) begin
              sh_state_q <= SH_INVAL;
              if (cpu_active && sh_inv_pend_q) begin
                sh_hold_valid_q  <= 1'b1;
                sh_hold_q        <= cpu_m2s;
                sh_hold_bypass_q <= cpu_is_bypass;
              end
            end else if (cpu_active) begin
              sh_req_q        <= cpu_m2s;
              sh_req_bypass_q <= cpu_is_bypass;
              sh_state_q      <= cpu_is_bypass ? SH_BYPASS_REQ : SH_LOOKUP;
            end
          end
        end

        SH_LOOKUP: begin
          if (sh_hit) begin
            if (!inv_all_i) begin
              sh_plru_q[sh_req_set] <= sh_hit0 ? 1'b1 : 1'b0;
            end
            if (sh_launch_inval_hit) begin
              sh_state_q <= SH_INVAL;
              if (cpu_active) begin
                sh_hold_valid_q  <= 1'b1;
                sh_hold_q        <= cpu_m2s;
                sh_hold_bypass_q <= cpu_is_bypass;
              end
            end else if (cpu_active) begin
              sh_req_q        <= cpu_m2s;
              sh_req_bypass_q <= cpu_is_bypass;
              sh_state_q      <= cpu_is_bypass ? SH_BYPASS_REQ : SH_LOOKUP;
            end else begin
              sh_state_q <= SH_IDLE;
            end
          end else begin
            // Patched DUT invalidates victim way immediately on miss refill allocation
            if (!inv_all_i) begin
              sh_valid[sh_victim][sh_req_set] <= 1'b0;
            end
            sh_refill_way_q       <= sh_victim;
            sh_refill_addr_beat_q <= 3'd0;
            sh_refill_data_beat_q <= 3'd0;
            sh_refill_aborted_q   <= 1'b0;
            sh_state_q            <= SH_MISS_REQ;
          end
        end

        SH_MISS_REQ: begin
          if (mem_s2m.hready) begin
            sh_refill_addr_beat_q <= 3'd1;
            sh_refill_data_beat_q <= 3'd0;
            sh_refill_ver_q       <= watch_ver_q;
            sh_state_q            <= SH_REFILL;
          end
        end

        SH_REFILL: begin
          if (mem_s2m.hready) begin
            if (mem_s2m.hresp == AHB_RESP_ERROR) begin
              if (sh_refill_data_beat_q == 3'd0) begin
                sh_err_cyc_q <= 2'b01;
              end else begin
                sh_resp_active_q  <= 1'b1;
                sh_resp_hexokay_q <= 1'b0;
                sh_resp_rdata_q   <= sh_cwf_rdata_q;
              end
              sh_state_q <= SH_IDLE;
            end else begin
              if (sh_refill_data_beat_q == 3'd0) begin
                sh_cwf_rdata_q <= mem_s2m.hrdata;
              end
              sh_refill_data_beat_q <= sh_refill_data_beat_q + 3'd1;
              sh_refill_addr_beat_q <= sh_refill_addr_beat_q + 3'd1;
              if (sh_refill_data_beat_q == 3'd6) begin
                sh_state_q <= SH_REFILL_WAIT;
              end
            end
          end
        end

        SH_REFILL_WAIT: begin
          if (mem_s2m.hready) begin
            sh_resp_active_q  <= 1'b1;
            sh_resp_hexokay_q <= 1'b0;
            sh_resp_rdata_q   <= sh_cwf_rdata_q;
            if ((mem_s2m.hresp == AHB_RESP_OKAY) && (!sh_refill_aborted_q) && (!inv_all_i)) begin
              sh_valid[sh_refill_way_q][sh_req_set] <= 1'b1;
              if (!sh_refill_way_q) begin
                sh_tag_mem_0[sh_req_set] <= {sh_refill_ver_q, sh_req_q.hnonsec, sh_req_tag};
              end else begin
                sh_tag_mem_1[sh_req_set] <= {sh_refill_ver_q, sh_req_q.hnonsec, sh_req_tag};
              end
              sh_plru_q[sh_req_set] <= ~sh_refill_way_q;
            end
            sh_state_q <= SH_IDLE;
          end
        end

        SH_INVAL: begin
          if (!inv_all_i) begin
            if (sh_valid[0][sh_inv_set] && (sh_inv_t0[ADDR_TAG_W-1:0] == sh_inv_tag)) begin
              sh_valid[0][sh_inv_set] <= 1'b0;
            end
            if (sh_valid[1][sh_inv_set] && (sh_inv_t1[ADDR_TAG_W-1:0] == sh_inv_tag)) begin
              sh_valid[1][sh_inv_set] <= 1'b0;
            end
          end
          if (sh_hold_valid_q) begin
            sh_hold_valid_q <= 1'b0;
            sh_req_q        <= sh_hold_q;
            sh_req_bypass_q <= sh_hold_bypass_q;
            sh_state_q      <= sh_hold_bypass_q ? SH_BYPASS_REQ : SH_LOOKUP;
          end else begin
            sh_state_q <= SH_IDLE;
          end
        end

        SH_BYPASS_REQ: begin
          if (mem_s2m.hready) begin
            sh_bypass_wdata_q <= cpu_m2s.hwdata;
            sh_state_q        <= SH_BYPASS_WAIT;
          end
        end

        SH_BYPASS_WAIT: begin
          if (mem_s2m.hready) begin
            if (mem_s2m.hresp == AHB_RESP_ERROR) begin
              sh_err_cyc_q <= 2'b01;
            end else begin
              sh_resp_active_q  <= 1'b1;
              sh_resp_hexokay_q <= mem_s2m.hexokay;
              sh_resp_rdata_q   <= mem_s2m.hrdata;
            end
            sh_state_q <= SH_IDLE;
          end
        end

        default: begin
          sh_state_q <= SH_IDLE;
        end
      endcase
    end
  end

  function automatic icache_fsm_e sh_to_ic_state(input sh_state_e st);
    case (st)
      SH_IDLE:        return IC_IDLE;
      SH_LOOKUP:      return IC_LOOKUP;
      SH_MISS_REQ:    return IC_MISS_REQ;
      SH_REFILL:      return IC_REFILL;
      SH_REFILL_WAIT: return IC_REFILL_WAIT;
      SH_INVAL:       return IC_INVAL;
      SH_BYPASS_REQ:  return IC_BYPASS_REQ;
      SH_BYPASS_WAIT: return IC_BYPASS_WAIT;
      default:        return IC_IDLE;
    endcase
  endfunction

  // -------------------------------------------------------------------------
  // Combinational & Sequential Formal Assertions
  // -------------------------------------------------------------------------
  ahb5_s2m_t exp_cpu_s2m;
  always_comb begin
    exp_cpu_s2m = AHB5_S2M_IDLE;
    if (sh_state_q == SH_IDLE) begin
      exp_cpu_s2m.hrdata  = sh_resp_active_q ? sh_resp_rdata_q : 32'h0;
      exp_cpu_s2m.hready  = (sh_err_cyc_q != 2'b01);
      exp_cpu_s2m.hresp   = (sh_err_cyc_q != 2'b00) ? AHB_RESP_ERROR : AHB_RESP_OKAY;
      exp_cpu_s2m.hexokay = sh_resp_active_q ? sh_resp_hexokay_q : 1'b0;
    end else if (sh_state_q == SH_LOOKUP) begin
      exp_cpu_s2m.hrdata  = sh_hit ? ref_mem_word(sh_req_q.hnonsec, sh_req_q.haddr[31:2],
                                                  sh_hit0 ? sh_req_t0[ADDR_TAG_W+1]
                                                          : sh_req_t1[ADDR_TAG_W+1])
                                   : 32'h0;
      exp_cpu_s2m.hready  = sh_hit;
      exp_cpu_s2m.hresp   = AHB_RESP_OKAY;
      exp_cpu_s2m.hexokay = 1'b0;
    end else begin
      exp_cpu_s2m.hready  = 1'b0;
    end
  end

  logic dut_dp_active;
  assign dut_dp_active =
    (u_dut.state_q == IC_LOOKUP) || (u_dut.state_q == IC_MISS_REQ) ||
    (u_dut.state_q == IC_REFILL) || (u_dut.state_q == IC_REFILL_WAIT) ||
    (u_dut.state_q == IC_BYPASS_REQ) || (u_dut.state_q == IC_BYPASS_WAIT) ||
    ((u_dut.state_q == IC_INVAL) && u_dut.hold_valid_q) ||
    ((u_dut.state_q == IC_IDLE) && (u_dut.resp_active_q || (u_dut.cpu_err_cyc_q != 2'b00)));

  always_comb begin
    if (f_past_valid && !in_rst) begin
      // Structural hardened FSM & inductive tracking invariants
      assert(icache_fsm_is_valid(u_dut.state_q));
      assert(!fi_fsm_err);
      assert(u_dut.cpu_err_cyc_q != 2'b11);
      assert(!(u_dut.resp_active_q && (u_dut.cpu_err_cyc_q != 2'b00)));
      if (u_dut.state_q != IC_IDLE) begin
        assert(!u_dut.resp_active_q);
        assert(u_dut.cpu_err_cyc_q == 2'b00);
      end
      if (u_dut.hold_valid_q) begin
        assert(u_dut.state_q == IC_INVAL);
      end
      if (u_dut.state_q == IC_REFILL) begin
        assert(u_dut.refill_data_beat_q <= 3'd6);
        assert(u_dut.refill_addr_beat_q == (u_dut.refill_data_beat_q + 3'd1));
      end

      // Inductive bus-tracker invariants
      assert(sh_mem_dp_active_q ==
             ((u_dut.state_q == IC_REFILL) ||
              (u_dut.state_q == IC_REFILL_WAIT) ||
              (u_dut.state_q == IC_BYPASS_WAIT)));
      assert(sh_cpu_dp_active_q == dut_dp_active);
      assert(sh_cpu_err_cyc1_q == ((u_dut.state_q == IC_IDLE) && (u_dut.cpu_err_cyc_q == 2'b10)));
      if (sh_mem_err_cyc1_q) begin
        assert(sh_mem_dp_active_q);
      end

      // IC_01: HNONSEC / World-ID tag isolation (unbounded combinational check in IC_LOOKUP)
      if (u_dut.state_q == IC_LOOKUP) begin
        assert(!(u_dut.way0_hit && u_dut.way1_hit));
        if (u_dut.way0_hit) begin
          assert(u_dut.v0_lookup);
          assert(u_dut.tag_rdata[0][TAG_BITS-1] == u_dut.req_nonsec_q);
          assert(u_dut.tag_rdata[0][ADDR_TAG_W-1:0] == u_dut.req_tag_q);
        end
        if (u_dut.way1_hit) begin
          assert(u_dut.v1_lookup);
          assert(u_dut.tag_rdata[1][TAG_BITS-1] == u_dut.req_nonsec_q);
          assert(u_dut.tag_rdata[1][ADDR_TAG_W-1:0] == u_dut.req_tag_q);
        end
        // Explicit Secure vs Non-Secure non-aliasing check
        if (u_dut.req_nonsec_q == 1'b0) begin
          if (u_dut.v0_lookup && (u_dut.tag_rdata[0][TAG_BITS-1] == 1'b1)) assert(!u_dut.way0_hit);
          if (u_dut.v1_lookup && (u_dut.tag_rdata[1][TAG_BITS-1] == 1'b1)) assert(!u_dut.way1_hit);
        end else begin
          if (u_dut.v0_lookup && (u_dut.tag_rdata[0][TAG_BITS-1] == 1'b0)) assert(!u_dut.way0_hit);
          if (u_dut.v1_lookup && (u_dut.tag_rdata[1][TAG_BITS-1] == 1'b0)) assert(!u_dut.way1_hit);
        end
      end

      // IC_03: C-AHB5 protocol, HNONSEC propagation, and bypass forwarding
      if (u_dut.state_q == IC_MISS_REQ) begin
        assert(mem_m2s.htrans == AHB_NONSEQ);
        assert(!mem_m2s.hwrite);
        assert(mem_m2s.hsize == AHB_SZ_WORD);
        assert(mem_m2s.hburst == ((u_dut.req_word_q == 3'd0) ? AHB_INCR8 : AHB_WRAP4));
        assert(mem_m2s.haddr == {u_dut.req_addr_q[31:5], u_dut.req_word_q, 2'b00});
        assert(mem_m2s.hnonsec == u_dut.req_nonsec_q);
        assert(mem_m2s.hprot == u_dut.req_hprot_q);
        assert(mem_m2s.hmaster == u_dut.req_master_q);
        assert(!mem_m2s.hmastlock);
        assert(!mem_m2s.hexcl);
      end else if (u_dut.state_q == IC_REFILL) begin
        if (mem_s2m.hresp == AHB_RESP_ERROR) begin
          assert(mem_m2s.htrans == AHB_IDLE);
        end else begin
          assert(mem_m2s.htrans == (((u_dut.req_word_q != 3'd0) && (u_dut.refill_addr_beat_q == 3'd4)) ?
                                    AHB_NONSEQ : AHB_SEQ));
        end
        assert(!mem_m2s.hwrite);
        assert(mem_m2s.hsize == AHB_SZ_WORD);
        assert(mem_m2s.hburst == ((u_dut.req_word_q == 3'd0) ? AHB_INCR8 : AHB_WRAP4));
        assert(mem_m2s.haddr == {u_dut.req_addr_q[31:5], ref_cwf_word(u_dut.req_word_q, u_dut.refill_addr_beat_q), 2'b00});
        assert(mem_m2s.hnonsec == u_dut.req_nonsec_q);
        assert(mem_m2s.hprot == u_dut.req_hprot_q);
        assert(mem_m2s.hmaster == u_dut.req_master_q);
        assert(!mem_m2s.hmastlock);
        assert(!mem_m2s.hexcl);
      end else if (u_dut.state_q == IC_BYPASS_REQ) begin
        assert(mem_m2s.htrans == AHB_NONSEQ);
        assert(mem_m2s.hburst == AHB_SINGLE);
        assert(mem_m2s.haddr == u_dut.req_addr_q);
        assert(mem_m2s.hwrite == u_dut.req_write_q);
        assert(mem_m2s.hsize == u_dut.req_size_q);
        assert(mem_m2s.hnonsec == u_dut.req_nonsec_q);
        assert(mem_m2s.hprot == u_dut.req_hprot_q);
        assert(mem_m2s.hmastlock == u_dut.req_mastlock_q);
        assert(mem_m2s.hexcl == u_dut.req_excl_q);
        assert(mem_m2s.hmaster == u_dut.req_master_q);
      end else begin
        assert(mem_m2s.htrans == AHB_IDLE);
      end

      // Bypass never writes Tag or Data SRAM
      if ((u_dut.state_q == IC_BYPASS_REQ) || (u_dut.state_q == IC_BYPASS_WAIT)) begin
        assert(!u_dut.tag_we[0] && !u_dut.tag_we[1]);
        assert(!u_dut.data_we[0] && !u_dut.data_we[1]);
      end

      // AMBA AHB5 CPU slave 2-cycle ERROR well-formedness
      if (cpu_s2m.hresp == AHB_RESP_ERROR) begin
        assert((!cpu_s2m.hready && !sh_cpu_err_cyc1_q) || (cpu_s2m.hready && sh_cpu_err_cyc1_q));
      end
      if (sh_cpu_err_cyc1_q) begin
        assert((cpu_s2m.hresp == AHB_RESP_ERROR) && cpu_s2m.hready);
      end

      // C-AHB5 master address-stage stability while memory HREADY=0 (and no live ERROR canceling burst)
      if (!sh_rst_prev_q && !sh_mem_hready_prev_q && ahb5_is_active(sh_mem_m2s_prev_q.htrans) &&
          (sh_mem_hresp_prev_q == AHB_RESP_OKAY) && (mem_s2m.hresp == AHB_RESP_OKAY)) begin
        assert((u_dut.state_q == IC_MISS_REQ) || (u_dut.state_q == IC_REFILL) ||
               (u_dut.state_q == IC_BYPASS_REQ));
        assert(mem_m2s.htrans    == sh_mem_m2s_prev_q.htrans);
        assert(mem_m2s.haddr     == sh_mem_m2s_prev_q.haddr);
        assert(mem_m2s.hwrite    == sh_mem_m2s_prev_q.hwrite);
        assert(mem_m2s.hsize     == sh_mem_m2s_prev_q.hsize);
        assert(mem_m2s.hburst    == sh_mem_m2s_prev_q.hburst);
        assert(mem_m2s.hprot     == sh_mem_m2s_prev_q.hprot);
        assert(mem_m2s.hmastlock == sh_mem_m2s_prev_q.hmastlock);
        assert(mem_m2s.hnonsec   == sh_mem_m2s_prev_q.hnonsec);
        assert(mem_m2s.hexcl     == sh_mem_m2s_prev_q.hexcl);
        assert(mem_m2s.hmaster   == sh_mem_m2s_prev_q.hmaster);
      end
    end
  end

  always @(posedge clk) begin
    if (f_past_valid && !in_rst) begin
      // IC_02 (unbounded): inv_all clears all valid bits in 1 cycle
      if (sh_prev_inv_all_q) begin
        assert(u_dut.valid_q[0] == {NUM_SETS{1'b0}});
        assert(u_dut.valid_q[1] == {NUM_SETS{1'b0}});
      end

      // IC_02 (unbounded): inv_va clears matching way(s) and preserves non-matching sets
      if (sh_prev_was_inval_q && !sh_prev_inv_all_q) begin
        for (int s = 0; s < NUM_SETS; s++) begin
          if (s[SET_W-1:0] != sh_prev_inv_set_q) begin
            assert(u_dut.valid_q[0][s] == sh_pre_inv_v0_q[s]);
            assert(u_dut.valid_q[1][s] == sh_pre_inv_v1_q[s]);
          end
        end
      end

`ifndef FV_MODE_PROVE
      // =====================================================================
      // Full Shadow Model Equivalence & Data Integrity Checks (BMC modes)
      // =====================================================================
      // 1. Golden FSM & bus outputs must match DUT cycle-for-cycle
      assert(u_dut.state_q == sh_to_ic_state(sh_state_q));
      assert(cpu_s2m == exp_cpu_s2m);

      // 2. IC_04: Valid bits & PLRU state must match golden model every cycle
      assert(u_dut.valid_q[0] == sh_valid[0]);
      assert(u_dut.valid_q[1] == sh_valid[1]);
      assert(u_dut.plru_q == sh_plru_q);

      // 3. IC_04: At most one way in a set can ever simultaneously hold same {nonsec, tag}
      if (sh_valid[0][obs_set_q] && sh_valid[1][obs_set_q]) begin
        assert(sh_obs_t0[ADDR_TAG_W:0] != sh_obs_t1[ADDR_TAG_W:0]);
      end

      // 4. IC_01 / IC_02 / IC_04: Black-box data integrity & watch-line invalidation completeness
      if (sh_cpu_dp_active_q && cpu_s2m.hready && !sh_dp_bypass_q && (cpu_s2m.hresp == AHB_RESP_OKAY)) begin
        // Every completed cacheable fetch returns exact backing memory word (using cached version on hit)
        if (!sh_cpu_saw_mem_q) begin
          // Hit path
          assert((sh_valid[0][sh_dp_set] && (sh_dp_t0[ADDR_TAG_W:0] == {sh_dp_nonsec_q, sh_dp_tag})) ||
                 (sh_valid[1][sh_dp_set] && (sh_dp_t1[ADDR_TAG_W:0] == {sh_dp_nonsec_q, sh_dp_tag})));
          // IC_02: An invalidated watch_line MUST NOT hit before clean refill!
          if ((sh_dp_nonsec_q == watch_nonsec_q) && (sh_dp_addr_q[31:5] == watch_line_q)) begin
            assert(!sh_dp_must_miss_q);
          end
        end
      end

      // 5. IC_03: Bypass write forwards exact hwdata to memory
      if (sh_state_q == SH_BYPASS_WAIT) begin
        assert(mem_m2s.hwdata == (sh_req_q.hwrite ? sh_bypass_wdata_q : 32'h0));
      end

      // 6. ECC_EN=1 clean-SRAM check (no false ECC alarms)
      if (DUT_ECC_EN) begin
        assert(!fi_ecc_sbe && !fi_ecc_dbe);
      end
`endif
    end
  end

`ifdef FV_MODE_COVER
  // -------------------------------------------------------------------------
  // Non-Vacuous Reachability Cover Targets (IC_01..04)
  // -------------------------------------------------------------------------
  logic cv_s_hit_q = 1'b0;
  logic cv_ns_hit_q = 1'b0;
  logic cv_saw_incr8_q = 1'b0;
  logic cv_saw_wrap4_q = 1'b0;
  logic cv_saw_bypass_rd_q = 1'b0;
  logic cv_saw_bypass_wr_q = 1'b0;
  logic cv_saw_mid_inv_all_q = 1'b0;
  logic cv_saw_inv_va_hit_q = 1'b0;
  logic cv_saw_plru_evict_q = 1'b0;

  always_ff @(posedge clk) begin
    if (in_rst) begin
      cv_s_hit_q           <= 1'b0;
      cv_ns_hit_q          <= 1'b0;
      cv_saw_incr8_q       <= 1'b0;
      cv_saw_wrap4_q       <= 1'b0;
      cv_saw_bypass_rd_q   <= 1'b0;
      cv_saw_bypass_wr_q   <= 1'b0;
      cv_saw_mid_inv_all_q <= 1'b0;
      cv_saw_inv_va_hit_q <= 1'b0;
      cv_saw_plru_evict_q  <= 1'b0;
    end else begin
      if ((sh_state_q == SH_LOOKUP) && sh_hit && !sh_req_q.hnonsec) cv_s_hit_q <= 1'b1;
      if ((sh_state_q == SH_LOOKUP) && sh_hit &&  sh_req_q.hnonsec) cv_ns_hit_q <= 1'b1;
      if ((sh_state_q == SH_MISS_REQ) && (sh_req_word == 3'd0)) cv_saw_incr8_q <= 1'b1;
      if ((sh_state_q == SH_MISS_REQ) && (sh_req_word != 3'd0)) cv_saw_wrap4_q <= 1'b1;
      if ((sh_state_q == SH_BYPASS_WAIT) && !sh_req_q.hwrite && mem_s2m.hready) cv_saw_bypass_rd_q <= 1'b1;
      if ((sh_state_q == SH_BYPASS_WAIT) &&  sh_req_q.hwrite && mem_s2m.hready) cv_saw_bypass_wr_q <= 1'b1;
      if ((sh_state_q == SH_REFILL) && inv_all_i) cv_saw_mid_inv_all_q <= 1'b1;
      if ((sh_state_q == SH_INVAL) && sh_hold_valid_q) cv_saw_inv_va_hit_q <= 1'b1;
      if ((sh_state_q == SH_LOOKUP) && !sh_hit && sh_v0 && sh_v1 && (sh_victim == 1'b1)) begin
        cv_saw_plru_evict_q <= 1'b1;
      end
    end
  end

  always @(posedge clk) begin
    if (f_past_valid && !in_rst) begin
      // IC_01: S and NS lines coexist in same set at identical VA and both hit
      cover(sh_valid[0][0] && sh_valid[1][0] &&
            (sh_tag_mem_0[0][ADDR_TAG_W-1:0] == sh_tag_mem_1[0][ADDR_TAG_W-1:0]) &&
            (sh_tag_mem_0[0][ADDR_TAG_W] != sh_tag_mem_1[0][ADDR_TAG_W]) &&
            cv_s_hit_q && cv_ns_hit_q);

      // IC_02: Mid-refill inv_all abort + inv_va with held CPU fetch
      cover(cv_saw_mid_inv_all_q && (sh_state_q == SH_IDLE) && !sh_valid[0][0]);
      cover(cv_saw_inv_va_hit_q && (sh_state_q == SH_LOOKUP) && !sh_hit);

      // IC_03: INCR8 refill, 2x WRAP4 CWF refill, bypass read, bypass write, and error propagation
      cover(cv_saw_incr8_q && cv_saw_wrap4_q);
      cover(cv_saw_bypass_rd_q && cv_saw_bypass_wr_q);
      cover(sh_cpu_dp_active_q && cpu_s2m.hready && (cpu_s2m.hresp == AHB_RESP_ERROR));

      // IC_04: Full 2-way PLRU eviction (fill both ways, hit way 0 -> evict way 1 -> way 0 still hits)
      cover(cv_saw_plru_evict_q && (sh_state_q == SH_LOOKUP) && sh_hit0);
    end
  end
`endif

endmodule
