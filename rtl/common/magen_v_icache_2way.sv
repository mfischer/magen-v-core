// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// 2-Way Set-Associative Instruction Cache (default 8 KB: 128 sets x 2 ways x
// 32-byte lines = 8 words/line) with:
//   - Synchronous-read Tag & Data RAMs via magen_v_sram_wrapper (inferred block RAM)
//   - Optional Hsiao (39,32) SECDED ECC protection (ECC_EN=0/1)
//   - FF-based valid & 1-bit PLRU arrays (1-cycle inv_all, 2-cycle inv_va)
//   - Security-domain {hnonsec, tag_addr} tag matching (world alias isolation)
//   - Critical-Word-First (CWF) refill over C-AHB5 (INCR8 / 2x WRAP4)
//   - Transparent bypass on !icache_en_i || !cacheable_i || write || non-word
//   - Hardened Hamming-(8,4) FSM using icache_fsm_e + (* fsm_encoding = "none" *)
//
// SV-2012 subset rules:
//   - Active-high synchronous reset (rst) on control/FSM/valid/PLRU FFs only.
//   - No reset on RAM arrays or wide pure-datapath payload FFs.
//   - Plain case with default: on hardened FSM (never unique case).
//   - Zero combinational loops, no '/' or '%', no '{...} patterns.

module magen_v_icache_2way #(
  parameter int unsigned ICACHE_KB = 8,
  parameter bit          ECC_EN    = 1'b0
) (
  input  logic                clk,
  input  logic                rst,

  // Cache enable, attributes, and cache maintenance pulses
  input  logic                icache_en_i,
  input  logic                cacheable_i,
  input  logic                inv_all_i,
  input  logic                inv_va_valid_i,
  input  logic [31:0]         inv_va_i,

  // CPU / Fetch Side AHB5 Slave Port
  input  ahb5_pkg::ahb5_m2s_t cpu_m2s_i,
  output ahb5_pkg::ahb5_s2m_t cpu_s2m_o,

  // Memory Side C-AHB5 Master Port
  output ahb5_pkg::ahb5_m2s_t mem_m2s_o,
  input  ahb5_pkg::ahb5_s2m_t mem_s2m_i,

  // Fault-Injection & ECC Status
  output logic                fi_ecc_sbe_o,
  output logic                fi_ecc_dbe_o,
  output logic                fi_fsm_err_o
);

  import ahb5_pkg::AHB5_M2S_IDLE;
  import ahb5_pkg::AHB5_S2M_IDLE;
  import ahb5_pkg::AHB_IDLE;
  import ahb5_pkg::AHB_INCR8;
  import ahb5_pkg::AHB_MSTR_CAHB;
  import ahb5_pkg::AHB_NONSEQ;
  import ahb5_pkg::AHB_RESP_ERROR;
  import ahb5_pkg::AHB_RESP_OKAY;
  import ahb5_pkg::AHB_SEQ;
  import ahb5_pkg::AHB_SINGLE;
  import ahb5_pkg::AHB_SZ_WORD;
  import ahb5_pkg::AHB_WRAP4;
  import ahb5_pkg::ahb5_is_active;
  import ahb5_pkg::ahb5_m2s_t;
  import ahb5_pkg::ahb5_size_e;
  import magen_v_fsm_pkg::IC_BYPASS_REQ;
  import magen_v_fsm_pkg::IC_BYPASS_WAIT;
  import magen_v_fsm_pkg::IC_IDLE;
  import magen_v_fsm_pkg::IC_INVAL;
  import magen_v_fsm_pkg::IC_LOOKUP;
  import magen_v_fsm_pkg::IC_MISS_REQ;
  import magen_v_fsm_pkg::IC_REFILL;
  import magen_v_fsm_pkg::IC_REFILL_WAIT;
  import magen_v_fsm_pkg::icache_fsm_e;
  import magen_v_fsm_pkg::icache_fsm_is_valid;

  // -------------------------------------------------------------------------
  // Cache Geometry Parameters (derived without / or %)
  // -------------------------------------------------------------------------
  localparam int unsigned LINE_WORDS    = 8;
  localparam int unsigned WORD_OFF_W    = 3;
  localparam int unsigned NUM_SETS      = (ICACHE_KB > 0) ? (ICACHE_KB * 16) : 16;
  localparam int unsigned SET_W         = $clog2((NUM_SETS > 1) ? NUM_SETS : 2);
  localparam int unsigned WORDS_PER_WAY = NUM_SETS * LINE_WORDS;
  localparam int unsigned DATA_ADDR_W   = SET_W + WORD_OFF_W;
  localparam int unsigned LINE_OFF_W    = 5;
  localparam int unsigned SET_MSB       = LINE_OFF_W + SET_W - 1;
  localparam int unsigned TAG_LSB       = LINE_OFF_W + SET_W;
  localparam int unsigned ADDR_TAG_W    = 32 - TAG_LSB;
  localparam int unsigned TAG_BITS      = 1 + ADDR_TAG_W;
  localparam int unsigned TAG_PAD_W     = 32 - TAG_BITS;

  // -------------------------------------------------------------------------
  // Hardened Control FSM & FF Arrays (Valid + 1-bit PLRU)
  // -------------------------------------------------------------------------
  (* fsm_encoding = "none" *) icache_fsm_e state_q
`ifndef SYNTHESIS
    /*verilator public_flat_rw*/
`endif
    ;
  icache_fsm_e state_d;
  logic        fsm_err_d;
  logic        fi_fsm_err_q;

  // Valid bits and 1-bit PLRU (plru_q[set] = next victim way: 0=Way0, 1=Way1)
  logic [NUM_SETS-1:0] valid_q [0:1];
  logic [NUM_SETS-1:0] plru_q;

  // Control FFs (reset on rst)
  logic                req_write_q;
  ahb5_size_e          req_size_q;
  logic [6:0]          req_hprot_q;
  logic                req_mastlock_q;
  logic                req_nonsec_q;
  logic                req_excl_q;
  logic [3:0]          req_master_q;

  logic                refill_way_q;
  logic [2:0]          refill_addr_beat_q;
  logic [2:0]          refill_data_beat_q;
  logic                refill_inval_abort_q;

  logic                resp_active_q;
  logic                resp_hexokay_q;
  logic [1:0]          cpu_err_cyc_q;

  logic                inv_va_pend_q;
  logic                hold_valid_q;
  logic                hold_icache_en_q;
  logic                hold_cacheable_q;

  // Pure-datapath payload FFs (unreset)
  logic [31:0]         req_addr_q;
  logic [31:0]         bypass_wdata_q;
  logic [31:0]         cwf_rdata_q;
  logic [31:0]         resp_rdata_q;
  logic [31:LINE_OFF_W] inv_va_pend_addr_q;
  logic [31:LINE_OFF_W] inval_exec_addr_q;
  ahb5_m2s_t           hold_m2s_q;

  // -------------------------------------------------------------------------
  // Critical-Word-First Word Offset Mapping (INCR8 at word 0, 2x WRAP4 else)
  // -------------------------------------------------------------------------
  function automatic logic [2:0] cwf_word_offset(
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

  // -------------------------------------------------------------------------
  // Tag & Data RAMs (magen_v_sram_wrapper -> inferred block RAM + Hsiao SECDED)
  // -------------------------------------------------------------------------
  logic                   tag_en       [0:1];
  logic                   tag_we       [0:1];
  logic [SET_W-1:0]       tag_addr     [0:1];
  logic [31:0]            tag_wdata;
  logic [31:0]            tag_rdata    [0:1];
  logic                   tag_rvalid   [0:1];
  logic                   tag_ready    [0:1];
  logic                   tag_sbe      [0:1];
  logic                   tag_dbe      [0:1];

  logic                   data_en      [0:1];
  logic                   data_we      [0:1];
  logic [DATA_ADDR_W-1:0] data_addr    [0:1];
  logic [31:0]            data_wdata;
  logic [31:0]            data_rdata   [0:1];
  logic                   data_rvalid  [0:1];
  logic                   data_ready   [0:1];
  logic                   data_sbe     [0:1];
  logic                   data_dbe     [0:1];

  magen_v_sram_wrapper #(
    .DEPTH_WORDS (NUM_SETS),
    .ECC_EN      (ECC_EN),
    .INIT_FILE   ("")
  ) u_tag_w0 (
    .clk       (clk),
    .rst       (rst),
    .en_i      (tag_en[0]),
    .we_i      (tag_we[0]),
    .wstrb_i   (4'b1111),
    .addr_i    (tag_addr[0]),
    .wdata_i   (tag_wdata),
    .rd_en_i   (1'b0),
    .rd_addr_i ({SET_W{1'b0}}),
    .rdata_o   (tag_rdata[0]),
    .rvalid_o  (tag_rvalid[0]),
    .ready_o   (tag_ready[0]),
    .ecc_sbe_o (tag_sbe[0]),
    .ecc_dbe_o (tag_dbe[0])
`ifndef SYNTHESIS
`ifdef SIM_FI
    , .fi_inj_en_i   (1'b0)
    , .fi_inj_addr_i ({SET_W{1'b0}})
    , .fi_inj_mask_i (39'h0)
`endif
`endif
  );

  magen_v_sram_wrapper #(
    .DEPTH_WORDS (NUM_SETS),
    .ECC_EN      (ECC_EN),
    .INIT_FILE   ("")
  ) u_tag_w1 (
    .clk       (clk),
    .rst       (rst),
    .en_i      (tag_en[1]),
    .we_i      (tag_we[1]),
    .wstrb_i   (4'b1111),
    .addr_i    (tag_addr[1]),
    .wdata_i   (tag_wdata),
    .rd_en_i   (1'b0),
    .rd_addr_i ({SET_W{1'b0}}),
    .rdata_o   (tag_rdata[1]),
    .rvalid_o  (tag_rvalid[1]),
    .ready_o   (tag_ready[1]),
    .ecc_sbe_o (tag_sbe[1]),
    .ecc_dbe_o (tag_dbe[1])
`ifndef SYNTHESIS
`ifdef SIM_FI
    , .fi_inj_en_i   (1'b0)
    , .fi_inj_addr_i ({SET_W{1'b0}})
    , .fi_inj_mask_i (39'h0)
`endif
`endif
  );

  magen_v_sram_wrapper #(
    .DEPTH_WORDS (WORDS_PER_WAY),
    .ECC_EN      (ECC_EN),
    .INIT_FILE   ("")
  ) u_data_w0 (
    .clk       (clk),
    .rst       (rst),
    .en_i      (data_en[0]),
    .we_i      (data_we[0]),
    .wstrb_i   (4'b1111),
    .addr_i    (data_addr[0]),
    .wdata_i   (data_wdata),
    .rd_en_i   (1'b0),
    .rd_addr_i ({DATA_ADDR_W{1'b0}}),
    .rdata_o   (data_rdata[0]),
    .rvalid_o  (data_rvalid[0]),
    .ready_o   (data_ready[0]),
    .ecc_sbe_o (data_sbe[0]),
    .ecc_dbe_o (data_dbe[0])
`ifndef SYNTHESIS
`ifdef SIM_FI
    , .fi_inj_en_i   (1'b0)
    , .fi_inj_addr_i ({DATA_ADDR_W{1'b0}})
    , .fi_inj_mask_i (39'h0)
`endif
`endif
  );

  magen_v_sram_wrapper #(
    .DEPTH_WORDS (WORDS_PER_WAY),
    .ECC_EN      (ECC_EN),
    .INIT_FILE   ("")
  ) u_data_w1 (
    .clk       (clk),
    .rst       (rst),
    .en_i      (data_en[1]),
    .we_i      (data_we[1]),
    .wstrb_i   (4'b1111),
    .addr_i    (data_addr[1]),
    .wdata_i   (data_wdata),
    .rd_en_i   (1'b0),
    .rd_addr_i ({DATA_ADDR_W{1'b0}}),
    .rdata_o   (data_rdata[1]),
    .rvalid_o  (data_rvalid[1]),
    .ready_o   (data_ready[1]),
    .ecc_sbe_o (data_sbe[1]),
    .ecc_dbe_o (data_dbe[1])
`ifndef SYNTHESIS
`ifdef SIM_FI
    , .fi_inj_en_i   (1'b0)
    , .fi_inj_addr_i ({DATA_ADDR_W{1'b0}})
    , .fi_inj_mask_i (39'h0)
`endif
`endif
  );

  // -------------------------------------------------------------------------
  // Combinational Lookup, Victim Selection, RAM Control & Bus Driving
  // -------------------------------------------------------------------------
  logic [SET_W-1:0]       req_set_q;
  logic [ADDR_TAG_W-1:0]  req_tag_q;
  logic [2:0]             req_word_q;
  logic [SET_W-1:0]       inv_set;
  logic [ADDR_TAG_W-1:0]  inv_tag;

  logic                   v0_lookup, v1_lookup;
  logic                   tag_sbe_0, tag_dbe_0, tag_sbe_1, tag_dbe_1;
  logic                   way0_tag_match, way1_tag_match;
  logic                   way0_hit, way1_hit;
  logic                   data_hit_sbe, data_hit_dbe;
  logic                   lookup_hit;
  logic                   victim_way;

  logic                   inval_v0, inval_v1;
  logic                   inval_tag_sbe, inval_tag_dbe;
  logic                   inval_match_0, inval_match_1;

  logic                   cpu_active;
  logic                   cpu_is_bypass;
  logic                   hold_is_bypass;
  logic                   launch_inval_from_idle;
  logic                   launch_inval_from_hit;
  logic [2:0]             refill_req_word;
  logic                   mem_err_live;

  assign req_set_q  = req_addr_q[SET_MSB:LINE_OFF_W];
  assign req_tag_q  = req_addr_q[31:TAG_LSB];
  assign req_word_q = req_addr_q[4:2];
  assign inv_set    = inval_exec_addr_q[SET_MSB:LINE_OFF_W];
  assign inv_tag    = inval_exec_addr_q[31:TAG_LSB];

  assign cpu_active      = ahb5_is_active(cpu_m2s_i.htrans);
  assign cpu_is_bypass   = (!icache_en_i) || (!cacheable_i) ||
                           cpu_m2s_i.hwrite || (cpu_m2s_i.hsize != AHB_SZ_WORD);
  assign hold_is_bypass  = (!hold_icache_en_q) || (!hold_cacheable_q) ||
                           hold_m2s_q.hwrite || (hold_m2s_q.hsize != AHB_SZ_WORD);
  assign refill_req_word = cwf_word_offset(req_word_q, refill_addr_beat_q);
  assign mem_err_live    = (mem_s2m_i.hresp == AHB_RESP_ERROR);

  // Lookup & Victim Selection + Next-State & BRAM Control (no cpu_s2m_o/mem_m2s_o drivers)
  always_comb begin
    logic [SET_W-1:0]       rd_set_sel;
    logic [DATA_ADDR_W-1:0] rd_data_sel;
    logic [SET_W-1:0]       inval_rd_set;
    logic [2:0]             refill_wr_word;
    logic                   state_valid;

    // Defaults at top of always_comb (zero latches)
    state_d       = state_q;
    fsm_err_d     = 1'b0;
    state_valid   = icache_fsm_is_valid(state_q);

    v0_lookup     = valid_q[0][req_set_q];
    v1_lookup     = valid_q[1][req_set_q];
    tag_sbe_0     = ECC_EN && v0_lookup && tag_sbe[0];
    tag_dbe_0     = ECC_EN && v0_lookup && tag_dbe[0];
    tag_sbe_1     = ECC_EN && v1_lookup && tag_sbe[1];
    tag_dbe_1     = ECC_EN && v1_lookup && tag_dbe[1];

    way0_tag_match = v0_lookup && (!tag_dbe_0) &&
                     (tag_rdata[0][TAG_BITS-1:0] == {req_nonsec_q, req_tag_q});
    way1_tag_match = v1_lookup && (!tag_dbe_1) &&
                     (tag_rdata[1][TAG_BITS-1:0] == {req_nonsec_q, req_tag_q});

    way0_hit      = way0_tag_match;
    way1_hit      = way1_tag_match && (!way0_tag_match);

    data_hit_sbe  = ECC_EN && ((way0_hit && data_sbe[0]) || (way1_hit && data_sbe[1]));
    data_hit_dbe  = ECC_EN && ((way0_hit && data_dbe[0]) || (way1_hit && data_dbe[1]));
    lookup_hit    = (way0_hit || way1_hit) && (!data_hit_dbe);

    if (tag_dbe_0 || (way0_hit && data_dbe[0])) begin
      victim_way = 1'b0;
    end else if (tag_dbe_1 || (way1_hit && data_dbe[1])) begin
      victim_way = 1'b1;
    end else if (!v0_lookup) begin
      victim_way = 1'b0;
    end else if (!v1_lookup) begin
      victim_way = 1'b1;
    end else begin
      victim_way = plru_q[req_set_q];
    end

    // inv_va tag compare during IC_INVAL
    inval_v0      = valid_q[0][inv_set];
    inval_v1      = valid_q[1][inv_set];
    inval_tag_sbe = ECC_EN && ((inval_v0 && tag_sbe[0]) || (inval_v1 && tag_sbe[1]));
    inval_tag_dbe = ECC_EN && ((inval_v0 && tag_dbe[0]) || (inval_v1 && tag_dbe[1]));
    inval_match_0 = inval_v0 && (!ECC_EN || !tag_dbe[0]) &&
                    (tag_rdata[0][ADDR_TAG_W-1:0] == inv_tag);
    inval_match_1 = inval_v1 && (!ECC_EN || !tag_dbe[1]) &&
                    (tag_rdata[1][ADDR_TAG_W-1:0] == inv_tag);

    // Next-cycle RAM read selects
    inval_rd_set  = inv_va_pend_q ? inv_va_pend_addr_q[SET_MSB:LINE_OFF_W] :
                                    inv_va_i[SET_MSB:LINE_OFF_W];
    rd_set_sel    = cpu_m2s_i.haddr[SET_MSB:LINE_OFF_W];
    rd_data_sel   = cpu_m2s_i.haddr[SET_MSB:2];

    launch_inval_from_idle = (state_q == IC_IDLE) && (cpu_err_cyc_q != 2'b01) &&
                             (inv_va_pend_q || (!cpu_active && inv_va_valid_i));
    launch_inval_from_hit  = (state_q == IC_LOOKUP) && lookup_hit &&
                             (inv_va_pend_q || inv_va_valid_i);

    tag_en[0]   = 1'b0;
    tag_en[1]   = 1'b0;
    tag_we[0]   = 1'b0;
    tag_we[1]   = 1'b0;
    tag_addr[0] = {SET_W{1'b0}};
    tag_addr[1] = {SET_W{1'b0}};
    tag_wdata   = {{TAG_PAD_W{1'b0}}, req_nonsec_q, req_tag_q};

    data_en[0]   = 1'b0;
    data_en[1]   = 1'b0;
    data_we[0]   = 1'b0;
    data_we[1]   = 1'b0;
    data_addr[0] = {DATA_ADDR_W{1'b0}};
    data_addr[1] = {DATA_ADDR_W{1'b0}};
    data_wdata   = mem_s2m_i.hrdata;

    refill_wr_word = cwf_word_offset(req_word_q, refill_data_beat_q);

    if (!state_valid) begin
      fsm_err_d = 1'b1;
    end

    case (state_q)
      IC_IDLE: begin
        if (cpu_err_cyc_q == 2'b01) begin
          state_d = IC_IDLE;
        end else begin
          // Unconditionally read tag/data SRAMs (we=0) so cpu_active/redirect/bypass
          // never gate BRAM ENARDEN; FSM still checks cpu_active & cpu_is_bypass.
          tag_en[0]    = 1'b1;
          tag_en[1]    = 1'b1;
          tag_addr[0]  = launch_inval_from_idle ? inval_rd_set : rd_set_sel;
          tag_addr[1]  = launch_inval_from_idle ? inval_rd_set : rd_set_sel;
          data_en[0]   = 1'b1;
          data_en[1]   = 1'b1;
          data_addr[0] = rd_data_sel;
          data_addr[1] = rd_data_sel;

          if (launch_inval_from_idle) begin
            state_d = IC_INVAL;
          end else if (cpu_active) begin
            if (cpu_is_bypass) begin
              state_d = IC_BYPASS_REQ;
            end else begin
              state_d = IC_LOOKUP;
            end
          end
        end
      end

      IC_LOOKUP: begin
        // Keep next-cycle tag/data SRAM reads unconditional (we=0) during IC_LOOKUP
        // to break u_ex_ctrl -> u_fetch -> u_icache BRAM ENARDEN/WEA timing paths.
        tag_en[0]    = 1'b1;
        tag_en[1]    = 1'b1;
        tag_addr[0]  = launch_inval_from_hit ? inval_rd_set : rd_set_sel;
        tag_addr[1]  = launch_inval_from_hit ? inval_rd_set : rd_set_sel;
        data_en[0]   = 1'b1;
        data_en[1]   = 1'b1;
        data_addr[0] = rd_data_sel;
        data_addr[1] = rd_data_sel;

        if (lookup_hit) begin
          if (launch_inval_from_hit) begin
            state_d = IC_INVAL;
          end else if (cpu_active) begin
            if (cpu_is_bypass) begin
              state_d = IC_BYPASS_REQ;
            end else begin
              state_d = IC_LOOKUP;
            end
          end else begin
            state_d = IC_IDLE;
          end
        end else begin
          state_d = IC_MISS_REQ;
        end
      end

      IC_MISS_REQ: begin
        if (mem_s2m_i.hready) begin
          state_d = IC_REFILL;
        end
      end

      IC_REFILL: begin
        if (mem_s2m_i.hready) begin
          if (mem_err_live) begin
            state_d = IC_IDLE;
          end else begin
            data_en[refill_way_q]   = 1'b1;
            data_we[refill_way_q]   = 1'b1;
            data_addr[refill_way_q] = {req_set_q, refill_wr_word};
            if (refill_data_beat_q == 3'd6) begin
              state_d = IC_REFILL_WAIT;
            end
          end
        end
      end

      IC_REFILL_WAIT: begin
        if (mem_s2m_i.hready) begin
          if (!mem_err_live) begin
            data_en[refill_way_q]   = 1'b1;
            data_we[refill_way_q]   = 1'b1;
            data_addr[refill_way_q] = {req_set_q, cwf_word_offset(req_word_q, 3'd7)};
            tag_en[refill_way_q]    = 1'b1;
            tag_we[refill_way_q]    = 1'b1;
            tag_addr[refill_way_q]  = req_set_q;
          end
          state_d = IC_IDLE;
        end
      end

      IC_INVAL: begin
        if (hold_valid_q) begin
          if (hold_is_bypass) begin
            state_d = IC_BYPASS_REQ;
          end else begin
            tag_en[0]    = 1'b1;
            tag_en[1]    = 1'b1;
            tag_addr[0]  = hold_m2s_q.haddr[SET_MSB:LINE_OFF_W];
            tag_addr[1]  = hold_m2s_q.haddr[SET_MSB:LINE_OFF_W];
            data_en[0]   = 1'b1;
            data_en[1]   = 1'b1;
            data_addr[0] = hold_m2s_q.haddr[SET_MSB:2];
            data_addr[1] = hold_m2s_q.haddr[SET_MSB:2];
            state_d      = IC_LOOKUP;
          end
        end else begin
          state_d = IC_IDLE;
        end
      end

      IC_BYPASS_REQ: begin
        if (mem_s2m_i.hready) begin
          state_d = IC_BYPASS_WAIT;
        end
      end

      IC_BYPASS_WAIT: begin
        if (mem_s2m_i.hready) begin
          state_d = IC_IDLE;
        end
      end

      default: begin
        fsm_err_d = 1'b1;
        state_d   = IC_IDLE;
      end
    endcase
  end

  // Pure FF / Lookup Output Drivers (no dependency on cpu_m2s_i or mem_s2m_i.hready)
  always_comb begin
    cpu_s2m_o    = AHB5_S2M_IDLE;
    mem_m2s_o    = AHB5_M2S_IDLE;
    fi_ecc_sbe_o = 1'b0;
    fi_ecc_dbe_o = 1'b0;

    case (state_q)
      IC_IDLE: begin
        cpu_s2m_o.hready  = (cpu_err_cyc_q != 2'b01);
        cpu_s2m_o.hresp   = (cpu_err_cyc_q != 2'b00) ? AHB_RESP_ERROR : AHB_RESP_OKAY;
        cpu_s2m_o.hrdata  = resp_active_q ? resp_rdata_q : 32'h0000_0000;
        cpu_s2m_o.hexokay = resp_active_q ? resp_hexokay_q : 1'b0;
      end

      IC_LOOKUP: begin
        fi_ecc_sbe_o      = tag_sbe_0 || tag_sbe_1 || data_hit_sbe;
        fi_ecc_dbe_o      = tag_dbe_0 || tag_dbe_1 || data_hit_dbe;
        cpu_s2m_o.hready  = lookup_hit;
        cpu_s2m_o.hresp   = AHB_RESP_OKAY;
        cpu_s2m_o.hrdata  = lookup_hit ? (way0_hit ? data_rdata[0] : data_rdata[1]) : 32'h0000_0000;
        cpu_s2m_o.hexokay = 1'b0;
      end

      IC_MISS_REQ: begin
        cpu_s2m_o.hready    = 1'b0;
        mem_m2s_o.haddr     = {req_addr_q[31:5], req_word_q, 2'b00};
        mem_m2s_o.htrans    = AHB_NONSEQ;
        mem_m2s_o.hwrite    = 1'b0;
        mem_m2s_o.hsize     = AHB_SZ_WORD;
        mem_m2s_o.hburst    = (req_word_q == 3'd0) ? AHB_INCR8 : AHB_WRAP4;
        mem_m2s_o.hprot     = req_hprot_q;
        mem_m2s_o.hmastlock = 1'b0;
        mem_m2s_o.hnonsec   = req_nonsec_q;
        mem_m2s_o.hexcl     = 1'b0;
        mem_m2s_o.hmaster   = req_master_q;
      end

      IC_REFILL: begin
        cpu_s2m_o.hready    = 1'b0;
        mem_m2s_o.haddr     = {req_addr_q[31:5], refill_req_word, 2'b00};
        mem_m2s_o.htrans    = mem_err_live ? AHB_IDLE :
                              (((req_word_q != 3'd0) && (refill_addr_beat_q == 3'd4)) ?
                               AHB_NONSEQ : AHB_SEQ);
        mem_m2s_o.hwrite    = 1'b0;
        mem_m2s_o.hsize     = AHB_SZ_WORD;
        mem_m2s_o.hburst    = (req_word_q == 3'd0) ? AHB_INCR8 : AHB_WRAP4;
        mem_m2s_o.hprot     = req_hprot_q;
        mem_m2s_o.hmastlock = 1'b0;
        mem_m2s_o.hnonsec   = req_nonsec_q;
        mem_m2s_o.hexcl     = 1'b0;
        mem_m2s_o.hmaster   = req_master_q;
      end

      IC_REFILL_WAIT: begin
        cpu_s2m_o.hready = 1'b0;
      end

      IC_INVAL: begin
        fi_ecc_sbe_o     = inval_tag_sbe;
        fi_ecc_dbe_o     = inval_tag_dbe;
        cpu_s2m_o.hready = 1'b0;
      end

      IC_BYPASS_REQ: begin
        cpu_s2m_o.hready    = 1'b0;
        mem_m2s_o.haddr     = req_addr_q;
        mem_m2s_o.htrans    = AHB_NONSEQ;
        mem_m2s_o.hwrite    = req_write_q;
        mem_m2s_o.hsize     = req_size_q;
        mem_m2s_o.hburst    = AHB_SINGLE;
        mem_m2s_o.hprot     = req_hprot_q;
        mem_m2s_o.hmastlock = req_mastlock_q;
        mem_m2s_o.hnonsec   = req_nonsec_q;
        mem_m2s_o.hexcl     = req_excl_q;
        mem_m2s_o.hmaster   = req_master_q;
        mem_m2s_o.hwdata    = 32'h0000_0000;
      end

      IC_BYPASS_WAIT: begin
        cpu_s2m_o.hready = 1'b0;
        mem_m2s_o.hwdata = req_write_q ? bypass_wdata_q : 32'h0000_0000;
      end

      default: begin
        cpu_s2m_o.hready = 1'b0;
      end
    endcase
  end

  // -------------------------------------------------------------------------
  // Sequential Control, Valid/PLRU FFs & Hardened FSM Update
  // -------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      state_q              <= IC_IDLE;
      fi_fsm_err_q         <= 1'b0;
      valid_q[0]           <= {NUM_SETS{1'b0}};
      valid_q[1]           <= {NUM_SETS{1'b0}};
      plru_q               <= {NUM_SETS{1'b0}};
      req_write_q          <= 1'b0;
      req_size_q           <= AHB_SZ_WORD;
      req_hprot_q          <= 7'b000_0010;
      req_mastlock_q       <= 1'b0;
      req_nonsec_q         <= 1'b0;
      req_excl_q           <= 1'b0;
      req_master_q         <= AHB_MSTR_CAHB;
      refill_way_q         <= 1'b0;
      refill_addr_beat_q   <= 3'd0;
      refill_data_beat_q   <= 3'd0;
      refill_inval_abort_q <= 1'b0;
      resp_active_q        <= 1'b0;
      resp_hexokay_q       <= 1'b0;
      cpu_err_cyc_q        <= 2'b00;
      inv_va_pend_q        <= 1'b0;
      hold_valid_q         <= 1'b0;
      hold_icache_en_q     <= 1'b0;
      hold_cacheable_q     <= 1'b0;
    end else begin
      state_q <= state_d;
      if (fsm_err_d) begin
        fi_fsm_err_q <= 1'b1;
      end

      // 1-cycle inv_all clears all valid bits immediately
      if (inv_all_i) begin
        valid_q[0] <= {NUM_SETS{1'b0}};
        valid_q[1] <= {NUM_SETS{1'b0}};
      end

      // Track pending inv_va if received while busy (or while launching another inv_va)
      if (launch_inval_from_idle || launch_inval_from_hit) begin
        inv_va_pend_q <= inv_va_pend_q && inv_va_valid_i;
      end else if (inv_va_valid_i) begin
        inv_va_pend_q <= 1'b1;
      end

      // Abort refill validation if inv_all fires mid-refill
      if ((state_q == IC_MISS_REQ) || (state_q == IC_REFILL) || (state_q == IC_REFILL_WAIT)) begin
        if (inv_all_i) begin
          refill_inval_abort_q <= 1'b1;
        end
      end

      case (state_q)
        IC_IDLE: begin
          if (cpu_err_cyc_q == 2'b01) begin
            cpu_err_cyc_q <= 2'b10;
          end else begin
            cpu_err_cyc_q <= 2'b00;
            resp_active_q <= 1'b0;

            if (launch_inval_from_idle) begin
              if (cpu_active && inv_va_pend_q) begin
                hold_valid_q     <= 1'b1;
                hold_icache_en_q <= icache_en_i;
                hold_cacheable_q <= cacheable_i;
              end
            end else if (cpu_active) begin
              req_write_q    <= cpu_m2s_i.hwrite;
              req_size_q     <= cpu_m2s_i.hsize;
              req_hprot_q    <= cpu_m2s_i.hprot;
              req_mastlock_q <= cpu_m2s_i.hmastlock;
              req_nonsec_q   <= cpu_m2s_i.hnonsec;
              req_excl_q     <= cpu_m2s_i.hexcl;
              req_master_q   <= cpu_m2s_i.hmaster;
            end
          end
        end

        IC_LOOKUP: begin
          // Invalidate any way with Tag or hitting-Data ECC DBE
          if (!inv_all_i) begin
            if (tag_dbe_0 || (way0_hit && data_dbe[0])) begin
              valid_q[0][req_set_q] <= 1'b0;
            end
            if (tag_dbe_1 || (way1_hit && data_dbe[1])) begin
              valid_q[1][req_set_q] <= 1'b0;
            end
          end

          if (lookup_hit) begin
            if (!inv_all_i) begin
              plru_q[req_set_q] <= way0_hit ? 1'b1 : 1'b0;
            end
            if (launch_inval_from_hit) begin
              if (cpu_active) begin
                hold_valid_q     <= 1'b1;
                hold_icache_en_q <= icache_en_i;
                hold_cacheable_q <= cacheable_i;
              end
            end else if (cpu_active) begin
              req_write_q    <= cpu_m2s_i.hwrite;
              req_size_q     <= cpu_m2s_i.hsize;
              req_hprot_q    <= cpu_m2s_i.hprot;
              req_mastlock_q <= cpu_m2s_i.hmastlock;
              req_nonsec_q   <= cpu_m2s_i.hnonsec;
              req_excl_q     <= cpu_m2s_i.hexcl;
              req_master_q   <= cpu_m2s_i.hmaster;
            end
          end else begin
            valid_q[victim_way][req_set_q] <= 1'b0; // Invalidate victim before partial overwrite
            refill_way_q                   <= victim_way;
            refill_addr_beat_q             <= 3'd0;
            refill_data_beat_q             <= 3'd0;
            refill_inval_abort_q           <= 1'b0;
          end
        end

        IC_MISS_REQ: begin
          if (mem_s2m_i.hready) begin
            refill_addr_beat_q <= 3'd1;
            refill_data_beat_q <= 3'd0;
          end
        end

        IC_REFILL: begin
          if (mem_s2m_i.hready) begin
            if (mem_s2m_i.hresp == AHB_RESP_ERROR) begin
              if (refill_data_beat_q == 3'd0) begin
                cpu_err_cyc_q <= 2'b01;
              end else begin
                resp_active_q  <= 1'b1;
                resp_hexokay_q <= 1'b0;
              end
            end else begin
              refill_data_beat_q <= refill_data_beat_q + 3'd1;
              refill_addr_beat_q <= refill_addr_beat_q + 3'd1;
            end
          end
        end

        IC_REFILL_WAIT: begin
          if (mem_s2m_i.hready) begin
            resp_active_q  <= 1'b1;
            resp_hexokay_q <= 1'b0;
            if ((mem_s2m_i.hresp == AHB_RESP_OKAY) && (!refill_inval_abort_q) && (!inv_all_i)) begin
              valid_q[refill_way_q][req_set_q] <= 1'b1;
              plru_q[req_set_q]                <= ~refill_way_q;
            end
          end
        end

        IC_INVAL: begin
          if (!inv_all_i) begin
            if (inval_match_0 || (ECC_EN && inval_v0 && tag_dbe[0])) begin
              valid_q[0][inv_set] <= 1'b0;
            end
            if (inval_match_1 || (ECC_EN && inval_v1 && tag_dbe[1])) begin
              valid_q[1][inv_set] <= 1'b0;
            end
          end
          if (hold_valid_q) begin
            hold_valid_q   <= 1'b0;
            req_write_q    <= hold_m2s_q.hwrite;
            req_size_q     <= hold_m2s_q.hsize;
            req_hprot_q    <= hold_m2s_q.hprot;
            req_mastlock_q <= hold_m2s_q.hmastlock;
            req_nonsec_q   <= hold_m2s_q.hnonsec;
            req_excl_q     <= hold_m2s_q.hexcl;
            req_master_q   <= hold_m2s_q.hmaster;
          end
        end

        IC_BYPASS_REQ: begin
          // Wait for memory address phase grant
        end

        IC_BYPASS_WAIT: begin
          if (mem_s2m_i.hready) begin
            if (mem_s2m_i.hresp == AHB_RESP_ERROR) begin
              cpu_err_cyc_q <= 2'b01;
            end else begin
              resp_active_q  <= 1'b1;
              resp_hexokay_q <= mem_s2m_i.hexokay;
            end
          end
        end

        default: begin
          cpu_err_cyc_q <= 2'b00;
          resp_active_q <= 1'b0;
          hold_valid_q  <= 1'b0;
        end
      endcase
    end
  end

  // Pure-datapath payload FFs (no reset)
  always_ff @(posedge clk) begin
    if (launch_inval_from_idle || launch_inval_from_hit) begin
      inval_exec_addr_q <= inv_va_pend_q ? inv_va_pend_addr_q : inv_va_i[31:LINE_OFF_W];
    end
    if (inv_va_valid_i) begin
      inv_va_pend_addr_q <= inv_va_i[31:LINE_OFF_W];
    end

    if ((state_q == IC_IDLE) && (cpu_err_cyc_q != 2'b01)) begin
      if (launch_inval_from_idle && cpu_active && inv_va_pend_q) begin
        hold_m2s_q <= cpu_m2s_i;
      end else if (!launch_inval_from_idle && cpu_active) begin
        req_addr_q <= cpu_m2s_i.haddr;
      end
    end else if ((state_q == IC_LOOKUP) && lookup_hit) begin
      if (launch_inval_from_hit && cpu_active) begin
        hold_m2s_q <= cpu_m2s_i;
      end else if (!launch_inval_from_hit && cpu_active) begin
        req_addr_q <= cpu_m2s_i.haddr;
      end
    end else if ((state_q == IC_INVAL) && hold_valid_q) begin
      req_addr_q <= hold_m2s_q.haddr;
    end

    if ((state_q == IC_REFILL) && mem_s2m_i.hready) begin
      if (mem_s2m_i.hresp == AHB_RESP_ERROR) begin
        if (refill_data_beat_q != 3'd0) begin
          resp_rdata_q <= cwf_rdata_q;
        end
      end else if (refill_data_beat_q == 3'd0) begin
        cwf_rdata_q <= mem_s2m_i.hrdata;
      end
    end else if ((state_q == IC_REFILL_WAIT) && mem_s2m_i.hready) begin
      resp_rdata_q <= cwf_rdata_q;
    end else if ((state_q == IC_BYPASS_WAIT) && mem_s2m_i.hready &&
                 (mem_s2m_i.hresp == AHB_RESP_OKAY)) begin
      resp_rdata_q <= mem_s2m_i.hrdata;
    end

    if ((state_q == IC_BYPASS_REQ) && mem_s2m_i.hready) begin
      bypass_wdata_q <= cpu_m2s_i.hwdata;
    end
  end

  assign fi_fsm_err_o = fi_fsm_err_q;

`ifdef VERILATOR
  /* verilator lint_off UNUSEDSIGNAL */
  logic _unused_icache;
  assign _unused_icache = &{
    1'b0,
    cpu_m2s_i.hburst,
    inv_va_i[LINE_OFF_W-1:0],
    tag_rdata[0][31:TAG_BITS], tag_rdata[1][31:TAG_BITS],
    tag_rvalid[0], tag_rvalid[1], tag_ready[0], tag_ready[1],
    data_rvalid[0], data_rvalid[1], data_ready[0], data_ready[1],
    hold_m2s_q.htrans, hold_m2s_q.hburst, hold_m2s_q.hwdata
  };
  /* verilator lint_on UNUSEDSIGNAL */
`endif

endmodule
