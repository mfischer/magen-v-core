// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Magen V Lite V Stage 1 Instruction Fetch Unit (RV32IMC):
//   - 4-entry 16-bit halfword prefetch/aligner buffer over C-AHB5
//   - Seamless mixed 16-bit RVC and 32-bit instructions (incl. word-boundary span)
//   - Samples init_pc_i on reset release (defaults to RESET_PC during reset)
//   - Standard AMBA 5 AHB5 1-cycle address->data pipelining (0-bubble streaming)
//   - Combinational PMP check propagation and redirect/flush squashing
//
// SV-2012 subset rules:
//   - Active-high synchronous reset on control/valid/pointer FFs only.
//   - No reset on wide datapath payload FFs (pf_hw_q, ex_pc_q, ex_insn_q).

module mgvl_fetch #(
  parameter logic [31:0] RESET_PC = 32'h0000_0000
) (
  input  logic                     clk,
  input  logic                     rst,

  // Boot PC (sampled on reset release)
  input  logic [31:0]              init_pc_i,

  // C-AHB5 Instruction Bus Master
  output ahb5_pkg::ahb5_m2s_t      cahb_m2s_o,
  input  ahb5_pkg::ahb5_s2m_t      cahb_s2m_i,

  // Current privilege / debug / RISC-V Worlds state for PMP, HPROT & HNONSEC
  input  rv_isa_pkg::rv_priv_e     cur_priv_i,
  input  logic                     debug_mode_i,
  input  logic                     cur_wid_i,

  // Redirect / Pause Controls from Stage 2
  input  logic                     redirect_valid_i,
  input  logic [31:1]              redirect_pc_i,
  input  logic                     fetch_pause_i,

  // PMP Pre-Fetch Check Port
  output rv_isa_pkg::rv_pmp_req_t  if_pmp_req_o,
  input  rv_isa_pkg::rv_pmp_resp_t if_pmp_resp_i,

  // IF -> EX Pipeline Register Outputs
  output logic                     ex_valid_o,
  output logic [31:0]              ex_pc_o,
  output logic [31:0]              ex_insn_o,
  output logic [2:0]               ex_len_o,
  output logic                     ex_is_rvc_o,
  output logic                     ex_fetch_err_o,
  output logic                     ex_pmp_err_o,
  output logic [31:0]              ex_fault_addr_o,
  input  logic                     ex_ready_i
);

  import ahb5_pkg::AHB_IDLE;
  import ahb5_pkg::AHB_MSTR_CAHB;
  import ahb5_pkg::AHB_NONSEQ;
  import ahb5_pkg::AHB_RESP_OKAY;
  import ahb5_pkg::AHB_SINGLE;
  import ahb5_pkg::AHB_SZ_WORD;
  import rv_isa_pkg::RV_PRIV_M;
  import rv_isa_pkg::rv_priv_e;

  // Boot state
  logic        boot_pend_q;

  // 4-entry 16-bit prefetch queue
  logic [15:0] pf_hw_q [0:3];
  logic [3:0]  pf_err_q;
  logic [3:0]  pf_pmp_err_q;
  logic [2:0]  pf_count_q;
  logic [31:2] pf_fetch_addr_q;
  logic [31:1] pf_pc_q;
  logic        pf_skip_lo_q;

  // Registered AHB5 address phase (breaks combinational redirect/CLIC -> bus path)
  logic        addr_active_q;
  logic [31:2] addr_word_q;
  logic        addr_skip_lo_q;
  logic        addr_squash_q;
  logic        addr_priv_q;
  logic        addr_wid_q;

  // AHB5 data stage tracker (1-cycle addr->data pipeline)
  logic        data_active_q;
  logic        data_squash_q;
  logic        data_skip_lo_q;

  // IF/EX pipeline register
  logic        ex_valid_q;
  logic [31:0] ex_pc_q;
  logic [31:0] ex_insn_q;
  logic [2:0]  ex_len_q;
  logic        ex_is_rvc_q;
  logic        ex_fetch_err_q;
  logic        ex_pmp_err_q;
  logic [31:0] ex_fault_addr_q;

  // Combinational signals
  logic        hready;
  logic        hresp_err;
  logic [2:0]  inflight_hw;
  logic        want_fetch;
  logic        pmp_deny;
  logic        synth_pmp_push;
  logic        launch_addr;
  logic        bus_data_done;

  logic [15:0] comb_hw [0:3];
  logic [3:0]  comb_err;
  logic [3:0]  comb_pmp_err;
  logic [2:0]  comb_cnt;
  logic        push_bus;
  logic        first_is_32;
  logic        first_has_err;
  logic [2:0]  need_cnt;
  logic        can_issue;
  logic        ex_take;
  logic [2:0]  pop_cnt;

  assign hready        = cahb_s2m_i.hready;
  assign hresp_err     = (cahb_s2m_i.hresp != AHB_RESP_OKAY);
  assign bus_data_done = data_active_q && hready;

  // PMP check always targets the registered fetch word address (no combo loop)
  assign if_pmp_req_o.addr       = {pf_fetch_addr_q, 2'b00};
  assign if_pmp_req_o.size       = 2'b10;
  assign if_pmp_req_o.is_exec    = 1'b1;
  assign if_pmp_req_o.is_write   = 1'b0;
  assign if_pmp_req_o.priv       = cur_priv_i;
  assign if_pmp_req_o.debug_mode = debug_mode_i;

  assign pmp_deny = if_pmp_resp_i.fault;

  // -------------------------------------------------------------------------
  // Combinational Queue Merge, Pop, and New Fetch Decision
  // -------------------------------------------------------------------------
  always_comb begin
    // Step 1: start with current queue contents
    for (int i = 0; i < 4; i++) begin
      comb_hw[i] = pf_hw_q[i];
    end
    comb_err     = pf_err_q;
    comb_pmp_err = pf_pmp_err_q;
    comb_cnt     = pf_count_q;

    // Step 2: push completing AHB5 data phase (exact 1-cycle addr->data)
    push_bus = (!redirect_valid_i) && (!boot_pend_q) && bus_data_done && (!data_squash_q);

    if (push_bus && (comb_cnt < 3'd4)) begin
      if (data_skip_lo_q) begin
        comb_hw[comb_cnt[1:0]]      = cahb_s2m_i.hrdata[31:16];
        comb_err[comb_cnt[1:0]]     = hresp_err;
        comb_pmp_err[comb_cnt[1:0]] = 1'b0;
        comb_cnt                    = comb_cnt + 3'd1;
      end else if (comb_cnt <= 3'd2) begin
        comb_hw[comb_cnt[1:0]]             = cahb_s2m_i.hrdata[15:0];
        comb_err[comb_cnt[1:0]]            = hresp_err;
        comb_pmp_err[comb_cnt[1:0]]        = 1'b0;
        comb_hw[comb_cnt[1:0] + 2'd1]      = cahb_s2m_i.hrdata[31:16];
        comb_err[comb_cnt[1:0] + 2'd1]     = hresp_err;
        comb_pmp_err[comb_cnt[1:0] + 2'd1] = 1'b0;
        comb_cnt                           = comb_cnt + 3'd2;
      end
    end

    // Step 3: determine if head instruction can move into IF/EX
    first_has_err = (comb_cnt != 3'd0) && (comb_err[0] || comb_pmp_err[0]);
    first_is_32   = (comb_cnt != 3'd0) && (!first_has_err) && (comb_hw[0][1:0] == 2'b11);
    need_cnt      = first_is_32 ? 3'd2 : 3'd1;
    ex_take       = (!ex_valid_q) || ex_ready_i;
    can_issue     = (!redirect_valid_i) && (!boot_pend_q) && ex_take &&
                    (comb_cnt >= need_cnt);
    pop_cnt       = can_issue ? need_cnt : 3'd0;

    // Step 4: count uncompleted halfwords currently in flight (addr + data)
    inflight_hw = 3'd0;
    if (!redirect_valid_i) begin
      if (data_active_q && (!data_squash_q) && (!hready)) begin
        inflight_hw = data_skip_lo_q ? 3'd1 : 3'd2;
      end
      if (addr_active_q && (!addr_squash_q)) begin
        inflight_hw = inflight_hw + (addr_skip_lo_q ? 3'd1 : 3'd2);
      end
    end

    // Launch next registered AHB5 address phase when hready=1 and queue has
    // guaranteed room for up to 2 returning halfwords
    want_fetch = (!boot_pend_q) && (!redirect_valid_i) && (!fetch_pause_i) &&
                 hready && (((comb_cnt - pop_cnt) + inflight_hw) <= 3'd2);

    synth_pmp_push = want_fetch && pmp_deny && (!push_bus) && (!addr_active_q) &&
                     (inflight_hw == 3'd0) && ((comb_cnt - pop_cnt) <= 3'd2);
    launch_addr    = want_fetch && (!pmp_deny);
  end

  // -------------------------------------------------------------------------
  // C-AHB5 Master Outputs (registered address phase; stable across !hready)
  // -------------------------------------------------------------------------
  always_comb begin
    cahb_m2s_o           = ahb5_pkg::AHB5_M2S_IDLE;
    cahb_m2s_o.haddr     = {addr_word_q, 2'b00};
    cahb_m2s_o.htrans    = addr_active_q ? AHB_NONSEQ : AHB_IDLE;
    cahb_m2s_o.hwrite    = 1'b0;
    cahb_m2s_o.hsize     = AHB_SZ_WORD;
    cahb_m2s_o.hburst    = AHB_SINGLE;
    cahb_m2s_o.hprot     = addr_priv_q ? 7'b000_0010 : 7'b000_0000;
    cahb_m2s_o.hmastlock = 1'b0;
    cahb_m2s_o.hnonsec   = addr_wid_q;
    cahb_m2s_o.hexcl     = 1'b0;
    cahb_m2s_o.hmaster   = AHB_MSTR_CAHB;
    cahb_m2s_o.hwdata    = 32'h0000_0000;
  end

  // -------------------------------------------------------------------------
  // Sequential Fetch Queue, AHB5 Tracking & IF/EX Pipeline Register
  // -------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      boot_pend_q     <= 1'b1;
      pf_count_q      <= 3'd0;
      pf_err_q        <= 4'b0000;
      pf_pmp_err_q    <= 4'b0000;
      pf_fetch_addr_q <= RESET_PC[31:2];
      pf_pc_q         <= RESET_PC[31:1];
      pf_skip_lo_q    <= RESET_PC[1];
      addr_active_q   <= 1'b0;
      addr_word_q     <= RESET_PC[31:2];
      addr_skip_lo_q  <= 1'b0;
      addr_squash_q   <= 1'b0;
      addr_priv_q     <= 1'b1;
      addr_wid_q      <= 1'b0;
      data_active_q   <= 1'b0;
      data_squash_q   <= 1'b0;
      data_skip_lo_q  <= 1'b0;
      ex_valid_q      <= 1'b0;
      ex_len_q        <= 3'd2;
      ex_is_rvc_q     <= 1'b0;
      ex_fetch_err_q  <= 1'b0;
      ex_pmp_err_q    <= 1'b0;
    end else begin
      // Exact 1-cycle AHB5 address -> data phase tracking (strict stability on !hready)
      if (hready) begin
        data_active_q  <= addr_active_q;
        data_squash_q  <= addr_squash_q || redirect_valid_i;
        data_skip_lo_q <= addr_skip_lo_q;

        if (launch_addr) begin
          addr_active_q  <= 1'b1;
          addr_word_q    <= pf_fetch_addr_q;
          addr_skip_lo_q <= pf_skip_lo_q;
          addr_squash_q  <= 1'b0;
          addr_priv_q    <= (cur_priv_i == RV_PRIV_M);
          addr_wid_q     <= cur_wid_i;
        end else begin
          addr_active_q <= 1'b0;
          addr_squash_q <= 1'b0;
        end
      end else begin
        if (redirect_valid_i && data_active_q) begin
          data_squash_q <= 1'b1;
        end
        if (redirect_valid_i && addr_active_q) begin
          addr_squash_q <= 1'b1;
        end
      end

      if (redirect_valid_i) begin
        boot_pend_q     <= 1'b0;
        pf_count_q      <= 3'd0;
        pf_err_q        <= 4'b0000;
        pf_pmp_err_q    <= 4'b0000;
        pf_pc_q         <= redirect_pc_i;
        pf_fetch_addr_q <= redirect_pc_i[31:2];
        pf_skip_lo_q    <= redirect_pc_i[1];
        ex_valid_q      <= 1'b0;
        ex_fetch_err_q  <= 1'b0;
        ex_pmp_err_q    <= 1'b0;
      end else if (boot_pend_q) begin
        boot_pend_q     <= 1'b0;
        pf_count_q      <= 3'd0;
        pf_err_q        <= 4'b0000;
        pf_pmp_err_q    <= 4'b0000;
        pf_pc_q         <= init_pc_i[31:1];
        pf_fetch_addr_q <= init_pc_i[31:2];
        pf_skip_lo_q    <= init_pc_i[1];
        ex_valid_q      <= 1'b0;
      end else begin
        // Advance fetch address on launched AHB address or synthetic PMP push
        if (launch_addr || synth_pmp_push) begin
          pf_fetch_addr_q <= pf_fetch_addr_q + 30'd1;
          pf_skip_lo_q    <= 1'b0;
        end

        // Shift queue after optional pop + optional synthetic PMP fault push
        begin
          logic [2:0] rem_cnt;
          logic [3:0] next_err;
          logic [3:0] next_pmp;
          rem_cnt  = comb_cnt - pop_cnt;
          next_err = 4'b0000;
          next_pmp = 4'b0000;

          if (pop_cnt == 3'd2) begin
            next_err[1:0] = comb_err[3:2];
            next_pmp[1:0] = comb_pmp_err[3:2];
          end else if (pop_cnt == 3'd1) begin
            next_err[2:0] = comb_err[3:1];
            next_pmp[2:0] = comb_pmp_err[3:1];
          end else begin
            next_err = comb_err;
            next_pmp = comb_pmp_err;
          end

          if (synth_pmp_push) begin
            next_err[rem_cnt[1:0]] = 1'b0;
            next_pmp[rem_cnt[1:0]] = 1'b1;
            if (!pf_skip_lo_q) begin
              next_err[rem_cnt[1:0] + 2'd1] = 1'b0;
              next_pmp[rem_cnt[1:0] + 2'd1] = 1'b1;
              rem_cnt                       = rem_cnt + 3'd2;
            end else begin
              rem_cnt = rem_cnt + 3'd1;
            end
          end

          pf_count_q   <= rem_cnt;
          pf_err_q     <= next_err;
          pf_pmp_err_q <= next_pmp;
        end

        // Update IF/EX pipeline register
        if (can_issue) begin
          ex_valid_q     <= 1'b1;
          ex_len_q       <= first_is_32 ? 3'd4 : 3'd2;
          ex_is_rvc_q    <= (!first_has_err) && (!first_is_32);
          ex_fetch_err_q <= first_has_err ? comb_err[0] : (first_is_32 && comb_err[1]);
          ex_pmp_err_q   <= first_has_err ? comb_pmp_err[0] : (first_is_32 && comb_pmp_err[1]);
          pf_pc_q        <= pf_pc_q + (first_is_32 ? 31'd2 : 31'd1);
        end else if (ex_ready_i) begin
          ex_valid_q     <= 1'b0;
          ex_fetch_err_q <= 1'b0;
          ex_pmp_err_q   <= 1'b0;
        end
      end
    end
  end

  // Unreset wide datapath payload registers
  always_ff @(posedge clk) begin
    if ((!boot_pend_q) && (!redirect_valid_i)) begin
      begin
        logic [1:0] rem_idx;
        rem_idx = comb_cnt[1:0] - pop_cnt[1:0];
        if (pop_cnt == 3'd2) begin
          pf_hw_q[0] <= comb_hw[2];
          pf_hw_q[1] <= comb_hw[3];
        end else if (pop_cnt == 3'd1) begin
          pf_hw_q[0] <= comb_hw[1];
          pf_hw_q[1] <= comb_hw[2];
          pf_hw_q[2] <= comb_hw[3];
        end else begin
          pf_hw_q[0] <= comb_hw[0];
          pf_hw_q[1] <= comb_hw[1];
          pf_hw_q[2] <= comb_hw[2];
          pf_hw_q[3] <= comb_hw[3];
        end

        if (synth_pmp_push) begin
          pf_hw_q[rem_idx] <= 16'h0000;
          if (!pf_skip_lo_q) begin
            pf_hw_q[rem_idx + 2'd1] <= 16'h0000;
          end
        end
      end

      if (can_issue) begin
        ex_pc_q         <= {pf_pc_q, 1'b0};
        ex_insn_q       <= first_is_32 ? {comb_hw[1], comb_hw[0]} : {16'h0000, comb_hw[0]};
        ex_fault_addr_q <= first_has_err ? {pf_pc_q, 1'b0} : ({pf_pc_q, 1'b0} + 32'd2);
      end
    end
  end

  assign ex_valid_o      = ex_valid_q;
  assign ex_pc_o         = ex_pc_q;
  assign ex_insn_o       = ex_insn_q;
  assign ex_len_o        = ex_len_q;
  assign ex_is_rvc_o     = ex_is_rvc_q;
  assign ex_fetch_err_o  = ex_fetch_err_q;
  assign ex_pmp_err_o    = ex_pmp_err_q;
  assign ex_fault_addr_o = ex_fault_addr_q;

  logic _unused_fetch;
  assign _unused_fetch = &{
    1'b0, init_pc_i[0], if_pmp_resp_i.allow, cahb_s2m_i.hexokay
  };

endmodule
