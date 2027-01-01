// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Magen V 3-Stage Instruction Fetch Frontend:
//   - IF1: PC generation + C-AHB5 request via shared magen_v_icache_2way
//     (when ICACHE_KB > 0) or direct pass-through (when ICACHE_KB == 0)
//   - IF2: 4-entry 16-bit halfword aligner supporting mixed 16/32-bit RVC
//     streams and 32-bit instructions straddling 32-bit word boundaries,
//     plus PMP check handoff and BTB/RAS branch prediction
//   - IF/EX: Registered instruction & prediction outputs consumed by ex_ready_i
//
// Branch prediction:
//   - 16-entry direct-mapped BTB indexed by pc[5:2] (valid FF reset; tag,
//     target, 2-bit saturating counter, is_call, is_ret arrays unreset)
//   - 4-entry Return Address Stack (pointer/count FFs reset; data unreset),
//     pushed on predicted/trained call, popped on predicted return
//
// AHB5 compliance:
//   - Registered address phase (addr_active_q / addr_word_q / addr_squash_q)
//     separated from data phase (data_active_q / data_squash_q) so htrans and
//     haddr remain strictly stable during !hready wait states and redirects.
//
// SV-2012 subset rules:
//   - Active-high sync rst on control/valid/pointer FFs only.
//   - No reset on wide BTB/RAS payload arrays or datapath FFs.
//   - No '/' or '%', no '{...} patterns, explicit defaults and case default:.

module mgv_fetch #(
  parameter logic [31:0] RESET_PC  = 32'h0000_0000,
  parameter int unsigned ICACHE_KB = 8,
  parameter bit          ECC_EN    = 1'b0,
  parameter bit          PMP_EN    = 1'b1
) (
  input  logic                     clk,
  input  logic                     rst,

  // Boot PC (sampled on reset release)
  input  logic [31:0]              init_pc_i,

  // C-AHB5 Instruction Bus Master (downstream of I-cache when ICACHE_KB > 0)
  output ahb5_pkg::ahb5_m2s_t      cahb_m2s_o,
  input  ahb5_pkg::ahb5_s2m_t      cahb_s2m_i,

  // I-Cache Controls
  input  logic                     icache_en_i,
  input  logic                     icache_inv_all_i,

  // Current privilege / debug / RISC-V Worlds state for PMP, HPROT & HNONSEC
  input  rv_isa_pkg::rv_priv_e     priv_i,
  input  logic                     debug_mode_i,
  input  logic                     cur_wid_i,

  // Redirect / Pause Controls from EX
  input  logic                     redirect_valid_i,
  input  logic [31:1]              redirect_pc_i,
  input  logic                     fetch_pause_i,

  // BTB / RAS Training Port from EX
  input  logic                     btb_upd_valid_i,
  input  logic [31:1]              btb_upd_pc_i,
  input  logic                     btb_upd_taken_i,
  input  logic [31:1]              btb_upd_target_i,
  input  logic                     btb_upd_is_call_i,
  input  logic                     btb_upd_is_ret_i,

  // PMP Pre-Fetch Check Port
  output rv_isa_pkg::rv_pmp_req_t  pmp_if_req_o,
  input  rv_isa_pkg::rv_pmp_resp_t pmp_if_resp_i,

  // IF -> ID/EX Pipeline Register Outputs
  output logic                     ex_valid_o,
  output logic [31:0]              ex_pc_o,
  output logic [31:0]              ex_insn_o,
  output logic                     ex_is_comp_o,
  output logic [2:0]               ex_len_o,
  output logic                     ex_pred_taken_o,
  output logic [31:1]              ex_pred_target_o,
  output logic                     ex_fault_o,
  output logic                     ex_fault_access_o,
  output logic [31:0]              ex_fault_addr_o,
  input  logic                     ex_ready_i,

  // I-Cache ECC / Hardened FSM Fault Status
  output logic                     fi_ecc_sbe_o,
  output logic                     fi_ecc_dbe_o,
  output logic                     fi_fsm_err_o
);

  import ahb5_pkg::AHB5_M2S_IDLE;
  import ahb5_pkg::AHB_IDLE;
  import ahb5_pkg::AHB_MSTR_CAHB;
  import ahb5_pkg::AHB_NONSEQ;
  import ahb5_pkg::AHB_RESP_OKAY;
  import ahb5_pkg::AHB_SINGLE;
  import ahb5_pkg::AHB_SZ_WORD;
  import rv_isa_pkg::RV_PRIV_M;

  // -------------------------------------------------------------------------
  // Internal CPU-Side AHB5 Bus (to magen_v_icache_2way or direct pass-through)
  // -------------------------------------------------------------------------
  ahb5_pkg::ahb5_m2s_t cpu_m2s;
  ahb5_pkg::ahb5_s2m_t cpu_s2m;

  generate
    if (ICACHE_KB > 0) begin : gen_icache
      magen_v_icache_2way #(
        .ICACHE_KB (ICACHE_KB),
        .ECC_EN    (ECC_EN)
      ) u_icache (
        .clk            (clk),
        .rst            (rst),
        .icache_en_i    (icache_en_i),
        .cacheable_i    (1'b1),
        .inv_all_i      (icache_inv_all_i),
        .inv_va_valid_i (1'b0),
        .inv_va_i       (32'h0000_0000),
        .cpu_m2s_i      (cpu_m2s),
        .cpu_s2m_o      (cpu_s2m),
        .mem_m2s_o      (cahb_m2s_o),
        .mem_s2m_i      (cahb_s2m_i),
        .fi_ecc_sbe_o   (fi_ecc_sbe_o),
        .fi_ecc_dbe_o   (fi_ecc_dbe_o),
        .fi_fsm_err_o   (fi_fsm_err_o)
      );
    end else begin : gen_no_icache
      assign cahb_m2s_o   = cpu_m2s;
      assign cpu_s2m      = cahb_s2m_i;
      assign fi_ecc_sbe_o = 1'b0;
      assign fi_ecc_dbe_o = 1'b0;
      assign fi_fsm_err_o = 1'b0;
    end
  endgenerate

  // -------------------------------------------------------------------------
  // State, Prefetch Aligner Queue, BTB (16-entry) & RAS (4-entry)
  // -------------------------------------------------------------------------
  logic        boot_pend_q;

  // 4-entry 16-bit halfword buffer (IF2)
  logic [15:0] pf_hw_q [0:3];
  logic [3:0]  pf_err_q;
  logic [3:0]  pf_pmp_err_q;
  logic [2:0]  pf_count_q;
  logic [31:2] pf_fetch_addr_q;
  logic [31:1] pf_pc_q;
  logic        pf_skip_lo_q;

  // Separated AHB5 address and data stage trackers
  logic        addr_active_q;
  logic [31:2] addr_word_q;
  logic        addr_skip_lo_q;
  logic        addr_squash_q;
  logic        addr_priv_q;
  logic        addr_wid_q;

  logic        data_active_q;
  logic        data_squash_q;
  logic        data_skip_lo_q;

  // 16-entry direct-mapped BTB indexed by pc[5:2]
  // Valid FFs reset; tag/target/2-bit counter/is_call/is_ret arrays unreset.
  logic [15:0] btb_valid_q;
  logic [26:0] btb_tag_q     [0:15];
  logic [31:1] btb_target_q  [0:15];
  logic [1:0]  btb_ctr_q     [0:15];
  logic [15:0] btb_is_call_q;
  logic [15:0] btb_is_ret_q;

  // 4-entry Return Address Stack (pointer/count reset; data unreset)
  logic [31:1] ras_stack_q [0:3];
  logic [1:0]  ras_ptr_q;
  logic [2:0]  ras_cnt_q;

  // IF/EX pipeline register
  logic        ex_valid_q;
  logic [31:0] ex_pc_q;
  logic [31:0] ex_insn_q;
  logic        ex_is_comp_q;
  logic [2:0]  ex_len_q;
  logic        ex_pred_taken_q;
  logic [31:1] ex_pred_target_q;
  logic        ex_fault_q;
  logic        ex_fault_access_q;
  logic [31:0] ex_fault_addr_q;

  // -------------------------------------------------------------------------
  // Combinational Queue, BTB/RAS Lookup & AHB5 Handshake Control
  // -------------------------------------------------------------------------
  logic        hready;
  logic        hresp_err;
  logic        bus_data_done;
  logic        pmp_deny;

  logic [15:0] comb_hw [0:3];
  logic [3:0]  comb_err;
  logic [3:0]  comb_pmp_err;
  logic [2:0]  comb_cnt;
  logic        push_bus;
  logic        first_is_32;
  logic        first_has_err;
  logic [2:0]  need_cnt;
  logic        ex_take;
  logic        can_issue;
  logic [2:0]  pop_cnt;

  logic [3:0]  btb_idx;
  logic [26:0] btb_tag_cmp;
  logic        btb_hit;
  logic        pred_is_call;
  logic        pred_is_ret;
  logic        pred_ras_pop_ok;
  logic        pred_take;
  logic [31:1] pred_target;
  logic        pred_redir;

  logic [2:0]  inflight_hw;
  logic        want_fetch;
  logic        synth_pmp_push;
  logic        launch_addr;
  logic        addr_accepted;

  logic [3:0]  upd_idx;
  logic [26:0] upd_tag;
  logic        upd_hit;
  logic        upd_already_pred;
  logic        upd_ras_push;
  logic [31:1] upd_ret_pc;

  assign hready        = cpu_s2m.hready;
  assign hresp_err     = (cpu_s2m.hresp != AHB_RESP_OKAY);
  assign bus_data_done = data_active_q && hready;
  assign addr_accepted = addr_active_q && hready;

  // PMP pre-fetch check targets the registered next fetch word address
  assign pmp_if_req_o.addr       = {pf_fetch_addr_q, 2'b00};
  assign pmp_if_req_o.size       = 2'b10;
  assign pmp_if_req_o.is_exec    = 1'b1;
  assign pmp_if_req_o.is_write   = 1'b0;
  assign pmp_if_req_o.priv       = priv_i;
  assign pmp_if_req_o.debug_mode = debug_mode_i;

  assign pmp_deny = PMP_EN && pmp_if_resp_i.fault;

  // BTB training index/tag
  assign upd_idx = btb_upd_pc_i[5:2];
  assign upd_tag = {btb_upd_pc_i[31:6], btb_upd_pc_i[1]};
  assign upd_hit = btb_valid_q[upd_idx] && (btb_tag_q[upd_idx] == upd_tag);
  assign upd_already_pred = ex_valid_q && (ex_pc_q[31:1] == btb_upd_pc_i) && ex_pred_taken_q;
  assign upd_ras_push = btb_upd_valid_i && btb_upd_is_call_i && btb_upd_taken_i &&
                        (!upd_already_pred);
  assign upd_ret_pc = (ex_valid_q && (ex_pc_q[31:1] == btb_upd_pc_i)) ?
                      (ex_pc_q[31:1] + (ex_is_comp_q ? 31'd1 : 31'd2)) :
                      (btb_upd_pc_i + 31'd2);

  // Registered AHB5 master outputs (strictly stable while !hready)
  always_comb begin
    cpu_m2s           = AHB5_M2S_IDLE;
    cpu_m2s.haddr     = {addr_word_q, 2'b00};
    cpu_m2s.htrans    = addr_active_q ? AHB_NONSEQ : AHB_IDLE;
    cpu_m2s.hwrite    = 1'b0;
    cpu_m2s.hsize     = AHB_SZ_WORD;
    cpu_m2s.hburst    = AHB_SINGLE;
    cpu_m2s.hprot     = addr_priv_q ? 7'b000_0010 : 7'b000_0000;
    cpu_m2s.hmastlock = 1'b0;
    cpu_m2s.hnonsec   = addr_wid_q;
    cpu_m2s.hexcl     = 1'b0;
    cpu_m2s.hmaster   = AHB_MSTR_CAHB;
    cpu_m2s.hwdata    = 32'h0000_0000;
  end

  always_comb begin
    // Step 1: start from registered prefetch queue contents
    for (int i = 0; i < 4; i++) begin
      comb_hw[i] = pf_hw_q[i];
    end
    comb_err     = pf_err_q;
    comb_pmp_err = pf_pmp_err_q;
    comb_cnt     = pf_count_q;

    // Step 2: push completing AHB5 data phase when not squashed or redirected
    push_bus = (!redirect_valid_i) && (!boot_pend_q) && bus_data_done && (!data_squash_q);

    if (push_bus && (comb_cnt < 3'd4)) begin
      if (data_skip_lo_q) begin
        comb_hw[comb_cnt[1:0]]      = cpu_s2m.hrdata[31:16];
        comb_err[comb_cnt[1:0]]     = hresp_err;
        comb_pmp_err[comb_cnt[1:0]] = 1'b0;
        comb_cnt                    = comb_cnt + 3'd1;
      end else if (comb_cnt <= 3'd2) begin
        comb_hw[comb_cnt[1:0]]             = cpu_s2m.hrdata[15:0];
        comb_err[comb_cnt[1:0]]            = hresp_err;
        comb_pmp_err[comb_cnt[1:0]]        = 1'b0;
        comb_hw[comb_cnt[1:0] + 2'd1]      = cpu_s2m.hrdata[31:16];
        comb_err[comb_cnt[1:0] + 2'd1]     = hresp_err;
        comb_pmp_err[comb_cnt[1:0] + 2'd1] = 1'b0;
        comb_cnt                           = comb_cnt + 3'd2;
      end
    end

    // Step 3: form head instruction (16-bit RVC or 32-bit, incl. word straddle)
    first_has_err = (comb_cnt != 3'd0) && (comb_err[0] || comb_pmp_err[0]);
    first_is_32   = (comb_cnt != 3'd0) && (!first_has_err) && (comb_hw[0][1:0] == 2'b11);
    need_cnt      = first_is_32 ? 3'd2 : 3'd1;
    ex_take       = (!ex_valid_q) || ex_ready_i;
    can_issue     = (!redirect_valid_i) && (!boot_pend_q) && ex_take &&
                    (comb_cnt >= need_cnt);
    pop_cnt       = can_issue ? need_cnt : 3'd0;

    // Step 4: BTB / RAS lookup for head instruction PC
    btb_idx         = pf_pc_q[5:2];
    btb_tag_cmp     = {pf_pc_q[31:6], pf_pc_q[1]};
    btb_hit         = btb_valid_q[btb_idx] && (btb_tag_q[btb_idx] == btb_tag_cmp) &&
                      (!first_has_err) && (!(first_is_32 && (comb_err[1] || comb_pmp_err[1])));
    pred_is_call    = btb_hit && btb_is_call_q[btb_idx];
    pred_is_ret     = btb_hit && btb_is_ret_q[btb_idx];
    pred_ras_pop_ok = pred_is_ret && (ras_cnt_q != 3'd0);
    pred_take       = btb_hit && (pred_is_call || pred_is_ret || btb_ctr_q[btb_idx][1]);
    pred_target     = pred_ras_pop_ok ? ras_stack_q[ras_ptr_q - 2'd1] : btb_target_q[btb_idx];
    pred_redir      = can_issue && pred_take;

    // Step 5: count uncompleted halfwords currently in flight (addr + data)
    inflight_hw = 3'd0;
    if ((!redirect_valid_i) && (!pred_redir)) begin
      if (data_active_q && (!data_squash_q) && (!hready)) begin
        inflight_hw = data_skip_lo_q ? 3'd1 : 3'd2;
      end
      if (addr_active_q && (!addr_squash_q)) begin
        inflight_hw = inflight_hw + (addr_skip_lo_q ? 3'd1 : 3'd2);
      end
    end

    // Step 6: decide whether to launch next registered AHB5 address phase
    want_fetch = (!boot_pend_q) && (!redirect_valid_i) && (!pred_redir) &&
                 (!fetch_pause_i) && hready &&
                 (((comb_cnt - pop_cnt) + inflight_hw) <= 3'd2);

    synth_pmp_push = want_fetch && pmp_deny && (!push_bus) && (!addr_active_q) &&
                     (inflight_hw == 3'd0) && ((comb_cnt - pop_cnt) <= 3'd2);
    launch_addr    = want_fetch && (!pmp_deny);
  end

  // -------------------------------------------------------------------------
  // Sequential Control, Valid/Pointer FFs & AHB5 Tracker
  // -------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      boot_pend_q       <= 1'b1;
      pf_count_q        <= 3'd0;
      pf_err_q          <= 4'b0000;
      pf_pmp_err_q      <= 4'b0000;
      pf_fetch_addr_q   <= RESET_PC[31:2];
      pf_pc_q           <= RESET_PC[31:1];
      pf_skip_lo_q      <= RESET_PC[1];
      addr_active_q     <= 1'b0;
      addr_word_q       <= RESET_PC[31:2];
      addr_skip_lo_q    <= 1'b0;
      addr_squash_q     <= 1'b0;
      addr_priv_q       <= 1'b1;
      addr_wid_q        <= 1'b0;
      data_active_q     <= 1'b0;
      data_squash_q     <= 1'b0;
      data_skip_lo_q    <= 1'b0;
      btb_valid_q       <= 16'h0000;
      ras_ptr_q         <= 2'd0;
      ras_cnt_q         <= 3'd0;
      ex_valid_q        <= 1'b0;
      ex_is_comp_q      <= 1'b0;
      ex_len_q          <= 3'd2;
      ex_pred_taken_q   <= 1'b0;
      ex_fault_q        <= 1'b0;
      ex_fault_access_q <= 1'b0;
    end else begin
      // ---------------------------------------------------------------------
      // AHB5 Address / Data Phase Progression (strict stability on !hready)
      // ---------------------------------------------------------------------
      if (hready) begin
        data_active_q  <= addr_active_q;
        data_squash_q  <= addr_squash_q || redirect_valid_i || pred_redir;
        data_skip_lo_q <= addr_skip_lo_q;

        if (launch_addr) begin
          addr_active_q  <= 1'b1;
          addr_word_q    <= pf_fetch_addr_q;
          addr_skip_lo_q <= pf_skip_lo_q;
          addr_squash_q  <= 1'b0;
          addr_priv_q    <= (priv_i == RV_PRIV_M);
          addr_wid_q     <= cur_wid_i;
        end else begin
          addr_active_q <= 1'b0;
          addr_squash_q <= 1'b0;
        end
      end else begin
        // Wait state: hold addr_active_q / addr_word_q / addr_skip_lo_q stable!
        if ((redirect_valid_i || pred_redir) && data_active_q) begin
          data_squash_q <= 1'b1;
        end
        if ((redirect_valid_i || pred_redir) && addr_active_q) begin
          addr_squash_q <= 1'b1;
        end
      end

      // ---------------------------------------------------------------------
      // BTB Valid Bit Training
      // ---------------------------------------------------------------------
      if (btb_upd_valid_i) begin
        if (upd_hit || btb_upd_taken_i) begin
          btb_valid_q[upd_idx] <= 1'b1;
        end
      end

      // ---------------------------------------------------------------------
      // RAS Pointer & Occupancy Updates
      // ---------------------------------------------------------------------
      if (upd_ras_push) begin
        ras_ptr_q <= ras_ptr_q + 2'd1;
        if (ras_cnt_q < 3'd4) begin
          ras_cnt_q <= ras_cnt_q + 3'd1;
        end
      end else if (pred_redir) begin
        if (pred_is_call) begin
          ras_ptr_q <= ras_ptr_q + 2'd1;
          if (ras_cnt_q < 3'd4) begin
            ras_cnt_q <= ras_cnt_q + 3'd1;
          end
        end else if (pred_ras_pop_ok) begin
          ras_ptr_q <= ras_ptr_q - 2'd1;
          ras_cnt_q <= ras_cnt_q - 3'd1;
        end
      end

      // ---------------------------------------------------------------------
      // Queue, PC & IF/EX Control Updates
      // ---------------------------------------------------------------------
      if (redirect_valid_i) begin
        boot_pend_q       <= 1'b0;
        pf_count_q        <= 3'd0;
        pf_err_q          <= 4'b0000;
        pf_pmp_err_q      <= 4'b0000;
        pf_pc_q           <= redirect_pc_i;
        pf_fetch_addr_q   <= redirect_pc_i[31:2];
        pf_skip_lo_q      <= redirect_pc_i[1];
        ex_valid_q        <= 1'b0;
        ex_pred_taken_q   <= 1'b0;
        ex_fault_q        <= 1'b0;
        ex_fault_access_q <= 1'b0;
      end else if (boot_pend_q) begin
        boot_pend_q     <= 1'b0;
        pf_count_q      <= 3'd0;
        pf_err_q        <= 4'b0000;
        pf_pmp_err_q    <= 4'b0000;
        pf_pc_q         <= init_pc_i[31:1];
        pf_fetch_addr_q <= init_pc_i[31:2];
        pf_skip_lo_q    <= init_pc_i[1];
        ex_valid_q      <= 1'b0;
        ex_pred_taken_q <= 1'b0;
      end else if (pred_redir) begin
        // Issue predicted branch/call/ret to IF/EX and redirect IF1/IF2
        ex_valid_q        <= 1'b1;
        ex_is_comp_q      <= (!first_is_32);
        ex_len_q          <= first_is_32 ? 3'd4 : 3'd2;
        ex_pred_taken_q   <= 1'b1;
        ex_fault_q        <= 1'b0;
        ex_fault_access_q <= 1'b0;

        pf_count_q      <= 3'd0;
        pf_err_q        <= 4'b0000;
        pf_pmp_err_q    <= 4'b0000;
        pf_pc_q         <= pred_target;
        pf_fetch_addr_q <= pred_target[31:2];
        pf_skip_lo_q    <= pred_target[1];
      end else begin
        // Advance fetch address on accepted launch or synthetic PMP fault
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
          logic insn_err;
          insn_err          = first_has_err ? (comb_err[0] || comb_pmp_err[0]) :
                                              (first_is_32 && (comb_err[1] || comb_pmp_err[1]));
          ex_valid_q        <= 1'b1;
          ex_len_q          <= first_is_32 ? 3'd4 : 3'd2;
          ex_is_comp_q      <= (!first_has_err) && (!first_is_32);
          ex_pred_taken_q   <= 1'b0;
          ex_fault_q        <= insn_err;
          ex_fault_access_q <= insn_err;
          pf_pc_q           <= pf_pc_q + (first_is_32 ? 31'd2 : 31'd1);
        end else if (ex_ready_i) begin
          ex_valid_q        <= 1'b0;
          ex_pred_taken_q   <= 1'b0;
          ex_fault_q        <= 1'b0;
          ex_fault_access_q <= 1'b0;
        end
      end
    end
  end

  // -------------------------------------------------------------------------
  // Unreset Wide Payload Arrays (BTB, RAS, Prefetch Buffer, IF/EX Data)
  // -------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    // BTB payload & 2-bit saturating counter update
    if (btb_upd_valid_i) begin
      if (upd_hit) begin
        if (btb_upd_taken_i) begin
          btb_ctr_q[upd_idx]     <= (btb_ctr_q[upd_idx] == 2'b11) ?
                                    2'b11 : (btb_ctr_q[upd_idx] + 2'd1);
          btb_target_q[upd_idx]  <= btb_upd_target_i;
          btb_is_call_q[upd_idx] <= btb_upd_is_call_i;
          btb_is_ret_q[upd_idx]  <= btb_upd_is_ret_i;
        end else begin
          btb_ctr_q[upd_idx] <= (btb_ctr_q[upd_idx] == 2'b00) ?
                                2'b00 : (btb_ctr_q[upd_idx] - 2'd1);
        end
      end else if (btb_upd_taken_i) begin
        btb_tag_q[upd_idx]     <= upd_tag;
        btb_target_q[upd_idx]  <= btb_upd_target_i;
        btb_ctr_q[upd_idx]     <= 2'b10;
        btb_is_call_q[upd_idx] <= btb_upd_is_call_i;
        btb_is_ret_q[upd_idx]  <= btb_upd_is_ret_i;
      end
    end

    // RAS data stack push
    if (upd_ras_push) begin
      ras_stack_q[ras_ptr_q] <= upd_ret_pc;
    end else if (pred_redir && pred_is_call) begin
      ras_stack_q[ras_ptr_q] <= pf_pc_q + (first_is_32 ? 31'd2 : 31'd1);
    end

    // Prefetch queue data & IF/EX payload registers
    if ((!boot_pend_q) && (!redirect_valid_i)) begin
      if (!pred_redir) begin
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
        ex_pc_q          <= {pf_pc_q, 1'b0};
        ex_insn_q        <= first_is_32 ? {comb_hw[1], comb_hw[0]} : {16'h0000, comb_hw[0]};
        ex_pred_target_q <= pred_take ? pred_target : 31'd0;
        ex_fault_addr_q  <= first_has_err ? {pf_pc_q, 1'b0} : ({pf_pc_q, 1'b0} + 32'd2);
      end
    end
  end

  assign ex_valid_o        = ex_valid_q;
  assign ex_pc_o           = ex_pc_q;
  assign ex_insn_o         = ex_insn_q;
  assign ex_is_comp_o      = ex_is_comp_q;
  assign ex_len_o          = ex_len_q;
  assign ex_pred_taken_o   = ex_pred_taken_q;
  assign ex_pred_target_o  = ex_pred_target_q;
  assign ex_fault_o        = ex_fault_q;
  assign ex_fault_access_o = ex_fault_access_q;
  assign ex_fault_addr_o   = ex_fault_addr_q;

`ifdef VERILATOR
  logic _unused_fetch;
  assign _unused_fetch = &{
    1'b0,
    init_pc_i[0],
    pmp_if_resp_i.allow,
    cpu_s2m.hexokay,
    addr_accepted,
    icache_en_i,
    icache_inv_all_i,
    PMP_EN
  };
`endif

endmodule
