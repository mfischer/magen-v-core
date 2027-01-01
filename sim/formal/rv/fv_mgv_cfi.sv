// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Formal verification harness for Magen V Control-Flow Integrity (mgv_cfi):
//   - Zicfilp: elp_q transitions, LPAD alignment/label/wildcard checks,
//     x1/x5/x7 indirect jump exemptions, MPELP trap save and MRET restore,
//     and debug-mode pause.
//   - Zicfiss: ssp_q[1:0]==0 invariant, CSR privilege gating, SSPUSH
//     decrement, SSPOPCHK match increment and mismatch fault preserving ssp_q.
//   - Combined software-check fault cause/tval priority (LPE over SS).
//   - CFI_EN=0: all outputs and faults tied to zero.

module fv_mgv_cfi #(
  parameter bit CFI_EN = `ifdef FV_CFI_EN `FV_CFI_EN `else 1'b1 `endif
) (
  input logic                  clk,
  input logic                  rst,
  input rv_isa_pkg::rv_priv_e  priv_i,
  input logic                  debug_mode_i,
  input logic                  mseccfg_mlpe_i,
  input logic                  menvcfg_lpe_i,
  input logic                  menvcfg_sse_i,
  input logic                  insn_valid_i,
  input logic                  insn_commit_i,
  input logic [31:0]           pc_i,
  input logic                  is_lpad_i,
  input logic [19:0]           lpad_imm20_i,
  input logic [31:0]           x7_val_i,
  input logic                  is_indirect_jmp_i,
  input logic [4:0]            jmp_rs1_i,
  input logic                  trap_enter_i,
  input logic                  mret_i,
  input logic                  mpelp_restore_i,
  input rv_isa_pkg::rv_priv_e  mret_target_priv_i,
  input logic                  ssp_csr_wr_i,
  input logic [31:0]           ssp_csr_wdata_i,
  input logic                  ss_commit_push_i,
  input logic                  ss_commit_pop_i,
  input logic [31:0]           ss_pop_data_i,
  input logic [31:0]           ss_rs1_val_i
);

  import rv_isa_pkg::RV_CAUSE_SW_CHECK;
  import rv_isa_pkg::RV_PRIV_M;
  import rv_isa_pkg::RV_PRIV_U;
  import rv_isa_pkg::RV_SW_CHECK_LPE;
  import rv_isa_pkg::RV_SW_CHECK_SS;

  logic        mpelp_save;
  logic        lpe_active;
  logic        elp;
  logic        lpe_fault;
  logic [31:0] ssp;
  logic        ssp_csr_ok;
  logic        sse_active;
  logic [31:0] ss_push_addr;
  logic [31:0] ss_pop_addr;
  logic        ss_misalign;
  logic        ss_fault;
  logic        cfi_fault;
  logic [30:0] cfi_fault_cause;
  logic [31:0] cfi_fault_tval;

  mgv_cfi #(
    .CFI_EN (CFI_EN)
  ) u_dut (
    .clk                (clk),
    .rst                (rst),
    .priv_i             (priv_i),
    .debug_mode_i       (debug_mode_i),
    .mseccfg_mlpe_i     (mseccfg_mlpe_i),
    .menvcfg_lpe_i      (menvcfg_lpe_i),
    .menvcfg_sse_i      (menvcfg_sse_i),
    .insn_valid_i       (insn_valid_i),
    .insn_commit_i      (insn_commit_i),
    .pc_i               (pc_i),
    .is_lpad_i          (is_lpad_i),
    .lpad_imm20_i       (lpad_imm20_i),
    .x7_val_i           (x7_val_i),
    .is_indirect_jmp_i  (is_indirect_jmp_i),
    .jmp_rs1_i          (jmp_rs1_i),
    .trap_enter_i       (trap_enter_i),
    .mpelp_save_o       (mpelp_save),
    .mret_i             (mret_i),
    .mpelp_restore_i    (mpelp_restore_i),
    .mret_target_priv_i (mret_target_priv_i),
    .lpe_active_o       (lpe_active),
    .elp_o              (elp),
    .lpe_fault_o        (lpe_fault),
    .ssp_csr_wr_i       (ssp_csr_wr_i),
    .ssp_csr_wdata_i    (ssp_csr_wdata_i),
    .ssp_o              (ssp),
    .ssp_csr_ok_o       (ssp_csr_ok),
    .ss_commit_push_i   (ss_commit_push_i),
    .ss_commit_pop_i    (ss_commit_pop_i),
    .ss_pop_data_i      (ss_pop_data_i),
    .ss_rs1_val_i       (ss_rs1_val_i),
    .sse_active_o       (sse_active),
    .ss_push_addr_o     (ss_push_addr),
    .ss_pop_addr_o      (ss_pop_addr),
    .ss_misalign_o      (ss_misalign),
    .ss_fault_o         (ss_fault),
    .cfi_fault_o        (cfi_fault),
    .cfi_fault_cause_o  (cfi_fault_cause),
    .cfi_fault_tval_o   (cfi_fault_tval)
  );

  logic f_past_valid;
  initial f_past_valid = 1'b0;
  always_ff @(posedge clk) begin
    f_past_valid <= 1'b1;
  end

  always_comb begin
    if (!f_past_valid) begin
      assume (rst);
    end
  end

  // Architectural reference model signals
  logic        exp_lpe_active;
  logic        exp_target_lpe_en;
  logic        exp_jmp_exempt;
  logic        exp_lpad_unaligned;
  logic        exp_lpad_label_bad;
  logic        exp_lpad_ok;
  logic        exp_lpe_fault;
  logic        exp_sse_active;
  logic        exp_ssp_csr_ok;
  logic        exp_ss_mismatch;
  logic        exp_ss_fault;
  logic        exp_cfi_fault;
  logic [30:0] exp_cfi_cause;
  logic [31:0] exp_cfi_tval;
  logic        exp_elp_next;
  logic [31:0] exp_ssp_next;

  logic        ref_elp_q;
  logic [31:0] ref_ssp_q;

  assign exp_lpe_active     = (priv_i == RV_PRIV_M) ? mseccfg_mlpe_i : menvcfg_lpe_i;
  assign exp_target_lpe_en  = (mret_target_priv_i == RV_PRIV_M) ? mseccfg_mlpe_i : menvcfg_lpe_i;
  assign exp_jmp_exempt     = (jmp_rs1_i == 5'd1) || (jmp_rs1_i == 5'd5) || (jmp_rs1_i == 5'd7);
  assign exp_lpad_unaligned = (pc_i[1:0] != 2'b00);
  assign exp_lpad_label_bad = (lpad_imm20_i != 20'd0) && (x7_val_i[31:12] != lpad_imm20_i);
  assign exp_lpad_ok        = is_lpad_i && !exp_lpad_unaligned && !exp_lpad_label_bad;

  assign exp_lpe_fault      = insn_valid_i && !debug_mode_i && elp && !exp_lpad_ok;
  assign exp_sse_active     = (priv_i == RV_PRIV_U) && menvcfg_sse_i;
  assign exp_ssp_csr_ok     = (priv_i == RV_PRIV_M) || menvcfg_sse_i;
  assign exp_ss_mismatch    = (ss_pop_data_i != ss_rs1_val_i);
  assign exp_ss_fault       = exp_sse_active && !debug_mode_i && ss_commit_pop_i && exp_ss_mismatch;

  always_comb begin
    exp_cfi_fault = 1'b0;
    exp_cfi_cause = 31'd0;
    exp_cfi_tval  = 32'd0;
    if (exp_lpe_fault) begin
      exp_cfi_fault = 1'b1;
      exp_cfi_cause = RV_CAUSE_SW_CHECK;
      exp_cfi_tval  = RV_SW_CHECK_LPE;
    end else if (exp_ss_fault) begin
      exp_cfi_fault = 1'b1;
      exp_cfi_cause = RV_CAUSE_SW_CHECK;
      exp_cfi_tval  = RV_SW_CHECK_SS;
    end
  end

  always_comb begin
    exp_elp_next = elp;
    if (rst) begin
      exp_elp_next = 1'b0;
    end else if (!debug_mode_i) begin
      if (trap_enter_i) begin
        exp_elp_next = 1'b0;
      end else if (mret_i) begin
        exp_elp_next = exp_target_lpe_en ? mpelp_restore_i : 1'b0;
      end else if (insn_commit_i) begin
        if (is_indirect_jmp_i) begin
          exp_elp_next = (exp_lpe_active && !exp_jmp_exempt) ? 1'b1 : 1'b0;
        end else if (insn_valid_i && elp && exp_lpad_ok) begin
          exp_elp_next = 1'b0;
        end
      end
    end
  end

  always_comb begin
    exp_ssp_next = ssp;
    if (rst) begin
      exp_ssp_next = 32'd0;
    end else if (ssp_csr_wr_i && exp_ssp_csr_ok) begin
      exp_ssp_next = {ssp_csr_wdata_i[31:2], 2'b00};
    end else if (exp_sse_active && !debug_mode_i) begin
      if (ss_commit_push_i) begin
        exp_ssp_next = ssp - 32'd4;
      end else if (ss_commit_pop_i && !exp_ss_mismatch) begin
        exp_ssp_next = ssp + 32'd4;
      end
    end
  end

  always_ff @(posedge clk) begin
    ref_elp_q <= exp_elp_next;
    ref_ssp_q <= exp_ssp_next;
  end

`ifdef FV_MODE_PROVE
  generate
    if (CFI_EN) begin : gen_prove_cfi1
      always_comb begin
        // Combinational Zicfilp invariants
        assert (lpe_active == exp_lpe_active);
        assert (mpelp_save == elp);
        assert (lpe_fault  == exp_lpe_fault);

        // Explicit debug-mode and wildcard/alignment LPAD checks
        if (debug_mode_i) begin
          assert (!lpe_fault);
          assert (!ss_fault);
        end
        if (insn_valid_i && !debug_mode_i && elp && is_lpad_i) begin
          if (pc_i[1:0] != 2'b00) begin
            assert (lpe_fault);
          end else if (lpad_imm20_i == 20'd0) begin
            assert (!lpe_fault);
          end else if (x7_val_i[31:12] == lpad_imm20_i) begin
            assert (!lpe_fault);
          end else begin
            assert (lpe_fault);
          end
        end

        // Combinational Zicfiss invariants (ssp_q is unreset prior to first clock edge)
        if (f_past_valid) begin
          assert (ssp[1:0] == 2'b00);
          assert (!ss_misalign);
          assert (ss_push_addr == (ssp - 32'd4));
          assert (ss_pop_addr  == ssp);
        end
        assert (sse_active   == exp_sse_active);
        assert (ssp_csr_ok   == exp_ssp_csr_ok);
        assert (ss_fault     == exp_ss_fault);

        // Combined software-check fault summary and priority
        assert (cfi_fault       == exp_cfi_fault);
        assert (cfi_fault_cause == exp_cfi_cause);
        assert (cfi_fault_tval  == exp_cfi_tval);
      end

      always_ff @(posedge clk) begin
        if (f_past_valid) begin
          // Exact sequential equivalence (elp_q and ssp_q)
          assert (elp == ref_elp_q);
          assert (ssp == ref_ssp_q);

          // Reset clears both state registers
          if ($past(rst)) begin
            assert (!elp);
            assert (ssp == 32'd0);
          end

          // Debug mode pauses ELP updates and SS push/pop updates
          if (!$past(rst) && $past(debug_mode_i)) begin
            assert (elp == $past(elp));
            if (!($past(ssp_csr_wr_i) && $past(ssp_csr_ok))) begin
              assert (ssp == $past(ssp));
            end
          end

          // Trap enter saves previous ELP and clears elp_q
          if (!$past(rst) && !$past(debug_mode_i) && $past(trap_enter_i)) begin
            assert (!elp);
          end

          // MRET restores mpelp_restore_i gated by target privilege LPE enable
          if (!$past(rst) && !$past(debug_mode_i) && !$past(trap_enter_i) && $past(mret_i)) begin
            assert (elp == ($past(exp_target_lpe_en) ? $past(mpelp_restore_i) : 1'b0));
          end

          // Exempt indirect jumps (x1, x5, x7) clear elp_q
          if (!$past(rst) && !$past(debug_mode_i) && !$past(trap_enter_i) &&
              !$past(mret_i) && $past(insn_commit_i) && $past(is_indirect_jmp_i) &&
              (($past(jmp_rs1_i) == 5'd1) || ($past(jmp_rs1_i) == 5'd5) || ($past(jmp_rs1_i) == 5'd7))) begin
            assert (!elp);
          end

          // Shadow stack pop mismatch preserves ssp_q
          if (!$past(rst) && !($past(ssp_csr_wr_i) && $past(ssp_csr_ok)) &&
              $past(sse_active) && !$past(debug_mode_i) &&
              !$past(ss_commit_push_i) && $past(ss_commit_pop_i) &&
              ($past(ss_pop_data_i) != $past(ss_rs1_val_i))) begin
            assert (ssp == $past(ssp));
          end
        end
      end
    end else begin : gen_prove_cfi0
      always_comb begin
        assert (!mpelp_save);
        assert (!lpe_active);
        assert (!elp);
        assert (!lpe_fault);
        assert (ssp == 32'd0);
        assert (!ssp_csr_ok);
        assert (!sse_active);
        assert (ss_push_addr == 32'd0);
        assert (ss_pop_addr  == 32'd0);
        assert (!ss_misalign);
        assert (!ss_fault);
        assert (!cfi_fault);
        assert (cfi_fault_cause == 31'd0);
        assert (cfi_fault_tval  == 32'd0);
      end
    end
  endgenerate
`endif

`ifdef FV_MODE_COVER
  always_ff @(posedge clk) begin
    if (f_past_valid && !rst) begin
      // Zicfilp scenarios
      cover (elp && !lpe_fault && insn_valid_i && is_lpad_i &&
             (pc_i[1:0] == 2'b00) && (lpad_imm20_i == 20'd0));
      cover (elp && !lpe_fault && insn_valid_i && is_lpad_i &&
             (pc_i[1:0] == 2'b00) && (lpad_imm20_i != 20'd0) &&
             (x7_val_i[31:12] == lpad_imm20_i));
      cover (elp && lpe_fault && insn_valid_i && !is_lpad_i);
      cover (elp && lpe_fault && insn_valid_i && is_lpad_i && (pc_i[1:0] != 2'b00));
      cover (elp && lpe_fault && insn_valid_i && is_lpad_i && (pc_i[1:0] == 2'b00) &&
             (lpad_imm20_i != 20'd0) && (x7_val_i[31:12] != lpad_imm20_i));
      cover ($past(is_indirect_jmp_i) && $past(insn_commit_i) &&
             $past(lpe_active) && !$past(exp_jmp_exempt) && !$past(debug_mode_i) &&
             !$past(trap_enter_i) && !$past(mret_i) && elp);
      cover ($past(is_indirect_jmp_i) && $past(insn_commit_i) &&
             $past(lpe_active) && ($past(jmp_rs1_i) == 5'd1) && !$past(debug_mode_i) &&
             !$past(trap_enter_i) && !$past(mret_i) && !elp);
      cover ($past(trap_enter_i) && $past(mpelp_save) && !$past(debug_mode_i) && !elp);
      cover ($past(mret_i) && $past(mpelp_restore_i) && $past(exp_target_lpe_en) &&
             !$past(debug_mode_i) && !$past(trap_enter_i) && elp);
      cover ($past(debug_mode_i) && $past(elp) && $past(trap_enter_i) && elp);

      // Zicfiss scenarios
      cover ($past(ssp_csr_wr_i) && ($past(priv_i) == RV_PRIV_M) && (ssp != 32'd0));
      cover (sse_active && !debug_mode_i && ss_commit_push_i && (ssp != 32'd0));
      cover ($past(sse_active) && !$past(debug_mode_i) && !$past(ss_commit_push_i) &&
             $past(ss_commit_pop_i) && ($past(ss_pop_data_i) == $past(ss_rs1_val_i)) &&
             (ssp == ($past(ssp) + 32'd4)));
      cover (ss_fault && cfi_fault && (cfi_fault_cause == RV_CAUSE_SW_CHECK) &&
             (cfi_fault_tval == RV_SW_CHECK_SS));
      cover (lpe_fault && ss_fault && (cfi_fault_tval == RV_SW_CHECK_LPE));
    end
  end
`endif

endmodule
