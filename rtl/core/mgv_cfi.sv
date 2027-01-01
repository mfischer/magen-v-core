// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Magen V Control-Flow Integrity (Zicfilp + Zicfiss) unit.
// Implements M+U-mode forward-edge landing-pad tracking/checking (Zicfilp) and
// backward-edge shadow-stack pointer ownership/checking (Zicfiss) matching the
// Sail RISC-V architectural specifications.
//
// SV-2012 subset:
//   - Active-high synchronous reset (rst) on control/state FFs.
//   - No wildcard imports, no wire, no '{...} patterns, no / or %.
//   - Explicit default: in every case, zero inferred latches.

module mgv_cfi #(
  parameter bit CFI_EN = 1'b1
) (
  input  logic                 clk,
  input  logic                 rst,

  // Privilege, debug, and CSR enable inputs
  input  rv_isa_pkg::rv_priv_e priv_i,
  input  logic                 debug_mode_i,
  input  logic                 mseccfg_mlpe_i,
  input  logic                 menvcfg_lpe_i,
  input  logic                 menvcfg_sse_i,

  // Instruction check and commit interface (Zicfilp)
  input  logic                 insn_valid_i,
  input  logic                 insn_commit_i,
  input  logic [31:0]          pc_i,
  input  logic                 is_lpad_i,
  input  logic [19:0]          lpad_imm20_i,
  input  logic [31:0]          x7_val_i,
  input  logic                 is_indirect_jmp_i,
  input  logic [4:0]           jmp_rs1_i,

  // Trap and MRET ELP save/restore interface (Zicfilp)
  input  logic                 trap_enter_i,
  output logic                 mpelp_save_o,
  input  logic                 mret_i,
  input  logic                 mpelp_restore_i,
  input  rv_isa_pkg::rv_priv_e mret_target_priv_i,

  // Zicfilp status and fault outputs
  output logic                 lpe_active_o,
  output logic                 elp_o,
  output logic                 lpe_fault_o,

  // Shadow stack CSR interface (Zicfiss)
  input  logic                 ssp_csr_wr_i,
  input  logic [31:0]          ssp_csr_wdata_i,
  output logic [31:0]          ssp_o,
  output logic                 ssp_csr_ok_o,

  // Shadow stack operation interface (Zicfiss)
  input  logic                 ss_commit_push_i,
  input  logic                 ss_commit_pop_i,
  input  logic [31:0]          ss_pop_data_i,
  input  logic [31:0]          ss_rs1_val_i,

  // Zicfiss status, address helpers, and fault outputs
  output logic                 sse_active_o,
  output logic [31:0]          ss_push_addr_o,
  output logic [31:0]          ss_pop_addr_o,
  output logic                 ss_misalign_o,
  output logic                 ss_fault_o,

  // Combined software-check fault summary
  output logic                 cfi_fault_o,
  output logic [30:0]          cfi_fault_cause_o,
  output logic [31:0]          cfi_fault_tval_o
);

  import rv_isa_pkg::RV_CAUSE_SW_CHECK;
  import rv_isa_pkg::RV_PRIV_M;
  import rv_isa_pkg::RV_PRIV_U;
  import rv_isa_pkg::RV_SW_CHECK_LPE;
  import rv_isa_pkg::RV_SW_CHECK_SS;

  generate
    if (CFI_EN) begin : gen_cfi
      logic        elp_q;
      logic [31:0] ssp_q;

      logic        target_lpe_en;
      logic        jmp_is_exempt;
      logic        lpe_label_mismatch;
      logic        lpe_unaligned_pc;
      logic        lpe_clear_ok;

      logic [31:0] ss_push_addr;
      logic [31:0] ss_pop_inc_addr;
      logic        ss_pop_mismatch;

      /* verilator lint_off UNUSEDSIGNAL */
      logic unused_cfi_bits;
      assign unused_cfi_bits = &{
        1'b0,
        pc_i[31:2],
        x7_val_i[11:0],
        ssp_csr_wdata_i[1:0],
        ss_pop_inc_addr[1:0]
      };
      /* verilator lint_on UNUSEDSIGNAL */

      // ---------------------------------------------------------------------
      // Zicfilp: Forward-Edge Landing Pad Tracking & Checking (M+U, no S)
      // ---------------------------------------------------------------------
      assign lpe_active_o = (priv_i == RV_PRIV_M) ? mseccfg_mlpe_i : menvcfg_lpe_i;
      assign target_lpe_en = (mret_target_priv_i == RV_PRIV_M) ?
                             mseccfg_mlpe_i : menvcfg_lpe_i;

      // Exempt indirect jumps: return (x1/x5) and software-guarded (x7).
      assign jmp_is_exempt = (jmp_rs1_i == 5'd1) ||
                             (jmp_rs1_i == 5'd5) ||
                             (jmp_rs1_i == 5'd7);

      assign lpe_unaligned_pc   = (pc_i[1:0] != 2'b00);
      assign lpe_label_mismatch = (lpad_imm20_i != 20'd0) &&
                                  (x7_val_i[31:12] != lpad_imm20_i);

      always_comb begin
        lpe_fault_o  = 1'b0;
        lpe_clear_ok = 1'b0;
        if (insn_valid_i && !debug_mode_i && elp_q) begin
          if (!is_lpad_i) begin
            lpe_fault_o = 1'b1;
          end else if (lpe_unaligned_pc || lpe_label_mismatch) begin
            lpe_fault_o = 1'b1;
          end else begin
            lpe_clear_ok = 1'b1;
          end
        end
      end

      always_ff @(posedge clk) begin
        if (rst) begin
          elp_q <= 1'b0;
        end else if (!debug_mode_i) begin
          if (trap_enter_i) begin
            elp_q <= 1'b0;
          end else if (mret_i) begin
            elp_q <= target_lpe_en ? mpelp_restore_i : 1'b0;
          end else if (insn_commit_i) begin
            if (is_indirect_jmp_i) begin
              elp_q <= (lpe_active_o && !jmp_is_exempt) ? 1'b1 : 1'b0;
            end else if (lpe_clear_ok) begin
              elp_q <= 1'b0;
            end
          end
        end
      end

      assign elp_o        = elp_q;
      assign mpelp_save_o = elp_q;

      // ---------------------------------------------------------------------
      // Zicfiss: Backward-Edge Shadow Stack (U-mode execution only)
      // ---------------------------------------------------------------------
      assign sse_active_o    = (priv_i == RV_PRIV_U) && menvcfg_sse_i;
      assign ssp_csr_ok_o    = (priv_i == RV_PRIV_M) || menvcfg_sse_i;
      assign ss_push_addr    = ssp_q - 32'd4;
      assign ss_pop_inc_addr = ssp_q + 32'd4;
      assign ss_pop_mismatch = (ss_pop_data_i != ss_rs1_val_i);

      assign ss_push_addr_o = ss_push_addr;
      assign ss_pop_addr_o  = ssp_q;
      assign ss_misalign_o  = (ssp_q[1:0] != 2'b00);
      assign ssp_o          = {ssp_q[31:2], 2'b00};

      assign ss_fault_o = sse_active_o && !debug_mode_i &&
                          ss_commit_pop_i && ss_pop_mismatch;

      always_ff @(posedge clk) begin
        if (rst) begin
          ssp_q <= 32'd0;
        end else if (ssp_csr_wr_i && ssp_csr_ok_o) begin
          ssp_q <= {ssp_csr_wdata_i[31:2], 2'b00};
        end else if (sse_active_o && !debug_mode_i) begin
          if (ss_commit_push_i) begin
            ssp_q <= {ss_push_addr[31:2], 2'b00};
          end else if (ss_commit_pop_i && !ss_pop_mismatch) begin
            ssp_q <= {ss_pop_inc_addr[31:2], 2'b00};
          end
        end
      end

      // ---------------------------------------------------------------------
      // Combined Software-Check Fault Reporting
      // ---------------------------------------------------------------------
      always_comb begin
        cfi_fault_o       = 1'b0;
        cfi_fault_cause_o = 31'd0;
        cfi_fault_tval_o  = 32'd0;
        if (lpe_fault_o) begin
          cfi_fault_o       = 1'b1;
          cfi_fault_cause_o = RV_CAUSE_SW_CHECK;
          cfi_fault_tval_o  = RV_SW_CHECK_LPE;
        end else if (ss_fault_o) begin
          cfi_fault_o       = 1'b1;
          cfi_fault_cause_o = RV_CAUSE_SW_CHECK;
          cfi_fault_tval_o  = RV_SW_CHECK_SS;
        end
      end
    end else begin : gen_no_cfi
      /* verilator lint_off UNUSEDSIGNAL */
      logic unused_inputs;
      assign unused_inputs = &{
        1'b0,
        clk,
        rst,
        priv_i,
        debug_mode_i,
        mseccfg_mlpe_i,
        menvcfg_lpe_i,
        menvcfg_sse_i,
        insn_valid_i,
        insn_commit_i,
        pc_i,
        is_lpad_i,
        lpad_imm20_i,
        x7_val_i,
        is_indirect_jmp_i,
        jmp_rs1_i,
        trap_enter_i,
        mret_i,
        mpelp_restore_i,
        mret_target_priv_i,
        ssp_csr_wr_i,
        ssp_csr_wdata_i,
        ss_commit_push_i,
        ss_commit_pop_i,
        ss_pop_data_i,
        ss_rs1_val_i
      };
      /* verilator lint_on UNUSEDSIGNAL */

      assign mpelp_save_o      = 1'b0;
      assign lpe_active_o      = 1'b0;
      assign elp_o             = 1'b0;
      assign lpe_fault_o       = 1'b0;
      assign ssp_o             = 32'd0;
      assign ssp_csr_ok_o      = 1'b0;
      assign sse_active_o      = 1'b0;
      assign ss_push_addr_o    = 32'd0;
      assign ss_pop_addr_o     = 32'd0;
      assign ss_misalign_o     = 1'b0;
      assign ss_fault_o        = 1'b0;
      assign cfi_fault_o       = 1'b0;
      assign cfi_fault_cause_o = 31'd0;
      assign cfi_fault_tval_o  = 32'd0;
    end
  endgenerate

endmodule
