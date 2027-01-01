// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Standalone Verilator unit test for Magen V Control-Flow Integrity (mgv_cfi):
//   - Zicfilp: valid LPAD label match, wildcard lpad 0, label mismatch fault,
//              unaligned LPAD fault, missing LPAD fault, x1/x5 return exemption,
//              x7 software-guarded exemption, trap entry mpelp_save_o and MRET
//              restore (enabled/disabled target priv), debug mode pause,
//              M vs U privilege enable gating, non-valid bubble suppression.
//   - Zicfiss: ssp_q [1:0] RO-zero masking, M/U CSR access gating, SSPUSH
//              address & commit decrement, SSPOPCHK match increment & mismatch
//              fault without modifying ssp_q, sse_active_o low in M-mode and
//              when menvcfg.SSE=0, debug mode pause.
//   - CFI_EN=0: clean tie-offs with zero faults and inactive enables.

#include <cstdint>
#include <cstdio>

#include "verilated.h"
#include "Vmgv_cfi.h"
#include "Vmgv_cfi_off.h"

namespace {

int g_checks = 0;
int g_fails  = 0;

void check_eq(const char* name, uint64_t got, uint64_t exp) {
  g_checks++;
  if (got != exp) {
    std::fprintf(stderr, "FAIL [%s]: got=0x%llx exp=0x%llx\n",
                 name,
                 static_cast<unsigned long long>(got),
                 static_cast<unsigned long long>(exp));
    g_fails++;
  }
}

void check_true(const char* name, bool cond) {
  g_checks++;
  if (!cond) {
    std::fprintf(stderr, "FAIL [%s]: condition was false\n", name);
    g_fails++;
  }
}

constexpr uint8_t PRIV_U = 0;
constexpr uint8_t PRIV_M = 3;

constexpr uint32_t CAUSE_SW_CHECK  = 18;
constexpr uint32_t SW_CHECK_LPE    = 2;
constexpr uint32_t SW_CHECK_SS     = 3;

template <typename Dut>
void clear_inputs(Dut& dut) {
  dut.priv_i             = PRIV_U;
  dut.debug_mode_i       = 0;
  dut.mseccfg_mlpe_i     = 0;
  dut.menvcfg_lpe_i      = 0;
  dut.menvcfg_sse_i      = 0;
  dut.insn_valid_i       = 0;
  dut.insn_commit_i      = 0;
  dut.pc_i               = 0x80000000U;
  dut.is_lpad_i          = 0;
  dut.lpad_imm20_i       = 0;
  dut.x7_val_i           = 0;
  dut.is_indirect_jmp_i  = 0;
  dut.jmp_rs1_i          = 0;
  dut.trap_enter_i       = 0;
  dut.mret_i             = 0;
  dut.mpelp_restore_i    = 0;
  dut.mret_target_priv_i = PRIV_U;
  dut.ssp_csr_wr_i       = 0;
  dut.ssp_csr_wdata_i    = 0;
  dut.ss_commit_push_i   = 0;
  dut.ss_commit_pop_i    = 0;
  dut.ss_pop_data_i      = 0;
  dut.ss_rs1_val_i       = 0;
}

template <typename Dut>
void tick(Dut& dut) {
  dut.clk = 0;
  dut.eval();
  dut.clk = 1;
  dut.eval();
  dut.clk = 0;
  dut.eval();
}

template <typename Dut>
void reset_dut(Dut& dut) {
  clear_inputs(dut);
  dut.rst = 1;
  tick(dut);
  tick(dut);
  dut.rst = 0;
  dut.eval();
}

void commit_indirect_jmp(Vmgv_cfi& dut, uint8_t rs1) {
  dut.insn_valid_i      = 1;
  dut.insn_commit_i     = 1;
  dut.is_indirect_jmp_i = 1;
  dut.jmp_rs1_i         = rs1;
  dut.is_lpad_i         = 0;
  tick(dut);
  dut.insn_valid_i      = 0;
  dut.insn_commit_i     = 0;
  dut.is_indirect_jmp_i = 0;
  dut.eval();
}

void test_zicfilp() {
  Vmgv_cfi dut;
  reset_dut(dut);

  // Reset state: no ELP expected, no faults.
  check_eq("lp_reset_elp", dut.elp_o, 0);
  check_eq("lp_reset_fault", dut.lpe_fault_o, 0);
  check_eq("lp_reset_cfi_fault", dut.cfi_fault_o, 0);

  // M vs U privilege enable gating.
  dut.priv_i         = PRIV_M;
  dut.mseccfg_mlpe_i = 0;
  dut.menvcfg_lpe_i  = 1;
  dut.eval();
  check_eq("lp_gate_m_off_u_on", dut.lpe_active_o, 0);

  dut.mseccfg_mlpe_i = 1;
  dut.menvcfg_lpe_i  = 0;
  dut.eval();
  check_eq("lp_gate_m_on_u_off", dut.lpe_active_o, 1);

  dut.priv_i = PRIV_U;
  dut.eval();
  check_eq("lp_gate_u_off_m_on", dut.lpe_active_o, 0);

  dut.menvcfg_lpe_i = 1;
  dut.eval();
  check_eq("lp_gate_u_on", dut.lpe_active_o, 1);

  // Indirect jump with non-exempt rs1 sets elp_q when enabled.
  dut.priv_i         = PRIV_U;
  dut.menvcfg_lpe_i  = 0;
  commit_indirect_jmp(dut, 10);  // a0, but disabled
  check_eq("lp_jmp_disabled_no_elp", dut.elp_o, 0);

  dut.menvcfg_lpe_i = 1;
  commit_indirect_jmp(dut, 10);  // a0, enabled
  check_eq("lp_jmp_a0_sets_elp", dut.elp_o, 1);

  // Valid LPAD with exact 20-bit label match clears elp_q without fault.
  dut.insn_valid_i = 1;
  dut.pc_i         = 0x80000100U;
  dut.is_lpad_i    = 1;
  dut.lpad_imm20_i = 0xABCDE;
  dut.x7_val_i     = 0xABCDE123U;
  dut.eval();
  check_eq("lp_lpad_match_no_fault", dut.lpe_fault_o, 0);
  check_eq("lp_lpad_match_no_cfi_fault", dut.cfi_fault_o, 0);
  dut.insn_commit_i = 1;
  tick(dut);
  dut.insn_valid_i  = 0;
  dut.insn_commit_i = 0;
  dut.is_lpad_i     = 0;
  dut.eval();
  check_eq("lp_lpad_match_clears_elp", dut.elp_o, 0);

  // Valid wildcard LPAD (imm20 == 0) matches any x7 value.
  commit_indirect_jmp(dut, 6);  // t1
  check_eq("lp_jmp_t1_sets_elp", dut.elp_o, 1);
  dut.insn_valid_i  = 1;
  dut.pc_i          = 0x80000200U;
  dut.is_lpad_i     = 1;
  dut.lpad_imm20_i  = 0x00000;
  dut.x7_val_i      = 0xDEADBEEFU;
  dut.eval();
  check_eq("lp_wildcard_no_fault", dut.lpe_fault_o, 0);
  dut.insn_commit_i = 1;
  tick(dut);
  dut.insn_valid_i  = 0;
  dut.insn_commit_i = 0;
  dut.is_lpad_i     = 0;
  dut.eval();
  check_eq("lp_wildcard_clears_elp", dut.elp_o, 0);

  // LPAD when elp_q == 0 is harmless (no fault).
  dut.insn_valid_i = 1;
  dut.pc_i         = 0x80000202U;  // unaligned, but elp_q == 0
  dut.is_lpad_i    = 1;
  dut.lpad_imm20_i = 0x12345;
  dut.x7_val_i     = 0x99999000U;
  dut.eval();
  check_eq("lp_no_elp_lpad_ok", dut.lpe_fault_o, 0);
  dut.insn_valid_i = 0;
  dut.is_lpad_i    = 0;

  // Label mismatch fault (cause=18, tval=2).
  commit_indirect_jmp(dut, 10);
  dut.insn_valid_i = 1;
  dut.pc_i         = 0x80000300U;
  dut.is_lpad_i    = 1;
  dut.lpad_imm20_i = 0x11111;
  dut.x7_val_i     = 0x11112000U;
  dut.eval();
  check_eq("lp_label_mismatch_fault", dut.lpe_fault_o, 1);
  check_eq("lp_label_mismatch_cfi", dut.cfi_fault_o, 1);
  check_eq("lp_label_mismatch_cause", dut.cfi_fault_cause_o, CAUSE_SW_CHECK);
  check_eq("lp_label_mismatch_tval", dut.cfi_fault_tval_o, SW_CHECK_LPE);

  // Lower 12 bits of x7 are ignored during label comparison.
  dut.x7_val_i = 0x11111FFFU;
  dut.eval();
  check_eq("lp_label_low12_ignored", dut.lpe_fault_o, 0);

  // Unaligned LPAD fault (pc[1:0] != 0).
  dut.pc_i         = 0x80000302U;
  dut.lpad_imm20_i = 0;
  dut.eval();
  check_eq("lp_unaligned_fault", dut.lpe_fault_o, 1);
  check_eq("lp_unaligned_cause", dut.cfi_fault_cause_o, CAUSE_SW_CHECK);
  check_eq("lp_unaligned_tval", dut.cfi_fault_tval_o, SW_CHECK_LPE);

  // Missing LPAD fault.
  dut.pc_i      = 0x80000304U;
  dut.is_lpad_i = 0;
  dut.eval();
  check_eq("lp_missing_fault", dut.lpe_fault_o, 1);
  check_eq("lp_missing_tval", dut.cfi_fault_tval_o, SW_CHECK_LPE);

  // Non-valid bubble suppresses combinational landing-pad fault.
  dut.insn_valid_i = 0;
  dut.eval();
  check_eq("lp_bubble_no_fault", dut.lpe_fault_o, 0);

  // Debug mode pauses landing-pad fault checks and preserves elp_q.
  dut.insn_valid_i = 1;
  dut.debug_mode_i = 1;
  dut.is_lpad_i    = 0;
  dut.eval();
  check_eq("lp_debug_suppress_fault", dut.lpe_fault_o, 0);
  // Attempting trap/mret/commit during debug mode must preserve elp_q=1.
  dut.trap_enter_i  = 1;
  dut.insn_commit_i = 1;
  tick(dut);
  check_eq("lp_debug_preserves_elp", dut.elp_o, 1);
  dut.trap_enter_i  = 0;
  dut.insn_commit_i = 0;
  dut.debug_mode_i  = 0;
  dut.insn_valid_i  = 0;
  dut.eval();

  // Trap entry saves elp_q to mpelp_save_o and resets elp_q to 0.
  check_eq("lp_trap_mpelp_save_1", dut.mpelp_save_o, 1);
  dut.trap_enter_i = 1;
  tick(dut);
  dut.trap_enter_i = 0;
  dut.eval();
  check_eq("lp_trap_clears_elp", dut.elp_o, 0);
  check_eq("lp_trap_mpelp_save_0", dut.mpelp_save_o, 0);

  // MRET restores elp_q from mpelp_restore_i when target priv has xLPE=1.
  dut.mseccfg_mlpe_i     = 0;
  dut.menvcfg_lpe_i      = 1;
  dut.mret_target_priv_i = PRIV_U;
  dut.mpelp_restore_i    = 1;
  dut.mret_i             = 1;
  tick(dut);
  dut.mret_i = 0;
  dut.eval();
  check_eq("lp_mret_u_en_restores_1", dut.elp_o, 1);

  // MRET clears elp_q when target priv has xLPE=0 even if mpelp_restore_i=1.
  dut.mret_target_priv_i = PRIV_M;  // mseccfg_mlpe_i=0
  dut.mpelp_restore_i    = 1;
  dut.mret_i             = 1;
  tick(dut);
  dut.mret_i = 0;
  dut.eval();
  check_eq("lp_mret_m_dis_clears_0", dut.elp_o, 0);

  // MRET to M-mode with mseccfg_mlpe_i=1 restores 1.
  dut.mseccfg_mlpe_i     = 1;
  dut.menvcfg_lpe_i      = 0;
  dut.mret_target_priv_i = PRIV_M;
  dut.mpelp_restore_i    = 1;
  dut.mret_i             = 1;
  tick(dut);
  dut.mret_i = 0;
  dut.eval();
  check_eq("lp_mret_m_en_restores_1", dut.elp_o, 1);

  // Return exemptions: x1 (ra) and x5 (t0) clear elp_q.
  dut.priv_i         = PRIV_M;
  dut.mseccfg_mlpe_i = 1;
  commit_indirect_jmp(dut, 1);  // x1
  check_eq("lp_exempt_x1", dut.elp_o, 0);

  commit_indirect_jmp(dut, 10);
  check_eq("lp_set_before_x5", dut.elp_o, 1);
  commit_indirect_jmp(dut, 5);  // x5
  check_eq("lp_exempt_x5", dut.elp_o, 0);

  // Software-guarded indirect jump exemption: x7 (t2).
  commit_indirect_jmp(dut, 10);
  check_eq("lp_set_before_x7", dut.elp_o, 1);
  commit_indirect_jmp(dut, 7);  // x7
  check_eq("lp_exempt_x7", dut.elp_o, 0);

  // Neighbor registers (x6, x8) are NOT exempt.
  commit_indirect_jmp(dut, 6);
  check_eq("lp_not_exempt_x6", dut.elp_o, 1);
  commit_indirect_jmp(dut, 1);
  check_eq("lp_clear_after_x6", dut.elp_o, 0);
  commit_indirect_jmp(dut, 8);
  check_eq("lp_not_exempt_x8", dut.elp_o, 1);
  commit_indirect_jmp(dut, 1);

  // Indirect jump while disabled clears any lingering elp_q.
  commit_indirect_jmp(dut, 10);
  check_eq("lp_set_before_dis_jmp", dut.elp_o, 1);
  dut.mseccfg_mlpe_i = 0;
  commit_indirect_jmp(dut, 10);
  check_eq("lp_dis_jmp_clears_elp", dut.elp_o, 0);
}

void test_zicfiss() {
  Vmgv_cfi dut;
  reset_dut(dut);

  // Reset state.
  check_eq("ss_reset_ssp", dut.ssp_o, 0);
  check_eq("ss_reset_misalign", dut.ss_misalign_o, 0);
  check_eq("ss_reset_fault", dut.ss_fault_o, 0);

  // sse_active_o low in M-mode regardless of menvcfg.SSE.
  dut.priv_i        = PRIV_M;
  dut.menvcfg_sse_i = 0;
  dut.eval();
  check_eq("ss_active_m_sse0", dut.sse_active_o, 0);
  check_eq("ss_csr_ok_m_sse0", dut.ssp_csr_ok_o, 1);

  dut.menvcfg_sse_i = 1;
  dut.eval();
  check_eq("ss_active_m_sse1", dut.sse_active_o, 0);
  check_eq("ss_csr_ok_m_sse1", dut.ssp_csr_ok_o, 1);

  // U-mode gating with menvcfg.SSE.
  dut.priv_i        = PRIV_U;
  dut.menvcfg_sse_i = 0;
  dut.eval();
  check_eq("ss_active_u_sse0", dut.sse_active_o, 0);
  check_eq("ss_csr_ok_u_sse0", dut.ssp_csr_ok_o, 0);

  dut.menvcfg_sse_i = 1;
  dut.eval();
  check_eq("ss_active_u_sse1", dut.sse_active_o, 1);
  check_eq("ss_csr_ok_u_sse1", dut.ssp_csr_ok_o, 1);

  // U-mode CSR write blocked when menvcfg.SSE=0.
  dut.menvcfg_sse_i   = 0;
  dut.ssp_csr_wr_i    = 1;
  dut.ssp_csr_wdata_i = 0x20001003U;
  tick(dut);
  dut.ssp_csr_wr_i = 0;
  dut.eval();
  check_eq("ss_u_write_blocked", dut.ssp_o, 0);

  // M-mode CSR write allowed when menvcfg.SSE=0; bits [1:0] masked to 0.
  dut.priv_i          = PRIV_M;
  dut.menvcfg_sse_i   = 0;
  dut.ssp_csr_wr_i    = 1;
  dut.ssp_csr_wdata_i = 0x200010FFU;
  tick(dut);
  dut.ssp_csr_wr_i = 0;
  dut.eval();
  check_eq("ss_m_write_mask_low2", dut.ssp_o, 0x200010FCU);
  check_eq("ss_misalign_zero", dut.ss_misalign_o, 0);

  // U-mode CSR write allowed when menvcfg.SSE=1; bits [1:0] masked to 0.
  dut.priv_i          = PRIV_U;
  dut.menvcfg_sse_i   = 1;
  dut.ssp_csr_wr_i    = 1;
  dut.ssp_csr_wdata_i = 0x20002013U;
  tick(dut);
  dut.ssp_csr_wr_i = 0;
  dut.eval();
  check_eq("ss_u_write_mask_low2", dut.ssp_o, 0x20002010U);

  // Push/pop address helpers.
  check_eq("ss_push_addr", dut.ss_push_addr_o, 0x2000200CU);
  check_eq("ss_pop_addr", dut.ss_pop_addr_o, 0x20002010U);

  // SSPUSH in M-mode must NOT decrement ssp_q (sse_active_o=0).
  dut.priv_i           = PRIV_M;
  dut.ss_commit_push_i = 1;
  tick(dut);
  dut.ss_commit_push_i = 0;
  dut.eval();
  check_eq("ss_push_ignored_in_m", dut.ssp_o, 0x20002010U);

  // SSPUSH in U-mode with menvcfg.SSE=1 decrements ssp_q by 4.
  dut.priv_i           = PRIV_U;
  dut.menvcfg_sse_i    = 1;
  dut.ss_commit_push_i = 1;
  tick(dut);
  dut.ss_commit_push_i = 0;
  dut.eval();
  check_eq("ss_push_dec_1", dut.ssp_o, 0x2000200CU);
  check_eq("ss_push_addr_2", dut.ss_push_addr_o, 0x20002008U);
  check_eq("ss_pop_addr_2", dut.ss_pop_addr_o, 0x2000200CU);

  // Second SSPUSH.
  dut.ss_commit_push_i = 1;
  tick(dut);
  dut.ss_commit_push_i = 0;
  dut.eval();
  check_eq("ss_push_dec_2", dut.ssp_o, 0x20002008U);

  // SSPOPCHK match: no fault, increments ssp_q by 4.
  dut.ss_commit_pop_i = 1;
  dut.ss_pop_data_i   = 0x80004444U;
  dut.ss_rs1_val_i    = 0x80004444U;
  dut.eval();
  check_eq("ss_pop_match_no_fault", dut.ss_fault_o, 0);
  check_eq("ss_pop_match_no_cfi", dut.cfi_fault_o, 0);
  tick(dut);
  dut.ss_commit_pop_i = 0;
  dut.eval();
  check_eq("ss_pop_match_inc", dut.ssp_o, 0x2000200CU);

  // SSPOPCHK mismatch: asserts fault (cause=18, tval=3) and does NOT modify ssp_q.
  dut.ss_commit_pop_i = 1;
  dut.ss_pop_data_i   = 0x80004444U;
  dut.ss_rs1_val_i    = 0x80009999U;
  dut.eval();
  check_eq("ss_pop_mismatch_fault", dut.ss_fault_o, 1);
  check_eq("ss_pop_mismatch_cfi", dut.cfi_fault_o, 1);
  check_eq("ss_pop_mismatch_cause", dut.cfi_fault_cause_o, CAUSE_SW_CHECK);
  check_eq("ss_pop_mismatch_tval", dut.cfi_fault_tval_o, SW_CHECK_SS);
  tick(dut);
  dut.ss_commit_pop_i = 0;
  dut.eval();
  check_eq("ss_pop_mismatch_keeps_ssp", dut.ssp_o, 0x2000200CU);

  // Debug mode suppresses SSPOPCHK fault and SSP update.
  dut.debug_mode_i    = 1;
  dut.ss_commit_pop_i = 1;
  dut.ss_pop_data_i   = 0x11111111U;
  dut.ss_rs1_val_i    = 0x22222222U;
  dut.eval();
  check_eq("ss_debug_suppress_fault", dut.ss_fault_o, 0);
  tick(dut);
  dut.ss_commit_pop_i  = 0;
  dut.ss_commit_push_i = 1;
  tick(dut);
  dut.ss_commit_push_i = 0;
  dut.debug_mode_i     = 0;
  dut.eval();
  check_eq("ss_debug_preserves_ssp", dut.ssp_o, 0x2000200CU);

  // SSPOPCHK mismatch ignored when menvcfg.SSE=0.
  dut.menvcfg_sse_i   = 0;
  dut.ss_commit_pop_i = 1;
  dut.ss_pop_data_i   = 0x12345678U;
  dut.ss_rs1_val_i    = 0x87654321U;
  dut.eval();
  check_eq("ss_pop_disabled_no_fault", dut.ss_fault_o, 0);
  tick(dut);
  dut.ss_commit_pop_i = 0;
  dut.eval();
  check_eq("ss_pop_disabled_keeps_ssp", dut.ssp_o, 0x2000200CU);
}

void test_cfi_disabled() {
  Vmgv_cfi_off dut;
  reset_dut(dut);

  dut.priv_i            = PRIV_U;
  dut.mseccfg_mlpe_i    = 1;
  dut.menvcfg_lpe_i     = 1;
  dut.menvcfg_sse_i     = 1;
  dut.insn_valid_i      = 1;
  dut.insn_commit_i     = 1;
  dut.is_indirect_jmp_i = 1;
  dut.jmp_rs1_i         = 10;
  dut.ssp_csr_wr_i      = 1;
  dut.ssp_csr_wdata_i   = 0x20001000U;
  tick(dut);

  dut.ss_commit_pop_i = 1;
  dut.ss_pop_data_i   = 0x1;
  dut.ss_rs1_val_i    = 0x2;
  dut.eval();

  check_eq("off_lpe_active", dut.lpe_active_o, 0);
  check_eq("off_elp", dut.elp_o, 0);
  check_eq("off_mpelp_save", dut.mpelp_save_o, 0);
  check_eq("off_lpe_fault", dut.lpe_fault_o, 0);
  check_eq("off_sse_active", dut.sse_active_o, 0);
  check_eq("off_ssp_csr_ok", dut.ssp_csr_ok_o, 0);
  check_eq("off_ssp", dut.ssp_o, 0);
  check_eq("off_ss_push_addr", dut.ss_push_addr_o, 0);
  check_eq("off_ss_pop_addr", dut.ss_pop_addr_o, 0);
  check_eq("off_ss_misalign", dut.ss_misalign_o, 0);
  check_eq("off_ss_fault", dut.ss_fault_o, 0);
  check_eq("off_cfi_fault", dut.cfi_fault_o, 0);
  check_eq("off_cfi_cause", dut.cfi_fault_cause_o, 0);
  check_eq("off_cfi_tval", dut.cfi_fault_tval_o, 0);

  dut.priv_i = PRIV_M;
  dut.eval();
  check_eq("off_m_lpe_active", dut.lpe_active_o, 0);
  check_eq("off_m_ssp_csr_ok", dut.ssp_csr_ok_o, 0);
  check_true("off_sanity", true);
}

}  // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);

  test_zicfilp();
  test_zicfiss();
  test_cfi_disabled();

  std::printf("test_mgv_cfi: %d checks, %d failures -> %s\n",
              g_checks, g_fails, (g_fails == 0) ? "PASS" : "FAIL");
  return (g_fails == 0) ? 0 : 1;
}
