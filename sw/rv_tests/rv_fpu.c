// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0

#include "rv_test_common.h"

static volatile uint32_t g_trap_hits = 0u;
static volatile uint32_t g_last_cause = 0u;
static volatile uint32_t g_fp_buf[16];

static inline uint32_t csr_read_mstatus(void) {
  uint32_t v;
  __asm__ volatile("csrr %0, mstatus" : "=r"(v));
  return v;
}

static inline void csr_write_mstatus(uint32_t v) {
  __asm__ volatile("csrw mstatus, %0" : : "r"(v));
}

static inline uint32_t csr_read_mepc(void) {
  uint32_t v;
  __asm__ volatile("csrr %0, mepc" : "=r"(v));
  return v;
}

static inline void csr_write_mepc(uint32_t v) {
  __asm__ volatile("csrw mepc, %0" : : "r"(v));
}

static inline uint32_t csr_read_fcsr(void) {
  uint32_t v;
  __asm__ volatile("frcsr %0" : "=r"(v));
  return v;
}

static inline void csr_write_fcsr(uint32_t v) {
  __asm__ volatile("fscsr %0" : : "r"(v));
}

static inline uint32_t csr_read_fflags(void) {
  uint32_t v;
  __asm__ volatile("frflags %0" : "=r"(v));
  return v;
}

static inline void csr_write_fflags(uint32_t v) {
  __asm__ volatile("fsflags %0" : : "r"(v));
}

static inline uint32_t csr_read_frm(void) {
  uint32_t v;
  __asm__ volatile("frrm %0" : "=r"(v));
  return v;
}

static inline void csr_write_frm(uint32_t v) {
  __asm__ volatile("fsrm %0" : : "r"(v));
}

void rv_trap_handler(void) {
  uint32_t mcause;
  __asm__ volatile("csrr %0, mcause" : "=r"(mcause));
  g_last_cause = mcause;
  g_trap_hits++;
  if ((mcause & 0x80000000u) == 0u) {
    uint32_t mepc = csr_read_mepc();
    uint16_t hw = *(const volatile uint16_t *)(uintptr_t)mepc;
    uint32_t step = ((hw & 0x3u) != 0x3u) ? 2u : 4u;
    csr_write_mepc(mepc + step);
  }
}

static inline uint32_t fmv_x_w(uint32_t x) {
  uint32_t r;
  __asm__ volatile(
      "fmv.w.x ft0, %1\n"
      "fmv.x.w %0, ft0\n"
      : "=r"(r) : "r"(x) : "ft0");
  return r;
}

static uint32_t test_fs_off_trap(void) {
  csr_write_mstatus(0u); /* Deterministic reset state: FS = 00 (Off) */
  uint32_t ms = csr_read_mstatus();
  ms &= ~(3u << 13); /* FS = 00 (Off) */
  csr_write_mstatus(ms);
  g_trap_hits = 0u;
  g_last_cause = 0u;
  __asm__ volatile(
      ".option push\n"
      ".option norvc\n"
      "fadd.s ft0, ft1, ft2\n"
      ".option pop\n");
  if (g_trap_hits != 1u || (g_last_cause & 0xFFFu) != 2u) return 1u;

  /* Also check frcsr traps when FS=00 */
  __asm__ volatile(
      ".option push\n"
      ".option norvc\n"
      "csrr t0, fcsr\n"
      ".option pop\n"
      : : : "t0");
  if (g_trap_hits != 2u || (g_last_cause & 0xFFFu) != 2u) return 2u;
  return 0u;
}

static uint32_t test_fp_load_store_and_rvc(void) {
  const uint32_t pat0 = 0x3FC00000u; /* 1.5 */
  const uint32_t pat1 = 0x40200000u; /* 2.5 */
  const uint32_t pat2 = 0xBF800000u; /* -1.0 */
  const uint32_t pat3 = 0x40800000u; /* 4.0 */
  g_fp_buf[0] = pat0;
  g_fp_buf[1] = pat1;
  g_fp_buf[2] = pat2;
  g_fp_buf[3] = pat3;

  uint32_t r0 = 0u, r1 = 0u, r2 = 0u, r3 = 0u;

  /* Standard FLW / FSW */
  __asm__ volatile(
      ".option push\n.option norvc\n"
      "flw ft0, 0(%1)\n"
      "fsw ft0, 16(%1)\n"
      "fmv.x.w %0, ft0\n"
      ".option pop\n"
      : "=r"(r0) : "r"(g_fp_buf) : "ft0", "memory");
  if (r0 != pat0 || g_fp_buf[4] != pat0) return 10u;

  /* Compressed C.FLW / C.FSW (uses rvc regs s0/a0..a5 -> fs0/fa0..fa5) */
  __asm__ volatile(
      ".option push\n.option rvc\n"
      "c.flw fa0, 4(%1)\n"
      "c.fsw fa0, 20(%1)\n"
      "c.flw fa1, 8(%1)\n"
      "c.fsw fa1, 24(%1)\n"
      ".option pop\n"
      "fmv.x.w %0, fa0\n"
      : "=r"(r1) : "r"(g_fp_buf) : "fa0", "fa1", "memory");
  if (r1 != pat1 || g_fp_buf[5] != pat1 || g_fp_buf[6] != pat2) return 11u;

  /* Compressed C.FLWSP / C.FSWSP using stack slot */
  __asm__ volatile(
      "addi sp, sp, -16\n"
      "sw %2, 0(sp)\n"
      ".option push\n.option rvc\n"
      "c.flwsp ft0, 0(sp)\n"
      "c.fswsp ft0, 4(sp)\n"
      ".option pop\n"
      "lw %0, 4(sp)\n"
      "fmv.x.w %1, ft0\n"
      "addi sp, sp, 16\n"
      : "=&r"(r2), "=&r"(r3) : "r"(pat3) : "ft0", "memory");
  if (r2 != pat3 || r3 != pat3) return 12u;

  return 0u;
}

static uint32_t test_fp_arith_fma(void) {
  uint32_t r = 0u;
  const uint32_t f_1_5  = 0x3FC00000u;
  const uint32_t f_2_5  = 0x40200000u;
  const uint32_t f_3_0  = 0x40400000u;
  const uint32_t f_4_0  = 0x40800000u;
  const uint32_t f_16_0 = 0x41800000u;

  /* FADD: 1.5 + 2.5 = 4.0 */
  __asm__ volatile("fmv.w.x ft0, %1\nfmv.w.x ft1, %2\nfadd.s ft2, ft0, ft1\nfmv.x.w %0, ft2"
                   : "=r"(r) : "r"(f_1_5), "r"(f_2_5) : "ft0", "ft1", "ft2");
  if (r != f_4_0) return 20u;

  /* FSUB: 4.0 - 1.5 = 2.5 */
  __asm__ volatile("fmv.w.x ft0, %1\nfmv.w.x ft1, %2\nfsub.s ft2, ft0, ft1\nfmv.x.w %0, ft2"
                   : "=r"(r) : "r"(f_4_0), "r"(f_1_5) : "ft0", "ft1", "ft2");
  if (r != f_2_5) return 21u;

  /* FMUL: 4.0 * 4.0 = 16.0 */
  __asm__ volatile("fmv.w.x ft0, %1\nfmv.w.x ft1, %2\nfmul.s ft2, ft0, ft1\nfmv.x.w %0, ft2"
                   : "=r"(r) : "r"(f_4_0), "r"(f_4_0) : "ft0", "ft1", "ft2");
  if (r != f_16_0) return 22u;

  /* FDIV: 16.0 / 4.0 = 4.0 */
  __asm__ volatile("fmv.w.x ft0, %1\nfmv.w.x ft1, %2\nfdiv.s ft2, ft0, ft1\nfmv.x.w %0, ft2"
                   : "=r"(r) : "r"(f_16_0), "r"(f_4_0) : "ft0", "ft1", "ft2");
  if (r != f_4_0) return 23u;

  /* FSQRT: sqrt(16.0) = 4.0 */
  __asm__ volatile("fmv.w.x ft0, %1\nfsqrt.s ft2, ft0\nfmv.x.w %0, ft2"
                   : "=r"(r) : "r"(f_16_0) : "ft0", "ft2");
  if (r != f_4_0) return 24u;

  /* FMADD: 3.0 * 4.0 + 4.0 = 16.0 */
  __asm__ volatile("fmv.w.x ft0, %1\nfmv.w.x ft1, %2\nfmv.w.x ft2, %3\nfmadd.s ft3, ft0, ft1, ft2\nfmv.x.w %0, ft3"
                   : "=r"(r) : "r"(f_3_0), "r"(f_4_0), "r"(f_4_0) : "ft0", "ft1", "ft2", "ft3");
  if (r != f_16_0) return 25u;

  /* FMSUB: 4.0 * 4.0 - 1.5 = 14.5 (0x41680000) */
  __asm__ volatile("fmv.w.x ft0, %1\nfmv.w.x ft1, %2\nfmv.w.x ft2, %3\nfmsub.s ft3, ft0, ft1, ft2\nfmv.x.w %0, ft3"
                   : "=r"(r) : "r"(f_4_0), "r"(f_4_0), "r"(f_1_5) : "ft0", "ft1", "ft2", "ft3");
  if (r != 0x41680000u) return 26u;

  /* FNMSUB: -(3.0 * 4.0) + 16.0 = 4.0 */
  __asm__ volatile("fmv.w.x ft0, %1\nfmv.w.x ft1, %2\nfmv.w.x ft2, %3\nfnmsub.s ft3, ft0, ft1, ft2\nfmv.x.w %0, ft3"
                   : "=r"(r) : "r"(f_3_0), "r"(f_4_0), "r"(f_16_0) : "ft0", "ft1", "ft2", "ft3");
  if (r != f_4_0) return 27u;

  /* FNMADD: -(3.0 * 4.0) - 4.0 = -16.0 (0xC1800000) */
  __asm__ volatile("fmv.w.x ft0, %1\nfmv.w.x ft1, %2\nfmv.w.x ft2, %3\nfnmadd.s ft3, ft0, ft1, ft2\nfmv.x.w %0, ft3"
                   : "=r"(r) : "r"(f_3_0), "r"(f_4_0), "r"(f_4_0) : "ft0", "ft1", "ft2", "ft3");
  if (r != 0xC1800000u) return 28u;

  return 0u;
}

static uint32_t test_fp_sgn_minmax_cmp_class_cvt(void) {
  uint32_t r = 0u;
  const uint32_t pos_1_5 = 0x3FC00000u;
  const uint32_t neg_2_5 = 0xC0200000u;
  const uint32_t pos_0   = 0x00000000u;
  const uint32_t neg_0   = 0x80000000u;
  const uint32_t pos_inf = 0x7F800000u;
  const uint32_t qnan    = 0x7FC00000u;

  if (fmv_x_w(0x12345678u) != 0x12345678u) return 30u;

  /* FSGNJ / FSGNJN / FSGNJX */
  __asm__ volatile("fmv.w.x ft0, %1\nfmv.w.x ft1, %2\nfsgnj.s ft2, ft0, ft1\nfmv.x.w %0, ft2"
                   : "=r"(r) : "r"(pos_1_5), "r"(neg_2_5) : "ft0", "ft1", "ft2");
  if (r != 0xBFC00000u) return 31u;
  __asm__ volatile("fmv.w.x ft0, %1\nfmv.w.x ft1, %2\nfsgnjn.s ft2, ft0, ft1\nfmv.x.w %0, ft2"
                   : "=r"(r) : "r"(pos_1_5), "r"(neg_2_5) : "ft0", "ft1", "ft2");
  if (r != pos_1_5) return 32u;
  __asm__ volatile("fmv.w.x ft0, %1\nfmv.w.x ft1, %2\nfsgnjx.s ft2, ft0, ft1\nfmv.x.w %0, ft2"
                   : "=r"(r) : "r"(neg_2_5), "r"(neg_0) : "ft0", "ft1", "ft2");
  if (r != 0x40200000u) return 33u;

  /* FMIN / FMAX (including -0.0 vs +0.0 and NaN) */
  __asm__ volatile("fmv.w.x ft0, %1\nfmv.w.x ft1, %2\nfmin.s ft2, ft0, ft1\nfmv.x.w %0, ft2"
                   : "=r"(r) : "r"(pos_0), "r"(neg_0) : "ft0", "ft1", "ft2");
  if (r != neg_0) return 34u;
  __asm__ volatile("fmv.w.x ft0, %1\nfmv.w.x ft1, %2\nfmax.s ft2, ft0, ft1\nfmv.x.w %0, ft2"
                   : "=r"(r) : "r"(pos_0), "r"(neg_0) : "ft0", "ft1", "ft2");
  if (r != pos_0) return 35u;
  __asm__ volatile("fmv.w.x ft0, %1\nfmv.w.x ft1, %2\nfmin.s ft2, ft0, ft1\nfmv.x.w %0, ft2"
                   : "=r"(r) : "r"(pos_1_5), "r"(qnan) : "ft0", "ft1", "ft2");
  if (r != pos_1_5) return 36u;

  /* FEQ / FLT / FLE */
  __asm__ volatile("fmv.w.x ft0, %1\nfmv.w.x ft1, %2\nfeq.s %0, ft0, ft1"
                   : "=r"(r) : "r"(pos_0), "r"(neg_0) : "ft0", "ft1");
  if (r != 1u) return 37u;
  __asm__ volatile("fmv.w.x ft0, %1\nfmv.w.x ft1, %2\nflt.s %0, ft0, ft1"
                   : "=r"(r) : "r"(neg_2_5), "r"(pos_1_5) : "ft0", "ft1");
  if (r != 1u) return 38u;
  __asm__ volatile("fmv.w.x ft0, %1\nfmv.w.x ft1, %2\nfle.s %0, ft0, ft1"
                   : "=r"(r) : "r"(pos_1_5), "r"(pos_1_5) : "ft0", "ft1");
  if (r != 1u) return 39u;

  /* FCLASS */
  __asm__ volatile("fmv.w.x ft0, %1\nfclass.s %0, ft0" : "=r"(r) : "r"(neg_0) : "ft0");
  if (r != (1u << 3)) return 40u;
  __asm__ volatile("fmv.w.x ft0, %1\nfclass.s %0, ft0" : "=r"(r) : "r"(pos_0) : "ft0");
  if (r != (1u << 4)) return 41u;
  __asm__ volatile("fmv.w.x ft0, %1\nfclass.s %0, ft0" : "=r"(r) : "r"(pos_inf) : "ft0");
  if (r != (1u << 7)) return 42u;
  __asm__ volatile("fmv.w.x ft0, %1\nfclass.s %0, ft0" : "=r"(r) : "r"(qnan) : "ft0");
  if (r != (1u << 9)) return 43u;

  /* FCVT.S.W / FCVT.S.WU / FCVT.W.S / FCVT.WU.S */
  __asm__ volatile("fcvt.s.w ft0, %1\nfmv.x.w %0, ft0" : "=r"(r) : "r"(-3) : "ft0");
  if (r != 0xC0400000u) return 44u;
  __asm__ volatile("fcvt.s.wu ft0, %1\nfmv.x.w %0, ft0" : "=r"(r) : "r"(42u) : "ft0");
  if (r != 0x42280000u) return 45u;
  __asm__ volatile("fmv.w.x ft0, %1\nfcvt.w.s %0, ft0, rtz" : "=r"(r) : "r"(0xC0200000u) : "ft0");
  if ((int32_t)r != -2) return 46u;
  __asm__ volatile("fmv.w.x ft0, %1\nfcvt.wu.s %0, ft0, rtz" : "=r"(r) : "r"(0x40200000u) : "ft0");
  if (r != 2u) return 47u;

  return 0u;
}

static uint32_t test_rounding_and_fcsr(void) {
  const uint32_t f_1_5 = 0x3FC00000u; /* 1.5 */
  const uint32_t f_2_5 = 0x40200000u; /* 2.5 */
  uint32_t r = 0u;

  /* Verify fcsr / frm / fflags CSR access */
  csr_write_fcsr(0x65u); /* frm = 3 (RUP), fflags = 5 (DZ|NX? wait: 0x05 = OF|NX) */
  if (csr_read_fcsr() != 0x65u) return 50u;
  if (csr_read_frm() != 3u) return 51u;
  if (csr_read_fflags() != 5u) return 52u;
  csr_write_fcsr(0u);

  /* RNE (0): 1.5 -> 2, 2.5 -> 2 */
  __asm__ volatile("fmv.w.x ft0, %1\nfcvt.w.s %0, ft0, rne" : "=r"(r) : "r"(f_1_5) : "ft0");
  if (r != 2u) return 53u;
  __asm__ volatile("fmv.w.x ft0, %1\nfcvt.w.s %0, ft0, rne" : "=r"(r) : "r"(f_2_5) : "ft0");
  if (r != 2u) return 54u;

  /* RTZ (1): 1.5 -> 1, 2.5 -> 2 */
  __asm__ volatile("fmv.w.x ft0, %1\nfcvt.w.s %0, ft0, rtz" : "=r"(r) : "r"(f_1_5) : "ft0");
  if (r != 1u) return 55u;

  /* RDN (2): -1.5 -> -2, 1.5 -> 1 */
  __asm__ volatile("fmv.w.x ft0, %1\nfcvt.w.s %0, ft0, rdn" : "=r"(r) : "r"(0xBFC00000u) : "ft0");
  if ((int32_t)r != -2) return 56u;

  /* RUP (3): 1.5 -> 2, -1.5 -> -1 */
  __asm__ volatile("fmv.w.x ft0, %1\nfcvt.w.s %0, ft0, rup" : "=r"(r) : "r"(f_1_5) : "ft0");
  if (r != 2u) return 57u;
  __asm__ volatile("fmv.w.x ft0, %1\nfcvt.w.s %0, ft0, rup" : "=r"(r) : "r"(0xBFC00000u) : "ft0");
  if ((int32_t)r != -1) return 58u;

  /* RMM (4): 2.5 -> 3 */
  __asm__ volatile("fmv.w.x ft0, %1\nfcvt.w.s %0, ft0, rmm" : "=r"(r) : "r"(f_2_5) : "ft0");
  if (r != 3u) return 59u;

  /* Dynamic rounding mode via frm + sticky fflags */
  csr_write_fcsr(0u);
  csr_write_frm(4u); /* RMM */
  __asm__ volatile("fmv.w.x ft0, %1\nfcvt.w.s %0, ft0, dyn" : "=r"(r) : "r"(f_2_5) : "ft0");
  if (r != 3u) return 60u;
  if ((csr_read_fflags() & 1u) != 1u) return 61u; /* NX sticky */

  /* DZ flag: 1.0 / 0.0 -> +Inf, DZ=1 */
  csr_write_fflags(0u);
  __asm__ volatile("fmv.w.x ft0, %1\nfmv.w.x ft1, %2\nfdiv.s ft2, ft0, ft1\nfmv.x.w %0, ft2"
                   : "=r"(r) : "r"(0x3F800000u), "r"(0u) : "ft0", "ft1", "ft2");
  if (r != 0x7F800000u || (csr_read_fflags() & 8u) == 0u) return 62u;

  /* NV flag: sqrt(-1.0) -> qNaN, NV=1 */
  csr_write_fflags(0u);
  __asm__ volatile("fmv.w.x ft0, %1\nfsqrt.s ft2, ft0\nfmv.x.w %0, ft2"
                   : "=r"(r) : "r"(0xBF800000u) : "ft0", "ft2");
  if (r != 0x7FC00000u || (csr_read_fflags() & 16u) == 0u) return 63u;

  return 0u;
}

int main(void) {
  rv_uart_init();

  uint32_t rc = test_fs_off_trap();
  if (rc != 0u) {
    rv_fail("FPU", rc);
    return 1;
  }

  /* Enable mstatus.FS = 01 (Initial) */
  csr_write_mstatus(csr_read_mstatus() | (1u << 13));

  rc = test_fp_load_store_and_rvc();
  if (rc != 0u) {
    rv_fail("FPU", rc);
    return 1;
  }
  rc = test_fp_arith_fma();
  if (rc != 0u) {
    rv_fail("FPU", rc);
    return 1;
  }
  rc = test_fp_sgn_minmax_cmp_class_cvt();
  if (rc != 0u) {
    rv_fail("FPU", rc);
    return 1;
  }
  rc = test_rounding_and_fcsr();
  if (rc != 0u) {
    rv_fail("FPU", rc);
    return 1;
  }

  rv_pass("FPU", 0x1Fu);
  return 0;
}
