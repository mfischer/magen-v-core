// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0

#include "rv_test_common.h"

#define MENVCFG_SSE (1u << 3)

static volatile uint32_t g_prev_cause = 0u;
static volatile uint32_t g_prev_tval = 0u;
static volatile uint32_t g_trap_hits = 0u;
static volatile uint32_t g_last_cause = 0u;
static volatile uint32_t g_last_tval = 0u;
static volatile uint32_t g_return_to_m = 0u;

static uint32_t g_shadow_stack[16] __attribute__((aligned(16)));
static volatile uint32_t g_ss_amo_word = 0x11223344u;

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

void rv_trap_handler(void) {
  uint32_t mcause, mtval;
  __asm__ volatile("csrr %0, mcause" : "=r"(mcause));
  __asm__ volatile("csrr %0, mtval" : "=r"(mtval));
  g_prev_cause = g_last_cause;
  g_prev_tval = g_last_tval;
  g_last_cause = mcause;
  g_last_tval = mtval;
  g_trap_hits++;

  if ((mcause & 0x80000000u) == 0u) {
    uint32_t mepc = csr_read_mepc();
    uint16_t hw = *(const volatile uint16_t *)(uintptr_t)mepc;
    uint32_t step = ((hw & 0x3u) != 0x3u) ? 2u : 4u;
    csr_write_mepc(mepc + step);
  }

  if (g_return_to_m != 0u) {
    uint32_t ms = csr_read_mstatus();
    ms |= (3u << 11);
    csr_write_mstatus(ms);
    g_return_to_m = 0u;
  }
}

static uint32_t test_mmode_mop_nop(void) {
  uint32_t ssp_rd = 0xDEADBEEFu;
  /* In M-mode (xSSE=0), sspush / sspopchk act as Zimop NOPs and ssrdp returns 0 */
  __asm__ volatile(
      "li ra, 0x12345678\n"
      "li t0, 0x87654321\n"
      "sspush ra\n"
      "sspopchk t0\n"
      "ssrdp %0\n"
      : "=r"(ssp_rd) : : "ra", "t0");
  if (ssp_rd != 0u) return 1u;

  /* Verify ssp CSR masks bottom 2 bits to zero */
  uint32_t ssp_init = (uint32_t)(uintptr_t)&g_shadow_stack[12];
  uint32_t ssp_got = 0u;
  __asm__ volatile("csrw 0x011, %0" : : "r"(ssp_init | 3u));
  __asm__ volatile("csrr %0, 0x011" : "=r"(ssp_got));
  if (ssp_got != (ssp_init & ~3u)) return 2u;
  return 0u;
}

static uint32_t test_umode_zicfiss(void) {
  /* Open PMP for U-mode code RX and data RW */
  __asm__ volatile("csrw pmpaddr0, %0" : : "r"(0x00020000u >> 2));
  __asm__ volatile("csrw pmpaddr1, %0" : : "r"(0x20000000u >> 2));
  __asm__ volatile("csrw pmpaddr2, %0" : : "r"(0x20020000u >> 2));
  __asm__ volatile("csrw pmpcfg0, %0" : : "r"(0x000B000Du));

  /* Enable menvcfg.SSE (bit 3) */
  __asm__ volatile("csrs 0x30A, %0" : : "r"(MENVCFG_SSE));

  uint32_t ssp_base = (uint32_t)(uintptr_t)&g_shadow_stack[12];
  __asm__ volatile("csrw 0x011, %0" : : "r"(ssp_base));

  volatile uint32_t out_ssp1 = 0u;
  volatile uint32_t out_ssp2 = 0u;
  volatile uint32_t out_ssp3 = 0u;
  volatile uint32_t out_amo  = 0u;
  volatile uint32_t mismatch_cause = 0u;
  volatile uint32_t mismatch_tval = 0u;

  g_trap_hits = 0u;
  g_last_cause = 0u;
  g_last_tval = 0u;
  g_return_to_m = 0u;

  uint32_t ms = csr_read_mstatus();
  ms &= ~(3u << 11); /* MPP = U */
  csr_write_mstatus(ms);

  __asm__ volatile(
      "la t0, 1f\n"
      "csrw mepc, t0\n"
      "mret\n"
      ".align 2\n"
      "1:\n"
      /* SSPUSH ra & SSRDP */
      "li ra, 0xCAFEBABE\n"
      ".option push\n.option norvc\n"
      "sspush ra\n"
      "ssrdp t1\n"
      "sw t1, 0(%0)\n"
      /* SSPOPCHK match */
      "li t0, 0xCAFEBABE\n"
      "sspopchk t0\n"
      "ssrdp t1\n"
      "sw t1, 0(%1)\n"
      /* Compressed C.SSPUSH / C.SSPOPCHK */
      "li ra, 0x13579BDF\n"
      ".option rvc\n"
      ".option arch, +zcmop\n"
      "c.sspush ra\n"
      "li t0, 0x13579BDF\n"
      "c.sspopchk t0\n"
      "ssrdp t1\n"
      "sw t1, 0(%2)\n"
      /* SSAMOSWAP.W */
      ".option norvc\n"
      "li t1, 0x55AA55AA\n"
      "ssamoswap.w t2, t1, (%3)\n"
      "sw t2, 0(%4)\n"
      /* SSPOPCHK mismatch -> Software Check trap (mcause=18, mtval=3) */
      "li ra, 0xAAAA1111\n"
      "sspush ra\n"
      "li t0, 0xBBBB2222\n"
      "sspopchk t0\n"
      /* Return to M-mode via ECALL */
      "li t3, 1\n"
      "sw t3, 0(%5)\n"
      "ecall\n"
      ".option pop\n"
      :
      : "r"(&out_ssp1), "r"(&out_ssp2), "r"(&out_ssp3),
        "r"(&g_ss_amo_word), "r"(&out_amo), "r"(&g_return_to_m)
      : "t0", "t1", "t2", "t3", "ra", "memory");

  mismatch_cause = g_prev_cause;
  mismatch_tval = g_prev_tval;

  if (out_ssp1 != (ssp_base - 4u)) return 10u;
  if (out_ssp2 != ssp_base) return 11u;
  if (out_ssp3 != ssp_base) return 12u;
  if (out_amo != 0x11223344u || g_ss_amo_word != 0x55AA55AAu) return 13u;
  if (g_trap_hits != 2u) return 14u;
  if ((g_last_cause & 0xFFFu) != 8u) return 15u;
  if ((mismatch_cause & 0xFFFu) != 18u || mismatch_tval != 3u) return 17u;

  /* Verify ssp was NOT incremented on failing SSPOPCHK */
  uint32_t ssp_after = 0u;
  __asm__ volatile("csrr %0, 0x011" : "=r"(ssp_after));
  if (ssp_after != (ssp_base - 4u)) return 16u;

  __asm__ volatile("csrc 0x30A, %0" : : "r"(MENVCFG_SSE));
  __asm__ volatile("csrw pmpcfg0, zero");
  return 0u;
}

int main(void) {
  rv_uart_init();
  uint32_t rc = test_mmode_mop_nop();
  if (rc != 0u) {
    rv_fail("ZICFISS", rc);
    return 1;
  }
  rc = test_umode_zicfiss();
  if (rc != 0u) {
    rv_fail("ZICFISS", rc);
    return 1;
  }
  rv_pass("ZICFISS", 0x03u);
  return 0;
}
