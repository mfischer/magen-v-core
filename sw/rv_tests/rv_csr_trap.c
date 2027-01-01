// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0

#include "rv_test_common.h"

static volatile uint32_t g_trap_hits = 0u;
static volatile uint32_t g_last_cause = 0xFFFFFFFFu;
static volatile uint32_t g_last_tval = 0u;
static volatile uint32_t g_last_mepc = 0u;
static volatile uint32_t g_last_mpp = 0u;
static volatile uint32_t g_return_to_m = 0u;

static volatile uint32_t g_u_secret = 0xC0DEC0DEu;
static volatile uint32_t g_u_scratch = 0x11223344u;

static inline uint32_t csr_read_mstatus(void) {
  uint32_t v;
  __asm__ volatile("csrr %0, mstatus" : "=r"(v));
  return v;
}

static inline void csr_write_mstatus(uint32_t v) {
  __asm__ volatile("csrw mstatus, %0" : : "r"(v));
}

static inline uint32_t csr_read_mcause(void) {
  uint32_t v;
  __asm__ volatile("csrr %0, mcause" : "=r"(v));
  return v;
}

static inline uint32_t csr_read_mtval(void) {
  uint32_t v;
  __asm__ volatile("csrr %0, mtval" : "=r"(v));
  return v;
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
  uint32_t mcause = csr_read_mcause();
  uint32_t mepc = csr_read_mepc();
  uint32_t mtval = csr_read_mtval();
  uint32_t mstatus = csr_read_mstatus();

  g_last_cause = mcause;
  g_last_tval = mtval;
  g_last_mepc = mepc;
  g_last_mpp = (mstatus >> 11) & 0x3u;
  g_trap_hits++;

  if ((mcause & 0x80000000u) == 0u) {
    uint16_t hw = *(const volatile uint16_t *)(uintptr_t)mepc;
    uint32_t step = ((hw & 0x3u) != 0x3u) ? 2u : 4u;
    csr_write_mepc(mepc + step);
  }

  if (g_return_to_m != 0u) {
    mstatus |= (3u << 11); /* MPP = M-mode */
    csr_write_mstatus(mstatus);
    g_return_to_m = 0u;
  }
}

static uint32_t test_zicsr(void) {
  uint32_t prev = 0u;
  uint32_t cur = 0u;

  /* CSRRW / CSRRS / CSRRC / CSRRWI / CSRRSI / CSRRCI on mscratch */
  __asm__ volatile("csrw mscratch, %0" : : "r"(0x12345678u));
  __asm__ volatile("csrrw %0, mscratch, %1" : "=r"(prev) : "r"(0x00FF00AAu));
  if (prev != 0x12345678u) return 1u;

  __asm__ volatile("csrrs %0, mscratch, %1" : "=r"(prev) : "r"(0x0F005500u));
  if (prev != 0x00FF00AAu) return 2u;

  __asm__ volatile("csrr %0, mscratch" : "=r"(cur));
  if (cur != 0x0FFF55AAu) return 3u;

  __asm__ volatile("csrrc %0, mscratch, %1" : "=r"(prev) : "r"(0x0F0000AAu));
  if (prev != 0x0FFF55AAu) return 4u;

  __asm__ volatile("csrr %0, mscratch" : "=r"(cur));
  if (cur != 0x00FF5500u) return 5u;

  __asm__ volatile("csrrwi %0, mscratch, 0x15" : "=r"(prev));
  if (prev != 0x00FF5500u) return 6u;

  __asm__ volatile("csrrsi %0, mscratch, 0x0A" : "=r"(prev));
  if (prev != 0x15u) return 7u;

  __asm__ volatile("csrrci %0, mscratch, 0x0F" : "=r"(prev));
  if (prev != 0x1Fu) return 8u;

  __asm__ volatile("csrr %0, mscratch" : "=r"(cur));
  if (cur != 0x10u) return 9u;

  /* rs1=x0 read-only suppression */
  __asm__ volatile("csrrs %0, mscratch, zero" : "=r"(prev));
  if (prev != 0x10u) return 10u;

  /* Read-only ID CSRs */
  uint32_t mhartid = 0xDEADBEEFu;
  __asm__ volatile("csrr %0, mhartid" : "=r"(mhartid));
  if (mhartid != 0u) return 11u;

  return 0u;
}

static uint32_t test_zicntr(void) {
  uint32_t ok = 1u;
  uint32_t c1, c2, i1, i2;
  __asm__ volatile(
      "csrr %0, mcycle\n"
      "csrr %2, minstret\n"
      "nop\nnop\nnop\nnop\n"
      "csrr %1, mcycle\n"
      "csrr %3, minstret\n"
      "sltu %0, %0, %1\n"
      "li   %1, 0\n"
      : "=&r"(c1), "=&r"(c2), "=&r"(i1), "=&r"(i2));
  if (c1 == 0u) ok = 0u;
  if (i2 <= i1) return 21u;
  if (ok == 0u) return 20u;

  /* User aliases cycle/instret readable in M-mode */
  uint32_t uc1, uc2, ui1, ui2;
  __asm__ volatile(
      "csrr %0, cycle\n"
      "csrr %2, instret\n"
      "nop\nnop\n"
      "csrr %1, cycle\n"
      "csrr %3, instret\n"
      "sltu %0, %0, %1\n"
      "li   %1, 0\n"
      : "=&r"(uc1), "=&r"(uc2), "=&r"(ui1), "=&r"(ui2));
  if (uc1 == 0u) return 22u;
  if (ui2 <= ui1) return 23u;

  return 0u;
}

static uint32_t test_m_traps(void) {
  g_trap_hits = 0u;

  /* ECALL from M-mode -> mcause 11 */
  __asm__ volatile(".option push\n.option norvc\necall\n.option pop\n");
  if (g_trap_hits != 1u || (g_last_cause & 0xFFFu) != 11u || g_last_mpp != 3u) return 30u;

  /* EBREAK from M-mode -> mcause 3 (dcsr.ebreakm defaults to 0) */
  __asm__ volatile(".option push\n.option norvc\nebreak\n.option pop\n");
  if (g_trap_hits != 2u || (g_last_cause & 0xFFFu) != 3u) return 31u;

  /* Illegal instruction -> mcause 2, mtval == insn */
  __asm__ volatile(".option push\n.option norvc\n.word 0xFFFFFFFF\n.option pop\n");
  if (g_trap_hits != 3u || (g_last_cause & 0xFFFu) != 2u || g_last_tval != 0xFFFFFFFFu) return 32u;

  return 0u;
}

static uint32_t test_umode_and_pmp(void) {
  /*
   * Configure PMP entries (TOR / NAPOT) for U-mode:
   *   pmp0: TOR [0x0000_0000, 0x0002_0000) -> R=1, X=1 (code region executable)
   *   pmp1: TOR [0x2000_0000, 0x2001_0000) -> R=1, W=1 (data region RW)
   *   pmp2: NAPOT [g_u_secret..g_u_secret+4) - wait, use a dedicated 16-byte aligned buffer?
   * Better: put pmp0 = NAPOT 4-byte? Even cleaner: TOR covering data except a small denied hole!
   *   pmp0: TOR [0x0000_0000, 0x0002_0000) -> R|X (0x0D)
   *   pmp1: TOR [0x2000_0000, &g_u_secret) -> R|W (0x0B)
   *   pmp2: TOR [&g_u_secret, &g_u_secret+4) -> no perms (0x08)
   *   pmp3: TOR [&g_u_secret+4, 0x2002_0000) -> R|W (0x0B)
   */
  uint32_t secret_addr = (uint32_t)(uintptr_t)&g_u_secret;
  if ((secret_addr & 3u) != 0u) return 40u;

  __asm__ volatile("csrw pmpaddr0, %0" : : "r"(0x00020000u >> 2));
  __asm__ volatile("csrw pmpaddr1, %0" : : "r"(0x20000000u >> 2));
  __asm__ volatile("csrw pmpaddr2, %0" : : "r"(secret_addr >> 2));
  __asm__ volatile("csrw pmpaddr3, %0" : : "r"((secret_addr + 4u) >> 2));
  __asm__ volatile("csrw pmpaddr4, %0" : : "r"(0x20020000u >> 2));

  /* pmpcfg0: [0]=TOR RX (0x0D), [1]=OFF (0x00), [2]=TOR RW (0x0B), [3]=TOR --- (0x08) */
  uint32_t cfg0 = 0x080B000Du;
  /* pmpcfg1: [4]=TOR RW (0x0B) */
  uint32_t cfg1 = 0x0000000Bu;
  __asm__ volatile("csrw pmpcfg0, %0" : : "r"(cfg0));
  __asm__ volatile("csrw pmpcfg1, %0" : : "r"(cfg1));

  /* Enter U-mode via mret, test allowed RW, denied load (mcause 5), denied store (mcause 7), then ECALL (mcause 8) back to M-mode */
  g_trap_hits = 0u;
  g_return_to_m = 0u;
  uint32_t u_read_val = 0u;

  uint32_t mstatus = csr_read_mstatus();
  mstatus &= ~(3u << 11); /* MPP = U-mode (0) */
  csr_write_mstatus(mstatus);

  __asm__ volatile(
      "la t0, 1f\n"
      "csrw mepc, t0\n"
      "mret\n"
      ".option push\n"
      ".option norvc\n"
      "1:\n"
      /* Allowed U-mode load/store to g_u_scratch */
      "lw t1, 0(%1)\n"
      "addi t1, t1, 1\n"
      "sw t1, 0(%1)\n"
      "mv %0, t1\n"
      /* Denied U-mode load from g_u_secret (PMP -> mcause 5) */
      "lw t2, 0(%2)\n"
      /* Denied U-mode store to g_u_secret (PMP -> mcause 7) */
      "sw t1, 0(%2)\n"
      /* Tell trap handler to restore MPP=M before ECALL */
      "li t3, 1\n"
      "sw t3, 0(%3)\n"
      "ecall\n"
      ".option pop\n"
      : "=&r"(u_read_val)
      : "r"(&g_u_scratch), "r"(&g_u_secret), "r"(&g_return_to_m)
      : "t0", "t1", "t2", "t3", "memory");

  /* After ECALL with g_return_to_m=1, we are back in M-mode! */
  if (u_read_val != 0x11223345u) return 41u;
  if (g_u_scratch != 0x11223345u) return 42u;
  if (g_u_secret != 0xC0DEC0DEu) return 43u;
  if (g_trap_hits != 3u) return 44u;
  if ((g_last_cause & 0xFFFu) != 8u || g_last_mpp != 0u) return 45u;

  /* Verify we are back in M-mode by reading mstatus cleanly */
  uint32_t ms_check = csr_read_mstatus();
  (void)ms_check;

  /* Clear PMP configs so subsequent code is unrestricted */
  __asm__ volatile("csrw pmpcfg0, zero");
  __asm__ volatile("csrw pmpcfg1, zero");
  return 0u;
}

int main(void) {
  rv_uart_init();
  uint32_t rc = test_zicsr();
  if (rc != 0u) {
    rv_fail("CSRTRAP", rc);
    return 1;
  }
  rc = test_zicntr();
  if (rc != 0u) {
    rv_fail("CSRTRAP", rc);
    return 1;
  }
  rc = test_m_traps();
  if (rc != 0u) {
    rv_fail("CSRTRAP", rc);
    return 1;
  }
  rc = test_umode_and_pmp();
  if (rc != 0u) {
    rv_fail("CSRTRAP", rc);
    return 1;
  }
  rv_pass("CSRTRAP", 0x0Fu);
  return 0;
}
