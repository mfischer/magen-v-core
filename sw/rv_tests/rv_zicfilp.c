// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0

#include "rv_test_common.h"

#define CSR_MENVCFG_ADDR  0x30A
#define CSR_MSTATUSH_ADDR 0x310
#define CSR_MSECCFG_ADDR  0x747

#define MSECCFG_MLPE (1u << 10)
#define MENVCFG_LPE  (1u << 2)
#define MSTATUSH_MPELP (1u << 9)

static volatile uint32_t g_trap_hits = 0u;
static volatile uint32_t g_last_cause = 0u;
static volatile uint32_t g_last_tval = 0u;
static volatile uint32_t g_last_mstatush = 0u;
static volatile uint32_t g_clear_mpelp = 0u;
static volatile uint32_t g_set_mpelp = 0u;
static volatile uint32_t g_return_to_m = 0u;

static inline uint32_t csr_read_mstatus(void) {
  uint32_t v;
  __asm__ volatile("csrr %0, mstatus" : "=r"(v));
  return v;
}

static inline void csr_write_mstatus(uint32_t v) {
  __asm__ volatile("csrw mstatus, %0" : : "r"(v));
}

static inline uint32_t csr_read_mstatush(void) {
  uint32_t v;
  __asm__ volatile("csrr %0, 0x310" : "=r"(v));
  return v;
}

static inline void csr_write_mstatush(uint32_t v) {
  __asm__ volatile("csrw 0x310, %0" : : "r"(v));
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
  uint32_t mcause, mtval, mstatush;
  __asm__ volatile("csrr %0, mcause" : "=r"(mcause));
  __asm__ volatile("csrr %0, mtval" : "=r"(mtval));
  mstatush = csr_read_mstatush();

  g_last_cause = mcause;
  g_last_tval = mtval;
  g_last_mstatush = mstatush;
  g_trap_hits++;

  if (g_clear_mpelp != 0u) {
    csr_write_mstatush(mstatush & ~MSTATUSH_MPELP);
    g_clear_mpelp = 0u;
  }
  if (g_set_mpelp != 0u) {
    csr_write_mstatush(mstatush | MSTATUSH_MPELP);
    g_set_mpelp = 0u;
  }

  /* Software check trap (mcause=18, mtval=2): skip faulting insn to resume cleanly */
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

__attribute__((noinline, aligned(4)))
static uint32_t target_lpad_label(uint32_t x) {
  uint32_t r = 0u;
  __asm__ volatile(
      ".option push\n.option norvc\n"
      "lpad 0x12345\n"
      "addi %0, %1, 7\n"
      ".option pop\n"
      : "=r"(r) : "r"(x));
  return r;
}

__attribute__((noinline, aligned(4)))
static uint32_t target_lpad_wild(uint32_t x) {
  uint32_t r = 0u;
  __asm__ volatile(
      ".option push\n.option norvc\n"
      "lpad 0x0\n"
      "addi %0, %1, 11\n"
      ".option pop\n"
      : "=r"(r) : "r"(x));
  return r;
}

__attribute__((noinline, aligned(4)))
static uint32_t target_no_lpad(uint32_t x) {
  uint32_t r = 0u;
  __asm__ volatile(
      ".option push\n.option norvc\n"
      "addi %0, %1, 13\n"
      ".option pop\n"
      : "=r"(r) : "r"(x));
  return r;
}

static uint32_t call_indirect_a2(uint32_t fn, uint32_t arg, uint32_t label_shifted) {
  uint32_t ret = 0u;
  __asm__ volatile(
      "mv a0, %2\n"
      "mv t2, %3\n"
      "mv a2, %1\n"
      "jalr ra, a2, 0\n"
      "mv %0, a0\n"
      : "=r"(ret)
      : "r"(fn), "r"(arg), "r"(label_shifted)
      : "a0", "a2", "t2", "ra", "memory");
  return ret;
}

static uint32_t test_zicfilp_mmode(void) {
  /* Enable mseccfg.MLPE (bit 10) */
  __asm__ volatile("csrs 0x747, %0" : : "r"(MSECCFG_MLPE));

  /* Valid indirect call -> lpad 0x12345 with x7(t2)=0x12345000 */
  g_trap_hits = 0u;
  uint32_t v = call_indirect_a2((uint32_t)(uintptr_t)target_lpad_label, 10u, 0x12345000u);
  if (v != 17u || g_trap_hits != 0u) return 1u;

  /* Valid indirect call -> wildcard lpad 0 with arbitrary x7 */
  v = call_indirect_a2((uint32_t)(uintptr_t)target_lpad_wild, 20u, 0xDEAD0000u);
  if (v != 31u || g_trap_hits != 0u) return 2u;

  /* Indirect JALR with rs1=x1, x5, x7 are exempt (no ELP required) */
  __asm__ volatile(
      "la ra, 1f\n"
      "jalr zero, ra, 0\n"
      ".option push\n.option norvc\n"
      "1:\n"
      "addi zero, zero, 0\n"
      "la t0, 2f\n"
      "jalr zero, t0, 0\n"
      "2:\n"
      "addi zero, zero, 0\n"
      "la t2, 3f\n"
      "jalr zero, t2, 0\n"
      "3:\n"
      "addi zero, zero, 0\n"
      ".option pop\n"
      : : : "ra", "t0", "t2");
  if (g_trap_hits != 0u) return 3u;

  /* Missing LPAD trap -> mcause=18, mtval=2 */
  g_trap_hits = 0u;
  g_last_cause = 0u;
  g_last_tval = 0u;
  g_clear_mpelp = 1u;
  __asm__ volatile(
      "la a2, 1f\n"
      "jalr ra, a2, 0\n"
      "j 2f\n"
      ".align 2\n"
      ".option push\n.option norvc\n"
      "1:\n"
      "addi zero, zero, 0\n" /* trapped here with ELP=1 */
      "jalr zero, ra, 0\n"
      ".option pop\n"
      "2:\n"
      : : : "a2", "ra");
  if (g_trap_hits != 1u || (g_last_cause & 0xFFFu) != 18u || g_last_tval != 2u) return 4u;
  if ((g_last_mstatush & MSTATUSH_MPELP) == 0u) return 5u;

  /* Label mismatch trap -> mcause=18, mtval=2 */
  g_trap_hits = 0u;
  g_last_cause = 0u;
  g_last_tval = 0u;
  g_clear_mpelp = 1u;
  __asm__ volatile(
      "li t2, 0x54321000\n"
      "la a2, 1f\n"
      "jalr ra, a2, 0\n"
      "j 2f\n"
      ".align 2\n"
      ".option push\n.option norvc\n"
      "1:\n"
      "lpad 0x12345\n" /* mismatch -> trap */
      "jalr zero, ra, 0\n"
      ".option pop\n"
      "2:\n"
      : : : "a2", "t2", "ra");
  if (g_trap_hits != 1u || (g_last_cause & 0xFFFu) != 18u || g_last_tval != 2u) return 6u;
  if ((g_last_mstatush & MSTATUSH_MPELP) == 0u) return 7u;

  /* MRET MPELP restore test: set MPELP=1 in mstatush, mret to lpad 0 -> no trap */
  g_trap_hits = 0u;
  csr_write_mstatush(csr_read_mstatush() | MSTATUSH_MPELP);
  uint32_t ms = csr_read_mstatus();
  ms |= (3u << 11); /* MPP = M */
  csr_write_mstatus(ms);
  __asm__ volatile(
      ".align 2\n"
      ".option push\n.option norvc\n"
      "la t0, 1f\n"
      "csrw mepc, t0\n"
      "mret\n"
      "1:\n"
      "lpad 0x0\n"
      ".option pop\n"
      : : : "t0");
  if (g_trap_hits != 0u) return 8u;
  if ((csr_read_mstatush() & MSTATUSH_MPELP) != 0u) return 9u;

  /* MRET MPELP restore trap: set MPELP=1, mret to non-LPAD -> mcause=18, mtval=2 */
  g_trap_hits = 0u;
  g_clear_mpelp = 1u;
  csr_write_mstatush(csr_read_mstatush() | MSTATUSH_MPELP);
  ms = csr_read_mstatus();
  ms |= (3u << 11);
  csr_write_mstatus(ms);
  __asm__ volatile(
      ".align 2\n"
      ".option push\n.option norvc\n"
      "la t0, 1f\n"
      "csrw mepc, t0\n"
      "mret\n"
      "1:\n"
      "addi zero, zero, 0\n"
      ".option pop\n"
      : : : "t0");
  if (g_trap_hits != 1u || (g_last_cause & 0xFFFu) != 18u || g_last_tval != 2u) return 10u;

  (void)target_no_lpad;
  return 0u;
}

static uint32_t test_zicfilp_umode(void) {
  /* Open PMP for U-mode code RX and data RW */
  __asm__ volatile("csrw pmpaddr0, %0" : : "r"(0x00020000u >> 2));
  __asm__ volatile("csrw pmpaddr1, %0" : : "r"(0x20000000u >> 2));
  __asm__ volatile("csrw pmpaddr2, %0" : : "r"(0x20020000u >> 2));
  __asm__ volatile("csrw pmpcfg0, %0" : : "r"(0x000B000Du));

  /* Enable menvcfg.LPE (bit 2) */
  __asm__ volatile("csrs 0x30A, %0" : : "r"(MENVCFG_LPE));

  g_trap_hits = 0u;
  g_last_cause = 0u;
  g_last_tval = 0u;
  g_clear_mpelp = 1u;
  g_return_to_m = 0u;

  uint32_t ms = csr_read_mstatus();
  ms &= ~(3u << 11); /* MPP = U */
  csr_write_mstatus(ms);

  __asm__ volatile(
      "la t0, 1f\n"
      "csrw mepc, t0\n"
      "mret\n"
      ".align 2\n"
      ".option push\n.option norvc\n"
      "1:\n"
      "li t2, 0x12345000\n"
      "la a2, 2f\n"
      "jalr ra, a2, 0\n"
      "j 3f\n"
      "2:\n"
      "lpad 0x12345\n" /* valid LPAD in U-mode */
      "jalr zero, ra, 0\n"
      "3:\n"
      "la a2, 4f\n"
      "jalr ra, a2, 0\n"
      "j 5f\n"
      "4:\n"
      "addi zero, zero, 0\n" /* missing LPAD in U-mode -> trap */
      "jalr zero, ra, 0\n"
      "5:\n"
      "li t3, 1\n"
      "sw t3, 0(%0)\n"
      "ecall\n"
      ".option pop\n"
      : : "r"(&g_return_to_m) : "t0", "t2", "t3", "a2", "ra", "memory");

  if (g_trap_hits != 2u) return 20u;
  if ((g_last_cause & 0xFFFu) != 8u) return 21u;

  __asm__ volatile("csrc 0x30A, %0" : : "r"(MENVCFG_LPE));
  __asm__ volatile("csrc 0x747, %0" : : "r"(MSECCFG_MLPE));
  __asm__ volatile("csrw pmpcfg0, zero");
  return 0u;
}

int main(void) {
  rv_uart_init();
  uint32_t rc = test_zicfilp_mmode();
  if (rc != 0u) {
    rv_fail("ZICFILP", rc);
    return 1;
  }
  rc = test_zicfilp_umode();
  if (rc != 0u) {
    rv_fail("ZICFILP", rc);
    return 1;
  }
  rv_pass("ZICFILP", 0x0Fu);
  return 0;
}
