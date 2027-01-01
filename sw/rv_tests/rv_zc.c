// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Bare-metal test for Magen V Zcb + Zcmp extensions (compiled with
// -march=rv32imfc_zba_zbb_zbs_zcb_zcmp -mabi=ilp32f -Os so GCC emits real
// Zcb/Zcmp prologues/epilogues alongside explicit inline-asm checks).

#include "rv_test_common.h"

#define TEST_NAME "RV_ZC"

static volatile uint32_t g_trap_count = 0u;
static volatile uint32_t g_last_mcause = 0u;
static volatile uint32_t g_last_mepc = 0u;
static volatile uint32_t g_last_mtval = 0u;
static volatile uint32_t g_fault_sp = 0u;

#define READ_CSR(csr) ({ uint32_t _v; __asm__ volatile("csrr %0, " #csr : "=r"(_v)); _v; })
#define WRITE_CSR(csr, val) __asm__ volatile("csrw " #csr ", %0" :: "r"(val))

__attribute__((naked, aligned(4)))
static void no_stack_trap_handler(void) {
  __asm__ volatile(
    "csrw mscratch, t0\n"
    "la   t0, g_fault_sp\n"
    "sw   sp, 0(t0)\n"
    "la   t0, g_trap_count\n"
    "sw   a0, 0(t0)\n"
    "csrr a0, mcause\n"
    "slli a0, a0, 16\n"
    "srli a0, a0, 16\n"
    "la   t0, g_last_mcause\n"
    "sw   a0, 0(t0)\n"
    "csrr a0, mepc\n"
    "addi a0, a0, 2\n"
    "csrw mepc, a0\n"
    "li   a0, 1\n"
    "la   t0, g_trap_count\n"
    "sw   a0, 0(t0)\n"
    "csrr t0, mscratch\n"
    "mret\n"
  );
}

void rv_trap_handler(void) {
  g_trap_count++;
  g_last_mcause = READ_CSR(mcause) & 0xFFFFu;
}

__attribute__((aligned(4), interrupt("machine")))
static void trap_handler(void) {
  uint32_t mc = READ_CSR(mcause);
  uint32_t me = READ_CSR(mepc);
  uint32_t mt = READ_CSR(mtval);
  g_trap_count++;
  g_last_mcause = mc & 0xFFFFu;
  g_last_mepc = me;
  g_last_mtval = mt;
  // Advance past 16-bit compressed faulting instruction
  uint16_t hw = *(volatile uint16_t *)me;
  uint32_t step = ((hw & 3u) != 3u) ? 2u : 4u;
  WRITE_CSR(mepc, me + step);
}

static __attribute__((noinline)) uint32_t zcmp_callee(uint32_t x, uint32_t y) {
  volatile uint32_t acc = x + y;
  return acc * 3u + 7u;
}

static __attribute__((noinline)) uint32_t test_zcb_ops(void) {
  uint8_t buf[8] = {0x12u, 0x85u, 0x34u, 0xABu, 0xCDu, 0xEFu, 0x00u, 0x00u};
  register uint32_t r_base __asm__("s1") = (uint32_t)buf;
  register uint32_t r_val __asm__("s0") = 0u;

  // C.LBU s0, 1(s1) -> 0x85
  __asm__ volatile("c.lbu %0, 1(%1)" : "=r"(r_val) : "r"(r_base) : "memory");
  if (r_val != 0x85u) return 0x101u;

  // C.LHU s0, 2(s1) -> 0xAB34
  __asm__ volatile("c.lhu %0, 2(%1)" : "=r"(r_val) : "r"(r_base) : "memory");
  if (r_val != 0xAB34u) return 0x102u;

  // C.LH s0, 2(s1) -> 0xFFFFAB34
  __asm__ volatile("c.lh %0, 2(%1)" : "=r"(r_val) : "r"(r_base) : "memory");
  if (r_val != 0xFFFFAB34u) return 0x103u;

  // C.SB s0, 3(s1) -> stores 0x34
  r_val = 0x12345678u;
  __asm__ volatile("c.sb %0, 3(%1)" :: "r"(r_val), "r"(r_base) : "memory");
  if (buf[3] != 0x78u) return 0x104u;

  // C.SH s0, 2(s1) -> stores 0x5678
  __asm__ volatile("c.sh %0, 2(%1)" :: "r"(r_val), "r"(r_base) : "memory");
  if (buf[2] != 0x78u || buf[3] != 0x56u) return 0x105u;

  // C.ZEXT.B / C.SEXT.B / C.ZEXT.H / C.SEXT.H / C.NOT / C.MUL
  r_val = 0x1234568Au;
  __asm__ volatile("c.zext.b %0" : "+r"(r_val));
  if (r_val != 0x8Au) return 0x106u;

  r_val = 0x1234568Au;
  __asm__ volatile("c.sext.b %0" : "+r"(r_val));
  if (r_val != 0xFFFFFF8Au) return 0x107u;

  r_val = 0x12348ABCu;
  __asm__ volatile("c.zext.h %0" : "+r"(r_val));
  if (r_val != 0x8ABCu) return 0x108u;

  r_val = 0x12348ABCu;
  __asm__ volatile("c.sext.h %0" : "+r"(r_val));
  if (r_val != 0xFFFF8ABCu) return 0x109u;

  r_val = 0xA5A55A5Au;
  __asm__ volatile("c.not %0" : "+r"(r_val));
  if (r_val != 0x5A5AA5A5u) return 0x10Au;

  register uint32_t r_m __asm__("s1") = 13u;
  r_val = 7u;
  __asm__ volatile("c.mul %0, %1" : "+r"(r_val) : "r"(r_m));
  if (r_val != 91u) return 0x10Bu;

  return 0u;
}

static __attribute__((noinline)) uint32_t test_zcmp_ops(void) {
  // GCC-compiled call exercises cm.push/cm.popret automatically under -Os
  if (zcmp_callee(10u, 20u) != 97u) return 0x201u;

  // Explicit cm.mvsa01 + cm.mva01s (including r1s' == r2s' which is legal!)
  register uint32_t a0_v __asm__("a0") = 0x11223344u;
  register uint32_t a1_v __asm__("a1") = 0x55667788u;
  register uint32_t s0_v __asm__("s0") = 0u;
  register uint32_t s1_v __asm__("s1") = 0u;

  __asm__ volatile(
    "cm.mvsa01 s0, s1\n"
    "li a0, 0\n"
    "li a1, 0\n"
    "cm.mva01s s0, s1\n"
    : "+r"(a0_v), "+r"(a1_v), "=r"(s0_v), "=r"(s1_v)
  );
  if (s0_v != 0x11223344u || s1_v != 0x55667788u) return 0x202u;
  if (a0_v != 0x11223344u || a1_v != 0x55667788u) return 0x203u;

  // Legal cm.mva01s s0, s0 (r1s' == r2s')
  s0_v = 0xDEAD1234u;
  __asm__ volatile("cm.mva01s s0, s0" : "=r"(a0_v), "=r"(a1_v) : "r"(s0_v));
  if (a0_v != 0xDEAD1234u || a1_v != 0xDEAD1234u) return 0x204u;

  // Explicit cm.push / cm.pop with rlist={ra, s0-s1} and spimm=16 (-48/+48)
  uint32_t sp_before = 0u, sp_mid = 0u, sp_after = 0u;
  __asm__ volatile(
    "mv %0, sp\n"
    "cm.push {ra, s0-s1}, -48\n"
    "mv %1, sp\n"
    "cm.pop {ra, s0-s1}, 48\n"
    "mv %2, sp\n"
    : "=r"(sp_before), "=r"(sp_mid), "=r"(sp_after)
    :: "memory"
  );
  if ((sp_before - sp_mid) != 48u || sp_after != sp_before) return 0x205u;

  // Illegal cm.mvsa01 s0, s0 (0xAC06) must trap with ILLEGAL_INSN (2)
  g_trap_count = 0u;
  g_last_mcause = 0u;
  __asm__ volatile(".hword 0xAC06");
  if (g_trap_count != 1u || g_last_mcause != 2u) return 0x206u;

  // Illegal cm.push with rlist=0 (0xB802) must trap with ILLEGAL_INSN (2)
  g_trap_count = 0u;
  g_last_mcause = 0u;
  __asm__ volatile(".hword 0xB802");
  if (g_trap_count != 1u || g_last_mcause != 2u) return 0x207u;

  // Faulted cm.push on unmapped/faulting sp must leave sp untouched!
  // Use a stackless trap handler so faulting sp is never dereferenced on trap entry.
  uint32_t sp_saved = 0u;
  uint32_t sp_after_fault = 0u;
  g_trap_count = 0u;
  g_last_mcause = 0u;
  g_fault_sp = 0u;
  WRITE_CSR(mtvec, (uint32_t)no_stack_trap_handler);
  __asm__ volatile(
    "mv %0, sp\n"
    "lui sp, 0xF0000\n"
    "cm.push {ra, s0}, -16\n"
    "mv %1, sp\n"
    "mv sp, %0\n"
    : "=&r"(sp_saved), "=&r"(sp_after_fault)
    :: "memory", "a0"
  );
  WRITE_CSR(mtvec, (uint32_t)trap_handler);
  if (g_trap_count != 1u || g_last_mcause != 7u) return 0x208u;
  if (sp_after_fault != 0xF0000000u || g_fault_sp != 0xF0000000u) return 0x209u;

  return 0u;
}

int main(void) {
  rv_uart_init();
  WRITE_CSR(mtvec, (uint32_t)trap_handler);

  uint32_t err = test_zcb_ops();
  if (err != 0u) {
    rv_fail(TEST_NAME, err);
    return 1;
  }

  err = test_zcmp_ops();
  if (err != 0u) {
    rv_fail(TEST_NAME, err);
    return 1;
  }

  rv_pass(TEST_NAME, 0x00000007u);
  return 0;
}
