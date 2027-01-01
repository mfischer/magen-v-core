// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Bare-metal test for ratified RISC-V Worlds (Smwid / Smlwid / Smlwidlist)
// and bus-level isolation via WMP/WPP + IOPMP v1.0 WID-0 protection.
// Compatible with both Magen V and Magen V Lite.

#include "rv_test_common.h"

#define TEST_NAME "RV_WORLDS"

#define CODE_WMP_BASE 0x40060000u
#define DATA_WMP_BASE 0x40061000u
#define WPP_BASE      0x40050000u
#define IOPMP_BASE    0x40090000u
#define CLINT_BASE    0x48000000u
#define IRQCTRL_BASE  0x4C000000u
#define UART0_BASE    0x40020000u
#define TIMER0_BASE   0x40000000u

#define WMP_CTRL(b)      (*(volatile uint32_t *)((b) + 0x00u))
#define WMP_BITMAP(b, i) (*(volatile uint32_t *)((b) + 0x40u + 4u * (uint32_t)(i)))

#define WPP_CTRL    (*(volatile uint32_t *)(WPP_BASE + 0x00u))
#define WPP_WID1_EN (*(volatile uint32_t *)(WPP_BASE + 0x04u))
#define WPP_USER_EN (*(volatile uint32_t *)(WPP_BASE + 0x08u))

#define IOPMP_REG(off) (*(volatile uint32_t *)(IOPMP_BASE + (off)))

// Data SRAM blocks: 1 KB each
// Block 16 (0x2000_4000..0x2000_43FF): delegated to WID 1 (allowed for U-mode)
// Block 17 (0x2000_4400..0x2000_47FF): Trusted WID 0 only (blocked for U-mode)
#define WID1_DATA_ADDR 0x20004000u
#define WID0_DATA_ADDR 0x20004400u
// Code SRAM block 64 (0x0001_0000..0x0001_03FF): delegated to WID 1
#define WID1_CODE_ADDR 0x00010000u

#define READ_CSR_NUM(num) ({ \
  uint32_t _v; \
  __asm__ volatile("csrr %0, " #num : "=r"(_v)); \
  _v; \
})
#define WRITE_CSR_NUM(num, val) \
  __asm__ volatile("csrw " #num ", %0" :: "r"(val))

static volatile uint32_t g_trap_cnt = 0u;
static volatile uint32_t g_trap_cause = 0u;
static volatile uint32_t g_return_pc = 0u;

void rv_trap_handler(void) {
  g_trap_cnt++;
  g_trap_cause = READ_CSR_NUM(mcause) & 0xFFFFu;
  uint32_t ms = READ_CSR_NUM(mstatus);
  ms |= (3u << 11);
  WRITE_CSR_NUM(mstatus, ms);
  if (g_return_pc != 0u) {
    WRITE_CSR_NUM(mepc, g_return_pc);
  }
}

__attribute__((aligned(4)))
static void worlds_trap_handler(void) {
  uint32_t mc = READ_CSR_NUM(mcause) & 0xFFFFu;
  g_trap_cnt++;
  g_trap_cause = mc;
  // Always return cleanly to M-mode caller after the U-mode probe trap
  uint32_t ms = READ_CSR_NUM(mstatus);
  ms |= (3u << 11); // MPP = M
  WRITE_CSR_NUM(mstatus, ms);
  WRITE_CSR_NUM(mepc, g_return_pc);
  __asm__ volatile("mret");
}

static __attribute__((noinline)) void drop_to_u_and_run(uint32_t u_entry, uint32_t probe_addr) {
  volatile uint32_t *ret_ptr = &g_return_pc;
  __asm__ volatile(
    "la   t0, 1f\n"
    "sw   t0, 0(%0)\n"
    "csrr t0, mstatus\n"
    "li   t1, ~(3 << 11)\n"
    "and  t0, t0, t1\n"
    "csrw mstatus, t0\n"
    "csrw mepc, %1\n"
    "mv   a0, %2\n"
    "mret\n"
    "1:\n"
    :
    : "r"(ret_ptr), "r"(u_entry), "r"(probe_addr)
    : "t0", "t1", "a0", "a1", "memory"
  );
}

int main(void) {
  rv_uart_init();

  // Check ratified RISC-V Worlds CSRs: mlwid (0x390), mwid (0x749), mlwidlist (0x74A)
  uint32_t mwid_rst = READ_CSR_NUM(0x749);
  uint32_t mlwid_rst = READ_CSR_NUM(0x390);
  uint32_t mlwidlist_rst = READ_CSR_NUM(0x74A);
  if (mwid_rst != 0u || mlwid_rst != 0u || mlwidlist_rst != 3u) {
    rv_fail(TEST_NAME, 0x01u);
    return 1;
  }

  // Test WARL on mlwid against mlwidlist: restrict mlwidlist to WID 0 only, try setting mlwid=1
  WRITE_CSR_NUM(0x74A, 1u);
  WRITE_CSR_NUM(0x390, 1u);
  if (READ_CSR_NUM(0x390) != 0u) {
    rv_fail(TEST_NAME, 0x02u);
    return 1;
  }
  // Restore mlwidlist=3, set mlwid=1 for U-mode, and lock mwid=0 (MWID_LOCK bit 31)
  WRITE_CSR_NUM(0x74A, 3u);
  WRITE_CSR_NUM(0x390, 1u);
  if (READ_CSR_NUM(0x390) != 1u) {
    rv_fail(TEST_NAME, 0x03u);
    return 1;
  }
  WRITE_CSR_NUM(0x749, 0x80000000u); // lock mwid=0
  WRITE_CSR_NUM(0x749, 1u);          // must stay locked at 0
  if (READ_CSR_NUM(0x749) != 0x80000000u) {
    rv_fail(TEST_NAME, 0x04u);
    return 1;
  }

  // Verify IOPMP v1.0 discovery registers (accessible from Trusted WID 0 M-mode)
  if (IOPMP_REG(0x0000u) != 0x00000100u ||
      IOPMP_REG(0x0014u) != 0x00002000u ||
      IOPMP_REG(0x000Cu) != 0x00080004u) {
    rv_fail(TEST_NAME, 0x05u);
    return 1;
  }

  // Open PMP for U-mode so bus-level WMP/WPP/Worlds violations are exercised directly
  WRITE_CSR_NUM(pmpaddr0, 0xFFFFFFFFu);
  WRITE_CSR_NUM(pmpcfg0, 0x1Fu); // NAPOT + R/W/X

  // Configure WMPs: ERR_RESP=1 (AHB5 ERROR on violation)
  WMP_CTRL(CODE_WMP_BASE) = 1u;
  WMP_CTRL(DATA_WMP_BASE) = 1u;
  // Delegate Data block 16 (0x2000_4000) to WID 1; block 17 stays WID 0
  WMP_BITMAP(DATA_WMP_BASE, 0) = (1u << 16);
  // Delegate Code block 64 (0x0001_0000) to WID 1 (word 2, bit 0)
  WMP_BITMAP(CODE_WMP_BASE, 2) = (1u << 0);

  // Configure WPP: ERR_RESP=1, delegate UART0 (slot 3) to WID 1 + unprivileged
  WPP_CTRL = 1u;
  WPP_WID1_EN = (1u << 3);
  WPP_USER_EN = (1u << 3);

  // Seed Data SRAM sentinels
  *(volatile uint32_t *)WID1_DATA_ADDR = 0x12345678u;
  *(volatile uint32_t *)WID0_DATA_ADDR = 0xDEADC0DEu;

  // Install tiny U-mode probe code at 0x0001_0000 (32-bit uncompressed ops):
  //   0: lw   a1, 0(a0)   -> 0x00052583
  //   4: ecall            -> 0x00000073
  volatile uint32_t *ucode = (volatile uint32_t *)WID1_CODE_ADDR;
  ucode[0] = 0x00052583u;
  ucode[1] = 0x00000073u;
  __asm__ volatile(".word 0x0000100F" ::: "memory"); // fence.i

  WRITE_CSR_NUM(mtvec, (uint32_t)worlds_trap_handler);

  // 1) Allowed WID-1 read from WID1_DATA_ADDR (0x2000_4000) -> ecall (8), NOT fault (5)
  g_trap_cnt = 0u;
  g_trap_cause = 0u;
  drop_to_u_and_run(WID1_CODE_ADDR, WID1_DATA_ADDR);
  if (g_trap_cause != 8u) {
    rv_fail(TEST_NAME, 0x10u | g_trap_cause);
    return 1;
  }

  // 2) Blocked WID-1 read from WID0_DATA_ADDR (0x2000_4400) -> LOAD_ACCESS (5)
  g_trap_cnt = 0u;
  g_trap_cause = 0u;
  drop_to_u_and_run(WID1_CODE_ADDR, WID0_DATA_ADDR);
  if (g_trap_cause != 5u) {
    rv_fail(TEST_NAME, 0x20u | g_trap_cause);
    return 1;
  }

  // 3) Allowed WID-1 read from delegated UART0 LSR (0x4002_0014) -> ecall (8)
  g_trap_cnt = 0u;
  g_trap_cause = 0u;
  drop_to_u_and_run(WID1_CODE_ADDR, UART0_BASE + 0x14u);
  if (g_trap_cause != 8u) {
    rv_fail(TEST_NAME, 0x30u | g_trap_cause);
    return 1;
  }

  // 4) Blocked WID-1 read from Trusted Timer0 (0x4000_0000) -> LOAD_ACCESS (5)
  g_trap_cnt = 0u;
  g_trap_cause = 0u;
  drop_to_u_and_run(WID1_CODE_ADDR, TIMER0_BASE);
  if (g_trap_cause != 5u) {
    rv_fail(TEST_NAME, 0x40u | g_trap_cause);
    return 1;
  }

  // 5) Blocked WID-1 read from Trusted CLINT (0x4800_0000) -> LOAD_ACCESS (5)
  g_trap_cnt = 0u;
  g_trap_cause = 0u;
  drop_to_u_and_run(WID1_CODE_ADDR, CLINT_BASE);
  if (g_trap_cause != 5u) {
    rv_fail(TEST_NAME, 0x50u | g_trap_cause);
    return 1;
  }

  // 6) Blocked WID-1 read from Trusted CLIC/PLIC (0x4C00_0000) -> LOAD_ACCESS (5)
  g_trap_cnt = 0u;
  g_trap_cause = 0u;
  drop_to_u_and_run(WID1_CODE_ADDR, IRQCTRL_BASE);
  if (g_trap_cause != 5u) {
    rv_fail(TEST_NAME, 0x60u | g_trap_cause);
    return 1;
  }

  // 7) Blocked WID-1 read from Trusted IOPMP (0x4009_0000) -> LOAD_ACCESS (5)
  g_trap_cnt = 0u;
  g_trap_cause = 0u;
  drop_to_u_and_run(WID1_CODE_ADDR, IOPMP_BASE);
  if (g_trap_cause != 5u) {
    rv_fail(TEST_NAME, 0x70u | g_trap_cause);
    return 1;
  }

  // Restore UART0 WPP ownership to Trusted WID 0 before printing PASS
  WPP_WID1_EN = 0u;
  WPP_USER_EN = 0u;

  // Leave IOPMP/WMP configured cleanly and report pass
  rv_pass(TEST_NAME, 0x00000007u);
  return 0;
}
