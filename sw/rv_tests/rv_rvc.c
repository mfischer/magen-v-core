// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0

#include "rv_test_common.h"

void rv_trap_handler(void) {
  rv_fail("RVC", 0xEE00u);
  while (1) {
  }
}

static uint32_t scratch_buf[16];

static uint32_t test_rvc_alu(void) {
  uint32_t out = 0u;
  __asm__ volatile(
      ".option push\n"
      ".option rvc\n"
      "c.li   a0, 10\n"
      "c.addi a0, 5\n"      /* 15 */
      "c.addi a0, -3\n"     /* 12 */
      "c.mv   a1, a0\n"     /* 12 */
      "c.slli a1, 2\n"      /* 48 */
      "c.add  a0, a1\n"     /* 60 */
      "c.srli a1, 1\n"      /* 24 */
      "c.sub  a0, a1\n"     /* 36 */
      "c.li   a2, -16\n"    /* 0xFFFFFFF0 */
      "c.srai a2, 2\n"      /* 0xFFFFFFFC */
      "c.andi a2, 0x0F\n"   /* 0x0C = 12 */
      "c.xor  a0, a2\n"     /* 36 ^ 12 = 40 */
      "c.or   a0, a2\n"     /* 40 | 12 = 44 */
      "c.li   a3, 0x1F\n"   /* 31 */
      "c.and  a0, a3\n"     /* 44 & 31 = 12 */
      "c.lui  a4, 0x12\n"   /* 0x12000 */
      "c.add  a0, a4\n"     /* 0x1200C */
      "c.nop\n"
      "mv     %0, a0\n"
      ".option pop\n"
      : "=r"(out)
      :
      : "a0", "a1", "a2", "a3", "a4");
  return (out == 0x1200Cu) ? 0u : 1u;
}

static uint32_t test_rvc_mem(void) {
  uint32_t out = 0u;
  uint32_t sp_val = 0u;
  __asm__ volatile(
      ".option push\n"
      ".option rvc\n"
      "mv     a0, %2\n"
      "c.li   a1, 27\n"
      "c.sw   a1, 0(a0)\n"
      "c.li   a2, 0\n"
      "c.lw   a2, 0(a0)\n"
      "c.sw   a2, 4(a0)\n"
      "c.lw   a3, 4(a0)\n"
      /* Test c.addi16sp, c.addi4spn, c.swsp, c.lwsp */
      "c.addi16sp sp, -32\n"
      "c.swsp a3, 0(sp)\n"
      "c.swsp a1, 12(sp)\n"
      "c.addi4spn a4, sp, 12\n"
      "c.lw   a5, 0(a4)\n"
      "c.lwsp a3, 0(sp)\n"
      "c.add  a3, a5\n"     /* 27 + 27 = 54 */
      "c.addi16sp sp, 32\n"
      "mv     %0, a3\n"
      "mv     %1, sp\n"
      ".option pop\n"
      : "=r"(out), "=r"(sp_val)
      : "r"(scratch_buf)
      : "a0", "a1", "a2", "a3", "a4", "a5", "memory");
  (void)sp_val;
  return (out == 54u) ? 0u : 2u;
}

static uint32_t test_rvc_ctrl(void) {
  uint32_t out = 0u;
  /* Mix 16-bit and 32-bit instructions across 4-byte boundaries */
  __asm__ volatile(
      ".option push\n"
      ".option rvc\n"
      ".align 2\n"
      "c.li   a0, 0\n"
      "c.beqz a0, 1f\n"
      "c.li   a0, 19\n"
      "1:\n"
      "c.li   a1, 1\n"
      "c.bnez a1, 2f\n"
      "c.li   a0, 18\n"
      "2:\n"
      "c.j    3f\n"
      "c.li   a0, 17\n"
      "3:\n"
      /* Unaligned 32-bit insn after a single 16-bit insn */
      "c.nop\n"
      "addi   a0, a0, 0x123\n"
      "c.li   a2, 5\n"
      "c.add  a0, a2\n"
      "mv     a5, ra\n"
      "c.jal  4f\n"
      "mv     ra, a5\n"
      "c.j    5f\n"
      "4:\n"
      "c.addi a0, 7\n"
      "c.jr   ra\n"
      "5:\n"
      "la     a3, 6f\n"
      "mv     a5, ra\n"
      "c.jalr a3\n"
      "mv     ra, a5\n"
      "c.j    7f\n"
      "6:\n"
      "c.addi a0, 11\n"
      "c.jr   ra\n"
      "7:\n"
      "mv     %0, a0\n"
      ".option pop\n"
      : "=r"(out)
      :
      : "a0", "a1", "a2", "a3", "a5", "ra");
  /* 0x123 + 5 + 7 + 11 = 0x123 + 23 = 0x13A */
  return (out == 0x13Au) ? 0u : 3u;
}

int main(void) {
  rv_uart_init();
  uint32_t rc = test_rvc_alu();
  if (rc != 0u) {
    rv_fail("RVC", rc);
    return 1;
  }
  rc = test_rvc_mem();
  if (rc != 0u) {
    rv_fail("RVC", rc);
    return 1;
  }
  rc = test_rvc_ctrl();
  if (rc != 0u) {
    rv_fail("RVC", rc);
    return 1;
  }
  rv_pass("RVC", 0x07u);
  return 0;
}
