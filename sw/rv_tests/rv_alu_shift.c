// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0

#include "rv_test_common.h"

void rv_trap_handler(void) {
  rv_fail("ALU", 0xEE00u);
  while (1) {
  }
}

static uint32_t check_zero_reg(void) {
  uint32_t z = 1u;
  __asm__ volatile(
      "addi x0, x0, 123\n"
      "li   t0, 0x5A5A5A5A\n"
      "add  x0, t0, t0\n"
      "ori  x0, t0, -1\n"
      "lui  x0, 0xFFFFF\n"
      "mv   %0, x0\n"
      : "=r"(z)
      :
      : "t0");
  return z == 0u;
}

static uint32_t check_alu_ops(void) {
  volatile uint32_t a = 0x12345678u;
  volatile uint32_t b = 0x89ABCDEFu;
  volatile int32_t sa = -42;
  volatile int32_t sb = 7;

  uint32_t r;
  __asm__ volatile("add %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
  if (r != (uint32_t)(0x12345678u + 0x89ABCDEFu)) return 1u;

  __asm__ volatile("sub %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
  if (r != (uint32_t)(0x12345678u - 0x89ABCDEFu)) return 2u;

  __asm__ volatile("xor %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
  if (r != (0x12345678u ^ 0x89ABCDEFu)) return 3u;

  __asm__ volatile("or %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
  if (r != (0x12345678u | 0x89ABCDEFu)) return 4u;

  __asm__ volatile("and %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
  if (r != (0x12345678u & 0x89ABCDEFu)) return 5u;

  __asm__ volatile("slt %0, %1, %2" : "=r"(r) : "r"(sa), "r"(sb));
  if (r != 1u) return 6u;
  __asm__ volatile("slt %0, %1, %2" : "=r"(r) : "r"(sb), "r"(sa));
  if (r != 0u) return 7u;
  __asm__ volatile("slt %0, %1, %2" : "=r"(r) : "r"(sa), "r"(sa));
  if (r != 0u) return 8u;

  __asm__ volatile("sltu %0, %1, %2" : "=r"(r) : "r"(sa), "r"(sb));
  if (r != 0u) return 9u;
  __asm__ volatile("sltu %0, %1, %2" : "=r"(r) : "r"(sb), "r"(sa));
  if (r != 1u) return 10u;

  __asm__ volatile("addi %0, %1, -2048" : "=r"(r) : "r"(0x1000u));
  if (r != 0x800u) return 11u;
  __asm__ volatile("addi %0, %1, 2047" : "=r"(r) : "r"(0u));
  if (r != 0x7FFu) return 12u;

  __asm__ volatile("slti %0, %1, -1" : "=r"(r) : "r"(sa));
  if (r != 1u) return 13u;
  __asm__ volatile("slti %0, %1, -42" : "=r"(r) : "r"(sa));
  if (r != 0u) return 14u;
  __asm__ volatile("sltiu %0, %1, -1" : "=r"(r) : "r"(a));
  if (r != 1u) return 15u;
  __asm__ volatile("sltiu %0, %1, 1" : "=r"(r) : "r"(b));
  if (r != 0u) return 16u;

  __asm__ volatile("xori %0, %1, -1" : "=r"(r) : "r"(a));
  if (r != ~0x12345678u) return 17u;
  __asm__ volatile("ori %0, %1, 0x555" : "=r"(r) : "r"(a));
  if (r != (0x12345678u | 0x555u)) return 18u;
  __asm__ volatile("andi %0, %1, 0x0FF" : "=r"(r) : "r"(a));
  if (r != 0x78u) return 19u;

  uint32_t lui_v, auipc_v;
  __asm__ volatile(
      "lui %0, 0xABCDE\n"
      "auipc %1, 0x1\n"
      : "=r"(lui_v), "=r"(auipc_v));
  if (lui_v != 0xABCDE000u) return 20u;
  if ((auipc_v & 0x00000001u) != 0u) return 21u;

  return 0u;
}

static uint32_t check_shifts(void) {
  static const uint32_t vals[4] = {0x00000001u, 0x80000000u, 0xDEADBEEFu, 0x7FFFFFFFu};
  static const uint32_t shs[6] = {0u, 1u, 7u, 16u, 31u, 35u};
  for (int i = 0; i < 4; ++i) {
    uint32_t v = vals[i];
    for (int j = 0; j < 6; ++j) {
      uint32_t sh = shs[j];
      uint32_t amt = sh & 31u;
      uint32_t sll_r, srl_r, sra_r;
      __asm__ volatile("sll %0, %1, %2" : "=r"(sll_r) : "r"(v), "r"(sh));
      __asm__ volatile("srl %0, %1, %2" : "=r"(srl_r) : "r"(v), "r"(sh));
      __asm__ volatile("sra %0, %1, %2" : "=r"(sra_r) : "r"(v), "r"(sh));
      if (sll_r != (v << amt)) return 100u + (uint32_t)(i * 10 + j);
      if (srl_r != (v >> amt)) return 200u + (uint32_t)(i * 10 + j);
      if (sra_r != (uint32_t)((int32_t)v >> amt)) return 300u + (uint32_t)(i * 10 + j);
    }
  }

  uint32_t v = 0x87654321u;
  uint32_t r0, r1, r2;
  __asm__ volatile("slli %0, %1, 5" : "=r"(r0) : "r"(v));
  __asm__ volatile("srli %0, %1, 9" : "=r"(r1) : "r"(v));
  __asm__ volatile("srai %0, %1, 13" : "=r"(r2) : "r"(v));
  if (r0 != (v << 5)) return 401u;
  if (r1 != (v >> 9)) return 402u;
  if (r2 != (uint32_t)((int32_t)v >> 13)) return 403u;
  return 0u;
}

static uint32_t check_high_regs(void) {
  uint32_t res = 0u;
  __asm__ volatile(
      "li x16, 16\n"
      "li x17, 17\n"
      "li x18, 18\n"
      "li x19, 19\n"
      "li x20, 20\n"
      "li x21, 21\n"
      "li x22, 22\n"
      "li x23, 23\n"
      "li x24, 24\n"
      "li x25, 25\n"
      "li x26, 26\n"
      "li x27, 27\n"
      "li x28, 28\n"
      "li x29, 29\n"
      "li x30, 30\n"
      "li x31, 31\n"
      "add x16, x16, x17\n"
      "add x18, x18, x19\n"
      "add x20, x20, x21\n"
      "add x22, x22, x23\n"
      "add x24, x24, x25\n"
      "add x26, x26, x27\n"
      "add x28, x28, x29\n"
      "add x30, x30, x31\n"
      "add x16, x16, x18\n"
      "add x20, x20, x22\n"
      "add x24, x24, x26\n"
      "add x28, x28, x30\n"
      "add x16, x16, x20\n"
      "add x24, x24, x28\n"
      "add %0, x16, x24\n"
      : "=r"(res)
      :
      : "x16", "x17", "x18", "x19", "x20", "x21", "x22", "x23",
        "x24", "x25", "x26", "x27", "x28", "x29", "x30", "x31");
  /* Sum 16..31 = 16 * (16 + 31) / 2 = 376 */
  return (res == 376u) ? 0u : 500u;
}

int main(void) {
  rv_uart_init();
  if (!check_zero_reg()) {
    rv_fail("ALU", 1u);
    return 1;
  }
  uint32_t rc = check_alu_ops();
  if (rc != 0u) {
    rv_fail("ALU", 0x1000u + rc);
    return 1;
  }
  rc = check_shifts();
  if (rc != 0u) {
    rv_fail("ALU", 0x2000u + rc);
    return 1;
  }
  rc = check_high_regs();
  if (rc != 0u) {
    rv_fail("ALU", 0x3000u + rc);
    return 1;
  }
  rv_pass("ALU", 0x0Fu);
  return 0;
}
