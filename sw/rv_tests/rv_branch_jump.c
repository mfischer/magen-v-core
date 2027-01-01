// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0

#include "rv_test_common.h"

void rv_trap_handler(void) {
  rv_fail("BRJMP", 0xEE00u);
  while (1) {
  }
}

static uint32_t test_branches(void) {
  volatile uint32_t u0 = 0x00000000u;
  volatile uint32_t u1 = 0x00000001u;
  volatile uint32_t umax = 0xFFFFFFFFu;
  volatile int32_t imin = (int32_t)0x80000000u;
  volatile int32_t imax = 0x7FFFFFFFu;
  volatile int32_t neg1 = -1;

  uint32_t ok = 0u;
  /* BEQ / BNE */
  if (u0 == u0) ok |= (1u << 0);
  if (u0 == u1) return 1u;
  if (u0 != u1) ok |= (1u << 1);
  if (umax != umax) return 2u;

  /* BLT / BGE signed */
  if (imin < imax) ok |= (1u << 2);
  if (neg1 < 0) ok |= (1u << 3);
  if (imax < imin) return 3u;
  if (imax >= imin) ok |= (1u << 4);
  if (neg1 >= neg1) ok |= (1u << 5);
  if (imin >= 0) return 4u;

  /* BLTU / BGEU unsigned */
  if (u1 < umax) ok |= (1u << 6);
  if (umax < u1) return 5u;
  if ((uint32_t)imax < (uint32_t)imin) ok |= (1u << 7);
  if (umax >= (uint32_t)imin) ok |= (1u << 8);
  if (u0 >= u1) return 6u;

  /* Backward branch loop */
  uint32_t sum = 0u;
  for (int i = 15; i >= 1; --i) {
    sum += (uint32_t)i;
  }
  if (sum != 120u) return 7u;

  /* Explicit asm branch taken/not-taken */
  uint32_t r = 0u;
  __asm__ volatile(
      "li t0, -5\n"
      "li t1, 5\n"
      "li %0, 0\n"
      "beq t0, t1, 1f\n"
      "addi %0, %0, 1\n"
      "1:\n"
      "bne t0, t1, 2f\n"
      "addi %0, %0, 100\n"
      "2:\n"
      "blt t0, t1, 3f\n"
      "addi %0, %0, 100\n"
      "3:\n"
      "bge t1, t0, 4f\n"
      "addi %0, %0, 100\n"
      "4:\n"
      "bltu t1, t0, 5f\n"
      "addi %0, %0, 100\n"
      "5:\n"
      "bgeu t0, t1, 6f\n"
      "addi %0, %0, 100\n"
      "6:\n"
      "addi %0, %0, 2\n"
      : "=r"(r)
      :
      : "t0", "t1");
  if (r != 3u) return 8u;
  return (ok == 0x1FFu) ? 0u : 9u;
}

static uint32_t target_fn(uint32_t x) {
  return (x << 1) ^ 0x5Au;
}

static uint32_t test_jal_jalr(void) {
  uint32_t (*volatile fn)(uint32_t) = target_fn;
  if (fn(0x12u) != ((0x12u << 1) ^ 0x5Au)) return 10u;

  /* JALR must clear target bit 0 */
  uint32_t out = 0u;
  __asm__ volatile(
      "la t0, 1f\n"
      "ori t0, t0, 1\n"
      "jalr ra, t0, 0\n"
      "j 2f\n"
      ".align 2\n"
      "1:\n"
      "li %0, 0x1234\n"
      "jalr zero, ra, 0\n"
      "2:\n"
      : "=r"(out)
      :
      : "t0", "ra");
  if (out != 0x1234u) return 11u;

  /* Nested JAL */
  uint32_t nested = 0u;
  __asm__ volatile(
      "mv s2, ra\n"
      "jal ra, 1f\n"
      "mv ra, s2\n"
      "j 3f\n"
      "1:\n"
      "mv s3, ra\n"
      "jal ra, 2f\n"
      "addi %0, %0, 10\n"
      "jr s3\n"
      "2:\n"
      "li %0, 7\n"
      "ret\n"
      "3:\n"
      : "=r"(nested)
      :
      : "s2", "s3", "ra");
  if (nested != 17u) return 12u;

  return 0u;
}

int main(void) {
  rv_uart_init();
  uint32_t rc = test_branches();
  if (rc != 0u) {
    rv_fail("BRJMP", rc);
    return 1;
  }
  rc = test_jal_jalr();
  if (rc != 0u) {
    rv_fail("BRJMP", rc);
    return 1;
  }
  rv_pass("BRJMP", 0x03u);
  return 0;
}
