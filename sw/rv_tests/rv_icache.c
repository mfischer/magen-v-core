// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0

#include "rv_test_common.h"

void rv_trap_handler(void) {
  rv_fail("ICACHE", 0xEE00u);
  while (1) {
  }
}

__attribute__((noinline))
static uint32_t helper_leaf(uint32_t x) {
  return (x * 3u) + 7u;
}

__attribute__((noinline))
static uint32_t helper_nest(uint32_t x) {
  return helper_leaf(x ^ 0x5Au) + helper_leaf(x + 1u);
}

static uint32_t test_cold_hot_loops(void) {
  uint32_t acc = 0u;
  uint32_t c_cold = 0u, c_hot = 0u;
  uint32_t c0 = 0u, c1 = 0u;

  /* Cold pass through nested call loop */
  __asm__ volatile("csrr %0, mcycle" : "=r"(c0));
  for (uint32_t i = 0u; i < 64u; ++i) {
    if ((i & 1u) == 0u) {
      acc += helper_nest(i);
    } else {
      acc ^= helper_leaf(i);
    }
  }
  __asm__ volatile("csrr %0, mcycle" : "=r"(c1));
  c_cold = c1 - c0;

  /* Hot pass (same loop resident in I-cache, BTB/RAS warmed) */
  uint32_t acc2 = 0u;
  __asm__ volatile("csrr %0, mcycle" : "=r"(c0));
  for (uint32_t i = 0u; i < 64u; ++i) {
    if ((i & 1u) == 0u) {
      acc2 += helper_nest(i);
    } else {
      acc2 ^= helper_leaf(i);
    }
  }
  __asm__ volatile("csrr %0, mcycle" : "=r"(c1));
  c_hot = c1 - c0;

  if (acc != acc2) return 1u;
  if (c_cold == 0u || c_hot == 0u) return 2u;
  return 0u;
}

/* Self-modifying code slot in CODE/DATA executed via function pointer */
static uint32_t g_dyn_code[4] __attribute__((aligned(16)));

static uint32_t test_fence_i_smc(void) {
  typedef uint32_t (*fn_t)(void);
  /* addi a0, zero, 0x11 ; ret */
  g_dyn_code[0] = 0x01100513u;
  g_dyn_code[1] = 0x00008067u;
  __asm__ volatile("fence.i" : : : "memory");

  fn_t fn = (fn_t)(uintptr_t)g_dyn_code;
  if (fn() != 0x11u) return 10u;

  /* Overwrite with addi a0, zero, 0x42 ; ret */
  g_dyn_code[0] = 0x04200513u;
  __asm__ volatile("fence.i" : : : "memory");
  if (fn() != 0x42u) return 11u;

  /* Overwrite again with addi a0, zero, 0x7F ; ret */
  g_dyn_code[0] = 0x07F00513u;
  __asm__ volatile("fence.i" : : : "memory");
  if (fn() != 0x7Fu) return 12u;

  return 0u;
}

int main(void) {
  rv_uart_init();
  uint32_t rc = test_cold_hot_loops();
  if (rc != 0u) {
    rv_fail("ICACHE", rc);
    return 1;
  }
  rc = test_fence_i_smc();
  if (rc != 0u) {
    rv_fail("ICACHE", rc);
    return 1;
  }
  rv_pass("ICACHE", 0x03u);
  return 0;
}
