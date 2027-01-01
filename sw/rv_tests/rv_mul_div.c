// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0

#include "rv_test_common.h"

void rv_trap_handler(void) {
  rv_fail("MULDIV", 0xEE00u);
  while (1) {
  }
}

static uint32_t rv_mul(uint32_t a, uint32_t b) {
  uint32_t r;
  __asm__ volatile("mul %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
  return r;
}

static uint32_t rv_mulh(uint32_t a, uint32_t b) {
  uint32_t r;
  __asm__ volatile("mulh %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
  return r;
}

static uint32_t rv_mulhsu(uint32_t a, uint32_t b) {
  uint32_t r;
  __asm__ volatile("mulhsu %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
  return r;
}

static uint32_t rv_mulhu(uint32_t a, uint32_t b) {
  uint32_t r;
  __asm__ volatile("mulhu %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
  return r;
}

static uint32_t rv_div(uint32_t a, uint32_t b) {
  uint32_t r;
  __asm__ volatile("div %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
  return r;
}

static uint32_t rv_divu(uint32_t a, uint32_t b) {
  uint32_t r;
  __asm__ volatile("divu %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
  return r;
}

static uint32_t rv_rem(uint32_t a, uint32_t b) {
  uint32_t r;
  __asm__ volatile("rem %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
  return r;
}

static uint32_t rv_remu(uint32_t a, uint32_t b) {
  uint32_t r;
  __asm__ volatile("remu %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
  return r;
}

int main(void) {
  rv_uart_init();

  static const uint32_t vals[] = {
      0u, 1u, 2u, 3u, 7u, 12345u,
      0x7FFFFFFFu, 0x80000000u, 0x80000001u,
      0xFFFFFFFFu, (uint32_t)-7, (uint32_t)-12345
  };
  const int n = (int)(sizeof(vals) / sizeof(vals[0]));

  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < n; ++j) {
      uint32_t a = vals[i];
      uint32_t b = vals[j];
      int64_t ss = (int64_t)(int32_t)a * (int64_t)(int32_t)b;
      int64_t su = (int64_t)(int32_t)a * (int64_t)(uint64_t)b;
      uint64_t uu = (uint64_t)a * (uint64_t)b;

      if (rv_mul(a, b) != (uint32_t)uu) { rv_fail("MULDIV", 0x1000u + (uint32_t)(i * 16 + j)); return 1; }
      if (rv_mulh(a, b) != (uint32_t)((uint64_t)ss >> 32)) { rv_fail("MULDIV", 0x2000u + (uint32_t)(i * 16 + j)); return 1; }
      if (rv_mulhsu(a, b) != (uint32_t)((uint64_t)su >> 32)) { rv_fail("MULDIV", 0x3000u + (uint32_t)(i * 16 + j)); return 1; }
      if (rv_mulhu(a, b) != (uint32_t)(uu >> 32)) { rv_fail("MULDIV", 0x4000u + (uint32_t)(i * 16 + j)); return 1; }

      /* Signed DIV / REM incl. DIV/0, REM/0, INT_MIN/-1, INT_MIN%-1 */
      uint32_t exp_div, exp_rem;
      if (b == 0u) {
        exp_div = 0xFFFFFFFFu;
        exp_rem = a;
      } else if (a == 0x80000000u && b == 0xFFFFFFFFu) {
        exp_div = 0x80000000u;
        exp_rem = 0u;
      } else {
        exp_div = (uint32_t)((int32_t)a / (int32_t)b);
        exp_rem = (uint32_t)((int32_t)a % (int32_t)b);
      }
      if (rv_div(a, b) != exp_div) { rv_fail("MULDIV", 0x5000u + (uint32_t)(i * 16 + j)); return 1; }
      if (rv_rem(a, b) != exp_rem) { rv_fail("MULDIV", 0x6000u + (uint32_t)(i * 16 + j)); return 1; }

      /* Unsigned DIVU / REMU incl. DIVU/0, REMU/0 */
      uint32_t exp_divu = (b == 0u) ? 0xFFFFFFFFu : (a / b);
      uint32_t exp_remu = (b == 0u) ? a : (a % b);
      if (rv_divu(a, b) != exp_divu) { rv_fail("MULDIV", 0x7000u + (uint32_t)(i * 16 + j)); return 1; }
      if (rv_remu(a, b) != exp_remu) { rv_fail("MULDIV", 0x8000u + (uint32_t)(i * 16 + j)); return 1; }
    }
  }

  /* Explicit corner-case spot checks */
  if (rv_div(0x12345678u, 0u) != 0xFFFFFFFFu) { rv_fail("MULDIV", 0x9001u); return 1; }
  if (rv_rem(0x12345678u, 0u) != 0x12345678u) { rv_fail("MULDIV", 0x9002u); return 1; }
  if (rv_div(0x80000000u, 0xFFFFFFFFu) != 0x80000000u) { rv_fail("MULDIV", 0x9003u); return 1; }
  if (rv_rem(0x80000000u, 0xFFFFFFFFu) != 0u) { rv_fail("MULDIV", 0x9004u); return 1; }

  rv_pass("MULDIV", (uint32_t)(n * n));
  return 0;
}
