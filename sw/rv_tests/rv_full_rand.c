// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0

#include "rv_test_common.h"

#ifndef RAND_SEED
#define RAND_SEED 0x1234ABCDu
#endif

#ifndef RAND_NAME
#define RAND_NAME "FULL_RAND"
#endif

void rv_trap_handler(void) {
  rv_fail(RAND_NAME, 0xEE00u);
  while (1) {
  }
}

static uint32_t xorshift32(uint32_t *state) {
  uint32_t x = *state;
  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;
  *state = x;
  return x;
}

static uint32_t g_mem[32] __attribute__((aligned(16)));
static uint32_t g_fbuf[16] __attribute__((aligned(16)));

int main(void) {
  rv_uart_init();

  /* Enable mstatus.FS = 01 (Initial) from a deterministic mstatus value */
  uint32_t ms = (1u << 13);
  __asm__ volatile("csrw mstatus, %0" : : "r"(ms));
  __asm__ volatile("fscsr zero");

  uint32_t rng = RAND_SEED;
  uint32_t acc = 0x31415926u;

  for (int i = 0; i < 32; ++i) {
    g_mem[i] = xorshift32(&rng);
  }
  for (int i = 0; i < 16; ++i) {
    g_fbuf[i] = 0x3F800000u; /* 1.0f */
  }

  for (uint32_t step = 0u; step < 160u; ++step) {
    uint32_t a = xorshift32(&rng);
    uint32_t b = xorshift32(&rng);
    uint32_t op = step & 0xFu;
    uint32_t res = 0u;
    uint32_t idx = (a ^ b) & 15u;

    /* Produce bounded non-NaN/non-Inf floats from integer inputs */
    int32_t ia = (int32_t)(a & 0x0FFFu) - 2048;
    int32_t ib = (int32_t)(b & 0x0FFFu) - 2048;
    if (ib == 0) ib = 1;

    switch (op) {
      case 0u:
        __asm__ volatile("sh1add %0, %1, %2" : "=r"(res) : "r"(a), "r"(b));
        break;
      case 1u:
        __asm__ volatile("sh2add %0, %1, %2" : "=r"(res) : "r"(a), "r"(b));
        break;
      case 2u:
        __asm__ volatile("sh3add %0, %1, %2" : "=r"(res) : "r"(a), "r"(b));
        break;
      case 3u:
        __asm__ volatile("andn %0, %1, %2" : "=r"(res) : "r"(a), "r"(b));
        break;
      case 4u:
        __asm__ volatile("clz %0, %1" : "=r"(res) : "r"(a));
        break;
      case 5u:
        __asm__ volatile("cpop %0, %1" : "=r"(res) : "r"(b));
        break;
      case 6u:
        __asm__ volatile("rol %0, %1, %2" : "=r"(res) : "r"(a), "r"(b));
        break;
      case 7u:
        __asm__ volatile("rev8 %0, %1" : "=r"(res) : "r"(a));
        break;
      case 8u:
        __asm__ volatile("bset %0, %1, %2" : "=r"(res) : "r"(a), "r"(b));
        break;
      case 9u:
        __asm__ volatile("bext %0, %1, %2" : "=r"(res) : "r"(a), "r"(b));
        break;
      case 10u:
        __asm__ volatile("mulh %0, %1, %2" : "=r"(res) : "r"(a), "r"(b));
        break;
      case 11u: {
        uint32_t d = (step % 48u == 11u) ? 0u : b;
        __asm__ volatile("divu %0, %1, %2" : "=r"(res) : "r"(a), "r"(d));
        break;
      }
      case 12u: {
        /* FP add/sub/mul + compressed C.FLW/C.FSW (rs1' must be s0-s1/a0-a5) */
        register uintptr_t fptr __asm__("a5") = (uintptr_t)&g_fbuf[idx];
        __asm__ volatile(
            "fcvt.s.w fa0, %1\n"
            "fcvt.s.w fa1, %2\n"
            "fadd.s fa2, fa0, fa1\n"
            ".option push\n.option rvc\n"
            "c.fsw fa2, 0(%3)\n"
            "c.flw fa3, 0(%3)\n"
            ".option pop\n"
            "fmv.x.w %0, fa3\n"
            : "=r"(res)
            : "r"(ia), "r"(ib), "r"(fptr)
            : "fa0", "fa1", "fa2", "fa3", "memory");
        break;
      }
      case 13u:
        /* FP fmadd + compressed C.FLWSP/C.FSWSP */
        __asm__ volatile(
            "fcvt.s.w ft0, %1\n"
            "fcvt.s.w ft1, %2\n"
            "fmadd.s ft2, ft0, ft1, ft0\n"
            "addi sp, sp, -16\n"
            ".option push\n.option rvc\n"
            "c.fswsp ft2, 0(sp)\n"
            "c.flwsp ft3, 0(sp)\n"
            ".option pop\n"
            "fmv.x.w %0, ft3\n"
            "addi sp, sp, 16\n"
            : "=r"(res)
            : "r"(ia), "r"(ib)
            : "ft0", "ft1", "ft2", "ft3", "memory");
        break;
      case 14u:
        /* FP fmin/fmax/fclass/feq */
        __asm__ volatile(
            "fcvt.s.w ft0, %1\n"
            "fcvt.s.w ft1, %2\n"
            "fmax.s ft2, ft0, ft1\n"
            "fclass.s %0, ft2\n"
            : "=r"(res)
            : "r"(ia), "r"(ib)
            : "ft0", "ft1", "ft2");
        break;
      default: {
        uint32_t m_idx = (a ^ b) & 31u;
        __asm__ volatile("binv %0, %1, %2" : "=r"(res) : "r"(g_mem[m_idx]), "r"(step));
        g_mem[m_idx] = res ^ acc;
        break;
      }
    }

    acc = ((acc << 7) | (acc >> 25)) ^ res ^ step;
  }

  for (int i = 0; i < 32; ++i) {
    acc = (acc * 33u) ^ g_mem[i];
  }
  for (int i = 0; i < 16; ++i) {
    acc = (acc * 17u) ^ g_fbuf[i];
  }

  if (acc == 0u) {
    rv_fail(RAND_NAME, 1u);
    return 1;
  }
  rv_pass(RAND_NAME, acc);
  return 0;
}
