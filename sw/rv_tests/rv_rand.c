// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0

#include "rv_test_common.h"

#ifndef RAND_SEED
#define RAND_SEED 0x13572468u
#endif

#ifndef RAND_NAME
#define RAND_NAME "RAND"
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

static uint32_t g_mem[32];

int main(void) {
  rv_uart_init();
  uint32_t rng = RAND_SEED;
  uint32_t acc = 0x2468ACE1u;

  for (int i = 0; i < 32; ++i) {
    g_mem[i] = xorshift32(&rng);
  }

  for (uint32_t step = 0u; step < 180u; ++step) {
    uint32_t a = xorshift32(&rng);
    uint32_t b = xorshift32(&rng);
    uint32_t op = step & 0xFu;
    uint32_t res = 0u;
    uint32_t idx = (a ^ b) & 31u;

    switch (op) {
      case 0u:
        res = a + b;
        break;
      case 1u:
        res = a - b;
        break;
      case 2u:
        res = (a ^ b) | (a & 0x0F0F0F0Fu);
        break;
      case 3u:
        res = (a << (b & 31u)) ^ (b >> (a & 31u));
        break;
      case 4u:
        res = (uint32_t)((int32_t)a >> (b & 31u));
        break;
      case 5u:
        res = ((int32_t)a < (int32_t)b) ? (a + 1u) : (b - 1u);
        break;
      case 6u:
        __asm__ volatile("mul %0, %1, %2" : "=r"(res) : "r"(a), "r"(b));
        break;
      case 7u:
        __asm__ volatile("mulh %0, %1, %2" : "=r"(res) : "r"(a), "r"(b));
        break;
      case 8u:
        __asm__ volatile("mulhsu %0, %1, %2" : "=r"(res) : "r"(a), "r"(b));
        break;
      case 9u:
        __asm__ volatile("mulhu %0, %1, %2" : "=r"(res) : "r"(a), "r"(b));
        break;
      case 10u: {
        uint32_t d = (step % 48u == 10u) ? 0u : b;
        __asm__ volatile("div %0, %1, %2" : "=r"(res) : "r"(a), "r"(d));
        break;
      }
      case 11u: {
        uint32_t d = (step % 48u == 11u) ? 0u : b;
        __asm__ volatile("divu %0, %1, %2" : "=r"(res) : "r"(a), "r"(d));
        break;
      }
      case 12u: {
        uint32_t d = (step % 48u == 12u) ? 0u : b;
        __asm__ volatile("rem %0, %1, %2" : "=r"(res) : "r"(a), "r"(d));
        break;
      }
      case 13u: {
        uint32_t d = (step % 48u == 13u) ? 0u : b;
        __asm__ volatile("remu %0, %1, %2" : "=r"(res) : "r"(a), "r"(d));
        break;
      }
      case 14u: {
        volatile uint8_t *bp = (volatile uint8_t *)(void *)g_mem;
        volatile int8_t *sbp = (volatile int8_t *)(void *)g_mem;
        bp[(idx * 4u) & 127u] = (uint8_t)a;
        res = (uint32_t)(int32_t)sbp[((idx * 4u) + 1u) & 127u] ^ bp[(idx * 4u) & 127u];
        break;
      }
      default: {
        volatile uint16_t *hp = (volatile uint16_t *)(void *)g_mem;
        volatile int16_t *shp = (volatile int16_t *)(void *)g_mem;
        hp[(idx * 2u) & 63u] = (uint16_t)b;
        res = (uint32_t)(int32_t)shp[((idx * 2u) + 1u) & 63u] + g_mem[idx];
        g_mem[idx] = res ^ acc;
        break;
      }
    }

    acc = ((acc << 7) | (acc >> 25)) ^ res ^ step;
  }

  /* Fold memory array into final digest */
  for (int i = 0; i < 32; ++i) {
    acc = (acc * 33u) ^ g_mem[i];
  }

  if (acc == 0u) {
    rv_fail(RAND_NAME, 1u);
    return 1;
  }
  rv_pass(RAND_NAME, acc);
  return 0;
}
