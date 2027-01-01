// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0

#include "rv_test_common.h"

void rv_trap_handler(void) {
  rv_fail("BITMANIP", 0xEE00u);
  while (1) {
  }
}

static inline uint32_t run_rr_insn(uint32_t a, uint32_t b, uint32_t which) {
  uint32_t r = 0u;
  switch (which) {
    case 0u:  __asm__ volatile("sh1add %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); break;
    case 1u:  __asm__ volatile("sh2add %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); break;
    case 2u:  __asm__ volatile("sh3add %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); break;
    case 3u:  __asm__ volatile("andn %0, %1, %2"   : "=r"(r) : "r"(a), "r"(b)); break;
    case 4u:  __asm__ volatile("orn %0, %1, %2"    : "=r"(r) : "r"(a), "r"(b)); break;
    case 5u:  __asm__ volatile("xnor %0, %1, %2"   : "=r"(r) : "r"(a), "r"(b)); break;
    case 6u:  __asm__ volatile("max %0, %1, %2"    : "=r"(r) : "r"(a), "r"(b)); break;
    case 7u:  __asm__ volatile("maxu %0, %1, %2"   : "=r"(r) : "r"(a), "r"(b)); break;
    case 8u:  __asm__ volatile("min %0, %1, %2"    : "=r"(r) : "r"(a), "r"(b)); break;
    case 9u:  __asm__ volatile("minu %0, %1, %2"   : "=r"(r) : "r"(a), "r"(b)); break;
    case 10u: __asm__ volatile("rol %0, %1, %2"    : "=r"(r) : "r"(a), "r"(b)); break;
    case 11u: __asm__ volatile("ror %0, %1, %2"    : "=r"(r) : "r"(a), "r"(b)); break;
    case 12u: __asm__ volatile("bclr %0, %1, %2"   : "=r"(r) : "r"(a), "r"(b)); break;
    case 13u: __asm__ volatile("bext %0, %1, %2"   : "=r"(r) : "r"(a), "r"(b)); break;
    case 14u: __asm__ volatile("binv %0, %1, %2"   : "=r"(r) : "r"(a), "r"(b)); break;
    case 15u: __asm__ volatile("bset %0, %1, %2"   : "=r"(r) : "r"(a), "r"(b)); break;
    default: break;
  }
  return r;
}

static uint32_t test_zba(void) {
  const uint32_t a = 0x12345678u;
  const uint32_t b = 0x0F0F0F0Fu;
  if (run_rr_insn(a, b, 0u) != ((a << 1) + b)) return 1u;
  if (run_rr_insn(a, b, 1u) != ((a << 2) + b)) return 2u;
  if (run_rr_insn(a, b, 2u) != ((a << 3) + b)) return 3u;
  if (run_rr_insn(0x80000001u, 0xFFFFFFFFu, 0u) != 1u) return 4u;
  if (run_rr_insn(0x40000003u, 0x11111111u, 1u) != 0x1111111Du) return 5u;
  if (run_rr_insn(0x20000005u, 0x00000007u, 2u) != 0x0000002Fu) return 6u;
  return 0u;
}

static uint32_t test_zbb(void) {
  const uint32_t a = 0xA5C300F0u;
  const uint32_t b = 0x0F0FF00Fu;
  uint32_t r = 0u;

  if (run_rr_insn(a, b, 3u) != (a & ~b)) return 10u;
  if (run_rr_insn(a, b, 4u) != (a | ~b)) return 11u;
  if (run_rr_insn(a, b, 5u) != ~(a ^ b)) return 12u;

  __asm__ volatile("clz %0, %1" : "=r"(r) : "r"(0x00000000u));
  if (r != 32u) return 13u;
  __asm__ volatile("clz %0, %1" : "=r"(r) : "r"(0x80000000u));
  if (r != 0u) return 14u;
  __asm__ volatile("clz %0, %1" : "=r"(r) : "r"(0x00104000u));
  if (r != 11u) return 15u;

  __asm__ volatile("ctz %0, %1" : "=r"(r) : "r"(0x00000000u));
  if (r != 32u) return 16u;
  __asm__ volatile("ctz %0, %1" : "=r"(r) : "r"(0x00000001u));
  if (r != 0u) return 17u;
  __asm__ volatile("ctz %0, %1" : "=r"(r) : "r"(0x00104000u));
  if (r != 14u) return 18u;

  __asm__ volatile("cpop %0, %1" : "=r"(r) : "r"(0x00000000u));
  if (r != 0u) return 19u;
  __asm__ volatile("cpop %0, %1" : "=r"(r) : "r"(0xFFFFFFFFu));
  if (r != 32u) return 20u;
  __asm__ volatile("cpop %0, %1" : "=r"(r) : "r"(0xA55A0F01u));
  if (r != 13u) return 21u;

  if (run_rr_insn(0xFFFFFFFEu, 5u, 6u) != 5u) return 22u;
  if (run_rr_insn(0xFFFFFFFEu, 5u, 7u) != 0xFFFFFFFEu) return 23u;
  if (run_rr_insn(0xFFFFFFFEu, 5u, 8u) != 0xFFFFFFFEu) return 24u;
  if (run_rr_insn(0xFFFFFFFEu, 5u, 9u) != 5u) return 25u;

  __asm__ volatile("sext.b %0, %1" : "=r"(r) : "r"(0x12345680u));
  if (r != 0xFFFFFF80u) return 26u;
  __asm__ volatile("sext.b %0, %1" : "=r"(r) : "r"(0x1234567Fu));
  if (r != 0x0000007Fu) return 27u;

  __asm__ volatile("sext.h %0, %1" : "=r"(r) : "r"(0x12348001u));
  if (r != 0xFFFF8001u) return 28u;
  __asm__ volatile("sext.h %0, %1" : "=r"(r) : "r"(0x12347FFEu));
  if (r != 0x00007FFEu) return 29u;

  __asm__ volatile("zext.h %0, %1" : "=r"(r) : "r"(0xDEAD1234u));
  if (r != 0x00001234u) return 30u;

  if (run_rr_insn(0x12345678u, 4u, 10u) != 0x23456781u) return 31u;
  if (run_rr_insn(0x12345678u, 0u, 10u) != 0x12345678u) return 32u;
  if (run_rr_insn(0x12345678u, 4u, 11u) != 0x81234567u) return 33u;
  if (run_rr_insn(0x12345678u, 32u, 11u) != 0x12345678u) return 34u;

  __asm__ volatile("rori %0, %1, 8" : "=r"(r) : "r"(0x12345678u));
  if (r != 0x78123456u) return 35u;
  __asm__ volatile("rori %0, %1, 0" : "=r"(r) : "r"(0x12345678u));
  if (r != 0x12345678u) return 36u;
  __asm__ volatile("rori %0, %1, 31" : "=r"(r) : "r"(0x80000001u));
  if (r != 0x00000003u) return 37u;

  __asm__ volatile("orc.b %0, %1" : "=r"(r) : "r"(0x00018000u));
  if (r != 0x00FFFF00u) return 38u;
  __asm__ volatile("orc.b %0, %1" : "=r"(r) : "r"(0x00000000u));
  if (r != 0x00000000u) return 39u;

  __asm__ volatile("rev8 %0, %1" : "=r"(r) : "r"(0x12345678u));
  if (r != 0x78563412u) return 40u;

  return 0u;
}

static uint32_t ref_clmul_lo(uint32_t a, uint32_t b) {
  uint32_t acc = 0u;
  for (uint32_t i = 0u; i < 32u; ++i) {
    if ((b >> i) & 1u) acc ^= (a << i);
  }
  return acc;
}

static uint32_t ref_clmul_hi(uint32_t a, uint32_t b) {
  uint64_t acc = 0u;
  for (uint32_t i = 0u; i < 32u; ++i) {
    if ((b >> i) & 1u) acc ^= ((uint64_t)a << i);
  }
  return (uint32_t)(acc >> 32u);
}

static uint32_t ref_clmulr(uint32_t a, uint32_t b) {
  uint32_t acc = 0u;
  for (uint32_t i = 0u; i < 32u; ++i) {
    if ((a >> i) & 1u) acc ^= (b >> (31u - i));
  }
  return acc;
}

static uint32_t test_zbc(void) {
  static const uint32_t kA[] = {
      0x00000000u, 0x00000001u, 0x80000000u, 0xFFFFFFFFu, 0x12345678u, 0xA5A55A5Au
  };
  static const uint32_t kB[] = {
      0x00000000u, 0x00000001u, 0x80000000u, 0xFFFFFFFFu, 0x0F0F0F0Fu, 0xDEADBEEFu
  };
  uint32_t r = 0u;
  for (uint32_t i = 0u; i < 6u; ++i) {
    uint32_t a = kA[i];
    uint32_t b = kB[i];
    __asm__ volatile("clmul %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    if (r != ref_clmul_lo(a, b)) return 70u + i;
    __asm__ volatile("clmulh %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    if (r != ref_clmul_hi(a, b)) return 80u + i;
    __asm__ volatile("clmulr %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    if (r != ref_clmulr(a, b)) return 90u + i;
  }
  return 0u;
}

static uint32_t test_zbs(void) {
  uint32_t v = 0xA55A00FFu;
  uint32_t r = 0u;

  if (run_rr_insn(v, 3u, 12u) != (v & ~(1u << 3))) return 50u;
  if (run_rr_insn(v, 35u, 12u) != (v & ~(1u << 3))) return 51u;
  if (run_rr_insn(v, 31u, 13u) != 1u) return 52u;
  if (run_rr_insn(v, 8u, 13u) != 0u) return 53u;
  if (run_rr_insn(v, 16u, 14u) != (v ^ (1u << 16))) return 54u;
  if (run_rr_insn(v, 15u, 15u) != (v | (1u << 15))) return 55u;

  __asm__ volatile("bclri %0, %1, 7" : "=r"(r) : "r"(v));
  if (r != (v & ~(1u << 7))) return 56u;
  __asm__ volatile("bexti %0, %1, 30" : "=r"(r) : "r"(v));
  if (r != 0u) return 57u;
  __asm__ volatile("bexti %0, %1, 29" : "=r"(r) : "r"(v));
  if (r != 1u) return 58u;
  __asm__ volatile("binvi %0, %1, 12" : "=r"(r) : "r"(v));
  if (r != (v ^ (1u << 12))) return 59u;
  __asm__ volatile("bseti %0, %1, 11" : "=r"(r) : "r"(v));
  if (r != (v | (1u << 11))) return 60u;

  return 0u;
}

int main(void) {
  rv_uart_init();
  uint32_t rc = test_zba();
  if (rc != 0u) {
    rv_fail("BITMANIP", rc);
    return 1;
  }
  rc = test_zbb();
  if (rc != 0u) {
    rv_fail("BITMANIP", rc);
    return 1;
  }
  rc = test_zbs();
  if (rc != 0u) {
    rv_fail("BITMANIP", rc);
    return 1;
  }
  rc = test_zbc();
  if (rc != 0u) {
    rv_fail("BITMANIP", rc);
    return 1;
  }
  rv_pass("BITMANIP", 0x0Fu);
  return 0;
}
