// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0

#include "rv_test_common.h"

static volatile uint32_t g_trap_hits = 0u;
static volatile uint32_t g_last_cause = 0xFFFFFFFFu;
static volatile uint32_t g_last_tval = 0u;
static volatile uint32_t g_last_mepc = 0u;

static inline uint32_t csr_read_mcause(void) {
  uint32_t v;
  __asm__ volatile("csrr %0, mcause" : "=r"(v));
  return v;
}

static inline uint32_t csr_read_mtval(void) {
  uint32_t v;
  __asm__ volatile("csrr %0, mtval" : "=r"(v));
  return v;
}

static inline uint32_t csr_read_mepc(void) {
  uint32_t v;
  __asm__ volatile("csrr %0, mepc" : "=r"(v));
  return v;
}

static inline void csr_write_mepc(uint32_t v) {
  __asm__ volatile("csrw mepc, %0" : : "r"(v));
}

void rv_trap_handler(void) {
  uint32_t mcause = csr_read_mcause();
  uint32_t mepc = csr_read_mepc();
  uint32_t mtval = csr_read_mtval();
  g_last_cause = mcause;
  g_last_tval = mtval;
  g_last_mepc = mepc;
  g_trap_hits++;

  if ((mcause & 0x80000000u) == 0u) {
    uint16_t hw = *(const volatile uint16_t *)(uintptr_t)mepc;
    uint32_t step = ((hw & 0x3u) != 0x3u) ? 2u : 4u;
    csr_write_mepc(mepc + step);
  }
}

static uint32_t g_buf[16];

static uint32_t test_byte_half_word(void) {
  volatile uint8_t *b = (volatile uint8_t *)(void *)g_buf;
  volatile int8_t *sb = (volatile int8_t *)(void *)g_buf;
  volatile uint16_t *h = (volatile uint16_t *)(void *)g_buf;
  volatile int16_t *sh = (volatile int16_t *)(void *)g_buf;
  volatile uint32_t *w = (volatile uint32_t *)(void *)g_buf;

  for (int i = 0; i < 16; ++i) {
    w[i] = 0u;
  }

  /* SB / LB / LBU across all byte lanes */
  b[0] = 0x81u;
  b[1] = 0x7Fu;
  b[2] = 0xFEu;
  b[3] = 0x05u;
  if (w[0] != 0x05FE7F81u) return 1u;
  if (b[0] != 0x81u || b[1] != 0x7Fu || b[2] != 0xFEu || b[3] != 0x05u) return 2u;
  if ((int32_t)sb[0] != -127) return 3u;
  if ((int32_t)sb[1] != 127) return 4u;
  if ((int32_t)sb[2] != -2) return 5u;
  if ((int32_t)sb[3] != 5) return 6u;

  /* SH / LH / LHU across both halfword lanes */
  h[2] = 0x8001u;
  h[3] = 0x7FFEu;
  if (w[1] != 0x7FFE8001u) return 7u;
  if (h[2] != 0x8001u || h[3] != 0x7FFEu) return 8u;
  if ((int32_t)sh[2] != -32767) return 9u;
  if ((int32_t)sh[3] != 32766) return 10u;

  /* Back-to-back SW / LW and load-use forwarding */
  w[2] = 0xDEADBEEFu;
  w[3] = 0xCAFEBABEu;
  uint32_t r0 = w[2];
  uint32_t r1 = w[3];
  if ((r0 ^ r1) != (0xDEADBEEFu ^ 0xCAFEBABEu)) return 11u;

  /* Explicit asm offsets (positive and negative) */
  uint32_t base = (uint32_t)(uintptr_t)&g_buf[8];
  uint32_t v;
  __asm__ volatile(
      "li t0, 0x11223344\n"
      "sw t0, -4(%1)\n"
      "sb t0, 0(%1)\n"
      "sh t0, 2(%1)\n"
      "lw %0, -4(%1)\n"
      : "=r"(v)
      : "r"(base)
      : "t0", "memory");
  if (v != 0x11223344u) return 12u;
  if (g_buf[8] != 0x33440044u) return 13u;

  return 0u;
}

static uint32_t test_misaligned_traps(void) {
  uint32_t base = (uint32_t)(uintptr_t)&g_buf[12];
  g_buf[12] = 0xA5A55A5Au;
  g_trap_hits = 0u;

  /* Misaligned LH */
  uint32_t tmp = 0u;
  __asm__ volatile(".option push\n.option norvc\nlh %0, 1(%1)\n.option pop\n"
                   : "=r"(tmp) : "r"(base));
  if (g_trap_hits != 1u || (g_last_cause & 0xFFFu) != 4u || g_last_tval != (base + 1u)) return 20u;

  /* Misaligned LW */
  __asm__ volatile(".option push\n.option norvc\nlw %0, 2(%1)\n.option pop\n"
                   : "=r"(tmp) : "r"(base));
  if (g_trap_hits != 2u || (g_last_cause & 0xFFFu) != 4u || g_last_tval != (base + 2u)) return 21u;

  /* Misaligned SH */
  __asm__ volatile(".option push\n.option norvc\nsh %0, 1(%1)\n.option pop\n"
                   : : "r"(0x1234u), "r"(base) : "memory");
  if (g_trap_hits != 3u || (g_last_cause & 0xFFFu) != 6u || g_last_tval != (base + 1u)) return 22u;

  /* Misaligned SW */
  __asm__ volatile(".option push\n.option norvc\nsw %0, 3(%1)\n.option pop\n"
                   : : "r"(0x5678u), "r"(base) : "memory");
  if (g_trap_hits != 4u || (g_last_cause & 0xFFFu) != 6u || g_last_tval != (base + 3u)) return 23u;

  /* Verify faulting stores did not corrupt memory */
  if (g_buf[12] != 0xA5A55A5Au) return 24u;

  return 0u;
}

int main(void) {
  rv_uart_init();
  uint32_t rc = test_byte_half_word();
  if (rc != 0u) {
    rv_fail("LSU", rc);
    return 1;
  }
  rc = test_misaligned_traps();
  if (rc != 0u) {
    rv_fail("LSU", rc);
    return 1;
  }
  rv_pass("LSU", 0x03u);
  return 0;
}
