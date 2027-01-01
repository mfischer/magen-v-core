// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0

#ifndef RV_TEST_COMMON_H
#define RV_TEST_COMMON_H

#include <stdint.h>

#define RV_UART0_BASE   0x40020000u
#define RV_UART0_THR    (*(volatile uint32_t *)(RV_UART0_BASE + 0x00u))
#define RV_UART0_DLL    (*(volatile uint32_t *)(RV_UART0_BASE + 0x00u))
#define RV_UART0_DLM    (*(volatile uint32_t *)(RV_UART0_BASE + 0x04u))
#define RV_UART0_LCR    (*(volatile uint32_t *)(RV_UART0_BASE + 0x0Cu))
#define RV_UART0_LSR    (*(volatile uint32_t *)(RV_UART0_BASE + 0x14u))

#define RV_SENTINEL_ADDR (*(volatile uint32_t *)0x20007FF0u)
#define RV_DETAIL_ADDR   (*(volatile uint32_t *)0x20007FF4u)
#define RV_PASS_SENTINEL 0x600D0000u
#define RV_FAIL_SENTINEL 0xBAD00000u

static inline void rv_uart_init(void) {
  RV_UART0_LCR = 0x83u; /* DLAB=1, 8N1 */
  RV_UART0_DLL = 16u;
  RV_UART0_DLM = 0u;
  RV_UART0_LCR = 0x03u; /* DLAB=0, 8N1 */
  RV_UART0_LSR = 0x60u; /* Ignored by RO hardware; seeds cosim memory model THRE|TEMT */
}

static inline void rv_uart_putc(char c) {
  while ((RV_UART0_LSR & 0x20u) == 0u) {
  }
  RV_UART0_THR = (uint32_t)(uint8_t)c;
}

static inline void rv_uart_puts(const char *s) {
  while (*s != '\0') {
    rv_uart_putc(*s++);
  }
}

static inline void rv_uart_put_hex(uint32_t v) {
  static const char hex[] = "0123456789ABCDEF";
  for (int i = 28; i >= 0; i -= 4) {
    rv_uart_putc(hex[(v >> i) & 0xFu]);
  }
}

static inline void rv_pass(const char *name, uint32_t detail) {
  RV_DETAIL_ADDR = detail;
  rv_uart_puts(name);
  rv_uart_puts(": PASS\n");
  RV_SENTINEL_ADDR = RV_PASS_SENTINEL;
}

static inline void rv_fail(const char *name, uint32_t code) {
  RV_DETAIL_ADDR = code;
  rv_uart_puts(name);
  rv_uart_puts(": FAIL ");
  rv_uart_put_hex(code);
  rv_uart_puts("\n");
  RV_SENTINEL_ADDR = RV_FAIL_SENTINEL | (code & 0xFFFFu);
}

#endif
