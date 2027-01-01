// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0

#include <stdint.h>

#define UART0_BASE   0x40020000u
#define UART0_THR    (*(volatile uint32_t *)(UART0_BASE + 0x00u))
#define UART0_DLL    (*(volatile uint32_t *)(UART0_BASE + 0x00u))
#define UART0_DLM    (*(volatile uint32_t *)(UART0_BASE + 0x04u))
#define UART0_LCR    (*(volatile uint32_t *)(UART0_BASE + 0x0Cu))
#define UART0_LSR    (*(volatile uint32_t *)(UART0_BASE + 0x14u))

#define TIMER0_BASE      0x40000000u
#define TIMER0_CFG       (*(volatile uint32_t *)(TIMER0_BASE + 0x00u))
#define TIMER0_CNT       (*(volatile uint32_t *)(TIMER0_BASE + 0x04u))
#define TIMER0_RELOAD    (*(volatile uint32_t *)(TIMER0_BASE + 0x08u))
#define TIMER0_IRQ_STAT  (*(volatile uint32_t *)(TIMER0_BASE + 0x0Cu))

#define CLINT_BASE        0x48000000u
#define CLINT_MTIMECMP_LO (*(volatile uint32_t *)(CLINT_BASE + 0x4000u))
#define CLINT_MTIMECMP_HI (*(volatile uint32_t *)(CLINT_BASE + 0x4004u))
#define CLINT_MTIME_LO    (*(volatile uint32_t *)(CLINT_BASE + 0xBFF8u))
#define CLINT_MTIME_HI    (*(volatile uint32_t *)(CLINT_BASE + 0xBFFCu))

#define IRQ_CTRL_BASE     0x4C000000u

#define SENTINEL_ADDR     (*(volatile uint32_t *)0x20007FF0u)
#define DETAIL_ADDR       (*(volatile uint32_t *)0x20007FF4u)
#define PASS_SENTINEL     0x600D0000u
#define FAIL_SENTINEL     0xBAD00000u

#define CLINT_TIMER_IRQ_ID   7u
#define TIMER0_SOC_IRQ_IDX   3u
#define TIMER0_CLIC_IRQ_ID   (16u + TIMER0_SOC_IRQ_IDX)
#define TIMER0_PLIC_SRC_ID   (TIMER0_SOC_IRQ_IDX + 1u)

static volatile uint32_t g_clint_hits = 0u;
static volatile uint32_t g_timer0_hits = 0u;
static volatile uint32_t g_data_check = 0x12345678u;
static volatile uint32_t g_bss_check;
static volatile uint8_t  g_scratch[16];

static inline uint32_t csr_read_mcause(void) {
  uint32_t v;
  __asm__ volatile("csrr %0, mcause" : "=r"(v));
  return v;
}

static inline void csr_write_mie(uint32_t v) {
  __asm__ volatile("csrw mie, %0" : : "r"(v));
}

static inline void csr_set_mstatus_mie(void) {
  __asm__ volatile("csrsi mstatus, 8");
}

static inline void csr_clr_mstatus_mie(void) {
  __asm__ volatile("csrci mstatus, 8");
}

static inline void csr_write_mtvt(uint32_t v) {
  __asm__ volatile("csrw 0x307, %0" : : "r"(v));
}

extern uint32_t _clic_vt[];

static void uart_init(void) {
  UART0_LCR = 0x83u; /* DLAB=1, 8N1 */
  UART0_DLL = 16u;
  UART0_DLM = 0u;
  UART0_LCR = 0x03u; /* DLAB=0, 8N1 */
}

static void uart_putc(char c) {
  while ((UART0_LSR & 0x20u) == 0u) {
  }
  UART0_THR = (uint32_t)(uint8_t)c;
}

static void uart_puts(const char *s) {
  while (*s != '\0') {
    uart_putc(*s++);
  }
}

static void uart_put_hex(uint32_t v) {
  static const char hex[] = "0123456789ABCDEF";
  for (int i = 28; i >= 0; i -= 4) {
    uart_putc(hex[(v >> i) & 0xFu]);
  }
}

static void clint_disable_cmp(void) {
  CLINT_MTIMECMP_HI = 0xFFFFFFFFu;
  CLINT_MTIMECMP_LO = 0xFFFFFFFFu;
}

void rv_trap_handler(void) {
  uint32_t mcause = csr_read_mcause();
  if ((mcause & 0x80000000u) == 0u) {
    return;
  }
  uint32_t id = mcause & 0xFFFu;
#if defined(RV_USE_CLIC)
  if (id == CLINT_TIMER_IRQ_ID) {
    g_clint_hits++;
    clint_disable_cmp();
  } else if (id == TIMER0_CLIC_IRQ_ID) {
    g_timer0_hits++;
    TIMER0_IRQ_STAT = 1u;
    TIMER0_CFG = 0u;
  }
#else
  if (id == CLINT_TIMER_IRQ_ID) {
    g_clint_hits++;
    clint_disable_cmp();
  } else if (id == 11u) {
    volatile uint32_t *plic_claim = (volatile uint32_t *)(IRQ_CTRL_BASE + 0x200004u);
    uint32_t claim = *plic_claim;
    if (claim == TIMER0_PLIC_SRC_ID) {
      g_timer0_hits++;
      TIMER0_IRQ_STAT = 1u;
      TIMER0_CFG = 0u;
    }
    if (claim != 0u) {
      *plic_claim = claim;
    }
  }
#endif
}

static int test_alu_mul_div(void) {
  volatile int32_t a = 12345;
  volatile int32_t b = -77;
  volatile uint32_t ua = 0x80000003u;
  volatile uint32_t ub = 5u;
  volatile int32_t z = 0;
  volatile int32_t imin = (int32_t)0x80000000u;
  volatile int32_t neg1 = -1;

  int32_t prod = a * b;
  if (prod != -950565) return 0;

  int32_t q = a / b;
  int32_t r = a % b;
  if (q != -160 || r != 25) return 0;

  uint32_t uq = ua / ub;
  uint32_t ur = ua % ub;
  if (uq != 0x1999999Au || ur != 1u) return 0;

  /* RV32M divide-by-zero and signed overflow corner cases */
  int32_t q_div0;
  int32_t r_div0;
  int32_t q_ovf;
  int32_t r_ovf;
  __asm__ volatile("div %0, %1, %2" : "=r"(q_div0) : "r"(a), "r"(z));
  __asm__ volatile("rem %0, %1, %2" : "=r"(r_div0) : "r"(a), "r"(z));
  __asm__ volatile("div %0, %1, %2" : "=r"(q_ovf) : "r"(imin), "r"(neg1));
  __asm__ volatile("rem %0, %1, %2" : "=r"(r_ovf) : "r"(imin), "r"(neg1));
  if (q_div0 != -1 || r_div0 != a || q_ovf != imin || r_ovf != 0) return 0;

  /* Compressed-friendly loop */
  uint32_t acc = 0u;
  for (uint32_t i = 1u; i <= 10u; ++i) {
    acc += i;
  }
  if (acc != 55u) return 0;

  return 1;
}

static int test_sram_rw(void) {
  if (g_data_check != 0x12345678u || g_bss_check != 0u) return 0;
  g_scratch[0] = 0xAAu;
  g_scratch[1] = 0x55u;
  g_scratch[2] = 0xF0u;
  g_scratch[3] = 0x0Fu;
  volatile uint32_t *w = (volatile uint32_t *)(void *)g_scratch;
  if (*w != 0x0FF055AAu) return 0;
  volatile int8_t *sb = (volatile int8_t *)(void *)g_scratch;
  if ((int32_t)sb[0] != -86) return 0;
  volatile uint16_t *uh = (volatile uint16_t *)(void *)g_scratch;
  if (uh[1] != 0x0FF0u) return 0;
  return 1;
}

static int test_irqs(void) {
  clint_disable_cmp();
  TIMER0_CFG = 0u;
  TIMER0_IRQ_STAT = 1u;

#if defined(RV_USE_CLIC)
  /* Configure CLIC: direct non-SHV to mtvec via attr=0x00, nlbits=4 */
  volatile uint32_t *clic_cfg = (volatile uint32_t *)(IRQ_CTRL_BASE + 0x0000u);
  volatile uint32_t *clic_int_clint =
      (volatile uint32_t *)(IRQ_CTRL_BASE + 0x1000u + 4u * CLINT_TIMER_IRQ_ID);
  volatile uint32_t *clic_int_tmr0 =
      (volatile uint32_t *)(IRQ_CTRL_BASE + 0x1000u + 4u * TIMER0_CLIC_IRQ_ID);
  csr_write_mtvt((uint32_t)_clic_vt);
  *clic_cfg = 0x00000008u; /* nlbits = 4 (bits [4:1]) */
  /* Byte layout: {ctl[31:24], attr[23:16], ie[15:8], ip[7:0]} */
  *clic_int_clint = 0xF0000100u; /* ctl=0xF0, attr=0x00 (level, non-SHV), ie=1 */
  *clic_int_tmr0  = 0xE0010100u; /* ctl=0xE0, attr=0x01 (level, SHV), ie=1 */
#else
  volatile uint32_t *plic_prio_tmr0 =
      (volatile uint32_t *)(IRQ_CTRL_BASE + 0x0004u + 4u * (TIMER0_PLIC_SRC_ID - 1u));
  volatile uint32_t *plic_en0 = (volatile uint32_t *)(IRQ_CTRL_BASE + 0x2000u);
  volatile uint32_t *plic_thr = (volatile uint32_t *)(IRQ_CTRL_BASE + 0x200000u);
  *plic_prio_tmr0 = 3u;
  *plic_en0 = (1u << TIMER0_PLIC_SRC_ID);
  *plic_thr = 0u;
  csr_write_mie((1u << 7) | (1u << 11)); /* MTIE | MEIE */
#endif

  csr_set_mstatus_mie();

  /* Trigger CLINT timer IRQ */
  uint32_t now = CLINT_MTIME_LO;
  CLINT_MTIMECMP_HI = 0u;
  CLINT_MTIMECMP_LO = now + 20u;
  for (uint32_t spin = 0u; spin < 2000u && g_clint_hits == 0u; ++spin) {
  }

  /* Trigger APB Timer0 IRQ routed through CLIC/PLIC */
  TIMER0_RELOAD = 0u;
  TIMER0_CNT = 12u;
  TIMER0_CFG = 0x5u; /* EN | IRQ_EN */
  for (uint32_t spin = 0u; spin < 2000u && g_timer0_hits == 0u; ++spin) {
  }

  csr_clr_mstatus_mie();
  return (g_clint_hits != 0u) && (g_timer0_hits != 0u);
}

int main(void) {
  uint32_t flags = 0u;
  uart_init();
  uart_puts("MGVL:");

  if (test_alu_mul_div()) {
    flags |= 1u;
    uart_puts("M");
  }
  if (test_sram_rw()) {
    flags |= 2u;
    uart_puts("S");
  }
  if (test_irqs()) {
    flags |= 4u;
    uart_puts("I");
  }

  DETAIL_ADDR = flags;
  if (flags == 7u) {
    uart_puts(" PASS\n");
    SENTINEL_ADDR = PASS_SENTINEL;
  } else {
    uart_puts(" FAIL ");
    uart_put_hex(flags);
    uart_puts("\n");
    SENTINEL_ADDR = FAIL_SENTINEL | flags;
  }

  return 0;
}
