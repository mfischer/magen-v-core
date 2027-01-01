/* Copyright (c) 2026 Magen V Core Contributors */
/* SPDX-License-Identifier: Apache-2.0 */

/* Bare-metal RV32IMC startup for Magen V Lite V SoC */
  .section .text.init, "ax", @progbits
  .globl _start
  .align 2
_start:
  /* Initialize stack pointer */
  la sp, _stack_top

  /* Zero BSS */
  la t0, _bss_start
  la t1, _bss_end
1:
  bgeu t0, t1, 2f
  sw zero, 0(t0)
  addi t0, t0, 4
  j 1b
2:

  /* Copy initialized data from CODE to DATA */
  la t0, _data_start
  la t1, _data_end
  la t2, _data_lma
3:
  bgeu t0, t1, 4f
  lw t3, 0(t2)
  sw t3, 0(t0)
  addi t0, t0, 4
  addi t2, t2, 4
  j 3b
4:

  /* Set direct trap vector table to _trap_entry */
  la t0, _trap_entry
  csrw mtvec, t0

  call main

5:
  wfi
  j 5b

  /* 64-byte aligned trap handler saving caller-saved registers */
  .globl _trap_entry
  .align 6
_trap_entry:
  addi sp, sp, -64
  sw ra,  0(sp)
  sw t0,  4(sp)
  sw t1,  8(sp)
  sw t2, 12(sp)
  sw a0, 16(sp)
  sw a1, 20(sp)
  sw a2, 24(sp)
  sw a3, 28(sp)
  sw a4, 32(sp)
  sw a5, 36(sp)
  sw a6, 40(sp)
  sw a7, 44(sp)
  sw t3, 48(sp)
  sw t4, 52(sp)
  sw t5, 56(sp)
  sw t6, 60(sp)

  call rv_trap_handler

  lw ra,  0(sp)
  lw t0,  4(sp)
  lw t1,  8(sp)
  lw t2, 12(sp)
  lw a0, 16(sp)
  lw a1, 20(sp)
  lw a2, 24(sp)
  lw a3, 28(sp)
  lw a4, 32(sp)
  lw a5, 36(sp)
  lw a6, 40(sp)
  lw a7, 44(sp)
  lw t3, 48(sp)
  lw t4, 52(sp)
  lw t5, 56(sp)
  lw t6, 60(sp)
  addi sp, sp, 64
  mret

  /* Optional CLIC SHV vector table (64 entries, word-aligned) */
  .globl _clic_vt
  .align 6
_clic_vt:
  .rept 64
    .word _trap_entry
  .endr
