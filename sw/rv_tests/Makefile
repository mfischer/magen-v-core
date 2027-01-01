# Copyright (c) 2026 Magen V Core Contributors
# SPDX-License-Identifier: Apache-2.0

RV_GCC_DIR := ../../.tools/riscv-gcc/bin
RV_CC      ?= $(if $(wildcard $(RV_GCC_DIR)/riscv-none-elf-gcc),$(RV_GCC_DIR)/riscv-none-elf-gcc,/usr/bin/riscv64-linux-gnu-gcc)
RV_OBJCOPY ?= $(if $(wildcard $(RV_GCC_DIR)/riscv-none-elf-objcopy),$(RV_GCC_DIR)/riscv-none-elf-objcopy,/usr/bin/riscv64-linux-gnu-objcopy)
RV_OBJDUMP ?= $(if $(wildcard $(RV_GCC_DIR)/riscv-none-elf-objdump),$(RV_GCC_DIR)/riscv-none-elf-objdump,/usr/bin/riscv64-linux-gnu-objdump)

CFLAGS  := -march=rv32imc_zicsr_zicntr -mabi=ilp32 -O2 -Wall -Wextra \
           -nostdlib -nostartfiles -ffreestanding -fno-pic -fno-builtin \
           -static -Wl,-m,elf32lriscv -T link.ld

DET_ELFS := \
	rv_alu_shift.elf \
	rv_branch_jump.elf \
	rv_rvc.elf \
	rv_mul_div.elf \
	rv_lsu_mem.elf \
	rv_csr_trap.elf \
	rv_worlds.elf \
	rv_rand_s1.elf \
	rv_rand_s2.elf

BM_CFLAGS := -march=rv32imc_zba_zbb_zbc_zbs_zicsr_zicntr -mabi=ilp32 -O2 -Wall -Wextra \
             -nostdlib -nostartfiles -ffreestanding -fno-pic -fno-builtin \
             -static -Wl,-m,elf32lriscv -T link.ld

CFI_CFLAGS := -march=rv32imc_zicfilp_zicfiss_zicsr_zicntr -mabi=ilp32 -O2 -Wall -Wextra \
              -nostdlib -nostartfiles -ffreestanding -fno-pic -fno-builtin \
              -static -Wl,-m,elf32lriscv -T link.ld

FULL_CFLAGS := -march=rv32imfc_zba_zbb_zbs_zcb_zcmp_zicfilp_zicfiss_zicsr_zicntr_zifencei -mabi=ilp32f -O2 -Wall -Wextra \
               -nostdlib -nostartfiles -ffreestanding -fno-pic -fno-builtin \
               -static -Wl,-m,elf32lriscv -T link.ld

ZC_CFLAGS := -march=rv32imfc_zba_zbb_zbs_zcb_zcmp_zicfilp_zicfiss_zicsr_zicntr_zifencei -mabi=ilp32f -Os -Wall -Wextra \
             -nostdlib -nostartfiles -ffreestanding -fno-pic -fno-builtin \
             -static -Wl,-m,elf32lriscv -T link.ld

FULL_ELFS := \
	rv_bitmanip.elf \
	rv_fpu.elf \
	rv_zicfilp.elf \
	rv_zicfiss.elf \
	rv_icache.elf \
	rv_zc.elf \
	rv_full_rand_s1.elf \
	rv_full_rand_s2.elf

SMOKE_ELFS := rv_smoke_clic.elf rv_smoke_plic.elf
SMOKE_HEXS := rv_smoke_clic.hex rv_smoke_plic.hex

.PHONY: all full clean

all: $(SMOKE_ELFS) $(SMOKE_HEXS) $(DET_ELFS) $(FULL_ELFS)

full: $(FULL_ELFS)

rv_smoke_clic.elf: crt0.S rv_smoke.c link.ld
	$(RV_CC) $(CFLAGS) -DRV_USE_CLIC crt0.S rv_smoke.c -o $@

rv_smoke_plic.elf: crt0.S rv_smoke.c link.ld
	$(RV_CC) $(CFLAGS) -DRV_USE_PLIC crt0.S rv_smoke.c -o $@

rv_smoke_clic.hex: rv_smoke_clic.elf
	$(RV_OBJCOPY) -O verilog --verilog-data-width=4 $< $@

rv_smoke_plic.hex: rv_smoke_plic.elf
	$(RV_OBJCOPY) -O verilog --verilog-data-width=4 $< $@

rv_alu_shift.elf: crt0.S rv_alu_shift.c rv_test_common.h link.ld
	$(RV_CC) $(CFLAGS) crt0.S rv_alu_shift.c -o $@

rv_branch_jump.elf: crt0.S rv_branch_jump.c rv_test_common.h link.ld
	$(RV_CC) $(CFLAGS) crt0.S rv_branch_jump.c -o $@

rv_rvc.elf: crt0.S rv_rvc.c rv_test_common.h link.ld
	$(RV_CC) $(CFLAGS) crt0.S rv_rvc.c -o $@

rv_mul_div.elf: crt0.S rv_mul_div.c rv_test_common.h link.ld
	$(RV_CC) $(CFLAGS) crt0.S rv_mul_div.c -o $@

rv_lsu_mem.elf: crt0.S rv_lsu_mem.c rv_test_common.h link.ld
	$(RV_CC) $(CFLAGS) crt0.S rv_lsu_mem.c -o $@

rv_csr_trap.elf: crt0.S rv_csr_trap.c rv_test_common.h link.ld
	$(RV_CC) $(CFLAGS) crt0.S rv_csr_trap.c -o $@

rv_worlds.elf: crt0.S rv_worlds.c rv_test_common.h link.ld
	$(RV_CC) $(CFLAGS) crt0.S rv_worlds.c -o $@

rv_rand_s1.elf: crt0.S rv_rand.c rv_test_common.h link.ld
	$(RV_CC) $(CFLAGS) -DRAND_SEED=0x13572468u -DRAND_NAME=\"RAND_S1\" crt0.S rv_rand.c -o $@

rv_rand_s2.elf: crt0.S rv_rand.c rv_test_common.h link.ld
	$(RV_CC) $(CFLAGS) -DRAND_SEED=0x9E3779B9u -DRAND_NAME=\"RAND_S2\" crt0.S rv_rand.c -o $@

rv_bitmanip.elf: crt0.S rv_bitmanip.c rv_test_common.h link.ld
	$(RV_CC) $(BM_CFLAGS) crt0.S rv_bitmanip.c -o $@

rv_fpu.elf: crt0.S rv_fpu.c rv_test_common.h link.ld
	$(RV_CC) $(FULL_CFLAGS) crt0.S rv_fpu.c -o $@

rv_zicfilp.elf: crt0.S rv_zicfilp.c rv_test_common.h link.ld
	$(RV_CC) $(CFI_CFLAGS) crt0.S rv_zicfilp.c -o $@

rv_zicfiss.elf: crt0.S rv_zicfiss.c rv_test_common.h link.ld
	$(RV_CC) $(CFI_CFLAGS) crt0.S rv_zicfiss.c -o $@

rv_icache.elf: crt0.S rv_icache.c rv_test_common.h link.ld
	$(RV_CC) $(FULL_CFLAGS) crt0.S rv_icache.c -o $@

rv_zc.elf: crt0.S rv_zc.c rv_test_common.h link.ld
	$(RV_CC) $(ZC_CFLAGS) crt0.S rv_zc.c -o $@

rv_full_rand_s1.elf: crt0.S rv_full_rand.c rv_test_common.h link.ld
	$(RV_CC) $(FULL_CFLAGS) -DRAND_SEED=0x243F6A88u -DRAND_NAME=\"FULL_RAND_S1\" crt0.S rv_full_rand.c -o $@

rv_full_rand_s2.elf: crt0.S rv_full_rand.c rv_test_common.h link.ld
	$(RV_CC) $(FULL_CFLAGS) -DRAND_SEED=0x85A308D3u -DRAND_NAME=\"FULL_RAND_S2\" crt0.S rv_full_rand.c -o $@

clean:
	rm -f $(SMOKE_ELFS) $(SMOKE_HEXS) $(DET_ELFS) $(FULL_ELFS)
