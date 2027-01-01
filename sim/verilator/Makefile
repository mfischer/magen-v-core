# Copyright (c) 2026 Magen V Core Contributors
# SPDX-License-Identifier: Apache-2.0
#
# Verilator lint, simulation, and standalone C++ unit test Makefile
# for Magen V (mgv_soc_top) and Magen V Lite (mgvl_soc_top).

VERILATOR    ?= $(if $(wildcard ../../.tools/oss-cad-suite/bin/verilator),../../.tools/oss-cad-suite/bin/verilator,verilator)
VERIBLE_LINT ?= $(if $(wildcard ../../.tools/verible/bin/verible-verilog-lint),../../.tools/verible/bin/verible-verilog-lint,verible-verilog-lint)
CXX          ?= g++
PYTHON3      ?= python3
RTL_DIR      := ../../rtl
VERILATOR_ROOT_DIR := $(shell $(VERILATOR) --getenv VERILATOR_ROOT)
VERILATOR_INC      := $(VERILATOR_ROOT_DIR)/include

CODE_KB ?= 128
DATA_KB ?= 128

PKGS := \
	$(RTL_DIR)/pkg/ahb5_pkg.sv \
	$(RTL_DIR)/pkg/magen_v_fsm_pkg.sv \
	$(RTL_DIR)/pkg/magen_v_top_pkg.sv \
	$(RTL_DIR)/pkg/rv_isa_pkg.sv

COMMON_SRCS := \
	$(RTL_DIR)/common/magen_v_ecc_secded.sv \
	$(RTL_DIR)/common/magen_v_fi_ctrl.sv \
	$(RTL_DIR)/common/magen_v_sram_wrapper.sv \
	$(RTL_DIR)/common/magen_v_ahb5_sram_wmp.sv \
	$(RTL_DIR)/common/magen_v_ahb5_matrix.sv \
	$(RTL_DIR)/common/magen_v_ahb5_to_apb.sv \
	$(RTL_DIR)/common/magen_v_wpp.sv \
	$(RTL_DIR)/common/magen_v_apb_uart.sv \
	$(RTL_DIR)/common/magen_v_apb_timer.sv \
	$(RTL_DIR)/common/magen_v_apb_gpio.sv

CORE_SHARED_SRCS := \
	$(RTL_DIR)/math/magen_v_div.sv \
	$(RTL_DIR)/core/rv_regfile.sv \
	$(RTL_DIR)/core/rv_pmp.sv \
	$(RTL_DIR)/core/rv_clint.sv \
	$(RTL_DIR)/core/rv_clic.sv \
	$(RTL_DIR)/core/rv_plic.sv \
	$(RTL_DIR)/core/rv_dtm.sv \
	$(RTL_DIR)/core/rv_dm.sv \
	$(RTL_DIR)/core/rv_iopmp.sv \
	$(RTL_DIR)/core/rv_triggers.sv \
	$(RTL_DIR)/core/mgv_cfi.sv

RV_LITE_TOP          := mgvl_soc_top
RV_LITE_OBJ_DIR      := obj_dir_rv_lite
RV_LITE_BIN          := $(RV_LITE_OBJ_DIR)/V$(RV_LITE_TOP)
RV_LITE_PLIC_OBJ_DIR := obj_dir_rv_lite_plic
RV_LITE_PLIC_BIN     := $(RV_LITE_PLIC_OBJ_DIR)/V$(RV_LITE_TOP)

RTL_RV_LITE_SRCS := \
	$(PKGS) \
	$(COMMON_SRCS) \
	$(CORE_SHARED_SRCS) \
	$(RTL_DIR)/core/mgvl_fetch.sv \
	$(RTL_DIR)/core/mgvl_decode.sv \
	$(RTL_DIR)/core/mgvl_alu_mul.sv \
	$(RTL_DIR)/core/mgvl_lsu.sv \
	$(RTL_DIR)/core/mgvl_ex_ctrl.sv \
	$(RTL_DIR)/core/mgvl_core_top.sv \
	$(RTL_DIR)/top/magen_v_core_wrap.sv \
	$(RTL_DIR)/top/magen_v_dcls_wrap.sv \
	$(RTL_DIR)/top/magen_v_soc_top.sv \
	$(RTL_DIR)/top/mgvl_soc_top.sv \
	$(RTL_EXTRA_SRCS)

RV_FULL_TOP          := mgv_soc_top
RV_FULL_OBJ_DIR      := obj_dir_rv_full
RV_FULL_BIN          := $(RV_FULL_OBJ_DIR)/V$(RV_FULL_TOP)
RV_FULL_PLIC_OBJ_DIR := obj_dir_rv_full_plic
RV_FULL_PLIC_BIN     := $(RV_FULL_PLIC_OBJ_DIR)/V$(RV_FULL_TOP)

RTL_RV_FULL_SRCS := \
	$(PKGS) \
	$(COMMON_SRCS) \
	$(RTL_DIR)/common/magen_v_icache_2way.sv \
	$(RTL_DIR)/math/magen_v_fp_regfile.sv \
	$(RTL_DIR)/math/magen_v_fp_fma.sv \
	$(RTL_DIR)/math/magen_v_fp_div_sqrt.sv \
	$(RTL_DIR)/math/magen_v_fp_cvt.sv \
	$(CORE_SHARED_SRCS) \
	$(RTL_DIR)/core/mgv_alu_dsp_bm.sv \
	$(RTL_DIR)/core/mgv_fpu_wrap.sv \
	$(RTL_DIR)/core/mgv_fetch.sv \
	$(RTL_DIR)/core/mgv_decode.sv \
	$(RTL_DIR)/core/mgv_lsu.sv \
	$(RTL_DIR)/core/mgv_ex_ctrl.sv \
	$(RTL_DIR)/core/mgv_core_top.sv \
	$(RTL_DIR)/top/magen_v_core_wrap.sv \
	$(RTL_DIR)/top/magen_v_dcls_wrap.sv \
	$(RTL_DIR)/top/magen_v_soc_top.sv \
	$(RTL_DIR)/top/mgv_soc_top.sv \
	$(RTL_EXTRA_SRCS)

UNIT_LOGS_DIR  := obj_dir_unit_logs
UNIT_CXX_FLAGS := -std=c++17 -O2 -Wall -Wextra -I$(CURDIR) -I$(VERILATOR_INC) -I$(VERILATOR_INC)/vltstd
UNIT_LD_FLAGS  := -Wl,--allow-multiple-definition -pthread -lpthread -latomic

UNIT_ECC_BIN         := obj_dir_unit_ecc/Vmagen_v_ecc_secded
UNIT_ELF_LOADER_BIN  := obj_dir_unit_elf_loader/test_elf_loader
UNIT_RV_SYS_BIN      := obj_dir_unit_rv_sys/test_rv_sys
UNIT_RV_DBG_BIN      := obj_dir_unit_rv_dbg/test_rv_dbg
UNIT_MGVL_CORE_BIN   := obj_dir_unit_mgvl_core/Vmgvl_core_top
UNIT_MGVL_SOC_C_BIN  := obj_dir_unit_mgvl_soc/clic/Vmgvl_soc_top
UNIT_MGVL_SOC_P_BIN  := obj_dir_unit_mgvl_soc/plic/Vmgvl_soc_top
UNIT_MGV_MATH_BIN    := obj_dir_unit_mgv_math/test_mgv_math
UNIT_MGV_CFI_BIN     := obj_dir_unit_mgv_cfi/test_mgv_cfi
UNIT_MGV_FE_BIN      := obj_dir_unit_mgv_fe/test_mgv_fe
UNIT_MGV_CORE_BIN    := obj_dir_unit_mgv_core/Vmgv_core_top
UNIT_MGV_SOC_C_BIN   := obj_dir_unit_mgv_soc/clic/Vmgv_soc_top
UNIT_MGV_SOC_P_BIN   := obj_dir_unit_mgv_soc/plic/Vmgv_soc_top
UNIT_ICACHE_E0_BIN   := obj_dir_unit_icache_ecc0/test_icache_axi4
UNIT_ICACHE_E1_BIN   := obj_dir_unit_icache_ecc1/test_icache_axi4

UNIT_BINS := \
	$(UNIT_ECC_BIN) \
	$(UNIT_ELF_LOADER_BIN) \
	$(UNIT_RV_SYS_BIN) \
	$(UNIT_RV_DBG_BIN) \
	$(UNIT_MGVL_CORE_BIN) \
	$(UNIT_MGVL_SOC_C_BIN) \
	$(UNIT_MGVL_SOC_P_BIN) \
	$(UNIT_MGV_MATH_BIN) \
	$(UNIT_MGV_CFI_BIN) \
	$(UNIT_MGV_FE_BIN) \
	$(UNIT_MGV_CORE_BIN) \
	$(UNIT_MGV_SOC_C_BIN) \
	$(UNIT_MGV_SOC_P_BIN) \
	$(UNIT_ICACHE_E0_BIN) \
	$(UNIT_ICACHE_E1_BIN)

.PHONY: all lint-style lint-rv-lite lint-rv-full rv-lite rv-lite-plic rv-full rv-full-plic \
        test-mgvl-soc test-mgv-soc test-units clean

all: rv-lite rv-full

lint-style:
	$(VERIBLE_LINT) --rules_config=../../.rules.verible_lint $(RTL_DIR)/*/*.sv
	@if grep -rnE "^\s*import\s+.*::\*\s*;" $(RTL_DIR)/; then \
		echo "ERROR: wildcard package import(s) found above; use explicit imports or pkg::sym"; \
		exit 1; \
	fi
	@if grep -rnE "^\s*wire\b" $(RTL_DIR)/; then \
		echo "ERROR: wire declaration(s) found above; use logic instead"; \
		exit 1; \
	fi
	@echo "lint-style: PASS"

lint-rv-lite:
	$(VERILATOR) --lint-only -Wall -Wno-UNOPTFLAT -I$(RTL_DIR)/pkg +define+SIM_TRACE --top-module $(RV_LITE_TOP) $(RTL_RV_LITE_SRCS)
	$(VERILATOR) --lint-only -Wall -Wno-UNOPTFLAT -I$(RTL_DIR)/pkg --top-module $(RV_LITE_TOP) $(RTL_RV_LITE_SRCS)
	$(VERILATOR) --lint-only -Wall -Wno-UNOPTFLAT -I$(RTL_DIR)/pkg +define+SIM_TRACE --top-module $(RV_LITE_TOP) -GRV_IRQ_CTRL=1 $(RTL_RV_LITE_SRCS)
	$(VERILATOR) --lint-only -Wall -Wno-UNOPTFLAT -I$(RTL_DIR)/pkg +define+SIM_TRACE --top-module $(RV_LITE_TOP) -GDBG_EN=0 -GPMP_EN=0 -GFAST_MUL=0 -GBM_EN=0 -GCFI_EN=0 $(RTL_RV_LITE_SRCS)
	$(VERILATOR) --lint-only -Wall -Wno-UNOPTFLAT -I$(RTL_DIR)/pkg +define+SIM_TRACE --top-module $(RV_LITE_TOP) -GFI_HARDEN_EN=1 -GECC_EN=1 $(RTL_RV_LITE_SRCS)
	$(VERILATOR) --lint-only -Wall -Wno-UNOPTFLAT -I$(RTL_DIR)/pkg +define+SIM_TRACE --top-module $(RV_LITE_TOP) -GCLIC_REG_IN=1 -GCLIC_REG_OUT=1 $(RTL_RV_LITE_SRCS)

$(RV_LITE_BIN): tb_soc.cpp elf_loader.hpp $(RTL_RV_LITE_SRCS)
	$(VERILATOR) --cc --exe --build -j 0 -Wall -Wno-UNOPTFLAT -Wno-PINMISSING --top-module $(RV_LITE_TOP) \
		-I$(RTL_DIR)/pkg -GRV_IRQ_CTRL=0 -GCODE_KB=$(CODE_KB) -GDATA_KB=$(DATA_KB) \
		+define+SIM_TRACE +define+RVFI --public-flat-rw \
		-CFLAGS "-std=c++17 -O2 -Wall -Wextra -DTB_RV_LITE -DSIM_TRACE -DRVFI -I$(CURDIR)" \
		--Mdir $(RV_LITE_OBJ_DIR) $(RTL_RV_LITE_SRCS) tb_soc.cpp

rv-lite: $(RV_LITE_BIN)

$(RV_LITE_PLIC_BIN): tb_soc.cpp elf_loader.hpp $(RTL_RV_LITE_SRCS)
	$(VERILATOR) --cc --exe --build -j 0 -Wall -Wno-UNOPTFLAT -Wno-PINMISSING --top-module $(RV_LITE_TOP) \
		-I$(RTL_DIR)/pkg -GRV_IRQ_CTRL=1 -GCODE_KB=$(CODE_KB) -GDATA_KB=$(DATA_KB) \
		+define+SIM_TRACE +define+RVFI --public-flat-rw \
		-CFLAGS "-std=c++17 -O2 -Wall -Wextra -DTB_RV_LITE -DSIM_TRACE -DRVFI -I$(CURDIR)" \
		--Mdir $(RV_LITE_PLIC_OBJ_DIR) $(RTL_RV_LITE_SRCS) tb_soc.cpp

rv-lite-plic: $(RV_LITE_PLIC_BIN)

test-mgvl-soc: $(UNIT_MGVL_SOC_C_BIN) $(UNIT_MGVL_SOC_P_BIN)
	$(UNIT_MGVL_SOC_C_BIN) ../../sw/rv_tests/rv_smoke_clic.elf
	$(UNIT_MGVL_SOC_P_BIN) ../../sw/rv_tests/rv_smoke_plic.elf
	$(UNIT_MGVL_SOC_C_BIN) ../../sw/rv_tests/rv_bitmanip.elf --no-dbg
	$(UNIT_MGVL_SOC_C_BIN) ../../sw/rv_tests/rv_zicfilp.elf --no-dbg
	$(UNIT_MGVL_SOC_C_BIN) ../../sw/rv_tests/rv_zicfiss.elf --no-dbg
	$(UNIT_MGVL_SOC_C_BIN) ../../sw/rv_tests/rv_worlds.elf --test-iopmp

lint-rv-full:
	$(VERILATOR) --lint-only -Wall -Wno-UNOPTFLAT -I$(RTL_DIR)/pkg +define+SIM_TRACE --top-module $(RV_FULL_TOP) $(RTL_RV_FULL_SRCS)
	$(VERILATOR) --lint-only -Wall -Wno-UNOPTFLAT -I$(RTL_DIR)/pkg --top-module $(RV_FULL_TOP) $(RTL_RV_FULL_SRCS)
	$(VERILATOR) --lint-only -Wall -Wno-UNOPTFLAT -I$(RTL_DIR)/pkg +define+SIM_TRACE --top-module $(RV_FULL_TOP) -GRV_IRQ_CTRL=1 $(RTL_RV_FULL_SRCS)
	$(VERILATOR) --lint-only -Wall -Wno-UNOPTFLAT -I$(RTL_DIR)/pkg +define+SIM_TRACE --top-module $(RV_FULL_TOP) -GBM_EN=0 -GFPU_EN=0 -GCFI_EN=0 -GICACHE_KB=0 $(RTL_RV_FULL_SRCS)
	$(VERILATOR) --lint-only -Wall -Wno-UNOPTFLAT -I$(RTL_DIR)/pkg +define+SIM_TRACE --top-module $(RV_FULL_TOP) -GFI_HARDEN_EN=1 -GECC_EN=1 $(RTL_RV_FULL_SRCS)

$(RV_FULL_BIN): tb_soc.cpp elf_loader.hpp $(RTL_RV_FULL_SRCS)
	$(VERILATOR) --cc --exe --build -j 0 -Wall -Wno-UNOPTFLAT -Wno-PINMISSING --top-module $(RV_FULL_TOP) \
		-I$(RTL_DIR)/pkg -GRV_IRQ_CTRL=0 -GCODE_KB=$(CODE_KB) -GDATA_KB=$(DATA_KB) \
		+define+SIM_TRACE +define+RVFI --public-flat-rw \
		-CFLAGS "-std=c++17 -O2 -Wall -Wextra -DTB_RV_FULL -DSIM_TRACE -DRVFI -I$(CURDIR)" \
		--Mdir $(RV_FULL_OBJ_DIR) $(RTL_RV_FULL_SRCS) tb_soc.cpp

rv-full: $(RV_FULL_BIN)

$(RV_FULL_PLIC_BIN): tb_soc.cpp elf_loader.hpp $(RTL_RV_FULL_SRCS)
	$(VERILATOR) --cc --exe --build -j 0 -Wall -Wno-UNOPTFLAT -Wno-PINMISSING --top-module $(RV_FULL_TOP) \
		-I$(RTL_DIR)/pkg -GRV_IRQ_CTRL=1 -GCODE_KB=$(CODE_KB) -GDATA_KB=$(DATA_KB) \
		+define+SIM_TRACE +define+RVFI --public-flat-rw \
		-CFLAGS "-std=c++17 -O2 -Wall -Wextra -DTB_RV_FULL -DSIM_TRACE -DRVFI -I$(CURDIR)" \
		--Mdir $(RV_FULL_PLIC_OBJ_DIR) $(RTL_RV_FULL_SRCS) tb_soc.cpp

rv-full-plic: $(RV_FULL_PLIC_BIN)

test-mgv-soc: $(UNIT_MGV_SOC_C_BIN) $(UNIT_MGV_SOC_P_BIN)
	$(UNIT_MGV_SOC_C_BIN) ../../sw/rv_tests/rv_smoke_clic.elf
	$(UNIT_MGV_SOC_P_BIN) ../../sw/rv_tests/rv_smoke_plic.elf
	$(UNIT_MGV_SOC_C_BIN) ../../sw/rv_tests/rv_bitmanip.elf --no-dbg
	$(UNIT_MGV_SOC_C_BIN) ../../sw/rv_tests/rv_zc.elf --no-dbg
	$(UNIT_MGV_SOC_C_BIN) ../../sw/rv_tests/rv_worlds.elf --test-iopmp

# ------------------------------------------------------------------------------
# Standalone C++ unit tests (dedicated obj_dir_unit_* dirs)
# ------------------------------------------------------------------------------
$(UNIT_ECC_BIN): $(RTL_DIR)/common/magen_v_ecc_secded.sv tests/test_ecc.cpp
	$(VERILATOR) --cc --exe --build -j 0 -Wall --top-module magen_v_ecc_secded \
		-I$(RTL_DIR)/pkg --Mdir $(dir $@) \
		-CFLAGS "-std=c++17 -O2 -Wall -Wextra" $^

$(UNIT_ELF_LOADER_BIN): tests/test_elf_loader.cpp elf_loader.hpp
	@mkdir -p $(dir $@)
	$(CXX) -std=c++17 -O2 -Wall -Wextra -Werror -I$(CURDIR) $< -o $@

$(UNIT_RV_SYS_BIN): $(RTL_DIR)/pkg/ahb5_pkg.sv $(RTL_DIR)/pkg/magen_v_fsm_pkg.sv $(RTL_DIR)/pkg/rv_isa_pkg.sv \
		$(RTL_DIR)/core/rv_pmp.sv $(RTL_DIR)/core/rv_clint.sv $(RTL_DIR)/core/rv_clic.sv \
		$(RTL_DIR)/core/rv_plic.sv $(RTL_DIR)/core/rv_iopmp.sv tests/test_rv_sys.cpp
	@mkdir -p $(addprefix obj_dir_unit_rv_sys/,pmp pmp_nosme clint clint_div4 clic clic_pipe plic iopmp)
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg --Mdir obj_dir_unit_rv_sys/pmp --top-module rv_pmp $(RTL_DIR)/pkg/rv_isa_pkg.sv $(RTL_DIR)/core/rv_pmp.sv
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg -GSMEPMP_EN=0 --prefix Vrv_pmp_nosme --Mdir obj_dir_unit_rv_sys/pmp_nosme --top-module rv_pmp $(RTL_DIR)/pkg/rv_isa_pkg.sv $(RTL_DIR)/core/rv_pmp.sv
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg --Mdir obj_dir_unit_rv_sys/clint --top-module rv_clint $(RTL_DIR)/pkg/ahb5_pkg.sv $(RTL_DIR)/core/rv_clint.sv
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg -GMTIME_DIV=4 --prefix Vrv_clint_div4 --Mdir obj_dir_unit_rv_sys/clint_div4 --top-module rv_clint $(RTL_DIR)/pkg/ahb5_pkg.sv $(RTL_DIR)/core/rv_clint.sv
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg --Mdir obj_dir_unit_rv_sys/clic --top-module rv_clic $(RTL_DIR)/pkg/ahb5_pkg.sv $(RTL_DIR)/pkg/rv_isa_pkg.sv $(RTL_DIR)/core/rv_clic.sv
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg -GREG_IN=1 -GREG_OUT=1 --prefix Vrv_clic_pipe --Mdir obj_dir_unit_rv_sys/clic_pipe --top-module rv_clic $(RTL_DIR)/pkg/ahb5_pkg.sv $(RTL_DIR)/pkg/rv_isa_pkg.sv $(RTL_DIR)/core/rv_clic.sv
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg --Mdir obj_dir_unit_rv_sys/plic --top-module rv_plic $(RTL_DIR)/pkg/ahb5_pkg.sv $(RTL_DIR)/core/rv_plic.sv
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg -GFI_HARDEN_EN=1 --public-flat-rw --Mdir obj_dir_unit_rv_sys/iopmp --top-module rv_iopmp $(RTL_DIR)/pkg/ahb5_pkg.sv $(RTL_DIR)/pkg/magen_v_fsm_pkg.sv $(RTL_DIR)/core/rv_iopmp.sv
	$(CXX) $(UNIT_CXX_FLAGS) \
		$(addprefix -Iobj_dir_unit_rv_sys/,pmp pmp_nosme clint clint_div4 clic clic_pipe plic iopmp) \
		tests/test_rv_sys.cpp \
		obj_dir_unit_rv_sys/pmp/Vrv_pmp__ALL.a \
		obj_dir_unit_rv_sys/pmp_nosme/Vrv_pmp_nosme__ALL.a \
		obj_dir_unit_rv_sys/clint/Vrv_clint__ALL.a \
		obj_dir_unit_rv_sys/clint_div4/Vrv_clint_div4__ALL.a \
		obj_dir_unit_rv_sys/clic/Vrv_clic__ALL.a \
		obj_dir_unit_rv_sys/clic_pipe/Vrv_clic_pipe__ALL.a \
		obj_dir_unit_rv_sys/plic/Vrv_plic__ALL.a \
		obj_dir_unit_rv_sys/iopmp/Vrv_iopmp__ALL.a \
		obj_dir_unit_rv_sys/pmp/verilated*.o $(UNIT_LD_FLAGS) -o $@

$(UNIT_RV_DBG_BIN): $(RTL_DIR)/pkg/ahb5_pkg.sv $(RTL_DIR)/pkg/magen_v_fsm_pkg.sv \
		$(RTL_DIR)/pkg/rv_isa_pkg.sv $(RTL_DIR)/core/rv_dtm.sv $(RTL_DIR)/core/rv_dm.sv \
		$(RTL_DIR)/core/rv_triggers.sv tests/test_rv_dbg.cpp
	@mkdir -p $(addprefix obj_dir_unit_rv_dbg/,dtm dm trig)
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg --Mdir obj_dir_unit_rv_dbg/dtm --top-module rv_dtm $(RTL_DIR)/core/rv_dtm.sv
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg -GFI_HARDEN_EN=1 --public-flat-rw --Mdir obj_dir_unit_rv_dbg/dm --top-module rv_dm $(RTL_DIR)/pkg/ahb5_pkg.sv $(RTL_DIR)/pkg/magen_v_fsm_pkg.sv $(RTL_DIR)/pkg/rv_isa_pkg.sv $(RTL_DIR)/core/rv_dm.sv
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg --Mdir obj_dir_unit_rv_dbg/trig --top-module rv_triggers $(RTL_DIR)/pkg/rv_isa_pkg.sv $(RTL_DIR)/core/rv_triggers.sv
	$(CXX) $(UNIT_CXX_FLAGS) \
		$(addprefix -Iobj_dir_unit_rv_dbg/,dtm dm trig) \
		tests/test_rv_dbg.cpp \
		obj_dir_unit_rv_dbg/dtm/Vrv_dtm__ALL.a \
		obj_dir_unit_rv_dbg/dm/Vrv_dm__ALL.a \
		obj_dir_unit_rv_dbg/trig/Vrv_triggers__ALL.a \
		obj_dir_unit_rv_dbg/dtm/verilated*.o $(UNIT_LD_FLAGS) -o $@

$(UNIT_MGVL_CORE_BIN): $(RTL_RV_LITE_SRCS) tests/test_mgvl_core.cpp
	@mkdir -p $(dir $@)
	$(VERILATOR) --cc --exe --build -j 0 -Wall --top-module mgvl_core_top \
		-I$(RTL_DIR)/pkg +define+SIM_TRACE +define+RVFI \
		-CFLAGS "-std=c++17 -O2 -Wall -Wextra -DSIM_TRACE -DRVFI -I$(CURDIR)" \
		--Mdir $(dir $@) $(filter-out %/rv_clint.sv %/rv_clic.sv %/rv_plic.sv %/rv_dtm.sv %/rv_dm.sv %/rv_iopmp.sv %/magen_v_fi_ctrl.sv %/magen_v_sram_wrapper.sv %/magen_v_ahb5_sram_wmp.sv %/magen_v_ahb5_matrix.sv %/magen_v_ahb5_to_apb.sv %/magen_v_wpp.sv %/magen_v_apb_uart.sv %/magen_v_apb_timer.sv %/magen_v_apb_gpio.sv %/magen_v_core_wrap.sv %/magen_v_dcls_wrap.sv %/magen_v_soc_top.sv %/mgvl_soc_top.sv,$(RTL_RV_LITE_SRCS)) tests/test_mgvl_core.cpp

$(UNIT_MGVL_SOC_C_BIN): $(RTL_RV_LITE_SRCS) tests/test_mgvl_soc.cpp
	@mkdir -p $(dir $@)
	$(VERILATOR) --cc --exe --build -j 0 -Wall -Wno-UNOPTFLAT --top-module $(RV_LITE_TOP) \
		-I$(RTL_DIR)/pkg -GRV_IRQ_CTRL=0 +define+SIM_TRACE \
		-CFLAGS "-std=c++17 -O2 -Wall -Wextra -DSIM_TRACE -I$(CURDIR)" \
		--Mdir $(dir $@) $(RTL_RV_LITE_SRCS) tests/test_mgvl_soc.cpp

$(UNIT_MGVL_SOC_P_BIN): $(RTL_RV_LITE_SRCS) tests/test_mgvl_soc.cpp
	@mkdir -p $(dir $@)
	$(VERILATOR) --cc --exe --build -j 0 -Wall -Wno-UNOPTFLAT --top-module $(RV_LITE_TOP) \
		-I$(RTL_DIR)/pkg -GRV_IRQ_CTRL=1 +define+SIM_TRACE \
		-CFLAGS "-std=c++17 -O2 -Wall -Wextra -DSIM_TRACE -I$(CURDIR)" \
		--Mdir $(dir $@) $(RTL_RV_LITE_SRCS) tests/test_mgvl_soc.cpp

$(UNIT_MGV_MATH_BIN): $(RTL_DIR)/pkg/rv_isa_pkg.sv $(RTL_DIR)/common/magen_v_ecc_secded.sv \
		$(RTL_DIR)/math/magen_v_div.sv $(RTL_DIR)/math/magen_v_fp_regfile.sv \
		$(RTL_DIR)/math/magen_v_fp_fma.sv $(RTL_DIR)/math/magen_v_fp_div_sqrt.sv \
		$(RTL_DIR)/math/magen_v_fp_cvt.sv $(RTL_DIR)/core/mgv_alu_dsp_bm.sv \
		$(RTL_DIR)/core/mgv_fpu_wrap.sv tests/test_mgv_math.cpp
	@mkdir -p $(addprefix obj_dir_unit_mgv_math/,alu_dsp alu_iter fpu_on fpu_off)
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg -GFAST_MUL=1 --prefix Vmgv_alu_dsp_bm --top-module mgv_alu_dsp_bm --Mdir obj_dir_unit_mgv_math/alu_dsp $(RTL_DIR)/pkg/rv_isa_pkg.sv $(RTL_DIR)/math/magen_v_div.sv $(RTL_DIR)/core/mgv_alu_dsp_bm.sv
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg -GFAST_MUL=0 --prefix Vmgv_alu_dsp_bm_iter --top-module mgv_alu_dsp_bm --Mdir obj_dir_unit_mgv_math/alu_iter $(RTL_DIR)/pkg/rv_isa_pkg.sv $(RTL_DIR)/math/magen_v_div.sv $(RTL_DIR)/core/mgv_alu_dsp_bm.sv
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg -GFPU_EN=1 -GECC_EN=0 --prefix Vmgv_fpu_wrap --top-module mgv_fpu_wrap --Mdir obj_dir_unit_mgv_math/fpu_on $(RTL_DIR)/pkg/rv_isa_pkg.sv $(RTL_DIR)/common/magen_v_ecc_secded.sv $(RTL_DIR)/math/magen_v_fp_regfile.sv $(RTL_DIR)/math/magen_v_fp_fma.sv $(RTL_DIR)/math/magen_v_fp_div_sqrt.sv $(RTL_DIR)/math/magen_v_fp_cvt.sv $(RTL_DIR)/core/mgv_fpu_wrap.sv
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg -GFPU_EN=0 --prefix Vmgv_fpu_wrap_off --top-module mgv_fpu_wrap --Mdir obj_dir_unit_mgv_math/fpu_off $(RTL_DIR)/pkg/rv_isa_pkg.sv $(RTL_DIR)/common/magen_v_ecc_secded.sv $(RTL_DIR)/math/magen_v_fp_regfile.sv $(RTL_DIR)/math/magen_v_fp_fma.sv $(RTL_DIR)/math/magen_v_fp_div_sqrt.sv $(RTL_DIR)/math/magen_v_fp_cvt.sv $(RTL_DIR)/core/mgv_fpu_wrap.sv
	$(CXX) $(UNIT_CXX_FLAGS) \
		$(addprefix -Iobj_dir_unit_mgv_math/,alu_dsp alu_iter fpu_on fpu_off) \
		tests/test_mgv_math.cpp \
		obj_dir_unit_mgv_math/alu_dsp/Vmgv_alu_dsp_bm__ALL.a \
		obj_dir_unit_mgv_math/alu_iter/Vmgv_alu_dsp_bm_iter__ALL.a \
		obj_dir_unit_mgv_math/fpu_on/Vmgv_fpu_wrap__ALL.a \
		obj_dir_unit_mgv_math/fpu_off/Vmgv_fpu_wrap_off__ALL.a \
		obj_dir_unit_mgv_math/alu_dsp/verilated*.o $(UNIT_LD_FLAGS) -o $@

$(UNIT_MGV_CFI_BIN): $(RTL_DIR)/pkg/rv_isa_pkg.sv $(RTL_DIR)/core/mgv_cfi.sv tests/test_mgv_cfi.cpp
	@mkdir -p $(addprefix obj_dir_unit_mgv_cfi/,on off)
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg -GCFI_EN=1 --prefix Vmgv_cfi --top-module mgv_cfi --Mdir obj_dir_unit_mgv_cfi/on $(RTL_DIR)/pkg/rv_isa_pkg.sv $(RTL_DIR)/core/mgv_cfi.sv
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg -GCFI_EN=0 --prefix Vmgv_cfi_off --top-module mgv_cfi --Mdir obj_dir_unit_mgv_cfi/off $(RTL_DIR)/pkg/rv_isa_pkg.sv $(RTL_DIR)/core/mgv_cfi.sv
	$(CXX) $(UNIT_CXX_FLAGS) \
		$(addprefix -Iobj_dir_unit_mgv_cfi/,on off) \
		tests/test_mgv_cfi.cpp \
		obj_dir_unit_mgv_cfi/on/Vmgv_cfi__ALL.a \
		obj_dir_unit_mgv_cfi/off/Vmgv_cfi_off__ALL.a \
		obj_dir_unit_mgv_cfi/on/verilated*.o $(UNIT_LD_FLAGS) -o $@

$(UNIT_MGV_FE_BIN): $(PKGS) $(RTL_DIR)/common/magen_v_ecc_secded.sv \
		$(RTL_DIR)/common/magen_v_sram_wrapper.sv $(RTL_DIR)/common/magen_v_icache_2way.sv \
		$(RTL_DIR)/core/mgv_decode.sv $(RTL_DIR)/core/mgv_fetch.sv tests/test_mgv_fe.cpp
	@mkdir -p $(addprefix obj_dir_unit_mgv_fe/,dec dec_nofp dec_nocfi fe fe_nocache)
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg -GFPU_EN=1 -GCFI_EN=1 --prefix Vmgv_decode --top-module mgv_decode --Mdir obj_dir_unit_mgv_fe/dec $(RTL_DIR)/pkg/rv_isa_pkg.sv $(RTL_DIR)/core/mgv_decode.sv
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg -GFPU_EN=0 -GCFI_EN=1 --prefix Vmgv_decode_nofp --top-module mgv_decode --Mdir obj_dir_unit_mgv_fe/dec_nofp $(RTL_DIR)/pkg/rv_isa_pkg.sv $(RTL_DIR)/core/mgv_decode.sv
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg -GFPU_EN=1 -GCFI_EN=0 --prefix Vmgv_decode_nocfi --top-module mgv_decode --Mdir obj_dir_unit_mgv_fe/dec_nocfi $(RTL_DIR)/pkg/rv_isa_pkg.sv $(RTL_DIR)/core/mgv_decode.sv
	$(VERILATOR) --cc --build -j 0 -Wall -Wno-UNOPTFLAT -I$(RTL_DIR)/pkg -GICACHE_KB=8 --prefix Vmgv_fetch --top-module mgv_fetch --Mdir obj_dir_unit_mgv_fe/fe $(PKGS) $(RTL_DIR)/common/magen_v_ecc_secded.sv $(RTL_DIR)/common/magen_v_sram_wrapper.sv $(RTL_DIR)/common/magen_v_icache_2way.sv $(RTL_DIR)/core/mgv_fetch.sv
	$(VERILATOR) --cc --build -j 0 -Wall -Wno-UNOPTFLAT -I$(RTL_DIR)/pkg -GICACHE_KB=0 --prefix Vmgv_fetch_nocache --top-module mgv_fetch --Mdir obj_dir_unit_mgv_fe/fe_nocache $(PKGS) $(RTL_DIR)/common/magen_v_ecc_secded.sv $(RTL_DIR)/common/magen_v_sram_wrapper.sv $(RTL_DIR)/common/magen_v_icache_2way.sv $(RTL_DIR)/core/mgv_fetch.sv
	$(CXX) $(UNIT_CXX_FLAGS) \
		$(addprefix -Iobj_dir_unit_mgv_fe/,dec dec_nofp dec_nocfi fe fe_nocache) \
		tests/test_mgv_fe.cpp \
		obj_dir_unit_mgv_fe/dec/Vmgv_decode__ALL.a \
		obj_dir_unit_mgv_fe/dec_nofp/Vmgv_decode_nofp__ALL.a \
		obj_dir_unit_mgv_fe/dec_nocfi/Vmgv_decode_nocfi__ALL.a \
		obj_dir_unit_mgv_fe/fe/Vmgv_fetch__ALL.a \
		obj_dir_unit_mgv_fe/fe_nocache/Vmgv_fetch_nocache__ALL.a \
		obj_dir_unit_mgv_fe/dec/verilated*.o $(UNIT_LD_FLAGS) -o $@

$(UNIT_MGV_CORE_BIN): $(RTL_RV_FULL_SRCS) tests/test_mgv_core.cpp
	@mkdir -p $(dir $@)
	$(VERILATOR) --cc --exe --build -j 0 -Wall -Wno-UNOPTFLAT --top-module mgv_core_top \
		-I$(RTL_DIR)/pkg +define+SIM_TRACE +define+RVFI \
		-CFLAGS "-std=c++17 -O2 -Wall -Wextra -DSIM_TRACE -DRVFI -I$(CURDIR)" \
		--Mdir $(dir $@) $(filter-out %/rv_clint.sv %/rv_clic.sv %/rv_plic.sv %/rv_dtm.sv %/rv_dm.sv %/rv_iopmp.sv %/magen_v_fi_ctrl.sv %/magen_v_ahb5_sram_wmp.sv %/magen_v_ahb5_matrix.sv %/magen_v_ahb5_to_apb.sv %/magen_v_wpp.sv %/magen_v_apb_uart.sv %/magen_v_apb_timer.sv %/magen_v_apb_gpio.sv %/magen_v_core_wrap.sv %/magen_v_dcls_wrap.sv %/magen_v_soc_top.sv %/mgv_soc_top.sv,$(RTL_RV_FULL_SRCS)) tests/test_mgv_core.cpp

$(UNIT_MGV_SOC_C_BIN): $(RTL_RV_FULL_SRCS) tests/test_mgv_soc.cpp
	@mkdir -p $(dir $@)
	$(VERILATOR) --cc --exe --build -j 0 -Wall -Wno-UNOPTFLAT --top-module $(RV_FULL_TOP) \
		-I$(RTL_DIR)/pkg -GRV_IRQ_CTRL=0 +define+SIM_TRACE \
		-CFLAGS "-std=c++17 -O2 -Wall -Wextra -DSIM_TRACE -I$(CURDIR)" \
		--Mdir $(dir $@) $(RTL_RV_FULL_SRCS) tests/test_mgv_soc.cpp

$(UNIT_MGV_SOC_P_BIN): $(RTL_RV_FULL_SRCS) tests/test_mgv_soc.cpp
	@mkdir -p $(dir $@)
	$(VERILATOR) --cc --exe --build -j 0 -Wall -Wno-UNOPTFLAT --top-module $(RV_FULL_TOP) \
		-I$(RTL_DIR)/pkg -GRV_IRQ_CTRL=1 +define+SIM_TRACE \
		-CFLAGS "-std=c++17 -O2 -Wall -Wextra -DSIM_TRACE -I$(CURDIR)" \
		--Mdir $(dir $@) $(RTL_RV_FULL_SRCS) tests/test_mgv_soc.cpp

$(UNIT_ICACHE_E0_BIN): $(PKGS) $(RTL_DIR)/common/magen_v_ecc_secded.sv \
		$(RTL_DIR)/common/magen_v_sram_wrapper.sv $(RTL_DIR)/common/magen_v_icache_2way.sv \
		$(RTL_DIR)/common/magen_v_ahb5_to_axi4.sv tests/test_icache_axi4.cpp
	@mkdir -p obj_dir_unit_icache_ecc0/icache obj_dir_unit_icache_ecc0/axi4
	$(VERILATOR) --cc --build -j 0 -Wall -Wno-UNOPTFLAT -I$(RTL_DIR)/pkg -GECC_EN=0 --Mdir obj_dir_unit_icache_ecc0/icache --top-module magen_v_icache_2way \
		$(PKGS) $(RTL_DIR)/common/magen_v_ecc_secded.sv $(RTL_DIR)/common/magen_v_sram_wrapper.sv $(RTL_DIR)/common/magen_v_icache_2way.sv
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg --Mdir obj_dir_unit_icache_ecc0/axi4 --top-module magen_v_ahb5_to_axi4 \
		$(PKGS) $(RTL_DIR)/common/magen_v_ahb5_to_axi4.sv
	$(CXX) $(UNIT_CXX_FLAGS) -DECC_EN_VAL=0 -Iobj_dir_unit_icache_ecc0/icache -Iobj_dir_unit_icache_ecc0/axi4 \
		tests/test_icache_axi4.cpp \
		obj_dir_unit_icache_ecc0/icache/Vmagen_v_icache_2way__ALL.a \
		obj_dir_unit_icache_ecc0/axi4/Vmagen_v_ahb5_to_axi4__ALL.a \
		obj_dir_unit_icache_ecc0/icache/verilated*.o $(UNIT_LD_FLAGS) -o $@

$(UNIT_ICACHE_E1_BIN): $(PKGS) $(RTL_DIR)/common/magen_v_ecc_secded.sv \
		$(RTL_DIR)/common/magen_v_sram_wrapper.sv $(RTL_DIR)/common/magen_v_icache_2way.sv \
		$(RTL_DIR)/common/magen_v_ahb5_to_axi4.sv tests/test_icache_axi4.cpp
	@mkdir -p obj_dir_unit_icache_ecc1/icache obj_dir_unit_icache_ecc1/axi4
	$(VERILATOR) --cc --build -j 0 -Wall -Wno-UNOPTFLAT -I$(RTL_DIR)/pkg -GECC_EN=1 --Mdir obj_dir_unit_icache_ecc1/icache --top-module magen_v_icache_2way \
		$(PKGS) $(RTL_DIR)/common/magen_v_ecc_secded.sv $(RTL_DIR)/common/magen_v_sram_wrapper.sv $(RTL_DIR)/common/magen_v_icache_2way.sv
	$(VERILATOR) --cc --build -j 0 -Wall -I$(RTL_DIR)/pkg --Mdir obj_dir_unit_icache_ecc1/axi4 --top-module magen_v_ahb5_to_axi4 \
		$(PKGS) $(RTL_DIR)/common/magen_v_ahb5_to_axi4.sv
	$(CXX) $(UNIT_CXX_FLAGS) -DECC_EN_VAL=1 -Iobj_dir_unit_icache_ecc1/icache -Iobj_dir_unit_icache_ecc1/axi4 \
		tests/test_icache_axi4.cpp \
		obj_dir_unit_icache_ecc1/icache/Vmagen_v_icache_2way__ALL.a \
		obj_dir_unit_icache_ecc1/axi4/Vmagen_v_ahb5_to_axi4__ALL.a \
		obj_dir_unit_icache_ecc1/icache/verilated*.o $(UNIT_LD_FLAGS) -o $@

define UNIT_RUNNER_PY
import subprocess, sys

tests = [
    ("test_ecc",         [["$(UNIT_ECC_BIN)"]]),
    ("test_elf_loader",  [["$(UNIT_ELF_LOADER_BIN)", "../../sw/rv_tests/rv_smoke_clic.elf"],
                          ["$(UNIT_ELF_LOADER_BIN)", "../../sw/rv_tests/rv_smoke_plic.elf"]]),
    ("test_rv_sys",      [["$(UNIT_RV_SYS_BIN)"]]),
    ("test_rv_dbg",      [["$(UNIT_RV_DBG_BIN)"]]),
    ("test_mgvl_core",   [["$(UNIT_MGVL_CORE_BIN)"]]),
    ("test_mgvl_soc",    [["$(UNIT_MGVL_SOC_C_BIN)", "../../sw/rv_tests/rv_smoke_clic.elf"],
                          ["$(UNIT_MGVL_SOC_P_BIN)", "../../sw/rv_tests/rv_smoke_plic.elf"],
                          ["$(UNIT_MGVL_SOC_C_BIN)", "../../sw/rv_tests/rv_bitmanip.elf", "--no-dbg"],
                          ["$(UNIT_MGVL_SOC_C_BIN)", "../../sw/rv_tests/rv_zicfilp.elf", "--no-dbg"],
                          ["$(UNIT_MGVL_SOC_C_BIN)", "../../sw/rv_tests/rv_zicfiss.elf", "--no-dbg"],
                          ["$(UNIT_MGVL_SOC_C_BIN)", "../../sw/rv_tests/rv_worlds.elf", "--test-iopmp"]]),
    ("test_mgv_math",    [["$(UNIT_MGV_MATH_BIN)"]]),
    ("test_mgv_cfi",     [["$(UNIT_MGV_CFI_BIN)"]]),
    ("test_mgv_fe",      [["$(UNIT_MGV_FE_BIN)"]]),
    ("test_mgv_core",    [["$(UNIT_MGV_CORE_BIN)"]]),
    ("test_mgv_soc",     [["$(UNIT_MGV_SOC_C_BIN)", "../../sw/rv_tests/rv_smoke_clic.elf"],
                          ["$(UNIT_MGV_SOC_P_BIN)", "../../sw/rv_tests/rv_smoke_plic.elf"],
                          ["$(UNIT_MGV_SOC_C_BIN)", "../../sw/rv_tests/rv_bitmanip.elf", "--no-dbg"],
                          ["$(UNIT_MGV_SOC_C_BIN)", "../../sw/rv_tests/rv_zicfiss.elf", "--no-dbg"],
                          ["$(UNIT_MGV_SOC_C_BIN)", "../../sw/rv_tests/rv_zc.elf", "--no-dbg"],
                          ["$(UNIT_MGV_SOC_C_BIN)", "../../sw/rv_tests/rv_worlds.elf", "--test-iopmp"]]),
    ("test_icache_axi4", [["$(UNIT_ICACHE_E0_BIN)"], ["$(UNIT_ICACHE_E1_BIN)"]]),
]

passed, failed = 0, 0
rows = []
for name, cmds in tests:
    ok = True
    notes = []
    log_path = f"$(UNIT_LOGS_DIR)/{name}.log"
    with open(log_path, "w", encoding="utf-8") as lf:
        for cmd in cmds:
            p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, check=False)
            lf.write(f">>> {' '.join(cmd)}\n{p.stdout}\n[rc={p.returncode}]\n")
            lines = [ln.strip() for ln in p.stdout.splitlines() if ln.strip()]
            notes.append(lines[-1] if lines else f"rc={p.returncode}")
            if p.returncode != 0:
                ok = False
    if ok:
        passed += 1
    else:
        failed += 1
    rows.append((name, "PASS" if ok else "FAIL", " | ".join(notes)))

print("\n=== Verilator Standalone C++ Unit Tests Summary ===")
for name, st, note in rows:
    print(f"  {name:<18s} {st:<4s}  {note}")
print(f"Total: {passed} PASS, {failed} FAIL ({len(tests)} tests). Logs: $(UNIT_LOGS_DIR)/")
sys.exit(0 if failed == 0 else 1)
endef
export UNIT_RUNNER_PY

test-units: $(UNIT_BINS)
	@mkdir -p $(UNIT_LOGS_DIR)
	@$(PYTHON3) -c "$$UNIT_RUNNER_PY"

clean:
	rm -rf $(UNIT_LOGS_DIR) obj_dir_unit_* \
		$(RV_LITE_OBJ_DIR) $(RV_LITE_PLIC_OBJ_DIR) \
		$(RV_FULL_OBJ_DIR) $(RV_FULL_PLIC_OBJ_DIR)
