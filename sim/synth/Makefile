# Copyright (c) 2026 Magen V Core Contributors
# SPDX-License-Identifier: Apache-2.0
#
# Vendor-agnostic Yosys synthesis check (elaboration, optimization, zero latches,
# comb-loop/undriven check, and cell statistics) using slang frontend.

OSS_CAD_BIN ?= $(abspath $(CURDIR)/../../.tools/oss-cad-suite/bin)
YOSYS       := $(if $(wildcard $(OSS_CAD_BIN)/yosys),$(OSS_CAD_BIN)/yosys,yosys)
RTL_DIR     := ../../rtl

COMMON_PKGS := \
	$(RTL_DIR)/pkg/ahb5_pkg.sv \
	$(RTL_DIR)/pkg/magen_v_fsm_pkg.sv \
	$(RTL_DIR)/pkg/magen_v_top_pkg.sv \
	$(RTL_DIR)/pkg/rv_isa_pkg.sv

COMMON_RTL := \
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

CORE_SHARED := \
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

MGVL_CORE_SRCS := \
	$(COMMON_PKGS) \
	$(RTL_DIR)/common/magen_v_ecc_secded.sv \
	$(RTL_DIR)/math/magen_v_div.sv \
	$(RTL_DIR)/core/rv_regfile.sv \
	$(RTL_DIR)/core/rv_pmp.sv \
	$(RTL_DIR)/core/rv_triggers.sv \
	$(RTL_DIR)/core/mgv_cfi.sv \
	$(RTL_DIR)/core/mgvl_fetch.sv \
	$(RTL_DIR)/core/mgvl_decode.sv \
	$(RTL_DIR)/core/mgvl_alu_mul.sv \
	$(RTL_DIR)/core/mgvl_lsu.sv \
	$(RTL_DIR)/core/mgvl_ex_ctrl.sv \
	$(RTL_DIR)/core/mgvl_core_top.sv

MGVL_SOC_SRCS := \
	$(COMMON_PKGS) \
	$(COMMON_RTL) \
	$(CORE_SHARED) \
	$(RTL_DIR)/core/mgvl_fetch.sv \
	$(RTL_DIR)/core/mgvl_decode.sv \
	$(RTL_DIR)/core/mgvl_alu_mul.sv \
	$(RTL_DIR)/core/mgvl_lsu.sv \
	$(RTL_DIR)/core/mgvl_ex_ctrl.sv \
	$(RTL_DIR)/core/mgvl_core_top.sv \
	$(RTL_DIR)/top/magen_v_core_wrap.sv \
	$(RTL_DIR)/top/magen_v_dcls_wrap.sv \
	$(RTL_DIR)/top/magen_v_soc_top.sv \
	$(RTL_DIR)/top/mgvl_soc_top.sv

MGV_CORE_SRCS := \
	$(COMMON_PKGS) \
	$(RTL_DIR)/common/magen_v_ecc_secded.sv \
	$(RTL_DIR)/common/magen_v_sram_wrapper.sv \
	$(RTL_DIR)/common/magen_v_icache_2way.sv \
	$(RTL_DIR)/math/magen_v_div.sv \
	$(RTL_DIR)/math/magen_v_fp_regfile.sv \
	$(RTL_DIR)/math/magen_v_fp_fma.sv \
	$(RTL_DIR)/math/magen_v_fp_div_sqrt.sv \
	$(RTL_DIR)/math/magen_v_fp_cvt.sv \
	$(RTL_DIR)/core/rv_regfile.sv \
	$(RTL_DIR)/core/rv_pmp.sv \
	$(RTL_DIR)/core/rv_triggers.sv \
	$(RTL_DIR)/core/mgv_alu_dsp_bm.sv \
	$(RTL_DIR)/core/mgv_fpu_wrap.sv \
	$(RTL_DIR)/core/mgv_cfi.sv \
	$(RTL_DIR)/core/mgv_fetch.sv \
	$(RTL_DIR)/core/mgv_decode.sv \
	$(RTL_DIR)/core/mgv_lsu.sv \
	$(RTL_DIR)/core/mgv_ex_ctrl.sv \
	$(RTL_DIR)/core/mgv_core_top.sv

MGV_SOC_SRCS := \
	$(COMMON_PKGS) \
	$(COMMON_RTL) \
	$(RTL_DIR)/common/magen_v_icache_2way.sv \
	$(RTL_DIR)/math/magen_v_fp_regfile.sv \
	$(RTL_DIR)/math/magen_v_fp_fma.sv \
	$(RTL_DIR)/math/magen_v_fp_div_sqrt.sv \
	$(RTL_DIR)/math/magen_v_fp_cvt.sv \
	$(CORE_SHARED) \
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
	$(RTL_DIR)/top/mgv_soc_top.sv

.PHONY: check check-socs check-cores mgvl-soc mgv-soc mgvl-core-harden mgv-core-harden clean

check: check-socs

check-socs: mgvl-soc mgv-soc

check-cores: mgvl-core-harden mgv-core-harden

mgvl-soc:
	@echo "=== Yosys check: mgvl_soc_top (FI_HARDEN_EN=0, ECC_EN=0, CODE_KB=16, DATA_KB=16) ==="
	SYNTH_TOP=mgvl_soc_top \
	SYNTH_PARAMS="-GFI_HARDEN_EN=0 -GECC_EN=0 -GCODE_KB=16 -GDATA_KB=16" \
	SYNTH_FILES="$(MGVL_SOC_SRCS)" \
	$(YOSYS) -q -c check_synth.ys

mgv-soc:
	@echo "=== Yosys check: mgv_soc_top (FI_HARDEN_EN=0, ECC_EN=0, CODE_KB=16, DATA_KB=16) ==="
	SYNTH_TOP=mgv_soc_top \
	SYNTH_PARAMS="-GFI_HARDEN_EN=0 -GECC_EN=0 -GCODE_KB=16 -GDATA_KB=16" \
	SYNTH_FILES="$(MGV_SOC_SRCS)" \
	$(YOSYS) -q -c check_synth.ys

mgvl-core-harden:
	@echo "=== Yosys check: mgvl_core_top (FI_HARDEN_EN=1, ECC_EN=1) ==="
	SYNTH_TOP=mgvl_core_top \
	SYNTH_PARAMS="-GFI_HARDEN_EN=1 -GECC_EN=1" \
	SYNTH_FILES="$(MGVL_CORE_SRCS)" \
	$(YOSYS) -q -c check_synth.ys

mgv-core-harden:
	@echo "=== Yosys check: mgv_core_top (FI_HARDEN_EN=1, ECC_EN=1) ==="
	SYNTH_TOP=mgv_core_top \
	SYNTH_PARAMS="-GFI_HARDEN_EN=1 -GECC_EN=1" \
	SYNTH_FILES="$(MGV_CORE_SRCS)" \
	$(YOSYS) -q -c check_synth.ys

clean:
	@rm -f *.log *.json *.il
