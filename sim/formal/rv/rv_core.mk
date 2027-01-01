# Copyright (c) 2026 Magen V Core Contributors
# SPDX-License-Identifier: Apache-2.0
#
# Formal verification makefile for RV32 cores (+RVFI):
#   - rv-formal-core : YosysHQ riscv-formal checks for Magen V Lite (mgvl_core_top)
#   - rv-sail        : Official Sail (--sv) single-step equivalence for Magen V Lite
#   - rv-core-all    : Run both Magen V Lite suites
#   - rv-full-cfi    : SBY proofs for Magen V control-flow integrity (mgv_cfi)
#   - rv-full-fpu    : SBY proofs for RV32F units (mgv_fpu_wrap, magen_v_fp_cvt, regfile)
#   - rv-full-eqy    : Gate-level EQY proofs for mgv_decode, mgv_alu_dsp_bm, mgv_cfi
#   - rv-full-formal : YosysHQ riscv-formal checks for Magen V (mgv_core_top)
#   - rv-full-sail   : Official Sail (--sv) single-step equivalence for Magen V
#   - rv-full-all    : Run all Magen V formal and EQY suites
#
# Works both standalone (`make -f sim/formal/rv/rv_core.mk <target>`) and
# included from sim/formal/Makefile.

RV_CORE_DIR    := $(patsubst %/,%,$(dir $(lastword $(MAKEFILE_LIST))))
RV_FORMAL_DIR  := $(abspath $(RV_CORE_DIR)/..)
RV_REPO_ROOT   := $(abspath $(RV_CORE_DIR)/../../..)
RV_OSS_CAD_BIN := $(RV_REPO_ROOT)/.tools/oss-cad-suite/bin
RV_WORK_DIR    := $(RV_FORMAL_DIR)/work
RV_JOBS        ?= 6
RV_EQY         ?= eqy
RV_EQY_FLAGS   ?= -f -j 4

.PHONY: rv-formal-core rv-sail rv-core-all \
        rv-full-cfi rv-full-fpu rv-full-zcmp rv-full-eqy rv-full-formal rv-full-sail rv-full-all

rv-formal-core:
	python3 $(RV_CORE_DIR)/riscv_formal/run_checks.py -j $(RV_JOBS)

rv-sail:
	bash $(RV_CORE_DIR)/sail_rv32_ref/build_sail_sv.sh
	cd $(RV_CORE_DIR)/sail_rv32_ref && PATH=$(RV_OSS_CAD_BIN):$$PATH sby -f --prefix $(RV_WORK_DIR)/fv_mgvl_sail fv_mgvl_sail.sby bmc cover

rv-core-all: rv-formal-core rv-sail

rv-full-cfi:
	@mkdir -p $(RV_WORK_DIR)
	cd $(RV_CORE_DIR) && PATH=$(RV_OSS_CAD_BIN):$$PATH sby -f --prefix $(RV_WORK_DIR)/fv_mgv_cfi fv_mgv_cfi.sby prove_cfi1 prove_cfi0 cover

rv-full-fpu:
	@mkdir -p $(RV_WORK_DIR)
	cd $(RV_CORE_DIR) && PATH=$(RV_OSS_CAD_BIN):$$PATH sby -f --prefix $(RV_WORK_DIR)/fv_rv_fpu fv_rv_fpu.sby fpu_fast_prove fpu_cvt_prove fpu_off_ecc_prove cover

rv-full-zcmp:
	@mkdir -p $(RV_WORK_DIR)
	cd $(RV_CORE_DIR) && PATH=$(RV_OSS_CAD_BIN):$$PATH sby -f --prefix $(RV_WORK_DIR)/fv_mgv_zcmp fv_mgv_zcmp.sby prove cover

rv-full-eqy:
	@mkdir -p $(RV_WORK_DIR)
	cd $(RV_FORMAL_DIR) && PATH=$(RV_OSS_CAD_BIN):$$PATH $(RV_EQY) $(RV_EQY_FLAGS) -d $(RV_WORK_DIR)/eqy_mgv_decode eqy/eqy_mgv_decode.eqy
	cd $(RV_FORMAL_DIR) && PATH=$(RV_OSS_CAD_BIN):$$PATH $(RV_EQY) $(RV_EQY_FLAGS) -d $(RV_WORK_DIR)/eqy_mgv_bm     eqy/eqy_mgv_bm.eqy
	cd $(RV_FORMAL_DIR) && PATH=$(RV_OSS_CAD_BIN):$$PATH $(RV_EQY) $(RV_EQY_FLAGS) -d $(RV_WORK_DIR)/eqy_mgv_cfi    eqy/eqy_mgv_cfi.eqy

rv-full-formal:
	python3 $(RV_CORE_DIR)/riscv_formal/run_mgv_checks.py -j $(RV_JOBS)

rv-full-sail:
	bash $(RV_CORE_DIR)/sail_rv32_ref/build_sail_sv.sh
	cd $(RV_CORE_DIR)/sail_rv32_ref && PATH=$(RV_OSS_CAD_BIN):$$PATH sby -f --prefix $(RV_WORK_DIR)/fv_mgv_sail fv_mgv_sail.sby bmc cover

rv-full-all: rv-full-cfi rv-full-fpu rv-full-zcmp rv-full-eqy rv-full-formal rv-full-sail
