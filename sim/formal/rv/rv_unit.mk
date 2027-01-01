# Copyright (c) 2026 Magen V Core Contributors
# SPDX-License-Identifier: Apache-2.0
#
# RV32 Unit Formal (SBY) and Post-Synthesis Gate Equivalence (EQY) Makefile.
# Runnable directly via: make -f sim/formal/rv/rv_unit.mk <target>
# or included from sim/formal/Makefile.

RV_UNIT_DIR    := $(patsubst %/,%,$(dir $(abspath $(lastword $(MAKEFILE_LIST)))))
RV_FORMAL_DIR  := $(abspath $(RV_UNIT_DIR)/..)
RV_REPO_ROOT   := $(abspath $(RV_FORMAL_DIR)/../..)
RV_OSS_CAD_BIN ?= $(RV_REPO_ROOT)/.tools/oss-cad-suite/bin
RV_WORK_DIR    := $(RV_FORMAL_DIR)/work

ifeq ($(filter $(RV_OSS_CAD_BIN),$(subst :, ,$(PATH))),)
export PATH := $(RV_OSS_CAD_BIN):$(PATH)
endif

RV_SBY       ?= sby
RV_SBY_FLAGS ?= -f
RV_EQY       ?= eqy
RV_EQY_FLAGS ?= -f -j 4

.PHONY: rv-pmp rv-irq rv-dm rv-div rv-iopmp rv-eqy rv-mcy rv-unit-all

rv-pmp:
	@mkdir -p $(RV_WORK_DIR)
	cd $(RV_UNIT_DIR) && $(RV_SBY) $(RV_SBY_FLAGS) --prefix $(RV_WORK_DIR)/fv_rv_pmp fv_rv_pmp.sby smepmp1_prove smepmp1_bmc smepmp0_prove cover

rv-irq:
	@mkdir -p $(RV_WORK_DIR)
	cd $(RV_UNIT_DIR) && $(RV_SBY) $(RV_SBY_FLAGS) --prefix $(RV_WORK_DIR)/fv_rv_irq fv_rv_irq.sby clint_prove clic_bmc clic_pipe_bmc plic_bmc cover

rv-dm:
	@mkdir -p $(RV_WORK_DIR)
	cd $(RV_UNIT_DIR) && $(RV_SBY) $(RV_SBY_FLAGS) --prefix $(RV_WORK_DIR)/fv_rv_dm fv_rv_dm.sby dm_bmc dm_fi trig_prove cover

rv-div:
	@mkdir -p $(RV_WORK_DIR)
	cd $(RV_UNIT_DIR) && $(RV_SBY) $(RV_SBY_FLAGS) --prefix $(RV_WORK_DIR)/fv_rv_div fv_rv_div.sby div_bmc div_prove cover

rv-iopmp:
	@mkdir -p $(RV_WORK_DIR)
	cd $(RV_UNIT_DIR) && $(RV_SBY) $(RV_SBY_FLAGS) --prefix $(RV_WORK_DIR)/fv_rv_iopmp fv_rv_iopmp.sby prove cover

rv-eqy:
	@mkdir -p $(RV_WORK_DIR)
	cd $(RV_FORMAL_DIR) && $(RV_EQY) $(RV_EQY_FLAGS) -d $(RV_WORK_DIR)/eqy_rv_pmp    eqy/eqy_rv_pmp.eqy
	cd $(RV_FORMAL_DIR) && $(RV_EQY) $(RV_EQY_FLAGS) -d $(RV_WORK_DIR)/eqy_rv_iopmp  eqy/eqy_rv_iopmp.eqy
	cd $(RV_FORMAL_DIR) && $(RV_EQY) $(RV_EQY_FLAGS) -d $(RV_WORK_DIR)/eqy_rv_decode eqy/eqy_rv_decode.eqy
	cd $(RV_FORMAL_DIR) && $(RV_EQY) $(RV_EQY_FLAGS) -d $(RV_WORK_DIR)/eqy_rv_clic   eqy/eqy_rv_clic.eqy
	cd $(RV_FORMAL_DIR) && $(RV_EQY) $(RV_EQY_FLAGS) -d $(RV_WORK_DIR)/eqy_rv_plic   eqy/eqy_rv_plic.eqy

rv-mcy:
	bash $(RV_FORMAL_DIR)/mcy/run_mcy.sh rv_pmp rv_dm

rv-unit-all: rv-pmp rv-irq rv-dm rv-div rv-iopmp rv-eqy
