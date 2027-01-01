# Copyright (c) 2026 Magen V Core Contributors
# SPDX-License-Identifier: Apache-2.0
#
# Unified RV32 + shared Formal Verification (SBY), EQY, and MCY Makefile.
# Uses .tools/oss-cad-suite/bin (yosys + slang plugin + sby + eqy + bitwuzla).

OSS_CAD_BIN := $(abspath $(CURDIR)/../../.tools/oss-cad-suite/bin)
export PATH := $(OSS_CAD_BIN):$(PATH)

SBY       := sby
SBY_FLAGS := -f
EQY       := eqy
EQY_FLAGS := -f -j 8

.PHONY: all ecc icache eqy-ecc eqy-fi-ctrl rv-all clean

all: rv-all ecc icache eqy-ecc eqy-fi-ctrl

ecc:
	@mkdir -p work
	$(SBY) $(SBY_FLAGS) --prefix work/fv_ecc_secded fv_ecc_secded.sby prove cover

icache:
	@mkdir -p work
	$(SBY) $(SBY_FLAGS) --prefix work/fv_icache fv_icache.sby prove_ctrl bmc_protocol bmc_plru bmc_plru_err bmc_ecc1 cover

eqy-ecc:
	@mkdir -p work
	$(EQY) $(EQY_FLAGS) -d work/eqy_ecc_secded eqy/eqy_ecc_secded.eqy

eqy-fi-ctrl:
	@mkdir -p work
	$(EQY) $(EQY_FLAGS) -d work/eqy_fi_ctrl eqy/eqy_fi_ctrl.eqy

include rv/rv_unit.mk
include rv/rv_core.mk

rv-all: rv-unit-all rv-core-all rv-full-all

clean:
	rm -rf work
