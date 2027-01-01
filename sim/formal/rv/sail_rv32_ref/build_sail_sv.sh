#!/usr/bin/env bash
# Copyright (c) 2026 Magen V Core Contributors
# SPDX-License-Identifier: Apache-2.0
#
# Compile the RV32 single-step Sail reference models into SystemVerilog
# using the official Sail compiler (.tools/sail/bin/sail --sv).
# Output is generated into sim/formal/work/sail_rv32_ref/ (gitignored).

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../../.." && pwd)"
SAIL_BIN="${REPO_ROOT}/.tools/sail/bin/sail"
OUT_DIR="${REPO_ROOT}/sim/formal/work/sail_rv32_ref"

if [[ ! -x "${SAIL_BIN}" ]]; then
  echo "ERROR: Sail binary not found at ${SAIL_BIN}" >&2
  exit 1
fi

mkdir -p "${OUT_DIR}"

echo "Generating SystemVerilog via Sail --sv into ${OUT_DIR} ..."
# Copy Sail runtime header locally so SBY can copy it alongside generated models.
cp "${REPO_ROOT}/.tools/sail/share/sail/lib/sv/sail_modules.sv" "${OUT_DIR}/sail_modules.sv"

build_model() {
  local mod_name="$1"
  local sail_file="${SCRIPT_DIR}/${mod_name}.sail"
  local sv_file="${OUT_DIR}/${mod_name}.sv"

  "${SAIL_BIN}" \
    --sv \
    --sv-comb \
    --sv-nomem \
    --sv-no-write-flush \
    --sv-no-strings \
    --sv-no-unions \
    --sv-no-assertions \
    --sv-no-assert-fatal \
    --sv-int-size 64 \
    --sv-bits-size 64 \
    --sv-toplevel "${mod_name}" \
    --sv-output-dir "${OUT_DIR}" \
    "${sail_file}" \
    -o "${mod_name}"

  test -s "${sv_file}"
  # Sail 0.20.3 omits the explicit base type on enums; slang requires `logic`.
  sed -i 's/typedef enum \[/typedef enum logic [/g' "${sv_file}"
  # Sail 0.20.3 emits `v_0 >>> signed'(sh)` instead of `signed'(v_0) >>> sh`,
  # which IEEE 1800-2017 evaluates as an unsigned logical right shift.
  sed -i "s/\([A-Za-z0-9_]*\) >>> signed'(\([^)]*\))/signed'(\1) >>> \2/g" "${sv_file}"
  # Append a flat-port wrapper in the same compilation unit for cross-tool instantiation.
  cat >> "${sv_file}" << EOF

module ${mod_name}_flat (
    input  logic [31:0] insn_i,
    input  logic [31:0] pc_i,
    input  logic [31:0] rs1_val_i,
    input  logic [31:0] rs2_val_i,
    input  logic [31:0] mem_rdata_i,
    input  logic [31:0] mtvec_base_i,
    output logic        supported_o,
    output logic        illegal_o,
    output logic        trap_o,
    output logic [4:0]  rd_addr_o,
    output logic [31:0] rd_wdata_o,
    output logic [31:0] pc_wdata_o,
    output logic [31:0] mem_addr_o,
    output logic [3:0]  mem_rmask_o,
    output logic [3:0]  mem_wmask_o,
    output logic [31:0] mem_wdata_o
);
    t_rvfi_ref_t res;
    ${mod_name} u_sail (
        .insn_0        (insn_i),
        .pc_0          (pc_i),
        .rs1_val_0     (rs1_val_i),
        .rs2_val_0     (rs2_val_i),
        .mem_rdata_0   (mem_rdata_i),
        .mtvec_base_0  (mtvec_base_i),
        .sail_return_3 (res)
    );
    assign supported_o = res.supported;
    assign illegal_o   = res.illegal;
    assign trap_o      = res.trap;
    assign rd_addr_o   = res.rd_addr;
    assign rd_wdata_o  = res.rd_wdata;
    assign pc_wdata_o  = res.pc_wdata;
    assign mem_addr_o  = res.mem_addr;
    assign mem_rmask_o = res.mem_rmask;
    assign mem_wmask_o = res.mem_wmask;
    assign mem_wdata_o = res.mem_wdata;
endmodule
EOF
}

build_model rv32imc_step
build_model rv32imcb_step

ls -la "${OUT_DIR}/rv32imc_step.sv" "${OUT_DIR}/rv32imcb_step.sv" "${OUT_DIR}/sail_modules.sv"
