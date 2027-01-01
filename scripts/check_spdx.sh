#!/usr/bin/env bash
# Copyright (c) 2026 Magen V Core Contributors
# SPDX-License-Identifier: Apache-2.0
#
# Verify that all source files under rtl/, sim/, sw/, and scripts/ carry:
#   SPDX-License-Identifier: Apache-2.0

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

SCAN_DIRS=(rtl sim sw scripts)
EXPECTED="SPDX-License-Identifier: Apache-2.0"

checked=0
missing=0

while IFS= read -r -d '' file; do
  case "${file}" in
    *.sv|*.svh|*.v|*.vh|*.c|*.h|*.cc|*.cpp|*.hpp|*.S|*.s|*.py|*.sh|*.ys|*.sby|*.eqy|*.sail|*.mk|*/Makefile)
      ;;
    *)
      continue
      ;;
  esac

  checked=$((checked + 1))
  if ! head -n 10 "${REPO_ROOT}/${file}" | grep -qF "${EXPECTED}"; then
    echo "MISSING SPDX: ${file}"
    missing=$((missing + 1))
  fi
done < <(
  cd "${REPO_ROOT}" && find "${SCAN_DIRS[@]}" \
    \( -path "*/.tools" \
       -o -path "*/.tools/*" \
       -o -path "*/work" \
       -o -path "*/work/*" \
       -o -path "*/obj_dir*" \
       -o -path "*/obj_test_*" \
       -o -path "*/__pycache__" \
       -o -path "*/__pycache__/*" \
       -o -path "*/sail_smt_cache" \
       -o -path "*/sail_smt_cache/*" \) -prune \
    -o -type f -print0 | sort -z
)

echo "check_spdx: checked ${checked} file(s), ${missing} missing header."
if [[ "${checked}" -eq 0 ]]; then
  echo "ERROR: check_spdx matched 0 files; check scan paths and prune rules." >&2
  exit 1
fi
if [[ "${missing}" -ne 0 ]]; then
  exit 1
fi
