#!/bin/bash
# Copyright (c) 2026 Magen V Core Contributors
# SPDX-License-Identifier: Apache-2.0
exec 2>&1
set -euo pipefail

REPO_ROOT="$(cd "$PRJDIR/../../../.." && pwd)"
bash "$SCRIPTS/create_mutated.sh" -o mutated.il
cp "$PRJDIR/test_fm.sby" "$PRJDIR/test_fm.sv" .
ln -sf "$REPO_ROOT/rtl/pkg/ahb5_pkg.sv" .
ln -sf "$REPO_ROOT/rtl/pkg/magen_v_fsm_pkg.sv" .
ln -sf "$REPO_ROOT/rtl/pkg/rv_isa_pkg.sv" .

set +e
sby -f test_fm.sby
rc=$?
set -e

status="TIMEOUT"
if [ -f test_fm/status ]; then
  raw=$(awk '{print $1}' test_fm/status)
  if [ "$raw" = "PASS" ] || [ "$raw" = "FAIL" ]; then
    status="$raw"
  fi
fi

echo "1 $status" > output.txt
exit 0
