#!/bin/bash
# Copyright (c) 2026 Magen V Core Contributors
# SPDX-License-Identifier: Apache-2.0
exec 2>&1
set -euo pipefail

REPO_ROOT="$(cd "$PRJDIR/../../../.." && pwd)"
bash "$SCRIPTS/create_mutated.sh" -c -o mutated.il
cp "$PRJDIR/test_eq.sby" "$PRJDIR/test_eq.sv" .
ln -sf "$REPO_ROOT/rtl/pkg/ahb5_pkg.sv" .
ln -sf "$REPO_ROOT/rtl/pkg/magen_v_fsm_pkg.sv" .
ln -sf "$REPO_ROOT/rtl/pkg/rv_isa_pkg.sv" .

set +e
sby -f test_eq.sby
rc=$?
set -e

status="TIMEOUT"
if [ -f test_eq/status ]; then
  raw=$(awk '{print $1}' test_eq/status)
  if [ "$raw" = "PASS" ] || [ "$raw" = "FAIL" ]; then
    status="$raw"
  fi
fi

echo "1 $status" > output.txt
exit 0
