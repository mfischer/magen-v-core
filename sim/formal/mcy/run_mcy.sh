#!/bin/bash
# Copyright (c) 2026 Magen V Core Contributors
# SPDX-License-Identifier: Apache-2.0
#
# Run bounded MCY mutation-testing suites inside sim/formal/work/mcy_<mod>
# so sim/formal/mcy/ stays clean of runtime databases and task dirs.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FORMAL_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
REPO_ROOT="$(cd "$FORMAL_DIR/../.." && pwd)"
OSS_CAD_BIN="$REPO_ROOT/.tools/oss-cad-suite/bin"

if [ ! -x "$OSS_CAD_BIN/mcy" ]; then
  echo "ERROR: mcy not found at $OSS_CAD_BIN/mcy" >&2
  exit 1
fi

export PATH="$OSS_CAD_BIN:$PATH"

JOBS="${MCY_JOBS:-16}"
KEEP_WORK=1
MODULES=()

while [ $# -gt 0 ]; do
  case "$1" in
    -j|--jobs)
      JOBS="$2"
      shift 2
      ;;
    --clean)
      KEEP_WORK=0
      shift
      ;;
    -h|--help)
      echo "Usage: $0 [-j N] [--clean] [rv_pmp rv_dm]"
      exit 0
      ;;
    *)
      MODULES+=("$1")
      shift
      ;;
  esac
done

if [ ${#MODULES[@]} -eq 0 ]; then
  MODULES=(rv_pmp rv_dm)
fi

t_total_0=$(date +%s)

for mod in "${MODULES[@]}"; do
  src_dir="$SCRIPT_DIR/$mod"
  work_dir="$FORMAL_DIR/work/mcy_$mod"
  if [ ! -f "$src_dir/config.mcy" ]; then
    echo "ERROR: missing $src_dir/config.mcy" >&2
    exit 1
  fi

  echo "============================================================"
  echo "Running MCY for $mod (jobs=$JOBS, work=$work_dir)"
  echo "============================================================"
  rm -rf "$work_dir"
  mkdir -p "$work_dir"
  cp "$src_dir"/* "$work_dir/"
  chmod +x "$work_dir"/*.sh 2>/dev/null || true

  t0=$(date +%s)
  (
    cd "$work_dir"
    mcy init -f
    mcy run -j "$JOBS"
    mcy status
  )
  t1=$(date +%s)
  echo "[$mod] Elapsed: $((t1 - t0))s"
done

t_total_1=$(date +%s)
echo "============================================================"
echo "All MCY runs finished in $((t_total_1 - t_total_0))s"
echo "============================================================"

python3 "$SCRIPT_DIR/report_mcy.py" --work-dir "$FORMAL_DIR/work" "${MODULES[@]}"

if [ "$KEEP_WORK" -eq 0 ]; then
  for mod in "${MODULES[@]}"; do
    rm -rf "$FORMAL_DIR/work/mcy_$mod"
  done
fi
