#!/usr/bin/env python3
# Copyright (c) 2026 Magen V Core Contributors
# SPDX-License-Identifier: Apache-2.0
"""Differential cosimulation driver for Magen V / Magen V Lite against sail_riscv_sim."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Optional, Sequence

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from rv_sail_cosim import (  # noqa: E402
    DEFAULT_RV_FULL_BIN,
    DEFAULT_RV_FULL_PLIC_BIN,
    DEFAULT_RV_LITE_BIN,
    DEFAULT_RV_LITE_PLIC_BIN,
    DEFAULT_SAIL,
    DEFAULT_SENTINEL_ADDR,
    run_rv_full_suite,
    run_rv_lite_suite,
)


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="Run Sail + Verilator RVFI differential cosimulation."
    )
    ap.add_argument(
        "--profile",
        choices=("lite", "full"),
        required=True,
        help="Core profile to run: lite (mgvl_soc_top) or full (mgv_soc_top)",
    )
    ap.add_argument("--sail", type=Path, default=DEFAULT_SAIL, help="Path to sail_riscv_sim")
    ap.add_argument("--verilator-bin", type=Path, default=None, help="Override CLIC Verilator binary")
    ap.add_argument("--plic-bin", type=Path, default=None, help="Override PLIC Verilator binary")
    ap.add_argument(
        "--sentinel-addr",
        type=lambda x: int(x, 0),
        default=DEFAULT_SENTINEL_ADDR,
        help="Sentinel write address",
    )
    ap.add_argument("--max-cycles", type=int, default=200000, help="Verilator max cycles")
    ap.add_argument("--timeout", type=int, default=60, help="Subprocess timeout in seconds")
    ap.add_argument("--require-rtl", action="store_true", help="Fail if Verilator binary is missing")
    ap.add_argument("-v", "--verbose", action="store_true", help="Print UART and trace notes")
    args = ap.parse_args(argv)

    if args.profile == "full":
        clic_bin = args.verilator_bin if args.verilator_bin is not None else DEFAULT_RV_FULL_BIN
        plic_bin = args.plic_bin if args.plic_bin is not None else DEFAULT_RV_FULL_PLIC_BIN
        return run_rv_full_suite(
            sail_bin=args.sail,
            clic_bin=clic_bin,
            plic_bin=plic_bin,
            sentinel_addr=args.sentinel_addr,
            max_cycles=args.max_cycles,
            timeout=args.timeout,
            require_rtl=args.require_rtl,
            verbose=args.verbose,
        )

    clic_bin = args.verilator_bin if args.verilator_bin is not None else DEFAULT_RV_LITE_BIN
    plic_bin = args.plic_bin if args.plic_bin is not None else DEFAULT_RV_LITE_PLIC_BIN
    return run_rv_lite_suite(
        sail_bin=args.sail,
        clic_bin=clic_bin,
        plic_bin=plic_bin,
        sentinel_addr=args.sentinel_addr,
        max_cycles=args.max_cycles,
        timeout=args.timeout,
        require_rtl=args.require_rtl,
        verbose=args.verbose,
    )


if __name__ == "__main__":
    sys.exit(main())
