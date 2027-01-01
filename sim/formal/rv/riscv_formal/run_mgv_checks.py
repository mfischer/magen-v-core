#!/usr/bin/env python3
# Copyright (c) 2026 Magen V Core Contributors
# SPDX-License-Identifier: Apache-2.0
#
# Generate and run YosysHQ riscv-formal checks against Magen V (mgv_core_top + RVFI).
# Generated .sby files and SBY work directories live under sim/formal/work/rv_mgv_formal/.

import argparse
import concurrent.futures
import os
import subprocess
import sys
import time
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parents[3]
FORMAL_DIR = REPO_ROOT / "sim" / "formal"
WORK_ROOT = FORMAL_DIR / "work" / "rv_mgv_formal"
RVF_DIR = REPO_ROOT / ".tools" / "riscv-formal"
OSS_BIN = REPO_ROOT / ".tools" / "oss-cad-suite" / "bin"

RTL_SRCS = [
    REPO_ROOT / "rtl" / "pkg" / "ahb5_pkg.sv",
    REPO_ROOT / "rtl" / "pkg" / "magen_v_fsm_pkg.sv",
    REPO_ROOT / "rtl" / "pkg" / "magen_v_top_pkg.sv",
    REPO_ROOT / "rtl" / "pkg" / "rv_isa_pkg.sv",
    REPO_ROOT / "rtl" / "common" / "magen_v_ecc_secded.sv",
    REPO_ROOT / "rtl" / "common" / "magen_v_sram_wrapper.sv",
    REPO_ROOT / "rtl" / "common" / "magen_v_icache_2way.sv",
    REPO_ROOT / "rtl" / "math" / "magen_v_div.sv",
    REPO_ROOT / "rtl" / "math" / "magen_v_fp_regfile.sv",
    REPO_ROOT / "rtl" / "math" / "magen_v_fp_fma.sv",
    REPO_ROOT / "rtl" / "math" / "magen_v_fp_div_sqrt.sv",
    REPO_ROOT / "rtl" / "math" / "magen_v_fp_cvt.sv",
    REPO_ROOT / "rtl" / "core" / "rv_regfile.sv",
    REPO_ROOT / "rtl" / "core" / "rv_pmp.sv",
    REPO_ROOT / "rtl" / "core" / "rv_triggers.sv",
    REPO_ROOT / "rtl" / "core" / "mgv_fetch.sv",
    REPO_ROOT / "rtl" / "core" / "mgv_decode.sv",
    REPO_ROOT / "rtl" / "core" / "mgv_alu_dsp_bm.sv",
    REPO_ROOT / "rtl" / "core" / "mgv_fpu_wrap.sv",
    REPO_ROOT / "rtl" / "core" / "mgv_cfi.sv",
    REPO_ROOT / "rtl" / "core" / "mgv_lsu.sv",
    REPO_ROOT / "rtl" / "core" / "mgv_ex_ctrl.sv",
    REPO_ROOT / "rtl" / "core" / "mgv_core_top.sv",
    SCRIPT_DIR / "mgv_rvfi_wrapper.sv",
]

# Magen V has a 3-stage fetch pipeline (IF1 -> IF2 -> IF/EX), so check cycles
# include headroom for fetch fill and multi-cycle execution.
CONSISTENCY_CHECKS = [
    # (name, start_reset_cycles, trig_cycle, check_cycle)
    ("reg",    1, None, 13),
    ("pc_fwd", 1, None, 13),
    ("pc_bwd", 1, None, 13),
    ("unique", 1, 7,    13),
    ("causal", 1, None, 13),
]

INSN_CHECKS = [
    "add", "sub", "addi", "sll", "sra", "slt",
    "beq", "bne",
    "jal", "jalr",
    "lw", "lh", "lb", "sw", "sh", "sb",
    "c_addi", "c_lw", "c_sw", "c_jal", "c_jr",
    "mul", "mulh", "div", "rem",
]

SLOW_INSNS = {"div", "divu", "rem", "remu"}


def build_defines_sv(
    checker_mod: str,
    reset_cycles: int,
    check_cycle: int,
    trig_cycle: int | None = None,
    insn_name: str | None = None,
) -> str:
    lines = [
        "`define RISCV_FORMAL",
        "`define RISCV_FORMAL_NRET 1",
        "`define RISCV_FORMAL_XLEN 32",
        "`define RISCV_FORMAL_ILEN 32",
        "`define RISCV_FORMAL_CHANNEL_IDX 0",
        "`define RISCV_FORMAL_COMPRESSED",
        "`define RISCV_FORMAL_ALIGNED_MEM",
        "`define RISCV_FORMAL_ALTOPS",
        f"`define RISCV_FORMAL_CHECKER {checker_mod}",
        f"`define RISCV_FORMAL_RESET_CYCLES {reset_cycles}",
        f"`define RISCV_FORMAL_CHECK_CYCLE {check_cycle}",
    ]
    if trig_cycle is not None:
        lines.append(f"`define RISCV_FORMAL_TRIG_CYCLE {trig_cycle}")
    if insn_name is not None:
        lines.append(f"`define RISCV_FORMAL_INSN_MODEL rvfi_insn_{insn_name}")
    return "\n".join(lines) + "\n"


def write_sby(
    check_name: str,
    mode: str,
    depth: int,
    engine: str,
    defines_text: str,
    checker_file: Path,
    insn_file: Path | None = None,
) -> Path:
    cfg_dir = WORK_ROOT / "cfg"
    cfg_dir.mkdir(parents=True, exist_ok=True)
    def_path = cfg_dir / f"{check_name}_defines.sv"
    def_path.write_text(defines_text)

    slang_names = " ".join(p.name for p in RTL_SRCS)
    slang_flags = (
        "-DRISCV_FORMAL_ALTOPS "
        "-GICACHE_KB=0 -GPMP_EN=0 -GPMP_REGIONS=0 -GDBG_EN=0 -GTRIG_COMPS=0 "
        "-GBM_EN=0 -GFPU_EN=0 -GCFI_EN=0 -GZCMP_EN=0 -GWG_EN=0 "
    )
    vlog_files = [
        def_path.name,
        "rvfi_macros.vh",
        "mgv_rvfi_wrapper.sv",
        "rvfi_testbench.sv",
        checker_file.name,
    ]
    if insn_file is not None:
        vlog_files.append(insn_file.name)
    vlog_names = " ".join(vlog_files)

    files_list = [str(p) for p in RTL_SRCS] + [
        str(def_path),
        str(RVF_DIR / "checks" / "rvfi_macros.vh"),
        str(RVF_DIR / "checks" / "rvfi_testbench.sv"),
        str(checker_file),
    ]
    if insn_file is not None:
        files_list.append(str(insn_file))

    sby_text = f"""[options]
mode {mode}
depth {depth}
append 0

[engines]
{engine}

[script]
plugin -i slang
read_slang -USYNTHESIS -DFORMAL -DRVFI {slang_flags}--top mgv_rvfi_bridge {slang_names}
read_verilog -sv -formal -DYOSYS -DRVFI_WRAPPER_ONLY {vlog_names}
prep -top rvfi_testbench

[files]
""" + "\n".join(files_list) + "\n"

    sby_path = cfg_dir / f"{check_name}.sby"
    sby_path.write_text(sby_text)
    return sby_path


def run_one_check(job: tuple[str, Path]) -> tuple[str, bool, float, str]:
    name, sby_path = job
    out_dir = WORK_ROOT / name
    env = os.environ.copy()
    env["PATH"] = f"{OSS_BIN}:{env.get('PATH', '')}"
    t0 = time.monotonic()
    try:
        res = subprocess.run(
            ["sby", "-f", "-d", str(out_dir), str(sby_path)],
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=300,
        )
    except subprocess.TimeoutExpired:
        dt = time.monotonic() - t0
        return (name, False, dt, "TIMEOUT")
    dt = time.monotonic() - t0
    ok = res.returncode == 0
    detail = ""
    if not ok:
        lines = [ln for ln in res.stdout.splitlines() if ln.strip()]
        detail = "\n".join(lines[-20:])
    return (name, ok, dt, detail)


def main() -> int:
    parser = argparse.ArgumentParser(description="Run riscv-formal checks on Magen V (mgv_core_top)")
    parser.add_argument("--jobs", "-j", type=int, default=6, help="Parallel SBY workers")
    parser.add_argument("--only", nargs="*", help="Run only named checks (e.g. reg insn_add)")
    parser.add_argument("--mode", choices=["bmc", "cover"], default="bmc")
    parser.add_argument("--engine", default="smtbmc bitwuzla")
    args = parser.parse_args()

    WORK_ROOT.mkdir(parents=True, exist_ok=True)
    jobs: list[tuple[str, Path]] = []

    if args.mode == "bmc":
        for name, reset_c, trig_c, check_c in CONSISTENCY_CHECKS:
            if args.only and name not in args.only:
                continue
            defs = build_defines_sv(
                checker_mod=f"rvfi_{name}_check",
                reset_cycles=reset_c,
                check_cycle=check_c,
                trig_cycle=trig_c,
            )
            sby_p = write_sby(
                check_name=name,
                mode="bmc",
                depth=check_c + 1,
                engine=args.engine,
                defines_text=defs,
                checker_file=RVF_DIR / "checks" / f"rvfi_{name}_check.sv",
            )
            jobs.append((name, sby_p))

    for insn in INSN_CHECKS:
        name = f"insn_{insn}"
        if args.only and name not in args.only:
            continue
        check_c = 13 if insn in SLOW_INSNS else 12
        depth = check_c + 1
        defs = build_defines_sv(
            checker_mod="rvfi_insn_check",
            reset_cycles=1,
            check_cycle=check_c,
            insn_name=insn,
        )
        sby_p = write_sby(
            check_name=name if args.mode == "bmc" else f"{name}_cover",
            mode=args.mode,
            depth=depth,
            engine=args.engine,
            defines_text=defs,
            checker_file=RVF_DIR / "checks" / "rvfi_insn_check.sv",
            insn_file=RVF_DIR / "insns" / f"insn_{insn}.v",
        )
        jobs.append((sby_p.stem, sby_p))

    if not jobs:
        print("No matching checks selected.")
        return 1

    print(f"Running {len(jobs)} Magen V riscv-formal checks (mode={args.mode}, jobs={args.jobs})...")
    results: list[tuple[str, bool, float, str]] = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as ex:
        for res in ex.map(run_one_check, jobs):
            results.append(res)
            status = "PASS" if res[1] else "FAIL"
            print(f"  [{status}] {res[0]:16s} ({res[2]:5.1f}s)")

    passed = sum(1 for r in results if r[1])
    failed = len(results) - passed
    print(f"\nSUMMARY: {passed}/{len(results)} PASS, {failed} FAIL")
    if failed:
        for name, ok, _, detail in results:
            if not ok:
                print(f"\n--- FAIL: {name} ---\n{detail}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
