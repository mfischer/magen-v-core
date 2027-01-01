#!/usr/bin/env python3
# Copyright (c) 2026 Magen V Core Contributors
# SPDX-License-Identifier: Apache-2.0
"""Differential cosimulation driver comparing Verilator RV32IMC RVFI traces against sail_riscv_sim."""

from __future__ import annotations

import argparse
import dataclasses
import json
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
DEFAULT_SAIL = REPO_ROOT / ".tools" / "sail-riscv" / "bin" / "sail_riscv_sim"
DEFAULT_RV_TESTS_DIR = REPO_ROOT / "sw" / "rv_tests"
DEFAULT_RV_LITE_BIN = REPO_ROOT / "sim" / "verilator" / "obj_dir_rv_lite" / "Vmgvl_soc_top"
DEFAULT_RV_LITE_PLIC_BIN = REPO_ROOT / "sim" / "verilator" / "obj_dir_rv_lite_plic" / "Vmgvl_soc_top"
DEFAULT_RV_FULL_BIN = REPO_ROOT / "sim" / "verilator" / "obj_dir_rv_full" / "Vmgv_soc_top"
DEFAULT_RV_FULL_PLIC_BIN = REPO_ROOT / "sim" / "verilator" / "obj_dir_rv_full_plic" / "Vmgv_soc_top"
DEFAULT_SENTINEL_ADDR = 0x20007FF0
PASS_SENTINELS = {0x00000000, 0x600D0000}

# Non-deterministic wall-cycle / timer CSRs whose read values may differ between RTL and Sail.
NONDET_COUNTER_CSRS = {0xB00, 0xB80, 0xC00, 0xC80, 0xC01, 0xC81}

RV_DET_CLIC_TESTS = [
    "rv_alu_shift.elf",
    "rv_branch_jump.elf",
    "rv_rvc.elf",
    "rv_mul_div.elf",
    "rv_rand_s1.elf",
    "rv_rand_s2.elf",
]

RV_DET_PLIC_TESTS = [
    "rv_lsu_mem.elf",
    "rv_csr_trap.elf",
]

RV_SOLO_TESTS = [
    ("rv_smoke_clic.elf", "clic"),
    ("rv_smoke_plic.elf", "plic"),
]

RV_FULL_DET_CLIC_TESTS = RV_DET_CLIC_TESTS + [
    "rv_bitmanip.elf",
    "rv_full_rand_s1.elf",
    "rv_full_rand_s2.elf",
]

RV_FULL_DET_PLIC_TESTS = RV_DET_PLIC_TESTS + [
    "rv_fpu.elf",
    "rv_zicfilp.elf",
]

RV_FULL_SOLO_TESTS = [
    ("rv_zicfiss.elf", "clic"),
    ("rv_icache.elf", "clic"),
    ("rv_smoke_clic.elf", "clic"),
    ("rv_smoke_plic.elf", "plic"),
]

HDR_RE = re.compile(r"^\[(\d+)\]\s+\[([MUS])\]:\s+0x([0-9a-fA-F]+)\s+\(0x([0-9a-fA-F]+)\)\s*(.*)$")
GPR_RE = re.compile(r"^x(\d+)\s+<-\s+0x([0-9a-fA-F]+)$")
MEM_W_RE = re.compile(r"^mem\[W,0x([0-9a-fA-F]+)\]\s+<-\s+0x([0-9a-fA-F]+)$")
MEM_R_RE = re.compile(r"^mem\[R,0x([0-9a-fA-F]+)\]\s+->\s+0x([0-9a-fA-F]+)$")


@dataclasses.dataclass
class TraceEntry:
    seq: int
    pc: int
    insn: int
    rd_addr: int
    rd_wdata: int
    mode: str = "M"
    disasm: str = ""
    mem_we: bool = False
    mem_addr: int = 0
    mem_wdata: int = 0


@dataclasses.dataclass
class RvTestOutcome:
    name: str
    ref_status: str
    insns: int
    sentinel_str: str
    rtl_status: str
    cosim_status: str
    overall_ok: bool
    note: str
    elapsed_s: float


def _strip_jsonc(text: str) -> str:
    out: List[str] = []
    i = 0
    n = len(text)
    in_str = False
    while i < n:
        c = text[i]
        if in_str:
            out.append(c)
            if c == "\\" and i + 1 < n:
                out.append(text[i + 1])
                i += 2
                continue
            if c == '"':
                in_str = False
            i += 1
        elif c == '"':
            in_str = True
            out.append(c)
            i += 1
        elif c == "/" and i + 1 < n and text[i + 1] == "/":
            while i < n and text[i] != "\n":
                i += 1
        else:
            out.append(c)
            i += 1
    return "".join(out)


def _make_region(base: int, size: int, mem_type: str, exec_ok: bool, wr_ok: bool) -> Dict[str, object]:
    return {
        "base": {"len": 64, "value": hex(base)},
        "size": {"len": 64, "value": hex(size)},
        "attributes": {
            "mem_type": mem_type,
            "cacheable": mem_type == "MainMemory",
            "coherent": True,
            "executable": exec_ok,
            "readable": True,
            "writable": wr_ok,
            "read_idempotent": mem_type == "MainMemory",
            "write_idempotent": mem_type == "MainMemory",
            "misaligned_exceptions": {
                "load_store": {"None": None},
                "vector": {"None": None},
                "amo": "AccessFault",
                "lrsc": "AccessFault",
            },
            "atomic_support": "AMONone",
            "misaligned_atomicity_granule_size_exp": 0,
            "vector_misaligned_atomicity_granule_size_exp": 0,
            "reservability": "RsrvNone",
            "supports_cbo_zero": False,
            "supports_pte_read": False,
            "supports_pte_write": False,
        },
        "include_in_device_tree": mem_type == "MainMemory",
    }


def generate_sail_config(sail_bin: Path, out_path: Path, profile: str = "lite") -> Path:
    """Create a validated Sail JSON config matching mgvl_soc_top (lite) or mgv_soc_top (full)."""
    raw = subprocess.check_output(
        [str(sail_bin), "--rv32", "--print-default-config"],
        text=True,
    )
    cfg = json.loads(_strip_jsonc(raw))

    is_full = (profile == "full")
    cfg["base"]["hpmevent_width_bits"] = 32
    cfg["base"]["mcountinhibit"]["supported"] = False
    cfg["base"]["writable_hpm_counters"]["value"] = "0x0"
    cfg["base"]["mcounteren_writable_bits"]["value"] = "0x7"
    cfg["base"]["scounteren_writable_bits"]["value"] = "0x0"
    cfg["base"]["hcounteren_writable_bits"]["value"] = "0x0"
    cfg["base"]["medeleg"]["delegatable_bits"]["value"] = "0x0"
    cfg["base"]["mstatus"]["fs_legal_states"] = "ExtContext_FourState" if is_full else "ExtContext_Off"
    cfg["base"]["mstatus"]["vs_legal_states"] = "ExtContext_Off"

    cfg["memory"]["physaddr_bits"] = 32
    cfg["memory"]["dtb_address"]["value"] = "0x0"
    cfg["memory"]["pmp"]["grain"] = 0
    cfg["memory"]["pmp"]["count"] = 16
    cfg["memory"]["pmp"]["usable_count"] = 16 if is_full else 8
    cfg["memory"]["pmp"]["tor_supported"] = True
    cfg["memory"]["pmp"]["na4_supported"] = True
    cfg["memory"]["pmp"]["napot_supported"] = True
    cfg["memory"]["misaligned"]["exceptions"]["load_store"] = {"Some": "AlignmentException"}
    cfg["memory"]["regions"] = [
        _make_region(0x00000000, 0x00020000, "MainMemory", True, True),
        _make_region(0x20000000, 0x00020000, "MainMemory", True, True),
        _make_region(0x40000000, 0x00400000, "MainMemory", False, True),
        _make_region(0x48000000, 0x00010000, "IOMemory", False, True),
    ]

    cfg["platform"]["clint"]["supported"] = True
    cfg["platform"]["clint"]["base"] = 0x48000000
    cfg["platform"]["clint"]["size"] = 0xC000
    cfg["platform"]["simple_interrupt_generator"]["supported"] = False
    cfg["platform"]["simple_interrupt_generator"]["base"] = 0

    ext = cfg["extensions"]
    for k, v in ext.items():
        if isinstance(v, dict):
            if "supported" in v:
                v["supported"] = False
            for sv in v.values():
                if isinstance(sv, dict) and "supported" in sv:
                    sv["supported"] = False
    ext["V"]["support_level"] = "Disabled"
    ext["M"]["supported"] = True
    ext["M"]["mutable_misa"] = False
    ext["C"]["mutable_misa"] = False
    ext["U"]["supported"] = True
    ext["U"]["mutable_misa"] = False
    ext["Zca"]["supported"] = True
    ext["Zicsr"]["supported"] = True
    ext["Zicntr"]["supported"] = True
    ext["Zifencei"]["supported"] = True
    ext["Zba"]["supported"] = True
    ext["Zbb"]["supported"] = True
    ext["Zbc"]["supported"] = True
    ext["Zbs"]["supported"] = True
    ext["Zicfilp"]["supported"] = True
    if is_full:
        ext["F"]["supported"] = True
        ext["F"]["mutable_misa"] = False
        ext["Zcb"]["supported"] = True
        ext["Zcf"]["supported"] = True

    out_path.write_text(json.dumps(cfg, indent=2), encoding="utf-8")
    return out_path


def is_nondet_counter_read(insn: int) -> bool:
    if (insn & 0x7F) != 0x73:
        return False
    funct3 = (insn >> 12) & 0x7
    if funct3 not in (1, 2, 3, 5, 6, 7):
        return False
    csr = (insn >> 20) & 0xFFF
    return csr in NONDET_COUNTER_CSRS


def parse_sail_trace(trace_path: Path, sentinel_addr: int) -> Tuple[List[TraceEntry], Optional[int]]:
    entries: List[TraceEntry] = []
    cur: Optional[TraceEntry] = None
    sentinel_val: Optional[int] = None
    target = sentinel_addr & 0xFFFFFFFF

    with trace_path.open("r", encoding="utf-8", errors="replace") as fh:
        for raw in fh:
            line = raw.strip()
            if not line:
                continue
            m = HDR_RE.match(line)
            if m:
                if cur is not None:
                    entries.append(cur)
                    if cur.mem_we and cur.mem_addr == target:
                        sentinel_val = cur.mem_wdata
                        cur = None
                        break
                insn_val = int(m.group(4), 16)
                if (insn_val & 0x3) != 0x3:
                    insn_val &= 0xFFFF
                cur = TraceEntry(
                    seq=int(m.group(1)),
                    pc=int(m.group(3), 16) & 0xFFFFFFFF,
                    insn=insn_val,
                    rd_addr=0,
                    rd_wdata=0,
                    mode=m.group(2),
                    disasm=m.group(5).strip(),
                )
                continue
            if cur is None:
                continue
            gm = GPR_RE.match(line)
            if gm:
                reg = int(gm.group(1))
                val = int(gm.group(2), 16) & 0xFFFFFFFF
                if reg != 0:
                    cur.rd_addr = reg
                    cur.rd_wdata = val
                continue
            wm = MEM_W_RE.match(line)
            if wm:
                cur.mem_we = True
                cur.mem_addr = int(wm.group(1), 16) & 0xFFFFFFFF
                cur.mem_wdata = int(wm.group(2), 16) & 0xFFFFFFFF
                continue

    if cur is not None:
        entries.append(cur)
        if cur.mem_we and cur.mem_addr == target:
            sentinel_val = cur.mem_wdata

    return entries, sentinel_val


def parse_rtl_rvfi_trace(trace_path: Path) -> Tuple[List[TraceEntry], Optional[int]]:
    entries: List[TraceEntry] = []
    mode_map = {0: "U", 1: "S", 3: "M"}
    with trace_path.open("r", encoding="utf-8", errors="replace") as fh:
        for raw in fh:
            line = raw.strip()
            if not line:
                continue
            rec = json.loads(line)
            insn_val = int(rec["insn"], 0)
            if (insn_val & 0x3) != 0x3:
                insn_val &= 0xFFFF
            rd_wen = bool(rec.get("rd_wen", False))
            rd_addr = int(rec.get("rd_addr", 0)) if rd_wen else 0
            rd_wdata = (int(rec.get("rd_wdata", 0), 0) if isinstance(rec.get("rd_wdata", 0), str) else int(rec.get("rd_wdata", 0))) if rd_addr != 0 else 0
            entries.append(
                TraceEntry(
                    seq=int(rec["seq"]),
                    pc=int(rec["pc"], 0) & 0xFFFFFFFF,
                    insn=insn_val,
                    rd_addr=rd_addr,
                    rd_wdata=rd_wdata & 0xFFFFFFFF,
                    mode=mode_map.get(int(rec.get("mode", 3)), "?"),
                    mem_we=bool(rec.get("mem_we", False)),
                    mem_addr=int(rec.get("mem_addr", "0"), 0) & 0xFFFFFFFF,
                    mem_wdata=int(rec.get("mem_wdata", "0"), 0) & 0xFFFFFFFF,
                )
            )
    return entries, (entries[-1].mem_wdata if entries and entries[-1].mem_we else None)


def compare_traces(
    rtl: Sequence[TraceEntry],
    sail: Sequence[TraceEntry],
    verbose: bool = False,
) -> Tuple[bool, str]:
    n = min(len(rtl), len(sail))
    for i in range(n):
        r = rtl[i]
        s = sail[i]
        if r.pc != s.pc:
            msg = f"#{i} PC rtl=0x{r.pc:08x} sail=0x{s.pc:08x} insn=0x{r.insn:08x}"
            return False, msg
        if r.insn != s.insn:
            msg = f"#{i} @0x{r.pc:08x} INSN rtl=0x{r.insn:08x} sail=0x{s.insn:08x}"
            return False, msg
        if r.rd_addr != s.rd_addr:
            msg = f"#{i} @0x{r.pc:08x} RD rtl=x{r.rd_addr} sail=x{s.rd_addr} insn=0x{r.insn:08x}"
            return False, msg
        if r.rd_wdata != s.rd_wdata:
            if is_nondet_counter_read(r.insn):
                if verbose:
                    print(f"  [note] #{i} @0x{r.pc:08x} cycle/time CSR read differs (expected): rtl=0x{r.rd_wdata:08x} sail=0x{s.rd_wdata:08x}")
                continue
            msg = (
                f"#{i} @0x{r.pc:08x} x{r.rd_addr} rtl=0x{r.rd_wdata:08x} "
                f"sail=0x{s.rd_wdata:08x} insn=0x{r.insn:08x}"
            )
            return False, msg

    if len(rtl) != len(sail):
        return False, f"len mismatch rtl={len(rtl)} sail={len(sail)}"
    return True, f"exact match ({n} insns)"


def run_rv_cosim_test(
    elf_path: Path,
    verilator_bin: Path,
    sail_bin: Path,
    sail_cfg: Path,
    work_dir: Path,
    sentinel_addr: int = DEFAULT_SENTINEL_ADDR,
    max_cycles: int = 200000,
    timeout: int = 60,
    require_rtl: bool = True,
    verbose: bool = False,
) -> RvTestOutcome:
    t0 = time.monotonic()
    name = elf_path.name
    if not elf_path.is_file():
        return RvTestOutcome(name, "ERR", 0, "-", "SKIP", "-", False, f"missing ELF: {elf_path}", 0.0)
    if not verilator_bin.is_file():
        st = "MISSING" if require_rtl else "SKIP"
        return RvTestOutcome(name, "SKIP", 0, "-", st, "-", not require_rtl, f"missing {verilator_bin}", 0.0)

    rtl_trace = work_dir / f"{elf_path.stem}_rtl.jsonl"
    sail_trace = work_dir / f"{elf_path.stem}_sail.txt"

    vcmd = [
        str(verilator_bin),
        "--elf", str(elf_path),
        "--trace", str(rtl_trace),
        "--sentinel-addr", f"0x{sentinel_addr:08x}",
        "--max-cycles", str(max_cycles),
    ]
    vproc = subprocess.run(vcmd, capture_output=True, text=True, timeout=timeout, check=False)
    if verbose and (vproc.stdout.strip() or vproc.stderr.strip()):
        print(f"--- [{name}] Verilator ---\n{vproc.stdout}{vproc.stderr}", end="")

    rtl_sent_ok = "sentinel " in vproc.stderr
    rtl_ok = (vproc.returncode == 0) and ("FAIL" not in vproc.stdout) and rtl_sent_ok
    rtl_entries, rtl_sval = parse_rtl_rvfi_trace(rtl_trace) if rtl_trace.is_file() else ([], None)
    if not rtl_ok:
        note = next((ln.strip() for ln in vproc.stdout.splitlines() if "FAIL" in ln), f"RTL rc={vproc.returncode}")
        return RvTestOutcome(name, "SKIP", len(rtl_entries), "-", "FAIL", "-", False, note[:48], time.monotonic() - t0)

    inst_limit = max(len(rtl_entries) + 128, 2000)
    scmd = [
        str(sail_bin),
        "--config", str(sail_cfg),
        "--inst-limit", str(inst_limit),
        "--trace-instr",
        "--trace-gpr",
        "--trace-mem",
        "--trace-output", str(sail_trace),
        str(elf_path),
    ]
    sproc = subprocess.run(scmd, capture_output=True, text=True, timeout=timeout, check=False)
    if verbose and sproc.stderr.strip():
        print(f"--- [{name}] Sail stderr ---\n{sproc.stderr}", end="")
    if sproc.returncode != 0:
        return RvTestOutcome(name, "FAIL", len(rtl_entries), "-", "PASS", "-", False, f"Sail rc={sproc.returncode}", time.monotonic() - t0)

    sail_entries, sail_sval = parse_sail_trace(sail_trace, sentinel_addr)
    sail_ok = (sail_sval in PASS_SENTINELS)
    sval_str = f"0x{sail_sval:08x}" if sail_sval is not None else "none"
    if not sail_ok:
        return RvTestOutcome(name, "FAIL", len(sail_entries), sval_str, "PASS", "DIFF", False, "Sail missed PASS sentinel", time.monotonic() - t0)

    match_ok, diff_note = compare_traces(rtl_entries, sail_entries, verbose=verbose)
    return RvTestOutcome(
        name=name,
        ref_status="PASS",
        insns=len(rtl_entries),
        sentinel_str=sval_str,
        rtl_status="PASS",
        cosim_status="MATCH" if match_ok else "DIFF",
        overall_ok=match_ok,
        note=diff_note[:56],
        elapsed_s=time.monotonic() - t0,
    )


def run_rv_solo_test(
    elf_path: Path,
    verilator_bin: Path,
    sentinel_addr: int = DEFAULT_SENTINEL_ADDR,
    max_cycles: int = 200000,
    timeout: int = 60,
    require_rtl: bool = True,
    verbose: bool = False,
) -> RvTestOutcome:
    t0 = time.monotonic()
    name = elf_path.name
    if not elf_path.is_file():
        return RvTestOutcome(name, "SKIP", 0, "-", "ERR", "-", False, f"missing ELF: {elf_path}", 0.0)
    if not verilator_bin.is_file():
        st = "MISSING" if require_rtl else "SKIP"
        return RvTestOutcome(name, "SKIP", 0, "-", st, "-", not require_rtl, f"missing {verilator_bin}", 0.0)

    vcmd = [
        str(verilator_bin),
        "--elf", str(elf_path),
        "--sentinel-addr", f"0x{sentinel_addr:08x}",
        "--max-cycles", str(max_cycles),
    ]
    vproc = subprocess.run(vcmd, capture_output=True, text=True, timeout=timeout, check=False)
    if verbose and (vproc.stdout.strip() or vproc.stderr.strip()):
        print(f"--- [{name}] SOLO RTL ---\n{vproc.stdout}{vproc.stderr}", end="")

    m = re.search(r"after (\d+) insns", vproc.stderr)
    insns = int(m.group(1)) if m else 0
    sent_ok = "sentinel " in vproc.stderr
    ok = (vproc.returncode == 0) and ("FAIL" not in vproc.stdout) and ("PASS" in vproc.stdout) and sent_ok
    uart_line = next((ln.strip() for ln in vproc.stdout.splitlines() if ln.strip()), verilator_bin.parent.name)
    return RvTestOutcome(
        name=name,
        ref_status="SKIP",
        insns=insns,
        sentinel_str="0x600d0000" if ok else "none",
        rtl_status="PASS" if ok else "FAIL",
        cosim_status="SOLO",
        overall_ok=ok,
        note=uart_line[:56],
        elapsed_s=time.monotonic() - t0,
    )


def print_rv_table(outcomes: Sequence[RvTestOutcome]) -> None:
    print()
    hdr = f"{'Test':<24} {'Sail':<6} {'Insns':>7} {'Sentinel':<12} {'RTL':<8} {'Cosim':<7} {'Time':>6}  {'Result':<6} Notes"
    print(hdr)
    print("-" * (len(hdr) + 32))
    for o in outcomes:
        res = "PASS" if o.overall_ok else "FAIL"
        ins_str = str(o.insns) if o.insns > 0 else "-"
        print(
            f"{o.name:<24} {o.ref_status:<6} {ins_str:>7} {o.sentinel_str:<12} "
            f"{o.rtl_status:<8} {o.cosim_status:<7} {o.elapsed_s:>5.2f}s  {res:<6} {o.note}"
        )
    passed = sum(1 for o in outcomes if o.overall_ok)
    failed = len(outcomes) - passed
    print("-" * (len(hdr) + 32))
    print(f"Summary: {passed}/{len(outcomes)} passed, {failed} failed")


def run_rv_lite_suite(
    sail_bin: Path = DEFAULT_SAIL,
    clic_bin: Path = DEFAULT_RV_LITE_BIN,
    plic_bin: Path = DEFAULT_RV_LITE_PLIC_BIN,
    tests_dir: Path = DEFAULT_RV_TESTS_DIR,
    sentinel_addr: int = DEFAULT_SENTINEL_ADDR,
    max_cycles: int = 200000,
    timeout: int = 60,
    require_rtl: bool = True,
    verbose: bool = False,
) -> int:
    if not sail_bin.is_file():
        print(f"ERROR: sail_riscv_sim not found at {sail_bin}", file=sys.stderr)
        return 2

    outcomes: List[RvTestOutcome] = []
    with tempfile.TemporaryDirectory(prefix="rv_sail_cosim_") as tmp:
        work_dir = Path(tmp)
        sail_cfg = generate_sail_config(sail_bin, work_dir / "rv32imc_sail.json")

        for name in RV_DET_CLIC_TESTS:
            outcomes.append(
                run_rv_cosim_test(
                    tests_dir / name,
                    clic_bin,
                    sail_bin,
                    sail_cfg,
                    work_dir,
                    sentinel_addr=sentinel_addr,
                    max_cycles=max_cycles,
                    timeout=timeout,
                    require_rtl=require_rtl,
                    verbose=verbose,
                )
            )
        for name in RV_DET_PLIC_TESTS:
            outcomes.append(
                run_rv_cosim_test(
                    tests_dir / name,
                    plic_bin,
                    sail_bin,
                    sail_cfg,
                    work_dir,
                    sentinel_addr=sentinel_addr,
                    max_cycles=max_cycles,
                    timeout=timeout,
                    require_rtl=require_rtl,
                    verbose=verbose,
                )
            )
        for name, kind in RV_SOLO_TESTS:
            vbin = clic_bin if kind == "clic" else plic_bin
            outcomes.append(
                run_rv_solo_test(
                    tests_dir / name,
                    vbin,
                    sentinel_addr=sentinel_addr,
                    max_cycles=max_cycles,
                    timeout=timeout,
                    require_rtl=require_rtl,
                    verbose=verbose,
                )
            )

    print_rv_table(outcomes)
    return 0 if all(o.overall_ok for o in outcomes) else 1


def run_rv_full_suite(
    sail_bin: Path = DEFAULT_SAIL,
    clic_bin: Path = DEFAULT_RV_FULL_BIN,
    plic_bin: Path = DEFAULT_RV_FULL_PLIC_BIN,
    tests_dir: Path = DEFAULT_RV_TESTS_DIR,
    sentinel_addr: int = DEFAULT_SENTINEL_ADDR,
    max_cycles: int = 200000,
    timeout: int = 60,
    require_rtl: bool = True,
    verbose: bool = False,
) -> int:
    if not sail_bin.is_file():
        print(f"ERROR: sail_riscv_sim not found at {sail_bin}", file=sys.stderr)
        return 2

    outcomes: List[RvTestOutcome] = []
    with tempfile.TemporaryDirectory(prefix="rv_full_sail_cosim_") as tmp:
        work_dir = Path(tmp)
        sail_cfg = generate_sail_config(sail_bin, work_dir / "rv32imfc_sail.json", profile="full")

        for name in RV_FULL_DET_CLIC_TESTS:
            outcomes.append(
                run_rv_cosim_test(
                    tests_dir / name,
                    clic_bin,
                    sail_bin,
                    sail_cfg,
                    work_dir,
                    sentinel_addr=sentinel_addr,
                    max_cycles=max_cycles,
                    timeout=timeout,
                    require_rtl=require_rtl,
                    verbose=verbose,
                )
            )
        for name in RV_FULL_DET_PLIC_TESTS:
            outcomes.append(
                run_rv_cosim_test(
                    tests_dir / name,
                    plic_bin,
                    sail_bin,
                    sail_cfg,
                    work_dir,
                    sentinel_addr=sentinel_addr,
                    max_cycles=max_cycles,
                    timeout=timeout,
                    require_rtl=require_rtl,
                    verbose=verbose,
                )
            )
        for name, kind in RV_FULL_SOLO_TESTS:
            vbin = clic_bin if kind == "clic" else plic_bin
            outcomes.append(
                run_rv_solo_test(
                    tests_dir / name,
                    vbin,
                    sentinel_addr=sentinel_addr,
                    max_cycles=max_cycles,
                    timeout=timeout,
                    require_rtl=require_rtl,
                    verbose=verbose,
                )
            )

    print_rv_table(outcomes)
    return 0 if all(o.overall_ok for o in outcomes) else 1


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="RISC-V Sail + Verilator RVFI differential cosimulation.")
    ap.add_argument("--profile", choices=("lite", "full"), default="lite")
    ap.add_argument("--sail", type=Path, default=DEFAULT_SAIL)
    ap.add_argument("--clic-bin", type=Path, default=None)
    ap.add_argument("--plic-bin", type=Path, default=None)
    ap.add_argument("--tests-dir", type=Path, default=DEFAULT_RV_TESTS_DIR)
    ap.add_argument("--sentinel-addr", type=lambda x: int(x, 0), default=DEFAULT_SENTINEL_ADDR)
    ap.add_argument("--max-cycles", type=int, default=200000)
    ap.add_argument("--timeout", type=int, default=60)
    ap.add_argument("--require-rtl", action="store_true")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args(argv)
    if args.profile == "full":
        return run_rv_full_suite(
            sail_bin=args.sail,
            clic_bin=args.clic_bin if args.clic_bin is not None else DEFAULT_RV_FULL_BIN,
            plic_bin=args.plic_bin if args.plic_bin is not None else DEFAULT_RV_FULL_PLIC_BIN,
            tests_dir=args.tests_dir,
            sentinel_addr=args.sentinel_addr,
            max_cycles=args.max_cycles,
            timeout=args.timeout,
            require_rtl=args.require_rtl,
            verbose=args.verbose,
        )
    return run_rv_lite_suite(
        sail_bin=args.sail,
        clic_bin=args.clic_bin if args.clic_bin is not None else DEFAULT_RV_LITE_BIN,
        plic_bin=args.plic_bin if args.plic_bin is not None else DEFAULT_RV_LITE_PLIC_BIN,
        tests_dir=args.tests_dir,
        sentinel_addr=args.sentinel_addr,
        max_cycles=args.max_cycles,
        timeout=args.timeout,
        require_rtl=args.require_rtl,
        verbose=args.verbose,
    )


if __name__ == "__main__":
    sys.exit(main())
