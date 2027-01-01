<p align="center">
  <img src=".github/assets/magen-v-banner.svg" alt="Magen V" width="720" />
</p>

# Magen V Core

[![Presubmit CI](https://github.com/mfischer/magen-v-core/actions/workflows/ci-presubmit.yml/badge.svg)](https://github.com/mfischer/magen-v-core/actions/workflows/ci-presubmit.yml)
[![Full Formal](https://github.com/mfischer/magen-v-core/actions/workflows/ci-formal-full.yml/badge.svg)](https://github.com/mfischer/magen-v-core/actions/workflows/ci-formal-full.yml)
[![Mutation Testing](https://github.com/mfischer/magen-v-core/actions/workflows/ci-mutation.yml/badge.svg)](https://github.com/mfischer/magen-v-core/actions/workflows/ci-mutation.yml)
[![License](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)

**Magen V** (`mgv_*`) and **Magen V Lite** (`mgvl_*`) are synthesizable
32-bit RISC-V processor cores aiming to be security-hardened, written in a portable
SystemVerilog-2012 subset (along with a minimal verification SoC for executing
the test suites). Both cores currently target FPGA applications for embedded,
safety, and security-critical systems with configurable fault-injection
hardening, control-flow integrity, memory protection, and world isolation.

## Feature Comparison

| Feature | Magen V (`mgv_*`) | Magen V Lite (`mgvl_*`) |
| --- | --- | --- |
| Pipeline | 3-stage in-order with BTB/RAS | 2-stage in-order |
| Base ISA | RV32I + RV32M + RV32C (Zca, Zcf) | RV32I + RV32M + RV32C |
| Bit manipulation (`BM_EN=1`) | Zba, Zbb, Zbc, Zbs (default enabled) | Zba, Zbb, Zbc, Zbs (default enabled) |
| Floating point (`FPU_EN=1`) | RV32F IEEE 754-2008 binary32 + Zcf | Not included |
| Code-size extensions | Zcb (`ZCB_EN=1`), Zcmp (`ZCMP_EN=1`) | Not included |
| Control-flow integrity (`CFI_EN=1`) | Zicfilp, Zicfiss, Zimop, Zcmop (default enabled) | Zicfilp, Zicfiss, Zimop, Zcmop (default enabled) |
| Privilege modes | M-mode + optional U-mode (`USER_MODE_EN`) | M-mode + optional U-mode (`USER_MODE_EN`) |
| Memory protection (`PMP_EN=1`) | PMP / Smepmp (default 16 regions) | PMP / Smepmp (default 8 regions) |
| Worlds & IOPMP (`WG_EN=1`) | Smwid / Smlwid / Smlwidlist + IOPMP v1.0 | Smwid / Smlwid / Smlwidlist + IOPMP v1.0 |
| Interrupt controllers | CLIC or PLIC (`RV_IRQ_CTRL`) + CLINT | CLIC or PLIC (`RV_IRQ_CTRL`) + CLINT |
| Multiplier (`FAST_MUL`) | 2-stage pipelined (`1`) or 16-cycle iterative (`0`) | Fast (`1`) or iterative (`0`) |
| Instruction cache (`ICACHE_KB`) | 2-way set-associative (default 8 KB, optional bypass `0`) | Direct AHB5 fetch (no cache) |
| Fault-injection hardening | DCLS (`FI_HARDEN_EN`), Hsiao SECDED ECC (`ECC_EN`), Hamming-(8,4) FSMs | DCLS (`FI_HARDEN_EN`), Hsiao SECDED ECC (`ECC_EN`), Hamming-(8,4) FSMs |
| Debug & triggers (`DBG_EN=1`) | JTAG DTM + DM (0.13.2) + Sdtrig (default 6 comparators) | JTAG DTM + DM (0.13.2) + Sdtrig (default 4 comparators) |
| Interconnect & fabric | AHB5 matrix, APB4 bridge (`magen_v_wpp`), `magen_v_ahb5_sram_wmp`, optional AXI4 expansion | AHB5 matrix, APB4 bridge (`magen_v_wpp`), `magen_v_ahb5_sram_wmp` |
| Native peripherals | NS16550A UART, `sifive,gpio0` GPIO, Magen V 32-bit timers, `sifive,test1` syscon | NS16550A UART, `sifive,gpio0` GPIO, Magen V 32-bit timers, `sifive,test1` syscon |
| Formal & cosim interfaces | RVFI (`+define+RVFI`), Sail `0.17.1`, `riscv-formal` | RVFI (`+define+RVFI`), Sail `0.17.1`, `riscv-formal` |

See [docs/architecture.md](docs/architecture.md) for the memory map, CSR list,
parameter definitions, security units, and fault-hardening architecture.

## Repository Layout

```text
.
├── .github/                 # CI workflows, PR/issue templates, Dependabot
├── docs/
│   └── architecture.md      # RV-only architecture reference
├── rtl/
│   ├── pkg/                 # Packages (rv_isa_pkg, ahb5_pkg, magen_v_top_pkg, magen_v_fsm_pkg)
│   ├── common/              # Shared fabric, SRAM WMP, WPP, ECC, 2-way I-cache, FI ctrl, native APB peripherals
│   ├── math/                # Shared divider and binary32 FPU datapath units
│   ├── core/                # Magen V, Magen V Lite, PMP, CLINT/CLIC/PLIC, IOPMP, CFI, DTM/DM
│   └── top/                 # Core/DCLS wrappers and SoC tops (magen_v_soc_top, mgv_soc_top, mgvl_soc_top)
├── scripts/
│   ├── install_tools.sh     # Pinned local tool installer into .tools/
│   └── check_spdx.sh        # SPDX-License-Identifier: Apache-2.0 checker
├── sim/
│   ├── cosim/               # Sail differential cosimulation runner
│   ├── formal/              # SBY, EQY, riscv-formal, Sail SV equiv, and MCY flows
│   ├── synth/               # Vendor-agnostic Yosys synthesis & zero-latch checks
│   └── verilator/           # Verilator Makefiles, SoC testbench, and C++ unit tests
└── sw/
    └── rv_tests/            # Bare-metal RISC-V directed and randomized test programs
```

## Quickstart

### 1. Install Pinned Tools

Install Verible, OSS CAD Suite (`verilator`, `yosys`, `sby`, `eqy`, `bitwuzla`),
xPack GNU RISC-V Embedded GCC, Sail (`sail-riscv`), and `riscv-formal` into
`.tools/`:

```bash
./scripts/install_tools.sh --all
```

Individual tool groups can be selected with `--lint`, `--oss-cad`, `--formal`,
`--riscv-gcc`, or `--sail`. System packages required on Ubuntu/Debian: `g++`,
`make`, `python3`, `curl`, `libgmp10`.

### 2. SPDX, Style Lint, and Verilator Lint

```bash
./scripts/check_spdx.sh
make -C sim/verilator lint-style lint-rv-lite lint-rv-full
```

### 3. Vendor-Agnostic Yosys Synthesis Check

```bash
make -C sim/synth check
```

### 4. Build Bare-Metal Tests and Run Unit Tests

```bash
make -C sw/rv_tests
make -C sim/verilator test-units
```

### 5. Sail Differential Cosimulation

```bash
make -C sim/verilator rv-lite rv-lite-plic rv-full rv-full-plic
python3 sim/cosim/run_cosim.py --profile lite --require-rtl
python3 sim/cosim/run_cosim.py --profile full --require-rtl
```

### 6. Formal Verification & Equivalence Checking

```bash
# Fast presubmit formal + EQY suite
make -C sim/formal rv-pmp rv-irq rv-dm rv-div rv-full-cfi rv-full-zcmp \
  rv-iopmp rv-full-fpu ecc rv-eqy rv-full-eqy eqy-ecc eqy-fi-ctrl

# Extended / full core formal suites
make -C sim/formal rv-formal-core rv-full-formal rv-sail rv-full-sail icache

# Mutation testing (MCY)
make -C sim/formal rv-mcy
```

## Contributing & Security

- Please read [CONTRIBUTING.md](CONTRIBUTING.md) for coding style, commit
  conventions, and DCO sign-off requirements.
- Please report vulnerabilities privately as described in
  [SECURITY.md](SECURITY.md).

## License

Licensed under the [Apache License, Version 2.0](LICENSE).

## Trademark Notice

This project is an independent open-source effort and is not affiliated with,
sponsored by, or endorsed by Arm Limited, RISC-V International, or SiFive, Inc.
AMBA is a registered trademark of Arm Limited (or its subsidiaries or affiliates) in the US and/or elsewhere. RISC-V is a registered trademark of RISC-V
International. SiFive is a trademark of SiFive, Inc. All other trademarks are
the property of their respective owners.
