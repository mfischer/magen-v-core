# Contributing to Magen V Core

Thank you for contributing to Magen V Core. This guide covers coding standards,
verification checks, commit message rules, and the pull request workflow.

## Pull Request Workflow

1. Fork the repository and create a topic branch from `main`.
2. Keep changes focused and ensure all new source files carry the SPDX header:
   ```text
   Copyright (c) 2026 Magen V Core Contributors
   SPDX-License-Identifier: Apache-2.0
   ```
3. Run the relevant lint, synthesis, simulation, cosimulation, and formal checks
   locally before opening a pull request.
4. Open a pull request against `main` using the PR template. Add the
   `run-full-formal` label when modifying core pipeline, decoder, or memory
   ordering logic so the full formal suite runs before merge.

## SystemVerilog Coding Style

RTL follows the Google SystemVerilog Style Guide enforced by Verible with
[`.rules.verible_lint`](.rules.verible_lint):

- Maximum line length of 100 characters; spaces only (no tabs), no trailing
  spaces, and trailing newline at EOF.
- Explicit `function automatic` / `task automatic` lifetimes.
- Explicit `begin` / `end` on `generate` blocks.
- Named `typedef enum` (suffix `_e`) and `typedef struct` (suffix `_t`) types
  with explicit bit widths.
- Module name matches filename (`module_name.sv`).
- No wildcard package imports (`import pkg::*;`); import symbols explicitly or
  use `pkg::sym`.
- Use `logic` instead of `wire`.
- Active-high synchronous reset (`rst`) on control/state registers; explicit
  `default:` in every `case` statement to avoid inferred latches.
- Stick to the portable SV-2012 subset (no `parameter string`, no `'{...}`
  assignment patterns, no `/` or `%` operators in synthesizable RTL).

## Verification Commands

Install the pinned local toolchain once into `.tools/`:

```bash
./scripts/install_tools.sh --all
```

Run the presubmit checks locally:

```bash
# SPDX header check
./scripts/check_spdx.sh

# Style and Verilator lint across both core profiles
make -C sim/verilator lint-style lint-rv-lite lint-rv-full

# Vendor-agnostic Yosys synthesis and zero-latch check
make -C sim/synth check

# Bare-metal RISC-V tests and C++/Verilator unit tests
make -C sw/rv_tests
make -C sim/verilator test-units

# Sail differential cosimulation
make -C sim/verilator rv-lite rv-lite-plic rv-full rv-full-plic
python3 sim/cosim/run_cosim.py --profile lite --require-rtl
python3 sim/cosim/run_cosim.py --profile full --require-rtl

# Fast formal proofs and gate-level equivalence (EQY)
make -C sim/formal rv-pmp rv-irq rv-dm rv-div rv-full-cfi rv-full-zcmp \
  rv-iopmp rv-full-fpu ecc rv-eqy rv-full-eqy eqy-ecc eqy-fi-ctrl
```

Full formal suites can be run with:

```bash
make -C sim/formal rv-formal-core rv-full-formal rv-sail rv-full-sail icache
```

## Commit Message Format

Commits follow Trusted Firmware-A-style Conventional Commits:

```text
<type>(<scope>): <description>

<optional body explaining what changed and why>

Assisted-by: Antigravity: <model>
Signed-off-by: Your Name <you@example.com>
```

Rules:

- **Allowed types**: `feat`, `fix`, `build`, `ci`, `docs`, `perf`, `refactor`,
  `revert`, `style`, `test`.
- **Casing**: `type`, optional `scope`, and the first letter of `description`
  must be lowercase. No trailing period on the subject line.
- **Line length**: keep the subject line concise (<= 72 characters recommended).
- **Mandatory trailers**:
  - `Signed-off-by: <Name> <email>` (Developer Certificate of Origin sign-off;
    use `git commit -s`).
  - `Assisted-by: Antigravity: <model>` for AI-assisted commits.
- Gerrit `Change-Id:` trailers are not used in this repository.

## Developer Certificate of Origin (DCO)

By adding a `Signed-off-by:` trailer, you certify that you wrote or otherwise
have the right to submit the contribution under the [Apache License 2.0](LICENSE).
