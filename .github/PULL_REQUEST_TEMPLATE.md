## Summary

<!-- Briefly describe what this PR changes and why. -->

## Affected Areas

- [ ] Magen V (`mgv_*`)
- [ ] Magen V Lite (`mgvl_*`)
- [ ] Shared math / common / interconnect (`rtl/math/`, `rtl/common/`, `rtl/pkg/`)
- [ ] Software tests (`sw/rv_tests/`)
- [ ] Simulation / cosimulation / formal (`sim/`)
- [ ] CI / scripts / documentation

## Verification Checklist

- [ ] `./scripts/check_spdx.sh` passes
- [ ] `make -C sim/verilator lint-style lint-rv-lite lint-rv-full` passes
- [ ] `make -C sim/synth check` passes
- [ ] `make -C sw/rv_tests && make -C sim/verilator test-units` passes
- [ ] `python3 sim/cosim/run_cosim.py --profile lite --require-rtl` passes
- [ ] `python3 sim/cosim/run_cosim.py --profile full --require-rtl` passes
- [ ] Relevant `sim/formal` targets pass (add `run-full-formal` label if core logic changed)
- [ ] Commits follow Conventional Commits with `Signed-off-by:` (and `Assisted-by: Antigravity: <model>` if AI-assisted)

## Verification Output

<!-- Paste concise pass/fail summary here. -->
