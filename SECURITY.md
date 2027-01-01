# Security Policy

## Reporting a Vulnerability

Please report security vulnerabilities in Magen V Core privately through
[GitHub Security Advisories](https://github.com/mfischer/magen-v-core/security/advisories/new).

Do not open a public issue, pull request, or discussion for suspected security
vulnerabilities, including issues affecting:

- Memory protection (`rv_pmp` / Smepmp) or IOPMP v1.0 access enforcement
- Control-flow integrity (`mgv_cfi`: Zicfilp / Zicfiss)
- World ID isolation (Smwid / Smlwid / Smlwidlist)
- Fault-injection hardening (DCLS, Hsiao SECDED ECC, Hamming-(8,4) FSMs)
- Debug authentication and JTAG DTM/DM access controls

When submitting a report, please include:

- Affected core profile (`mgvl_*` or `mgv_*`), parameter configuration, and commit SHA
- Minimal reproducer (assembly/C test case, formal property, or simulation command)
- Observed vs. expected behavior and potential impact

Maintainers will acknowledge receipt as soon as possible and coordinate a fix
and disclosure timeline privately via the advisory thread.

## Supported Versions

Security fixes are provided on the `main` branch.
