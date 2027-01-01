// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Unified top-level integer selection constants for Magen V selectable wrappers.
// SV-2012 subset (integer localparams only; no string parameters, no '{...}
// assignment patterns).

package magen_v_top_pkg;
  /* verilator lint_off UNUSEDPARAM */

  // Core profile selection
  localparam int PROFILE_FULL = 0;
  localparam int PROFILE_LITE = 1;

  // RISC-V interrupt controller selection
  localparam int RV_IRQ_CLIC = 0;
  localparam int RV_IRQ_PLIC = 1;

  /* verilator lint_on UNUSEDPARAM */
endpackage
