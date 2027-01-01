// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Fault-injection hardened control FSM state encodings using an 8-bit
// extended Hamming (8,4) / RM(1,3) code (minimum pairwise Hamming distance = 4).
// Active states exclude 8'h00 and 8'hFF so stuck-at-0 and stuck-at-1 faults
// are also flagged as illegal states by per-FSM case default traps.
// SV-2012 subset.

package magen_v_fsm_pkg;

  /* verilator lint_off UNUSEDPARAM */
  // -------------------------------------------------------------------------
  // Extended Hamming (8,4) Codebook (Pairwise Distance >= 4)
  // -------------------------------------------------------------------------
  localparam logic [7:0] FSM_CW_0  = 8'h00;
  localparam logic [7:0] FSM_CW_1  = 8'h1E;
  localparam logic [7:0] FSM_CW_2  = 8'h2D;
  localparam logic [7:0] FSM_CW_3  = 8'h33;
  localparam logic [7:0] FSM_CW_4  = 8'h4B;
  localparam logic [7:0] FSM_CW_5  = 8'h55;
  localparam logic [7:0] FSM_CW_6  = 8'h66;
  localparam logic [7:0] FSM_CW_7  = 8'h78;
  localparam logic [7:0] FSM_CW_8  = 8'h87;
  localparam logic [7:0] FSM_CW_9  = 8'h99;
  localparam logic [7:0] FSM_CW_10 = 8'hAA;
  localparam logic [7:0] FSM_CW_11 = 8'hB4;
  localparam logic [7:0] FSM_CW_12 = 8'hCC;
  localparam logic [7:0] FSM_CW_13 = 8'hD2;
  localparam logic [7:0] FSM_CW_14 = 8'hE1;
  localparam logic [7:0] FSM_CW_15 = 8'hFF;
  /* verilator lint_on UNUSEDPARAM */

  // -------------------------------------------------------------------------
  // Hardened Control FSM Enumerations (Explicitly Sized 8-bit)
  // -------------------------------------------------------------------------
  typedef enum logic [7:0] {
    IC_IDLE        = FSM_CW_1,
    IC_LOOKUP      = FSM_CW_2,
    IC_MISS_REQ    = FSM_CW_3,
    IC_REFILL      = FSM_CW_4,
    IC_REFILL_WAIT = FSM_CW_5,
    IC_INVAL       = FSM_CW_6,
    IC_BYPASS_REQ  = FSM_CW_7,
    IC_BYPASS_WAIT = FSM_CW_8
  } icache_fsm_e;

  // -------------------------------------------------------------------------
  // Valid-Codeword & Per-FSM State Verification Functions
  // -------------------------------------------------------------------------
  // Checks membership in the 16-word (8,4) extended Hamming codebook via
  // exact 4-bit parity syndrome; catches all 1-, 2-, and 3-bit errors.
  function automatic logic fsm_codeword_is_valid(input logic [7:0] cw);
    logic [3:0] syn;
    syn[0] = cw[0] ^ cw[7] ^ cw[6] ^ cw[5];
    syn[1] = cw[1] ^ cw[7] ^ cw[6] ^ cw[4];
    syn[2] = cw[2] ^ cw[7] ^ cw[5] ^ cw[4];
    syn[3] = cw[3] ^ cw[6] ^ cw[5] ^ cw[4];
    return (syn == 4'b0000);
  endfunction

  function automatic logic icache_fsm_is_valid(input logic [7:0] state_raw);
    logic ok;
    ok = 1'b0;
    case (state_raw)
      IC_IDLE,
      IC_LOOKUP,
      IC_MISS_REQ,
      IC_REFILL,
      IC_REFILL_WAIT,
      IC_INVAL,
      IC_BYPASS_REQ,
      IC_BYPASS_WAIT: ok = 1'b1;
      default:        ok = 1'b0;
    endcase
    return ok;
  endfunction

endpackage
