// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Iterative Radix-4 Hardware Divider (RV32M DIV/DIVU/REM/REMU):
//   - Completes in <= 17 cycles (1 cycle special-case check + 16 radix-4 steps)
//   - Zero '/' or '%' operators
//   - Exact RV32M DIV/DIVU/REM/REMU semantics:
//       * div / 0 -> 32'hFFFF_FFFF (both signed DIV and unsigned DIVU)
//       * rem / 0 -> dividend_i    (both signed REM and unsigned REMU)
//       * INT_MIN / -1 -> 32'h8000_0000, INT_MIN % -1 -> 32'h0000_0000
//       * Remainder carries the sign of the dividend when nonzero
//   - Use div_op_i = DIV_SDIV for signed (DIV/REM) and DIV_UDIV for unsigned
//     (DIVU/REMU).
//
// SV-2012 subset rules:
//   - Active-high synchronous reset on control FSM/counter only.
//   - No reset on wide datapath registers (rem_q, quot_q, den_q, den3_q).

module magen_v_div (
  input  logic                 clk,
  input  logic                 rst,

  input  logic                 div_active_i,  // 1 while EX holds a DIV/REM insn
  input  rv_isa_pkg::div_op_e  div_op_i,
  input  logic [31:0]          dividend_i,
  input  logic [31:0]          divisor_i,
  input  logic                 flush_i,

  output logic                 busy_o,
  output logic                 done_o,
  output logic [31:0]          quotient_o,
  output logic [31:0]          remainder_o
);

  import rv_isa_pkg::DIV_NONE;
  import rv_isa_pkg::DIV_SDIV;

  typedef enum logic [1:0] {
    DIV_IDLE = 2'd0,
    DIV_RUN  = 2'd1,
    DIV_DONE = 2'd2
  } div_state_e;

  div_state_e  state_q;
  logic [4:0]  step_q;
  logic        res_neg_q;
  logic        rem_neg_q;

  // Wide datapath registers (unreset for timing and area efficiency)
  logic [31:0] rem_q;
  logic [31:0] quot_q;
  logic [31:0] den_q;
  logic [33:0] den3_q;

  logic        is_signed;
  logic [31:0] abs_num;
  logic [31:0] abs_den;
  logic [5:0]  num_lz;
  logic [3:0]  skip_pairs;

  function automatic logic [5:0] clz32(input logic [31:0] v);
    logic [5:0] cnt;
    logic       seen_one;
    cnt      = 6'd0;
    seen_one = 1'b0;
    for (int i = 31; i >= 0; i--) begin
      if (!seen_one) begin
        if (v[i]) begin
          seen_one = 1'b1;
        end else begin
          cnt = cnt + 6'd1;
        end
      end
    end
    return cnt;
  endfunction

  // Radix-4 step combinational signals
  logic [33:0] rem_shifted;
  logic [34:0] rem_ext;
  /* verilator lint_off UNUSEDSIGNAL */
  logic [34:0] sub1;
  logic [34:0] sub2;
  logic [34:0] sub3;
  /* verilator lint_on UNUSEDSIGNAL */
  logic [1:0]  q_dig;
  logic [31:0] rem_next;
  logic [31:0] quot_next;

  assign is_signed  = (div_op_i == DIV_SDIV);
  assign abs_num    = (is_signed && dividend_i[31]) ? (~dividend_i + 32'd1) : dividend_i;
  assign abs_den    = (is_signed && divisor_i[31])  ? (~divisor_i + 32'd1)  : divisor_i;
  assign num_lz     = clz32(abs_num);
  assign skip_pairs = num_lz[4:1];

  always_comb begin
    rem_shifted = {rem_q, quot_q[31:30]};
    rem_ext     = {1'b0, rem_shifted};
    sub1        = rem_ext - {3'b000, den_q};
    sub2        = rem_ext - {2'b00, den_q, 1'b0};
    sub3        = rem_ext - {1'b0, den3_q};

    if (!sub3[34]) begin
      q_dig    = 2'd3;
      rem_next = sub3[31:0];
    end else if (!sub2[34]) begin
      q_dig    = 2'd2;
      rem_next = sub2[31:0];
    end else if (!sub1[34]) begin
      q_dig    = 2'd1;
      rem_next = sub1[31:0];
    end else begin
      q_dig    = 2'd0;
      rem_next = rem_shifted[31:0];
    end

    quot_next = {quot_q[29:0], q_dig};
  end

  always_ff @(posedge clk) begin
    if (rst) begin
      state_q   <= DIV_IDLE;
      step_q    <= 5'd0;
      res_neg_q <= 1'b0;
      rem_neg_q <= 1'b0;
    end else if (flush_i || (!div_active_i) || (div_op_i == DIV_NONE)) begin
      state_q   <= DIV_IDLE;
      step_q    <= 5'd0;
      res_neg_q <= 1'b0;
      rem_neg_q <= 1'b0;
    end else begin
      case (state_q)
        DIV_IDLE: begin
          if (divisor_i == 32'h0000_0000) begin
            res_neg_q <= 1'b0;
            rem_neg_q <= 1'b0;
            state_q   <= DIV_DONE;
          end else if (is_signed && (dividend_i == 32'h8000_0000) &&
                       (divisor_i == 32'hFFFF_FFFF)) begin
            res_neg_q <= 1'b0;
            rem_neg_q <= 1'b0;
            state_q   <= DIV_DONE;
          end else if (abs_num < abs_den) begin
            res_neg_q <= 1'b0;
            rem_neg_q <= 1'b0;
            state_q   <= DIV_DONE;
          end else begin
            res_neg_q <= is_signed && (dividend_i[31] ^ divisor_i[31]);
            rem_neg_q <= is_signed && dividend_i[31];
            step_q    <= 5'd16 - {1'b0, skip_pairs};
            state_q   <= DIV_RUN;
          end
        end

        DIV_RUN: begin
          if (step_q == 5'd1) begin
            step_q  <= 5'd0;
            state_q <= DIV_DONE;
          end else begin
            step_q <= step_q - 5'd1;
          end
        end

        DIV_DONE: begin
          state_q <= DIV_IDLE;
        end

        default: begin
          state_q <= DIV_IDLE;
        end
      endcase
    end
  end

  // Wide datapath payload FFs (unreset)
  always_ff @(posedge clk) begin
    if (div_active_i && (div_op_i != DIV_NONE) && (!flush_i)) begin
      if (state_q == DIV_IDLE) begin
        if (divisor_i == 32'h0000_0000) begin
          quot_q <= 32'hFFFF_FFFF;
          rem_q  <= dividend_i;
        end else if (is_signed && (dividend_i == 32'h8000_0000) &&
                     (divisor_i == 32'hFFFF_FFFF)) begin
          quot_q <= 32'h8000_0000;
          rem_q  <= 32'h0000_0000;
        end else if (abs_num < abs_den) begin
          quot_q <= 32'h0000_0000;
          rem_q  <= dividend_i;
        end else begin
          rem_q  <= 32'h0000_0000;
          quot_q <= abs_num << {skip_pairs, 1'b0};
          den_q  <= abs_den;
          den3_q <= {1'b0, abs_den, 1'b0} + {2'b00, abs_den};
        end
      end else if (state_q == DIV_RUN) begin
        rem_q  <= (step_q == 5'd1 && rem_neg_q) ? (~rem_next + 32'd1) : rem_next;
        quot_q <= (step_q == 5'd1 && res_neg_q) ? (~quot_next + 32'd1) : quot_next;
      end
    end
  end

  assign done_o      = (state_q == DIV_DONE);
  assign busy_o      = (state_q == DIV_RUN);
  assign quotient_o  = quot_q;
  assign remainder_o = rem_q;

`ifdef VERILATOR
  /* verilator lint_off UNUSEDSIGNAL */
  logic _unused_div;
  assign _unused_div = &{1'b0, num_lz[5], num_lz[0]};
  /* verilator lint_on UNUSEDSIGNAL */
`endif

endmodule
