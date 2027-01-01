// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// IEEE 754-2008 Binary32 Iterative Radix-2 Divider & Square Root (RV32F):
//   - FDIV.S (op_a / op_b) & FSQRT.S (sqrt(op_a)) using restoring radix-2 steps
//   - Zero '/' or '%' operators
//   - Canonical qNaN 32'h7FC0_0000, subnormals preserved (never flushed)
//   - rmode_rmm_i = 1 selects RV RMM (round-to-nearest, ties-away-from-zero)
//   - Full subnormal, Zero, Inf, NaN, tininess-before-rounding, and sticky flags
//     {1'b0, IXC, UFC, OFC, DZC, IOC}.
//
// SV-2012 subset rules:
//   - Active-high synchronous reset on control FSM/counter/valid/status FFs only.
//   - No reset on wide datapath registers.
//   - Zero latches, explicit default: in every case.

module magen_v_fp_div_sqrt (
  input  logic        clk,
  input  logic        rst,

  input  logic        start_i,
  input  logic        flush_i,
  input  logic        is_sqrt_i,    // 0 = DIV (op_a / op_b), 1 = SQRT (sqrt(op_a))
  input  logic [31:0] op_a_i,
  input  logic [31:0] op_b_i,
  input  logic [1:0]  rmode_i,      // 00=RNE, 01=RUP, 10=RDN, 11=RTZ
  input  logic        rmode_rmm_i,  // 1 selects RV RMM (ties-away-from-zero)

  output logic        busy_o,
  output logic        done_o,
  output logic [31:0] res_o,
  output logic [5:0]  flags_o       // {1'b0, ixc, ufc, ofc, dzc, ioc}
);

  localparam logic [31:0] DEF_NAN = 32'h7FC0_0000;

  typedef enum logic [2:0] {
    DS_IDLE     = 3'd0,
    DS_PREP     = 3'd1,
    DS_DIV_RUN  = 3'd2,
    DS_SQRT_RUN = 3'd3,
    DS_ROUND    = 3'd4,
    DS_DONE     = 3'd5
  } ds_state_e;

  ds_state_e  state_q;
  logic [4:0] step_q;
  logic       is_sqrt_q;
  logic       sign_q;
  logic [1:0] rmode_q;
  logic       rmm_q;
  logic [5:0] flags_q;

  // Unreset wide datapath FFs
  logic [31:0]       res_q;
  logic [23:0]       mant_a_q;
  logic [23:0]       mant_b_q;
  logic signed [9:0] exp_a_q;
  logic signed [9:0] exp_b_q;
  logic signed [9:0] exp_q;
  logic [25:0]       rem_q;
  logic [23:0]       den_q;
  logic [25:0]       quot_q;
  logic [28:0]       rem_sqrt_q;
  logic [51:0]       rad_shift_q;

  // 24-bit LZC helper
  function automatic logic [4:0] lzc24(input logic [23:0] val);
    logic [4:0] msb;
    msb = 5'd0;
    for (int i = 0; i < 24; i++) begin
      if (val[i]) msb = i[4:0];
    end
    return 5'd23 - msb;
  endfunction

  // Unpack helper: {is_snan, is_qnan, is_inf, is_zero, sign, exp_s10[9:0], mant24[23:0]}
  function automatic logic [38:0] unpack_sp(input logic [31:0] raw);
    logic              s;
    logic [7:0]        e;
    logic [22:0]       f;
    logic              e_zero, e_ones, f_nz;
    logic              is_subn, is_zero, is_inf, is_qnan, is_snan;
    logic signed [9:0] exp_s10;
    logic [23:0]       mant;

    s       = raw[31];
    e       = raw[30:23];
    f       = raw[22:0];
    e_zero  = (e == 8'h00);
    e_ones  = (e == 8'hFF);
    f_nz    = (f != 23'h0);
    is_subn = e_zero && f_nz;
    is_zero = e_zero && (!f_nz);
    is_inf  = e_ones && (!f_nz);
    is_qnan = e_ones && f_nz && f[22];
    is_snan = e_ones && f_nz && (!f[22]);

    if (is_zero || is_inf || is_qnan || is_snan) begin
      exp_s10 = -10'sd126;
      mant    = 24'd0;
    end else if (is_subn) begin
      exp_s10 = -10'sd126;
      mant    = {1'b0, f};
    end else begin
      exp_s10 = $signed({2'b00, e}) - 10'sd127;
      mant    = {1'b1, f};
    end

    return {is_snan, is_qnan, is_inf, is_zero, s, exp_s10, mant};
  endfunction

  // Combinational special-case evaluation on start
  logic              init_spec_hit;
  logic [31:0]       init_spec_res;
  logic [5:0]        init_spec_flags;
  logic              init_sign;
  logic [23:0]       init_mant_a, init_mant_b;
  logic signed [9:0] init_exp_a, init_exp_b;

  always_comb begin
    logic [38:0] ua, ub;
    logic        a_snan, a_qnan, a_inf, a_zero, a_s;
    logic        b_snan, b_qnan, b_inf, b_zero, b_s;

    ua = unpack_sp(op_a_i);
    ub = unpack_sp(op_b_i);
    {a_snan, a_qnan, a_inf, a_zero, a_s} = ua[38:34];
    {b_snan, b_qnan, b_inf, b_zero, b_s} = ub[38:34];

    init_exp_a  = $signed(ua[33:24]);
    init_mant_a = ua[23:0];
    init_exp_b  = $signed(ub[33:24]);
    init_mant_b = ub[23:0];

    init_sign       = is_sqrt_i ? a_s : (a_s ^ b_s);
    init_spec_hit   = 1'b0;
    init_spec_res   = 32'h0000_0000;
    init_spec_flags = 6'b000000;

    if (is_sqrt_i) begin
      if (a_snan) begin
        init_spec_hit      = 1'b1;
        init_spec_res      = DEF_NAN;
        init_spec_flags[0] = 1'b1; // IOC
      end else if (a_qnan) begin
        init_spec_hit = 1'b1;
        init_spec_res = DEF_NAN;
      end else if (a_zero) begin
        init_spec_hit = 1'b1;
        init_spec_res = {a_s, 31'd0};
      end else if (a_s) begin
        // Negative finite or -Inf -> canonical qNaN + IOC
        init_spec_hit      = 1'b1;
        init_spec_res      = DEF_NAN;
        init_spec_flags[0] = 1'b1;
      end else if (a_inf) begin
        init_spec_hit = 1'b1;
        init_spec_res = 32'h7F80_0000;
      end
    end else begin
      if (a_snan || b_snan) begin
        init_spec_hit      = 1'b1;
        init_spec_res      = DEF_NAN;
        init_spec_flags[0] = 1'b1;
      end else if (a_qnan || b_qnan) begin
        init_spec_hit = 1'b1;
        init_spec_res = DEF_NAN;
      end else if ((a_inf && b_inf) || (a_zero && b_zero)) begin
        init_spec_hit      = 1'b1;
        init_spec_res      = DEF_NAN;
        init_spec_flags[0] = 1'b1; // IOC
      end else if (b_zero) begin
        init_spec_hit      = 1'b1;
        init_spec_res      = {init_sign, 8'hFF, 23'h0};
        init_spec_flags[1] = 1'b1; // DZC
      end else if (a_inf) begin
        init_spec_hit = 1'b1;
        init_spec_res = {init_sign, 8'hFF, 23'h0};
      end else if (a_zero || b_inf) begin
        init_spec_hit = 1'b1;
        init_spec_res = {init_sign, 31'd0};
      end
    end
  end

  // Combinational DS_PREP normalization
  logic [23:0]       prep_norm_a, prep_norm_b;
  logic signed [9:0] prep_exp_a, prep_exp_b;
  logic signed [9:0] prep_div_exp, prep_sqrt_exp;
  logic [25:0]       prep_div_rem;
  logic [51:0]       prep_sqrt_rad;

  always_comb begin
    logic [4:0]  lz_a, lz_b;
    logic [24:0] rad_m;

    lz_a        = lzc24(mant_a_q);
    lz_b        = lzc24(mant_b_q);
    prep_norm_a = mant_a_q << lz_a;
    prep_norm_b = mant_b_q << lz_b;
    prep_exp_a  = exp_a_q - $signed({5'd0, lz_a});
    prep_exp_b  = exp_b_q - $signed({5'd0, lz_b});

    if (prep_norm_a < prep_norm_b) begin
      prep_div_rem = {1'b0, prep_norm_a, 1'b0};
      prep_div_exp = prep_exp_a - prep_exp_b - 10'sd1;
    end else begin
      prep_div_rem = {2'b00, prep_norm_a};
      prep_div_exp = prep_exp_a - prep_exp_b;
    end

    if (prep_exp_a[0]) begin
      rad_m         = {prep_norm_a, 1'b0};
      prep_sqrt_exp = (prep_exp_a - 10'sd1) >>> 1;
    end else begin
      rad_m         = {1'b0, prep_norm_a};
      prep_sqrt_exp = prep_exp_a >>> 1;
    end
    prep_sqrt_rad = {rad_m, 27'd0};
  end

  // Combinational DS_DIV_RUN / DS_SQRT_RUN steps
  logic [25:0] div_rem_next;
  logic [25:0] div_quot_next;
  logic [28:0] sqrt_rem_next;
  logic [25:0] sqrt_quot_next;

  always_comb begin
    /* verilator lint_off UNUSEDSIGNAL */
    logic [26:0] div_sub;
    /* verilator lint_on UNUSEDSIGNAL */
    logic [28:0] sq_rem_in;
    logic [28:0] sq_trial;
    logic [29:0] sq_sub;

    div_sub = {1'b0, rem_q} - {3'b000, den_q};
    if (!div_sub[26]) begin
      div_quot_next = {quot_q[24:0], 1'b1};
      div_rem_next  = {div_sub[24:0], 1'b0};
    end else begin
      div_quot_next = {quot_q[24:0], 1'b0};
      div_rem_next  = {rem_q[24:0], 1'b0};
    end

    sq_rem_in = {rem_sqrt_q[26:0], rad_shift_q[51:50]};
    sq_trial  = {1'b0, quot_q, 2'b01};
    sq_sub    = {1'b0, sq_rem_in} - {1'b0, sq_trial};
    if (!sq_sub[29]) begin
      sqrt_rem_next  = sq_sub[28:0];
      sqrt_quot_next = {quot_q[24:0], 1'b1};
    end else begin
      sqrt_rem_next  = sq_rem_in;
      sqrt_quot_next = {quot_q[24:0], 1'b0};
    end
  end

  // Combinational DS_ROUND rounding & packing
  logic [31:0] round_res;
  logic [5:0]  round_flags;

  always_comb begin
    logic              sticky_rem;
    logic              tiny;
    logic [26:0]       raw27;
    logic [26:0]       norm27;
    logic signed [9:0] subn_rsh;
    logic              extra_s;
    logic [23:0]       mant24;
    logic [24:0]       mant25;
    logic              g_bit, r_bit, s_bit, inexact, rnd_up;
    logic signed [9:0] exp_final;
    logic              ixc, ufc, ofc;

    sticky_rem  = is_sqrt_q ? (rem_sqrt_q != 29'd0) : (rem_q != 26'd0);
    raw27       = {quot_q, sticky_rem};
    tiny        = (exp_q < -10'sd126);
    subn_rsh    = -10'sd126 - exp_q;
    norm27      = raw27;
    extra_s     = 1'b0;
    round_res   = 32'h0000_0000;
    round_flags = 6'b000000;
    ixc         = 1'b0;
    ufc         = 1'b0;
    ofc         = 1'b0;
    exp_final   = exp_q + 10'sd127;
    mant24      = 24'd0;
    mant25      = 25'd0;
    g_bit       = 1'b0;
    r_bit       = 1'b0;
    s_bit       = 1'b0;
    inexact     = 1'b0;
    rnd_up      = 1'b0;

    if (tiny) begin
      if (subn_rsh >= 10'sd27) begin
        norm27 = 27'd1;
      end else begin
        extra_s = |(raw27 << (5'd27 - subn_rsh[4:0]));
        norm27  = (raw27 >> subn_rsh[4:0]) | {26'd0, extra_s};
      end
      mant24  = norm27[26:3];
      g_bit   = norm27[2];
      r_bit   = norm27[1];
      s_bit   = norm27[0];
      inexact = g_bit | r_bit | s_bit;

      if (rmm_q) begin
        rnd_up = g_bit; // RV RMM: ties away from zero
      end else begin
        case (rmode_q)
          2'b00:   rnd_up = g_bit && (r_bit || s_bit || mant24[0]);
          2'b01:   rnd_up = (!sign_q) && inexact;
          2'b10:   rnd_up = sign_q && inexact;
          2'b11:   rnd_up = 1'b0;
          default: rnd_up = 1'b0;
        endcase
      end
      mant25 = {1'b0, mant24} + {24'd0, rnd_up};
      ufc    = inexact;
      ixc    = inexact;
      if (mant25[23]) round_res = {sign_q, 8'd1, 23'd0};
      else            round_res = {sign_q, 8'd0, mant25[22:0]};
      round_flags = {1'b0, ixc, ufc, 3'b000};
    end else begin
      mant24  = raw27[26:3];
      g_bit   = raw27[2];
      r_bit   = raw27[1];
      s_bit   = raw27[0];
      inexact = g_bit | r_bit | s_bit;

      if (rmm_q) begin
        rnd_up = g_bit; // RV RMM: ties away from zero
      end else begin
        case (rmode_q)
          2'b00:   rnd_up = g_bit && (r_bit || s_bit || mant24[0]);
          2'b01:   rnd_up = (!sign_q) && inexact;
          2'b10:   rnd_up = sign_q && inexact;
          2'b11:   rnd_up = 1'b0;
          default: rnd_up = 1'b0;
        endcase
      end
      mant25 = {1'b0, mant24} + {24'd0, rnd_up};
      if (mant25[24]) begin
        exp_final = exp_final + 10'sd1;
      end
      if (exp_final >= 10'sd255) begin
        ofc = 1'b1;
        ixc = 1'b1;
        if (rmm_q ||
            (rmode_q == 2'b00) ||
            ((rmode_q == 2'b01) && (!sign_q)) ||
            ((rmode_q == 2'b10) && sign_q)) begin
          round_res = {sign_q, 8'hFF, 23'h0};
        end else begin
          round_res = {sign_q, 8'hFE, 23'h7F_FFFF};
        end
      end else begin
        ixc       = inexact;
        round_res = {sign_q, exp_final[7:0], mant25[24] ? mant25[23:1] : mant25[22:0]};
      end
      round_flags = {1'b0, ixc, ufc, ofc, 2'b00};
    end
  end

  // -------------------------------------------------------------------------
  // Sequential Control & Datapath
  // -------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      state_q   <= DS_IDLE;
      step_q    <= 5'd0;
      is_sqrt_q <= 1'b0;
      sign_q    <= 1'b0;
      rmode_q   <= 2'b00;
      rmm_q     <= 1'b0;
      flags_q   <= 6'b000000;
    end else if (flush_i) begin
      state_q <= DS_IDLE;
      step_q  <= 5'd0;
      flags_q <= 6'b000000;
    end else begin
      case (state_q)
        DS_IDLE: begin
          flags_q <= 6'b000000;
          if (start_i) begin
            is_sqrt_q <= is_sqrt_i;
            sign_q    <= init_sign;
            rmode_q   <= rmode_i;
            rmm_q     <= rmode_rmm_i;
            if (init_spec_hit) begin
              flags_q <= init_spec_flags;
              state_q <= DS_DONE;
            end else begin
              state_q <= DS_PREP;
            end
          end
        end
        DS_PREP: begin
          step_q  <= 5'd25;
          state_q <= is_sqrt_q ? DS_SQRT_RUN : DS_DIV_RUN;
        end
        DS_DIV_RUN, DS_SQRT_RUN: begin
          if (step_q == 5'd0) begin
            state_q <= DS_ROUND;
          end else begin
            step_q <= step_q - 5'd1;
          end
        end
        DS_ROUND: begin
          flags_q <= round_flags;
          state_q <= DS_DONE;
        end
        DS_DONE: begin
          flags_q <= 6'b000000;
          state_q <= DS_IDLE;
        end
        default: begin
          state_q <= DS_IDLE;
        end
      endcase
    end
  end

  // Unreset wide datapath FFs
  always_ff @(posedge clk) begin
    if (!flush_i) begin
      case (state_q)
        DS_IDLE: begin
          if (start_i) begin
            if (init_spec_hit) begin
              res_q <= init_spec_res;
            end else begin
              mant_a_q <= init_mant_a;
              mant_b_q <= init_mant_b;
              exp_a_q  <= init_exp_a;
              exp_b_q  <= init_exp_b;
            end
          end
        end
        DS_PREP: begin
          quot_q <= 26'd0;
          if (is_sqrt_q) begin
            exp_q       <= prep_sqrt_exp;
            rad_shift_q <= prep_sqrt_rad;
            rem_sqrt_q  <= 29'd0;
          end else begin
            exp_q <= prep_div_exp;
            rem_q <= prep_div_rem;
            den_q <= prep_norm_b;
          end
        end
        DS_DIV_RUN: begin
          rem_q  <= div_rem_next;
          quot_q <= div_quot_next;
        end
        DS_SQRT_RUN: begin
          rem_sqrt_q  <= sqrt_rem_next;
          quot_q      <= sqrt_quot_next;
          rad_shift_q <= {rad_shift_q[49:0], 2'b00};
        end
        DS_ROUND: begin
          res_q <= round_res;
        end
        default: begin
        end
      endcase
    end
  end

  assign busy_o  = (state_q == DS_PREP) || (state_q == DS_DIV_RUN) ||
                   (state_q == DS_SQRT_RUN) || (state_q == DS_ROUND);
  assign done_o  = (state_q == DS_DONE);
  assign res_o   = res_q;
  assign flags_o = flags_q;

endmodule
