// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// IEEE 754-2008 Binary32 Fused Multiply-Add & Arithmetic Unit (RV32F):
//   - Pipelined true single-rounding FMA (FMA, FMS, FNMA, FNMS), ADD, SUB, MUL
//     using a 2-stage pipelined 24x24 multiplier (MREG + PREG)
//   - 1-cycle fast path for FSGNJ/FSGNJN/FSGNJX/FCLASS/FEQ/FLT/FLE/FMIN/FMAX
//   - Canonical qNaN 32'h7FC0_0000 on all NaN-producing arithmetic/min/max ops
//   - Subnormals preserved (never flushed)
//   - rmode_rmm_i = 1 selects RV RMM (round-to-nearest, ties-away-from-zero)
//   - RV FMADD  -> FPU_FMA  (+(a*b)+c)
//   - RV FMSUB  -> FPU_FNMS (+(a*b)-c)
//   - RV FNMSUB -> FPU_FMS  (-(a*b)+c)
//   - RV FNMADD -> FPU_FNMA (-(a*b)-c)
//   - rv_op_i encoding:
//       4'd0 = RV_FP_NONE   (dispatch via fpu_op_i)
//       4'd1 = RV_FP_SGNJ   (FSGNJ.S:  {op_b[31], op_a[30:0]})
//       4'd2 = RV_FP_SGNJN  (FSGNJN.S: {~op_b[31], op_a[30:0]})
//       4'd3 = RV_FP_SGNJX  (FSGNJX.S: {op_a[31] ^ op_b[31], op_a[30:0]})
//       4'd4 = RV_FP_CLASS  (FCLASS.S: 10-bit one-hot mask in res_o[9:0])
//       4'd5 = RV_FP_FEQ    (FEQ.S:    quiet eq, sNaN sets IOC/NV)
//       4'd6 = RV_FP_FLT    (FLT.S:    signaling lt, any NaN sets IOC/NV)
//       4'd7 = RV_FP_FLE    (FLE.S:    signaling le, any NaN sets IOC/NV)
//       4'd8 = RV_FP_FMIN   (FMIN.S:   IEEE 754-2008 minNum, -0 < +0, sNaN sets NV)
//       4'd9 = RV_FP_FMAX   (FMAX.S:   IEEE 754-2008 maxNum, -0 < +0, sNaN sets NV)
//
// SV-2012 subset rules:
//   - Active-high synchronous reset on control FSM/valid/status FFs only.
//   - No reset on wide datapath pipeline FFs (including multiplier registers).
//   - No '/' or '%' operators, no latches, explicit default: in every case.

module magen_v_fp_fma (
  input  logic                clk,
  input  logic                rst,

  input  logic                start_i,
  input  logic                flush_i,
  input  rv_isa_pkg::fpu_op_e fpu_op_i,
  input  logic [3:0]          rv_op_i,      // RV32F fast-op selector
  input  logic [31:0]         op_a_i,       // rs1
  input  logic [31:0]         op_b_i,       // rs2
  input  logic [31:0]         op_c_i,       // rs3 addend (for FMA variants)
  input  logic [1:0]          rmode_i,      // 00=RNE, 01=RUP, 10=RDN, 11=RTZ
  input  logic                rmode_rmm_i,  // 1 selects RV RMM (ties-away-from-zero)

  output logic                busy_o,
  output logic                done_o,
  output logic [31:0]         res_o,
  output logic [5:0]          flags_o       // {1'b0, ixc, ufc, ofc, dzc, ioc}
);

  import rv_isa_pkg::FPU_ADD;
  import rv_isa_pkg::FPU_FMA;
  import rv_isa_pkg::FPU_FMS;
  import rv_isa_pkg::FPU_FNMA;
  import rv_isa_pkg::FPU_FNMS;
  import rv_isa_pkg::FPU_MUL;
  import rv_isa_pkg::FPU_SUB;

  localparam logic [31:0] DEF_NAN = 32'h7FC0_0000;

  // RV32F fast-op encodings for rv_op_i
  localparam logic [3:0] RV_FP_NONE  = 4'd0;
  localparam logic [3:0] RV_FP_SGNJ  = 4'd1;
  localparam logic [3:0] RV_FP_SGNJN = 4'd2;
  localparam logic [3:0] RV_FP_SGNJX = 4'd3;
  localparam logic [3:0] RV_FP_CLASS = 4'd4;
  localparam logic [3:0] RV_FP_FEQ   = 4'd5;
  localparam logic [3:0] RV_FP_FLT   = 4'd6;
  localparam logic [3:0] RV_FP_FLE   = 4'd7;
  localparam logic [3:0] RV_FP_FMIN  = 4'd8;
  localparam logic [3:0] RV_FP_FMAX  = 4'd9;

  // -------------------------------------------------------------------------
  // Helpers
  // -------------------------------------------------------------------------
  // Unpack: {is_snan, is_qnan, is_inf, is_zero, sign, exp_s10[9:0], mant24[23:0]}
  // Total = 1+1+1+1+1+10+24 = 39 bits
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

  // Tree-based Leading-Zero / MSB Index Helpers (O(log N) LUT depth)
  /* verilator lint_off UNUSEDSIGNAL */
  function automatic logic [2:0] lzc_msb8(input logic [7:0] v);
    if      (v[7]) return 3'd7;
    else if (v[6]) return 3'd6;
    else if (v[5]) return 3'd5;
    else if (v[4]) return 3'd4;
    else if (v[3]) return 3'd3;
    else if (v[2]) return 3'd2;
    else if (v[1]) return 3'd1;
    else           return 3'd0;
  endfunction

  function automatic logic [4:0] lzc_msb24(input logic [23:0] v);
    logic [2:0] nz;
    logic [2:0] m [0:2];
    logic [1:0] bc;
    for (int c = 0; c < 3; c++) begin
      nz[c] = |v[c*8 +: 8];
      m[c]  = lzc_msb8(v[c*8 +: 8]);
    end
    if      (nz[2]) bc = 2'd2;
    else if (nz[1]) bc = 2'd1;
    else            bc = 2'd0;
    return {bc, m[bc]};
  endfunction

  function automatic logic [5:0] lzc_msb48(input logic [47:0] v);
    logic [5:0] nz;
    logic [2:0] m [0:5];
    logic [2:0] bc;
    for (int c = 0; c < 6; c++) begin
      nz[c] = |v[c*8 +: 8];
      m[c]  = lzc_msb8(v[c*8 +: 8]);
    end
    if      (nz[5]) bc = 3'd5;
    else if (nz[4]) bc = 3'd4;
    else if (nz[3]) bc = 3'd3;
    else if (nz[2]) bc = 3'd2;
    else if (nz[1]) bc = 3'd1;
    else            bc = 3'd0;
    return {bc, m[bc]};
  endfunction

  function automatic logic [6:0] lzc_msb78(input logic [77:0] v);
    logic [79:0] v80;
    logic [9:0]  nz;
    logic [2:0]  m [0:9];
    logic [3:0]  bc;
    v80 = {2'b00, v};
    for (int c = 0; c < 10; c++) begin
      nz[c] = |v80[c*8 +: 8];
      m[c]  = lzc_msb8(v80[c*8 +: 8]);
    end
    if      (nz[9]) bc = 4'd9;
    else if (nz[8]) bc = 4'd8;
    else if (nz[7]) bc = 4'd7;
    else if (nz[6]) bc = 4'd6;
    else if (nz[5]) bc = 4'd5;
    else if (nz[4]) bc = 4'd4;
    else if (nz[3]) bc = 4'd3;
    else if (nz[2]) bc = 4'd2;
    else if (nz[1]) bc = 4'd1;
    else            bc = 4'd0;
    return {bc, m[bc]};
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  // -------------------------------------------------------------------------
  // Fast Combinational Path:
  //   FSGNJ, FSGNJN, FSGNJX, FCLASS, FEQ, FLT, FLE, FMIN, FMAX
  // -------------------------------------------------------------------------
  logic [31:0] fast_res;
  logic [5:0]  fast_flags;

  always_comb begin
    /* verilator lint_off UNUSEDSIGNAL */
    logic [38:0] ua, ub;
    logic        a_snan, a_qnan, a_inf, a_zero, a_s;
    logic        b_snan, b_qnan, b_inf, b_zero, b_s;
    /* verilator lint_on UNUSEDSIGNAL */
    logic        a_nan, b_nan;
    logic        a_subn, a_norm;
    logic [30:0] a_mag, b_mag;
    logic        a_lt_b, a_eq_b, a_gt_b;
    logic        pick_a;

    fast_res   = 32'h0000_0000;
    fast_flags = 6'b000000;

    ua = unpack_sp(op_a_i);
    ub = unpack_sp(op_b_i);
    {a_snan, a_qnan, a_inf, a_zero, a_s} = ua[38:34];
    {b_snan, b_qnan, b_inf, b_zero, b_s} = ub[38:34];
    a_nan  = a_snan | a_qnan;
    b_nan  = b_snan | b_qnan;
    a_subn = (op_a_i[30:23] == 8'h00) && (op_a_i[22:0] != 23'd0);
    a_norm = (op_a_i[30:23] != 8'h00) && (op_a_i[30:23] != 8'hFF);

    a_mag = op_a_i[30:0];
    b_mag = op_b_i[30:0];

    a_eq_b = (a_zero && b_zero) || ((!a_nan && !b_nan) && (a_s == b_s) && (a_mag == b_mag));
    if (a_eq_b) begin
      a_lt_b = 1'b0;
      a_gt_b = 1'b0;
    end else if (a_s != b_s) begin
      a_lt_b = a_s;
      a_gt_b = !a_s;
    end else if (a_s) begin
      a_lt_b = (a_mag > b_mag);
      a_gt_b = (a_mag < b_mag);
    end else begin
      a_lt_b = (a_mag < b_mag);
      a_gt_b = (a_mag > b_mag);
    end

    pick_a = 1'b0;

    case (rv_op_i)
      RV_FP_SGNJ:  fast_res = { op_b_i[31], op_a_i[30:0]};
      RV_FP_SGNJN: fast_res = {~op_b_i[31], op_a_i[30:0]};
      RV_FP_SGNJX: fast_res = {op_a_i[31] ^ op_b_i[31], op_a_i[30:0]};
      RV_FP_CLASS: begin
        fast_res = {
          22'd0,
          a_qnan,                  // bit 9: quiet NaN
          a_snan,                  // bit 8: signaling NaN
          (!a_s) && a_inf,         // bit 7: +Inf
          (!a_s) && a_norm,        // bit 6: +normal
          (!a_s) && a_subn,        // bit 5: +subnormal
          (!a_s) && a_zero,        // bit 4: +0.0
          a_s    && a_zero,        // bit 3: -0.0
          a_s    && a_subn,        // bit 2: -subnormal
          a_s    && a_norm,        // bit 1: -normal
          a_s    && a_inf          // bit 0: -Inf
        };
      end
      RV_FP_FEQ: begin
        if (a_snan || b_snan) begin
          fast_res      = 32'd0;
          fast_flags[0] = 1'b1; // NV (IOC)
        end else if (a_qnan || b_qnan) begin
          fast_res      = 32'd0;
        end else begin
          fast_res      = {31'd0, a_eq_b};
        end
      end
      RV_FP_FLT: begin
        if (a_nan || b_nan) begin
          fast_res      = 32'd0;
          fast_flags[0] = 1'b1; // NV (IOC)
        end else begin
          fast_res      = {31'd0, a_lt_b};
        end
      end
      RV_FP_FLE: begin
        if (a_nan || b_nan) begin
          fast_res      = 32'd0;
          fast_flags[0] = 1'b1; // NV (IOC)
        end else begin
          fast_res      = {31'd0, (a_lt_b || a_eq_b)};
        end
      end
      RV_FP_FMIN, RV_FP_FMAX: begin
        // IEEE 754-2008 minNum/maxNum per RV32F spec:
        //   - Any sNaN raises NV (IOC).
        //   - Both NaN -> canonical qNaN 0x7FC0_0000.
        //   - One NaN (qNaN or sNaN) -> the other (non-NaN) operand verbatim.
        //   - -0.0 < +0.0.
        if (a_snan || b_snan) begin
          fast_flags[0] = 1'b1;
        end
        if (a_nan && b_nan) begin
          fast_res = DEF_NAN;
        end else if (a_nan) begin
          fast_res = op_b_i;
        end else if (b_nan) begin
          fast_res = op_a_i;
        end else if (a_zero && b_zero) begin
          if (rv_op_i == RV_FP_FMIN) fast_res = {(a_s | b_s), 31'd0};
          else                       fast_res = {(a_s & b_s), 31'd0};
        end else begin
          pick_a   = (rv_op_i == RV_FP_FMIN) ? a_lt_b : a_gt_b;
          fast_res = pick_a ? op_a_i : op_b_i;
        end
      end
      default: begin
        fast_res = 32'h0000_0000;
      end
    endcase
  end

  // -------------------------------------------------------------------------
  // FMA Multi-Cycle Control FSM
  // -------------------------------------------------------------------------
  typedef enum logic [1:0] {
    FMA_IDLE      = 2'd0,
    FMA_FAST_DONE = 2'd1,
    FMA_PIPE_RUN  = 2'd2,
    FMA_DONE      = 2'd3
  } fma_state_e;

  localparam logic [2:0] FMA_PIPE_LAST = 3'd6;

  fma_state_e state_q;
  logic [2:0] pipe_cnt_q;

  // Stage 0 Input Mux (decoupled from flush_i and start_i to keep paths short)
  logic        s0_fire;
  logic [31:0] s0_raw_a, s0_raw_b, s0_raw_c;
  logic        s0_neg_c_arith;
  logic [1:0]  s0_rmode;
  logic        s0_rmm;

  always_comb begin
    s0_fire        = (state_q == FMA_IDLE) && start_i && (rv_op_i == RV_FP_NONE);
    s0_raw_a       = op_a_i;
    s0_raw_b       = op_b_i;
    s0_raw_c       = op_c_i;
    s0_neg_c_arith = 1'b0;
    s0_rmode       = rmode_i;
    s0_rmm         = rmode_rmm_i;

    case (fpu_op_i)
      FPU_ADD: begin
        s0_raw_a = op_a_i;
        s0_raw_b = 32'h3F80_0000;
        s0_raw_c = op_b_i;
      end
      FPU_SUB: begin
        s0_raw_a       = op_a_i;
        s0_raw_b       = 32'h3F80_0000;
        s0_raw_c       = op_b_i;
        s0_neg_c_arith = 1'b1; // Invert sign for arithmetic
      end
      FPU_MUL: begin
        s0_raw_a = op_a_i;
        s0_raw_b = op_b_i;
        s0_raw_c = {(op_a_i[31] ^ op_b_i[31]), 31'd0};
      end
      FPU_FMA: begin
        s0_raw_a = op_a_i;
        s0_raw_b = op_b_i;
        s0_raw_c = op_c_i;
      end
      FPU_FMS: begin
        s0_raw_a = {~op_a_i[31], op_a_i[30:0]};
        s0_raw_b = op_b_i;
        s0_raw_c = op_c_i;
      end
      FPU_FNMA: begin
        s0_raw_a = {~op_a_i[31], op_a_i[30:0]};
        s0_raw_b = op_b_i;
        s0_raw_c = {~op_c_i[31], op_c_i[30:0]};
      end
      FPU_FNMS: begin
        s0_raw_a = op_a_i;
        s0_raw_b = op_b_i;
        s0_raw_c = {~op_c_i[31], op_c_i[30:0]};
      end
      default: begin
        s0_fire = 1'b0;
      end
    endcase
  end

  // -------------------------------------------------------------------------
  // Pipeline Stage 0 -> Stage 0a (Unpack, Special Cases, Mul Input Regs)
  // -------------------------------------------------------------------------
  logic              s0a_valid_q;
  logic              s0a_spec_valid_q;
  logic [31:0]       s0a_spec_res_q;
  logic [5:0]        s0a_spec_flags_q;
  logic              s0a_sign_p_q;
  logic              s0a_sign_c_q;
  logic signed [9:0] s0a_exp_a_q;
  logic signed [9:0] s0a_exp_b_q;
  logic signed [9:0] s0a_exp_c_q;
  logic [23:0]       s0a_mant_c_q;
  logic              s0a_c_zero_q;
  logic [1:0]        s0a_rmode_q;
  logic              s0a_rmm_q;
  // Separate copies without reset/CE pack cleanly into multiplier input regs
  logic [23:0]       s0a_mant_a_lo_q;
  logic [23:0]       s0a_mant_a_hi_q;
  logic [16:0]       s0a_mant_b_lo_q;
  logic [6:0]        s0a_mant_b_hi_q;

  logic              s0_spec_valid;
  logic [31:0]       s0_spec_res;
  logic [5:0]        s0_spec_flags;
  logic              s0_sign_p;
  logic              s0_sign_c;
  logic signed [9:0] s0_exp_a, s0_exp_b, s0_exp_c;
  logic [23:0]       s0_mant_a, s0_mant_b, s0_mant_c;
  logic              s0_c_zero;

  always_comb begin
    logic [38:0] ua, ub, uc;
    logic        a_snan, a_qnan, a_inf, a_zero, a_s;
    logic        b_snan, b_qnan, b_inf, b_zero, b_s;
    logic        c_snan, c_qnan, c_inf, c_zero, c_s;
    logic        p_inf, p_zero, inv_mul, inv_add;

    ua = unpack_sp(s0_raw_a);
    ub = unpack_sp(s0_raw_b);
    uc = unpack_sp(s0_raw_c);

    {a_snan, a_qnan, a_inf, a_zero, a_s} = ua[38:34];
    {b_snan, b_qnan, b_inf, b_zero, b_s} = ub[38:34];
    {c_snan, c_qnan, c_inf, c_zero, c_s} = uc[38:34];
    s0_exp_a  = $signed(ua[33:24]);
    s0_mant_a = ua[23:0];
    s0_exp_b  = $signed(ub[33:24]);
    s0_mant_b = ub[23:0];
    s0_exp_c  = $signed(uc[33:24]);
    s0_mant_c = uc[23:0];

    s0_sign_p = a_s ^ b_s;
    s0_sign_c = c_s ^ s0_neg_c_arith;
    s0_c_zero = c_zero;

    p_inf   = a_inf | b_inf;
    p_zero  = a_zero | b_zero;
    inv_mul = (a_zero && b_inf) || (a_inf && b_zero);
    inv_add = p_inf && c_inf && (s0_sign_p != s0_sign_c);

    s0_spec_valid = 1'b0;
    s0_spec_res   = 32'h0000_0000;
    s0_spec_flags = 6'b000000;

    if (inv_mul) begin
      // 0*Inf raises IOC and yields canonical qNaN even if addend is qNaN
      s0_spec_valid    = 1'b1;
      s0_spec_res      = DEF_NAN;
      s0_spec_flags[0] = 1'b1;
    end else if (a_snan || b_snan || c_snan) begin
      s0_spec_valid    = 1'b1;
      s0_spec_res      = DEF_NAN;
      s0_spec_flags[0] = 1'b1;
    end else if (a_qnan || b_qnan || c_qnan) begin
      s0_spec_valid = 1'b1;
      s0_spec_res   = DEF_NAN;
    end else if (inv_add) begin
      s0_spec_valid    = 1'b1;
      s0_spec_res      = DEF_NAN;
      s0_spec_flags[0] = 1'b1;
    end else if (p_inf) begin
      s0_spec_valid = 1'b1;
      s0_spec_res   = {s0_sign_p, 8'hFF, 23'h0};
    end else if (c_inf) begin
      s0_spec_valid = 1'b1;
      s0_spec_res   = {s0_sign_c, 8'hFF, 23'h0};
    end else if (p_zero && c_zero) begin
      s0_spec_valid = 1'b1;
      if (s0_sign_p == s0_sign_c) s0_spec_res = {s0_sign_p, 31'd0};
      else                        s0_spec_res = {((!s0_rmm) && (s0_rmode == 2'b10)), 31'd0};
    end else if (p_zero) begin
      // c is finite non-zero
      s0_spec_valid = 1'b1;
      s0_spec_res   = {s0_sign_c, s0_raw_c[30:0]};
    end
  end

  always_ff @(posedge clk) begin
    if (rst || flush_i) begin
      s0a_valid_q <= 1'b0;
    end else begin
      s0a_valid_q <= s0_fire;
    end
  end

  // Unconditional pipeline stage s0 -> s0a (no flush_i or start_i CE)
  always_ff @(posedge clk) begin
    s0a_mant_a_lo_q  <= s0_mant_a;
    s0a_mant_a_hi_q  <= s0_mant_a;
    s0a_mant_b_lo_q  <= s0_mant_b[16:0];
    s0a_mant_b_hi_q  <= s0_mant_b[23:17];
    s0a_spec_valid_q <= s0_spec_valid;
    s0a_spec_res_q   <= s0_spec_res;
    s0a_spec_flags_q <= s0_spec_flags;
    s0a_sign_p_q     <= s0_sign_p;
    s0a_sign_c_q     <= s0_sign_c;
    s0a_exp_a_q      <= s0_exp_a;
    s0a_exp_b_q      <= s0_exp_b;
    s0a_exp_c_q      <= s0_exp_c;
    s0a_mant_c_q     <= s0_mant_c;
    s0a_c_zero_q     <= s0_c_zero;
    s0a_rmode_q      <= s0_rmode;
    s0a_rmm_q        <= s0_rmm;
  end

  // -------------------------------------------------------------------------
  // Pipeline Stage 0a -> Stage 0b (Parallel 24x17 + 24x7 Pipelined Mul MREG)
  // -------------------------------------------------------------------------
  logic              s0b_valid_q;
  logic              s0b_spec_valid_q;
  logic [31:0]       s0b_spec_res_q;
  logic [5:0]        s0b_spec_flags_q;
  logic              s0b_sign_p_q;
  logic              s0b_sign_c_q;
  logic signed [9:0] s0b_exp_a_q;
  logic signed [9:0] s0b_exp_b_q;
  logic signed [9:0] s0b_exp_c_q;
  logic [23:0]       s0b_mant_c_q;
  logic              s0b_c_zero_q;
  logic [1:0]        s0b_rmode_q;
  logic              s0b_rmm_q;
  logic [40:0]       prod_lo_mreg_q; // 24x17 multiplier stage 1
  logic [30:0]       prod_hi_mreg_q; // 24x7  multiplier stage 1

  always_ff @(posedge clk) begin
    if (rst || flush_i) begin
      s0b_valid_q <= 1'b0;
    end else begin
      s0b_valid_q <= s0a_valid_q;
    end
  end

  always_ff @(posedge clk) begin
    prod_lo_mreg_q   <= {17'd0, s0a_mant_a_lo_q} * {24'd0, s0a_mant_b_lo_q};
    prod_hi_mreg_q   <= {7'd0,  s0a_mant_a_hi_q} * {24'd0, s0a_mant_b_hi_q};
    s0b_spec_valid_q <= s0a_spec_valid_q;
    s0b_spec_res_q   <= s0a_spec_res_q;
    s0b_spec_flags_q <= s0a_spec_flags_q;
    s0b_sign_p_q     <= s0a_sign_p_q;
    s0b_sign_c_q     <= s0a_sign_c_q;
    s0b_exp_a_q      <= s0a_exp_a_q;
    s0b_exp_b_q      <= s0a_exp_b_q;
    s0b_exp_c_q      <= s0a_exp_c_q;
    s0b_mant_c_q     <= s0a_mant_c_q;
    s0b_c_zero_q     <= s0a_c_zero_q;
    s0b_rmode_q      <= s0a_rmode_q;
    s0b_rmm_q        <= s0a_rmm_q;
  end

  // -------------------------------------------------------------------------
  // Pipeline Stage 0b -> Stage 1 (Pipelined Multiplier Output PREG)
  // -------------------------------------------------------------------------
  logic              s1_valid_q;
  logic              s1_spec_valid_q;
  logic [31:0]       s1_spec_res_q;
  logic [5:0]        s1_spec_flags_q;
  logic              s1_sign_p_q;
  logic              s1_sign_c_q;
  logic signed [9:0] s1_exp_a_q;
  logic signed [9:0] s1_exp_b_q;
  logic signed [9:0] s1_exp_c_q;
  logic [23:0]       s1_mant_c_q;
  logic              s1_c_zero_q;
  logic [1:0]        s1_rmode_q;
  logic              s1_rmm_q;
  logic [40:0]       prod_lo_preg_q; // multiplier stage 2
  logic [30:0]       prod_hi_preg_q; // multiplier stage 2

  always_ff @(posedge clk) begin
    if (rst || flush_i) begin
      s1_valid_q <= 1'b0;
    end else begin
      s1_valid_q <= s0b_valid_q;
    end
  end

  always_ff @(posedge clk) begin
    prod_lo_preg_q  <= prod_lo_mreg_q;
    prod_hi_preg_q  <= prod_hi_mreg_q;
    s1_spec_valid_q <= s0b_spec_valid_q;
    s1_spec_res_q   <= s0b_spec_res_q;
    s1_spec_flags_q <= s0b_spec_flags_q;
    s1_sign_p_q     <= s0b_sign_p_q;
    s1_sign_c_q     <= s0b_sign_c_q;
    s1_exp_a_q      <= s0b_exp_a_q;
    s1_exp_b_q      <= s0b_exp_b_q;
    s1_exp_c_q      <= s0b_exp_c_q;
    s1_mant_c_q     <= s0b_mant_c_q;
    s1_c_zero_q     <= s0b_c_zero_q;
    s1_rmode_q      <= s0b_rmode_q;
    s1_rmm_q        <= s0b_rmm_q;
  end

  // -------------------------------------------------------------------------
  // Pipeline Stage 1 -> Stage 1b (Partial Product Combine + Addend LZD)
  // -------------------------------------------------------------------------
  logic               s1b_valid_q;
  logic               s1b_spec_valid_q;
  logic [31:0]        s1b_spec_res_q;
  logic [5:0]         s1b_spec_flags_q;
  logic               s1b_sign_p_q;
  logic               s1b_sign_c_q;
  logic signed [9:0]  s1b_exp_a_q;
  logic signed [9:0]  s1b_exp_b_q;
  logic [23:0]        s1b_norm_c_q;
  logic signed [10:0] s1b_true_c_exp_q;
  logic               s1b_c_zero_q;
  logic [1:0]         s1b_rmode_q;
  logic               s1b_rmm_q;
  logic [47:0]        s1b_prod48_q;

  logic [47:0]        s1_prod48;
  logic [23:0]        s1_norm_c;
  logic signed [10:0] s1_true_c_exp;

  always_comb begin
    logic [4:0]  c_msb;
    logic [4:0]  c_lz;
    logic [30:0] prod_hi_sum;

    prod_hi_sum   = {7'd0, prod_lo_preg_q[40:17]} + prod_hi_preg_q[30:0];
    s1_prod48     = {prod_hi_sum, prod_lo_preg_q[16:0]};

    c_msb         = lzc_msb24(s1_mant_c_q);
    c_lz          = 5'd23 - c_msb;
    s1_norm_c     = s1_mant_c_q << c_lz;
    s1_true_c_exp = $signed({s1_exp_c_q[9], s1_exp_c_q}) - $signed({6'd0, c_lz});
  end

  always_ff @(posedge clk) begin
    if (rst || flush_i) begin
      s1b_valid_q <= 1'b0;
    end else begin
      s1b_valid_q <= s1_valid_q;
    end
  end

  always_ff @(posedge clk) begin
    s1b_prod48_q     <= s1_prod48;
    s1b_spec_valid_q <= s1_spec_valid_q;
    s1b_spec_res_q   <= s1_spec_res_q;
    s1b_spec_flags_q <= s1_spec_flags_q;
    s1b_sign_p_q     <= s1_sign_p_q;
    s1b_sign_c_q     <= s1_sign_c_q;
    s1b_exp_a_q      <= s1_exp_a_q;
    s1b_exp_b_q      <= s1_exp_b_q;
    s1b_norm_c_q     <= s1_norm_c;
    s1b_true_c_exp_q <= s1_true_c_exp;
    s1b_c_zero_q     <= s1_c_zero_q;
    s1b_rmode_q      <= s1_rmode_q;
    s1b_rmm_q        <= s1_rmm_q;
  end

  // -------------------------------------------------------------------------
  // Pipeline Stage 1b -> Stage 2 (Product LZD & Addend Alignment)
  // -------------------------------------------------------------------------
  logic               s2_valid_q;
  logic               s2_spec_valid_q;
  logic [31:0]        s2_spec_res_q;
  logic [5:0]         s2_spec_flags_q;
  logic               s2_sign_p_q;
  logic               s2_sign_c_q;
  logic [5:0]         s2_prod_lsh_q;
  logic [75:0]        s2_vec_c_q;
  logic               s2_c_sticky_q;
  logic               s2_p_is_sticky_q;
  logic signed [10:0] s2_win_exp_lsb_q;
  logic [1:0]         s2_rmode_q;
  logic               s2_rmm_q;
  logic [47:0]        s2_prod48_q;

  logic [5:0]         s1b_prod_lsh;
  logic [75:0]        s1b_vec_c;
  logic               s1b_c_sticky;
  logic               s1b_p_is_sticky;
  logic signed [10:0] s1b_win_exp_lsb;

  always_comb begin
    logic [5:0]         p_msb;
    logic [5:0]         p_lz;
    logic signed [10:0] true_prod_exp;
    logic signed [10:0] exp_diff;
    /* verilator lint_off UNUSEDSIGNAL */
    logic signed [10:0] shl;
    /* verilator lint_on UNUSEDSIGNAL */
    logic signed [10:0] shr;
    logic [23:0]        c_shr_mask;

    // Normalize 48-bit product (in case of subnormal inputs) and align addend
    p_msb         = lzc_msb48(s1b_prod48_q);
    p_lz          = 6'd47 - p_msb;

    true_prod_exp = $signed({s1b_exp_a_q[9], s1b_exp_a_q})
                  + $signed({s1b_exp_b_q[9], s1b_exp_b_q})
                  + 11'sd1 - $signed({5'd0, p_lz});
    exp_diff      = s1b_true_c_exp_q - true_prod_exp;

    shl             = 11'sd0;
    shr             = 11'sd0;
    c_shr_mask      = 24'd0;
    s1b_prod_lsh    = p_lz;
    s1b_vec_c       = 76'd0;
    s1b_c_sticky    = 1'b0;
    s1b_p_is_sticky = 1'b0;
    s1b_win_exp_lsb = true_prod_exp - 11'sd47;

    if (s1b_c_zero_q) begin
      s1b_vec_c       = 76'd0;
      s1b_c_sticky    = 1'b0;
      s1b_p_is_sticky = 1'b0;
      s1b_win_exp_lsb = true_prod_exp - 11'sd47;
    end else if (exp_diff >= 11'sd28) begin
      s1b_vec_c       = {1'b0, s1b_norm_c_q, 51'd0};
      s1b_c_sticky    = 1'b0;
      s1b_p_is_sticky = 1'b1;
      s1b_win_exp_lsb = s1b_true_c_exp_q - 11'sd74;
    end else if (exp_diff >= -11'sd24) begin
      shl             = exp_diff + 11'sd24; // 0..51
      s1b_vec_c       = {52'd0, s1b_norm_c_q} << shl[5:0];
      s1b_c_sticky    = 1'b0;
      s1b_p_is_sticky = 1'b0;
      s1b_win_exp_lsb = true_prod_exp - 11'sd47;
    end else begin
      shr             = -11'sd24 - exp_diff; // >= 1
      s1b_p_is_sticky = 1'b0;
      s1b_win_exp_lsb = true_prod_exp - 11'sd47;
      if (shr >= 11'sd24) begin
        s1b_vec_c    = 76'd0;
        s1b_c_sticky = (s1b_norm_c_q != 24'd0);
      end else begin
        for (int b = 0; b < 24; b++) begin
          c_shr_mask[b] = (b[4:0] < shr[4:0]);
        end
        s1b_vec_c    = {52'd0, (s1b_norm_c_q >> shr[4:0])};
        s1b_c_sticky = |(s1b_norm_c_q & c_shr_mask);
      end
    end
  end

  always_ff @(posedge clk) begin
    if (rst || flush_i) begin
      s2_valid_q <= 1'b0;
    end else begin
      s2_valid_q <= s1b_valid_q;
    end
  end

  always_ff @(posedge clk) begin
    s2_prod48_q      <= s1b_prod48_q;
    s2_spec_valid_q  <= s1b_spec_valid_q;
    s2_spec_res_q    <= s1b_spec_res_q;
    s2_spec_flags_q  <= s1b_spec_flags_q;
    s2_sign_p_q      <= s1b_sign_p_q;
    s2_sign_c_q      <= s1b_sign_c_q;
    s2_prod_lsh_q    <= s1b_prod_lsh;
    s2_vec_c_q       <= s1b_vec_c;
    s2_c_sticky_q    <= s1b_c_sticky;
    s2_p_is_sticky_q <= s1b_p_is_sticky;
    s2_win_exp_lsb_q <= s1b_win_exp_lsb;
    s2_rmode_q       <= s1b_rmode_q;
    s2_rmm_q         <= s1b_rmm_q;
  end

  // -------------------------------------------------------------------------
  // Pipeline Stage 2 -> Stage 3 (77-bit Parallel Add / Subtract)
  // -------------------------------------------------------------------------
  logic               s3_valid_q;
  logic               s3_spec_valid_q;
  logic [31:0]        s3_spec_res_q;
  logic [5:0]         s3_spec_flags_q;
  logic [77:0]        s3_sum78_q;
  logic               s3_res_sign_q;
  logic signed [10:0] s3_win_exp_lsb_q;
  logic [1:0]         s3_rmode_q;
  logic               s3_rmm_q;

  logic [77:0] s2_sum78;
  logic        s2_res_sign;

  always_comb begin
    logic [76:0] op_p77;
    logic [76:0] op_c77;
    logic [77:0] diff_pc;
    logic [77:0] diff_cp;
    logic        eff_sub;

    op_p77      = s2_p_is_sticky_q ? {75'd0, 1'b1, 1'b0} :
                  {28'd0, (s2_prod48_q << s2_prod_lsh_q), 1'b0};
    op_c77      = {s2_vec_c_q, s2_c_sticky_q};
    eff_sub     = s2_sign_p_q ^ s2_sign_c_q;
    diff_pc     = {1'b0, op_p77} - {1'b0, op_c77};
    diff_cp     = {1'b0, op_c77} - {1'b0, op_p77};
    s2_sum78    = 78'd0;
    s2_res_sign = s2_sign_p_q;

    if (!eff_sub) begin
      s2_sum78    = {1'b0, op_p77} + {1'b0, op_c77};
      s2_res_sign = s2_sign_p_q;
    end else if (diff_pc == 78'd0) begin
      s2_sum78    = 78'd0;
      s2_res_sign = (!s2_rmm_q) && (s2_rmode_q == 2'b10); // -0 only in RDN
    end else if (diff_pc[77]) begin
      s2_sum78    = diff_cp;
      s2_res_sign = s2_sign_c_q;
    end else begin
      s2_sum78    = diff_pc;
      s2_res_sign = s2_sign_p_q;
    end
  end

  always_ff @(posedge clk) begin
    if (rst || flush_i) begin
      s3_valid_q <= 1'b0;
    end else begin
      s3_valid_q <= s2_valid_q;
    end
  end

  always_ff @(posedge clk) begin
    s3_spec_valid_q  <= s2_spec_valid_q;
    s3_spec_res_q    <= s2_spec_res_q;
    s3_spec_flags_q  <= s2_spec_flags_q;
    s3_sum78_q       <= s2_sum78;
    s3_res_sign_q    <= s2_res_sign;
    s3_win_exp_lsb_q <= s2_win_exp_lsb_q;
    s3_rmode_q       <= s2_rmode_q;
    s3_rmm_q         <= s2_rmm_q;
  end

  // -------------------------------------------------------------------------
  // Pipeline Stage 3 -> Stage 4 (LZC78 + Normalize Shift)
  // -------------------------------------------------------------------------
  logic               s4_valid_q;
  logic               s4_spec_valid_q;
  logic [31:0]        s4_spec_res_q;
  logic [5:0]         s4_spec_flags_q;
  logic               s4_sum_zero_q;
  logic               s4_res_sign_q;
  logic [1:0]         s4_rmode_q;
  logic               s4_rmm_q;
  logic               s4_tiny_q;
  logic [26:0]        s4_norm27_q;
  logic signed [10:0] s4_exp_final_q;

  logic               s3_sum_zero;
  logic               s3_tiny_before_rnd;
  logic [26:0]        s3_norm27;
  logic signed [10:0] s3_exp_final;

  always_comb begin
    logic [6:0]         msb_idx;
    logic signed [10:0] exp_lead;
    logic signed [10:0] idx_m126;
    logic signed [10:0] subn_rsh;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [77:0]        sh_tmp;
    /* verilator lint_on UNUSEDSIGNAL */
    logic [6:0]         rsh7;
    logic [4:0]         lsh5;
    logic [77:0]        therm_mask;
    logic               extra_s;

    s3_sum_zero        = (s3_sum78_q == 78'd0);
    msb_idx            = lzc_msb78(s3_sum78_q);
    exp_lead           = s3_win_exp_lsb_q + ($signed({4'd0, msb_idx}) - 11'sd1);
    s3_tiny_before_rnd = (exp_lead < -11'sd126);
    idx_m126           = -11'sd125 - s3_win_exp_lsb_q;
    subn_rsh           = -11'sd126 - exp_lead;
    sh_tmp             = 78'd0;
    rsh7               = 7'd0;
    lsh5               = 5'd0;
    therm_mask         = 78'd0;
    extra_s            = 1'b0;
    s3_norm27          = 27'd0;
    s3_exp_final       = 11'sd0;

    if (!s3_tiny_before_rnd) begin
      if (msb_idx >= 7'd26) begin
        rsh7   = msb_idx - 7'd26;
        sh_tmp = s3_sum78_q >> rsh7;
        for (int b = 0; b < 78; b++) begin
          therm_mask[b] = (b[6:0] < rsh7);
        end
        extra_s   = |(s3_sum78_q & therm_mask);
        s3_norm27 = {sh_tmp[26:1], sh_tmp[0] | extra_s};
      end else begin
        lsh5      = 5'd26 - msb_idx[4:0];
        s3_norm27 = s3_sum78_q[26:0] << lsh5;
      end
      s3_exp_final = exp_lead + 11'sd127;
    end else begin
      if (subn_rsh >= 11'sd27) begin
        s3_norm27 = 27'd1;
      end else if (idx_m126 >= 11'sd26) begin
        rsh7   = idx_m126[6:0] - 7'd26;
        sh_tmp = s3_sum78_q >> rsh7;
        for (int b = 0; b < 78; b++) begin
          therm_mask[b] = (b[6:0] < rsh7);
        end
        extra_s   = |(s3_sum78_q & therm_mask);
        s3_norm27 = {sh_tmp[26:1], sh_tmp[0] | extra_s};
      end else begin
        lsh5      = 5'd26 - idx_m126[4:0];
        s3_norm27 = s3_sum78_q[26:0] << lsh5;
      end
      s3_exp_final = 11'sd0;
    end
  end

  always_ff @(posedge clk) begin
    if (rst || flush_i) begin
      s4_valid_q <= 1'b0;
    end else begin
      s4_valid_q <= s3_valid_q;
    end
  end

  always_ff @(posedge clk) begin
    s4_spec_valid_q <= s3_spec_valid_q;
    s4_spec_res_q   <= s3_spec_res_q;
    s4_spec_flags_q <= s3_spec_flags_q;
    s4_sum_zero_q   <= s3_sum_zero;
    s4_res_sign_q   <= s3_res_sign_q;
    s4_rmode_q      <= s3_rmode_q;
    s4_rmm_q        <= s3_rmm_q;
    s4_tiny_q       <= s3_tiny_before_rnd;
    s4_norm27_q     <= s3_norm27;
    s4_exp_final_q  <= s3_exp_final;
  end

  // -------------------------------------------------------------------------
  // Pipeline Stage 4 -> Output (Round & Pack)
  // -------------------------------------------------------------------------
  logic [31:0] s4_final_res;
  logic [5:0]  s4_final_flags;

  always_comb begin
    logic               g_bit, r_bit, s_bit, inexact, rnd_up;
    logic [23:0]        mant24;
    logic [24:0]        mant25;
    logic signed [10:0] exp_adj;
    logic               ixc, ufc, ofc;

    s4_final_res   = 32'h0000_0000;
    s4_final_flags = 6'b000000;
    g_bit          = 1'b0;
    r_bit          = 1'b0;
    s_bit          = 1'b0;
    inexact        = 1'b0;
    rnd_up         = 1'b0;
    mant24         = 24'd0;
    mant25         = 25'd0;
    exp_adj        = s4_exp_final_q;
    ixc            = 1'b0;
    ufc            = 1'b0;
    ofc            = 1'b0;

    if (s4_spec_valid_q) begin
      s4_final_res   = s4_spec_res_q;
      s4_final_flags = s4_spec_flags_q;
    end else if (s4_sum_zero_q) begin
      s4_final_res   = {s4_res_sign_q, 31'd0};
      s4_final_flags = 6'b000000;
    end else begin
      mant24  = s4_norm27_q[26:3];
      g_bit   = s4_norm27_q[2];
      r_bit   = s4_norm27_q[1];
      s_bit   = s4_norm27_q[0];
      inexact = g_bit | r_bit | s_bit;

      if (s4_rmm_q) begin
        rnd_up = g_bit; // RV RMM: ties away from zero
      end else begin
        case (s4_rmode_q)
          2'b00:   rnd_up = g_bit && (r_bit || s_bit || mant24[0]); // RNE
          2'b01:   rnd_up = (!s4_res_sign_q) && inexact;            // RUP
          2'b10:   rnd_up = s4_res_sign_q && inexact;               // RDN
          2'b11:   rnd_up = 1'b0;                                   // RTZ
          default: rnd_up = 1'b0;
        endcase
      end

      mant25 = {1'b0, mant24} + {24'd0, rnd_up};

      if (!s4_tiny_q) begin
        if (mant25[24]) begin
          exp_adj = s4_exp_final_q + 11'sd1;
        end
        if (exp_adj >= 11'sd255) begin
          ofc = 1'b1;
          ixc = 1'b1;
          if (s4_rmm_q ||
              (s4_rmode_q == 2'b00) ||
              ((s4_rmode_q == 2'b01) && (!s4_res_sign_q)) ||
              ((s4_rmode_q == 2'b10) && s4_res_sign_q)) begin
            s4_final_res = {s4_res_sign_q, 8'hFF, 23'h0};
          end else begin
            s4_final_res = {s4_res_sign_q, 8'hFE, 23'h7F_FFFF};
          end
        end else begin
          ixc          = inexact;
          s4_final_res = {s4_res_sign_q, exp_adj[7:0], mant25[24] ? mant25[23:1] : mant25[22:0]};
        end
      end else begin
        // Tiny before rounding: subnormal or rounded up to min normal 0x00800000
        ufc = inexact;
        ixc = inexact;
        if (mant25[23]) begin
          s4_final_res = {s4_res_sign_q, 8'd1, 23'd0};
        end else begin
          s4_final_res = {s4_res_sign_q, 8'd0, mant25[22:0]};
        end
      end
      s4_final_flags = {1'b0, ixc, ufc, ofc, 1'b0, 1'b0};
    end
  end

  // -------------------------------------------------------------------------
  // Output Registers & FSM Sequencing
  // -------------------------------------------------------------------------
  logic [31:0] res_q;
  logic [5:0]  flags_q;

  always_ff @(posedge clk) begin
    if (rst) begin
      state_q    <= FMA_IDLE;
      pipe_cnt_q <= 3'd0;
      flags_q    <= 6'b000000;
    end else if (flush_i) begin
      state_q    <= FMA_IDLE;
      pipe_cnt_q <= 3'd0;
      flags_q    <= 6'b000000;
    end else begin
      case (state_q)
        FMA_IDLE: begin
          flags_q <= 6'b000000;
          if (start_i) begin
            if (rv_op_i != RV_FP_NONE) begin
              state_q <= FMA_FAST_DONE;
              flags_q <= fast_flags;
            end else begin
              state_q    <= FMA_PIPE_RUN;
              pipe_cnt_q <= 3'd0;
            end
          end
        end
        FMA_FAST_DONE: begin
          state_q <= FMA_IDLE;
          flags_q <= 6'b000000;
        end
        FMA_PIPE_RUN: begin
          if (pipe_cnt_q == FMA_PIPE_LAST) begin
            state_q <= FMA_DONE;
            flags_q <= s4_final_flags;
          end else begin
            pipe_cnt_q <= pipe_cnt_q + 3'd1;
          end
        end
        FMA_DONE: begin
          state_q <= FMA_IDLE;
          flags_q <= 6'b000000;
        end
        default: begin
          state_q <= FMA_IDLE;
        end
      endcase
    end
  end

  // Unreset wide datapath storage (decoupled from start_i and flush_i)
  always_ff @(posedge clk) begin
    if (state_q == FMA_IDLE) begin
      if (rv_op_i != RV_FP_NONE) begin
        res_q <= fast_res;
      end
    end else if ((state_q == FMA_PIPE_RUN) && (pipe_cnt_q == FMA_PIPE_LAST)) begin
      res_q <= s4_final_res;
    end
  end

  assign busy_o  = (state_q == FMA_PIPE_RUN);
  assign done_o  = (state_q == FMA_FAST_DONE) || (state_q == FMA_DONE);
  assign res_o   = res_q;
  assign flags_o = flags_q;

`ifdef VERILATOR
  /* verilator lint_off UNUSEDSIGNAL */
  logic _unused_fma;
  assign _unused_fma = &{1'b0, s4_valid_q};
  /* verilator lint_on UNUSEDSIGNAL */
`endif

endmodule
