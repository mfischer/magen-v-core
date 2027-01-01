// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// IEEE 754-2008 Binary32 Conversion Unit (RV32F):
//   - FCVT.W(U).S (FPU_CVT_F2I) & FCVT.S.W(U) (FPU_CVT_I2F), 32-bit signed/unsigned
//   - NaN  -> INT_MAX (32'h7FFF_FFFF) signed / UINT_MAX (32'hFFFF_FFFF) unsigned, NV=1
//   - +Inf -> INT_MAX (signed) / UINT_MAX (unsigned), NV=1
//   - -Inf -> INT_MIN (32'h8000_0000) signed / 0 unsigned, NV=1
//   - I2F and F2I both honor rmode_ovr_en_i/rmode_ovr_i (3'b100 = RV RMM ties-away)
//   - 1-cycle registered completion.
//
// SV-2012 subset rules:
//   - Active-high synchronous reset on control/valid/status FFs only.
//   - No reset on wide datapath registers (res_q).
//   - Zero latches, explicit default: in every case, no '/' or '%' operators.

module magen_v_fp_cvt (
  input  logic                clk,
  input  logic                rst,

  input  logic                start_i,
  input  logic                flush_i,
  input  rv_isa_pkg::fpu_op_e fpu_op_i,       // FPU_CVT_I2F, FPU_CVT_F2I
  input  logic [31:0]         op_a_i,         // Source rs1
  input  logic                is_signed_i,    // 1=W (signed), 0=WU (unsigned)
  input  logic [1:0]          fpscr_rmode_i,  // 00=RNE, 01=RUP, 10=RDN, 11=RTZ
  input  logic                rmode_ovr_en_i, // 1=use rmode_ovr_i, 0=use fpscr_rmode_i
  input  logic [2:0]          rmode_ovr_i,    // 000=RNE, 001=RUP, 010=RDN, 011=RTZ, 100=RMM

  output logic                done_o,
  output logic [31:0]         res_o,
  output logic [5:0]          flags_o         // {1'b0, ixc, ufc, ofc, dzc, ioc}
);

  import rv_isa_pkg::FPU_CVT_F2I;
  import rv_isa_pkg::FPU_CVT_I2F;

  // Shared rounding decision helper (supports RNE, RUP, RDN, RTZ, RMM)
  function automatic logic calc_round_up(
    input logic [2:0] rmode3,
    input logic       sign,
    input logic       lsb,
    input logic       g_bit,
    input logic       r_bit,
    input logic       s_bit
  );
    logic inexact;
    inexact = g_bit | r_bit | s_bit;
    case (rmode3)
      3'b000:  return g_bit && (r_bit || s_bit || lsb); // RNE (ties to even)
      3'b001:  return (!sign) && inexact;               // RUP (+Inf)
      3'b010:  return sign && inexact;                  // RDN (-Inf)
      3'b011:  return 1'b0;                             // RTZ (truncate)
      3'b100:  return g_bit;                            // RMM (ties away from zero)
      default: return 1'b0;
    endcase
  endfunction

  function automatic logic [4:0] lzc32(input logic [31:0] val);
    logic [4:0] msb;
    msb = 5'd0;
    for (int i = 0; i < 32; i++) begin
      if (val[i]) msb = i[4:0];
    end
    return 5'd31 - msb;
  endfunction

  // Combinational conversion evaluation
  logic [31:0] comb_res;
  logic [5:0]  comb_flags;

  always_comb begin
    logic [2:0]         eff_rm;
    logic               sp_s;
    logic [7:0]         sp_e;
    logic [22:0]        sp_f;
    logic               sp_e_zero, sp_e_ones, sp_f_nz;
    logic               sp_subn, sp_zero, sp_inf, sp_qnan, sp_snan;
    logic signed [9:0]  sp_exp_unb;
    logic [23:0]        sp_mant;

    // I2F variables
    logic               i2f_sign;
    logic [31:0]        i2f_mag;
    logic [4:0]         i2f_lz;
    logic [31:0]        i2f_norm;
    logic signed [9:0]  i2f_exp;
    logic [23:0]        i2f_m24;
    logic [24:0]        i2f_m25;
    logic               i2f_g, i2f_r, i2f_s, i2f_up, i2f_inexact;

    // F2I variables
    logic [32:0]        f2i_int_mag;
    logic [4:0]         f2i_rsh;
    logic               f2i_g, f2i_r, f2i_s, f2i_inexact, f2i_up;
    logic [32:0]        f2i_rnd_mag;
    logic signed [33:0] f2i_s34;
    logic signed [33:0] f2i_min_s34, f2i_max_s34;

    comb_res   = 32'h0000_0000;
    comb_flags = 6'b000000;
    eff_rm     = rmode_ovr_en_i ? rmode_ovr_i : {1'b0, fpscr_rmode_i};

    // Unpack SP op_a_i (subnormals preserved)
    sp_s      = op_a_i[31];
    sp_e      = op_a_i[30:23];
    sp_f      = op_a_i[22:0];
    sp_e_zero = (sp_e == 8'h00);
    sp_e_ones = (sp_e == 8'hFF);
    sp_f_nz   = (sp_f != 23'h0);
    sp_subn   = sp_e_zero && sp_f_nz;
    sp_zero   = sp_e_zero && (!sp_f_nz);
    sp_inf    = sp_e_ones && (!sp_f_nz);
    sp_qnan   = sp_e_ones && sp_f_nz && sp_f[22];
    sp_snan   = sp_e_ones && sp_f_nz && (!sp_f[22]);

    if (sp_zero || sp_inf || sp_qnan || sp_snan) begin
      sp_exp_unb = -10'sd126;
      sp_mant    = 24'd0;
    end else if (sp_subn) begin
      sp_exp_unb = -10'sd126;
      sp_mant    = {1'b0, sp_f};
    end else begin
      sp_exp_unb = $signed({2'b00, sp_e}) - 10'sd127;
      sp_mant    = {1'b1, sp_f};
    end

    // Defaults (zero-latch hygiene)
    i2f_sign    = 1'b0;
    i2f_mag     = 32'd0;
    i2f_lz      = 5'd0;
    i2f_norm    = 32'd0;
    i2f_exp     = 10'sd0;
    i2f_m24     = 24'd0;
    i2f_m25     = 25'd0;
    i2f_g       = 1'b0;
    i2f_r       = 1'b0;
    i2f_s       = 1'b0;
    i2f_up      = 1'b0;
    i2f_inexact = 1'b0;

    f2i_int_mag = 33'd0;
    f2i_rsh     = 5'd0;
    f2i_g       = 1'b0;
    f2i_r       = 1'b0;
    f2i_s       = 1'b0;
    f2i_inexact = 1'b0;
    f2i_up      = 1'b0;
    f2i_rnd_mag = 33'd0;
    f2i_s34     = 34'sd0;
    f2i_min_s34 = 34'sd0;
    f2i_max_s34 = 34'sd0;

    case (fpu_op_i)
      // -------------------------------------------------------------------
      // FCVT.S.W(U) Integer -> Float
      // -------------------------------------------------------------------
      FPU_CVT_I2F: begin
        if (op_a_i == 32'd0) begin
          comb_res = 32'h0000_0000;
        end else begin
          i2f_sign    = is_signed_i & op_a_i[31];
          i2f_mag     = i2f_sign ? (~op_a_i + 32'd1) : op_a_i;
          i2f_lz      = lzc32(i2f_mag);
          i2f_norm    = i2f_mag << i2f_lz;
          i2f_exp     = (10'sd31 - $signed({5'd0, i2f_lz})) + 10'sd127;
          i2f_m24     = i2f_norm[31:8];
          i2f_g       = i2f_norm[7];
          i2f_r       = i2f_norm[6];
          i2f_s       = |i2f_norm[5:0];
          i2f_inexact = i2f_g | i2f_r | i2f_s;
          i2f_up      = calc_round_up(eff_rm, i2f_sign, i2f_m24[0], i2f_g, i2f_r, i2f_s);
          i2f_m25     = {1'b0, i2f_m24} + {24'd0, i2f_up};
          if (i2f_m25[24]) begin
            i2f_exp = i2f_exp + 10'sd1;
          end
          comb_res      = {i2f_sign, i2f_exp[7:0], i2f_m25[24] ? i2f_m25[23:1] : i2f_m25[22:0]};
          comb_flags[4] = i2f_inexact;
        end
      end

      // -------------------------------------------------------------------
      // FCVT.W(U).S Float -> Integer
      // -------------------------------------------------------------------
      FPU_CVT_F2I: begin
        f2i_min_s34 = is_signed_i ? -34'sh0_8000_0000 : 34'sd0;
        f2i_max_s34 = is_signed_i ?  34'sh0_7FFF_FFFF : 34'sh0_FFFF_FFFF;

        if (sp_snan || sp_qnan) begin
          comb_res      = f2i_max_s34[31:0];
          comb_flags[0] = 1'b1; // IOC (NV)
        end else if (sp_zero) begin
          comb_res = 32'h0000_0000;
        end else if (sp_inf || (sp_exp_unb >= 10'sd33)) begin
          comb_res      = sp_s ? f2i_min_s34[31:0] : f2i_max_s34[31:0];
          comb_flags[0] = 1'b1; // IOC (NV)
        end else begin
          if (sp_exp_unb >= 10'sd23) begin
            f2i_int_mag = {9'd0, sp_mant} << (sp_exp_unb[4:0] - 5'd23);
            f2i_g       = 1'b0;
            f2i_r       = 1'b0;
            f2i_s       = 1'b0;
            f2i_inexact = 1'b0;
          end else if (sp_exp_unb >= 10'sd0) begin
            f2i_rsh     = 5'd23 - sp_exp_unb[4:0]; // 1..23
            f2i_int_mag = {9'd0, (sp_mant >> f2i_rsh)};
            f2i_g       = sp_mant[f2i_rsh - 5'd1];
            f2i_r       = (f2i_rsh >= 5'd2) ? sp_mant[f2i_rsh - 5'd2] : 1'b0;
            f2i_s       = (f2i_rsh >= 5'd3) ? (|(sp_mant << (5'd26 - f2i_rsh))) : 1'b0;
            f2i_inexact = f2i_g | f2i_r | f2i_s;
          end else begin
            f2i_int_mag = 33'd0;
            f2i_g       = (sp_exp_unb == -10'sd1) ? sp_mant[23] : 1'b0;
            f2i_r       = (sp_exp_unb == -10'sd1) ? sp_mant[22] :
                          ((sp_exp_unb == -10'sd2) ? sp_mant[23] : 1'b0);
            f2i_s       = (sp_exp_unb == -10'sd1) ? (|sp_mant[21:0]) :
                          ((sp_exp_unb == -10'sd2) ? (|sp_mant[22:0]) : 1'b1);
            f2i_inexact = 1'b1;
          end

          f2i_up      = calc_round_up(eff_rm, sp_s, f2i_int_mag[0], f2i_g, f2i_r, f2i_s);
          f2i_rnd_mag = f2i_int_mag + {32'd0, f2i_up};
          f2i_s34     = sp_s ? (-$signed({1'b0, f2i_rnd_mag})) : $signed({1'b0, f2i_rnd_mag});

          if (f2i_s34 > f2i_max_s34) begin
            comb_res      = f2i_max_s34[31:0];
            comb_flags[0] = 1'b1; // IOC (NV)
          end else if (f2i_s34 < f2i_min_s34) begin
            comb_res      = f2i_min_s34[31:0];
            comb_flags[0] = 1'b1; // IOC (NV)
          end else begin
            comb_res      = f2i_s34[31:0];
            comb_flags[4] = f2i_inexact; // IXC (NX)
          end
        end
      end

      default: begin
        comb_res   = 32'h0000_0000;
        comb_flags = 6'b000000;
      end
    endcase
  end

  // -------------------------------------------------------------------------
  // 1-Cycle Registered Output
  // -------------------------------------------------------------------------
  logic        done_q;
  logic [31:0] res_q;
  logic [5:0]  flags_q;

  always_ff @(posedge clk) begin
    if (rst || flush_i) begin
      done_q  <= 1'b0;
      flags_q <= 6'b000000;
    end else begin
      done_q  <= start_i;
      flags_q <= start_i ? comb_flags : 6'b000000;
    end
  end

  always_ff @(posedge clk) begin
    if (start_i && (!flush_i)) begin
      res_q <= comb_res;
    end
  end

  assign done_o  = done_q;
  assign res_o   = res_q;
  assign flags_o = flags_q;

endmodule
