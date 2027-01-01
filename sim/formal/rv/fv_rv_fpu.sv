// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Unit formal verification harness for RV32F floating-point components:
//   - fpu_fast_prove    : mgv_fpu_wrap (FPU_EN=1, ECC_EN=0) fast/move ops,
//                         illegal rounding-mode gating, fcsr/fflags/frm CSR
//                         updates, FLW priority, and dirty pulse tracking.
//   - fpu_cvt_prove     : magen_v_fp_cvt FCVT.W(U).S / FCVT.S.W(U)
//                         edge cases across all 5 RV rounding modes (incl. RMM).
//   - fpu_off_ecc_prove : mgv_fpu_wrap (FPU_EN=0) tie-offs and magen_v_fp_regfile
//                         (ECC_EN=1) read/write/ECC/fflags invariants.
//   - cover             : reachability witnesses for key RV32F corner cases.

module fv_rv_fpu (
  input logic                  clk,
  input logic                  rst,

  // mgv_fpu_wrap / magen_v_fp_regfile inputs
  input logic                  fp_active_i,
  input rv_isa_pkg::rv_fp_op_e fp_op_i,
  input logic [2:0]            fp_rm_i,
  input logic                  fp_flush_i,
  input logic [4:0]            fp_rs1_addr_i,
  input logic [4:0]            fp_rs2_addr_i,
  input logic [4:0]            fp_rs3_addr_i,
  input logic [4:0]            fp_rd_addr_i,
  input logic [31:0]           int_rs1_i,
  input logic                  fp_lsu_we_i,
  input logic [4:0]            fp_lsu_waddr_i,
  input logic [31:0]           fp_lsu_wdata_i,
  input logic                  fcsr_wr_en_i,
  input logic [11:0]           fcsr_wr_addr_i,
  input logic [31:0]           fcsr_wr_wdata_i,

  // magen_v_fp_cvt inputs
  input logic                  cvt_start_i,
  input logic                  cvt_flush_i,
  input logic                  cvt_is_i2f_i,
  input logic                  cvt_is_signed_i,
  input logic [31:0]           cvt_op_a_i,
  input logic [2:0]            cvt_rm_i,

  // Extra magen_v_fp_regfile (ECC_EN=1) inputs
  input logic                  rf_flags_we_i,
  input logic [5:0]            rf_flags_i
);

  import rv_isa_pkg::FPU_CVT_F2I;
  import rv_isa_pkg::FPU_CVT_I2F;
  import rv_isa_pkg::CSR_FCSR;
  import rv_isa_pkg::CSR_FFLAGS;
  import rv_isa_pkg::CSR_FRM;
  import rv_isa_pkg::RV_FP_OP_FADD;
  import rv_isa_pkg::RV_FP_OP_FCLASS;
  import rv_isa_pkg::RV_FP_OP_FCVT_S_W;
  import rv_isa_pkg::RV_FP_OP_FCVT_S_WU;
  import rv_isa_pkg::RV_FP_OP_FCVT_W_S;
  import rv_isa_pkg::RV_FP_OP_FCVT_WU_S;
  import rv_isa_pkg::RV_FP_OP_FDIV;
  import rv_isa_pkg::RV_FP_OP_FEQ;
  import rv_isa_pkg::RV_FP_OP_FLE;
  import rv_isa_pkg::RV_FP_OP_FLT;
  import rv_isa_pkg::RV_FP_OP_FMADD;
  import rv_isa_pkg::RV_FP_OP_FMAX;
  import rv_isa_pkg::RV_FP_OP_FMIN;
  import rv_isa_pkg::RV_FP_OP_FMSUB;
  import rv_isa_pkg::RV_FP_OP_FMUL;
  import rv_isa_pkg::RV_FP_OP_FMV_W_X;
  import rv_isa_pkg::RV_FP_OP_FMV_X_W;
  import rv_isa_pkg::RV_FP_OP_FNMADD;
  import rv_isa_pkg::RV_FP_OP_FNMSUB;
  import rv_isa_pkg::RV_FP_OP_FSGNJ;
  import rv_isa_pkg::RV_FP_OP_FSGNJN;
  import rv_isa_pkg::RV_FP_OP_FSGNJX;
  import rv_isa_pkg::RV_FP_OP_FSQRT;
  import rv_isa_pkg::RV_FP_OP_FSUB;
  import rv_isa_pkg::rv_fp_op_e;

  localparam logic [31:0] DEF_NAN = 32'h7FC0_0000;

  logic f_past_valid = 1'b0;
  always_ff @(posedge clk) begin
    f_past_valid <= 1'b1;
  end

  always_comb begin
    if (!f_past_valid) assume (rst);
  end

  // Helper classifiers for IEEE 754 binary32
  function automatic logic is_zero32(input logic [31:0] v);
    return (v[30:0] == 31'd0);
  endfunction

  function automatic logic is_inf32(input logic [31:0] v);
    return (v[30:23] == 8'hFF) && (v[22:0] == 23'd0);
  endfunction

  function automatic logic is_snan32(input logic [31:0] v);
    return (v[30:23] == 8'hFF) && (v[22:0] != 23'd0) && (!v[22]);
  endfunction

  function automatic logic is_qnan32(input logic [31:0] v);
    return (v[30:23] == 8'hFF) && (v[22:0] != 23'd0) && v[22];
  endfunction

  function automatic logic is_nan32(input logic [31:0] v);
    return (v[30:23] == 8'hFF) && (v[22:0] != 23'd0);
  endfunction

  function automatic logic is_subn32(input logic [31:0] v);
    return (v[30:23] == 8'h00) && (v[22:0] != 23'd0);
  endfunction

  function automatic logic is_norm32(input logic [31:0] v);
    return (v[30:23] != 8'h00) && (v[30:23] != 8'hFF);
  endfunction

  function automatic logic is_rm_op(input rv_fp_op_e op);
    case (op)
      RV_FP_OP_FMADD,
      RV_FP_OP_FMSUB,
      RV_FP_OP_FNMSUB,
      RV_FP_OP_FNMADD,
      RV_FP_OP_FADD,
      RV_FP_OP_FSUB,
      RV_FP_OP_FMUL,
      RV_FP_OP_FDIV,
      RV_FP_OP_FSQRT,
      RV_FP_OP_FCVT_W_S,
      RV_FP_OP_FCVT_WU_S,
      RV_FP_OP_FCVT_S_W,
      RV_FP_OP_FCVT_S_WU: return 1'b1;
      default:            return 1'b0;
    endcase
  endfunction

  function automatic logic is_fast_fma_op(input rv_fp_op_e op);
    case (op)
      RV_FP_OP_FSGNJ,
      RV_FP_OP_FSGNJN,
      RV_FP_OP_FSGNJX,
      RV_FP_OP_FMIN,
      RV_FP_OP_FMAX,
      RV_FP_OP_FEQ,
      RV_FP_OP_FLT,
      RV_FP_OP_FLE,
      RV_FP_OP_FCLASS: return 1'b1;
      default:         return 1'b0;
    endcase
  endfunction

  function automatic logic is_int_rd_fast(input rv_fp_op_e op);
    case (op)
      RV_FP_OP_FEQ,
      RV_FP_OP_FLT,
      RV_FP_OP_FLE,
      RV_FP_OP_FCLASS,
      RV_FP_OP_FMV_X_W: return 1'b1;
      default:          return 1'b0;
    endcase
  endfunction

  function automatic logic [31:0] ref_fast_res(
    input rv_fp_op_e   op,
    input logic [31:0] a,
    input logic [31:0] b
  );
    logic a_s, b_s, a_z, b_z, a_nan, b_nan, a_eq, a_lt, a_gt;
    a_s   = a[31];
    b_s   = b[31];
    a_z   = is_zero32(a);
    b_z   = is_zero32(b);
    a_nan = is_nan32(a);
    b_nan = is_nan32(b);
    a_eq  = (a_z && b_z) || (a == b);
    a_lt  = (!a_eq) && ((a_s != b_s) ? a_s :
                        (a_s ? (a[30:0] > b[30:0]) : (a[30:0] < b[30:0])));
    a_gt  = (!a_eq) && (!a_lt);

    case (op)
      RV_FP_OP_FSGNJ:  return { b[31], a[30:0]};
      RV_FP_OP_FSGNJN: return {~b[31], a[30:0]};
      RV_FP_OP_FSGNJX: return {a[31] ^ b[31], a[30:0]};
      RV_FP_OP_FCLASS: begin
        return {
          22'd0,
          is_qnan32(a),
          is_snan32(a),
          (!a_s) && is_inf32(a),
          (!a_s) && is_norm32(a),
          (!a_s) && is_subn32(a),
          (!a_s) && a_z,
          a_s    && a_z,
          a_s    && is_subn32(a),
          a_s    && is_norm32(a),
          a_s    && is_inf32(a)
        };
      end
      RV_FP_OP_FEQ:  return (a_nan || b_nan) ? 32'd0 : {31'd0, a_eq};
      RV_FP_OP_FLT:  return (a_nan || b_nan) ? 32'd0 : {31'd0, a_lt};
      RV_FP_OP_FLE:  return (a_nan || b_nan) ? 32'd0 : {31'd0, (a_lt || a_eq)};
      RV_FP_OP_FMIN: begin
        if (a_nan && b_nan) return DEF_NAN;
        if (a_nan)          return b;
        if (b_nan)          return a;
        if (a_z && b_z)     return {(a_s | b_s), 31'd0};
        return a_lt ? a : b;
      end
      RV_FP_OP_FMAX: begin
        if (a_nan && b_nan) return DEF_NAN;
        if (a_nan)          return b;
        if (b_nan)          return a;
        if (a_z && b_z)     return {(a_s & b_s), 31'd0};
        return a_gt ? a : b;
      end
      default: return 32'd0;
    endcase
  endfunction

  function automatic logic [4:0] ref_fast_fflags(
    input rv_fp_op_e   op,
    input logic [31:0] a,
    input logic [31:0] b
  );
    logic nv;
    nv = 1'b0;
    case (op)
      RV_FP_OP_FEQ:  nv = is_snan32(a) || is_snan32(b);
      RV_FP_OP_FLT,
      RV_FP_OP_FLE:  nv = is_nan32(a) || is_nan32(b);
      RV_FP_OP_FMIN,
      RV_FP_OP_FMAX: nv = is_snan32(a) || is_snan32(b);
      default:       nv = 1'b0;
    endcase
    return {nv, 4'b0000};
  endfunction

  // =========================================================================
  // Task 1 / Cover: mgv_fpu_wrap fast ops, illegal rm, fcsr, FLW, dirty
  // =========================================================================
`ifdef FV_MODE_FAST
`define FV_HAVE_WRAP 1
`endif
`ifdef FV_MODE_COVER
`define FV_HAVE_WRAP 1
`endif

`ifdef FV_HAVE_WRAP
  logic [31:0] fp_rs2_data_o;
  logic        fp_busy_o;
  logic        fp_done_o;
  logic        fp_int_we_o;
  logic [31:0] fp_int_res_o;
  logic        fp_rd_we_o;
  logic [31:0] fp_rd_data_o;
  logic        rm_illegal_o;
  logic [31:0] fcsr_o;
  logic        fp_dirty_o;
  logic        wrap_sbe_o;
  logic        wrap_dbe_o;

  mgv_fpu_wrap #(
    .FPU_EN (1'b1),
    .ECC_EN (1'b0)
  ) u_fpu (
    .clk             (clk),
    .rst             (rst),
    .fp_active_i     (fp_active_i),
    .fp_op_i         (fp_op_i),
    .fp_rm_i         (fp_rm_i),
    .fp_flush_i      (fp_flush_i),
    .fp_rs1_addr_i   (fp_rs1_addr_i),
    .fp_rs2_addr_i   (fp_rs2_addr_i),
    .fp_rs3_addr_i   (fp_rs3_addr_i),
    .fp_rd_addr_i    (fp_rd_addr_i),
    .int_rs1_i       (int_rs1_i),
    .fp_lsu_we_i     (fp_lsu_we_i),
    .fp_lsu_waddr_i  (fp_lsu_waddr_i),
    .fp_lsu_wdata_i  (fp_lsu_wdata_i),
    .fp_rs2_data_o   (fp_rs2_data_o),
    .fp_busy_o       (fp_busy_o),
    .fp_done_o       (fp_done_o),
    .fp_int_we_o     (fp_int_we_o),
    .fp_int_res_o    (fp_int_res_o),
    .fp_rd_we_o      (fp_rd_we_o),
    .fp_rd_data_o    (fp_rd_data_o),
    .rm_illegal_o    (rm_illegal_o),
    .fcsr_o          (fcsr_o),
    .fcsr_wr_en_i    (fcsr_wr_en_i),
    .fcsr_wr_addr_i  (fcsr_wr_addr_i),
    .fcsr_wr_wdata_i (fcsr_wr_wdata_i),
    .fp_dirty_o      (fp_dirty_o),
    .ecc_sbe_o       (wrap_sbe_o),
    .ecc_dbe_o       (wrap_dbe_o)
  );

  logic [2:0]  eff_rm_w;
  logic        csr_wr_valid_w;
  logic [7:0]  ref_fcsr_q;
  logic [31:0] ref_rf_q [0:31];
  logic        pend_fast_q;
  rv_fp_op_e   pend_op_q;
  logic [31:0] pend_a_q;
  logic [31:0] pend_b_q;
  logic [4:0]  pend_rd_q;

  assign eff_rm_w       = (fp_rm_i == 3'b111) ? ref_fcsr_q[7:5] : fp_rm_i;
  assign csr_wr_valid_w = fcsr_wr_en_i &&
                          ((fcsr_wr_addr_i == CSR_FFLAGS) ||
                           (fcsr_wr_addr_i == CSR_FRM) ||
                           (fcsr_wr_addr_i == CSR_FCSR));

  // Constrain to fast ops, FMV, or rounding ops with illegal rm (>=5)
  always_comb begin
    assume (is_fast_fma_op(fp_op_i) ||
            (fp_op_i == RV_FP_OP_FMV_X_W) ||
            (fp_op_i == RV_FP_OP_FMV_W_X) ||
            (is_rm_op(fp_op_i) && (eff_rm_w >= 3'd5)));
    if (pend_fast_q) begin
      assume (fp_active_i && !fp_flush_i && (fp_op_i == pend_op_q) && (fp_rd_addr_i == pend_rd_q));
    end
  end

  logic [4:0] exp_fflags_w;
  logic [7:0] next_ref_fcsr;
  logic       exp_rm_ill_w;
  logic       exp_mv_done_w;
  logic       exp_fast_launch_w;
  logic       exp_fast_done_w;
  logic       exp_flags_we_w;

  assign exp_rm_ill_w      = fp_active_i && (!fp_flush_i) && is_rm_op(fp_op_i) &&
                             (eff_rm_w >= 3'd5);
  assign exp_mv_done_w     = fp_active_i && (!fp_flush_i) && (!exp_rm_ill_w) &&
                             ((fp_op_i == RV_FP_OP_FMV_X_W) || (fp_op_i == RV_FP_OP_FMV_W_X));
  assign exp_fast_launch_w = fp_active_i && (!fp_flush_i) && (!exp_rm_ill_w) &&
                             is_fast_fma_op(fp_op_i) && (!pend_fast_q);
  assign exp_fast_done_w   = fp_active_i && (!fp_flush_i) && pend_fast_q;
  assign exp_fflags_w      = exp_fast_done_w ? ref_fast_fflags(pend_op_q, pend_a_q, pend_b_q) :
                                               5'd0;
  assign exp_flags_we_w    = exp_fast_done_w && (|exp_fflags_w);

  always_comb begin
    next_ref_fcsr = ref_fcsr_q;
    if (csr_wr_valid_w) begin
      case (fcsr_wr_addr_i)
        CSR_FFLAGS: next_ref_fcsr = {ref_fcsr_q[7:5], fcsr_wr_wdata_i[4:0]};
        CSR_FRM:    next_ref_fcsr = {fcsr_wr_wdata_i[2:0], ref_fcsr_q[4:0]};
        CSR_FCSR:   next_ref_fcsr = fcsr_wr_wdata_i[7:0];
        default:    next_ref_fcsr = ref_fcsr_q;
      endcase
    end else if (exp_flags_we_w) begin
      next_ref_fcsr[4:0] = ref_fcsr_q[4:0] | exp_fflags_w;
    end
  end

  always_ff @(posedge clk) begin
    if (rst) begin
      ref_fcsr_q  <= 8'd0;
      pend_fast_q <= 1'b0;
      for (int i = 0; i < 32; i++) begin
        ref_rf_q[i] <= 32'd0;
      end
    end else begin
      ref_fcsr_q <= next_ref_fcsr;

      if (fp_flush_i || (!fp_active_i) || exp_rm_ill_w) begin
        pend_fast_q <= 1'b0;
      end else if (pend_fast_q) begin
        pend_fast_q <= 1'b0;
      end else if (exp_fast_launch_w) begin
        pend_fast_q <= 1'b1;
        pend_op_q   <= fp_op_i;
        pend_a_q    <= ref_rf_q[fp_rs1_addr_i];
        pend_b_q    <= ref_rf_q[fp_rs2_addr_i];
        pend_rd_q   <= fp_rd_addr_i;
      end

      // FLW takes priority over compute writeback
      if (fp_lsu_we_i) begin
        ref_rf_q[fp_lsu_waddr_i] <= fp_lsu_wdata_i;
      end else if (exp_mv_done_w && (fp_op_i == RV_FP_OP_FMV_W_X)) begin
        ref_rf_q[fp_rd_addr_i] <= int_rs1_i;
      end else if (exp_fast_done_w && (!is_int_rd_fast(pend_op_q))) begin
        ref_rf_q[pend_rd_q] <= ref_fast_res(pend_op_q, pend_a_q, pend_b_q);
      end
    end
  end

`ifdef FV_MODE_FAST
  always_comb begin
    if (!rst) begin
      // Inductive state invariants matching DUT and shadow model
      assert (u_fpu.gen_fpu.op_pending_q == pend_fast_q);
      assert (u_fpu.gen_fpu.u_fp_rf.fpscr_q == {24'd0, ref_fcsr_q});
      assert (u_fpu.gen_fpu.u_fp_fma.state_q == (pend_fast_q ? 3'd1 : 3'd0));
      assert (u_fpu.gen_fpu.u_fp_div_sqrt.state_q == 3'd0);
      assert (u_fpu.gen_fpu.u_fp_cvt.done_q == 1'b0);
      if (pend_fast_q) begin
        assert (is_fast_fma_op(pend_op_q));
        assert (u_fpu.gen_fpu.u_fp_fma.res_q == ref_fast_res(pend_op_q, pend_a_q, pend_b_q));
        assert (u_fpu.gen_fpu.u_fp_fma.flags_q ==
                {5'd0, ref_fast_fflags(pend_op_q, pend_a_q, pend_b_q)[4]});
      end
      for (int i = 0; i < 32; i++) begin
        assert (u_fpu.gen_fpu.u_fp_rf.sreg_q[i] == ref_rf_q[i]);
      end

      assert (fcsr_o == {24'd0, ref_fcsr_q});
      assert (fp_rs2_data_o == ref_rf_q[fp_rs2_addr_i]);
      assert (rm_illegal_o == exp_rm_ill_w);
      assert (!wrap_sbe_o);
      assert (!wrap_dbe_o);

      // Illegal rm blocks completion, writebacks, and flag updates
      if (exp_rm_ill_w) begin
        assert (!fp_done_o);
        assert (!fp_rd_we_o);
        assert (!fp_int_we_o);
      end

      // FMV.X.W / FMV.W.X complete in 1 cycle with verbatim bitcast
      if (exp_mv_done_w) begin
        assert (fp_done_o);
        if (fp_op_i == RV_FP_OP_FMV_X_W) begin
          assert (fp_int_we_o);
          assert (!fp_rd_we_o);
          assert (fp_int_res_o == ref_rf_q[fp_rs1_addr_i]);
        end else begin
          assert (fp_rd_we_o);
          assert (!fp_int_we_o);
          assert (fp_rd_data_o == int_rs1_i);
        end
      end

      // Fast FMA ops complete on next cycle with exact IEEE 754-2008 / RV32F result
      if (exp_fast_done_w) begin
        assert (fp_done_o);
        if (is_int_rd_fast(pend_op_q)) begin
          assert (fp_int_we_o);
          assert (!fp_rd_we_o);
          assert (fp_int_res_o == ref_fast_res(pend_op_q, pend_a_q, pend_b_q));
        end else begin
          assert (fp_rd_we_o);
          assert (!fp_int_we_o);
          assert (fp_rd_data_o == ref_fast_res(pend_op_q, pend_a_q, pend_b_q));
        end
      end

      // Architectural dirty pulse
      assert (fp_dirty_o == (fp_lsu_we_i ||
                             (exp_mv_done_w && (fp_op_i == RV_FP_OP_FMV_W_X)) ||
                             (exp_fast_done_w && (!is_int_rd_fast(pend_op_q))) ||
                             csr_wr_valid_w ||
                             exp_flags_we_w));
    end
  end
`endif

`ifdef FV_MODE_COVER
  always_comb begin
    if (!rst) begin
      // FMIN(-0.0, +0.0) == -0.0 and FMAX(-0.0, +0.0) == +0.0
      cover (exp_fast_done_w && (pend_op_q == RV_FP_OP_FMIN) &&
             (pend_a_q == 32'h8000_0000) && (pend_b_q == 32'h0000_0000) &&
             (fp_rd_data_o == 32'h8000_0000));
      cover (exp_fast_done_w && (pend_op_q == RV_FP_OP_FMAX) &&
             (pend_a_q == 32'h8000_0000) && (pend_b_q == 32'h0000_0000) &&
             (fp_rd_data_o == 32'h0000_0000));
      // FMIN/FMAX one-NaN and both-NaN
      cover (exp_fast_done_w && (pend_op_q == RV_FP_OP_FMIN) &&
             is_nan32(pend_a_q) && is_nan32(pend_b_q) && (fp_rd_data_o == DEF_NAN));
      cover (exp_fast_done_w && (pend_op_q == RV_FP_OP_FMAX) &&
             is_snan32(pend_a_q) && (!is_nan32(pend_b_q)) && (fp_rd_data_o == pend_b_q));
      // FCLASS subnormal & sNaN
      cover (exp_fast_done_w && (pend_op_q == RV_FP_OP_FCLASS) &&
             (is_subn32(pend_a_q) || is_snan32(pend_a_q)));
      // FEQ / FLT / FLE with sNaN raising NV
      cover (exp_fast_done_w && (pend_op_q == RV_FP_OP_FEQ) &&
             (is_snan32(pend_a_q) || is_snan32(pend_b_q)) && (fp_int_res_o == 32'd0));
      cover (exp_fast_done_w && (pend_op_q == RV_FP_OP_FLT) &&
             is_snan32(pend_a_q) && (fp_int_res_o == 32'd0));
      // Illegal rounding mode and FMV bitcasts
      cover (rm_illegal_o);
      cover (exp_mv_done_w && (fp_op_i == RV_FP_OP_FMV_X_W));
      cover (exp_mv_done_w && (fp_op_i == RV_FP_OP_FMV_W_X));
      // Sticky fflags updated in fcsr
      cover (fcsr_o[4] == 1'b1);
    end
  end
`endif
`endif // FV_HAVE_WRAP

  // =========================================================================
  // Task 2 / Cover: magen_v_fp_cvt edge cases & rounding modes
  // =========================================================================
`ifdef FV_MODE_CVT
`define FV_HAVE_CVT 1
`endif
`ifdef FV_MODE_COVER
`define FV_HAVE_CVT 1
`endif

`ifdef FV_HAVE_CVT
  logic        cvt_done_o;
  logic [31:0] cvt_res_o;
  logic [5:0]  cvt_flags_o;

  magen_v_fp_cvt u_cvt (
    .clk            (clk),
    .rst            (rst),
    .start_i        (cvt_start_i),
    .flush_i        (cvt_flush_i),
    .fpu_op_i       (cvt_is_i2f_i ? FPU_CVT_I2F : FPU_CVT_F2I),
    .op_a_i         (cvt_op_a_i),
    .is_signed_i    (cvt_is_signed_i),
    .fpscr_rmode_i  (2'b00),
    .rmode_ovr_en_i (1'b1),
    .rmode_ovr_i    (cvt_rm_i),
    .done_o         (cvt_done_o),
    .res_o          (cvt_res_o),
    .flags_o        (cvt_flags_o)
  );

  always_comb begin
    assume (cvt_rm_i <= 3'd4);
  end

  logic        prev_cvt_rst;
  logic        prev_cvt_flush;
  logic        prev_cvt_start;
  logic        prev_cvt_i2f;
  logic        prev_cvt_signed;
  logic [31:0] prev_cvt_a;
  logic [2:0]  prev_cvt_rm;

  always_ff @(posedge clk) begin
    prev_cvt_rst    <= rst;
    prev_cvt_flush  <= cvt_flush_i;
    prev_cvt_start  <= cvt_start_i;
    prev_cvt_i2f    <= cvt_is_i2f_i;
    prev_cvt_signed <= cvt_is_signed_i;
    prev_cvt_a      <= cvt_op_a_i;
    prev_cvt_rm     <= cvt_rm_i;
  end

`ifdef FV_MODE_CVT
  always @(posedge clk) begin
    if (f_past_valid) begin
      if (prev_cvt_rst || prev_cvt_flush) begin
        assert (!cvt_done_o);
        assert (cvt_flags_o == 6'd0);
      end else begin
        assert (cvt_done_o == prev_cvt_start);
        if (cvt_done_o) begin
          if (!prev_cvt_i2f) begin
            // FCVT.W.S / FCVT.WU.S
            if (is_nan32(prev_cvt_a)) begin
              assert (cvt_res_o == (prev_cvt_signed ? 32'h7FFF_FFFF : 32'hFFFF_FFFF));
              assert (cvt_flags_o[0] == 1'b1); // NV
              assert (cvt_flags_o[4] == 1'b0); // NX
            end else if (is_inf32(prev_cvt_a)) begin
              if (prev_cvt_a[31]) begin
                assert (cvt_res_o == (prev_cvt_signed ? 32'h8000_0000 : 32'h0000_0000));
              end else begin
                assert (cvt_res_o == (prev_cvt_signed ? 32'h7FFF_FFFF : 32'hFFFF_FFFF));
              end
              assert (cvt_flags_o[0] == 1'b1);
            end else if (is_zero32(prev_cvt_a)) begin
              assert (cvt_res_o == 32'd0);
              assert (cvt_flags_o == 6'd0);
            end else if (prev_cvt_signed) begin
              // Exact -2^31 (-2147483648.0 = 32'hCF00_0000)
              if (prev_cvt_a == 32'hCF00_0000) begin
                assert (cvt_res_o == 32'h8000_0000);
                assert (cvt_flags_o == 6'd0);
              end else if ((prev_cvt_a[30:23] >= 8'd158) && (!prev_cvt_a[31])) begin
                assert (cvt_res_o == 32'h7FFF_FFFF);
                assert (cvt_flags_o[0] == 1'b1);
              end else if ((prev_cvt_a[30:23] >= 8'd158) && prev_cvt_a[31] &&
                           (prev_cvt_a > 32'hCF00_0000)) begin
                assert (cvt_res_o == 32'h8000_0000);
                assert (cvt_flags_o[0] == 1'b1);
              end
            end else begin
              // Unsigned FCVT.WU.S: -0.5 exact rounding-mode rule
              if (prev_cvt_a == 32'hBF00_0000) begin
                assert (cvt_res_o == 32'd0);
                if ((prev_cvt_rm == 3'b010) || (prev_cvt_rm == 3'b100)) begin
                  assert (cvt_flags_o[0] == 1'b1); // RDN / RMM -> rounds to -1 -> NV=1
                  assert (cvt_flags_o[4] == 1'b0);
                end else begin
                  assert (cvt_flags_o[0] == 1'b0); // RNE / RTZ / RUP -> rounds to 0 -> NX=1
                  assert (cvt_flags_o[4] == 1'b1);
                end
              end
              if ((prev_cvt_a[30:23] >= 8'd159) && (!prev_cvt_a[31])) begin
                assert (cvt_res_o == 32'hFFFF_FFFF);
                assert (cvt_flags_o[0] == 1'b1);
              end
            end
          end else begin
            // FCVT.S.W / FCVT.S.WU
            assert (cvt_res_o[30:23] != 8'hFF); // Never produces Inf or NaN
            if (prev_cvt_a == 32'd0) begin
              assert (cvt_res_o == 32'd0);
              assert (cvt_flags_o == 6'd0);
            end else if (!prev_cvt_signed) begin
              assert (cvt_res_o[31] == 1'b0);
            end else begin
              assert (cvt_res_o[31] == prev_cvt_a[31]);
            end

            // Exact midpoint tie: 0x0100_0001 (2^24 + 1)
            //   RNE (ties-to-even) -> 0x4B80_0000 (2^24)
            //   RMM (ties-away)    -> 0x4B80_0001 (2^24 + 2)
            if (prev_cvt_a == 32'h0100_0001) begin
              assert (cvt_flags_o[4] == 1'b1); // NX
              if (prev_cvt_rm == 3'b000) begin
                assert (cvt_res_o == 32'h4B80_0000);
              end else if (prev_cvt_rm == 3'b100) begin
                assert (cvt_res_o == 32'h4B80_0001);
              end
            end
          end
        end
      end
    end
  end
`endif

`ifdef FV_MODE_COVER
  always @(posedge clk) begin
    if (f_past_valid && !prev_cvt_rst && !prev_cvt_flush && cvt_done_o) begin
      cover ((!prev_cvt_i2f) && prev_cvt_signed && is_nan32(prev_cvt_a) &&
             (cvt_res_o == 32'h7FFF_FFFF) && cvt_flags_o[0]);
      cover ((!prev_cvt_i2f) && (!prev_cvt_signed) && is_nan32(prev_cvt_a) &&
             (cvt_res_o == 32'hFFFF_FFFF) && cvt_flags_o[0]);
      cover ((!prev_cvt_i2f) && (!prev_cvt_signed) && (prev_cvt_a == 32'hBF00_0000) &&
             (prev_cvt_rm == 3'b100) && cvt_flags_o[0]);
      cover (prev_cvt_i2f && (prev_cvt_a == 32'h0100_0001) && (prev_cvt_rm == 3'b100) &&
             (cvt_res_o == 32'h4B80_0001));
    end
  end
`endif
`endif // FV_HAVE_CVT

  // =========================================================================
  // Task 3: mgv_fpu_wrap (FPU_EN=0) & magen_v_fp_regfile (ECC_EN=1)
  // =========================================================================
`ifdef FV_MODE_OFF_ECC
  logic [31:0] off_rs2_data_o;
  logic        off_busy_o;
  logic        off_done_o;
  logic        off_int_we_o;
  logic [31:0] off_int_res_o;
  logic        off_rd_we_o;
  logic [31:0] off_rd_data_o;
  logic        off_rm_illegal_o;
  logic [31:0] off_fcsr_o;
  logic        off_dirty_o;
  logic        off_sbe_o;
  logic        off_dbe_o;

  mgv_fpu_wrap #(
    .FPU_EN (1'b0),
    .ECC_EN (1'b0)
  ) u_fpu_off (
    .clk             (clk),
    .rst             (rst),
    .fp_active_i     (fp_active_i),
    .fp_op_i         (fp_op_i),
    .fp_rm_i         (fp_rm_i),
    .fp_flush_i      (fp_flush_i),
    .fp_rs1_addr_i   (fp_rs1_addr_i),
    .fp_rs2_addr_i   (fp_rs2_addr_i),
    .fp_rs3_addr_i   (fp_rs3_addr_i),
    .fp_rd_addr_i    (fp_rd_addr_i),
    .int_rs1_i       (int_rs1_i),
    .fp_lsu_we_i     (fp_lsu_we_i),
    .fp_lsu_waddr_i  (fp_lsu_waddr_i),
    .fp_lsu_wdata_i  (fp_lsu_wdata_i),
    .fp_rs2_data_o   (off_rs2_data_o),
    .fp_busy_o       (off_busy_o),
    .fp_done_o       (off_done_o),
    .fp_int_we_o     (off_int_we_o),
    .fp_int_res_o    (off_int_res_o),
    .fp_rd_we_o      (off_rd_we_o),
    .fp_rd_data_o    (off_rd_data_o),
    .rm_illegal_o    (off_rm_illegal_o),
    .fcsr_o          (off_fcsr_o),
    .fcsr_wr_en_i    (fcsr_wr_en_i),
    .fcsr_wr_addr_i  (fcsr_wr_addr_i),
    .fcsr_wr_wdata_i (fcsr_wr_wdata_i),
    .fp_dirty_o      (off_dirty_o),
    .ecc_sbe_o       (off_sbe_o),
    .ecc_dbe_o       (off_dbe_o)
  );

  logic [31:0] ecc_ra_data_o;
  logic [31:0] ecc_rb_data_o;
  logic [31:0] ecc_rc_data_o;
  logic [31:0] ecc_fpscr_o;
  logic        ecc_sbe_o;
  logic        ecc_dbe_o;

  magen_v_fp_regfile #(
    .ECC_EN (1'b1)
  ) u_fp_rf_ecc (
    .clk              (clk),
    .rst              (rst),
    .ra_addr_i        (fp_rs1_addr_i),
    .ra_data_o        (ecc_ra_data_o),
    .rb_addr_i        (fp_rs2_addr_i),
    .rb_data_o        (ecc_rb_data_o),
    .rc_addr_i        (fp_rs3_addr_i),
    .rc_data_o        (ecc_rc_data_o),
    .wa_en_i          (fp_lsu_we_i),
    .wa_addr_i        (fp_lsu_waddr_i),
    .wa_data_i        (fp_lsu_wdata_i),
    .fpscr_wr_i       (fcsr_wr_en_i),
    .fpscr_wdata_i    (fcsr_wr_wdata_i),
    .fpscr_flags_we_i (rf_flags_we_i),
    .fpscr_flags_i    (rf_flags_i),
    .fpscr_o          (ecc_fpscr_o),
    .ecc_sbe_o        (ecc_sbe_o),
    .ecc_dbe_o        (ecc_dbe_o)
  );

  logic [31:0] ref_ecc_rf_q [0:31];
  logic [7:0]  ref_ecc_fcsr_q;

  always_ff @(posedge clk) begin
    if (rst) begin
      ref_ecc_fcsr_q <= 8'd0;
      for (int i = 0; i < 32; i++) begin
        ref_ecc_rf_q[i] <= 32'd0;
      end
    end else begin
      if (fp_lsu_we_i) begin
        ref_ecc_rf_q[fp_lsu_waddr_i] <= fp_lsu_wdata_i;
      end
      if (fcsr_wr_en_i) begin
        ref_ecc_fcsr_q <= fcsr_wr_wdata_i[7:0];
      end else if (rf_flags_we_i) begin
        // {idc, ixc, ufc, ofc, dzc, ioc} -> {NV, DZ, OF, UF, NX}
        ref_ecc_fcsr_q[4:0] <= ref_ecc_fcsr_q[4:0] | {
          rf_flags_i[0],
          rf_flags_i[1],
          rf_flags_i[2],
          rf_flags_i[3],
          rf_flags_i[4]
        };
      end
    end
  end

  function automatic logic [6:0] ref_hsiao_ecc(input logic [31:0] d);
    logic [6:0] p;
    p[0] = ^(d & 32'h0000_1FFF);
    p[1] = ^(d & 32'h007F_E00F);
    p[2] = ^(d & 32'h1F81_E0F0);
    p[3] = ^(d & 32'h638E_2311);
    p[4] = ^(d & 32'hACB2_4D22);
    p[5] = ^(d & 32'hD554_9644);
    p[6] = ^(d & 32'hFA69_1888);
    return p;
  endfunction

  always_comb begin
    // FPU_EN=0 strictly zero outputs
    assert (off_rs2_data_o == 32'd0);
    assert (!off_busy_o);
    assert (!off_done_o);
    assert (!off_int_we_o);
    assert (off_int_res_o == 32'd0);
    assert (!off_rd_we_o);
    assert (off_rd_data_o == 32'd0);
    assert (!off_rm_illegal_o);
    assert (off_fcsr_o == 32'd0);
    assert (!off_dirty_o);
    assert (!off_sbe_o);
    assert (!off_dbe_o);

    // ECC-protected RV32F regfile matches shadow model with zero spurious errors
    if (!rst) begin
      assert (u_fp_rf_ecc.fpscr_q == {24'd0, ref_ecc_fcsr_q});
      assert (u_fp_rf_ecc.gen_fp_ecc.fpscr_ecc_q == ref_hsiao_ecc({24'd0, ref_ecc_fcsr_q}));
      for (int i = 0; i < 32; i++) begin
        assert (u_fp_rf_ecc.sreg_q[i] == ref_ecc_rf_q[i]);
        assert (u_fp_rf_ecc.gen_fp_ecc.sreg_ecc_q[i] == ref_hsiao_ecc(ref_ecc_rf_q[i]));
      end
      assert (ecc_fpscr_o == {24'd0, ref_ecc_fcsr_q});
      assert (ecc_ra_data_o == ref_ecc_rf_q[fp_rs1_addr_i]);
      assert (ecc_rb_data_o == ref_ecc_rf_q[fp_rs2_addr_i]);
      assert (ecc_rc_data_o == ref_ecc_rf_q[fp_rs3_addr_i]);
      assert (!ecc_sbe_o);
      assert (!ecc_dbe_o);
    end
  end
`endif // FV_MODE_OFF_ECC

endmodule
