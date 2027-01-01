// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Magen V RV32F Floating-Point Unit Wrapper:
//   - Wraps shared magen_v_fp_regfile, magen_v_fp_fma, magen_v_fp_div_sqrt, and
//     magen_v_fp_cvt with optional Hsiao (39,32) SECDED ECC.
//   - Supports every operation in rv_isa_pkg::rv_fp_op_e:
//       * FLW writeback port / FSW rs2 read port
//       * FMADD/FMSUB/FNMSUB/FNMADD/FADD/FSUB/FMUL via magen_v_fp_fma
//       * FSGNJ/FSGNJN/FSGNJX/FCLASS/FEQ/FLT/FLE/FMIN/FMAX fast ops
//       * FDIV/FSQRT via magen_v_fp_div_sqrt
//       * FCVT.W.S/FCVT.WU.S/FCVT.S.W/FCVT.S.WU via magen_v_fp_cvt
//       * FMV.X.W / FMV.W.X 1-cycle bitcasts
//   - Resolves RV32F rounding mode (dynamic rm=3'b111 uses fcsr.frm) and
//     flags illegal rm/frm encodings (>= 5) on rounding operations.
//   - Manages CSR_FFLAGS (0x001), CSR_FRM (0x002), and CSR_FCSR (0x003),
//     pulsing fp_dirty_o on any FP regfile write, fcsr/frm/fflags write,
//     or sticky exception flag update.
//   - FPU_EN=0 cleanly ties off all outputs with zero lint warnings.
//
// SV-2012 subset rules:
//   - Active-high synchronous reset on control FFs only.
//   - Zero latches, explicit default: in every case, no '/' or '%' operators.

module mgv_fpu_wrap #(
  parameter bit FPU_EN = 1'b1,
  parameter bit ECC_EN = 1'b0
) (
  input  logic                   clk,
  input  logic                   rst,

  // Execute control
  input  logic                   fp_active_i,
  input  rv_isa_pkg::rv_fp_op_e  fp_op_i,
  input  logic [2:0]             fp_rm_i,
  input  logic                   fp_flush_i,

  // Register indices
  input  logic [4:0]             fp_rs1_addr_i,
  input  logic [4:0]             fp_rs2_addr_i,
  input  logic [4:0]             fp_rs3_addr_i,
  input  logic [4:0]             fp_rd_addr_i,

  // Integer source operand (FCVT.S.W/WU, FMV.W.X)
  input  logic [31:0]            int_rs1_i,

  // LSU FLW writeback / FSW store data ports
  input  logic                   fp_lsu_we_i,
  input  logic [4:0]             fp_lsu_waddr_i,
  input  logic [31:0]            fp_lsu_wdata_i,
  output logic [31:0]            fp_rs2_data_o,

  // Execution status & results
  output logic                   fp_busy_o,
  output logic                   fp_done_o,
  output logic                   fp_int_we_o,
  output logic [31:0]            fp_int_res_o,
  output logic                   fp_rd_we_o,
  output logic [31:0]            fp_rd_data_o,
  output logic                   rm_illegal_o,

  // FCSR / FRM / FFLAGS CSR interface
  output logic [31:0]            fcsr_o,
  input  logic                   fcsr_wr_en_i,
  input  logic [11:0]            fcsr_wr_addr_i,
  input  logic [31:0]            fcsr_wr_wdata_i,

  // Architectural dirty & ECC status
  output logic                   fp_dirty_o,
  output logic                   ecc_sbe_o,
  output logic                   ecc_dbe_o
);

  import rv_isa_pkg::FPU_ADD;
  import rv_isa_pkg::FPU_CVT_F2I;
  import rv_isa_pkg::FPU_CVT_I2F;
  import rv_isa_pkg::FPU_FMA;
  import rv_isa_pkg::FPU_FMS;
  import rv_isa_pkg::FPU_FNMA;
  import rv_isa_pkg::FPU_FNMS;
  import rv_isa_pkg::FPU_MUL;
  import rv_isa_pkg::FPU_NONE;
  import rv_isa_pkg::FPU_SUB;
  import rv_isa_pkg::fpu_op_e;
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

  // RV32F fast-op selector values matching magen_v_fp_fma.sv
  localparam logic [3:0] FMA_RV_NONE  = 4'd0;
  localparam logic [3:0] FMA_RV_SGNJ  = 4'd1;
  localparam logic [3:0] FMA_RV_SGNJN = 4'd2;
  localparam logic [3:0] FMA_RV_SGNJX = 4'd3;
  localparam logic [3:0] FMA_RV_CLASS = 4'd4;
  localparam logic [3:0] FMA_RV_FEQ   = 4'd5;
  localparam logic [3:0] FMA_RV_FLT   = 4'd6;
  localparam logic [3:0] FMA_RV_FLE   = 4'd7;
  localparam logic [3:0] FMA_RV_FMIN  = 4'd8;
  localparam logic [3:0] FMA_RV_FMAX  = 4'd9;

  generate
    if (FPU_EN) begin : gen_fpu
      // -------------------------------------------------------------------
      // Register File & CSR Signals
      // -------------------------------------------------------------------
      logic [31:0] rs1_data;
      logic [31:0] rs2_data;
      logic [31:0] rs3_data;
      logic [31:0] fcsr_raw;

      logic        rf_wa_en;
      logic [4:0]  rf_wa_addr;
      logic [31:0] rf_wa_data;

      logic        fcsr_csr_wr;
      logic [31:0] fcsr_csr_wdata;
      logic        flags_we_int;
      logic [5:0]  flags_int;

      always_comb begin
        fcsr_csr_wr    = 1'b0;
        fcsr_csr_wdata = 32'h0000_0000;
        if (fcsr_wr_en_i) begin
          case (fcsr_wr_addr_i)
            CSR_FFLAGS: begin
              fcsr_csr_wr    = 1'b1;
              fcsr_csr_wdata = {24'd0, fcsr_raw[7:5], fcsr_wr_wdata_i[4:0]};
            end
            CSR_FRM: begin
              fcsr_csr_wr    = 1'b1;
              fcsr_csr_wdata = {24'd0, fcsr_wr_wdata_i[2:0], fcsr_raw[4:0]};
            end
            CSR_FCSR: begin
              fcsr_csr_wr    = 1'b1;
              fcsr_csr_wdata = {24'd0, fcsr_wr_wdata_i[7:0]};
            end
            default: begin
              fcsr_csr_wr    = 1'b0;
              fcsr_csr_wdata = 32'h0000_0000;
            end
          endcase
        end
      end

      magen_v_fp_regfile #(
        .ECC_EN (ECC_EN)
      ) u_fp_rf (
        .clk              (clk),
        .rst              (rst),
        .ra_addr_i        (fp_rs1_addr_i),
        .ra_data_o        (rs1_data),
        .rb_addr_i        (fp_rs2_addr_i),
        .rb_data_o        (rs2_data),
        .rc_addr_i        (fp_rs3_addr_i),
        .rc_data_o        (rs3_data),
        .wa_en_i          (rf_wa_en),
        .wa_addr_i        (rf_wa_addr),
        .wa_data_i        (rf_wa_data),
        .fpscr_wr_i       (fcsr_csr_wr),
        .fpscr_wdata_i    (fcsr_csr_wdata),
        .fpscr_flags_we_i (flags_we_int),
        .fpscr_flags_i    (flags_int),
        .fpscr_o          (fcsr_raw),
        .ecc_sbe_o        (ecc_sbe_o),
        .ecc_dbe_o        (ecc_dbe_o)
      );

      assign fp_rs2_data_o = rs2_data;
      assign fcsr_o        = {24'd0, fcsr_raw[7:5], fcsr_raw[4:0]};

      // -------------------------------------------------------------------
      // Operation Classification & Rounding Mode Resolution
      // -------------------------------------------------------------------
      logic       op_uses_fma;
      logic       op_uses_ds;
      logic       op_uses_cvt;
      logic       op_is_mv_x_w;
      logic       op_is_mv_w_x;
      logic       op_is_int_rd;
      logic       op_is_fp_rd;
      logic       op_uses_rm;

      fpu_op_e    fma_op;
      logic [3:0] fma_rv_op;
      logic       ds_is_sqrt;
      fpu_op_e    cvt_op;
      logic       cvt_signed;
      logic [31:0] cvt_src;

      always_comb begin
        op_uses_fma  = 1'b0;
        op_uses_ds   = 1'b0;
        op_uses_cvt  = 1'b0;
        op_is_mv_x_w = 1'b0;
        op_is_mv_w_x = 1'b0;
        op_is_int_rd = 1'b0;
        op_is_fp_rd  = 1'b0;
        op_uses_rm   = 1'b0;

        fma_op       = FPU_NONE;
        fma_rv_op    = FMA_RV_NONE;
        ds_is_sqrt   = 1'b0;
        cvt_op       = FPU_NONE;
        cvt_signed   = 1'b0;
        cvt_src      = rs1_data;

        case (fp_op_i)
          RV_FP_OP_FMADD: begin
            op_uses_fma = 1'b1;
            op_is_fp_rd = 1'b1;
            op_uses_rm  = 1'b1;
            fma_op      = FPU_FMA;
          end
          RV_FP_OP_FMSUB: begin
            op_uses_fma = 1'b1;
            op_is_fp_rd = 1'b1;
            op_uses_rm  = 1'b1;
            fma_op      = FPU_FNMS;
          end
          RV_FP_OP_FNMSUB: begin
            op_uses_fma = 1'b1;
            op_is_fp_rd = 1'b1;
            op_uses_rm  = 1'b1;
            fma_op      = FPU_FMS;
          end
          RV_FP_OP_FNMADD: begin
            op_uses_fma = 1'b1;
            op_is_fp_rd = 1'b1;
            op_uses_rm  = 1'b1;
            fma_op      = FPU_FNMA;
          end
          RV_FP_OP_FADD: begin
            op_uses_fma = 1'b1;
            op_is_fp_rd = 1'b1;
            op_uses_rm  = 1'b1;
            fma_op      = FPU_ADD;
          end
          RV_FP_OP_FSUB: begin
            op_uses_fma = 1'b1;
            op_is_fp_rd = 1'b1;
            op_uses_rm  = 1'b1;
            fma_op      = FPU_SUB;
          end
          RV_FP_OP_FMUL: begin
            op_uses_fma = 1'b1;
            op_is_fp_rd = 1'b1;
            op_uses_rm  = 1'b1;
            fma_op      = FPU_MUL;
          end
          RV_FP_OP_FSGNJ: begin
            op_uses_fma = 1'b1;
            op_is_fp_rd = 1'b1;
            fma_rv_op   = FMA_RV_SGNJ;
          end
          RV_FP_OP_FSGNJN: begin
            op_uses_fma = 1'b1;
            op_is_fp_rd = 1'b1;
            fma_rv_op   = FMA_RV_SGNJN;
          end
          RV_FP_OP_FSGNJX: begin
            op_uses_fma = 1'b1;
            op_is_fp_rd = 1'b1;
            fma_rv_op   = FMA_RV_SGNJX;
          end
          RV_FP_OP_FMIN: begin
            op_uses_fma = 1'b1;
            op_is_fp_rd = 1'b1;
            fma_rv_op   = FMA_RV_FMIN;
          end
          RV_FP_OP_FMAX: begin
            op_uses_fma = 1'b1;
            op_is_fp_rd = 1'b1;
            fma_rv_op   = FMA_RV_FMAX;
          end
          RV_FP_OP_FEQ: begin
            op_uses_fma  = 1'b1;
            op_is_int_rd = 1'b1;
            fma_rv_op    = FMA_RV_FEQ;
          end
          RV_FP_OP_FLT: begin
            op_uses_fma  = 1'b1;
            op_is_int_rd = 1'b1;
            fma_rv_op    = FMA_RV_FLT;
          end
          RV_FP_OP_FLE: begin
            op_uses_fma  = 1'b1;
            op_is_int_rd = 1'b1;
            fma_rv_op    = FMA_RV_FLE;
          end
          RV_FP_OP_FCLASS: begin
            op_uses_fma  = 1'b1;
            op_is_int_rd = 1'b1;
            fma_rv_op    = FMA_RV_CLASS;
          end
          RV_FP_OP_FDIV: begin
            op_uses_ds  = 1'b1;
            op_is_fp_rd = 1'b1;
            op_uses_rm  = 1'b1;
            ds_is_sqrt  = 1'b0;
          end
          RV_FP_OP_FSQRT: begin
            op_uses_ds  = 1'b1;
            op_is_fp_rd = 1'b1;
            op_uses_rm  = 1'b1;
            ds_is_sqrt  = 1'b1;
          end
          RV_FP_OP_FCVT_W_S: begin
            op_uses_cvt  = 1'b1;
            op_is_int_rd = 1'b1;
            op_uses_rm   = 1'b1;
            cvt_op       = FPU_CVT_F2I;
            cvt_signed   = 1'b1;
            cvt_src      = rs1_data;
          end
          RV_FP_OP_FCVT_WU_S: begin
            op_uses_cvt  = 1'b1;
            op_is_int_rd = 1'b1;
            op_uses_rm   = 1'b1;
            cvt_op       = FPU_CVT_F2I;
            cvt_signed   = 1'b0;
            cvt_src      = rs1_data;
          end
          RV_FP_OP_FCVT_S_W: begin
            op_uses_cvt = 1'b1;
            op_is_fp_rd = 1'b1;
            op_uses_rm  = 1'b1;
            cvt_op      = FPU_CVT_I2F;
            cvt_signed  = 1'b1;
            cvt_src     = int_rs1_i;
          end
          RV_FP_OP_FCVT_S_WU: begin
            op_uses_cvt = 1'b1;
            op_is_fp_rd = 1'b1;
            op_uses_rm  = 1'b1;
            cvt_op      = FPU_CVT_I2F;
            cvt_signed  = 1'b0;
            cvt_src     = int_rs1_i;
          end
          RV_FP_OP_FMV_X_W: begin
            op_is_mv_x_w = 1'b1;
            op_is_int_rd = 1'b1;
          end
          RV_FP_OP_FMV_W_X: begin
            op_is_mv_w_x = 1'b1;
            op_is_fp_rd  = 1'b1;
          end
          default: begin
          end
        endcase
      end

      // RV32F rounding mode resolution: dynamic 3'b111 selects fcsr.frm
      logic [2:0] eff_rm;
      logic       rm_invalid;
      logic [1:0] unit_rmode;
      logic       unit_rmm;
      logic [2:0] cvt_rm;

      assign eff_rm     = (fp_rm_i == 3'b111) ? fcsr_raw[7:5] : fp_rm_i;
      assign rm_invalid = (eff_rm >= 3'd5);

      always_comb begin
        unit_rmode = 2'b00;
        unit_rmm   = 1'b0;
        cvt_rm     = 3'b000;
        case (eff_rm)
          3'b000: begin // RNE: ties to even
            unit_rmode = 2'b00;
            unit_rmm   = 1'b0;
            cvt_rm     = 3'b000;
          end
          3'b001: begin // RTZ: toward zero
            unit_rmode = 2'b11;
            unit_rmm   = 1'b0;
            cvt_rm     = 3'b011;
          end
          3'b010: begin // RDN: toward -Inf
            unit_rmode = 2'b10;
            unit_rmm   = 1'b0;
            cvt_rm     = 3'b010;
          end
          3'b011: begin // RUP: toward +Inf
            unit_rmode = 2'b01;
            unit_rmm   = 1'b0;
            cvt_rm     = 3'b001;
          end
          3'b100: begin // RMM: ties away from zero
            unit_rmode = 2'b00;
            unit_rmm   = 1'b1;
            cvt_rm     = 3'b100;
          end
          default: begin
            unit_rmode = 2'b00;
            unit_rmm   = 1'b0;
            cvt_rm     = 3'b000;
          end
        endcase
      end

      assign rm_illegal_o = fp_active_i && (!fp_flush_i) && op_uses_rm && rm_invalid;

      // -------------------------------------------------------------------
      // Single-Issue Launch / Completion Tracking
      // -------------------------------------------------------------------
      logic        op_multi;
      logic        op_valid;
      logic        op_pending_q;
      logic        sub_flush;
      logic        issue_pulse;

      logic        fma_start;
      logic        fma_busy;
      logic        fma_done;
      logic [31:0] fma_res;
      logic [5:0]  fma_flags;

      logic        ds_start;
      logic        ds_busy;
      logic        ds_done;
      logic [31:0] ds_res;
      logic [5:0]  ds_flags;

      logic        cvt_start;
      logic        cvt_done;
      logic [31:0] cvt_res;
      logic [5:0]  cvt_flags;

      logic        sub_done;
      logic [31:0] sub_res;
      logic [5:0]  sub_flags;

      assign op_multi    = op_uses_fma | op_uses_ds | op_uses_cvt;
      assign op_valid    = fp_active_i && (!fp_flush_i) && (!rm_illegal_o);
      assign sub_flush   = fp_flush_i || (!fp_active_i);
      assign issue_pulse = op_valid && op_multi && (!op_pending_q);

      assign fma_start = issue_pulse && op_uses_fma;
      assign ds_start  = issue_pulse && op_uses_ds;
      assign cvt_start = issue_pulse && op_uses_cvt;

      always_ff @(posedge clk) begin
        if (rst || sub_flush || rm_illegal_o) begin
          op_pending_q <= 1'b0;
        end else if (op_pending_q && sub_done) begin
          op_pending_q <= 1'b0;
        end else if (issue_pulse) begin
          op_pending_q <= 1'b1;
        end
      end

      // -------------------------------------------------------------------
      // Shared IEEE 754-2008 Binary32 Execution Units
      // -------------------------------------------------------------------
      magen_v_fp_fma u_fp_fma (
        .clk         (clk),
        .rst         (rst),
        .start_i     (fma_start),
        .flush_i     (sub_flush),
        .fpu_op_i    (fma_op),
        .rv_op_i     (fma_rv_op),
        .op_a_i      (rs1_data),
        .op_b_i      (rs2_data),
        .op_c_i      (rs3_data),
        .rmode_i     (unit_rmode),
        .rmode_rmm_i (unit_rmm),
        .busy_o      (fma_busy),
        .done_o      (fma_done),
        .res_o       (fma_res),
        .flags_o     (fma_flags)
      );

      magen_v_fp_div_sqrt u_fp_div_sqrt (
        .clk         (clk),
        .rst         (rst),
        .start_i     (ds_start),
        .flush_i     (sub_flush),
        .is_sqrt_i   (ds_is_sqrt),
        .op_a_i      (rs1_data),
        .op_b_i      (rs2_data),
        .rmode_i     (unit_rmode),
        .rmode_rmm_i (unit_rmm),
        .busy_o      (ds_busy),
        .done_o      (ds_done),
        .res_o       (ds_res),
        .flags_o     (ds_flags)
      );

      magen_v_fp_cvt u_fp_cvt (
        .clk            (clk),
        .rst            (rst),
        .start_i        (cvt_start),
        .flush_i        (sub_flush),
        .fpu_op_i       (cvt_op),
        .op_a_i         (cvt_src),
        .is_signed_i    (cvt_signed),
        .fpscr_rmode_i  (unit_rmode),
        .rmode_ovr_en_i (1'b1),
        .rmode_ovr_i    (cvt_rm),
        .done_o         (cvt_done),
        .res_o          (cvt_res),
        .flags_o        (cvt_flags)
      );

      // -------------------------------------------------------------------
      // Completion, Writeback & Dirty Pulse Muxing
      // -------------------------------------------------------------------
      always_comb begin
        sub_done  = 1'b0;
        sub_res   = 32'h0000_0000;
        sub_flags = 6'b000000;
        if (op_uses_fma) begin
          sub_done  = fma_done;
          sub_res   = fma_res;
          sub_flags = fma_flags;
        end else if (op_uses_ds) begin
          sub_done  = ds_done;
          sub_res   = ds_res;
          sub_flags = ds_flags;
        end else if (op_uses_cvt) begin
          sub_done  = cvt_done;
          sub_res   = cvt_res;
          sub_flags = cvt_flags;
        end
      end

      logic        mv_done;
      logic [31:0] res_mux;
      logic        fp_rd_we_int;

      assign mv_done = op_valid && (op_is_mv_x_w || op_is_mv_w_x);
      assign res_mux = op_is_mv_x_w ? rs1_data :
                       (op_is_mv_w_x ? int_rs1_i : sub_res);

      assign fp_busy_o    = op_valid && op_multi && (!sub_done);
      assign fp_done_o    = op_valid && (mv_done || (op_pending_q && sub_done));
      assign fp_int_we_o  = fp_done_o && op_is_int_rd;
      assign fp_int_res_o = fp_int_we_o ? res_mux : 32'h0000_0000;
      assign fp_rd_we_int = fp_done_o && op_is_fp_rd;
      assign fp_rd_we_o   = fp_rd_we_int;
      assign fp_rd_data_o = fp_rd_we_int ? res_mux : 32'h0000_0000;

      // Sticky exception flag updates (only from multi-cycle units completing)
      assign flags_we_int = op_valid && op_pending_q && sub_done && (|sub_flags[4:0]);
      assign flags_int    = flags_we_int ? sub_flags : 6'b000000;

      // Single write port into magen_v_fp_regfile (FLW has priority)
      always_comb begin
        if (fp_lsu_we_i) begin
          rf_wa_en   = 1'b1;
          rf_wa_addr = fp_lsu_waddr_i;
          rf_wa_data = fp_lsu_wdata_i;
        end else if (fp_rd_we_int) begin
          rf_wa_en   = 1'b1;
          rf_wa_addr = fp_rd_addr_i;
          rf_wa_data = res_mux;
        end else begin
          rf_wa_en   = 1'b0;
          rf_wa_addr = 5'd0;
          rf_wa_data = 32'h0000_0000;
        end
      end

      assign fp_dirty_o = rf_wa_en || fcsr_csr_wr || flags_we_int;

      logic _unused_fpu;
      assign _unused_fpu = &{1'b0, fcsr_raw[31:8], fma_busy, ds_busy, fcsr_wr_wdata_i[31:8]};
    end else begin : gen_no_fpu
      assign fp_rs2_data_o = 32'h0000_0000;
      assign fp_busy_o     = 1'b0;
      assign fp_done_o     = 1'b0;
      assign fp_int_we_o   = 1'b0;
      assign fp_int_res_o  = 32'h0000_0000;
      assign fp_rd_we_o    = 1'b0;
      assign fp_rd_data_o  = 32'h0000_0000;
      assign rm_illegal_o  = 1'b0;
      assign fcsr_o        = 32'h0000_0000;
      assign fp_dirty_o    = 1'b0;
      assign ecc_sbe_o     = 1'b0;
      assign ecc_dbe_o     = 1'b0;

      logic _unused_fpu_off;
      assign _unused_fpu_off = &{1'b0, clk, rst, fp_active_i, fp_op_i, fp_rm_i,
                                 fp_flush_i, fp_rs1_addr_i, fp_rs2_addr_i,
                                 fp_rs3_addr_i, fp_rd_addr_i, int_rs1_i,
                                 fp_lsu_we_i, fp_lsu_waddr_i, fp_lsu_wdata_i,
                                 fcsr_wr_en_i, fcsr_wr_addr_i, fcsr_wr_wdata_i};
    end
  endgenerate

endmodule
