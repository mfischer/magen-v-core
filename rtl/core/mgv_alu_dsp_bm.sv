// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Magen V Integer ALU, Branch Comparator, Optional Zba/Zbb/Zbc/Zbs Bitmanip
// Unit (BM_EN), Configurable RV32M Multiplier, and Shared Radix-4 Divider
// Wrapper (magen_v_div with RV_DIV_MODE=1):
//   - Full RV32I ALU operations + LUI/AUIPC
//   - Full RV32I branch comparisons + JAL/JALR taken indication
//   - Optional combinational Zba/Zbb/Zbc/Zbs bitmanip unit (BM_EN=1)
//   - FAST_MUL=1: 2-stage pipelined split 16x16 multiplier
//   - FAST_MUL=0: 16-cycle 0-DSP radix-4 shift-add multiplier
//   - RV32M DIV/DIVU/REM/REMU via shared rtl/common/magen_v_div.sv
//
// SV-2012 subset rules:
//   - Active-high synchronous reset on control FSM/counter only.
//   - No reset on wide pure-datapath payload FFs.
//   - No '/' or '%' operators, explicit default: in case statements.

module mgv_alu_dsp_bm #(
  parameter bit FAST_MUL = 1'b1,
  parameter bit BM_EN    = 1'b1
) (
  input  logic                    clk,
  input  logic                    rst,

  // Combinational RV32I ALU
  input  rv_isa_pkg::rv_alu_op_e  alu_op_i,
  input  logic [31:0]             op_a_i,
  input  logic [31:0]             op_b_i,
  output logic [31:0]             alu_res_o,

  // Combinational Branch Unit
  input  rv_isa_pkg::rv_br_op_e   br_op_i,
  input  logic [31:0]             rs1_i,
  input  logic [31:0]             rs2_i,
  output logic                    br_taken_o,

  // Combinational Zba / Zbb / Zbs Bitmanip Unit
  input  rv_isa_pkg::rv_bm_op_e   bm_op_i,
  output logic [31:0]             bm_res_o,

  // RV32M Multiplier
  input  logic                    mul_active_i,
  input  rv_isa_pkg::rv_mul_op_e  mul_op_i,
  input  logic                    mul_flush_i,
  output logic                    mul_busy_o,
  output logic                    mul_done_o,
  output logic [31:0]             mul_res_o,

  // RV32M Divider (wraps shared magen_v_div with RV_DIV_MODE=1)
  input  logic                    div_active_i,
  input  rv_isa_pkg::rv_div_op_e  div_op_i,
  input  logic                    div_flush_i,
  output logic                    div_busy_o,
  output logic                    div_done_o,
  output logic [31:0]             div_res_o
);

  import rv_isa_pkg::DIV_NONE;
  import rv_isa_pkg::DIV_SDIV;
  import rv_isa_pkg::DIV_UDIV;
  import rv_isa_pkg::div_op_e;
  import rv_isa_pkg::RV_ALU_ADD;
  import rv_isa_pkg::RV_ALU_AND;
  import rv_isa_pkg::RV_ALU_AUIPC;
  import rv_isa_pkg::RV_ALU_LUI;
  import rv_isa_pkg::RV_ALU_OR;
  import rv_isa_pkg::RV_ALU_SLL;
  import rv_isa_pkg::RV_ALU_SLT;
  import rv_isa_pkg::RV_ALU_SLTU;
  import rv_isa_pkg::RV_ALU_SRA;
  import rv_isa_pkg::RV_ALU_SRL;
  import rv_isa_pkg::RV_ALU_SUB;
  import rv_isa_pkg::RV_ALU_XOR;
  import rv_isa_pkg::RV_BM_ANDN;
  import rv_isa_pkg::RV_BM_BCLR;
  import rv_isa_pkg::RV_BM_BEXT;
  import rv_isa_pkg::RV_BM_BINV;
  import rv_isa_pkg::RV_BM_BSET;
  import rv_isa_pkg::RV_BM_CLMUL;
  import rv_isa_pkg::RV_BM_CLMULH;
  import rv_isa_pkg::RV_BM_CLMULR;
  import rv_isa_pkg::RV_BM_CLZ;
  import rv_isa_pkg::RV_BM_CPOP;
  import rv_isa_pkg::RV_BM_CTZ;
  import rv_isa_pkg::RV_BM_MAX;
  import rv_isa_pkg::RV_BM_MAXU;
  import rv_isa_pkg::RV_BM_MIN;
  import rv_isa_pkg::RV_BM_MINU;
  import rv_isa_pkg::RV_BM_ORC_B;
  import rv_isa_pkg::RV_BM_ORN;
  import rv_isa_pkg::RV_BM_REV8;
  import rv_isa_pkg::RV_BM_ROL;
  import rv_isa_pkg::RV_BM_ROR;
  import rv_isa_pkg::RV_BM_SEXT_B;
  import rv_isa_pkg::RV_BM_SEXT_H;
  import rv_isa_pkg::RV_BM_SH1ADD;
  import rv_isa_pkg::RV_BM_SH2ADD;
  import rv_isa_pkg::RV_BM_SH3ADD;
  import rv_isa_pkg::RV_BM_XNOR;
  import rv_isa_pkg::RV_BM_ZEXT_H;
  import rv_isa_pkg::RV_BR_EQ;
  import rv_isa_pkg::RV_BR_GE;
  import rv_isa_pkg::RV_BR_GEU;
  import rv_isa_pkg::RV_BR_JAL;
  import rv_isa_pkg::RV_BR_JALR;
  import rv_isa_pkg::RV_BR_LT;
  import rv_isa_pkg::RV_BR_LTU;
  import rv_isa_pkg::RV_BR_NE;
  import rv_isa_pkg::RV_DIV;
  import rv_isa_pkg::RV_DIVU;
  import rv_isa_pkg::RV_DIV_NONE;
  import rv_isa_pkg::RV_MUL;
  import rv_isa_pkg::RV_MULH;
  import rv_isa_pkg::RV_MULHSU;
  import rv_isa_pkg::RV_MULHU;
  import rv_isa_pkg::RV_MUL_NONE;
  import rv_isa_pkg::RV_REM;
  import rv_isa_pkg::RV_REMU;

  // -------------------------------------------------------------------------
  // Bitmanip Helper Functions
  // -------------------------------------------------------------------------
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

  function automatic logic [5:0] ctz32(input logic [31:0] v);
    logic [5:0] cnt;
    logic       seen_one;
    cnt      = 6'd0;
    seen_one = 1'b0;
    for (int i = 0; i < 32; i++) begin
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

  function automatic logic [5:0] cpop32(input logic [31:0] v);
    logic [5:0] cnt;
    cnt = 6'd0;
    for (int i = 0; i < 32; i++) begin
      cnt = cnt + {5'd0, v[i]};
    end
    return cnt;
  endfunction

  // -------------------------------------------------------------------------
  // Combinational RV32I ALU
  // -------------------------------------------------------------------------
  logic [4:0] shamt;
  assign shamt = op_b_i[4:0];

  always_comb begin
    alu_res_o = 32'h0000_0000;
    case (alu_op_i)
      RV_ALU_ADD,
      RV_ALU_AUIPC: alu_res_o = op_a_i + op_b_i;
      RV_ALU_SUB:   alu_res_o = op_a_i - op_b_i;
      RV_ALU_SLT:   alu_res_o = ($signed(op_a_i) < $signed(op_b_i)) ? 32'd1 : 32'd0;
      RV_ALU_SLTU:  alu_res_o = (op_a_i < op_b_i) ? 32'd1 : 32'd0;
      RV_ALU_XOR:   alu_res_o = op_a_i ^ op_b_i;
      RV_ALU_OR:    alu_res_o = op_a_i | op_b_i;
      RV_ALU_AND:   alu_res_o = op_a_i & op_b_i;
      RV_ALU_SLL:   alu_res_o = op_a_i << shamt;
      RV_ALU_SRL:   alu_res_o = op_a_i >> shamt;
      RV_ALU_SRA:   alu_res_o = $signed(op_a_i) >>> shamt;
      RV_ALU_LUI:   alu_res_o = op_b_i;
      default:      alu_res_o = 32'h0000_0000;
    endcase
  end

  // -------------------------------------------------------------------------
  // Combinational Branch Comparator
  // -------------------------------------------------------------------------
  always_comb begin
    br_taken_o = 1'b0;
    case (br_op_i)
      RV_BR_EQ:   br_taken_o = (rs1_i == rs2_i);
      RV_BR_NE:   br_taken_o = (rs1_i != rs2_i);
      RV_BR_LT:   br_taken_o = ($signed(rs1_i) < $signed(rs2_i));
      RV_BR_GE:   br_taken_o = ($signed(rs1_i) >= $signed(rs2_i));
      RV_BR_LTU:  br_taken_o = (rs1_i < rs2_i);
      RV_BR_GEU:  br_taken_o = (rs1_i >= rs2_i);
      RV_BR_JAL,
      RV_BR_JALR: br_taken_o = 1'b1;
      default:    br_taken_o = 1'b0;
    endcase
  end

  // -------------------------------------------------------------------------
  // Optional Combinational Zba / Zbb / Zbc / Zbs Bitmanip Unit
  // -------------------------------------------------------------------------
  generate
    if (BM_EN) begin : gen_bm
      function automatic logic [63:0] clmul64(
        input logic [31:0] a,
        input logic [31:0] b
      );
        logic [63:0] acc;
        acc = 64'd0;
        for (int i = 0; i < 32; i++) begin
          if (b[i]) begin
            acc = acc ^ ({32'd0, a} << i);
          end
        end
        return acc;
      endfunction

      logic [4:0]  rot_comp;
      logic [31:0] zbs_mask;
      logic [63:0] clmul_prod;

      assign rot_comp   = 5'd0 - shamt;
      assign zbs_mask   = 32'h0000_0001 << shamt;
      assign clmul_prod = clmul64(rs1_i, op_b_i);

      always_comb begin
        bm_res_o = 32'h0000_0000;
        case (bm_op_i)
          // Zba: Address generation
          RV_BM_SH1ADD: bm_res_o = (rs1_i << 1) + op_b_i;
          RV_BM_SH2ADD: bm_res_o = (rs1_i << 2) + op_b_i;
          RV_BM_SH3ADD: bm_res_o = (rs1_i << 3) + op_b_i;

          // Zbb: Logical with negate
          RV_BM_ANDN:   bm_res_o = rs1_i & (~op_b_i);
          RV_BM_ORN:    bm_res_o = rs1_i | (~op_b_i);
          RV_BM_XNOR:   bm_res_o = ~(rs1_i ^ op_b_i);

          // Zbb: Count leading/trailing zeros & population count
          RV_BM_CLZ:    bm_res_o = {26'd0, clz32(rs1_i)};
          RV_BM_CTZ:    bm_res_o = {26'd0, ctz32(rs1_i)};
          RV_BM_CPOP:   bm_res_o = {26'd0, cpop32(rs1_i)};

          // Zbb: Integer min/max
          RV_BM_MAX:    bm_res_o = ($signed(rs1_i) > $signed(op_b_i)) ? rs1_i : op_b_i;
          RV_BM_MAXU:   bm_res_o = (rs1_i > op_b_i) ? rs1_i : op_b_i;
          RV_BM_MIN:    bm_res_o = ($signed(rs1_i) < $signed(op_b_i)) ? rs1_i : op_b_i;
          RV_BM_MINU:   bm_res_o = (rs1_i < op_b_i) ? rs1_i : op_b_i;

          // Zbb: Sign/zero extension
          RV_BM_SEXT_B: bm_res_o = {{24{rs1_i[7]}}, rs1_i[7:0]};
          RV_BM_SEXT_H: bm_res_o = {{16{rs1_i[15]}}, rs1_i[15:0]};
          RV_BM_ZEXT_H: bm_res_o = {16'h0000, rs1_i[15:0]};

          // Zbb: Bitwise rotation
          RV_BM_ROL: begin
            bm_res_o = (shamt == 5'd0) ? rs1_i : ((rs1_i << shamt) | (rs1_i >> rot_comp));
          end
          RV_BM_ROR: begin
            bm_res_o = (shamt == 5'd0) ? rs1_i : ((rs1_i >> shamt) | (rs1_i << rot_comp));
          end

          // Zbb: Byte operations
          RV_BM_ORC_B: begin
            bm_res_o = {
              (|rs1_i[31:24]) ? 8'hFF : 8'h00,
              (|rs1_i[23:16]) ? 8'hFF : 8'h00,
              (|rs1_i[15:8])  ? 8'hFF : 8'h00,
              (|rs1_i[7:0])   ? 8'hFF : 8'h00
            };
          end
          RV_BM_REV8: begin
            bm_res_o = {rs1_i[7:0], rs1_i[15:8], rs1_i[23:16], rs1_i[31:24]};
          end

          // Zbs: Single-bit operations
          RV_BM_BCLR:   bm_res_o = rs1_i & (~zbs_mask);
          RV_BM_BEXT:   bm_res_o = {31'd0, rs1_i[shamt]};
          RV_BM_BINV:   bm_res_o = rs1_i ^ zbs_mask;
          RV_BM_BSET:   bm_res_o = rs1_i | zbs_mask;

          // Zbc: Carry-less multiplication
          RV_BM_CLMUL:  bm_res_o = clmul_prod[31:0];
          RV_BM_CLMULH: bm_res_o = clmul_prod[63:32];
          RV_BM_CLMULR: bm_res_o = clmul_prod[62:31];

          default:      bm_res_o = 32'h0000_0000;
        endcase
      end
    end else begin : gen_no_bm
      assign bm_res_o = 32'h0000_0000;

      logic _unused_no_bm;
      assign _unused_no_bm = &{1'b0, bm_op_i};
    end
  endgenerate

  // -------------------------------------------------------------------------
  // RV32M Multiplier (signed/unsigned operand decoding)
  // -------------------------------------------------------------------------
  logic        mul_a_signed;
  logic        mul_b_signed;
  logic        mul_want_hi;
  logic [31:0] mul_abs_a;
  logic [31:0] mul_abs_b;
  logic        mul_neg_res;

  assign mul_a_signed = (mul_op_i == RV_MULH) || (mul_op_i == RV_MULHSU);
  assign mul_b_signed = (mul_op_i == RV_MULH);
  assign mul_want_hi  = (mul_op_i == RV_MULH) || (mul_op_i == RV_MULHSU) ||
                        (mul_op_i == RV_MULHU);
  assign mul_abs_a    = (mul_a_signed && rs1_i[31]) ? (~rs1_i + 32'd1) : rs1_i;
  assign mul_abs_b    = (mul_b_signed && rs2_i[31]) ? (~rs2_i + 32'd1) : rs2_i;
  assign mul_neg_res  = (mul_a_signed && rs1_i[31]) ^ (mul_b_signed && rs2_i[31]);

  generate
    if (FAST_MUL) begin : gen_fast_mul
`ifdef RISCV_FORMAL_ALTOPS
      assign mul_busy_o = 1'b0;
      assign mul_done_o = mul_active_i && (mul_op_i != RV_MUL_NONE) && (!mul_flush_i);

      always_comb begin
        case (mul_op_i)
          RV_MUL:    mul_res_o = (rs1_i + rs2_i) ^ 32'h5876_063e;
          RV_MULH:   mul_res_o = (rs1_i + rs2_i) ^ 32'hf658_3fb7;
          RV_MULHSU: mul_res_o = (rs1_i - rs2_i) ^ 32'hecfb_e137;
          RV_MULHU:  mul_res_o = (rs1_i + rs2_i) ^ 32'h949c_e5e8;
          default:   mul_res_o = 32'h0000_0000;
        endcase
      end

      logic _unused_fast_mul;
      assign _unused_fast_mul = &{1'b0, clk, rst, mul_abs_a, mul_abs_b,
                                  mul_neg_res, mul_want_hi};
`else
      // 2-stage pipelined split 16x16 unsigned magnitude multiplier:
      //   Stage 1: computes and registers 16x16 partial products + sign/hi flags
      //            (no reset on wide partial-product FFs for timing closure).
      //   Stage 2: sums partial products, applies sign negation & hi/lo select,
      //            asserts mul_done_o.
      logic        mul_s1_valid_q;
      logic        mul_neg_q;
      logic        mul_hi_q;

      (* use_dsp = "yes" *) logic [31:0] pp_ll_q;
      (* use_dsp = "yes" *) logic [31:0] pp_lh_q;
      (* use_dsp = "yes" *) logic [31:0] pp_hl_q;
      (* use_dsp = "yes" *) logic [31:0] pp_hh_q;

      logic [15:0] a_lo;
      logic [15:0] a_hi;
      logic [15:0] b_lo;
      logic [15:0] b_hi;
      logic        mul_req;
      logic [63:0] prod_mag;
      logic [63:0] prod_signed;

      assign mul_req = mul_active_i && (mul_op_i != RV_MUL_NONE) && (!mul_flush_i);
      assign a_lo    = mul_abs_a[15:0];
      assign a_hi    = mul_abs_a[31:16];
      assign b_lo    = mul_abs_b[15:0];
      assign b_hi    = mul_abs_b[31:16];

      always_ff @(posedge clk) begin
        if (rst || mul_flush_i || (!mul_req)) begin
          mul_s1_valid_q <= 1'b0;
          mul_neg_q      <= 1'b0;
          mul_hi_q       <= 1'b0;
        end else if (mul_s1_valid_q) begin
          mul_s1_valid_q <= 1'b0;
        end else begin
          mul_s1_valid_q <= 1'b1;
          mul_neg_q      <= mul_neg_res;
          mul_hi_q       <= mul_want_hi;
        end
      end

      // Wide partial-product registers (unreset)
      always_ff @(posedge clk) begin
        if (mul_req && (!mul_s1_valid_q)) begin
          pp_ll_q <= {16'd0, a_lo} * {16'd0, b_lo};
          pp_lh_q <= {16'd0, a_lo} * {16'd0, b_hi};
          pp_hl_q <= {16'd0, a_hi} * {16'd0, b_lo};
          pp_hh_q <= {16'd0, a_hi} * {16'd0, b_hi};
        end
      end

      assign prod_mag    = {32'd0, pp_ll_q} + {16'd0, pp_lh_q, 16'd0} +
                           {16'd0, pp_hl_q, 16'd0} + {pp_hh_q, 32'd0};
      assign prod_signed = mul_neg_q ? (~prod_mag + 64'd1) : prod_mag;

      assign mul_busy_o = mul_req && (!mul_s1_valid_q);
      assign mul_done_o = mul_req && mul_s1_valid_q;
      assign mul_res_o  = mul_hi_q ? prod_signed[63:32] : prod_signed[31:0];

      logic _unused_fast_mul;
      assign _unused_fast_mul = &{1'b0, (mul_op_i == RV_MUL)};
`endif
    end else begin : gen_iter_mul
      // 16-cycle 0-DSP radix-4 unsigned magnitude shift-add multiplier
      typedef enum logic [1:0] {
        MUL_IDLE = 2'd0,
        MUL_RUN  = 2'd1,
        MUL_DONE = 2'd2
      } mul_state_e;

      mul_state_e  mstate_q;
      logic [4:0]  mstep_q;
      logic        mneg_q;
      logic        mhi_q;

      // Unreset wide datapath registers
      logic [31:0] ma_q;
      logic [33:0] ma3_q;
      logic [31:0] mb_q;
      logic [31:0] macc_hi_q;
      logic [31:0] macc_lo_q;

      logic [33:0] pp_sel;
      logic [34:0] sum_next;
      logic [63:0] prod_final;

      always_comb begin
        case (mb_q[1:0])
          2'd0:    pp_sel = 34'd0;
          2'd1:    pp_sel = {2'b00, ma_q};
          2'd2:    pp_sel = {1'b0, ma_q, 1'b0};
          2'd3:    pp_sel = ma3_q;
          default: pp_sel = 34'd0;
        endcase
        sum_next = {3'b000, macc_hi_q} + {1'b0, pp_sel};
      end

      always_ff @(posedge clk) begin
        if (rst) begin
          mstate_q <= MUL_IDLE;
          mstep_q  <= 5'd0;
          mneg_q   <= 1'b0;
          mhi_q    <= 1'b0;
        end else if (mul_flush_i || (!mul_active_i) || (mul_op_i == RV_MUL_NONE)) begin
          mstate_q <= MUL_IDLE;
          mstep_q  <= 5'd0;
        end else begin
          case (mstate_q)
            MUL_IDLE: begin
              mneg_q   <= mul_neg_res;
              mhi_q    <= mul_want_hi;
              mstep_q  <= 5'd16;
              mstate_q <= MUL_RUN;
            end
            MUL_RUN: begin
              if (mstep_q == 5'd1) begin
                mstep_q  <= 5'd0;
                mstate_q <= MUL_DONE;
              end else begin
                mstep_q <= mstep_q - 5'd1;
              end
            end
            MUL_DONE: begin
              mstate_q <= MUL_IDLE;
            end
            default: begin
              mstate_q <= MUL_IDLE;
            end
          endcase
        end
      end

      always_ff @(posedge clk) begin
        if (mul_active_i && (mul_op_i != RV_MUL_NONE) && (!mul_flush_i)) begin
          if (mstate_q == MUL_IDLE) begin
            ma_q      <= mul_abs_a;
            ma3_q     <= {1'b0, mul_abs_a, 1'b0} + {2'b00, mul_abs_a};
            mb_q      <= mul_abs_b;
            macc_hi_q <= 32'd0;
            macc_lo_q <= 32'd0;
          end else if (mstate_q == MUL_RUN) begin
            macc_hi_q <= sum_next[33:2];
            macc_lo_q <= {sum_next[1:0], macc_lo_q[31:2]};
            mb_q      <= {2'b00, mb_q[31:2]};
          end
        end
      end

      assign prod_final = mneg_q ? (~{macc_hi_q, macc_lo_q} + 64'd1) :
                                   {macc_hi_q, macc_lo_q};
      assign mul_busy_o = (mstate_q == MUL_RUN);
      assign mul_done_o = (mstate_q == MUL_DONE);
      assign mul_res_o  = mhi_q ? prod_final[63:32] : prod_final[31:0];

      logic _unused_iter_mul;
      assign _unused_iter_mul = &{1'b0, sum_next[34], (mul_op_i == RV_MUL)};
    end
  endgenerate

  // -------------------------------------------------------------------------
  // Shared RV32M Divider (magen_v_div)
  // -------------------------------------------------------------------------
`ifdef RISCV_FORMAL_ALTOPS
  // 2-cycle ALTOPS stub for bounded formal verification without unrolling
  // the iterative radix-4 divider.
  logic        div_altops_pend_q;
  logic [31:0] div_altops_res_q;
  logic [31:0] div_altops_comb;

  always_comb begin
    case (div_op_i)
      RV_DIV:  div_altops_comb = (rs1_i - rs2_i) ^ 32'h7f85_29ec;
      RV_DIVU: div_altops_comb = (rs1_i - rs2_i) ^ 32'h10e8_fd70;
      RV_REM:  div_altops_comb = (rs1_i - rs2_i) ^ 32'h8da6_8fa5;
      RV_REMU: div_altops_comb = (rs1_i - rs2_i) ^ 32'h3138_d0e1;
      default: div_altops_comb = 32'h0000_0000;
    endcase
  end

  always_ff @(posedge clk) begin
    if (rst || div_flush_i || (!div_active_i) || (div_op_i == RV_DIV_NONE)) begin
      div_altops_pend_q <= 1'b0;
    end else if (div_altops_pend_q) begin
      div_altops_pend_q <= 1'b0;
    end else begin
      div_altops_pend_q <= 1'b1;
    end
  end

  always_ff @(posedge clk) begin
    if (div_active_i && (!div_flush_i) && (!div_altops_pend_q) &&
        (div_op_i != RV_DIV_NONE)) begin
      div_altops_res_q <= div_altops_comb;
    end
  end

  assign div_done_o = div_altops_pend_q && div_active_i && (!div_flush_i) &&
                      (div_op_i != RV_DIV_NONE);
  assign div_busy_o = div_active_i && (!div_flush_i) && (div_op_i != RV_DIV_NONE) &&
                      (!div_altops_pend_q);
  assign div_res_o  = div_altops_res_q;
`else
  div_op_e     div_op_shared;
  logic        div_is_rem;
  logic [31:0] div_quot;
  logic [31:0] div_rem;

  always_comb begin
    div_op_shared = DIV_NONE;
    div_is_rem    = 1'b0;
    case (div_op_i)
      RV_DIV: begin
        div_op_shared = DIV_SDIV;
        div_is_rem    = 1'b0;
      end
      RV_DIVU: begin
        div_op_shared = DIV_UDIV;
        div_is_rem    = 1'b0;
      end
      RV_REM: begin
        div_op_shared = DIV_SDIV;
        div_is_rem    = 1'b1;
      end
      RV_REMU: begin
        div_op_shared = DIV_UDIV;
        div_is_rem    = 1'b1;
      end
      default: begin
        div_op_shared = DIV_NONE;
        div_is_rem    = 1'b0;
      end
    endcase
  end

  magen_v_div u_div (
    .clk          (clk),
    .rst          (rst),
    .div_active_i (div_active_i),
    .div_op_i     (div_op_shared),
    .dividend_i   (rs1_i),
    .divisor_i    (rs2_i),
    .flush_i      (div_flush_i),
    .busy_o       (div_busy_o),
    .done_o       (div_done_o),
    .quotient_o   (div_quot),
    .remainder_o  (div_rem)
  );

  assign div_res_o = div_is_rem ? div_rem : div_quot;
`endif

endmodule
