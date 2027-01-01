// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Magen V Combinational Instruction Decoder:
//   - Full RV32I + RV32M + Zca (quadrants 0/1/2 decompressed to RV32I)
//   - RV32F + Zcf (when FPU_EN=1): FLW/FSW, C.FLW/C.FSW/C.FLWSP/C.FSWSP,
//     FMADD/FMSUB/FNMSUB/FNMADD.S, FADD/FSUB/FMUL/FDIV/FSQRT.S,
//     FSGNJ/FSGNJN/FSGNJX.S, FMIN/FMAX.S, FCVT.{W,WU}.S, FMV.X.W,
//     FEQ/FLT/FLE.S, FCLASS.S, FCVT.S.{W,WU}, FMV.W.X
//   - Optional B (Zba / Zbb / Zbc / Zbs) bit manipulation (BM_EN=1)
//   - Optional Zcb (16-bit byte/halfword/ext/not/mul, ZCB_EN=1)
//   - Optional Zcmp (cm.push/pop/popret/popretz/mvsa01/mva01s, ZCMP_EN=1)
//   - Zicsr + Zicntr + Zifencei + SYSTEM (ECALL/EBREAK/MRET/DRET/WFI/FENCE*)
//   - Zicfilp (LPAD) and Zicfiss (SSPUSH/SSPOPCHK/SSRDP/SSAMOSWAP.W/C.SS*)
//     plus Zimop / Zcmop MOP NOP handling (when CFI_EN=1)
//
// SV-2012 subset rules:
//   - Purely combinational, explicit defaults at top of always_comb, default:
//     in every case, zero latches, explicit enum widths, no wildcard imports.

module mgv_decode #(
  parameter bit BM_EN        = 1'b1,
  parameter bit FPU_EN       = 1'b1,
  parameter bit CFI_EN       = 1'b1,
  parameter bit ZCB_EN       = 1'b1,
  parameter bit ZCMP_EN      = 1'b1,
  parameter bit USER_MODE_EN = 1'b1
) (
  input  logic [31:0]            ex_insn_i,
  input  logic                   ex_is_rvc_i,
  input  logic                   lpe_active_i,
  input  logic                   sse_active_i,

  output logic [4:0]             rs1_addr_o,
  output logic [4:0]             rs2_addr_o,
  output logic [4:0]             rs3_addr_o,
  output logic [4:0]             rd_addr_o,
  output logic                   uses_rs1_o,
  output logic                   uses_rs2_o,
  output logic                   rd_wen_o,
  output logic                   is_fp_rs1_o,
  output logic                   is_fp_rs2_o,
  output logic                   is_fp_rs3_o,
  output logic                   is_fp_rd_o,

  output rv_isa_pkg::rv_alu_op_e alu_op_o,
  output logic                   alu_src_a_pc_o,
  output logic                   alu_src_b_imm_o,
  output rv_isa_pkg::rv_br_op_e  br_op_o,
  output rv_isa_pkg::rv_mul_op_e mul_op_o,
  output rv_isa_pkg::rv_div_op_e div_op_o,
  output rv_isa_pkg::rv_lsu_op_e lsu_op_o,
  output rv_isa_pkg::rv_csr_op_e csr_op_o,
  output logic                   csr_use_imm_o,
  output logic [11:0]            csr_addr_o,
  output rv_isa_pkg::rv_sys_op_e sys_op_o,
  output rv_isa_pkg::rv_bm_op_e  bm_op_o,
  output rv_isa_pkg::rv_fp_op_e  fp_op_o,
  output logic [2:0]             fp_rm_o,
  output rv_isa_pkg::rv_cfi_op_e  cfi_op_o,
  output logic [19:0]             lpad_imm20_o,
  output rv_isa_pkg::rv_zcmp_op_e zcmp_op_o,
  output logic [3:0]              zcmp_rlist_o,
  output logic [1:0]              zcmp_spimm_o,
  output logic [2:0]              zcmp_r1s_o,
  output logic [2:0]              zcmp_r2s_o,
  output logic [31:0]             imm_o,
  output logic                    illegal_o
);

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
  import rv_isa_pkg::RV_BM_NONE;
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
  import rv_isa_pkg::RV_BR_NONE;
  import rv_isa_pkg::RV_CFI_LPAD;
  import rv_isa_pkg::RV_CFI_MOP_NOP;
  import rv_isa_pkg::RV_CFI_NONE;
  import rv_isa_pkg::RV_CFI_SSAMOSWAP;
  import rv_isa_pkg::RV_CFI_SSPOPCHK;
  import rv_isa_pkg::RV_CFI_SSPUSH;
  import rv_isa_pkg::RV_CFI_SSRD;
  import rv_isa_pkg::RV_CSR_NONE;
  import rv_isa_pkg::RV_CSR_RC;
  import rv_isa_pkg::RV_CSR_RS;
  import rv_isa_pkg::RV_CSR_RW;
  import rv_isa_pkg::RV_DIV;
  import rv_isa_pkg::RV_DIVU;
  import rv_isa_pkg::RV_DIV_NONE;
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
  import rv_isa_pkg::RV_FP_OP_FLW;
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
  import rv_isa_pkg::RV_FP_OP_FSW;
  import rv_isa_pkg::RV_FP_OP_NONE;
  import rv_isa_pkg::RV_LSU_LB;
  import rv_isa_pkg::RV_LSU_LBU;
  import rv_isa_pkg::RV_LSU_LH;
  import rv_isa_pkg::RV_LSU_LHU;
  import rv_isa_pkg::RV_LSU_LW;
  import rv_isa_pkg::RV_LSU_NONE;
  import rv_isa_pkg::RV_LSU_SB;
  import rv_isa_pkg::RV_LSU_SH;
  import rv_isa_pkg::RV_LSU_SW;
  import rv_isa_pkg::RV_MUL;
  import rv_isa_pkg::RV_MULH;
  import rv_isa_pkg::RV_MULHSU;
  import rv_isa_pkg::RV_MULHU;
  import rv_isa_pkg::RV_MUL_NONE;
  import rv_isa_pkg::RV_REM;
  import rv_isa_pkg::RV_REMU;
  import rv_isa_pkg::RV_SYS_DRET;
  import rv_isa_pkg::RV_SYS_EBREAK;
  import rv_isa_pkg::RV_SYS_ECALL;
  import rv_isa_pkg::RV_SYS_FENCE;
  import rv_isa_pkg::RV_SYS_FENCE_I;
  import rv_isa_pkg::RV_SYS_MRET;
  import rv_isa_pkg::RV_SYS_NONE;
  import rv_isa_pkg::RV_SYS_WFI;
  import rv_isa_pkg::RV_ZCMP_MVA01S;
  import rv_isa_pkg::RV_ZCMP_MVSA01;
  import rv_isa_pkg::RV_ZCMP_NONE;
  import rv_isa_pkg::RV_ZCMP_POP;
  import rv_isa_pkg::RV_ZCMP_POPRET;
  import rv_isa_pkg::RV_ZCMP_POPRETZ;
  import rv_isa_pkg::RV_ZCMP_PUSH;
  import rv_isa_pkg::rv_zcmp_op_e;

  // -------------------------------------------------------------------------
  // Zcmp Saved-Register Helpers (s0=x8, s1=x9, s2..s7=x18..x23, s8..s11=x24..x27)
  // -------------------------------------------------------------------------
  function automatic logic [4:0] sreg_map(input logic [2:0] r);
    case (r)
      3'd0:    return 5'd8;
      3'd1:    return 5'd9;
      3'd2:    return 5'd18;
      3'd3:    return 5'd19;
      3'd4:    return 5'd20;
      3'd5:    return 5'd21;
      3'd6:    return 5'd22;
      default: return 5'd23;
    endcase
  endfunction

  function automatic logic [4:0] zcmp_first_reg(input logic [3:0] rlist);
    case (rlist)
      4'd4:    return 5'd1;
      4'd5:    return 5'd8;
      4'd6:    return 5'd9;
      4'd7:    return 5'd18;
      4'd8:    return 5'd19;
      4'd9:    return 5'd20;
      4'd10:   return 5'd21;
      4'd11:   return 5'd22;
      4'd12:   return 5'd23;
      4'd13:   return 5'd24;
      4'd14:   return 5'd25;
      default: return 5'd27;
    endcase
  endfunction

  // -------------------------------------------------------------------------
  // Compressed (16-bit) -> 32-bit Decompressor (Zca + Zcf + Zcb + Zcmp + Zcmop)
  // -------------------------------------------------------------------------
  logic [15:0]  c_insn;
  logic [31:0]  decomp_insn;
  logic         rvc_illegal;
  logic         rvc_is_cmop;
  rv_zcmp_op_e  rvc_zcmp_op;
  logic [3:0]   rvc_zcmp_rlist;
  logic [1:0]   rvc_zcmp_spimm;
  logic [2:0]   rvc_zcmp_r1s;
  logic [2:0]   rvc_zcmp_r2s;

  assign c_insn = ex_insn_i[15:0];

  always_comb begin
    logic [4:0]  c_rd;
    logic [4:0]  c_rs2;
    logic [4:0]  c_rd_p;
    logic [4:0]  c_rs1_p;
    logic [4:0]  c_rs2_p;
    logic [11:0] imm_ci;
    logic [19:0] imm_cj;
    logic [11:0] imm_cb;
    logic [11:0] imm_cls;

    c_rd           = c_insn[11:7];
    c_rs2          = c_insn[6:2];
    c_rd_p         = {2'b01, c_insn[4:2]};
    c_rs1_p        = {2'b01, c_insn[9:7]};
    c_rs2_p        = {2'b01, c_insn[4:2]};
    imm_ci         = 12'd0;
    imm_cj         = 20'd0;
    imm_cb         = 12'd0;
    imm_cls        = 12'd0;
    decomp_insn    = 32'h0000_0000;
    rvc_illegal    = 1'b0;
    rvc_is_cmop    = 1'b0;
    rvc_zcmp_op    = RV_ZCMP_NONE;
    rvc_zcmp_rlist = c_insn[7:4];
    rvc_zcmp_spimm = c_insn[3:2];
    rvc_zcmp_r1s   = c_insn[9:7];
    rvc_zcmp_r2s   = c_insn[4:2];

    case (c_insn[1:0])
      // Quadrant 0
      2'b00: begin
        case (c_insn[15:13])
          3'b000: begin // C.ADDI4SPN
            imm_ci = {2'b00, c_insn[10:7], c_insn[12:11], c_insn[5], c_insn[6], 2'b00};
            if (imm_ci == 12'd0) begin
              rvc_illegal = 1'b1;
            end else begin
              decomp_insn = {imm_ci, 5'd2, 3'b000, c_rd_p, 7'b0010011};
            end
          end
          3'b010: begin // C.LW
            imm_cls     = {5'd0, c_insn[5], c_insn[12:10], c_insn[6], 2'b00};
            decomp_insn = {imm_cls, c_rs1_p, 3'b010, c_rd_p, 7'b0000011};
          end
          3'b011: begin // C.FLW (Zcf)
            if (FPU_EN) begin
              imm_cls     = {5'd0, c_insn[5], c_insn[12:10], c_insn[6], 2'b00};
              decomp_insn = {imm_cls, c_rs1_p, 3'b010, c_rd_p, 7'b0000111};
            end else begin
              rvc_illegal = 1'b1;
            end
          end
          3'b100: begin // Zcb byte/halfword loads and stores
            if (ZCB_EN) begin
              case (c_insn[12:10])
                3'b000: begin // C.LBU
                  imm_cls     = {10'd0, c_insn[5], c_insn[6]};
                  decomp_insn = {imm_cls, c_rs1_p, 3'b100, c_rd_p, 7'b0000011};
                end
                3'b001: begin // C.LHU (bit 6 = 0) / C.LH (bit 6 = 1)
                  imm_cls = {10'd0, c_insn[5], 1'b0};
                  if (c_insn[6]) begin
                    decomp_insn = {imm_cls, c_rs1_p, 3'b001, c_rd_p, 7'b0000011};
                  end else begin
                    decomp_insn = {imm_cls, c_rs1_p, 3'b101, c_rd_p, 7'b0000011};
                  end
                end
                3'b010: begin // C.SB
                  decomp_insn = {
                    7'd0, c_rs2_p, c_rs1_p, 3'b000, 3'd0, c_insn[5], c_insn[6], 7'b0100011
                  };
                end
                3'b011: begin // C.SH (bit 6 = 0)
                  if (!c_insn[6]) begin
                    decomp_insn = {
                      7'd0, c_rs2_p, c_rs1_p, 3'b001, 3'd0, c_insn[5], 1'b0, 7'b0100011
                    };
                  end else begin
                    rvc_illegal = 1'b1;
                  end
                end
                default: begin
                  rvc_illegal = 1'b1;
                end
              endcase
            end else begin
              rvc_illegal = 1'b1;
            end
          end
          3'b110: begin // C.SW
            imm_cls     = {5'd0, c_insn[5], c_insn[12:10], c_insn[6], 2'b00};
            decomp_insn = {imm_cls[11:5], c_rs2_p, c_rs1_p, 3'b010, imm_cls[4:0], 7'b0100011};
          end
          3'b111: begin // C.FSW (Zcf)
            if (FPU_EN) begin
              imm_cls     = {5'd0, c_insn[5], c_insn[12:10], c_insn[6], 2'b00};
              decomp_insn = {imm_cls[11:5], c_rs2_p, c_rs1_p, 3'b010, imm_cls[4:0], 7'b0100111};
            end else begin
              rvc_illegal = 1'b1;
            end
          end
          default: begin
            rvc_illegal = 1'b1;
          end
        endcase
      end

      // Quadrant 1
      2'b01: begin
        case (c_insn[15:13])
          3'b000: begin // C.NOP / C.ADDI
            imm_ci      = {{7{c_insn[12]}}, c_insn[6:2]};
            decomp_insn = {imm_ci, c_rd, 3'b000, c_rd, 7'b0010011};
          end
          3'b001: begin // C.JAL (RV32) -> JAL x1, imm
            imm_cj = {
              {10{c_insn[12]}}, c_insn[8], c_insn[10:9], c_insn[6], c_insn[7],
              c_insn[2], c_insn[11], c_insn[5:3]
            };
            decomp_insn = {imm_cj[19], imm_cj[9:0], imm_cj[10], imm_cj[18:11], 5'd1, 7'b1101111};
          end
          3'b010: begin // C.LI -> ADDI rd, x0, imm
            imm_ci      = {{7{c_insn[12]}}, c_insn[6:2]};
            decomp_insn = {imm_ci, 5'd0, 3'b000, c_rd, 7'b0010011};
          end
          3'b011: begin // C.ADDI16SP / C.LUI / Zcmop (C.SSPUSH, C.SSPOPCHK)
            if (CFI_EN && (c_insn[12] == 1'b0) && (c_insn[11] == 1'b0) &&
                (c_insn[7] == 1'b1) && (c_insn[6:2] == 5'd0)) begin
              // Zcmop encoding: 0b01100 @ mop[2:0] @ 0b100000 @ 0b01
              if ((c_insn[10:8] == 3'b000) && sse_active_i) begin
                // C.SSPUSH -> SSPUSH ra
                decomp_insn = 32'hCE10_4073;
              end else if ((c_insn[10:8] == 3'b010) && sse_active_i) begin
                // C.SSPOPCHK -> SSPOPCHK t0
                decomp_insn = 32'hCDC2_C073;
              end else begin
                rvc_is_cmop = 1'b1;
              end
            end else if (c_rd == 5'd2) begin
              if ({c_insn[12], c_insn[6:2]} == 6'd0) begin
                rvc_illegal = 1'b1;
              end else begin
                imm_ci = {
                  {3{c_insn[12]}}, c_insn[4:3], c_insn[5], c_insn[2], c_insn[6], 4'b0000
                };
                decomp_insn = {imm_ci, 5'd2, 3'b000, 5'd2, 7'b0010011};
              end
            end else begin
              if ({c_insn[12], c_insn[6:2]} == 6'd0) begin
                rvc_illegal = 1'b1;
              end else begin
                decomp_insn = {{15{c_insn[12]}}, c_insn[6:2], c_rd, 7'b0110111};
              end
            end
          end
          3'b100: begin
            case (c_insn[11:10])
              2'b00: begin // C.SRLI
                if (c_insn[12]) begin
                  rvc_illegal = 1'b1;
                end else begin
                  decomp_insn = {7'b0000000, c_insn[6:2], c_rs1_p, 3'b101, c_rs1_p, 7'b0010011};
                end
              end
              2'b01: begin // C.SRAI
                if (c_insn[12]) begin
                  rvc_illegal = 1'b1;
                end else begin
                  decomp_insn = {7'b0100000, c_insn[6:2], c_rs1_p, 3'b101, c_rs1_p, 7'b0010011};
                end
              end
              2'b10: begin // C.ANDI
                imm_ci      = {{7{c_insn[12]}}, c_insn[6:2]};
                decomp_insn = {imm_ci, c_rs1_p, 3'b111, c_rs1_p, 7'b0010011};
              end
              2'b11: begin
                if (c_insn[12]) begin
                  if (ZCB_EN) begin
                    case (c_insn[6:5])
                      2'b10: begin // C.MUL
                        decomp_insn = {
                          7'b0000001, c_rs2_p, c_rs1_p, 3'b000, c_rs1_p, 7'b0110011
                        };
                      end
                      2'b11: begin
                        case (c_insn[4:2])
                          3'b000: begin // C.ZEXT.B -> ANDI rd, rd, 0xFF
                            decomp_insn = {12'h0FF, c_rs1_p, 3'b111, c_rs1_p, 7'b0010011};
                          end
                          3'b001: begin // C.SEXT.B (requires Zbb / BM_EN)
                            if (BM_EN) begin
                              decomp_insn = {
                                7'b0110000, 5'b00100, c_rs1_p, 3'b001, c_rs1_p, 7'b0010011
                              };
                            end else begin
                              rvc_illegal = 1'b1;
                            end
                          end
                          3'b010: begin // C.ZEXT.H (requires Zbb / BM_EN)
                            if (BM_EN) begin
                              decomp_insn = {
                                7'b0000100, 5'b00000, c_rs1_p, 3'b100, c_rs1_p, 7'b0110011
                              };
                            end else begin
                              rvc_illegal = 1'b1;
                            end
                          end
                          3'b011: begin // C.SEXT.H (requires Zbb / BM_EN)
                            if (BM_EN) begin
                              decomp_insn = {
                                7'b0110000, 5'b00101, c_rs1_p, 3'b001, c_rs1_p, 7'b0010011
                              };
                            end else begin
                              rvc_illegal = 1'b1;
                            end
                          end
                          3'b101: begin // C.NOT -> XORI rd, rd, -1
                            decomp_insn = {12'hFFF, c_rs1_p, 3'b100, c_rs1_p, 7'b0010011};
                          end
                          default: rvc_illegal = 1'b1;
                        endcase
                      end
                      default: rvc_illegal = 1'b1;
                    endcase
                  end else begin
                    rvc_illegal = 1'b1;
                  end
                end else begin
                  case (c_insn[6:5])
                    2'b00: begin // C.SUB
                      decomp_insn = {7'b0100000, c_rs2_p, c_rs1_p, 3'b000, c_rs1_p, 7'b0110011};
                    end
                    2'b01: begin // C.XOR
                      decomp_insn = {7'b0000000, c_rs2_p, c_rs1_p, 3'b100, c_rs1_p, 7'b0110011};
                    end
                    2'b10: begin // C.OR
                      decomp_insn = {7'b0000000, c_rs2_p, c_rs1_p, 3'b110, c_rs1_p, 7'b0110011};
                    end
                    2'b11: begin // C.AND
                      decomp_insn = {7'b0000000, c_rs2_p, c_rs1_p, 3'b111, c_rs1_p, 7'b0110011};
                    end
                    default: rvc_illegal = 1'b1;
                  endcase
                end
              end
              default: rvc_illegal = 1'b1;
            endcase
          end
          3'b101: begin // C.J -> JAL x0, imm
            imm_cj = {
              {10{c_insn[12]}}, c_insn[8], c_insn[10:9], c_insn[6], c_insn[7],
              c_insn[2], c_insn[11], c_insn[5:3]
            };
            decomp_insn = {imm_cj[19], imm_cj[9:0], imm_cj[10], imm_cj[18:11], 5'd0, 7'b1101111};
          end
          3'b110: begin // C.BEQZ -> BEQ rs1', x0, imm
            imm_cb = {
              {5{c_insn[12]}}, c_insn[6:5], c_insn[2], c_insn[11:10], c_insn[4:3]
            };
            decomp_insn = {
              imm_cb[11], imm_cb[9:4], 5'd0, c_rs1_p, 3'b000, imm_cb[3:0], imm_cb[10], 7'b1100011
            };
          end
          3'b111: begin // C.BNEZ -> BNE rs1', x0, imm
            imm_cb = {
              {5{c_insn[12]}}, c_insn[6:5], c_insn[2], c_insn[11:10], c_insn[4:3]
            };
            decomp_insn = {
              imm_cb[11], imm_cb[9:4], 5'd0, c_rs1_p, 3'b001, imm_cb[3:0], imm_cb[10], 7'b1100011
            };
          end
          default: begin
            rvc_illegal = 1'b1;
          end
        endcase
      end

      // Quadrant 2
      2'b10: begin
        case (c_insn[15:13])
          3'b000: begin // C.SLLI
            if (c_insn[12]) begin
              rvc_illegal = 1'b1;
            end else begin
              decomp_insn = {7'b0000000, c_insn[6:2], c_rd, 3'b001, c_rd, 7'b0010011};
            end
          end
          3'b010: begin // C.LWSP
            if (c_rd == 5'd0) begin
              rvc_illegal = 1'b1;
            end else begin
              imm_cls     = {4'd0, c_insn[3:2], c_insn[12], c_insn[6:4], 2'b00};
              decomp_insn = {imm_cls, 5'd2, 3'b010, c_rd, 7'b0000011};
            end
          end
          3'b011: begin // C.FLWSP (Zcf; rd=f0 is legal)
            if (FPU_EN) begin
              imm_cls     = {4'd0, c_insn[3:2], c_insn[12], c_insn[6:4], 2'b00};
              decomp_insn = {imm_cls, 5'd2, 3'b010, c_rd, 7'b0000111};
            end else begin
              rvc_illegal = 1'b1;
            end
          end
          3'b100: begin
            if (!c_insn[12]) begin
              if (c_rs2 == 5'd0) begin
                if (c_rd == 5'd0) begin
                  rvc_illegal = 1'b1;
                end else begin // C.JR -> JALR x0, 0(rs1)
                  decomp_insn = {12'd0, c_rd, 3'b000, 5'd0, 7'b1100111};
                end
              end else begin // C.MV -> ADD rd, x0, rs2
                decomp_insn = {7'b0000000, c_rs2, 5'd0, 3'b000, c_rd, 7'b0110011};
              end
            end else begin
              if (c_rs2 == 5'd0) begin
                if (c_rd == 5'd0) begin // C.EBREAK
                  decomp_insn = 32'h0010_0073;
                end else begin // C.JALR -> JALR x1, 0(rs1)
                  decomp_insn = {12'd0, c_rd, 3'b000, 5'd1, 7'b1100111};
                end
              end else begin // C.ADD -> ADD rd, rd, rs2
                decomp_insn = {7'b0000000, c_rs2, c_rd, 3'b000, c_rd, 7'b0110011};
              end
            end
          end
          3'b101: begin // Zcmp (CM.PUSH / CM.POP / CM.POPRET* / CM.MVSA01 / CM.MVA01S)
            if (ZCMP_EN) begin
              if (c_insn[12:10] == 3'b011) begin
                case (c_insn[6:5])
                  2'b01: begin // CM.MVSA01 (illegal if r1s' == r2s')
                    if (c_insn[9:7] == c_insn[4:2]) begin
                      rvc_illegal = 1'b1;
                    end else begin
                      rvc_zcmp_op = RV_ZCMP_MVSA01;
                    end
                  end
                  2'b11: begin // CM.MVA01S (r1s' == r2s' is legal)
                    rvc_zcmp_op = RV_ZCMP_MVA01S;
                  end
                  default: rvc_illegal = 1'b1;
                endcase
              end else if ((c_insn[12:10] == 3'b110) || (c_insn[12:10] == 3'b111)) begin
                if (c_insn[7:4] < 4'd4) begin
                  rvc_illegal = 1'b1;
                end else begin
                  case (c_insn[15:8])
                    8'hB8:   rvc_zcmp_op = RV_ZCMP_PUSH;
                    8'hBA:   rvc_zcmp_op = RV_ZCMP_POP;
                    8'hBC:   rvc_zcmp_op = RV_ZCMP_POPRETZ;
                    8'hBE:   rvc_zcmp_op = RV_ZCMP_POPRET;
                    default: rvc_illegal = 1'b1;
                  endcase
                end
              end else begin
                rvc_illegal = 1'b1;
              end
            end else begin
              rvc_illegal = 1'b1;
            end
          end
          3'b110: begin // C.SWSP
            imm_cls     = {4'd0, c_insn[8:7], c_insn[12:9], 2'b00};
            decomp_insn = {imm_cls[11:5], c_rs2, 5'd2, 3'b010, imm_cls[4:0], 7'b0100011};
          end
          3'b111: begin // C.FSWSP (Zcf)
            if (FPU_EN) begin
              imm_cls     = {4'd0, c_insn[8:7], c_insn[12:9], 2'b00};
              decomp_insn = {imm_cls[11:5], c_rs2, 5'd2, 3'b010, imm_cls[4:0], 7'b0100111};
            end else begin
              rvc_illegal = 1'b1;
            end
          end
          default: begin
            rvc_illegal = 1'b1;
          end
        endcase
      end

      default: begin
        rvc_illegal = 1'b1;
      end
    endcase
  end

  // -------------------------------------------------------------------------
  // Unified 32-bit Decoder
  // -------------------------------------------------------------------------
  logic [31:0] insn;
  logic [6:0]  opcode;
  logic [2:0]  funct3;
  logic [6:0]  funct7;
  logic [4:0]  rs1;
  logic [4:0]  rs2;
  logic [4:0]  rs3;
  logic [4:0]  rd;
  logic        fp_rm_valid;

  assign insn        = ex_is_rvc_i ? decomp_insn : ex_insn_i;
  assign opcode      = insn[6:0];
  assign funct3      = insn[14:12];
  assign funct7      = insn[31:25];
  assign rs1         = insn[19:15];
  assign rs2         = insn[24:20];
  assign rs3         = insn[31:27];
  assign rd          = insn[11:7];
  assign fp_rm_valid = (funct3 != 3'b101) && (funct3 != 3'b110);

  logic [31:0] imm_i;
  logic [31:0] imm_s;
  logic [31:0] imm_b;
  logic [31:0] imm_u;
  logic [31:0] imm_j;

  assign imm_i = {{20{insn[31]}}, insn[31:20]};
  assign imm_s = {{20{insn[31]}}, insn[31:25], insn[11:7]};
  assign imm_b = {{19{insn[31]}}, insn[31], insn[7], insn[30:25], insn[11:8], 1'b0};
  assign imm_u = {insn[31:12], 12'h000};
  assign imm_j = {{11{insn[31]}}, insn[31], insn[19:12], insn[20], insn[30:21], 1'b0};

  always_comb begin
    rs1_addr_o      = rs1;
    rs2_addr_o      = rs2;
    rs3_addr_o      = rs3;
    rd_addr_o       = rd;
    uses_rs1_o      = 1'b0;
    uses_rs2_o      = 1'b0;
    rd_wen_o        = 1'b0;
    is_fp_rs1_o     = 1'b0;
    is_fp_rs2_o     = 1'b0;
    is_fp_rs3_o     = 1'b0;
    is_fp_rd_o      = 1'b0;
    alu_op_o        = RV_ALU_ADD;
    alu_src_a_pc_o  = 1'b0;
    alu_src_b_imm_o = 1'b0;
    br_op_o         = RV_BR_NONE;
    mul_op_o        = RV_MUL_NONE;
    div_op_o        = RV_DIV_NONE;
    lsu_op_o        = RV_LSU_NONE;
    csr_op_o        = RV_CSR_NONE;
    csr_use_imm_o   = 1'b0;
    csr_addr_o      = insn[31:20];
    sys_op_o        = RV_SYS_NONE;
    bm_op_o         = RV_BM_NONE;
    fp_op_o         = RV_FP_OP_NONE;
    fp_rm_o         = funct3;
    cfi_op_o        = RV_CFI_NONE;
    lpad_imm20_o    = 20'd0;
    zcmp_op_o       = RV_ZCMP_NONE;
    zcmp_rlist_o    = rvc_zcmp_rlist;
    zcmp_spimm_o    = rvc_zcmp_spimm;
    zcmp_r1s_o      = rvc_zcmp_r1s;
    zcmp_r2s_o      = rvc_zcmp_r2s;
    imm_o           = imm_i;
    illegal_o       = 1'b0;

    if (ex_is_rvc_i && rvc_illegal) begin
      illegal_o = 1'b1;
    end else if (ex_is_rvc_i && rvc_is_cmop) begin
      cfi_op_o = RV_CFI_MOP_NOP;
    end else if (ex_is_rvc_i && (rvc_zcmp_op != RV_ZCMP_NONE)) begin
      zcmp_op_o = rvc_zcmp_op;
      case (rvc_zcmp_op)
        RV_ZCMP_MVSA01: begin
          rs1_addr_o = 5'd10; // a0
          rs2_addr_o = 5'd11; // a1
          uses_rs1_o = 1'b1;
          uses_rs2_o = 1'b1;
        end
        RV_ZCMP_MVA01S: begin
          rs1_addr_o = sreg_map(rvc_zcmp_r1s);
          rs2_addr_o = sreg_map(rvc_zcmp_r2s);
          uses_rs1_o = 1'b1;
          uses_rs2_o = 1'b1;
        end
        RV_ZCMP_PUSH: begin
          rs1_addr_o = 5'd2; // sp
          rs2_addr_o = zcmp_first_reg(rvc_zcmp_rlist);
          uses_rs1_o = 1'b1;
          uses_rs2_o = 1'b1;
        end
        default: begin // POP / POPRET / POPRETZ
          rs1_addr_o = 5'd2; // sp
          uses_rs1_o = 1'b1;
        end
      endcase
    end else begin
      case (opcode)
        7'b0110111: begin // LUI
          rd_wen_o        = 1'b1;
          alu_op_o        = RV_ALU_LUI;
          alu_src_b_imm_o = 1'b1;
          imm_o           = imm_u;
        end

        7'b0010111: begin // AUIPC / Zicfilp LPAD (AUIPC with rd == x0)
          if (CFI_EN && lpe_active_i && (rd == 5'd0)) begin
            cfi_op_o     = RV_CFI_LPAD;
            lpad_imm20_o = insn[31:12];
            imm_o        = imm_u;
          end else begin
            rd_wen_o        = 1'b1;
            alu_op_o        = RV_ALU_AUIPC;
            alu_src_a_pc_o  = 1'b1;
            alu_src_b_imm_o = 1'b1;
            imm_o           = imm_u;
          end
        end

        7'b1101111: begin // JAL
          rd_wen_o        = 1'b1;
          br_op_o         = RV_BR_JAL;
          alu_op_o        = RV_ALU_ADD;
          alu_src_a_pc_o  = 1'b1;
          alu_src_b_imm_o = 1'b1;
          imm_o           = imm_j;
        end

        7'b1100111: begin // JALR
          if (funct3 == 3'b000) begin
            uses_rs1_o      = 1'b1;
            rd_wen_o        = 1'b1;
            br_op_o         = RV_BR_JALR;
            alu_op_o        = RV_ALU_ADD;
            alu_src_b_imm_o = 1'b1;
            imm_o           = imm_i;
          end else begin
            illegal_o = 1'b1;
          end
        end

        7'b1100011: begin // BRANCH
          uses_rs1_o      = 1'b1;
          uses_rs2_o      = 1'b1;
          alu_op_o        = RV_ALU_ADD;
          alu_src_a_pc_o  = 1'b1;
          alu_src_b_imm_o = 1'b1;
          imm_o           = imm_b;
          case (funct3)
            3'b000:  br_op_o = RV_BR_EQ;
            3'b001:  br_op_o = RV_BR_NE;
            3'b100:  br_op_o = RV_BR_LT;
            3'b101:  br_op_o = RV_BR_GE;
            3'b110:  br_op_o = RV_BR_LTU;
            3'b111:  br_op_o = RV_BR_GEU;
            default: illegal_o = 1'b1;
          endcase
        end

        7'b0000011: begin // LOAD
          uses_rs1_o      = 1'b1;
          rd_wen_o        = 1'b1;
          alu_op_o        = RV_ALU_ADD;
          alu_src_b_imm_o = 1'b1;
          imm_o           = imm_i;
          case (funct3)
            3'b000:  lsu_op_o = RV_LSU_LB;
            3'b001:  lsu_op_o = RV_LSU_LH;
            3'b010:  lsu_op_o = RV_LSU_LW;
            3'b100:  lsu_op_o = RV_LSU_LBU;
            3'b101:  lsu_op_o = RV_LSU_LHU;
            default: illegal_o = 1'b1;
          endcase
        end

        7'b0100011: begin // STORE
          uses_rs1_o      = 1'b1;
          uses_rs2_o      = 1'b1;
          alu_op_o        = RV_ALU_ADD;
          alu_src_b_imm_o = 1'b1;
          imm_o           = imm_s;
          case (funct3)
            3'b000:  lsu_op_o = RV_LSU_SB;
            3'b001:  lsu_op_o = RV_LSU_SH;
            3'b010:  lsu_op_o = RV_LSU_SW;
            default: illegal_o = 1'b1;
          endcase
        end

        7'b0000111: begin // LOAD-FP (FLW)
          if (FPU_EN && (funct3 == 3'b010)) begin
            uses_rs1_o      = 1'b1;
            is_fp_rd_o      = 1'b1;
            alu_op_o        = RV_ALU_ADD;
            alu_src_b_imm_o = 1'b1;
            imm_o           = imm_i;
            fp_op_o         = RV_FP_OP_FLW;
          end else begin
            illegal_o = 1'b1;
          end
        end

        7'b0100111: begin // STORE-FP (FSW)
          if (FPU_EN && (funct3 == 3'b010)) begin
            uses_rs1_o      = 1'b1;
            is_fp_rs2_o     = 1'b1;
            alu_op_o        = RV_ALU_ADD;
            alu_src_b_imm_o = 1'b1;
            imm_o           = imm_s;
            fp_op_o         = RV_FP_OP_FSW;
          end else begin
            illegal_o = 1'b1;
          end
        end

        7'b1000011: begin // FMADD.S
          if (FPU_EN && (insn[26:25] == 2'b00) && fp_rm_valid) begin
            is_fp_rs1_o = 1'b1;
            is_fp_rs2_o = 1'b1;
            is_fp_rs3_o = 1'b1;
            is_fp_rd_o  = 1'b1;
            fp_op_o     = RV_FP_OP_FMADD;
          end else begin
            illegal_o = 1'b1;
          end
        end

        7'b1000111: begin // FMSUB.S
          if (FPU_EN && (insn[26:25] == 2'b00) && fp_rm_valid) begin
            is_fp_rs1_o = 1'b1;
            is_fp_rs2_o = 1'b1;
            is_fp_rs3_o = 1'b1;
            is_fp_rd_o  = 1'b1;
            fp_op_o     = RV_FP_OP_FMSUB;
          end else begin
            illegal_o = 1'b1;
          end
        end

        7'b1001011: begin // FNMSUB.S
          if (FPU_EN && (insn[26:25] == 2'b00) && fp_rm_valid) begin
            is_fp_rs1_o = 1'b1;
            is_fp_rs2_o = 1'b1;
            is_fp_rs3_o = 1'b1;
            is_fp_rd_o  = 1'b1;
            fp_op_o     = RV_FP_OP_FNMSUB;
          end else begin
            illegal_o = 1'b1;
          end
        end

        7'b1001111: begin // FNMADD.S
          if (FPU_EN && (insn[26:25] == 2'b00) && fp_rm_valid) begin
            is_fp_rs1_o = 1'b1;
            is_fp_rs2_o = 1'b1;
            is_fp_rs3_o = 1'b1;
            is_fp_rd_o  = 1'b1;
            fp_op_o     = RV_FP_OP_FNMADD;
          end else begin
            illegal_o = 1'b1;
          end
        end

        7'b1010011: begin // OP-FP (RV32F)
          if (!FPU_EN) begin
            illegal_o = 1'b1;
          end else begin
            case (funct7)
              7'b0000000: begin // FADD.S
                if (fp_rm_valid) begin
                  is_fp_rs1_o = 1'b1;
                  is_fp_rs2_o = 1'b1;
                  is_fp_rd_o  = 1'b1;
                  fp_op_o     = RV_FP_OP_FADD;
                end else begin
                  illegal_o = 1'b1;
                end
              end
              7'b0000100: begin // FSUB.S
                if (fp_rm_valid) begin
                  is_fp_rs1_o = 1'b1;
                  is_fp_rs2_o = 1'b1;
                  is_fp_rd_o  = 1'b1;
                  fp_op_o     = RV_FP_OP_FSUB;
                end else begin
                  illegal_o = 1'b1;
                end
              end
              7'b0001000: begin // FMUL.S
                if (fp_rm_valid) begin
                  is_fp_rs1_o = 1'b1;
                  is_fp_rs2_o = 1'b1;
                  is_fp_rd_o  = 1'b1;
                  fp_op_o     = RV_FP_OP_FMUL;
                end else begin
                  illegal_o = 1'b1;
                end
              end
              7'b0001100: begin // FDIV.S
                if (fp_rm_valid) begin
                  is_fp_rs1_o = 1'b1;
                  is_fp_rs2_o = 1'b1;
                  is_fp_rd_o  = 1'b1;
                  fp_op_o     = RV_FP_OP_FDIV;
                end else begin
                  illegal_o = 1'b1;
                end
              end
              7'b0101100: begin // FSQRT.S
                if ((rs2 == 5'd0) && fp_rm_valid) begin
                  is_fp_rs1_o = 1'b1;
                  is_fp_rd_o  = 1'b1;
                  fp_op_o     = RV_FP_OP_FSQRT;
                end else begin
                  illegal_o = 1'b1;
                end
              end
              7'b0010000: begin // FSGNJ / FSGNJN / FSGNJX
                is_fp_rs1_o = 1'b1;
                is_fp_rs2_o = 1'b1;
                is_fp_rd_o  = 1'b1;
                case (funct3)
                  3'b000:  fp_op_o = RV_FP_OP_FSGNJ;
                  3'b001:  fp_op_o = RV_FP_OP_FSGNJN;
                  3'b010:  fp_op_o = RV_FP_OP_FSGNJX;
                  default: illegal_o = 1'b1;
                endcase
              end
              7'b0010100: begin // FMIN.S / FMAX.S
                is_fp_rs1_o = 1'b1;
                is_fp_rs2_o = 1'b1;
                is_fp_rd_o  = 1'b1;
                case (funct3)
                  3'b000:  fp_op_o = RV_FP_OP_FMIN;
                  3'b001:  fp_op_o = RV_FP_OP_FMAX;
                  default: illegal_o = 1'b1;
                endcase
              end
              7'b1010000: begin // FLE.S / FLT.S / FEQ.S
                is_fp_rs1_o = 1'b1;
                is_fp_rs2_o = 1'b1;
                rd_wen_o    = 1'b1;
                case (funct3)
                  3'b000:  fp_op_o = RV_FP_OP_FLE;
                  3'b001:  fp_op_o = RV_FP_OP_FLT;
                  3'b010:  fp_op_o = RV_FP_OP_FEQ;
                  default: illegal_o = 1'b1;
                endcase
              end
              7'b1100000: begin // FCVT.W.S / FCVT.WU.S
                if (fp_rm_valid) begin
                  is_fp_rs1_o = 1'b1;
                  rd_wen_o    = 1'b1;
                  case (rs2)
                    5'b00000: fp_op_o = RV_FP_OP_FCVT_W_S;
                    5'b00001: fp_op_o = RV_FP_OP_FCVT_WU_S;
                    default:  illegal_o = 1'b1;
                  endcase
                end else begin
                  illegal_o = 1'b1;
                end
              end
              7'b1110000: begin // FMV.X.W / FCLASS.S
                if (rs2 == 5'd0) begin
                  is_fp_rs1_o = 1'b1;
                  rd_wen_o    = 1'b1;
                  case (funct3)
                    3'b000:  fp_op_o = RV_FP_OP_FMV_X_W;
                    3'b001:  fp_op_o = RV_FP_OP_FCLASS;
                    default: illegal_o = 1'b1;
                  endcase
                end else begin
                  illegal_o = 1'b1;
                end
              end
              7'b1101000: begin // FCVT.S.W / FCVT.S.WU
                if (fp_rm_valid) begin
                  uses_rs1_o = 1'b1;
                  is_fp_rd_o = 1'b1;
                  case (rs2)
                    5'b00000: fp_op_o = RV_FP_OP_FCVT_S_W;
                    5'b00001: fp_op_o = RV_FP_OP_FCVT_S_WU;
                    default:  illegal_o = 1'b1;
                  endcase
                end else begin
                  illegal_o = 1'b1;
                end
              end
              7'b1111000: begin // FMV.W.X
                if ((rs2 == 5'd0) && (funct3 == 3'b000)) begin
                  uses_rs1_o = 1'b1;
                  is_fp_rd_o = 1'b1;
                  fp_op_o    = RV_FP_OP_FMV_W_X;
                end else begin
                  illegal_o = 1'b1;
                end
              end
              default: illegal_o = 1'b1;
            endcase
          end
        end

        7'b0010011: begin // OP-IMM + Zbb/Zbs immediate ops
          uses_rs1_o      = 1'b1;
          rd_wen_o        = 1'b1;
          alu_src_b_imm_o = 1'b1;
          imm_o           = imm_i;
          case (funct3)
            3'b000: alu_op_o = RV_ALU_ADD;
            3'b010: alu_op_o = RV_ALU_SLT;
            3'b011: alu_op_o = RV_ALU_SLTU;
            3'b100: alu_op_o = RV_ALU_XOR;
            3'b110: alu_op_o = RV_ALU_OR;
            3'b111: alu_op_o = RV_ALU_AND;
            3'b001: begin
              if (funct7 == 7'b0000000) begin
                alu_op_o = RV_ALU_SLL;
              end else if (BM_EN) begin
                case (funct7)
                  7'b0100100: bm_op_o = RV_BM_BCLR; // BCLRI (shamt[5]=0)
                  7'b0110100: bm_op_o = RV_BM_BINV; // BINVI (shamt[5]=0)
                  7'b0010100: bm_op_o = RV_BM_BSET; // BSETI (shamt[5]=0)
                  7'b0110000: begin
                    alu_src_b_imm_o = 1'b0;
                    case (rs2)
                      5'b00000: bm_op_o = RV_BM_CLZ;
                      5'b00001: bm_op_o = RV_BM_CTZ;
                      5'b00010: bm_op_o = RV_BM_CPOP;
                      5'b00100: bm_op_o = RV_BM_SEXT_B;
                      5'b00101: bm_op_o = RV_BM_SEXT_H;
                      default:  illegal_o = 1'b1;
                    endcase
                  end
                  default: illegal_o = 1'b1;
                endcase
              end else begin
                illegal_o = 1'b1;
              end
            end
            3'b101: begin
              if (funct7 == 7'b0000000) begin
                alu_op_o = RV_ALU_SRL;
              end else if (funct7 == 7'b0100000) begin
                alu_op_o = RV_ALU_SRA;
              end else if (BM_EN) begin
                case (funct7)
                  7'b0110000: bm_op_o = RV_BM_ROR;  // RORI (shamt[5]=0)
                  7'b0100100: bm_op_o = RV_BM_BEXT; // BEXTI (shamt[5]=0)
                  7'b0010100: begin
                    alu_src_b_imm_o = 1'b0;
                    if (rs2 == 5'b00111) begin
                      bm_op_o = RV_BM_ORC_B;
                    end else begin
                      illegal_o = 1'b1;
                    end
                  end
                  7'b0110100: begin
                    alu_src_b_imm_o = 1'b0;
                    if (rs2 == 5'b11000) begin
                      bm_op_o = RV_BM_REV8; // RV32 REV8
                    end else begin
                      illegal_o = 1'b1;
                    end
                  end
                  default: illegal_o = 1'b1;
                endcase
              end else begin
                illegal_o = 1'b1;
              end
            end
            default: illegal_o = 1'b1;
          endcase
        end

        7'b0110011: begin // OP / RV32M / Zba / Zbb / Zbc / Zbs
          uses_rs1_o = 1'b1;
          uses_rs2_o = 1'b1;
          rd_wen_o   = 1'b1;
          case (funct7)
            7'b0000000: begin
              case (funct3)
                3'b000:  alu_op_o = RV_ALU_ADD;
                3'b001:  alu_op_o = RV_ALU_SLL;
                3'b010:  alu_op_o = RV_ALU_SLT;
                3'b011:  alu_op_o = RV_ALU_SLTU;
                3'b100:  alu_op_o = RV_ALU_XOR;
                3'b101:  alu_op_o = RV_ALU_SRL;
                3'b110:  alu_op_o = RV_ALU_OR;
                3'b111:  alu_op_o = RV_ALU_AND;
                default: illegal_o = 1'b1;
              endcase
            end
            7'b0100000: begin
              case (funct3)
                3'b000:  alu_op_o = RV_ALU_SUB;
                3'b101:  alu_op_o = RV_ALU_SRA;
                3'b100: begin
                  if (BM_EN) begin
                    bm_op_o = RV_BM_XNOR;
                  end else begin
                    illegal_o = 1'b1;
                  end
                end
                3'b110: begin
                  if (BM_EN) begin
                    bm_op_o = RV_BM_ORN;
                  end else begin
                    illegal_o = 1'b1;
                  end
                end
                3'b111: begin
                  if (BM_EN) begin
                    bm_op_o = RV_BM_ANDN;
                  end else begin
                    illegal_o = 1'b1;
                  end
                end
                default: illegal_o = 1'b1;
              endcase
            end
            7'b0000001: begin // RV32M
              case (funct3)
                3'b000:  mul_op_o = RV_MUL;
                3'b001:  mul_op_o = RV_MULH;
                3'b010:  mul_op_o = RV_MULHSU;
                3'b011:  mul_op_o = RV_MULHU;
                3'b100:  div_op_o = RV_DIV;
                3'b101:  div_op_o = RV_DIVU;
                3'b110:  div_op_o = RV_REM;
                3'b111:  div_op_o = RV_REMU;
                default: illegal_o = 1'b1;
              endcase
            end
            7'b0010000: begin // Zba
              if (BM_EN) begin
                case (funct3)
                  3'b010:  bm_op_o = RV_BM_SH1ADD;
                  3'b100:  bm_op_o = RV_BM_SH2ADD;
                  3'b110:  bm_op_o = RV_BM_SH3ADD;
                  default: illegal_o = 1'b1;
                endcase
              end else begin
                illegal_o = 1'b1;
              end
            end
            7'b0000100: begin // Zbb ZEXT.H (RV32)
              if (BM_EN && (rs2 == 5'b00000) && (funct3 == 3'b100)) begin
                uses_rs2_o = 1'b0;
                bm_op_o    = RV_BM_ZEXT_H;
              end else begin
                illegal_o = 1'b1;
              end
            end
            7'b0000101: begin // Zbc CLMUL* + Zbb MIN/MINU/MAX/MAXU
              if (BM_EN) begin
                case (funct3)
                  3'b001:  bm_op_o = RV_BM_CLMUL;
                  3'b010:  bm_op_o = RV_BM_CLMULR;
                  3'b011:  bm_op_o = RV_BM_CLMULH;
                  3'b100:  bm_op_o = RV_BM_MIN;
                  3'b101:  bm_op_o = RV_BM_MINU;
                  3'b110:  bm_op_o = RV_BM_MAX;
                  3'b111:  bm_op_o = RV_BM_MAXU;
                  default: illegal_o = 1'b1;
                endcase
              end else begin
                illegal_o = 1'b1;
              end
            end
            7'b0110000: begin // Zbb ROL/ROR
              if (BM_EN) begin
                case (funct3)
                  3'b001:  bm_op_o = RV_BM_ROL;
                  3'b101:  bm_op_o = RV_BM_ROR;
                  default: illegal_o = 1'b1;
                endcase
              end else begin
                illegal_o = 1'b1;
              end
            end
            7'b0100100: begin // Zbs BCLR/BEXT
              if (BM_EN) begin
                case (funct3)
                  3'b001:  bm_op_o = RV_BM_BCLR;
                  3'b101:  bm_op_o = RV_BM_BEXT;
                  default: illegal_o = 1'b1;
                endcase
              end else begin
                illegal_o = 1'b1;
              end
            end
            7'b0110100: begin // Zbs BINV
              if (BM_EN && (funct3 == 3'b001)) begin
                bm_op_o = RV_BM_BINV;
              end else begin
                illegal_o = 1'b1;
              end
            end
            7'b0010100: begin // Zbs BSET
              if (BM_EN && (funct3 == 3'b001)) begin
                bm_op_o = RV_BM_BSET;
              end else begin
                illegal_o = 1'b1;
              end
            end
            default: illegal_o = 1'b1;
          endcase
        end

        7'b0101111: begin // AMO: Zicfiss SSAMOSWAP.W (not predicated by xSSE)
          if (CFI_EN && (insn[31:27] == 5'b01001) && (funct3 == 3'b010)) begin
            uses_rs1_o = 1'b1;
            uses_rs2_o = 1'b1;
            rd_wen_o   = 1'b1;
            cfi_op_o   = RV_CFI_SSAMOSWAP;
          end else begin
            illegal_o = 1'b1;
          end
        end

        7'b0001111: begin // MISC-MEM
          case (funct3)
            3'b000:  sys_op_o = RV_SYS_FENCE;
            3'b001:  sys_op_o = RV_SYS_FENCE_I;
            default: illegal_o = 1'b1;
          endcase
        end

        7'b1110011: begin // SYSTEM / Zicsr / Zicfiss / Zimop
          case (funct3)
            3'b000: begin
              case (insn)
                32'h0000_0073: sys_op_o = RV_SYS_ECALL;
                32'h0010_0073: sys_op_o = RV_SYS_EBREAK;
                32'h3020_0073: sys_op_o = RV_SYS_MRET;
                32'h7B20_0073: sys_op_o = RV_SYS_DRET;
                32'h1050_0073: sys_op_o = RV_SYS_WFI;
                default:       illegal_o = 1'b1;
              endcase
            end
            3'b001: begin // CSRRW
              uses_rs1_o    = 1'b1;
              rd_wen_o      = 1'b1;
              csr_op_o      = RV_CSR_RW;
              csr_use_imm_o = 1'b0;
            end
            3'b010: begin // CSRRS
              uses_rs1_o    = 1'b1;
              rd_wen_o      = 1'b1;
              csr_op_o      = RV_CSR_RS;
              csr_use_imm_o = 1'b0;
            end
            3'b011: begin // CSRRC
              uses_rs1_o    = 1'b1;
              rd_wen_o      = 1'b1;
              csr_op_o      = RV_CSR_RC;
              csr_use_imm_o = 1'b0;
            end
            3'b100: begin // Zicfiss (SSPUSH/SSPOPCHK/SSRDP) & Zimop (MOP.R/MOP.RR)
              if (!CFI_EN) begin
                illegal_o = 1'b1;
              end else if ((funct7 == 7'b1100111) && (rs1 == 5'd0) && (rd == 5'd0) &&
                           ((rs2 == 5'd1) || (rs2 == 5'd5)) && sse_active_i) begin
                uses_rs2_o = 1'b1;
                cfi_op_o   = RV_CFI_SSPUSH;
              end else if ((insn[31:20] == 12'hCDC) && (rd == 5'd0) &&
                           ((rs1 == 5'd1) || (rs1 == 5'd5)) && sse_active_i) begin
                uses_rs1_o = 1'b1;
                cfi_op_o   = RV_CFI_SSPOPCHK;
              end else if ((insn[31:20] == 12'hCDC) && (rs1 == 5'd0) && sse_active_i) begin
                rd_wen_o = 1'b1;
                cfi_op_o = RV_CFI_SSRD;
              end else if (insn[31] && (insn[29:28] == 2'b00) && (insn[25:22] == 4'b0111)) begin
                // Zimop MOP.R (writes 0 to rd)
                rd_wen_o        = 1'b1;
                alu_op_o        = RV_ALU_LUI;
                alu_src_b_imm_o = 1'b1;
                imm_o           = 32'h0000_0000;
                cfi_op_o        = RV_CFI_MOP_NOP;
              end else if (insn[31] && (insn[29:28] == 2'b00) && insn[25]) begin
                // Zimop MOP.RR (writes 0 to rd)
                rd_wen_o        = 1'b1;
                alu_op_o        = RV_ALU_LUI;
                alu_src_b_imm_o = 1'b1;
                imm_o           = 32'h0000_0000;
                cfi_op_o        = RV_CFI_MOP_NOP;
              end else begin
                illegal_o = 1'b1;
              end
            end
            3'b101: begin // CSRRWI
              rd_wen_o      = 1'b1;
              csr_op_o      = RV_CSR_RW;
              csr_use_imm_o = 1'b1;
            end
            3'b110: begin // CSRRSI
              rd_wen_o      = 1'b1;
              csr_op_o      = RV_CSR_RS;
              csr_use_imm_o = 1'b1;
            end
            3'b111: begin // CSRRCI
              rd_wen_o      = 1'b1;
              csr_op_o      = RV_CSR_RC;
              csr_use_imm_o = 1'b1;
            end
            default: illegal_o = 1'b1;
          endcase
        end

        default: begin
          illegal_o = 1'b1;
        end
      endcase
    end
  end

`ifdef VERILATOR
  logic _unused_decode;
  assign _unused_decode = &{1'b0, USER_MODE_EN};
`endif

endmodule
