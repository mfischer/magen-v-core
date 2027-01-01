// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Standalone Verilator unit testbench for Magen V frontend modules:
//   - mgv_decode (FPU_EN=1/CFI_EN=1, FPU_EN=0/CFI_EN=1, FPU_EN=1/CFI_EN=0)
//   - mgv_fetch  (ICACHE_KB=8 with magen_v_icache_2way, and ICACHE_KB=0 pass-through)

#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <unordered_map>
#include <vector>

#include "verilated.h"
#include "Vmgv_decode.h"
#include "Vmgv_decode_nofp.h"
#include "Vmgv_decode_nocfi.h"
#include "Vmgv_fetch.h"
#include "Vmgv_fetch_nocache.h"

namespace {

int g_checks = 0;
int g_failures = 0;

#define CHECK(cond, msg)                                                       \
  do {                                                                         \
    ++g_checks;                                                                \
    if (!(cond)) {                                                             \
      std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << ": " << (msg)   \
                << "\n";                                                       \
      ++g_failures;                                                            \
    }                                                                          \
  } while (0)

#define CHECK_EQ(got, exp, msg)                                                \
  do {                                                                         \
    ++g_checks;                                                                \
    const uint64_t _g = static_cast<uint64_t>(got);                            \
    const uint64_t _e = static_cast<uint64_t>(exp);                            \
    if (_g != _e) {                                                            \
      std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << ": " << (msg)   \
                << " got=0x" << std::hex << _g << " exp=0x" << _e << std::dec  \
                << "\n";                                                       \
      ++g_failures;                                                            \
    }                                                                          \
  } while (0)

// rv_isa_pkg enum values (must match rtl/pkg/rv_isa_pkg.sv)
enum : uint8_t {
  RV_ALU_ADD = 0, RV_ALU_SUB = 1, RV_ALU_SLT = 2, RV_ALU_SLTU = 3,
  RV_ALU_XOR = 4, RV_ALU_OR = 5, RV_ALU_AND = 6, RV_ALU_SLL = 7,
  RV_ALU_SRL = 8, RV_ALU_SRA = 9, RV_ALU_LUI = 10, RV_ALU_AUIPC = 11
};
enum : uint8_t {
  RV_BR_NONE = 0, RV_BR_EQ = 1, RV_BR_NE = 2, RV_BR_LT = 3,
  RV_BR_GE = 4, RV_BR_LTU = 5, RV_BR_GEU = 6, RV_BR_JAL = 7, RV_BR_JALR = 8
};
enum : uint8_t {
  RV_MUL_NONE = 0, RV_MUL = 1, RV_MULH = 2, RV_MULHSU = 3, RV_MULHU = 4
};
enum : uint8_t {
  RV_DIV_NONE = 0, RV_DIV = 1, RV_DIVU = 2, RV_REM = 3, RV_REMU = 4
};
enum : uint8_t {
  RV_LSU_NONE = 0, RV_LSU_LB = 1, RV_LSU_LH = 2, RV_LSU_LW = 3,
  RV_LSU_LBU = 4, RV_LSU_LHU = 5, RV_LSU_SB = 6, RV_LSU_SH = 7, RV_LSU_SW = 8
};
enum : uint8_t {
  RV_CSR_NONE = 0, RV_CSR_RW = 1, RV_CSR_RS = 2, RV_CSR_RC = 3
};
enum : uint8_t {
  RV_SYS_NONE = 0, RV_SYS_ECALL = 1, RV_SYS_EBREAK = 2, RV_SYS_MRET = 3,
  RV_SYS_DRET = 4, RV_SYS_WFI = 5, RV_SYS_FENCE = 6, RV_SYS_FENCE_I = 7
};
enum : uint8_t {
  RV_BM_NONE = 0,
  RV_BM_SH1ADD = 1, RV_BM_SH2ADD = 2, RV_BM_SH3ADD = 3,
  RV_BM_ANDN = 4, RV_BM_ORN = 5, RV_BM_XNOR = 6,
  RV_BM_CLZ = 7, RV_BM_CTZ = 8, RV_BM_CPOP = 9,
  RV_BM_MAX = 10, RV_BM_MAXU = 11, RV_BM_MIN = 12, RV_BM_MINU = 13,
  RV_BM_SEXT_B = 14, RV_BM_SEXT_H = 15, RV_BM_ZEXT_H = 16,
  RV_BM_ROL = 17, RV_BM_ROR = 18, RV_BM_ORC_B = 19, RV_BM_REV8 = 20,
  RV_BM_BCLR = 21, RV_BM_BEXT = 22, RV_BM_BINV = 23, RV_BM_BSET = 24,
  RV_BM_CLMUL = 25, RV_BM_CLMULH = 26, RV_BM_CLMULR = 27
};
enum : uint8_t {
  RV_FP_NONE = 0, RV_FP_FLW = 1, RV_FP_FSW = 2,
  RV_FP_FMADD = 3, RV_FP_FMSUB = 4, RV_FP_FNMSUB = 5, RV_FP_FNMADD = 6,
  RV_FP_FADD = 7, RV_FP_FSUB = 8, RV_FP_FMUL = 9, RV_FP_FDIV = 10,
  RV_FP_FSQRT = 11, RV_FP_FSGNJ = 12, RV_FP_FSGNJN = 13, RV_FP_FSGNJX = 14,
  RV_FP_FMIN = 15, RV_FP_FMAX = 16, RV_FP_FCVT_W_S = 17, RV_FP_FCVT_WU_S = 18,
  RV_FP_FMV_X_W = 19, RV_FP_FEQ = 20, RV_FP_FLT = 21, RV_FP_FLE = 22,
  RV_FP_FCLASS = 23, RV_FP_FCVT_S_W = 24, RV_FP_FCVT_S_WU = 25, RV_FP_FMV_W_X = 26
};
enum : uint8_t {
  RV_CFI_NONE = 0, RV_CFI_LPAD = 1, RV_CFI_SSPUSH = 2, RV_CFI_SSPOPCHK = 3,
  RV_CFI_SSRD = 4, RV_CFI_SSAMOSWAP = 5, RV_CFI_MOP_NOP = 6
};
enum : uint8_t {
  RV_ZCMP_NONE = 0, RV_ZCMP_PUSH = 1, RV_ZCMP_POP = 2, RV_ZCMP_POPRET = 3,
  RV_ZCMP_POPRETZ = 4, RV_ZCMP_MVSA01 = 5, RV_ZCMP_MVA01S = 6
};

// Encoding helpers
constexpr uint32_t enc_r(uint32_t f7, uint32_t rs2, uint32_t rs1,
                         uint32_t f3, uint32_t rd, uint32_t op) {
  return (f7 << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op;
}
constexpr uint32_t enc_i(int32_t imm, uint32_t rs1, uint32_t f3,
                         uint32_t rd, uint32_t op) {
  return (static_cast<uint32_t>(imm & 0xFFF) << 20) |
         (rs1 << 15) | (f3 << 12) | (rd << 7) | op;
}
constexpr uint32_t enc_s(int32_t imm, uint32_t rs2, uint32_t rs1,
                         uint32_t f3, uint32_t op) {
  const uint32_t u = static_cast<uint32_t>(imm & 0xFFF);
  return ((u >> 5) << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) |
         ((u & 0x1F) << 7) | op;
}
constexpr uint32_t enc_u(uint32_t imm20, uint32_t rd, uint32_t op) {
  return (imm20 << 12) | (rd << 7) | op;
}
constexpr uint32_t enc_r4(uint32_t rs3, uint32_t fmt, uint32_t rs2,
                          uint32_t rs1, uint32_t rm, uint32_t rd, uint32_t op) {
  return (rs3 << 27) | (fmt << 25) | (rs2 << 20) | (rs1 << 15) |
         (rm << 12) | (rd << 7) | op;
}

template <typename T>
void dec_eval(T& d, uint32_t insn, bool rvc = false, bool lpe = false, bool sse = false) {
  d.ex_insn_i = insn;
  d.ex_is_rvc_i = rvc ? 1 : 0;
  d.lpe_active_i = lpe ? 1 : 0;
  d.sse_active_i = sse ? 1 : 0;
  d.eval();
}

// ---------------------------------------------------------------------------
// Test Suite 1: mgv_decode
// ---------------------------------------------------------------------------
void test_decode_full() {
  Vmgv_decode d;

  // RV32I base spot-checks
  dec_eval(d, enc_u(0x12345, 5, 0x37)); // LUI x5, 0x12345
  CHECK_EQ(d.illegal_o, 0, "LUI legal");
  CHECK_EQ(d.alu_op_o, RV_ALU_LUI, "LUI op");
  CHECK_EQ(d.imm_o, 0x12345000u, "LUI imm");
  CHECK_EQ(d.rd_addr_o, 5, "LUI rd");

  dec_eval(d, enc_u(0xABCDE, 3, 0x17)); // AUIPC x3
  CHECK_EQ(d.illegal_o, 0, "AUIPC legal");
  CHECK_EQ(d.alu_op_o, RV_ALU_AUIPC, "AUIPC op");
  CHECK_EQ(d.cfi_op_o, RV_CFI_NONE, "AUIPC cfi none");
  CHECK_EQ(d.rd_wen_o, 1, "AUIPC rd_wen");

  dec_eval(d, enc_r(0x00, 2, 1, 0, 3, 0x33)); // ADD
  CHECK_EQ(d.illegal_o, 0, "ADD legal");
  CHECK_EQ(d.alu_op_o, RV_ALU_ADD, "ADD op");
  CHECK_EQ(d.uses_rs1_o, 1, "ADD rs1");
  CHECK_EQ(d.uses_rs2_o, 1, "ADD rs2");

  dec_eval(d, enc_r(0x20, 2, 1, 0, 3, 0x33)); // SUB
  CHECK_EQ(d.alu_op_o, RV_ALU_SUB, "SUB op");

  dec_eval(d, enc_r(0x00, 2, 1, 0, 3, 0x63)); // BEQ
  CHECK_EQ(d.br_op_o, RV_BR_EQ, "BEQ op");
  dec_eval(d, enc_r(0x00, 2, 1, 1, 3, 0x63)); // BNE
  CHECK_EQ(d.br_op_o, RV_BR_NE, "BNE op");
  dec_eval(d, enc_r(0x00, 2, 1, 4, 3, 0x63)); // BLT
  CHECK_EQ(d.br_op_o, RV_BR_LT, "BLT op");
  dec_eval(d, enc_r(0x00, 2, 1, 5, 3, 0x63)); // BGE
  CHECK_EQ(d.br_op_o, RV_BR_GE, "BGE op");
  dec_eval(d, enc_r(0x00, 2, 1, 6, 3, 0x63)); // BLTU
  CHECK_EQ(d.br_op_o, RV_BR_LTU, "BLTU op");
  dec_eval(d, enc_r(0x00, 2, 1, 7, 3, 0x63)); // BGEU
  CHECK_EQ(d.br_op_o, RV_BR_GEU, "BGEU op");

  dec_eval(d, enc_i(0, 1, 0, 2, 0x67)); // JALR
  CHECK_EQ(d.br_op_o, RV_BR_JALR, "JALR op");
  dec_eval(d, enc_i(0, 1, 1, 2, 0x67)); // JALR bad funct3
  CHECK_EQ(d.illegal_o, 1, "JALR bad funct3 illegal");

  // Loads & stores
  const uint8_t l_f3[5] = {0, 1, 2, 4, 5};
  const uint8_t l_op[5] = {RV_LSU_LB, RV_LSU_LH, RV_LSU_LW, RV_LSU_LBU, RV_LSU_LHU};
  for (int i = 0; i < 5; ++i) {
    dec_eval(d, enc_i(8, 10, l_f3[i], 11, 0x03));
    CHECK_EQ(d.illegal_o, 0, "LOAD legal");
    CHECK_EQ(d.lsu_op_o, l_op[i], "LOAD op");
  }
  const uint8_t s_f3[3] = {0, 1, 2};
  const uint8_t s_op[3] = {RV_LSU_SB, RV_LSU_SH, RV_LSU_SW};
  for (int i = 0; i < 3; ++i) {
    dec_eval(d, enc_s(12, 11, 10, s_f3[i], 0x23));
    CHECK_EQ(d.illegal_o, 0, "STORE legal");
    CHECK_EQ(d.lsu_op_o, s_op[i], "STORE op");
  }

  // RV32M
  const uint8_t m_mul[4] = {RV_MUL, RV_MULH, RV_MULHSU, RV_MULHU};
  for (uint32_t f3 = 0; f3 < 4; ++f3) {
    dec_eval(d, enc_r(0x01, 2, 1, f3, 3, 0x33));
    CHECK_EQ(d.illegal_o, 0, "RV32M mul legal");
    CHECK_EQ(d.mul_op_o, m_mul[f3], "RV32M mul op");
  }
  const uint8_t m_div[4] = {RV_DIV, RV_DIVU, RV_REM, RV_REMU};
  for (uint32_t f3 = 0; f3 < 4; ++f3) {
    dec_eval(d, enc_r(0x01, 2, 1, f3 + 4, 3, 0x33));
    CHECK_EQ(d.illegal_o, 0, "RV32M div legal");
    CHECK_EQ(d.div_op_o, m_div[f3], "RV32M div op");
  }

  // SYSTEM / Zicsr / Zifencei
  dec_eval(d, 0x0FF0000F); // FENCE
  CHECK_EQ(d.sys_op_o, RV_SYS_FENCE, "FENCE");
  dec_eval(d, 0x0000100F); // FENCE.I
  CHECK_EQ(d.sys_op_o, RV_SYS_FENCE_I, "FENCE.I");
  dec_eval(d, 0x00000073); CHECK_EQ(d.sys_op_o, RV_SYS_ECALL, "ECALL");
  dec_eval(d, 0x00100073); CHECK_EQ(d.sys_op_o, RV_SYS_EBREAK, "EBREAK");
  dec_eval(d, 0x30200073); CHECK_EQ(d.sys_op_o, RV_SYS_MRET, "MRET");
  dec_eval(d, 0x7B200073); CHECK_EQ(d.sys_op_o, RV_SYS_DRET, "DRET");
  dec_eval(d, 0x10500073); CHECK_EQ(d.sys_op_o, RV_SYS_WFI, "WFI");
  dec_eval(d, enc_i(0x300, 1, 1, 2, 0x73)); // CSRRW
  CHECK_EQ(d.csr_op_o, RV_CSR_RW, "CSRRW");
  CHECK_EQ(d.csr_use_imm_o, 0, "CSRRW reg");
  dec_eval(d, enc_i(0x300, 1, 5, 2, 0x73)); // CSRRWI
  CHECK_EQ(d.csr_op_o, RV_CSR_RW, "CSRRWI");
  CHECK_EQ(d.csr_use_imm_o, 1, "CSRRWI imm");
  dec_eval(d, enc_i(0x001, 1, 2, 2, 0x73)); // CSRRS fflags
  CHECK_EQ(d.csr_op_o, RV_CSR_RS, "CSRRS");
  dec_eval(d, enc_i(0x002, 1, 3, 2, 0x73)); // CSRRC frm
  CHECK_EQ(d.csr_op_o, RV_CSR_RC, "CSRRC");

  // Zca spot-checks + illegal
  dec_eval(d, 0x0001, true); CHECK_EQ(d.illegal_o, 0, "C.NOP legal");
  dec_eval(d, 0x0000, true); CHECK_EQ(d.illegal_o, 1, "C.ADDI4SPN imm=0 illegal");
  dec_eval(d, 0x4108, true); CHECK_EQ(d.lsu_op_o, RV_LSU_LW, "C.LW");
  dec_eval(d, 0xC108, true); CHECK_EQ(d.lsu_op_o, RV_LSU_SW, "C.SW");
  dec_eval(d, 0x4082, true); CHECK_EQ(d.lsu_op_o, RV_LSU_LW, "C.LWSP");
  dec_eval(d, 0x4002, true); CHECK_EQ(d.illegal_o, 1, "C.LWSP rd=0 illegal");
  dec_eval(d, 0xC086, true); CHECK_EQ(d.lsu_op_o, RV_LSU_SW, "C.SWSP");
  dec_eval(d, 0x6101, true); CHECK_EQ(d.illegal_o, 1, "C.ADDI16SP imm=0 illegal");
  dec_eval(d, 0x9002, true); CHECK_EQ(d.sys_op_o, RV_SYS_EBREAK, "C.EBREAK");
  dec_eval(d, 0x8082, true); CHECK_EQ(d.br_op_o, RV_BR_JALR, "C.JR");
  dec_eval(d, 0x9082, true); CHECK_EQ(d.br_op_o, RV_BR_JALR, "C.JALR");

  // Zcf compressed FP load/store
  // C.FLW f9, 4(x10): 011_000_010_0_1_001_00 = 0x6144? Let's construct exact bits:
  // uimm=0x04 -> uimm[5:0]=000100 -> uimm[4:0]=00100 -> [3:1]=000, [0]=1, [4]=0? wait:
  // imm_12 = {5'd0, c[5], c[12:10], c[6], 2'b00} -> for 0x04: c[6]=1, others 0.
  const uint16_t c_flw = (0x3 << 13) | (0x2 << 7) | (1 << 6) | (0x1 << 2) | 0x0;
  dec_eval(d, c_flw, true);
  CHECK_EQ(d.illegal_o, 0, "C.FLW legal");
  CHECK_EQ(d.fp_op_o, RV_FP_FLW, "C.FLW op");
  CHECK_EQ(d.is_fp_rd_o, 1, "C.FLW is_fp_rd");
  CHECK_EQ(d.uses_rs1_o, 1, "C.FLW uses_rs1");
  CHECK_EQ(d.rd_addr_o, 9, "C.FLW rd=f9");
  CHECK_EQ(d.rs1_addr_o, 10, "C.FLW rs1=x10");
  CHECK_EQ(d.imm_o, 4, "C.FLW imm=4");

  const uint16_t c_fsw = (0x7 << 13) | (0x2 << 7) | (1 << 6) | (0x1 << 2) | 0x0;
  dec_eval(d, c_fsw, true);
  CHECK_EQ(d.illegal_o, 0, "C.FSW legal");
  CHECK_EQ(d.fp_op_o, RV_FP_FSW, "C.FSW op");
  CHECK_EQ(d.is_fp_rs2_o, 1, "C.FSW is_fp_rs2");
  CHECK_EQ(d.uses_rs1_o, 1, "C.FSW uses_rs1");
  CHECK_EQ(d.uses_rs2_o, 0, "C.FSW uses_rs2=0");
  CHECK_EQ(d.imm_o, 4, "C.FSW imm=4");

  // C.FLWSP f0, 0(sp) - rd=f0 MUST be legal!
  const uint16_t c_flwsp_f0 = (0x3 << 13) | (0 << 7) | 0x2;
  dec_eval(d, c_flwsp_f0, true);
  CHECK_EQ(d.illegal_o, 0, "C.FLWSP f0 legal");
  CHECK_EQ(d.fp_op_o, RV_FP_FLW, "C.FLWSP op");
  CHECK_EQ(d.rd_addr_o, 0, "C.FLWSP rd=f0");
  CHECK_EQ(d.rs1_addr_o, 2, "C.FLWSP rs1=sp");

  // C.FSWSP f12, 8(sp): imm_cls[4]=c[12..9], imm[5:2]=0010 -> c[10]=1
  const uint16_t c_fswsp = (0x7 << 13) | (1 << 10) | (12 << 2) | 0x2;
  dec_eval(d, c_fswsp, true);
  CHECK_EQ(d.illegal_o, 0, "C.FSWSP legal");
  CHECK_EQ(d.fp_op_o, RV_FP_FSW, "C.FSWSP op");
  CHECK_EQ(d.is_fp_rs2_o, 1, "C.FSWSP is_fp_rs2");
  CHECK_EQ(d.rs2_addr_o, 12, "C.FSWSP rs2=f12");
  CHECK_EQ(d.imm_o, 8, "C.FSWSP imm=8");

  // RV32F - all 26 instructions
  dec_eval(d, enc_i(-16, 2, 2, 7, 0x07)); // FLW f7, -16(sp)
  CHECK_EQ(d.illegal_o, 0, "FLW legal");
  CHECK_EQ(d.fp_op_o, RV_FP_FLW, "FLW op");
  CHECK_EQ(d.is_fp_rd_o, 1, "FLW fp_rd");
  CHECK_EQ(d.rd_wen_o, 0, "FLW no int rd_wen");
  CHECK_EQ(d.imm_o, static_cast<uint32_t>(-16), "FLW imm");

  dec_eval(d, enc_s(20, 8, 2, 2, 0x27)); // FSW f8, 20(sp)
  CHECK_EQ(d.illegal_o, 0, "FSW legal");
  CHECK_EQ(d.fp_op_o, RV_FP_FSW, "FSW op");
  CHECK_EQ(d.is_fp_rs2_o, 1, "FSW fp_rs2");
  CHECK_EQ(d.imm_o, 20, "FSW imm");

  const uint32_t r4_ops[4] = {0x43, 0x47, 0x4B, 0x4F};
  const uint8_t r4_exp[4] = {RV_FP_FMADD, RV_FP_FMSUB, RV_FP_FNMSUB, RV_FP_FNMADD};
  for (int i = 0; i < 4; ++i) {
    dec_eval(d, enc_r4(9, 0, 2, 1, 7, 3, r4_ops[i]));
    CHECK_EQ(d.illegal_o, 0, "R4 FP legal");
    CHECK_EQ(d.fp_op_o, r4_exp[i], "R4 FP op");
    CHECK_EQ(d.rs3_addr_o, 9, "R4 rs3");
    CHECK_EQ(d.is_fp_rs1_o, 1, "R4 fp_rs1");
    CHECK_EQ(d.is_fp_rs2_o, 1, "R4 fp_rs2");
    CHECK_EQ(d.is_fp_rs3_o, 1, "R4 fp_rs3");
    CHECK_EQ(d.is_fp_rd_o, 1, "R4 fp_rd");
    CHECK_EQ(d.fp_rm_o, 7, "R4 rm");
    // Bad rm=5, 6 and bad fmt=1
    dec_eval(d, enc_r4(9, 0, 2, 1, 5, 3, r4_ops[i]));
    CHECK_EQ(d.illegal_o, 1, "R4 bad rm=5 illegal");
    dec_eval(d, enc_r4(9, 1, 2, 1, 0, 3, r4_ops[i]));
    CHECK_EQ(d.illegal_o, 1, "R4 bad fmt=1 illegal");
  }

  // OP-FP arithmetic
  struct FpTest { uint32_t f7; uint32_t rs2; uint32_t f3; uint8_t op;
                  bool fp1; bool fp2; bool fpd; bool int1; bool intd; };
  const FpTest fp_tests[] = {
    {0x00, 2, 0, RV_FP_FADD,      true,  true,  true,  false, false},
    {0x04, 2, 1, RV_FP_FSUB,      true,  true,  true,  false, false},
    {0x08, 2, 2, RV_FP_FMUL,      true,  true,  true,  false, false},
    {0x0C, 2, 3, RV_FP_FDIV,      true,  true,  true,  false, false},
    {0x2C, 0, 4, RV_FP_FSQRT,     true,  false, true,  false, false},
    {0x10, 2, 0, RV_FP_FSGNJ,     true,  true,  true,  false, false},
    {0x10, 2, 1, RV_FP_FSGNJN,    true,  true,  true,  false, false},
    {0x10, 2, 2, RV_FP_FSGNJX,    true,  true,  true,  false, false},
    {0x14, 2, 0, RV_FP_FMIN,      true,  true,  true,  false, false},
    {0x14, 2, 1, RV_FP_FMAX,      true,  true,  true,  false, false},
    {0x60, 0, 0, RV_FP_FCVT_W_S,  true,  false, false, false, true },
    {0x60, 1, 7, RV_FP_FCVT_WU_S, true,  false, false, false, true },
    {0x70, 0, 0, RV_FP_FMV_X_W,   true,  false, false, false, true },
    {0x50, 2, 2, RV_FP_FEQ,       true,  true,  false, false, true },
    {0x50, 2, 1, RV_FP_FLT,       true,  true,  false, false, true },
    {0x50, 2, 0, RV_FP_FLE,       true,  true,  false, false, true },
    {0x70, 0, 1, RV_FP_FCLASS,    true,  false, false, false, true },
    {0x68, 0, 0, RV_FP_FCVT_S_W,  false, false, true,  true,  false},
    {0x68, 1, 7, RV_FP_FCVT_S_WU, false, false, true,  true,  false},
    {0x78, 0, 0, RV_FP_FMV_W_X,   false, false, true,  true,  false},
  };
  for (const auto& t : fp_tests) {
    dec_eval(d, enc_r(t.f7, t.rs2, 1, t.f3, 3, 0x53));
    CHECK_EQ(d.illegal_o, 0, "OP-FP legal");
    CHECK_EQ(d.fp_op_o, t.op, "OP-FP op");
    CHECK_EQ(d.is_fp_rs1_o, t.fp1 ? 1 : 0, "OP-FP fp_rs1");
    CHECK_EQ(d.is_fp_rs2_o, t.fp2 ? 1 : 0, "OP-FP fp_rs2");
    CHECK_EQ(d.is_fp_rd_o, t.fpd ? 1 : 0, "OP-FP fp_rd");
    CHECK_EQ(d.uses_rs1_o, t.int1 ? 1 : 0, "OP-FP int_rs1");
    CHECK_EQ(d.rd_wen_o, t.intd ? 1 : 0, "OP-FP int_rd");
  }
  // Illegal OP-FP cases
  dec_eval(d, enc_r(0x00, 2, 1, 5, 3, 0x53)); CHECK_EQ(d.illegal_o, 1, "FADD bad rm=5");
  dec_eval(d, enc_r(0x00, 2, 1, 6, 3, 0x53)); CHECK_EQ(d.illegal_o, 1, "FADD bad rm=6");
  dec_eval(d, enc_r(0x2C, 1, 1, 0, 3, 0x53)); CHECK_EQ(d.illegal_o, 1, "FSQRT rs2!=0");
  dec_eval(d, enc_r(0x60, 2, 1, 0, 3, 0x53)); CHECK_EQ(d.illegal_o, 1, "FCVT.L.S illegal on RV32");
  dec_eval(d, enc_r(0x70, 0, 1, 2, 3, 0x53)); CHECK_EQ(d.illegal_o, 1, "FMV.X.W bad f3");
  dec_eval(d, enc_r(0x01, 2, 1, 0, 3, 0x53)); CHECK_EQ(d.illegal_o, 1, "FADD.D illegal on RV32F");

  // Zba / Zbb / Zbs - ALL 29 instructions (verified against Sail)
  struct BmTest { uint32_t insn; uint8_t op; bool use_rs2; bool use_imm; };
  const BmTest bm_tests[] = {
    // Zba
    {enc_r(0x10, 2, 1, 2, 3, 0x33), RV_BM_SH1ADD, true,  false},
    {enc_r(0x10, 2, 1, 4, 3, 0x33), RV_BM_SH2ADD, true,  false},
    {enc_r(0x10, 2, 1, 6, 3, 0x33), RV_BM_SH3ADD, true,  false},
    // Zbb
    {enc_r(0x20, 2, 1, 7, 3, 0x33), RV_BM_ANDN,   true,  false},
    {enc_r(0x20, 2, 1, 6, 3, 0x33), RV_BM_ORN,    true,  false},
    {enc_r(0x20, 2, 1, 4, 3, 0x33), RV_BM_XNOR,   true,  false},
    {enc_r(0x30, 0, 1, 1, 3, 0x13), RV_BM_CLZ,    false, false},
    {enc_r(0x30, 1, 1, 1, 3, 0x13), RV_BM_CTZ,    false, false},
    {enc_r(0x30, 2, 1, 1, 3, 0x13), RV_BM_CPOP,   false, false},
    {enc_r(0x05, 2, 1, 6, 3, 0x33), RV_BM_MAX,    true,  false},
    {enc_r(0x05, 2, 1, 7, 3, 0x33), RV_BM_MAXU,   true,  false},
    {enc_r(0x05, 2, 1, 4, 3, 0x33), RV_BM_MIN,    true,  false},
    {enc_r(0x05, 2, 1, 5, 3, 0x33), RV_BM_MINU,   true,  false},
    // Zbc
    {enc_r(0x05, 2, 1, 1, 3, 0x33), RV_BM_CLMUL,  true,  false},
    {enc_r(0x05, 2, 1, 2, 3, 0x33), RV_BM_CLMULR, true,  false},
    {enc_r(0x05, 2, 1, 3, 3, 0x33), RV_BM_CLMULH, true,  false},
    {enc_r(0x30, 4, 1, 1, 3, 0x13), RV_BM_SEXT_B, false, false},
    {enc_r(0x30, 5, 1, 1, 3, 0x13), RV_BM_SEXT_H, false, false},
    {enc_r(0x04, 0, 1, 4, 3, 0x33), RV_BM_ZEXT_H, false, false},
    {enc_r(0x30, 2, 1, 1, 3, 0x33), RV_BM_ROL,    true,  false},
    {enc_r(0x30, 2, 1, 5, 3, 0x33), RV_BM_ROR,    true,  false},
    {enc_r(0x30, 7, 1, 5, 3, 0x13), RV_BM_ROR,    false, true }, // RORI
    {enc_r(0x14, 7, 1, 5, 3, 0x13), RV_BM_ORC_B,  false, false},
    {enc_r(0x34, 24, 1, 5, 3, 0x13), RV_BM_REV8,  false, false},
    // Zbs
    {enc_r(0x24, 2, 1, 1, 3, 0x33), RV_BM_BCLR,   true,  false},
    {enc_r(0x24, 5, 1, 1, 3, 0x13), RV_BM_BCLR,   false, true }, // BCLRI
    {enc_r(0x24, 2, 1, 5, 3, 0x33), RV_BM_BEXT,   true,  false},
    {enc_r(0x24, 5, 1, 5, 3, 0x13), RV_BM_BEXT,   false, true }, // BEXTI
    {enc_r(0x34, 2, 1, 1, 3, 0x33), RV_BM_BINV,   true,  false},
    {enc_r(0x34, 5, 1, 1, 3, 0x13), RV_BM_BINV,   false, true }, // BINVI
    {enc_r(0x14, 2, 1, 1, 3, 0x33), RV_BM_BSET,   true,  false},
    {enc_r(0x14, 5, 1, 1, 3, 0x13), RV_BM_BSET,   false, true }, // BSETI
  };
  for (const auto& t : bm_tests) {
    dec_eval(d, t.insn);
    CHECK_EQ(d.illegal_o, 0, "Bitmanip legal");
    CHECK_EQ(d.bm_op_o, t.op, "Bitmanip op");
    CHECK_EQ(d.uses_rs1_o, 1, "Bitmanip uses_rs1");
    CHECK_EQ(d.uses_rs2_o, t.use_rs2 ? 1 : 0, "Bitmanip uses_rs2");
    CHECK_EQ(d.alu_src_b_imm_o, t.use_imm ? 1 : 0, "Bitmanip use_imm");
    CHECK_EQ(d.rd_wen_o, 1, "Bitmanip rd_wen");
  }
  // Illegal bitmanip variants
  dec_eval(d, enc_r(0x10, 2, 1, 0, 3, 0x33)); CHECK_EQ(d.illegal_o, 1, "Zba sh0add illegal");
  dec_eval(d, enc_r(0x04, 1, 1, 4, 3, 0x33)); CHECK_EQ(d.illegal_o, 1, "ZEXT.H rs2!=0");
  dec_eval(d, enc_r(0x35, 24, 1, 5, 3, 0x13)); CHECK_EQ(d.illegal_o, 1, "REV8 RV64 illegal");
  dec_eval(d, enc_r(0x14, 8, 1, 5, 3, 0x13)); CHECK_EQ(d.illegal_o, 1, "ORC.B bad rs2");
  dec_eval(d, enc_r(0x25, 5, 1, 1, 3, 0x13)); CHECK_EQ(d.illegal_o, 1, "BCLRI shamt[5]=1");
  dec_eval(d, enc_r(0x31, 5, 1, 5, 3, 0x13)); CHECK_EQ(d.illegal_o, 1, "RORI shamt[5]=1");

  // Zicfilp: LPAD
  dec_eval(d, enc_u(0x5A3C1, 0, 0x17), false, true, false);
  CHECK_EQ(d.illegal_o, 0, "LPAD legal when lpe=1");
  CHECK_EQ(d.cfi_op_o, RV_CFI_LPAD, "LPAD op when lpe=1");
  CHECK_EQ(d.lpad_imm20_o, 0x5A3C1u, "LPAD imm20");
  CHECK_EQ(d.rd_wen_o, 0, "LPAD rd_wen=0");

  dec_eval(d, enc_u(0x5A3C1, 0, 0x17), false, false, false);
  CHECK_EQ(d.illegal_o, 0, "LPAD as AUIPC x0 when lpe=0");
  CHECK_EQ(d.cfi_op_o, RV_CFI_NONE, "LPAD cfi none when lpe=0");
  CHECK_EQ(d.alu_op_o, RV_ALU_AUIPC, "LPAD AUIPC when lpe=0");
  CHECK_EQ(d.rd_wen_o, 1, "LPAD AUIPC x0 rd_wen=1");

  dec_eval(d, enc_u(0x5A3C1, 1, 0x17), false, true, false);
  CHECK_EQ(d.cfi_op_o, RV_CFI_NONE, "AUIPC rd=1 not LPAD");
  CHECK_EQ(d.alu_op_o, RV_ALU_AUIPC, "AUIPC rd=1 op");

  // Zicfiss + Zimop/Zcmop
  const uint32_t sspush_ra   = 0xCE104073u;
  const uint32_t sspush_t0   = 0xCE504073u;
  const uint32_t sspopchk_ra = 0xCDC0C073u;
  const uint32_t sspopchk_t0 = 0xCDC2C073u;
  const uint32_t ssrdp_a0    = 0xCDC04573u;
  const uint32_t ssamoswap   = enc_r(0x24, 2, 1, 2, 3, 0x2F); // aq=0, rl=0
  const uint32_t ssamoswap_aqrl = enc_r(0x27, 2, 1, 2, 3, 0x2F);
  const uint16_t c_sspush    = 0x6081u;
  const uint16_t c_sspopchk  = 0x6281u;
  const uint16_t c_mop3      = 0x6181u;
  const uint32_t zimop_r0    = 0x81C0C573u; // mop.r.0 a0, ra
  const uint32_t zimop_rr0   = 0x8220C573u; // mop.rr.0 a0, ra, sp

  // sse_active=1
  dec_eval(d, sspush_ra, false, false, true);
  CHECK_EQ(d.cfi_op_o, RV_CFI_SSPUSH, "SSPUSH ra sse=1");
  CHECK_EQ(d.rs2_addr_o, 1, "SSPUSH ra rs2");
  CHECK_EQ(d.uses_rs2_o, 1, "SSPUSH uses_rs2");
  dec_eval(d, sspush_t0, false, false, true);
  CHECK_EQ(d.cfi_op_o, RV_CFI_SSPUSH, "SSPUSH t0 sse=1");
  CHECK_EQ(d.rs2_addr_o, 5, "SSPUSH t0 rs2");
  dec_eval(d, sspopchk_ra, false, false, true);
  CHECK_EQ(d.cfi_op_o, RV_CFI_SSPOPCHK, "SSPOPCHK ra sse=1");
  CHECK_EQ(d.uses_rs1_o, 1, "SSPOPCHK uses_rs1");
  dec_eval(d, sspopchk_t0, false, false, true);
  CHECK_EQ(d.cfi_op_o, RV_CFI_SSPOPCHK, "SSPOPCHK t0 sse=1");
  dec_eval(d, ssrdp_a0, false, false, true);
  CHECK_EQ(d.cfi_op_o, RV_CFI_SSRD, "SSRDP a0 sse=1");
  CHECK_EQ(d.rd_wen_o, 1, "SSRDP rd_wen");
  CHECK_EQ(d.rd_addr_o, 10, "SSRDP rd=a0");
  dec_eval(d, ssamoswap, false, false, true);
  CHECK_EQ(d.cfi_op_o, RV_CFI_SSAMOSWAP, "SSAMOSWAP.W sse=1");
  dec_eval(d, ssamoswap_aqrl, false, false, false);
  CHECK_EQ(d.cfi_op_o, RV_CFI_SSAMOSWAP, "SSAMOSWAP.W not gated by sse");
  dec_eval(d, c_sspush, true, false, true);
  CHECK_EQ(d.cfi_op_o, RV_CFI_SSPUSH, "C.SSPUSH sse=1");
  CHECK_EQ(d.rs2_addr_o, 1, "C.SSPUSH rs2=ra");
  dec_eval(d, c_sspopchk, true, false, true);
  CHECK_EQ(d.cfi_op_o, RV_CFI_SSPOPCHK, "C.SSPOPCHK sse=1");
  CHECK_EQ(d.rs1_addr_o, 5, "C.SSPOPCHK rs1=t0");

  // sse_active=0 -> Zimop/Zcmop behave as RV_CFI_MOP_NOP
  dec_eval(d, sspush_ra, false, false, false);
  CHECK_EQ(d.illegal_o, 0, "SSPUSH sse=0 legal MOP");
  CHECK_EQ(d.cfi_op_o, RV_CFI_MOP_NOP, "SSPUSH sse=0 MOP_NOP");
  CHECK_EQ(d.rd_wen_o, 1, "Zimop MOP.RR rd_wen=1 (writes 0)");
  CHECK_EQ(d.imm_o, 0, "Zimop MOP.RR imm=0");
  dec_eval(d, sspopchk_t0, false, false, false);
  CHECK_EQ(d.cfi_op_o, RV_CFI_MOP_NOP, "SSPOPCHK sse=0 MOP_NOP");
  dec_eval(d, ssrdp_a0, false, false, false);
  CHECK_EQ(d.cfi_op_o, RV_CFI_MOP_NOP, "SSRDP sse=0 MOP_NOP");
  dec_eval(d, c_sspush, true, false, false);
  CHECK_EQ(d.cfi_op_o, RV_CFI_MOP_NOP, "C.SSPUSH sse=0 MOP_NOP");
  CHECK_EQ(d.rd_wen_o, 0, "Zcmop rd_wen=0");
  dec_eval(d, c_sspopchk, true, false, false);
  CHECK_EQ(d.cfi_op_o, RV_CFI_MOP_NOP, "C.SSPOPCHK sse=0 MOP_NOP");
  dec_eval(d, c_mop3, true, false, true);
  CHECK_EQ(d.cfi_op_o, RV_CFI_MOP_NOP, "C.MOP.3 MOP_NOP");
  dec_eval(d, zimop_r0, false, false, true);
  CHECK_EQ(d.cfi_op_o, RV_CFI_MOP_NOP, "MOP.R.0 MOP_NOP");
  dec_eval(d, zimop_rr0, false, false, true);
  CHECK_EQ(d.cfi_op_o, RV_CFI_MOP_NOP, "MOP.RR.0 MOP_NOP");
  // Illegal SYSTEM funct3=100 outside Zimop
  dec_eval(d, 0x00004073u, false, false, true);
  CHECK_EQ(d.illegal_o, 1, "SYSTEM funct3=100 non-MOP illegal");
}

void test_decode_zcb_zcmp() {
  Vmgv_decode d;

  // Zcb Q0 loads/stores: rs1'=s1(x9,001), rd'/rs2'=s0(x8,000)
  // C.LBU s0, 1(s1): 100_000_001_10_000_00 = 0x80C0
  dec_eval(d, 0x80C0u, true);
  CHECK_EQ(d.illegal_o, 0, "C.LBU legal");
  CHECK_EQ(d.lsu_op_o, RV_LSU_LBU, "C.LBU op");
  CHECK_EQ(d.rs1_addr_o, 9, "C.LBU rs1=s1");
  CHECK_EQ(d.rd_addr_o, 8, "C.LBU rd=s0");
  CHECK_EQ(d.imm_o, 1, "C.LBU uimm=1");

  // C.LHU s0, 2(s1): 100_001_001_01_000_00 = 0x84A0
  dec_eval(d, 0x84A0u, true);
  CHECK_EQ(d.illegal_o, 0, "C.LHU legal");
  CHECK_EQ(d.lsu_op_o, RV_LSU_LHU, "C.LHU op");
  CHECK_EQ(d.imm_o, 2, "C.LHU uimm=2");

  // C.LH s0, 2(s1): 100_001_001_11_000_00 = 0x84E0
  dec_eval(d, 0x84E0u, true);
  CHECK_EQ(d.illegal_o, 0, "C.LH legal");
  CHECK_EQ(d.lsu_op_o, RV_LSU_LH, "C.LH op");
  CHECK_EQ(d.imm_o, 2, "C.LH uimm=2");

  // C.SB s0, 3(s1): 100_010_001_11_000_00 = 0x88E0
  dec_eval(d, 0x88E0u, true);
  CHECK_EQ(d.illegal_o, 0, "C.SB legal");
  CHECK_EQ(d.lsu_op_o, RV_LSU_SB, "C.SB op");
  CHECK_EQ(d.rs2_addr_o, 8, "C.SB rs2=s0");
  CHECK_EQ(d.imm_o, 3, "C.SB uimm=3");

  // C.SH s0, 2(s1): 100_011_001_01_000_00 = 0x8CA0
  dec_eval(d, 0x8CA0u, true);
  CHECK_EQ(d.illegal_o, 0, "C.SH legal");
  CHECK_EQ(d.lsu_op_o, RV_LSU_SH, "C.SH op");
  CHECK_EQ(d.imm_o, 2, "C.SH uimm=2");

  // Zcb Q1 ALU/unary/mul: rd'=s0(000), rs2'=s1(001)
  // C.MUL s0, s1: 100_1_11_000_10_001_01 = 0x9C45
  dec_eval(d, 0x9C45u, true);
  CHECK_EQ(d.illegal_o, 0, "C.MUL legal");
  CHECK_EQ(d.mul_op_o, RV_MUL, "C.MUL op");
  CHECK_EQ(d.rs1_addr_o, 8, "C.MUL rs1=s0");
  CHECK_EQ(d.rs2_addr_o, 9, "C.MUL rs2=s1");
  CHECK_EQ(d.rd_addr_o, 8, "C.MUL rd=s0");

  // C.ZEXT.B s0: 100_1_11_000_11_000_01 = 0x9C61
  dec_eval(d, 0x9C61u, true);
  CHECK_EQ(d.illegal_o, 0, "C.ZEXT.B legal");
  CHECK_EQ(d.alu_op_o, RV_ALU_AND, "C.ZEXT.B alu AND");
  CHECK_EQ(d.imm_o, 0xFF, "C.ZEXT.B imm=0xFF");

  // C.SEXT.B s0: 100_1_11_000_11_001_01 = 0x9C65
  dec_eval(d, 0x9C65u, true);
  CHECK_EQ(d.illegal_o, 0, "C.SEXT.B legal");
  CHECK_EQ(d.bm_op_o, RV_BM_SEXT_B, "C.SEXT.B op");

  // C.ZEXT.H s0: 100_1_11_000_11_010_01 = 0x9C69
  dec_eval(d, 0x9C69u, true);
  CHECK_EQ(d.illegal_o, 0, "C.ZEXT.H legal");
  CHECK_EQ(d.bm_op_o, RV_BM_ZEXT_H, "C.ZEXT.H op");

  // C.SEXT.H s0: 100_1_11_000_11_011_01 = 0x9C6D
  dec_eval(d, 0x9C6Du, true);
  CHECK_EQ(d.illegal_o, 0, "C.SEXT.H legal");
  CHECK_EQ(d.bm_op_o, RV_BM_SEXT_H, "C.SEXT.H op");

  // C.NOT s0: 100_1_11_000_11_101_01 = 0x9C75
  dec_eval(d, 0x9C75u, true);
  CHECK_EQ(d.illegal_o, 0, "C.NOT legal");
  CHECK_EQ(d.alu_op_o, RV_ALU_XOR, "C.NOT alu XOR");
  CHECK_EQ(d.imm_o, 0xFFFFFFFFu, "C.NOT imm=-1");

  // Zcmp Q2 operations
  // cm.push {ra, s0-s1}, -48 (rlist=6, spimm=2): 0xB86A
  dec_eval(d, 0xB86Au, true);
  CHECK_EQ(d.illegal_o, 0, "cm.push legal");
  CHECK_EQ(d.zcmp_op_o, RV_ZCMP_PUSH, "cm.push op");
  CHECK_EQ(d.zcmp_rlist_o, 6, "cm.push rlist=6");
  CHECK_EQ(d.zcmp_spimm_o, 2, "cm.push spimm=2");

  // cm.pop {ra, s0-s1}, 48: 0xBA6A
  dec_eval(d, 0xBA6Au, true);
  CHECK_EQ(d.illegal_o, 0, "cm.pop legal");
  CHECK_EQ(d.zcmp_op_o, RV_ZCMP_POP, "cm.pop op");

  // cm.popretz {ra}, 16 (rlist=4, spimm=0): 0xBC42
  dec_eval(d, 0xBC42u, true);
  CHECK_EQ(d.illegal_o, 0, "cm.popretz legal");
  CHECK_EQ(d.zcmp_op_o, RV_ZCMP_POPRETZ, "cm.popretz op");
  CHECK_EQ(d.zcmp_rlist_o, 4, "cm.popretz rlist=4");

  // cm.popret {ra, s0}, 16 (rlist=5, spimm=0): 0xBE52
  dec_eval(d, 0xBE52u, true);
  CHECK_EQ(d.illegal_o, 0, "cm.popret legal");
  CHECK_EQ(d.zcmp_op_o, RV_ZCMP_POPRET, "cm.popret op");
  CHECK_EQ(d.zcmp_rlist_o, 5, "cm.popret rlist=5");

  // cm.mvsa01 s0, s1: 0xAC26
  dec_eval(d, 0xAC26u, true);
  CHECK_EQ(d.illegal_o, 0, "cm.mvsa01 s0,s1 legal");
  CHECK_EQ(d.zcmp_op_o, RV_ZCMP_MVSA01, "cm.mvsa01 op");
  CHECK_EQ(d.zcmp_r1s_o, 0, "cm.mvsa01 r1s=0");
  CHECK_EQ(d.zcmp_r2s_o, 1, "cm.mvsa01 r2s=1");

  // cm.mva01s s0, s1: 0xAC66
  dec_eval(d, 0xAC66u, true);
  CHECK_EQ(d.illegal_o, 0, "cm.mva01s s0,s1 legal");
  CHECK_EQ(d.zcmp_op_o, RV_ZCMP_MVA01S, "cm.mva01s op");

  // Legal cm.mva01s s0, s0 (r1s' == r2s'): 0xAC62
  dec_eval(d, 0xAC62u, true);
  CHECK_EQ(d.illegal_o, 0, "cm.mva01s s0,s0 legal");
  CHECK_EQ(d.zcmp_op_o, RV_ZCMP_MVA01S, "cm.mva01s s0,s0 op");

  // Illegal cm.mvsa01 s0, s0 (r1s' == r2s'): 0xAC06
  dec_eval(d, 0xAC06u, true);
  CHECK_EQ(d.illegal_o, 1, "cm.mvsa01 s0,s0 illegal");

  // Illegal cm.push rlist=0: 0xB802
  dec_eval(d, 0xB802u, true);
  CHECK_EQ(d.illegal_o, 1, "cm.push rlist=0 illegal");
  // Illegal cm.push rlist=3: 0xB832
  dec_eval(d, 0xB832u, true);
  CHECK_EQ(d.illegal_o, 1, "cm.push rlist=3 illegal");
}

void test_decode_params() {
  // FPU_EN=0
  Vmgv_decode_nofp nf{"mgv_decode_nofp"};
  dec_eval(nf, enc_i(0, 2, 2, 7, 0x07)); CHECK_EQ(nf.illegal_o, 1, "FPU_EN=0 FLW illegal");
  dec_eval(nf, enc_s(0, 7, 2, 2, 0x27)); CHECK_EQ(nf.illegal_o, 1, "FPU_EN=0 FSW illegal");
  dec_eval(nf, enc_r(0x00, 2, 1, 0, 3, 0x53)); CHECK_EQ(nf.illegal_o, 1, "FPU_EN=0 FADD illegal");
  dec_eval(nf, enc_r4(4, 0, 2, 1, 0, 3, 0x43)); CHECK_EQ(nf.illegal_o, 1, "FPU_EN=0 FMADD illegal");
  dec_eval(nf, 0x6144, true); CHECK_EQ(nf.illegal_o, 1, "FPU_EN=0 C.FLW illegal");
  dec_eval(nf, 0xE144, true); CHECK_EQ(nf.illegal_o, 1, "FPU_EN=0 C.FSW illegal");
  dec_eval(nf, 0x6082, true); CHECK_EQ(nf.illegal_o, 1, "FPU_EN=0 C.FLWSP illegal");
  dec_eval(nf, 0xE432, true); CHECK_EQ(nf.illegal_o, 1, "FPU_EN=0 C.FSWSP illegal");

  // CFI_EN=0
  Vmgv_decode_nocfi nc{"mgv_decode_nocfi"};
  dec_eval(nc, enc_u(0x12345, 0, 0x17), false, true, true);
  CHECK_EQ(nc.illegal_o, 0, "CFI_EN=0 LPAD is AUIPC x0");
  CHECK_EQ(nc.cfi_op_o, RV_CFI_NONE, "CFI_EN=0 LPAD cfi_op none");
  CHECK_EQ(nc.alu_op_o, RV_ALU_AUIPC, "CFI_EN=0 LPAD alu AUIPC");
  dec_eval(nc, 0xCE104073u, false, true, true);
  CHECK_EQ(nc.illegal_o, 1, "CFI_EN=0 SSPUSH illegal");
  dec_eval(nc, 0xCDC2C073u, false, true, true);
  CHECK_EQ(nc.illegal_o, 1, "CFI_EN=0 SSPOPCHK illegal");
  dec_eval(nc, 0xCDC04573u, false, true, true);
  CHECK_EQ(nc.illegal_o, 1, "CFI_EN=0 SSRDP illegal");
  dec_eval(nc, enc_r(0x24, 2, 1, 2, 3, 0x2F), false, true, true);
  CHECK_EQ(nc.illegal_o, 1, "CFI_EN=0 SSAMOSWAP.W illegal");
  dec_eval(nc, 0x6081u, true, true, true);
  CHECK_EQ(nc.illegal_o, 1, "CFI_EN=0 C.SSPUSH illegal");
  dec_eval(nc, 0x6281u, true, true, true);
  CHECK_EQ(nc.illegal_o, 1, "CFI_EN=0 C.SSPOPCHK illegal");
  dec_eval(nc, 0x6181u, true, true, true);
  CHECK_EQ(nc.illegal_o, 1, "CFI_EN=0 C.MOP illegal");
}

// ---------------------------------------------------------------------------
// AHB5 Slave Memory Helper (packed ahb5_m2s_t / ahb5_s2m_t)
// ---------------------------------------------------------------------------
struct AhbMem {
  std::unordered_map<uint32_t, uint32_t> words;
  std::unordered_map<uint32_t, int> line_reads;
  int bus_reads = 0;
  int wait_cycles = 0;
  bool bus_err_en = false;
  uint32_t bus_err_addr = 0;

  // Data-stage state
  bool dp_valid = false;
  uint32_t dp_addr = 0;
  int dp_wait = 0;
  bool dp_err = false;
  bool dp_err_cyc2 = false;

  // Protocol stability checker
  bool prev_stalled = false;
  uint32_t prev_haddr = 0;
  uint8_t prev_htrans = 0;

  static uint32_t get_haddr(const VlWide<3>& m2s) {
    return (m2s[1] >> 23) | (m2s[2] << 9);
  }
  static uint8_t get_htrans(const VlWide<3>& m2s) {
    return static_cast<uint8_t>((m2s[1] >> 21) & 0x3u);
  }
  static uint64_t pack_s2m(uint32_t hrdata, bool hready, bool hresp_err, bool hexokay = false) {
    return (static_cast<uint64_t>(hrdata) << 3) |
           (hready ? 0x4ull : 0x0ull) |
           (hresp_err ? 0x2ull : 0x0ull) |
           (hexokay ? 0x1ull : 0x0ull);
  }

  uint64_t drive_resp() const {
    if (dp_err_cyc2) {
      return pack_s2m(0, true, true);
    }
    if (!dp_valid) {
      return pack_s2m(0, true, false);
    }
    if (dp_wait > 0) {
      return pack_s2m(0, false, false);
    }
    if (dp_err) {
      return pack_s2m(0, false, true);
    }
    auto it = words.find(dp_addr & ~3u);
    uint32_t data = (it != words.end()) ? it->second : 0x00000013u;
    return pack_s2m(data, true, false);
  }

  void posedge(const VlWide<3>& m2s) {
    const uint32_t haddr = get_haddr(m2s);
    const uint8_t htrans = get_htrans(m2s);
    const uint64_t s2m = drive_resp();
    const bool hready = (s2m & 0x4ull) != 0;

    if (prev_stalled) {
      CHECK_EQ(htrans, prev_htrans, "AHB5 protocol: htrans stable during !hready");
      CHECK_EQ(haddr, prev_haddr, "AHB5 protocol: haddr stable during !hready");
    }
    prev_stalled = !hready;
    prev_htrans = htrans;
    prev_haddr = haddr;

    if (dp_err_cyc2) {
      dp_err_cyc2 = false;
      dp_valid = false;
      dp_err = false;
    } else if (dp_valid && dp_wait > 0) {
      --dp_wait;
      return;
    } else if (dp_valid && dp_err) {
      dp_err_cyc2 = true;
      return;
    }

    if (hready) {
      if (htrans == 2 || htrans == 3) {
        dp_valid = true;
        dp_addr = haddr;
        dp_wait = wait_cycles;
        dp_err = bus_err_en && ((haddr & ~3u) == (bus_err_addr & ~3u));
        ++bus_reads;
        ++line_reads[haddr & ~0x1Fu];
      } else {
        dp_valid = false;
        dp_err = false;
      }
    }
  }
};

struct FetchOut {
  uint32_t pc = 0;
  uint32_t insn = 0;
  bool is_comp = false;
  uint8_t len = 0;
  bool pred_taken = false;
  uint32_t pred_target = 0;
  bool fault = false;
  bool fault_access = false;
  uint32_t fault_addr = 0;
};

template <typename T>
struct FetchHarness {
  T dut;
  AhbMem mem;
  bool pmp_fault_en = false;
  uint32_t pmp_fault_addr = 0;

  void clear_inputs() {
    dut.clk = 0;
    dut.rst = 1;
    dut.init_pc_i = 0x1000;
    dut.icache_en_i = 1;
    dut.icache_inv_all_i = 0;
    dut.priv_i = 3; // RV_PRIV_M
    dut.cur_wid_i = 0;
    dut.debug_mode_i = 0;
    dut.redirect_valid_i = 0;
    dut.redirect_pc_i = 0;
    dut.fetch_pause_i = 0;
    dut.btb_upd_valid_i = 0;
    dut.btb_upd_pc_i = 0;
    dut.btb_upd_taken_i = 0;
    dut.btb_upd_target_i = 0;
    dut.btb_upd_is_call_i = 0;
    dut.btb_upd_is_ret_i = 0;
    dut.pmp_if_resp_i = 2; // allow=1, fault=0
    dut.ex_ready_i = 1;
    dut.cahb_s2m_i = mem.drive_resp();
  }

  void update_comb() {
    dut.cahb_s2m_i = mem.drive_resp();
    dut.eval();
    const uint32_t pmp_addr = static_cast<uint32_t>((dut.pmp_if_req_o >> 7) & 0xFFFFFFFFull);
    const bool deny = pmp_fault_en && ((pmp_addr & ~3u) == (pmp_fault_addr & ~3u));
    dut.pmp_if_resp_i = deny ? 1 : 2;
    dut.eval();
  }

  void tick() {
    dut.clk = 0;
    update_comb();
    mem.posedge(dut.cahb_m2s_o);
    dut.clk = 1;
    dut.eval();
    dut.clk = 0;
    update_comb();
  }

  void reset(uint32_t init_pc) {
    mem.dp_valid = false;
    mem.dp_err = false;
    mem.dp_err_cyc2 = false;
    mem.prev_stalled = false;
    clear_inputs();
    dut.init_pc_i = init_pc;
    dut.rst = 1;
    for (int i = 0; i < 4; ++i) {
      tick();
    }
    dut.rst = 0;
    update_comb();
  }

  bool next_insn(FetchOut& out, int max_cycles = 60) {
    dut.ex_ready_i = 1;
    for (int i = 0; i < max_cycles; ++i) {
      update_comb();
      if (dut.ex_valid_o) {
        out.pc = dut.ex_pc_o;
        out.insn = dut.ex_insn_o;
        out.is_comp = dut.ex_is_comp_o != 0;
        out.len = dut.ex_len_o;
        out.pred_taken = dut.ex_pred_taken_o != 0;
        out.pred_target = dut.ex_pred_target_o << 1;
        out.fault = dut.ex_fault_o != 0;
        out.fault_access = dut.ex_fault_access_o != 0;
        out.fault_addr = dut.ex_fault_addr_o;
        tick();
        return true;
      }
      tick();
    }
    return false;
  }

  void redirect(uint32_t pc, bool inv_all = false) {
    dut.redirect_valid_i = 1;
    dut.redirect_pc_i = pc >> 1;
    dut.icache_inv_all_i = inv_all ? 1 : 0;
    tick();
    dut.redirect_valid_i = 0;
    dut.icache_inv_all_i = 0;
    update_comb();
  }

  void train_btb(uint32_t pc, bool taken, uint32_t target,
                 bool is_call = false, bool is_ret = false) {
    dut.btb_upd_valid_i = 1;
    dut.btb_upd_pc_i = pc >> 1;
    dut.btb_upd_taken_i = taken ? 1 : 0;
    dut.btb_upd_target_i = target >> 1;
    dut.btb_upd_is_call_i = is_call ? 1 : 0;
    dut.btb_upd_is_ret_i = is_ret ? 1 : 0;
    tick();
    dut.btb_upd_valid_i = 0;
    dut.btb_upd_is_call_i = 0;
    dut.btb_upd_is_ret_i = 0;
    update_comb();
  }
};

// ---------------------------------------------------------------------------
// Test Suite 2: mgv_fetch with magen_v_icache_2way (ICACHE_KB=8)
// ---------------------------------------------------------------------------
void test_fetch_icache() {
  FetchHarness<Vmgv_fetch> h;

  // Populate 32-byte line at 0x1000 (8 words)
  for (uint32_t i = 0; i < 8; ++i) {
    h.mem.words[0x1000 + i * 4] = 0x00100013u | (i << 20); // ADDI x0, x0, i
  }
  // Second line at 0x1020
  for (uint32_t i = 0; i < 8; ++i) {
    h.mem.words[0x1020 + i * 4] = 0x00200013u | (i << 20);
  }
  // Target line at 0x2000 (for BTB/redirect)
  for (uint32_t i = 0; i < 8; ++i) {
    h.mem.words[0x2000 + i * 4] = 0x00300013u | (i << 20);
  }
  // Function body at 0x3000 (for RAS)
  for (uint32_t i = 0; i < 8; ++i) {
    h.mem.words[0x3000 + i * 4] = 0x00400013u | (i << 20);
  }
  // Nested function body at 0x4000
  for (uint32_t i = 0; i < 8; ++i) {
    h.mem.words[0x4000 + i * 4] = 0x00500013u | (i << 20);
  }

  h.mem.wait_cycles = 0;
  h.reset(0x1000);

  // 1. Cold miss refill on 0x1000 line
  FetchOut o;
  for (uint32_t i = 0; i < 8; ++i) {
    CHECK(h.next_insn(o), "cold miss fetch returns insn");
    CHECK_EQ(o.pc, 0x1000 + i * 4, "cold miss PC");
    CHECK_EQ(o.insn, 0x00100013u | (i << 20), "cold miss insn");
    CHECK_EQ(o.is_comp, 0, "cold miss 32-bit");
    CHECK_EQ(o.len, 4, "cold miss len=4");
    CHECK_EQ(o.fault, 0, "cold miss no fault");
  }
  CHECK_EQ(h.mem.line_reads[0x1000], 8, "cold miss refilled 0x1000 line once (8 beats)");

  // 2. Cache hit on re-fetch of 0x1000 line (0 new bus reads to 0x1000 line)
  const int line1_before_hit = h.mem.line_reads[0x1000];
  h.redirect(0x1000);
  for (uint32_t i = 0; i < 6; ++i) {
    CHECK(h.next_insn(o), "cache hit returns insn");
    CHECK_EQ(o.pc, 0x1000 + i * 4, "cache hit PC");
    CHECK_EQ(o.insn, 0x00100013u | (i << 20), "cache hit insn");
  }
  CHECK_EQ(h.mem.line_reads[0x1000], line1_before_hit,
           "cache hit issued zero bus reads to 0x1000 line");

  // 3. FENCE.I invalidation (modify word in memory, invalidate, refetch)
  const uint32_t new_word = 0x0AA00093u; // ADDI x1, x0, 0xAA
  h.mem.words[0x1000] = new_word;
  h.redirect(0x1000, /*inv_all=*/true);
  CHECK(h.next_insn(o), "post-FENCE.I fetch returns insn");
  CHECK_EQ(o.pc, 0x1000, "post-FENCE.I PC");
  CHECK_EQ(o.insn, new_word, "post-FENCE.I returns updated word");
  CHECK(h.mem.line_reads[0x1000] > line1_before_hit, "FENCE.I forced refill of 0x1000 line");

  // 4. BTB taken / not-taken prediction + 2-bit saturating counter + mispredict redirect
  h.mem.words[0x1000] = 0x00100013u; // restore
  h.redirect(0x1004);
  CHECK(h.next_insn(o), "cold branch visit");
  CHECK_EQ(o.pc, 0x1004, "cold branch PC");
  CHECK_EQ(o.pred_taken, 0, "cold branch not predicted taken");

  // Train taken once (allocates ctr=2'b10)
  h.train_btb(0x1004, true, 0x2000);
  h.redirect(0x1004);
  CHECK(h.next_insn(o), "trained branch visit 1");
  CHECK_EQ(o.pc, 0x1004, "trained branch PC");
  CHECK_EQ(o.pred_taken, 1, "BTB predicts taken (ctr=10)");
  CHECK_EQ(o.pred_target, 0x2000, "BTB target=0x2000");
  CHECK(h.next_insn(o), "predicted target insn");
  CHECK_EQ(o.pc, 0x2000, "fetched predicted target 0x2000");
  CHECK_EQ(o.insn, 0x00300013u, "target insn matches");

  // Train taken again (saturates to 2'b11), then not-taken once (2'b10 -> still taken!)
  h.train_btb(0x1004, true, 0x2000);
  h.train_btb(0x1004, false, 0x2000);
  h.redirect(0x1004);
  CHECK(h.next_insn(o), "hysteresis visit 1");
  CHECK_EQ(o.pred_taken, 1, "ctr=10 still predicts taken after 1 NT");

  // Train not-taken again (2'b01 -> now predicts NOT taken!)
  h.train_btb(0x1004, false, 0x2000);
  h.redirect(0x1004);
  CHECK(h.next_insn(o), "hysteresis visit 2");
  CHECK_EQ(o.pred_taken, 0, "ctr=01 predicts not taken");
  CHECK(h.next_insn(o), "fallthrough insn");
  CHECK_EQ(o.pc, 0x1008, "fallthrough fetched sequentially");

  // Mispredict redirect test: redirect mid-stream to 0x2004
  h.redirect(0x2004);
  CHECK(h.next_insn(o), "mispredict redirect insn");
  CHECK_EQ(o.pc, 0x2004, "mispredict redirect exact PC");
  CHECK_EQ(o.insn, 0x00300013u | (1u << 20), "mispredict redirect exact insn");

  // RVC alias isolation: train branch at 0x1002 (same pc[5:2] as 0x1000)
  h.mem.words[0x1000] = (0x0001u << 16) | 0x0001u; // two C.NOPs
  h.redirect(0x1000, /*inv_all=*/true);
  h.train_btb(0x1002, true, 0x2000);
  CHECK(h.next_insn(o), "RVC alias check pc=0x1000");
  CHECK_EQ(o.pc, 0x1000, "RVC pc=0x1000");
  CHECK_EQ(o.pred_taken, 0, "0x1000 must NOT alias 0x1002 in BTB");
  CHECK(h.next_insn(o), "RVC alias check pc=0x1002");
  CHECK_EQ(o.pc, 0x1002, "RVC pc=0x1002");
  CHECK_EQ(o.pred_taken, 1, "0x1002 hits its own BTB entry");
  CHECK_EQ(o.pred_target, 0x2000, "0x1002 target");
  CHECK(h.next_insn(o), "RVC branch target");
  CHECK_EQ(o.pc, 0x2000, "fetched target after RVC branch");

  // 5. RAS call/return prediction (2-level nested calls!)
  h.mem.words[0x1010] = 0x00100013u; // call site A -> 0x3000 (ret 0x1014)
  h.mem.words[0x3008] = 0x00400013u; // call site B -> 0x4000 (ret 0x300C)
  h.mem.words[0x4004] = 0x00008067u; // ret from B -> pops 0x300C
  h.mem.words[0x300C] = 0x00008067u; // ret from A -> pops 0x1014

  // Train call A, call B, and ret sites (use distinct pc[5:2]!)
  // 0x1010 -> idx 4, 0x3008 -> idx 2, 0x4004 -> idx 1, 0x300C -> idx 3
  h.train_btb(0x1010, true, 0x3000, /*is_call=*/true, false);
  h.train_btb(0x3008, true, 0x4000, /*is_call=*/true, false);
  // Train ret sites (not calls, so no spurious push)
  h.train_btb(0x4004, true, 0x3000, false, /*is_ret=*/true);
  h.train_btb(0x300C, true, 0x1000, false, /*is_ret=*/true);

  // Reset RAS cleanly? Actually training calls above pushed 0x1014 then 0x300C!
  // So execute the ret chain right after redirect to 0x4004 to verify LIFO pop,
  // then do a full fresh call->call->ret->ret sequence from prediction!
  h.redirect(0x4004);
  CHECK(h.next_insn(o), "RAS ret B");
  CHECK_EQ(o.pc, 0x4004, "RAS ret B pc");
  CHECK_EQ(o.pred_taken, 1, "RAS ret B pred_taken");
  CHECK_EQ(o.pred_target, 0x300C, "RAS ret B popped 0x300C");
  CHECK(h.next_insn(o), "RAS ret A");
  CHECK_EQ(o.pc, 0x300C, "RAS ret A pc");
  CHECK_EQ(o.pred_taken, 1, "RAS ret A pred_taken");
  CHECK_EQ(o.pred_target, 0x1014, "RAS ret A popped 0x1014");

  // Fresh call->call->ret->ret driven purely by IF2 BTB/RAS prediction
  h.redirect(0x1010);
  CHECK(h.next_insn(o), "pred call A");
  CHECK_EQ(o.pc, 0x1010, "pred call A pc");
  CHECK_EQ(o.pred_taken, 1, "pred call A taken");
  CHECK_EQ(o.pred_target, 0x3000, "pred call A target");
  CHECK(h.next_insn(o), "func A insn 0"); CHECK_EQ(o.pc, 0x3000, "func A +0");
  CHECK(h.next_insn(o), "func A insn 1"); CHECK_EQ(o.pc, 0x3004, "func A +4");
  CHECK(h.next_insn(o), "pred call B");
  CHECK_EQ(o.pc, 0x3008, "pred call B pc");
  CHECK_EQ(o.pred_taken, 1, "pred call B taken");
  CHECK_EQ(o.pred_target, 0x4000, "pred call B target");
  CHECK(h.next_insn(o), "func B insn 0"); CHECK_EQ(o.pc, 0x4000, "func B +0");
  CHECK(h.next_insn(o), "pred ret B");
  CHECK_EQ(o.pc, 0x4004, "pred ret B pc");
  CHECK_EQ(o.pred_taken, 1, "pred ret B taken");
  CHECK_EQ(o.pred_target, 0x300C, "pred ret B popped 0x300C");
  CHECK(h.next_insn(o), "pred ret A");
  CHECK_EQ(o.pc, 0x300C, "pred ret A pc");
  CHECK_EQ(o.pred_taken, 1, "pred ret A taken");
  CHECK_EQ(o.pred_target, 0x1014, "pred ret A popped 0x1014");
  CHECK(h.next_insn(o), "back after call A");
  CHECK_EQ(o.pc, 0x1014, "returned to 0x1014");

  // 6. Unaligned 32-bit instruction spanning a word boundary + mixed RVC stream
  // 0x5000: [15:0]=C.ADDI x1,1 (0x0085), [31:16]=low16 of 0x12345693
  // 0x5004: [15:0]=high16 of 0x12345693, [31:16]=C.ADDI x2,2 (0x0109)
  // 0x5008: 32-bit 0xDEADB037 (LUI x0, 0xDEADB)
  const uint32_t span_insn = 0x12345693u;
  h.mem.words[0x5000] = ((span_insn & 0xFFFFu) << 16) | 0x0085u;
  h.mem.words[0x5004] = (0x0109u << 16) | ((span_insn >> 16) & 0xFFFFu);
  h.mem.words[0x5008] = 0xDEADB037u;
  h.redirect(0x5000);
  CHECK(h.next_insn(o), "mixed stream RVC 1");
  CHECK_EQ(o.pc, 0x5000, "RVC 1 pc");
  CHECK_EQ(o.insn, 0x0085u, "RVC 1 insn");
  CHECK_EQ(o.is_comp, 1, "RVC 1 is_comp");
  CHECK_EQ(o.len, 2, "RVC 1 len=2");

  CHECK(h.next_insn(o), "spanning 32-bit insn");
  CHECK_EQ(o.pc, 0x5002, "spanning pc=0x5002");
  CHECK_EQ(o.insn, span_insn, "spanning reconstructed 32-bit insn");
  CHECK_EQ(o.is_comp, 0, "spanning is_comp=0");
  CHECK_EQ(o.len, 4, "spanning len=4");

  CHECK(h.next_insn(o), "mixed stream RVC 2");
  CHECK_EQ(o.pc, 0x5006, "RVC 2 pc=0x5006");
  CHECK_EQ(o.insn, 0x0109u, "RVC 2 insn");
  CHECK_EQ(o.is_comp, 1, "RVC 2 is_comp");
  CHECK_EQ(o.len, 2, "RVC 2 len=2");

  CHECK(h.next_insn(o), "aligned 32-bit after mixed RVC");
  CHECK_EQ(o.pc, 0x5008, "aligned pc=0x5008");
  CHECK_EQ(o.insn, 0xDEADB037u, "aligned insn");
  CHECK_EQ(o.is_comp, 0, "aligned is_comp=0");

  // 7. ex_ready_i backpressure hold test
  h.redirect(0x5008);
  h.dut.ex_ready_i = 0;
  for (int i = 0; i < 20 && !h.dut.ex_valid_o; ++i) {
    h.tick();
  }
  CHECK(h.dut.ex_valid_o, "stalled fetch presents valid insn");
  const uint32_t held_pc = h.dut.ex_pc_o;
  const uint32_t held_insn = h.dut.ex_insn_o;
  for (int i = 0; i < 5; ++i) {
    h.tick();
    CHECK(h.dut.ex_valid_o, "held valid during ex_ready_i=0");
    CHECK_EQ(h.dut.ex_pc_o, held_pc, "held PC during ex_ready_i=0");
    CHECK_EQ(h.dut.ex_insn_o, held_insn, "held insn during ex_ready_i=0");
  }
  h.dut.ex_ready_i = 1;

  // 8. PMP fault check
  h.pmp_fault_en = true;
  h.pmp_fault_addr = 0x6000;
  h.redirect(0x6000);
  CHECK(h.next_insn(o), "PMP fault delivered");
  CHECK_EQ(o.pc, 0x6000, "PMP fault PC");
  CHECK_EQ(o.fault, 1, "PMP ex_fault_o=1");
  CHECK_EQ(o.fault_access, 1, "PMP ex_fault_access_o=1");
  CHECK_EQ(o.fault_addr, 0x6000, "PMP ex_fault_addr_o");
  h.pmp_fault_en = false;
}

void test_fetch_nocache() {
  FetchHarness<Vmgv_fetch_nocache> h;
  const uint32_t span_insn = 0xCAFEBAB3u; // low bits 11 -> 32-bit
  h.mem.words[0x1000] = ((span_insn & 0xFFFFu) << 16) | 0x0001u;
  h.mem.words[0x1004] = (0x0001u << 16) | ((span_insn >> 16) & 0xFFFFu);
  h.mem.wait_cycles = 1;
  h.reset(0x1000);

  FetchOut o;
  CHECK(h.next_insn(o), "nocache RVC");
  CHECK_EQ(o.pc, 0x1000, "nocache RVC pc");
  CHECK_EQ(o.is_comp, 1, "nocache RVC is_comp");

  CHECK(h.next_insn(o), "nocache spanning 32-bit");
  CHECK_EQ(o.pc, 0x1002, "nocache spanning pc");
  CHECK_EQ(o.insn, span_insn, "nocache spanning insn");
  CHECK_EQ(o.len, 4, "nocache spanning len");

  // Also test redirect with wait states
  h.mem.words[0x2000] = 0x00700093u;
  h.redirect(0x2000);
  CHECK(h.next_insn(o), "nocache redirect");
  CHECK_EQ(o.pc, 0x2000, "nocache redirect pc");
  CHECK_EQ(o.insn, 0x00700093u, "nocache redirect insn");
}

} // namespace

int main() {
  test_decode_full();
  test_decode_zcb_zcmp();
  test_decode_params();
  test_fetch_icache();
  test_fetch_nocache();

  if (g_failures != 0) {
    std::cerr << "test_mgv_fe: FAIL (" << g_failures << " failures / "
              << g_checks << " checks)\n";
    return 1;
  }
  std::cout << "test_mgv_fe: PASS (" << g_checks << " checks, 0 failures)\n";
  return 0;
}
