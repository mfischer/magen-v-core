// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Standalone Verilator verification suite for Magen V math & FPU subsystems:
//   - mgv_alu_dsp_bm (FAST_MUL=1 2-stage pipelined & FAST_MUL=0 16-cycle radix-4):
//       * RV32I ALU + Branch comparator
//       * Every Zba / Zbb / Zbs op in rv_isa_pkg::rv_bm_op_e + edge cases
//       * RV32M MUL/MULH/MULHSU/MULHU (timing, flush, back-to-back, corners)
//       * RV32M DIV/DIVU/REM/REMU (magen_v_div corners & random)
//   - mgv_fpu_wrap (FPU_EN=1, ECC_EN=0 and FPU_EN=0):
//       * FLW writeback / FSW read port + fp_dirty_o
//       * CSR_FFLAGS / CSR_FRM / CSR_FCSR read/write masking
//       * Every RV32F op in rv_isa_pkg::rv_fp_op_e
//       * All 5 rounding modes (RNE/RTZ/RDN/RUP/RMM) static & dynamic
//       * Illegal rm/frm (5/6/7) detection on rounding ops only
//       * Canonical qNaN 0x7FC00000 & IEEE 754 sticky flags {NV,DZ,OF,UF,NX}
//       * FPU_EN=0 clean tie-off verification

#include <cfenv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>

#include "verilated.h"
#include "Vmgv_alu_dsp_bm.h"
#include "Vmgv_alu_dsp_bm_iter.h"
#include "Vmgv_fpu_wrap.h"
#include "Vmgv_fpu_wrap_off.h"

namespace {

int g_checks = 0;
int g_fails  = 0;

void check_eq32(const char* name, uint32_t got, uint32_t exp) {
  g_checks++;
  if (got != exp) {
    std::fprintf(stderr, "FAIL [%s]: got=0x%08x exp=0x%08x\n", name, got, exp);
    g_fails++;
  }
}

void check_true(const char* name, bool cond) {
  g_checks++;
  if (!cond) {
    std::fprintf(stderr, "FAIL [%s]: condition was false\n", name);
    g_fails++;
  }
}

uint32_t f2u(float f) {
  uint32_t u = 0;
  std::memcpy(&u, &f, sizeof(u));
  return u;
}

float u2f(uint32_t u) {
  float f = 0.0f;
  std::memcpy(&f, &u, sizeof(f));
  return f;
}

// rv_isa_pkg enum values
enum RvAluOp : uint8_t {
  RV_ALU_ADD = 0, RV_ALU_SUB = 1, RV_ALU_SLT = 2, RV_ALU_SLTU = 3,
  RV_ALU_XOR = 4, RV_ALU_OR = 5, RV_ALU_AND = 6, RV_ALU_SLL = 7,
  RV_ALU_SRL = 8, RV_ALU_SRA = 9, RV_ALU_LUI = 10, RV_ALU_AUIPC = 11
};

enum RvBrOp : uint8_t {
  RV_BR_NONE = 0, RV_BR_EQ = 1, RV_BR_NE = 2, RV_BR_LT = 3, RV_BR_GE = 4,
  RV_BR_LTU = 5, RV_BR_GEU = 6, RV_BR_JAL = 7, RV_BR_JALR = 8
};

enum RvMulOp : uint8_t {
  RV_MUL_NONE = 0, RV_MUL = 1, RV_MULH = 2, RV_MULHSU = 3, RV_MULHU = 4
};

enum RvDivOp : uint8_t {
  RV_DIV_NONE = 0, RV_DIV = 1, RV_DIVU = 2, RV_REM = 3, RV_REMU = 4
};

enum RvBmOp : uint8_t {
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

enum RvFpOp : uint8_t {
  RV_FP_OP_NONE = 0,
  RV_FP_OP_FLW = 1, RV_FP_OP_FSW = 2,
  RV_FP_OP_FMADD = 3, RV_FP_OP_FMSUB = 4, RV_FP_OP_FNMSUB = 5, RV_FP_OP_FNMADD = 6,
  RV_FP_OP_FADD = 7, RV_FP_OP_FSUB = 8, RV_FP_OP_FMUL = 9,
  RV_FP_OP_FDIV = 10, RV_FP_OP_FSQRT = 11,
  RV_FP_OP_FSGNJ = 12, RV_FP_OP_FSGNJN = 13, RV_FP_OP_FSGNJX = 14,
  RV_FP_OP_FMIN = 15, RV_FP_OP_FMAX = 16,
  RV_FP_OP_FCVT_W_S = 17, RV_FP_OP_FCVT_WU_S = 18, RV_FP_OP_FMV_X_W = 19,
  RV_FP_OP_FEQ = 20, RV_FP_OP_FLT = 21, RV_FP_OP_FLE = 22,
  RV_FP_OP_FCLASS = 23,
  RV_FP_OP_FCVT_S_W = 24, RV_FP_OP_FCVT_S_WU = 25, RV_FP_OP_FMV_W_X = 26
};

constexpr uint16_t CSR_FFLAGS = 0x001;
constexpr uint16_t CSR_FRM    = 0x002;
constexpr uint16_t CSR_FCSR   = 0x003;

constexpr uint8_t RM_RNE = 0;
constexpr uint8_t RM_RTZ = 1;
constexpr uint8_t RM_RDN = 2;
constexpr uint8_t RM_RUP = 3;
constexpr uint8_t RM_RMM = 4;
constexpr uint8_t RM_DYN = 7;

constexpr uint8_t FF_NX = 1U << 0;
constexpr uint8_t FF_UF = 1U << 1;
constexpr uint8_t FF_OF = 1U << 2;
constexpr uint8_t FF_DZ = 1U << 3;
constexpr uint8_t FF_NV = 1U << 4;

constexpr uint32_t FP_QNAN = 0x7FC00000U;
constexpr uint32_t FP_SNAN = 0x7F800001U;
constexpr uint32_t PINF = 0x7F800000U;
constexpr uint32_t NINF = 0xFF800000U;
constexpr uint32_t PZERO = 0x00000000U;
constexpr uint32_t NZERO = 0x80000000U;
constexpr uint32_t PSUBN = 0x00000001U;
constexpr uint32_t NSUBN = 0x80000001U;

uint32_t ref_bm(RvBmOp op, uint32_t a, uint32_t b) {
  uint32_t sh = b & 31U;
  switch (op) {
    case RV_BM_SH1ADD: return (a << 1) + b;
    case RV_BM_SH2ADD: return (a << 2) + b;
    case RV_BM_SH3ADD: return (a << 3) + b;
    case RV_BM_ANDN:   return a & ~b;
    case RV_BM_ORN:    return a | ~b;
    case RV_BM_XNOR:   return ~(a ^ b);
    case RV_BM_CLZ:    return a == 0 ? 32U : static_cast<uint32_t>(__builtin_clz(a));
    case RV_BM_CTZ:    return a == 0 ? 32U : static_cast<uint32_t>(__builtin_ctz(a));
    case RV_BM_CPOP:   return static_cast<uint32_t>(__builtin_popcount(a));
    case RV_BM_MAX:    return static_cast<int32_t>(a) > static_cast<int32_t>(b) ? a : b;
    case RV_BM_MAXU:   return a > b ? a : b;
    case RV_BM_MIN:    return static_cast<int32_t>(a) < static_cast<int32_t>(b) ? a : b;
    case RV_BM_MINU:   return a < b ? a : b;
    case RV_BM_SEXT_B: return static_cast<uint32_t>(static_cast<int32_t>(static_cast<int8_t>(a)));
    case RV_BM_SEXT_H: return static_cast<uint32_t>(static_cast<int32_t>(static_cast<int16_t>(a)));
    case RV_BM_ZEXT_H: return a & 0xFFFFU;
    case RV_BM_ROL:    return sh == 0 ? a : ((a << sh) | (a >> (32U - sh)));
    case RV_BM_ROR:    return sh == 0 ? a : ((a >> sh) | (a << (32U - sh)));
    case RV_BM_ORC_B: {
      uint32_t r = 0;
      for (int i = 0; i < 4; i++) {
        uint32_t byte = (a >> (i * 8)) & 0xFFU;
        if (byte != 0) r |= (0xFFU << (i * 8));
      }
      return r;
    }
    case RV_BM_REV8:
      return ((a & 0x000000FFU) << 24) |
             ((a & 0x0000FF00U) << 8)  |
             ((a & 0x00FF0000U) >> 8)  |
             ((a & 0xFF000000U) >> 24);
    case RV_BM_BCLR:   return a & ~(1U << sh);
    case RV_BM_BEXT:   return (a >> sh) & 1U;
    case RV_BM_BINV:   return a ^ (1U << sh);
    case RV_BM_BSET:   return a | (1U << sh);
    case RV_BM_CLMUL: {
      uint32_t acc = 0U;
      for (uint32_t i = 0U; i < 32U; ++i) {
        if ((b >> i) & 1U) acc ^= (a << i);
      }
      return acc;
    }
    case RV_BM_CLMULH: {
      uint64_t acc = 0ULL;
      for (uint32_t i = 0U; i < 32U; ++i) {
        if ((b >> i) & 1U) acc ^= (static_cast<uint64_t>(a) << i);
      }
      return static_cast<uint32_t>(acc >> 32U);
    }
    case RV_BM_CLMULR: {
      uint32_t acc = 0U;
      for (uint32_t i = 0U; i < 32U; ++i) {
        if ((a >> i) & 1U) acc ^= (b >> (31U - i));
      }
      return acc;
    }
    default:           return 0U;
  }
}

uint32_t ref_mul(RvMulOp op, uint32_t a, uint32_t b) {
  switch (op) {
    case RV_MUL:
      return static_cast<uint32_t>(static_cast<uint64_t>(a) * static_cast<uint64_t>(b));
    case RV_MULH: {
      int64_t prod = static_cast<int64_t>(static_cast<int32_t>(a)) *
                     static_cast<int64_t>(static_cast<int32_t>(b));
      return static_cast<uint32_t>(static_cast<uint64_t>(prod) >> 32);
    }
    case RV_MULHSU: {
      int64_t prod = static_cast<int64_t>(static_cast<int32_t>(a)) *
                     static_cast<int64_t>(static_cast<uint64_t>(b));
      return static_cast<uint32_t>(static_cast<uint64_t>(prod) >> 32);
    }
    case RV_MULHU: {
      uint64_t prod = static_cast<uint64_t>(a) * static_cast<uint64_t>(b);
      return static_cast<uint32_t>(prod >> 32);
    }
    default: return 0U;
  }
}

uint32_t ref_div(RvDivOp op, uint32_t a, uint32_t b) {
  switch (op) {
    case RV_DIV:
      if (b == 0) return 0xFFFFFFFFU;
      if (a == 0x80000000U && b == 0xFFFFFFFFU) return 0x80000000U;
      return static_cast<uint32_t>(static_cast<int32_t>(a) / static_cast<int32_t>(b));
    case RV_DIVU:
      if (b == 0) return 0xFFFFFFFFU;
      return a / b;
    case RV_REM:
      if (b == 0) return a;
      if (a == 0x80000000U && b == 0xFFFFFFFFU) return 0U;
      return static_cast<uint32_t>(static_cast<int32_t>(a) % static_cast<int32_t>(b));
    case RV_REMU:
      if (b == 0) return a;
      return a % b;
    default: return 0U;
  }
}

template <typename T>
void tick(T& dut) {
  dut.clk = 0;
  dut.eval();
  dut.clk = 1;
  dut.eval();
}

template <typename T>
void reset_alu_dut(T& dut) {
  dut.rst = 1;
  dut.alu_op_i = RV_ALU_ADD;
  dut.op_a_i = 0;
  dut.op_b_i = 0;
  dut.br_op_i = RV_BR_NONE;
  dut.rs1_i = 0;
  dut.rs2_i = 0;
  dut.bm_op_i = RV_BM_NONE;
  dut.mul_active_i = 0;
  dut.mul_op_i = RV_MUL_NONE;
  dut.mul_flush_i = 0;
  dut.div_active_i = 0;
  dut.div_op_i = RV_DIV_NONE;
  dut.div_flush_i = 0;
  tick(dut);
  tick(dut);
  dut.rst = 0;
  dut.eval();
}

void test_alu_bm_dsp() {
  Vmgv_alu_dsp_bm dut;
  reset_alu_dut(dut);
  std::mt19937 rng(0x4D565001U);

  // 1. RV32I ALU
  auto chk_alu = [&](const char* name, RvAluOp op, uint32_t a, uint32_t b, uint32_t exp) {
    dut.alu_op_i = op;
    dut.op_a_i = a;
    dut.op_b_i = b;
    dut.eval();
    check_eq32(name, dut.alu_res_o, exp);
  };
  chk_alu("alu_add",   RV_ALU_ADD,   0x7FFFFFFFU, 1U,          0x80000000U);
  chk_alu("alu_sub",   RV_ALU_SUB,   0x00000000U, 1U,          0xFFFFFFFFU);
  chk_alu("alu_slt1",  RV_ALU_SLT,   0x80000000U, 0x7FFFFFFFU, 1U);
  chk_alu("alu_slt0",  RV_ALU_SLT,   10U,         0xFFFFFFF0U, 0U);
  chk_alu("alu_sltu1", RV_ALU_SLTU,  10U,         0xFFFFFFF0U, 1U);
  chk_alu("alu_xor",   RV_ALU_XOR,   0xA5A5A5A5U, 0x5A5A5A5AU, 0xFFFFFFFFU);
  chk_alu("alu_or",    RV_ALU_OR,    0x0F0F0000U, 0x0000F0F0U, 0x0F0FF0F0U);
  chk_alu("alu_and",   RV_ALU_AND,   0xFFFF00FFU, 0x00FF0F0FU, 0x00FF000FU);
  chk_alu("alu_sll",   RV_ALU_SLL,   0x00000001U, 31U,         0x80000000U);
  chk_alu("alu_srl",   RV_ALU_SRL,   0x80000000U, 31U,         0x00000001U);
  chk_alu("alu_sra",   RV_ALU_SRA,   0x80000000U, 31U,         0xFFFFFFFFU);
  chk_alu("alu_lui",   RV_ALU_LUI,   0xDEADBEEFU, 0x12345000U, 0x12345000U);
  chk_alu("alu_auipc", RV_ALU_AUIPC, 0x00001000U, 0x00020000U, 0x00021000U);

  // 2. Branch comparator
  auto chk_br = [&](const char* name, RvBrOp op, uint32_t a, uint32_t b, bool exp) {
    dut.br_op_i = op;
    dut.rs1_i = a;
    dut.rs2_i = b;
    dut.eval();
    check_true(name, static_cast<bool>(dut.br_taken_o) == exp);
  };
  chk_br("br_none", RV_BR_NONE, 0, 0, false);
  chk_br("br_eq1",  RV_BR_EQ,   0x1234, 0x1234, true);
  chk_br("br_eq0",  RV_BR_EQ,   0x1234, 0x1235, false);
  chk_br("br_ne1",  RV_BR_NE,   0x1234, 0x1235, true);
  chk_br("br_lt1",  RV_BR_LT,   0xFFFFFFFFU, 1U, true);
  chk_br("br_lt0",  RV_BR_LT,   1U, 0xFFFFFFFFU, false);
  chk_br("br_ge1",  RV_BR_GE,   1U, 0xFFFFFFFFU, true);
  chk_br("br_ltu1", RV_BR_LTU,  1U, 0xFFFFFFFFU, true);
  chk_br("br_geu1", RV_BR_GEU,  0xFFFFFFFFU, 1U, true);
  chk_br("br_jal",  RV_BR_JAL,  0, 0, true);
  chk_br("br_jalr", RV_BR_JALR, 0, 0, true);

  // 3. Zba / Zbb / Zbs bitmanip: directed edge cases + random fuzz
  const uint32_t edges[] = {
      0x00000000U, 0x00000001U, 0x0000007FU, 0x00000080U,
      0x00007FFFU, 0x00008000U, 0x00010000U, 0x7FFFFFFFU,
      0x80000000U, 0x80000001U, 0xFFFFFFFEU, 0xFFFFFFFFU,
      0x010080FFU, 0x01020304U, 0xDEADBEEFU, 0xAAAAAAAAU,
      0x0000001FU, 0xFFFFFFE5U, 0x12345678U, 0x00FF0000U
  };

  for (int op_i = RV_BM_NONE; op_i <= RV_BM_CLMULR; op_i++) {
    RvBmOp op = static_cast<RvBmOp>(op_i);
    for (uint32_t a : edges) {
      for (uint32_t b : edges) {
        dut.bm_op_i = op;
        dut.rs1_i = a;
        dut.op_b_i = b;
        dut.eval();
        char msg[64];
        std::snprintf(msg, sizeof(msg), "bm_op%d_%08x_%08x", op_i, a, b);
        check_eq32(msg, dut.bm_res_o, ref_bm(op, a, b));
      }
    }
    for (int k = 0; k < 20; k++) {
      uint32_t a = rng();
      uint32_t b = rng();
      dut.bm_op_i = op;
      dut.rs1_i = a;
      dut.op_b_i = b;
      dut.eval();
      check_eq32("bm_rand", dut.bm_res_o, ref_bm(op, a, b));
    }
  }
  dut.bm_op_i = RV_BM_NONE;

  // 4. FAST_MUL=1: 2-stage pipelined multiplier timing + corners + flush + back-to-back
  const uint32_t mcorners[] = {
      0x00000000U, 0x00000001U, 0xFFFFFFFFU, 0x80000000U,
      0x7FFFFFFFU, 0x00010000U, 0x0000FFFFU, 0x12345678U, 0xFEDCBA98U
  };
  for (int mop_i = RV_MUL; mop_i <= RV_MULHU; mop_i++) {
    RvMulOp mop = static_cast<RvMulOp>(mop_i);
    for (uint32_t a : mcorners) {
      for (uint32_t b : mcorners) {
        dut.mul_active_i = 1;
        dut.mul_op_i = mop;
        dut.mul_flush_i = 0;
        dut.rs1_i = a;
        dut.rs2_i = b;
        dut.eval();
        // Stage 1: busy=1, done=0
        check_true("dsp_mul_s1_busy", dut.mul_busy_o == 1);
        check_true("dsp_mul_s1_not_done", dut.mul_done_o == 0);
        tick(dut);
        // Stage 2: busy=0, done=1, exact result
        check_true("dsp_mul_s2_not_busy", dut.mul_busy_o == 0);
        check_true("dsp_mul_s2_done", dut.mul_done_o == 1);
        check_eq32("dsp_mul_res", dut.mul_res_o, ref_mul(mop, a, b));
        tick(dut); // Advance cleanly (back-to-back capable!)
      }
    }
  }
  // Test flush during stage 1
  dut.mul_active_i = 1;
  dut.mul_op_i = RV_MULH;
  dut.rs1_i = 0x12345678U;
  dut.rs2_i = 0x9ABCDEF0U;
  dut.eval();
  check_true("dsp_mul_flush_pre_busy", dut.mul_busy_o == 1);
  dut.mul_flush_i = 1;
  dut.eval();
  check_true("dsp_mul_flush_comb_clr", dut.mul_busy_o == 0 && dut.mul_done_o == 0);
  tick(dut);
  dut.mul_flush_i = 0;
  dut.mul_active_i = 0;
  dut.mul_op_i = RV_MUL_NONE;
  dut.eval();
  check_true("dsp_mul_flush_post_idle", dut.mul_busy_o == 0 && dut.mul_done_o == 0);

  // Random fuzz on FAST_MUL=1
  for (int i = 0; i < 60; i++) {
    RvMulOp mop = static_cast<RvMulOp>(RV_MUL + (i % 4));
    uint32_t a = rng();
    uint32_t b = rng();
    dut.mul_active_i = 1;
    dut.mul_op_i = mop;
    dut.rs1_i = a;
    dut.rs2_i = b;
    dut.eval();
    check_true("dsp_mul_rnd_busy", dut.mul_busy_o == 1);
    tick(dut);
    check_true("dsp_mul_rnd_done", dut.mul_done_o == 1);
    check_eq32("dsp_mul_rnd_res", dut.mul_res_o, ref_mul(mop, a, b));
    tick(dut);
  }
  dut.mul_active_i = 0;
  dut.mul_op_i = RV_MUL_NONE;

  // 5. Divider (magen_v_div)
  const uint32_t dcorners[][2] = {
      {100U, 0U}, {0x80000000U, 0U}, {0U, 0U},
      {0x80000000U, 0xFFFFFFFFU},
      {0xFFFFFFFFU, 0xFFFFFFFFU},
      {0xFFFFFFF9U, 3U},   // -7 / 3 = -2 rem -1
      {7U, 0xFFFFFFFDU},   // 7 / -3 = -2 rem +1
      {0xFFFFFFF9U, 0xFFFFFFFDU}, // -7 / -3 = +2 rem -1
      {5U, 100U},
      {0x80000000U, 2U},
      {0xFFFFFFFFU, 2U},
      {0x12345678U, 0x00001234U}
  };
  for (int dop_i = RV_DIV; dop_i <= RV_REMU; dop_i++) {
    RvDivOp dop = static_cast<RvDivOp>(dop_i);
    for (auto& pair : dcorners) {
      dut.div_active_i = 1;
      dut.div_op_i = dop;
      dut.rs1_i = pair[0];
      dut.rs2_i = pair[1];
      int cycles = 0;
      do {
        tick(dut);
        cycles++;
      } while (!dut.div_done_o && cycles < 30);
      check_true("div_done_timeout", dut.div_done_o == 1);
      check_eq32("div_res", dut.div_res_o, ref_div(dop, pair[0], pair[1]));
      dut.div_active_i = 0;
      dut.div_op_i = RV_DIV_NONE;
      tick(dut);
    }
  }
  for (int i = 0; i < 40; i++) {
    RvDivOp dop = static_cast<RvDivOp>(RV_DIV + (i % 4));
    uint32_t a = rng();
    uint32_t b = (i % 7 == 0) ? (rng() & 0xFFU) : rng();
    dut.div_active_i = 1;
    dut.div_op_i = dop;
    dut.rs1_i = a;
    dut.rs2_i = b;
    int cycles = 0;
    do {
      tick(dut);
      cycles++;
    } while (!dut.div_done_o && cycles < 30);
    check_true("div_rnd_done", dut.div_done_o == 1);
    check_eq32("div_rnd_res", dut.div_res_o, ref_div(dop, a, b));
    dut.div_active_i = 0;
    dut.div_op_i = RV_DIV_NONE;
    tick(dut);
  }
}

void test_iter_mul() {
  Vmgv_alu_dsp_bm_iter dut;
  reset_alu_dut(dut);
  std::mt19937 rng(0x4D565002U);

  const uint32_t corners[] = {
      0x00000000U, 0x00000001U, 0xFFFFFFFFU, 0x80000000U, 0x7FFFFFFFU, 0x12345678U
  };
  for (int mop_i = RV_MUL; mop_i <= RV_MULHU; mop_i++) {
    RvMulOp mop = static_cast<RvMulOp>(mop_i);
    for (uint32_t a : corners) {
      for (uint32_t b : corners) {
        dut.mul_active_i = 1;
        dut.mul_op_i = mop;
        dut.rs1_i = a;
        dut.rs2_i = b;
        int cycles = 0;
        do {
          tick(dut);
          cycles++;
        } while (!dut.mul_done_o && cycles < 25);
        check_true("iter_mul_done", dut.mul_done_o == 1);
        check_eq32("iter_mul_cycles", static_cast<uint32_t>(cycles), 17U);
        check_eq32("iter_mul_res", dut.mul_res_o, ref_mul(mop, a, b));
        dut.mul_active_i = 0;
        dut.mul_op_i = RV_MUL_NONE;
        tick(dut);
      }
    }
  }
  for (int i = 0; i < 20; i++) {
    RvMulOp mop = static_cast<RvMulOp>(RV_MUL + (i % 4));
    uint32_t a = rng();
    uint32_t b = rng();
    dut.mul_active_i = 1;
    dut.mul_op_i = mop;
    dut.rs1_i = a;
    dut.rs2_i = b;
    int cycles = 0;
    do {
      tick(dut);
      cycles++;
    } while (!dut.mul_done_o && cycles < 25);
    check_true("iter_mul_rnd_done", dut.mul_done_o == 1);
    check_eq32("iter_mul_rnd_res", dut.mul_res_o, ref_mul(mop, a, b));
    dut.mul_active_i = 0;
    dut.mul_op_i = RV_MUL_NONE;
    tick(dut);
  }
}

void fpu_idle(Vmgv_fpu_wrap& dut) {
  dut.fp_active_i = 0;
  dut.fp_op_i = RV_FP_OP_NONE;
  dut.fp_rm_i = RM_RNE;
  dut.fp_flush_i = 0;
  dut.fp_rs1_addr_i = 0;
  dut.fp_rs2_addr_i = 0;
  dut.fp_rs3_addr_i = 0;
  dut.fp_rd_addr_i = 0;
  dut.int_rs1_i = 0;
  dut.fp_lsu_we_i = 0;
  dut.fp_lsu_waddr_i = 0;
  dut.fp_lsu_wdata_i = 0;
  dut.fcsr_wr_en_i = 0;
  dut.fcsr_wr_addr_i = 0;
  dut.fcsr_wr_wdata_i = 0;
}

void fpu_flw(Vmgv_fpu_wrap& dut, uint8_t rd, uint32_t val) {
  fpu_idle(dut);
  dut.fp_lsu_we_i = 1;
  dut.fp_lsu_waddr_i = rd;
  dut.fp_lsu_wdata_i = val;
  dut.eval();
  check_true("fpu_flw_dirty", dut.fp_dirty_o == 1);
  tick(dut);
  fpu_idle(dut);
  dut.eval();
}

uint32_t fpu_fsw(Vmgv_fpu_wrap& dut, uint8_t rs2) {
  fpu_idle(dut);
  dut.fp_rs2_addr_i = rs2;
  dut.eval();
  check_true("fpu_fsw_clean", dut.fp_dirty_o == 0);
  return dut.fp_rs2_data_o;
}

void fpu_csr_wr(Vmgv_fpu_wrap& dut, uint16_t addr, uint32_t val) {
  fpu_idle(dut);
  dut.fcsr_wr_en_i = 1;
  dut.fcsr_wr_addr_i = addr;
  dut.fcsr_wr_wdata_i = val;
  dut.eval();
  check_true("fpu_csr_wr_dirty", dut.fp_dirty_o == 1);
  tick(dut);
  fpu_idle(dut);
  dut.eval();
}

struct FpuResult {
  bool     done;
  bool     rm_illegal;
  bool     int_we;
  bool     rd_we;
  bool     dirty;
  uint32_t int_res;
  uint32_t rd_data;
  uint32_t fcsr;
};

FpuResult fpu_exec(Vmgv_fpu_wrap& dut, RvFpOp op, uint8_t rd,
                   uint8_t rs1, uint8_t rs2, uint8_t rs3,
                   uint8_t rm, uint32_t int_rs1 = 0) {
  fpu_idle(dut);
  dut.fp_active_i = 1;
  dut.fp_op_i = op;
  dut.fp_rd_addr_i = rd;
  dut.fp_rs1_addr_i = rs1;
  dut.fp_rs2_addr_i = rs2;
  dut.fp_rs3_addr_i = rs3;
  dut.fp_rm_i = rm;
  dut.int_rs1_i = int_rs1;
  dut.eval();

  FpuResult res{};
  if (dut.rm_illegal_o) {
    res.done = false;
    res.rm_illegal = true;
    res.dirty = (dut.fp_dirty_o != 0);
    res.fcsr = dut.fcsr_o;
    tick(dut);
    fpu_idle(dut);
    dut.eval();
    return res;
  }

  int cycles = 0;
  while (!dut.fp_done_o && cycles < 50) {
    tick(dut);
    cycles++;
  }
  res.done = (dut.fp_done_o != 0);
  res.rm_illegal = (dut.rm_illegal_o != 0);
  res.int_we = (dut.fp_int_we_o != 0);
  res.rd_we = (dut.fp_rd_we_o != 0);
  res.dirty = (dut.fp_dirty_o != 0);
  res.int_res = dut.fp_int_res_o;
  res.rd_data = dut.fp_rd_data_o;
  tick(dut); // commit writeback & fflags
  fpu_idle(dut);
  dut.eval();
  res.fcsr = dut.fcsr_o;
  return res;
}

void test_fpu_wrap() {
  Vmgv_fpu_wrap dut;
  fpu_idle(dut);
  dut.rst = 1;
  tick(dut);
  tick(dut);
  dut.rst = 0;
  dut.eval();

  check_eq32("fpu_reset_fcsr", dut.fcsr_o, 0U);
  check_true("fpu_reset_ecc", dut.ecc_sbe_o == 0 && dut.ecc_dbe_o == 0);

  // 1. FLW / FSW + dirty pulse
  fpu_flw(dut, 1, f2u(1.5f));
  fpu_flw(dut, 2, f2u(2.25f));
  fpu_flw(dut, 3, f2u(-4.0f));
  check_eq32("fsw_f1", fpu_fsw(dut, 1), f2u(1.5f));
  check_eq32("fsw_f2", fpu_fsw(dut, 2), f2u(2.25f));
  check_eq32("fsw_f3", fpu_fsw(dut, 3), f2u(-4.0f));

  // 2. CSR_FFLAGS / CSR_FRM / CSR_FCSR masking & partial writes
  fpu_csr_wr(dut, CSR_FCSR, 0xFFFFF0A5U); // frm=5, fflags=0x05
  check_eq32("fcsr_mask", dut.fcsr_o, 0xA5U);
  fpu_csr_wr(dut, CSR_FFLAGS, 0xFFFFFF12U); // preserve frm=5, fflags=0x12
  check_eq32("fflags_wr", dut.fcsr_o, 0xB2U);
  fpu_csr_wr(dut, CSR_FRM, 0xFFFFFF03U); // frm=3, preserve fflags=0x12
  check_eq32("frm_wr", dut.fcsr_o, 0x72U);
  // Non-FCSR address must not dirty or modify
  fpu_idle(dut);
  dut.fcsr_wr_en_i = 1;
  dut.fcsr_wr_addr_i = 0x300;
  dut.fcsr_wr_wdata_i = 0xFF;
  dut.eval();
  check_true("fpu_non_fcsr_clean", dut.fp_dirty_o == 0);
  tick(dut);
  fpu_idle(dut);
  dut.eval();
  check_eq32("fcsr_unchanged", dut.fcsr_o, 0x72U);
  fpu_csr_wr(dut, CSR_FCSR, 0U);

  // 3. FMV.W.X and FMV.X.W (including sNaN bit preservation)
  auto r = fpu_exec(dut, RV_FP_OP_FMV_W_X, 4, 0, 0, 0, 0, FP_SNAN);
  check_true("fmv_w_x_done_dirty", r.done && r.rd_we && !r.int_we && r.dirty);
  check_eq32("fmv_w_x_rf", fpu_fsw(dut, 4), FP_SNAN);
  r = fpu_exec(dut, RV_FP_OP_FMV_X_W, 0, 4, 0, 0, 0);
  check_true("fmv_x_w_done_clean", r.done && r.int_we && !r.rd_we && !r.dirty);
  check_eq32("fmv_x_w_res", r.int_res, FP_SNAN);

  // 4. FSGNJ / FSGNJN / FSGNJX
  fpu_flw(dut, 5, f2u(3.5f));
  fpu_flw(dut, 6, f2u(-7.0f));
  r = fpu_exec(dut, RV_FP_OP_FSGNJ, 7, 5, 6, 0, 0);
  check_eq32("fsgnj", fpu_fsw(dut, 7), f2u(-3.5f));
  r = fpu_exec(dut, RV_FP_OP_FSGNJN, 7, 5, 6, 0, 0);
  check_eq32("fsgnjn", fpu_fsw(dut, 7), f2u(3.5f));
  r = fpu_exec(dut, RV_FP_OP_FSGNJX, 7, 6, 6, 0, 0);
  check_eq32("fsgnjx", fpu_fsw(dut, 7), f2u(7.0f));

  // 5. FCLASS (all 10 classes)
  const struct { uint32_t val; uint32_t cls; } fcls[] = {
      {NINF, 1U << 0}, {f2u(-1.0f), 1U << 1}, {NSUBN, 1U << 2}, {NZERO, 1U << 3},
      {PZERO, 1U << 4}, {PSUBN, 1U << 5}, {f2u(1.0f), 1U << 6}, {PINF, 1U << 7},
      {FP_SNAN, 1U << 8}, {FP_QNAN, 1U << 9}
  };
  for (int i = 0; i < 10; i++) {
    fpu_flw(dut, 8, fcls[i].val);
    r = fpu_exec(dut, RV_FP_OP_FCLASS, 0, 8, 0, 0, 0);
    check_true("fclass_int_clean", r.done && r.int_we && !r.dirty);
    check_eq32("fclass_val", r.int_res, fcls[i].cls);
  }

  // 6. FEQ / FLT / FLE
  fpu_csr_wr(dut, CSR_FCSR, 0U);
  fpu_flw(dut, 10, PZERO);
  fpu_flw(dut, 11, NZERO);
  fpu_flw(dut, 12, FP_QNAN);
  fpu_flw(dut, 13, FP_SNAN);
  r = fpu_exec(dut, RV_FP_OP_FEQ, 0, 10, 11, 0, 0);
  check_eq32("feq_p0_n0", r.int_res, 1U);
  check_true("feq_p0_n0_clean", !r.dirty && r.fcsr == 0);
  r = fpu_exec(dut, RV_FP_OP_FEQ, 0, 12, 10, 0, 0);
  check_eq32("feq_qnan", r.int_res, 0U);
  check_eq32("feq_qnan_ff", r.fcsr, 0U);
  r = fpu_exec(dut, RV_FP_OP_FEQ, 0, 13, 10, 0, 0);
  check_eq32("feq_snan", r.int_res, 0U);
  check_eq32("feq_snan_nv", r.fcsr, FF_NV);
  check_true("feq_snan_dirty", r.dirty);

  fpu_csr_wr(dut, CSR_FCSR, 0U);
  r = fpu_exec(dut, RV_FP_OP_FLT, 0, 12, 10, 0, 0);
  check_eq32("flt_qnan_nv", r.fcsr, FF_NV);
  fpu_csr_wr(dut, CSR_FCSR, 0U);
  r = fpu_exec(dut, RV_FP_OP_FLE, 0, 10, 11, 0, 0);
  check_eq32("fle_p0_n0", r.int_res, 1U);
  r = fpu_exec(dut, RV_FP_OP_FLE, 0, 12, 10, 0, 0);
  check_eq32("fle_qnan_nv", r.fcsr, FF_NV);

  // 7. FMIN / FMAX
  fpu_csr_wr(dut, CSR_FCSR, 0U);
  r = fpu_exec(dut, RV_FP_OP_FMIN, 14, 10, 11, 0, 0);
  check_eq32("fmin_p0_n0", fpu_fsw(dut, 14), NZERO);
  r = fpu_exec(dut, RV_FP_OP_FMAX, 14, 10, 11, 0, 0);
  check_eq32("fmax_p0_n0", fpu_fsw(dut, 14), PZERO);
  r = fpu_exec(dut, RV_FP_OP_FMIN, 14, 12, 1, 0, 0);
  check_eq32("fmin_qnan_num", fpu_fsw(dut, 14), f2u(1.5f));
  r = fpu_exec(dut, RV_FP_OP_FMAX, 14, 12, 13, 0, 0);
  check_eq32("fmax_nan_nan", fpu_fsw(dut, 14), FP_QNAN);
  check_eq32("fmax_snan_nv", r.fcsr, FF_NV);

  // 8. FADD / FSUB / FMUL / FMADD / FMSUB / FNMSUB / FNMADD
  fpu_csr_wr(dut, CSR_FCSR, 0U);
  fpu_flw(dut, 1, f2u(1.5f));
  fpu_flw(dut, 2, f2u(2.5f));
  fpu_flw(dut, 3, f2u(0.75f));
  r = fpu_exec(dut, RV_FP_OP_FADD, 15, 1, 2, 0, RM_RNE);
  check_eq32("fadd", fpu_fsw(dut, 15), f2u(4.0f));
  r = fpu_exec(dut, RV_FP_OP_FSUB, 15, 1, 2, 0, RM_RNE);
  check_eq32("fsub", fpu_fsw(dut, 15), f2u(-1.0f));
  r = fpu_exec(dut, RV_FP_OP_FMUL, 15, 1, 2, 0, RM_RNE);
  check_eq32("fmul", fpu_fsw(dut, 15), f2u(3.75f));

  // Verify exact single-rounding FMA mapping
  // FMADD: +(1.5 * 2.5) + 0.75 = +4.5
  r = fpu_exec(dut, RV_FP_OP_FMADD, 15, 1, 2, 3, RM_RNE);
  check_eq32("fmadd", fpu_fsw(dut, 15), f2u(4.5f));
  // FMSUB: +(1.5 * 2.5) - 0.75 = +3.0
  r = fpu_exec(dut, RV_FP_OP_FMSUB, 15, 1, 2, 3, RM_RNE);
  check_eq32("fmsub", fpu_fsw(dut, 15), f2u(3.0f));
  // FNMSUB: -(1.5 * 2.5) + 0.75 = -3.0
  r = fpu_exec(dut, RV_FP_OP_FNMSUB, 15, 1, 2, 3, RM_RNE);
  check_eq32("fnmsub", fpu_fsw(dut, 15), f2u(-3.0f));
  // FNMADD: -(1.5 * 2.5) - 0.75 = -4.5
  r = fpu_exec(dut, RV_FP_OP_FNMADD, 15, 1, 2, 3, RM_RNE);
  check_eq32("fnmadd", fpu_fsw(dut, 15), f2u(-4.5f));

  // Single-rounding test: (1 + 2^-23) * (1 + 2^-23) - 1 = 2^-22 + 2^-46 != double-rounded
  fpu_flw(dut, 1, 0x3F800001U); // 1.0f + 2^-23
  fpu_flw(dut, 3, f2u(1.0f));
  r = fpu_exec(dut, RV_FP_OP_FMSUB, 15, 1, 1, 3, RM_RNE);
  check_eq32("fmsub_exact_fma", fpu_fsw(dut, 15), f2u(std::fmaf(u2f(0x3F800001U), u2f(0x3F800001U), -1.0f)));

  // 0 * Inf -> canonical qNaN + NV
  fpu_csr_wr(dut, CSR_FCSR, 0U);
  fpu_flw(dut, 1, PZERO);
  fpu_flw(dut, 2, PINF);
  r = fpu_exec(dut, RV_FP_OP_FMUL, 15, 1, 2, 0, RM_RNE);
  check_eq32("fmul_0_inf_qnan", fpu_fsw(dut, 15), FP_QNAN);
  check_eq32("fmul_0_inf_nv", r.fcsr, FF_NV);

  // 9. FDIV / FSQRT
  fpu_csr_wr(dut, CSR_FCSR, 0U);
  fpu_flw(dut, 1, f2u(1.0f));
  fpu_flw(dut, 2, f2u(3.0f));
  r = fpu_exec(dut, RV_FP_OP_FDIV, 16, 1, 2, 0, RM_RNE);
  check_eq32("fdiv_1_3", fpu_fsw(dut, 16), f2u(1.0f / 3.0f));
  check_eq32("fdiv_1_3_nx", r.fcsr, FF_NX);

  fpu_csr_wr(dut, CSR_FCSR, 0U);
  fpu_flw(dut, 2, PZERO);
  r = fpu_exec(dut, RV_FP_OP_FDIV, 16, 1, 2, 0, RM_RNE);
  check_eq32("fdiv_1_0_inf", fpu_fsw(dut, 16), PINF);
  check_eq32("fdiv_1_0_dz", r.fcsr, FF_DZ);

  fpu_csr_wr(dut, CSR_FCSR, 0U);
  fpu_flw(dut, 1, f2u(2.0f));
  r = fpu_exec(dut, RV_FP_OP_FSQRT, 16, 1, 0, 0, RM_RNE);
  check_eq32("fsqrt_2", fpu_fsw(dut, 16), f2u(std::sqrt(2.0f)));
  check_eq32("fsqrt_2_nx", r.fcsr, FF_NX);

  fpu_csr_wr(dut, CSR_FCSR, 0U);
  fpu_flw(dut, 1, f2u(-1.0f));
  r = fpu_exec(dut, RV_FP_OP_FSQRT, 16, 1, 0, 0, RM_RNE);
  check_eq32("fsqrt_neg_qnan", fpu_fsw(dut, 16), FP_QNAN);
  check_eq32("fsqrt_neg_nv", r.fcsr, FF_NV);

  fpu_csr_wr(dut, CSR_FCSR, 0U);
  fpu_flw(dut, 1, NZERO);
  r = fpu_exec(dut, RV_FP_OP_FSQRT, 16, 1, 0, 0, RM_RNE);
  check_eq32("fsqrt_n0", fpu_fsw(dut, 16), NZERO);
  check_eq32("fsqrt_n0_ff", r.fcsr, 0U);

  // 10. All 5 rounding modes (static AND dynamic) on FCVT.W.S (+2.5 and -2.5)
  const uint32_t exp_p25[5] = {2U, 2U, 2U, 3U, 3U}; // RNE=2, RTZ=2, RDN=2, RUP=3, RMM=3
  const uint32_t exp_n25[5] = {
      static_cast<uint32_t>(-2), static_cast<uint32_t>(-2),
      static_cast<uint32_t>(-3), static_cast<uint32_t>(-2),
      static_cast<uint32_t>(-3)
  };
  fpu_flw(dut, 20, f2u(2.5f));
  fpu_flw(dut, 21, f2u(-2.5f));
  for (uint8_t rm = 0; rm < 5; rm++) {
    fpu_csr_wr(dut, CSR_FCSR, 0U);
    r = fpu_exec(dut, RV_FP_OP_FCVT_W_S, 0, 20, 0, 0, rm);
    check_eq32("fcvt_w_s_p25_stat", r.int_res, exp_p25[rm]);
    check_eq32("fcvt_w_s_p25_nx", r.fcsr, FF_NX);

    // Dynamic rm via fcsr.frm
    fpu_csr_wr(dut, CSR_FCSR, static_cast<uint32_t>(rm) << 5);
    r = fpu_exec(dut, RV_FP_OP_FCVT_W_S, 0, 21, 0, 0, RM_DYN);
    check_eq32("fcvt_w_s_n25_dyn", r.int_res, exp_n25[rm]);
    check_eq32("fcvt_w_s_n25_nx", r.fcsr & 0x1FU, FF_NX);
  }

  // All 5 rounding modes on FCVT.S.W with exact tie (0x01000001 = 2^24 + 1, lsb=0, tie)
  // RNE -> 0x4B800000 (2^24), RTZ -> 0x4B800000, RDN -> 0x4B800000,
  // RUP -> 0x4B800001 (2^24 + 2), RMM -> 0x4B800001 (ties away!)
  const uint32_t exp_i2f_tie[5] = {
      0x4B800000U, 0x4B800000U, 0x4B800000U, 0x4B800001U, 0x4B800001U
  };
  for (uint8_t rm = 0; rm < 5; rm++) {
    fpu_csr_wr(dut, CSR_FCSR, 0U);
    r = fpu_exec(dut, RV_FP_OP_FCVT_S_W, 22, 0, 0, 0, rm, 0x01000001U);
    check_eq32("fcvt_s_w_tie", fpu_fsw(dut, 22), exp_i2f_tie[rm]);
    check_eq32("fcvt_s_w_tie_nx", r.fcsr, FF_NX);
  }

  // FCVT.S.WU with 0xFFFFFFFF -> 2^32 (0x4F800000) under RNE
  fpu_csr_wr(dut, CSR_FCSR, 0U);
  r = fpu_exec(dut, RV_FP_OP_FCVT_S_WU, 22, 0, 0, 0, RM_RNE, 0xFFFFFFFFU);
  check_eq32("fcvt_s_wu_max", fpu_fsw(dut, 22), 0x4F800000U);
  check_eq32("fcvt_s_wu_max_nx", r.fcsr, FF_NX);

  // FCVT.W.S / FCVT.WU.S special cases: NaN, +Inf, -Inf
  fpu_csr_wr(dut, CSR_FCSR, 0U);
  fpu_flw(dut, 23, FP_QNAN);
  r = fpu_exec(dut, RV_FP_OP_FCVT_W_S, 0, 23, 0, 0, RM_RNE);
  check_eq32("fcvt_w_s_nan", r.int_res, 0x7FFFFFFFU);
  check_eq32("fcvt_w_s_nan_nv", r.fcsr, FF_NV);
  fpu_csr_wr(dut, CSR_FCSR, 0U);
  r = fpu_exec(dut, RV_FP_OP_FCVT_WU_S, 0, 23, 0, 0, RM_RNE);
  check_eq32("fcvt_wu_s_nan", r.int_res, 0xFFFFFFFFU);
  check_eq32("fcvt_wu_s_nan_nv", r.fcsr, FF_NV);
  fpu_csr_wr(dut, CSR_FCSR, 0U);
  fpu_flw(dut, 23, NINF);
  r = fpu_exec(dut, RV_FP_OP_FCVT_W_S, 0, 23, 0, 0, RM_RNE);
  check_eq32("fcvt_w_s_ninf", r.int_res, 0x80000000U);
  check_eq32("fcvt_w_s_ninf_nv", r.fcsr, FF_NV);
  fpu_csr_wr(dut, CSR_FCSR, 0U);
  r = fpu_exec(dut, RV_FP_OP_FCVT_WU_S, 0, 23, 0, 0, RM_RNE);
  check_eq32("fcvt_wu_s_ninf", r.int_res, 0U);
  check_eq32("fcvt_wu_s_ninf_nv", r.fcsr, FF_NV);

  // 11. Invalid rm (5, 6) and dynamic frm (5, 6, 7)
  fpu_flw(dut, 24, f2u(5.0f));
  fpu_csr_wr(dut, CSR_FCSR, 0U);
  for (uint8_t bad_rm : {static_cast<uint8_t>(5), static_cast<uint8_t>(6)}) {
    r = fpu_exec(dut, RV_FP_OP_FADD, 24, 1, 2, 0, bad_rm);
    check_true("bad_static_rm_ill", r.rm_illegal && !r.done && !r.dirty);
    check_eq32("bad_static_rm_preserves", fpu_fsw(dut, 24), f2u(5.0f));
  }
  for (uint8_t bad_frm : {static_cast<uint8_t>(5), static_cast<uint8_t>(6),
                          static_cast<uint8_t>(7)}) {
    fpu_csr_wr(dut, CSR_FRM, bad_frm);
    r = fpu_exec(dut, RV_FP_OP_FCVT_W_S, 0, 24, 0, 0, RM_DYN);
    check_true("bad_dyn_frm_ill", r.rm_illegal && !r.done && !r.dirty);
    // Non-rounding op must stay legal even when frm >= 5
    r = fpu_exec(dut, RV_FP_OP_FCLASS, 0, 24, 0, 0, RM_DYN);
    check_true("non_rm_op_ok_with_bad_frm", !r.rm_illegal && r.done);
  }

  // 12. FPU_EN=1 flush mid-operation
  fpu_csr_wr(dut, CSR_FCSR, 0U);
  fpu_flw(dut, 25, f2u(1.0f));
  fpu_flw(dut, 26, f2u(3.0f));
  fpu_idle(dut);
  dut.fp_active_i = 1;
  dut.fp_op_i = RV_FP_OP_FDIV;
  dut.fp_rd_addr_i = 25;
  dut.fp_rs1_addr_i = 25;
  dut.fp_rs2_addr_i = 26;
  dut.fp_rm_i = RM_RNE;
  tick(dut);
  tick(dut);
  tick(dut);
  check_true("fdiv_inflight_busy", dut.fp_busy_o == 1 && dut.fp_done_o == 0);
  dut.fp_flush_i = 1;
  dut.eval();
  check_true("fdiv_flush_comb", dut.fp_busy_o == 0 && dut.fp_done_o == 0);
  tick(dut);
  fpu_idle(dut);
  dut.eval();
  check_eq32("fdiv_flush_preserved_rd", fpu_fsw(dut, 25), f2u(1.0f));
  check_eq32("fdiv_flush_preserved_fcsr", dut.fcsr_o, 0U);

  // 13. Host rounding check on FADD with RNE/RTZ/RDN/RUP
  fpu_flw(dut, 1, f2u(1.0f));
  fpu_flw(dut, 2, 0x33800001U); // slightly above 2^-24
  const int fenvs[4] = {FE_TONEAREST, FE_TOWARDZERO, FE_DOWNWARD, FE_UPWARD};
  const uint8_t rvrms[4] = {RM_RNE, RM_RTZ, RM_RDN, RM_RUP};
  for (int m = 0; m < 4; m++) {
    std::fesetround(fenvs[m]);
    volatile float a = u2f(f2u(1.0f));
    volatile float b = u2f(0x33800001U);
    float ref = a + b;
    fpu_csr_wr(dut, CSR_FCSR, 0U);
    r = fpu_exec(dut, RV_FP_OP_FADD, 27, 1, 2, 0, rvrms[m]);
    check_eq32("fadd_host_rm", fpu_fsw(dut, 27), f2u(ref));
    check_eq32("fadd_host_rm_nx", r.fcsr, FF_NX);
  }
  std::fesetround(FE_TONEAREST);
}

void test_fpu_disabled() {
  Vmgv_fpu_wrap_off dut;
  dut.rst = 1;
  dut.fp_active_i = 0;
  dut.fp_op_i = RV_FP_OP_NONE;
  dut.fp_rm_i = 0;
  dut.fp_flush_i = 0;
  dut.fp_rs1_addr_i = 0;
  dut.fp_rs2_addr_i = 0;
  dut.fp_rs3_addr_i = 0;
  dut.fp_rd_addr_i = 0;
  dut.int_rs1_i = 0;
  dut.fp_lsu_we_i = 0;
  dut.fp_lsu_waddr_i = 0;
  dut.fp_lsu_wdata_i = 0;
  dut.fcsr_wr_en_i = 0;
  dut.fcsr_wr_addr_i = 0;
  dut.fcsr_wr_wdata_i = 0;
  tick(dut);
  dut.rst = 0;

  dut.fp_active_i = 1;
  dut.fp_op_i = RV_FP_OP_FADD;
  dut.fp_rm_i = 5;
  dut.fp_lsu_we_i = 1;
  dut.fp_lsu_waddr_i = 1;
  dut.fp_lsu_wdata_i = 0xDEADBEEFU;
  dut.fcsr_wr_en_i = 1;
  dut.fcsr_wr_addr_i = CSR_FCSR;
  dut.fcsr_wr_wdata_i = 0xFF;
  tick(dut);

  check_eq32("fpu_off_rs2", dut.fp_rs2_data_o, 0U);
  check_eq32("fpu_off_int_res", dut.fp_int_res_o, 0U);
  check_eq32("fpu_off_rd_data", dut.fp_rd_data_o, 0U);
  check_eq32("fpu_off_fcsr", dut.fcsr_o, 0U);
  check_true("fpu_off_flags",
             dut.fp_busy_o == 0 && dut.fp_done_o == 0 &&
             dut.fp_int_we_o == 0 && dut.fp_rd_we_o == 0 &&
             dut.rm_illegal_o == 0 && dut.fp_dirty_o == 0 &&
             dut.ecc_sbe_o == 0 && dut.ecc_dbe_o == 0);
}

}  // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);

  test_alu_bm_dsp();
  test_iter_mul();
  test_fpu_wrap();
  test_fpu_disabled();

  std::printf("test_mgv_math: %d/%d checks passed, %d failed\n",
              g_checks - g_fails, g_checks, g_fails);
  return (g_fails == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}
