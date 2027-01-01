// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Verilator C++ Unit Testbench for mgvl_core_top (Magen V Lite V RV32IMC).
// Compile modes:
//   - Default: CLIC, PMP_EN=1, USER_MODE_EN=1, DBG_EN=1, FAST_MUL=1 (+define+RVFI)
//   - -DTEST_MGVL_PLIC:     RV_IRQ_CTRL=1 (PLIC/CLINT direct & vectored IRQs)
//   - -DTEST_MGVL_SLOW_MUL: FAST_MUL=0 (16-cycle radix-4 multiplier)
//   - -DTEST_MGVL_FI_ECC:   FI_HARDEN_EN=1, ECC_EN=1 (--public-flat-rw)

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include "Vmgvl_core_top.h"
#include "verilated.h"
#if defined(TEST_MGVL_FI_ECC)
#include "Vmgvl_core_top___024root.h"
#endif

namespace {

constexpr uint32_t kCodeBase = 0x00000000u;
constexpr uint32_t kCodeSize = 0x00004000u;  // 16 KB
constexpr uint32_t kDataBase = 0x20000000u;
constexpr uint32_t kDataSize = 0x00004000u;  // 16 KB
constexpr uint32_t kPassAddr = 0x20003FF0u;
constexpr uint32_t kErrAddr  = 0x70000000u;  // Triggers AHB5 ERROR response

int g_checks = 0;
int g_fails  = 0;

void check_eq(uint32_t got, uint32_t exp, const char* label) {
  ++g_checks;
  if (got != exp) {
    std::cerr << "FAIL [" << label << "]: got=0x" << std::hex << got
              << " exp=0x" << exp << std::dec << "\n";
    ++g_fails;
  }
}

void check_true(bool cond, const char* label) {
  ++g_checks;
  if (!cond) {
    std::cerr << "FAIL [" << label << "]\n";
    ++g_fails;
  }
}

// ---------------------------------------------------------------------------
// Struct Pack / Unpack Helpers (matches rtl/pkg/ahb5_pkg.sv & rv_isa_pkg.sv)
// ---------------------------------------------------------------------------
struct AhbM2S {
  uint32_t haddr;
  uint8_t  htrans;
  bool     hwrite;
  uint8_t  hsize;
  uint8_t  hprot;
  uint32_t hwdata;
};

template <typename WideT>
AhbM2S unpack_ahb_m2s(const WideT& raw) {
  const uint32_t* w = reinterpret_cast<const uint32_t*>(&raw);
  AhbM2S m{};
  m.hwdata = w[0];
  m.hprot  = static_cast<uint8_t>((w[1] >> 7) & 0x7Fu);
  m.hsize  = static_cast<uint8_t>((w[1] >> 17) & 0x7u);
  m.hwrite = ((w[1] >> 20) & 1u) != 0;
  m.htrans = static_cast<uint8_t>((w[1] >> 21) & 0x3u);
  m.haddr  = ((w[2] & 0x7FFFFFu) << 9) | (w[1] >> 23);
  return m;
}

uint64_t pack_ahb_s2m(uint32_t hrdata, bool hready, bool hresp) {
  return (static_cast<uint64_t>(hrdata) << 3) |
         (static_cast<uint64_t>(hready ? 1u : 0u) << 2) |
         (static_cast<uint64_t>(hresp ? 1u : 0u) << 1);
}

uint32_t pack_clic_irq(bool valid, uint16_t id, uint8_t level, bool shv, uint8_t priv) {
  return (static_cast<uint32_t>(valid ? 1u : 0u) << 23) |
         (static_cast<uint32_t>(id & 0xFFFu) << 11) |
         (static_cast<uint32_t>(level) << 3) |
         (static_cast<uint32_t>(shv ? 1u : 0u) << 2) |
         static_cast<uint32_t>(priv & 0x3u);
}

void set_dm_req(uint64_t& out, bool halt, bool resume, bool hreset,
                bool reg_req, bool reg_wr, uint16_t reg_addr, uint32_t reg_wdata) {
  out = (static_cast<uint64_t>(halt ? 1u : 0u) << 52) |
        (static_cast<uint64_t>(resume ? 1u : 0u) << 51) |
        (static_cast<uint64_t>(hreset ? 1u : 0u) << 50) |
        (static_cast<uint64_t>(reg_req ? 1u : 0u) << 49) |
        (static_cast<uint64_t>(reg_wr ? 1u : 0u) << 48) |
        (static_cast<uint64_t>(reg_addr) << 32) |
        static_cast<uint64_t>(reg_wdata);
}

struct DmResp {
  bool     halted;
  bool     running;
  bool     havereset;
  bool     reg_ready;
  bool     reg_err;
  uint32_t reg_rdata;
};

DmResp unpack_dm_resp(uint64_t raw) {
  DmResp r{};
  r.reg_rdata = static_cast<uint32_t>(raw & 0xFFFFFFFFu);
  r.reg_err   = ((raw >> 32) & 1u) != 0;
  r.reg_ready = ((raw >> 33) & 1u) != 0;
  r.havereset = ((raw >> 34) & 1u) != 0;
  r.running   = ((raw >> 35) & 1u) != 0;
  r.halted    = ((raw >> 36) & 1u) != 0;
  return r;
}

#ifdef RVFI
struct RvfiPkt {
  bool     valid;
  uint64_t order;
  uint32_t insn;
  bool     trap;
  bool     halt;
  bool     intr;
  uint8_t  mode;
  uint8_t  rd_addr;
  uint32_t rd_wdata;
  uint32_t pc_rdata;
  uint32_t pc_wdata;
  uint32_t mem_addr;
  uint8_t  mem_rmask;
  uint8_t  mem_wmask;
  uint32_t mem_rdata;
  uint32_t mem_wdata;
};

uint32_t extract_bits_32(const uint32_t* w, int lsb, int width) {
  int wi  = lsb / 32;
  int bi  = lsb % 32;
  uint64_t v = w[wi];
  if (bi + width > 32) {
    v |= static_cast<uint64_t>(w[wi + 1]) << 32;
  }
  uint32_t mask = (width == 32) ? 0xFFFFFFFFu : ((1u << width) - 1u);
  return static_cast<uint32_t>((v >> bi) & mask);
}

RvfiPkt unpack_rvfi(const VlWide<12>& raw) {
  const uint32_t* w = reinterpret_cast<const uint32_t*>(&raw);
  RvfiPkt p{};
  p.mem_wdata = extract_bits_32(w, 0, 32);
  p.mem_rdata = extract_bits_32(w, 32, 32);
  p.mem_wmask = static_cast<uint8_t>(extract_bits_32(w, 64, 4));
  p.mem_rmask = static_cast<uint8_t>(extract_bits_32(w, 68, 4));
  p.mem_addr  = extract_bits_32(w, 72, 32);
  p.pc_wdata  = extract_bits_32(w, 104, 32);
  p.pc_rdata  = extract_bits_32(w, 136, 32);
  p.rd_wdata  = extract_bits_32(w, 168, 32);
  p.rd_addr   = static_cast<uint8_t>(extract_bits_32(w, 200, 5));
  p.intr      = extract_bits_32(w, 283, 1) != 0;
  p.halt      = extract_bits_32(w, 284, 1) != 0;
  p.trap      = extract_bits_32(w, 285, 1) != 0;
  p.mode      = static_cast<uint8_t>(extract_bits_32(w, 281, 2));
  p.insn      = extract_bits_32(w, 286, 32);
  uint32_t ol = extract_bits_32(w, 318, 32);
  uint32_t oh = extract_bits_32(w, 350, 32);
  p.order     = (static_cast<uint64_t>(oh) << 32) | ol;
  p.valid     = extract_bits_32(w, 382, 1) != 0;
  return p;
}
#endif

// ---------------------------------------------------------------------------
// Minimal RV32IMC Instruction Encoders
// ---------------------------------------------------------------------------
uint32_t rv_r(uint32_t f7, uint32_t rs2, uint32_t rs1, uint32_t f3, uint32_t rd, uint32_t op) {
  return (f7 << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op;
}
uint32_t rv_i(int32_t imm, uint32_t rs1, uint32_t f3, uint32_t rd, uint32_t op) {
  return ((static_cast<uint32_t>(imm) & 0xFFFu) << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op;
}
uint32_t rv_s(int32_t imm, uint32_t rs2, uint32_t rs1, uint32_t f3) {
  uint32_t u = static_cast<uint32_t>(imm) & 0xFFFu;
  return ((u >> 5) << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | ((u & 0x1Fu) << 7) | 0x23u;
}
uint32_t rv_b(int32_t imm, uint32_t rs2, uint32_t rs1, uint32_t f3) {
  uint32_t u = static_cast<uint32_t>(imm);
  return (((u >> 12) & 1u) << 31) | (((u >> 5) & 0x3Fu) << 25) | (rs2 << 20) | (rs1 << 15) |
         (f3 << 12) | (((u >> 1) & 0xFu) << 8) | (((u >> 11) & 1u) << 7) | 0x63u;
}
uint32_t rv_u(uint32_t imm20, uint32_t rd, uint32_t op) {
  return (imm20 << 12) | (rd << 7) | op;
}
uint32_t rv_j(int32_t imm, uint32_t rd) {
  uint32_t u = static_cast<uint32_t>(imm);
  return (((u >> 20) & 1u) << 31) | (((u >> 1) & 0x3FFu) << 21) | (((u >> 11) & 1u) << 20) |
         (((u >> 12) & 0xFFu) << 12) | (rd << 7) | 0x6Fu;
}

uint32_t addi(uint32_t rd, uint32_t rs1, int32_t imm) { return rv_i(imm, rs1, 0, rd, 0x13u); }
uint32_t slti(uint32_t rd, uint32_t rs1, int32_t imm) { return rv_i(imm, rs1, 2, rd, 0x13u); }
uint32_t sltiu(uint32_t rd, uint32_t rs1, int32_t imm) { return rv_i(imm, rs1, 3, rd, 0x13u); }
uint32_t xori(uint32_t rd, uint32_t rs1, int32_t imm) { return rv_i(imm, rs1, 4, rd, 0x13u); }
uint32_t ori(uint32_t rd, uint32_t rs1, int32_t imm)  { return rv_i(imm, rs1, 6, rd, 0x13u); }
uint32_t andi(uint32_t rd, uint32_t rs1, int32_t imm) { return rv_i(imm, rs1, 7, rd, 0x13u); }
uint32_t slli(uint32_t rd, uint32_t rs1, uint32_t sh) { return rv_r(0x00, sh, rs1, 1, rd, 0x13u); }
uint32_t srli(uint32_t rd, uint32_t rs1, uint32_t sh) { return rv_r(0x00, sh, rs1, 5, rd, 0x13u); }
uint32_t srai(uint32_t rd, uint32_t rs1, uint32_t sh) { return rv_r(0x20, sh, rs1, 5, rd, 0x13u); }
uint32_t lui(uint32_t rd, uint32_t val)               { return rv_u(val >> 12, rd, 0x37u); }
uint32_t auipc(uint32_t rd, uint32_t imm20)           { return rv_u(imm20, rd, 0x17u); }

uint32_t add(uint32_t rd, uint32_t rs1, uint32_t rs2)  { return rv_r(0x00, rs2, rs1, 0, rd, 0x33u); }
uint32_t sub(uint32_t rd, uint32_t rs1, uint32_t rs2)  { return rv_r(0x20, rs2, rs1, 0, rd, 0x33u); }
uint32_t mul(uint32_t rd, uint32_t rs1, uint32_t rs2)  { return rv_r(0x01, rs2, rs1, 0, rd, 0x33u); }
uint32_t mulh(uint32_t rd, uint32_t rs1, uint32_t rs2) { return rv_r(0x01, rs2, rs1, 1, rd, 0x33u); }
uint32_t mulhsu(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x01, rs2, rs1, 2, rd, 0x33u);
}
uint32_t mulhu(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x01, rs2, rs1, 3, rd, 0x33u);
}
uint32_t div_s(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x01, rs2, rs1, 4, rd, 0x33u);
}
uint32_t divu(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x01, rs2, rs1, 5, rd, 0x33u);
}
uint32_t rem_s(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x01, rs2, rs1, 6, rd, 0x33u);
}
uint32_t remu(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x01, rs2, rs1, 7, rd, 0x33u);
}

uint32_t lb(uint32_t rd, uint32_t rs1, int32_t imm)  { return rv_i(imm, rs1, 0, rd, 0x03u); }
uint32_t lh(uint32_t rd, uint32_t rs1, int32_t imm)  { return rv_i(imm, rs1, 1, rd, 0x03u); }
uint32_t lw(uint32_t rd, uint32_t rs1, int32_t imm)  { return rv_i(imm, rs1, 2, rd, 0x03u); }
uint32_t lbu(uint32_t rd, uint32_t rs1, int32_t imm) { return rv_i(imm, rs1, 4, rd, 0x03u); }
uint32_t lhu(uint32_t rd, uint32_t rs1, int32_t imm) { return rv_i(imm, rs1, 5, rd, 0x03u); }
uint32_t sb(uint32_t rs2, uint32_t rs1, int32_t imm) { return rv_s(imm, rs2, rs1, 0); }
uint32_t sh(uint32_t rs2, uint32_t rs1, int32_t imm) { return rv_s(imm, rs2, rs1, 1); }
uint32_t sw(uint32_t rs2, uint32_t rs1, int32_t imm) { return rv_s(imm, rs2, rs1, 2); }

uint32_t jal(uint32_t rd, int32_t imm)               { return rv_j(imm, rd); }
uint32_t jalr(uint32_t rd, uint32_t rs1, int32_t imm) { return rv_i(imm, rs1, 0, rd, 0x67u); }
uint32_t beq(uint32_t rs1, uint32_t rs2, int32_t imm) { return rv_b(imm, rs2, rs1, 0); }
uint32_t bne(uint32_t rs1, uint32_t rs2, int32_t imm) { return rv_b(imm, rs2, rs1, 1); }

uint32_t csrrw(uint32_t rd, uint32_t csr, uint32_t rs1) { return rv_i(csr, rs1, 1, rd, 0x73u); }
uint32_t csrrs(uint32_t rd, uint32_t csr, uint32_t rs1) { return rv_i(csr, rs1, 2, rd, 0x73u); }
uint32_t csrrc(uint32_t rd, uint32_t csr, uint32_t rs1) { return rv_i(csr, rs1, 3, rd, 0x73u); }
uint32_t csrrwi(uint32_t rd, uint32_t csr, uint32_t u)  { return rv_i(csr, u, 5, rd, 0x73u); }

uint32_t lpad(uint32_t imm20) { return rv_u(imm20, 0, 0x17u); }
uint32_t sspush(uint32_t rs2) {
  return (0x67u << 25) | (rs2 << 20) | (4u << 12) | 0x73u;
}
uint32_t sspopchk(uint32_t rs1) {
  return (0xCDCu << 20) | (rs1 << 15) | (4u << 12) | 0x73u;
}
uint32_t ssrd(uint32_t rd) {
  return (0xCDCu << 20) | (4u << 12) | (rd << 7) | 0x73u;
}
uint32_t ssamoswap_w(uint32_t rd, uint32_t rs2, uint32_t rs1) {
  return (0x09u << 27) | (rs2 << 20) | (rs1 << 15) | (2u << 12) | (rd << 7) | 0x2Fu;
}
uint32_t mop_r0(uint32_t rd)  { return 0x81C04073u | (rd << 7); }
uint32_t mop_rr0(uint32_t rd) { return 0x82004073u | (rd << 7); }
uint16_t c_sspush()           { return 0x6081u; }
uint16_t c_sspopchk()         { return 0x6281u; }
uint16_t c_mop_nop()          { return 0x6181u; }

uint32_t sh1add(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x10, rs2, rs1, 2, rd, 0x33u);
}
uint32_t sh2add(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x10, rs2, rs1, 4, rd, 0x33u);
}
uint32_t sh3add(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x10, rs2, rs1, 6, rd, 0x33u);
}
uint32_t andn(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x20, rs2, rs1, 7, rd, 0x33u);
}
uint32_t orn(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x20, rs2, rs1, 6, rd, 0x33u);
}
uint32_t xnor(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x20, rs2, rs1, 4, rd, 0x33u);
}
uint32_t clz(uint32_t rd, uint32_t rs1)   { return rv_r(0x30, 0, rs1, 1, rd, 0x13u); }
uint32_t ctz(uint32_t rd, uint32_t rs1)   { return rv_r(0x30, 1, rs1, 1, rd, 0x13u); }
uint32_t cpop(uint32_t rd, uint32_t rs1)  { return rv_r(0x30, 2, rs1, 1, rd, 0x13u); }
uint32_t sext_b(uint32_t rd, uint32_t rs1) { return rv_r(0x30, 4, rs1, 1, rd, 0x13u); }
uint32_t sext_h(uint32_t rd, uint32_t rs1) { return rv_r(0x30, 5, rs1, 1, rd, 0x13u); }
uint32_t zext_h(uint32_t rd, uint32_t rs1) { return rv_r(0x04, 0, rs1, 4, rd, 0x33u); }
uint32_t max_s(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x05, rs2, rs1, 6, rd, 0x33u);
}
uint32_t min_u(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x05, rs2, rs1, 5, rd, 0x33u);
}
uint32_t rol(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x30, rs2, rs1, 1, rd, 0x33u);
}
uint32_t ror(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x30, rs2, rs1, 5, rd, 0x33u);
}
uint32_t rori(uint32_t rd, uint32_t rs1, uint32_t sh) {
  return rv_r(0x30, sh, rs1, 5, rd, 0x13u);
}
uint32_t orc_b(uint32_t rd, uint32_t rs1) { return rv_r(0x14, 7, rs1, 5, rd, 0x13u); }
uint32_t rev8(uint32_t rd, uint32_t rs1)  { return rv_r(0x34, 24, rs1, 5, rd, 0x13u); }
uint32_t bset(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x14, rs2, rs1, 1, rd, 0x33u);
}
uint32_t bclr(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x24, rs2, rs1, 1, rd, 0x33u);
}
uint32_t binv(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x34, rs2, rs1, 1, rd, 0x33u);
}
uint32_t bext(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x24, rs2, rs1, 5, rd, 0x33u);
}
uint32_t bseti(uint32_t rd, uint32_t rs1, uint32_t sh) {
  return rv_r(0x14, sh, rs1, 1, rd, 0x13u);
}
uint32_t clmul(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x05, rs2, rs1, 1, rd, 0x33u);
}
uint32_t clmulr(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x05, rs2, rs1, 2, rd, 0x33u);
}
uint32_t clmulh(uint32_t rd, uint32_t rs1, uint32_t rs2) {
  return rv_r(0x05, rs2, rs1, 3, rd, 0x33u);
}

constexpr uint32_t kInsnEcall  = 0x00000073u;
constexpr uint32_t kInsnEbreak = 0x00100073u;
constexpr uint32_t kInsnMret   = 0x30200073u;
constexpr uint32_t kInsnDret   = 0x7B200073u;
constexpr uint32_t kInsnWfi    = 0x10500073u;
constexpr uint32_t kInsnNop    = 0x00000013u;

// RVC encoders
uint16_t c_li(uint32_t rd, int32_t imm) {
  uint32_t u = static_cast<uint32_t>(imm) & 0x3Fu;
  return static_cast<uint16_t>((2u << 13) | (((u >> 5) & 1u) << 12) | (rd << 7) |
                               ((u & 0x1Fu) << 2) | 1u);
}
uint16_t c_addi(uint32_t rd, int32_t imm) {
  uint32_t u = static_cast<uint32_t>(imm) & 0x3Fu;
  return static_cast<uint16_t>((((u >> 5) & 1u) << 12) | (rd << 7) | ((u & 0x1Fu) << 2) | 1u);
}
uint16_t c_add(uint32_t rd, uint32_t rs2) {
  return static_cast<uint16_t>((4u << 13) | (1u << 12) | (rd << 7) | (rs2 << 2) | 2u);
}
uint16_t c_mv(uint32_t rd, uint32_t rs2) {
  return static_cast<uint16_t>((4u << 13) | (rd << 7) | (rs2 << 2) | 2u);
}
uint16_t c_nop() { return 0x0001u; }
uint16_t c_ebreak() { return 0x9002u; }
uint16_t c_j(int32_t imm) {
  uint32_t u = static_cast<uint32_t>(imm);
  return static_cast<uint16_t>((5u << 13) | (((u >> 11) & 1u) << 12) | (((u >> 4) & 1u) << 11) |
                               (((u >> 8) & 3u) << 9) | (((u >> 10) & 1u) << 8) |
                               (((u >> 6) & 1u) << 7) | (((u >> 7) & 1u) << 6) |
                               (((u >> 1) & 7u) << 3) | (((u >> 5) & 1u) << 2) | 1u);
}

// ---------------------------------------------------------------------------
// Test Harness with C-AHB5 & S-AHB5 Memory Models (supports 2-cycle ERROR)
// ---------------------------------------------------------------------------
struct AhbState {
  bool     active = false;
  bool     write  = false;
  uint32_t addr   = 0;
  uint8_t  size   = 2;
  bool     err    = false;
  bool     err_c1 = false;
};

struct Harness {
  Vmgvl_core_top top;
  std::vector<uint8_t> code;
  std::vector<uint8_t> data;
  AhbState cahb;
  AhbState sahb;
  uint64_t mtime = 0;
  uint32_t clic_ack_cnt = 0;
  uint32_t clic_last_id = 0;
  bool     clic_clear_on_ack = true;
  bool     clic_valid = false;
  uint16_t clic_id    = 0;
  uint8_t  clic_level = 0;
  bool     clic_shv   = false;
#ifdef RVFI
  uint32_t rvfi_cnt = 0;
  uint32_t rvfi_trap_cnt = 0;
  uint32_t rvfi_mem_cnt = 0;
  uint64_t rvfi_exp_order = 0;
  bool     rvfi_order_ok = true;
#endif

  Harness() : code(kCodeSize, 0), data(kDataSize, 0) {}

  void clear_mem() {
    std::fill(code.begin(), code.end(), 0);
    std::fill(data.begin(), data.end(), 0);
  }

  void write_code32(uint32_t addr, uint32_t val) {
    uint32_t off = addr - kCodeBase;
    if (off + 4 <= code.size()) {
      std::memcpy(&code[off], &val, 4);
    }
  }

  void write_code16(uint32_t addr, uint16_t val) {
    uint32_t off = addr - kCodeBase;
    if (off + 2 <= code.size()) {
      std::memcpy(&code[off], &val, 2);
    }
  }

  void write_data32(uint32_t addr, uint32_t val) {
    uint32_t off = addr - kDataBase;
    if (off + 4 <= data.size()) {
      std::memcpy(&data[off], &val, 4);
    }
  }

  uint32_t read_data32(uint32_t addr) const {
    uint32_t off = addr - kDataBase;
    uint32_t v = 0;
    if (off + 4 <= data.size()) {
      std::memcpy(&v, &data[off], 4);
    }
    return v;
  }

  bool read_bus32(uint32_t addr, uint32_t& out) const {
    uint32_t al = addr & ~3u;
    if (al >= kCodeBase && (al - kCodeBase) + 4 <= code.size()) {
      std::memcpy(&out, &code[al - kCodeBase], 4);
      return true;
    }
    if (al >= kDataBase && (al - kDataBase) + 4 <= data.size()) {
      std::memcpy(&out, &data[al - kDataBase], 4);
      return true;
    }
    out = 0;
    return false;
  }

  void write_bus(uint32_t addr, uint8_t size, uint32_t hwdata) {
    uint32_t al = addr & ~3u;
    std::vector<uint8_t>* mem = nullptr;
    uint32_t off = 0;
    if (al >= kDataBase && (al - kDataBase) + 4 <= data.size()) {
      mem = &data;
      off = addr - kDataBase;
    } else if (al >= kCodeBase && (al - kCodeBase) + 4 <= code.size()) {
      mem = &code;
      off = addr - kCodeBase;
    }
    if (!mem) return;
    uint32_t lane = addr & 3u;
    int nbytes = (size == 0) ? 1 : (size == 1 ? 2 : 4);
    for (int i = 0; i < nbytes; ++i) {
      if (off + i < mem->size()) {
        (*mem)[off + i] = static_cast<uint8_t>((hwdata >> ((lane + i) * 8)) & 0xFFu);
      }
    }
  }

  void update_bus_responses() {
    // C-AHB5 combinational response for current data phase
    if (cahb.active && cahb.err) {
      top.cahb_s2m_i = pack_ahb_s2m(0, !cahb.err_c1, true);
    } else if (cahb.active) {
      uint32_t rd = 0;
      read_bus32(cahb.addr, rd);
      top.cahb_s2m_i = pack_ahb_s2m(rd, true, false);
    } else {
      top.cahb_s2m_i = pack_ahb_s2m(0, true, false);
    }

    // S-AHB5 combinational response for current data phase
    if (sahb.active && sahb.err) {
      top.sahb_s2m_i = pack_ahb_s2m(0, !sahb.err_c1, true);
    } else if (sahb.active && !sahb.write) {
      uint32_t rd = 0;
      read_bus32(sahb.addr, rd);
      top.sahb_s2m_i = pack_ahb_s2m(rd, true, false);
    } else {
      top.sahb_s2m_i = pack_ahb_s2m(0, true, false);
    }
  }

  void reset(uint32_t init_pc = 0) {
    cahb = AhbState{};
    sahb = AhbState{};
    clic_ack_cnt = 0;
    clic_valid = false;
    mtime = 0;
#ifdef RVFI
    rvfi_cnt = 0;
    rvfi_trap_cnt = 0;
    rvfi_mem_cnt = 0;
    rvfi_exp_order = 0;
    rvfi_order_ok = true;
#endif
    top.clk = 0;
    top.rst = 1;
    top.init_pc_i = init_pc;
    top.sw_irq_i = 0;
    top.timer_irq_i = 0;
    top.ext_irq_i = 0;
    top.mtime_i = 0;
    top.clic_irq_i = pack_clic_irq(false, 0, 0, false, 3);
    set_dm_req(top.dm_req_i, false, false, false, false, false, 0, 0);
    top.cahb_s2m_i = pack_ahb_s2m(0, true, false);
    top.sahb_s2m_i = pack_ahb_s2m(0, true, false);
    for (int i = 0; i < 4; ++i) {
      top.clk = 0;
      top.eval();
      top.clk = 1;
      top.eval();
    }
    top.rst = 0;
  }

  void step() {
    top.mtime_i = mtime++;
    top.clic_irq_i = pack_clic_irq(clic_valid, clic_id, clic_level, clic_shv, 3);

    // Prepare falling-edge evaluation and drive AHB responses
    top.clk = 0;
    update_bus_responses();
    top.eval();
    // Re-evaluate once after updating bus responses for current haddr/htrans
    AhbM2S cm = unpack_ahb_m2s(top.cahb_m2s_o);
    AhbM2S sm = unpack_ahb_m2s(top.sahb_m2s_o);
    bool c_hready = ((top.cahb_s2m_i >> 2) & 1u) != 0;
    bool s_hready = ((top.sahb_s2m_i >> 2) & 1u) != 0;

    // Sample outputs before posedge
    bool ack = (top.clic_ack_o != 0);
    uint32_t ack_id = top.clic_ack_id_o;
#ifdef RVFI
    RvfiPkt rp = unpack_rvfi(top.rvfi_o);
    if (rp.valid) {
      if (rp.order != rvfi_exp_order) rvfi_order_ok = false;
      ++rvfi_exp_order;
      ++rvfi_cnt;
      if (rp.trap) ++rvfi_trap_cnt;
      if (rp.mem_rmask || rp.mem_wmask) ++rvfi_mem_cnt;
    }
#endif

    // Commit S-AHB5 write on data phase completion
    if (s_hready && sahb.active && sahb.write && !sahb.err) {
      write_bus(sahb.addr, sahb.size, sm.hwdata);
    }

    // Rising edge
    top.clk = 1;
    top.eval();

    if (ack) {
      ++clic_ack_cnt;
      clic_last_id = ack_id;
      if (clic_clear_on_ack) clic_valid = false;
    }

    // Advance AHB5 pipeline trackers
    if (cahb.active && cahb.err && cahb.err_c1) {
      cahb.err_c1 = false;
    } else if (c_hready) {
      bool act = (cm.htrans == 2 || cm.htrans == 3);
      cahb.active = act;
      cahb.addr   = cm.haddr;
      cahb.size   = cm.hsize;
      cahb.write  = false;
      cahb.err    = act && (cm.haddr >= kErrAddr && cm.haddr < (kErrAddr + 0x1000u));
      cahb.err_c1 = cahb.err;
    }

    if (sahb.active && sahb.err && sahb.err_c1) {
      sahb.err_c1 = false;
    } else if (s_hready) {
      bool act = (sm.htrans == 2 || sm.htrans == 3);
      sahb.active = act;
      sahb.addr   = sm.haddr;
      sahb.size   = sm.hsize;
      sahb.write  = sm.hwrite;
      uint32_t dummy = 0;
      sahb.err    = act && !read_bus32(sm.haddr, dummy);
      sahb.err_c1 = sahb.err;
    }
  }

  void run_until_pass(int max_cycles = 4000) {
    for (int i = 0; i < max_cycles; ++i) {
      step();
      if (read_data32(kPassAddr) != 0) return;
    }
  }

  void run_cycles(int n) {
    for (int i = 0; i < n; ++i) step();
  }

  // Debug module helpers
  void dm_halt() {
    set_dm_req(top.dm_req_i, true, false, false, false, false, 0, 0);
    for (int i = 0; i < 40; ++i) {
      step();
      if (unpack_dm_resp(top.dm_resp_o).halted) break;
    }
    set_dm_req(top.dm_req_i, false, false, false, false, false, 0, 0);
  }

  void dm_resume() {
    set_dm_req(top.dm_req_i, false, true, false, false, false, 0, 0);
    for (int i = 0; i < 10; ++i) {
      step();
      if (!unpack_dm_resp(top.dm_resp_o).halted) break;
    }
    set_dm_req(top.dm_req_i, false, false, false, false, false, 0, 0);
  }

  DmResp dm_reg_read(uint16_t addr) {
    set_dm_req(top.dm_req_i, false, false, false, true, false, addr, 0);
    top.clk = 0;
    update_bus_responses();
    top.eval();
    DmResp r = unpack_dm_resp(top.dm_resp_o);
    top.clk = 1;
    top.eval();
    set_dm_req(top.dm_req_i, false, false, false, false, false, 0, 0);
    return r;
  }

  DmResp dm_reg_write(uint16_t addr, uint32_t data_val) {
    set_dm_req(top.dm_req_i, false, false, false, true, true, addr, data_val);
    top.clk = 0;
    update_bus_responses();
    top.eval();
    DmResp r = unpack_dm_resp(top.dm_resp_o);
    top.clk = 1;
    top.eval();
    set_dm_req(top.dm_req_i, false, false, false, false, false, 0, 0);
    return r;
  }
};

// Simple program emitter supporting mixed 16-bit and 32-bit instructions
struct Prog {
  Harness& h;
  uint32_t pc;
  Prog(Harness& hr, uint32_t start_pc) : h(hr), pc(start_pc) {}
  void i32(uint32_t insn) {
    h.write_code32(pc, insn);
    pc += 4;
  }
  void i16(uint16_t insn) {
    h.write_code16(pc, insn);
    pc += 2;
  }
};

// ---------------------------------------------------------------------------
// Test 1: RV32I ALU, Branch, JAL/JALR, RVC (incl. word-boundary span)
// ---------------------------------------------------------------------------
void test_rv32i_rvc(Harness& h) {
  h.clear_mem();
  Prog p(h, 0x0000);
  // x1 = 10, x2 = 20, x3 = 30
  p.i32(addi(1, 0, 10));
  p.i32(addi(2, 0, 20));
  p.i32(add(3, 1, 2));
  // Store 30 -> 0x2000_0000
  p.i32(lui(10, kDataBase));
  p.i32(sw(3, 10, 0));
  // Force unaligned PC=0x16 via 16-bit C.NOP, then span a 32-bit ADDI across 0x16..0x1A
  p.i16(c_li(4, 15));          // x4 = 15 (PC now +2 -> halfword-aligned)
  p.i32(addi(5, 4, 27));       // spans word boundary! x5 = 42
  p.i16(c_add(5, 4));          // x5 = 57
  p.i16(c_mv(6, 5));           // x6 = 57
  p.i16(c_addi(6, -7));        // x6 = 50
  p.i32(sw(6, 10, 4));
  // Branch & JAL & JALR
  p.i32(bne(6, 3, 8));         // taken -> skips next insn
  p.i32(addi(7, 0, 99));       // skipped
  p.i32(addi(7, 0, 77));
  p.i32(sw(7, 10, 8));
  p.i32(jal(1, 8));            // skips next insn, x1 = pc+4
  p.i32(addi(8, 0, 88));       // skipped
  p.i32(addi(8, 0, 55));
  p.i32(sw(8, 10, 12));
  // Done sentinel
  p.i32(lui(11, 0x600D0000u));
  p.i32(ori(11, 11, 0x111));
  p.i32(lui(12, 0x20004000u));
  p.i32(sw(11, 12, -16));      // 0x2000_3FF0
  p.i16(c_j(0));

  h.reset(0x0000);
  h.run_until_pass();
  check_eq(h.read_data32(kPassAddr), 0x600D0111u, "rv32i_rvc sentinel");
  check_eq(h.read_data32(0x20000000u), 30u, "rv32i add");
  check_eq(h.read_data32(0x20000004u), 50u, "rvc span + c.add/mv/addi");
  check_eq(h.read_data32(0x20000008u), 77u, "rv32i bne");
  check_eq(h.read_data32(0x2000000Cu), 55u, "rv32i jal");
#ifdef RVFI
  check_true(h.rvfi_cnt > 10, "rvfi emitted packets");
  check_true(h.rvfi_order_ok, "rvfi monotonic order");
  check_true(h.rvfi_mem_cnt >= 5, "rvfi captured mem accesses");
#endif
}

// ---------------------------------------------------------------------------
// Test 2: RV32M (MUL/MULH/MULHSU/MULHU + DIV/DIVU/REM/REMU incl. /0, INT_MIN/-1)
// ---------------------------------------------------------------------------
void test_rv32m(Harness& h) {
  h.clear_mem();
  Prog p(h, 0x0000);
  p.i32(lui(10, kDataBase));
  // x1 = -7 (0xFFFF_FFF9), x2 = 3
  p.i32(addi(1, 0, -7));
  p.i32(addi(2, 0, 3));
  p.i32(mul(3, 1, 2));          // -21
  p.i32(sw(3, 10, 0));
  p.i32(mulh(4, 1, 2));         // -1 (0xFFFF_FFFF)
  p.i32(sw(4, 10, 4));
  p.i32(mulhsu(5, 1, 2));       // -1 (0xFFFF_FFFF)
  p.i32(sw(5, 10, 8));
  p.i32(mulhu(6, 1, 2));        // 2 ((0xFFFFFFF9 * 3) >> 32 = 2)
  p.i32(sw(6, 10, 12));
  // DIV/REM normal
  p.i32(addi(1, 0, -23));
  p.i32(addi(2, 0, 5));
  p.i32(div_s(3, 1, 2));        // -4
  p.i32(sw(3, 10, 16));
  p.i32(rem_s(4, 1, 2));        // -3
  p.i32(sw(4, 10, 20));
  p.i32(divu(5, 1, 2));         // 0xFFFFFFE9 / 5 = 0x3333332E
  p.i32(sw(5, 10, 24));
  p.i32(remu(6, 1, 2));         // 3
  p.i32(sw(6, 10, 28));
  // DIV/0 & REM/0
  p.i32(div_s(7, 1, 0));        // -1
  p.i32(sw(7, 10, 32));
  p.i32(rem_s(8, 1, 0));        // -23
  p.i32(sw(8, 10, 36));
  p.i32(divu(9, 1, 0));         // -1
  p.i32(sw(9, 10, 40));
  p.i32(remu(11, 1, 0));        // -23
  p.i32(sw(11, 10, 44));
  // INT_MIN / -1 and INT_MIN % -1
  p.i32(lui(1, 0x80000000u));
  p.i32(addi(2, 0, -1));
  p.i32(div_s(3, 1, 2));        // 0x8000_0000
  p.i32(sw(3, 10, 48));
  p.i32(rem_s(4, 1, 2));        // 0
  p.i32(sw(4, 10, 52));
  // Done
  p.i32(lui(11, 0x600D0000u));
  p.i32(ori(11, 11, 0x222));
  p.i32(lui(12, 0x20004000u));
  p.i32(sw(11, 12, -16));
  p.i16(c_j(0));

  h.reset(0x0000);
  h.run_until_pass(6000);
  check_eq(h.read_data32(kPassAddr), 0x600D0222u, "rv32m sentinel");
  check_eq(h.read_data32(0x20000000u), static_cast<uint32_t>(-21), "mul");
  check_eq(h.read_data32(0x20000004u), 0xFFFFFFFFu, "mulh");
  check_eq(h.read_data32(0x20000008u), 0xFFFFFFFFu, "mulhsu");
  check_eq(h.read_data32(0x2000000Cu), 2u, "mulhu");
  check_eq(h.read_data32(0x20000010u), static_cast<uint32_t>(-4), "div");
  check_eq(h.read_data32(0x20000014u), static_cast<uint32_t>(-3), "rem");
  check_eq(h.read_data32(0x20000018u), 0xFFFFFFE9u / 5u, "divu");
  check_eq(h.read_data32(0x2000001Cu), 0xFFFFFFE9u % 5u, "remu");
  check_eq(h.read_data32(0x20000020u), 0xFFFFFFFFu, "div/0");
  check_eq(h.read_data32(0x20000024u), static_cast<uint32_t>(-23), "rem/0");
  check_eq(h.read_data32(0x20000028u), 0xFFFFFFFFu, "divu/0");
  check_eq(h.read_data32(0x2000002Cu), static_cast<uint32_t>(-23), "remu/0");
  check_eq(h.read_data32(0x20000030u), 0x80000000u, "INT_MIN/-1");
  check_eq(h.read_data32(0x20000034u), 0u, "INT_MIN%-1");
}

// ---------------------------------------------------------------------------
// Test 3: LSU Byte/Half/Word + Sign-Ext + Misaligned & Bus Error Traps
// ---------------------------------------------------------------------------
void test_lsu_traps(Harness& h) {
  h.clear_mem();
  Prog p(h, 0x0000);
  p.i32(lui(10, kDataBase));
  p.i32(lui(1, 0x80808000u));
  p.i32(ori(1, 1, 0x0F5));
  p.i32(addi(2, 0, -5));        // 0xFB
  p.i32(sb(2, 10, 1));
  p.i32(lb(3, 10, 1));          // -5
  p.i32(lbu(4, 10, 1));         // 0xFB
  p.i32(sw(3, 10, 0x10));
  p.i32(sw(4, 10, 0x14));
  p.i32(lui(5, 0x00008000u));
  p.i32(addi(5, 5, 0x001));     // 0x8001
  p.i32(sh(5, 10, 2));
  p.i32(lh(6, 10, 2));          // 0xFFFF_8001
  p.i32(lhu(7, 10, 2));         // 0x0000_8001
  p.i32(sw(6, 10, 0x18));
  p.i32(sw(7, 10, 0x1C));
  // Set mtvec = 0x200 (direct)
  p.i32(lui(8, 0x00000000u));
  p.i32(ori(8, 8, 0x200));
  p.i32(csrrw(0, 0x305, 8));
  // Misaligned LW at 0x2000_0002 -> cause 4
  p.i32(lw(9, 10, 2));
  // Bus error LW at 0x7000_0000 -> cause 5
  p.i32(lui(13, kErrAddr));
  p.i32(lw(9, 13, 0));
  // Done
  p.i32(lui(11, 0x600D0000u));
  p.i32(ori(11, 11, 0x333));
  p.i32(lui(12, 0x20004000u));
  p.i32(sw(11, 12, -16));
  p.i16(c_j(0));

  // Trap handler at 0x200: log mcause into [0x2000_0020 + 4*x20], bump mepc+4, mret
  Prog t(h, 0x0200);
  t.i32(csrrs(14, 0x342, 0));   // mcause
  t.i32(addi(15, 10, 0x20));
  t.i32(add(15, 15, 20));
  t.i32(sw(14, 15, 0));
  t.i32(addi(20, 20, 4));
  t.i32(csrrs(16, 0x341, 0));   // mepc
  t.i32(addi(16, 16, 4));
  t.i32(csrrw(0, 0x341, 16));
  t.i32(kInsnMret);

  h.reset(0x0000);
  h.run_until_pass();
  check_eq(h.read_data32(kPassAddr), 0x600D0333u, "lsu_traps sentinel");
  check_eq(h.read_data32(0x20000010u), 0xFFFFFFFBu, "lb sign-ext");
  check_eq(h.read_data32(0x20000014u), 0x000000FBu, "lbu zero-ext");
  check_eq(h.read_data32(0x20000018u), 0xFFFF8001u, "lh sign-ext");
  check_eq(h.read_data32(0x2000001Cu), 0x00008001u, "lhu zero-ext");
  check_eq(h.read_data32(0x20000020u) & 0xFFFFu, 4u, "misaligned load cause=4");
  check_eq(h.read_data32(0x20000024u) & 0xFFFFu, 5u, "bus error load cause=5");
#ifdef RVFI
  check_true(h.rvfi_trap_cnt >= 2, "rvfi saw load traps");
#endif
}

// ---------------------------------------------------------------------------
// Test 4: U-mode + ECALL + MRET + PMP fault
// ---------------------------------------------------------------------------
void test_umode_pmp(Harness& h) {
  h.clear_mem();
  Prog p(h, 0x0000);
  p.i32(lui(10, kDataBase));
  p.i32(addi(8, 0, 0x200));
  p.i32(csrrw(0, 0x305, 8));    // mtvec = 0x200
  // PMP0: NAPOT covering 0x0000_0000..0x0000_FFFF with R+X (0x0D)
  // pmpaddr0 = (0x0000_0000 >> 2) | ((0x10000 >> 3) - 1) = 0x1FFF
  p.i32(lui(1, 0x00002000u));
  p.i32(addi(1, 1, -1));        // 0x1FFF
  p.i32(csrrw(0, 0x3B0, 1));
  // PMP1: NAPOT covering 0x2000_0000..0x2000_00FF with R only (0x19)
  p.i32(lui(2, 0x08000000u));
  p.i32(ori(2, 2, 0x01F));      // 256B NAPOT at 0x2000_0000
  p.i32(csrrw(0, 0x3B1, 2));
  // pmpcfg0 = (0x19 << 8) | 0x1D (PMP0: NAPOT X|R=0x1D, PMP1: NAPOT R=0x19)
  p.i32(lui(3, 0x00002000u));
  p.i32(addi(3, 3, -0x6E3));    // 0x191D
  p.i32(csrrw(0, 0x3A0, 3));
  // Enter U-mode at 0x100 (mstatus.MPP = 00)
  p.i32(addi(4, 0, 0x100));
  p.i32(csrrw(0, 0x341, 4));
  p.i32(csrrc(0, 0x300, 0));    // MPP already 00 after clearing bits
  p.i32(lui(5, 0x00002000u));
  p.i32(addi(5, 5, -0x800));    // 0x1800
  p.i32(csrrc(0, 0x300, 5));
  p.i32(kInsnMret);

  // U-mode code at 0x100
  Prog u(h, 0x0100);
  u.i32(lw(6, 10, 0));          // allowed (R)
  u.i32(sw(6, 10, 0));          // DENIED by PMP1 -> cause 7 (store access fault)
  u.i32(kInsnEcall);            // cause 8 (ecall from U)
  u.i16(c_j(0));

  // Trap handler at 0x200
  Prog t(h, 0x0200);
  t.i32(csrrs(14, 0x342, 0));   // mcause
  t.i32(addi(15, 10, 0x20));
  t.i32(add(15, 15, 20));
  t.i32(sw(14, 15, 0));
  t.i32(addi(20, 20, 4));
  t.i32(csrrs(16, 0x341, 0));   // mepc
  t.i32(addi(16, 16, 4));
  t.i32(csrrw(0, 0x341, 16));
  // After 2 traps (20 == 8), write pass sentinel from M-mode
  t.i32(addi(17, 0, 8));
  t.i32(bne(20, 17, 22));
  t.i32(lui(11, 0x600D0000u));
  t.i32(ori(11, 11, 0x444));
  t.i32(lui(12, 0x20004000u));
  t.i32(sw(11, 12, -16));
  t.i16(c_j(0));
  t.i32(kInsnMret);

  h.write_data32(0x20000000u, 0xCAFEBABEu);
  h.reset(0x0000);
  h.run_until_pass();
  check_eq(h.read_data32(kPassAddr), 0x600D0444u, "umode_pmp sentinel");
  check_eq(h.read_data32(0x20000020u) & 0xFFFFu, 7u, "pmp store fault cause=7");
  check_eq(h.read_data32(0x20000024u) & 0xFFFFu, 8u, "umode ecall cause=8");
}

#if !defined(TEST_MGVL_PLIC)
// ---------------------------------------------------------------------------
// Test 5: CLIC Vectored (shv=1 via mtvt) + Direct (shv=0 via mtvec) + WFI
// ---------------------------------------------------------------------------
void test_clic_wfi(Harness& h) {
  h.clear_mem();
  Prog p(h, 0x0000);
  p.i32(lui(10, kDataBase));
  p.i32(addi(1, 0, 0x203));     // mtvec = 0x200 | CLIC mode (11)
  p.i32(csrrw(0, 0x305, 1));
  p.i32(addi(2, 0, 0x300));     // mtvt = 0x300
  p.i32(csrrw(0, 0x307, 2));
  p.i32(addi(3, 0, 0x08));      // mstatus.MIE = 1
  p.i32(csrrw(0, 0x300, 3));
  p.i32(kInsnWfi);              // sleep until IRQ 16 (shv=1)
  p.i32(kInsnWfi);              // sleep until IRQ 17 (shv=0)
  p.i32(lui(11, 0x600D0000u));
  p.i32(ori(11, 11, 0x555));
  p.i32(lui(12, 0x20004000u));
  p.i32(sw(11, 12, -16));
  p.i16(c_j(0));

  // Vector table entry for ID=16 at 0x300 + 64 = 0x340 -> handler at 0x400
  h.write_code32(0x0340, 0x0400);

  // Direct CLIC handler at 0x200: store mintstatus, mcause
  Prog hd(h, 0x0200);
  hd.i32(csrrs(14, 0xFB1, 0));  // mintstatus
  hd.i32(csrrs(15, 0x342, 0));  // mcause
  hd.i32(sw(14, 10, 8));
  hd.i32(sw(15, 10, 12));
  hd.i32(kInsnMret);

  // Vectored CLIC handler at 0x400: store mintstatus, mcause
  Prog hv(h, 0x0400);
  hv.i32(csrrs(14, 0xFB1, 0));  // mintstatus
  hv.i32(csrrs(15, 0x342, 0));  // mcause
  hv.i32(sw(14, 10, 0));
  hv.i32(sw(15, 10, 4));
  hv.i32(kInsnMret);

  h.reset(0x0000);
  // Wait for WFI sleep
  for (int i = 0; i < 60 && !h.top.sleeping_o; ++i) h.step();
  check_true(h.top.sleeping_o != 0, "clic wfi entered sleep");
  // Fire vectored IRQ 16, level 0x80
  h.clic_valid = true;
  h.clic_id = 16;
  h.clic_level = 0x80;
  h.clic_shv = true;
  for (int i = 0; i < 80 && h.read_data32(0x20000004u) == 0; ++i) h.step();
  check_eq(h.read_data32(0x20000000u) >> 24, 0x80u, "clic shv mintstatus.mil");
  check_eq(h.read_data32(0x20000004u) & 0xFFFu, 16u, "clic shv mcause.id=16");
  // Ensure mret restored mintstatus.mil to 0
  for (int i = 0; i < 40 && !h.top.sleeping_o; ++i) h.step();
  check_eq(h.top.mintstatus_mil_o, 0u, "clic mret restored mil=0");
  // Fire direct IRQ 17, level 0xA0
  h.clic_valid = true;
  h.clic_id = 17;
  h.clic_level = 0xA0;
  h.clic_shv = false;
  h.run_until_pass();
  check_eq(h.read_data32(kPassAddr), 0x600D0555u, "clic_wfi sentinel");
  check_eq(h.read_data32(0x20000008u) >> 24, 0xA0u, "clic direct mintstatus.mil");
  check_eq(h.read_data32(0x2000000Cu) & 0xFFFu, 17u, "clic direct mcause.id=17");
  check_eq(h.clic_ack_cnt, 2u, "clic_ack count=2");
}
#else
// ---------------------------------------------------------------------------
// Test 5 (PLIC mode): PLIC/CLINT MEI/MTI direct & vectored mtvec
// ---------------------------------------------------------------------------
void test_plic_clint(Harness& h) {
  h.clear_mem();
  Prog p(h, 0x0000);
  p.i32(lui(10, kDataBase));
  p.i32(addi(1, 0, 0x201));     // mtvec = 0x200 | vectored (01)
  p.i32(csrrw(0, 0x305, 1));
  p.i32(lui(2, 0x00001000u));
  p.i32(addi(2, 2, -0x780));    // 0x0880 (MEIE | MTIE)
  p.i32(csrrw(0, 0x304, 2));    // mie
  p.i32(addi(3, 0, 0x08));      // mstatus.MIE = 1
  p.i32(csrrw(0, 0x300, 3));
  p.i32(kInsnWfi);
  p.i32(lui(11, 0x600D0000u));
  p.i32(ori(11, 11, 0x556));
  p.i32(lui(12, 0x20004000u));
  p.i32(sw(11, 12, -16));
  p.i16(c_j(0));

  // Vectored entry for MEI (11): 0x200 + 44 = 0x22C
  Prog hv(h, 0x022C);
  hv.i32(csrrs(14, 0x342, 0));
  hv.i32(sw(14, 10, 0));
  hv.i32(kInsnMret);

  h.reset(0x0000);
  for (int i = 0; i < 60 && !h.top.sleeping_o; ++i) h.step();
  check_true(h.top.sleeping_o != 0, "plic wfi entered sleep");
  h.top.ext_irq_i = 1;
  for (int i = 0; i < 80 && h.read_data32(0x20000000u) == 0; ++i) h.step();
  h.top.ext_irq_i = 0;
  h.run_until_pass();
  check_eq(h.read_data32(kPassAddr), 0x600D0556u, "plic sentinel");
  check_eq(h.read_data32(0x20000000u), 0x8000000Bu, "plic vectored MEI mcause");
}
#endif

// ---------------------------------------------------------------------------
// Test 6: Debug Mode (halt/resume/GPR/CSR/step/ebreakm/trigger mcontrol6)
// ---------------------------------------------------------------------------
void test_debug_triggers(Harness& h) {
  h.clear_mem();
  Prog p(h, 0x0000);
  p.i32(addi(1, 0, 11));        // 0x00
  p.i32(addi(2, 0, 22));        // 0x04
  p.i32(add(3, 1, 2));          // 0x08 -> x3 = 33
  p.i32(addi(4, 0, 44));        // 0x0C
  p.i32(kInsnEbreak);           // 0x10 (halts when ebreakm=1)
  p.i32(addi(5, 0, 55));        // 0x14 (trigger PC)
  p.i16(c_j(0));

  h.reset(0x0000);
  h.dm_halt();
  check_true(unpack_dm_resp(h.top.dm_resp_o).halted, "debug halted");

  // Single-step 1 instruction (0x00: addi x1, x0, 11)
  DmResp r_dcsr = h.dm_reg_read(0x07B0);
  check_true(!r_dcsr.reg_err, "read dcsr ok");
  // Enable ebreakm (bit 15) + step (bit 2) + prv=M (bits 1:0 = 3)
  h.dm_reg_write(0x07B0, (1u << 15) | (1u << 2) | 3u);
  h.dm_reg_write(0x07B1, 0x00000000u);  // dpc = 0
  h.dm_resume();
  for (int i = 0; i < 40 && !unpack_dm_resp(h.top.dm_resp_o).halted; ++i) h.step();
  check_true(unpack_dm_resp(h.top.dm_resp_o).halted, "single-step re-halted");
  check_eq(h.dm_reg_read(0x1001).reg_rdata, 11u, "step x1=11");
  check_eq(h.dm_reg_read(0x07B1).reg_rdata, 4u, "step dpc=4");

  // Clear step, write x1=100 via DM, configure trigger 0 exact exec at 0x14 (action=1)
  h.dm_reg_write(0x07B0, (1u << 15) | 3u);
  h.dm_reg_write(0x1001, 100u);
  h.dm_reg_write(0x07A0, 0u);  // tselect = 0
  h.dm_reg_write(0x07A2, 0x00000014u);  // tdata2 = 0x14
  // mcontrol6: type=6 ([31:28]), dmode=1 ([27]), action=1 ([15:12]), m=1 ([6]), execute=1 ([2])
  h.dm_reg_write(0x07A1, (6u << 28) | (1u << 27) | (1u << 12) | (1u << 6) | (1u << 2));
  h.dm_resume();
  // Should hit ebreak at 0x10 first!
  for (int i = 0; i < 80 && !unpack_dm_resp(h.top.dm_resp_o).halted; ++i) h.step();
  check_true(unpack_dm_resp(h.top.dm_resp_o).halted, "ebreakm halted");
  check_eq(h.dm_reg_read(0x07B1).reg_rdata, 0x10u, "ebreak dpc=0x10");
  check_eq(h.dm_reg_read(0x1003).reg_rdata, 122u, "dm gpr write took effect (100+22=122)");

  // Advance dpc past ebreak to 0x14 and resume -> trigger 0 fires at 0x14!
  h.dm_reg_write(0x07B1, 0x14u);
  h.dm_resume();
  for (int i = 0; i < 80 && !unpack_dm_resp(h.top.dm_resp_o).halted; ++i) h.step();
  check_true(unpack_dm_resp(h.top.dm_resp_o).halted, "trigger halted");
  check_eq(h.dm_reg_read(0x07B1).reg_rdata, 0x14u, "trigger dpc=0x14");
  check_eq((h.dm_reg_read(0x07B0).reg_rdata >> 6) & 7u, 2u, "dcsr.cause=2 (trigger)");
}

#if defined(TEST_MGVL_FI_ECC)
// ---------------------------------------------------------------------------
// Test 7: FI-Hardened Hamming FSM & GPR SECDED ECC
// ---------------------------------------------------------------------------
void test_fi_and_ecc(Harness& h) {
  h.clear_mem();
  Prog p(h, 0x0000);
  p.i32(addi(1, 0, 0x123));     // x1 = 0x123
  p.i32(lui(10, kDataBase));
  // Loop reading x1 continuously so injected flips are exercised on read
  p.i32(add(2, 1, 0));          // 0x08: reads x1 -> triggers ECC check
  p.i32(sw(2, 10, 0));          // 0x0C
  p.i16(c_j(-8));               // 0x10: jump back to 0x08

  h.reset(0x0000);
  h.run_cycles(20);
  // Inject 1-bit flip into x1 (gpr_q[0] corresponds to index 1) -> SBE + corrected read
  auto& rf = h.top.rootp->mgvl_core_top__DOT__u_regfile__DOT__gpr_q;
  rf[0] ^= 0x00000001u;
  bool saw_sbe = false;
  for (int i = 0; i < 40; ++i) {
    h.step();
    if (h.top.fi_ecc_sbe_o) saw_sbe = true;
  }
  check_true(saw_sbe, "ecc sbe detected on 1-bit flip");
  check_eq(h.read_data32(kDataBase), 0x123u, "ecc sbe corrected x1 read");

  // Inject 2-bit flip into x1 -> DBE
  rf[0] ^= 0x00000002u;
  bool saw_dbe = false;
  for (int i = 0; i < 40; ++i) {
    h.step();
    if (h.top.fi_ecc_dbe_o) saw_dbe = true;
  }
  check_true(saw_dbe, "ecc dbe detected on 2-bit flip");

  // Corrupt mgvl_ex_ctrl FSM state to illegal 8'hFF
  h.top.rootp->mgvl_core_top__DOT__u_ex_ctrl__DOT__state_q = 0xFFu;
  h.step();
  check_true(h.top.fi_fsm_err_o != 0, "fi_fsm_err_o asserted on invalid state");
}
#endif

void emit_done(Prog& p, uint32_t tag) {
  p.i32(lui(12, kDataBase + 0x4000u));
  p.i32(lui(11, 0x600D0000u));
  if (tag != 0u) {
    p.i32(ori(11, 11, static_cast<int32_t>(tag)));
  }
  p.i32(sw(11, 12, -16));  // kPassAddr = 0x20003FF0
  p.i32(jal(0, 0));
}

// ---------------------------------------------------------------------------
// Test: Zicfilp (LPAD valid, missing/bad-label fault, x1/x5/x7 exempt, MPELP)
// ---------------------------------------------------------------------------
void test_zicfilp(Harness& h) {
  h.clear_mem();
  Prog p(h, 0x0000);
  p.i32(lui(10, kDataBase));
  p.i32(addi(8, 0, 0x200));
  p.i32(csrrw(0, 0x305, 8));    // mtvec = 0x200
  // Enable mseccfg.MLPE (bit 10 = 0x400)
  p.i32(addi(1, 0, 0x400));
  p.i32(csrrw(0, 0x747, 1));
  // Case A: non-exempt JALR via x13 -> valid LPAD(0x123) with matching x7
  p.i32(lui(7, 0x00123000u));
  p.i32(addi(13, 0, 0x300));
  p.i32(jalr(0, 13, 0));

  Prog t300(h, 0x0300);
  t300.i32(lpad(0x00123));      // valid LPAD clears ELP
  t300.i32(addi(3, 0, 0xAA));
  t300.i32(sw(3, 10, 0x00));
  // Exempt jump via x1 -> 0x340 (no LPAD there)
  t300.i32(addi(1, 0, 0x340));
  t300.i32(jalr(0, 1, 0));

  Prog t340(h, 0x0340);
  t340.i32(addi(3, 0, 0xBB));
  t340.i32(sw(3, 10, 0x04));
  // Non-exempt jump via x13 -> 0x360 (no LPAD) -> SW_CHECK fault (18, mtval=2)
  t340.i32(addi(13, 0, 0x360));
  t340.i32(jalr(0, 13, 0));

  Prog t360(h, 0x0360);
  t360.i32(addi(3, 0, 0xCC));
  t360.i32(sw(3, 10, 0x08));
  // Non-exempt jump via x13 -> 0x380 (LPAD with wrong label) -> fault (18, mtval=2)
  t360.i32(lui(7, 0x00555000u));
  t360.i32(addi(13, 0, 0x380));
  t360.i32(jalr(0, 13, 0));

  Prog t380(h, 0x0380);
  t380.i32(lpad(0x00999));      // label mismatch
  // Verify Zimop/Zcmop MOP NOPs zero rd and do not trap
  t380.i32(addi(3, 0, 0x55));
  t380.i32(mop_r0(3));
  t380.i32(sw(3, 10, 0x0C));
  t380.i32(addi(4, 0, 0x66));
  t380.i32(mop_rr0(4));
  t380.i32(sw(4, 10, 0x28));
  t380.i16(c_mop_nop());
  t380.i16(c_nop());
  emit_done(t380, 0x333);

  Prog t(h, 0x0200);
  t.i32(csrrs(14, 0x342, 0));   // mcause
  t.i32(csrrs(15, 0x343, 0));   // mtval
  t.i32(csrrs(16, 0x310, 0));   // mstatush (bit 9 = MPELP)
  t.i32(addi(17, 10, 0x10));
  t.i32(add(17, 17, 20));
  t.i32(sw(14, 17, 0x00));
  t.i32(sw(15, 17, 0x04));
  t.i32(sw(16, 17, 0x08));
  t.i32(addi(20, 20, 12));
  // Clear mstatush.MPELP so MRET doesn't re-fault at same target
  t.i32(addi(18, 0, 0x200));
  t.i32(csrrc(0, 0x310, 18));
  // Advance mepc past bad LPAD on second trap
  t.i32(addi(19, 0, 24));
  t.i32(bne(20, 19, 16));
  t.i32(csrrs(18, 0x341, 0));
  t.i32(addi(18, 18, 4));
  t.i32(csrrw(0, 0x341, 18));
  t.i32(kInsnMret);

  h.reset(0x0000);
  h.run_until_pass();
  check_eq(h.read_data32(kPassAddr), 0x600D0333u, "zicfilp sentinel");
  check_eq(h.read_data32(0x20000000u), 0xAAu, "zicfilp valid lpad passed");
  check_eq(h.read_data32(0x20000004u), 0xBBu, "zicfilp x1 exempt passed");
  check_eq(h.read_data32(0x20000008u), 0xCCu, "zicfilp resumed after mret");
  check_eq(h.read_data32(0x2000000Cu), 0x0u, "zimop mop.r zeroes rd");
  check_eq(h.read_data32(0x20000028u), 0x0u, "zimop mop.rr zeroes rd");
  check_eq(h.read_data32(0x20000010u) & 0xFFFFu, 18u, "missing lpad mcause=18");
  check_eq(h.read_data32(0x20000014u), 2u, "missing lpad mtval=2");
  check_eq(h.read_data32(0x20000018u), 0x200u, "mstatush.MPELP=1 saved on trap");
  check_eq(h.read_data32(0x2000001Cu) & 0xFFFFu, 18u, "bad label mcause=18");
  check_eq(h.read_data32(0x20000020u), 2u, "bad label mtval=2");
  check_eq(h.read_data32(0x20000024u), 0x200u, "mstatush.MPELP=1 saved on trap 2");
}

// ---------------------------------------------------------------------------
// Test: Zicfiss (SSP, SSRD, SSPUSH/SSPOPCHK, C.SSPUSH/C.SSPOPCHK, SSAMOSWAP.W)
// ---------------------------------------------------------------------------
void test_zicfiss(Harness& h) {
  h.clear_mem();
  h.write_data32(0x20000100u, 0x11223344u);

  Prog p(h, 0x0000);
  p.i32(lui(10, kDataBase));
  p.i32(addi(8, 0, 0x200));
  p.i32(csrrw(0, 0x305, 8));    // mtvec = 0x200
  // Enable menvcfg.SSE (bit 3 = 0x8)
  p.i32(addi(1, 0, 0x8));
  p.i32(csrrw(0, 0x30A, 1));
  // Initialize SSP = 0x2000_0200
  p.i32(lui(2, 0x20000000u));
  p.i32(ori(2, 2, 0x200));
  p.i32(csrrw(0, 0x011, 2));
  // M-mode SSAMOSWAP.W at 0x2000_0100: swap with 0xAABBCCDD
  p.i32(lui(3, 0x20000000u));
  p.i32(ori(3, 3, 0x100));
  p.i32(lui(4, 0xAABBD000u));
  p.i32(addi(4, 4, -0x323));    // 0xAABBCCDD
  p.i32(ssamoswap_w(5, 4, 3));
  p.i32(sw(5, 10, 0x00));       // old value = 0x11223344
  p.i32(lw(6, 3, 0));
  p.i32(sw(6, 10, 0x04));       // new value = 0xAABBCCDD
  // Misaligned SSAMOSWAP.W -> cause 7 (STORE_ACCESS)
  p.i32(addi(3, 3, 2));
  p.i32(ssamoswap_w(5, 4, 3));
  // Drop to U-mode at 0x300 (PMP0: all RWX for U-mode)
  p.i32(lui(1, 0x40000000u));
  p.i32(addi(1, 1, -1));
  p.i32(csrrw(0, 0x3B0, 1));
  p.i32(addi(1, 0, 0x1F));
  p.i32(csrrw(0, 0x3A0, 1));
  p.i32(addi(1, 0, 0x300));
  p.i32(csrrw(0, 0x341, 1));
  p.i32(lui(1, 0x00002000u));
  p.i32(addi(1, 1, -0x800));    // clear MPP -> U
  p.i32(csrrc(0, 0x300, 1));
  p.i32(kInsnMret);

  Prog u(h, 0x0300);
  u.i32(ssrd(13));              // ssp = 0x2000_0200
  u.i32(sw(13, 10, 0x08));
  u.i32(lui(1, 0x00001000u));
  u.i32(ori(1, 1, 0x234));
  u.i32(sspush(1));             // push 0x1234 -> ssp = 0x2000_01FC
  u.i32(ssrd(13));
  u.i32(sw(13, 10, 0x0C));
  u.i32(sspopchk(1));           // match -> ssp = 0x2000_0200
  // Compressed C.SSPUSH (ra) / C.SSPOPCHK (t0=x5)
  u.i32(lui(5, 0x00001000u));
  u.i32(ori(5, 5, 0x234));
  u.i16(c_sspush());            // push ra=0x1234 -> ssp = 0x2000_01FC
  u.i16(c_sspopchk());          // popchk t0=0x1234 -> match! ssp = 0x2000_0200
  u.i32(ssrd(13));
  u.i32(sw(13, 10, 0x10));
  u.i32(sspush(1));             // push 0x1234 again
  u.i32(addi(1, 1, 4));         // corrupt ra -> 0x1238
  u.i32(sspopchk(1));           // mismatch -> mcause=18, mtval=3
  u.i32(kInsnEcall);

  Prog t(h, 0x0200);
  t.i32(csrrs(14, 0x342, 0));   // mcause
  t.i32(csrrs(15, 0x343, 0));   // mtval
  t.i32(addi(16, 10, 0x20));
  t.i32(add(16, 16, 20));
  t.i32(sw(14, 16, 0x00));
  t.i32(sw(15, 16, 0x04));
  t.i32(addi(20, 20, 8));
  t.i32(addi(17, 0, 24));
  t.i32(bne(20, 17, 24));
  emit_done(t, 0x444);
  t.i32(csrrs(18, 0x341, 0));
  t.i32(addi(18, 18, 4));
  t.i32(csrrw(0, 0x341, 18));
  t.i32(kInsnMret);

  h.reset(0x0000);
  h.run_until_pass();
  check_eq(h.read_data32(kPassAddr), 0x600D0444u, "zicfiss sentinel");
  check_eq(h.read_data32(0x20000000u), 0x11223344u, "ssamoswap old");
  check_eq(h.read_data32(0x20000004u), 0xAABBCCDDu, "ssamoswap new");
  check_eq(h.read_data32(0x20000008u), 0x20000200u, "ssrd initial");
  check_eq(h.read_data32(0x2000000Cu), 0x200001FCu, "sspush decremented ssp");
  check_eq(h.read_data32(0x20000010u), 0x20000200u, "c.sspush/c.sspopchk balanced ssp");
  check_eq(h.read_data32(0x20000020u) & 0xFFFFu, 7u, "ssamoswap misalign cause=7");
  check_eq(h.read_data32(0x20000028u) & 0xFFFFu, 18u, "sspopchk mismatch cause=18");
  check_eq(h.read_data32(0x2000002Cu), 3u, "sspopchk mismatch mtval=3");
  check_eq(h.read_data32(0x20000030u) & 0xFFFFu, 8u, "umode ecall cause=8");
}

// ---------------------------------------------------------------------------
// Test: B extension (Zba, Zbb, Zbc, Zbs) + misa.B
// ---------------------------------------------------------------------------
void test_bitmanip(Harness& h) {
  h.clear_mem();
  Prog p(h, 0x0000);
  p.i32(lui(10, kDataBase));
  p.i32(csrrs(1, 0x301, 0));   // misa
  p.i32(sw(1, 10, 0x00));
  p.i32(addi(1, 0, 3));
  p.i32(addi(2, 0, 10));
  p.i32(sh1add(3, 1, 2));      // 16
  p.i32(sh2add(4, 1, 2));      // 22
  p.i32(sh3add(5, 1, 2));      // 34
  p.i32(sw(3, 10, 0x04));
  p.i32(sw(4, 10, 0x08));
  p.i32(sw(5, 10, 0x0C));
  p.i32(addi(1, 0, 0x0F));
  p.i32(addi(2, 0, 0x05));
  p.i32(andn(3, 1, 2));        // 0x0A
  p.i32(orn(4, 2, 1));         // ~0x0A
  p.i32(xnor(5, 1, 2));        // ~0x0A
  p.i32(sw(3, 10, 0x10));
  p.i32(sw(4, 10, 0x14));
  p.i32(sw(5, 10, 0x18));
  p.i32(lui(1, 0x12345000u));
  p.i32(ori(1, 1, 0x678));
  p.i32(rev8(3, 1));           // 0x78563412
  p.i32(clz(4, 1));            // 3
  p.i32(ctz(5, 1));            // 3
  p.i32(cpop(6, 1));           // 13
  p.i32(rori(7, 1, 4));        // 0x81234567
  p.i32(sw(3, 10, 0x1C));
  p.i32(sw(4, 10, 0x20));
  p.i32(sw(5, 10, 0x24));
  p.i32(sw(6, 10, 0x28));
  p.i32(sw(7, 10, 0x2C));
  p.i32(lui(1, 0x01000000u));
  p.i32(ori(1, 1, 0x0F0));
  p.i32(orc_b(3, 1));          // 0xFF0000FF
  p.i32(sext_b(4, 1));         // 0xFFFFFFF0
  p.i32(sext_h(5, 4));         // 0xFFFFFFF0
  p.i32(zext_h(6, 4));         // 0x0000FFF0
  p.i32(sw(3, 10, 0x30));
  p.i32(sw(4, 10, 0x34));
  p.i32(sw(5, 10, 0x38));
  p.i32(sw(6, 10, 0x3C));
  p.i32(addi(1, 0, -5));
  p.i32(addi(2, 0, 3));
  p.i32(max_s(3, 1, 2));       // 3
  p.i32(min_u(4, 1, 2));       // 3
  p.i32(lui(1, 0x80000000u));
  p.i32(addi(2, 0, 1));
  p.i32(rol(5, 1, 2));         // 1
  p.i32(ror(6, 2, 1));         // 1
  p.i32(sw(3, 10, 0x40));
  p.i32(sw(4, 10, 0x44));
  p.i32(sw(5, 10, 0x48));
  p.i32(sw(6, 10, 0x4C));
  p.i32(addi(2, 0, 4));
  p.i32(bset(3, 0, 2));        // 16
  p.i32(bclr(4, 3, 2));        // 0
  p.i32(binv(5, 4, 2));        // 16
  p.i32(bext(6, 5, 2));        // 1
  p.i32(bseti(7, 0, 6));       // 64
  p.i32(sw(3, 10, 0x50));
  p.i32(sw(4, 10, 0x54));
  p.i32(sw(5, 10, 0x58));
  p.i32(sw(6, 10, 0x5C));
  p.i32(sw(7, 10, 0x60));
  // Zbc
  p.i32(lui(1, 0x80000000u));
  p.i32(ori(1, 1, 0x005));     // 0x80000005
  p.i32(addi(2, 0, 0x007));
  p.i32(clmul(3, 1, 2));       // 0x0000001F
  p.i32(clmulh(4, 1, 2));      // 0x00000003
  p.i32(clmulr(5, 1, 2));      // 0x00000007
  p.i32(sw(3, 10, 0x64));
  p.i32(sw(4, 10, 0x68));
  p.i32(sw(5, 10, 0x6C));
  emit_done(p, 0x555);

  h.reset(0x0000);
  h.run_until_pass();
  check_eq(h.read_data32(kPassAddr), 0x600D0555u, "bitmanip sentinel");
  check_eq(h.read_data32(0x20000000u), 0x40101106u, "misa RV32IMCBU");
  check_eq(h.read_data32(0x20000004u), 16u, "sh1add");
  check_eq(h.read_data32(0x20000008u), 22u, "sh2add");
  check_eq(h.read_data32(0x2000000Cu), 34u, "sh3add");
  check_eq(h.read_data32(0x20000010u), 0x0Au, "andn");
  check_eq(h.read_data32(0x20000014u), 0xFFFFFFF5u, "orn");
  check_eq(h.read_data32(0x20000018u), 0xFFFFFFF5u, "xnor");
  check_eq(h.read_data32(0x2000001Cu), 0x78563412u, "rev8");
  check_eq(h.read_data32(0x20000020u), 3u, "clz");
  check_eq(h.read_data32(0x20000024u), 3u, "ctz");
  check_eq(h.read_data32(0x20000028u), 13u, "cpop");
  check_eq(h.read_data32(0x2000002Cu), 0x81234567u, "rori");
  check_eq(h.read_data32(0x20000030u), 0xFF0000FFu, "orc.b");
  check_eq(h.read_data32(0x20000034u), 0xFFFFFFF0u, "sext.b");
  check_eq(h.read_data32(0x20000038u), 0xFFFFFFF0u, "sext.h");
  check_eq(h.read_data32(0x2000003Cu), 0x0000FFF0u, "zext.h");
  check_eq(h.read_data32(0x20000040u), 3u, "max");
  check_eq(h.read_data32(0x20000044u), 3u, "minu");
  check_eq(h.read_data32(0x20000048u), 1u, "rol");
  check_eq(h.read_data32(0x2000004Cu), 1u, "ror");
  check_eq(h.read_data32(0x20000050u), 16u, "bset");
  check_eq(h.read_data32(0x20000054u), 0u, "bclr");
  check_eq(h.read_data32(0x20000058u), 16u, "binv");
  check_eq(h.read_data32(0x2000005Cu), 1u, "bext");
  check_eq(h.read_data32(0x20000060u), 64u, "bseti");
  check_eq(h.read_data32(0x20000064u), 0x8000001Bu, "clmul");
  check_eq(h.read_data32(0x20000068u), 0x00000003u, "clmulh");
  check_eq(h.read_data32(0x2000006Cu), 0x00000007u, "clmulr");
}

}  // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  Harness h;

  test_rv32i_rvc(h);
  test_rv32m(h);
  test_lsu_traps(h);
  test_umode_pmp(h);
  test_zicfilp(h);
  test_zicfiss(h);
  test_bitmanip(h);
#if !defined(TEST_MGVL_PLIC)
  test_clic_wfi(h);
#else
  test_plic_clint(h);
#endif
  test_debug_triggers(h);
#if defined(TEST_MGVL_FI_ECC)
  test_fi_and_ecc(h);
#endif

  std::cout << "test_mgvl_core: " << g_checks << " checks, " << g_fails << " failures\n";
  if (g_fails != 0) {
    return 1;
  }
  std::cout << "PASS\n";
  return 0;
}
