// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Verilator C++ Unit Testbench for mgv_core_top (Magen V RV32IMFC + BM + CFI).
// Compile modes:
//   - Default: CLIC, PMP_EN=1, PMP_REGIONS=16, USER_MODE_EN=1, DBG_EN=1,
//              FAST_MUL=1, FPU_EN=1, CFI_EN=1, ICACHE_KB=8 (+define+RVFI)
//   - -DTEST_MGV_PLIC: RV_IRQ_CTRL=1 (PLIC/CLINT vectored MEI)

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include "Vmgv_core_top.h"
#include "verilated.h"

namespace {

constexpr uint32_t kCodeBase = 0x00000000u;
constexpr uint32_t kCodeSize = 0x00008000u;  // 32 KB
constexpr uint32_t kDataBase = 0x20000000u;
constexpr uint32_t kDataSize = 0x00008000u;  // 32 KB
constexpr uint32_t kPassAddr = 0x20007FF0u;
constexpr uint32_t kErrAddr  = 0x70000000u;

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

uint32_t f2u(float f) {
  uint32_t u = 0;
  std::memcpy(&u, &f, 4);
  return u;
}

// ---------------------------------------------------------------------------
// Struct Pack / Unpack Helpers (matches rtl/pkg/ahb5_pkg.sv & rv_isa_pkg.sv)
// ---------------------------------------------------------------------------
struct AhbM2S {
  uint32_t haddr;
  uint8_t  htrans;
  bool     hwrite;
  uint8_t  hsize;
  uint8_t  hburst;
  uint8_t  hprot;
  uint32_t hwdata;
};

template <typename WideT>
AhbM2S unpack_ahb_m2s(const WideT& raw) {
  const uint32_t* w = reinterpret_cast<const uint32_t*>(&raw);
  AhbM2S m{};
  m.hwdata = w[0];
  m.hprot  = static_cast<uint8_t>((w[1] >> 7) & 0x7Fu);
  m.hburst = static_cast<uint8_t>((w[1] >> 14) & 0x7u);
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
// RV32IMFC + Zba/Zbb/Zbs + Zicfilp/Zicfiss Encoders
// ---------------------------------------------------------------------------
uint32_t rv_r(uint32_t f7, uint32_t rs2, uint32_t rs1, uint32_t f3, uint32_t rd, uint32_t op) {
  return (f7 << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op;
}
uint32_t rv_i(int32_t imm, uint32_t rs1, uint32_t f3, uint32_t rd, uint32_t op) {
  return ((static_cast<uint32_t>(imm) & 0xFFFu) << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op;
}
uint32_t rv_s_op(int32_t imm, uint32_t rs2, uint32_t rs1, uint32_t f3, uint32_t op) {
  uint32_t u = static_cast<uint32_t>(imm) & 0xFFFu;
  return ((u >> 5) << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | ((u & 0x1Fu) << 7) | op;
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

uint32_t addi(uint32_t rd, uint32_t rs1, int32_t imm)  { return rv_i(imm, rs1, 0, rd, 0x13u); }
uint32_t ori(uint32_t rd, uint32_t rs1, int32_t imm)   { return rv_i(imm, rs1, 6, rd, 0x13u); }
uint32_t lui(uint32_t rd, uint32_t val)                { return rv_u(val >> 12, rd, 0x37u); }
uint32_t add(uint32_t rd, uint32_t rs1, uint32_t rs2)  { return rv_r(0x00, rs2, rs1, 0, rd, 0x33u); }
uint32_t mul(uint32_t rd, uint32_t rs1, uint32_t rs2)  { return rv_r(0x01, rs2, rs1, 0, rd, 0x33u); }
uint32_t mulh(uint32_t rd, uint32_t rs1, uint32_t rs2) { return rv_r(0x01, rs2, rs1, 1, rd, 0x33u); }
uint32_t div_s(uint32_t rd, uint32_t rs1, uint32_t rs2) { return rv_r(0x01, rs2, rs1, 4, rd, 0x33u); }
uint32_t rem_s(uint32_t rd, uint32_t rs1, uint32_t rs2) { return rv_r(0x01, rs2, rs1, 6, rd, 0x33u); }
uint32_t lw(uint32_t rd, uint32_t rs1, int32_t imm)    { return rv_i(imm, rs1, 2, rd, 0x03u); }
uint32_t sw(uint32_t rs2, uint32_t rs1, int32_t imm)   { return rv_s_op(imm, rs2, rs1, 2, 0x23u); }
uint32_t jal(uint32_t rd, int32_t imm)                 { return rv_j(imm, rd); }
uint32_t jalr(uint32_t rd, uint32_t rs1, int32_t imm)  { return rv_i(imm, rs1, 0, rd, 0x67u); }
uint32_t bne(uint32_t rs1, uint32_t rs2, int32_t imm)  { return rv_b(imm, rs2, rs1, 1); }

uint32_t csrrw(uint32_t rd, uint32_t csr, uint32_t rs1) { return rv_i(csr, rs1, 1, rd, 0x73u); }
uint32_t csrrs(uint32_t rd, uint32_t csr, uint32_t rs1) { return rv_i(csr, rs1, 2, rd, 0x73u); }
uint32_t csrrc(uint32_t rd, uint32_t csr, uint32_t rs1) { return rv_i(csr, rs1, 3, rd, 0x73u); }

// Bitmanip Zba / Zbb / Zbs
uint32_t sh1add(uint32_t rd, uint32_t rs1, uint32_t rs2) { return rv_r(0x10, rs2, rs1, 2, rd, 0x33u); }
uint32_t sh2add(uint32_t rd, uint32_t rs1, uint32_t rs2) { return rv_r(0x10, rs2, rs1, 4, rd, 0x33u); }
uint32_t sh3add(uint32_t rd, uint32_t rs1, uint32_t rs2) { return rv_r(0x10, rs2, rs1, 6, rd, 0x33u); }
uint32_t andn(uint32_t rd, uint32_t rs1, uint32_t rs2)   { return rv_r(0x20, rs2, rs1, 7, rd, 0x33u); }
uint32_t orn(uint32_t rd, uint32_t rs1, uint32_t rs2)    { return rv_r(0x20, rs2, rs1, 6, rd, 0x33u); }
uint32_t xnor(uint32_t rd, uint32_t rs1, uint32_t rs2)   { return rv_r(0x20, rs2, rs1, 4, rd, 0x33u); }
uint32_t clz(uint32_t rd, uint32_t rs1)                  { return rv_r(0x30, 0, rs1, 1, rd, 0x13u); }
uint32_t ctz(uint32_t rd, uint32_t rs1)                  { return rv_r(0x30, 1, rs1, 1, rd, 0x13u); }
uint32_t cpop(uint32_t rd, uint32_t rs1)                 { return rv_r(0x30, 2, rs1, 1, rd, 0x13u); }
uint32_t sext_b(uint32_t rd, uint32_t rs1)               { return rv_r(0x30, 4, rs1, 1, rd, 0x13u); }
uint32_t zext_h(uint32_t rd, uint32_t rs1)               { return rv_r(0x04, 0, rs1, 4, rd, 0x33u); }
uint32_t max_s(uint32_t rd, uint32_t rs1, uint32_t rs2)  { return rv_r(0x05, rs2, rs1, 6, rd, 0x33u); }
uint32_t min_u(uint32_t rd, uint32_t rs1, uint32_t rs2)  { return rv_r(0x05, rs2, rs1, 5, rd, 0x33u); }
uint32_t rol(uint32_t rd, uint32_t rs1, uint32_t rs2)    { return rv_r(0x30, rs2, rs1, 1, rd, 0x33u); }
uint32_t rev8(uint32_t rd, uint32_t rs1)                 { return rv_r(0x34, 24, rs1, 5, rd, 0x13u); }
uint32_t orc_b(uint32_t rd, uint32_t rs1)                { return rv_r(0x14, 7, rs1, 5, rd, 0x13u); }
uint32_t bset(uint32_t rd, uint32_t rs1, uint32_t rs2)   { return rv_r(0x14, rs2, rs1, 1, rd, 0x33u); }
uint32_t bclr(uint32_t rd, uint32_t rs1, uint32_t rs2)   { return rv_r(0x24, rs2, rs1, 1, rd, 0x33u); }
uint32_t binv(uint32_t rd, uint32_t rs1, uint32_t rs2)   { return rv_r(0x34, rs2, rs1, 1, rd, 0x33u); }
uint32_t bext(uint32_t rd, uint32_t rs1, uint32_t rs2)   { return rv_r(0x24, rs2, rs1, 5, rd, 0x33u); }

// RV32F
uint32_t flw(uint32_t fd, uint32_t rs1, int32_t imm)     { return rv_i(imm, rs1, 2, fd, 0x07u); }
uint32_t fsw(uint32_t fs2, uint32_t rs1, int32_t imm)    { return rv_s_op(imm, fs2, rs1, 2, 0x27u); }
uint32_t fadd_s(uint32_t fd, uint32_t fs1, uint32_t fs2, uint32_t rm = 0) {
  return rv_r(0x00, fs2, fs1, rm, fd, 0x53u);
}
uint32_t fmadd_s(uint32_t fd, uint32_t fs1, uint32_t fs2, uint32_t fs3, uint32_t rm = 0) {
  return (fs3 << 27) | (fs2 << 20) | (fs1 << 15) | (rm << 12) | (fd << 7) | 0x43u;
}
uint32_t fdiv_s(uint32_t fd, uint32_t fs1, uint32_t fs2, uint32_t rm = 0) {
  return rv_r(0x0C, fs2, fs1, rm, fd, 0x53u);
}
uint32_t fsqrt_s(uint32_t fd, uint32_t fs1, uint32_t rm = 0) {
  return rv_r(0x2C, 0, fs1, rm, fd, 0x53u);
}
uint32_t fcvt_w_s(uint32_t rd, uint32_t fs1, uint32_t rm = 1) {
  return rv_r(0x60, 0, fs1, rm, rd, 0x53u);
}
uint32_t fcvt_s_w(uint32_t fd, uint32_t rs1, uint32_t rm = 0) {
  return rv_r(0x68, 0, rs1, rm, fd, 0x53u);
}
uint32_t fmv_x_w(uint32_t rd, uint32_t fs1) { return rv_r(0x70, 0, fs1, 0, rd, 0x53u); }
uint32_t fmv_w_x(uint32_t fd, uint32_t rs1) { return rv_r(0x78, 0, rs1, 0, fd, 0x53u); }

// Zicfilp / Zicfiss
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

constexpr uint32_t kInsnEcall  = 0x00000073u;
constexpr uint32_t kInsnMret   = 0x30200073u;
constexpr uint32_t kInsnWfi    = 0x10500073u;
constexpr uint32_t kInsnFenceI = 0x0000100Fu;
constexpr uint32_t kInsnNop    = 0x00000013u;

uint16_t c_li(uint32_t rd, int32_t imm) {
  uint32_t u = static_cast<uint32_t>(imm) & 0x3Fu;
  return static_cast<uint16_t>((2u << 13) | (((u >> 5) & 1u) << 12) | (rd << 7) |
                               ((u & 0x1Fu) << 2) | 1u);
}
uint16_t c_add(uint32_t rd, uint32_t rs2) {
  return static_cast<uint16_t>((4u << 13) | (1u << 12) | (rd << 7) | (rs2 << 2) | 2u);
}
uint16_t c_j(int32_t imm) {
  uint32_t u = static_cast<uint32_t>(imm);
  return static_cast<uint16_t>((5u << 13) | (((u >> 11) & 1u) << 12) | (((u >> 4) & 1u) << 11) |
                               (((u >> 8) & 3u) << 9) | (((u >> 10) & 1u) << 8) |
                               (((u >> 6) & 1u) << 7) | (((u >> 7) & 1u) << 6) |
                               (((u >> 1) & 7u) << 3) | (((u >> 5) & 1u) << 2) | 1u);
}

// ---------------------------------------------------------------------------
// Harness supporting AHB5 INCR8/WRAP4 refills (magen_v_icache_2way) + 2-cyc ERR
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
  Vmgv_core_top top;
  std::vector<uint8_t> code;
  std::vector<uint8_t> data;
  AhbState cahb;
  AhbState sahb;
  uint64_t mtime = 0;
  uint32_t clic_ack_cnt = 0;
  bool     clic_clear_on_ack = true;
  bool     clic_valid = false;
  uint16_t clic_id    = 0;
  uint8_t  clic_level = 0;
  bool     clic_shv   = false;
#ifdef RVFI
  uint32_t rvfi_cnt = 0;
  uint32_t rvfi_trap_cnt = 0;
  uint32_t rvfi_fp_rd_nonzero = 0;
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
    if (off + 4 <= code.size()) std::memcpy(&code[off], &val, 4);
  }

  void write_code16(uint32_t addr, uint16_t val) {
    uint32_t off = addr - kCodeBase;
    if (off + 2 <= code.size()) std::memcpy(&code[off], &val, 2);
  }

  void write_data32(uint32_t addr, uint32_t val) {
    uint32_t off = addr - kDataBase;
    if (off + 4 <= data.size()) std::memcpy(&data[off], &val, 4);
  }

  uint32_t read_data32(uint32_t addr) const {
    uint32_t off = addr - kDataBase;
    uint32_t v = 0;
    if (off + 4 <= data.size()) std::memcpy(&v, &data[off], 4);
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
    if (cahb.active && cahb.err) {
      top.cahb_s2m_i = pack_ahb_s2m(0, !cahb.err_c1, true);
    } else if (cahb.active) {
      uint32_t rd = 0;
      read_bus32(cahb.addr, rd);
      top.cahb_s2m_i = pack_ahb_s2m(rd, true, false);
    } else {
      top.cahb_s2m_i = pack_ahb_s2m(0, true, false);
    }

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
    rvfi_fp_rd_nonzero = 0;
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

    top.clk = 0;
    update_bus_responses();
    top.eval();
    AhbM2S cm = unpack_ahb_m2s(top.cahb_m2s_o);
    AhbM2S sm = unpack_ahb_m2s(top.sahb_m2s_o);
    bool c_hready = ((top.cahb_s2m_i >> 2) & 1u) != 0;
    bool s_hready = ((top.sahb_s2m_i >> 2) & 1u) != 0;

    bool ack = (top.clic_ack_o != 0);
#ifdef RVFI
    RvfiPkt rp = unpack_rvfi(top.rvfi_o);
    if (rp.valid) {
      if (rp.order != rvfi_exp_order) rvfi_order_ok = false;
      ++rvfi_exp_order;
      ++rvfi_cnt;
      if (rp.trap) ++rvfi_trap_cnt;
      // FP-rd instructions (FLW=0x07, FMADD=0x43) must emit rd_addr=0, rd_wdata=0
      uint32_t op = rp.insn & 0x7Fu;
      if ((op == 0x07u || op == 0x43u) && (rp.rd_addr != 0 || rp.rd_wdata != 0)) {
        ++rvfi_fp_rd_nonzero;
      }
    }
#endif

    if (s_hready && sahb.active && sahb.write && !sahb.err) {
      write_bus(sahb.addr, sahb.size, sm.hwdata);
    }

    top.clk = 1;
    top.eval();

    if (ack) {
      ++clic_ack_cnt;
      if (clic_clear_on_ack) clic_valid = false;
    }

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

  void run_until_pass(int max_cycles = 12000) {
    for (int i = 0; i < max_cycles; ++i) {
      step();
      if (read_data32(kPassAddr) != 0) return;
    }
  }
};

struct Prog {
  Harness& h;
  uint32_t pc;
  Prog(Harness& hr, uint32_t start_pc) : h(hr), pc(start_pc) {}
  void i32(uint32_t insn) { h.write_code32(pc, insn); pc += 4; }
  void i16(uint16_t insn) { h.write_code16(pc, insn); pc += 2; }
};

void emit_done(Prog& p, uint32_t code_lo) {
  p.i32(lui(11, 0x600D0000u));
  p.i32(ori(11, 11, static_cast<int32_t>(code_lo)));
  p.i32(lui(12, 0x20008000u));
  p.i32(sw(11, 12, -16));  // 0x2000_7FF0
  p.i16(c_j(0));
}

// ---------------------------------------------------------------------------
// Test 1: RV32IMC + Zba/Zbb/Zbs Bitmanip + BTB/RAS + MISA check
// ---------------------------------------------------------------------------
void test_rv32imc_bm_btb(Harness& h) {
  h.clear_mem();
  Prog p(h, 0x0000);
  p.i32(lui(10, kDataBase));
  // MISA check (MXL=01, I, M, C, F, U => 0x4010_1124)
  p.i32(csrrs(1, 0x301, 0));
  p.i32(sw(1, 10, 0x00));
  // RVC word-boundary span
  p.i16(c_li(2, 13));
  p.i32(addi(3, 2, 29));      // 42
  p.i16(c_add(3, 2));         // 55
  p.i32(sw(3, 10, 0x04));
  // RV32M (2-stage DSP MUL + DIV/REM)
  p.i32(addi(4, 0, -7));
  p.i32(addi(5, 0, 6));
  p.i32(mul(6, 4, 5));        // -42
  p.i32(mulh(7, 4, 5));       // -1
  p.i32(div_s(8, 6, 5));      // -7
  p.i32(rem_s(9, 4, 5));      // -1
  p.i32(sw(6, 10, 0x08));
  p.i32(sw(7, 10, 0x0C));
  p.i32(sw(8, 10, 0x10));
  p.i32(sw(9, 10, 0x14));
  // Bitmanip Zba/Zbb/Zbs
  p.i32(addi(1, 0, 3));
  p.i32(addi(2, 0, 10));
  p.i32(sh1add(3, 1, 2));     // 16
  p.i32(sh2add(4, 1, 2));     // 22
  p.i32(sh3add(5, 1, 2));     // 34
  p.i32(sw(3, 10, 0x18));
  p.i32(sw(4, 10, 0x1C));
  p.i32(sw(5, 10, 0x20));
  p.i32(lui(1, 0x12345000u));
  p.i32(ori(1, 1, 0x678));
  p.i32(rev8(3, 1));          // 0x78563412
  p.i32(clz(4, 1));           // 3
  p.i32(ctz(5, 1));           // 3
  p.i32(cpop(6, 1));          // popcnt(0x12345678) = 13
  p.i32(sw(3, 10, 0x24));
  p.i32(sw(4, 10, 0x28));
  p.i32(sw(5, 10, 0x2C));
  p.i32(sw(6, 10, 0x30));
  p.i32(addi(1, 0, 0x0F));
  p.i32(addi(2, 0, 0x05));
  p.i32(andn(3, 1, 2));       // 0x0A
  p.i32(orn(4, 2, 1));        // ~0x0A
  p.i32(xnor(5, 1, 2));       // ~(0x0A)
  p.i32(sw(3, 10, 0x34));
  p.i32(sw(4, 10, 0x38));
  p.i32(sw(5, 10, 0x3C));
  p.i32(lui(1, 0x01000000u));
  p.i32(ori(1, 1, 0x0F0));
  p.i32(orc_b(3, 1));         // 0xFF0000FF
  p.i32(sext_b(4, 1));        // 0xFFFFFFF0
  p.i32(zext_h(5, 4));        // 0x0000FFF0
  p.i32(addi(2, 0, 4));
  p.i32(bset(6, 0, 2));       // 16
  p.i32(bclr(7, 6, 2));       // 0
  p.i32(binv(8, 7, 2));       // 16
  p.i32(bext(9, 8, 2));       // 1
  p.i32(sw(3, 10, 0x40));
  p.i32(sw(4, 10, 0x44));
  p.i32(sw(5, 10, 0x48));
  p.i32(sw(6, 10, 0x4C));
  p.i32(sw(7, 10, 0x50));
  p.i32(sw(8, 10, 0x54));
  p.i32(sw(9, 10, 0x58));
  p.i32(addi(1, 0, -5));
  p.i32(addi(2, 0, 3));
  p.i32(max_s(3, 1, 2));      // 3
  p.i32(min_u(4, 1, 2));      // 3
  p.i32(lui(1, 0x80000000u));
  p.i32(addi(2, 0, 1));
  p.i32(rol(5, 1, 2));        // 1
  p.i32(sw(3, 10, 0x5C));
  p.i32(sw(4, 10, 0x60));
  p.i32(sw(5, 10, 0x64));
  // Zbc carry-less multiply
  p.i32(lui(1, 0x80000000u));
  p.i32(ori(1, 1, 0x005));    // 0x80000005
  p.i32(addi(2, 0, 0x007));
  p.i32(rv_r(0x05, 2, 1, 1, 3, 0x33u));  // clmul
  p.i32(rv_r(0x05, 2, 1, 3, 4, 0x33u));  // clmulh
  p.i32(rv_r(0x05, 2, 1, 2, 5, 0x33u));  // clmulr
  p.i32(sw(3, 10, 0x6C));
  p.i32(sw(4, 10, 0x70));
  p.i32(sw(5, 10, 0x74));
  // BTB/RAS loop + nested calls
  p.i32(addi(14, 0, 0));      // sum = 0
  p.i32(addi(15, 0, 6));      // count = 6
  uint32_t loop_pc = p.pc;
  p.i32(jal(1, 0x300 - static_cast<int32_t>(p.pc)));  // call fn at 0x300
  p.i32(addi(15, 15, -1));
  p.i32(bne(15, 0, static_cast<int32_t>(loop_pc - p.pc)));
  p.i32(sw(14, 10, 0x68));    // 6 * 7 = 42
  emit_done(p, 0x111);

  Prog fn(h, 0x0300);
  fn.i32(addi(14, 14, 7));
  fn.i32(jalr(0, 1, 0));

  h.reset(0x0000);
  h.run_until_pass();
  check_eq(h.read_data32(kPassAddr), 0x600D0111u, "imc_bm_btb sentinel");
  check_eq(h.read_data32(0x20000000u), 0x40101126u, "misa RV32IMCBFU");
  check_eq(h.read_data32(0x2000006Cu), 0x8000001Bu, "clmul");
  check_eq(h.read_data32(0x20000070u), 0x00000003u, "clmulh");
  check_eq(h.read_data32(0x20000074u), 0x00000007u, "clmulr");
  check_eq(h.read_data32(0x20000004u), 55u, "rvc span");
  check_eq(h.read_data32(0x20000008u), static_cast<uint32_t>(-42), "mul");
  check_eq(h.read_data32(0x2000000Cu), 0xFFFFFFFFu, "mulh");
  check_eq(h.read_data32(0x20000010u), static_cast<uint32_t>(-7), "div");
  check_eq(h.read_data32(0x20000014u), static_cast<uint32_t>(-1), "rem");
  check_eq(h.read_data32(0x20000018u), 16u, "sh1add");
  check_eq(h.read_data32(0x2000001Cu), 22u, "sh2add");
  check_eq(h.read_data32(0x20000020u), 34u, "sh3add");
  check_eq(h.read_data32(0x20000024u), 0x78563412u, "rev8");
  check_eq(h.read_data32(0x20000028u), 3u, "clz");
  check_eq(h.read_data32(0x2000002Cu), 3u, "ctz");
  check_eq(h.read_data32(0x20000030u), 13u, "cpop");
  check_eq(h.read_data32(0x20000034u), 0x0Au, "andn");
  check_eq(h.read_data32(0x20000038u), 0xFFFFFFF5u, "orn");
  check_eq(h.read_data32(0x2000003Cu), 0xFFFFFFF5u, "xnor");
  check_eq(h.read_data32(0x20000040u), 0xFF0000FFu, "orc.b");
  check_eq(h.read_data32(0x20000044u), 0xFFFFFFF0u, "sext.b");
  check_eq(h.read_data32(0x20000048u), 0x0000FFF0u, "zext.h");
  check_eq(h.read_data32(0x2000004Cu), 16u, "bset");
  check_eq(h.read_data32(0x20000050u), 0u, "bclr");
  check_eq(h.read_data32(0x20000054u), 16u, "binv");
  check_eq(h.read_data32(0x20000058u), 1u, "bext");
  check_eq(h.read_data32(0x2000005Cu), 3u, "max");
  check_eq(h.read_data32(0x20000060u), 3u, "minu");
  check_eq(h.read_data32(0x20000064u), 1u, "rol");
  check_eq(h.read_data32(0x20000068u), 42u, "btb/ras loop+call");
#ifdef RVFI
  check_true(h.rvfi_order_ok && h.rvfi_cnt > 40, "rvfi monotonic order");
#endif
}

// ---------------------------------------------------------------------------
// Test 2: RV32F (mstatus.FS=0 trap, enable FS, FLW/FSW/FADD/FMADD/FDIV/FSQRT/FCVT/FMV/fcsr)
// ---------------------------------------------------------------------------
void test_rv32f(Harness& h) {
  h.clear_mem();
  h.write_data32(0x20000000u, f2u(2.5f));
  h.write_data32(0x20000004u, f2u(3.0f));
  h.write_data32(0x20000008u, f2u(1.5f));
  h.write_data32(0x2000000Cu, f2u(9.0f));

  Prog p(h, 0x0000);
  p.i32(lui(10, kDataBase));
  p.i32(addi(8, 0, 0x200));
  p.i32(csrrw(0, 0x305, 8));    // mtvec = 0x200
  // mstatus.FS is 00 at reset -> FLW and FCSR read must trap illegal (cause=2)
  p.i32(flw(0, 10, 0));
  p.i32(csrrs(1, 0x003, 0));
  // Enable mstatus.FS = 01 (Initial = 0x2000)
  p.i32(lui(2, 0x00002000u));
  p.i32(csrrw(0, 0x300, 2));
  // FLW f1=2.5, f2=3.0, f3=1.5, f4=9.0
  p.i32(flw(1, 10, 0x00));
  p.i32(flw(2, 10, 0x04));
  p.i32(flw(3, 10, 0x08));
  p.i32(flw(4, 10, 0x0C));
  // Check mstatus became Dirty (FS=11, SD=1 -> 0x80006000)
  p.i32(csrrs(5, 0x300, 0));
  p.i32(sw(5, 10, 0x20));
  // FADD f5 = 2.5 + 3.0 = 5.5
  p.i32(fadd_s(5, 1, 2));
  p.i32(fsw(5, 10, 0x24));
  // FMADD f6 = 2.5 * 3.0 + 1.5 = 9.0
  p.i32(fmadd_s(6, 1, 2, 3));
  p.i32(fsw(6, 10, 0x28));
  // FDIV f7 = 9.0 / 3.0 = 3.0
  p.i32(fdiv_s(7, 4, 2));
  p.i32(fsw(7, 10, 0x2C));
  // FSQRT f8 = sqrt(9.0) = 3.0
  p.i32(fsqrt_s(8, 4));
  p.i32(fsw(8, 10, 0x30));
  // FCVT.S.W f9 = float(7), FCVT.W.S x6 = int(5.5) = 5
  p.i32(addi(7, 0, 7));
  p.i32(fcvt_s_w(9, 7));
  p.i32(fsw(9, 10, 0x34));
  p.i32(fcvt_w_s(6, 5, 1));     // RTZ -> 5
  p.i32(sw(6, 10, 0x38));
  // FMV.W.X + FMV.X.W
  p.i32(lui(7, 0x3F800000u));   // 1.0f
  p.i32(fmv_w_x(10, 7));
  p.i32(fmv_x_w(9, 10));
  p.i32(sw(9, 10, 0x3C));
  // FCSR write/readback (frm=1, fflags=0x05 -> 0x25)
  p.i32(addi(7, 0, 0x25));
  p.i32(csrrw(0, 0x003, 7));
  p.i32(csrrs(9, 0x003, 0));
  p.i32(sw(9, 10, 0x40));
  // Illegal rm=5 on FADD -> trap cause=2
  p.i32(fadd_s(11, 1, 2, 5));
  emit_done(p, 0x222);

  // Trap handler at 0x200: log mcause into [0x2000_0050 + 4*x20], advance mepc+4
  Prog t(h, 0x0200);
  t.i32(csrrs(14, 0x342, 0));
  t.i32(addi(15, 10, 0x50));
  t.i32(add(15, 15, 20));
  t.i32(sw(14, 15, 0));
  t.i32(addi(20, 20, 4));
  t.i32(csrrs(16, 0x341, 0));
  t.i32(addi(16, 16, 4));
  t.i32(csrrw(0, 0x341, 16));
  t.i32(kInsnMret);

  h.reset(0x0000);
  h.run_until_pass();
  check_eq(h.read_data32(kPassAddr), 0x600D0222u, "rv32f sentinel");
  check_eq(h.read_data32(0x20000050u) & 0xFFFFu, 2u, "flw fs=0 trap illegal");
  check_eq(h.read_data32(0x20000054u) & 0xFFFFu, 2u, "fcsr fs=0 trap illegal");
  check_eq(h.read_data32(0x20000058u) & 0xFFFFu, 2u, "fadd rm=5 trap illegal");
  check_eq(h.read_data32(0x20000020u) & 0x80006000u, 0x80006000u, "mstatus SD=1 FS=Dirty");
  check_eq(h.read_data32(0x20000024u), f2u(5.5f), "fadd 2.5+3.0=5.5");
  check_eq(h.read_data32(0x20000028u), f2u(9.0f), "fmadd 2.5*3+1.5=9.0");
  check_eq(h.read_data32(0x2000002Cu), f2u(3.0f), "fdiv 9/3=3.0");
  check_eq(h.read_data32(0x20000030u), f2u(3.0f), "fsqrt 9=3.0");
  check_eq(h.read_data32(0x20000034u), f2u(7.0f), "fcvt.s.w 7");
  check_eq(h.read_data32(0x20000038u), 5u, "fcvt.w.s 5.5 -> 5");
  check_eq(h.read_data32(0x2000003Cu), 0x3F800000u, "fmv.w.x/x.w");
  check_eq(h.read_data32(0x20000040u), 0x25u, "fcsr rw");
#ifdef RVFI
  check_eq(h.rvfi_fp_rd_nonzero, 0u, "rvfi fp-rd emits rd_addr=0/rd_wdata=0");
#endif
}

// ---------------------------------------------------------------------------
// Test 3: Zicfilp (LPAD valid, missing/bad-label fault, x1/x5/x7 exempt, MPELP)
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
  // Case B (at 0x304 after valid return): JALR via x1 (exempt) -> non-LPAD target OK
  // Case C: non-exempt JALR via x13 -> non-LPAD target 0x320 -> fault mcause=18, mtval=2
  //         Trap handler records mstatush.MPELP=1, clears it via MRET check
  Prog t300(h, 0x0300);
  t300.i32(lpad(0x00123));      // valid LPAD! clears ELP
  t300.i32(addi(3, 0, 0xAA));
  t300.i32(sw(3, 10, 0x00));
  // Exempt jump via x1 -> 0x340 (no LPAD there)
  t300.i32(addi(1, 0, 0x340));
  t300.i32(jalr(0, 1, 0));

  Prog t340(h, 0x0340);
  t340.i32(addi(3, 0, 0xBB));
  t340.i32(sw(3, 10, 0x04));
  // Non-exempt jump via x13 -> 0x360 (no LPAD!) -> SW_CHECK fault (18, mtval=2)
  t340.i32(addi(13, 0, 0x360));
  t340.i32(jalr(0, 13, 0));

  Prog t360(h, 0x0360);
  t360.i32(addi(3, 0, 0xCC));
  t360.i32(sw(3, 10, 0x08));
  // Non-exempt jump via x13 -> 0x380 (LPAD with wrong label!) -> fault (18, mtval=2)
  t360.i32(lui(7, 0x00555000u));
  t360.i32(addi(13, 0, 0x380));
  t360.i32(jalr(0, 13, 0));

  Prog t380(h, 0x0380);
  t380.i32(lpad(0x00999));      // mismatch!
  emit_done(t380, 0x333);

  // Trap handler at 0x200
  // On trap 0 (0x360): record mcause, mtval, mstatush; restore mepc=0x360 with MPELP=1?
  // First verify mstatush.MPELP == 1, then clear MPELP=0 to resume at 0x360.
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
  check_eq(h.read_data32(0x20000010u) & 0xFFFFu, 18u, "missing lpad mcause=18");
  check_eq(h.read_data32(0x20000014u), 2u, "missing lpad mtval=2");
  check_eq(h.read_data32(0x20000018u), 0x200u, "mstatush.MPELP=1 saved on trap");
  check_eq(h.read_data32(0x2000001Cu) & 0xFFFFu, 18u, "bad label mcause=18");
  check_eq(h.read_data32(0x20000020u), 2u, "bad label mtval=2");
  check_eq(h.read_data32(0x20000024u), 0x200u, "mstatush.MPELP=1 saved on trap 2");
}

// ---------------------------------------------------------------------------
// Test 4: Zicfiss (SSP, SSRD, SSPUSH/SSPOPCHK match & fault, SSAMOSWAP.W + misalign)
// ---------------------------------------------------------------------------
void test_zicfiss(Harness& h) {
  h.clear_mem();
  h.write_data32(0x20000100u, 0x11223344u);  // initial word for SSAMOSWAP.W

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
  p.i32(addi(1, 1, -1));        // 0x3FFFFFFF -> full 32-bit NAPOT
  p.i32(csrrw(0, 0x3B0, 1));
  p.i32(addi(1, 0, 0x1F));      // NAPOT RWX
  p.i32(csrrw(0, 0x3A0, 1));
  p.i32(addi(1, 0, 0x300));
  p.i32(csrrw(0, 0x341, 1));
  p.i32(lui(1, 0x00002000u));
  p.i32(addi(1, 1, -0x800));    // clear MPP -> U
  p.i32(csrrc(0, 0x300, 1));
  p.i32(kInsnMret);

  // U-mode shadow stack test at 0x300
  Prog u(h, 0x0300);
  u.i32(ssrd(13));              // read ssp = 0x2000_0200
  u.i32(sw(13, 10, 0x08));
  u.i32(lui(1, 0x00001000u));
  u.i32(ori(1, 1, 0x234));
  u.i32(sspush(1));             // push 0x1234 -> ssp = 0x2000_01FC
  u.i32(ssrd(13));
  u.i32(sw(13, 10, 0x0C));
  u.i32(sspopchk(1));           // match! ssp = 0x2000_0200
  u.i32(sspush(1));             // push 0x1234 again
  u.i32(addi(1, 1, 4));         // corrupt ra -> 0x1238
  u.i32(sspopchk(1));           // mismatch! -> mcause=18, mtval=3
  u.i32(kInsnEcall);            // finish via M-mode

  // Trap handler at 0x200
  Prog t(h, 0x0200);
  t.i32(csrrs(14, 0x342, 0));   // mcause
  t.i32(csrrs(15, 0x343, 0));   // mtval
  t.i32(addi(16, 10, 0x20));
  t.i32(add(16, 16, 20));
  t.i32(sw(14, 16, 0x00));
  t.i32(sw(15, 16, 0x04));
  t.i32(addi(20, 20, 8));
  // If trap 3 (ecall from U, x20 == 24), write sentinel
  t.i32(addi(17, 0, 24));
  t.i32(bne(20, 17, 22));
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
  check_eq(h.read_data32(0x20000020u) & 0xFFFFu, 7u, "ssamoswap misalign cause=7");
  check_eq(h.read_data32(0x20000028u) & 0xFFFFu, 18u, "sspopchk mismatch cause=18");
  check_eq(h.read_data32(0x2000002Cu), 3u, "sspopchk mismatch mtval=3");
  check_eq(h.read_data32(0x20000030u) & 0xFFFFu, 8u, "umode ecall cause=8");
}

// ---------------------------------------------------------------------------
// Test 5: FENCE.I self-modifying code through magen_v_icache_2way + 16-region PMP
// ---------------------------------------------------------------------------
void test_fence_i_and_pmp16(Harness& h) {
  h.clear_mem();
  Prog p(h, 0x0000);
  p.i32(lui(10, kDataBase));
  p.i32(addi(8, 0, 0x200));
  p.i32(csrrw(0, 0x305, 8));    // mtvec = 0x200
  // Call 0x400 (returns x3=11), store result
  p.i32(jal(1, 0x400 - static_cast<int32_t>(p.pc)));
  p.i32(sw(3, 10, 0x00));
  // Overwrite instruction at 0x400 with ADDI x3, x0, 99
  p.i32(lui(4, 0x06300000u));
  p.i32(ori(4, 4, 0x193));      // 0x06300193 = addi x3, x0, 99
  p.i32(addi(5, 0, 0x400));
  p.i32(sw(4, 5, 0));
  p.i32(kInsnFenceI);
  // Call 0x400 again -> MUST return 99!
  p.i32(jal(1, 0x400 - static_cast<int32_t>(p.pc)));
  p.i32(sw(3, 10, 0x04));
  // Test 16-region PMP using region 15 (pmpaddr15=0x3BF, pmpcfg3=0x3A3[31:24])
  // Region 0..14 OFF; wait: set region 0 = code R+X (0x1D), region 15 = data R-only (0x19)
  p.i32(lui(1, 0x00002000u));
  p.i32(addi(1, 1, -1));        // 0x1FFF -> 0x0000_0000..0x0000_FFFF
  p.i32(csrrw(0, 0x3B0, 1));    // pmpaddr0
  p.i32(addi(1, 0, 0x1D));      // PMP0: NAPOT R|X
  p.i32(csrrw(0, 0x3A0, 1));    // pmpcfg0
  p.i32(lui(2, 0x08000000u));
  p.i32(ori(2, 2, 0x1FF));      // 4 KB NAPOT at 0x2000_0000
  p.i32(csrrw(0, 0x3BF, 2));    // pmpaddr15
  p.i32(lui(3, 0x19000000u));   // PMP15 in pmpcfg3[31:24]: NAPOT R-only
  p.i32(csrrw(0, 0x3A3, 3));    // pmpcfg3
  // Drop to U-mode at 0x300
  p.i32(addi(4, 0, 0x300));
  p.i32(csrrw(0, 0x341, 4));
  p.i32(lui(5, 0x00002000u));
  p.i32(addi(5, 5, -0x800));
  p.i32(csrrc(0, 0x300, 5));
  p.i32(kInsnMret);

  Prog s400(h, 0x0400);
  s400.i32(addi(3, 0, 11));
  s400.i32(jalr(0, 1, 0));

  Prog u(h, 0x0300);
  u.i32(sw(3, 10, 0x08));       // DENIED by PMP15 -> cause 7
  u.i16(c_j(0));

  Prog t(h, 0x0200);
  t.i32(csrrs(14, 0x342, 0));
  t.i32(sw(14, 10, 0x10));
  emit_done(t, 0x555);

  h.reset(0x0000);
  h.run_until_pass();
  check_eq(h.read_data32(kPassAddr), 0x600D0555u, "fence_i_pmp16 sentinel");
  check_eq(h.read_data32(0x20000000u), 11u, "before fence.i");
  check_eq(h.read_data32(0x20000004u), 99u, "after fence.i (icache invalidated)");
  check_eq(h.read_data32(0x20000010u) & 0xFFFFu, 7u, "pmp15 store access fault");
}

#if !defined(TEST_MGV_PLIC)
void test_irq(Harness& h) {
  h.clear_mem();
  Prog p(h, 0x0000);
  p.i32(lui(10, kDataBase));
  p.i32(addi(1, 0, 0x203));     // CLIC mtvec
  p.i32(csrrw(0, 0x305, 1));
  p.i32(addi(2, 0, 0x300));     // mtvt
  p.i32(csrrw(0, 0x307, 2));
  p.i32(addi(3, 0, 0x08));      // MIE
  p.i32(csrrw(0, 0x300, 3));
  p.i32(kInsnWfi);
  emit_done(p, 0x666);

  h.write_code32(0x0340, 0x0400);  // ID 16 -> 0x400
  Prog hv(h, 0x0400);
  hv.i32(csrrs(14, 0xFB1, 0));
  hv.i32(csrrs(15, 0x342, 0));
  hv.i32(sw(14, 10, 0));
  hv.i32(sw(15, 10, 4));
  hv.i32(kInsnMret);

  h.reset(0x0000);
  for (int i = 0; i < 120 && !h.top.sleeping_o; ++i) h.step();
  check_true(h.top.sleeping_o != 0, "clic wfi slept");
  h.clic_valid = true;
  h.clic_id = 16;
  h.clic_level = 0x80;
  h.clic_shv = true;
  h.run_until_pass();
  check_eq(h.read_data32(kPassAddr), 0x600D0666u, "clic irq sentinel");
  check_eq(h.read_data32(0x20000000u) >> 24, 0x80u, "clic mil=0x80");
  check_eq(h.read_data32(0x20000004u) & 0xFFFu, 16u, "clic id=16");
  check_eq(h.clic_ack_cnt, 1u, "clic ack=1");
}
#else
void test_irq(Harness& h) {
  h.clear_mem();
  Prog p(h, 0x0000);
  p.i32(lui(10, kDataBase));
  p.i32(addi(1, 0, 0x201));     // vectored mtvec
  p.i32(csrrw(0, 0x305, 1));
  p.i32(lui(2, 0x00001000u));
  p.i32(addi(2, 2, -0x780));    // MEIE | MTIE
  p.i32(csrrw(0, 0x304, 2));
  p.i32(addi(3, 0, 0x08));      // MIE
  p.i32(csrrw(0, 0x300, 3));
  p.i32(kInsnWfi);
  emit_done(p, 0x667);

  Prog hv(h, 0x022C);
  hv.i32(csrrs(14, 0x342, 0));
  hv.i32(sw(14, 10, 0));
  hv.i32(kInsnMret);

  h.reset(0x0000);
  for (int i = 0; i < 120 && !h.top.sleeping_o; ++i) h.step();
  check_true(h.top.sleeping_o != 0, "plic wfi slept");
  h.top.ext_irq_i = 1;
  for (int i = 0; i < 120 && h.read_data32(0x20000000u) == 0; ++i) h.step();
  h.top.ext_irq_i = 0;
  h.run_until_pass();
  check_eq(h.read_data32(kPassAddr), 0x600D0667u, "plic irq sentinel");
  check_eq(h.read_data32(0x20000000u), 0x8000000Bu, "plic vectored MEI");
}
#endif

}  // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  Harness h;

  test_rv32imc_bm_btb(h);
  test_rv32f(h);
  test_zicfilp(h);
  test_zicfiss(h);
  test_fence_i_and_pmp16(h);
  test_irq(h);

  std::cout << "test_mgv_core: " << g_checks << " checks, " << g_fails << " failures\n";
  if (g_fails != 0) return 1;
  std::cout << "PASS\n";
  return 0;
}
