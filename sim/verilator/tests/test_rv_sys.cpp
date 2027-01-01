// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Standalone Verilator verification suite for RISC-V system peripherals:
//   - rv_pmp   (OFF/TOR/NA4/NAPOT, lock bit, lowest-index win, multi-byte
//               boundary fault, M/U default policy, Smepmp MML/MMWP/RLB,
//               SMEPMP_EN=0 illegal CSR)
//   - rv_clint (msip, mtime auto-increment & write, mtimecmp reset/compare,
//               timer_irq_o, pstrb byte writes, MTIME_DIV prescaler)
//   - rv_clic  (cliccfg/clicinfo, byte-addressable int regs with pstrb,
//               level/edge trigger polarities, nlbits level/prio split,
//               tie-breaking, shv, mintstatus/mintthresh masking, irq_ack)
//   - rv_plic  (source 0 hardwired 0, priority/enable/pending/threshold,
//               lowest-ID tie-break, claim/complete level gateway, pstrb)

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "verilated.h"
#include "Vrv_pmp.h"
#include "Vrv_pmp_nosme.h"
#include "Vrv_clint.h"
#include "Vrv_clint_div4.h"
#include "Vrv_clic.h"
#include "Vrv_clic_pipe.h"
#include "Vrv_plic.h"
#include "Vrv_iopmp.h"
#include "Vrv_iopmp___024root.h"

namespace {

int g_checks = 0;
int g_fails  = 0;

void check_eq(const char* name, uint64_t got, uint64_t exp) {
  g_checks++;
  if (got != exp) {
    std::fprintf(stderr, "FAIL [%s]: got=0x%llx exp=0x%llx\n",
                 name,
                 static_cast<unsigned long long>(got),
                 static_cast<unsigned long long>(exp));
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

// rv_isa_pkg packed struct helpers.
constexpr uint16_t CSR_PMPCFG0   = 0x3A0;
constexpr uint16_t CSR_PMPCFG1   = 0x3A1;
constexpr uint16_t CSR_PMPADDR0  = 0x3B0;
constexpr uint16_t CSR_MSECCFG   = 0x747;
constexpr uint16_t CSR_MSECCFGH  = 0x757;

constexpr uint8_t PRIV_U = 0;
constexpr uint8_t PRIV_M = 3;

constexpr uint8_t PMP_R     = 1U << 0;
constexpr uint8_t PMP_W     = 1U << 1;
constexpr uint8_t PMP_X     = 1U << 2;
constexpr uint8_t PMP_OFF   = 0U << 3;
constexpr uint8_t PMP_TOR   = 1U << 3;
constexpr uint8_t PMP_NA4   = 2U << 3;
constexpr uint8_t PMP_NAPOT = 3U << 3;
constexpr uint8_t PMP_L     = 1U << 7;

constexpr uint8_t MSECCFG_MML  = 1U << 0;
constexpr uint8_t MSECCFG_MMWP = 1U << 1;
constexpr uint8_t MSECCFG_RLB  = 1U << 2;

uint64_t pack_pmp_req(uint32_t addr, uint8_t size, bool is_exec,
                      bool is_write, uint8_t priv, bool debug_mode = false) {
  uint64_t v = 0;
  v |= (static_cast<uint64_t>(addr) << 7);
  v |= (static_cast<uint64_t>(size & 0x3U) << 5);
  v |= (is_exec ? 1ULL : 0ULL) << 4;
  v |= (is_write ? 1ULL : 0ULL) << 3;
  v |= (static_cast<uint64_t>(priv & 0x3U) << 1);
  v |= (debug_mode ? 1ULL : 0ULL);
  return v;
}

bool pmp_allow(uint8_t resp) { return (resp & 0x2U) != 0; }
bool pmp_fault(uint8_t resp) { return (resp & 0x1U) != 0; }

// ahb5_pkg::apb_m2s_t packed struct helper (74 bits -> VlWide<3>).
void set_apb_m2s(VlWide<3>& dst, uint32_t paddr, bool psel, bool penable,
                 bool pwrite, uint8_t pprot, uint8_t pstrb, uint32_t pwdata) {
  dst[0] = pwdata;
  uint32_t w1 = 0;
  w1 |= static_cast<uint32_t>(pstrb & 0xFU);
  w1 |= static_cast<uint32_t>(pprot & 0x7U) << 4;
  w1 |= (pwrite ? 1U : 0U) << 7;
  w1 |= (penable ? 1U : 0U) << 8;
  w1 |= (psel ? 1U : 0U) << 9;
  w1 |= (paddr << 10);
  dst[1] = w1;
  dst[2] = (paddr >> 22);
}

uint32_t apb_prdata(uint64_t s2m) { return static_cast<uint32_t>(s2m >> 2); }
bool apb_pready(uint64_t s2m)     { return ((s2m >> 1) & 1ULL) != 0; }
bool apb_pslverr(uint64_t s2m)    { return (s2m & 1ULL) != 0; }

// rv_clic_irq_t packed struct helpers (24 bits).
bool     clic_valid(uint32_t v) { return ((v >> 23) & 1U) != 0; }
uint16_t clic_id(uint32_t v)    { return static_cast<uint16_t>((v >> 11) & 0xFFFU); }
uint8_t  clic_level(uint32_t v) { return static_cast<uint8_t>((v >> 3) & 0xFFU); }
bool     clic_shv(uint32_t v)   { return ((v >> 2) & 1U) != 0; }
uint8_t  clic_priv(uint32_t v)  { return static_cast<uint8_t>(v & 0x3U); }

template <typename T>
void tick(T& dut) {
  dut.clk = 0;
  dut.eval();
  dut.clk = 1;
  dut.eval();
}

template <typename T>
void apb_write(T& dut, uint32_t addr, uint32_t data, uint8_t strb = 0xFU) {
  set_apb_m2s(dut.apb_m2s_i, addr, true, false, true, 0, strb, data);
  tick(dut);
  set_apb_m2s(dut.apb_m2s_i, addr, true, true, true, 0, strb, data);
  tick(dut);
  set_apb_m2s(dut.apb_m2s_i, 0, false, false, false, 0, 0, 0);
  dut.eval();
}

template <typename T>
uint32_t apb_read(T& dut, uint32_t addr) {
  set_apb_m2s(dut.apb_m2s_i, addr, true, false, false, 0, 0, 0);
  tick(dut);
  set_apb_m2s(dut.apb_m2s_i, addr, true, true, false, 0, 0, 0);
  dut.eval();
  uint32_t val = apb_prdata(dut.apb_s2m_o);
  check_true("apb_pready", apb_pready(dut.apb_s2m_o));
  check_true("apb_no_slverr", !apb_pslverr(dut.apb_s2m_o));
  tick(dut);
  set_apb_m2s(dut.apb_m2s_i, 0, false, false, false, 0, 0, 0);
  dut.eval();
  return val;
}

template <typename T>
void pmp_csr_write(T& dut, uint16_t addr, uint32_t data) {
  dut.csr_wr_i    = 1;
  dut.csr_addr_i  = addr;
  dut.csr_wdata_i = data;
  tick(dut);
  dut.csr_wr_i = 0;
  dut.eval();
}

template <typename T>
uint32_t pmp_csr_read(T& dut, uint16_t addr, bool* illegal = nullptr) {
  dut.csr_wr_i   = 0;
  dut.csr_addr_i = addr;
  dut.eval();
  if (illegal != nullptr) {
    *illegal = (dut.csr_illegal_o != 0);
  }
  return dut.csr_rdata_o;
}

void test_pmp() {
  std::printf("Testing rv_pmp (standard + Smepmp)...\n");
  Vrv_pmp dut{"rv_pmp"};
  dut.rst        = 1;
  dut.csr_wr_i   = 0;
  dut.csr_addr_i = 0;
  dut.csr_wdata_i = 0;
  dut.if_req_i   = pack_pmp_req(0, 2, true, false, PRIV_M);
  dut.lsu_req_i  = pack_pmp_req(0, 2, false, false, PRIV_M);
  tick(dut);
  tick(dut);
  dut.rst = 0;
  dut.eval();

  // Default policy: M-mode allow, U-mode deny.
  dut.if_req_i  = pack_pmp_req(0x1000, 2, true, false, PRIV_M);
  dut.lsu_req_i = pack_pmp_req(0x1000, 2, false, true, PRIV_U);
  dut.eval();
  check_true("pmp_def_m_allow", pmp_allow(dut.if_resp_o) && !pmp_fault(dut.if_resp_o));
  check_true("pmp_def_u_deny", !pmp_allow(dut.lsu_resp_o) && pmp_fault(dut.lsu_resp_o));

  // Entry 0: NA4 at 0x0000_2000 (RW for U-mode, unlocked -> M still allowed).
  // Entry 1: TOR [0x0000_2000, 0x0000_3000) (X for U-mode).
  // Entry 2: NAPOT 256B at 0x0000_4000 (RW for U-mode).
  //          NAPOT encoding for [0x4000, 0x40FF]: (0x4000>>2) | 0x1F = 0x101F.
  // Entry 3: OFF at 0x0000_5000 (must never match).
  // Entry 4: NAPOT 16B at 0x0000_6000 locked read-only (enforced on M & U).
  //          (0x6000>>2) | 0x01 = 0x1801.
  pmp_csr_write(dut, CSR_PMPADDR0 + 0, 0x00002000U >> 2);
  pmp_csr_write(dut, CSR_PMPADDR0 + 1, 0x00003000U >> 2);
  pmp_csr_write(dut, CSR_PMPADDR0 + 2, (0x00004000U >> 2) | 0x1FU);
  pmp_csr_write(dut, CSR_PMPADDR0 + 3, 0x00005000U >> 2);
  pmp_csr_write(dut, CSR_PMPADDR0 + 4, (0x00006000U >> 2) | 0x01U);

  uint32_t cfg0 = static_cast<uint32_t>(PMP_NA4 | PMP_R | PMP_W)
                | (static_cast<uint32_t>(PMP_TOR | PMP_X) << 8)
                | (static_cast<uint32_t>(PMP_NAPOT | PMP_W) << 16) // W=1,R=0 coerced to 0!
                | (static_cast<uint32_t>(PMP_OFF | PMP_R | PMP_W | PMP_X) << 24);
  pmp_csr_write(dut, CSR_PMPCFG0, cfg0);

  // Verify WARL coercion of W=1,R=0 -> W=0 when MML=0.
  check_eq("pmp_warl_w_without_r", (pmp_csr_read(dut, CSR_PMPCFG0) >> 16) & 0xFFU,
           static_cast<uint32_t>(PMP_NAPOT));

  // Rewrite entry 2 with valid RW.
  cfg0 = (cfg0 & ~(0xFFU << 16)) | (static_cast<uint32_t>(PMP_NAPOT | PMP_R | PMP_W) << 16);
  pmp_csr_write(dut, CSR_PMPCFG0, cfg0);

  // NA4 check + lowest-index wins over TOR entry 1 at 0x2000.
  dut.lsu_req_i = pack_pmp_req(0x2000, 2, false, true, PRIV_U);
  dut.if_req_i  = pack_pmp_req(0x2000, 2, true, false, PRIV_U);
  dut.eval();
  check_true("pmp_na4_u_write_ok", pmp_allow(dut.lsu_resp_o));
  check_true("pmp_lowest_idx_blocks_exec", !pmp_allow(dut.if_resp_o));

  // Conservative multi-byte boundary crossing on NA4 [0x2000..0x2003].
  dut.lsu_req_i = pack_pmp_req(0x2002, 2, false, false, PRIV_U);
  dut.eval();
  check_true("pmp_cross_boundary_fault", pmp_fault(dut.lsu_resp_o));

  // TOR check inside [0x2004, 0x2FFF].
  dut.if_req_i  = pack_pmp_req(0x2004, 2, true, false, PRIV_U);
  dut.lsu_req_i = pack_pmp_req(0x2004, 2, false, false, PRIV_U);
  dut.eval();
  check_true("pmp_tor_u_exec_ok", pmp_allow(dut.if_resp_o));
  check_true("pmp_tor_u_load_fault", pmp_fault(dut.lsu_resp_o));

  // NAPOT check [0x4000, 0x40FF].
  dut.lsu_req_i = pack_pmp_req(0x40FC, 2, false, true, PRIV_U);
  dut.eval();
  check_true("pmp_napot_inside_ok", pmp_allow(dut.lsu_resp_o));
  dut.lsu_req_i = pack_pmp_req(0x4100, 2, false, true, PRIV_U);
  dut.eval();
  check_true("pmp_napot_outside_fault", pmp_fault(dut.lsu_resp_o));
  // Cross NAPOT boundary conservatively.
  dut.lsu_req_i = pack_pmp_req(0x40FE, 2, false, true, PRIV_U);
  dut.eval();
  check_true("pmp_napot_cross_fault", pmp_fault(dut.lsu_resp_o));

  // OFF entry 3 must not allow U-mode.
  dut.lsu_req_i = pack_pmp_req(0x5000, 2, false, false, PRIV_U);
  dut.eval();
  check_true("pmp_off_u_deny", pmp_fault(dut.lsu_resp_o));

  // Lock entry 4 (NAPOT 16B at 0x6000, RO, L=1).
  uint32_t cfg1_val = static_cast<uint32_t>(PMP_L | PMP_NAPOT | PMP_R);
  pmp_csr_write(dut, CSR_PMPCFG1, cfg1_val);
  dut.lsu_req_i = pack_pmp_req(0x6000, 2, false, false, PRIV_M);
  dut.eval();
  check_true("pmp_locked_m_read_ok", pmp_allow(dut.lsu_resp_o));
  dut.lsu_req_i = pack_pmp_req(0x6000, 2, false, true, PRIV_M);
  dut.eval();
  check_true("pmp_locked_m_write_fault", pmp_fault(dut.lsu_resp_o));

  // Lock prevents modifying cfg and addr when RLB=0.
  pmp_csr_write(dut, CSR_PMPCFG1, PMP_NAPOT | PMP_R | PMP_W);
  pmp_csr_write(dut, CSR_PMPADDR0 + 4, 0x1234U);
  check_eq("pmp_lock_cfg_hold", pmp_csr_read(dut, CSR_PMPCFG1) & 0xFFU, cfg1_val);
  check_eq("pmp_lock_addr_hold", pmp_csr_read(dut, CSR_PMPADDR0 + 4),
           (0x00006000U >> 2) | 0x01U);

  // Debug mode bypasses PMP fault.
  dut.lsu_req_i = pack_pmp_req(0x6000, 2, false, true, PRIV_M, true);
  dut.eval();
  check_true("pmp_debug_bypass", pmp_allow(dut.lsu_resp_o));

  // Cannot set RLB when any entry is locked and RLB=0.
  pmp_csr_write(dut, CSR_MSECCFG, MSECCFG_RLB);
  check_eq("smepmp_rlb_blocked_when_locked", pmp_csr_read(dut, CSR_MSECCFG), 0);

  // Fresh reset to test Smepmp MML, MMWP, RLB, shared & exec-only rules.
  dut.rst = 1;
  tick(dut);
  dut.rst = 0;
  dut.eval();

  // Check mseccfgh reads 0 and is legal when SMEPMP_EN=1.
  bool ill = true;
  check_eq("smepmp_mseccfgh_zero", pmp_csr_read(dut, CSR_MSECCFGH, &ill), 0);
  check_true("smepmp_mseccfgh_legal", !ill);

  // Enable RLB while nothing locked, then lock entry 0, verify RLB allows overwrite.
  pmp_csr_write(dut, CSR_MSECCFG, MSECCFG_RLB);
  check_eq("smepmp_rlb_set", pmp_csr_read(dut, CSR_MSECCFG), MSECCFG_RLB);

  pmp_csr_write(dut, CSR_PMPADDR0 + 0, (0x00010000U >> 2) | 0x0FU); // 128B @ 0x10000
  pmp_csr_write(dut, CSR_PMPCFG0, PMP_L | PMP_NAPOT | PMP_R);
  // Overwrite locked entry 0 thanks to RLB=1.
  pmp_csr_write(dut, CSR_PMPCFG0, PMP_L | PMP_NAPOT | PMP_X); // M exec-only under MML!

  // Enable MML + MMWP, keep RLB=1 to install Smepmp rules.
  pmp_csr_write(dut, CSR_MSECCFG, MSECCFG_MML | MSECCFG_MMWP | MSECCFG_RLB);
  check_eq("smepmp_mseccfg_val", pmp_csr_read(dut, CSR_MSECCFG),
           MSECCFG_MML | MSECCFG_MMWP | MSECCFG_RLB);

  // Entry 0: L=1,R=0,W=0,X=1 -> M exec-only, U none.
  dut.if_req_i  = pack_pmp_req(0x10000, 2, true, false, PRIV_M);
  dut.lsu_req_i = pack_pmp_req(0x10000, 2, false, false, PRIV_M);
  dut.eval();
  check_true("smepmp_m_exec_only_m_x", pmp_allow(dut.if_resp_o));
  check_true("smepmp_m_exec_only_m_r_deny", pmp_fault(dut.lsu_resp_o));
  dut.if_req_i  = pack_pmp_req(0x10000, 2, true, false, PRIV_U);
  dut.eval();
  check_true("smepmp_m_exec_only_u_x_deny", pmp_fault(dut.if_resp_o));

  // Entry 1: L=0,R=0,W=1,X=0 -> Shared data M=RW, U=R.
  // Entry 2: L=1,R=1,W=1,X=1 -> Shared locked RO M=R, U=R.
  // Entry 3: L=1,R=0,W=1,X=0 -> Shared code M=X, U=X.
  pmp_csr_write(dut, CSR_PMPADDR0 + 1, (0x00011000U >> 2) | 0x0FU);
  pmp_csr_write(dut, CSR_PMPADDR0 + 2, (0x00012000U >> 2) | 0x0FU);
  pmp_csr_write(dut, CSR_PMPADDR0 + 3, (0x00013000U >> 2) | 0x0FU);
  uint32_t sme_cfg0 = static_cast<uint32_t>(PMP_L | PMP_NAPOT | PMP_X)
                    | (static_cast<uint32_t>(PMP_NAPOT | PMP_W) << 8)
                    | (static_cast<uint32_t>(PMP_L | PMP_NAPOT | PMP_R | PMP_W | PMP_X) << 16)
                    | (static_cast<uint32_t>(PMP_L | PMP_NAPOT | PMP_W) << 24);
  pmp_csr_write(dut, CSR_PMPCFG0, sme_cfg0);

  // Entry 1: M=RW, U=R.
  dut.lsu_req_i = pack_pmp_req(0x11000, 2, false, true, PRIV_M);
  dut.eval();
  check_true("smepmp_shared_data_m_w", pmp_allow(dut.lsu_resp_o));
  dut.lsu_req_i = pack_pmp_req(0x11000, 2, false, false, PRIV_U);
  dut.eval();
  check_true("smepmp_shared_data_u_r", pmp_allow(dut.lsu_resp_o));
  dut.lsu_req_i = pack_pmp_req(0x11000, 2, false, true, PRIV_U);
  dut.eval();
  check_true("smepmp_shared_data_u_w_deny", pmp_fault(dut.lsu_resp_o));

  // Entry 2: L=1,R=W=X=1 -> M=R, U=R (no write/exec).
  dut.lsu_req_i = pack_pmp_req(0x12000, 2, false, false, PRIV_M);
  dut.if_req_i  = pack_pmp_req(0x12000, 2, true, false, PRIV_M);
  dut.eval();
  check_true("smepmp_shared_ro_m_r", pmp_allow(dut.lsu_resp_o));
  check_true("smepmp_shared_ro_m_x_deny", pmp_fault(dut.if_resp_o));
  dut.lsu_req_i = pack_pmp_req(0x12000, 2, false, true, PRIV_U);
  dut.eval();
  check_true("smepmp_shared_ro_u_w_deny", pmp_fault(dut.lsu_resp_o));

  // Entry 3: L=1,R=0,W=1,X=0 -> M=X, U=X.
  dut.if_req_i  = pack_pmp_req(0x13000, 2, true, false, PRIV_M);
  dut.lsu_req_i = pack_pmp_req(0x13000, 2, false, false, PRIV_U);
  dut.eval();
  check_true("smepmp_shared_code_m_x", pmp_allow(dut.if_resp_o));
  check_true("smepmp_shared_code_u_r_deny", pmp_fault(dut.lsu_resp_o));
  dut.if_req_i  = pack_pmp_req(0x13000, 2, true, false, PRIV_U);
  dut.eval();
  check_true("smepmp_shared_code_u_x", pmp_allow(dut.if_resp_o));

  // MMWP denies unmatched M-mode access.
  dut.lsu_req_i = pack_pmp_req(0x90000, 2, false, false, PRIV_M);
  dut.eval();
  check_true("smepmp_mmwp_denies_unmatched_m", pmp_fault(dut.lsu_resp_o));

  // Clear RLB; MML & MMWP stay sticky!
  pmp_csr_write(dut, CSR_MSECCFG, 0);
  check_eq("smepmp_sticky_mml_mmwp", pmp_csr_read(dut, CSR_MSECCFG),
           MSECCFG_MML | MSECCFG_MMWP);

  // With MML=1, RLB=0, adding a new M-mode executable rule (entry 4) must be ignored.
  pmp_csr_write(dut, CSR_PMPCFG1, PMP_L | PMP_NAPOT | PMP_R | PMP_X);
  check_eq("smepmp_block_new_m_exec", pmp_csr_read(dut, CSR_PMPCFG1) & 0xFFU, 0);

  // Adding a non-executable M-mode rule (L=1,RW) is allowed even with MML=1, RLB=0.
  pmp_csr_write(dut, CSR_PMPCFG1, PMP_L | PMP_NAPOT | PMP_R | PMP_W);
  check_eq("smepmp_allow_new_m_rw", pmp_csr_read(dut, CSR_PMPCFG1) & 0xFFU,
           PMP_L | PMP_NAPOT | PMP_R | PMP_W);

  // SMEPMP_EN=0 -> CSR_MSECCFG / CSR_MSECCFGH are illegal.
  Vrv_pmp_nosme dut_nosme{"rv_pmp_nosme"};
  dut_nosme.rst = 1;
  tick(dut_nosme);
  dut_nosme.rst = 0;
  bool ill_cfg = false;
  bool ill_cfgh = false;
  (void)pmp_csr_read(dut_nosme, CSR_MSECCFG, &ill_cfg);
  (void)pmp_csr_read(dut_nosme, CSR_MSECCFGH, &ill_cfgh);
  check_true("pmp_nosme_mseccfg_illegal", ill_cfg);
  check_true("pmp_nosme_mseccfgh_illegal", ill_cfgh);
}

void test_clint() {
  std::printf("Testing rv_clint...\n");
  Vrv_clint dut{"rv_clint"};
  dut.rst = 1;
  set_apb_m2s(dut.apb_m2s_i, 0, false, false, false, 0, 0, 0);
  tick(dut);
  tick(dut);
  dut.rst = 0;
  dut.eval();

  check_eq("clint_rst_sw_irq", dut.sw_irq_o, 0);
  check_eq("clint_rst_timer_irq", dut.timer_irq_o, 0);
  check_eq("clint_rst_mtimecmp_lo", apb_read(dut, 0x48004000), 0xFFFFFFFFU);
  check_eq("clint_rst_mtimecmp_hi", apb_read(dut, 0x48004004), 0xFFFFFFFFU);

  // msip write with pstrb=0 ignored, pstrb=1 sets bit 0.
  apb_write(dut, 0x48000000, 0xFFFFFFFFU, 0x0U);
  check_eq("clint_msip_strb0", dut.sw_irq_o, 0);
  apb_write(dut, 0x48000000, 0xFFFFFFFFU, 0x1U);
  check_eq("clint_msip_set", dut.sw_irq_o, 1);
  check_eq("clint_msip_rd", apb_read(dut, 0x48000000), 1);
  apb_write(dut, 0x48000000, 0x0U, 0x1U);
  check_eq("clint_msip_clr", dut.sw_irq_o, 0);

  // mtime write + auto-increment + mtimecmp compare.
  apb_write(dut, 0x4800BFF8, 0x00000010U);
  apb_write(dut, 0x4800BFFC, 0x00000000U);
  apb_write(dut, 0x48004000, 0x00000020U);
  apb_write(dut, 0x48004004, 0x00000000U);
  check_eq("clint_timer_not_yet", dut.timer_irq_o, 0);

  // pstrb partial write to mtimecmp_lo byte 1 (0x20 -> 0x120).
  apb_write(dut, 0x48004000, 0x00000100U, 0x2U);
  check_eq("clint_mtimecmp_pstrb", apb_read(dut, 0x48004000), 0x00000120U);
  apb_write(dut, 0x48004000, 0x00000020U, 0x2U);
  check_eq("clint_mtimecmp_restore", apb_read(dut, 0x48004000), 0x00000020U);

  for (int i = 0; i < 20; i++) {
    tick(dut);
  }
  check_eq("clint_timer_fired", dut.timer_irq_o, 1);
  check_true("clint_mtime_advanced", dut.mtime_o >= 0x20U);

  // MTIME_DIV=4 prescaler check.
  Vrv_clint_div4 d4{"rv_clint_div4"};
  d4.rst = 1;
  set_apb_m2s(d4.apb_m2s_i, 0, false, false, false, 0, 0, 0);
  tick(d4);
  d4.rst = 0;
  d4.eval();
  check_eq("clint_div4_t0", d4.mtime_o, 0);
  tick(d4);
  tick(d4);
  tick(d4);
  check_eq("clint_div4_t3", d4.mtime_o, 0);
  tick(d4);
  check_eq("clint_div4_t4", d4.mtime_o, 1);
  for (int i = 0; i < 4; i++) {
    tick(d4);
  }
  check_eq("clint_div4_t8", d4.mtime_o, 2);
}

void test_clic() {
  std::printf("Testing rv_clic...\n");
  Vrv_clic dut{"rv_clic"};
  dut.rst              = 1;
  dut.sw_irq_i         = 0;
  dut.timer_irq_i      = 0;
  dut.ext_irq_i        = 0;
  dut.irq_i            = 0;
  dut.mintstatus_mil_i = 0;
  dut.mintthresh_i     = 0;
  dut.irq_ack_i        = 0;
  dut.irq_ack_id_i     = 0;
  set_apb_m2s(dut.apb_m2s_i, 0, false, false, false, 0, 0, 0);
  tick(dut);
  tick(dut);
  dut.rst = 0;
  dut.eval();

  // Check clicinfo: num_int=80, version=0x09, intctlbits=4.
  uint32_t info = apb_read(dut, 0x4C000004);
  check_eq("clic_info_num_int", info & 0x1FFFU, 80);
  check_eq("clic_info_version", (info >> 13) & 0xFFU, 0x09);
  check_eq("clic_info_intctlbits", (info >> 21) & 0xFU, 4);

  // Set cliccfg.nlbits = 2 (bits [4:1]).
  apb_write(dut, 0x4C000000, (2U << 1), 0x1U);
  check_eq("clic_cfg_nlbits", (apb_read(dut, 0x4C000000) >> 1) & 0xFU, 2);

  // Configure line 3 (sw_irq_i): pos-level, shv=1, ie=1, ctl=0x80 (level=0xBF, prio=0x3F).
  uint32_t w3 = (0x80U << 24) | (0x01U << 16) | (1U << 8);
  apb_write(dut, 0x4C001000 + 4 * 3, w3, 0xEU); // write ctl, attr, ie only.
  // Configure line 7 (timer_irq_i): pos-level, shv=0, ie=1, ctl=0xB0 (level=0xBF, prio=0xFF).
  uint32_t w7 = (0xB0U << 24) | (0x00U << 16) | (1U << 8);
  apb_write(dut, 0x4C001000 + 4 * 7, w7, 0xEU);
  // Configure line 16 (irq_i[0]): rising-edge (trig=2'b01 -> attr[2:1]=01 -> 0x02), shv=1,
  // ie=1, ctl=0xC0 (level=0xFF, prio=0x3F).
  uint32_t w16 = (0xC0U << 24) | (0x03U << 16) | (1U << 8);
  apb_write(dut, 0x4C001000 + 4 * 16, w16, 0xEU);

  // Verify byte-addressable readback (unimplemented ctl LSBs read as 1, attr[7:6]=11).
  uint32_t r16 = apb_read(dut, 0x4C001000 + 4 * 16);
  check_eq("clic_r16_ctl", (r16 >> 24) & 0xFFU, 0xCFU);
  check_eq("clic_r16_attr", (r16 >> 16) & 0xFFU, 0xC3U);
  check_eq("clic_r16_ie", (r16 >> 8) & 0xFFU, 0x01U);

  // Assert both sw_irq and timer_irq: same level (0xBF), line 7 higher prio -> wins.
  dut.sw_irq_i    = 1;
  dut.timer_irq_i = 1;
  dut.eval();
  check_true("clic_irq7_valid", clic_valid(dut.clic_irq_o));
  check_eq("clic_irq7_id", clic_id(dut.clic_irq_o), 7);
  check_eq("clic_irq7_lvl", clic_level(dut.clic_irq_o), 0xBFU);
  check_eq("clic_irq7_shv", clic_shv(dut.clic_irq_o), 0);
  check_eq("clic_irq7_priv", clic_priv(dut.clic_irq_o), PRIV_M);

  // Test mintthresh masking at 0xBF (level == thresh -> suppressed).
  dut.mintthresh_i = 0xBFU;
  dut.eval();
  check_true("clic_masked_by_thresh", !clic_valid(dut.clic_irq_o));
  dut.mintthresh_i = 0xB0U;
  dut.eval();
  check_true("clic_passes_thresh", clic_valid(dut.clic_irq_o));

  // Test mintstatus_mil_i preemption check.
  dut.mintstatus_mil_i = 0xBFU;
  dut.eval();
  check_true("clic_masked_by_mil", !clic_valid(dut.clic_irq_o));

  // Trigger rising edge on irq_i[0] (line 16, level=0xFF, shv=1) -> preempts mil=0xBF!
  dut.irq_i = 1ULL;
  tick(dut);
  dut.irq_i = 0ULL;
  dut.eval();
  check_true("clic_edge_preempts", clic_valid(dut.clic_irq_o));
  check_eq("clic_edge_id", clic_id(dut.clic_irq_o), 16);
  check_eq("clic_edge_shv", clic_shv(dut.clic_irq_o), 1);
  check_eq("clic_edge_lvl", clic_level(dut.clic_irq_o), 0xFFU);

  // Ack line 16 -> clears edge pending bit.
  dut.irq_ack_i    = 1;
  dut.irq_ack_id_i = 16;
  tick(dut);
  dut.irq_ack_i = 0;
  dut.mintstatus_mil_i = 0;
  dut.mintthresh_i     = 0;
  dut.eval();
  check_eq("clic_ack_cleared_16", clic_id(dut.clic_irq_o), 7);

  // Drop sw/timer, test SW-written edge pending on line 16 via pstrb[0].
  dut.sw_irq_i    = 0;
  dut.timer_irq_i = 0;
  dut.eval();
  check_true("clic_none_pending", !clic_valid(dut.clic_irq_o));
  apb_write(dut, 0x4C001000 + 4 * 16, 0x01U, 0x1U);
  check_true("clic_sw_pend_16", clic_valid(dut.clic_irq_o) && clic_id(dut.clic_irq_o) == 16);
}

void test_clic_pipe() {
  std::printf("Testing rv_clic (REG_IN=1, REG_OUT=1)...\n");
  Vrv_clic_pipe dut{"rv_clic_pipe"};
  dut.rst              = 1;
  dut.sw_irq_i         = 0;
  dut.timer_irq_i      = 0;
  dut.ext_irq_i        = 0;
  dut.irq_i            = 0;
  dut.mintstatus_mil_i = 0;
  dut.mintthresh_i     = 0;
  dut.irq_ack_i        = 0;
  dut.irq_ack_id_i     = 0;
  set_apb_m2s(dut.apb_m2s_i, 0, false, false, false, 0, 0, 0);
  tick(dut);
  tick(dut);
  dut.rst = 0;
  dut.eval();

  check_true("clic_pipe_rst_idle", !clic_valid(dut.clic_irq_o));

  // Set cliccfg.nlbits = 2.
  apb_write(dut, 0x4C000000, (2U << 1), 0x1U);

  // Line 3 (sw_irq_i): pos-level, shv=1, ie=1, ctl=0x80 (level=0xBF, prio=0x3F).
  apb_write(dut, 0x4C001000 + 4 * 3, (0x80U << 24) | (0x01U << 16) | (1U << 8), 0xEU);
  // Line 7 (timer_irq_i): pos-level, shv=0, ie=1, ctl=0xB0 (level=0xBF, prio=0xFF).
  apb_write(dut, 0x4C001000 + 4 * 7, (0xB0U << 24) | (0x00U << 16) | (1U << 8), 0xEU);
  // Line 16 (irq_i[0]): rising-edge, shv=1, ie=1, ctl=0xC0 (level=0xFF, prio=0x3F).
  apb_write(dut, 0x4C001000 + 4 * 16, (0xC0U << 24) | (0x03U << 16) | (1U << 8), 0xEU);

  // Assert both sw_irq and timer_irq: registered input + output -> 2-cycle latency.
  dut.sw_irq_i    = 1;
  dut.timer_irq_i = 1;
  dut.eval();
  check_true("clic_pipe_level_cyc0_idle", !clic_valid(dut.clic_irq_o));
  tick(dut);  // latches hw_irq_in_q
  check_true("clic_pipe_level_cyc1_idle", !clic_valid(dut.clic_irq_o));
  tick(dut);  // latches clic_irq_q
  check_true("clic_pipe_irq7_valid", clic_valid(dut.clic_irq_o));
  check_eq("clic_pipe_irq7_id", clic_id(dut.clic_irq_o), 7);
  check_eq("clic_pipe_irq7_lvl", clic_level(dut.clic_irq_o), 0xBFU);
  check_eq("clic_pipe_irq7_shv", clic_shv(dut.clic_irq_o), 0);
  check_eq("clic_pipe_irq7_priv", clic_priv(dut.clic_irq_o), PRIV_M);

  // APB write disabling line 7 flushes clic_irq_o immediately on the write cycle
  // so no stale line 7 is presented on the following cycle.
  apb_write(dut, 0x4C001000 + 4 * 7, 0x00U, 0x2U);  // ie=0
  check_true("clic_pipe_apb_wr_flushed", !clic_valid(dut.clic_irq_o));
  tick(dut);  // next cycle latches remaining line 3 (sw_irq)
  check_true("clic_pipe_fallback_irq3", clic_valid(dut.clic_irq_o) && clic_id(dut.clic_irq_o) == 3);

  // Re-enable line 7 and mask at mil=0xBF.
  apb_write(dut, 0x4C001000 + 4 * 7, (1U << 8), 0x2U);
  dut.mintstatus_mil_i = 0xBFU;
  tick(dut);
  check_true("clic_pipe_masked_by_mil", !clic_valid(dut.clic_irq_o));

  // Rising edge on irq_i[0] (line 16): REG_IN latches hw_irq, next cycle sets ip_edge_q,
  // following cycle latches clic_irq_q.
  dut.irq_i = 1ULL;
  tick(dut);  // hw_irq_in_q[16] <= 1
  dut.irq_i = 0ULL;
  tick(dut);  // ip_edge_q[16] <= 1, hw_irq_in_q[16] <= 0
  tick(dut);  // clic_irq_q <= line 16
  check_true("clic_pipe_edge_preempts", clic_valid(dut.clic_irq_o));
  check_eq("clic_pipe_edge_id", clic_id(dut.clic_irq_o), 16);
  check_eq("clic_pipe_edge_shv", clic_shv(dut.clic_irq_o), 1);
  check_eq("clic_pipe_edge_lvl", clic_level(dut.clic_irq_o), 0xFFU);

  // Ack line 16 -> clears ip_edge_q[16] AND flushes clic_irq_q immediately (no stale take).
  dut.irq_ack_i    = 1;
  dut.irq_ack_id_i = 16;
  tick(dut);
  dut.irq_ack_i        = 0;
  dut.mintstatus_mil_i = 0;
  dut.eval();
  check_true("clic_pipe_ack_flushed", !clic_valid(dut.clic_irq_o));
  tick(dut);  // re-arbitrates to line 7
  check_true("clic_pipe_post_ack_irq7", clic_valid(dut.clic_irq_o) && clic_id(dut.clic_irq_o) == 7);

  // Drop sw/timer, test SW-written edge pending on line 16 via pstrb[0].
  dut.sw_irq_i    = 0;
  dut.timer_irq_i = 0;
  tick(dut);
  tick(dut);
  check_true("clic_pipe_none_pending", !clic_valid(dut.clic_irq_o));
  apb_write(dut, 0x4C001000 + 4 * 16, 0x01U, 0x1U);
  check_true("clic_pipe_sw_pend_flushed_wr", !clic_valid(dut.clic_irq_o));
  tick(dut);
  check_true("clic_pipe_sw_pend_16", clic_valid(dut.clic_irq_o) && clic_id(dut.clic_irq_o) == 16);
}

void test_plic() {
  std::printf("Testing rv_plic...\n");
  Vrv_plic dut{"rv_plic"};
  dut.rst   = 1;
  dut.irq_i = 0;
  set_apb_m2s(dut.apb_m2s_i, 0, false, false, false, 0, 0, 0);
  tick(dut);
  tick(dut);
  dut.rst = 0;
  dut.eval();

  check_eq("plic_rst_ext_irq", dut.ext_irq_o, 0);
  check_eq("plic_src0_prio_zero", apb_read(dut, 0x4C000000), 0);
  apb_write(dut, 0x4C000000, 0x7U);
  check_eq("plic_src0_prio_ro", apb_read(dut, 0x4C000000), 0);

  // Configure sources 2 (prio 4), 5 (prio 4), 40 (prio 6).
  apb_write(dut, 0x4C000004 + 4 * (2 - 1), 4);
  apb_write(dut, 0x4C000004 + 4 * (5 - 1), 4);
  apb_write(dut, 0x4C000004 + 4 * (40 - 1), 6);
  // Check PRIO_BITS=3 masking (write 0xFF -> read 0x7).
  apb_write(dut, 0x4C000004 + 4 * (3 - 1), 0xFFU);
  check_eq("plic_prio_mask", apb_read(dut, 0x4C000004 + 4 * (3 - 1)), 0x7U);

  // Enable sources 0 (must stay 0), 2, 5, 40.
  apb_write(dut, 0x4C002000, (1U << 0) | (1U << 2) | (1U << 5));
  check_eq("plic_en0_src0_masked", apb_read(dut, 0x4C002000), (1U << 2) | (1U << 5));
  apb_write(dut, 0x4C002004, (1U << (40 - 32)));
  check_eq("plic_en1_src40", apb_read(dut, 0x4C002004), (1U << (40 - 32)));

  // Assert irq lines 2, 5, and 40 (1-indexed -> irq_i bits 1, 4, 39).
  dut.irq_i = (1ULL << 1) | (1ULL << 4) | (1ULL << 39);
  tick(dut);
  check_eq("plic_pend0", apb_read(dut, 0x4C001000), (1U << 2) | (1U << 5));
  check_eq("plic_pend1", apb_read(dut, 0x4C001004), (1U << (40 - 32)));
  check_eq("plic_ext_irq_hi", dut.ext_irq_o, 1);

  // Threshold 6 masks prio 6 (must be strictly greater).
  apb_write(dut, 0x4C200000, 6);
  check_eq("plic_thresh_masks_all", dut.ext_irq_o, 0);
  apb_write(dut, 0x4C200000, 3);
  check_eq("plic_thresh_allows_6", dut.ext_irq_o, 1);

  // Claim #1: source 40 (highest priority 6).
  uint32_t c1 = apb_read(dut, 0x4C200004);
  check_eq("plic_claim_40", c1, 40);
  // Source 40 is now in-flight; even with irq_i[39] still high, pending[40] stays 0.
  tick(dut);
  check_eq("plic_pend1_inflight_zero", apb_read(dut, 0x4C001004), 0);

  // Claim #2: tie between sources 2 and 5 (prio 4) -> lowest ID (2) wins!
  uint32_t c2 = apb_read(dut, 0x4C200004);
  check_eq("plic_claim_tie_2", c2, 2);

  // Claim #3: source 5.
  uint32_t c3 = apb_read(dut, 0x4C200004);
  check_eq("plic_claim_5", c3, 5);
  check_eq("plic_all_claimed_no_irq", dut.ext_irq_o, 0);
  check_eq("plic_claim_empty", apb_read(dut, 0x4C200004), 0);

  // Drop lines 2 and 5, keep line 40 asserted, then complete all three.
  dut.irq_i = (1ULL << 39);
  apb_write(dut, 0x4C200004, 2);
  apb_write(dut, 0x4C200004, 5);
  check_eq("plic_still_none_before_40_comp", dut.ext_irq_o, 0);
  apb_write(dut, 0x4C200004, 40);
  // Source 40 remained asserted so gateway re-pends immediately!
  check_eq("plic_40_repended", dut.ext_irq_o, 1);
  check_eq("plic_claim_40_again", apb_read(dut, 0x4C200004), 40);
  dut.irq_i = 0;
  apb_write(dut, 0x4C200004, 40);
  check_eq("plic_done_quiet", dut.ext_irq_o, 0);
}

// ---------------------------------------------------------------------------
// Standalone rv_iopmp (RISC-V IOPMP v1.0 + Worlds WID tagging + FI FSM)
// ---------------------------------------------------------------------------
void set_ahb_m2s_wide(VlWide<3>& dst, uint32_t haddr, uint8_t htrans,
                      bool hwrite, uint8_t hsize, uint8_t hprot,
                      bool hnonsec, uint8_t hmaster, uint32_t hwdata = 0) {
  dst[0] = hwdata;
  uint32_t w1 = static_cast<uint32_t>(hmaster & 0xFU);
  w1 |= (hnonsec ? 1U : 0U) << 5;
  w1 |= static_cast<uint32_t>(hprot & 0x7FU) << 7;
  w1 |= static_cast<uint32_t>(hsize & 0x7U) << 17;
  w1 |= (hwrite ? 1U : 0U) << 20;
  w1 |= static_cast<uint32_t>(htrans & 0x3U) << 21;
  w1 |= (haddr << 23);
  dst[1] = w1;
  dst[2] = (haddr >> 9);
}

uint32_t get_ahb_m2s_htrans(const VlWide<3>& m) { return (m[1] >> 21) & 0x3U; }
bool get_ahb_m2s_hnonsec(const VlWide<3>& m) { return ((m[1] >> 5) & 1U) != 0; }
bool get_ahb_s2m_hready(uint64_t s) { return ((s >> 2) & 1ULL) != 0; }
bool get_ahb_s2m_hresp_err(uint64_t s) { return ((s >> 1) & 1ULL) != 0; }
uint32_t get_ahb_s2m_hrdata(uint64_t s) { return static_cast<uint32_t>(s >> 3); }

void apb_write_prot(Vrv_iopmp& dut, uint32_t addr, uint32_t data, uint8_t pprot) {
  set_apb_m2s(dut.apb_m2s_i, addr, true, false, true, pprot, 0xFU, data);
  tick(dut);
  set_apb_m2s(dut.apb_m2s_i, addr, true, true, true, pprot, 0xFU, data);
  dut.eval();
  if ((pprot & 0x2U) != 0U) {
    check_true("iopmp_apb_wid1_wr_slverr", apb_pslverr(dut.apb_s2m_o));
  } else {
    check_true("iopmp_apb_wid0_wr_ok", !apb_pslverr(dut.apb_s2m_o));
  }
  tick(dut);
  set_apb_m2s(dut.apb_m2s_i, 0, false, false, false, 0, 0, 0);
  dut.eval();
}

uint32_t apb_read_prot(Vrv_iopmp& dut, uint32_t addr, uint8_t pprot) {
  set_apb_m2s(dut.apb_m2s_i, addr, true, false, false, pprot, 0, 0);
  tick(dut);
  set_apb_m2s(dut.apb_m2s_i, addr, true, true, false, pprot, 0, 0);
  dut.eval();
  uint32_t val = apb_prdata(dut.apb_s2m_o);
  if ((pprot & 0x2U) != 0U) {
    check_true("iopmp_apb_wid1_rd_slverr", apb_pslverr(dut.apb_s2m_o));
  } else {
    check_true("iopmp_apb_wid0_rd_ok", !apb_pslverr(dut.apb_s2m_o));
  }
  tick(dut);
  set_apb_m2s(dut.apb_m2s_i, 0, false, false, false, 0, 0, 0);
  dut.eval();
  return val;
}

void test_iopmp() {
  Vrv_iopmp dut{"rv_iopmp"};
  dut.rst = 1;
  set_apb_m2s(dut.apb_m2s_i, 0, false, false, false, 0, 0, 0);
  set_ahb_m2s_wide(dut.in_ahb_m2s_i, 0, 0, false, 2, 0x03, false, 0);
  // Downstream always ready, hrdata=0xA5A55A5A, hresp=OKAY
  dut.out_ahb_s2m_i = (0xA5A55A5AULL << 3) | (1ULL << 2);
  tick(dut);
  tick(dut);
  dut.rst = 0;
  dut.eval();

  constexpr uint32_t BASE = 0x40090000U;
  // Discovery regs
  check_eq("iopmp_version",     apb_read(dut, BASE + 0x0000U), 0x00000100U);
  check_eq("iopmp_imp",         apb_read(dut, BASE + 0x0004U), 0x00004D56U);
  check_eq("iopmp_hwcfg0_rst",  apb_read(dut, BASE + 0x0008U), 0x04000001U);
  check_eq("iopmp_hwcfg1",      apb_read(dut, BASE + 0x000CU), 0x00080004U);
  check_eq("iopmp_hwcfg2",      apb_read(dut, BASE + 0x0010U), 0x00080000U);
  check_eq("iopmp_entryoffset", apb_read(dut, BASE + 0x0014U), 0x00002000U);

  // Bypass when enable==0
  set_ahb_m2s_wide(dut.in_ahb_m2s_i, 0x20000100U, 2, false, 2, 0x03, false, 2);
  dut.eval();
  check_eq("iopmp_bypass_htrans", get_ahb_m2s_htrans(dut.out_ahb_m2s_o), 2);
  check_eq("iopmp_bypass_hready", get_ahb_s2m_hready(dut.in_ahb_s2m_o), 1);
  // Return upstream AHB5 to IDLE before APB configuration ticks
  set_ahb_m2s_wide(dut.in_ahb_m2s_i, 0, 0, false, 2, 0x03, false, 0);

  // WID-1 APB gating (pprot[1]=1)
  check_eq("iopmp_wid1_rd_zero", apb_read_prot(dut, BASE + 0x0000U, 0x2U), 0U);
  apb_write_prot(dut, BASE + 0x0008U, 0x80000000U, 0x2U);
  check_eq("iopmp_wid1_wr_ignored", apb_read(dut, BASE + 0x0008U), 0x04000001U);

  // Program MD0 = entries [0, 3) (MDCFG(0) = 3)
  apb_write(dut, BASE + 0x0800U, 3U);
  // Entry 0: TOR [0x0000_0000, 0x2000_0100) R only (cfg = A=TOR(01)<<3 | R=1 = 0x09)
  apb_write(dut, BASE + 0x2000U, 0x20000100U >> 2);
  apb_write(dut, BASE + 0x2008U, 0x09U);
  // Entry 1: NA4 at 0x2000_0200 RW (cfg = A=NA4(10)<<3 | W|R = 0x13)
  apb_write(dut, BASE + 0x2010U, 0x20000200U >> 2);
  apb_write(dut, BASE + 0x2018U, 0x13U);
  // Entry 2: NAPOT 0x2000_4000 (1 KB) RW (cfg = A=NAPOT(11)<<3 | W|R = 0x1B)
  apb_write(dut, BASE + 0x2020U, (0x20004000U >> 2) | 0x7FU);
  apb_write(dut, BASE + 0x2028U, 0x1BU);

  // SRCMD_EN(2): wid=1 (bit 31), md0=1 (bit 1), lock=0
  apb_write(dut, BASE + 0x1040U, 0x80000002U);
  // ERR_CFG: IE=1 (bit 1), RS=0 (ERROR)
  apb_write(dut, BASE + 0x0060U, 0x00000002U);
  // Enable IOPMP (W1SS bit 31) and verify it stays set on write-0
  apb_write(dut, BASE + 0x0008U, 0x80000000U);
  apb_write(dut, BASE + 0x0008U, 0x00000000U);
  check_eq("iopmp_enable_w1ss", apb_read(dut, BASE + 0x0008U) >> 31, 1U);

  // 1) Allowed NAPOT RW with RRID=2 -> outbound hnonsec=1
  set_ahb_m2s_wide(dut.in_ahb_m2s_i, 0x20004010U, 2, true, 2, 0x03, false, 2);
  dut.eval();
  check_eq("iopmp_allow_htrans", get_ahb_m2s_htrans(dut.out_ahb_m2s_o), 2);
  check_eq("iopmp_allow_wid_tag", get_ahb_m2s_hnonsec(dut.out_ahb_m2s_o), 1);

  // 2) Denied NA4 partial hit (2-byte/word starting at 0x2000_0202) -> etype=4 + 2-cyc ERROR + IRQ
  set_ahb_m2s_wide(dut.in_ahb_m2s_i, 0x20000202U, 2, false, 2, 0x03, false, 2);
  dut.eval();
  check_eq("iopmp_part_blocked", get_ahb_m2s_htrans(dut.out_ahb_m2s_o), 0);
  tick(dut); // ST_PASS -> ST_ERR1
  set_ahb_m2s_wide(dut.in_ahb_m2s_i, 0, 0, false, 2, 0x03, false, 0);
  dut.eval();
  check_eq("iopmp_err1_hready", get_ahb_s2m_hready(dut.in_ahb_s2m_o), 0);
  check_eq("iopmp_err1_hresp",  get_ahb_s2m_hresp_err(dut.in_ahb_s2m_o), 1);
  check_eq("iopmp_irq_asserted", dut.iopmp_irq_o, 1);
  tick(dut); // ST_ERR1 -> ST_ERR2
  dut.eval();
  check_eq("iopmp_err2_hready", get_ahb_s2m_hready(dut.in_ahb_s2m_o), 1);
  check_eq("iopmp_err2_hresp",  get_ahb_s2m_hresp_err(dut.in_ahb_s2m_o), 1);
  tick(dut); // ST_ERR2 -> ST_PASS
  check_eq("iopmp_err_info_part", apb_read(dut, BASE + 0x0064U), (4U << 4) | (1U << 1) | 1U);
  check_eq("iopmp_err_addr_part", apb_read(dut, BASE + 0x0068U), 0x20000202U >> 2);
  check_eq("iopmp_err_reqid_part", apb_read(dut, BASE + 0x0070U), (1U << 16) | 2U);
  // Clear err_v (W1C)
  apb_write(dut, BASE + 0x0064U, 1U);
  check_eq("iopmp_irq_cleared", dut.iopmp_irq_o, 0);

  // 3) Denied write to TOR read-only entry 0 -> etype=2
  set_ahb_m2s_wide(dut.in_ahb_m2s_i, 0x10000000U, 2, true, 2, 0x03, false, 2);
  tick(dut);
  set_ahb_m2s_wide(dut.in_ahb_m2s_i, 0, 0, false, 2, 0x03, false, 0);
  tick(dut);
  tick(dut);
  check_eq("iopmp_err_info_wrperm", apb_read(dut, BASE + 0x0064U), (2U << 4) | (2U << 1) | 1U);
  apb_write(dut, BASE + 0x0064U, 1U);

  // 4) Not hit -> etype=5
  set_ahb_m2s_wide(dut.in_ahb_m2s_i, 0x20006000U, 2, false, 2, 0x03, false, 2);
  tick(dut);
  set_ahb_m2s_wide(dut.in_ahb_m2s_i, 0, 0, false, 2, 0x03, false, 0);
  tick(dut);
  tick(dut);
  check_eq("iopmp_err_info_nothit", apb_read(dut, BASE + 0x0064U), (5U << 4) | (1U << 1) | 1U);
  apb_write(dut, BASE + 0x0064U, 1U);

  // 5) Unknown RRID (hmaster=5 >= NUM_RRIDS=4) -> etype=6
  set_ahb_m2s_wide(dut.in_ahb_m2s_i, 0x20004010U, 2, false, 2, 0x03, false, 5);
  tick(dut);
  set_ahb_m2s_wide(dut.in_ahb_m2s_i, 0, 0, false, 2, 0x03, false, 0);
  tick(dut);
  tick(dut);
  check_eq("iopmp_err_info_rrid", apb_read(dut, BASE + 0x0064U), (6U << 4) | (1U << 1) | 1U);
  apb_write(dut, BASE + 0x0064U, 1U);

  // 6) Sticky locks: lock MDLCK[1] (MD0), SRCMD_EN(2).l, and ERR_CFG (RS=1, L=1)
  apb_write(dut, BASE + 0x0040U, 0x2U); // MDLCK.md0 = 1
  apb_write(dut, BASE + 0x0800U, 5U);   // must be ignored
  check_eq("iopmp_mdcfg_locked", apb_read(dut, BASE + 0x0800U), 3U);
  apb_write(dut, BASE + 0x2028U, 0x00U); // entry 2 in MD0 must be ignored
  check_eq("iopmp_entry_locked", apb_read(dut, BASE + 0x2028U), 0x1BU);

  apb_write(dut, BASE + 0x1040U, 0x80000003U); // lock SRCMD_EN(2)
  apb_write(dut, BASE + 0x1040U, 0x00000000U); // must be ignored
  check_eq("iopmp_srcmd_locked", apb_read(dut, BASE + 0x1040U), 0x80000003U);

  apb_write(dut, BASE + 0x0060U, 0x00000007U); // rs=1, ie=1, l=1
  apb_write(dut, BASE + 0x0060U, 0x00000000U); // must be ignored
  check_eq("iopmp_err_cfg_locked", apb_read(dut, BASE + 0x0060U), 0x00000007U);

  // 7) RAZ/WI response when RS=1
  set_ahb_m2s_wide(dut.in_ahb_m2s_i, 0x20006000U, 2, false, 2, 0x03, false, 2);
  tick(dut); // ST_PASS -> ST_RAZ
  set_ahb_m2s_wide(dut.in_ahb_m2s_i, 0, 0, false, 2, 0x03, false, 0);
  dut.eval();
  check_eq("iopmp_raz_hready", get_ahb_s2m_hready(dut.in_ahb_s2m_o), 1);
  check_eq("iopmp_raz_hresp",  get_ahb_s2m_hresp_err(dut.in_ahb_s2m_o), 0);
  check_eq("iopmp_raz_hrdata", get_ahb_s2m_hrdata(dut.in_ahb_s2m_o), 0);
  tick(dut);

  // 8) FI-hardened Hamming-(8,4) FSM fault injection
  check_eq("iopmp_fi_clean", dut.fi_fsm_err_o, 0);
  dut.rootp->rv_iopmp__DOT__state_q = 0x55U; // illegal codeword
  dut.eval();
  check_eq("iopmp_fi_detected_comb", dut.fi_fsm_err_o, 1);
  tick(dut);
  check_eq("iopmp_fi_latched", dut.fi_fsm_err_o, 1);
  dut.rst = 1;
  tick(dut);
  dut.rst = 0;
  dut.eval();
  check_eq("iopmp_fi_cleared_rst", dut.fi_fsm_err_o, 0);
}

}  // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);

  test_pmp();
  test_clint();
  test_clic();
  test_clic_pipe();
  test_plic();
  test_iopmp();

  if (g_fails != 0) {
    std::fprintf(stderr, "FAILED: %d/%d checks failed.\n", g_fails, g_checks);
    return 1;
  }
  std::printf("PASS: all %d checks passed.\n", g_checks);
  return 0;
}
