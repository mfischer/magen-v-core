// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Standalone Verilator unit test for RISC-V Debug & Trigger modules:
//   - rv_dtm      (JTAG TAP, IDCODE, BYPASS, DTMCS, DMI read/write/busy/reset)
//   - rv_dm       (DM registers, abstract GPR/CSR, AHB5 SBA, Hamming FSM FI)
//   - rv_triggers (Sdtrig mcontrol6 exact/NAPOT, priv, dmode, action, gating)

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>

#include "Vrv_dm.h"
#include "Vrv_dm___024root.h"
#include "Vrv_dtm.h"
#include "Vrv_triggers.h"
#include "verilated.h"

namespace {

int g_checks = 0;
int g_fails  = 0;

void check_eq(const char* name, uint32_t got, uint32_t exp) {
  ++g_checks;
  if (got != exp) {
    std::fprintf(stderr, "[FAIL] %s: got=0x%08x exp=0x%08x\n", name, got, exp);
    ++g_fails;
  }
}

void check_true(const char* name, bool cond) {
  ++g_checks;
  if (!cond) {
    std::fprintf(stderr, "[FAIL] %s: expected true\n", name);
    ++g_fails;
  }
}

// ---------------------------------------------------------------------------
// Packed struct bit helpers (matching rv_isa_pkg.sv & ahb5_pkg.sv)
// ---------------------------------------------------------------------------
struct DmCoreReq {
  bool     halt_req;
  bool     resume_req;
  bool     hart_reset;
  bool     reg_req;
  bool     reg_wr;
  uint16_t reg_addr;
  uint32_t reg_wdata;
};

DmCoreReq unpack_core_req(uint64_t v) {
  DmCoreReq r{};
  r.reg_wdata  = static_cast<uint32_t>(v & 0xFFFFFFFFULL);
  r.reg_addr   = static_cast<uint16_t>((v >> 32) & 0xFFFFULL);
  r.reg_wr     = ((v >> 48) & 1ULL) != 0;
  r.reg_req    = ((v >> 49) & 1ULL) != 0;
  r.hart_reset = ((v >> 50) & 1ULL) != 0;
  r.resume_req = ((v >> 51) & 1ULL) != 0;
  r.halt_req   = ((v >> 52) & 1ULL) != 0;
  return r;
}

uint64_t pack_core_resp(bool halted, bool running, bool havereset,
                        bool reg_ready, bool reg_err, uint32_t reg_rdata) {
  uint64_t v = static_cast<uint64_t>(reg_rdata);
  if (reg_err)   v |= (1ULL << 32);
  if (reg_ready) v |= (1ULL << 33);
  if (havereset) v |= (1ULL << 34);
  if (running)   v |= (1ULL << 35);
  if (halted)    v |= (1ULL << 36);
  return v;
}

struct AhbM2S {
  uint32_t hwdata;
  uint8_t  hmaster;
  bool     hexcl;
  bool     hnonsec;
  bool     hmastlock;
  uint8_t  hprot;
  uint8_t  hburst;
  uint8_t  hsize;
  bool     hwrite;
  uint8_t  htrans;
  uint32_t haddr;
};

AhbM2S unpack_ahb_m2s(const VlWide<3>& w) {
  auto bit_slice = [&](int lo, int len) -> uint32_t {
    uint32_t out = 0;
    for (int i = 0; i < len; ++i) {
      int pos = lo + i;
      uint32_t b = (w[pos / 32] >> (pos % 32)) & 1U;
      out |= (b << i);
    }
    return out;
  };
  AhbM2S m{};
  m.hwdata    = bit_slice(0, 32);
  m.hmaster   = static_cast<uint8_t>(bit_slice(32, 4));
  m.hexcl     = bit_slice(36, 1) != 0;
  m.hnonsec   = bit_slice(37, 1) != 0;
  m.hmastlock = bit_slice(38, 1) != 0;
  m.hprot     = static_cast<uint8_t>(bit_slice(39, 7));
  m.hburst    = static_cast<uint8_t>(bit_slice(46, 3));
  m.hsize     = static_cast<uint8_t>(bit_slice(49, 3));
  m.hwrite    = bit_slice(52, 1) != 0;
  m.htrans    = static_cast<uint8_t>(bit_slice(53, 2));
  m.haddr     = bit_slice(55, 32);
  return m;
}

uint64_t pack_ahb_s2m(uint32_t hrdata, bool hready, bool hresp_err, bool hexokay = false) {
  uint64_t v = 0;
  if (hexokay)   v |= 1ULL;
  if (hresp_err) v |= (1ULL << 1);
  if (hready)    v |= (1ULL << 2);
  v |= (static_cast<uint64_t>(hrdata) << 3);
  return v;
}

// ---------------------------------------------------------------------------
// JTAG DTM + DM Testbench Harness
// ---------------------------------------------------------------------------
struct DtmDmHarness {
  std::unique_ptr<Vrv_dtm> dtm;
  std::unique_ptr<Vrv_dm>  dm;
  std::map<uint32_t, uint32_t> sba_mem;
  std::map<uint16_t, uint32_t> core_regs;
  bool     core_halted    = false;
  bool     core_running   = true;
  bool     core_havereset = false;
  bool     force_reg_err  = false;
  bool     hold_dmi_ready = false;
  bool     ahb_data_phase = false;
  bool     ahb_lat_wr     = false;
  uint32_t ahb_lat_addr   = 0;
  uint32_t ahb_err_addr   = 0xDEAD0000U;
  bool     ahb_err_phase  = false;

  DtmDmHarness() : dtm(new Vrv_dtm("rv_dtm")), dm(new Vrv_dm("rv_dm")) {
    dtm->clk         = 0;
    dtm->rst         = 1;
    dtm->tck_i       = 0;
    dtm->tms_i       = 1;
    dtm->tdi_i       = 0;
    dtm->trst_n_i    = 1;
    dtm->dmi_ready_i = 0;
    dtm->dmi_rdata_i = 0;
    dtm->dmi_resp_i  = 0;

    dm->clk         = 0;
    dm->rst         = 1;
    dm->dmi_req_i   = 0;
    dm->dmi_wr_i    = 0;
    dm->dmi_addr_i  = 0;
    dm->dmi_wdata_i = 0;
    dm->core_resp_i = pack_core_resp(false, true, false, false, false, 0);
    dm->ahb_s2m_i   = pack_ahb_s2m(0, true, false);
  }

  void eval_pair() {
    // Wire DTM -> DM (optionally gate ready to test busy)
    dm->dmi_req_i   = hold_dmi_ready ? 0 : dtm->dmi_req_o;
    dm->dmi_wr_i    = dtm->dmi_wr_o;
    dm->dmi_addr_i  = dtm->dmi_addr_o;
    dm->dmi_wdata_i = dtm->dmi_wdata_o;

    dtm->dmi_ready_i = hold_dmi_ready ? 0 : dm->dmi_ready_o;
    dtm->dmi_rdata_i = dm->dmi_rdata_o;
    dtm->dmi_resp_i  = dm->dmi_resp_o;

    dtm->eval();
    dm->eval();
  }

  void tick(int n = 1) {
    for (int i = 0; i < n; ++i) {
      // Update mock core response before rising edge
      DmCoreReq creq = unpack_core_req(dm->core_req_o);
      if (creq.halt_req) {
        core_halted  = true;
        core_running = false;
      } else if (creq.resume_req && core_halted) {
        core_halted  = false;
        core_running = true;
      }

      bool     reg_ready = false;
      bool     reg_err   = false;
      uint32_t reg_rdata = 0;
      if (creq.reg_req) {
        reg_ready = true;
        if (force_reg_err) {
          reg_err = true;
        } else if (creq.reg_wr) {
          core_regs[creq.reg_addr] = creq.reg_wdata;
        } else {
          auto it = core_regs.find(creq.reg_addr);
          reg_rdata = (it != core_regs.end()) ? it->second : 0U;
        }
      }
      dm->core_resp_i = pack_core_resp(
          core_halted, core_running, core_havereset, reg_ready, reg_err, reg_rdata);

      // Update mock AHB5 slave response (2-cycle ERROR response)
      AhbM2S m2s = unpack_ahb_m2s(dm->ahb_m2s_o);
      if (ahb_err_phase) {
        dm->ahb_s2m_i = pack_ahb_s2m(0, true, true);
        ahb_err_phase = false;
        ahb_data_phase = false;
      } else if (ahb_data_phase) {
        if (ahb_lat_addr == ahb_err_addr) {
          dm->ahb_s2m_i = pack_ahb_s2m(0, false, true);
          ahb_err_phase = true;
        } else if (ahb_lat_wr) {
          sba_mem[ahb_lat_addr] = m2s.hwdata;
          dm->ahb_s2m_i = pack_ahb_s2m(0, true, false);
          ahb_data_phase = false;
        } else {
          auto it = sba_mem.find(ahb_lat_addr);
          uint32_t r = (it != sba_mem.end()) ? it->second : 0U;
          dm->ahb_s2m_i = pack_ahb_s2m(r, true, false);
          ahb_data_phase = false;
        }
      } else {
        dm->ahb_s2m_i = pack_ahb_s2m(0, true, false);
      }

      if (!ahb_err_phase && m2s.htrans == 2) {
        ahb_data_phase = true;
        ahb_lat_wr     = m2s.hwrite;
        ahb_lat_addr   = m2s.haddr;
      }

      // Rising edge
      dtm->clk = 1;
      dm->clk  = 1;
      eval_pair();
      // Falling edge
      dtm->clk = 0;
      dm->clk  = 0;
      eval_pair();
    }
  }

  void reset() {
    dtm->rst = 1;
    dm->rst  = 1;
    tick(4);
    dtm->rst = 0;
    dm->rst  = 0;
    tick(4);
  }

  // JTAG clock pulse (oversampled by clk: 4 low + 4 high cycles)
  uint8_t jtag_step(uint8_t tms, uint8_t tdi) {
    dtm->tms_i = tms;
    dtm->tdi_i = tdi;
    dtm->tck_i = 0;
    tick(4);
    uint8_t tdo = dtm->tdo_o;
    dtm->tck_i = 1;
    tick(4);
    dtm->tck_i = 0;
    tick(4);
    return tdo;
  }

  void jtag_reset_to_rti() {
    for (int i = 0; i < 6; ++i) {
      jtag_step(1, 0);
    }
    jtag_step(0, 0);
  }

  void jtag_write_ir(uint8_t ir) {
    jtag_step(1, 0);  // Select-DR
    jtag_step(1, 0);  // Select-IR
    jtag_step(0, 0);  // Capture-IR
    jtag_step(0, 0);  // Shift-IR
    for (int i = 0; i < 5; ++i) {
      jtag_step((i == 4) ? 1 : 0, (ir >> i) & 1U);
    }
    jtag_step(1, 0);  // Update-IR
    jtag_step(0, 0);  // Run-Test/Idle
  }

  uint64_t jtag_shift_dr(uint64_t val, int bits) {
    uint64_t out = 0;
    jtag_step(1, 0);  // Select-DR
    jtag_step(0, 0);  // Capture-DR
    jtag_step(0, 0);  // Shift-DR
    for (int i = 0; i < bits; ++i) {
      uint8_t b = jtag_step((i == bits - 1) ? 1 : 0,
                            static_cast<uint8_t>((val >> i) & 1ULL));
      out |= (static_cast<uint64_t>(b) << i);
    }
    jtag_step(1, 0);  // Update-DR
    jtag_step(0, 0);  // Run-Test/Idle
    return out;
  }

  uint64_t dmi_op_raw(uint8_t addr, uint32_t data, uint8_t op) {
    uint64_t pkt = (static_cast<uint64_t>(addr & 0x7FU) << 34) |
                   (static_cast<uint64_t>(data) << 2) |
                   static_cast<uint64_t>(op & 0x3U);
    return jtag_shift_dr(pkt, 41);
  }

  void dmi_write(uint8_t addr, uint32_t data) {
    dmi_op_raw(addr, data, 2);
    tick(6);
  }

  uint32_t dmi_read(uint8_t addr, uint8_t* resp_out = nullptr) {
    dmi_op_raw(addr, 0, 1);
    tick(6);
    uint64_t cap = dmi_op_raw(0, 0, 0);
    if (resp_out) {
      *resp_out = static_cast<uint8_t>(cap & 0x3ULL);
    }
    return static_cast<uint32_t>((cap >> 2) & 0xFFFFFFFFULL);
  }
};

void test_dtm_and_dm() {
  DtmDmHarness h;
  h.reset();
  h.jtag_reset_to_rti();

  // 1. Default IR is IDCODE
  uint32_t idcode = static_cast<uint32_t>(h.jtag_shift_dr(0, 32));
  check_eq("jtag_idcode", idcode, 0x10000001U);

  // 2. BYPASS (5'h1F) shifts TDI -> TDO delayed by 1 bit
  h.jtag_write_ir(0x1F);
  uint64_t bp = h.jtag_shift_dr(0x55ULL, 8);
  check_eq("jtag_bypass", static_cast<uint32_t>(bp), 0xAAU);

  // 3. DTMCS (5'h10): version=1, abits=7, idle=1, dmistat=0
  h.jtag_write_ir(0x10);
  uint32_t dtmcs = static_cast<uint32_t>(h.jtag_shift_dr(0, 32));
  check_eq("dtmcs_version", dtmcs & 0xFU, 1U);
  check_eq("dtmcs_abits", (dtmcs >> 4) & 0x3FU, 7U);
  check_eq("dtmcs_dmistat", (dtmcs >> 10) & 0x3U, 0U);
  check_eq("dtmcs_idle", (dtmcs >> 12) & 0x7U, 1U);

  // 4. Switch to DMI (5'h11), activate DM, check dmstatus & hartinfo
  h.jtag_write_ir(0x11);
  uint8_t resp = 0;
  h.dmi_write(0x10, 0x00000001U);  // dmactive=1
  uint32_t dmstatus = h.dmi_read(0x11, &resp);
  check_eq("dmstatus_resp", resp, 0U);
  check_eq("dmstatus_version", dmstatus & 0xFU, 2U);
  check_true("dmstatus_auth", ((dmstatus >> 7) & 1U) == 1U);
  check_true("dmstatus_running", ((dmstatus >> 10) & 3U) == 3U);

  uint32_t hartinfo = h.dmi_read(0x12, &resp);
  check_eq("hartinfo_nscratch", (hartinfo >> 20) & 0xFU, 2U);
  check_eq("hartinfo_datasize", (hartinfo >> 12) & 0xFU, 2U);

  uint32_t abs = h.dmi_read(0x16, &resp);
  check_eq("abstractcs_datacount", abs & 0xFU, 2U);
  check_eq("abstractcs_progbufsize", (abs >> 24) & 0x1FU, 0U);

  // 5. Halt, havereset/ackhavereset, ndmreset, abstract GPR & CSR R/W, resume
  h.core_havereset = true;
  h.tick(2);
  h.core_havereset = false;
  dmstatus = h.dmi_read(0x11);
  check_true("dmstatus_havereset_set", ((dmstatus >> 18) & 3U) == 3U);

  // ackhavereset + haltreq + ndmreset
  h.dmi_write(0x10, (1U << 31) | (1U << 28) | (1U << 1) | 1U);
  check_eq("ndmreset_high", h.dm->ndmreset_o, 1U);
  dmstatus = h.dmi_read(0x11);
  check_true("dmstatus_halted", ((dmstatus >> 8) & 3U) == 3U);
  check_true("dmstatus_havereset_clr", ((dmstatus >> 18) & 3U) == 0U);
  // Release ndmreset while keeping haltreq
  h.dmi_write(0x10, (1U << 31) | 1U);
  check_eq("ndmreset_low", h.dm->ndmreset_o, 0U);

  // Abstract write GPR x5 (0x1005)
  h.dmi_write(0x04, 0xCAFEBABEU);
  h.dmi_write(0x17, (2U << 20) | (1U << 17) | (1U << 16) | 0x1005U);
  check_eq("abs_gpr_wr", h.core_regs[0x1005], 0xCAFEBABEU);

  // Abstract read GPR x5 (0x1005)
  h.dmi_write(0x04, 0x00000000U);
  h.dmi_write(0x17, (2U << 20) | (1U << 17) | 0x1005U);
  check_eq("abs_gpr_rd", h.dmi_read(0x04), 0xCAFEBABEU);

  // Abstract write & read CSR mscratch (0x0340)
  h.dmi_write(0x04, 0x12345678U);
  h.dmi_write(0x17, (2U << 20) | (1U << 17) | (1U << 16) | 0x0340U);
  check_eq("abs_csr_wr", h.core_regs[0x0340], 0x12345678U);
  h.dmi_write(0x04, 0x0U);
  h.dmi_write(0x17, (2U << 20) | (1U << 17) | 0x0340U);
  check_eq("abs_csr_rd", h.dmi_read(0x04), 0x12345678U);

  // Abstract core reg_err -> cmderr=3, W1C clears
  h.force_reg_err = true;
  h.dmi_write(0x17, (2U << 20) | (1U << 17) | 0x1001U);
  h.force_reg_err = false;
  check_eq("abs_cmderr_except", (h.dmi_read(0x16) >> 8) & 0x7U, 3U);
  h.dmi_write(0x16, 0x7U << 8);
  check_eq("abs_cmderr_clr", (h.dmi_read(0x16) >> 8) & 0x7U, 0U);

  // Unsupported cmdtype -> cmderr=2
  h.dmi_write(0x17, (1U << 24));
  check_eq("abs_cmderr_notsup", (h.dmi_read(0x16) >> 8) & 0x7U, 2U);
  h.dmi_write(0x16, 0x7U << 8);

  // Resume core -> resumeack=1, running=1
  h.dmi_write(0x10, (1U << 30) | 1U);
  dmstatus = h.dmi_read(0x11);
  check_true("dmstatus_resumed", ((dmstatus >> 10) & 3U) == 3U);
  check_true("dmstatus_resumeack", ((dmstatus >> 16) & 3U) == 3U);

  // Abstract command while running -> cmderr=4
  h.dmi_write(0x17, (2U << 20) | (1U << 17) | 0x1001U);
  check_eq("abs_cmderr_haltres", (h.dmi_read(0x16) >> 8) & 0x7U, 4U);
  h.dmi_write(0x16, 0x7U << 8);

  // 6. SBA AHB5 master: write, readonaddr, auto-increment, readondata, errors
  h.sba_mem[0x20000000U] = 0x11111111U;
  h.sba_mem[0x20000004U] = 0x22222222U;
  // sbaccess=2 (word), sbreadonaddr=1, sbautoincrement=1, sbreadondata=1
  h.dmi_write(0x38, (1U << 20) | (2U << 17) | (1U << 16) | (1U << 15));
  h.dmi_write(0x39, 0x20000000U);  // triggers read of word 0, auto-inc -> +4
  check_eq("sba_read0", h.dmi_read(0x3C), 0x11111111U);  // triggers read of word 1
  check_eq("sba_autoinc_addr", h.dmi_read(0x39), 0x20000008U);
  check_eq("sba_read1", h.dmi_read(0x3C), 0x22222222U);

  // Disable readonaddr/readondata, write word at 0x20000010 and read back
  h.dmi_write(0x38, (2U << 17) | (1U << 16));
  h.dmi_write(0x39, 0x20000010U);
  h.dmi_write(0x3C, 0xAABBCCDDU);
  check_eq("sba_mem_wr", h.sba_mem[0x20000010U], 0xAABBCCDDU);
  check_eq("sba_wr_autoinc", h.dmi_read(0x39), 0x20000014U);

  // Bus error -> sberror=2
  h.dmi_write(0x38, (1U << 20) | (2U << 17));
  h.dmi_write(0x39, h.ahb_err_addr);
  check_eq("sba_err_bus", (h.dmi_read(0x38) >> 12) & 0x7U, 2U);
  h.dmi_write(0x38, (2U << 17) | (7U << 12));  // W1C sberror

  // Unaligned address -> sberror=3
  h.dmi_write(0x38, (1U << 20) | (2U << 17));
  h.dmi_write(0x39, 0x20000002U);
  check_eq("sba_err_align", (h.dmi_read(0x38) >> 12) & 0x7U, 3U);
  h.dmi_write(0x38, (2U << 17) | (7U << 12));

  // Unsupported size -> sberror=4
  h.dmi_write(0x38, (1U << 20) | (1U << 17));
  h.dmi_write(0x39, 0x20000000U);
  check_eq("sba_err_size", (h.dmi_read(0x38) >> 12) & 0x7U, 4U);
  h.dmi_write(0x38, (2U << 17) | (7U << 12));

  // 7. DTM busy sticky error & dmihardreset
  h.hold_dmi_ready = true;
  h.dmi_op_raw(0x11, 0, 1);  // starts pending DMI op that never gets ready
  uint64_t busy_cap = h.dmi_op_raw(0, 0, 0);
  check_eq("dmi_busy_stat", static_cast<uint32_t>(busy_cap & 0x3ULL), 3U);
  h.jtag_write_ir(0x10);
  dtmcs = static_cast<uint32_t>(h.jtag_shift_dr(1U << 17, 32));  // dmihardreset
  check_eq("dtmcs_dmistat_busy", (dtmcs >> 10) & 0x3U, 3U);
  dtmcs = static_cast<uint32_t>(h.jtag_shift_dr(0, 32));
  check_eq("dtmcs_dmistat_cleared", (dtmcs >> 10) & 0x3U, 0U);
  h.hold_dmi_ready = false;

  // 8. Hamming-(8,4) FSM FI fault detection (FI_HARDEN_EN=1)
  check_eq("dm_fi_clean", h.dm->fi_fsm_err_o, 0U);
  const uint8_t bad_states[] = {0x1FU, 0x00U, 0xFFU, 0x55U};
  for (size_t i = 0; i < sizeof(bad_states); ++i) {
    h.reset();
    check_eq("dm_fi_reset_clean", h.dm->fi_fsm_err_o, 0U);
    h.dm->rootp->rv_dm__DOT__fsm_q = bad_states[i];
    h.eval_pair();
    check_eq("dm_fi_comb_detect", h.dm->fi_fsm_err_o, 1U);
    h.tick(1);
    check_eq("dm_fi_latched", h.dm->fi_fsm_err_o, 1U);
    check_eq("dm_fi_recover_idle", h.dm->rootp->rv_dm__DOT__fsm_q, 0x1EU);
  }
}

void test_triggers() {
  std::unique_ptr<Vrv_triggers> tr(new Vrv_triggers("rv_triggers"));

  auto tick = [&](int n = 1) {
    for (int i = 0; i < n; ++i) {
      tr->clk = 1;
      tr->eval();
      tr->clk = 0;
      tr->eval();
    }
  };
  auto csr_wr = [&](uint16_t addr, uint32_t val) {
    tr->csr_wr_i    = 1;
    tr->csr_addr_i  = addr;
    tr->csr_wdata_i = val;
    tick(1);
    tr->csr_wr_i = 0;
    tr->eval();
  };
  auto csr_rd = [&](uint16_t addr) -> uint32_t {
    tr->csr_wr_i   = 0;
    tr->csr_addr_i = addr;
    tr->eval();
    return tr->csr_rdata_o;
  };

  tr->clk          = 0;
  tr->rst          = 1;
  tr->csr_wr_i     = 0;
  tr->csr_addr_i   = 0;
  tr->csr_wdata_i  = 0;
  tr->priv_i       = 3;  // RV_PRIV_M
  tr->debug_mode_i = 0;
  tr->if_valid_i   = 0;
  tr->if_pc_i      = 0;
  tr->lsu_valid_i  = 0;
  tr->lsu_wr_i     = 0;
  tr->lsu_addr_i   = 0;
  tick(2);
  tr->rst = 0;
  tick(1);

  // tinfo reports mcontrol6 (bit 6) for valid trigger, bit 0 for out-of-range
  csr_wr(0x7A0, 0);
  check_eq("trig_tinfo_valid", csr_rd(0x7A4), 0x40U);
  csr_wr(0x7A0, 4);
  check_eq("trig_tinfo_oor", csr_rd(0x7A4), 0x01U);

  // U-mode CSR access is illegal
  tr->priv_i = 0;  // RV_PRIV_U
  (void)csr_rd(0x7A0);
  check_eq("trig_csr_illegal_u", tr->csr_illegal_o, 1U);
  tr->priv_i = 3;
  (void)csr_rd(0x7A0);
  check_eq("trig_csr_legal_m", tr->csr_illegal_o, 0U);

  // Trigger 0: exact execute match in M-mode, action=0 (breakpoint)
  csr_wr(0x7A0, 0);
  csr_wr(0x7A2, 0x00001040U);
  // m=1 (bit6), execute=1 (bit2)
  csr_wr(0x7A1, (1U << 6) | (1U << 2));
  check_eq("trig_type6", (csr_rd(0x7A1) >> 28) & 0xFU, 6U);

  tr->if_valid_i = 1;
  tr->if_pc_i    = 0x00001040U;
  tr->eval();
  check_eq("trig_if_exact_hit", tr->trig_hit_o, 0x8U);  // if_hit
  tr->priv_i = 0;  // U-mode must NOT hit when u=0
  tr->eval();
  check_eq("trig_if_priv_gate", tr->trig_hit_o, 0x0U);
  tr->priv_i     = 3;
  tr->if_pc_i    = 0x00001044U;
  tr->eval();
  check_eq("trig_if_exact_miss", tr->trig_hit_o, 0x0U);
  tr->if_valid_i = 0;

  // Trigger 1: NAPOT load/store match (0x20000007 -> 0x20000000..0x2000000F), U-mode
  csr_wr(0x7A0, 1);
  csr_wr(0x7A2, 0x20000007U);
  // match=1 (bits[10:7]), u=1 (bit3), store=1 (bit1), load=1 (bit0)
  csr_wr(0x7A1, (1U << 7) | (1U << 3) | (1U << 1) | 1U);
  tr->priv_i      = 0;
  tr->lsu_valid_i = 1;
  tr->lsu_wr_i    = 0;
  tr->lsu_addr_i  = 0x2000000CU;
  tr->eval();
  check_eq("trig_napot_ld_hit", tr->trig_hit_o, 0x4U);  // ld_hit
  tr->lsu_wr_i   = 1;
  tr->lsu_addr_i = 0x20000000U;
  tr->eval();
  check_eq("trig_napot_st_hit", tr->trig_hit_o, 0x2U);  // st_hit
  tr->lsu_addr_i = 0x20000010U;
  tr->eval();
  check_eq("trig_napot_miss", tr->trig_hit_o, 0x0U);
  tr->lsu_valid_i = 0;
  tr->priv_i      = 3;

  // Trigger 2: dmode=1 + action=1 rejected in M-mode, accepted in debug mode
  csr_wr(0x7A0, 2);
  csr_wr(0x7A2, 0x00002000U);
  csr_wr(0x7A1, (1U << 27) | (1U << 12) | (1U << 6) | (1U << 2));
  check_eq("trig_dmode_blocked_m", (csr_rd(0x7A1) >> 27) & 1U, 0U);
  check_eq("trig_action_blocked_m", (csr_rd(0x7A1) >> 12) & 0xFU, 0U);

  tr->debug_mode_i = 1;
  csr_wr(0x7A1, (1U << 27) | (1U << 12) | (1U << 6) | (1U << 2));
  check_eq("trig_dmode_set_dbg", (csr_rd(0x7A1) >> 27) & 1U, 1U);
  check_eq("trig_action_set_dbg", (csr_rd(0x7A1) >> 12) & 0xFU, 1U);

  // Suppressed while debug_mode_i=1
  tr->if_valid_i = 1;
  tr->if_pc_i    = 0x00002000U;
  tr->eval();
  check_eq("trig_suppressed_dbg", tr->trig_hit_o, 0x0U);

  // Fires with action_dmode=1 when leaving debug mode
  tr->debug_mode_i = 0;
  tr->eval();
  check_eq("trig_action_dmode_hit", tr->trig_hit_o, 0x9U);  // if_hit | action_dmode

  // M-mode cannot overwrite dmode=1 trigger
  csr_wr(0x7A1, 0);
  check_eq("trig_dmode_protected", (csr_rd(0x7A1) >> 27) & 1U, 1U);
}

}  // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  test_dtm_and_dm();
  test_triggers();
  if (g_fails != 0) {
    std::fprintf(stderr, "test_rv_dbg FAILED: %d/%d checks failed\n", g_fails, g_checks);
    return 1;
  }
  std::printf("test_rv_dbg PASSED: %d checks\n", g_checks);
  return 0;
}
