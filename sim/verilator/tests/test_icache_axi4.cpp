// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Comprehensive Verilator unit & integration testbench for Magen V cache & bridge:
//   - rtl/common/magen_v_icache_2way.sv  (Vmagen_v_icache_2way, ECC_EN=0 and ECC_EN=1)
//   - rtl/common/magen_v_ahb5_to_axi4.sv (Vmagen_v_ahb5_to_axi4)
//
// Coverage:
//   1. I-Cache cold misses & Critical-Word-First (CWF) refills:
//      - Word 0 -> INCR8, Words 1..7 -> 2x WRAP4 starting at critical word
//      - Pipelined 0-wait-state back-to-back hits & wait-stated downstream refills
//   2. 2-way set associativity & 1-bit PLRU eviction ordering
//   3. HNONSEC / World-ID alias isolation ({nonsec, tag_addr})
//   4. Cache maintenance: inv_all (1-cycle full clear, mid-refill abort) &
//      inv_va (targeted VA invalidation, concurrent/pending inv_va)
//   5. Bypass mode (!icache_en_i, !cacheable_i, hwrite=1, non-word size)
//   6. Downstream AHB5 ERROR response propagation (bypass & CWF refill)
//   7. ECC_EN=1 Hsiao (39,32) SECDED fault injection:
//      - Data RAM SBE (data & ECC bits) -> corrected + fi_ecc_sbe_o=1
//      - Tag RAM SBE -> corrected + fi_ecc_sbe_o=1
//      - Data RAM DBE -> fi_ecc_dbe_o=1 + invalidate + self-healing refill
//      - Tag RAM DBE -> fi_ecc_dbe_o=1 + invalidate + self-healing refill
//      - Invalid-way ECC isolation (corrupt invalid way causes 0 false alarms)
//   8. Hardened Hamming-(8,4) FSM fault injection (fi_fsm_err_o)
//   9. AHB5-to-AXI4 bridge:
//      - SINGLE, INCR (multi-beat arbitrary length), INCR4, INCR8, INCR16, WRAP4, WRAP8
//      - Sub-word BYTE/HALF/WORD strobes & AxSIZE
//      - AxPROT[1]=HNONSEC, AxPROT[0]=HPROT[1], AxPROT[2]=~HPROT[0], AxCACHE, AxLOCK/HEXOKAY
//      - Independent AW/W/B/AR/R backpressure & protocol stability assertions
//      - AHB_BUSY wait states & early burst termination (read drain & write WSTRB=0 pad)
//      - SLVERR & DECERR -> 2-cycle AMBA AHB5 ERROR (single & burst)
//  10. End-to-end integration: magen_v_icache_2way -> magen_v_ahb5_to_axi4 -> AXI4 slave memory

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <iostream>
#include <map>
#include <unordered_map>
#include <vector>

#include "verilated.h"
#include "Vmagen_v_icache_2way.h"
#include "Vmagen_v_icache_2way___024root.h"
#include "Vmagen_v_ahb5_to_axi4.h"

#ifndef ECC_EN_VAL
#define ECC_EN_VAL 0
#endif

namespace {

int g_failures = 0;
int g_checks = 0;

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

// ---------------------------------------------------------------------------
// Packed AMBA AHB5 Helpers (matches rtl/pkg/ahb5_pkg.sv)
// ---------------------------------------------------------------------------
enum AhbTrans : uint8_t {
  AHB_IDLE   = 0,
  AHB_BUSY   = 1,
  AHB_NONSEQ = 2,
  AHB_SEQ    = 3
};

enum AhbSize : uint8_t {
  AHB_SZ_BYTE = 0,
  AHB_SZ_HALF = 1,
  AHB_SZ_WORD = 2
};

enum AhbBurst : uint8_t {
  AHB_SINGLE = 0,
  AHB_INCR   = 1,
  AHB_WRAP4  = 2,
  AHB_INCR4  = 3,
  AHB_WRAP8  = 4,
  AHB_INCR8  = 5,
  AHB_WRAP16 = 6,
  AHB_INCR16 = 7
};

struct AhbM2S {
  uint32_t haddr = 0;
  uint8_t  htrans = AHB_IDLE;
  bool     hwrite = false;
  uint8_t  hsize = AHB_SZ_WORD;
  uint8_t  hburst = AHB_SINGLE;
  uint8_t  hprot = 0x02; // Privileged opcode fetch by default
  bool     hmastlock = false;
  bool     hnonsec = false;
  bool     hexcl = false;
  uint8_t  hmaster = 0;
  uint32_t hwdata = 0;
};

struct AhbS2M {
  uint32_t hrdata = 0;
  bool     hready = true;
  bool     hresp = false;
  bool     hexokay = false;
};

template <typename WideT>
void pack_ahb_m2s(WideT& out, const AhbM2S& in) {
  out[0] = in.hwdata;
  out[1] = (static_cast<uint32_t>(in.hmaster & 0xFu)) |
           (static_cast<uint32_t>(in.hexcl ? 1u : 0u) << 4) |
           (static_cast<uint32_t>(in.hnonsec ? 1u : 0u) << 5) |
           (static_cast<uint32_t>(in.hmastlock ? 1u : 0u) << 6) |
           (static_cast<uint32_t>(in.hprot & 0x7Fu) << 7) |
           (static_cast<uint32_t>(in.hburst & 0x7u) << 14) |
           (static_cast<uint32_t>(in.hsize & 0x7u) << 17) |
           (static_cast<uint32_t>(in.hwrite ? 1u : 0u) << 20) |
           (static_cast<uint32_t>(in.htrans & 0x3u) << 21) |
           ((in.haddr & 0x1FFu) << 23);
  out[2] = (in.haddr >> 9) & 0x7FFFFFu;
}

template <typename WideT>
AhbM2S unpack_ahb_m2s(const WideT& in) {
  AhbM2S out;
  out.hwdata = in[0];
  out.hmaster = static_cast<uint8_t>(in[1] & 0xFu);
  out.hexcl = ((in[1] >> 4) & 1u) != 0;
  out.hnonsec = ((in[1] >> 5) & 1u) != 0;
  out.hmastlock = ((in[1] >> 6) & 1u) != 0;
  out.hprot = static_cast<uint8_t>((in[1] >> 7) & 0x7Fu);
  out.hburst = static_cast<uint8_t>((in[1] >> 14) & 0x7u);
  out.hsize = static_cast<uint8_t>((in[1] >> 17) & 0x7u);
  out.hwrite = ((in[1] >> 20) & 1u) != 0;
  out.htrans = static_cast<uint8_t>((in[1] >> 21) & 0x3u);
  out.haddr = ((in[1] >> 23) & 0x1FFu) | ((in[2] & 0x7FFFFFu) << 9);
  return out;
}

inline uint64_t pack_ahb_s2m(const AhbS2M& in) {
  return (static_cast<uint64_t>(in.hexokay ? 1u : 0u)) |
         (static_cast<uint64_t>(in.hresp ? 1u : 0u) << 1) |
         (static_cast<uint64_t>(in.hready ? 1u : 0u) << 2) |
         (static_cast<uint64_t>(in.hrdata) << 3);
}

inline AhbS2M unpack_ahb_s2m(uint64_t raw) {
  AhbS2M out;
  out.hexokay = (raw & 1ULL) != 0;
  out.hresp = ((raw >> 1) & 1ULL) != 0;
  out.hready = ((raw >> 2) & 1ULL) != 0;
  out.hrdata = static_cast<uint32_t>((raw >> 3) & 0xFFFFFFFFULL);
  return out;
}

// ---------------------------------------------------------------------------
// Cycle-Accurate AHB5 Backing Memory BFM (for I-Cache standalone tests)
// ---------------------------------------------------------------------------
struct RecordedMemBeat {
  uint32_t addr = 0;
  uint8_t  htrans = 0;
  uint8_t  hburst = 0;
  uint8_t  hsize = 0;
  bool     hwrite = false;
  bool     hnonsec = false;
  uint32_t data = 0;
};

class AhbMemoryModel {
 public:
  std::unordered_map<uint64_t, uint32_t> mem; // key: (nonsec ? 1ULL<<32 : 0) | word_addr
  std::vector<RecordedMemBeat> log;
  int wait_states = 0;
  bool err_on_addr_en = false;
  uint32_t err_addr = 0;
  bool err_on_beat_en = false;
  int err_beat_idx = -1;
  int beat_counter = 0;

  void write_word(uint32_t addr, bool nonsec, uint32_t val) {
    uint64_t key = (nonsec ? (1ULL << 32) : 0ULL) | (addr & ~3u);
    mem[key] = val;
  }

  uint32_t read_word(uint32_t addr, bool nonsec) const {
    uint64_t key = (nonsec ? (1ULL << 32) : 0ULL) | (addr & ~3u);
    auto it = mem.find(key);
    return (it != mem.end()) ? it->second : 0xDEAD0000u;
  }

  void fill_line(uint32_t line_base, bool nonsec, uint32_t seed_base) {
    for (uint32_t w = 0; w < 8; ++w) {
      write_word((line_base & ~0x1Fu) + w * 4u, nonsec, seed_base + w);
    }
  }

  void reset_state() {
    data_active_ = false;
    wait_rem_ = 0;
    err_cyc_ = 0;
    beat_counter = 0;
  }

  AhbS2M comb_out() const {
    AhbS2M s2m;
    if (err_cyc_ == 1) {
      s2m.hready = false;
      s2m.hresp = true;
      s2m.hrdata = 0;
      s2m.hexokay = false;
    } else if (err_cyc_ == 2) {
      s2m.hready = true;
      s2m.hresp = true;
      s2m.hrdata = 0;
      s2m.hexokay = false;
    } else if (wait_rem_ > 0) {
      s2m.hready = false;
      s2m.hresp = false;
      s2m.hrdata = 0;
      s2m.hexokay = false;
    } else {
      s2m.hready = true;
      s2m.hresp = false;
      s2m.hrdata = data_active_ && !data_req_.hwrite ? cur_rdata_ : 0u;
      s2m.hexokay = true;
    }
    return s2m;
  }

  void on_posedge(const AhbM2S& m2s) {
    if (err_cyc_ == 1) {
      err_cyc_ = 2;
      data_active_ = false;
      return;
    }
    if (err_cyc_ == 2) {
      err_cyc_ = 0;
    }
    if (wait_rem_ > 0) {
      --wait_rem_;
      if (wait_rem_ == 0 && data_will_err_) {
        err_cyc_ = 1;
        data_will_err_ = false;
      }
      return;
    }

    // Complete previous data phase write
    if (data_active_ && data_req_.hwrite) {
      uint32_t aligned = data_req_.haddr & ~3u;
      uint32_t old_w = read_word(aligned, data_req_.hnonsec);
      uint32_t mask = 0xFFFFFFFFu;
      if (data_req_.hsize == AHB_SZ_BYTE) {
        uint32_t sh = (data_req_.haddr & 3u) * 8u;
        mask = 0xFFu << sh;
      } else if (data_req_.hsize == AHB_SZ_HALF) {
        uint32_t sh = (data_req_.haddr & 2u) * 8u;
        mask = 0xFFFFu << sh;
      }
      uint32_t new_w = (old_w & ~mask) | (m2s.hwdata & mask);
      write_word(aligned, data_req_.hnonsec, new_w);
      if (!log.empty()) log.back().data = new_w;
    }

    // Sample new address phase (hready == 1)
    if (m2s.htrans == AHB_NONSEQ || m2s.htrans == AHB_SEQ) {
      data_active_ = true;
      data_req_ = m2s;
      bool inj_err = (err_on_addr_en && (m2s.haddr == err_addr)) ||
                     (err_on_beat_en && (beat_counter == err_beat_idx));
      ++beat_counter;
      cur_rdata_ = inj_err ? 0u : read_word(m2s.haddr, m2s.hnonsec);

      RecordedMemBeat rec;
      rec.addr = m2s.haddr;
      rec.htrans = m2s.htrans;
      rec.hburst = m2s.hburst;
      rec.hsize = m2s.hsize;
      rec.hwrite = m2s.hwrite;
      rec.hnonsec = m2s.hnonsec;
      rec.data = cur_rdata_;
      log.push_back(rec);

      if (inj_err) {
        if (wait_states > 0) {
          wait_rem_ = wait_states;
          data_will_err_ = true;
        } else {
          err_cyc_ = 1;
        }
      } else {
        wait_rem_ = wait_states;
        data_will_err_ = false;
      }
    } else {
      data_active_ = false;
    }
  }

 private:
  bool   data_active_ = false;
  AhbM2S data_req_;
  uint32_t cur_rdata_ = 0;
  int    wait_rem_ = 0;
  int    err_cyc_ = 0;
  bool   data_will_err_ = false;
};

// ---------------------------------------------------------------------------
// Cycle-Accurate AXI4 Slave BFM + Protocol Checker
// ---------------------------------------------------------------------------
class Axi4SlaveModel {
 public:
  struct AwLog {
    uint32_t addr = 0;
    uint8_t  len = 0;
    uint8_t  size = 0;
    uint8_t  burst = 0;
    bool     lock = false;
    uint8_t  cache = 0;
    uint8_t  prot = 0;
    uint8_t  id = 0;
    uint8_t  wbeats = 0;
  };
  struct ArLog {
    uint32_t addr = 0;
    uint8_t  len = 0;
    uint8_t  size = 0;
    uint8_t  burst = 0;
    bool     lock = false;
    uint8_t  cache = 0;
    uint8_t  prot = 0;
    uint8_t  id = 0;
  };

  std::unordered_map<uint64_t, uint32_t> mem; // key: (ns ? 1ULL<<32 : 0) | word_addr
  std::vector<AwLog> aw_log;
  std::vector<ArLog> ar_log;

  int aw_stall_cyc = 0;
  int w_stall_cyc = 0;
  int b_delay_cyc = 0;
  int ar_stall_cyc = 0;
  int r_stall_cyc = 0;

  uint8_t resp_override = 0; // 0=OKAY, 1=EXOKAY, 2=SLVERR, 3=DECERR
  int err_r_beat_idx = -1;   // Inject error on specific R beat index (-1=none)

  void write_word(uint32_t addr, bool nonsec, uint32_t val) {
    uint64_t key = (nonsec ? (1ULL << 32) : 0ULL) | (addr & ~3u);
    mem[key] = val;
  }

  uint32_t read_word(uint32_t addr, bool nonsec) const {
    uint64_t key = (nonsec ? (1ULL << 32) : 0ULL) | (addr & ~3u);
    auto it = mem.find(key);
    return (it != mem.end()) ? it->second : 0xCAFE0000u;
  }

  void fill_line(uint32_t line_base, bool nonsec, uint32_t seed_base) {
    for (uint32_t w = 0; w < 8; ++w) {
      write_word((line_base & ~0x1Fu) + w * 4u, nonsec, seed_base + w);
    }
  }

  void reset_state() {
    aw_active_ = false;
    aw_prev_valid_ = false;
    w_prev_valid_ = false;
    ar_prev_valid_ = false;
    aw_cnt_ = 0;
    w_cnt_ = 0;
    b_cnt_ = 0;
    ar_cnt_ = 0;
    r_cnt_ = 0;
    b_queue_.clear();
    r_queue_.clear();
    w_beat_idx_ = 0;
    w_addr_ = 0;
  }

  static uint32_t next_burst_addr(uint32_t cur, uint32_t start, uint8_t size,
                                  uint8_t burst, uint8_t len) {
    const uint32_t bytes = 1u << size;
    if (burst == 2) { // WRAP
      const uint32_t wrap_bytes = bytes * (static_cast<uint32_t>(len) + 1u);
      const uint32_t mask = wrap_bytes - 1u;
      return (start & ~mask) | ((cur + bytes) & mask);
    }
    return cur + bytes;
  }

  void drive_comb(Vmagen_v_ahb5_to_axi4* dut) {
    dut->m_axi_awready_i = (aw_cnt_ == 0 && !aw_active_) ? 1 : 0;
    dut->m_axi_wready_i  = (w_cnt_ == 0) ? 1 : 0;
    dut->m_axi_arready_i = (ar_cnt_ == 0 && r_queue_.empty()) ? 1 : 0;

    if (!b_queue_.empty() && b_cnt_ == 0) {
      dut->m_axi_bvalid_i = 1;
      dut->m_axi_bid_i = b_queue_.front().id;
      dut->m_axi_bresp_i = b_queue_.front().resp;
    } else {
      dut->m_axi_bvalid_i = 0;
      dut->m_axi_bid_i = 0;
      dut->m_axi_bresp_i = 0;
    }

    if (!r_queue_.empty() && r_cnt_ == 0) {
      dut->m_axi_rvalid_i = 1;
      dut->m_axi_rid_i = r_queue_.front().id;
      dut->m_axi_rdata_i = r_queue_.front().data;
      dut->m_axi_rresp_i = r_queue_.front().resp;
      dut->m_axi_rlast_i = r_queue_.front().last ? 1 : 0;
    } else {
      dut->m_axi_rvalid_i = 0;
      dut->m_axi_rid_i = 0;
      dut->m_axi_rdata_i = 0;
      dut->m_axi_rresp_i = 0;
      dut->m_axi_rlast_i = 0;
    }
  }

  struct AxiM2SSnapshot {
    bool awvalid = false, awready = false;
    uint32_t awaddr = 0; uint8_t awlen = 0, awsize = 0, awburst = 0, awcache = 0, awprot = 0, awid = 0; bool awlock = false;
    bool wvalid = false, wready = false, wlast = false;
    uint32_t wdata = 0; uint8_t wstrb = 0;
    bool bvalid = false, bready = false;
    bool arvalid = false, arready = false;
    uint32_t araddr = 0; uint8_t arlen = 0, arsize = 0, arburst = 0, arcache = 0, arprot = 0, arid = 0; bool arlock = false;
    bool rvalid = false, rready = false;
  };

  static AxiM2SSnapshot sample_axi(Vmagen_v_ahb5_to_axi4* dut) {
    AxiM2SSnapshot s;
    s.awvalid = dut->m_axi_awvalid_o != 0; s.awready = dut->m_axi_awready_i != 0;
    s.awaddr = dut->m_axi_awaddr_o; s.awlen = dut->m_axi_awlen_o;
    s.awsize = dut->m_axi_awsize_o; s.awburst = dut->m_axi_awburst_o;
    s.awlock = dut->m_axi_awlock_o != 0; s.awcache = dut->m_axi_awcache_o;
    s.awprot = dut->m_axi_awprot_o; s.awid = dut->m_axi_awid_o;
    s.wvalid = dut->m_axi_wvalid_o != 0; s.wready = dut->m_axi_wready_i != 0;
    s.wdata = dut->m_axi_wdata_o; s.wstrb = dut->m_axi_wstrb_o; s.wlast = dut->m_axi_wlast_o != 0;
    s.bvalid = dut->m_axi_bvalid_i != 0; s.bready = dut->m_axi_bready_o != 0;
    s.arvalid = dut->m_axi_arvalid_o != 0; s.arready = dut->m_axi_arready_i != 0;
    s.araddr = dut->m_axi_araddr_o; s.arlen = dut->m_axi_arlen_o;
    s.arsize = dut->m_axi_arsize_o; s.arburst = dut->m_axi_arburst_o;
    s.arlock = dut->m_axi_arlock_o != 0; s.arcache = dut->m_axi_arcache_o;
    s.arprot = dut->m_axi_arprot_o; s.arid = dut->m_axi_arid_o;
    s.rvalid = dut->m_axi_rvalid_i != 0; s.rready = dut->m_axi_rready_o != 0;
    return s;
  }

  void on_posedge(const AxiM2SSnapshot& s) {
    // AXI4 stability checks while !READY
    if (aw_prev_valid_) {
      CHECK(s.awvalid, "AXI4 AWVALID dropped before AWREADY");
      CHECK_EQ(s.awaddr, aw_prev_addr_, "AXI4 AWADDR changed while !AWREADY");
      CHECK_EQ(s.awlen, aw_prev_len_, "AXI4 AWLEN changed while !AWREADY");
      CHECK_EQ(s.awprot, aw_prev_prot_, "AXI4 AWPROT changed while !AWREADY");
    }
    if (w_prev_valid_) {
      CHECK(s.wvalid, "AXI4 WVALID dropped before WREADY");
      CHECK_EQ(s.wdata, w_prev_data_, "AXI4 WDATA changed while !WREADY");
      CHECK_EQ(s.wstrb, w_prev_strb_, "AXI4 WSTRB changed while !WREADY");
      CHECK_EQ(s.wlast ? 1 : 0, w_prev_last_, "AXI4 WLAST changed while !WREADY");
    }
    if (ar_prev_valid_) {
      CHECK(s.arvalid, "AXI4 ARVALID dropped before ARREADY");
      CHECK_EQ(s.araddr, ar_prev_addr_, "AXI4 ARADDR changed while !ARREADY");
      CHECK_EQ(s.arlen, ar_prev_len_, "AXI4 ARLEN changed while !ARREADY");
      CHECK_EQ(s.arprot, ar_prev_prot_, "AXI4 ARPROT changed while !ARREADY");
    }

    // Track unaccepted VALIDS
    aw_prev_valid_ = (s.awvalid && !s.awready);
    if (aw_prev_valid_) {
      aw_prev_addr_ = s.awaddr;
      aw_prev_len_  = s.awlen;
      aw_prev_prot_ = s.awprot;
    }
    w_prev_valid_ = (s.wvalid && !s.wready);
    if (w_prev_valid_) {
      w_prev_data_ = s.wdata;
      w_prev_strb_ = s.wstrb;
      w_prev_last_ = s.wlast ? 1 : 0;
    }
    ar_prev_valid_ = (s.arvalid && !s.arready);
    if (ar_prev_valid_) {
      ar_prev_addr_ = s.araddr;
      ar_prev_len_  = s.arlen;
      ar_prev_prot_ = s.arprot;
    }

    // Countdown stalls
    if (aw_cnt_ > 0) --aw_cnt_;
    else if (s.awvalid && !s.awready) aw_cnt_ = aw_stall_cyc;

    if (w_cnt_ > 0) --w_cnt_;
    else if (s.wvalid && !s.wready) w_cnt_ = w_stall_cyc;

    if (ar_cnt_ > 0) --ar_cnt_;
    else if (s.arvalid && !s.arready) ar_cnt_ = ar_stall_cyc;

    // AW handshake
    if (s.awvalid && s.awready) {
      AwLog a;
      a.addr = s.awaddr;
      a.len = s.awlen;
      a.size = s.awsize;
      a.burst = s.awburst;
      a.lock = s.awlock;
      a.cache = s.awcache;
      a.prot = s.awprot;
      a.id = s.awid;
      aw_log.push_back(a);

      aw_active_ = true;
      cur_aw_ = a;
      w_addr_ = a.addr;
      w_beat_idx_ = 0;
      w_ns_ = ((a.prot >> 1) & 1u) != 0;

      // Apply any W beats that arrived before AW!
      for (const auto& wb : early_w_beats_) {
        apply_w_beat(wb.data, wb.strb, wb.last);
      }
      early_w_beats_.clear();
      aw_cnt_ = aw_stall_cyc;
    }

    // W handshake
    if (s.wvalid && s.wready) {
      if (aw_active_) {
        apply_w_beat(s.wdata, s.wstrb, s.wlast);
      } else {
        early_w_beats_.push_back({s.wdata, s.wstrb, s.wlast});
      }
      w_cnt_ = w_stall_cyc;
    }

    // B handshake
    if (b_cnt_ > 0) {
      --b_cnt_;
    } else if (s.bvalid && s.bready) {
      b_queue_.pop_front();
      if (!b_queue_.empty()) b_cnt_ = b_delay_cyc;
    }

    // AR handshake
    if (s.arvalid && s.arready) {
      ArLog r;
      r.addr = s.araddr;
      r.len = s.arlen;
      r.size = s.arsize;
      r.burst = s.arburst;
      r.lock = s.arlock;
      r.cache = s.arcache;
      r.prot = s.arprot;
      r.id = s.arid;
      ar_log.push_back(r);

      uint32_t addr = r.addr;
      bool ns = ((r.prot >> 1) & 1u) != 0;
      for (int i = 0; i <= static_cast<int>(r.len); ++i) {
        uint8_t rresp = resp_override;
        if (err_r_beat_idx == i) rresp = 2; // SLVERR
        uint32_t d = (rresp >= 2) ? 0xBAD0BEEFu : read_word(addr, ns);
        r_queue_.push_back({r.id, d, rresp, (i == static_cast<int>(r.len))});
        addr = next_burst_addr(addr, r.addr, r.size, r.burst, r.len);
      }
      r_cnt_ = r_stall_cyc;
      ar_cnt_ = ar_stall_cyc;
    }

    // R handshake
    if (r_cnt_ > 0) {
      --r_cnt_;
    } else if (s.rvalid && s.rready) {
      r_queue_.pop_front();
      if (!r_queue_.empty()) r_cnt_ = r_stall_cyc;
    }
  }

 private:
  struct EarlyW { uint32_t data; uint8_t strb; bool last; };
  struct BBeat  { uint8_t id; uint8_t resp; };
  struct RBeat  { uint8_t id; uint32_t data; uint8_t resp; bool last; };

  void apply_w_beat(uint32_t data, uint8_t strb, bool last) {
    uint32_t aligned = w_addr_ & ~3u;
    uint32_t old_w = read_word(aligned, w_ns_);
    uint32_t mask = 0;
    for (int b = 0; b < 4; ++b) {
      if ((strb >> b) & 1u) mask |= (0xFFu << (b * 8));
    }
    write_word(aligned, w_ns_, (old_w & ~mask) | (data & mask));
    bool exp_last = (w_beat_idx_ == static_cast<int>(cur_aw_.len));
    CHECK_EQ(last ? 1 : 0, exp_last ? 1 : 0, "AXI4 WLAST matches AWLEN beat count");
    if (!aw_log.empty()) aw_log.back().wbeats = static_cast<uint8_t>(w_beat_idx_ + 1);
    if (last) {
      aw_active_ = false;
      b_queue_.push_back({cur_aw_.id, resp_override});
      b_cnt_ = b_delay_cyc;
    } else {
      w_addr_ = next_burst_addr(w_addr_, cur_aw_.addr, cur_aw_.size, cur_aw_.burst, cur_aw_.len);
      ++w_beat_idx_;
    }
  }

  bool aw_active_ = false;
  AwLog cur_aw_;
  uint32_t w_addr_ = 0;
  int w_beat_idx_ = 0;
  bool w_ns_ = false;
  std::vector<EarlyW> early_w_beats_;
  std::deque<BBeat> b_queue_;
  std::deque<RBeat> r_queue_;

  int aw_cnt_ = 0;
  int w_cnt_ = 0;
  int b_cnt_ = 0;
  int ar_cnt_ = 0;
  int r_cnt_ = 0;

  bool aw_prev_valid_ = false;
  uint32_t aw_prev_addr_ = 0;
  uint8_t aw_prev_len_ = 0, aw_prev_prot_ = 0;
  bool w_prev_valid_ = false;
  uint32_t w_prev_data_ = 0;
  uint8_t w_prev_strb_ = 0, w_prev_last_ = 0;
  bool ar_prev_valid_ = false;
  uint32_t ar_prev_addr_ = 0;
  uint8_t ar_prev_len_ = 0, ar_prev_prot_ = 0;
};

// ---------------------------------------------------------------------------
// I-Cache Test Harness Wrapper
// ---------------------------------------------------------------------------
class ICacheHarness {
 public:
  Vmagen_v_icache_2way* dut;
  AhbMemoryModel mem;
  bool saw_sbe = false;
  bool saw_dbe = false;
  int sbe_count = 0;
  int dbe_count = 0;

  ICacheHarness() {
    dut = new Vmagen_v_icache_2way;
    dut->clk = 0;
    dut->rst = 1;
    dut->icache_en_i = 1;
    dut->cacheable_i = 1;
    dut->inv_all_i = 0;
    dut->inv_va_valid_i = 0;
    dut->inv_va_i = 0;
    AhbM2S idle;
    pack_ahb_m2s(dut->cpu_m2s_i, idle);
    pack_ahb_m2s(dut->cpu_m2s_i, idle);
    dut->mem_s2m_i = pack_ahb_s2m(AhbS2M{});
  }

  ~ICacheHarness() { delete dut; }

  void comb() {
    dut->mem_s2m_i = pack_ahb_s2m(mem.comb_out());
    dut->eval();
  }

  void step() {
    comb();
    if (dut->fi_ecc_sbe_o) { saw_sbe = true; ++sbe_count; }
    if (dut->fi_ecc_dbe_o) { saw_dbe = true; ++dbe_count; }
    const AhbM2S mem_req = unpack_ahb_m2s(dut->mem_m2s_o);
    dut->clk = 1;
    dut->eval();
    mem.on_posedge(mem_req);
    dut->clk = 0;
    comb();
  }

  void reset() {
    dut->rst = 1;
    dut->icache_en_i = 1;
    dut->cacheable_i = 1;
    dut->inv_all_i = 0;
    dut->inv_va_valid_i = 0;
    dut->inv_va_i = 0;
    AhbM2S idle;
    pack_ahb_m2s(dut->cpu_m2s_i, idle);
    mem.reset_state();
    step();
    step();
    dut->rst = 0;
    comb();
    clear_ecc_flags();
  }

  void clear_ecc_flags() {
    saw_sbe = false;
    saw_dbe = false;
    sbe_count = 0;
    dbe_count = 0;
  }

  // Single AHB5 transfer (read or write)
  AhbS2M ahb_xfer(uint32_t addr, bool nonsec = false, bool write = false,
                  uint32_t wdata = 0, uint8_t hsize = AHB_SZ_WORD,
                  uint8_t hprot = 0x02, int* cycles_out = nullptr) {
    AhbM2S req;
    req.haddr = addr;
    req.htrans = AHB_NONSEQ;
    req.hwrite = write;
    req.hsize = hsize;
    req.hburst = AHB_SINGLE;
    req.hprot = hprot;
    req.hnonsec = nonsec;
    pack_ahb_m2s(dut->cpu_m2s_i, req);
    comb();

    int cyc = 0;
    while (!unpack_ahb_s2m(dut->cpu_s2m_o).hready) {
      step();
      ++cyc;
      CHECK(cyc < 200, "Timeout waiting for cpu hready in ahb_xfer addr phase");
    }
    step(); // Accept Address Phase
    ++cyc;

    // Enter Data Phase (drive IDLE on next address phase)
    AhbM2S data_phase;
    data_phase.htrans = AHB_IDLE;
    data_phase.hwdata = wdata;
    pack_ahb_m2s(dut->cpu_m2s_i, data_phase);
    comb();

    AhbS2M resp = unpack_ahb_s2m(dut->cpu_s2m_o);
    while (!resp.hready) {
      if (resp.hresp) {
        // Error cycle 1 (hready=0, hresp=1) -> expect cycle 2 (hready=1, hresp=1)
        step();
        ++cyc;
        resp = unpack_ahb_s2m(dut->cpu_s2m_o);
        CHECK(resp.hready && resp.hresp, "AHB5 2-cycle ERROR cycle 2 check");
        break;
      }
      step();
      ++cyc;
      resp = unpack_ahb_s2m(dut->cpu_s2m_o);
      CHECK(cyc < 200, "Timeout waiting for cpu hready in ahb_xfer data phase");
    }
    if (cycles_out) *cycles_out = cyc;
    step(); // Advance past data phase cleanly
    return resp;
  }

  // Pipelined back-to-back reads (one word every cycle on hits!)
  std::vector<uint32_t> ahb_read_pipelined(const std::vector<uint32_t>& addrs,
                                           bool nonsec = false, int* cycles_out = nullptr) {
    std::vector<uint32_t> out;
    out.reserve(addrs.size());
    if (addrs.empty()) return out;

    int cyc = 0;
    // Ensure bus ready
    while (!unpack_ahb_s2m(dut->cpu_s2m_o).hready) {
      step();
      ++cyc;
      CHECK(cyc < 200, "Timeout before pipelined read");
    }

    // Launch address 0
    AhbM2S req;
    req.haddr = addrs[0];
    req.htrans = AHB_NONSEQ;
    req.hsize = AHB_SZ_WORD;
    req.hprot = 0x02;
    req.hnonsec = nonsec;
    pack_ahb_m2s(dut->cpu_m2s_i, req);
    step();
    ++cyc;

    for (size_t i = 0; i < addrs.size(); ++i) {
      if (i + 1 < addrs.size()) {
        req.haddr = addrs[i + 1];
        req.htrans = AHB_NONSEQ;
      } else {
        req.htrans = AHB_IDLE;
      }
      pack_ahb_m2s(dut->cpu_m2s_i, req);
      comb();
      AhbS2M s2m = unpack_ahb_s2m(dut->cpu_s2m_o);
      while (!s2m.hready) {
        step();
        ++cyc;
        s2m = unpack_ahb_s2m(dut->cpu_s2m_o);
        CHECK(cyc < 500, "Timeout in pipelined read");
      }
      CHECK(!s2m.hresp, "Unexpected ERROR in pipelined read");
      out.push_back(s2m.hrdata);
      step();
      ++cyc;
    }
    if (cycles_out) *cycles_out = cyc;
    return out;
  }

  void inv_all() {
    dut->inv_all_i = 1;
    step();
    dut->inv_all_i = 0;
    comb();
  }

  void inv_va(uint32_t va) {
    dut->inv_va_valid_i = 1;
    dut->inv_va_i = va;
    step();
    dut->inv_va_valid_i = 0;
    step(); // Allow IC_INVAL tag compare cycle to complete
  }
};

// ---------------------------------------------------------------------------
// Test 1: I-Cache Miss, CWF Refill (INCR8 & 2x WRAP4), Pipelined Hits, PLRU
// ---------------------------------------------------------------------------
void test_icache_core_and_cwf() {
  std::cout << "[test] magen_v_icache_2way (ECC_EN=" << ECC_EN_VAL
            << "): CWF refill, pipelined hits, PLRU...\n";
  ICacheHarness h;
  h.reset();

  // 1. Word-0 miss -> INCR8 burst
  h.mem.fill_line(0x10000000u, false, 0x11000000u);
  h.mem.log.clear();
  auto r0 = h.ahb_xfer(0x10000000u, false);
  CHECK(!r0.hresp && r0.hrdata == 0x11000000u, "Word-0 cold miss returns word 0");
  CHECK_EQ(h.mem.log.size(), 8u, "Word-0 miss issued 8 refill beats");
  CHECK_EQ(h.mem.log[0].addr, 0x10000000u, "INCR8 beat 0 addr");
  CHECK_EQ(h.mem.log[0].hburst, AHB_INCR8, "Word-0 miss uses AHB_INCR8");
  CHECK_EQ(h.mem.log[0].htrans, AHB_NONSEQ, "Beat 0 is NONSEQ");
  for (int w = 1; w < 8; ++w) {
    CHECK_EQ(h.mem.log[w].addr, 0x10000000u + static_cast<uint32_t>(w * 4), "INCR8 sequential beat addr");
    CHECK_EQ(h.mem.log[w].htrans, AHB_SEQ, "INCR8 beat is SEQ");
  }

  // Pipelined hit across all 8 words -> 0 memory traffic, 1 cycle per beat!
  h.mem.log.clear();
  std::vector<uint32_t> line0_addrs;
  for (uint32_t w = 0; w < 8; ++w) line0_addrs.push_back(0x10000000u + w * 4u);
  int pipe_cyc = 0;
  auto pipe_vals = h.ahb_read_pipelined(line0_addrs, false, &pipe_cyc);
  CHECK_EQ(h.mem.log.size(), 0u, "All 8 words hit in cache (0 mem accesses)");
  CHECK_EQ(pipe_cyc, 9, "8 back-to-back pipelined hits complete in 9 cycles (0 wait states)");
  for (uint32_t w = 0; w < 8; ++w) {
    CHECK_EQ(pipe_vals[w], 0x11000000u + w, "Pipelined hit data matches");
  }

  // 2. Test CWF refills for ALL critical-word offsets 1..7 on distinct sets
  for (uint32_t crit = 1; crit < 8; ++crit) {
    const uint32_t set_idx = crit + 10u; // sets 11..17
    const uint32_t base = 0x10000000u + (set_idx << 5);
    const uint32_t seed = 0x22000000u + (crit << 12);
    h.mem.fill_line(base, false, seed);
    h.mem.log.clear();

    // Alternate 0 and 2 wait states on downstream memory
    h.mem.wait_states = (crit & 1u) ? 2 : 0;
    auto rc = h.ahb_xfer(base + crit * 4u, false);
    h.mem.wait_states = 0;

    CHECK(!rc.hresp && rc.hrdata == (seed + crit), "CWF miss returns exact critical word");
    CHECK_EQ(h.mem.log.size(), 8u, "CWF miss fetches 8 beats");
    CHECK_EQ(h.mem.log[0].addr, base + crit * 4u, "CWF Beat 0 IS critical word");
    CHECK_EQ(h.mem.log[0].hburst, AHB_WRAP4, "Unaligned CWF uses AHB_WRAP4");
    CHECK_EQ(h.mem.log[0].htrans, AHB_NONSEQ, "First WRAP4 beat 0 is NONSEQ");
    CHECK_EQ(h.mem.log[4].htrans, AHB_NONSEQ, "Second WRAP4 beat 4 is NONSEQ");
    CHECK_EQ(h.mem.log[4].hburst, AHB_WRAP4, "Second half uses AHB_WRAP4");

    // Verify all 8 words of the line were populated with zero duplicates
    std::vector<uint32_t> seen;
    for (const auto& rec : h.mem.log) seen.push_back((rec.addr - base) >> 2);
    std::sort(seen.begin(), seen.end());
    for (uint32_t w = 0; w < 8; ++w) CHECK_EQ(seen[w], w, "CWF covered all 8 words");

    // Subsequent reads hit all 8 words
    h.mem.log.clear();
    std::vector<uint32_t> addrs;
    for (uint32_t w = 0; w < 8; ++w) addrs.push_back(base + w * 4u);
    auto hits = h.ahb_read_pipelined(addrs, false);
    CHECK_EQ(h.mem.log.size(), 0u, "Post-CWF all 8 words hit");
    for (uint32_t w = 0; w < 8; ++w) CHECK_EQ(hits[w], seed + w, "Post-CWF hit word matches");
  }

  // 3. 2-way Set Associativity & 1-bit PLRU Eviction on Set 3
  const uint32_t set3 = 3u << 5;
  const uint32_t addrA = 0x10000000u | set3; // Tag 0x10000
  const uint32_t addrB = 0x10001000u | set3; // Tag 0x10001
  const uint32_t addrC = 0x10002000u | set3; // Tag 0x10002
  h.mem.fill_line(addrA, false, 0xAA000000u);
  h.mem.fill_line(addrB, false, 0xBB000000u);
  h.mem.fill_line(addrC, false, 0xCC000000u);

  CHECK_EQ(h.ahb_xfer(addrA + 8u, false).hrdata, 0xAA000002u, "Fill Way 0 with A");
  CHECK_EQ(h.ahb_xfer(addrB + 12u, false).hrdata, 0xBB000003u, "Fill Way 1 with B");

  // Hit A -> flips PLRU victim to Way 1 (B)
  h.mem.log.clear();
  CHECK_EQ(h.ahb_xfer(addrA + 4u, false).hrdata, 0xAA000001u, "Hit A in Way 0");
  CHECK_EQ(h.mem.log.size(), 0u, "A hit causes 0 mem accesses");

  // Miss C -> MUST evict B (Way 1), keeping A (Way 0)!
  h.mem.log.clear();
  CHECK_EQ(h.ahb_xfer(addrC + 0u, false).hrdata, 0xCC000000u, "Miss C evicts B");
  CHECK_EQ(h.mem.log.size(), 8u, "C miss refilled 8 words");

  // A & C must both HIT; B must MISS!
  h.mem.log.clear();
  CHECK_EQ(h.ahb_xfer(addrA + 16u, false).hrdata, 0xAA000004u, "A still cached after C");
  CHECK_EQ(h.ahb_xfer(addrC + 20u, false).hrdata, 0xCC000005u, "C cached");
  CHECK_EQ(h.mem.log.size(), 0u, "A and C both hit with 0 mem accesses");

  // Access B -> misses (was evicted!) and evicts A (since C was accessed last)
  CHECK_EQ(h.ahb_xfer(addrB + 0u, false).hrdata, 0xBB000000u, "B was evicted and refilled");
  CHECK_EQ(h.mem.log.size(), 8u, "B caused refill");
}

// ---------------------------------------------------------------------------
// Test 2: HNONSEC Isolation, inv_all/inv_va, Bypass, Downstream Errors
// ---------------------------------------------------------------------------
void test_icache_tz_maint_bypass_err() {
  std::cout << "[test] magen_v_icache_2way (ECC_EN=" << ECC_EN_VAL
            << "): HNONSEC world isolation, inv_all/inv_va, bypass, errors...\n";
  ICacheHarness h;
  h.reset();

  // 1. HNONSEC=0 vs HNONSEC=1 isolation at SAME address 0x10000400
  const uint32_t alias_addr = 0x10000400u;
  h.mem.fill_line(alias_addr, false, 0x5EC00000u); // Secure
  h.mem.fill_line(alias_addr, true,  0x0000BEE0u); // Non-Secure

  CHECK_EQ(h.ahb_xfer(alias_addr + 0u, false).hrdata, 0x5EC00000u, "Secure fill");
  h.mem.log.clear();
  CHECK_EQ(h.ahb_xfer(alias_addr + 4u, true).hrdata, 0x0000BEE1u, "NS access to same VA MUST miss Secure line");
  CHECK_EQ(h.mem.log.size(), 8u, "NS alias refilled independently");

  h.mem.log.clear();
  CHECK_EQ(h.ahb_xfer(alias_addr + 8u, false).hrdata, 0x5EC00002u, "Secure line still cached");
  CHECK_EQ(h.ahb_xfer(alias_addr + 12u, true).hrdata, 0x0000BEE3u, "NS line still cached");
  CHECK_EQ(h.mem.log.size(), 0u, "Both S & NS lines coexist and hit");

  // 2. inv_va targeted invalidation (invalidates matching VA, leaves other set/way intact)
  const uint32_t set_x = 0x10000500u; // Set 0x28, Tag 0x10000
  const uint32_t set_x_w1 = 0x10001500u; // Set 0x28, Tag 0x10001
  const uint32_t set_y = 0x10000600u; // Set 0x30
  h.mem.fill_line(set_x, false, 0x30000000u);
  h.mem.fill_line(set_x_w1, false, 0x31000000u);
  h.mem.fill_line(set_y, false, 0x40000000u);
  CHECK_EQ(h.ahb_xfer(set_x, false).hrdata, 0x30000000u, "Fill set_x way 0");
  CHECK_EQ(h.ahb_xfer(set_x_w1, false).hrdata, 0x31000000u, "Fill set_x way 1");
  CHECK_EQ(h.ahb_xfer(set_y, false).hrdata, 0x40000000u, "Fill set_y");

  // Update memory at all 3 locations, then inv_va only set_x!
  h.mem.fill_line(set_x, false, 0x3000F000u);
  h.mem.fill_line(set_x_w1, false, 0x3100F000u);
  h.mem.fill_line(set_y, false, 0x4000F000u);
  h.inv_va(set_x + 12u);

  h.mem.log.clear();
  CHECK_EQ(h.ahb_xfer(set_x_w1 + 4u, false).hrdata, 0x31000001u, "inv_va kept other way in same set");
  CHECK_EQ(h.ahb_xfer(set_y + 4u, false).hrdata, 0x40000001u, "inv_va kept other set");
  CHECK_EQ(h.mem.log.size(), 0u, "Non-invalidated entries still hit");

  CHECK_EQ(h.ahb_xfer(set_x + 4u, false).hrdata, 0x3000F001u, "inv_va invalidated target VA -> refilled");
  CHECK_EQ(h.mem.log.size(), 8u, "Target VA caused refill");

  // 3. Concurrent inv_va during active hit/lookup (pending inv_va path)
  h.mem.fill_line(set_y, false, 0x44440000u);
  h.dut->inv_va_valid_i = 1;
  h.dut->inv_va_i = set_y;
  // Issue a read to set_x_w1 on the same cycle inv_va pulses
  CHECK_EQ(h.ahb_xfer(set_x_w1 + 8u, false).hrdata, 0x31000002u, "Concurrent hit during inv_va");
  h.dut->inv_va_valid_i = 0;
  h.step();
  h.mem.log.clear();
  CHECK_EQ(h.ahb_xfer(set_y + 8u, false).hrdata, 0x44440002u, "Pending inv_va took effect");
  CHECK_EQ(h.mem.log.size(), 8u, "Pending inv_va invalidated set_y");

  // 4. inv_all 1-cycle full invalidation
  h.mem.fill_line(set_x, false, 0x55550000u);
  h.mem.fill_line(set_x_w1, false, 0x66660000u);
  h.inv_all();
  h.mem.log.clear();
  CHECK_EQ(h.ahb_xfer(set_x, false).hrdata, 0x55550000u, "inv_all invalidated set_x");
  CHECK_EQ(h.ahb_xfer(set_x_w1, false).hrdata, 0x66660000u, "inv_all invalidated set_x_w1");
  CHECK_EQ(h.mem.log.size(), 16u, "Both refilled after 1-cycle inv_all");

  // 5. inv_all mid-refill abort (must not validate stale refilled line)
  const uint32_t mid_addr = 0x10000800u;
  h.mem.fill_line(mid_addr, false, 0x77770000u);
  h.mem.wait_states = 1;
  {
    AhbM2S req;
    req.haddr = mid_addr;
    req.htrans = AHB_NONSEQ;
    req.hsize = AHB_SZ_WORD;
    req.hprot = 0x02;
    pack_ahb_m2s(h.dut->cpu_m2s_i, req);
    h.step(); // Accept addr
    req.htrans = AHB_IDLE;
    pack_ahb_m2s(h.dut->cpu_m2s_i, req);
    for (int i = 0; i < 4; ++i) h.step();
    // Pulse inv_all mid-refill and update backing memory!
    h.mem.fill_line(mid_addr, false, 0x88880000u);
    h.dut->inv_all_i = 1;
    h.step();
    h.dut->inv_all_i = 0;
    while (!unpack_ahb_s2m(h.dut->cpu_s2m_o).hready) h.step();
    h.step();
  }
  h.mem.wait_states = 0;
  h.mem.log.clear();
  CHECK_EQ(h.ahb_xfer(mid_addr + 4u, false).hrdata, 0x88880001u, "Mid-refill inv_all aborted line validation");
  CHECK_EQ(h.mem.log.size(), 8u, "Line re-fetched cleanly after mid-refill inv_all");

  // 6. Bypass (!icache_en_i, !cacheable_i, hwrite=1, sub-word)
  h.inv_all();
  h.mem.fill_line(0x10000A00u, false, 0x99990000u);
  h.dut->icache_en_i = 0;
  h.mem.log.clear();
  CHECK_EQ(h.ahb_xfer(0x10000A00u, false).hrdata, 0x99990000u, "icache_en=0 bypass read");
  CHECK_EQ(h.mem.log.size(), 1u, "icache_en=0 issues SINGLE bypass, not 8-word refill");
  CHECK_EQ(h.mem.log[0].hburst, AHB_SINGLE, "Bypass uses AHB_SINGLE");
  h.mem.write_word(0x10000A00u, false, 0x99991111u);
  CHECK_EQ(h.ahb_xfer(0x10000A00u, false).hrdata, 0x99991111u, "icache_en=0 sees live memory");

  h.dut->icache_en_i = 1;
  h.dut->cacheable_i = 0;
  h.mem.log.clear();
  CHECK_EQ(h.ahb_xfer(0x10000A04u, false).hrdata, 0x99990001u, "cacheable=0 bypass read");
  CHECK_EQ(h.mem.log.size(), 1u, "cacheable=0 issues SINGLE bypass");
  h.dut->cacheable_i = 1;

  // Bypass write + sub-word read
  auto wr_resp = h.ahb_xfer(0x10000A08u, false, true, 0xDEADCAFEu, AHB_SZ_WORD, 0x03);
  CHECK(!wr_resp.hresp, "Bypass word write OKAY");
  CHECK_EQ(h.mem.read_word(0x10000A08u, false), 0xDEADCAFEu, "Bypass write updated backing memory");
  auto byte_resp = h.ahb_xfer(0x10000A09u, false, false, 0u, AHB_SZ_BYTE, 0x03);
  CHECK(!byte_resp.hresp && ((byte_resp.hrdata >> 8) & 0xFFu) == 0xCAu, "Bypass sub-word read OK");

  // 7. Downstream AHB5 ERROR propagation
  // 7a. Bypass error
  h.dut->cacheable_i = 0;
  h.mem.err_on_addr_en = true;
  h.mem.err_addr = 0x10000B00u;
  auto err_byp = h.ahb_xfer(0x10000B00u, false);
  CHECK(err_byp.hresp && err_byp.hready, "Bypass downstream ERROR propagated as 2-cycle HRESP=ERROR");
  h.mem.err_on_addr_en = false;
  h.dut->cacheable_i = 1;

  // 7b. Refill Beat 0 (critical word) error
  h.mem.err_on_addr_en = true;
  h.mem.err_addr = 0x10000C08u;
  auto err_cwf = h.ahb_xfer(0x10000C08u, false);
  CHECK(err_cwf.hresp && err_cwf.hready, "CWF Beat 0 ERROR propagated as 2-cycle HRESP=ERROR");
  h.mem.err_on_addr_en = false;

  // 7c. Refill Beat 3 error (Beat 0 succeeded, line NOT validated)
  h.mem.fill_line(0x10000D00u, false, 0xABCD0000u);
  h.mem.beat_counter = 0;
  h.mem.err_on_beat_en = true;
  h.mem.err_beat_idx = 3;
  auto err_late = h.ahb_xfer(0x10000D00u, false);
  h.mem.err_on_beat_en = false;
  CHECK(!err_late.hresp && err_late.hrdata == 0xABCD0000u, "Late beat error still returns clean CWF beat 0");
  h.mem.log.clear();
  CHECK_EQ(h.ahb_xfer(0x10000D04u, false).hrdata, 0xABCD0001u, "Broken refill line stayed invalid -> refilled cleanly");
  CHECK_EQ(h.mem.log.size(), 8u, "Clean refill executed after broken refill");
}

// ---------------------------------------------------------------------------
// Test 3: ECC_EN=1 SBE/DBE Injection & Hardened FSM Fault Injection
// ---------------------------------------------------------------------------
void test_icache_ecc_and_fi() {
  std::cout << "[test] magen_v_icache_2way (ECC_EN=" << ECC_EN_VAL
            << "): FSM FI" << (ECC_EN_VAL ? " + Hsiao SECDED SBE/DBE" : "") << "...\n";
  ICacheHarness h;
  h.reset();

#if ECC_EN_VAL == 1
  auto* root = h.dut->rootp;
  // Populate Set 2 Way 0 (0x10000040..0x1000005C) and leave Way 1 invalid
  const uint32_t base = 0x10000040u; // set=2, word 0..7 -> data mem index [16..23]
  h.mem.fill_line(base, false, 0xCAFE1000u);
  CHECK_EQ(h.ahb_xfer(base, false).hrdata, 0xCAFE1000u, "Populate Set 2 Way 0");
  CHECK(!h.saw_sbe && !h.saw_dbe, "Clean fill has 0 ECC errors");

  // 1. Corrupt invalid Way 1 Tag & Data with 2-bit flips -> MUST NOT raise false alarms!
  root->magen_v_icache_2way__DOT__u_tag_w1__DOT__gen_ecc__DOT__mem[2] ^= 0x3ULL;
  root->magen_v_icache_2way__DOT__u_data_w1__DOT__gen_ecc__DOT__mem[16] ^= 0x3ULL;
  h.clear_ecc_flags();
  CHECK_EQ(h.ahb_xfer(base + 4u, false).hrdata, 0xCAFE1001u, "Hit Way 0 cleanly despite Way 1 invalid garbage");
  CHECK(!h.saw_sbe && !h.saw_dbe, "Invalid Way 1 garbage ignored by ECC reporter");

  // 2. Data RAM SBE (data bit 7 and ECC check bit 35) -> corrected + fi_ecc_sbe_o=1
  for (int bit : {7, 35}) {
    root->magen_v_icache_2way__DOT__u_data_w0__DOT__gen_ecc__DOT__mem[18] ^= (1ULL << bit);
    h.clear_ecc_flags();
    h.mem.log.clear();
    auto r = h.ahb_xfer(base + 8u, false);
    CHECK(!r.hresp && r.hrdata == 0xCAFE1002u, "Data SBE corrected seamlessly");
    CHECK_EQ(h.mem.log.size(), 0u, "Data SBE served as cache hit (0 mem accesses)");
    CHECK(h.saw_sbe && !h.saw_dbe, "Data SBE asserted fi_ecc_sbe_o only");
    // Unflip for clean second pass
    root->magen_v_icache_2way__DOT__u_data_w0__DOT__gen_ecc__DOT__mem[18] ^= (1ULL << bit);
  }

  // 3. Tag RAM SBE (bit 4 and ECC check bit 33) -> corrected + fi_ecc_sbe_o=1
  for (int bit : {4, 33}) {
    root->magen_v_icache_2way__DOT__u_tag_w0__DOT__gen_ecc__DOT__mem[2] ^= (1ULL << bit);
    h.clear_ecc_flags();
    h.mem.log.clear();
    auto r = h.ahb_xfer(base + 12u, false);
    CHECK(!r.hresp && r.hrdata == 0xCAFE1003u, "Tag SBE corrected seamlessly");
    CHECK_EQ(h.mem.log.size(), 0u, "Tag SBE served as cache hit");
    CHECK(h.saw_sbe && !h.saw_dbe, "Tag SBE asserted fi_ecc_sbe_o only");
    root->magen_v_icache_2way__DOT__u_tag_w0__DOT__gen_ecc__DOT__mem[2] ^= (1ULL << bit);
  }

  // 4. Data RAM DBE -> fi_ecc_dbe_o=1 + invalidates Way 0 + self-healing refill!
  h.mem.fill_line(base, false, 0xCAFE2000u);
  root->magen_v_icache_2way__DOT__u_data_w0__DOT__gen_ecc__DOT__mem[19] ^= ((1ULL << 2) | (1ULL << 19));
  h.clear_ecc_flags();
  h.mem.log.clear();
  auto r_ddbe = h.ahb_xfer(base + 12u, false);
  CHECK(!r_ddbe.hresp && r_ddbe.hrdata == 0xCAFE2003u, "Data DBE self-healed via C-AHB5 refill");
  CHECK(h.saw_dbe && !h.saw_sbe, "Data DBE asserted fi_ecc_dbe_o");
  CHECK_EQ(h.mem.log.size(), 8u, "Data DBE triggered clean 8-word refill");
  h.clear_ecc_flags();
  h.mem.log.clear();
  CHECK_EQ(h.ahb_xfer(base + 12u, false).hrdata, 0xCAFE2003u, "Post-DBE refill hits cleanly");
  CHECK(!h.saw_sbe && !h.saw_dbe && h.mem.log.empty(), "Post-DBE hit clean");

  // 5. Tag RAM DBE -> fi_ecc_dbe_o=1 + invalidates Way 0 + self-healing refill!
  h.mem.fill_line(base, false, 0xCAFE3000u);
  root->magen_v_icache_2way__DOT__u_tag_w0__DOT__gen_ecc__DOT__mem[2] ^= ((1ULL << 1) | (1ULL << 34));
  h.clear_ecc_flags();
  h.mem.log.clear();
  auto r_tdbe = h.ahb_xfer(base + 16u, false);
  CHECK(!r_tdbe.hresp && r_tdbe.hrdata == 0xCAFE3004u, "Tag DBE self-healed via C-AHB5 refill");
  CHECK(h.saw_dbe && !h.saw_sbe, "Tag DBE asserted fi_ecc_dbe_o");
  CHECK_EQ(h.mem.log.size(), 8u, "Tag DBE triggered clean 8-word refill");
#endif

  // 6. Hardened Hamming-(8,4) icache_fsm_e Fault Injection
  // Valid icache_fsm_e: 0x1E, 0x2D, 0x33, 0x4B, 0x55, 0x66, 0x78, 0x87
  const std::vector<uint8_t> bad_states = {
      0x00, // Stuck-at-0
      0xFF, // Stuck-at-1
      // Single-bit flips from IC_IDLE (0x1E)
      0x1F, 0x1C, 0x1A, 0x16, 0x0E, 0x3E, 0x5E, 0x9E,
      // 2-bit and 3-bit flips from IC_LOOKUP (0x2D) & IC_REFILL (0x4B)
      0x2E, 0x27, 0x69, 0x48, 0x4F, 0xCB,
      // Valid Hamming codewords NOT in icache_fsm_e (CW_9..CW_14)
      0x99, 0xAA, 0xB4, 0xCC, 0xD2, 0xE1,
  };
  for (uint8_t cw : bad_states) {
    h.reset();
    CHECK_EQ(h.dut->fi_fsm_err_o, 0u, "fi_fsm_err_o clear after reset");
    h.dut->rootp->magen_v_icache_2way__DOT__state_q = cw;
    h.comb();
    CHECK_EQ(unpack_ahb_s2m(h.dut->cpu_s2m_o).hready, false, "Corrupted FSM stalls cpu hready");
    h.step();
    CHECK_EQ(h.dut->fi_fsm_err_o, 1u, "Illegal icache_fsm_e state latched fi_fsm_err_o");
    CHECK_EQ(h.dut->rootp->magen_v_icache_2way__DOT__state_q, 0x1Eu, "Corrupted FSM recovered to IC_IDLE");
  }
}

// ---------------------------------------------------------------------------
// AHB5-to-AXI4 Bridge Test Harness
// ---------------------------------------------------------------------------
class AxiBridgeHarness {
 public:
  Vmagen_v_ahb5_to_axi4* dut;
  Axi4SlaveModel axi;

  AxiBridgeHarness() {
    dut = new Vmagen_v_ahb5_to_axi4;
    dut->clk = 0;
    dut->rst = 1;
    dut->hsel_i = 1;
    AhbM2S idle;
    pack_ahb_m2s(dut->ahb_m2s_i, idle);
    axi.reset_state();
  }

  ~AxiBridgeHarness() { delete dut; }

  void comb() {
    axi.drive_comb(dut);
    dut->eval();
  }

  void step() {
    comb();
    const auto snap = Axi4SlaveModel::sample_axi(dut);
    dut->clk = 1;
    dut->eval();
    axi.on_posedge(snap);
    dut->clk = 0;
    comb();
  }

  void reset() {
    dut->rst = 1;
    dut->hsel_i = 1;
    AhbM2S idle;
    pack_ahb_m2s(dut->ahb_m2s_i, idle);
    axi.reset_state();
    step();
    step();
    dut->rst = 0;
    comb();
  }

  AhbS2M single_xfer(uint32_t addr, bool write, uint32_t wdata,
                     uint8_t hsize = AHB_SZ_WORD, uint8_t hburst = AHB_SINGLE,
                     bool hnonsec = false, uint8_t hprot = 0x03,
                     bool hexcl = false, uint8_t hmaster = 0) {
    AhbM2S req;
    req.haddr = addr;
    req.htrans = AHB_NONSEQ;
    req.hwrite = write;
    req.hsize = hsize;
    req.hburst = hburst;
    req.hprot = hprot;
    req.hnonsec = hnonsec;
    req.hexcl = hexcl;
    req.hmaster = hmaster;
    pack_ahb_m2s(dut->ahb_m2s_i, req);
    comb();

    int cyc = 0;
    while (!unpack_ahb_s2m(dut->ahb_s2m_o).hready) {
      step();
      if (++cyc >= 200) { CHECK(false, "Bridge addr phase timeout"); break; }
    }
    step();

    AhbM2S dp;
    dp.htrans = AHB_IDLE;
    dp.hwdata = wdata;
    pack_ahb_m2s(dut->ahb_m2s_i, dp);
    comb();

    AhbS2M resp = unpack_ahb_s2m(dut->ahb_s2m_o);
    while (!resp.hready) {
      if (resp.hresp) {
        step();
        resp = unpack_ahb_s2m(dut->ahb_s2m_o);
        CHECK(resp.hready && resp.hresp, "Bridge 2-cycle AHB5 ERROR cycle 2");
        break;
      }
      step();
      if (++cyc >= 200) { CHECK(false, "Bridge data phase timeout"); break; }
      resp = unpack_ahb_s2m(dut->ahb_s2m_o);
    }
    step();
    return resp;
  }

  // Burst transfer with optional AHB_BUSY gaps or early termination
  bool burst_xfer(uint32_t start_addr, bool write, uint8_t hburst,
                  const std::vector<uint32_t>& wdatas, std::vector<uint32_t>& rdatas,
                  int busy_after_beat = -1, int early_stop_after = -1,
                  bool early_follow_nonseq = false, uint32_t follow_addr = 0,
                  uint32_t* follow_rdata = nullptr,
                  uint8_t hsize = AHB_SZ_WORD, bool hnonsec = false, uint8_t hprot = 0x03) {
    rdatas.clear();
    const size_t n = wdatas.size();
    uint32_t addr = start_addr;
    const uint32_t bytes = 1u << hsize;
    uint32_t wrap_mask = 0xFFFFFFFFu;
    if (hburst == AHB_WRAP4) wrap_mask = (bytes * 4u) - 1u;
    else if (hburst == AHB_WRAP8) wrap_mask = (bytes * 8u) - 1u;
    else if (hburst == AHB_WRAP16) wrap_mask = (bytes * 16u) - 1u;

    auto next_addr = [&](uint32_t a) {
      if (hburst == AHB_WRAP4 || hburst == AHB_WRAP8 || hburst == AHB_WRAP16) {
        return (start_addr & ~wrap_mask) | ((a + bytes) & wrap_mask);
      }
      return a + bytes;
    };

    // Beat 0 Address Phase
    AhbM2S req;
    req.haddr = addr;
    req.htrans = AHB_NONSEQ;
    req.hwrite = write;
    req.hsize = hsize;
    req.hburst = hburst;
    req.hprot = hprot;
    req.hnonsec = hnonsec;
    pack_ahb_m2s(dut->ahb_m2s_i, req);
    comb();

    int cyc = 0;
    while (!unpack_ahb_s2m(dut->ahb_s2m_o).hready) {
      step();
      CHECK(++cyc < 200, "Burst beat 0 addr timeout");
    }
    step();

    bool saw_error = false;
    for (size_t i = 0; i < n; ++i) {
      // Optional AHB_BUSY cycle before beat i+1
      if (static_cast<int>(i) == busy_after_beat && (i + 1 < n)) {
        AhbM2S busy_req = req;
        busy_req.haddr = next_addr(addr);
        busy_req.htrans = AHB_BUSY;
        busy_req.hwdata = write ? wdatas[i] : 0u;
        pack_ahb_m2s(dut->ahb_m2s_i, busy_req);
        comb();
        AhbS2M s2m = unpack_ahb_s2m(dut->ahb_s2m_o);
        while (!s2m.hready) {
          if (s2m.hresp) {
            saw_error = true;
            step();
            s2m = unpack_ahb_s2m(dut->ahb_s2m_o);
            CHECK(s2m.hready && s2m.hresp, "Burst ERROR during busy check");
            req.htrans = AHB_IDLE;
            pack_ahb_m2s(dut->ahb_m2s_i, req);
            step();
            return false;
          }
          step();
          CHECK(++cyc < 300, "Burst beat wait timeout");
          s2m = unpack_ahb_s2m(dut->ahb_s2m_o);
        }
        if (!write) rdatas.push_back(s2m.hrdata);
        step(); // Accept beat i completion & enter BUSY data phase
        // Now complete the BUSY cycle
        AhbM2S seq_req = req;
        addr = next_addr(addr);
        seq_req.haddr = addr;
        seq_req.htrans = AHB_SEQ;
        seq_req.hwdata = 0;
        pack_ahb_m2s(dut->ahb_m2s_i, seq_req);
        comb();
        CHECK(unpack_ahb_s2m(dut->ahb_s2m_o).hready, "BUSY data phase must have HREADY=1");
        step();
        continue;
      }

      // Check early termination after beat i
      bool do_early_stop = (early_stop_after >= 0) && (static_cast<int>(i) == early_stop_after);

      if (do_early_stop) {
        if (early_follow_nonseq) {
          req.haddr = follow_addr;
          req.htrans = AHB_NONSEQ;
          req.hwrite = false;
          req.hburst = AHB_SINGLE;
          req.hsize = AHB_SZ_WORD;
        } else {
          req.htrans = AHB_IDLE;
        }
      } else if (i + 1 < n) {
        addr = next_addr(addr);
        req.haddr = addr;
        req.htrans = AHB_SEQ;
      } else {
        req.htrans = AHB_IDLE;
      }
      req.hwdata = write ? wdatas[i] : 0u;
      pack_ahb_m2s(dut->ahb_m2s_i, req);
      comb();

      AhbS2M s2m = unpack_ahb_s2m(dut->ahb_s2m_o);
      while (!s2m.hready) {
        if (s2m.hresp) {
          saw_error = true;
          step();
          s2m = unpack_ahb_s2m(dut->ahb_s2m_o);
          CHECK(s2m.hready && s2m.hresp, "Burst 2-cycle ERROR cycle 2 check");
          req.htrans = AHB_IDLE;
          pack_ahb_m2s(dut->ahb_m2s_i, req);
          step();
          return false;
        }
        step();
        CHECK(++cyc < 300, "Burst beat data timeout");
        s2m = unpack_ahb_s2m(dut->ahb_s2m_o);
      }
      if (!write) rdatas.push_back(s2m.hrdata);
      step();

      if (do_early_stop) {
        if (early_follow_nonseq) {
          AhbM2S idle_req;
          idle_req.htrans = AHB_IDLE;
          pack_ahb_m2s(dut->ahb_m2s_i, idle_req);
          comb();
          AhbS2M fs2m = unpack_ahb_s2m(dut->ahb_s2m_o);
          while (!fs2m.hready) {
            step();
            CHECK(++cyc < 300, "Follow NONSEQ timeout after early termination");
            fs2m = unpack_ahb_s2m(dut->ahb_s2m_o);
          }
          if (follow_rdata) *follow_rdata = fs2m.hrdata;
          step();
        }
        return true;
      }
    }
    return !saw_error;
  }
};

// ---------------------------------------------------------------------------
// Test 4: AHB5-to-AXI4 Bridge Comprehensive Tests
// ---------------------------------------------------------------------------
void test_ahb5_to_axi4() {
  std::cout << "[test] magen_v_ahb5_to_axi4: bursts, sub-word, AxPROT, backpressure, errors...\n";
  AxiBridgeHarness h;
  h.reset();

  // 1. Single word W/R + AxPROT / AxCACHE / AxLOCK / HEXOKAY verification
  h.axi.ar_log.clear();
  h.axi.aw_log.clear();
  auto w1 = h.single_xfer(0x60000010u, true, 0xA5A55A5Au, AHB_SZ_WORD, AHB_SINGLE,
                          false, 0x3F, true, 2);
  CHECK(!w1.hresp && !w1.hexokay, "Single word write OKAY (EXOKAY=0 on OKAY)");
  CHECK_EQ(h.axi.aw_log.back().prot, 0x01u, "AxPROT: Sec(0), Priv(1), Data(0) -> 3'b001");
  CHECK_EQ(h.axi.aw_log.back().cache, 0x0Fu, "AxCACHE: Mod/Buf/RA/WA -> 4'b1111");
  CHECK_EQ(h.axi.aw_log.back().lock, true, "AxLOCK=1 on HEXCL=1");
  CHECK_EQ(h.axi.aw_log.back().id, 2u, "AxID=HMASTER=2");

  // EXOKAY + S/NS memory isolation test on read
  h.axi.write_word(0x60000010u, true, 0x5A5AA5A5u);
  h.axi.resp_override = 1; // EXOKAY
  auto r1 = h.single_xfer(0x60000010u, false, 0u, AHB_SZ_WORD, AHB_SINGLE,
                          true, 0x02, true, 1);
  h.axi.resp_override = 0;
  CHECK(!r1.hresp && r1.hexokay && r1.hrdata == 0x5A5AA5A5u, "Single NS opcode read + EXOKAY");
  CHECK_EQ(h.axi.ar_log.back().prot, 0x07u, "AxPROT: Instr(1), NS(1), Priv(1) -> 3'b111");
  CHECK_EQ(h.axi.ar_log.back().cache, 0x00u, "AxCACHE=0 when non-modifiable");

  // Unprivileged NS Data (AxPROT = 010)
  h.single_xfer(0x60000020u, true, 0x12345678u, AHB_SZ_WORD, AHB_SINGLE, true, 0x01);
  CHECK_EQ(h.axi.aw_log.back().prot, 0x02u, "AxPROT: Data(0), NS(1), Unpriv(0) -> 3'b010");

  // 2. Sub-word BYTE & HALF writes/reads at all lane offsets
  h.single_xfer(0x60000100u, true, 0x00000000u, AHB_SZ_WORD, AHB_SINGLE, false);
  h.single_xfer(0x60000100u, true, 0x11111111u, AHB_SZ_BYTE, AHB_SINGLE, false);
  h.single_xfer(0x60000101u, true, 0x22222222u, AHB_SZ_BYTE, AHB_SINGLE, false);
  h.single_xfer(0x60000102u, true, 0x44443333u, AHB_SZ_HALF, AHB_SINGLE, false);
  auto rsub = h.single_xfer(0x60000100u, false, 0u, AHB_SZ_WORD, AHB_SINGLE, false);
  CHECK_EQ(rsub.hrdata, 0x44442211u, "Sub-word BYTE+HALF writes merged accurately via WSTRB");
  auto rb2 = h.single_xfer(0x60000102u, false, 0u, AHB_SZ_HALF, AHB_SINGLE, false);
  CHECK_EQ((rb2.hrdata >> 16) & 0xFFFFu, 0x4444u, "Sub-word HALF read returns upper halfword");

  // 3. Bursts: INCR4, INCR8, INCR16, WRAP4 (all 4 starting offsets), WRAP8, and AHB_INCR
  std::vector<uint32_t> rvec;
  // INCR4
  std::vector<uint32_t> w4 = {0xB001, 0xB002, 0xB003, 0xB004};
  CHECK(h.burst_xfer(0x60001000u, true, AHB_INCR4, w4, rvec), "INCR4 write OK");
  CHECK_EQ(h.axi.aw_log.back().len, 3u, "INCR4 AWLEN=3");
  CHECK_EQ(h.axi.aw_log.back().burst, 1u, "INCR4 AWBURST=INCR");
  CHECK(h.burst_xfer(0x60001000u, false, AHB_INCR4, std::vector<uint32_t>(4, 0), rvec), "INCR4 read OK");
  CHECK_EQ(rvec.size(), 4u, "INCR4 read 4 words");
  for (size_t i = 0; i < 4; ++i) CHECK_EQ(rvec[i], w4[i], "INCR4 readback");

  // INCR8
  std::vector<uint32_t> w8(8);
  for (int i = 0; i < 8; ++i) w8[i] = 0xC000u + i;
  CHECK(h.burst_xfer(0x60001100u, true, AHB_INCR8, w8, rvec), "INCR8 write OK");
  CHECK_EQ(h.axi.aw_log.back().len, 7u, "INCR8 AWLEN=7");
  CHECK(h.burst_xfer(0x60001100u, false, AHB_INCR8, std::vector<uint32_t>(8, 0), rvec), "INCR8 read OK");
  for (size_t i = 0; i < 8; ++i) CHECK_EQ(rvec[i], w8[i], "INCR8 readback");

  // INCR16
  std::vector<uint32_t> w16(16);
  for (int i = 0; i < 16; ++i) w16[i] = 0xD000u + i;
  CHECK(h.burst_xfer(0x60001200u, true, AHB_INCR16, w16, rvec), "INCR16 write OK");
  CHECK_EQ(h.axi.aw_log.back().len, 15u, "INCR16 AWLEN=15");
  CHECK(h.burst_xfer(0x60001200u, false, AHB_INCR16, std::vector<uint32_t>(16, 0), rvec), "INCR16 read OK");
  for (size_t i = 0; i < 16; ++i) CHECK_EQ(rvec[i], w16[i], "INCR16 readback");

  // WRAP4 starting at offset 2 (0x60001308 -> wraps 08, 0C, 00, 04)
  std::vector<uint32_t> ww4 = {0xE002, 0xE003, 0xE000, 0xE001};
  CHECK(h.burst_xfer(0x60001308u, true, AHB_WRAP4, ww4, rvec), "WRAP4 write OK");
  CHECK_EQ(h.axi.aw_log.back().burst, 2u, "WRAP4 AWBURST=WRAP");
  CHECK_EQ(h.axi.aw_log.back().len, 3u, "WRAP4 AWLEN=3");
  CHECK_EQ(h.axi.read_word(0x60001300u, false), 0xE000u, "WRAP4 wrapped word 0");
  CHECK_EQ(h.axi.read_word(0x60001304u, false), 0xE001u, "WRAP4 wrapped word 1");
  CHECK(h.burst_xfer(0x6000130Cu, false, AHB_WRAP4, std::vector<uint32_t>(4, 0), rvec), "WRAP4 read OK");
  CHECK_EQ(rvec[0], 0xE003u, "WRAP4 read beat 0");
  CHECK_EQ(rvec[1], 0xE000u, "WRAP4 read beat 1 wrapped");
  CHECK_EQ(rvec[2], 0xE001u, "WRAP4 read beat 2");
  CHECK_EQ(rvec[3], 0xE002u, "WRAP4 read beat 3");

  // WRAP8 starting at offset 5
  std::vector<uint32_t> ww8 = {5, 6, 7, 0, 1, 2, 3, 4};
  CHECK(h.burst_xfer(0x60001414u, true, AHB_WRAP8, ww8, rvec), "WRAP8 write OK");
  CHECK_EQ(h.axi.aw_log.back().burst, 2u, "WRAP8 AWBURST=WRAP");
  CHECK(h.burst_xfer(0x6000140Cu, false, AHB_WRAP8, std::vector<uint32_t>(8, 0), rvec), "WRAP8 read OK");
  CHECK_EQ(rvec[0], 3u, "WRAP8 read beat 0");
  CHECK_EQ(rvec[5], 0u, "WRAP8 read wrapped beat 5");

  // Unspecified-length AHB_INCR (5 beats)
  std::vector<uint32_t> wi5 = {0x501, 0x502, 0x503, 0x504, 0x505};
  h.axi.aw_log.clear();
  CHECK(h.burst_xfer(0x60001500u, true, AHB_INCR, wi5, rvec), "AHB_INCR 5-beat write OK");
  CHECK_EQ(h.axi.aw_log.size(), 5u, "AHB_INCR splits cleanly into 5 single AXI4 writes");
  CHECK(h.burst_xfer(0x60001500u, false, AHB_INCR, std::vector<uint32_t>(5, 0), rvec), "AHB_INCR 5-beat read OK");
  for (size_t i = 0; i < 5; ++i) CHECK_EQ(rvec[i], wi5[i], "AHB_INCR readback");

  // 4. Asymmetric AXI4 Backpressure + AHB_BUSY + Early Burst Termination
  h.axi.aw_stall_cyc = 3;
  h.axi.w_stall_cyc = 1;
  h.axi.b_delay_cyc = 2;
  h.axi.ar_stall_cyc = 2;
  h.axi.r_stall_cyc = 2;
  h.axi.reset_state();

  std::vector<uint32_t> wbp = {0xF100, 0xF101, 0xF102, 0xF103};
  CHECK(h.burst_xfer(0x60002000u, true, AHB_INCR4, wbp, rvec, 1), "Backpressured INCR4 write w/ AHB_BUSY");
  CHECK(h.burst_xfer(0x60002000u, false, AHB_INCR4, std::vector<uint32_t>(4, 0), rvec, 2), "Backpressured INCR4 read w/ AHB_BUSY");
  for (size_t i = 0; i < 4; ++i) CHECK_EQ(rvec[i], wbp[i], "Backpressured + BUSY INCR4 readback");

  // Early read termination with follow-on NONSEQ
  uint32_t follow_val = 0;
  h.axi.write_word(0x60002080u, false, 0x77778888u);
  CHECK(h.burst_xfer(0x60002000u, false, AHB_INCR8, std::vector<uint32_t>(8, 0), rvec,
                     -1, 2, true, 0x60002080u, &follow_val),
        "Early INCR8 read termination w/ follow NONSEQ");
  CHECK_EQ(rvec.size(), 3u, "Early terminated after 3 beats");
  CHECK_EQ(follow_val, 0x77778888u, "Follow-on NONSEQ returned exact value after drain");

  // Early write termination (pads remaining W beats with WSTRB=0 so memory untouched!)
  h.axi.write_word(0x60002108u, false, 0x9999AAAAu);
  h.axi.write_word(0x6000210Cu, false, 0xBBBBCCCCu);
  CHECK(h.burst_xfer(0x60002100u, true, AHB_INCR4, {0x11, 0x22, 0x33, 0x44}, rvec,
                     -1, 1, true, 0x60002080u, &follow_val),
        "Early INCR4 write termination w/ follow NONSEQ");
  CHECK_EQ(h.axi.read_word(0x60002100u, false), 0x11u, "Beat 0 written");
  CHECK_EQ(h.axi.read_word(0x60002104u, false), 0x22u, "Beat 1 written");
  CHECK_EQ(h.axi.read_word(0x60002108u, false), 0x9999AAAAu, "Beat 2 protected by WSTRB=0 pad");
  CHECK_EQ(h.axi.read_word(0x6000210Cu, false), 0xBBBBCCCCu, "Beat 3 protected by WSTRB=0 pad");
  CHECK_EQ(follow_val, 0x77778888u, "Follow-on NONSEQ after early write pad OK");

  h.axi.aw_stall_cyc = 0; h.axi.w_stall_cyc = 0; h.axi.b_delay_cyc = 0;
  h.axi.ar_stall_cyc = 0; h.axi.r_stall_cyc = 0;

  // 5. SLVERR & DECERR Error Propagation (Single + Burst)
  h.axi.resp_override = 2; // SLVERR
  auto e_sr = h.single_xfer(0x60003000u, false, 0u);
  CHECK(e_sr.hresp && e_sr.hready, "Single read SLVERR -> 2-cycle HRESP=ERROR");
  auto e_sw = h.single_xfer(0x60003000u, true, 0x1234u);
  CHECK(e_sw.hresp && e_sw.hready, "Single write SLVERR -> 2-cycle HRESP=ERROR");

  h.axi.resp_override = 3; // DECERR
  auto e_dr = h.single_xfer(0x60003004u, false, 0u);
  CHECK(e_dr.hresp && e_dr.hready, "Single read DECERR -> 2-cycle HRESP=ERROR");
  auto e_dw = h.single_xfer(0x60003004u, true, 0x5678u);
  CHECK(e_dw.hresp && e_dw.hready, "Single write DECERR -> 2-cycle HRESP=ERROR");
  h.axi.resp_override = 0;

  // Mid-burst read SLVERR at beat 1 of INCR4 + clean recovery
  h.axi.err_r_beat_idx = 1;
  CHECK(!h.burst_xfer(0x60001000u, false, AHB_INCR4, std::vector<uint32_t>(4, 0), rvec),
        "Mid-burst read SLVERR returned AHB5 ERROR");
  h.axi.err_r_beat_idx = -1;
  CHECK_EQ(h.single_xfer(0x60001000u, false, 0u).hrdata, 0xB001u, "Bridge recovered cleanly after read SLVERR");

  // Burst write DECERR -> ERROR at end + recovery
  h.axi.resp_override = 3;
  CHECK(!h.burst_xfer(0x60001000u, true, AHB_INCR4, {1, 2, 3, 4}, rvec),
        "Burst write DECERR returned AHB5 ERROR");
  h.axi.resp_override = 0;
  CHECK_EQ(h.single_xfer(0x60001000u, false, 0u).hrdata, 1u, "Bridge recovered cleanly after write DECERR");
}

// ---------------------------------------------------------------------------
// Test 5: End-to-End Integration (magen_v_icache_2way -> magen_v_ahb5_to_axi4 -> AXI4 RAM)
// ---------------------------------------------------------------------------
void test_icache_plus_axi4_e2e() {
  std::cout << "[test] E2E Integration (magen_v_icache_2way -> magen_v_ahb5_to_axi4 -> AXI4 RAM, ECC_EN="
            << ECC_EN_VAL << ")...\n";

  auto* ic = new Vmagen_v_icache_2way("icache");
  auto* br = new Vmagen_v_ahb5_to_axi4("ahb5_to_axi4");
  Axi4SlaveModel axi;
  axi.ar_stall_cyc = 1;
  axi.r_stall_cyc = 1;

  auto wire_comb = [&]() {
    ic->mem_s2m_i = br->ahb_s2m_o;
    ic->eval();
    for (int i = 0; i < 3; ++i) br->ahb_m2s_i[i] = ic->mem_m2s_o[i];
    br->hsel_i = 1;
    axi.drive_comb(br);
    br->eval();
    // Propagate bridge HREADY/HRDATA back into I-Cache combinational check
    ic->mem_s2m_i = br->ahb_s2m_o;
    ic->eval();
  };

  auto step = [&]() {
    wire_comb();
    const auto snap = Axi4SlaveModel::sample_axi(br);
    ic->clk = 1;
    br->clk = 1;
    ic->eval();
    br->eval();
    axi.on_posedge(snap);
    ic->clk = 0;
    br->clk = 0;
    wire_comb();
  };

  // Reset both
  ic->clk = 0; br->clk = 0;
  ic->rst = 1; br->rst = 1;
  ic->icache_en_i = 1; ic->cacheable_i = 1;
  ic->inv_all_i = 0; ic->inv_va_valid_i = 0; ic->inv_va_i = 0;
  AhbM2S idle;
  pack_ahb_m2s(ic->cpu_m2s_i, idle);
  axi.reset_state();
  step(); step();
  ic->rst = 0; br->rst = 0;
  wire_comb();

  auto e2e_read = [&](uint32_t addr, bool nonsec = false) -> AhbS2M {
    AhbM2S req;
    req.haddr = addr;
    req.htrans = AHB_NONSEQ;
    req.hsize = AHB_SZ_WORD;
    req.hprot = 0x02;
    req.hnonsec = nonsec;
    pack_ahb_m2s(ic->cpu_m2s_i, req);
    wire_comb();
    int cyc = 0;
    while (!unpack_ahb_s2m(ic->cpu_s2m_o).hready) {
      step();
      CHECK(++cyc < 400, "E2E addr phase timeout");
    }
    step();
    pack_ahb_m2s(ic->cpu_m2s_i, idle);
    wire_comb();
    AhbS2M resp = unpack_ahb_s2m(ic->cpu_s2m_o);
    while (!resp.hready) {
      if (resp.hresp) {
        step();
        resp = unpack_ahb_s2m(ic->cpu_s2m_o);
        CHECK(resp.hready && resp.hresp, "E2E 2-cycle ERROR");
        break;
      }
      step();
      CHECK(++cyc < 400, "E2E data phase timeout");
      resp = unpack_ahb_s2m(ic->cpu_s2m_o);
    }
    step();
    return resp;
  };

  // Populate AXI4 RAM lines (Secure + NS)
  axi.fill_line(0x10000000u, false, 0xE2E00000u);
  axi.fill_line(0x10000100u, false, 0xE2E10000u);
  axi.fill_line(0x10000100u, true,  0xE2E20000u);

  // 1. Word-0 INCR8 refill over AXI4
  axi.ar_log.clear();
  CHECK_EQ(e2e_read(0x10000000u, false).hrdata, 0xE2E00000u, "E2E INCR8 critical word 0");
  CHECK_EQ(axi.ar_log.size(), 1u, "E2E INCR8 generated 1 AXI4 AR burst");
  CHECK_EQ(axi.ar_log[0].len, 7u, "E2E INCR8 ARLEN=7");
  CHECK_EQ(axi.ar_log[0].burst, 1u, "E2E INCR8 ARBURST=INCR");
  CHECK_EQ(axi.ar_log[0].prot, 0x05u, "E2E Secure opcode ARPROT=3'b101");

  // Verify subsequent hit generates 0 AXI4 ARs
  axi.ar_log.clear();
  for (uint32_t w = 0; w < 8; ++w) {
    CHECK_EQ(e2e_read(0x10000000u + w * 4u, false).hrdata, 0xE2E00000u + w, "E2E hit word");
  }
  CHECK_EQ(axi.ar_log.size(), 0u, "E2E cached line causes 0 AXI4 reads");

  // 2. Word-5 CWF 2x WRAP4 refill over AXI4 + NS alias isolation
  axi.ar_log.clear();
  CHECK_EQ(e2e_read(0x10000114u, true).hrdata, 0xE2E20005u, "E2E NS CWF critical word 5");
  CHECK_EQ(axi.ar_log.size(), 2u, "E2E CWF generated 2 AXI4 WRAP4 bursts");
  CHECK_EQ(axi.ar_log[0].addr, 0x10000114u, "E2E AXI4 burst 0 starts at critical word 5");
  CHECK_EQ(axi.ar_log[0].burst, 2u, "E2E AXI4 burst 0 is WRAP");
  CHECK_EQ(axi.ar_log[0].len, 3u, "E2E AXI4 burst 0 ARLEN=3");
  CHECK_EQ(axi.ar_log[0].prot, 0x07u, "E2E NS opcode ARPROT=3'b111");

  // Secure alias at same VA must miss and fetch Secure copy
  CHECK_EQ(e2e_read(0x1000010Cu, false).hrdata, 0xE2E10003u, "E2E Secure CWF critical word 3");
  axi.ar_log.clear();
  CHECK_EQ(e2e_read(0x10000100u, true).hrdata, 0xE2E20000u, "E2E NS hits");
  CHECK_EQ(e2e_read(0x10000100u, false).hrdata, 0xE2E10000u, "E2E S hits");
  CHECK_EQ(axi.ar_log.size(), 0u, "E2E S and NS coexist in cache");

  // 3. AXI4 SLVERR propagation through bypass -> I-Cache -> CPU
  ic->icache_en_i = 0;
  axi.resp_override = 2; // SLVERR
  auto e2e_err = e2e_read(0x10000400u, false);
  CHECK(e2e_err.hresp && e2e_err.hready, "E2E AXI4 SLVERR propagated through I-Cache");
  axi.resp_override = 0;
  ic->icache_en_i = 1;

  delete br;
  delete ic;
}

}  // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);

  test_icache_core_and_cwf();
  test_icache_tz_maint_bypass_err();
  test_icache_ecc_and_fi();
  test_ahb5_to_axi4();
  test_icache_plus_axi4_e2e();

  if (g_failures != 0) {
    std::cerr << "test_icache_axi4 (ECC_EN=" << ECC_EN_VAL << ") FAILED with "
              << g_failures << " error(s) out of " << g_checks << " checks\n";
    return EXIT_FAILURE;
  }

  std::cout << "test_icache_axi4 (ECC_EN=" << ECC_EN_VAL << ") PASSED: "
            << g_checks << " checks OK (CWF INCR8/WRAP4, 2-way PLRU, S/NS isolation, "
            << "inv_all/inv_va, bypass, FSM FI"
            << (ECC_EN_VAL ? ", SECDED SBE/DBE" : "")
            << ", AHB5->AXI4 bursts/subword/backpressure/errors, E2E)\n";
  return EXIT_SUCCESS;
}
