// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Verilator C++ SoC smoke testbench for mgv_soc_top (Magen V RV32IMFC).
// Supports both CLIC (RV_IRQ_CTRL=0) and PLIC (RV_IRQ_CTRL=1) builds.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <elf.h>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "Vmgv_soc_top.h"
#include "svdpi.h"
#include "verilated.h"

extern "C" {
void sram_preload_word(unsigned int word_addr, unsigned int data_word);
unsigned int sram_read_word(unsigned int word_addr);
}

namespace {

constexpr uint32_t kCodeBase = 0x00000000u;
constexpr uint32_t kDataBase = 0x20000000u;
constexpr uint32_t kMemBytes = 128u * 1024u;
constexpr uint32_t kSentinelAddr = 0x20007FF0u;
constexpr uint32_t kPassSentinel = 0x600D0000u;

constexpr uint8_t kIrIdcode = 0x01u;
constexpr uint8_t kIrDtmcs = 0x10u;
constexpr uint8_t kIrDmi = 0x11u;

constexpr uint8_t kDmiData0 = 0x04u;
constexpr uint8_t kDmiDmcontrol = 0x10u;
constexpr uint8_t kDmiDmstatus = 0x11u;
constexpr uint8_t kDmiAbstractcs = 0x16u;
constexpr uint8_t kDmiCommand = 0x17u;
constexpr uint8_t kDmiSbcs = 0x38u;
constexpr uint8_t kDmiSbaddress0 = 0x39u;
constexpr uint8_t kDmiSbdata0 = 0x3Cu;

#ifndef EM_RISCV
#define EM_RISCV 243
#endif

static int g_checks = 0;
static int g_fails = 0;

static void check(bool cond, const char* msg) {
  ++g_checks;
  if (!cond) {
    ++g_fails;
    std::fprintf(stderr, "[FAIL] %s\n", msg);
  }
}

static bool load_rv32_elf_into_sram(const std::string& path) {
  std::ifstream ifs(path, std::ios::binary | std::ios::ate);
  if (!ifs) {
    std::fprintf(stderr, "Failed to open ELF: %s\n", path.c_str());
    return false;
  }
  const std::streamsize sz = ifs.tellg();
  if (sz < static_cast<std::streamsize>(sizeof(Elf32_Ehdr))) {
    return false;
  }
  ifs.seekg(0, std::ios::beg);
  std::vector<uint8_t> raw(static_cast<size_t>(sz));
  if (!ifs.read(reinterpret_cast<char*>(raw.data()), sz)) {
    return false;
  }

  Elf32_Ehdr eh{};
  std::memcpy(&eh, raw.data(), sizeof(eh));
  if (eh.e_ident[EI_MAG0] != ELFMAG0 || eh.e_ident[EI_MAG1] != ELFMAG1 ||
      eh.e_ident[EI_MAG2] != ELFMAG2 || eh.e_ident[EI_MAG3] != ELFMAG3) {
    std::fprintf(stderr, "Bad ELF magic: %s\n", path.c_str());
    return false;
  }
  if (eh.e_ident[EI_CLASS] != ELFCLASS32 || eh.e_machine != EM_RISCV) {
    std::fprintf(stderr, "Expected RV32 ELF: %s\n", path.c_str());
    return false;
  }

  svScope code_scope = svGetScopeFromName("TOP.mgv_soc_top.u_soc.u_code_sram");
  svScope data_scope = svGetScopeFromName("TOP.mgv_soc_top.u_soc.u_data_sram");
  if (!code_scope || !data_scope) {
    std::fprintf(stderr, "Missing DPI SRAM scopes!\n");
    return false;
  }

  std::vector<uint32_t> code_words(kMemBytes / 4u, 0u);
  std::vector<uint32_t> data_words(kMemBytes / 4u, 0u);

  for (uint16_t i = 0; i < eh.e_phnum; ++i) {
    Elf32_Phdr ph{};
    const size_t off = static_cast<size_t>(eh.e_phoff) + static_cast<size_t>(i) * eh.e_phentsize;
    std::memcpy(&ph, raw.data() + off, sizeof(ph));
    if (ph.p_type != PT_LOAD || ph.p_filesz == 0) {
      continue;
    }
    for (uint32_t b = 0; b < ph.p_filesz; ++b) {
      const uint32_t addr = ph.p_paddr + b;
      const uint8_t val = raw[ph.p_offset + b];
      if (addr >= kCodeBase && addr < kCodeBase + kMemBytes) {
        const uint32_t d = addr - kCodeBase;
        code_words[d >> 2] |= static_cast<uint32_t>(val) << ((d & 3u) * 8u);
      } else if (addr >= kDataBase && addr < kDataBase + kMemBytes) {
        const uint32_t d = addr - kDataBase;
        data_words[d >> 2] |= static_cast<uint32_t>(val) << ((d & 3u) * 8u);
      }
    }
  }

  svSetScope(code_scope);
  for (uint32_t i = 0; i < code_words.size(); ++i) {
    if (code_words[i] != 0u) {
      sram_preload_word(i, code_words[i]);
    }
  }
  svSetScope(data_scope);
  for (uint32_t i = 0; i < data_words.size(); ++i) {
    sram_preload_word(i, data_words[i]);
  }
  return true;
}

static uint32_t read_data_word(uint32_t addr) {
  svScope data_scope = svGetScopeFromName("TOP.mgv_soc_top.u_soc.u_data_sram");
  svSetScope(data_scope);
  return sram_read_word((addr - kDataBase) >> 2);
}

struct SocBench {
  Vmgv_soc_top dut;
  uint64_t cycles = 0;
  std::string uart_out;

  SocBench() {
    dut.clk = 0;
    dut.rst = 1;
    dut.uart0_rx = 1;
    dut.gpio_in = 0;
    dut.jtag_tck = 0;
    dut.jtag_tms = 1;
    dut.jtag_tdi = 0;
    dut.jtag_trst_n = 1;
  }

  void tick() {
    dut.clk = 0;
    dut.eval();
    dut.clk = 1;
    dut.eval();
    ++cycles;
#ifdef SIM_TRACE
    if (dut.uart0_char_valid_o) {
      uart_out.push_back(static_cast<char>(dut.uart0_char_o));
    }
#endif
  }

  void tick_n(int n) {
    for (int i = 0; i < n; ++i) {
      tick();
    }
  }

  void reset(int n = 10) {
    dut.rst = 1;
    tick_n(n);
    dut.rst = 0;
    tick_n(2);
  }

  int jtag_step(int tms, int tdi) {
    dut.jtag_tms = tms ? 1 : 0;
    dut.jtag_tdi = tdi ? 1 : 0;
    dut.jtag_tck = 0;
    tick_n(4);
    dut.jtag_tck = 1;
    tick_n(4);
    const int tdo = dut.jtag_tdo ? 1 : 0;
    dut.jtag_tck = 0;
    tick_n(4);
    return tdo;
  }

  void jtag_reset() {
    for (int i = 0; i < 6; ++i) {
      jtag_step(1, 0);
    }
    jtag_step(0, 0);
  }

  uint64_t jtag_shift_ir(uint8_t ir, int nbits = 5) {
    jtag_step(1, 0);
    jtag_step(1, 0);
    jtag_step(0, 0);
    jtag_step(0, 0);
    uint64_t out = 0;
    for (int i = 0; i < nbits; ++i) {
      const int last = (i == nbits - 1) ? 1 : 0;
      const int bit = jtag_step(last, (ir >> i) & 1);
      out |= (static_cast<uint64_t>(bit) << i);
    }
    jtag_step(1, 0);
    jtag_step(0, 0);
    return out;
  }

  uint64_t jtag_shift_dr(uint64_t val, int nbits) {
    jtag_step(1, 0);
    jtag_step(0, 0);
    jtag_step(0, 0);
    uint64_t out = 0;
    for (int i = 0; i < nbits; ++i) {
      const int last = (i == nbits - 1) ? 1 : 0;
      const int bit = jtag_step(last, static_cast<int>((val >> i) & 1ULL));
      out |= (static_cast<uint64_t>(bit) << i);
    }
    jtag_step(1, 0);
    jtag_step(0, 0);
    return out;
  }

  uint64_t dmi_op(uint8_t op, uint8_t addr, uint32_t data) {
    const uint64_t req = (static_cast<uint64_t>(addr & 0x7Fu) << 34) |
                         (static_cast<uint64_t>(data) << 2) |
                         static_cast<uint64_t>(op & 0x3u);
    jtag_shift_ir(kIrDmi);
    jtag_shift_dr(req, 41);
    tick_n(32);
    return jtag_shift_dr(0ULL, 41);
  }

  void dmi_write(uint8_t addr, uint32_t data) {
    (void)dmi_op(2u, addr, data);
  }

  uint32_t dmi_read(uint8_t addr) {
    const uint64_t r = dmi_op(1u, addr, 0u);
    return static_cast<uint32_t>((r >> 2) & 0xFFFFFFFFULL);
  }
};

static void test_jtag_dm_and_sba(SocBench& tb) {
  tb.jtag_reset();

  tb.jtag_shift_ir(kIrIdcode);
  const uint32_t idcode = static_cast<uint32_t>(tb.jtag_shift_dr(0, 32));
  check(idcode == 0x10000001u, "JTAG IDCODE == 0x10000001");

  tb.jtag_shift_ir(kIrDtmcs);
  const uint32_t dtmcs = static_cast<uint32_t>(tb.jtag_shift_dr(0, 32));
  check(((dtmcs & 0xFu) == 1u) && (((dtmcs >> 4) & 0x3Fu) == 7u), "DTMCS version=1 abits=7");

  tb.dmi_write(kDmiDmcontrol, 0x80000001u);
  tb.tick_n(40);
  uint32_t dmstatus = 0u;
  for (int tries = 0; tries < 20; ++tries) {
    dmstatus = tb.dmi_read(kDmiDmstatus);
    if ((dmstatus & (1u << 8)) != 0u) {
      break;
    }
    tb.tick_n(20);
  }
  check((dmstatus & (1u << 8)) != 0u, "DM allhalted/anyhalted asserted");

  const uint32_t cmd_rd_sp = (2u << 20) | (1u << 17) | 0x1002u;
  tb.dmi_write(kDmiCommand, cmd_rd_sp);
  tb.tick_n(20);
  const uint32_t abs_cs = tb.dmi_read(kDmiAbstractcs);
  check(((abs_cs >> 8) & 0x7u) == 0u, "Abstract cmd GPR read cmderr==0");
  const uint32_t sp_val = tb.dmi_read(kDmiData0);
  check(sp_val >= 0x20000000u && sp_val <= 0x20008000u, "DM read x2(sp) in data SRAM");

  const uint32_t sba_addr = 0x20007FE8u;
  const uint32_t sba_pat = 0xCAFEBABEu;
  tb.dmi_write(kDmiSbcs, (2u << 17));
  tb.dmi_write(kDmiSbaddress0, sba_addr);
  tb.dmi_write(kDmiSbdata0, sba_pat);
  tb.tick_n(32);
  check(read_data_word(sba_addr) == sba_pat, "DM SBA write landed in Data SRAM");

  tb.dmi_write(kDmiSbcs, (2u << 17) | (1u << 20));
  tb.dmi_write(kDmiSbaddress0, sba_addr);
  tb.tick_n(32);
  const uint32_t sba_rd = tb.dmi_read(kDmiSbdata0);
  check(sba_rd == sba_pat, "DM SBA readback matches written pattern");

  tb.dmi_write(kDmiDmcontrol, 0x40000001u);
  tb.tick_n(40);
  dmstatus = tb.dmi_read(kDmiDmstatus);
  check((dmstatus & (1u << 10)) != 0u, "DM allrunning/anyrunning after resume");

  std::printf("[INFO] JTAG IDCODE=0x%08X DTMCS=0x%08X sp=0x%08X sba_rd=0x%08X\n",
              idcode, dtmcs, sp_val, sba_rd);
}

static void test_iopmp_sba(SocBench& tb) {
  tb.jtag_reset();
  tb.dmi_write(kDmiDmcontrol, 0x80000001u); // activate DM & halt hart
  tb.tick_n(40);
  for (int tries = 0; tries < 20; ++tries) {
    if ((tb.dmi_read(kDmiDmstatus) & (1u << 8)) != 0u) {
      break;
    }
    tb.tick_n(20);
  }

  auto sba_write = [&](uint32_t addr, uint32_t val) {
    tb.dmi_write(kDmiSbcs, (2u << 17) | (7u << 12)); // clear sberror, 32-bit
    tb.dmi_write(kDmiSbaddress0, addr);
    tb.dmi_write(kDmiSbdata0, val);
    tb.tick_n(40);
  };
  auto sba_sberror = [&]() -> uint32_t {
    return (tb.dmi_read(kDmiSbcs) >> 12) & 0x7u;
  };

  // Seed Trusted WID-0 block and unmapped-in-IOPMP sentinel
  const uint32_t wid1_addr = 0x20004000u; // WMP block 16 -> delegated to WID 1
  const uint32_t wid0_addr = 0x20004400u; // WMP block 17 -> Trusted WID 0 only
  const uint32_t out_addr  = 0x20005000u; // Outside IOPMP Entry 0
  const uint32_t wid0_orig = read_data_word(wid0_addr);
  const uint32_t out_orig  = read_data_word(out_addr);

  // Configure IOPMP v1.0 while enable_q==0 (rv_dm drives hnonsec=0 -> WID-0 APB ok)
  constexpr uint32_t IOPMP = 0x40090000u;
  // MD0 = entries [0, 1)
  sba_write(IOPMP + 0x0800u, 1u);
  check(sba_sberror() == 0u, "IOPMP SBA MDCFG(0) write ok");
  // Entry 0: NAPOT 2 KB covering 0x2000_4000..0x2000_47FF, R/W (cfg=0x1B)
  sba_write(IOPMP + 0x2000u, (0x20004000u >> 2) | 0xFFu);
  sba_write(IOPMP + 0x2008u, 0x1Bu);
  // SRCMD_EN(2): RRID=2 (AHB_MSTR_SBA), wid=1 (bit 31 -> tags hnonsec=1), MD0=1 (bit 1)
  sba_write(IOPMP + 0x1040u, 0x80000002u);
  // ERR_CFG: IE=1 (bit 1), RS=0 (AHB5 ERROR)
  sba_write(IOPMP + 0x0060u, 0x00000002u);
  // HWCFG0: W1SS enable=1 (bit 31)
  sba_write(IOPMP + 0x0008u, 0x80000000u);
  check(sba_sberror() == 0u, "IOPMP SBA enable write ok");

  // 1) Allowed by IOPMP Entry 0 AND tagged WID 1 into WID-1 WMP block -> succeeds
  sba_write(wid1_addr, 0x5A17BEEFu);
  check(sba_sberror() == 0u, "IOPMP SBA allowed WID-1 addr sberror==0");
  check(read_data_word(wid1_addr) == 0x5A17BEEFu, "IOPMP SBA allowed write landed");

  // 2) Allowed by IOPMP Entry 0 BUT tagged WID 1 into Trusted WID-0 WMP block -> ERROR
  sba_write(wid0_addr, 0xBAD0C0DEu);
  check(sba_sberror() != 0u, "IOPMP WID-1 tag blocked by Data WMP (sberror!=0)");
  check(read_data_word(wid0_addr) == wid0_orig, "Trusted WID-0 SRAM untouched by SBA");

  // 3) Outside IOPMP Entry 0 -> denied by IOPMP (etype=5, sberror!=0)
  sba_write(out_addr, 0xDEAD9999u);
  check(sba_sberror() != 0u, "IOPMP SBA out-of-range blocked (sberror!=0)");
  check(read_data_word(out_addr) == out_orig, "Out-of-range SRAM untouched by SBA");

  // 4) IOPMP APB config window itself rejected for SBA (not in MD0 + WID 1)
  sba_write(IOPMP + 0x0008u, 0u);
  check(sba_sberror() != 0u, "IOPMP SBA cannot touch IOPMP APB once enabled");

  std::printf("[INFO] IOPMP SBA end-to-end checks completed\n");
}

}  // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  const std::string elf_path = (argc > 1) ? argv[1] : "../../sw/rv_tests/rv_smoke_clic.elf";
  const std::string mode = (argc > 2) ? argv[2] : "";
  const bool run_dbg = (mode != "--no-dbg") && (mode != "--test-iopmp");
  const bool run_iopmp = (mode == "--test-iopmp");

  SocBench tb;
  tb.dut.eval();
  if (!load_rv32_elf_into_sram(elf_path)) {
    return 1;
  }

  tb.reset(12);

  uint32_t sentinel = 0u;
  constexpr uint64_t kMaxCycles = 60000ULL;
  while (tb.cycles < kMaxCycles) {
    tb.tick();
    if ((tb.cycles & 0x3Fu) == 0u) {
      sentinel = read_data_word(kSentinelAddr);
      if (sentinel != 0u) {
        tb.tick_n(40);
        break;
      }
    }
  }

  const uint32_t detail = read_data_word(kSentinelAddr + 4u);
  std::printf("[INFO] ELF=%s cycles=%llu sentinel=0x%08X detail=0x%08X uart=\"%s\"\n",
              elf_path.c_str(),
              static_cast<unsigned long long>(tb.cycles),
              sentinel,
              detail,
              tb.uart_out.c_str());

  check(sentinel == kPassSentinel, "Sentinel == 0x600D0000");
  if (!run_dbg && !run_iopmp) {
    check(detail != 0u, "All firmware checks passed");
  } else {
    check((detail & 0x7u) == 0x7u, "All firmware checks (ALU/M, SRAM, IRQs) passed");
  }
#ifdef SIM_TRACE
  check(tb.uart_out.find("PASS") != std::string::npos, "UART0 printed PASS");
#endif
  check(tb.dut.fi_lockstep_err_o == 0, "fi_lockstep_err_o == 0");
  check(tb.dut.fi_ecc_dbe_o == 0, "fi_ecc_dbe_o == 0");
  check(tb.dut.fi_fsm_err_o == 0, "fi_fsm_err_o == 0");
  check(tb.dut.security_fault_o == 0, "security_fault_o == 0");

  if (run_dbg) {
    test_jtag_dm_and_sba(tb);
  }
  if (run_iopmp) {
    test_iopmp_sba(tb);
  }

  std::printf("test_mgv_soc: %d checks, %d fails\n", g_checks, g_fails);
  return (g_fails == 0) ? 0 : 1;
}
