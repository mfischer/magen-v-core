// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Verilator SoC simulation testbench for Magen V (mgv_soc_top) and
// Magen V Lite (mgvl_soc_top).

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#ifdef TB_RV_FULL
#include "Vmgv_soc_top.h"
#ifdef RVFI
#include "Vmgv_soc_top___024root.h"
#endif
using Vsoc_top = Vmgv_soc_top;
static constexpr const char* kSocTopScope = "TOP.mgv_soc_top.";
static constexpr uint32_t kDefaultSentinelAddr = 0x20007FF0u;
#else
#include "Vmgvl_soc_top.h"
#ifdef RVFI
#include "Vmgvl_soc_top___024root.h"
#endif
using Vsoc_top = Vmgvl_soc_top;
static constexpr const char* kSocTopScope = "TOP.mgvl_soc_top.";
static constexpr uint32_t kDefaultSentinelAddr = 0x20007FF0u;
#endif

#include "svdpi.h"
#include "verilated.h"
#if VM_COVERAGE
#include "verilated_cov.h"
#endif
#if VM_TRACE
#include "verilated_vcd_c.h"
#endif

#include "elf_loader.hpp"

namespace {

struct SimConfig {
    std::string elf_path;
    std::string ihex_path;
    std::string trace_path;
    std::string vcd_path;
    std::string cov_path;
    uint64_t max_cycles = 10000;
    uint64_t max_insns = 0;
    uint64_t reset_cycles = 8;
    uint32_t code_kb = 128;
    uint32_t data_kb = 128;
    bool has_sentinel = false;
    uint32_t sentinel_addr = kDefaultSentinelAddr;
    bool quiet_uart = false;
    bool allow_fault = false;
};

#ifdef RVFI
struct RvfiTraceDecoded {
    bool valid = false;
    uint64_t order = 0;
    uint32_t insn = 0;
    uint32_t insn_len = 4;
    bool trap = false;
    bool halt = false;
    bool intr = false;
    uint32_t mode = 0;
    uint32_t ixl = 0;
    uint32_t rs1_addr = 0;
    uint32_t rs2_addr = 0;
    uint32_t rs1_rdata = 0;
    uint32_t rs2_rdata = 0;
    uint32_t rd_addr = 0;
    uint32_t rd_wdata = 0;
    uint32_t pc_rdata = 0;
    uint32_t pc_wdata = 0;
    uint32_t mem_addr = 0;
    uint32_t mem_rmask = 0;
    uint32_t mem_wmask = 0;
    uint32_t mem_rdata = 0;
    uint32_t mem_wdata = 0;
};

inline uint32_t rvfi_extract_bits_32(const uint32_t* w, int lsb, int width) {
    const int wi = lsb / 32;
    const int bi = lsb % 32;
    uint64_t v = w[wi];
    if (bi + width > 32) {
        v |= static_cast<uint64_t>(w[wi + 1]) << 32;
    }
    const uint32_t mask = (width == 32) ? 0xFFFFFFFFu : ((1u << width) - 1u);
    return static_cast<uint32_t>((v >> bi) & mask);
}

// Decode rv_isa_pkg::rvfi_t (383 bits -> VlWide<12>).
template <typename WideT>
RvfiTraceDecoded decode_rvfi_trace(const WideT& raw) {
    static_assert(sizeof(raw) >= 12 * sizeof(uint32_t),
                  "rvfi_t expected to be 12 32-bit words (383 bits)");
    const uint32_t* w = reinterpret_cast<const uint32_t*>(&raw);
    RvfiTraceDecoded t;
    t.mem_wdata = rvfi_extract_bits_32(w, 0, 32);
    t.mem_rdata = rvfi_extract_bits_32(w, 32, 32);
    t.mem_wmask = rvfi_extract_bits_32(w, 64, 4);
    t.mem_rmask = rvfi_extract_bits_32(w, 68, 4);
    t.mem_addr  = rvfi_extract_bits_32(w, 72, 32);
    t.pc_wdata  = rvfi_extract_bits_32(w, 104, 32);
    t.pc_rdata  = rvfi_extract_bits_32(w, 136, 32);
    t.rd_wdata  = rvfi_extract_bits_32(w, 168, 32);
    t.rd_addr   = rvfi_extract_bits_32(w, 200, 5);
    t.rs2_rdata = rvfi_extract_bits_32(w, 205, 32);
    t.rs1_rdata = rvfi_extract_bits_32(w, 237, 32);
    t.rs2_addr  = rvfi_extract_bits_32(w, 269, 5);
    t.rs1_addr  = rvfi_extract_bits_32(w, 274, 5);
    t.ixl       = rvfi_extract_bits_32(w, 279, 2);
    t.mode      = rvfi_extract_bits_32(w, 281, 2);
    t.intr      = rvfi_extract_bits_32(w, 283, 1) != 0;
    t.halt      = rvfi_extract_bits_32(w, 284, 1) != 0;
    t.trap      = rvfi_extract_bits_32(w, 285, 1) != 0;
    const uint32_t raw_insn = rvfi_extract_bits_32(w, 286, 32);
    const uint32_t ol = rvfi_extract_bits_32(w, 318, 32);
    const uint32_t oh = rvfi_extract_bits_32(w, 350, 32);
    t.order = (static_cast<uint64_t>(oh) << 32) | ol;
    t.valid = rvfi_extract_bits_32(w, 382, 1) != 0;
    t.insn_len = ((raw_insn & 0x3u) != 0x3u) ? 2u : 4u;
    t.insn = (t.insn_len == 2u) ? (raw_insn & 0xFFFFu) : raw_insn;
    return t;
}

void write_rvfi_jsonl(std::ofstream& ofs, uint64_t seq, uint64_t cycle, const RvfiTraceDecoded& t) {
    char buf[768];
    const bool mem_valid = (t.mem_rmask != 0u) || (t.mem_wmask != 0u);
    const bool mem_we = (t.mem_wmask != 0u);
    const char* insn_fmt = (t.insn_len == 2u) ? "\"0x%04x\"" : "\"0x%08x\"";
    int n = std::snprintf(
        buf, sizeof(buf),
        "{\"seq\":%llu,\"order\":%llu,\"cycle\":%llu,\"pc\":\"0x%08x\",\"insn\":",
        static_cast<unsigned long long>(seq),
        static_cast<unsigned long long>(t.order),
        static_cast<unsigned long long>(cycle),
        t.pc_rdata);
    ofs.write(buf, n);

    n = std::snprintf(buf, sizeof(buf), insn_fmt, t.insn);
    ofs.write(buf, n);

    n = std::snprintf(
        buf, sizeof(buf),
        ",\"insn_len\":%u,\"mode\":%u,\"trap\":%s,\"halt\":%s,\"intr\":%s"
        ",\"pc_wdata\":\"0x%08x\""
        ",\"rs1_addr\":%u,\"rs1_rdata\":\"0x%08x\""
        ",\"rs2_addr\":%u,\"rs2_rdata\":\"0x%08x\""
        ",\"rd_wen\":%s,\"rd_addr\":%u,\"rd_wdata\":\"0x%08x\""
        ",\"mem_valid\":%s,\"mem_we\":%s,\"mem_addr\":\"0x%08x\""
        ",\"mem_rmask\":%u,\"mem_wmask\":%u"
        ",\"mem_rdata\":\"0x%08x\",\"mem_wdata\":\"0x%08x\"}\n",
        t.insn_len,
        t.mode,
        t.trap ? "true" : "false",
        t.halt ? "true" : "false",
        t.intr ? "true" : "false",
        t.pc_wdata,
        t.rs1_addr,
        t.rs1_rdata,
        t.rs2_addr,
        t.rs2_rdata,
        (t.rd_addr != 0u) ? "true" : "false",
        t.rd_addr,
        t.rd_wdata,
        mem_valid ? "true" : "false",
        mem_we ? "true" : "false",
        t.mem_addr,
        t.mem_rmask,
        t.mem_wmask,
        t.mem_rdata,
        t.mem_wdata);
    ofs.write(buf, n);
}
#endif // RVFI

svScope find_sram_scope(const char* inst_name) {
    const std::vector<std::string> candidates = {
        std::string(kSocTopScope) + inst_name,
        std::string(kSocTopScope) + inst_name + ".gen_no_ecc",
        std::string(kSocTopScope) + inst_name + ".gen_ecc",
        std::string(kSocTopScope) + "u_soc." + inst_name,
        std::string(kSocTopScope) + "u_soc." + inst_name + ".gen_no_ecc",
        std::string(kSocTopScope) + "u_soc." + inst_name + ".gen_ecc",
        std::string("TOP.") + inst_name,
        std::string("TOP.") + inst_name + ".gen_no_ecc",
        std::string("TOP.") + inst_name + ".gen_ecc",
        std::string("TOP.u_soc.") + inst_name,
        std::string("TOP.u_soc.") + inst_name + ".gen_no_ecc",
        std::string("TOP.u_soc.") + inst_name + ".gen_ecc",
    };
    for (const auto& name : candidates) {
        svScope sc = svGetScopeFromName(name.c_str());
        if (sc != nullptr) {
            return sc;
        }
    }
    return nullptr;
}

bool preload_sram_region(const magen_v::ElfImage& img,
                         const char* inst_name,
                         uint32_t base_addr,
                         uint32_t size_kb,
                         uint32_t alias_mask,
                         bool zero_bss) {
    svScope sc = find_sram_scope(inst_name);
    if (sc == nullptr) {
        return false;
    }
    const size_t word_count = (static_cast<size_t>(size_kb) * 1024u) / 4u;
    std::vector<uint32_t> words(word_count, 0u);
    const size_t bytes_written =
        img.populate_word_array(base_addr, words.data(), word_count, alias_mask, zero_bss);

    svSetScope(sc);
    for (size_t i = 0; i < word_count; ++i) {
        if (words[i] != 0u || zero_bss) {
            Vsoc_top::sram_preload_word(static_cast<unsigned int>(i), words[i]);
        }
    }

    std::cerr << "[tb_soc] preloaded " << bytes_written << " bytes into "
              << inst_name << " (base=0x" << std::hex << base_addr << std::dec
              << ", size=" << size_kb << " KB)\n";
    return true;
}

void print_usage(const char* prog) {
    std::cerr << "Usage: " << prog << " [options]\n"
              << "  --elf <path>           ELF binary to preload into SRAM\n"
              << "  --ihex <path>          Intel HEX binary to preload into SRAM\n"
              << "  --trace <path>         Write RVFI JSONL log (requires RVFI + SIM_TRACE)\n"
              << "  --vcd <path>           Write VCD waveform (requires VM_TRACE)\n"
              << "  --cov <path>           Write coverage .dat file (requires VM_COVERAGE)\n"
              << "  --max-cycles <N>       Maximum simulation cycles (default: 10000)\n"
              << "  --max-insns <N>        Stop after N retired instructions (0=unlimited)\n"
              << "  --reset-cycles <N>     Cycles to assert active-high rst (default: 8)\n"
              << "  --code-kb <N>          Code SRAM size in KB (default: 128)\n"
              << "  --data-kb <N>          Data SRAM size in KB (default: 128)\n"
              << "  --sentinel-addr <hex>  Stop on store to address (default: 0x"
              << std::hex << kDefaultSentinelAddr << std::dec << ")\n"
              << "  --quiet-uart           Suppress UART character echo to stdout\n"
              << "  --allow-fault          Do not abort on security/FI fault outputs\n";
}

bool parse_args(int argc, char** argv, SimConfig& cfg) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto need_val = [&](const char* opt) -> const char* {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for " << opt << "\n";
                return nullptr;
            }
            return argv[++i];
        };
        if (arg == "--elf") {
            const char* v = need_val("--elf");
            if (!v) return false;
            cfg.elf_path = v;
        } else if (arg == "--ihex") {
            const char* v = need_val("--ihex");
            if (!v) return false;
            cfg.ihex_path = v;
        } else if (arg == "--trace" || arg == "--jsonl") {
            const char* v = need_val(arg.c_str());
            if (!v) return false;
            cfg.trace_path = v;
        } else if (arg == "--vcd") {
            const char* v = need_val("--vcd");
            if (!v) return false;
            cfg.vcd_path = v;
        } else if (arg == "--cov") {
            const char* v = need_val("--cov");
            if (!v) return false;
            cfg.cov_path = v;
        } else if (arg == "--max-cycles") {
            const char* v = need_val("--max-cycles");
            if (!v) return false;
            cfg.max_cycles = std::strtoull(v, nullptr, 0);
        } else if (arg == "--max-insns") {
            const char* v = need_val("--max-insns");
            if (!v) return false;
            cfg.max_insns = std::strtoull(v, nullptr, 0);
        } else if (arg == "--reset-cycles") {
            const char* v = need_val("--reset-cycles");
            if (!v) return false;
            cfg.reset_cycles = std::strtoull(v, nullptr, 0);
        } else if (arg == "--code-kb") {
            const char* v = need_val("--code-kb");
            if (!v) return false;
            cfg.code_kb = static_cast<uint32_t>(std::strtoul(v, nullptr, 0));
        } else if (arg == "--data-kb") {
            const char* v = need_val("--data-kb");
            if (!v) return false;
            cfg.data_kb = static_cast<uint32_t>(std::strtoul(v, nullptr, 0));
        } else if (arg == "--sentinel-addr") {
            const char* v = need_val("--sentinel-addr");
            if (!v) return false;
            cfg.has_sentinel = true;
            cfg.sentinel_addr = static_cast<uint32_t>(std::strtoul(v, nullptr, 0));
        } else if (arg == "--quiet-uart") {
            cfg.quiet_uart = true;
        } else if (arg == "--allow-fault") {
            cfg.allow_fault = true;
        } else if (arg == "-h" || arg == "--help") {
            print_usage(argv[0]);
            std::exit(0);
        } else if (arg.rfind("+verilator+", 0) == 0) {
            // Handled by Verilated::commandArgs / VerilatedContext::commandArgs
        } else {
            std::cerr << "Unknown option: " << arg << "\n";
            return false;
        }
    }
    return true;
}

} // namespace

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    SimConfig cfg;
    if (!parse_args(argc, argv, cfg)) {
        print_usage(argv[0]);
        return 2;
    }

    auto ctx = std::make_unique<VerilatedContext>();
    ctx->commandArgs(argc, argv);
    auto top = std::make_unique<Vsoc_top>(ctx.get());
#if VM_COVERAGE
    struct CoverageGuard {
        VerilatedContext* ctx;
        std::string path;
        ~CoverageGuard() {
            if (ctx != nullptr) {
                const std::string out = path.empty() ? ctx->coverageFilename() : path;
                if (!out.empty()) {
                    ctx->coveragep()->write(out.c_str());
                }
            }
        }
    } cov_guard{ctx.get(), cfg.cov_path};
#else
    if (!cfg.cov_path.empty()) {
        std::cerr << "[tb_soc] warning: --cov requested but binary built without -DVM_COVERAGE\n";
    }
#endif

#if VM_TRACE
    VerilatedVcdC* tfp = nullptr;
    if (!cfg.vcd_path.empty()) {
        ctx->traceEverOn(true);
        tfp = new VerilatedVcdC;
        top->trace(tfp, 99);
        tfp->open(cfg.vcd_path.c_str());
    }
#endif

    // Initialize primary inputs (active-high synchronous reset asserted)
    top->clk = 0;
    top->rst = 1;
    top->uart0_rx = 1;
    top->gpio_in = 0;
    top->jtag_tck = 0;
    top->jtag_tms = 1;
    top->jtag_tdi = 0;
    top->jtag_trst_n = 1;
    top->eval();

    if (!cfg.elf_path.empty() || !cfg.ihex_path.empty()) {
        try {
            if (!cfg.elf_path.empty() && !cfg.ihex_path.empty()) {
                throw std::runtime_error("--elf and --ihex are mutually exclusive");
            }
            const bool is_ihex = !cfg.ihex_path.empty();
            magen_v::ElfImage img = is_ihex ? magen_v::load_ihex(cfg.ihex_path)
                                          : magen_v::load_elf(cfg.elf_path);
            std::cerr << "[tb_soc] loaded " << (is_ihex ? "IHEX" : "ELF")
                      << ": entry=0x" << std::hex << img.entry
                      << " segments=" << std::dec << img.segments.size() << "\n";

            // Preload RV32 Code SRAM (0x0000_0000) and Data SRAM (0x2000_0000)
            if (!preload_sram_region(img, "u_code_sram", 0x00000000u, cfg.code_kb, 0xFFFFFFFFu, is_ihex)) {
                std::cerr << "[tb_soc] warning: u_code_sram DPI scope not found; skipping code preload\n";
            }
            preload_sram_region(img, "u_data_sram", 0x20000000u, cfg.data_kb, 0xFFFFFFFFu, true);
        } catch (const std::exception& ex) {
            std::cerr << "[tb_soc] image load error: " << ex.what() << "\n";
#if VM_TRACE
            if (tfp) { tfp->close(); delete tfp; }
#endif
            return 2;
        }
    }

    std::ofstream trace_ofs;
    if (!cfg.trace_path.empty()) {
#if defined(SIM_TRACE) && defined(RVFI)
        trace_ofs.open(cfg.trace_path);
        if (!trace_ofs) {
            std::cerr << "[tb_soc] failed to open trace output: " << cfg.trace_path << "\n";
#if VM_TRACE
            if (tfp) { tfp->close(); delete tfp; }
#endif
            return 2;
        }
#else
        std::cerr << "[tb_soc] warning: --trace requested but binary built without -DSIM_TRACE -DRVFI\n";
#endif
    }

    uint64_t sim_time = 0;
    auto tick = [&]() {
        top->clk = 1;
        top->eval();
#if VM_TRACE
        if (tfp) tfp->dump(sim_time++);
#endif
        top->clk = 0;
        top->eval();
#if VM_TRACE
        if (tfp) tfp->dump(sim_time++);
#endif
    };

    uint64_t cycle = 0;
    uint64_t retired = 0;
    bool sentinel_hit = false;
    uint32_t sentinel_val = 0;
    bool stop_requested = false;
    int exit_code = 0;

    auto step_cycle = [&](bool rst_pin) {
        if (cfg.max_cycles > 0 && cycle >= cfg.max_cycles) {
            stop_requested = true;
            return;
        }
        top->rst = rst_pin ? 1 : 0;
        tick();
        if (top->rst == 0) {
            if (!cfg.allow_fault &&
                (top->security_fault_o || top->fi_lockstep_err_o ||
                 top->fi_ecc_sbe_o || top->fi_ecc_dbe_o || top->fi_fsm_err_o)) {
                std::cerr << "[tb_soc] FAULT asserted at cycle " << cycle
                          << " sec=" << static_cast<int>(top->security_fault_o)
                          << " dcls=" << static_cast<int>(top->fi_lockstep_err_o)
                          << " sbe=" << static_cast<int>(top->fi_ecc_sbe_o)
                          << " dbe=" << static_cast<int>(top->fi_ecc_dbe_o)
                          << " fsm=" << static_cast<int>(top->fi_fsm_err_o) << "\n";
                exit_code = 3;
                stop_requested = true;
            }
#ifdef SIM_TRACE
            if (!stop_requested && top->uart0_char_valid_o && !cfg.quiet_uart) {
                std::putchar(static_cast<char>(top->uart0_char_o));
                std::fflush(stdout);
            }
#if defined(TB_RV_FULL) && defined(RVFI)
            const RvfiTraceDecoded rv = decode_rvfi_trace(
                top->rootp->mgv_soc_top__DOT__u_soc__DOT__u_core__DOT__gen_no_dcls__DOT__u_core_primary__DOT__gen_rv_full__DOT__u_core__DOT__rvfi_o);
            if (!stop_requested && rv.valid) {
                if (trace_ofs.is_open()) {
                    write_rvfi_jsonl(trace_ofs, retired, cycle, rv);
                }
                ++retired;
                if (cfg.has_sentinel && rv.mem_wmask != 0u &&
                    rv.mem_addr == cfg.sentinel_addr) {
                    sentinel_hit = true;
                    sentinel_val = rv.mem_wdata;
                    stop_requested = true;
                }
                if (cfg.max_insns > 0 && retired >= cfg.max_insns) {
                    stop_requested = true;
                }
            }
#elif defined(RVFI)
            const RvfiTraceDecoded rv = decode_rvfi_trace(
                top->rootp->mgvl_soc_top__DOT__u_soc__DOT__u_core__DOT__gen_no_dcls__DOT__u_core_primary__DOT__gen_rv_lite__DOT__u_core__DOT__rvfi_o);
            if (!stop_requested && rv.valid) {
                if (trace_ofs.is_open()) {
                    write_rvfi_jsonl(trace_ofs, retired, cycle, rv);
                }
                ++retired;
                if (cfg.has_sentinel && rv.mem_wmask != 0u &&
                    rv.mem_addr == cfg.sentinel_addr) {
                    sentinel_hit = true;
                    sentinel_val = rv.mem_wdata;
                    stop_requested = true;
                }
                if (cfg.max_insns > 0 && retired >= cfg.max_insns) {
                    stop_requested = true;
                }
            }
#endif
#endif
        }
        ++cycle;
        if (cfg.max_cycles > 0 && cycle >= cfg.max_cycles) {
            stop_requested = true;
        }
    };

    while (!stop_requested) {
        step_cycle(cycle < cfg.reset_cycles);
    }

    if (sentinel_hit) {
        std::cerr << "[tb_soc] sentinel 0x" << std::hex << cfg.sentinel_addr
                  << " written with 0x" << sentinel_val << std::dec
                  << " after " << retired << " insns\n";
        if (sentinel_val != 0u && sentinel_val != 0x600D0000u) {
            exit_code = 1;
        }
    } else {
        std::cerr << "[tb_soc] finished " << retired << " retired insns\n";
    }

    if (trace_ofs.is_open()) {
        trace_ofs.flush();
        trace_ofs.close();
    }
    top->final();
#if VM_TRACE
    if (tfp) {
        tfp->close();
        delete tfp;
    }
#endif
    return exit_code;
}
