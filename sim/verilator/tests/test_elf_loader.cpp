// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Unit test for the RV32 ELF32 loader (elf_loader.hpp).

#include "elf_loader.hpp"

#include <cstdint>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <elf_path> [expected_bin_path]\n";
        return 2;
    }

    const std::string elf_path = argv[1];
    const magen_v::ElfImage img = magen_v::load_elf(elf_path);

    if (img.machine != EM_RISCV) {
        std::cerr << "FAIL: expected EM_RISCV (243), got " << img.machine << "\n";
        return 1;
    }
    if (img.segments.empty()) {
        std::cerr << "FAIL: no PT_LOAD segments in " << elf_path << "\n";
        return 1;
    }

    std::cout << "[test_elf_loader] " << elf_path
              << " entry=0x" << std::hex << img.entry
              << " segments=" << std::dec << img.segments.size() << "\n";

    // Load into 128 KB code SRAM word array at 0x0000_0000
    constexpr size_t kCodeWords = (128u * 1024u) / 4u;
    std::vector<uint32_t> code_mem(kCodeWords, 0u);
    const size_t loaded_bytes = img.populate_word_array(
        0x00000000u, code_mem.data(), kCodeWords, 0xFFFFFFFFu, false);
    if (loaded_bytes == 0) {
        std::cerr << "FAIL: 0 bytes loaded into code region\n";
        return 1;
    }

    uint32_t first_word = 0u;
    if (!img.read_paddr_u32(img.entry, first_word)) {
        std::cerr << "FAIL: cannot read entry word at 0x" << std::hex << img.entry << std::dec << "\n";
        return 1;
    }
    if (img.entry < kCodeWords * 4u && code_mem[img.entry >> 2] != first_word) {
        std::cerr << "FAIL: entry word mismatch in code_mem\n";
        return 1;
    }

    if (argc >= 3) {
        std::ifstream bin_ifs(argv[2], std::ios::binary | std::ios::ate);
        if (!bin_ifs) {
            std::cerr << "FAIL: cannot open expected binary " << argv[2] << "\n";
            return 1;
        }
        const auto bin_sz = static_cast<size_t>(bin_ifs.tellg());
        bin_ifs.seekg(0, std::ios::beg);
        std::vector<uint8_t> bin_bytes(bin_sz);
        if (!bin_ifs.read(reinterpret_cast<char*>(bin_bytes.data()), static_cast<std::streamsize>(bin_sz))) {
            std::cerr << "FAIL: cannot read expected binary " << argv[2] << "\n";
            return 1;
        }
        if (bin_sz > kCodeWords * 4u) {
            std::cerr << "FAIL: binary larger than 128 KB code RAM\n";
            return 1;
        }
        for (size_t i = 0; i < bin_sz; ++i) {
            const uint32_t word = code_mem[i >> 2];
            const uint8_t got = static_cast<uint8_t>((word >> ((i & 3u) * 8u)) & 0xFFu);
            if (got != bin_bytes[i]) {
                std::cerr << "FAIL: byte mismatch at offset " << i
                          << " got=0x" << std::hex << static_cast<unsigned>(got)
                          << " exp=0x" << static_cast<unsigned>(bin_bytes[i]) << std::dec << "\n";
                return 1;
            }
        }
        std::cout << "[test_elf_loader] verified " << bin_sz
                  << " bytes match raw binary identically\n";
    }

    // Verify symbol lookup works
    uint32_t start_sym = 0;
    if (!img.find_symbol("_start", start_sym)) {
        std::cerr << "FAIL: _start symbol not found\n";
        return 1;
    }
    if (start_sym != img.entry) {
        std::cerr << "FAIL: _start symbol 0x" << std::hex << start_sym
                  << " != entry 0x" << img.entry << std::dec << "\n";
        return 1;
    }

    std::cout << "[test_elf_loader] PASS\n";
    return 0;
}
