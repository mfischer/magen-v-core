// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Lightweight ELF32 (EM_RISCV) and Intel HEX image loader for simulation.

#pragma once

#include <cstdint>
#include <cstring>
#include <elf.h>
#include <fstream>
#include <functional>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#ifndef EM_RISCV
#define EM_RISCV 243
#endif

namespace magen_v {

struct ElfSegment {
    uint32_t paddr = 0;
    uint32_t vaddr = 0;
    uint32_t filesz = 0;
    uint32_t memsz = 0;
    uint32_t flags = 0;
    std::vector<uint8_t> bytes; // Size == filesz; bytes [filesz, memsz) are zero-filled
};

struct ElfImage {
    uint16_t machine = 0;
    uint32_t entry = 0;
    std::vector<ElfSegment> segments;
    std::unordered_map<std::string, uint32_t> symbols;

    bool find_symbol(const std::string& name, uint32_t& addr_out) const {
        auto it = symbols.find(name);
        if (it == symbols.end()) {
            return false;
        }
        addr_out = it->second;
        return true;
    }

    // Read a 32-bit little-endian word from loaded PT_LOAD file bytes at physical address.
    bool read_paddr_u32(uint32_t paddr, uint32_t& val_out) const {
        for (const auto& seg : segments) {
            if (seg.filesz < 4) {
                continue;
            }
            uint64_t end = static_cast<uint64_t>(seg.paddr) + seg.filesz;
            if (paddr >= seg.paddr && static_cast<uint64_t>(paddr) + 4 <= end) {
                size_t off = static_cast<size_t>(paddr - seg.paddr);
                val_out = static_cast<uint32_t>(seg.bytes[off]) |
                          (static_cast<uint32_t>(seg.bytes[off + 1]) << 8) |
                          (static_cast<uint32_t>(seg.bytes[off + 2]) << 16) |
                          (static_cast<uint32_t>(seg.bytes[off + 3]) << 24);
                return true;
            }
        }
        return false;
    }

    // Load all PT_LOAD segments into a byte-addressable callback (zero-fills memsz > filesz).
    void load_into(const std::function<void(uint32_t paddr, const uint8_t* data, size_t len)>& write_fn,
                   bool zero_bss = true) const {
        for (const auto& seg : segments) {
            if (!seg.bytes.empty()) {
                write_fn(seg.paddr, seg.bytes.data(), seg.bytes.size());
            }
            if (zero_bss && seg.memsz > seg.filesz) {
                std::vector<uint8_t> zeros(seg.memsz - seg.filesz, 0);
                write_fn(seg.paddr + seg.filesz, zeros.data(), zeros.size());
            }
        }
    }

    // Populate a 32-bit word-addressed memory array for a contiguous region [base, base + word_count*4).
    // Supports optional address mask for matching aliased address ranges.
    size_t populate_word_array(uint32_t region_base,
                               uint32_t* words,
                               size_t word_count,
                               uint32_t alias_mask = 0xFFFFFFFFu,
                               bool zero_bss = false) const {
        const uint64_t region_size = static_cast<uint64_t>(word_count) * 4ULL;
        const uint32_t masked_base = region_base & alias_mask;
        size_t bytes_written = 0;

        auto write_byte = [&](uint32_t addr, uint8_t b) {
            uint32_t maddr = addr & alias_mask;
            if (maddr < masked_base) {
                return;
            }
            uint64_t off = static_cast<uint64_t>(maddr - masked_base);
            if (off >= region_size) {
                return;
            }
            size_t widx = static_cast<size_t>(off >> 2);
            unsigned shift = static_cast<unsigned>((off & 3ULL) * 8ULL);
            words[widx] = (words[widx] & ~(0xFFu << shift)) | (static_cast<uint32_t>(b) << shift);
            bytes_written++;
        };

        for (const auto& seg : segments) {
            for (size_t i = 0; i < seg.bytes.size(); ++i) {
                write_byte(seg.paddr + static_cast<uint32_t>(i), seg.bytes[i]);
            }
            if (zero_bss && seg.memsz > seg.filesz) {
                for (uint32_t i = seg.filesz; i < seg.memsz; ++i) {
                    write_byte(seg.paddr + i, 0);
                }
            }
        }
        return bytes_written;
    }
};

inline uint32_t read_le32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

namespace detail {

inline uint8_t parse_hex_nibble(char c, size_t line_no) {
    if (c >= '0' && c <= '9') return static_cast<uint8_t>(c - '0');
    if (c >= 'a' && c <= 'f') return static_cast<uint8_t>(10 + (c - 'a'));
    if (c >= 'A' && c <= 'F') return static_cast<uint8_t>(10 + (c - 'A'));
    std::ostringstream oss;
    oss << "Invalid hex character on IHEX line " << line_no;
    throw std::runtime_error(oss.str());
}

inline uint8_t parse_hex_byte(const std::string& line, size_t pos, size_t line_no) {
    return static_cast<uint8_t>((parse_hex_nibble(line[pos], line_no) << 4) |
                                parse_hex_nibble(line[pos + 1], line_no));
}

} // namespace detail

inline ElfImage load_ihex(const std::string& path) {
    std::ifstream ifs(path);
    if (!ifs) {
        throw std::runtime_error("Failed to open IHEX file: " + path);
    }

    struct RawChunk {
        uint32_t addr;
        std::vector<uint8_t> bytes;
    };

    ElfImage img;
    std::vector<RawChunk> chunks;
    uint32_t upper_addr = 0;
    bool saw_eof = false;
    std::string line;
    size_t line_no = 0;

    while (std::getline(ifs, line)) {
        ++line_no;
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ' || line.back() == '\t')) {
            line.pop_back();
        }
        if (line.empty()) {
            continue;
        }
        if (line[0] != ':' || line.size() < 11 || ((line.size() - 1) & 1u) != 0u) {
            std::ostringstream oss;
            oss << "Malformed IHEX record at " << path << ":" << line_no;
            throw std::runtime_error(oss.str());
        }

        const uint8_t byte_count = detail::parse_hex_byte(line, 1, line_no);
        const size_t expected_len = 11u + static_cast<size_t>(byte_count) * 2u;
        if (line.size() != expected_len) {
            std::ostringstream oss;
            oss << "IHEX length mismatch at " << path << ":" << line_no;
            throw std::runtime_error(oss.str());
        }

        const uint8_t addr_hi = detail::parse_hex_byte(line, 3, line_no);
        const uint8_t addr_lo = detail::parse_hex_byte(line, 5, line_no);
        const uint8_t rec_type = detail::parse_hex_byte(line, 7, line_no);
        const uint16_t addr16 = static_cast<uint16_t>((static_cast<uint16_t>(addr_hi) << 8) | addr_lo);

        std::vector<uint8_t> data(byte_count);
        uint32_t sum = byte_count + addr_hi + addr_lo + rec_type;
        for (size_t i = 0; i < byte_count; ++i) {
            data[i] = detail::parse_hex_byte(line, 9u + i * 2u, line_no);
            sum += data[i];
        }
        const uint8_t cksum = detail::parse_hex_byte(line, 9u + static_cast<size_t>(byte_count) * 2u, line_no);
        sum += cksum;
        if ((sum & 0xFFu) != 0u) {
            std::ostringstream oss;
            oss << "IHEX checksum mismatch at " << path << ":" << line_no;
            throw std::runtime_error(oss.str());
        }

        switch (rec_type) {
            case 0x00: {
                if (byte_count > 0) {
                    const uint32_t full_addr = upper_addr + static_cast<uint32_t>(addr16);
                    if (!chunks.empty() &&
                        chunks.back().addr + static_cast<uint32_t>(chunks.back().bytes.size()) == full_addr) {
                        chunks.back().bytes.insert(chunks.back().bytes.end(), data.begin(), data.end());
                    } else {
                        chunks.push_back(RawChunk{full_addr, std::move(data)});
                    }
                }
                break;
            }
            case 0x01:
                saw_eof = true;
                break;
            case 0x02:
                if (byte_count != 2) {
                    throw std::runtime_error("Invalid type 02 IHEX record in " + path);
                }
                upper_addr = (static_cast<uint32_t>(data[0]) << 12) |
                             (static_cast<uint32_t>(data[1]) << 4);
                break;
            case 0x03:
                break;
            case 0x04:
                if (byte_count != 2) {
                    throw std::runtime_error("Invalid type 04 IHEX record in " + path);
                }
                upper_addr = ((static_cast<uint32_t>(data[0]) << 8) |
                              static_cast<uint32_t>(data[1])) << 16;
                break;
            case 0x05:
                if (byte_count != 4) {
                    throw std::runtime_error("Invalid type 05 IHEX record in " + path);
                }
                img.entry = (static_cast<uint32_t>(data[0]) << 24) |
                            (static_cast<uint32_t>(data[1]) << 16) |
                            (static_cast<uint32_t>(data[2]) << 8) |
                            static_cast<uint32_t>(data[3]);
                break;
            default: {
                std::ostringstream oss;
                oss << "Unsupported IHEX record type " << static_cast<unsigned>(rec_type)
                    << " at " << path << ":" << line_no;
                throw std::runtime_error(oss.str());
            }
        }
        if (saw_eof) {
            break;
        }
    }

    for (auto& ch : chunks) {
        if (!img.segments.empty() &&
            img.segments.back().paddr + img.segments.back().filesz == ch.addr) {
            auto& back = img.segments.back();
            back.bytes.insert(back.bytes.end(), ch.bytes.begin(), ch.bytes.end());
            back.filesz = static_cast<uint32_t>(back.bytes.size());
            back.memsz = back.filesz;
        } else {
            ElfSegment seg;
            seg.paddr = ch.addr;
            seg.vaddr = ch.addr;
            seg.filesz = static_cast<uint32_t>(ch.bytes.size());
            seg.memsz = seg.filesz;
            seg.flags = PF_R | PF_W | PF_X;
            seg.bytes = std::move(ch.bytes);
            img.segments.push_back(std::move(seg));
        }
    }

    return img;
}

inline ElfImage load_elf(const std::string& path) {
    std::ifstream ifs(path, std::ios::binary | std::ios::ate);
    if (!ifs) {
        throw std::runtime_error("Failed to open ELF file: " + path);
    }
    const std::streamsize file_size = ifs.tellg();
    if (file_size < static_cast<std::streamsize>(sizeof(Elf32_Ehdr))) {
        throw std::runtime_error("ELF file too small: " + path);
    }
    ifs.seekg(0, std::ios::beg);
    std::vector<uint8_t> raw(static_cast<size_t>(file_size));
    if (!ifs.read(reinterpret_cast<char*>(raw.data()), file_size)) {
        throw std::runtime_error("Failed to read ELF file: " + path);
    }

    Elf32_Ehdr ehdr{};
    std::memcpy(&ehdr, raw.data(), sizeof(ehdr));

    if (ehdr.e_ident[EI_MAG0] != ELFMAG0 ||
        ehdr.e_ident[EI_MAG1] != ELFMAG1 ||
        ehdr.e_ident[EI_MAG2] != ELFMAG2 ||
        ehdr.e_ident[EI_MAG3] != ELFMAG3) {
        throw std::runtime_error("Invalid ELF magic: " + path);
    }
    if (ehdr.e_ident[EI_CLASS] != ELFCLASS32 || ehdr.e_ident[EI_DATA] != ELFDATA2LSB) {
        throw std::runtime_error("Expected 32-bit little-endian ELF: " + path);
    }
    if (ehdr.e_machine != EM_RISCV) {
        std::ostringstream oss;
        oss << "Expected EM_RISCV (243), got " << ehdr.e_machine << " in " << path;
        throw std::runtime_error(oss.str());
    }
    if (ehdr.e_phentsize < sizeof(Elf32_Phdr)) {
        throw std::runtime_error("Invalid e_phentsize in ELF: " + path);
    }

    ElfImage img;
    img.machine = ehdr.e_machine;
    img.entry = ehdr.e_entry;

    const uint64_t ph_table_end =
        static_cast<uint64_t>(ehdr.e_phoff) +
        static_cast<uint64_t>(ehdr.e_phnum) * ehdr.e_phentsize;
    if (ph_table_end > raw.size()) {
        throw std::runtime_error("ELF program header table out of bounds: " + path);
    }

    for (uint16_t i = 0; i < ehdr.e_phnum; ++i) {
        Elf32_Phdr phdr{};
        const size_t off = static_cast<size_t>(ehdr.e_phoff) + static_cast<size_t>(i) * ehdr.e_phentsize;
        std::memcpy(&phdr, raw.data() + off, sizeof(phdr));

        if (phdr.p_type != PT_LOAD || phdr.p_memsz == 0) {
            continue;
        }
        if (phdr.p_filesz > phdr.p_memsz) {
            throw std::runtime_error("ELF segment filesz > memsz in " + path);
        }
        const uint64_t seg_end = static_cast<uint64_t>(phdr.p_offset) + phdr.p_filesz;
        if (seg_end > raw.size()) {
            throw std::runtime_error("ELF segment file range out of bounds in " + path);
        }

        ElfSegment seg;
        seg.paddr = phdr.p_paddr;
        seg.vaddr = phdr.p_vaddr;
        seg.filesz = phdr.p_filesz;
        seg.memsz = phdr.p_memsz;
        seg.flags = phdr.p_flags;
        if (phdr.p_filesz > 0) {
            seg.bytes.assign(raw.begin() + static_cast<std::ptrdiff_t>(phdr.p_offset),
                             raw.begin() + static_cast<std::ptrdiff_t>(seg_end));
        }
        img.segments.push_back(std::move(seg));
    }

    // Parse optional symbol table (.symtab / .strtab)
    if (ehdr.e_shoff != 0 && ehdr.e_shnum > 0 && ehdr.e_shentsize >= sizeof(Elf32_Shdr)) {
        const uint64_t sh_table_end =
            static_cast<uint64_t>(ehdr.e_shoff) +
            static_cast<uint64_t>(ehdr.e_shnum) * ehdr.e_shentsize;
        if (sh_table_end <= raw.size()) {
            std::vector<Elf32_Shdr> shdrs(ehdr.e_shnum);
            for (uint16_t i = 0; i < ehdr.e_shnum; ++i) {
                const size_t off = static_cast<size_t>(ehdr.e_shoff) + static_cast<size_t>(i) * ehdr.e_shentsize;
                std::memcpy(&shdrs[i], raw.data() + off, sizeof(Elf32_Shdr));
            }
            for (const auto& sh : shdrs) {
                if (sh.sh_type != SHT_SYMTAB || sh.sh_entsize < sizeof(Elf32_Sym)) {
                    continue;
                }
                if (sh.sh_link >= shdrs.size()) {
                    continue;
                }
                const auto& strtab = shdrs[sh.sh_link];
                if (static_cast<uint64_t>(sh.sh_offset) + sh.sh_size > raw.size() ||
                    static_cast<uint64_t>(strtab.sh_offset) + strtab.sh_size > raw.size()) {
                    continue;
                }
                const size_t nsyms = sh.sh_size / sh.sh_entsize;
                for (size_t s = 0; s < nsyms; ++s) {
                    Elf32_Sym sym{};
                    std::memcpy(&sym, raw.data() + sh.sh_offset + s * sh.sh_entsize, sizeof(sym));
                    if (sym.st_name == 0 || sym.st_name >= strtab.sh_size) {
                        continue;
                    }
                    const char* str_ptr = reinterpret_cast<const char*>(raw.data() + strtab.sh_offset + sym.st_name);
                    size_t max_len = strtab.sh_size - sym.st_name;
                    size_t slen = strnlen(str_ptr, max_len);
                    if (slen > 0 && slen < max_len) {
                        img.symbols[std::string(str_ptr, slen)] = sym.st_value;
                    }
                }
            }
        }
    }

    return img;
}

} // namespace magen_v
