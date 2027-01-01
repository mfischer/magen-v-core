// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Exhaustive unit test for magen_v_ecc_secded (32<->39-bit Hsiao SECDED).
// Verifies:
//   - 0-bit errors: sbe_o=0, dbe_o=0, syndrome_o=0, data_corr_o==orig
//   - All 39 single-bit flips: sbe_o=1, dbe_o=0, data_corr_o==orig
//   - All 741 two-bit flip pairs: sbe_o=0, dbe_o=1
//   - Sample 3-bit / unused syndromes: sbe_o=0, dbe_o=1 (no false correction)

#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <vector>

#include "Vmagen_v_ecc_secded.h"
#include "verilated.h"

namespace {

int g_failures = 0;

void check_word(Vmagen_v_ecc_secded* dut, uint32_t data, bool test_all_2bit) {
  dut->enc_data_i = data;
  dut->dec_codeword_i = 0;
  dut->eval();

  const uint64_t cw = dut->enc_codeword_o;
  if ((cw & 0xFFFFFFFFULL) != data) {
    std::cerr << "FAIL systematic data mismatch for 0x" << std::hex << data << "\n";
    ++g_failures;
    return;
  }

  // 1. No-error decode
  dut->dec_codeword_i = cw;
  dut->eval();
  if (dut->sbe_o != 0 || dut->dbe_o != 0 || dut->syndrome_o != 0 ||
      dut->data_corr_o != data) {
    std::cerr << "FAIL 0-bit error check for 0x" << std::hex << data << "\n";
    ++g_failures;
    return;
  }

  // 2. All 39 single-bit flips
  for (int b = 0; b < 39; ++b) {
    const uint64_t corrupted = cw ^ (1ULL << b);
    dut->dec_codeword_i = corrupted;
    dut->eval();
    if (dut->sbe_o != 1 || dut->dbe_o != 0 || dut->data_corr_o != data) {
      std::cerr << "FAIL 1-bit flip at bit " << std::dec << b
                << " for data 0x" << std::hex << data
                << " (sbe=" << int(dut->sbe_o)
                << " dbe=" << int(dut->dbe_o)
                << " corr=0x" << dut->data_corr_o << ")\n";
      ++g_failures;
      return;
    }
  }

  // 3. All 741 two-bit flip combinations
  if (test_all_2bit) {
    for (int b1 = 0; b1 < 39; ++b1) {
      for (int b2 = b1 + 1; b2 < 39; ++b2) {
        const uint64_t corrupted = cw ^ (1ULL << b1) ^ (1ULL << b2);
        dut->dec_codeword_i = corrupted;
        dut->eval();
        if (dut->sbe_o != 0 || dut->dbe_o != 1) {
          std::cerr << "FAIL 2-bit flip (" << std::dec << b1 << "," << b2
                    << ") for data 0x" << std::hex << data
                    << " (sbe=" << int(dut->sbe_o)
                    << " dbe=" << int(dut->dbe_o)
                    << " syn=0x" << int(dut->syndrome_o) << ")\n";
          ++g_failures;
          return;
        }
      }
    }
  }
}

}  // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  auto* dut = new Vmagen_v_ecc_secded;

  const std::vector<uint32_t> corner_patterns = {
      0x00000000U, 0xFFFFFFFFU, 0xAAAAAAAAU, 0x55555555U,
      0xA5A55A5AU, 0x5A5AA5A5U, 0x12345678U, 0xDEADBEEFU,
      0xCAFEBABEU, 0x00000001U, 0x80000000U, 0x00010000U,
  };

  for (uint32_t pat : corner_patterns) {
    check_word(dut, pat, true);
  }

  // Deterministic pseudo-random coverage (1000 words: all 39 1-bit + sample/all 2-bit)
  uint32_t lfsr = 0xACE1BEEFU;
  for (int i = 0; i < 1000; ++i) {
    lfsr ^= lfsr << 13;
    lfsr ^= lfsr >> 17;
    lfsr ^= lfsr << 5;
    check_word(dut, lfsr, (i < 50));
  }

  // Verify unused weight-3 / weight-7 syndromes (e.g., check bits 0,1,2 flipped = 0x07)
  // never falsely assert SBE or flip data bits.
  dut->enc_data_i = 0x13579BDFU;
  dut->eval();
  const uint64_t cw = dut->enc_codeword_o;
  for (uint64_t mask : {0x07ULL << 32, 0x38ULL << 32, 0x49ULL << 32, 0x7FULL << 32}) {
    dut->dec_codeword_i = cw ^ mask;
    dut->eval();
    if (dut->sbe_o != 0 || dut->dbe_o != 1 || dut->data_corr_o != 0x13579BDFU) {
      std::cerr << "FAIL unused syndrome trap for mask 0x" << std::hex << mask << "\n";
      ++g_failures;
    }
  }

  delete dut;

  if (g_failures != 0) {
    std::cerr << "test_ecc FAILED with " << g_failures << " error(s)\n";
    return EXIT_FAILURE;
  }

  std::cout << "test_ecc PASSED: 1012 words x 39 SBE + 62 words x 741 DBE + unused-syndrome checks\n";
  return EXIT_SUCCESS;
}
