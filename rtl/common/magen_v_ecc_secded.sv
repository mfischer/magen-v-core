// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Combinational 32<->39-bit Hsiao optimal odd-weight-column SECDED Hamming
// encoder and single-error-correcting / double-error-detecting decoder.
//
// Properties:
//   - Codeword layout: {ecc[6:0], data[31:0]} (systematic; 0x0 -> 39'h0)
//   - Every data column has Hamming weight 3; check columns have weight 1
//   - Row weights balanced at [13, 14, 14, 13, 14, 14, 14]
//   - Corrects all 39 single-bit errors (sbe_o=1, dbe_o=0, data_corr_o==orig)
//   - Detects all 741 two-bit errors and unused syndromes (sbe_o=0, dbe_o=1)

module magen_v_ecc_secded (
  // Encoder path (32-bit data -> 39-bit codeword + 7-bit ECC)
  input  logic [31:0] enc_data_i,
  output logic [38:0] enc_codeword_o,
  output logic [6:0]  enc_ecc_o,

  // Decoder path (39-bit codeword -> corrected 32-bit data + SBE/DBE flags)
  input  logic [38:0] dec_codeword_i,
  output logic [31:0] data_corr_o,
  output logic [6:0]  syndrome_o,
  output logic        sbe_o,
  output logic        dbe_o
);

  // Balanced weight-3 Hsiao parity-check matrix rows over 32 data bits
  localparam logic [31:0] H_ROW_0 = 32'h0000_1FFF;
  localparam logic [31:0] H_ROW_1 = 32'h007F_E00F;
  localparam logic [31:0] H_ROW_2 = 32'h1F81_E0F0;
  localparam logic [31:0] H_ROW_3 = 32'h638E_2311;
  localparam logic [31:0] H_ROW_4 = 32'hACB2_4D22;
  localparam logic [31:0] H_ROW_5 = 32'hD554_9644;
  localparam logic [31:0] H_ROW_6 = 32'hFA69_1888;

  // Shared combinational ECC parity computation
  function automatic logic [6:0] calc_ecc(input logic [31:0] d);
    logic [6:0] p;
    p[0] = ^(d & H_ROW_0);
    p[1] = ^(d & H_ROW_1);
    p[2] = ^(d & H_ROW_2);
    p[3] = ^(d & H_ROW_3);
    p[4] = ^(d & H_ROW_4);
    p[5] = ^(d & H_ROW_5);
    p[6] = ^(d & H_ROW_6);
    return p;
  endfunction

  function automatic logic [38:0] encode_word(input logic [31:0] d);
    return {calc_ecc(d), d};
  endfunction

  // -------------------------------------------------------------------------
  // Encoder
  // -------------------------------------------------------------------------
  assign enc_ecc_o      = calc_ecc(enc_data_i);
  assign enc_codeword_o = {enc_ecc_o, enc_data_i};

  // -------------------------------------------------------------------------
  // Decoder & Syndrome Matching
  // -------------------------------------------------------------------------
  logic [31:0] data_bit_flip;
  logic [6:0]  chk_bit_flip;

  assign syndrome_o = dec_codeword_i[38:32] ^ calc_ecc(dec_codeword_i[31:0]);

  for (genvar i = 0; i < 32; i++) begin : gen_data_corr
    localparam logic [6:0] DATA_COL_SYN = {
      H_ROW_6[i], H_ROW_5[i], H_ROW_4[i], H_ROW_3[i],
      H_ROW_2[i], H_ROW_1[i], H_ROW_0[i]
    };
    assign data_bit_flip[i] = (syndrome_o == DATA_COL_SYN);
  end

  for (genvar j = 0; j < 7; j++) begin : gen_chk_corr
    localparam logic [6:0] CHK_COL_SYN = (7'b000_0001 << j);
    assign chk_bit_flip[j] = (syndrome_o == CHK_COL_SYN);
  end

  assign sbe_o       = (|data_bit_flip) | (|chk_bit_flip);
  assign dbe_o       = (|syndrome_o) & (~sbe_o);
  assign data_corr_o = dec_codeword_i[31:0] ^ data_bit_flip;

endmodule
