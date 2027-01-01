// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Formal Harness: Hsiao (39,32) SECDED Codec (magen_v_ecc_secded)

module fv_ecc_secded (
  input  logic        clk,
  input  logic [31:0] enc_data_i,
  input  logic [38:0] err_mask_i
);

  logic [38:0] enc_codeword_o;
  logic [6:0]  enc_ecc_o;
  logic [38:0] dec_codeword_i;
  logic [31:0] data_corr_o;
  logic [6:0]  syndrome_o;
  logic        sbe_o;
  logic        dbe_o;

  assign dec_codeword_i = enc_codeword_o ^ err_mask_i;

  magen_v_ecc_secded u_dut (
    .enc_data_i     (enc_data_i),
    .enc_codeword_o (enc_codeword_o),
    .enc_ecc_o      (enc_ecc_o),
    .dec_codeword_i (dec_codeword_i),
    .data_corr_o    (data_corr_o),
    .syndrome_o     (syndrome_o),
    .sbe_o          (sbe_o),
    .dbe_o          (dbe_o)
  );

  function automatic logic [5:0] popcount39(input logic [38:0] v);
    logic [5:0] sum;
    sum = 6'd0;
    for (int i = 0; i < 39; i++) begin
      sum = sum + {5'd0, v[i]};
    end
    return sum;
  endfunction

  logic [5:0] err_weight;
  assign err_weight = popcount39(err_mask_i);

  always @(posedge clk) begin
    // ECC_01: Systematic layout & zero codeword preservation
    assert(enc_codeword_o[31:0]  == enc_data_i);
    assert(enc_codeword_o[38:32] == enc_ecc_o);
    if (enc_data_i == 32'h0000_0000) begin
      assert(enc_codeword_o == 39'h0);
    end

    // ECC_02: Clean codeword -> zero syndrome, zero error, exact data
    if (err_mask_i == 39'h0) begin
      assert(!sbe_o);
      assert(!dbe_o);
      assert(syndrome_o == 7'h00);
      assert(data_corr_o == enc_data_i);
    end

    // ECC_03: Every 1-bit flip across all 39 codeword positions is corrected
    if (err_weight == 6'd1) begin
      assert(sbe_o);
      assert(!dbe_o);
      assert(syndrome_o != 7'h00);
      assert(data_corr_o == enc_data_i);
    end

    // ECC_04: Every 2-bit flip (741 combinations) across all 2^32 words is detected as DBE
    if (err_weight == 6'd2) begin
      assert(!sbe_o);
      assert(dbe_o);
      assert(syndrome_o != 7'h00);
    end

    // ECC_05: SBE and DBE are strictly mutually exclusive
    assert(!(sbe_o && dbe_o));

    // Reachability covers
    cover((enc_data_i == 32'hA5A5_5A5A) && (err_weight == 6'd0));
    cover((enc_data_i != 32'h0000_0000) && (err_weight == 6'd1) && (|err_mask_i[31:0]));
    cover((enc_data_i != 32'h0000_0000) && (err_weight == 6'd1) && (|err_mask_i[38:32]));
    cover((err_weight == 6'd2) && dbe_o);
  end

endmodule
