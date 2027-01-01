// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// RISC-V RV32 Integer Register File (x0..x31, x0 hardwired to 0):
//   - 2 combinational read ports (rs1, rs2) + 1 debug read port
//   - 1 synchronous write port (wb) + 1 debug write port
//   - Optional Hsiao (39,32) SECDED side-channel when ECC_EN=1
//
// SV-2012 subset rules:
//   - Active-high synchronous reset on register state (so ECC syndromes start clean).
//   - Explicit default: in case statements, no '{...} assignment patterns.

module rv_regfile #(
  parameter bit ECC_EN = 1'b0
) (
  input  logic        clk,
  input  logic        rst,

  // Read port A (rs1)
  input  logic        ra_en_i,
  input  logic [4:0]  ra_addr_i,
  output logic [31:0] ra_data_o,

  // Read port B (rs2)
  input  logic        rb_en_i,
  input  logic [4:0]  rb_addr_i,
  output logic [31:0] rb_data_o,

  // Normal write port
  input  logic        we_i,
  input  logic [4:0]  waddr_i,
  input  logic [31:0] wdata_i,

  // Debug read/write port
  input  logic [4:0]  dbg_raddr_i,
  output logic [31:0] dbg_rdata_o,
  input  logic        dbg_we_i,
  input  logic [4:0]  dbg_waddr_i,
  input  logic [31:0] dbg_wdata_i,

  // ECC status outputs (active when ECC_EN=1)
  output logic        ecc_sbe_o,
  output logic        ecc_dbe_o
);

  logic [31:0] gpr_q [1:31]
`ifndef SYNTHESIS
    /*verilator public_flat_rw*/
`endif
    ;

  logic [31:0] ra_raw;
  logic [31:0] rb_raw;
  logic [31:0] dbg_raw;

  function automatic logic [31:0] read_gpr(input logic [4:0] addr);
    if (addr == 5'd0) begin
      return 32'h0000_0000;
    end else begin
      return gpr_q[addr];
    end
  endfunction

  assign ra_raw  = read_gpr(ra_addr_i);
  assign rb_raw  = read_gpr(rb_addr_i);
  assign dbg_raw = read_gpr(dbg_raddr_i);

  // Unified write arbitration (normal WB has priority over debug WB)
  logic        wr_en_eff;
  logic [4:0]  wr_addr_eff;
  logic [31:0] wr_data_eff;

  assign wr_en_eff   = we_i | dbg_we_i;
  assign wr_addr_eff = we_i ? waddr_i : dbg_waddr_i;
  assign wr_data_eff = we_i ? wdata_i : dbg_wdata_i;

  always_ff @(posedge clk) begin
    if (rst) begin
      for (int i = 1; i < 32; i++) begin
        gpr_q[i] <= 32'h0000_0000;
      end
    end else if (wr_en_eff && (wr_addr_eff != 5'd0)) begin
      gpr_q[wr_addr_eff] <= wr_data_eff;
    end
  end

  // Optional Hsiao (39,32) SECDED side-channel
  generate
    if (ECC_EN) begin : gen_ecc
      logic [6:0] ecc_q [1:31]
`ifndef SYNTHESIS
        /*verilator public_flat_rw*/
`endif
        ;

      logic [6:0]  wr_ecc;
      logic [38:0] enc_cw_unused;
      logic [31:0] enc_dummy_corr;
      logic [6:0]  enc_dummy_syn;
      logic        enc_dummy_sbe;
      logic        enc_dummy_dbe;

      logic [6:0]  ra_ecc_raw;
      logic [6:0]  rb_ecc_raw;
      logic [31:0] ra_corr;
      logic [31:0] rb_corr;
      logic [6:0]  ra_syn_unused;
      logic [6:0]  rb_syn_unused;
      logic        ra_sbe;
      logic        ra_dbe;
      logic        rb_sbe;
      logic        rb_dbe;
      logic [38:0] dec_a_cw_unused;
      logic [6:0]  dec_a_ecc_unused;
      logic [38:0] dec_b_cw_unused;
      logic [6:0]  dec_b_ecc_unused;

      magen_v_ecc_secded u_ecc_enc (
        .enc_data_i     (wr_data_eff),
        .enc_codeword_o (enc_cw_unused),
        .enc_ecc_o      (wr_ecc),
        .dec_codeword_i (39'd0),
        .data_corr_o    (enc_dummy_corr),
        .syndrome_o     (enc_dummy_syn),
        .sbe_o          (enc_dummy_sbe),
        .dbe_o          (enc_dummy_dbe)
      );

      always_ff @(posedge clk) begin
        if (rst) begin
          for (int i = 1; i < 32; i++) begin
            ecc_q[i] <= 7'd0;
          end
        end else if (wr_en_eff && (wr_addr_eff != 5'd0)) begin
          ecc_q[wr_addr_eff] <= wr_ecc;
        end
      end

      assign ra_ecc_raw = (ra_addr_i == 5'd0) ? 7'd0 : ecc_q[ra_addr_i];
      assign rb_ecc_raw = (rb_addr_i == 5'd0) ? 7'd0 : ecc_q[rb_addr_i];

      magen_v_ecc_secded u_ecc_dec_a (
        .enc_data_i     (32'd0),
        .enc_codeword_o (dec_a_cw_unused),
        .enc_ecc_o      (dec_a_ecc_unused),
        .dec_codeword_i ({ra_ecc_raw, ra_raw}),
        .data_corr_o    (ra_corr),
        .syndrome_o     (ra_syn_unused),
        .sbe_o          (ra_sbe),
        .dbe_o          (ra_dbe)
      );

      magen_v_ecc_secded u_ecc_dec_b (
        .enc_data_i     (32'd0),
        .enc_codeword_o (dec_b_cw_unused),
        .enc_ecc_o      (dec_b_ecc_unused),
        .dec_codeword_i ({rb_ecc_raw, rb_raw}),
        .data_corr_o    (rb_corr),
        .syndrome_o     (rb_syn_unused),
        .sbe_o          (rb_sbe),
        .dbe_o          (rb_dbe)
      );

      assign ra_data_o   = (ra_addr_i == 5'd0) ? 32'h0000_0000 : ra_corr;
      assign rb_data_o   = (rb_addr_i == 5'd0) ? 32'h0000_0000 : rb_corr;
      assign dbg_rdata_o = dbg_raw;

      assign ecc_sbe_o = (ra_en_i && (ra_addr_i != 5'd0) && ra_sbe) ||
                         (rb_en_i && (rb_addr_i != 5'd0) && rb_sbe);
      assign ecc_dbe_o = (ra_en_i && (ra_addr_i != 5'd0) && ra_dbe) ||
                         (rb_en_i && (rb_addr_i != 5'd0) && rb_dbe);

      logic _unused_ecc;
      assign _unused_ecc = &{
        1'b0, enc_cw_unused, enc_dummy_corr, enc_dummy_syn, enc_dummy_sbe,
        enc_dummy_dbe, ra_syn_unused, rb_syn_unused, dec_a_cw_unused,
        dec_a_ecc_unused, dec_b_cw_unused, dec_b_ecc_unused
      };
    end else begin : gen_no_ecc
      assign ra_data_o   = ra_raw;
      assign rb_data_o   = rb_raw;
      assign dbg_rdata_o = dbg_raw;
      assign ecc_sbe_o   = 1'b0;
      assign ecc_dbe_o   = 1'b0;

      logic _unused_no_ecc;
      assign _unused_no_ecc = &{1'b0, ra_en_i, rb_en_i};
    end
  endgenerate

endmodule
