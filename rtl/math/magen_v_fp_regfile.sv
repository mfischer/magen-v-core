// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// RV32F Floating-Point Register File:
//   - 32 x 32-bit architectural registers (f0..f31)
//   - 3 combinational read ports + 1 synchronous write port (Port A)
//   - fpscr_q holds RV32F fcsr[7:0] ({frm[2:0], fflags[4:0]} = {frm, NV, DZ, OF, UF, NX})
//   - fpscr_flags_i ({unused, ixc, ufc, ofc, dzc, ioc}) ORs {ioc, dzc, ofc, ufc, ixc} into [4:0]
//   - Optional ECC_EN Hsiao (39,32) SECDED protection reusing magen_v_ecc_secded
//   - Simulation-only DPI helpers (`ifndef SYNTHESIS && `ifdef SIM_TRACE)
//
// SV-2012 subset rules:
//   - Active-high synchronous reset on all architectural registers.
//   - Zero latches, explicit default: in all cases.

module magen_v_fp_regfile #(
  parameter bit ECC_EN = 1'b0
) (
  input  logic        clk,
  input  logic        rst,

  // 3 Combinational Read Ports (f0..f31)
  input  logic [4:0]  ra_addr_i,
  output logic [31:0] ra_data_o,
  input  logic [4:0]  rb_addr_i,
  output logic [31:0] rb_data_o,
  input  logic [4:0]  rc_addr_i,
  output logic [31:0] rc_data_o,

  // Synchronous Write Port
  input  logic        wa_en_i,
  input  logic [4:0]  wa_addr_i,
  input  logic [31:0] wa_data_i,

  // FCSR Control & Flag Updates
  input  logic        fpscr_wr_i,       // Full CSR write to fcsr[7:0]
  input  logic [31:0] fpscr_wdata_i,
  input  logic        fpscr_flags_we_i, // OR sticky flags {unused, ixc, ufc, ofc, dzc, ioc}
  input  logic [5:0]  fpscr_flags_i,
  output logic [31:0] fpscr_o,

  // ECC Status Outputs
  output logic        ecc_sbe_o,
  output logic        ecc_dbe_o
`ifndef SYNTHESIS
`ifdef SIM_FI
  , input  logic        fi_inj_en_i,
  input  logic [4:0]  fi_inj_addr_i,
  input  logic [38:0] fi_inj_mask_i
`endif
`endif
);

  // RV32F fcsr: [7:5]=frm, [4:0]=fflags ({NV, DZ, OF, UF, NX})
  localparam logic [31:0] FPSCR_WR_MASK = 32'h0000_00FF;

  logic [31:0] sreg_q [0:31];
  logic [31:0] fpscr_q;

  logic [31:0] ra_corr;
  logic [31:0] rb_corr;
  logic [31:0] rc_corr;
  logic [31:0] fpscr_next;

  always_comb begin
    fpscr_next = fpscr_q;
    if (fpscr_wr_i) begin
      fpscr_next = fpscr_wdata_i & FPSCR_WR_MASK;
    end else if (fpscr_flags_we_i) begin
      // Map {unused, ixc, ufc, ofc, dzc, ioc} -> RV fflags {NV, DZ, OF, UF, NX}
      fpscr_next[4:0] = fpscr_q[4:0] | {
        fpscr_flags_i[0], // NV (IOC)
        fpscr_flags_i[1], // DZ (DZC)
        fpscr_flags_i[2], // OF (OFC)
        fpscr_flags_i[3], // UF (UFC)
        fpscr_flags_i[4]  // NX (IXC)
      };
    end
  end

  // -------------------------------------------------------------------------
  // Synchronous State Update (Active-High Synchronous Reset)
  // -------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      for (int i = 0; i < 32; i++) begin
        sreg_q[i] <= 32'h0000_0000;
      end
      fpscr_q <= 32'h0000_0000;
    end else begin
      if (wa_en_i) begin
        sreg_q[wa_addr_i] <= wa_data_i;
      end
      fpscr_q <= fpscr_next;
`ifndef SYNTHESIS
`ifdef SIM_FI
      if (fi_inj_en_i) begin
        if (!(wa_en_i && (wa_addr_i == fi_inj_addr_i))) begin
          sreg_q[fi_inj_addr_i] <= sreg_q[fi_inj_addr_i] ^ fi_inj_mask_i[31:0];
        end
      end
`endif
`endif
    end
  end

  // -------------------------------------------------------------------------
  // Optional Hsiao (39,32) SECDED Protection
  // -------------------------------------------------------------------------
  generate
    if (ECC_EN) begin : gen_fp_ecc
      logic [6:0] sreg_ecc_q [0:31];
      logic [6:0] fpscr_ecc_q;

      logic [6:0] enc_wa_ecc;
      logic [6:0] enc_fpscr_ecc;

      /* verilator lint_off UNUSEDSIGNAL */
      logic [38:0] _unused_cw_wa;
      logic [38:0] _unused_cw_f;
      logic [31:0] _unused_corr_wa, _unused_fpscr_corr;
      logic [6:0]  _unused_syn_wa;
      logic [6:0]  _unused_syn_a, _unused_syn_b, _unused_syn_c, _unused_syn_f;
      logic        _unused_sbe_wa, _unused_dbe_wa;
      logic [38:0] _unused_cw_a, _unused_cw_b, _unused_cw_c;
      logic [6:0]  _unused_enc_a, _unused_enc_b, _unused_enc_c;
      /* verilator lint_on UNUSEDSIGNAL */

      logic        sbe_a, sbe_b, sbe_c, sbe_f;
      logic        dbe_a, dbe_b, dbe_c, dbe_f;

      magen_v_ecc_secded u_ecc_enc_wa (
        .enc_data_i     (wa_data_i),
        .enc_codeword_o (_unused_cw_wa),
        .enc_ecc_o      (enc_wa_ecc),
        .dec_codeword_i (39'h0),
        .data_corr_o    (_unused_corr_wa),
        .syndrome_o     (_unused_syn_wa),
        .sbe_o          (_unused_sbe_wa),
        .dbe_o          (_unused_dbe_wa)
      );

      magen_v_ecc_secded u_ecc_enc_fpscr (
        .enc_data_i     (fpscr_next),
        .enc_codeword_o (_unused_cw_f),
        .enc_ecc_o      (enc_fpscr_ecc),
        .dec_codeword_i ({fpscr_ecc_q, fpscr_q}),
        .data_corr_o    (_unused_fpscr_corr),
        .syndrome_o     (_unused_syn_f),
        .sbe_o          (sbe_f),
        .dbe_o          (dbe_f)
      );

      magen_v_ecc_secded u_ecc_dec_ra (
        .enc_data_i     (32'h0),
        .enc_codeword_o (_unused_cw_a),
        .enc_ecc_o      (_unused_enc_a),
        .dec_codeword_i ({sreg_ecc_q[ra_addr_i], sreg_q[ra_addr_i]}),
        .data_corr_o    (ra_corr),
        .syndrome_o     (_unused_syn_a),
        .sbe_o          (sbe_a),
        .dbe_o          (dbe_a)
      );

      magen_v_ecc_secded u_ecc_dec_rb (
        .enc_data_i     (32'h0),
        .enc_codeword_o (_unused_cw_b),
        .enc_ecc_o      (_unused_enc_b),
        .dec_codeword_i ({sreg_ecc_q[rb_addr_i], sreg_q[rb_addr_i]}),
        .data_corr_o    (rb_corr),
        .syndrome_o     (_unused_syn_b),
        .sbe_o          (sbe_b),
        .dbe_o          (dbe_b)
      );

      magen_v_ecc_secded u_ecc_dec_rc (
        .enc_data_i     (32'h0),
        .enc_codeword_o (_unused_cw_c),
        .enc_ecc_o      (_unused_enc_c),
        .dec_codeword_i ({sreg_ecc_q[rc_addr_i], sreg_q[rc_addr_i]}),
        .data_corr_o    (rc_corr),
        .syndrome_o     (_unused_syn_c),
        .sbe_o          (sbe_c),
        .dbe_o          (dbe_c)
      );

      always_ff @(posedge clk) begin
        if (rst) begin
          for (int i = 0; i < 32; i++) begin
            sreg_ecc_q[i] <= 7'h00;
          end
          fpscr_ecc_q <= 7'h00;
        end else begin
          if (wa_en_i) begin
            sreg_ecc_q[wa_addr_i] <= enc_wa_ecc;
          end
          fpscr_ecc_q <= enc_fpscr_ecc;
`ifndef SYNTHESIS
`ifdef SIM_FI
          if (fi_inj_en_i) begin
            if (!(wa_en_i && (wa_addr_i == fi_inj_addr_i))) begin
              sreg_ecc_q[fi_inj_addr_i] <= sreg_ecc_q[fi_inj_addr_i] ^ fi_inj_mask_i[38:32];
            end
          end
`endif
`endif
        end
      end

      assign ecc_sbe_o = sbe_a | sbe_b | sbe_c | sbe_f;
      assign ecc_dbe_o = dbe_a | dbe_b | dbe_c | dbe_f;
    end else begin : gen_no_fp_ecc
      assign ra_corr   = sreg_q[ra_addr_i];
      assign rb_corr   = sreg_q[rb_addr_i];
      assign rc_corr   = sreg_q[rc_addr_i];
      assign ecc_sbe_o = 1'b0;
      assign ecc_dbe_o = 1'b0;
`ifndef SYNTHESIS
`ifdef SIM_FI
`ifdef VERILATOR
      /* verilator lint_off UNUSEDSIGNAL */
      logic _unused_fi_inj_mask;
      assign _unused_fi_inj_mask = &{1'b0, fi_inj_mask_i[38:32]};
      /* verilator lint_on UNUSEDSIGNAL */
`endif
`endif
`endif
    end
  endgenerate

  assign ra_data_o = ra_corr;
  assign rb_data_o = rb_corr;
  assign rc_data_o = rc_corr;
  assign fpscr_o   = fpscr_q;

`ifdef VERILATOR
  /* verilator lint_off UNUSEDSIGNAL */
  logic _unused_fp_rf;
  assign _unused_fp_rf = &{1'b0, fpscr_flags_i[5]};
  /* verilator lint_on UNUSEDSIGNAL */
`endif

  // -------------------------------------------------------------------------
  // Simulation-Only DPI Helpers (for Verilator cosim / trace)
  // -------------------------------------------------------------------------
`ifndef SYNTHESIS
`ifdef SIM_TRACE
  export "DPI-C" function fpu_get_sreg;
  function int unsigned fpu_get_sreg(input int unsigned idx);
    if (idx < 32'd32) begin
      return sreg_q[idx[4:0]];
    end
    return 32'h0000_0000;
  endfunction

  export "DPI-C" function fpu_get_fpscr;
  function int unsigned fpu_get_fpscr();
    return fpscr_q;
  endfunction
`endif
`endif

endmodule
