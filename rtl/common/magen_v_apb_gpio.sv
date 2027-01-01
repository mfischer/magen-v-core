// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Clean-room sifive,gpio0-compatible 16-bit APB4 GPIO controller.
// Register map (byte offsets):
//   0x00 input_val (RO), 0x04 input_en (RW), 0x08 output_en (RW),
//   0x0C output_val (RW), 0x10 pue (RW), 0x14 ds (RW),
//   0x18 rise_ie (RW), 0x1C rise_ip (RW1C), 0x20 fall_ie (RW),
//   0x24 fall_ip (RW1C), 0x28 high_ie (RW), 0x2C high_ip (RW1C),
//   0x30 low_ie (RW), 0x34 low_ip (RW1C), 0x38 iof_en (RW),
//   0x3C iof_sel (RW), 0x40 out_xor (RW).
//
// SV-2012 subset rules:
//   - Active-high synchronous reset (rst).

module magen_v_apb_gpio (
  input  logic                clk,
  input  logic                rst,

  /* verilator lint_off UNUSEDSIGNAL */
  input  ahb5_pkg::apb_m2s_t  apb_m2s_i,
  /* verilator lint_on UNUSEDSIGNAL */
  output ahb5_pkg::apb_s2m_t  apb_s2m_o,

  input  logic [15:0]         gpio_in_i,
  output logic [15:0]         gpio_out_o,
  output logic                irq_o
);

  logic [15:0] input_en_q;
  logic [15:0] output_en_q;
  logic [15:0] output_val_q;
  logic [15:0] pue_q;
  logic [15:0] ds_q;
  logic [15:0] rise_ie_q;
  logic [15:0] rise_ip_q;
  logic [15:0] fall_ie_q;
  logic [15:0] fall_ip_q;
  logic [15:0] high_ie_q;
  logic [15:0] high_ip_q;
  logic [15:0] low_ie_q;
  logic [15:0] low_ip_q;
  logic [15:0] iof_en_q;
  logic [15:0] iof_sel_q;
  logic [15:0] out_xor_q;
  logic [15:0] prev_in_q;

  logic [15:0] sampled_in;
  logic        apb_wr;
  logic [11:0] off12;

  assign sampled_in = gpio_in_i & input_en_q;
  assign apb_wr     = apb_m2s_i.psel && apb_m2s_i.penable && apb_m2s_i.pwrite;
  assign off12      = {apb_m2s_i.paddr[11:2], 2'b00};

  always_comb begin
    apb_s2m_o.pready  = 1'b1;
    apb_s2m_o.pslverr = 1'b0;
    apb_s2m_o.prdata  = 32'h0000_0000;

    case (off12)
      12'h000: apb_s2m_o.prdata = {16'h0, sampled_in};
      12'h004: apb_s2m_o.prdata = {16'h0, input_en_q};
      12'h008: apb_s2m_o.prdata = {16'h0, output_en_q};
      12'h00C: apb_s2m_o.prdata = {16'h0, output_val_q};
      12'h010: apb_s2m_o.prdata = {16'h0, pue_q};
      12'h014: apb_s2m_o.prdata = {16'h0, ds_q};
      12'h018: apb_s2m_o.prdata = {16'h0, rise_ie_q};
      12'h01C: apb_s2m_o.prdata = {16'h0, rise_ip_q};
      12'h020: apb_s2m_o.prdata = {16'h0, fall_ie_q};
      12'h024: apb_s2m_o.prdata = {16'h0, fall_ip_q};
      12'h028: apb_s2m_o.prdata = {16'h0, high_ie_q};
      12'h02C: apb_s2m_o.prdata = {16'h0, high_ip_q};
      12'h030: apb_s2m_o.prdata = {16'h0, low_ie_q};
      12'h034: apb_s2m_o.prdata = {16'h0, low_ip_q};
      12'h038: apb_s2m_o.prdata = {16'h0, iof_en_q};
      12'h03C: apb_s2m_o.prdata = {16'h0, iof_sel_q};
      12'h040: apb_s2m_o.prdata = {16'h0, out_xor_q};
      default: apb_s2m_o.prdata = 32'h0000_0000;
    endcase
  end

  always_ff @(posedge clk) begin
    if (rst) begin
      input_en_q   <= 16'h0000;
      output_en_q  <= 16'h0000;
      output_val_q <= 16'h0000;
      pue_q        <= 16'h0000;
      ds_q         <= 16'h0000;
      rise_ie_q    <= 16'h0000;
      rise_ip_q    <= 16'h0000;
      fall_ie_q    <= 16'h0000;
      fall_ip_q    <= 16'h0000;
      high_ie_q    <= 16'h0000;
      high_ip_q    <= 16'h0000;
      low_ie_q     <= 16'h0000;
      low_ip_q     <= 16'h0000;
      iof_en_q     <= 16'h0000;
      iof_sel_q    <= 16'h0000;
      out_xor_q    <= 16'h0000;
      prev_in_q    <= 16'h0000;
    end else begin
      logic [15:0] wmask16;
      logic [15:0] wdata16;
      logic [15:0] nxt_rise_ip;
      logic [15:0] nxt_fall_ip;
      logic [15:0] nxt_high_ip;
      logic [15:0] nxt_low_ip;

      wmask16 = {{8{apb_m2s_i.pstrb[1]}}, {8{apb_m2s_i.pstrb[0]}}};
      wdata16 = apb_m2s_i.pwdata[15:0] & wmask16;

      prev_in_q   <= sampled_in;
      nxt_rise_ip  = rise_ip_q | (sampled_in & (~prev_in_q));
      nxt_fall_ip  = fall_ip_q | ((~sampled_in) & prev_in_q);
      nxt_high_ip  = high_ip_q | sampled_in;
      nxt_low_ip   = low_ip_q | ((~gpio_in_i) & input_en_q);

      if (apb_wr) begin
        case (off12)
          12'h004: input_en_q   <= (input_en_q & ~wmask16) | wdata16;
          12'h008: output_en_q  <= (output_en_q & ~wmask16) | wdata16;
          12'h00C: output_val_q <= (output_val_q & ~wmask16) | wdata16;
          12'h010: pue_q        <= (pue_q & ~wmask16) | wdata16;
          12'h014: ds_q         <= (ds_q & ~wmask16) | wdata16;
          12'h018: rise_ie_q    <= (rise_ie_q & ~wmask16) | wdata16;
          12'h01C: nxt_rise_ip   = nxt_rise_ip & ~wdata16;
          12'h020: fall_ie_q    <= (fall_ie_q & ~wmask16) | wdata16;
          12'h024: nxt_fall_ip   = nxt_fall_ip & ~wdata16;
          12'h028: high_ie_q    <= (high_ie_q & ~wmask16) | wdata16;
          12'h02C: nxt_high_ip   = nxt_high_ip & ~wdata16;
          12'h030: low_ie_q     <= (low_ie_q & ~wmask16) | wdata16;
          12'h034: nxt_low_ip    = nxt_low_ip & ~wdata16;
          12'h038: iof_en_q     <= (iof_en_q & ~wmask16) | wdata16;
          12'h03C: iof_sel_q    <= (iof_sel_q & ~wmask16) | wdata16;
          12'h040: out_xor_q    <= (out_xor_q & ~wmask16) | wdata16;
          default: begin
          end
        endcase
      end

      rise_ip_q <= nxt_rise_ip;
      fall_ip_q <= nxt_fall_ip;
      high_ip_q <= nxt_high_ip;
      low_ip_q  <= nxt_low_ip;
    end
  end

  assign gpio_out_o = (output_val_q ^ out_xor_q) & output_en_q;
  assign irq_o      = |((rise_ip_q & rise_ie_q) | (fall_ip_q & fall_ie_q) |
                        (high_ip_q & high_ie_q) | (low_ip_q & low_ie_q));

endmodule
