// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Magen V 32-bit APB4 down-counter timer.
// Register map (byte offsets):
//   0x00 CFG      (RW: [0]=EN, [1]=AUTO_RELOAD, [2]=IRQ_EN)
//   0x04 CNT      (RW: down-counter value)
//   0x08 RELOAD   (RW: auto-reload value)
//   0x0C IRQ_STAT (RW1C: [0]=EXPIRED)
//   0x10 DEV_ID   (RO: 32'h4D56_5002)
//
// SV-2012 subset rules:
//   - Active-high synchronous reset (rst).
//   - No '/' or '%', explicit default: in case statements.

module magen_v_apb_timer (
  input  logic                clk,
  input  logic                rst,

  /* verilator lint_off UNUSEDSIGNAL */
  input  ahb5_pkg::apb_m2s_t  apb_m2s_i,
  /* verilator lint_on UNUSEDSIGNAL */
  output ahb5_pkg::apb_s2m_t  apb_s2m_o,

  output logic                irq_o
);

  localparam logic [31:0] TIMER_DEV_ID = 32'h4D56_5002;

  logic [2:0]  cfg_q;       // [2]=IRQ_EN, [1]=AUTO_RELOAD, [0]=EN
  logic [31:0] cnt_q;
  logic [31:0] reload_q;
  logic        irq_stat_q;

  logic        apb_wr;
  logic [11:0] off12;

  assign apb_wr = apb_m2s_i.psel && apb_m2s_i.penable && apb_m2s_i.pwrite;
  assign off12  = {apb_m2s_i.paddr[11:2], 2'b00};

  always_comb begin
    apb_s2m_o.pready  = 1'b1;
    apb_s2m_o.pslverr = 1'b0;
    apb_s2m_o.prdata  = 32'h0000_0000;

    case (off12)
      12'h000: apb_s2m_o.prdata = {29'h0, cfg_q};
      12'h004: apb_s2m_o.prdata = cnt_q;
      12'h008: apb_s2m_o.prdata = reload_q;
      12'h00C: apb_s2m_o.prdata = {31'h0, irq_stat_q};
      12'h010: apb_s2m_o.prdata = TIMER_DEV_ID;
      default: apb_s2m_o.prdata = 32'h0000_0000;
    endcase
  end

  always_ff @(posedge clk) begin
    if (rst) begin
      cfg_q      <= 3'b000;
      cnt_q      <= 32'h0000_0000;
      reload_q   <= 32'h0000_0000;
      irq_stat_q <= 1'b0;
    end else begin
      logic [31:0] wmask;
      logic [31:0] next_cnt;
      logic        next_irq;

      wmask = {
        {8{apb_m2s_i.pstrb[3]}},
        {8{apb_m2s_i.pstrb[2]}},
        {8{apb_m2s_i.pstrb[1]}},
        {8{apb_m2s_i.pstrb[0]}}
      };

      next_cnt = cnt_q;
      next_irq = irq_stat_q;

      // Down-counter step when EN=1
      if (cfg_q[0]) begin
        if (cnt_q == 32'd0) begin
          if (cfg_q[1] && (reload_q != 32'd0)) begin
            next_cnt = reload_q;
          end
        end else if (cnt_q == 32'd1) begin
          next_cnt = 32'd0;
          if (cfg_q[2]) begin
            next_irq = 1'b1;
          end
        end else begin
          next_cnt = cnt_q - 32'd1;
        end
      end

      // Software APB register writes
      if (apb_wr) begin
        case (off12)
          12'h000: begin // CFG
            if (apb_m2s_i.pstrb[0]) cfg_q <= apb_m2s_i.pwdata[2:0];
          end
          12'h004: begin // CNT
            next_cnt = (next_cnt & ~wmask) | (apb_m2s_i.pwdata & wmask);
          end
          12'h008: begin // RELOAD
            reload_q <= (reload_q & ~wmask) | (apb_m2s_i.pwdata & wmask);
          end
          12'h00C: begin // IRQ_STAT (RW1C)
            if (apb_m2s_i.pstrb[0] && apb_m2s_i.pwdata[0]) begin
              next_irq = 1'b0;
            end
          end
          default: begin
          end
        endcase
      end

      cnt_q      <= next_cnt;
      irq_stat_q <= next_irq;
    end
  end

  assign irq_o = irq_stat_q;

endmodule
