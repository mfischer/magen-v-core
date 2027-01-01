// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Clean-room NS16550A-compatible APB4 UART (word-aligned, reg-shift=2).
// Register map (byte offsets):
//   0x00 RBR (RO, DLAB=0) / THR (WO, DLAB=0) / DLL (RW, DLAB=1)
//   0x04 IER (RW, DLAB=0: [0]=ERBFI, [1]=ETBEI, [2]=ELSI) / DLM (RW, DLAB=1)
//   0x08 IIR (RO) / FCR (WO: [1]=clear RX, [2]=clear TX)
//   0x0C LCR (RW: reset 8'h03 = 8N1, [7]=DLAB)
//   0x10 MCR (RW: [4]=LOOP)
//   0x14 LSR (RO: [0]=DR, [1]=OE W-clears on read, [5]=THRE, [6]=TEMT)
//   0x18 MSR (RO: 32'h0)
//   0x1C SCR (RW: 8-bit scratch)
//
// SV-2012 subset rules:
//   - Active-high synchronous reset (rst) on control/architectural FFs only.
//   - No reset on wide pure-datapath shift/payload FFs.
//   - No '/' or '%', explicit default: in case statements.

module magen_v_apb_uart #(
  parameter bit SIM_INSTANT_TX = 1'b0
) (
  input  logic                clk,
  input  logic                rst,

  /* verilator lint_off UNUSEDSIGNAL */
  input  ahb5_pkg::apb_m2s_t  apb_m2s_i,
  /* verilator lint_on UNUSEDSIGNAL */
  output ahb5_pkg::apb_s2m_t  apb_s2m_o,

  output logic                uart_tx_o,
  input  logic                uart_rx_i,

  output logic                irq_rx_o,
  output logic                irq_tx_o,
  output logic                irq_ovr_o,
  output logic                irq_comb_o
`ifndef SYNTHESIS
`ifdef SIM_TRACE
  , output logic              char_valid_o
  , output logic [7:0]        char_o
`endif
`endif
);

  // Architectural NS16550A registers
  logic [7:0]  dll_q;
  logic [7:0]  dlm_q;
  logic [2:0]  ier_q;       // [2]=ELSI, [1]=ETBEI, [0]=ERBFI
  logic [7:0]  lcr_q;       // [7]=DLAB, reset 8'h03 (8N1)
  logic [7:0]  mcr_q;       // [4]=LOOP
  logic [7:0]  scr_q;

  logic        rx_dr_q;     // LSR[0]: Data Ready
  logic        rx_oe_q;     // LSR[1]: Overrun Error (cleared on LSR read)
  logic [7:0]  rx_data_q;   // Unreset datapath payload
  logic        tx_int_q;    // Pending THR-empty interrupt latch

  // TX serial shifter state
  logic        tx_busy_q;
  logic [3:0]  tx_bit_cnt_q;
  logic [15:0] tx_div_cnt_q;
  logic [8:0]  tx_shift_q;  // {stop(1), data[7:0]}
  logic        tx_line_q;

  // RX serial receiver state
  logic        rx_active_q;
  logic        rx_prev_q;
  logic [3:0]  rx_bit_cnt_q;
  logic [15:0] rx_div_cnt_q;
  logic [7:0]  rx_shift_q;  // Unreset datapath payload

  logic [15:0] raw_div;
  logic [15:0] eff_div;
  logic        rx_in;
  logic        dlab;

  assign raw_div = {dlm_q, dll_q};
  assign eff_div = (raw_div < 16'd16) ? 16'd16 : raw_div;
  assign rx_in   = mcr_q[4] ? tx_line_q : uart_rx_i;
  assign dlab    = lcr_q[7];

  // APB4 decode (word-aligned, reg-shift=2)
  logic        apb_acc;
  logic        apb_wr;
  logic        apb_rd;
  logic [11:0] off12;
  logic        tx_thre;
  logic        tx_temt;

  // Interrupt status and IIR encoding
  logic        irq_ovr_pend;
  logic        irq_rx_pend;
  logic        irq_tx_pend;
  logic [3:0]  iir_id;

  assign apb_acc = apb_m2s_i.psel && apb_m2s_i.penable;
  assign apb_wr  = apb_acc && apb_m2s_i.pwrite;
  assign apb_rd  = apb_acc && (!apb_m2s_i.pwrite);
  assign off12   = {apb_m2s_i.paddr[11:2], 2'b00};

  assign tx_thre = SIM_INSTANT_TX ? 1'b1 : (!tx_busy_q);
  assign tx_temt = SIM_INSTANT_TX ? 1'b1 : (!tx_busy_q);

  assign irq_ovr_pend = ier_q[2] && rx_oe_q;
  assign irq_rx_pend  = ier_q[0] && rx_dr_q;
  assign irq_tx_pend  = ier_q[1] && tx_int_q;

  always_comb begin
    if (irq_ovr_pend) begin
      iir_id = 4'b0110; // LSR overrun (id=011, pend=0)
    end else if (irq_rx_pend) begin
      iir_id = 4'b0100; // RX data available (id=010, pend=0)
    end else if (irq_tx_pend) begin
      iir_id = 4'b0010; // THR empty (id=001, pend=0)
    end else begin
      iir_id = 4'b0001; // No interrupt pending (pend=1)
    end
  end

  always_comb begin
    apb_s2m_o.pready  = 1'b1;
    apb_s2m_o.pslverr = 1'b0;
    apb_s2m_o.prdata  = 32'h0000_0000;

    case (off12)
      12'h000: apb_s2m_o.prdata = {24'h0, dlab ? dll_q : rx_data_q};
      12'h004: apb_s2m_o.prdata = {24'h0, dlab ? dlm_q : {5'd0, ier_q}};
      12'h008: apb_s2m_o.prdata = {28'h0, iir_id};
      12'h00C: apb_s2m_o.prdata = {24'h0, lcr_q};
      12'h010: apb_s2m_o.prdata = {24'h0, mcr_q};
      12'h014: apb_s2m_o.prdata = {24'h0, 1'b0, tx_temt, tx_thre, 3'b000, rx_oe_q, rx_dr_q};
      12'h018: apb_s2m_o.prdata = 32'h0000_0000; // MSR
      12'h01C: apb_s2m_o.prdata = {24'h0, scr_q};
      default: apb_s2m_o.prdata = 32'h0000_0000;
    endcase
  end

  always_ff @(posedge clk) begin
    if (rst) begin
      dll_q        <= 8'h10;
      dlm_q        <= 8'h00;
      ier_q        <= 3'b000;
      lcr_q        <= 8'h03;
      mcr_q        <= 8'h00;
      scr_q        <= 8'h00;
      rx_dr_q      <= 1'b0;
      rx_oe_q      <= 1'b0;
      tx_int_q     <= 1'b1;
      tx_busy_q    <= 1'b0;
      tx_bit_cnt_q <= 4'd0;
      tx_div_cnt_q <= 16'd0;
      tx_shift_q   <= 9'h1FF;
      tx_line_q    <= 1'b1;
      rx_active_q  <= 1'b0;
      rx_prev_q    <= 1'b1;
      rx_bit_cnt_q <= 4'd0;
      rx_div_cnt_q <= 16'd0;
`ifndef SYNTHESIS
`ifdef SIM_TRACE
      char_valid_o <= 1'b0;
      char_o       <= 8'h00;
`endif
`endif
    end else begin
      rx_prev_q <= rx_in;

`ifndef SYNTHESIS
`ifdef SIM_TRACE
      char_valid_o <= 1'b0;
`endif
`endif

      // 1. Serial TX Shifter (1 start + 8 data + 1 stop)
      if (tx_busy_q) begin
        if (tx_div_cnt_q == 16'd0) begin
          if (tx_bit_cnt_q == 4'd9) begin
            tx_busy_q <= 1'b0;
            tx_line_q <= 1'b1;
            if (!SIM_INSTANT_TX) begin
              tx_int_q <= 1'b1;
            end
          end else begin
            tx_shift_q   <= {1'b1, tx_shift_q[8:1]};
            tx_line_q    <= tx_shift_q[0];
            tx_bit_cnt_q <= tx_bit_cnt_q + 4'd1;
            tx_div_cnt_q <= eff_div - 16'd1;
          end
        end else begin
          tx_div_cnt_q <= tx_div_cnt_q - 16'd1;
        end
      end

      // 2. Serial RX Receiver (start-bit detect + midpoint sampling)
      if (!rx_active_q) begin
        if (rx_prev_q && (!rx_in)) begin
          rx_active_q  <= 1'b1;
          rx_bit_cnt_q <= 4'd0;
          rx_div_cnt_q <= {1'b0, eff_div[15:1]};
        end
      end else begin
        if (rx_div_cnt_q == 16'd0) begin
          if (rx_bit_cnt_q == 4'd0) begin
            if (!rx_in) begin
              rx_bit_cnt_q <= 4'd1;
              rx_div_cnt_q <= eff_div - 16'd1;
            end else begin
              rx_active_q <= 1'b0;
            end
          end else if (rx_bit_cnt_q <= 4'd8) begin
            rx_shift_q   <= {rx_in, rx_shift_q[7:1]};
            rx_bit_cnt_q <= rx_bit_cnt_q + 4'd1;
            rx_div_cnt_q <= eff_div - 16'd1;
          end else begin
            rx_active_q <= 1'b0;
            if (rx_dr_q) begin
              rx_oe_q <= 1'b1;
            end else begin
              rx_data_q <= rx_shift_q;
              rx_dr_q   <= 1'b1;
            end
          end
        end else begin
          rx_div_cnt_q <= rx_div_cnt_q - 16'd1;
        end
      end

      // 3. APB Read Side Effects
      if (apb_rd) begin
        case (off12)
          12'h000: begin
            if (!dlab) begin
              rx_dr_q <= 1'b0; // Reading RBR clears DR
            end
          end
          12'h008: begin
            if ((!irq_ovr_pend) && (!irq_rx_pend) && irq_tx_pend) begin
              tx_int_q <= 1'b0; // Reading IIR clears THRE interrupt
            end
          end
          12'h014: begin
            rx_oe_q <= 1'b0; // Reading LSR clears OE
          end
          default: begin
          end
        endcase
      end

      // 4. APB Writes (writes to RO LSR/MSR ignored)
      if (apb_wr && apb_m2s_i.pstrb[0]) begin
        case (off12)
          12'h000: begin
            if (dlab) begin
              dll_q <= apb_m2s_i.pwdata[7:0];
            end else begin
`ifndef SYNTHESIS
`ifdef SIM_TRACE
              char_valid_o <= 1'b1;
              char_o       <= apb_m2s_i.pwdata[7:0];
`endif
`endif
              if (SIM_INSTANT_TX) begin
                tx_int_q <= 1'b1;
                if (!tx_busy_q) begin
                  tx_busy_q    <= 1'b1;
                  tx_bit_cnt_q <= 4'd0;
                  tx_div_cnt_q <= eff_div - 16'd1;
                  tx_shift_q   <= {1'b1, apb_m2s_i.pwdata[7:0]};
                  tx_line_q    <= 1'b0;
                end
              end else begin
                tx_int_q <= 1'b0;
                if (!tx_busy_q) begin
                  tx_busy_q    <= 1'b1;
                  tx_bit_cnt_q <= 4'd0;
                  tx_div_cnt_q <= eff_div - 16'd1;
                  tx_shift_q   <= {1'b1, apb_m2s_i.pwdata[7:0]};
                  tx_line_q    <= 1'b0;
                end
              end
            end
          end
          12'h004: begin
            if (dlab) begin
              dlm_q <= apb_m2s_i.pwdata[7:0];
            end else begin
              ier_q <= apb_m2s_i.pwdata[2:0];
              if (apb_m2s_i.pwdata[1] && (!ier_q[1]) && tx_thre) begin
                tx_int_q <= 1'b1;
              end
            end
          end
          12'h008: begin // FCR
            if (apb_m2s_i.pwdata[1]) begin
              rx_dr_q <= 1'b0;
              rx_oe_q <= 1'b0;
            end
            if (apb_m2s_i.pwdata[2]) begin
              tx_busy_q <= 1'b0;
              tx_line_q <= 1'b1;
              tx_int_q  <= 1'b1;
            end
          end
          12'h00C: lcr_q <= apb_m2s_i.pwdata[7:0];
          12'h010: mcr_q <= apb_m2s_i.pwdata[7:0];
          12'h01C: scr_q <= apb_m2s_i.pwdata[7:0];
          default: begin
          end
        endcase
      end
    end
  end

  assign uart_tx_o  = tx_line_q;
  assign irq_rx_o   = irq_rx_pend;
  assign irq_tx_o   = irq_tx_pend;
  assign irq_ovr_o  = irq_ovr_pend;
  assign irq_comb_o = irq_ovr_pend | irq_rx_pend | irq_tx_pend;

endmodule
