// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// World Peripheral Protection (WPP) Controller & Flat APB4 Address Decoder.
//
// Flat 0x4000_0000..0x4007_FFFF peripheral map:
//   - 0x4000_0000 : APB Timer 0 (slot 0)
//   - 0x4000_1000 : APB Timer 1 (slot 1)
//   - 0x4001_0000 : APB GPIO 0  (slot 2)
//   - 0x4002_0000 : APB UART 0  (slot 3)
//   - 0x4004_0000 : Syscon      (Trusted WID 0 only)
//   - 0x4005_0000 : WPP Ctrl    (Trusted WID 0 only, internal)
//   - 0x4006_0000 : Code WMP    (Trusted WID 0 only)
//   - 0x4006_1000 : Data WMP    (Trusted WID 0 only)
//   - 0x4007_0000 : FI Ctrl     (Trusted WID 0 only)
//
// WPP Ctrl registers (0x4005_0000):
//   0x00 WPP_CTRL     (RW: [0]=ERR_RESP, [1]=LOCK sticky)
//   0x04 WPP_WID1_EN  (RW: [3:0] slots 0..3 delegated to WID 1)
//   0x08 WPP_USER_EN  (RW: [3:0] slots 0..3 accessible to U-mode)
//   0x0C WPP_IRQ_EN   (RW: [0]=EN)
//   0x10 WPP_IRQ_STAT (RW1C: [0]=VIO)
//   0x14 WPP_VIO_ADDR (RO: violating address)
//   0xFC DEV_ID       (RO: 32'h4D56_5005)
//
// SV-2012 subset rules:
//   - Active-high synchronous reset (rst).
//   - No unpacked struct ports, no '{...} patterns, explicit default: in case.

module magen_v_wpp (
  input  logic                clk,
  input  logic                rst,

  // Upstream APB4 from AHB5-to-APB bridge
  /* verilator lint_off UNUSEDSIGNAL */
  input  ahb5_pkg::apb_m2s_t  apb_m2s_i,
  /* verilator lint_on UNUSEDSIGNAL */
  output ahb5_pkg::apb_s2m_t  apb_s2m_o,

  // Downstream Peripheral APB4 Ports
  output ahb5_pkg::apb_m2s_t  timer0_m2s_o,
  input  ahb5_pkg::apb_s2m_t  timer0_s2m_i,

  output ahb5_pkg::apb_m2s_t  timer1_m2s_o,
  input  ahb5_pkg::apb_s2m_t  timer1_s2m_i,

  output ahb5_pkg::apb_m2s_t  gpio0_m2s_o,
  input  ahb5_pkg::apb_s2m_t  gpio0_s2m_i,

  output ahb5_pkg::apb_m2s_t  uart0_m2s_o,
  input  ahb5_pkg::apb_s2m_t  uart0_s2m_i,

  output ahb5_pkg::apb_m2s_t  syscon_m2s_o,
  input  ahb5_pkg::apb_s2m_t  syscon_s2m_i,

  output ahb5_pkg::apb_m2s_t  code_wmp_m2s_o,
  input  ahb5_pkg::apb_s2m_t  code_wmp_s2m_i,

  output ahb5_pkg::apb_m2s_t  data_wmp_m2s_o,
  input  ahb5_pkg::apb_s2m_t  data_wmp_s2m_i,

  output ahb5_pkg::apb_m2s_t  fi_ctrl_m2s_o,
  input  ahb5_pkg::apb_s2m_t  fi_ctrl_s2m_i,

  output logic                wpp_irq_o
);

  import ahb5_pkg::APB_S2M_IDLE;
  import ahb5_pkg::apb_m2s_t;

  localparam logic [31:0] WPP_DEV_ID = 32'h4D56_5005;

  // -------------------------------------------------------------------------
  // WPP Control Registers
  // -------------------------------------------------------------------------
  logic        err_resp_q;
  logic        lock_q;
  logic [3:0]  wid1_en_q;
  logic [3:0]  user_en_q;
  logic        irq_en_q;
  logic        irq_stat_q;
  logic [31:0] vio_addr_q;

  logic [16:0] page_id;
  logic        is_ns_trans;
  logic        is_priv_trans;
  logic [11:0] reg_off12;

  assign page_id       = apb_m2s_i.paddr[28:12];
  assign is_ns_trans   = apb_m2s_i.pprot[1];
  assign is_priv_trans = apb_m2s_i.pprot[0];
  assign reg_off12     = {apb_m2s_i.paddr[11:2], 2'b00};

  typedef enum logic [3:0] {
    TGT_NONE     = 4'd0,
    TGT_TIMER0   = 4'd1,
    TGT_TIMER1   = 4'd2,
    TGT_GPIO0    = 4'd3,
    TGT_UART0    = 4'd4,
    TGT_SYSCON   = 4'd5,
    TGT_WPP_CTRL = 4'd6,
    TGT_CODE_WMP = 4'd7,
    TGT_DATA_WMP = 4'd8,
    TGT_FI_CTRL  = 4'd9
  } wpp_tgt_e;

  wpp_tgt_e tgt;
  logic     access_allowed;
  logic     wpp_violation;

  function automatic logic check_slot_perm(
    input logic slot_wid1_en,
    input logic slot_user_en,
    input logic trans_ns,
    input logic trans_priv
  );
    return (trans_priv || slot_user_en) && ((!trans_ns) || slot_wid1_en);
  endfunction

  always_comb begin
    tgt            = TGT_NONE;
    access_allowed = 1'b1;

    case (page_id)
      17'h0_0000: begin // 0x4000_0000 Timer 0 (slot 0)
        tgt            = TGT_TIMER0;
        access_allowed = check_slot_perm(wid1_en_q[0], user_en_q[0], is_ns_trans, is_priv_trans);
      end
      17'h0_0001: begin // 0x4000_1000 Timer 1 (slot 1)
        tgt            = TGT_TIMER1;
        access_allowed = check_slot_perm(wid1_en_q[1], user_en_q[1], is_ns_trans, is_priv_trans);
      end
      17'h0_0010: begin // 0x4001_0000 GPIO 0 (slot 2)
        tgt            = TGT_GPIO0;
        access_allowed = check_slot_perm(wid1_en_q[2], user_en_q[2], is_ns_trans, is_priv_trans);
      end
      17'h0_0020: begin // 0x4002_0000 UART 0 (slot 3)
        tgt            = TGT_UART0;
        access_allowed = check_slot_perm(wid1_en_q[3], user_en_q[3], is_ns_trans, is_priv_trans);
      end
      17'h0_0040: begin // 0x4004_0000 Syscon (Trusted WID 0 only)
        tgt            = TGT_SYSCON;
        access_allowed = !is_ns_trans;
      end
      17'h0_0050: begin // 0x4005_0000 WPP Ctrl (Trusted WID 0 only)
        tgt            = TGT_WPP_CTRL;
        access_allowed = !is_ns_trans;
      end
      17'h0_0060: begin // 0x4006_0000 Code WMP (Trusted WID 0 only)
        tgt            = TGT_CODE_WMP;
        access_allowed = !is_ns_trans;
      end
      17'h0_0061: begin // 0x4006_1000 Data WMP (Trusted WID 0 only)
        tgt            = TGT_DATA_WMP;
        access_allowed = !is_ns_trans;
      end
      17'h0_0070: begin // 0x4007_0000 FI Ctrl (Trusted WID 0 only)
        tgt            = TGT_FI_CTRL;
        access_allowed = !is_ns_trans;
      end
      default: begin
        tgt            = TGT_NONE;
        access_allowed = 1'b1;
      end
    endcase

    wpp_violation = apb_m2s_i.psel && (!access_allowed);
  end

  function automatic apb_m2s_t route_apb(
    input apb_m2s_t up,
    input logic     en
  );
    apb_m2s_t d;
    d      = up;
    d.psel = up.psel && en;
    return d;
  endfunction

  assign timer0_m2s_o   = route_apb(apb_m2s_i, access_allowed && (tgt == TGT_TIMER0));
  assign timer1_m2s_o   = route_apb(apb_m2s_i, access_allowed && (tgt == TGT_TIMER1));
  assign gpio0_m2s_o    = route_apb(apb_m2s_i, access_allowed && (tgt == TGT_GPIO0));
  assign uart0_m2s_o    = route_apb(apb_m2s_i, access_allowed && (tgt == TGT_UART0));
  assign syscon_m2s_o   = route_apb(apb_m2s_i, access_allowed && (tgt == TGT_SYSCON));
  assign code_wmp_m2s_o = route_apb(apb_m2s_i, access_allowed && (tgt == TGT_CODE_WMP));
  assign data_wmp_m2s_o = route_apb(apb_m2s_i, access_allowed && (tgt == TGT_DATA_WMP));
  assign fi_ctrl_m2s_o  = route_apb(apb_m2s_i, access_allowed && (tgt == TGT_FI_CTRL));

  // -------------------------------------------------------------------------
  // WPP Control Read Mux & Response Mux
  // -------------------------------------------------------------------------
  logic [31:0] wpp_ctrl_rdata;

  always_comb begin
    wpp_ctrl_rdata = 32'h0000_0000;
    case (reg_off12)
      12'h000: wpp_ctrl_rdata = {30'h0, lock_q, err_resp_q};
      12'h004: wpp_ctrl_rdata = {28'h0, wid1_en_q};
      12'h008: wpp_ctrl_rdata = {28'h0, user_en_q};
      12'h00C: wpp_ctrl_rdata = {31'h0, irq_en_q};
      12'h010: wpp_ctrl_rdata = {31'h0, irq_stat_q & irq_en_q};
      12'h014: wpp_ctrl_rdata = vio_addr_q;
      12'h0FC: wpp_ctrl_rdata = WPP_DEV_ID;
      default: wpp_ctrl_rdata = 32'h0000_0000;
    endcase
  end

  always_comb begin
    apb_s2m_o = APB_S2M_IDLE;
    if (wpp_violation) begin
      apb_s2m_o.prdata  = 32'h0000_0000;
      apb_s2m_o.pready  = 1'b1;
      apb_s2m_o.pslverr = err_resp_q;
    end else begin
      case (tgt)
        TGT_TIMER0:   apb_s2m_o = timer0_s2m_i;
        TGT_TIMER1:   apb_s2m_o = timer1_s2m_i;
        TGT_GPIO0:    apb_s2m_o = gpio0_s2m_i;
        TGT_UART0:    apb_s2m_o = uart0_s2m_i;
        TGT_SYSCON:   apb_s2m_o = syscon_s2m_i;
        TGT_WPP_CTRL: begin
          apb_s2m_o.prdata  = wpp_ctrl_rdata;
          apb_s2m_o.pready  = 1'b1;
          apb_s2m_o.pslverr = 1'b0;
        end
        TGT_CODE_WMP: apb_s2m_o = code_wmp_s2m_i;
        TGT_DATA_WMP: apb_s2m_o = data_wmp_s2m_i;
        TGT_FI_CTRL:  apb_s2m_o = fi_ctrl_s2m_i;
        default:      apb_s2m_o = APB_S2M_IDLE;
      endcase
    end
  end

  // -------------------------------------------------------------------------
  // WPP Sequential Updates
  // -------------------------------------------------------------------------
  logic wpp_ctrl_wr;
  assign wpp_ctrl_wr = apb_m2s_i.psel && apb_m2s_i.penable && apb_m2s_i.pwrite &&
                       access_allowed && (tgt == TGT_WPP_CTRL);

  always_ff @(posedge clk) begin
    if (rst) begin
      err_resp_q <= 1'b0;
      lock_q     <= 1'b0;
      wid1_en_q  <= 4'h0;
      user_en_q  <= 4'h0;
      irq_en_q   <= 1'b1;
      irq_stat_q <= 1'b0;
      vio_addr_q <= 32'h0000_0000;
    end else begin
      if (wpp_violation && apb_m2s_i.penable) begin
        irq_stat_q <= 1'b1;
        vio_addr_q <= apb_m2s_i.paddr;
      end

      if (wpp_ctrl_wr && apb_m2s_i.pstrb[0]) begin
        case (reg_off12)
          12'h000: begin // WPP_CTRL
            if (!lock_q) begin
              err_resp_q <= apb_m2s_i.pwdata[0];
              if (apb_m2s_i.pwdata[1]) begin
                lock_q <= 1'b1;
              end
            end
          end
          12'h004: begin // WPP_WID1_EN
            if (!lock_q) wid1_en_q <= apb_m2s_i.pwdata[3:0];
          end
          12'h008: begin // WPP_USER_EN
            if (!lock_q) user_en_q <= apb_m2s_i.pwdata[3:0];
          end
          12'h00C: begin // WPP_IRQ_EN
            irq_en_q <= apb_m2s_i.pwdata[0];
          end
          12'h010: begin // WPP_IRQ_STAT (RW1C)
            if (apb_m2s_i.pwdata[0]) begin
              irq_stat_q <= 1'b0;
            end
          end
          default: begin
          end
        endcase
      end
    end
  end

  assign wpp_irq_o = irq_stat_q & irq_en_q;

endmodule
