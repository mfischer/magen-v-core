// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// AHB5-to-APB4 Peripheral Bus Bridge.
// Converts 32-bit AHB5 transfers to APB4 SETUP + ACCESS phases with registered
// HREADY (zero combinational loop), PPROT[2:0] forwarding ({Instr, NS, Priv}),
// PSTRB byte enables, and 2-cycle AMBA AHB5 ERROR propagation on PSLVERR.
//
// SV-2012 subset rules:
//   - Active-high synchronous reset (rst) on control/FSM FFs only.
//   - No reset on wide pure-datapath payload FFs (pwdata_q, hrdata_q).
//   - Explicit default: in case, defaults at top of always_comb.

module magen_v_ahb5_to_apb (
  input  logic                clk,
  input  logic                rst,

  // AHB5 Slave Port
  /* verilator lint_off UNUSEDSIGNAL */
  input  ahb5_pkg::ahb5_m2s_t ahb_m2s_i,
  /* verilator lint_on UNUSEDSIGNAL */
  input  logic                hsel_i,
  output ahb5_pkg::ahb5_s2m_t ahb_s2m_o,

  // APB4 Master Port
  output ahb5_pkg::apb_m2s_t  apb_m2s_o,
  input  ahb5_pkg::apb_s2m_t  apb_s2m_i
);

  import ahb5_pkg::AHB_RESP_ERROR;
  import ahb5_pkg::AHB_RESP_OKAY;
  import ahb5_pkg::ahb5_byte_strobes;
  import ahb5_pkg::ahb5_is_active;

  typedef enum logic [2:0] {
    APB_ST_IDLE   = 3'd0,
    APB_ST_SETUP  = 3'd1,
    APB_ST_ACCESS = 3'd2,
    APB_ST_RESP   = 3'd3,
    APB_ST_ERR1   = 3'd4,
    APB_ST_ERR2   = 3'd5
  } apb_br_state_e;

  apb_br_state_e state_q, state_d;

  logic [31:0] paddr_q;
  logic        pwrite_q;
  logic [2:0]  pprot_q;
  logic [3:0]  pstrb_q;

  // Pure-datapath payload FFs (unreset)
  logic [31:0] pwdata_q;
  logic [31:0] hrdata_q;

  logic        ahb_hready;
  logic        ahb_accept;

  assign ahb_hready = (state_q == APB_ST_IDLE) ||
                      (state_q == APB_ST_RESP) ||
                      (state_q == APB_ST_ERR2);
  assign ahb_accept = hsel_i && ahb5_is_active(ahb_m2s_i.htrans) && ahb_hready;

  always_comb begin
    state_d = state_q;
    case (state_q)
      APB_ST_IDLE,
      APB_ST_RESP,
      APB_ST_ERR2: begin
        if (ahb_accept) begin
          state_d = APB_ST_SETUP;
        end else begin
          state_d = APB_ST_IDLE;
        end
      end
      APB_ST_SETUP: begin
        state_d = APB_ST_ACCESS;
      end
      APB_ST_ACCESS: begin
        if (apb_s2m_i.pready) begin
          state_d = apb_s2m_i.pslverr ? APB_ST_ERR1 : APB_ST_RESP;
        end
      end
      APB_ST_ERR1: begin
        state_d = APB_ST_ERR2;
      end
      default: begin
        state_d = APB_ST_IDLE;
      end
    endcase
  end

  always_ff @(posedge clk) begin
    if (rst) begin
      state_q  <= APB_ST_IDLE;
      paddr_q  <= 32'h0000_0000;
      pwrite_q <= 1'b0;
      pprot_q  <= 3'b000;
      pstrb_q  <= 4'b0000;
    end else begin
      state_q <= state_d;
      if (ahb_accept) begin
        paddr_q  <= {ahb_m2s_i.haddr[31:2], 2'b00};
        pwrite_q <= ahb_m2s_i.hwrite;
        pprot_q  <= {~ahb_m2s_i.hprot[0], ahb_m2s_i.hnonsec, ahb_m2s_i.hprot[1]};
        pstrb_q  <= ahb_m2s_i.hwrite ?
                    ahb5_byte_strobes(ahb_m2s_i.haddr[1:0], ahb_m2s_i.hsize) : 4'b0000;
      end
    end
  end

  // Pure-datapath payload FFs (unreset)
  always_ff @(posedge clk) begin
    if (state_q == APB_ST_SETUP) begin
      pwdata_q <= ahb_m2s_i.hwdata;
    end
    if ((state_q == APB_ST_ACCESS) && apb_s2m_i.pready) begin
      hrdata_q <= apb_s2m_i.prdata;
    end
  end

  // APB4 Master Outputs
  always_comb begin
    apb_m2s_o.paddr   = paddr_q;
    apb_m2s_o.psel    = (state_q == APB_ST_SETUP) || (state_q == APB_ST_ACCESS);
    apb_m2s_o.penable = (state_q == APB_ST_ACCESS);
    apb_m2s_o.pwrite  = pwrite_q;
    apb_m2s_o.pprot   = pprot_q;
    apb_m2s_o.pstrb   = pstrb_q;
    apb_m2s_o.pwdata  = (state_q == APB_ST_SETUP) ?
                        (pwrite_q ? ahb_m2s_i.hwdata : 32'h0000_0000) :
                        (pwrite_q ? pwdata_q : 32'h0000_0000);
  end

  // AHB5 Slave Outputs
  always_comb begin
    ahb_s2m_o.hready  = ahb_hready;
    ahb_s2m_o.hresp   = ((state_q == APB_ST_ERR1) || (state_q == APB_ST_ERR2)) ?
                        AHB_RESP_ERROR : AHB_RESP_OKAY;
    ahb_s2m_o.hrdata  = (state_q == APB_ST_RESP) ? hrdata_q : 32'h0000_0000;
    ahb_s2m_o.hexokay = 1'b1;
  end

endmodule
