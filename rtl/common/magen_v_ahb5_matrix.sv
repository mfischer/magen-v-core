// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// 3-Master x N-Slave HNONSEC-aware AHB5 Bus Matrix (flat memory map):
//   Masters: 0 = C-AHB5 (Code), 1 = S-AHB5 (System), 2 = Debug Master
//   Slaves : 0 = Code SRAM (0x0000_0000..0x0FFF_FFFF)
//            1 = Data SRAM (0x2000_0000..0x2FFF_FFFF)
//            2 = Peripherals / WPP / WMP / CLINT / CLIC / PLIC (0x4000_0000..0x4FFF_FFFF)
//            3 = Ext / AXI4 Slot (0x6000_0000..0x6FFF_FFFF if EXT_SLAVE_EN=1)
//            4 = Internal Default Error Slave (2-cycle AHB5 ERROR)
//
// Features input-stage holding registers for 0-bubble uncontended operation,
// round-robin per-slave arbitration with HMASTLOCK support, and strict
// FF-based HREADY paths (zero combinational loops).
//
// SV-2012 subset rules:
//   - Active-high synchronous reset (rst).
//   - No unpacked struct ports, no '{...} patterns, explicit default: in case.

module magen_v_ahb5_matrix #(
  parameter bit EXT_SLAVE_EN = 1'b0
) (
  input  logic                clk,
  input  logic                rst,

  // Master 0: C-AHB5
  input  ahb5_pkg::ahb5_m2s_t cahb_m2s_i,
  output ahb5_pkg::ahb5_s2m_t cahb_s2m_o,

  // Master 1: S-AHB5
  input  ahb5_pkg::ahb5_m2s_t sahb_m2s_i,
  output ahb5_pkg::ahb5_s2m_t sahb_s2m_o,

  // Master 2: Debug Module SBA AHB5
  input  ahb5_pkg::ahb5_m2s_t sba_m2s_i,
  output ahb5_pkg::ahb5_s2m_t sba_s2m_o,

  // Slave 0: Code SRAM / WMP
  output ahb5_pkg::ahb5_m2s_t code_m2s_o,
  output logic                code_hsel_o,
  input  ahb5_pkg::ahb5_s2m_t code_s2m_i,

  // Slave 1: Data SRAM / WMP
  output ahb5_pkg::ahb5_m2s_t data_m2s_o,
  output logic                data_hsel_o,
  input  ahb5_pkg::ahb5_s2m_t data_s2m_i,

  // Slave 2: APB Peripherals / WPP / WMP Regs
  output ahb5_pkg::ahb5_m2s_t periph_m2s_o,
  output logic                periph_hsel_o,
  input  ahb5_pkg::ahb5_s2m_t periph_s2m_i,

  // Slave 3: External / AXI4 Slot
  output ahb5_pkg::ahb5_m2s_t ext_m2s_o,
  output logic                ext_hsel_o,
  input  ahb5_pkg::ahb5_s2m_t ext_s2m_i
);

  import ahb5_pkg::AHB5_M2S_IDLE;
  import ahb5_pkg::AHB5_S2M_IDLE;
  import ahb5_pkg::AHB_RESP_ERROR;
  import ahb5_pkg::AHB_RESP_OKAY;
  import ahb5_pkg::ahb5_is_active;
  import ahb5_pkg::ahb5_m2s_t;
  import ahb5_pkg::ahb5_s2m_t;

  localparam int unsigned NUM_MASTERS = 3;
  localparam int unsigned NUM_SLAVES  = 5; // 0..3 external, 4 internal default error slave

  localparam logic [2:0] SLV_CODE   = 3'd0;
  localparam logic [2:0] SLV_DATA   = 3'd1;
  localparam logic [2:0] SLV_PERIPH = 3'd2;
  localparam logic [2:0] SLV_EXT    = 3'd3;
  localparam logic [2:0] SLV_ERR    = 3'd4;
  localparam logic [2:0] SLV_NONE   = 3'd7;

  localparam logic [1:0] MSTR_NONE  = 2'd3;

  // Address decoder (top nibble [31:28])
  function automatic logic [2:0] decode_slave(input logic [3:0] addr_top4);
    case (addr_top4)
      4'h0:    return SLV_CODE;
      4'h2:    return SLV_DATA;
      4'h4:    return SLV_PERIPH;
      4'h6:    return EXT_SLAVE_EN ? SLV_EXT : SLV_ERR;
      default: return SLV_ERR;
    endcase
  endfunction

  // Collect master/slave channels into internal arrays
  ahb5_m2s_t m_m2s [0:NUM_MASTERS-1];
  ahb5_s2m_t m_s2m [0:NUM_MASTERS-1];
  ahb5_s2m_t s_s2m [0:NUM_SLAVES-1];
  /* verilator lint_off UNUSEDSIGNAL */
  ahb5_m2s_t s_m2s [0:NUM_SLAVES-1];
  /* verilator lint_on UNUSEDSIGNAL */
  logic      s_hsel[0:NUM_SLAVES-1];

  assign m_m2s[0] = cahb_m2s_i;
  assign m_m2s[1] = sahb_m2s_i;
  assign m_m2s[2] = sba_m2s_i;

  assign cahb_s2m_o = m_s2m[0];
  assign sahb_s2m_o = m_s2m[1];
  assign sba_s2m_o  = m_s2m[2];

  // -------------------------------------------------------------------------
  // Internal Default Error Slave (SLV_ERR = 4) - 2-cycle AMBA AHB5 ERROR
  // -------------------------------------------------------------------------
  typedef enum logic [1:0] {
    ERR_IDLE = 2'd0,
    ERR_CYC1 = 2'd1,
    ERR_CYC2 = 2'd2
  } err_state_e;

  err_state_e err_state_q;
  ahb5_s2m_t  err_s2m;

  always_comb begin
    err_s2m.hrdata  = 32'h0000_0000;
    err_s2m.hexokay = 1'b0;
    case (err_state_q)
      ERR_CYC1: begin
        err_s2m.hready = 1'b0;
        err_s2m.hresp  = AHB_RESP_ERROR;
      end
      ERR_CYC2: begin
        err_s2m.hready = 1'b1;
        err_s2m.hresp  = AHB_RESP_ERROR;
      end
      default: begin
        err_s2m.hready = 1'b1;
        err_s2m.hresp  = AHB_RESP_OKAY;
      end
    endcase
  end

  always_ff @(posedge clk) begin
    if (rst) begin
      err_state_q <= ERR_IDLE;
    end else begin
      if (err_state_q == ERR_CYC1) begin
        err_state_q <= ERR_CYC2;
      end else if (s_hsel[SLV_ERR] && ahb5_is_active(s_m2s[SLV_ERR].htrans)) begin
        err_state_q <= ERR_CYC1;
      end else begin
        err_state_q <= ERR_IDLE;
      end
    end
  end

  assign s_s2m[0] = code_s2m_i;
  assign s_s2m[1] = data_s2m_i;
  assign s_s2m[2] = periph_s2m_i;
  assign s_s2m[3] = ext_s2m_i;
  assign s_s2m[4] = err_s2m;

  // -------------------------------------------------------------------------
  // Per-Master Holding Registers & Data-Phase Slave Trackers
  // -------------------------------------------------------------------------
  logic      hold_valid_q  [0:NUM_MASTERS-1];
  ahb5_m2s_t hold_m2s_q    [0:NUM_MASTERS-1];
  logic [2:0] hold_slv_q   [0:NUM_MASTERS-1];
  logic [2:0] m_data_slv_q [0:NUM_MASTERS-1];

  // Per-Slave Arbiters & Data-Phase Master Trackers
  logic [1:0] rr_prio_q    [0:NUM_SLAVES-1];
  logic [1:0] s_data_m_q   [0:NUM_SLAVES-1];
  logic       s_locked_q   [0:NUM_SLAVES-1];
  logic [1:0] s_lock_m_q   [0:NUM_SLAVES-1];

  // Master response routing (purely from FFs + slave hready/hrdata)
  always_comb begin
    for (int m = 0; m < NUM_MASTERS; m++) begin
      if (hold_valid_q[m]) begin
        m_s2m[m].hrdata  = 32'h0000_0000;
        m_s2m[m].hready  = 1'b0;
        m_s2m[m].hresp   = AHB_RESP_OKAY;
        m_s2m[m].hexokay = 1'b0;
      end else if (m_data_slv_q[m] < NUM_SLAVES[2:0]) begin
        m_s2m[m] = s_s2m[m_data_slv_q[m]];
      end else begin
        m_s2m[m] = AHB5_S2M_IDLE;
      end
    end
  end

  // Combinational arbitration & routing
  logic       req_valid    [0:NUM_MASTERS-1];
  ahb5_m2s_t  req_m2s      [0:NUM_MASTERS-1];
  logic [2:0] req_slv      [0:NUM_MASTERS-1];
  logic       m_accepted   [0:NUM_MASTERS-1];

  logic       s_grant_v    [0:NUM_SLAVES-1];
  logic [1:0] s_grant_m    [0:NUM_SLAVES-1];

  always_comb begin
    logic [1:0] m_try;
    logic [1:0] rr_base;
    logic [2:0] s_idx3;

    m_try   = 2'd0;
    rr_base = 2'd0;
    s_idx3  = 3'd0;

    // 1. Determine active address phase request for each master
    for (int m = 0; m < NUM_MASTERS; m++) begin
      m_accepted[m] = 1'b0;
      if (hold_valid_q[m]) begin
        req_valid[m] = 1'b1;
        req_m2s[m]   = hold_m2s_q[m];
        req_slv[m]   = hold_slv_q[m];
      end else if (m_s2m[m].hready && ahb5_is_active(m_m2s[m].htrans)) begin
        req_valid[m] = 1'b1;
        req_m2s[m]   = m_m2s[m];
        req_slv[m]   = decode_slave(m_m2s[m].haddr[31:28]);
      end else begin
        req_valid[m] = 1'b0;
        req_m2s[m]   = AHB5_M2S_IDLE;
        req_slv[m]   = SLV_NONE;
      end
    end

    // 2. Arbitrate each slave independently (round-robin + HMASTLOCK)
    for (int s = 0; s < NUM_SLAVES; s++) begin
      s_idx3       = s[2:0];
      s_grant_v[s] = 1'b0;
      s_grant_m[s] = 2'd0;

      if (s_locked_q[s] && req_valid[s_lock_m_q[s]] && (req_slv[s_lock_m_q[s]] == s_idx3)) begin
        s_grant_v[s] = 1'b1;
        s_grant_m[s] = s_lock_m_q[s];
      end else begin
        rr_base = rr_prio_q[s];
        for (int k = 0; k < NUM_MASTERS; k++) begin
          // Wrap mod 3 without / or %
          case (rr_base)
            2'd0:    m_try = (k == 0) ? 2'd0 : ((k == 1) ? 2'd1 : 2'd2);
            2'd1:    m_try = (k == 0) ? 2'd1 : ((k == 1) ? 2'd2 : 2'd0);
            default: m_try = (k == 0) ? 2'd2 : ((k == 1) ? 2'd0 : 2'd1);
          endcase
          if (!s_grant_v[s] && req_valid[m_try] && (req_slv[m_try] == s_idx3)) begin
            s_grant_v[s] = 1'b1;
            s_grant_m[s] = m_try;
          end
        end
      end

      // 3. Drive slave address phase from winning master, hwdata from data phase master
      if (s_grant_v[s]) begin
        s_hsel[s] = 1'b1;
        s_m2s[s]  = req_m2s[s_grant_m[s]];
        if (s_s2m[s].hready) begin
          m_accepted[s_grant_m[s]] = 1'b1;
        end
      end else begin
        s_hsel[s] = 1'b0;
        s_m2s[s]  = AHB5_M2S_IDLE;
      end

      if (s_data_m_q[s] < NUM_MASTERS[1:0]) begin
        s_m2s[s].hwdata = m_m2s[s_data_m_q[s]].hwdata;
      end else begin
        s_m2s[s].hwdata = 32'h0000_0000;
      end
    end
  end

  assign code_m2s_o   = s_m2s[0];
  assign code_hsel_o  = s_hsel[0];
  assign data_m2s_o   = s_m2s[1];
  assign data_hsel_o  = s_hsel[1];
  assign periph_m2s_o = s_m2s[2];
  assign periph_hsel_o = s_hsel[2];
  assign ext_m2s_o    = EXT_SLAVE_EN ? s_m2s[3] : AHB5_M2S_IDLE;
  assign ext_hsel_o   = EXT_SLAVE_EN ? s_hsel[3] : 1'b0;

  // -------------------------------------------------------------------------
  // Sequential State Updates
  // -------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      for (int m = 0; m < NUM_MASTERS; m++) begin
        hold_valid_q[m] <= 1'b0;
        hold_slv_q[m]   <= SLV_NONE;
        m_data_slv_q[m] <= SLV_NONE;
      end
      for (int s = 0; s < NUM_SLAVES; s++) begin
        rr_prio_q[s]  <= 2'd0;
        s_data_m_q[s] <= MSTR_NONE;
        s_locked_q[s] <= 1'b0;
        s_lock_m_q[s] <= 2'd0;
      end
    end else begin
      for (int m = 0; m < NUM_MASTERS; m++) begin
        if (hold_valid_q[m]) begin
          if (m_accepted[m]) begin
            hold_valid_q[m] <= 1'b0;
            m_data_slv_q[m] <= hold_slv_q[m];
          end
        end else if (m_s2m[m].hready) begin
          if (ahb5_is_active(m_m2s[m].htrans)) begin
            if (m_accepted[m]) begin
              m_data_slv_q[m] <= req_slv[m];
            end else begin
              hold_valid_q[m] <= 1'b1;
              hold_slv_q[m]   <= req_slv[m];
              m_data_slv_q[m] <= SLV_NONE;
            end
          end else begin
            m_data_slv_q[m] <= SLV_NONE;
          end
        end
      end

      for (int s = 0; s < NUM_SLAVES; s++) begin
        if (s_s2m[s].hready) begin
          if (s_grant_v[s]) begin
            s_data_m_q[s] <= s_grant_m[s];
            s_locked_q[s] <= req_m2s[s_grant_m[s]].hmastlock;
            s_lock_m_q[s] <= s_grant_m[s];
            // Advance round-robin pointer mod 3
            case (s_grant_m[s])
              2'd0:    rr_prio_q[s] <= 2'd1;
              2'd1:    rr_prio_q[s] <= 2'd2;
              default: rr_prio_q[s] <= 2'd0;
            endcase
          end else begin
            s_data_m_q[s] <= MSTR_NONE;
            s_locked_q[s] <= 1'b0;
          end
        end
      end
    end
  end

  // Pure datapath holding register (unreset)
  always_ff @(posedge clk) begin
    for (int m = 0; m < NUM_MASTERS; m++) begin
      if (!hold_valid_q[m] && m_s2m[m].hready &&
          ahb5_is_active(m_m2s[m].htrans) && !m_accepted[m]) begin
        hold_m2s_q[m] <= m_m2s[m];
      end
    end
  end

endmodule
