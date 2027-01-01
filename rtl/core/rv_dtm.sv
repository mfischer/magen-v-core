// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// RISC-V JTAG Debug Transport Module (DTM) per Debug Spec 0.13.2:
//   - Single clk domain with 2-FF oversampling of tck_i, tms_i, tdi_i,
//     and trst_n_i (zero tck clock domain, zero async reset).
//   - Full IEEE 1149.1 16-state JTAG TAP FSM.
//   - 5-bit IR: BYPASS (5'h1F), IDCODE (5'h01), DTMCS (5'h10), DMI (5'h11).
//   - DTMCS (version=1, abits=7, idle=1, dmistat, dmireset, dmihardreset).
//   - DMI (41-bit: addr[40:34], data[33:2], op[1:0]; 0=NOP, 1=RD, 2=WR).
//
// SV-2012 subset rules:
//   - Active-high synchronous reset (rst).
//   - Explicit default: in every case, full defaults at top of always_comb.
//   - No wildcard imports, no wire, no '{...} patterns, no / or %.

module rv_dtm #(
  parameter logic [31:0] IDCODE_VAL = 32'h1000_0001
) (
  input  logic        clk,
  input  logic        rst,

  // External JTAG Pins (oversampled on clk)
  input  logic        tck_i,
  input  logic        tms_i,
  input  logic        tdi_i,
  input  logic        trst_n_i,
  output logic        tdo_o,

  // DMI Master Interface (single clk domain)
  output logic        dmi_req_o,
  output logic        dmi_wr_o,
  output logic [6:0]  dmi_addr_o,
  output logic [31:0] dmi_wdata_o,
  input  logic        dmi_ready_i,
  input  logic [31:0] dmi_rdata_i,
  input  logic [1:0]  dmi_resp_i
);

  // 5-bit JTAG IR opcodes
  localparam logic [4:0] IR_IDCODE = 5'h01;
  localparam logic [4:0] IR_DTMCS  = 5'h10;
  localparam logic [4:0] IR_DMI    = 5'h11;
  localparam logic [4:0] IR_BYPASS = 5'h1F;

  // DTMCS static fields (Debug Spec 0.13.2)
  localparam logic [3:0] DTMCS_VERSION = 4'd1;
  localparam logic [5:0] DTMCS_ABITS   = 6'd7;
  localparam logic [2:0] DTMCS_IDLE    = 3'd1;

  // DMI operations & response codes
  localparam logic [1:0] DMI_OP_RD     = 2'd1;
  localparam logic [1:0] DMI_OP_WR     = 2'd2;
  localparam logic [1:0] DMI_RESP_OK   = 2'd0;
  localparam logic [1:0] DMI_RESP_BUSY = 2'd3;

  // IEEE 1149.1 16-state JTAG TAP FSM
  typedef enum logic [3:0] {
    TAP_TLR       = 4'h0,
    TAP_RTI       = 4'h1,
    TAP_SEL_DR    = 4'h2,
    TAP_CAP_DR    = 4'h3,
    TAP_SHIFT_DR  = 4'h4,
    TAP_EXIT1_DR  = 4'h5,
    TAP_PAUSE_DR  = 4'h6,
    TAP_EXIT2_DR  = 4'h7,
    TAP_UPDATE_DR = 4'h8,
    TAP_SEL_IR    = 4'h9,
    TAP_CAP_IR    = 4'hA,
    TAP_SHIFT_IR  = 4'hB,
    TAP_EXIT1_IR  = 4'hC,
    TAP_PAUSE_IR  = 4'hD,
    TAP_EXIT2_IR  = 4'hE,
    TAP_UPDATE_IR = 4'hF
  } tap_state_e;

  // 2-FF input synchronizers + TCK edge detector
  logic [1:0] tck_sync_q;
  logic       tck_prev_q;
  logic [1:0] tms_sync_q;
  logic [1:0] tdi_sync_q;
  logic [1:0] trst_n_sync_q;

  logic tck_rise;
  logic tck_fall;
  logic tms_s;
  logic tdi_s;
  logic trst_n_s;

  // TAP, IR, and DR shift registers
  tap_state_e  tap_state_q;
  tap_state_e  tap_state_d;
  logic [4:0]  ir_q;
  logic [4:0]  ir_sh_q;
  logic        bypass_sh_q;
  logic [31:0] idcode_sh_q;
  logic [31:0] dtmcs_sh_q;
  logic [40:0] dmi_sh_q;
  logic        tdo_q;

  // DMI transaction state
  logic        dmi_req_q;
  logic        dmi_busy_q;
  logic        dmi_wr_q;
  logic [6:0]  dmi_addr_q;
  logic [31:0] dmi_wdata_q;
  logic [31:0] dmi_rdata_q;
  logic [1:0]  dmi_resp_q;
  logic [1:0]  sticky_stat_q;

  logic [31:0] dtmcs_val;
  logic [1:0]  dmi_cap_stat;
  logic        dr_tdo_mux;

  assign tck_rise = tck_sync_q[1] & ~tck_prev_q;
  assign tck_fall = ~tck_sync_q[1] & tck_prev_q;
  assign tms_s    = tms_sync_q[1];
  assign tdi_s    = tdi_sync_q[1];
  assign trst_n_s = trst_n_sync_q[1];

  assign tdo_o       = tdo_q;
  assign dmi_req_o   = dmi_req_q;
  assign dmi_wr_o    = dmi_wr_q;
  assign dmi_addr_o  = dmi_addr_q;
  assign dmi_wdata_o = dmi_wdata_q;

  // DTMCS read value
  assign dtmcs_val = {
    14'd0,
    1'b0,
    1'b0,
    1'b0,
    DTMCS_IDLE,
    sticky_stat_q,
    DTMCS_ABITS,
    DTMCS_VERSION
  };

  // Status returned during DMI Capture-DR
  assign dmi_cap_stat = dmi_busy_q ? DMI_RESP_BUSY :
                        ((sticky_stat_q != DMI_RESP_OK) ? sticky_stat_q : dmi_resp_q);

  // Selected DR serial output bit
  always_comb begin
    dr_tdo_mux = bypass_sh_q;
    case (ir_q)
      IR_IDCODE: dr_tdo_mux = idcode_sh_q[0];
      IR_DTMCS:  dr_tdo_mux = dtmcs_sh_q[0];
      IR_DMI:    dr_tdo_mux = dmi_sh_q[0];
      IR_BYPASS: dr_tdo_mux = bypass_sh_q;
      default:   dr_tdo_mux = bypass_sh_q;
    endcase
  end

  // Next-state logic for IEEE 1149.1 TAP FSM
  always_comb begin
    tap_state_d = tap_state_q;
    case (tap_state_q)
      TAP_TLR:       tap_state_d = tms_s ? TAP_TLR       : TAP_RTI;
      TAP_RTI:       tap_state_d = tms_s ? TAP_SEL_DR    : TAP_RTI;
      TAP_SEL_DR:    tap_state_d = tms_s ? TAP_SEL_IR    : TAP_CAP_DR;
      TAP_CAP_DR:    tap_state_d = tms_s ? TAP_EXIT1_DR  : TAP_SHIFT_DR;
      TAP_SHIFT_DR:  tap_state_d = tms_s ? TAP_EXIT1_DR  : TAP_SHIFT_DR;
      TAP_EXIT1_DR:  tap_state_d = tms_s ? TAP_UPDATE_DR : TAP_PAUSE_DR;
      TAP_PAUSE_DR:  tap_state_d = tms_s ? TAP_EXIT2_DR  : TAP_PAUSE_DR;
      TAP_EXIT2_DR:  tap_state_d = tms_s ? TAP_UPDATE_DR : TAP_SHIFT_DR;
      TAP_UPDATE_DR: tap_state_d = tms_s ? TAP_SEL_DR    : TAP_RTI;
      TAP_SEL_IR:    tap_state_d = tms_s ? TAP_TLR       : TAP_CAP_IR;
      TAP_CAP_IR:    tap_state_d = tms_s ? TAP_EXIT1_IR  : TAP_SHIFT_IR;
      TAP_SHIFT_IR:  tap_state_d = tms_s ? TAP_EXIT1_IR  : TAP_SHIFT_IR;
      TAP_EXIT1_IR:  tap_state_d = tms_s ? TAP_UPDATE_IR : TAP_PAUSE_IR;
      TAP_PAUSE_IR:  tap_state_d = tms_s ? TAP_EXIT2_IR  : TAP_PAUSE_IR;
      TAP_EXIT2_IR:  tap_state_d = tms_s ? TAP_UPDATE_IR : TAP_SHIFT_IR;
      TAP_UPDATE_IR: tap_state_d = tms_s ? TAP_SEL_DR    : TAP_RTI;
      default:       tap_state_d = TAP_TLR;
    endcase
  end

  // Synchronizers (active-high sync rst only)
  always_ff @(posedge clk) begin
    if (rst) begin
      tck_sync_q    <= 2'b00;
      tck_prev_q    <= 1'b0;
      tms_sync_q    <= 2'b11;
      tdi_sync_q    <= 2'b00;
      trst_n_sync_q <= 2'b11;
    end else begin
      tck_sync_q    <= {tck_sync_q[0], tck_i};
      tck_prev_q    <= tck_sync_q[1];
      tms_sync_q    <= {tms_sync_q[0], tms_i};
      tdi_sync_q    <= {tdi_sync_q[0], tdi_i};
      trst_n_sync_q <= {trst_n_sync_q[0], trst_n_i};
    end
  end

  // TAP, IR, DR, and DMI state machine (synchronous rst or trst_n_s==0)
  always_ff @(posedge clk) begin
    if (rst || !trst_n_s) begin
      tap_state_q   <= TAP_TLR;
      ir_q          <= IR_IDCODE;
      ir_sh_q       <= 5'b00001;
      bypass_sh_q   <= 1'b0;
      idcode_sh_q   <= IDCODE_VAL;
      dtmcs_sh_q    <= 32'd0;
      dmi_sh_q      <= 41'd0;
      tdo_q         <= 1'b0;
      dmi_req_q     <= 1'b0;
      dmi_busy_q    <= 1'b0;
      dmi_wr_q      <= 1'b0;
      dmi_addr_q    <= 7'd0;
      dmi_wdata_q   <= 32'd0;
      dmi_rdata_q   <= 32'd0;
      dmi_resp_q    <= DMI_RESP_OK;
      sticky_stat_q <= DMI_RESP_OK;
    end else begin
      // Complete in-flight DMI transaction on clk
      if (dmi_req_q && dmi_ready_i) begin
        dmi_req_q   <= 1'b0;
        dmi_busy_q  <= 1'b0;
        dmi_rdata_q <= dmi_rdata_i;
        dmi_resp_q  <= dmi_resp_i;
        if (dmi_resp_i != DMI_RESP_OK) begin
          sticky_stat_q <= dmi_resp_i;
        end
      end

      // Sample TAP transitions and shift registers on rising edge of TCK
      if (tck_rise) begin
        tap_state_q <= tap_state_d;

        case (tap_state_q)
          TAP_TLR: begin
            ir_q <= IR_IDCODE;
          end

          TAP_CAP_IR: begin
            ir_sh_q <= 5'b00001;
          end

          TAP_SHIFT_IR: begin
            ir_sh_q <= {tdi_s, ir_sh_q[4:1]};
          end

          TAP_UPDATE_IR: begin
            ir_q <= ir_sh_q;
          end

          TAP_CAP_DR: begin
            case (ir_q)
              IR_IDCODE: begin
                idcode_sh_q <= IDCODE_VAL;
              end
              IR_DTMCS: begin
                dtmcs_sh_q <= dtmcs_val;
              end
              IR_DMI: begin
                dmi_sh_q <= {dmi_addr_q, dmi_rdata_q, dmi_cap_stat};
                if (dmi_busy_q) begin
                  sticky_stat_q <= DMI_RESP_BUSY;
                end
              end
              IR_BYPASS: begin
                bypass_sh_q <= 1'b0;
              end
              default: begin
                bypass_sh_q <= 1'b0;
              end
            endcase
          end

          TAP_SHIFT_DR: begin
            case (ir_q)
              IR_IDCODE: begin
                idcode_sh_q <= {tdi_s, idcode_sh_q[31:1]};
              end
              IR_DTMCS: begin
                dtmcs_sh_q <= {tdi_s, dtmcs_sh_q[31:1]};
              end
              IR_DMI: begin
                dmi_sh_q <= {tdi_s, dmi_sh_q[40:1]};
              end
              IR_BYPASS: begin
                bypass_sh_q <= tdi_s;
              end
              default: begin
                bypass_sh_q <= tdi_s;
              end
            endcase
          end

          TAP_UPDATE_DR: begin
            case (ir_q)
              IR_DTMCS: begin
                // dmihardreset (bit 17): abort pending op and clear status
                if (dtmcs_sh_q[17]) begin
                  dmi_req_q     <= 1'b0;
                  dmi_busy_q    <= 1'b0;
                  dmi_wr_q      <= 1'b0;
                  dmi_rdata_q   <= 32'd0;
                  dmi_resp_q    <= DMI_RESP_OK;
                  sticky_stat_q <= DMI_RESP_OK;
                end else if (dtmcs_sh_q[16]) begin
                  // dmireset (bit 16): clear sticky error status
                  dmi_resp_q    <= DMI_RESP_OK;
                  sticky_stat_q <= DMI_RESP_OK;
                end
              end

              IR_DMI: begin
                if ((dmi_sh_q[1:0] == DMI_OP_RD) ||
                    (dmi_sh_q[1:0] == DMI_OP_WR)) begin
                  if (dmi_busy_q) begin
                    sticky_stat_q <= DMI_RESP_BUSY;
                  end else begin
                    dmi_req_q   <= 1'b1;
                    dmi_busy_q  <= 1'b1;
                    dmi_wr_q    <= (dmi_sh_q[1:0] == DMI_OP_WR);
                    dmi_addr_q  <= dmi_sh_q[40:34];
                    dmi_wdata_q <= dmi_sh_q[33:2];
                  end
                end
              end

              default: begin
                // No update action for IDCODE or BYPASS
              end
            endcase
          end

          default: begin
            // Hold registers in idle/pause/exit/select states
          end
        endcase
      end

      // Update TDO on falling edge of TCK per IEEE 1149.1
      if (tck_fall) begin
        if (tap_state_q == TAP_SHIFT_IR) begin
          tdo_q <= ir_sh_q[0];
        end else if (tap_state_q == TAP_SHIFT_DR) begin
          tdo_q <= dr_tdo_mux;
        end else begin
          tdo_q <= 1'b0;
        end
      end
    end
  end

endmodule
