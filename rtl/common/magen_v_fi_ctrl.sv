// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Fault-Injection Controller (magen_v_fi_ctrl)
// Trusted WID 0-only APB4 slave mapped at 0x4007_0000 behind magen_v_wpp.
//
// Register Map (word offsets):
//   0x00 FI_STAT        (RW/W1C): [0]=lockstep_err, [1]=ecc_dbe, [2]=ecc_sbe,
//                                 [3]=regfile_err, [4]=fsm_err, [5]=any_fatal
//   0x04 FI_CTRL        (RW):     [0]=irq_en, [1]=lockup_on_fatal,
//                                 [2]=clr_counters (W1P, self-clearing)
//   0x08 FI_SBE_CNT     (RO):     Saturating 32-bit SBE event counter
//   0x0C FI_DBE_CNT     (RO):     Saturating 32-bit DBE event counter
//   0x10 FI_FIRST_CAUSE (RO):     First fault syndrome {2'b00, cause[5:0], cycle[23:0]}
//                                 (cleared when FI_STAT is cleared to 0)
//
// SV-2012 subset rules:
//   - Active-high synchronous reset (rst).
//   - Zero async resets, zero latches, no / or %, explicit default: in case.
//   - No SV-2017, no interface modports, no '{...} assignment patterns.

module magen_v_fi_ctrl (
  input  logic                clk,
  input  logic                rst,

  // Trusted WID 0-only APB4 Slave Interface (0x4007_0000)
  /* verilator lint_off UNUSEDSIGNAL */
  input  ahb5_pkg::apb_m2s_t  apb_m2s_i,
  /* verilator lint_on UNUSEDSIGNAL */
  output ahb5_pkg::apb_s2m_t  apb_s2m_o,

  // Fault-Injection Monitor Inputs
  input  logic                fi_lockstep_err_i,
  input  logic                fi_ecc_dbe_i,
  input  logic                fi_ecc_sbe_i,
  input  logic                fi_regfile_err_i,
  input  logic                fi_fsm_err_i,

  // Interrupt & Security Fault Outputs
  output logic                fi_irq_o,
  output logic                security_fault_o
);

  // -------------------------------------------------------------------------
  // APB4 Protocol & Security Decode
  // -------------------------------------------------------------------------
  logic        apb_access;
  logic        apb_sec_ok;
  logic [11:0] apb_off12;
  logic        apb_wr_ok;

  assign apb_access = apb_m2s_i.psel && apb_m2s_i.penable;
  // Secure privileged only (PPROT[1:0]=2'b01)
  assign apb_sec_ok = (apb_m2s_i.pprot[1] == 1'b0) && (apb_m2s_i.pprot[0] == 1'b1);
  assign apb_off12  = {apb_m2s_i.paddr[11:2], 2'b00};
  assign apb_wr_ok  = apb_access && apb_m2s_i.pwrite && apb_sec_ok;

  // -------------------------------------------------------------------------
  // Sticky Fault Status, Control, Counters & First-Cause Registers
  // -------------------------------------------------------------------------
  // stat_q[4:0]: {fsm_err[4], regfile_err[3], ecc_sbe[2], ecc_dbe[1], lockstep_err[0]}
  logic [4:0]  stat_q;
  logic        stat_any_fatal;
  logic        ctrl_irq_en_q;
  logic        ctrl_lockup_on_fatal_q;
  logic [31:0] sbe_cnt_q;
  logic [31:0] dbe_cnt_q;
  logic [31:0] first_cause_q;
  logic        first_cause_valid_q;
  logic [23:0] cycle_cnt_q;

  assign stat_any_fatal = stat_q[0] | stat_q[1] | stat_q[3] | stat_q[4];

  // Combinational APB4 Read Mux & Response
  always_comb begin
    apb_s2m_o.pready  = 1'b1;
    apb_s2m_o.pslverr = apb_access && (!apb_sec_ok);
    apb_s2m_o.prdata  = 32'h0000_0000;

    if (apb_sec_ok) begin
      case (apb_off12)
        12'h000: apb_s2m_o.prdata = {26'h0, stat_any_fatal, stat_q};
        12'h004: apb_s2m_o.prdata = {29'h0, 1'b0, ctrl_lockup_on_fatal_q, ctrl_irq_en_q};
        12'h008: apb_s2m_o.prdata = sbe_cnt_q;
        12'h00C: apb_s2m_o.prdata = dbe_cnt_q;
        12'h010: apb_s2m_o.prdata = first_cause_q;
        default: apb_s2m_o.prdata = 32'h0000_0000;
      endcase
    end
  end

  // Sequential CSR & Fault Latch Logic
  always_ff @(posedge clk) begin
    if (rst) begin
      stat_q                 <= 5'b00000;
      ctrl_irq_en_q          <= 1'b0;
      ctrl_lockup_on_fatal_q <= 1'b0;
      sbe_cnt_q              <= 32'h0000_0000;
      dbe_cnt_q              <= 32'h0000_0000;
      first_cause_q          <= 32'h0000_0000;
      first_cause_valid_q    <= 1'b0;
      cycle_cnt_q            <= 24'h00_0000;
    end else begin
      logic [4:0] fault_raw;
      logic       fatal_raw;
      logic [4:0] stat_w1c;
      logic [4:0] stat_after_w1c;
      logic       clr_stat_cmd;
      logic       clr_cnt_cmd;

      cycle_cnt_q <= cycle_cnt_q + 24'd1;

      fault_raw = {
        fi_fsm_err_i,
        fi_regfile_err_i,
        fi_ecc_sbe_i,
        fi_ecc_dbe_i,
        fi_lockstep_err_i
      };
      fatal_raw = fi_lockstep_err_i | fi_ecc_dbe_i | fi_regfile_err_i | fi_fsm_err_i;

      clr_stat_cmd = apb_wr_ok && (apb_off12 == 12'h000) && apb_m2s_i.pstrb[0];
      stat_w1c     = clr_stat_cmd ? apb_m2s_i.pwdata[4:0] : 5'b00000;
      clr_cnt_cmd  = apb_wr_ok && (apb_off12 == 12'h004) && apb_m2s_i.pstrb[0] &&
                     apb_m2s_i.pwdata[2];

      // W1C clears sticky bits; simultaneous new faults still latch
      stat_after_w1c = stat_q & (~stat_w1c);
      stat_q         <= stat_after_w1c | fault_raw;

      // FI_CTRL updates
      if (apb_wr_ok && (apb_off12 == 12'h004) && apb_m2s_i.pstrb[0]) begin
        ctrl_irq_en_q          <= apb_m2s_i.pwdata[0];
        ctrl_lockup_on_fatal_q <= apb_m2s_i.pwdata[1];
      end

      // Saturating 32-bit SBE & DBE counters
      if (clr_cnt_cmd) begin
        sbe_cnt_q <= 32'h0000_0000;
        dbe_cnt_q <= 32'h0000_0000;
      end else begin
        if (fi_ecc_sbe_i && (sbe_cnt_q != 32'hFFFF_FFFF)) begin
          sbe_cnt_q <= sbe_cnt_q + 32'd1;
        end
        if (fi_ecc_dbe_i && (dbe_cnt_q != 32'hFFFF_FFFF)) begin
          dbe_cnt_q <= dbe_cnt_q + 32'd1;
        end
      end

      // FI_FIRST_CAUSE: capture first fault syndrome, clear when STAT clears to 0
      if (clr_stat_cmd && (stat_after_w1c == 5'b00000)) begin
        if (fault_raw != 5'b00000) begin
          first_cause_valid_q <= 1'b1;
          first_cause_q       <= {2'b00, fatal_raw, fault_raw, cycle_cnt_q};
        end else begin
          first_cause_valid_q <= 1'b0;
          first_cause_q       <= 32'h0000_0000;
        end
      end else if ((!first_cause_valid_q) && (fault_raw != 5'b00000)) begin
        first_cause_valid_q <= 1'b1;
        first_cause_q       <= {2'b00, fatal_raw, fault_raw, cycle_cnt_q};
      end
    end
  end

  assign fi_irq_o         = ctrl_irq_en_q & (|stat_q);
  assign security_fault_o = stat_any_fatal;

endmodule
