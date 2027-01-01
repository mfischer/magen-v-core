// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Top-level wrapper for Magen V (full-profile RV32IMFC) SoC, delegating to
// magen_v_soc_top configured with PROFILE_FULL.

module mgv_soc_top #(
  parameter int          RV_IRQ_CTRL      = magen_v_top_pkg::RV_IRQ_CLIC,
  parameter bit          CLIC_REG_IN      = 1'b0,
  parameter bit          CLIC_REG_OUT     = 1'b0,
  parameter bit          PMP_EN           = 1'b1,
  parameter int unsigned PMP_REGIONS      = 16,
  parameter bit          USER_MODE_EN     = 1'b1,
  parameter bit          DBG_EN           = 1'b1,
  parameter bit          FAST_MUL         = 1'b1,
  parameter bit          BM_EN            = 1'b1,
  parameter bit          FPU_EN           = 1'b1,
  parameter bit          CFI_EN           = 1'b1,
  parameter bit          ZCB_EN           = 1'b1,
  parameter bit          ZCMP_EN          = 1'b1,
  parameter bit          WG_EN            = 1'b1,
  parameter int unsigned ICACHE_KB        = 8,
  parameter bit          FI_HARDEN_EN     = 1'b0,
  parameter bit          ECC_EN           = 1'b0,
  parameter int unsigned DCLS_SKEW_CYCLES = 2,
  parameter int unsigned NUM_IRQS         = 64,
  parameter int unsigned TRIG_COMPS        = 6,
  parameter int unsigned CODE_KB          = 128,
  parameter int unsigned DATA_KB          = 128,
  parameter              CODE_INIT_FILE   = "",
  parameter logic [31:0] INIT_PC          = 32'h0000_0000,
  parameter logic [31:0] HART_ID          = 32'h0000_0000
) (
  input  logic        clk,
  input  logic        rst,
  output logic        uart0_tx,
  input  logic        uart0_rx,
  output logic [15:0] gpio_out,
  input  logic [15:0] gpio_in,
  input  logic        jtag_tck,
  input  logic        jtag_tms,
  input  logic        jtag_tdi,
  output logic        jtag_tdo,
  input  logic        jtag_trst_n,
  output logic        security_fault_o,
  output logic        fi_lockstep_err_o,
  output logic        fi_ecc_sbe_o,
  output logic        fi_ecc_dbe_o,
  output logic        fi_fsm_err_o
`ifndef SYNTHESIS
`ifdef SIM_TRACE
  , output logic       uart0_char_valid_o
  , output logic [7:0] uart0_char_o
`endif
`endif
);

  magen_v_soc_top #(
    .CORE_PROFILE     (magen_v_top_pkg::PROFILE_FULL),
    .RV_IRQ_CTRL      (RV_IRQ_CTRL),
    .CLIC_REG_IN      (CLIC_REG_IN),
    .CLIC_REG_OUT     (CLIC_REG_OUT),
    .EXT_AXI_EN       (1'b0),
    .PMP_EN           (PMP_EN),
    .PMP_REGIONS      (PMP_REGIONS),
    .USER_MODE_EN     (USER_MODE_EN),
    .DBG_EN           (DBG_EN),
    .FAST_MUL         (FAST_MUL),
    .BM_EN            (BM_EN),
    .FPU_EN           (FPU_EN),
    .CFI_EN           (CFI_EN),
    .ZCB_EN           (ZCB_EN),
    .ZCMP_EN          (ZCMP_EN),
    .WG_EN            (WG_EN),
    .ICACHE_KB        (ICACHE_KB),
    .FI_HARDEN_EN     (FI_HARDEN_EN),
    .ECC_EN           (ECC_EN),
    .NUM_IRQS         (NUM_IRQS),
    .TRIG_COMPS        (TRIG_COMPS),
    .DCLS_SKEW_CYCLES (DCLS_SKEW_CYCLES),
    .CODE_KB          (CODE_KB),
    .DATA_KB          (DATA_KB),
    .CODE_INIT_FILE   (CODE_INIT_FILE),
    .INIT_PC          (INIT_PC),
    .HART_ID          (HART_ID)
  ) u_soc (
    .clk                (clk),
    .rst                (rst),
    .uart0_tx           (uart0_tx),
    .uart0_rx           (uart0_rx),
    .gpio_out           (gpio_out),
    .gpio_in            (gpio_in),
    .jtag_tck           (jtag_tck),
    .jtag_tms           (jtag_tms),
    .jtag_tdi           (jtag_tdi),
    .jtag_tdo           (jtag_tdo),
    .jtag_trst_n        (jtag_trst_n),
    .security_fault_o   (security_fault_o),
    .fi_lockstep_err_o  (fi_lockstep_err_o),
    .fi_ecc_sbe_o       (fi_ecc_sbe_o),
    .fi_ecc_dbe_o       (fi_ecc_dbe_o),
    .fi_fsm_err_o       (fi_fsm_err_o)
`ifndef SYNTHESIS
`ifdef SIM_TRACE
    , .uart0_char_valid_o (uart0_char_valid_o)
    , .uart0_char_o       (uart0_char_o)
`endif
`endif
  );

endmodule
