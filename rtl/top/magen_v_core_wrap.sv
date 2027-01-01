// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Unified selectable RISC-V core wrapper dispatching across:
//   - PROFILE_LITE : mgvl_core_top (Magen V Lite)
//   - PROFILE_FULL : mgv_core_top  (Magen V)
//
// SV-2012 subset rules:
//   - Active-high synchronous reset (rst).
//   - Integer selection parameters only; no wildcard imports; no wire.
//   - No '{...} patterns, no parameter string, no / or %.

module magen_v_core_wrap #(
  /* verilator lint_off UNUSEDPARAM */
  parameter int          CORE_PROFILE = magen_v_top_pkg::PROFILE_FULL,
  parameter int          RV_IRQ_CTRL  = magen_v_top_pkg::RV_IRQ_CLIC,
  parameter bit          PMP_EN       = 1'b1,
  parameter int unsigned PMP_REGIONS  = 8,
  parameter bit          USER_MODE_EN = 1'b1,
  parameter bit          DBG_EN       = 1'b1,
  parameter bit          FAST_MUL     = 1'b1,
  parameter bit          BM_EN        = 1'b1,
  parameter bit          FPU_EN       = 1'b1,
  parameter bit          CFI_EN       = 1'b1,
  parameter bit          ZCB_EN       = 1'b1,
  parameter bit          ZCMP_EN      = 1'b1,
  parameter bit          WG_EN        = 1'b1,
  parameter int unsigned ICACHE_KB    = 8,
  parameter int unsigned TRIG_COMPS    = 4,
  parameter bit          FI_HARDEN_EN = 1'b0,
  parameter bit          ECC_EN       = 1'b0,
  parameter logic [31:0] RESET_PC     = 32'h0000_0000,
  parameter logic [31:0] HART_ID      = 32'h0000_0000
  /* verilator lint_on UNUSEDPARAM */
) (
  input  logic                         clk,
  input  logic                         rst,
  input  logic [31:0]                  init_pc_i,

  // C-AHB5 Instruction/Code Bus
  output ahb5_pkg::ahb5_m2s_t          cahb_m2s_o,
  input  ahb5_pkg::ahb5_s2m_t          cahb_s2m_i,

  // S-AHB5 System/Data/Peripheral Bus
  output ahb5_pkg::ahb5_m2s_t          sahb_m2s_o,
  input  ahb5_pkg::ahb5_s2m_t          sahb_s2m_i,

  // RISC-V CLINT / PLIC / CLIC Interrupt Interface
  input  logic                         sw_irq_i,
  input  logic                         timer_irq_i,
  input  logic                         ext_irq_i,
  input  logic [63:0]                  mtime_i,
  input  rv_isa_pkg::rv_clic_irq_t     clic_irq_i,
  output logic                         clic_ack_o,
  output logic [11:0]                  clic_ack_id_o,
  output logic [7:0]                   mintstatus_mil_o,
  output logic [7:0]                   mintthresh_o,

  // RISC-V Debug Module Abstract/Run-Control Interface
  input  rv_isa_pkg::rv_dm_core_req_t  dm_req_i,
  output rv_isa_pkg::rv_dm_core_resp_t dm_resp_o,

  // Status & Fault-Injection Outputs
  output logic                         sleeping_o,
  output logic                         lockup_o,
  output logic                         fi_lockstep_err_o,
  output logic                         fi_ecc_sbe_o,
  output logic                         fi_ecc_dbe_o,
  output logic                         fi_fsm_err_o,
  output logic                         fi_fault_o
`ifndef SYNTHESIS
`ifdef RVFI
  , output rv_isa_pkg::rvfi_t          rvfi_o
`endif
`endif
);

  import magen_v_top_pkg::PROFILE_FULL;

  generate
    if (CORE_PROFILE != PROFILE_FULL) begin : gen_rv_lite
      mgvl_core_top #(
        .PMP_EN       (PMP_EN),
        .PMP_REGIONS  (PMP_REGIONS),
        .USER_MODE_EN (USER_MODE_EN),
        .WG_EN        (WG_EN),
        .DBG_EN       (DBG_EN),
        .FAST_MUL     (FAST_MUL),
        .BM_EN        (BM_EN),
        .CFI_EN       (CFI_EN),
        .RV_IRQ_CTRL  (RV_IRQ_CTRL),
        .TRIG_COMPS   (TRIG_COMPS),
        .FI_HARDEN_EN (FI_HARDEN_EN),
        .ECC_EN       (ECC_EN),
        .RESET_PC     (RESET_PC),
        .HART_ID      (HART_ID)
      ) u_core (
        .clk              (clk),
        .rst              (rst),
        .init_pc_i        (init_pc_i),
        .cahb_m2s_o       (cahb_m2s_o),
        .cahb_s2m_i       (cahb_s2m_i),
        .sahb_m2s_o       (sahb_m2s_o),
        .sahb_s2m_i       (sahb_s2m_i),
        .sw_irq_i         (sw_irq_i),
        .timer_irq_i      (timer_irq_i),
        .ext_irq_i        (ext_irq_i),
        .mtime_i          (mtime_i),
        .clic_irq_i       (clic_irq_i),
        .clic_ack_o       (clic_ack_o),
        .clic_ack_id_o    (clic_ack_id_o),
        .mintstatus_mil_o (mintstatus_mil_o),
        .mintthresh_o     (mintthresh_o),
        .dm_req_i         (dm_req_i),
        .dm_resp_o        (dm_resp_o),
        .sleeping_o       (sleeping_o),
        .lockup_o         (lockup_o),
        .fi_fsm_err_o     (fi_fsm_err_o),
        .fi_ecc_sbe_o     (fi_ecc_sbe_o),
        .fi_ecc_dbe_o     (fi_ecc_dbe_o)
`ifndef SYNTHESIS
`ifdef RVFI
        , .rvfi_o         (rvfi_o)
`endif
`endif
      );
    end else begin : gen_rv_full
      mgv_core_top #(
        .PMP_EN       (PMP_EN),
        .PMP_REGIONS  (PMP_REGIONS),
        .USER_MODE_EN (USER_MODE_EN),
        .DBG_EN       (DBG_EN),
        .FAST_MUL     (FAST_MUL),
        .BM_EN        (BM_EN),
        .FPU_EN       (FPU_EN),
        .CFI_EN       (CFI_EN),
        .ZCB_EN       (ZCB_EN),
        .ZCMP_EN      (ZCMP_EN),
        .WG_EN        (WG_EN),
        .ICACHE_KB    (ICACHE_KB),
        .RV_IRQ_CTRL  (RV_IRQ_CTRL),
        .TRIG_COMPS   (TRIG_COMPS),
        .FI_HARDEN_EN (FI_HARDEN_EN),
        .ECC_EN       (ECC_EN),
        .RESET_PC     (RESET_PC),
        .HART_ID      (HART_ID)
      ) u_core (
        .clk              (clk),
        .rst              (rst),
        .init_pc_i        (init_pc_i),
        .cahb_m2s_o       (cahb_m2s_o),
        .cahb_s2m_i       (cahb_s2m_i),
        .sahb_m2s_o       (sahb_m2s_o),
        .sahb_s2m_i       (sahb_s2m_i),
        .sw_irq_i         (sw_irq_i),
        .timer_irq_i      (timer_irq_i),
        .ext_irq_i        (ext_irq_i),
        .mtime_i          (mtime_i),
        .clic_irq_i       (clic_irq_i),
        .clic_ack_o       (clic_ack_o),
        .clic_ack_id_o    (clic_ack_id_o),
        .mintstatus_mil_o (mintstatus_mil_o),
        .mintthresh_o     (mintthresh_o),
        .dm_req_i         (dm_req_i),
        .dm_resp_o        (dm_resp_o),
        .sleeping_o       (sleeping_o),
        .lockup_o         (lockup_o),
        .fi_fsm_err_o     (fi_fsm_err_o),
        .fi_ecc_sbe_o     (fi_ecc_sbe_o),
        .fi_ecc_dbe_o     (fi_ecc_dbe_o)
`ifndef SYNTHESIS
`ifdef RVFI
        , .rvfi_o         (rvfi_o)
`endif
`endif
      );
    end
  endgenerate

  assign fi_lockstep_err_o = 1'b0;
  assign fi_fault_o        = fi_fsm_err_o | fi_ecc_sbe_o | fi_ecc_dbe_o;

endmodule
