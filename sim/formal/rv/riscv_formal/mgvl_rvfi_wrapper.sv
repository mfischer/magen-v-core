// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// SystemVerilog bridge flattening mgvl_core_top packed struct ports (AHB5,
// RVFI) into plain bit-vector ports for YosysHQ riscv-formal testbenches.

module mgvl_rvfi_bridge #(
  parameter bit          PMP_EN       = 1'b1,
  parameter int unsigned PMP_REGIONS  = 8,
  parameter bit          USER_MODE_EN = 1'b1,
  parameter bit          WG_EN        = 1'b1,
  parameter bit          DBG_EN       = 1'b1,
  parameter bit          FAST_MUL     = 1'b1,
  parameter bit          BM_EN        = 1'b1,
  parameter bit          CFI_EN       = 1'b1,
  parameter bit          FI_HARDEN_EN = 1'b0,
  parameter bit          ECC_EN       = 1'b0,
  parameter logic [31:0] RESET_PC     = 32'h0000_0000,
  parameter logic [31:0] HART_ID      = 32'h0000_0000
) (
  input  logic        clk,
  input  logic        rst,
  input  logic [31:0] init_pc_i,

  // Flat C-AHB5 instruction bus
  output logic [31:0] cahb_haddr_o,
  output logic [1:0]  cahb_htrans_o,
  output logic        cahb_hwrite_o,
  output logic [2:0]  cahb_hsize_o,
  input  logic [31:0] cahb_hrdata_i,
  input  logic        cahb_hready_i,
  input  logic        cahb_hresp_i,

  // Flat S-AHB5 data bus
  output logic [31:0] sahb_haddr_o,
  output logic [1:0]  sahb_htrans_o,
  output logic        sahb_hwrite_o,
  output logic [2:0]  sahb_hsize_o,
  output logic [31:0] sahb_hwdata_o,
  input  logic [31:0] sahb_hrdata_i,
  input  logic        sahb_hready_i,
  input  logic        sahb_hresp_i,

  // Interrupt inputs
  input  logic        sw_irq_i,
  input  logic        timer_irq_i,
  input  logic        ext_irq_i,
  input  logic [63:0] mtime_i,

  // Status outputs
  output logic        sleeping_o,
  output logic        lockup_o,
  output logic        fi_fsm_err_o,
  output logic        fi_ecc_sbe_o,
  output logic        fi_ecc_dbe_o,

  // Flat RVFI channel-0 outputs
  output logic        rvfi_valid_o,
  output logic [63:0] rvfi_order_o,
  output logic [31:0] rvfi_insn_o,
  output logic        rvfi_trap_o,
  output logic        rvfi_halt_o,
  output logic        rvfi_intr_o,
  output logic [1:0]  rvfi_mode_o,
  output logic [1:0]  rvfi_ixl_o,
  output logic [4:0]  rvfi_rs1_addr_o,
  output logic [4:0]  rvfi_rs2_addr_o,
  output logic [31:0] rvfi_rs1_rdata_o,
  output logic [31:0] rvfi_rs2_rdata_o,
  output logic [4:0]  rvfi_rd_addr_o,
  output logic [31:0] rvfi_rd_wdata_o,
  output logic [31:0] rvfi_pc_rdata_o,
  output logic [31:0] rvfi_pc_wdata_o,
  output logic [31:0] rvfi_mem_addr_o,
  output logic [3:0]  rvfi_mem_rmask_o,
  output logic [3:0]  rvfi_mem_wmask_o,
  output logic [31:0] rvfi_mem_rdata_o,
  output logic [31:0] rvfi_mem_wdata_o
);

  ahb5_pkg::ahb5_m2s_t  cahb_m2s;
  ahb5_pkg::ahb5_s2m_t  cahb_s2m;
  ahb5_pkg::ahb5_m2s_t  sahb_m2s;
  ahb5_pkg::ahb5_s2m_t  sahb_s2m;
  rv_isa_pkg::rvfi_t    rvfi;

  logic                 clic_ack_unused;
  logic [11:0]          clic_ack_id_unused;
  logic [7:0]           mintstatus_mil_unused;
  logic [7:0]           mintthresh_unused;
  rv_isa_pkg::rv_dm_core_resp_t dm_resp_unused;

  assign cahb_s2m.hrdata  = cahb_hrdata_i;
  assign cahb_s2m.hready  = cahb_hready_i;
  assign cahb_s2m.hresp   = ahb5_pkg::ahb5_resp_e'(cahb_hresp_i);
  assign cahb_s2m.hexokay = 1'b0;

  assign sahb_s2m.hrdata  = sahb_hrdata_i;
  assign sahb_s2m.hready  = sahb_hready_i;
  assign sahb_s2m.hresp   = ahb5_pkg::ahb5_resp_e'(sahb_hresp_i);
  assign sahb_s2m.hexokay = 1'b0;

  assign cahb_haddr_o  = cahb_m2s.haddr;
  assign cahb_htrans_o = cahb_m2s.htrans;
  assign cahb_hwrite_o = cahb_m2s.hwrite;
  assign cahb_hsize_o  = cahb_m2s.hsize;

  assign sahb_haddr_o  = sahb_m2s.haddr;
  assign sahb_htrans_o = sahb_m2s.htrans;
  assign sahb_hwrite_o = sahb_m2s.hwrite;
  assign sahb_hsize_o  = sahb_m2s.hsize;
  assign sahb_hwdata_o = sahb_m2s.hwdata;

  mgvl_core_top #(
    .PMP_EN       (PMP_EN),
    .PMP_REGIONS  (PMP_REGIONS),
    .USER_MODE_EN (USER_MODE_EN),
    .WG_EN        (WG_EN),
    .DBG_EN       (DBG_EN),
    .FAST_MUL     (FAST_MUL),
    .BM_EN        (BM_EN),
    .CFI_EN       (CFI_EN),
    .FI_HARDEN_EN (FI_HARDEN_EN),
    .ECC_EN       (ECC_EN),
    .RESET_PC     (RESET_PC),
    .HART_ID      (HART_ID)
  ) u_dut (
    .clk              (clk),
    .rst              (rst),
    .init_pc_i        (init_pc_i),
    .cahb_m2s_o       (cahb_m2s),
    .cahb_s2m_i       (cahb_s2m),
    .sahb_m2s_o       (sahb_m2s),
    .sahb_s2m_i       (sahb_s2m),
    .sw_irq_i         (sw_irq_i),
    .timer_irq_i      (timer_irq_i),
    .ext_irq_i        (ext_irq_i),
    .mtime_i          (mtime_i),
    .clic_irq_i       (rv_isa_pkg::RV_CLIC_IRQ_IDLE),
    .clic_ack_o       (clic_ack_unused),
    .clic_ack_id_o    (clic_ack_id_unused),
    .mintstatus_mil_o (mintstatus_mil_unused),
    .mintthresh_o     (mintthresh_unused),
    .dm_req_i         (rv_isa_pkg::RV_DM_CORE_REQ_IDLE),
    .dm_resp_o        (dm_resp_unused),
    .sleeping_o       (sleeping_o),
    .lockup_o         (lockup_o),
    .fi_fsm_err_o     (fi_fsm_err_o),
    .fi_ecc_sbe_o     (fi_ecc_sbe_o),
    .fi_ecc_dbe_o     (fi_ecc_dbe_o),
    .rvfi_o           (rvfi)
  );

  assign rvfi_valid_o     = rvfi.valid;
  assign rvfi_order_o     = rvfi.order;
  assign rvfi_insn_o      = rvfi.insn;
  assign rvfi_trap_o      = rvfi.trap;
  assign rvfi_halt_o      = rvfi.halt;
  assign rvfi_intr_o      = rvfi.intr;
  assign rvfi_mode_o      = rvfi.mode;
  assign rvfi_ixl_o       = rvfi.ixl;
  assign rvfi_rs1_addr_o  = rvfi.rs1_addr;
  assign rvfi_rs2_addr_o  = rvfi.rs2_addr;
  assign rvfi_rs1_rdata_o = rvfi.rs1_rdata;
  assign rvfi_rs2_rdata_o = rvfi.rs2_rdata;
  assign rvfi_rd_addr_o   = rvfi.rd_addr;
  assign rvfi_rd_wdata_o  = rvfi.rd_wdata;
  assign rvfi_pc_rdata_o  = rvfi.pc_rdata;
  assign rvfi_pc_wdata_o  = rvfi.pc_wdata;
  assign rvfi_mem_addr_o  = rvfi.mem_addr;
  assign rvfi_mem_rmask_o = rvfi.mem_rmask;
  assign rvfi_mem_wmask_o = rvfi.mem_wmask;
  assign rvfi_mem_rdata_o = rvfi.mem_rdata;
  assign rvfi_mem_wdata_o = rvfi.mem_wdata;

endmodule
