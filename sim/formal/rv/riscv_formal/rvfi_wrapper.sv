// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// YosysHQ riscv-formal wrapper for mgvl_rvfi_bridge (mgvl_core_top + RVFI).

module rvfi_wrapper (
  input         clock,
  input         reset,
  `RVFI_OUTPUTS
);

  (* keep *) `rvformal_rand_const_reg [31:0] init_pc;
  (* keep *) `rvformal_rand_reg [31:0] cahb_hrdata;
  (* keep *) `rvformal_rand_reg [31:0] sahb_hrdata;

`ifdef MGVL_SYMBOLIC_HREADY
  (* keep *) `rvformal_rand_reg cahb_hready_raw;
  (* keep *) `rvformal_rand_reg sahb_hready_raw;
  wire cahb_hready = cahb_hready_raw;
  wire sahb_hready = sahb_hready_raw;
`else
  wire cahb_hready = 1'b1;
  wire sahb_hready = 1'b1;
`endif

  always @* begin
    assume (init_pc[0] == 1'b0);
  end

  (* keep *) wire [31:0] cahb_haddr;
  (* keep *) wire [1:0]  cahb_htrans;
  (* keep *) wire        cahb_hwrite;
  (* keep *) wire [2:0]  cahb_hsize;

  (* keep *) wire [31:0] sahb_haddr;
  (* keep *) wire [1:0]  sahb_htrans;
  (* keep *) wire        sahb_hwrite;
  (* keep *) wire [2:0]  sahb_hsize;
  (* keep *) wire [31:0] sahb_hwdata;

  (* keep *) wire        sleeping;
  (* keep *) wire        lockup;
  (* keep *) wire        fi_fsm_err;
  (* keep *) wire        fi_ecc_sbe;
  (* keep *) wire        fi_ecc_dbe;

  mgvl_rvfi_bridge uut (
    .clk              (clock),
    .rst              (reset),
    .init_pc_i        (init_pc),
    .cahb_haddr_o     (cahb_haddr),
    .cahb_htrans_o    (cahb_htrans),
    .cahb_hwrite_o    (cahb_hwrite),
    .cahb_hsize_o     (cahb_hsize),
    .cahb_hrdata_i    (cahb_hrdata),
    .cahb_hready_i    (cahb_hready),
    .cahb_hresp_i     (1'b0),
    .sahb_haddr_o     (sahb_haddr),
    .sahb_htrans_o    (sahb_htrans),
    .sahb_hwrite_o    (sahb_hwrite),
    .sahb_hsize_o     (sahb_hsize),
    .sahb_hwdata_o    (sahb_hwdata),
    .sahb_hrdata_i    (sahb_hrdata),
    .sahb_hready_i    (sahb_hready),
    .sahb_hresp_i     (1'b0),
    .sw_irq_i         (1'b0),
    .timer_irq_i      (1'b0),
    .ext_irq_i        (1'b0),
    .mtime_i          (64'd0),
    .sleeping_o       (sleeping),
    .lockup_o         (lockup),
    .fi_fsm_err_o     (fi_fsm_err),
    .fi_ecc_sbe_o     (fi_ecc_sbe),
    .fi_ecc_dbe_o     (fi_ecc_dbe),
    .rvfi_valid_o     (rvfi_valid),
    .rvfi_order_o     (rvfi_order),
    .rvfi_insn_o      (rvfi_insn),
    .rvfi_trap_o      (rvfi_trap),
    .rvfi_halt_o      (rvfi_halt),
    .rvfi_intr_o      (rvfi_intr),
    .rvfi_mode_o      (rvfi_mode),
    .rvfi_ixl_o       (rvfi_ixl),
    .rvfi_rs1_addr_o  (rvfi_rs1_addr),
    .rvfi_rs2_addr_o  (rvfi_rs2_addr),
    .rvfi_rs1_rdata_o (rvfi_rs1_rdata),
    .rvfi_rs2_rdata_o (rvfi_rs2_rdata),
    .rvfi_rd_addr_o   (rvfi_rd_addr),
    .rvfi_rd_wdata_o  (rvfi_rd_wdata),
    .rvfi_pc_rdata_o  (rvfi_pc_rdata),
    .rvfi_pc_wdata_o  (rvfi_pc_wdata),
    .rvfi_mem_addr_o  (rvfi_mem_addr),
    .rvfi_mem_rmask_o (rvfi_mem_rmask),
    .rvfi_mem_wmask_o (rvfi_mem_wmask),
    .rvfi_mem_rdata_o (rvfi_mem_rdata),
    .rvfi_mem_wdata_o (rvfi_mem_wdata)
  );

endmodule
