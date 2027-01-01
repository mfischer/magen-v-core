// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Single-step formal equivalence harness comparing Magen V (mgv_core_top + RVFI)
// against the official Sail 0.20.3 (--sv) generated RV32I + Zca + Zba + Zbb + Zbs
// reference module (rv32imcb_step).
//
// Note:
//   - ICACHE_KB=0, PMP_EN=0, DBG_EN=0, FPU_EN=0, and CFI_EN=0 match the
//     unprivileged single-instruction RV32I+Zca+B step model. PMP, Sdtrig,
//     FPU, and CFI are verified separately in unit formal proofs.
//   - RV32M (MUL*/DIV*/REM*) and CSR/system instructions are excluded from
//     the combinational Sail step model (RV32M is verified via riscv-formal
//     ALTOPS checks and dedicated divider k-induction).
//   - Writes to CSR_MTVEC (0x305) are excluded so trap pc_wdata matches the
//     reset mtvec base (32'h0000_0000) without mirroring CSR state.

module fv_mgv_sail (
  input logic        clk,
  input logic        rst,
  input logic [31:0] init_pc_i,
  input logic [31:0] cahb_hrdata_i,
  input logic [31:0] sahb_hrdata_i
);

  import rv_isa_pkg::CSR_MTVEC;
  import rv_isa_pkg::RV_CLIC_IRQ_IDLE;
  import rv_isa_pkg::RV_DM_CORE_REQ_IDLE;

  logic [31:0] init_pc_q;
  logic        init_seen_q;
  logic        f_past_valid;

  initial begin
    f_past_valid = 1'b0;
  end

  always_ff @(posedge clk) begin
    f_past_valid <= 1'b1;
    if (rst) begin
      init_seen_q <= 1'b0;
    end else if (!init_seen_q) begin
      init_seen_q <= 1'b1;
      init_pc_q   <= init_pc_i;
    end
  end

  always_comb begin
    assume (rst == !f_past_valid);
    assume (init_pc_i[0] == 1'b0);
    if (init_seen_q) begin
      assume (init_pc_i == init_pc_q);
    end
  end

  ahb5_pkg::ahb5_m2s_t          cahb_m2s;
  ahb5_pkg::ahb5_s2m_t          cahb_s2m;
  ahb5_pkg::ahb5_m2s_t          sahb_m2s;
  ahb5_pkg::ahb5_s2m_t          sahb_s2m;
  rv_isa_pkg::rvfi_t            rvfi;
  logic                         clic_ack_unused;
  logic [11:0]                  clic_ack_id_unused;
  logic [7:0]                   mintstatus_mil_unused;
  logic [7:0]                   mintthresh_unused;
  rv_isa_pkg::rv_dm_core_resp_t dm_resp_unused;
  logic                         sleeping_unused;
  logic                         lockup_unused;
  logic                         fi_fsm_err_unused;
  logic                         fi_ecc_sbe_unused;
  logic                         fi_ecc_dbe_unused;

  assign cahb_s2m.hrdata  = cahb_hrdata_i;
  assign cahb_s2m.hready  = 1'b1;
  assign cahb_s2m.hresp   = ahb5_pkg::AHB_RESP_OKAY;
  assign cahb_s2m.hexokay = 1'b0;

  assign sahb_s2m.hrdata  = sahb_hrdata_i;
  assign sahb_s2m.hready  = 1'b1;
  assign sahb_s2m.hresp   = ahb5_pkg::AHB_RESP_OKAY;
  assign sahb_s2m.hexokay = 1'b0;

  mgv_core_top #(
    .PMP_EN       (1'b0),
    .PMP_REGIONS  (0),
    .USER_MODE_EN (1'b1),
    .DBG_EN       (1'b0),
    .FAST_MUL     (1'b1),
    .BM_EN        (1'b1),
    .FPU_EN       (1'b0),
    .CFI_EN       (1'b0),
    .ZCB_EN       (1'b1),
    .ZCMP_EN      (1'b0),
    .WG_EN        (1'b0),
    .ICACHE_KB    (0),
    .TRIG_COMPS   (0),
    .FI_HARDEN_EN (1'b0),
    .ECC_EN       (1'b0)
  ) u_dut (
    .clk              (clk),
    .rst              (rst),
    .init_pc_i        (init_pc_i),
    .cahb_m2s_o       (cahb_m2s),
    .cahb_s2m_i       (cahb_s2m),
    .sahb_m2s_o       (sahb_m2s),
    .sahb_s2m_i       (sahb_s2m),
    .sw_irq_i         (1'b0),
    .timer_irq_i      (1'b0),
    .ext_irq_i        (1'b0),
    .mtime_i          (64'd0),
    .clic_irq_i       (RV_CLIC_IRQ_IDLE),
    .clic_ack_o       (clic_ack_unused),
    .clic_ack_id_o    (clic_ack_id_unused),
    .mintstatus_mil_o (mintstatus_mil_unused),
    .mintthresh_o     (mintthresh_unused),
    .dm_req_i         (RV_DM_CORE_REQ_IDLE),
    .dm_resp_o        (dm_resp_unused),
    .sleeping_o       (sleeping_unused),
    .lockup_o         (lockup_unused),
    .fi_fsm_err_o     (fi_fsm_err_unused),
    .fi_ecc_sbe_o     (fi_ecc_sbe_unused),
    .fi_ecc_dbe_o     (fi_ecc_dbe_unused),
    .rvfi_o           (rvfi)
  );

  // Official Sail 0.20.3 (--sv) generated reference module (flat wrapper)
  logic        sail_supported;
  logic        sail_illegal;
  logic        sail_trap;
  logic [4:0]  sail_rd_addr;
  logic [31:0] sail_rd_wdata;
  logic [31:0] sail_pc_wdata;
  logic [31:0] sail_mem_addr;
  logic [3:0]  sail_mem_rmask;
  logic [3:0]  sail_mem_wmask;
  logic [31:0] sail_mem_wdata;

  rv32imcb_step_flat u_sail_ref (
    .insn_i       (rvfi.insn),
    .pc_i         (rvfi.pc_rdata),
    .rs1_val_i    (rvfi.rs1_rdata),
    .rs2_val_i    (rvfi.rs2_rdata),
    .mem_rdata_i  (rvfi.mem_rdata),
    .mtvec_base_i (32'h0000_0000),
    .supported_o  (sail_supported),
    .illegal_o    (sail_illegal),
    .trap_o       (sail_trap),
    .rd_addr_o    (sail_rd_addr),
    .rd_wdata_o   (sail_rd_wdata),
    .pc_wdata_o   (sail_pc_wdata),
    .mem_addr_o   (sail_mem_addr),
    .mem_rmask_o  (sail_mem_rmask),
    .mem_wmask_o  (sail_mem_wmask),
    .mem_wdata_o  (sail_mem_wdata)
  );

  // Keep mtvec at its reset value (32'h0000_0000) for trap target comparison.
  always_comb begin
    if (!rst && rvfi.valid && (rvfi.insn[6:0] == 7'b111_0011) &&
        (rvfi.insn[31:20] == CSR_MTVEC) && (rvfi.insn[14:12] != 3'b000)) begin
      assume (1'b0);
    end
  end

`ifndef FV_MODE_COVER
  always_comb begin
    if (!rst && rvfi.valid && sail_supported) begin
      assert (rvfi.trap     == sail_trap);
      assert (rvfi.rd_addr  == sail_rd_addr);
      assert (rvfi.rd_wdata == sail_rd_wdata);
      assert (rvfi.pc_wdata == sail_pc_wdata);

      if (!sail_trap) begin
        assert (rvfi.mem_rmask == sail_mem_rmask);
        assert (rvfi.mem_wmask == sail_mem_wmask);
        if ((sail_mem_rmask != 4'b0000) || (sail_mem_wmask != 4'b0000)) begin
          assert (rvfi.mem_addr == sail_mem_addr);
        end
        for (int b = 0; b < 4; b++) begin
          if (sail_mem_wmask[b]) begin
            assert (rvfi.mem_wdata[8*b +: 8] == sail_mem_wdata[8*b +: 8]);
          end
        end
      end
    end
  end
`else
  always_comb begin
    if (!rst) begin
      // RV32I ALU/branch/jump retired and matched
      cover (rvfi.valid && sail_supported && !sail_trap &&
             (rvfi.insn[6:0] == 7'b011_0011) && (rvfi.insn[31:25] == 7'b000_0000));
      cover (rvfi.valid && sail_supported && !sail_trap &&
             (rvfi.insn[6:0] == 7'b110_0011));
      // RV32I load/store retired and matched
      cover (rvfi.valid && sail_supported && !sail_trap && (rvfi.mem_rmask != 4'b0000));
      cover (rvfi.valid && sail_supported && !sail_trap && (rvfi.mem_wmask != 4'b0000));
      // Misaligned load/store trap matched
      cover (rvfi.valid && sail_supported && sail_trap && !sail_illegal);
      // RV32C compressed op retired and matched
      cover (rvfi.valid && sail_supported && !sail_trap && (rvfi.insn[1:0] != 2'b11));
      // JAL/JALR retired and matched
      cover (rvfi.valid && sail_supported && !sail_trap &&
             ((rvfi.insn[6:0] == 7'b110_1111) || (rvfi.insn[6:0] == 7'b110_0111)));
      // Illegal instruction trap matched
      cover (rvfi.valid && sail_supported && sail_illegal && rvfi.trap);
      // Zba retired and matched (SH1ADD / SH2ADD / SH3ADD)
      cover (rvfi.valid && sail_supported && !sail_trap &&
             (rvfi.insn[6:0] == 7'b011_0011) && (rvfi.insn[31:25] == 7'b001_0000) &&
             ((rvfi.insn[14:12] == 3'b010) || (rvfi.insn[14:12] == 3'b100) ||
              (rvfi.insn[14:12] == 3'b110)));
      // Zbb retired and matched (CLZ/CTZ/CPOP/SEXT/ORC.B/REV8/XNOR/ORN/ANDN/ZEXT.H/MIN/MAX/ROL/ROR)
      cover (rvfi.valid && sail_supported && !sail_trap &&
             (((rvfi.insn[6:0] == 7'b001_0011) && (rvfi.insn[14:12] == 3'b001) &&
               (rvfi.insn[31:25] == 7'b011_0000)) ||
              ((rvfi.insn[6:0] == 7'b001_0011) && (rvfi.insn[14:12] == 3'b101) &&
               ((rvfi.insn[31:25] == 7'b011_0000) ||
                ((rvfi.insn[31:25] == 7'b001_0100) && (rvfi.insn[24:20] == 5'b00111)) ||
                ((rvfi.insn[31:25] == 7'b011_0100) && (rvfi.insn[24:20] == 5'b11000)))) ||
              ((rvfi.insn[6:0] == 7'b011_0011) &&
               (((rvfi.insn[31:25] == 7'b010_0000) &&
                 ((rvfi.insn[14:12] == 3'b100) || (rvfi.insn[14:12] == 3'b110) ||
                  (rvfi.insn[14:12] == 3'b111))) ||
                ((rvfi.insn[31:25] == 7'b000_0100) && (rvfi.insn[14:12] == 3'b100) &&
                 (rvfi.insn[24:20] == 5'b00000)) ||
                (rvfi.insn[31:25] == 7'b000_0101) ||
                ((rvfi.insn[31:25] == 7'b011_0000) &&
                 ((rvfi.insn[14:12] == 3'b001) || (rvfi.insn[14:12] == 3'b101)))))));
      // Zbs retired and matched (BSET/BCLR/BINV/BEXT and immediate forms)
      cover (rvfi.valid && sail_supported && !sail_trap &&
             (((rvfi.insn[6:0] == 7'b001_0011) || (rvfi.insn[6:0] == 7'b011_0011)) &&
              (((rvfi.insn[14:12] == 3'b001) &&
                ((rvfi.insn[31:25] == 7'b001_0100) || (rvfi.insn[31:25] == 7'b010_0100) ||
                 (rvfi.insn[31:25] == 7'b011_0100))) ||
               ((rvfi.insn[14:12] == 3'b101) && (rvfi.insn[31:25] == 7'b010_0100)))));
      // Zbc retired and matched (CLMUL / CLMULR / CLMULH)
      cover (rvfi.valid && sail_supported && !sail_trap &&
             (rvfi.insn[6:0] == 7'b011_0011) && (rvfi.insn[31:25] == 7'b000_0101) &&
             ((rvfi.insn[14:12] == 3'b001) || (rvfi.insn[14:12] == 3'b010) ||
              (rvfi.insn[14:12] == 3'b011)));
      // Zcb Q0 (c.lbu/c.lhu/c.lh/c.sb/c.sh) and Q1 (c.zext/sext/not) retired and matched
      cover (rvfi.valid && sail_supported && !sail_trap &&
             (rvfi.insn[1:0] == 2'b00) && (rvfi.insn[15:13] == 3'b100));
      cover (rvfi.valid && sail_supported && !sail_trap &&
             (rvfi.insn[1:0] == 2'b01) && (rvfi.insn[15:13] == 3'b100) &&
             (rvfi.insn[12:10] == 3'b111) && (rvfi.insn[6:5] == 2'b11));
    end
  end
`endif

endmodule
