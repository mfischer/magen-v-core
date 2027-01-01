// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Magen V Processor Core Top (3-Stage RV32IMFC + Bitmanip + CFI):
//   - 2-way set-associative I-cache (magen_v_icache_2way, ICACHE_KB) + BTB/RAS
//   - RV32I + RV32M (2-stage DSP FAST_MUL=1 or 16-cycle FAST_MUL=0 + magen_v_div)
//   - RV32C (Zca + Zcf) + Zba/Zbb/Zbs bit manipulation
//   - Optional RV32F IEEE 754-2008 binary32 FPU (FPU_EN)
//   - Optional Zicfilp/Zicfiss control-flow integrity (CFI_EN)
//   - Zicsr + Zicntr + Zifencei + PMP/Smepmp (PMP_EN, PMP_REGIONS=16)
//   - Optional U-mode (USER_MODE_EN) & Debug/Sdtrig (DBG_EN, TRIG_COMPS=6)
//   - Selectable CLIC (RV_IRQ_CLIC) or PLIC/CLINT (RV_IRQ_PLIC) interrupts
//   - Optional Hamming-(8,4) FI-hardened FSMs (FI_HARDEN_EN) & ECC (ECC_EN)
//   - Simulation-only RVFI output
//
// SV-2012 subset rules:
//   - Active-high synchronous reset (rst).

module mgv_core_top #(
  parameter bit          PMP_EN       = 1'b1,
  parameter int unsigned PMP_REGIONS  = 16,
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
  parameter int          RV_IRQ_CTRL  = magen_v_top_pkg::RV_IRQ_CLIC,
  parameter int unsigned TRIG_COMPS   = 6,
  parameter bit          FI_HARDEN_EN = 1'b0,
  parameter bit          ECC_EN       = 1'b0,
  parameter logic [31:0] RESET_PC     = 32'h0000_0000,
  parameter logic [31:0] HART_ID      = 32'h0000_0000
) (
  input  logic                         clk,
  input  logic                         rst,
  input  logic [31:0]                  init_pc_i,

  // C-AHB5 Instruction Bus Master
  output ahb5_pkg::ahb5_m2s_t          cahb_m2s_o,
  input  ahb5_pkg::ahb5_s2m_t          cahb_s2m_i,

  // S-AHB5 Data Bus Master
  output ahb5_pkg::ahb5_m2s_t          sahb_m2s_o,
  input  ahb5_pkg::ahb5_s2m_t          sahb_s2m_i,

  // Interrupts & Timer
  input  logic                         sw_irq_i,
  input  logic                         timer_irq_i,
  input  logic                         ext_irq_i,
  input  logic [63:0]                  mtime_i,
  input  rv_isa_pkg::rv_clic_irq_t     clic_irq_i,
  output logic                         clic_ack_o,
  output logic [11:0]                  clic_ack_id_o,
  output logic [7:0]                   mintstatus_mil_o,
  output logic [7:0]                   mintthresh_o,

  // Debug Module Interface
  input  rv_isa_pkg::rv_dm_core_req_t  dm_req_i,
  output rv_isa_pkg::rv_dm_core_resp_t dm_resp_o,

  // Status & Fault-Injection Indicators
  output logic                         sleeping_o,
  output logic                         lockup_o,
  output logic                         fi_fsm_err_o,
  output logic                         fi_ecc_sbe_o,
  output logic                         fi_ecc_dbe_o

`ifndef SYNTHESIS
`ifdef RVFI
  ,output rv_isa_pkg::rvfi_t           rvfi_o
`endif
`endif
);

  import rv_isa_pkg::RV_CFI_LPAD;
  import rv_isa_pkg::RV_TRIG_HIT_IDLE;
  import rv_isa_pkg::rv_alu_op_e;
  import rv_isa_pkg::rv_bm_op_e;
  import rv_isa_pkg::rv_br_op_e;
  import rv_isa_pkg::rv_cfi_op_e;
  import rv_isa_pkg::rv_csr_op_e;
  import rv_isa_pkg::rv_div_op_e;
  import rv_isa_pkg::rv_fp_op_e;
  import rv_isa_pkg::rv_lsu_op_e;
  import rv_isa_pkg::rv_mul_op_e;
  import rv_isa_pkg::rv_pmp_req_t;
  import rv_isa_pkg::rv_pmp_resp_t;
  import rv_isa_pkg::rv_priv_e;
  import rv_isa_pkg::rv_sys_op_e;
  import rv_isa_pkg::rv_trig_hit_t;
  import rv_isa_pkg::rv_zcmp_op_e;

  // dm_req_i.hart_reset is folded into registered core_rst_q in magen_v_soc_top
  // so the core reset net stays free of combinational logic.

  // Fetch <-> ExCtrl
  logic        icache_en;
  logic        icache_inv_all;
  logic        ex_valid;
  logic [31:0] ex_pc;
  logic [31:0] ex_insn;
  logic [2:0]  ex_len;
  logic        ex_is_rvc;
  logic        ex_pred_taken;
  logic [31:1] ex_pred_target;
  logic        ex_fetch_err;
  logic        ex_pmp_err;
  logic [31:0] ex_fault_addr;
  logic        ex_ready;
  logic        redirect_valid;
  logic [31:1] redirect_pc;
  logic        fetch_pause;
  logic        btb_upd_valid;
  logic [31:1] btb_upd_pc;
  logic        btb_upd_taken;
  logic [31:1] btb_upd_target;
  logic        btb_upd_is_call;
  logic        btb_upd_is_ret;
  logic        icache_sbe;
  logic        icache_dbe;
  logic        icache_fi_fsm_err;

  // Decode
  logic [4:0]  dec_rs1_addr;
  logic [4:0]  dec_rs2_addr;
  logic [4:0]  dec_rs3_addr;
  logic [4:0]  dec_rd_addr;
  logic        dec_uses_rs1;
  logic        dec_uses_rs2;
  logic        dec_rd_wen;
  logic        dec_is_fp_rs1;
  logic        dec_is_fp_rs2;
  logic        dec_is_fp_rs3;
  logic        dec_is_fp_rd;
  rv_alu_op_e  dec_alu_op;
  logic        dec_alu_src_a_pc;
  logic        dec_alu_src_b_imm;
  rv_br_op_e   dec_br_op;
  rv_mul_op_e  dec_mul_op;
  rv_div_op_e  dec_div_op;
  rv_lsu_op_e  dec_lsu_op;
  rv_csr_op_e  dec_csr_op;
  logic        dec_csr_use_imm;
  logic [11:0] dec_csr_addr;
  rv_sys_op_e  dec_sys_op;
  rv_bm_op_e   dec_bm_op;
  rv_fp_op_e   dec_fp_op;
  logic [2:0]  dec_fp_rm;
  rv_cfi_op_e  dec_cfi_op;
  logic [19:0] dec_lpad_imm20;
  rv_zcmp_op_e dec_zcmp_op;
  logic [3:0]  dec_zcmp_rlist;
  logic [1:0]  dec_zcmp_spimm;
  logic [2:0]  dec_zcmp_r1s;
  logic [2:0]  dec_zcmp_r2s;
  logic [31:0] dec_imm;
  logic        dec_illegal;

  // Integer Regfile
  logic [4:0]  rf_rs1_addr;
  logic [4:0]  rf_rs2_addr;
  logic        zcmp_rf_ren;
  logic [4:0]  zcmp_rf_raddr;
  logic [31:0] rf_rs1_data;
  logic [31:0] rf_rs2_data;
  logic        rf_we;
  logic [4:0]  rf_waddr;
  logic [31:0] rf_wdata;
  logic [4:0]  dbg_rf_raddr;
  logic [31:0] dbg_rf_rdata;
  logic        dbg_rf_we;
  logic [4:0]  dbg_rf_waddr;
  logic [31:0] dbg_rf_wdata;
  logic        rf_sbe;
  logic        rf_dbe;

  // ALU / Bitmanip / MUL / DIV
  logic [31:0] alu_op_a;
  logic [31:0] alu_op_b;
  logic [31:0] alu_res;
  logic [31:0] bm_res;
  logic        br_taken;
  logic        mul_active;
  logic        mul_flush;
  logic        mul_busy;
  logic        mul_done;
  logic [31:0] mul_res;
  logic        div_active;
  logic        div_flush;
  logic        div_busy;
  logic        div_done;
  logic [31:0] div_res;

  // FPU Wrapper
  logic        fp_active;
  logic        fp_flush;
  logic        fp_lsu_we;
  logic [4:0]  fp_lsu_waddr;
  logic [31:0] fp_lsu_wdata;
  logic [31:0] fp_rs2_data;
  logic        fp_busy;
  logic        fp_done;
  logic        fp_int_we;
  logic [31:0] fp_int_res;
  logic        fp_rd_we_unused;
  logic [31:0] fp_rd_data_unused;
  logic        fp_rm_illegal;
  logic [31:0] fcsr;
  logic        fcsr_wr_en;
  logic [11:0] fcsr_wr_addr;
  logic [31:0] fcsr_wr_wdata;
  logic        fp_dirty;
  logic        fp_sbe;
  logic        fp_dbe;

  // CFI Unit
  logic        mseccfg_mlpe;
  logic        menvcfg_lpe;
  logic        menvcfg_sse;
  logic        cfi_insn_valid;
  logic        cfi_insn_commit;
  logic        cfi_is_indirect_jmp;
  logic [4:0]  cfi_jmp_rs1;
  logic        cfi_trap_enter;
  logic        cfi_mpelp_save;
  logic        cfi_mret;
  logic        cfi_mpelp_restore;
  rv_priv_e    cfi_mret_target_priv;
  logic        cfi_lpe_active;
  logic        cfi_elp_unused;
  logic        cfi_lpe_fault;
  logic        cfi_ssp_csr_wr;
  logic [31:0] cfi_ssp_csr_wdata;
  logic [31:0] cfi_ssp;
  logic        cfi_ssp_csr_ok;
  logic        cfi_ss_commit_push;
  logic        cfi_ss_commit_pop;
  logic [31:0] cfi_ss_pop_data;
  logic [31:0] cfi_ss_rs1_val;
  logic        cfi_sse_active;
  logic [31:0] cfi_ss_push_addr;
  logic [31:0] cfi_ss_pop_addr;
  logic        cfi_ss_misalign_unused;
  logic        cfi_ss_fault;
  logic        cfi_fault_unused;
  logic [30:0] cfi_fault_cause_unused;
  logic [31:0] cfi_fault_tval_unused;

  // LSU
  logic        lsu_req_valid;
  rv_lsu_op_e  lsu_op;
  logic        lsu_is_fp;
  logic        lsu_is_ss_amo;
  logic        lsu_ss_access_fault;
  logic [31:0] lsu_addr;
  logic [31:0] lsu_wdata;
  logic [4:0]  lsu_rd_addr;
  logic        lsu_trig_kill;
  logic        lsu_flush;
  logic        lsu_busy;
  logic        lsu_done;
  logic        lsu_wb_en;
  logic        lsu_wb_is_fp;
  logic [4:0]  lsu_wb_addr;
  logic [31:0] lsu_wb_data;
  logic        lsu_fault;
  logic [30:0] lsu_fault_cause;
  logic [31:0] lsu_fault_addr;
  logic        lsu_fi_fsm_err;
  logic [31:0] lsu_rvfi_mem_addr;
  logic [3:0]  lsu_rvfi_mem_rmask;
  logic [3:0]  lsu_rvfi_mem_wmask;
  logic [31:0] lsu_rvfi_mem_rdata;
  logic [31:0] lsu_rvfi_mem_wdata;

  // Privilege / Debug / RISC-V Worlds / FI
  rv_priv_e    cur_priv;
  logic        debug_mode;
  logic        cur_wid;
  logic        ex_fi_fsm_err;

  // PMP
  rv_pmp_req_t  if_pmp_req;
  rv_pmp_resp_t if_pmp_resp;
  rv_pmp_req_t  lsu_pmp_req;
  rv_pmp_resp_t lsu_pmp_resp;
  logic         pmp_csr_wr;
  logic [11:0]  pmp_csr_addr;
  logic [31:0]  pmp_csr_wdata;
  logic [31:0]  pmp_csr_rdata;
  logic         pmp_csr_illegal;

  // Triggers
  logic         trig_csr_wr;
  logic [11:0]  trig_csr_addr;
  logic [31:0]  trig_csr_wdata;
  logic [31:0]  trig_csr_rdata;
  logic         trig_csr_illegal;
  logic         trig_if_valid;
  logic [31:0]  trig_if_pc;
  logic         trig_lsu_valid;
  logic         trig_lsu_wr;
  logic [31:0]  trig_lsu_addr;
  rv_trig_hit_t trig_hit;

  assign icache_en = (ICACHE_KB > 0) ? 1'b1 : 1'b0;

  // -------------------------------------------------------------------------
  // Stage 1: Instruction Fetch Frontend (I-Cache + RVC Aligner + BTB/RAS)
  // -------------------------------------------------------------------------
  mgv_fetch #(
    .RESET_PC  (RESET_PC),
    .ICACHE_KB (ICACHE_KB),
    .ECC_EN    (ECC_EN),
    .PMP_EN    (PMP_EN)
  ) u_fetch (
    .clk               (clk),
    .rst               (rst),
    .init_pc_i         (init_pc_i),
    .cahb_m2s_o        (cahb_m2s_o),
    .cahb_s2m_i        (cahb_s2m_i),
    .icache_en_i       (icache_en),
    .icache_inv_all_i  (icache_inv_all),
    .priv_i            (cur_priv),
    .debug_mode_i      (debug_mode),
    .cur_wid_i         (cur_wid),
    .redirect_valid_i  (redirect_valid),
    .redirect_pc_i     (redirect_pc),
    .fetch_pause_i     (fetch_pause),
    .btb_upd_valid_i   (btb_upd_valid),
    .btb_upd_pc_i      (btb_upd_pc),
    .btb_upd_taken_i   (btb_upd_taken),
    .btb_upd_target_i  (btb_upd_target),
    .btb_upd_is_call_i (btb_upd_is_call),
    .btb_upd_is_ret_i  (btb_upd_is_ret),
    .pmp_if_req_o      (if_pmp_req),
    .pmp_if_resp_i     (if_pmp_resp),
    .ex_valid_o        (ex_valid),
    .ex_pc_o           (ex_pc),
    .ex_insn_o         (ex_insn),
    .ex_is_comp_o      (ex_is_rvc),
    .ex_len_o          (ex_len),
    .ex_pred_taken_o   (ex_pred_taken),
    .ex_pred_target_o  (ex_pred_target),
    .ex_fault_o        (ex_fetch_err),
    .ex_fault_access_o (ex_pmp_err),
    .ex_fault_addr_o   (ex_fault_addr),
    .ex_ready_i        (ex_ready),
    .fi_ecc_sbe_o      (icache_sbe),
    .fi_ecc_dbe_o      (icache_dbe),
    .fi_fsm_err_o      (icache_fi_fsm_err)
  );

  // -------------------------------------------------------------------------
  // Stage 2: Decode + Integer Regfile + ALU/Bitmanip/MUL/DIV
  // -------------------------------------------------------------------------
  mgv_decode #(
    .BM_EN        (BM_EN),
    .FPU_EN       (FPU_EN),
    .CFI_EN       (CFI_EN),
    .ZCB_EN       (ZCB_EN),
    .ZCMP_EN      (ZCMP_EN),
    .USER_MODE_EN (USER_MODE_EN)
  ) u_decode (
    .ex_insn_i       (ex_insn),
    .ex_is_rvc_i     (ex_is_rvc),
    .lpe_active_i    (cfi_lpe_active),
    .sse_active_i    (cfi_sse_active),
    .rs1_addr_o      (dec_rs1_addr),
    .rs2_addr_o      (dec_rs2_addr),
    .rs3_addr_o      (dec_rs3_addr),
    .rd_addr_o       (dec_rd_addr),
    .uses_rs1_o      (dec_uses_rs1),
    .uses_rs2_o      (dec_uses_rs2),
    .rd_wen_o        (dec_rd_wen),
    .is_fp_rs1_o     (dec_is_fp_rs1),
    .is_fp_rs2_o     (dec_is_fp_rs2),
    .is_fp_rs3_o     (dec_is_fp_rs3),
    .is_fp_rd_o      (dec_is_fp_rd),
    .alu_op_o        (dec_alu_op),
    .alu_src_a_pc_o  (dec_alu_src_a_pc),
    .alu_src_b_imm_o (dec_alu_src_b_imm),
    .br_op_o         (dec_br_op),
    .mul_op_o        (dec_mul_op),
    .div_op_o        (dec_div_op),
    .lsu_op_o        (dec_lsu_op),
    .csr_op_o        (dec_csr_op),
    .csr_use_imm_o   (dec_csr_use_imm),
    .csr_addr_o      (dec_csr_addr),
    .sys_op_o        (dec_sys_op),
    .bm_op_o         (dec_bm_op),
    .fp_op_o         (dec_fp_op),
    .fp_rm_o         (dec_fp_rm),
    .cfi_op_o        (dec_cfi_op),
    .lpad_imm20_o    (dec_lpad_imm20),
    .zcmp_op_o       (dec_zcmp_op),
    .zcmp_rlist_o    (dec_zcmp_rlist),
    .zcmp_spimm_o    (dec_zcmp_spimm),
    .zcmp_r1s_o      (dec_zcmp_r1s),
    .zcmp_r2s_o      (dec_zcmp_r2s),
    .imm_o           (dec_imm),
    .illegal_o       (dec_illegal)
  );

  // Route x7 on rs1 port during LPAD for Zicfilp label checking.
  // Decode LPAD directly from raw instruction bits to keep u_decode off rf_rs1_addr.
  logic dec_is_lpad_fast;
  assign dec_is_lpad_fast = CFI_EN && cfi_lpe_active && (!ex_is_rvc) &&
                            (ex_insn[6:0] == 7'b0010111) && (ex_insn[11:7] == 5'd0);
  assign rf_rs1_addr      = dec_is_lpad_fast ? 5'd7 : dec_rs1_addr;
  assign rf_rs2_addr      = zcmp_rf_ren ? zcmp_rf_raddr : dec_rs2_addr;

  rv_regfile #(
    .ECC_EN (ECC_EN)
  ) u_regfile (
    .clk         (clk),
    .rst         (rst),
    .ra_en_i     (ex_valid && (dec_uses_rs1 || dec_is_lpad_fast)),
    .ra_addr_i   (rf_rs1_addr),
    .ra_data_o   (rf_rs1_data),
    .rb_en_i     (zcmp_rf_ren || (ex_valid && dec_uses_rs2)),
    .rb_addr_i   (rf_rs2_addr),
    .rb_data_o   (rf_rs2_data),
    .we_i        (rf_we),
    .waddr_i     (rf_waddr),
    .wdata_i     (rf_wdata),
    .dbg_raddr_i (dbg_rf_raddr),
    .dbg_rdata_o (dbg_rf_rdata),
    .dbg_we_i    (dbg_rf_we),
    .dbg_waddr_i (dbg_rf_waddr),
    .dbg_wdata_i (dbg_rf_wdata),
    .ecc_sbe_o   (rf_sbe),
    .ecc_dbe_o   (rf_dbe)
  );

  assign alu_op_a = dec_alu_src_a_pc ? ex_pc : rf_rs1_data;
  assign alu_op_b = dec_alu_src_b_imm ? dec_imm : rf_rs2_data;

  mgv_alu_dsp_bm #(
    .FAST_MUL (FAST_MUL),
    .BM_EN    (BM_EN)
  ) u_alu_dsp_bm (
    .clk          (clk),
    .rst          (rst),
    .alu_op_i     (dec_alu_op),
    .op_a_i       (alu_op_a),
    .op_b_i       (alu_op_b),
    .alu_res_o    (alu_res),
    .br_op_i      (dec_br_op),
    .rs1_i        (rf_rs1_data),
    .rs2_i        (rf_rs2_data),
    .br_taken_o   (br_taken),
    .bm_op_i      (dec_bm_op),
    .bm_res_o     (bm_res),
    .mul_active_i (mul_active),
    .mul_op_i     (dec_mul_op),
    .mul_flush_i  (mul_flush),
    .mul_busy_o   (mul_busy),
    .mul_done_o   (mul_done),
    .mul_res_o    (mul_res),
    .div_active_i (div_active),
    .div_op_i     (dec_div_op),
    .div_flush_i  (div_flush),
    .div_busy_o   (div_busy),
    .div_done_o   (div_done),
    .div_res_o    (div_res)
  );

  // -------------------------------------------------------------------------
  // RV32F Floating-Point Unit Wrapper
  // -------------------------------------------------------------------------
  mgv_fpu_wrap #(
    .FPU_EN (FPU_EN),
    .ECC_EN (ECC_EN)
  ) u_fpu (
    .clk             (clk),
    .rst             (rst),
    .fp_active_i     (fp_active),
    .fp_op_i         (dec_fp_op),
    .fp_rm_i         (dec_fp_rm),
    .fp_flush_i      (fp_flush),
    .fp_rs1_addr_i   (dec_rs1_addr),
    .fp_rs2_addr_i   (dec_rs2_addr),
    .fp_rs3_addr_i   (dec_rs3_addr),
    .fp_rd_addr_i    (dec_rd_addr),
    .int_rs1_i       (rf_rs1_data),
    .fp_lsu_we_i     (fp_lsu_we),
    .fp_lsu_waddr_i  (fp_lsu_waddr),
    .fp_lsu_wdata_i  (fp_lsu_wdata),
    .fp_rs2_data_o   (fp_rs2_data),
    .fp_busy_o       (fp_busy),
    .fp_done_o       (fp_done),
    .fp_int_we_o     (fp_int_we),
    .fp_int_res_o    (fp_int_res),
    .fp_rd_we_o      (fp_rd_we_unused),
    .fp_rd_data_o    (fp_rd_data_unused),
    .rm_illegal_o    (fp_rm_illegal),
    .fcsr_o          (fcsr),
    .fcsr_wr_en_i    (fcsr_wr_en),
    .fcsr_wr_addr_i  (fcsr_wr_addr),
    .fcsr_wr_wdata_i (fcsr_wr_wdata),
    .fp_dirty_o      (fp_dirty),
    .ecc_sbe_o       (fp_sbe),
    .ecc_dbe_o       (fp_dbe)
  );

  // -------------------------------------------------------------------------
  // Zicfilp / Zicfiss Control-Flow Integrity Unit
  // -------------------------------------------------------------------------
  mgv_cfi #(
    .CFI_EN (CFI_EN)
  ) u_cfi (
    .clk                (clk),
    .rst                (rst),
    .priv_i             (cur_priv),
    .debug_mode_i       (debug_mode),
    .mseccfg_mlpe_i     (mseccfg_mlpe),
    .menvcfg_lpe_i      (menvcfg_lpe),
    .menvcfg_sse_i      (menvcfg_sse),
    .insn_valid_i       (cfi_insn_valid),
    .insn_commit_i      (cfi_insn_commit),
    .pc_i               (ex_pc),
    .is_lpad_i          (dec_cfi_op == RV_CFI_LPAD),
    .lpad_imm20_i       (dec_lpad_imm20),
    .x7_val_i           (rf_rs1_data),
    .is_indirect_jmp_i  (cfi_is_indirect_jmp),
    .jmp_rs1_i          (cfi_jmp_rs1),
    .trap_enter_i       (cfi_trap_enter),
    .mpelp_save_o       (cfi_mpelp_save),
    .mret_i             (cfi_mret),
    .mpelp_restore_i    (cfi_mpelp_restore),
    .mret_target_priv_i (cfi_mret_target_priv),
    .lpe_active_o       (cfi_lpe_active),
    .elp_o              (cfi_elp_unused),
    .lpe_fault_o        (cfi_lpe_fault),
    .ssp_csr_wr_i       (cfi_ssp_csr_wr),
    .ssp_csr_wdata_i    (cfi_ssp_csr_wdata),
    .ssp_o              (cfi_ssp),
    .ssp_csr_ok_o       (cfi_ssp_csr_ok),
    .ss_commit_push_i   (cfi_ss_commit_push),
    .ss_commit_pop_i    (cfi_ss_commit_pop),
    .ss_pop_data_i      (cfi_ss_pop_data),
    .ss_rs1_val_i       (cfi_ss_rs1_val),
    .sse_active_o       (cfi_sse_active),
    .ss_push_addr_o     (cfi_ss_push_addr),
    .ss_pop_addr_o      (cfi_ss_pop_addr),
    .ss_misalign_o      (cfi_ss_misalign_unused),
    .ss_fault_o         (cfi_ss_fault),
    .cfi_fault_o        (cfi_fault_unused),
    .cfi_fault_cause_o  (cfi_fault_cause_unused),
    .cfi_fault_tval_o   (cfi_fault_tval_unused)
  );

  // -------------------------------------------------------------------------
  // Load/Store Unit (S-AHB5 Master)
  // -------------------------------------------------------------------------
  mgv_lsu #(
    .FI_HARDEN_EN (FI_HARDEN_EN)
  ) u_lsu (
    .clk               (clk),
    .rst               (rst),
    .req_valid_i       (lsu_req_valid),
    .lsu_op_i          (lsu_op),
    .is_fp_i           (lsu_is_fp),
    .is_ss_amo_i       (lsu_is_ss_amo),
    .ss_access_fault_i (lsu_ss_access_fault),
    .addr_i            (lsu_addr),
    .wdata_i           (lsu_wdata),
    .rd_addr_i         (lsu_rd_addr),
    .cur_priv_i        (cur_priv),
    .debug_mode_i      (debug_mode),
    .cur_wid_i         (cur_wid),
    .trig_kill_i       (lsu_trig_kill),
    .flush_i           (lsu_flush),
    .lsu_pmp_req_o     (lsu_pmp_req),
    .lsu_pmp_resp_i    (lsu_pmp_resp),
    .sahb_m2s_o        (sahb_m2s_o),
    .sahb_s2m_i        (sahb_s2m_i),
    .busy_o            (lsu_busy),
    .done_o            (lsu_done),
    .wb_en_o           (lsu_wb_en),
    .wb_is_fp_o        (lsu_wb_is_fp),
    .wb_addr_o         (lsu_wb_addr),
    .wb_data_o         (lsu_wb_data),
    .fault_o           (lsu_fault),
    .fault_cause_o     (lsu_fault_cause),
    .fault_addr_o      (lsu_fault_addr),
    .fi_fsm_err_o      (lsu_fi_fsm_err),
    .rvfi_mem_addr_o   (lsu_rvfi_mem_addr),
    .rvfi_mem_rmask_o  (lsu_rvfi_mem_rmask),
    .rvfi_mem_wmask_o  (lsu_rvfi_mem_wmask),
    .rvfi_mem_rdata_o  (lsu_rvfi_mem_rdata),
    .rvfi_mem_wdata_o  (lsu_rvfi_mem_wdata)
  );

  // -------------------------------------------------------------------------
  // Execution, CSR, Trap, Interrupt, Debug & RVFI Controller
  // -------------------------------------------------------------------------
  mgv_ex_ctrl #(
    .USER_MODE_EN (USER_MODE_EN),
    .DBG_EN       (DBG_EN),
    .PMP_EN       (PMP_EN),
    .BM_EN        (BM_EN),
    .FPU_EN       (FPU_EN),
    .CFI_EN       (CFI_EN),
    .ZCMP_EN      (ZCMP_EN),
    .WG_EN        (WG_EN),
    .RV_IRQ_CTRL  (RV_IRQ_CTRL),
    .FI_HARDEN_EN (FI_HARDEN_EN),
    .RESET_PC     (RESET_PC),
    .HART_ID      (HART_ID)
  ) u_ex_ctrl (
    .clk                    (clk),
    .rst                    (rst),
    .init_pc_i              (init_pc_i),
    .ex_valid_i             (ex_valid),
    .ex_pc_i                (ex_pc),
    .ex_insn_i              (ex_insn),
    .ex_len_i               (ex_len),
    .ex_is_rvc_i            (ex_is_rvc),
    .ex_pred_taken_i        (ex_pred_taken),
    .ex_pred_target_i       (ex_pred_target),
    .ex_fetch_err_i         (ex_fetch_err),
    .ex_pmp_err_i           (ex_pmp_err),
    .ex_fault_addr_i        (ex_fault_addr),
    .ex_ready_o             (ex_ready),
    .redirect_valid_o       (redirect_valid),
    .redirect_pc_o          (redirect_pc),
    .fetch_pause_o          (fetch_pause),
    .icache_inv_all_o       (icache_inv_all),
    .btb_upd_valid_o        (btb_upd_valid),
    .btb_upd_pc_o           (btb_upd_pc),
    .btb_upd_taken_o        (btb_upd_taken),
    .btb_upd_target_o       (btb_upd_target),
    .btb_upd_is_call_o      (btb_upd_is_call),
    .btb_upd_is_ret_o       (btb_upd_is_ret),
    .rs1_addr_i             (dec_rs1_addr),
    .rs2_addr_i             (dec_rs2_addr),
    .rd_addr_i              (dec_rd_addr),
    .rd_wen_i               (dec_rd_wen),
    .br_op_i                (dec_br_op),
    .mul_op_i               (dec_mul_op),
    .div_op_i               (dec_div_op),
    .lsu_op_i               (dec_lsu_op),
    .csr_op_i               (dec_csr_op),
    .csr_use_imm_i          (dec_csr_use_imm),
    .csr_addr_i             (dec_csr_addr),
    .sys_op_i               (dec_sys_op),
    .bm_op_i                (dec_bm_op),
    .fp_op_i                (dec_fp_op),
    .cfi_op_i               (dec_cfi_op),
    .zcmp_op_i              (dec_zcmp_op),
    .zcmp_rlist_i           (dec_zcmp_rlist),
    .zcmp_spimm_i           (dec_zcmp_spimm),
    .zcmp_r1s_i             (dec_zcmp_r1s),
    .zcmp_r2s_i             (dec_zcmp_r2s),
    .illegal_i              (dec_illegal),
    .rs1_data_i             (rf_rs1_data),
    .rs2_data_i             (rf_rs2_data),
    .zcmp_rf_ren_o          (zcmp_rf_ren),
    .zcmp_rf_raddr_o        (zcmp_rf_raddr),
    .rf_we_o                (rf_we),
    .rf_waddr_o             (rf_waddr),
    .rf_wdata_o             (rf_wdata),
    .dbg_rf_raddr_o         (dbg_rf_raddr),
    .dbg_rf_rdata_i         (dbg_rf_rdata),
    .dbg_rf_we_o            (dbg_rf_we),
    .dbg_rf_waddr_o         (dbg_rf_waddr),
    .dbg_rf_wdata_o         (dbg_rf_wdata),
    .alu_res_i              (alu_res),
    .bm_res_i               (bm_res),
    .br_taken_i             (br_taken),
    .mul_active_o           (mul_active),
    .mul_flush_o            (mul_flush),
    .mul_busy_i             (mul_busy),
    .mul_done_i             (mul_done),
    .mul_res_i              (mul_res),
    .div_active_o           (div_active),
    .div_flush_o            (div_flush),
    .div_busy_i             (div_busy),
    .div_done_i             (div_done),
    .div_res_i              (div_res),
    .fp_active_o            (fp_active),
    .fp_flush_o             (fp_flush),
    .fp_lsu_we_o            (fp_lsu_we),
    .fp_lsu_waddr_o         (fp_lsu_waddr),
    .fp_lsu_wdata_o         (fp_lsu_wdata),
    .fp_rs2_data_i          (fp_rs2_data),
    .fp_busy_i              (fp_busy),
    .fp_done_i              (fp_done),
    .fp_int_we_i            (fp_int_we),
    .fp_int_res_i           (fp_int_res),
    .fp_rm_illegal_i        (fp_rm_illegal),
    .fcsr_i                 (fcsr),
    .fcsr_wr_en_o           (fcsr_wr_en),
    .fcsr_wr_addr_o         (fcsr_wr_addr),
    .fcsr_wr_wdata_o        (fcsr_wr_wdata),
    .fp_dirty_i             (fp_dirty),
    .mseccfg_mlpe_o         (mseccfg_mlpe),
    .menvcfg_lpe_o          (menvcfg_lpe),
    .menvcfg_sse_o          (menvcfg_sse),
    .cfi_insn_valid_o       (cfi_insn_valid),
    .cfi_insn_commit_o      (cfi_insn_commit),
    .cfi_is_indirect_jmp_o  (cfi_is_indirect_jmp),
    .cfi_jmp_rs1_o          (cfi_jmp_rs1),
    .cfi_trap_enter_o       (cfi_trap_enter),
    .cfi_mpelp_save_i       (cfi_mpelp_save),
    .cfi_mret_o             (cfi_mret),
    .cfi_mpelp_restore_o    (cfi_mpelp_restore),
    .cfi_mret_target_priv_o (cfi_mret_target_priv),
    .cfi_lpe_fault_i        (cfi_lpe_fault),
    .cfi_ssp_csr_wr_o       (cfi_ssp_csr_wr),
    .cfi_ssp_csr_wdata_o    (cfi_ssp_csr_wdata),
    .cfi_ssp_i              (cfi_ssp),
    .cfi_ssp_csr_ok_i       (cfi_ssp_csr_ok),
    .cfi_ss_commit_push_o   (cfi_ss_commit_push),
    .cfi_ss_commit_pop_o    (cfi_ss_commit_pop),
    .cfi_ss_pop_data_o      (cfi_ss_pop_data),
    .cfi_ss_rs1_val_o       (cfi_ss_rs1_val),
    .cfi_ss_push_addr_i     (cfi_ss_push_addr),
    .cfi_ss_pop_addr_i      (cfi_ss_pop_addr),
    .cfi_ss_fault_i         (cfi_ss_fault),
    .lsu_req_valid_o        (lsu_req_valid),
    .lsu_op_o               (lsu_op),
    .lsu_is_fp_o            (lsu_is_fp),
    .lsu_is_ss_amo_o        (lsu_is_ss_amo),
    .lsu_ss_access_fault_o  (lsu_ss_access_fault),
    .lsu_addr_o             (lsu_addr),
    .lsu_wdata_o            (lsu_wdata),
    .lsu_rd_addr_o          (lsu_rd_addr),
    .lsu_trig_kill_o        (lsu_trig_kill),
    .lsu_flush_o            (lsu_flush),
    .lsu_busy_i             (lsu_busy),
    .lsu_done_i             (lsu_done),
    .lsu_wb_en_i            (lsu_wb_en),
    .lsu_wb_is_fp_i         (lsu_wb_is_fp),
    .lsu_wb_addr_i          (lsu_wb_addr),
    .lsu_wb_data_i          (lsu_wb_data),
    .lsu_fault_i            (lsu_fault),
    .lsu_fault_cause_i      (lsu_fault_cause),
    .lsu_fault_addr_i       (lsu_fault_addr),
    .lsu_rvfi_mem_addr_i    (lsu_rvfi_mem_addr),
    .lsu_rvfi_mem_rmask_i   (lsu_rvfi_mem_rmask),
    .lsu_rvfi_mem_wmask_i   (lsu_rvfi_mem_wmask),
    .lsu_rvfi_mem_rdata_i   (lsu_rvfi_mem_rdata),
    .lsu_rvfi_mem_wdata_i   (lsu_rvfi_mem_wdata),
    .pmp_csr_wr_o           (pmp_csr_wr),
    .pmp_csr_addr_o         (pmp_csr_addr),
    .pmp_csr_wdata_o        (pmp_csr_wdata),
    .pmp_csr_rdata_i        (pmp_csr_rdata),
    .pmp_csr_illegal_i      (pmp_csr_illegal),
    .trig_csr_wr_o          (trig_csr_wr),
    .trig_csr_addr_o        (trig_csr_addr),
    .trig_csr_wdata_o       (trig_csr_wdata),
    .trig_csr_rdata_i       (trig_csr_rdata),
    .trig_csr_illegal_i     (trig_csr_illegal),
    .trig_if_valid_o        (trig_if_valid),
    .trig_if_pc_o           (trig_if_pc),
    .trig_lsu_valid_o       (trig_lsu_valid),
    .trig_lsu_wr_o          (trig_lsu_wr),
    .trig_lsu_addr_o        (trig_lsu_addr),
    .trig_hit_i             (trig_hit),
    .cur_priv_o             (cur_priv),
    .debug_mode_o           (debug_mode),
    .cur_wid_o              (cur_wid),
    .sw_irq_i               (sw_irq_i),
    .timer_irq_i            (timer_irq_i),
    .ext_irq_i              (ext_irq_i),
    .mtime_i                (mtime_i),
    .clic_irq_i             (clic_irq_i),
    .clic_ack_o             (clic_ack_o),
    .clic_ack_id_o          (clic_ack_id_o),
    .mintstatus_mil_o       (mintstatus_mil_o),
    .mintthresh_o           (mintthresh_o),
    .dm_req_i               (dm_req_i),
    .dm_resp_o              (dm_resp_o),
    .sleeping_o             (sleeping_o),
    .lockup_o               (lockup_o),
    .fi_fsm_err_o           (ex_fi_fsm_err)
`ifndef SYNTHESIS
`ifdef RVFI
    ,.rvfi_o                (rvfi_o)
`endif
`endif
  );

  // -------------------------------------------------------------------------
  // Optional PMP / Smepmp Checker
  // -------------------------------------------------------------------------
  generate
    if (PMP_EN) begin : gen_pmp
      rv_pmp #(
        .NUM_REGIONS (PMP_REGIONS),
        .SMEPMP_EN   (1'b1)
      ) u_pmp (
        .clk           (clk),
        .rst           (rst),
        .csr_wr_i      (pmp_csr_wr),
        .csr_addr_i    (pmp_csr_addr),
        .csr_wdata_i   (pmp_csr_wdata),
        .csr_rdata_o   (pmp_csr_rdata),
        .csr_illegal_o (pmp_csr_illegal),
        .if_req_i      (if_pmp_req),
        .if_resp_o     (if_pmp_resp),
        .lsu_req_i     (lsu_pmp_req),
        .lsu_resp_o    (lsu_pmp_resp)
      );
    end else begin : gen_no_pmp
      assign pmp_csr_rdata   = 32'h0000_0000;
      assign pmp_csr_illegal = 1'b1;
      assign if_pmp_resp     = {1'b1, 1'b0};
      assign lsu_pmp_resp    = {1'b1, 1'b0};

      logic _unused_no_pmp;
      assign _unused_no_pmp = &{
        1'b0, pmp_csr_wr, pmp_csr_addr, pmp_csr_wdata, if_pmp_req, lsu_pmp_req
      };
    end
  endgenerate

  // -------------------------------------------------------------------------
  // Optional Sdtrig Debug Triggers
  // -------------------------------------------------------------------------
  generate
    if (DBG_EN) begin : gen_trig
      rv_triggers #(
        .NUM_TRIGGERS (TRIG_COMPS)
      ) u_triggers (
        .clk           (clk),
        .rst           (rst),
        .csr_wr_i      (trig_csr_wr),
        .csr_addr_i    (trig_csr_addr),
        .csr_wdata_i   (trig_csr_wdata),
        .csr_rdata_o   (trig_csr_rdata),
        .csr_illegal_o (trig_csr_illegal),
        .priv_i        (cur_priv),
        .debug_mode_i  (debug_mode),
        .if_valid_i    (trig_if_valid),
        .if_pc_i       (trig_if_pc),
        .lsu_valid_i   (trig_lsu_valid),
        .lsu_wr_i      (trig_lsu_wr),
        .lsu_addr_i    (trig_lsu_addr),
        .trig_hit_o    (trig_hit)
      );
    end else begin : gen_no_trig
      assign trig_csr_rdata   = 32'h0000_0000;
      assign trig_csr_illegal = 1'b1;
      assign trig_hit         = RV_TRIG_HIT_IDLE;

      logic _unused_no_trig;
      assign _unused_no_trig = &{
        1'b0, trig_csr_wr, trig_csr_addr, trig_csr_wdata,
        trig_if_valid, trig_if_pc, trig_lsu_valid, trig_lsu_wr, trig_lsu_addr
      };
    end
  endgenerate

  assign fi_fsm_err_o = icache_fi_fsm_err | lsu_fi_fsm_err | ex_fi_fsm_err;
  assign fi_ecc_sbe_o = icache_sbe | rf_sbe | fp_sbe;
  assign fi_ecc_dbe_o = icache_dbe | rf_dbe | fp_dbe;

  logic _unused_mgv_top;
  assign _unused_mgv_top = &{
    1'b0, dec_is_fp_rs1, dec_is_fp_rs2, dec_is_fp_rs3, dec_is_fp_rd,
    fp_rd_we_unused, fp_rd_data_unused, cfi_elp_unused,
    cfi_ss_misalign_unused, cfi_fault_unused, cfi_fault_cause_unused,
    cfi_fault_tval_unused
  };

endmodule
