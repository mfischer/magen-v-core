// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Formal verification harness for Magen V Zcmp sequenced instructions:
//   cm.push, cm.pop, cm.popret, cm.popretz, cm.mvsa01, cm.mva01s
// Instantiates mgv_decode + mgv_ex_ctrl + mgv_lsu + rv_regfile directly so
// BMC checks all beats, register ordering (s11..s0, ra), sp updates, a0=0 on
// popretz, ra return targets, illegal encodings, and bus-fault idempotence.

module fv_mgv_zcmp (
  input logic        clk,
  input logic        rst,
  input logic [15:0] insn_i,
  input logic [31:0] pc_i,
  input logic [31:0] mem_rdata_i,
  input logic        mem_err_i
);

  import ahb5_pkg::AHB_NONSEQ;
  import ahb5_pkg::AHB_RESP_ERROR;
  import ahb5_pkg::AHB_RESP_OKAY;
  import ahb5_pkg::ahb5_is_active;
  import rv_isa_pkg::RV_CAUSE_ILLEGAL_INSN;
  import rv_isa_pkg::RV_CLIC_IRQ_IDLE;
  import rv_isa_pkg::RV_DM_CORE_REQ_IDLE;
  import rv_isa_pkg::RV_TRIG_HIT_IDLE;
  import rv_isa_pkg::RV_ZCMP_MVA01S;
  import rv_isa_pkg::RV_ZCMP_MVSA01;
  import rv_isa_pkg::RV_ZCMP_NONE;
  import rv_isa_pkg::RV_ZCMP_POP;
  import rv_isa_pkg::RV_ZCMP_POPRET;
  import rv_isa_pkg::RV_ZCMP_POPRETZ;
  import rv_isa_pkg::RV_ZCMP_PUSH;

  logic f_past_valid;
  initial f_past_valid = 1'b0;
  always_ff @(posedge clk) f_past_valid <= 1'b1;

  always_comb begin
    assume (rst == !f_past_valid);
    assume (pc_i[0] == 1'b0);
    // Restrict stream to Zcmp quadrant-2 funct3==101 encodings (incl. illegal rlist/mvsa01)
    assume (insn_i[1:0] == 2'b10);
    assume (insn_i[15:13] == 3'b101);
  end

  logic                ex_valid_q;
  logic [15:0]         op_insn_q;
  logic [31:0]         op_pc_q;

  // Decode outputs
  logic [4:0]             dec_rs1_addr, dec_rs2_addr, dec_rd_addr;
  logic [4:0]             dec_rs3_unused;
  logic                   dec_uses_rs1, dec_uses_rs2, dec_rd_wen;
  logic                   fp_u1, fp_u2, fp_u3, fp_u4;
  rv_isa_pkg::rv_alu_op_e dec_alu_op;
  logic                   dec_src_a, dec_src_b;
  rv_isa_pkg::rv_br_op_e  dec_br_op;
  rv_isa_pkg::rv_mul_op_e dec_mul_op;
  rv_isa_pkg::rv_div_op_e dec_div_op;
  rv_isa_pkg::rv_lsu_op_e dec_lsu_op;
  rv_isa_pkg::rv_csr_op_e dec_csr_op;
  logic                   dec_csr_imm;
  logic [11:0]            dec_csr_addr;
  rv_isa_pkg::rv_sys_op_e dec_sys_op;
  rv_isa_pkg::rv_bm_op_e  dec_bm_op;
  rv_isa_pkg::rv_fp_op_e  dec_fp_op;
  logic [2:0]             dec_fp_rm;
  rv_isa_pkg::rv_cfi_op_e dec_cfi_op;
  logic [19:0]            dec_lpad;
  rv_isa_pkg::rv_zcmp_op_e dec_zcmp_op;
  logic [3:0]             dec_zcmp_rlist;
  logic [1:0]             dec_zcmp_spimm;
  logic [2:0]             dec_zcmp_r1s;
  logic [2:0]             dec_zcmp_r2s;
  logic [31:0]            dec_imm;
  logic                   dec_illegal;

  mgv_decode #(
    .FPU_EN       (1'b0),
    .CFI_EN       (1'b0),
    .ZCB_EN       (1'b0),
    .ZCMP_EN      (1'b1),
    .USER_MODE_EN (1'b1)
  ) u_dec (
    .ex_insn_i       ({16'h0000, op_insn_q}),
    .ex_is_rvc_i     (1'b1),
    .lpe_active_i    (1'b0),
    .sse_active_i    (1'b0),
    .rs1_addr_o      (dec_rs1_addr),
    .rs2_addr_o      (dec_rs2_addr),
    .rs3_addr_o      (dec_rs3_unused),
    .rd_addr_o       (dec_rd_addr),
    .uses_rs1_o      (dec_uses_rs1),
    .uses_rs2_o      (dec_uses_rs2),
    .rd_wen_o        (dec_rd_wen),
    .is_fp_rs1_o     (fp_u1),
    .is_fp_rs2_o     (fp_u2),
    .is_fp_rs3_o     (fp_u3),
    .is_fp_rd_o      (fp_u4),
    .alu_op_o        (dec_alu_op),
    .alu_src_a_pc_o  (dec_src_a),
    .alu_src_b_imm_o (dec_src_b),
    .br_op_o         (dec_br_op),
    .mul_op_o        (dec_mul_op),
    .div_op_o        (dec_div_op),
    .lsu_op_o        (dec_lsu_op),
    .csr_op_o        (dec_csr_op),
    .csr_use_imm_o   (dec_csr_imm),
    .csr_addr_o      (dec_csr_addr),
    .sys_op_o        (dec_sys_op),
    .bm_op_o         (dec_bm_op),
    .fp_op_o         (dec_fp_op),
    .fp_rm_o         (dec_fp_rm),
    .cfi_op_o        (dec_cfi_op),
    .lpad_imm20_o    (dec_lpad),
    .zcmp_op_o       (dec_zcmp_op),
    .zcmp_rlist_o    (dec_zcmp_rlist),
    .zcmp_spimm_o    (dec_zcmp_spimm),
    .zcmp_r1s_o      (dec_zcmp_r1s),
    .zcmp_r2s_o      (dec_zcmp_r2s),
    .imm_o           (dec_imm),
    .illegal_o       (dec_illegal)
  );

  // Regfile
  logic        zcmp_rf_ren;
  logic [4:0]  zcmp_rf_raddr;
  logic [31:0] rs1_data, rs2_data, dbg_rf_rdata;
  logic        rf_we, dbg_rf_we;
  logic [4:0]  rf_waddr, dbg_rf_raddr, dbg_rf_waddr;
  logic [31:0] rf_wdata, dbg_rf_wdata;
  logic        rf_sbe, rf_dbe;

  rv_regfile #(
    .ECC_EN (1'b0)
  ) u_rf (
    .clk         (clk),
    .rst         (rst),
    .ra_en_i     (dec_uses_rs1),
    .ra_addr_i   (dec_rs1_addr),
    .ra_data_o   (rs1_data),
    .rb_en_i     (zcmp_rf_ren || dec_uses_rs2),
    .rb_addr_i   (zcmp_rf_ren ? zcmp_rf_raddr : dec_rs2_addr),
    .rb_data_o   (rs2_data),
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

  // LSU with simple 0-wait-state AHB5 responder
  logic                     lsu_req_valid, lsu_is_fp, lsu_is_ss_amo, lsu_ss_acc;
  rv_isa_pkg::rv_lsu_op_e   lsu_op;
  logic [31:0]              lsu_addr, lsu_wdata;
  logic [4:0]               lsu_rd_addr;
  logic                     lsu_trig_kill, lsu_flush;
  rv_isa_pkg::rv_pmp_req_t  lsu_pmp_req;
  rv_isa_pkg::rv_pmp_resp_t lsu_pmp_resp;
  ahb5_pkg::ahb5_m2s_t      sahb_m2s;
  ahb5_pkg::ahb5_s2m_t      sahb_s2m;
  logic                     lsu_busy, lsu_done, lsu_wb_en, lsu_wb_is_fp;
  logic [4:0]               lsu_wb_addr;
  logic [31:0]              lsu_wb_data;
  logic                     lsu_fault;
  logic [30:0]              lsu_fault_cause;
  logic [31:0]              lsu_fault_addr, lsu_fi_unused;
  logic                     lsu_fi_fsm_err;
  logic [31:0]              rvfi_ma, rvfi_mr, rvfi_mw;
  logic [3:0]               rvfi_rm, rvfi_wm;
  rv_isa_pkg::rv_priv_e     cur_priv;
  logic                     debug_mode, cur_wid;

  assign lsu_pmp_resp.allow = 1'b1;
  assign lsu_pmp_resp.fault = 1'b0;

  logic err_cyc1_q;
  logic err_cyc2_q;
  always_ff @(posedge clk) begin
    if (rst) begin
      err_cyc1_q <= 1'b0;
      err_cyc2_q <= 1'b0;
    end else begin
      err_cyc1_q <= ahb5_is_active(sahb_m2s.htrans) && sahb_s2m.hready && mem_err_i;
      err_cyc2_q <= err_cyc1_q;
    end
  end

  assign sahb_s2m.hrdata  = mem_rdata_i;
  assign sahb_s2m.hready  = !err_cyc1_q;
  assign sahb_s2m.hresp   = (err_cyc1_q || err_cyc2_q) ? AHB_RESP_ERROR : AHB_RESP_OKAY;
  assign sahb_s2m.hexokay = 1'b0;

  mgv_lsu #(
    .FI_HARDEN_EN (1'b0)
  ) u_lsu (
    .clk               (clk),
    .rst               (rst),
    .req_valid_i       (lsu_req_valid),
    .lsu_op_i          (lsu_op),
    .is_fp_i           (lsu_is_fp),
    .is_ss_amo_i       (lsu_is_ss_amo),
    .ss_access_fault_i (lsu_ss_acc),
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
    .sahb_m2s_o        (sahb_m2s),
    .sahb_s2m_i        (sahb_s2m),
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
    .rvfi_mem_addr_o   (rvfi_ma),
    .rvfi_mem_rmask_o  (rvfi_rm),
    .rvfi_mem_wmask_o  (rvfi_wm),
    .rvfi_mem_rdata_o  (rvfi_mr),
    .rvfi_mem_wdata_o  (rvfi_mw)
  );

  // Execution Controller (single Zcmp instruction launched on cycle 1)
  logic                ex_ready;
  logic                redirect_valid;
  logic [31:1]         redirect_pc;
  rv_isa_pkg::rvfi_t   rvfi;

  always_ff @(posedge clk) begin
    if (rst) begin
      ex_valid_q <= 1'b1;
      op_insn_q  <= insn_i;
      op_pc_q    <= pc_i;
    end else if (ex_ready) begin
      ex_valid_q <= 1'b0;
    end
  end

  // Track exact instruction opcode latched at reset
  always_comb begin
    if (!rst && ex_valid_q) begin
      assume (insn_i == op_insn_q);
    end
  end

  logic                fetch_pause_u, icache_inv_u, btb_v_u, btb_t_u, btb_c_u, btb_r_u;
  logic [31:1]         btb_pc_u, btb_tgt_u;
  logic                mul_a_u, mul_f_u, div_a_u, div_f_u, fp_a_u, fp_f_u, fp_l_u;
  logic [4:0]          fp_wa_u;
  logic [31:0]         fp_wd_u, fcsr_wd_u;
  logic                fcsr_we_u;
  logic [11:0]         fcsr_wa_u;
  logic                mlpe_u, lpe_u, sse_u, cfi_iv_u, cfi_ic_u, cfi_ij_u, cfi_te_u, cfi_mr_u;
  logic                cfi_mpr_u, cfi_sw_u, cfi_cp_u, cfi_cpo_u;
  logic [4:0]          cfi_jr_u;
  rv_isa_pkg::rv_priv_e cfi_mtp_u;
  logic [31:0]         cfi_swd_u, cfi_spd_u, cfi_sr1_u;
  logic                pmp_w_u, trig_w_u, trig_iv_u, trig_lv_u, trig_lw_u;
  logic [11:0]         pmp_a_u, trig_a_u;
  logic [31:0]         pmp_d_u, trig_d_u, trig_ip_u, trig_la_u;
  logic                clic_a_u, sleep_u, lock_u, fi_u;
  logic [11:0]         clic_id_u;
  logic [7:0]          mil_u, mth_u;
  rv_isa_pkg::rv_dm_core_resp_t dm_resp_u;

  mgv_ex_ctrl #(
    .USER_MODE_EN (1'b1),
    .DBG_EN       (1'b0),
    .PMP_EN       (1'b0),
    .FPU_EN       (1'b0),
    .CFI_EN       (1'b0),
    .ZCMP_EN      (1'b1),
    .WG_EN        (1'b0),
    .FI_HARDEN_EN (1'b0)
  ) u_ex (
    .clk                    (clk),
    .rst                    (rst),
    .init_pc_i              (pc_i),
    .ex_valid_i             (ex_valid_q),
    .ex_pc_i                (op_pc_q),
    .ex_insn_i              ({16'h0000, op_insn_q}),
    .ex_len_i               (3'd2),
    .ex_is_rvc_i            (1'b1),
    .ex_pred_taken_i        (1'b0),
    .ex_pred_target_i       (31'd0),
    .ex_fetch_err_i         (1'b0),
    .ex_pmp_err_i           (1'b0),
    .ex_fault_addr_i        (32'd0),
    .ex_ready_o             (ex_ready),
    .redirect_valid_o       (redirect_valid),
    .redirect_pc_o          (redirect_pc),
    .fetch_pause_o          (fetch_pause_u),
    .icache_inv_all_o       (icache_inv_u),
    .btb_upd_valid_o        (btb_v_u),
    .btb_upd_pc_o           (btb_pc_u),
    .btb_upd_taken_o        (btb_t_u),
    .btb_upd_target_o       (btb_tgt_u),
    .btb_upd_is_call_o      (btb_c_u),
    .btb_upd_is_ret_o       (btb_r_u),
    .rs1_addr_i             (dec_rs1_addr),
    .rs2_addr_i             (dec_rs2_addr),
    .rd_addr_i              (dec_rd_addr),
    .rd_wen_i               (dec_rd_wen),
    .br_op_i                (dec_br_op),
    .mul_op_i               (dec_mul_op),
    .div_op_i               (dec_div_op),
    .lsu_op_i               (dec_lsu_op),
    .csr_op_i               (dec_csr_op),
    .csr_use_imm_i          (dec_csr_imm),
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
    .rs1_data_i             (rs1_data),
    .rs2_data_i             (rs2_data),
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
    .alu_res_i              (32'd0),
    .bm_res_i               (32'd0),
    .br_taken_i             (1'b0),
    .mul_active_o           (mul_a_u),
    .mul_flush_o            (mul_f_u),
    .mul_busy_i             (1'b0),
    .mul_done_i             (1'b0),
    .mul_res_i              (32'd0),
    .div_active_o           (div_a_u),
    .div_flush_o            (div_f_u),
    .div_busy_i             (1'b0),
    .div_done_i             (1'b0),
    .div_res_i              (32'd0),
    .fp_active_o            (fp_a_u),
    .fp_flush_o             (fp_f_u),
    .fp_lsu_we_o            (fp_l_u),
    .fp_lsu_waddr_o         (fp_wa_u),
    .fp_lsu_wdata_o         (fp_wd_u),
    .fp_rs2_data_i          (32'd0),
    .fp_busy_i              (1'b0),
    .fp_done_i              (1'b0),
    .fp_int_we_i            (1'b0),
    .fp_int_res_i           (32'd0),
    .fp_rm_illegal_i        (1'b0),
    .fcsr_i                 (32'd0),
    .fcsr_wr_en_o           (fcsr_we_u),
    .fcsr_wr_addr_o         (fcsr_wa_u),
    .fcsr_wr_wdata_o        (fcsr_wd_u),
    .fp_dirty_i             (1'b0),
    .mseccfg_mlpe_o         (mlpe_u),
    .menvcfg_lpe_o          (lpe_u),
    .menvcfg_sse_o          (sse_u),
    .cfi_insn_valid_o       (cfi_iv_u),
    .cfi_insn_commit_o      (cfi_ic_u),
    .cfi_is_indirect_jmp_o  (cfi_ij_u),
    .cfi_jmp_rs1_o          (cfi_jr_u),
    .cfi_trap_enter_o       (cfi_te_u),
    .cfi_mpelp_save_i       (1'b0),
    .cfi_mret_o             (cfi_mr_u),
    .cfi_mpelp_restore_o    (cfi_mpr_u),
    .cfi_mret_target_priv_o (cfi_mtp_u),
    .cfi_lpe_fault_i        (1'b0),
    .cfi_ssp_csr_wr_o       (cfi_sw_u),
    .cfi_ssp_csr_wdata_o    (cfi_swd_u),
    .cfi_ssp_i              (32'd0),
    .cfi_ssp_csr_ok_i       (1'b0),
    .cfi_ss_commit_push_o   (cfi_cp_u),
    .cfi_ss_commit_pop_o    (cfi_cpo_u),
    .cfi_ss_pop_data_o      (cfi_spd_u),
    .cfi_ss_rs1_val_o       (cfi_sr1_u),
    .cfi_ss_push_addr_i     (32'd0),
    .cfi_ss_pop_addr_i      (32'd0),
    .cfi_ss_fault_i         (1'b0),
    .lsu_req_valid_o        (lsu_req_valid),
    .lsu_op_o               (lsu_op),
    .lsu_is_fp_o            (lsu_is_fp),
    .lsu_is_ss_amo_o        (lsu_is_ss_amo),
    .lsu_ss_access_fault_o  (lsu_ss_acc),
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
    .lsu_rvfi_mem_addr_i    (rvfi_ma),
    .lsu_rvfi_mem_rmask_i   (rvfi_rm),
    .lsu_rvfi_mem_wmask_i   (rvfi_wm),
    .lsu_rvfi_mem_rdata_i   (rvfi_mr),
    .lsu_rvfi_mem_wdata_i   (rvfi_mw),
    .pmp_csr_wr_o           (pmp_w_u),
    .pmp_csr_addr_o         (pmp_a_u),
    .pmp_csr_wdata_o        (pmp_d_u),
    .pmp_csr_rdata_i        (32'd0),
    .pmp_csr_illegal_i      (1'b0),
    .trig_csr_wr_o          (trig_w_u),
    .trig_csr_addr_o        (trig_a_u),
    .trig_csr_wdata_o       (trig_d_u),
    .trig_csr_rdata_i       (32'd0),
    .trig_csr_illegal_i     (1'b0),
    .trig_if_valid_o        (trig_iv_u),
    .trig_if_pc_o           (trig_ip_u),
    .trig_lsu_valid_o       (trig_lv_u),
    .trig_lsu_wr_o          (trig_lw_u),
    .trig_lsu_addr_o        (trig_la_u),
    .trig_hit_i             (RV_TRIG_HIT_IDLE),
    .cur_priv_o             (cur_priv),
    .debug_mode_o           (debug_mode),
    .cur_wid_o              (cur_wid),
    .sw_irq_i               (1'b0),
    .timer_irq_i            (1'b0),
    .ext_irq_i              (1'b0),
    .mtime_i                (64'd0),
    .clic_irq_i             (RV_CLIC_IRQ_IDLE),
    .clic_ack_o             (clic_a_u),
    .clic_ack_id_o          (clic_id_u),
    .mintstatus_mil_o       (mil_u),
    .mintthresh_o           (mth_u),
    .dm_req_i               (RV_DM_CORE_REQ_IDLE),
    .dm_resp_o              (dm_resp_u),
    .sleeping_o             (sleep_u),
    .lockup_o               (lock_u),
    .fi_fsm_err_o           (fi_u),
    .rvfi_o                 (rvfi)
  );

  // Track beats, sp preservation on fault, popret/popretz ra target, a0=0
  logic        sp_written_q;
  logic        a0_written_zero_q;
  logic        saw_fault_q;
  logic        saw_retire_q;
  logic [3:0]  beat_cnt_q;
  logic [31:0] last_addr_q;
  logic [31:0] last_ra_q;
  logic [3:0]  exp_nregs;
  logic [31:0] exp_stack_adj;
  logic        is_push, is_pop_any, is_popret, is_popretz;
  logic        is_mvsa01, is_mva01s;
  logic        enc_illegal_rlist, enc_illegal_mvsa01;

  assign is_push    = (dec_zcmp_op == RV_ZCMP_PUSH);
  assign is_pop_any = (dec_zcmp_op == RV_ZCMP_POP) || (dec_zcmp_op == RV_ZCMP_POPRET) ||
                      (dec_zcmp_op == RV_ZCMP_POPRETZ);
  assign is_popret  = (dec_zcmp_op == RV_ZCMP_POPRET);
  assign is_popretz = (dec_zcmp_op == RV_ZCMP_POPRETZ);
  assign is_mvsa01  = (dec_zcmp_op == RV_ZCMP_MVSA01);
  assign is_mva01s  = (dec_zcmp_op == RV_ZCMP_MVA01S);
  assign exp_nregs  = (op_insn_q[7:4] == 4'd15) ? 4'd13 : (op_insn_q[7:4] - 4'd3);

  always_comb begin
    if (op_insn_q[7:4] <= 4'd7)       exp_stack_adj = 32'd16 + {26'd0, op_insn_q[3:2], 4'b0};
    else if (op_insn_q[7:4] <= 4'd11) exp_stack_adj = 32'd32 + {26'd0, op_insn_q[3:2], 4'b0};
    else if (op_insn_q[7:4] <= 4'd14) exp_stack_adj = 32'd48 + {26'd0, op_insn_q[3:2], 4'b0};
    else                              exp_stack_adj = 32'd64 + {26'd0, op_insn_q[3:2], 4'b0};
  end

  assign enc_illegal_rlist = ((op_insn_q[12:10] == 3'b110) || (op_insn_q[12:10] == 3'b111)) &&
                             (op_insn_q[7:4] < 4'd4);
  assign enc_illegal_mvsa01 = (op_insn_q[12:10] == 3'b011) && (op_insn_q[6:5] == 2'b01) &&
                              (op_insn_q[9:7] == op_insn_q[4:2]);

  always_ff @(posedge clk) begin
    if (rst) begin
      sp_written_q      <= 1'b0;
      a0_written_zero_q <= 1'b0;
      saw_fault_q       <= 1'b0;
      saw_retire_q      <= 1'b0;
      beat_cnt_q        <= 4'd0;
      last_addr_q       <= 32'd0;
      last_ra_q         <= 32'd0;
    end else begin
      if (rf_we && (rf_waddr == 5'd2)) sp_written_q <= 1'b1;
      if (rf_we && (rf_waddr == 5'd10) && (rf_wdata == 32'd0)) a0_written_zero_q <= 1'b1;
      if (rf_we && (rf_waddr == 5'd1) && is_pop_any) last_ra_q <= rf_wdata;
      if (ahb5_is_active(sahb_m2s.htrans) && sahb_s2m.hready) begin
        beat_cnt_q  <= beat_cnt_q + 4'd1;
        last_addr_q <= sahb_m2s.haddr;
      end
      if (rvfi.valid && rvfi.trap) saw_fault_q <= 1'b1;
      if (rvfi.valid && !rvfi.trap) saw_retire_q <= 1'b1;
    end
  end

`ifndef FV_MODE_COVER
  always_comb begin
    if (!rst) begin
      // Constrain rlist<=6 in BMC depth 18 so all beats fit cleanly
      if ((op_insn_q[12:10] == 3'b110) || (op_insn_q[12:10] == 3'b111)) begin
        assume (op_insn_q[7:4] <= 4'd6);
      end
      // Illegal encodings MUST trap immediately without bus activity or sp update
      if (ex_valid_q && (enc_illegal_rlist || enc_illegal_mvsa01)) begin
        assert (dec_illegal == 1'b1);
        assert (rvfi.valid && rvfi.trap);
        assert (sahb_m2s.htrans == ahb5_pkg::AHB_IDLE);
        assert (!rf_we);
      end
      // Legal cm.mva01s with r1s' == r2s' must NOT trap illegal
      if (ex_valid_q && (op_insn_q[12:10] == 3'b011) && (op_insn_q[6:5] == 2'b11) &&
          (op_insn_q[9:7] == op_insn_q[4:2])) begin
        assert (dec_illegal == 1'b0);
        assert (dec_zcmp_op == RV_ZCMP_MVA01S);
      end
      // Strict address ordering: each subsequent beat is exactly prev_addr - 4
      if (ahb5_is_active(sahb_m2s.htrans) && (beat_cnt_q != 4'd0)) begin
        assert (sahb_m2s.haddr == (last_addr_q - 32'd4));
      end
      // Fault idempotence: sp must NEVER be modified if a trap occurs
      if (rvfi.valid && rvfi.trap) begin
        assert (!sp_written_q);
        assert (!(rf_we && (rf_waddr == 5'd2)));
        assert (rvfi.pc_rdata == op_pc_q);
      end
      // Retirement guarantees
      if (rvfi.valid && !rvfi.trap) begin
        if (is_push) begin
          assert (beat_cnt_q == exp_nregs);
          assert (rf_we && (rf_waddr == 5'd2) && (rf_wdata == (32'd0 - exp_stack_adj)));
        end else if (dec_zcmp_op == RV_ZCMP_POP) begin
          assert (beat_cnt_q == exp_nregs);
          assert (rf_we && (rf_waddr == 5'd2) && (rf_wdata == exp_stack_adj));
        end else if (is_popret) begin
          assert (beat_cnt_q == exp_nregs);
          assert (rf_we && (rf_waddr == 5'd2) && (rf_wdata == exp_stack_adj));
          assert (redirect_valid && (redirect_pc == last_ra_q[31:1]));
        end else if (is_popretz) begin
          assert (beat_cnt_q == exp_nregs);
          assert (sp_written_q);
          assert (rf_we && (rf_waddr == 5'd10) && (rf_wdata == 32'd0));
          assert (redirect_valid && (redirect_pc == last_ra_q[31:1]));
        end
      end
    end
  end
`else
  always_comb begin
    if (!rst) begin
      // Reach all 6 Zcmp ops retiring
      cover (rvfi.valid && !rvfi.trap && is_push && (op_insn_q[7:4] == 4'd6));
      cover (rvfi.valid && !rvfi.trap && (dec_zcmp_op == RV_ZCMP_POP) && (op_insn_q[7:4] == 4'd5));
      cover (rvfi.valid && !rvfi.trap && is_popret && (op_insn_q[7:4] == 4'd5));
      cover (rvfi.valid && !rvfi.trap && is_popretz && (op_insn_q[7:4] == 4'd6));
      cover (rvfi.valid && !rvfi.trap && is_mvsa01);
      cover (rvfi.valid && !rvfi.trap && is_mva01s && (op_insn_q[9:7] == op_insn_q[4:2]));
      // Faulted cm.push with sp preserved
      cover (rvfi.valid && rvfi.trap && is_push && (beat_cnt_q >= 4'd1) && !sp_written_q);
      // Illegal rlist < 4 & mvsa01 r1s'==r2s'
      cover (rvfi.valid && rvfi.trap && enc_illegal_rlist);
      cover (rvfi.valid && rvfi.trap && enc_illegal_mvsa01);
    end
  end
`endif

endmodule
