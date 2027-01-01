// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Magen V Execution, CSR, Trap, Interrupt, FPU/CFI/BTB, Debug & RVFI Controller:
//   - Hamming-(8,4) FI-hardened execution FSM (magen_v_fsm_pkg::FSM_CW_*)
//   - M-mode + optional U-mode (USER_MODE_EN)
//   - RV32IMFC + Zba/Zbb/Zbs + Zicsr + Zicntr + Zifencei + PMP/Smepmp + Sdtrig
//   - Optional RV32F (FPU_EN): mstatus.FS/SD tracking, fflags/frm/fcsr routing,
//     FLW/FSW LSU forwarding, fast & multi-cycle FP ops
//   - Optional Zicfilp/Zicfiss (CFI_EN): mstatush.MPELP, menvcfg.LPE/SSE,
//     mseccfg.MLPE, ssp CSR, LPAD/MOP/SSRD/SSPUSH/SSPOPCHK/SSAMOSWAP.W
//   - Optional Zcmp (ZCMP_EN): cm.push/pop/popret/popretz/mvsa01/mva01s sequencer
//   - Optional 2-world RISC-V Worlds (WG_EN): mwid/mlwid/mlwidlist + cur_wid_o
//   - BTB/RAS misprediction recovery and training interface
//   - Selectable CLIC (RV_IRQ_CLIC) or PLIC/CLINT (RV_IRQ_PLIC) interrupt mode
//   - Debug Mode (halt/resume/step/ebreakm/ebreaku/triggers) & WFI
//
// SV-2012 subset rules:
//   - Active-high synchronous reset on control/CSR FFs.
//   - Explicit default: in every case, zero latches, no '{...}, no / or %.

module mgv_ex_ctrl #(
  parameter bit          USER_MODE_EN = 1'b1,
  parameter bit          DBG_EN       = 1'b1,
  parameter bit          PMP_EN       = 1'b1,
  parameter bit          BM_EN        = 1'b1,
  parameter bit          FPU_EN       = 1'b1,
  parameter bit          CFI_EN       = 1'b1,
  parameter bit          ZCMP_EN      = 1'b1,
  parameter bit          WG_EN        = 1'b1,
  parameter int          RV_IRQ_CTRL  = magen_v_top_pkg::RV_IRQ_CLIC,
  parameter bit          FI_HARDEN_EN = 1'b0,
  parameter logic [31:0] RESET_PC     = 32'h0000_0000,
  parameter logic [31:0] HART_ID      = 32'h0000_0000
) (
  input  logic                       clk,
  input  logic                       rst,
  input  logic [31:0]                init_pc_i,

  // From Fetch (IF/EX pipeline register)
  input  logic                       ex_valid_i,
  input  logic [31:0]                ex_pc_i,
  input  logic [31:0]                ex_insn_i,
  input  logic [2:0]                 ex_len_i,
  input  logic                       ex_is_rvc_i,
  input  logic                       ex_pred_taken_i,
  input  logic [31:1]                ex_pred_target_i,
  input  logic                       ex_fetch_err_i,
  input  logic                       ex_pmp_err_i,
  input  logic [31:0]                ex_fault_addr_i,
  output logic                       ex_ready_o,

  // To Fetch (redirect, pause, I-cache invalidate, BTB/RAS training)
  output logic                       redirect_valid_o,
  output logic [31:1]                redirect_pc_o,
  output logic                       fetch_pause_o,
  output logic                       icache_inv_all_o,
  output logic                       btb_upd_valid_o,
  output logic [31:1]                btb_upd_pc_o,
  output logic                       btb_upd_taken_o,
  output logic [31:1]                btb_upd_target_o,
  output logic                       btb_upd_is_call_o,
  output logic                       btb_upd_is_ret_o,

  // From Decode
  input  logic [4:0]                 rs1_addr_i,
  input  logic [4:0]                 rs2_addr_i,
  input  logic [4:0]                 rd_addr_i,
  input  logic                       rd_wen_i,
  input  rv_isa_pkg::rv_br_op_e      br_op_i,
  input  rv_isa_pkg::rv_mul_op_e     mul_op_i,
  input  rv_isa_pkg::rv_div_op_e     div_op_i,
  input  rv_isa_pkg::rv_lsu_op_e     lsu_op_i,
  input  rv_isa_pkg::rv_csr_op_e     csr_op_i,
  input  logic                       csr_use_imm_i,
  input  logic [11:0]                csr_addr_i,
  input  rv_isa_pkg::rv_sys_op_e     sys_op_i,
  input  rv_isa_pkg::rv_bm_op_e      bm_op_i,
  input  rv_isa_pkg::rv_fp_op_e      fp_op_i,
  input  rv_isa_pkg::rv_cfi_op_e     cfi_op_i,
  input  rv_isa_pkg::rv_zcmp_op_e    zcmp_op_i,
  input  logic [3:0]                 zcmp_rlist_i,
  input  logic [1:0]                 zcmp_spimm_i,
  input  logic [2:0]                 zcmp_r1s_i,
  input  logic [2:0]                 zcmp_r2s_i,
  input  logic                       illegal_i,

  // From Regfile
  input  logic [31:0]                rs1_data_i,
  input  logic [31:0]                rs2_data_i,

  // To Regfile (normal write + Zcmp read + debug R/W)
  output logic                       zcmp_rf_ren_o,
  output logic [4:0]                 zcmp_rf_raddr_o,
  output logic                       rf_we_o,
  output logic [4:0]                 rf_waddr_o,
  output logic [31:0]                rf_wdata_o,
  output logic [4:0]                 dbg_rf_raddr_o,
  input  logic [31:0]                dbg_rf_rdata_i,
  output logic                       dbg_rf_we_o,
  output logic [4:0]                 dbg_rf_waddr_o,
  output logic [31:0]                dbg_rf_wdata_o,

  // From/To ALU, Bitmanip, MUL, DIV
  input  logic [31:0]                alu_res_i,
  input  logic [31:0]                bm_res_i,
  input  logic                       br_taken_i,
  output logic                       mul_active_o,
  output logic                       mul_flush_o,
  input  logic                       mul_busy_i,
  input  logic                       mul_done_i,
  input  logic [31:0]                mul_res_i,
  output logic                       div_active_o,
  output logic                       div_flush_o,
  input  logic                       div_busy_i,
  input  logic                       div_done_i,
  input  logic [31:0]                div_res_i,

  // To/From FPU Wrapper (mgv_fpu_wrap)
  output logic                       fp_active_o,
  output logic                       fp_flush_o,
  output logic                       fp_lsu_we_o,
  output logic [4:0]                 fp_lsu_waddr_o,
  output logic [31:0]                fp_lsu_wdata_o,
  input  logic [31:0]                fp_rs2_data_i,
  input  logic                       fp_busy_i,
  input  logic                       fp_done_i,
  input  logic                       fp_int_we_i,
  input  logic [31:0]                fp_int_res_i,
  input  logic                       fp_rm_illegal_i,
  input  logic [31:0]                fcsr_i,
  output logic                       fcsr_wr_en_o,
  output logic [11:0]                fcsr_wr_addr_o,
  output logic [31:0]                fcsr_wr_wdata_o,
  input  logic                       fp_dirty_i,

  // To/From CFI Unit (mgv_cfi)
  output logic                       mseccfg_mlpe_o,
  output logic                       menvcfg_lpe_o,
  output logic                       menvcfg_sse_o,
  output logic                       cfi_insn_valid_o,
  output logic                       cfi_insn_commit_o,
  output logic                       cfi_is_indirect_jmp_o,
  output logic [4:0]                 cfi_jmp_rs1_o,
  output logic                       cfi_trap_enter_o,
  input  logic                       cfi_mpelp_save_i,
  output logic                       cfi_mret_o,
  output logic                       cfi_mpelp_restore_o,
  output rv_isa_pkg::rv_priv_e       cfi_mret_target_priv_o,
  input  logic                       cfi_lpe_fault_i,
  output logic                       cfi_ssp_csr_wr_o,
  output logic [31:0]                cfi_ssp_csr_wdata_o,
  input  logic [31:0]                cfi_ssp_i,
  input  logic                       cfi_ssp_csr_ok_i,
  output logic                       cfi_ss_commit_push_o,
  output logic                       cfi_ss_commit_pop_o,
  output logic [31:0]                cfi_ss_pop_data_o,
  output logic [31:0]                cfi_ss_rs1_val_o,
  input  logic [31:0]                cfi_ss_push_addr_i,
  input  logic [31:0]                cfi_ss_pop_addr_i,
  input  logic                       cfi_ss_fault_i,

  // To/From LSU
  output logic                       lsu_req_valid_o,
  output rv_isa_pkg::rv_lsu_op_e     lsu_op_o,
  output logic                       lsu_is_fp_o,
  output logic                       lsu_is_ss_amo_o,
  output logic                       lsu_ss_access_fault_o,
  output logic [31:0]                lsu_addr_o,
  output logic [31:0]                lsu_wdata_o,
  output logic [4:0]                 lsu_rd_addr_o,
  output logic                       lsu_trig_kill_o,
  output logic                       lsu_flush_o,
  input  logic                       lsu_busy_i,
  input  logic                       lsu_done_i,
  input  logic                       lsu_wb_en_i,
  input  logic                       lsu_wb_is_fp_i,
  input  logic [4:0]                 lsu_wb_addr_i,
  input  logic [31:0]                lsu_wb_data_i,
  input  logic                       lsu_fault_i,
  input  logic [30:0]                lsu_fault_cause_i,
  input  logic [31:0]                lsu_fault_addr_i,
  input  logic [31:0]                lsu_rvfi_mem_addr_i,
  input  logic [3:0]                 lsu_rvfi_mem_rmask_i,
  input  logic [3:0]                 lsu_rvfi_mem_wmask_i,
  input  logic [31:0]                lsu_rvfi_mem_rdata_i,
  input  logic [31:0]                lsu_rvfi_mem_wdata_i,

  // External CSR Port: PMP
  output logic                       pmp_csr_wr_o,
  output logic [11:0]                pmp_csr_addr_o,
  output logic [31:0]                pmp_csr_wdata_o,
  input  logic [31:0]                pmp_csr_rdata_i,
  input  logic                       pmp_csr_illegal_i,

  // External CSR Port: Triggers
  output logic                       trig_csr_wr_o,
  output logic [11:0]                trig_csr_addr_o,
  output logic [31:0]                trig_csr_wdata_o,
  input  logic [31:0]                trig_csr_rdata_i,
  input  logic                       trig_csr_illegal_i,

  // Trigger Evaluation Interface (no loop into trig_hit_i)
  output logic                       trig_if_valid_o,
  output logic [31:0]                trig_if_pc_o,
  output logic                       trig_lsu_valid_o,
  output logic                       trig_lsu_wr_o,
  output logic [31:0]                trig_lsu_addr_o,
  input  rv_isa_pkg::rv_trig_hit_t   trig_hit_i,

  // Privilege & Debug Status Outputs
  output rv_isa_pkg::rv_priv_e       cur_priv_o,
  output logic                       debug_mode_o,
  output logic                       cur_wid_o,

  // Interrupts & Timer
  input  logic                       sw_irq_i,
  input  logic                       timer_irq_i,
  input  logic                       ext_irq_i,
  input  logic [63:0]                mtime_i,
  input  rv_isa_pkg::rv_clic_irq_t   clic_irq_i,
  output logic                       clic_ack_o,
  output logic [11:0]                clic_ack_id_o,
  output logic [7:0]                 mintstatus_mil_o,
  output logic [7:0]                 mintthresh_o,

  // Debug Module Interface
  input  rv_isa_pkg::rv_dm_core_req_t  dm_req_i,
  output rv_isa_pkg::rv_dm_core_resp_t dm_resp_o,

  // Status & FI Outputs
  output logic                       sleeping_o,
  output logic                       lockup_o,
  output logic                       fi_fsm_err_o

`ifndef SYNTHESIS
`ifdef RVFI
  ,output rv_isa_pkg::rvfi_t         rvfi_o
`endif
`endif
);

  import magen_v_top_pkg::RV_IRQ_CLIC;
  import magen_v_fsm_pkg::FSM_CW_1;
  import magen_v_fsm_pkg::FSM_CW_2;
  import magen_v_fsm_pkg::FSM_CW_3;
  import magen_v_fsm_pkg::FSM_CW_4;
  import magen_v_fsm_pkg::FSM_CW_5;
  import magen_v_fsm_pkg::FSM_CW_6;
  import rv_isa_pkg::CSR_CYCLE;
  import rv_isa_pkg::CSR_CYCLEH;
  import rv_isa_pkg::CSR_DCSR;
  import rv_isa_pkg::CSR_DPC;
  import rv_isa_pkg::CSR_DSCRATCH0;
  import rv_isa_pkg::CSR_DSCRATCH1;
  import rv_isa_pkg::CSR_FCSR;
  import rv_isa_pkg::CSR_FFLAGS;
  import rv_isa_pkg::CSR_FRM;
  import rv_isa_pkg::CSR_INSTRET;
  import rv_isa_pkg::CSR_INSTRETH;
  import rv_isa_pkg::CSR_MARCHID;
  import rv_isa_pkg::CSR_MCAUSE;
  import rv_isa_pkg::CSR_MCONFIGPTR;
  import rv_isa_pkg::CSR_MCOUNTEREN;
  import rv_isa_pkg::CSR_MCYCLE;
  import rv_isa_pkg::CSR_MCYCLEH;
  import rv_isa_pkg::CSR_MENVCFG;
  import rv_isa_pkg::CSR_MENVCFGH;
  import rv_isa_pkg::CSR_MEPC;
  import rv_isa_pkg::CSR_MHARTID;
  import rv_isa_pkg::CSR_MIE;
  import rv_isa_pkg::CSR_MIMPID;
  import rv_isa_pkg::CSR_MINSTRET;
  import rv_isa_pkg::CSR_MINSTRETH;
  import rv_isa_pkg::CSR_MINTSTATUS;
  import rv_isa_pkg::CSR_MINTTHRESH;
  import rv_isa_pkg::CSR_MIP;
  import rv_isa_pkg::CSR_MISA;
  import rv_isa_pkg::CSR_MLWID;
  import rv_isa_pkg::CSR_MLWIDLIST;
  import rv_isa_pkg::CSR_MNXTI;
  import rv_isa_pkg::CSR_MSCRATCH;
  import rv_isa_pkg::CSR_MSECCFG;
  import rv_isa_pkg::CSR_MSECCFGH;
  import rv_isa_pkg::CSR_MWID;
  import rv_isa_pkg::CSR_MSTATUS;
  import rv_isa_pkg::CSR_MSTATUSH;
  import rv_isa_pkg::CSR_MTVAL;
  import rv_isa_pkg::CSR_MTVEC;
  import rv_isa_pkg::CSR_MTVT;
  import rv_isa_pkg::CSR_MVENDORID;
  import rv_isa_pkg::CSR_PMPADDR0;
  import rv_isa_pkg::CSR_PMPADDR15;
  import rv_isa_pkg::CSR_PMPCFG0;
  import rv_isa_pkg::CSR_PMPCFG3;
  import rv_isa_pkg::CSR_SSP;
  import rv_isa_pkg::CSR_TDATA1;
  import rv_isa_pkg::CSR_TDATA2;
  import rv_isa_pkg::CSR_TINFO;
  import rv_isa_pkg::CSR_TIME;
  import rv_isa_pkg::CSR_TIMEH;
  import rv_isa_pkg::CSR_TSELECT;
  import rv_isa_pkg::RV_BM_NONE;
  import rv_isa_pkg::RV_BR_JAL;
  import rv_isa_pkg::RV_BR_JALR;
  import rv_isa_pkg::RV_BR_NONE;
  import rv_isa_pkg::RV_CAUSE_BREAKPOINT;
  import rv_isa_pkg::RV_CAUSE_ECALL_M;
  import rv_isa_pkg::RV_CAUSE_ECALL_U;
  import rv_isa_pkg::RV_CAUSE_ILLEGAL_INSN;
  import rv_isa_pkg::RV_CAUSE_INSN_ACCESS;
  import rv_isa_pkg::RV_CAUSE_INSN_MISALIGN;
  import rv_isa_pkg::RV_CAUSE_SW_CHECK;
  import rv_isa_pkg::RV_CFI_LPAD;
  import rv_isa_pkg::RV_CFI_SSAMOSWAP;
  import rv_isa_pkg::RV_CFI_SSPOPCHK;
  import rv_isa_pkg::RV_CFI_SSPUSH;
  import rv_isa_pkg::RV_CFI_SSRD;
  import rv_isa_pkg::RV_CSR_NONE;
  import rv_isa_pkg::RV_CSR_RC;
  import rv_isa_pkg::RV_CSR_RS;
  import rv_isa_pkg::RV_CSR_RW;
  import rv_isa_pkg::RV_DIV_NONE;
  import rv_isa_pkg::RV_FP_OP_FLW;
  import rv_isa_pkg::RV_FP_OP_FSW;
  import rv_isa_pkg::RV_FP_OP_NONE;
  import rv_isa_pkg::RV_IRQ_MEI;
  import rv_isa_pkg::RV_IRQ_MSI;
  import rv_isa_pkg::RV_IRQ_MTI;
  import rv_isa_pkg::RV_LSU_LW;
  import rv_isa_pkg::RV_LSU_NONE;
  import rv_isa_pkg::RV_LSU_SB;
  import rv_isa_pkg::RV_LSU_SH;
  import rv_isa_pkg::RV_LSU_SW;
  import rv_isa_pkg::RV_MUL_NONE;
  import rv_isa_pkg::RV_PRIV_M;
  import rv_isa_pkg::RV_PRIV_U;
  import rv_isa_pkg::RV_SW_CHECK_LPE;
  import rv_isa_pkg::RV_SW_CHECK_SS;
  import rv_isa_pkg::RV_SYS_DRET;
  import rv_isa_pkg::RV_SYS_EBREAK;
  import rv_isa_pkg::RV_SYS_ECALL;
  import rv_isa_pkg::RV_SYS_FENCE_I;
  import rv_isa_pkg::RV_SYS_MRET;
  import rv_isa_pkg::RV_SYS_WFI;
  import rv_isa_pkg::RV_ZCMP_MVA01S;
  import rv_isa_pkg::RV_ZCMP_MVSA01;
  import rv_isa_pkg::RV_ZCMP_NONE;
  import rv_isa_pkg::RV_ZCMP_POP;
  import rv_isa_pkg::RV_ZCMP_POPRET;
  import rv_isa_pkg::RV_ZCMP_POPRETZ;
  import rv_isa_pkg::RV_ZCMP_PUSH;
  import rv_isa_pkg::rv_cfi_op_e;
  import rv_isa_pkg::rv_lsu_op_e;
  import rv_isa_pkg::rv_priv_e;
  import rv_isa_pkg::rv_zcmp_op_e;

  // Extended Hamming (8,4) encoded execution FSM states
  typedef enum logic [7:0] {
    ST_RUN       = FSM_CW_1,
    ST_WAIT_OP   = FSM_CW_2,
    ST_SLEEP     = FSM_CW_3,
    ST_DEBUG     = FSM_CW_4,
    ST_VEC_FETCH = FSM_CW_5,
    ST_ZCMP      = FSM_CW_6
  } ex_state_e;

  // Zcmp micro-sequencer sub-stages
  localparam logic [2:0] ZCMP_PH_MV2       = 3'd0;
  localparam logic [2:0] ZCMP_PH_MEM_ISSUE = 3'd1;
  localparam logic [2:0] ZCMP_PH_MEM_WAIT  = 3'd2;
  localparam logic [2:0] ZCMP_PH_SP_WB     = 3'd3;
  localparam logic [2:0] ZCMP_PH_RETZ_A0   = 3'd4;

  function automatic logic [4:0] zcmp_sreg_map(input logic [2:0] r);
    case (r)
      3'd0:    return 5'd8;
      3'd1:    return 5'd9;
      3'd2:    return 5'd18;
      3'd3:    return 5'd19;
      3'd4:    return 5'd20;
      3'd5:    return 5'd21;
      3'd6:    return 5'd22;
      default: return 5'd23;
    endcase
  endfunction

  function automatic logic [4:0] zcmp_reg_at(input logic [3:0] idx);
    case (idx)
      4'd0:    return 5'd1;  // ra
      4'd1:    return 5'd8;  // s0
      4'd2:    return 5'd9;  // s1
      4'd3:    return 5'd18; // s2
      4'd4:    return 5'd19; // s3
      4'd5:    return 5'd20; // s4
      4'd6:    return 5'd21; // s5
      4'd7:    return 5'd22; // s6
      4'd8:    return 5'd23; // s7
      4'd9:    return 5'd24; // s8
      4'd10:   return 5'd25; // s9
      4'd11:   return 5'd26; // s10
      default: return 5'd27; // s11
    endcase
  endfunction

  function automatic logic [3:0] zcmp_nregs(input logic [3:0] rlist);
    if (rlist == 4'd15) begin
      return 4'd13;
    end else begin
      return rlist - 4'd3;
    end
  endfunction

  function automatic logic [31:0] zcmp_stack_adj(
    input logic [3:0] rlist,
    input logic [1:0] spimm
  );
    logic [31:0] base_adj;
    if (rlist <= 4'd7) begin
      base_adj = 32'd16;
    end else if (rlist <= 4'd11) begin
      base_adj = 32'd32;
    end else if (rlist <= 4'd14) begin
      base_adj = 32'd48;
    end else begin
      base_adj = 32'd64;
    end
    return base_adj + {26'd0, spimm, 4'b0000};
  endfunction

  // MXL=01 [31:30], I(8), M(12), C(2), optional B(1), optional F(5), optional U(20)
  localparam logic [31:0] MISA_VAL =
      32'h4000_1104 |
      (BM_EN        ? 32'h0000_0002 : 32'h0000_0000) |
      (FPU_EN       ? 32'h0000_0020 : 32'h0000_0000) |
      (USER_MODE_EN ? 32'h0010_0000 : 32'h0000_0000);

  localparam logic [2:0] WAIT_NONE = 3'd0;
  localparam logic [2:0] WAIT_MUL  = 3'd1;
  localparam logic [2:0] WAIT_DIV  = 3'd2;
  localparam logic [2:0] WAIT_LSU  = 3'd3;
  localparam logic [2:0] WAIT_FPU  = 3'd4;

  // -------------------------------------------------------------------------
  // State & CSR Registers
  // -------------------------------------------------------------------------
  ex_state_e   state_q;
  logic [2:0]  wait_kind_q;
  logic        fi_fsm_err_q;
  logic        boot_pc_init_q;

  rv_priv_e    priv_q;
  logic        debug_mode_q;
  logic        havereset_q;
  logic        step_pend_q;

  // Machine CSRs
  logic        mstatus_mie_q;
  logic        mstatus_mpie_q;
  rv_priv_e    mstatus_mpp_q;
  logic [1:0]  mstatus_fs_q;
  logic        mstatush_mpelp_q;
  logic        menvcfg_lpe_q;
  logic        menvcfg_sse_q;
  logic        mseccfg_mlpe_q;
  logic        wg_mwid_q;
  logic        wg_mwid_lock_q;
  logic        wg_mlwid_q;
  logic [1:0]  wg_mlwidlist_q;
  logic        wg_mlwidlist_lock_q;
  logic [31:0] mie_q;
  logic [31:0] mtvec_q;
  logic [2:0]  mcounteren_q;
  logic [31:0] mtvt_q;
  logic [31:0] mscratch_q;
  logic [31:1] mepc_q;
  logic [31:0] mcause_q;
  logic [31:0] mtval_q;
  logic [7:0]  mintthresh_q;
  logic [7:0]  mintstatus_mil_q;
  logic [63:0] mcycle_q;
  logic [63:0] minstret_q;

  // Debug CSRs
  logic        dcsr_ebreakm_q;
  logic        dcsr_ebreaku_q;
  logic        dcsr_stepie_q;
  logic        dcsr_stopcount_q;
  logic [2:0]  dcsr_cause_q;
  logic        dcsr_step_q;
  rv_priv_e    dcsr_prv_q;
  logic [31:1] dpc_q;
  logic [31:0] dscratch0_q;
  logic [31:0] dscratch1_q;

  // Tracking registers for multi-cycle op / debug halt PC / RVFI
  logic [31:0] last_next_pc_q;
  logic [31:0] vec_addr_q;
  logic        vec_launched_q;
  logic [31:0] op_pc_q;
  logic [31:0] op_insn_q;
  logic [2:0]  op_len_q;
  logic [4:0]  op_rs1_q;
  logic [4:0]  op_rs2_q;
  logic [31:0] op_rs1_data_q;
  logic [31:0] op_rs2_data_q;
  logic [4:0]  op_rd_q;
  logic        op_rd_wen_q;
  logic        op_is_lsu_q;
  rv_cfi_op_e  op_cfi_op_q;
  rv_zcmp_op_e op_zcmp_op_q;
  logic [2:0]  zcmp_phase_q;
  logic [3:0]  zcmp_rem_q;
  logic [31:0] zcmp_addr_q;
  logic [31:0] zcmp_sp_new_q;
  logic [31:0] zcmp_ra_q;
  logic [31:0] zcmp_mv_val_q;
  logic [4:0]  zcmp_mv_rd_q;
  rv_priv_e    op_priv_q;
  logic        rvfi_intr_pend_q;

  // -------------------------------------------------------------------------
  // Helpers & Effective CSR Values
  // -------------------------------------------------------------------------
  logic        state_illegal;
  logic        mstatus_sd;
  logic [31:0] mstatus_val;
  logic [31:0] mstatush_val;
  logic [31:0] menvcfg_val;
  logic [31:0] mip_val;
  logic [31:0] dcsr_val;
  logic [31:0] mtvec_clic_base;
  logic [31:0] mtvec_plic_base;
  logic [31:0] mnxti_val;
  logic        fp_enabled;

  always_comb begin
    case (state_q)
      ST_RUN, ST_WAIT_OP, ST_SLEEP, ST_DEBUG, ST_VEC_FETCH, ST_ZCMP: state_illegal = 1'b0;
      default:                                                       state_illegal = 1'b1;
    endcase
  end

  assign fp_enabled = FPU_EN && (mstatus_fs_q != 2'b00);
  assign mstatus_sd = FPU_EN && (mstatus_fs_q == 2'b11);

  assign mstatus_val = {
    mstatus_sd,
    16'd0,
    FPU_EN ? mstatus_fs_q : 2'b00,
    mstatus_mpp_q,
    3'b000,
    mstatus_mpie_q,
    3'b000,
    mstatus_mie_q,
    3'b000
  };

  assign mstatush_val = {22'd0, CFI_EN ? mstatush_mpelp_q : 1'b0, 9'd0};
  assign menvcfg_val  = {
    28'd0,
    CFI_EN ? menvcfg_sse_q : 1'b0,
    CFI_EN ? menvcfg_lpe_q : 1'b0,
    2'b00
  };

  assign mseccfg_mlpe_o = CFI_EN ? mseccfg_mlpe_q : 1'b0;
  assign menvcfg_lpe_o  = CFI_EN ? menvcfg_lpe_q  : 1'b0;
  assign menvcfg_sse_o  = CFI_EN ? menvcfg_sse_q  : 1'b0;

  assign mip_val = {
    20'd0,
    ext_irq_i,
    3'b000,
    timer_irq_i,
    3'b000,
    sw_irq_i,
    3'b000
  };

  assign dcsr_val = {
    4'd4,             // [31:28] xdebugver = 4
    12'd0,
    dcsr_ebreakm_q,   // [15]
    2'b00,
    dcsr_ebreaku_q,   // [12]
    dcsr_stepie_q,    // [11]
    dcsr_stopcount_q, // [10]
    1'b0,
    dcsr_cause_q,     // [8:6]
    3'b000,
    dcsr_step_q,      // [2]
    dcsr_prv_q        // [1:0]
  };

  assign mtvec_clic_base = (mtvec_q[1:0] == 2'b11) ? {mtvec_q[31:6], 6'b00_0000} :
                                                     {mtvec_q[31:2], 2'b00};
  assign mtvec_plic_base = {mtvec_q[31:2], 2'b00};

  assign mnxti_val = ((RV_IRQ_CTRL == RV_IRQ_CLIC) && clic_irq_i.valid &&
                      (!clic_irq_i.shv) && (clic_irq_i.level > mcause_q[23:16]) &&
                      (clic_irq_i.level > mintthresh_q)) ?
                     ({mtvt_q[31:6], 6'b00_0000} + {18'd0, clic_irq_i.id, 2'b00}) :
                     32'h0000_0000;

  // -------------------------------------------------------------------------
  // Interrupt Eligibility & Arbitration
  // -------------------------------------------------------------------------
  logic        irq_global_en;
  logic        irq_step_mask;
  logic        clic_elig_wake;
  logic        clic_elig_take;
  logic        plic_elig_wake;
  logic        plic_elig_take;
  logic [11:0] plic_irq_id;
  logic        irq_wake;
  logic        irq_take_cond;
  logic [31:0] irq_target_pc;
  logic [11:0] irq_take_id;

  assign irq_global_en = mstatus_mie_q || (priv_q == RV_PRIV_U);
  assign irq_step_mask = step_pend_q && (!dcsr_stepie_q);

  assign clic_elig_wake = (RV_IRQ_CTRL == RV_IRQ_CLIC) && clic_irq_i.valid &&
                          (clic_irq_i.level > mintstatus_mil_q) &&
                          (clic_irq_i.level > mintthresh_q);
  assign clic_elig_take = clic_elig_wake && irq_global_en && (!debug_mode_q) &&
                          (!irq_step_mask);

  always_comb begin
    logic [31:0] pending;
    pending     = mie_q & mip_val;
    plic_irq_id = RV_IRQ_MEI;
    if (pending[11]) begin
      plic_irq_id = RV_IRQ_MEI;
    end else if (pending[3]) begin
      plic_irq_id = RV_IRQ_MSI;
    end else if (pending[7]) begin
      plic_irq_id = RV_IRQ_MTI;
    end
    plic_elig_wake = (RV_IRQ_CTRL != RV_IRQ_CLIC) && (pending != 32'd0);
  end

  assign plic_elig_take = plic_elig_wake && irq_global_en && (!debug_mode_q) &&
                          (!irq_step_mask);
  assign irq_wake       = (RV_IRQ_CTRL == RV_IRQ_CLIC) ? clic_elig_wake : plic_elig_wake;
  assign irq_take_cond  = (RV_IRQ_CTRL == RV_IRQ_CLIC) ? clic_elig_take : plic_elig_take;
  assign irq_take_id    = (RV_IRQ_CTRL == RV_IRQ_CLIC) ? clic_irq_i.id : plic_irq_id;

  always_comb begin
    if (RV_IRQ_CTRL == RV_IRQ_CLIC) begin
      irq_target_pc = mtvec_clic_base;
    end else if (mtvec_q[0]) begin
      irq_target_pc = mtvec_plic_base + {18'd0, plic_irq_id, 2'b00};
    end else begin
      irq_target_pc = mtvec_plic_base;
    end
  end

  // -------------------------------------------------------------------------
  // Unified CSR Read / Write Logic (shared by instruction & Debug Module)
  // -------------------------------------------------------------------------
  logic        dm_is_csr;
  logic        dm_is_gpr;
  logic        dm_csr_active;
  logic [11:0] csr_eff_addr;
  logic        csr_eff_do_write;
  logic        csr_eff_is_dm;
  logic [31:0] csr_src_val;
  logic [31:0] csr_wdata_calc;
  logic [31:0] csr_rdata_mux;
  logic        csr_illegal_mux;
  logic        csr_is_pmp;
  logic        csr_is_trig;
  logic        csr_is_dbg;
  logic        csr_is_fp;
  logic        csr_ro_addr;

  assign dm_is_gpr     = (state_q == ST_DEBUG) && dm_req_i.reg_req &&
                         (dm_req_i.reg_addr[15:5] == 11'h080);
  assign dm_is_csr     = (state_q == ST_DEBUG) && dm_req_i.reg_req &&
                         (dm_req_i.reg_addr[15:12] == 4'h0);
  assign dm_csr_active = DBG_EN && dm_is_csr;

  assign csr_eff_is_dm = dm_csr_active;
  assign csr_eff_addr  = dm_csr_active ? dm_req_i.reg_addr[11:0] : csr_addr_i;
  assign csr_src_val   = csr_use_imm_i ? {27'd0, rs1_addr_i} : rs1_data_i;

  always_comb begin
    csr_eff_do_write = 1'b0;
    csr_wdata_calc   = 32'h0000_0000;
    if (dm_csr_active) begin
      csr_eff_do_write = dm_req_i.reg_wr;
      csr_wdata_calc   = dm_req_i.reg_wdata;
    end else begin
      case (csr_op_i)
        RV_CSR_RW: begin
          csr_eff_do_write = 1'b1;
          csr_wdata_calc   = csr_src_val;
        end
        RV_CSR_RS: begin
          csr_eff_do_write = (rs1_addr_i != 5'd0);
          csr_wdata_calc   = csr_rdata_mux | csr_src_val;
        end
        RV_CSR_RC: begin
          csr_eff_do_write = (rs1_addr_i != 5'd0);
          csr_wdata_calc   = csr_rdata_mux & (~csr_src_val);
        end
        default: begin
          csr_eff_do_write = 1'b0;
          csr_wdata_calc   = 32'h0000_0000;
        end
      endcase
    end
  end

  assign csr_is_pmp = ((csr_eff_addr >= CSR_PMPCFG0) && (csr_eff_addr <= CSR_PMPCFG3)) ||
                      ((csr_eff_addr >= CSR_PMPADDR0) && (csr_eff_addr <= CSR_PMPADDR15)) ||
                      (csr_eff_addr == CSR_MSECCFG) || (csr_eff_addr == CSR_MSECCFGH);

  assign csr_is_trig = (csr_eff_addr == CSR_TSELECT) || (csr_eff_addr == CSR_TDATA1) ||
                       (csr_eff_addr == CSR_TDATA2)  || (csr_eff_addr == CSR_TINFO);

  assign csr_is_dbg  = (csr_eff_addr == CSR_DCSR) || (csr_eff_addr == CSR_DPC) ||
                       (csr_eff_addr == CSR_DSCRATCH0) || (csr_eff_addr == CSR_DSCRATCH1);

  assign csr_is_fp   = (csr_eff_addr == CSR_FFLAGS) || (csr_eff_addr == CSR_FRM) ||
                       (csr_eff_addr == CSR_FCSR);

  assign csr_ro_addr = (csr_eff_addr[11:10] == 2'b11);

  always_comb begin
    csr_rdata_mux   = 32'h0000_0000;
    csr_illegal_mux = 1'b0;

    // Privilege and read-only enforcement (bypassed only on DM access)
    if ((!csr_eff_is_dm) && (csr_eff_addr[9:8] > priv_q)) begin
      csr_illegal_mux = 1'b1;
    end else if (csr_eff_do_write && csr_ro_addr) begin
      csr_illegal_mux = 1'b1;
    end else if (csr_is_fp) begin
      if (fp_enabled) begin
        case (csr_eff_addr)
          CSR_FFLAGS: csr_rdata_mux = {27'd0, fcsr_i[4:0]};
          CSR_FRM:    csr_rdata_mux = {29'd0, fcsr_i[7:5]};
          CSR_FCSR:   csr_rdata_mux = {24'd0, fcsr_i[7:0]};
          default:    csr_illegal_mux = 1'b1;
        endcase
      end else begin
        csr_illegal_mux = 1'b1;
      end
    end else if (csr_eff_addr == CSR_SSP) begin
      if (CFI_EN && (cfi_ssp_csr_ok_i || csr_eff_is_dm)) begin
        csr_rdata_mux = cfi_ssp_i;
      end else begin
        csr_illegal_mux = 1'b1;
      end
    end else if (csr_is_pmp) begin
      if (PMP_EN) begin
        csr_rdata_mux   = pmp_csr_rdata_i;
        csr_illegal_mux = pmp_csr_illegal_i;
        if (CFI_EN && (csr_eff_addr == CSR_MSECCFG)) begin
          csr_rdata_mux   = pmp_csr_rdata_i | {21'd0, mseccfg_mlpe_q, 10'd0};
          csr_illegal_mux = 1'b0;
        end
      end else if (CFI_EN && (csr_eff_addr == CSR_MSECCFG)) begin
        csr_rdata_mux = {21'd0, mseccfg_mlpe_q, 10'd0};
      end else if (CFI_EN && (csr_eff_addr == CSR_MSECCFGH)) begin
        csr_rdata_mux = 32'h0000_0000;
      end else begin
        csr_illegal_mux = 1'b1;
      end
    end else if (csr_is_trig) begin
      if (DBG_EN) begin
        csr_rdata_mux   = trig_csr_rdata_i;
        csr_illegal_mux = trig_csr_illegal_i;
      end else begin
        csr_illegal_mux = 1'b1;
      end
    end else if (csr_is_dbg) begin
      if (DBG_EN && (debug_mode_q || csr_eff_is_dm)) begin
        case (csr_eff_addr)
          CSR_DCSR:      csr_rdata_mux = dcsr_val;
          CSR_DPC:       csr_rdata_mux = {dpc_q, 1'b0};
          CSR_DSCRATCH0: csr_rdata_mux = dscratch0_q;
          CSR_DSCRATCH1: csr_rdata_mux = dscratch1_q;
          default:       csr_illegal_mux = 1'b1;
        endcase
      end else begin
        csr_illegal_mux = 1'b1;
      end
    end else begin
      case (csr_eff_addr)
        CSR_MSTATUS:    csr_rdata_mux = mstatus_val;
        CSR_MSTATUSH:   csr_rdata_mux = mstatush_val;
        CSR_MISA:       csr_rdata_mux = MISA_VAL;
        CSR_MIE:        csr_rdata_mux = mie_q;
        CSR_MTVEC:      csr_rdata_mux = mtvec_q;
        CSR_MCOUNTEREN: csr_rdata_mux = {29'd0, mcounteren_q};
        CSR_MTVT:       csr_rdata_mux = mtvt_q;
        CSR_MENVCFG:    csr_rdata_mux = menvcfg_val;
        CSR_MENVCFGH:   csr_rdata_mux = 32'h0000_0000;
        CSR_MSCRATCH:   csr_rdata_mux = mscratch_q;
        CSR_MEPC:       csr_rdata_mux = {mepc_q, 1'b0};
        CSR_MCAUSE:     csr_rdata_mux = mcause_q;
        CSR_MTVAL:      csr_rdata_mux = mtval_q;
        CSR_MIP:        csr_rdata_mux = mip_val;
        CSR_MNXTI:      csr_rdata_mux = mnxti_val;
        CSR_MINTTHRESH: csr_rdata_mux = {24'd0, mintthresh_q};
        CSR_MINTSTATUS: csr_rdata_mux = {mintstatus_mil_q, 24'd0};
        CSR_MLWID: begin
          if (WG_EN && ((priv_q == RV_PRIV_M) || csr_eff_is_dm)) begin
            csr_rdata_mux = {31'd0, wg_mlwid_q};
          end else begin
            csr_illegal_mux = 1'b1;
          end
        end
        CSR_MWID: begin
          if (WG_EN && ((priv_q == RV_PRIV_M) || csr_eff_is_dm)) begin
            csr_rdata_mux = {wg_mwid_lock_q, 30'd0, wg_mwid_q};
          end else begin
            csr_illegal_mux = 1'b1;
          end
        end
        CSR_MLWIDLIST: begin
          if (WG_EN && ((priv_q == RV_PRIV_M) || csr_eff_is_dm)) begin
            csr_rdata_mux = {wg_mlwidlist_lock_q, 29'd0, wg_mlwidlist_q};
          end else begin
            csr_illegal_mux = 1'b1;
          end
        end
        CSR_MCYCLE:     csr_rdata_mux = mcycle_q[31:0];
        CSR_MCYCLEH:    csr_rdata_mux = mcycle_q[63:32];
        CSR_MINSTRET:   csr_rdata_mux = minstret_q[31:0];
        CSR_MINSTRETH:  csr_rdata_mux = minstret_q[63:32];
        CSR_CYCLE: begin
          if ((priv_q == RV_PRIV_M) || csr_eff_is_dm || mcounteren_q[0]) begin
            csr_rdata_mux = mcycle_q[31:0];
          end else begin
            csr_illegal_mux = 1'b1;
          end
        end
        CSR_CYCLEH: begin
          if ((priv_q == RV_PRIV_M) || csr_eff_is_dm || mcounteren_q[0]) begin
            csr_rdata_mux = mcycle_q[63:32];
          end else begin
            csr_illegal_mux = 1'b1;
          end
        end
        CSR_TIME: begin
          if ((priv_q == RV_PRIV_M) || csr_eff_is_dm || mcounteren_q[1]) begin
            csr_rdata_mux = mtime_i[31:0];
          end else begin
            csr_illegal_mux = 1'b1;
          end
        end
        CSR_TIMEH: begin
          if ((priv_q == RV_PRIV_M) || csr_eff_is_dm || mcounteren_q[1]) begin
            csr_rdata_mux = mtime_i[63:32];
          end else begin
            csr_illegal_mux = 1'b1;
          end
        end
        CSR_INSTRET: begin
          if ((priv_q == RV_PRIV_M) || csr_eff_is_dm || mcounteren_q[2]) begin
            csr_rdata_mux = minstret_q[31:0];
          end else begin
            csr_illegal_mux = 1'b1;
          end
        end
        CSR_INSTRETH: begin
          if ((priv_q == RV_PRIV_M) || csr_eff_is_dm || mcounteren_q[2]) begin
            csr_rdata_mux = minstret_q[63:32];
          end else begin
            csr_illegal_mux = 1'b1;
          end
        end
        CSR_MVENDORID:  csr_rdata_mux = 32'h0000_0000;
        CSR_MARCHID:    csr_rdata_mux = 32'h0000_0000;
        CSR_MIMPID:     csr_rdata_mux = 32'h0000_0001;
        CSR_MHARTID:    csr_rdata_mux = HART_ID;
        CSR_MCONFIGPTR: csr_rdata_mux = 32'h0000_0000;
        default:        csr_illegal_mux = 1'b1;
      endcase
    end
  end

  // -------------------------------------------------------------------------
  // Instruction Classification (FP, CFI, LSU)
  // -------------------------------------------------------------------------
  logic       is_fp_flw;
  logic       is_fp_fsw;
  logic       is_fp_lsu;
  logic       is_fp_compute;
  logic       is_fp_any;
  logic       is_cfi_sspush;
  logic       is_cfi_sspopchk;
  logic       is_cfi_ssamoswap;
  logic       is_cfi_lsu;
  logic       is_cfi_ss_op;
  rv_lsu_op_e lsu_op_eff;
  logic       lsu_any_req;
  logic [31:0] lsu_eff_addr;
  logic       is_lsu_store_op;
  logic       if_fault_any;

  assign is_fp_flw        = (fp_op_i == RV_FP_OP_FLW);
  assign is_fp_fsw        = (fp_op_i == RV_FP_OP_FSW);
  assign is_fp_lsu        = is_fp_flw || is_fp_fsw;
  assign is_fp_compute    = (fp_op_i != RV_FP_OP_NONE) && (!is_fp_lsu);
  assign is_fp_any        = (fp_op_i != RV_FP_OP_NONE);

  assign is_cfi_sspush    = (cfi_op_i == RV_CFI_SSPUSH);
  assign is_cfi_sspopchk  = (cfi_op_i == RV_CFI_SSPOPCHK);
  assign is_cfi_ssamoswap = (cfi_op_i == RV_CFI_SSAMOSWAP);
  assign is_cfi_lsu       = is_cfi_sspush || is_cfi_sspopchk || is_cfi_ssamoswap;
  assign is_cfi_ss_op     = is_cfi_lsu;

  logic       is_zcmp_any;
  logic       is_zcmp_push;
  logic       is_zcmp_pop_any;
  logic       is_zcmp_ret_any;
  logic       is_zcmp_mem;
  logic       is_zcmp_mv;
  logic [31:0] zcmp_adj_w;
  logic [3:0]  zcmp_nregs_w;
  logic [4:0]  zcmp_first_reg_w;
  logic [31:0] zcmp_launch_addr_w;
  logic        zcmp_is_push_q;
  logic        zcmp_is_ret_q;
  logic        zcmp_in_mem_issue;
  logic        zcmp_in_mem_wait;
  logic        zcmp_in_sp_wb;
  logic        zcmp_in_retz_a0;
  logic        zcmp_in_mv2;
  logic        zcmp_retire_pulse;
  logic        zcmp_fault_pulse;

  assign is_zcmp_any        = ZCMP_EN && (zcmp_op_i != RV_ZCMP_NONE);
  assign is_zcmp_push       = ZCMP_EN && (zcmp_op_i == RV_ZCMP_PUSH);
  assign is_zcmp_pop_any    = ZCMP_EN && ((zcmp_op_i == RV_ZCMP_POP) ||
                                          (zcmp_op_i == RV_ZCMP_POPRET) ||
                                          (zcmp_op_i == RV_ZCMP_POPRETZ));
  assign is_zcmp_ret_any    = ZCMP_EN && ((zcmp_op_i == RV_ZCMP_POPRET) ||
                                          (zcmp_op_i == RV_ZCMP_POPRETZ));
  assign is_zcmp_mem        = is_zcmp_push || is_zcmp_pop_any;
  assign is_zcmp_mv         = ZCMP_EN && ((zcmp_op_i == RV_ZCMP_MVSA01) ||
                                          (zcmp_op_i == RV_ZCMP_MVA01S));
  assign zcmp_adj_w         = zcmp_stack_adj(zcmp_rlist_i, zcmp_spimm_i);
  assign zcmp_nregs_w       = zcmp_nregs(zcmp_rlist_i);
  assign zcmp_first_reg_w   = zcmp_reg_at(zcmp_nregs_w - 4'd1);
  assign zcmp_launch_addr_w = is_zcmp_push ? (rs1_data_i - 32'd4) :
                                             (rs1_data_i + zcmp_adj_w - 32'd4);

  assign zcmp_is_push_q     = (op_zcmp_op_q == RV_ZCMP_PUSH);
  assign zcmp_is_ret_q      = (op_zcmp_op_q == RV_ZCMP_POPRET) ||
                              (op_zcmp_op_q == RV_ZCMP_POPRETZ);
  assign zcmp_in_mv2        = (state_q == ST_ZCMP) && (zcmp_phase_q == ZCMP_PH_MV2);
  assign zcmp_in_mem_issue  = (state_q == ST_ZCMP) && (zcmp_phase_q == ZCMP_PH_MEM_ISSUE);
  assign zcmp_in_mem_wait   = (state_q == ST_ZCMP) && (zcmp_phase_q == ZCMP_PH_MEM_WAIT);
  assign zcmp_in_sp_wb      = (state_q == ST_ZCMP) && (zcmp_phase_q == ZCMP_PH_SP_WB);
  assign zcmp_in_retz_a0    = (state_q == ST_ZCMP) && (zcmp_phase_q == ZCMP_PH_RETZ_A0);
  assign zcmp_fault_pulse   = ZCMP_EN && zcmp_in_mem_wait && lsu_fault_i;
  assign zcmp_retire_pulse  = ZCMP_EN && (
    zcmp_in_mv2 ||
    (zcmp_in_sp_wb && (op_zcmp_op_q != RV_ZCMP_POPRETZ)) ||
    zcmp_in_retz_a0
  );

  always_comb begin
    lsu_op_eff   = lsu_op_i;
    lsu_eff_addr = alu_res_i;
    if (is_fp_flw) begin
      lsu_op_eff = RV_LSU_LW;
    end else if (is_fp_fsw) begin
      lsu_op_eff = RV_LSU_SW;
    end else if (is_cfi_sspush) begin
      lsu_op_eff   = RV_LSU_SW;
      lsu_eff_addr = cfi_ss_push_addr_i;
    end else if (is_cfi_sspopchk) begin
      lsu_op_eff   = RV_LSU_LW;
      lsu_eff_addr = cfi_ss_pop_addr_i;
    end else if (is_cfi_ssamoswap) begin
      lsu_op_eff   = RV_LSU_LW;
      lsu_eff_addr = rs1_data_i;
    end else if (is_zcmp_push) begin
      lsu_op_eff   = RV_LSU_SW;
      lsu_eff_addr = zcmp_launch_addr_w;
    end else if (is_zcmp_pop_any) begin
      lsu_op_eff   = RV_LSU_LW;
      lsu_eff_addr = zcmp_launch_addr_w;
    end
  end

  assign lsu_any_req     = (lsu_op_i != RV_LSU_NONE) || is_fp_lsu || is_cfi_lsu || is_zcmp_mem;
  assign is_lsu_store_op = (lsu_op_eff == RV_LSU_SB) || (lsu_op_eff == RV_LSU_SH) ||
                           (lsu_op_eff == RV_LSU_SW);
  assign if_fault_any    = ex_fetch_err_i || ex_pmp_err_i;

  // -------------------------------------------------------------------------
  // Execution Decision Logic
  // -------------------------------------------------------------------------
  logic        run_active;
  logic        halt_take_run;
  logic        halt_take_sleep;
  logic        irq_take_run;
  logic        trig_if_hit;
  logic        trig_lsu_hit;
  logic        cfi_lpe_fault_eff;
  logic        fp_disabled_fault;
  logic        launch_fp_pre;
  logic        fp_rm_fault;
  logic        ebreak_to_dbg;
  logic        ebreak_to_trap;
  logic        is_csr_insn;
  logic        is_mret_ok;
  logic        is_dret_ok;
  logic        is_ecall_insn;
  logic        is_wfi_ok;
  logic        is_fence_i;
  logic        insn_illegal_pre;
  logic        insn_illegal_eff;
  logic        is_branch_taken;
  logic [31:0] branch_target;
  logic        branch_misalign;
  logic [31:0] next_seq_pc;
  logic [31:0] next_exec_pc;
  logic        pred_mispredict;
  logic        sync_trap;
  logic [30:0] sync_trap_cause;
  logic [31:0] sync_trap_tval;
  logic        enter_dbg_insn;
  logic [2:0]  enter_dbg_cause;
  logic [31:0] enter_dbg_pc;
  logic        retire_1cyc;
  logic        launch_mul;
  logic        launch_div;
  logic        launch_fp;
  logic        launch_lsu;
  logic        launch_zcmp;
  logic        launch_zcmp_mem;
  logic        csr_wr_commit;
  logic        csr_dm_wr_commit;
  logic        ss_pop_fault;

  assign next_seq_pc       = ex_pc_i + {29'd0, ex_len_i};
  assign is_csr_insn       = (csr_op_i != RV_CSR_NONE);
  assign is_mret_ok        = (sys_op_i == RV_SYS_MRET) && (priv_q == RV_PRIV_M);
  assign is_dret_ok        = (sys_op_i == RV_SYS_DRET) && DBG_EN && debug_mode_q;
  assign is_ecall_insn     = (sys_op_i == RV_SYS_ECALL);
  assign is_wfi_ok         = (sys_op_i == RV_SYS_WFI) && (priv_q == RV_PRIV_M);
  assign is_fence_i        = (sys_op_i == RV_SYS_FENCE_I);
  assign is_branch_taken   = (br_op_i != RV_BR_NONE) && br_taken_i;
  assign branch_target     = (br_op_i == RV_BR_JALR) ? (alu_res_i & 32'hFFFF_FFFE) : alu_res_i;
  assign branch_misalign   = is_branch_taken && (branch_target[0] != 1'b0);

  assign pred_mispredict   = (is_branch_taken != ex_pred_taken_i) ||
                             (is_branch_taken && (branch_target[31:1] != ex_pred_target_i));

  assign ebreak_to_dbg     = DBG_EN && (sys_op_i == RV_SYS_EBREAK) &&
                             (debug_mode_q ||
                              ((priv_q == RV_PRIV_M) && dcsr_ebreakm_q) ||
                              ((priv_q == RV_PRIV_U) && dcsr_ebreaku_q));
  assign ebreak_to_trap    = (sys_op_i == RV_SYS_EBREAK) && (!ebreak_to_dbg);

  assign fp_disabled_fault = is_fp_any && (!fp_enabled);

  assign halt_take_run     = DBG_EN && (state_q == ST_RUN) && (!debug_mode_q) &&
                             dm_req_i.halt_req;
  assign halt_take_sleep   = DBG_EN && (state_q == ST_SLEEP) && (!debug_mode_q) &&
                             dm_req_i.halt_req;
  assign irq_take_run      = (state_q == ST_RUN) && (!halt_take_run) && irq_take_cond;
  assign run_active        = (state_q == ST_RUN) && (!halt_take_run) && (!irq_take_run) &&
                             ex_valid_i;

  assign trig_if_hit       = DBG_EN && run_active && (!debug_mode_q) && trig_hit_i.if_hit;

  // Priority: IF/access fault > cfi_lpe_fault_i > illegal_i
  assign cfi_insn_valid_o  = run_active && (!debug_mode_q) && (!trig_if_hit) && (!if_fault_any);
  assign cfi_lpe_fault_eff = CFI_EN && cfi_insn_valid_o && cfi_lpe_fault_i;

  // Loop-free pre-RM legality check driving fp_active_o
  assign insn_illegal_pre  = illegal_i ||
                             fp_disabled_fault ||
                             (is_csr_insn && csr_illegal_mux) ||
                             ((sys_op_i == RV_SYS_MRET) && (priv_q != RV_PRIV_M)) ||
                             ((sys_op_i == RV_SYS_DRET) && (!(DBG_EN && debug_mode_q))) ||
                             ((sys_op_i == RV_SYS_WFI) && (priv_q != RV_PRIV_M));

  assign launch_fp_pre     = run_active && (!trig_if_hit) && (!if_fault_any) &&
                             (!cfi_lpe_fault_eff) && (!insn_illegal_pre) && is_fp_compute;
  assign fp_rm_fault       = FPU_EN && launch_fp_pre && fp_rm_illegal_i;
  assign insn_illegal_eff  = insn_illegal_pre || fp_rm_fault;

  // Trigger evaluation outputs (zero combinational dependency on trig_hit_i)
  assign trig_if_valid_o   = (state_q == ST_RUN) && ex_valid_i;
  assign trig_if_pc_o      = ex_pc_i;
  assign trig_lsu_valid_o  = (state_q == ST_RUN) && ex_valid_i && (!if_fault_any) &&
                             (!cfi_lpe_fault_eff) && (!insn_illegal_pre) && lsu_any_req;
  assign trig_lsu_wr_o     = is_lsu_store_op;
  assign trig_lsu_addr_o   = lsu_eff_addr;

  assign trig_lsu_hit      = DBG_EN && run_active && (!debug_mode_q) && (!if_fault_any) &&
                             (!trig_if_hit) && (!cfi_lpe_fault_eff) && (!insn_illegal_eff) &&
                             lsu_any_req && (trig_hit_i.ld_hit || trig_hit_i.st_hit);

  always_comb begin
    sync_trap       = 1'b0;
    sync_trap_cause = RV_CAUSE_ILLEGAL_INSN;
    sync_trap_tval  = 32'h0000_0000;
    enter_dbg_insn  = 1'b0;
    enter_dbg_cause = 3'd3;
    enter_dbg_pc    = ex_pc_i;
    next_exec_pc    = next_seq_pc;

    if (run_active) begin
      if (trig_if_hit) begin
        if (trig_hit_i.action_dmode) begin
          enter_dbg_insn  = 1'b1;
          enter_dbg_cause = 3'd2;
          enter_dbg_pc    = ex_pc_i;
        end else begin
          sync_trap       = 1'b1;
          sync_trap_cause = RV_CAUSE_BREAKPOINT;
          sync_trap_tval  = ex_pc_i;
        end
      end else if (if_fault_any) begin
        sync_trap       = 1'b1;
        sync_trap_cause = RV_CAUSE_INSN_ACCESS;
        sync_trap_tval  = ex_fault_addr_i;
      end else if (cfi_lpe_fault_eff) begin
        sync_trap       = 1'b1;
        sync_trap_cause = RV_CAUSE_SW_CHECK;
        sync_trap_tval  = RV_SW_CHECK_LPE;
      end else if (insn_illegal_eff) begin
        sync_trap       = 1'b1;
        sync_trap_cause = RV_CAUSE_ILLEGAL_INSN;
        sync_trap_tval  = ex_is_rvc_i ? {16'h0000, ex_insn_i[15:0]} : ex_insn_i;
      end else if (ebreak_to_dbg) begin
        enter_dbg_insn  = 1'b1;
        enter_dbg_cause = 3'd1;
        enter_dbg_pc    = ex_pc_i;
      end else if (ebreak_to_trap) begin
        sync_trap       = 1'b1;
        sync_trap_cause = RV_CAUSE_BREAKPOINT;
        sync_trap_tval  = ex_pc_i;
      end else if (is_ecall_insn) begin
        sync_trap       = 1'b1;
        sync_trap_cause = (priv_q == RV_PRIV_U) ? RV_CAUSE_ECALL_U : RV_CAUSE_ECALL_M;
        sync_trap_tval  = 32'h0000_0000;
      end else if (trig_lsu_hit) begin
        if (trig_hit_i.action_dmode) begin
          enter_dbg_insn  = 1'b1;
          enter_dbg_cause = 3'd2;
          enter_dbg_pc    = ex_pc_i;
        end else begin
          sync_trap       = 1'b1;
          sync_trap_cause = RV_CAUSE_BREAKPOINT;
          sync_trap_tval  = lsu_eff_addr;
        end
      end else if (branch_misalign) begin
        sync_trap       = 1'b1;
        sync_trap_cause = RV_CAUSE_INSN_MISALIGN;
        sync_trap_tval  = branch_target;
      end else if (is_mret_ok) begin
        next_exec_pc = {mepc_q, 1'b0};
      end else if (is_dret_ok) begin
        next_exec_pc = {dpc_q, 1'b0};
      end else if (is_branch_taken) begin
        next_exec_pc = branch_target;
      end
    end
  end

  assign launch_mul = run_active && (!sync_trap) && (!enter_dbg_insn) &&
                      (mul_op_i != RV_MUL_NONE);
  assign launch_div = run_active && (!sync_trap) && (!enter_dbg_insn) &&
                      (div_op_i != RV_DIV_NONE);
  assign launch_fp       = launch_fp_pre && (!fp_rm_fault);
  assign launch_zcmp     = ZCMP_EN && run_active && (!sync_trap) && (!enter_dbg_insn) &&
                           is_zcmp_any;
  assign launch_zcmp_mem = launch_zcmp && is_zcmp_mem;
  assign launch_lsu      = run_active && (!sync_trap) && (!enter_dbg_insn) && lsu_any_req &&
                           (!is_zcmp_mem);

  // Single-cycle retirement: ALU, bitmanip, branch, JAL/JALR, CSR, system,
  // LPAD/MOP/SSRD, fast MUL done, fast FP done (FMV.X.W / FMV.W.X)
  assign retire_1cyc = run_active && (!sync_trap) && (!enter_dbg_insn) &&
                       (!launch_div) && (!launch_lsu) && (!launch_zcmp) &&
                       ((!launch_mul) || mul_done_i) &&
                       ((!launch_fp) || fp_done_i);

  assign csr_wr_commit    = retire_1cyc && is_csr_insn && csr_eff_do_write &&
                            (!csr_illegal_mux);
  assign csr_dm_wr_commit = dm_csr_active && dm_req_i.reg_wr && (!csr_illegal_mux);

  // External CSR forwarding ports
  assign pmp_csr_wr_o    = csr_is_pmp && (csr_wr_commit || csr_dm_wr_commit);
  assign pmp_csr_addr_o  = csr_eff_addr;
  assign pmp_csr_wdata_o = csr_wdata_calc;

  assign trig_csr_wr_o    = csr_is_trig && (csr_wr_commit || csr_dm_wr_commit);
  assign trig_csr_addr_o  = csr_eff_addr;
  assign trig_csr_wdata_o = csr_wdata_calc;

  assign fcsr_wr_en_o    = FPU_EN && csr_is_fp && (csr_wr_commit || csr_dm_wr_commit);
  assign fcsr_wr_addr_o  = csr_eff_addr;
  assign fcsr_wr_wdata_o = csr_wdata_calc;

  assign cfi_ssp_csr_wr_o    = CFI_EN && (csr_eff_addr == CSR_SSP) &&
                               (csr_wr_commit || csr_dm_wr_commit);
  assign cfi_ssp_csr_wdata_o = csr_wdata_calc;

  // -------------------------------------------------------------------------
  // ALU / MUL / DIV / FPU / CFI / LSU Control Outputs
  // -------------------------------------------------------------------------
  assign mul_active_o = launch_mul || ((state_q == ST_WAIT_OP) && (wait_kind_q == WAIT_MUL));
  assign mul_flush_o  = (state_q == ST_DEBUG) || halt_take_run || irq_take_run;

  assign div_active_o = launch_div || ((state_q == ST_WAIT_OP) && (wait_kind_q == WAIT_DIV));
  assign div_flush_o  = (state_q == ST_DEBUG) || halt_take_run || irq_take_run;

  assign fp_active_o    = launch_fp_pre || ((state_q == ST_WAIT_OP) && (wait_kind_q == WAIT_FPU));
  assign fp_flush_o     = (state_q == ST_DEBUG) || halt_take_run || irq_take_run;
  assign fp_lsu_we_o    = FPU_EN && (state_q == ST_WAIT_OP) && (wait_kind_q == WAIT_LSU) &&
                          lsu_done_i && lsu_wb_en_i && lsu_wb_is_fp_i;
  assign fp_lsu_waddr_o = lsu_wb_addr_i;
  assign fp_lsu_wdata_o = lsu_wb_data_i;

  assign lsu_req_valid_o       = launch_lsu || launch_zcmp_mem ||
                                 (ZCMP_EN && zcmp_in_mem_issue) ||
                                 ((state_q == ST_VEC_FETCH) && (!vec_launched_q));
  assign lsu_op_o              = (state_q == ST_VEC_FETCH) ? RV_LSU_LW :
                                 (zcmp_in_mem_issue ? (zcmp_is_push_q ? RV_LSU_SW : RV_LSU_LW) :
                                                      lsu_op_eff);
  assign lsu_is_fp_o           = (state_q != ST_VEC_FETCH) && (!zcmp_in_mem_issue) &&
                                 (!is_zcmp_mem) && is_fp_lsu;
  assign lsu_is_ss_amo_o       = (state_q != ST_VEC_FETCH) && (!zcmp_in_mem_issue) &&
                                 (!is_zcmp_mem) && is_cfi_ssamoswap;
  assign lsu_ss_access_fault_o = (state_q != ST_VEC_FETCH) && (!zcmp_in_mem_issue) &&
                                 (!is_zcmp_mem) && is_cfi_ss_op;
  assign lsu_addr_o            = (state_q == ST_VEC_FETCH) ? vec_addr_q :
                                 (zcmp_in_mem_issue ? zcmp_addr_q : lsu_eff_addr);
  assign lsu_wdata_o           = (is_fp_fsw && (!zcmp_in_mem_issue) && (!is_zcmp_mem)) ?
                                 fp_rs2_data_i : rs2_data_i;
  assign lsu_rd_addr_o         = (state_q == ST_VEC_FETCH) ? 5'd0 :
                                 (zcmp_in_mem_issue ? zcmp_reg_at(zcmp_rem_q) :
                                  (is_zcmp_pop_any ? zcmp_first_reg_w : rd_addr_i));
  assign lsu_trig_kill_o       = (state_q != ST_VEC_FETCH) && (!zcmp_in_mem_issue) && trig_lsu_hit;
  assign lsu_flush_o           = 1'b0;

  assign zcmp_rf_ren_o         = ZCMP_EN && zcmp_in_mem_issue && zcmp_is_push_q;
  assign zcmp_rf_raddr_o       = zcmp_reg_at(zcmp_rem_q);

  // CFI commit, trap save/restore, and shadow-stack commit signals
  assign cfi_ss_commit_push_o = CFI_EN && (state_q == ST_WAIT_OP) && (wait_kind_q == WAIT_LSU) &&
                                (op_cfi_op_q == RV_CFI_SSPUSH) && lsu_done_i;
  assign cfi_ss_commit_pop_o  = CFI_EN && (state_q == ST_WAIT_OP) && (wait_kind_q == WAIT_LSU) &&
                                (op_cfi_op_q == RV_CFI_SSPOPCHK) && lsu_done_i;
  assign cfi_ss_pop_data_o    = lsu_wb_data_i;
  assign cfi_ss_rs1_val_o     = op_rs1_data_q;
  assign ss_pop_fault         = cfi_ss_commit_pop_o && cfi_ss_fault_i;

  assign cfi_insn_commit_o     = CFI_EN && retire_1cyc && (!debug_mode_q) &&
                                 ((cfi_op_i == RV_CFI_LPAD) || (br_op_i == RV_BR_JALR));
  assign cfi_is_indirect_jmp_o = (br_op_i == RV_BR_JALR);
  assign cfi_jmp_rs1_o         = rs1_addr_i;

  assign cfi_trap_enter_o = CFI_EN && (
    irq_take_run ||
    (run_active && sync_trap) ||
    ((state_q == ST_WAIT_OP) && (wait_kind_q == WAIT_LSU) && (lsu_fault_i || ss_pop_fault)) ||
    zcmp_fault_pulse
  );
  assign cfi_mret_o             = CFI_EN && retire_1cyc && is_mret_ok;
  assign cfi_mpelp_restore_o    = CFI_EN ? mstatush_mpelp_q : 1'b0;
  assign cfi_mret_target_priv_o = USER_MODE_EN ? mstatus_mpp_q : RV_PRIV_M;

  // -------------------------------------------------------------------------
  // BTB / RAS Training Port
  // -------------------------------------------------------------------------
  logic is_link_rd;
  logic is_link_rs1;

  assign is_link_rd        = (rd_addr_i == 5'd1) || (rd_addr_i == 5'd5);
  assign is_link_rs1       = (rs1_addr_i == 5'd1) || (rs1_addr_i == 5'd5);
  assign btb_upd_valid_o   = (retire_1cyc && (br_op_i != RV_BR_NONE) && (!debug_mode_q)) ||
                             (ZCMP_EN && zcmp_retire_pulse && zcmp_is_ret_q && (!debug_mode_q));
  assign btb_upd_pc_o      = zcmp_retire_pulse ? op_pc_q[31:1] : ex_pc_i[31:1];
  assign btb_upd_taken_o   = zcmp_retire_pulse ? 1'b1 : is_branch_taken;
  assign btb_upd_target_o  = zcmp_retire_pulse ? zcmp_ra_q[31:1] : branch_target[31:1];
  assign btb_upd_is_call_o = (!zcmp_retire_pulse) &&
                             ((br_op_i == RV_BR_JAL) || (br_op_i == RV_BR_JALR)) && is_link_rd;
  assign btb_upd_is_ret_o  = zcmp_retire_pulse ? 1'b1 :
                             ((br_op_i == RV_BR_JALR) && is_link_rs1 &&
                              ((!is_link_rd) || (rd_addr_i != rs1_addr_i)));

  // I-cache invalidation pulse for FENCE.I
  assign icache_inv_all_o = retire_1cyc && is_fence_i;

  // -------------------------------------------------------------------------
  // Regfile Writeback & Debug Module Interface
  // -------------------------------------------------------------------------
  always_comb begin
    rf_we_o    = 1'b0;
    rf_waddr_o = rd_addr_i;
    rf_wdata_o = alu_res_i;

    if (retire_1cyc && rd_wen_i && (rd_addr_i != 5'd0)) begin
      rf_we_o = 1'b1;
      if ((br_op_i == RV_BR_JAL) || (br_op_i == RV_BR_JALR)) begin
        rf_wdata_o = next_seq_pc;
      end else if (is_csr_insn) begin
        rf_wdata_o = csr_rdata_mux;
      end else if (launch_mul && mul_done_i) begin
        rf_wdata_o = mul_res_i;
      end else if (launch_fp && fp_done_i && fp_int_we_i) begin
        rf_wdata_o = fp_int_res_i;
      end else if (cfi_op_i == RV_CFI_SSRD) begin
        rf_wdata_o = cfi_ssp_i;
      end else if (BM_EN && (bm_op_i != RV_BM_NONE)) begin
        rf_wdata_o = bm_res_i;
      end else begin
        rf_wdata_o = alu_res_i;
      end
    end else if (launch_zcmp && is_zcmp_mv) begin
      rf_we_o    = 1'b1;
      rf_waddr_o = (zcmp_op_i == RV_ZCMP_MVSA01) ? zcmp_sreg_map(zcmp_r1s_i) : 5'd10;
      rf_wdata_o = rs1_data_i;
    end else if (ZCMP_EN && zcmp_in_mv2) begin
      rf_we_o    = (zcmp_mv_rd_q != 5'd0);
      rf_waddr_o = zcmp_mv_rd_q;
      rf_wdata_o = zcmp_mv_val_q;
    end else if (ZCMP_EN && zcmp_in_mem_wait && (!zcmp_is_push_q) && lsu_done_i &&
                 lsu_wb_en_i && (lsu_wb_addr_i != 5'd0)) begin
      rf_we_o    = 1'b1;
      rf_waddr_o = lsu_wb_addr_i;
      rf_wdata_o = lsu_wb_data_i;
    end else if (ZCMP_EN && zcmp_in_sp_wb) begin
      rf_we_o    = 1'b1;
      rf_waddr_o = 5'd2; // sp
      rf_wdata_o = zcmp_sp_new_q;
    end else if (ZCMP_EN && zcmp_in_retz_a0) begin
      rf_we_o    = 1'b1;
      rf_waddr_o = 5'd10; // a0
      rf_wdata_o = 32'h0000_0000;
    end else if (state_q == ST_WAIT_OP) begin
      if ((wait_kind_q == WAIT_MUL) && mul_done_i && op_rd_wen_q && (op_rd_q != 5'd0)) begin
        rf_we_o    = 1'b1;
        rf_waddr_o = op_rd_q;
        rf_wdata_o = mul_res_i;
      end else if ((wait_kind_q == WAIT_DIV) && div_done_i && op_rd_wen_q &&
                   (op_rd_q != 5'd0)) begin
        rf_we_o    = 1'b1;
        rf_waddr_o = op_rd_q;
        rf_wdata_o = div_res_i;
      end else if ((wait_kind_q == WAIT_FPU) && fp_done_i && fp_int_we_i &&
                   op_rd_wen_q && (op_rd_q != 5'd0)) begin
        rf_we_o    = 1'b1;
        rf_waddr_o = op_rd_q;
        rf_wdata_o = fp_int_res_i;
      end else if ((wait_kind_q == WAIT_LSU) && lsu_done_i && lsu_wb_en_i &&
                   (!lsu_wb_is_fp_i) && (lsu_wb_addr_i != 5'd0)) begin
        rf_we_o    = 1'b1;
        rf_waddr_o = lsu_wb_addr_i;
        rf_wdata_o = lsu_wb_data_i;
      end
    end
  end

  assign dbg_rf_raddr_o = dm_req_i.reg_addr[4:0];
  assign dbg_rf_we_o    = DBG_EN && dm_is_gpr && dm_req_i.reg_wr;
  assign dbg_rf_waddr_o = dm_req_i.reg_addr[4:0];
  assign dbg_rf_wdata_o = dm_req_i.reg_wdata;

  always_comb begin
    dm_resp_o           = rv_isa_pkg::RV_DM_CORE_RESP_IDLE;
    dm_resp_o.halted    = debug_mode_q;
    dm_resp_o.running   = !debug_mode_q;
    dm_resp_o.havereset = havereset_q;
    if (DBG_EN && (state_q == ST_DEBUG) && dm_req_i.reg_req) begin
      dm_resp_o.reg_ready = 1'b1;
      if (dm_is_gpr) begin
        dm_resp_o.reg_err   = 1'b0;
        dm_resp_o.reg_rdata = dbg_rf_rdata_i;
      end else if (dm_is_csr) begin
        dm_resp_o.reg_err   = csr_illegal_mux;
        dm_resp_o.reg_rdata = csr_rdata_mux;
      end else begin
        dm_resp_o.reg_err   = 1'b1;
        dm_resp_o.reg_rdata = 32'h0000_0000;
      end
    end
  end

  // -------------------------------------------------------------------------
  // Fetch Redirect & Consumption Control
  // -------------------------------------------------------------------------
  logic        ex_consume;
  logic        dm_resume_fire;
  logic [31:0] trap_vec_pc;
  logic        csr_cfg_redir;

  assign dm_resume_fire = DBG_EN && (state_q == ST_DEBUG) && dm_req_i.resume_req &&
                          (!dm_req_i.halt_req);
  assign trap_vec_pc    = (RV_IRQ_CTRL == RV_IRQ_CLIC) ? mtvec_clic_base : mtvec_plic_base;
  assign csr_cfg_redir  = is_csr_insn && csr_eff_do_write &&
                          (csr_is_pmp || (csr_eff_addr == CSR_MENVCFG) ||
                           (csr_eff_addr == CSR_MLWID) || (csr_eff_addr == CSR_MWID) ||
                           (csr_eff_addr == CSR_MLWIDLIST));

  always_comb begin
    redirect_valid_o = 1'b0;
    redirect_pc_o    = 31'd0;
    ex_consume       = 1'b0;

    if (halt_take_run || halt_take_sleep || enter_dbg_insn) begin
      redirect_valid_o = 1'b1;
      redirect_pc_o    = (enter_dbg_insn ? enter_dbg_pc[31:1] :
                          (ex_valid_i ? ex_pc_i[31:1] : last_next_pc_q[31:1]));
      ex_consume       = 1'b0;
    end else if (dm_resume_fire) begin
      redirect_valid_o = 1'b1;
      redirect_pc_o    = dpc_q;
    end else if (irq_take_run) begin
      if (!((RV_IRQ_CTRL == RV_IRQ_CLIC) && clic_irq_i.shv)) begin
        redirect_valid_o = 1'b1;
        redirect_pc_o    = irq_target_pc[31:1];
      end
    end else if (run_active) begin
      if (sync_trap) begin
        redirect_valid_o = 1'b1;
        redirect_pc_o    = trap_vec_pc[31:1];
        ex_consume       = 1'b1;
      end else if (retire_1cyc) begin
        ex_consume = 1'b1;
        if (is_mret_ok) begin
          redirect_valid_o = 1'b1;
          redirect_pc_o    = mepc_q;
        end else if (is_dret_ok) begin
          redirect_valid_o = 1'b1;
          redirect_pc_o    = dpc_q;
        end else if (pred_mispredict) begin
          redirect_valid_o = 1'b1;
          redirect_pc_o    = is_branch_taken ? branch_target[31:1] : next_seq_pc[31:1];
        end else if (is_fence_i || csr_cfg_redir) begin
          redirect_valid_o = 1'b1;
          redirect_pc_o    = next_seq_pc[31:1];
        end else if (step_pend_q && DBG_EN && (!debug_mode_q)) begin
          redirect_valid_o = 1'b1;
          redirect_pc_o    = next_exec_pc[31:1];
        end
      end else if (launch_lsu || launch_zcmp) begin
        ex_consume = 1'b1;
      end
    end else if (ZCMP_EN && (state_q == ST_ZCMP)) begin
      if (zcmp_fault_pulse) begin
        redirect_valid_o = 1'b1;
        redirect_pc_o    = trap_vec_pc[31:1];
      end else if (zcmp_retire_pulse) begin
        if (zcmp_is_ret_q) begin
          redirect_valid_o = 1'b1;
          redirect_pc_o    = zcmp_ra_q[31:1];
        end else if (step_pend_q && DBG_EN && (!debug_mode_q)) begin
          redirect_valid_o = 1'b1;
          redirect_pc_o    = last_next_pc_q[31:1];
        end
      end
    end else if (state_q == ST_WAIT_OP) begin
      if (((wait_kind_q == WAIT_MUL) && mul_done_i) ||
          ((wait_kind_q == WAIT_DIV) && div_done_i) ||
          ((wait_kind_q == WAIT_FPU) && fp_done_i)) begin
        ex_consume = 1'b1;
        if (step_pend_q && DBG_EN && (!debug_mode_q)) begin
          redirect_valid_o = 1'b1;
          redirect_pc_o    = last_next_pc_q[31:1];
        end
      end else if ((wait_kind_q == WAIT_LSU) && (lsu_fault_i || ss_pop_fault)) begin
        redirect_valid_o = 1'b1;
        redirect_pc_o    = trap_vec_pc[31:1];
      end else if (step_pend_q && DBG_EN && (!debug_mode_q) &&
                   (wait_kind_q == WAIT_LSU) && lsu_done_i) begin
        redirect_valid_o = 1'b1;
        redirect_pc_o    = last_next_pc_q[31:1];
      end
    end else if (state_q == ST_VEC_FETCH) begin
      if (lsu_done_i) begin
        redirect_valid_o = 1'b1;
        redirect_pc_o    = lsu_wb_data_i[31:1];
      end else if (lsu_fault_i) begin
        redirect_valid_o = 1'b1;
        redirect_pc_o    = mtvec_clic_base[31:1];
      end
    end
  end

  assign ex_ready_o    = ex_consume;
  assign fetch_pause_o = (state_q == ST_SLEEP) || (state_q == ST_DEBUG) ||
                         (state_q == ST_VEC_FETCH);

  // CLIC ack pulse on taking an interrupt
  assign clic_ack_o    = (RV_IRQ_CTRL == RV_IRQ_CLIC) && irq_take_run;
  assign clic_ack_id_o = clic_irq_i.id;

  // -------------------------------------------------------------------------
  // Sequential State, CSR, Trap, Debug & Counter Updates
  // -------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      state_q          <= ST_RUN;
      wait_kind_q      <= WAIT_NONE;
      fi_fsm_err_q     <= 1'b0;
      boot_pc_init_q   <= 1'b1;
      priv_q           <= RV_PRIV_M;
      debug_mode_q     <= 1'b0;
      havereset_q      <= 1'b1;
      step_pend_q      <= 1'b0;
      mstatus_mie_q    <= 1'b0;
      mstatus_mpie_q   <= 1'b0;
      mstatus_mpp_q    <= RV_PRIV_M;
      mstatus_fs_q     <= 2'b00;
      mstatush_mpelp_q <= 1'b0;
      menvcfg_lpe_q    <= 1'b0;
      menvcfg_sse_q    <= 1'b0;
      mseccfg_mlpe_q   <= 1'b0;
      wg_mwid_q           <= 1'b0;
      wg_mwid_lock_q      <= 1'b0;
      wg_mlwid_q          <= 1'b0;
      wg_mlwidlist_q      <= 2'b11;
      wg_mlwidlist_lock_q <= 1'b0;
      mie_q            <= 32'h0000_0000;
      mtvec_q          <= 32'h0000_0000;
      mcounteren_q     <= 3'b000;
      mtvt_q           <= 32'h0000_0000;
      mscratch_q       <= 32'h0000_0000;
      mepc_q           <= 31'd0;
      mcause_q         <= 32'h0000_0000;
      mtval_q          <= 32'h0000_0000;
      mintthresh_q     <= 8'd0;
      mintstatus_mil_q <= 8'd0;
      mcycle_q         <= 64'd0;
      minstret_q       <= 64'd0;
      dcsr_ebreakm_q   <= 1'b0;
      dcsr_ebreaku_q   <= 1'b0;
      dcsr_stepie_q    <= 1'b0;
      dcsr_stopcount_q <= 1'b0;
      dcsr_cause_q     <= 3'd0;
      dcsr_step_q      <= 1'b0;
      dcsr_prv_q       <= RV_PRIV_M;
      dpc_q            <= RESET_PC[31:1];
      dscratch0_q      <= 32'h0000_0000;
      dscratch1_q      <= 32'h0000_0000;
      last_next_pc_q   <= RESET_PC;
      vec_addr_q       <= 32'h0000_0000;
      vec_launched_q   <= 1'b0;
      zcmp_phase_q     <= ZCMP_PH_MV2;
      zcmp_rem_q       <= 4'd0;
      rvfi_intr_pend_q <= 1'b0;
    end else begin
      if (boot_pc_init_q) begin
        boot_pc_init_q <= 1'b0;
        last_next_pc_q <= init_pc_i;
        dpc_q          <= init_pc_i[31:1];
      end

      // Cycle counter (optionally stopped in Debug Mode)
      if (!(debug_mode_q && dcsr_stopcount_q)) begin
        mcycle_q <= mcycle_q + 64'd1;
      end

      // Mark mstatus.FS Dirty on FP state modification when FS != Off
      if (FPU_EN && fp_dirty_i && (mstatus_fs_q != 2'b00)) begin
        mstatus_fs_q <= 2'b11;
      end

      // Hamming-(8,4) FSM fault detection
      if (FI_HARDEN_EN && state_illegal) begin
        fi_fsm_err_q <= 1'b1;
        state_q      <= ST_RUN;
        wait_kind_q  <= WAIT_NONE;
      end else begin
        // Normal FSM transitions
        case (state_q)
          ST_RUN: begin
            if (halt_take_run) begin
              state_q      <= ST_DEBUG;
              debug_mode_q <= 1'b1;
              dpc_q        <= ex_valid_i ? ex_pc_i[31:1] : last_next_pc_q[31:1];
              dcsr_prv_q   <= priv_q;
              dcsr_cause_q <= 3'd3;
              priv_q       <= RV_PRIV_M;
              step_pend_q  <= 1'b0;
            end else if (irq_take_run) begin
              mepc_q           <= ex_valid_i ? ex_pc_i[31:1] : last_next_pc_q[31:1];
              mstatus_mpie_q   <= mstatus_mie_q;
              mstatus_mie_q    <= 1'b0;
              mstatus_mpp_q    <= priv_q;
              if (CFI_EN) begin
                mstatush_mpelp_q <= cfi_mpelp_save_i;
              end
              priv_q           <= RV_PRIV_M;
              mtval_q          <= 32'h0000_0000;
              rvfi_intr_pend_q <= 1'b1;

              if (RV_IRQ_CTRL == RV_IRQ_CLIC) begin
                mcause_q <= {
                  1'b1,
                  1'b0,
                  priv_q,
                  mstatus_mie_q,
                  3'b000,
                  mintstatus_mil_q,
                  4'b0000,
                  irq_take_id
                };
                mintstatus_mil_q <= clic_irq_i.level;
                if (clic_irq_i.shv) begin
                  vec_addr_q     <= {mtvt_q[31:6], 6'b00_0000} + {18'd0, irq_take_id, 2'b00};
                  vec_launched_q <= 1'b0;
                  state_q        <= ST_VEC_FETCH;
                end else begin
                  last_next_pc_q <= irq_target_pc;
                end
              end else begin
                mcause_q       <= {1'b1, 19'd0, irq_take_id};
                last_next_pc_q <= irq_target_pc;
              end
            end else if (run_active) begin
              if (enter_dbg_insn) begin
                state_q      <= ST_DEBUG;
                debug_mode_q <= 1'b1;
                dpc_q        <= enter_dbg_pc[31:1];
                dcsr_prv_q   <= priv_q;
                dcsr_cause_q <= enter_dbg_cause;
                priv_q       <= RV_PRIV_M;
                step_pend_q  <= 1'b0;
              end else if (sync_trap) begin
                mepc_q           <= ex_pc_i[31:1];
                mstatus_mpie_q   <= mstatus_mie_q;
                mstatus_mie_q    <= 1'b0;
                mstatus_mpp_q    <= priv_q;
                if (CFI_EN) begin
                  mstatush_mpelp_q <= cfi_mpelp_save_i;
                end
                priv_q           <= RV_PRIV_M;
                mtval_q          <= sync_trap_tval;
                last_next_pc_q   <= trap_vec_pc;
                rvfi_intr_pend_q <= 1'b0;
                if (RV_IRQ_CTRL == RV_IRQ_CLIC) begin
                  mcause_q <= {
                    1'b0,
                    1'b0,
                    priv_q,
                    mstatus_mie_q,
                    3'b000,
                    mintstatus_mil_q,
                    sync_trap_cause[15:0]
                  };
                end else begin
                  mcause_q <= {1'b0, sync_trap_cause};
                end
                if (step_pend_q && DBG_EN && (!debug_mode_q)) begin
                  state_q      <= ST_DEBUG;
                  debug_mode_q <= 1'b1;
                  dpc_q        <= trap_vec_pc[31:1];
                  dcsr_prv_q   <= RV_PRIV_M;
                  dcsr_cause_q <= 3'd4;
                  step_pend_q  <= 1'b0;
                end
              end else if (retire_1cyc) begin
                if (!debug_mode_q) begin
                  minstret_q <= minstret_q + 64'd1;
                end
                rvfi_intr_pend_q <= 1'b0;
                last_next_pc_q   <= next_exec_pc;

                if (is_mret_ok) begin
                  mstatus_mie_q    <= mstatus_mpie_q;
                  mstatus_mpie_q   <= 1'b1;
                  priv_q           <= USER_MODE_EN ? mstatus_mpp_q : RV_PRIV_M;
                  mstatus_mpp_q    <= USER_MODE_EN ? RV_PRIV_U : RV_PRIV_M;
                  mstatush_mpelp_q <= 1'b0;
                  if (RV_IRQ_CTRL == RV_IRQ_CLIC) begin
                    mintstatus_mil_q <= mcause_q[23:16];
                  end
                end else if (is_dret_ok) begin
                  debug_mode_q <= 1'b0;
                  priv_q       <= USER_MODE_EN ? dcsr_prv_q : RV_PRIV_M;
                  step_pend_q  <= dcsr_step_q;
                end else if (is_wfi_ok && (!debug_mode_q) && (!irq_wake) && (!step_pend_q)) begin
                  state_q <= ST_SLEEP;
                end else if (step_pend_q && DBG_EN && (!debug_mode_q)) begin
                  state_q      <= ST_DEBUG;
                  debug_mode_q <= 1'b1;
                  dpc_q        <= next_exec_pc[31:1];
                  dcsr_prv_q   <= priv_q;
                  dcsr_cause_q <= 3'd4;
                  step_pend_q  <= 1'b0;
                end
              end else if (launch_mul && (!mul_done_i)) begin
                state_q        <= ST_WAIT_OP;
                wait_kind_q    <= WAIT_MUL;
                last_next_pc_q <= next_seq_pc;
              end else if (launch_div) begin
                state_q        <= ST_WAIT_OP;
                wait_kind_q    <= WAIT_DIV;
                last_next_pc_q <= next_seq_pc;
              end else if (launch_fp && (!fp_done_i)) begin
                state_q        <= ST_WAIT_OP;
                wait_kind_q    <= WAIT_FPU;
                last_next_pc_q <= next_seq_pc;
              end else if (launch_zcmp) begin
                state_q        <= ST_ZCMP;
                last_next_pc_q <= next_seq_pc;
                if (is_zcmp_mv) begin
                  zcmp_phase_q <= ZCMP_PH_MV2;
                end else begin
                  zcmp_phase_q <= ZCMP_PH_MEM_WAIT;
                  zcmp_rem_q   <= zcmp_nregs_w - 4'd1;
                end
              end else if (launch_lsu) begin
                state_q        <= ST_WAIT_OP;
                wait_kind_q    <= WAIT_LSU;
                last_next_pc_q <= next_seq_pc;
              end
            end
          end

          ST_ZCMP: begin
            case (zcmp_phase_q)
              ZCMP_PH_MV2: begin
                state_q          <= ST_RUN;
                rvfi_intr_pend_q <= 1'b0;
                if (!debug_mode_q) begin
                  minstret_q <= minstret_q + 64'd1;
                end
                if (step_pend_q && DBG_EN && (!debug_mode_q)) begin
                  state_q      <= ST_DEBUG;
                  debug_mode_q <= 1'b1;
                  dpc_q        <= last_next_pc_q[31:1];
                  dcsr_prv_q   <= priv_q;
                  dcsr_cause_q <= 3'd4;
                  step_pend_q  <= 1'b0;
                end
              end
              ZCMP_PH_MEM_ISSUE: begin
                zcmp_phase_q <= ZCMP_PH_MEM_WAIT;
              end
              ZCMP_PH_MEM_WAIT: begin
                if (lsu_fault_i) begin
                  state_q          <= ST_RUN;
                  mepc_q           <= op_pc_q[31:1];
                  mstatus_mpie_q   <= mstatus_mie_q;
                  mstatus_mie_q    <= 1'b0;
                  mstatus_mpp_q    <= priv_q;
                  if (CFI_EN) begin
                    mstatush_mpelp_q <= cfi_mpelp_save_i;
                  end
                  priv_q           <= RV_PRIV_M;
                  mtval_q          <= lsu_fault_addr_i;
                  last_next_pc_q   <= trap_vec_pc;
                  rvfi_intr_pend_q <= 1'b0;
                  if (RV_IRQ_CTRL == RV_IRQ_CLIC) begin
                    mcause_q <= {
                      1'b0,
                      1'b0,
                      priv_q,
                      mstatus_mie_q,
                      3'b000,
                      mintstatus_mil_q,
                      lsu_fault_cause_i[15:0]
                    };
                  end else begin
                    mcause_q <= {1'b0, lsu_fault_cause_i};
                  end
                  if (step_pend_q && DBG_EN && (!debug_mode_q)) begin
                    state_q      <= ST_DEBUG;
                    debug_mode_q <= 1'b1;
                    dpc_q        <= trap_vec_pc[31:1];
                    dcsr_prv_q   <= RV_PRIV_M;
                    dcsr_cause_q <= 3'd4;
                    step_pend_q  <= 1'b0;
                  end
                end else if (lsu_done_i) begin
                  if (zcmp_rem_q == 4'd0) begin
                    zcmp_phase_q <= ZCMP_PH_SP_WB;
                  end else begin
                    zcmp_rem_q   <= zcmp_rem_q - 4'd1;
                    zcmp_phase_q <= ZCMP_PH_MEM_ISSUE;
                  end
                end
              end
              ZCMP_PH_SP_WB: begin
                if (op_zcmp_op_q == RV_ZCMP_POPRETZ) begin
                  zcmp_phase_q <= ZCMP_PH_RETZ_A0;
                end else begin
                  state_q          <= ST_RUN;
                  rvfi_intr_pend_q <= 1'b0;
                  if (zcmp_is_ret_q) begin
                    last_next_pc_q <= {zcmp_ra_q[31:1], 1'b0};
                  end
                  if (!debug_mode_q) begin
                    minstret_q <= minstret_q + 64'd1;
                  end
                  if (step_pend_q && DBG_EN && (!debug_mode_q)) begin
                    state_q      <= ST_DEBUG;
                    debug_mode_q <= 1'b1;
                    dpc_q        <= zcmp_is_ret_q ? zcmp_ra_q[31:1] : last_next_pc_q[31:1];
                    dcsr_prv_q   <= priv_q;
                    dcsr_cause_q <= 3'd4;
                    step_pend_q  <= 1'b0;
                  end
                end
              end
              ZCMP_PH_RETZ_A0: begin
                state_q          <= ST_RUN;
                last_next_pc_q   <= {zcmp_ra_q[31:1], 1'b0};
                rvfi_intr_pend_q <= 1'b0;
                if (!debug_mode_q) begin
                  minstret_q <= minstret_q + 64'd1;
                end
                if (step_pend_q && DBG_EN && (!debug_mode_q)) begin
                  state_q      <= ST_DEBUG;
                  debug_mode_q <= 1'b1;
                  dpc_q        <= zcmp_ra_q[31:1];
                  dcsr_prv_q   <= priv_q;
                  dcsr_cause_q <= 3'd4;
                  step_pend_q  <= 1'b0;
                end
              end
              default: begin
                state_q <= ST_RUN;
              end
            endcase
          end

          ST_WAIT_OP: begin
            if ((wait_kind_q == WAIT_MUL) && mul_done_i) begin
              state_q          <= ST_RUN;
              wait_kind_q      <= WAIT_NONE;
              rvfi_intr_pend_q <= 1'b0;
              if (!debug_mode_q) begin
                minstret_q <= minstret_q + 64'd1;
              end
              if (step_pend_q && DBG_EN && (!debug_mode_q)) begin
                state_q      <= ST_DEBUG;
                debug_mode_q <= 1'b1;
                dpc_q        <= last_next_pc_q[31:1];
                dcsr_prv_q   <= priv_q;
                dcsr_cause_q <= 3'd4;
                step_pend_q  <= 1'b0;
              end
            end else if ((wait_kind_q == WAIT_DIV) && div_done_i) begin
              state_q          <= ST_RUN;
              wait_kind_q      <= WAIT_NONE;
              rvfi_intr_pend_q <= 1'b0;
              if (!debug_mode_q) begin
                minstret_q <= minstret_q + 64'd1;
              end
              if (step_pend_q && DBG_EN && (!debug_mode_q)) begin
                state_q      <= ST_DEBUG;
                debug_mode_q <= 1'b1;
                dpc_q        <= last_next_pc_q[31:1];
                dcsr_prv_q   <= priv_q;
                dcsr_cause_q <= 3'd4;
                step_pend_q  <= 1'b0;
              end
            end else if ((wait_kind_q == WAIT_FPU) && fp_done_i) begin
              state_q          <= ST_RUN;
              wait_kind_q      <= WAIT_NONE;
              rvfi_intr_pend_q <= 1'b0;
              if (!debug_mode_q) begin
                minstret_q <= minstret_q + 64'd1;
              end
              if (step_pend_q && DBG_EN && (!debug_mode_q)) begin
                state_q      <= ST_DEBUG;
                debug_mode_q <= 1'b1;
                dpc_q        <= last_next_pc_q[31:1];
                dcsr_prv_q   <= priv_q;
                dcsr_cause_q <= 3'd4;
                step_pend_q  <= 1'b0;
              end
            end else if (wait_kind_q == WAIT_LSU) begin
              if (lsu_fault_i || ss_pop_fault) begin
                state_q          <= ST_RUN;
                wait_kind_q      <= WAIT_NONE;
                mepc_q           <= op_pc_q[31:1];
                mstatus_mpie_q   <= mstatus_mie_q;
                mstatus_mie_q    <= 1'b0;
                mstatus_mpp_q    <= priv_q;
                if (CFI_EN) begin
                  mstatush_mpelp_q <= cfi_mpelp_save_i;
                end
                priv_q           <= RV_PRIV_M;
                mtval_q          <= ss_pop_fault ? RV_SW_CHECK_SS : lsu_fault_addr_i;
                last_next_pc_q   <= trap_vec_pc;
                rvfi_intr_pend_q <= 1'b0;
                if (RV_IRQ_CTRL == RV_IRQ_CLIC) begin
                  mcause_q <= {
                    1'b0,
                    1'b0,
                    priv_q,
                    mstatus_mie_q,
                    3'b000,
                    mintstatus_mil_q,
                    ss_pop_fault ? RV_CAUSE_SW_CHECK[15:0] : lsu_fault_cause_i[15:0]
                  };
                end else begin
                  mcause_q <= {1'b0, ss_pop_fault ? RV_CAUSE_SW_CHECK : lsu_fault_cause_i};
                end
                if (step_pend_q && DBG_EN && (!debug_mode_q)) begin
                  state_q      <= ST_DEBUG;
                  debug_mode_q <= 1'b1;
                  dpc_q        <= trap_vec_pc[31:1];
                  dcsr_prv_q   <= RV_PRIV_M;
                  dcsr_cause_q <= 3'd4;
                  step_pend_q  <= 1'b0;
                end
              end else if (lsu_done_i) begin
                state_q          <= ST_RUN;
                wait_kind_q      <= WAIT_NONE;
                rvfi_intr_pend_q <= 1'b0;
                if (!debug_mode_q) begin
                  minstret_q <= minstret_q + 64'd1;
                end
                if (step_pend_q && DBG_EN && (!debug_mode_q)) begin
                  state_q      <= ST_DEBUG;
                  debug_mode_q <= 1'b1;
                  dpc_q        <= last_next_pc_q[31:1];
                  dcsr_prv_q   <= priv_q;
                  dcsr_cause_q <= 3'd4;
                  step_pend_q  <= 1'b0;
                end
              end
            end
          end

          ST_SLEEP: begin
            if (halt_take_sleep) begin
              state_q      <= ST_DEBUG;
              debug_mode_q <= 1'b1;
              dpc_q        <= last_next_pc_q[31:1];
              dcsr_prv_q   <= priv_q;
              dcsr_cause_q <= 3'd3;
              priv_q       <= RV_PRIV_M;
              step_pend_q  <= 1'b0;
            end else if (irq_wake) begin
              state_q <= ST_RUN;
            end
          end

          ST_DEBUG: begin
            if (dm_resume_fire) begin
              state_q        <= ST_RUN;
              debug_mode_q   <= 1'b0;
              priv_q         <= USER_MODE_EN ? dcsr_prv_q : RV_PRIV_M;
              step_pend_q    <= dcsr_step_q;
              last_next_pc_q <= {dpc_q, 1'b0};
            end
          end

          ST_VEC_FETCH: begin
            vec_launched_q <= 1'b1;
            if (lsu_done_i) begin
              state_q        <= ST_RUN;
              vec_launched_q <= 1'b0;
              last_next_pc_q <= {lsu_wb_data_i[31:1], 1'b0};
            end else if (lsu_fault_i) begin
              state_q        <= ST_RUN;
              vec_launched_q <= 1'b0;
              last_next_pc_q <= mtvec_clic_base;
            end
          end

          default: begin
            state_q     <= ST_RUN;
            wait_kind_q <= WAIT_NONE;
          end
        endcase

        // Explicit CSR writes (commit after instruction or Debug Module write)
        if (csr_wr_commit || csr_dm_wr_commit) begin
          case (csr_eff_addr)
            CSR_MSTATUS: begin
              mstatus_mie_q  <= csr_wdata_calc[3];
              mstatus_mpie_q <= csr_wdata_calc[7];
              if (FPU_EN) begin
                mstatus_fs_q <= csr_wdata_calc[14:13];
              end else begin
                mstatus_fs_q <= 2'b00;
              end
              if (USER_MODE_EN) begin
                if ((csr_wdata_calc[12:11] == 2'b00) || (csr_wdata_calc[12:11] == 2'b11)) begin
                  mstatus_mpp_q <= rv_priv_e'(csr_wdata_calc[12:11]);
                end
              end else begin
                mstatus_mpp_q <= RV_PRIV_M;
              end
            end
            CSR_MSTATUSH: begin
              if (CFI_EN) begin
                mstatush_mpelp_q <= csr_wdata_calc[9];
              end
            end
            CSR_MENVCFG: begin
              if (CFI_EN) begin
                menvcfg_lpe_q <= csr_wdata_calc[2];
                menvcfg_sse_q <= csr_wdata_calc[3];
              end
            end
            CSR_MSECCFG: begin
              if (CFI_EN) begin
                mseccfg_mlpe_q <= csr_wdata_calc[10];
              end
            end
            CSR_MIE:          mie_q            <= csr_wdata_calc & 32'h0000_0888;
            CSR_MTVEC:        mtvec_q          <= {csr_wdata_calc[31:2], csr_wdata_calc[1:0]};
            CSR_MCOUNTEREN:   mcounteren_q     <= csr_wdata_calc[2:0];
            CSR_MTVT:         mtvt_q           <= {csr_wdata_calc[31:6], 6'b00_0000};
            CSR_MSCRATCH:     mscratch_q       <= csr_wdata_calc;
            CSR_MEPC:         mepc_q           <= csr_wdata_calc[31:1];
            CSR_MCAUSE:       mcause_q         <= csr_wdata_calc;
            CSR_MTVAL:        mtval_q          <= csr_wdata_calc;
            CSR_MINTTHRESH:   mintthresh_q     <= csr_wdata_calc[7:0];
            CSR_MLWID: begin
              if (WG_EN) begin
                if ((csr_wdata_calc[31:1] == 31'd0) && wg_mlwidlist_q[csr_wdata_calc[0]]) begin
                  wg_mlwid_q <= csr_wdata_calc[0];
                end else if (!wg_mlwidlist_q[wg_mlwid_q]) begin
                  wg_mlwid_q <= wg_mlwidlist_q[0] ? 1'b0 : 1'b1;
                end
              end
            end
            CSR_MWID: begin
              if (WG_EN && (!wg_mwid_lock_q)) begin
                if (csr_wdata_calc[30:1] == 30'd0) begin
                  wg_mwid_q <= csr_wdata_calc[0];
                end
                wg_mwid_lock_q <= wg_mwid_lock_q | csr_wdata_calc[31];
              end
            end
            CSR_MLWIDLIST: begin
              if (WG_EN && (!wg_mlwidlist_lock_q)) begin
                if (csr_wdata_calc[1:0] != 2'b00) begin
                  wg_mlwidlist_q <= csr_wdata_calc[1:0];
                  if (!(wg_mlwid_q ? csr_wdata_calc[1] : csr_wdata_calc[0])) begin
                    wg_mlwid_q <= csr_wdata_calc[0] ? 1'b0 : 1'b1;
                  end
                end
                wg_mlwidlist_lock_q <= wg_mlwidlist_lock_q | csr_wdata_calc[31];
              end
            end
            CSR_MCYCLE:       mcycle_q[31:0]   <= csr_wdata_calc;
            CSR_MCYCLEH:      mcycle_q[63:32]  <= csr_wdata_calc;
            CSR_MINSTRET:     minstret_q[31:0] <= csr_wdata_calc;
            CSR_MINSTRETH:    minstret_q[63:32] <= csr_wdata_calc;
            CSR_DCSR: begin
              if (DBG_EN && (debug_mode_q || csr_eff_is_dm)) begin
                dcsr_ebreakm_q   <= csr_wdata_calc[15];
                dcsr_ebreaku_q   <= USER_MODE_EN ? csr_wdata_calc[12] : 1'b0;
                dcsr_stepie_q    <= csr_wdata_calc[11];
                dcsr_stopcount_q <= csr_wdata_calc[10];
                dcsr_step_q      <= csr_wdata_calc[2];
                if (USER_MODE_EN) begin
                  if ((csr_wdata_calc[1:0] == 2'b00) || (csr_wdata_calc[1:0] == 2'b11)) begin
                    dcsr_prv_q <= rv_priv_e'(csr_wdata_calc[1:0]);
                  end
                end else begin
                  dcsr_prv_q <= RV_PRIV_M;
                end
              end
            end
            CSR_DPC: begin
              if (DBG_EN && (debug_mode_q || csr_eff_is_dm)) begin
                dpc_q <= csr_wdata_calc[31:1];
              end
            end
            CSR_DSCRATCH0: begin
              if (DBG_EN && (debug_mode_q || csr_eff_is_dm)) begin
                dscratch0_q <= csr_wdata_calc;
              end
            end
            CSR_DSCRATCH1: begin
              if (DBG_EN && (debug_mode_q || csr_eff_is_dm)) begin
                dscratch1_q <= csr_wdata_calc;
              end
            end
            default: begin
              // Read-only or externally handled CSR
            end
          endcase
        end
      end
    end
  end

  // Unreset metadata registers latched on multi-cycle launch
  always_ff @(posedge clk) begin
    if (launch_mul || launch_div || launch_lsu || launch_fp || launch_zcmp) begin
      op_pc_q       <= ex_pc_i;
      op_insn_q     <= ex_insn_i;
      op_len_q      <= ex_len_i;
      op_rs1_q      <= rs1_addr_i;
      op_rs2_q      <= rs2_addr_i;
      op_rs1_data_q <= rs1_data_i;
      op_rs2_data_q <= rs2_data_i;
      op_rd_q       <= rd_addr_i;
      op_rd_wen_q   <= rd_wen_i;
      op_is_lsu_q   <= launch_lsu || launch_zcmp_mem;
      op_cfi_op_q   <= cfi_op_i;
      op_zcmp_op_q  <= zcmp_op_i;
      op_priv_q     <= priv_q;
    end
    if (launch_zcmp) begin
      if (is_zcmp_mv) begin
        zcmp_mv_val_q <= rs2_data_i;
        zcmp_mv_rd_q  <= (zcmp_op_i == RV_ZCMP_MVSA01) ? zcmp_sreg_map(zcmp_r2s_i) : 5'd11;
      end else begin
        zcmp_sp_new_q <= is_zcmp_push ? (rs1_data_i - zcmp_adj_w) : (rs1_data_i + zcmp_adj_w);
        zcmp_addr_q   <= zcmp_launch_addr_w - 32'd4;
      end
    end else if (zcmp_in_mem_issue) begin
      zcmp_addr_q <= zcmp_addr_q - 32'd4;
    end
    if (ZCMP_EN && zcmp_in_mem_wait && (!zcmp_is_push_q) && lsu_done_i &&
        (zcmp_rem_q == 4'd0)) begin
      zcmp_ra_q <= lsu_wb_data_i;
    end
  end

  assign cur_priv_o       = priv_q;
  assign debug_mode_o     = debug_mode_q;
  assign cur_wid_o        = WG_EN ?
                            (debug_mode_q ? 1'b0 :
                             ((priv_q == RV_PRIV_M) ? wg_mwid_q : wg_mlwid_q)) :
                            1'b0;
  assign mintstatus_mil_o = mintstatus_mil_q;
  assign mintthresh_o     = mintthresh_q;
  assign sleeping_o       = (state_q == ST_SLEEP);
  assign lockup_o         = 1'b0;
  assign fi_fsm_err_o     = FI_HARDEN_EN ? (fi_fsm_err_q || state_illegal) : 1'b0;

  // -------------------------------------------------------------------------
  // Simulation-Only RVFI Output
  // -------------------------------------------------------------------------
`ifndef SYNTHESIS
`ifdef RVFI
  logic [63:0] rvfi_order_q;
  always_ff @(posedge clk) begin
    if (rst) begin
      rvfi_order_q <= 64'd0;
    end else if (rvfi_o.valid) begin
      rvfi_order_q <= rvfi_order_q + 64'd1;
    end
  end

  always_comb begin
    rvfi_o       = rv_isa_pkg::RVFI_IDLE;
    rvfi_o.order = rvfi_order_q;
    rvfi_o.ixl   = 2'b01;

    if (run_active && (sync_trap || enter_dbg_insn || retire_1cyc)) begin
      rvfi_o.valid     = 1'b1;
      rvfi_o.insn      = ex_is_rvc_i ? {16'h0000, ex_insn_i[15:0]} : ex_insn_i;
      rvfi_o.trap      = sync_trap;
      rvfi_o.halt      = enter_dbg_insn;
      rvfi_o.intr      = rvfi_intr_pend_q;
      rvfi_o.mode      = priv_q;
      rvfi_o.rs1_addr  = rs1_addr_i;
      rvfi_o.rs2_addr  = rs2_addr_i;
      rvfi_o.rs1_rdata = rs1_data_i;
      rvfi_o.rs2_rdata = rs2_data_i;
      rvfi_o.rd_addr   = rf_we_o ? rf_waddr_o : 5'd0;
      rvfi_o.rd_wdata  = rf_we_o ? rf_wdata_o : 32'd0;
      rvfi_o.pc_rdata  = ex_pc_i;
      rvfi_o.pc_wdata  = sync_trap ? trap_vec_pc :
                         (enter_dbg_insn ? enter_dbg_pc : next_exec_pc);
    end else if (ZCMP_EN && (zcmp_retire_pulse || zcmp_fault_pulse)) begin
      rvfi_o.valid     = 1'b1;
      rvfi_o.insn      = {16'h0000, op_insn_q[15:0]};
      rvfi_o.trap      = zcmp_fault_pulse;
      rvfi_o.intr      = rvfi_intr_pend_q;
      rvfi_o.mode      = op_priv_q;
      rvfi_o.rs1_addr  = op_rs1_q;
      rvfi_o.rs2_addr  = op_rs2_q;
      rvfi_o.rs1_rdata = op_rs1_data_q;
      rvfi_o.rs2_rdata = op_rs2_data_q;
      rvfi_o.rd_addr   = rf_we_o ? rf_waddr_o : 5'd0;
      rvfi_o.rd_wdata  = rf_we_o ? rf_wdata_o : 32'd0;
      rvfi_o.pc_rdata  = op_pc_q;
      rvfi_o.pc_wdata  = zcmp_fault_pulse ? trap_vec_pc :
                         (zcmp_is_ret_q ? {zcmp_ra_q[31:1], 1'b0} : last_next_pc_q);
    end else if ((state_q == ST_WAIT_OP) &&
                 (((wait_kind_q == WAIT_MUL) && mul_done_i) ||
                  ((wait_kind_q == WAIT_DIV) && div_done_i) ||
                  ((wait_kind_q == WAIT_FPU) && fp_done_i) ||
                  ((wait_kind_q == WAIT_LSU) && (lsu_done_i || lsu_fault_i)))) begin
      rvfi_o.valid     = 1'b1;
      rvfi_o.insn      = op_insn_q;
      rvfi_o.trap      = (wait_kind_q == WAIT_LSU) && (lsu_fault_i || ss_pop_fault);
      rvfi_o.intr      = rvfi_intr_pend_q;
      rvfi_o.mode      = op_priv_q;
      rvfi_o.rs1_addr  = op_rs1_q;
      rvfi_o.rs2_addr  = op_rs2_q;
      rvfi_o.rs1_rdata = op_rs1_data_q;
      rvfi_o.rs2_rdata = op_rs2_data_q;
      rvfi_o.rd_addr   = rf_we_o ? rf_waddr_o : 5'd0;
      rvfi_o.rd_wdata  = rf_we_o ? rf_wdata_o : 32'd0;
      rvfi_o.pc_rdata  = op_pc_q;
      rvfi_o.pc_wdata  = ((wait_kind_q == WAIT_LSU) && (lsu_fault_i || ss_pop_fault)) ?
                         trap_vec_pc : last_next_pc_q;
      if (op_is_lsu_q) begin
        rvfi_o.mem_addr  = lsu_rvfi_mem_addr_i;
        rvfi_o.mem_rmask = lsu_rvfi_mem_rmask_i;
        rvfi_o.mem_wmask = lsu_rvfi_mem_wmask_i;
        rvfi_o.mem_rdata = lsu_rvfi_mem_rdata_i;
        rvfi_o.mem_wdata = lsu_rvfi_mem_wdata_i;
      end
    end
  end
`endif
`endif

  logic _unused_ex_ctrl;
  assign _unused_ex_ctrl = &{
    1'b0, clic_irq_i.priv, dm_req_i.hart_reset, last_next_pc_q[0],
    op_pc_q[0], op_insn_q, enter_dbg_pc[0],
    op_len_q, op_rs1_q, op_rs2_q, op_rs1_data_q,
    op_rs2_data_q, op_is_lsu_q, op_cfi_op_q, op_priv_q, rvfi_intr_pend_q,
    lsu_rvfi_mem_addr_i, lsu_rvfi_mem_rmask_i, lsu_rvfi_mem_wmask_i,
    lsu_rvfi_mem_rdata_i, lsu_rvfi_mem_wdata_i, mul_busy_i, div_busy_i,
    fp_busy_i, lsu_busy_i, fcsr_i[31:8], zcmp_ra_q[0],
    zcmp_rlist_i, zcmp_spimm_i, zcmp_r1s_i, zcmp_r2s_i, is_zcmp_ret_any,
    bm_op_i, bm_res_i
  };

endmodule
