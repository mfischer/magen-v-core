// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Dual-Core Lockstep (DCLS) wrapper for magen_v_core_wrap with configurable
// temporal skew (default +2 cycles).
//
// Modes:
//   - FI_HARDEN_EN = 0: Single u_core_primary pass-through.
//   - FI_HARDEN_EN = 1: Primary (0-cycle) + Shadow (+EFF_SKEW cycles)
//     comparing bus, interrupt ack, debug, and status outputs.
//
// SV-2012 subset rules:
//   - Active-high synchronous reset (rst) on control/sticky error FFs only.
//   - Preservation attributes on primary/shadow instances and skew FFs.
//   - No wildcard imports, no wire, no '{...}, no parameter string, no / or %.

module magen_v_dcls_wrap #(
  parameter int          CORE_PROFILE     = magen_v_top_pkg::PROFILE_FULL,
  parameter int          RV_IRQ_CTRL      = magen_v_top_pkg::RV_IRQ_CLIC,
  parameter bit          PMP_EN           = 1'b1,
  parameter int unsigned PMP_REGIONS      = 8,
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
  parameter int unsigned TRIG_COMPS        = 4,
  parameter bit          FI_HARDEN_EN     = 1'b0,
  parameter bit          ECC_EN           = 1'b0,
  parameter int unsigned DCLS_SKEW_CYCLES = 2,
  parameter logic [31:0] RESET_PC         = 32'h0000_0000,
  parameter logic [31:0] HART_ID          = 32'h0000_0000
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
`ifdef SIM_FI
  , input  logic                       sim_fi_inj_i
`endif
`endif
);

  import ahb5_pkg::AHB_IDLE;
  import ahb5_pkg::ahb5_is_active;
  import ahb5_pkg::ahb5_m2s_t;
  import ahb5_pkg::ahb5_s2m_t;
  import rv_isa_pkg::rv_clic_irq_t;
  import rv_isa_pkg::rv_dm_core_req_t;
  import rv_isa_pkg::rv_dm_core_resp_t;

  localparam int unsigned EFF_SKEW = (DCLS_SKEW_CYCLES < 1) ? 1 : DCLS_SKEW_CYCLES;

  generate
    if (!FI_HARDEN_EN) begin : gen_no_dcls
      /* verilator lint_off UNUSEDSIGNAL */
      logic primary_lockstep_err_unused;
      /* verilator lint_on UNUSEDSIGNAL */

      (* DONT_TOUCH = "true", KEEP_HIERARCHY = "yes" *)
      magen_v_core_wrap #(
        .CORE_PROFILE (CORE_PROFILE),
        .RV_IRQ_CTRL  (RV_IRQ_CTRL),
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
        .TRIG_COMPS    (TRIG_COMPS),
        .FI_HARDEN_EN (1'b0),
        .ECC_EN       (ECC_EN),
        .RESET_PC     (RESET_PC),
        .HART_ID      (HART_ID)
      ) u_core_primary (
        .clk               (clk),
        .rst               (rst),
        .init_pc_i         (init_pc_i),
        .cahb_m2s_o        (cahb_m2s_o),
        .cahb_s2m_i        (cahb_s2m_i),
        .sahb_m2s_o        (sahb_m2s_o),
        .sahb_s2m_i        (sahb_s2m_i),
        .sw_irq_i          (sw_irq_i),
        .timer_irq_i       (timer_irq_i),
        .ext_irq_i         (ext_irq_i),
        .mtime_i           (mtime_i),
        .clic_irq_i        (clic_irq_i),
        .clic_ack_o        (clic_ack_o),
        .clic_ack_id_o     (clic_ack_id_o),
        .mintstatus_mil_o  (mintstatus_mil_o),
        .mintthresh_o      (mintthresh_o),
        .dm_req_i          (dm_req_i),
        .dm_resp_o         (dm_resp_o),
        .sleeping_o        (sleeping_o),
        .lockup_o          (lockup_o),
        .fi_lockstep_err_o (primary_lockstep_err_unused),
        .fi_ecc_sbe_o      (fi_ecc_sbe_o),
        .fi_ecc_dbe_o      (fi_ecc_dbe_o),
        .fi_fsm_err_o      (fi_fsm_err_o),
        .fi_fault_o        (fi_fault_o)
`ifndef SYNTHESIS
`ifdef RVFI
        , .rvfi_o          (rvfi_o)
`endif
`endif
      );

      assign fi_lockstep_err_o = 1'b0;

`ifndef SYNTHESIS
`ifdef SIM_FI
      /* verilator lint_off UNUSEDSIGNAL */
      logic _unused_sim_fi;
      assign _unused_sim_fi = sim_fi_inj_i;
      /* verilator lint_on UNUSEDSIGNAL */
`endif
`endif

    end else begin : gen_dcls
      // Primary core outputs
      ahb5_m2s_t         p_cahb_m2s, p_sahb_m2s;
      logic              p_clic_ack;
      logic [11:0]       p_clic_ack_id;
      logic [7:0]        p_mintstatus_mil, p_mintthresh;
      rv_dm_core_resp_t  p_dm_resp;
      logic              p_sleep, p_lockup;
      /* verilator lint_off UNUSEDSIGNAL */
      logic              p_lockstep_err_unused;
      /* verilator lint_on UNUSEDSIGNAL */
      logic              p_sbe, p_dbe, p_fsm_err, p_fi_fault;

      // Shadow core outputs
      ahb5_m2s_t         s_cahb_m2s, s_sahb_m2s;
      logic              s_clic_ack;
      logic [11:0]       s_clic_ack_id;
      logic [7:0]        s_mintstatus_mil, s_mintthresh;
      rv_dm_core_resp_t  s_dm_resp;
      logic              s_sleep, s_lockup;
      /* verilator lint_off UNUSEDSIGNAL */
      logic              s_lockstep_err_unused;
      /* verilator lint_on UNUSEDSIGNAL */
      logic              s_sbe, s_dbe, s_fsm_err, s_fi_fault;
`ifndef SYNTHESIS
`ifdef RVFI
      /* verilator lint_off UNUSEDSIGNAL */
      rv_isa_pkg::rvfi_t s_rvfi_unused;
      /* verilator lint_on UNUSEDSIGNAL */
`endif
`endif

      // Input delay pipelines to shadow core (EFF_SKEW cycles)
      (* DONT_TOUCH = "true" *) logic [EFF_SKEW-1:0] in_rst_sh;
      (* DONT_TOUCH = "true" *) logic [31:0]         in_init_pc_sh  [0:EFF_SKEW-1];
      (* DONT_TOUCH = "true" *) ahb5_s2m_t           in_cahb_sh     [0:EFF_SKEW-1];
      (* DONT_TOUCH = "true" *) ahb5_s2m_t           in_sahb_sh     [0:EFF_SKEW-1];
      (* DONT_TOUCH = "true" *) logic [EFF_SKEW-1:0] in_sw_irq_sh;
      (* DONT_TOUCH = "true" *) logic [EFF_SKEW-1:0] in_tmr_irq_sh;
      (* DONT_TOUCH = "true" *) logic [EFF_SKEW-1:0] in_ext_irq_sh;
      (* DONT_TOUCH = "true" *) logic [63:0]         in_mtime_sh    [0:EFF_SKEW-1];
      (* DONT_TOUCH = "true" *) rv_clic_irq_t        in_clic_irq_sh [0:EFF_SKEW-1];
      (* DONT_TOUCH = "true" *) rv_dm_core_req_t     in_dm_req_sh   [0:EFF_SKEW-1];

      // Primary output delay pipelines (EFF_SKEW cycles)
      (* DONT_TOUCH = "true" *) ahb5_m2s_t           out_cahb_d     [0:EFF_SKEW-1];
      (* DONT_TOUCH = "true" *) ahb5_m2s_t           out_sahb_d     [0:EFF_SKEW-1];
      (* DONT_TOUCH = "true" *) logic [EFF_SKEW-1:0] out_clic_ack_d;
      (* DONT_TOUCH = "true" *) logic [11:0]         out_clic_id_d  [0:EFF_SKEW-1];
      (* DONT_TOUCH = "true" *) logic [7:0]          out_mil_d      [0:EFF_SKEW-1];
      (* DONT_TOUCH = "true" *) logic [7:0]          out_mthresh_d  [0:EFF_SKEW-1];
      (* DONT_TOUCH = "true" *) rv_dm_core_resp_t    out_dm_resp_d  [0:EFF_SKEW-1];
      (* DONT_TOUCH = "true" *) logic [EFF_SKEW-1:0] out_sleep_d;
      (* DONT_TOUCH = "true" *) logic [EFF_SKEW-1:0] out_lockup_d;
      (* DONT_TOUCH = "true" *) logic [EFF_SKEW-1:0] out_fsm_err_d;

      (* DONT_TOUCH = "true" *) logic [EFF_SKEW:0]   cmp_arm_q;
      (* DONT_TOUCH = "true" *) logic                lockstep_err_q;
      logic                                          checker_rst;
      logic                                          cahb_wr_dphase_q;
      logic                                          sahb_wr_dphase_q;
      logic                                          cahb_active;
      logic                                          sahb_active;
      logic                                          cahb_ctrl_mismatch;
      logic                                          cahb_wdata_mismatch;
      logic                                          sahb_ctrl_mismatch;
      logic                                          sahb_wdata_mismatch;
      logic                                          ctrl_mismatch;
      logic                                          cmp_mismatch;

      // Pure FF output keeps the shadow core in reset for EFF_SKEW cycles after
      // rst deasserts, avoiding combinational logic on the shadow reset tree.
      assign checker_rst = in_rst_sh[EFF_SKEW-1];

      always_ff @(posedge clk) begin
        if (rst) begin
          in_rst_sh <= {EFF_SKEW{1'b1}};
          cmp_arm_q <= '0;
        end else begin
          in_rst_sh[0] <= 1'b0;
          cmp_arm_q[0] <= 1'b1;
          for (int k = 1; k < EFF_SKEW; k++) begin
            in_rst_sh[k] <= in_rst_sh[k-1];
          end
          for (int k = 1; k <= EFF_SKEW; k++) begin
            cmp_arm_q[k] <= cmp_arm_q[k-1];
          end
        end

        in_init_pc_sh[0]  <= init_pc_i;
        in_cahb_sh[0]     <= cahb_s2m_i;
        in_sahb_sh[0]     <= sahb_s2m_i;
        in_sw_irq_sh[0]   <= sw_irq_i;
        in_tmr_irq_sh[0]  <= timer_irq_i;
        in_ext_irq_sh[0]  <= ext_irq_i;
        in_mtime_sh[0]    <= mtime_i;
        in_clic_irq_sh[0] <= clic_irq_i;
        in_dm_req_sh[0]   <= dm_req_i;

        out_cahb_d[0]     <= p_cahb_m2s;
        out_sahb_d[0]     <= p_sahb_m2s;
        out_clic_ack_d[0] <= p_clic_ack;
        out_clic_id_d[0]  <= p_clic_ack_id;
        out_mil_d[0]      <= p_mintstatus_mil;
        out_mthresh_d[0]  <= p_mintthresh;
        out_dm_resp_d[0]  <= p_dm_resp;
`ifndef SYNTHESIS
`ifdef SIM_FI
        out_sleep_d[0]    <= p_sleep ^ sim_fi_inj_i;
`else
        out_sleep_d[0]    <= p_sleep;
`endif
`else
        out_sleep_d[0]    <= p_sleep;
`endif
        out_lockup_d[0]   <= p_lockup;
        out_fsm_err_d[0]  <= p_fsm_err;

        for (int k = 1; k < EFF_SKEW; k++) begin
          in_init_pc_sh[k]  <= in_init_pc_sh[k-1];
          in_cahb_sh[k]     <= in_cahb_sh[k-1];
          in_sahb_sh[k]     <= in_sahb_sh[k-1];
          in_sw_irq_sh[k]   <= in_sw_irq_sh[k-1];
          in_tmr_irq_sh[k]  <= in_tmr_irq_sh[k-1];
          in_ext_irq_sh[k]  <= in_ext_irq_sh[k-1];
          in_mtime_sh[k]    <= in_mtime_sh[k-1];
          in_clic_irq_sh[k] <= in_clic_irq_sh[k-1];
          in_dm_req_sh[k]   <= in_dm_req_sh[k-1];

          out_cahb_d[k]     <= out_cahb_d[k-1];
          out_sahb_d[k]     <= out_sahb_d[k-1];
          out_clic_ack_d[k] <= out_clic_ack_d[k-1];
          out_clic_id_d[k]  <= out_clic_id_d[k-1];
          out_mil_d[k]      <= out_mil_d[k-1];
          out_mthresh_d[k]  <= out_mthresh_d[k-1];
          out_dm_resp_d[k]  <= out_dm_resp_d[k-1];
          out_sleep_d[k]    <= out_sleep_d[k-1];
          out_lockup_d[k]   <= out_lockup_d[k-1];
          out_fsm_err_d[k]  <= out_fsm_err_d[k-1];
        end
      end

      (* DONT_TOUCH = "true", KEEP_HIERARCHY = "yes" *)
      magen_v_core_wrap #(
        .CORE_PROFILE (CORE_PROFILE),
        .RV_IRQ_CTRL  (RV_IRQ_CTRL),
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
        .TRIG_COMPS    (TRIG_COMPS),
        .FI_HARDEN_EN (1'b1),
        .ECC_EN       (ECC_EN),
        .RESET_PC     (RESET_PC),
        .HART_ID      (HART_ID)
      ) u_core_primary (
        .clk               (clk),
        .rst               (rst),
        .init_pc_i         (init_pc_i),
        .cahb_m2s_o        (p_cahb_m2s),
        .cahb_s2m_i        (cahb_s2m_i),
        .sahb_m2s_o        (p_sahb_m2s),
        .sahb_s2m_i        (sahb_s2m_i),
        .sw_irq_i          (sw_irq_i),
        .timer_irq_i       (timer_irq_i),
        .ext_irq_i         (ext_irq_i),
        .mtime_i           (mtime_i),
        .clic_irq_i        (clic_irq_i),
        .clic_ack_o        (p_clic_ack),
        .clic_ack_id_o     (p_clic_ack_id),
        .mintstatus_mil_o  (p_mintstatus_mil),
        .mintthresh_o      (p_mintthresh),
        .dm_req_i          (dm_req_i),
        .dm_resp_o         (p_dm_resp),
        .sleeping_o        (p_sleep),
        .lockup_o          (p_lockup),
        .fi_lockstep_err_o (p_lockstep_err_unused),
        .fi_ecc_sbe_o      (p_sbe),
        .fi_ecc_dbe_o      (p_dbe),
        .fi_fsm_err_o      (p_fsm_err),
        .fi_fault_o        (p_fi_fault)
`ifndef SYNTHESIS
`ifdef RVFI
        , .rvfi_o          (rvfi_o)
`endif
`endif
      );

      (* DONT_TOUCH = "true", KEEP_HIERARCHY = "yes" *)
      magen_v_core_wrap #(
        .CORE_PROFILE (CORE_PROFILE),
        .RV_IRQ_CTRL  (RV_IRQ_CTRL),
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
        .TRIG_COMPS    (TRIG_COMPS),
        .FI_HARDEN_EN (1'b1),
        .ECC_EN       (ECC_EN),
        .RESET_PC     (RESET_PC),
        .HART_ID      (HART_ID)
      ) u_core_shadow (
        .clk               (clk),
        .rst               (checker_rst),
        .init_pc_i         (in_init_pc_sh[EFF_SKEW-1]),
        .cahb_m2s_o        (s_cahb_m2s),
        .cahb_s2m_i        (in_cahb_sh[EFF_SKEW-1]),
        .sahb_m2s_o        (s_sahb_m2s),
        .sahb_s2m_i        (in_sahb_sh[EFF_SKEW-1]),
        .sw_irq_i          (in_sw_irq_sh[EFF_SKEW-1]),
        .timer_irq_i       (in_tmr_irq_sh[EFF_SKEW-1]),
        .ext_irq_i         (in_ext_irq_sh[EFF_SKEW-1]),
        .mtime_i           (in_mtime_sh[EFF_SKEW-1]),
        .clic_irq_i        (in_clic_irq_sh[EFF_SKEW-1]),
        .clic_ack_o        (s_clic_ack),
        .clic_ack_id_o     (s_clic_ack_id),
        .mintstatus_mil_o  (s_mintstatus_mil),
        .mintthresh_o      (s_mintthresh),
        .dm_req_i          (in_dm_req_sh[EFF_SKEW-1]),
        .dm_resp_o         (s_dm_resp),
        .sleeping_o        (s_sleep),
        .lockup_o          (s_lockup),
        .fi_lockstep_err_o (s_lockstep_err_unused),
        .fi_ecc_sbe_o      (s_sbe),
        .fi_ecc_dbe_o      (s_dbe),
        .fi_fsm_err_o      (s_fsm_err),
        .fi_fault_o        (s_fi_fault)
`ifndef SYNTHESIS
`ifdef RVFI
        , .rvfi_o          (s_rvfi_unused)
`endif
`endif
      );

      // Write data stage trackers in shadow time-base
      always_ff @(posedge clk) begin
        if (checker_rst) begin
          cahb_wr_dphase_q <= 1'b0;
          sahb_wr_dphase_q <= 1'b0;
        end else begin
          if (in_cahb_sh[EFF_SKEW-1].hready) begin
            cahb_wr_dphase_q <= ahb5_is_active(s_cahb_m2s.htrans) && s_cahb_m2s.hwrite;
          end
          if (in_sahb_sh[EFF_SKEW-1].hready) begin
            sahb_wr_dphase_q <= ahb5_is_active(s_sahb_m2s.htrans) && s_sahb_m2s.hwrite;
          end
        end
      end

      always_comb begin
        cahb_active = (out_cahb_d[EFF_SKEW-1].htrans != AHB_IDLE) ||
                      (s_cahb_m2s.htrans != AHB_IDLE);
        sahb_active = (out_sahb_d[EFF_SKEW-1].htrans != AHB_IDLE) ||
                      (s_sahb_m2s.htrans != AHB_IDLE);

        cahb_ctrl_mismatch =
          (out_cahb_d[EFF_SKEW-1].htrans != s_cahb_m2s.htrans) ||
          (cahb_active && (
            (out_cahb_d[EFF_SKEW-1].haddr     != s_cahb_m2s.haddr)     ||
            (out_cahb_d[EFF_SKEW-1].hwrite    != s_cahb_m2s.hwrite)    ||
            (out_cahb_d[EFF_SKEW-1].hsize     != s_cahb_m2s.hsize)     ||
            (out_cahb_d[EFF_SKEW-1].hburst    != s_cahb_m2s.hburst)    ||
            (out_cahb_d[EFF_SKEW-1].hprot     != s_cahb_m2s.hprot)     ||
            (out_cahb_d[EFF_SKEW-1].hmastlock != s_cahb_m2s.hmastlock) ||
            (out_cahb_d[EFF_SKEW-1].hnonsec   != s_cahb_m2s.hnonsec)   ||
            (out_cahb_d[EFF_SKEW-1].hexcl     != s_cahb_m2s.hexcl)     ||
            (out_cahb_d[EFF_SKEW-1].hmaster   != s_cahb_m2s.hmaster)
          ));
        cahb_wdata_mismatch = cahb_wr_dphase_q &&
                              (out_cahb_d[EFF_SKEW-1].hwdata != s_cahb_m2s.hwdata);

        sahb_ctrl_mismatch =
          (out_sahb_d[EFF_SKEW-1].htrans != s_sahb_m2s.htrans) ||
          (sahb_active && (
            (out_sahb_d[EFF_SKEW-1].haddr     != s_sahb_m2s.haddr)     ||
            (out_sahb_d[EFF_SKEW-1].hwrite    != s_sahb_m2s.hwrite)    ||
            (out_sahb_d[EFF_SKEW-1].hsize     != s_sahb_m2s.hsize)     ||
            (out_sahb_d[EFF_SKEW-1].hburst    != s_sahb_m2s.hburst)    ||
            (out_sahb_d[EFF_SKEW-1].hprot     != s_sahb_m2s.hprot)     ||
            (out_sahb_d[EFF_SKEW-1].hmastlock != s_sahb_m2s.hmastlock) ||
            (out_sahb_d[EFF_SKEW-1].hnonsec   != s_sahb_m2s.hnonsec)   ||
            (out_sahb_d[EFF_SKEW-1].hexcl     != s_sahb_m2s.hexcl)     ||
            (out_sahb_d[EFF_SKEW-1].hmaster   != s_sahb_m2s.hmaster)
          ));
        sahb_wdata_mismatch = sahb_wr_dphase_q &&
                              (out_sahb_d[EFF_SKEW-1].hwdata != s_sahb_m2s.hwdata);

        ctrl_mismatch =
          (out_clic_ack_d[EFF_SKEW-1] != s_clic_ack)       ||
          (out_clic_id_d[EFF_SKEW-1]  != s_clic_ack_id)    ||
          (out_mil_d[EFF_SKEW-1]      != s_mintstatus_mil) ||
          (out_mthresh_d[EFF_SKEW-1]  != s_mintthresh)     ||
          (out_dm_resp_d[EFF_SKEW-1]  != s_dm_resp)        ||
          (out_sleep_d[EFF_SKEW-1]    != s_sleep)          ||
          (out_lockup_d[EFF_SKEW-1]   != s_lockup)         ||
          (out_fsm_err_d[EFF_SKEW-1]  != s_fsm_err);

        cmp_mismatch = cmp_arm_q[EFF_SKEW] && !in_rst_sh[EFF_SKEW-1] && (
          cahb_ctrl_mismatch  ||
          cahb_wdata_mismatch ||
          sahb_ctrl_mismatch  ||
          sahb_wdata_mismatch ||
          ctrl_mismatch
        );
      end

      always_ff @(posedge clk) begin
        if (rst) begin
          lockstep_err_q <= 1'b0;
        end else if (cmp_mismatch) begin
          lockstep_err_q <= 1'b1;
        end
      end

      assign cahb_m2s_o        = p_cahb_m2s;
      assign sahb_m2s_o        = p_sahb_m2s;
      assign clic_ack_o        = p_clic_ack;
      assign clic_ack_id_o     = p_clic_ack_id;
      assign mintstatus_mil_o  = p_mintstatus_mil;
      assign mintthresh_o      = p_mintthresh;
      assign dm_resp_o         = p_dm_resp;
      assign sleeping_o        = p_sleep;
      assign lockup_o          = p_lockup;
      assign fi_lockstep_err_o = lockstep_err_q;
      assign fi_ecc_sbe_o      = p_sbe | s_sbe;
      assign fi_ecc_dbe_o      = p_dbe | s_dbe;
      assign fi_fsm_err_o      = p_fsm_err | s_fsm_err;
      assign fi_fault_o        = p_fi_fault | s_fi_fault | lockstep_err_q;
    end
  endgenerate

endmodule
