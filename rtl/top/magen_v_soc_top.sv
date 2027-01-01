// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Unified RISC-V Magen V / Magen V Lite Verification SoC Top.
//
// Instantiates magen_v_dcls_wrap (PROFILE_FULL or PROFILE_LITE), AHB5 matrix,
// SRAM wrappers with World Memory Protection (WMP), APB4 bridge and
// World Peripheral Protection (WPP), CLINT, CLIC/PLIC, IOPMP v1.0,
// JTAG DTM/DM, syscon, and Fault-Injection Controller.
//
// Flat Memory Map (zero bit[28] dual-aliasing):
//   - 0x0000_0000..0x0FFF_FFFF : Code SRAM via Code WMP (u_code_sram)
//   - 0x2000_0000..0x2FFF_FFFF : Data SRAM via Data WMP (u_data_sram)
//   - 0x4000_0000              : APB Timer 0 (IRQ 3)
//   - 0x4000_1000              : APB Timer 1 (IRQ 4)
//   - 0x4001_0000              : APB GPIO 0 (sifive,gpio0, IRQ 6)
//   - 0x4002_0000              : APB UART 0 (NS16550A, IRQs 32/33/42/47)
//   - 0x4004_0000              : Syscon (sifive,test1, Trusted WID 0 only)
//   - 0x4005_0000              : WPP Ctrl (magen_v_wpp, Trusted WID 0 only, IRQ 10)
//   - 0x4006_0000              : Code WMP Ctrl (Trusted WID 0 only, IRQ 9)
//   - 0x4006_1000              : Data WMP Ctrl (Trusted WID 0 only, IRQ 9)
//   - 0x4007_0000              : FI Ctrl (magen_v_fi_ctrl, Trusted WID 0 only, IRQ 11)
//   - 0x4009_0000..0x4009_3FFF : RV IOPMP v1.0 (when WG_EN=1, Trusted WID 0 only, IRQ 12)
//   - 0x4800_0000..0x4800_FFFF : RV CLINT (Trusted WID 0 only)
//   - 0x4C00_0000..0x4CFF_FFFF : RV CLIC or PLIC (Trusted WID 0 only)
//   - 0x6000_0000..0x6FFF_FFFF : Expansion AXI4 BRAM (when EXT_AXI_EN=1)
//
// SV-2012 subset rules:
//   - Active-high synchronous reset (rst).
//   - Single clk domain; 2-FF synchronizers on uart0_rx, gpio_in, and JTAG pins.
//   - Integer selection parameters only; no `parameter string`.
//   - No internal tri-states ('z); no '{...} patterns; no / or %.

module magen_v_soc_top #(
  /* verilator lint_off UNUSEDPARAM */
  parameter int          CORE_PROFILE     = magen_v_top_pkg::PROFILE_FULL,
  parameter int          RV_IRQ_CTRL      = magen_v_top_pkg::RV_IRQ_CLIC,
  parameter bit          CLIC_REG_IN      = 1'b0,
  parameter bit          CLIC_REG_OUT     = 1'b0,
  parameter bit          EXT_AXI_EN       = 1'b0,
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
  parameter bit          FI_HARDEN_EN     = 1'b0,
  parameter bit          ECC_EN           = 1'b0,
  parameter int unsigned NUM_IRQS         = 64,
  parameter int unsigned TRIG_COMPS       = 4,
  parameter int unsigned DCLS_SKEW_CYCLES = 2,
  parameter int unsigned CODE_KB          = 128,
  parameter int unsigned DATA_KB          = 128,
  parameter              CODE_INIT_FILE   = "",
  parameter logic [31:0] INIT_PC          = 32'h0000_0000,
  parameter logic [31:0] HART_ID          = 32'h0000_0000
  /* verilator lint_on UNUSEDPARAM */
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

  import magen_v_top_pkg::RV_IRQ_CLIC;
  import ahb5_pkg::AHB_RESP_OKAY;
  import ahb5_pkg::ahb5_m2s_t;
  import ahb5_pkg::ahb5_s2m_t;
  import ahb5_pkg::apb_m2s_t;
  import ahb5_pkg::apb_s2m_t;
  import rv_isa_pkg::RV_CLIC_IRQ_IDLE;
  import rv_isa_pkg::RV_DM_CORE_REQ_IDLE;
  import rv_isa_pkg::rv_clic_irq_t;
  import rv_isa_pkg::rv_dm_core_req_t;
  import rv_isa_pkg::rv_dm_core_resp_t;

  localparam int unsigned CODE_DEPTH_WORDS = CODE_KB * 256;
  localparam int unsigned DATA_DEPTH_WORDS = DATA_KB * 256;
  localparam int unsigned CODE_ADDR_W      = $clog2((CODE_DEPTH_WORDS > 1) ? CODE_DEPTH_WORDS : 2);
  localparam int unsigned DATA_ADDR_W      = $clog2((DATA_DEPTH_WORDS > 1) ? DATA_DEPTH_WORDS : 2);
  localparam int unsigned IRQ_MAP_W        = (NUM_IRQS > 48) ? NUM_IRQS : 48;

`ifndef SYNTHESIS
`ifdef SIM_TRACE
  localparam bit UART_INSTANT_TX = 1'b1;
`else
  localparam bit UART_INSTANT_TX = 1'b0;
`endif
`else
  localparam bit UART_INSTANT_TX = 1'b0;
`endif

  // -------------------------------------------------------------------------
  // 2-FF External Input Synchronizers (clk domain only; JTAG in u_rv_dtm)
  // -------------------------------------------------------------------------
  logic [1:0]  uart0_rx_sync_q;
  logic [15:0] gpio_in_meta_q;
  logic [15:0] gpio_in_sync_q;

  always_ff @(posedge clk) begin
    if (rst) begin
      uart0_rx_sync_q <= 2'b11;
      gpio_in_meta_q  <= 16'h0000;
      gpio_in_sync_q  <= 16'h0000;
    end else begin
      uart0_rx_sync_q <= {uart0_rx_sync_q[0], uart0_rx};
      gpio_in_meta_q  <= gpio_in;
      gpio_in_sync_q  <= gpio_in_meta_q;
    end
  end

  // -------------------------------------------------------------------------
  // Core <-> Matrix <-> Peripherals <-> Debug Wires
  // -------------------------------------------------------------------------
  ahb5_m2s_t  cahb_m2s, sahb_m2s, sba_ahb_m2s, rv_dm_ahb_m2s;
  ahb5_s2m_t  cahb_s2m, sahb_s2m, sba_ahb_s2m, rv_dm_ahb_s2m;

  logic [NUM_IRQS-1:0]  irq_vec;
  /* verilator lint_off UNUSEDSIGNAL */
  logic [IRQ_MAP_W-1:0] irq_map;
  /* verilator lint_on UNUSEDSIGNAL */
  logic                core_sleeping;
  logic                core_lockup;
  logic                core_fi_lockstep_err;
  logic                core_fi_ecc_sbe;
  logic                core_fi_ecc_dbe;
  logic                core_fi_fsm_err;
  logic                core_fi_fault;

  ahb5_m2s_t  code_ahb_m2s, data_ahb_m2s, periph_ahb_m2s, ext_ahb_m2s;
  ahb5_m2s_t  code_ahb_m2s_eff, data_ahb_m2s_eff;
  ahb5_s2m_t  code_ahb_s2m, data_ahb_s2m, periph_ahb_s2m, ext_ahb_s2m;
  logic       code_hsel, data_hsel, periph_hsel, ext_hsel;

  apb_m2s_t   apb_root_m2s, apb_root_m2s_eff;
  apb_s2m_t   apb_root_s2m;
  apb_m2s_t   wpp_apb_m2s;
  apb_s2m_t   wpp_apb_s2m;

  // RISC-V interrupt & debug sideband signals
  logic             rv_sw_irq;
  logic             rv_timer_irq;
  logic             rv_ext_irq;
  logic [63:0]      rv_mtime;
  rv_clic_irq_t     rv_clic_irq;
  logic             rv_clic_ack;
  logic [11:0]      rv_clic_ack_id;
  logic [7:0]       rv_mintstatus_mil;
  logic [7:0]       rv_mintthresh;
  rv_dm_core_req_t  rv_dm_req;
  rv_dm_core_resp_t rv_dm_resp;
  logic             rv_dm_ndmreset;
  logic             rv_dm_fi_fsm_err;
  logic             rv_iopmp_irq;
  logic             rv_iopmp_fi_fsm_err;

  apb_m2s_t   timer0_m2s, timer1_m2s, syscon_m2s;
  apb_m2s_t   data_wmp_m2s, code_wmp_m2s, fi_ctrl_m2s, gpio0_m2s, uart0_m2s;
  apb_s2m_t   timer0_s2m, timer1_s2m, syscon_s2m;
  apb_s2m_t   data_wmp_s2m, code_wmp_s2m, fi_ctrl_s2m, gpio0_s2m, uart0_s2m;

  // SRAM wrapper <-> WMP signals
  logic                   code_sram_en, code_sram_we;
  logic [3:0]             code_sram_wstrb;
  logic [CODE_ADDR_W-1:0] code_sram_addr;
  logic [31:0]            code_sram_wdata, code_sram_rdata;
  logic                   code_sram_rd_en_unused;
  logic [CODE_ADDR_W-1:0] code_sram_rd_addr_unused;
  logic                   code_sram_rvalid, code_sram_ready;
  logic                   code_sram_ecc_sbe, code_sram_ecc_dbe;

  logic                   data_sram_en, data_sram_we;
  logic [3:0]             data_sram_wstrb;
  logic [DATA_ADDR_W-1:0] data_sram_addr;
  logic [31:0]            data_sram_wdata, data_sram_rdata;
  logic                   data_sram_rd_en;
  logic [DATA_ADDR_W-1:0] data_sram_rd_addr;
  logic                   data_sram_rvalid, data_sram_ready;
  logic                   data_sram_ecc_sbe, data_sram_ecc_dbe;

  logic                   ext_sram_ecc_sbe, ext_sram_ecc_dbe;

  logic                   code_wmp_irq, data_wmp_irq, wpp_irq;
  logic                   code_wmp_sbe, code_wmp_dbe;
  logic                   data_wmp_sbe, data_wmp_dbe;
  logic                   timer0_irq, timer1_irq, gpio0_irq;
  logic                   uart0_irq_rx, uart0_irq_tx, uart0_irq_ovr, uart0_irq_comb;

  // Syscon & reset registers
  logic [31:0]            syscon_status_q;
  logic                   syscon_swreset_q;
  logic [1:0]             sysreset_cnt_q;
  logic                   core_rst_q;
  logic                   rv_dm_hart_reset;

  logic                   fi_ctrl_irq;
  logic                   fi_ctrl_sec_fault;
  logic                   any_fi_sbe, any_fi_dbe;
  logic                   fi_ecc_sbe_q, fi_ecc_dbe_q;

  // -------------------------------------------------------------------------
  // Core Reset Stretch (registers SWRESET / ndmreset / hart_reset)
  // -------------------------------------------------------------------------
  assign rv_dm_hart_reset = DBG_EN && rv_dm_req.hart_reset;

  always_ff @(posedge clk) begin
    if (rst) begin
      sysreset_cnt_q <= 2'd0;
      core_rst_q     <= 1'b1;
    end else if (syscon_swreset_q || rv_dm_ndmreset) begin
      sysreset_cnt_q <= 2'd3;
      core_rst_q     <= 1'b1;
    end else if (sysreset_cnt_q != 2'd0) begin
      sysreset_cnt_q <= sysreset_cnt_q - 2'd1;
      core_rst_q     <= 1'b1;
    end else begin
      core_rst_q     <= rv_dm_hart_reset;
    end
  end

  // -------------------------------------------------------------------------
  // Peripheral Interrupt Vector Mapping
  // -------------------------------------------------------------------------
  always_comb begin
    irq_map     = {IRQ_MAP_W{1'b0}};
    irq_map[3]  = timer0_irq;
    irq_map[4]  = timer1_irq;
    irq_map[6]  = gpio0_irq;
    irq_map[9]  = code_wmp_irq | data_wmp_irq;
    irq_map[10] = wpp_irq;
    irq_map[11] = fi_ctrl_irq;
    irq_map[12] = rv_iopmp_irq;
    irq_map[32] = uart0_irq_rx;
    irq_map[33] = uart0_irq_tx;
    irq_map[42] = uart0_irq_comb;
    irq_map[47] = uart0_irq_ovr;
    irq_vec     = irq_map[NUM_IRQS-1:0];
  end

  // -------------------------------------------------------------------------
  // DCLS-capable RISC-V Core Wrapper (Magen V or Magen V Lite)
  // -------------------------------------------------------------------------
  magen_v_dcls_wrap #(
    .CORE_PROFILE     (CORE_PROFILE),
    .RV_IRQ_CTRL      (RV_IRQ_CTRL),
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
    .TRIG_COMPS       (TRIG_COMPS),
    .FI_HARDEN_EN     (FI_HARDEN_EN),
    .ECC_EN           (ECC_EN),
    .DCLS_SKEW_CYCLES (DCLS_SKEW_CYCLES),
    .RESET_PC         (INIT_PC),
    .HART_ID          (HART_ID)
  ) u_core (
    .clk               (clk),
    .rst               (core_rst_q),
    .init_pc_i         (INIT_PC),
    .cahb_m2s_o        (cahb_m2s),
    .cahb_s2m_i        (cahb_s2m),
    .sahb_m2s_o        (sahb_m2s),
    .sahb_s2m_i        (sahb_s2m),
    .sw_irq_i          (rv_sw_irq),
    .timer_irq_i       (rv_timer_irq),
    .ext_irq_i         (rv_ext_irq),
    .mtime_i           (rv_mtime),
    .clic_irq_i        (rv_clic_irq),
    .clic_ack_o        (rv_clic_ack),
    .clic_ack_id_o     (rv_clic_ack_id),
    .mintstatus_mil_o  (rv_mintstatus_mil),
    .mintthresh_o      (rv_mintthresh),
    .dm_req_i          (rv_dm_req),
    .dm_resp_o         (rv_dm_resp),
    .sleeping_o        (core_sleeping),
    .lockup_o          (core_lockup),
    .fi_lockstep_err_o (core_fi_lockstep_err),
    .fi_ecc_sbe_o      (core_fi_ecc_sbe),
    .fi_ecc_dbe_o      (core_fi_ecc_dbe),
    .fi_fsm_err_o      (core_fi_fsm_err),
    .fi_fault_o        (core_fi_fault)
`ifndef SYNTHESIS
`ifdef SIM_FI
    , .sim_fi_inj_i    (1'b0)
`endif
`endif
  );

  // -------------------------------------------------------------------------
  // 3-Master x N-Slave HNONSEC-aware AHB5 Interconnect Matrix
  // -------------------------------------------------------------------------
  magen_v_ahb5_matrix #(
    .EXT_SLAVE_EN (EXT_AXI_EN)
  ) u_ahb5_matrix (
    .clk           (clk),
    .rst           (rst),
    .cahb_m2s_i    (cahb_m2s),
    .cahb_s2m_o    (cahb_s2m),
    .sahb_m2s_i    (sahb_m2s),
    .sahb_s2m_o    (sahb_s2m),
    .sba_m2s_i     (sba_ahb_m2s),
    .sba_s2m_o     (sba_ahb_s2m),
    .code_m2s_o    (code_ahb_m2s),
    .code_hsel_o   (code_hsel),
    .code_s2m_i    (code_ahb_s2m),
    .data_m2s_o    (data_ahb_m2s),
    .data_hsel_o   (data_hsel),
    .data_s2m_i    (data_ahb_s2m),
    .periph_m2s_o  (periph_ahb_m2s),
    .periph_hsel_o (periph_hsel),
    .periph_s2m_i  (periph_ahb_s2m),
    .ext_m2s_o     (ext_ahb_m2s),
    .ext_hsel_o    (ext_hsel),
    .ext_s2m_i     (ext_ahb_s2m)
  );

  // Force trusted WID 0 view on WMP inputs when RISC-V Worlds are disabled
  always_comb begin
    code_ahb_m2s_eff = code_ahb_m2s;
    data_ahb_m2s_eff = data_ahb_m2s;
    if (!WG_EN) begin
      code_ahb_m2s_eff.hnonsec = 1'b0;
      data_ahb_m2s_eff.hnonsec = 1'b0;
    end
  end

  // -------------------------------------------------------------------------
  // Code SRAM (u_code_sram) & Code WMP (0x4006_0000)
  // -------------------------------------------------------------------------
  magen_v_ahb5_sram_wmp #(
    .MEM_KB         (CODE_KB),
    .BLK_SIZE_KB    (1),
    .ECC_EN         (ECC_EN),
    .RESET_ERR_RESP (1'b0),
    .SDP_EN         (1'b0)
  ) u_code_wmp (
    .clk            (clk),
    .rst            (rst),
    .ahb_m2s_i      (code_ahb_m2s_eff),
    .hsel_i         (code_hsel),
    .ahb_s2m_o      (code_ahb_s2m),
    .sram_en_o      (code_sram_en),
    .sram_we_o      (code_sram_we),
    .sram_wstrb_o   (code_sram_wstrb),
    .sram_addr_o    (code_sram_addr),
    .sram_wdata_o   (code_sram_wdata),
    .sram_rd_en_o   (code_sram_rd_en_unused),
    .sram_rd_addr_o (code_sram_rd_addr_unused),
    .sram_rdata_i   (code_sram_rdata),
    .sram_rvalid_i  (code_sram_rvalid),
    .sram_ready_i   (code_sram_ready),
    .sram_ecc_sbe_i (code_sram_ecc_sbe),
    .sram_ecc_dbe_i (code_sram_ecc_dbe),
    .apb_m2s_i      (code_wmp_m2s),
    .apb_s2m_o      (code_wmp_s2m),
    .wmp_irq_o      (code_wmp_irq),
    .ecc_sbe_o      (code_wmp_sbe),
    .ecc_dbe_o      (code_wmp_dbe)
  );

  magen_v_sram_wrapper #(
    .DEPTH_WORDS (CODE_DEPTH_WORDS),
    .ECC_EN      (ECC_EN),
    .INIT_FILE   (CODE_INIT_FILE),
    .SDP_EN      (1'b0)
  ) u_code_sram (
    .clk         (clk),
    .rst         (rst),
    .en_i        (code_sram_en),
    .we_i        (code_sram_we),
    .wstrb_i     (code_sram_wstrb),
    .addr_i      (code_sram_addr),
    .wdata_i     (code_sram_wdata),
    .rd_en_i     (1'b0),
    .rd_addr_i   ({CODE_ADDR_W{1'b0}}),
    .rdata_o     (code_sram_rdata),
    .rvalid_o    (code_sram_rvalid),
    .ready_o     (code_sram_ready),
    .ecc_sbe_o   (code_sram_ecc_sbe),
    .ecc_dbe_o   (code_sram_ecc_dbe)
`ifndef SYNTHESIS
`ifdef SIM_FI
    , .fi_inj_en_i   (1'b0)
    , .fi_inj_addr_i ({CODE_ADDR_W{1'b0}})
    , .fi_inj_mask_i (39'h0)
`endif
`endif
  );

  // -------------------------------------------------------------------------
  // Data SRAM (u_data_sram) & Data WMP (0x4006_1000)
  // -------------------------------------------------------------------------
  magen_v_ahb5_sram_wmp #(
    .MEM_KB         (DATA_KB),
    .BLK_SIZE_KB    (1),
    .ECC_EN         (ECC_EN),
    .RESET_ERR_RESP (1'b0),
    .SDP_EN         (1'b1)
  ) u_data_wmp (
    .clk            (clk),
    .rst            (rst),
    .ahb_m2s_i      (data_ahb_m2s_eff),
    .hsel_i         (data_hsel),
    .ahb_s2m_o      (data_ahb_s2m),
    .sram_en_o      (data_sram_en),
    .sram_we_o      (data_sram_we),
    .sram_wstrb_o   (data_sram_wstrb),
    .sram_addr_o    (data_sram_addr),
    .sram_wdata_o   (data_sram_wdata),
    .sram_rd_en_o   (data_sram_rd_en),
    .sram_rd_addr_o (data_sram_rd_addr),
    .sram_rdata_i   (data_sram_rdata),
    .sram_rvalid_i  (data_sram_rvalid),
    .sram_ready_i   (data_sram_ready),
    .sram_ecc_sbe_i (data_sram_ecc_sbe),
    .sram_ecc_dbe_i (data_sram_ecc_dbe),
    .apb_m2s_i      (data_wmp_m2s),
    .apb_s2m_o      (data_wmp_s2m),
    .wmp_irq_o      (data_wmp_irq),
    .ecc_sbe_o      (data_wmp_sbe),
    .ecc_dbe_o      (data_wmp_dbe)
  );

  magen_v_sram_wrapper #(
    .DEPTH_WORDS (DATA_DEPTH_WORDS),
    .ECC_EN      (ECC_EN),
    .INIT_FILE   (""),
    .SDP_EN      (1'b1)
  ) u_data_sram (
    .clk         (clk),
    .rst         (rst),
    .en_i        (data_sram_en),
    .we_i        (data_sram_we),
    .wstrb_i     (data_sram_wstrb),
    .addr_i      (data_sram_addr),
    .wdata_i     (data_sram_wdata),
    .rd_en_i     (data_sram_rd_en),
    .rd_addr_i   (data_sram_rd_addr),
    .rdata_o     (data_sram_rdata),
    .rvalid_o    (data_sram_rvalid),
    .ready_o     (data_sram_ready),
    .ecc_sbe_o   (data_sram_ecc_sbe),
    .ecc_dbe_o   (data_sram_ecc_dbe)
`ifndef SYNTHESIS
`ifdef SIM_FI
    , .fi_inj_en_i   (1'b0)
    , .fi_inj_addr_i ({DATA_ADDR_W{1'b0}})
    , .fi_inj_mask_i (39'h0)
`endif
`endif
  );

  // -------------------------------------------------------------------------
  // AHB5-to-APB4 Bridge & World Peripheral Protection
  // -------------------------------------------------------------------------
  magen_v_ahb5_to_apb u_ahb5_to_apb (
    .clk       (clk),
    .rst       (rst),
    .ahb_m2s_i (periph_ahb_m2s),
    .hsel_i    (periph_hsel),
    .ahb_s2m_o (periph_ahb_s2m),
    .apb_m2s_o (apb_root_m2s),
    .apb_s2m_i (apb_root_s2m)
  );

  always_comb begin
    apb_root_m2s_eff = apb_root_m2s;
    if (!WG_EN) begin
      apb_root_m2s_eff.pprot[1] = 1'b0;
    end
  end

  // -------------------------------------------------------------------------
  // APB4 Intercept for RV System Peripherals (CLINT 0x4800, CLIC/PLIC 0x4Cxx,
  // IOPMP v1.0 0x4009_0000..0x4009_3FFF) and Worlds / IOPMP SBA Enforcement
  // -------------------------------------------------------------------------
  logic     clint_sel;
  logic     irq_ctrl_sel;
  logic     iopmp_sel;
  logic     rv_priv_wid_ok;
  apb_m2s_t clint_m2s;
  apb_s2m_t clint_s2m;
  apb_m2s_t irq_ctrl_m2s;
  apb_s2m_t irq_ctrl_s2m;
  apb_m2s_t iopmp_m2s;
  apb_s2m_t iopmp_s2m;

  assign clint_sel      = (apb_root_m2s.paddr[31:16] == 16'h4800);
  assign irq_ctrl_sel   = (apb_root_m2s.paddr[31:24] == 8'h4C);
  assign iopmp_sel      = WG_EN && (apb_root_m2s.paddr[31:14] == 18'h10024);
  assign rv_priv_wid_ok = (!WG_EN) || (apb_root_m2s.pprot[1] == 1'b0);

  always_comb begin
    clint_m2s    = apb_root_m2s;
    irq_ctrl_m2s = apb_root_m2s;
    iopmp_m2s    = apb_root_m2s;
    wpp_apb_m2s  = apb_root_m2s_eff;

    clint_m2s.psel    = apb_root_m2s.psel && clint_sel && rv_priv_wid_ok;
    irq_ctrl_m2s.psel = apb_root_m2s.psel && irq_ctrl_sel && rv_priv_wid_ok;
    iopmp_m2s.psel    = apb_root_m2s.psel && iopmp_sel;
    wpp_apb_m2s.psel  = apb_root_m2s_eff.psel && !clint_sel && !irq_ctrl_sel && !iopmp_sel;

    if (clint_sel) begin
      apb_root_s2m = rv_priv_wid_ok ? clint_s2m : {32'h0000_0000, 1'b1, 1'b1};
    end else if (irq_ctrl_sel) begin
      apb_root_s2m = rv_priv_wid_ok ? irq_ctrl_s2m : {32'h0000_0000, 1'b1, 1'b1};
    end else if (iopmp_sel) begin
      apb_root_s2m = iopmp_s2m;
    end else begin
      apb_root_s2m = wpp_apb_s2m;
    end
  end

  generate
    if (WG_EN) begin : gen_rv_iopmp
      rv_iopmp #(
        .NUM_RRIDS    (4),
        .NUM_MDS      (4),
        .NUM_ENTRIES  (8),
        .FI_HARDEN_EN (FI_HARDEN_EN)
      ) u_rv_iopmp (
        .clk           (clk),
        .rst           (rst),
        .in_ahb_m2s_i  (rv_dm_ahb_m2s),
        .in_ahb_s2m_o  (rv_dm_ahb_s2m),
        .out_ahb_m2s_o (sba_ahb_m2s),
        .out_ahb_s2m_i (sba_ahb_s2m),
        .apb_m2s_i     (iopmp_m2s),
        .apb_s2m_o     (iopmp_s2m),
        .iopmp_irq_o   (rv_iopmp_irq),
        .fi_fsm_err_o  (rv_iopmp_fi_fsm_err)
      );
    end else begin : gen_no_rv_iopmp
      assign sba_ahb_m2s         = rv_dm_ahb_m2s;
      assign rv_dm_ahb_s2m       = sba_ahb_s2m;
      assign iopmp_s2m           = {32'h0000_0000, 1'b1, 1'b0};
      assign rv_iopmp_irq        = 1'b0;
      assign rv_iopmp_fi_fsm_err = 1'b0;
      /* verilator lint_off UNUSEDSIGNAL */
      logic _unused_no_iopmp;
      assign _unused_no_iopmp = &{1'b0, iopmp_m2s};
      /* verilator lint_on UNUSEDSIGNAL */
    end
  endgenerate

  rv_clint u_clint (
    .clk         (clk),
    .rst         (rst),
    .apb_m2s_i   (clint_m2s),
    .apb_s2m_o   (clint_s2m),
    .sw_irq_o    (rv_sw_irq),
    .timer_irq_o (rv_timer_irq),
    .mtime_o     (rv_mtime)
  );

  generate
    if (RV_IRQ_CTRL == RV_IRQ_CLIC) begin : gen_rv_clic
      rv_clic #(
        .NUM_IRQS   (NUM_IRQS),
        .INTCTLBITS (4),
        .REG_IN     (CLIC_REG_IN),
        .REG_OUT    (CLIC_REG_OUT)
      ) u_clic (
        .clk              (clk),
        .rst              (rst),
        .apb_m2s_i        (irq_ctrl_m2s),
        .apb_s2m_o        (irq_ctrl_s2m),
        .sw_irq_i         (rv_sw_irq),
        .timer_irq_i      (rv_timer_irq),
        .ext_irq_i        (1'b0),
        .irq_i            (irq_vec),
        .mintstatus_mil_i (rv_mintstatus_mil),
        .mintthresh_i     (rv_mintthresh),
        .irq_ack_i        (rv_clic_ack),
        .irq_ack_id_i     (rv_clic_ack_id),
        .clic_irq_o       (rv_clic_irq)
      );
      assign rv_ext_irq = 1'b0;
    end else begin : gen_rv_plic
      rv_plic #(
        .NUM_IRQS  (NUM_IRQS),
        .PRIO_BITS (3)
      ) u_plic (
        .clk       (clk),
        .rst       (rst),
        .apb_m2s_i (irq_ctrl_m2s),
        .apb_s2m_o (irq_ctrl_s2m),
        .irq_i     (irq_vec),
        .ext_irq_o (rv_ext_irq)
      );
      assign rv_clic_irq = RV_CLIC_IRQ_IDLE;
      /* verilator lint_off UNUSEDSIGNAL */
      logic _unused_rv_clic;
      assign _unused_rv_clic = &{
        1'b0,
        rv_clic_ack,
        rv_clic_ack_id,
        rv_mintstatus_mil,
        rv_mintthresh
      };
      /* verilator lint_on UNUSEDSIGNAL */
    end
  endgenerate

  magen_v_wpp u_wpp (
    .clk            (clk),
    .rst            (rst),
    .apb_m2s_i      (wpp_apb_m2s),
    .apb_s2m_o      (wpp_apb_s2m),
    .timer0_m2s_o   (timer0_m2s),
    .timer0_s2m_i   (timer0_s2m),
    .timer1_m2s_o   (timer1_m2s),
    .timer1_s2m_i   (timer1_s2m),
    .gpio0_m2s_o    (gpio0_m2s),
    .gpio0_s2m_i    (gpio0_s2m),
    .uart0_m2s_o    (uart0_m2s),
    .uart0_s2m_i    (uart0_s2m),
    .syscon_m2s_o   (syscon_m2s),
    .syscon_s2m_i   (syscon_s2m),
    .code_wmp_m2s_o (code_wmp_m2s),
    .code_wmp_s2m_i (code_wmp_s2m),
    .data_wmp_m2s_o (data_wmp_m2s),
    .data_wmp_s2m_i (data_wmp_s2m),
    .fi_ctrl_m2s_o  (fi_ctrl_m2s),
    .fi_ctrl_s2m_i  (fi_ctrl_s2m),
    .wpp_irq_o      (wpp_irq)
  );

  // -------------------------------------------------------------------------
  // APB4 Peripherals: Timer 0, Timer 1, GPIO 0, UART 0
  // -------------------------------------------------------------------------
  magen_v_apb_timer u_timer0 (
    .clk       (clk),
    .rst       (rst),
    .apb_m2s_i (timer0_m2s),
    .apb_s2m_o (timer0_s2m),
    .irq_o     (timer0_irq)
  );

  magen_v_apb_timer u_timer1 (
    .clk       (clk),
    .rst       (rst),
    .apb_m2s_i (timer1_m2s),
    .apb_s2m_o (timer1_s2m),
    .irq_o     (timer1_irq)
  );

  magen_v_apb_gpio u_gpio0 (
    .clk        (clk),
    .rst        (rst),
    .apb_m2s_i  (gpio0_m2s),
    .apb_s2m_o  (gpio0_s2m),
    .gpio_in_i  (gpio_in_sync_q),
    .gpio_out_o (gpio_out),
    .irq_o      (gpio0_irq)
  );

  magen_v_apb_uart #(
    .SIM_INSTANT_TX (UART_INSTANT_TX)
  ) u_uart0 (
    .clk          (clk),
    .rst          (rst),
    .apb_m2s_i    (uart0_m2s),
    .apb_s2m_o    (uart0_s2m),
    .uart_tx_o    (uart0_tx),
    .uart_rx_i    (uart0_rx_sync_q[1]),
    .irq_rx_o     (uart0_irq_rx),
    .irq_tx_o     (uart0_irq_tx),
    .irq_ovr_o    (uart0_irq_ovr),
    .irq_comb_o   (uart0_irq_comb)
`ifndef SYNTHESIS
`ifdef SIM_TRACE
    , .char_valid_o (uart0_char_valid_o)
    , .char_o       (uart0_char_o)
`endif
`endif
  );

  // -------------------------------------------------------------------------
  // Syscon (0x4004_0000, sifive,test1-compatible, Trusted WID 0 only via WPP)
  // -------------------------------------------------------------------------
  always_comb begin
    syscon_s2m.pready  = 1'b1;
    syscon_s2m.pslverr = 1'b0;
    syscon_s2m.prdata  = 32'h0000_0000;
    if (syscon_m2s.paddr[11:2] == 10'd0) begin
      syscon_s2m.prdata = syscon_status_q;
    end
  end

  always_ff @(posedge clk) begin
    if (rst) begin
      syscon_status_q  <= 32'h0000_0000;
      syscon_swreset_q <= 1'b0;
    end else begin
      syscon_swreset_q <= 1'b0;
      if (syscon_m2s.psel && syscon_m2s.penable && syscon_m2s.pwrite &&
          (syscon_m2s.paddr[11:2] == 10'd0) && (&syscon_m2s.pstrb[1:0])) begin
        case (syscon_m2s.pwdata[15:0])
          16'h7777: begin
            syscon_status_q  <= syscon_m2s.pwdata;
            syscon_swreset_q <= 1'b1;
          end
          16'h5555,
          16'h3333: begin
            syscon_status_q <= syscon_m2s.pwdata;
          end
          default: begin
          end
        endcase
      end
    end
  end

  // -------------------------------------------------------------------------
  // External Expansion AXI4 Window (4 KB inferred block RAM at 0x6000_0000)
  // Gated by EXT_AXI_EN.
  // -------------------------------------------------------------------------
  generate
    if (EXT_AXI_EN) begin : gen_ext_axi
      localparam int unsigned EXT_AXI_ID_W = 4;

      logic [EXT_AXI_ID_W-1:0] ext_axi_awid;
      logic [31:0]             ext_axi_awaddr;
      logic [7:0]              ext_axi_awlen;
      logic [2:0]              ext_axi_awsize;
      logic [1:0]              ext_axi_awburst;
      logic                    ext_axi_awlock;
      logic [3:0]              ext_axi_awcache;
      logic [2:0]              ext_axi_awprot;
      logic [3:0]              ext_axi_awqos;
      logic                    ext_axi_awvalid;
      logic                    ext_axi_awready;

      logic [31:0]             ext_axi_wdata;
      logic [3:0]              ext_axi_wstrb;
      logic                    ext_axi_wlast;
      logic                    ext_axi_wvalid;
      logic                    ext_axi_wready;

      logic [EXT_AXI_ID_W-1:0] ext_axi_bid;
      logic [1:0]              ext_axi_bresp;
      logic                    ext_axi_bvalid;
      logic                    ext_axi_bready;

      logic [EXT_AXI_ID_W-1:0] ext_axi_arid;
      logic [31:0]             ext_axi_araddr;
      logic [7:0]              ext_axi_arlen;
      logic [2:0]              ext_axi_arsize;
      logic [1:0]              ext_axi_arburst;
      logic                    ext_axi_arlock;
      logic [3:0]              ext_axi_arcache;
      logic [2:0]              ext_axi_arprot;
      logic [3:0]              ext_axi_arqos;
      logic                    ext_axi_arvalid;
      logic                    ext_axi_arready;

      logic [EXT_AXI_ID_W-1:0] ext_axi_rid;
      logic [31:0]             ext_axi_rdata;
      logic [1:0]              ext_axi_rresp;
      logic                    ext_axi_rlast;
      logic                    ext_axi_rvalid;
      logic                    ext_axi_rready;

      magen_v_ahb5_to_axi4 #(
        .AXI_ID_W (EXT_AXI_ID_W)
      ) u_ahb5_to_axi4 (
        .clk             (clk),
        .rst             (rst),
        .ahb_m2s_i       (ext_ahb_m2s),
        .hsel_i          (ext_hsel),
        .ahb_s2m_o       (ext_ahb_s2m),
        .m_axi_awid_o    (ext_axi_awid),
        .m_axi_awaddr_o  (ext_axi_awaddr),
        .m_axi_awlen_o   (ext_axi_awlen),
        .m_axi_awsize_o  (ext_axi_awsize),
        .m_axi_awburst_o (ext_axi_awburst),
        .m_axi_awlock_o  (ext_axi_awlock),
        .m_axi_awcache_o (ext_axi_awcache),
        .m_axi_awprot_o  (ext_axi_awprot),
        .m_axi_awqos_o   (ext_axi_awqos),
        .m_axi_awvalid_o (ext_axi_awvalid),
        .m_axi_awready_i (ext_axi_awready),
        .m_axi_wdata_o   (ext_axi_wdata),
        .m_axi_wstrb_o   (ext_axi_wstrb),
        .m_axi_wlast_o   (ext_axi_wlast),
        .m_axi_wvalid_o  (ext_axi_wvalid),
        .m_axi_wready_i  (ext_axi_wready),
        .m_axi_bid_i     (ext_axi_bid),
        .m_axi_bresp_i   (ext_axi_bresp),
        .m_axi_bvalid_i  (ext_axi_bvalid),
        .m_axi_bready_o  (ext_axi_bready),
        .m_axi_arid_o    (ext_axi_arid),
        .m_axi_araddr_o  (ext_axi_araddr),
        .m_axi_arlen_o   (ext_axi_arlen),
        .m_axi_arsize_o  (ext_axi_arsize),
        .m_axi_arburst_o (ext_axi_arburst),
        .m_axi_arlock_o  (ext_axi_arlock),
        .m_axi_arcache_o (ext_axi_arcache),
        .m_axi_arprot_o  (ext_axi_arprot),
        .m_axi_arqos_o   (ext_axi_arqos),
        .m_axi_arvalid_o (ext_axi_arvalid),
        .m_axi_arready_i (ext_axi_arready),
        .m_axi_rid_i     (ext_axi_rid),
        .m_axi_rdata_i   (ext_axi_rdata),
        .m_axi_rresp_i   (ext_axi_rresp),
        .m_axi_rlast_i   (ext_axi_rlast),
        .m_axi_rvalid_i  (ext_axi_rvalid),
        .m_axi_rready_o  (ext_axi_rready)
      );

      logic        ext_sram_en;
      logic        ext_sram_we;
      logic [3:0]  ext_sram_wstrb;
      logic [9:0]  ext_sram_addr;
      logic [31:0] ext_sram_wdata;
      logic [31:0] ext_sram_rdata;
      logic        ext_sram_rvalid;
      logic        ext_sram_ready;

      magen_v_sram_wrapper #(
        .DEPTH_WORDS (1024),
        .ECC_EN      (ECC_EN),
        .SDP_EN      (1'b0)
      ) u_ext_axi_sram (
        .clk       (clk),
        .rst       (rst),
        .en_i      (ext_sram_en),
        .we_i      (ext_sram_we),
        .wstrb_i   (ext_sram_wstrb),
        .addr_i    (ext_sram_addr),
        .wdata_i   (ext_sram_wdata),
        .rd_en_i   (1'b0),
        .rd_addr_i (10'd0),
        .rdata_o   (ext_sram_rdata),
        .rvalid_o  (ext_sram_rvalid),
        .ready_o   (ext_sram_ready),
        .ecc_sbe_o (ext_sram_ecc_sbe),
        .ecc_dbe_o (ext_sram_ecc_dbe)
`ifndef SYNTHESIS
`ifdef SIM_FI
        , .fi_inj_en_i   (1'b0)
        , .fi_inj_addr_i (10'd0)
        , .fi_inj_mask_i (39'd0)
`endif
`endif
      );

      typedef enum logic [2:0] {
        EXT_AXI_IDLE    = 3'd0,
        EXT_AXI_W       = 3'd1,
        EXT_AXI_WR_WAIT = 3'd2,
        EXT_AXI_B       = 3'd3,
        EXT_AXI_RD_REQ  = 3'd4,
        EXT_AXI_RD_WAIT = 3'd5,
        EXT_AXI_R_DATA  = 3'd6
      } ext_axi_state_e;

      ext_axi_state_e          ext_axi_state_q;
      logic [EXT_AXI_ID_W-1:0] ext_axid_q;
      logic [7:0]              ext_axlen_q;
      logic [2:0]              ext_axsize_q;
      logic [1:0]              ext_axburst_q;
      logic [7:0]              ext_beats_q;
      logic                    ext_axoom_q;
      logic                    ext_axerr_q;
      logic [11:0]             ext_axaddr_q;
      logic [31:0]             ext_axi_rdata_q;

      function automatic logic [11:0] axi_next_addr12(
        input logic [11:0] cur_addr,
        input logic [7:0]  axlen,
        input logic [2:0]  axsize,
        input logic [1:0]  axburst
      );
        logic [11:0] step;
        logic [11:0] inc_addr;
        logic [11:0] wrap_mask;
        step      = 12'd1 << axsize;
        inc_addr  = cur_addr + step;
        wrap_mask = (({4'd0, axlen} + 12'd1) << axsize) - 12'd1;
        if (axburst == 2'b10) begin
          return (cur_addr & ~wrap_mask) | (inc_addr & wrap_mask);
        end else begin
          return inc_addr;
        end
      endfunction

      always_comb begin
        ext_axi_awready = (ext_axi_state_q == EXT_AXI_IDLE);
        ext_axi_arready = (ext_axi_state_q == EXT_AXI_IDLE) && (!ext_axi_awvalid);
        ext_axi_wready  = (ext_axi_state_q == EXT_AXI_W) && ext_sram_ready;

        ext_axi_bvalid  = (ext_axi_state_q == EXT_AXI_B);
        ext_axi_bid     = ext_axid_q;
        ext_axi_bresp   = (ext_axoom_q || ext_axerr_q) ? 2'b10 : 2'b00;

        ext_axi_rvalid  = (ext_axi_state_q == EXT_AXI_R_DATA);
        ext_axi_rid     = ext_axid_q;
        ext_axi_rdata   = ext_axoom_q ? 32'h0000_0000 : ext_axi_rdata_q;
        ext_axi_rresp   = (ext_axoom_q || ext_axerr_q) ? 2'b10 : 2'b00;
        ext_axi_rlast   = (ext_beats_q == 8'd0);

        ext_sram_en     = 1'b0;
        ext_sram_we     = 1'b0;
        ext_sram_wstrb  = 4'b0000;
        ext_sram_addr   = ext_axaddr_q[11:2];
        ext_sram_wdata  = ext_axi_wdata;

        if ((ext_axi_state_q == EXT_AXI_W) && ext_axi_wvalid && ext_sram_ready &&
            (!ext_axoom_q) && (ext_axi_wstrb != 4'b0000)) begin
          ext_sram_en    = 1'b1;
          ext_sram_we    = 1'b1;
          ext_sram_wstrb = ext_axi_wstrb;
        end else if ((ext_axi_state_q == EXT_AXI_RD_REQ) && ext_sram_ready && (!ext_axoom_q)) begin
          ext_sram_en    = 1'b1;
          ext_sram_we    = 1'b0;
        end
      end

      always_ff @(posedge clk) begin
        if (rst) begin
          ext_axi_state_q <= EXT_AXI_IDLE;
          ext_axid_q      <= {EXT_AXI_ID_W{1'b0}};
          ext_axlen_q     <= 8'd0;
          ext_axsize_q    <= 3'd2;
          ext_axburst_q   <= 2'b01;
          ext_beats_q     <= 8'd0;
          ext_axoom_q     <= 1'b0;
          ext_axerr_q     <= 1'b0;
        end else begin
          case (ext_axi_state_q)
            EXT_AXI_IDLE: begin
              if (ext_axi_awvalid) begin
                ext_axid_q      <= ext_axi_awid;
                ext_axlen_q     <= ext_axi_awlen;
                ext_axsize_q    <= ext_axi_awsize;
                ext_axburst_q   <= ext_axi_awburst;
                ext_axoom_q     <= (ext_axi_awaddr[31:12] != 20'h60000);
                ext_axerr_q     <= 1'b0;
                ext_axi_state_q <= EXT_AXI_W;
              end else if (ext_axi_arvalid) begin
                ext_axid_q      <= ext_axi_arid;
                ext_axlen_q     <= ext_axi_arlen;
                ext_axsize_q    <= ext_axi_arsize;
                ext_axburst_q   <= ext_axi_arburst;
                ext_beats_q     <= ext_axi_arlen;
                ext_axoom_q     <= (ext_axi_araddr[31:12] != 20'h60000);
                ext_axerr_q     <= 1'b0;
                ext_axi_state_q <= EXT_AXI_RD_REQ;
              end
            end

            EXT_AXI_W: begin
              if (ext_axi_wvalid && ext_sram_ready) begin
                if (ext_axi_wlast) begin
                  ext_axi_state_q <= EXT_AXI_WR_WAIT;
                end
              end
            end

            EXT_AXI_WR_WAIT: begin
              if (ext_sram_ready) begin
                ext_axi_state_q <= EXT_AXI_B;
              end else if (ext_sram_ecc_dbe) begin
                ext_axerr_q <= 1'b1;
              end
            end

            EXT_AXI_B: begin
              if (ext_axi_bready) begin
                ext_axi_state_q <= EXT_AXI_IDLE;
              end
            end

            EXT_AXI_RD_REQ: begin
              if (ext_axoom_q) begin
                ext_axerr_q     <= 1'b1;
                ext_axi_state_q <= EXT_AXI_R_DATA;
              end else if (ext_sram_ready) begin
                ext_axi_state_q <= EXT_AXI_RD_WAIT;
              end
            end

            EXT_AXI_RD_WAIT: begin
              if (ext_sram_rvalid) begin
                ext_axerr_q     <= ext_sram_ecc_dbe;
                ext_axi_state_q <= EXT_AXI_R_DATA;
              end
            end

            EXT_AXI_R_DATA: begin
              if (ext_axi_rready) begin
                if (ext_beats_q == 8'd0) begin
                  ext_axi_state_q <= EXT_AXI_IDLE;
                end else begin
                  ext_beats_q     <= ext_beats_q - 8'd1;
                  ext_axerr_q     <= 1'b0;
                  ext_axi_state_q <= EXT_AXI_RD_REQ;
                end
              end
            end

            default: begin
              ext_axi_state_q <= EXT_AXI_IDLE;
            end
          endcase
        end
      end

      // Pure-datapath payload FFs (unreset for timing closure)
      always_ff @(posedge clk) begin
        if (ext_axi_state_q == EXT_AXI_IDLE) begin
          if (ext_axi_awvalid) begin
            ext_axaddr_q <= ext_axi_awaddr[11:0];
          end else if (ext_axi_arvalid) begin
            ext_axaddr_q <= ext_axi_araddr[11:0];
          end
        end else if ((ext_axi_state_q == EXT_AXI_W) && ext_axi_wvalid && ext_sram_ready &&
                     (!ext_axi_wlast)) begin
          ext_axaddr_q <= axi_next_addr12(ext_axaddr_q, ext_axlen_q, ext_axsize_q, ext_axburst_q);
        end else if ((ext_axi_state_q == EXT_AXI_R_DATA) && ext_axi_rready &&
                     (ext_beats_q != 8'd0)) begin
          ext_axaddr_q <= axi_next_addr12(ext_axaddr_q, ext_axlen_q, ext_axsize_q, ext_axburst_q);
        end

        if ((ext_axi_state_q == EXT_AXI_RD_WAIT) && ext_sram_rvalid) begin
          ext_axi_rdata_q <= ext_sram_rdata;
        end
      end

      /* verilator lint_off UNUSEDSIGNAL */
      logic _unused_ext_axi;
      assign _unused_ext_axi = &{
        1'b0,
        ext_axi_awaddr[1:0],
        ext_axi_awlock,
        ext_axi_awcache,
        ext_axi_awprot,
        ext_axi_awqos,
        ext_axi_araddr[1:0],
        ext_axi_arlock,
        ext_axi_arcache,
        ext_axi_arprot,
        ext_axi_arqos
      };
      /* verilator lint_on UNUSEDSIGNAL */
    end else begin : gen_no_ext_axi
      always_comb begin
        ext_ahb_s2m        = '0;
        ext_ahb_s2m.hready = 1'b1;
        ext_ahb_s2m.hresp  = AHB_RESP_OKAY;
      end
      assign ext_sram_ecc_sbe = 1'b0;
      assign ext_sram_ecc_dbe = 1'b0;
    end
  endgenerate

  // -------------------------------------------------------------------------
  // Fault-Injection Controller (0x4007_0000, Trusted WID 0 only via WPP)
  // -------------------------------------------------------------------------
  assign any_fi_sbe = core_fi_ecc_sbe | code_wmp_sbe | data_wmp_sbe | ext_sram_ecc_sbe;
  assign any_fi_dbe = core_fi_ecc_dbe | code_wmp_dbe | data_wmp_dbe | ext_sram_ecc_dbe;

  magen_v_fi_ctrl u_fi_ctrl (
    .clk               (clk),
    .rst               (rst),
    .apb_m2s_i         (fi_ctrl_m2s),
    .apb_s2m_o         (fi_ctrl_s2m),
    .fi_lockstep_err_i (core_fi_lockstep_err),
    .fi_ecc_dbe_i      (any_fi_dbe),
    .fi_ecc_sbe_i      (any_fi_sbe),
    .fi_regfile_err_i  (1'b0),
    .fi_fsm_err_i      (core_fi_fsm_err | rv_dm_fi_fsm_err | rv_iopmp_fi_fsm_err),
    .fi_irq_o          (fi_ctrl_irq),
    .security_fault_o  (fi_ctrl_sec_fault)
  );

  // -------------------------------------------------------------------------
  // RISC-V JTAG Debug Transport Module (DTM) & Debug Module (DM)
  // -------------------------------------------------------------------------
  generate
    if (DBG_EN) begin : gen_rv_dbg
      logic        dmi_req;
      logic        dmi_wr;
      logic [6:0]  dmi_addr;
      logic [31:0] dmi_wdata;
      logic        dmi_ready;
      logic [31:0] dmi_rdata;
      logic [1:0]  dmi_resp;

      rv_dtm #(
        .IDCODE_VAL (32'h1000_0001)
      ) u_rv_dtm (
        .clk         (clk),
        .rst         (rst),
        .tck_i       (jtag_tck),
        .tms_i       (jtag_tms),
        .tdi_i       (jtag_tdi),
        .trst_n_i    (jtag_trst_n),
        .tdo_o       (jtag_tdo),
        .dmi_req_o   (dmi_req),
        .dmi_wr_o    (dmi_wr),
        .dmi_addr_o  (dmi_addr),
        .dmi_wdata_o (dmi_wdata),
        .dmi_ready_i (dmi_ready),
        .dmi_rdata_i (dmi_rdata),
        .dmi_resp_i  (dmi_resp)
      );

      rv_dm #(
        .FI_HARDEN_EN (FI_HARDEN_EN)
      ) u_rv_dm (
        .clk          (clk),
        .rst          (rst),
        .dmi_req_i    (dmi_req),
        .dmi_wr_i     (dmi_wr),
        .dmi_addr_i   (dmi_addr),
        .dmi_wdata_i  (dmi_wdata),
        .dmi_ready_o  (dmi_ready),
        .dmi_rdata_o  (dmi_rdata),
        .dmi_resp_o   (dmi_resp),
        .core_req_o   (rv_dm_req),
        .core_resp_i  (rv_dm_resp),
        .ahb_m2s_o    (rv_dm_ahb_m2s),
        .ahb_s2m_i    (rv_dm_ahb_s2m),
        .ndmreset_o   (rv_dm_ndmreset),
        .fi_fsm_err_o (rv_dm_fi_fsm_err)
      );
    end else begin : gen_no_soc_dbg
      assign jtag_tdo         = 1'b0;
      assign rv_dm_req        = RV_DM_CORE_REQ_IDLE;
      assign rv_dm_ndmreset   = 1'b0;
      assign rv_dm_fi_fsm_err = 1'b0;
      assign rv_dm_ahb_m2s    = '0;
      /* verilator lint_off UNUSEDSIGNAL */
      logic _unused_no_dbg_rv;
      assign _unused_no_dbg_rv = &{
        1'b0,
        jtag_tck,
        jtag_tms,
        jtag_tdi,
        jtag_trst_n,
        rv_dm_resp,
        rv_dm_ahb_s2m
      };
      /* verilator lint_on UNUSEDSIGNAL */
    end
  endgenerate

  // Register top-level ECC alert outputs to isolate core/FPU ECC logic
  // from top-level boundary timing (u_fi_ctrl latches raw any_fi_*).
  always_ff @(posedge clk) begin
    if (rst) begin
      fi_ecc_sbe_q <= 1'b0;
      fi_ecc_dbe_q <= 1'b0;
    end else begin
      fi_ecc_sbe_q <= any_fi_sbe;
      fi_ecc_dbe_q <= any_fi_dbe;
    end
  end

  // Top-level Fault Outputs
  assign fi_lockstep_err_o = core_fi_lockstep_err;
  assign fi_ecc_sbe_o      = fi_ecc_sbe_q;
  assign fi_ecc_dbe_o      = fi_ecc_dbe_q;
  assign fi_fsm_err_o      = core_fi_fsm_err | rv_dm_fi_fsm_err | rv_iopmp_fi_fsm_err;
  assign security_fault_o  = fi_ctrl_sec_fault;

  /* verilator lint_off UNUSEDSIGNAL */
  logic _unused_soc;
  assign _unused_soc = &{
    1'b0,
    core_sleeping,
    core_lockup,
    core_fi_fault,
    ext_ahb_m2s,
    ext_hsel,
    code_sram_rd_en_unused,
    code_sram_rd_addr_unused,
    syscon_m2s.paddr[31:12],
    syscon_m2s.paddr[1:0],
    syscon_m2s.pprot,
    syscon_m2s.pstrb[3:2]
  };
  /* verilator lint_on UNUSEDSIGNAL */

endmodule
