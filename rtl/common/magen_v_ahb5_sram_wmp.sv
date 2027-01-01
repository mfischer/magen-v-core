// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// AHB5-to-SRAM Bridge + World Memory Protection (WMP) Controller.
// Drives an external magen_v_sram_wrapper instance in the SoC top so DPI preload
// hierarchy paths remain stable.
//
// Features:
//   - 0-wait-state pipelined AHB5 reads and writes (1-cycle bubble only on
//     immediate Write->Read hazard; extra 1 cycle for ECC sub-word RMW).
//   - Flat physical addressing.
//   - WMP APB4 register bank (Trusted WID 0 only, pprot[1] == 1'b0):
//       0x00        WMP_CTRL     (RW: [0]=ERR_RESP, [1]=LOCK sticky)
//       0x04        WMP_INFO     (RO: {16'(NUM_BLKS), 8'(BLK_SIZE_KB), 8'(LUT_WORDS)})
//       0x08        WMP_IRQ_EN   (RW: [0]=EN)
//       0x0C        WMP_IRQ_STAT (RW1C: [0]=VIO)
//       0x10        WMP_VIO_ADDR (RO: violating physical address)
//       0x14        WMP_VIO_ATTR (RO: {30'h0, vio_write, vio_wid})
//       0x40+4*i    WMP_BITMAP[i] (RW: 0=WID 0 only, 1=delegated to WID 1)
//       0xFC        DEV_ID       (RO: 32'h4D56_5004)
//   - All blocks default to Trusted WID 0 only (WMP_BITMAP=0) at reset.
//   - WID 1 accesses to WID 0 blocks return HRESP=ERROR (2-cycle AHB5) when
//     WMP_CTRL.ERR_RESP=1, or RAZ/WI when WMP_CTRL.ERR_RESP=0.
//
// SV-2012 subset rules:
//   - Active-high synchronous reset (rst) on control/WMP regs only.
//   - No reset on pure-datapath payload FFs.
//   - Zero combinational loops (AHB5 hready depends strictly on FFs).

module magen_v_ahb5_sram_wmp #(
  parameter int unsigned MEM_KB         = 128,
  parameter int unsigned BLK_SIZE_KB    = 1,
  parameter bit          ECC_EN         = 1'b0,
  parameter bit          RESET_ERR_RESP = 1'b0,
  parameter bit          SDP_EN         = 1'b0
) (
  input  logic                                                         clk,
  input  logic                                                         rst,

  // AHB5 Slave Port
  /* verilator lint_off UNUSEDSIGNAL */
  input  ahb5_pkg::ahb5_m2s_t                                          ahb_m2s_i,
  /* verilator lint_on UNUSEDSIGNAL */
  input  logic                                                         hsel_i,
  output ahb5_pkg::ahb5_s2m_t                                          ahb_s2m_o,

  // SRAM Wrapper Port (connected to magen_v_sram_wrapper in SoC top)
  output logic                                                         sram_en_o,
  output logic                                                         sram_we_o,
  output logic [3:0]                                                   sram_wstrb_o,
  output logic [$clog2(((MEM_KB * 256) > 1) ? (MEM_KB * 256) : 2)-1:0] sram_addr_o,
  output logic [31:0]                                                  sram_wdata_o,
  output logic                                                         sram_rd_en_o,
  output logic [$clog2(((MEM_KB * 256) > 1) ? (MEM_KB * 256) : 2)-1:0] sram_rd_addr_o,
  input  logic [31:0]                                                  sram_rdata_i,
  /* verilator lint_off UNUSEDSIGNAL */
  input  logic                                                         sram_rvalid_i,
  input  logic                                                         sram_ready_i,
  /* verilator lint_on UNUSEDSIGNAL */
  input  logic                                                         sram_ecc_sbe_i,
  input  logic                                                         sram_ecc_dbe_i,

  // WMP APB4 Config Slave Port (Trusted WID 0 only)
  /* verilator lint_off UNUSEDSIGNAL */
  input  ahb5_pkg::apb_m2s_t                                           apb_m2s_i,
  /* verilator lint_on UNUSEDSIGNAL */
  output ahb5_pkg::apb_s2m_t                                           apb_s2m_o,

  // Interrupt & ECC status
  output logic                                                         wmp_irq_o,
  output logic                                                         ecc_sbe_o,
  output logic                                                         ecc_dbe_o
);

  import ahb5_pkg::AHB_RESP_ERROR;
  import ahb5_pkg::AHB_RESP_OKAY;
  import ahb5_pkg::ahb5_byte_strobes;
  import ahb5_pkg::ahb5_is_active;

  localparam logic [31:0] WMP_DEV_ID   = 32'h4D56_5004;
  localparam int unsigned DEPTH_WORDS  = MEM_KB * 256;
  localparam int unsigned ADDR_W       = $clog2((DEPTH_WORDS > 1) ? DEPTH_WORDS : 2);
  localparam int unsigned BLK_BYTES    = BLK_SIZE_KB * 1024;
  localparam int unsigned BLK_ADDR_LSB = $clog2((BLK_BYTES > 1) ? BLK_BYTES : 2);
  localparam int unsigned NUM_BLKS     = MEM_KB >> ((BLK_SIZE_KB > 1) ? $clog2(BLK_SIZE_KB) : 0);
  localparam int unsigned LUT_WORDS    = (NUM_BLKS + 31) >> 5;
  localparam int unsigned BLK_IDX_W    = $clog2((NUM_BLKS > 1) ? NUM_BLKS : 2);
  localparam int unsigned LUT_IDX_W    = $clog2((LUT_WORDS > 1) ? LUT_WORDS : 2);

  // -------------------------------------------------------------------------
  // WMP Configuration & Violation Registers (Trusted WID 0 only APB)
  // -------------------------------------------------------------------------
  logic        ctrl_err_resp_q;
  logic        ctrl_lock_q;
  logic [31:0] bitmap_q [0:LUT_WORDS-1];

  logic        irq_stat_raw_q;
  logic        irq_en_q;
  logic [31:0] vio_addr_q;
  logic        vio_write_q;
  logic        vio_wid_q;

  // APB4 decode
  logic        apb_access;
  logic        apb_trusted_ok;
  logic [11:0] apb_off12;
  logic        apb_wr_ok;
  logic        apb_is_bitmap;
  logic [5:0]  apb_bm_idx;

  assign apb_access     = apb_m2s_i.psel && apb_m2s_i.penable;
  assign apb_trusted_ok = (apb_m2s_i.pprot[1] == 1'b0); // Trusted WID 0 only
  assign apb_off12      = {apb_m2s_i.paddr[11:2], 2'b00};
  assign apb_wr_ok      = apb_access && apb_m2s_i.pwrite && apb_trusted_ok;
  assign apb_is_bitmap  = (apb_off12 >= 12'h040) && (apb_off12 < 12'h0FC);
  assign apb_bm_idx     = apb_off12[7:2] - 6'd16;

  always_comb begin
    apb_s2m_o.pready  = 1'b1;
    apb_s2m_o.pslverr = apb_access && (!apb_trusted_ok);
    apb_s2m_o.prdata  = 32'h0000_0000;

    if (apb_trusted_ok) begin
      if (apb_is_bitmap) begin
        if ({26'd0, apb_bm_idx} < LUT_WORDS) begin
          apb_s2m_o.prdata = bitmap_q[apb_bm_idx[LUT_IDX_W-1:0]];
        end
      end else begin
        case (apb_off12)
          12'h000: apb_s2m_o.prdata = {30'h0, ctrl_lock_q, ctrl_err_resp_q};
          12'h004: apb_s2m_o.prdata = {NUM_BLKS[15:0], BLK_SIZE_KB[7:0], LUT_WORDS[7:0]};
          12'h008: apb_s2m_o.prdata = {31'h0, irq_en_q};
          12'h00C: apb_s2m_o.prdata = {31'h0, irq_stat_raw_q & irq_en_q};
          12'h010: apb_s2m_o.prdata = vio_addr_q;
          12'h014: apb_s2m_o.prdata = {30'h0, vio_write_q, vio_wid_q};
          12'h0FC: apb_s2m_o.prdata = WMP_DEV_ID;
          default: apb_s2m_o.prdata = 32'h0000_0000;
        endcase
      end
    end
  end

  // -------------------------------------------------------------------------
  // AHB5 Transfer Decode & WMP Permission Check
  // -------------------------------------------------------------------------
  logic                 ahb_req_valid;
  logic [BLK_IDX_W-1:0] req_blk_idx;
  logic [4:0]           req_lut_bit;
  logic [LUT_IDX_W-1:0] req_lut_word;
  logic                 req_blk_wid1;
  logic                 req_wmp_vio;

  // Pipelined AHB5 bridge state
  logic              wr_pending_q;
  logic [ADDR_W-1:0] wr_addr_q;
  logic [3:0]        wr_strb_q;
  logic              rmw_wait_q;
  logic              rd_stall_q;
  logic [ADDR_W-1:0] rd_stall_addr_q;
  logic              raz_resp_q;
  logic              err_cyc1_q;
  logic              err_cyc2_q;
  logic              rd_active_q;
  logic              wr_fwd_q;
  logic [31:0]       wr_fwd_data_q; // Unreset pure-datapath payload

  logic              ahb_hready_int;
  logic              wr_starts_rmw_comb;
  logic              sdp_wr_rd_evt;
  logic              sdp_same_addr;
  logic              sdp_can_fwd;
  logic              sdp_can_dual;

  assign ahb_hready_int = ~(rmw_wait_q | rd_stall_q | err_cyc1_q);
  assign ahb_req_valid  = hsel_i && ahb5_is_active(ahb_m2s_i.htrans) && ahb_hready_int;

  assign req_blk_idx = ahb_m2s_i.haddr[BLK_ADDR_LSB +: BLK_IDX_W];

  generate
    if (BLK_IDX_W >= 5) begin : gen_lut_bit_ge5
      assign req_lut_bit = req_blk_idx[4:0];
    end else begin : gen_lut_bit_lt5
      assign req_lut_bit = {{(5-BLK_IDX_W){1'b0}}, req_blk_idx};
    end

    if (LUT_WORDS > 1) begin : gen_lut_word_multi
      assign req_lut_word = req_blk_idx[BLK_IDX_W-1:5];
    end else begin : gen_lut_word_single
      assign req_lut_word = {LUT_IDX_W{1'b0}};
    end
  endgenerate

  assign req_blk_wid1 = bitmap_q[req_lut_word][req_lut_bit];

  // WID 1 (hnonsec=1) accessing a WID 0-only block (req_blk_wid1=0) violates WMP
  assign req_wmp_vio = ahb_req_valid && ahb_m2s_i.hnonsec && (!req_blk_wid1);

  assign wr_starts_rmw_comb = (!rmw_wait_q) && wr_pending_q && ECC_EN &&
                              (wr_strb_q != 4'b1111) && (wr_strb_q != 4'b0000);
  assign sdp_wr_rd_evt      = SDP_EN && (!rmw_wait_q) && wr_pending_q &&
                              ahb_req_valid && (!ahb_m2s_i.hwrite) && (!req_wmp_vio) &&
                              (!wr_starts_rmw_comb);
  assign sdp_same_addr      = (ahb_m2s_i.haddr[ADDR_W+1:2] == wr_addr_q);
  assign sdp_can_fwd        = sdp_wr_rd_evt && sdp_same_addr && (wr_strb_q == 4'b1111);
  assign sdp_can_dual       = sdp_wr_rd_evt && (!sdp_same_addr);

  assign sram_rd_en_o       = sdp_can_dual;
  assign sram_rd_addr_o     = ahb_m2s_i.haddr[ADDR_W+1:2];

  // SRAM Control Mux
  always_comb begin
    sram_en_o    = 1'b0;
    sram_we_o    = 1'b0;
    sram_wstrb_o = 4'b0000;
    sram_addr_o  = {ADDR_W{1'b0}};
    sram_wdata_o = 32'h0000_0000;

    if (rmw_wait_q) begin
      // SRAM is completing cycle 2 of ECC sub-word RMW; keep en_o=0
      sram_en_o = 1'b0;
    end else if (wr_pending_q) begin
      // Execute pending write during AHB5 Data Phase
      sram_en_o    = 1'b1;
      sram_we_o    = 1'b1;
      sram_wstrb_o = wr_strb_q;
      sram_addr_o  = wr_addr_q;
      sram_wdata_o = ahb_m2s_i.hwdata;
    end else if (rd_stall_q) begin
      // Execute buffered Read after Write hazard
      sram_en_o   = 1'b1;
      sram_we_o   = 1'b0;
      sram_addr_o = rd_stall_addr_q;
    end else if (ahb_req_valid && (!ahb_m2s_i.hwrite) && (!req_wmp_vio)) begin
      // 0-wait-state Read launch in AHB5 Address Phase
      sram_en_o   = 1'b1;
      sram_we_o   = 1'b0;
      sram_addr_o = ahb_m2s_i.haddr[ADDR_W+1:2];
    end
  end

  // AHB5 Response Mux
  always_comb begin
    ahb_s2m_o.hready  = ahb_hready_int;
    ahb_s2m_o.hresp   = (err_cyc1_q || err_cyc2_q) ? AHB_RESP_ERROR : AHB_RESP_OKAY;
    ahb_s2m_o.hrdata  = (raz_resp_q || (!rd_active_q)) ? 32'h0000_0000 :
                        (wr_fwd_q ? wr_fwd_data_q : sram_rdata_i);
    ahb_s2m_o.hexokay = 1'b1;
  end

  // -------------------------------------------------------------------------
  // Sequential Bridge & WMP State
  // -------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      ctrl_err_resp_q <= RESET_ERR_RESP;
      ctrl_lock_q     <= 1'b0;
      for (int w = 0; w < LUT_WORDS; w++) begin
        bitmap_q[w] <= 32'h0000_0000; // All blocks Trusted WID 0 only at reset
      end
      irq_stat_raw_q <= 1'b0;
      irq_en_q       <= 1'b1;
      vio_addr_q     <= 32'h0000_0000;
      vio_write_q    <= 1'b0;
      vio_wid_q      <= 1'b0;

      wr_pending_q    <= 1'b0;
      wr_addr_q       <= {ADDR_W{1'b0}};
      wr_strb_q       <= 4'b0000;
      rmw_wait_q      <= 1'b0;
      rd_stall_q      <= 1'b0;
      rd_stall_addr_q <= {ADDR_W{1'b0}};
      raz_resp_q      <= 1'b0;
      err_cyc1_q      <= 1'b0;
      err_cyc2_q      <= 1'b0;
      rd_active_q     <= 1'b0;
      wr_fwd_q        <= 1'b0;
    end else begin
      logic [31:0]          apb_wmask;
      logic                 wr_starts_rmw;
      logic [LUT_IDX_W-1:0] wsel;

      apb_wmask = {
        {8{apb_m2s_i.pstrb[3]}},
        {8{apb_m2s_i.pstrb[2]}},
        {8{apb_m2s_i.pstrb[1]}},
        {8{apb_m2s_i.pstrb[0]}}
      };

      // 1. WMP APB Register Writes
      if (apb_wr_ok) begin
        if (apb_is_bitmap) begin
          if ((!ctrl_lock_q) && ({26'd0, apb_bm_idx} < LUT_WORDS)) begin
            wsel = apb_bm_idx[LUT_IDX_W-1:0];
            bitmap_q[wsel] <= (bitmap_q[wsel] & ~apb_wmask) | (apb_m2s_i.pwdata & apb_wmask);
          end
        end else begin
          case (apb_off12)
            12'h000: begin // WMP_CTRL
              if ((!ctrl_lock_q) && apb_m2s_i.pstrb[0]) begin
                ctrl_err_resp_q <= apb_m2s_i.pwdata[0];
                if (apb_m2s_i.pwdata[1]) begin
                  ctrl_lock_q <= 1'b1;
                end
              end
            end
            12'h008: begin // WMP_IRQ_EN
              if (apb_m2s_i.pstrb[0]) begin
                irq_en_q <= apb_m2s_i.pwdata[0];
              end
            end
            12'h00C: begin // WMP_IRQ_STAT (RW1C)
              if (apb_m2s_i.pstrb[0] && apb_m2s_i.pwdata[0]) begin
                irq_stat_raw_q <= 1'b0;
              end
            end
            default: begin
            end
          endcase
        end
      end

      // 2. WMP Violation Capture
      if (req_wmp_vio) begin
        irq_stat_raw_q <= 1'b1;
        vio_addr_q     <= ahb_m2s_i.haddr;
        vio_write_q    <= ahb_m2s_i.hwrite;
        vio_wid_q      <= ahb_m2s_i.hnonsec;
      end

      // 3. AHB5 Error 2-cycle FSM
      err_cyc2_q <= err_cyc1_q;
      err_cyc1_q <= req_wmp_vio && ctrl_err_resp_q;
      raz_resp_q <= req_wmp_vio && (!ctrl_err_resp_q);

      // 4. Pipelined SRAM Access State
      wr_starts_rmw = wr_starts_rmw_comb;

      if (rmw_wait_q) begin
        rmw_wait_q <= 1'b0;
      end else begin
        rmw_wait_q <= wr_starts_rmw;
      end

      if (!rmw_wait_q) begin
        wr_fwd_q <= sdp_can_fwd;

        if (rd_stall_q) begin
          rd_stall_q  <= 1'b0;
          rd_active_q <= 1'b1;
        end else if (sdp_can_dual || sdp_can_fwd) begin
          rd_active_q <= 1'b1;
        end else begin
          rd_active_q <= ahb_req_valid && (!ahb_m2s_i.hwrite) &&
                         (!req_wmp_vio) && (!wr_pending_q);
        end

        if (ahb_req_valid && ahb_m2s_i.hwrite && (!req_wmp_vio)) begin
          wr_pending_q <= 1'b1;
          wr_addr_q    <= ahb_m2s_i.haddr[ADDR_W+1:2];
          wr_strb_q    <= ahb5_byte_strobes(ahb_m2s_i.haddr[1:0], ahb_m2s_i.hsize);
        end else begin
          wr_pending_q <= 1'b0;
        end

        if (wr_pending_q && ahb_req_valid && (!ahb_m2s_i.hwrite) && (!req_wmp_vio) &&
            (!(sdp_can_dual || sdp_can_fwd))) begin
          rd_stall_q      <= 1'b1;
          rd_stall_addr_q <= ahb_m2s_i.haddr[ADDR_W+1:2];
        end
      end
    end
  end

  // Unreset pure-datapath payload FF for same-address full-word store->load forwarding
  always_ff @(posedge clk) begin
    if (sdp_can_fwd) begin
      wr_fwd_data_q <= ahb_m2s_i.hwdata;
    end
  end

  assign wmp_irq_o = irq_stat_raw_q & irq_en_q;
  assign ecc_sbe_o = sram_ecc_sbe_i;
  assign ecc_dbe_o = sram_ecc_dbe_i;

`ifdef VERILATOR
  /* verilator lint_off UNUSEDSIGNAL */
  logic _unused_wmp_sdp;
  assign _unused_wmp_sdp = &{1'b0, SDP_EN};
  /* verilator lint_on UNUSEDSIGNAL */
`endif

endmodule
