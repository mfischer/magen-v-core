// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// AMBA 5 AHB5 Slave to AXI4 Master Bridge:
//   - Supports SINGLE, INCR (arbitrary length via 1-beat AXI4 bursts),
//     INCR4, INCR8, INCR16, WRAP4, WRAP8, WRAP16
//   - Full sub-word byte/halfword/word transfer support (WSTRB + AxSIZE)
//   - Security & Protection mapping:
//       AxPROT[2] = ~HPROT[0]  (1=Instruction, 0=Data)
//       AxPROT[1] = HNONSEC    (1=Non-Secure, 0=Secure)
//       AxPROT[0] = HPROT[1]   (1=Privileged, 0=Unprivileged)
//       AxCACHE   = HPROT[5:2] mapped to AXI4 rules
//       AxLOCK    = HEXCL      (HEXOKAY on EXOKAY)
//   - 2-cycle AMBA AHB5 ERROR response on AXI4 SLVERR / DECERR
//   - Handles AXI4 channel backpressure independently on AW/W/B/AR/R
//   - Handles AHB5 BUSY wait states and early burst termination cleanly
//   - Strict FF-driven HREADY & AXI VALID/READY outputs (zero comb loops)
//
// SV-2012 subset rules:
//   - Active-high synchronous reset (rst) on control/FSM FFs only.
//   - No reset on wide pure-datapath payload FFs.
//   - Explicit default: in all cases, defaults at top of always_comb.
//   - No SV-2017, no modports, no '{...} patterns, no '/' or '%'.

module magen_v_ahb5_to_axi4 #(
  parameter int unsigned AXI_ID_W = 4
) (
  input  logic                  clk,
  input  logic                  rst,

  // AMBA AHB5 Slave Interface
  input  ahb5_pkg::ahb5_m2s_t   ahb_m2s_i,
  input  logic                  hsel_i,
  output ahb5_pkg::ahb5_s2m_t   ahb_s2m_o,

  // AXI4 Master Write Address Channel
  output logic [AXI_ID_W-1:0]   m_axi_awid_o,
  output logic [31:0]           m_axi_awaddr_o,
  output logic [7:0]            m_axi_awlen_o,
  output logic [2:0]            m_axi_awsize_o,
  output logic [1:0]            m_axi_awburst_o,
  output logic                  m_axi_awlock_o,
  output logic [3:0]            m_axi_awcache_o,
  output logic [2:0]            m_axi_awprot_o,
  output logic [3:0]            m_axi_awqos_o,
  output logic                  m_axi_awvalid_o,
  input  logic                  m_axi_awready_i,

  // AXI4 Master Write Data Channel
  output logic [31:0]           m_axi_wdata_o,
  output logic [3:0]            m_axi_wstrb_o,
  output logic                  m_axi_wlast_o,
  output logic                  m_axi_wvalid_o,
  input  logic                  m_axi_wready_i,

  // AXI4 Master Write Response Channel
  input  logic [AXI_ID_W-1:0]   m_axi_bid_i,
  input  logic [1:0]            m_axi_bresp_i,
  input  logic                  m_axi_bvalid_i,
  output logic                  m_axi_bready_o,

  // AXI4 Master Read Address Channel
  output logic [AXI_ID_W-1:0]   m_axi_arid_o,
  output logic [31:0]           m_axi_araddr_o,
  output logic [7:0]            m_axi_arlen_o,
  output logic [2:0]            m_axi_arsize_o,
  output logic [1:0]            m_axi_arburst_o,
  output logic                  m_axi_arlock_o,
  output logic [3:0]            m_axi_arcache_o,
  output logic [2:0]            m_axi_arprot_o,
  output logic [3:0]            m_axi_arqos_o,
  output logic                  m_axi_arvalid_o,
  input  logic                  m_axi_arready_i,

  // AXI4 Master Read Data Channel
  input  logic [AXI_ID_W-1:0]   m_axi_rid_i,
  input  logic [31:0]           m_axi_rdata_i,
  input  logic [1:0]            m_axi_rresp_i,
  input  logic                  m_axi_rlast_i,
  input  logic                  m_axi_rvalid_i,
  output logic                  m_axi_rready_o
);

  import ahb5_pkg::AHB5_S2M_IDLE;
  import ahb5_pkg::AHB_BUSY;
  import ahb5_pkg::AHB_INCR16;
  import ahb5_pkg::AHB_INCR4;
  import ahb5_pkg::AHB_INCR8;
  import ahb5_pkg::AHB_RESP_ERROR;
  import ahb5_pkg::AHB_RESP_OKAY;
  import ahb5_pkg::AHB_SEQ;
  import ahb5_pkg::AHB_WRAP16;
  import ahb5_pkg::AHB_WRAP4;
  import ahb5_pkg::AHB_WRAP8;
  import ahb5_pkg::ahb5_burst_e;
  import ahb5_pkg::ahb5_byte_strobes;
  import ahb5_pkg::ahb5_is_active;
  import ahb5_pkg::ahb5_m2s_t;

  localparam logic [1:0] AXI_BURST_FIXED = 2'b00;
  localparam logic [1:0] AXI_BURST_INCR  = 2'b01;
  localparam logic [1:0] AXI_BURST_WRAP  = 2'b10;

  localparam logic [1:0] AXI_RESP_OKAY   = 2'b00;
  localparam logic [1:0] AXI_RESP_EXOKAY = 2'b01;

  typedef enum logic [3:0] {
    ST_IDLE         = 4'd0,
    ST_RD_ADDR      = 4'd1,
    ST_RD_DATA      = 4'd2,
    ST_RD_BEAT_DONE = 4'd3,
    ST_RD_DRAIN     = 4'd4,
    ST_WR_DATA      = 4'd5,
    ST_WR_BEAT_DONE = 4'd6,
    ST_WR_PAD       = 4'd7,
    ST_WR_RESP      = 4'd8,
    ST_ERR1         = 4'd9,
    ST_ERR2         = 4'd10
  } bridge_state_e;

  bridge_state_e state_q;

  // Control FFs (active-high synchronous reset)
  logic [7:0]  axlen_q;
  logic [2:0]  axsize_q;
  logic [1:0]  axburst_q;
  logic        axlock_q;
  logic [3:0]  axcache_q;
  logic [2:0]  axprot_q;
  logic [3:0]  axid_raw_q;
  logic [3:0]  wstrb_q;
  logic [7:0]  beats_rem_q;
  logic        aw_pending_q;
  logic        w_pending_q;
  logic        rlast_seen_q;
  logic        err_after_drain_q;
  logic        hold_valid_q;
  logic        resp_valid_q;
  logic        hexokay_q;

  // Pure-datapath payload FFs (no reset)
  logic [31:0] addr_q;
  logic [31:0] rdata_q;
  ahb5_m2s_t   hold_m2s_q;

  // Helpers for AHB5 -> AXI4 burst & attribute mapping
  function automatic logic [7:0] map_axlen(input ahb5_burst_e b);
    case (b)
      AHB_WRAP4,
      AHB_INCR4:  return 8'd3;
      AHB_WRAP8,
      AHB_INCR8:  return 8'd7;
      AHB_WRAP16,
      AHB_INCR16: return 8'd15;
      default:    return 8'd0; // SINGLE and unspecified-length INCR
    endcase
  endfunction

  function automatic logic [1:0] map_axburst(input ahb5_burst_e b);
    case (b)
      AHB_WRAP4,
      AHB_WRAP8,
      AHB_WRAP16: return AXI_BURST_WRAP;
      default:    return AXI_BURST_INCR;
    endcase
  endfunction

  function automatic logic [3:0] map_axcache(input logic [3:0] hprot_cache);
    logic mod_en;
    mod_en = hprot_cache[1];
    return {
      (mod_en ? hprot_cache[3] : 1'b0), // [3] Write-Allocate  <- hprot[5]
      (mod_en ? hprot_cache[2] : 1'b0), // [2] Read-Allocate   <- hprot[4]
      hprot_cache[1],                   // [1] Modifiable      <- hprot[3]
      hprot_cache[0]                    // [0] Bufferable      <- hprot[2]
    };
  endfunction

  function automatic logic [2:0] map_axprot(
    input logic [1:0] hprot_prot,
    input logic       hnonsec
  );
    // AxPROT[2] = Instruction(~hprot[0]), AxPROT[1] = Non-Secure(hnonsec), AxPROT[0] = Priv(hprot[1])
    return {~hprot_prot[0], hnonsec, hprot_prot[1]};
  endfunction

  // Size-adapt 4-bit HMASTER to AXI_ID_W cleanly
  logic [AXI_ID_W-1:0] axid_sized;
  generate
    if (AXI_ID_W >= 4) begin : gen_id_ge4
      assign axid_sized = {{(AXI_ID_W-4){1'b0}}, axid_raw_q};
    end else begin : gen_id_lt4
      assign axid_sized = axid_raw_q[AXI_ID_W-1:0];
    end
  endgenerate

  logic ahb_req_active;
  assign ahb_req_active = hsel_i && ahb5_is_active(ahb_m2s_i.htrans);

  // -------------------------------------------------------------------------
  // Strictly Registered / State-Driven Outputs (Zero Combinational Loops)
  // -------------------------------------------------------------------------
  always_comb begin
    ahb_s2m_o = AHB5_S2M_IDLE;

    // AHB5 Slave outputs depend strictly on FFs
    case (state_q)
      ST_IDLE: begin
        ahb_s2m_o.hready  = 1'b1;
        ahb_s2m_o.hresp   = AHB_RESP_OKAY;
        ahb_s2m_o.hrdata  = resp_valid_q ? rdata_q : 32'h0000_0000;
        ahb_s2m_o.hexokay = resp_valid_q ? hexokay_q : 1'b0;
      end
      ST_RD_BEAT_DONE: begin
        ahb_s2m_o.hready  = 1'b1;
        ahb_s2m_o.hresp   = AHB_RESP_OKAY;
        ahb_s2m_o.hrdata  = rdata_q;
        ahb_s2m_o.hexokay = hexokay_q;
      end
      ST_WR_BEAT_DONE: begin
        ahb_s2m_o.hready  = 1'b1;
        ahb_s2m_o.hresp   = AHB_RESP_OKAY;
        ahb_s2m_o.hrdata  = 32'h0000_0000;
        ahb_s2m_o.hexokay = 1'b0;
      end
      ST_ERR1: begin
        ahb_s2m_o.hready  = 1'b0;
        ahb_s2m_o.hresp   = AHB_RESP_ERROR;
        ahb_s2m_o.hrdata  = 32'h0000_0000;
        ahb_s2m_o.hexokay = 1'b0;
      end
      ST_ERR2: begin
        ahb_s2m_o.hready  = 1'b1;
        ahb_s2m_o.hresp   = AHB_RESP_ERROR;
        ahb_s2m_o.hrdata  = 32'h0000_0000;
        ahb_s2m_o.hexokay = 1'b0;
      end
      default: begin
        ahb_s2m_o.hready  = 1'b0;
        ahb_s2m_o.hresp   = AHB_RESP_OKAY;
        ahb_s2m_o.hrdata  = 32'h0000_0000;
        ahb_s2m_o.hexokay = 1'b0;
      end
    endcase

    // AXI4 Master Write Address Channel
    m_axi_awid_o    = axid_sized;
    m_axi_awaddr_o  = addr_q;
    m_axi_awlen_o   = axlen_q;
    m_axi_awsize_o  = axsize_q;
    m_axi_awburst_o = axburst_q;
    m_axi_awlock_o  = axlock_q;
    m_axi_awcache_o = axcache_q;
    m_axi_awprot_o  = axprot_q;
    m_axi_awqos_o   = 4'h0;
    m_axi_awvalid_o = ((state_q == ST_WR_DATA) || (state_q == ST_WR_PAD)) && aw_pending_q;

    // AXI4 Master Write Data Channel
    m_axi_wdata_o   = (state_q == ST_WR_PAD) ? 32'h0000_0000 : ahb_m2s_i.hwdata;
    m_axi_wstrb_o   = (state_q == ST_WR_PAD) ? 4'b0000 : wstrb_q;
    m_axi_wlast_o   = (beats_rem_q == 8'd0);
    m_axi_wvalid_o  = ((state_q == ST_WR_DATA) || (state_q == ST_WR_PAD)) && w_pending_q;

    // AXI4 Master Write Response Channel
    m_axi_bready_o  = (state_q == ST_WR_RESP);

    // AXI4 Master Read Address Channel
    m_axi_arid_o    = axid_sized;
    m_axi_araddr_o  = addr_q;
    m_axi_arlen_o   = axlen_q;
    m_axi_arsize_o  = axsize_q;
    m_axi_arburst_o = axburst_q;
    m_axi_arlock_o  = axlock_q;
    m_axi_arcache_o = axcache_q;
    m_axi_arprot_o  = axprot_q;
    m_axi_arqos_o   = 4'h0;
    m_axi_arvalid_o = (state_q == ST_RD_ADDR);

    // AXI4 Master Read Data Channel
    m_axi_rready_o  = (state_q == ST_RD_DATA) || (state_q == ST_RD_DRAIN);
  end

  // -------------------------------------------------------------------------
  // Sequential Bridge FSM & Capture Logic
  // -------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      state_q           <= ST_IDLE;
      axlen_q           <= 8'd0;
      axsize_q          <= 3'b010;
      axburst_q         <= AXI_BURST_INCR;
      axlock_q          <= 1'b0;
      axcache_q         <= 4'b0000;
      axprot_q          <= 3'b000;
      axid_raw_q        <= 4'd0;
      wstrb_q           <= 4'b0000;
      beats_rem_q       <= 8'd0;
      aw_pending_q      <= 1'b0;
      w_pending_q       <= 1'b0;
      rlast_seen_q      <= 1'b0;
      err_after_drain_q <= 1'b0;
      hold_valid_q      <= 1'b0;
      resp_valid_q      <= 1'b0;
      hexokay_q         <= 1'b0;
    end else begin
      logic [7:0] next_len;
      logic       aw_done_now;
      logic       w_done_now;

      case (state_q)
        ST_IDLE,
        ST_ERR2: begin
          resp_valid_q <= 1'b0;
          if (ahb_req_active) begin
            next_len     = map_axlen(ahb_m2s_i.hburst);
            axlen_q      <= next_len;
            axsize_q     <= ahb_m2s_i.hsize;
            axburst_q    <= map_axburst(ahb_m2s_i.hburst);
            axlock_q     <= ahb_m2s_i.hexcl;
            axcache_q    <= map_axcache(ahb_m2s_i.hprot[5:2]);
            axprot_q     <= map_axprot(ahb_m2s_i.hprot[1:0], ahb_m2s_i.hnonsec);
            axid_raw_q   <= ahb_m2s_i.hmaster;
            wstrb_q      <= ahb5_byte_strobes(ahb_m2s_i.haddr[1:0], ahb_m2s_i.hsize);
            beats_rem_q  <= next_len;
            rlast_seen_q <= 1'b0;

            if (ahb_m2s_i.hwrite) begin
              aw_pending_q <= 1'b1;
              w_pending_q  <= 1'b1;
              state_q      <= ST_WR_DATA;
            end else begin
              state_q      <= ST_RD_ADDR;
            end
          end else begin
            state_q <= ST_IDLE;
          end
        end

        ST_RD_ADDR: begin
          if (m_axi_arready_i) begin
            state_q <= ST_RD_DATA;
          end
        end

        ST_RD_DATA: begin
          if (m_axi_rvalid_i) begin
            rlast_seen_q <= m_axi_rlast_i;
            hexokay_q    <= (m_axi_rresp_i == AXI_RESP_EXOKAY);
            if (m_axi_rresp_i[1]) begin
              // SLVERR (2'b10) or DECERR (2'b11)
              if (m_axi_rlast_i) begin
                state_q <= ST_ERR1;
              end else begin
                err_after_drain_q <= 1'b1;
                hold_valid_q      <= 1'b0;
                state_q           <= ST_RD_DRAIN;
              end
            end else if (beats_rem_q == 8'd0) begin
              resp_valid_q <= 1'b1;
              state_q      <= ST_IDLE;
            end else begin
              state_q <= ST_RD_BEAT_DONE;
            end
          end
        end

        ST_RD_BEAT_DONE: begin
          if (hsel_i && (ahb_m2s_i.htrans == AHB_SEQ)) begin
            beats_rem_q <= beats_rem_q - 8'd1;
            state_q     <= ST_RD_DATA;
          end else if (hsel_i && (ahb_m2s_i.htrans == AHB_BUSY)) begin
            state_q <= ST_RD_BEAT_DONE;
          end else begin
            // Early burst termination via IDLE, deselect, or new NONSEQ
            if (ahb_req_active) begin
              if (!rlast_seen_q) begin
                hold_valid_q      <= 1'b1;
                err_after_drain_q <= 1'b0;
                state_q           <= ST_RD_DRAIN;
              end else begin
                next_len     = map_axlen(ahb_m2s_i.hburst);
                axlen_q      <= next_len;
                axsize_q     <= ahb_m2s_i.hsize;
                axburst_q    <= map_axburst(ahb_m2s_i.hburst);
                axlock_q     <= ahb_m2s_i.hexcl;
                axcache_q    <= map_axcache(ahb_m2s_i.hprot[5:2]);
                axprot_q     <= map_axprot(ahb_m2s_i.hprot[1:0], ahb_m2s_i.hnonsec);
                axid_raw_q   <= ahb_m2s_i.hmaster;
                wstrb_q      <= ahb5_byte_strobes(ahb_m2s_i.haddr[1:0], ahb_m2s_i.hsize);
                beats_rem_q  <= next_len;
                rlast_seen_q <= 1'b0;
                if (ahb_m2s_i.hwrite) begin
                  aw_pending_q <= 1'b1;
                  w_pending_q  <= 1'b1;
                  state_q      <= ST_WR_DATA;
                end else begin
                  state_q      <= ST_RD_ADDR;
                end
              end
            end else if (!rlast_seen_q) begin
              hold_valid_q      <= 1'b0;
              err_after_drain_q <= 1'b0;
              state_q           <= ST_RD_DRAIN;
            end else begin
              state_q <= ST_IDLE;
            end
          end
        end

        ST_RD_DRAIN: begin
          if (m_axi_rvalid_i && m_axi_rlast_i) begin
            if (err_after_drain_q) begin
              err_after_drain_q <= 1'b0;
              state_q           <= ST_ERR1;
            end else if (hold_valid_q) begin
              hold_valid_q <= 1'b0;
              next_len     = map_axlen(hold_m2s_q.hburst);
              axlen_q      <= next_len;
              axsize_q     <= hold_m2s_q.hsize;
              axburst_q    <= map_axburst(hold_m2s_q.hburst);
              axlock_q     <= hold_m2s_q.hexcl;
              axcache_q    <= map_axcache(hold_m2s_q.hprot[5:2]);
              axprot_q     <= map_axprot(hold_m2s_q.hprot[1:0], hold_m2s_q.hnonsec);
              axid_raw_q   <= hold_m2s_q.hmaster;
              wstrb_q      <= ahb5_byte_strobes(hold_m2s_q.haddr[1:0], hold_m2s_q.hsize);
              beats_rem_q  <= next_len;
              rlast_seen_q <= 1'b0;
              if (hold_m2s_q.hwrite) begin
                aw_pending_q <= 1'b1;
                w_pending_q  <= 1'b1;
                state_q      <= ST_WR_DATA;
              end else begin
                state_q      <= ST_RD_ADDR;
              end
            end else begin
              state_q <= ST_IDLE;
            end
          end
        end

        ST_WR_DATA: begin
          aw_done_now = (!aw_pending_q) || m_axi_awready_i;
          w_done_now  = (!w_pending_q)  || m_axi_wready_i;
          if (aw_pending_q && m_axi_awready_i) begin
            aw_pending_q <= 1'b0;
          end
          if (w_pending_q && m_axi_wready_i) begin
            w_pending_q <= 1'b0;
          end
          if (aw_done_now && w_done_now) begin
            if (beats_rem_q == 8'd0) begin
              state_q <= ST_WR_RESP;
            end else begin
              state_q <= ST_WR_BEAT_DONE;
            end
          end
        end

        ST_WR_BEAT_DONE: begin
          if (hsel_i && (ahb_m2s_i.htrans == AHB_SEQ)) begin
            wstrb_q      <= ahb5_byte_strobes(ahb_m2s_i.haddr[1:0], ahb_m2s_i.hsize);
            beats_rem_q  <= beats_rem_q - 8'd1;
            aw_pending_q <= 1'b0;
            w_pending_q  <= 1'b1;
            state_q      <= ST_WR_DATA;
          end else if (hsel_i && (ahb_m2s_i.htrans == AHB_BUSY)) begin
            state_q <= ST_WR_BEAT_DONE;
          end else begin
            // Early termination of fixed-length write burst: pad remaining AXI W beats with WSTRB=0
            if (ahb_req_active) begin
              hold_valid_q <= 1'b1;
            end else begin
              hold_valid_q <= 1'b0;
            end
            beats_rem_q  <= beats_rem_q - 8'd1;
            aw_pending_q <= 1'b0;
            w_pending_q  <= 1'b1;
            state_q      <= ST_WR_PAD;
          end
        end

        ST_WR_PAD: begin
          aw_done_now = (!aw_pending_q) || m_axi_awready_i;
          w_done_now  = (!w_pending_q)  || m_axi_wready_i;
          if (aw_pending_q && m_axi_awready_i) begin
            aw_pending_q <= 1'b0;
          end
          if (w_pending_q && m_axi_wready_i) begin
            if (beats_rem_q == 8'd0) begin
              w_pending_q <= 1'b0;
            end else begin
              beats_rem_q <= beats_rem_q - 8'd1;
              w_pending_q <= 1'b1;
            end
          end
          if (aw_done_now && w_done_now && (beats_rem_q == 8'd0)) begin
            state_q <= ST_WR_RESP;
          end
        end

        ST_WR_RESP: begin
          if (m_axi_bvalid_i) begin
            hexokay_q <= (m_axi_bresp_i == AXI_RESP_EXOKAY);
            if (m_axi_bresp_i[1]) begin
              hold_valid_q <= 1'b0;
              state_q      <= ST_ERR1;
            end else if (hold_valid_q) begin
              hold_valid_q <= 1'b0;
              next_len     = map_axlen(hold_m2s_q.hburst);
              axlen_q      <= next_len;
              axsize_q     <= hold_m2s_q.hsize;
              axburst_q    <= map_axburst(hold_m2s_q.hburst);
              axlock_q     <= hold_m2s_q.hexcl;
              axcache_q    <= map_axcache(hold_m2s_q.hprot[5:2]);
              axprot_q     <= map_axprot(hold_m2s_q.hprot[1:0], hold_m2s_q.hnonsec);
              axid_raw_q   <= hold_m2s_q.hmaster;
              wstrb_q      <= ahb5_byte_strobes(hold_m2s_q.haddr[1:0], hold_m2s_q.hsize);
              beats_rem_q  <= next_len;
              rlast_seen_q <= 1'b0;
              if (hold_m2s_q.hwrite) begin
                aw_pending_q <= 1'b1;
                w_pending_q  <= 1'b1;
                state_q      <= ST_WR_DATA;
              end else begin
                state_q      <= ST_RD_ADDR;
              end
            end else begin
              resp_valid_q <= 1'b1;
              state_q      <= ST_IDLE;
            end
          end
        end

        ST_ERR1: begin
          state_q <= ST_ERR2;
        end

        default: begin
          state_q <= ST_IDLE;
        end
      endcase
    end
  end

  // Pure-datapath payload FFs (no reset)
  always_ff @(posedge clk) begin
    if (((state_q == ST_IDLE) || (state_q == ST_ERR2)) && ahb_req_active) begin
      addr_q <= ahb_m2s_i.haddr;
    end else if ((state_q == ST_RD_BEAT_DONE) &&
                 !(hsel_i && ((ahb_m2s_i.htrans == AHB_SEQ) ||
                              (ahb_m2s_i.htrans == AHB_BUSY)))) begin
      if (ahb_req_active) begin
        if (!rlast_seen_q) begin
          hold_m2s_q <= ahb_m2s_i;
        end else begin
          addr_q <= ahb_m2s_i.haddr;
        end
      end
    end else if ((state_q == ST_WR_BEAT_DONE) &&
                 !(hsel_i && ((ahb_m2s_i.htrans == AHB_SEQ) ||
                              (ahb_m2s_i.htrans == AHB_BUSY)))) begin
      if (ahb_req_active) begin
        hold_m2s_q <= ahb_m2s_i;
      end
    end else if ((state_q == ST_RD_DRAIN) && m_axi_rvalid_i && m_axi_rlast_i &&
                 (!err_after_drain_q) && hold_valid_q) begin
      addr_q <= hold_m2s_q.haddr;
    end else if ((state_q == ST_WR_RESP) && m_axi_bvalid_i &&
                 (!m_axi_bresp_i[1]) && hold_valid_q) begin
      addr_q <= hold_m2s_q.haddr;
    end

    if ((state_q == ST_RD_DATA) && m_axi_rvalid_i) begin
      rdata_q <= m_axi_rdata_i;
    end
  end

`ifdef VERILATOR
  /* verilator lint_off UNUSEDSIGNAL */
  logic _unused_axi_bridge;
  assign _unused_axi_bridge = &{
    1'b0,
    ahb_m2s_i.hmastlock,
    ahb_m2s_i.hprot[6],
    axid_raw_q,
    m_axi_bid_i,
    m_axi_rid_i,
    AXI_BURST_FIXED,
    AXI_RESP_OKAY,
    hold_m2s_q.htrans,
    hold_m2s_q.hmastlock,
    hold_m2s_q.hprot[6],
    hold_m2s_q.hwdata
  };
  /* verilator lint_on UNUSEDSIGNAL */
`endif

endmodule
