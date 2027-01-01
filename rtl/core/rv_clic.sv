// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// RISC-V Core-Local Interrupt Controller (CLIC) on APB4 (M-mode):
//   - Base offset decode on paddr[15:0]:
//       0x0000: cliccfg  (nlbits[4:1] R/W clamped to 0..8, nvbits[0]=1 RO)
//       0x0004: clicinfo (RO: num_int=NUM_IRQS+16, version, intctlbits)
//       0x1000 + 4*i: {ctl, attr, ie, ip} byte-addressable with pstrb
//   - Line mapping: 3=sw_irq_i, 7=timer_irq_i, 11=ext_irq_i, 16+k=irq_i[k].
//   - Supports level/edge trigger polarity (attr[2:1]), shv (attr[0]),
//     cliccfg.nlbits level/priority split, mintstatus_mil_i/mintthresh_i
//     arbitration, and clearing edge-triggered pending bits on irq_ack_i.
//   - Optional REG_IN / REG_OUT pipeline stages break external IRQ routing
//     and the log2(N) comparator tree off the core's interrupt/fetch path.
//
// SV-2012 subset:
//   - Active-high synchronous reset (rst).
//   - Balanced log2(N) comparator tree for arbitration.
//   - No wildcard imports, no wire, no '{...}, no / or %, default: in case.

module rv_clic #(
  parameter int unsigned NUM_IRQS   = 64,
  parameter int unsigned INTCTLBITS = 4,
  parameter bit          REG_IN     = 1'b0,
  parameter bit          REG_OUT    = 1'b0
) (
  input  logic                     clk,
  input  logic                     rst,

  input  ahb5_pkg::apb_m2s_t       apb_m2s_i,
  output ahb5_pkg::apb_s2m_t       apb_s2m_o,

  input  logic                     sw_irq_i,
  input  logic                     timer_irq_i,
  input  logic                     ext_irq_i,
  input  logic [NUM_IRQS-1:0]      irq_i,

  input  logic [7:0]               mintstatus_mil_i,
  input  logic [7:0]               mintthresh_i,
  input  logic                     irq_ack_i,
  input  logic [11:0]              irq_ack_id_i,

  output rv_isa_pkg::rv_clic_irq_t clic_irq_o
);

  import rv_isa_pkg::RV_CLIC_IRQ_IDLE;
  import rv_isa_pkg::RV_IRQ_MEI;
  import rv_isa_pkg::RV_IRQ_MSI;
  import rv_isa_pkg::RV_IRQ_MTI;
  import rv_isa_pkg::RV_PRIV_M;
  import rv_isa_pkg::rv_clic_irq_t;

  localparam int unsigned TOTAL_IRQS  = NUM_IRQS + 16;
  localparam int unsigned IDX_W       = $clog2((TOTAL_IRQS > 1) ? TOTAL_IRQS : 2);
  localparam int unsigned TREE_LEAVES = 1 << IDX_W;
  localparam int unsigned TREE_LEVELS = IDX_W;

  localparam logic [15:0] ADDR_CLICCFG  = 16'h0000;
  localparam logic [15:0] ADDR_CLICINFO = 16'h0004;
  localparam logic [7:0]  CLIC_VERSION  = 8'h09;

  localparam int unsigned EFF_CTL_BITS  = (INTCTLBITS > 8) ? 8 : INTCTLBITS;
  localparam logic [7:0]  CTL_IMPL_MASK = 8'hFF << (8 - EFF_CTL_BITS);
  localparam logic [3:0]  NLBITS_RESET  = (EFF_CTL_BITS > 8) ? 4'd8 : EFF_CTL_BITS[3:0];

  logic _unused_apb;
  assign _unused_apb = ^{apb_m2s_i.paddr[31:16], apb_m2s_i.pprot};

  logic apb_wr;
  logic apb_rd;
  logic is_int_reg;
  logic [13:0] int_reg_idx;

  assign apb_wr      = apb_m2s_i.psel && apb_m2s_i.penable && apb_m2s_i.pwrite;
  assign apb_rd      = apb_m2s_i.psel && (!apb_m2s_i.pwrite);
  assign is_int_reg  = (apb_m2s_i.paddr[15:0] >= 16'h1000) &&
                       (apb_m2s_i.paddr[15:2] < (14'h0400 + 14'(TOTAL_IRQS)));
  assign int_reg_idx = apb_m2s_i.paddr[15:2] - 14'h0400;

  // Map hardware interrupt inputs onto unified vector.
  logic [TOTAL_IRQS-1:0] hw_irq_raw;
  logic [TOTAL_IRQS-1:0] hw_irq;
  logic [TOTAL_IRQS-1:0] has_hw_irq;

  always_comb begin
    hw_irq_raw                        = '0;
    has_hw_irq                        = '0;
    hw_irq_raw[RV_IRQ_MSI[IDX_W-1:0]] = sw_irq_i;
    hw_irq_raw[RV_IRQ_MTI[IDX_W-1:0]] = timer_irq_i;
    hw_irq_raw[RV_IRQ_MEI[IDX_W-1:0]] = ext_irq_i;
    has_hw_irq[RV_IRQ_MSI[IDX_W-1:0]] = 1'b1;
    has_hw_irq[RV_IRQ_MTI[IDX_W-1:0]] = 1'b1;
    has_hw_irq[RV_IRQ_MEI[IDX_W-1:0]] = 1'b1;
    for (int k = 0; k < NUM_IRQS; k = k + 1) begin
      hw_irq_raw[16 + k] = irq_i[k];
      has_hw_irq[16 + k] = 1'b1;
    end
  end

  generate
    if (REG_IN) begin : gen_reg_in
      logic [TOTAL_IRQS-1:0] hw_irq_in_q;
      always_ff @(posedge clk) begin
        if (rst) begin
          hw_irq_in_q <= '0;
        end else begin
          hw_irq_in_q <= hw_irq_raw;
        end
      end
      assign hw_irq = hw_irq_in_q;
    end else begin : gen_comb_in
      assign hw_irq = hw_irq_raw;
    end
  endgenerate

  // Architectural CLIC state.
  logic [3:0]            nlbits_q;
  logic [TOTAL_IRQS-1:0] hw_irq_prev_q;
  logic [TOTAL_IRQS-1:0] ip_edge_q;
  logic [TOTAL_IRQS-1:0] ie_q;
  logic [1:0]            trig_q [0:TOTAL_IRQS-1];
  logic [TOTAL_IRQS-1:0] shv_q;
  logic [7:0]            ctl_q  [0:TOTAL_IRQS-1];

  // Effective pending bit per interrupt line (level vs edge).
  logic [TOTAL_IRQS-1:0] eff_ip;
  always_comb begin
    for (int i = 0; i < TOTAL_IRQS; i = i + 1) begin
      if (trig_q[i][0]) begin
        // Edge-triggered: pending comes from latched edge / SW write.
        eff_ip[i] = ip_edge_q[i];
      end else if (has_hw_irq[i]) begin
        // Level-triggered: trig[1]=0 positive level, trig[1]=1 negative level.
        eff_ip[i] = trig_q[i][1] ? (!hw_irq[i]) : hw_irq[i];
      end else begin
        eff_ip[i] = 1'b0;
      end
    end
  end

  // State updates.
  always_ff @(posedge clk) begin
    logic [3:0] new_nlbits;
    logic       edge_det;
    logic       next_ip;
    logic       wr_this;

    if (rst) begin
      nlbits_q      <= NLBITS_RESET;
      hw_irq_prev_q <= '0;
      ip_edge_q     <= '0;
      ie_q          <= '0;
      shv_q         <= '0;
      for (int i = 0; i < TOTAL_IRQS; i = i + 1) begin
        trig_q[i] <= 2'b00;
        ctl_q[i]  <= 8'd0;
      end
    end else begin
      hw_irq_prev_q <= hw_irq;

      if (apb_wr && (apb_m2s_i.paddr[15:0] == ADDR_CLICCFG) && apb_m2s_i.pstrb[0]) begin
        new_nlbits = apb_m2s_i.pwdata[4:1];
        nlbits_q   <= (new_nlbits > 4'd8) ? 4'd8 : new_nlbits;
      end

      for (int i = 0; i < TOTAL_IRQS; i = i + 1) begin
        wr_this  = apb_wr && is_int_reg && (int_reg_idx == 14'(i));
        edge_det = 1'b0;
        if (has_hw_irq[i] && trig_q[i][0]) begin
          if (trig_q[i][1]) begin
            edge_det = (!hw_irq[i]) && hw_irq_prev_q[i];
          end else begin
            edge_det = hw_irq[i] && (!hw_irq_prev_q[i]);
          end
        end

        // Pending update for edge-triggered interrupts.
        next_ip = ip_edge_q[i];
        if (irq_ack_i && (irq_ack_id_i == 12'(i)) && trig_q[i][0]) begin
          next_ip = 1'b0;
        end
        if (wr_this && apb_m2s_i.pstrb[0] && trig_q[i][0]) begin
          next_ip = apb_m2s_i.pwdata[0];
        end
        if (edge_det) begin
          next_ip = 1'b1;
        end
        ip_edge_q[i] <= next_ip;

        if (wr_this && apb_m2s_i.pstrb[1]) begin
          ie_q[i] <= apb_m2s_i.pwdata[8];
        end
        if (wr_this && apb_m2s_i.pstrb[2]) begin
          shv_q[i]  <= apb_m2s_i.pwdata[16];
          trig_q[i] <= apb_m2s_i.pwdata[18:17];
        end
        if (wr_this && apb_m2s_i.pstrb[3]) begin
          ctl_q[i] <= apb_m2s_i.pwdata[31:24] & CTL_IMPL_MASK;
        end
      end
    end
  end

  // Helper: extract level field from full_ctl based on nlbits (root only).
  function automatic logic [7:0] extract_lvl(
    input logic [7:0] full_ctl,
    input logic [3:0] nlbits
  );
    logic [7:0] lvl;
    case (nlbits)
      4'd0:    lvl = 8'hFF;
      4'd1:    lvl = {full_ctl[7],   7'h7F};
      4'd2:    lvl = {full_ctl[7:6], 6'h3F};
      4'd3:    lvl = {full_ctl[7:5], 5'h1F};
      4'd4:    lvl = {full_ctl[7:4], 4'hF};
      4'd5:    lvl = {full_ctl[7:3], 3'h7};
      4'd6:    lvl = {full_ctl[7:2], 2'h3};
      4'd7:    lvl = {full_ctl[7:1], 1'h1};
      4'd8:    lvl = full_ctl;
      default: lvl = 8'hFF;
    endcase
    return lvl;
  endfunction

  // Balanced binary comparator tree for highest (ctl, id).
  // Ordering on (lvl, prio) matches unsigned ctl_q[i] for every nlbits 0..8,
  // and right-subtree IDs strictly exceed left-subtree IDs on ties.
  logic        node_valid [0:TREE_LEVELS][0:TREE_LEAVES-1];
  logic [7:0]  node_ctl   [0:TREE_LEVELS][0:TREE_LEAVES-1];
  logic [11:0] node_id    [0:TREE_LEVELS][0:TREE_LEAVES-1];
  logic        node_shv   [0:TREE_LEVELS][0:TREE_LEAVES-1];

  always_comb begin
    logic a_v;
    logic b_v;
    logic take_b;

    a_v    = 1'b0;
    b_v    = 1'b0;
    take_b = 1'b0;

    for (int i = 0; i < TREE_LEAVES; i = i + 1) begin
      if (i < TOTAL_IRQS) begin
        node_valid[0][i] = ie_q[i] && eff_ip[i];
        node_ctl[0][i]   = ctl_q[i];
        node_id[0][i]    = 12'(i);
        node_shv[0][i]   = shv_q[i];
      end else begin
        node_valid[0][i] = 1'b0;
        node_ctl[0][i]   = 8'd0;
        node_id[0][i]    = 12'd0;
        node_shv[0][i]   = 1'b0;
      end
    end

    for (int lv = 0; lv < TREE_LEVELS; lv = lv + 1) begin
      for (int k = 0; k < TREE_LEAVES; k = k + 1) begin
        node_valid[lv + 1][k] = 1'b0;
        node_ctl[lv + 1][k]   = 8'd0;
        node_id[lv + 1][k]    = 12'd0;
        node_shv[lv + 1][k]   = 1'b0;
      end

      for (int k = 0; k < (TREE_LEAVES >> (lv + 1)); k = k + 1) begin
        a_v    = node_valid[lv][2 * k];
        b_v    = node_valid[lv][2 * k + 1];
        take_b = (!a_v) || (b_v && (node_ctl[lv][2 * k + 1] >= node_ctl[lv][2 * k]));

        if (take_b) begin
          node_valid[lv + 1][k] = node_valid[lv][2 * k + 1];
          node_ctl[lv + 1][k]   = node_ctl[lv][2 * k + 1];
          node_id[lv + 1][k]    = node_id[lv][2 * k + 1];
          node_shv[lv + 1][k]   = node_shv[lv][2 * k + 1];
        end else begin
          node_valid[lv + 1][k] = node_valid[lv][2 * k];
          node_ctl[lv + 1][k]   = node_ctl[lv][2 * k];
          node_id[lv + 1][k]    = node_id[lv][2 * k];
          node_shv[lv + 1][k]   = node_shv[lv][2 * k];
        end
      end
    end
  end

  // Final level split and arbitration against mintstatus_mil_i / mintthresh_i.
  logic       win_valid;
  logic [7:0] win_lvl;
  logic [7:0] eff_thresh;

  assign win_valid  = node_valid[TREE_LEVELS][0];
  assign win_lvl    = win_valid ? extract_lvl(node_ctl[TREE_LEVELS][0] | (~CTL_IMPL_MASK), nlbits_q)
                                : 8'd0;
  assign eff_thresh = (mintstatus_mil_i > mintthresh_i) ? mintstatus_mil_i : mintthresh_i;

  rv_clic_irq_t clic_irq_comb;

  always_comb begin
    clic_irq_comb.valid = win_valid && (win_lvl > eff_thresh);
    clic_irq_comb.id    = win_valid ? node_id[TREE_LEVELS][0] : 12'd0;
    clic_irq_comb.level = win_lvl;
    clic_irq_comb.shv   = win_valid ? node_shv[TREE_LEVELS][0] : 1'b0;
    clic_irq_comb.priv  = RV_PRIV_M;
  end

  generate
    if (REG_OUT) begin : gen_reg_out
      rv_clic_irq_t clic_irq_q;
      // Flush on ack or APB write so edge acks and SW disables never present
      // a stale interrupt on the following cycle.
      always_ff @(posedge clk) begin
        if (rst || irq_ack_i || apb_wr) begin
          clic_irq_q <= RV_CLIC_IRQ_IDLE;
        end else begin
          clic_irq_q <= clic_irq_comb;
        end
      end
      assign clic_irq_o = clic_irq_q;
    end else begin : gen_comb_out
      assign clic_irq_o = clic_irq_comb;
    end
  endgenerate

  // Combinational APB read path.
  logic [31:0] rdata;
  always_comb begin
    logic [7:0]       full_ctl;
    logic [7:0]       attr_byte;
    logic [IDX_W-1:0] r_idx;

    rdata     = 32'd0;
    full_ctl  = 8'd0;
    attr_byte = 8'd0;
    r_idx     = int_reg_idx[IDX_W-1:0];

    if (apb_rd) begin
      if (apb_m2s_i.paddr[15:0] == ADDR_CLICCFG) begin
        rdata = {24'd0, 1'b0, 2'b00, nlbits_q, 1'b1};
      end else if (apb_m2s_i.paddr[15:0] == ADDR_CLICINFO) begin
        rdata = {7'd0, INTCTLBITS[3:0], CLIC_VERSION, TOTAL_IRQS[12:0]};
      end else if (is_int_reg) begin
        full_ctl  = ctl_q[r_idx] | (~CTL_IMPL_MASK);
        attr_byte = {2'b11, 3'b000, trig_q[r_idx], shv_q[r_idx]};
        rdata     = {full_ctl, attr_byte, 7'd0, ie_q[r_idx], 7'd0, eff_ip[r_idx]};
      end
    end
  end

  assign apb_s2m_o.prdata  = rdata;
  assign apb_s2m_o.pready  = 1'b1;
  assign apb_s2m_o.pslverr = 1'b0;

endmodule
