// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// RISC-V Platform-Level Interrupt Controller (PLIC) on APB4 (single M-mode target):
//   - Base offset decode on paddr[21:0]:
//       0x000004 + 4*(s-1): priority[s] (s=1..NUM_IRQS, width PRIO_BITS)
//       0x001000 + 4*w:     pending bits (read-only; source 0 hardwired 0)
//       0x002000 + 4*w:     enable bits  (R/W; source 0 hardwired 0)
//       0x200000:           priority threshold (width PRIO_BITS)
//       0x200004:           claim/complete with level gateway
//   - Lowest ID wins priority ties.
//
// SV-2012 subset:
//   - Active-high synchronous reset (rst).
//   - Balanced log2(N) comparator tree for arbitration.
//   - No wildcard imports, no wire, no '{...}, no / or %, default: in case.

module rv_plic #(
  parameter int unsigned NUM_IRQS  = 64,
  parameter int unsigned PRIO_BITS = 3
) (
  input  logic                clk,
  input  logic                rst,

  input  ahb5_pkg::apb_m2s_t  apb_m2s_i,
  output ahb5_pkg::apb_s2m_t  apb_s2m_o,

  input  logic [NUM_IRQS-1:0] irq_i,
  output logic                ext_irq_o
);

  localparam int unsigned TOTAL_SRCS  = NUM_IRQS + 1;
  localparam int unsigned IDX_W       = $clog2((TOTAL_SRCS > 1) ? TOTAL_SRCS : 2);
  localparam int unsigned NUM_WORDS   = (TOTAL_SRCS + 31) >> 5;
  localparam int unsigned TREE_LEAVES = 1 << IDX_W;
  localparam int unsigned TREE_LEVELS = IDX_W;

  localparam logic [21:0] ADDR_THRESHOLD = 22'h200000;
  localparam logic [21:0] ADDR_CLAIM     = 22'h200004;

  logic _unused_apb;
  assign _unused_apb = ^{apb_m2s_i.paddr[31:22], apb_m2s_i.pprot};

  logic apb_wr;
  logic apb_rd;
  logic apb_rd_acc;

  assign apb_wr     = apb_m2s_i.psel && apb_m2s_i.penable && apb_m2s_i.pwrite;
  assign apb_rd     = apb_m2s_i.psel && (!apb_m2s_i.pwrite);
  assign apb_rd_acc = apb_m2s_i.psel && apb_m2s_i.penable && (!apb_m2s_i.pwrite);

  // Address region decode.
  logic [21:0] off;
  logic        is_prio_reg;
  logic        is_pend_reg;
  logic        is_en_reg;
  logic        is_thresh_reg;
  logic        is_claim_reg;
  logic [19:0] prio_idx;
  logic [9:0]  word_idx;

  assign off           = apb_m2s_i.paddr[21:0];
  assign prio_idx      = off[21:2];
  assign word_idx      = off[11:2];
  assign is_prio_reg   = (off >= 22'h000004) && (prio_idx <= 20'(NUM_IRQS));
  assign is_pend_reg   = (off[21:12] == 10'h001) && (word_idx < 10'(NUM_WORDS));
  assign is_en_reg     = (off[21:12] == 10'h002) && (word_idx < 10'(NUM_WORDS));
  assign is_thresh_reg = (off == ADDR_THRESHOLD);
  assign is_claim_reg  = (off == ADDR_CLAIM);

  // Architectural PLIC state (index 0 unused/hardwired 0).
  logic [PRIO_BITS-1:0] prio_q      [0:NUM_IRQS];
  logic [NUM_IRQS:0]    pend_q;
  logic [NUM_IRQS:0]    in_flight_q;
  logic [NUM_IRQS:0]    enable_q;
  logic [PRIO_BITS-1:0] thresh_q;

  // Balanced binary comparator tree (highest priority; lowest ID wins ties).
  logic                 node_valid [0:TREE_LEVELS][0:TREE_LEAVES-1];
  logic [PRIO_BITS-1:0] node_prio  [0:TREE_LEVELS][0:TREE_LEAVES-1];
  logic [31:0]          node_id    [0:TREE_LEVELS][0:TREE_LEAVES-1];

  always_comb begin
    logic a_v;
    logic b_v;
    logic take_b;

    a_v    = 1'b0;
    b_v    = 1'b0;
    take_b = 1'b0;

    for (int i = 0; i < TREE_LEAVES; i = i + 1) begin
      if ((i >= 1) && (i <= NUM_IRQS)) begin
        node_valid[0][i] = pend_q[i] && enable_q[i] && (prio_q[i] != '0);
        node_prio[0][i]  = prio_q[i];
        node_id[0][i]    = 32'(i);
      end else begin
        node_valid[0][i] = 1'b0;
        node_prio[0][i]  = '0;
        node_id[0][i]    = 32'd0;
      end
    end

    for (int lv = 0; lv < TREE_LEVELS; lv = lv + 1) begin
      for (int k = 0; k < TREE_LEAVES; k = k + 1) begin
        node_valid[lv + 1][k] = 1'b0;
        node_prio[lv + 1][k]  = '0;
        node_id[lv + 1][k]    = 32'd0;
      end

      for (int k = 0; k < (TREE_LEAVES >> (lv + 1)); k = k + 1) begin
        a_v = node_valid[lv][2 * k];
        b_v = node_valid[lv][2 * k + 1];

        if (!a_v) begin
          take_b = 1'b1;
        end else if (!b_v) begin
          take_b = 1'b0;
        end else if (node_prio[lv][2 * k + 1] > node_prio[lv][2 * k]) begin
          take_b = 1'b1;
        end else if (node_prio[lv][2 * k + 1] < node_prio[lv][2 * k]) begin
          take_b = 1'b0;
        end else begin
          take_b = (node_id[lv][2 * k + 1] < node_id[lv][2 * k]);
        end

        if (take_b) begin
          node_valid[lv + 1][k] = node_valid[lv][2 * k + 1];
          node_prio[lv + 1][k]  = node_prio[lv][2 * k + 1];
          node_id[lv + 1][k]    = node_id[lv][2 * k + 1];
        end else begin
          node_valid[lv + 1][k] = node_valid[lv][2 * k];
          node_prio[lv + 1][k]  = node_prio[lv][2 * k];
          node_id[lv + 1][k]    = node_id[lv][2 * k];
        end
      end
    end
  end

  logic        claim_valid;
  logic [31:0] claim_id;

  assign claim_valid = node_valid[TREE_LEVELS][0] &&
                       (node_prio[TREE_LEVELS][0] > thresh_q);
  assign claim_id    = claim_valid ? node_id[TREE_LEVELS][0] : 32'd0;
  assign ext_irq_o   = claim_valid;

  // Synchronous register updates and gateway state machine.
  logic [IDX_W-1:0] prio_idx_w;
  assign prio_idx_w = prio_idx[IDX_W-1:0];

  always_ff @(posedge clk) begin
    logic [PRIO_BITS-1:0] cur_p;
    logic [31:0]          comp_id;
    logic                 do_claim;
    logic                 do_complete;
    int                   src_idx;

    if (rst) begin
      for (int s = 0; s <= NUM_IRQS; s = s + 1) begin
        prio_q[s] <= '0;
      end
      pend_q      <= '0;
      in_flight_q <= '0;
      enable_q    <= '0;
      thresh_q    <= '0;
    end else begin
      do_claim    = apb_rd_acc && is_claim_reg && claim_valid;
      do_complete = apb_wr && is_claim_reg && (|apb_m2s_i.pstrb);
      comp_id     = apb_m2s_i.pwdata;

      // Priority writes (byte-strobe aware on PRIO_BITS field).
      if (apb_wr && is_prio_reg) begin
        cur_p = prio_q[prio_idx_w];
        for (int b = 0; b < 4; b = b + 1) begin
          if (apb_m2s_i.pstrb[b]) begin
            for (int bit_i = 0; bit_i < 8; bit_i = bit_i + 1) begin
              if (((b << 3) + bit_i) < PRIO_BITS) begin
                cur_p[(b << 3) + bit_i] = apb_m2s_i.pwdata[(b << 3) + bit_i];
              end
            end
          end
        end
        prio_q[prio_idx_w] <= cur_p;
      end

      // Enable writes (source 0 always 0).
      if (apb_wr && is_en_reg) begin
        for (int b = 0; b < 4; b = b + 1) begin
          if (apb_m2s_i.pstrb[b]) begin
            for (int bit_i = 0; bit_i < 8; bit_i = bit_i + 1) begin
              src_idx = (int'(word_idx) << 5) + (b << 3) + bit_i;
              if ((src_idx >= 1) && (src_idx <= NUM_IRQS)) begin
                enable_q[src_idx] <= apb_m2s_i.pwdata[(b << 3) + bit_i];
              end
            end
          end
        end
      end

      // Threshold write (byte-strobe aware on PRIO_BITS field).
      if (apb_wr && is_thresh_reg) begin
        cur_p = thresh_q;
        for (int b = 0; b < 4; b = b + 1) begin
          if (apb_m2s_i.pstrb[b]) begin
            for (int bit_i = 0; bit_i < 8; bit_i = bit_i + 1) begin
              if (((b << 3) + bit_i) < PRIO_BITS) begin
                cur_p[(b << 3) + bit_i] = apb_m2s_i.pwdata[(b << 3) + bit_i];
              end
            end
          end
        end
        thresh_q <= cur_p;
      end

      // Source 0 hardwired to 0.
      pend_q[0]      <= 1'b0;
      in_flight_q[0] <= 1'b0;
      enable_q[0]    <= 1'b0;

      // Level-sensitive interrupt gateways for sources 1..NUM_IRQS.
      for (int s = 1; s <= NUM_IRQS; s = s + 1) begin
        if (do_claim && (claim_id == 32'(s))) begin
          pend_q[s]      <= 1'b0;
          in_flight_q[s] <= 1'b1;
        end else if (do_complete && (comp_id == 32'(s))) begin
          in_flight_q[s] <= 1'b0;
          if (irq_i[s - 1]) begin
            pend_q[s] <= 1'b1;
          end
        end else if (irq_i[s - 1] && (!in_flight_q[s])) begin
          pend_q[s] <= 1'b1;
        end
      end
    end
  end

  // Combinational APB read path.
  logic [31:0] rdata;
  always_comb begin
    int src_idx;

    src_idx = 0;
    rdata   = 32'd0;
    if (apb_rd) begin
      if (is_prio_reg) begin
        rdata[PRIO_BITS-1:0] = prio_q[prio_idx_w];
      end else if (is_pend_reg) begin
        for (int bit_i = 0; bit_i < 32; bit_i = bit_i + 1) begin
          src_idx = (int'(word_idx) << 5) + bit_i;
          if ((src_idx >= 1) && (src_idx <= NUM_IRQS)) begin
            rdata[bit_i] = pend_q[src_idx];
          end
        end
      end else if (is_en_reg) begin
        for (int bit_i = 0; bit_i < 32; bit_i = bit_i + 1) begin
          src_idx = (int'(word_idx) << 5) + bit_i;
          if ((src_idx >= 1) && (src_idx <= NUM_IRQS)) begin
            rdata[bit_i] = enable_q[src_idx];
          end
        end
      end else if (is_thresh_reg) begin
        rdata[PRIO_BITS-1:0] = thresh_q;
      end else if (is_claim_reg) begin
        rdata = claim_id;
      end
    end
  end

  assign apb_s2m_o.prdata  = rdata;
  assign apb_s2m_o.pready  = 1'b1;
  assign apb_s2m_o.pslverr = 1'b0;

endmodule
