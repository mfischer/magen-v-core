// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Formal Harness: RISC-V Interrupt Controllers (rv_clint, rv_clic, rv_plic)
//   - rv_clint: timer_irq_o == (mtime >= mtimecmp), sw_irq_o == msip, pstrb.
//   - rv_clic:  level/priority split & arbitration, mintthresh/mintstatus,
//               shv propagation, irq_ack edge clear, byte-wise pstrb.
//   - rv_plic:  source 0 hardwired 0, threshold/enable/priority gating,
//               lowest-ID tie-break, level gateway claim/complete.

module fv_rv_irq #(
  parameter int unsigned CLIC_IRQS = 4,
  parameter int unsigned CLIC_BITS = 4,
  parameter int unsigned PLIC_IRQS = 8,
  parameter int unsigned PLIC_PRIO = 3
) (
  input  logic                  clk,
  input  logic                  in_rst,

  // APB4 inputs
  input  ahb5_pkg::apb_m2s_t    clint_apb_i,
  input  ahb5_pkg::apb_m2s_t    clic_apb_i,
  input  ahb5_pkg::apb_m2s_t    plic_apb_i,

  // CLIC hardware / core inputs
  input  logic                  clic_sw_irq_i,
  input  logic                  clic_timer_irq_i,
  input  logic                  clic_ext_irq_i,
  input  logic [CLIC_IRQS-1:0]  clic_irq_i,
  input  logic [7:0]            mintstatus_mil_i,
  input  logic [7:0]            mintthresh_i,
  input  logic                  irq_ack_i,
  input  logic [11:0]           irq_ack_id_i,

  // PLIC hardware inputs
  input  logic [PLIC_IRQS-1:0]  plic_irq_i
);

  import ahb5_pkg::apb_s2m_t;
  import rv_isa_pkg::RV_CLIC_IRQ_IDLE;
  import rv_isa_pkg::RV_IRQ_MEI;
  import rv_isa_pkg::RV_IRQ_MSI;
  import rv_isa_pkg::RV_IRQ_MTI;
  import rv_isa_pkg::RV_PRIV_M;
  import rv_isa_pkg::rv_clic_irq_t;

  logic f_past_valid = 1'b0;
  always_ff @(posedge clk) f_past_valid <= 1'b1;

  always_comb begin
    if (!f_past_valid) assume(in_rst);
  end

  function automatic logic [31:0] fn_pstrb(
    input logic [31:0] cur_v,
    input logic [31:0] new_v,
    input logic [3:0]  strb
  );
    logic [31:0] res;
    res = cur_v;
    for (int b = 0; b < 4; b = b + 1) begin
      if (strb[b]) res[b*8 +: 8] = new_v[b*8 +: 8];
    end
    return res;
  endfunction

  // =========================================================================
  // Part 1: rv_clint
  // =========================================================================
`ifdef FV_MODE_CLINT
  apb_s2m_t    clint_apb_o;
  logic        clint_sw_irq_o;
  logic        clint_timer_irq_o;
  logic [63:0] clint_mtime_o;

  rv_clint #(
    .MTIME_DIV (1)
  ) u_clint (
    .clk         (clk),
    .rst         (in_rst),
    .apb_m2s_i   (clint_apb_i),
    .apb_s2m_o   (clint_apb_o),
    .sw_irq_o    (clint_sw_irq_o),
    .timer_irq_o (clint_timer_irq_o),
    .mtime_o     (clint_mtime_o)
  );

  logic        sh_msip;
  logic [63:0] sh_mtimecmp;
  logic [63:0] sh_mtime;

  logic clint_wr;
  assign clint_wr = clint_apb_i.psel && clint_apb_i.penable && clint_apb_i.pwrite;

  always_ff @(posedge clk) begin
    if (in_rst) begin
      sh_msip     <= 1'b0;
      sh_mtimecmp <= 64'hFFFF_FFFF_FFFF_FFFF;
      sh_mtime    <= 64'd0;
    end else begin
      logic [63:0] nxt_t;
      nxt_t = sh_mtime + 64'd1;
      if (clint_wr) begin
        case (clint_apb_i.paddr[15:0])
          16'h0000: if (clint_apb_i.pstrb[0]) sh_msip <= clint_apb_i.pwdata[0];
          16'h4000: sh_mtimecmp[31:0]  <= fn_pstrb(sh_mtimecmp[31:0],  clint_apb_i.pwdata, clint_apb_i.pstrb);
          16'h4004: sh_mtimecmp[63:32] <= fn_pstrb(sh_mtimecmp[63:32], clint_apb_i.pwdata, clint_apb_i.pstrb);
          16'hBFF8: nxt_t[31:0]  = fn_pstrb(sh_mtime[31:0],  clint_apb_i.pwdata, clint_apb_i.pstrb);
          16'hBFFC: nxt_t[63:32] = fn_pstrb(sh_mtime[63:32], clint_apb_i.pwdata, clint_apb_i.pstrb);
          default: begin end
        endcase
      end
      sh_mtime <= nxt_t;
    end
  end

`ifndef FV_MODE_COVER
  always_comb begin
    if (f_past_valid) begin
      assert(clint_apb_o.pready);
      assert(!clint_apb_o.pslverr);
      assert(clint_sw_irq_o    == sh_msip);
      assert(clint_mtime_o     == sh_mtime);
      assert(clint_timer_irq_o == (clint_mtime_o >= sh_mtimecmp));
      assert(u_clint.mtimecmp_q == sh_mtimecmp);
      assert(u_clint.msip_q     == sh_msip);

      // APB readback check.
      if (clint_apb_i.psel && !clint_apb_i.pwrite) begin
        case (clint_apb_i.paddr[15:0])
          16'h0000: assert(clint_apb_o.prdata == {31'd0, sh_msip});
          16'h4000: assert(clint_apb_o.prdata == sh_mtimecmp[31:0]);
          16'h4004: assert(clint_apb_o.prdata == sh_mtimecmp[63:32]);
          16'hBFF8: assert(clint_apb_o.prdata == sh_mtime[31:0]);
          16'hBFFC: assert(clint_apb_o.prdata == sh_mtime[63:32]);
          default:  assert(clint_apb_o.prdata == 32'd0);
        endcase
      end
    end
  end

  logic clint_prev_rst;
  always_ff @(posedge clk) clint_prev_rst <= in_rst;
  always @(posedge clk) begin
    if (f_past_valid && clint_prev_rst) begin
      assert(!clint_sw_irq_o);
      assert(!clint_timer_irq_o);
      assert(clint_mtime_o == 64'd0);
      assert(u_clint.mtimecmp_q == 64'hFFFF_FFFF_FFFF_FFFF);
    end
  end
`endif

`ifdef FV_MODE_COVER
  always @(posedge clk) begin
    if (f_past_valid && !in_rst) begin
      cover(clint_timer_irq_o && clint_sw_irq_o);
      cover(!clint_timer_irq_o && (clint_mtime_o > 64'd2));
    end
  end
`endif
`endif // FV_MODE_CLINT

  // =========================================================================
  // Part 2: rv_clic
  // =========================================================================
`ifdef FV_MODE_CLIC
  localparam int unsigned CLIC_TOTAL = CLIC_IRQS + 16;
  localparam logic [7:0]  CLIC_MASK  = 8'hFF << (8 - CLIC_BITS);

`ifdef FV_CLIC_PIPE
  localparam bit CLIC_REG_IN  = 1'b1;
  localparam bit CLIC_REG_OUT = 1'b1;
`else
  localparam bit CLIC_REG_IN  = 1'b0;
  localparam bit CLIC_REG_OUT = 1'b0;
`endif

  apb_s2m_t     clic_apb_o;
  rv_clic_irq_t clic_irq_o;

  rv_clic #(
    .NUM_IRQS   (CLIC_IRQS),
    .INTCTLBITS (CLIC_BITS),
    .REG_IN     (CLIC_REG_IN),
    .REG_OUT    (CLIC_REG_OUT)
  ) u_clic (
    .clk              (clk),
    .rst              (in_rst),
    .apb_m2s_i        (clic_apb_i),
    .apb_s2m_o        (clic_apb_o),
    .sw_irq_i         (clic_sw_irq_i),
    .timer_irq_i      (clic_timer_irq_i),
    .ext_irq_i        (clic_ext_irq_i),
    .irq_i            (clic_irq_i),
    .mintstatus_mil_i (mintstatus_mil_i),
    .mintthresh_i     (mintthresh_i),
    .irq_ack_i        (irq_ack_i),
    .irq_ack_id_i     (irq_ack_id_i),
    .clic_irq_o       (clic_irq_o)
  );

  function automatic logic [15:0] ref_split_ctl(
    input logic [7:0] ctl,
    input logic [3:0] nl
  );
    logic [7:0] lvl, prio;
    case (nl)
      4'd0:    begin lvl = 8'hFF;              prio = ctl;               end
      4'd1:    begin lvl = {ctl[7],   7'h7F};  prio = {ctl[6:0], 1'b1};  end
      4'd2:    begin lvl = {ctl[7:6], 6'h3F};  prio = {ctl[5:0], 2'h3};  end
      4'd3:    begin lvl = {ctl[7:5], 5'h1F};  prio = {ctl[4:0], 3'h7};  end
      4'd4:    begin lvl = {ctl[7:4], 4'hF};   prio = {ctl[3:0], 4'hF};  end
      4'd5:    begin lvl = {ctl[7:3], 3'h7};   prio = {ctl[2:0], 5'h1F}; end
      4'd6:    begin lvl = {ctl[7:2], 2'h3};   prio = {ctl[1:0], 6'h3F}; end
      4'd7:    begin lvl = {ctl[7:1], 1'h1};   prio = {ctl[0],   7'h7F}; end
      4'd8:    begin lvl = ctl;                prio = 8'hFF;             end
      default: begin lvl = 8'hFF;              prio = ctl;               end
    endcase
    return {lvl, prio};
  endfunction

  // Shadow state for CLIC registers + edge tracking.
  logic [CLIC_TOTAL-1:0] clic_hw_raw;
  logic [CLIC_TOTAL-1:0] clic_hw;
  logic [CLIC_TOTAL-1:0] clic_has_hw;
  always_comb begin
    clic_hw_raw = '0;
    clic_has_hw = '0;
    clic_hw_raw[RV_IRQ_MSI] = clic_sw_irq_i;
    clic_hw_raw[RV_IRQ_MTI] = clic_timer_irq_i;
    clic_hw_raw[RV_IRQ_MEI] = clic_ext_irq_i;
    clic_has_hw[RV_IRQ_MSI] = 1'b1;
    clic_has_hw[RV_IRQ_MTI] = 1'b1;
    clic_has_hw[RV_IRQ_MEI] = 1'b1;
    for (int k = 0; k < CLIC_IRQS; k = k + 1) begin
      clic_hw_raw[16 + k] = clic_irq_i[k];
      clic_has_hw[16 + k] = 1'b1;
    end
  end

  generate
    if (CLIC_REG_IN) begin : gen_fv_clic_reg_in
      logic [CLIC_TOTAL-1:0] clic_hw_q;
      always_ff @(posedge clk) begin
        if (in_rst) clic_hw_q <= '0;
        else        clic_hw_q <= clic_hw_raw;
      end
      assign clic_hw = clic_hw_q;
    end else begin : gen_fv_clic_comb_in
      assign clic_hw = clic_hw_raw;
    end
  endgenerate

  logic [3:0]            sh_nlbits;
  logic [CLIC_TOTAL-1:0] sh_hw_prev;
  logic [CLIC_TOTAL-1:0] sh_ip_edge;
  logic [CLIC_TOTAL-1:0] sh_ie;
  logic [1:0]            sh_trig [0:CLIC_TOTAL-1];
  logic [CLIC_TOTAL-1:0] sh_shv;
  logic [7:0]            sh_ctl  [0:CLIC_TOTAL-1];
  logic [CLIC_TOTAL-1:0] sh_eff_ip;

  always_comb begin
    for (int i = 0; i < CLIC_TOTAL; i = i + 1) begin
      if (sh_trig[i][0]) begin
        sh_eff_ip[i] = sh_ip_edge[i];
      end else if (clic_has_hw[i]) begin
        sh_eff_ip[i] = sh_trig[i][1] ? (!clic_hw[i]) : clic_hw[i];
      end else begin
        sh_eff_ip[i] = 1'b0;
      end
    end
  end

  logic        clic_wr;
  logic        clic_is_int;
  logic [13:0] clic_idx;
  assign clic_wr     = clic_apb_i.psel && clic_apb_i.penable && clic_apb_i.pwrite;
  assign clic_is_int = (clic_apb_i.paddr[15:0] >= 16'h1000) &&
                       (clic_apb_i.paddr[15:2] < (14'h0400 + 14'(CLIC_TOTAL)));
  assign clic_idx    = clic_apb_i.paddr[15:2] - 14'h0400;

  always_ff @(posedge clk) begin
    if (in_rst) begin
      sh_nlbits  <= CLIC_BITS[3:0];
      sh_hw_prev <= '0;
      sh_ip_edge <= '0;
      sh_ie      <= '0;
      sh_shv     <= '0;
      for (int i = 0; i < CLIC_TOTAL; i = i + 1) begin
        sh_trig[i] <= 2'b00;
        sh_ctl[i]  <= 8'd0;
      end
    end else begin
      sh_hw_prev <= clic_hw;
      if (clic_wr && (clic_apb_i.paddr[15:0] == 16'h0000) && clic_apb_i.pstrb[0]) begin
        sh_nlbits <= (clic_apb_i.pwdata[4:1] > 4'd8) ? 4'd8 : clic_apb_i.pwdata[4:1];
      end
      for (int i = 0; i < CLIC_TOTAL; i = i + 1) begin
        logic wr_i, ed, nip;
        wr_i = clic_wr && clic_is_int && (clic_idx == 14'(i));
        ed   = 1'b0;
        if (clic_has_hw[i] && sh_trig[i][0]) begin
          ed = sh_trig[i][1] ? ((!clic_hw[i]) && sh_hw_prev[i]) : (clic_hw[i] && (!sh_hw_prev[i]));
        end
        nip = sh_ip_edge[i];
        if (irq_ack_i && (irq_ack_id_i == 12'(i)) && sh_trig[i][0]) nip = 1'b0;
        if (wr_i && clic_apb_i.pstrb[0] && sh_trig[i][0]) nip = clic_apb_i.pwdata[0];
        if (ed) nip = 1'b1;
        sh_ip_edge[i] <= nip;
        if (wr_i && clic_apb_i.pstrb[1]) sh_ie[i] <= clic_apb_i.pwdata[8];
        if (wr_i && clic_apb_i.pstrb[2]) begin
          sh_shv[i]  <= clic_apb_i.pwdata[16];
          sh_trig[i] <= clic_apb_i.pwdata[18:17];
        end
        if (wr_i && clic_apb_i.pstrb[3]) sh_ctl[i] <= clic_apb_i.pwdata[31:24] & CLIC_MASK;
      end
    end
  end

  // Flat reference arbitration oracle (independent of binary tree).
  logic        ref_v;
  logic [7:0]  ref_lvl, ref_prio, ref_thresh;
  logic [11:0] ref_id;
  logic        ref_shv;

  always_comb begin
    ref_v    = 1'b0;
    ref_lvl  = 8'd0;
    ref_prio = 8'd0;
    ref_id   = 12'd0;
    ref_shv  = 1'b0;
    for (int i = 0; i < CLIC_TOTAL; i = i + 1) begin
      if (sh_ie[i] && sh_eff_ip[i]) begin
        logic [15:0] lp;
        logic        win;
        lp  = ref_split_ctl(sh_ctl[i] | (~CLIC_MASK), sh_nlbits);
        win = (!ref_v) ||
              (lp[15:8] > ref_lvl) ||
              ((lp[15:8] == ref_lvl) && (lp[7:0] > ref_prio)) ||
              ((lp[15:8] == ref_lvl) && (lp[7:0] == ref_prio) && (12'(i) > ref_id));
        if (win) begin
          ref_v    = 1'b1;
          ref_lvl  = lp[15:8];
          ref_prio = lp[7:0];
          ref_id   = 12'(i);
          ref_shv  = sh_shv[i];
        end
      end
    end
    ref_thresh = (mintstatus_mil_i > mintthresh_i) ? mintstatus_mil_i : mintthresh_i;
  end

`ifndef FV_MODE_COVER
  // Capture previous cycle irq_ack for edge-clear assertion.
  logic        prev_clic_rst;
  logic        prev_ack;
  logic [11:0] prev_ack_id;
  logic        prev_clic_wr;
  logic        prev_clic_is_int;
  logic [13:0] prev_clic_idx;
  logic [3:0]  prev_clic_pstrb;
  logic [CLIC_TOTAL-1:0] prev_clic_hw;
  logic [CLIC_TOTAL-1:0] prev_clic_hw_prev;
  logic [1:0]  prev_trig [0:CLIC_TOTAL-1];
  logic [CLIC_TOTAL-1:0] prev_ie;
  logic [CLIC_TOTAL-1:0] prev_shv;
  logic [7:0]  prev_ctl  [0:CLIC_TOTAL-1];

  always_ff @(posedge clk) begin
    prev_clic_rst     <= in_rst;
    prev_ack          <= irq_ack_i;
    prev_ack_id       <= irq_ack_id_i;
    prev_clic_wr      <= clic_wr;
    prev_clic_is_int  <= clic_is_int;
    prev_clic_idx     <= clic_idx;
    prev_clic_pstrb   <= clic_apb_i.pstrb;
    prev_clic_hw      <= clic_hw;
    prev_clic_hw_prev <= sh_hw_prev;
    prev_ie           <= u_clic.ie_q;
    prev_shv          <= u_clic.shv_q;
    for (int i = 0; i < CLIC_TOTAL; i = i + 1) begin
      prev_trig[i] <= u_clic.trig_q[i];
      prev_ctl[i]  <= u_clic.ctl_q[i];
    end
  end

  rv_clic_irq_t sh_clic_irq_q;
  always_ff @(posedge clk) begin
    if (in_rst || irq_ack_i || clic_wr) begin
      sh_clic_irq_q <= RV_CLIC_IRQ_IDLE;
    end else begin
      sh_clic_irq_q.valid <= ref_v && (ref_lvl > ref_thresh);
      sh_clic_irq_q.id    <= ref_id;
      sh_clic_irq_q.level <= ref_lvl;
      sh_clic_irq_q.shv   <= ref_shv;
      sh_clic_irq_q.priv  <= RV_PRIV_M;
    end
  end

  always_comb begin
    if (f_past_valid) begin
      assert(clic_apb_o.pready);
      assert(!clic_apb_o.pslverr);
      assert(u_clic.nlbits_q <= 4'd8);
      assert(u_clic.nlbits_q == sh_nlbits);

      if (CLIC_REG_OUT) begin
        // Registered arbitration output matches pipelined shadow oracle, and
        // flushes to IDLE on reset, irq_ack, or APB register writes.
        assert(clic_irq_o == sh_clic_irq_q);
        if (prev_clic_rst || prev_ack || prev_clic_wr) begin
          assert(clic_irq_o == RV_CLIC_IRQ_IDLE);
        end
      end else begin
        // Arbitration output matches flat oracle & threshold gating.
        assert(clic_irq_o.valid == (ref_v && (ref_lvl > ref_thresh)));
        assert(clic_irq_o.id    == ref_id);
        assert(clic_irq_o.level == ref_lvl);
        assert(clic_irq_o.shv   == ref_shv);
        assert(clic_irq_o.priv  == RV_PRIV_M);

        // If valid, winning level strictly exceeds both mintstatus_mil and mintthresh.
        if (clic_irq_o.valid) begin
          assert(clic_irq_o.level > mintstatus_mil_i);
          assert(clic_irq_o.level > mintthresh_i);
        end
      end

      // Readback check for cliccfg / clicinfo.
      if (clic_apb_i.psel && !clic_apb_i.pwrite) begin
        if (clic_apb_i.paddr[15:0] == 16'h0000) begin
          assert(clic_apb_o.prdata[0] == 1'b1);
          assert(clic_apb_o.prdata[4:1] == sh_nlbits);
        end else if (clic_apb_i.paddr[15:0] == 16'h0004) begin
          assert(clic_apb_o.prdata == {7'd0, CLIC_BITS[3:0], 8'h09, CLIC_TOTAL[12:0]});
        end
      end
    end
  end

  always @(posedge clk) begin
    if (f_past_valid && !prev_clic_rst) begin
      // irq_ack clears edge-triggered pending bit when no SW write/new edge occurred.
      for (int i = 0; i < CLIC_TOTAL; i = i + 1) begin
        logic had_edge, had_sw_ip;
        had_edge  = clic_has_hw[i] && prev_trig[i][0] &&
                    (prev_trig[i][1] ? ((!prev_clic_hw[i]) && prev_clic_hw_prev[i])
                                     : (prev_clic_hw[i] && (!prev_clic_hw_prev[i])));
        had_sw_ip = prev_clic_wr && prev_clic_is_int && (prev_clic_idx == 14'(i)) && prev_clic_pstrb[0];
        if (prev_ack && (prev_ack_id == 12'(i)) && prev_trig[i][0] && !had_edge && !had_sw_ip) begin
          assert(!u_clic.ip_edge_q[i]);
        end

        // Byte-wise pstrb isolation: writing byte 0 leaves ie/shv/trig/ctl untouched.
        if (prev_clic_wr && prev_clic_is_int && (prev_clic_idx == 14'(i))) begin
          if (!prev_clic_pstrb[1]) assert(u_clic.ie_q[i]   == prev_ie[i]);
          if (!prev_clic_pstrb[2]) begin
            assert(u_clic.shv_q[i]  == prev_shv[i]);
            assert(u_clic.trig_q[i] == prev_trig[i]);
          end
          if (!prev_clic_pstrb[3]) assert(u_clic.ctl_q[i]  == prev_ctl[i]);
        end
      end
    end
  end
`endif

`ifdef FV_MODE_COVER
  always @(posedge clk) begin
    if (f_past_valid && !in_rst) begin
      cover(clic_irq_o.valid && clic_irq_o.shv && (clic_irq_o.id == 12'd16));
      cover(clic_irq_o.valid && !clic_irq_o.shv && (clic_irq_o.id == RV_IRQ_MTI));
      cover(irq_ack_i && (irq_ack_id_i == 12'd16) && u_clic.trig_q[16][0]);
    end
  end
`endif
`endif // FV_MODE_CLIC

  // =========================================================================
  // Part 3: rv_plic
  // =========================================================================
`ifdef FV_MODE_PLIC
  apb_s2m_t plic_apb_o;
  logic     plic_ext_irq_o;

  rv_plic #(
    .NUM_IRQS  (PLIC_IRQS),
    .PRIO_BITS (PLIC_PRIO)
  ) u_plic (
    .clk       (clk),
    .rst       (in_rst),
    .apb_m2s_i (plic_apb_i),
    .apb_s2m_o (plic_apb_o),
    .irq_i     (plic_irq_i),
    .ext_irq_o (plic_ext_irq_o)
  );

  // Flat reference arbitration oracle for PLIC (lowest ID wins ties).
  logic                 plic_ref_v;
  logic [PLIC_PRIO-1:0] plic_ref_p;
  logic [31:0]          plic_ref_id;

  always_comb begin
    plic_ref_v  = 1'b0;
    plic_ref_p  = '0;
    plic_ref_id = 32'd0;
    for (int s = 1; s <= PLIC_IRQS; s = s + 1) begin
      if (u_plic.pend_q[s] && u_plic.enable_q[s] && (u_plic.prio_q[s] != '0)) begin
        if ((!plic_ref_v) || (u_plic.prio_q[s] > plic_ref_p)) begin
          plic_ref_v  = 1'b1;
          plic_ref_p  = u_plic.prio_q[s];
          plic_ref_id = 32'(s);
        end
      end
    end
  end

`ifndef FV_MODE_COVER
  logic                prev_plic_rst;
  logic                prev_claim;
  logic [31:0]         prev_claim_id;
  logic                prev_comp;
  logic [31:0]         prev_comp_id;
  logic [PLIC_IRQS-1:0] prev_plic_irq;
  logic [PLIC_IRQS:0]  prev_pend;
  logic [PLIC_IRQS:0]  prev_inflight;

  always_ff @(posedge clk) begin
    prev_plic_rst <= in_rst;
    prev_claim    <= plic_apb_i.psel && plic_apb_i.penable && (!plic_apb_i.pwrite) &&
                     (plic_apb_i.paddr[21:0] == 22'h200004) && plic_ext_irq_o;
    prev_claim_id <= u_plic.claim_id;
    prev_comp     <= plic_apb_i.psel && plic_apb_i.penable && plic_apb_i.pwrite &&
                     (plic_apb_i.paddr[21:0] == 22'h200004) && (|plic_apb_i.pstrb);
    prev_comp_id  <= plic_apb_i.pwdata;
    prev_plic_irq <= plic_irq_i;
    prev_pend     <= u_plic.pend_q;
    prev_inflight <= u_plic.in_flight_q;
  end

  always_comb begin
    if (f_past_valid) begin
      assert(plic_apb_o.pready);
      assert(!plic_apb_o.pslverr);

      // Source 0 hardwired to 0.
      assert(!u_plic.pend_q[0]);
      assert(!u_plic.enable_q[0]);
      assert(!u_plic.in_flight_q[0]);

      // Read of pending[0] / enable[0] word always returns bit 0 == 0.
      if (plic_apb_i.psel && !plic_apb_i.pwrite) begin
        if ((plic_apb_i.paddr[21:0] == 22'h001000) || (plic_apb_i.paddr[21:0] == 22'h002000)) begin
          assert(plic_apb_o.prdata[0] == 1'b0);
        end
      end

      // Threshold, enable, nonzero priority, and lowest-ID tie-break match oracle.
      assert(plic_ext_irq_o == (plic_ref_v && (plic_ref_p > u_plic.thresh_q)));
      if (plic_ext_irq_o) begin
        assert(u_plic.claim_id == plic_ref_id);
        assert(u_plic.claim_id != 32'd0);
        assert(u_plic.claim_id <= 32'(PLIC_IRQS));
        assert(plic_ref_p > u_plic.thresh_q);
        for (int s = 1; s <= PLIC_IRQS; s = s + 1) begin
          if (u_plic.claim_id == 32'(s)) begin
            assert(u_plic.prio_q[s] > u_plic.thresh_q);
            assert(u_plic.enable_q[s]);
            assert(u_plic.pend_q[s]);
          end
        end
      end else begin
        assert(u_plic.claim_id == 32'd0);
      end

      // Claim register read returns claim_id.
      if (plic_apb_i.psel && !plic_apb_i.pwrite && (plic_apb_i.paddr[21:0] == 22'h200004)) begin
        assert(plic_apb_o.prdata == u_plic.claim_id);
      end

      // No eligible lower-ID source may share the winning priority or beat it.
      if (plic_ext_irq_o) begin
        for (int s = 1; s <= PLIC_IRQS; s = s + 1) begin
          if (u_plic.pend_q[s] && u_plic.enable_q[s] && (u_plic.prio_q[s] != '0)) begin
            assert(u_plic.prio_q[s] <= plic_ref_p);
            if (u_plic.prio_q[s] == plic_ref_p) begin
              assert(32'(s) >= u_plic.claim_id);
            end
          end
        end
      end
    end
  end

  always @(posedge clk) begin
    if (f_past_valid && !prev_plic_rst) begin
      // Gateway claim/complete transitions for each source 1..PLIC_IRQS.
      for (int s = 1; s <= PLIC_IRQS; s = s + 1) begin
        if (prev_claim && (prev_claim_id == 32'(s))) begin
          assert(!u_plic.pend_q[s]);
          assert(u_plic.in_flight_q[s]);
        end else if (prev_comp && (prev_comp_id == 32'(s))) begin
          assert(!u_plic.in_flight_q[s]);
          if (prev_plic_irq[s - 1]) begin
            assert(u_plic.pend_q[s]);
          end
        end else if (prev_inflight[s]) begin
          // While in-flight without complete, gateway does not re-pend.
          assert(u_plic.in_flight_q[s]);
          assert(u_plic.pend_q[s] == prev_pend[s]);
        end else if (prev_plic_irq[s - 1]) begin
          assert(u_plic.pend_q[s]);
        end
      end
    end
  end
`endif

`ifdef FV_MODE_COVER
  always @(posedge clk) begin
    if (f_past_valid && !in_rst) begin
      // Cover tie-break (two enabled pending sources with same priority, lower ID wins).
      cover(plic_ext_irq_o &&
            u_plic.pend_q[1] && u_plic.enable_q[1] &&
            u_plic.pend_q[2] && u_plic.enable_q[2] &&
            (u_plic.prio_q[1] == u_plic.prio_q[2]) &&
            (u_plic.claim_id == 32'd1));
      // Cover claim handshake.
      cover(plic_apb_i.psel && plic_apb_i.penable && (!plic_apb_i.pwrite) &&
            (plic_apb_i.paddr[21:0] == 22'h200004) && plic_ext_irq_o);
      // Cover complete while source still high re-pending.
      cover(u_plic.in_flight_q[1] && plic_irq_i[0] &&
            plic_apb_i.psel && plic_apb_i.penable && plic_apb_i.pwrite &&
            (plic_apb_i.paddr[21:0] == 22'h200004) && (plic_apb_i.pwdata == 32'd1));
    end
  end
`endif
`endif // FV_MODE_PLIC

endmodule
