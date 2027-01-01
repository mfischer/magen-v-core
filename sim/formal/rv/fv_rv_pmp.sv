// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Formal Harness: RISC-V Physical Memory Protection (rv_pmp)
// Covers OFF/TOR/NA4/NAPOT matching, lock enforcement, lowest-index priority,
// M/U default policies, debug bypass, Smepmp (MML/MMWP/RLB, M-mode exec-only
// and shared rules), WARL W=1/R=0 coercion, conservative multi-byte boundary
// checks, and SMEPMP_EN=0 illegal CSR behavior.

`ifndef FV_SMEPMP_EN
`define FV_SMEPMP_EN 1
`endif

module fv_rv_pmp #(
  parameter int unsigned NUM_REGIONS = 4,
  parameter bit          SMEPMP_EN   = `FV_SMEPMP_EN
) (
  input  logic                     clk,
  input  logic                     in_rst,

  input  logic                     csr_wr_i,
  input  logic [11:0]              csr_addr_i,
  input  logic [31:0]              csr_wdata_i,

  input  rv_isa_pkg::rv_pmp_req_t  if_req_i,
  input  rv_isa_pkg::rv_pmp_req_t  lsu_req_i
);

  import rv_isa_pkg::CSR_MSECCFG;
  import rv_isa_pkg::CSR_MSECCFGH;
  import rv_isa_pkg::CSR_PMPADDR0;
  import rv_isa_pkg::CSR_PMPADDR15;
  import rv_isa_pkg::CSR_PMPCFG0;
  import rv_isa_pkg::CSR_PMPCFG3;
  import rv_isa_pkg::RV_PRIV_M;
  import rv_isa_pkg::RV_PRIV_U;
  import rv_isa_pkg::rv_pmp_req_t;
  import rv_isa_pkg::rv_pmp_resp_t;

  logic [31:0]  csr_rdata_o;
  logic         csr_illegal_o;
  rv_pmp_resp_t if_resp_o;
  rv_pmp_resp_t lsu_resp_o;

  rv_pmp #(
    .NUM_REGIONS (NUM_REGIONS),
    .SMEPMP_EN   (SMEPMP_EN)
  ) u_dut (
    .clk           (clk),
    .rst           (in_rst),
    .csr_wr_i      (csr_wr_i),
    .csr_addr_i    (csr_addr_i),
    .csr_wdata_i   (csr_wdata_i),
    .csr_rdata_o   (csr_rdata_o),
    .csr_illegal_o (csr_illegal_o),
    .if_req_i      (if_req_i),
    .if_resp_o     (if_resp_o),
    .lsu_req_i     (lsu_req_i),
    .lsu_resp_o    (lsu_resp_o)
  );

  logic f_past_valid = 1'b0;
  always_ff @(posedge clk) f_past_valid <= 1'b1;

  always_comb begin
    if (!f_past_valid) assume(in_rst);
    assume((if_req_i.priv == RV_PRIV_M) || (if_req_i.priv == RV_PRIV_U));
    assume((lsu_req_i.priv == RV_PRIV_M) || (lsu_req_i.priv == RV_PRIV_U));
  end

  // Reference helpers (independent specification model).
  function automatic logic ref_is_smepmp_m_exec(input logic [3:0] lrwx);
    case (lrwx)
      4'b1001, 4'b1010, 4'b1011, 4'b1101: return 1'b1;
      default: return 1'b0;
    endcase
  endfunction

  function automatic logic ref_smepmp_perm(
    input logic [3:0] lrwx,
    input logic       is_m,
    input logic       is_exec,
    input logic       is_write
  );
    logic r, w, x;
    r = 1'b0; w = 1'b0; x = 1'b0;
    case (lrwx)
      4'b0000: begin r = 1'b0;  w = 1'b0;  x = 1'b0;  end
      4'b0001: begin r = 1'b0;  w = 1'b0;  x = !is_m; end
      4'b0010: begin r = 1'b1;  w = is_m;  x = 1'b0;  end
      4'b0011: begin r = 1'b1;  w = 1'b1;  x = 1'b0;  end
      4'b0100: begin r = !is_m; w = 1'b0;  x = 1'b0;  end
      4'b0101: begin r = !is_m; w = 1'b0;  x = !is_m; end
      4'b0110: begin r = !is_m; w = !is_m; x = 1'b0;  end
      4'b0111: begin r = !is_m; w = !is_m; x = !is_m; end
      4'b1000: begin r = 1'b0;  w = 1'b0;  x = 1'b0;  end
      4'b1001: begin r = 1'b0;  w = 1'b0;  x = is_m;  end
      4'b1010: begin r = 1'b0;  w = 1'b0;  x = 1'b1;  end
      4'b1011: begin r = is_m;  w = 1'b0;  x = 1'b1;  end
      4'b1100: begin r = is_m;  w = 1'b0;  x = 1'b0;  end
      4'b1101: begin r = is_m;  w = 1'b0;  x = is_m;  end
      4'b1110: begin r = is_m;  w = is_m;  x = 1'b0;  end
      4'b1111: begin r = 1'b1;  w = 1'b0;  x = 1'b0;  end
      default: begin r = 1'b0;  w = 1'b0;  x = 1'b0;  end
    endcase
    return is_exec ? x : (is_write ? w : r);
  endfunction

  function automatic logic [33:0] ref_len_m1(input logic [1:0] sz);
    case (sz)
      2'd0:    return 34'd0;
      2'd1:    return 34'd1;
      2'd2:    return 34'd3;
      2'd3:    return 34'd7;
      default: return 34'd3;
    endcase
  endfunction

  // Shadow state for CSR lock/sticky/WARL verification.
  logic [7:0]  sh_cfg  [0:NUM_REGIONS-1];
  logic [31:0] sh_addr [0:NUM_REGIONS-1];
  logic        sh_mml;
  logic        sh_mmwp;
  logic        sh_rlb;

  logic sh_any_locked;
  always_comb begin
    sh_any_locked = 1'b0;
    for (int i = 0; i < NUM_REGIONS; i = i + 1) begin
      if (sh_cfg[i][7]) sh_any_locked = 1'b1;
    end
  end

  logic sh_mml_en, sh_mmwp_en, sh_rlb_en;
  assign sh_mml_en  = SMEPMP_EN && sh_mml;
  assign sh_mmwp_en = SMEPMP_EN && sh_mmwp;
  assign sh_rlb_en  = SMEPMP_EN && sh_rlb;

  always_ff @(posedge clk) begin
    if (in_rst) begin
      for (int i = 0; i < NUM_REGIONS; i = i + 1) begin
        sh_cfg[i]  <= 8'd0;
        sh_addr[i] <= 32'd0;
      end
      sh_mml  <= 1'b0;
      sh_mmwp <= 1'b0;
      sh_rlb  <= 1'b0;
    end else if (csr_wr_i) begin
      if ((csr_addr_i >= CSR_PMPCFG0) && (csr_addr_i <= CSR_PMPCFG3)) begin
        logic [4:0] base;
        base = {1'b0, csr_addr_i[1:0], 2'b00};
        for (int b = 0; b < 4; b = b + 1) begin
          if ((int'(base) + b) < NUM_REGIONS) begin
            logic locked;
            logic [7:0] nc;
            logic wr_ok;
            locked = sh_cfg[int'(base) + b][7] && (!sh_rlb_en);
            nc     = {csr_wdata_i[b*8+7], 2'b00, csr_wdata_i[b*8 +: 5]};
            wr_ok  = !locked;
            if (!sh_mml_en) begin
              if ((!nc[0]) && nc[1]) nc[1] = 1'b0;
            end else if (!sh_rlb_en) begin
              if (ref_is_smepmp_m_exec({nc[7], nc[0], nc[1], nc[2]})) wr_ok = 1'b0;
            end
            if (wr_ok) sh_cfg[int'(base) + b] <= nc;
          end
        end
      end else if ((csr_addr_i >= CSR_PMPADDR0) && (csr_addr_i <= CSR_PMPADDR15)) begin
        logic [3:0] idx;
        idx = csr_addr_i[3:0];
        if (int'(idx) < NUM_REGIONS) begin
          logic locked;
          logic next_tor_locked;
          locked = sh_cfg[int'(idx)][7] && (!sh_rlb_en);
          next_tor_locked = 1'b0;
          if ((int'(idx) + 1) < NUM_REGIONS) begin
            next_tor_locked = sh_cfg[int'(idx) + 1][7] &&
                              (sh_cfg[int'(idx) + 1][4:3] == 2'b01) &&
                              (!sh_rlb_en);
          end
          if ((!locked) && (!next_tor_locked)) begin
            sh_addr[int'(idx)] <= csr_wdata_i;
          end
        end
      end else if ((csr_addr_i == CSR_MSECCFG) && SMEPMP_EN) begin
        sh_mml  <= sh_mml  | csr_wdata_i[0];
        sh_mmwp <= sh_mmwp | csr_wdata_i[1];
        if ((!sh_any_locked) || sh_rlb) begin
          sh_rlb <= csr_wdata_i[2];
        end else begin
          sh_rlb <= 1'b0;
        end
      end
    end
  end

  // Independent reference lookup function using shadow state.
  function automatic logic ref_lookup(input rv_pmp_req_t req);
    logic [33:0] first_a, last_a;
    logic [33:0] base_a, top_a, tor_b, tor_t, napot_m;
    logic [31:0] napot_x;
    logic        ev, hit, full;
    logic [3:0]  lrwx;
    logic        is_m;

    first_a = {2'b00, req.addr};
    last_a  = first_a + ref_len_m1(req.size);
    is_m    = (req.priv == RV_PRIV_M);
    hit     = 1'b0;
    full    = 1'b0;
    lrwx    = 4'd0;

    for (int i = 0; i < NUM_REGIONS; i = i + 1) begin
      ev      = 1'b0;
      base_a  = 34'd0;
      top_a   = 34'd0;
      tor_b   = (i == 0) ? 34'd0 : {sh_addr[i-1], 2'b00};
      tor_t   = {sh_addr[i], 2'b00};
      napot_x = sh_addr[i] ^ (sh_addr[i] + 32'd1);
      napot_m = {napot_x, 2'b11};

      case (sh_cfg[i][4:3])
        2'b00: ev = 1'b0;
        2'b01: begin
          if (tor_t > tor_b) begin
            ev = 1'b1; base_a = tor_b; top_a = tor_t - 34'd1;
          end
        end
        2'b10: begin
          ev = 1'b1; base_a = {sh_addr[i], 2'b00}; top_a = {sh_addr[i], 2'b00} | 34'd3;
        end
        2'b11: begin
          ev = 1'b1;
          base_a = {sh_addr[i], 2'b00} & (~napot_m);
          top_a  = base_a | napot_m;
        end
        default: ev = 1'b0;
      endcase

      if (!hit && ev && (first_a <= top_a) && (last_a >= base_a)) begin
        hit  = 1'b1;
        full = (first_a >= base_a) && (last_a <= top_a);
        lrwx = {sh_cfg[i][7], sh_cfg[i][0], sh_cfg[i][1], sh_cfg[i][2]};
      end
    end

    if (req.debug_mode) return 1'b1;
    if (!hit) return is_m ? (!sh_mmwp_en) : 1'b0;
    if (!full) return 1'b0;

    if (!sh_mml_en) begin
      if (is_m && !lrwx[3]) return 1'b1;
      return req.is_exec ? lrwx[0] : (req.is_write ? lrwx[1] : lrwx[2]);
    end else begin
      return ref_smepmp_perm(lrwx, is_m, req.is_exec, req.is_write);
    end
  endfunction

  // Track previous cycle state for sticky/lock/RLB properties.
  logic        prev_rst;
  logic        prev_mml, prev_mmwp, prev_rlb;
  logic        prev_any_locked;
  logic [7:0]  prev_cfg  [0:NUM_REGIONS-1];
  logic [31:0] prev_addr [0:NUM_REGIONS-1];
  logic        prev_wr;
  logic [11:0] prev_csr_addr;
  logic [31:0] prev_csr_wdata;

  always_ff @(posedge clk) begin
    prev_rst        <= in_rst;
    prev_mml        <= u_dut.mseccfg_mml_q;
    prev_mmwp       <= u_dut.mseccfg_mmwp_q;
    prev_rlb        <= u_dut.mseccfg_rlb_q;
    prev_any_locked <= u_dut.any_locked;
    prev_wr         <= csr_wr_i;
    prev_csr_addr   <= csr_addr_i;
    prev_csr_wdata  <= csr_wdata_i;
    for (int i = 0; i < NUM_REGIONS; i = i + 1) begin
      prev_cfg[i]  <= u_dut.pmpcfg_q[i];
      prev_addr[i] <= u_dut.pmpaddr_q[i];
    end
  end

  // Assertions (enabled in prove/bmc modes).
`ifndef FV_MODE_COVER
  // Combinational consistency & full reference equivalence.
  always_comb begin
    if (f_past_valid) begin
      // Complementary allow/fault outputs.
      assert(if_resp_o.fault  == !if_resp_o.allow);
      assert(lsu_resp_o.fault == !lsu_resp_o.allow);

      // Debug mode bypasses PMP unconditionally.
      if (if_req_i.debug_mode)  assert(if_resp_o.allow  && !if_resp_o.fault);
      if (lsu_req_i.debug_mode) assert(lsu_resp_o.allow && !lsu_resp_o.fault);

      // Exact state equivalence with shadow model.
      for (int i = 0; i < NUM_REGIONS; i = i + 1) begin
        assert(u_dut.pmpcfg_q[i]  == sh_cfg[i]);
        assert(u_dut.pmpaddr_q[i] == sh_addr[i]);
        // Reserved bits [6:5] always 0.
        assert(u_dut.pmpcfg_q[i][6:5] == 2'b00);
      end
      assert(u_dut.mseccfg_mml_q  == sh_mml);
      assert(u_dut.mseccfg_mmwp_q == sh_mmwp);
      assert(u_dut.mseccfg_rlb_q  == sh_rlb);

      // Exact lookup equivalence (covers OFF/TOR/NA4/NAPOT, lowest-index win,
      // M/U defaults, Smepmp rules, conservative boundary check).
      assert(if_resp_o.allow  == ref_lookup(if_req_i));
      assert(lsu_resp_o.allow == ref_lookup(lsu_req_i));

      // SMEPMP_EN=0 illegal CSR handling and zeroed active flags.
      if (!SMEPMP_EN) begin
        if ((csr_addr_i == CSR_MSECCFG) || (csr_addr_i == CSR_MSECCFGH)) begin
          assert(csr_illegal_o);
        end else begin
          assert(!csr_illegal_o);
        end
        assert(!u_dut.mml_active && !u_dut.mmwp_active && !u_dut.rlb_active);
      end else begin
        assert(!csr_illegal_o);
        if (csr_addr_i == CSR_MSECCFG) begin
          assert(csr_rdata_o == {29'd0, sh_rlb, sh_mmwp, sh_mml});
        end else if (csr_addr_i == CSR_MSECCFGH) begin
          assert(csr_rdata_o == 32'd0);
        end
      end

      // CSR readback checks for pmpcfg/pmpaddr.
      if ((csr_addr_i >= CSR_PMPCFG0) && (csr_addr_i <= CSR_PMPCFG3)) begin
        logic [4:0] cb;
        cb = {1'b0, csr_addr_i[1:0], 2'b00};
        for (int b = 0; b < 4; b = b + 1) begin
          if ((int'(cb) + b) < NUM_REGIONS) begin
            assert(csr_rdata_o[b*8 +: 8] == sh_cfg[int'(cb) + b]);
          end else begin
            assert(csr_rdata_o[b*8 +: 8] == 8'd0);
          end
        end
      end else if ((csr_addr_i >= CSR_PMPADDR0) && (csr_addr_i <= CSR_PMPADDR15)) begin
        if (int'(csr_addr_i[3:0]) < NUM_REGIONS) begin
          assert(csr_rdata_o == sh_addr[int'(csr_addr_i[3:0])]);
        end else begin
          assert(csr_rdata_o == 32'd0);
        end
      end

      // Explicit boundary check invariant: if first_addr and last_addr straddle
      // the lowest matching region, access MUST fault (when not debug_mode).
      if (!if_req_i.debug_mode) begin
        logic [33:0] fa, la;
        logic found;
        fa = {2'b00, if_req_i.addr};
        la = fa + ref_len_m1(if_req_i.size);
        found = 1'b0;
        for (int i = 0; i < NUM_REGIONS; i = i + 1) begin
          if (!found && u_dut.entry_valid[i] &&
              (fa <= u_dut.entry_top[i]) && (la >= u_dut.entry_base[i])) begin
            found = 1'b1;
            if ((fa < u_dut.entry_base[i]) || (la > u_dut.entry_top[i])) begin
              assert(if_resp_o.fault && !if_resp_o.allow);
            end
          end
        end
      end

      // Explicit U-mode default deny when no region matches.
      if (!lsu_req_i.debug_mode && (lsu_req_i.priv == RV_PRIV_U)) begin
        logic [33:0] fa, la;
        logic any_h;
        fa = {2'b00, lsu_req_i.addr};
        la = fa + ref_len_m1(lsu_req_i.size);
        any_h = 1'b0;
        for (int i = 0; i < NUM_REGIONS; i = i + 1) begin
          if (u_dut.entry_valid[i] &&
              (fa <= u_dut.entry_top[i]) && (la >= u_dut.entry_base[i])) begin
            any_h = 1'b1;
          end
        end
        if (!any_h) assert(lsu_resp_o.fault);
      end
    end
  end

  // Sequential security properties: reset, sticky MML/MMWP, RLB, lock bit, WARL.
  always @(posedge clk) begin
    if (f_past_valid) begin
      if (prev_rst) begin
        assert(!u_dut.mseccfg_mml_q && !u_dut.mseccfg_mmwp_q && !u_dut.mseccfg_rlb_q);
        for (int i = 0; i < NUM_REGIONS; i = i + 1) begin
          assert(u_dut.pmpcfg_q[i]  == 8'd0);
          assert(u_dut.pmpaddr_q[i] == 32'd0);
        end
      end else begin
        // Sticky MML and MMWP cannot clear without reset.
        if (prev_mml)  assert(u_dut.mseccfg_mml_q);
        if (prev_mmwp) assert(u_dut.mseccfg_mmwp_q);

        // RLB cannot transition 0 -> 1 once any region is locked.
        if (SMEPMP_EN && prev_any_locked && !prev_rlb) begin
          assert(!u_dut.mseccfg_rlb_q);
        end

        // Lock enforcement when RLB is not active.
        if (!(SMEPMP_EN && prev_rlb)) begin
          for (int i = 0; i < NUM_REGIONS; i = i + 1) begin
            if (prev_cfg[i][7]) begin
              assert(u_dut.pmpcfg_q[i]  == prev_cfg[i]);
              assert(u_dut.pmpaddr_q[i] == prev_addr[i]);
            end
            // Locked TOR entry i locks pmpaddr[i-1] as well.
            if (((i + 1) < NUM_REGIONS) && prev_cfg[i+1][7] && (prev_cfg[i+1][4:3] == 2'b01)) begin
              assert(u_dut.pmpaddr_q[i] == prev_addr[i]);
            end
          end
        end

        // When MML is inactive, a written entry never stores W=1,R=0.
        if (!(SMEPMP_EN && prev_mml) && prev_wr &&
            (prev_csr_addr >= CSR_PMPCFG0) && (prev_csr_addr <= CSR_PMPCFG3)) begin
          logic [4:0] cb;
          cb = {1'b0, prev_csr_addr[1:0], 2'b00};
          for (int b = 0; b < 4; b = b + 1) begin
            if ((int'(cb) + b) < NUM_REGIONS) begin
              if (!(prev_cfg[int'(cb) + b][7] && !(SMEPMP_EN && prev_rlb))) begin
                assert(!(u_dut.pmpcfg_q[int'(cb) + b][1] && !u_dut.pmpcfg_q[int'(cb) + b][0]));
              end
            end
          end
        end

        // Smepmp M-mode exec-only / shared rule block when MML=1, RLB=0.
        if (SMEPMP_EN && prev_mml && !prev_rlb && prev_wr &&
            (prev_csr_addr >= CSR_PMPCFG0) && (prev_csr_addr <= CSR_PMPCFG3)) begin
          logic [4:0] cb;
          cb = {1'b0, prev_csr_addr[1:0], 2'b00};
          for (int b = 0; b < 4; b = b + 1) begin
            if ((int'(cb) + b) < NUM_REGIONS) begin
              logic [3:0] cand_lrwx;
              cand_lrwx = {prev_csr_wdata[b*8+7], prev_csr_wdata[b*8+0],
                           prev_csr_wdata[b*8+1], prev_csr_wdata[b*8+2]};
              if (ref_is_smepmp_m_exec(cand_lrwx)) begin
                assert(u_dut.pmpcfg_q[int'(cb) + b] == prev_cfg[int'(cb) + b]);
              end
            end
          end
        end
      end
    end
  end
`endif

`ifdef FV_MODE_COVER
  always @(posedge clk) begin
    if (f_past_valid && !in_rst) begin
      // Cover all matching modes (TOR, NA4, NAPOT) hitting on LSU/IF.
      cover((u_dut.pmpcfg_q[0][4:3] == 2'b01) && u_dut.entry_valid[0] && if_resp_o.allow);
      cover((u_dut.pmpcfg_q[0][4:3] == 2'b10) && u_dut.entry_valid[0] && lsu_resp_o.fault);
      cover((u_dut.pmpcfg_q[0][4:3] == 2'b11) && u_dut.entry_valid[0] && lsu_resp_o.allow);

      // Cover lowest-index priority (region 0 and region 1 both overlap).
      cover(u_dut.entry_valid[0] && u_dut.entry_valid[1] &&
            ({2'b00, lsu_req_i.addr} >= u_dut.entry_base[0]) &&
            ({2'b00, lsu_req_i.addr} <= u_dut.entry_top[0])  &&
            ({2'b00, lsu_req_i.addr} >= u_dut.entry_base[1]) &&
            ({2'b00, lsu_req_i.addr} <= u_dut.entry_top[1]));

      // Cover conservative multi-byte straddle fault.
      cover(!lsu_req_i.debug_mode && u_dut.entry_valid[0] &&
            ({2'b00, lsu_req_i.addr} <= u_dut.entry_top[0]) &&
            (({2'b00, lsu_req_i.addr} + ref_len_m1(lsu_req_i.size)) > u_dut.entry_top[0]) &&
            lsu_resp_o.fault);

      // Cover Smepmp MML + MMWP active and M-mode default deny.
      cover(u_dut.mseccfg_mml_q && u_dut.mseccfg_mmwp_q &&
            (lsu_req_i.priv == RV_PRIV_M) && !lsu_req_i.debug_mode && lsu_resp_o.fault);

      // Cover debug bypass overriding a locked denying entry.
      cover(u_dut.pmpcfg_q[0][7] && lsu_req_i.debug_mode && lsu_resp_o.allow);

      // Cover RLB allowing modification of a locked entry.
      cover(u_dut.mseccfg_rlb_q && u_dut.pmpcfg_q[0][7] && prev_wr &&
            (prev_csr_addr == CSR_PMPCFG0) && (u_dut.pmpcfg_q[0] != prev_cfg[0]));
    end
  end
`endif

endmodule
