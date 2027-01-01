// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// MCY Formal Check Harness for rv_pmp (default NUM_REGIONS=8, SMEPMP_EN=1).

module test_fm (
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

  localparam int unsigned NUM_REGIONS = 4;

  logic f_past_valid = 1'b0;
  always_ff @(posedge clk) f_past_valid <= 1'b1;

  always_comb begin
    if (!f_past_valid) assume(in_rst);
    assume((if_req_i.priv == RV_PRIV_M) || (if_req_i.priv == RV_PRIV_U));
    assume((lsu_req_i.priv == RV_PRIV_M) || (lsu_req_i.priv == RV_PRIV_U));
  end

  logic [31:0]  csr_rdata_o;
  logic         csr_illegal_o;
  rv_pmp_resp_t if_resp_o;
  rv_pmp_resp_t lsu_resp_o;

  rv_pmp u_dut (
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

  function automatic logic ref_is_m_exec(input logic [3:0] lrwx);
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

  logic [7:0]  sh_cfg  [0:NUM_REGIONS-1];
  logic [31:0] sh_addr [0:NUM_REGIONS-1];
  logic        sh_mml, sh_mmwp, sh_rlb;
  logic        sh_any_locked;

  always_comb begin
    sh_any_locked = 1'b0;
    for (int i = 0; i < NUM_REGIONS; i = i + 1) begin
      if (sh_cfg[i][7]) sh_any_locked = 1'b1;
    end
  end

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
            logic locked, wr_ok;
            logic [7:0] nc;
            locked = sh_cfg[int'(base) + b][7] && (!sh_rlb);
            nc     = {csr_wdata_i[b*8+7], 2'b00, csr_wdata_i[b*8 +: 5]};
            wr_ok  = !locked;
            if (!sh_mml) begin
              if ((!nc[0]) && nc[1]) nc[1] = 1'b0;
            end else if (!sh_rlb) begin
              if (ref_is_m_exec({nc[7], nc[0], nc[1], nc[2]})) wr_ok = 1'b0;
            end
            if (wr_ok) sh_cfg[int'(base) + b] <= nc;
          end
        end
      end else if ((csr_addr_i >= CSR_PMPADDR0) && (csr_addr_i <= CSR_PMPADDR15)) begin
        logic [3:0] idx;
        idx = csr_addr_i[3:0];
        if (int'(idx) < NUM_REGIONS) begin
          logic locked, next_tor_locked;
          locked = sh_cfg[int'(idx)][7] && (!sh_rlb);
          next_tor_locked = 1'b0;
          if ((int'(idx) + 1) < NUM_REGIONS) begin
            next_tor_locked = sh_cfg[int'(idx) + 1][7] &&
                              (sh_cfg[int'(idx) + 1][4:3] == 2'b01) &&
                              (!sh_rlb);
          end
          if ((!locked) && (!next_tor_locked)) sh_addr[int'(idx)] <= csr_wdata_i;
        end
      end else if (csr_addr_i == CSR_MSECCFG) begin
        sh_mml  <= sh_mml  | csr_wdata_i[0];
        sh_mmwp <= sh_mmwp | csr_wdata_i[1];
        if ((!sh_any_locked) || sh_rlb) sh_rlb <= csr_wdata_i[2];
        else sh_rlb <= 1'b0;
      end
    end
  end

  function automatic logic ref_lookup(input rv_pmp_req_t req);
    logic [33:0] first_a, last_a, base_a, top_a, tor_b, tor_t, napot_m;
    logic [31:0] napot_x;
    logic        ev, hit, full, is_m;
    logic [3:0]  lrwx;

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
        2'b01: if (tor_t > tor_b) begin ev = 1'b1; base_a = tor_b; top_a = tor_t - 34'd1; end
        2'b10: begin ev = 1'b1; base_a = {sh_addr[i], 2'b00}; top_a = {sh_addr[i], 2'b00} | 34'd3; end
        2'b11: begin ev = 1'b1; base_a = {sh_addr[i], 2'b00} & (~napot_m); top_a = base_a | napot_m; end
        default: ev = 1'b0;
      endcase

      if (!hit && ev && (first_a <= top_a) && (last_a >= base_a)) begin
        hit  = 1'b1;
        full = (first_a >= base_a) && (last_a <= top_a);
        lrwx = {sh_cfg[i][7], sh_cfg[i][0], sh_cfg[i][1], sh_cfg[i][2]};
      end
    end

    if (req.debug_mode) return 1'b1;
    if (!hit) return is_m ? (!sh_mmwp) : 1'b0;
    if (!full) return 1'b0;

    if (!sh_mml) begin
      if (is_m && !lrwx[3]) return 1'b1;
      return req.is_exec ? lrwx[0] : (req.is_write ? lrwx[1] : lrwx[2]);
    end
    return ref_smepmp_perm(lrwx, is_m, req.is_exec, req.is_write);
  endfunction

  logic [31:0] exp_rdata;
  logic [4:0]  cb;

  always_comb begin
    exp_rdata = 32'd0;
    cb        = 5'd0;
    if (f_past_valid) begin
      if ((csr_addr_i >= CSR_PMPCFG0) && (csr_addr_i <= CSR_PMPCFG3)) begin
        cb = {1'b0, csr_addr_i[1:0], 2'b00};
        for (int b = 0; b < 4; b = b + 1) begin
          if ((int'(cb) + b) < NUM_REGIONS) exp_rdata[b*8 +: 8] = sh_cfg[int'(cb) + b];
        end
      end else if ((csr_addr_i >= CSR_PMPADDR0) && (csr_addr_i <= CSR_PMPADDR15)) begin
        if (int'(csr_addr_i[3:0]) < NUM_REGIONS) exp_rdata = sh_addr[int'(csr_addr_i[3:0])];
      end else if (csr_addr_i == CSR_MSECCFG) begin
        exp_rdata = {29'd0, sh_rlb, sh_mmwp, sh_mml};
      end

      assert(!csr_illegal_o);
      assert(csr_rdata_o == exp_rdata);
      assert(if_resp_o.allow  == ref_lookup(if_req_i));
      assert(if_resp_o.fault  == !if_resp_o.allow);
      assert(lsu_resp_o.allow == ref_lookup(lsu_req_i));
      assert(lsu_resp_o.fault == !lsu_resp_o.allow);
    end
  end

endmodule
