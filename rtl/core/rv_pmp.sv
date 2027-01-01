// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// RISC-V Physical Memory Protection (PMP) unit with optional Smepmp extension.
// Supports OFF, TOR, NA4, and NAPOT address matching, lock bit enforcement,
// lowest-index priority, conservative multi-byte boundary checking, and Smepmp
// mseccfg (MML, MMWP, RLB) rule-locking and shared M/U access policies.
//
// SV-2012 subset:
//   - Active-high synchronous reset (rst).
//   - Parallel region comparators for single-cycle combinational lookup.
//   - No wildcard imports, no wire, no '{...}, no / or %, default: in case.

module rv_pmp #(
  parameter int unsigned NUM_REGIONS = 8,
  parameter bit          SMEPMP_EN   = 1'b1
) (
  input  logic                     clk,
  input  logic                     rst,

  input  logic                     csr_wr_i,
  input  logic [11:0]              csr_addr_i,
  input  logic [31:0]              csr_wdata_i,
  output logic [31:0]              csr_rdata_o,
  output logic                     csr_illegal_o,

  input  rv_isa_pkg::rv_pmp_req_t  if_req_i,
  output rv_isa_pkg::rv_pmp_resp_t if_resp_o,

  input  rv_isa_pkg::rv_pmp_req_t  lsu_req_i,
  output rv_isa_pkg::rv_pmp_resp_t lsu_resp_o
);

  import rv_isa_pkg::CSR_MSECCFG;
  import rv_isa_pkg::CSR_MSECCFGH;
  import rv_isa_pkg::CSR_PMPADDR0;
  import rv_isa_pkg::CSR_PMPADDR15;
  import rv_isa_pkg::CSR_PMPCFG0;
  import rv_isa_pkg::CSR_PMPCFG3;
  import rv_isa_pkg::RV_PRIV_M;
  import rv_isa_pkg::rv_pmp_req_t;
  import rv_isa_pkg::rv_pmp_resp_t;

  localparam int unsigned EFF_REGIONS = (NUM_REGIONS > 16) ? 16 :
                                        ((NUM_REGIONS > 0) ? NUM_REGIONS : 1);

  localparam logic [1:0] PMP_A_OFF   = 2'b00;
  localparam logic [1:0] PMP_A_TOR   = 2'b01;
  localparam logic [1:0] PMP_A_NA4   = 2'b10;
  localparam logic [1:0] PMP_A_NAPOT = 2'b11;

  // Architectural PMP state (up to 16 entries stored in EFF_REGIONS slots).
  logic [7:0]  pmpcfg_q  [0:EFF_REGIONS-1];
  logic [31:0] pmpaddr_q [0:EFF_REGIONS-1];

  // Smepmp mseccfg bits.
  logic mseccfg_mml_q;
  logic mseccfg_mmwp_q;
  logic mseccfg_rlb_q;

  logic mml_active;
  logic mmwp_active;
  logic rlb_active;
  assign mml_active  = SMEPMP_EN && mseccfg_mml_q;
  assign mmwp_active = SMEPMP_EN && mseccfg_mmwp_q;
  assign rlb_active  = SMEPMP_EN && mseccfg_rlb_q;

  logic any_locked;
  always_comb begin
    any_locked = 1'b0;
    for (int i = 0; i < EFF_REGIONS; i = i + 1) begin
      if (pmpcfg_q[i][7]) begin
        any_locked = 1'b1;
      end
    end
  end

  // Helper: check if Smepmp MML encoding grants M-mode execute permission.
  // Argument bit order is {L, R, W, X}.
  function automatic logic is_smepmp_m_exec(input logic [3:0] lrwx);
    case (lrwx)
      4'b1001,
      4'b1010,
      4'b1011,
      4'b1101: return 1'b1;
      default: return 1'b0;
    endcase
  endfunction

  // Helper: compute access permission from matching PMP entry.
  // Argument bit order for lrwx is {L, R, W, X}.
  function automatic logic eval_entry_perm(
    input logic [3:0] lrwx,
    input logic       is_m_mode,
    input logic       is_exec,
    input logic       is_write,
    input logic       mml_en
  );
    logic cfg_l;
    logic cfg_r;
    logic cfg_w;
    logic cfg_x;
    logic req_r;
    logic req_w;
    logic req_x;
    logic allow_r;
    logic allow_w;
    logic allow_x;

    cfg_l   = lrwx[3];
    cfg_r   = lrwx[2];
    cfg_w   = lrwx[1];
    cfg_x   = lrwx[0];
    req_x   = is_exec;
    req_w   = (!is_exec) && is_write;
    req_r   = (!is_exec) && (!is_write);
    allow_r = 1'b0;
    allow_w = 1'b0;
    allow_x = 1'b0;

    if (!mml_en) begin
      if (is_m_mode && !cfg_l) begin
        return 1'b1;
      end
      allow_r = cfg_r;
      allow_w = cfg_w;
      allow_x = cfg_x;
    end else begin
      // Smepmp Table 1 permission decode when mseccfg.MML == 1.
      case (lrwx)
        4'b0000: begin allow_r = 1'b0;       allow_w = 1'b0;       allow_x = 1'b0;       end
        4'b0001: begin allow_r = 1'b0;       allow_w = 1'b0;       allow_x = !is_m_mode; end
        4'b0010: begin allow_r = 1'b1;       allow_w = is_m_mode;  allow_x = 1'b0;       end
        4'b0011: begin allow_r = 1'b1;       allow_w = 1'b1;       allow_x = 1'b0;       end
        4'b0100: begin allow_r = !is_m_mode; allow_w = 1'b0;       allow_x = 1'b0;       end
        4'b0101: begin allow_r = !is_m_mode; allow_w = 1'b0;       allow_x = !is_m_mode; end
        4'b0110: begin allow_r = !is_m_mode; allow_w = !is_m_mode; allow_x = 1'b0;       end
        4'b0111: begin allow_r = !is_m_mode; allow_w = !is_m_mode; allow_x = !is_m_mode; end
        4'b1000: begin allow_r = 1'b0;       allow_w = 1'b0;       allow_x = 1'b0;       end
        4'b1001: begin allow_r = 1'b0;       allow_w = 1'b0;       allow_x = is_m_mode;  end
        4'b1010: begin allow_r = 1'b0;       allow_w = 1'b0;       allow_x = 1'b1;       end
        4'b1011: begin allow_r = is_m_mode;  allow_w = 1'b0;       allow_x = 1'b1;       end
        4'b1100: begin allow_r = is_m_mode;  allow_w = 1'b0;       allow_x = 1'b0;       end
        4'b1101: begin allow_r = is_m_mode;  allow_w = 1'b0;       allow_x = is_m_mode;  end
        4'b1110: begin allow_r = is_m_mode;  allow_w = is_m_mode;  allow_x = 1'b0;       end
        4'b1111: begin allow_r = 1'b1;       allow_w = 1'b0;       allow_x = 1'b0;       end
        default: begin allow_r = 1'b0;       allow_w = 1'b0;       allow_x = 1'b0;       end
      endcase
    end

    if (req_x) begin
      return allow_x;
    end else if (req_w) begin
      return allow_w;
    end else if (req_r) begin
      return allow_r;
    end else begin
      return 1'b0;
    end
  endfunction

  // Helper: map 2-bit transfer size encoding to (bytes - 1).
  function automatic logic [33:0] size_to_len_m1(input logic [1:0] sz);
    case (sz)
      2'd0:    return 34'd0;
      2'd1:    return 34'd1;
      2'd2:    return 34'd3;
      2'd3:    return 34'd7;
      default: return 34'd3;
    endcase
  endfunction

  // Precompute 34-bit inclusive [base, top] ranges for all entries.
  logic        entry_valid [0:EFF_REGIONS-1];
  logic [33:0] entry_base  [0:EFF_REGIONS-1];
  logic [33:0] entry_top   [0:EFF_REGIONS-1];

  always_comb begin
    logic [33:0] tor_base;
    logic [33:0] tor_top_excl;
    logic [31:0] napot_xor;
    logic [33:0] napot_mask;

    for (int i = 0; i < EFF_REGIONS; i = i + 1) begin
      entry_valid[i] = 1'b0;
      entry_base[i]  = 34'd0;
      entry_top[i]   = 34'd0;
      tor_base       = (i == 0) ? 34'd0 : {pmpaddr_q[i - 1], 2'b00};
      tor_top_excl   = {pmpaddr_q[i], 2'b00};
      napot_xor      = pmpaddr_q[i] ^ (pmpaddr_q[i] + 32'd1);
      napot_mask     = {napot_xor, 2'b11};

      case (pmpcfg_q[i][4:3])
        PMP_A_OFF: begin
          entry_valid[i] = 1'b0;
        end
        PMP_A_TOR: begin
          if (tor_top_excl > tor_base) begin
            entry_valid[i] = 1'b1;
            entry_base[i]  = tor_base;
            entry_top[i]   = tor_top_excl - 34'd1;
          end else begin
            entry_valid[i] = 1'b0;
          end
        end
        PMP_A_NA4: begin
          entry_valid[i] = 1'b1;
          entry_base[i]  = {pmpaddr_q[i], 2'b00};
          entry_top[i]   = {pmpaddr_q[i], 2'b00} | 34'd3;
        end
        PMP_A_NAPOT: begin
          entry_valid[i] = 1'b1;
          entry_base[i]  = {pmpaddr_q[i], 2'b00} & (~napot_mask);
          entry_top[i]   = ({pmpaddr_q[i], 2'b00} & (~napot_mask)) | napot_mask;
        end
        default: begin
          entry_valid[i] = 1'b0;
        end
      endcase
    end
  end

  // Combinational lookup for IF port.
  always_comb begin
    logic [33:0] first_addr;
    logic [33:0] last_addr;
    logic        is_m_mode;
    logic        hit;
    logic        match_all;
    logic [3:0]  hit_lrwx;
    logic        allow;

    first_addr = {2'b00, if_req_i.addr};
    last_addr  = first_addr + size_to_len_m1(if_req_i.size);
    is_m_mode  = (if_req_i.priv == RV_PRIV_M);
    hit        = 1'b0;
    match_all  = 1'b0;
    hit_lrwx   = 4'd0;

    for (int i = 0; i < EFF_REGIONS; i = i + 1) begin
      if (!hit && entry_valid[i]) begin
        if ((first_addr <= entry_top[i]) && (last_addr >= entry_base[i])) begin
          hit       = 1'b1;
          match_all = (first_addr >= entry_base[i]) && (last_addr <= entry_top[i]);
          hit_lrwx  = {pmpcfg_q[i][7], pmpcfg_q[i][0], pmpcfg_q[i][1], pmpcfg_q[i][2]};
        end
      end
    end

    if (if_req_i.debug_mode) begin
      allow = 1'b1;
    end else if (hit) begin
      if (!match_all) begin
        allow = 1'b0;
      end else begin
        allow = eval_entry_perm(hit_lrwx, is_m_mode,
                                if_req_i.is_exec, if_req_i.is_write, mml_active);
      end
    end else begin
      if (is_m_mode) begin
        allow = !mmwp_active;
      end else begin
        allow = 1'b0;
      end
    end

    if_resp_o.allow = allow;
    if_resp_o.fault = !allow;
  end

  // Combinational lookup for LSU port.
  always_comb begin
    logic [33:0] first_addr;
    logic [33:0] last_addr;
    logic        is_m_mode;
    logic        hit;
    logic        match_all;
    logic [3:0]  hit_lrwx;
    logic        allow;

    first_addr = {2'b00, lsu_req_i.addr};
    last_addr  = first_addr + size_to_len_m1(lsu_req_i.size);
    is_m_mode  = (lsu_req_i.priv == RV_PRIV_M);
    hit        = 1'b0;
    match_all  = 1'b0;
    hit_lrwx   = 4'd0;

    for (int i = 0; i < EFF_REGIONS; i = i + 1) begin
      if (!hit && entry_valid[i]) begin
        if ((first_addr <= entry_top[i]) && (last_addr >= entry_base[i])) begin
          hit       = 1'b1;
          match_all = (first_addr >= entry_base[i]) && (last_addr <= entry_top[i]);
          hit_lrwx  = {pmpcfg_q[i][7], pmpcfg_q[i][0], pmpcfg_q[i][1], pmpcfg_q[i][2]};
        end
      end
    end

    if (lsu_req_i.debug_mode) begin
      allow = 1'b1;
    end else if (hit) begin
      if (!match_all) begin
        allow = 1'b0;
      end else begin
        allow = eval_entry_perm(hit_lrwx, is_m_mode,
                                lsu_req_i.is_exec, lsu_req_i.is_write, mml_active);
      end
    end else begin
      if (is_m_mode) begin
        allow = !mmwp_active;
      end else begin
        allow = 1'b0;
      end
    end

    lsu_resp_o.allow = allow;
    lsu_resp_o.fault = !allow;
  end

  // CSR readback and legality decode.
  logic is_pmpcfg_addr;
  logic is_pmpaddr_addr;
  logic is_mseccfg_addr;
  logic is_mseccfgh_addr;

  assign is_pmpcfg_addr   = (csr_addr_i >= CSR_PMPCFG0) && (csr_addr_i <= CSR_PMPCFG3);
  assign is_pmpaddr_addr  = (csr_addr_i >= CSR_PMPADDR0) && (csr_addr_i <= CSR_PMPADDR15);
  assign is_mseccfg_addr  = (csr_addr_i == CSR_MSECCFG);
  assign is_mseccfgh_addr = (csr_addr_i == CSR_MSECCFGH);

  always_comb begin
    logic [3:0] addr_idx;
    logic [4:0] cfg_base;

    csr_rdata_o   = 32'd0;
    csr_illegal_o = 1'b0;
    addr_idx      = csr_addr_i[3:0];
    cfg_base      = {1'b0, csr_addr_i[1:0], 2'b00};

    if (is_pmpcfg_addr) begin
      for (int b = 0; b < 4; b = b + 1) begin
        if (int'(cfg_base) + b < EFF_REGIONS) begin
          csr_rdata_o[b * 8 +: 8] = pmpcfg_q[int'(cfg_base) + b];
        end
      end
    end else if (is_pmpaddr_addr) begin
      if (int'(addr_idx) < EFF_REGIONS) begin
        csr_rdata_o = pmpaddr_q[int'(addr_idx)];
      end
    end else if (is_mseccfg_addr) begin
      if (SMEPMP_EN) begin
        csr_rdata_o = {29'd0, mseccfg_rlb_q, mseccfg_mmwp_q, mseccfg_mml_q};
      end else begin
        csr_illegal_o = 1'b1;
      end
    end else if (is_mseccfgh_addr) begin
      if (SMEPMP_EN) begin
        csr_rdata_o = 32'd0;
      end else begin
        csr_illegal_o = 1'b1;
      end
    end
  end

  // Synchronous CSR writes with lock and Smepmp rule-locking checks.
  always_ff @(posedge clk) begin
    logic [4:0] cfg_base;
    logic [3:0] addr_idx;
    logic [7:0] new_cfg;
    logic       entry_locked;
    logic       next_tor_locked;
    logic       allow_cfg_wr;
    logic       allow_addr_wr;

    if (rst) begin
      for (int i = 0; i < EFF_REGIONS; i = i + 1) begin
        pmpcfg_q[i]  <= 8'd0;
        pmpaddr_q[i] <= 32'd0;
      end
      mseccfg_mml_q  <= 1'b0;
      mseccfg_mmwp_q <= 1'b0;
      mseccfg_rlb_q  <= 1'b0;
    end else if (csr_wr_i) begin
      cfg_base = {1'b0, csr_addr_i[1:0], 2'b00};
      addr_idx = csr_addr_i[3:0];

      if (is_pmpcfg_addr) begin
        for (int b = 0; b < 4; b = b + 1) begin
          if (int'(cfg_base) + b < EFF_REGIONS) begin
            entry_locked = pmpcfg_q[int'(cfg_base) + b][7] && (!rlb_active);
            new_cfg      = {csr_wdata_i[b * 8 + 7], 2'b00, csr_wdata_i[b * 8 +: 5]};
            allow_cfg_wr = !entry_locked;

            if (!mml_active) begin
              if ((!new_cfg[0]) && new_cfg[1]) begin
                new_cfg[1] = 1'b0;
              end
            end else if (!rlb_active) begin
              if (is_smepmp_m_exec({new_cfg[7], new_cfg[0], new_cfg[1], new_cfg[2]})) begin
                allow_cfg_wr = 1'b0;
              end
            end

            if (allow_cfg_wr) begin
              pmpcfg_q[int'(cfg_base) + b] <= new_cfg;
            end
          end
        end
      end else if (is_pmpaddr_addr) begin
        if (int'(addr_idx) < EFF_REGIONS) begin
          entry_locked    = pmpcfg_q[int'(addr_idx)][7] && (!rlb_active);
          next_tor_locked = 1'b0;
          if (int'(addr_idx) + 1 < EFF_REGIONS) begin
            next_tor_locked = pmpcfg_q[int'(addr_idx) + 1][7] &&
                              (pmpcfg_q[int'(addr_idx) + 1][4:3] == PMP_A_TOR) &&
                              (!rlb_active);
          end
          allow_addr_wr = (!entry_locked) && (!next_tor_locked);
          if (allow_addr_wr) begin
            pmpaddr_q[int'(addr_idx)] <= csr_wdata_i;
          end
        end
      end else if (is_mseccfg_addr && SMEPMP_EN) begin
        mseccfg_mml_q  <= mseccfg_mml_q  | csr_wdata_i[0];
        mseccfg_mmwp_q <= mseccfg_mmwp_q | csr_wdata_i[1];
        if ((!any_locked) || mseccfg_rlb_q) begin
          mseccfg_rlb_q <= csr_wdata_i[2];
        end else begin
          mseccfg_rlb_q <= 1'b0;
        end
      end
    end
  end

endmodule
