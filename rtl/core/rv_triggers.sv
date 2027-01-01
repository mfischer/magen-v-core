// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// RISC-V Sdtrig Debug Trigger Module (mcontrol6, type=6):
//   - CSRs: tselect (0x7A0), tdata1 (0x7A1), tdata2 (0x7A2), tinfo (0x7A4).
//   - Supports dmode protection, action=0 (breakpoint) / action=1 (debug
//     mode), M/U privilege enables, execute/store/load enables, exact
//     (match=0) and NAPOT (match=1) address matching.
//   - Suppresses all trigger firing while debug_mode_i=1.
//
// SV-2012 subset rules:
//   - Active-high synchronous reset (rst).
//   - Explicit default: in every case, full defaults at top of always_comb.
//   - No wildcard imports, no wire, no '{...} patterns, no / or %.

module rv_triggers #(
  parameter int unsigned NUM_TRIGGERS = 4
) (
  input  logic                         clk,
  input  logic                         rst,

  // Trigger CSR Interface
  input  logic                         csr_wr_i,
  input  logic [11:0]                  csr_addr_i,
  input  logic [31:0]                  csr_wdata_i,
  output logic [31:0]                  csr_rdata_o,
  output logic                         csr_illegal_o,

  // Privilege & Debug State
  input  rv_isa_pkg::rv_priv_e         priv_i,
  input  logic                         debug_mode_i,

  // Instruction & LSU Match Inputs
  input  logic                         if_valid_i,
  input  logic [31:0]                  if_pc_i,
  input  logic                         lsu_valid_i,
  input  logic                         lsu_wr_i,
  input  logic [31:0]                  lsu_addr_i,

  // Match Outputs
  output rv_isa_pkg::rv_trig_hit_t     trig_hit_o
);

  import rv_isa_pkg::CSR_TDATA1;
  import rv_isa_pkg::CSR_TDATA2;
  import rv_isa_pkg::CSR_TINFO;
  import rv_isa_pkg::CSR_TSELECT;
  import rv_isa_pkg::RV_PRIV_M;
  import rv_isa_pkg::RV_PRIV_U;
  import rv_isa_pkg::RV_TRIG_HIT_IDLE;

  localparam logic [31:0] NUM_TRIG_32 = NUM_TRIGGERS;
  localparam logic [3:0]  TRIG_TYPE_MCONTROL6 = 4'd6;
  localparam logic [3:0]  ACTION_BRKPT        = 4'd0;
  localparam logic [3:0]  ACTION_DMODE        = 4'd1;
  localparam logic [3:0]  MATCH_EXACT         = 4'd0;
  localparam logic [3:0]  MATCH_NAPOT         = 4'd1;
  localparam logic [31:0] TINFO_MCONTROL6     = 32'h0000_0040;
  localparam logic [31:0] TINFO_NONE          = 32'h0000_0001;

  // Per-trigger configuration storage (mcontrol6 fields)
  logic [31:0] tselect_q;
  logic        dmode_q   [0:NUM_TRIGGERS-1];
  logic [3:0]  action_q  [0:NUM_TRIGGERS-1];
  logic [3:0]  match_q   [0:NUM_TRIGGERS-1];
  logic        m_en_q    [0:NUM_TRIGGERS-1];
  logic        u_en_q    [0:NUM_TRIGGERS-1];
  logic        exec_en_q [0:NUM_TRIGGERS-1];
  logic        st_en_q   [0:NUM_TRIGGERS-1];
  logic        ld_en_q   [0:NUM_TRIGGERS-1];
  logic [31:0] tdata2_q  [0:NUM_TRIGGERS-1];

  logic        tsel_valid;
  logic        is_trig_csr;
  logic [31:0] sel_tdata1;
  logic [31:0] sel_tdata2;
  logic        wr_dmode;
  logic        priv_ok [0:NUM_TRIGGERS-1];
  logic        if_m    [0:NUM_TRIGGERS-1];
  logic        ld_m    [0:NUM_TRIGGERS-1];
  logic        st_m    [0:NUM_TRIGGERS-1];

  function automatic logic addr_matches(
    input logic [31:0] addr,
    input logic [31:0] tval,
    input logic [3:0]  match_mode
  );
    logic [31:0] napot_mask;
    if (match_mode == MATCH_NAPOT) begin
      napot_mask = ~(tval ^ (tval + 32'd1));
      return ((addr & napot_mask) == (tval & napot_mask));
    end else if (match_mode == MATCH_EXACT) begin
      return (addr == tval);
    end else begin
      return 1'b0;
    end
  endfunction

  assign tsel_valid = (tselect_q < NUM_TRIG_32);

  assign is_trig_csr = (csr_addr_i == CSR_TSELECT) ||
                       (csr_addr_i == CSR_TDATA1)  ||
                       (csr_addr_i == CSR_TDATA2)  ||
                       (csr_addr_i == CSR_TINFO);

  // Illegal if non-M, non-debug access targets a trigger CSR
  assign csr_illegal_o = is_trig_csr && (priv_i != RV_PRIV_M) && !debug_mode_i;

  // Read mux for currently selected trigger
  always_comb begin
    sel_tdata1 = 32'd0;
    sel_tdata2 = 32'd0;
    for (int unsigned i = 0; i < NUM_TRIGGERS; i++) begin
      if (tselect_q == i) begin
        sel_tdata1 = {
          TRIG_TYPE_MCONTROL6, // [31:28] type = 6
          dmode_q[i],          // [27]    dmode
          11'd0,               // [26:16] reserved/size/select
          action_q[i],         // [15:12] action (0=bkpt, 1=dmode)
          1'b0,                // [11]    chain
          match_q[i],          // [10:7]  match (0=exact, 1=NAPOT)
          m_en_q[i],           // [6]     m
          2'b00,               // [5:4]   uncertainen, s
          u_en_q[i],           // [3]     u
          exec_en_q[i],        // [2]     execute
          st_en_q[i],          // [1]     store
          ld_en_q[i]           // [0]     load
        };
        sel_tdata2 = tdata2_q[i];
      end
    end
  end

  always_comb begin
    csr_rdata_o = 32'd0;
    case (csr_addr_i)
      CSR_TSELECT: csr_rdata_o = tselect_q;
      CSR_TDATA1:  csr_rdata_o = tsel_valid ? sel_tdata1 : 32'd0;
      CSR_TDATA2:  csr_rdata_o = tsel_valid ? sel_tdata2 : 32'd0;
      CSR_TINFO:   csr_rdata_o = tsel_valid ? TINFO_MCONTROL6 : TINFO_NONE;
      default:     csr_rdata_o = 32'd0;
    endcase
  end

  assign wr_dmode = debug_mode_i ? csr_wdata_i[27] : 1'b0;

  // Trigger register updates
  always_ff @(posedge clk) begin
    if (rst) begin
      tselect_q <= 32'd0;
      for (int unsigned i = 0; i < NUM_TRIGGERS; i++) begin
        dmode_q[i]   <= 1'b0;
        action_q[i]  <= ACTION_BRKPT;
        match_q[i]   <= MATCH_EXACT;
        m_en_q[i]    <= 1'b0;
        u_en_q[i]    <= 1'b0;
        exec_en_q[i] <= 1'b0;
        st_en_q[i]   <= 1'b0;
        ld_en_q[i]   <= 1'b0;
        tdata2_q[i]  <= 32'd0;
      end
    end else if (csr_wr_i && !csr_illegal_o) begin
      case (csr_addr_i)
        CSR_TSELECT: begin
          tselect_q <= csr_wdata_i;
        end

        CSR_TDATA1: begin
          for (int unsigned i = 0; i < NUM_TRIGGERS; i++) begin
            if (tselect_q == i) begin
              // M-mode cannot modify a trigger owned by debug mode (dmode=1)
              if (debug_mode_i || !dmode_q[i]) begin
                dmode_q[i]   <= wr_dmode;
                action_q[i]  <= (wr_dmode && (csr_wdata_i[15:12] == ACTION_DMODE))
                                  ? ACTION_DMODE : ACTION_BRKPT;
                match_q[i]   <= (csr_wdata_i[10:7] == MATCH_NAPOT)
                                  ? MATCH_NAPOT : MATCH_EXACT;
                m_en_q[i]    <= csr_wdata_i[6];
                u_en_q[i]    <= csr_wdata_i[3];
                exec_en_q[i] <= csr_wdata_i[2];
                st_en_q[i]   <= csr_wdata_i[1];
                ld_en_q[i]   <= csr_wdata_i[0];
              end
            end
          end
        end

        CSR_TDATA2: begin
          for (int unsigned i = 0; i < NUM_TRIGGERS; i++) begin
            if (tselect_q == i) begin
              if (debug_mode_i || !dmode_q[i]) begin
                tdata2_q[i] <= csr_wdata_i;
              end
            end
          end
        end

        default: begin
          // tinfo and unrelated CSRs are read-only / ignored here
        end
      endcase
    end
  end

  // Trigger match evaluation (suppressed while debug_mode_i == 1)
  always_comb begin
    trig_hit_o = RV_TRIG_HIT_IDLE;
    for (int unsigned i = 0; i < NUM_TRIGGERS; i++) begin
      priv_ok[i] = ((priv_i == RV_PRIV_M) && m_en_q[i]) ||
                   ((priv_i == RV_PRIV_U) && u_en_q[i]);
      if_m[i] = !debug_mode_i && priv_ok[i] && if_valid_i && exec_en_q[i] &&
                addr_matches(if_pc_i, tdata2_q[i], match_q[i]);
      ld_m[i] = !debug_mode_i && priv_ok[i] && lsu_valid_i && !lsu_wr_i &&
                ld_en_q[i] && addr_matches(lsu_addr_i, tdata2_q[i], match_q[i]);
      st_m[i] = !debug_mode_i && priv_ok[i] && lsu_valid_i && lsu_wr_i &&
                st_en_q[i] && addr_matches(lsu_addr_i, tdata2_q[i], match_q[i]);

      if (if_m[i]) begin
        trig_hit_o.if_hit = 1'b1;
      end
      if (ld_m[i]) begin
        trig_hit_o.ld_hit = 1'b1;
      end
      if (st_m[i]) begin
        trig_hit_o.st_hit = 1'b1;
      end
      if ((if_m[i] || ld_m[i] || st_m[i]) && (action_q[i] == ACTION_DMODE)) begin
        trig_hit_o.action_dmode = 1'b1;
      end
    end
  end

endmodule
