// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// RISC-V Core-Local Interruptor (CLINT) on APB4:
//   - Base offset decode on paddr[15:0]:
//       0x0000: msip        (bit 0 R/W, pstrb aware)
//       0x4000: mtimecmp_lo (32-bit R/W, reset all 1s, pstrb aware)
//       0x4004: mtimecmp_hi (32-bit R/W, reset all 1s, pstrb aware)
//       0xBFF8: mtime_lo    (32-bit R/W, reset 0, pstrb aware)
//       0xBFFC: mtime_hi    (32-bit R/W, reset 0, pstrb aware)
//   - timer_irq_o = (mtime >= mtimecmp).
//
// SV-2012 subset:
//   - Active-high synchronous reset (rst).
//   - No wildcard imports, no wire, no '{...}, no / or %, default: in case.

module rv_clint #(
  parameter int unsigned MTIME_DIV = 1
) (
  input  logic               clk,
  input  logic               rst,

  input  ahb5_pkg::apb_m2s_t apb_m2s_i,
  output ahb5_pkg::apb_s2m_t apb_s2m_o,

  output logic               sw_irq_o,
  output logic               timer_irq_o,
  output logic [63:0]        mtime_o
);

  localparam logic [15:0] ADDR_MSIP        = 16'h0000;
  localparam logic [15:0] ADDR_MTIMECMP_LO = 16'h4000;
  localparam logic [15:0] ADDR_MTIMECMP_HI = 16'h4004;
  localparam logic [15:0] ADDR_MTIME_LO    = 16'hBFF8;
  localparam logic [15:0] ADDR_MTIME_HI    = 16'hBFFC;

  localparam int unsigned DIV_EFF = (MTIME_DIV > 0) ? MTIME_DIV : 1;
  localparam int unsigned DIV_W   = (DIV_EFF > 1) ? $clog2(DIV_EFF) : 1;

  logic _unused_apb;
  assign _unused_apb = ^{apb_m2s_i.paddr[31:16], apb_m2s_i.pprot};

  logic        msip_q;
  logic [63:0] mtimecmp_q;
  logic [63:0] mtime_q;

  logic apb_wr;
  logic apb_rd;
  logic mtime_tick;

  assign apb_wr = apb_m2s_i.psel && apb_m2s_i.penable && apb_m2s_i.pwrite;
  assign apb_rd = apb_m2s_i.psel && (!apb_m2s_i.pwrite);

  function automatic logic [31:0] apply_pstrb(
    input logic [31:0] cur_val,
    input logic [31:0] new_val,
    input logic [3:0]  strb
  );
    logic [31:0] out_val;
    out_val = cur_val;
    for (int b = 0; b < 4; b = b + 1) begin
      if (strb[b]) begin
        out_val[b * 8 +: 8] = new_val[b * 8 +: 8];
      end
    end
    return out_val;
  endfunction

  // Prescaler tick generation.
  generate
    if (DIV_EFF == 1) begin : gen_div1
      assign mtime_tick = 1'b1;
    end else begin : gen_divn
      logic [DIV_W-1:0] div_cnt_q;
      logic [DIV_W-1:0] div_max;
      assign div_max    = DIV_W'(DIV_EFF - 1);
      assign mtime_tick = (div_cnt_q == div_max);

      always_ff @(posedge clk) begin
        if (rst) begin
          div_cnt_q <= '0;
        end else if (mtime_tick) begin
          div_cnt_q <= '0;
        end else begin
          div_cnt_q <= div_cnt_q + {{(DIV_W-1){1'b0}}, 1'b1};
        end
      end
    end
  endgenerate

  // Register state and mtime increment.
  always_ff @(posedge clk) begin
    logic [63:0] mtime_next;
    logic [31:0] merged_lo;
    logic [31:0] merged_hi;

    if (rst) begin
      msip_q     <= 1'b0;
      mtimecmp_q <= 64'hFFFF_FFFF_FFFF_FFFF;
      mtime_q    <= 64'd0;
    end else begin
      mtime_next = mtime_tick ? (mtime_q + 64'd1) : mtime_q;
      merged_lo  = mtime_next[31:0];
      merged_hi  = mtime_next[63:32];

      if (apb_wr) begin
        case (apb_m2s_i.paddr[15:0])
          ADDR_MSIP: begin
            if (apb_m2s_i.pstrb[0]) begin
              msip_q <= apb_m2s_i.pwdata[0];
            end
          end
          ADDR_MTIMECMP_LO: begin
            mtimecmp_q[31:0] <= apply_pstrb(mtimecmp_q[31:0],
                                            apb_m2s_i.pwdata,
                                            apb_m2s_i.pstrb);
          end
          ADDR_MTIMECMP_HI: begin
            mtimecmp_q[63:32] <= apply_pstrb(mtimecmp_q[63:32],
                                             apb_m2s_i.pwdata,
                                             apb_m2s_i.pstrb);
          end
          ADDR_MTIME_LO: begin
            merged_lo = apply_pstrb(mtime_q[31:0],
                                    apb_m2s_i.pwdata,
                                    apb_m2s_i.pstrb);
          end
          ADDR_MTIME_HI: begin
            merged_hi = apply_pstrb(mtime_q[63:32],
                                    apb_m2s_i.pwdata,
                                    apb_m2s_i.pstrb);
          end
          default: begin
          end
        endcase
      end

      mtime_q <= {merged_hi, merged_lo};
    end
  end

  // Combinational APB read path.
  logic [31:0] rdata;
  always_comb begin
    rdata = 32'd0;
    if (apb_rd) begin
      case (apb_m2s_i.paddr[15:0])
        ADDR_MSIP:        rdata = {31'd0, msip_q};
        ADDR_MTIMECMP_LO: rdata = mtimecmp_q[31:0];
        ADDR_MTIMECMP_HI: rdata = mtimecmp_q[63:32];
        ADDR_MTIME_LO:    rdata = mtime_q[31:0];
        ADDR_MTIME_HI:    rdata = mtime_q[63:32];
        default:          rdata = 32'd0;
      endcase
    end
  end

  assign apb_s2m_o.prdata  = rdata;
  assign apb_s2m_o.pready  = 1'b1;
  assign apb_s2m_o.pslverr = 1'b0;

  assign sw_irq_o    = msip_q;
  assign timer_irq_o = (mtime_q >= mtimecmp_q);
  assign mtime_o     = mtime_q;

endmodule
