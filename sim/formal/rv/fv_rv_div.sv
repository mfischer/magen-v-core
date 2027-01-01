// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Formal Harness: Shared Radix-4 Divider in RV32M mode (magen_v_div)
// Proves div/0==-1, rem/0==dividend, INT_MIN/-1==INT_MIN, INT_MIN%-1==0,
// N == D*Q + R, |R| < |D|, and nonzero remainder sign matches dividend sign
// via k-induction + BMC + cover.

module fv_rv_div (
  input  logic                  clk,
  input  logic                  in_rst,

  input  logic                  div_active_i,
  input  rv_isa_pkg::div_op_e   div_op_i,
  input  logic [31:0]           dividend_i,
  input  logic [31:0]           divisor_i,
  input  logic                  flush_i
);

  import rv_isa_pkg::DIV_NONE;
  import rv_isa_pkg::DIV_SDIV;
  import rv_isa_pkg::DIV_UDIV;
  import rv_isa_pkg::div_op_e;

  logic f_past_valid = 1'b0;
  always_ff @(posedge clk) f_past_valid <= 1'b1;

  always_comb begin
    if (!f_past_valid) assume(in_rst);
    assume((div_op_i == DIV_NONE) || (div_op_i == DIV_SDIV) || (div_op_i == DIV_UDIV));
  end

  logic        busy_o;
  logic        done_o;
  logic [31:0] quotient_o;
  logic [31:0] remainder_o;

  magen_v_div u_div (
    .clk          (clk),
    .rst          (in_rst),
    .div_active_i (div_active_i),
    .div_op_i     (div_op_i),
    .dividend_i   (dividend_i),
    .divisor_i    (divisor_i),
    .flush_i      (flush_i),
    .busy_o       (busy_o),
    .done_o       (done_o),
    .quotient_o   (quotient_o),
    .remainder_o  (remainder_o)
  );

  logic        sh_rst       = 1'b1;
  logic        sh_abort     = 1'b1;
  logic        sh_term_prev = 1'b0;
  logic        sh_in_flight = 1'b0;
  logic [4:0]  sh_cyc       = 5'd0;
  div_op_e     sh_op        = DIV_NONE;
  logic [31:0] sh_dividend  = 32'h0;
  logic [31:0] sh_divisor   = 32'h0;
  logic [31:0] sh_abs_num   = 32'h0;
  logic [31:0] sh_abs_den   = 32'h0;
  logic [3:0]  sh_skip      = 4'd0;
  logic [4:0]  sh_k_steps   = 5'd0;
  logic        sh_res_neg   = 1'b0;
  logic [31:0] sh_prefix    = 32'h0;
  logic [31:0] sh_q_acc     = 32'h0;
  logic [31:0] sh_rem_tail  = 32'h0;
  logic [63:0] sh_acc_prod  = 64'h0;

  always_ff @(posedge clk) begin
    sh_rst       <= in_rst;
    sh_abort     <= in_rst || flush_i || (!div_active_i) || (div_op_i == DIV_NONE);
    sh_term_prev <= done_o;

    if (in_rst || flush_i || (!div_active_i) || (div_op_i == DIV_NONE)) begin
      sh_in_flight <= 1'b0;
      sh_cyc       <= 5'd0;
    end else if (!busy_o && !done_o) begin
      sh_in_flight <= 1'b1;
      sh_cyc       <= 5'd1;
      sh_op        <= div_op_i;
      sh_dividend  <= dividend_i;
      sh_divisor   <= divisor_i;
      sh_abs_num   <= u_div.abs_num;
      sh_abs_den   <= u_div.abs_den;
      sh_skip      <= u_div.skip_pairs;
      sh_k_steps   <= 5'd16 - {1'b0, u_div.skip_pairs};
      sh_res_neg   <= (div_op_i == DIV_SDIV) && (dividend_i[31] ^ divisor_i[31]);
      sh_prefix    <= 32'h0;
      sh_q_acc     <= 32'h0;
      sh_rem_tail  <= u_div.abs_num << {u_div.skip_pairs, 1'b0};
      sh_acc_prod  <= 64'h0;
    end else if (busy_o) begin
      logic [63:0] q_dig_prod;
      case (u_div.q_dig)
        2'd1:    q_dig_prod = {32'd0, sh_abs_den};
        2'd2:    q_dig_prod = {31'd0, sh_abs_den, 1'b0};
        2'd3:    q_dig_prod = {31'd0, sh_abs_den, 1'b0} + {32'd0, sh_abs_den};
        default: q_dig_prod = 64'h0;
      endcase
      sh_cyc      <= sh_cyc + 5'd1;
      sh_prefix   <= {sh_prefix[29:0], sh_rem_tail[31:30]};
      sh_q_acc    <= {sh_q_acc[29:0], u_div.q_dig};
      sh_rem_tail <= {sh_rem_tail[29:0], 2'b00};
      sh_acc_prod <= {sh_acc_prod[61:0], 2'b00} + q_dig_prod;
    end else begin
      sh_in_flight <= 1'b0;
      sh_cyc       <= 5'd0;
    end
  end

`ifndef FV_MODE_COVER
  logic [31:0] mul_b;
  logic [4:0]  steps_done;
  logic [5:0]  w_rem, w_done, w_skip;
  logic [31:0] q_mask;
  logic [63:0] tmp_shr, tmp_shl;
  logic [31:0] tmp_skip_hi;
  logic [31:0] abs_rem;
  logic [63:0] s_rem64, acc_s_prod64;
`ifdef FV_MODE_DIV_BMC
  logic [63:0] prod64, s_prod64;
`endif

  always_comb begin
    steps_done   = sh_k_steps - u_div.step_q;
    w_rem        = {1'b0, u_div.step_q, 1'b0};
    w_done       = {1'b0, steps_done, 1'b0};
    w_skip       = {2'b00, sh_skip, 1'b0};
    q_mask       = (32'd1 << w_done) - 32'd1;
    tmp_shr      = {32'd0, sh_abs_num} >> w_rem;
    tmp_shl      = {32'd0, sh_abs_num} << (6'd32 - w_rem);
    tmp_skip_hi  = sh_abs_num << w_skip;
    mul_b        = busy_o ? sh_q_acc : (sh_res_neg ? (~quotient_o + 32'd1) : quotient_o);
    abs_rem      = ((sh_op == DIV_SDIV) && sh_dividend[31]) ? (~remainder_o + 32'd1) : remainder_o;
    s_rem64      = (sh_op == DIV_SDIV) ? {{32{remainder_o[31]}}, remainder_o} : {32'd0, remainder_o};
    acc_s_prod64 = ((sh_op == DIV_SDIV) && sh_dividend[31]) ? (~sh_acc_prod + 64'd1) : sh_acc_prod;
`ifdef FV_MODE_DIV_BMC
    prod64       = {32'd0, sh_abs_den} * {32'd0, mul_b};
    s_prod64     = ((sh_op == DIV_SDIV) && sh_dividend[31]) ? (~prod64 + 64'd1) : prod64;
`endif
  end
`endif

  always @(posedge clk) begin
    if (f_past_valid) begin
      assert(!(busy_o && done_o));
      assert(u_div.step_q <= 5'd16);

      if (sh_rst || sh_abort) begin
        assert(!busy_o && !done_o);
      end
      if (sh_term_prev) begin
        assert(!busy_o && !done_o);
      end
    end

`ifndef FV_MODE_COVER
    if (f_past_valid) begin
      assert(u_div.state_q != 2'd3); // unused encoding
      assert(sh_in_flight == (u_div.state_q != 2'd0));
      assert(busy_o       == (u_div.state_q == 2'd1));
      assert(done_o       == (u_div.state_q == 2'd2));
      if (!sh_in_flight) begin
        assert(sh_cyc == 5'd0);
      end
      if (sh_term_prev) begin
        assert(!sh_in_flight);
      end
    end

    if (f_past_valid && !in_rst && sh_in_flight) begin
      assert((sh_op == DIV_SDIV) || (sh_op == DIV_UDIV));
      assert(sh_abs_num == (((sh_op == DIV_SDIV) && sh_dividend[31]) ? (~sh_dividend + 32'd1) : sh_dividend));
      assert(sh_abs_den == (((sh_op == DIV_SDIV) && sh_divisor[31])  ? (~sh_divisor + 32'd1)  : sh_divisor));
      assert(sh_res_neg == ((sh_op == DIV_SDIV) && (sh_dividend[31] ^ sh_divisor[31])));
      assert(sh_k_steps == (5'd16 - {1'b0, sh_skip}));
      assert((sh_cyc >= 5'd1) && (sh_cyc <= 5'd17));
      if (sh_cyc == 5'd17) begin
        assert(done_o);
      end

      if (busy_o) begin
        assert((u_div.step_q >= 5'd1) && (u_div.step_q <= sh_k_steps));
        assert(sh_cyc == (5'd1 + sh_k_steps - u_div.step_q));
        assert(sh_divisor != 32'h0000_0000);
        assert(!((sh_op == DIV_SDIV) && (sh_dividend == 32'h8000_0000) && (sh_divisor == 32'hFFFF_FFFF)));
        assert(sh_abs_num >= sh_abs_den);
        assert(sh_abs_den != 32'h0000_0000);
        assert(u_div.den_q == sh_abs_den);
        assert(u_div.den3_q == ({1'b0, sh_abs_den, 1'b0} + {2'b00, sh_abs_den}));
        assert(u_div.rem_q < sh_abs_den);
        assert((sh_abs_num >> (6'd32 - w_skip)) == 32'h0000_0000);
        assert(tmp_skip_hi[31:30] != 2'b00);
        assert(sh_prefix == tmp_shr[31:0]);
        assert(sh_rem_tail == tmp_shl[31:0]);
        assert((sh_q_acc & (~q_mask)) == 32'h0000_0000);
        assert(u_div.quot_q == (sh_rem_tail | sh_q_acc));
        assert((sh_rem_tail & sh_q_acc) == 32'h0000_0000);
        assert(u_div.res_neg_q == sh_res_neg);
        assert(u_div.rem_neg_q == ((sh_op == DIV_SDIV) && sh_dividend[31]));
        assert(sh_acc_prod[63:32] == 32'h0000_0000);
        assert((sh_q_acc == 32'd0) == (sh_acc_prod == 64'd0));
        assert(sh_acc_prod >= {32'd0, sh_q_acc});
        if (sh_abs_den >= 32'd2) begin
          assert(sh_acc_prod >= {31'd0, sh_q_acc, 1'b0});
        end
        assert(({32'd0, u_div.rem_q} + sh_acc_prod) == {32'd0, sh_prefix});
      end

      if (done_o) begin
        if (sh_divisor == 32'h0000_0000) begin
          // RV32M divide-by-zero: Q = -1 (0xFFFF_FFFF), R = dividend, no trap.
          assert(sh_cyc == 5'd1);
          assert(!busy_o);
          assert(quotient_o  == 32'hFFFF_FFFF);
          assert(remainder_o == sh_dividend);
        end else if ((sh_op == DIV_SDIV) &&
                     (sh_dividend == 32'h8000_0000) &&
                     (sh_divisor == 32'hFFFF_FFFF)) begin
          // RV32M signed overflow: INT_MIN / -1 = INT_MIN, INT_MIN % -1 = 0.
          assert(sh_cyc == 5'd1);
          assert(!busy_o);
          assert(quotient_o  == 32'h8000_0000);
          assert(remainder_o == 32'h0000_0000);
        end else if (sh_abs_num < sh_abs_den) begin
          assert(sh_cyc == 5'd1);
          assert(!busy_o);
          assert(quotient_o  == 32'h0000_0000);
          assert(remainder_o == sh_dividend);
        end else begin
          assert(sh_cyc == (5'd1 + sh_k_steps));
          assert(!busy_o);
          assert(sh_prefix == sh_abs_num);
          assert(sh_rem_tail == 32'h0000_0000);
          assert(abs_rem < sh_abs_den);
          assert(sh_acc_prod[63:32] == 32'h0000_0000);
          assert((sh_q_acc == 32'd0) == (sh_acc_prod == 64'd0));
          assert(sh_acc_prod >= {32'd0, sh_q_acc});
          if (sh_abs_den >= 32'd2) begin
            assert(sh_acc_prod >= {31'd0, sh_q_acc, 1'b0});
          end
          assert((sh_acc_prod + {32'd0, abs_rem}) == {32'd0, sh_abs_num});
          assert(sh_q_acc == mul_b);
          assert(mul_b != 32'h0000_0000);
          if (sh_op == DIV_SDIV) begin
            assert((acc_s_prod64 + s_rem64) == {{32{sh_dividend[31]}}, sh_dividend});
            if (remainder_o != 32'd0) begin
              assert(s_rem64[63] == sh_dividend[31]);
            end
          end else begin
            assert((sh_acc_prod + {32'd0, remainder_o}) == {32'd0, sh_dividend});
          end
`ifdef FV_MODE_DIV_BMC
          assert((prod64 + {32'd0, abs_rem}) == {32'd0, sh_abs_num});
          if (sh_op == DIV_SDIV) begin
            assert((s_prod64 + s_rem64) == {{32{sh_dividend[31]}}, sh_dividend});
          end else begin
            assert((prod64 + {32'd0, remainder_o}) == {32'd0, sh_dividend});
          end
`endif
          if (sh_res_neg) begin
            assert(quotient_o[31]);
            assert(quotient_o == (~mul_b + 32'd1));
          end else begin
            assert(quotient_o == mul_b);
            if (sh_op == DIV_SDIV) begin
              assert(!quotient_o[31]);
            end
          end
        end
      end
    end
`endif

`ifdef FV_MODE_COVER
    if (f_past_valid && !in_rst) begin
      cover(done_o && (sh_op == DIV_UDIV) && (sh_cyc == 5'd17));
      cover(done_o && (sh_op == DIV_SDIV) && sh_dividend[31] && !sh_divisor[31] && (remainder_o != 32'd0));
      cover(done_o && (sh_op == DIV_SDIV) && (sh_divisor == 32'd0) && (quotient_o == 32'hFFFF_FFFF) && (remainder_o == sh_dividend));
      cover(done_o && (sh_op == DIV_UDIV) && (sh_divisor == 32'd0) && (quotient_o == 32'hFFFF_FFFF) && (remainder_o == sh_dividend));
      cover(done_o && (sh_op == DIV_SDIV) && (sh_dividend == 32'h8000_0000) && (sh_divisor == 32'hFFFF_FFFF) &&
            (quotient_o == 32'h8000_0000) && (remainder_o == 32'd0));
      cover(sh_in_flight && (sh_cyc == 5'd8) && flush_i);
    end
`endif
  end

endmodule
