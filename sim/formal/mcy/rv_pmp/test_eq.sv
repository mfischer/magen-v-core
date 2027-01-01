// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// MCY Equivalence Check Harness for rv_pmp.

module test_eq (
  input  logic                     clk,
  input  logic                     in_rst,
  input  logic                     csr_wr_i,
  input  logic [11:0]              csr_addr_i,
  input  logic [31:0]              csr_wdata_i,
  input  rv_isa_pkg::rv_pmp_req_t  if_req_i,
  input  rv_isa_pkg::rv_pmp_req_t  lsu_req_i
);

  import rv_isa_pkg::rv_pmp_resp_t;

  logic f_past_valid = 1'b0;
  always_ff @(posedge clk) f_past_valid <= 1'b1;
  always_comb begin
    if (!f_past_valid) assume(in_rst);
  end

  logic [31:0]  ref_rdata, uut_rdata;
  logic         ref_ill,   uut_ill;
  rv_pmp_resp_t ref_if,    uut_if;
  rv_pmp_resp_t ref_lsu,   uut_lsu;

  rv_pmp u_ref (
    .mutsel        (8'd0),
    .clk           (clk),
    .rst           (in_rst),
    .csr_wr_i      (csr_wr_i),
    .csr_addr_i    (csr_addr_i),
    .csr_wdata_i   (csr_wdata_i),
    .csr_rdata_o   (ref_rdata),
    .csr_illegal_o (ref_ill),
    .if_req_i      (if_req_i),
    .if_resp_o     (ref_if),
    .lsu_req_i     (lsu_req_i),
    .lsu_resp_o    (ref_lsu)
  );

  rv_pmp u_uut (
    .mutsel        (8'd1),
    .clk           (clk),
    .rst           (in_rst),
    .csr_wr_i      (csr_wr_i),
    .csr_addr_i    (csr_addr_i),
    .csr_wdata_i   (csr_wdata_i),
    .csr_rdata_o   (uut_rdata),
    .csr_illegal_o (uut_ill),
    .if_req_i      (if_req_i),
    .if_resp_o     (uut_if),
    .lsu_req_i     (lsu_req_i),
    .lsu_resp_o    (uut_lsu)
  );

  always_comb begin
    if (f_past_valid) begin
      assert(ref_rdata == uut_rdata);
      assert(ref_ill   == uut_ill);
      assert(ref_if    == uut_if);
      assert(ref_lsu   == uut_lsu);
    end
  end

endmodule
