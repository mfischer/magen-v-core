// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// MCY Equivalence Check Harness for rv_dm (FI_HARDEN_EN=1).

module test_eq (
  input  logic                         clk,
  input  logic                         in_rst,
  input  logic                         dmi_req_i,
  input  logic                         dmi_wr_i,
  input  logic [6:0]                   dmi_addr_i,
  input  logic [31:0]                  dmi_wdata_i,
  input  rv_isa_pkg::rv_dm_core_resp_t core_resp_i,
  input  ahb5_pkg::ahb5_s2m_t          ahb_s2m_i
);

  import ahb5_pkg::ahb5_m2s_t;
  import rv_isa_pkg::rv_dm_core_req_t;

  logic f_past_valid = 1'b0;
  always_ff @(posedge clk) f_past_valid <= 1'b1;
  always_comb begin
    if (!f_past_valid) assume (in_rst);
  end

  logic            ref_ready,   uut_ready;
  logic [31:0]     ref_rdata,   uut_rdata;
  logic [1:0]      ref_resp,    uut_resp;
  rv_dm_core_req_t ref_creq,    uut_creq;
  ahb5_m2s_t       ref_ahb,     uut_ahb;
  logic            ref_ndmrst,  uut_ndmrst;
  logic            ref_fi_err,  uut_fi_err;

  rv_dm u_ref (
    .mutsel       (8'd0),
    .clk          (clk),
    .rst          (in_rst),
    .dmi_req_i    (dmi_req_i),
    .dmi_wr_i     (dmi_wr_i),
    .dmi_addr_i   (dmi_addr_i),
    .dmi_wdata_i  (dmi_wdata_i),
    .dmi_ready_o  (ref_ready),
    .dmi_rdata_o  (ref_rdata),
    .dmi_resp_o   (ref_resp),
    .core_req_o   (ref_creq),
    .core_resp_i  (core_resp_i),
    .ahb_m2s_o    (ref_ahb),
    .ahb_s2m_i    (ahb_s2m_i),
    .ndmreset_o   (ref_ndmrst),
    .fi_fsm_err_o (ref_fi_err)
  );

  rv_dm u_uut (
    .mutsel       (8'd1),
    .clk          (clk),
    .rst          (in_rst),
    .dmi_req_i    (dmi_req_i),
    .dmi_wr_i     (dmi_wr_i),
    .dmi_addr_i   (dmi_addr_i),
    .dmi_wdata_i  (dmi_wdata_i),
    .dmi_ready_o  (uut_ready),
    .dmi_rdata_o  (uut_rdata),
    .dmi_resp_o   (uut_resp),
    .core_req_o   (uut_creq),
    .core_resp_i  (core_resp_i),
    .ahb_m2s_o    (uut_ahb),
    .ahb_s2m_i    (ahb_s2m_i),
    .ndmreset_o   (uut_ndmrst),
    .fi_fsm_err_o (uut_fi_err)
  );

  always_comb begin
    if (f_past_valid) begin
      assert (ref_ready  == uut_ready);
      assert (ref_rdata  == uut_rdata);
      assert (ref_resp   == uut_resp);
      assert (ref_creq   == uut_creq);
      assert (ref_ahb    == uut_ahb);
      assert (ref_ndmrst == uut_ndmrst);
      assert (ref_fi_err == uut_fi_err);
    end
  end

endmodule
