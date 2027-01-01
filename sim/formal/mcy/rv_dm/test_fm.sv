// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// MCY Formal Check Harness for rv_dm (FI_HARDEN_EN=1).
// Cycle-accurate blackbox shadow reference model (no hierarchical probes)
// verifying every DMI register, abstract command, SBA AHB5 output, reset,
// and FI status port against mutated.il.

module test_fm (
  input  logic                         clk,
  input  logic                         in_rst,
  input  logic                         dmi_req_i,
  input  logic                         dmi_wr_i,
  input  logic [6:0]                   dmi_addr_i,
  input  logic [31:0]                  dmi_wdata_i,
  input  rv_isa_pkg::rv_dm_core_resp_t core_resp_i,
  input  ahb5_pkg::ahb5_s2m_t          ahb_s2m_i
);

  import ahb5_pkg::AHB5_M2S_IDLE;
  import ahb5_pkg::AHB_IDLE;
  import ahb5_pkg::AHB_MSTR_SBA;
  import ahb5_pkg::AHB_NONSEQ;
  import ahb5_pkg::AHB_RESP_ERROR;
  import ahb5_pkg::AHB_SINGLE;
  import ahb5_pkg::AHB_SZ_WORD;
  import ahb5_pkg::ahb5_m2s_t;
  import rv_isa_pkg::RV_DM_CORE_REQ_IDLE;
  import rv_isa_pkg::rv_dm_core_req_t;

  localparam logic [6:0] DMI_DATA0      = 7'h04;
  localparam logic [6:0] DMI_DATA1      = 7'h05;
  localparam logic [6:0] DMI_DMCONTROL  = 7'h10;
  localparam logic [6:0] DMI_DMSTATUS   = 7'h11;
  localparam logic [6:0] DMI_HARTINFO   = 7'h12;
  localparam logic [6:0] DMI_ABSTRACTCS = 7'h16;
  localparam logic [6:0] DMI_COMMAND    = 7'h17;
  localparam logic [6:0] DMI_SBCS       = 7'h38;
  localparam logic [6:0] DMI_SBADDR0    = 7'h39;
  localparam logic [6:0] DMI_SBDATA0    = 7'h3C;

  localparam logic [1:0] REF_IDLE     = 2'd0;
  localparam logic [1:0] REF_ABS_REQ  = 2'd1;
  localparam logic [1:0] REF_SBA_ADDR = 2'd2;
  localparam logic [1:0] REF_SBA_DATA = 2'd3;

  logic f_past_valid = 1'b0;
  always_ff @(posedge clk) f_past_valid <= 1'b1;
  always_comb begin
    if (!f_past_valid) assume (in_rst);
  end

  logic            dmi_ready_o;
  logic [31:0]     dmi_rdata_o;
  logic [1:0]      dmi_resp_o;
  rv_dm_core_req_t core_req_o;
  ahb5_m2s_t       ahb_m2s_o;
  logic            ndmreset_o;
  logic            fi_fsm_err_o;

  rv_dm u_dut (
    .clk          (clk),
    .rst          (in_rst),
    .dmi_req_i    (dmi_req_i),
    .dmi_wr_i     (dmi_wr_i),
    .dmi_addr_i   (dmi_addr_i),
    .dmi_wdata_i  (dmi_wdata_i),
    .dmi_ready_o  (dmi_ready_o),
    .dmi_rdata_o  (dmi_rdata_o),
    .dmi_resp_o   (dmi_resp_o),
    .core_req_o   (core_req_o),
    .core_resp_i  (core_resp_i),
    .ahb_m2s_o    (ahb_m2s_o),
    .ahb_s2m_i    (ahb_s2m_i),
    .ndmreset_o   (ndmreset_o),
    .fi_fsm_err_o (fi_fsm_err_o)
  );

  // Cycle-accurate reference shadow state
  logic [1:0]  ref_fsm_q;
  logic        ref_ready_q;
  logic [31:0] ref_rdata_q;
  logic        ref_dmactive_q;
  logic        ref_ndmreset_q;
  logic        ref_haltreq_q;
  logic        ref_resumereq_q;
  logic        ref_hartreset_q;
  logic        ref_resumeack_q;
  logic        ref_havereset_q;
  logic [31:0] ref_data0_q;
  logic [31:0] ref_data1_q;
  logic [2:0]  ref_cmderr_q;
  logic        ref_reg_req_q;
  logic        ref_reg_wr_q;
  logic [15:0] ref_reg_addr_q;
  logic [31:0] ref_reg_wdata_q;
  logic        ref_sbbusyerror_q;
  logic        ref_sbreadonaddr_q;
  logic [2:0]  ref_sbaccess_q;
  logic        ref_sbautoincrement_q;
  logic        ref_sbreadondata_q;
  logic [2:0]  ref_sberror_q;
  logic [31:0] ref_sbaddr_q;
  logic [31:0] ref_sbdata_q;
  logic        ref_sba_wr_q;
  logic [31:0] ref_sba_cur_addr_q;
  logic [31:0] ref_sba_wdata_q;

  logic        ref_abs_busy;
  logic        ref_sba_busy;
  logic [31:0] ref_dmcontrol_rd;
  logic [31:0] ref_dmstatus_rd;
  logic [31:0] ref_hartinfo_rd;
  logic [31:0] ref_abstractcs_rd;
  logic [31:0] ref_sbcs_rd;
  logic [31:0] ref_rd_mux;
  ahb5_m2s_t   ref_ahb_m2s;
  rv_dm_core_req_t ref_core_req;

  assign ref_abs_busy = (ref_fsm_q == REF_ABS_REQ);
  assign ref_sba_busy = (ref_fsm_q == REF_SBA_ADDR) || (ref_fsm_q == REF_SBA_DATA);

  assign ref_dmcontrol_rd = {
    ref_haltreq_q, 1'b0, ref_hartreset_q, 1'b0, 1'b0, 1'b0,
    10'd0, 10'd0, 4'd0, ref_ndmreset_q, ref_dmactive_q
  };

  assign ref_dmstatus_rd = {
    9'd0, 1'b0, 2'd0,
    ref_havereset_q, ref_havereset_q,
    ref_resumeack_q, ref_resumeack_q,
    1'b0, 1'b0, 1'b0, 1'b0,
    core_resp_i.running, core_resp_i.running,
    core_resp_i.halted, core_resp_i.halted,
    1'b1, 1'b0, 1'b0, 1'b0, 4'd2
  };

  assign ref_hartinfo_rd = 32'h0020_2000;

  assign ref_abstractcs_rd = {
    3'd0, 5'd0, 11'd0, ref_abs_busy, 1'b0, ref_cmderr_q, 4'd0, 4'd2
  };

  assign ref_sbcs_rd = {
    3'd1, 6'd0, ref_sbbusyerror_q, ref_sba_busy, ref_sbreadonaddr_q,
    ref_sbaccess_q, ref_sbautoincrement_q, ref_sbreadondata_q,
    ref_sberror_q, 7'd32, 1'b0, 1'b0, 1'b1, 1'b0, 1'b0
  };

  always_comb begin
    ref_rd_mux = 32'd0;
    case (dmi_addr_i)
      DMI_DATA0:      ref_rd_mux = ref_data0_q;
      DMI_DATA1:      ref_rd_mux = ref_data1_q;
      DMI_DMCONTROL:  ref_rd_mux = ref_dmcontrol_rd;
      DMI_DMSTATUS:   ref_rd_mux = ref_dmstatus_rd;
      DMI_HARTINFO:   ref_rd_mux = ref_hartinfo_rd;
      DMI_ABSTRACTCS: ref_rd_mux = ref_abstractcs_rd;
      DMI_COMMAND:    ref_rd_mux = 32'd0;
      DMI_SBCS:       ref_rd_mux = ref_sbcs_rd;
      DMI_SBADDR0:    ref_rd_mux = ref_sbaddr_q;
      DMI_SBDATA0:    ref_rd_mux = ref_sbdata_q;
      default:        ref_rd_mux = 32'd0;
    endcase
  end

  always_comb begin
    ref_core_req            = RV_DM_CORE_REQ_IDLE;
    ref_core_req.halt_req   = ref_haltreq_q;
    ref_core_req.resume_req = ref_resumereq_q;
    ref_core_req.hart_reset = ref_hartreset_q;
    ref_core_req.reg_req    = ref_reg_req_q;
    ref_core_req.reg_wr     = ref_reg_wr_q;
    ref_core_req.reg_addr   = ref_reg_addr_q;
    ref_core_req.reg_wdata  = ref_reg_wdata_q;
  end

  always_comb begin
    ref_ahb_m2s = AHB5_M2S_IDLE;
    case (ref_fsm_q)
      REF_SBA_ADDR: begin
        ref_ahb_m2s.haddr     = ref_sba_cur_addr_q;
        ref_ahb_m2s.htrans    = AHB_NONSEQ;
        ref_ahb_m2s.hwrite    = ref_sba_wr_q;
        ref_ahb_m2s.hsize     = AHB_SZ_WORD;
        ref_ahb_m2s.hburst    = AHB_SINGLE;
        ref_ahb_m2s.hprot     = 7'b000_0011;
        ref_ahb_m2s.hmastlock = 1'b0;
        ref_ahb_m2s.hnonsec   = 1'b0;
        ref_ahb_m2s.hexcl     = 1'b0;
        ref_ahb_m2s.hmaster   = AHB_MSTR_SBA;
        ref_ahb_m2s.hwdata    = ref_sba_wdata_q;
      end
      REF_SBA_DATA: begin
        ref_ahb_m2s.haddr     = ref_sba_cur_addr_q;
        ref_ahb_m2s.htrans    = AHB_IDLE;
        ref_ahb_m2s.hwrite    = ref_sba_wr_q;
        ref_ahb_m2s.hsize     = AHB_SZ_WORD;
        ref_ahb_m2s.hburst    = AHB_SINGLE;
        ref_ahb_m2s.hprot     = 7'b000_0011;
        ref_ahb_m2s.hmastlock = 1'b0;
        ref_ahb_m2s.hnonsec   = 1'b0;
        ref_ahb_m2s.hexcl     = 1'b0;
        ref_ahb_m2s.hmaster   = AHB_MSTR_SBA;
        ref_ahb_m2s.hwdata    = ref_sba_wdata_q;
      end
      default: ref_ahb_m2s = AHB5_M2S_IDLE;
    endcase
  end

  always_ff @(posedge clk) begin
    if (in_rst) begin
      ref_fsm_q             <= REF_IDLE;
      ref_ready_q           <= 1'b0;
      ref_rdata_q           <= 32'd0;
      ref_dmactive_q        <= 1'b0;
      ref_ndmreset_q        <= 1'b0;
      ref_haltreq_q         <= 1'b0;
      ref_resumereq_q       <= 1'b0;
      ref_hartreset_q       <= 1'b0;
      ref_resumeack_q       <= 1'b0;
      ref_havereset_q       <= 1'b0;
      ref_data0_q           <= 32'd0;
      ref_data1_q           <= 32'd0;
      ref_cmderr_q          <= 3'd0;
      ref_reg_req_q         <= 1'b0;
      ref_reg_wr_q          <= 1'b0;
      ref_reg_addr_q        <= 16'd0;
      ref_reg_wdata_q       <= 32'd0;
      ref_sbbusyerror_q     <= 1'b0;
      ref_sbreadonaddr_q    <= 1'b0;
      ref_sbaccess_q        <= 3'd2;
      ref_sbautoincrement_q <= 1'b0;
      ref_sbreadondata_q    <= 1'b0;
      ref_sberror_q         <= 3'd0;
      ref_sbaddr_q          <= 32'd0;
      ref_sbdata_q          <= 32'd0;
      ref_sba_wr_q          <= 1'b0;
      ref_sba_cur_addr_q    <= 32'd0;
      ref_sba_wdata_q       <= 32'd0;
    end else begin
      ref_ready_q <= 1'b0;

      if (core_resp_i.havereset) begin
        ref_havereset_q <= 1'b1;
      end

      if (ref_resumereq_q && core_resp_i.running && !core_resp_i.halted) begin
        ref_resumereq_q <= 1'b0;
        ref_resumeack_q <= 1'b1;
      end

      case (ref_fsm_q)
        REF_ABS_REQ: begin
          if (core_resp_i.reg_ready) begin
            ref_reg_req_q <= 1'b0;
            ref_fsm_q     <= REF_IDLE;
            if (core_resp_i.reg_err) begin
              ref_cmderr_q <= 3'd3;
            end else if (!ref_reg_wr_q) begin
              ref_data0_q <= core_resp_i.reg_rdata;
            end
          end
        end
        REF_SBA_ADDR: begin
          if (ahb_s2m_i.hready) begin
            ref_fsm_q <= REF_SBA_DATA;
          end
        end
        REF_SBA_DATA: begin
          if (ahb_s2m_i.hready) begin
            ref_fsm_q <= REF_IDLE;
            if (ahb_s2m_i.hresp == AHB_RESP_ERROR) begin
              ref_sberror_q <= 3'd2;
            end else begin
              if (!ref_sba_wr_q) begin
                ref_sbdata_q <= ahb_s2m_i.hrdata;
              end
              if (ref_sbautoincrement_q) begin
                ref_sbaddr_q <= ref_sba_cur_addr_q + 32'd4;
              end
            end
          end
        end
        default: begin
        end
      endcase

      if (dmi_req_i && !ref_ready_q) begin
        ref_ready_q <= 1'b1;
        ref_rdata_q <= ref_rd_mux;

        if (dmi_wr_i) begin
          case (dmi_addr_i)
            DMI_DMCONTROL: begin
              if (!dmi_wdata_i[0]) begin
                ref_dmactive_q        <= 1'b0;
                ref_ndmreset_q        <= 1'b0;
                ref_haltreq_q         <= 1'b0;
                ref_resumereq_q       <= 1'b0;
                ref_hartreset_q       <= 1'b0;
                ref_resumeack_q       <= 1'b0;
                ref_cmderr_q          <= 3'd0;
                ref_reg_req_q         <= 1'b0;
                ref_sbbusyerror_q     <= 1'b0;
                ref_sbreadonaddr_q    <= 1'b0;
                ref_sbaccess_q        <= 3'd2;
                ref_sbautoincrement_q <= 1'b0;
                ref_sbreadondata_q    <= 1'b0;
                ref_sberror_q         <= 3'd0;
                ref_fsm_q             <= REF_IDLE;
              end else begin
                ref_dmactive_q  <= 1'b1;
                ref_ndmreset_q  <= dmi_wdata_i[1];
                ref_hartreset_q <= dmi_wdata_i[29];
                ref_haltreq_q   <= dmi_wdata_i[31];
                if (dmi_wdata_i[28]) begin
                  ref_havereset_q <= 1'b0;
                end
                if (dmi_wdata_i[30] && !dmi_wdata_i[31]) begin
                  if (core_resp_i.halted) begin
                    ref_resumereq_q <= 1'b1;
                    ref_resumeack_q <= 1'b0;
                  end else begin
                    ref_resumereq_q <= 1'b0;
                    ref_resumeack_q <= 1'b1;
                  end
                end
              end
            end
            DMI_DATA0: if (ref_dmactive_q) ref_data0_q <= dmi_wdata_i;
            DMI_DATA1: if (ref_dmactive_q) ref_data1_q <= dmi_wdata_i;
            DMI_ABSTRACTCS: begin
              if (ref_dmactive_q) ref_cmderr_q <= ref_cmderr_q & ~dmi_wdata_i[10:8];
            end
            DMI_COMMAND: begin
              if (ref_dmactive_q) begin
                if (ref_abs_busy) begin
                  ref_cmderr_q <= 3'd1;
                end else if (ref_cmderr_q == 3'd0) begin
                  if ((dmi_wdata_i[31:24] == 8'h00) && (dmi_wdata_i[22:20] == 3'd2)) begin
                    if (dmi_wdata_i[17]) begin
                      if (!core_resp_i.halted) begin
                        ref_cmderr_q <= 3'd4;
                      end else if (!((dmi_wdata_i[15:0] <= 16'h0FFF) ||
                                     ((dmi_wdata_i[15:0] >= 16'h1000) &&
                                      (dmi_wdata_i[15:0] <= 16'h101F)))) begin
                        ref_cmderr_q <= 3'd2;
                      end else if (ref_fsm_q != REF_IDLE) begin
                        ref_cmderr_q <= 3'd1;
                      end else begin
                        ref_reg_req_q   <= 1'b1;
                        ref_reg_wr_q    <= dmi_wdata_i[16];
                        ref_reg_addr_q  <= dmi_wdata_i[15:0];
                        ref_reg_wdata_q <= ref_data0_q;
                        ref_fsm_q       <= REF_ABS_REQ;
                      end
                    end
                  end else begin
                    ref_cmderr_q <= 3'd2;
                  end
                end
              end
            end
            DMI_SBCS: begin
              if (ref_dmactive_q) begin
                ref_sbbusyerror_q     <= ref_sbbusyerror_q & ~dmi_wdata_i[22];
                ref_sbreadonaddr_q    <= dmi_wdata_i[20];
                ref_sbaccess_q        <= dmi_wdata_i[19:17];
                ref_sbautoincrement_q <= dmi_wdata_i[16];
                ref_sbreadondata_q    <= dmi_wdata_i[15];
                ref_sberror_q         <= ref_sberror_q & ~dmi_wdata_i[14:12];
              end
            end
            DMI_SBADDR0: begin
              if (ref_dmactive_q) begin
                if (ref_sba_busy) begin
                  ref_sbbusyerror_q <= 1'b1;
                end else begin
                  ref_sbaddr_q <= dmi_wdata_i;
                  if (ref_sbreadonaddr_q && (ref_sberror_q == 3'd0) && !ref_sbbusyerror_q) begin
                    if (ref_sbaccess_q != 3'd2) begin
                      ref_sberror_q <= 3'd4;
                    end else if (dmi_wdata_i[1:0] != 2'b00) begin
                      ref_sberror_q <= 3'd3;
                    end else if (ref_fsm_q == REF_IDLE) begin
                      ref_sba_wr_q       <= 1'b0;
                      ref_sba_cur_addr_q <= dmi_wdata_i;
                      ref_fsm_q          <= REF_SBA_ADDR;
                    end
                  end
                end
              end
            end
            DMI_SBDATA0: begin
              if (ref_dmactive_q) begin
                if (ref_sba_busy) begin
                  ref_sbbusyerror_q <= 1'b1;
                end else begin
                  ref_sbdata_q <= dmi_wdata_i;
                  if ((ref_sberror_q == 3'd0) && !ref_sbbusyerror_q) begin
                    if (ref_sbaccess_q != 3'd2) begin
                      ref_sberror_q <= 3'd4;
                    end else if (ref_sbaddr_q[1:0] != 2'b00) begin
                      ref_sberror_q <= 3'd3;
                    end else if (ref_fsm_q == REF_IDLE) begin
                      ref_sba_wr_q       <= 1'b1;
                      ref_sba_cur_addr_q <= ref_sbaddr_q;
                      ref_sba_wdata_q    <= dmi_wdata_i;
                      ref_fsm_q          <= REF_SBA_ADDR;
                    end
                  end
                end
              end
            end
            default: begin
            end
          endcase
        end else if ((dmi_addr_i == DMI_SBDATA0) && ref_dmactive_q) begin
          if (ref_sba_busy) begin
            ref_sbbusyerror_q <= 1'b1;
          end else if (ref_sbreadondata_q && (ref_sberror_q == 3'd0) && !ref_sbbusyerror_q) begin
            if (ref_sbaccess_q != 3'd2) begin
              ref_sberror_q <= 3'd4;
            end else if (ref_sbaddr_q[1:0] != 2'b00) begin
              ref_sberror_q <= 3'd3;
            end else if (ref_fsm_q == REF_IDLE) begin
              ref_sba_wr_q       <= 1'b0;
              ref_sba_cur_addr_q <= ref_sbaddr_q;
              ref_fsm_q          <= REF_SBA_ADDR;
            end
          end
        end
      end
    end
  end

  always_comb begin
    if (f_past_valid) begin
      assert (dmi_ready_o  == ref_ready_q);
      assert (dmi_rdata_o  == ref_rdata_q);
      assert (dmi_resp_o   == 2'd0);
      assert (core_req_o   == ref_core_req);
      assert (ahb_m2s_o    == ref_ahb_m2s);
      assert (ndmreset_o   == ref_ndmreset_q);
      assert (fi_fsm_err_o == 1'b0);
    end
  end

endmodule
