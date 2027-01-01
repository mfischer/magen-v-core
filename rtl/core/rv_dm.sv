// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// RISC-V Debug Module (DM) per Debug Spec 0.13.2:
//   - DMI registers: data0 (0x04), data1 (0x05), dmcontrol (0x10),
//     dmstatus (0x11), hartinfo (0x12), abstractcs (0x16), command (0x17),
//     sbcs (0x38), sbaddress0 (0x39), sbdata0 (0x3C).
//   - Access Register abstract command (cmdtype=0, aarsize=2) for GPR
//     (0x1000..0x101F) and CSR (0x0000..0x0FFF).
//   - 32-bit AHB5 System Bus Access (SBA) master supporting sbreadonaddr,
//     sbautoincrement, sbreadondata, sbbusyerror, and sberror.
//   - Extended Hamming (8,4) FSM state encoding (magen_v_fsm_pkg codewords)
//     with illegal-state detection driving fi_fsm_err_o when FI_HARDEN_EN=1.
//
// SV-2012 subset rules:
//   - Active-high synchronous reset (rst).
//   - Explicit default: in every case, full defaults at top of always_comb.
//   - No wildcard imports, no wire, no '{...} patterns, no / or %.

module rv_dm #(
  parameter bit FI_HARDEN_EN = 1'b0
) (
  input  logic                          clk,
  input  logic                          rst,

  // DMI Slave Interface
  input  logic                          dmi_req_i,
  input  logic                          dmi_wr_i,
  input  logic [6:0]                    dmi_addr_i,
  input  logic [31:0]                   dmi_wdata_i,
  output logic                          dmi_ready_o,
  output logic [31:0]                   dmi_rdata_o,
  output logic [1:0]                    dmi_resp_o,

  // Hart Debug Interface
  output rv_isa_pkg::rv_dm_core_req_t   core_req_o,
  input  rv_isa_pkg::rv_dm_core_resp_t  core_resp_i,

  // AHB5 System Bus Access (SBA) Master
  output ahb5_pkg::ahb5_m2s_t           ahb_m2s_o,
  input  ahb5_pkg::ahb5_s2m_t           ahb_s2m_i,

  // Non-Debug Module Reset & Fault-Injection Error Output
  output logic                          ndmreset_o,
  output logic                          fi_fsm_err_o
);

  import magen_v_fsm_pkg::FSM_CW_1;
  import magen_v_fsm_pkg::FSM_CW_2;
  import magen_v_fsm_pkg::FSM_CW_3;
  import magen_v_fsm_pkg::FSM_CW_4;
  import magen_v_fsm_pkg::fsm_codeword_is_valid;
  import ahb5_pkg::AHB5_M2S_IDLE;
  import ahb5_pkg::AHB_MSTR_SBA;
  import ahb5_pkg::AHB_NONSEQ;
  import ahb5_pkg::AHB_RESP_ERROR;
  import ahb5_pkg::AHB_SINGLE;
  import ahb5_pkg::AHB_SZ_WORD;
  import ahb5_pkg::ahb5_m2s_t;
  import rv_isa_pkg::rv_dm_core_req_t;

  // DMI Register Addresses (Debug Spec 0.13.2)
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

  // DMI Response & Error Encodings
  localparam logic [1:0] DMI_RESP_OK    = 2'd0;
  localparam logic [2:0] CMDERR_NONE    = 3'd0;
  localparam logic [2:0] CMDERR_BUSY    = 3'd1;
  localparam logic [2:0] CMDERR_NOTSUP  = 3'd2;
  localparam logic [2:0] CMDERR_EXCEPT  = 3'd3;
  localparam logic [2:0] CMDERR_HALTRES = 3'd4;

  localparam logic [2:0] SBERR_NONE     = 3'd0;
  localparam logic [2:0] SBERR_BADADDR  = 3'd2;
  localparam logic [2:0] SBERR_ALIGN    = 3'd3;
  localparam logic [2:0] SBERR_SIZE     = 3'd4;

  // Extended Hamming (8,4) encoded DM FSM states (distance >= 4)
  typedef enum logic [7:0] {
    DM_IDLE     = FSM_CW_1,
    DM_ABS_REQ  = FSM_CW_2,
    DM_SBA_ADDR = FSM_CW_3,
    DM_SBA_DATA = FSM_CW_4
  } dm_fsm_e;

  dm_fsm_e fsm_q;

  // DMI response registers
  logic        dmi_ready_q;
  logic [31:0] dmi_rdata_q;
  logic [1:0]  dmi_resp_q;

  // Debug Module control & status registers
  logic        dmactive_q;
  logic        ndmreset_q;
  logic        haltreq_q;
  logic        resumereq_q;
  logic        hartreset_q;
  logic        resumeack_q;
  logic        havereset_q;

  // Abstract command registers
  logic [31:0] data0_q;
  logic [31:0] data1_q;
  logic [2:0]  cmderr_q;
  logic        core_reg_req_q;
  logic        core_reg_wr_q;
  logic [15:0] core_reg_addr_q;
  logic [31:0] core_reg_wdata_q;

  // System Bus Access (SBA) registers
  logic        sbbusyerror_q;
  logic        sbreadonaddr_q;
  logic [2:0]  sbaccess_q;
  logic        sbautoincrement_q;
  logic        sbreadondata_q;
  logic [2:0]  sberror_q;
  logic [31:0] sbaddr_q;
  logic [31:0] sbdata_q;
  logic        sba_wr_q;
  logic [31:0] sba_cur_addr_q;
  logic [31:0] sba_wdata_q;

  // Derived status signals
  logic        abs_busy;
  logic        sba_busy;
  logic        unused_hexokay;
  logic [31:0] dmcontrol_rd;
  logic [31:0] dmstatus_rd;
  logic [31:0] hartinfo_rd;
  logic [31:0] abstractcs_rd;
  logic [31:0] sbcs_rd;
  logic [31:0] dmi_rd_mux;

  assign abs_busy       = (fsm_q == DM_ABS_REQ);
  assign sba_busy       = (fsm_q == DM_SBA_ADDR) || (fsm_q == DM_SBA_DATA);
  assign unused_hexokay = ahb_s2m_i.hexokay;

  assign dmi_ready_o = dmi_ready_q;
  assign dmi_rdata_o = dmi_rdata_q;
  assign dmi_resp_o  = dmi_resp_q;
  assign ndmreset_o  = ndmreset_q;

  assign dmcontrol_rd = {
    haltreq_q,
    1'b0,
    hartreset_q,
    1'b0,
    1'b0,
    1'b0,
    10'd0,
    10'd0,
    4'd0,
    ndmreset_q,
    dmactive_q
  };

  assign dmstatus_rd = {
    9'd0,
    1'b0,                 // [22] impebreak
    2'd0,
    havereset_q,          // [19] allhavereset
    havereset_q,          // [18] anyhavereset
    resumeack_q,          // [17] allresumeack
    resumeack_q,          // [16] anyresumeack
    1'b0,                 // [15] allnonexistent
    1'b0,                 // [14] anynonexistent
    1'b0,                 // [13] allunavail
    1'b0,                 // [12] anyunavail
    core_resp_i.running,  // [11] allrunning
    core_resp_i.running,  // [10] anyrunning
    core_resp_i.halted,   // [9]  allhalted
    core_resp_i.halted,   // [8]  anyhalted
    1'b1,                 // [7]  authenticated
    1'b0,                 // [6]  authbusy
    1'b0,                 // [5]  hasresethaltreq
    1'b0,                 // [4]  confstrptrvalid
    4'd2                  // [3:0] version = 2 (0.13.2)
  };

  assign hartinfo_rd = {
    8'd0,
    4'd2,     // [23:20] nscratch = 2 (dscratch0, dscratch1)
    3'd0,
    1'b0,     // [16] dataaccess = 0 (CSR-shadowed)
    4'd2,     // [15:12] datasize = 2
    12'h000   // [11:0] dataaddr
  };

  assign abstractcs_rd = {
    3'd0,
    5'd0,       // [28:24] progbufsize = 0
    11'd0,
    abs_busy,   // [12] busy
    1'b0,
    cmderr_q,   // [10:8] cmderr
    4'd0,
    4'd2        // [3:0] datacount = 2
  };

  assign sbcs_rd = {
    3'd1,              // [31:29] sbversion = 1
    6'd0,
    sbbusyerror_q,     // [22] sbbusyerror
    sba_busy,          // [21] sbbusy
    sbreadonaddr_q,    // [20] sbreadonaddr
    sbaccess_q,        // [19:17] sbaccess
    sbautoincrement_q, // [16] sbautoincrement
    sbreadondata_q,    // [15] sbreadondata
    sberror_q,         // [14:12] sberror
    7'd32,             // [11:5] sbasize = 32
    1'b0,              // [4] sbaccess128
    1'b0,              // [3] sbaccess64
    1'b1,              // [2] sbaccess32
    1'b0,              // [1] sbaccess16
    1'b0               // [0] sbaccess8
  };

  // Core debug request struct
  always_comb begin
    core_req_o           = rv_isa_pkg::RV_DM_CORE_REQ_IDLE;
    core_req_o.halt_req  = haltreq_q;
    core_req_o.resume_req = resumereq_q;
    core_req_o.hart_reset = hartreset_q;
    core_req_o.reg_req   = core_reg_req_q;
    core_req_o.reg_wr    = core_reg_wr_q;
    core_req_o.reg_addr  = core_reg_addr_q;
    core_req_o.reg_wdata = core_reg_wdata_q;
  end

  // DMI read mux
  always_comb begin
    dmi_rd_mux = 32'd0;
    case (dmi_addr_i)
      DMI_DATA0:      dmi_rd_mux = data0_q;
      DMI_DATA1:      dmi_rd_mux = data1_q;
      DMI_DMCONTROL:  dmi_rd_mux = dmcontrol_rd;
      DMI_DMSTATUS:   dmi_rd_mux = dmstatus_rd;
      DMI_HARTINFO:   dmi_rd_mux = hartinfo_rd;
      DMI_ABSTRACTCS: dmi_rd_mux = abstractcs_rd;
      DMI_COMMAND:    dmi_rd_mux = 32'd0;
      DMI_SBCS:       dmi_rd_mux = sbcs_rd;
      DMI_SBADDR0:    dmi_rd_mux = sbaddr_q;
      DMI_SBDATA0:    dmi_rd_mux = sbdata_q;
      default:        dmi_rd_mux = 32'd0;
    endcase
  end

  // AHB5 SBA master outputs
  always_comb begin
    ahb_m2s_o = AHB5_M2S_IDLE;
    case (fsm_q)
      DM_SBA_ADDR: begin
        ahb_m2s_o.haddr     = sba_cur_addr_q;
        ahb_m2s_o.htrans    = AHB_NONSEQ;
        ahb_m2s_o.hwrite    = sba_wr_q;
        ahb_m2s_o.hsize     = AHB_SZ_WORD;
        ahb_m2s_o.hburst    = AHB_SINGLE;
        ahb_m2s_o.hprot     = 7'b000_0011;
        ahb_m2s_o.hmastlock = 1'b0;
        ahb_m2s_o.hnonsec   = 1'b0;
        ahb_m2s_o.hexcl     = 1'b0;
        ahb_m2s_o.hmaster   = AHB_MSTR_SBA;
        ahb_m2s_o.hwdata    = sba_wdata_q;
      end

      DM_SBA_DATA: begin
        ahb_m2s_o.haddr     = sba_cur_addr_q;
        ahb_m2s_o.htrans    = ahb5_pkg::AHB_IDLE;
        ahb_m2s_o.hwrite    = sba_wr_q;
        ahb_m2s_o.hsize     = AHB_SZ_WORD;
        ahb_m2s_o.hburst    = AHB_SINGLE;
        ahb_m2s_o.hprot     = 7'b000_0011;
        ahb_m2s_o.hmastlock = 1'b0;
        ahb_m2s_o.hnonsec   = 1'b0;
        ahb_m2s_o.hexcl     = 1'b0;
        ahb_m2s_o.hmaster   = AHB_MSTR_SBA;
        ahb_m2s_o.hwdata    = sba_wdata_q;
      end

      default: begin
        ahb_m2s_o = AHB5_M2S_IDLE;
      end
    endcase
  end

  // Optional FI-hardened Hamming (8,4) illegal-state detector
  logic fi_fsm_err_q;

  generate
    if (FI_HARDEN_EN) begin : gen_fi_chk
      logic fsm_valid;
      always_comb begin
        fsm_valid = 1'b0;
        case (fsm_q)
          DM_IDLE,
          DM_ABS_REQ,
          DM_SBA_ADDR,
          DM_SBA_DATA: fsm_valid = fsm_codeword_is_valid(fsm_q);
          default:     fsm_valid = 1'b0;
        endcase
      end
      assign fi_fsm_err_o = fi_fsm_err_q | ~fsm_valid;
    end else begin : gen_no_fi_chk
      logic unused_fi_err_q;
      assign unused_fi_err_q = fi_fsm_err_q;
      assign fi_fsm_err_o    = 1'b0;
    end
  endgenerate

  // Main sequential state & register logic
  always_ff @(posedge clk) begin
    if (rst) begin
      fsm_q             <= DM_IDLE;
      dmi_ready_q       <= 1'b0;
      dmi_rdata_q       <= 32'd0;
      dmi_resp_q        <= DMI_RESP_OK;
      dmactive_q        <= 1'b0;
      ndmreset_q        <= 1'b0;
      haltreq_q         <= 1'b0;
      resumereq_q       <= 1'b0;
      hartreset_q       <= 1'b0;
      resumeack_q       <= 1'b0;
      havereset_q       <= 1'b0;
      data0_q           <= 32'd0;
      data1_q           <= 32'd0;
      cmderr_q          <= CMDERR_NONE;
      core_reg_req_q    <= 1'b0;
      core_reg_wr_q     <= 1'b0;
      core_reg_addr_q   <= 16'd0;
      core_reg_wdata_q  <= 32'd0;
      sbbusyerror_q     <= 1'b0;
      sbreadonaddr_q    <= 1'b0;
      sbaccess_q        <= 3'd2;
      sbautoincrement_q <= 1'b0;
      sbreadondata_q    <= 1'b0;
      sberror_q         <= SBERR_NONE;
      sbaddr_q          <= 32'd0;
      sbdata_q          <= 32'd0;
      sba_wr_q          <= 1'b0;
      sba_cur_addr_q    <= 32'd0;
      sba_wdata_q       <= 32'd0;
      fi_fsm_err_q      <= 1'b0;
    end else begin
      // Default: clear 1-cycle DMI ready pulse
      dmi_ready_q <= 1'b0;

      // Latch havereset whenever the hart reports reset
      if (core_resp_i.havereset) begin
        havereset_q <= 1'b1;
      end

      // Clear resumereq and assert resumeack once core is running again
      if (resumereq_q && core_resp_i.running && !core_resp_i.halted) begin
        resumereq_q <= 1'b0;
        resumeack_q <= 1'b1;
      end

      // DM FSM progression
      case (fsm_q)
        DM_IDLE: begin
          // Ready for abstract command or SBA launch
        end

        DM_ABS_REQ: begin
          if (core_resp_i.reg_ready) begin
            core_reg_req_q <= 1'b0;
            fsm_q          <= DM_IDLE;
            if (core_resp_i.reg_err) begin
              cmderr_q <= CMDERR_EXCEPT;
            end else if (!core_reg_wr_q) begin
              data0_q <= core_resp_i.reg_rdata;
            end
          end
        end

        DM_SBA_ADDR: begin
          if (ahb_s2m_i.hready) begin
            fsm_q <= DM_SBA_DATA;
          end
        end

        DM_SBA_DATA: begin
          if (ahb_s2m_i.hready) begin
            fsm_q <= DM_IDLE;
            if (ahb_s2m_i.hresp == AHB_RESP_ERROR) begin
              sberror_q <= SBERR_BADADDR;
            end else begin
              if (!sba_wr_q) begin
                sbdata_q <= ahb_s2m_i.hrdata;
              end
              if (sbautoincrement_q) begin
                sbaddr_q <= sba_cur_addr_q + 32'd4;
              end
            end
          end
        end

        default: begin
          // Recover safely from corrupted FSM codeword
          fsm_q          <= DM_IDLE;
          core_reg_req_q <= 1'b0;
          fi_fsm_err_q   <= 1'b1;
        end
      endcase

      // DMI register access (1-cycle registered handshake)
      if (dmi_req_i && !dmi_ready_q) begin
        dmi_ready_q <= 1'b1;
        dmi_resp_q  <= DMI_RESP_OK;
        dmi_rdata_q <= dmi_rd_mux;

        if (dmi_wr_i) begin
          case (dmi_addr_i)
            DMI_DMCONTROL: begin
              if (!dmi_wdata_i[0]) begin
                // Writing dmactive=0 resets the DM except dmactive itself
                dmactive_q        <= 1'b0;
                ndmreset_q        <= 1'b0;
                haltreq_q         <= 1'b0;
                resumereq_q       <= 1'b0;
                hartreset_q       <= 1'b0;
                resumeack_q       <= 1'b0;
                cmderr_q          <= CMDERR_NONE;
                core_reg_req_q    <= 1'b0;
                sbbusyerror_q     <= 1'b0;
                sbreadonaddr_q    <= 1'b0;
                sbaccess_q        <= 3'd2;
                sbautoincrement_q <= 1'b0;
                sbreadondata_q    <= 1'b0;
                sberror_q         <= SBERR_NONE;
                fsm_q             <= DM_IDLE;
              end else begin
                dmactive_q  <= 1'b1;
                ndmreset_q  <= dmi_wdata_i[1];
                hartreset_q <= dmi_wdata_i[29];
                haltreq_q   <= dmi_wdata_i[31];
                if (dmi_wdata_i[28]) begin
                  havereset_q <= 1'b0;
                end
                if (dmi_wdata_i[30] && !dmi_wdata_i[31]) begin
                  if (core_resp_i.halted) begin
                    resumereq_q <= 1'b1;
                    resumeack_q <= 1'b0;
                  end else begin
                    resumereq_q <= 1'b0;
                    resumeack_q <= 1'b1;
                  end
                end
              end
            end

            DMI_DATA0: begin
              if (dmactive_q) begin
                data0_q <= dmi_wdata_i;
              end
            end

            DMI_DATA1: begin
              if (dmactive_q) begin
                data1_q <= dmi_wdata_i;
              end
            end

            DMI_ABSTRACTCS: begin
              if (dmactive_q) begin
                // cmderr is W1C
                cmderr_q <= cmderr_q & ~dmi_wdata_i[10:8];
              end
            end

            DMI_COMMAND: begin
              if (dmactive_q) begin
                if (abs_busy) begin
                  cmderr_q <= CMDERR_BUSY;
                end else if (cmderr_q == CMDERR_NONE) begin
                  if ((dmi_wdata_i[31:24] == 8'h00) &&
                      (dmi_wdata_i[22:20] == 3'd2)) begin
                    if (dmi_wdata_i[17]) begin
                      if (!core_resp_i.halted) begin
                        cmderr_q <= CMDERR_HALTRES;
                      end else if (!((dmi_wdata_i[15:0] <= 16'h0FFF) ||
                                     ((dmi_wdata_i[15:0] >= 16'h1000) &&
                                      (dmi_wdata_i[15:0] <= 16'h101F)))) begin
                        cmderr_q <= CMDERR_NOTSUP;
                      end else if (fsm_q != DM_IDLE) begin
                        cmderr_q <= CMDERR_BUSY;
                      end else begin
                        core_reg_req_q   <= 1'b1;
                        core_reg_wr_q    <= dmi_wdata_i[16];
                        core_reg_addr_q  <= dmi_wdata_i[15:0];
                        core_reg_wdata_q <= data0_q;
                        fsm_q            <= DM_ABS_REQ;
                      end
                    end
                  end else begin
                    cmderr_q <= CMDERR_NOTSUP;
                  end
                end
              end
            end

            DMI_SBCS: begin
              if (dmactive_q) begin
                sbbusyerror_q     <= sbbusyerror_q & ~dmi_wdata_i[22];
                sbreadonaddr_q    <= dmi_wdata_i[20];
                sbaccess_q        <= dmi_wdata_i[19:17];
                sbautoincrement_q <= dmi_wdata_i[16];
                sbreadondata_q    <= dmi_wdata_i[15];
                sberror_q         <= sberror_q & ~dmi_wdata_i[14:12];
              end
            end

            DMI_SBADDR0: begin
              if (dmactive_q) begin
                if (sba_busy) begin
                  sbbusyerror_q <= 1'b1;
                end else begin
                  sbaddr_q <= dmi_wdata_i;
                  if (sbreadonaddr_q &&
                      (sberror_q == SBERR_NONE) && !sbbusyerror_q) begin
                    if (sbaccess_q != 3'd2) begin
                      sberror_q <= SBERR_SIZE;
                    end else if (dmi_wdata_i[1:0] != 2'b00) begin
                      sberror_q <= SBERR_ALIGN;
                    end else if (fsm_q == DM_IDLE) begin
                      sba_wr_q       <= 1'b0;
                      sba_cur_addr_q <= dmi_wdata_i;
                      fsm_q          <= DM_SBA_ADDR;
                    end
                  end
                end
              end
            end

            DMI_SBDATA0: begin
              if (dmactive_q) begin
                if (sba_busy) begin
                  sbbusyerror_q <= 1'b1;
                end else begin
                  sbdata_q <= dmi_wdata_i;
                  if ((sberror_q == SBERR_NONE) && !sbbusyerror_q) begin
                    if (sbaccess_q != 3'd2) begin
                      sberror_q <= SBERR_SIZE;
                    end else if (sbaddr_q[1:0] != 2'b00) begin
                      sberror_q <= SBERR_ALIGN;
                    end else if (fsm_q == DM_IDLE) begin
                      sba_wr_q       <= 1'b1;
                      sba_cur_addr_q <= sbaddr_q;
                      sba_wdata_q    <= dmi_wdata_i;
                      fsm_q          <= DM_SBA_ADDR;
                    end
                  end
                end
              end
            end

            default: begin
              // Unimplemented DM registers are WI
            end
          endcase
        end else if ((dmi_addr_i == DMI_SBDATA0) && dmactive_q) begin
          // Read of sbdata0 optionally triggers next SBA read
          if (sba_busy) begin
            sbbusyerror_q <= 1'b1;
          end else if (sbreadondata_q &&
                       (sberror_q == SBERR_NONE) && !sbbusyerror_q) begin
            if (sbaccess_q != 3'd2) begin
              sberror_q <= SBERR_SIZE;
            end else if (sbaddr_q[1:0] != 2'b00) begin
              sberror_q <= SBERR_ALIGN;
            end else if (fsm_q == DM_IDLE) begin
              sba_wr_q       <= 1'b0;
              sba_cur_addr_q <= sbaddr_q;
              fsm_q          <= DM_SBA_ADDR;
            end
          end
        end
      end
    end
  end

endmodule
