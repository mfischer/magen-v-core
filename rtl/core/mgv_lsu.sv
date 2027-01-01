// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Magen V Load/Store Unit (S-AHB5 Master):
//   - Supports RV32I LB/LH/LW/LBU/LHU/SB/SH/SW (plus internal word load for
//     CLIC mtvt vector fetches)
//   - Supports RV32F FLW/FSW via is_fp_i / wb_is_fp_o tagging
//   - Supports Zicfiss SSPUSH/SSPOPCHK/SSAMOSWAP.W:
//       * ss_access_fault_i maps misaligned and shadow-stack access faults to
//         RV_CAUSE_STORE_ACCESS (7) per Sail specification
//       * is_ss_amo_i executes a 2-beat read-modify-write word transaction
//         with explicit read and write PMP permission checks
//   - AHB5 2-cycle ERROR response handling
//   - Hamming-(8,4) FI-hardened FSM (magen_v_fsm_pkg::FSM_CW_*) with fi_fsm_err_o
//   - RVFI memory transaction capture
//
// SV-2012 subset rules:
//   - Active-high synchronous reset on control FSM/flags only.
//   - No reset on wide datapath payload FFs (addr_q, wdata_q, amo_rdata_q).

module mgv_lsu #(
  parameter bit FI_HARDEN_EN = 1'b0
) (
  input  logic                     clk,
  input  logic                     rst,

  // Request from Execution Controller
  input  logic                     req_valid_i,
  input  rv_isa_pkg::rv_lsu_op_e   lsu_op_i,
  input  logic                     is_fp_i,
  input  logic                     is_ss_amo_i,
  input  logic                     ss_access_fault_i,
  input  logic [31:0]              addr_i,
  input  logic [31:0]              wdata_i,
  input  logic [4:0]               rd_addr_i,
  input  rv_isa_pkg::rv_priv_e     cur_priv_i,
  input  logic                     debug_mode_i,
  input  logic                     cur_wid_i,
  input  logic                     trig_kill_i,
  input  logic                     flush_i,

  // PMP Check Port
  output rv_isa_pkg::rv_pmp_req_t  lsu_pmp_req_o,
  input  rv_isa_pkg::rv_pmp_resp_t lsu_pmp_resp_i,

  // S-AHB5 Data Bus Master
  output ahb5_pkg::ahb5_m2s_t      sahb_m2s_o,
  input  ahb5_pkg::ahb5_s2m_t      sahb_s2m_i,

  // Completion / Trap / Writeback Outputs
  output logic                     busy_o,
  output logic                     done_o,
  output logic                     wb_en_o,
  output logic                     wb_is_fp_o,
  output logic [4:0]               wb_addr_o,
  output logic [31:0]              wb_data_o,
  output logic                     fault_o,
  output logic [30:0]              fault_cause_o,
  output logic [31:0]              fault_addr_o,
  output logic                     fi_fsm_err_o,

  // RVFI Memory Capture Outputs (valid when done_o or bus fault_o)
  output logic [31:0]              rvfi_mem_addr_o,
  output logic [3:0]               rvfi_mem_rmask_o,
  output logic [3:0]               rvfi_mem_wmask_o,
  output logic [31:0]              rvfi_mem_rdata_o,
  output logic [31:0]              rvfi_mem_wdata_o
);

  import ahb5_pkg::AHB5_M2S_IDLE;
  import ahb5_pkg::AHB_MSTR_SAHB;
  import ahb5_pkg::AHB_NONSEQ;
  import ahb5_pkg::AHB_RESP_OKAY;
  import ahb5_pkg::AHB_SINGLE;
  import ahb5_pkg::AHB_SZ_BYTE;
  import ahb5_pkg::AHB_SZ_HALF;
  import ahb5_pkg::AHB_SZ_WORD;
  import ahb5_pkg::ahb5_byte_strobes;
  import ahb5_pkg::ahb5_size_e;
  import magen_v_fsm_pkg::FSM_CW_1;
  import magen_v_fsm_pkg::FSM_CW_2;
  import magen_v_fsm_pkg::FSM_CW_3;
  import magen_v_fsm_pkg::FSM_CW_4;
  import magen_v_fsm_pkg::FSM_CW_5;
  import rv_isa_pkg::RV_CAUSE_LOAD_ACCESS;
  import rv_isa_pkg::RV_CAUSE_LOAD_MISALIGN;
  import rv_isa_pkg::RV_CAUSE_STORE_ACCESS;
  import rv_isa_pkg::RV_CAUSE_STORE_MISALIGN;
  import rv_isa_pkg::RV_LSU_LB;
  import rv_isa_pkg::RV_LSU_LBU;
  import rv_isa_pkg::RV_LSU_LH;
  import rv_isa_pkg::RV_LSU_LHU;
  import rv_isa_pkg::RV_LSU_LW;
  import rv_isa_pkg::RV_LSU_SB;
  import rv_isa_pkg::RV_LSU_SH;
  import rv_isa_pkg::RV_LSU_SW;
  import rv_isa_pkg::RV_PRIV_M;
  import rv_isa_pkg::rv_priv_e;

  // Extended Hamming (8,4) encoded FSM states (pairwise distance >= 4)
  typedef enum logic [7:0] {
    ST_IDLE     = FSM_CW_1,
    ST_AMO_WPMP = FSM_CW_2,
    ST_ADDR     = FSM_CW_3,
    ST_DATA     = FSM_CW_4,
    ST_FAULT    = FSM_CW_5
  } lsu_state_e;

  lsu_state_e  state_q;
  logic        fi_fsm_err_q;

  // Registered transaction metadata / payload (unreset wide datapath)
  logic [31:0] addr_q;
  logic [31:0] wdata_q;
  logic [31:0] amo_rdata_q;
  ahb5_size_e  hsize_q;
  logic        is_store_q;
  logic        is_signed_q;
  logic        is_fp_q;
  logic        is_ss_amo_q;
  logic        amo_rd_phase_q;
  logic        ss_acc_fault_q;
  logic        misalign_q;
  logic [4:0]  rd_addr_q;
  rv_priv_e    priv_q;
  logic        wid_q;

  // Combinational decode of incoming request
  ahb5_size_e  req_hsize;
  logic        req_is_store;
  logic        req_is_signed;
  logic        req_misalign;
  logic [31:0] req_wdata_aligned;
  logic        req_accept;
  logic        req_launch_ok;
  logic        req_amo_start_ok;
  logic        state_illegal;
  logic        hready;
  logic        hresp_err;
  logic        addr_pmp_fault;
  logic        wpmp_fault;

  assign hready    = sahb_s2m_i.hready;
  assign hresp_err = (sahb_s2m_i.hresp != AHB_RESP_OKAY);

  always_comb begin
    req_hsize         = AHB_SZ_WORD;
    req_is_store      = 1'b0;
    req_is_signed     = 1'b0;
    req_misalign      = 1'b0;
    req_wdata_aligned = 32'h0000_0000;

    if (is_ss_amo_i) begin
      req_hsize         = AHB_SZ_WORD;
      req_is_store      = 1'b0;
      req_is_signed     = 1'b0;
      req_misalign      = (addr_i[1:0] != 2'b00);
      req_wdata_aligned = wdata_i;
    end else begin
      case (lsu_op_i)
        RV_LSU_LB: begin
          req_hsize     = AHB_SZ_BYTE;
          req_is_signed = 1'b1;
        end
        RV_LSU_LBU: begin
          req_hsize     = AHB_SZ_BYTE;
          req_is_signed = 1'b0;
        end
        RV_LSU_LH: begin
          req_hsize     = AHB_SZ_HALF;
          req_is_signed = 1'b1;
          req_misalign  = addr_i[0];
        end
        RV_LSU_LHU: begin
          req_hsize     = AHB_SZ_HALF;
          req_is_signed = 1'b0;
          req_misalign  = addr_i[0];
        end
        RV_LSU_LW: begin
          req_hsize     = AHB_SZ_WORD;
          req_is_signed = 1'b0;
          req_misalign  = (addr_i[1:0] != 2'b00);
        end
        RV_LSU_SB: begin
          req_hsize         = AHB_SZ_BYTE;
          req_is_store      = 1'b1;
          req_wdata_aligned = {24'd0, wdata_i[7:0]} << {addr_i[1:0], 3'b000};
        end
        RV_LSU_SH: begin
          req_hsize         = AHB_SZ_HALF;
          req_is_store      = 1'b1;
          req_misalign      = addr_i[0];
          req_wdata_aligned = addr_i[1] ? {wdata_i[15:0], 16'd0} : {16'd0, wdata_i[15:0]};
        end
        RV_LSU_SW: begin
          req_hsize         = AHB_SZ_WORD;
          req_is_store      = 1'b1;
          req_misalign      = (addr_i[1:0] != 2'b00);
          req_wdata_aligned = wdata_i;
        end
        default: begin
          req_hsize    = AHB_SZ_WORD;
          req_is_store = 1'b0;
        end
      endcase
    end
  end

  // PMP check port driven purely from registered transaction FFs:
  //   - In ST_ADDR: checks read for loads/AMO beat 1, write for stores
  //   - In ST_AMO_WPMP: checks write permission for SSAMOSWAP.W before issuing
  always_comb begin
    lsu_pmp_req_o.addr       = addr_q;
    lsu_pmp_req_o.size       = hsize_q[1:0];
    lsu_pmp_req_o.is_exec    = 1'b0;
    lsu_pmp_req_o.is_write   = (state_q == ST_AMO_WPMP) ? 1'b1 : is_store_q;
    lsu_pmp_req_o.priv       = priv_q;
    lsu_pmp_req_o.debug_mode = debug_mode_i;
  end

  assign addr_pmp_fault   = (state_q == ST_ADDR) && lsu_pmp_resp_i.fault;
  assign wpmp_fault       = (state_q == ST_AMO_WPMP) && lsu_pmp_resp_i.fault;
  assign req_accept       = req_valid_i && (!flush_i) && (!trig_kill_i);
  assign req_launch_ok    = req_accept && (!is_ss_amo_i);
  assign req_amo_start_ok = req_accept && is_ss_amo_i;

  // FSM Hamming-(8,4) legality check
  always_comb begin
    case (state_q)
      ST_IDLE, ST_AMO_WPMP, ST_ADDR, ST_DATA, ST_FAULT: state_illegal = 1'b0;
      default:                                          state_illegal = 1'b1;
    endcase
  end

  // S-AHB5 master outputs
  always_comb begin
    sahb_m2s_o           = AHB5_M2S_IDLE;
    sahb_m2s_o.hmaster   = AHB_MSTR_SAHB;
    sahb_m2s_o.hburst    = AHB_SINGLE;
    sahb_m2s_o.hnonsec   = wid_q;
    sahb_m2s_o.hmastlock = 1'b0;
    sahb_m2s_o.hexcl     = 1'b0;

    if ((state_q == ST_ADDR) && (!misalign_q) && (!lsu_pmp_resp_i.fault)) begin
      sahb_m2s_o.haddr  = addr_q;
      sahb_m2s_o.htrans = AHB_NONSEQ;
      sahb_m2s_o.hwrite = is_store_q;
      sahb_m2s_o.hsize  = hsize_q;
      sahb_m2s_o.hprot  = (priv_q == RV_PRIV_M) ? 7'b000_0011 : 7'b000_0001;
    end else if (state_q == ST_DATA) begin
      sahb_m2s_o.hwdata = wdata_q;
    end
  end

  // Load data extraction and sign/zero extension
  logic [31:0] rdata_shifted;
  logic [31:0] rdata_ext;
  logic [3:0]  data_strobes;

  assign rdata_shifted = sahb_s2m_i.hrdata >> {addr_q[1:0], 3'b000};
  assign data_strobes  = ahb5_byte_strobes(addr_q[1:0], hsize_q);

  always_comb begin
    case (hsize_q)
      AHB_SZ_BYTE: begin
        rdata_ext = is_signed_q ? {{24{rdata_shifted[7]}}, rdata_shifted[7:0]} :
                                  {24'd0, rdata_shifted[7:0]};
      end
      AHB_SZ_HALF: begin
        rdata_ext = is_signed_q ? {{16{rdata_shifted[15]}}, rdata_shifted[15:0]} :
                                  {16'd0, rdata_shifted[15:0]};
      end
      default: begin
        rdata_ext = sahb_s2m_i.hrdata;
      end
    endcase
  end

  // Combinational completion / fault signaling
  always_comb begin
    busy_o           = (state_q == ST_AMO_WPMP) || (state_q == ST_ADDR) || (state_q == ST_DATA);
    done_o           = 1'b0;
    wb_en_o          = 1'b0;
    wb_is_fp_o       = is_fp_q && (!is_store_q) && (!is_ss_amo_q);
    wb_addr_o        = rd_addr_q;
    wb_data_o        = is_ss_amo_q ? amo_rdata_q : rdata_ext;
    fault_o          = 1'b0;
    fault_cause_o    = RV_CAUSE_LOAD_ACCESS;
    fault_addr_o     = addr_i;
    rvfi_mem_addr_o  = {addr_q[31:2], 2'b00};
    rvfi_mem_rmask_o = 4'b0000;
    rvfi_mem_wmask_o = 4'b0000;
    rvfi_mem_rdata_o = is_ss_amo_q ? amo_rdata_q : sahb_s2m_i.hrdata;
    rvfi_mem_wdata_o = wdata_q;

    if (state_q == ST_IDLE) begin
      if (req_accept) begin
        busy_o = 1'b1;
      end
    end else if (state_q == ST_AMO_WPMP) begin
      if (misalign_q || wpmp_fault) begin
        fault_o         = 1'b1;
        fault_cause_o   = RV_CAUSE_STORE_ACCESS;
        fault_addr_o    = addr_q;
        rvfi_mem_addr_o = {addr_q[31:2], 2'b00};
      end
    end else if (state_q == ST_ADDR) begin
      if (misalign_q) begin
        fault_o         = 1'b1;
        fault_cause_o   = ss_acc_fault_q ? RV_CAUSE_STORE_ACCESS :
                          (is_store_q ? RV_CAUSE_STORE_MISALIGN : RV_CAUSE_LOAD_MISALIGN);
        fault_addr_o    = addr_q;
        rvfi_mem_addr_o = {addr_q[31:2], 2'b00};
      end else if (addr_pmp_fault) begin
        fault_o         = 1'b1;
        fault_cause_o   = (is_store_q || is_ss_amo_q || ss_acc_fault_q) ?
                          RV_CAUSE_STORE_ACCESS : RV_CAUSE_LOAD_ACCESS;
        fault_addr_o    = addr_q;
        rvfi_mem_addr_o = {addr_q[31:2], 2'b00};
      end
    end else if (state_q == ST_DATA) begin
      if (is_ss_amo_q && (!amo_rd_phase_q)) begin
        rvfi_mem_rmask_o = 4'b1111;
        rvfi_mem_wmask_o = 4'b1111;
      end else begin
        rvfi_mem_rmask_o = is_store_q ? 4'b0000 : data_strobes;
        rvfi_mem_wmask_o = is_store_q ? data_strobes : 4'b0000;
      end

      if (hready) begin
        if (hresp_err) begin
          fault_o       = 1'b1;
          fault_cause_o = (is_store_q || is_ss_amo_q || ss_acc_fault_q) ?
                          RV_CAUSE_STORE_ACCESS : RV_CAUSE_LOAD_ACCESS;
          fault_addr_o  = addr_q;
        end else if (is_ss_amo_q && amo_rd_phase_q) begin
          // Read phase complete; write beat follows on next cycle
          done_o  = 1'b0;
          wb_en_o = 1'b0;
        end else begin
          done_o  = 1'b1;
          wb_en_o = is_ss_amo_q ? 1'b1 : (!is_store_q);
        end
      end
    end
  end

  // FSM Sequential Control (active-high synchronous reset)
  always_ff @(posedge clk) begin
    if (rst) begin
      state_q        <= ST_IDLE;
      fi_fsm_err_q   <= 1'b0;
      amo_rd_phase_q <= 1'b0;
      is_store_q     <= 1'b0;
      is_ss_amo_q    <= 1'b0;
      is_fp_q        <= 1'b0;
      ss_acc_fault_q <= 1'b0;
      misalign_q     <= 1'b0;
    end else begin
      if (FI_HARDEN_EN && (state_illegal || (state_q == ST_FAULT))) begin
        fi_fsm_err_q   <= 1'b1;
        state_q        <= ST_IDLE;
        amo_rd_phase_q <= 1'b0;
        misalign_q     <= 1'b0;
      end else begin
        case (state_q)
          ST_IDLE: begin
            if (req_amo_start_ok) begin
              state_q        <= ST_AMO_WPMP;
              is_store_q     <= 1'b0;
              is_ss_amo_q    <= 1'b1;
              amo_rd_phase_q <= 1'b1;
              is_fp_q        <= 1'b0;
              ss_acc_fault_q <= 1'b1;
              misalign_q     <= req_misalign;
            end else if (req_launch_ok) begin
              state_q        <= ST_ADDR;
              is_store_q     <= req_is_store;
              is_ss_amo_q    <= 1'b0;
              amo_rd_phase_q <= 1'b0;
              is_fp_q        <= is_fp_i;
              ss_acc_fault_q <= ss_access_fault_i;
              misalign_q     <= req_misalign;
            end
          end
          ST_AMO_WPMP: begin
            if (misalign_q || wpmp_fault) begin
              state_q        <= ST_IDLE;
              is_ss_amo_q    <= 1'b0;
              amo_rd_phase_q <= 1'b0;
              is_fp_q        <= 1'b0;
              ss_acc_fault_q <= 1'b0;
              misalign_q     <= 1'b0;
            end else begin
              state_q <= ST_ADDR;
            end
          end
          ST_ADDR: begin
            if (misalign_q || lsu_pmp_resp_i.fault) begin
              state_q        <= ST_IDLE;
              is_ss_amo_q    <= 1'b0;
              amo_rd_phase_q <= 1'b0;
              is_fp_q        <= 1'b0;
              ss_acc_fault_q <= 1'b0;
              misalign_q     <= 1'b0;
            end else if (hready) begin
              state_q <= ST_DATA;
            end
          end
          ST_DATA: begin
            if (hready) begin
              if ((!hresp_err) && is_ss_amo_q && amo_rd_phase_q) begin
                // Transition to write beat of SSAMOSWAP.W
                state_q        <= ST_ADDR;
                amo_rd_phase_q <= 1'b0;
                is_store_q     <= 1'b1;
              end else begin
                state_q        <= ST_IDLE;
                is_ss_amo_q    <= 1'b0;
                amo_rd_phase_q <= 1'b0;
                is_fp_q        <= 1'b0;
                ss_acc_fault_q <= 1'b0;
                misalign_q     <= 1'b0;
              end
            end
          end
          ST_FAULT: begin
            state_q <= ST_IDLE;
          end
          default: begin
            state_q <= ST_IDLE;
          end
        endcase
      end
    end
  end

  // Unreset wide datapath payload registers
  always_ff @(posedge clk) begin
    if ((state_q == ST_IDLE) && (req_launch_ok || req_amo_start_ok)) begin
      addr_q      <= addr_i;
      wdata_q     <= req_wdata_aligned;
      hsize_q     <= req_hsize;
      is_signed_q <= req_is_signed;
      rd_addr_q   <= rd_addr_i;
      priv_q      <= cur_priv_i;
      wid_q       <= cur_wid_i;
    end
    if ((state_q == ST_DATA) && hready && (!hresp_err) && is_ss_amo_q && amo_rd_phase_q) begin
      amo_rdata_q <= sahb_s2m_i.hrdata;
    end
  end

  assign fi_fsm_err_o = FI_HARDEN_EN ? (fi_fsm_err_q || state_illegal) : 1'b0;

  logic _unused_lsu;
  assign _unused_lsu = &{
    1'b0, lsu_pmp_resp_i.allow, sahb_s2m_i.hexokay, rdata_shifted[31:16]
  };

endmodule
