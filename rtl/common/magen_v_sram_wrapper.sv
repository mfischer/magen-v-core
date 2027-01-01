// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Single-clock synchronous-read inferred block RAM wrapper with 4-bit
// byte-write-enable, optional 39-bit SECDED ECC with 1-cycle RMW stall on
// sub-word writes (ECC_EN=1), optional INIT_FILE preload, C++ DPI / public
// array preload helpers, and optional SIM_FI fault injection.
//
// SV-2012 subset rules:
//   - Active-high synchronous reset (rst) on control FFs ONLY.
//   - NO reset on SRAM array or output register (allows block RAM inference).

module magen_v_sram_wrapper #(
  parameter int unsigned DEPTH_WORDS = 32768,
  parameter bit          ECC_EN      = 1'b0,
  parameter              INIT_FILE   = "",
  parameter bit          SDP_EN      = 1'b0
) (
  input  logic                                                  clk,
  input  logic                                                  rst,
  input  logic                                                  en_i,
  input  logic                                                  we_i,
  input  logic [3:0]                                            wstrb_i,
  input  logic [$clog2((DEPTH_WORDS > 1) ? DEPTH_WORDS : 2)-1:0] addr_i,
  input  logic [31:0]                                           wdata_i,
  input  logic                                                  rd_en_i,
  input  logic [$clog2((DEPTH_WORDS > 1) ? DEPTH_WORDS : 2)-1:0] rd_addr_i,
  output logic [31:0]                                           rdata_o,
  output logic                                                  rvalid_o,
  output logic                                                  ready_o,
  output logic                                                  ecc_sbe_o,
  output logic                                                  ecc_dbe_o
`ifndef SYNTHESIS
`ifdef SIM_FI
  , input  logic                                                  fi_inj_en_i
  , input  logic [$clog2((DEPTH_WORDS > 1) ? DEPTH_WORDS : 2)-1:0] fi_inj_addr_i
  , input  logic [38:0]                                           fi_inj_mask_i
`endif
`endif
);

  localparam int unsigned ADDR_W = $clog2((DEPTH_WORDS > 1) ? DEPTH_WORDS : 2);

  generate
    if (ECC_EN) begin : gen_ecc
      // ---------------------------------------------------------------------
      // ECC_EN = 1: 39-bit SECDED RAM with 1-cycle RMW on sub-word writes
      // ---------------------------------------------------------------------
      (* ram_style = "block" *) logic [38:0] mem [0:DEPTH_WORDS-1]
`ifndef SYNTHESIS
        /*verilator public_flat_rw*/
`endif
        ;

      logic [38:0]       rdata_raw_q;
      logic              rd_valid_q;
      logic              rmw_active_q;
      logic [ADDR_W-1:0] rmw_addr_q;
      logic [3:0]        rmw_wstrb_q;
      logic [31:0]       rmw_wdata_q;

      logic              rmw_start;
      logic              full_wr;
      logic              norm_rd;
      logic              mem_en;
      logic              mem_we;
      logic [ADDR_W-1:0] mem_addr;
      logic [31:0]       rmw_merged_data;
      logic [31:0]       ecc_enc_in;
      logic [38:0]       ecc_enc_cw;
      logic [6:0]        ecc_enc_bits_unused;
      logic [31:0]       ecc_data_corr;
      logic [6:0]        ecc_syn_unused;
      logic              ecc_sbe;
      logic              ecc_dbe;

      initial begin
        if (INIT_FILE != "") begin
          $readmemh(INIT_FILE, mem);
        end
`ifndef SYNTHESIS
        else begin
          for (int idx = 0; idx < DEPTH_WORDS; idx++) begin
            mem[idx] = 39'h0;
          end
        end
`endif
      end

      assign ready_o   = ~rmw_active_q;
      assign rmw_start = en_i & ready_o & we_i & (wstrb_i != 4'b1111) & (wstrb_i != 4'b0000);
      assign full_wr   = en_i & ready_o & we_i & (wstrb_i == 4'b1111);
      assign norm_rd   = en_i & ready_o & (~we_i);

      assign mem_en    = norm_rd | full_wr | rmw_start | rmw_active_q;
      assign mem_we    = full_wr | rmw_active_q;
      assign mem_addr  = rmw_active_q ? rmw_addr_q : addr_i;

      always_comb begin
        rmw_merged_data = ecc_data_corr;
        for (int b = 0; b < 4; b++) begin
          if (rmw_wstrb_q[b]) begin
            rmw_merged_data[b*8 +: 8] = rmw_wdata_q[b*8 +: 8];
          end
        end
        ecc_enc_in = rmw_active_q ? rmw_merged_data : wdata_i;
      end

      magen_v_ecc_secded u_ecc (
        .enc_data_i     (ecc_enc_in),
        .enc_codeword_o (ecc_enc_cw),
        .enc_ecc_o      (ecc_enc_bits_unused),
        .dec_codeword_i (rdata_raw_q),
        .data_corr_o    (ecc_data_corr),
        .syndrome_o     (ecc_syn_unused),
        .sbe_o          (ecc_sbe),
        .dbe_o          (ecc_dbe)
      );

      // Synchronous BRAM array (no reset on mem or rdata_raw_q)
      if (SDP_EN) begin : gen_ecc_sdp
        logic              sdp_rd_en;
        logic              rd_port_en;
        logic [ADDR_W-1:0] rd_port_addr;

        assign sdp_rd_en    = rd_en_i & (~rmw_active_q) & (~rmw_start);
        assign rd_port_en   = sdp_rd_en | norm_rd | rmw_start;
        assign rd_port_addr = sdp_rd_en ? rd_addr_i : mem_addr;

        always_ff @(posedge clk) begin
`ifndef SYNTHESIS
`ifdef SIM_FI
          if (fi_inj_en_i) begin
            mem[fi_inj_addr_i] <= mem[fi_inj_addr_i] ^ fi_inj_mask_i;
          end else
`endif
`endif
          begin
            if (mem_en && mem_we) begin
              mem[mem_addr] <= ecc_enc_cw;
            end
            if (rd_port_en) begin
              rdata_raw_q <= mem[rd_port_addr];
            end
          end
        end

        // Control FFs (active-high synchronous reset)
        always_ff @(posedge clk) begin
          if (rst) begin
            rd_valid_q   <= 1'b0;
            rmw_active_q <= 1'b0;
            rmw_addr_q   <= {ADDR_W{1'b0}};
            rmw_wstrb_q  <= 4'b0000;
          end else begin
            rd_valid_q   <= sdp_rd_en | norm_rd;
            rmw_active_q <= rmw_start;
            if (rmw_start) begin
              rmw_addr_q  <= addr_i;
              rmw_wstrb_q <= wstrb_i;
            end
          end
        end
      end else begin : gen_ecc_sp
        always_ff @(posedge clk) begin
`ifndef SYNTHESIS
`ifdef SIM_FI
          if (fi_inj_en_i) begin
            mem[fi_inj_addr_i] <= mem[fi_inj_addr_i] ^ fi_inj_mask_i;
          end else
`endif
`endif
          if (mem_en) begin
            if (mem_we) begin
              mem[mem_addr] <= ecc_enc_cw;
            end else begin
              rdata_raw_q <= mem[mem_addr];
            end
          end
        end

        // Control FFs (active-high synchronous reset)
        always_ff @(posedge clk) begin
          if (rst) begin
            rd_valid_q   <= 1'b0;
            rmw_active_q <= 1'b0;
            rmw_addr_q   <= {ADDR_W{1'b0}};
            rmw_wstrb_q  <= 4'b0000;
          end else begin
            rd_valid_q   <= norm_rd;
            rmw_active_q <= rmw_start;
            if (rmw_start) begin
              rmw_addr_q  <= addr_i;
              rmw_wstrb_q <= wstrb_i;
            end
          end
        end
      end

      // Datapath payload FF (no reset)
      always_ff @(posedge clk) begin
        if (rmw_start) begin
          rmw_wdata_q <= wdata_i;
        end
      end

      assign rdata_o   = ecc_data_corr;
      assign rvalid_o  = rd_valid_q;
      assign ecc_sbe_o = (rd_valid_q | rmw_active_q) & ecc_sbe;
      assign ecc_dbe_o = (rd_valid_q | rmw_active_q) & ecc_dbe;

`ifndef SYNTHESIS
      /* verilator lint_off UNUSEDSIGNAL */
      logic _unused_ecc;
      assign _unused_ecc = &{1'b0, ecc_enc_bits_unused, ecc_syn_unused};
      /* verilator lint_on UNUSEDSIGNAL */

      export "DPI-C" function sram_preload_word;
      function automatic void sram_preload_word(
        input int unsigned word_addr,
        input int unsigned data_word
      );
        if (word_addr < DEPTH_WORDS) begin
          mem[word_addr[ADDR_W-1:0]] = u_ecc.encode_word(data_word);
        end
      endfunction

      export "DPI-C" function sram_read_word;
      function automatic int unsigned sram_read_word(input int unsigned word_addr);
        if (word_addr < DEPTH_WORDS) begin
          return mem[word_addr[ADDR_W-1:0]][31:0];
        end
        return 32'h0000_0000;
      endfunction
`endif

    end else begin : gen_no_ecc
      // ---------------------------------------------------------------------
      // ECC_EN = 0: 32-bit BRAM with 4-bit byte-write-enable
      // ---------------------------------------------------------------------
      (* ram_style = "block" *) logic [31:0] mem [0:DEPTH_WORDS-1]
`ifndef SYNTHESIS
        /*verilator public_flat_rw*/
`endif
        ;

      logic [31:0] rdata_raw_q;
      logic        rd_valid_q;
      logic [3:0]  we_col;

      initial begin
        if (INIT_FILE != "") begin
          $readmemh(INIT_FILE, mem);
        end
`ifndef SYNTHESIS
        else begin
          for (int idx = 0; idx < DEPTH_WORDS; idx++) begin
            mem[idx] = 32'h0000_0000;
          end
        end
`endif
      end

      assign we_col = (en_i && we_i) ? wstrb_i : 4'b0000;

      // Synchronous BRAM array (no reset on mem or rdata_raw_q)
      if (SDP_EN) begin : gen_no_ecc_sdp
        logic              rd_port_en;
        logic [ADDR_W-1:0] rd_port_addr;

        assign rd_port_en   = rd_en_i | (en_i & (~we_i));
        assign rd_port_addr = rd_en_i ? rd_addr_i : addr_i;

        always_ff @(posedge clk) begin
`ifndef SYNTHESIS
`ifdef SIM_FI
          if (fi_inj_en_i) begin
            mem[fi_inj_addr_i] <= mem[fi_inj_addr_i] ^ fi_inj_mask_i[31:0];
          end else
`endif
`endif
          begin
            if (en_i && we_i) begin
              for (int b = 0; b < 4; b++) begin
                if (we_col[b]) begin
                  mem[addr_i][b*8 +: 8] <= wdata_i[b*8 +: 8];
                end
              end
            end
            if (rd_port_en) begin
              rdata_raw_q <= mem[rd_port_addr];
            end
          end
        end

        always_ff @(posedge clk) begin
          if (rst) begin
            rd_valid_q <= 1'b0;
          end else begin
            rd_valid_q <= rd_port_en;
          end
        end
      end else begin : gen_no_ecc_sp
        always_ff @(posedge clk) begin
`ifndef SYNTHESIS
`ifdef SIM_FI
          if (fi_inj_en_i) begin
            mem[fi_inj_addr_i] <= mem[fi_inj_addr_i] ^ fi_inj_mask_i[31:0];
          end else
`endif
`endif
          if (en_i) begin
            for (int b = 0; b < 4; b++) begin
              if (we_col[b]) begin
                mem[addr_i][b*8 +: 8] <= wdata_i[b*8 +: 8];
              end
            end
            if (!we_i) begin
              rdata_raw_q <= mem[addr_i];
            end
          end
        end

        always_ff @(posedge clk) begin
          if (rst) begin
            rd_valid_q <= 1'b0;
          end else begin
            rd_valid_q <= en_i & (~we_i);
          end
        end
      end

      assign rdata_o   = rdata_raw_q;
      assign rvalid_o  = rd_valid_q;
      assign ready_o   = 1'b1;
      assign ecc_sbe_o = 1'b0;
      assign ecc_dbe_o = 1'b0;

`ifndef SYNTHESIS
`ifdef SIM_FI
      /* verilator lint_off UNUSEDSIGNAL */
      logic _unused_fi_hi;
      assign _unused_fi_hi = &{1'b0, fi_inj_mask_i[38:32]};
      /* verilator lint_on UNUSEDSIGNAL */
`endif

      export "DPI-C" function sram_preload_word;
      function automatic void sram_preload_word(
        input int unsigned word_addr,
        input int unsigned data_word
      );
        if (word_addr < DEPTH_WORDS) begin
          mem[word_addr[ADDR_W-1:0]] = data_word;
        end
      endfunction

      export "DPI-C" function sram_read_word;
      function automatic int unsigned sram_read_word(input int unsigned word_addr);
        if (word_addr < DEPTH_WORDS) begin
          return mem[word_addr[ADDR_W-1:0]];
        end
        return 32'h0000_0000;
      endfunction
`endif
    end
  endgenerate

`ifdef VERILATOR
  /* verilator lint_off UNUSEDSIGNAL */
  logic _unused_sdp;
  assign _unused_sdp = &{1'b0, SDP_EN, rd_en_i, rd_addr_i};
  /* verilator lint_on UNUSEDSIGNAL */
`endif

endmodule
