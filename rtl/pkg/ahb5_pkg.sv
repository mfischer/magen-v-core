// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Native AMBA 5 AHB5 and APB4 packed bus types and helper functions.
// Avoids SV interface modports and parameterized structs (SV-2012 subset).

package ahb5_pkg;

  // -------------------------------------------------------------------------
  // Explicitly Sized AHB5 Enumerations
  // -------------------------------------------------------------------------
  typedef enum logic [1:0] {
    AHB_IDLE   = 2'b00,
    AHB_BUSY   = 2'b01,
    AHB_NONSEQ = 2'b10,
    AHB_SEQ    = 2'b11
  } ahb5_trans_e;

  typedef enum logic [2:0] {
    AHB_SZ_BYTE   = 3'b000,
    AHB_SZ_HALF   = 3'b001,
    AHB_SZ_WORD   = 3'b010,
    AHB_SZ_DWORD  = 3'b011,
    AHB_SZ_4WORD  = 3'b100,
    AHB_SZ_8WORD  = 3'b101,
    AHB_SZ_16WORD = 3'b110,
    AHB_SZ_32WORD = 3'b111
  } ahb5_size_e;

  typedef enum logic [2:0] {
    AHB_SINGLE = 3'b000,
    AHB_INCR   = 3'b001,
    AHB_WRAP4  = 3'b010,
    AHB_INCR4  = 3'b011,
    AHB_WRAP8  = 3'b100,
    AHB_INCR8  = 3'b101,
    AHB_WRAP16 = 3'b110,
    AHB_INCR16 = 3'b111
  } ahb5_burst_e;

  typedef enum logic [0:0] {
    AHB_RESP_OKAY  = 1'b0,
    AHB_RESP_ERROR = 1'b1
  } ahb5_resp_e;

  typedef enum logic [3:0] {
    AHB_MSTR_CAHB = 4'd0,
    AHB_MSTR_SAHB = 4'd1,
    AHB_MSTR_SBA  = 4'd2
  } ahb5_master_id_e;

  // AHB5 HPROT[6:0] bit definitions
  typedef struct packed {
    logic shareable;      // [6] Shareable
    logic write_alloc;    // [5] Write-Allocate
    logic read_alloc;     // [4] Lookup / Read-Allocate
    logic modifiable;     // [3] Modifiable / Cacheable
    logic bufferable;     // [2] Bufferable
    logic privileged;     // [1] 1=Privileged, 0=Unprivileged
    logic data_access;    // [0] 1=Data, 0=Opcode
  } ahb5_hprot_t;

  // -------------------------------------------------------------------------
  // Packed AHB5 Channel Structs (Master->Slave, Slave->Master)
  // -------------------------------------------------------------------------
  typedef struct packed {
    logic [31:0] haddr;
    ahb5_trans_e htrans;
    logic        hwrite;
    ahb5_size_e  hsize;
    ahb5_burst_e hburst;
    logic [6:0]  hprot;
    logic        hmastlock;
    logic        hnonsec;     // Security-domain bit (1=NS world, 0=S world)
    logic        hexcl;       // Exclusive access
    logic [3:0]  hmaster;
    logic [31:0] hwdata;
  } ahb5_m2s_t;

  typedef struct packed {
    logic [31:0] hrdata;
    logic        hready;
    ahb5_resp_e  hresp;
    logic        hexokay;     // Exclusive okay
  } ahb5_s2m_t;

  /* verilator lint_off UNUSEDPARAM */
  // Idle constants constructed by concatenation (SV-2012 safe)
  localparam ahb5_m2s_t AHB5_M2S_IDLE = {
    32'h0000_0000,
    AHB_IDLE,
    1'b0,
    AHB_SZ_WORD,
    AHB_SINGLE,
    7'b000_0011,
    1'b0,
    1'b0,
    1'b0,
    4'd0,
    32'h0000_0000
  };

  localparam ahb5_s2m_t AHB5_S2M_IDLE = {
    32'h0000_0000,
    1'b1,
    AHB_RESP_OKAY,
    1'b0
  };

  // -------------------------------------------------------------------------
  // Packed APB4 Structs (for AHB5-to-APB Peripheral Bridge & APB Blocks)
  // -------------------------------------------------------------------------
  typedef struct packed {
    logic [31:0] paddr;
    logic        psel;
    logic        penable;
    logic        pwrite;
    logic [2:0]  pprot;       // [2]=Data(0)/Instr(1), [1]=NS(1)/S(0), [0]=Priv(1)/User(0)
    logic [3:0]  pstrb;
    logic [31:0] pwdata;
  } apb_m2s_t;

  typedef struct packed {
    logic [31:0] prdata;
    logic        pready;
    logic        pslverr;
  } apb_s2m_t;

  localparam apb_m2s_t APB_M2S_IDLE = {
    32'h0000_0000,
    1'b0,
    1'b0,
    1'b0,
    3'b000,
    4'b0000,
    32'h0000_0000
  };

  localparam apb_s2m_t APB_S2M_IDLE = {
    32'h0000_0000,
    1'b1,
    1'b0
  };
  /* verilator lint_on UNUSEDPARAM */

  // -------------------------------------------------------------------------
  // Helper Functions
  // -------------------------------------------------------------------------
  function automatic logic ahb5_is_active(input ahb5_trans_e htrans);
    return (htrans == AHB_NONSEQ) || (htrans == AHB_SEQ);
  endfunction

  // Compute little-endian 4-bit byte strobes for 32-bit AHB5 transfers
  function automatic logic [3:0] ahb5_byte_strobes(
    input logic [1:0] addr_lsb,
    input ahb5_size_e hsize
  );
    logic [3:0] strb;
    strb = 4'b0000;
    case (hsize)
      AHB_SZ_BYTE: begin
        strb = (4'b0001 << addr_lsb);
      end
      AHB_SZ_HALF: begin
        strb = addr_lsb[1] ? 4'b1100 : 4'b0011;
      end
      AHB_SZ_WORD: begin
        strb = 4'b1111;
      end
      default: begin
        strb = 4'b1111;
      end
    endcase
    return strb;
  endfunction

endpackage
