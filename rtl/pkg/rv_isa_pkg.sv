// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
//
// RISC-V RV32IMFC / Zba / Zbb / Zbc / Zbs / Zicsr / Zicntr / Zifencei /
// Zicfilp / Zicfiss / Smepmp / CLIC / Debug contract package for Magen V Lite
// (mgvl_) and Magen V (mgv_).
// SV-2012 subset (explicit enum widths, concatenation idle constants, no
// '{...} assignment patterns).

package rv_isa_pkg;
  /* verilator lint_off UNUSEDPARAM */

  // -------------------------------------------------------------------------
  // Explicitly Sized Privilege & Operation Enumerations
  // -------------------------------------------------------------------------
  typedef enum logic [1:0] {
    RV_PRIV_U = 2'b00,
    RV_PRIV_S = 2'b01,
    RV_PRIV_M = 2'b11
  } rv_priv_e;

  typedef enum logic [3:0] {
    RV_ALU_ADD   = 4'd0,
    RV_ALU_SUB   = 4'd1,
    RV_ALU_SLT   = 4'd2,
    RV_ALU_SLTU  = 4'd3,
    RV_ALU_XOR   = 4'd4,
    RV_ALU_OR    = 4'd5,
    RV_ALU_AND   = 4'd6,
    RV_ALU_SLL   = 4'd7,
    RV_ALU_SRL   = 4'd8,
    RV_ALU_SRA   = 4'd9,
    RV_ALU_LUI   = 4'd10,
    RV_ALU_AUIPC = 4'd11
  } rv_alu_op_e;

  typedef enum logic [3:0] {
    RV_BR_NONE = 4'd0,
    RV_BR_EQ   = 4'd1,
    RV_BR_NE   = 4'd2,
    RV_BR_LT   = 4'd3,
    RV_BR_GE   = 4'd4,
    RV_BR_LTU  = 4'd5,
    RV_BR_GEU  = 4'd6,
    RV_BR_JAL  = 4'd7,
    RV_BR_JALR = 4'd8
  } rv_br_op_e;

  typedef enum logic [2:0] {
    RV_MUL_NONE   = 3'd0,
    RV_MUL        = 3'd1,
    RV_MULH       = 3'd2,
    RV_MULHSU     = 3'd3,
    RV_MULHU      = 3'd4
  } rv_mul_op_e;

  typedef enum logic [2:0] {
    RV_DIV_NONE = 3'd0,
    RV_DIV      = 3'd1,
    RV_DIVU     = 3'd2,
    RV_REM      = 3'd3,
    RV_REMU     = 3'd4
  } rv_div_op_e;

  typedef enum logic [1:0] {
    DIV_NONE = 2'd0,
    DIV_SDIV = 2'd1,
    DIV_UDIV = 2'd2
  } div_op_e;

  typedef enum logic [3:0] {
    FPU_NONE    = 4'd0,
    FPU_ADD     = 4'd1,
    FPU_SUB     = 4'd2,
    FPU_MUL     = 4'd3,
    FPU_DIV     = 4'd4,
    FPU_SQRT    = 4'd5,
    FPU_FMA     = 4'd6,
    FPU_FMS     = 4'd7,
    FPU_FNMA    = 4'd8,
    FPU_FNMS    = 4'd9,
    FPU_CVT_I2F = 4'd10,
    FPU_CVT_F2I = 4'd11
  } fpu_op_e;

  typedef enum logic [3:0] {
    RV_LSU_NONE = 4'd0,
    RV_LSU_LB   = 4'd1,
    RV_LSU_LH   = 4'd2,
    RV_LSU_LW   = 4'd3,
    RV_LSU_LBU  = 4'd4,
    RV_LSU_LHU  = 4'd5,
    RV_LSU_SB   = 4'd6,
    RV_LSU_SH   = 4'd7,
    RV_LSU_SW   = 4'd8
  } rv_lsu_op_e;

  typedef enum logic [1:0] {
    RV_CSR_NONE = 2'd0,
    RV_CSR_RW   = 2'd1,
    RV_CSR_RS   = 2'd2,
    RV_CSR_RC   = 2'd3
  } rv_csr_op_e;

  typedef enum logic [3:0] {
    RV_SYS_NONE    = 4'd0,
    RV_SYS_ECALL   = 4'd1,
    RV_SYS_EBREAK  = 4'd2,
    RV_SYS_MRET    = 4'd3,
    RV_SYS_DRET    = 4'd4,
    RV_SYS_WFI     = 4'd5,
    RV_SYS_FENCE   = 4'd6,
    RV_SYS_FENCE_I = 4'd7
  } rv_sys_op_e;

  typedef enum logic [4:0] {
    RV_BM_NONE   = 5'd0,
    // Zba
    RV_BM_SH1ADD = 5'd1,
    RV_BM_SH2ADD = 5'd2,
    RV_BM_SH3ADD = 5'd3,
    // Zbb
    RV_BM_ANDN   = 5'd4,
    RV_BM_ORN    = 5'd5,
    RV_BM_XNOR   = 5'd6,
    RV_BM_CLZ    = 5'd7,
    RV_BM_CTZ    = 5'd8,
    RV_BM_CPOP   = 5'd9,
    RV_BM_MAX    = 5'd10,
    RV_BM_MAXU   = 5'd11,
    RV_BM_MIN    = 5'd12,
    RV_BM_MINU   = 5'd13,
    RV_BM_SEXT_B = 5'd14,
    RV_BM_SEXT_H = 5'd15,
    RV_BM_ZEXT_H = 5'd16,
    RV_BM_ROL    = 5'd17,
    RV_BM_ROR    = 5'd18,
    RV_BM_ORC_B  = 5'd19,
    RV_BM_REV8   = 5'd20,
    // Zbs
    RV_BM_BCLR   = 5'd21,
    RV_BM_BEXT   = 5'd22,
    RV_BM_BINV   = 5'd23,
    RV_BM_BSET   = 5'd24,
    // Zbc
    RV_BM_CLMUL  = 5'd25,
    RV_BM_CLMULH = 5'd26,
    RV_BM_CLMULR = 5'd27
  } rv_bm_op_e;

  typedef enum logic [4:0] {
    RV_FP_OP_NONE      = 5'd0,
    RV_FP_OP_FLW       = 5'd1,
    RV_FP_OP_FSW       = 5'd2,
    RV_FP_OP_FMADD     = 5'd3,
    RV_FP_OP_FMSUB     = 5'd4,
    RV_FP_OP_FNMSUB    = 5'd5,
    RV_FP_OP_FNMADD    = 5'd6,
    RV_FP_OP_FADD      = 5'd7,
    RV_FP_OP_FSUB      = 5'd8,
    RV_FP_OP_FMUL      = 5'd9,
    RV_FP_OP_FDIV      = 5'd10,
    RV_FP_OP_FSQRT     = 5'd11,
    RV_FP_OP_FSGNJ     = 5'd12,
    RV_FP_OP_FSGNJN    = 5'd13,
    RV_FP_OP_FSGNJX    = 5'd14,
    RV_FP_OP_FMIN      = 5'd15,
    RV_FP_OP_FMAX      = 5'd16,
    RV_FP_OP_FCVT_W_S  = 5'd17,
    RV_FP_OP_FCVT_WU_S = 5'd18,
    RV_FP_OP_FMV_X_W   = 5'd19,
    RV_FP_OP_FEQ       = 5'd20,
    RV_FP_OP_FLT       = 5'd21,
    RV_FP_OP_FLE       = 5'd22,
    RV_FP_OP_FCLASS    = 5'd23,
    RV_FP_OP_FCVT_S_W  = 5'd24,
    RV_FP_OP_FCVT_S_WU = 5'd25,
    RV_FP_OP_FMV_W_X   = 5'd26
  } rv_fp_op_e;

  typedef enum logic [2:0] {
    RV_CFI_NONE      = 3'd0,
    RV_CFI_LPAD      = 3'd1,
    RV_CFI_SSPUSH    = 3'd2,
    RV_CFI_SSPOPCHK  = 3'd3,
    RV_CFI_SSRD      = 3'd4,
    RV_CFI_SSAMOSWAP = 3'd5,
    RV_CFI_MOP_NOP   = 3'd6
  } rv_cfi_op_e;

  typedef enum logic [2:0] {
    RV_ZCMP_NONE    = 3'd0,
    RV_ZCMP_PUSH    = 3'd1,
    RV_ZCMP_POP     = 3'd2,
    RV_ZCMP_POPRET  = 3'd3,
    RV_ZCMP_POPRETZ = 3'd4,
    RV_ZCMP_MVSA01  = 3'd5,
    RV_ZCMP_MVA01S  = 3'd6
  } rv_zcmp_op_e;

  // -------------------------------------------------------------------------
  // Exception Causes & Standard Machine Interrupt IDs
  // -------------------------------------------------------------------------
  localparam logic [30:0] RV_CAUSE_INSN_MISALIGN  = 31'd0;
  localparam logic [30:0] RV_CAUSE_INSN_ACCESS    = 31'd1;
  localparam logic [30:0] RV_CAUSE_ILLEGAL_INSN   = 31'd2;
  localparam logic [30:0] RV_CAUSE_BREAKPOINT     = 31'd3;
  localparam logic [30:0] RV_CAUSE_LOAD_MISALIGN  = 31'd4;
  localparam logic [30:0] RV_CAUSE_LOAD_ACCESS    = 31'd5;
  localparam logic [30:0] RV_CAUSE_STORE_MISALIGN = 31'd6;
  localparam logic [30:0] RV_CAUSE_STORE_ACCESS   = 31'd7;
  localparam logic [30:0] RV_CAUSE_ECALL_U        = 31'd8;
  localparam logic [30:0] RV_CAUSE_ECALL_M        = 31'd11;
  localparam logic [30:0] RV_CAUSE_SW_CHECK       = 31'd18;

  localparam logic [31:0] RV_SW_CHECK_LPE         = 32'd2;
  localparam logic [31:0] RV_SW_CHECK_SS          = 32'd3;

  localparam logic [11:0] RV_IRQ_MSI = 12'd3;
  localparam logic [11:0] RV_IRQ_MTI = 12'd7;
  localparam logic [11:0] RV_IRQ_MEI = 12'd11;

  // -------------------------------------------------------------------------
  // Control and Status Register (CSR) Addresses
  // -------------------------------------------------------------------------
  localparam logic [11:0] CSR_FFLAGS     = 12'h001;
  localparam logic [11:0] CSR_FRM        = 12'h002;
  localparam logic [11:0] CSR_FCSR       = 12'h003;
  localparam logic [11:0] CSR_SSP        = 12'h011;

  localparam logic [11:0] CSR_MSTATUS    = 12'h300;
  localparam logic [11:0] CSR_MISA       = 12'h301;
  localparam logic [11:0] CSR_MIE        = 12'h304;
  localparam logic [11:0] CSR_MTVEC      = 12'h305;
  localparam logic [11:0] CSR_MCOUNTEREN = 12'h306;
  localparam logic [11:0] CSR_MTVT       = 12'h307;
  localparam logic [11:0] CSR_MENVCFG    = 12'h30A;
  localparam logic [11:0] CSR_MSTATUSH   = 12'h310;
  localparam logic [11:0] CSR_MENVCFGH   = 12'h31A;
  localparam logic [11:0] CSR_MSCRATCH   = 12'h340;
  localparam logic [11:0] CSR_MEPC       = 12'h341;
  localparam logic [11:0] CSR_MCAUSE     = 12'h342;
  localparam logic [11:0] CSR_MTVAL      = 12'h343;
  localparam logic [11:0] CSR_MIP        = 12'h344;
  localparam logic [11:0] CSR_MNXTI      = 12'h345;
  localparam logic [11:0] CSR_MINTTHRESH = 12'h347;
  localparam logic [11:0] CSR_MLWID      = 12'h390;

  localparam logic [11:0] CSR_PMPCFG0    = 12'h3A0;
  localparam logic [11:0] CSR_PMPCFG1    = 12'h3A1;
  localparam logic [11:0] CSR_PMPCFG2    = 12'h3A2;
  localparam logic [11:0] CSR_PMPCFG3    = 12'h3A3;

  localparam logic [11:0] CSR_PMPADDR0   = 12'h3B0;
  localparam logic [11:0] CSR_PMPADDR1   = 12'h3B1;
  localparam logic [11:0] CSR_PMPADDR2   = 12'h3B2;
  localparam logic [11:0] CSR_PMPADDR3   = 12'h3B3;
  localparam logic [11:0] CSR_PMPADDR4   = 12'h3B4;
  localparam logic [11:0] CSR_PMPADDR5   = 12'h3B5;
  localparam logic [11:0] CSR_PMPADDR6   = 12'h3B6;
  localparam logic [11:0] CSR_PMPADDR7   = 12'h3B7;
  localparam logic [11:0] CSR_PMPADDR8   = 12'h3B8;
  localparam logic [11:0] CSR_PMPADDR9   = 12'h3B9;
  localparam logic [11:0] CSR_PMPADDR10  = 12'h3BA;
  localparam logic [11:0] CSR_PMPADDR11  = 12'h3BB;
  localparam logic [11:0] CSR_PMPADDR12  = 12'h3BC;
  localparam logic [11:0] CSR_PMPADDR13  = 12'h3BD;
  localparam logic [11:0] CSR_PMPADDR14  = 12'h3BE;
  localparam logic [11:0] CSR_PMPADDR15  = 12'h3BF;

  localparam logic [11:0] CSR_MSECCFG    = 12'h747;
  localparam logic [11:0] CSR_MWID       = 12'h749;
  localparam logic [11:0] CSR_MLWIDLIST  = 12'h74A;
  localparam logic [11:0] CSR_MSECCFGH   = 12'h757;

  localparam logic [11:0] CSR_TSELECT    = 12'h7A0;
  localparam logic [11:0] CSR_TDATA1     = 12'h7A1;
  localparam logic [11:0] CSR_TDATA2     = 12'h7A2;
  localparam logic [11:0] CSR_TINFO      = 12'h7A4;

  localparam logic [11:0] CSR_DCSR       = 12'h7B0;
  localparam logic [11:0] CSR_DPC        = 12'h7B1;
  localparam logic [11:0] CSR_DSCRATCH0  = 12'h7B2;
  localparam logic [11:0] CSR_DSCRATCH1  = 12'h7B3;

  localparam logic [11:0] CSR_MCYCLE     = 12'hB00;
  localparam logic [11:0] CSR_MINSTRET   = 12'hB02;
  localparam logic [11:0] CSR_MCYCLEH    = 12'hB80;
  localparam logic [11:0] CSR_MINSTRETH  = 12'hB82;

  localparam logic [11:0] CSR_CYCLE      = 12'hC00;
  localparam logic [11:0] CSR_TIME       = 12'hC01;
  localparam logic [11:0] CSR_INSTRET    = 12'hC02;
  localparam logic [11:0] CSR_CYCLEH     = 12'hC80;
  localparam logic [11:0] CSR_TIMEH      = 12'hC81;
  localparam logic [11:0] CSR_INSTRETH   = 12'hC82;

  localparam logic [11:0] CSR_MVENDORID  = 12'hF11;
  localparam logic [11:0] CSR_MARCHID    = 12'hF12;
  localparam logic [11:0] CSR_MIMPID     = 12'hF13;
  localparam logic [11:0] CSR_MHARTID    = 12'hF14;
  localparam logic [11:0] CSR_MCONFIGPTR = 12'hF15;
  localparam logic [11:0] CSR_MINTSTATUS = 12'hFB1;

  // -------------------------------------------------------------------------
  // Packed Boundary Structs
  // -------------------------------------------------------------------------
  typedef struct packed {
    logic [31:0] addr;
    logic [1:0]  size;
    logic        is_exec;
    logic        is_write;
    rv_priv_e    priv;
    logic        debug_mode;
  } rv_pmp_req_t;

  typedef struct packed {
    logic allow;
    logic fault;
  } rv_pmp_resp_t;

  typedef struct packed {
    logic        valid;
    logic [11:0] id;
    logic [7:0]  level;
    logic        shv;
    rv_priv_e    priv;
  } rv_clic_irq_t;

  typedef struct packed {
    logic        halt_req;
    logic        resume_req;
    logic        hart_reset;
    logic        reg_req;
    logic        reg_wr;
    logic [15:0] reg_addr;
    logic [31:0] reg_wdata;
  } rv_dm_core_req_t;

  typedef struct packed {
    logic        halted;
    logic        running;
    logic        havereset;
    logic        reg_ready;
    logic        reg_err;
    logic [31:0] reg_rdata;
  } rv_dm_core_resp_t;

  typedef struct packed {
    logic if_hit;
    logic ld_hit;
    logic st_hit;
    logic action_dmode;
  } rv_trig_hit_t;

  typedef struct packed {
    logic        valid;
    logic [63:0] order;
    logic [31:0] insn;
    logic        trap;
    logic        halt;
    logic        intr;
    logic [1:0]  mode;
    logic [1:0]  ixl;
    logic [4:0]  rs1_addr;
    logic [4:0]  rs2_addr;
    logic [31:0] rs1_rdata;
    logic [31:0] rs2_rdata;
    logic [4:0]  rd_addr;
    logic [31:0] rd_wdata;
    logic [31:0] pc_rdata;
    logic [31:0] pc_wdata;
    logic [31:0] mem_addr;
    logic [3:0]  mem_rmask;
    logic [3:0]  mem_wmask;
    logic [31:0] mem_rdata;
    logic [31:0] mem_wdata;
  } rvfi_t;

  // -------------------------------------------------------------------------
  // Idle Constants (Concatenation Only for SV-2012 Compatibility)
  // -------------------------------------------------------------------------
  localparam rv_clic_irq_t RV_CLIC_IRQ_IDLE = {
    1'b0,
    12'd0,
    8'd0,
    1'b0,
    RV_PRIV_M
  };

  localparam rv_dm_core_req_t RV_DM_CORE_REQ_IDLE = {
    1'b0,
    1'b0,
    1'b0,
    1'b0,
    1'b0,
    16'h0000,
    32'h0000_0000
  };

  localparam rv_dm_core_resp_t RV_DM_CORE_RESP_IDLE = {
    1'b0,
    1'b1,
    1'b0,
    1'b0,
    1'b0,
    32'h0000_0000
  };

  localparam rv_trig_hit_t RV_TRIG_HIT_IDLE = {
    1'b0,
    1'b0,
    1'b0,
    1'b0
  };

  localparam rvfi_t RVFI_IDLE = {
    1'b0,
    64'd0,
    32'h0000_0000,
    1'b0,
    1'b0,
    1'b0,
    2'b11,
    2'b01,
    5'd0,
    5'd0,
    32'h0000_0000,
    32'h0000_0000,
    5'd0,
    32'h0000_0000,
    32'h0000_0000,
    32'h0000_0000,
    32'h0000_0000,
    4'b0000,
    4'b0000,
    32'h0000_0000,
    32'h0000_0000
  };

  /* verilator lint_on UNUSEDPARAM */
endpackage
