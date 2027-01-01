// Copyright (c) 2026 Magen V Core Contributors
// SPDX-License-Identifier: Apache-2.0
// =======================================================================================
// Clean-room RV32I + Zca (RV32C) single-step reference model written in Sail
// 0.20.3 from the ratified RISC-V ISA specifications, compiled via Sail --sv
// to SystemVerilog for formal equivalence checking against mgvl_core_top (+RVFI).
//
// Note: RV32M (MUL*/DIV*/REM*), CSR/system ops, and PMP/debug traps are
// verified separately (riscv-formal with RISCV_FORMAL_ALTOPS, fv_rv_div
// k-induction, sail_riscv_sim cosim, and unit SBY proofs).
// =======================================================================================

default Order dec

$include <prelude.sail>
$include <arith.sail>
$include <vector_dec.sail>
$include <generic_equality.sail>

overload operator ^ = {xor_vec}
overload operator - = {sub_bits}

struct rvfi_ref_t = {
  supported : bool,
  illegal   : bool,
  trap      : bool,
  rd_addr   : bits(5),
  rd_wdata  : bits(32),
  pc_wdata  : bits(32),
  mem_addr  : bits(32),
  mem_rmask : bits(4),
  mem_wmask : bits(4),
  mem_wdata : bits(32),
}

function empty_ref(next_pc : bits(32)) -> rvfi_ref_t = struct {
  supported = false,
  illegal   = false,
  trap      = false,
  rd_addr   = 0b00000,
  rd_wdata  = 0x00000000,
  pc_wdata  = next_pc,
  mem_addr  = 0x00000000,
  mem_rmask = 0b0000,
  mem_wmask = 0b0000,
  mem_wdata = 0x00000000,
}

function rd_write_ref(rd : bits(5), data : bits(32), next_pc : bits(32)) -> rvfi_ref_t = struct {
  supported = true,
  illegal   = false,
  trap      = false,
  rd_addr   = rd,
  rd_wdata  = if rd == 0b00000 then 0x00000000 else data,
  pc_wdata  = next_pc,
  mem_addr  = 0x00000000,
  mem_rmask = 0b0000,
  mem_wmask = 0b0000,
  mem_wdata = 0x00000000,
}

function trap_ref(mtvec_base : bits(32)) -> rvfi_ref_t = struct {
  supported = true,
  illegal   = false,
  trap      = true,
  rd_addr   = 0b00000,
  rd_wdata  = 0x00000000,
  pc_wdata  = mtvec_base,
  mem_addr  = 0x00000000,
  mem_rmask = 0b0000,
  mem_wmask = 0b0000,
  mem_wdata = 0x00000000,
}

function illegal_ref(mtvec_base : bits(32)) -> rvfi_ref_t = struct {
  supported = true,
  illegal   = true,
  trap      = true,
  rd_addr   = 0b00000,
  rd_wdata  = 0x00000000,
  pc_wdata  = mtvec_base,
  mem_addr  = 0x00000000,
  mem_rmask = 0b0000,
  mem_wmask = 0b0000,
  mem_wdata = 0x00000000,
}

function creg2reg(c : bits(3)) -> bits(5) = 0b01 @ c

function sext12(imm : bits(12)) -> bits(32) = sail_sign_extend(imm, 32)
function sext13(imm : bits(13)) -> bits(32) = sail_sign_extend(imm, 32)
function sext21(imm : bits(21)) -> bits(32) = sail_sign_extend(imm, 32)

function shl32(v : bits(32), sh : bits(5)) -> bits(32) =
  sail_shiftleft(v, unsigned(sh))

function srl32(v : bits(32), sh : bits(5)) -> bits(32) =
  sail_shiftright(v, unsigned(sh))

function sra32(v : bits(32), sh : bits(5)) -> bits(32) =
  sail_arith_shiftright(v, unsigned(sh))

function slt32_s(a : bits(32), b : bits(32)) -> bits(32) =
  if signed(a) < signed(b) then 0x00000001 else 0x00000000

function slt32_u(a : bits(32), b : bits(32)) -> bits(32) =
  if unsigned(a) < unsigned(b) then 0x00000001 else 0x00000000

function exec_load(
  addr       : bits(32),
  rd         : bits(5),
  funct3     : bits(3),
  mem_rdata  : bits(32),
  next_pc    : bits(32),
  mtvec_base : bits(32)
) -> rvfi_ref_t = {
  let off     : bits(2)  = addr[1..0];
  let aligned : bits(32) = addr[31..2] @ 0b00;
  let shifted : bits(32) = srl32(mem_rdata, off @ 0b000);
  match funct3 {
    0b000 => { // LB
      let mask : bits(4) = sail_shiftleft(0b0001, unsigned(off));
      struct {
        supported = true,
        illegal   = false,
        trap      = false,
        rd_addr   = rd,
        rd_wdata  = if rd == 0b00000 then 0x00000000 else sail_sign_extend(shifted[7..0], 32),
        pc_wdata  = next_pc,
        mem_addr  = aligned,
        mem_rmask = mask,
        mem_wmask = 0b0000,
        mem_wdata = 0x00000000,
      }
    },
    0b001 => { // LH
      if off[0] == 0b1 then trap_ref(mtvec_base)
      else {
        let mask : bits(4) = if off[1] == 0b1 then 0b1100 else 0b0011;
        struct {
          supported = true,
          illegal   = false,
          trap      = false,
          rd_addr   = rd,
          rd_wdata  = if rd == 0b00000 then 0x00000000 else sail_sign_extend(shifted[15..0], 32),
          pc_wdata  = next_pc,
          mem_addr  = aligned,
          mem_rmask = mask,
          mem_wmask = 0b0000,
          mem_wdata = 0x00000000,
        }
      }
    },
    0b010 => { // LW
      if off != 0b00 then trap_ref(mtvec_base)
      else struct {
        supported = true,
        illegal   = false,
        trap      = false,
        rd_addr   = rd,
        rd_wdata  = if rd == 0b00000 then 0x00000000 else mem_rdata,
        pc_wdata  = next_pc,
        mem_addr  = aligned,
        mem_rmask = 0b1111,
        mem_wmask = 0b0000,
        mem_wdata = 0x00000000,
      }
    },
    0b100 => { // LBU
      let mask : bits(4) = sail_shiftleft(0b0001, unsigned(off));
      struct {
        supported = true,
        illegal   = false,
        trap      = false,
        rd_addr   = rd,
        rd_wdata  = if rd == 0b00000 then 0x00000000 else sail_zero_extend(shifted[7..0], 32),
        pc_wdata  = next_pc,
        mem_addr  = aligned,
        mem_rmask = mask,
        mem_wmask = 0b0000,
        mem_wdata = 0x00000000,
      }
    },
    0b101 => { // LHU
      if off[0] == 0b1 then trap_ref(mtvec_base)
      else {
        let mask : bits(4) = if off[1] == 0b1 then 0b1100 else 0b0011;
        struct {
          supported = true,
          illegal   = false,
          trap      = false,
          rd_addr   = rd,
          rd_wdata  = if rd == 0b00000 then 0x00000000 else sail_zero_extend(shifted[15..0], 32),
          pc_wdata  = next_pc,
          mem_addr  = aligned,
          mem_rmask = mask,
          mem_wmask = 0b0000,
          mem_wdata = 0x00000000,
        }
      }
    },
    _ => illegal_ref(mtvec_base),
  }
}

function exec_store(
  addr       : bits(32),
  rs2_val    : bits(32),
  funct3     : bits(3),
  next_pc    : bits(32),
  mtvec_base : bits(32)
) -> rvfi_ref_t = {
  let off     : bits(2)  = addr[1..0];
  let aligned : bits(32) = addr[31..2] @ 0b00;
  let wdata_b : bits(32) = shl32(sail_zero_extend(rs2_val[7..0], 32), off @ 0b000);
  let wdata_h : bits(32) = if off[1] == 0b1 then rs2_val[15..0] @ 0x0000 else 0x0000 @ rs2_val[15..0];
  match funct3 {
    0b000 => { // SB
      let mask : bits(4) = sail_shiftleft(0b0001, unsigned(off));
      struct {
        supported = true,
        illegal   = false,
        trap      = false,
        rd_addr   = 0b00000,
        rd_wdata  = 0x00000000,
        pc_wdata  = next_pc,
        mem_addr  = aligned,
        mem_rmask = 0b0000,
        mem_wmask = mask,
        mem_wdata = wdata_b,
      }
    },
    0b001 => { // SH
      if off[0] == 0b1 then trap_ref(mtvec_base)
      else {
        let mask : bits(4) = if off[1] == 0b1 then 0b1100 else 0b0011;
        struct {
          supported = true,
          illegal   = false,
          trap      = false,
          rd_addr   = 0b00000,
          rd_wdata  = 0x00000000,
          pc_wdata  = next_pc,
          mem_addr  = aligned,
          mem_rmask = 0b0000,
          mem_wmask = mask,
          mem_wdata = wdata_h,
        }
      }
    },
    0b010 => { // SW
      if off != 0b00 then trap_ref(mtvec_base)
      else struct {
        supported = true,
        illegal   = false,
        trap      = false,
        rd_addr   = 0b00000,
        rd_wdata  = 0x00000000,
        pc_wdata  = next_pc,
        mem_addr  = aligned,
        mem_rmask = 0b0000,
        mem_wmask = 0b1111,
        mem_wdata = rs2_val,
      }
    },
    _ => illegal_ref(mtvec_base),
  }
}

function exec_rvc(
  hw         : bits(16),
  pc         : bits(32),
  rs1_val    : bits(32),
  rs2_val    : bits(32),
  mem_rdata  : bits(32),
  mtvec_base : bits(32)
) -> rvfi_ref_t = {
  let next_pc : bits(32) = pc + 0x00000002;
  let op      : bits(2)  = hw[1..0];
  let funct3  : bits(3)  = hw[15..13];
  match op {
    0b00 => match funct3 {
      0b000 => { // C.ADDI4SPN
        let nzuimm : bits(10) = hw[10..7] @ hw[12..11] @ hw[5] @ hw[6] @ 0b00;
        if nzuimm == 0b0000000000 then illegal_ref(mtvec_base)
        else rd_write_ref(creg2reg(hw[4..2]), rs1_val + sail_zero_extend(nzuimm, 32), next_pc)
      },
      0b010 => { // C.LW
        let uimm : bits(7) = hw[5] @ hw[12..10] @ hw[6] @ 0b00;
        exec_load(rs1_val + sail_zero_extend(uimm, 32), creg2reg(hw[4..2]), 0b010, mem_rdata, next_pc, mtvec_base)
      },
      0b110 => { // C.SW
        let uimm : bits(7) = hw[5] @ hw[12..10] @ hw[6] @ 0b00;
        exec_store(rs1_val + sail_zero_extend(uimm, 32), rs2_val, 0b010, next_pc, mtvec_base)
      },
      _ => empty_ref(next_pc),
    },
    0b01 => match funct3 {
      0b000 => { // C.NOP / C.ADDI
        let rd  : bits(5)  = hw[11..7];
        let imm : bits(32) = sail_sign_extend(hw[12] @ hw[6..2], 32);
        rd_write_ref(rd, rs1_val + imm, next_pc)
      },
      0b001 => { // C.JAL (RV32)
        let imm : bits(12) = hw[12] @ hw[8] @ hw[10..9] @ hw[6] @ hw[7] @ hw[2] @ hw[11] @ hw[5..3] @ 0b0;
        rd_write_ref(0b00001, next_pc, pc + sail_sign_extend(imm, 32))
      },
      0b010 => { // C.LI
        let rd  : bits(5)  = hw[11..7];
        let imm : bits(32) = sail_sign_extend(hw[12] @ hw[6..2], 32);
        rd_write_ref(rd, imm, next_pc)
      },
      0b011 => { // C.ADDI16SP / C.LUI
        let rd : bits(5) = hw[11..7];
        if rd == 0b00010 then {
          let nzimm : bits(10) = hw[12] @ hw[4..3] @ hw[5] @ hw[2] @ hw[6] @ 0b0000;
          if nzimm == 0b0000000000 then illegal_ref(mtvec_base)
          else rd_write_ref(0b00010, rs1_val + sail_sign_extend(nzimm, 32), next_pc)
        } else {
          let nzimm : bits(6) = hw[12] @ hw[6..2];
          if nzimm == 0b000000 then illegal_ref(mtvec_base)
          else rd_write_ref(rd, sail_sign_extend(nzimm, 20) @ 0x000, next_pc)
        }
      },
      0b100 => {
        let rd : bits(5) = creg2reg(hw[9..7]);
        let f2 : bits(2) = hw[11..10];
        match f2 {
          0b00 => { // C.SRLI
            if hw[12] == 0b1 then illegal_ref(mtvec_base)
            else rd_write_ref(rd, srl32(rs1_val, hw[6..2]), next_pc)
          },
          0b01 => { // C.SRAI
            if hw[12] == 0b1 then illegal_ref(mtvec_base)
            else rd_write_ref(rd, sra32(rs1_val, hw[6..2]), next_pc)
          },
          0b10 => { // C.ANDI
            let imm : bits(32) = sail_sign_extend(hw[12] @ hw[6..2], 32);
            rd_write_ref(rd, rs1_val & imm, next_pc)
          },
          0b11 => {
            if hw[12] == 0b0 then {
              match hw[6..5] {
                0b00 => rd_write_ref(rd, rs1_val - rs2_val, next_pc), // C.SUB
                0b01 => rd_write_ref(rd, rs1_val ^ rs2_val, next_pc), // C.XOR
                0b10 => rd_write_ref(rd, rs1_val | rs2_val, next_pc), // C.OR
                0b11 => rd_write_ref(rd, rs1_val & rs2_val, next_pc), // C.AND
              }
            } else empty_ref(next_pc)
          },
        }
      },
      0b101 => { // C.J
        let imm : bits(12) = hw[12] @ hw[8] @ hw[10..9] @ hw[6] @ hw[7] @ hw[2] @ hw[11] @ hw[5..3] @ 0b0;
        rd_write_ref(0b00000, 0x00000000, pc + sail_sign_extend(imm, 32))
      },
      0b110 => { // C.BEQZ
        let imm : bits(9) = hw[12] @ hw[6..5] @ hw[2] @ hw[11..10] @ hw[4..3] @ 0b0;
        let target : bits(32) = if rs1_val == 0x00000000 then pc + sail_sign_extend(imm, 32) else next_pc;
        rd_write_ref(0b00000, 0x00000000, target)
      },
      0b111 => { // C.BNEZ
        let imm : bits(9) = hw[12] @ hw[6..5] @ hw[2] @ hw[11..10] @ hw[4..3] @ 0b0;
        let target : bits(32) = if rs1_val != 0x00000000 then pc + sail_sign_extend(imm, 32) else next_pc;
        rd_write_ref(0b00000, 0x00000000, target)
      },
    },
    0b10 => match funct3 {
      0b000 => { // C.SLLI
        if hw[12] == 0b1 then illegal_ref(mtvec_base)
        else rd_write_ref(hw[11..7], shl32(rs1_val, hw[6..2]), next_pc)
      },
      0b010 => { // C.LWSP
        let rd : bits(5) = hw[11..7];
        if rd == 0b00000 then illegal_ref(mtvec_base)
        else {
          let uimm : bits(8) = hw[3..2] @ hw[12] @ hw[6..4] @ 0b00;
          exec_load(rs1_val + sail_zero_extend(uimm, 32), rd, 0b010, mem_rdata, next_pc, mtvec_base)
        }
      },
      0b100 => {
        let rd  : bits(5) = hw[11..7];
        let rs2 : bits(5) = hw[6..2];
        if hw[12] == 0b0 then {
          if rs2 == 0b00000 then {
            if rd == 0b00000 then illegal_ref(mtvec_base)
            else rd_write_ref(0b00000, 0x00000000, (rs1_val[31..1] @ 0b0)) // C.JR
          } else {
            rd_write_ref(rd, rs2_val, next_pc) // C.MV
          }
        } else {
          if rs2 == 0b00000 then {
            if rd == 0b00000 then empty_ref(next_pc) // C.EBREAK handled in debug/trap checker
            else rd_write_ref(0b00001, next_pc, (rs1_val[31..1] @ 0b0)) // C.JALR
          } else {
            rd_write_ref(rd, rs1_val + rs2_val, next_pc) // C.ADD
          }
        }
      },
      0b110 => { // C.SWSP
        let uimm : bits(8) = hw[8..7] @ hw[12..9] @ 0b00;
        exec_store(rs1_val + sail_zero_extend(uimm, 32), rs2_val, 0b010, next_pc, mtvec_base)
      },
      _ => empty_ref(next_pc),
    },
    _ => empty_ref(next_pc),
  }
}

function rv32imc_step(
  insn       : bits(32),
  pc         : bits(32),
  rs1_val    : bits(32),
  rs2_val    : bits(32),
  mem_rdata  : bits(32),
  mtvec_base : bits(32)
) -> rvfi_ref_t = {
  if insn[1..0] != 0b11 then {
    exec_rvc(insn[15..0], pc, rs1_val, rs2_val, mem_rdata, mtvec_base)
  } else {
    let next_pc : bits(32) = pc + 0x00000004;
    let opcode  : bits(7)  = insn[6..0];
    let rd      : bits(5)  = insn[11..7];
    let funct3  : bits(3)  = insn[14..12];
    let funct7  : bits(7)  = insn[31..25];
    match opcode {
      0b0110111 => { // LUI
        rd_write_ref(rd, insn[31..12] @ 0x000, next_pc)
      },
      0b0010111 => { // AUIPC
        rd_write_ref(rd, pc + (insn[31..12] @ 0x000), next_pc)
      },
      0b1101111 => { // JAL
        let imm : bits(21) = insn[31] @ insn[19..12] @ insn[20] @ insn[30..21] @ 0b0;
        rd_write_ref(rd, next_pc, pc + sext21(imm))
      },
      0b1100111 => { // JALR
        if funct3 == 0b000 then {
          let sum    : bits(32) = rs1_val + sext12(insn[31..20]);
          let target : bits(32) = sum[31..1] @ 0b0;
          rd_write_ref(rd, next_pc, target)
        } else illegal_ref(mtvec_base)
      },
      0b1100011 => { // BRANCH
        let imm   : bits(13) = insn[31] @ insn[7] @ insn[30..25] @ insn[11..8] @ 0b0;
        let taken : bool = match funct3 {
          0b000 => rs1_val == rs2_val,
          0b001 => rs1_val != rs2_val,
          0b100 => signed(rs1_val) < signed(rs2_val),
          0b101 => signed(rs1_val) >= signed(rs2_val),
          0b110 => unsigned(rs1_val) < unsigned(rs2_val),
          0b111 => unsigned(rs1_val) >= unsigned(rs2_val),
          _     => false,
        };
        if (funct3 == 0b010) | (funct3 == 0b011) then illegal_ref(mtvec_base)
        else {
          let target : bits(32) = if taken then pc + sext13(imm) else next_pc;
          rd_write_ref(0b00000, 0x00000000, target)
        }
      },
      0b0000011 => { // LOAD
        exec_load(rs1_val + sext12(insn[31..20]), rd, funct3, mem_rdata, next_pc, mtvec_base)
      },
      0b0100011 => { // STORE
        let imm : bits(12) = insn[31..25] @ insn[11..7];
        exec_store(rs1_val + sext12(imm), rs2_val, funct3, next_pc, mtvec_base)
      },
      0b0010011 => { // OP-IMM
        let imm : bits(32) = sext12(insn[31..20]);
        let sh  : bits(5)  = insn[24..20];
        match funct3 {
          0b000 => rd_write_ref(rd, rs1_val + imm, next_pc),        // ADDI
          0b010 => rd_write_ref(rd, slt32_s(rs1_val, imm), next_pc), // SLTI
          0b011 => rd_write_ref(rd, slt32_u(rs1_val, imm), next_pc), // SLTIU
          0b100 => rd_write_ref(rd, rs1_val ^ imm, next_pc),        // XORI
          0b110 => rd_write_ref(rd, rs1_val | imm, next_pc),        // ORI
          0b111 => rd_write_ref(rd, rs1_val & imm, next_pc),        // ANDI
          0b001 => {
            if funct7 == 0b0000000 then rd_write_ref(rd, shl32(rs1_val, sh), next_pc)
            else illegal_ref(mtvec_base)
          },
          0b101 => {
            if funct7 == 0b0000000 then rd_write_ref(rd, srl32(rs1_val, sh), next_pc)
            else if funct7 == 0b0100000 then rd_write_ref(rd, sra32(rs1_val, sh), next_pc)
            else illegal_ref(mtvec_base)
          },
        }
      },
      0b0110011 => { // OP (RV32M excluded; verified via riscv-formal + fv_rv_div + Sail cosim)
        if funct7 == 0b0000001 then {
          empty_ref(next_pc)
        } else if funct7 == 0b0000000 then {
          let sh : bits(5) = rs2_val[4..0];
          match funct3 {
            0b000 => rd_write_ref(rd, rs1_val + rs2_val, next_pc),
            0b001 => rd_write_ref(rd, shl32(rs1_val, sh), next_pc),
            0b010 => rd_write_ref(rd, slt32_s(rs1_val, rs2_val), next_pc),
            0b011 => rd_write_ref(rd, slt32_u(rs1_val, rs2_val), next_pc),
            0b100 => rd_write_ref(rd, rs1_val ^ rs2_val, next_pc),
            0b101 => rd_write_ref(rd, srl32(rs1_val, sh), next_pc),
            0b110 => rd_write_ref(rd, rs1_val | rs2_val, next_pc),
            0b111 => rd_write_ref(rd, rs1_val & rs2_val, next_pc),
          }
        } else if funct7 == 0b0100000 then {
          let sh : bits(5) = rs2_val[4..0];
          match funct3 {
            0b000 => rd_write_ref(rd, rs1_val - rs2_val, next_pc),
            0b101 => rd_write_ref(rd, sra32(rs1_val, sh), next_pc),
            _     => illegal_ref(mtvec_base),
          }
        } else illegal_ref(mtvec_base)
      },
      _ => empty_ref(next_pc),
    }
  }
}
