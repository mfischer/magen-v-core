# Magen V Core Architecture Reference

This document describes the architecture, parameterization, SoC memory map,
CSRs, interrupt controllers, security isolation blocks, debug subsystem, and
fault-injection hardening features shared by **Magen V** (`mgv_*`) and
**Magen V Lite** (`mgvl_*`).

## 1. Core Profiles

| Property | Magen V (`mgv_core_top` / `mgv_soc_top`) | Magen V Lite (`mgvl_core_top` / `mgvl_soc_top`) |
| --- | --- | --- |
| `CORE_PROFILE` | `magen_v_top_pkg::PROFILE_FULL` (`0`) | `magen_v_top_pkg::PROFILE_LITE` (`1`) |
| Pipeline | 3-stage in-order with BTB and RAS | 2-stage in-order |
| Instruction set | RV32IMFC + Zca/Zcf + Zba/Zbb/Zbc/Zbs + Zcb/Zcmp + Zicfilp/Zicfiss/Zimop/Zcmop + Zicsr + Zicntr + Zifencei | RV32IMC + Zba/Zbb/Zbc/Zbs + Zicfilp/Zicfiss/Zimop/Zcmop + Zicsr + Zicntr + Zifencei |
| Privilege modes | M-mode and optional U-mode (`USER_MODE_EN`) | M-mode and optional U-mode (`USER_MODE_EN`) |
| Default `PMP_REGIONS` | 16 (Smepmp enabled when `PMP_EN=1`) | 8 (Smepmp enabled when `PMP_EN=1`) |
| Default `ICACHE_KB` | 8 KB 2-way set-associative (set `0` to disable) | Not present |
| Default `TRIG_COMPS` | 6 hardware trigger comparators | 4 hardware trigger comparators |
| FPU | IEEE 754-2008 binary32 (`FPU_EN=1`) | Not present |
| Multiplier | 2-stage pipelined (`FAST_MUL=1`) or 16-cycle iterative (`FAST_MUL=0`) | Fast (`FAST_MUL=1`) or iterative (`FAST_MUL=0`) |
| Divider | Shared `magen_v_div` | Shared `magen_v_div` |

Both core profiles default to `BM_EN=1'b1` and `CFI_EN=1'b1`.

## 2. Parameterization

Key top-level parameters exposed by `mgv_soc_top`, `mgvl_soc_top`, and
`magen_v_soc_top` (integer/bit parameters only for portable SV-2012 synthesis):

| Parameter | Default (Full / Lite) | Description |
| --- | --- | --- |
| `CORE_PROFILE` | `PROFILE_FULL` / `PROFILE_LITE` | Selects Magen V or Magen V Lite inside `magen_v_soc_top` |
| `RV_IRQ_CTRL` | `RV_IRQ_CLIC` (`0`) | Interrupt controller selection: `RV_IRQ_CLIC` (`0`) or `RV_IRQ_PLIC` (`1`) |
| `CLIC_REG_IN` | `1'b0` | Register hardware IRQ inputs into `rv_clic` before arbitration (1-cycle input stage for FPGA timing closure) |
| `CLIC_REG_OUT` | `1'b0` | Register `rv_clic` `clic_irq_o` output (flushed on `rst`, `irq_ack`, or APB write; breaks comparator tree off core fetch path) |
| `PMP_EN` | `1'b1` | Enable PMP and Smepmp (`rv_pmp`) |
| `PMP_REGIONS` | `16` / `8` | Number of PMP entries (1..16) |
| `USER_MODE_EN` | `1'b1` | Enable U-mode execution |
| `WG_EN` | `1'b1` | Enable RISC-V Worlds (Smwid/Smlwid/Smlwidlist) and IOPMP v1.0 (`rv_iopmp`) |
| `DBG_EN` | `1'b1` | Enable JTAG DTM (`rv_dtm`), Debug Module (`rv_dm`), and Sdtrig triggers |
| `FAST_MUL` | `1'b1` | `1`: fast pipelined multiplier; `0`: iterative low-area multiplier |
| `BM_EN` | `1'b1` | Enable Zba/Zbb/Zbc/Zbs bit-manipulation instructions |
| `FPU_EN` | `1'b1` / — | Enable RV32F single-precision FPU (`mgv_fpu_wrap`) on Magen V |
| `CFI_EN` | `1'b1` | Enable Zicfilp, Zicfiss, Zimop, and Zcmop (`mgv_cfi`) |
| `ZCB_EN` | `1'b1` / — | Enable Zcb 16-bit compressed instructions on Magen V |
| `ZCMP_EN` | `1'b1` / — | Enable Zcmp push/pop/move compressed instructions on Magen V |
| `ICACHE_KB` | `8` / — | 2-way I-cache size in KB on Magen V (`0` bypasses cache) |
| `FI_HARDEN_EN` | `1'b0` | Enable DCLS wrapper and Hamming-(8,4) FSM fault detection |
| `ECC_EN` | `1'b0` | Enable Hsiao (39,32) SECDED ECC on SRAMs, I-cache, and register files |
| `DCLS_SKEW_CYCLES` | `2` | Temporal skew between primary and checker cores when `FI_HARDEN_EN=1` |
| `NUM_IRQS` | `64` | Number of external SoC interrupt lines |
| `CODE_KB` / `DATA_KB` | `128` / `128` | Code and Data SRAM sizes in KB |
| `INIT_PC` | `32'h0000_0000` | Reset program counter |
| `HART_ID` | `32'h0000_0000` | Value exposed in `mhartid` |

## 3. SoC Memory Map and Interconnect

The SoC uses a 3-master AHB5 interconnect matrix (`magen_v_ahb5_matrix`):

1. **Instruction master** (`cahb`): instruction fetch bus (via 2-way I-cache on Magen V).
2. **Data master** (`sahb`): load/store bus.
3. **Debug SBA master** (`sba`): Debug Module System Bus Access, routed through
   `rv_iopmp` when `WG_EN=1`.

An AHB5-to-APB4 bridge (`magen_v_ahb5_to_apb`) and World Peripheral Protection
Controller (`magen_v_wpp`) decode system peripherals on a **flat address map**
with no bit-28 dual aliasing. An optional AHB5-to-AXI4 bridge
(`magen_v_ahb5_to_axi4`) maps the expansion BRAM window when enabled.

| Address Range | Peripheral / Region | Notes |
| --- | --- | --- |
| `0x0000_0000`–`0x0FFF_FFFF` | Code SRAM | Via `magen_v_ahb5_sram_wmp` (wraps `u_code_sram`) |
| `0x2000_0000`–`0x2FFF_FFFF` | Data SRAM | Via `magen_v_ahb5_sram_wmp` (wraps `u_data_sram`) |
| `0x4000_0000` (4 KB) | APB Timer 0 | Magen V 32-bit timer (`DEV_ID = 0x4D56_5002`, IRQ 3) |
| `0x4000_1000` (4 KB) | APB Timer 1 | Magen V 32-bit timer (`DEV_ID = 0x4D56_5002`, IRQ 4) |
| `0x4001_0000` (4 KB) | APB GPIO 0 | `sifive,gpio0`-compatible 16-bit I/O (IRQ 6) |
| `0x4002_0000` (4 KB) | APB UART 0 | NS16550A-compatible, `reg-shift=2` (IRQs: 32 RX, 33 TX, 42 combined, 47 overrun) |
| `0x4004_0000` (4 KB) | Syscon | `sifive,test1`-compatible; trusted WID 0 only (`0x7777` reset, `0x5555`/`0x3333` status) |
| `0x4005_0000` (4 KB) | WPP Ctrl | `magen_v_wpp` peripheral protection controller; trusted WID 0 only (IRQ 10) |
| `0x4006_0000` (4 KB) | Code WMP Ctrl | `magen_v_ahb5_sram_wmp` (`DEV_ID = 0x4D56_5004`); trusted WID 0 only (IRQ 9) |
| `0x4006_1000` (4 KB) | Data WMP Ctrl | `magen_v_ahb5_sram_wmp` (`DEV_ID = 0x4D56_5004`); trusted WID 0 only (IRQ 9) |
| `0x4007_0000` (4 KB) | FI Ctrl | `magen_v_fi_ctrl` fault aggregation; trusted WID 0 only (IRQ 11) |
| `0x4009_0000`–`0x4009_3FFF` | RV IOPMP v1.0 | Present when `WG_EN=1`; trusted WID 0 only (IRQ 12) |
| `0x4800_0000`–`0x4800_FFFF` | RV CLINT | `msip`, `mtimecmp`, `mtime`; trusted WID 0 only |
| `0x4C00_0000`–`0x4CFF_FFFF` | RV CLIC or PLIC | Selected by `RV_IRQ_CTRL`; trusted WID 0 only |
| `0x6000_0000`–`0x6FFF_FFFF` | Expansion AXI4 BRAM | Present when `EXT_AXI_EN=1` |

Bare-metal test binaries link code/rodata in `0x0000_0000` (128 KB) and
data/bss/stack in `0x2000_0000` (128 KB), with initial stack pointer
`0x2000_7FE0`.

### Native SoC Peripherals

All SoC peripherals use clean-room, vendor-neutral register maps:

- **APB UART 0 (`magen_v_apb_uart`, `0x4002_0000`)**: NS16550A-compatible
  word-aligned (`reg-shift=2`) registers — `0x00` `RBR`/`THR`/`DLL`, `0x04`
  `IER`/`DLM`, `0x08` `IIR`/`FCR`, `0x0C` `LCR` (reset `0x03`, 8N1), `0x10`
  `MCR`, `0x14` `LSR`, `0x18` `MSR`, `0x1C` `SCR`.
- **APB GPIO 0 (`magen_v_apb_gpio`, `0x4001_0000`)**: `sifive,gpio0`-compatible
  16-bit registers (`0x00`–`0x40`: `input_val`, `input_en`, `output_en`,
  `output_val`, `pue`, `ds`, `rise_ie`/`ip`, `fall_ie`/`ip`, `high_ie`/`ip`,
  `low_ie`/`ip`, `iof_en`/`sel`, `out_xor`) with 2-FF input synchronization.
- **APB Timer 0/1 (`magen_v_apb_timer`, `0x4000_0000` / `0x4000_1000`)**:
  minimal 32-bit down-counter with `0x00` `CFG` (`EN`, `AUTO_RELOAD`,
  `IRQ_EN`), `0x04` `CNT`, `0x08` `RELOAD`, `0x0C` `IRQ_STAT` (RW1C), `0x10`
  `DEV_ID` (`0x4D56_5002`).
- **Syscon (`0x4004_0000`)**: `sifive,test1`-compatible single-register block
  (trusted WID 0 only) — writing `0x7777` triggers a single-cycle software
  reset; `0x5555` / `0x3333` latch test pass/fail status read back at `0x00`.
- **SRAM World Memory Protection (`magen_v_ahb5_sram_wmp`, `0x4006_0000` /
  `0x4006_1000`)**: 0-wait-state AHB5-to-SRAM bridge with block-level WID
  bitmap (`WMP_CTRL`, `WMP_INFO`, `WMP_IRQ_EN`, `WMP_IRQ_STAT`,
  `WMP_VIO_ADDR`, `WMP_VIO_ATTR`, `WMP_BITMAP[i]` at `0x40 + 4*i`,
  `DEV_ID = 0x4D56_5004`).
- **World Peripheral Protection (`magen_v_wpp`, `0x4005_0000`)**: flat APB4
  decoder enforcing per-slot WID 1 and U-mode access (`WPP_CTRL`,
  `WPP_WID1_EN`, `WPP_USER_EN`, `WPP_IRQ_EN`, `WPP_IRQ_STAT`, `WPP_VIO_ADDR`,
  `DEV_ID = 0x4D56_5005`) for slots 0..3 (Timer 0, Timer 1, GPIO 0, UART 0),
  while restricting control/system slots (`0x4004_0000`–`0x4007_FFFF`) to
  trusted WID 0.

## 4. Supported CSRs

Implemented CSR addresses from `rtl/pkg/rv_isa_pkg.sv`:

| Category | CSRs (Address) |
| --- | --- |
| Floating-Point (Magen V) | `fflags` (`0x001`), `frm` (`0x002`), `fcsr` (`0x003`) |
| Shadow Stack (Zicfiss) | `ssp` (`0x011`) |
| Machine Trap & Status | `mstatus` (`0x300`), `misa` (`0x301`), `mie` (`0x304`), `mtvec` (`0x305`), `mcounteren` (`0x306`), `mtvt` (`0x307`), `menvcfg` (`0x30A`), `mstatush` (`0x310`), `menvcfgh` (`0x31A`), `mscratch` (`0x340`), `mepc` (`0x341`), `mcause` (`0x342`), `mtval` (`0x343`), `mip` (`0x344`) |
| CLIC Interrupt CSRs | `mnxti` (`0x345`), `mintthresh` (`0x347`), `mintstatus` (`0xFB1`) |
| Worlds (Smwid/Smlwid/Smlwidlist) | `mlwid` (`0x390`), `mwid` (`0x749`), `mlwidlist` (`0x74A`) |
| PMP & Smepmp | `pmpcfg0`–`pmpcfg3` (`0x3A0`–`0x3A3`), `pmpaddr0`–`pmpaddr15` (`0x3B0`–`0x3BF`), `mseccfg` (`0x747`), `mseccfgh` (`0x757`) |
| Debug Triggers (Sdtrig) | `tselect` (`0x7A0`), `tdata1` (`0x7A1`), `tdata2` (`0x7A2`), `tinfo` (`0x7A4`) |
| Debug Mode | `dcsr` (`0x7B0`), `dpc` (`0x7B1`), `dscratch0` (`0x7B2`), `dscratch1` (`0x7B3`) |
| Counters (Zicntr) | `mcycle`/`h` (`0xB00`/`0xB80`), `minstret`/`h` (`0xB02`/`0xB82`), `cycle`/`h` (`0xC00`/`0xC80`), `time`/`h` (`0xC01`/`0xC81`), `instret`/`h` (`0xC02`/`0xC82`) |
| Machine Info | `mvendorid` (`0xF11`), `marchid` (`0xF12`), `mimpid` (`0xF13`), `mhartid` (`0xF14`), `mconfigptr` (`0xF15`) |

## 5. Interrupt Controllers

### CLINT (`rv_clint`)

Mapped at `0x4800_0000`–`0x4800_FFFF`:

- `0x0000`: `msip` (bit 0 R/W, drives machine software interrupt ID 3)
- `0x4000` / `0x4004`: `mtimecmp_lo` / `mtimecmp_hi` (reset to all ones)
- `0xBFF8` / `0xBFFC`: `mtime_lo` / `mtime_hi` (reset to `0`, optional `MTIME_DIV` prescaler)
- Generates `timer_irq_o` when `mtime >= mtimecmp` (machine timer interrupt ID 7).

### CLIC (`rv_clic`, `RV_IRQ_CTRL = 0`)

Mapped at `0x4C00_0000`–`0x4CFF_FFFF` (`INTCTLBITS = 4`):

- `0x0000`: `cliccfg` (`nlbits[4:1]` R/W clamped `0..8`, `nvbits[0] = 1` RO)
- `0x0004`: `clicinfo` (total interrupts `NUM_IRQS + 16`, version `0x09`, `intctlbits`)
- `0x1000 + 4*i`: byte-addressable `{ctl, attr, ie, ip}` per interrupt
- Supports level/edge trigger polarity, selective hardware vectoring (`shv`),
  `mintstatus.mil` / `mintthresh` preemption arbitration via a balanced
  `log2(N)` comparator tree, and edge-pending clear on acknowledge.
- Vector mapping: ID 3 = `sw_irq`, ID 7 = `timer_irq`, ID 11 = `ext_irq`,
  ID `16 + k` = `irq_i[k]`.
- Optional pipeline registers (`REG_IN=1`, `REG_OUT=1`; forwarded via
  `CLIC_REG_IN`/`CLIC_REG_OUT` on `magen_v_soc_top`) break slow external IRQ
  sources and the comparator tree off the core's interrupt/fetch path for
  higher-frequency FPGA timing closure; `REG_OUT=1` clears `clic_irq_o` to
  `RV_CLIC_IRQ_IDLE` on `rst`, `irq_ack_i`, or APB register writes so edge
  acknowledges and software disables never present a stale interrupt.

### PLIC (`rv_plic`, `RV_IRQ_CTRL = 1`)

Mapped at `0x4C00_0000`–`0x4CFF_FFFF` (`PRIO_BITS = 3`, single M-mode target):

- `0x000004 + 4*(s-1)`: `priority[s]` for sources `1..NUM_IRQS`
- `0x001000 + 4*w`: `pending` bits (read-only; source 0 hardwired `0`)
- `0x002000 + 4*w`: `enable` bits (R/W; source 0 hardwired `0`)
- `0x200000`: priority threshold
- `0x200004`: claim/complete with level gateway
- Lowest interrupt ID wins priority ties via a balanced `log2(N)` comparator tree.

## 6. Security & Isolation Architecture

### PMP and Smepmp (`rv_pmp`)

- Supports OFF, TOR, NA4, and NAPOT matching across up to 16 regions with
  lowest-index priority and conservative multi-byte span checking.
- Lock bit (`L`) enforcement and full Smepmp `mseccfg` support:
  `MML` (Machine Mode Lockdown), `MMWP` (Machine Mode Whitelist Policy), and
  `RLB` (Rule Locking Bypass).
- Separate combinational lookup ports for instruction fetch (`if_req`) and
  load/store (`lsu_req`).

### RISC-V Worlds (Smwid / Smlwid / Smlwidlist)

- CSRs `mwid` (`0x749`), `mlwid` (`0x390`), and `mlwidlist` (`0x74A`) tag
  bus transactions with world identity over AHB5 `hnonsec` / APB4 `pprot[1]`.
- When `WG_EN=1`, access to `rv_clint`, `rv_clic`/`rv_plic`, and `rv_iopmp`
  configuration registers is restricted to trusted WID 0 (`pprot[1] == 0`),
  returning `pslverr` for untrusted accesses.

### IOPMP v1.0 (`rv_iopmp`)

- Guards non-CPU AHB5 masters (Debug Module SBA) on the path to the matrix.
- Evaluates `RRID (hmaster) -> MD (MDCFG) -> prioritized entry (TOR/NA4/NAPOT)`
  with full-size span checking and partial-hit violation reporting (`etype = 4`).
- Tags outbound `hnonsec` WID per RRID via `SRCMD_EN[r][31]`.
- Sticky configuration locking via `MDLCK`, `HWCFG0.enable` (W1SS),
  `SRCMD_EN.l`, and `ERR_CFG.l`.
- Returns a 2-cycle AHB5 `ERROR` or RAZ/WI response on denied transfers,
  raises `iopmp_irq_o` when `ERR_CFG.ie=1`, and supports Hamming-(8,4)
  response FSM hardening when `FI_HARDEN_EN=1`.
- 16 KB APB4 register window at `0x4009_0000`–`0x4009_3FFF` (`VERSION = 0x100`,
  `IMP = 0x4D56`, `ENTRYOFFSET = 0x2000`, `NUM_RRIDS = 4`, `NUM_MDS = 4`,
  `NUM_ENTRIES = 8`).

## 7. Control-Flow Integrity (`mgv_cfi`)

Enabled by default (`CFI_EN=1`) on both Magen V and Magen V Lite, reporting
software-check exceptions with `mcause = 18` (`RV_CAUSE_SW_CHECK`):

- **Zicfilp (forward-edge landing pads)**: active in M-mode (`mseccfg.MLPE`)
  and U-mode (`menvcfg.LPE`). Tracks expected landing pad state (`ELP`),
  saves/restores `MPELP` across traps and `MRET`, exempts indirect jumps via
  `x1`, `x5`, and `x7`, and checks `LPAD` alignment and 20-bit label against
  `x7[31:12]`. Faults report `mtval = 2` (`RV_SW_CHECK_LPE`).
- **Zicfiss (backward-edge shadow stack)**: active in U-mode (`menvcfg.SSE`).
  Manages `ssp` (`0x011`), computes push/pop addresses (`ssp - 4` / `ssp + 4`),
  checks `SSPOPCHK` return-address equality against `rs1`, and supports
  `SSPUSH`, `SSPOPCHK`, `SSRDP`, `SSAMOSWAP.W`, and compressed variants.
  Mismatch faults report `mtval = 3` (`RV_SW_CHECK_SS`).
- **Zimop / Zcmop**: implemented as may-be-operations retiring as NOPs when not
  claimed by Zicfiss.

## 8. ISA Extensions

### Bit Manipulation (`BM_EN=1`)

Both cores implement:

- **Zba**: `sh1add`, `sh2add`, `sh3add`
- **Zbb**: `andn`, `orn`, `xnor`, `clz`, `ctz`, `cpop`, `max`, `maxu`, `min`,
  `minu`, `sext.b`, `sext.h`, `zext.h`, `rol`, `ror`, `rori`, `orc.b`, `rev8`
- **Zbc**: `clmul`, `clmulh`, `clmulr`
- **Zbs**: `bclr`/`bclri`, `bext`/`bexti`, `binv`/`binvi`, `bset`/`bseti`

### Code-Size Extensions (`ZCB_EN=1`, `ZCMP_EN=1`, Magen V)

- **Zcb**: 16-bit byte/halfword loads and stores, sign/zero extensions, `c.not`,
  and `c.mul`.
- **Zcmp**: `cm.push`, `cm.pop`, `cm.popret`, `cm.popretz`, `cm.mvsa01`, and
  `cm.mva01s`.

### Single-Precision Floating Point (`FPU_EN=1`, Magen V)

- IEEE 754-2008 binary32 (`RV32F` + `Zcf`) via `mgv_fpu_wrap` and shared
  `magen_v_fp_{regfile,fma,div_sqrt,cvt}` units.
- Supports all 5 RISC-V rounding modes (RNE, RTZ, RDN, RUP, RMM), static and
  dynamic `frm`, canonical quiet NaN (`0x7FC0_0000`), `fflags`/`frm`/`fcsr`,
  single-rounding fused multiply-add, `fdiv`/`fsqrt`, integer conversions,
  `fclass`, and `mstatus.FS` dirty tracking.
- Register file supports optional Hsiao (39,32) SECDED ECC when `ECC_EN=1`.

### 2-Way Set-Associative I-Cache (`magen_v_icache_2way`, Magen V)

- Default 8 KB (128 sets x 2 ways x 32-byte lines / 8 words per line).
- Critical-word-first refill over C-AHB5, 1-bit PLRU replacement, full/VA
  invalidation, security-domain `{hnonsec, tag}` matching to prevent alias
  attacks, transparent bypass when disabled or uncacheable, optional Hsiao
  SECDED ECC (`ECC_EN=1`), and Hamming-(8,4) hardened control FSM.

## 9. JTAG Debug Subsystem (`rv_dtm`, `rv_dm`, `rv_triggers`)

Compliant with RISC-V Debug Spec 0.13.2:

- **DTM (`rv_dtm`)**: single `clk` domain with 2-FF oversampling of `jtag_tck`,
  `jtag_tms`, `jtag_tdi`, and `jtag_trst_n` (no separate TCK clock domain or
  asynchronous reset). Full 16-state IEEE 1149.1 TAP FSM with 5-bit IR
  (`BYPASS`, `IDCODE = 0x1000_0001`, `DTMCS`, `DMI`).
- **DM (`rv_dm`)**: implements `data0`, `data1`, `dmcontrol`, `dmstatus`,
  `hartinfo`, `abstractcs`, `command`, `sbcs`, `sbaddress0`, and `sbdata0`.
  Supports Access Register abstract commands (`cmdtype=0`, `aarsize=2`) for
  GPRs (`0x1000`–`0x101F`) and CSRs (`0x0000`–`0x0FFF`), plus a 32-bit AHB5
  System Bus Access (SBA) master guarded by `rv_iopmp` when `WG_EN=1`.
- **Triggers (`rv_triggers`)**: Sdtrig hardware breakpoints/watchpoints on
  instruction fetch, load, and store addresses with exception or Debug Mode
  action.

## 10. Fault-Injection Hardening

All hardening layers are selectable via `FI_HARDEN_EN`, `ECC_EN`, and
`DCLS_SKEW_CYCLES`:

- **Dual-Core Lockstep (DCLS)**: `magen_v_dcls_wrap` instantiates primary and
  checker cores separated by `DCLS_SKEW_CYCLES` cycles (default `2`) to resist
  common-mode temporal glitches. Mismatches assert `fi_lockstep_err_o`.
- **Hsiao (39,32) SECDED ECC (`magen_v_ecc_secded`)**: optimal odd-weight-column
  Hamming code (every data column weight 3, check columns weight 1). Corrects
  all 39 single-bit errors (`fi_ecc_sbe_o`) and detects all 741 double-bit
  errors plus unused syndromes (`fi_ecc_dbe_o`). Applied to Code/Data/Expansion
  SRAMs, I-cache tag/data arrays, integer GPR file, and FP register file when
  `ECC_EN=1`.
- **Extended Hamming-(8,4) Hardened FSMs**: control FSMs in `rv_dm`,
  `rv_iopmp`, `magen_v_icache_2way`, and core control units use codewords from
  `magen_v_fsm_pkg` with pairwise Hamming distance >= 4. Illegal state
  transitions assert `fi_fsm_err_o` and recover safely.
- **Fault Aggregation Controller (`magen_v_fi_ctrl`)**: mapped at
  `0x4007_0000` (trusted privileged access only). Tracks sticky fault status
  (`FI_STAT`), interrupt and lockup policy (`FI_CTRL`), saturating SBE/DBE
  counters (`FI_SBE_CNT`, `FI_DBE_CNT`), and first-fault syndrome
  (`FI_FIRST_CAUSE`), driving IRQ 11 and top-level `security_fault_o`.
