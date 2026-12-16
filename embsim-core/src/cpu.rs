//! The RV32IMAFDC hart: register files, fetch/decode/execute and trap entry.

use crate::bus::{AccessWidth, BusFault, SystemBus};
use crate::csr::addr as csr_addr;
use crate::csr::{
    Csrs, MIP_MEIP, MIP_MSIP, MIP_MTIP, MSTATUS_FS, MSTATUS_FS_DIRTY, MSTATUS_MIE, MSTATUS_MPIE,
};
use crate::dcache::{CachedOp, DecodeCache};
use crate::decode::{self, AluOp, BranchCond, CsrOp, DecodedOp, FpOp, LoadKind, Reg};
use crate::fpu::{self, FpResult, Operands};
use crate::trap::{interrupt, Exception};

/// Cycle costs of the simple in-order timing model.
///
/// These numbers loosely follow a small 3-stage MCU core (single-cycle ALU,
/// one wait state on data accesses, taken-branch bubble, iterative divider).
pub mod timing {
    /// Any instruction not listed below.
    pub const BASE: u64 = 1;
    /// Loads and stores.
    pub const MEMORY: u64 = 2;
    /// Jumps and taken branches (pipeline refill).
    pub const TAKEN_BRANCH: u64 = 2;
    /// `mul*`.
    pub const MUL: u64 = 3;
    /// `div*` / `rem*`.
    pub const DIV: u64 = 34;
    /// Trap entry / `mret`.
    pub const TRAP: u64 = 3;
    /// A bus stall (e.g. flash busy): the instruction is retried.
    pub const STALL: u64 = 1;
    /// Atomic read-modify-write (`amo*.w`).
    pub const AMO: u64 = 4;
    /// Floating-point add, multiply, fused multiply-add, conversions.
    pub const FPU: u64 = 3;
    /// Floating-point divide.
    pub const FDIV: u64 = 20;
    /// Floating-point square root.
    pub const FSQRT: u64 = 24;
    /// `fld` / `fsd` (two bus words).
    pub const FMEMORY_D: u64 = 3;
}

/// What happened during one [`Cpu::step`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StepOutcome {
    /// One instruction retired normally.
    Retired,
    /// The instruction raised an exception; `pc` now points at the handler.
    Trapped(Exception),
    /// An interrupt was taken (payload: cause code without the interrupt
    /// bit); `pc` now points at the handler and nothing retired.
    Interrupt(u32),
    /// `wfi` retired: the hart would like to sleep until an interrupt.
    /// [`crate::Machine`] also reports this for every idle (fast-forward) step.
    Wfi,
    /// Reported by [`crate::Machine`] only: the hart is asleep in `wfi` and
    /// no device has any future event that could wake it.
    Halted,
    /// A device reported [`BusFault::FlashBusy`]; nothing retired and the
    /// same instruction will be retried.
    Stalled,
    /// An instruction fetch faulted at the trap vector itself, so the hart
    /// can make no further progress (double fault).
    Lockup(Exception),
}

enum Fault {
    Stall,
    Trap(Exception),
}

impl From<Exception> for Fault {
    fn from(e: Exception) -> Self {
        Fault::Trap(e)
    }
}

/// Architectural state of a [`Cpu`] (the decode cache is not state).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CpuState {
    regs: [u32; 32],
    fregs: [u64; 32],
    pc: u32,
    csrs: Csrs,
    reset_pc: u32,
    cycles: u64,
    reservation: Option<u32>,
}

/// An RV32IMAFDC machine-mode-only hart.
pub struct Cpu {
    regs: [u32; 32],
    /// Floating-point registers (single-precision values are NaN-boxed).
    fregs: [u64; 32],
    /// Program counter.
    pub pc: u32,
    /// Control and status registers.
    pub csrs: Csrs,
    reset_pc: u32,
    cycles: u64,
    dcache: DecodeCache,
    /// `lr.w` reservation (word address), cleared by `sc.w` and traps.
    reservation: Option<u32>,
    /// Bus address of the 64-bit `mtime` register backing the `time` CSR.
    time_source: Option<u32>,
}

impl Cpu {
    /// A hart that starts executing at `reset_pc`, with no decode-cache
    /// windows (see [`Cpu::cache_window`]).
    pub fn new(reset_pc: u32) -> Self {
        Self {
            regs: [0; 32],
            fregs: [0; 32],
            pc: reset_pc,
            csrs: Csrs::default(),
            reset_pc,
            cycles: 0,
            dcache: DecodeCache::new(),
            reservation: None,
            time_source: None,
        }
    }

    /// Capture architectural state.
    pub fn save_state(&self) -> CpuState {
        CpuState {
            regs: self.regs,
            fregs: self.fregs,
            pc: self.pc,
            csrs: self.csrs.clone(),
            reset_pc: self.reset_pc,
            cycles: self.cycles,
            reservation: self.reservation,
        }
    }

    /// Restore architectural state (and drop the decode cache).
    pub fn restore_state(&mut self, s: &CpuState) {
        self.regs = s.regs;
        self.fregs = s.fregs;
        self.pc = s.pc;
        self.csrs = s.csrs.clone();
        self.reset_pc = s.reset_pc;
        self.cycles = s.cycles;
        self.reservation = s.reservation;
        self.dcache.flush();
    }

    /// Enable decode caching for code fetched from `[base, base + size)`.
    pub fn cache_window(&mut self, base: u32, size: u32) {
        self.dcache.add_window(base, size);
    }

    /// Decode cache (for statistics and explicit invalidation).
    pub fn decode_cache(&mut self) -> &mut DecodeCache {
        &mut self.dcache
    }

    /// Read register `x{i}` (x0 is always zero).
    #[inline]
    pub fn reg(&self, i: Reg) -> u32 {
        self.regs[usize::from(i & 31)]
    }

    /// Write register `x{i}` (writes to x0 are discarded).
    #[inline]
    pub fn set_reg(&mut self, i: Reg, v: u32) {
        if i != 0 {
            self.regs[usize::from(i & 31)] = v;
        }
    }

    /// All 32 general-purpose registers.
    pub fn regs(&self) -> &[u32; 32] {
        &self.regs
    }

    /// All 32 floating-point registers (raw 64-bit contents; single-precision
    /// values are NaN-boxed).
    pub fn fregs(&self) -> &[u64; 32] {
        &self.fregs
    }

    /// Write floating-point register `f{i}` (raw 64-bit contents).
    pub fn set_freg(&mut self, i: Reg, v: u64) {
        self.fregs[usize::from(i & 31)] = v;
    }

    /// Virtual cycles consumed so far.
    #[inline]
    pub fn cycles(&self) -> u64 {
        self.cycles
    }

    /// Account for `n` idle cycles (e.g. while sleeping in `wfi`).
    pub fn idle(&mut self, n: u64) {
        self.cycles += n;
        self.csrs.mcycle = self.csrs.mcycle.wrapping_add(n);
    }

    /// Back the read-only `time`/`timeh` CSRs with the 64-bit memory-mapped
    /// `mtime` register at `addr` (e.g. the CLINT's). Without a source,
    /// reading `time` raises an illegal-instruction trap, which firmware may
    /// emulate.
    pub fn set_time_source(&mut self, addr: Option<u32>) {
        self.time_source = addr;
    }

    /// The current `lr.w` reservation, if any.
    pub fn reservation(&self) -> Option<u32> {
        self.reservation
    }

    /// The pc used on reset.
    pub fn reset_pc(&self) -> u32 {
        self.reset_pc
    }

    /// Change the reset vector (e.g. to the ELF entry point) and move pc there.
    pub fn set_reset_pc(&mut self, pc: u32) {
        self.reset_pc = pc;
        self.pc = pc;
    }

    /// Cold reset: clear registers and CSRs, jump to the reset vector. The
    /// virtual cycle count keeps running.
    pub fn reset(&mut self) {
        self.reservation = None;
        self.regs = [0; 32];
        self.fregs = [0; 32];
        self.csrs = Csrs::default();
        self.pc = self.reset_pc;
        self.dcache.flush();
    }

    /// Decode the instruction at `addr` without executing it (for tracing).
    /// Uses side-effect free bus peeks.
    pub fn peek_instruction(bus: &mut SystemBus, addr: u32) -> Option<(DecodedOp, u32)> {
        let b = |bus: &mut SystemBus, a: u32| bus.peek(a).map(u32::from);
        let lo = b(bus, addr)? | b(bus, addr.wrapping_add(1))? << 8;
        if decode::instruction_len(lo as u16) == 2 {
            return Some((decode::decode16(lo as u16), 2));
        }
        let hi = b(bus, addr.wrapping_add(2))? | b(bus, addr.wrapping_add(3))? << 8;
        Some((decode::decode32(lo | hi << 16), 4))
    }

    /// Fetch, decode (or hit the decode cache) and execute one instruction.
    ///
    /// Never allocates and never panics on malformed firmware: every guest
    /// error becomes an architectural trap.
    pub fn step(&mut self, bus: &mut SystemBus) -> StepOutcome {
        if let Some((lo, hi)) = bus.take_written_range() {
            self.dcache.invalidate(lo, hi);
        }
        if let Some(cause) = self.pending_interrupt() {
            self.enter_trap(self.pc, cause | 0x8000_0000, 0);
            return StepOutcome::Interrupt(cause);
        }
        let pc = self.pc;
        let entry = match self.dcache.get(pc) {
            // A cached instruction still has to wait for a busy device
            // (e.g. flash being programmed) behind its address.
            Some(_) if bus.is_stalled(pc) => return self.fault(pc, Fault::Stall),
            Some(e) => e,
            None => match Self::fetch(bus, pc) {
                Ok(e) => {
                    self.dcache.insert(pc, e);
                    e
                }
                Err(f) => return self.fault(pc, f),
            },
        };
        match self.execute(bus, pc, entry) {
            Ok(outcome) => {
                self.csrs.minstret = self.csrs.minstret.wrapping_add(1);
                outcome
            }
            Err(f) => self.fault(pc, f),
        }
    }

    /// The interrupt that would be taken before the next instruction, if
    /// any: globally enabled and both pending and enabled in `mip`/`mie`.
    /// Priority order (privileged spec): MEI, MSI, MTI.
    #[inline]
    pub fn pending_interrupt(&self) -> Option<u32> {
        if self.csrs.mstatus & MSTATUS_MIE == 0 {
            return None;
        }
        let p = self.csrs.mip & self.csrs.mie;
        if p == 0 {
            None
        } else if p & MIP_MEIP != 0 {
            Some(interrupt::MACHINE_EXTERNAL)
        } else if p & MIP_MSIP != 0 {
            Some(interrupt::MACHINE_SOFTWARE)
        } else if p & MIP_MTIP != 0 {
            Some(interrupt::MACHINE_TIMER)
        } else {
            None
        }
    }

    fn fetch(bus: &mut SystemBus, pc: u32) -> Result<CachedOp, Fault> {
        if pc & 1 != 0 {
            return Err(Exception::InstructionAddressMisaligned(pc).into());
        }
        let half = |bus: &mut SystemBus, a: u32| {
            bus.read(a, AccessWidth::HalfWord).map_err(|e| match e {
                BusFault::FlashBusy => Fault::Stall,
                _ => Fault::Trap(Exception::InstructionAccessFault(a)),
            })
        };
        let lo = half(bus, pc)?;
        if decode::instruction_len(lo as u16) == 2 {
            return Ok(CachedOp {
                op: decode::decode16(lo as u16),
                len: 2,
            });
        }
        let hi = half(bus, pc.wrapping_add(2))?;
        Ok(CachedOp {
            op: decode::decode32(lo | hi << 16),
            len: 4,
        })
    }

    fn fault(&mut self, pc: u32, f: Fault) -> StepOutcome {
        match f {
            Fault::Stall => {
                self.idle(timing::STALL);
                StepOutcome::Stalled
            }
            Fault::Trap(e) => {
                let is_fetch = matches!(
                    e,
                    Exception::InstructionAccessFault(_)
                        | Exception::InstructionAddressMisaligned(_)
                );
                if is_fetch && pc == self.csrs.trap_base() {
                    self.idle(timing::BASE);
                    return StepOutcome::Lockup(e);
                }
                self.enter_trap(pc, e.cause(), e.tval());
                StepOutcome::Trapped(e)
            }
        }
    }

    /// Take a trap: save state into `mepc`/`mcause`/`mtval`/`mstatus` and
    /// jump to `mtvec`. Interrupt causes (bit 31 set) honour vectored mode.
    pub fn enter_trap(&mut self, epc: u32, cause: u32, tval: u32) {
        self.reservation = None;
        let c = &mut self.csrs;
        c.mepc = epc & !1;
        c.mcause = cause;
        c.mtval = tval;
        let mie = c.mstatus & MSTATUS_MIE != 0;
        c.mstatus &= !(MSTATUS_MIE | MSTATUS_MPIE);
        if mie {
            c.mstatus |= MSTATUS_MPIE;
        }
        let vectored = c.mtvec & 0b11 == 1 && cause & 0x8000_0000 != 0;
        self.pc = if vectored {
            c.trap_base().wrapping_add(4 * (cause & 0x7FFF_FFFF))
        } else {
            c.trap_base()
        };
        self.idle(timing::TRAP);
    }

    #[inline]
    fn execute(
        &mut self,
        bus: &mut SystemBus,
        pc: u32,
        CachedOp { op, len }: CachedOp,
    ) -> Result<StepOutcome, Fault> {
        let next = pc.wrapping_add(u32::from(len));
        let mut new_pc = next;
        let mut cost = timing::BASE;
        let mut outcome = StepOutcome::Retired;
        match op {
            DecodedOp::Lui { rd, imm } => self.set_reg(rd, imm),
            DecodedOp::Auipc { rd, imm } => self.set_reg(rd, pc.wrapping_add(imm)),
            DecodedOp::Jal { rd, imm } => {
                new_pc = pc.wrapping_add(imm as u32);
                self.set_reg(rd, next);
                cost = timing::TAKEN_BRANCH;
            }
            DecodedOp::Jalr { rd, rs1, imm } => {
                new_pc = self.reg(rs1).wrapping_add(imm as u32) & !1;
                self.set_reg(rd, next);
                cost = timing::TAKEN_BRANCH;
            }
            DecodedOp::Branch {
                cond,
                rs1,
                rs2,
                imm,
            } => {
                let (a, b) = (self.reg(rs1), self.reg(rs2));
                let taken = match cond {
                    BranchCond::Eq => a == b,
                    BranchCond::Ne => a != b,
                    BranchCond::Lt => (a as i32) < (b as i32),
                    BranchCond::Ge => (a as i32) >= (b as i32),
                    BranchCond::Ltu => a < b,
                    BranchCond::Geu => a >= b,
                };
                if taken {
                    new_pc = pc.wrapping_add(imm as u32);
                    cost = timing::TAKEN_BRANCH;
                }
            }
            DecodedOp::Load { kind, rd, rs1, imm } => {
                let addr = self.reg(rs1).wrapping_add(imm as u32);
                let raw = bus.read(addr, kind.width()).map_err(|e| match e {
                    BusFault::FlashBusy => Fault::Stall,
                    BusFault::MisalignedAccess { .. } => {
                        Fault::Trap(Exception::LoadAddressMisaligned(addr))
                    }
                    _ => Fault::Trap(Exception::LoadAccessFault(addr)),
                })?;
                let v = match kind {
                    LoadKind::Byte => raw as u8 as i8 as i32 as u32,
                    LoadKind::HalfWord => raw as u16 as i16 as i32 as u32,
                    LoadKind::Word | LoadKind::ByteUnsigned | LoadKind::HalfWordUnsigned => raw,
                };
                self.set_reg(rd, v);
                cost = timing::MEMORY;
            }
            DecodedOp::Store {
                width,
                rs1,
                rs2,
                imm,
            } => {
                let addr = self.reg(rs1).wrapping_add(imm as u32);
                bus.write(addr, width, self.reg(rs2)).map_err(|e| match e {
                    BusFault::FlashBusy => Fault::Stall,
                    BusFault::MisalignedAccess { .. } => {
                        Fault::Trap(Exception::StoreAddressMisaligned(addr))
                    }
                    _ => Fault::Trap(Exception::StoreAccessFault(addr)),
                })?;
                cost = timing::MEMORY;
            }
            DecodedOp::AluImm { op, rd, rs1, imm } => {
                self.set_reg(rd, alu(op, self.reg(rs1), imm as u32));
            }
            DecodedOp::Alu { op, rd, rs1, rs2 } => {
                self.set_reg(rd, alu(op, self.reg(rs1), self.reg(rs2)));
                cost = match op {
                    AluOp::Mul | AluOp::Mulh | AluOp::Mulhsu | AluOp::Mulhu => timing::MUL,
                    AluOp::Div | AluOp::Divu | AluOp::Rem | AluOp::Remu => timing::DIV,
                    _ => timing::BASE,
                };
            }
            DecodedOp::Csr {
                op: cop,
                rd,
                src,
                imm,
                csr,
            } => {
                let illegal = || {
                    Fault::Trap(Exception::IllegalInstruction(encode_csr(
                        cop, rd, src, imm, csr,
                    )))
                };
                let operand = if imm { u32::from(src) } else { self.reg(src) };
                let writes = cop == CsrOp::ReadWrite || src != 0;
                let fp_csr = matches!(csr, csr_addr::FFLAGS | csr_addr::FRM | csr_addr::FCSR);
                if fp_csr && !self.csrs.fpu_enabled() {
                    return Err(illegal());
                }
                let old = match csr {
                    csr_addr::TIME | csr_addr::TIMEH => {
                        let base = self.time_source.ok_or_else(illegal)?;
                        let a = if csr == csr_addr::TIME {
                            base
                        } else {
                            base.wrapping_add(4)
                        };
                        bus.read(a, AccessWidth::Word).map_err(|_| illegal())?
                    }
                    _ => self.csrs.read(csr).map_err(|_| illegal())?,
                };
                if writes {
                    let new = match cop {
                        CsrOp::ReadWrite => operand,
                        CsrOp::ReadSet => old | operand,
                        CsrOp::ReadClear => old & !operand,
                    };
                    self.csrs.write(csr, new).map_err(|_| illegal())?;
                    if fp_csr {
                        self.csrs.mstatus |= MSTATUS_FS_DIRTY;
                    }
                }
                self.set_reg(rd, old);
            }
            DecodedOp::LoadReserved { rd, rs1 } => {
                let addr = self.reg(rs1);
                if addr & 3 != 0 {
                    return Err(Exception::LoadAddressMisaligned(addr).into());
                }
                let v = bus.read(addr, AccessWidth::Word).map_err(|e| match e {
                    BusFault::FlashBusy => Fault::Stall,
                    _ => Fault::Trap(Exception::LoadAccessFault(addr)),
                })?;
                self.reservation = Some(addr);
                self.set_reg(rd, v);
                cost = timing::MEMORY;
            }
            DecodedOp::StoreConditional { rd, rs1, rs2 } => {
                let addr = self.reg(rs1);
                if addr & 3 != 0 {
                    return Err(Exception::StoreAddressMisaligned(addr).into());
                }
                let ok = self.reservation == Some(addr);
                if ok {
                    bus.write(addr, AccessWidth::Word, self.reg(rs2))
                        .map_err(|e| amo_fault(e, addr))?;
                }
                self.reservation = None;
                self.set_reg(rd, u32::from(!ok));
                cost = timing::MEMORY;
            }
            DecodedOp::Amo { op, rd, rs1, rs2 } => {
                let addr = self.reg(rs1);
                if addr & 3 != 0 {
                    return Err(Exception::StoreAddressMisaligned(addr).into());
                }
                // Check the store side first so a write-protected or busy
                // target faults before the read has any effect.
                if bus.is_stalled(addr) {
                    return Err(Fault::Stall);
                }
                let old = bus
                    .read(addr, AccessWidth::Word)
                    .map_err(|e| amo_fault(e, addr))?;
                bus.write(addr, AccessWidth::Word, op.apply(old, self.reg(rs2)))
                    .map_err(|e| amo_fault(e, addr))?;
                self.set_reg(rd, old);
                cost = timing::AMO;
            }
            DecodedOp::FLoad {
                rd,
                rs1,
                imm,
                double,
            } => {
                self.fpu_check(bus, pc, len)?;
                let addr = self.reg(rs1).wrapping_add(imm as u32);
                let word = |bus: &mut SystemBus, a: u32| {
                    bus.read(a, AccessWidth::Word).map_err(|e| match e {
                        BusFault::FlashBusy => Fault::Stall,
                        BusFault::MisalignedAccess { .. } => {
                            Fault::Trap(Exception::LoadAddressMisaligned(addr))
                        }
                        _ => Fault::Trap(Exception::LoadAccessFault(addr)),
                    })
                };
                let lo = word(bus, addr)?;
                let v = if double {
                    let hi = word(bus, addr.wrapping_add(4))?;
                    u64::from(lo) | u64::from(hi) << 32
                } else {
                    fpu::nan_box(lo)
                };
                self.set_freg(rd, v);
                self.csrs.mstatus |= MSTATUS_FS_DIRTY;
                cost = if double {
                    timing::FMEMORY_D
                } else {
                    timing::MEMORY
                };
            }
            DecodedOp::FStore {
                rs1,
                rs2,
                imm,
                double,
            } => {
                self.fpu_check(bus, pc, len)?;
                let addr = self.reg(rs1).wrapping_add(imm as u32);
                let v = self.fregs[usize::from(rs2 & 31)];
                let fault = |e| match e {
                    BusFault::FlashBusy => Fault::Stall,
                    BusFault::MisalignedAccess { .. } => {
                        Fault::Trap(Exception::StoreAddressMisaligned(addr))
                    }
                    _ => Fault::Trap(Exception::StoreAccessFault(addr)),
                };
                if double {
                    // Check both halves first so a fault leaves memory untouched.
                    let hi_addr = addr.wrapping_add(4);
                    if bus.is_stalled(addr) || bus.is_stalled(hi_addr) {
                        return Err(Fault::Stall);
                    }
                    if addr & 3 != 0 {
                        return Err(Exception::StoreAddressMisaligned(addr).into());
                    }
                    if !bus.is_mapped(addr, 8) {
                        return Err(Exception::StoreAccessFault(addr).into());
                    }
                    bus.write(addr, AccessWidth::Word, v as u32)
                        .map_err(fault)?;
                    bus.write(hi_addr, AccessWidth::Word, (v >> 32) as u32)
                        .map_err(fault)?;
                    cost = timing::FMEMORY_D;
                } else {
                    bus.write(addr, AccessWidth::Word, v as u32)
                        .map_err(fault)?;
                    cost = timing::MEMORY;
                }
            }
            DecodedOp::Fp {
                op,
                rd,
                rs1,
                rs2,
                rs3,
                rm,
                double,
            } => {
                self.fpu_check(bus, pc, len)?;
                let rm = if rm == 7 {
                    (self.csrs.fcsr >> 5) & 0b111
                } else {
                    u32::from(rm)
                };
                let round = match fpu::rounding(rm) {
                    Some(r) => r,
                    None if op.uses_rm() => {
                        return Err(Exception::IllegalInstruction(raw_at(bus, pc, len)).into())
                    }
                    None => rustc_apfloat::Round::NearestTiesToEven,
                };
                let f = |r: Reg| self.fregs[usize::from(r & 31)];
                let a = if op.int_source() {
                    u64::from(self.reg(rs1))
                } else {
                    f(rs1)
                };
                let (res, flags) = fpu::execute(
                    op,
                    double,
                    round,
                    Operands {
                        a,
                        b: f(rs2),
                        c: f(rs3),
                    },
                );
                match res {
                    FpResult::Float(v) => self.set_freg(rd, v),
                    FpResult::Int(v) => self.set_reg(rd, v),
                }
                self.csrs.fcsr |= flags;
                self.csrs.mstatus |= MSTATUS_FS_DIRTY;
                cost = match op {
                    FpOp::Div => timing::FDIV,
                    FpOp::Sqrt => timing::FSQRT,
                    FpOp::SgnJ | FpOp::SgnJN | FpOp::SgnJX | FpOp::MvToX | FpOp::MvFromX => {
                        timing::BASE
                    }
                    _ => timing::FPU,
                };
            }
            // Memory is sequentially consistent and the decode cache is kept
            // coherent by the bus write log, so both fences are no-ops.
            DecodedOp::Fence | DecodedOp::FenceI => {}
            DecodedOp::Ecall => return Err(Exception::EcallFromM.into()),
            DecodedOp::Ebreak => return Err(Exception::Breakpoint(pc).into()),
            DecodedOp::Mret => {
                let c = &mut self.csrs;
                let mpie = c.mstatus & MSTATUS_MPIE != 0;
                c.mstatus = (c.mstatus & !MSTATUS_MIE) | MSTATUS_MPIE;
                if mpie {
                    c.mstatus |= MSTATUS_MIE;
                }
                new_pc = c.mepc;
                cost = timing::TRAP;
            }
            DecodedOp::Wfi => outcome = StepOutcome::Wfi,
            DecodedOp::Illegal { raw } => return Err(Exception::IllegalInstruction(raw).into()),
        }
        self.pc = new_pc;
        self.idle(cost);
        Ok(outcome)
    }
}

impl Cpu {
    /// F/D instructions are illegal while `mstatus.FS` is Off.
    #[inline]
    fn fpu_check(&self, bus: &mut SystemBus, pc: u32, len: u8) -> Result<(), Fault> {
        if self.csrs.mstatus & MSTATUS_FS == 0 {
            return Err(Exception::IllegalInstruction(raw_at(bus, pc, len)).into());
        }
        Ok(())
    }
}

/// The instruction bits at `pc` (for `mtval` on illegal instructions), or 0
/// if they cannot be peeked.
fn raw_at(bus: &mut SystemBus, pc: u32, len: u8) -> u32 {
    let mut v = 0u32;
    for i in 0..u32::from(len) {
        match bus.peek(pc.wrapping_add(i)) {
            Some(b) => v |= u32::from(b) << (8 * i),
            None => return 0,
        }
    }
    v
}

/// Map a bus fault on the store side of an atomic to its exception
/// (AMOs report store/AMO causes even for the read half).
fn amo_fault(e: BusFault, addr: u32) -> Fault {
    match e {
        BusFault::FlashBusy => Fault::Stall,
        BusFault::MisalignedAccess { .. } => Fault::Trap(Exception::StoreAddressMisaligned(addr)),
        _ => Fault::Trap(Exception::StoreAccessFault(addr)),
    }
}

/// Re-encode a CSR instruction (decode is bijective for these), so an
/// illegal CSR access reports the original bits in `mtval`.
fn encode_csr(op: CsrOp, rd: Reg, src: u8, imm: bool, csr: u16) -> u32 {
    let f3 = match op {
        CsrOp::ReadWrite => 1,
        CsrOp::ReadSet => 2,
        CsrOp::ReadClear => 3,
    } | if imm { 4 } else { 0 };
    u32::from(csr) << 20 | u32::from(src) << 15 | f3 << 12 | u32::from(rd) << 7 | 0x73
}

#[inline]
fn alu(op: AluOp, a: u32, b: u32) -> u32 {
    match op {
        AluOp::Add => a.wrapping_add(b),
        AluOp::Sub => a.wrapping_sub(b),
        AluOp::Sll => a << (b & 31),
        AluOp::Slt => u32::from((a as i32) < (b as i32)),
        AluOp::Sltu => u32::from(a < b),
        AluOp::Xor => a ^ b,
        AluOp::Srl => a >> (b & 31),
        AluOp::Sra => ((a as i32) >> (b & 31)) as u32,
        AluOp::Or => a | b,
        AluOp::And => a & b,
        AluOp::Mul => a.wrapping_mul(b),
        AluOp::Mulh => ((i64::from(a as i32) * i64::from(b as i32)) >> 32) as u32,
        AluOp::Mulhsu => ((i64::from(a as i32) * i64::from(b)) >> 32) as u32,
        AluOp::Mulhu => ((u64::from(a) * u64::from(b)) >> 32) as u32,
        AluOp::Div => match b {
            0 => u32::MAX,
            _ => (a as i32).wrapping_div(b as i32) as u32,
        },
        AluOp::Divu => a.checked_div(b).unwrap_or(u32::MAX),
        AluOp::Rem => match b {
            0 => a,
            _ => (a as i32).wrapping_rem(b as i32) as u32,
        },
        AluOp::Remu => a.checked_rem(b).unwrap_or(a),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn m_extension_edge_cases() {
        let min = i32::MIN as u32;
        assert_eq!(alu(AluOp::Div, 7, 0), u32::MAX);
        assert_eq!(alu(AluOp::Divu, 7, 0), u32::MAX);
        assert_eq!(alu(AluOp::Rem, 7, 0), 7);
        assert_eq!(alu(AluOp::Remu, 7, 0), 7);
        assert_eq!(alu(AluOp::Div, min, u32::MAX), min);
        assert_eq!(alu(AluOp::Rem, min, u32::MAX), 0);
        assert_eq!(alu(AluOp::Div, (-7i32) as u32, 2), (-3i32) as u32);
        assert_eq!(alu(AluOp::Rem, (-7i32) as u32, 2), (-1i32) as u32);
        assert_eq!(alu(AluOp::Mulh, u32::MAX, u32::MAX), 0); // -1 * -1 = 1
        assert_eq!(alu(AluOp::Mulhu, u32::MAX, u32::MAX), 0xFFFF_FFFE);
        assert_eq!(alu(AluOp::Mulhsu, u32::MAX, u32::MAX), u32::MAX); // -1 * (2^32-1)
        assert_eq!(alu(AluOp::Mul, 0x1_0001, 0x1_0001), 0x2_0001);
    }

    #[test]
    fn shifts_and_compares() {
        assert_eq!(alu(AluOp::Sll, 1, 33), 2); // only low 5 bits
        assert_eq!(alu(AluOp::Sra, 0x8000_0000, 31), u32::MAX);
        assert_eq!(alu(AluOp::Srl, 0x8000_0000, 31), 1);
        assert_eq!(alu(AluOp::Slt, u32::MAX, 0), 1);
        assert_eq!(alu(AluOp::Sltu, u32::MAX, 0), 0);
    }

    #[test]
    fn csr_reencoding_roundtrips() {
        for raw in [0x3052_9073u32, 0x3004_6073, 0xC000_2573, 0x3410_F0F3] {
            match decode::decode32(raw) {
                DecodedOp::Csr {
                    op,
                    rd,
                    src,
                    imm,
                    csr,
                } => {
                    assert_eq!(encode_csr(op, rd, src, imm, csr), raw)
                }
                other => panic!("not a csr op: {other:?}"),
            }
        }
    }
}
