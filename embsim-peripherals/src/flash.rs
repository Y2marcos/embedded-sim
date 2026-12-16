//! NOR flash array and its program/erase controller.
//!
//! The device window holds the array (`size` bytes, erased state `0xFF`)
//! followed by a 4 KiB register block at offset `size` (on the reference
//! board: array at `0x0800_0000`, registers at `0x0808_0000`).
//!
//! # NOR physics
//!
//! * Programming can only clear bits: the stored value becomes `old & new`.
//! * Only an erase sets bits back to 1, a whole sector (or the whole array)
//!   at a time.
//! * Program and erase take virtual time ([`FlashTiming`]). While an
//!   operation is in flight the array cannot be read, fetched from or
//!   written: those accesses return [`BusFault::FlashBusy`] and the CPU
//!   stalls until the operation completes (single-bank flash), exactly like
//!   code that forgets to run its flash driver from RAM.
//! * The result of an operation lands in the array when it completes. A
//!   [`BusDevice::brownout`] in the middle leaves a deterministic,
//!   proportional subset of the bits changed: each bit the operation would
//!   flip has flipped with probability `elapsed / duration`.
//!
//! # Registers (offset from the register block)
//!
//! | Offset | Name   | Description |
//! |--------|--------|-------------|
//! | `0x00` | `KEYR` | Write `0x4567_0123` then `0xCDEF_89AB` to unlock `CR`. |
//! | `0x04` | `SR`   | bit0 `BSY` (RO), bit1 `EOP` (W1C), bit3 `WRPERR` (W1C) |
//! | `0x08` | `CR`   | bit0 `PG`, bit1 `SER`, bit2 `MER`, bit6 `STRT` (self-clearing), bit7 `LOCK` (set to lock), bit12 `EOPIE` |
//! | `0x0C` | `AR`   | Sector-erase address (taken modulo the array size, so absolute addresses work) |
//!
//! Programming: unlock, set `PG`, then store a byte/halfword/word to the
//! array; each store starts one program operation. Erasing: unlock, set
//! `SER`, write `AR`, set `STRT` (or `MER` + `STRT` for a mass erase). A
//! store to the array without `PG`, or any `CR` write while locked, sets
//! `WRPERR` and the store faults with [`BusFault::WriteProtected`].
//!
//! The completion interrupt (`EOP` with `EOPIE`) is a level IRQ line.

use crate::mem;
use crate::regs;
use embsim_core::{
    AccessWidth, BusDevice, BusFault, ClockHandle, DirtyPages, PagedMemory, ResetCause,
    SystemRequest,
};
use std::any::Any;

/// Default erase sector size.
pub const SECTOR_SIZE: u32 = 4096;
/// Size of the register block that follows the array.
pub const CTRL_BLOCK_SIZE: u32 = 0x1000;

/// Register offsets within the register block.
pub mod reg {
    #![allow(missing_docs)]
    pub const KEYR: u32 = 0x00;
    pub const SR: u32 = 0x04;
    pub const CR: u32 = 0x08;
    pub const AR: u32 = 0x0C;
}

/// Unlock keys.
pub mod key {
    #![allow(missing_docs)]
    pub const KEY1: u32 = 0x4567_0123;
    pub const KEY2: u32 = 0xCDEF_89AB;
}

/// `SR` bits.
pub mod sr {
    #![allow(missing_docs)]
    pub const BSY: u32 = 1 << 0;
    pub const EOP: u32 = 1 << 1;
    pub const WRPERR: u32 = 1 << 3;
}

/// `CR` bits.
pub mod cr {
    #![allow(missing_docs)]
    pub const PG: u32 = 1 << 0;
    pub const SER: u32 = 1 << 1;
    pub const MER: u32 = 1 << 2;
    pub const STRT: u32 = 1 << 6;
    pub const LOCK: u32 = 1 << 7;
    pub const EOPIE: u32 = 1 << 12;
}

/// Operation latencies in CPU cycles.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FlashTiming {
    /// One program operation (any width).
    pub program: u64,
    /// One sector erase.
    pub sector_erase: u64,
    /// Whole-array erase.
    pub mass_erase: u64,
}

impl Default for FlashTiming {
    /// Scaled-down but proportionate defaults (a real part at 100 MHz would
    /// take ~3000 cycles per word and ~2.5M cycles per sector).
    fn default() -> Self {
        Self {
            program: 400,
            sector_erase: 40_000,
            mass_erase: 400_000,
        }
    }
}

/// Which kind of operation a brownout trigger watches.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlashOpKind {
    /// Program operations.
    Program,
    /// Sector or mass erase operations.
    Erase,
}

/// "Cut power when the `occurrence`-th operation of `kind` (counted from 1
/// since the board was built, across resets) is `progress` done."
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BrownoutTrigger {
    /// Operation kind.
    pub kind: FlashOpKind,
    /// 1-based operation index.
    pub occurrence: u64,
    /// Fraction of the operation completed when power is cut, in `[0, 1)`.
    pub progress: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Op {
    Program {
        offset: u32,
        width: AccessWidth,
        value: u32,
    },
    Erase {
        offset: u32,
        len: u32,
    },
}

#[derive(Debug, Clone, Copy)]
struct InFlight {
    op: Op,
    start: u64,
    end: u64,
    /// Brownout armed for this operation.
    cut_at: Option<u64>,
}

/// Counters.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct FlashStats {
    /// Completed program operations.
    pub programs: u64,
    /// Completed erases.
    pub erases: u64,
    /// Operations aborted by a brownout.
    pub aborted: u64,
    /// Accesses rejected because the controller was busy.
    pub busy_rejections: u64,
}

/// Controller state saved in snapshots (everything except the array).
#[derive(Clone)]
struct CtlState {
    seed: u64,
    key_stage: u8,
    locked: bool,
    cr: u32,
    sr: u32,
    ar: u32,
    op: Option<InFlight>,
    modified: Option<(u32, u32)>,
    triggers: Vec<BrownoutTrigger>,
    started: [u64; 2],
    request: Option<SystemRequest>,
    stats: FlashStats,
}

/// NOR flash array plus controller.
pub struct Flash {
    mem: Vec<u8>,
    dirty: DirtyPages,
    sector_size: u32,
    clock: ClockHandle,
    timing: FlashTiming,
    irq: u32,
    seed: u64,
    key_stage: u8,
    locked: bool,
    cr: u32,
    sr: u32,
    ar: u32,
    op: Option<InFlight>,
    modified: Option<(u32, u32)>,
    triggers: Vec<BrownoutTrigger>,
    started: [u64; 2],
    request: Option<SystemRequest>,
    stats: FlashStats,
}

impl Flash {
    /// `size` bytes of erased flash (a multiple of `sector_size`).
    pub fn new(
        size: u32,
        sector_size: u32,
        clock: ClockHandle,
        timing: FlashTiming,
        irq: u32,
    ) -> Self {
        Self {
            mem: vec![0xFF; size as usize],
            dirty: DirtyPages::new(size as usize, SECTOR_SIZE as usize),
            sector_size: sector_size.max(1),
            clock,
            timing,
            irq,
            seed: 0x5EED_F1A5,
            key_stage: 0,
            locked: true,
            cr: 0,
            sr: 0,
            ar: 0,
            op: None,
            modified: None,
            triggers: Vec::new(),
            started: [0; 2],
            request: None,
            stats: FlashStats::default(),
        }
    }

    /// Seed for the deterministic partial-corruption pattern.
    pub fn set_seed(&mut self, seed: u64) {
        self.seed = seed;
    }

    /// Arm a brownout at a given point of a future operation.
    pub fn arm_brownout(&mut self, trigger: BrownoutTrigger) {
        self.triggers.push(trigger);
    }

    /// Raw contents.
    pub fn as_bytes(&self) -> &[u8] {
        &self.mem
    }

    /// Array size in bytes.
    pub fn size(&self) -> u32 {
        self.mem.len() as u32
    }

    /// Whether an operation is in flight.
    pub fn is_busy(&self) -> bool {
        self.op.is_some()
    }

    /// Counters.
    pub fn stats(&self) -> FlashStats {
        self.stats
    }

    fn touched(&mut self, lo: u32, hi: u32) {
        self.dirty.mark(lo as usize, (hi - lo + 1) as usize);
        self.modified = Some(match self.modified {
            Some((a, b)) => (a.min(lo), b.max(hi)),
            None => (lo, hi),
        });
    }

    fn start(&mut self, op: Op) {
        let now = self.clock.now();
        let (kind, duration) = match op {
            Op::Program { .. } => (FlashOpKind::Program, self.timing.program),
            Op::Erase { len, .. } if len == self.size() => {
                (FlashOpKind::Erase, self.timing.mass_erase)
            }
            Op::Erase { .. } => (FlashOpKind::Erase, self.timing.sector_erase),
        };
        let duration = duration.max(1);
        let idx = kind as usize;
        self.started[idx] += 1;
        let n = self.started[idx];
        let cut_at = self
            .triggers
            .iter()
            .find(|t| t.kind == kind && t.occurrence == n)
            .map(|t| now + (duration as f64 * t.progress.clamp(0.0, 1.0)) as u64);
        self.op = Some(InFlight {
            op,
            start: now,
            end: now + duration,
            cut_at,
        });
        self.sr |= sr::BSY;
    }

    /// Apply `fraction` (0..=1) of the in-flight operation to the array.
    fn apply(&mut self, f: InFlight, fraction: f64) {
        let mut rng = SplitMix64(self.seed ^ f.start.rotate_left(17));
        let mut flip = |want: u8| -> u8 {
            // Keep each bit of `want` with probability `fraction`.
            if fraction >= 1.0 {
                return want;
            }
            (0..8)
                .filter(|b| want & (1 << b) != 0 && rng.unit() < fraction)
                .fold(0, |a, b| a | 1 << b)
        };
        match f.op {
            Op::Program {
                offset,
                width,
                value,
            } => {
                for i in 0..width.bytes() {
                    let Some(cell) = self.mem.get_mut((offset + i) as usize) else {
                        continue;
                    };
                    let target = (value >> (8 * i)) as u8;
                    let clear = *cell & !target; // bits this program would clear
                    *cell &= !flip(clear);
                }
                self.touched(offset, offset + width.bytes() - 1);
            }
            Op::Erase { offset, len } => {
                for cell in self.mem.iter_mut().skip(offset as usize).take(len as usize) {
                    *cell |= flip(!*cell); // bits this erase would set
                }
                self.touched(offset, offset + len - 1);
            }
        }
    }

    fn write_reg(&mut self, r: u32, v: u32) {
        match r {
            reg::KEYR => {
                self.key_stage = match (self.key_stage, v) {
                    (0, key::KEY1) => 1,
                    (1, key::KEY2) => {
                        self.locked = false;
                        0
                    }
                    _ => {
                        self.locked = true;
                        0
                    }
                };
            }
            reg::SR => self.sr &= !(v & (sr::EOP | sr::WRPERR)),
            reg::CR => {
                if self.locked {
                    self.sr |= sr::WRPERR;
                    return;
                }
                self.cr = v & (cr::PG | cr::SER | cr::MER | cr::EOPIE);
                if v & cr::LOCK != 0 {
                    self.locked = true;
                }
                if v & cr::STRT != 0 && self.op.is_none() {
                    let size = self.size();
                    if v & cr::MER != 0 {
                        self.start(Op::Erase {
                            offset: 0,
                            len: size,
                        });
                    } else if v & cr::SER != 0 {
                        let offset = (self.ar % size) / self.sector_size * self.sector_size;
                        let len = self.sector_size.min(size - offset);
                        self.start(Op::Erase { offset, len });
                    }
                }
            }
            reg::AR => self.ar = v,
            _ => {}
        }
    }

    fn reg_value(&self, r: u32) -> Option<u32> {
        Some(match r {
            reg::KEYR => 0,
            reg::SR => self.sr,
            reg::CR => self.cr | if self.locked { cr::LOCK } else { 0 },
            reg::AR => self.ar,
            _ => return None,
        })
    }
}

impl BusDevice for Flash {
    #[inline]
    fn read(&mut self, offset: u32, width: AccessWidth) -> Result<u32, BusFault> {
        if offset < self.size() {
            if self.op.is_some() {
                self.stats.busy_rejections += 1;
                return Err(BusFault::FlashBusy);
            }
            return mem::read_le(&self.mem, offset, width);
        }
        let v = self
            .reg_value((offset - self.size()) & !3)
            .ok_or(BusFault::UnmappedAddress(offset))?;
        Ok(regs::extract(v, offset, width))
    }

    fn write(&mut self, offset: u32, width: AccessWidth, value: u32) -> Result<(), BusFault> {
        if offset < self.size() {
            if self.op.is_some() {
                self.stats.busy_rejections += 1;
                return Err(BusFault::FlashBusy);
            }
            if self.locked || self.cr & cr::PG == 0 {
                self.sr |= sr::WRPERR;
                return Err(BusFault::WriteProtected(offset));
            }
            self.start(Op::Program {
                offset,
                width,
                value,
            });
            return Ok(());
        }
        let r = (offset - self.size()) & !3;
        let old = self.reg_value(r).ok_or(BusFault::UnmappedAddress(offset))?;
        self.write_reg(r, regs::merge(old & !cr::LOCK, offset, width, value));
        Ok(())
    }

    fn tick(&mut self, current_cycle: u64) -> Option<u32> {
        if let Some(f) = self.op {
            if f.cut_at.is_some_and(|c| c <= current_cycle && c < f.end) {
                self.request = Some(SystemRequest::Reset(ResetCause::Brownout));
            } else if f.end <= current_cycle {
                self.op = None;
                self.apply(f, 1.0);
                self.sr = (self.sr & !sr::BSY) | sr::EOP;
                match f.op {
                    Op::Program { .. } => self.stats.programs += 1,
                    Op::Erase { .. } => self.stats.erases += 1,
                }
            }
        }
        (self.sr & sr::EOP != 0 && self.cr & cr::EOPIE != 0).then_some(self.irq)
    }

    fn passive_reads(&self) -> bool {
        // Array and register reads have no side effects on the controller.
        true
    }

    fn next_event(&self) -> Option<u64> {
        let f = self.op?;
        Some(match f.cut_at {
            Some(c) if c < f.end => c,
            _ => f.end,
        })
    }

    fn take_system_request(&mut self) -> Option<SystemRequest> {
        self.request.take()
    }

    fn is_busy(&self) -> bool {
        self.op.is_some()
    }

    fn take_modified_range(&mut self) -> Option<(u32, u32)> {
        self.modified.take()
    }

    fn brownout(&mut self, now: u64) {
        if let Some(f) = self.op.take() {
            let span = (f.end - f.start).max(1) as f64;
            let fraction = (now.saturating_sub(f.start) as f64 / span).clamp(0.0, 1.0);
            self.apply(f, fraction);
            self.stats.aborted += 1;
        }
    }

    fn name(&self) -> &'static str {
        "flash"
    }

    fn peek(&self, offset: u32) -> Option<u8> {
        if offset < self.size() {
            return self.mem.get(offset as usize).copied();
        }
        let off = offset - self.size();
        self.reg_value(off & !3)
            .map(|v| regs::extract(v, off, AccessWidth::Byte) as u8)
    }

    fn load(&mut self, offset: u32, data: &[u8]) -> Result<(), BusFault> {
        mem::load(&mut self.mem, offset, data)?;
        self.dirty.mark(offset as usize, data.len());
        Ok(())
    }

    fn save_state(&self) -> Option<Box<dyn Any>> {
        Some(Box::new(CtlState {
            seed: self.seed,
            key_stage: self.key_stage,
            locked: self.locked,
            cr: self.cr,
            sr: self.sr,
            ar: self.ar,
            op: self.op,
            modified: self.modified,
            triggers: self.triggers.clone(),
            started: self.started,
            request: self.request,
            stats: self.stats,
        }))
    }

    fn restore_state(&mut self, state: &dyn Any) {
        let Some(s) = state.downcast_ref::<CtlState>() else {
            return;
        };
        self.seed = s.seed;
        self.key_stage = s.key_stage;
        self.locked = s.locked;
        self.cr = s.cr;
        self.sr = s.sr;
        self.ar = s.ar;
        self.op = s.op;
        self.modified = s.modified;
        self.triggers.clone_from(&s.triggers);
        self.started = s.started;
        self.request = s.request;
        self.stats = s.stats;
    }

    fn as_paged_memory(&mut self) -> Option<&mut dyn PagedMemory> {
        Some(self)
    }

    /// The array is non-volatile; the controller returns to its locked,
    /// idle power-on state. An operation still in flight (only possible on a
    /// non-brownout reset) completes instantly, as the charge pump finishes.
    fn reset(&mut self) {
        if let Some(f) = self.op.take() {
            self.apply(f, 1.0);
        }
        self.key_stage = 0;
        self.locked = true;
        self.cr = 0;
        self.sr = 0;
        self.ar = 0;
        self.request = None;
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        Some(self)
    }
}

impl PagedMemory for Flash {
    fn page_size(&self) -> usize {
        SECTOR_SIZE as usize
    }
    fn bytes(&self) -> &[u8] {
        &self.mem
    }
    fn bytes_mut(&mut self) -> &mut [u8] {
        &mut self.mem
    }
    fn is_page_dirty(&self, page: usize) -> bool {
        self.dirty.is_dirty(page)
    }
    fn clear_dirty(&mut self) {
        self.dirty.clear();
    }
}

/// Small deterministic PRNG (SplitMix64).
struct SplitMix64(u64);

impl SplitMix64 {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    /// Uniform in `[0, 1)`.
    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embsim_core::VirtualClock;
    use AccessWidth::*;

    const SIZE: u32 = 4 * SECTOR_SIZE;

    fn flash(clock: &VirtualClock) -> Flash {
        Flash::new(
            SIZE,
            SECTOR_SIZE,
            clock.handle(),
            FlashTiming {
                program: 10,
                sector_erase: 100,
                mass_erase: 400,
            },
            3,
        )
    }

    fn ctrl(f: &mut Flash, r: u32, v: u32) {
        f.write(SIZE + r, Word, v).expect("reg write");
    }

    fn unlock(f: &mut Flash) {
        ctrl(f, reg::KEYR, key::KEY1);
        ctrl(f, reg::KEYR, key::KEY2);
    }

    #[test]
    fn locked_and_unprogrammed_writes_are_rejected() {
        let clock = VirtualClock::new();
        let mut f = flash(&clock);
        assert_eq!(f.write(0, Word, 0), Err(BusFault::WriteProtected(0)));
        ctrl(&mut f, reg::CR, cr::PG); // ignored: locked
        assert_eq!(f.read(SIZE + reg::SR, Word), Ok(sr::WRPERR));
        assert_eq!(f.read(SIZE + reg::CR, Word), Ok(cr::LOCK));
        unlock(&mut f);
        assert_eq!(
            f.write(0, Word, 0),
            Err(BusFault::WriteProtected(0)),
            "PG not set"
        );
        ctrl(&mut f, reg::KEYR, 0x1234); // wrong key relocks
        assert_eq!(f.read(SIZE + reg::CR, Word), Ok(cr::LOCK));
    }

    #[test]
    fn program_only_clears_bits_and_takes_time() {
        let mut clock = VirtualClock::new();
        let mut f = flash(&clock);
        unlock(&mut f);
        ctrl(&mut f, reg::CR, cr::PG);
        f.write(0x10, Word, 0xF0F0_1234).expect("program");
        assert!(f.is_busy());
        assert_eq!(
            f.read(0x10, Word),
            Err(BusFault::FlashBusy),
            "array unreadable while busy"
        );
        assert_eq!(f.write(0x14, Word, 0), Err(BusFault::FlashBusy));
        assert_eq!(
            f.read(SIZE + reg::SR, Word),
            Ok(sr::BSY),
            "registers stay readable"
        );
        assert_eq!(f.next_event(), Some(10));
        clock.set_cycles(10);
        f.tick(10);
        assert_eq!(f.take_modified_range(), Some((0x10, 0x13)));
        assert_eq!(f.read(0x10, Word), Ok(0xF0F0_1234));
        // Programming 1s over 0s cannot set them: old & new.
        f.write(0x10, Word, 0x0F0F_FFFF).expect("program");
        clock.set_cycles(20);
        f.tick(20);
        assert_eq!(f.read(0x10, Word), Ok(0x0000_1234));
        assert_eq!(f.read(SIZE + reg::SR, Word), Ok(sr::EOP));
        assert_eq!(f.stats().programs, 2);
    }

    #[test]
    fn sector_erase_restores_ones_in_one_sector_only() {
        let mut clock = VirtualClock::new();
        let mut f = flash(&clock);
        f.load(0, &[0u8; SIZE as usize]).expect("load");
        unlock(&mut f);
        ctrl(&mut f, reg::CR, cr::SER | cr::EOPIE);
        ctrl(&mut f, reg::AR, 0x0800_1000 + 0x123); // absolute address, sector 1
        ctrl(&mut f, reg::CR, cr::SER | cr::EOPIE | cr::STRT);
        assert_eq!(f.tick(50), None);
        clock.set_cycles(100);
        assert_eq!(f.tick(100), Some(3), "EOP interrupt");
        assert_eq!(f.take_modified_range(), Some((0x1000, 0x1FFF)));
        assert!(f.as_bytes()[0x1000..0x2000].iter().all(|&b| b == 0xFF));
        assert!(f.as_bytes()[..0x1000].iter().all(|&b| b == 0));
        assert!(f.as_bytes()[0x2000..].iter().all(|&b| b == 0));
        ctrl(&mut f, reg::SR, sr::EOP);
        assert_eq!(f.tick(101), None);
    }

    #[test]
    fn brownout_mid_erase_leaves_partial_deterministic_corruption() {
        let run = |progress_cycles: u64| {
            let mut clock = VirtualClock::new();
            let mut f = flash(&clock);
            f.load(0, &[0u8; SIZE as usize]).expect("load");
            unlock(&mut f);
            ctrl(&mut f, reg::CR, cr::SER);
            ctrl(&mut f, reg::AR, 0);
            ctrl(&mut f, reg::CR, cr::SER | cr::STRT);
            clock.set_cycles(progress_cycles);
            f.brownout(progress_cycles);
            f.reset();
            assert!(!f.is_busy());
            assert_eq!(f.read(SIZE + reg::CR, Word), Ok(cr::LOCK));
            f.as_bytes()[..SECTOR_SIZE as usize].to_vec()
        };
        let half = run(50);
        let ones: u32 = half.iter().map(|b| b.count_ones()).sum();
        let total = SECTOR_SIZE * 8;
        assert!(
            ones > total * 4 / 10 && ones < total * 6 / 10,
            "~50% erased: {ones}/{total}"
        );
        assert_eq!(half, run(50), "same seed, same corruption");
        let early: u32 = run(10).iter().map(|b| b.count_ones()).sum();
        assert!(early < ones / 2);
    }

    #[test]
    fn armed_trigger_requests_brownout() {
        let mut clock = VirtualClock::new();
        let mut f = flash(&clock);
        f.arm_brownout(BrownoutTrigger {
            kind: FlashOpKind::Program,
            occurrence: 2,
            progress: 0.5,
        });
        unlock(&mut f);
        ctrl(&mut f, reg::CR, cr::PG);
        f.write(0, Word, 0).expect("program #1");
        assert_eq!(f.next_event(), Some(10));
        clock.set_cycles(10);
        f.tick(10);
        assert_eq!(f.take_system_request(), None);
        f.write(4, Word, 0).expect("program #2");
        assert_eq!(f.next_event(), Some(15), "cut half way");
        clock.set_cycles(15);
        f.tick(15);
        assert_eq!(
            f.take_system_request(),
            Some(SystemRequest::Reset(ResetCause::Brownout))
        );
    }
}
