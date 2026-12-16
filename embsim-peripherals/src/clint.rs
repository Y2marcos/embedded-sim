//! CLINT: machine software interrupt (`msip`) and the 64-bit machine timer
//! (`mtime` / `mtimecmp`), SiFive-compatible layout.
//!
//! | Offset   | Register        |
//! |----------|-----------------|
//! | `0x0000` | `msip` (bit 0)  |
//! | `0x4000` | `mtimecmp` low  |
//! | `0x4004` | `mtimecmp` high |
//! | `0xBFF8` | `mtime` low     |
//! | `0xBFFC` | `mtime` high    |
//!
//! `mtime` is derived from the virtual clock: it advances by one every
//! `divisor` CPU cycles. Writing `mtime` re-bases it. `MTIP` is asserted
//! while `mtime >= mtimecmp`; the CLINT schedules a scheduler event for the
//! exact cycle the comparison becomes true, which is what lets the machine
//! fast-forward through `wfi`.

use crate::regs;
use embsim_core::csr::{MIP_MSIP, MIP_MTIP};
use embsim_core::{AccessWidth, BusDevice, BusFault, ClockHandle, InterruptController};
use std::any::Any;

/// Register offsets.
pub mod reg {
    #![allow(missing_docs)]
    pub const MSIP: u32 = 0x0000;
    pub const MTIMECMP_LO: u32 = 0x4000;
    pub const MTIMECMP_HI: u32 = 0x4004;
    pub const MTIME_LO: u32 = 0xBFF8;
    pub const MTIME_HI: u32 = 0xBFFC;
}

/// Core-local interruptor for one hart.
#[derive(Clone)]
pub struct Clint {
    clock: ClockHandle,
    divisor: u64,
    /// `mtime = now / divisor + offset` (wrapping).
    offset: u64,
    msip: bool,
    mtimecmp: u64,
}

impl Clint {
    /// A CLINT whose `mtime` ticks once every `divisor` cycles (min 1).
    pub fn new(clock: ClockHandle, divisor: u64) -> Self {
        let mut c = Self {
            clock,
            divisor: divisor.max(1),
            offset: 0,
            msip: false,
            mtimecmp: u64::MAX,
        };
        c.reset();
        c
    }

    /// Current `mtime`.
    pub fn mtime(&self) -> u64 {
        (self.clock.now() / self.divisor).wrapping_add(self.offset)
    }

    /// Current `mtimecmp`.
    pub fn mtimecmp(&self) -> u64 {
        self.mtimecmp
    }

    fn set_mtime(&mut self, value: u64) {
        self.offset = value.wrapping_sub(self.clock.now() / self.divisor);
    }

    fn reg_value(&self, r: u32) -> Option<u32> {
        Some(match r {
            reg::MSIP => u32::from(self.msip),
            reg::MTIMECMP_LO => self.mtimecmp as u32,
            reg::MTIMECMP_HI => (self.mtimecmp >> 32) as u32,
            reg::MTIME_LO => self.mtime() as u32,
            reg::MTIME_HI => (self.mtime() >> 32) as u32,
            _ => return None,
        })
    }
}

impl BusDevice for Clint {
    fn read(&mut self, offset: u32, width: AccessWidth) -> Result<u32, BusFault> {
        let v = self
            .reg_value(offset & !3)
            .ok_or(BusFault::UnmappedAddress(offset))?;
        Ok(regs::extract(v, offset, width))
    }

    fn write(&mut self, offset: u32, width: AccessWidth, value: u32) -> Result<(), BusFault> {
        let r = offset & !3;
        let old = self.reg_value(r).ok_or(BusFault::UnmappedAddress(offset))?;
        let v = u64::from(regs::merge(old, offset, width, value));
        match r {
            reg::MSIP => self.msip = v & 1 != 0,
            reg::MTIMECMP_LO => self.mtimecmp = (self.mtimecmp & !0xFFFF_FFFF) | v,
            reg::MTIMECMP_HI => self.mtimecmp = (self.mtimecmp & 0xFFFF_FFFF) | (v << 32),
            reg::MTIME_LO => self.set_mtime((self.mtime() & !0xFFFF_FFFF) | v),
            _ => self.set_mtime((self.mtime() & 0xFFFF_FFFF) | (v << 32)),
        }
        Ok(())
    }

    fn tick(&mut self, _current_cycle: u64) -> Option<u32> {
        None // drives mip directly, not a PLIC source
    }

    fn next_event(&self) -> Option<u64> {
        // mtimecmp = all-ones is the conventional "timer off" value; mtime
        // cannot reach it in any realistic run, so schedule nothing.
        if self.mtimecmp == u64::MAX {
            return None;
        }
        let now_ticks = self.clock.now() / self.divisor;
        let remaining = self.mtimecmp.checked_sub(self.mtime()).filter(|&r| r > 0)?;
        now_ticks.checked_add(remaining)?.checked_mul(self.divisor)
    }

    fn name(&self) -> &'static str {
        "clint"
    }

    fn peek(&self, offset: u32) -> Option<u8> {
        self.reg_value(offset & !3)
            .map(|v| regs::extract(v, offset, AccessWidth::Byte) as u8)
    }

    fn reset(&mut self) {
        self.msip = false;
        self.mtimecmp = u64::MAX;
        self.set_mtime(0);
    }

    whole_state!();

    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        Some(self)
    }

    fn as_interrupt_controller(&mut self) -> Option<&mut dyn InterruptController> {
        Some(self)
    }
}

impl InterruptController for Clint {
    fn update_lines(&mut self, _lines: u64) {}

    fn mip(&self) -> u32 {
        let mut m = 0;
        if self.msip {
            m |= MIP_MSIP;
        }
        if self.mtime() >= self.mtimecmp {
            m |= MIP_MTIP;
        }
        m
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embsim_core::VirtualClock;
    use AccessWidth::Word;

    #[test]
    fn timer_compare_and_event() {
        let mut clock = VirtualClock::new();
        let mut c = Clint::new(clock.handle(), 10);
        clock.set_cycles(1_005);
        assert_eq!(c.read(reg::MTIME_LO, Word), Ok(100));
        assert_eq!(c.next_event(), None, "mtimecmp = MAX never fires");
        c.write(reg::MTIMECMP_HI, Word, 0).expect("w");
        c.write(reg::MTIMECMP_LO, Word, 150).expect("w");
        assert_eq!(c.next_event(), Some(1_500));
        assert_eq!(c.mip() & MIP_MTIP, 0);
        clock.set_cycles(1_499);
        assert_eq!(c.mip() & MIP_MTIP, 0);
        clock.set_cycles(1_500);
        assert_eq!(c.mip() & MIP_MTIP, MIP_MTIP);
        assert_eq!(c.next_event(), None);
    }

    #[test]
    fn mtime_write_rebases_and_msip() {
        let mut clock = VirtualClock::new();
        let mut c = Clint::new(clock.handle(), 1);
        clock.set_cycles(50);
        c.write(reg::MTIME_HI, Word, 1).expect("w");
        c.write(reg::MTIME_LO, Word, 0).expect("w");
        assert_eq!(c.mtime(), 1 << 32);
        clock.set_cycles(60);
        assert_eq!(c.read(reg::MTIME_LO, Word), Ok(10));
        assert_eq!(c.read(reg::MTIME_HI, Word), Ok(1));
        c.write(reg::MSIP, Word, 1).expect("w");
        assert_eq!(c.mip(), MIP_MSIP);
        c.reset();
        assert_eq!(c.mip(), 0);
        assert_eq!(c.mtime(), 0);
        assert!(c.read(0x8, Word).is_err());
    }
}
