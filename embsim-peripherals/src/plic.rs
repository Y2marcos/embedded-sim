//! PLIC: platform-level interrupt controller for one context (hart 0,
//! M-mode), sources 1..=31, SiFive-compatible layout.
//!
//! | Offset          | Register |
//! |-----------------|----------|
//! | `0x000000 + 4n` | priority of source `n` (0..=7, 0 = never) |
//! | `0x001000`      | pending bits (read-only) |
//! | `0x002000`      | enable bits |
//! | `0x200000`      | priority threshold |
//! | `0x200004`      | claim (read) / complete (write) |
//!
//! Priority, pending and enable bits of sources 32..=1023 read as zero and
//! ignore writes, as on a real PLIC built with fewer sources.
//!
//! Gateways are level-sensitive: a source whose line is high becomes pending
//! unless it is already pending or in service (claimed and not yet
//! completed). `MEIP` is asserted while some enabled pending source has a
//! priority above the threshold. A claim returns the highest-priority such
//! source (lowest id wins ties) and moves it in service.

use crate::regs;
use embsim_core::csr::MIP_MEIP;
use embsim_core::{AccessWidth, BusDevice, BusFault, InterruptController};
use std::any::Any;

/// Number of sources including the reserved source 0.
pub const SOURCES: usize = 32;

/// Register offsets.
pub mod reg {
    #![allow(missing_docs)]
    pub const PRIORITY: u32 = 0x00_0000;
    pub const PENDING: u32 = 0x00_1000;
    pub const ENABLE: u32 = 0x00_2000;
    pub const THRESHOLD: u32 = 0x20_0000;
    pub const CLAIM: u32 = 0x20_0004;
}

/// Platform-level interrupt controller.
#[derive(Clone)]
pub struct Plic {
    priority: [u32; SOURCES],
    pending: u32,
    enable: u32,
    threshold: u32,
    in_service: u32,
    claims: [u64; SOURCES],
}

impl Default for Plic {
    fn default() -> Self {
        Self::new()
    }
}

impl Plic {
    /// A PLIC with every source disabled at priority 0.
    pub fn new() -> Self {
        Self {
            priority: [0; SOURCES],
            pending: 0,
            enable: 0,
            threshold: 0,
            in_service: 0,
            claims: [0; SOURCES],
        }
    }

    /// Number of times each source has been claimed.
    pub fn claim_counts(&self) -> &[u64; SOURCES] {
        &self.claims
    }

    /// Highest-priority claimable source.
    fn best(&self) -> Option<u32> {
        let mut cand = self.pending & self.enable & !1;
        let mut best: Option<(u32, u32)> = None;
        while cand != 0 {
            let id = cand.trailing_zeros();
            cand &= cand - 1;
            let p = self.priority[id as usize];
            if p > self.threshold && best.is_none_or(|(_, bp)| p > bp) {
                best = Some((id, p));
            }
        }
        best.map(|(id, _)| id)
    }

    fn claim(&mut self) -> u32 {
        match self.best() {
            Some(id) => {
                self.pending &= !(1 << id);
                self.in_service |= 1 << id;
                self.claims[id as usize] += 1;
                id
            }
            None => 0,
        }
    }

    fn reg_value(&self, r: u32) -> Option<u32> {
        Some(match r {
            r if r < reg::PRIORITY + 4 * SOURCES as u32 => self.priority[(r / 4) as usize],
            reg::PENDING => self.pending,
            reg::ENABLE => self.enable,
            reg::THRESHOLD => self.threshold,
            // Sources 32..=1023 are not implemented: like a real PLIC with
            // fewer sources, their priority, pending and enable bits are
            // hardwired to zero (generic drivers sweep all of them).
            r if r < reg::PENDING => 0,
            r if r > reg::PENDING && r < reg::PENDING + 0x80 => 0,
            r if r > reg::ENABLE && r < reg::ENABLE + 0x80 => 0,
            _ => return None,
        })
    }
}

impl BusDevice for Plic {
    fn read(&mut self, offset: u32, width: AccessWidth) -> Result<u32, BusFault> {
        let r = offset & !3;
        let v = if r == reg::CLAIM {
            self.claim()
        } else {
            self.reg_value(r).ok_or(BusFault::UnmappedAddress(offset))?
        };
        Ok(regs::extract(v, offset, width))
    }

    fn write(&mut self, offset: u32, width: AccessWidth, value: u32) -> Result<(), BusFault> {
        let r = offset & !3;
        if r == reg::CLAIM {
            let id = regs::merge(0, offset, width, value);
            if (id as usize) < SOURCES {
                self.in_service &= !(1 << id);
            }
            return Ok(());
        }
        let old = self.reg_value(r).ok_or(BusFault::UnmappedAddress(offset))?;
        let v = regs::merge(old, offset, width, value);
        match r {
            reg::PENDING => {} // read-only
            reg::ENABLE => self.enable = v & !1,
            reg::THRESHOLD => self.threshold = v & 7,
            0 => {} // source 0 does not exist
            r if r < 4 * SOURCES as u32 => self.priority[(r / 4) as usize] = v & 7,
            _ => {} // hardwired-zero bits of unimplemented sources
        }
        Ok(())
    }

    fn tick(&mut self, _current_cycle: u64) -> Option<u32> {
        None
    }

    fn name(&self) -> &'static str {
        "plic"
    }

    fn peek(&self, offset: u32) -> Option<u8> {
        self.reg_value(offset & !3)
            .map(|v| regs::extract(v, offset, AccessWidth::Byte) as u8)
    }

    fn reset(&mut self) {
        let claims = self.claims;
        *self = Self::new();
        self.claims = claims;
    }

    whole_state!();

    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        Some(self)
    }

    fn as_interrupt_controller(&mut self) -> Option<&mut dyn InterruptController> {
        Some(self)
    }
}

impl InterruptController for Plic {
    fn update_lines(&mut self, lines: u64) {
        let lines = (lines as u32) & !1;
        self.pending |= lines & !self.in_service;
    }

    fn mip(&self) -> u32 {
        if self.best().is_some() {
            MIP_MEIP
        } else {
            0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use AccessWidth::Word;

    fn setup() -> Plic {
        let mut p = Plic::new();
        p.write(4, Word, 1).expect("prio 1"); // source 1: priority 1
        p.write(8, Word, 5).expect("prio 2"); // source 2: priority 5
        p.write(12, Word, 5).expect("prio 3"); // source 3: priority 5
        p.write(reg::ENABLE, Word, 0b1110).expect("enable");
        p
    }

    #[test]
    fn priority_arbitration_and_claim_complete() {
        let mut p = setup();
        assert_eq!(p.mip(), 0);
        p.update_lines(0b1110);
        assert_eq!(p.mip(), MIP_MEIP);
        assert_eq!(p.read(reg::PENDING, Word), Ok(0b1110));
        // Priority 5 beats 1; equal priorities go to the lower id.
        assert_eq!(p.read(reg::CLAIM, Word), Ok(2));
        assert_eq!(p.read(reg::CLAIM, Word), Ok(3));
        assert_eq!(p.read(reg::CLAIM, Word), Ok(1));
        assert_eq!(p.read(reg::CLAIM, Word), Ok(0));
        assert_eq!(p.mip(), 0);
        // Lines still high, but sources are in service: no re-trigger.
        p.update_lines(0b1110);
        assert_eq!(p.mip(), 0);
        // Completing source 2 while its line is high re-pends it.
        p.write(reg::CLAIM, Word, 2).expect("complete");
        p.update_lines(0b1110);
        assert_eq!(p.read(reg::PENDING, Word), Ok(0b0100));
        assert_eq!(p.claim_counts()[2], 1);
    }

    #[test]
    fn unimplemented_sources_are_hardwired_zero() {
        let mut p = setup();
        p.write(reg::ENABLE + 4, Word, u32::MAX)
            .expect("enable word 1");
        assert_eq!(p.read(reg::ENABLE + 4, Word).expect("read"), 0);
        p.write(4 * 40, Word, 7).expect("priority 40");
        assert_eq!(p.read(4 * 40, Word).expect("read"), 0);
        assert_eq!(p.read(reg::PENDING + 4, Word).expect("read"), 0);
        assert!(p.read(reg::ENABLE + 0x80, Word).is_err());
    }

    #[test]
    fn threshold_and_enable_mask() {
        let mut p = setup();
        p.write(reg::THRESHOLD, Word, 5).expect("thr");
        p.update_lines(0b1110);
        assert_eq!(p.mip(), 0, "nothing above threshold 5");
        p.write(reg::THRESHOLD, Word, 4).expect("thr");
        assert_eq!(p.mip(), MIP_MEIP);
        p.write(reg::ENABLE, Word, 0b0010).expect("enable only 1");
        assert_eq!(p.mip(), 0, "source 1 has priority 1 <= 4");
        p.write(reg::THRESHOLD, Word, 0).expect("thr");
        assert_eq!(p.read(reg::CLAIM, Word), Ok(1));
        assert!(p.read(0x300000, Word).is_err());
    }
}
