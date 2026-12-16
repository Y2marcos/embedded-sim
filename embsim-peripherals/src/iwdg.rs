//! Independent watchdog (IWDG), STM32-style.
//!
//! | Offset | Register | Description |
//! |--------|----------|-------------|
//! | `0x00` | `KR`  | `0xCCCC` start, `0xAAAA` reload, `0x5555` unlock `PR`/`RLR` (any other key locks) |
//! | `0x04` | `PR`  | Prescaler 0..=6: the counter decrements every `4 << PR` cycles |
//! | `0x08` | `RLR` | 12-bit reload value (reset `0xFFF`) |
//! | `0x0C` | `SR`  | bit0 `WDGRSTF`: set when the watchdog caused a reset; W1C; survives resets |
//! | `0x10` | `CNT` | Current down-counter value (read-only) |
//!
//! Once started the watchdog cannot be stopped. If it is not reloaded
//! within `(RLR + 1) * (4 << PR)` cycles it requests a cold reset: CPU
//! registers and SRAM are cleared, flash is preserved. `PR`/`RLR` changes
//! take effect at the next reload. The underflow is a scheduled event, so a
//! hart asleep in `wfi` is fast-forwarded straight to it.

use crate::regs;
use embsim_core::{AccessWidth, BusDevice, BusFault, ClockHandle, ResetCause, SystemRequest};
use std::any::Any;

/// Register offsets.
pub mod reg {
    #![allow(missing_docs)]
    pub const KR: u32 = 0x00;
    pub const PR: u32 = 0x04;
    pub const RLR: u32 = 0x08;
    pub const SR: u32 = 0x0C;
    pub const CNT: u32 = 0x10;
}

/// Keys for `KR`.
pub mod key {
    #![allow(missing_docs)]
    pub const START: u32 = 0xCCCC;
    pub const RELOAD: u32 = 0xAAAA;
    pub const UNLOCK: u32 = 0x5555;
}

/// `SR.WDGRSTF`.
pub const SR_WDGRSTF: u32 = 1;
const RESET_RLR: u32 = 0xFFF;

/// Independent watchdog.
#[derive(Clone)]
pub struct Iwdg {
    clock: ClockHandle,
    running: bool,
    unlocked: bool,
    pr: u32,
    rlr: u32,
    /// Values latched at the last reload.
    active_div: u64,
    reload_at: u64,
    expires_at: u64,
    sr: u32,
    request: Option<SystemRequest>,
    fired: u64,
}

impl Iwdg {
    /// A stopped watchdog.
    pub fn new(clock: ClockHandle) -> Self {
        Self {
            clock,
            running: false,
            unlocked: false,
            pr: 0,
            rlr: RESET_RLR,
            active_div: 4,
            reload_at: 0,
            expires_at: 0,
            sr: 0,
            request: None,
            fired: 0,
        }
    }

    /// How many times the watchdog has fired.
    pub fn fire_count(&self) -> u64 {
        self.fired
    }

    /// Whether the watchdog is running.
    pub fn is_running(&self) -> bool {
        self.running
    }

    fn reload(&mut self) {
        let now = self.clock.now();
        self.active_div = 4u64 << self.pr.min(6);
        self.reload_at = now;
        self.expires_at = now + (u64::from(self.rlr) + 1) * self.active_div;
    }

    fn counter(&self) -> u32 {
        if !self.running {
            return self.rlr;
        }
        let elapsed = (self.clock.now() - self.reload_at) / self.active_div;
        (u64::from(self.rlr).saturating_sub(elapsed)) as u32
    }

    fn reg_value(&self, r: u32) -> Option<u32> {
        Some(match r {
            reg::KR => 0,
            reg::PR => self.pr,
            reg::RLR => self.rlr,
            reg::SR => self.sr,
            reg::CNT => self.counter(),
            _ => return None,
        })
    }
}

impl BusDevice for Iwdg {
    fn read(&mut self, offset: u32, width: AccessWidth) -> Result<u32, BusFault> {
        let v = self
            .reg_value(offset & !3)
            .ok_or(BusFault::UnmappedAddress(offset))?;
        Ok(regs::extract(v, offset, width))
    }

    fn write(&mut self, offset: u32, width: AccessWidth, value: u32) -> Result<(), BusFault> {
        let r = offset & !3;
        let old = self.reg_value(r).ok_or(BusFault::UnmappedAddress(offset))?;
        let v = regs::merge(old, offset, width, value);
        match r {
            reg::KR => match v & 0xFFFF {
                key::START => {
                    if !self.running {
                        self.running = true;
                        self.reload();
                    }
                    self.unlocked = false;
                }
                key::RELOAD => {
                    if self.running {
                        self.reload();
                    }
                    self.unlocked = false;
                }
                key::UNLOCK => self.unlocked = true,
                _ => self.unlocked = false,
            },
            // Writes without the unlock key are ignored, as on hardware.
            reg::PR if self.unlocked => self.pr = v & 7,
            reg::RLR if self.unlocked => self.rlr = v & 0xFFF,
            reg::SR => self.sr &= !(v & SR_WDGRSTF),
            _ => {}
        }
        Ok(())
    }

    fn tick(&mut self, current_cycle: u64) -> Option<u32> {
        if self.running && current_cycle >= self.expires_at {
            self.running = false;
            self.sr |= SR_WDGRSTF;
            self.fired += 1;
            self.request = Some(SystemRequest::Reset(ResetCause::Watchdog));
        }
        None
    }

    fn next_event(&self) -> Option<u64> {
        self.running.then_some(self.expires_at)
    }

    fn take_system_request(&mut self) -> Option<SystemRequest> {
        self.request.take()
    }

    fn name(&self) -> &'static str {
        "iwdg"
    }

    fn peek(&self, offset: u32) -> Option<u8> {
        self.reg_value(offset & !3)
            .map(|v| regs::extract(v, offset, AccessWidth::Byte) as u8)
    }

    /// Cold reset stops the watchdog; `SR` and the fire count survive.
    fn reset(&mut self) {
        let (sr, fired) = (self.sr, self.fired);
        *self = Self::new(self.clock.clone());
        self.sr = sr;
        self.fired = fired;
    }

    whole_state!();

    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        Some(self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embsim_core::VirtualClock;
    use AccessWidth::Word;

    #[test]
    fn countdown_reload_and_fire() {
        let mut clock = VirtualClock::new();
        let mut w = Iwdg::new(clock.handle());
        w.write(reg::RLR, Word, 10).expect("locked write ignored");
        assert_eq!(w.read(reg::RLR, Word), Ok(0xFFF));
        w.write(reg::KR, Word, key::UNLOCK).expect("w");
        w.write(reg::PR, Word, 1).expect("w"); // 8 cycles per count
        w.write(reg::RLR, Word, 99).expect("w"); // 100 counts = 800 cycles
        clock.set_cycles(1000);
        w.write(reg::KR, Word, key::START).expect("w");
        assert_eq!(w.next_event(), Some(1800));
        clock.set_cycles(1080);
        assert_eq!(w.read(reg::CNT, Word), Ok(89));
        w.write(reg::KR, Word, key::RELOAD).expect("w");
        assert_eq!(w.next_event(), Some(1880));
        w.tick(1879);
        assert_eq!(w.take_system_request(), None);
        w.tick(1880);
        assert_eq!(
            w.take_system_request(),
            Some(SystemRequest::Reset(ResetCause::Watchdog))
        );
        assert_eq!(w.read(reg::SR, Word), Ok(SR_WDGRSTF));
        w.reset();
        assert!(!w.is_running());
        assert_eq!(w.read(reg::SR, Word), Ok(SR_WDGRSTF), "flag survives reset");
        assert_eq!(w.read(reg::RLR, Word), Ok(0xFFF));
        w.write(reg::SR, Word, SR_WDGRSTF).expect("w1c");
        assert_eq!(w.read(reg::SR, Word), Ok(0));
        assert_eq!(w.fire_count(), 1);
    }
}
