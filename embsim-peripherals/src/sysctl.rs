//! System control: reset cause and software reset.
//!
//! | Offset | Register   | Description |
//! |--------|------------|-------------|
//! | `0x00` | `RSTCAUSE` | Sticky reset-cause flags, W1C: bit0 `POR`, bit1 `WDG`, bit2 `BOR` (brownout), bit3 `SW`, bit4 `EXT` |
//! | `0x04` | `SWRST`    | Write `0x5FA0_0001` to request a software reset |
//! | `0x08` | `RSTCOUNT` | Number of resets since power-on (RO) |

use crate::regs;
use embsim_core::{AccessWidth, BusDevice, BusFault, ResetCause, SystemRequest};
use std::any::Any;

/// Register offsets.
pub mod reg {
    #![allow(missing_docs)]
    pub const RSTCAUSE: u32 = 0x00;
    pub const SWRST: u32 = 0x04;
    pub const RSTCOUNT: u32 = 0x08;
}

/// Key for `SWRST`.
pub const SWRST_KEY: u32 = 0x5FA0_0001;

/// `RSTCAUSE` bit for a cause.
pub const fn cause_bit(c: ResetCause) -> u32 {
    match c {
        ResetCause::PowerOn => 1 << 0,
        ResetCause::Watchdog => 1 << 1,
        ResetCause::Brownout => 1 << 2,
        ResetCause::Software => 1 << 3,
        ResetCause::External => 1 << 4,
    }
}

/// System control block.
#[derive(Clone)]
pub struct SysCtl {
    cause: u32,
    count: u32,
    request: Option<SystemRequest>,
}

impl Default for SysCtl {
    fn default() -> Self {
        Self::new()
    }
}

impl SysCtl {
    /// Power-on state (`POR` set).
    pub fn new() -> Self {
        Self {
            cause: cause_bit(ResetCause::PowerOn),
            count: 0,
            request: None,
        }
    }

    /// Current `RSTCAUSE` flags.
    pub fn reset_cause(&self) -> u32 {
        self.cause
    }

    fn reg_value(&self, r: u32) -> Option<u32> {
        Some(match r {
            reg::RSTCAUSE => self.cause,
            reg::SWRST => 0,
            reg::RSTCOUNT => self.count,
            _ => return None,
        })
    }
}

impl BusDevice for SysCtl {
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
            reg::RSTCAUSE => self.cause &= !v,
            reg::SWRST if v == SWRST_KEY => {
                self.request = Some(SystemRequest::Reset(ResetCause::Software))
            }
            _ => {}
        }
        Ok(())
    }

    fn tick(&mut self, _current_cycle: u64) -> Option<u32> {
        None
    }

    fn take_system_request(&mut self) -> Option<SystemRequest> {
        self.request.take()
    }

    fn on_reset(&mut self, cause: ResetCause) {
        self.cause |= cause_bit(cause);
        self.count = self.count.wrapping_add(1);
        self.request = None;
    }

    fn name(&self) -> &'static str {
        "sysctl"
    }

    fn peek(&self, offset: u32) -> Option<u8> {
        self.reg_value(offset & !3)
            .map(|v| regs::extract(v, offset, AccessWidth::Byte) as u8)
    }

    whole_state!();

    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        Some(self)
    }
}
