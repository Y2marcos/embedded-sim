//! SPI controller (mode 0, MSB first, one chip select) with an
//! [`Accelerometer`] attached.
//!
//! | Offset | Register | Description |
//! |--------|----------|-------------|
//! | `0x00` | `CTRL`   | bit 0 `EN`, bit 1 `IE` (interrupt when a transfer completes) |
//! | `0x04` | `STATUS` | bit 0 `BUSY`, bit 1 `RXNE`, bit 2 `OVR` (write while busy; W1C) |
//! | `0x08` | `DATA`   | write: start an 8-bit transfer; read: received byte (clears `RXNE`) |
//! | `0x0C` | `CS`     | bit 0: chip select asserted |
//! | `0x10` | `DIV`    | cycles per bit (min 1, reset 4) |
//!
//! A transfer takes `8 * DIV` cycles; the byte the target shifts out is
//! sampled when it completes.

use crate::regs;
use crate::sensors::Accelerometer;
use embsim_core::{AccessWidth, BusDevice, BusFault, ClockHandle};
use std::any::Any;

/// Register offsets.
pub mod reg {
    #![allow(missing_docs)]
    pub const CTRL: u32 = 0x00;
    pub const STATUS: u32 = 0x04;
    pub const DATA: u32 = 0x08;
    pub const CS: u32 = 0x0C;
    pub const DIV: u32 = 0x10;
}

/// Status bits.
pub mod status {
    #![allow(missing_docs)]
    pub const BUSY: u32 = 1;
    pub const RXNE: u32 = 2;
    pub const OVR: u32 = 4;
}

const RESET_DIV: u32 = 4;

/// SPI controller.
#[derive(Clone)]
pub struct Spi {
    clock: ClockHandle,
    irq: u32,
    ctrl: u32,
    status: u32,
    rx: u8,
    cs: bool,
    div: u32,
    /// Byte in flight and its completion cycle.
    pending: Option<(u8, u64)>,
    accel: Accelerometer,
    transfers: u64,
}

impl Spi {
    /// A controller raising IRQ `irq`.
    pub fn new(clock: ClockHandle, irq: u32) -> Self {
        Self {
            clock,
            irq,
            ctrl: 0,
            status: 0,
            rx: 0,
            cs: false,
            div: RESET_DIV,
            pending: None,
            accel: Accelerometer::default(),
            transfers: 0,
        }
    }

    /// The attached accelerometer (to set what it reports).
    pub fn accelerometer(&mut self) -> &mut Accelerometer {
        &mut self.accel
    }

    /// Bytes transferred so far.
    pub fn transfers(&self) -> u64 {
        self.transfers
    }

    fn reg_value(&self, r: u32) -> Option<u32> {
        Some(match r {
            reg::CTRL => self.ctrl,
            reg::STATUS => self.status | u32::from(self.pending.is_some()),
            reg::DATA => u32::from(self.rx),
            reg::CS => u32::from(self.cs),
            reg::DIV => self.div,
            _ => return None,
        })
    }
}

impl BusDevice for Spi {
    fn read(&mut self, offset: u32, width: AccessWidth) -> Result<u32, BusFault> {
        let r = offset & !3;
        let v = self.reg_value(r).ok_or(BusFault::UnmappedAddress(offset))?;
        if r == reg::DATA {
            self.status &= !status::RXNE;
        }
        Ok(regs::extract(v, offset, width))
    }

    fn write(&mut self, offset: u32, width: AccessWidth, value: u32) -> Result<(), BusFault> {
        let r = offset & !3;
        let old = self.reg_value(r).ok_or(BusFault::UnmappedAddress(offset))?;
        let v = regs::merge(old, offset, width, value);
        match r {
            reg::CTRL => self.ctrl = v & 3,
            reg::STATUS => self.status &= !(v & status::OVR),
            reg::DATA => {
                if self.ctrl & 1 == 0 {
                } else if self.pending.is_some() {
                    self.status |= status::OVR;
                } else {
                    let at = self.clock.now() + 8 * u64::from(self.div.max(1));
                    self.pending = Some((v as u8, at));
                }
            }
            reg::CS => {
                let cs = v & 1 != 0;
                if cs && !self.cs {
                    self.accel.select();
                }
                self.cs = cs;
            }
            reg::DIV => self.div = (v & 0xFFFF).max(1),
            _ => {}
        }
        Ok(())
    }

    fn tick(&mut self, current_cycle: u64) -> Option<u32> {
        if let Some((tx, at)) = self.pending {
            if at <= current_cycle {
                self.pending = None;
                self.rx = if self.cs {
                    self.accel.transfer(tx)
                } else {
                    0xFF
                };
                self.status |= status::RXNE;
                self.transfers += 1;
            }
        }
        (self.ctrl & 2 != 0 && self.status & status::RXNE != 0).then_some(self.irq)
    }

    fn next_event(&self) -> Option<u64> {
        self.pending.map(|(_, at)| at)
    }

    fn name(&self) -> &'static str {
        "spi"
    }

    fn peek(&self, offset: u32) -> Option<u8> {
        self.reg_value(offset & !3)
            .map(|v| regs::extract(v, offset, AccessWidth::Byte) as u8)
    }

    fn reset(&mut self) {
        // The sensor is a separate chip: it keeps its readings.
        let accel = self.accel.clone();
        *self = Self::new(self.clock.clone(), self.irq);
        self.accel = accel;
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        Some(self)
    }

    whole_state!();
}
