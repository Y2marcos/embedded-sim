//! I2C controller (7-bit addressing) with a [`TempSensor`] at `0x48` and an
//! [`Eeprom`] at `0x50` on the bus.
//!
//! | Offset | Register | Description |
//! |--------|----------|-------------|
//! | `0x00` | `CTRL`   | bit 0 `EN`, bit 1 `IE` (interrupt when a command completes) |
//! | `0x04` | `STATUS` | bit 0 `BUSY`, bit 1 `DONE` (W1C), bit 2 `NACK` (W1C) |
//! | `0x08` | `ADDR`   | 7-bit target address |
//! | `0x0C` | `DATA`   | byte to write / last byte read |
//! | `0x10` | `CMD`    | 1 START+write, 2 START+read, 3 WRITE `DATA`, 4 READ (ACK), 5 READ (NACK), 6 STOP |
//! | `0x14` | `DIV`    | cycles per SCL period (min 1, reset 25) |
//!
//! Each command takes 9 SCL periods (START and STOP take 1). An address or
//! data byte nobody acknowledges sets `NACK`.

use crate::regs;
use crate::sensors::{Eeprom, I2cTarget, TempSensor};
use embsim_core::{AccessWidth, BusDevice, BusFault, ClockHandle};
use std::any::Any;

/// Register offsets.
pub mod reg {
    #![allow(missing_docs)]
    pub const CTRL: u32 = 0x00;
    pub const STATUS: u32 = 0x04;
    pub const ADDR: u32 = 0x08;
    pub const DATA: u32 = 0x0C;
    pub const CMD: u32 = 0x10;
    pub const DIV: u32 = 0x14;
}

/// Status bits.
pub mod status {
    #![allow(missing_docs)]
    pub const BUSY: u32 = 1;
    pub const DONE: u32 = 2;
    pub const NACK: u32 = 4;
}

/// Commands.
pub mod cmd {
    #![allow(missing_docs)]
    pub const START_WRITE: u32 = 1;
    pub const START_READ: u32 = 2;
    pub const WRITE: u32 = 3;
    pub const READ_ACK: u32 = 4;
    pub const READ_NACK: u32 = 5;
    pub const STOP: u32 = 6;
}

const RESET_DIV: u32 = 25;

/// I2C controller and the targets on its bus.
#[derive(Clone)]
pub struct I2c {
    clock: ClockHandle,
    irq: u32,
    ctrl: u32,
    status: u32,
    addr: u8,
    data: u8,
    div: u32,
    /// Command in flight and its completion cycle.
    pending: Option<(u32, u64)>,
    /// Target selected by the last START (index), if it acknowledged.
    active: Option<usize>,
    temp: TempSensor,
    eeprom: Eeprom,
}

impl I2c {
    /// A controller raising IRQ `irq`.
    pub fn new(clock: ClockHandle, irq: u32) -> Self {
        Self {
            clock,
            irq,
            ctrl: 0,
            status: 0,
            addr: 0,
            data: 0,
            div: RESET_DIV,
            pending: None,
            active: None,
            temp: TempSensor::default(),
            eeprom: Eeprom::default(),
        }
    }

    /// The temperature sensor (to set what it reports).
    pub fn temp_sensor(&mut self) -> &mut TempSensor {
        &mut self.temp
    }

    /// The EEPROM.
    pub fn eeprom(&self) -> &Eeprom {
        &self.eeprom
    }

    fn target(&mut self, i: usize) -> &mut dyn I2cTarget {
        if i == 0 {
            &mut self.temp
        } else {
            &mut self.eeprom
        }
    }

    fn find(&self, addr: u8) -> Option<usize> {
        [self.temp.address(), self.eeprom.address()]
            .iter()
            .position(|&a| a == addr)
    }

    fn execute(&mut self, c: u32) {
        match c {
            cmd::START_WRITE | cmd::START_READ => {
                self.active = self.find(self.addr);
                match self.active {
                    Some(i) => self.target(i).start(c == cmd::START_READ),
                    None => self.status |= status::NACK,
                }
            }
            cmd::WRITE => {
                let data = self.data;
                let ack = self.active.is_some_and(|i| self.target(i).write(data));
                if !ack {
                    self.status |= status::NACK;
                }
            }
            cmd::READ_ACK | cmd::READ_NACK => {
                self.data = match self.active {
                    Some(i) => self.target(i).read(),
                    None => 0xFF,
                };
            }
            cmd::STOP => {
                if let Some(i) = self.active.take() {
                    self.target(i).stop();
                }
            }
            _ => {}
        }
        self.status |= status::DONE;
    }

    fn reg_value(&self, r: u32) -> Option<u32> {
        Some(match r {
            reg::CTRL => self.ctrl,
            reg::STATUS => self.status | u32::from(self.pending.is_some()),
            reg::ADDR => u32::from(self.addr),
            reg::DATA => u32::from(self.data),
            reg::CMD => 0,
            reg::DIV => self.div,
            _ => return None,
        })
    }
}

impl BusDevice for I2c {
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
            reg::CTRL => self.ctrl = v & 3,
            reg::STATUS => self.status &= !(v & (status::DONE | status::NACK)),
            reg::ADDR => self.addr = (v & 0x7F) as u8,
            reg::DATA => self.data = v as u8,
            reg::CMD if self.ctrl & 1 != 0 && self.pending.is_none() && (1..=6).contains(&v) => {
                let periods = if v == cmd::START_WRITE || v == cmd::START_READ {
                    10 // START + 8 address bits + ACK
                } else if v == cmd::STOP {
                    1
                } else {
                    9
                };
                self.status &= !status::DONE;
                self.pending = Some((v, self.clock.now() + periods * u64::from(self.div.max(1))));
            }
            reg::DIV => self.div = (v & 0xFFFF).max(1),
            _ => {}
        }
        Ok(())
    }

    fn tick(&mut self, current_cycle: u64) -> Option<u32> {
        if let Some((c, at)) = self.pending {
            if at <= current_cycle {
                self.pending = None;
                self.execute(c);
            }
        }
        (self.ctrl & 2 != 0 && self.status & status::DONE != 0).then_some(self.irq)
    }

    fn next_event(&self) -> Option<u64> {
        self.pending.map(|(_, at)| at)
    }

    fn name(&self) -> &'static str {
        "i2c"
    }

    fn peek(&self, offset: u32) -> Option<u8> {
        self.reg_value(offset & !3)
            .map(|v| regs::extract(v, offset, AccessWidth::Byte) as u8)
    }

    fn reset(&mut self) {
        // Targets are separate chips: they keep their state (the EEPROM is
        // non-volatile anyway). Field by field: a reset must not allocate.
        self.ctrl = 0;
        self.status = 0;
        self.addr = 0;
        self.data = 0;
        self.div = RESET_DIV;
        self.pending = None;
        self.active = None;
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        Some(self)
    }

    whole_state!();
}
