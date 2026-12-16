//! 32-pin GPIO port with edge interrupts.
//!
//! | Offset | Register     | Description |
//! |--------|--------------|-------------|
//! | `0x00` | `DIR`        | 1 = output |
//! | `0x04` | `OUT`        | Output latch |
//! | `0x08` | `IN`         | Pin levels (RO): `OUT` for outputs, the external level for inputs |
//! | `0x0C` | `SET`        | Write 1s to set `OUT` bits |
//! | `0x10` | `CLR`        | Write 1s to clear `OUT` bits |
//! | `0x14` | `RISE_IE`    | Interrupt on rising edges of inputs |
//! | `0x18` | `FALL_IE`    | Interrupt on falling edges of inputs |
//! | `0x1C` | `IRQ_STATUS` | Latched edge flags, write 1 to clear; IRQ while non-zero |
//!
//! The host drives inputs with [`Gpio::schedule_input`] (at virtual cycles,
//! so runs stay deterministic) and reads every output change, timestamped,
//! from [`Gpio::output_log`].

use crate::regs;
use embsim_core::{AccessWidth, BusDevice, BusFault, ClockHandle};
use std::any::Any;
use std::collections::VecDeque;

/// Register offsets.
pub mod reg {
    #![allow(missing_docs)]
    pub const DIR: u32 = 0x00;
    pub const OUT: u32 = 0x04;
    pub const IN: u32 = 0x08;
    pub const SET: u32 = 0x0C;
    pub const CLR: u32 = 0x10;
    pub const RISE_IE: u32 = 0x14;
    pub const FALL_IE: u32 = 0x18;
    pub const IRQ_STATUS: u32 = 0x1C;
}

/// Output changes kept by [`Gpio::output_log`].
pub const LOG_CAPACITY: usize = 4096;

/// GPIO port.
#[derive(Clone)]
pub struct Gpio {
    clock: ClockHandle,
    irq: u32,
    dir: u32,
    out: u32,
    ext: u32,
    rise_ie: u32,
    fall_ie: u32,
    status: u32,
    /// Scripted input changes `(cycle, pin, level)`, sorted by cycle.
    script: VecDeque<(u64, u8, bool)>,
    /// `(cycle, OUT & DIR)` after every change of the driven outputs; the
    /// most recent [`LOG_CAPACITY`] changes (allocated up front, so a
    /// register write never allocates).
    log: VecDeque<(u64, u32)>,
}

impl Gpio {
    /// A port with every pin an input, raising IRQ `irq`.
    pub fn new(clock: ClockHandle, irq: u32) -> Self {
        Self {
            clock,
            irq,
            dir: 0,
            out: 0,
            ext: 0,
            rise_ie: 0,
            fall_ie: 0,
            status: 0,
            script: VecDeque::new(),
            log: VecDeque::with_capacity(LOG_CAPACITY),
        }
    }

    /// Drive input `pin` (0..32) to `level` at virtual cycle `at`.
    pub fn schedule_input(&mut self, at: u64, pin: u8, level: bool) {
        let pin = pin & 31;
        let pos = self.script.partition_point(|&(c, _, _)| c <= at);
        self.script.insert(pos, (at, pin, level));
    }

    /// Changes of the driven outputs, oldest first: `(cycle, OUT & DIR)`
    /// (the latest [`LOG_CAPACITY`]).
    pub fn output_log(&self) -> impl Iterator<Item = (u64, u32)> + '_ {
        self.log.iter().copied()
    }

    /// Current pin levels.
    pub fn pins(&self) -> u32 {
        (self.out & self.dir) | (self.ext & !self.dir)
    }

    fn set_out(&mut self, v: u32) {
        let before = self.out & self.dir;
        self.out = v;
        self.note_outputs(before);
    }

    fn note_outputs(&mut self, before: u32) {
        let now = self.out & self.dir;
        if now != before {
            if self.log.len() == LOG_CAPACITY {
                self.log.pop_front();
            }
            self.log.push_back((self.clock.now(), now));
        }
    }

    fn set_ext(&mut self, new: u32) {
        let inputs = !self.dir;
        let rose = !self.ext & new & inputs;
        let fell = self.ext & !new & inputs;
        self.status |= (rose & self.rise_ie) | (fell & self.fall_ie);
        self.ext = new;
    }

    fn reg_value(&self, r: u32) -> Option<u32> {
        Some(match r {
            reg::DIR => self.dir,
            reg::OUT => self.out,
            reg::IN => self.pins(),
            reg::SET | reg::CLR => 0,
            reg::RISE_IE => self.rise_ie,
            reg::FALL_IE => self.fall_ie,
            reg::IRQ_STATUS => self.status,
            _ => return None,
        })
    }
}

impl BusDevice for Gpio {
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
            reg::DIR => {
                let before = self.out & self.dir;
                self.dir = v;
                self.note_outputs(before);
            }
            reg::OUT => self.set_out(v),
            reg::SET => self.set_out(self.out | v),
            reg::CLR => self.set_out(self.out & !v),
            reg::RISE_IE => self.rise_ie = v,
            reg::FALL_IE => self.fall_ie = v,
            reg::IRQ_STATUS => self.status &= !v,
            _ => {}
        }
        Ok(())
    }

    fn tick(&mut self, current_cycle: u64) -> Option<u32> {
        while let Some(&(at, pin, level)) = self.script.front() {
            if at > current_cycle {
                break;
            }
            self.script.pop_front();
            let bit = 1u32 << pin;
            let new = if level {
                self.ext | bit
            } else {
                self.ext & !bit
            };
            self.set_ext(new);
        }
        (self.status != 0).then_some(self.irq)
    }

    fn next_event(&self) -> Option<u64> {
        self.script.front().map(|&(at, _, _)| at)
    }

    fn name(&self) -> &'static str {
        "gpio"
    }

    fn peek(&self, offset: u32) -> Option<u8> {
        self.reg_value(offset & !3)
            .map(|v| regs::extract(v, offset, AccessWidth::Byte) as u8)
    }

    fn reset(&mut self) {
        // External levels, the input script and the output log belong to
        // the outside world and survive a reset of the chip. (Field by
        // field: a reset must not allocate.)
        let before = self.out & self.dir;
        self.dir = 0;
        self.out = 0;
        self.rise_ie = 0;
        self.fall_ie = 0;
        self.status = 0;
        self.note_outputs(before);
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        Some(self)
    }

    whole_state!();
}
