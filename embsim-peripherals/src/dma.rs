//! Multi-channel DMA controller (bus master).
//!
//! Four channels, each a block of eight 32-bit registers at `0x20 * ch`:
//!
//! | Offset | Register    | Description |
//! |--------|-------------|-------------|
//! | `0x00` | `SRC`       | Source address (advances when `SRC_INC`) |
//! | `0x04` | `DST`       | Destination address (advances when `DST_INC`) |
//! | `0x08` | `COUNT`     | Transfers remaining |
//! | `0x0C` | `CTRL`      | bit0 `EN` (0→1 starts, 1→0 aborts), bit1 `IE`, bits3:2 `WIDTH` (0 byte, 1 half, 2 word), bit4 `SRC_INC`, bit5 `DST_INC`, bit6 `REQ_EN`, bits15:8 `PACE` (cycles per transfer, 0 = 1) |
//! | `0x10` | `STATUS`    | bit0 `BUSY` (RO), bit1 `DONE` (W1C), bit2 `ERROR` (W1C) |
//! | `0x14` | `REQ_ADDR`  | Flow-control register address |
//! | `0x18` | `REQ_MASK`  | |
//! | `0x1C` | `REQ_MATCH` | With `REQ_EN`, a transfer only happens when `(*REQ_ADDR & REQ_MASK) == REQ_MATCH` (e.g. UART `TX_FULL == 0` for memory→peripheral, `RX_AVAIL == 1` for peripheral→memory); otherwise the channel re-polls after `PACE` cycles. |
//!
//! `0x100` `IRQ_STATUS` (RO): bit `ch` set while channel `ch` has `DONE` or
//! `ERROR` with `IE`. The IRQ line is asserted while `IRQ_STATUS != 0`.
//!
//! The first transfer happens `PACE` cycles after `EN` is set, then one every
//! `PACE` cycles. A bus fault on either side sets `ERROR` and stops the
//! channel. Transfers go through the system bus like CPU accesses, so they
//! see the same faults and keep the decode cache coherent.

use crate::regs;
use embsim_core::{AccessWidth, BusDevice, BusFault, BusMaster, ClockHandle, SystemBus};
use std::any::Any;

/// Number of channels.
pub const CHANNELS: usize = 4;
const STRIDE: u32 = 0x20;

/// Per-channel register offsets.
pub mod reg {
    #![allow(missing_docs)]
    pub const SRC: u32 = 0x00;
    pub const DST: u32 = 0x04;
    pub const COUNT: u32 = 0x08;
    pub const CTRL: u32 = 0x0C;
    pub const STATUS: u32 = 0x10;
    pub const REQ_ADDR: u32 = 0x14;
    pub const REQ_MASK: u32 = 0x18;
    pub const REQ_MATCH: u32 = 0x1C;
    /// Global, not per channel.
    pub const IRQ_STATUS: u32 = 0x100;
}

/// `CTRL` bits.
pub mod ctrl {
    #![allow(missing_docs)]
    pub const EN: u32 = 1 << 0;
    pub const IE: u32 = 1 << 1;
    pub const WIDTH_BYTE: u32 = 0 << 2;
    pub const WIDTH_HALF: u32 = 1 << 2;
    pub const WIDTH_WORD: u32 = 2 << 2;
    pub const SRC_INC: u32 = 1 << 4;
    pub const DST_INC: u32 = 1 << 5;
    pub const REQ_EN: u32 = 1 << 6;
    pub const fn pace(cycles: u8) -> u32 {
        (cycles as u32) << 8
    }
}

/// `STATUS` bits.
pub mod status {
    #![allow(missing_docs)]
    pub const BUSY: u32 = 1 << 0;
    pub const DONE: u32 = 1 << 1;
    pub const ERROR: u32 = 1 << 2;
}

#[derive(Debug, Default, Clone, Copy)]
struct Channel {
    src: u32,
    dst: u32,
    count: u32,
    ctrl: u32,
    status: u32,
    req_addr: u32,
    req_mask: u32,
    req_match: u32,
    next_at: u64,
}

impl Channel {
    fn busy(&self) -> bool {
        self.status & status::BUSY != 0
    }
    fn width(&self) -> Option<AccessWidth> {
        match (self.ctrl >> 2) & 3 {
            0 => Some(AccessWidth::Byte),
            1 => Some(AccessWidth::HalfWord),
            2 => Some(AccessWidth::Word),
            _ => None,
        }
    }
    fn pace(&self) -> u64 {
        u64::from((self.ctrl >> 8) & 0xFF).max(1)
    }
    fn finish(&mut self, flag: u32) {
        self.status = (self.status & !status::BUSY) | flag;
        self.ctrl &= !ctrl::EN;
    }
    fn irq(&self) -> bool {
        self.ctrl & ctrl::IE != 0 && self.status & (status::DONE | status::ERROR) != 0
    }
}

/// DMA controller.
#[derive(Clone)]
pub struct Dma {
    clock: ClockHandle,
    irq: u32,
    ch: [Channel; CHANNELS],
    transfers: u64,
}

impl Dma {
    /// A DMA controller raising IRQ line `irq`.
    pub fn new(clock: ClockHandle, irq: u32) -> Self {
        Self {
            clock,
            irq,
            ch: [Channel::default(); CHANNELS],
            transfers: 0,
        }
    }

    /// Total completed transfers (all channels).
    pub fn transfers(&self) -> u64 {
        self.transfers
    }

    fn irq_status(&self) -> u32 {
        self.ch
            .iter()
            .enumerate()
            .filter(|(_, c)| c.irq())
            .fold(0, |a, (i, _)| a | 1 << i)
    }

    fn locate(offset: u32) -> Option<(usize, u32)> {
        let i = (offset / STRIDE) as usize;
        (i < CHANNELS).then_some((i, (offset % STRIDE) & !3))
    }

    fn reg_value(&self, offset: u32) -> Option<u32> {
        if offset & !3 == reg::IRQ_STATUS {
            return Some(self.irq_status());
        }
        let (i, r) = Self::locate(offset)?;
        let c = &self.ch[i];
        Some(match r {
            reg::SRC => c.src,
            reg::DST => c.dst,
            reg::COUNT => c.count,
            reg::CTRL => c.ctrl,
            reg::STATUS => c.status,
            reg::REQ_ADDR => c.req_addr,
            reg::REQ_MASK => c.req_mask,
            _ => c.req_match,
        })
    }
}

impl BusDevice for Dma {
    fn read(&mut self, offset: u32, width: AccessWidth) -> Result<u32, BusFault> {
        let v = self
            .reg_value(offset)
            .ok_or(BusFault::UnmappedAddress(offset))?;
        Ok(regs::extract(v, offset, width))
    }

    fn write(&mut self, offset: u32, width: AccessWidth, value: u32) -> Result<(), BusFault> {
        let old = self
            .reg_value(offset)
            .ok_or(BusFault::UnmappedAddress(offset))?;
        let v = regs::merge(old, offset, width, value);
        let Some((i, r)) = Self::locate(offset) else {
            return Ok(()); // IRQ_STATUS is read-only
        };
        let now = self.clock.now();
        let c = &mut self.ch[i];
        match r {
            reg::SRC => c.src = v,
            reg::DST => c.dst = v,
            reg::COUNT => c.count = v,
            reg::CTRL => {
                let was = c.ctrl & ctrl::EN != 0;
                c.ctrl = v & 0xFF7F;
                match (was, v & ctrl::EN != 0) {
                    (false, true) => {
                        c.status &= !(status::DONE | status::ERROR);
                        if c.count == 0 || c.width().is_none() {
                            c.finish(if c.count == 0 {
                                status::DONE
                            } else {
                                status::ERROR
                            });
                        } else {
                            c.status |= status::BUSY;
                            c.next_at = now + c.pace();
                        }
                    }
                    (true, false) => c.status &= !status::BUSY, // abort
                    _ => {}
                }
            }
            reg::STATUS => c.status &= !(v & (status::DONE | status::ERROR)),
            reg::REQ_ADDR => c.req_addr = v,
            reg::REQ_MASK => c.req_mask = v,
            _ => c.req_match = v,
        }
        Ok(())
    }

    fn tick(&mut self, _current_cycle: u64) -> Option<u32> {
        (self.irq_status() != 0).then_some(self.irq)
    }

    fn next_event(&self) -> Option<u64> {
        self.ch.iter().filter(|c| c.busy()).map(|c| c.next_at).min()
    }

    fn name(&self) -> &'static str {
        "dma"
    }

    fn peek(&self, offset: u32) -> Option<u8> {
        self.reg_value(offset)
            .map(|v| regs::extract(v, offset, AccessWidth::Byte) as u8)
    }

    fn reset(&mut self) {
        self.ch = [Channel::default(); CHANNELS];
    }

    whole_state!();

    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        Some(self)
    }

    fn as_bus_master(&mut self) -> Option<&mut dyn BusMaster> {
        Some(self)
    }
}

impl BusMaster for Dma {
    fn service(&mut self, now: u64, bus: &mut SystemBus) {
        for c in &mut self.ch {
            while c.busy() && c.next_at <= now {
                let Some(w) = c.width() else {
                    c.finish(status::ERROR);
                    break;
                };
                if c.ctrl & ctrl::REQ_EN != 0 {
                    match bus.read(c.req_addr, AccessWidth::Word) {
                        Ok(v) if v & c.req_mask == c.req_match => {}
                        Ok(_) => {
                            // Not ready: poll again one pace from now.
                            c.next_at = now + c.pace();
                            break;
                        }
                        Err(_) => {
                            c.finish(status::ERROR);
                            break;
                        }
                    }
                }
                let moved = bus.read(c.src, w).and_then(|v| bus.write(c.dst, w, v));
                if moved.is_err() {
                    c.finish(status::ERROR);
                    break;
                }
                self.transfers += 1;
                if c.ctrl & ctrl::SRC_INC != 0 {
                    c.src = c.src.wrapping_add(w.bytes());
                }
                if c.ctrl & ctrl::DST_INC != 0 {
                    c.dst = c.dst.wrapping_add(w.bytes());
                }
                c.count -= 1;
                c.next_at += c.pace();
                if c.count == 0 {
                    c.finish(status::DONE);
                }
            }
        }
    }
}
