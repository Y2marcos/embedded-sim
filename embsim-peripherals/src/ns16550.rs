//! A 16550-compatible UART (UART1), the de-facto standard serial port that
//! RTOSes such as Zephyr drive with their stock `ns16550` driver.
//!
//! Registers are 4 bytes apart (`reg-shift = 2`); only the low byte of each
//! is significant. 16-byte FIFOs; a frame takes `10 * divisor` cycles (with
//! `divisor = DLM:DLL`, min 1).
//!
//! | Offset | DLAB=0 read / write | DLAB=1 |
//! |--------|---------------------|--------|
//! | `0x00` | `RBR` / `THR`       | `DLL`  |
//! | `0x04` | `IER`               | `DLM`  |
//! | `0x08` | `IIR` / `FCR`       |        |
//! | `0x0C` | `LCR` (bit 7 = DLAB)|        |
//! | `0x10` | `MCR`               |        |
//! | `0x14` | `LSR`               |        |
//! | `0x18` | `MSR`               |        |
//! | `0x1C` | `SCR`               |        |

use crate::uart::UartBackend;
use embsim_core::{AccessWidth, BusDevice, BusFault, ClockHandle};
use std::any::Any;
use std::collections::VecDeque;

const FIFO: usize = 16;

mod lsr {
    pub const DR: u8 = 0x01;
    pub const OE: u8 = 0x02;
    pub const THRE: u8 = 0x20;
    pub const TEMT: u8 = 0x40;
}

mod ier {
    pub const ERBFI: u8 = 0x01;
    pub const ETBEI: u8 = 0x02;
}

/// Snapshot state (everything but the host-side backend).
#[derive(Clone)]
struct State {
    ier: u8,
    lcr: u8,
    mcr: u8,
    scr: u8,
    fcr: u8,
    dll: u8,
    dlm: u8,
    overrun: bool,
    /// Set when THR became empty, cleared by reading IIR or writing THR
    /// (the 16550's THRE interrupt semantics).
    thre_pending: bool,
    rx: VecDeque<u8>,
    tx: VecDeque<u8>,
    shifting: Option<(u8, u64)>,
    rx_script: VecDeque<(u64, u8)>,
    emitted: u64,
    captured: Option<Vec<(u64, u8)>>,
}

/// 16550 UART.
pub struct Ns16550 {
    clock: ClockHandle,
    irq: u32,
    s: State,
    backend: Option<Box<dyn UartBackend>>,
    high_water: u64,
}

impl Ns16550 {
    /// A UART raising IRQ `irq`.
    pub fn new(clock: ClockHandle, irq: u32) -> Self {
        Self {
            clock,
            irq,
            s: State {
                ier: 0,
                lcr: 0,
                mcr: 0,
                scr: 0,
                fcr: 0,
                dll: 1,
                dlm: 0,
                overrun: false,
                thre_pending: false,
                rx: VecDeque::with_capacity(FIFO),
                tx: VecDeque::with_capacity(FIFO),
                shifting: None,
                rx_script: VecDeque::new(),
                emitted: 0,
                captured: None,
            },
            backend: None,
            high_water: 0,
        }
    }

    /// Forward transmitted bytes to `backend`.
    pub fn with_backend(mut self, backend: Box<dyn UartBackend>) -> Self {
        self.backend = Some(backend);
        self
    }

    /// Keep a copy of everything transmitted.
    pub fn with_capture(mut self) -> Self {
        self.s.captured = Some(Vec::new());
        self
    }

    /// Everything transmitted, as text.
    pub fn captured_string(&self) -> String {
        self.s
            .captured
            .as_deref()
            .unwrap_or(&[])
            .iter()
            .map(|&(_, b)| char::from(b))
            .collect()
    }

    /// Deliver `bytes` to RX starting at cycle `at`, one frame apart.
    pub fn schedule_rx(&mut self, at: u64, bytes: &[u8]) {
        let frame = self.frame();
        for (i, &b) in bytes.iter().enumerate() {
            let t = at + frame * i as u64;
            let pos = self.s.rx_script.partition_point(|&(c, _)| c <= t);
            self.s.rx_script.insert(pos, (t, b));
        }
    }

    fn frame(&self) -> u64 {
        10 * u64::from(u16::from_le_bytes([self.s.dll, self.s.dlm]).max(1))
    }

    fn dlab(&self) -> bool {
        self.s.lcr & 0x80 != 0
    }

    fn lsr(&self) -> u8 {
        let mut v = 0;
        if !self.s.rx.is_empty() {
            v |= lsr::DR;
        }
        if self.s.overrun {
            v |= lsr::OE;
        }
        if self.s.tx.is_empty() {
            v |= lsr::THRE;
            if self.s.shifting.is_none() {
                v |= lsr::TEMT;
            }
        }
        v
    }

    fn iir(&self) -> u8 {
        let fifo = if self.s.fcr & 1 != 0 { 0xC0 } else { 0 };
        let id = if self.s.ier & ier::ERBFI != 0 && !self.s.rx.is_empty() {
            0x04
        } else if self.s.ier & ier::ETBEI != 0 && self.s.thre_pending {
            0x02
        } else {
            0x01
        };
        fifo | id
    }

    fn irq_asserted(&self) -> bool {
        self.iir() & 1 == 0
    }

    fn start_next(&mut self, now: u64) {
        if self.s.shifting.is_none() {
            if let Some(b) = self.s.tx.pop_front() {
                self.s.shifting = Some((b, now + self.frame()));
                if self.s.tx.is_empty() {
                    self.s.thre_pending = true;
                }
            }
        }
    }

    fn reg_read(&mut self, r: u32, side_effects: bool) -> u8 {
        match r {
            0 if self.dlab() => self.s.dll,
            0 => {
                if side_effects {
                    self.s.rx.pop_front().unwrap_or(0)
                } else {
                    self.s.rx.front().copied().unwrap_or(0)
                }
            }
            1 if self.dlab() => self.s.dlm,
            1 => self.s.ier,
            2 => {
                let v = self.iir();
                if side_effects && v & 0x0F == 0x02 {
                    self.s.thre_pending = false;
                }
                v
            }
            3 => self.s.lcr,
            4 => self.s.mcr,
            5 => {
                let v = self.lsr();
                if side_effects {
                    self.s.overrun = false;
                }
                v
            }
            6 => 0xB0, // DCD, DSR, CTS asserted
            7 => self.s.scr,
            _ => 0,
        }
    }
}

impl BusDevice for Ns16550 {
    fn read(&mut self, offset: u32, width: AccessWidth) -> Result<u32, BusFault> {
        if offset >= 0x20 || (offset & 3) + width.bytes() > 4 {
            return Err(BusFault::UnmappedAddress(offset));
        }
        if offset & 3 != 0 {
            return Ok(0);
        }
        Ok(u32::from(self.reg_read(offset >> 2, true)))
    }

    fn write(&mut self, offset: u32, width: AccessWidth, value: u32) -> Result<(), BusFault> {
        if offset >= 0x20 || (offset & 3) + width.bytes() > 4 {
            return Err(BusFault::UnmappedAddress(offset));
        }
        if offset & 3 != 0 {
            return Ok(());
        }
        let v = value as u8;
        match offset >> 2 {
            0 if self.dlab() => self.s.dll = v,
            0 => {
                if self.s.tx.len() < FIFO {
                    self.s.tx.push_back(v);
                }
                self.s.thre_pending = false;
                self.start_next(self.clock.now());
            }
            1 if self.dlab() => self.s.dlm = v,
            1 => {
                // Enabling ETBEI with an empty THR raises THRE right away.
                if v & ier::ETBEI != 0 && self.s.ier & ier::ETBEI == 0 && self.s.tx.is_empty() {
                    self.s.thre_pending = true;
                }
                self.s.ier = v & 0x0F;
            }
            2 => {
                self.s.fcr = v & 0xC9;
                if v & 2 != 0 {
                    self.s.rx.clear();
                }
                if v & 4 != 0 {
                    self.s.tx.clear();
                }
            }
            3 => self.s.lcr = v,
            4 => self.s.mcr = v & 0x1F,
            7 => self.s.scr = v,
            _ => {}
        }
        Ok(())
    }

    fn tick(&mut self, now: u64) -> Option<u32> {
        while let Some((b, done)) = self.s.shifting {
            if done > now {
                break;
            }
            self.s.shifting = None;
            self.s.emitted += 1;
            if self.s.emitted > self.high_water {
                self.high_water = self.s.emitted;
                if let Some(be) = &mut self.backend {
                    be.transmit(b, done);
                }
            }
            if let Some(c) = &mut self.s.captured {
                c.push((done, b));
            }
            self.start_next(done);
        }
        while let Some(&(at, b)) = self.s.rx_script.front() {
            if at > now {
                break;
            }
            self.s.rx_script.pop_front();
            if self.s.rx.len() < FIFO {
                self.s.rx.push_back(b);
            } else {
                self.s.overrun = true;
            }
        }
        self.irq_asserted().then_some(self.irq)
    }

    fn next_event(&self) -> Option<u64> {
        let tx = self.s.shifting.map(|(_, t)| t);
        let rx = self.s.rx_script.front().map(|&(t, _)| t);
        match (tx, rx) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    fn name(&self) -> &'static str {
        "ns16550"
    }

    fn peek(&self, offset: u32) -> Option<u8> {
        if offset >= 0x20 || offset & 3 != 0 {
            return None;
        }
        // Side-effect free view (a peek must not pop the RX FIFO).
        let mut copy = Ns16550 {
            clock: self.clock.clone(),
            irq: self.irq,
            s: self.s.clone(),
            backend: None,
            high_water: 0,
        };
        Some(copy.reg_read(offset >> 2, false))
    }

    fn reset(&mut self) {
        // Field by field (a reset must not allocate); the RX script and the
        // capture belong to the outside world.
        let s = &mut self.s;
        s.ier = 0;
        s.lcr = 0;
        s.mcr = 0;
        s.scr = 0;
        s.fcr = 0;
        s.dll = 1;
        s.dlm = 0;
        s.overrun = false;
        s.thre_pending = false;
        s.rx.clear();
        s.tx.clear();
        s.shifting = None;
    }

    fn history_diverged(&mut self) {
        self.high_water = self.s.emitted;
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        Some(self)
    }

    fn save_state(&self) -> Option<Box<dyn Any>> {
        Some(Box::new(self.s.clone()))
    }

    fn restore_state(&mut self, state: &dyn Any) {
        if let Some(s) = state.downcast_ref::<State>() {
            self.s.clone_from(s);
        }
    }
}
