//! UART0: TX/RX FIFOs, baud-rate timing on the virtual clock, level IRQ.
//!
//! # Register map (32-bit registers, byte/halfword access allowed)
//!
//! | Offset | Name      | Access | Description |
//! |--------|-----------|--------|-------------|
//! | 0x00   | `DATA`    | R/W    | Write: push byte to TX FIFO (dropped and `TX_OVERRUN` set if full or TX disabled). Read: pop RX FIFO; bit 31 set and data 0 when empty. |
//! | 0x04   | `STATUS`  | R/W1C  | bit0 `TX_FULL`, bit1 `TX_IDLE` (FIFO empty and shifter idle), bit2 `RX_AVAIL`, bit3 `RX_FULL`, bit4 `TX_OVERRUN` (W1C), bit5 `RX_OVERRUN` (W1C). |
//! | 0x08   | `CTRL`    | R/W    | bit0 `TXEN`, bit1 `RXEN`, bit2 `TXIE` (IRQ while TX idle), bit3 `RXIE` (IRQ while RX data available). Reset: `TXEN \| RXEN`. |
//! | 0x0C   | `BAUDDIV` | R/W    | Virtual cycles per bit (low 16 bits). A frame is 10 bits (start + 8 data + stop). 0 means one cycle per frame. Reset: 16. |
//!
//! Any other offset in the window faults (load/store access fault), which
//! catches firmware that targets the wrong peripheral.
//!
//! Timing: a byte written to `DATA` enters the FIFO immediately; the shifter
//! starts it at the end of the writing instruction and the byte reaches the
//! backend `10 * BAUDDIV` cycles later. Bytes already queued go out back to
//! back with exact spacing. The UART reports the end of the current frame
//! (and the next scripted RX arrival) through `next_event`, so it is only
//! ticked when something happens.
//!
//! RX: host code can deliver bytes immediately with [`Uart::receive`] or
//! deterministically at chosen virtual cycles with [`Uart::schedule_rx`].

use embsim_core::{AccessWidth, BusDevice, BusFault};
use std::any::Any;
use std::collections::VecDeque;
use std::io::Write;

/// FIFO depth (both directions).
pub const FIFO_DEPTH: usize = 16;

/// Register offsets.
pub mod reg {
    #![allow(missing_docs)]
    pub const DATA: u32 = 0x00;
    pub const STATUS: u32 = 0x04;
    pub const CTRL: u32 = 0x08;
    pub const BAUDDIV: u32 = 0x0C;
}

/// `STATUS` bits.
pub mod status {
    #![allow(missing_docs)]
    pub const TX_FULL: u32 = 1 << 0;
    pub const TX_IDLE: u32 = 1 << 1;
    pub const RX_AVAIL: u32 = 1 << 2;
    pub const RX_FULL: u32 = 1 << 3;
    pub const TX_OVERRUN: u32 = 1 << 4;
    pub const RX_OVERRUN: u32 = 1 << 5;
}

/// `CTRL` bits.
pub mod ctrl {
    #![allow(missing_docs)]
    pub const TXEN: u32 = 1 << 0;
    pub const RXEN: u32 = 1 << 1;
    pub const TXIE: u32 = 1 << 2;
    pub const RXIE: u32 = 1 << 3;
}

const RESET_CTRL: u32 = ctrl::TXEN | ctrl::RXEN;
const RESET_BAUDDIV: u32 = 16;
const BITS_PER_FRAME: u64 = 10;

/// Where transmitted bytes go.
pub trait UartBackend {
    /// A byte finished shifting out at virtual cycle `cycle`.
    fn transmit(&mut self, byte: u8, cycle: u64);
}

/// Writes transmitted bytes to the host's stdout (flushed at each newline).
#[derive(Default)]
pub struct StdoutBackend;

impl UartBackend for StdoutBackend {
    fn transmit(&mut self, byte: u8, _cycle: u64) {
        let mut out = std::io::stdout().lock();
        // Host I/O errors must not affect the simulation; drop them.
        let _ = out.write_all(&[byte]);
        if byte == b'\n' {
            let _ = out.flush();
        }
    }
}

#[derive(Clone, Copy)]
struct Fifo {
    buf: [u8; FIFO_DEPTH],
    head: usize,
    len: usize,
}

impl Fifo {
    const fn new() -> Self {
        Self {
            buf: [0; FIFO_DEPTH],
            head: 0,
            len: 0,
        }
    }
    fn push(&mut self, b: u8) -> bool {
        if self.len == FIFO_DEPTH {
            return false;
        }
        self.buf[(self.head + self.len) % FIFO_DEPTH] = b;
        self.len += 1;
        true
    }
    fn pop(&mut self) -> Option<u8> {
        if self.len == 0 {
            return None;
        }
        let b = self.buf[self.head];
        self.head = (self.head + 1) % FIFO_DEPTH;
        self.len -= 1;
        Some(b)
    }
    fn is_full(&self) -> bool {
        self.len == FIFO_DEPTH
    }
    fn is_empty(&self) -> bool {
        self.len == 0
    }
}

/// UART peripheral.
pub struct Uart {
    irq: u32,
    ctrl: u32,
    bauddiv: u32,
    sticky: u32,
    tx: Fifo,
    rx: Fifo,
    /// Byte on the wire and the cycle at which its stop bit ends.
    shifting: Option<(u8, u64)>,
    /// Scripted RX arrivals `(cycle, byte)`, sorted by cycle.
    rx_script: VecDeque<(u64, u8)>,
    backend: Option<Box<dyn UartBackend>>,
    capture: Option<Vec<(u64, u8)>>,
    /// Bytes transmitted on this timeline.
    emitted: u64,
    /// Most bytes ever handed to the backend. After a rewind, replayed
    /// bytes below this mark are not sent to the host again.
    high_water: u64,
}

/// UART state saved in snapshots (no host-side sinks).
#[derive(Clone)]
struct UartState {
    ctrl: u32,
    bauddiv: u32,
    sticky: u32,
    tx: Fifo,
    rx: Fifo,
    shifting: Option<(u8, u64)>,
    rx_script: VecDeque<(u64, u8)>,
    emitted: u64,
    /// Test capture (only when enabled), so seeking forward restores it too.
    captured: Option<Vec<(u64, u8)>>,
}

impl Uart {
    /// A UART that raises IRQ line `irq`.
    pub fn new(irq: u32) -> Self {
        Self {
            irq,
            ctrl: RESET_CTRL,
            bauddiv: RESET_BAUDDIV,
            sticky: 0,
            tx: Fifo::new(),
            rx: Fifo::new(),
            shifting: None,
            rx_script: VecDeque::new(),
            backend: None,
            capture: None,
            emitted: 0,
            high_water: 0,
        }
    }

    /// Forward transmitted bytes to `backend`.
    pub fn with_backend(mut self, backend: Box<dyn UartBackend>) -> Self {
        self.backend = Some(backend);
        self
    }

    /// Record every transmitted byte (with its completion cycle) for inspection.
    pub fn with_capture(mut self) -> Self {
        self.capture = Some(Vec::with_capacity(4096));
        self
    }

    /// Bytes transmitted so far (empty unless capture is enabled).
    pub fn captured(&self) -> impl Iterator<Item = u8> + '_ {
        self.capture.iter().flatten().map(|&(_, b)| b)
    }

    /// Transmitted bytes as a lossy UTF-8 string.
    pub fn captured_string(&self) -> String {
        String::from_utf8_lossy(&self.captured().collect::<Vec<_>>()).into_owned()
    }

    /// Transmitted bytes with the virtual cycle at which each one completed.
    pub fn captured_timed(&self) -> &[(u64, u8)] {
        self.capture.as_deref().unwrap_or(&[])
    }

    /// Deliver a byte to the RX side (as if received on the wire).
    /// Returns `false` (and flags `RX_OVERRUN`) when dropped.
    pub fn receive(&mut self, byte: u8) -> bool {
        if self.ctrl & ctrl::RXEN == 0 || !self.rx.push(byte) {
            self.sticky |= status::RX_OVERRUN;
            return false;
        }
        true
    }

    /// Deliver `bytes` to the RX side starting at virtual cycle `at`, one
    /// frame time apart (at the current `BAUDDIV`). Deterministic
    /// alternative to [`Uart::receive`].
    pub fn schedule_rx(&mut self, at: u64, bytes: &[u8]) {
        let frame = self.frame_cycles();
        for (i, &b) in bytes.iter().enumerate() {
            let t = at + frame * i as u64;
            let pos = self.rx_script.partition_point(|&(c, _)| c <= t);
            self.rx_script.insert(pos, (t, b));
        }
    }

    /// Virtual cycles per frame (10 bits) at the current `BAUDDIV`.
    pub fn frame_cycles(&self) -> u64 {
        (u64::from(self.bauddiv & 0xFFFF) * BITS_PER_FRAME).max(1)
    }

    fn status(&self) -> u32 {
        let mut s = self.sticky;
        if self.tx.is_full() {
            s |= status::TX_FULL;
        }
        if self.tx.is_empty() && self.shifting.is_none() {
            s |= status::TX_IDLE;
        }
        if !self.rx.is_empty() {
            s |= status::RX_AVAIL;
        }
        if self.rx.is_full() {
            s |= status::RX_FULL;
        }
        s
    }

    fn irq_asserted(&self) -> bool {
        let st = self.status();
        (self.ctrl & ctrl::TXIE != 0 && st & status::TX_IDLE != 0)
            || (self.ctrl & ctrl::RXIE != 0 && st & status::RX_AVAIL != 0)
    }
}

impl BusDevice for Uart {
    fn read(&mut self, offset: u32, width: AccessWidth) -> Result<u32, BusFault> {
        let shift = (offset & 3) * 8;
        let v = match offset & !3 {
            reg::DATA if shift == 0 => match self.rx.pop() {
                Some(b) => u32::from(b),
                None => 0x8000_0000,
            },
            // Upper lanes of DATA: only the "empty" flag lives there; no pop.
            reg::DATA => {
                if self.rx.is_empty() {
                    0x8000_0000
                } else {
                    0
                }
            }
            reg::STATUS => self.status(),
            reg::CTRL => self.ctrl,
            reg::BAUDDIV => self.bauddiv,
            _ => return Err(BusFault::UnmappedAddress(offset)),
        };
        Ok((v >> shift) & width.mask())
    }

    fn write(&mut self, offset: u32, width: AccessWidth, value: u32) -> Result<(), BusFault> {
        let shift = (offset & 3) * 8;
        let lane_mask = width.mask() << shift;
        let value = value << shift;
        match offset & !3 {
            reg::DATA => {
                if shift == 0 && (self.ctrl & ctrl::TXEN == 0 || !self.tx.push(value as u8)) {
                    self.sticky |= status::TX_OVERRUN;
                }
            }
            reg::STATUS => {
                self.sticky &= !(value & lane_mask & (status::TX_OVERRUN | status::RX_OVERRUN))
            }
            reg::CTRL => self.ctrl = ((self.ctrl & !lane_mask) | (value & lane_mask)) & 0xF,
            reg::BAUDDIV => {
                self.bauddiv = ((self.bauddiv & !lane_mask) | (value & lane_mask)) & 0xFFFF
            }
            _ => return Err(BusFault::UnmappedAddress(offset)),
        }
        Ok(())
    }

    fn tick(&mut self, current_cycle: u64) -> Option<u32> {
        while let Some(&(at, byte)) = self.rx_script.front() {
            if at > current_cycle {
                break;
            }
            self.rx_script.pop_front();
            self.receive(byte);
        }
        // A byte that was waiting in the FIFO starts when the line frees up;
        // a byte written since the last tick starts now.
        let mut line_free = current_cycle;
        loop {
            match self.shifting {
                Some((byte, done)) if done <= current_cycle => {
                    if let Some(c) = &mut self.capture {
                        c.push((done, byte));
                    }
                    if self.emitted >= self.high_water {
                        if let Some(b) = &mut self.backend {
                            b.transmit(byte, done);
                        }
                        self.high_water = self.emitted + 1;
                    }
                    self.emitted += 1;
                    self.shifting = None;
                    line_free = done;
                }
                Some(_) => break,
                None => match self.tx.pop() {
                    Some(byte) => self.shifting = Some((byte, line_free + self.frame_cycles())),
                    None => break,
                },
            }
        }
        self.irq_asserted().then_some(self.irq)
    }

    fn next_event(&self) -> Option<u64> {
        let tx = self.shifting.map(|(_, done)| done);
        let rx = self.rx_script.front().map(|&(at, _)| at);
        match (tx, rx) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    fn name(&self) -> &'static str {
        "uart0"
    }

    fn peek(&self, offset: u32) -> Option<u8> {
        // Register reads have side effects only on DATA; expose the rest.
        let v = match offset & !3 {
            reg::STATUS => self.status(),
            reg::CTRL => self.ctrl,
            reg::BAUDDIV => self.bauddiv,
            _ => return None,
        };
        Some((v >> ((offset & 3) * 8)) as u8)
    }

    fn reset(&mut self) {
        self.ctrl = RESET_CTRL;
        self.bauddiv = RESET_BAUDDIV;
        self.sticky = 0;
        self.tx = Fifo::new();
        self.rx = Fifo::new();
        self.shifting = None;
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        Some(self)
    }

    fn history_diverged(&mut self) {
        self.high_water = self.emitted;
    }

    fn save_state(&self) -> Option<Box<dyn Any>> {
        Some(Box::new(UartState {
            ctrl: self.ctrl,
            bauddiv: self.bauddiv,
            sticky: self.sticky,
            tx: self.tx,
            rx: self.rx,
            shifting: self.shifting,
            rx_script: self.rx_script.clone(),
            emitted: self.emitted,
            captured: self.capture.clone(),
        }))
    }

    fn restore_state(&mut self, state: &dyn Any) {
        let Some(s) = state.downcast_ref::<UartState>() else {
            return;
        };
        self.ctrl = s.ctrl;
        self.bauddiv = s.bauddiv;
        self.sticky = s.sticky;
        self.tx = s.tx;
        self.rx = s.rx;
        self.shifting = s.shifting;
        self.rx_script.clone_from(&s.rx_script);
        self.emitted = s.emitted;
        if self.capture.is_some() {
            self.capture.clone_from(&s.captured);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use AccessWidth::*;

    fn st(u: &mut Uart) -> u32 {
        u.read(reg::STATUS, Word).expect("status")
    }

    #[test]
    fn baud_timing_is_exact_and_back_to_back() {
        let mut u = Uart::new(1).with_capture();
        u.write(reg::BAUDDIV, Word, 4).expect("w"); // 40 cycles per byte
        u.tick(100);
        u.write(reg::DATA, Byte, u32::from(b'A')).expect("w");
        u.write(reg::DATA, Byte, u32::from(b'B')).expect("w");
        assert_eq!(st(&mut u) & status::TX_IDLE, 0);
        u.tick(101); // A starts at 101, done at 141
        assert_eq!(u.next_event(), Some(141));
        u.tick(140);
        assert!(u.captured_timed().is_empty());
        // Sparse tick far in the future: both bytes complete, back to back.
        u.tick(1000);
        assert_eq!(u.captured_timed(), &[(141, b'A'), (181, b'B')]);
        assert_eq!(u.next_event(), None);
        assert_ne!(st(&mut u) & status::TX_IDLE, 0);
    }

    #[test]
    fn fifo_full_and_overrun() {
        let mut u = Uart::new(1).with_capture();
        for i in 0..FIFO_DEPTH as u32 {
            u.write(reg::DATA, Word, i).expect("w");
        }
        assert_ne!(st(&mut u) & status::TX_FULL, 0);
        u.write(reg::DATA, Word, 0xEE).expect("w");
        assert_ne!(st(&mut u) & status::TX_OVERRUN, 0);
        u.write(reg::STATUS, Word, status::TX_OVERRUN).expect("w1c");
        assert_eq!(st(&mut u) & status::TX_OVERRUN, 0);
        u.tick(0);
        u.tick(1_000_000);
        assert_eq!(
            u.captured().collect::<Vec<_>>(),
            (0..16).collect::<Vec<u8>>()
        );
    }

    #[test]
    fn rx_and_irq() {
        let mut u = Uart::new(7);
        assert_eq!(u.tick(0), None);
        u.write(reg::CTRL, Word, ctrl::TXEN | ctrl::RXEN | ctrl::RXIE)
            .expect("w");
        assert!(u.receive(b'x'));
        assert_eq!(u.tick(1), Some(7));
        assert_ne!(st(&mut u) & status::RX_AVAIL, 0);
        assert_eq!(u.read(reg::DATA, Word), Ok(u32::from(b'x')));
        assert_eq!(u.read(reg::DATA, Word), Ok(0x8000_0000));
        assert_eq!(u.tick(2), None);
        // TX-idle interrupt.
        u.write(reg::CTRL, Byte, ctrl::TXEN | ctrl::TXIE)
            .expect("w");
        assert_eq!(u.tick(3), Some(7));
        assert!(!u.receive(b'y'), "RX disabled");
        assert_ne!(st(&mut u) & status::RX_OVERRUN, 0);
    }

    #[test]
    fn scheduled_rx_arrives_on_time() {
        let mut u = Uart::new(3);
        u.write(reg::CTRL, Word, ctrl::TXEN | ctrl::RXEN | ctrl::RXIE)
            .expect("w");
        u.schedule_rx(500, b"ok");
        assert_eq!(u.next_event(), Some(500));
        assert_eq!(u.tick(499), None);
        assert_eq!(u.tick(500), Some(3));
        assert_eq!(
            u.next_event(),
            Some(660),
            "second byte one frame (160 cycles) later"
        );
        assert_eq!(u.read(reg::DATA, Word), Ok(u32::from(b'o')));
        assert_eq!(u.tick(660), Some(3));
        assert_eq!(u.read(reg::DATA, Word), Ok(u32::from(b'k')));
        assert_eq!(u.next_event(), None);
    }

    #[test]
    fn unknown_register_faults() {
        let mut u = Uart::new(0);
        assert_eq!(u.read(0x10, Word), Err(BusFault::UnmappedAddress(0x10)));
        assert_eq!(
            u.write(0x100, Word, 0),
            Err(BusFault::UnmappedAddress(0x100))
        );
    }

    #[test]
    fn reset_restores_defaults() {
        let mut u = Uart::new(0);
        u.write(reg::BAUDDIV, HalfWord, 99).expect("w");
        u.write(reg::DATA, Byte, 1).expect("w");
        u.reset();
        assert_eq!(u.read(reg::BAUDDIV, Word), Ok(RESET_BAUDDIV));
        assert_ne!(st(&mut u) & status::TX_IDLE, 0);
    }
}
