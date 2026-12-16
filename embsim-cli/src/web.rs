//! `embsim run --web`: the browser front end from [`embsim_debug::web`],
//! wired to a board.

use crate::profile::Symbols;
use embsim_core::{Machine, SnapshotRing};
use embsim_debug::web::{UartLog, WebSession};
use embsim_debug::Debugger;
use embsim_peripherals::UartBackend;
use std::io::Write;

/// Snapshots kept for the timeline: at the default 50,000-cycle interval
/// this is 20 M cycles (2 s at 10 MHz) of rewindable history.
pub const SNAPSHOTS: usize = 400;

/// UART0 backend that appends to a [`UartLog`] (and optionally echoes to
/// stdout). After a rewind the firmware transmits the same bytes again;
/// only bytes past the newest one logged are kept, so each appears once.
pub struct UartRecorder {
    log: UartLog,
    echo: bool,
}

impl UartRecorder {
    /// A recorder and the log it fills.
    pub fn new(echo: bool) -> (Self, UartLog) {
        let log = UartLog::default();
        (
            Self {
                log: log.clone(),
                echo,
            },
            log,
        )
    }
}

impl UartBackend for UartRecorder {
    fn transmit(&mut self, byte: u8, cycle: u64) {
        let Ok(mut log) = self.log.lock() else {
            return;
        };
        if log.last().is_some_and(|(c, _)| *c >= cycle) {
            return;
        }
        log.push((cycle, byte));
        if self.echo {
            let mut out = std::io::stdout().lock();
            let _ = out.write_all(&[byte]);
            if byte == b'\n' {
                let _ = out.flush();
            }
        }
    }
}

/// A session for `machine` (built with a [`UartRecorder`] filling `uart`),
/// naming code with the ELF's symbols.
pub fn session(machine: Machine, image: &[u8], title: String, uart: UartLog) -> WebSession {
    let symbols = Symbols::from_elf(image)
        .map(|s| {
            s.functions()
                .iter()
                .map(|f| (f.start, f.end, f.name.clone()))
                .collect()
        })
        .unwrap_or_default();
    let dbg = Debugger::new(machine, SnapshotRing::DEFAULT_INTERVAL, SNAPSHOTS);
    WebSession::new(dbg, title, symbols, Some(uart))
}
