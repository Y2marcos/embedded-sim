//! Bridging UART0 to a Unix domain socket, for multi-board (mesh) setups.
//!
//! Transmitted bytes are written to the socket as they finish shifting out.
//! Received bytes are delivered to UART0 at the current virtual cycle, at
//! the UART's baud rate: between run slices, or, when the firmware is
//! asleep with nothing else left that could wake it, as soon as the peer
//! sends something (the simulator blocks on the socket instead of halting).
//!
//! Host I/O timing is not deterministic, so neither is a linked run as a
//! whole. Each board can record what it received and when (`--uart-log`),
//! and that log replays the board's run bit for bit without the peer
//! (`--uart-replay`).

use crate::runner::RunReport;
use embsim_core::{Machine, RunExit};
use embsim_peripherals::{Uart, UartBackend};
use std::io::{self, BufRead, Read, Write};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::Path;
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, TryRecvError};
use std::thread;
use std::time::Duration;

/// Default number of virtual cycles between socket polls.
pub const DEFAULT_SLICE: u64 = 20_000;

/// [`UartBackend`] that writes transmitted bytes to a socket.
pub struct SocketTx(UnixStream);

impl UartBackend for SocketTx {
    fn transmit(&mut self, byte: u8, _cycle: u64) {
        // A vanished peer must not stop the simulation.
        let _ = self.0.write_all(&[byte]);
    }
}

/// The receive half of a UART socket link.
pub struct UartLink {
    rx: Receiver<Vec<u8>>,
    log: Option<Box<dyn Write + Send>>,
    closed: bool,
    /// End of the last delivered byte: chunks never overlap on the wire.
    tail: u64,
    /// Delivered chunks, kept when recording (see [`UartLink::record`]).
    delivered: Option<Vec<(u64, Vec<u8>)>>,
}

/// Connect to a socket that another `embsim` is listening on, retrying for
/// up to `wait` while it does not exist yet.
pub fn connect(path: &Path, wait: Duration) -> io::Result<UnixStream> {
    let step = Duration::from_millis(50);
    let mut waited = Duration::ZERO;
    loop {
        match UnixStream::connect(path) {
            Ok(s) => return Ok(s),
            Err(e) if waited < wait => {
                let _ = e;
                thread::sleep(step);
                waited += step;
            }
            Err(e) => return Err(e),
        }
    }
}

/// Create the socket at `path` (replacing a stale one) and wait for one peer.
pub fn listen(path: &Path) -> io::Result<UnixStream> {
    if path.exists() {
        std::fs::remove_file(path)?;
    }
    let listener = UnixListener::bind(path)?;
    let (stream, _) = listener.accept()?;
    Ok(stream)
}

impl UartLink {
    /// Split `stream` into the UART backend (TX) and the link (RX). A reader
    /// thread forwards received chunks; `log`, when given, records each
    /// delivered chunk as `cycle hex-bytes` lines (see [`replay_log`]).
    pub fn new(
        stream: UnixStream,
        log: Option<Box<dyn Write + Send>>,
    ) -> io::Result<(Box<dyn UartBackend>, Self)> {
        let tx = SocketTx(stream.try_clone()?);
        let (send, rx) = mpsc::channel();
        let mut reader = stream;
        thread::spawn(move || {
            let mut buf = [0u8; 512];
            loop {
                match reader.read(&mut buf) {
                    Ok(0) | Err(_) => break,
                    Ok(n) => {
                        if send.send(buf[..n].to_vec()).is_err() {
                            break;
                        }
                    }
                }
            }
        });
        Ok((
            Box::new(tx),
            Self {
                rx,
                log,
                closed: false,
                tail: 0,
                delivered: None,
            },
        ))
    }

    /// Keep every delivered chunk and its cycle (for `--record-inputs`).
    pub fn record(&mut self) {
        self.delivered.get_or_insert_with(Vec::new);
    }

    /// Chunks delivered so far, if recording.
    pub fn delivered(&self) -> &[(u64, Vec<u8>)] {
        self.delivered.as_deref().unwrap_or(&[])
    }

    /// Whether the peer has closed its end.
    pub fn is_closed(&self) -> bool {
        self.closed
    }

    fn deliver(&mut self, m: &mut Machine, bytes: &[u8]) -> io::Result<()> {
        let at = m.cycles().max(self.tail);
        if let Some(u) = m.bus.device_mut::<Uart>() {
            u.schedule_rx(at, bytes);
            self.tail = at + u.frame_cycles() * bytes.len() as u64;
        }
        if let Some(d) = &mut self.delivered {
            d.push((at, bytes.to_vec()));
        }
        if let Some(log) = &mut self.log {
            writeln!(log, "{at} {}", hex(bytes))?;
            log.flush()?;
        }
        Ok(())
    }

    /// Deliver everything received so far, without blocking.
    fn poll(&mut self, m: &mut Machine) -> io::Result<bool> {
        let mut got = false;
        loop {
            match self.rx.try_recv() {
                Ok(bytes) => {
                    self.deliver(m, &bytes)?;
                    got = true;
                }
                Err(TryRecvError::Empty) => return Ok(got),
                Err(TryRecvError::Disconnected) => {
                    self.closed = true;
                    return Ok(got);
                }
            }
        }
    }

    /// Block until the peer sends something or closes (or `timeout`).
    fn wait(&mut self, m: &mut Machine, timeout: Duration) -> io::Result<bool> {
        match self.rx.recv_timeout(timeout) {
            Ok(bytes) => {
                self.deliver(m, &bytes)?;
                self.poll(m)?;
                Ok(true)
            }
            Err(RecvTimeoutError::Timeout) => Ok(false),
            Err(RecvTimeoutError::Disconnected) => {
                self.closed = true;
                Ok(false)
            }
        }
    }
}

/// Whether UART0 could still wake the hart: RX enabled and its interrupt
/// reachable through `mie.MEIE`.
fn could_receive(m: &Machine) -> bool {
    m.cpu.csrs.mie & embsim_core::csr::MIP_MEIP != 0
}

/// Run `m` linked to a peer through `link`, in slices of `slice` cycles.
/// Stops at `max_cycles`, on lockup, or when the firmware halts and either
/// cannot be woken by UART0 any more or the peer has gone away (or stayed
/// silent for `idle_timeout`).
pub fn run_linked(
    m: &mut Machine,
    link: &mut UartLink,
    max_cycles: u64,
    slice: u64,
    idle_timeout: Duration,
) -> io::Result<RunReport> {
    let exit = loop {
        link.poll(m)?;
        let end = m.cycles().saturating_add(slice.max(1)).min(max_cycles);
        match m.run(end) {
            RunExit::CycleLimit if m.cycles() >= max_cycles => break RunExit::CycleLimit,
            RunExit::CycleLimit => {}
            exit @ RunExit::Lockup { .. } => break exit,
            exit @ RunExit::WfiHalt { .. } => {
                // Asleep for good unless the peer sends something.
                if link.poll(m)? {
                    continue;
                }
                if link.is_closed() || !could_receive(m) || !link.wait(m, idle_timeout)? {
                    break exit;
                }
            }
        }
    };
    Ok(RunReport {
        exit,
        cycles: m.cycles(),
        instret: m.stats().retired,
    })
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

/// Errors in a `--uart-replay` log.
#[derive(Debug, thiserror::Error)]
pub enum ReplayError {
    /// Reading the log failed.
    #[error("reading UART log: {0}")]
    Io(#[from] io::Error),
    /// A line is not `cycle hex-bytes`.
    #[error("UART log line {line}: expected `<cycle> <hex bytes>`")]
    Syntax {
        /// 1-based line number.
        line: usize,
    },
}

/// Schedule every chunk of a log written by [`UartLink`] onto UART0, so a
/// linked run can be reproduced without its peer.
pub fn replay_log(m: &mut Machine, log: impl BufRead) -> Result<usize, ReplayError> {
    let mut chunks = 0;
    for (i, line) in log.lines().enumerate() {
        let line = line?;
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let bad = || ReplayError::Syntax { line: i + 1 };
        let (cycle, data) = line.split_once(' ').ok_or_else(bad)?;
        let cycle: u64 = cycle.parse().map_err(|_| bad())?;
        if data.len() % 2 != 0 {
            return Err(bad());
        }
        let bytes = (0..data.len())
            .step_by(2)
            .map(|k| u8::from_str_radix(data.get(k..k + 2).unwrap_or("x"), 16))
            .collect::<Result<Vec<u8>, _>>()
            .map_err(|_| bad())?;
        if let Some(u) = m.bus.device_mut::<Uart>() {
            u.schedule_rx(cycle, &bytes);
        }
        chunks += 1;
    }
    Ok(chunks)
}
