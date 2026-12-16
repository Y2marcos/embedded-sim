//! Live peripheral input: a stream of sensor readings (from a real sensor
//! bridge, a script or a pipe) fed to the board while it runs, and recorded
//! so the run can be replayed bit for bit with `--inputs`.
//!
//! Each line of the stream is either `<source> <values>` (applied at the
//! virtual cycle the line arrives) or `<cycle> <source> <values>` (applied at
//! that cycle, or now if it has passed). Sources and values are those of an
//! input trace (see [`embsim_peripherals::stimulus`]).
//!
//! Arrival times depend on the host, so a live run is not deterministic by
//! itself. What the board received, and when, is kept in the
//! [`InputPlayer`]'s trace; written out with `--record-inputs`, it replays
//! the run exactly.

use crate::runner::RunReport;
use embsim_core::{Machine, RunExit};
use embsim_peripherals::{InputPlayer, Stimulus};
use std::io::{self, BufRead};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, TryRecvError};
use std::thread;
use std::time::{Duration, Instant};

/// One parsed stream line.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LiveEvent {
    /// Requested cycle, if the line had one.
    pub at: Option<u64>,
    /// The input.
    pub stimulus: Stimulus,
}

/// Parse one stream line. `None` for blank lines and comments.
pub fn parse_line(line: &str) -> Option<Result<LiveEvent, String>> {
    let line = line.split('#').next().unwrap_or("").trim();
    if line.is_empty() {
        return None;
    }
    let first = line.split_whitespace().next().unwrap_or("");
    let (at, rest) = match first.replace('_', "").parse::<u64>() {
        Ok(c) => (Some(c), line[first.len()..].trim_start()),
        Err(_) => (None, line),
    };
    Some(Stimulus::parse(rest).map(|stimulus| LiveEvent { at, stimulus }))
}

/// Receiving end of a live input stream.
pub struct LiveInputs {
    rx: Receiver<Result<LiveEvent, String>>,
    closed: bool,
    received: usize,
}

impl LiveInputs {
    /// Read lines from `src` on a background thread.
    pub fn spawn(src: impl BufRead + Send + 'static) -> Self {
        let (tx, rx) = mpsc::channel();
        thread::spawn(move || {
            for line in src.lines() {
                let Ok(line) = line else { break };
                if let Some(ev) = parse_line(&line) {
                    if tx.send(ev).is_err() {
                        break;
                    }
                }
            }
        });
        Self::from_channel(rx)
    }

    /// Use an existing channel (tests, embedding).
    pub fn from_channel(rx: Receiver<Result<LiveEvent, String>>) -> Self {
        Self {
            rx,
            closed: false,
            received: 0,
        }
    }

    /// Whether the stream has ended.
    pub fn is_closed(&self) -> bool {
        self.closed
    }

    /// Events received so far.
    pub fn received(&self) -> usize {
        self.received
    }

    fn deliver(&mut self, m: &mut Machine, ev: Result<LiveEvent, String>) -> io::Result<()> {
        let ev = ev.map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
        let now = m.cycles();
        let at = ev.at.map_or(now, |c| c.max(now));
        let player = m
            .bus
            .device_mut::<InputPlayer>()
            .ok_or_else(|| io::Error::other("no input player installed"))?;
        player.push(at, ev.stimulus);
        self.received += 1;
        Ok(())
    }

    /// Deliver everything received so far, without blocking.
    pub fn poll(&mut self, m: &mut Machine) -> io::Result<bool> {
        let mut got = false;
        loop {
            match self.rx.try_recv() {
                Ok(ev) => {
                    self.deliver(m, ev)?;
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

    fn wait(&mut self, m: &mut Machine, timeout: Duration) -> io::Result<bool> {
        match self.rx.recv_timeout(timeout) {
            Ok(ev) => {
                self.deliver(m, ev)?;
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

/// Options for [`run_live`].
#[derive(Debug, Clone, Copy)]
pub struct LiveOptions {
    /// Stop at this cycle.
    pub max_cycles: u64,
    /// Cycles between polls of the stream.
    pub slice: u64,
    /// Keep virtual time from running ahead of wall-clock time at this
    /// clock rate (so readings land where a real board would see them).
    /// `None` runs as fast as possible.
    pub pace_hz: Option<u64>,
    /// When the firmware halts, wait this long for more input.
    pub idle_timeout: Duration,
}

/// Run `m` while feeding it the live stream. Requires an [`InputPlayer`]
/// on the bus. Stops at `max_cycles`, on lockup, or when the firmware halts
/// and the stream has ended (or stayed silent for `idle_timeout`).
pub fn run_live(m: &mut Machine, live: &mut LiveInputs, o: LiveOptions) -> io::Result<RunReport> {
    let started = Instant::now();
    let start_cycle = m.cycles();
    let exit = loop {
        live.poll(m)?;
        let end = m.cycles().saturating_add(o.slice.max(1)).min(o.max_cycles);
        let exit = m.run(end);
        if let Some(hz) = o.pace_hz.filter(|h| *h > 0) {
            let virt = Duration::from_secs_f64((m.cycles() - start_cycle) as f64 / hz as f64);
            if let Some(ahead) = virt.checked_sub(started.elapsed()) {
                thread::sleep(ahead);
            }
        }
        match exit {
            RunExit::CycleLimit if m.cycles() >= o.max_cycles => break RunExit::CycleLimit,
            RunExit::CycleLimit => {}
            exit @ RunExit::Lockup { .. } => break exit,
            exit @ RunExit::WfiHalt { .. } => {
                if live.poll(m)? {
                    continue;
                }
                if live.is_closed() || !live.wait(m, o.idle_timeout)? {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stream_lines() {
        assert_eq!(parse_line("  # nothing"), None);
        assert_eq!(
            parse_line("accel 1 2 3"),
            Some(Ok(LiveEvent {
                at: None,
                stimulus: Stimulus::Accel { x: 1, y: 2, z: 3 }
            }))
        );
        assert_eq!(
            parse_line("5_000 temp -100"),
            Some(Ok(LiveEvent {
                at: Some(5000),
                stimulus: Stimulus::Temp { millicelsius: -100 }
            }))
        );
        assert!(matches!(parse_line("radar 9"), Some(Err(_))));
    }
}
