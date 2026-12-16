//! Recorded peripheral input: sensor readings, GPIO levels and UART bytes
//! stamped with virtual cycles, and the device that plays them back.
//!
//! An [`InputTrace`] is a list of `(cycle, Stimulus)` events. It has a plain
//! text form, one event per line:
//!
//! ```text
//! # embsim input trace v1
//! 1000 accel -120 45 981    # x y z in mg
//! 2000 temp 21500           # millidegrees Celsius
//! 3000 gpio 1 1             # pin level
//! 4000 uart0 48656c6c6f     # bytes, hex
//! ```
//!
//! Traces come from files written by hand or by `embsim run
//! --record-inputs`, from CSV logs of a real sensor ([`InputTrace::from_csv`]),
//! or from a live stream captured during a run. An [`InputPlayer`] mapped on
//! the bus applies each event at its cycle. Its schedule is part of the
//! machine state, so snapshots, rewind and GDB reverse execution see the same
//! inputs at the same cycles every time.

use crate::gpio::Gpio;
use crate::i2c::I2c;
use crate::spi::Spi;
use crate::uart::Uart;
use embsim_core::{AccessWidth, BusDevice, BusFault, BusMaster, SystemBus};
use std::any::Any;
use std::fmt;

/// One input to the board.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Stimulus {
    /// SPI accelerometer reading, mg.
    Accel {
        /// X axis.
        x: i16,
        /// Y axis.
        y: i16,
        /// Z axis.
        z: i16,
    },
    /// I2C temperature sensor reading, millidegrees Celsius.
    Temp {
        /// Temperature.
        millicelsius: i32,
    },
    /// External level of a GPIO input pin.
    Gpio {
        /// Pin 0..=31.
        pin: u8,
        /// Level.
        level: bool,
    },
    /// Bytes arriving on UART0 RX (one frame time apart).
    Uart0(Vec<u8>),
}

impl fmt::Display for Stimulus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Stimulus::Accel { x, y, z } => write!(f, "accel {x} {y} {z}"),
            Stimulus::Temp { millicelsius } => write!(f, "temp {millicelsius}"),
            Stimulus::Gpio { pin, level } => write!(f, "gpio {pin} {}", u8::from(*level)),
            Stimulus::Uart0(bytes) => {
                f.write_str("uart0 ")?;
                bytes.iter().try_for_each(|b| write!(f, "{b:02x}"))
            }
        }
    }
}

/// A parse error, with its 1-based line number.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
#[error("line {line}: {reason}")]
pub struct TraceError {
    /// 1-based line.
    pub line: usize,
    /// What is wrong.
    pub reason: String,
}

impl Stimulus {
    /// Parse the part of a trace line after the cycle, e.g. `accel 1 2 3`.
    pub fn parse(s: &str) -> Result<Self, String> {
        let mut it = s.split_whitespace();
        let kind = it.next().ok_or("missing source")?;
        let args: Vec<&str> = it.collect();
        let num = |i: usize| -> Result<i64, String> {
            args.get(i)
                .ok_or_else(|| format!("`{kind}` needs more values"))?
                .parse::<i64>()
                .map_err(|_| format!("bad number {:?}", args[i]))
        };
        let want = |n: usize| {
            if args.len() == n {
                Ok(())
            } else {
                Err(format!("`{kind}` takes {n} value(s), got {}", args.len()))
            }
        };
        let i16v = |i: usize| -> Result<i16, String> {
            i16::try_from(num(i)?).map_err(|_| format!("{} out of range for mg", args[i]))
        };
        Ok(match kind {
            "accel" => {
                want(3)?;
                Stimulus::Accel {
                    x: i16v(0)?,
                    y: i16v(1)?,
                    z: i16v(2)?,
                }
            }
            "temp" => {
                want(1)?;
                Stimulus::Temp {
                    millicelsius: i32::try_from(num(0)?).map_err(|_| "temp out of range")?,
                }
            }
            "gpio" => {
                want(2)?;
                let pin = u8::try_from(num(0)?)
                    .ok()
                    .filter(|p| *p < 32)
                    .ok_or("pin must be 0..=31")?;
                let level = match args[1] {
                    "0" | "low" => false,
                    "1" | "high" => true,
                    other => return Err(format!("bad level {other:?}")),
                };
                Stimulus::Gpio { pin, level }
            }
            "uart0" => {
                want(1)?;
                Stimulus::Uart0(parse_hex(args[0]).ok_or("bad hex bytes")?)
            }
            other => return Err(format!("unknown source `{other}`")),
        })
    }

    /// Apply to the board now.
    pub fn apply(&self, bus: &mut SystemBus, now: u64) {
        match self {
            Stimulus::Accel { x, y, z } => {
                if let Some(spi) = bus.device_mut::<Spi>() {
                    spi.accelerometer().set(*x, *y, *z);
                }
            }
            Stimulus::Temp { millicelsius } => {
                if let Some(i2c) = bus.device_mut::<I2c>() {
                    i2c.temp_sensor().set_millicelsius(*millicelsius);
                }
            }
            Stimulus::Gpio { pin, level } => {
                if let Some(g) = bus.device_mut::<Gpio>() {
                    g.schedule_input(now, *pin, *level);
                }
            }
            Stimulus::Uart0(bytes) => {
                if let Some(u) = bus.device_mut::<Uart>() {
                    u.schedule_rx(now, bytes);
                }
            }
        }
    }
}

fn parse_hex(s: &str) -> Option<Vec<u8>> {
    if s.len() % 2 != 0 {
        return None;
    }
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(s.get(i..i + 2)?, 16).ok())
        .collect()
}

/// Timestamped inputs, sorted by cycle (stable: equal cycles keep their
/// order).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct InputTrace {
    events: Vec<(u64, Stimulus)>,
}

impl InputTrace {
    /// An empty trace.
    pub fn new() -> Self {
        Self::default()
    }

    /// Events, in cycle order.
    pub fn events(&self) -> &[(u64, Stimulus)] {
        &self.events
    }

    /// Number of events.
    pub fn len(&self) -> usize {
        self.events.len()
    }

    /// Whether there are no events.
    pub fn is_empty(&self) -> bool {
        self.events.is_empty()
    }

    /// Add an event (kept sorted; after any existing event at the same cycle).
    pub fn push(&mut self, at: u64, s: Stimulus) {
        let pos = self.events.partition_point(|(c, _)| *c <= at);
        self.events.insert(pos, (at, s));
    }

    /// Merge another trace into this one.
    pub fn extend(&mut self, other: InputTrace) {
        for (c, s) in other.events {
            self.push(c, s);
        }
    }

    /// Parse the text form (see the module docs).
    pub fn parse(text: &str) -> Result<Self, TraceError> {
        let mut t = Self::new();
        for (i, raw) in text.lines().enumerate() {
            let line = raw.split('#').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            let err = |reason: String| TraceError {
                line: i + 1,
                reason,
            };
            let (cycle, rest) = line
                .split_once(char::is_whitespace)
                .ok_or_else(|| err("expected `<cycle> <source> <values>`".into()))?;
            let cycle: u64 = cycle
                .replace('_', "")
                .parse()
                .map_err(|_| err(format!("bad cycle {cycle:?}")))?;
            t.push(cycle, Stimulus::parse(rest).map_err(err)?);
        }
        Ok(t)
    }

    /// The text form, with a header comment.
    pub fn to_text(&self) -> String {
        use fmt::Write as _;
        let mut s = String::from("# embsim input trace v1\n");
        for (c, e) in &self.events {
            let _ = writeln!(s, "{c} {e}");
        }
        s
    }

    /// Import a CSV log from a real sensor.
    ///
    /// `source` is `accel` (columns x, y, z in mg) or `temp` (one column in
    /// millidegrees Celsius). The first column is the timestamp and its
    /// header names the unit: `cycle`, `time_s`, `time_ms` or `time_us`;
    /// times are converted to cycles at `cpu_hz` and shifted by `offset`
    /// cycles. Values may be fractional; they are rounded. Lines starting
    /// with `#` and blank lines are ignored.
    pub fn from_csv(source: &str, csv: &str, cpu_hz: u64, offset: u64) -> Result<Self, TraceError> {
        let (cols, make): (usize, fn(&[i64]) -> Stimulus) = match source {
            "accel" => (3, |v| Stimulus::Accel {
                x: clamp16(v[0]),
                y: clamp16(v[1]),
                z: clamp16(v[2]),
            }),
            "temp" => (1, |v| Stimulus::Temp {
                millicelsius: v[0].clamp(i32::MIN.into(), i32::MAX.into()) as i32,
            }),
            other => {
                return Err(TraceError {
                    line: 0,
                    reason: format!("CSV import supports `accel` and `temp`, not `{other}`"),
                })
            }
        };
        let mut lines = csv
            .lines()
            .enumerate()
            .map(|(i, l)| (i + 1, l.trim()))
            .filter(|(_, l)| !l.is_empty() && !l.starts_with('#'));
        let (hline, header) = lines.next().ok_or(TraceError {
            line: 1,
            reason: "empty CSV".into(),
        })?;
        let unit = header
            .split(',')
            .next()
            .unwrap_or("")
            .trim()
            .to_ascii_lowercase();
        let per_unit: f64 = match unit.as_str() {
            "cycle" | "cycles" => 1.0,
            "time_s" | "t_s" | "seconds" => cpu_hz as f64,
            "time_ms" | "t_ms" => cpu_hz as f64 / 1e3,
            "time_us" | "t_us" => cpu_hz as f64 / 1e6,
            other => {
                return Err(TraceError {
                    line: hline,
                    reason: format!(
                        "first column must be cycle, time_s, time_ms or time_us (got {other:?})"
                    ),
                })
            }
        };
        let mut t = Self::new();
        for (line, l) in lines {
            let err = |reason: String| TraceError { line, reason };
            let fields: Vec<f64> = l
                .split(',')
                .map(|f| f.trim().parse::<f64>())
                .collect::<Result<_, _>>()
                .map_err(|_| err("non-numeric field".into()))?;
            if fields.len() != cols + 1 {
                return Err(err(format!(
                    "expected {} columns, got {}",
                    cols + 1,
                    fields.len()
                )));
            }
            if fields[0].is_nan() || fields[0] < 0.0 {
                return Err(err("negative or invalid timestamp".into()));
            }
            let cycle = offset + (fields[0] * per_unit).round() as u64;
            let vals: Vec<i64> = fields[1..].iter().map(|v| v.round() as i64).collect();
            t.push(cycle, make(&vals));
        }
        Ok(t)
    }
}

fn clamp16(v: i64) -> i16 {
    v.clamp(i16::MIN.into(), i16::MAX.into()) as i16
}

/// Default bus address of the [`InputPlayer`] on the reference board.
pub const PLAYER_BASE: u32 = crate::board::map::INPUT_BASE;

/// Bus device that applies an [`InputTrace`] at the recorded cycles.
///
/// It has one read-only register at offset 0: the number of events applied
/// so far. Its schedule is absolute in virtual time and survives resets.
#[derive(Clone, Default)]
pub struct InputPlayer {
    trace: InputTrace,
    next: usize,
}

impl InputPlayer {
    /// A player for `trace`.
    pub fn new(trace: InputTrace) -> Self {
        Self { trace, next: 0 }
    }

    /// Map a player for `trace` at [`PLAYER_BASE`] on a reference-board
    /// machine. Do this before taking snapshots.
    pub fn install(
        machine: &mut embsim_core::Machine,
        trace: InputTrace,
    ) -> Result<(), embsim_core::bus::MapError> {
        machine
            .bus
            .map(PLAYER_BASE, 0x1000, Box::new(Self::new(trace)))
    }

    /// The whole trace (applied and pending events).
    pub fn trace(&self) -> &InputTrace {
        &self.trace
    }

    /// Events applied so far.
    pub fn applied(&self) -> usize {
        self.next
    }

    /// Add an event while running (e.g. from a live sensor stream). Events
    /// at or before the current cycle are applied at the next bus advance.
    pub fn push(&mut self, at: u64, s: Stimulus) {
        // Never insert before what has already been applied.
        let pos = self
            .trace
            .events
            .partition_point(|(c, _)| *c <= at)
            .max(self.next);
        self.trace.events.insert(pos, (at, s));
    }

    /// Replace the pending (not yet applied) events.
    pub fn replace_pending(&mut self, pending: InputTrace) {
        self.trace.events.truncate(self.next);
        for (c, s) in pending.events {
            self.push(c, s);
        }
    }
}

impl BusDevice for InputPlayer {
    fn read(&mut self, offset: u32, width: AccessWidth) -> Result<u32, BusFault> {
        match offset & !3 {
            0 => Ok(crate::regs::extract(self.next as u32, offset, width)),
            _ => Err(BusFault::UnmappedAddress(offset)),
        }
    }

    fn write(&mut self, offset: u32, _width: AccessWidth, _value: u32) -> Result<(), BusFault> {
        Err(BusFault::WriteProtected(offset))
    }

    fn tick(&mut self, _current_cycle: u64) -> Option<u32> {
        None
    }

    fn next_event(&self) -> Option<u64> {
        self.trace.events.get(self.next).map(|(c, _)| *c)
    }

    fn name(&self) -> &'static str {
        "input-player"
    }

    fn reset(&mut self) {}

    whole_state!();

    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        Some(self)
    }

    fn as_bus_master(&mut self) -> Option<&mut dyn BusMaster> {
        Some(self)
    }
}

impl BusMaster for InputPlayer {
    fn service(&mut self, now: u64, bus: &mut SystemBus) {
        while let Some((at, s)) = self.trace.events.get(self.next) {
            if *at > now {
                break;
            }
            s.apply(bus, now);
            self.next += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn text_round_trip() {
        let text = "# hi\n\
                    10 accel -1 2 -3\n\
                    5 temp 21500  # comment\n\
                    5 gpio 3 high\n\
                    20 uart0 00ff41\n";
        let t = InputTrace::parse(text).expect("parse");
        assert_eq!(
            t.events(),
            &[
                (
                    5,
                    Stimulus::Temp {
                        millicelsius: 21500
                    }
                ),
                (
                    5,
                    Stimulus::Gpio {
                        pin: 3,
                        level: true
                    }
                ),
                (10, Stimulus::Accel { x: -1, y: 2, z: -3 }),
                (20, Stimulus::Uart0(vec![0, 0xff, 0x41])),
            ]
        );
        assert_eq!(InputTrace::parse(&t.to_text()).expect("reparse"), t);
    }

    #[test]
    fn parse_errors_name_the_line() {
        let e = InputTrace::parse("1 accel 1 2\n").expect_err("must fail");
        assert_eq!(e.line, 1);
        let e = InputTrace::parse("\n\nx temp 1\n").expect_err("must fail");
        assert_eq!(e.line, 3);
        let e = InputTrace::parse("1 gpio 40 1\n").expect_err("must fail");
        assert!(e.reason.contains("pin"), "{e}");
        assert!(InputTrace::parse("1 accel 1 2 99999\n").is_err());
        assert!(InputTrace::parse("1 uart0 abc\n").is_err());
        assert!(InputTrace::parse("1 sonar 3\n").is_err());
    }

    #[test]
    fn csv_import_converts_time_to_cycles() {
        let csv = "time_ms,x,y,z\n0,0,0,1000\n1.5,12.4,-7.6,998\n";
        let t = InputTrace::from_csv("accel", csv, 1_000_000, 100).expect("csv");
        assert_eq!(
            t.events(),
            &[
                (
                    100,
                    Stimulus::Accel {
                        x: 0,
                        y: 0,
                        z: 1000
                    }
                ),
                (
                    1600,
                    Stimulus::Accel {
                        x: 12,
                        y: -8,
                        z: 998
                    }
                ),
            ]
        );
        let t = InputTrace::from_csv("temp", "cycle,mC\n7,-2500\n", 1, 0).expect("csv");
        assert_eq!(
            t.events(),
            &[(
                7,
                Stimulus::Temp {
                    millicelsius: -2500
                }
            )]
        );
        assert!(InputTrace::from_csv("accel", "when,x,y,z\n", 1, 0).is_err());
        assert!(InputTrace::from_csv("accel", "cycle,x,y,z\n1,2,3\n", 1, 0).is_err());
    }
}
