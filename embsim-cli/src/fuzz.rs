//! Coverage-guided fuzzing of firmware with peripheral inputs and injected
//! faults, restarting every run from a copy-on-write snapshot.
//!
//! A run ("case") is an [`InputTrace`] (accelerometer and temperature
//! readings, GPIO levels, UART0 bytes at chosen cycles) plus a
//! [`FaultScript`] (brownouts at a cycle or during the n-th flash program or
//! erase, and optionally memory bit flips). The fuzzer:
//!
//! 1. boots the firmware once to the start point (a cycle or a symbol) and
//!    takes a snapshot there;
//! 2. for every case restores that snapshot (only the pages that changed
//!    are copied back), schedules the case's inputs and faults, and runs for
//!    a fixed cycle budget while recording control-flow edges in an
//!    AFL-style hit-count map;
//! 3. keeps cases that reach new edges in a corpus and derives new cases
//!    from them by mutation;
//! 4. reports crashes: CPU lockup, an unexpected exception, a watchdog
//!    reset, or UART output containing a marker such as `PANIC`. Each
//!    distinct crash is minimised and saved as an input trace + fault
//!    script that reproduces it from power-on with `embsim run`.
//!
//! The random source is seeded and nothing depends on host time, so a
//! campaign with the same seed, firmware and options finds the same crashes
//! in the same order on any machine.

use embsim_core::{Exception, Machine, SnapshotRing, StepOutcome};
use embsim_peripherals::board::map::{FAULT_BASE, SRAM_BASE, SRAM_SIZE};
use embsim_peripherals::faults::{Fault, FaultInjector, FaultKind, FaultScript, Trigger};
use embsim_peripherals::flash::{BrownoutTrigger, Flash, FlashOpKind};
use embsim_peripherals::{InputPlayer, InputTrace, Stimulus, Uart};
use std::collections::BTreeMap;

/// Size of the edge-coverage map.
pub const MAP_SIZE: usize = 1 << 16;

/// Small, fast, seedable PRNG (SplitMix64).
#[derive(Debug, Clone)]
pub struct Rng(u64);

impl Rng {
    /// A generator for `seed`.
    pub fn new(seed: u64) -> Self {
        Self(seed)
    }
    /// Next 64 random bits.
    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    /// Uniform in `0..n` (`n > 0`).
    pub fn below(&mut self, n: u64) -> u64 {
        self.next_u64() % n.max(1)
    }
    /// True with probability `num / den`.
    pub fn chance(&mut self, num: u64, den: u64) -> bool {
        self.below(den) < num
    }
    fn pick<T: Copy>(&mut self, items: &[T]) -> T {
        items[self.below(items.len() as u64) as usize]
    }
}

/// Which inputs and faults the fuzzer may use.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mutators {
    /// Accelerometer readings.
    pub accel: bool,
    /// Temperature readings.
    pub temp: bool,
    /// GPIO input levels (pins 0..8).
    pub gpio: bool,
    /// UART0 bytes.
    pub uart: bool,
    /// Brownouts at a cycle.
    pub brownout: bool,
    /// Brownouts during a flash program or erase.
    pub flash_brownout: bool,
    /// Single-bit upsets in SRAM.
    pub bitflip: bool,
}

impl Default for Mutators {
    fn default() -> Self {
        Self {
            accel: true,
            temp: true,
            gpio: true,
            uart: true,
            brownout: true,
            flash_brownout: true,
            bitflip: false,
        }
    }
}

impl Mutators {
    /// Parse a comma-separated list, e.g. `accel,uart,flash-brownout`.
    pub fn parse(list: &str) -> Result<Self, String> {
        let mut m = Self {
            accel: false,
            temp: false,
            gpio: false,
            uart: false,
            brownout: false,
            flash_brownout: false,
            bitflip: false,
        };
        for w in list.split(',').map(str::trim).filter(|w| !w.is_empty()) {
            match w {
                "accel" => m.accel = true,
                "temp" => m.temp = true,
                "gpio" => m.gpio = true,
                "uart" => m.uart = true,
                "brownout" => m.brownout = true,
                "flash-brownout" => m.flash_brownout = true,
                "bitflip" => m.bitflip = true,
                "all" => {
                    m = Self {
                        bitflip: true,
                        ..Self::default()
                    }
                }
                other => return Err(format!("unknown mutator `{other}`")),
            }
        }
        Ok(m)
    }
}

/// Where each run starts.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Start {
    /// At this virtual cycle (0 = power-on).
    Cycle(u64),
    /// When the program counter first reaches this address.
    Pc(u32),
}

/// Fuzzer options.
#[derive(Debug, Clone)]
pub struct FuzzConfig {
    /// Cycles per run, counted from the start point.
    pub budget: u64,
    /// PRNG seed.
    pub seed: u64,
    /// Start point.
    pub start: Start,
    /// Allowed inputs and faults.
    pub mutators: Mutators,
    /// UART0 output that marks a crash (e.g. `PANIC`).
    pub crash_on: Vec<String>,
    /// Whether a watchdog reset is a crash.
    pub watchdog_is_crash: bool,
    /// Whether exceptions (other than `ecall`/`ebreak`) are crashes.
    pub traps_are_crashes: bool,
    /// Shrink each new crash to a minimal case.
    pub minimize: bool,
    /// Address range of the firmware's code. A crash at a pc outside it
    /// (a wild jump) is identified by the last pc inside it instead.
    pub text: Option<(u32, u32)>,
}

impl Default for FuzzConfig {
    fn default() -> Self {
        Self {
            budget: 500_000,
            seed: 1,
            start: Start::Cycle(0),
            mutators: Mutators::default(),
            crash_on: vec!["PANIC".into()],
            watchdog_is_crash: true,
            traps_are_crashes: true,
            minimize: true,
            text: None,
        }
    }
}

/// One fuzz case: inputs plus faults, at absolute cycles.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Case {
    /// Peripheral inputs.
    pub inputs: InputTrace,
    /// Faults.
    pub faults: Vec<Fault>,
}

impl Case {
    /// The faults as a script (for `--fault-script`).
    pub fn fault_script(&self) -> FaultScript {
        FaultScript {
            seed: None,
            faults: self.faults.clone(),
        }
    }

    /// Number of events and faults.
    pub fn size(&self) -> usize {
        self.inputs.len() + self.faults.len()
    }
}

/// How a run failed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CrashKind {
    /// Instruction fetch failed at the trap vector.
    Lockup {
        /// pc.
        pc: u32,
        /// Fetch exception.
        cause: Exception,
    },
    /// An exception was raised.
    Trap {
        /// Faulting pc.
        pc: u32,
        /// Exception.
        cause: Exception,
        /// When `pc` is outside the firmware's code: the last pc inside it
        /// (typically the jump that went astray).
        from: Option<u32>,
    },
    /// The watchdog reset the board.
    Watchdog,
    /// UART0 printed a crash marker.
    Output(String),
}

/// Short name of an exception (no operand), for crash signatures.
pub fn exception_name(e: Exception) -> &'static str {
    match e.cause() {
        0 => "instruction address misaligned",
        1 => "instruction access fault",
        2 => "illegal instruction",
        3 => "breakpoint",
        4 => "load address misaligned",
        5 => "load access fault",
        6 => "store address misaligned",
        7 => "store access fault",
        _ => "environment call",
    }
}

impl CrashKind {
    /// Deduplication key: the kind of failure and where in the code it
    /// happened, without data addresses (which vary with the input).
    pub fn signature(&self) -> String {
        match self {
            CrashKind::Lockup { pc, cause } => {
                format!("lockup at {pc:#010x} ({})", exception_name(*cause))
            }
            CrashKind::Trap {
                pc,
                cause,
                from: None,
            } => format!("{} at pc {pc:#010x}", exception_name(*cause)),
            CrashKind::Trap {
                cause,
                from: Some(f),
                ..
            } => format!("{} after a jump from {f:#010x}", exception_name(*cause)),
            CrashKind::Watchdog => "watchdog reset".into(),
            CrashKind::Output(m) => format!("output contains {m:?}"),
        }
    }
}

/// A distinct crash and the (minimised) case that reproduces it.
#[derive(Debug, Clone)]
pub struct Crash {
    /// What happened.
    pub kind: CrashKind,
    /// Reproducer.
    pub case: Case,
    /// Run number that first hit it (1-based).
    pub found_at_run: u64,
    /// Runs that hit it.
    pub hits: u64,
    /// Virtual cycle of the crash (from power-on).
    pub cycle: u64,
}

/// Result of one run.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RunResult {
    /// Crash, if any, and its cycle.
    pub crash: Option<(CrashKind, u64)>,
    /// New edges (or hit-count buckets) seen.
    pub new_coverage: usize,
}

/// Campaign counters.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct FuzzStats {
    /// Runs so far.
    pub runs: u64,
    /// Instructions executed in all runs.
    pub instructions: u64,
    /// Distinct edges seen.
    pub edges: usize,
    /// Corpus size.
    pub corpus: usize,
    /// Distinct crashes.
    pub crashes: usize,
}

fn bucket(n: u8) -> u8 {
    match n {
        0 => 0,
        1 => 1,
        2 => 2,
        3 => 4,
        4..=7 => 8,
        8..=15 => 16,
        16..=31 => 32,
        32..=127 => 64,
        _ => 128,
    }
}

/// The fuzzer.
pub struct Fuzzer {
    m: Machine,
    cfg: FuzzConfig,
    ring: SnapshotRing,
    start_steps: u64,
    start_cycle: u64,
    flash_ops: (u64, u64),
    rng: Rng,
    virgin: Vec<u8>,
    trace_map: Vec<u8>,
    corpus: Vec<Case>,
    crashes: BTreeMap<String, Crash>,
    stats: FuzzStats,
}

/// Errors setting up the fuzzer.
#[derive(Debug, thiserror::Error)]
pub enum FuzzError {
    /// Mapping the player or injector failed.
    #[error("{0}")]
    Map(#[from] embsim_core::bus::MapError),
    /// Installing a fault script failed.
    #[error("{0}")]
    Install(String),
    /// The start point was not reached.
    #[error("start point not reached within {0} cycles")]
    StartNotReached(u64),
}

impl Fuzzer {
    /// Prepare a fuzzer for `machine` (reference board, firmware loaded,
    /// capturing UART output): map an input player and a fault injector,
    /// run to the start point and snapshot it, then run once without
    /// inputs to learn the baseline coverage.
    pub fn new(mut machine: Machine, cfg: FuzzConfig) -> Result<Self, FuzzError> {
        if machine.bus.device_mut::<InputPlayer>().is_none() {
            InputPlayer::install(&mut machine, InputTrace::new())?;
        }
        if machine.bus.device_mut::<FaultInjector>().is_none() {
            machine
                .bus
                .map(FAULT_BASE, 0x1000, Box::new(FaultInjector::new(Vec::new())))?;
        }
        match cfg.start {
            Start::Cycle(c) => {
                let _ = machine.run(c);
                if machine.cycles() < c {
                    return Err(FuzzError::StartNotReached(c));
                }
            }
            Start::Pc(pc) => {
                let limit = cfg.budget.saturating_mul(100).max(10_000_000);
                while machine.cpu.pc != pc {
                    if machine.cycles() >= limit
                        || matches!(
                            machine.step_until(limit),
                            StepOutcome::Halted | StepOutcome::Lockup(_)
                        )
                    {
                        return Err(FuzzError::StartNotReached(limit));
                    }
                }
            }
        }
        let mut ring = SnapshotRing::new(u64::MAX / 4, 1);
        ring.take(&mut machine);
        let start_steps = machine.steps();
        let start_cycle = machine.cycles();
        let mut f = Self {
            m: machine,
            rng: Rng::new(cfg.seed),
            cfg,
            ring,
            start_steps,
            start_cycle,
            flash_ops: (0, 0),
            virgin: vec![0; MAP_SIZE],
            trace_map: vec![0; MAP_SIZE],
            corpus: Vec::new(),
            crashes: BTreeMap::new(),
            stats: FuzzStats::default(),
        };
        let base = f.flash_counts();
        // Baseline run: learns the coverage of "no inputs" and how many
        // flash operations a run performs (to aim flash brownouts).
        let r = f.execute(&Case::default());
        let after = f.flash_counts();
        f.flash_ops = (after.0 - base.0, after.1 - base.1);
        f.stats.runs = 0;
        if let Some((kind, cycle)) = r.crash {
            f.record_crash(kind, Case::default(), cycle, 0);
        }
        f.corpus.push(Case::default());
        f.stats.corpus = 1;
        Ok(f)
    }

    /// The machine (positioned at the end of the last run).
    pub fn machine(&mut self) -> &mut Machine {
        &mut self.m
    }

    /// Counters.
    pub fn stats(&self) -> FuzzStats {
        self.stats
    }

    /// Distinct crashes, by signature.
    pub fn crashes(&self) -> impl Iterator<Item = &Crash> {
        self.crashes.values()
    }

    /// The corpus.
    pub fn corpus(&self) -> &[Case] {
        &self.corpus
    }

    /// Cycle of the start point.
    pub fn start_cycle(&self) -> u64 {
        self.start_cycle
    }

    /// Absolute cycle at which runs stop.
    pub fn end_cycle(&self) -> u64 {
        self.start_cycle + self.cfg.budget
    }

    fn flash_counts(&mut self) -> (u64, u64) {
        self.m
            .bus
            .device_mut::<Flash>()
            .map_or((0, 0), |f| (f.stats().programs, f.stats().erases))
    }

    /// Restore the start snapshot, schedule `case` and run it.
    pub fn execute(&mut self, case: &Case) -> RunResult {
        let _ = self.ring.seek(&mut self.m, self.start_steps);
        if let Some(p) = self.m.bus.device_mut::<InputPlayer>() {
            p.replace_pending(case.inputs.clone());
        }
        let timed: Vec<(u64, FaultKind)> = case
            .faults
            .iter()
            .filter_map(|f| match f.trigger {
                Trigger::AtCycle(c) => Some((c, f.kind)),
                Trigger::Flash(_) => None,
            })
            .collect();
        if let Some(inj) = self.m.bus.device_mut::<FaultInjector>() {
            inj.replace_pending(timed);
        }
        if let Some(flash) = self.m.bus.device_mut::<Flash>() {
            for f in &case.faults {
                if let Trigger::Flash(t) = f.trigger {
                    flash.arm_brownout(t);
                }
            }
        }
        self.trace_map.fill(0);
        let end = self.end_cycle();
        let retired = self.m.stats().retired;
        let crash = run_with_oracle(&mut self.m, end, &self.cfg, Some(&mut self.trace_map));
        self.stats.runs += 1;
        self.stats.instructions += self.m.stats().retired.saturating_sub(retired);
        let mut new_coverage = 0;
        for (v, &t) in self.virgin.iter_mut().zip(&self.trace_map) {
            let b = bucket(t);
            if b & !*v != 0 {
                if *v == 0 {
                    self.stats.edges += 1;
                }
                *v |= b;
                new_coverage += 1;
            }
        }
        RunResult {
            crash: crash.map(|k| (k, self.m.cycles())),
            new_coverage,
        }
    }

    fn record_crash(&mut self, kind: CrashKind, case: Case, cycle: u64, run: u64) -> bool {
        let sig = kind.signature();
        if let Some(c) = self.crashes.get_mut(&sig) {
            c.hits += 1;
            return false;
        }
        let (kind, case, cycle) = if self.cfg.minimize {
            let case = self.minimize(case, &sig);
            // The smaller case fails the same way, but details such as a
            // wild jump target may differ: keep its own result.
            let runs = self.stats.runs;
            let r = self.execute(&case);
            self.stats.runs = runs;
            match r.crash {
                Some((k, c)) => (k, case, c),
                None => (kind, case, cycle),
            }
        } else {
            (kind, case, cycle)
        };
        self.crashes.insert(
            sig,
            Crash {
                kind,
                case,
                found_at_run: run,
                hits: 1,
                cycle,
            },
        );
        self.stats.crashes = self.crashes.len();
        true
    }

    /// Remove events and faults one at a time while the crash signature
    /// stays the same.
    pub fn minimize(&mut self, mut case: Case, signature: &str) -> Case {
        let same = |f: &mut Self, c: &Case| {
            f.execute(c)
                .crash
                .is_some_and(|(k, _)| k.signature() == signature)
        };
        let runs = self.stats.runs;
        let mut i = 0;
        while i < case.faults.len() {
            let mut c = case.clone();
            c.faults.remove(i);
            if same(self, &c) {
                case = c;
            } else {
                i += 1;
            }
        }
        let mut i = 0;
        while i < case.inputs.len() {
            let mut c = case.clone();
            let mut t = InputTrace::new();
            for (k, (cy, s)) in case.inputs.events().iter().enumerate() {
                if k != i {
                    t.push(*cy, s.clone());
                }
            }
            c.inputs = t;
            if same(self, &c) {
                case = c;
            } else {
                i += 1;
            }
        }
        self.stats.runs = runs;
        case
    }

    /// Generate, run and triage one case. Returns the new crash, if this
    /// run found one not seen before.
    pub fn step(&mut self) -> Option<&Crash> {
        let case = if self.rng.chance(3, 4) && !self.corpus.is_empty() {
            let base = self.corpus[self.rng.below(self.corpus.len() as u64) as usize].clone();
            self.mutate(base)
        } else {
            let mut c = Case::default();
            let n = 1 + self.rng.below(4);
            for _ in 0..n {
                self.add_random(&mut c);
            }
            c
        };
        let r = self.execute(&case);
        let run = self.stats.runs;
        if let Some((kind, cycle)) = r.crash {
            let sig = kind.signature();
            if self.record_crash(kind, case, cycle, run) {
                return self.crashes.get(&sig);
            }
            return None;
        }
        if r.new_coverage > 0 {
            self.corpus.push(case);
            self.stats.corpus = self.corpus.len();
        }
        None
    }

    fn rand_cycle(&mut self) -> u64 {
        self.start_cycle + self.rng.below(self.cfg.budget.max(1))
    }

    fn rand_stimulus(&mut self) -> Option<Stimulus> {
        let m = self.cfg.mutators;
        let mut kinds = Vec::with_capacity(4);
        if m.accel {
            kinds.push(0);
        }
        if m.temp {
            kinds.push(1);
        }
        if m.gpio {
            kinds.push(2);
        }
        if m.uart {
            kinds.push(3);
        }
        if kinds.is_empty() {
            return None;
        }
        const AXIS: [i16; 14] = [
            0,
            1,
            -1,
            1000,
            -1000,
            2047,
            -2048,
            2048,
            2400,
            4096,
            16384,
            i16::MAX,
            i16::MIN,
            -4096,
        ];
        Some(match self.rng.pick(&kinds) {
            0 => {
                let mut v = || {
                    if self.rng.chance(1, 2) {
                        self.rng.pick(&AXIS)
                    } else {
                        self.rng.next_u64() as i16
                    }
                };
                Stimulus::Accel {
                    x: v(),
                    y: v(),
                    z: v(),
                }
            }
            1 => Stimulus::Temp {
                millicelsius: if self.rng.chance(1, 2) {
                    self.rng
                        .pick(&[-40_000, 0, 25_000, 85_000, 125_000, i32::MIN, i32::MAX])
                } else {
                    self.rng.next_u64() as i32 / 1000
                },
            },
            2 => Stimulus::Gpio {
                pin: self.rng.below(8) as u8,
                level: self.rng.chance(1, 2),
            },
            _ => {
                let n = 1 + self.rng.below(32) as usize;
                let mut b: Vec<u8> = (0..n).map(|_| self.rng.next_u64() as u8).collect();
                if self.rng.chance(1, 2) {
                    b[0] = self.rng.pick(&[0, 1, 8, 15, 16, 17, 20, 31, 32, 64, 255]);
                }
                Stimulus::Uart0(b)
            }
        })
    }

    fn rand_fault(&mut self) -> Option<Fault> {
        let m = self.cfg.mutators;
        let mut kinds = Vec::with_capacity(3);
        if m.brownout {
            kinds.push(0);
        }
        if m.flash_brownout {
            kinds.push(1);
        }
        if m.bitflip {
            kinds.push(2);
        }
        if kinds.is_empty() {
            return None;
        }
        Some(match self.rng.pick(&kinds) {
            0 => Fault {
                trigger: Trigger::AtCycle(self.rand_cycle()),
                kind: FaultKind::Brownout,
            },
            1 => {
                let erase = self.flash_ops.1 > 0 && self.rng.chance(1, 3);
                let (kind, n) = if erase {
                    (FlashOpKind::Erase, self.flash_ops.1)
                } else {
                    (FlashOpKind::Program, self.flash_ops.0)
                };
                Fault {
                    trigger: Trigger::Flash(BrownoutTrigger {
                        kind,
                        occurrence: 1 + self.rng.below(n.max(1) + 1),
                        progress: self.rng.below(1000) as f64 / 1000.0,
                    }),
                    kind: FaultKind::Brownout,
                }
            }
            _ => Fault {
                trigger: Trigger::AtCycle(self.rand_cycle()),
                kind: FaultKind::BitFlip {
                    address: SRAM_BASE + self.rng.below(u64::from(SRAM_SIZE)) as u32,
                    bit: self.rng.below(8) as u8,
                },
            },
        })
    }

    fn add_random(&mut self, c: &mut Case) {
        let fault_ok = {
            let m = self.cfg.mutators;
            m.brownout || m.flash_brownout || m.bitflip
        };
        if fault_ok && self.rng.chance(1, 4) {
            if let Some(f) = self.rand_fault() {
                c.faults.push(f);
            }
        } else if let Some(s) = self.rand_stimulus() {
            let at = self.rand_cycle();
            c.inputs.push(at, s);
        }
    }

    fn mutate(&mut self, mut c: Case) -> Case {
        let n = 1 + self.rng.below(4);
        for _ in 0..n {
            match self.rng.below(6) {
                // Add an event or fault.
                0 | 1 => self.add_random(&mut c),
                // Drop one.
                2 if c.size() > 0 => {
                    let i = self.rng.below(c.size() as u64) as usize;
                    if i < c.faults.len() {
                        c.faults.remove(i);
                    } else {
                        let k = i - c.faults.len();
                        let mut t = InputTrace::new();
                        for (j, (cy, s)) in c.inputs.events().iter().enumerate() {
                            if j != k {
                                t.push(*cy, s.clone());
                            }
                        }
                        c.inputs = t;
                    }
                }
                // Move an input in time.
                3 if !c.inputs.is_empty() => {
                    let k = self.rng.below(c.inputs.len() as u64) as usize;
                    let mut t = InputTrace::new();
                    for (j, (cy, s)) in c.inputs.events().iter().enumerate() {
                        let cy = if j == k { self.rand_cycle() } else { *cy };
                        t.push(cy, s.clone());
                    }
                    c.inputs = t;
                }
                // Replace an input's value.
                4 if !c.inputs.is_empty() => {
                    let k = self.rng.below(c.inputs.len() as u64) as usize;
                    let mut t = InputTrace::new();
                    for (j, (cy, s)) in c.inputs.events().iter().enumerate() {
                        let s = if j == k {
                            self.rand_stimulus().unwrap_or_else(|| s.clone())
                        } else {
                            s.clone()
                        };
                        t.push(*cy, s);
                    }
                    c.inputs = t;
                }
                // Splice with another corpus entry.
                _ if self.corpus.len() > 1 => {
                    let other =
                        self.corpus[self.rng.below(self.corpus.len() as u64) as usize].clone();
                    c.inputs.extend(other.inputs);
                    c.faults.extend(other.faults);
                }
                _ => self.add_random(&mut c),
            }
        }
        c
    }
}

/// Run `m` until cycle `end` (or halt) checking the crash conditions of
/// `cfg`; record edges in `map` when given.
pub fn run_with_oracle(
    m: &mut Machine,
    end: u64,
    cfg: &FuzzConfig,
    mut map: Option<&mut [u8]>,
) -> Option<CrashKind> {
    let watchdogs = m.stats().watchdog_resets;
    let mut prev: u32 = 0;
    let mut crash = None;
    let in_text = |pc: u32| cfg.text.is_none_or(|(lo, hi)| pc >= lo && pc < hi);
    let mut last_text_pc = m.cpu.pc;
    while m.cycles() < end {
        let pc = m.cpu.pc;
        if in_text(pc) {
            last_text_pc = pc;
        }
        let outcome = m.step_until(end);
        if let Some(map) = map.as_deref_mut() {
            let cur = (pc >> 1).wrapping_mul(0x9E37_79B1) >> 16;
            let idx = (cur ^ prev) as usize & (MAP_SIZE - 1);
            map[idx] = map[idx].saturating_add(1);
            prev = cur >> 1;
        }
        match outcome {
            StepOutcome::Lockup(cause) => {
                crash = Some(CrashKind::Lockup { pc, cause });
                break;
            }
            StepOutcome::Trapped(e)
                if cfg.traps_are_crashes
                    && !matches!(e, Exception::EcallFromM | Exception::Breakpoint(_)) =>
            {
                crash = Some(CrashKind::Trap {
                    pc,
                    cause: e,
                    from: (!in_text(pc)).then_some(last_text_pc),
                });
                break;
            }
            StepOutcome::Halted => break,
            _ => {}
        }
        if cfg.watchdog_is_crash && m.stats().watchdog_resets != watchdogs {
            crash = Some(CrashKind::Watchdog);
            break;
        }
    }
    if crash.is_none() && !cfg.crash_on.is_empty() {
        if let Some(u) = m.bus.device_mut::<Uart>() {
            let out = u.captured_string();
            crash = cfg
                .crash_on
                .iter()
                .find(|p| out.contains(p.as_str()))
                .map(|p| CrashKind::Output(p.clone()));
        }
    }
    crash
}

/// Replay `case` on `m` from power-on (firmware loaded, nothing run yet),
/// the way `embsim run --inputs ... --fault-script ...` would, and report
/// the crash it hits before cycle `end`.
pub fn reproduce(
    mut m: Machine,
    case: &Case,
    end: u64,
    cfg: &FuzzConfig,
) -> Result<Option<CrashKind>, FuzzError> {
    case.fault_script()
        .install(&mut m, FAULT_BASE)
        .map_err(|e| FuzzError::Install(e.to_string()))?;
    InputPlayer::install(&mut m, case.inputs.clone())?;
    Ok(run_with_oracle(&mut m, end, cfg, None))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rng_is_deterministic() {
        let a: Vec<u64> = {
            let mut r = Rng::new(7);
            (0..4).map(|_| r.next_u64()).collect()
        };
        let mut r = Rng::new(7);
        assert_eq!(a, (0..4).map(|_| r.next_u64()).collect::<Vec<_>>());
        assert_ne!(Rng::new(8).next_u64(), a[0]);
    }

    #[test]
    fn mutator_lists() {
        let m = Mutators::parse("accel, flash-brownout").expect("parse");
        assert!(m.accel && m.flash_brownout && !m.uart && !m.bitflip);
        assert!(Mutators::parse("all").expect("all").bitflip);
        assert!(Mutators::parse("lasers").is_err());
    }

    #[test]
    fn buckets() {
        assert_eq!(
            [0, 1, 2, 3, 5, 9, 20, 100, 200].map(bucket),
            [0, 1, 2, 4, 8, 16, 32, 64, 128]
        );
    }
}
