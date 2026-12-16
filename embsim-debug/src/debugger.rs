//! Protocol-independent debugger: breakpoints, watchpoints, forward and
//! reverse execution, monitor commands, and the RSP command handler.
//!
//! Reverse execution relies on determinism: going back means restoring the
//! nearest earlier snapshot and replaying forward. Host interventions made
//! from the debugger (memory and register writes, `monitor fault brownout`)
//! are recorded with their timeline position and re-applied on replay, so
//! the replayed timeline matches the one the user saw.

use crate::rsp::{hex, unhex};
use embsim_core::decode::DecodedOp;
use embsim_core::decode::{freg_name, reg_name};
use embsim_core::machine::MachineStats;
use embsim_core::{Cpu, Machine, SnapshotRing, StepOutcome};
use std::collections::BTreeSet;
use std::fmt::Write as _;
use std::time::{Duration, Instant};

/// Why execution stopped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stop {
    /// Initial state / after a monitor command.
    Attached,
    /// A single step completed.
    Step,
    /// Execution reached a breakpoint.
    Breakpoint,
    /// A watchpoint triggered.
    Watch {
        /// Kind of the watchpoint that triggered.
        kind: WatchKind,
        /// Address accessed (within the watched range).
        addr: u32,
    },
    /// The firmware halted (asleep with nothing left to wake it).
    Halted,
    /// The CPU locked up (fetch fault at the trap vector).
    Lockup,
    /// The client interrupted (Ctrl-C).
    Interrupted,
    /// Reverse execution reached the start of recorded history.
    HistoryBegin,
    /// The cycle limit given to [`Debugger::resume_observed`] was reached.
    CycleReached,
}

/// What a watchpoint watches (GDB `Z2`, `Z3`, `Z4`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WatchKind {
    /// Writes (by the CPU or a DMA bus master).
    Write,
    /// CPU reads (loads, `lr.w`, the read half of AMOs).
    Read,
    /// Either.
    Access,
}

/// A data access the next instruction would make.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct DataAccess {
    addr: u32,
    len: u32,
    read: bool,
}

/// Decode the instruction at pc and compute the address it would read, if
/// it is a load or atomic (writes are observed through the bus write log).
fn next_read(m: &mut Machine) -> Option<DataAccess> {
    if m.is_sleeping() || m.cpu.pending_interrupt().is_some() {
        return None;
    }
    let (op, _) = Cpu::peek_instruction(&mut m.bus, m.cpu.pc)?;
    let (base, imm, len) = match op {
        DecodedOp::Load { kind, rs1, imm, .. } => (rs1, imm, kind.width() as u32),
        DecodedOp::LoadReserved { rs1, .. } | DecodedOp::Amo { rs1, .. } => (rs1, 0, 4),
        _ => return None,
    };
    Some(DataAccess {
        addr: m.cpu.reg(base).wrapping_add(imm as u32),
        len,
        read: true,
    })
}

/// What a step did, for reverse searches.
struct StepInfo {
    prev_pc: u32,
    prev_prog: u64,
    read: Option<DataAccess>,
    retired: bool,
}

fn overlaps(a: u32, alen: u32, b: u32, blen: u32) -> bool {
    let (a_end, b_end) = (a.saturating_add(alen - 1), b.saturating_add(blen - 1));
    a <= b_end && b <= a_end
}

/// The first watchpoint hit by a step that read `read` (if it retired) and
/// wrote `written`, as `(kind, addr)`.
fn find_hit(
    watches: &[(u32, u32, WatchKind)],
    read: Option<DataAccess>,
    written: Option<(u32, u32)>,
) -> Option<(WatchKind, u32)> {
    watches.iter().find_map(|&(a, len, kind)| {
        if kind != WatchKind::Read {
            if let Some((lo, hi)) = written {
                if overlaps(a, len, lo, hi - lo + 1) {
                    return Some((kind, a.max(lo)));
                }
            }
        }
        if kind != WatchKind::Write {
            if let Some(r) = read.filter(|r| r.read) {
                if overlaps(a, len, r.addr, r.len) {
                    return Some((kind, a.max(r.addr)));
                }
            }
        }
        None
    })
}

/// A host action applied to the machine at a timeline position.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Intervention {
    /// Power cut + cold reset.
    Brownout,
    /// Backdoor memory write.
    Load {
        /// Address.
        addr: u32,
        /// Bytes.
        data: Vec<u8>,
    },
    /// Register write (GDB numbering: 0-31 x-regs, 32 pc, 65+n CSR n).
    Reg {
        /// GDB register number.
        index: u32,
        /// Value.
        value: u32,
    },
    /// Floating-point register write (raw 64-bit contents).
    FReg {
        /// Register `f{index}` (GDB number `33 + index`).
        index: u8,
        /// Value.
        value: u64,
    },
}

/// Output of [`Debugger::handle`].
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct Response {
    /// Packet payloads to send, in order (unframed).
    pub packets: Vec<Vec<u8>>,
    /// The client detached or killed the session.
    pub end_session: bool,
    /// The client asked to stop sending/expecting acks.
    pub no_ack: bool,
}

impl Response {
    fn one(p: impl Into<Vec<u8>>) -> Self {
        Self {
            packets: vec![p.into()],
            ..Self::default()
        }
    }
}

/// Debugger state around a [`Machine`].
pub struct Debugger {
    /// The machine being debugged.
    pub machine: Machine,
    ring: SnapshotRing,
    breakpoints: BTreeSet<u32>,
    watchpoints: Vec<(u32, u32, WatchKind)>,
    interventions: Vec<(u64, Intervention)>,
    last_stop: Stop,
    host_time: Duration,
    host_retired: u64,
}

fn progress(s: &MachineStats) -> u64 {
    s.retired + s.traps + s.software_irqs + s.timer_irqs + s.external_irqs + s.cold_resets
}

fn apply(m: &mut Machine, iv: &Intervention) {
    match iv {
        Intervention::Brownout => m.brownout(),
        Intervention::Load { addr, data } => {
            let _ = m.bus.load(*addr, data);
        }
        Intervention::Reg { index, value } => {
            set_reg(m, *index, *value);
        }
        Intervention::FReg { index, value } => m.cpu.set_freg(*index, *value),
    }
}

/// GDB numbers of the floating-point registers `f0..f31`.
const FREG_FIRST: u32 = 33;
const FREG_LAST: u32 = 64;

fn apply_at(ivs: &[(u64, Intervention)], m: &mut Machine) {
    let now = m.steps();
    for (_, iv) in ivs.iter().filter(|(s, _)| *s == now) {
        apply(m, iv);
    }
}

fn reg_value(m: &Machine, n: u32) -> Option<u32> {
    match n {
        0..=31 => Some(m.cpu.reg(n as u8)),
        32 => Some(m.cpu.pc),
        65..=4160 => m.cpu.csrs.read((n - 65) as u16).ok(),
        _ => None,
    }
}

fn set_reg(m: &mut Machine, n: u32, v: u32) -> bool {
    match n {
        0..=31 => {
            m.cpu.set_reg(n as u8, v);
            true
        }
        32 => {
            m.cpu.pc = v & !1;
            true
        }
        65..=4160 => m.cpu.csrs.write((n - 65) as u16, v).is_ok(),
        _ => false,
    }
}

fn parse_hex(s: &[u8]) -> Option<u32> {
    u32::from_str_radix(std::str::from_utf8(s).ok()?, 16).ok()
}

fn le32_hex(v: u32) -> String {
    hex(&v.to_le_bytes())
}

/// Target description for GDB (RV32 integer registers, pc, and the F/D
/// registers with `fflags`/`frm`/`fcsr`).
pub fn target_xml() -> String {
    let mut x = String::from(
        "<?xml version=\"1.0\"?><!DOCTYPE target SYSTEM \"gdb-target.dtd\">\
         <target version=\"1.0\"><architecture>riscv:rv32</architecture>\
         <feature name=\"org.gnu.gdb.riscv.cpu\">",
    );
    for i in 0..32u8 {
        let ty = match i {
            1 => "code_ptr",
            2 | 8 => "data_ptr",
            _ => "int",
        };
        let _ = write!(
            x,
            "<reg name=\"{}\" bitsize=\"32\" type=\"{ty}\" regnum=\"{i}\"/>",
            reg_name(i)
        );
    }
    x.push_str("<reg name=\"pc\" bitsize=\"32\" type=\"code_ptr\" regnum=\"32\"/></feature>");
    x.push_str("<feature name=\"org.gnu.gdb.riscv.fpu\">");
    for i in 0..32u8 {
        let _ = write!(
            x,
            "<reg name=\"{}\" bitsize=\"64\" type=\"ieee_double\" regnum=\"{}\"/>",
            freg_name(i),
            FREG_FIRST + u32::from(i)
        );
    }
    // fflags, frm and fcsr use the CSR numbering (65 + CSR address).
    for (name, csr) in [("fflags", 1), ("frm", 2), ("fcsr", 3)] {
        let _ = write!(
            x,
            "<reg name=\"{name}\" bitsize=\"32\" type=\"int\" regnum=\"{}\"/>",
            65 + csr
        );
    }
    x.push_str("</feature></target>");
    x
}

impl Debugger {
    /// Wrap a machine; takes a snapshot every `interval` cycles and keeps
    /// `capacity` of them.
    pub fn new(mut machine: Machine, interval: u64, capacity: usize) -> Self {
        let mut ring = SnapshotRing::new(interval, capacity);
        ring.take(&mut machine);
        Self {
            machine,
            ring,
            breakpoints: BTreeSet::new(),
            watchpoints: Vec::new(),
            interventions: Vec::new(),
            last_stop: Stop::Attached,
            host_time: Duration::ZERO,
            host_retired: 0,
        }
    }

    /// The snapshot ring.
    pub fn snapshots(&self) -> &SnapshotRing {
        &self.ring
    }

    /// Add a breakpoint at `addr`.
    pub fn add_breakpoint(&mut self, addr: u32) {
        self.breakpoints.insert(addr);
    }

    /// Remove a breakpoint; `false` if there was none at `addr`.
    pub fn remove_breakpoint(&mut self, addr: u32) -> bool {
        self.breakpoints.remove(&addr)
    }

    /// Breakpoint addresses, ascending.
    pub fn breakpoints(&self) -> impl Iterator<Item = u32> + '_ {
        self.breakpoints.iter().copied()
    }

    /// Why execution last stopped.
    pub fn last_stop(&self) -> Stop {
        self.last_stop
    }

    /// Host actions applied so far, with their timeline positions.
    pub fn interventions(&self) -> &[(u64, Intervention)] {
        &self.interventions
    }

    /// Add a write watchpoint over `[addr, addr + len)`.
    pub fn add_watchpoint(&mut self, addr: u32, len: u32) {
        self.add_watch(addr, len, WatchKind::Write);
    }

    /// Add a watchpoint of any kind over `[addr, addr + len)`.
    pub fn add_watch(&mut self, addr: u32, len: u32, kind: WatchKind) {
        self.watchpoints.push((addr, len.max(1), kind));
    }

    /// Remove a watchpoint; returns whether it existed.
    pub fn remove_watch(&mut self, addr: u32, len: u32, kind: WatchKind) -> bool {
        let key = (addr, len.max(1), kind);
        match self.watchpoints.iter().position(|w| *w == key) {
            Some(i) => {
                self.watchpoints.remove(i);
                true
            }
            None => false,
        }
    }

    /// Record and apply a host intervention at the current position.
    pub fn intervene(&mut self, iv: Intervention) {
        let now = self.machine.steps();
        self.interventions.retain(|(s, _)| *s <= now);
        apply(&mut self.machine, &iv);
        // The old future is gone: output from here on is new.
        self.machine.bus.history_diverged();
        self.interventions.push((now, iv));
        self.ring.truncate_from(now);
        self.ring.take(&mut self.machine);
    }

    fn watch_hit(&self, read: Option<DataAccess>, retired: bool) -> Option<Stop> {
        let read = read.filter(|_| retired);
        find_hit(&self.watchpoints, read, self.machine.bus.written_range())
            .map(|(kind, addr)| Stop::Watch { kind, addr })
    }

    /// Run forward: one instruction when `single`, otherwise until a
    /// breakpoint, watchpoint, halt, lockup or `interrupted()` returns true.
    pub fn resume(&mut self, single: bool, interrupted: &mut dyn FnMut() -> bool) -> Stop {
        self.resume_observed(single, None, interrupted, &mut |_, _| {})
    }

    /// [`Debugger::resume`] that also stops once the cycle count reaches
    /// `until` ([`Stop::CycleReached`]) and shows every step's outcome to
    /// `observer` (after the step).
    pub fn resume_observed(
        &mut self,
        single: bool,
        until: Option<u64>,
        interrupted: &mut dyn FnMut() -> bool,
        observer: &mut dyn FnMut(&Machine, StepOutcome),
    ) -> Stop {
        let started = Instant::now();
        let retired0 = self.machine.stats().retired;
        let mut n: u64 = 0;
        let stop = loop {
            let m = &mut self.machine;
            self.ring.maybe_take(m);
            let (prev_pc, prev_prog) = (m.cpu.pc, progress(&m.stats()));
            let retired0 = m.stats().retired;
            let read = if self.watchpoints.iter().any(|w| w.2 != WatchKind::Write) {
                next_read(m)
            } else {
                None
            };
            let out = match until {
                Some(u) => m.step_until(u),
                None => m.step(),
            };
            observer(m, out);
            let retired = m.stats().retired != retired0;
            if self
                .interventions
                .last()
                .is_some_and(|(s, _)| *s >= m.steps())
            {
                apply_at(&self.interventions, m);
            }
            if let Some(hit) = self.watch_hit(read, retired) {
                break hit;
            }
            match out {
                StepOutcome::Halted => break Stop::Halted,
                StepOutcome::Lockup(_) => break Stop::Lockup,
                _ => {}
            }
            let m = &self.machine;
            let progressed = progress(&m.stats()) != prev_prog || m.cpu.pc != prev_pc;
            if progressed && single {
                break Stop::Step;
            }
            if progressed && self.breakpoints.contains(&m.cpu.pc) {
                break Stop::Breakpoint;
            }
            if until.is_some_and(|u| m.cycles() >= u) {
                break Stop::CycleReached;
            }
            n += 1;
            if n % 1024 == 0 && interrupted() {
                break Stop::Interrupted;
            }
        };
        self.host_time += started.elapsed();
        self.host_retired += self.machine.stats().retired.saturating_sub(retired0);
        self.last_stop = stop;
        stop
    }

    /// Move to timeline position `steps`, re-applying interventions.
    pub fn seek(&mut self, steps: u64) -> bool {
        let ivs = &self.interventions;
        self.ring
            .seek_with(&mut self.machine, steps, |m| apply_at(ivs, m))
            .is_ok()
    }

    /// Latest position before `now` where `pred` reports a stop after a
    /// step. `want_reads` decodes each instruction's read address first.
    fn search_back(
        &mut self,
        now: u64,
        want_reads: bool,
        mut pred: impl FnMut(&Machine, &StepInfo) -> Option<Stop>,
    ) -> Option<(u64, Stop)> {
        let positions: Vec<u64> = self
            .ring
            .positions()
            .into_iter()
            .filter(|&p| p < now)
            .collect();
        for (k, &start) in positions.iter().enumerate().rev() {
            let end = positions.get(k + 1).copied().unwrap_or(now).min(now);
            if self.ring.restore_before(&mut self.machine, start).is_err() {
                continue;
            }
            // The checkpoint itself is a candidate (e.g. reverse-stepping
            // onto position 0), as a step that made no progress.
            let mut found = None;
            let m = &self.machine;
            let info = StepInfo {
                prev_pc: m.cpu.pc,
                prev_prog: progress(&m.stats()),
                read: None,
                retired: false,
            };
            if m.steps() < now {
                if let Some(stop) = pred(m, &info) {
                    found = Some((m.steps(), stop));
                }
            }
            while self.machine.steps() < end {
                let m = &mut self.machine;
                let read = if want_reads { next_read(m) } else { None };
                let (prev_pc, prev_prog, retired0) =
                    (m.cpu.pc, progress(&m.stats()), m.stats().retired);
                m.step();
                apply_at(&self.interventions, m);
                let info = StepInfo {
                    prev_pc,
                    prev_prog,
                    read,
                    retired: m.stats().retired != retired0,
                };
                if m.steps() < now {
                    if let Some(stop) = pred(m, &info) {
                        found = Some((m.steps(), stop));
                    }
                }
            }
            if found.is_some() {
                return found;
            }
        }
        None
    }

    fn go_to_history_start(&mut self) -> Stop {
        if let Some(&oldest) = self.ring.positions().first() {
            let _ = self.ring.restore_before(&mut self.machine, oldest);
        }
        Stop::HistoryBegin
    }

    /// Undo the last executed instruction (or interrupt/trap entry).
    pub fn reverse_step(&mut self) -> Stop {
        let now = self.machine.steps();
        let target = progress(&self.machine.stats()).checked_sub(1);
        let stop = match target {
            None => self.go_to_history_start(),
            Some(t) => match self.search_back(now, false, |m, _| {
                (progress(&m.stats()) == t).then_some(Stop::Step)
            }) {
                Some((p, stop)) => {
                    self.seek(p);
                    stop
                }
                None => self.go_to_history_start(),
            },
        };
        self.last_stop = stop;
        stop
    }

    /// Run backwards to the most recent breakpoint or watchpoint hit.
    pub fn reverse_continue(&mut self) -> Stop {
        let now = self.machine.steps();
        let bps = self.breakpoints.clone();
        let watches = self.watchpoints.clone();
        let want_reads = watches.iter().any(|w| w.2 != WatchKind::Write);
        let hit = self.search_back(now, want_reads, |m, info| {
            let progressed = progress(&m.stats()) != info.prev_prog || m.cpu.pc != info.prev_pc;
            if let Some((kind, addr)) = find_hit(
                &watches,
                info.read.filter(|_| info.retired),
                m.bus.written_range(),
            ) {
                return Some(Stop::Watch { kind, addr });
            }
            (progressed && bps.contains(&m.cpu.pc)).then_some(Stop::Breakpoint)
        });
        let stop = match hit {
            Some((p, stop)) => {
                self.seek(p);
                stop
            }
            None => self.go_to_history_start(),
        };
        self.last_stop = stop;
        stop
    }

    /// Move to the first step boundary at or after virtual cycle `cycle`:
    /// backwards through the snapshot ring, or forwards by running (without
    /// stopping at breakpoints). Returns the new cycle count.
    pub fn seek_cycle(&mut self, cycle: u64) -> Result<u64, String> {
        let now = self.machine.cycles();
        if cycle < now {
            return self.rewind_cycles(now - cycle);
        }
        let saved = core::mem::take(&mut self.breakpoints);
        let stop = self.resume_observed(false, Some(cycle), &mut || false, &mut |_, _| {});
        self.breakpoints = saved;
        self.last_stop = stop;
        Ok(self.machine.cycles())
    }

    /// Rewind by `cycles` virtual cycles (to the first step boundary at or
    /// after the target cycle). Returns the new cycle count.
    pub fn rewind_cycles(&mut self, cycles: u64) -> Result<u64, String> {
        let target = self.machine.cycles().saturating_sub(cycles);
        let start = self
            .ring
            .iter()
            .filter(|s| s.cycles() <= target && s.steps() <= self.machine.steps())
            .map(|s| s.steps())
            .last()
            .ok_or_else(|| format!("cycle {target} is before the recorded history"))?;
        self.ring
            .restore_before(&mut self.machine, start)
            .map_err(|e| e.to_string())?;
        while self.machine.cycles() < target {
            self.machine.step();
            apply_at(&self.interventions, &mut self.machine);
        }
        Ok(self.machine.cycles())
    }

    /// Text of `monitor stats`.
    pub fn stats_text(&self) -> String {
        let m = &self.machine;
        let s = m.stats();
        let secs = self.host_time.as_secs_f64();
        let mips = if secs > 0.0 {
            self.host_retired as f64 / secs / 1e6
        } else {
            0.0
        };
        let ipc = if m.cycles() > 0 {
            s.retired as f64 / m.cycles() as f64
        } else {
            0.0
        };
        let oldest = self.ring.iter().next().map_or(0, |x| x.cycles());
        format!(
            "virtual cycles:       {}\n\
             timeline position:    {} steps\n\
             instructions retired: {} (IPC {ipc:.3})\n\
             simulated speed:      {mips:.2} MIPS (host, while running)\n\
             interrupts:           timer {}, external {}, software {}\n\
             exceptions:           {}\n\
             resets:               {} (brownout {}, watchdog {})\n\
             sleep:                {} cycles fast-forwarded in {} jumps\n\
             snapshots:            {} every {} cycles, {} KiB of pages, history from cycle {oldest}\n",
            m.cycles(),
            m.steps(),
            s.retired,
            s.timer_irqs,
            s.external_irqs,
            s.software_irqs,
            s.traps,
            s.cold_resets,
            s.brownouts,
            s.watchdog_resets,
            s.sleep_cycles,
            s.fast_forwards,
            self.ring.len(),
            self.ring.interval(),
            self.ring.page_bytes() / 1024,
        )
    }

    /// Run a `monitor` command; returns its console output.
    pub fn monitor(&mut self, cmd: &str) -> String {
        let words: Vec<&str> = cmd.split_whitespace().collect();
        match words.as_slice() {
            ["rewind", n] => match n.replace('_', "").parse::<u64>() {
                Ok(c) => match self.rewind_cycles(c) {
                    Ok(now) => {
                        self.last_stop = Stop::Attached;
                        format!(
                            "rewound to cycle {now} (pc {:#010x}); run `maint flush register-cache` or `stepi` to refresh GDB\n",
                            self.machine.cpu.pc
                        )
                    }
                    Err(e) => format!("rewind failed: {e}\n"),
                },
                Err(_) => "usage: monitor rewind <cycles>\n".into(),
            },
            ["fault", "brownout"] => {
                let at = self.machine.cycles();
                self.intervene(Intervention::Brownout);
                format!("brownout injected at cycle {at}; board reset (pc {:#010x})\n", self.machine.cpu.pc)
            }
            ["reset"] => {
                let at = self.machine.cycles();
                self.intervene(Intervention::Reg { index: 32, value: self.machine.cpu.reset_pc() });
                format!("pc set to reset vector at cycle {at} (use `monitor fault brownout` for a full power cycle)\n")
            }
            ["stats"] => self.stats_text(),
            _ => "commands:\n  monitor rewind <cycles>   go back in virtual time (deterministic replay)\n  monitor fault brownout    cut power now (flash ops abort, board resets)\n  monitor stats             cycle count, speed, interrupt counters, snapshots\n".into(),
        }
    }

    fn stop_reply(&self, stop: Stop) -> Vec<u8> {
        match stop {
            Stop::Breakpoint => b"T05thread:01;swbreak:;".to_vec(),
            Stop::Watch { kind, addr } => {
                let k = match kind {
                    WatchKind::Write => "watch",
                    WatchKind::Read => "rwatch",
                    WatchKind::Access => "awatch",
                };
                format!("T05thread:01;{k}:{addr:x};").into_bytes()
            }
            Stop::HistoryBegin => b"T05thread:01;replaylog:begin;".to_vec(),
            Stop::Lockup => b"T0bthread:01;".to_vec(),
            Stop::Interrupted | Stop::CycleReached => b"T02thread:01;".to_vec(),
            Stop::Attached | Stop::Step | Stop::Halted => b"T05thread:01;".to_vec(),
        }
    }

    fn console(text: &str) -> Vec<u8> {
        let mut p = b"O".to_vec();
        p.extend_from_slice(hex(text.as_bytes()).as_bytes());
        p
    }

    fn after_resume(&self, stop: Stop) -> Response {
        let mut r = Response::default();
        match stop {
            Stop::Halted => r.packets.push(Self::console(&format!(
                "firmware halted at {:#010x} (asleep, nothing left to wake it)\n",
                self.machine.cpu.pc
            ))),
            Stop::Lockup => r.packets.push(Self::console(
                "CPU lockup: fetch fault at the trap vector\n",
            )),
            _ => {}
        }
        r.packets.push(self.stop_reply(stop));
        r
    }

    /// Handle one RSP packet payload. `interrupted` is polled during long
    /// runs and returns true when the client sent Ctrl-C.
    pub fn handle(&mut self, pkt: &[u8], interrupted: &mut dyn FnMut() -> bool) -> Response {
        let Some(&cmd) = pkt.first() else {
            return Response::one("");
        };
        let rest = &pkt[1..];
        match cmd {
            b'?' => Response::one(self.stop_reply(self.last_stop)),
            b'g' => Response::one(
                (0..33)
                    .map(|i| le32_hex(reg_value(&self.machine, i).unwrap_or(0)))
                    .collect::<String>(),
            ),
            b'G' => match unhex(rest) {
                Some(bytes) if bytes.len() >= 33 * 4 => {
                    for (i, c) in bytes.chunks(4).take(33).enumerate() {
                        let v = u32::from_le_bytes([c[0], c[1], c[2], c[3]]);
                        if reg_value(&self.machine, i as u32) != Some(v) {
                            self.intervene(Intervention::Reg {
                                index: i as u32,
                                value: v,
                            });
                        }
                    }
                    Response::one("OK")
                }
                _ => Response::one("E01"),
            },
            b'p' => match parse_hex(rest) {
                Some(n @ FREG_FIRST..=FREG_LAST) => Response::one(hex(&self.machine.cpu.fregs()
                    [(n - FREG_FIRST) as usize]
                    .to_le_bytes())),
                n => match n.and_then(|n| reg_value(&self.machine, n)) {
                    Some(v) => Response::one(le32_hex(v)),
                    None => Response::one("E01"),
                },
            },
            b'P' => {
                let mut it = rest.splitn(2, |&b| b == b'=');
                let n = it.next().and_then(parse_hex);
                let bytes = it.next().and_then(unhex);
                if let (Some(n @ FREG_FIRST..=FREG_LAST), Some(b)) = (n, &bytes) {
                    let Ok(b8) = <[u8; 8]>::try_from(b.as_slice()) else {
                        return Response::one("E01");
                    };
                    self.intervene(Intervention::FReg {
                        index: (n - FREG_FIRST) as u8,
                        value: u64::from_le_bytes(b8),
                    });
                    return Response::one("OK");
                }
                let v = bytes.filter(|b| b.len() == 4);
                match (n, v) {
                    (Some(n), Some(b)) if reg_value(&self.machine, n).is_some() => {
                        let v = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
                        self.intervene(Intervention::Reg { index: n, value: v });
                        Response::one("OK")
                    }
                    _ => Response::one("E01"),
                }
            }
            b'm' => {
                let mut it = rest.splitn(2, |&b| b == b',');
                let (Some(a), Some(l)) =
                    (it.next().and_then(parse_hex), it.next().and_then(parse_hex))
                else {
                    return Response::one("E01");
                };
                let mut out = Vec::new();
                for i in 0..l.min(0x1000) {
                    match self.machine.bus.peek(a.wrapping_add(i)) {
                        Some(b) => out.push(b),
                        None => break,
                    }
                }
                if out.is_empty() && l > 0 {
                    Response::one("E14")
                } else {
                    Response::one(hex(&out))
                }
            }
            b'M' | b'X' => {
                let Some(colon) = rest.iter().position(|&b| b == b':') else {
                    return Response::one("E01");
                };
                let mut it = rest[..colon].splitn(2, |&b| b == b',');
                let (Some(a), Some(l)) =
                    (it.next().and_then(parse_hex), it.next().and_then(parse_hex))
                else {
                    return Response::one("E01");
                };
                let data = if cmd == b'M' {
                    unhex(&rest[colon + 1..])
                } else {
                    Some(rest[colon + 1..].to_vec())
                };
                match data {
                    Some(d) if d.len() == l as usize => {
                        if l == 0 {
                            return Response::one("OK");
                        }
                        if !self.machine.bus.is_mapped(a, l) {
                            return Response::one("E14");
                        }
                        self.intervene(Intervention::Load { addr: a, data: d });
                        Response::one("OK")
                    }
                    _ => Response::one("E01"),
                }
            }
            b's' | b'c' => {
                if let Some(a) = parse_hex(rest) {
                    self.intervene(Intervention::Reg {
                        index: 32,
                        value: a,
                    });
                }
                let stop = self.resume(cmd == b's', interrupted);
                self.after_resume(stop)
            }
            b'b' => match rest.first() {
                Some(b's') => {
                    let s = self.reverse_step();
                    self.after_resume(s)
                }
                Some(b'c') => {
                    let s = self.reverse_continue();
                    self.after_resume(s)
                }
                _ => Response::one(""),
            },
            b'Z' | b'z' => {
                let parts: Vec<&[u8]> = rest.split(|&b| b == b',').collect();
                let (Some(kind), Some(a), Some(len)) = (
                    parts.first().copied(),
                    parts.get(1).and_then(|p| parse_hex(p)),
                    parts.get(2).and_then(|p| parse_hex(p)),
                ) else {
                    return Response::one("E01");
                };
                let insert = cmd == b'Z';
                match kind {
                    b"0" | b"1" => {
                        if insert {
                            self.breakpoints.insert(a);
                        } else {
                            self.breakpoints.remove(&a);
                        }
                        Response::one("OK")
                    }
                    b"2" | b"3" | b"4" => {
                        let kind = match kind {
                            b"2" => WatchKind::Write,
                            b"3" => WatchKind::Read,
                            _ => WatchKind::Access,
                        };
                        if insert {
                            self.add_watch(a, len, kind);
                        } else {
                            self.remove_watch(a, len, kind);
                        }
                        Response::one("OK")
                    }
                    _ => Response::one(""),
                }
            }
            b'H' | b'T' => Response::one("OK"),
            b'D' => Response {
                packets: vec![b"OK".to_vec()],
                end_session: true,
                no_ack: false,
            },
            b'k' => Response {
                packets: vec![],
                end_session: true,
                no_ack: false,
            },
            b'q' | b'Q' => self.query(pkt),
            b'v' => self.v_packet(pkt, interrupted),
            _ => Response::one(""),
        }
    }

    fn query(&mut self, pkt: &[u8]) -> Response {
        let s = String::from_utf8_lossy(pkt);
        if s.starts_with("qSupported") {
            return Response::one(
                "PacketSize=4000;qXfer:features:read+;swbreak+;hwbreak+;ReverseStep+;ReverseContinue+;QStartNoAckMode+;vContSupported+",
            );
        }
        if s == "QStartNoAckMode" {
            return Response {
                packets: vec![b"OK".to_vec()],
                end_session: false,
                no_ack: true,
            };
        }
        if let Some(arg) = s.strip_prefix("qXfer:features:read:target.xml:") {
            let mut it = arg.split(',');
            let off = it
                .next()
                .and_then(|v| usize::from_str_radix(v, 16).ok())
                .unwrap_or(0);
            let len = it
                .next()
                .and_then(|v| usize::from_str_radix(v, 16).ok())
                .unwrap_or(0x1000);
            let xml = target_xml();
            let chunk = xml
                .get(off.min(xml.len())..(off + len).min(xml.len()))
                .unwrap_or("");
            let last = off + len >= xml.len();
            let mut p = if last { b"l".to_vec() } else { b"m".to_vec() };
            p.extend_from_slice(chunk.as_bytes());
            return Response::one(p);
        }
        if let Some(h) = s.strip_prefix("qRcmd,") {
            let cmd = unhex(h.as_bytes())
                .map(|b| String::from_utf8_lossy(&b).into_owned())
                .unwrap_or_default();
            let out = self.monitor(&cmd);
            return Response {
                packets: vec![Self::console(&out), b"OK".to_vec()],
                ..Response::default()
            };
        }
        match s.as_ref() {
            "qAttached" => Response::one("1"),
            "qC" => Response::one("QC01"),
            "qfThreadInfo" => Response::one("m01"),
            "qsThreadInfo" => Response::one("l"),
            "qOffsets" => Response::one("Text=0;Data=0;Bss=0"),
            "qSymbol::" => Response::one("OK"),
            _ => Response::one(""),
        }
    }

    fn v_packet(&mut self, pkt: &[u8], interrupted: &mut dyn FnMut() -> bool) -> Response {
        let s = String::from_utf8_lossy(pkt);
        if s == "vCont?" {
            return Response::one("vCont;c;C;s;S");
        }
        if let Some(actions) = s.strip_prefix("vCont;") {
            let single = matches!(actions.as_bytes().first(), Some(b's') | Some(b'S'));
            let stop = self.resume(single, interrupted);
            return self.after_resume(stop);
        }
        if s == "vMustReplyEmpty" {
            return Response::one("");
        }
        Response::one("")
    }
}
