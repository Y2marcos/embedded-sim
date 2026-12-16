//! Firmware profiling and coverage.
//!
//! [`Profiler`] watches every step of a run and keeps, per instruction
//! address, how often it retired, the cycles spent on it, and for
//! conditional branches how often each direction was taken. Combined with
//! the ELF's symbols ([`Symbols`]) and DWARF line table ([`LineTable`]) it
//! produces:
//!
//! * a flat profile: hot functions by self cycles ([`Report::hot_functions`]);
//! * coverage: executed instructions per function, branches where only one
//!   direction (or neither) was ever seen, functions never entered;
//! * an LCOV tracefile ([`Report::to_lcov`]) for `genhtml`, IDE gutters
//!   and CI coverage services.
//!
//! The profiled run steps exactly like [`embsim_core::Machine::run`], so its
//! timing and results are those of an unprofiled run.

use crate::runner::RunReport;
use embsim_core::decode::{self, DecodedOp};
use embsim_core::{Cpu, Machine, RunExit, StepOutcome};
use object::read::elf::ElfFile32;
use object::{Endianness, Object, ObjectSection, ObjectSymbol, SectionKind, SymbolKind};
use std::collections::{BTreeMap, HashMap};
use std::fmt::Write as _;

/// One function symbol.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Func {
    /// Symbol name.
    pub name: String,
    /// First address.
    pub start: u32,
    /// One past the last address.
    pub end: u32,
}

/// Function symbols of an ELF image, sorted by address.
#[derive(Debug, Clone, Default)]
pub struct Symbols {
    funcs: Vec<Func>,
    /// Executable section contents: `(address, bytes)`.
    text: Vec<(u32, Vec<u8>)>,
}

impl Symbols {
    /// Read function symbols and code from an ELF image. Symbols without a
    /// size extend to the next symbol in the same section.
    pub fn from_elf(data: &[u8]) -> Result<Self, object::Error> {
        let file = ElfFile32::<Endianness>::parse(data)?;
        let mut text = Vec::new();
        for s in file.sections() {
            if s.kind() == SectionKind::Text {
                text.push((s.address() as u32, s.data()?.to_vec()));
            }
        }
        let in_text = |a: u32| {
            text.iter()
                .find(|(base, b)| a >= *base && a < base + b.len() as u32)
                .map(|(base, b)| (*base, base + b.len() as u32))
        };
        let mut funcs: Vec<Func> = Vec::new();
        for sym in file.symbols() {
            // Functions, plus assembly entry points (`_start`, trap
            // vectors), which carry no type.
            let kind_ok = matches!(
                sym.kind(),
                SymbolKind::Text | SymbolKind::Label | SymbolKind::Unknown
            );
            let Ok(name) = sym.name() else { continue };
            let start = sym.address() as u32;
            if !kind_ok
                || name.is_empty()
                || name.starts_with('$')
                || name.starts_with(".L")
                || in_text(start).is_none()
            {
                continue;
            }
            funcs.push(Func {
                name: name.to_string(),
                start,
                end: start.wrapping_add(sym.size() as u32),
            });
        }
        funcs.sort_by(|a, b| a.start.cmp(&b.start).then(b.end.cmp(&a.end)));
        funcs.dedup_by_key(|f| f.start);
        for i in 0..funcs.len() {
            if funcs[i].end <= funcs[i].start {
                let sec_end = in_text(funcs[i].start).map_or(funcs[i].start, |(_, e)| e);
                let next = funcs.get(i + 1).map_or(sec_end, |f| f.start.min(sec_end));
                funcs[i].end = next.max(funcs[i].start);
            }
        }
        Ok(Self { funcs, text })
    }

    /// All functions, by address.
    pub fn functions(&self) -> &[Func] {
        &self.funcs
    }

    /// The function containing `addr`.
    pub fn lookup(&self, addr: u32) -> Option<&Func> {
        let i = self.funcs.partition_point(|f| f.start <= addr);
        let f = self.funcs.get(i.checked_sub(1)?)?;
        (addr < f.end).then_some(f)
    }

    /// `name+0xoff` for an address.
    pub fn describe(&self, addr: u32) -> String {
        match self.lookup(addr) {
            Some(f) if f.start == addr => f.name.clone(),
            Some(f) => format!("{}+{:#x}", f.name, addr - f.start),
            None => format!("{addr:#010x}"),
        }
    }

    /// Instructions of `f` by linear sweep: `(address, op, length)`.
    pub fn instructions(&self, f: &Func) -> Vec<(u32, DecodedOp, u8)> {
        let mut out = Vec::new();
        let Some((base, bytes)) = self
            .text
            .iter()
            .find(|(b, d)| f.start >= *b && f.start < b + d.len() as u32)
        else {
            return out;
        };
        let mut a = f.start;
        while a < f.end {
            let off = (a - base) as usize;
            let Some(lo) = bytes.get(off..off + 2) else {
                break;
            };
            let lo = u16::from_le_bytes([lo[0], lo[1]]);
            let (op, len) = if decode::instruction_len(lo) == 2 {
                (decode::decode16(lo), 2u8)
            } else {
                let Some(w) = bytes.get(off..off + 4) else {
                    break;
                };
                (
                    decode::decode32(u32::from_le_bytes([w[0], w[1], w[2], w[3]])),
                    4,
                )
            };
            out.push((a, op, len));
            a += u32::from(len);
        }
        out
    }
}

/// Address-to-source-line mapping from DWARF `.debug_line`.
#[derive(Debug, Clone, Default)]
pub struct LineTable {
    /// `(address, Some((file index, line)))`, or `None` at a sequence end.
    rows: Vec<(u32, Option<(usize, u32)>)>,
    files: Vec<String>,
}

impl LineTable {
    /// Parse the line programs of an ELF image. An image without debug info
    /// gives an empty table.
    pub fn from_elf(data: &[u8]) -> Result<Self, String> {
        let file = ElfFile32::<Endianness>::parse(data).map_err(|e| e.to_string())?;
        let load = |id: gimli::SectionId| -> Result<gimli::EndianSlice<'_, gimli::LittleEndian>, gimli::Error> {
            let data = file
                .section_by_name(id.name())
                .and_then(|s| s.data().ok())
                .unwrap_or(&[]);
            Ok(gimli::EndianSlice::new(data, gimli::LittleEndian))
        };
        let dwarf = gimli::Dwarf::load(load).map_err(|e| e.to_string())?;
        let mut t = Self::default();
        let mut file_ids: HashMap<String, usize> = HashMap::new();
        let mut units = dwarf.units();
        while let Some(header) = units.next().map_err(|e| e.to_string())? {
            let unit = dwarf.unit(header).map_err(|e| e.to_string())?;
            let Some(program) = unit.line_program.clone() else {
                continue;
            };
            let comp_dir = unit
                .comp_dir
                .map(|d| d.to_string_lossy().into_owned())
                .unwrap_or_default();
            let mut rows = program.rows();
            while let Some((header, row)) = rows.next_row().map_err(|e| e.to_string())? {
                let addr = row.address() as u32;
                if row.end_sequence() {
                    t.rows.push((addr, None));
                    continue;
                }
                let Some(line) = row.line() else { continue };
                let Some(fe) = row.file(header) else { continue };
                let name = dwarf
                    .attr_string(&unit, fe.path_name())
                    .map(|s| s.to_string_lossy().into_owned())
                    .unwrap_or_default();
                let dir = fe
                    .directory(header)
                    .and_then(|d| dwarf.attr_string(&unit, d).ok())
                    .map(|s| s.to_string_lossy().into_owned())
                    .unwrap_or_default();
                let path = join_path(&comp_dir, &dir, &name);
                let n = file_ids.len();
                let id = *file_ids.entry(path.clone()).or_insert_with(|| {
                    t.files.push(path);
                    n
                });
                t.rows.push((addr, Some((id, line.get() as u32))));
            }
        }
        // Stable sort keeps program order for equal addresses; the last
        // row for an address wins at lookup.
        t.rows.sort_by_key(|r| r.0);
        Ok(t)
    }

    /// Whether there is any line information.
    pub fn is_empty(&self) -> bool {
        self.rows.is_empty()
    }

    /// Source file and line of `addr`.
    pub fn lookup(&self, addr: u32) -> Option<(&str, u32)> {
        let i = self.rows.partition_point(|r| r.0 <= addr);
        let (_, loc) = self.rows.get(i.checked_sub(1)?)?;
        let (f, line) = (*loc)?;
        Some((self.files[f].as_str(), line))
    }
}

fn join_path(comp_dir: &str, dir: &str, name: &str) -> String {
    let abs = |p: &str| p.starts_with('/');
    if abs(name) {
        return name.to_string();
    }
    let mut p = String::new();
    if !abs(dir) && !comp_dir.is_empty() {
        p.push_str(comp_dir);
        p.push('/');
    }
    if !dir.is_empty() {
        p.push_str(dir);
        p.push('/');
    }
    p.push_str(name);
    p.replace("/./", "/")
}

/// Per-address counters.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PcStat {
    /// Times the instruction retired.
    pub count: u64,
    /// Cycles charged to it (execution, stalls, faulting attempts).
    pub cycles: u64,
    /// Conditional branch taken.
    pub taken: u64,
    /// Conditional branch not taken.
    pub not_taken: u64,
}

/// Collects a profile while the machine runs.
#[derive(Debug, Clone, Default)]
pub struct Profiler {
    pcs: HashMap<u32, PcStat>,
    /// `(is_branch, length)` per address, decoded once.
    kinds: HashMap<u32, (bool, u8)>,
    /// Cycles asleep in `wfi`.
    pub sleep_cycles: u64,
    /// Cycles spent entering interrupt handlers.
    pub irq_entry_cycles: u64,
    /// Instructions retired.
    pub retired: u64,
    /// Exceptions taken.
    pub traps: u64,
}

impl Profiler {
    /// An empty profile.
    pub fn new() -> Self {
        Self::default()
    }

    /// Counters for every executed address.
    pub fn pcs(&self) -> &HashMap<u32, PcStat> {
        &self.pcs
    }

    /// Execute one step of `m` (as [`Machine::step_until`] does) and record it.
    pub fn step(&mut self, m: &mut Machine, limit: u64) -> StepOutcome {
        let (pc, c0, sleeping) = (m.cpu.pc, m.cpu.cycles(), m.is_sleeping());
        let resets = m.stats().cold_resets;
        let outcome = m.step_until(limit);
        let dc = m.cpu.cycles() - c0;
        match outcome {
            StepOutcome::Retired | StepOutcome::Wfi if !sleeping => {
                self.retired += 1;
                let (is_branch, len) = *self.kinds.entry(pc).or_insert_with(|| {
                    match Cpu::peek_instruction(&mut m.bus, pc) {
                        Some((op, len)) => (matches!(op, DecodedOp::Branch { .. }), len as u8),
                        None => (false, 4),
                    }
                });
                let s = self.pcs.entry(pc).or_default();
                s.count += 1;
                s.cycles += dc;
                if is_branch && m.stats().cold_resets == resets {
                    if m.cpu.pc == pc.wrapping_add(u32::from(len)) {
                        s.not_taken += 1;
                    } else {
                        s.taken += 1;
                    }
                }
            }
            StepOutcome::Wfi => self.sleep_cycles += dc,
            StepOutcome::Interrupt(_) => self.irq_entry_cycles += dc,
            StepOutcome::Trapped(_) => {
                self.traps += 1;
                self.pcs.entry(pc).or_default().cycles += dc;
            }
            StepOutcome::Stalled => self.pcs.entry(pc).or_default().cycles += dc,
            StepOutcome::Retired | StepOutcome::Halted | StepOutcome::Lockup(_) => {}
        }
        outcome
    }

    /// Run `m` to `max_cycles` (or halt/lockup) while profiling.
    pub fn run(&mut self, m: &mut Machine, max_cycles: u64) -> RunReport {
        let exit = loop {
            if m.cycles() >= max_cycles {
                break RunExit::CycleLimit;
            }
            match self.step(m, max_cycles) {
                StepOutcome::Halted => break RunExit::WfiHalt { pc: m.cpu.pc },
                StepOutcome::Lockup(cause) => {
                    break RunExit::Lockup {
                        pc: m.cpu.pc,
                        cause,
                    }
                }
                _ => {}
            }
        };
        RunReport {
            exit,
            cycles: m.cycles(),
            instret: m.stats().retired,
        }
    }

    /// Combine with symbols and line info into a report.
    pub fn report<'a>(&'a self, syms: &'a Symbols, lines: &'a LineTable) -> Report<'a> {
        Report {
            p: self,
            syms,
            lines,
        }
    }
}

/// One row of the flat profile.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HotFunction {
    /// Function name, or `?` for code outside any symbol.
    pub name: String,
    /// Self cycles.
    pub cycles: u64,
    /// Instructions retired inside it.
    pub instructions: u64,
    /// Times its first instruction executed (≈ calls).
    pub calls: u64,
}

/// Coverage of one function.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FunctionCoverage {
    /// The function.
    pub func: Func,
    /// Instructions in it (linear sweep).
    pub instructions: usize,
    /// Of which executed at least once.
    pub executed: usize,
    /// Conditional branches in it.
    pub branches: usize,
    /// Of which both directions were seen.
    pub branches_covered: usize,
}

/// A conditional branch not exercised in both directions.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UntestedBranch {
    /// Address.
    pub addr: u32,
    /// Times taken.
    pub taken: u64,
    /// Times not taken.
    pub not_taken: u64,
}

/// Profile + symbols + lines.
pub struct Report<'a> {
    p: &'a Profiler,
    syms: &'a Symbols,
    lines: &'a LineTable,
}

impl Report<'_> {
    /// Functions by self cycles, hottest first.
    pub fn hot_functions(&self) -> Vec<HotFunction> {
        let mut by: BTreeMap<String, HotFunction> = BTreeMap::new();
        for (&pc, s) in &self.p.pcs {
            let f = self.syms.lookup(pc);
            let name = f.map_or_else(|| "?".to_string(), |f| f.name.clone());
            let e = by.entry(name.clone()).or_insert(HotFunction {
                name,
                cycles: 0,
                instructions: 0,
                calls: 0,
            });
            e.cycles += s.cycles;
            e.instructions += s.count;
            if f.is_some_and(|f| f.start == pc) {
                e.calls += s.count;
            }
        }
        let mut v: Vec<HotFunction> = by.into_values().collect();
        v.sort_by(|a, b| b.cycles.cmp(&a.cycles).then(a.name.cmp(&b.name)));
        v
    }

    /// Coverage of every function, by address.
    pub fn coverage(&self) -> Vec<FunctionCoverage> {
        self.syms
            .functions()
            .iter()
            .map(|f| {
                let ins = self.syms.instructions(f);
                let mut c = FunctionCoverage {
                    func: f.clone(),
                    instructions: ins.len(),
                    executed: 0,
                    branches: 0,
                    branches_covered: 0,
                };
                for (a, op, _) in &ins {
                    let s = self.p.pcs.get(a).copied().unwrap_or_default();
                    if s.count > 0 {
                        c.executed += 1;
                    }
                    if matches!(op, DecodedOp::Branch { .. }) {
                        c.branches += 1;
                        if s.taken > 0 && s.not_taken > 0 {
                            c.branches_covered += 1;
                        }
                    }
                }
                c
            })
            .collect()
    }

    /// Branches in executed functions with a direction never seen, by
    /// address. Branches in functions that never ran are left out (the
    /// function is reported as a whole).
    pub fn untested_branches(&self) -> Vec<UntestedBranch> {
        let mut v = Vec::new();
        for f in self.syms.functions() {
            let ins = self.syms.instructions(f);
            if !ins.iter().any(|(a, ..)| self.p.pcs.contains_key(a)) {
                continue;
            }
            for (a, op, _) in ins {
                if !matches!(op, DecodedOp::Branch { .. }) {
                    continue;
                }
                let s = self.p.pcs.get(&a).copied().unwrap_or_default();
                if s.taken == 0 || s.not_taken == 0 {
                    v.push(UntestedBranch {
                        addr: a,
                        taken: s.taken,
                        not_taken: s.not_taken,
                    });
                }
            }
        }
        v
    }

    fn location(&self, addr: u32) -> String {
        let mut s = self.syms.describe(addr);
        if let Some((file, line)) = self.lines.lookup(addr) {
            let short = file.rsplit('/').next().unwrap_or(file);
            let _ = write!(s, " ({short}:{line})");
        }
        s
    }

    /// Human-readable report: the `top` hottest functions, coverage
    /// totals, untested branches and functions never entered.
    pub fn to_text(&self, top: usize) -> String {
        let p = self.p;
        let hot = self.hot_functions();
        let total: u64 =
            hot.iter().map(|h| h.cycles).sum::<u64>() + p.sleep_cycles + p.irq_entry_cycles;
        let pct = |c: u64| {
            if total == 0 {
                0.0
            } else {
                100.0 * c as f64 / total as f64
            }
        };
        let mut s = String::new();
        let _ = writeln!(s, "Hot functions (self cycles):");
        let _ = writeln!(
            s,
            "  {:>12} {:>6} {:>12} {:>8}  function",
            "cycles", "%", "instrs", "calls"
        );
        for h in hot.iter().take(top) {
            let _ = writeln!(
                s,
                "  {:>12} {:>5.1}% {:>12} {:>8}  {}",
                h.cycles,
                pct(h.cycles),
                h.instructions,
                h.calls,
                h.name
            );
        }
        if hot.len() > top {
            let _ = writeln!(s, "  ... {} more", hot.len() - top);
        }
        let _ = writeln!(
            s,
            "  asleep in wfi: {} cycles ({:.1}%), interrupt entry: {} cycles, traps: {}",
            p.sleep_cycles,
            pct(p.sleep_cycles),
            p.irq_entry_cycles,
            p.traps
        );
        let cov = self.coverage();
        let (ni, ne, nb, nbc) = cov.iter().fold((0, 0, 0, 0), |a, c| {
            (
                a.0 + c.instructions,
                a.1 + c.executed,
                a.2 + c.branches,
                a.3 + c.branches_covered,
            )
        });
        let ratio = |a: usize, b: usize| {
            if b == 0 {
                100.0
            } else {
                100.0 * a as f64 / b as f64
            }
        };
        let _ = writeln!(
            s,
            "Coverage: {ne}/{ni} instructions ({:.1}%), {nbc}/{nb} branches both ways ({:.1}%), {}/{} functions entered",
            ratio(ne, ni),
            ratio(nbc, nb),
            cov.iter().filter(|c| c.executed > 0).count(),
            cov.len()
        );
        let untested = self.untested_branches();
        if !untested.is_empty() {
            let _ = writeln!(s, "Branches not exercised both ways:");
            const SHOWN: usize = 40;
            for b in untested.iter().take(SHOWN) {
                let what = match (b.taken, b.not_taken) {
                    (0, 0) => "never reached".to_string(),
                    (0, n) => format!("never taken (fell through {n}x)"),
                    (n, _) => format!("always taken ({n}x)"),
                };
                let _ = writeln!(s, "  {:#010x} {}: {what}", b.addr, self.location(b.addr));
            }
            if untested.len() > SHOWN {
                let _ = writeln!(
                    s,
                    "  ... {} more (all of them are in the LCOV output)",
                    untested.len() - SHOWN
                );
            }
        }
        let never: Vec<String> = cov
            .iter()
            .filter(|c| c.executed == 0 && c.instructions > 0)
            .map(|c| c.func.name.clone())
            .collect();
        if !never.is_empty() {
            let _ = writeln!(s, "Functions never entered: {}", never.join(", "));
        }
        s
    }

    /// LCOV tracefile. Needs DWARF line info for line and branch records;
    /// without it only function records are written.
    pub fn to_lcov(&self, test_name: &str) -> String {
        // file -> line -> (max count, branches [(taken, not_taken)])
        type Lines = BTreeMap<u32, (u64, Vec<(u64, u64, bool)>)>;
        let mut files: BTreeMap<String, Lines> = BTreeMap::new();
        let mut funcs: BTreeMap<String, Vec<(u32, String, u64)>> = BTreeMap::new();
        for f in self.syms.functions() {
            let ins = self.syms.instructions(f);
            let Some((file, line)) = self.lines.lookup(f.start) else {
                continue;
            };
            let entry = self.p.pcs.get(&f.start).map_or(0, |s| s.count);
            funcs
                .entry(file.to_string())
                .or_default()
                .push((line, f.name.clone(), entry));
            let executed_fn = ins.iter().any(|(a, ..)| self.p.pcs.contains_key(a));
            for (a, op, _) in ins {
                let Some((file, line)) = self.lines.lookup(a) else {
                    continue;
                };
                let s = self.p.pcs.get(&a).copied().unwrap_or_default();
                let e = files
                    .entry(file.to_string())
                    .or_default()
                    .entry(line)
                    .or_insert((0, Vec::new()));
                e.0 = e.0.max(s.count);
                if matches!(op, DecodedOp::Branch { .. }) {
                    e.1.push((s.taken, s.not_taken, executed_fn && s.count > 0));
                }
            }
        }
        let mut out = String::new();
        let names: std::collections::BTreeSet<&String> = files.keys().chain(funcs.keys()).collect();
        for file in names {
            let _ = writeln!(out, "TN:{test_name}\nSF:{file}");
            let fl = funcs.get(file).map(Vec::as_slice).unwrap_or(&[]);
            for (line, name, _) in fl {
                let _ = writeln!(out, "FN:{line},{name}");
            }
            for (_, name, n) in fl {
                let _ = writeln!(out, "FNDA:{n},{name}");
            }
            let _ = writeln!(
                out,
                "FNF:{}\nFNH:{}",
                fl.len(),
                fl.iter().filter(|f| f.2 > 0).count()
            );
            let lines = files.get(file);
            let (mut brf, mut brh) = (0, 0);
            if let Some(lines) = lines {
                for (line, (_, brs)) in lines {
                    for (block, &(t, nt, reached)) in brs.iter().enumerate() {
                        for (branch, n) in [(0, t), (1, nt)] {
                            brf += 1;
                            if n > 0 {
                                brh += 1;
                            }
                            let v = if reached {
                                n.to_string()
                            } else {
                                "-".to_string()
                            };
                            let _ = writeln!(out, "BRDA:{line},{block},{branch},{v}");
                        }
                    }
                }
            }
            let _ = writeln!(out, "BRF:{brf}\nBRH:{brh}");
            if let Some(lines) = lines {
                for (line, (n, _)) in lines {
                    let _ = writeln!(out, "DA:{line},{n}");
                }
                let _ = writeln!(
                    out,
                    "LF:{}\nLH:{}",
                    lines.len(),
                    lines.values().filter(|l| l.0 > 0).count()
                );
            }
            out.push_str("end_of_record\n");
        }
        out
    }
}
