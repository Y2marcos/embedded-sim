//! Browser front end: registers, memory, disassembly, UART output and a
//! timeline you can scrub back and forth, served over HTTP on localhost.
//!
//! [`WebSession`] wraps a [`Debugger`] (so it shares the snapshot ring,
//! breakpoints and reverse execution with the GDB server) and records what
//! happened along the explored timeline: traps, interrupts, resets, host
//! interventions and UART output. [`serve`] answers a small JSON API and
//! serves a single self-contained page (no external assets):
//!
//! | Request | Effect |
//! |---------|--------|
//! | `GET /` | the page |
//! | `GET /api/state` | registers, CSRs, disassembly around pc, timeline, UART output |
//! | `GET /api/mem?addr=A&len=N` | memory bytes (side-effect free; `null` where unreadable) |
//! | `GET /api/symbols` | function symbols |
//! | `POST /api/step?n=N` | step N instructions forward |
//! | `POST /api/back?n=N` | step N instructions backward |
//! | `POST /api/continue?ms=T` | run until a breakpoint, halt, or T ms of host time |
//! | `POST /api/reverse` | run backward to the previous breakpoint |
//! | `POST /api/seek?cycle=C` | jump to cycle C (backward or forward) |
//! | `POST /api/break?addr=A&set=1` | set (`set=0`: clear) a breakpoint |
//! | `POST /api/brownout` | cut power now (becomes part of the timeline) |
//!
//! Every `POST` answers with the new state. Numbers may be given in decimal
//! or `0x` hex. The server binds to the address it is given; use localhost.
//! Requests whose `Host` is not a loopback name are refused (so a web page
//! cannot reach the server through DNS rebinding), and `POST`s must carry
//! an `X-Embsim` header, which a cross-site form or `fetch` cannot add
//! without a CORS preflight that this server never approves.

use crate::debugger::{Debugger, Intervention, Stop};
use embsim_core::decode::{freg_name, reg_name, DecodedOp};
use embsim_core::trap::interrupt;
use embsim_core::{Cpu, Machine, StepOutcome};
use serde_json::{json, Value};
use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// The page.
pub const INDEX_HTML: &str = include_str!("web/index.html");

/// Events kept for the timeline (older ones beyond this are dropped).
pub const MAX_EVENTS: usize = 20_000;

/// UART bytes as first transmitted, with their cycles. Shared with a
/// [`embsim_core`]-side UART backend that pushes into it; host backends are
/// not rewound, so every byte appears once, at its first emission.
pub type UartLog = Arc<Mutex<Vec<(u64, u8)>>>;

/// One thing that happened on the explored timeline.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Event {
    /// Virtual cycle.
    pub cycle: u64,
    /// `trap`, `irq`, `reset`, `uart` or `host`.
    pub kind: &'static str,
    /// Description.
    pub text: String,
}

/// A function symbol: `(start, end, name)`.
pub type Symbol = (u32, u32, String);

/// Debugger + timeline bookkeeping for the web front end.
pub struct WebSession {
    /// The debugger.
    pub dbg: Debugger,
    /// Firmware name shown in the page.
    pub title: String,
    symbols: Vec<Symbol>,
    uart: Option<UartLog>,
    events: Vec<Event>,
    /// Furthest cycle explored so far.
    explored: u64,
    resets_seen: u64,
}

fn irq_name(cause: u32) -> &'static str {
    match cause {
        interrupt::MACHINE_SOFTWARE => "software",
        interrupt::MACHINE_TIMER => "timer",
        interrupt::MACHINE_EXTERNAL => "external",
        _ => "other",
    }
}

fn stop_name(s: Stop) -> &'static str {
    match s {
        Stop::Attached => "attached",
        Stop::Step => "step",
        Stop::Breakpoint => "breakpoint",
        Stop::Watch { .. } => "watchpoint",
        Stop::Halted => "halted",
        Stop::Lockup => "lockup",
        Stop::Interrupted => "paused",
        Stop::HistoryBegin => "history start",
        Stop::CycleReached => "paused",
    }
}

fn parse_num(s: &str) -> Option<u64> {
    let s = s.trim().replace('_', "");
    match s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        Some(h) => u64::from_str_radix(h, 16).ok(),
        None => s.parse().ok(),
    }
}

impl WebSession {
    /// Wrap `dbg`. `symbols` name code addresses; `uart`, if given, is the
    /// log a UART0 backend writes to.
    pub fn new(
        dbg: Debugger,
        title: String,
        mut symbols: Vec<Symbol>,
        uart: Option<UartLog>,
    ) -> Self {
        symbols.sort_by_key(|s| s.0);
        let explored = dbg.machine.cycles();
        let resets_seen = dbg.machine.stats().cold_resets;
        Self {
            dbg,
            title,
            symbols,
            uart,
            events: Vec::new(),
            explored,
            resets_seen,
        }
    }

    /// Recorded events, in cycle order.
    pub fn events(&self) -> &[Event] {
        &self.events
    }

    fn symbol(&self, addr: u32) -> Option<&Symbol> {
        let i = self.symbols.partition_point(|s| s.0 <= addr);
        let s = self.symbols.get(i.checked_sub(1)?)?;
        (addr < s.1).then_some(s)
    }

    /// `name+0xoff`, or `None` outside known functions.
    pub fn describe(&self, addr: u32) -> Option<String> {
        self.symbol(addr).map(|s| {
            if s.0 == addr {
                s.2.clone()
            } else {
                format!("{}+{:#x}", s.2, addr - s.0)
            }
        })
    }

    fn push_event(events: &mut Vec<Event>, e: Event) {
        if events.len() >= MAX_EVENTS {
            // Keep traps, resets and host actions; drop the oldest interrupt.
            if let Some(i) = events.iter().position(|e| e.kind == "irq") {
                events.remove(i);
            } else {
                return;
            }
        }
        events.push(e);
    }

    /// Run the debugger forward with `f`, recording events past the
    /// explored frontier.
    fn forward(
        &mut self,
        f: impl FnOnce(&mut Debugger, &mut dyn FnMut(&Machine, StepOutcome)) -> Stop,
    ) -> Stop {
        let frontier = self.explored;
        let mut events = std::mem::take(&mut self.events);
        let mut resets = self.resets_seen;
        let stop = {
            let mut obs = |m: &Machine, out: StepOutcome| {
                let now = m.cycles();
                if now <= frontier {
                    return;
                }
                match out {
                    StepOutcome::Trapped(e) => Self::push_event(
                        &mut events,
                        Event {
                            cycle: now,
                            kind: "trap",
                            text: e.to_string(),
                        },
                    ),
                    StepOutcome::Interrupt(c) => Self::push_event(
                        &mut events,
                        Event {
                            cycle: now,
                            kind: "irq",
                            text: format!("{} interrupt", irq_name(c)),
                        },
                    ),
                    StepOutcome::Lockup(e) => Self::push_event(
                        &mut events,
                        Event {
                            cycle: now,
                            kind: "trap",
                            text: format!("lockup: {e}"),
                        },
                    ),
                    _ => {}
                }
                let s = m.stats();
                if s.cold_resets > resets {
                    resets = s.cold_resets;
                    Self::push_event(
                        &mut events,
                        Event {
                            cycle: now,
                            kind: "reset",
                            text: format!(
                                "reset ({} brownout, {} watchdog so far)",
                                s.brownouts, s.watchdog_resets
                            ),
                        },
                    );
                }
            };
            f(&mut self.dbg, &mut obs)
        };
        self.events = events;
        self.resets_seen = self.resets_seen.max(resets);
        self.explored = self.explored.max(self.dbg.machine.cycles());
        stop
    }

    /// Step `n` instructions forward.
    pub fn step(&mut self, n: u64) -> Stop {
        let mut stop = Stop::Step;
        for _ in 0..n.max(1) {
            stop = self.forward(|d, obs| d.resume_observed(true, None, &mut || false, obs));
            if stop != Stop::Step {
                break;
            }
        }
        stop
    }

    /// Run until a breakpoint, halt or lockup, or `budget` of host time.
    pub fn cont(&mut self, budget: Duration) -> Stop {
        let started = Instant::now();
        self.forward(|d, obs| {
            d.resume_observed(false, None, &mut || started.elapsed() >= budget, obs)
        })
    }

    /// Jump to `cycle`.
    pub fn seek(&mut self, cycle: u64) -> Result<u64, String> {
        if cycle <= self.dbg.machine.cycles() {
            return self.dbg.seek_cycle(cycle);
        }
        let mut stop = Stop::Attached;
        self.forward(|d, obs| {
            let saved: Vec<u32> = d.breakpoints().collect();
            for b in &saved {
                d.remove_breakpoint(*b);
            }
            stop = d.resume_observed(false, Some(cycle), &mut || false, obs);
            for b in saved {
                d.add_breakpoint(b);
            }
            stop
        });
        Ok(self.dbg.machine.cycles())
    }

    /// Cut power now.
    pub fn brownout(&mut self) {
        let cycle = self.dbg.machine.cycles();
        self.dbg.intervene(Intervention::Brownout);
        self.events.retain(|e| e.cycle <= cycle);
        self.explored = cycle;
        if let Some(u) = &self.uart {
            if let Ok(mut log) = u.lock() {
                log.retain(|(c, _)| *c <= cycle);
            }
        }
        Self::push_event(
            &mut self.events,
            Event {
                cycle,
                kind: "host",
                text: "brownout injected".into(),
            },
        );
        self.resets_seen = self.dbg.machine.stats().cold_resets;
    }

    fn disassembly(&mut self) -> Vec<Value> {
        let pc = self.dbg.machine.cpu.pc;
        let bps: Vec<u32> = self.dbg.breakpoints().collect();
        let start = self.symbol(pc).map_or(pc, |s| s.0);
        // Linear sweep from the function start finds instruction boundaries.
        let mut addrs = Vec::new();
        let mut a = start;
        let bus = &mut self.dbg.machine.bus;
        while a <= pc.saturating_add(96) && addrs.len() < 4096 {
            match Cpu::peek_instruction(bus, a) {
                Some((op, len)) => {
                    addrs.push((a, op, len));
                    a = a.wrapping_add(len);
                }
                None => break,
            }
        }
        if !addrs.iter().any(|(x, ..)| *x == pc) {
            // pc not on a sweep boundary (or unreadable code): start at pc.
            addrs.clear();
            let mut a = pc;
            for _ in 0..32 {
                match Cpu::peek_instruction(&mut self.dbg.machine.bus, a) {
                    Some((op, len)) => {
                        addrs.push((a, op, len));
                        a = a.wrapping_add(len);
                    }
                    None => break,
                }
            }
        }
        let at = addrs.iter().position(|(x, ..)| *x == pc).unwrap_or(0);
        let lo = at.saturating_sub(10);
        let hi = (at + 22).min(addrs.len());
        addrs[lo..hi]
            .iter()
            .map(|&(addr, op, len)| {
                let target = match op {
                    DecodedOp::Jal { imm, .. } | DecodedOp::Branch { imm, .. } => {
                        Some(addr.wrapping_add(imm as u32))
                    }
                    _ => None,
                };
                let sym = self
                    .symbol(addr)
                    .filter(|s| s.0 == addr)
                    .map(|s| s.2.clone());
                json!({
                    "addr": addr,
                    "len": len,
                    "text": op.to_string(),
                    "target": target,
                    "target_sym": target.and_then(|t| self.describe(t)),
                    "label": sym,
                    "bp": bps.contains(&addr),
                    "cur": addr == pc,
                })
            })
            .collect()
    }

    /// The JSON state the page renders.
    pub fn state(&mut self) -> Value {
        let disasm = self.disassembly();
        let m = &self.dbg.machine;
        let c = &m.cpu.csrs;
        let now = m.cycles();
        let stats = m.stats();
        let uart: String = self
            .uart
            .as_ref()
            .and_then(|u| {
                u.lock().ok().map(|l| {
                    l.iter()
                        .filter(|(cy, _)| *cy <= now)
                        .map(|(_, b)| *b)
                        .collect::<Vec<u8>>()
                })
            })
            .map(|b| String::from_utf8_lossy(&b).into_owned())
            .unwrap_or_default();
        let mut events: Vec<Value> = self
            .events
            .iter()
            .map(|e| json!({"cycle": e.cycle, "kind": e.kind, "text": e.text}))
            .collect();
        if let Some(u) = &self.uart {
            if let Ok(log) = u.lock() {
                let mut line = Vec::new();
                for &(cy, b) in log.iter() {
                    if b == b'\n' {
                        events.push(json!({
                            "cycle": cy,
                            "kind": "uart",
                            "text": String::from_utf8_lossy(&line).into_owned(),
                        }));
                        line.clear();
                    } else if line.len() < 120 {
                        line.push(b);
                    }
                }
            }
        }
        let history_start = self
            .dbg
            .snapshots()
            .iter()
            .map(|s| s.cycles())
            .next()
            .unwrap_or(0);
        let snapshots: Vec<u64> = self.dbg.snapshots().iter().map(|s| s.cycles()).collect();
        let fregs: Vec<String> = m.cpu.fregs().iter().map(|v| format!("{v:016x}")).collect();
        let fp_names: Vec<&str> = (0..32).map(freg_name).collect();
        let x_names: Vec<&str> = (0..32).map(reg_name).collect();
        let status = match self.dbg.last_stop() {
            Stop::Halted => "halted",
            Stop::Lockup => "lockup",
            _ if m.is_sleeping() => "sleeping",
            _ => "paused",
        };
        json!({
            "title": self.title,
            "status": status,
            "stop": stop_name(self.dbg.last_stop()),
            "pc": m.cpu.pc,
            "where": self.describe(m.cpu.pc),
            "cycle": now,
            "steps": m.steps(),
            "regs": m.cpu.regs().to_vec(),
            "reg_names": x_names,
            "fregs": fregs,
            "freg_names": fp_names,
            "fpu": c.fpu_enabled(),
            "csrs": [
                ["mstatus", c.read(embsim_core::csr::addr::MSTATUS).unwrap_or(c.mstatus)],
                ["mie", c.mie], ["mip", c.mip], ["mtvec", c.mtvec],
                ["mepc", c.mepc], ["mcause", c.mcause], ["mtval", c.mtval],
                ["mscratch", c.mscratch], ["fcsr", c.fcsr],
            ],
            "stats": {
                "retired": stats.retired, "traps": stats.traps,
                "irqs": stats.software_irqs + stats.timer_irqs + stats.external_irqs,
                "resets": stats.cold_resets, "sleep_cycles": stats.sleep_cycles,
            },
            "disasm": disasm,
            "breakpoints": self.dbg.breakpoints().collect::<Vec<u32>>(),
            "timeline": {
                "start": history_start,
                "end": self.explored.max(now),
                "snapshots": snapshots,
                "events": events,
            },
            "uart": uart,
        })
    }

    /// Up to `len` bytes at `addr` (`null` where unreadable).
    pub fn memory(&mut self, addr: u32, len: u32) -> Value {
        let len = len.min(4096);
        let bytes: Vec<Option<u8>> = (0..len)
            .map(|i| self.dbg.machine.bus.peek(addr.wrapping_add(i)))
            .collect();
        json!({ "addr": addr, "bytes": bytes })
    }

    /// Answer one API request: `(status, content type, body)`.
    pub fn handle(&mut self, method: &str, path: &str) -> (u16, &'static str, String) {
        let (route, query) = path.split_once('?').unwrap_or((path, ""));
        let arg = |k: &str| {
            query
                .split('&')
                .filter_map(|kv| kv.split_once('='))
                .find(|(key, _)| *key == k)
                .and_then(|(_, v)| parse_num(v))
        };
        let ok = |v: Value| (200, "application/json", v.to_string());
        let bad = |msg: &str| (400, "application/json", json!({ "error": msg }).to_string());
        match (method, route) {
            ("GET", "/") | ("GET", "/index.html") => {
                (200, "text/html; charset=utf-8", INDEX_HTML.to_string())
            }
            ("GET", "/api/state") => ok(self.state()),
            ("GET", "/api/symbols") => ok(Value::Array(
                self.symbols
                    .iter()
                    .map(|(s, e, n)| json!({"name": n, "start": s, "end": e}))
                    .collect(),
            )),
            ("GET", "/api/mem") => match (arg("addr"), arg("len")) {
                (Some(a), l) => ok(self.memory(a as u32, l.unwrap_or(256) as u32)),
                _ => bad("need addr"),
            },
            ("POST", "/api/step") => {
                self.step(arg("n").unwrap_or(1).min(100_000));
                ok(self.state())
            }
            ("POST", "/api/back") => {
                for _ in 0..arg("n").unwrap_or(1).min(10_000) {
                    if self.dbg.reverse_step() == Stop::HistoryBegin {
                        break;
                    }
                }
                ok(self.state())
            }
            ("POST", "/api/continue") => {
                let ms = arg("ms").unwrap_or(1000).clamp(10, 10_000);
                self.cont(Duration::from_millis(ms));
                ok(self.state())
            }
            ("POST", "/api/reverse") => {
                self.dbg.reverse_continue();
                ok(self.state())
            }
            ("POST", "/api/seek") => match arg("cycle") {
                Some(c) => match self.seek(c) {
                    Ok(_) => ok(self.state()),
                    Err(e) => bad(&e),
                },
                None => bad("need cycle"),
            },
            ("POST", "/api/break") => match arg("addr") {
                Some(a) => {
                    if arg("set").unwrap_or(1) != 0 {
                        self.dbg.add_breakpoint(a as u32);
                    } else {
                        self.dbg.remove_breakpoint(a as u32);
                    }
                    ok(self.state())
                }
                None => bad("need addr"),
            },
            ("POST", "/api/brownout") => {
                self.brownout();
                ok(self.state())
            }
            _ => (
                404,
                "application/json",
                json!({"error": "not found"}).to_string(),
            ),
        }
    }
}

fn reason(code: u16) -> &'static str {
    match code {
        200 => "OK",
        400 => "Bad Request",
        403 => "Forbidden",
        404 => "Not Found",
        _ => "Error",
    }
}

/// `localhost`, `127.x.x.x` or `[::1]`, with or without a port.
pub fn is_loopback_host(h: &str) -> bool {
    let name = if let Some(rest) = h.strip_prefix('[') {
        rest.split(']').next().unwrap_or("")
    } else {
        h.rsplit_once(':').map_or(h, |(n, _)| n)
    };
    name.eq_ignore_ascii_case("localhost")
        || name == "::1"
        || name
            .parse::<std::net::Ipv4Addr>()
            .is_ok_and(|a| a.is_loopback())
}

/// Serve one HTTP/1.1 request on `stream` (then close it).
pub fn serve_one(stream: TcpStream, s: &mut WebSession) -> io::Result<()> {
    stream.set_read_timeout(Some(Duration::from_secs(10)))?;
    let mut r = BufReader::new(stream.try_clone()?);
    let mut line = String::new();
    r.read_line(&mut line)?;
    let mut parts = line.split_whitespace();
    let (method, path) = (parts.next().unwrap_or(""), parts.next().unwrap_or("/"));
    let mut len = 0usize;
    let mut host_ok = false;
    let mut marked = false;
    loop {
        let mut h = String::new();
        if r.read_line(&mut h)? == 0 || h.trim().is_empty() {
            break;
        }
        if let Some((k, v)) = h.split_once(':') {
            if k.eq_ignore_ascii_case("content-length") {
                len = v.trim().parse().unwrap_or(0);
            } else if k.eq_ignore_ascii_case("host") {
                host_ok = is_loopback_host(v.trim());
            } else if k.eq_ignore_ascii_case("x-embsim") {
                marked = true;
            }
        }
    }
    // Bodies are not used; drain them.
    let mut sink = vec![0; len.min(1 << 16)];
    r.read_exact(&mut sink)?;
    let (code, ctype, body) = if !host_ok {
        (403, "text/plain", "forbidden host".to_string())
    } else if method != "GET" && !marked {
        (403, "text/plain", "missing X-Embsim header".to_string())
    } else {
        s.handle(method, path)
    };
    let mut w = stream;
    write!(
        w,
        "HTTP/1.1 {code} {}\r\nContent-Type: {ctype}\r\nContent-Length: {}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",
        reason(code),
        body.len()
    )?;
    w.write_all(body.as_bytes())?;
    w.flush()
}

/// Serve requests forever (one at a time).
pub fn serve(listener: &TcpListener, s: &mut WebSession) -> io::Result<()> {
    for stream in listener.incoming() {
        // A client hanging up mid-request must not stop the server.
        let _ = serve_one(stream?, s);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn loopback_hosts() {
        for h in [
            "localhost",
            "localhost:8080",
            "127.0.0.1",
            "127.0.0.1:80",
            "[::1]:8080",
            "LOCALHOST",
        ] {
            assert!(is_loopback_host(h), "{h}");
        }
        for h in [
            "",
            "example.com",
            "evil.localhost.example:8080",
            "10.0.0.1:8080",
            "[::2]",
        ] {
            assert!(!is_loopback_host(h), "{h}");
        }
    }

    #[test]
    fn numbers() {
        assert_eq!(parse_num("0x10"), Some(16));
        assert_eq!(parse_num("1_000"), Some(1000));
        assert_eq!(parse_num("zz"), None);
    }
}
