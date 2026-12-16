//! `embsim`: run bare-metal RV32IMC ELF firmware on the reference board.

use clap::{Parser, Subcommand};
use embsim_cli::{inputs, link, load_elf, profile, run, web};
use embsim_core::{Machine, RunExit, SnapshotRing};
use embsim_debug::Debugger;
use embsim_peripherals::board::map::FAULT_BASE;
use embsim_peripherals::faults::FaultScript;
use embsim_peripherals::uart::StdoutBackend;
use embsim_peripherals::UartBackend;
use embsim_peripherals::{Board, BoardConfig, InputPlayer, InputTrace, Stimulus};
use std::io::Write;
use std::path::PathBuf;
use std::process::ExitCode;
use std::time::Duration;

#[derive(Parser)]
#[command(
    name = "embsim",
    version,
    about = "Deterministic RISC-V embedded system simulator"
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
#[allow(clippy::large_enum_variant)] // parsed once
enum Command {
    /// Load an ELF image and run it.
    Run(RunArgs),
    /// Run several boards in lockstep on one virtual clock, with UART0s
    /// linked in pairs. Fully deterministic.
    Mesh(MeshArgs),
    /// Coverage-guided fuzzing: random sensor/GPIO/UART inputs and injected
    /// brownouts, each run restarted from a snapshot. Crashes are saved as
    /// input traces + fault scripts that `embsim run` replays.
    Fuzz(FuzzArgs),
}

#[derive(clap::Args)]
struct FuzzArgs {
    /// Firmware ELF (reference board).
    elf: PathBuf,
    /// Number of runs.
    #[arg(long, default_value_t = 1000)]
    runs: u64,
    /// Cycles per run, from the start point.
    #[arg(long, default_value_t = 500_000)]
    budget: u64,
    /// Random seed: the same seed finds the same crashes in the same order.
    #[arg(long, default_value_t = 1)]
    seed: u64,
    /// Start every run at this cycle (default: power-on).
    #[arg(long, conflicts_with = "start_symbol")]
    start_cycle: Option<u64>,
    /// Start every run when execution first reaches this function.
    #[arg(long, value_name = "NAME")]
    start_symbol: Option<String>,
    /// Inputs and faults to use: accel, temp, gpio, uart, brownout,
    /// flash-brownout, bitflip (SRAM), or all.
    #[arg(long, default_value = "accel,temp,gpio,uart,brownout,flash-brownout")]
    mutate: String,
    /// UART0 output that marks a crash (repeatable; default: PANIC).
    #[arg(long = "crash-on", value_name = "TEXT")]
    crash_on: Vec<String>,
    /// Do not treat watchdog resets as crashes.
    #[arg(long)]
    allow_watchdog: bool,
    /// Do not treat exceptions as crashes (for firmware that handles them).
    #[arg(long)]
    allow_traps: bool,
    /// Keep crash reproducers as found instead of minimising them.
    #[arg(long)]
    no_minimize: bool,
    /// Directory for crash reproducers.
    #[arg(long, default_value = "fuzz-out")]
    out: PathBuf,
}

#[derive(clap::Args)]
struct MeshArgs {
    /// One ELF per board (board 0, 1, ...).
    #[arg(required = true, num_args = 1..)]
    elves: Vec<PathBuf>,
    /// Link UART0 of two boards, e.g. `--link 0-1` (repeatable). Default
    /// with exactly two boards: 0-1.
    #[arg(long = "link", value_name = "A-B")]
    links: Vec<String>,
    /// Cycles from a byte leaving one board to arriving at its peer (also
    /// the lockstep quantum).
    #[arg(long, default_value_t = embsim_peripherals::mesh::DEFAULT_LATENCY)]
    latency: u64,
    /// Stop after this many cycles of shared virtual time.
    #[arg(long, default_value_t = 100_000_000)]
    max_cycles: u64,
}

/// Writes a board's UART0 output to stdout, each line prefixed with `[n] `.
struct Prefixed {
    board: usize,
    line: Vec<u8>,
}

impl UartBackend for Prefixed {
    fn transmit(&mut self, byte: u8, _cycle: u64) {
        self.line.push(byte);
        if byte == b'\n' {
            let mut out = std::io::stdout().lock();
            let _ = write!(out, "[{}] ", self.board);
            let _ = out.write_all(&self.line);
            let _ = out.flush();
            self.line.clear();
        }
    }
}

#[derive(clap::Args)]
struct RunArgs {
    /// Bare-metal RV32IMC(A) ELF file.
    elf: PathBuf,
    /// Stop after this many virtual cycles.
    #[arg(long, default_value_t = 100_000_000)]
    max_cycles: u64,
    /// Print every executed instruction to stderr.
    #[arg(long)]
    trace: bool,
    /// Serve the firmware to GDB (remote serial protocol, with reverse
    /// execution) instead of running it.
    #[arg(long)]
    gdb: bool,
    /// GDB server port.
    #[arg(long, default_value_t = 3333, requires = "gdb")]
    gdb_port: u16,
    /// Open the firmware in the browser debugger (registers, memory,
    /// disassembly, UART output and a rewindable timeline) on
    /// http://127.0.0.1:PORT instead of running it.
    #[arg(long, conflicts_with_all = ["gdb", "trace", "uart_socket", "uart_listen", "input_stream", "profile", "lcov", "record_inputs"])]
    web: bool,
    /// Browser debugger port.
    #[arg(long, default_value_t = 8080, requires = "web")]
    web_port: u16,
    /// TOML fault-injection script (brownouts, bit flips).
    #[arg(long, value_name = "FILE.toml")]
    fault_script: Option<PathBuf>,
    /// Bridge UART0 to a Unix domain socket another embsim listens on
    /// (waits up to 10 s for it to appear).
    #[arg(long, value_name = "PATH", conflicts_with_all = ["uart_listen", "gdb", "trace"])]
    uart_socket: Option<PathBuf>,
    /// Bridge UART0 to a new Unix domain socket and wait for one peer.
    #[arg(long, value_name = "PATH", conflicts_with_all = ["gdb", "trace"])]
    uart_listen: Option<PathBuf>,
    /// With a UART socket: record every received chunk and its cycle.
    #[arg(long, value_name = "FILE")]
    uart_log: Option<PathBuf>,
    /// Feed UART0 RX from a log written by --uart-log (reproduces a linked
    /// run without its peer).
    #[arg(long, value_name = "FILE", conflicts_with_all = ["uart_socket", "uart_listen"])]
    uart_replay: Option<PathBuf>,
    /// Drive a GPIO input: `PIN=LEVEL@CYCLE`, e.g. `1=1@50000` presses a
    /// button on pin 1 at cycle 50000 (repeatable).
    #[arg(long = "gpio", value_name = "PIN=LEVEL@CYCLE")]
    gpio: Vec<String>,
    /// Replay an input trace: sensor readings, GPIO levels and UART0 bytes
    /// at virtual cycles (repeatable; written by --record-inputs or by hand).
    #[arg(long = "inputs", value_name = "FILE")]
    inputs: Vec<PathBuf>,
    /// Import a CSV log from a real sensor: `accel=FILE.csv` (time, x, y, z
    /// in mg) or `temp=FILE.csv` (time, millidegrees C). The first column
    /// header is cycle, time_s, time_ms or time_us (repeatable).
    #[arg(long = "inputs-csv", value_name = "SOURCE=FILE")]
    inputs_csv: Vec<String>,
    /// Feed live input lines (`accel 12 -40 1003`, `temp 21500`,
    /// `gpio 1 1`, optionally prefixed by a cycle) from FILE, a FIFO, or `-`
    /// for stdin, as the firmware runs. Use --record-inputs to keep them.
    #[arg(long, value_name = "FILE", conflicts_with_all = ["uart_socket", "uart_listen", "gdb", "trace"])]
    input_stream: Option<PathBuf>,
    /// Write every input the board received (from all the options above and
    /// a UART socket link) to an input trace that replays the run exactly.
    #[arg(long, value_name = "FILE", conflicts_with = "gdb")]
    record_inputs: Option<PathBuf>,
    /// Clock rate used to convert CSV timestamps to cycles, and to pace a
    /// live --input-stream against wall-clock time.
    #[arg(long, default_value_t = 10_000_000)]
    cpu_hz: u64,
    /// Profile the run: hot functions, instruction and branch coverage,
    /// branches never exercised both ways (report on stderr).
    #[arg(long, conflicts_with_all = ["gdb", "trace", "uart_socket", "uart_listen", "input_stream"])]
    profile: bool,
    /// Number of functions in the --profile report.
    #[arg(long, default_value_t = 15, value_name = "N")]
    profile_top: usize,
    /// Write coverage as an LCOV tracefile (for genhtml, IDEs, CI). Line and
    /// branch records need firmware built with -g.
    #[arg(long, value_name = "FILE", conflicts_with_all = ["gdb", "trace", "uart_socket", "uart_listen", "input_stream"])]
    lcov: Option<PathBuf>,
    /// With --input-stream: run as fast as possible instead of pacing
    /// virtual time to wall-clock time at --cpu-hz.
    #[arg(long, requires = "input_stream")]
    no_pace: bool,
}

fn parse_gpio(s: &str) -> Option<(u8, bool, u64)> {
    let (pin, rest) = s.split_once('=')?;
    let (level, at) = rest.split_once('@')?;
    let pin: u8 = pin.trim().parse().ok().filter(|p| *p < 32)?;
    let level = match level.trim() {
        "0" | "low" => false,
        "1" | "high" => true,
        _ => return None,
    };
    Some((pin, level, at.trim().replace('_', "").parse().ok()?))
}

/// Sends UART0 output to the socket and mirrors it on stdout.
struct Tee(Box<dyn UartBackend>);

impl UartBackend for Tee {
    fn transmit(&mut self, byte: u8, cycle: u64) {
        self.0.transmit(byte, cycle);
        StdoutBackend.transmit(byte, cycle);
    }
}

/// Exit codes: 0 = firmware halted (asleep in wfi with nothing left to wake it),
/// 2 = cycle limit reached, 3 = CPU lockup, 1 = usage/load error;
/// `fuzz`: 0 = no crash found, 4 = crashes found.
fn main() -> ExitCode {
    let result = match Cli::parse().command {
        Command::Run(args) => run_cmd(args),
        Command::Mesh(args) => mesh_cmd(args),
        Command::Fuzz(args) => fuzz_cmd(args),
    };
    match result {
        Ok(code) => code,
        Err(e) => {
            eprintln!("embsim: error: {e}");
            ExitCode::from(1)
        }
    }
}

fn run_cmd(args: RunArgs) -> Result<ExitCode, Box<dyn std::error::Error>> {
    let image =
        std::fs::read(&args.elf).map_err(|e| format!("cannot read {}: {e}", args.elf.display()))?;
    let linked = match (&args.uart_socket, &args.uart_listen) {
        (Some(p), _) => Some(
            link::connect(p, Duration::from_secs(10))
                .map_err(|e| format!("cannot connect to {}: {e}", p.display()))?,
        ),
        (None, Some(p)) => {
            eprintln!("[embsim] waiting for a peer on {}", p.display());
            Some(link::listen(p).map_err(|e| format!("cannot listen on {}: {e}", p.display()))?)
        }
        (None, None) => None,
    };
    let mut web_log = None;
    let (backend, mut uart_link): (Box<dyn UartBackend>, _) = match linked {
        Some(stream) => {
            let log: Option<Box<dyn Write + Send>> = match &args.uart_log {
                Some(p) => {
                    Some(Box::new(std::fs::File::create(p).map_err(|e| {
                        format!("cannot create {}: {e}", p.display())
                    })?))
                }
                None => None,
            };
            let (tx, rx) = link::UartLink::new(stream, log)?;
            (Box::new(Tee(tx)), Some(rx))
        }
        None if args.web => {
            let (rec, log) = web::UartRecorder::new(true);
            web_log = Some(log);
            (Box::new(rec), None)
        }
        None => (Box::new(StdoutBackend), None),
    };
    let mut machine = Board::build(BoardConfig {
        uart_backend: Some(backend),
        uart1_backend: Some(Box::new(StdoutBackend)),
        ..BoardConfig::default()
    })?;
    let loaded = load_elf(&mut machine, &image)?;
    eprintln!(
        "[embsim] loaded {} (entry {:#010x})",
        args.elf.display(),
        loaded.entry
    );
    if let Some(path) = &args.fault_script {
        let text = std::fs::read_to_string(path)
            .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        let script = FaultScript::from_toml(&text)?;
        script.install(&mut machine, FAULT_BASE)?;
        eprintln!(
            "[embsim] fault script {}: {} fault(s) armed",
            path.display(),
            script.faults.len()
        );
    }

    let mut trace = InputTrace::new();
    for g in &args.gpio {
        let (pin, level, at) =
            parse_gpio(g).ok_or_else(|| format!("bad --gpio {g:?}: expected PIN=LEVEL@CYCLE"))?;
        trace.push(at, Stimulus::Gpio { pin, level });
    }
    for path in &args.inputs {
        let text = std::fs::read_to_string(path)
            .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        let t = InputTrace::parse(&text).map_err(|e| format!("{}: {e}", path.display()))?;
        eprintln!("[embsim] inputs {}: {} event(s)", path.display(), t.len());
        trace.extend(t);
    }
    for spec in &args.inputs_csv {
        let (source, path) = spec
            .split_once('=')
            .ok_or_else(|| format!("bad --inputs-csv {spec:?}: expected SOURCE=FILE"))?;
        let text = std::fs::read_to_string(path).map_err(|e| format!("cannot read {path}: {e}"))?;
        let t = InputTrace::from_csv(source, &text, args.cpu_hz, 0)
            .map_err(|e| format!("{path}: {e}"))?;
        eprintln!("[embsim] {source} samples from {path}: {}", t.len());
        trace.extend(t);
    }
    let use_player =
        !trace.is_empty() || args.input_stream.is_some() || args.record_inputs.is_some();
    if use_player {
        InputPlayer::install(&mut machine, trace)?;
    }
    if let (Some(l), Some(_)) = (&mut uart_link, &args.record_inputs) {
        l.record();
    }

    if let Some(path) = &args.uart_replay {
        let file = std::fs::File::open(path)
            .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        let n = link::replay_log(&mut machine, std::io::BufReader::new(file))?;
        eprintln!("[embsim] UART replay {}: {n} chunk(s)", path.display());
    }

    if args.gdb {
        return serve_gdb(machine, args.gdb_port);
    }
    if let Some(log) = web_log {
        let title = args
            .elf
            .file_name()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default();
        let mut session = web::session(machine, &image, title, log);
        let listener = std::net::TcpListener::bind(("127.0.0.1", args.web_port))
            .map_err(|e| format!("cannot listen on 127.0.0.1:{}: {e}", args.web_port))?;
        eprintln!(
            "[embsim] debugger at http://{} (Ctrl-C to quit)",
            listener.local_addr()?
        );
        embsim_debug::web::serve(&listener, &mut session)?;
        return Ok(ExitCode::SUCCESS);
    }

    // Host wall-clock time is only used here, for the MIPS report; it never
    // influences simulation.
    let started = std::time::Instant::now();
    let stderr = std::io::stderr();
    let mut lock = stderr.lock();
    let mut profiler = (args.profile || args.lcov.is_some()).then(profile::Profiler::new);
    let report = if let Some(p) = &mut profiler {
        p.run(&mut machine, args.max_cycles)
    } else if let Some(path) = &args.input_stream {
        let src: Box<dyn std::io::BufRead + Send> = if path.as_os_str() == "-" {
            Box::new(std::io::BufReader::new(std::io::stdin()))
        } else {
            let f = std::fs::File::open(path)
                .map_err(|e| format!("cannot open {}: {e}", path.display()))?;
            Box::new(std::io::BufReader::new(f))
        };
        let mut live = inputs::LiveInputs::spawn(src);
        let r = inputs::run_live(
            &mut machine,
            &mut live,
            inputs::LiveOptions {
                max_cycles: args.max_cycles,
                slice: link::DEFAULT_SLICE,
                pace_hz: (!args.no_pace).then_some(args.cpu_hz),
                idle_timeout: Duration::from_secs(30),
            },
        )?;
        eprintln!("[embsim] input stream: {} event(s)", live.received());
        r
    } else if let Some(l) = &mut uart_link {
        link::run_linked(
            &mut machine,
            l,
            args.max_cycles,
            link::DEFAULT_SLICE,
            Duration::from_secs(30),
        )?
    } else {
        run(
            &mut machine,
            args.max_cycles,
            if args.trace {
                Some(&mut lock as &mut dyn Write)
            } else {
                None
            },
        )?
    };
    drop(lock);
    std::io::stdout().flush()?;
    let secs = started.elapsed().as_secs_f64();
    if let Some(p) = &profiler {
        let syms = profile::Symbols::from_elf(&image)?;
        let lines = profile::LineTable::from_elf(&image)?;
        let r = p.report(&syms, &lines);
        if args.profile {
            eprint!("{}", r.to_text(args.profile_top));
        }
        if let Some(path) = &args.lcov {
            let name: String = args
                .elf
                .file_stem()
                .map(|s| s.to_string_lossy().into_owned())
                .unwrap_or_default()
                .chars()
                .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
                .collect();
            std::fs::write(path, r.to_lcov(&name))
                .map_err(|e| format!("cannot write {}: {e}", path.display()))?;
            eprintln!("[embsim] coverage written to {}", path.display());
        }
    }
    if let Some(path) = &args.record_inputs {
        let mut rec = machine
            .bus
            .device_mut::<InputPlayer>()
            .map(|p| p.trace().clone())
            .unwrap_or_default();
        if let Some(l) = &uart_link {
            for (at, bytes) in l.delivered() {
                rec.push(*at, Stimulus::Uart0(bytes.clone()));
            }
        }
        std::fs::write(path, rec.to_text())
            .map_err(|e| format!("cannot write {}: {e}", path.display()))?;
        eprintln!(
            "[embsim] recorded {} input event(s) to {}",
            rec.len(),
            path.display()
        );
    }
    let mips = if secs > 0.0 {
        report.instret as f64 / secs / 1e6
    } else {
        0.0
    };

    let (what, code) = match report.exit {
        RunExit::WfiHalt { pc } => (
            format!("halted (asleep in wfi, nothing left to wake it) at {pc:#010x}"),
            0,
        ),
        RunExit::CycleLimit => ("cycle limit reached".to_string(), 2),
        RunExit::Lockup { pc, cause } => (format!("LOCKUP at {pc:#010x}: {cause}"), 3),
    };
    let stats = machine.stats();
    eprintln!(
        "[embsim] {what}; {} cycles, {} instructions, {mips:.1} MIPS (host)",
        report.cycles, report.instret
    );
    if stats.cold_resets > 0 {
        eprintln!(
            "[embsim] resets: {} ({} brownout, {} watchdog)",
            stats.cold_resets, stats.brownouts, stats.watchdog_resets
        );
    }
    Ok(ExitCode::from(code))
}

/// Wait for one GDB client on 127.0.0.1:`port` and serve it until it
/// detaches.
fn serve_gdb(machine: Machine, port: u16) -> Result<ExitCode, Box<dyn std::error::Error>> {
    let mut dbg = Debugger::new(
        machine,
        SnapshotRing::DEFAULT_INTERVAL,
        SnapshotRing::DEFAULT_CAPACITY,
    );
    let listener = embsim_debug::server::bind(("127.0.0.1", port))
        .map_err(|e| format!("cannot listen on 127.0.0.1:{port}: {e}"))?;
    eprintln!(
        "[embsim] GDB server listening on {}; connect with: target remote :{port}",
        listener.local_addr()?
    );
    embsim_debug::server::serve(&listener, &mut dbg)?;
    std::io::stdout().flush()?;
    eprintln!(
        "[embsim] GDB client detached at cycle {}",
        dbg.machine.cycles()
    );
    Ok(ExitCode::SUCCESS)
}

fn mesh_cmd(args: MeshArgs) -> Result<ExitCode, Box<dyn std::error::Error>> {
    use embsim_peripherals::mesh::{tap, Mesh};
    let mut mesh = Mesh::new(args.latency);
    for (i, path) in args.elves.iter().enumerate() {
        let image =
            std::fs::read(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        let (log, backend) = tap(Some(Box::new(Prefixed {
            board: i,
            line: Vec::new(),
        })));
        let mut m = Board::build(BoardConfig {
            uart_backend: Some(backend),
            ..BoardConfig::default()
        })?;
        load_elf(&mut m, &image)?;
        mesh.add(m, log);
        eprintln!("[embsim] board {i}: {}", path.display());
    }
    let links: Vec<String> = if args.links.is_empty() && args.elves.len() == 2 {
        vec!["0-1".into()]
    } else {
        args.links
    };
    for l in &links {
        let parse = || -> Option<(usize, usize)> {
            let (a, b) = l.split_once('-')?;
            Some((a.trim().parse().ok()?, b.trim().parse().ok()?))
        };
        let (a, b) = parse().ok_or_else(|| format!("bad --link {l:?}: expected A-B"))?;
        mesh.link(a, b)?;
        eprintln!("[embsim] link {a} <-> {b} ({} cycles)", args.latency);
    }
    let report = mesh.run(args.max_cycles);
    std::io::stdout().flush()?;
    let mut code = 0;
    for (i, e) in report.exits.iter().enumerate() {
        let what = match e {
            RunExit::WfiHalt { pc } => format!("halted at {pc:#010x}"),
            RunExit::CycleLimit => {
                code = code.max(2);
                "cycle limit reached".into()
            }
            RunExit::Lockup { pc, cause } => {
                code = 3;
                format!("LOCKUP at {pc:#010x}: {cause}")
            }
        };
        let cycles = mesh.board(i).map_or(0, |m| m.cycles());
        eprintln!("[embsim] board {i}: {what} ({cycles} cycles)");
    }
    eprintln!(
        "[embsim] mesh: {} cycles of shared time, {} bytes over links",
        report.cycles, report.bytes
    );
    Ok(ExitCode::from(code))
}

fn fuzz_cmd(args: FuzzArgs) -> Result<ExitCode, Box<dyn std::error::Error>> {
    use embsim_cli::fuzz::{reproduce, FuzzConfig, Fuzzer, Mutators, Start};
    let image =
        std::fs::read(&args.elf).map_err(|e| format!("cannot read {}: {e}", args.elf.display()))?;
    let build = || -> Result<Machine, Box<dyn std::error::Error>> {
        let mut m = Board::build(BoardConfig {
            capture_uart: true,
            ..BoardConfig::default()
        })?;
        load_elf(&mut m, &image)?;
        Ok(m)
    };
    let start = match (&args.start_symbol, args.start_cycle) {
        (Some(name), _) => {
            let syms = profile::Symbols::from_elf(&image)?;
            let f = syms
                .functions()
                .iter()
                .find(|f| &f.name == name)
                .ok_or_else(|| format!("no function named {name:?} in the ELF"))?;
            Start::Pc(f.start)
        }
        (None, c) => Start::Cycle(c.unwrap_or(0)),
    };
    let cfg = FuzzConfig {
        budget: args.budget,
        seed: args.seed,
        start,
        mutators: Mutators::parse(&args.mutate)?,
        crash_on: if args.crash_on.is_empty() {
            vec!["PANIC".into()]
        } else {
            args.crash_on.clone()
        },
        watchdog_is_crash: !args.allow_watchdog,
        traps_are_crashes: !args.allow_traps,
        minimize: !args.no_minimize,
        text: profile::Symbols::from_elf(&image).ok().and_then(|s| {
            let lo = s.functions().iter().map(|f| f.start).min()?;
            let hi = s.functions().iter().map(|f| f.end).max()?;
            Some((lo, hi))
        }),
    };
    let syms = profile::Symbols::from_elf(&image).unwrap_or_default();
    let mut fz = Fuzzer::new(build()?, cfg.clone())?;
    let (from, to) = (fz.start_cycle(), fz.end_cycle());
    eprintln!(
        "[fuzz] {}: runs {from}..{to} cycles from a snapshot, seed {}",
        args.elf.display(),
        args.seed
    );
    std::fs::create_dir_all(&args.out)
        .map_err(|e| format!("cannot create {}: {e}", args.out.display()))?;
    let started = std::time::Instant::now();
    let mut saved = 0usize;
    let stem = args
        .elf
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "fw".into());
    let report_new =
        |fz: &mut Fuzzer, saved: &mut usize| -> Result<(), Box<dyn std::error::Error>> {
            // Crashes are kept sorted by signature; save any not yet on disk.
            for c in fz.crashes().cloned().collect::<Vec<_>>() {
                let base = args.out.join(format!("{stem}-crash-{}", c.found_at_run));
                let inputs = base.with_extension("inputs");
                if inputs.exists() {
                    continue;
                }
                let faults = base.with_extension("toml");
                std::fs::write(&inputs, c.case.inputs.to_text())?;
                std::fs::write(&faults, c.case.fault_script().to_toml())?;
                let again = reproduce(build()?, &c.case, to, &cfg)?;
                let ok = again.as_ref() == Some(&c.kind);
                let place = match c.kind {
                    embsim_cli::fuzz::CrashKind::Trap { from: Some(f), .. } => {
                        format!(" [jump from {}]", syms.describe(f))
                    }
                    embsim_cli::fuzz::CrashKind::Trap { pc, .. }
                    | embsim_cli::fuzz::CrashKind::Lockup { pc, .. } => {
                        format!(" [in {}]", syms.describe(pc))
                    }
                    _ => String::new(),
                };
                eprintln!(
                    "[fuzz] run {}: CRASH {}{place} ({} input(s), {} fault(s)){}",
                    c.found_at_run,
                    c.kind.signature(),
                    c.case.inputs.len(),
                    c.case.faults.len(),
                    if ok {
                        ""
                    } else {
                        " [did not reproduce from power-on]"
                    }
                );
                eprintln!(
                "[fuzz]   reproduce: embsim run {} --inputs {} --fault-script {} --max-cycles {to}",
                args.elf.display(),
                inputs.display(),
                faults.display()
            );
                *saved += 1;
            }
            Ok(())
        };
    report_new(&mut fz, &mut saved)?;
    for i in 1..=args.runs {
        if fz.step().is_some() {
            report_new(&mut fz, &mut saved)?;
        }
        if i % 250 == 0 || i == args.runs {
            let st = fz.stats();
            let secs = started.elapsed().as_secs_f64().max(1e-9);
            eprintln!(
                "[fuzz] {i} runs: {} edges, corpus {}, {} crash(es), {:.0} runs/s",
                st.edges,
                st.corpus,
                st.crashes,
                i as f64 / secs
            );
        }
    }
    let n = fz.stats().crashes;
    eprintln!(
        "[fuzz] done: {n} distinct crash(es); reproducers in {}",
        args.out.display()
    );
    Ok(ExitCode::from(if n > 0 { 4 } else { 0 }))
}
