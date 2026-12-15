//! `embsim`: run bare-metal RV32IMC ELF firmware on the reference board.

use clap::{Parser, Subcommand};
use sim_cli::{load_elf, run};
use sim_core::{Machine, RunExit, SnapshotRing};
use sim_debug::Debugger;
use sim_peripherals::board::map::FAULT_BASE;
use sim_peripherals::faults::FaultScript;
use sim_peripherals::uart::StdoutBackend;
use sim_peripherals::{Board, BoardConfig};
use std::io::Write;
use std::path::PathBuf;
use std::process::ExitCode;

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
enum Command {
    /// Load an ELF image and run it.
    Run(RunArgs),
}

#[derive(clap::Args)]
struct RunArgs {
    /// Bare-metal RV32IMC ELF file.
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
    /// TOML fault-injection script (brownouts, bit flips).
    #[arg(long, value_name = "FILE.toml")]
    fault_script: Option<PathBuf>,
}

/// Exit codes: 0 = firmware halted (asleep in wfi with nothing left to wake it),
/// 2 = cycle limit reached, 3 = CPU lockup, 1 = usage/load error.
fn main() -> ExitCode {
    let Cli {
        command: Command::Run(args),
    } = Cli::parse();
    match run_cmd(args) {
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
    let mut machine = Board::build(BoardConfig {
        uart_backend: Some(Box::new(StdoutBackend)),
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

    if args.gdb {
        return serve_gdb(machine, args.gdb_port);
    }

    // Host wall-clock time is only used here, for the MIPS report; it never
    // influences simulation.
    let started = std::time::Instant::now();
    let stderr = std::io::stderr();
    let mut lock = stderr.lock();
    let report = run(
        &mut machine,
        args.max_cycles,
        if args.trace {
            Some(&mut lock as &mut dyn Write)
        } else {
            None
        },
    )?;
    drop(lock);
    std::io::stdout().flush()?;
    let secs = started.elapsed().as_secs_f64();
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
    let listener = sim_debug::server::bind(("127.0.0.1", port))
        .map_err(|e| format!("cannot listen on 127.0.0.1:{port}: {e}"))?;
    eprintln!(
        "[embsim] GDB server listening on {}; connect with: target remote :{port}",
        listener.local_addr()?
    );
    sim_debug::server::serve(&listener, &mut dbg)?;
    std::io::stdout().flush()?;
    eprintln!(
        "[embsim] GDB client detached at cycle {}",
        dbg.machine.cycles()
    );
    Ok(ExitCode::SUCCESS)
}
