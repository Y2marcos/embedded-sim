//! The fuzzer on `firmware/fuzz/target.c`, a sensor node with three planted
//! bugs: an unchecked accelerometer-driven index, an unchecked UART packet
//! length, and a flash config record that a brownout can leave half-written.

use embsim_cli::fuzz::{reproduce, CrashKind, FuzzConfig, Fuzzer, Mutators};
use embsim_cli::load_elf;
use embsim_core::Machine;
use embsim_peripherals::{Board, BoardConfig};

const ELF: &[u8] = include_bytes!("fixtures/fuzz_target.elf");

fn board() -> Machine {
    let mut m = Board::build(BoardConfig {
        capture_uart: true,
        ..Default::default()
    })
    .expect("board");
    load_elf(&mut m, ELF).expect("load");
    m
}

fn config(mutators: &str, seed: u64) -> FuzzConfig {
    FuzzConfig {
        budget: 150_000,
        seed,
        mutators: Mutators::parse(mutators).expect("mutators"),
        ..FuzzConfig::default()
    }
}

/// Fuzz until the first crash (at most `runs` runs).
fn first_crash(mutators: &str, runs: u64) -> (Fuzzer, CrashKind) {
    let mut fz = Fuzzer::new(board(), config(mutators, 1)).expect("fuzzer");
    for _ in 0..runs {
        if let Some(c) = fz.step() {
            let kind = c.kind.clone();
            return (fz, kind);
        }
    }
    panic!("no crash in {runs} runs with {mutators}");
}

#[test]
fn power_loss_during_config_write_is_found() {
    let (fz, kind) = first_crash("flash-brownout", 60);
    assert_eq!(kind, CrashKind::Output("PANIC".into()));
    let crash = fz.crashes().next().expect("crash");
    // Minimised: no inputs, only flash-program brownouts.
    assert!(crash.case.inputs.is_empty());
    assert!(!crash.case.faults.is_empty());
    // Replays from power-on, as `embsim run --fault-script` would.
    let again = reproduce(board(), &crash.case, fz.end_cycle(), &config("all", 1)).expect("repro");
    assert_eq!(again, Some(kind));
}

#[test]
fn sensor_and_uart_overflows_are_found_and_replay() {
    for m in ["accel", "uart"] {
        let (fz, kind) = first_crash(m, 120);
        assert!(
            matches!(kind, CrashKind::Trap { .. } | CrashKind::Lockup { .. }),
            "{m}: {kind:?}"
        );
        let crash = fz.crashes().next().expect("crash");
        assert!(crash.case.faults.is_empty(), "{m}: inputs alone");
        let again = reproduce(board(), &crash.case, fz.end_cycle(), &config(m, 1)).expect("repro");
        assert_eq!(again.as_ref(), Some(&crash.kind), "{m}");
    }
}

#[test]
fn campaigns_are_deterministic() {
    let campaign = |seed| {
        let mut fz = Fuzzer::new(board(), config("accel,uart,brownout", seed)).expect("fuzzer");
        for _ in 0..40 {
            fz.step();
        }
        let sigs: Vec<String> = fz.crashes().map(|c| c.kind.signature()).collect();
        (fz.stats(), sigs, fz.corpus().len())
    };
    let a = campaign(7);
    assert_eq!(a, campaign(7));
    assert!(a.0.edges > 100, "{:?}", a.0);
    assert_eq!(a.0.runs, 40);
}

#[test]
fn cli_saves_reproducers_that_embsim_run_replays() {
    let dir = std::env::temp_dir().join(format!("embsim-fuzz-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("tmp");
    let elf = dir.join("node.elf");
    std::fs::write(&elf, ELF).expect("elf");
    let out = dir.join("out");
    let exe = env!("CARGO_BIN_EXE_embsim");
    let r = std::process::Command::new(exe)
        .args([
            "fuzz",
            "--runs",
            "40",
            "--budget",
            "150000",
            "--mutate",
            "flash-brownout",
        ])
        .arg("--out")
        .arg(&out)
        .arg(&elf)
        .output()
        .expect("embsim fuzz");
    let err = String::from_utf8_lossy(&r.stderr);
    assert_eq!(r.status.code(), Some(4), "{err}");
    assert!(err.contains("CRASH output contains \"PANIC\""), "{err}");
    assert!(!err.contains("did not reproduce"), "{err}");
    let toml = std::fs::read_dir(&out)
        .expect("out dir")
        .filter_map(Result::ok)
        .map(|e| e.path())
        .find(|p| p.extension().is_some_and(|x| x == "toml"))
        .expect("fault script");
    let run = std::process::Command::new(exe)
        .arg("run")
        .arg(&elf)
        .arg("--fault-script")
        .arg(&toml)
        .arg("--inputs")
        .arg(toml.with_extension("inputs"))
        .args(["--max-cycles", "150000"])
        .output()
        .expect("embsim run");
    assert!(
        String::from_utf8_lossy(&run.stdout).contains("PANIC: bad period"),
        "{}",
        String::from_utf8_lossy(&run.stderr)
    );
    let _ = std::fs::remove_dir_all(&dir);
}
