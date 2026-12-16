//! Simulator throughput benchmark: host MIPS on fixed firmware workloads.
//!
//! `cargo bench -p embsim-cli --bench mips` prints a table (and appends it to
//! `$GITHUB_STEP_SUMMARY` in CI). `EMBSIM_BENCH_RUNS` sets the repetitions
//! (default 5); the best run is reported, as the least disturbed by the host.
//! The simulated results (cycles, output) are checked on every run: a
//! benchmark that got faster by doing something different fails.

use embsim_cli::load_elf;
use embsim_core::{Machine, RunExit, SnapshotRing};
use embsim_peripherals::{Board, BoardConfig, Uart};
use std::io::Write;
use std::time::Instant;

struct Workload {
    name: &'static str,
    elf: &'static [u8],
    expect: &'static str,
    snapshots: bool,
}

const WORKLOADS: &[Workload] = &[
    Workload {
        name: "compute (crc/matmul/sort/list)",
        elf: include_bytes!("../tests/fixtures/bench.elf"),
        expect: "bench checksum 66766719\n",
        snapshots: false,
    },
    Workload {
        name: "compute + CoW snapshots every 50k cycles",
        elf: include_bytes!("../tests/fixtures/bench.elf"),
        expect: "bench checksum 66766719\n",
        snapshots: true,
    },
    Workload {
        name: "FreeRTOS (tasks, queue, tick IRQs)",
        elf: include_bytes!("../tests/fixtures/freertos.elf"),
        expect: "freertos: ok sum=3110",
        snapshots: false,
    },
    Workload {
        name: "atomics under timer IRQs",
        elf: include_bytes!("../tests/fixtures/atomics.elf"),
        expect: "atomics: ok (306000)\n",
        snapshots: false,
    },
];

fn board(elf: &[u8]) -> Machine {
    let mut m = Board::build(BoardConfig {
        capture_uart: true,
        ..Default::default()
    })
    .expect("board");
    load_elf(&mut m, elf).expect("load");
    m
}

fn run_once(w: &Workload) -> (f64, u64, u64) {
    let mut m = board(w.elf);
    let mut ring = SnapshotRing::new(
        SnapshotRing::DEFAULT_INTERVAL,
        SnapshotRing::DEFAULT_CAPACITY,
    );
    let start = Instant::now();
    let exit = if w.snapshots {
        ring.take(&mut m);
        loop {
            ring.maybe_take(&mut m);
            let end = m.cycles() + 10_000;
            match m.run(end) {
                RunExit::CycleLimit if m.cycles() < 200_000_000 => {}
                e => break e,
            }
        }
    } else {
        m.run(200_000_000)
    };
    let secs = start.elapsed().as_secs_f64();
    assert!(
        matches!(exit, RunExit::WfiHalt { .. }),
        "{}: {exit:?}",
        w.name
    );
    let out = m.bus.device_mut::<Uart>().expect("uart").captured_string();
    assert!(out.contains(w.expect), "{}: {out:?}", w.name);
    (secs, m.stats().retired, m.cycles())
}

fn main() {
    let runs: usize = std::env::var("EMBSIM_BENCH_RUNS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(5)
        .max(1);
    let mut table = String::from(
        "| workload | instructions | virtual cycles | best host time | MIPS (best) | MIPS (median) |\n|---|---:|---:|---:|---:|---:|\n",
    );
    for w in WORKLOADS {
        let mut results: Vec<(f64, u64, u64)> = (0..runs).map(|_| run_once(w)).collect();
        let (_, insns, cycles) = results[0];
        assert!(
            results.iter().all(|r| r.1 == insns && r.2 == cycles),
            "{}: nondeterministic run",
            w.name
        );
        results.sort_by(|a, b| a.0.total_cmp(&b.0));
        let best = results[0].0;
        let median = results[results.len() / 2].0;
        let mips = |s: f64| insns as f64 / s / 1e6;
        table.push_str(&format!(
            "| {} | {insns} | {cycles} | {:.1} ms | {:.1} | {:.1} |\n",
            w.name,
            best * 1e3,
            mips(best),
            mips(median)
        ));
    }
    print!("{table}");
    if let Ok(path) = std::env::var("GITHUB_STEP_SUMMARY") {
        if let Ok(mut f) = std::fs::OpenOptions::new().append(true).open(path) {
            let _ = writeln!(f, "### Simulator throughput ({runs} runs)\n\n{table}");
        }
    }
}
