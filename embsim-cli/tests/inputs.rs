//! Recorded peripheral input: CSV import, live capture, deterministic replay
//! and rewind, driven by the sensor logger firmware
//! (`firmware/sensors/logger.c`, one sample every 20,000 cycles).

use embsim_cli::inputs::{run_live, LiveEvent, LiveInputs, LiveOptions};
use embsim_cli::{load_elf, run};
use embsim_core::{Machine, RunExit, SnapshotRing, StepOutcome};
use embsim_peripherals::{Board, BoardConfig, InputPlayer, InputTrace, Stimulus, Uart};
use std::sync::mpsc;
use std::time::Duration;

const ELF: &[u8] = include_bytes!("fixtures/logger.elf");

fn board(trace: InputTrace) -> Machine {
    let mut m = Board::build(BoardConfig {
        capture_uart: true,
        ..Default::default()
    })
    .expect("board");
    load_elf(&mut m, ELF).expect("load");
    InputPlayer::install(&mut m, trace).expect("player");
    m
}

fn uart(m: &mut Machine) -> String {
    m.bus.device_mut::<Uart>().expect("uart").captured_string()
}

#[test]
fn csv_and_trace_inputs_reach_the_firmware_at_their_cycles() {
    let csv = "time_ms,x,y,z\n0,10,-5,1000\n3.5,120.4,-40,990\n7,800,30,600\n";
    let mut t = InputTrace::from_csv("accel", csv, 10_000_000, 0).expect("csv");
    t.extend(InputTrace::parse("45000 temp -1250\n90000 gpio 1 high\n").expect("trace"));
    let mut m = board(t);
    let r = run(&mut m, 2_000_000, None).expect("run");
    assert!(matches!(r.exit, RunExit::WfiHalt { .. }), "{:?}", r.exit);
    let out = uart(&mut m);
    let lines: Vec<&str> = out.lines().collect();
    assert_eq!(lines[0], "s0 x=10 y=-5 z=1000 t=2150 btn=0");
    assert_eq!(lines[1], "s1 x=120 y=-40 z=990 t=2150 btn=0");
    assert_eq!(lines[2], "s2 x=120 y=-40 z=990 t=-125 btn=0");
    assert_eq!(lines[3], "s3 x=800 y=30 z=600 t=-125 btn=0 ALERT");
    assert_eq!(lines[4], "s4 x=800 y=30 z=600 t=-125 btn=1 ALERT");
    assert_eq!(lines.last(), Some(&"logger done"));
    let applied = m.bus.device_mut::<InputPlayer>().expect("player").applied();
    assert_eq!(applied, 5);
}

#[test]
fn live_capture_replays_bit_for_bit() {
    // Feed readings from another thread while the board runs, paced to
    // 10 MHz of wall-clock time, so they land at host-dependent cycles.
    let (tx, rx) = mpsc::channel();
    let feeder = std::thread::spawn(move || {
        for (i, x) in [100i16, -350, 720, 15].into_iter().enumerate() {
            std::thread::sleep(Duration::from_millis(4));
            let ev = LiveEvent {
                at: None,
                stimulus: Stimulus::Accel {
                    x,
                    y: -x / 2,
                    z: 1000 - i as i16,
                },
            };
            if tx.send(Ok(ev)).is_err() {
                break;
            }
        }
    });
    let mut live = LiveInputs::from_channel(rx);
    let mut m = board(InputTrace::new());
    let opts = LiveOptions {
        max_cycles: 2_000_000,
        slice: 2_000,
        pace_hz: Some(10_000_000),
        idle_timeout: Duration::from_millis(200),
    };
    let r = run_live(&mut m, &mut live, opts).expect("live run");
    feeder.join().expect("feeder");
    assert!(matches!(r.exit, RunExit::WfiHalt { .. }), "{:?}", r.exit);
    let recorded = m
        .bus
        .device_mut::<InputPlayer>()
        .expect("player")
        .trace()
        .clone();
    let live_out = uart(&mut m);
    assert!(live_out.ends_with("logger done\n"), "{live_out}");

    // Replay the recording, from its text form, with no stream at all.
    let replayed = InputTrace::parse(&recorded.to_text()).expect("parse");
    assert_eq!(replayed, recorded);
    let mut m2 = board(replayed);
    let r2 = run(&mut m2, 2_000_000, None).expect("replay");
    assert_eq!(uart(&mut m2), live_out);
    assert_eq!((r2.cycles, r2.instret), (r.cycles, r.instret));
}

#[test]
fn inputs_rewind_with_snapshots() {
    let t = InputTrace::parse(
        "30000 accel 1 2 3\n\
         65000 accel 4 5 6\n\
         65000 temp 30000\n\
         130000 accel 900 0 0\n",
    )
    .expect("trace");
    let mut m = board(t);
    let mut ring = SnapshotRing::new(10_000, 64);
    ring.take(&mut m);
    while !matches!(m.step(), StepOutcome::Halted) {
        ring.maybe_take(&mut m);
    }
    let end = m.steps();
    let full = uart(&mut m);
    // Back to before the second reading, then forward again: the captured
    // UART output is rebuilt from the replay and must match.
    let target = end / 3;
    ring.seek(&mut m, target).expect("seek back");
    ring.seek(&mut m, end).expect("seek forward");
    assert_eq!(uart(&mut m), full);
    assert!(full.contains("x=900 y=0 z=0"), "{full}");
}

#[test]
fn cli_records_a_stream_and_replays_it() {
    let dir = std::env::temp_dir().join(format!("embsim-inputs-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("tmp");
    let elf = dir.join("logger.elf");
    std::fs::write(&elf, ELF).expect("elf");
    let stream = dir.join("stream.txt");
    std::fs::write(
        &stream,
        "accel 5 6 7\n50000 temp 1000\n# comment\n150000 gpio 1 1\n",
    )
    .expect("stream");
    let rec = dir.join("rec.txt");
    let exe = env!("CARGO_BIN_EXE_embsim");
    let live = std::process::Command::new(exe)
        .args(["run", "--no-pace", "--input-stream"])
        .arg(&stream)
        .arg("--record-inputs")
        .arg(&rec)
        .arg(&elf)
        .output()
        .expect("run embsim");
    assert!(
        live.status.success(),
        "{}",
        String::from_utf8_lossy(&live.stderr)
    );
    let text = std::fs::read_to_string(&rec).expect("recording");
    assert!(text.contains("50000 temp 1000"), "{text}");
    let replay = std::process::Command::new(exe)
        .args(["run", "--inputs"])
        .arg(&rec)
        .arg(&elf)
        .output()
        .expect("run embsim");
    assert!(replay.status.success());
    assert_eq!(
        String::from_utf8_lossy(&replay.stdout),
        String::from_utf8_lossy(&live.stdout)
    );
    let out = String::from_utf8_lossy(&replay.stdout);
    // The timestamped lines land at their cycles whatever the host timing.
    let lines: Vec<&str> = out.lines().collect();
    assert!(lines[2].contains(" t=100 btn=0"), "{out}");
    assert!(lines[8].contains(" t=100 btn=1"), "{out}");
    let _ = std::fs::remove_dir_all(&dir);
}
