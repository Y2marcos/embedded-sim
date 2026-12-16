//! Profiling and coverage on the sensor logger firmware (built with -g).

use embsim_cli::profile::{LineTable, Profiler, Symbols};
use embsim_cli::{load_elf, run};
use embsim_core::{Machine, RunExit};
use embsim_peripherals::{Board, BoardConfig, InputPlayer, InputTrace, Uart};

const ELF: &[u8] = include_bytes!("fixtures/logger.elf");

fn board() -> Machine {
    let mut m = Board::build(BoardConfig {
        capture_uart: true,
        ..Default::default()
    })
    .expect("board");
    load_elf(&mut m, ELF).expect("load");
    // One tilt alert, so the alert branch is exercised one way only.
    let t = InputTrace::parse("100000 accel 900 0 0\n150000 accel 0 0 1000\n").expect("trace");
    InputPlayer::install(&mut m, t).expect("player");
    m
}

#[test]
fn profiled_run_matches_plain_run() {
    let mut plain = board();
    let a = run(&mut plain, 2_000_000, None).expect("run");
    let mut m = board();
    let mut p = Profiler::new();
    let b = p.run(&mut m, 2_000_000);
    assert_eq!(a, b);
    let uart = |m: &mut Machine| m.bus.device_mut::<Uart>().expect("uart").captured_string();
    assert_eq!(uart(&mut plain), uart(&mut m));
    assert_eq!(p.retired, b.instret);
    let charged: u64 = p.pcs().values().map(|s| s.cycles).sum();
    assert_eq!(charged + p.sleep_cycles + p.irq_entry_cycles, b.cycles);
}

#[test]
fn symbols_and_lines() {
    let syms = Symbols::from_elf(ELF).expect("symbols");
    let main = syms
        .functions()
        .iter()
        .find(|f| f.name == "main")
        .expect("main")
        .clone();
    assert_eq!(
        syms.lookup(main.start + 4).map(|f| f.name.as_str()),
        Some("main")
    );
    assert_eq!(syms.describe(main.start + 4), "main+0x4");
    assert!(syms.functions().iter().any(|f| f.name == "_start"));
    let lines = LineTable::from_elf(ELF).expect("lines");
    let (file, _) = lines.lookup(main.start).expect("line of main");
    assert_eq!(file, "firmware/sensors/logger.c");
}

#[test]
fn report_finds_hot_code_and_untested_branches() {
    let mut m = board();
    let mut p = Profiler::new();
    let r = p.run(&mut m, 2_000_000);
    assert!(matches!(r.exit, RunExit::WfiHalt { .. }));
    let syms = Symbols::from_elf(ELF).expect("symbols");
    let lines = LineTable::from_elf(ELF).expect("lines");
    let rep = p.report(&syms, &lines);

    let hot = rep.hot_functions();
    assert_eq!(hot[0].name, "main");
    assert_eq!(hot[0].calls, 1);
    assert!(hot[0].cycles * 10 > r.cycles * 9, "main dominates");

    let cov = rep.coverage();
    let main = cov.iter().find(|c| c.func.name == "main").expect("main");
    assert!(main.executed > 0 && main.executed <= main.instructions);
    let handler = cov
        .iter()
        .find(|c| c.func.name == "trap_handler")
        .expect("handler");
    assert_eq!(handler.executed, 0);

    // The UART-full wait in putc_ never loops; the ALERT check on line 70
    // of logger.c sees both outcomes of some comparisons but not all.
    let untested = rep.untested_branches();
    assert!(!untested.is_empty());
    let text = rep.to_text(10);
    assert!(text.contains("board.h:128): never taken"), "{text}");
    let never = text
        .lines()
        .find(|l| l.starts_with("Functions never entered"))
        .expect("never");
    assert!(never.contains("trap_handler"), "{text}");

    let lcov = rep.to_lcov("logger");
    assert!(lcov.contains("SF:firmware/sensors/logger.c\n"), "{lcov}");
    assert!(lcov.contains(",main\n"));
    assert!(lcov.contains("FNDA:1,main\n"));
    assert!(lcov.contains("FNDA:0,trap_handler\n"));
    assert!(lcov
        .lines()
        .any(|l| l.starts_with("DA:") && !l.ends_with(",0")));
    assert!(lcov.lines().any(|l| l.starts_with("BRDA:")));
    assert_eq!(
        lcov.matches("end_of_record").count(),
        lcov.matches("SF:").count()
    );
}
