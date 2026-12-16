//! Stock Zephyr RTOS samples on the `embsim_rv32` board (see `zephyr/`).
//!
//! The fixtures are stripped builds of Zephyr's own `hello_world`,
//! `synchronization` and `philosophers` samples; `zephyr/build-samples.sh`
//! rebuilds them. Zephyr's console is the ns16550 UART1.

use embsim_cli::load_elf;
use embsim_core::{Machine, RunExit};
use embsim_peripherals::{Board, BoardConfig, Ns16550};

fn boot(elf: &[u8]) -> Machine {
    let mut m = Board::build(BoardConfig {
        capture_uart: true,
        ..Default::default()
    })
    .expect("board");
    load_elf(&mut m, elf).expect("load");
    m
}

fn console(m: &mut Machine) -> String {
    m.bus
        .device_mut::<Ns16550>()
        .expect("uart1")
        .captured_string()
}

#[test]
fn hello_world_boots() {
    let mut m = boot(include_bytes!("fixtures/zephyr_hello.elf"));
    let exit = m.run(2_000_000);
    assert!(matches!(exit, RunExit::CycleLimit), "{exit:?}");
    let out = console(&mut m);
    assert!(out.contains("*** Booting Zephyr OS build"), "{out}");
    assert!(
        out.contains("Hello World! embsim_rv32/embsim_rv32"),
        "{out}"
    );
    // Tickless idle: the rest of the budget is fast-forwarded in `wfi`.
    assert!(m.cpu.csrs.minstret < 50_000, "{}", m.cpu.csrs.minstret);
}

#[test]
fn synchronization_threads_alternate_on_the_virtual_clock() {
    let mut m = boot(include_bytes!("fixtures/zephyr_sync.elf"));
    // 10 MHz clock; each thread sleeps 500 ms between turns.
    m.run(25_000_000);
    let out = console(&mut m);
    let lines: Vec<&str> = out.lines().filter(|l| l.contains("Hello World")).collect();
    assert_eq!(lines.len(), 5, "{out}");
    for (i, line) in lines.iter().enumerate() {
        let who = if i % 2 == 0 { "thread_a" } else { "thread_b" };
        assert!(line.starts_with(who), "{out}");
    }
}

#[test]
fn zephyr_runs_are_bit_identical() {
    let run = || {
        let mut m = boot(include_bytes!("fixtures/zephyr_philosophers.elf"));
        m.run(30_000_000);
        (
            console(&mut m),
            m.cpu.csrs.minstret,
            m.stats().external_irqs,
        )
    };
    let a = run();
    assert!(a.0.contains("EATING"), "{}", a.0);
    assert!(a.0.contains("THINKING"), "{}", a.0);
    assert_eq!(a, run());
}
