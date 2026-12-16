//! `--trace` must not change what the simulation does: a traced run ends
//! in the same state as an untraced one, for every fixture, and the trace
//! shows interrupts, sleeps and resets.

use embsim_cli::{load_elf, run, RunReport};
use embsim_core::Machine;
use embsim_peripherals::{Board, BoardConfig, Uart};

fn go(elf: &[u8], traced: bool) -> (RunReport, String, String, String) {
    let mut m: Machine = Board::build(BoardConfig {
        capture_uart: true,
        ..Default::default()
    })
    .expect("board");
    load_elf(&mut m, elf).expect("load");
    let mut log = Vec::new();
    let r = run(
        &mut m,
        20_000_000,
        if traced {
            Some(&mut log as &mut dyn std::io::Write)
        } else {
            None
        },
    )
    .expect("run");
    let out = m.bus.device_mut::<Uart>().expect("uart").captured_string();
    let stats = format!("{:?} regs={:?}", m.stats(), m.cpu.regs());
    (r, out, stats, String::from_utf8(log).expect("utf8"))
}

macro_rules! fixture {
    ($name:literal) => {
        (
            $name,
            &include_bytes!(concat!("fixtures/", $name, ".elf"))[..],
        )
    };
}

#[test]
fn traced_runs_match_untraced_runs() {
    for (name, elf) in [
        fixture!("hello_asm"),
        fixture!("hello_c"),
        fixture!("irq_nested"),
        fixture!("dma"),
        fixture!("watchdog"),
        fixture!("ota"),
        fixture!("flash_exec"),
        fixture!("atomics"),
        fixture!("freertos"),
        fixture!("sensors"),
    ] {
        let (r1, out1, stats1, trace) = go(elf, true);
        let (r2, out2, stats2, _) = go(elf, false);
        assert_eq!(r1, r2, "{name}: exit/cycles/instret");
        assert_eq!(out1, out2, "{name}: UART output");
        assert_eq!(stats1, stats2, "{name}: counters and registers");
        let insns = trace
            .lines()
            .filter(|l| {
                l.contains(": ")
                    && !l.contains("trap:")
                    && !l.contains("interrupt:")
                    && !l.contains("sleep:")
            })
            .count() as u64;
        assert!(
            insns >= r1.instret,
            "{name}: {insns} lines for {} instructions",
            r1.instret
        );
        match name {
            "irq_nested" => {
                assert!(trace.contains("interrupt: timer ->"), "{name}");
                assert!(trace.contains("sleep: fast-forwarded"), "{name}");
            }
            "watchdog" => assert!(trace.contains(" reset -> 08000000"), "{name}"),
            "freertos" => assert!(trace.contains("interrupt: timer ->"), "{name}"),
            _ => {}
        }
    }
}
