//! A extension, Zicntr counters, and a stock FreeRTOS kernel.

use embsim_cli::{load_elf, run};
use embsim_core::trap::Exception;
use embsim_core::{Machine, RunExit, StepOutcome};
use embsim_peripherals::board::map::SRAM_BASE;
use embsim_peripherals::{Board, BoardConfig, Clint, Uart};

const ATOMICS_ELF: &[u8] = include_bytes!("fixtures/atomics.elf");
const FREERTOS_ELF: &[u8] = include_bytes!("fixtures/freertos.elf");

fn board() -> Machine {
    Board::build(BoardConfig {
        capture_uart: true,
        ..Default::default()
    })
    .expect("board")
}

fn uart_text(m: &mut Machine) -> String {
    m.bus.device_mut::<Uart>().expect("uart").captured_string()
}

/// Load `code` at the start of SRAM, set a0..a7 (x10..x17), run `steps`.
fn exec(m: &mut Machine, code: &[u32], regs: &[(u8, u32)]) -> Vec<StepOutcome> {
    let image: Vec<u8> = code.iter().flat_map(|w| w.to_le_bytes()).collect();
    m.load(SRAM_BASE, &image).expect("load");
    m.cpu.set_reset_pc(SRAM_BASE);
    // Trap vector: a spin loop past the code, so traps are observable.
    m.cpu.csrs.mtvec = SRAM_BASE + 0x800;
    m.load(SRAM_BASE + 0x800, &0x0000_006f_u32.to_le_bytes())
        .expect("load");
    for &(r, v) in regs {
        m.cpu.set_reg(r, v);
    }
    (0..code.len()).map(|_| m.step()).collect()
}

const A0: u8 = 10;
const A1: u8 = 11;
const A2: u8 = 12;
const A3: u8 = 13;

#[test]
fn atomics_firmware_self_test_passes() {
    let mut m = board();
    load_elf(&mut m, ATOMICS_ELF).expect("load");
    let r = run(&mut m, 10_000_000, None).expect("run");
    assert!(matches!(r.exit, RunExit::WfiHalt { .. }), "{:?}", r.exit);
    let out = uart_text(&mut m);
    // 2000 iterations x (cas +1, amoadd +2) + 300 timer ticks x 1000.
    assert_eq!(out, "atomics: ok (306000)\n");
    assert!(m.stats().timer_irqs >= 300);
}

#[test]
fn amo_traps_are_precise() {
    let amoadd = 0x00b6_252f; // amoadd.w a0, a1, (a2)
    let lr = 0x1006_252f; // lr.w a0, (a2)

    let mut m = board();
    let out = exec(&mut m, &[amoadd], &[(A2, SRAM_BASE + 0x402), (A0, 7)]);
    assert_eq!(
        out[0],
        StepOutcome::Trapped(Exception::StoreAddressMisaligned(SRAM_BASE + 0x402))
    );
    assert_eq!(m.cpu.reg(A0), 7, "rd unchanged on a trap");

    let mut m = board();
    let out = exec(&mut m, &[lr], &[(A2, SRAM_BASE + 0x401)]);
    assert_eq!(
        out[0],
        StepOutcome::Trapped(Exception::LoadAddressMisaligned(SRAM_BASE + 0x401))
    );

    // AMOs report store/AMO access faults, even though they also read.
    let mut m = board();
    let out = exec(&mut m, &[amoadd], &[(A2, 0x1000_0000)]);
    assert_eq!(
        out[0],
        StepOutcome::Trapped(Exception::StoreAccessFault(0x1000_0000))
    );
    assert_eq!(m.cpu.csrs.mcause, 7);

    // amoadd on SRAM: old value to rd, sum in memory.
    let mut m = board();
    m.load(SRAM_BASE + 0x400, &40u32.to_le_bytes())
        .expect("load");
    let out = exec(&mut m, &[amoadd], &[(A1, 2), (A2, SRAM_BASE + 0x400)]);
    assert_eq!(out[0], StepOutcome::Retired);
    assert_eq!(m.cpu.reg(A0), 40);
    let word: Vec<u8> = (0..4)
        .map(|i| m.bus.peek(SRAM_BASE + 0x400 + i).expect("peek"))
        .collect();
    assert_eq!(word, 42u32.to_le_bytes());
}

#[test]
fn trap_clears_the_reservation() {
    let lr = 0x1006_252f; // lr.w a0, (a2)
    let sc: u32 = 0x18b6_26af; // sc.w a3, a1, (a2)
    let mut m = board();
    exec(&mut m, &[lr], &[(A2, SRAM_BASE + 0x400)]);
    assert_eq!(m.cpu.reservation(), Some(SRAM_BASE + 0x400));
    m.cpu.enter_trap(m.cpu.pc, 0x8000_0007, 0);
    assert_eq!(m.cpu.reservation(), None);
    // sc.w after the trap fails (rd = 1) and leaves memory alone.
    m.cpu.pc = SRAM_BASE + 0x10;
    m.load(SRAM_BASE + 0x10, &sc.to_le_bytes()).expect("load");
    m.cpu.set_reg(A1, 0xdead);
    m.step();
    assert_eq!(m.cpu.reg(A3), 1);
    assert_eq!(m.bus.peek(SRAM_BASE + 0x400), Some(0));
}

#[test]
fn counter_csrs() {
    #[rustfmt::skip]
    let code = [
        0xc010_2573_u32, // rdtime    a0
        0xc810_25f3,     // rdtimeh   a1
        0xc000_2673,     // rdcycle   a2
        0xc020_26f3,     // rdinstret a3
        0xb030_2773,     // csrr a4, mhpmcounter3
        0x3235_9073,     // csrw mhpmevent3, a1
        0x3200_27f3,     // csrr a5, mcountinhibit
        0x3010_2873,     // csrr a6, misa
    ];
    let mut m = board();
    // mtime is cycles / divisor + offset: rebase it so rdtime must go through
    // the CLINT, not just the cycle counter.
    m.bus
        .write(0x0200_bffc, embsim_core::AccessWidth::Word, 5)
        .expect("mtime hi");
    let out = exec(&mut m, &code, &[]);
    assert!(out.iter().all(|o| *o == StepOutcome::Retired), "{out:?}");
    let mtime = m.bus.device_mut::<Clint>().expect("clint").mtime();
    assert_eq!(m.cpu.reg(A1), 5, "timeh");
    assert!(u64::from(m.cpu.reg(A0)) <= mtime & 0xffff_ffff);
    assert!(m.cpu.reg(A2) > 0, "cycle");
    assert_eq!(m.cpu.reg(A3), 3, "instret counts retired instructions");
    assert_eq!(m.cpu.reg(14), 0, "mhpmcounter3 reads zero");
    assert_eq!(m.cpu.reg(15), 0, "mcountinhibit reads zero");
    assert_eq!(m.cpu.reg(16), 0x4000_112D, "misa = RV32IMAFDC");

    // Without a time source, rdtime traps so firmware can emulate it.
    let mut m = board();
    m.cpu.set_time_source(None);
    let out = exec(&mut m, &[0xc010_2573], &[]);
    assert_eq!(
        out[0],
        StepOutcome::Trapped(Exception::IllegalInstruction(0xc010_2573))
    );
    // Counters are read-only from their user-level aliases.
    let mut m = board();
    let out = exec(&mut m, &[0xc000_9073], &[(A1, 1)]); // csrw cycle, ra
    assert!(matches!(
        out[0],
        StepOutcome::Trapped(Exception::IllegalInstruction(_))
    ));
}

#[test]
fn stock_freertos_runs_and_is_deterministic() {
    let mut runs = Vec::new();
    for _ in 0..2 {
        let mut m = board();
        load_elf(&mut m, FREERTOS_ELF).expect("load");
        let r = run(&mut m, 50_000_000, None).expect("run");
        assert!(matches!(r.exit, RunExit::WfiHalt { .. }), "{:?}", r.exit);
        let out = uart_text(&mut m);
        runs.push((out, r.cycles, m.stats().timer_irqs));
    }
    let (out, _, ticks) = &runs[0];
    assert!(out.starts_with("starting FreeRTOS scheduler\n"), "{out}");
    // Producers send 101..=110 and 201..=210 through a queue.
    assert!(out.contains("freertos: ok sum=3110 ticks="), "{out}");
    assert_eq!(out.matches("got ").count(), 20);
    assert!(
        out.contains(" timer=5\n") || out.contains(" timer=4\n"),
        "{out}"
    );
    assert!(*ticks >= 20, "preemptive tick interrupts: {ticks}");
    assert_eq!(runs[0], runs[1], "bit-identical second run");
}
