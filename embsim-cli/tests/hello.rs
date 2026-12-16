//! Phase 1 acceptance: firmware prints "HELLO\n" over UART0.

use embsim_cli::{load_elf, run, ElfError};
use embsim_core::{Machine, RunExit};
use embsim_peripherals::board::map::{FLASH_BASE, SRAM_BASE};
use embsim_peripherals::{Board, BoardConfig, Uart};

const HELLO_ASM_ELF: &[u8] = include_bytes!("fixtures/hello_asm.elf");
const HELLO_C_ELF: &[u8] = include_bytes!("fixtures/hello_c.elf");

fn board() -> Machine {
    Board::build(BoardConfig {
        capture_uart: true,
        ..Default::default()
    })
    .expect("board")
}

fn uart(m: &mut Machine) -> &mut Uart {
    m.bus.device_mut::<Uart>().expect("uart0")
}

/// Hand-assembled RV32I (no compressed instructions), executed from SRAM,
/// no ELF involved. Polls STATUS.TX_FULL before each byte, waits for
/// TX_IDLE, then halts with `wfi` and interrupts disabled.
#[test]
fn hand_assembled_rv32i_prints_hello() {
    #[rustfmt::skip]
    let code: [u32; 17] = [
        0x400002b7, // lui   t0, 0x40000        UART0
        0x20000537, // lui   a0, 0x20000
        0x10050513, // addi  a0, a0, 0x100      a0 = &msg
        0x00054583, // 1: lbu a1, 0(a0)
        0x00058e63, // beq   a1, zero, 3f
        0x0042a303, // 2: lw  t1, 4(t0)         STATUS
        0x00137313, // andi  t1, t1, 1          TX_FULL
        0xfe031ce3, // bne   t1, zero, 2b
        0x00b2a023, // sw    a1, 0(t0)          DATA
        0x00150513, // addi  a0, a0, 1
        0xfe5ff06f, // jal   zero, 1b
        0x0042a303, // 3: lw  t1, 4(t0)
        0x00237313, // andi  t1, t1, 2          TX_IDLE
        0xfe030ce3, // beq   t1, zero, 3b
        0x30401073, // csrrw zero, mie, zero
        0x10500073, // 4: wfi
        0xffdff06f, // jal   zero, 4b
    ];
    let mut m = board();
    let image: Vec<u8> = code.iter().flat_map(|w| w.to_le_bytes()).collect();
    m.load(SRAM_BASE, &image).expect("load code");
    m.load(SRAM_BASE + 0x100, b"HELLO\n\0").expect("load msg");
    m.cpu.set_reset_pc(SRAM_BASE);

    let exit = m.run(100_000);
    assert_eq!(
        exit,
        RunExit::WfiHalt {
            pc: SRAM_BASE + 0x40
        }
    );
    let u = uart(&mut m);
    assert_eq!(u.captured_string(), "HELLO\n");

    // Default BAUDDIV = 16 -> 160 cycles per frame, sent back to back.
    let t: Vec<u64> = u.captured_timed().iter().map(|&(c, _)| c).collect();
    assert!(
        t.windows(2).all(|w| w[1] - w[0] == 160),
        "frame spacing: {t:?}"
    );
}

#[test]
fn assembled_elf_prints_hello() {
    let mut m = board();
    let img = load_elf(&mut m, HELLO_ASM_ELF).expect("load elf");
    assert_eq!(img.entry, FLASH_BASE);
    assert_eq!(m.cpu.pc, FLASH_BASE);
    let report = run(&mut m, 100_000, None).expect("run");
    assert!(matches!(report.exit, RunExit::WfiHalt { .. }), "{report:?}");
    assert_eq!(uart(&mut m).captured_string(), "HELLO\n");
}

#[test]
fn compiled_rv32imc_elf_prints_hello_and_results() {
    let mut m = board();
    let img = load_elf(&mut m, HELLO_C_ELF).expect("load elf");
    // .data is stored in flash (LMA) and copied to SRAM by crt0.
    assert!(img.segments.iter().any(|s| s.vaddr == SRAM_BASE
        && s.paddr >= FLASH_BASE
        && s.paddr < SRAM_BASE
        && s.file_size > 0));
    let report = run(&mut m, 1_000_000, None).expect("run");
    assert!(matches!(report.exit, RunExit::WfiHalt { .. }), "{report:?}");
    assert_eq!(
        uart(&mut m).captured_string(),
        "HELLO\nfib(30)=832040\nmul=370370367\ndiv=613566756\n"
    );
    assert_eq!(m.cpu.reg(10), 0, "main returned 0, no unexpected trap");
    let stats = m.cpu.decode_cache().stats();
    assert!(
        stats.hits > 10 * stats.misses,
        "decode cache should serve hot loops: {stats:?}"
    );
}

#[test]
fn runs_are_bit_for_bit_deterministic() {
    let once = || {
        let mut m = board();
        load_elf(&mut m, HELLO_C_ELF).expect("load");
        let r = run(&mut m, 1_000_000, None).expect("run");
        let timed = uart(&mut m).captured_timed().to_vec();
        (r, timed, *m.cpu.regs(), m.cpu.csrs.clone())
    };
    assert_eq!(once(), once());
}

#[test]
fn trace_output_matches_untraced_run() {
    let mut traced = board();
    load_elf(&mut traced, HELLO_ASM_ELF).expect("load");
    let mut log = Vec::new();
    let r1 = run(&mut traced, 100_000, Some(&mut log)).expect("run");
    let mut plain = board();
    load_elf(&mut plain, HELLO_ASM_ELF).expect("load");
    let r2 = run(&mut plain, 100_000, None).expect("run");
    assert_eq!(r1, r2);
    let log = String::from_utf8(log).expect("utf8");
    assert!(
        log.lines()
            .next()
            .is_some_and(|l| l.ends_with("08000000: lui t0, 0x40000")),
        "{log}"
    );
    assert!(log.contains("wfi"));
}

#[test]
fn rejects_bad_elves() {
    let mut m = board();
    assert!(matches!(
        load_elf(&mut m, b"not an elf"),
        Err(ElfError::Parse(_))
    ));

    // Same image, but e_machine patched to x86-64 (62).
    let mut wrong = HELLO_ASM_ELF.to_vec();
    wrong[18..20].copy_from_slice(&62u16.to_le_bytes());
    assert!(matches!(
        load_elf(&mut m, &wrong),
        Err(ElfError::WrongMachine(62))
    ));

    // First program header's p_paddr moved to unmapped space.
    let mut unmapped = HELLO_ASM_ELF.to_vec();
    let phoff = u32::from_le_bytes(unmapped[28..32].try_into().expect("4 bytes")) as usize;
    unmapped[phoff + 12..phoff + 16].copy_from_slice(&0x9000_0000u32.to_le_bytes());
    assert!(matches!(
        load_elf(&mut m, &unmapped),
        Err(ElfError::SegmentOutOfRange {
            addr: 0x9000_0000,
            ..
        })
    ));
}
