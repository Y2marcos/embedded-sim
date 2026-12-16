//! Phase 3 acceptance: NOR flash physics, decode-cache coherence with
//! flash program/erase, and recovery from injected brownouts and bit flips.
//! Firmware sources are in `firmware/flash/`, fault scripts in
//! `firmware/faults/`.

use embsim_cli::{load_elf, run};
use embsim_core::{AccessWidth, Cpu, Machine, RunExit};
use embsim_peripherals::board::map::{FAULT_BASE, FLASH_BASE};
use embsim_peripherals::faults::{FaultInjector, FaultScript};
use embsim_peripherals::{Board, BoardConfig, Flash, Uart};

const OTA: &[u8] = include_bytes!("fixtures/ota.elf");
const FLASH_EXEC: &[u8] = include_bytes!("fixtures/flash_exec.elf");

fn boot(elf: &[u8], script: Option<&str>) -> Machine {
    let mut m = Board::build(BoardConfig {
        capture_uart: true,
        ..Default::default()
    })
    .expect("board");
    load_elf(&mut m, elf).expect("load");
    if let Some(text) = script {
        FaultScript::from_toml(text)
            .expect("script")
            .install(&mut m, FAULT_BASE)
            .expect("install");
    }
    m
}

fn finish(m: &mut Machine) -> String {
    let r = run(m, 20_000_000, None).expect("run");
    assert!(matches!(r.exit, RunExit::WfiHalt { .. }), "{r:?}");
    m.bus.device_mut::<Uart>().expect("uart").captured_string()
}

const CLEAN_TAIL: &str = "\
A=ok B=ok\nBOOT B seq=2\nWROTE A seq=3\nRESET SW\nA=ok B=ok\nBOOT A seq=3\nDONE\n";

#[test]
fn flash_code_is_reprogrammed_and_reexecuted() {
    let mut m = boot(FLASH_EXEC, None);
    assert_eq!(finish(&mut m), "r1=1 r1b=1 r2=2 r3=2\n");
    let stats = m.bus.device_mut::<Flash>().expect("flash").stats();
    assert_eq!(stats.erases, 2);
    assert_eq!(stats.programs, 6);
    assert!(
        stats.busy_rejections > 0,
        "fetches from flash stalled while it was busy"
    );
    assert!(m.stats().stalls > 0);
}

#[test]
fn ota_updates_cleanly_without_faults() {
    let mut m = boot(OTA, None);
    let out = finish(&mut m);
    assert_eq!(
        out,
        format!(
            "RESET POR\nA=blank B=blank\nBOOT none\nWROTE A seq=1\nRESET SW\n\
             A=ok B=blank\nBOOT A seq=1\nWROTE B seq=2\nRESET SW\n{CLEAN_TAIL}"
        )
    );
    assert_eq!(m.stats().cold_resets, 3);
    assert_eq!(m.stats().brownouts, 0);
}

#[test]
fn brownout_mid_erase_corrupts_only_the_slot_being_written() {
    let mut m = boot(
        OTA,
        Some(include_str!("../../firmware/faults/erase_brownout.toml")),
    );
    let out = finish(&mut m);
    assert!(
        out.contains("BOOT B seq=2\nRESET BOR\nA=bad B=ok\nBOOT B seq=2\nWROTE A seq=3\n"),
        "{out}"
    );
    assert!(out.ends_with("BOOT A seq=3\nDONE\n"), "{out}");
    assert_eq!(m.stats().brownouts, 1);
    assert_eq!(
        m.bus.device_mut::<Flash>().expect("flash").stats().aborted,
        1
    );
}

#[test]
fn brownout_while_committing_leaves_a_detectably_bad_record() {
    let mut m = boot(
        OTA,
        Some(include_str!("../../firmware/faults/commit_brownout.toml")),
    );
    let out = finish(&mut m);
    assert!(
        out.contains("BOOT A seq=1\nRESET BOR\nA=ok B=bad\nBOOT A seq=1\nWROTE B seq=2\n"),
        "{out}"
    );
    assert!(out.ends_with("BOOT A seq=3\nDONE\n"), "{out}");
}

#[test]
fn bitflip_is_caught_by_crc() {
    let mut m = boot(
        OTA,
        Some(include_str!("../../firmware/faults/bitflip.toml")),
    );
    let out = finish(&mut m);
    assert!(
        out.contains("RESET BOR\nA=bad B=blank\nBOOT none\nWROTE A seq=1\n"),
        "{out}"
    );
    assert!(out.ends_with("BOOT A seq=3\nDONE\n"), "{out}");
    assert_eq!(
        m.bus
            .device_mut::<FaultInjector>()
            .expect("injector")
            .fired(),
        2
    );
}

#[test]
fn fault_runs_are_deterministic() {
    let snapshot = |script: &str| {
        let mut m = boot(OTA, Some(script));
        let out = finish(&mut m);
        let flash = m
            .bus
            .device_mut::<Flash>()
            .expect("flash")
            .as_bytes()
            .to_vec();
        (out, m.cycles(), flash)
    };
    for s in [
        include_str!("../../firmware/faults/erase_brownout.toml"),
        include_str!("../../firmware/faults/commit_brownout.toml"),
    ] {
        assert_eq!(snapshot(s), snapshot(s));
    }
}

/// A partial erase leaves a mix of old bits and erased bits: check the
/// sector right after the power cut.
#[test]
fn interrupted_erase_leaves_partial_bits() {
    let mut m = boot(
        OTA,
        Some(include_str!("../../firmware/faults/erase_brownout.toml")),
    );
    let committed: Vec<u8> = (0..4096)
        .filter_map(|i| m.bus.peek(0x0807_0000 + i))
        .collect();
    assert!(committed.iter().all(|&b| b == 0xFF), "slot A starts blank");
    let mut before = None;
    while m.stats().brownouts == 0 {
        if before.is_none() && m.bus.device_mut::<Flash>().expect("flash").stats().erases == 2 {
            // Slot A now holds the committed seq=1 record.
            before = Some(
                (0..4096)
                    .filter_map(|i| m.bus.peek(0x0807_0000 + i))
                    .collect::<Vec<u8>>(),
            );
        }
        m.step();
    }
    let before = before.expect("captured slot A");
    let after: Vec<u8> = (0..4096)
        .filter_map(|i| m.bus.peek(0x0807_0000 + i))
        .collect();
    let ones = |v: &[u8]| v.iter().map(|b| b.count_ones()).sum::<u32>();
    assert!(ones(&after) > ones(&before), "some bits were erased");
    assert!(after.iter().any(|&b| b != 0xFF), "but not the whole sector");
    // Erasing only ever sets bits.
    assert!(before.iter().zip(&after).all(|(b, a)| b & !a == 0));
}

/// A bit flip in code that is already decode-cached must take effect.
#[test]
fn bitflip_in_cached_code_is_executed() {
    let mut m = Board::build(BoardConfig::default()).expect("board");
    let code: Vec<u8> = [
        0x06400293u32, // addi t0, zero, 100
        0x00150513,    // 1: addi a0, a0, 1    <- bit 21 flipped: addi a0, a0, 3
        0xfff28293,    // addi t0, t0, -1
        0xfe029ce3,    // bne t0, zero, 1b
        0x10500073,    // wfi
    ]
    .iter()
    .flat_map(|w| w.to_le_bytes())
    .collect();
    m.load(FLASH_BASE, &code).expect("load");
    FaultScript::from_toml(
        "[[fault]]\nkind = \"bitflip\"\nat_cycle = 200\naddress = 0x08000006\nbit = 5\n",
    )
    .expect("script")
    .install(&mut m, FAULT_BASE)
    .expect("install");
    assert!(matches!(m.run(10_000), RunExit::WfiHalt { .. }));
    let a0 = m.cpu.reg(10);
    assert!(
        a0 > 100 && a0 < 300,
        "a0 = {a0}: the flip must apply mid-loop"
    );
    assert_eq!((a0 - 100) % 2, 0);
    assert_eq!(
        Cpu::peek_instruction(&mut m.bus, FLASH_BASE + 4).map(|(op, _)| op.to_string()),
        Some("addi a0, a0, 3".to_string())
    );
    assert_eq!(
        m.bus.read(FLASH_BASE + 4, AccessWidth::Word),
        Ok(0x0035_0513)
    );
}
