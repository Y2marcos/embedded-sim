//! OTA bootloader demo: an A/B image update survives a power cut at any
//! point. The sweep cuts power during the slot erase and at many points of
//! programming (including the commit word); every run must end in v2,
//! with the bootloader falling back to v1 in between and never bricking.

use embsim_cli::{load_elf, run};
use embsim_core::RunExit;
use embsim_peripherals::board::map::FAULT_BASE;
use embsim_peripherals::faults::FaultScript;
use embsim_peripherals::{Board, BoardConfig, Uart};

const ELF: &[u8] = include_bytes!("fixtures/ota_boot.elf");
/// 140 payload words + 4 header words + the magic word.
const PROGRAMS: u32 = 145;

fn boot(script: Option<&str>) -> (String, u64) {
    let mut m = Board::build(BoardConfig {
        capture_uart: true,
        ..Default::default()
    })
    .expect("board");
    load_elf(&mut m, ELF).expect("load");
    if let Some(toml) = script {
        FaultScript::from_toml(toml)
            .expect("script")
            .install(&mut m, FAULT_BASE)
            .expect("install");
    }
    let r = run(&mut m, 50_000_000, None).expect("run");
    assert!(matches!(r.exit, RunExit::WfiHalt { .. }), "{:?}", r.exit);
    let out = m.bus.device_mut::<Uart>().expect("uart").captured_string();
    (out, m.stats().brownouts)
}

#[test]
fn update_without_faults() {
    let (out, _) = boot(None);
    assert_eq!(
        out,
        "boot: reset cause power-on\n\
         boot: slot A v1 valid\n\
         boot: slot B empty\n\
         boot: starting slot A v1\n\
         app v1 running\n\
         app v1: installing v2 into slot B (816 bytes)\n\
         app v1: update written, rebooting\n\
         boot: reset cause power-on software\n\
         boot: slot A v1 valid\n\
         boot: slot B v2 valid\n\
         boot: starting slot B v2\n\
         app v2 running\n\
         app v2: update complete\n"
    );
}

fn check_recovers(what: &str, toml: &str) {
    let (out, brownouts) = boot(Some(toml));
    assert_eq!(brownouts, 1, "{what}: the fault fired\n{out}");
    assert!(!out.contains("no valid image"), "{what}: bricked\n{out}");
    assert!(
        out.contains("boot: reset cause power-on brownout\n"),
        "{what}\n{out}"
    );
    // After the cut the bootloader falls back to v1 (slot B is never
    // reported valid before the second install completes) ...
    let after_cut = out
        .split("boot: reset cause power-on brownout\n")
        .nth(1)
        .expect("after cut");
    assert!(
        after_cut.starts_with("boot: slot A v1 valid\n"),
        "{what}\n{out}"
    );
    assert!(
        after_cut.contains("boot: starting slot A v1\n"),
        "{what}: must fall back to v1\n{out}"
    );
    // ... which installs v2 again, and v2 boots.
    assert!(
        out.ends_with("boot: starting slot B v2\napp v2 running\napp v2: update complete\n"),
        "{what}\n{out}"
    );
}

#[test]
fn power_cut_during_erase_recovers() {
    for progress in [0.1, 0.5, 0.95] {
        check_recovers(
            &format!("erase @ {progress}"),
            &format!(
                "seed = 3\n[[fault]]\nkind = \"brownout\"\non = \"flash_erase\"\noccurrence = 1\nprogress = {progress}\n"
            ),
        );
    }
}

#[test]
fn power_cut_at_every_stage_of_programming_recovers() {
    let mut points: Vec<u32> = (1..=PROGRAMS).step_by(6).collect();
    points.extend([PROGRAMS - 5, PROGRAMS - 1, PROGRAMS]);
    for n in points {
        for progress in [0.25, 0.75] {
            check_recovers(
                &format!("program #{n} @ {progress}"),
                &format!(
                    "seed = {n}\n[[fault]]\nkind = \"brownout\"\non = \"flash_program\"\noccurrence = {n}\nprogress = {progress}\n"
                ),
            );
        }
    }
}

#[test]
fn demo_fault_script_runs() {
    let toml = include_str!("../../firmware/faults/ota_boot_commit.toml");
    check_recovers("ota_boot_commit.toml", toml);
}
