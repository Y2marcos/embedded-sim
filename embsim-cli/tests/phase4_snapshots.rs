//! Phase 4: copy-on-write snapshots and deterministic replay. Seeking to
//! any earlier position must reproduce the machine bit for bit, across
//! interrupts, DMA, flash operations, brownouts and resets.

use embsim_cli::load_elf;
use embsim_core::snapshot::SeekError;
use embsim_core::{Machine, SnapshotRing};
use embsim_peripherals::board::map::FAULT_BASE;
use embsim_peripherals::faults::FaultScript;
use embsim_peripherals::{Board, BoardConfig, Flash, Sram, Uart};

#[derive(Debug, PartialEq, Eq)]
struct Fingerprint {
    steps: u64,
    cycles: u64,
    pc: u32,
    regs: [u32; 32],
    csrs: String,
    stats: String,
    sram: u64,
    flash: u64,
    uart: String,
}

fn hash(bytes: &[u8]) -> u64 {
    // FNV-1a: enough to detect any divergence.
    bytes.iter().fold(0xcbf2_9ce4_8422_2325u64, |h, &b| {
        (h ^ u64::from(b)).wrapping_mul(0x100_0000_01b3)
    })
}

fn fingerprint(m: &mut Machine) -> Fingerprint {
    let sram = hash(m.bus.device_mut::<Sram>().expect("sram").as_bytes());
    let flash = hash(m.bus.device_mut::<Flash>().expect("flash").as_bytes());
    let uart = m.bus.device_mut::<Uart>().expect("uart").captured_string();
    Fingerprint {
        steps: m.steps(),
        cycles: m.cycles(),
        pc: m.cpu.pc,
        regs: *m.cpu.regs(),
        csrs: format!("{:?}", m.cpu.csrs),
        stats: format!("{:?}", m.stats()),
        sram,
        flash,
        uart,
    }
}

fn boot(elf: &[u8], script: Option<&str>) -> Machine {
    let mut m = Board::build(BoardConfig {
        capture_uart: true,
        ..Default::default()
    })
    .expect("board");
    load_elf(&mut m, elf).expect("load");
    if let Some(s) = script {
        FaultScript::from_toml(s)
            .expect("script")
            .install(&mut m, FAULT_BASE)
            .expect("install");
    }
    m
}

/// Run to completion recording fingerprints every `every` steps, then seek
/// back to each of them (newest first) and forward again.
fn check_replay(mut m: Machine, total_steps: u64, every: u64) -> SnapshotRing {
    let every = every.max(1);
    let mut ring = SnapshotRing::new(SnapshotRing::DEFAULT_INTERVAL, 256);
    let mut marks = Vec::new();
    while m.steps() < total_steps {
        if m.steps() % every == 0 {
            marks.push(fingerprint(&mut m));
        }
        ring.maybe_take(&mut m);
        m.step();
    }
    let end = fingerprint(&mut m);
    for mark in marks.iter().rev() {
        ring.seek(&mut m, mark.steps).expect("seek back");
        assert_eq!(
            &fingerprint(&mut m),
            mark,
            "state after rewinding to step {}",
            mark.steps
        );
    }
    ring.seek(&mut m, total_steps).expect("seek forward");
    assert_eq!(fingerprint(&mut m), end, "replay to the end");
    ring
}

#[test]
fn replay_through_flash_ops_brownout_and_resets() {
    let m = boot(
        include_bytes!("fixtures/ota.elf"),
        Some(include_str!("../../firmware/faults/erase_brownout.toml")),
    );
    // Find where the brownout happens, then cover it.
    let mut probe = boot(
        include_bytes!("fixtures/ota.elf"),
        Some(include_str!("../../firmware/faults/erase_brownout.toml")),
    );
    while probe.stats().brownouts == 0 {
        probe.step();
    }
    let total = probe.steps() + 30_000;
    let ring = check_replay(m, total, total / 23);
    assert!(ring.len() > 10);
}

#[test]
fn replay_through_nested_interrupts_and_fast_forward() {
    let mut m = boot(include_bytes!("fixtures/irq_nested.elf"), None);
    let uart = m.bus.device_mut::<Uart>().expect("uart");
    uart.schedule_rx(10_000, b"x");
    uart.schedule_rx(400_000, b"y");
    check_replay(m, 60_000, 4_999);
}

#[test]
fn replay_through_dma_and_watchdog_reset() {
    check_replay(boot(include_bytes!("fixtures/dma.elf"), None), 4_100, 397);
    check_replay(
        boot(include_bytes!("fixtures/watchdog.elf"), None),
        2_300,
        211,
    );
}

#[test]
fn snapshots_share_unchanged_pages() {
    let mut m = boot(include_bytes!("fixtures/ota.elf"), None);
    let mut ring = SnapshotRing::new(20_000, 256);
    while m.cycles() < 600_000 {
        ring.run_steps(&mut m, 1_000);
    }
    let full = (128 + 512) * 1024;
    assert!(ring.len() >= 20);
    // Without sharing this would be len * 640 KiB.
    assert!(
        ring.page_bytes() < 3 * full,
        "{} snapshots hold {} bytes of pages",
        ring.len(),
        ring.page_bytes()
    );
}

#[test]
fn seeking_before_the_oldest_snapshot_fails() {
    let mut m = boot(include_bytes!("fixtures/ota.elf"), None);
    let mut ring = SnapshotRing::new(1_000, 4);
    ring.run_steps(&mut m, 20_000);
    assert_eq!(ring.len(), 4);
    let oldest = ring.iter().next().map(|s| s.steps());
    assert!(
        matches!(ring.seek(&mut m, 10), Err(SeekError::BeforeHistory { target: 10, oldest: o }) if o == oldest)
    );
}

#[test]
fn seek_by_cycle_lands_on_the_next_step_boundary() {
    let mut m = boot(include_bytes!("fixtures/hello_c.elf"), None);
    let mut ring = SnapshotRing::new(500, 64);
    ring.run_steps(&mut m, 3_000);
    let now = m.cycles();
    ring.seek_cycle(&mut m, now - 1_234).expect("rewind");
    assert!(m.cycles() >= now - 1_234 && m.cycles() < now - 1_234 + 40);
    let uart_now = m.bus.device_mut::<Uart>().expect("uart").captured_string();
    assert!("HELLO\nfib(30)=832040\n".starts_with(&uart_now) || uart_now.starts_with("HELLO"));
}
