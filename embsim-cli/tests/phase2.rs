//! Phase 2 acceptance: interrupts (CLINT timer, PLIC external, nesting),
//! WFI fast-forward, DMA and watchdog cold reset, all on compiled firmware.
//! Sources are in `firmware/`; rebuild the fixtures with `firmware/build.sh`.

use embsim_cli::{load_elf, run};
use embsim_core::{AccessWidth, Machine, RunExit};
use embsim_peripherals::board::map::SRAM_BASE;
use embsim_peripherals::{Board, BoardConfig, Dma, Iwdg, Plic, Uart};

fn boot(elf: &[u8]) -> Machine {
    let mut m = Board::build(BoardConfig {
        capture_uart: true,
        ..Default::default()
    })
    .expect("board");
    load_elf(&mut m, elf).expect("load");
    m
}

fn output(m: &mut Machine) -> String {
    m.bus.device_mut::<Uart>().expect("uart").captured_string()
}

const IRQ_NESTED: &[u8] = include_bytes!("fixtures/irq_nested.elf");
const WATCHDOG: &[u8] = include_bytes!("fixtures/watchdog.elf");
const DMA: &[u8] = include_bytes!("fixtures/dma.elf");

fn nested_run() -> Machine {
    let mut m = boot(IRQ_NESTED);
    // The timer fires ~3000 cycles in; its handler re-enables interrupts and
    // spins. 'x' arrives while it spins (nested external interrupt), 'y'
    // arrives much later while main sleeps in wfi.
    let uart = m.bus.device_mut::<Uart>().expect("uart");
    uart.schedule_rx(10_000, b"x");
    uart.schedule_rx(400_000, b"y");
    let exit = m.run(5_000_000);
    assert!(matches!(exit, RunExit::WfiHalt { .. }), "{exit:?}");
    m
}

#[test]
fn timer_handler_is_preempted_by_uart_interrupt() {
    let mut m = nested_run();
    // T = timer entry, x = byte read in the nested UART handler, E = UART
    // handler exit, t = timer exit, then y/E for the non-nested interrupt.
    assert_eq!(output(&mut m), "TxEtyE\ndepth=2\n");
    let s = m.stats();
    assert_eq!(s.timer_irqs, 1);
    assert_eq!(s.external_irqs, 2);
    let claims = m.bus.device_mut::<Plic>().expect("plic").claim_counts()[1];
    assert_eq!(claims, 2, "UART source claimed twice");
}

#[test]
fn wfi_fast_forwards_to_the_next_event() {
    let m = nested_run();
    let s = m.stats();
    // Main sleeps from ~cycle 10k to 400k waiting for 'y': that must be a
    // single jump, not hundreds of thousands of idle steps.
    assert!(s.sleep_cycles > 350_000, "{s:?}");
    assert!(s.fast_forwards < 10, "{s:?}");
    assert!(m.cycles() >= 400_000);
    assert!(s.retired < m.cycles() / 2, "most time was skipped: {s:?}");
}

#[test]
fn interrupt_timing_is_deterministic() {
    let a = nested_run();
    let b = nested_run();
    assert_eq!(a.cycles(), b.cycles());
    assert_eq!(a.stats(), b.stats());
    assert_eq!(a.cpu.regs(), b.cpu.regs());
}

#[test]
fn watchdog_cold_resets_and_firmware_detects_it() {
    let mut m = boot(WATCHDOG);
    let report = run(&mut m, 1_000_000, None).expect("run");
    assert!(matches!(report.exit, RunExit::WfiHalt { .. }), "{report:?}");
    assert_eq!(
        output(&mut m),
        "BOOT\nkick\nkick\nkick\nhang\nWDG RESET\nSRAM CLEARED\n"
    );
    assert_eq!(m.stats().cold_resets, 1);
    let wdg = m.bus.device_mut::<Iwdg>().expect("iwdg");
    assert_eq!(wdg.fire_count(), 1);
    assert!(!wdg.is_running(), "reset stops the watchdog");
    // The hang loop was skipped by fast-forwarding to the underflow.
    assert!(m.stats().fast_forwards >= 1);
}

#[test]
fn watchdog_reset_clears_sram_but_keeps_flash() {
    let mut m = boot(WATCHDOG);
    let flash_before: Vec<u8> = (0..64)
        .filter_map(|i| m.bus.peek(0x0800_0000 + i))
        .collect();
    m.run(1_000_000);
    let flash_after: Vec<u8> = (0..64)
        .filter_map(|i| m.bus.peek(0x0800_0000 + i))
        .collect();
    assert_eq!(flash_before, flash_after);
    assert_eq!(m.bus.read(SRAM_BASE + 0x1_0000, AccessWidth::Word), Ok(0));
}

#[test]
fn dma_memcpy_uart_and_error_paths() {
    let mut m = boot(DMA);
    let report = run(&mut m, 1_000_000, None).expect("run");
    assert!(matches!(report.exit, RunExit::WfiHalt { .. }), "{report:?}");
    assert_eq!(output(&mut m), "DMA TX OK\nMEMCPY OK\nERR OK\n");
    let dma = m.bus.device_mut::<Dma>().expect("dma");
    assert_eq!(dma.transfers(), 64 + 10);
    // ch1 only fills the 16-byte UART FIFO, so ch0 and ch1 finish within a
    // few cycles of each other and share one interrupt; ch2's error is the
    // second.
    assert_eq!(m.stats().external_irqs, 2, "{:?}", m.stats());
}
