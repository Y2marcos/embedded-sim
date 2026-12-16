#![allow(unsafe_code)] // a counting #[global_allocator] needs unsafe impl GlobalAlloc
//! Constraint check: the execution hot loop (`Cpu::step` + `SystemBus`
//! read/write + device ticks) performs zero heap allocations.
//!
//! This file holds a single test because the counting allocator is global.

use embsim_cli::load_elf;
use embsim_core::RunExit;
use embsim_peripherals::{Board, BoardConfig};
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering};

struct Counting;
static ALLOCS: AtomicUsize = AtomicUsize::new(0);

// Forwards to the system allocator and counts calls.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        ALLOCS.fetch_add(1, Ordering::Relaxed);
        // SAFETY: same contract as the caller's.
        unsafe { System.alloc(layout) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        // SAFETY: same contract as the caller's.
        unsafe { System.dealloc(ptr, layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        ALLOCS.fetch_add(1, Ordering::Relaxed);
        // SAFETY: same contract as the caller's.
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static GLOBAL: Counting = Counting;

#[test]
fn hot_loop_does_not_allocate() {
    let mut m = Board::build(BoardConfig::default()).expect("board");
    load_elf(&mut m, include_bytes!("fixtures/hello_c.elf")).expect("load");
    let before = ALLOCS.load(Ordering::Relaxed);
    let exit = m.run(1_000_000);
    let after = ALLOCS.load(Ordering::Relaxed);
    assert!(matches!(exit, RunExit::WfiHalt { .. }), "{exit:?}");
    assert!(m.cpu.csrs.minstret > 4_000);
    assert_eq!(after - before, 0, "allocations during Machine::run");

    // Interrupt-heavy firmware: scheduler, CLINT, PLIC, nesting, fast-forward.
    let mut m = Board::build(BoardConfig::default()).expect("board");
    load_elf(&mut m, include_bytes!("fixtures/irq_nested.elf")).expect("load");
    let uart = m
        .bus
        .device_mut::<embsim_peripherals::Uart>()
        .expect("uart");
    uart.schedule_rx(10_000, b"x");
    uart.schedule_rx(400_000, b"y");
    let before = ALLOCS.load(Ordering::Relaxed);
    let exit = m.run(5_000_000);
    let after = ALLOCS.load(Ordering::Relaxed);
    assert!(matches!(exit, RunExit::WfiHalt { .. }), "{exit:?}");
    assert_eq!(m.stats().external_irqs, 2);
    assert_eq!(after - before, 0, "allocations during interrupt-driven run");

    // DMA bus mastering, the watchdog cold reset path, atomics/counters
    // under timer interrupts, and FreeRTOS context switching.
    for elf in [
        &include_bytes!("fixtures/dma.elf")[..],
        &include_bytes!("fixtures/watchdog.elf")[..],
        &include_bytes!("fixtures/atomics.elf")[..],
        &include_bytes!("fixtures/freertos.elf")[..],
        &include_bytes!("fixtures/sensors.elf")[..],
    ] {
        let mut m = Board::build(BoardConfig::default()).expect("board");
        load_elf(&mut m, elf).expect("load");
        let before = ALLOCS.load(Ordering::Relaxed);
        let exit = m.run(5_000_000);
        let after = ALLOCS.load(Ordering::Relaxed);
        assert!(matches!(exit, RunExit::WfiHalt { .. }), "{exit:?}");
        assert_eq!(
            after - before,
            0,
            "allocations during DMA / watchdog / atomics / FreeRTOS run"
        );
    }

    // Zephyr: tickless kernel timer, PLIC, ns16550 console, context switches.
    let mut m = Board::build(BoardConfig::default()).expect("board");
    load_elf(&mut m, include_bytes!("fixtures/zephyr_philosophers.elf")).expect("load");
    m.run(1_000_000); // boot, device init and first allocations-free switch
    let before = ALLOCS.load(Ordering::Relaxed);
    let exit = m.run(10_000_000);
    let after = ALLOCS.load(Ordering::Relaxed);
    assert!(matches!(exit, RunExit::CycleLimit), "{exit:?}");
    assert_eq!(after - before, 0, "allocations during Zephyr run");

    // Flash program/erase, stalls, brownout with partial corruption, bit flips.
    for script in [
        include_str!("../../firmware/faults/erase_brownout.toml"),
        include_str!("../../firmware/faults/bitflip.toml"),
    ] {
        let mut m = Board::build(BoardConfig::default()).expect("board");
        load_elf(&mut m, include_bytes!("fixtures/ota.elf")).expect("load");
        embsim_peripherals::faults::FaultScript::from_toml(script)
            .expect("script")
            .install(&mut m, embsim_peripherals::board::map::FAULT_BASE)
            .expect("install");
        let before = ALLOCS.load(Ordering::Relaxed);
        let exit = m.run(20_000_000);
        let after = ALLOCS.load(Ordering::Relaxed);
        assert!(matches!(exit, RunExit::WfiHalt { .. }), "{exit:?}");
        assert_eq!(m.stats().brownouts, 1);
        assert_eq!(after - before, 0, "allocations during flash/fault run");
    }
}
