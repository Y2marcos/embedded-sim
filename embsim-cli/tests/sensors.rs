//! GPIO, SPI and I2C with the sensor models, driven by real firmware.

use embsim_cli::{load_elf, run};
use embsim_core::{Machine, RunExit, SnapshotRing};
use embsim_peripherals::{Board, BoardConfig, Gpio, I2c, Spi, Uart};

const ELF: &[u8] = include_bytes!("fixtures/sensors.elf");

fn board() -> Machine {
    let mut m = Board::build(BoardConfig {
        capture_uart: true,
        ..Default::default()
    })
    .expect("board");
    load_elf(&mut m, ELF).expect("load");
    m
}

fn uart(m: &mut Machine) -> String {
    m.bus.device_mut::<Uart>().expect("uart").captured_string()
}

#[test]
fn sensors_gpio_and_eeprom() {
    let mut m = board();
    m.bus
        .device_mut::<Spi>()
        .expect("spi")
        .accelerometer()
        .set(-120, 45, 981);
    m.bus
        .device_mut::<I2c>()
        .expect("i2c")
        .temp_sensor()
        .set_millicelsius(-3_250);
    m.bus
        .device_mut::<Gpio>()
        .expect("gpio")
        .schedule_input(60_000, 1, true);
    let r = run(&mut m, 5_000_000, None).expect("run");
    assert!(matches!(r.exit, RunExit::WfiHalt { .. }), "{:?}", r.exit);
    let out = uart(&mut m);
    assert!(
        out.starts_with(
            "led: blinked 3 times\n\
             accel: who_am_i=0x3d\n\
             accel: x=-120 y=45 z=981 mg\n\
             temp: who_am_i=0xa1\n\
             temp: -3.2 C\n\
             eeprom: round trip ok\n\
             i2c: 0x30 NACK\n\
             waiting for button\n\
             button pressed at mtime="
        ),
        "{out}"
    );
    let pressed_at: u64 = out
        .lines()
        .last()
        .and_then(|l| l.rsplit('=').next())
        .and_then(|v| v.parse().ok())
        .expect("mtime");
    assert!(pressed_at >= 60_000, "{pressed_at}");

    // The LED went on and off three times, at increasing cycles.
    let gpio = m.bus.device_mut::<Gpio>().expect("gpio");
    let log: Vec<(u64, u32)> = gpio.output_log().collect();
    assert_eq!(
        log.iter().map(|&(_, v)| v).collect::<Vec<_>>(),
        [1, 0, 1, 0, 1, 0]
    );
    assert!(log.windows(2).all(|w| w[0].0 < w[1].0));

    let i2c = m.bus.device_mut::<I2c>().expect("i2c");
    assert_eq!(&i2c.eeprom().bytes()[0x10..0x13], b"ok!");
    assert!(m.bus.device_mut::<Spi>().expect("spi").transfers() >= 10);
}

#[test]
fn without_a_button_press_the_firmware_sleeps_forever() {
    let mut m = board();
    let r = run(&mut m, 5_000_000, None).expect("run");
    assert!(matches!(r.exit, RunExit::WfiHalt { .. }));
    assert!(uart(&mut m).ends_with("waiting for button\n"));
    assert!(m.cycles() < 100_000, "halts instead of spinning");
}

#[test]
fn peripherals_rewind_and_replay_bit_for_bit() {
    let mut m = board();
    m.bus
        .device_mut::<Gpio>()
        .expect("gpio")
        .schedule_input(60_000, 1, true);
    let mut ring = SnapshotRing::new(2_000, 1_000);
    ring.take(&mut m);
    while !matches!(m.run(m.cycles() + 500), RunExit::WfiHalt { .. }) {
        ring.maybe_take(&mut m);
    }
    let end = m.steps();
    let final_out = uart(&mut m);
    let final_log: Vec<_> = m
        .bus
        .device_mut::<Gpio>()
        .expect("gpio")
        .output_log()
        .collect();
    let final_regs = *m.cpu.regs();
    // Go back to the middle of the sensor reads, then forward again.
    ring.seek(&mut m, end / 3).expect("seek back");
    assert!(uart(&mut m).len() < final_out.len());
    ring.seek(&mut m, end).expect("seek forward");
    assert_eq!(uart(&mut m), final_out);
    assert_eq!(
        m.bus
            .device_mut::<Gpio>()
            .expect("gpio")
            .output_log()
            .collect::<Vec<_>>(),
        final_log
    );
    assert_eq!(*m.cpu.regs(), final_regs);
}
