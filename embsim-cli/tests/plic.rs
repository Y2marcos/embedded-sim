//! PLIC priority arbitration, ties and threshold, driven by real firmware
//! with UART0 RX and DMA completion pending at the same time.

use embsim_cli::{load_elf, run};
use embsim_core::RunExit;
use embsim_peripherals::{Board, BoardConfig, Uart};

#[test]
fn plic_claims_by_priority_then_id_above_threshold() {
    let mut m = Board::build(BoardConfig {
        capture_uart: true,
        ..Default::default()
    })
    .expect("board");
    load_elf(&mut m, include_bytes!("fixtures/plic_priority.elf")).expect("load");
    m.bus
        .device_mut::<Uart>()
        .expect("uart")
        .schedule_rx(0, b"x");
    let r = run(&mut m, 5_000_000, None).expect("run");
    assert!(matches!(r.exit, RunExit::WfiHalt { .. }), "{:?}", r.exit);
    let out = m.bus.device_mut::<Uart>().expect("uart").captured_string();
    assert_eq!(
        out,
        "dma>uart: 2 1\n\
         uart>dma: 1 2\n\
         tie: 1 2\n\
         threshold4: 2\n\
         first trap: 2\n"
    );
}
