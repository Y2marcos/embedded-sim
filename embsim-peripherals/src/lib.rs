//! Memory-mapped peripherals for the deterministic embedded simulator.
//!
//! * [`sram::Sram`]: SRAM with dirty-page tracking.
//! * [`uart::Uart`]: UART0 with FIFOs, baud timing and IRQ.
//! * [`clint::Clint`]: `msip` and the `mtime`/`mtimecmp` timer.
//! * [`plic::Plic`]: external interrupt priority arbitration.
//! * [`dma::Dma`]: 4-channel bus-master DMA.
//! * [`iwdg::Iwdg`]: independent watchdog (cold reset).
//! * [`flash::Flash`]: NOR flash array with program/erase controller.
//! * [`sysctl::SysCtl`]: reset cause and software reset.
//! * [`gpio::Gpio`], [`spi::Spi`], [`i2c::I2c`]: GPIO with edge interrupts,
//!   SPI and I2C controllers with the [`sensors`] models attached.
//! * [`mesh`]: several boards in lockstep with linked UARTs.
//! * [`faults`]: TOML fault scripts and the fault injector.
//! * [`stimulus`]: recorded sensor/GPIO/UART input traces and their player.
//! * [`board`]: the reference memory map.
//!
//! No code in this crate reads host time; all timing is derived from the
//! `current_cycle` passed to [`embsim_core::BusDevice::tick`].
#![warn(missing_docs)]

/// Implements `save_state`/`restore_state` for a device whose whole struct
/// is its state (it must be `Clone + 'static`).
macro_rules! whole_state {
    () => {
        fn save_state(&self) -> Option<Box<dyn std::any::Any>> {
            Some(Box::new(self.clone()))
        }
        fn restore_state(&mut self, state: &dyn std::any::Any) {
            if let Some(s) = state.downcast_ref::<Self>() {
                *self = s.clone();
            }
        }
    };
}

pub mod board;
pub mod clint;
pub mod dma;
pub mod faults;
pub mod flash;
pub mod gpio;
pub mod i2c;
pub mod iwdg;
mod mem;
pub mod mesh;
pub mod ns16550;
pub mod plic;
mod regs;
pub mod sensors;
pub mod spi;
pub mod sram;
pub mod stimulus;
pub mod sysctl;
pub mod uart;

pub use board::{Board, BoardConfig};
pub use clint::Clint;
pub use dma::Dma;
pub use flash::Flash;
pub use gpio::Gpio;
pub use i2c::I2c;
pub use iwdg::Iwdg;
pub use ns16550::Ns16550;
pub use plic::Plic;
pub use spi::Spi;
pub use sram::Sram;
pub use stimulus::{InputPlayer, InputTrace, Stimulus};
pub use sysctl::SysCtl;
pub use uart::{Uart, UartBackend};
