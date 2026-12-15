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
//! * [`faults`]: TOML fault scripts and the fault injector.
//! * [`board`]: the reference memory map.
//!
//! No code in this crate reads host time; all timing is derived from the
//! `current_cycle` passed to [`sim_core::BusDevice::tick`].
#![warn(missing_docs)]

pub mod board;
pub mod clint;
pub mod dma;
pub mod faults;
pub mod flash;
pub mod iwdg;
mod mem;
pub mod plic;
mod regs;
pub mod sram;
pub mod sysctl;
pub mod uart;

pub use board::{Board, BoardConfig};
pub use clint::Clint;
pub use dma::Dma;
pub use flash::Flash;
pub use iwdg::Iwdg;
pub use plic::Plic;
pub use sram::Sram;
pub use sysctl::SysCtl;
pub use uart::{Uart, UartBackend};
