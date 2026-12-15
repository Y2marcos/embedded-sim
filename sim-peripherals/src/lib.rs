//! Memory-mapped peripherals for the deterministic embedded simulator.
//!
//! Phase 1 provides [`sram::Sram`], [`uart::Uart`], a read-only
//! [`flash::Flash`] array (the NOR program/erase controller arrives in Phase 3)
//! and the reference [`board`] memory map.
//!
//! No code in this crate reads host time; all timing is derived from the
//! `current_cycle` passed to [`sim_core::BusDevice::tick`].
#![warn(missing_docs)]

pub mod board;
pub mod flash;
mod mem;
pub mod sram;
pub mod uart;

pub use board::{Board, BoardConfig};
pub use flash::Flash;
pub use sram::Sram;
pub use uart::{Uart, UartBackend};
