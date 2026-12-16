//! Library side of the `embsim` CLI: ELF loading, the traced run loop, the
//! UART socket link (Unix only) and live peripheral input.
//! Exposed as a library so integration tests can drive it directly.
#![warn(missing_docs)]

pub mod elf;
pub mod fuzz;
pub mod inputs;
pub mod link;
pub mod profile;
pub mod runner;
pub mod web;

pub use elf::{load_elf, ElfError, LoadedImage};
pub use runner::{run, RunReport};
