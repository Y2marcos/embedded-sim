//! Library side of the `embsim` CLI: ELF loading and the traced run loop.
//! Exposed as a library so integration tests can drive it directly.
#![warn(missing_docs)]

pub mod elf;
pub mod runner;

pub use elf::{load_elf, ElfError, LoadedImage};
pub use runner::{run, RunReport};
