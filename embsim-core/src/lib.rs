//! `embsim-core`: the processor side of the deterministic embedded simulator.
//!
//! * [`cpu`]: RV32IMAFDC hart with Machine-mode CSRs and precise traps.
//! * [`fpu`]: F/D arithmetic in software (bit-exact on every host).
//! * [`decode`]: instruction decoder producing compact [`decode::DecodedOp`]s
//!   (compressed instructions are expanded to their 32-bit equivalents).
//! * [`dcache`]: halfword-indexed decode cache with range invalidation.
//! * [`bus`]: the [`bus::BusDevice`] trait and the [`bus::SystemBus`] MMIO router.
//! * [`machine`]: a CPU wired to a bus, with a cycle-bounded run loop.
//!
//! The crate is `#![no_std]` (with `alloc`) when the default `std` feature is
//! disabled. Nothing in here reads host time: the only notion of time is the
//! virtual cycle counter.
#![cfg_attr(not(feature = "std"), no_std)]
#![warn(missing_docs)]

extern crate alloc;

pub mod bus;
pub mod clock;
pub mod cpu;
pub mod csr;
pub mod dcache;
pub mod decode;
pub mod fpu;
pub mod machine;
pub mod snapshot;
pub mod trap;

pub use bus::{
    AccessWidth, BusDevice, BusFault, BusMaster, DirtyPages, InterruptController, PagedMemory,
    ResetCause, SystemBus, SystemRequest,
};
pub use clock::{ClockHandle, VirtualClock};
pub use cpu::{Cpu, StepOutcome};
pub use machine::{Machine, MachineState, RunExit};
pub use snapshot::{Snapshot, SnapshotRing};
pub use trap::Exception;
