//! GDB Remote Serial Protocol server for the deterministic embedded simulator.
//!
//! Phase 4 will implement the TCP RSP stub (`?`, `g/G`, `p/P`, `m/M`, `s`,
//! `c`, `Z0/z0`, `Z2/z2`) and the `qRcmd` monitor commands (`rewind`,
//! `fault brownout`, `stats`). This crate is a placeholder so the workspace
//! layout is final from Phase 1.
#![warn(missing_docs)]

/// Default TCP port for the GDB server.
pub const DEFAULT_PORT: u16 = 3333;
