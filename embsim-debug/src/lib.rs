//! GDB Remote Serial Protocol server with reverse execution.
//!
//! * [`rsp`]: packet framing.
//! * [`debugger`]: breakpoints (`Z0`/`Z1`), write/read/access watchpoints
//!   (`Z2`/`Z3`/`Z4`),
//!   registers (`g`/`G`/`p`/`P`), memory (`m`/`M`/`X`), `s`/`c`/`vCont`,
//!   reverse step/continue (`bs`/`bc`) and `qRcmd` monitor commands
//!   (`rewind <cycles>`, `fault brownout`, `stats`), on top of the
//!   copy-on-write snapshot ring.
//! * [`server`]: TCP transport with Ctrl-C handling.
//! * [`web`]: browser front end (registers, memory, rewindable timeline).
//!
//! Breakpoints are checked by pc before each instruction rather than by
//! patching `ebreak` into memory, so they work in flash and never disturb
//! the firmware image.
#![warn(missing_docs)]

pub mod debugger;
pub mod rsp;
pub mod server;
pub mod web;

pub use debugger::{Debugger, Intervention, Response, Stop, WatchKind};

/// Default TCP port for the GDB server.
pub const DEFAULT_PORT: u16 = 3333;
