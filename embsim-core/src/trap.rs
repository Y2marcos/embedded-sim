//! Synchronous exceptions and interrupt cause codes (RISC-V privileged spec).

/// A synchronous exception raised by an instruction.
///
/// The payload is the value written to `mtval`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum Exception {
    /// Fetch from an address that is not 2-byte aligned.
    #[error("instruction address misaligned at {0:#010x}")]
    InstructionAddressMisaligned(u32),
    /// Fetch from an unmapped or non-executable address.
    #[error("instruction access fault at {0:#010x}")]
    InstructionAccessFault(u32),
    /// Undecodable instruction, bad CSR access, or reserved encoding (raw bits).
    #[error("illegal instruction {0:#010x}")]
    IllegalInstruction(u32),
    /// `ebreak` / `c.ebreak` (payload: pc).
    #[error("breakpoint at {0:#010x}")]
    Breakpoint(u32),
    /// Misaligned load.
    #[error("load address misaligned at {0:#010x}")]
    LoadAddressMisaligned(u32),
    /// Load from an unmapped address or faulting device.
    #[error("load access fault at {0:#010x}")]
    LoadAccessFault(u32),
    /// Misaligned store.
    #[error("store address misaligned at {0:#010x}")]
    StoreAddressMisaligned(u32),
    /// Store to an unmapped, protected or faulting address.
    #[error("store access fault at {0:#010x}")]
    StoreAccessFault(u32),
    /// `ecall` from M-mode.
    #[error("environment call from M-mode")]
    EcallFromM,
}

impl Exception {
    /// Value for `mcause` (interrupt bit clear).
    pub const fn cause(self) -> u32 {
        match self {
            Exception::InstructionAddressMisaligned(_) => 0,
            Exception::InstructionAccessFault(_) => 1,
            Exception::IllegalInstruction(_) => 2,
            Exception::Breakpoint(_) => 3,
            Exception::LoadAddressMisaligned(_) => 4,
            Exception::LoadAccessFault(_) => 5,
            Exception::StoreAddressMisaligned(_) => 6,
            Exception::StoreAccessFault(_) => 7,
            Exception::EcallFromM => 11,
        }
    }

    /// Value for `mtval`.
    pub const fn tval(self) -> u32 {
        match self {
            Exception::InstructionAddressMisaligned(v)
            | Exception::InstructionAccessFault(v)
            | Exception::IllegalInstruction(v)
            | Exception::Breakpoint(v)
            | Exception::LoadAddressMisaligned(v)
            | Exception::LoadAccessFault(v)
            | Exception::StoreAddressMisaligned(v)
            | Exception::StoreAccessFault(v) => v,
            Exception::EcallFromM => 0,
        }
    }
}

/// Interrupt cause codes (`mcause` with bit 31 set).
pub mod interrupt {
    /// Machine software interrupt.
    pub const MACHINE_SOFTWARE: u32 = 3;
    /// Machine timer interrupt.
    pub const MACHINE_TIMER: u32 = 7;
    /// Machine external interrupt.
    pub const MACHINE_EXTERNAL: u32 = 11;
}
