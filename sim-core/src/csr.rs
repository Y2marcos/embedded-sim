//! Machine-mode control and status registers.

/// CSR addresses implemented by this hart.
pub mod addr {
    #![allow(missing_docs)]
    pub const MSTATUS: u16 = 0x300;
    pub const MISA: u16 = 0x301;
    pub const MIE: u16 = 0x304;
    pub const MTVEC: u16 = 0x305;
    pub const MSCRATCH: u16 = 0x340;
    pub const MEPC: u16 = 0x341;
    pub const MCAUSE: u16 = 0x342;
    pub const MTVAL: u16 = 0x343;
    pub const MIP: u16 = 0x344;
    pub const MCYCLE: u16 = 0xB00;
    pub const MINSTRET: u16 = 0xB02;
    pub const MCYCLEH: u16 = 0xB80;
    pub const MINSTRETH: u16 = 0xB82;
    pub const MSTATUSH: u16 = 0x310;
    pub const MCOUNTINHIBIT: u16 = 0x320;
    pub const CYCLE: u16 = 0xC00;
    pub const TIME: u16 = 0xC01;
    pub const TIMEH: u16 = 0xC81;
    pub const MCONFIGPTR: u16 = 0xF15;
    pub const INSTRET: u16 = 0xC02;
    pub const CYCLEH: u16 = 0xC80;
    pub const INSTRETH: u16 = 0xC82;
    pub const MVENDORID: u16 = 0xF11;
    pub const MARCHID: u16 = 0xF12;
    pub const MIMPID: u16 = 0xF13;
    pub const MHARTID: u16 = 0xF14;
}

/// `mstatus.MIE`.
pub const MSTATUS_MIE: u32 = 1 << 3;
/// `mstatus.MPIE`.
pub const MSTATUS_MPIE: u32 = 1 << 7;
/// `mstatus.MPP` (always M = 0b11 on this M-only hart).
pub const MSTATUS_MPP: u32 = 0b11 << 11;
const MSTATUS_WRITABLE: u32 = MSTATUS_MIE | MSTATUS_MPIE;

/// `mie`/`mip` bit for machine software interrupts.
pub const MIP_MSIP: u32 = 1 << 3;
/// `mie`/`mip` bit for machine timer interrupts.
pub const MIP_MTIP: u32 = 1 << 7;
/// `mie`/`mip` bit for machine external interrupts.
pub const MIP_MEIP: u32 = 1 << 11;
const MIE_WRITABLE: u32 = MIP_MSIP | MIP_MTIP | MIP_MEIP;

/// `misa` for RV32IMAC: MXL=1, extensions A, C, I, M.
pub const MISA_RV32IMAC: u32 = (1 << 30) | (1 << 8) | (1 << 12) | (1 << 2) | 1;

/// `mhpmcounter3..31`, `hpmcounter3..31` (and high halves) and
/// `mhpmevent3..31`: implemented as read-only zero / WARL zero.
const fn is_hpm(csr: u16) -> bool {
    let n = csr & 0x1F;
    n >= 3
        && matches!(
            csr & !0x1F,
            0xB00 | 0xB80 | 0xC00 | 0xC80 | 0x320
        )
}

/// The CSR file. Counters are 64-bit and exposed as low/high halves.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Csrs {
    /// `mstatus` (only MIE/MPIE are writable; MPP reads as M).
    pub mstatus: u32,
    /// `mtvec` (bit 1 reserved; mode in bits 1:0, 0 = direct, 1 = vectored).
    pub mtvec: u32,
    /// `mepc` (bit 0 always clear).
    pub mepc: u32,
    /// `mcause`.
    pub mcause: u32,
    /// `mtval`.
    pub mtval: u32,
    /// `mie`.
    pub mie: u32,
    /// `mip` (driven by interrupt sources; read-only to software here).
    pub mip: u32,
    /// `mscratch`.
    pub mscratch: u32,
    /// `mcycle`.
    pub mcycle: u64,
    /// `minstret`.
    pub minstret: u64,
}

impl Default for Csrs {
    fn default() -> Self {
        Self {
            mstatus: MSTATUS_MPP,
            mtvec: 0,
            mepc: 0,
            mcause: 0,
            mtval: 0,
            mie: 0,
            mip: 0,
            mscratch: 0,
            mcycle: 0,
            minstret: 0,
        }
    }
}

/// Returned when software touches a CSR it may not access.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CsrAccessError;

impl Csrs {
    /// Read a CSR. Reads have no side effects.
    pub fn read(&self, csr: u16) -> Result<u32, CsrAccessError> {
        use addr::*;
        Ok(match csr {
            MSTATUS => self.mstatus,
            MISA => MISA_RV32IMAC,
            MIE => self.mie,
            MTVEC => self.mtvec,
            MSCRATCH => self.mscratch,
            MEPC => self.mepc,
            MCAUSE => self.mcause,
            MTVAL => self.mtval,
            MIP => self.mip,
            MCYCLE | CYCLE => self.mcycle as u32,
            MCYCLEH | CYCLEH => (self.mcycle >> 32) as u32,
            MINSTRET | INSTRET => self.minstret as u32,
            MINSTRETH | INSTRETH => (self.minstret >> 32) as u32,
            MVENDORID | MARCHID | MIMPID | MHARTID | MCONFIGPTR => 0,
            // RV32 upper mstatus (MBE etc.): little-endian, all zero.
            // mcountinhibit: counters always run (WARL zero).
            MSTATUSH | MCOUNTINHIBIT => 0,
            _ if is_hpm(csr) => 0,
            _ => return Err(CsrAccessError),
        })
    }

    /// Write a CSR, applying WARL masks. Read-only CSRs are rejected.
    pub fn write(&mut self, csr: u16, value: u32) -> Result<(), CsrAccessError> {
        use addr::*;
        if csr >> 10 == 0b11 {
            return Err(CsrAccessError);
        }
        match csr {
            MSTATUS => self.mstatus = (value & MSTATUS_WRITABLE) | MSTATUS_MPP,
            MISA => {} // WARL: fixed
            MIE => self.mie = value & MIE_WRITABLE,
            // Modes >= 2 are reserved: fall back to direct.
            MTVEC => {
                self.mtvec = if value & 0b11 == 1 {
                    value & !0b10
                } else {
                    value & !0b11
                }
            }
            MSCRATCH => self.mscratch = value,
            MEPC => self.mepc = value & !1,
            MCAUSE => self.mcause = value,
            MTVAL => self.mtval = value,
            MIP => {} // pending bits are owned by the interrupt sources
            MCYCLE => self.mcycle = (self.mcycle & !0xFFFF_FFFF) | u64::from(value),
            MCYCLEH => self.mcycle = (self.mcycle & 0xFFFF_FFFF) | (u64::from(value) << 32),
            MINSTRET => self.minstret = (self.minstret & !0xFFFF_FFFF) | u64::from(value),
            MINSTRETH => self.minstret = (self.minstret & 0xFFFF_FFFF) | (u64::from(value) << 32),
            MSTATUSH | MCOUNTINHIBIT => {}
            _ if is_hpm(csr) => {}
            _ => return Err(CsrAccessError),
        }
        Ok(())
    }

    /// Base address of the trap vector.
    #[inline]
    pub fn trap_base(&self) -> u32 {
        self.mtvec & !0b11
    }
}
