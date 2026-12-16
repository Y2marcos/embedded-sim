//! RV32IMAFDC instruction decoder.
//!
//! Every instruction (32-bit or compressed) decodes into one [`DecodedOp`].
//! Compressed instructions are expanded to the equivalent base-ISA operation,
//! so the executor only knows about one instruction set. Immediates are
//! pre-sign-extended. The enum is `Copy` and 12 bytes, which keeps the decode
//! cache dense.

use crate::bus::AccessWidth;
use core::fmt;

/// Register index (0..=31).
pub type Reg = u8;

/// Integer ALU operation (RV32I register/immediate ops plus the M extension).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum AluOp {
    Add,
    Sub,
    Sll,
    Slt,
    Sltu,
    Xor,
    Srl,
    Sra,
    Or,
    And,
    Mul,
    Mulh,
    Mulhsu,
    Mulhu,
    Div,
    Divu,
    Rem,
    Remu,
}

/// Branch condition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum BranchCond {
    Eq,
    Ne,
    Lt,
    Ge,
    Ltu,
    Geu,
}

/// Load flavour (width plus sign extension).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum LoadKind {
    Byte,
    HalfWord,
    Word,
    ByteUnsigned,
    HalfWordUnsigned,
}

impl LoadKind {
    /// Bus access width for this load.
    pub const fn width(self) -> AccessWidth {
        match self {
            LoadKind::Byte | LoadKind::ByteUnsigned => AccessWidth::Byte,
            LoadKind::HalfWord | LoadKind::HalfWordUnsigned => AccessWidth::HalfWord,
            LoadKind::Word => AccessWidth::Word,
        }
    }
}

/// A-extension read-modify-write operation (`amo<op>.w`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum AmoOp {
    Swap,
    Add,
    Xor,
    And,
    Or,
    Min,
    Max,
    Minu,
    Maxu,
}

impl AmoOp {
    /// New memory value from the old value `m` and the register operand `r`.
    #[inline]
    pub fn apply(self, m: u32, r: u32) -> u32 {
        match self {
            AmoOp::Swap => r,
            AmoOp::Add => m.wrapping_add(r),
            AmoOp::Xor => m ^ r,
            AmoOp::And => m & r,
            AmoOp::Or => m | r,
            AmoOp::Min => (m as i32).min(r as i32) as u32,
            AmoOp::Max => (m as i32).max(r as i32) as u32,
            AmoOp::Minu => m.min(r),
            AmoOp::Maxu => m.max(r),
        }
    }

    /// Assembler mnemonic suffix.
    pub const fn name(self) -> &'static str {
        match self {
            AmoOp::Swap => "swap",
            AmoOp::Add => "add",
            AmoOp::Xor => "xor",
            AmoOp::And => "and",
            AmoOp::Or => "or",
            AmoOp::Min => "min",
            AmoOp::Max => "max",
            AmoOp::Minu => "minu",
            AmoOp::Maxu => "maxu",
        }
    }
}

/// Zicsr operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum CsrOp {
    ReadWrite,
    ReadSet,
    ReadClear,
}

/// F/D extension operation. Which register file the operands and the
/// result live in follows from the operation (see [`FpOp::int_result`] and
/// [`FpOp::int_source`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum FpOp {
    Add,
    Sub,
    Mul,
    Div,
    Sqrt,
    /// `fsgnj`
    SgnJ,
    /// `fsgnjn`
    SgnJN,
    /// `fsgnjx`
    SgnJX,
    Min,
    Max,
    /// `fmadd`: `rs1 * rs2 + rs3`
    MAdd,
    /// `fmsub`: `rs1 * rs2 - rs3`
    MSub,
    /// `fnmsub`: `-(rs1 * rs2) + rs3`
    NMSub,
    /// `fnmadd`: `-(rs1 * rs2) - rs3`
    NMAdd,
    /// `fcvt.w.{s,d}`: float to signed 32-bit integer.
    CvtToW,
    /// `fcvt.wu.{s,d}`
    CvtToWu,
    /// `fcvt.{s,d}.w`: signed 32-bit integer to float.
    CvtFromW,
    /// `fcvt.{s,d}.wu`
    CvtFromWu,
    /// `fcvt.s.d` (with `double = false`) or `fcvt.d.s` (`double = true`):
    /// convert from the other format into this one.
    CvtFmt,
    /// `fmv.x.w`: raw bits of a single to an integer register.
    MvToX,
    /// `fmv.w.x`
    MvFromX,
    Eq,
    Lt,
    Le,
    Class,
}

impl FpOp {
    /// The result goes to an integer register.
    pub const fn int_result(self) -> bool {
        matches!(
            self,
            FpOp::CvtToW
                | FpOp::CvtToWu
                | FpOp::MvToX
                | FpOp::Eq
                | FpOp::Lt
                | FpOp::Le
                | FpOp::Class
        )
    }

    /// `rs1` is an integer register.
    pub const fn int_source(self) -> bool {
        matches!(self, FpOp::CvtFromW | FpOp::CvtFromWu | FpOp::MvFromX)
    }

    /// Whether the rounding-mode field is meaningful (and so must be valid).
    pub const fn uses_rm(self) -> bool {
        matches!(
            self,
            FpOp::Add
                | FpOp::Sub
                | FpOp::Mul
                | FpOp::Div
                | FpOp::Sqrt
                | FpOp::MAdd
                | FpOp::MSub
                | FpOp::NMSub
                | FpOp::NMAdd
                | FpOp::CvtToW
                | FpOp::CvtToWu
                | FpOp::CvtFromW
                | FpOp::CvtFromWu
                | FpOp::CvtFmt
        )
    }
}

/// A decoded instruction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum DecodedOp {
    Lui {
        rd: Reg,
        imm: u32,
    },
    Auipc {
        rd: Reg,
        imm: u32,
    },
    Jal {
        rd: Reg,
        imm: i32,
    },
    Jalr {
        rd: Reg,
        rs1: Reg,
        imm: i32,
    },
    Branch {
        cond: BranchCond,
        rs1: Reg,
        rs2: Reg,
        imm: i32,
    },
    Load {
        kind: LoadKind,
        rd: Reg,
        rs1: Reg,
        imm: i32,
    },
    Store {
        width: AccessWidth,
        rs1: Reg,
        rs2: Reg,
        imm: i32,
    },
    AluImm {
        op: AluOp,
        rd: Reg,
        rs1: Reg,
        imm: i32,
    },
    Alu {
        op: AluOp,
        rd: Reg,
        rs1: Reg,
        rs2: Reg,
    },
    /// `src` is `rs1`, or the 5-bit zero-extended immediate when `imm` is set.
    Csr {
        op: CsrOp,
        rd: Reg,
        src: u8,
        imm: bool,
        csr: u16,
    },
    /// `lr.w rd, (rs1)` (A extension; aq/rl are no-ops on one hart).
    LoadReserved {
        rd: Reg,
        rs1: Reg,
    },
    /// `sc.w rd, rs2, (rs1)`.
    StoreConditional {
        rd: Reg,
        rs1: Reg,
        rs2: Reg,
    },
    /// `amo<op>.w rd, rs2, (rs1)`.
    Amo {
        op: AmoOp,
        rd: Reg,
        rs1: Reg,
        rs2: Reg,
    },
    /// `flw` / `fld` (F/D extensions).
    FLoad {
        rd: Reg,
        rs1: Reg,
        imm: i32,
        double: bool,
    },
    /// `fsw` / `fsd`.
    FStore {
        rs1: Reg,
        rs2: Reg,
        imm: i32,
        double: bool,
    },
    /// Any other F/D instruction. `rm` is the raw rounding-mode field
    /// (7 = dynamic, from `frm`); `double` selects the D format.
    Fp {
        op: FpOp,
        rd: Reg,
        rs1: Reg,
        rs2: Reg,
        rs3: Reg,
        rm: u8,
        double: bool,
    },
    Fence,
    FenceI,
    Ecall,
    Ebreak,
    Mret,
    Wfi,
    /// Undecodable; `raw` is the instruction bits (goes to `mtval`).
    Illegal {
        raw: u32,
    },
}

/// Instruction length in bytes for the given low halfword (2 or 4).
#[inline]
pub const fn instruction_len(low_half: u16) -> u32 {
    if low_half & 0b11 == 0b11 {
        4
    } else {
        2
    }
}

#[inline]
const fn bits(x: u32, hi: u32, lo: u32) -> u32 {
    (x >> lo) & ((1 << (hi - lo + 1)) - 1)
}

/// Sign-extend the low `width` bits of `x`.
#[inline]
const fn sext(x: u32, width: u32) -> i32 {
    let s = 32 - width;
    ((x << s) as i32) >> s
}

/// Decode a 32-bit (non-compressed) instruction.
pub fn decode32(inst: u32) -> DecodedOp {
    let illegal = DecodedOp::Illegal { raw: inst };
    let rd = bits(inst, 11, 7) as Reg;
    let rs1 = bits(inst, 19, 15) as Reg;
    let rs2 = bits(inst, 24, 20) as Reg;
    let f3 = bits(inst, 14, 12);
    let f7 = bits(inst, 31, 25);
    let imm_i = sext(inst >> 20, 12);
    let imm_s = sext((bits(inst, 31, 25) << 5) | bits(inst, 11, 7), 12);
    let imm_b = sext(
        (bits(inst, 31, 31) << 12)
            | (bits(inst, 7, 7) << 11)
            | (bits(inst, 30, 25) << 5)
            | (bits(inst, 11, 8) << 1),
        13,
    );
    let imm_j = sext(
        (bits(inst, 31, 31) << 20)
            | (bits(inst, 19, 12) << 12)
            | (bits(inst, 20, 20) << 11)
            | (bits(inst, 30, 21) << 1),
        21,
    );

    match inst & 0x7F {
        0x37 => DecodedOp::Lui {
            rd,
            imm: inst & 0xFFFF_F000,
        },
        0x17 => DecodedOp::Auipc {
            rd,
            imm: inst & 0xFFFF_F000,
        },
        0x6F => DecodedOp::Jal { rd, imm: imm_j },
        0x67 if f3 == 0 => DecodedOp::Jalr {
            rd,
            rs1,
            imm: imm_i,
        },
        0x63 => {
            let cond = match f3 {
                0 => BranchCond::Eq,
                1 => BranchCond::Ne,
                4 => BranchCond::Lt,
                5 => BranchCond::Ge,
                6 => BranchCond::Ltu,
                7 => BranchCond::Geu,
                _ => return illegal,
            };
            DecodedOp::Branch {
                cond,
                rs1,
                rs2,
                imm: imm_b,
            }
        }
        0x03 => {
            let kind = match f3 {
                0 => LoadKind::Byte,
                1 => LoadKind::HalfWord,
                2 => LoadKind::Word,
                4 => LoadKind::ByteUnsigned,
                5 => LoadKind::HalfWordUnsigned,
                _ => return illegal,
            };
            DecodedOp::Load {
                kind,
                rd,
                rs1,
                imm: imm_i,
            }
        }
        0x23 => {
            let width = match f3 {
                0 => AccessWidth::Byte,
                1 => AccessWidth::HalfWord,
                2 => AccessWidth::Word,
                _ => return illegal,
            };
            DecodedOp::Store {
                width,
                rs1,
                rs2,
                imm: imm_s,
            }
        }
        0x13 => {
            let (op, imm) = match (f3, f7) {
                (0, _) => (AluOp::Add, imm_i),
                (2, _) => (AluOp::Slt, imm_i),
                (3, _) => (AluOp::Sltu, imm_i),
                (4, _) => (AluOp::Xor, imm_i),
                (6, _) => (AluOp::Or, imm_i),
                (7, _) => (AluOp::And, imm_i),
                (1, 0x00) => (AluOp::Sll, rs2 as i32),
                (5, 0x00) => (AluOp::Srl, rs2 as i32),
                (5, 0x20) => (AluOp::Sra, rs2 as i32),
                _ => return illegal,
            };
            DecodedOp::AluImm { op, rd, rs1, imm }
        }
        0x33 => {
            let op = match (f7, f3) {
                (0x00, 0) => AluOp::Add,
                (0x20, 0) => AluOp::Sub,
                (0x00, 1) => AluOp::Sll,
                (0x00, 2) => AluOp::Slt,
                (0x00, 3) => AluOp::Sltu,
                (0x00, 4) => AluOp::Xor,
                (0x00, 5) => AluOp::Srl,
                (0x20, 5) => AluOp::Sra,
                (0x00, 6) => AluOp::Or,
                (0x00, 7) => AluOp::And,
                (0x01, 0) => AluOp::Mul,
                (0x01, 1) => AluOp::Mulh,
                (0x01, 2) => AluOp::Mulhsu,
                (0x01, 3) => AluOp::Mulhu,
                (0x01, 4) => AluOp::Div,
                (0x01, 5) => AluOp::Divu,
                (0x01, 6) => AluOp::Rem,
                (0x01, 7) => AluOp::Remu,
                _ => return illegal,
            };
            DecodedOp::Alu { op, rd, rs1, rs2 }
        }
        0x2F if f3 == 2 => {
            let op = match bits(inst, 31, 27) {
                0b00010 if rs2 == 0 => return DecodedOp::LoadReserved { rd, rs1 },
                0b00011 => return DecodedOp::StoreConditional { rd, rs1, rs2 },
                0b00001 => AmoOp::Swap,
                0b00000 => AmoOp::Add,
                0b00100 => AmoOp::Xor,
                0b01100 => AmoOp::And,
                0b01000 => AmoOp::Or,
                0b10000 => AmoOp::Min,
                0b10100 => AmoOp::Max,
                0b11000 => AmoOp::Minu,
                0b11100 => AmoOp::Maxu,
                _ => return illegal,
            };
            DecodedOp::Amo { op, rd, rs1, rs2 }
        }
        0x07 if f3 == 2 || f3 == 3 => DecodedOp::FLoad {
            rd,
            rs1,
            imm: imm_i,
            double: f3 == 3,
        },
        0x27 if f3 == 2 || f3 == 3 => DecodedOp::FStore {
            rs1,
            rs2,
            imm: imm_s,
            double: f3 == 3,
        },
        0x43 | 0x47 | 0x4B | 0x4F => {
            let fmt = bits(inst, 26, 25);
            if fmt > 1 {
                return illegal;
            }
            let op = match inst & 0x7F {
                0x43 => FpOp::MAdd,
                0x47 => FpOp::MSub,
                0x4B => FpOp::NMSub,
                _ => FpOp::NMAdd,
            };
            fp(op, rd, rs1, rs2, bits(inst, 31, 27) as Reg, f3, fmt == 1)
        }
        0x53 => decode_op_fp(inst, rd, rs1, rs2, f3, f7).unwrap_or(illegal),
        0x0F => match f3 {
            0 => DecodedOp::Fence,
            1 => DecodedOp::FenceI,
            _ => illegal,
        },
        0x73 => {
            let csr = (inst >> 20) as u16;
            match f3 {
                0 => match inst {
                    0x0000_0073 => DecodedOp::Ecall,
                    0x0010_0073 => DecodedOp::Ebreak,
                    0x3020_0073 => DecodedOp::Mret,
                    0x1050_0073 => DecodedOp::Wfi,
                    _ => illegal,
                },
                1 => DecodedOp::Csr {
                    op: CsrOp::ReadWrite,
                    rd,
                    src: rs1,
                    imm: false,
                    csr,
                },
                2 => DecodedOp::Csr {
                    op: CsrOp::ReadSet,
                    rd,
                    src: rs1,
                    imm: false,
                    csr,
                },
                3 => DecodedOp::Csr {
                    op: CsrOp::ReadClear,
                    rd,
                    src: rs1,
                    imm: false,
                    csr,
                },
                5 => DecodedOp::Csr {
                    op: CsrOp::ReadWrite,
                    rd,
                    src: rs1,
                    imm: true,
                    csr,
                },
                6 => DecodedOp::Csr {
                    op: CsrOp::ReadSet,
                    rd,
                    src: rs1,
                    imm: true,
                    csr,
                },
                7 => DecodedOp::Csr {
                    op: CsrOp::ReadClear,
                    rd,
                    src: rs1,
                    imm: true,
                    csr,
                },
                _ => illegal,
            }
        }
        _ => illegal,
    }
}

fn fp(op: FpOp, rd: Reg, rs1: Reg, rs2: Reg, rs3: Reg, rm: u32, double: bool) -> DecodedOp {
    DecodedOp::Fp {
        op,
        rd,
        rs1,
        rs2,
        rs3,
        rm: rm as u8,
        double,
    }
}

/// The OP-FP major opcode (`0x53`).
fn decode_op_fp(inst: u32, rd: Reg, rs1: Reg, rs2: Reg, f3: u32, f7: u32) -> Option<DecodedOp> {
    let double = match f7 & 0b11 {
        0 => false,
        1 => true,
        _ => return None,
    };
    let op = match (f7 >> 2, f3, rs2) {
        (0b00000, _, _) => FpOp::Add,
        (0b00001, _, _) => FpOp::Sub,
        (0b00010, _, _) => FpOp::Mul,
        (0b00011, _, _) => FpOp::Div,
        (0b01011, _, 0) => FpOp::Sqrt,
        (0b00100, 0, _) => FpOp::SgnJ,
        (0b00100, 1, _) => FpOp::SgnJN,
        (0b00100, 2, _) => FpOp::SgnJX,
        (0b00101, 0, _) => FpOp::Min,
        (0b00101, 1, _) => FpOp::Max,
        (0b10100, 2, _) => FpOp::Eq,
        (0b10100, 1, _) => FpOp::Lt,
        (0b10100, 0, _) => FpOp::Le,
        (0b11000, _, 0) => FpOp::CvtToW,
        (0b11000, _, 1) => FpOp::CvtToWu,
        (0b11010, _, 0) => FpOp::CvtFromW,
        (0b11010, _, 1) => FpOp::CvtFromWu,
        // fcvt.s.d has fmt = S and rs2 = D; fcvt.d.s the reverse.
        (0b01000, _, 1) if !double => FpOp::CvtFmt,
        (0b01000, _, 0) if double => FpOp::CvtFmt,
        // fmv.x.d / fmv.d.x exist only on RV64.
        (0b11100, 0, 0) if !double => FpOp::MvToX,
        (0b11100, 1, 0) => FpOp::Class,
        (0b11110, 0, 0) if !double => FpOp::MvFromX,
        _ => return None,
    };
    let _ = inst;
    Some(fp(op, rd, rs1, rs2, 0, f3, double))
}

/// Decode a 16-bit compressed instruction (RV32C, including the F and D
/// load/store forms).
pub fn decode16(inst: u16) -> DecodedOp {
    let i = u32::from(inst);
    let illegal = DecodedOp::Illegal { raw: i };
    let f3 = bits(i, 15, 13);
    // "Prime" registers x8..x15.
    let rd_p = (8 + bits(i, 4, 2)) as Reg;
    let rs1_p = (8 + bits(i, 9, 7)) as Reg;
    let rd = bits(i, 11, 7) as Reg;
    let rs2 = bits(i, 6, 2) as Reg;
    let imm6 = sext((bits(i, 12, 12) << 5) | bits(i, 6, 2), 6);
    let cj = || {
        sext(
            (bits(i, 12, 12) << 11)
                | (bits(i, 11, 11) << 4)
                | (bits(i, 10, 9) << 8)
                | (bits(i, 8, 8) << 10)
                | (bits(i, 7, 7) << 6)
                | (bits(i, 6, 6) << 7)
                | (bits(i, 5, 3) << 1)
                | (bits(i, 2, 2) << 5),
            12,
        )
    };
    let cb = || {
        sext(
            (bits(i, 12, 12) << 8)
                | (bits(i, 11, 10) << 3)
                | (bits(i, 6, 5) << 6)
                | (bits(i, 4, 3) << 1)
                | (bits(i, 2, 2) << 5),
            9,
        )
    };
    // c.lw / c.sw offset: uimm[5:3]=12:10, uimm[2]=6, uimm[6]=5
    let clw = ((bits(i, 12, 10) << 3) | (bits(i, 6, 6) << 2) | (bits(i, 5, 5) << 6)) as i32;
    // c.fld / c.fsd offset: uimm[5:3]=12:10, uimm[7:6]=6:5
    let cld = ((bits(i, 12, 10) << 3) | (bits(i, 6, 5) << 6)) as i32;
    // c.lwsp / c.flwsp and c.fldsp offsets
    let lwsp = ((bits(i, 12, 12) << 5) | (bits(i, 6, 4) << 2) | (bits(i, 3, 2) << 6)) as i32;
    let ldsp = ((bits(i, 12, 12) << 5) | (bits(i, 6, 5) << 3) | (bits(i, 4, 2) << 6)) as i32;
    // c.swsp / c.fswsp and c.fsdsp offsets
    let swsp = ((bits(i, 12, 9) << 2) | (bits(i, 8, 7) << 6)) as i32;
    let sdsp = ((bits(i, 12, 10) << 3) | (bits(i, 9, 7) << 6)) as i32;

    match (i & 0b11, f3) {
        // ---------------- Quadrant 0 ----------------
        (0b00, 0b000) => {
            let nzuimm = (bits(i, 12, 11) << 4)
                | (bits(i, 10, 7) << 6)
                | (bits(i, 6, 6) << 2)
                | (bits(i, 5, 5) << 3);
            if nzuimm == 0 {
                return illegal; // includes the all-zero instruction
            }
            DecodedOp::AluImm {
                op: AluOp::Add,
                rd: rd_p,
                rs1: 2,
                imm: nzuimm as i32,
            }
        }
        (0b00, 0b001) => DecodedOp::FLoad {
            rd: rd_p,
            rs1: rs1_p,
            imm: cld,
            double: true,
        }, // c.fld
        (0b00, 0b010) => DecodedOp::Load {
            kind: LoadKind::Word,
            rd: rd_p,
            rs1: rs1_p,
            imm: clw,
        },
        (0b00, 0b011) => DecodedOp::FLoad {
            rd: rd_p,
            rs1: rs1_p,
            imm: clw,
            double: false,
        }, // c.flw
        (0b00, 0b101) => DecodedOp::FStore {
            rs1: rs1_p,
            rs2: rd_p,
            imm: cld,
            double: true,
        }, // c.fsd
        (0b00, 0b111) => DecodedOp::FStore {
            rs1: rs1_p,
            rs2: rd_p,
            imm: clw,
            double: false,
        }, // c.fsw
        (0b00, 0b110) => DecodedOp::Store {
            width: AccessWidth::Word,
            rs1: rs1_p,
            rs2: rd_p,
            imm: clw,
        },
        // ---------------- Quadrant 1 ----------------
        (0b01, 0b000) => DecodedOp::AluImm {
            op: AluOp::Add,
            rd,
            rs1: rd,
            imm: imm6,
        }, // c.addi / c.nop
        (0b01, 0b001) => DecodedOp::Jal { rd: 1, imm: cj() }, // c.jal
        (0b01, 0b010) => DecodedOp::AluImm {
            op: AluOp::Add,
            rd,
            rs1: 0,
            imm: imm6,
        }, // c.li
        (0b01, 0b011) if rd == 2 => {
            let nzimm = sext(
                (bits(i, 12, 12) << 9)
                    | (bits(i, 6, 6) << 4)
                    | (bits(i, 5, 5) << 6)
                    | (bits(i, 4, 3) << 7)
                    | (bits(i, 2, 2) << 5),
                10,
            );
            if nzimm == 0 {
                return illegal;
            }
            DecodedOp::AluImm {
                op: AluOp::Add,
                rd: 2,
                rs1: 2,
                imm: nzimm,
            } // c.addi16sp
        }
        (0b01, 0b011) => {
            if imm6 == 0 {
                return illegal;
            }
            DecodedOp::Lui {
                rd,
                imm: (imm6 << 12) as u32,
            } // c.lui
        }
        (0b01, 0b100) => {
            let shamt = bits(i, 6, 2) as i32;
            match bits(i, 11, 10) {
                0b00 if bits(i, 12, 12) == 0 => DecodedOp::AluImm {
                    op: AluOp::Srl,
                    rd: rs1_p,
                    rs1: rs1_p,
                    imm: shamt,
                },
                0b01 if bits(i, 12, 12) == 0 => DecodedOp::AluImm {
                    op: AluOp::Sra,
                    rd: rs1_p,
                    rs1: rs1_p,
                    imm: shamt,
                },
                0b10 => DecodedOp::AluImm {
                    op: AluOp::And,
                    rd: rs1_p,
                    rs1: rs1_p,
                    imm: imm6,
                },
                0b11 if bits(i, 12, 12) == 0 => {
                    let op = match bits(i, 6, 5) {
                        0b00 => AluOp::Sub,
                        0b01 => AluOp::Xor,
                        0b10 => AluOp::Or,
                        _ => AluOp::And,
                    };
                    DecodedOp::Alu {
                        op,
                        rd: rs1_p,
                        rs1: rs1_p,
                        rs2: rd_p,
                    }
                }
                _ => illegal, // RV32: shamt[5] set, or RV64-only subw/addw
            }
        }
        (0b01, 0b101) => DecodedOp::Jal { rd: 0, imm: cj() }, // c.j
        (0b01, 0b110) => DecodedOp::Branch {
            cond: BranchCond::Eq,
            rs1: rs1_p,
            rs2: 0,
            imm: cb(),
        },
        (0b01, 0b111) => DecodedOp::Branch {
            cond: BranchCond::Ne,
            rs1: rs1_p,
            rs2: 0,
            imm: cb(),
        },
        // ---------------- Quadrant 2 ----------------
        (0b10, 0b000) if bits(i, 12, 12) == 0 => DecodedOp::AluImm {
            op: AluOp::Sll,
            rd,
            rs1: rd,
            imm: rs2 as i32,
        },
        (0b10, 0b001) => DecodedOp::FLoad {
            rd,
            rs1: 2,
            imm: ldsp,
            double: true,
        }, // c.fldsp
        (0b10, 0b010) => {
            if rd == 0 {
                return illegal;
            }
            DecodedOp::Load {
                kind: LoadKind::Word,
                rd,
                rs1: 2,
                imm: lwsp,
            }
        }
        (0b10, 0b011) => DecodedOp::FLoad {
            rd,
            rs1: 2,
            imm: lwsp,
            double: false,
        }, // c.flwsp
        (0b10, 0b101) => DecodedOp::FStore {
            rs1: 2,
            rs2,
            imm: sdsp,
            double: true,
        }, // c.fsdsp
        (0b10, 0b111) => DecodedOp::FStore {
            rs1: 2,
            rs2,
            imm: swsp,
            double: false,
        }, // c.fswsp
        (0b10, 0b100) => match (bits(i, 12, 12), rd, rs2) {
            (0, 0, 0) => illegal,
            (0, _, 0) => DecodedOp::Jalr {
                rd: 0,
                rs1: rd,
                imm: 0,
            }, // c.jr
            (0, _, _) => DecodedOp::Alu {
                op: AluOp::Add,
                rd,
                rs1: 0,
                rs2,
            }, // c.mv
            (_, 0, 0) => DecodedOp::Ebreak,
            (_, _, 0) => DecodedOp::Jalr {
                rd: 1,
                rs1: rd,
                imm: 0,
            }, // c.jalr
            _ => DecodedOp::Alu {
                op: AluOp::Add,
                rd,
                rs1: rd,
                rs2,
            }, // c.add
        },
        (0b10, 0b110) => DecodedOp::Store {
            width: AccessWidth::Word,
            rs1: 2,
            rs2,
            imm: swsp,
        },
        _ => illegal,
    }
}

/// Decode either form. `raw` holds the full instruction; for a compressed
/// instruction only the low 16 bits are used.
#[inline]
pub fn decode(raw: u32) -> DecodedOp {
    if raw & 0b11 == 0b11 {
        decode32(raw)
    } else {
        decode16(raw as u16)
    }
}

const ABI: [&str; 32] = [
    "zero", "ra", "sp", "gp", "tp", "t0", "t1", "t2", "s0", "s1", "a0", "a1", "a2", "a3", "a4",
    "a5", "a6", "a7", "s2", "s3", "s4", "s5", "s6", "s7", "s8", "s9", "s10", "s11", "t3", "t4",
    "t5", "t6",
];

/// ABI name of register `r`.
pub fn reg_name(r: Reg) -> &'static str {
    ABI[usize::from(r & 31)]
}

impl fmt::Display for DecodedOp {
    /// Disassembly in a GNU-like syntax (used by `--trace`). Branch/jump
    /// offsets are printed relative to pc.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let r = reg_name;
        match *self {
            DecodedOp::Lui { rd, imm } => write!(f, "lui {}, {:#x}", r(rd), imm >> 12),
            DecodedOp::Auipc { rd, imm } => write!(f, "auipc {}, {:#x}", r(rd), imm >> 12),
            DecodedOp::Jal { rd, imm } => write!(f, "jal {}, {imm:+}", r(rd)),
            DecodedOp::Jalr { rd, rs1, imm } => write!(f, "jalr {}, {imm}({})", r(rd), r(rs1)),
            DecodedOp::Branch {
                cond,
                rs1,
                rs2,
                imm,
            } => {
                let m = match cond {
                    BranchCond::Eq => "beq",
                    BranchCond::Ne => "bne",
                    BranchCond::Lt => "blt",
                    BranchCond::Ge => "bge",
                    BranchCond::Ltu => "bltu",
                    BranchCond::Geu => "bgeu",
                };
                write!(f, "{m} {}, {}, {imm:+}", r(rs1), r(rs2))
            }
            DecodedOp::Load { kind, rd, rs1, imm } => {
                let m = match kind {
                    LoadKind::Byte => "lb",
                    LoadKind::HalfWord => "lh",
                    LoadKind::Word => "lw",
                    LoadKind::ByteUnsigned => "lbu",
                    LoadKind::HalfWordUnsigned => "lhu",
                };
                write!(f, "{m} {}, {imm}({})", r(rd), r(rs1))
            }
            DecodedOp::Store {
                width,
                rs1,
                rs2,
                imm,
            } => {
                let m = match width {
                    AccessWidth::Byte => "sb",
                    AccessWidth::HalfWord => "sh",
                    AccessWidth::Word => "sw",
                };
                write!(f, "{m} {}, {imm}({})", r(rs2), r(rs1))
            }
            DecodedOp::AluImm { op, rd, rs1, imm } => {
                write!(f, "{}i {}, {}, {imm}", alu_name(op), r(rd), r(rs1))
            }
            DecodedOp::Alu { op, rd, rs1, rs2 } => {
                write!(f, "{} {}, {}, {}", alu_name(op), r(rd), r(rs1), r(rs2))
            }
            DecodedOp::Csr {
                op,
                rd,
                src,
                imm,
                csr,
            } => {
                let m = match op {
                    CsrOp::ReadWrite => "csrrw",
                    CsrOp::ReadSet => "csrrs",
                    CsrOp::ReadClear => "csrrc",
                };
                if imm {
                    write!(f, "{m}i {}, {csr:#x}, {src}", r(rd))
                } else {
                    write!(f, "{m} {}, {csr:#x}, {}", r(rd), r(src))
                }
            }
            DecodedOp::LoadReserved { rd, rs1 } => write!(f, "lr.w {}, ({})", r(rd), r(rs1)),
            DecodedOp::StoreConditional { rd, rs1, rs2 } => {
                write!(f, "sc.w {}, {}, ({})", r(rd), r(rs2), r(rs1))
            }
            DecodedOp::Amo { op, rd, rs1, rs2 } => {
                write!(f, "amo{}.w {}, {}, ({})", op.name(), r(rd), r(rs2), r(rs1))
            }
            DecodedOp::FLoad {
                rd,
                rs1,
                imm,
                double,
            } => {
                let m = if double { "fld" } else { "flw" };
                write!(f, "{m} {}, {imm}({})", freg_name(rd), r(rs1))
            }
            DecodedOp::FStore {
                rs1,
                rs2,
                imm,
                double,
            } => {
                let m = if double { "fsd" } else { "fsw" };
                write!(f, "{m} {}, {imm}({})", freg_name(rs2), r(rs1))
            }
            DecodedOp::Fp {
                op,
                rd,
                rs1,
                rs2,
                rs3,
                double,
                ..
            } => fmt_fp(f, op, rd, rs1, rs2, rs3, double),
            DecodedOp::Fence => f.write_str("fence"),
            DecodedOp::FenceI => f.write_str("fence.i"),
            DecodedOp::Ecall => f.write_str("ecall"),
            DecodedOp::Ebreak => f.write_str("ebreak"),
            DecodedOp::Mret => f.write_str("mret"),
            DecodedOp::Wfi => f.write_str("wfi"),
            DecodedOp::Illegal { raw } => write!(f, "<illegal {raw:#010x}>"),
        }
    }
}

const FABI: [&str; 32] = [
    "ft0", "ft1", "ft2", "ft3", "ft4", "ft5", "ft6", "ft7", "fs0", "fs1", "fa0", "fa1", "fa2",
    "fa3", "fa4", "fa5", "fa6", "fa7", "fs2", "fs3", "fs4", "fs5", "fs6", "fs7", "fs8", "fs9",
    "fs10", "fs11", "ft8", "ft9", "ft10", "ft11",
];

/// ABI name of floating-point register `r`.
pub fn freg_name(r: Reg) -> &'static str {
    FABI[usize::from(r & 31)]
}

fn fmt_fp(
    f: &mut fmt::Formatter<'_>,
    op: FpOp,
    rd: Reg,
    rs1: Reg,
    rs2: Reg,
    rs3: Reg,
    double: bool,
) -> fmt::Result {
    let s = if double { "d" } else { "s" };
    let (x, fr) = (reg_name, freg_name);
    let name = match op {
        FpOp::Add => "fadd",
        FpOp::Sub => "fsub",
        FpOp::Mul => "fmul",
        FpOp::Div => "fdiv",
        FpOp::Sqrt => return write!(f, "fsqrt.{s} {}, {}", fr(rd), fr(rs1)),
        FpOp::SgnJ => "fsgnj",
        FpOp::SgnJN => "fsgnjn",
        FpOp::SgnJX => "fsgnjx",
        FpOp::Min => "fmin",
        FpOp::Max => "fmax",
        FpOp::MAdd | FpOp::MSub | FpOp::NMSub | FpOp::NMAdd => {
            let m = match op {
                FpOp::MAdd => "fmadd",
                FpOp::MSub => "fmsub",
                FpOp::NMSub => "fnmsub",
                _ => "fnmadd",
            };
            return write!(
                f,
                "{m}.{s} {}, {}, {}, {}",
                fr(rd),
                fr(rs1),
                fr(rs2),
                fr(rs3)
            );
        }
        FpOp::CvtToW => return write!(f, "fcvt.w.{s} {}, {}", x(rd), fr(rs1)),
        FpOp::CvtToWu => return write!(f, "fcvt.wu.{s} {}, {}", x(rd), fr(rs1)),
        FpOp::CvtFromW => return write!(f, "fcvt.{s}.w {}, {}", fr(rd), x(rs1)),
        FpOp::CvtFromWu => return write!(f, "fcvt.{s}.wu {}, {}", fr(rd), x(rs1)),
        FpOp::CvtFmt => {
            let from = if double { "s" } else { "d" };
            return write!(f, "fcvt.{s}.{from} {}, {}", fr(rd), fr(rs1));
        }
        FpOp::MvToX => return write!(f, "fmv.x.w {}, {}", x(rd), fr(rs1)),
        FpOp::MvFromX => return write!(f, "fmv.w.x {}, {}", fr(rd), x(rs1)),
        FpOp::Class => return write!(f, "fclass.{s} {}, {}", x(rd), fr(rs1)),
        FpOp::Eq | FpOp::Lt | FpOp::Le => {
            let m = match op {
                FpOp::Eq => "feq",
                FpOp::Lt => "flt",
                _ => "fle",
            };
            return write!(f, "{m}.{s} {}, {}, {}", x(rd), fr(rs1), fr(rs2));
        }
    };
    write!(f, "{name}.{s} {}, {}, {}", fr(rd), fr(rs1), fr(rs2))
}

fn alu_name(op: AluOp) -> &'static str {
    match op {
        AluOp::Add => "add",
        AluOp::Sub => "sub",
        AluOp::Sll => "sll",
        AluOp::Slt => "slt",
        AluOp::Sltu => "sltu",
        AluOp::Xor => "xor",
        AluOp::Srl => "srl",
        AluOp::Sra => "sra",
        AluOp::Or => "or",
        AluOp::And => "and",
        AluOp::Mul => "mul",
        AluOp::Mulh => "mulh",
        AluOp::Mulhsu => "mulhsu",
        AluOp::Mulhu => "mulhu",
        AluOp::Div => "div",
        AluOp::Divu => "divu",
        AluOp::Rem => "rem",
        AluOp::Remu => "remu",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use DecodedOp as D;

    #[test]
    fn op_is_compact() {
        assert!(core::mem::size_of::<DecodedOp>() <= 12);
    }

    #[test]
    fn base_formats() {
        // addi a0, a0, -1
        assert_eq!(
            decode(0xFFF5_0513),
            D::AluImm {
                op: AluOp::Add,
                rd: 10,
                rs1: 10,
                imm: -1
            }
        );
        // lui a1, 0x40000
        assert_eq!(
            decode(0x4000_05B7),
            D::Lui {
                rd: 11,
                imm: 0x4000_0000
            }
        );
        // auipc t0, 0x1
        assert_eq!(decode(0x0000_1297), D::Auipc { rd: 5, imm: 0x1000 });
        // jal ra, -8   (0xff9ff0ef)
        assert_eq!(decode(0xFF9F_F0EF), D::Jal { rd: 1, imm: -8 });
        // jalr zero, 0(ra)  (ret)
        assert_eq!(
            decode(0x0000_8067),
            D::Jalr {
                rd: 0,
                rs1: 1,
                imm: 0
            }
        );
        // bne a0, zero, -4  (0xfe051ee3)
        assert_eq!(
            decode(0xFE05_1EE3),
            D::Branch {
                cond: BranchCond::Ne,
                rs1: 10,
                rs2: 0,
                imm: -4
            }
        );
        // lbu a2, 0(a0)
        assert_eq!(
            decode(0x0005_4603),
            D::Load {
                kind: LoadKind::ByteUnsigned,
                rd: 12,
                rs1: 10,
                imm: 0
            }
        );
        // sw a2, -4(sp)  (0xfec12e23)
        assert_eq!(
            decode(0xFEC1_2E23),
            D::Store {
                width: AccessWidth::Word,
                rs1: 2,
                rs2: 12,
                imm: -4
            }
        );
        // srai a0, a0, 3
        assert_eq!(
            decode(0x4035_5513),
            D::AluImm {
                op: AluOp::Sra,
                rd: 10,
                rs1: 10,
                imm: 3
            }
        );
        // sub a0, a1, a2
        assert_eq!(
            decode(0x40C5_8533),
            D::Alu {
                op: AluOp::Sub,
                rd: 10,
                rs1: 11,
                rs2: 12
            }
        );
        // mulhu a0, a1, a2 / remu
        assert_eq!(
            decode(0x02C5_B533),
            D::Alu {
                op: AluOp::Mulhu,
                rd: 10,
                rs1: 11,
                rs2: 12
            }
        );
        assert_eq!(
            decode(0x02C5_F533),
            D::Alu {
                op: AluOp::Remu,
                rd: 10,
                rs1: 11,
                rs2: 12
            }
        );
        // csrrw zero, mtvec, t0
        assert_eq!(
            decode(0x3052_9073),
            D::Csr {
                op: CsrOp::ReadWrite,
                rd: 0,
                src: 5,
                imm: false,
                csr: 0x305
            }
        );
        // csrrsi zero, mstatus, 8
        assert_eq!(
            decode(0x3004_6073),
            D::Csr {
                op: CsrOp::ReadSet,
                rd: 0,
                src: 8,
                imm: true,
                csr: 0x300
            }
        );
        assert_eq!(decode(0x0000_0073), D::Ecall);
        assert_eq!(decode(0x0010_0073), D::Ebreak);
        assert_eq!(decode(0x3020_0073), D::Mret);
        assert_eq!(decode(0x1050_0073), D::Wfi);
        assert_eq!(decode(0x0FF0_000F), D::Fence);
    }

    #[test]
    fn illegal_encodings() {
        for raw in [
            0xFFFF_FFFF, // all ones
            0x0000_0000, // all zeros (compressed quadrant 0, nzuimm = 0)
            0x0200_1013, // slli with shamt[5] set
            0x0000_2063, // branch funct3 = 2
            0x0000_3003, // ld (RV64)
            0x0000_3023, // sd (RV64)
            0x0200_0073, // unknown SYSTEM
            0x8000_0033, // bad funct7
        ] {
            assert!(
                matches!(decode(raw), D::Illegal { .. }),
                "{raw:#x} should be illegal"
            );
        }
    }

    #[test]
    fn compressed_expansions() {
        // c.addi4spn s0, sp, 16  -> 0x0800
        assert_eq!(
            decode16(0x0800),
            D::AluImm {
                op: AluOp::Add,
                rd: 8,
                rs1: 2,
                imm: 16
            }
        );
        // c.lw a0, 4(a1) -> 0x41c8
        assert_eq!(
            decode16(0x41C8),
            D::Load {
                kind: LoadKind::Word,
                rd: 10,
                rs1: 11,
                imm: 4
            }
        );
        // c.sw a0, 4(a1) -> 0xc1c8
        assert_eq!(
            decode16(0xC1C8),
            D::Store {
                width: AccessWidth::Word,
                rs1: 11,
                rs2: 10,
                imm: 4
            }
        );
        // c.nop
        assert_eq!(
            decode16(0x0001),
            D::AluImm {
                op: AluOp::Add,
                rd: 0,
                rs1: 0,
                imm: 0
            }
        );
        // c.addi a0, -1 -> 0x157d
        assert_eq!(
            decode16(0x157D),
            D::AluImm {
                op: AluOp::Add,
                rd: 10,
                rs1: 10,
                imm: -1
            }
        );
        // c.li a0, 5 -> 0x4515
        assert_eq!(
            decode16(0x4515),
            D::AluImm {
                op: AluOp::Add,
                rd: 10,
                rs1: 0,
                imm: 5
            }
        );
        // c.lui a1, 0x40000? c.lui only has 6 bits: c.lui a1, 0x1f -> 0x65fd
        assert_eq!(
            decode16(0x65FD),
            D::Lui {
                rd: 11,
                imm: 0x1F000
            }
        );
        // c.lui a1, 0xfffff (imm = -1) -> 0x75fd
        assert_eq!(
            decode16(0x75FD),
            D::Lui {
                rd: 11,
                imm: 0xFFFF_F000
            }
        );
        // c.addi16sp sp, -64 -> 0x7139
        assert_eq!(
            decode16(0x7139),
            D::AluImm {
                op: AluOp::Add,
                rd: 2,
                rs1: 2,
                imm: -64
            }
        );
        // c.addi16sp sp, 496 -> 0x617d
        assert_eq!(
            decode16(0x617D),
            D::AluImm {
                op: AluOp::Add,
                rd: 2,
                rs1: 2,
                imm: 496
            }
        );
        // c.srli a0, 1 -> 0x8105 ; c.srai a0, 1 -> 0x8505 ; c.andi a0, -1 -> 0x997d
        assert_eq!(
            decode16(0x8105),
            D::AluImm {
                op: AluOp::Srl,
                rd: 10,
                rs1: 10,
                imm: 1
            }
        );
        assert_eq!(
            decode16(0x8505),
            D::AluImm {
                op: AluOp::Sra,
                rd: 10,
                rs1: 10,
                imm: 1
            }
        );
        assert_eq!(
            decode16(0x997D),
            D::AluImm {
                op: AluOp::And,
                rd: 10,
                rs1: 10,
                imm: -1
            }
        );
        // c.sub a0, a1 -> 0x8d0d ; c.and a0, a1 -> 0x8d6d
        assert_eq!(
            decode16(0x8D0D),
            D::Alu {
                op: AluOp::Sub,
                rd: 10,
                rs1: 10,
                rs2: 11
            }
        );
        assert_eq!(
            decode16(0x8D6D),
            D::Alu {
                op: AluOp::And,
                rd: 10,
                rs1: 10,
                rs2: 11
            }
        );
        // c.j -2 -> 0xbffd ; c.jal +4 -> 0x2011
        assert_eq!(decode16(0xBFFD), D::Jal { rd: 0, imm: -2 });
        assert_eq!(decode16(0x2011), D::Jal { rd: 1, imm: 4 });
        // c.beqz a0, -4 -> 0xdd75 ; c.bnez a0, +8 -> 0xe501
        assert_eq!(
            decode16(0xDD75),
            D::Branch {
                cond: BranchCond::Eq,
                rs1: 10,
                rs2: 0,
                imm: -4
            }
        );
        assert_eq!(
            decode16(0xE501),
            D::Branch {
                cond: BranchCond::Ne,
                rs1: 10,
                rs2: 0,
                imm: 8
            }
        );
        // c.slli a0, 2 -> 0x050a
        assert_eq!(
            decode16(0x050A),
            D::AluImm {
                op: AluOp::Sll,
                rd: 10,
                rs1: 10,
                imm: 2
            }
        );
        // c.lwsp ra, 12(sp) -> 0x40b2 ; c.swsp ra, 12(sp) -> 0xc606
        assert_eq!(
            decode16(0x40B2),
            D::Load {
                kind: LoadKind::Word,
                rd: 1,
                rs1: 2,
                imm: 12
            }
        );
        assert_eq!(
            decode16(0xC606),
            D::Store {
                width: AccessWidth::Word,
                rs1: 2,
                rs2: 1,
                imm: 12
            }
        );
        // c.jr ra -> 0x8082 ; c.mv a0, a1 -> 0x852e ; c.jalr a0 -> 0x9502 ; c.add a0, a1 -> 0x952e
        assert_eq!(
            decode16(0x8082),
            D::Jalr {
                rd: 0,
                rs1: 1,
                imm: 0
            }
        );
        assert_eq!(
            decode16(0x852E),
            D::Alu {
                op: AluOp::Add,
                rd: 10,
                rs1: 0,
                rs2: 11
            }
        );
        assert_eq!(
            decode16(0x9502),
            D::Jalr {
                rd: 1,
                rs1: 10,
                imm: 0
            }
        );
        assert_eq!(
            decode16(0x952E),
            D::Alu {
                op: AluOp::Add,
                rd: 10,
                rs1: 10,
                rs2: 11
            }
        );
        // c.ebreak -> 0x9002
        assert_eq!(decode16(0x9002), D::Ebreak);
    }

    #[test]
    fn compressed_reserved_are_illegal() {
        for raw in [
            0x0000u16, // c.addi4spn nzuimm = 0
            0x6101,    // c.addi16sp with imm 0
            0x6501,    // c.lui a0, 0
            0x4002,    // c.lwsp x0
            0x8002,    // c.jr x0
            0x9D0D,    // c.subw (RV64)
            0x1006,    // c.slli shamt[5] (RV32 NSE)
        ] {
            assert!(
                matches!(decode16(raw), D::Illegal { .. }),
                "{raw:#06x} should be illegal"
            );
        }
    }

    #[test]
    fn disassembly() {
        extern crate alloc;
        use alloc::string::ToString;
        assert_eq!(decode(0xFFF5_0513).to_string(), "addi a0, a0, -1");
        assert_eq!(decode16(0x8082).to_string(), "jalr zero, 0(ra)");
    }
}
