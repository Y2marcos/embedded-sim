//! A-extension decoding cross-checked against LLVM.
//!
//! Encodings come from `llvm-mc -triple=riscv32 -mattr=+a -show-encoding`;
//! the expected text is LLVM's disassembly with the `.aq`/`.rl` ordering
//! suffixes dropped (ordering is meaningless on this single in-order hart).

use embsim_core::decode::{decode32, DecodedOp};

const CASES: &[(u32, &str)] = &[
    (0x1005_a52f, "lr.w a0, (a1)"),
    (0x1601_22af, "lr.w t0, (sp)"), // lr.w.aqrl
    (0x18d7_262f, "sc.w a2, a3, (a4)"),
    (0x1a9f_a42f, "sc.w s0, s1, (t6)"), // sc.w.rl
    (0x08b6_252f, "amoswap.w a0, a1, (a2)"),
    (0x00b6_252f, "amoadd.w a0, a1, (a2)"),
    (0x2479_a32f, "amoxor.w t1, t2, (s3)"), // amoxor.w.aq
    (0x60f8_202f, "amoand.w zero, a5, (a6)"),
    (0x4021_a0af, "amoor.w ra, sp, (gp)"),
    (0x80b6_252f, "amomin.w a0, a1, (a2)"),
    (0xa0b6_252f, "amomax.w a0, a1, (a2)"),
    (0xc0b6_252f, "amominu.w a0, a1, (a2)"),
    (0xe7ac_adaf, "amomaxu.w s11, s10, (s9)"), // amomaxu.w.aqrl
];

#[test]
fn atomics_decode_like_llvm() {
    for &(raw, text) in CASES {
        let op = decode32(raw);
        assert!(
            !matches!(op, DecodedOp::Illegal { .. }),
            "{raw:#010x} {text}"
        );
        assert_eq!(op.to_string(), text, "{raw:#010x}");
    }
}

#[test]
fn reserved_atomic_encodings_are_illegal() {
    for raw in [
        0x1015_a52f_u32, // lr.w with rs2 != 0
        0x08b6_352f,     // amoswap with funct3 = 3 (.d on RV64 only)
        0x08b6_052f,     // funct3 = 0
        0xf0b6_252f,     // funct5 = 11110
    ] {
        assert_eq!(decode32(raw), DecodedOp::Illegal { raw }, "{raw:#010x}");
    }
}
