//! Cross-check of the F/D decoder against LLVM's assembler.
//!
//! Encodings were produced by `llvm-mc -triple=riscv32 -mattr=+c,+f,+d
//! -show-encoding -M no-aliases`; the expected text is LLVM's, with the
//! rounding-mode operand left out (the disassembler does not print it).

use embsim_core::decode::{decode16, decode32};

const OPS: &[(u32, &str)] = &[
    (0x80052007, "flw ft0, -2048(a0)"),
    (0x7ff13d87, "fld fs11, 2047(sp)"),
    (0xfea2ae27, "fsw fa0, -4(t0)"),
    (0x01f43827, "fsd ft11, 16(s0)"),
    (0x00c5f553, "fadd.s fa0, fa1, fa2"),
    (0x0a20f053, "fsub.d ft0, ft1, ft2"),
    (0x1124f453, "fmul.s fs0, fs1, fs2"),
    (0x1ad777d3, "fdiv.d fa5, fa4, fa3"),
    (0x580271d3, "fsqrt.s ft3, ft4"),
    (0x5a0cfd53, "fsqrt.d fs10, fs9"),
    (0x20c58553, "fsgnj.s fa0, fa1, fa2"),
    (0x22c59553, "fsgnjn.d fa0, fa1, fa2"),
    (0x20002053, "fsgnjx.s ft0, ft0, ft0"),
    (0x2ac58553, "fmin.d fa0, fa1, fa2"),
    (0x28c59553, "fmax.s fa0, fa1, fa2"),
    (0x68c5f543, "fmadd.s fa0, fa1, fa2, fa3"),
    (0x1a20f047, "fmsub.d ft0, ft1, ft2, ft3"),
    (0x9924f44b, "fnmsub.s fs0, fs1, fs2, fs3"),
    (0xfbeefe4f, "fnmadd.d ft8, ft9, ft10, ft11"),
    (0xc0057553, "fcvt.w.s a0, fa0"),
    (0xc210f2d3, "fcvt.wu.d t0, ft1"),
    (0xd0057553, "fcvt.s.w fa0, a0"),
    (0xd2148453, "fcvt.d.wu fs0, s1"),
    (0x4015f553, "fcvt.s.d fa0, fa1"),
    (0x42058553, "fcvt.d.s fa0, fa1"),
    (0xe0050553, "fmv.x.w a0, fa0"),
    (0xf00f8053, "fmv.w.x ft0, t6"),
    (0xa0b52553, "feq.s a0, fa0, fa1"),
    (0xa2b51553, "flt.d a0, fa0, fa1"),
    (0xa01002d3, "fle.s t0, ft0, ft1"),
    (0xe0051553, "fclass.s a0, fa0"),
    (0xe2041453, "fclass.d s0, fs0"),
];

/// (compressed encoding, encoding of the expanded 32-bit form).
const COMPRESSED: &[(u16, u32)] = &[
    (0x3fe0, 0x0f87b407), // c.fld fs0, 248(a5)
    (0x249c, 0x0084b787), // c.fld fa5, 8(s1)
    (0x7de8, 0x07c5a507), // c.flw fa0, 124(a1)
    (0x63c4, 0x0047a487), // c.flw fs1, 4(a5)
    (0xbfe0, 0x0e87bc27), // c.fsd fs0, 248(a5)
    (0xa110, 0x00c53027), // c.fsd fa2, 0(a0)
    (0xfde8, 0x06a5ae27), // c.fsw fa0, 124(a1)
    (0xe024, 0x04942027), // c.fsw fs1, 64(s0)
    (0x307e, 0x1f813007), // c.fldsp ft0, 504(sp)
    (0x2da2, 0x00813d87), // c.fldsp fs11, 8(sp)
    (0x7ffe, 0x0fc12f87), // c.flwsp ft11, 252(sp)
    (0x6512, 0x00412507), // c.flwsp fa0, 4(sp)
    (0xbf82, 0x1e013c27), // c.fsdsp ft0, 504(sp)
    (0xa46e, 0x01b13427), // c.fsdsp fs11, 8(sp)
    (0xfffe, 0x0ff12e27), // c.fswsp ft11, 252(sp)
    (0xe22a, 0x00a12227), // c.fswsp fa0, 4(sp)
];

#[test]
fn fp_disassembly_matches_llvm() {
    for &(raw, text) in OPS {
        assert_eq!(decode32(raw).to_string(), text, "{raw:#010x}");
    }
}

#[test]
fn compressed_fp_matches_llvm_expansion() {
    for &(c, full) in COMPRESSED {
        assert_eq!(decode16(c), decode32(full), "c={c:#06x} full={full:#010x}");
    }
}

#[test]
fn reserved_fp_encodings_are_illegal() {
    use embsim_core::decode::DecodedOp;
    for raw in [
        0x0600_7053u32, // fadd with fmt = 3 (Q)
        0x0400_7053,    // fadd with fmt = 2 (H)
        0xE200_0553,    // fmv.x.d (RV64 only)
        0xF200_0053,    // fmv.d.x (RV64 only)
        0x5810_0053,    // fsqrt.s with rs2 != 0
        0x0000_4007,    // LOAD-FP width 4 (flq)
        0x2000_3053,    // fsgnj funct3 = 3
    ] {
        assert!(
            matches!(decode32(raw), DecodedOp::Illegal { .. }),
            "{raw:#010x} should be illegal"
        );
    }
}
