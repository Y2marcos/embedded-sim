//! Cross-check of the compressed decoder against LLVM's assembler.
//!
//! Each pair is (compressed encoding, encoding of the expanded 32-bit form),
//! both produced by `llvm-mc -triple=riscv32` (with `+c` and `-c`). Decoding
//! either must give the same `DecodedOp`.

use embsim_core::decode::{decode16, decode32};

const PAIRS: &[(u16, u32)] = &[
    (0x1fe0, 0x3fc10413), // c.addi4spn s0, sp, 1020
    (0x005c, 0x00410793), // c.addi4spn a5, sp, 4
    (0x5de8, 0x07c5a503), // c.lw a0, 124(a1)
    (0x43a4, 0x0407a483), // c.lw s1, 64(a5)
    (0xdde8, 0x06a5ae23), // c.sw a0, 124(a1)
    (0xc080, 0x0084a023), // c.sw s0, 0(s1)
    (0x057d, 0x01f50513), // c.addi a0, 31
    (0x1f81, 0xfe0f8f93), // c.addi t6, -32
    (0x3001, 0x801ff0ef), // c.jal -2048
    (0x2ffd, 0x7fe000ef), // c.jal 2046
    (0x2b99, 0x556000ef), // c.jal 1366
    (0x5501, 0xfe000513), // c.li a0, -32
    (0x43c5, 0x01100393), // c.li t2, 17
    (0x7101, 0xe0010113), // c.addi16sp sp, -512
    (0x6141, 0x01010113), // c.addi16sp sp, 16
    (0x6171, 0x15010113), // c.addi16sp sp, 336
    (0x6505, 0x00001537), // c.lui a0, 1
    (0x7281, 0xfffe02b7), // c.lui t0, 0xfffe0
    (0x80fd, 0x01f4d493), // c.srli s1, 31
    (0x87c5, 0x4117d793), // c.srai a5, 17
    (0x9b01, 0xfe077713), // c.andi a4, -32
    (0x8855, 0x01547413), // c.andi s0, 21
    (0x8c1d, 0x40f40433), // c.sub s0, a5
    (0x8db1, 0x00c5c5b3), // c.xor a1, a2
    (0x8ed9, 0x00e6e6b3), // c.or a3, a4
    (0x8ce1, 0x0084f4b3), // c.and s1, s0
    (0xb001, 0x801ff06f), // c.j -2048
    (0xa199, 0x4460006f), // c.j 1094
    (0xd101, 0xf00500e3), // c.beqz a0, -256
    (0xccfd, 0x0e048f63), // c.beqz s1, 254
    (0xe7cd, 0x0a079563), // c.bnez a5, 170
    (0xf44d, 0xfa0415e3), // c.bnez s0, -86
    (0x037e, 0x01f31313), // c.slli t1, 31
    (0x50fe, 0x0fc12083), // c.lwsp ra, 252(sp)
    (0x4fd6, 0x05412f83), // c.lwsp t6, 84(sp)
    (0xdf86, 0x0e112e23), // c.swsp ra, 252(sp)
    (0xd56e, 0x0bb12423), // c.swsp s11, 168(sp)
    (0x8282, 0x00028067), // c.jr t0
    (0x9782, 0x000780e7), // c.jalr a5
    (0x8fa2, 0x00800fb3), // c.mv t6, s0
    (0x957e, 0x01f50533), // c.add a0, t6
    (0x9002, 0x00100073), // c.ebreak
];

#[test]
fn compressed_matches_llvm_expansion() {
    for &(c, full) in PAIRS {
        assert_eq!(decode16(c), decode32(full), "c={c:#06x} full={full:#010x}");
    }
}
