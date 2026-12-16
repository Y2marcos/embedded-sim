//! Architectural tests: small hand-assembled programs run on the reference
//! board, from SRAM. Encodings were produced with
//! `llvm-mc -triple=riscv32 -filetype=obj` and are annotated with their
//! source.

use embsim_core::{AccessWidth, Exception, Machine, RunExit};
use embsim_peripherals::board::map::SRAM_BASE;
use embsim_peripherals::{Board, BoardConfig};

/// An instruction encoding: 32-bit word or 16-bit compressed parcel.
#[derive(Clone, Copy)]
enum I {
    W(u32),
    H(u16),
}

fn bytes(code: &[I]) -> Vec<u8> {
    code.iter()
        .flat_map(|i| match *i {
            I::W(w) => w.to_le_bytes().to_vec(),
            I::H(h) => h.to_le_bytes().to_vec(),
        })
        .collect()
}

fn words(code: &[u32]) -> Vec<u8> {
    code.iter().flat_map(|w| w.to_le_bytes()).collect()
}

fn machine_at_sram(segments: &[(u32, Vec<u8>)]) -> Machine {
    let mut m = Board::build(BoardConfig {
        capture_uart: true,
        ..Default::default()
    })
    .expect("board");
    for (addr, data) in segments {
        m.load(*addr, data).expect("load");
    }
    m.cpu.set_reset_pc(SRAM_BASE);
    m
}

fn rd(m: &mut Machine, addr: u32) -> u32 {
    m.bus.read(addr, AccessWidth::Word).expect("read")
}

#[test]
fn traps_record_cause_tval_and_status() {
    let main = words(&[
        0x200014b7, // lui s1, 0x20001
        0x00000413, // addi s0, zero, 0
        0x200002b7, // lui t0, 0x20000
        0x10028293, // addi t0, t0, 0x100
        0x30529073, // csrrw zero, mtvec, t0
        0x30046073, // csrrsi zero, mstatus, 8
        0xffffffff, // 1: <illegal>                       @ 0x18
        0x00002503, // 2: lw a0, 0(zero)                  @ 0x1c
        0x200005b7, // lui a1, 0x20000
        0x10258593, // addi a1, a1, 0x102
        0x00a5a023, // 3: sw a0, 0(a1)  (misaligned)      @ 0x28
        0x00159503, // 4: lh a0, 1(a1)  (misaligned)      @ 0x2c
        0x00000073, // 5: ecall                           @ 0x30
        0x00100073, // 6: ebreak                          @ 0x34
        0xf1451073, // 7: csrrw zero, mhartid, a0 (RO)    @ 0x38
        0x08000637, // lui a2, 0x8000
        0x00a62023, // 8: sw a0, 0(a2)  (flash, WP)       @ 0x40
        0x400006b7, // lui a3, 0x40000
        0x0106a503, // 9: lw a0, 0x10(a3) (bad UART reg)  @ 0x48
        0x00500013, // addi zero, zero, 5
        0x00000733, // add a4, zero, zero
        0x301027f3, // csrrs a5, misa, zero
        0x30002873, // csrrs a6, mstatus, zero
        0x30401073, // csrrw zero, mie, zero
        0x10500073, // wfi
        0xffdff06f, // jal zero, -4
    ]);
    let handler = words(&[
        0x34202373, // csrrs t1, mcause, zero
        0x0064a023, // sw t1, 0(s1)
        0x34302373, // csrrs t1, mtval, zero
        0x0064a223, // sw t1, 4(s1)
        0x30002373, // csrrs t1, mstatus, zero
        0x0064a423, // sw t1, 8(s1)
        0x00c48493, // addi s1, s1, 12
        0x00140413, // addi s0, s0, 1
        0x34102373, // csrrs t1, mepc, zero
        0x00430313, // addi t1, t1, 4
        0x34131073, // csrrw zero, mepc, t1
        0x30200073, // mret
    ]);
    let mut m = machine_at_sram(&[(SRAM_BASE, main), (SRAM_BASE + 0x100, handler)]);
    let exit = m.run(10_000);
    assert!(matches!(exit, RunExit::WfiHalt { .. }), "{exit:?}");

    let expected: [(u32, u32); 9] = [
        (2, 0xffff_ffff),
        (5, 0),
        (6, 0x2000_0102),
        (4, 0x2000_0103),
        (11, 0),
        (3, SRAM_BASE + 0x34),
        (2, 0xf145_1073),
        (7, 0x0800_0000),
        (5, 0x4000_0010),
    ];
    assert_eq!(m.cpu.reg(8), expected.len() as u32, "trap count (s0)");
    for (n, (cause, tval)) in expected.iter().enumerate() {
        let rec = 0x2000_1000 + 12 * n as u32;
        assert_eq!(rd(&mut m, rec), *cause, "mcause of trap {}", n + 1);
        assert_eq!(rd(&mut m, rec + 4), *tval, "mtval of trap {}", n + 1);
        let mstatus = rd(&mut m, rec + 8);
        assert_eq!(mstatus & 0x8, 0, "MIE cleared in handler");
        assert_eq!(mstatus & 0x80, 0x80, "MPIE saved");
        assert_eq!(mstatus & 0x1800, 0x1800, "MPP = M");
    }
    assert_eq!(m.cpu.reg(14), 0, "x0 is hard-wired to zero");
    assert_eq!(m.cpu.reg(15), 0x4000_112D, "misa = RV32IMAFDC");
    assert_eq!(m.cpu.reg(16) & 0x8, 0x8, "mret restored MIE");
    assert_eq!(m.stats().traps, 9);
    // The faulting store to flash did not change it.
    assert_eq!(rd(&mut m, 0x0800_0000), 0xffff_ffff);
}

#[test]
fn self_modifying_code_invalidates_decode_cache() {
    let code = words(&[
        0x00000297, // auipc t0, 0
        0x00200313, // addi t1, zero, 2
        0x00000513, // addi a0, zero, 0
        0x00150513, // 1: addi a0, a0, 1      <- patched to addi a0, a0, 100
        0xfff30313, // addi t1, t1, -1
        0x00030a63, // beq t1, zero, 2f
        0x064503b7, // lui t2, 0x6450
        0x51338393, // addi t2, t2, 0x513    (t2 = 0x06450513)
        0x0072a623, // sw t2, 12(t0)
        0xfe9ff06f, // jal zero, 1b
        0x10500073, // 2: wfi
    ]);
    let mut m = machine_at_sram(&[(SRAM_BASE, code)]);
    assert!(matches!(m.run(1_000), RunExit::WfiHalt { .. }));
    assert_eq!(m.cpu.reg(10), 101, "patched instruction must be re-decoded");
    assert!(m.cpu.decode_cache().stats().invalidated >= 1);
}

#[test]
fn compressed_and_m_extension_program() {
    let code = bytes(&[
        I::H(0x451d),     // c.li a0, 7
        I::H(0x55f5),     // c.li a1, -3
        I::W(0x02b50633), // mul a2, a0, a1
        I::W(0x02b646b3), // div a3, a2, a1
        I::W(0x02a66733), // rem a4, a2, a0
        I::W(0x20020137), // lui sp, 0x20020
        I::H(0x717d),     // c.addi16sp sp, -16
        I::H(0xc232),     // c.swsp a2, 4(sp)
        I::H(0x4792),     // c.lwsp a5, 4(sp)
        I::H(0x843e),     // c.mv s0, a5
        I::H(0x8405),     // c.srai s0, 1
        I::H(0x2019),     // c.jal +6 -> 1f
        I::H(0x0505),     // c.addi a0, 1
        I::H(0xa019),     // c.j +6 -> 2f
        I::H(0x04a5),     // 1: c.addi s1, 9
        I::H(0x8082),     // c.jr ra
        I::W(0x30401073), // 2: csrrw zero, mie, zero
        I::W(0x10500073), // wfi
    ]);
    let mut m = machine_at_sram(&[(SRAM_BASE, code)]);
    assert!(matches!(m.run(1_000), RunExit::WfiHalt { .. }));
    let r = |i| m.cpu.reg(i) as i32;
    assert_eq!(r(12), -21, "mul");
    assert_eq!(r(13), 7, "div");
    assert_eq!(r(14), 0, "rem");
    assert_eq!(r(15), -21, "c.swsp/c.lwsp round trip");
    assert_eq!(r(8), -11, "c.srai");
    assert_eq!(r(9), 9, "c.jal reached the subroutine");
    assert_eq!(r(10), 8, "c.jr returned after c.jal");
    assert_eq!(r(2) as u32, 0x2002_0000 - 16);
}

#[test]
fn fetch_fault_at_trap_vector_is_a_lockup() {
    // mtvec = 0 (reset value) and address 0 is unmapped.
    let code = words(&[0x00002503]); // lw a0, 0(zero)
    let mut m = machine_at_sram(&[(SRAM_BASE, code)]);
    assert_eq!(
        m.run(1_000),
        RunExit::Lockup {
            pc: 0,
            cause: Exception::InstructionAccessFault(0)
        }
    );
    assert_eq!(m.cpu.csrs.mcause, 5);
    assert_eq!(m.cpu.csrs.mepc, SRAM_BASE);
}

#[test]
fn cycle_limit_stops_an_infinite_loop() {
    let code = words(&[0x0000006f]); // jal zero, 0
    let mut m = machine_at_sram(&[(SRAM_BASE, code)]);
    assert_eq!(m.run(1_001), RunExit::CycleLimit);
    // 2 cycles per taken jump: stops at the first boundary >= the limit.
    assert_eq!(m.cpu.cycles(), 1_002);
    assert_eq!(m.cpu.csrs.minstret, 501);
}

/// DMA unit-level check through the real bus: word copy SRAM -> SRAM with
/// exact pacing, completion IRQ on its PLIC line, and decode-cache
/// coherence (the destination holds code that is executed afterwards).
#[test]
fn dma_copies_code_and_cpu_executes_it() {
    use embsim_peripherals::board::map::DMA_BASE;
    use embsim_peripherals::dma::{ctrl, reg, status};
    let mut m = machine_at_sram(&[]);
    // Destination initially holds `jal zero, 0` (spin), cached by running it.
    m.load(SRAM_BASE, &words(&[0x0000006f])).expect("load");
    for _ in 0..3 {
        m.step();
    }
    // Source: addi a0, zero, 42 ; wfi
    m.load(SRAM_BASE + 0x800, &words(&[0x02a00513, 0x10500073]))
        .expect("load");
    let w = |m: &mut Machine, off: u32, v: u32| {
        m.bus
            .write(DMA_BASE + off, AccessWidth::Word, v)
            .expect("dma reg")
    };
    w(&mut m, reg::SRC, SRAM_BASE + 0x800);
    w(&mut m, reg::DST, SRAM_BASE);
    w(&mut m, reg::COUNT, 2);
    let start = m.cycles();
    w(
        &mut m,
        reg::CTRL,
        ctrl::EN | ctrl::IE | ctrl::WIDTH_WORD | ctrl::SRC_INC | ctrl::DST_INC | ctrl::pace(10),
    );
    while m
        .bus
        .read(DMA_BASE + reg::STATUS, AccessWidth::Word)
        .expect("st")
        & status::BUSY
        != 0
    {
        m.step();
    }
    assert!(m.cycles() >= start + 20, "two transfers, 10 cycles apart");
    assert_eq!(
        m.bus.pending_irqs() & (1 << 2),
        1 << 2,
        "DMA IRQ line asserted"
    );
    // The spinning `jal` was overwritten: the CPU must re-decode and run the new code.
    m.cpu.pc = SRAM_BASE;
    assert!(matches!(m.run(m.cycles() + 1_000), RunExit::WfiHalt { .. }));
    assert_eq!(m.cpu.reg(10), 42);
}
