//! F/D extensions, driven by real firmware (`firmware/fpu/fpu.c`, built for
//! rv32imafdc / ilp32d). The firmware prints every result as raw bits; the
//! expected values are computed here with the host's IEEE arithmetic.

use embsim_cli::{load_elf, run};
use embsim_core::csr::MSTATUS_FS;
use embsim_core::{Exception, Machine, RunExit, SnapshotRing, StepOutcome};
use embsim_peripherals::board::map::SRAM_BASE;
use embsim_peripherals::{Board, BoardConfig, Uart};

const ELF: &[u8] = include_bytes!("fixtures/fpu.elf");

fn board() -> Machine {
    Board::build(BoardConfig {
        capture_uart: true,
        ..Default::default()
    })
    .expect("board")
}

fn f(name: &str, v: f32) -> String {
    format!("{name}={:08x}\n", v.to_bits())
}
fn d(name: &str, v: f64) -> String {
    format!("{name}={:016x}\n", v.to_bits())
}
fn x(name: &str, v: u32) -> String {
    format!("{name}={v:08x}\n")
}

fn expected() -> String {
    let (a, b, c, t) = (1.5f32, -2.25f32, 3.0f32, 0.1f32);
    let (one, three, two) = (1.0f64, 3.0f64, 2.0f64);
    let mut s = String::new();
    s += &f("fadd", a + b);
    s += &f("fmul", a * b);
    s += &f("fdiv", a / c);
    s += &f("fsqrt", c.sqrt());
    s += &f("fmadd", a.mul_add(b, t));
    s += &d("dadd", one / three + two);
    s += &d("ddiv", one / three);
    s += &d("dsqrt", two.sqrt());
    s += &d("dfma", (one / three).mul_add(three, -one));
    s += &d("cvt_ds", f64::from(t));
    s += &f("cvt_sd", (one / three) as f32);
    s += &x("cvt_wd", (-three * 2.5) as i32 as u32);
    s += &d("cvt_dw", -7.0);
    s += &f("fmin", a.min(b));
    s += &f("fmax", a.max(b));
    s += &x("flt", 0b110);
    s += &x("fclass", 1 << 1 | (1 << 4) << 10); // -normal, +0 (1e-600 flushes to 0)
                                                // 1/3 in RNE, RTZ, RDN, RUP, RMM.
    let third = 1.0f32 / 3.0;
    let below = f32::from_bits(third.to_bits() - 1);
    for v in [third, below, below, third, third] {
        s += &f("rm", v);
    }
    s += &x("flags_dz", 0x08);
    s += &x("flags_nv", 0x10);
    s += &d("nan", f64::from_bits(0x7FF8_0000_0000_0000));
    s += &x("flags_uf", 0x03);
    s += &x("flags_exact", 0);
    let mut basel = 0.0f64;
    for k in 1..=2000 {
        let kk = f64::from(k);
        basel += 1.0 / (kk * kk);
    }
    s += &d("basel", basel);
    let mut series = 1.0f32;
    for _ in 0..50 {
        series = series * 1.0625 - 0.03125;
    }
    s += &f("series", series);
    s += "fpu done\n";
    s
}

#[test]
fn fpu_firmware_is_bit_exact() {
    let mut m = board();
    load_elf(&mut m, ELF).expect("load");
    let r = run(&mut m, 5_000_000, None).expect("run");
    assert!(matches!(r.exit, RunExit::WfiHalt { .. }), "{:?}", r.exit);
    let out = m.bus.device_mut::<Uart>().expect("uart").captured_string();
    assert_eq!(out, expected());
    assert_ne!(m.cpu.csrs.mstatus & MSTATUS_FS, 0, "FS left Dirty");
}

#[test]
fn fpu_state_rewinds_with_snapshots() {
    // Run to the end recording checkpoints, then seek back and forward: the
    // replay must reproduce the floating-point registers exactly.
    let mut m = board();
    load_elf(&mut m, ELF).expect("load");
    let mut ring = SnapshotRing::new(5_000, 64);
    ring.take(&mut m);
    let mut at_mid = None;
    while m.cycles() < 5_000_000 {
        if matches!(m.step(), StepOutcome::Halted) {
            break;
        }
        ring.maybe_take(&mut m);
        if at_mid.is_none() && m.cycles() >= 60_000 {
            at_mid = Some((m.steps(), *m.cpu.fregs(), m.cpu.csrs.fcsr));
        }
    }
    let end = (m.steps(), *m.cpu.fregs());
    let (steps, fregs, fcsr) = at_mid.expect("reached the midpoint");
    ring.seek(&mut m, steps).expect("seek back");
    assert_eq!((*m.cpu.fregs(), m.cpu.csrs.fcsr), (fregs, fcsr));
    ring.seek(&mut m, end.0).expect("seek forward");
    assert_eq!(*m.cpu.fregs(), end.1);
}

#[test]
fn fp_instructions_trap_while_fs_is_off() {
    let mut m = board();
    #[rustfmt::skip]
    let code: [u32; 3] = [
        0x00c5f553, // fadd.s fa0, fa1, fa2
        0x00302573, // csrr a0, fcsr
        0x10500073, // wfi
    ];
    let image: Vec<u8> = code.iter().flat_map(|w| w.to_le_bytes()).collect();
    m.load(SRAM_BASE, &image).expect("load");
    m.cpu.set_reset_pc(SRAM_BASE);
    assert_eq!(
        m.step(),
        StepOutcome::Trapped(Exception::IllegalInstruction(0x00c5_f553))
    );
    assert_eq!(m.cpu.csrs.mtval, 0x00c5_f553);
    // Enable the FPU (FS = Initial) and retry from the faulting pc.
    m.cpu.csrs.mstatus |= 1 << 13;
    m.cpu.pc = SRAM_BASE;
    assert_eq!(m.step(), StepOutcome::Retired);
    assert_eq!(m.step(), StepOutcome::Retired);
    assert_eq!(m.cpu.reg(10), 0, "0 + 0: no flags");
    // FS is now Dirty, so SD reads as set.
    let ms = m
        .cpu
        .csrs
        .read(embsim_core::csr::addr::MSTATUS)
        .expect("mstatus");
    assert_eq!(ms >> 31, 1);
}

#[test]
fn gdb_reads_and_writes_fp_registers() {
    use embsim_debug::Debugger;
    let mut m = board();
    load_elf(&mut m, ELF).expect("load");
    let mut dbg = Debugger::new(m, 10_000, 16);
    let send = |d: &mut Debugger, p: &str| {
        let r = d.handle(p.as_bytes(), &mut || false);
        String::from_utf8(r.packets.concat()).expect("utf8")
    };
    assert!(send(&mut dbg, "qXfer:features:read:target.xml:0,4000").contains("riscv.fpu"));
    // f10 (fa0) is GDB register 33 + 10 = 0x2b; write 1.0 and read it back.
    let one = hex_le(1.0f64.to_bits());
    assert_eq!(send(&mut dbg, &format!("P2b={one}")), "OK");
    assert_eq!(send(&mut dbg, "p2b"), one);
    assert_eq!(dbg.machine.cpu.fregs()[10], 1.0f64.to_bits());
    // fcsr is CSR 3 -> GDB register 65 + 3 = 0x44.
    assert_eq!(send(&mut dbg, "p44"), "00000000");
}

fn hex_le(v: u64) -> String {
    v.to_le_bytes().iter().map(|b| format!("{b:02x}")).collect()
}
