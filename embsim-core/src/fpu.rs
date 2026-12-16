//! F and D extension arithmetic (IEEE 754 binary32 / binary64).
//!
//! Arithmetic runs on [`rustc_apfloat`], a software implementation, so every
//! result, rounding mode and exception flag is the same on every host and
//! independent of the host FPU. Square roots use [`libm`] (correctly
//! rounded) and an exact residual to honour the rounding mode and flags.
//!
//! RISC-V specifics implemented here:
//! * every NaN produced by arithmetic is the canonical quiet NaN;
//! * single-precision values live NaN-boxed in the 64-bit registers, and a
//!   value that is not properly boxed reads as the canonical NaN;
//! * `fmin`/`fmax` follow the 2.2 spec (a single NaN operand is ignored,
//!   `-0 < +0`);
//! * float-to-integer conversions saturate and return the largest positive
//!   value for NaN, raising NV.
//!
//! Known gap: underflow (UF) is detected as LLVM's APFloat detects it, which
//! can differ from RISC-V's "tininess after rounding" when a result rounds
//! up to exactly the smallest normal number.

use crate::decode::FpOp;
use rustc_apfloat::ieee::{Double, Single};
use rustc_apfloat::{Float, FloatConvert, Round, Status, StatusAnd};

/// `fflags` bits.
pub mod flags {
    /// Invalid operation.
    pub const NV: u32 = 0x10;
    /// Divide by zero.
    pub const DZ: u32 = 0x08;
    /// Overflow.
    pub const OF: u32 = 0x04;
    /// Underflow.
    pub const UF: u32 = 0x02;
    /// Inexact.
    pub const NX: u32 = 0x01;
}

/// Canonical quiet NaN of binary32.
pub const CANONICAL_NAN_S: u32 = 0x7FC0_0000;
/// Canonical quiet NaN of binary64.
pub const CANONICAL_NAN_D: u64 = 0x7FF8_0000_0000_0000;
const BOX: u64 = 0xFFFF_FFFF_0000_0000;

/// NaN-box a single-precision bit pattern for the 64-bit register file.
#[inline]
pub const fn nan_box(bits: u32) -> u64 {
    BOX | bits as u64
}

/// The single-precision bits of a register, or the canonical NaN if the
/// value is not properly NaN-boxed.
#[inline]
pub const fn unbox(reg: u64) -> u32 {
    if reg & BOX == BOX {
        reg as u32
    } else {
        CANONICAL_NAN_S
    }
}

fn status_flags(s: Status) -> u32 {
    let mut f = 0;
    if s.contains(Status::INVALID_OP) {
        f |= flags::NV;
    }
    if s.contains(Status::DIV_BY_ZERO) {
        f |= flags::DZ;
    }
    if s.contains(Status::OVERFLOW) {
        f |= flags::OF;
    }
    if s.contains(Status::UNDERFLOW) {
        f |= flags::UF;
    }
    if s.contains(Status::INEXACT) {
        f |= flags::NX;
    }
    f
}

/// Map a resolved (non-dynamic) rounding-mode field to a rounding mode.
/// `None` for the reserved values 5 and 6 (and 7, which callers resolve).
pub fn rounding(rm: u32) -> Option<Round> {
    Some(match rm {
        0 => Round::NearestTiesToEven,
        1 => Round::TowardZero,
        2 => Round::TowardNegative,
        3 => Round::TowardPositive,
        4 => Round::NearestTiesToAway,
        _ => return None,
    })
}

/// A format (binary32 or binary64) as seen from the register file.
trait Format: Float + Copy {
    const CANONICAL: u64;
    fn read(reg: u64) -> Self;
    /// Box raw bits (no canonicalisation).
    fn raw(self) -> u64;
    fn sqrt_rne(self) -> Self;
    /// Register value of an arithmetic result: NaNs become canonical.
    fn result(self) -> u64 {
        if self.is_nan() {
            Self::CANONICAL
        } else {
            self.raw()
        }
    }
}

impl Format for Single {
    const CANONICAL: u64 = nan_box(CANONICAL_NAN_S);
    fn read(reg: u64) -> Self {
        Single::from_bits(u128::from(unbox(reg)))
    }
    fn raw(self) -> u64 {
        nan_box(self.to_bits() as u32)
    }
    fn sqrt_rne(self) -> Self {
        let x = f32::from_bits(self.to_bits() as u32);
        Single::from_bits(u128::from(libm::sqrtf(x).to_bits()))
    }
}

impl Format for Double {
    const CANONICAL: u64 = CANONICAL_NAN_D;
    fn read(reg: u64) -> Self {
        Double::from_bits(u128::from(reg))
    }
    fn raw(self) -> u64 {
        self.to_bits() as u64
    }
    fn sqrt_rne(self) -> Self {
        let x = f64::from_bits(self.to_bits() as u64);
        Double::from_bits(u128::from(libm::sqrt(x).to_bits()))
    }
}

/// Operands of one F/D instruction, already read from the register files.
#[derive(Debug, Clone, Copy)]
pub struct Operands {
    /// `rs1` (the integer register value for `fcvt.*.w[u]` / `fmv.w.x`).
    pub a: u64,
    /// `rs2`.
    pub b: u64,
    /// `rs3`.
    pub c: u64,
}

/// Where a result goes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FpResult {
    /// A floating-point register value (NaN-boxed for single precision).
    Float(u64),
    /// An integer register value.
    Int(u32),
}

/// Execute `op` with a resolved rounding mode. Returns the result and the
/// exception flags to accumulate into `fflags`.
pub fn execute(op: FpOp, double: bool, round: Round, x: Operands) -> (FpResult, u32) {
    if double {
        exec::<Double>(op, round, x)
    } else {
        exec::<Single>(op, round, x)
    }
}

fn exec<F>(op: FpOp, round: Round, x: Operands) -> (FpResult, u32)
where
    F: Format + FloatConvert<Single> + FloatConvert<Double>,
{
    let (a, b, c) = (F::read(x.a), F::read(x.b), F::read(x.c));
    let arith = |r: StatusAnd<F>| (FpResult::Float(r.value.result()), status_flags(r.status));
    let sign_bit = |v: F| v.is_negative();
    match op {
        FpOp::Add => arith(a.add_r(b, round)),
        FpOp::Sub => arith(a.sub_r(b, round)),
        FpOp::Mul => arith(a.mul_r(b, round)),
        FpOp::Div => arith(a.div_r(b, round)),
        FpOp::Sqrt => sqrt(a, round),
        FpOp::MAdd | FpOp::MSub | FpOp::NMSub | FpOp::NMAdd => {
            let a = if matches!(op, FpOp::NMSub | FpOp::NMAdd) {
                -a
            } else {
                a
            };
            let c = if matches!(op, FpOp::MSub | FpOp::NMAdd) {
                -c
            } else {
                c
            };
            let (res, mut fl) = arith(a.mul_add_r(b, c, round));
            // RISC-V: inf * 0 is invalid even when the addend is a quiet NaN.
            if (a.is_infinite() && b.is_zero()) || (a.is_zero() && b.is_infinite()) {
                fl |= flags::NV;
            }
            (res, fl)
        }
        FpOp::SgnJ | FpOp::SgnJN | FpOp::SgnJX => {
            let neg = match op {
                FpOp::SgnJ => sign_bit(b),
                FpOp::SgnJN => !sign_bit(b),
                _ => sign_bit(a) != sign_bit(b),
            };
            let v = if sign_bit(a) != neg { -a } else { a };
            (FpResult::Float(v.raw()), 0)
        }
        FpOp::Min | FpOp::Max => {
            let fl = if a.is_signaling() || b.is_signaling() {
                flags::NV
            } else {
                0
            };
            let v = match (a.is_nan(), b.is_nan()) {
                (true, true) => return (FpResult::Float(F::CANONICAL), fl),
                (true, false) => b,
                (false, true) => a,
                _ => {
                    let a_first = if a.is_zero() && b.is_zero() {
                        sign_bit(a) == (op == FpOp::Min)
                    } else {
                        (a < b) == (op == FpOp::Min)
                    };
                    if a_first {
                        a
                    } else {
                        b
                    }
                }
            };
            (FpResult::Float(v.raw()), fl)
        }
        FpOp::Eq | FpOp::Lt | FpOp::Le => {
            let nan = a.is_nan() || b.is_nan();
            let fl = if (op == FpOp::Eq && (a.is_signaling() || b.is_signaling()))
                || (op != FpOp::Eq && nan)
            {
                flags::NV
            } else {
                0
            };
            let t = !nan
                && match op {
                    FpOp::Eq => a == b,
                    FpOp::Lt => a < b,
                    _ => a <= b,
                };
            (FpResult::Int(u32::from(t)), fl)
        }
        FpOp::Class => (FpResult::Int(classify(a)), 0),
        FpOp::CvtToW | FpOp::CvtToWu => {
            let (v, fl) = to_int(a, round, op == FpOp::CvtToW);
            (FpResult::Int(v), fl)
        }
        FpOp::CvtFromW | FpOp::CvtFromWu => {
            let i = x.a as u32;
            let r = if op == FpOp::CvtFromW {
                F::from_i128_r(i128::from(i as i32), round)
            } else {
                F::from_u128_r(u128::from(i), round)
            };
            arith(r)
        }
        FpOp::CvtFmt => {
            // Convert from the other format into F.
            let mut loses = false;
            let r: StatusAnd<F> = if F::BITS == 32 {
                let src = Double::read(x.a);
                let r: StatusAnd<Single> = src.convert_r(round, &mut loses);
                F::from_bits(r.value.to_bits()).and_status(r.status)
            } else {
                let src = Single::read(x.a);
                let r: StatusAnd<Double> = src.convert_r(round, &mut loses);
                F::from_bits(r.value.to_bits()).and_status(r.status)
            };
            arith(r)
        }
        FpOp::MvToX => (FpResult::Int(x.a as u32), 0),
        FpOp::MvFromX => (FpResult::Float(nan_box(x.a as u32)), 0),
    }
}

trait AndStatus: Sized {
    fn and_status(self, s: Status) -> StatusAnd<Self>;
}

impl<T> AndStatus for T {
    fn and_status(self, s: Status) -> StatusAnd<Self> {
        s.and(self)
    }
}

fn sqrt<F: Format>(a: F, round: Round) -> (FpResult, u32) {
    if a.is_nan() {
        let fl = if a.is_signaling() { flags::NV } else { 0 };
        return (FpResult::Float(F::CANONICAL), fl);
    }
    if a.is_zero() || (a.is_infinite() && !a.is_negative()) {
        return (FpResult::Float(a.raw()), 0);
    }
    if a.is_negative() {
        return (FpResult::Float(F::CANONICAL), flags::NV);
    }
    // Correctly rounded to nearest; the residual a - s*s is exact, and its
    // sign says on which side of s the true root lies.
    let s = a.sqrt_rne();
    let residual = (-s).mul_add_r(s, a, Round::NearestTiesToEven).value;
    if residual.is_zero() {
        return (FpResult::Float(s.raw()), 0);
    }
    let above = !residual.is_negative(); // true root > s
    let s = match round {
        Round::TowardPositive if above => s.next_up().value,
        Round::TowardNegative | Round::TowardZero if !above => s.next_down().value,
        _ => s,
    };
    (FpResult::Float(s.raw()), flags::NX)
}

fn to_int<F: Format>(a: F, round: Round, signed: bool) -> (u32, u32) {
    let (min, max): (i128, i128) = if signed {
        (i128::from(i32::MIN), i128::from(i32::MAX))
    } else {
        (0, i128::from(u32::MAX))
    };
    if a.is_nan() {
        return (max as u32, flags::NV);
    }
    if a.is_infinite() {
        let v = if a.is_negative() { min } else { max };
        return (v as u32, flags::NV);
    }
    let r = a.round_to_integral(round).value;
    let lo = F::from_i128(min).value;
    let hi = F::from_i128(max).value;
    if r < lo {
        return (min as u32, flags::NV);
    }
    if r > hi {
        return (max as u32, flags::NV);
    }
    // In range and integral: the conversion is exact.
    let v = r.to_i128(64).value;
    let fl = if r == a { 0 } else { flags::NX };
    (v as u32, fl)
}

fn classify<F: Format>(a: F) -> u32 {
    let neg = a.is_negative();
    let bit = if a.is_nan() {
        if a.is_signaling() {
            8
        } else {
            9
        }
    } else if a.is_infinite() {
        if neg {
            0
        } else {
            7
        }
    } else if a.is_zero() {
        if neg {
            3
        } else {
            4
        }
    } else if a.is_denormal() {
        if neg {
            2
        } else {
            5
        }
    } else if neg {
        1
    } else {
        6
    };
    1 << bit
}

#[cfg(test)]
mod tests {
    use super::*;

    fn s(v: f32) -> u64 {
        nan_box(v.to_bits())
    }
    fn d(v: f64) -> u64 {
        v.to_bits()
    }
    fn ops(a: u64, b: u64, c: u64) -> Operands {
        Operands { a, b, c }
    }
    const RNE: Round = Round::NearestTiesToEven;

    fn run(op: FpOp, double: bool, round: Round, a: u64, b: u64) -> (FpResult, u32) {
        execute(op, double, round, ops(a, b, 0))
    }

    #[test]
    fn basic_arithmetic_matches_host_rne() {
        let pairs = [(1.5f64, 2.25f64), (1e300, 1e10), (-3.0, 7.0), (0.1, 0.2)];
        for (x, y) in pairs {
            let r = run(FpOp::Add, true, RNE, d(x), d(y)).0;
            assert_eq!(r, FpResult::Float(d(x + y)));
            let r = run(FpOp::Mul, true, RNE, d(x), d(y)).0;
            assert_eq!(r, FpResult::Float(d(x * y)));
            let r = run(FpOp::Div, false, RNE, s(x as f32), s(y as f32)).0;
            assert_eq!(r, FpResult::Float(s(x as f32 / y as f32)));
        }
    }

    #[test]
    fn flags_and_canonical_nan() {
        // 0.1 + 0.2 is inexact.
        assert_eq!(run(FpOp::Add, true, RNE, d(0.1), d(0.2)).1, flags::NX);
        // 1/0 = inf, DZ.
        assert_eq!(
            run(FpOp::Div, true, RNE, d(1.0), d(0.0)),
            (FpResult::Float(d(f64::INFINITY)), flags::DZ)
        );
        // inf - inf: canonical NaN, NV.
        assert_eq!(
            run(FpOp::Sub, false, RNE, s(f32::INFINITY), s(f32::INFINITY)),
            (FpResult::Float(nan_box(CANONICAL_NAN_S)), flags::NV)
        );
        // Overflow.
        let (_, fl) = run(FpOp::Mul, false, RNE, s(f32::MAX), s(2.0));
        assert_eq!(fl, flags::OF | flags::NX);
        // Underflow.
        let (_, fl) = run(FpOp::Mul, true, RNE, d(1e-300), d(1e-300));
        assert_eq!(fl, flags::UF | flags::NX);
    }

    #[test]
    fn nan_boxing() {
        // An improperly boxed single reads as the canonical NaN.
        let (r, _) = run(FpOp::Add, false, RNE, 0x3F80_0000, s(1.0));
        assert_eq!(r, FpResult::Float(nan_box(CANONICAL_NAN_S)));
        // fsgnj keeps payloads (no canonicalisation).
        let snan = nan_box(0x7F80_0001);
        let (r, fl) = run(FpOp::SgnJ, false, RNE, snan, snan);
        assert_eq!((r, fl), (FpResult::Float(snan), 0));
    }

    #[test]
    fn directed_rounding() {
        let third_rtz = run(FpOp::Div, false, Round::TowardZero, s(1.0), s(3.0)).0;
        let third_rup = run(FpOp::Div, false, Round::TowardPositive, s(1.0), s(3.0)).0;
        let (FpResult::Float(lo), FpResult::Float(hi)) = (third_rtz, third_rup) else {
            panic!()
        };
        assert_eq!(unbox(hi), unbox(lo) + 1);
        // sqrt(2) rounded down and up differ by one ulp; RNE picks one.
        let up = run(FpOp::Sqrt, true, Round::TowardPositive, d(2.0), 0).0;
        let dn = run(FpOp::Sqrt, true, Round::TowardNegative, d(2.0), 0).0;
        let ne = run(FpOp::Sqrt, true, RNE, d(2.0), 0);
        let (FpResult::Float(up), FpResult::Float(dn)) = (up, dn) else {
            panic!()
        };
        assert_eq!(up, dn + 1);
        assert_eq!(ne, (FpResult::Float(d(2f64.sqrt())), flags::NX));
        // Exact root: no flags.
        assert_eq!(
            run(FpOp::Sqrt, false, RNE, s(9.0), 0),
            (FpResult::Float(s(3.0)), 0)
        );
        assert_eq!(
            run(FpOp::Sqrt, false, RNE, s(-1.0), 0),
            (FpResult::Float(nan_box(CANONICAL_NAN_S)), flags::NV)
        );
    }

    #[test]
    fn min_max_and_compare() {
        let q = nan_box(CANONICAL_NAN_S);
        assert_eq!(
            run(FpOp::Min, false, RNE, s(0.0), s(-0.0)).0,
            FpResult::Float(s(-0.0))
        );
        assert_eq!(
            run(FpOp::Max, false, RNE, s(-0.0), s(0.0)).0,
            FpResult::Float(s(0.0))
        );
        assert_eq!(
            run(FpOp::Min, false, RNE, q, s(5.0)),
            (FpResult::Float(s(5.0)), 0)
        );
        assert_eq!(
            run(FpOp::Max, false, RNE, nan_box(0x7F80_0001), s(5.0)),
            (FpResult::Float(s(5.0)), flags::NV)
        );
        assert_eq!(run(FpOp::Eq, false, RNE, q, q), (FpResult::Int(0), 0));
        assert_eq!(
            run(FpOp::Lt, false, RNE, q, s(1.0)),
            (FpResult::Int(0), flags::NV)
        );
        assert_eq!(
            run(FpOp::Le, true, RNE, d(1.0), d(1.0)),
            (FpResult::Int(1), 0)
        );
    }

    #[test]
    fn conversions_saturate() {
        let cvt = |v: f64, signed: bool, round: Round| {
            let op = if signed { FpOp::CvtToW } else { FpOp::CvtToWu };
            run(op, true, round, d(v), 0)
        };
        assert_eq!(
            cvt(-1.5, true, RNE),
            (FpResult::Int(-2i32 as u32), flags::NX)
        );
        assert_eq!(cvt(2.5, true, RNE), (FpResult::Int(2), flags::NX));
        assert_eq!(
            cvt(2.5, true, Round::NearestTiesToAway),
            (FpResult::Int(3), flags::NX)
        );
        assert_eq!(
            cvt(-0.5, false, Round::TowardZero),
            (FpResult::Int(0), flags::NX)
        );
        assert_eq!(cvt(-1.0, false, RNE), (FpResult::Int(0), flags::NV));
        assert_eq!(
            cvt(1e10, true, RNE),
            (FpResult::Int(i32::MAX as u32), flags::NV)
        );
        assert_eq!(
            cvt(-1e10, true, RNE),
            (FpResult::Int(i32::MIN as u32), flags::NV)
        );
        assert_eq!(
            cvt(f64::NAN, true, RNE),
            (FpResult::Int(i32::MAX as u32), flags::NV)
        );
        assert_eq!(cvt(4e9, false, RNE), (FpResult::Int(4_000_000_000), 0));
        // int -> single is inexact above 2^24.
        let r = execute(FpOp::CvtFromW, false, RNE, ops(16_777_217, 0, 0));
        assert_eq!(r, (FpResult::Float(s(16_777_216.0)), flags::NX));
        // d -> s narrowing.
        let r = execute(FpOp::CvtFmt, false, RNE, ops(d(0.1), 0, 0));
        assert_eq!(r, (FpResult::Float(s(0.1)), flags::NX));
        let r = execute(FpOp::CvtFmt, true, RNE, ops(s(0.5), 0, 0));
        assert_eq!(r, (FpResult::Float(d(0.5)), 0));
    }

    #[test]
    fn fused_multiply_add() {
        let r = execute(FpOp::MAdd, true, RNE, ops(d(2.0), d(3.0), d(1.0)));
        assert_eq!(r, (FpResult::Float(d(7.0)), 0));
        let r = execute(FpOp::NMAdd, true, RNE, ops(d(2.0), d(3.0), d(1.0)));
        assert_eq!(r, (FpResult::Float(d(-7.0)), 0));
        let r = execute(FpOp::MSub, false, RNE, ops(s(2.0), s(3.0), s(1.0)));
        assert_eq!(r, (FpResult::Float(s(5.0)), 0));
        let r = execute(FpOp::NMSub, false, RNE, ops(s(2.0), s(3.0), s(1.0)));
        assert_eq!(r, (FpResult::Float(s(-5.0)), 0));
        // inf * 0 + qNaN raises NV.
        let q = d(f64::NAN);
        let r = execute(FpOp::MAdd, true, RNE, ops(d(f64::INFINITY), d(0.0), q));
        assert_eq!(r, (FpResult::Float(CANONICAL_NAN_D), flags::NV));
    }

    #[test]
    fn classes() {
        let c = |v: f64| run(FpOp::Class, true, RNE, d(v), 0).0;
        assert_eq!(c(f64::NEG_INFINITY), FpResult::Int(1));
        assert_eq!(c(-1.0), FpResult::Int(2));
        assert_eq!(c(-0.0), FpResult::Int(8));
        assert_eq!(c(0.0), FpResult::Int(16));
        assert_eq!(c(5e-324), FpResult::Int(32));
        assert_eq!(c(1.0), FpResult::Int(64));
        assert_eq!(c(f64::INFINITY), FpResult::Int(128));
        assert_eq!(
            run(FpOp::Class, true, RNE, 0x7FF0_0000_0000_0001, 0).0,
            FpResult::Int(256)
        );
        assert_eq!(c(f64::NAN), FpResult::Int(512));
    }
}
