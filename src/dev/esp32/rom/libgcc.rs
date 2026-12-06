//! libgcc's support routines, which both ROMs export and ESP-IDF links by
//! strong assignment (`*.rom.libgcc.ld`): 64-bit integer arithmetic, bit
//! counts, and the soft-float routines for `double` (and the ESP32's
//! `float` helpers). What each computes is the GCC internals manual's
//! "The GCC low-level runtime library" chapter (§4.1 integer, §4.2 soft
//! float, §4.4 bit operations).
//!
//! Floating point goes through `crate::float`'s integer IEEE 754 — never a
//! host float (ROADMAP §9.1) — in round-to-nearest-even with one positive
//! default NaN, the environment of libgcc's soft-fp in its default mode.
//! Conversions to an integer round toward zero, as C's do.
//!
//! The windowed ABI passes a 64-bit argument in an even/odd argument pair
//! (`a2:a3`, `a4:a5`), low word first, and returns one in `a2:a3`.

use alloc::vec::Vec;

use super::{Func, Rom};
use crate::cpu::xtensa::native::{NativeCall, Outcome};
use crate::float::{self, B32, B64, Env, Round};

const ENV: Env = Env::RISCV;
const TRUNC: Env = Env::RISCV.round(Round::TowardZero);

pub(super) fn functions(t: &mut Vec<(&'static str, Func)>) {
    t.extend_from_slice(&[
        ("__udivdi3", udivdi3 as Func),
        ("__umoddi3", umoddi3),
        ("__divdi3", divdi3),
        ("__moddi3", moddi3),
        ("__muldi3", muldi3),
        ("__ashldi3", ashldi3),
        ("__ashrdi3", ashrdi3),
        ("__lshrdi3", lshrdi3),
        ("__negdi2", negdi2),
        ("__cmpdi2", cmpdi2),
        ("__ucmpdi2", ucmpdi2),
        ("__absvsi2", absvsi2),
        ("__absvdi2", absvdi2),
        ("__addvsi3", addvsi3),
        ("__addvdi3", addvdi3),
        ("__subvsi3", subvsi3),
        ("__subvdi3", subvdi3),
        ("__mulvsi3", mulvsi3),
        ("__mulvdi3", mulvdi3),
        ("__negvsi2", negvsi2),
        ("__negvdi2", negvdi2),
        ("__udivsi3", udivsi3),
        ("__umodsi3", umodsi3),
        ("__divsi3", divsi3),
        ("__modsi3", modsi3),
        ("__mulsi3", mulsi3),
        ("__bswapsi2", bswapsi2),
        ("__bswapdi2", bswapdi2),
        ("__clzsi2", clzsi2),
        ("__ctzsi2", ctzsi2),
        ("__clzdi2", clzdi2),
        ("__ctzdi2", ctzdi2),
        ("__ffssi2", ffssi2),
        ("__ffsdi2", ffsdi2),
        ("__popcountsi2", popcountsi2),
        ("__popcountdi2", popcountdi2),
        ("__paritysi2", paritysi2),
        ("__clrsbsi2", clrsbsi2),
        ("__clrsbdi2", clrsbdi2),
        ("__adddf3", adddf3),
        ("__subdf3", subdf3),
        ("__muldf3", muldf3),
        ("__divdf3", divdf3),
        ("__negdf2", negdf2),
        ("__eqdf2", eqdf2),
        ("__nedf2", eqdf2),
        ("__gedf2", gedf2),
        ("__gtdf2", gedf2),
        ("__ledf2", ledf2),
        ("__ltdf2", ledf2),
        ("__unorddf2", unorddf2),
        ("__fixdfsi", fixdfsi),
        ("__fixunsdfsi", fixunsdfsi),
        ("__fixdfdi", fixdfdi),
        ("__floatsidf", floatsidf),
        ("__floatunsidf", floatunsidf),
        ("__floatdidf", floatdidf),
        ("__floatundidf", floatundidf),
        ("__extendsfdf2", extendsfdf2),
        ("__truncdfsf2", truncdfsf2),
        ("__addsf3", addsf3),
        ("__subsf3", subsf3),
        ("__mulsf3", mulsf3),
        ("__divsf3", divsf3),
        ("__negsf2", negsf2),
        ("__eqsf2", eqsf2),
        ("__nesf2", eqsf2),
        ("__gesf2", gesf2),
        ("__gtsf2", gesf2),
        ("__lesf2", lesf2),
        ("__ltsf2", lesf2),
        ("__unordsf2", unordsf2),
        ("__fixsfsi", fixsfsi),
        ("__fixunssfsi", fixunssfsi),
        ("__fixsfdi", fixsfdi),
        ("__fixunssfdi", fixunssfdi),
        ("__floatsisf", floatsisf),
        ("__floatunsisf", floatunsisf),
        ("__floatdisf", floatdisf),
        ("__floatundisf", floatundisf),
    ]);
}

/// The 64-bit argument starting at argument word `n` (even).
fn a64(c: &mut NativeCall<'_, '_>, n: u32) -> u64 {
    u64::from(c.arg(n)) | (u64::from(c.arg(n + 1)) << 32)
}

fn done64(c: &mut NativeCall<'_, '_>, v: u64) -> Outcome {
    c.ret64(v);
    Outcome::Done
}

fn done32(c: &mut NativeCall<'_, '_>, v: u32) -> Outcome {
    c.ret(v);
    Outcome::Done
}

fn udivdi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (a64(c, 0), a64(c, 2));
    done64(c, a.checked_div(b).unwrap_or(0))
}
fn umoddi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (a64(c, 0), a64(c, 2));
    done64(c, a.checked_rem(b).unwrap_or(a))
}
fn divdi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (a64(c, 0) as i64, a64(c, 2) as i64);
    let q = if b == 0 { 0 } else { a.wrapping_div(b) };
    done64(c, q as u64)
}
fn moddi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (a64(c, 0) as i64, a64(c, 2) as i64);
    let r = if b == 0 { a } else { a.wrapping_rem(b) };
    done64(c, r as u64)
}
fn muldi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (a64(c, 0), a64(c, 2));
    done64(c, a.wrapping_mul(b))
}
fn ashldi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, n) = (a64(c, 0), c.arg(2));
    done64(c, a.wrapping_shl(n & 63))
}
fn ashrdi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, n) = (a64(c, 0) as i64, c.arg(2));
    done64(c, a.wrapping_shr(n & 63) as u64)
}
fn lshrdi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, n) = (a64(c, 0), c.arg(2));
    done64(c, a.wrapping_shr(n & 63))
}
fn negdi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = a64(c, 0);
    done64(c, a.wrapping_neg())
}
/// 0, 1 or 2 for less, equal, greater.
fn cmpdi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (a64(c, 0) as i64, a64(c, 2) as i64);
    done32(c, (a.cmp(&b) as i32 + 1) as u32)
}
fn ucmpdi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (a64(c, 0), a64(c, 2));
    done32(c, (a.cmp(&b) as i32 + 1) as u32)
}
// The trapping variants: overflow aborts in libgcc; here it wraps, which is
// what a program that never overflows sees either way.
fn absvsi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = c.arg(0) as i32;
    done32(c, a.wrapping_abs() as u32)
}
fn absvdi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = a64(c, 0) as i64;
    done64(c, a.wrapping_abs() as u64)
}
fn addvsi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (c.arg(0), c.arg(1));
    done32(c, a.wrapping_add(b))
}
fn addvdi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (a64(c, 0), a64(c, 2));
    done64(c, a.wrapping_add(b))
}
fn subvsi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (c.arg(0), c.arg(1));
    done32(c, a.wrapping_sub(b))
}
fn subvdi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (a64(c, 0), a64(c, 2));
    done64(c, a.wrapping_sub(b))
}
fn mulvsi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (c.arg(0), c.arg(1));
    done32(c, a.wrapping_mul(b))
}
fn mulvdi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (a64(c, 0), a64(c, 2));
    done64(c, a.wrapping_mul(b))
}
fn negvsi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = c.arg(0);
    done32(c, a.wrapping_neg())
}
fn negvdi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = a64(c, 0);
    done64(c, a.wrapping_neg())
}
fn udivsi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (c.arg(0), c.arg(1));
    done32(c, a.checked_div(b).unwrap_or(0))
}
fn umodsi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (c.arg(0), c.arg(1));
    done32(c, a.checked_rem(b).unwrap_or(a))
}
fn divsi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (c.arg(0) as i32, c.arg(1) as i32);
    done32(c, if b == 0 { 0 } else { a.wrapping_div(b) as u32 })
}
fn modsi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (c.arg(0) as i32, c.arg(1) as i32);
    done32(
        c,
        if b == 0 {
            a as u32
        } else {
            a.wrapping_rem(b) as u32
        },
    )
}
fn mulsi3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = (c.arg(0), c.arg(1));
    done32(c, a.wrapping_mul(b))
}
fn bswapsi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = c.arg(0);
    done32(c, a.swap_bytes())
}
fn bswapdi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = a64(c, 0);
    done64(c, a.swap_bytes())
}
fn clzsi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = c.arg(0);
    done32(c, a.leading_zeros())
}
fn ctzsi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = c.arg(0);
    done32(c, a.trailing_zeros())
}
fn clzdi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = a64(c, 0);
    done32(c, a.leading_zeros())
}
fn ctzdi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = a64(c, 0);
    done32(c, a.trailing_zeros())
}
fn ffssi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = c.arg(0);
    done32(c, if a == 0 { 0 } else { a.trailing_zeros() + 1 })
}
fn ffsdi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = a64(c, 0);
    done32(c, if a == 0 { 0 } else { a.trailing_zeros() + 1 })
}
fn popcountsi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = c.arg(0);
    done32(c, a.count_ones())
}
fn popcountdi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = a64(c, 0);
    done32(c, a.count_ones())
}
fn paritysi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = c.arg(0);
    done32(c, a.count_ones() & 1)
}
fn clrsbsi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = c.arg(0) as i32;
    let v = if a < 0 { !a } else { a };
    done32(c, v.leading_zeros() - 1)
}
fn clrsbdi2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = a64(c, 0) as i64;
    let v = if a < 0 { !a } else { a };
    done32(c, v.leading_zeros() - 1)
}

// ---------------------------------------------------------------------------
// double
// ---------------------------------------------------------------------------

fn d2(c: &mut NativeCall<'_, '_>) -> (u64, u64) {
    (a64(c, 0), a64(c, 2))
}

fn adddf3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = d2(c);
    done64(c, float::add::<B64>(a, b, ENV).0)
}
fn subdf3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = d2(c);
    done64(c, float::sub::<B64>(a, b, ENV).0)
}
fn muldf3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = d2(c);
    done64(c, float::mul::<B64>(a, b, ENV).0)
}
fn divdf3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = d2(c);
    done64(c, float::div::<B64>(a, b, ENV).0)
}
fn negdf2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = a64(c, 0);
    done64(c, a ^ (1 << 63))
}

/// libgcc's comparison results: `ord` for an ordered pair, `unordered` if
/// either is a NaN.
fn cmp_result(ord: Option<core::cmp::Ordering>, unordered: i32) -> u32 {
    match ord {
        Some(o) => o as i32 as u32,
        None => unordered as u32,
    }
}

/// `__eqdf2`/`__nedf2`: zero exactly when equal and ordered.
fn eqdf2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = d2(c);
    done32(c, cmp_result(float::compare::<B64>(a, b), 1))
}
/// `__gedf2`/`__gtdf2`: the sign of `a - b`, -1 when unordered.
fn gedf2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = d2(c);
    done32(c, cmp_result(float::compare::<B64>(a, b), -1))
}
/// `__ledf2`/`__ltdf2`/`__cmpdf2`: the sign of `a - b`, 1 when unordered.
fn ledf2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = d2(c);
    done32(c, cmp_result(float::compare::<B64>(a, b), 1))
}
fn unorddf2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = d2(c);
    done32(c, u32::from(float::compare::<B64>(a, b).is_none()))
}
fn fixdfsi(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = a64(c, 0);
    done32(c, float::to_signed::<B64>(a, 32, TRUNC).0 as u32)
}
fn fixunsdfsi(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = a64(c, 0);
    done32(c, float::to_unsigned::<B64>(a, 32, TRUNC).0 as u32)
}
fn fixdfdi(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = a64(c, 0);
    done64(c, float::to_signed::<B64>(a, 64, TRUNC).0 as u64)
}
fn floatsidf(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = c.arg(0) as i32;
    done64(c, float::from_signed::<B64>(i64::from(a), 32, ENV).0)
}
fn floatunsidf(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = c.arg(0);
    done64(c, float::from_unsigned::<B64>(u64::from(a), 32, ENV).0)
}
fn floatdidf(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = a64(c, 0) as i64;
    done64(c, float::from_signed::<B64>(a, 64, ENV).0)
}
fn floatundidf(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = a64(c, 0);
    done64(c, float::from_unsigned::<B64>(a, 64, ENV).0)
}
fn extendsfdf2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = c.arg(0);
    done64(c, float::convert::<B32, B64>(u64::from(a), ENV).0)
}
fn truncdfsf2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = a64(c, 0);
    done32(c, float::convert::<B64, B32>(a, ENV).0 as u32)
}

// ---------------------------------------------------------------------------
// float
// ---------------------------------------------------------------------------

fn f2(c: &mut NativeCall<'_, '_>) -> (u64, u64) {
    (u64::from(c.arg(0)), u64::from(c.arg(1)))
}

fn addsf3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = f2(c);
    done32(c, float::add::<B32>(a, b, ENV).0 as u32)
}
fn subsf3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = f2(c);
    done32(c, float::sub::<B32>(a, b, ENV).0 as u32)
}
fn mulsf3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = f2(c);
    done32(c, float::mul::<B32>(a, b, ENV).0 as u32)
}
fn divsf3(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = f2(c);
    done32(c, float::div::<B32>(a, b, ENV).0 as u32)
}
fn negsf2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = c.arg(0);
    done32(c, a ^ (1 << 31))
}
fn eqsf2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = f2(c);
    done32(c, cmp_result(float::compare::<B32>(a, b), 1))
}
fn gesf2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = f2(c);
    done32(c, cmp_result(float::compare::<B32>(a, b), -1))
}
fn lesf2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = f2(c);
    done32(c, cmp_result(float::compare::<B32>(a, b), 1))
}
fn unordsf2(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (a, b) = f2(c);
    done32(c, u32::from(float::compare::<B32>(a, b).is_none()))
}
fn fixsfsi(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = u64::from(c.arg(0));
    done32(c, float::to_signed::<B32>(a, 32, TRUNC).0 as u32)
}
fn fixunssfsi(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = u64::from(c.arg(0));
    done32(c, float::to_unsigned::<B32>(a, 32, TRUNC).0 as u32)
}
fn fixsfdi(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = u64::from(c.arg(0));
    done64(c, float::to_signed::<B32>(a, 64, TRUNC).0 as u64)
}
fn fixunssfdi(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = u64::from(c.arg(0));
    done64(c, float::to_unsigned::<B32>(a, 64, TRUNC).0)
}
fn floatsisf(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = c.arg(0) as i32;
    done32(c, float::from_signed::<B32>(i64::from(a), 32, ENV).0 as u32)
}
fn floatunsisf(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = c.arg(0);
    done32(
        c,
        float::from_unsigned::<B32>(u64::from(a), 32, ENV).0 as u32,
    )
}
fn floatdisf(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = a64(c, 0) as i64;
    done32(c, float::from_signed::<B32>(a, 64, ENV).0 as u32)
}
fn floatundisf(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = a64(c, 0);
    done32(c, float::from_unsigned::<B32>(a, 64, ENV).0 as u32)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn comparisons_follow_libgccs_conventions() {
        let one = 0x3ff0_0000_0000_0000u64;
        let two = 0x4000_0000_0000_0000u64;
        let nan = 0x7ff8_0000_0000_0000u64;
        assert_eq!(cmp_result(float::compare::<B64>(one, two), 1) as i32, -1);
        assert_eq!(cmp_result(float::compare::<B64>(two, one), 1) as i32, 1);
        assert_eq!(cmp_result(float::compare::<B64>(one, one), 1), 0);
        assert_eq!(cmp_result(float::compare::<B64>(one, nan), -1) as i32, -1);
        assert_eq!(float::add::<B64>(one, one, ENV).0, two);
        assert_eq!(
            float::to_signed::<B64>(0x3ff8_0000_0000_0000, 32, TRUNC).0,
            1
        );
    }
}
