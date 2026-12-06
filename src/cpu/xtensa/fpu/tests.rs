use super::*;

/// The divide sequence of *ISA Summary* §4.3.11.5, run on this file's
/// helpers over a register file of its own.
pub(crate) fn divide(a: u32, b: u32, rm: u32) -> (u32, u32) {
    let e = env(rm);
    let mut fsr = 0u32;
    let maddn = |acc: u32, x: u32, y: u32| {
        float::fma::<B32>(u64::from(x), u64::from(y), u64::from(acc), ENV).0 as u32
    };
    let y0 = recip(narrow(b).0).0;
    let bn = narrow(b).0 ^ SIGN;
    let mut ev = ONE;
    ev = maddn(ev, bn, y0);
    let mut y = y0;
    let ex0 = b;
    let an = narrow(a).0 ^ SIGN;
    y = maddn(y, ev, y0);
    ev = ONE;
    let mut q = 0u32;
    let mut rr = an ^ SIGN;
    ev = maddn(ev, bn, y);
    q = maddn(q, rr, y0);
    let (code, f) = divide_code(a, ex0);
    fsr |= fsr_bits(f);
    let exr = pack_code(code);
    y = maddn(y, ev, y);
    rr = maddn(rr, bn, q);
    ev = ONE;
    ev = maddn(ev, bn, y);
    q = maddn(q, rr, y);
    rr = an ^ SIGN;
    y = maddn(y, ev, y);
    rr = maddn(rr, bn, q);
    // ADDEXPM q, ex; ADDEXP y, ex
    let qa = {
        let sign = (q ^ (exr << 9)) & SIGN;
        let ee = (exp(q) + ((exr >> 14) & 0xff)).wrapping_sub(127) & 0xff;
        sign | (ee << 23) | (q & 0x7f_ffff)
    };
    let ya = {
        let sign = (y ^ exr) & SIGN;
        let ee = (exp(y) + exp(exr)).wrapping_sub(127) & 0xff;
        sign | (ee << 23) | (y & 0x7f_ffff)
    };
    let (v, f) = divn(qa, rr, ya, e);
    fsr |= fsr_bits(f);
    (v, fsr)
}

const MODES: [Round; 4] = [
    Round::TiesEven,
    Round::TowardZero,
    Round::TowardPositive,
    Round::TowardNegative,
];

fn reference_div(a: u32, b: u32, rm: u32) -> (u32, u32) {
    let (v, f) = float::div::<B32>(u64::from(a), u64::from(b), env(rm));
    let v = if is_nan(v as u32) {
        DEFAULT_NAN
    } else {
        v as u32
    };
    (v, fsr_bits(f))
}

fn operands() -> alloc::vec::Vec<u32> {
    let mut v = alloc::vec![
        0x3f80_0000, // 1
        0x4040_0000, // 3
        0x4120_0000, // 10
        0x3eaa_aaab, // ~1/3
        0x7f7f_ffff, // max
        0x0080_0000, // min normal
        0x0000_0001, // min subnormal
        0x0040_0000, // a subnormal
        0x007f_ffff, // max subnormal
        0x4049_0fdb, // pi
        0xc2f6_e979, // -123.456
        0x3f7f_ffff, // just below 1
        0x3f80_0001, // just above 1
        0x4f00_0000, // 2^31
        0x2f80_0000, // 2^-32
        0x0000_0000,
        0x8000_0000,
        0x7f80_0000,
        0xff80_0000,
        0x7fc0_0000,
    ];
    // A deterministic spread.
    let mut x = 0x1234_5678u32;
    for _ in 0..200 {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        v.push(x);
    }
    v
}

#[test]
fn the_published_divide_sequence_is_correctly_rounded_in_every_mode() {
    let ops = operands();
    let mut checked = 0;
    for (rm, _) in MODES.iter().enumerate() {
        for &a in &ops {
            for &b in ops.iter().step_by(3) {
                let got = divide(a, b, rm as u32);
                let want = reference_div(a, b, rm as u32);
                assert_eq!(
                    got, want,
                    "{a:08x} / {b:08x} rm={rm}: got {:08x} fsr {:03x}, want {:08x} fsr {:03x}",
                    got.0, got.1, want.0, want.1
                );
                checked += 1;
            }
        }
    }
    assert!(checked > 10_000);
}

/// The square-root sequence of *ISA Summary* §4.3.11.5.
pub(crate) fn square_root(a: u32, rm: u32) -> (u32, u32) {
    let e = env(rm);
    let mut fsr = 0u32;
    let maddn = |acc: u32, x: u32, y: u32| {
        float::fma::<B32>(u64::from(x), u64::from(y), u64::from(acc), ENV).0 as u32
    };
    let addexp = |fr: u32, fs: u32| {
        let sign = (fr ^ fs) & SIGN;
        let ee = (exp(fr) + exp(fs)).wrapping_sub(127) & 0xff;
        sign | (ee << 23) | (fr & 0x7f_ffff)
    };
    let addexpm = |fr: u32, fs: u32| {
        let sign = (fr ^ (fs << 9)) & SIGN;
        let ee = (exp(fr) + ((fs >> 14) & 0xff)).wrapping_sub(127) & 0xff;
        sign | (ee << 23) | (fr & 0x7f_ffff)
    };
    let half = 0x3f00_0000;
    let mut y = rsqrt(narrow(a).0 & !SIGN).0; // SQRT0.S y, a
    let mut t1 = 0; // CONST.S t1, 0
    t1 = maddn(t1, y, y); // MADDN.S t1, y, y
    let mut hn = narrow(a).0 ^ SIGN; // NEXP01.S hN, a
    let mut t2 = half; // CONST.S t2, 3 (0.5)
    hn = addexp(hn, t2); // ADDEXP.S hN, t2
    t2 = maddn(t2, t1, hn); // MADDN.S t2, t1, hN
    let mut dn = narrow(a).0 ^ SIGN; // NEXP01.S dN, a
    let h2 = dn ^ SIGN; // NEG.S h2, dN
    y = maddn(y, t2, y); // MADDN.S y, t2, y
    let mut rr = 0; // CONST.S R, 0
    let mut t5 = 0; // CONST.S t5, 0
    let mut h = 0; // CONST.S H, 0
    rr = maddn(rr, h2, y); // MADDN.S R, h2, y
    t5 = maddn(t5, y, hn); // MADDN.S t5, y, hN
    let mut t6 = half; // CONST.S t6, 3
    h = maddn(h, t6, y); // MADDN.S H, t6, y
    dn = maddn(dn, rr, rr); // MADDN.S dN, R, R
    t6 = maddn(t6, t5, y); // MADDN.S t6, t5, y
    let mut hneg = h ^ SIGN; // NEG.S HN, H
    rr = maddn(rr, dn, hneg); // MADDN.S R, dN, HN
    h = maddn(h, t6, h); // MADDN.S H, t6, H
    let (code, f) = sqrt_code(a); // MKSADJ.S ex, a
    fsr |= fsr_bits(f);
    let exr = pack_code(code);
    dn = narrow(a).0 ^ SIGN; // NEXP01.S dN, a
    dn = maddn(dn, rr, rr); // MADDN.S dN, R, R
    hneg = h ^ SIGN; // NEG.S HN, H
    rr = addexpm(rr, exr); // ADDEXPM.S R, ex
    hneg = addexp(hneg, exr); // ADDEXP.S HN, ex
    let (v, f) = divn(rr, dn, hneg, e); // DIVN.S R, dN, HN
    fsr |= fsr_bits(f);
    (v, fsr)
}

#[test]
fn the_published_square_root_sequence_is_correctly_rounded_in_every_mode() {
    let ops = operands();
    for rm in 0..4u32 {
        for &a in &ops {
            let got = square_root(a, rm);
            let (v, f) = float::sqrt::<B32>(u64::from(a), env(rm));
            let v = if is_nan(v as u32) {
                DEFAULT_NAN
            } else {
                v as u32
            };
            assert_eq!(
                got,
                (v, fsr_bits(f)),
                "sqrt {a:08x} rm={rm}: got {:08x} fsr {:03x}, want {v:08x} fsr {:03x}",
                got.0,
                got.1,
                fsr_bits(f)
            );
        }
    }
}

#[test]
fn nexp01_narrows_into_one_to_four_and_negates() {
    // *ISA Summary* §8.3.225's operation, case by case.
    assert_eq!(narrow(0x3f80_0000), (0x3f80_0000, 0)); // 1 stays
    assert_eq!(narrow(0x4080_0000), (0x3f80_0000, 1)); // 4 -> 1
    assert_eq!(narrow(0x4000_0000), (0x4000_0000, 0)); // 2 stays
    assert_eq!(narrow(0x3f40_0000), (0x4040_0000, -1)); // 0.75 -> 3
    assert_eq!(narrow(0x0000_0000).0, 0x4000_0000); // zero -> 2.0
    assert_eq!(narrow(0x7f80_0000).0, 0x3f80_0000); // inf -> 1.0
    assert_eq!(narrow(0x0000_0001), (0x4000_0000, -75)); // 2^-149 = 2 * 4^-75
}
