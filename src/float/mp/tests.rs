use super::*;

fn b(v: u128) -> Big {
    Big::from_u128(v)
}

#[test]
fn big_arithmetic_agrees_with_u128() {
    let xs: [u128; 6] = [
        0,
        1,
        0xffff_ffff_ffff_ffff,
        0x1_0000_0000_0000_0000,
        0x1234_5678_9abc_def0_1357_9bdf_2468_ace0,
        u128::MAX >> 3,
    ];
    for &x in &xs {
        for &y in &xs {
            if let Some(s) = x.checked_add(y) {
                assert_eq!(b(x).add(&b(y)).to_u128(), Some(s));
            }
            if x >= y {
                assert_eq!(b(x).sub(&b(y)).to_u128(), Some(x - y));
            }
            if let Some(p) = x.checked_mul(y) {
                assert_eq!(b(x).mul(&b(y)).to_u128(), Some(p));
            }
            if y != 0 {
                let (q, r) = b(x).div_rem(&b(y));
                assert_eq!(q.to_u128(), Some(x / y), "{x:#x} / {y:#x}");
                assert_eq!(r.to_u128(), Some(x % y));
            }
            assert_eq!(b(x).cmp(&b(y)), x.cmp(&y));
        }
        for n in [0u64, 1, 13, 63, 64, 65, 100] {
            let (q, lost) = b(x).shr(n);
            let want = if n >= 128 { 0 } else { x >> n };
            assert_eq!(q.to_u128(), Some(want));
            assert_eq!(lost, n > 0 && x & ((1u128 << n.min(127)) - 1) != 0);
            if x.leading_zeros() as u64 >= n {
                assert_eq!(b(x).shl(n).to_u128(), Some(x << n));
            }
        }
    }
}

#[test]
fn long_division_is_exact_on_wide_operands() {
    // (2^200 + 12345) = q * d + r with d > 2^64, checked by multiplying
    // back rather than against another implementation.
    let a = Big::pow2(200).add_u64(12345);
    let d = b(0xdead_beef_cafe_babe_f00d_1234_5678);
    let (q, r) = a.div_rem(&d);
    assert_eq!(q.mul(&d).add(&r), a);
    assert_eq!(r.cmp(&d), Ordering::Less);
}

#[test]
fn the_error_bounds_enclose_the_exact_results() {
    // 1/3 and 2/3 at 64 bits: the enclosures must contain the exact
    // rationals, which is checked by cross-multiplying in integers.
    let w = 64;
    let one = Ax::int(1, w);
    let third = one.div_u64(3);
    let two_thirds = Ax::int(2, w).div(&Ax::int(3, w), w).unwrap();
    let prod = third.mul(&two_thirds, w); // 2/9
    for (ax, num, den) in [(&third, 1u128, 3u128), (&two_thirds, 2, 3), (&prod, 2, 9)] {
        let lo = ax.mag.sub(&ax.err).to_u128().unwrap();
        let hi = ax.mag.add(&ax.err).to_u128().unwrap();
        // lo * den <= num * 2^w <= hi * den
        let target = num << w;
        assert!(lo * den <= target && target <= hi * den);
    }
}
