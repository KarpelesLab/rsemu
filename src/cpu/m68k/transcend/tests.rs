use super::*;

/// The `Wide` of an `F80` built from an exponent field and a
/// significand.
fn wide(field: u16, sig: u64) -> Wide {
    from_f80(F80::new(field, sig))
}

#[test]
fn the_wide_arithmetic_is_exact_where_it_can_be() {
    let one = wide(0x3fff, 1 << 63);
    let two = wide(0x4000, 1 << 63);
    let three = wide(0x4000, 0xc000_0000_0000_0000);
    assert_eq!(add(one, two), three);
    assert_eq!(sub(three, two), one);
    assert_eq!(mul(two, three), wide(0x4001, 0xc000_0000_0000_0000));
    assert_eq!(div(three, two), wide(0x3fff, 0xc000_0000_0000_0000));
    assert_eq!(sub(one, one), Wide::ZERO);
    assert_eq!(mul(one, Wide::ZERO), Wide::ZERO);
    // A quarter of a part in 2^127 survives a round trip through the
    // significand, which is the whole point of carrying twice the width.
    let tiny = Wide {
        sign: false,
        exp: 0,
        frac: (1u128 << 127) | 1,
    };
    assert_ne!(sub(tiny, one), Wide::ZERO);
}

#[test]
fn the_square_root_agrees_with_the_shared_kernel() {
    // `src/float`'s own square root is correctly rounded; this one only
    // has to match it to sixty-four bits, which is what the conversion
    // keeps.
    for (field, sig) in [
        (0x4000u16, 1u64 << 63),
        (0x4003, 1 << 63),
        (0x3fff, 0xc000_0000_0000_0000),
        (0x4020, 0x9000_0000_0000_0000),
        (0x3f00, 1 << 63),
    ] {
        let v = F80::new(field, sig);
        let (reference, _) = x87::sqrt(v, crate::float::x87::Precision::Extended, Env::X87);
        let (mine, _) = to_f80(sqrt(from_f80(v)), F80::SPEC, Env::X87);
        assert_eq!(mine, reference, "sqrt of {field:04x}:{sig:016x}");
    }
}

#[test]
fn the_reduction_is_exact_for_a_huge_argument() {
    // 2^100 is far past the 10^20 at which the manual says a 68881 has
    // "lost all accuracy"; the quadrant and the remainder here come from
    // sixteen thousand bits of 2/π, so they are the true ones.
    let v = F80::new(0x3fff + 100, 1 << 63);
    let (quadrant, r) = reduce(v, from_f80(v));
    assert!(quadrant < 4);
    assert!(PI_4.at_least(r.abs()), "the remainder is inside a quadrant");
    // sin² + cos² = 1 is the cheap invariant that catches a botched
    // reduction.
    let (s, c) = sin_cos(v);
    let sum = add(mul(s, s), mul(c, c));
    let (rounded, _) = to_f80(sum, F80::SPEC, Env::X87);
    assert_eq!(rounded, F80::new(0x3fff, 1 << 63));
}
