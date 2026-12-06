use super::*;

/// The value `sig × 2^(field - 16383 - 63)`.
fn f(field: u16, sig: u64) -> F80 {
    F80::new(field, sig)
}

#[test]
fn an_unnormalized_number_is_normalized_before_use() {
    // M68881UM §3.5.1: "If an external operand is an extended precision
    // unnormalized number, the number is normalized before it is used in
    // an arithmetic operation."
    // $4000 with the significand one place down is the same value as
    // $3fff with it in place — that is, 2.0 written twice.
    let two = f(0x4000, 0x8000_0000_0000_0000);
    let unnormal = f(0x4001, 0x4000_0000_0000_0000);
    assert_eq!(canonical(unnormal), two);
    assert_eq!(canonical(two), two, "a normal is left alone");
    // A negative one keeps its sign.
    let neg = f(0x8000 | 0x4001, 0x4000_0000_0000_0000);
    assert_eq!(canonical(neg), f(0x8000 | 0x4000, 0x8000_0000_0000_0000));
    // Eight places down.
    assert_eq!(canonical(f(0x4008, 0x0080_0000_0000_0000)), two);
}

#[test]
fn an_unnormalized_zero_becomes_a_signed_zero() {
    // "If the external operand is an extended precision unnormalized zero
    // (i.e., with a mantissa of all zeros), the number is converted to an
    // extended precision normalized zero."
    assert_eq!(canonical(f(0x4000, 0)), F80::ZERO);
    assert_eq!(canonical(f(0x8000 | 0x4000, 0)), F80::new(0x8000, 0));
}

#[test]
fn normalizing_below_the_exponent_range_gives_a_denormal() {
    // An unnormalized number whose significand cannot be shifted up far
    // enough lands on the subnormal grid, which is exponent field zero.
    let v = f(0x0003, 0x0000_0000_0000_0001);
    let out = canonical(v);
    assert_eq!(out.exp_field(), 0, "the subnormal encoding");
    assert_eq!(out.sig, 1 << 2, "shifted by the exponent it had to spare");
}

#[test]
fn a_pseudo_infinity_and_a_pseudo_nan_are_ordinary_ones() {
    // Figure 3-6: for an infinity "the most significant bit of the
    // mantissa (the integer bit) is a don't care"; §3.2.5 says the same
    // for a NaN. x87 calls both unsupported.
    assert_eq!(canonical(f(0x7fff, 0)), F80::INFINITY);
    assert!(is_infinity(canonical(f(0x7fff, 0))));
    let pseudo_nan = f(0x7fff, 0x4000_0000_0000_0001);
    assert!(is_nan(canonical(pseudo_nan)));
    assert_eq!(canonical(pseudo_nan).sig, 0xc000_0000_0000_0001);
    // And x87 itself still rejects them, which is right for x87.
    assert_eq!(
        x87::classify(f(0x7fff, 0)),
        crate::float::x87::X87Class::Unsupported
    );
}

#[test]
fn the_created_nan_is_the_manuals_and_not_x87s() {
    // §3.2.5: "for any precision, all bits of the mantissa are ones".
    assert_eq!(CREATED_NAN.sig, u64::MAX);
    assert_eq!(CREATED_NAN.exp_field(), 0x7fff);
    assert!(!CREATED_NAN.sign(), "positive, as this core reads it");
    assert!(is_nan(CREATED_NAN) && !is_snan(CREATED_NAN));
    // x87's indefinite is a different value, and it is what `src/float`
    // delivers, so generation is intercepted.
    assert_ne!(F80::INDEFINITE, CREATED_NAN);
    assert_eq!(generated_nan(F80::INDEFINITE, &[F80::ZERO]), CREATED_NAN);
    // A propagated NaN is kept: one of the operands was a NaN.
    let payload = f(0x7fff, 0xc000_0000_0000_1234);
    assert_eq!(generated_nan(payload, &[payload, F80::ZERO]), payload);
    // And a number is never touched.
    assert_eq!(generated_nan(F80::ZERO, &[]), F80::ZERO);
}

#[test]
fn the_rounding_precision_shortens_the_exponent_range_too() {
    // §2.2.2: "if the single or double precision mode is selected, the
    // exponent value is in the correct range for the single or double
    // precision format" — which x87's PC does not do.
    let mut fpu = Fpu::RESET;
    assert_eq!(fpu.spec(), F80::SPEC);
    fpu.fpcr = 1 << 6;
    assert_eq!(fpu.spec(), Spec::interchange(24, 127));
    fpu.fpcr = 2 << 6;
    assert_eq!(fpu.spec(), Spec::interchange(53, 1023));
    // "11 (undefined, reserved)" reads as extended here.
    fpu.fpcr = 3 << 6;
    assert_eq!(fpu.spec(), F80::SPEC);
}

#[test]
fn the_rounding_modes_are_the_manuals_order() {
    // Figure 2-3: 00 to nearest, 01 toward zero, 10 toward minus
    // infinity, 11 toward plus infinity.
    let with = |bits: u32| {
        Fpu {
            fpcr: bits << 4,
            ..Fpu::RESET
        }
        .round()
    };
    assert_eq!(with(0), Round::TiesEven);
    assert_eq!(with(1), Round::TowardZero);
    assert_eq!(with(2), Round::TowardNegative);
    assert_eq!(with(3), Round::TowardPositive);
}

#[test]
fn the_condition_codes_are_table_2_1() {
    let mut fpu = Fpu::RESET;
    let cc = |fpu: &mut Fpu, v: F80| {
        fpu.set_condition(v);
        fpu.condition()
    };
    assert_eq!(cc(&mut fpu, F80::ZERO), (false, true, false, false));
    assert_eq!(
        cc(&mut fpu, F80::new(0x8000, 0)),
        (true, true, false, false)
    );
    assert_eq!(cc(&mut fpu, F80::INFINITY), (false, false, true, false));
    assert_eq!(
        cc(&mut fpu, F80::new(0xffff, 1 << 63)),
        (true, false, true, false)
    );
    assert_eq!(cc(&mut fpu, CREATED_NAN), (false, false, false, true));
    assert_eq!(
        cc(&mut fpu, F80::new(0xffff, u64::MAX)),
        (true, false, false, true)
    );
    // 1.0 and -1.0 are "normalized", which is all four bits clear.
    let one = F80::new(0x3fff, 1 << 63);
    assert_eq!(cc(&mut fpu, one), (false, false, false, false));
    assert_eq!(
        cc(&mut fpu, F80::new(0xbfff, 1 << 63)),
        (true, false, false, false)
    );
}

#[test]
fn the_accrued_byte_is_the_five_equations() {
    // §2.3.4's equations, each tested on its own.
    let accrued = |exc: u16| {
        let mut fpu = Fpu::RESET;
        fpu.raise(exc);
        fpu.accrue();
        (fpu.fpsr & 0xff) as u8
    };
    assert_eq!(accrued(bits::BSUN), bits::AEXC_IOP);
    assert_eq!(accrued(bits::SNAN), bits::AEXC_IOP);
    assert_eq!(accrued(bits::OPERR), bits::AEXC_IOP);
    assert_eq!(accrued(bits::DZ), bits::AEXC_DZ);
    assert_eq!(accrued(bits::INEX1), bits::AEXC_INEX);
    assert_eq!(accrued(bits::INEX2), bits::AEXC_INEX);
    // Overflow accrues as overflow *and* inexact.
    assert_eq!(accrued(bits::OVFL), bits::AEXC_OVFL | bits::AEXC_INEX);
    // Underflow alone accrues nothing: it needs INEX2 with it.
    assert_eq!(accrued(bits::UNFL), 0);
    assert_eq!(
        accrued(bits::UNFL | bits::INEX2),
        bits::AEXC_UNFL | bits::AEXC_INEX
    );
}

#[test]
fn the_highest_priority_enabled_exception_is_the_one_reported() {
    // §2.2.1: "the bits of the ENABLE byte are organized in decreasing
    // priority, left to right, i.e. BSUN is the highest priority, and
    // INEX1 is the lowest".
    let mut fpu = Fpu::RESET;
    fpu.raise(bits::OPERR | bits::INEX2);
    assert_eq!(fpu.pending_trap(), None, "no trap is enabled");
    fpu.fpcr = u32::from(bits::INEX2);
    assert_eq!(fpu.pending_trap(), Some(49));
    fpu.fpcr = u32::from(bits::OPERR | bits::INEX2);
    assert_eq!(fpu.pending_trap(), Some(52), "OPERR outranks INEX2");
    fpu.raise(bits::SNAN);
    fpu.fpcr |= u32::from(bits::SNAN);
    assert_eq!(fpu.pending_trap(), Some(54), "and SNAN outranks OPERR");
}

#[test]
fn the_extended_format_in_memory_is_ninety_six_bits() {
    // Table 3-3: a word of sign and exponent, a word of zeros, then the
    // significand. 1.0 is $3fff 0000 8000000000000000.
    let one = F80::new(0x3fff, 1 << 63);
    assert_eq!(write_extended(one), [0x3fff_0000, 0x8000_0000, 0]);
    assert_eq!(read_extended(0x3fff_0000, 0x8000_0000, 0), one);
    // The middle word is ignored on the way in, as the hardware ignores
    // it.
    assert_eq!(read_extended(0x3fff_beef, 0x8000_0000, 0), one);
}

#[test]
fn tininess_is_measured_against_the_rounding_precisions_range() {
    // §6.1.5's note: "An underflow can occur when the destination is a
    // floating-point data register and the selected rounding precision is
    // single or double even if the intermediate result is large enough to
    // be represented as an extended precision number."
    let small = F80::new(0x3fff - 200, 1 << 63); // 2^-200
    assert!(!is_tiny(small, F80::SPEC), "an extended normal");
    assert!(
        is_tiny(small, Spec::interchange(24, 127)),
        "tiny for single"
    );
    assert!(
        !is_tiny(small, Spec::interchange(53, 1023)),
        "not for double"
    );
    assert!(!is_tiny(F80::ZERO, F80::SPEC), "a zero is not tiny");
    assert!(!is_tiny(F80::INFINITY, F80::SPEC));
    assert!(!is_tiny(CREATED_NAN, F80::SPEC));
    // An extended subnormal is tiny at every precision.
    assert!(is_tiny(F80::new(0, 1), F80::SPEC));
}
