use super::*;

/// A host double, for comparison in tests only — the implementation
/// never touches one.
fn f(bits: u32) -> f64 {
    f64::from(f32::from_bits(bits))
}

#[test]
fn the_nan_convention_is_the_sh4s() {
    // Fraction MSB set is *signaling* on this FPU (table 6.2).
    assert_eq!(class(0x7fc0_0000, false, false), Class::SNan);
    assert_eq!(class(0x7fbf_ffff, false, false), Class::QNan);
    assert_eq!(class(0x7ff8_0000_0000_0000, true, false), Class::SNan);
    assert_eq!(class(0x0000_0001, false, false), Class::Denorm);
    assert_eq!(class(0x8000_0001, false, true), Class::Zero(true));
}

#[test]
fn fsca_is_within_the_manuals_error_bound_everywhere() {
    let bound = 2f64.powi(-21);
    for k in (0..65536u32).step_by(7) {
        let (s, c) = sin_cos_turn(k);
        let angle = 2.0 * core::f64::consts::PI * f64::from(k) / 65536.0;
        assert!((f(s) - angle.sin()).abs() <= bound, "sin at {k}");
        assert!((f(c) - angle.cos()).abs() <= bound, "cos at {k}");
    }
    // The exact points are exact.
    assert_eq!(sin_cos_turn(0), (0, 0x3f80_0000));
    assert_eq!(sin_cos_turn(0x4000).0, 0x3f80_0000);
}
