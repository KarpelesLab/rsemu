use super::*;
use alloc::format;

#[test]
fn every_type_reports_its_width() {
    assert_eq!(Type::I1.bits(), 1);
    assert_eq!(Type::I32.bits(), 32);
    assert_eq!(Type::V128.bits(), 128);
    assert!(Type::I1.is_int());
    assert!(!Type::I1.is_float());
    assert!(Type::F64.is_float());
    assert!(!Type::V128.is_int() && !Type::V128.is_float());
}

#[test]
fn a_float_immediate_keeps_its_bits() {
    // The point of carrying bits: a signalling NaN payload survives, where
    // a host f64 round-trip may quietly canonicalise it.
    let snan = Const::F64Bits(0x7ff0_0000_0000_0001);
    assert_eq!(snan.bits(), 0x7ff0_0000_0000_0001);
    assert_eq!(format!("{snan}"), "f64:0x7ff0000000000001");
}

#[test]
fn temps_display_as_they_index() {
    assert_eq!(format!("{}", Temp(7)), "t7");
    assert_eq!(Temp(7).index(), 7);
}
