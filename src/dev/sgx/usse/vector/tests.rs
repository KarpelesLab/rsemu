use super::*;

#[test]
fn half_floats_round_trip() {
    for h in [0u16, 0x3c00, 0xbc00, 0x7bff, 0x0001, 0x03ff, 0x7c00, 0x3555] {
        assert_eq!(f32_to_f16(f16_to_f32(h)), h, "{h:#x}");
    }
    assert_eq!(f32_to_f16(1.0), 0x3c00);
    assert_eq!(f32_to_f16(65520.0), 0x7c00);
    assert_eq!(f16_to_f32(0x3555), 0.333_251_95);
}

#[test]
fn unorm8_packs_and_unpacks() {
    assert_eq!(Fmt::U8.encode(1.0, true), 255);
    assert_eq!(Fmt::U8.encode(0.5, true), 128);
    assert_eq!(Fmt::U8.encode(-3.0, true), 0);
    assert_eq!(Fmt::U8.decode(255, true), 1.0);
    assert_eq!(Fmt::S16.encode(-2.6, false), 0xfffd);
}

#[test]
fn the_extended_table_follows_the_first() {
    assert_eq!(SW32[4], XYZW);
    assert_eq!(SW32[17], [Z, W, X, Y]);
}
