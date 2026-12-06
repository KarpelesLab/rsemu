use super::*;

#[test]
fn data_types_classify_as_the_specification_lays_them_out() {
    assert!(DataType::DCS_LONG_WRITE.is_long());
    assert!(DataType::GENERIC_LONG_WRITE.is_long());
    assert!(!DataType::DCS_SHORT_WRITE_1.is_long());
    assert!(!DataType::SET_MAX_RETURN_SIZE.is_long());
    assert!(DataType::DCS_READ.is_read());
    assert!(DataType::GENERIC_READ_2.is_read());
    assert!(!DataType::DCS_SHORT_WRITE_0.is_read());
    assert_eq!(DataType::DCS_SHORT_WRITE_1.short_len(), 2);
    assert_eq!(DataType::DCS_SHORT_WRITE_0.short_len(), 1);
    assert_eq!(DataType::GENERIC_SHORT_WRITE_0.short_len(), 0);
}

#[test]
fn codings_pack_and_quantize_as_dcs_does() {
    let mut out = Vec::new();
    ColorCoding::Rgb565.pack([0xff, 0x00, 0xff], &mut out);
    assert_eq!(out, [0xf8, 0x1f]);
    out.clear();
    ColorCoding::Rgb666.pack([0x13, 0xff, 0x80], &mut out);
    assert_eq!(out, [0x10, 0xfc, 0x80]);
    assert_eq!(ColorCoding::Rgb565.quantize([0xff, 0xff, 0xff]), [0xff; 3]);
    assert_eq!(
        ColorCoding::Rgb565.quantize([0x08, 0x04, 0x00]),
        [0x08, 0x04, 0]
    );
    assert_eq!(ColorCoding::Rgb888.quantize([1, 2, 3]), [1, 2, 3]);
    assert_eq!(expand(0x1f, 5), 0xff);
    assert_eq!(expand(0x3f, 6), 0xff);
    assert_eq!(expand(0, 6), 0);
}
