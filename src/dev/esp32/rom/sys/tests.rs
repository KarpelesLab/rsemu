use super::*;

#[test]
fn analog_i2c_fields() {
    assert_eq!(field_mask(7, 0), 0xff);
    assert_eq!(field_mask(5, 4), 0x30);
    assert_eq!(field_mask(3, 4), 0);
}
