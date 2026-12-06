use super::*;

#[test]
fn radix_digits() {
    assert_eq!(radix(0, 10, false), b"0");
    assert_eq!(radix(0xbeef, 16, true), b"BEEF");
    assert_eq!(radix(8, 8, false), b"10");
}
