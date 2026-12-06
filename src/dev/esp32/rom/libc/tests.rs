use super::*;

#[test]
fn strtol_follows_the_standard() {
    assert_eq!(parse_int(b"  -42x", 10), (42, true, 5, false));
    assert_eq!(parse_int(b"0x1F", 0), (31, false, 4, false));
    assert_eq!(parse_int(b"017", 0), (15, false, 3, false));
    assert_eq!(parse_int(b"zz", 10), (0, false, 0, false));
    assert_eq!(to_long(1 << 40, false, true), 0x7fff_ffff);
    assert_eq!(digits(255, 16), b"ff");
    assert_eq!(compare(b"abc", b"abd", false), -1);
    assert_eq!(compare(b"ABC", b"abc", true), 0);
}
