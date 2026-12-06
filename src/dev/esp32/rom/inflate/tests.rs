use super::*;

#[test]
fn stored_fixed_and_truncated_streams() {
    // zlib's "hello hello hello\n" at level 9, a fixed-Huffman block.
    let z = [
        0x78, 0xda, 0xcb, 0x48, 0xcd, 0xc9, 0xc9, 0x57, 0xc8, 0x40, 0x90, 0x5c, 0x00, 0x40, 0xb5,
        0x06, 0x87,
    ];
    let (out, end) = inflate(&z, true);
    assert_eq!(end, End::Done);
    assert_eq!(out, b"hello hello hello\n");
    let (part, end) = inflate(&z[..8], true);
    assert_eq!(end, End::Short);
    assert!(b"hello hello hello\n".starts_with(&part));
    // A stored block: BFINAL, BTYPE 00, LEN 3, NLEN.
    let raw = [0x01, 0x03, 0x00, 0xfc, 0xff, b'a', b'b', b'c'];
    assert_eq!(inflate(&raw, false), (b"abc".to_vec(), End::Done));
    assert_eq!(adler32(b"Wikipedia"), 0x11e6_0398);
}
