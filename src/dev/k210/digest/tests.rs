use super::*;

#[test]
fn fips_180_4_examples() {
    // FIPS 180-4 / NIST CSRC example values: "abc" and the 448-bit message.
    assert_eq!(
        sha256(b"abc")[..8],
        [0xba, 0x78, 0x16, 0xbf, 0x8f, 0x01, 0xcf, 0xea]
    );
    let two = sha256(b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq");
    assert_eq!(two[..4], [0x24, 0x8d, 0x6a, 0x61]);
    assert_eq!(two[28..], [0x19, 0xdb, 0x06, 0xc1]);
    // And the empty message.
    assert_eq!(sha256(b"")[..4], [0xe3, 0xb0, 0xc4, 0x42]);
}
