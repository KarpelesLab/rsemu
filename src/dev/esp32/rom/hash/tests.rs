use super::*;

#[test]
fn md5_matches_rfc_1321s_suite() {
    let hex = |d: [u8; 16]| {
        d.iter()
            .map(|b| alloc::format!("{b:02x}"))
            .collect::<String>()
    };
    assert_eq!(hex(md5(b"")), "d41d8cd98f00b204e9800998ecf8427e");
    assert_eq!(hex(md5(b"abc")), "900150983cd24fb0d6963f7d28e17f72");
    assert_eq!(
        hex(md5(
            b"12345678901234567890123456789012345678901234567890123456789012345678901234567890"
        )),
        "57edf4a22be3c955ac49da2e2107b67a"
    );
}

#[test]
fn crcs_match_their_check_values() {
    // The check value of each catalogued CRC over "123456789".
    let d = b"123456789";
    assert_eq!(!crc(32, 0x04c1_1db7, !0, true, d), 0xcbf4_3926, "CRC-32");
    assert_eq!(crc(16, 0x1021, 0xffff, false, d), 0x29b1, "CCITT-FALSE");
    assert_eq!(crc(8, 0x07, 0, false, d), 0xf4, "CRC-8");
    assert_eq!(crc(8, 0x31, 0, true, d), 0xa1, "MAXIM");
}

#[test]
fn sha_pads_as_fips_180_4_says() {
    let mut h = Alg::Sha256.init();
    let d = Alg::Sha256.finish(&mut h, b"abc", 3);
    assert_eq!(d[..4], [0xba, 0x78, 0x16, 0xbf]);
    let mut h = Alg::Sha1.init();
    let d = Alg::Sha1.finish(&mut h, b"abc", 3);
    assert_eq!(d[..4], [0xa9, 0x99, 0x3e, 0x36]);
    let mut h = Alg::Sha512.init();
    let d = Alg::Sha512.finish(&mut h, b"abc", 3);
    assert_eq!(d[..4], [0xdd, 0xaf, 0x35, 0xa1]);
}

use alloc::string::String;
