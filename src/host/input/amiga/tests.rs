use super::*;

#[test]
fn the_matrix_table_legends_land_on_their_codes() {
    // Spot checks against Appendix G's table, one per row and column group.
    let code = |c: u8| rawkey(Keysym::from_ascii(c)).map(|k| k.code);
    assert_eq!(code(b'`'), Some(0x00));
    assert_eq!(code(b'1'), Some(0x01));
    assert_eq!(code(b'0'), Some(0x0a));
    assert_eq!(code(b'\\'), Some(0x0d));
    assert_eq!(code(b'q'), Some(0x10));
    assert_eq!(code(b']'), Some(0x1b));
    assert_eq!(code(b'a'), Some(0x20));
    assert_eq!(code(b'\''), Some(0x2a));
    assert_eq!(code(b'z'), Some(0x31));
    assert_eq!(code(b'b'), Some(0x35), "chapter 8's own example: B is $35");
    assert_eq!(code(b'/'), Some(0x3a));
    assert_eq!(code(b' '), Some(0x40));
    assert_eq!(rawkey(Keysym::F1).map(|k| k.code), Some(0x50));
    assert_eq!(rawkey(Keysym(0xffc7)).map(|k| k.code), Some(0x59), "F10");
    assert_eq!(rawkey(Keysym::RETURN).map(|k| k.code), Some(0x44));
    assert_eq!(rawkey(Keysym::DELETE).map(|k| k.code), Some(0x46));
    assert_eq!(rawkey(Keysym::LEFT).map(|k| k.code), Some(0x4f));
    assert_eq!(rawkey(Keysym::CONTROL_R).map(|k| k.code), Some(0x63));
    assert_eq!(code(b'!'), Some(0x01));
    assert_eq!(rawkey(Keysym::from_ascii(b'B')), RawKey::shift(0x35));
}

#[cfg(feature = "dev-amiga-keyboard")]
#[test]
fn keys_the_amiga_lacks_send_nothing() {
    let mut map = AmigaKeyMap::new();
    for k in [Keysym::HOME, Keysym::END, Keysym::PAGE_UP, Keysym::F12] {
        assert!(map.encode(k, true).is_empty(), "{k}");
    }
}

#[cfg(feature = "dev-amiga-keyboard")]
#[test]
fn a_shifted_character_brings_its_own_shift_unless_one_is_held() {
    use crate::dev::amiga::keyboard::code::KEY_UP;
    let mut map = AmigaKeyMap::new();
    assert_eq!(map.encode(Keysym::from_ascii(b'!'), true), [0x60, 0x01]);
    assert_eq!(
        map.encode(Keysym::from_ascii(b'!'), false),
        [0x01 | KEY_UP, 0x60 | KEY_UP]
    );
    assert_eq!(map.encode(Keysym::SHIFT_L, true), [0x60]);
    assert_eq!(map.encode(Keysym::from_ascii(b'!'), true), [0x01]);
}
