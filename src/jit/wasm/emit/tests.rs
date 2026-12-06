use super::*;
use alloc::vec;

#[test]
fn unsigned_leb128_matches_the_specifications_examples() {
    // Core specification §5.2.2, and the canonical worked examples every
    // encoder is checked against.
    let cases: &[(u64, &[u8])] = &[
        (0, &[0x00]),
        (1, &[0x01]),
        (127, &[0x7f]),
        (128, &[0x80, 0x01]),
        (624_485, &[0xe5, 0x8e, 0x26]),
        (
            u64::MAX,
            &[0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x01],
        ),
    ];
    for &(v, want) in cases {
        let mut out = Vec::new();
        uleb(&mut out, v);
        assert_eq!(out, want, "uleb({v})");
        assert_eq!(uleb_len(v), want.len(), "uleb_len({v})");
    }
}

#[test]
fn signed_leb128_stops_on_the_sign_bit_and_not_on_the_value() {
    // The rule that is easy to get wrong: 64 needs two bytes unsigned-wise
    // but its low byte's bit 6 is set, so a one-byte encoding would read
    // back as -64.
    let cases: &[(i64, &[u8])] = &[
        (0, &[0x00]),
        (1, &[0x01]),
        (-1, &[0x7f]),
        (63, &[0x3f]),
        (64, &[0xc0, 0x00]),
        (-64, &[0x40]),
        (-65, &[0xbf, 0x7f]),
        (-123_456, &[0xc0, 0xbb, 0x78]),
    ];
    for &(v, want) in cases {
        let mut out = Vec::new();
        sleb(&mut out, v);
        assert_eq!(out, want, "sleb({v})");
    }
}

#[test]
fn a_body_declares_its_locals_grouped_by_type() {
    // §5.5.13: `vec(locals)`, each `(count, valtype)`. Two groups when both
    // banks are used, one when only the i64 bank is, and — the case a
    // careless encoder gets wrong — a *zero-length* vector when neither is.
    let f = Func::new(3, 1);
    let out = f.finish();
    assert_eq!(&out[1..], &[0x02, 0x03, ty::I64, 0x01, ty::I32, op::END]);
    let f = Func::new(0, 0);
    let out = f.finish();
    assert_eq!(&out[1..], &[0x00, op::END]);
}

#[test]
fn a_module_carries_its_header_and_its_sections_in_order() {
    let types = vec![FuncType {
        params: vec![ty::I32, ty::I32],
        results: vec![ty::I64],
    }];
    let mut f = Func::new(1, 0);
    f.i64_const(7);
    f.op(op::RETURN);
    let m = module(&types, &[], ("e", "m"), "b", 0, &f.finish());
    assert_eq!(&m[..8], &HEADER);
    // Section ids ascend, which the specification requires of the known
    // sections (§5.5.2): 1 type, 2 import, 3 function, 7 export, 10 code.
    let mut at = 8;
    let mut seen = Vec::new();
    while at < m.len() {
        seen.push(m[at]);
        at += 1;
        let mut len = 0u64;
        let mut shift = 0;
        loop {
            let b = m[at];
            at += 1;
            len |= u64::from(b & 0x7f) << shift;
            shift += 7;
            if b & 0x80 == 0 {
                break;
            }
        }
        at += len as usize;
    }
    assert_eq!(seen, vec![1, 2, 3, 7, 10]);
    assert_eq!(at, m.len(), "a section length overran the module");
}
