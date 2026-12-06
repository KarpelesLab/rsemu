use super::*;

fn walk(std: Standard, lace: bool, mut b: Beam, n: u64) -> Beam {
    for _ in 0..n {
        b.advance(std, lace);
    }
    b
}

#[test]
fn a_pal_field_is_313_lines_of_227_counts() {
    let b = Beam::power_on();
    assert_eq!(b.ticks_to_field(Standard::Pal), 313 * 227);
    let end = walk(Standard::Pal, false, b, 313 * 227 - 1);
    assert_eq!((end.vpos, end.hpos), (312, 226), "the manual's (226,312)");
    let next = walk(Standard::Pal, false, end, 1);
    assert_eq!((next.vpos, next.hpos, next.lof), (0, 0, true));
}

#[test]
fn ntsc_lines_alternate_and_the_four_field_pattern_follows() {
    let std = Standard::Ntsc;
    let b = Beam::power_on();
    assert_eq!(b.line_len(std), 227);
    let second = walk(std, false, b, 227);
    assert_eq!(
        (second.vpos, second.hpos, second.line_len(std)),
        (1, 0, 228)
    );
    // 263 lines, starting short: 132 short and 131 long.
    assert_eq!(b.ticks_to_field(std), 263 * 227 + 131);
    // Interlaced: fields of 263 then 262, which is the manual's pattern.
    let f2 = walk(std, true, b, b.ticks_to_field(std));
    assert_eq!((f2.vpos, f2.hpos, f2.lof), (0, 0, false));
    assert_eq!(f2.field_len(std), 262);
    assert!(
        f2.lol,
        "a 263-line field starting short ends short, so this starts long"
    );
    let f3 = walk(std, true, f2, f2.ticks_to_field(std));
    assert!(f3.lof && f3.lol, "262 lines keep the phase");
}

#[test]
fn looking_ahead_agrees_with_walking() {
    for std in [Standard::Pal, Standard::Ntsc] {
        for lace in [false, true] {
            let start = Beam {
                vpos: 100,
                hpos: 17,
                lof: true,
                lol: true,
            };
            for n in [0, 1, 209, 210, 211, 5000, 71_051, 200_000] {
                assert_eq!(
                    start.ahead(std, lace, n),
                    walk(std, lace, start, n),
                    "{std:?} {n}"
                );
            }
            let to = start.ticks_to_field(std);
            let there = walk(std, lace, start, to);
            assert_eq!((there.vpos, there.hpos), (0, 0));
            let short = walk(std, lace, start, to - 1);
            assert_ne!(short.vpos, 0);
        }
    }
}

#[test]
fn the_register_views_split_v8_off() {
    let b = Beam {
        vpos: 0x12c,
        hpos: 0xe2,
        lof: true,
        lol: false,
    };
    assert_eq!(b.vposr(), 0x8001);
    assert_eq!(b.vhposr(), 0x2ce2);
}
