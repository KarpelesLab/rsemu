use super::super::beam::Standard;
use super::*;
use alloc::vec::Vec;

fn at(vpos: u16, hpos: u16) -> Beam {
    Beam {
        vpos,
        hpos,
        lof: true,
        lol: false,
    }
}

#[test]
fn a_phase_survives_its_snapshot_code_and_a_bad_code_does_not() {
    for phase in [Phase::Fetch1, Phase::Fetch2, Phase::Wait, Phase::Halted] {
        assert_eq!(Phase::from_code(phase.code()), Some(phase));
    }
    assert_eq!(Phase::from_code(4), None);
}

#[test]
fn the_manuals_end_of_list_wait_never_ends() {
    // "$FFFF,$FFFE ... the largest number that will ever appear in the
    // comparison is $FFE2." Line 255 is reached; count $FE never is.
    for v in 0..313 {
        for h in 0..227 {
            assert!(!beam_reached(0xffff, 0xfffe, v, h), "({h},{v})");
        }
    }
    assert_eq!(
        ticks_until_reached(0xffff, 0xfffe, &at(0, 0), Standard::Pal),
        None
    );
}

#[test]
fn line_256_compares_as_line_zero() {
    // $9601,$FF00: wait for line 150, ignore horizontal.
    assert!(beam_reached(0x9601, 0xff00, 150, 0));
    assert!(!beam_reached(0x9601, 0xff00, 149, 226));
    assert!(
        !beam_reached(0x9601, 0xff00, 256 + 3, 0),
        "the vertical comparison is on eight bits"
    );
}

#[test]
fn v7_cannot_be_masked_and_that_is_why_the_manual_needs_two_loops() {
    // "$0F01,$8F00 ; Wait for VP=0xxx1111" — only VE3-VE0 enabled, yet V7
    // still takes part. Past line 128 the masked position is at least $80,
    // which is above $0F: "the interrupt will happen on every scan line".
    assert!(!beam_reached(0x0f01, 0x8f00, 0x0e, 0));
    assert!(beam_reached(0x0f01, 0x8f00, 0x1f, 0));
    assert!(!beam_reached(0x0f01, 0x8f00, 0x10, 0), "$10 masks to $00");
    assert!(beam_reached(0x0f01, 0x8f00, 0x80, 0), "V7 leaks through");
}

#[test]
fn the_horizontal_half_ignores_its_low_bit() {
    assert!(beam_reached(0x00e3, 0x80fe, 0, 0xe2));
    assert!(!beam_reached(0x00e3, 0x80fe, 0, 0xe1));
}

#[test]
fn a_move_takes_two_cycles_and_a_skip_skips_one_instruction() {
    let mem: Vec<u16> = alloc::vec![
        0x0180, 0x0f00, // MOVE COLOR00
        0x6401, 0xff01, // SKIP if VP >= 100
        0x0182, 0x00f0, // MOVE COLOR01 (skipped)
        0x0184, 0x000f, // MOVE COLOR02
    ];
    let fetch = |addr: u32| mem[(addr / 2) as usize];
    let mut c = Copper::new();
    let beam = at(120, 0);
    assert_eq!(c.cycle(fetch, &beam, false), None);
    assert_eq!(
        c.cycle(fetch, &beam, false),
        Some(Move {
            offset: 0x180,
            value: 0x0f00
        })
    );
    assert_eq!(c.cycle(fetch, &beam, false), None);
    assert_eq!(c.cycle(fetch, &beam, false), None, "the SKIP, taken");
    assert_eq!(c.cycle(fetch, &beam, false), None);
    assert_eq!(
        c.cycle(fetch, &beam, false),
        Some(Move {
            offset: 0x184,
            value: 0x000f
        })
    );
}

#[test]
fn a_wait_takes_a_third_cycle_to_wake_and_bfd_waits_for_the_blitter() {
    let mem: Vec<u16> = alloc::vec![0x0001, 0x7ffe, 0x0096, 0x8200];
    let fetch = |addr: u32| mem[(addr / 2) as usize];
    let mut c = Copper::new();
    let beam = at(10, 10);
    c.cycle(fetch, &beam, true);
    c.cycle(fetch, &beam, true);
    assert_eq!(c.phase, Phase::Wait);
    assert!(c.waits_for_blitter(), "BFD is clear");
    c.cycle(fetch, &beam, true);
    assert_eq!(
        c.phase,
        Phase::Wait,
        "the beam is there but the blitter is not"
    );
    c.cycle(fetch, &beam, false);
    assert_eq!(c.phase, Phase::Fetch1, "the wake cycle");
    c.cycle(fetch, &beam, false);
    assert!(c.cycle(fetch, &beam, false).is_some());
}

#[test]
fn looking_ahead_for_a_wait_matches_stepping_the_beam() {
    let cases = [
        (0x9601u16, 0xff00u16),
        (0x2c07, 0xfffe),
        (0x00e3, 0x80fe),
        (0x0f01, 0x8f00),
        (0xffdf, 0xfffe),
        (0x2c41, 0x80fe),
    ];
    for std in [Standard::Pal, Standard::Ntsc] {
        for (ir1, ir2) in cases {
            for start in [at(0, 0), at(20, 100), at(150, 225), at(0x2c, 0x06)] {
                let expect = {
                    let mut b = start;
                    let mut n = 0u64;
                    loop {
                        let crossing = b.advance(std, false);
                        n += 1;
                        if crossing == super::super::beam::Crossing::Field {
                            break None;
                        }
                        if b.hpos & 1 == 0 && beam_reached(ir1, ir2, b.vpos, b.hpos) {
                            break Some(n);
                        }
                    }
                };
                assert_eq!(
                    ticks_until_reached(ir1, ir2, &start, std),
                    expect,
                    "{std:?} {ir1:04x},{ir2:04x} from {start:?}"
                );
            }
        }
    }
}
