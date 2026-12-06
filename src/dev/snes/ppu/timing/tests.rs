use super::*;

#[test]
fn a_frame_places_every_line_where_summing_the_lines_does() {
    for region in [Region::Ntsc, Region::Pal] {
        for interlace in [false, true] {
            for field in [false, true] {
                let frame = Frame {
                    region,
                    start: 1_000_000,
                    field,
                    interlace,
                    lines: region.lines_per_frame(interlace, field),
                };
                let mut sum = 0u64;
                for v in 0..frame.lines {
                    assert_eq!(frame.line_start(v), sum, "{frame:?} line {v}");
                    let len = u64::from(region.line_length(v, field, interlace));
                    // Both ends of the line, and the tick before it.
                    assert_eq!(frame.line_at(frame.start + sum), Some(v));
                    assert_eq!(frame.line_at(frame.start + sum + len - 1), Some(v));
                    assert_eq!(frame.tick_of(v, 0), Some(frame.start + sum));
                    sum += len;
                }
                assert_eq!(frame.length(), sum);
                assert_eq!(frame.line_at(frame.start - 1), None);
                assert_eq!(frame.line_at(frame.end()), None);
                assert_eq!(frame.tick_of(frame.lines, 0), None);
                let next = frame.next(interlace);
                assert_eq!(next.start, frame.end());
                assert_eq!(next.prev(interlace), Some(frame));
            }
        }
    }
}

#[test]
fn an_ordinary_line_is_1364_clocks_of_340_dots() {
    assert_eq!(dot_start(DOTS_PER_LINE, true), MASTER_PER_LINE);
    assert_eq!(dot_start(323, true) - dot_start(322, true), 4);
    assert_eq!(dot_start(324, true) - dot_start(323, true), 6);
    assert_eq!(dot_start(328, true) - dot_start(327, true), 6);
    assert_eq!(dot_start(DOTS_PER_LINE, false), 1360);
}

#[test]
fn dot_at_inverts_dot_start() {
    for long in [false, true] {
        for dot in 0..=DOTS_PER_LINE {
            let start = dot_start(dot, long);
            assert_eq!(dot_at(start, long), dot, "dot {dot} long {long}");
            if dot > 0 {
                assert_eq!(dot_at(start - 1, long), dot - 1);
            }
        }
    }
}

#[test]
fn the_short_and_long_lines_are_where_the_wiki_puts_them() {
    assert_eq!(Region::Ntsc.line_length(240, true, false), 1360);
    assert_eq!(Region::Ntsc.line_length(240, false, false), 1364);
    assert_eq!(Region::Ntsc.line_length(240, true, true), 1364);
    assert_eq!(Region::Pal.line_length(311, true, true), 1368);
    assert_eq!(Region::Pal.line_length(311, true, false), 1364);
    assert_eq!(Region::Pal.dots_in_line(311, true, true), 341);
    assert_eq!(dot_start(341, true), 1368);
}

#[test]
fn interlace_adds_a_line_on_even_frames() {
    assert_eq!(Region::Ntsc.lines_per_frame(false, false), 262);
    assert_eq!(Region::Ntsc.lines_per_frame(true, false), 263);
    assert_eq!(Region::Ntsc.lines_per_frame(true, true), 262);
    assert_eq!(Region::Pal.lines_per_frame(false, true), 312);
    assert_eq!(Region::Pal.lines_per_frame(true, false), 313);
}
