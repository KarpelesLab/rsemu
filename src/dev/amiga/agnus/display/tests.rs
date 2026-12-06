use super::*;

#[test]
fn the_manuals_normal_fetch_windows() {
    let mut st = State::new();
    st.ddfstrt = 0x38;
    st.ddfstop = 0xd0;
    assert_eq!(
        st.fetch_window(),
        Some((0x38, 20)),
        "low resolution: 20 words"
    );
    st.bplcon0 = HIRES;
    st.ddfstrt = 0x3c;
    st.ddfstop = 0xd4;
    assert_eq!(st.fetch_window(), Some((0x3c, 40)), "high resolution: 40");
    st.bplcon0 = 0;
    st.ddfstrt = 0x00;
    st.ddfstop = 0xff;
    assert_eq!(
        st.fetch_window(),
        Some((0x18, 25)),
        "clamped to $18-$D8: \"a maximum of 25 words fetched in low resolution\""
    );
    st.bplcon0 = HIRES;
    assert_eq!(
        st.fetch_window(),
        Some((0x18, 50)),
        "50 in high, where table 3-14 says 49: the firmware evidence wins"
    );
}

#[test]
fn a_high_resolution_fetch_counts_eight_count_blocks_as_the_firmware_expects() {
    let mut st = State::new();
    st.bplcon0 = HIRES;
    // Kickstart 2.04's Workbench screen: modulo -4 on an 80-byte row.
    st.ddfstrt = 0x38;
    st.ddfstop = 0xd8;
    assert_eq!(st.fetch_window(), Some((0x38, 42)));
    // AROS's interlaced screen: modulo 80 on an 80-byte row.
    st.ddfstrt = 0x3c;
    st.ddfstop = 0xd0;
    assert_eq!(st.fetch_window(), Some((0x3c, 40)));
}

#[test]
fn the_vertical_window_takes_vstops_ninth_bit_from_its_eighth() {
    let mut st = State::new();
    st.diwstrt = 0x2c81;
    st.diwstop = 0x2cc1; // PAL: $12C
    assert!(!st.in_vertical_window(0x2b));
    assert!(st.in_vertical_window(0x2c));
    assert!(st.in_vertical_window(0x12b));
    assert!(!st.in_vertical_window(0x12c));
    st.diwstop = 0xf4c1; // NTSC: $F4
    assert!(st.in_vertical_window(0xf3));
    assert!(!st.in_vertical_window(0xf4));
}

#[test]
fn bpu_counts_planes_and_stops_at_six() {
    let mut st = State::new();
    for (bpu, planes) in [(0, 0), (1, 1), (5, 5), (6, 6), (7, 6)] {
        st.bplcon0 = bpu << 12;
        assert_eq!(st.planes(), planes);
    }
}
