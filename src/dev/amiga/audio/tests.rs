use super::*;
use crate::host::chardev::CharPort;
use alloc::string::String;

fn chip() -> Arc<Paula> {
    Arc::new(Paula::with_port(
        String::from("custom"),
        Arc::new(CharPort::new()),
        String::from("serial"),
    ))
}

#[test]
fn a_pal_a500s_rate_is_the_colour_clock_over_the_divisor() {
    let audio = PaulaAudio::new(chip());
    let info = audio.info();
    // 3 546 895 / 32, in lowest terms: the numerator is odd, so there is
    // nothing to reduce and the rate is not a whole number of hertz.
    assert_eq!((info.rate_num, info.rate_den), (3_546_895, 32));
    assert_eq!(info.rate_hz(), 110_840);
    assert_eq!(info.channels, 2, "0 and 3 left, 1 and 2 right");
    assert!(
        info.output_stage.is_empty(),
        "the board's filters are not modelled, and this says so"
    );
}

#[test]
fn the_frame_rate_carries_the_fastest_a_channel_can_be_driven() {
    // Chapter 5: the minimum period is 124 colour clocks, so a channel
    // reaches 28 604 samples a second on a PAL machine.
    assert_eq!(
        (COLOUR_CLOCK_PAL + 62) / 124,
        28_604,
        "rounded: 124 · 28 604 is 3 546 896"
    );
    let info = PaulaAudio::new(chip()).info();
    let frames = info.rate_num / info.rate_den;
    assert!(
        frames > 2 * (COLOUR_CLOCK_PAL / 124),
        "{frames} frames a second does not carry 28 604 samples a second"
    );
}

#[test]
fn an_ntsc_colour_clock_gives_another_rate_in_lowest_terms() {
    // 28 636 360 / 8 / 32 — the NTSC crystal, as the clock forest would
    // hand it over before reduction.
    let audio = PaulaAudio::with_rate(chip(), 28_636_360, 256);
    let info = audio.info();
    assert_eq!((info.rate_num, info.rate_den), (3_579_545, 32));
}

#[test]
fn draining_a_silent_chip_appends_nothing() {
    let audio = PaulaAudio::new(chip());
    let mut out = Vec::new();
    assert_eq!(audio.drain(&mut out), 0);
    assert!(out.is_empty());
    assert_eq!(audio.dropped(), 0);
}

#[test]
fn the_analogue_sum_doubles_into_the_seams_unit() {
    // A side at rest, at full negative and at full positive.
    assert_eq!(scale(0), 0);
    assert_eq!(
        scale(-16_384),
        i16::MIN,
        "two channels at -128 and volume 64"
    );
    assert_eq!(scale(127 * 64 * 2), 32_512);
}
