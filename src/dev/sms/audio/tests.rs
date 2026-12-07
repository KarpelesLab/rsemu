use super::*;

#[test]
fn the_ntsc_rate_is_the_z80s_own_clock_over_eighty() {
    // 315 000 000 / 88 is the NTSC Z80's exact frequency; the divisor is
    // sixteen input ticks a tone step, five steps a sample.
    assert_eq!(SAMPLE_DIVISOR, 80);
    assert_eq!(NTSC_SAMPLE_RATE, (315_000_000 / 80, 88));
    let audio = SmsAudio::new(Arc::new(SmsPsg::new()));
    let info = audio.info();
    assert_eq!((info.rate_num, info.rate_den), NTSC_SAMPLE_RATE);
    assert_eq!(info.channels, 1, "an SN76489 has one output pin");
    assert!(info.output_stage.is_empty());
}

#[test]
fn a_pal_console_is_a_different_rational() {
    // 3 546 895 / 80 = 709 379 / 16, and it comes out reduced.
    let audio = SmsAudio::with_rate(Arc::new(SmsPsg::new()), 3_546_895, 80);
    let info = audio.info();
    assert_eq!((info.rate_num, info.rate_den), (709_379, 16));
}

#[test]
fn draining_a_silent_chip_appends_nothing() {
    let audio = SmsAudio::new(Arc::new(SmsPsg::new()));
    let mut out = Vec::new();
    assert_eq!(audio.drain(&mut out), 0);
    assert!(out.is_empty());
    assert_eq!(audio.dropped(), 0, "the chip has no counter to report");
}
