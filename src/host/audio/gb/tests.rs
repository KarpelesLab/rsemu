use super::*;

#[test]
fn a_dmgs_rate_is_exactly_32768_hertz() {
    // 4 194 304 / 128. The one console in the tree whose sample rate is an
    // integer, and the reason is that its crystal is a power of two.
    assert_eq!(SAMPLE_RATE, 32_768);
    assert_eq!(SAMPLE_DIVISOR, 128);
    let audio = GbAudio::new(Arc::new(GbApu::new()));
    let info = audio.info();
    assert_eq!((info.rate_num, info.rate_den), (32_768, 1));
    assert_eq!(info.channels, 2, "NR51 pans, so the seam is stereo");
    assert!(
        info.output_stage.is_empty(),
        "the DMG's analogue stage is not modelled, and this says so"
    );
}

#[test]
fn a_board_with_another_crystal_gets_another_rate_in_lowest_terms() {
    let audio = GbAudio::with_rate(Arc::new(GbApu::new()), 8_388_608, 128);
    let info = audio.info();
    assert_eq!((info.rate_num, info.rate_den), (65_536, 1));
}

#[test]
fn draining_a_silent_chip_appends_nothing() {
    let audio = GbAudio::new(Arc::new(GbApu::new()));
    let mut out = Vec::new();
    assert_eq!(audio.drain(&mut out), 0);
    assert!(out.is_empty());
    assert_eq!(audio.dropped(), 0, "the chip has no counter to report");
}
