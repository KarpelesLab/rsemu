use super::*;
use crate::dev::snes::apu::NullDsp;
use alloc::boxed::Box;

#[test]
fn the_nominal_rate_is_32_khz_stereo() {
    let audio = SnesAudio::new(Arc::new(SnesApu::new(Box::new(NullDsp::default()))));
    let info = audio.info();
    assert_eq!((info.rate_num, info.rate_den), (32_000, 1));
    assert_eq!(info.channels, 2);
    assert!(info.output_stage.is_empty());
    // 1.024 MHz / 32, reduced.
    let a = SnesAudio::with_rate(Arc::clone(audio.apu()), 1_024_000, 32);
    assert_eq!((a.info().rate_num, a.info().rate_den), (32_000, 1));
}

#[test]
fn draining_interleaves_left_and_right() {
    let apu = Arc::new(SnesApu::new(Box::new(
        crate::dev::snes::dsp::SDspChip::new(),
    )));
    apu.set_recording(true);
    apu.run_budget(32 * 10);
    let audio = SnesAudio::new(Arc::clone(&apu));
    let mut out = Vec::new();
    let n = audio.drain(&mut out);
    assert!(n >= 9);
    assert_eq!(out.len() as u64, n * 2);
}
