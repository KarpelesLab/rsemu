use super::*;
use crate::core::props::{Link, Props, Value};
use crate::core::space::{RamStore, Region, RegionRef};
use crate::core::value::Endian;
use crate::dev::mac::sound::Sound;
use crate::dev::mac::video::DOTS_PER_LINE;

fn circuit() -> Sound {
    let sound = Sound::new(&Props::new().with("ram", Value::Link(Link::new("dram").unwrap())))
        .expect("`ram` is enough");
    let store = Arc::new(RamStore::new(0x10_0000));
    let ram: RegionRef = Arc::new(Region::ram("dram", store).with_endian(Endian::Big));
    sound.attach(&ram, 24).expect("it maps");
    sound
}

#[test]
fn the_rate_is_the_line_rate_and_it_is_not_a_whole_hertz() {
    let audio = MacAudio::new(circuit().speaker());
    let info = audio.info();
    assert_eq!((info.rate_num, info.rate_den), LINE_RATE);
    assert_eq!(info.rate_hz(), 22_255, "22 254.5454… rounded");
    assert_eq!(info.channels, 1, "one modulator, one speaker");
    assert!(
        info.output_stage.is_empty(),
        "the board's filter is not modelled, and this says so"
    );
    // And that rational really is the dot clock over a scan line.
    assert_eq!(DOT_CLOCK * LINE_RATE.1, LINE_RATE.0 * DOTS_PER_LINE);
}

#[test]
fn the_clock_forest_can_hand_over_an_unreduced_rational() {
    // What `resolve_rate` would produce for `clk / 704` before reduction.
    let audio = MacAudio::with_rate(circuit().speaker(), DOT_CLOCK, DOTS_PER_LINE);
    assert_eq!(audio.info().rate_num, LINE_RATE.0);
    assert_eq!(audio.info().rate_den, LINE_RATE.1);
}

#[test]
fn draining_a_circuit_nobody_switched_on_appends_nothing() {
    let audio = MacAudio::new(circuit().speaker());
    let mut out = Vec::new();
    assert_eq!(audio.drain(&mut out), 0);
    assert!(out.is_empty());
    assert_eq!(audio.dropped(), 0);
}

#[test]
fn a_recorded_circuit_hands_over_the_buffer_it_read() {
    let sound = circuit();
    sound.set_recording(true);
    sound.set_sndenb(false);
    sound.set_volume(7);
    let audio = MacAudio::new(sound.speaker());
    sound.advance_to(3);
    let mut out = Vec::new();
    assert_eq!(audio.drain(&mut out), 3);
    // A megabyte of fresh RAM is zero, which is the narrowest pulse.
    assert_eq!(out, [i16::MIN; 3]);
}
