//! Tests for the NES adapter: a real APU's samples through the seam, and a
//! whole NES whose state hash does not depend on whether anybody listens.

#[allow(unused_imports)]
use crate::host::audio::{
    AudioBuffer, AudioSource, AudioStream, Pole, PoleKind, SampleFormat, Sink, StreamInfo, wav,
};
#[allow(unused_imports)]
use alloc::boxed::Box;

/// The NES family composed alone, in the shape of the umbrella's
/// `machine::catalog` free functions the test was written against: a
/// family's tests name only the families they need (`docs/split/design.md`
/// §2.5).
#[cfg(all(feature = "machine-nes", feature = "dev-nes"))]
mod catalog {
    use crate::core::{Registry, Result};
    use crate::machine::{BuildOptions, Catalog, CatalogEntry};

    fn family() -> Catalog {
        let mut c = Catalog::new();
        crate::dev::nes::register(&mut c).expect("the NES family composes");
        c
    }

    pub(super) fn machines() -> alloc::vec::Vec<&'static CatalogEntry> {
        family().machines().to_vec()
    }

    pub(super) fn build_options() -> Result<BuildOptions> {
        Ok(family().build_options())
    }

    pub(super) fn registry() -> Result<Registry> {
        Ok(family().registry().clone())
    }
}

// ---------------------------------------------------------------------------
// a real APU
// ---------------------------------------------------------------------------

#[cfg(feature = "dev-nes")]
mod nes {
    use super::*;
    use crate::core::props::Props;
    use crate::dev::apu::Apu;
    use crate::dev::apu::audio::NesAudio;
    use alloc::sync::Arc;

    /// An APU with both pulse channels playing a loud square wave.
    fn squealing(region: &str) -> Arc<Apu> {
        let apu = Arc::new(
            Apu::new(
                &Props::new()
                    .with("region", region)
                    .with("sample-buffer", 1u64 << 20),
            )
            .expect("a valid APU"),
        );
        apu.write(0x15, 0x0f); // enable the four waveform channels
        apu.write(0x00, 0x9f); // pulse 1: 50% duty, halt, constant volume 15
        apu.write(0x02, 0x40); // timer low
        apu.write(0x03, 0x08); // length load, timer high
        apu
    }

    #[test]
    fn the_rate_is_the_exact_rational_of_each_console() {
        for (region, num, den) in [
            ("ntsc", 9_843_750u64, 11u64),
            ("pal", 53_203_425, 64),
            ("dendy", 3_546_895, 4),
        ] {
            let source = NesAudio::new(squealing(region));
            let info = source.info();
            assert_eq!((info.rate_num, info.rate_den), (num, den), "{region}");
            assert_eq!(info.channels, 1);
            assert_eq!(info.output_stage.len(), 3, "the console's RC network");
        }
        // And the rounded figures are the ones the wiki quotes.
        assert_eq!(NesAudio::new(squealing("ntsc")).info().rate_hz(), 894_886);
        assert_eq!(NesAudio::new(squealing("pal")).info().rate_hz(), 831_304);
    }

    #[test]
    fn an_apu_that_is_playing_produces_audible_frames() {
        let apu = squealing("ntsc");
        apu.advance(200_000); // a little over a tenth of a second
        let source = NesAudio::new(apu);
        let mut stream = AudioStream::new(Box::new(source), 48_000, SampleFormat::S16);
        let frames = stream.pull();
        assert!(frames > 4_000, "a tenth of a second gave {frames} frames");

        // The DC offset is gone — the console's own coupling capacitors — and
        // what is left actually swings.
        let mut min = i16::MAX;
        let mut max = i16::MIN;
        let mut sum = 0i64;
        for frame in 0..stream.buffer().frames() {
            let value = stream.buffer().sample(frame, 0).expect("a sample");
            min = min.min(value);
            max = max.max(value);
            sum += i64::from(value);
        }
        let mean = sum / stream.buffer().frames() as i64;
        assert!(mean.abs() < 2_000, "the DC offset survived: mean {mean}");
        assert!(
            i32::from(max) - i32::from(min) > 4_000,
            "the signal does not swing: {min}..{max}"
        );
    }

    /// Nothing enabled: the mixer output is a constant, and a constant is
    /// exactly what the console's coupling capacitors reject.
    ///
    /// The first few milliseconds are *not* silent, and should not be: charging
    /// a capacitor from a cold start is a step, and a real console does it too.
    /// What must be true is that it settles, so the tail is asserted rather
    /// than the whole stream.
    #[test]
    fn a_silent_apu_settles_to_silence() {
        let apu = Arc::new(Apu::new(&Props::new()).expect("a valid APU"));
        apu.advance(100_000);
        let mut stream = AudioStream::new(Box::new(NesAudio::new(apu)), 44_100, SampleFormat::S16);
        let frames = stream.pull();
        assert!(frames > 2_000, "{frames} frames");
        for frame in frames / 2..frames {
            let value = stream.buffer().sample(frame, 0).expect("a sample");
            assert_eq!(value, 0, "frame {frame} of {frames} is not silent");
        }
    }

    /// A ring nobody drains overwrites its oldest samples and says so, and the
    /// count is a diagnostic rather than anything a guest could see.
    #[test]
    fn an_undrained_ring_reports_its_losses() {
        let apu =
            Arc::new(Apu::new(&Props::new().with("sample-buffer", 64u64)).expect("a valid APU"));
        apu.advance(10_000);
        let source = NesAudio::new(apu);
        assert!(source.dropped() > 4_000, "{}", source.dropped());
    }
}

/// The property the whole module exists to keep: **a machine sounds the same
/// whether or not anybody is listening, and hashes the same either way.**
///
/// Two identical NES machines are built and run for the same virtual time in
/// the same number of steps. One has its APU drained after every step and the
/// samples converted, filtered, resampled and queued; the other is ignored.
/// Their state hashes must be equal — if the audio path could ever move
/// architectural state, this is where it would show.
#[cfg(all(feature = "machine-nes", feature = "dev-nes"))]
#[test]
fn listening_does_not_change_the_machine() {
    use crate::core::clock::GlobalTime;
    use crate::core::hosts::HostObjects;
    use crate::dev::apu::audio::capture;

    /// `JMP $C000` forever, with a handful of APU writes first so the chip is
    /// actually making a noise while the comparison runs.
    static ROM: &[u8] = &{
        let mut image = [0u8; 16 + 16384 + 8192];
        image[0] = b'N';
        image[1] = b'E';
        image[2] = b'S';
        image[3] = 0x1a;
        image[4] = 1;
        image[5] = 1;
        // reset vector -> $c000
        image[16 + 0x3ffc] = 0x00;
        image[16 + 0x3ffd] = 0xc0;
        // lda #$0f / sta $4015 / lda #$9f / sta $4000 / lda #$08 / sta $4003
        // / jmp $c00c
        let program: [u8; 15] = [
            0xa9, 0x0f, 0x8d, 0x15, 0x40, 0xa9, 0x9f, 0x8d, 0x00, 0x40, 0xa9, 0x08, 0x8d, 0x03,
            0x40,
        ];
        let mut i = 0;
        while i < program.len() {
            image[16 + i] = program[i];
            i += 1;
        }
        image[16 + 15] = 0x4c; // jmp
        image[16 + 16] = 0x0f;
        image[16 + 17] = 0xc0;
        image
    };

    /// A NES with an interception installed, and the host objects it captured
    /// into — one table per build, so the two machines below cannot see each
    /// other's APU.
    fn build(capacity: u64) -> (crate::machine::Machine, alloc::sync::Arc<HostObjects>) {
        let registry = catalog::registry().expect("a registry");
        let mut options = catalog::build_options().expect("build options");
        options.realize.media.insert("cart", ROM);
        capture::install(&mut options, capacity).expect("the interception");
        let entries = catalog::machines();
        let entry = entries
            .iter()
            .find(|e| e.name == "nes-ntsc")
            .expect("machine-nes is on");
        let machine = crate::machine::build(entry.name, entry.source, &registry, &options)
            .expect("a machine");
        (machine, options.realize.hosts)
    }

    // The step is one NTSC video frame, which is the cadence every front end
    // in this tree runs at. *The two machines are stepped identically* — that
    // is the point: audio must not change how the machine is driven, only what
    // is read out of it afterwards.
    let step = GlobalTime::from_nanos(16_639_356);
    const STEPS: u32 = 30;

    let (mut listened, listened_hosts) = build(1 << 20);
    let source = capture::take(&listened_hosts).expect("the machine has an APU");
    let mut stream = AudioStream::new(Box::new(source), 48_000, SampleFormat::S16);
    for _ in 0..STEPS {
        listened.run_for(step).expect("a frame");
        stream.pull();
    }

    // Built with the same interception and then simply not listened to: its
    // APU is captured into its own table, which nobody reads.
    let (mut ignored, _ignored_hosts) = build(1 << 20);
    for _ in 0..STEPS {
        ignored.run_for(step).expect("a frame");
    }

    assert!(
        stream.produced() > 20_000,
        "half a second gave {} frames",
        stream.produced()
    );
    assert_eq!(
        listened.state_hash().expect("a hash"),
        ignored.state_hash().expect("a hash"),
        "the state hash depends on whether audio was drained"
    );
    assert_eq!(listened.now().as_nanos(), ignored.now().as_nanos());
}
