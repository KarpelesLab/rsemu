use super::*;
#[allow(unused_imports)]
use alloc::boxed::Box;

/// The SM83 and the Game Boy family composed alone (the board below names
/// the core and the sound chip, and no `machine-*` brings the core), in the
/// shape of the umbrella's `machine::catalog` free functions the test was
/// written against (`docs/split/design.md` §2.5).
#[cfg(all(feature = "cpu-sm83", feature = "dev-gb"))]
mod catalog {
    use crate::core::{Registry, Result};
    use crate::machine::{Bindings, Catalog, ClassTable};

    fn family() -> Catalog {
        let mut c = Catalog::new();
        crate::cpu::sm83::register(&mut c).expect("the SM83 family composes");
        crate::dev::gb::register(&mut c).expect("the Game Boy family composes");
        c
    }

    pub(super) fn classes() -> ClassTable {
        family().classes().clone()
    }

    pub(super) fn bindings() -> Result<Bindings> {
        Ok(family().bindings().clone())
    }

    pub(super) fn registry() -> Result<Registry> {
        Ok(family().registry().clone())
    }
}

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

/// The same property for a Game Boy, and a **stronger** version of it.
///
/// The NES comparison (`dev::apu::audio`'s tests) installs the interception on both machines and
/// differs only in whether anybody drains. This one differs in whether the
/// interception is installed at all — which is the thing worth checking here,
/// because `gb::capture::install` does something the NES's does not: it turns
/// the chip's `record` flag on, and `machines/gameboy.machine` defaults it off.
/// If that flag could reach architectural state, the two hashes would part.
#[cfg(all(feature = "cpu-sm83", feature = "dev-gb"))]
#[test]
fn recording_a_game_boy_does_not_change_it() {
    use crate::core::clock::GlobalTime;
    use crate::dev::gb::audio::capture;
    use crate::machine::BuildOptions;

    /// An SM83, a ROM, work RAM and the sound chip. No timer, so the frame
    /// sequencer never steps and the envelope holds — which is fine and in fact
    /// convenient: the tone generator runs off the crystal either way, so the
    /// chip makes a steady noise for as long as the comparison lasts.
    const BOARD: &str = r#"
    machine "gb-apu" {
      osc master = 4194304 Hz
      space mem { width = 16, unassigned = read-as-ones }
      object cpu "cpu.sm83" { clock = master / 4, space = mem, post-boot = true }
      object boot "rom" { size = 32K, image = "firmware" }
      object wram "ram" { size = 8K }
      object apu "gb.apu" { clock = master }
      map mem 0x0000 size 0x8000 = boot
      map mem 0xc000 size 0x2000 = wram
      map mem 0xff10 size 0x0030 = apu
    }
    "#;

    /// Switch the chip on, open both sides at full volume, and trigger channel
    /// one on a mid-range note.
    ///
    /// ```text
    ///   3e 80  e0 26   ld a,$80 ; ldh ($26),a   NR52: sound on
    ///   3e ff  e0 25   ld a,$ff ; ldh ($25),a   NR51: every channel, both sides
    ///   3e 77  e0 24   ld a,$77 ; ldh ($24),a   NR50: full volume, both sides
    ///   3e 80  e0 11   ld a,$80 ; ldh ($11),a   NR11: 50% duty
    ///   3e f0  e0 12   ld a,$f0 ; ldh ($12),a   NR12: initial volume 15
    ///   3e 00  e0 13   ld a,$00 ; ldh ($13),a   NR13: frequency low
    ///   3e 87  e0 14   ld a,$87 ; ldh ($14),a   NR14: trigger, frequency high
    ///   18 fe          jr $                     and let it ring
    /// ```
    ///
    /// Register names and bit layouts: Pan Docs, "Audio Registers".
    const PROGRAM: [u8; 30] = [
        0x3e, 0x80, 0xe0, 0x26, 0x3e, 0xff, 0xe0, 0x25, 0x3e, 0x77, 0xe0, 0x24, 0x3e, 0x80, 0xe0,
        0x11, 0x3e, 0xf0, 0xe0, 0x12, 0x3e, 0x00, 0xe0, 0x13, 0x3e, 0x87, 0xe0, 0x14, 0x18, 0xfe,
    ];

    fn rom() -> Vec<u8> {
        let mut image = alloc::vec![0u8; 0x8000];
        image[0x0100..0x0100 + PROGRAM.len()].copy_from_slice(&PROGRAM);
        image
    }

    /// Build the board, optionally with the audio interception on it.
    fn build(
        listening: bool,
    ) -> (
        crate::machine::Machine,
        alloc::sync::Arc<crate::core::HostObjects>,
    ) {
        let image = rom();
        let mut options = BuildOptions::new()
            .with_classes(catalog::classes())
            .with_bindings(catalog::bindings().expect("this build's bindings"));
        options.realize.media.insert("firmware", image.as_slice());
        if listening {
            capture::install(&mut options).expect("the interception installs");
        }
        let registry = catalog::registry().expect("this build's registry");
        let machine = crate::machine::build("gb-apu.machine", BOARD, &registry, &options)
            .expect("a board with a sound chip on it");
        let hosts = alloc::sync::Arc::clone(&options.realize.hosts);
        (machine, hosts)
    }

    // A DMG frame is 70,224 dots at 4.194304 MHz — the cadence every front end
    // in this tree runs at, and the same one the NES comparison uses in its own
    // units. Both machines are stepped identically; that is the point.
    let step = GlobalTime::from_nanos(16_742_706);
    const STEPS: u32 = 20;

    let (mut listened, hosts) = build(true);
    let source = capture::take(&hosts, &listened).expect("the machine has an APU");
    // The rate came out of the clock forest, not out of a constant.
    assert_eq!(
        (source.info().rate_num, source.info().rate_den),
        (32_768, 1),
        "4194304 / 128, resolved from the machine"
    );
    let mut stream =
        crate::host::audio::AudioStream::new(Box::new(source), 48_000, SampleFormat::S16);
    for _ in 0..STEPS {
        listened.run_for(step).expect("a frame");
        stream.pull();
    }

    let (mut ignored, _) = build(false);
    for _ in 0..STEPS {
        ignored.run_for(step).expect("a frame");
    }

    // Twenty frames is a third of a second, which at 48 kHz is about 16,000
    // output frames. Well under the DMG's 8,192-frame ring per pull, so nothing
    // was dropped on the way.
    assert!(
        stream.produced() > 14_000,
        "a third of a second gave {} frames",
        stream.produced()
    );
    // And it is a noise rather than a silence: a triggered square at full
    // volume leaves the mixer well away from zero.
    let loud = (0..stream.buffer().frames())
        .filter_map(|f| stream.buffer().sample(f, 0))
        .any(|s| s.abs() > 1_000);
    assert!(loud, "the chip was triggered and should be audible");

    assert_eq!(
        listened.state_hash().expect("a hash"),
        ignored.state_hash().expect("a hash"),
        "recording moved architectural state"
    );
    assert_eq!(listened.now().as_nanos(), ignored.now().as_nanos());
}
