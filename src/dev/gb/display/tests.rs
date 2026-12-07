//! Tests for the Game Boy adapter and, where the features allow it, for a
//! whole Game Boy drawing a picture.

use crate::host::display::{PixelFormat, Scanout, Surface};

/// The Game Boy family composed alone, in the shape of the umbrella's
/// `machine::catalog` free functions these tests were written against: a
/// family's tests name only the families they need (`docs/split/design.md`
/// §2.5).
#[cfg(all(feature = "machine-gameboy", feature = "std"))]
mod catalog {
    use crate::core::{Registry, Result};
    use crate::machine::{BuildOptions, Catalog, CatalogEntry};

    fn family() -> Catalog {
        let mut c = Catalog::new();
        crate::dev::gb::register(&mut c).expect("the Game Boy family composes");
        c
    }

    pub(super) fn machine(name: &str) -> Option<&'static CatalogEntry> {
        family().machine(name)
    }

    pub(super) fn build_options() -> Result<BuildOptions> {
        Ok(family().build_options())
    }

    pub(super) fn registry() -> Result<Registry> {
        Ok(family().registry().clone())
    }
}

// ---------------------------------------------------------------------------
// The Game Boy adapter
// ---------------------------------------------------------------------------

/// The four levels the panel drives, evenly spaced, lightest first.
#[cfg(feature = "dev-gb")]
#[test]
fn the_four_shades_are_grey_and_evenly_spaced() {
    use crate::dev::gb::display::gb_rgb;

    assert_eq!(gb_rgb(0), [0xff, 0xff, 0xff]);
    assert_eq!(gb_rgb(1), [0xaa, 0xaa, 0xaa]);
    assert_eq!(gb_rgb(2), [0x55, 0x55, 0x55]);
    assert_eq!(gb_rgb(3), [0x00, 0x00, 0x00]);
    // The framebuffer cannot hold anything else, but a host must not be able to
    // panic this adapter by handing it one.
    assert_eq!(gb_rgb(0xff), [0x00, 0x00, 0x00]);
}

/// A DMG's LCD controller with nothing but its own video RAM, advanced by hand
/// — the smallest thing that produces a frame, and enough to prove the
/// conversion.
///
/// The tile is drawn so that all four shades appear in every eight rows, which
/// is what makes the assertion "this is the picture" rather than "the buffer
/// was written at all".
#[cfg(feature = "dev-gb")]
#[test]
fn a_game_boy_frame_becomes_host_pixels() {
    use alloc::sync::Arc;

    use crate::dev::gb::display::{GbScanout, gb_rgb};
    use crate::dev::gb::ppu::{DOTS_PER_FRAME, GbPpu, lcdc};

    let ppu = Arc::new(GbPpu::new());

    // Tile 0 at $8000: eight rows, each a solid run of one colour index. Low
    // plane is the first byte of a row and high plane the second (Pan Docs,
    // "VRAM Tile Data"), so `(0,0)`, `(ff,00)`, `(00,ff)`, `(ff,ff)` are colour
    // indices 0, 1, 2, 3.
    const ROWS: [(u8, u8); 4] = [(0x00, 0x00), (0xff, 0x00), (0x00, 0xff), (0xff, 0xff)];
    for row in 0..8u64 {
        let (low, high) = ROWS[(row % 4) as usize];
        ppu.poke_vram(row * 2, low);
        ppu.poke_vram(row * 2 + 1, high);
    }
    // The whole map is tile 0; $9800 is offset $1800 within video RAM.
    for cell in 0..0x400u64 {
        ppu.poke_vram(0x1800 + cell, 0);
    }
    // BGP $E4: index n becomes shade n, which is the identity every test ROM
    // uses so that a palette bug cannot hide behind it.
    ppu.write_register(7, 0xe4);
    ppu.write_register(0, lcdc::LCD_ENABLE | lcdc::BG_ENABLE | lcdc::TILE_DATA);

    let scanout = GbScanout::new(Arc::clone(&ppu));
    let mut surface = Surface::for_scanout(&scanout);
    assert_eq!((surface.width(), surface.height()), (160, 144));
    assert_eq!(scanout.frame_counter(), 0);

    // Two frames: the first is cut short by the four dots the controller skips
    // when the LCD comes on mid-line, so the second is the whole picture.
    ppu.advance_by(DOTS_PER_FRAME * 2);
    let serial = scanout.capture(&mut surface);
    assert!(serial >= 1, "two frames' worth of dots produced no frame");
    assert_eq!(surface.serial(), serial);

    for (y, shade) in [(0, 0u8), (1, 1), (2, 2), (3, 3), (4, 0)] {
        assert_eq!(
            surface.get(80, y),
            Some(gb_rgb(shade)),
            "line {y} is not shade {shade}"
        );
    }

    // 70224 dots at 4.194304 MHz, exactly.
    assert_eq!(scanout.frame_period_ns(), 16_742_706);
}

/// The same conversion in a format a host window wants rather than a canvas —
/// the property the wasm module leans on, since it pins `RGBA8888` whatever
/// `info` prefers and expects every adapter to convert on capture.
#[cfg(feature = "dev-gb")]
#[test]
fn a_game_boy_converts_to_whatever_the_host_asked_for() {
    use alloc::sync::Arc;

    use crate::dev::gb::display::GbScanout;
    use crate::dev::gb::ppu::{DOTS_PER_FRAME, GbPpu, lcdc};

    let ppu = Arc::new(GbPpu::new());
    // Every pixel colour index 3, which BGP $E4 leaves as shade 3: black, and
    // the one shade a never-written buffer could not be mistaken for.
    for row in 0..8u64 {
        ppu.poke_vram(row * 2, 0xff);
        ppu.poke_vram(row * 2 + 1, 0xff);
    }
    ppu.write_register(7, 0xe4);
    ppu.write_register(0, lcdc::LCD_ENABLE | lcdc::BG_ENABLE | lcdc::TILE_DATA);
    ppu.advance_by(DOTS_PER_FRAME * 2);

    let scanout = GbScanout::new(ppu);
    // A one-pixel surface in the wrong format: `capture` reshapes it, so a host
    // never has to know the geometry in advance.
    let mut surface = Surface::new(PixelFormat::BGRA8888, 1, 1);
    scanout.capture(&mut surface);
    assert_eq!((surface.width(), surface.height()), (160, 144));
    assert_eq!(surface.get(10, 10), Some([0, 0, 0]));
    assert_eq!(&surface.pixels()[..4], &[0, 0, 0, 0xff]);

    let mut rgb = Surface::new(PixelFormat::RGB888, 1, 1);
    scanout.capture(&mut rgb);
    assert_eq!(rgb.len(), 160 * 144 * 3);
    assert_eq!(rgb.get(10, 10), Some([0, 0, 0]));
}

/// A whole Game Boy, described by `machines/gameboy.machine`, drawing a picture
/// a host can capture — the path `rsemu run gameboy --screenshot` takes and the
/// one the browser takes, end to end.
///
/// The cartridge is generated here, never vendored (`CLAUDE.md`): a two-bank
/// ROM whose program fills tile data and the tile map, turns the LCD on and
/// then scrolls, so the picture is busy and no two frames are identical.
#[cfg(all(feature = "machine-gameboy", feature = "std"))]
#[test]
fn a_game_boy_boots_from_its_description_and_draws() {
    use alloc::collections::BTreeSet;

    use crate::core::clock::GlobalTime;
    use crate::dev::gb::display as gb;

    /// `LD HL,$8000` … fill 256 bytes of tile data, fill the map, set BGP,
    /// LCDC on, then scroll `SCY` forever. Hand-assembled from Pan Docs'
    /// register map and the SM83 opcode table.
    const PROGRAM: &[u8] = &[
        0x21, 0x00, 0x80, // LD   HL,$8000
        0x0e, 0x00, //       LD   C,$00
        0x3e, 0x00, //       LD   A,$00
        0x77, //             LD   (HL),A
        0x3c, //             INC  A
        0x23, //             INC  HL
        0x0d, //             DEC  C
        0x20, 0xfa, //       JR   NZ,-6
        0x21, 0x00, 0x98, // LD   HL,$9800
        0x0e, 0x00, //       LD   C,$00
        0x3e, 0x00, //       LD   A,$00
        0x77, //             LD   (HL),A
        0x3c, //             INC  A
        0x23, //             INC  HL
        0x0d, //             DEC  C
        0x20, 0xfa, //       JR   NZ,-6
        0x3e, 0xe4, //       LD   A,$e4
        0xe0, 0x47, //       LDH  ($47),A     BGP
        0x3e, 0x91, //       LD   A,$91
        0xe0, 0x40, //       LDH  ($40),A     LCDC
        0xf0, 0x42, //       LDH  A,($42)     SCY
        0x3c, //             INC  A
        0xe0, 0x42, //       LDH  ($42),A
        0x18, 0xf9, //       JR   -7
    ];

    let image = crate::dev::gb::cart::synthetic_image(2, 0x00, 0x00, PROGRAM);
    let entry = catalog::machine("gameboy").expect("machine-gameboy is on");
    let registry = catalog::registry().expect("a registry");
    let mut options = catalog::build_options().expect("build options");
    options.realize.media.insert("cart", image.as_slice());
    assert!(
        gb::capture::take(&options.realize.hosts).is_none(),
        "nothing has been built yet"
    );
    gb::capture::install(&mut options).expect("the bindings are intercepted");
    let mut machine = crate::machine::build(entry.name, entry.source, &registry, &options)
        .expect("the gameboy description builds");
    let scanout = gb::capture::take(&options.realize.hosts).expect("the machine has an LCD");

    let period = scanout.frame_period_ns();
    assert_eq!(period, 16_742_706);
    // Twenty frames: past the two 256-byte fills and well into the scroll.
    machine
        .run_for(GlobalTime::from_nanos(period * 20))
        .expect("the machine runs");

    let mut surface = Surface::for_scanout(&scanout);
    let serial = scanout.capture(&mut surface);
    assert!(serial >= 19, "only {serial} frames after 20 frame periods");

    let shades: BTreeSet<[u8; 4]> = surface
        .pixels()
        .as_chunks::<4>()
        .0
        .iter()
        .copied()
        .collect();
    assert_eq!(
        shades.len(),
        4,
        "a DMG has four shades and this ROM draws all of them; got {}",
        shades.len()
    );
    assert!(
        surface
            .pixels()
            .as_chunks::<4>()
            .0
            .iter()
            .all(|p| p[3] == 0xff),
        "an ImageData built over this would be transparent"
    );

    // And it keeps drawing something new: the program scrolls every frame.
    let before = surface.hash();
    machine
        .run_for(GlobalTime::from_nanos(period))
        .expect("the machine runs");
    scanout.capture(&mut surface);
    assert_ne!(before, surface.hash(), "the picture stopped changing");

    // **Looking must not change what is looked at.** The same argument
    // `host::audio` makes for sound: a capture reads the device's framebuffer
    // and its frame counter and touches nothing else, so a run that was watched
    // has to land exactly where an unwatched one does. If this ever fails, the
    // adapter is advancing the controller rather than observing it.
    //
    // The unwatched run is driven with the *same two calls* rather than one of
    // 21 frames, and that is not laziness: `GlobalTime::from_nanos` rounds down
    // to 2⁻⁶⁴ seconds, so `from_nanos(20p) + from_nanos(p)` is a few units short
    // of `from_nanos(21p)` and the two runs would have different deadlines.
    // `tests/run_for_additive.rs` measures additivity and says so at length;
    // what is under test here is the capture, so everything else is held equal.
    let watched = machine.state_hash().expect("a state hash");
    let mut options = catalog::build_options().expect("build options");
    options.realize.media.insert("cart", image.as_slice());
    let mut blind = crate::machine::build(entry.name, entry.source, &registry, &options)
        .expect("the gameboy description builds");
    blind
        .run_for(GlobalTime::from_nanos(period * 20))
        .expect("the machine runs");
    blind
        .run_for(GlobalTime::from_nanos(period))
        .expect("the machine runs");
    assert_eq!(
        watched,
        blind.state_hash().expect("a state hash"),
        "capturing the picture moved the machine"
    );
}
