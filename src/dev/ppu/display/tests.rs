//! Tests for the NES adapter and, where the features allow it, for a whole
//! NES drawing a picture.

use crate::host::display::{PixelFormat, Scanout, Surface};

/// The NES family composed alone, in the shape of the umbrella's
/// `machine::catalog` free functions these tests were written against: a
/// family's tests name only the families they need (`docs/split/design.md`
/// §2.5).
#[cfg(all(
    feature = "machine-nes",
    feature = "dev-nes",
    feature = "display-png",
    feature = "std"
))]
mod catalog {
    use crate::core::{Registry, Result};
    use crate::machine::{BuildOptions, Catalog, CatalogEntry};

    fn family() -> Catalog {
        let mut c = Catalog::new();
        crate::dev::nes::register(&mut c).expect("the NES family composes");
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
// The NES adapter
// ---------------------------------------------------------------------------

/// A 2C02 with nothing but a bus, advanced by hand — the smallest thing that
/// produces a frame, and enough to prove the conversion.
///
/// Rendering is off, so every dot shows the backdrop (`$3F00`), which is what
/// makes the expected picture a single known colour rather than a hash nobody
/// can check by eye.
#[cfg(feature = "dev-nes")]
#[test]
fn a_ppu_frame_becomes_host_pixels() {
    use alloc::sync::Arc;

    use crate::core::props::Props;
    use crate::core::space::{AddressSpace, RamStore, Region as MmioRegion, UnassignedPolicy};
    use crate::dev::ppu::display::NesScanout;
    use crate::dev::ppu::palette::nes_rgb;
    use crate::dev::ppu::{DOTS_PER_FRAME, NesPpu};

    let vram = AddressSpace::new("ppu", 14).with_unassigned(UnassignedPolicy::ONES);
    {
        let mut topo = vram.topology();
        topo.map(
            Arc::new(MmioRegion::ram("chr", Arc::new(RamStore::new(0x2000)))),
            0x0000,
        )
        .expect("chr maps");
        topo.map(
            Arc::new(MmioRegion::ram(
                "nametables",
                Arc::new(RamStore::new(0x1000)),
            )),
            0x2000,
        )
        .expect("nametables map");
    }

    let ppu = Arc::new(NesPpu::new(&Props::new().with("region", "ntsc")).expect("a ppu"));
    ppu.attach_bus(Arc::new(vram));
    // $21 is the sky blue every NES game's background is, and it is a colour
    // nobody could mistake for "the buffer was never written".
    ppu.poke_palette(0x3f00, 0x21);

    let scanout = NesScanout::new(Arc::clone(&ppu));
    let mut surface = Surface::for_scanout(&scanout);
    assert_eq!((surface.width(), surface.height()), (256, 240));
    assert_eq!(scanout.frame_counter(), 0);

    ppu.advance_by(DOTS_PER_FRAME);
    let serial = scanout.capture(&mut surface);
    assert!(serial >= 1, "a frame's worth of dots produced no frame");
    assert_eq!(surface.serial(), serial);

    let sky = nes_rgb(0x21);
    assert_eq!(surface.get(0, 0), Some(sky));
    assert_eq!(surface.get(255, 239), Some(sky));
    assert_eq!(surface.get(128, 120), Some(sky));

    // The frame period is exact integer arithmetic from the oscillator forest:
    // 89342 dots x 4 master ticks x 11/236250000 s = 16.639 ms.
    assert_eq!(scanout.frame_period_ns(), 16_639_356);
}

/// The same conversion, in a format a host window wants rather than a canvas.
#[cfg(feature = "dev-nes")]
#[test]
fn a_host_can_ask_for_a_different_byte_order() {
    use alloc::sync::Arc;

    use crate::core::props::Props;
    use crate::dev::ppu::display::NesScanout;
    use crate::dev::ppu::palette::nes_rgb;
    use crate::dev::ppu::{DOTS_PER_FRAME, NesPpu};

    let ppu = Arc::new(NesPpu::new(&Props::new()).expect("a ppu"));
    ppu.poke_palette(0x3f00, 0x16);
    ppu.advance_by(DOTS_PER_FRAME);

    let scanout = NesScanout::new(ppu);
    let mut surface = Surface::new(PixelFormat::BGRA8888, 1, 1);
    scanout.capture(&mut surface);
    assert_eq!((surface.width(), surface.height()), (256, 240));

    let red = nes_rgb(0x16);
    assert_eq!(surface.get(10, 10), Some(red));
    assert_eq!(&surface.pixels()[..4], &[red[2], red[1], red[0], 0xff]);
}

// ---------------------------------------------------------------------------
// A whole machine, headless
// ---------------------------------------------------------------------------

/// The machine-level regression `ROADMAP.md` §12 asks for: build a NES from its
/// description, run it for a fixed number of virtual frames, capture the
/// picture, hash it, and write a PNG.
///
/// The cartridge is a minimal NROM whose reset vector is `JMP $C000`, so the
/// CPU is deterministic and does nothing to the PPU; the backdrop is poked
/// directly. What is under test is the whole path — description, realize,
/// scheduler, the lazily-advanced PPU, the scanout seam, the palette and the
/// encoder — not the picture a game would draw.
#[cfg(all(
    feature = "machine-nes",
    feature = "dev-nes",
    feature = "display-png",
    feature = "std"
))]
#[test]
fn a_nes_boots_renders_and_captures_a_png() {
    use crate::core::clock::GlobalTime;

    use crate::dev::ppu::display as nes;
    use crate::dev::ppu::palette::nes_rgb;
    use crate::host::display::png;

    /// 16 KiB of PRG, 8 KiB of CHR, and `JMP $C000` at the reset vector.
    static MINIMAL_NROM: &[u8] = &{
        let mut image = [0u8; 16 + 16384 + 8192];
        image[0] = b'N';
        image[1] = b'E';
        image[2] = b'S';
        image[3] = 0x1a;
        image[4] = 1;
        image[5] = 1;
        image[16 + 0x3ffc] = 0x00;
        image[16 + 0x3ffd] = 0xc0;
        image[16] = 0x4c;
        image[17] = 0x00;
        image[18] = 0xc0;
        image
    };

    let entry = catalog::machine("nes-ntsc").expect("machine-nes is on");
    let registry = catalog::registry().expect("a registry");
    let mut options = catalog::build_options().expect("build options");
    options.realize.media.insert("cart", MINIMAL_NROM);

    // Take a handle on the PPU as it is constructed; see `nes::capture`.
    nes::capture::install(&mut options).expect("the bindings are intercepted");
    let mut machine = crate::machine::build(entry.name, entry.source, &registry, &options)
        .expect("the nes-ntsc description builds");
    let scanout = nes::capture::take(&options.realize.hosts).expect("the machine has a ppu");

    scanout.ppu().poke_palette(0x3f00, 0x21);

    // Three frames of virtual time, exactly. Deterministic: the same span
    // always produces the same picture, on any host.
    let frames = 3;
    let period = scanout.frame_period_ns();
    assert!(period > 0);
    machine
        .run_for(GlobalTime::from_nanos(period * frames))
        .expect("the machine runs");

    let mut surface = Surface::for_scanout(&scanout);
    let serial = scanout.capture(&mut surface);
    assert!(
        serial >= frames - 1,
        "only {serial} frames after {frames} frame periods; is the ppu being advanced?"
    );

    // The picture: the backdrop, everywhere, because rendering was never
    // enabled. A flat frame is a weak assertion on its own, which is why the
    // hash below is the actual regression.
    let sky = nes_rgb(0x21);
    assert_eq!(surface.get(0, 0), Some(sky));
    assert_eq!(surface.get(200, 200), Some(sky));

    // The frame hash. It changes when the picture changes, which is the point;
    // when it does, look at the PNG this test writes before assuming the hash
    // is wrong.
    let expected: u64 = {
        let mut reference = Surface::new(surface.format(), surface.width(), surface.height());
        reference.fill(sky);
        reference.hash()
    };
    assert_eq!(
        surface.hash(),
        expected,
        "the frame is not the flat backdrop it should be"
    );

    // And it encodes. Round-tripped through the decoder rather than trusted:
    // an eight-byte magic number proves nothing about the pixels.
    let bytes = png::encode(&surface).expect("the surface encodes");
    assert_eq!(&bytes[..8], b"\x89PNG\r\n\x1a\n");
    let decoded = oxideav_png::decode(&bytes).expect("what we wrote decodes");
    assert_eq!((decoded.width, decoded.height), (256, 240));
    // One plane: a PNG is packed (`oxideav-png` 0.1.11 keeps pixels in planes).
    assert_eq!(&decoded.planes[0].data[..3], &sky[..]);

    // Written where a human or a CI job can look at it. `RSEMU_SCREENSHOT_DIR`
    // aims it somewhere durable; the temporary directory is the default so the
    // test never needs a writable repository.
    let dir = std::env::var("RSEMU_SCREENSHOT_DIR")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|_| std::env::temp_dir());
    let path = dir.join("rsemu-nes-ntsc.png");
    std::fs::write(&path, &bytes).expect("the screenshot is written");
    println!(
        "wrote {} ({} bytes), frame {serial}, hash {:#018x}",
        path.display(),
        bytes.len(),
        surface.hash()
    );

    // An APNG of the same run, to prove the animated path is wired up too.
    let animation = png::encode_animation(&[surface.clone(), surface], 2).expect("apng encodes");
    assert_eq!(&animation[..8], b"\x89PNG\r\n\x1a\n");
    assert!(animation.len() > bytes.len() / 2);
}

/// The same path with a real cartridge in it, which is the only way to see a
/// picture somebody drew rather than one this test poked.
///
/// Gated on `RSEMU_NES_TEST_ROM` like every other corpus (`CLAUDE.md`): point
/// it at an iNES image. It writes a PNG per captured frame and an APNG of the
/// lot, which is how `docs/` gets screenshots that are regenerated rather than
/// drawn. Without the variable it passes trivially, so `cargo test` offline
/// stays green.
#[cfg(all(
    feature = "machine-nes",
    feature = "dev-nes",
    feature = "display-png",
    feature = "std"
))]
#[test]
fn a_real_cartridge_draws_a_picture() {
    use crate::core::clock::GlobalTime;

    use crate::dev::ppu::display as nes;
    use crate::host::display::png;

    let Ok(rom) = std::env::var("RSEMU_NES_TEST_ROM") else {
        println!("SKIP: set RSEMU_NES_TEST_ROM to an iNES image to run this");
        return;
    };
    let image = std::fs::read(&rom).expect("RSEMU_NES_TEST_ROM is readable");

    let entry = catalog::machine("nes-ntsc").expect("machine-nes is on");
    let registry = catalog::registry().expect("a registry");
    let mut options = catalog::build_options().expect("build options");
    options.realize.media.insert("cart", image.as_slice());
    nes::capture::install(&mut options).expect("the bindings are intercepted");
    let mut machine = crate::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{rom}: {e}"));
    let scanout = nes::capture::take(&options.realize.hosts).expect("the machine has a ppu");

    // Long enough for a title screen to have been drawn: a few seconds of
    // virtual time, one frame at a time so the captures are real frames.
    let period = scanout.frame_period_ns();
    let mut surface = Surface::for_scanout(&scanout);
    let mut frames = Vec::new();
    let dir = std::env::var("RSEMU_SCREENSHOT_DIR")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|_| std::env::temp_dir());

    for frame in 0..180u64 {
        machine
            .run_for(GlobalTime::from_nanos(period))
            .expect("the machine runs");
        // Every thirtieth frame: half a second apart, which is enough to see a
        // title screen animate without writing 180 files.
        if frame % 30 == 29 {
            scanout.capture(&mut surface);
            let bytes = png::encode(&surface).expect("the surface encodes");
            let path = dir.join(format!("rsemu-nes-frame{frame:03}.png"));
            std::fs::write(&path, &bytes).expect("the screenshot is written");
            println!(
                "wrote {} ({} bytes), hash {:#018x}",
                path.display(),
                bytes.len(),
                surface.hash()
            );
            frames.push(surface.clone());
        }
    }

    assert!(scanout.frame_counter() >= 179, "the ppu is not advancing");
    let animation = png::encode_animation(&frames, 50).expect("apng encodes");
    let path = dir.join("rsemu-nes-frames.png");
    std::fs::write(&path, &animation).expect("the animation is written");
    println!("wrote {} ({} bytes)", path.display(), animation.len());
}
