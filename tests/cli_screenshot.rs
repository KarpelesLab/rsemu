//! `rsemu run --screenshot` writes a PNG for every machine that has a display.
//!
//! The library-level scanout seam is covered device by device — `tests/spi_panel.rs`
//! captures an `lcd.scanout` engine, `tests/pc_at_board.rs` a VGA. What none of
//! those can see is the **binary's own wiring**, which is a separate list: one
//! `install_capture` arm per device family and one `take_scanout` arm to match.
//! A family missing from either list produces a machine that draws perfectly and
//! a `--screenshot` that says "this machine has no display" — which is exactly
//! what `spi-panel` did, because `lcd` was in neither.
//!
//! So this file runs the shipped binary, as a person would, and asserts a file
//! on disk. It is the only test that does.
//!
//! # Why the PNG is parsed rather than merely counted
//!
//! A zero-byte file and a valid one are both "a file exists". The signature and
//! the IHDR are eight and thirteen bytes of RFC-free, unambiguous structure
//! (PNG spec, §5.2 and §11.2.2), so checking the geometry costs nothing and
//! turns "something was written" into "the panel's picture was written".

#![cfg(all(feature = "cli", feature = "display-png"))]

use std::path::PathBuf;
use std::process::Command;

/// A scratch path nobody else in this run will pick.
///
/// The process id plus the caller's own name: `cargo test` runs these on
/// parallel harness threads and two tests writing one path would be a flake
/// that only ever appeared in CI.
#[allow(dead_code)]
fn scratch(name: &str) -> PathBuf {
    std::env::temp_dir().join(format!("rsemu-cli-{}-{name}", std::process::id()))
}

/// The width and height an IHDR declares, from a file that must be a PNG.
///
/// PNG spec §5.2: the eight-byte signature. §11.2.2: the IHDR is the first
/// chunk, and its data begins with two big-endian `u32`s.
#[allow(dead_code)]
fn png_geometry(bytes: &[u8]) -> (u32, u32) {
    assert!(
        bytes.starts_with(&[0x89, b'P', b'N', b'G', 0x0d, 0x0a, 0x1a, 0x0a]),
        "not a PNG: {:?}",
        &bytes[..bytes.len().min(16)]
    );
    assert_eq!(&bytes[12..16], b"IHDR", "the first chunk is the header");
    let width = u32::from_be_bytes([bytes[16], bytes[17], bytes[18], bytes[19]]);
    let height = u32::from_be_bytes([bytes[20], bytes[21], bytes[22], bytes[23]]);
    (width, height)
}

/// Run the shipped binary and hand back its exit status and its stderr.
#[allow(dead_code)]
fn run(args: &[&str]) -> (bool, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_rsemu"))
        .args(args)
        .output()
        .expect("the binary this test was built alongside");
    (
        out.status.success(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// The board the defect was found on.
///
/// `spi-panel` has no console chip, so `rsemu run` takes the headless path and
/// reaches `--screenshot`; its display is `lcd.scanout`, the generic RGB engine,
/// which is the one whose frame rate lives in the clock forest rather than in
/// the device. That is why `take_scanout` had to grow the machine as an
/// argument, and this is what proves it did.
#[cfg(feature = "machine-spi-panel")]
#[test]
fn the_spi_panel_gets_a_screenshot() {
    let firmware = scratch("panel.bin");
    std::fs::write(&firmware, rsemu::dev::lcd::demo::PANEL_DEMO)
        .expect("the scratch directory is writable");
    let png = scratch("panel.png");
    let _ = std::fs::remove_file(&png);

    let (ok, stderr) = run(&[
        "run",
        "spi-panel",
        "--media",
        &format!("firmware={}", firmware.display()),
        "--screenshot",
        png.to_str().expect("a UTF-8 scratch path"),
        // Long enough for the demo to paint 76,800 pixels and enable the
        // engine, with room to spare.
        "--for",
        "200ms",
        "-q",
    ]);
    assert!(ok, "rsemu run spi-panel --screenshot failed: {stderr}");

    let bytes = std::fs::read(&png).expect("--screenshot wrote a file");
    // The panel's geometry, from the machine file: an ST7272A is 320RGB x 240.
    assert_eq!(png_geometry(&bytes), (320, 240));

    // And it is the firmware's picture rather than a blank frame. What a blank
    // one *is* comes from the crate's own encoder rather than from a number
    // written down here, so this keeps meaning what it says if the encoder's
    // filter choices ever change.
    let blank = {
        use rsemu::host::display::{PixelFormat, Surface, png};
        png::encode(&Surface::new(PixelFormat::RGB888, 320, 240)).expect("a blank frame encodes")
    };
    assert_ne!(bytes, blank, "the demo's gradient never reached the file");
    assert!(
        bytes.len() > blank.len(),
        "a gradient carries more than a flat colour: {} vs {} bytes",
        bytes.len(),
        blank.len()
    );

    let _ = std::fs::remove_file(&png);
    let _ = std::fs::remove_file(&firmware);
}

/// A minimal iNES image: one 16 KiB PRG bank, one 8 KiB CHR bank, and a reset
/// vector pointing at a branch to itself.
///
/// iNES header layout from the NESdev wiki, "INES": the magic, the two bank
/// counts, then ten bytes this cartridge leaves at zero — mapper 0, horizontal
/// mirroring, no trainer, which is an NROM board.
#[cfg(feature = "machine-nes")]
fn nrom() -> Vec<u8> {
    let mut rom = vec![0u8; 16 + 0x4000 + 0x2000];
    rom[..4].copy_from_slice(b"NES\x1a");
    rom[4] = 1; // one PRG bank
    rom[5] = 1; // one CHR bank
    // `JMP $8000` at the start of PRG, which is $8000 with this mapping.
    rom[16] = 0x4c;
    rom[17] = 0x00;
    rom[18] = 0x80;
    // The reset vector at $FFFC, which is the last-but-four byte of the bank.
    rom[16 + 0x3ffc] = 0x00;
    rom[16 + 0x3ffd] = 0x80;
    rom
}

/// The machines that already worked still do.
///
/// The `lcd` arm was appended to `take_scanout`'s list rather than inserted, so
/// a board with both a console video chip and a scanout engine still shows the
/// console. Nothing in the tree has both today; this asserts the half that can
/// be asserted — that adding the arm did not displace the ones above it.
#[cfg(feature = "machine-nes")]
#[test]
fn a_console_still_gets_its_screenshot() {
    let cart = scratch("nrom.nes");
    std::fs::write(&cart, nrom()).expect("the scratch directory is writable");
    let png = scratch("nes.png");
    let _ = std::fs::remove_file(&png);

    let (ok, stderr) = run(&[
        "run",
        "nes-ntsc",
        "--media",
        &format!("cart={}", cart.display()),
        "--screenshot",
        png.to_str().expect("a UTF-8 scratch path"),
        "--for",
        "50ms",
        "-q",
    ]);
    assert!(ok, "rsemu run nes-ntsc --screenshot failed: {stderr}");

    let bytes = std::fs::read(&png).expect("--screenshot wrote a file");
    assert_eq!(png_geometry(&bytes), (256, 240), "the 2C02's visible frame");

    let _ = std::fs::remove_file(&png);
    let _ = std::fs::remove_file(&cart);
}

/// A machine with a **console** gets its screenshot too.
///
/// This is the defect the flag was silently losing to: `rsemu run` hands a
/// machine that opened a character port to the console loop, and that loop
/// returned without ever reaching `--screenshot`. So
/// `rsemu run pc-at --screenshot x.png` exited zero having written nothing,
/// while adding `--headless` to the same command line wrote a PNG — the flag
/// meant two different things depending on whether the board happened to have
/// a keyboard controller on it.
///
/// A PC is the machine that shows it: `pc.kbc` opens the port, so this run goes
/// through the console loop, and there is a VGA behind it to photograph.
#[cfg(feature = "machine-pc-at")]
#[test]
fn a_console_does_not_swallow_the_screenshot() {
    let png = scratch("pc-at.png");
    let _ = std::fs::remove_file(&png);

    // No `--headless`: the point is that a terminal was attached and the
    // picture came out anyway. `--for` ends the run, because a console session
    // otherwise waits for a person.
    let (ok, stderr) = run(&[
        "run",
        "pc-at",
        "--screenshot",
        png.to_str().expect("a UTF-8 scratch path"),
        "--for",
        "500ms",
        "-q",
    ]);
    assert!(ok, "rsemu run pc-at --screenshot failed: {stderr}");

    let bytes = std::fs::read(&png).expect("--screenshot wrote a file");
    // 720x400 is the 9-dot text mode a PC powers up in.
    assert_eq!(png_geometry(&bytes), (720, 400));

    let _ = std::fs::remove_file(&png);
}

/// A Macintosh Plus gets its screenshot, which is the second board this file's
/// reason for existing has caught.
///
/// `mac.video` was in neither of the binary's two lists, so every
/// `rsemu run mac-plus --screenshot` since the board landed answered "this
/// machine has no display" — and so did `--vnc`, which serves the same scanout,
/// although `machines/mac-plus.machine` advertised it. The library-level test
/// could not see it: `tests/mac_plus.rs` installs the capture table itself.
///
/// No Apple ROM is needed or used. The image here is rsemu's own ten bytes —
/// a stack pointer, a program counter and `BRA .` — padded out to the 128 KiB
/// the socket takes, which is enough for the video circuit to scan the screen
/// buffer out of memory while the processor sits in its loop.
#[cfg(feature = "machine-mac-plus")]
#[test]
fn a_macintosh_gets_its_screenshot() {
    let mut image = vec![0u8; 128 * 1024];
    image[..10].copy_from_slice(&[
        0x00, 0x10, 0x00, 0x00, // SSP = $00100000
        0x00, 0x00, 0x00, 0x08, // PC  = $00000008
        0x60, 0xfe, // BRA .
    ]);
    let rom = scratch("mac-plus.rom");
    std::fs::write(&rom, &image).expect("the scratch directory is writable");
    let png = scratch("mac-plus.png");
    let _ = std::fs::remove_file(&png);

    let (ok, stderr) = run(&[
        "run",
        "mac-plus",
        "--media",
        &format!("macrom={}", rom.display()),
        "--screenshot",
        png.to_str().expect("a UTF-8 scratch path"),
        "--for",
        "50ms",
        "-q",
    ]);
    assert!(ok, "rsemu run mac-plus --screenshot failed: {stderr}");
    let bytes = std::fs::read(&png).expect("--screenshot wrote a file");
    // 512 x 342, which is the raster the Guide's video chapter gives and what
    // `mac.video` reads out of main memory.
    assert_eq!(png_geometry(&bytes), (512, 342));

    let _ = std::fs::remove_file(&png);
    let _ = std::fs::remove_file(&rom);
}

/// A SeedSigner's screenshot is its HAT's panel, not the VideoCore's
/// framebuffer: smart panels are a family the binary captures, after the RGB
/// engines and before the BCM2835's scanout, so a Pi with a display HAT shows
/// the HAT. `B .` is the kernel; the panel is blank and 240 x 240.
#[cfg(feature = "machine-seedsigner")]
#[test]
fn a_seedsigner_screenshot_is_its_hat_panel() {
    let kernel = scratch("seedsigner.img");
    std::fs::write(&kernel, [0xfe, 0xff, 0xff, 0xea]).expect("the scratch directory is writable");
    let png = scratch("seedsigner.png");
    let _ = std::fs::remove_file(&png);

    let (ok, stderr) = run(&[
        "run",
        "seedsigner",
        "--media",
        &format!("kernel={}", kernel.display()),
        "--screenshot",
        png.to_str().expect("a UTF-8 scratch path"),
        "--for",
        "10ms",
        "--headless",
        "-q",
    ]);
    assert!(ok, "rsemu run seedsigner --screenshot failed: {stderr}");
    let bytes = std::fs::read(&png).expect("--screenshot wrote a file");
    assert_eq!(
        png_geometry(&bytes),
        (240, 240),
        "the Waveshare 1.3-inch glass"
    );

    let _ = std::fs::remove_file(&png);
    let _ = std::fs::remove_file(&kernel);
}

/// A machine with a console and **no** display refuses the flag, before the run
/// rather than after it.
///
/// The other half of the same decision, and the half that costs something: an
/// Apple 1 has a character port and no scanout, so this command line used to
/// run happily and exit zero. It now exits non-zero and says why — the same
/// answer `--headless` has always given a machine with no display, arriving
/// before the run instead of after it, because there is nothing to be gained by
/// letting somebody watch an emulator for an hour first.
#[cfg(feature = "machine-apple1")]
#[test]
fn a_console_only_machine_refuses_a_screenshot() {
    let png = scratch("apple1.png");
    let _ = std::fs::remove_file(&png);
    let (ok, stderr) = run(&[
        "run",
        "apple1",
        "--screenshot",
        png.to_str().expect("a UTF-8 scratch path"),
        "--for",
        "50ms",
        "-q",
    ]);
    assert!(!ok, "a screenshot that cannot be taken is a failing run");
    assert!(stderr.contains("no display"), "{stderr}");
    assert!(!png.exists(), "and nothing was written");
}

/// A machine with no display at all still says so, rather than writing an empty
/// file or claiming success.
#[cfg(feature = "machine-z80-mini")]
#[test]
fn a_machine_with_no_display_says_so() {
    // `HALT`, so the board has something to fetch and stops there.
    let firmware = scratch("halt.bin");
    std::fs::write(&firmware, [0x76u8]).expect("the scratch directory is writable");
    let png = scratch("nothing.png");
    let _ = std::fs::remove_file(&png);
    let (ok, stderr) = run(&[
        "run",
        "z80-mini",
        "--media",
        &format!("firmware={}", firmware.display()),
        "--screenshot",
        png.to_str().expect("a UTF-8 scratch path"),
        "--for",
        "1ms",
        "-q",
    ]);
    assert!(!ok, "a screenshot that could not be taken is a failing run");
    assert!(stderr.contains("no display"), "{stderr}");
    assert!(!png.exists(), "and nothing was written");
    let _ = std::fs::remove_file(&firmware);
}
