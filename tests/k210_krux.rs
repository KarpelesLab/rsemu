//! Krux on the K210 boards, from its own flash layout: Kboot's two stages
//! (`printf` from the boot ROM, the second stage and the application read
//! through SPI3's XIP window, both harts released together), then MaixPy,
//! whose first boot formats SPIFFS with 4096-frame quad reads of the flash
//! under DMA — the read that overflowed SPI3's RX FIFO before issue #166.
//!
//! Gated on `RSEMU_K210_KRUX_KFPKG`: the directory `kboot.kfpkg` from a Krux
//! release unzips to (`krux-v26.11.0/maixpy_m5stickv/kboot.kfpkg` was the
//! one this was written against; Krux is MIT and Apache-2.0, Kboot and
//! MaixPy Apache-2.0). Nothing of it is committed here. Without it the test
//! passes vacuously.
//!
//! The flash is what `ktool.py` writes from the package's `flash-list.json`:
//! `bootloader_lo.bin` at 0, `bootloader_hi.bin` at 0x1000, `config.bin` at
//! 0x4000 and 0x5000, `firmware.bin` at 0x80000, each but the configuration
//! wrapped as `kflash.py` wraps an image (an AES flag of 0, the length, the
//! data, a SHA-256 over them).
//!
//! Two tests:
//!
//! * on `k210` (a Maix board), how far the M5StickV image gets: Kboot's
//!   banner and its hand-off, MaixPy's SPIFFS format and mount, and MaixPy's
//!   start-up report. Krux's own start stops after that, because a Maix board
//!   has no AXP192 PMU;
//! * on `m5stickv`, the board the image is for: Krux's UI on the panel, and
//!   its menus driven by the A and B buttons — the disclaimer, the "Use it at
//!   your own risk" menu with B moving the selection, and A on "I
//!   understand" reaching the home menu with the PMU's battery in its status
//!   bar — then Load Mnemonic, QR Code: the scanner showing the camera's
//!   scene, and a QR code shown to the camera decoded into the mnemonic it
//!   holds.
//!
//! Each runs about ten seconds of the board's time; `--release` makes that a
//! few seconds of the host's.

#![cfg(feature = "machine-k210")]

use std::path::Path;

use rsemu::core::clock::GlobalTime;
use rsemu::host::chardev::ports;
use rsemu::machine::catalog;

/// `data` as `kflash.py` wraps an image.
fn wrap(data: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8];
    out.extend_from_slice(&(data.len() as u32).to_le_bytes());
    out.extend_from_slice(data);
    let digest = sha256(&out);
    out.extend_from_slice(&digest);
    out
}

/// FIPS 180-4 SHA-256 (`tests/k210_board.rs` has the same function).
fn sha256(message: &[u8]) -> [u8; 32] {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
        0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
        0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
        0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
        0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
        0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];
    let mut h: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
        0x5be0cd19,
    ];
    let mut data = message.to_vec();
    data.push(0x80);
    while data.len() % 64 != 56 {
        data.push(0);
    }
    data.extend_from_slice(&(message.len() as u64 * 8).to_be_bytes());
    for block in data.chunks(64) {
        let mut w = [0u32; 64];
        for t in 0..16 {
            w[t] = u32::from_be_bytes(block[4 * t..4 * t + 4].try_into().unwrap());
        }
        for t in 16..64 {
            let s0 = w[t - 15].rotate_right(7) ^ w[t - 15].rotate_right(18) ^ (w[t - 15] >> 3);
            let s1 = w[t - 2].rotate_right(17) ^ w[t - 2].rotate_right(19) ^ (w[t - 2] >> 10);
            w[t] = w[t - 16]
                .wrapping_add(s0)
                .wrapping_add(w[t - 7])
                .wrapping_add(s1);
        }
        let mut v = h;
        for t in 0..64 {
            let s1 = v[4].rotate_right(6) ^ v[4].rotate_right(11) ^ v[4].rotate_right(25);
            let ch = (v[4] & v[5]) ^ (!v[4] & v[6]);
            let t1 = v[7]
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(K[t])
                .wrapping_add(w[t]);
            let s0 = v[0].rotate_right(2) ^ v[0].rotate_right(13) ^ v[0].rotate_right(22);
            let maj = (v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]);
            let t2 = s0.wrapping_add(maj);
            v = [
                t1.wrapping_add(t2),
                v[0],
                v[1],
                v[2],
                v[3].wrapping_add(t1),
                v[4],
                v[5],
                v[6],
            ];
        }
        for (x, y) in h.iter_mut().zip(v) {
            *x = x.wrapping_add(y);
        }
    }
    let mut out = [0u8; 32];
    for (o, x) in out.chunks_mut(4).zip(h) {
        o.copy_from_slice(&x.to_be_bytes());
    }
    out
}

/// The 16 MiB flash `ktool.py` writes from the package in `dir`.
fn flash(dir: &Path) -> Vec<u8> {
    let read = |name: &str| {
        std::fs::read(dir.join(name)).unwrap_or_else(|e| panic!("{name} in the package: {e}"))
    };
    let mut img = vec![0xffu8; 16 << 20];
    let config = read("config.bin");
    for (at, data) in [
        (0, wrap(&read("bootloader_lo.bin"))),
        (0x1000, wrap(&read("bootloader_hi.bin"))),
        (0x4000, config.clone()),
        (0x5000, config),
        (0x8_0000, wrap(&read("firmware.bin"))),
    ] {
        img[at..at + data.len()].copy_from_slice(&data);
    }
    img
}

#[test]
fn kboot_starts_maixpy_which_formats_spiffs_over_dma() {
    let Ok(dir) = std::env::var("RSEMU_K210_KRUX_KFPKG") else {
        eprintln!("RSEMU_K210_KRUX_KFPKG is not set; nothing to run");
        return;
    };
    let entry = catalog::machine("k210").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", Vec::new());
    options
        .realize
        .media
        .insert("flash", flash(Path::new(&dir)));
    let registry = catalog::registry().expect("a registry");
    let mut m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("k210 does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UARTHS opened it");
    let mut out = String::new();
    // Ten seconds of the board's time at most: MaixPy reports its heap a
    // few seconds in.
    for _ in 0..100 {
        m.run_for(GlobalTime::from_nanos(100_000_000))
            .expect("it runs");
        out.push_str(&String::from_utf8_lossy(&console.drain()));
        if out.contains("gc heap") {
            break;
        }
    }
    for line in [
        "K210 bootloader by LoBo",
        "App ok, ACTIVE",
        "* Starting at 0x80000000",
        "Spiffs Format successful",
        "Spiffs Mount successful",
        "cpu:freq:390000000",
        "gc heap",
    ] {
        assert!(out.contains(line), "no {line:?} in:\n{out}");
    }
}

/// A pixel of the M5StickV's glass, as the panel shows it now.
#[cfg(feature = "machine-m5stickv")]
fn pixel(picture: &dyn rsemu::host::display::Scanout, x: u32, y: u32) -> [u8; 3] {
    use rsemu::host::display::{PixelFormat, Surface};
    let mut surface = Surface::new(PixelFormat::RGB888, 135, 240);
    picture.capture(&mut surface);
    surface.get(x, y).expect("on the glass")
}

#[cfg(feature = "machine-m5stickv")]
#[test]
fn krux_reaches_its_home_menu_on_an_m5stickv_and_scans_a_qr_code() {
    use rsemu::host::display::panel::capture;

    let Ok(dir) = std::env::var("RSEMU_K210_KRUX_KFPKG") else {
        eprintln!("RSEMU_K210_KRUX_KFPKG is not set; nothing to run");
        return;
    };
    let entry = catalog::machine("m5stickv").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", Vec::new());
    options
        .realize
        .media
        .insert("flash", flash(Path::new(&dir)));
    capture::install(&mut options).expect("the interception installs");
    let registry = catalog::registry().expect("a registry");
    let mut m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("m5stickv does not realize: {e}"));
    let picture = capture::take(&options.realize.hosts).expect("the board has a panel");
    // What is in front of the lens: a red card, until the QR code.
    let scene = rsemu::dev::camera::scene::open(&options.realize.hosts, "camera")
        .expect("the camera's scene");
    let card = [200u8, 40, 40].repeat(320 * 240);
    scene.show(Some(
        rsemu::dev::camera::Image::rgb888(320, 240, card).expect("a picture"),
    ));
    let console = ports::open(&options.realize.hosts, "console").expect("UARTHS opened it");
    let keys = rsemu::dev::keypad::keys::get(&options.realize.hosts, "keypad")
        .expect("a keypad port")
        .expect("the buttons are on it");
    let run = |m: &mut rsemu::machine::Machine, ms: u64| {
        m.run_for(GlobalTime::from_nanos(ms * 1_000_000))
            .expect("it runs");
    };
    let tap = |m: &mut rsemu::machine::Machine, key: &str| {
        assert!(keys.press(key, true), "{key}");
        run(m, 200);
        keys.press(key, false);
        run(m, 1500);
    };
    const WHITE: [u8; 3] = [0xff; 3];
    const BLACK: [u8; 3] = [0; 3];
    // The menu rows, on a 135-pixel-wide glass: a selected row is a white
    // band across it, an unselected one black at its left edge.
    let first = |p: &dyn rsemu::host::display::Scanout| pixel(p, 2, 75);
    let second = |p: &dyn rsemu::host::display::Scanout| pixel(p, 2, 100);

    // Kboot, MaixPy, the PMU found, and Krux's disclaimer on the glass.
    run(&mut m, 9000);
    let out = String::from_utf8_lossy(&console.drain()).into_owned();
    assert!(out.contains("* Starting at 0x80000000"), "{out}");
    assert!(!out.contains("PMU not found"), "{out}");
    assert!(!out.contains("Traceback"), "{out}");
    let lit = |p: &dyn rsemu::host::display::Scanout| {
        use rsemu::host::display::{PixelFormat, Surface};
        let mut surface = Surface::new(PixelFormat::RGB888, 135, 240);
        p.capture(&mut surface);
        (0..240)
            .flat_map(|y| (0..135).map(move |x| (x, y)))
            .filter(|&(x, y)| surface.get(x, y) == Some(WHITE))
            .count()
    };
    assert!(lit(&picture) > 1000, "the disclaimer's text is drawn");

    // A: the "Use it at your own risk" menu, "I understand" selected.
    tap(&mut m, "A");
    assert_eq!(first(&picture), WHITE, "I understand, selected");
    assert_eq!(second(&picture), BLACK);
    // B moves the selection to "Shutdown", and round again.
    tap(&mut m, "B");
    assert_eq!(first(&picture), BLACK);
    assert_eq!(second(&picture), WHITE, "Shutdown, selected");
    tap(&mut m, "B");
    assert_eq!(first(&picture), WHITE, "and back to I understand");
    // A on "I understand": the home menu, "Load Mnemonic" selected under a
    // grey status bar whose battery icon is the PMU's (green: on USB power).
    tap(&mut m, "A");
    assert_eq!(pixel(&picture, 2, 50), WHITE, "Load Mnemonic, selected");
    assert_eq!(pixel(&picture, 2, 5), [0x41; 3], "the status bar");
    assert_eq!(pixel(&picture, 125, 8), [4, 0xff, 4], "the battery icon");

    // A on Load Mnemonic, A on QR Code: the scanner, with the camera's
    // picture filling the glass under its "Press PAGE to toggle mode" bar.
    tap(&mut m, "A");
    tap(&mut m, "A");
    let [r, g, b] = pixel(&picture, 67, 110);
    assert!(
        r > 150 && g < 80 && b < 80,
        "the red card on the scanner's preview: {r} {g} {b}"
    );
    // The QR code in front of the lens: Krux decodes it as a twelve-word
    // mnemonic and shows it, with its fingerprint, between Esc (red) and Go
    // (a green box).
    scene.show(Some(qr_image()));
    run(&mut m, 3000);
    assert_eq!(pixel(&picture, 124, 225), [4, 0xff, 4], "Go");
    assert_eq!(pixel(&picture, 22, 219), [251, 0, 0], "Esc");
}

/// The twelve words `abandon` × 11 and `about` (the BIP39 test vector whose
/// fingerprint is 73c5da0a), as a version 5-L QR code — `qrencode -l L -m 0`'s
/// modules, one string per row, `1` dark.
#[cfg(feature = "machine-m5stickv")]
const QR: [&str; 37] = [
    "1111111010000011101000010111101111111",
    "1000001010011000100110001110001000001",
    "1011101011001000010111000011101011101",
    "1011101011101100101100010111101011101",
    "1011101001101111111001010111001011101",
    "1000001011100110010101100010001000001",
    "1111111010101010101010101010101111111",
    "0000000000110001011001110000000000000",
    "1100111000101000010111101001000101111",
    "1111010111000111111000010111100011100",
    "0100101010000001101001010001010010000",
    "0001010000001010010101110010000000110",
    "1000101001110001011111101001011100111",
    "0101000001001111101001011011100011100",
    "1100001101111101010010010111101101000",
    "0110010010010001110001001001011001111",
    "1010101000001000010111111000011100110",
    "1111000010100011101001010111100010000",
    "1010101000000111110000011011100001100",
    "1011010011101010111001101000010000100",
    "1100111101010000010111011001011100101",
    "0110000011101101101010010011100110000",
    "0011111011111011000001110111001010100",
    "0011100000010011110111111011101110111",
    "0001011001001000010011101000011100101",
    "1110100110000101101000010011100010000",
    "0010101000100011110011110111101111000",
    "0011110111101001111111001000111110100",
    "1111001011110110010011111010111110101",
    "0000000011101011011000010110100010000",
    "1111111001111111101000111000101010100",
    "1000001011010100010011110000100010100",
    "1011101010001101010111101000111110110",
    "1011101000100111101000010111001101111",
    "1011101001100001011001110001111101000",
    "1000001011001010010111000011010000110",
    "1111111011110111010011101001001010111",
];

/// [`QR`] five pixels to a module, in the middle of a white 320 × 240 card.
#[cfg(feature = "machine-m5stickv")]
fn qr_image() -> rsemu::dev::camera::Image {
    let (w, h) = (320u32, 240u32);
    let mut rgb = vec![0xffu8; (w * h * 3) as usize];
    let n = QR.len() as u32;
    let m = 5;
    let (x0, y0) = ((w - n * m) / 2, (h - n * m) / 2);
    for (j, row) in QR.iter().enumerate() {
        for (i, c) in row.bytes().enumerate() {
            if c != b'1' {
                continue;
            }
            for dy in 0..m {
                for dx in 0..m {
                    let x = x0 + i as u32 * m + dx;
                    let y = y0 + j as u32 * m + dy;
                    let at = ((y * w + x) * 3) as usize;
                    rgb[at..at + 3].copy_from_slice(&[0, 0, 0]);
                }
            }
        }
    }
    rsemu::dev::camera::Image::rgb888(w, h, rgb).expect("a picture")
}
