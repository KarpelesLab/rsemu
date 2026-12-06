//! Real ESP-IDF images on the `esp32` and `esp32s3` boards: Espressif's
//! second-stage bootloader and an app, booted through the behavioural model
//! of the mask ROM — and, given a copy, Blockstream Jade's published
//! firmware.
//!
//! The ESP-IDF images are built from ESP-IDF's own `hello_world` example
//! (CC0) by `scripts/build-esp-idf-images.sh`, which needs Docker and
//! Espressif's published `espressif/idf` image. Point `RSEMU_ESP_IDF_IMAGES`
//! at the directory it wrote. Jade's firmware is the decompressed app image
//! from `jadefw.blockstream.com` (Jade is GPL-3.0 as a collection: it is run
//! here as a black box, and never committed); point `RSEMU_JADE_FIRMWARE`
//! at a directory holding `jade-esp32.bin` (a Jade v1.1 build) and
//! `jade-esp32s3.bin` (a Jade Plus, "jade2.0", build). Without the
//! variables these pass vacuously, so `cargo test` needs nothing from the
//! network.

#![cfg(all(
    feature = "machine-esp32",
    feature = "machine-esp32s3",
    feature = "std"
))]

use std::path::PathBuf;
use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::host::display::panel::{PanelScanout, capture};
use rsemu::host::display::{PixelFormat, Scanout, Surface};
use rsemu::machine::{Machine, catalog};

fn file(var: &str, name: &str) -> Option<Vec<u8>> {
    let dir = PathBuf::from(std::env::var_os(var)?);
    let path = dir.join(name);
    match std::fs::read(&path) {
        Ok(b) => Some(b),
        Err(e) => panic!("{}: {e}", path.display()),
    }
}

struct Board {
    machine: Machine,
    console: Arc<CharPort>,
    panel: PanelScanout,
    hosts: Arc<rsemu::core::hosts::HostObjects>,
    size: (u32, u32),
}

fn boot(machine: &str, flash: &[u8], size: (u32, u32)) -> Board {
    let entry = catalog::machine(machine).expect("the catalog has it");
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_media("flash", flash);
    capture::install(&mut options).expect("the panel capture");
    let registry = catalog::registry().expect("a registry");
    let m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{machine} does not build: {e}"));
    Board {
        console: ports::open(&options.realize.hosts, "console").expect("UART0 opened it"),
        panel: capture::take(&options.realize.hosts).expect("the board has a panel"),
        hosts: options.realize.hosts.clone(),
        machine: m,
        size,
    }
}

impl Board {
    /// Run until `done` says so of the console, or `ms` of virtual time.
    fn run_until(&mut self, ms: u64, done: impl Fn(&str, &Board) -> bool) -> String {
        let mut out = Vec::new();
        for _ in 0..ms {
            self.machine
                .run_for(GlobalTime::from_nanos(1_000_000))
                .expect("it runs");
            self.console.drain_into(&mut out);
            if done(&String::from_utf8_lossy(&out), self) {
                break;
            }
        }
        String::from_utf8_lossy(&out).into_owned()
    }

    /// The panel's picture, saved as a PPM when `RSEMU_ESP_IDF_FRAME` names
    /// a directory, for a person to look at.
    fn dump(&self, name: &str) {
        let Some(dir) = std::env::var_os("RSEMU_ESP_IDF_FRAME") else {
            return;
        };
        let mut s = Surface::new(PixelFormat::RGB888, self.size.0, self.size.1);
        self.panel.capture(&mut s);
        let mut ppm = format!("P6 {} {} 255\n", self.size.0, self.size.1).into_bytes();
        for y in 0..self.size.1 {
            if let Some(r) = s.row(y) {
                ppm.extend_from_slice(&r[..(self.size.0 * 3) as usize]);
            }
        }
        let path = PathBuf::from(dir).join(format!("{name}.ppm"));
        std::fs::write(&path, ppm).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    }

    /// The panel's picture as bytes, for telling two screens apart.
    fn picture(&self) -> Vec<u8> {
        let mut s = Surface::new(PixelFormat::RGB888, self.size.0, self.size.1);
        self.panel.capture(&mut s);
        (0..self.size.1)
            .filter_map(|y| s.row(y).map(|r| r[..(self.size.0 * 3) as usize].to_vec()))
            .flatten()
            .collect()
    }

    /// Press the button the board's keypad names `name` for 150 ms, as a
    /// finger does, then let the firmware draw for 700 ms.
    fn press(&mut self, name: &str) {
        let keys = rsemu::dev::keypad::keys::get(&self.hosts, "keypad")
            .expect("a keypad port")
            .expect("the board's buttons opened it");
        assert!(keys.press(name, true), "the board has a `{name}` button");
        self.run_until(150, |_, _| false);
        keys.press(name, false);
        self.run_until(700, |_, _| false);
    }

    /// How many of the panel's pixels differ from its commonest colour: what
    /// is drawn on the background.
    fn lit(&self) -> usize {
        let mut s = Surface::new(PixelFormat::RGB888, self.size.0, self.size.1);
        self.panel.capture(&mut s);
        let mut counts = std::collections::BTreeMap::new();
        let pixels: Vec<[u8; 3]> = (0..self.size.1)
            .filter_map(|y| s.row(y))
            .flat_map(|r| r.chunks(3).map(|p| [p[0], p[1], p[2]]).collect::<Vec<_>>())
            .collect();
        for p in &pixels {
            *counts.entry(*p).or_insert(0usize) += 1;
        }
        let top = counts.values().max().copied().unwrap_or(0);
        pixels.len() - top
    }
}

fn hello(machine: &str, file_name: &str, size: (u32, u32)) {
    let Some(flash) = file("RSEMU_ESP_IDF_IMAGES", file_name) else {
        eprintln!("RSEMU_ESP_IDF_IMAGES is not set; skipping {machine}");
        return;
    };
    let mut b = boot(machine, &flash, size);
    let text = b.run_until(3000, |t, _| t.contains("Restarting in 8 seconds"));
    println!("{text}");
    assert!(text.contains("2nd stage bootloader"), "the bootloader ran");
    assert!(
        text.contains("Loaded app from partition"),
        "it loaded the app"
    );
    assert!(text.contains("Hello world!"), "the app ran");
    assert!(
        text.contains("Restarting in 8 seconds"),
        "its loop is going"
    );
    assert!(!text.contains("rsemu: "), "no ROM call went unanswered");
}

#[test]
fn esp_idf_hello_world_boots_on_the_esp32() {
    hello("esp32", "flash-esp32.bin", (135, 240));
}

#[test]
fn esp_idf_hello_world_boots_on_the_esp32s3() {
    hello("esp32s3", "flash-esp32s3.bin", (170, 320));
}

/// Jade's app at 0x10000 of the ESP-IDF image's flash, booted by its
/// bootloader, must reach its UI within `ms` of virtual time: the main
/// screen ("Set Up Jade" on a device with no wallet) lights about half the
/// panel, where the splash lights a seventh of it, with no ROM call left
/// unanswered and no restart. With `RSEMU_ESP_IDF_FRAME` set, the panel's
/// picture is saved for a look.
fn jade(machine: &str, image: &str, app: &str, size: (u32, u32), ms: u64) {
    let (Some(mut flash), Some(fw)) = (
        file("RSEMU_ESP_IDF_IMAGES", image),
        file("RSEMU_JADE_FIRMWARE", app),
    ) else {
        eprintln!("RSEMU_ESP_IDF_IMAGES or RSEMU_JADE_FIRMWARE is not set; skipping {machine}");
        return;
    };
    flash[0x1_0000..0x1_0000 + fw.len()].copy_from_slice(&fw);
    let mut b = boot(machine, &flash, size);
    let pixels = (size.0 * size.1) as usize;
    let text = b.run_until(ms, |t, b| {
        t.contains("rsemu: ") || b.lit() > pixels * 3 / 10
    });
    // A little longer, for the frame being drawn to land.
    b.run_until(500, |_, _| false);
    b.dump(&format!("jade-{machine}"));
    println!(
        "the panel: {} of {pixels} pixels off its commonest colour",
        b.lit()
    );
    println!("{text}");
    assert!(
        text.contains("Loaded app from partition"),
        "it loaded the app"
    );
    assert!(!text.contains("rsemu: "), "no ROM call went unanswered");
    assert_eq!(
        text.matches("2nd stage bootloader").count(),
        1,
        "it did not restart"
    );
    assert!(
        b.lit() > pixels * 3 / 10,
        "Jade reached its UI ({} of {pixels} pixels lit)",
        b.lit()
    );
}

#[test]
fn jade_firmware_reaches_its_ui_on_the_esp32() {
    jade(
        "esp32",
        "flash-esp32.bin",
        "jade-esp32.bin",
        (135, 240),
        15_000,
    );
}

#[test]
fn jade_plus_firmware_reaches_its_ui_on_the_esp32s3() {
    jade(
        "esp32s3",
        "flash-esp32s3.bin",
        "jade-esp32s3.bin",
        (170, 320),
        15_000,
    );
}

/// Jade booted to its main screen, then operated through the board's
/// buttons — host keys pressed by name through the keypad's host object,
/// the record/replay seam's channel — into the "Set Up Jade" menu. The main
/// screen holds still while nobody touches it, and the presses take it
/// somewhere else.
fn jade_menu(machine: &str, image: &str, app: &str, size: (u32, u32), keys: &[&str]) {
    let (Some(mut flash), Some(fw)) = (
        file("RSEMU_ESP_IDF_IMAGES", image),
        file("RSEMU_JADE_FIRMWARE", app),
    ) else {
        eprintln!("RSEMU_ESP_IDF_IMAGES or RSEMU_JADE_FIRMWARE is not set; skipping {machine}");
        return;
    };
    flash[0x1_0000..0x1_0000 + fw.len()].copy_from_slice(&fw);
    let mut b = boot(machine, &flash, size);
    let pixels = (size.0 * size.1) as usize;
    b.run_until(15_000, |_, b| b.lit() > pixels * 3 / 10);
    b.run_until(1000, |_, _| false);
    let main = b.picture();
    b.run_until(1000, |_, _| false);
    assert_eq!(b.picture(), main, "the main screen holds still untouched");
    b.dump(&format!("menu-{machine}-0"));
    for (i, k) in keys.iter().enumerate() {
        b.press(k);
        b.dump(&format!("menu-{machine}-{}", i + 1));
    }
    assert_ne!(b.picture(), main, "the buttons took Jade into a menu");
}

#[test]
fn jade_buttons_open_the_setup_menu_on_the_esp32() {
    // The first touch only wakes the UI; then the wheel steps forward to
    // "Scan SeedQR" and back to "Set Up Jade", and the front button opens it.
    jade_menu(
        "esp32",
        "flash-esp32.bin",
        "jade-esp32.bin",
        (135, 240),
        &["right", "right", "left", "key1"],
    );
}

#[test]
fn jade_plus_buttons_open_the_setup_menu_on_the_esp32s3() {
    // A side button steps to "Options" and the other back to "Set Up Jade";
    // the front button opens it.
    jade_menu(
        "esp32s3",
        "flash-esp32s3.bin",
        "jade-esp32s3.bin",
        (170, 320),
        &["right", "left", "press"],
    );
}
