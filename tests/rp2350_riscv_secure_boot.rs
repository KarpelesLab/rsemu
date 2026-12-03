//! `tests/rp2350_secure_boot.rs` on the `rp2350a-riscv` board: the boot ROM
//! verifying an image the Hazard3 cores are to run — hashes, a signed
//! image, and a partition table with an A/B pair (datasheet §5.1, §5.10 and
//! chapter 13) — and what secure boot does to a RISC-V part.
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_riscv_secure_boot -- --nocapture
//! ```
//!
//! The same fixtures as the Arm test, built with `PICO_PLATFORM=rp2350-riscv`
//! and sealed by picotool the same way. On RISC-V the ROM runs its Arm boot
//! path under its own interpreter, and the hash check, the A/B choice and
//! the partition table are that path's, so a hashed image boots, a damaged
//! one is refused, and the newer of an A/B pair wins — the Arm test's
//! assertions, unchanged.
//!
//! Secure boot itself is different, and the difference is the silicon's:
//! "Enabling secure boot disables the RISC-V cores because the RP2350
//! bootrom does not implement secure boot for RISC-V" (§3.9). The fuses
//! force `ARCHSEL` to Arm, and the Hazard3s are held in reset for good. On a
//! Pico 2 the Cortex-M33s would then boot and verify the signature; the
//! `rp2350a-riscv` board has no Cortex-M33s, so what it shows is the half
//! that is the RISC-V pair's — nothing runs, `ARCHSEL_STATUS` reads Arm —
//! and `tests/rp2350_secure_boot.rs` is the other half.
//!
//! | OTP | flash | the part |
//! | --- | --- | --- |
//! | secure boot, key 0 | signed, damaged, hashed or ordinary | the Hazard3s never leave reset |
//! | blank | hashed | boots it, and says it verified a hash |
//! | blank | hashed, one bit flipped | refuses it |
//! | blank | signed | boots it |
//! | blank | a partition table, version 1 in A, version 2 in B | boots B |
//! | blank | the same with B's image damaged | boots A |

#![cfg(feature = "machine-rp2350a-riscv")]

use std::path::PathBuf;
use std::sync::Arc;

use rsemu::bus::usb::{UsbBus, buses};
use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::riscv::Hart;
use rsemu::dev::medium;
use rsemu::dev::rp2::otp;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

/// The corpus directory, or `None` (with a note) when it was not fetched.
fn corpus() -> Option<PathBuf> {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR") else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return None;
    };
    Some(PathBuf::from(dir))
}

fn fixture(name: &str) -> Vec<u8> {
    let dir = corpus().expect("checked by the caller");
    std::fs::read(dir.join("build-sdk-riscv").join(name))
        .unwrap_or_else(|e| panic!("{name}: {e} (rerun scripts/fetch-testdata.sh rp2350)"))
}

/// The two released ROMs and the `revision` parameter each needs.
const ROMS: [(&str, u64); 2] = [("bootrom-a2", 2), ("bootrom-a4", 3)];

/// The Pico 2's flash.
const FLASH_BYTES: usize = 4 << 20;
/// Where `secure_pt.json` puts its two partitions.
const PARTITION_A: usize = 64 << 10;
const PARTITION_B: usize = 1088 << 10;

// OTP rows (pico-sdk `otp_data.h`).
const CRIT1: usize = 0x40;
const BOOT_FLAGS1: usize = 0x4b;
const BOOTKEY0_0: usize = 0x80;

// `bootrom_constants.h`: the image half of the boot diagnostic.
const IMAGE_DEF_MATCHING_KEY_FOR_VERIFY: u32 = 0x400;
const IMAGE_DEF_HASH_FOR_VERIFY: u32 = 0x800;
const IMAGE_DEF_VERIFIED_OK: u32 = 0x1000;
const IMAGE_LAUNCHED: u32 = 0x4000;

/// The 32 bytes of `"bootkey0": [ … ]` in the OTP JSON picotool wrote.
fn key_hash() -> [u8; 32] {
    let json = String::from_utf8(fixture("secure_signed.otp.json")).expect("JSON is text");
    let list = json
        .split_once("\"bootkey0\"")
        .and_then(|(_, rest)| rest.split_once('['))
        .and_then(|(_, rest)| rest.split_once(']'))
        .map(|(list, _)| list)
        .expect("a bootkey0 list");
    let bytes: Vec<u8> = list
        .split(',')
        .map(|n| n.trim().parse().expect("a byte"))
        .collect();
    bytes.try_into().expect("a SHA-256")
}

/// The fuse array of this board's chip — `factory_image` with the machine's
/// default `seed` — with secure boot enabled for `key`, if there is one:
/// the key's hash in `BOOTKEY0_0`…`15` (sixteen ECC rows of two bytes),
/// `BOOT_FLAGS1.KEY_VALID` bit 0 in its three copies, and
/// `CRIT1.SECURE_BOOT_ENABLE` in its eight (datasheet §5.10.1, §13.10).
fn fuses(key: Option<[u8; 32]>) -> Vec<u8> {
    let mut image = otp::factory_image(1, 30);
    let mut blow = |row: usize, value: u32| {
        image[4 * row..4 * row + 4].copy_from_slice(&value.to_le_bytes());
    };
    if let Some(hash) = key {
        for (n, pair) in hash.chunks(2).enumerate() {
            blow(
                BOOTKEY0_0 + n,
                otp::ecc_encode(u16::from_le_bytes([pair[0], pair[1]])),
            );
        }
        for copy in 0..3 {
            blow(BOOT_FLAGS1 + copy, 1);
        }
        for copy in 0..8 {
            blow(CRIT1 + copy, 1);
        }
    }
    image
}

struct Board {
    machine: Machine,
    cpus: Vec<Arc<Hart>>,
    console: Arc<CharPort>,
    usb: Arc<UsbBus>,
}

/// The catalog's `rp2350a` with `otp` as its fuses and `flash` in its flash.
fn board(rom: (&str, u64), otp: &[u8], flash: Vec<u8>) -> Board {
    let dir = corpus().expect("checked by the caller");
    let image = std::fs::read(dir.join(rom.0).join("bootrom-combined.bin")).expect("the ROM image");
    let entry = catalog::machine("rp2350a-riscv").expect("this build ships the board");
    let cores: Arc<Captured<Hart>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    bindings.replace("cpu.riscv", move |props| {
        let cpu = Arc::new(Hart::from_props(props)?);
        kept.push(&cpu);
        Ok(cpu)
    });
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_bindings(bindings)
        .with_param("revision", rom.1.to_string());
    options.realize.media.insert("bootrom", image);
    options.realize.media.insert("firmware", flash);
    // What `--drive otp=otp.bin` does: the fuse array, as a file.
    medium::install(&options.realize.hosts, "otp", medium::from_bytes(otp))
        .expect("nothing else claimed the slot");
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("rp2350a-riscv does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    let usb = buses::open(&options.realize.hosts, "usb", 1).expect("the board's USB bus");
    Board {
        machine,
        cpus: cores.all(),
        console,
        usb,
    }
}

/// How a boot ended.
enum Outcome {
    /// The image ran to its `done`, having printed this.
    Booted(String),
    /// The ROM gave up on the flash and pulled up on USB: its bootloader.
    Bootsel,
    /// Neither, in the time allowed.
    Hung(String),
}

impl Board {
    fn boot(&mut self) -> Outcome {
        let mut out = String::new();
        for _ in 0..3000 {
            self.machine
                .run_for(GlobalTime::from_nanos(1_000_000))
                .expect("it runs");
            out.push_str(&String::from_utf8_lossy(&self.console.drain()));
            if out.contains("done") {
                return Outcome::Booted(out);
            }
            if self.usb.connected(0) {
                assert!(out.is_empty(), "a refused image printed:\n{out}");
                return Outcome::Bootsel;
            }
        }
        let cores = self
            .cpus
            .iter()
            .enumerate()
            .map(|(n, cpu)| format!("core {n}: pc={:#010x} ra={:#010x}", cpu.pc(), cpu.x(1)))
            .collect::<Vec<_>>()
            .join("\n");
        Outcome::Hung(format!("{out}\n{cores}"))
    }
}

/// The value after `key=` on the line that starts with `prefix`, as hex.
fn field(out: &str, prefix: &str, key: &str) -> u32 {
    let line = out
        .lines()
        .find(|line| line.starts_with(prefix))
        .unwrap_or_else(|| panic!("no `{prefix}` line in:\n{out}"));
    let value = line
        .split_whitespace()
        .filter_map(|pair| pair.split_once('='))
        .find(|(k, _)| *k == key)
        .unwrap_or_else(|| panic!("no `{key}` in `{line}`"))
        .1;
    u32::from_str_radix(value, 16).unwrap_or_else(|e| panic!("`{value}`: {e}"))
}

/// `image` with one bit of its code flipped — well past the first 4 kB,
/// where the vector table and the image's metadata block are, and inside
/// what the hash covers.
fn damaged(mut image: Vec<u8>) -> Vec<u8> {
    let at = image.len() / 2;
    image[at] ^= 0x10;
    image
}

/// Run `flash` on a board with `otp` and require the image to boot;
/// returns what it printed.
#[track_caller]
fn boots(rom: (&str, u64), otp: &[u8], flash: Vec<u8>) -> String {
    match board(rom, otp, flash).boot() {
        Outcome::Booted(out) => out,
        Outcome::Bootsel => panic!("{}: the ROM refused the image", rom.0),
        Outcome::Hung(state) => panic!("{}: neither booted nor refused:\n{state}", rom.0),
    }
}

/// Run `flash` on a board with `otp` and require the ROM to refuse it.
#[track_caller]
fn refused(rom: (&str, u64), otp: &[u8], flash: Vec<u8>) {
    match board(rom, otp, flash).boot() {
        Outcome::Bootsel => {}
        Outcome::Booted(out) => panic!("{}: an image that must be refused ran:\n{out}", rom.0),
        Outcome::Hung(state) => panic!("{}: neither booted nor refused:\n{state}", rom.0),
    }
}

/// `OTP.ARCHSEL_STATUS`, through the debug port.
const ARCHSEL_STATUS: u64 = 0x4012_015c;
/// The Hazard3s' hardware entry point in the ROM.
const RISCV_ENTRY: u64 = 0x7dfc;

#[test]
fn secure_boot_fuses_keep_the_hazard3s_in_reset() {
    if corpus().is_none() {
        return;
    }
    let secure = fuses(Some(key_hash()));
    for rom in ROMS {
        for image in [
            fixture("secure_signed.bin"),
            damaged(fixture("secure_signed.bin")),
            fixture("secure_hashed.bin"),
            fixture("hello.bin"),
        ] {
            let mut b = board(rom, &secure, image);
            let mut out = String::new();
            for _ in 0..300 {
                b.machine
                    .run_for(GlobalTime::from_nanos(1_000_000))
                    .expect("it runs");
                out.push_str(&String::from_utf8_lossy(&b.console.drain()));
            }
            assert!(out.is_empty(), "{}: a RISC-V core ran:\n{out}", rom.0);
            assert!(!b.usb.connected(0), "{}: nor the bootloader", rom.0);
            for cpu in &b.cpus {
                assert_eq!(cpu.pc(), RISCV_ENTRY, "{}: never left reset", rom.0);
                assert_eq!(cpu.instret(), 0, "{}: executed nothing", rom.0);
            }
            let status = b
                .machine
                .space("mem")
                .expect("mem")
                .read(ARCHSEL_STATUS, Width::U32, MemAttrs::DEBUG)
                .expect("a word read");
            assert_eq!(status, 0, "{}: both sockets read Arm", rom.0);
        }
    }
}

#[test]
fn a_hashed_image_is_verified_without_secure_boot() {
    if corpus().is_none() {
        return;
    }
    let blank = fuses(None);
    for rom in ROMS {
        let out = boots(rom, &blank, fixture("secure_hashed.bin"));
        eprintln!("{}:\n{out}", rom.0);
        assert_eq!(field(&out, "secure:", "critical") & 1, 0, "{}", rom.0);
        let diagnostic = field(&out, "boot_info:", "diagnostic");
        let verified = IMAGE_DEF_HASH_FOR_VERIFY | IMAGE_DEF_VERIFIED_OK | IMAGE_LAUNCHED;
        assert_eq!(
            diagnostic & (verified | IMAGE_DEF_MATCHING_KEY_FOR_VERIFY),
            verified,
            "{}: {diagnostic:#x}",
            rom.0
        );
        // A hash the image no longer matches is a bad image, secure boot or
        // not.
        refused(rom, &blank, damaged(fixture("secure_hashed.bin")));
        // A signed image is as good as an unsigned one to a part that does
        // not ask for signatures.
        let out = boots(rom, &blank, fixture("secure_signed.bin"));
        assert_eq!(field(&out, "secure:", "critical") & 1, 0, "{}", rom.0);
    }
}

/// A flash with `secure_pt.json`'s table at the start and an image in each
/// partition.
fn partitioned(a: &[u8], b: &[u8]) -> Vec<u8> {
    let mut flash = vec![0xff; FLASH_BYTES];
    let table = fixture("secure_pt.img");
    flash[..table.len()].copy_from_slice(&table);
    flash[PARTITION_A..PARTITION_A + a.len()].copy_from_slice(a);
    flash[PARTITION_B..PARTITION_B + b.len()].copy_from_slice(b);
    flash
}

#[test]
fn the_newer_of_an_a_b_pair_boots_and_the_older_when_it_is_damaged() {
    if corpus().is_none() {
        return;
    }
    let blank = fuses(None);
    let (v1, v2) = (fixture("secure_v1.bin"), fixture("secure_v2.bin"));
    for rom in ROMS {
        // Version 2 wins wherever it is; the ROM maps the partition it chose
        // to the start of the XIP window, so the image runs where it was
        // linked. `boot_info`'s third byte is that partition.
        for (a, b, partition) in [(&v1, &v2, 1), (&v2, &v1, 0)] {
            let out = boots(rom, &blank, partitioned(a, b));
            eprintln!("{}:\n{out}", rom.0);
            assert!(out.contains("secure: version=2"), "{}:\n{out}", rom.0);
            let info = field(&out, "boot_info:", "info");
            assert_eq!((info >> 16) & 0xff, partition, "{}: {info:#x}", rom.0);
            // `rom_get_partition_table_info`: the flags echoed, two
            // partitions and a table, the unpartitioned space, then each
            // partition's location and flags.
            let line = out
                .lines()
                .find(|l| l.starts_with("pt_info:"))
                .expect("pt_info");
            let words: Vec<u32> = line
                .split_whitespace()
                .skip(2)
                .map(|w| u32::from_str_radix(w, 16).expect("hex"))
                .collect();
            assert_eq!(words.len(), 8, "{}: {line}", rom.0);
            assert_eq!(words[0], 0x11, "the flags asked for");
            assert_eq!(words[1] & 0x1ff, 0x102, "two partitions, and a table");
            // Locations are in 4 kB sectors: first in bits 12:0, last in
            // bits 25:13.
            let span = |w: u32| ((w & 0x1fff) as usize, ((w >> 13) & 0x1fff) as usize);
            assert_eq!(span(words[4]), (PARTITION_A >> 12, (PARTITION_B >> 12) - 1));
            assert_eq!(
                span(words[6]),
                (PARTITION_B >> 12, (PARTITION_B >> 12) + 255)
            );
        }
        // The newer one is damaged: its hash says so, and the older boots.
        let out = boots(rom, &blank, partitioned(&v1, &damaged(v2.clone())));
        assert!(out.contains("secure: version=1"), "{}:\n{out}", rom.0);
        let info = field(&out, "boot_info:", "info");
        assert_eq!((info >> 16) & 0xff, 0, "{}: {info:#x}", rom.0);
    }
}
