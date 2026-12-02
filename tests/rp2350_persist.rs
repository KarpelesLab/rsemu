//! What an `rp2350a` keeps between runs: the flash and the fuses, when the
//! run gives them a file.
//!
//! `rsemu run rp2350a --media firmware=app.bin` copies app.bin into the flash
//! and never touches it again; what the firmware programs is in the session
//! and its snapshots. `--drive firmware=flash.bin` and `--drive otp=otp.bin`
//! make those files the parts (`dev::medium`, the seam every drive in the
//! tree uses): read at construction, and written back by `Machine::flush`,
//! which a run ends with. These tests are that, with a medium in memory
//! standing in for the file.
//!
//! The first half needs no corpus: it blows a fuse through the OTP's own
//! programming registers, the way the boot ROM's `otp_access` does. The
//! second runs when `RSEMU_RP2350_DIR` names the corpus
//! `scripts/fetch-testdata.sh rp2350` leaves behind, and lets pico-sdk's
//! `flash_range_erase` and `flash_range_program` do the writing:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_persist
//! ```

#![cfg(all(feature = "machine-rp2350a", feature = "dev-flash-spinor"))]

use std::path::PathBuf;
use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::medium::{self, Medium};
use rsemu::dev::rp2::otp;
use rsemu::host::chardev::ports;
use rsemu::machine::{BuildOptions, Machine, catalog};

/// The Pico 2's flash.
const FLASH_BYTES: usize = 4 << 20;
/// The fuse array: 4096 rows of four bytes.
const OTP_BYTES: usize = 16384;

/// The catalog's `rp2350a` with `rom` in its ROM and the two parts backed by
/// `flash` and `fuses`.
fn board(
    rom: Vec<u8>,
    flash: &Arc<dyn Medium>,
    fuses: &Arc<dyn Medium>,
) -> (Machine, BuildOptions) {
    let entry = catalog::machine("rp2350a").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("bootrom", rom);
    // A drive's slot is bound empty and the medium installed under its name,
    // which is what `--drive firmware=flash.bin --drive otp=otp.bin` does.
    options.realize.media.insert("firmware", Vec::new());
    medium::install(&options.realize.hosts, "firmware", Arc::clone(flash))
        .expect("nothing else claimed the slot");
    medium::install(&options.realize.hosts, "otp", Arc::clone(fuses))
        .expect("nothing else claimed the slot");
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("rp2350a does not realize: {e}"));
    (machine, options)
}

fn bytes_of(medium: &Arc<dyn Medium>, at: u64, len: usize) -> Vec<u8> {
    let mut out = vec![0u8; len];
    medium.read_at(at, &mut out).expect("inside the medium");
    out
}

// ---------------------------------------------------------------------------
// the fuses
// ---------------------------------------------------------------------------

const OTP: u64 = 0x4012_0000;
const SBPI_INSTR: u64 = OTP + 0x100;
const SBPI_STATUS: u64 = OTP + 0x124;
const USR: u64 = OTP + 0x128;
const RAW: u64 = 0x4013_4000;

/// What firmware's accesses carry: Secure and privileged.
const FIRMWARE: MemAttrs = MemAttrs::DEFAULT.with_secure(true).with_privileged(true);

fn wr(m: &Machine, addr: u64, value: u32) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U32, u64::from(value), FIRMWARE)
        .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}"));
}

fn rd(m: &Machine, addr: u64) -> u32 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, FIRMWARE)
        .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}")) as u32
}

/// Program raw `row` to `value` through the SBPI bridge: the boot ROM's
/// `otp_access` sequence (pico-bootrom-rp2350 `varm_otp.c`, BSD-3-Clause).
fn blow(m: &Machine, row: u32, value: u32) {
    const EXEC: u32 = 1 << 30;
    const IS_WR: u32 = 1 << 29;
    const HAS_PAYLOAD: u32 = 1 << 28;
    const DAP: u32 = 0x02;
    const PMC: u32 = 0x3a;
    let write = |target: u32, reg: u32, byte: u32| {
        wr(
            m,
            SBPI_INSTR,
            EXEC | IS_WR | HAS_PAYLOAD | (target << 16) | ((0xc0 | reg) << 8) | (byte & 0xff),
        );
        wr(m, SBPI_STATUS, 0x110);
    };
    // The bridge has the array while `USR.DCTRL` is clear.
    wr(m, USR, 0);
    write(DAP, 0x3a, 1); // DPCR: ECC generation off, the row is raw
    write(PMC, 0x3f, 0x0a); // the program function
    write(DAP, 0x3c, row);
    write(DAP, 0x3d, row >> 8);
    write(DAP, 0x00, value);
    write(DAP, 0x01, value >> 8);
    write(DAP, 0x20, value >> 16);
    wr(m, SBPI_INSTR, EXEC | IS_WR | (PMC << 16) | (0x01 << 8)); // START
    wr(m, SBPI_STATUS, 0x110);
    wr(m, USR, 1);
}

#[test]
fn a_blown_fuse_is_written_back_to_the_otp_file_and_read_from_it_next_time() {
    let flash = medium::from_bytes(&vec![0xff; FLASH_BYTES]);
    // A file of zeroes: a part fresh from the factory.
    let fuses = medium::from_bytes(&[0; OTP_BYTES]);
    let (machine, _options) = board(vec![0; 32 * 1024], &flash, &fuses);

    // An unused row of page 3, which a blank chip leaves open to everyone.
    const ROW: u32 = 0xc8;
    assert_eq!(rd(&machine, RAW + 4 * u64::from(ROW)), 0);
    blow(&machine, ROW, 0x00a5_5a3c);
    assert_eq!(rd(&machine, RAW + 4 * u64::from(ROW)), 0x00a5_5a3c);

    // Not in the file until the run ends…
    assert_eq!(bytes_of(&fuses, 4 * u64::from(ROW), 4), [0; 4]);
    machine.flush().expect("the medium takes it");
    // …and then with the factory rows the blank file was given.
    assert_eq!(
        bytes_of(&fuses, 4 * u64::from(ROW), 4),
        0x00a5_5a3cu32.to_le_bytes()
    );
    let mut expected = otp::factory_image(1, 30);
    expected[4 * ROW as usize..][..4].copy_from_slice(&0x00a5_5a3cu32.to_le_bytes());
    assert_eq!(bytes_of(&fuses, 0, OTP_BYTES), expected);
    drop(machine);

    // The next run's chip is that file.
    let (machine, _options) = board(vec![0; 32 * 1024], &flash, &fuses);
    assert_eq!(rd(&machine, RAW + 4 * u64::from(ROW)), 0x00a5_5a3c);
    // A fuse is blown once: a second program only adds bits.
    blow(&machine, ROW, 0x0000_00c3);
    machine.flush().expect("the medium takes it");
    assert_eq!(
        bytes_of(&fuses, 4 * u64::from(ROW), 4),
        0x00a5_5affu32.to_le_bytes()
    );
    // Nothing was programmed into the flash, so nothing was written to it.
    assert_eq!(bytes_of(&flash, 0, 16), [0xff; 16]);
}

// ---------------------------------------------------------------------------
// the flash, programmed by real firmware
// ---------------------------------------------------------------------------

/// The corpus directory, or `None` (with a note) when it was not fetched.
fn corpus() -> Option<PathBuf> {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR") else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return None;
    };
    Some(PathBuf::from(dir))
}

/// Run until `needle` is on the console or `ms` of guest time have passed.
fn run_until(machine: &mut Machine, options: &BuildOptions, needle: &str, ms: u64) -> String {
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    let mut out = String::new();
    for _ in 0..ms {
        machine
            .run_for(GlobalTime::from_nanos(1_000_000))
            .expect("it runs");
        out.push_str(&String::from_utf8_lossy(&console.drain()));
        if out.contains(needle) {
            break;
        }
    }
    out
}

/// `system.c` erases the last sector of the flash and programs its first
/// page with `i ^ 0xa5`. With the flash on a file, that is in the file when
/// the run ends, and it is what the next run boots from.
#[test]
fn what_pico_sdk_programs_into_the_flash_is_written_back_to_its_file() {
    let Some(dir) = corpus() else { return };
    let rom = std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the ROM");
    let app = std::fs::read(dir.join("build-sdk/system.bin")).expect("system.bin");
    let mut image = vec![0xff; FLASH_BYTES];
    image[..app.len()].copy_from_slice(&app);
    let flash = medium::from_bytes(&image);
    let fuses = medium::from_bytes(&[0; OTP_BYTES]);
    const TARGET: u64 = (FLASH_BYTES - 4096) as u64;
    let page: Vec<u8> = (0..256u32).map(|i| (i ^ 0xa5) as u8).collect();

    let (mut machine, options) = board(rom.clone(), &flash, &fuses);
    let out = run_until(&mut machine, &options, "programmed: match", 2000);
    assert!(out.contains("programmed: match"), "{out}");
    assert_eq!(
        bytes_of(&flash, TARGET, 4),
        [0xff; 4],
        "not before the run ends"
    );
    machine.flush().expect("the medium takes it");
    assert_eq!(bytes_of(&flash, TARGET, 256), page);
    assert_eq!(bytes_of(&flash, TARGET + 256, 16), [0xff; 16], "the erase");
    assert_eq!(
        bytes_of(&flash, 0, app.len()),
        app,
        "and the image is as it was"
    );
    drop(machine);

    // A fresh board on the same file: the page is there before the firmware
    // erases it again.
    let (mut machine, options) = board(rom, &flash, &fuses);
    let out = run_until(&mut machine, &options, "core0:", 2000);
    assert!(out.contains("core0:"), "{out}");
    let xip = 0x1000_0000 + TARGET;
    assert_eq!(
        rd(&machine, xip),
        u32::from_le_bytes([0xa5, 0xa4, 0xa7, 0xa6])
    );
}
