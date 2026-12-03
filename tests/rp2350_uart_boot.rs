//! UART boot on the `rp2350a` board (datasheet §5.8): with QSPI CSn held
//! low and SD1 held high (`-p uart-boot=true`) the real boot ROM runs its
//! UART bootloader on QSPI SD2 (TX) and SD3 (RX), which UART0 carries to the
//! console port through the QSPI bank's function 11. The test is the host
//! microcontroller of §5.8.3: it waits for the `RP2350` splash, sends the
//! knock, a no-op, the image a 32-byte `w` at a time, reads the first block
//! back with `c` and `r`, and sends `x` — and the ROM boots the SRAM image
//! (`tests/fixtures/rp2350-sdk/uart_ram.c`), which prints on UART0 from
//! GP0.
//!
//! Neither the ROM nor the built fixture is in this repository; the test
//! runs when `RSEMU_RP2350_DIR` names the directory
//! `scripts/fetch-testdata.sh rp2350` left behind:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_uart_boot -- --nocapture
//! ```

#![cfg(feature = "machine-rp2350a")]

use std::path::PathBuf;
use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

/// The board this file is about, and where its firmware was built.
const BOARD: &str = "rp2350a";
const BUILD: &str = "build-sdk";

/// The corpus directory, or `None` (with a note) when it was not fetched.
fn corpus() -> Option<PathBuf> {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR") else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return None;
    };
    let dir = PathBuf::from(dir);
    if !dir.join(BUILD).join("uart_ram.bin").is_file() {
        eprintln!(
            "{} has no {BUILD}/uart_ram.bin: skipping (scripts/fetch-testdata.sh rp2350 builds it)",
            dir.display()
        );
        return None;
    }
    Some(dir)
}

struct Host {
    machine: Machine,
    console: Arc<CharPort>,
    got: Vec<u8>,
}

impl Host {
    /// Run until the console has said `want` after `from`, or `ms` of guest
    /// time have gone by. Returns where it ends.
    fn expect(&mut self, from: usize, want: &[u8], ms: u32) -> Option<usize> {
        for _ in 0..ms * 10 {
            if let Some(at) = self.got[from..].windows(want.len()).position(|w| w == want) {
                return Some(from + at + want.len());
            }
            self.machine
                .run_for(GlobalTime::from_nanos(100_000))
                .expect("it runs");
            self.got.extend(self.console.drain());
        }
        None
    }

    /// Send `bytes` and wait for `echo` after what has been seen so far.
    fn command(&mut self, bytes: &[u8], echo: u8) -> usize {
        let from = self.got.len();
        assert_eq!(self.console.feed(bytes), bytes.len());
        self.expect(from, &[echo], 50)
            .unwrap_or_else(|| panic!("no echo of {:?}", echo as char))
    }
}

#[test]
fn the_rom_loads_and_boots_an_image_over_uart() {
    let Some(dir) = corpus() else { return };
    let image = std::fs::read(dir.join(BUILD).join("uart_ram.bin")).expect("the built fixture");
    let rom =
        std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the boot ROM image");
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_param("uart-boot", "true".to_string());
    options.realize.media.insert("bootrom", rom);
    // A blank flash: UART boot is for a flashless board.
    options
        .realize
        .media
        .insert("firmware", vec![0xff; 4 << 20]);
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    let mut host = Host {
        machine,
        console,
        got: Vec::new(),
    };

    // The splash, on SD2.
    let at = host
        .expect(0, b"RP2350", 500)
        .unwrap_or_else(|| panic!("no splash: {:?}", String::from_utf8_lossy(&host.got)));
    assert_eq!(at, 6, "the splash is the first thing said");
    // The knock, then a no-op to see that the interface is awake.
    host.console.feed(&[0x56, 0xff, 0x8b, 0xe4]);
    host.command(b"n", b'n');
    // The image, 32 bytes at a time from the start of SRAM.
    let mut padded = image.clone();
    padded.resize(image.len().div_ceil(32) * 32, 0);
    for chunk in padded.chunks(32) {
        let mut cmd = vec![b'w'];
        cmd.extend_from_slice(chunk);
        host.command(&cmd, b'w');
    }
    // Read the first block back: 32 bytes and the echo.
    host.command(b"c", b'c');
    let from = host.got.len();
    host.console.feed(b"r");
    // The payload, then the echo: 33 bytes, whatever the payload holds.
    for _ in 0..200 {
        if host.got.len() >= from + 33 {
            break;
        }
        host.machine
            .run_for(GlobalTime::from_nanos(100_000))
            .expect("it runs");
        host.got.extend(host.console.drain());
    }
    assert_eq!(&host.got[from..from + 32], &padded[..32], "read back");
    assert_eq!(host.got[from + 32], b'r');
    // Execute: the ROM reboots into the SRAM image.
    let from = host.command(b"x", b'x');
    let end = host.expect(from, b"done\r\n", 500).unwrap_or_else(|| {
        panic!(
            "the image did not run: {:?}",
            String::from_utf8_lossy(&host.got[from..])
        )
    });
    let said = String::from_utf8_lossy(&host.got[from..end]).to_string();
    println!("{said}");
    let line = said
        .lines()
        .find(|l| l.starts_with("uart_ram main="))
        .unwrap_or_else(|| panic!("no banner in {said:?}"));
    let main = u32::from_str_radix(&line["uart_ram main=".len()..], 16).expect("hex");
    assert_eq!(main >> 20, 0x200, "running from SRAM: {main:#x}");
}
