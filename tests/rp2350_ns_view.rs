//! What Non-secure code on the `rp2350a` board is confined to, with real
//! firmware: `tests/fixtures/rp2350-sdk/ns_view.c`, a Secure pico-sdk image
//! built `-mcmse`, grants Non-secure code two pins (`GPIO_NSMASK0` = GPIO2
//! and GPIO3) and the IO and pad registers, drives GPIO4 itself, and calls a
//! Non-secure program (`ns_view_ns.S`) function by function. The program
//! reaches its granted pins through the SIO (datasheet §3.1.3) and the GPIO
//! coprocessor (§3.6.1) and nothing else, sees GPIO4's `CTRL` as zero and
//! cannot change it (§10.6.1), rings its own doorbell in the Non-secure SIO
//! (§3.1.1), and is refused by ACCESSCTRL (§10.6.2) a bank of SRAM, the ROM
//! and the flash each time the Secure side shuts one — and reads them when
//! it is open — and the Non-secure SIO's mirror always. Last the Secure side
//! shuts the DMA out of SRAM6 alone and copies one word from SRAM5, which
//! works, and the next from SRAM6, which is a read error: the striped banks
//! are filtered word by word.
//!
//! On A2 the pad register Non-secure code reads for GPIO2 is zero, because
//! erratum RP2350-E3 wires `GPIO_NSMASK` bit 10 to it on this package; on A4
//! it is the pad.
//!
//! Neither the ROM nor the built fixture is in this repository; the test
//! runs when `RSEMU_RP2350_DIR` names the directory
//! `scripts/fetch-testdata.sh rp2350` left behind:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_ns_view -- --nocapture
//! ```

#![cfg(feature = "machine-rp2350a")]

use std::path::PathBuf;

use rsemu::core::clock::GlobalTime;
use rsemu::host::chardev::ports;
use rsemu::machine::catalog;

/// The corpus directory, or `None` (with a note) when it was not fetched.
fn corpus() -> Option<PathBuf> {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR") else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return None;
    };
    Some(PathBuf::from(dir))
}

/// Run `firmware` on the catalog's `rp2350a` around the ROM in `rom_dir`
/// until it says `done`; what it said.
fn run(dir: &std::path::Path, rom_dir: &str, revision: u32, firmware: &[u8]) -> String {
    let rom =
        std::fs::read(dir.join(rom_dir).join("bootrom-combined.bin")).expect("the boot ROM image");
    let entry = catalog::machine("rp2350a").expect("this build ships the board");
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_param("revision", revision.to_string());
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware.to_vec());
    let registry = catalog::registry().expect("a registry");
    let mut machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("rp2350a does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    let mut out = String::new();
    for _ in 0..3000 {
        machine
            .run_for(GlobalTime::from_nanos(1_000_000))
            .expect("it runs");
        out.push_str(&String::from_utf8_lossy(&console.drain()));
        if out.contains("done\r\n") {
            break;
        }
    }
    out
}

#[test]
fn non_secure_code_reaches_only_what_it_was_granted() {
    let Some(dir) = corpus() else { return };
    let Ok(firmware) = std::fs::read(dir.join("build-sdk/ns_view.bin")) else {
        eprintln!("build-sdk/ns_view.bin is not built: skipping");
        return;
    };
    for (rom, revision, ns_pad2) in [("bootrom-a2", 2, "00"), ("bootrom-a4", 3, "56")] {
        let out = run(&dir, rom, revision, &firmware);
        println!("{rom}:\n{out}");
        let lines: Vec<&str> = out.lines().map(str::trim_end).collect();
        let expected = [
            "ns_view: start",
            // The SIO: every GPIO_OUT bit set from Non-secure state moves
            // GPIO2 and GPIO3, and GPIO4, high and Secure, reads as zero.
            "ns: sio out=0000000c",
            "s: sio out=0000001c",
            // The coprocessor: a put of zero in both words.
            "ns: gpioc out=00000000",
            "s: sio out=00000010",
            // IO_BANK0: GPIO2's CTRL is the SIO's, GPIO4's reads zero and
            // a write of the null function to it was ignored.
            "ns: ctrl2/4=0005",
            "s: ctrl4=05",
            &format!("ns: pad2={ns_pad2} s: pad2=56"),
            // The Non-secure SIO has doorbells of its own.
            "ns: bell=5 s: bell=0 mirror=5",
            // ACCESSCTRL on the memories: shut, then open.
            "ns: sram8=dead then 8888",
            "ns: sram5=1",
            "ns: rom=1 then dead",
            "ns: xip=ffffffff then dead",
            "ns: sio mirror=dead",
            "s: faults=4",
            // The DMA shut out of SRAM6, word by word.
            "s: dma sram5 err=0 word=5555",
            "s: dma sram6 err=1",
            "s: sram6=6666",
            "done",
        ];
        let mut at = 0;
        for want in expected {
            at += lines[at..]
                .iter()
                .position(|l| *l == want)
                .unwrap_or_else(|| panic!("{rom}: no `{want}` in order in {out:?}"));
        }
        assert!(!out.contains("securefault"), "{out:?}");
    }
}
