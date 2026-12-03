//! **The RISC-V twin of `tests/rp2350_dma_pwm_adc.rs`**: the same fixture source,
//! built for the Hazard3 cores (`build-sdk-riscv/`), on the `rp2350a-riscv`
//! board, held to the same assertions — the firmware is architecture-neutral
//! C, and what it measures and prints does not depend on which pair of
//! processors the chip is running on. Only the board's name, the corpus
//! directory and the processor type differ from that file; keep the two in
//! step. What follows is that file's own account.
//!
//! The `rp2350a-riscv` board's DMA controller, PWM block and ADC, driven by
//! pico-sdk firmware (`tests/fixtures/rp2350-sdk/dma_pwm_adc.c`) started by
//! the real boot ROM.
//!
//! Neither the ROM nor the built fixture is in this repository; the test
//! runs when `RSEMU_RP2350_DIR` names the directory
//! `scripts/fetch-testdata.sh rp2350` left behind:
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_dma_pwm_adc -- --nocapture
//! ```
//!
//! What it proves, through `hardware_dma`, `hardware_pwm` and `hardware_adc`
//! rather than through register pokes:
//!
//! * memory-to-memory copies at all three sizes, polled and by completion
//!   interrupt; a chained pair of channels;
//! * the sniffer's CRC-32, CRC-16 and sum against the well-known check
//!   values of `"123456789"`;
//! * a string sent to UART0 by a channel paced on `DREQ_UART0_TX`, arriving
//!   whole and in order between the lines `printf` put around it;
//! * a channel paced by a DMA timer taking the time the timer says;
//! * PWM wrap interrupts at the programmed rate, free-running and
//!   phase-correct, measured against `sleep_ms`;
//! * a channel paced by `DREQ_PWM_WRAPn` feeding the slice a new compare
//!   level every period: one transfer a wrap, none before the slice runs;
//! * `adc_read()` of two inputs whose levels the machine's parameters set,
//!   the temperature sensor, and a free-running round-robin capture through
//!   the FIFO and `DREQ_ADC` into memory, at the paced sample rate and
//!   without an overrun.

#![cfg(feature = "machine-rp2350a-riscv")]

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
    let dir = PathBuf::from(dir);
    if !dir.join("build-sdk-riscv").is_dir() {
        eprintln!(
            "{} has no build-sdk-riscv: skipping (scripts/fetch-testdata.sh rp2350 builds it \
             where a RISC-V toolchain is to be had)",
            dir.display()
        );
        return None;
    }
    Some(dir)
}

/// Run the fixture on the catalog's `rp2350a-riscv` with GP26 at 1.65 V and GP27
/// at 0.825 V, and return what it printed up to `done`.
fn run_fixture() -> Option<String> {
    let dir = corpus()?;
    let firmware =
        std::fs::read(dir.join("build-sdk-riscv/dma_pwm_adc.bin")).expect("the built fixture");
    let rom =
        std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the boot ROM image");
    let entry = catalog::machine("rp2350a-riscv").expect("this build ships the board");
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_param("adc0-mv", "1650")
        .with_param("adc1-mv", "825");
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let mut machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("rp2350a-riscv does not realize: {e}"));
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
    Some(out)
}

/// The value after `key=` on the line starting with `line`.
fn field(out: &str, line: &str, key: &str) -> u64 {
    let text = out
        .lines()
        .find(|l| l.starts_with(line))
        .unwrap_or_else(|| panic!("no `{line}` line in {out:?}"));
    text.split_whitespace()
        .find_map(|word| word.strip_prefix(key)?.strip_prefix('='))
        .and_then(|v| v.parse().ok())
        .unwrap_or_else(|| panic!("no `{key}=` in {text:?}"))
}

#[test]
fn pico_sdk_firmware_drives_the_dma_the_pwm_and_the_adc() {
    let Some(out) = run_fixture() else { return };
    println!("{out}");
    assert!(out.contains("done\r\n"), "it did not finish: {out:?}");
    assert!(!out.contains("BAD"), "{out:?}");

    // The DMA: copies, the completion interrupt, a chain.
    for line in [
        "copy8 ok",
        "copy16 ok",
        "copy32 ok",
        "after: busy=0 count=0",
        "irq copy ok irqs=1 busy=0",
        "chain ok",
        // The sniffer, against the check values of "123456789".
        "crc32 cbf43926",
        "crc16 31c3",
        "sum 477",
        // The ADC: 1.65 V and 0.825 V of 3.3 V, and 27 °C.
        "adc0 2048",
        "adc1 1024",
        "adc temp 876",
    ] {
        assert!(
            out.contains(&format!("{line}\r\n")),
            "no {line:?} in {out:?}"
        );
    }

    // A DMA-paced UART transmission lands whole, in order, between the
    // lines stdio printed before and after it.
    assert!(
        out.contains(
            "sum 477\r\n\
             dma-uart: the quick brown fox jumps over the lazy dog 0123456789\r\n\
             uart tx finished\r\n"
        ),
        "{out:?}"
    );

    // Fifty transfers at clk_sys / 15000 = 10 kHz are 5 ms, and twenty of
    // them were done 2 ms in.
    let us = field(&out, "timer-paced", "us");
    assert!((5_000..=5_020).contains(&us), "timer-paced took {us} us");
    let midway = field(&out, "timer-paced", "midway");
    assert!((30..=31).contains(&midway), "{midway} left after 2 ms");

    // 150 MHz / 100 / 15000 is a wrap every 10 ms: ten in the 105 ms the
    // firmware slept, and the counter half way through the eleventh period
    // at 1.5 counts a microsecond. The sleep is the length asked for to
    // within what `tests/rp2350_timing.rs` allows any sleep, and the counter
    // agrees with the timer to within the few instructions between enabling
    // the slice and reading the time, at either end.
    assert_eq!(field(&out, "pwm slice=1", "wraps"), 10, "{out:?}");
    let us = field(&out, "pwm slice=1", "us");
    assert!(
        (105_000..=105_020).contains(&us),
        "sleep_ms(105) took {us} us"
    );
    let ctr = field(&out, "pwm slice=1", "ctr");
    let expected = (us - 100_000) * 3 / 2;
    assert!(
        ctr.abs_diff(expected) <= 6,
        "counter at {ctr}, {us} us after the slice was enabled"
    );
    // Phase-correct, five.
    assert_eq!(field(&out, "pwm phase-correct", "wraps"), 5, "{out:?}");

    // A channel paced by DREQ_PWM_WRAP1 writing a new level into CC each
    // period: no transfer before the slice runs, then one a wrap — twenty
    // transfers, twenty wraps, the last level in CC — finishing on the
    // twentieth wrap of a 10 kHz slice, 2 ms after it was enabled.
    assert_eq!(field(&out, "pwm dma", "before"), 0, "{out:?}");
    assert_eq!(field(&out, "pwm dma", "wraps"), 20, "{out:?}");
    assert_eq!(field(&out, "pwm dma", "cc"), 10_000, "{out:?}");
    let us = field(&out, "pwm dma", "us");
    assert!((2000..=2005).contains(&us), "twenty wraps took {us} us");

    // Thirty-two samples at 100 kS/s, channels 0 and 1 in turn: the first
    // after 2 µs and one every 10 µs from there.
    assert_eq!(field(&out, "adc capture", "s0"), 2048);
    assert_eq!(field(&out, "adc capture", "s1"), 1024);
    assert_eq!(field(&out, "adc capture", "over"), 0);
    let us = field(&out, "adc capture", "us");
    assert!((312..=345).contains(&us), "the capture took {us} us");
}
