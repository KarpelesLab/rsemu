//! The `esp32s3` board (Blockstream Jade Plus), end to end.
//!
//! A bare-metal app image (`tests/esp32/program.rs`, built with the Xtensa
//! core's own assembler) is put at flash offset 0x10000 and booted by the
//! board's boot stand-in, as Jade Plus's firmware would be. It prints on
//! UART0 out of a flash-mapped string, reads the eFuse MAC, calls into
//! flash-mapped code, drives a GPIO, maps a PSRAM page through the MMU and
//! writes it, takes three system-timer alarms through the interrupt matrix
//! while sleeping in `WAITI`, paints the ST7789 through SPI2 and GDMA, and
//! starts core 1. The test reads back what each step left, hashes
//! the panel, and snapshots mid-run to resume to the same state.

#![cfg(all(feature = "machine-esp32s3", feature = "std"))]

#[allow(dead_code)]
#[path = "esp32/harness.rs"]
mod harness;
#[allow(dead_code)]
#[path = "esp32/program.rs"]
mod program;

use harness::{APP_OFFSET, Board, board, flash_with};
use program::{APP_MAGIC, ESP32S3, IROM_MAGIC, PSRAM_MAGIC, expected, image, slot};

/// The panel's hash once the program has painted it. Recorded from this
/// model; any change to it is a change in what reaches the glass.
const FRAME: u64 = 0xf50d_0c50_827b_77de;

fn jade() -> Board {
    board(
        "esp32s3",
        &flash_with(&image(ESP32S3, APP_OFFSET)),
        (170, 320),
    )
}

#[test]
fn a_blank_flash_realizes_and_parks_at_the_stand_in_rom() {
    let mut b = board("esp32s3", &[], (170, 320));
    let mut out = Vec::new();
    b.run_us(500, &mut out);
    assert!(out.is_empty());
    // The stand-in ROM's reset vector is `j .`, and its window vectors are
    // the ISA manual's.
    assert_eq!(b.peek(0x4000_0400) & 0x00ff_ffff, 0x00ff_ff06);
}

#[test]
fn a_bare_metal_app_drives_the_uart_timer_gpio_psram_display_and_core_1() {
    let mut b = jade();
    let mut out = Vec::new();
    b.run_us(10_000, &mut out);
    let text = String::from_utf8_lossy(&out);
    assert_eq!(text, expected(ESP32S3));
    let dram = ESP32S3.dram;
    // The eFuse MAC words, as the controller shows them.
    assert_eq!(b.peek(dram + slot::MAC_LO), b.peek(0x6000_7044));
    assert_eq!(b.peek(dram + slot::MAC_HI), b.peek(0x6000_7048));
    assert_eq!(
        b.peek(dram + slot::MAC_HI) & 0xffff,
        0x240a,
        "Espressif's OUI"
    );
    assert_eq!(
        b.peek(dram + slot::IROM),
        IROM_MAGIC,
        "flash-mapped code ran"
    );
    assert_ne!(b.peek(dram + slot::GPIO) & (1 << 2), 0, "GPIO 2 reads high");
    assert_eq!(b.peek(dram + slot::TICKS), 3);
    assert_eq!(b.peek(dram + slot::APP_MARK), APP_MAGIC);
    assert_eq!(b.peek(dram + slot::APP_PRID), 0xabab, "core 1's PRID");
    // The PSRAM: what the program read back, and what is in the window.
    assert_eq!(b.peek(dram + slot::PSRAM), PSRAM_MAGIC);
    assert_eq!(b.peek(0x3c10_0008), PSRAM_MAGIC);
    let hash = b.frame_hash();
    println!("esp32s3 frame hash: {hash:#018x}");
    assert_ne!(
        hash,
        board("esp32s3", &[], (170, 320)).frame_hash(),
        "painted"
    );
    assert_eq!(hash, FRAME);
    // The whole glass, down to its last row.
    assert!(b.row_painted(0) && b.row_painted(b.size.1 - 1));
}

#[test]
fn a_snapshot_mid_run_resumes_to_the_same_state() {
    let mut a = jade();
    let mut out_a = Vec::new();
    a.run_us(8_000, &mut out_a);
    let end = a.machine.state_hash().expect("a hash");

    let mut b = jade();
    let mut out_b = Vec::new();
    b.run_us(2_500, &mut out_b);
    let bytes = b.machine.save().expect("the board snapshots");
    let mid = b.machine.state_hash().expect("a hash");

    let mut c = jade();
    c.machine.load(&bytes).expect("the snapshot loads");
    assert_eq!(c.machine.state_hash().expect("a hash"), mid);
    let mut out_c = out_b.clone();
    b.run_us(5_500, &mut out_b);
    c.run_us(5_500, &mut out_c);
    assert_eq!(b.machine.state_hash().expect("a hash"), end);
    assert_eq!(c.machine.state_hash().expect("a hash"), end);
    assert_eq!(out_c, out_a);
    assert_eq!(c.frame_hash(), a.frame_hash());
}
