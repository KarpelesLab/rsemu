//! The `bitbox02` board running a released BitBox02 firmware, with no
//! corpus in the tree.
//!
//! The firmware is Apache-2.0 and released as a signed binary
//! (`firmware-bitbox02-*.signed.bin` on the BitBox02 firmware releases); it
//! is not committed here. Point `RSEMU_BITBOX02_FIRMWARE` at one to run the
//! test, which was written against **v9.29.0** (the multi-coin
//! `firmware/v9.29.0` and the `firmware-btc-only` build of the same
//! version); without it the test passes vacuously. The image the board boots
//! is built here the way `machines/bitbox02.machine` says: the application,
//! its 588-byte signature header stripped, at 0x10000, and its first 0x400
//! bytes again at zero.
//!
//! What is checked, black-box:
//!
//! * the unit is factory-installed: the firmware keeps the key halves in the
//!   image's flash rather than drawing its own, so they agree with the
//!   secure chip's slots;
//! * the firmware gets past its secure chip check — which needs the ATECC
//!   provisioned, woken through its SDA pin and read at I²C speed — and its
//!   SmartEEPROM set-up, to its main loop, where QTouch scans the sliders:
//!   ADC0 has the PTC selected and Y lines in its PTC window;
//! * a 2 pF finger on Y26 for a third of a second is a tap the firmware acts
//!   on: the screen buffer it keeps in SRAM changes, where without the touch
//!   it would not have;
//! * the SH1107 shows what that buffer holds: every pixel of the panel's
//!   picture is the buffer's, so the frames the firmware sends over SERCOM3
//!   land on the glass the right way round.

#![cfg(feature = "machine-bitbox02")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::samd51::adc::ptc;
use rsemu::machine::{Machine, catalog};

/// ADC0's base address (DS Table 9-1).
const ADC0: u64 = 0x4300_1c00;
/// v9.29.0's pointer to the SH1107 screen buffer (128 × 64, a bit a pixel).
const SCREEN_PTR: u64 = 0x2000_6020;

/// The flash a factory leaves behind, as machines/bitbox02.machine and
/// scripts/bitbox02-image.py lay it out: offsets from BitBox's own
/// `src/flags.h` and `src/memory/` (Apache-2.0).
const SHARED: usize = 0xe000;
const CHUNK_0: usize = 0xe8000;
const CHUNK_1: usize = 0xea000;

/// The image the board boots: see machines/bitbox02.machine, "The image".
fn image(signed: &[u8]) -> Vec<u8> {
    let app = &signed[588..];
    let mut image = vec![0xffu8; (0x10000 + app.len()).max(CHUNK_1 + 0x2000)];
    image[..0x400].copy_from_slice(&app[..0x400]);
    image[0x10000..0x10000 + app.len()].copy_from_slice(app);
    // The MCU's key halves: zero.
    image[SHARED + 4..SHARED + 100].fill(0);
    // Factory-installed, and the other halves: the keys the secure chip
    // holds, 0x00..0x5f.
    image[CHUNK_0] = 0x55;
    for (i, b) in image[CHUNK_0 + 4..CHUNK_0 + 100].iter_mut().enumerate() {
        *b = i as u8;
    }
    // The noise static key and the salt root a first boot would draw.
    for i in 0..32 {
        image[CHUNK_1 + 4 + i] = 0x80 + i as u8;
        image[CHUNK_1 + 196 + i] = 0x60 + i as u8;
    }
    image
}

fn boot(firmware: Vec<u8>) -> (Machine, rsemu::machine::BuildOptions) {
    let entry = catalog::machine("bitbox02").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    rsemu::host::display::panel::capture::install(&mut options).expect("the panel capture");
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("bitbox02 does not realize: {e}"));
    (machine, options)
}

fn run_ms(m: &mut Machine, ms: u64) {
    m.run_for(GlobalTime::from_nanos(ms * 1_000_000))
        .expect("it runs");
}

fn peek(m: &Machine, addr: u64, width: Width) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, width, MemAttrs::DEBUG)
        .expect("something answers")
}

fn screen(m: &Machine) -> Vec<u8> {
    let at = peek(m, SCREEN_PTR, Width::U32);
    (0..1024)
        .map(|i| peek(m, at + i, Width::U8) as u8)
        .collect()
}

#[test]
fn a_released_firmware_reaches_its_main_loop_and_takes_a_tap() {
    let Ok(path) = std::env::var("RSEMU_BITBOX02_FIRMWARE") else {
        eprintln!("RSEMU_BITBOX02_FIRMWARE is not set; nothing to run");
        return;
    };
    let signed = std::fs::read(&path).expect("the firmware named");
    let firmware = image(&signed);

    let (mut idle, options_of_idle) = boot(firmware.clone());
    run_ms(&mut idle, 3_000);
    assert_eq!(
        peek(&idle, ADC0 + 0x04, Width::U16),
        0x181f,
        "ADC0 converts the PTC's output"
    );
    assert_ne!(peek(&idle, ADC0 + 0x28, Width::U32), 0, "on some Y line");
    // The factory's keys are the ones the firmware uses: it found the unit
    // installed and drew none of its own.
    for at in (CHUNK_0 + 4..CHUNK_0 + 100).step_by(4) {
        let i = (at - CHUNK_0 - 4) as u32;
        let expect = u32::from_le_bytes([i as u8, i as u8 + 1, i as u8 + 2, i as u8 + 3]);
        assert_eq!(
            peek(&idle, at as u64, Width::U32),
            u64::from(expect),
            "chunk 0 at {at:#x}"
        );
    }

    let (mut tapped, options) = boot(firmware);
    run_ms(&mut tapped, 1_700);
    let electrodes = ptc::open(&options.realize.hosts, "ptc").expect("ADC0's touch port");
    electrodes.set(26, 2_000);
    run_ms(&mut tapped, 300);
    electrodes.set(26, 0);
    run_ms(&mut tapped, 1_000);
    assert_ne!(screen(&tapped), screen(&idle), "the tap moved the UI on");

    // The glass shows the buffer: the firmware's pixel (x, y) is bit x % 8
    // of byte 16·y + x / 8 (its `sh1107_set_pixel`). Untouched, the panel
    // is in the firmware's normal orientation and shows it as it is. Y26 is
    // the slider at the glass's top as it is bonded, so tapping it chose the
    // upside-down orientation: the firmware sent `A0h`, `C8h` and offset 32,
    // and the glass shows the same buffer turned half round, as a person
    // holding the device the other way up reads it.
    assert_glass_shows(&mut idle, &options_of_idle, false);
    assert_glass_shows(&mut tapped, &options, true);
}

fn assert_glass_shows(m: &mut Machine, options: &rsemu::machine::BuildOptions, turned: bool) {
    let scanout = rsemu::host::display::panel::capture::take(&options.realize.hosts)
        .expect("the board has a panel");
    // The panel holds the last frame the firmware sent and SRAM the one it
    // is drawing, so they agree between a redraw and its send. The screens
    // here animate; look for that moment in the next half second.
    let mut mismatched = 0;
    for _ in 0..250 {
        let frame = rsemu::dev::lcd::panel::read_frame(&**scanout.panel());
        let buffer = screen(m);
        assert_eq!((frame[0].len(), frame.len()), (128, 64));
        let lit = |x: usize, y: usize| buffer[16 * y + x / 8] >> (x % 8) & 1 != 0;
        mismatched = 0;
        for (y, row) in frame.iter().enumerate() {
            for (x, pixel) in row.iter().enumerate() {
                let (bx, by) = if turned { (127 - x, 63 - y) } else { (x, y) };
                if (*pixel != [0, 0, 0]) != lit(bx, by) {
                    mismatched += 1;
                }
            }
        }
        if mismatched == 0 {
            assert!(
                buffer.iter().any(|b| *b != 0),
                "and there is a picture to compare"
            );
            return;
        }
        run_ms(m, 2);
    }
    panic!("the glass never showed the buffer (turned {turned}): {mismatched} pixels differ");
}

/// PA01 as the PORT samples it: the microSD socket's card-detect switch.
fn card_detect(m: &Machine) -> bool {
    const PORT: u64 = 0x4100_8000;
    let mem = m.space("mem").expect("the memory space");
    // PINCFG1.INEN, so IN samples the pad (DS §32.6.1).
    mem.write(PORT + 0x41, Width::U8, 0x02, MemAttrs::DEFAULT)
        .expect("PINCFG1");
    mem.read(PORT + 0x20, Width::U32, MemAttrs::DEFAULT)
        .expect("IN")
        & 1 << 1
        != 0
}

#[test]
fn the_microsd_socket_takes_a_card_through_its_door_and_pa01_says_so() {
    // No firmware: a core parked in a loop is all the socket needs.
    let mut flash = vec![0u8; 0x402];
    flash[..4].copy_from_slice(&0x2004_0000u32.to_le_bytes());
    flash[4..8].copy_from_slice(&0x401u32.to_le_bytes());
    flash[0x400..].copy_from_slice(&[0xfe, 0xe7]);
    let (mut m, _options) = boot(flash);
    run_ms(&mut m, 1);
    let door = rsemu::dev::medium::attached_at(&m, "sdcard").expect("the socket");
    assert!(door.bay("card").unwrap().medium.is_none(), "it ships empty");
    assert!(card_detect(&m), "PA01 high: no card");

    door.insert(
        "card",
        rsemu::dev::medium::from_bytes(&vec![0u8; 32 << 20]),
        false,
    )
    .expect("a 32 MiB card goes in");
    assert_eq!(door.bay("card").unwrap().medium.unwrap().capacity, 32 << 20);
    assert!(!card_detect(&m), "PA01 low: a card is in");

    door.eject("card").expect("it comes out");
    assert!(card_detect(&m), "PA01 high again");
}

#[test]
fn sd_size_gives_the_board_a_blank_card() {
    let entry = catalog::machine("bitbox02").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options
        .resolve
        .params
        .push((String::from("sd-size"), String::from("32M")));
    let mut flash = vec![0u8; 0x402];
    flash[..4].copy_from_slice(&0x2004_0000u32.to_le_bytes());
    flash[4..8].copy_from_slice(&0x401u32.to_le_bytes());
    flash[0x400..].copy_from_slice(&[0xfe, 0xe7]);
    options.realize.media.insert("firmware", flash);
    let registry = catalog::registry().expect("a registry");
    let m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("bitbox02 does not realize: {e}"));
    let door = rsemu::dev::medium::attached_at(&m, "sdcard").expect("the socket");
    assert_eq!(door.bay("card").unwrap().medium.unwrap().capacity, 32 << 20);
    assert!(!card_detect(&m), "PA01 low: a card is in");
}
