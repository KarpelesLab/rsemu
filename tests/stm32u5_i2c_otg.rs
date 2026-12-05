//! I2C1–4, OTG_FS and GPDMA1's request lines on the U5 boards, end to end.
//!
//! Two programs written for this test, GNU as 2.47 for `-mcpu=cortex-m33`;
//! the bytes below are `objcopy -O binary -j .text` of
//! `tests/fixtures/stm32u5/i2c-otg.S` and `tests/fixtures/stm32u5/dma-usart.S`,
//! which carry the listings.
//!
//! * **I2C and OTG_FS.** The board's `i2c1` bus gets an FT6x06 touch
//!   controller at 0x38 (UM1932), as the Trezor Safe 5 has. The program
//!   writes the register pointer `0xA8` and reads `FOCALTECH_ID` back through
//!   I2C1 — `NBYTES`, `TC`, a repeated START, `AUTOEND`, `STOPF` — then reads
//!   OTG_FS's `CID` (RM0456 §72.15.16: `0x0000_3000`) and `GUSBCFG`, and
//!   takes a core soft reset (`GRSTCTL.CSRST`, polled until it clears with
//!   `AHBIDL`). On `stm32u585-tz` it then makes I2C1 Secure in GTZC1's TZSC
//!   (`SECCFGR1.I2C1SEC`, bit 13) and reads `TIMINGR` through both aliases:
//!   the Non-secure one is refused with zero and flags `TZIC_SR1.I2C1F`.
//! * **A peripheral-paced channel.** GPDMA1 channel 0 copies a string into
//!   `USART1_TDR` with `REQSEL = 25` (`usart1_tx_dma`, Table 137): each beat
//!   waits for the USART's transmit request, so the console sees every byte.
//!
//! On the TrustZone board each image boots Secure from `0x0C000000` and
//! keeps its results in SRAM1's Secure alias (every SRAM block is Secure out
//! of reset); the peripherals are reached through their Non-secure aliases,
//! which a Secure core reaches as Non-secure transactions, and every one of
//! them is Non-secure out of reset.

#![cfg(all(
    feature = "machine-stm32u575",
    feature = "machine-stm32u585-tz",
    feature = "dev-ft6x06"
))]

use std::sync::Arc;

use rsemu::bus::i2c::buses;
use rsemu::core::clock::GlobalTime;
use rsemu::core::props::Props;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::ft6x06::Ft6x06;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

/// `i2c-otg.S`: `results` and `tz` are its last two words.
const I2C_OTG: [u8; 220] = [
    0x34, 0x4f, 0x2a, 0x4c, 0x4f, 0xf4, 0x00, 0x11, 0xc4, 0xf8, 0x9c, 0x10, 0x4f, 0xf4, 0x80, 0x41,
    0xc4, 0xf8, 0x8c, 0x10, 0x26, 0x4d, 0x40, 0xf2, 0x03, 0x31, 0x29, 0x61, 0x01, 0x21, 0x29, 0x60,
    0x24, 0x49, 0x69, 0x60, 0xa9, 0x69, 0x11, 0xf0, 0x02, 0x0f, 0xfb, 0xd0, 0xa8, 0x21, 0xa9, 0x62,
    0xa9, 0x69, 0x11, 0xf0, 0x40, 0x0f, 0xfb, 0xd0, 0x1f, 0x49, 0x69, 0x60, 0xa9, 0x69, 0x11, 0xf0,
    0x04, 0x0f, 0xfb, 0xd0, 0x69, 0x6a, 0x39, 0x60, 0xa9, 0x69, 0x11, 0xf0, 0x20, 0x0f, 0xfb, 0xd0,
    0x79, 0x60, 0x20, 0x21, 0xe9, 0x61, 0x19, 0x4e, 0xf1, 0x6b, 0xb9, 0x60, 0xf1, 0x68, 0xf9, 0x60,
    0x31, 0x69, 0x00, 0x29, 0xfc, 0xda, 0x01, 0x21, 0x31, 0x61, 0x31, 0x69, 0x11, 0xf0, 0x01, 0x0f,
    0xfb, 0xd1, 0x39, 0x61, 0x18, 0x49, 0xb1, 0xb1, 0x11, 0x4a, 0x4f, 0xf4, 0x00, 0x51, 0x11, 0x60,
    0x10, 0x4a, 0x00, 0x21, 0x91, 0x60, 0x4f, 0xf0, 0x80, 0x41, 0xd1, 0x60, 0x0e, 0x49, 0x11, 0x61,
    0x01, 0x21, 0x11, 0x60, 0xbf, 0xf3, 0x4f, 0x8f, 0xbf, 0xf3, 0x6f, 0x8f, 0x29, 0x69, 0x79, 0x61,
    0x0a, 0x4a, 0x11, 0x69, 0xb9, 0x61, 0x0a, 0x49, 0xf9, 0x61, 0xfe, 0xe7, 0x00, 0x0c, 0x02, 0x46,
    0x00, 0x54, 0x00, 0x40, 0x70, 0x20, 0x01, 0x00, 0x70, 0x24, 0x01, 0x02, 0x00, 0x00, 0x04, 0x42,
    0x10, 0x24, 0x03, 0x50, 0xd0, 0xed, 0x00, 0xe0, 0xe1, 0xff, 0xff, 0x4f, 0x00, 0x54, 0x00, 0x50,
    0xfe, 0xca, 0x0d, 0x60, 0x00, 0x10, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00,
];

/// `dma-usart.S`: `results` is its last word.
const DMA_USART: [u8; 136] = [
    0x20, 0x4f, 0x1c, 0x4c, 0x01, 0x21, 0xc4, 0xf8, 0x88, 0x10, 0x89, 0x03, 0xc4, 0xf8, 0xa4, 0x10,
    0x19, 0x4d, 0x80, 0x21, 0xa9, 0x60, 0x09, 0x21, 0x29, 0x60, 0x18, 0x4e, 0x08, 0x21, 0xc6, 0xf8,
    0x90, 0x10, 0x40, 0xf2, 0x19, 0x41, 0xc6, 0xf8, 0x94, 0x10, 0x5f, 0xf0, 0x17, 0x01, 0xc6, 0xf8,
    0x98, 0x10, 0x0a, 0xa1, 0xc6, 0xf8, 0x9c, 0x10, 0x05, 0xf1, 0x28, 0x01, 0xc6, 0xf8, 0xa0, 0x10,
    0x01, 0x21, 0x71, 0x66, 0x31, 0x6e, 0x11, 0xf4, 0x80, 0x7f, 0xfb, 0xd0, 0xe9, 0x69, 0x11, 0xf0,
    0x40, 0x0f, 0xfb, 0xd0, 0x0a, 0x49, 0x39, 0x60, 0xfe, 0xe7, 0x00, 0xbf, 0x70, 0x61, 0x63, 0x65,
    0x64, 0x20, 0x62, 0x79, 0x20, 0x75, 0x73, 0x61, 0x72, 0x74, 0x31, 0x5f, 0x74, 0x78, 0x5f, 0x64,
    0x6d, 0x61, 0x0a, 0x00, 0x00, 0x0c, 0x02, 0x46, 0x00, 0x38, 0x01, 0x40, 0x00, 0x00, 0x02, 0x40,
    0xfe, 0xca, 0x0d, 0x60, 0x00, 0x10, 0x00, 0x20,
];

/// Where a board's program keeps its results: SRAM1 at the alias a Secure
/// image can write.
fn results(board: &str) -> u32 {
    if board == "stm32u585-tz" {
        0x3000_1000
    } else {
        0x2000_1000
    }
}

/// A two-word vector table and `program` at offset `0x100`, its trailing
/// `results` word (and, for [`I2C_OTG`], the `tz` word after it) patched.
fn image(board: &str, program: &[u8], words: &[u32]) -> Vec<u8> {
    let tz = board == "stm32u585-tz";
    let (sp, pc): (u32, u32) = if tz {
        (0x3003_0000, 0x0c00_0101)
    } else {
        (0x2003_0000, 0x0800_0101)
    };
    let mut image = vec![0u8; 0x100 + program.len()];
    image[0..4].copy_from_slice(&sp.to_le_bytes());
    image[4..8].copy_from_slice(&pc.to_le_bytes());
    image[0x100..].copy_from_slice(program);
    let end = image.len();
    for (i, word) in words.iter().enumerate() {
        let at = end - 4 * (words.len() - i);
        image[at..at + 4].copy_from_slice(&word.to_le_bytes());
    }
    image
}

fn boot(board: &str, image: Vec<u8>, touch: bool) -> (Machine, Arc<CharPort>) {
    let entry = catalog::machine(board).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image);
    if touch {
        // The board fragment's part: an FT6x06 on the machine's `i2c1` bus.
        let bus = buses::open(&options.realize.hosts, "i2c1").expect("the bus");
        let ft = Ft6x06::new(&Props::new()).expect("a touch controller");
        bus.attach(ft.slave()).expect("room on the bus");
    }
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"));
    let port = ports::open(&options.realize.hosts, "console").expect("USART1 opened it");
    (machine, port)
}

fn peek(m: &Machine, addr: u32) -> u32 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}")) as u32
}

#[test]
fn i2c1_reads_the_touch_controller_and_otg_fs_resets() {
    for board in ["stm32u575", "stm32u585", "stm32u585-tz"] {
        let base = results(board);
        let tz = u32::from(board == "stm32u585-tz");
        let (mut m, _) = boot(board, image(board, &I2C_OTG, &[base, tz]), true);
        m.run_for(GlobalTime::from_nanos(20_000_000))
            .expect("it runs");
        assert_eq!(peek(&m, base + 28), 0x600d_cafe, "{board}: it finished");
        assert_eq!(peek(&m, base), 0x11, "{board}: FOCALTECH_ID, over I2C1");
        assert_eq!(
            peek(&m, base + 4) & 0x21,
            0x21,
            "{board}: STOPF after AUTOEND, TXE"
        );
        assert_eq!(peek(&m, base + 8), 0x0000_3000, "{board}: OTG_FS CID");
        assert_eq!(peek(&m, base + 12), 0x0000_1440, "{board}: GUSBCFG");
        assert_eq!(
            peek(&m, base + 16),
            0x8000_0000,
            "{board}: CSRST cleared, AHBIDL"
        );
        if tz == 1 {
            assert_eq!(
                peek(&m, base + 20),
                0,
                "a Non-secure read of a Secure I2C1 reads zero"
            );
            assert_eq!(peek(&m, base + 24), 0x303, "the Secure alias reads TIMINGR");
            assert_ne!(
                peek(&m, 0x5003_2810) & (1 << 13),
                0,
                "and GTZC1 recorded it: TZIC_SR1.I2C1F"
            );
        }
    }
}

#[test]
fn a_gpdma_channel_is_paced_by_usart1s_transmit_request() {
    for board in ["stm32u575", "stm32u585", "stm32u585-tz"] {
        let base = results(board);
        let (mut m, port) = boot(board, image(board, &DMA_USART, &[base]), false);
        m.run_for(GlobalTime::from_nanos(40_000_000))
            .expect("it runs");
        assert_eq!(peek(&m, base), 0x600d_cafe, "{board}: it finished");
        assert_eq!(
            String::from_utf8_lossy(&port.drain()),
            "paced by usart1_tx_dma\n",
            "{board}: every byte, one per request"
        );
        // C0SR: idle, transfer and half-transfer complete; C0BR1 counted out.
        assert_eq!(peek(&m, 0x4002_0060), 0x301, "{board}");
        assert_eq!(peek(&m, 0x4002_0098), 0, "{board}");
    }
}
