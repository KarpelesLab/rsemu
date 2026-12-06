//! The U5 RTC on the U5 boards: the calendar through a leap day, alarm A,
//! `RTC_IRQn` pending in the NVIC, and a snapshot taken in between.
//!
//! The program (`tests/fixtures/stm32u5/rtc.S`, GNU as 2.47 for
//! `-mcpu=cortex-m33`; the bytes below are `objcopy -O binary -j .text` of
//! it) starts the LSE, selects it as RTCCLK through `RCC_BDCR`, sets the
//! calendar to 2024-02-28 23:59:58 with a 32-cycle second (`PREDIV_A = 0`,
//! `PREDIV_S = 31`), arms alarm A on seconds 01 and polls `RTC_SR.ALRAF`
//! (RM0456 §63.6.20). The alarm finds the calendar on 29 February, a
//! Thursday, `MISR` has the flag (the function is Non-secure), and
//! interrupt 2 pends at the NVIC, which is the board's `rtc.irq` wire.

#![cfg(all(feature = "machine-stm32u575", feature = "machine-stm32u585-tz"))]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// `rtc.S`: `results` is its last word.
const PROGRAM: [u8; 176] = [
    0x2a, 0x4f, 0x22, 0x4c, 0x4f, 0xf4, 0x00, 0x11, 0xc4, 0xf8, 0xa8, 0x10, 0x04, 0x21, 0xc4, 0xf8,
    0x94, 0x10, 0x1f, 0x4d, 0x01, 0x21, 0xa9, 0x62, 0x01, 0x21, 0xc4, 0xf8, 0xf0, 0x10, 0xd4, 0xf8,
    0xf0, 0x10, 0x11, 0xf0, 0x02, 0x0f, 0xfa, 0xd0, 0x48, 0xf2, 0x01, 0x11, 0xc4, 0xf8, 0xf0, 0x10,
    0x18, 0x4e, 0xca, 0x21, 0x71, 0x62, 0x53, 0x21, 0x71, 0x62, 0x80, 0x21, 0xf1, 0x60, 0xf1, 0x68,
    0x11, 0xf0, 0x40, 0x0f, 0xfb, 0xd0, 0x1f, 0x21, 0x31, 0x61, 0x31, 0x61, 0x12, 0x49, 0x31, 0x60,
    0x12, 0x49, 0x71, 0x60, 0x00, 0x21, 0xf1, 0x60, 0x11, 0x49, 0x31, 0x64, 0x4f, 0xf4, 0x88, 0x51,
    0xb1, 0x61, 0x31, 0x6d, 0x11, 0xf0, 0x01, 0x0f, 0xfb, 0xd0, 0x39, 0x60, 0x71, 0x6d, 0x79, 0x60,
    0x0c, 0x4a, 0x11, 0x68, 0xb9, 0x60, 0x31, 0x68, 0xf9, 0x60, 0x71, 0x68, 0x39, 0x61, 0x01, 0x21,
    0xf1, 0x65, 0x31, 0x6d, 0x79, 0x61, 0x08, 0x49, 0xb9, 0x61, 0xfe, 0xe7, 0x00, 0x0c, 0x02, 0x46,
    0x00, 0x08, 0x02, 0x46, 0x00, 0x78, 0x00, 0x46, 0x58, 0x59, 0x23, 0x00, 0x28, 0x62, 0x24, 0x00,
    0x01, 0x80, 0x80, 0x80, 0x00, 0xe2, 0x00, 0xe0, 0xfe, 0xca, 0x0d, 0x60, 0x00, 0x10, 0x00, 0x20,
];

fn image(board: &str) -> (Vec<u8>, u32) {
    let (sp, pc, results): (u32, u32, u32) = if board == "stm32u585-tz" {
        (0x3003_0000, 0x0c00_0101, 0x3000_1000)
    } else {
        (0x2003_0000, 0x0800_0101, 0x2000_1000)
    };
    let mut image = vec![0u8; 0x100 + PROGRAM.len()];
    image[0..4].copy_from_slice(&sp.to_le_bytes());
    image[4..8].copy_from_slice(&pc.to_le_bytes());
    image[0x100..].copy_from_slice(&PROGRAM);
    let end = image.len();
    image[end - 4..].copy_from_slice(&results.to_le_bytes());
    (image, results)
}

fn build(board: &str, image: &[u8]) -> Machine {
    let entry = catalog::machine(board).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image.to_vec());
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"))
}

fn peek(m: &Machine, addr: u32) -> u32 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}")) as u32
}

#[test]
fn the_calendar_crosses_the_leap_day_and_alarm_a_pends_rtc_irqn() {
    for board in ["stm32u575", "stm32u585", "stm32u585-tz"] {
        let (image, base) = image(board);
        let mut m = build(board, &image);
        // Into the first calendar second: the alarm is one more away.
        m.run_for(GlobalTime::from_nanos(500_000)).expect("it runs");
        assert_eq!(peek(&m, base + 24), 0, "{board}: not before the alarm");

        // A snapshot here, restored into a fresh machine, is the same machine.
        let bytes = m.save().expect("it saves");
        let mut other = build(board, &image);
        other.load(&bytes).expect("it loads");
        assert_eq!(
            other.state_hash().expect("a hash"),
            m.state_hash().expect("a hash"),
            "{board}: an identical state hash"
        );

        for m in [&mut m, &mut other] {
            m.run_for(GlobalTime::from_nanos(4_000_000))
                .expect("it runs");
            assert_eq!(peek(m, base + 24), 0x600d_cafe, "{board}: it finished");
            assert_eq!(peek(m, base), 1, "{board}: ALRAF");
            assert_eq!(peek(m, base + 4), 1, "{board}: in MISR");
            assert_ne!(peek(m, base + 8) & (1 << 2), 0, "{board}: RTC_IRQn pends");
            assert_eq!(peek(m, base + 12), 0x0000_0001, "{board}: 00:00:01");
            assert_eq!(
                peek(m, base + 16),
                0x0024_8229,
                "{board}: Thursday 29 February"
            );
            assert_eq!(peek(m, base + 20), 0, "{board}: SCR cleared it");
        }
        assert_eq!(
            other.state_hash().expect("a hash"),
            m.state_hash().expect("a hash"),
            "{board}: and the two ran the same"
        );
    }
}
