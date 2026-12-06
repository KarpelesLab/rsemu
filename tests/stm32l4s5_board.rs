//! The `stm32l4s5` board — the STM32L4+ — end to end, with no corpus.
//!
//! * the board realizes out of the catalog with RM0432's Table 1 map: 2 MiB
//!   of flash, SRAM1/SRAM2/SRAM3 in one run from 0x20000000 and SRAM2 at
//!   0x10000000, the L4+'s blocks where the L4 has others, and its reset
//!   values;
//! * a bare-metal image jumps into flash bank 2, reads `DBGMCU_IDCODE`
//!   0x470 from there, writes and reads back the last word of SRAM3 and
//!   takes a BusFault just past it;
//! * the clock tree comes up the way a Coldcard bootloader brings it up:
//!   the 120 MHz PLL from the 8 MHz HSE, with the range 1 boost;
//! * the firewall resets a read of protected data from outside and lets the
//!   call gate in;
//! * OCTOSPI1 in memory-mapped mode, through the I/O manager's port 1, writes
//!   and reads an APS6404L-class PSRAM (`psram.qspi`).
//!
//! Every address and bit number below is `stm32l4s5xx.h`'s (cmsis-device-l4
//! v1.7.5, Apache-2.0); reset values and tables are RM0432 Rev 9's. The
//! firmware listings are `GNU as` output with the source alongside.

#![cfg(feature = "machine-stm32l4s5")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32l4s5";

const RCC: u64 = 0x4002_1000;
const RCC_CR: u64 = RCC;
const RCC_CFGR: u64 = RCC + 0x08;
const RCC_PLLCFGR: u64 = RCC + 0x0C;
const RCC_APB1ENR1: u64 = RCC + 0x58;
const RCC_CSR: u64 = RCC + 0x94;
const TIM2: u64 = 0x4000_0000;

/// SP, PC = 0x08000008 | 1, then `b .`.
const IDLE: [u8; 10] = [0x00, 0x00, 0x03, 0x20, 0x09, 0x00, 0x00, 0x08, 0xfe, 0xe7];

/// The core's execution engine for this run: the board's default, the
/// interpreter, unless `RSEMU_V7M_ENGINE` names another — which is how every
/// test in this file is run again under `engine = "jit"` and `"jit-host"`,
/// the translated engines that must leave the guest exactly where the
/// interpreter does (`cpu::arm::v7m::engine`). The L4S5's core sits behind
/// the firewall's filter, as the L496's does.
fn engine_from_env(options: &mut rsemu::machine::BuildOptions) {
    if let Ok(engine) = std::env::var("RSEMU_V7M_ENGINE") {
        options
            .resolve
            .params
            .push((String::from("engine"), engine));
    }
}

fn build(source: &str, image: &[u8]) -> Machine {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    engine_from_env(&mut options);
    options.realize.media.insert("firmware", image.to_vec());
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(BOARD, source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"))
}

fn boot(image: &[u8]) -> Machine {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    build(entry.source, image)
}

fn try_rd(m: &Machine, addr: u64) -> Option<u64> {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEFAULT)
        .ok()
}

fn rd(m: &Machine, addr: u64) -> u64 {
    try_rd(m, addr).unwrap_or_else(|| panic!("read {addr:#x}: nothing answers"))
}

fn wr(m: &Machine, addr: u64, value: u64) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U32, value, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("write {addr:#x}: {e:?}"));
}

fn run_ms(m: &mut Machine, ms: u64) {
    m.run_for(GlobalTime::from_nanos(ms * 1_000_000))
        .expect("it runs");
}

#[test]
fn the_board_realizes_with_the_l4plus_memory_map() {
    assert!(
        catalog::machines().iter().any(|e| e.name == BOARD),
        "`rsemu machines` lists it"
    );
    let m = boot(&IDLE);
    assert!(
        m.space("cpubus").is_some(),
        "the firewall is in the core's path"
    );

    // 2 MiB of flash (DS12024 Table 128: "I = 2 Mbytes").
    assert_eq!(rd(&m, 0x0000_0000), 0x2003_0000, "the alias at zero");
    assert!(try_rd(&m, 0x081F_FFFC).is_some());
    assert!(try_rd(&m, 0x0820_0000).is_none());

    // DS12024 §3.5: SRAM1 192 KiB at 0x20000000; SRAM2 64 KiB at 0x10000000,
    // "also mapped at address 0x2003 0000"; SRAM3 384 KiB at 0x20040000.
    wr(&m, 0x2002_FFFC, 1);
    wr(&m, 0x1000_0000, 2);
    assert_eq!(rd(&m, 0x2003_0000), 2, "SRAM2 straight after SRAM1");
    wr(&m, 0x2003_FFFC, 3);
    assert_eq!(rd(&m, 0x1000_FFFC), 3);
    wr(&m, 0x2004_0000, 4);
    wr(&m, 0x2009_FFFC, 5);
    assert_eq!(rd(&m, 0x2009_FFFC), 5);
    assert!(try_rd(&m, 0x200A_0000).is_none(), "640 KiB and no more");
    assert!(try_rd(&m, 0x1001_0000).is_none());

    // The signature: 2048 KiB, PKG "00010: LQFP100 without DSI" (§58.3).
    let half = m
        .space("mem")
        .unwrap()
        .read(0x1FFF_75E0, Width::U16, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(half, 2048);
    assert_eq!(rd(&m, 0x1FFF_7500) & 0x1f, 0b00010);
    // DEV_ID "0x470 for STM32L4Rxxx and STM32L4Sxxx devices" (§57.6.1).
    assert_eq!(rd(&m, 0xE004_2000), 0x101F_0470);

    // RCC's L4+ reset values (§6.4): AHB1SMENR "0x0007 1307", APB2SMENR
    // "0x0D67 7801"; EXTI_IMR2 "0x0000 0187" (§16.5.7).
    assert_eq!(rd(&m, RCC + 0x68), 0x0007_1307);
    assert_eq!(rd(&m, RCC + 0x80), 0x0D67_7801);
    assert_eq!(rd(&m, 0x4001_0420), 0x187);
    // GPIOH_MODER "0x0000 000F" and GPIOI's "0xFFFF FFFF" (§8.4.1).
    wr(&m, RCC + 0x4C, 0x180);
    assert_eq!(rd(&m, 0x4800_1C00), 0x0000_000F);
    assert_eq!(rd(&m, 0x4800_2000), 0xFFFF_FFFF);

    // The L4+'s blocks: the OCTOSPI I/O manager's reset routing (RM0432
    // §20.5.2: "0x0301 0111, 0x0705 0333"), once OSPIMEN clocks it; the
    // HASH; DMAMUX1; the SDMMC on AHB2; PWR_CR5. ADCEN (13) clocks ADC1.
    wr(&m, RCC + 0x4C, 1 << 20 | 1 << 17 | 1 << 22 | 1 << 13);
    assert_eq!(rd(&m, 0x5006_1C04), 0x0301_0111, "OCTOSPIM_P1CR");
    assert_eq!(rd(&m, 0x5006_1C08), 0x0705_0333, "OCTOSPIM_P2CR");
    assert!(try_rd(&m, 0x5006_0400).is_some(), "HASH_CR");
    assert!(try_rd(&m, 0x5006_2400).is_some(), "SDMMC1_POWER");
    assert!(try_rd(&m, 0x4002_0800).is_some(), "DMAMUX1_C0CR");
    assert!(try_rd(&m, 0x4000_7080).is_some(), "PWR_CR5");
    assert!(try_rd(&m, 0xA000_1000).is_some(), "OCTOSPI1_CR");
    assert!(try_rd(&m, 0xA000_1400).is_some(), "OCTOSPI2_CR");
    // And where the L4 had what the L4+ does not: CSELR, and the old SDIO
    // at 0x40012800.
    assert!(try_rd(&m, 0x4002_00A8).is_none(), "DMA1_CSELR");
    assert!(try_rd(&m, 0x4001_2800).is_none());
    // The CRS and ADC1 are placed; the L4+ has no ADC2, so its file is a
    // hole in ADC1's kilobyte (`ADC1_COMMON_BASE` is at +0x300).
    assert!(try_rd(&m, 0x4000_6000).is_some(), "CRS_CR");
    assert!(try_rd(&m, 0x5004_0000).is_some(), "ADC1_ISR");
    assert!(try_rd(&m, 0x5004_0308).is_some(), "ADC1_CCR");
    assert!(try_rd(&m, 0x5004_0100).is_none(), "ADC2_ISR");
    for (addr, what) in [(0x5006_0000u64, "AES"), (0x4002_B000, "DMA2D")] {
        assert!(try_rd(&m, addr).is_none(), "{what} at {addr:#x}");
    }
}

/// Jumps from the vector table in bank 1 to bank 2 (0x08100000 — RM0432
/// Table 6: bank 2 of a 2 MiB dual-bank flash), reads its IDCODE there and
/// where it is running, writes and reads back the last word of SRAM3,
/// checks SRAM2's alias, and loads from just past SRAM3. Results at
/// 0x20000000: IDCODE, the PC, SRAM3's last word, SRAM2 through its alias,
/// a flag set after the fault, and `BFAR`.
///
/// ```text
/// 0000000: 200a0000 08000011 08000011 08000015   SP, reset, NMI, HardFault
/// 0000010: 4805       ldr   r0, =0x08100001      @ bank 2, Thumb
/// 0000012: 4700       bx    r0
/// 0000014: 4805  hf:  ldr   r0, =0xE000ED38      @ BFAR
/// 0000016: 6801       ldr   r1, [r0]
/// 0000018: f04f 5200  mov.w r2, #0x20000000
/// 000001c: 6151       str   r1, [r2, #20]
/// 000001e: 9806       ldr   r0, [sp, #24]        @ the stacked PC
/// 0000020: 3002       adds  r0, #2
/// 0000022: 9006       str   r0, [sp, #24]
/// 0000024: 4770       bx    lr
///
/// 0100000: f04f 5700  mov.w r7, #0x20000000      @ results
/// 0100004: 480b       ldr   r0, =0xE0042000      @ DBGMCU_IDCODE
/// 0100006: 6801       ldr   r1, [r0]
/// 0100008: 6039       str   r1, [r7, #0]
/// 010000a: 4679       mov   r1, pc
/// 010000c: 6079       str   r1, [r7, #4]
/// 010000e: 480a       ldr   r0, =0x2009FFFC      @ SRAM3's last word
/// 0100010: 490a       ldr   r1, =0x5A5AA5A5
/// 0100012: 6001       str   r1, [r0]
/// 0100014: 6802       ldr   r2, [r0]
/// 0100016: 60ba       str   r2, [r7, #8]
/// 0100018: f04f 5080  mov.w r0, #0x10000000      @ SRAM2
/// 010001c: 4908       ldr   r1, =0x13572468
/// 010001e: 6001       str   r1, [r0]
/// 0100020: 4808       ldr   r0, =0x20030000      @ and its alias
/// 0100022: 6802       ldr   r2, [r0]
/// 0100024: 60fa       str   r2, [r7, #12]
/// 0100026: 2200       movs  r2, #0
/// 0100028: 613a       str   r2, [r7, #16]
/// 010002a: 4807       ldr   r0, =0x200A0000      @ just past SRAM3: faults
/// 010002c: 6802       ldr   r2, [r0]
/// 010002e: 2001       movs  r0, #1
/// 0100030: 6138       str   r0, [r7, #16]        @ and comes back
/// 0100032: e7fe       b     .
/// ```
const BANK1: [u8; 0x30] = [
    0x00, 0x00, 0x0a, 0x20, 0x11, 0x00, 0x00, 0x08, 0x11, 0x00, 0x00, 0x08, //
    0x15, 0x00, 0x00, 0x08, 0x05, 0x48, 0x00, 0x47, 0x05, 0x48, 0x01, 0x68, //
    0x4f, 0xf0, 0x00, 0x52, 0x51, 0x61, 0x06, 0x98, 0x02, 0x30, 0x06, 0x90, //
    0x70, 0x47, 0x00, 0x00, 0x01, 0x00, 0x10, 0x08, 0x38, 0xed, 0x00, 0xe0, //
];

/// The bank 2 half of the listing above.
const BANK2: [u8; 0x4c] = [
    0x4f, 0xf0, 0x00, 0x57, 0x0b, 0x48, 0x01, 0x68, 0x39, 0x60, 0x79, 0x46, //
    0x79, 0x60, 0x0a, 0x48, 0x0a, 0x49, 0x01, 0x60, 0x02, 0x68, 0xba, 0x60, //
    0x4f, 0xf0, 0x80, 0x50, 0x08, 0x49, 0x01, 0x60, 0x08, 0x48, 0x02, 0x68, //
    0xfa, 0x60, 0x00, 0x22, 0x3a, 0x61, 0x07, 0x48, 0x02, 0x68, 0x01, 0x20, //
    0x38, 0x61, 0xfe, 0xe7, 0x00, 0x20, 0x04, 0xe0, 0xfc, 0xff, 0x09, 0x20, //
    0xa5, 0xa5, 0x5a, 0x5a, 0x68, 0x24, 0x57, 0x13, 0x00, 0x00, 0x03, 0x20, //
    0x00, 0x00, 0x0a, 0x20, //
];

#[test]
fn an_image_runs_from_flash_bank_2_reads_idcode_0x470_and_reaches_the_end_of_sram3() {
    let mut image = vec![0xffu8; 0x10_0000 + BANK2.len()];
    image[..BANK1.len()].copy_from_slice(&BANK1);
    image[0x10_0000..].copy_from_slice(&BANK2);
    let mut m = boot(&image);
    run_ms(&mut m, 1);
    let at = |off: u64| rd(&m, 0x2000_0000 + off);
    assert_eq!(at(0) & 0xfff, 0x470, "DBGMCU_IDCODE.DEV_ID");
    assert!(
        (0x0810_0000..0x0820_0000).contains(&at(4)),
        "running from bank 2: PC {:#x}",
        at(4)
    );
    assert_eq!(at(8), 0x5A5A_A5A5, "SRAM3's last word, 0x2009FFFC");
    assert_eq!(at(12), 0x1357_2468, "SRAM2 through 0x20030000");
    assert_eq!(at(16), 1, "the load past SRAM3 faulted and came back");
    assert_eq!(at(20), 0x200A_0000, "BFAR: just past SRAM3");
}

#[test]
fn the_clock_tree_reaches_120_mhz_from_the_8_mhz_hse() {
    // RM0432 §6.4.4: PLLSRC = HSE (3), PLLM[7:4] = /1, PLLN = 30, PLLR = /2,
    // PLLREN — 8 MHz × 30 / 2. §5.4.26: R1MODE cleared is the range 1 boost
    // mode 120 MHz needs; §3.3.3: five wait states at 120 MHz in that range.
    const FLASH_ACR: u64 = 0x4002_2000;
    const PWR_CR5: u64 = 0x4000_7080;
    const CNT: u64 = TIM2 + 0x24;
    let mut m = boot(&IDLE);
    wr(&m, RCC_APB1ENR1, rd(&m, RCC_APB1ENR1) | 1 | 1 << 28); // TIM2EN, PWREN
    wr(&m, PWR_CR5, rd(&m, PWR_CR5) & !(1 << 8));
    assert_eq!(rd(&m, PWR_CR5) & 1 << 8, 0, "R1MODE: boost");
    wr(&m, RCC_CR, rd(&m, RCC_CR) | 1 << 16); // HSEON
    run_ms(&mut m, 2);
    assert_ne!(rd(&m, RCC_CR) & 1 << 17, 0, "HSERDY");
    wr(&m, RCC_PLLCFGR, 3 | 30 << 8 | 1 << 24);
    wr(&m, RCC_CR, rd(&m, RCC_CR) | 1 << 24);
    run_ms(&mut m, 1);
    assert_ne!(rd(&m, RCC_CR) & 1 << 25, 0, "PLLRDY");
    wr(&m, FLASH_ACR, rd(&m, FLASH_ACR) & !0xf | 5);
    assert_eq!(rd(&m, FLASH_ACR) & 0xf, 5, "FLASH_ACR.LATENCY");
    wr(&m, RCC_CFGR, rd(&m, RCC_CFGR) & !3 | 3);
    run_ms(&mut m, 1);
    assert_eq!(rd(&m, RCC_CFGR) >> 2 & 3, 3, "SWS = PLL");

    wr(&m, TIM2 + 0x2C, 0xffff_ffff);
    wr(&m, TIM2, 1);
    let before = rd(&m, CNT);
    run_ms(&mut m, 2);
    let counted = rd(&m, CNT) - before;
    assert!(
        (238_000..=242_000).contains(&counted),
        "2 ms at 120 MHz is 240000 counts, not {counted}"
    );
    // A four-bit PLLM: /16 is 0b1111 at [7:4] (RM0432 "Bits 7:4 PLLM"),
    // which a three-bit field would read as /8. 8 MHz / 16 × 60 / 2 = 15 MHz.
    wr(&m, RCC_CFGR, rd(&m, RCC_CFGR) & !3); // back to the MSI
    run_ms(&mut m, 1);
    wr(&m, RCC_CR, rd(&m, RCC_CR) & !(1 << 24));
    run_ms(&mut m, 1);
    wr(&m, RCC_PLLCFGR, 3 | 0xf << 4 | 60 << 8 | 1 << 24);
    wr(&m, RCC_CR, rd(&m, RCC_CR) | 1 << 24);
    run_ms(&mut m, 1);
    wr(&m, RCC_CFGR, rd(&m, RCC_CFGR) & !3 | 3);
    run_ms(&mut m, 1);
    let before = rd(&m, CNT);
    run_ms(&mut m, 2);
    let counted = rd(&m, CNT).wrapping_sub(before) & 0xffff_ffff;
    assert!(
        (29_500..=30_500).contains(&counted),
        "2 ms at 15 MHz is 30000 counts, not {counted}"
    );
}

/// The STM32L496 test's program (`tests/stm32l496_board.rs` has the
/// listing): program the code segment at 0x08001000 and the non-volatile data
/// segment at 0x08002000, clear `FWDIS`, call the protected routine through
/// `CSSA + 4`, then read the protected data from outside. The L4+'s firewall
/// is the L4's at the same address with the same bits (RM0432 §4), so the
/// same bytes are the same test.
const CALLER: [u8; 0x78] = [
    0x00, 0x00, 0x04, 0x20, 0x11, 0x00, 0x00, 0x08, 0x11, 0x00, 0x00, 0x08, //
    0x63, 0x00, 0x00, 0x08, 0x4f, 0xf0, 0x80, 0x57, 0x38, 0x68, 0x02, 0x28, //
    0x1d, 0xd0, 0x12, 0x4c, 0x81, 0x21, 0x21, 0x66, 0x11, 0x4d, 0x4f, 0xf4, //
    0x80, 0x51, 0x29, 0x60, 0x5f, 0xf4, 0x80, 0x71, 0x69, 0x60, 0x4f, 0xf4, //
    0x00, 0x51, 0xa9, 0x60, 0x5f, 0xf4, 0x80, 0x71, 0xe9, 0x60, 0x0c, 0x4e, //
    0x00, 0x21, 0x31, 0x60, 0x01, 0x20, 0x38, 0x60, 0x0a, 0x4b, 0x98, 0x47, //
    0x78, 0x60, 0x02, 0x20, 0x38, 0x60, 0x09, 0x48, 0x01, 0x68, 0xb9, 0x60, //
    0xfe, 0xe7, 0x03, 0x4c, 0xd4, 0xf8, 0x94, 0x10, 0xf9, 0x60, 0x03, 0x20, //
    0x38, 0x60, 0xfe, 0xe7, 0x00, 0x10, 0x02, 0x40, 0x00, 0x1c, 0x01, 0x40, //
    0x04, 0x00, 0x01, 0x40, 0x05, 0x10, 0x00, 0x08, 0x00, 0x20, 0x00, 0x08, //
];

/// The protected routine, at 0x08001000.
const PROTECTED: [u8; 0x20] = [
    0x00, 0xbf, 0x00, 0xbf, 0x00, 0xbf, 0x00, 0xbf, 0x00, 0xbf, 0x00, 0xbf, //
    0x02, 0x49, 0x08, 0x68, 0x02, 0x49, 0x01, 0x22, 0x0a, 0x60, 0x70, 0x47, //
    0x00, 0x20, 0x00, 0x08, 0x20, 0x1c, 0x01, 0x40,
];

#[test]
fn the_firewall_resets_a_read_from_outside_and_lets_the_call_gate_in() {
    const FWRSTF: u64 = 1 << 24;
    let mut image = vec![0u8; 0x2004];
    image[..CALLER.len()].copy_from_slice(&CALLER);
    image[0x1000..0x1000 + PROTECTED.len()].copy_from_slice(&PROTECTED);
    image[0x2000..].copy_from_slice(&0xc0ff_ee42u32.to_le_bytes());
    let mut m = boot(&image);
    run_ms(&mut m, 2);
    let at = |off: u64| rd(&m, 0x1000_0000 + off);
    assert_eq!(
        at(4),
        0xc0ff_ee42,
        "entered through CSSA + 4, it read the data"
    );
    assert_eq!(at(8), 0, "the read from outside never completed");
    assert_eq!(at(0), 3, "the chip came back up");
    assert_ne!(at(12) & FWRSTF, 0, "RCC_CSR.FWRSTF: {:#x}", at(12));
    assert_eq!(rd(&m, RCC_CSR) & FWRSTF, FWRSTF);
}

/// Clocks OCTOSPI1 and the I/O manager, programs OCTOSPI1 for single-line
/// `0Bh` fast read (eight dummy clocks) and `02h` write with a 24-bit
/// address — what an APS6404L takes in SPI mode — puts it in memory-mapped
/// mode, stores a word at 0x90000100 and reads it back, and a byte of it.
/// Results at 0x20000000: the word, the byte, a flag.
///
/// ```text
/// 00: 20030000 08000011                 SP, reset
/// 10: 4c16       ldr   r4, =0x40021000  @ RCC
/// 12: 6d21       ldr   r1, [r4, #0x50]
/// 14: f441 7180  orr   r1, #0x100       @ AHB3ENR.OSPI1EN
/// 18: 6521       str   r1, [r4, #0x50]
/// 1a: 6ce1       ldr   r1, [r4, #0x4c]
/// 1c: f441 1180  orr   r1, #0x100000    @ AHB2ENR.OSPIMEN
/// 20: 64e1       str   r1, [r4, #0x4c]
/// 22: 4d13       ldr   r5, =0xA0001000  @ OCTOSPI1
/// 24: f44f 11b0  mov   r1, #(22 << 16)  @ DCR1.DEVSIZE: 8 MiB
/// 28: 60a9       str   r1, [r5, #0x08]
/// 2a: 4912       ldr   r1, =0x01002101  @ CCR
/// 2c: f8c5 1100  str   r1, [r5, #0x100]
/// 30: 2108       movs  r1, #8           @ TCR.DCYC
/// 32: f8c5 1108  str   r1, [r5, #0x108]
/// 36: 210b       movs  r1, #0x0b        @ IR
/// 38: f8c5 1110  str   r1, [r5, #0x110]
/// 3c: 490d       ldr   r1, =0x01002101  @ WCCR
/// 3e: f8c5 1180  str   r1, [r5, #0x180]
/// 42: 2100       movs  r1, #0           @ WTCR
/// 44: f8c5 1188  str   r1, [r5, #0x188]
/// 48: 2102       movs  r1, #0x02        @ WIR
/// 4a: f8c5 1190  str   r1, [r5, #0x190]
/// 4e: 490a       ldr   r1, =0x30000001  @ CR: FMODE = 11, EN
/// 50: 6029       str   r1, [r5, #0]
/// 52: 4e0a       ldr   r6, =0x90000100
/// 54: 490a       ldr   r1, =0xC0DE4321
/// 56: 6031       str   r1, [r6]
/// 58: 6832       ldr   r2, [r6]
/// 5a: f04f 5700  mov   r7, #0x20000000
/// 5e: 603a       str   r2, [r7, #0]
/// 60: 7873       ldrb  r3, [r6, #1]
/// 62: 607b       str   r3, [r7, #4]
/// 64: 2001       movs  r0, #1
/// 66: 60b8       str   r0, [r7, #8]
/// 68: e7fe       b     .
/// 6c: the literal pool
/// ```
const OCTOSPI: [u8; 132] = [
    0x00, 0x00, 0x03, 0x20, 0x11, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, //
    0x00, 0x00, 0x00, 0x00, 0x16, 0x4c, 0x21, 0x6d, 0x41, 0xf4, 0x80, 0x71, //
    0x21, 0x65, 0xe1, 0x6c, 0x41, 0xf4, 0x80, 0x11, 0xe1, 0x64, 0x13, 0x4d, //
    0x4f, 0xf4, 0xb0, 0x11, 0xa9, 0x60, 0x12, 0x49, 0xc5, 0xf8, 0x00, 0x11, //
    0x08, 0x21, 0xc5, 0xf8, 0x08, 0x11, 0x0b, 0x21, 0xc5, 0xf8, 0x10, 0x11, //
    0x0d, 0x49, 0xc5, 0xf8, 0x80, 0x11, 0x00, 0x21, 0xc5, 0xf8, 0x88, 0x11, //
    0x02, 0x21, 0xc5, 0xf8, 0x90, 0x11, 0x0a, 0x49, 0x29, 0x60, 0x0a, 0x4e, //
    0x0a, 0x49, 0x31, 0x60, 0x32, 0x68, 0x4f, 0xf0, 0x00, 0x57, 0x3a, 0x60, //
    0x73, 0x78, 0x7b, 0x60, 0x01, 0x20, 0xb8, 0x60, 0xfe, 0xe7, 0x00, 0x00, //
    0x00, 0x10, 0x02, 0x40, 0x00, 0x10, 0x00, 0xa0, 0x01, 0x21, 0x00, 0x01, //
    0x01, 0x00, 0x00, 0x30, 0x00, 0x01, 0x00, 0x90, 0x21, 0x43, 0xde, 0xc0, //
];

/// The board with an 8 MiB APS6404L-class PSRAM on the I/O manager's port 1,
/// as a Coldcard Mk4 has one on OCTOSPI1 — the catalog's file plus one
/// object, the way a board file built on this part would say it.
fn with_psram() -> String {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let end = entry.source.rfind('}').expect("the machine block closes");
    format!(
        "{}  object psram \"psram.qspi\" {{ bus = \"ospi-p1\", cs = 0, size = 8M }}\n}}\n",
        &entry.source[..end]
    )
}

#[test]
fn octospi1_memory_mapped_writes_and_reads_the_psram_on_port_1() {
    let mut m = build(&with_psram(), &OCTOSPI);
    run_ms(&mut m, 1);
    let at = |off: u64| rd(&m, 0x2000_0000 + off);
    assert_eq!(at(8), 1, "the firmware finished");
    assert_eq!(at(0), 0xC0DE_4321, "the word came back out of the PSRAM");
    assert_eq!(at(4), 0x43, "and a byte of it");
    // A second read through the window, from the host, is a second frame to
    // the same part: the bytes are in the PSRAM and nowhere else.
    assert_eq!(rd(&m, 0x9000_0100), 0xC0DE_4321);

    // Port 1 given to OCTOSPI2 (P1CR = P2CR's reset value), the window of
    // OCTOSPI1 reaches nothing: a pulled-up bus reads all ones.
    wr(&m, 0x5006_1C08, 0);
    wr(&m, 0x5006_1C04, 0x0705_0333);
    assert_eq!(rd(&m, 0x9000_0100), 0xFFFF_FFFF);
}

/// Issue #97 on the L4+: RM0432 Rev 9 §3.4.1 Table 14 moves the option-byte
/// areas to 0x1FF00000 and 0x1FF01000 — while its Figure 2 keeps the L4's
/// 0x1FFF7800, which answers as well (issue #158) — each word followed by
/// its complement; the system memory is the L4's 28 KiB at
/// 0x1FFF0000 (Table 6), a fixed fill.
#[test]
fn the_option_bytes_answer_where_rm0432_moves_them_and_the_system_memory_reads() {
    const OPTR: u64 = 0x4002_2000 + 0x20;
    let m = boot(&IDLE);
    let optr = rd(&m, OPTR);
    assert_eq!(rd(&m, 0x1FF0_0000), optr);
    assert_eq!(rd(&m, 0x1FF0_0004), !optr & 0xffff_ffff);
    assert_eq!(rd(&m, 0x1FF0_1000), 0xffff_ffff, "bank 2's unused row");
    assert_eq!(rd(&m, 0x1FF0_1008), rd(&m, 0x4002_2000 + 0x44), "PCROP2SR");
    assert_eq!(rd(&m, 0x1FFF_7800), optr, "and at Figure 2's address too");
    assert_eq!(rd(&m, 0x1FFF_0000), 0xffff_ffff);
    assert_eq!(rd(&m, 0x1FFF_6FFC), 0xffff_ffff);
}

/// Issue #158: the stock Coldcard Mk4 bootloader hashes 0x28 bytes of option
/// bytes at RM0432's Figure 2/3 addresses, 0x1FFF7800 and 0x1FFFF800, and
/// its firmware reads `FLASHSIZE_BASE` (0x1FFF75E0) with ST's LL
/// `LL_GetFlashSize()`, a 32-bit load masked to its low half. On silicon
/// all of them return data; each `ldr` here must too.
///
/// ```text
/// 08000008: f04f 5700  mov.w r7, #0x20000000      @ results
/// 0800000c: 4806       ldr   r0, =0x1FFF7800
/// 0800000e: 6801       ldr   r1, [r0]
/// 08000010: 6039       str   r1, [r7, #0]
/// 08000012: 6a41       ldr   r1, [r0, #0x24]      @ the last word of 0x28
/// 08000014: 6079       str   r1, [r7, #4]
/// 08000016: 4805       ldr   r0, =0x1FFFF800
/// 08000018: 6801       ldr   r1, [r0]
/// 0800001a: 60b9       str   r1, [r7, #8]
/// 0800001c: 4804       ldr   r0, =0x1FFF75E0      @ FLASHSIZE_BASE
/// 0800001e: 6801       ldr   r1, [r0]
/// 08000020: 60f9       str   r1, [r7, #12]
/// 08000022: 2101       movs  r1, #1               @ no fault on the way
/// 08000024: 6139       str   r1, [r7, #16]
/// 08000026: e7fe       b     .
/// ```
const INFO_BLOCK_READS: [u8; 52] = [
    0x00, 0x00, 0x03, 0x20, 0x09, 0x00, 0x00, 0x08, 0x4f, 0xf0, 0x00, 0x57, //
    0x06, 0x48, 0x01, 0x68, 0x39, 0x60, 0x41, 0x6a, 0x79, 0x60, 0x05, 0x48, //
    0x01, 0x68, 0xb9, 0x60, 0x04, 0x48, 0x01, 0x68, 0xf9, 0x60, 0x01, 0x21, //
    0x39, 0x61, 0xfe, 0xe7, 0x00, 0x78, 0xff, 0x1f, 0x00, 0xf8, 0xff, 0x1f, //
    0xe0, 0x75, 0xff, 0x1f, //
];

#[test]
fn the_figure_2_option_bytes_and_a_word_read_of_flashsize_answer_a_load() {
    let mut m = boot(&INFO_BLOCK_READS);
    run_ms(&mut m, 1);
    let at = |off: u64| rd(&m, 0x2000_0000 + off);
    assert_eq!(at(16), 1, "every load came back without a fault");
    assert_eq!(at(0), rd(&m, 0x1FF0_0000), "bank 1's first word");
    assert_eq!(at(4), rd(&m, 0x1FF0_0024), "bank 1's last word");
    assert_eq!(at(8), rd(&m, 0x1FF0_1000), "bank 2's first word");
    assert_eq!(at(12) & 0xffff, 0x0800, "FLASH_SIZE: 2048 KiB");
}

/// Issue #163: `SYST_CSR.CLKSOURCE = 0` counts the external reference the
/// RCC feeds SysTick, HCLK / 8 (RM0432 §6.2), and `SYST_CALIB` reads
/// "0x4000 3A97" (§15.2). Out of reset the core runs on the 4 MHz MSI, so
/// a reload of 499 on the reference and one of 3999 on the processor clock
/// are both a millisecond.
///
/// ```text
/// 08000040: 490a       ldr   r1, =0xE000E010      @ SYST_CSR
/// 08000042: 68c8       ldr   r0, [r1, #12]        @ SYST_CALIB
/// 08000044: f04f 5700  mov.w r7, #0x20000000
/// 08000048: 6078       str   r0, [r7, #4]
/// 0800004a: 68b8       ldr   r0, [r7, #8]         @ the reload the test left
/// 0800004c: 6048       str   r0, [r1, #4]         @ SYST_RVR
/// 0800004e: 2000       movs  r0, #0
/// 08000050: 6088       str   r0, [r1, #8]         @ SYST_CVR
/// 08000052: 68f8       ldr   r0, [r7, #12]        @ and the CSR
/// 08000054: 6008       str   r0, [r1]
/// 08000056: bf30   1:  wfi
/// 08000058: e7fd       b     1b
/// 08000060: f04f 5200  mov.w r2, #0x20000000      @ SysTick: count one
/// 08000064: 6813       ldr   r3, [r2]
/// 08000066: 3301       adds  r3, #1
/// 08000068: 6013       str   r3, [r2]
/// 0800006a: 4770       bx    lr
/// ```
const SYSTICK: [u8; 112] = [
    0x00, 0x00, 0x03, 0x20, 0x41, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //
    0x61, 0x00, 0x00, 0x08, 0x0a, 0x49, 0xc8, 0x68, 0x4f, 0xf0, 0x00, 0x57, //
    0x78, 0x60, 0xb8, 0x68, 0x48, 0x60, 0x00, 0x20, 0x88, 0x60, 0xf8, 0x68, //
    0x08, 0x60, 0x30, 0xbf, 0xfd, 0xe7, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //
    0x4f, 0xf0, 0x00, 0x52, 0x13, 0x68, 0x01, 0x33, 0x13, 0x60, 0x70, 0x47, //
    0x10, 0xe0, 0x00, 0xe0, //
];

/// SysTick interrupts in ten milliseconds with `SYST_RVR = rvr` and
/// `SYST_CSR = csr`, and what `SYST_CALIB` read.
fn systick_rate(rvr: u64, csr: u64) -> (u64, u64) {
    let mut m = boot(&SYSTICK);
    wr(&m, 0x2000_0008, rvr);
    wr(&m, 0x2000_000C, csr);
    run_ms(&mut m, 10);
    (rd(&m, 0x2000_0000), rd(&m, 0x2000_0004))
}

#[test]
fn systick_counts_hclk_over_8_with_clksource_clear() {
    let (reference, calib) = systick_rate(499, 0b011);
    assert_eq!(calib, 0x4000_3A97, "SYST_CALIB");
    assert!(
        (9..=10).contains(&reference),
        "CLKSOURCE = 0, a reload of 499: {reference} interrupts in 10 ms"
    );
    let (core, _) = systick_rate(3999, 0b111);
    assert!(
        (9..=10).contains(&core),
        "CLKSOURCE = 1, a reload of 3999: {core} interrupts in 10 ms"
    );
}
