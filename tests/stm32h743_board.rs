//! The `stm32h743` board, end to end, with no corpus.
//!
//! What `cargo test` always proves about the STM32H7 board, with firmware
//! small enough to read beside the bytes:
//!
//! * the board realizes out of the catalog, and its memory map is RM0433's
//!   (§2.3.2): the ITCM at zero, flash at `0x08000000`, the DTCM, AXI SRAM,
//!   SRAM1–4 and the backup SRAM where the header puts them;
//! * a DTCM store and load runs, and code copied into the ITCM runs there;
//! * an image that skips the PWR supply configuration spins on
//!   `PWR_D3CR.VOSRDY` for ever, as the part does (RM0433 §6.4.1), and the
//!   same image with `HAL_PWREx_ConfigSupply`'s write in front of it gets
//!   through;
//! * with the data cache on, a buffer DMA2 writes is stale until `DCIMVAC`
//!   on the incoherent model, and current at once on the coherent one.
//!
//! Every address and bit below is `stm32h743xx.h`'s (cmsis-device-h7,
//! Apache-2.0). The firmware is `arm-none-eabi-as -mcpu=cortex-m7` output
//! with its source alongside.

#![cfg(feature = "machine-stm32h743")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32h743";

const RCC: u64 = 0x5802_4400;
const PWR: u64 = 0x5802_4800;
const AXI: u64 = 0x2400_0000;

/// `b .` at the reset vector: SP = the top of the DTCM, PC = 0x08000008 | 1.
const IDLE: [u8; 10] = [0x00, 0x00, 0x02, 0x20, 0x09, 0x00, 0x00, 0x08, 0xfe, 0xe7];

/// The core's execution engine for this run: the board's default, the
/// interpreter, unless `RSEMU_V7M_ENGINE` names another — which is how every
/// test in this file is run again under `engine = "jit"` and `"jit-host"`,
/// the translated engines that must leave the guest exactly where the
/// interpreter does (`cpu::arm::v7m::engine`).
fn engine_from_env(options: &mut rsemu::machine::BuildOptions) {
    if let Ok(engine) = std::env::var("RSEMU_V7M_ENGINE") {
        options
            .resolve
            .params
            .push((String::from("engine"), engine));
    }
}

fn boot_with(image: &[u8], cache: &str) -> Machine {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_param("cache", cache.to_string());
    engine_from_env(&mut options);
    options.realize.media.insert("firmware", image.to_vec());
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"))
}

fn boot(image: &[u8]) -> Machine {
    boot_with(image, "coherent")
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
fn the_board_realizes_with_the_memory_map_the_header_gives_it() {
    assert!(catalog::machines().iter().any(|e| e.name == BOARD));
    let m = boot(&IDLE);
    // Flash at FLASH_BANK1_BASE, both banks; nothing aliases it at zero.
    assert_eq!(rd(&m, 0x0800_0000), 0x2002_0000);
    assert!(
        try_rd(&m, 0x081F_FFFC).is_some(),
        "bank 2 ends at 0x081FFFFF"
    );
    assert!(try_rd(&m, 0x0820_0000).is_none());
    // Every RAM, at its base and at its last word, and not past it.
    for (base, len) in [
        (0x0000_0000u64, 64u64 << 10), // ITCM
        (0x2000_0000, 128 << 10),      // DTCM
        (0x2400_0000, 512 << 10),      // AXI SRAM
        (0x3000_0000, 128 << 10),      // SRAM1
        (0x3002_0000, 128 << 10),      // SRAM2
        (0x3004_0000, 32 << 10),       // SRAM3
        (0x3800_0000, 64 << 10),       // SRAM4
        (0x3880_0000, 4 << 10),        // backup SRAM
    ] {
        wr(&m, base, 0x1234_5678);
        assert_eq!(rd(&m, base), 0x1234_5678, "{base:#x}");
        assert!(try_rd(&m, base + len - 4).is_some(), "{base:#x} + {len:#x}");
    }
    assert!(try_rd(&m, 0x0001_0000).is_none(), "the ITCM is 64 KiB");
    assert!(try_rd(&m, 0x2002_0000).is_none(), "the DTCM is 128 KiB");
    assert!(try_rd(&m, 0x2408_0000).is_none(), "the AXI SRAM is 512 KiB");
    // The flash size in KiB, at FLASHSIZE_BASE.
    let flash_kb = m
        .space("mem")
        .expect("the memory space")
        .read(0x1FF1_E880, Width::U16, MemAttrs::DEFAULT)
        .expect("FLASHSIZE answers");
    assert_eq!(flash_kb, 2048);
    // DBGMCU_IDCODE: DEV_ID 0x450, revision V.
    assert_eq!(rd(&m, 0x5C00_1000), 0x2003_0450);
    // RCC_CR out of reset: the HSI on and ready, both domains clocked.
    assert_eq!(rd(&m, RCC) & 0xc025, 0xc025);
    // PWR_CSR1: scale 3 applied, ACTVOSRDY clear — Run* mode.
    assert_eq!(rd(&m, PWR + 0x04), 0x4000);
}

/// `tcm.s`:
///
/// ```text
/// reset:  ldr  r0, =0x20000100   ; a DTCM word
///         ldr  r1, =0xc0ffee01
///         str  r1, [r0]
///         ldr  r2, [r0]          ; and back
///         ldr  r3, =0x08000060   ; copy the routine into the ITCM
///         ldr  r4, =0x00000100
///         ldm  r3, {r5, r6}
///         stm  r4, {r5, r6}
///         dsb
///         isb
///         ldr  r3, =0x00000101   ; and call it there
///         blx  r3
///         ldr  r0, =0x24000000   ; what it left, into AXI SRAM
///         stm  r0, {r2, r7}
///         b    .
///         .org 0x60
/// routine:
///         mov  r7, pc            ; where it is running
///         adds r2, r2, #1
///         bx   lr
/// ```
const TCM: [u8; 104] = [
    0x00, 0x00, 0x02, 0x20, 0x09, 0x00, 0x00, 0x08, 0x0b, 0x48, 0x0c, 0x49, 0x01, 0x60, 0x02, 0x68,
    0x0b, 0x4b, 0x4f, 0xf4, 0x80, 0x74, 0x93, 0xe8, 0x60, 0x00, 0x84, 0xe8, 0x60, 0x00, 0xbf, 0xf3,
    0x4f, 0x8f, 0xbf, 0xf3, 0x6f, 0x8f, 0x40, 0xf2, 0x01, 0x13, 0x98, 0x47, 0x4f, 0xf0, 0x10, 0x50,
    0x80, 0xe8, 0x84, 0x00, 0xfe, 0xe7, 0x00, 0x00, 0x00, 0x01, 0x00, 0x20, 0x01, 0xee, 0xff, 0xc0,
    0x60, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x7f, 0x46, 0x01, 0x32, 0x70, 0x47, 0x00, 0xbf,
];

#[test]
fn a_dtcm_store_loads_back_and_code_in_the_itcm_runs() {
    let mut m = boot(&TCM);
    run_ms(&mut m, 1);
    assert_eq!(rd(&m, 0x2000_0100), 0xc0ff_ee01, "the DTCM store");
    // The routine ran: it incremented what the DTCM load returned …
    assert_eq!(rd(&m, AXI), 0xc0ff_ee02);
    // … and read its own PC as 0x104, the ITCM.
    assert_eq!(rd(&m, AXI + 4), 0x104);
}

/// `pwr.s`, assembled twice: without and with `SUPPLY`.
///
/// ```text
/// reset:
/// .ifdef SUPPLY
///         ldr  r0, =0x5802480c   ; PWR_CR3: the LDO, which locks it
///         movs r1, #2
///         str  r1, [r0]
///         ldr  r0, =0x58024804   ; PWR_CSR1
/// 1:      ldr  r1, [r0]
///         lsls r1, r1, #18       ; ACTVOSRDY (13) into the sign
///         bpl  1b
/// .endif
///         ldr  r0, =0x58024818   ; PWR_D3CR: VOS = scale 1
///         mov  r1, #0xc000
///         str  r1, [r0]
/// wait:   ldr  r1, [r0]
///         lsls r1, r1, #18       ; VOSRDY (13)
///         bpl  wait
///         ldr  r0, =0x24000000
///         movs r1, #1
///         str  r1, [r0]
///         b    .
/// ```
const NO_SUPPLY: [u8; 36] = [
    0x00, 0x00, 0x02, 0x20, 0x09, 0x00, 0x00, 0x08, 0x05, 0x48, 0x4f, 0xf4, 0x40, 0x41, 0x01, 0x60,
    0x01, 0x68, 0x89, 0x04, 0xfc, 0xd5, 0x4f, 0xf0, 0x10, 0x50, 0x01, 0x21, 0x01, 0x60, 0xfe, 0xe7,
    0x18, 0x48, 0x02, 0x58,
];
const SUPPLY: [u8; 60] = [
    0x00, 0x00, 0x02, 0x20, 0x09, 0x00, 0x00, 0x08, 0x09, 0x48, 0x02, 0x21, 0x01, 0x60, 0x09, 0x48,
    0x01, 0x68, 0x89, 0x04, 0xfc, 0xd5, 0x08, 0x48, 0x4f, 0xf4, 0x40, 0x41, 0x01, 0x60, 0x01, 0x68,
    0x89, 0x04, 0xfc, 0xd5, 0x4f, 0xf0, 0x10, 0x50, 0x01, 0x21, 0x01, 0x60, 0xfe, 0xe7, 0x00, 0x00,
    0x0c, 0x48, 0x02, 0x58, 0x04, 0x48, 0x02, 0x58, 0x18, 0x48, 0x02, 0x58,
];

#[test]
fn an_image_that_skips_the_supply_configuration_hangs_on_vosrdy() {
    let mut m = boot(&NO_SUPPLY);
    run_ms(&mut m, 5);
    assert_eq!(rd(&m, AXI), 0, "never past the VOSRDY loop");
    assert_eq!(rd(&m, PWR + 0x18), 0xc000, "VOS taken, VOSRDY clear");
    assert_eq!(rd(&m, PWR + 0x04) & (1 << 13), 0, "still Run*");
    assert_eq!(
        rd(&m, PWR + 0x0c) & (1 << 2),
        1 << 2,
        "SCUEN: never written"
    );

    let mut m = boot(&SUPPLY);
    run_ms(&mut m, 5);
    assert_eq!(rd(&m, AXI), 1, "through");
    assert_eq!(rd(&m, PWR + 0x0c) & 0x7, 0b010, "LDO, and locked");
    assert_eq!(
        rd(&m, PWR + 0x04) & 0xe000,
        0xe000,
        "scale 1 applied, ACTVOSRDY"
    );
}

/// `dma.s`:
///
/// ```text
/// reset:  ; SCB_EnableDCache: invalidate every set and way, then CCR.DC
///         ldr  r0, =0xe000ef60   ; DCISW
///         movs r1, #0            ; set
/// 2:      movs r2, #0            ; way
/// 1:      lsls r3, r2, #30
///         orr  r3, r3, r1, lsl #5
///         str  r3, [r0]
///         adds r2, #1
///         cmp  r2, #4
///         bne  1b
///         adds r1, #1
///         cmp  r1, #128
///         bne  2b
///         ldr  r0, =0xe000ed14
///         ldr  r1, [r0]
///         orr  r1, r1, #0x10000
///         str  r1, [r0]
///         dsb
///         isb
///         ldr  r4, =0x24002000   ; the destination, read first: now cached
///         ldr  r5, [r4]
///         ldr  r0, =0x24001000   ; the source, written and cleaned
///         ldr  r1, =0xa5a5a5a5
///         str  r1, [r0]
///         ldr  r2, =0xe000ef68   ; DCCMVAC
///         str  r0, [r2]
///         dsb
///         ldr  r2, =0x580244d8   ; RCC_AHB1ENR.DMA2EN
///         movs r3, #2
///         str  r3, [r2]
///         ldr  r2, =0x40020400   ; DMA2 stream 0, memory to memory
///         str  r0, [r2, #0x18]   ; S0PAR
///         str  r4, [r2, #0x1c]   ; S0M0AR
///         movs r3, #1
///         str  r3, [r2, #0x14]   ; S0NDTR
///         ldr  r3, =0x5681       ; MSIZE/PSIZE 32, MINC, PINC, M2M, EN
///         str  r3, [r2, #0x10]   ; S0CR
/// 3:      ldr  r3, [r2]          ; LISR
///         lsls r3, r3, #26       ; TCIF0 (5)
///         bpl  3b
///         ldr  r6, [r4]          ; the destination, as the cache has it
///         ldr  r2, =0xe000ef5c   ; DCIMVAC
///         str  r4, [r2]
///         dsb
///         ldr  r7, [r4]          ; and after the invalidate
///         ldr  r0, =0x20000200   ; the DTCM is never cached
///         stm  r0, {r5, r6, r7}
///         b    .
/// ```
const DMA: [u8; 156] = [
    0x00, 0x00, 0x02, 0x20, 0x09, 0x00, 0x00, 0x08, 0x1b, 0x48, 0x00, 0x21, 0x00, 0x22, 0x93, 0x07,
    0x43, 0xea, 0x41, 0x13, 0x03, 0x60, 0x01, 0x32, 0x04, 0x2a, 0xf8, 0xd1, 0x01, 0x31, 0x80, 0x29,
    0xf4, 0xd1, 0x16, 0x48, 0x01, 0x68, 0x41, 0xf4, 0x80, 0x31, 0x01, 0x60, 0xbf, 0xf3, 0x4f, 0x8f,
    0xbf, 0xf3, 0x6f, 0x8f, 0x12, 0x4c, 0x25, 0x68, 0x12, 0x48, 0x4f, 0xf0, 0xa5, 0x31, 0x01, 0x60,
    0x11, 0x4a, 0x10, 0x60, 0xbf, 0xf3, 0x4f, 0x8f, 0x10, 0x4a, 0x02, 0x23, 0x13, 0x60, 0x10, 0x4a,
    0x90, 0x61, 0xd4, 0x61, 0x01, 0x23, 0x53, 0x61, 0x45, 0xf2, 0x81, 0x63, 0x13, 0x61, 0x13, 0x68,
    0x9b, 0x06, 0xfc, 0xd5, 0x26, 0x68, 0x0b, 0x4a, 0x14, 0x60, 0xbf, 0xf3, 0x4f, 0x8f, 0x27, 0x68,
    0x09, 0x48, 0x80, 0xe8, 0xe0, 0x00, 0xfe, 0xe7, 0x60, 0xef, 0x00, 0xe0, 0x14, 0xed, 0x00, 0xe0,
    0x00, 0x20, 0x00, 0x24, 0x00, 0x10, 0x00, 0x24, 0x68, 0xef, 0x00, 0xe0, 0xd8, 0x44, 0x02, 0x58,
    0x00, 0x04, 0x02, 0x40, 0x5c, 0xef, 0x00, 0xe0, 0x00, 0x02, 0x00, 0x20,
];

#[test]
fn a_dma_written_buffer_is_stale_until_invalidated_on_the_incoherent_model() {
    let mut m = boot_with(&DMA, "incoherent");
    run_ms(&mut m, 5);
    assert_eq!(rd(&m, AXI + 0x2000), 0xa5a5_a5a5, "DMA2 wrote memory");
    assert_eq!(rd(&m, 0x2000_0200), 0, "the destination before the copy");
    assert_eq!(rd(&m, 0x2000_0204), 0, "stale: the line DMA wrote under");
    assert_eq!(rd(&m, 0x2000_0208), 0xa5a5_a5a5, "after DCIMVAC");
}

#[test]
fn the_coherent_model_shows_the_dma_write_at_once() {
    let mut m = boot_with(&DMA, "coherent");
    run_ms(&mut m, 5);
    assert_eq!(rd(&m, 0x2000_0204), 0xa5a5_a5a5);
    assert_eq!(rd(&m, 0x2000_0208), 0xa5a5_a5a5);
}
