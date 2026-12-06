//! The `stm32h747` and `stm32h757` boards: what the H747 adds to the H743.
//!
//! * The DSI Host answers at `DSI_BASE` 0x50000000 — a hole on an H743, where
//!   the OneKey Pro's bootloader took a BusFault reading `DSI_CR` — behind
//!   `RCC_APB3ENR.DSIEN` (4), and a bare-metal image drives the whole display
//!   path through it: SDRAM on bank 2, a DMA2D fill, the LTDC, the DSI
//!   regulator and PLL, the OTM8009A's DCS set-up and read-ID, and one
//!   adapted-command-mode refresh, whose end raises `DSI_IRQn` 123. The test
//!   reads the picture back off the panel, the route a host takes.
//! * The dual-core blocks as the M7 sees them: `RCC_GCR` and the M4's
//!   `RCC_C2_` gate bank, the SMPS supply configuration in `PWR_CR3`, the
//!   flash's `BCM4`/`BOOT4` option bytes and SYSCFG's mirrors of them, and
//!   HSEM taking a semaphore as `COREID` 3.
//! * The H757's CRYP and HASH, as on the H753.
//! * With `RSEMU_ONEKEY_PRO_BOOTLOADER` naming OneKey's published Pro
//!   bootloader image (the `.signed.bin`, linked at 0x08020000), that image
//!   runs without a fault through its display restart — the DSI Host and the
//!   LTDC the boot stub started, stopped and started again — its GT911
//!   set-up, its eMMC's identification and bus switch, and the mount of a
//!   FAT volume on it, to its secure element on SPI2, which has no model; its
//!   fatal-error screen then takes a tap through the GT911 and restarts the
//!   device. The image is not in the repository and is run as a black box.
//!
//! Every address and bit is `stm32h747xx.h`'s (cmsis-device-h7, Apache-2.0),
//! checked against RM0399 Rev 5; the H757's are `stm32h757xx.h`'s. The
//! Thumb-2 encodings are checked by hand against the ARMv7-M ARM (DDI 0403,
//! A7.7), as `tests/stm32h743_display.rs` does.

#![cfg(feature = "machine-stm32h747")]

use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::arm::v7m::ArmV7m;
use rsemu::dev::lcd::panel::read_frame;
use rsemu::host::display::Scanout as _;
use rsemu::host::display::panel::{PanelScanout, capture};
use rsemu::machine::{Machine, catalog};

/// `RCC_AHB3ENR`: `DMA2DEN` 4, `FMCEN` 12.
const RCC_AHB3ENR: u32 = 0x5802_44d4;
/// `RCC_AHB2ENR`: `CRYPEN` 4, `HASHEN` 5, `RNGEN` 6.
const RCC_AHB2ENR: u32 = 0x5802_44dc;
/// `RCC_AHB4ENR`: `HSEMEN` 25.
const RCC_AHB4ENR: u32 = 0x5802_44e0;
/// `RCC_APB3ENR`: `LTDCEN` 3, `DSIEN` 4.
const RCC_APB3ENR: u32 = 0x5802_44e4;
/// `RCC_APB4ENR`: `SYSCFGEN` 1.
const RCC_APB4ENR: u32 = 0x5802_44f4;
/// `RCC_GCR`, and the M4's `RCC_C2_APB3ENR` (`RCC_C2_BASE` + 0x14).
const RCC_GCR: u32 = 0x5802_44a0;
const RCC_C2_APB3ENR: u32 = 0x5802_45a4;
const PWR_CSR1: u32 = 0x5802_4804;
const PWR_CR3: u32 = 0x5802_480c;
const FLASH_OPTSR_CUR: u32 = 0x5200_201c;
const FLASH_BOOT4_CUR: u32 = 0x5200_2048;
const SYSCFG_UR1: u32 = 0x5800_0704;
const HSEM: u32 = 0x5802_6400;
const DMA2D: u32 = 0x5200_1000;
const LTDC: u32 = 0x5000_1000;
const LTDC_L1: u32 = LTDC + 0x84;
const DSI: u32 = 0x5000_0000;
const FMC: u32 = 0x5200_4000;
/// SDRAM bank 2, `SDNE1`.
const SDRAM: u32 = 0xd000_0000;
/// `NVIC_ISPR3`: external interrupts 96-127.
const NVIC_ISPR3: u32 = 0xe000_e20c;
/// Where the program leaves what it read: the bottom of AXI SRAM.
const OUT: u32 = 0x2400_0000;
/// The top of the DTCM.
const STACK: u32 = 0x2002_0000;
/// Where the program starts, in flash.
const ENTRY: u32 = 0x0800_0100;

/// The panel: 480 × 800, RGB565 in SDRAM.
const W: u32 = 480;
const H: u32 = 800;
const RED: u32 = 0xf800;
const GREEN: u32 = 0x07e0;

/// The boards this file runs on.
fn boards() -> Vec<&'static str> {
    let mut out = vec!["stm32h747"];
    if cfg!(feature = "machine-stm32h757") {
        out.push("stm32h757");
    }
    out
}

/// `MOVW Rd, #imm16` — encoding T3, DDI 0403 A7.7.76.
fn movw(d: u16, imm16: u16) -> [u16; 2] {
    let i = (imm16 >> 11) & 1;
    let imm4 = (imm16 >> 12) & 0xf;
    let imm3 = (imm16 >> 8) & 7;
    let imm8 = imm16 & 0xff;
    [0xf240 | (i << 10) | imm4, (imm3 << 12) | (d << 8) | imm8]
}

/// `MOVT Rd, #imm16` — encoding T1, A7.7.79.
fn movt(d: u16, imm16: u16) -> [u16; 2] {
    let [a, b] = movw(d, imm16);
    [a | 0x0080, b]
}

/// A 32-bit constant into `Rd`: `MOVW` then `MOVT`.
fn mov32(code: &mut Vec<u16>, d: u16, value: u32) {
    code.extend(movw(d, value as u16));
    code.extend(movt(d, (value >> 16) as u16));
}

/// `STR Rt, [Rn, #imm5*4]` — encoding T1, A7.7.158.
fn str_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6000 | ((off / 4) << 6) | (n << 3) | t
}

/// `LDR Rt, [Rn, #imm5*4]` — encoding T1, A7.7.42.
fn ldr_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6800 | ((off / 4) << 6) | (n << 3) | t
}

/// `*addr = value`, through r0 and r1.
fn store(code: &mut Vec<u16>, addr: u32, value: u32) {
    mov32(code, 0, addr);
    mov32(code, 1, value);
    code.push(str_imm(1, 0, 0));
}

/// Spin until bit `bit` of the word at `addr` is set: `ldr r6, [r0]; lsls
/// r6, r6, #(31 - bit); bpl .-4` — `LSLS` (A7.7.67, T1) moves the bit into
/// N, and `BPL` (A7.7.12, T1) loops while it is clear.
fn poll_set(code: &mut Vec<u16>, addr: u32, bit: u16) {
    mov32(code, 0, addr);
    code.push(ldr_imm(6, 0, 0));
    code.push(((31 - bit) << 6) | (6 << 3) | 6);
    code.push(0xd5fc);
}

/// The same, until it is clear: `BMI` instead.
fn poll_clear(code: &mut Vec<u16>, addr: u32, bit: u16) {
    mov32(code, 0, addr);
    code.push(ldr_imm(6, 0, 0));
    code.push(((31 - bit) << 6) | (6 << 3) | 6);
    code.push(0xd4fc);
}

/// `*(OUT + off) = *addr`, through r0, r5 and r7.
fn record(code: &mut Vec<u16>, addr: u32, off: u16) {
    mov32(code, 0, addr);
    code.push(ldr_imm(7, 0, 0));
    mov32(code, 5, OUT);
    code.push(str_imm(7, 5, off));
}

/// A DSI short packet through `GHCR`: data type, and up to two data bytes.
fn dsi_short(code: &mut Vec<u16>, dt: u32, d0: u32, d1: u32) {
    store(code, DSI + 0x6c, dt | (d0 << 8) | (d1 << 16));
}

/// A DCS long write: the payload into `GPDR` a word at a time, least
/// significant byte first, then the header.
fn dcs_long(code: &mut Vec<u16>, bytes: &[u8]) {
    for chunk in bytes.chunks(4) {
        let mut word = [0u8; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        store(code, DSI + 0x70, u32::from_le_bytes(word));
    }
    store(code, DSI + 0x6c, 0x39 | ((bytes.len() as u32) << 8));
}

/// DMA2D register-to-memory: a `w` × `h` rectangle of `color` at `at`, `oor`
/// pixels skipped after each line; then wait for `TCIF` and clear it.
fn fill(code: &mut Vec<u16>, at: u32, oor: u32, w: u32, h: u32, color: u32) {
    for (off, value) in [
        (0x34, 2),                        // OPFCCR: RGB565
        (0x38, color),                    // OCOLR
        (0x3c, at),                       // OMAR
        (0x40, oor),                      // OOR
        (0x44, (w << 16) | h),            // NLR: PL, NL
        (0x00, (3 << 16) | (1 << 9) | 1), // CR: R2M, TCIE, START
    ] {
        store(code, DMA2D + off, value);
    }
    poll_set(code, DMA2D + 0x04, 1); // ISR.TCIF
    store(code, DMA2D + 0x08, 0x3f); // IFCR
}

/// A flash image: the vector table, then `code` at [`ENTRY`].
fn image(code: &[u16]) -> Vec<u8> {
    let offset = (ENTRY - 0x0800_0000) as usize;
    let mut image = vec![0xffu8; offset + code.len() * 2];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY | 1).to_le_bytes());
    for (i, half) in code.iter().enumerate() {
        let at = offset + i * 2;
        image[at..at + 2].copy_from_slice(&half.to_le_bytes());
    }
    image
}

/// The FMC's SDRAM initialisation (RM0399 §23.9.3) on bank 2: a
/// 16-bit, four-bank part with 12 row and 9 column bits, as
/// `tests/stm32h743_display.rs` fits it.
fn sdram_bank2(code: &mut Vec<u16>) {
    for (off, value) in [
        (0x140, (2 << 10) | (1 << 12)),
        (0x144, 0x1 | (0x1 << 2) | (0x1 << 4) | (1 << 6) | (3 << 7)),
        (0x148, 0x0111_6361),
        (0x14c, 0x0111_6361),
        (0x150, 0x8 | 0b001),
        (0x150, 0x8 | 0b010),
        (0x150, 0x8 | 0b011 | (7 << 5)),
        (0x150, 0x8 | 0b100 | (0x230 << 9)),
        (0x154, 0x0603 << 1),
        (0x000, 0x8000_30d2),
    ] {
        store(code, FMC + off, value);
    }
}

/// The DSI Host's regulator, PLL and D-PHY: the regulator, then the PLL
/// (NDIV 125, IDF 2, ODF 1 — 500 Mbit/s a lane off the 8 MHz HSE), then the
/// PHY with two lanes.
fn dsi_up(code: &mut Vec<u16>) {
    store(code, DSI + 0x430, 1 << 24); // WRPCR.REGEN
    poll_set(code, DSI + 0x40c, 12); // WISR.RRS
    store(code, DSI + 0x430, (1 << 24) | (125 << 2) | (2 << 11) | 1);
    poll_set(code, DSI + 0x40c, 8); // WISR.PLLLS
    store(code, DSI + 0xa0, (1 << 1) | (1 << 2)); // PCTLR: DEN, CKE
    store(code, DSI + 0xa4, 1); // PCONFR.NL: two lanes
}

/// The display path, end to end.
fn display_firmware() -> Vec<u8> {
    let mut code: Vec<u16> = Vec::new();
    store(&mut code, RCC_AHB3ENR, (1 << 4) | (1 << 12));
    store(&mut code, RCC_APB3ENR, (1 << 3) | (1 << 4));
    sdram_bank2(&mut code);
    dsi_up(&mut code);
    // Adapted command mode, 24 bits from the LTDC and on the link.
    store(&mut code, DSI + 0x400, 1 | (5 << 1)); // WCFGR: DSIM, COLMUX
    store(&mut code, DSI + 0x10, 5); // LCOLCR.COLC
    store(&mut code, DSI + 0x34, 1); // MCR.CMDM
    store(&mut code, DSI + 0x408, 1 << 1); // WIER.ERIE
    store(&mut code, DSI + 0x04, 1); // CR.EN
    store(&mut code, DSI + 0x404, 1 << 3); // WCR.DSIEN

    // The OTM8009A: command 2 enable, sleep out, 24-bit pixels, the whole
    // glass as the window, display on; then RDID1 back.
    dsi_short(&mut code, 0x15, 0x00, 0x00);
    dcs_long(&mut code, &[0xff, 0x80, 0x09, 0x01]);
    dsi_short(&mut code, 0x05, 0x11, 0); // SLPOUT
    dsi_short(&mut code, 0x15, 0x3a, 0x77); // COLMOD
    dcs_long(&mut code, &[0x2a, 0x00, 0x00, 0x01, 0xdf]); // CASET 0..479
    dcs_long(&mut code, &[0x2b, 0x00, 0x00, 0x03, 0x1f]); // PASET 0..799
    dsi_short(&mut code, 0x05, 0x29, 0); // DISPON
    dsi_short(&mut code, 0x37, 1, 0); // maximum return packet size
    dsi_short(&mut code, 0x06, 0xda, 0); // DCS read, RDID1
    poll_clear(&mut code, DSI + 0x74, 4); // GPSR.PRDFE
    record(&mut code, DSI + 0x70, 4); // GPDR

    // A red frame with a green 100 × 60 rectangle at (40, 100).
    fill(&mut code, SDRAM, 0, W, H, RED);
    fill(
        &mut code,
        SDRAM + (100 * W + 40) * 2,
        W - 100,
        100,
        60,
        GREEN,
    );

    // The LTDC: HSYNC 2, HBP 2, 480 active, HFP 2; VSYNC 1, VBP 1, 800
    // active, VFP 1, as accumulated values.
    for (off, value) in [
        (0x08, 1 << 16),           // SSCR
        (0x0c, (3 << 16) | 1),     // BPCR
        (0x10, (483 << 16) | 801), // AWCR
        (0x14, (485 << 16) | 802), // TWCR
    ] {
        store(&mut code, LTDC + off, value);
    }
    for (off, value) in [
        (0x04, (483 << 16) | 4),               // WHPCR
        (0x08, (801 << 16) | 2),               // WVPCR
        (0x10, 2),                             // PFCR: RGB565
        (0x28, SDRAM),                         // CFBAR
        (0x2c, ((W * 2) << 16) | (W * 2 + 7)), // CFBLR
        (0x30, H),                             // CFBLNR
        (0x00, 1),                             // CR: LEN
    ] {
        store(&mut code, LTDC_L1 + off, value);
    }
    store(&mut code, LTDC + 0x24, 1); // SRCR: IMR
    store(&mut code, LTDC + 0x18, 1); // GCR: LTDCEN

    // One refresh, and the end of it.
    store(&mut code, DSI + 0x404, (1 << 3) | (1 << 2)); // WCR: DSIEN, LTDCEN
    poll_set(&mut code, DSI + 0x40c, 1); // WISR.ERIF
    record(&mut code, DSI + 0x40c, 0);
    record(&mut code, NVIC_ISPR3, 8);
    code.push(0xe7fe); // b .
    image(&code)
}

/// `b .` at the reset vector.
fn idle() -> Vec<u8> {
    image(&[0xe7fe])
}

fn boot(board: &str, image: &[u8], params: &[(&str, &str)]) -> (Machine, Option<PanelScanout>) {
    let entry = catalog::machine(board).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    for (name, value) in params {
        options = options.with_param(*name, (*value).to_string());
    }
    options.realize.media.insert("firmware", image.to_vec());
    capture::install(&mut options).expect("the interception installs");
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"));
    let panel = capture::take(&options.realize.hosts);
    (machine, panel)
}

fn peek(m: &Machine, addr: u32) -> Option<u64> {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .ok()
}

fn rd(m: &Machine, addr: u32) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}"))
}

fn wr(m: &Machine, addr: u32, value: u64) {
    m.space("mem")
        .expect("the memory space")
        .write(u64::from(addr), Width::U32, value, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("write {addr:#x}: {e:?}"));
}

fn run_us(m: &mut Machine, us: u64) {
    m.run_for(GlobalTime::from_nanos(us * 1_000))
        .expect("it runs");
}

#[test]
fn the_dsi_host_answers_at_0x50000000_behind_dsien() {
    for board in boards() {
        let (mut m, _) = boot(board, &idle(), &[]);
        run_us(&mut m, 10);
        assert_eq!(rd(&m, 0x5c00_1000), 0x2003_0450, "{board}: DBGMCU_IDCODE");
        // DSI_CR is readable — the access the OneKey Pro bootloader faulted
        // on, on an H743 — and gated: a write without DSIEN does not take.
        assert_eq!(rd(&m, DSI + 0x04), 0, "{board}: DSI_CR");
        wr(&m, DSI + 0x04, 1);
        assert_eq!(rd(&m, DSI + 0x04), 0, "{board}: DSI_CR without DSIEN");
        wr(&m, RCC_APB3ENR, 1 << 4);
        assert_eq!(rd(&m, DSI), 0x3133_302a, "{board}: DSI_VR");
        wr(&m, DSI + 0x04, 1);
        assert_eq!(rd(&m, DSI + 0x04), 1, "{board}: DSI_CR.EN");
        // The LTDC is still at 0x50001000, gated by its own bit.
        wr(&m, RCC_APB3ENR, (1 << 4) | (1 << 3));
        wr(&m, LTDC + 0x08, 0x0001_0000);
        assert_eq!(rd(&m, LTDC + 0x08), 0x0001_0000, "{board}: LTDC_SSCR");
    }
}

#[test]
fn the_display_path_reaches_the_dsi_panel() {
    let (mut m, panel) = boot("stm32h747", &display_firmware(), &[("sdram2", "8M")]);
    let panel = panel.expect("the board has a screen");
    let info = panel.info();
    assert_eq!(
        (info.width, info.height),
        (W, H),
        "the OTM8009A is the screen"
    );
    m.run_for(GlobalTime::from_nanos(300_000_000))
        .expect("it runs");

    let wisr = peek(&m, OUT).expect("SRAM");
    assert_eq!(wisr & 0x6, 0x2, "WISR: ERIF, not BUSY");
    assert_eq!(wisr & (1 << 8), 1 << 8, "PLLLS");
    assert_eq!(peek(&m, OUT + 4), Some(0x40), "OTM8009A_ID");
    let ispr3 = peek(&m, OUT + 8).expect("SRAM");
    assert_ne!(ispr3 & (1 << (123 - 96)), 0, "DSI_IRQn, 123");

    let frame = read_frame(&**panel.panel());
    let at = |x: usize, y: usize| frame[y][x];
    assert_eq!(at(0, 0), [0xff, 0, 0]);
    assert_eq!(at(40, 100), [0, 0xff, 0]);
    assert_eq!(at(139, 159), [0, 0xff, 0]);
    assert_eq!(at(140, 159), [0xff, 0, 0]);
    assert_eq!(at(479, 799), [0xff, 0, 0]);
}

#[test]
fn the_dual_core_blocks_answer_as_the_m7_sees_them() {
    for board in boards() {
        let (mut m, _) = boot(board, &idle(), &[]);
        run_us(&mut m, 10);
        // The M4 is held: BCM4 clear in the option bytes and their mirror,
        // BCM7 set; the M4 would boot from bank 2.
        let optsr = rd(&m, FLASH_OPTSR_CUR);
        assert_eq!(optsr & (0b11 << 22), 1 << 23, "{board}: BCM7, not BCM4");
        assert_eq!(
            rd(&m, FLASH_BOOT4_CUR),
            0x1000_0810,
            "{board}: BOOT_CM4_ADD0"
        );
        wr(&m, RCC_APB4ENR, 1 << 1);
        assert_eq!(rd(&m, SYSCFG_UR1), 0x0001_0000, "{board}: UR1");
        // RCC_GCR.BOOT_C2 is the M7 releasing it: stored.
        wr(&m, RCC_GCR, 1 << 3);
        assert_eq!(rd(&m, RCC_GCR), 1 << 3, "{board}: RCC_GCR");
        // A peripheral the M7 allocates for the M4 is clocked: DSI_CR takes.
        wr(&m, RCC_C2_APB3ENR, 1 << 4);
        assert_eq!(rd(&m, RCC_APB3ENR), 0, "{board}: the M7's own word");
        wr(&m, DSI + 0x04, 1);
        assert_eq!(
            rd(&m, DSI + 0x04),
            1,
            "{board}: DSI clocked by the M4's bit"
        );
        // The SMPS supply configuration: direct SMPS, then ACTVOSRDY.
        assert_eq!(rd(&m, PWR_CR3) & 0x3f, 0x06, "{board}: SDEN, LDOEN");
        wr(&m, PWR_CR3, 0x4);
        run_us(&mut m, 10);
        assert_eq!(rd(&m, PWR_CR3) & 0x3f, 0x04, "{board}: direct SMPS");
        assert_ne!(rd(&m, PWR_CSR1) & (1 << 13), 0, "{board}: ACTVOSRDY");
        // HSEM, gated by AHB4ENR.HSEMEN: the M7's one-step lock is COREID 3.
        wr(&m, RCC_AHB4ENR, 1 << 25);
        assert_eq!(rd(&m, HSEM + 0x80), 0x8000_0300, "{board}: RLR0");
        assert_eq!(rd(&m, HSEM), 0x8000_0300, "{board}: R0");
        wr(&m, HSEM, 0x0000_0300);
        assert_eq!(rd(&m, HSEM), 0, "{board}: R0 freed");
    }
}

#[test]
fn the_hse_crystal_is_a_parameter() {
    for hse in ["25000000", "8000000"] {
        let (mut m, _) = boot("stm32h747", &idle(), &[("hse", hse)]);
        run_us(&mut m, 10);
        // RCC_CR.HSEON, then HSERDY: the crystal the board fits starts.
        wr(&m, 0x5802_4400, rd(&m, 0x5802_4400) | (1 << 16));
        run_us(&mut m, 10);
        assert_ne!(rd(&m, 0x5802_4400) & (1 << 17), 0, "hse = {hse}: HSERDY");
    }
}

#[test]
fn boot_cm4_gives_the_factory_option_bytes() {
    let (mut m, _) = boot("stm32h747", &idle(), &[("boot-cm4", "true")]);
    run_us(&mut m, 10);
    assert_eq!(rd(&m, FLASH_OPTSR_CUR) & (0b11 << 22), 0b11 << 22);
    wr(&m, RCC_APB4ENR, 1 << 1);
    assert_eq!(rd(&m, SYSCFG_UR1), 0x0001_0001);
}

#[test]
#[cfg(feature = "machine-stm32h757")]
fn the_h757_has_its_hash_and_cryp() {
    const HASH: u32 = 0x4802_1400;
    const CRYP: u32 = 0x4802_1000;
    let (mut m, _) = boot("stm32h757", &idle(), &[]);
    run_us(&mut m, 10);
    wr(&m, RCC_AHB2ENR, (1 << 5) | (1 << 4));
    // CRYP_SR out of reset: the input FIFO empty and not full.
    assert_eq!(rd(&m, CRYP + 0x04) & 0x3, 0x3, "CRYP_SR: IFEM, IFNF");
    // SHA-256("abc"), FIPS 180-4: ALGO = 11, DATATYPE bytes, INIT; NBLW 24.
    wr(&m, HASH, (1 << 18) | (1 << 7) | (0b10 << 4) | (1 << 2));
    wr(&m, HASH + 0x04, 0x0063_6261);
    wr(&m, HASH + 0x08, (1 << 8) | 24);
    run_us(&mut m, 10);
    assert_ne!(rd(&m, HASH + 0x24) & 0x2, 0, "SR.DCIS");
    assert_eq!(rd(&m, 0x4802_1710), 0xba78_16bf, "HASH_DIGEST HR0");
}

// ---------------------------------------------------------------------------
// The OneKey Pro bootloader, as a black box
// ---------------------------------------------------------------------------

/// What OneKey's boardloader leaves for the bootloader on the device, as far
/// as running it shows: SDRAM on bank 2, the RNG running, SysTick at 1 kHz on
/// the 64 MHz HSI, the LTDC timing generator going, and the DSI Host enabled.
/// Then `VTOR`, the stack and the reset vector of the image at `vectors`.
fn boardloader_stand_in(vectors: u32) -> Vec<u8> {
    let mut code: Vec<u16> = Vec::new();
    store(&mut code, RCC_AHB3ENR, 1 << 12);
    sdram_bank2(&mut code);
    store(&mut code, RCC_AHB2ENR, 1 << 6);
    store(&mut code, 0x4802_1800, 1 << 2); // RNG_CR.RNGEN
    store(&mut code, RCC_APB3ENR, (1 << 3) | (1 << 4));
    // HSYNC 2, HBP 34, 480 active, HFP 34; VSYNC 1, VBP 15, 800, VFP 16.
    for (off, value) in [
        (0x08, 1 << 16),
        (0x0c, (35 << 16) | 15),
        (0x10, (515 << 16) | 815),
        (0x14, (549 << 16) | 831),
        (0x18, 1), // GCR.LTDCEN
    ] {
        store(&mut code, LTDC + off, value);
    }
    dsi_up(&mut code);
    store(&mut code, DSI + 0x04, 1); // CR.EN
    store(&mut code, DSI + 0x404, 1 << 3); // WCR.DSIEN
    store(&mut code, 0xe000_e014, 64_000 - 1); // SYST_RVR
    store(&mut code, 0xe000_e018, 0); // SYST_CVR
    store(&mut code, 0xe000_e010, 7); // SYST_CSR: CLKSOURCE, TICKINT, ENABLE
    mov32(&mut code, 0, vectors);
    mov32(&mut code, 1, 0xe000_ed08);
    code.push(str_imm(0, 1, 0)); // VTOR
    code.push(ldr_imm(1, 0, 0));
    code.extend([0xf381, 0x8808]); // MSR MSP, r1 — A7.7.83, T1
    code.push(ldr_imm(1, 0, 4));
    code.push(0x4708); // BX r1 — A7.7.20, T1
    image(&code)
}

/// The board's default eMMC user area, 64 MiB.
const EMMC_BYTES: usize = 64 * 1024 * 1024;

/// A blank FAT16 volume over the whole of a `bytes`-long device, with no
/// partition table (the "super floppy" layout), as Microsoft's FAT
/// specification (*FAT: General Overview of On-Disk Format*, v1.03) lays it
/// out: the BPB in sector 0, two FATs of 128 sectors, a 512-entry root
/// directory, then 2 KiB clusters. 64 MiB is 32 695 clusters, inside FAT16's
/// range.
fn fat16_image(bytes: usize) -> Vec<u8> {
    const SECTOR: usize = 512;
    const FAT_SECTORS: usize = 128;
    let mut img = vec![0u8; bytes];
    let total = (bytes / SECTOR) as u32;
    let bs = &mut img[..SECTOR];
    bs[0..3].copy_from_slice(&[0xeb, 0x3c, 0x90]);
    bs[3..11].copy_from_slice(b"RSEMU   ");
    bs[11..13].copy_from_slice(&(SECTOR as u16).to_le_bytes()); // BPB_BytsPerSec
    bs[13] = 4; // BPB_SecPerClus
    bs[14..16].copy_from_slice(&1u16.to_le_bytes()); // BPB_RsvdSecCnt
    bs[16] = 2; // BPB_NumFATs
    bs[17..19].copy_from_slice(&512u16.to_le_bytes()); // BPB_RootEntCnt
    bs[21] = 0xf8; // BPB_Media
    bs[22..24].copy_from_slice(&(FAT_SECTORS as u16).to_le_bytes()); // BPB_FATSz16
    bs[24..26].copy_from_slice(&63u16.to_le_bytes());
    bs[26..28].copy_from_slice(&255u16.to_le_bytes());
    bs[32..36].copy_from_slice(&total.to_le_bytes()); // BPB_TotSec32
    bs[36] = 0x80;
    bs[38] = 0x29;
    bs[39..43].copy_from_slice(&0x1234_5678u32.to_le_bytes());
    bs[43..54].copy_from_slice(b"NO NAME    ");
    bs[54..62].copy_from_slice(b"FAT16   ");
    bs[510] = 0x55;
    bs[511] = 0xaa;
    for fat in 0..2 {
        let at = SECTOR * (1 + fat * FAT_SECTORS);
        img[at..at + 4].copy_from_slice(&[0xf8, 0xff, 0xff, 0xff]);
    }
    img
}

/// [`fat16_image`] as the one partition of an MBR, starting at sector 2048:
/// the partition entry's type `0x06` (FAT16 over 32 MiB), its first sector
/// and its length (the MBR layout as the FAT specification's §3 assumes it).
fn mbr_fat16_image(bytes: usize) -> Vec<u8> {
    const START: usize = 2048;
    let volume = fat16_image(bytes - START * 512);
    let mut img = vec![0u8; START * 512];
    let entry = &mut img[446..462];
    entry[4] = 0x06;
    entry[8..12].copy_from_slice(&(START as u32).to_le_bytes());
    entry[12..16].copy_from_slice(&((volume.len() / 512) as u32).to_le_bytes());
    img[510] = 0x55;
    img[511] = 0xaa;
    img.extend_from_slice(&volume);
    img
}

#[test]
fn the_onekey_pro_bootloader_mounts_its_emmc_and_restarts_on_a_tap() {
    let Ok(path) = std::env::var("RSEMU_ONEKEY_PRO_BOOTLOADER") else {
        eprintln!("RSEMU_ONEKEY_PRO_BOOTLOADER is not set; skipped");
        return;
    };
    let bootloader = std::fs::read(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    // The signed image's 1 KiB header, then the vector table, at 0x08020000.
    let mut flash = boardloader_stand_in(0x0802_0400);
    flash.resize(0x2_0000, 0xff);
    flash.extend_from_slice(&bootloader);

    let captured: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let kept = Arc::clone(&captured);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    bindings.replace("cpu.arm.v7m", move |props| {
        let cpu = Arc::new(ArmV7m::from_props(props)?);
        kept.push(&cpu);
        Ok(cpu)
    });
    let mut options = rsemu::machine::BuildOptions::new()
        .with_classes(catalog::classes())
        .with_bindings(bindings)
        .with_param("sdram2", "32M".to_string());
    options.realize.media.insert("firmware", flash);
    // The eMMC's user area: a FAT volume where the bootloader mounts its
    // data partition. The device's own is formatted at the factory.
    options
        .realize
        .media
        .insert("emmc", mbr_fat16_image(EMMC_BYTES));
    let registry = catalog::registry().expect("a registry");
    let entry = catalog::machine("stm32h747").expect("the board");
    let mut m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("stm32h747 does not realize: {e}"));
    let cpu = captured.all().remove(0);

    // The bootloader restarts the display path the boardloader left running:
    // the DSI Host stopped (DSI_CR.EN and WCR.DSIEN fall) and the LTDC off,
    // then both back on. DSI_CR is sampled every microsecond for 200 ms.
    let mut seen: Vec<u64> = Vec::new();
    for _ in 0..200_000 {
        m.run_for(GlobalTime::from_nanos(1_000)).expect("it runs");
        let cr = peek(&m, DSI + 0x04).expect("DSI_CR");
        if seen.last() != Some(&cr) {
            seen.push(cr);
        }
        assert!(!cpu.is_locked_up(), "locked up at {:#010x}", cpu.pc());
    }
    assert_eq!(
        seen,
        [0, 1, 0, 1],
        "DSI_CR.EN: reset, stand-in, stop, start"
    );
    assert_eq!(peek(&m, DSI + 0x404), Some(1 << 3), "DSI_WCR.DSIEN");
    assert_eq!(
        peek(&m, LTDC + 0x18).map(|g| g & 1),
        Some(1),
        "LTDC_GCR.LTDCEN"
    );
    for _ in 0..20 {
        m.run_for(GlobalTime::from_nanos(5_000_000))
            .expect("it runs");
        assert!(!cpu.is_locked_up(), "locked up at {:#010x}", cpu.pc());
    }

    // Its GT911 on I2C1 at 0x5D: it read the identity and the configuration,
    // and wrote and committed its own.
    let touch = rsemu::dev::gt911::touch::get(&options.realize.hosts, "touch")
        .expect("a GT911 port")
        .expect("the board's GT911");
    assert_eq!(touch.register(0x8100), 1, "Config_Fresh written");

    // Its eMMC on SDMMC1: identified (CMD1 with a sector-mode OCR, CMD2, the
    // SD card's CMD3 with argument 0, CMD7 to that address), its EXT_CSD
    // read, and switched to an eight-bit DDR bus at high speed.
    let emmc = rsemu::dev::sd::slots::get(&options.realize.hosts, "sd0")
        .expect("the slot")
        .expect("opened")
        .card()
        .expect("the board's eMMC");
    assert!(emmc.is_mmc());
    let ext = emmc.ext_csd().expect("an EXT_CSD");
    assert_eq!(ext[183], 6, "BUS_WIDTH: 8 bits, DDR");
    assert_eq!(ext[185], 1, "HS_TIMING: high speed");

    // With the FAT volume, `emmc_fs_mount` succeeds and the bootloader goes
    // on to its secure element on SPI2 — which has no model — and stops at
    // its fatal-error screen, which polls the touch controller. (Over a
    // blank user area it stops at the mount instead, and SPI2 stays off.)
    for _ in 0..200 {
        m.run_for(GlobalTime::from_nanos(5_000_000))
            .expect("it runs");
        assert!(!cpu.is_locked_up(), "locked up at {:#010x}", cpu.pc());
    }
    assert_eq!(
        peek(&m, 0x4000_3800).map(|c| c & 1),
        Some(1),
        "SPI2_CR1.SPE: the secure element's bus is up"
    );
    assert_eq!(cpu.bus_faults().0, 0, "no bus fault");
    assert_eq!(
        peek(&m, 0x5802_44d0).map(|r| r & (1 << 24)),
        Some(0),
        "no software reset yet"
    );

    // A tap reaches the bootloader through the GT911 — it reads the report
    // and clears the buffer status — and on that screen a tap restarts the
    // device: RCC_RSR.SFT1RSTF.
    touch.press(240, 400);
    m.run_for(GlobalTime::from_nanos(100_000_000))
        .expect("it runs");
    assert_eq!(touch.register(0x814e) & 0x80, 0, "the host read the report");
    touch.release();
    m.run_for(GlobalTime::from_nanos(300_000_000))
        .expect("it runs");
    assert_ne!(
        peek(&m, 0x5802_44d0).map(|r| r & (1 << 24)),
        Some(0),
        "SFT1RSTF: the tap restarted it"
    );
    assert!(!cpu.is_locked_up());
}
