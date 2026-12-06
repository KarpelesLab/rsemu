//! The `stm32f469` board's display path, end to end: SDRAM on the FMC, a
//! DMA2D fill into it, the LTDC scanning it out, the DSI Host carrying the
//! frame to the OTM8009A, and the panel's picture as a host sees it.
//!
//! A bare-metal image switches the four blocks' clocks on, runs the SDRAM
//! initialisation on bank 1, brings up the DSI regulator and PLL, sends the
//! panel its init sequence over the generic interface (the address shift and
//! a manufacturer register, `SLPOUT`, `COLMOD`, `CASET`/`PASET`, `DISPON`),
//! reads its ID back, has DMA2D draw a red 480 × 800 frame with a green and a
//! blue rectangle in it, points LTDC layer 1 at it, and starts one adapted
//! command mode refresh — then waits for the end-of-refresh flag.
//!
//! Every address and bit is `stm32f469xx.h`'s (cmsis-device-f4, Apache-2.0),
//! checked against RM0386: `RCC_AHB1ENR` 0x40023830 (`DMA2DEN` 23),
//! `RCC_AHB3ENR` 0x40023838 (`FMCEN` 0), `RCC_APB2ENR` 0x40023844 (`LTDCEN`
//! 26, `DSIEN` 27), `FMC_R_BASE` 0xA0000000, SDRAM bank 1 at 0xC0000000,
//! `DMA2D_BASE` 0x4002B000, `LTDC_BASE` 0x40016800, `DSI_BASE` 0x40016C00,
//! `DSI_IRQn` 92. The Thumb-2 encodings are checked by hand against the
//! ARMv7-M ARM (DDI 0403, A7.7), as `tests/stm32h743_display.rs` does.

#![cfg(feature = "machine-stm32f469")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::lcd::panel::read_frame;
use rsemu::host::display::Scanout as _;
use rsemu::host::display::panel::{PanelScanout, capture};
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32f469";

const RCC_AHB1ENR: u32 = 0x4002_3830;
const RCC_AHB3ENR: u32 = 0x4002_3838;
const RCC_APB2ENR: u32 = 0x4002_3844;
const DMA2D: u32 = 0x4002_b000;
const LTDC: u32 = 0x4001_6800;
const LTDC_L1: u32 = LTDC + 0x84;
const DSI: u32 = 0x4001_6c00;
const FMC: u32 = 0xa000_0000;
const SDRAM: u32 = 0xc000_0000;
/// `NVIC_ISPR2`: external interrupts 64-95.
const NVIC_ISPR2: u32 = 0xe000_e208;
/// Where the program leaves what it read: the bottom of SRAM1.
const OUT: u32 = 0x2000_0000;
/// The top of SRAM3.
const STACK: u32 = 0x2005_0000;
/// Where the program starts, in flash.
const ENTRY: u32 = 0x0800_0100;

/// The panel, portrait.
const W: u32 = 480;
const H: u32 = 800;
const RED: u32 = 0xf800;
const GREEN: u32 = 0x07e0;
const BLUE: u32 = 0x001f;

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

/// Spin until bit `bit` of the word at `addr` is set, **or any bit below
/// it**: `ldr r6, [r0]; lsls r6, r6, #(31 - bit); beq .-4` (A7.7.67 T1,
/// A7.7.12 T1). Every caller polls a register whose lower bits are clear
/// until the one it waits for is set.
fn poll_set(code: &mut Vec<u16>, addr: u32, bit: u16) {
    mov32(code, 0, addr);
    code.push(ldr_imm(6, 0, 0));
    code.push(((31 - bit) << 6) | (6 << 3) | 6); // LSLS r6, r6, #(31 - bit)
    code.push(0xd0fc); // BEQ back to the LDR
}

/// Spin while bit `bit` of the word at `addr` is set: the bit shifted into
/// N, and `bmi .-4` (A7.7.12 T1, cond MI).
fn poll_clear(code: &mut Vec<u16>, addr: u32, bit: u16) {
    mov32(code, 0, addr);
    code.push(ldr_imm(6, 0, 0));
    code.push(((31 - bit) << 6) | (6 << 3) | 6);
    code.push(0xd4fc); // BMI back to the LDR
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
/// significant byte first, then the header with its word count.
fn dcs_long(code: &mut Vec<u16>, bytes: &[u8]) {
    for chunk in bytes.chunks(4) {
        let mut word = [0u8; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        store(code, DSI + 0x70, u32::from_le_bytes(word));
    }
    store(code, DSI + 0x6c, 0x39 | ((bytes.len() as u32) << 8));
}

/// DMA2D register-to-memory: an `w` × `h` rectangle of `color` at `at`,
/// `oor` pixels skipped after each line, in RGB565; then wait for `TCIF` and
/// clear it.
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

/// The firmware image, for flash. `read_id` is the DCS command whose answer
/// is left at `OUT + 4`.
fn firmware(read_id: u32) -> Vec<u8> {
    let mut code: Vec<u16> = Vec::new();
    // Clocks.
    store(&mut code, RCC_AHB1ENR, 1 << 23);
    store(&mut code, RCC_AHB3ENR, 1);
    store(&mut code, RCC_APB2ENR, (1 << 26) | (1 << 27));

    // SDRAM bank 1: a 32-bit part, 8 column and 12 row bits, four banks, CAS
    // 3, SDCLK = HCLK / 2, read burst; WP clear. Then clock enable, PALL,
    // four auto-refreshes and the mode register, each to CTB1, and the
    // refresh count.
    for (off, value) in [
        (
            0x140,
            (1 << 2) | (2 << 4) | (1 << 6) | (3 << 7) | (2 << 10) | (1 << 12),
        ),
        (0x148, 0x0111_6361),
        (0x150, 0x10 | 0b001),
        (0x150, 0x10 | 0b010),
        (0x150, 0x10 | 0b011 | (3 << 5)),
        (0x150, 0x10 | 0b100 | (0x230 << 9)),
        (0x154, 0x0569 << 1),
    ] {
        store(&mut code, FMC + off, value);
    }

    // DSI: the regulator, then the PLL (NDIV 125, IDF 2, ODF 1 — 500 Mbit/s
    // a lane off the 8 MHz HSE), then the D-PHY and two lanes.
    store(&mut code, DSI + 0x430, 1 << 24); // WRPCR.REGEN
    poll_set(&mut code, DSI + 0x40c, 12); // WISR.RRS
    store(
        &mut code,
        DSI + 0x430,
        (1 << 24) | (125 << 2) | (2 << 11) | 1,
    );
    poll_set(&mut code, DSI + 0x40c, 8); // WISR.PLLLS
    store(&mut code, DSI + 0xa0, (1 << 1) | (1 << 2)); // PCTLR: DEN, CKE
    store(&mut code, DSI + 0xa4, 1); // PCONFR.NL: two lanes
    // Adapted command mode, 24 bits from the LTDC and on the link.
    store(&mut code, DSI + 0x400, 1 | (5 << 1)); // WCFGR: DSIM, COLMUX
    store(&mut code, DSI + 0x10, 5); // LCOLCR.COLC
    store(&mut code, DSI + 0x34, 1); // MCR.CMDM
    store(&mut code, DSI + 0x408, 1 << 1); // WIER.ERIE
    store(&mut code, DSI + 0x04, 1); // CR.EN
    store(&mut code, DSI + 0x404, 1 << 3); // WCR.DSIEN

    // The panel: the address shift and command 2 enable (FF00h), sleep
    // out, 24-bit pixels, the whole glass as the window, display on.
    dsi_short(&mut code, 0x15, 0x00, 0x00);
    dcs_long(&mut code, &[0xff, 0x80, 0x09, 0x01]);
    dsi_short(&mut code, 0x05, 0x11, 0); // SLPOUT
    dsi_short(&mut code, 0x15, 0x3a, 0x77); // COLMOD
    dcs_long(&mut code, &[0x2a, 0x00, 0x00, 0x01, 0xdf]); // CASET 0..479
    dcs_long(&mut code, &[0x2b, 0x00, 0x00, 0x03, 0x1f]); // PASET 0..799
    dsi_short(&mut code, 0x05, 0x29, 0); // DISPON
    // Read an ID back: one byte at most, then a DCS read.
    dsi_short(&mut code, 0x37, 1, 0);
    dsi_short(&mut code, 0x06, read_id, 0);
    poll_clear(&mut code, DSI + 0x74, 4); // GPSR.PRDFE
    record(&mut code, DSI + 0x70, 4); // GPDR

    // DMA2D: a red frame, a green 100 × 60 rectangle at (40, 100) and a
    // blue 200 × 300 one at (240, 400).
    fill(&mut code, SDRAM, 0, W, H, RED);
    fill(
        &mut code,
        SDRAM + (100 * W + 40) * 2,
        W - 100,
        100,
        60,
        GREEN,
    );
    fill(
        &mut code,
        SDRAM + (400 * W + 240) * 2,
        W - 200,
        200,
        300,
        BLUE,
    );

    // The LTDC: HSYNC 2, HBP 2, 480 active, HFP 2; VSYNC 1, VBP 1, 800
    // active, VFP 1.
    for (off, value) in [
        (0x08, 1 << 16),           // SSCR
        (0x0c, (3 << 16) | 1),     // BPCR: AHBP 3, AVBP 1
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
    record(&mut code, NVIC_ISPR2, 8);
    code.push(0xe7fe); // b .

    let offset = (ENTRY - 0x0800_0000) as usize;
    let mut image = vec![0u8; offset + code.len() * 2];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY | 1).to_le_bytes());
    for (i, half) in code.iter().enumerate() {
        let at = offset + i * 2;
        image[at..at + 2].copy_from_slice(&half.to_le_bytes());
    }
    image
}

fn boot(image: &[u8], params: &[(&str, &str)]) -> (Machine, PanelScanout) {
    boot_with_qspi(image, params, None)
}

fn boot_with_qspi(
    image: &[u8],
    params: &[(&str, &str)],
    qspi: Option<&[u8]>,
) -> (Machine, PanelScanout) {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    for (name, value) in params {
        options = options.with_param(*name, (*value).to_string());
    }
    options.realize.media.insert("firmware", image.to_vec());
    if let Some(bytes) = qspi {
        options.realize.media.insert("qspi", bytes.to_vec());
    }
    capture::install(&mut options).expect("the interception installs");
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    let panel = capture::take(&options.realize.hosts).expect("the board has a screen");
    (machine, panel)
}

fn peek(m: &Machine, addr: u32, width: Width) -> Option<u64> {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), width, MemAttrs::DEBUG)
        .ok()
}

/// FNV-1a over the picture's bytes, row by row.
fn picture_hash(rows: &[Vec<[u8; 3]>]) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for byte in rows.iter().flatten().flatten() {
        h = (h ^ u64::from(*byte)).wrapping_mul(0x0100_0000_01b3);
    }
    h
}

#[test]
fn a_dma2d_frame_reaches_the_dsi_panel_through_the_ltdc() {
    let (mut m, panel) = boot(&firmware(0xda), &[]);
    let info = panel.info();
    assert_eq!(
        (info.width, info.height),
        (W, H),
        "the OTM8009A is the screen"
    );
    assert!(
        read_frame(&**panel.panel())
            .iter()
            .flatten()
            .all(|p| *p == [0; 3]),
        "asleep and dark out of reset"
    );
    // The firmware leaves the core and DMA2D on the 16 MHz HSI.
    m.run_for(GlobalTime::from_nanos(300_000_000))
        .expect("it runs");

    // The end of the refresh, with its interrupt pending, and RDID1.
    let wisr = peek(&m, OUT, Width::U32).expect("SRAM");
    assert_eq!(wisr & 0x6, 0x2, "WISR: ERIF, not BUSY");
    assert_eq!(wisr & (1 << 8), 1 << 8, "PLLLS");
    assert_eq!(peek(&m, OUT + 4, Width::U32), Some(0x40), "OTM8009A_ID");
    let ispr2 = peek(&m, OUT + 8, Width::U32).expect("SRAM");
    assert_ne!(ispr2 & (1 << (92 - 64)), 0, "DSI_IRQn, 92");
    assert_ne!(ispr2 & (1 << (90 - 64)), 0, "DMA2D_IRQn, 90");

    let frame = read_frame(&**panel.panel());
    let at = |x: usize, y: usize| frame[y][x];
    assert_eq!(at(0, 0), [0xff, 0, 0]);
    assert_eq!(at(40, 100), [0, 0xff, 0]);
    assert_eq!(at(139, 159), [0, 0xff, 0]);
    assert_eq!(at(140, 159), [0xff, 0, 0]);
    assert_eq!(at(240, 400), [0, 0, 0xff]);
    assert_eq!(at(439, 699), [0, 0, 0xff]);
    assert_eq!(at(479, 799), [0xff, 0, 0]);
    assert_eq!(
        picture_hash(&frame),
        0xa42e_5a48_c315_5145,
        "the panel's surface hash"
    );
}

#[test]
fn the_board_answers_as_an_nt35510_when_its_ids_say_so() {
    let (mut m, _panel) = boot(&firmware(0xdb), &[("lcd-id1", "0"), ("lcd-id2", "0x80")]);
    m.run_for(GlobalTime::from_nanos(30_000_000))
        .expect("it runs");
    assert_eq!(peek(&m, OUT + 4, Width::U32), Some(0x80), "NT35510_ID");
}

#[test]
fn the_snapshot_of_a_running_board_round_trips() {
    let (mut m, _panel) = boot(&firmware(0xda), &[]);
    m.run_for(GlobalTime::from_nanos(5_000_000))
        .expect("it runs");
    let bytes = m.save().expect("a snapshot");
    let (mut restored, _p) = boot(&firmware(0xda), &[]);
    restored.load(&bytes).expect("it loads");
    assert_eq!(restored.save().expect("a snapshot"), bytes);
    m.run_for(GlobalTime::from_nanos(20_000_000))
        .expect("it runs");
    restored
        .run_for(GlobalTime::from_nanos(20_000_000))
        .expect("it runs");
    assert_eq!(
        restored.state_hash().expect("a hash"),
        m.state_hash().expect("a hash")
    );
}

/// `RCC_AHB3ENR.QSPIEN`, bit 1; `QSPI_R_BASE` and `QSPI_BASE`.
const QUADSPI: u32 = 0xa000_1000;
const QSPI_WINDOW: u32 = 0x9000_0000;

#[test]
fn quadspi_reads_the_nor_flash_indirectly_and_memory_mapped() {
    // `b .` at the reset vector: the test drives the registers itself.
    let idle = {
        let mut image = vec![0u8; 0x102];
        image[0..4].copy_from_slice(&STACK.to_le_bytes());
        image[4..8].copy_from_slice(&(ENTRY | 1).to_le_bytes());
        image[0x100..0x102].copy_from_slice(&0xe7fe_u16.to_le_bytes());
        image
    };
    let flash: Vec<u8> = (0..0x2000u32).map(|i| (i * 7 + 3) as u8).collect();
    let (m, _panel) = boot_with_qspi(&idle, &[], Some(&flash));
    let mem = m.space("mem").expect("the memory space");
    let wr = |addr: u32, value: u32| {
        mem.write(
            u64::from(addr),
            Width::U32,
            u64::from(value),
            MemAttrs::DEFAULT,
        )
        .expect("a register write");
    };
    let rd = |addr: u32, width: Width| {
        mem.read(u64::from(addr), width, MemAttrs::DEFAULT)
            .expect("a read")
    };

    // Gated until QSPIEN: the window decodes nothing.
    assert!(
        mem.read(u64::from(QSPI_WINDOW), Width::U32, MemAttrs::DEFAULT)
            .is_err()
    );
    wr(RCC_AHB3ENR, 1 | (1 << 1));
    wr(QUADSPI + 0x04, 23 << 16); // DCR.FSIZE: 2^24 bytes
    wr(QUADSPI, 1); // CR.EN

    // Indirect read of the JEDEC ID: 9Fh on one line, three data bytes. With
    // no address the CCR write starts it.
    wr(QUADSPI + 0x10, 2); // DLR
    wr(QUADSPI + 0x14, (1 << 26) | (1 << 24) | (1 << 8) | 0x9f);
    let id = rd(QUADSPI + 0x20, Width::U32);
    assert_eq!(id & 0xff_ffff, 0x18_ba20, "the N25Q128A's 20h BAh 18h");
    assert_ne!(rd(QUADSPI + 0x08, Width::U32) & (1 << 1), 0, "SR.TCF");
    wr(QUADSPI + 0x0c, 0x1b); // FCR

    // Memory-mapped: 0Bh fast read, 24-bit address, eight dummy clocks, all
    // on one line.
    wr(
        QUADSPI + 0x14,
        (3 << 26) | (1 << 24) | (8 << 18) | (2 << 12) | (1 << 10) | (1 << 8) | 0x0b,
    );
    let word = rd(QSPI_WINDOW + 0x1234, Width::U32);
    let want = u32::from_le_bytes(flash[0x1234..0x1238].try_into().unwrap());
    assert_eq!(word, u64::from(want));
    assert_eq!(rd(QSPI_WINDOW + 0x10, Width::U8), u64::from(flash[0x10]));
    // Past the array the part was given, the erased state.
    assert_eq!(rd(QSPI_WINDOW + 0x10_0000, Width::U8), 0xff);
    // Past FSIZE, a bus error.
    assert!(
        mem.read(
            u64::from(QSPI_WINDOW) + (16 << 20),
            Width::U8,
            MemAttrs::DEFAULT
        )
        .is_err()
    );
}

#[test]
fn quadspi_quad_io_reads_reach_the_n25q128a() {
    // UM1932's part is a Micron N25Q128A: no QE bit, so Quad I/O Fast Read
    // (EBh) is always there, and its dummy clocks come from the volatile
    // configuration register — 10 by default (N25Q128A datasheet, Command
    // Set table note 5), the one quad alternate byte and eight dummy cycles a
    // driver programs. Before the part was modelled as an N25Q every one of
    // these frames was ignored and read all ones.
    let idle = {
        let mut image = vec![0u8; 0x102];
        image[0..4].copy_from_slice(&STACK.to_le_bytes());
        image[4..8].copy_from_slice(&(ENTRY | 1).to_le_bytes());
        image[0x100..0x102].copy_from_slice(&0xe7fe_u16.to_le_bytes());
        image
    };
    let flash: Vec<u8> = (0..0x2000u32).map(|i| (i * 13 + 5) as u8).collect();
    let (m, _panel) = boot_with_qspi(&idle, &[], Some(&flash));
    let mem = m.space("mem").expect("the memory space");
    let wr = |addr: u32, width: Width, value: u32| {
        mem.write(u64::from(addr), width, u64::from(value), MemAttrs::DEFAULT)
            .expect("a register write");
    };
    let rd = |addr: u32, width: Width| {
        mem.read(u64::from(addr), width, MemAttrs::DEFAULT)
            .expect("a read")
    };
    let word_at = |at: usize| u64::from(u32::from_le_bytes(flash[at..at + 4].try_into().unwrap()));
    wr(RCC_AHB3ENR, Width::U32, 1 | (1 << 1));
    wr(QUADSPI + 0x04, Width::U32, 23 << 16); // DCR.FSIZE: 2^24 bytes
    wr(QUADSPI, Width::U32, 1); // CR.EN
    wr(QUADSPI + 0x1c, Width::U32, 0xff); // ABR: the XIP confirmation bit 1

    // CCR fields: FMODE 27:26, DMODE 25:24, DCYC 22:18, ABSIZE 17:16, ABMODE
    // 15:14, ADSIZE 13:12, ADMODE 11:10, IMODE 9:8, INSTRUCTION 7:0.
    let quad_io = |fmode: u32, dcyc: u32| {
        (fmode << 26)
            | (3 << 24)
            | (dcyc << 18)
            | (3 << 14)
            | (2 << 12)
            | (3 << 10)
            | (1 << 8)
            | 0xeb
    };

    // Indirect: EBh, quad address, one quad alternate byte, 8 dummy cycles.
    wr(QUADSPI + 0x10, Width::U32, 7); // DLR: eight bytes
    wr(QUADSPI + 0x14, Width::U32, quad_io(1, 8));
    wr(QUADSPI + 0x18, Width::U32, 0x0420); // AR starts it
    assert_eq!(
        rd(QUADSPI + 0x20, Width::U32),
        word_at(0x420),
        "indirect EBh"
    );
    assert_eq!(rd(QUADSPI + 0x20, Width::U32), word_at(0x424));
    wr(QUADSPI + 0x0c, Width::U32, 0x1b); // FCR

    // Memory-mapped, the same frame.
    wr(QUADSPI + 0x14, Width::U32, quad_io(3, 8));
    assert_eq!(
        rd(QSPI_WINDOW + 0x1234, Width::U32),
        word_at(0x1234),
        "mapped EBh"
    );
    assert_eq!(rd(QSPI_WINDOW + 0x10, Width::U8), u64::from(flash[0x10]));

    // Six dummy clocks through 06h then 81h, and the memory-mapped CCR a
    // driver uses with them (one alternate byte and four dummy cycles,
    // 0x0F10EDEB) reads the array too. Abort leaves memory-mapped mode.
    wr(QUADSPI, Width::U32, 1 | (1 << 1)); // CR.ABORT
    wr(QUADSPI + 0x14, Width::U32, (1 << 8) | 0x06); // WRITE ENABLE
    wr(QUADSPI + 0x0c, Width::U32, 0x1b);
    wr(QUADSPI + 0x10, Width::U32, 0); // one data byte
    wr(QUADSPI + 0x14, Width::U32, (1 << 24) | (1 << 8) | 0x81);
    wr(QUADSPI + 0x20, Width::U8, 0x6b); // VCR: six dummy clocks
    wr(QUADSPI + 0x0c, Width::U32, 0x1b);
    wr(QUADSPI + 0x10, Width::U32, 0);
    wr(
        QUADSPI + 0x14,
        Width::U32,
        (1 << 26) | (1 << 24) | (1 << 8) | 0x85,
    );
    assert_eq!(
        rd(QUADSPI + 0x20, Width::U8),
        0x6b,
        "85h reads the VCR back"
    );
    wr(QUADSPI + 0x0c, Width::U32, 0x1b);
    wr(QUADSPI + 0x14, Width::U32, 0x0f10_edeb);
    assert_eq!(
        rd(QSPI_WINDOW + 0x800, Width::U32),
        word_at(0x800),
        "4 dummy cycles"
    );
}

/// Spin until bit `bit` of the word at `addr` is set, whatever the bits
/// below it: the bit shifted into N, and `bpl .-4` (A7.7.12 T1, cond PL).
fn poll_bit(code: &mut Vec<u16>, addr: u32, bit: u16) {
    mov32(code, 0, addr);
    code.push(ldr_imm(6, 0, 0));
    code.push(((31 - bit) << 6) | (6 << 3) | 6);
    code.push(0xd5fc);
}

/// The flash interface, `FLASH_R_BASE` in `stm32f469xx.h`.
const FLASH_IF: u32 = 0x4002_3c00;
/// `SysTick->CTRL` and `SysTick->LOAD` (DDI 0403 B3.3.2); `VAL` follows.
/// `DMA2_Stream0_BASE`.
const DMA2_S0: u32 = 0x4002_6410;
/// `RCC_BASE`.
const RCC: u32 = 0x4002_3800;
const SYST_CSR: u32 = 0xe000_e010;
const SYST_RVR: u32 = 0xe000_e014;

/// A word program costs the part's program time, not a scheduler round.
///
/// Sixty-four 32-bit programs into erased flash, each followed by the `BSY`
/// poll every driver makes (`ldr; lsls #15; bmi`), then a marker in SRAM.
/// DS11189 (STM32F469xx) "Flash memory programming": a word program at
/// `PSIZE` = x32 is 16 µs typical, so the lot is about a millisecond. Before
/// rsemu#175 the poll only saw the operation end at a round boundary, and
/// on a crystal the core shares each program cost a whole round.
#[test]
fn a_polled_word_program_costs_the_datasheet_program_time() {
    const WORDS: u16 = 64;
    const DONE: u32 = 0x0d0e;
    let mut code: Vec<u16> = Vec::new();
    // 168 MHz off the PLL, as firmware runs (RM0090 §7.3: `HSEON`, then
    // `PLLCFGR` M = 8, N = 336, P = 2, Q = 7 from the HSE, `PLLON`, five wait
    // states, APB1 / 4 and APB2 / 2, and `SW` = PLL).
    store(&mut code, RCC, 1 << 16);
    poll_bit(&mut code, RCC, 17);
    store(&mut code, RCC + 4, 8 | (336 << 6) | (1 << 22) | (7 << 24));
    store(&mut code, RCC, (1 << 16) | (1 << 24));
    poll_bit(&mut code, RCC, 25);
    store(&mut code, FLASH_IF, 5);
    store(&mut code, RCC + 8, 2 | (0b101 << 10) | (0b100 << 13));
    poll_bit(&mut code, RCC + 8, 3); // SWS = PLL
    // A DMA2 stream left armed and waiting for a request that never comes:
    // the controller is a second runnable on the crystal the core runs from,
    // which takes the core's live view of the flash interface away (`RCC_AHB1ENR.DMA2EN`, bit 22;
    // `DMA2_Stream0` `NDTR`, `PAR`, `M0AR`, then `CR.EN`, peripheral to
    // memory).
    store(&mut code, RCC_AHB1ENR, 1 << 22);
    store(&mut code, DMA2_S0 + 0x04, 1);
    store(&mut code, DMA2_S0 + 0x08, 0x4001_1404); // USART6_DR
    store(&mut code, DMA2_S0 + 0x0c, OUT + 0x100);
    store(&mut code, DMA2_S0, 1);
    // SysTick from the core clock, from its top: the cycles the loop takes.
    store(&mut code, SYST_RVR, 0x00ff_ffff);
    store(&mut code, SYST_RVR + 4, 0);
    store(&mut code, SYST_CSR, 0b101); // ENABLE, CLKSOURCE
    mov32(&mut code, 0, FLASH_IF);
    mov32(&mut code, 1, 0x4567_0123);
    code.push(str_imm(1, 0, 4)); // KEYR
    mov32(&mut code, 1, 0xcdef_89ab);
    code.push(str_imm(1, 0, 4));
    mov32(&mut code, 1, 1 | (0b10 << 8)); // CR: PG, PSIZE x32
    code.push(str_imm(1, 0, 0x10));
    mov32(&mut code, 2, 0x080e_0000); // sector 11, erased
    code.push(0x2300); // movs r3, #0
    code.push(0x2400 | WORDS); // movs r4, #WORDS
    // loop:
    code.push(str_imm(3, 2, 0)); // str r3, [r2]
    code.push(0x3204); // adds r2, #4
    code.push(ldr_imm(6, 0, 0x0c)); // ldr r6, [r0, #SR]
    code.push((15 << 6) | (6 << 3) | 6); // lsls r6, r6, #15
    code.push(0xd4fc); // bmi back to the ldr
    code.push(0x3c01); // subs r4, #1
    code.push(0xd1f8); // bne loop
    record(&mut code, SYST_RVR + 4, 4); // CVR
    store(&mut code, OUT, DONE);
    code.push(0xe7fe); // b .

    let offset = (ENTRY - 0x0800_0000) as usize;
    let mut image = vec![0u8; offset + code.len() * 2];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY | 1).to_le_bytes());
    for (i, half) in code.iter().enumerate() {
        image[offset + i * 2..offset + i * 2 + 2].copy_from_slice(&half.to_le_bytes());
    }
    let (mut m, _panel) = boot(&image, &[]);
    m.run_for(GlobalTime::from_nanos(50_000_000))
        .expect("it runs");
    assert_eq!(
        peek(&m, OUT, Width::U32),
        Some(u64::from(DONE)),
        "the loop ended"
    );
    let cvr = peek(&m, OUT + 4, Width::U32).expect("SRAM");
    let us = (0x00ff_ffff - cvr) / 168;
    let tprog = 16 * u64::from(WORDS);
    assert!(
        us >= tprog && us <= tprog + tprog / 4,
        "{WORDS} programs of 16 µs took {us} µs"
    );
    for i in 0..u32::from(WORDS) {
        assert_eq!(peek(&m, 0x080e_0000 + 4 * i, Width::U32), Some(0));
    }
    assert_eq!(
        peek(&m, 0x080e_0000 + 4 * u32::from(WORDS), Width::U32),
        Some(0xffff_ffff)
    );
}
