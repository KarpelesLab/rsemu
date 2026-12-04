//! The `stm32h743` board's display path, end to end: SDRAM on the FMC, a
//! DMA2D fill into it, and the LTDC scanning it out to the host's panel.
//!
//! A bare-metal image switches the three blocks' clocks on, runs RM0433
//! §22.9.3's SDRAM initialisation on SDRAM bank 2, has DMA2D fill a red
//! 16 × 8 RGB565 frame buffer at 0xD0000000 and a green square inside it,
//! points LTDC layer 1 at that buffer and enables the controller, then waits
//! for the line interrupt. The test reads the picture back through
//! `host::display::panel` — the route a window or a VNC server takes.
//!
//! Everything checked here is a fact of the board file rather than of the
//! devices: the addresses (`DMA2D_BASE` 0x52001000, `LTDC_BASE` 0x50001000,
//! `FMC_R_BASE` 0x52004000, SDRAM bank 2 at 0xD0000000), the RCC bits
//! (`AHB3ENR.DMA2DEN` 4 and `FMCEN` 12, `APB3ENR.LTDCEN` 3), the interrupt
//! positions (`LTDC_IRQn` 88, `DMA2D_IRQn` 90), the pixel clock and the
//! `sdram2`/`lcd-width`/`lcd-height` parameters. Every address and bit is
//! `stm32h743xx.h`'s (cmsis-device-h7, Apache-2.0), checked against RM0433.
//! The firmware is a handful of Thumb-2 encodings checked by hand against
//! the ARMv7-M ARM (DDI 0403, A7.7), as `tests/stm32f427_dma2d.rs` does.

#![cfg(feature = "machine-stm32h743")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::lcd::panel::read_frame;
use rsemu::host::display::Scanout as _;
use rsemu::host::display::panel::{PanelScanout, capture};
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32h743";

/// `RCC_AHB3ENR`: `DMA2DEN` bit 4, `FMCEN` bit 12.
const RCC_AHB3ENR: u32 = 0x5802_44d4;
/// `RCC_APB3ENR`: `LTDCEN` bit 3.
const RCC_APB3ENR: u32 = 0x5802_44e4;
const DMA2D: u32 = 0x5200_1000;
const LTDC: u32 = 0x5000_1000;
const LTDC_L1: u32 = LTDC + 0x84;
const FMC: u32 = 0x5200_4000;
/// SDRAM bank 2, `SDNE1`.
const SDRAM: u32 = 0xd000_0000;
/// `NVIC_ISPR2`: external interrupts 64-95.
const NVIC_ISPR2: u32 = 0xe000_e208;
/// Where the program leaves what it read: the bottom of AXI SRAM.
const OUT: u32 = 0x2400_0000;
/// The top of the DTCM.
const STACK: u32 = 0x2002_0000;
/// Where the program starts, in flash.
const ENTRY: u32 = 0x0800_0100;

/// The frame buffer: 16 × 8 RGB565, and the panel the same size.
const W: u32 = 16;
const H: u32 = 8;
const RED: u32 = 0xf800;
const GREEN: u32 = 0x07e0;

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

/// Spin until bit 0 or bit 1 of the word at `base + off` is set:
/// `ldr r6, [r0, #off]; lsls r6, r6, #shift; beq .-4`, where `LSLS #31`
/// (A7.7.67, T1) leaves Z clear iff bit 0 was set and `#30` iff bit 1 or 0.
fn poll(code: &mut Vec<u16>, base: u32, off: u16, shift: u16) {
    mov32(code, 0, base);
    code.push(ldr_imm(6, 0, off));
    code.push((shift << 6) | (6 << 3) | 6); // LSLS r6, r6, #shift
    code.push(0xd0fc); // BEQ back to the LDR — A7.7.12 T1
}

/// `*(OUT + off) = *addr`, through r0, r5 and r7.
fn record(code: &mut Vec<u16>, addr: u32, off: u16) {
    mov32(code, 0, addr);
    code.push(ldr_imm(7, 0, 0));
    mov32(code, 5, OUT);
    code.push(str_imm(7, 5, off));
}

/// DMA2D register-to-memory: an `w` × `h` rectangle of `color` at `at`,
/// `oor` pixels skipped after each line. Then wait for `TCIF` and clear it.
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
    poll(code, DMA2D, 0x04, 30); // ISR.TCIF, bit 1
}

/// The firmware image, for flash.
fn firmware() -> Vec<u8> {
    let mut code: Vec<u16> = Vec::new();
    // Clocks: DMA2D and the FMC on AHB3, the LTDC on APB3.
    store(&mut code, RCC_AHB3ENR, (1 << 4) | (1 << 12));
    store(&mut code, RCC_APB3ENR, 1 << 3);

    // RM0433 §22.9.3 on SDRAM bank 2: a 16-bit, four-bank part with 12 row
    // and 9 column bits. SDCLK, RBURST in SDCR1; the geometry in SDCR2 with
    // WP clear; the timings; clock enable, PALL, eight auto-refreshes, load
    // mode register, each to CTB2; the refresh rate; then FMCEN.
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
        store(&mut code, FMC + off, value);
    }

    // DMA2D: a red frame, then a 4 × 4 green square at (2, 2).
    fill(&mut code, SDRAM, 0, W, H, RED);
    record(&mut code, DMA2D + 0x04, 0); // ISR, with TCIF
    store(&mut code, DMA2D + 0x08, 0x3f); // IFCR
    fill(&mut code, SDRAM + (2 * W + 2) * 2, W - 4, 4, 4, GREEN);

    // The LTDC: HSYNC 2, HBP 3, 16 active, HFP 4; VSYNC 1, VBP 2, 8 active,
    // VFP 3 (RM0433 §32.4.1's accumulated values).
    for (off, value) in [
        (0x08, 1 << 16),         // SSCR
        (0x0c, (4 << 16) | 2),   // BPCR: AHBP 4, AVBP 2
        (0x10, (20 << 16) | 10), // AWCR: AAW 20, AAH 10
        (0x14, (24 << 16) | 13), // TWCR
        (0x2c, 0x0000_00ff),     // BCCR: blue, hidden by the layer
        (0x40, 5),               // LIPCR
        (0x34, 1),               // IER: LIE
    ] {
        store(&mut code, LTDC + off, value);
    }
    for (off, value) in [
        (0x04, (20 << 16) | 5),                // WHPCR
        (0x08, (10 << 16) | 3),                // WVPCR
        (0x10, 2),                             // PFCR: RGB565
        (0x28, SDRAM),                         // CFBAR
        (0x2c, ((W * 2) << 16) | (W * 2 + 7)), // CFBLR: pitch, length + 7
        (0x30, H),                             // CFBLNR
        (0x00, 1),                             // CR: LEN
    ] {
        store(&mut code, LTDC_L1 + off, value);
    }
    store(&mut code, LTDC + 0x24, 1); // SRCR: IMR
    store(&mut code, LTDC + 0x18, 1); // GCR: LTDCEN

    // Wait for the line interrupt, then leave NVIC_ISPR2 for the test.
    poll(&mut code, LTDC, 0x38, 31); // ISR.LIF, bit 0
    record(&mut code, NVIC_ISPR2, 4);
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

fn boot(image: &[u8], sdram2: &str) -> (Machine, Option<PanelScanout>) {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut options = catalog::build_options()
        .expect("the catalog agrees with itself")
        .with_param("sdram2", sdram2.to_string())
        .with_param("lcd-width", W.to_string())
        .with_param("lcd-height", H.to_string());
    options.realize.media.insert("firmware", image.to_vec());
    capture::install(&mut options).expect("the interception installs");
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    let panel = capture::take(&options.realize.hosts);
    (machine, panel)
}

fn peek(m: &Machine, addr: u32, width: Width) -> Option<u64> {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), width, MemAttrs::DEBUG)
        .ok()
}

#[test]
fn dma2d_fills_sdram_and_the_ltdc_scans_it_out_to_the_panel() {
    let (mut m, panel) = boot(&firmware(), "8M");
    let panel = panel.expect("the LTDC is the board's panel");
    m.run_for(GlobalTime::from_nanos(2_000_000))
        .expect("it runs");

    // DMA2D: TCIF, and TWIF because LWR resets to zero, so the end of line
    // 0 is the watermark; no TEIF or CEIF. Its interrupt is pending.
    assert_eq!(
        peek(&m, OUT, Width::U32),
        Some((1 << 1) | (1 << 2)),
        "DMA2D_ISR"
    );
    let ispr2 = peek(&m, OUT + 4, Width::U32).expect("AXI SRAM");
    assert_ne!(ispr2 & (1 << (90 - 64)), 0, "DMA2D_IRQn, 90");
    assert_ne!(
        ispr2 & (1 << (88 - 64)),
        0,
        "LTDC_IRQn, 88: the line interrupt"
    );

    // The pixels are in SDRAM, where DMA2D put them.
    assert_eq!(peek(&m, SDRAM, Width::U16), Some(u64::from(RED)));
    assert_eq!(
        peek(&m, SDRAM + (3 * W + 3) * 2, Width::U16),
        Some(u64::from(GREEN))
    );

    // And on the panel, as the host sees it.
    let info = panel.info();
    assert_eq!((info.width, info.height), (W, H));
    assert!(panel.frame_counter() > 0, "frames have been scanned out");
    let frame = read_frame(&**panel.panel());
    for (y, row) in frame.iter().enumerate() {
        for (x, pixel) in row.iter().enumerate() {
            let green = (2..6).contains(&x) && (2..6).contains(&y);
            let want = if green { [0, 0xff, 0] } else { [0xff, 0, 0] };
            assert_eq!(*pixel, want, "pixel ({x}, {y})");
        }
    }

    // The frame rate is the board's: 25 × 14 pixel clocks at 24 MHz.
    let frames = panel.frame_counter();
    m.run_for(GlobalTime::from_nanos(1_000_000))
        .expect("it runs");
    let per_ms = panel.frame_counter() - frames;
    // 24e6 / 350 = 68571 frames a second, so 68 or 69 a millisecond.
    assert!((68..=69).contains(&per_ms), "{per_ms} frames in 1 ms");
}

#[test]
fn the_blocks_answer_only_with_their_clocks_and_sdram_only_once_initialised() {
    // `b .` at the reset vector.
    let idle = {
        let mut image = vec![0u8; 0x102];
        image[0..4].copy_from_slice(&STACK.to_le_bytes());
        image[4..8].copy_from_slice(&(ENTRY | 1).to_le_bytes());
        image[0x100..0x102].copy_from_slice(&0xe7fe_u16.to_le_bytes());
        image
    };
    let (m, panel) = boot(&idle, "0");
    let mem = m.space("mem").unwrap();
    let wr = |addr: u32, value: u32| {
        mem.write(
            u64::from(addr),
            Width::U32,
            u64::from(value),
            MemAttrs::DEFAULT,
        )
        .unwrap();
    };
    // Out of reset neither clock is on: both blocks read zero.
    assert_eq!(
        peek(&m, LTDC + 0x18, Width::U32),
        Some(0),
        "LTDC_GCR, gated"
    );
    assert_eq!(peek(&m, DMA2D + 0x3c, Width::U32), Some(0));
    wr(RCC_APB3ENR, 1 << 3);
    wr(RCC_AHB3ENR, (1 << 4) | (1 << 12));
    assert_eq!(
        peek(&m, LTDC + 0x18, Width::U32),
        Some(0x2220),
        "GCR's reset value"
    );
    wr(DMA2D + 0x3c, 0x1234);
    assert_eq!(peek(&m, DMA2D + 0x3c, Width::U32), Some(0x1234), "OMAR");

    // The SDRAM windows fault: the FMC is disabled, and with FMCEN set a
    // bank nobody has initialised still does.
    assert_eq!(peek(&m, SDRAM, Width::U32), None);
    wr(FMC, 0x8000_30d2);
    assert_eq!(peek(&m, 0xc000_0000, Width::U32), None);
    // Initialised, with nothing fitted on this board: it reads zero.
    wr(
        FMC + 0x144,
        0x1 | (0x1 << 2) | (0x1 << 4) | (1 << 6) | (3 << 7),
    );
    wr(FMC + 0x150, 0x8 | 0b100);
    assert_eq!(peek(&m, SDRAM, Width::U32), Some(0));

    // A panel that is not enabled shows black.
    let panel = panel.expect("the LTDC is the board's panel");
    assert!(
        read_frame(&**panel.panel())
            .iter()
            .flatten()
            .all(|p| *p == [0, 0, 0])
    );
}
