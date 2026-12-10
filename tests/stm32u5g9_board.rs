//! The `stm32u5g9-tz` machine: its memory map, SRAM5/SRAM6 behind MPCBB5/6,
//! the 4 MiB flash, and a frame drawn through the GFXMMU, scanned out by the
//! LTDC and carried by the DSI Host to a panel.
//!
//! The display test's board is the catalog machine with a panel on its DSI
//! link — `replace object dsi` naming an OTM8009A (the F469 Discovery's
//! 480 × 800 module), which is how a board extending `stm32u5g9-tz` puts
//! its own display there. Its bare-metal image boots Secure at `0x0C000000`
//! and:
//!
//! * switches on the DMA2D, the GFXMMU, the LTDC and the DSI Host
//!   (`RCC_AHB1ENR` bits 18/19, `RCC_APB2ENR` bits 26/27, `stm32u5g9xx.h`);
//! * makes SRAM5's first super-block Non-secure and unprivileged in MPCBB5
//!   (`GTZC_MPCBB5_BASE_S` `0x50033800`), since the GFXMMU is a Non-secure,
//!   unprivileged master out of reset;
//! * maps GFXMMU virtual buffer 0 onto SRAM5 (`B0CR` = `0x201A0000`) with
//!   lines 100–159 showing blocks 5–11 — pixels 40–95 in RGB565 — packed one
//!   after the other, and sets `DVR` to two red pixels, so every unmapped
//!   block reads red;
//! * has the DMA2D fill the mapped 56 × 60 rectangle green through the
//!   virtual buffer (`OMAR` `0x24000000 + 100 × 4096 + 80`, `OOR` 1992);
//! * locks the DSI PLL (no regulator on a U5, RM0456 §44.16.7), brings the
//!   panel up over the generic interface, points LTDC layer 1 at the virtual
//!   buffer (pitch 4096) and starts one adapted command mode refresh, then
//!   waits for `WISR.ERIF`.
//!
//! The Thumb-2 encodings are the ones `tests/stm32f469_board.rs` checks by
//! hand against the ARMv7-M ARM (DDI 0403, A7.7).

#![cfg(all(feature = "machine-stm32u5g9-tz", feature = "dev-dsi-panel"))]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::lcd::panel::read_frame;
use rsemu::host::display::panel::{PanelScanout, capture};
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32u5g9-tz";

/// `stm32u5g9-tz` with a panel on the DSI link.
const WITH_PANEL: &str = r#"
include "stm32u5g9-tz.machine"
machine "u5g9-panel" extends "stm32u5g9-tz" {
  replace object dsi "st.dsi" { clock = laneclk, variant = "u5", ltdc = ltdc, panel = lcd }
  object lcd "orise.otm8009a" { }
}
"#;

const RCC_AHB1ENR: u32 = 0x4602_0c88;
const RCC_APB2ENR: u32 = 0x4602_0ca4;
const DMA2D: u32 = 0x4002_b000;
const GFXMMU: u32 = 0x4002_c000;
const LTDC: u32 = 0x4001_6800;
const LTDC_L1: u32 = LTDC + 0x84;
const DSI: u32 = 0x4001_6c00;
/// GTZC1's MPCBB5 at its Secure alias: its configuration is Secure-only.
const MPCBB5_S: u32 = 0x5003_3800;
/// `GFXMMU_VIRTUAL_BUFFER0_BASE_NS`.
const VB0: u32 = 0x2400_0000;
/// SRAM5 and SRAM6, Non-secure aliases.
const SRAM5: u32 = 0x201a_0000;
const SRAM6: u32 = 0x2027_0000;
/// `NVIC_ISPR4`: external interrupts 128-159.
const NVIC_ISPR4: u32 = 0xe000_e210;
/// GTZC1 `TZIC_SR4`.
const TZIC1_SR4: u32 = 0x4003_281c;
/// Results, in SRAM1's Secure alias (Secure out of reset, as the core is).
const OUT: u32 = 0x3000_0000;
const STACK: u32 = 0x3003_0000;
const ENTRY: u32 = 0x0c00_0100;

const W: u32 = 480;
const H: u32 = 800;
const RED: u32 = 0xf800;
const GREEN: u32 = 0x07e0;

fn movw(d: u16, imm16: u16) -> [u16; 2] {
    let i = (imm16 >> 11) & 1;
    let imm4 = (imm16 >> 12) & 0xf;
    let imm3 = (imm16 >> 8) & 7;
    let imm8 = imm16 & 0xff;
    [0xf240 | (i << 10) | imm4, (imm3 << 12) | (d << 8) | imm8]
}

fn movt(d: u16, imm16: u16) -> [u16; 2] {
    let [a, b] = movw(d, imm16);
    [a | 0x0080, b]
}

fn mov32(code: &mut Vec<u16>, d: u16, value: u32) {
    code.extend(movw(d, value as u16));
    code.extend(movt(d, (value >> 16) as u16));
}

fn str_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6000 | ((off / 4) << 6) | (n << 3) | t
}

fn ldr_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6800 | ((off / 4) << 6) | (n << 3) | t
}

fn store(code: &mut Vec<u16>, addr: u32, value: u32) {
    mov32(code, 0, addr);
    mov32(code, 1, value);
    code.push(str_imm(1, 0, 0));
}

/// Spin until bit `bit` (or one below it) of the word at `addr` is set.
fn poll_set(code: &mut Vec<u16>, addr: u32, bit: u16) {
    mov32(code, 0, addr);
    code.push(ldr_imm(6, 0, 0));
    code.push(((31 - bit) << 6) | (6 << 3) | 6);
    code.push(0xd0fc);
}

/// `*(OUT + off) = *addr`.
fn record(code: &mut Vec<u16>, addr: u32, off: u16) {
    mov32(code, 0, addr);
    code.push(ldr_imm(7, 0, 0));
    mov32(code, 5, OUT);
    code.push(str_imm(7, 5, off));
}

fn dsi_short(code: &mut Vec<u16>, dt: u32, d0: u32, d1: u32) {
    store(code, DSI + 0x6c, dt | (d0 << 8) | (d1 << 16));
}

fn dcs_long(code: &mut Vec<u16>, bytes: &[u8]) {
    for chunk in bytes.chunks(4) {
        let mut word = [0u8; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        store(code, DSI + 0x70, u32::from_le_bytes(word));
    }
    store(code, DSI + 0x6c, 0x39 | ((bytes.len() as u32) << 8));
}

fn image(code: &[u16]) -> Vec<u8> {
    let offset = (ENTRY - 0x0c00_0000) as usize;
    let mut image = vec![0u8; offset + code.len() * 2];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY | 1).to_le_bytes());
    for (i, half) in code.iter().enumerate() {
        let at = offset + i * 2;
        image[at..at + 2].copy_from_slice(&half.to_le_bytes());
    }
    image
}

/// The display firmware.
fn display_firmware() -> Vec<u8> {
    let mut code: Vec<u16> = Vec::new();
    store(&mut code, RCC_AHB1ENR, (1 << 18) | (1 << 19));
    store(&mut code, RCC_APB2ENR, (1 << 26) | (1 << 27));

    // SRAM5 super-block 0 (blocks 0-31, 16 KiB): Non-secure, unprivileged.
    store(&mut code, MPCBB5_S + 0x200, 0);
    store(&mut code, MPCBB5_S + 0x100, 0);

    // GFXMMU: buffer 0 on SRAM5, red where nothing is mapped, and lines
    // 100-159 showing blocks 5-11, packed (RM0456 §21.4.2's formula:
    // offset = (blocks already used - first block) x 16).
    store(&mut code, GFXMMU + 0x20, SRAM5);
    store(&mut code, GFXMMU + 0x10, (RED << 16) | RED);
    for (i, line) in (100u32..160).enumerate() {
        let lo = ((i as u32 * 7) * 16).wrapping_sub(5 * 16) & 0x3f_fff0;
        store(
            &mut code,
            GFXMMU + 0x1000 + 8 * line,
            1 | (5 << 8) | (11 << 16),
        );
        store(&mut code, GFXMMU + 0x1004 + 8 * line, lo);
    }

    // DMA2D: the mapped rectangle green, through the virtual buffer.
    for (off, value) in [
        (0x34, 2),                         // OPFCCR: RGB565
        (0x38, GREEN),                     // OCOLR
        (0x3c, VB0 + 100 * 4096 + 40 * 2), // OMAR
        (0x40, 4096 / 2 - 56),             // OOR
        (0x44, (56 << 16) | 60),           // NLR
        (0x00, (3 << 16) | 1),             // CR: R2M, START
    ] {
        store(&mut code, DMA2D + off, value);
    }
    poll_set(&mut code, DMA2D + 0x04, 1); // ISR.TCIF
    store(&mut code, DMA2D + 0x08, 0x3f);

    // DSI: the PLL alone (NDIV 125, IDF 4, ODF 1), the D-PHY, two lanes,
    // adapted command mode at 24 bits.
    store(&mut code, DSI + 0x808, 1 << 6); // BCFGR.PWRUP
    store(
        &mut code,
        DSI + 0x430,
        (125 << 2) | (4 << 11) | (1 << 20) | 1,
    );
    poll_set(&mut code, DSI + 0x40c, 8); // WISR.PLLLS
    store(&mut code, DSI + 0xa0, (1 << 1) | (1 << 2)); // PCTLR: DEN, CKE
    store(&mut code, DSI + 0xa4, 1); // PCONFR.NL
    store(&mut code, DSI + 0x400, 1 | (5 << 1)); // WCFGR: DSIM, COLMUX
    store(&mut code, DSI + 0x10, 5); // LCOLCR
    store(&mut code, DSI + 0x34, 1); // MCR.CMDM
    store(&mut code, DSI + 0x408, 1 << 1); // WIER.ERIE
    store(&mut code, DSI + 0x04, 1); // CR.EN
    store(&mut code, DSI + 0x404, 1 << 3); // WCR.DSIEN

    // The panel: sleep out, 24-bit pixels, the whole glass, display on.
    dsi_short(&mut code, 0x15, 0x00, 0x00);
    dcs_long(&mut code, &[0xff, 0x80, 0x09, 0x01]);
    dsi_short(&mut code, 0x05, 0x11, 0);
    dsi_short(&mut code, 0x15, 0x3a, 0x77);
    dcs_long(&mut code, &[0x2a, 0x00, 0x00, 0x01, 0xdf]);
    dcs_long(&mut code, &[0x2b, 0x00, 0x00, 0x03, 0x1f]);
    dsi_short(&mut code, 0x05, 0x29, 0);
    // RDID1 back: one byte at most, then the DCS read.
    dsi_short(&mut code, 0x37, 1, 0);
    dsi_short(&mut code, 0x06, 0xda, 0);
    record(&mut code, DSI + 0x70, 16);

    // The LTDC: 480 x 800, layer 1 the virtual buffer, a 4096-byte pitch.
    for (off, value) in [
        (0x08, 1 << 16),
        (0x0c, (3 << 16) | 1),
        (0x10, (483 << 16) | 801),
        (0x14, (485 << 16) | 802),
    ] {
        store(&mut code, LTDC + off, value);
    }
    for (off, value) in [
        (0x04, (483 << 16) | 4),
        (0x08, (801 << 16) | 2),
        (0x10, 2),                          // PFCR: RGB565
        (0x28, VB0),                        // CFBAR
        (0x2c, (4096 << 16) | (W * 2 + 7)), // CFBLR: pitch 4096
        (0x30, H),                          // CFBLNR
        (0x00, 1),                          // CR: LEN
    ] {
        store(&mut code, LTDC_L1 + off, value);
    }
    store(&mut code, LTDC + 0x24, 1);
    store(&mut code, LTDC + 0x18, 1);

    store(&mut code, DSI + 0x404, (1 << 3) | (1 << 2)); // WCR: DSIEN, LTDCEN
    poll_set(&mut code, DSI + 0x40c, 1); // WISR.ERIF
    record(&mut code, DSI + 0x40c, 0);
    record(&mut code, NVIC_ISPR4, 4);
    record(&mut code, DSI, 8); // DSI_VR
    store(&mut code, OUT + 12, 0x600d_f00d);
    code.push(0xe7fe);
    image(&code)
}

fn build(name: &str, text: &str, firmware: Vec<u8>) -> (Machine, Option<PanelScanout>) {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", firmware);
    capture::install(&mut options).expect("the interception installs");
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(name, text, &registry, &options)
        .unwrap_or_else(|e| panic!("{name} does not realize: {e}"));
    let panel = capture::take(&options.realize.hosts);
    (machine, panel)
}

fn build_catalog(firmware: Vec<u8>) -> Machine {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    build(entry.name, entry.source, firmware).0
}

fn read(m: &Machine, addr: u32, width: Width, attrs: MemAttrs) -> Option<u64> {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), width, attrs)
        .ok()
}

fn peek(m: &Machine, addr: u32) -> Option<u64> {
    read(m, addr, Width::U32, MemAttrs::DEBUG)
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
fn the_memory_map_has_4_mib_of_flash_sram5_sram6_and_the_u5g9_identity() {
    // A marker at the last 256 KiB of the array: 0x0C3C0000 is the Secure
    // flash address the Safe 7's bootloader names, which only a 4 MiB part
    // has.
    let mut firmware = image(&[0xe7fe]);
    firmware.resize(0x3c_0004, 0xff);
    firmware[0x3c_0000..].copy_from_slice(&0x7e57_ab1eu32.to_le_bytes());
    let m = build_catalog(firmware);
    assert_eq!(peek(&m, 0x0c3c_0000), Some(0x7e57_ab1e));
    assert_eq!(peek(&m, 0x083c_0000), Some(0x7e57_ab1e), "the NS alias");
    assert_eq!(peek(&m, 0x083f_fffc), Some(0xffff_ffff), "the last word");
    assert_eq!(peek(&m, 0x0840_0000), None, "past 4 MiB");
    // FLASH_SIZE in kilobytes, and DBGMCU_IDCODE.DEV_ID (RM0456 §75.12.4).
    assert_eq!(
        read(&m, 0x0bfa_07a0, Width::U16, MemAttrs::DEBUG),
        Some(4096)
    );
    assert_eq!(peek(&m, 0xe004_4000).map(|v| v & 0xfff), Some(0x476));

    // Every SRAM where RM0456 puts it, at both aliases, and nothing past
    // SRAM6.
    for (addr, name) in [
        (0x2000_0000u32, "SRAM1"),
        (0x200b_fffc, "SRAM1's end"),
        (0x200c_0000, "SRAM2"),
        (0x200d_0000, "SRAM3"),
        (0x201a_0000, "SRAM5"),
        (0x2027_0000, "SRAM6"),
        (0x202e_fffc, "SRAM6's end"),
        (0x2800_0000, "SRAM4"),
    ] {
        let space = m.space("mem").unwrap();
        let value = u64::from(addr ^ 0x5a5a_5a5a);
        space
            .write(u64::from(addr), Width::U32, value, MemAttrs::DEBUG)
            .unwrap_or_else(|e| panic!("{name}: {e:?}"));
        assert_eq!(peek(&m, addr), Some(value), "{name}");
        assert_eq!(
            peek(&m, addr + 0x1000_0000),
            Some(value),
            "{name}, Secure alias"
        );
    }
    assert_eq!(peek(&m, 0x202f_0000), None, "past SRAM6");

    // The graphics blocks are behind RCC's gates: DSI_VR reads zero until
    // DSIHOSTEN, and the U5's version after.
    assert_eq!(peek(&m, DSI), Some(0));
    m.space("mem")
        .unwrap()
        .write(
            u64::from(RCC_APB2ENR),
            Width::U32,
            1 << 27,
            MemAttrs::DEFAULT.with_privileged(true),
        )
        .unwrap();
    assert_eq!(peek(&m, DSI), Some(0x3134_312a));
}

#[test]
fn mpcbb5_and_mpcbb6_gate_their_srams_by_security() {
    let mut m = build_catalog(image(&[0xe7fe]));
    m.run_for(GlobalTime::from_nanos(10_000)).expect("it runs");
    let ns = MemAttrs::DEFAULT.with_privileged(true);
    let s = ns.with_secure(true);
    let space = m.space("mem").unwrap();
    for (addr, flag) in [(SRAM5, 1u64 << 30), (SRAM6, 1 << 22)] {
        // Secure and privileged out of reset (RM0456 §5.4.6): a Secure
        // master writes it through the Secure alias ...
        space
            .write(u64::from(addr + 0x1000_0000), Width::U32, 0x1234_5678, s)
            .unwrap();
        assert_eq!(peek(&m, addr), Some(0x1234_5678));
        // ... and a Non-secure one reads zero and raises SRAM5F / SRAM6F.
        assert_eq!(read(&m, addr, Width::U32, ns), Some(0));
        assert_eq!(peek(&m, TZIC1_SR4).map(|v| v & flag), Some(flag));
    }
    // MPCBB5's and MPCBB6's first super-block made Non-secure by a Secure
    // privileged write: the Non-secure master gets in.
    for mpcbb in [MPCBB5_S, MPCBB5_S + 0x400] {
        for reg in [0x200u32, 0x100] {
            space
                .write(u64::from(mpcbb + reg), Width::U32, 0, s)
                .unwrap();
        }
    }
    assert_eq!(read(&m, SRAM5, Width::U32, ns), Some(0x1234_5678));
    assert_eq!(read(&m, SRAM6, Width::U32, ns), Some(0x1234_5678));
    // The next super-block is still Secure.
    assert_eq!(read(&m, SRAM5 + 0x4000, Width::U32, ns), Some(0));
}

#[test]
fn a_frame_drawn_through_the_gfxmmu_reaches_the_dsi_panel() {
    let (mut m, panel) = build("u5g9-panel.machine", WITH_PANEL, display_firmware());
    let panel = panel.expect("the board has a screen");
    m.run_for(GlobalTime::from_nanos(400_000_000))
        .expect("it runs");
    assert_eq!(
        peek(&m, OUT + 12),
        Some(0x600d_f00d),
        "the firmware finished"
    );
    let wisr = peek(&m, OUT).expect("SRAM");
    assert_eq!(wisr & 0x6, 0x2, "WISR: ERIF, not BUSY");
    assert_eq!(wisr & (1 << 8), 1 << 8, "PLLLS");
    assert_eq!(wisr & (1 << 12), 0, "no regulator on a U5");
    let ispr4 = peek(&m, OUT + 4).expect("SRAM");
    assert_ne!(ispr4 & (1 << (137 - 128)), 0, "DSI_IRQn, 137");
    assert_eq!(peek(&m, OUT + 8), Some(0x3134_312a), "DSI_VR");
    // The DMA2D's green landed in SRAM5, packed by the LUT.
    assert_eq!(peek(&m, SRAM5), Some(0x07e0_07e0));
    assert_eq!(peek(&m, SRAM5 + 60 * 112 - 4), Some(0x07e0_07e0));
    assert_eq!(peek(&m, SRAM5 + 60 * 112), Some(0), "nothing past it");

    let frame = read_frame(&**panel.panel());
    let at = |x: usize, y: usize| frame[y][x];
    assert_eq!(at(0, 0), [0xff, 0, 0], "DVR where nothing is mapped");
    assert_eq!(at(40, 100), [0, 0xff, 0]);
    assert_eq!(at(95, 159), [0, 0xff, 0]);
    assert_eq!(at(39, 100), [0xff, 0, 0]);
    assert_eq!(at(96, 159), [0xff, 0, 0]);
    assert_eq!(at(40, 160), [0xff, 0, 0]);
    assert_eq!(at(479, 799), [0xff, 0, 0]);
    let hash = picture_hash(&frame);
    assert_eq!(hash, 0x7bac_a453_3b09_fae5, "the panel's surface hash");

    // A snapshot of the running board restores to the same machine.
    let bytes = m.save().expect("it saves");
    let (mut other, _) = build("u5g9-panel.machine", WITH_PANEL, display_firmware());
    other.load(&bytes).expect("it loads");
    assert_eq!(
        other.state_hash().expect("a hash"),
        m.state_hash().expect("a hash"),
        "an identical state hash"
    );
    m.run_for(GlobalTime::from_nanos(1_000_000))
        .expect("it runs");
    other
        .run_for(GlobalTime::from_nanos(1_000_000))
        .expect("it runs");
    assert_eq!(
        other.state_hash().expect("a hash"),
        m.state_hash().expect("a hash"),
        "and the two run the same"
    );
    assert_eq!(picture_hash(&read_frame(&**panel.panel())), hash);
}

/// `RCC_AHB2ENR1` and `RCC_APB3ENR` (RM0456 §11.8).
const RCC_AHB2ENR1: u32 = 0x4602_0c8c;
const RCC_APB3ENR: u32 = 0x4602_0ca8;
/// `SYSCFG_BASE_S` and `SYSCFG_BASE_NS` (`stm32u5g9xx.h`).
const SYSCFG_S: u32 = 0x5600_0400;
const SYSCFG_NS: u32 = 0x4600_0400;
/// `GPIOJ_BASE_S`.
const GPIOJ_S: u32 = 0x5202_2400;
/// `EXTI_BASE_S`.
const EXTI_S: u32 = 0x5602_2000;

#[test]
fn syscfg_and_gpioj_answer_at_their_secure_aliases() {
    let mut m = build_catalog(image(&[0xe7fe]));
    m.run_for(GlobalTime::from_nanos(10_000)).expect("it runs");
    let s = MemAttrs::DEFAULT.with_secure(true).with_privileged(true);
    let ns = MemAttrs::DEFAULT.with_privileged(true);
    let space = m.space("mem").unwrap();
    let write = |addr: u32, value: u32, attrs: MemAttrs| {
        space
            .write(u64::from(addr), Width::U32, u64::from(value), attrs)
            .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}"));
    };
    let get = |addr: u32, attrs: MemAttrs| read(&m, addr, Width::U32, attrs);

    // SYSCFG is behind RCC_APB3ENR.SYSCFGEN (bit 1): dead until then.
    write(SYSCFG_S, 1, s);
    assert_eq!(get(SYSCFG_S, s), Some(0));
    write(RCC_APB3ENR, 1 << 1, s);
    // The Safe 7's secure monitor's first SYSCFG write: SECCFGR, Secure.
    write(SYSCFG_S, 0b1011, s);
    assert_eq!(get(SYSCFG_S, s), Some(0b1011));
    assert_eq!(get(SYSCFG_NS, ns), Some(0b1011), "readable by anyone");
    write(SYSCFG_NS, 0, ns);
    assert_eq!(
        get(SYSCFG_S, s),
        Some(0b1011),
        "a Non-secure write is ignored"
    );
    // The U5G9's reset values, and the compensation cells ready once enabled
    // (RM0456 §15.3.8).
    assert_eq!(
        get(SYSCFG_S + 0x04, s),
        Some(0x1000_0000),
        "CFGR1.SRAMCACHED"
    );
    assert_eq!(get(SYSCFG_S + 0x1c, s), Some(0x2a));
    write(SYSCFG_S + 0x1c, 0x2a | 0x15, s);
    assert_eq!(get(SYSCFG_S + 0x1c, s), Some(0x73f), "RDY1..RDY3");
    // SYSCFGSEC makes CCCSR Secure-only: RAZ to the Non-secure world.
    assert_eq!(get(SYSCFG_NS + 0x1c, ns), Some(0));

    // GPIOJ, behind RCC_AHB2ENR1.GPIOJEN (bit 9). The monitor's next write
    // is GPIOJ_SECCFGR.
    write(RCC_AHB2ENR1, 1 << 9, s);
    write(GPIOJ_S + 0x30, 0xffff, s);
    assert_eq!(get(GPIOJ_S + 0x30, s), Some(0xffff));
    // PJ0 an output, and EXTI line 0 pointed at port J (9) on its rising
    // edge (RM0456 §22.6: EXTICR1 at +0x60, a byte a line).
    write(EXTI_S + 0x60, 9, s);
    write(EXTI_S, 1, s);
    write(GPIOJ_S, 0xffff_fffd, s);
    write(GPIOJ_S + 0x18, 1, s); // BSRR: PJ0 high
    assert_eq!(get(GPIOJ_S + 0x10, s).map(|v| v & 1), Some(1), "IDR");
    assert_eq!(
        get(EXTI_S + 0x0c, s).map(|v| v & 1),
        Some(1),
        "RPR1: the edge"
    );
    write(GPIOJ_S + 0x18, 1 << 16, s); // and low again
    assert_eq!(get(GPIOJ_S + 0x10, s).map(|v| v & 1), Some(0));
}
