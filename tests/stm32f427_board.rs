//! The `stm32f427` board, end to end.
//!
//! Three claims, each one about the *machine* rather than a device, because
//! each is a fact of the map or the wiring that only a board file can get
//! wrong:
//!
//! * A bare-metal image reads `DBGMCU_IDCODE` and gets the F42x's `0x419`.
//! * SRAM3 answers above SRAM2, in the core's view and in the DMA view, and
//!   the second flash bank answers at 0x08100000.
//! * A store to the FMC's bank 1 with `FMC_A16` low reaches the panel as a
//!   command and one with A16 high as data — on the eight-bit bus the board
//!   defaults to, and on the sixteen-bit one it can be told to use — and the
//!   panel answers `RDDID` back across the same bus.
//!
//! The firmware is assembled here, a handful of Thumb-2 encodings checked by
//! hand against the ARMv7-M ARM (DDI 0403, A7.7), as `tests/stm32f407_board.rs`
//! does.

#![cfg(feature = "machine-stm32f427")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::display::panel::{PanelScanout, capture};
use rsemu::host::display::{PixelFormat, Scanout, Surface};
use rsemu::machine::{Machine, catalog};

/// `DBGMCU_IDCODE`.
const IDCODE: u64 = 0xe004_2000;
/// SRAM3: above SRAM1's 112 KiB and SRAM2's 16 KiB.
const SRAM3: u32 = 0x2002_0000;
/// The second flash bank: sector 12.
const BANK2: u32 = 0x0810_0000;
/// The FMC's register file, and `BCR1` at its bottom.
const FMC_BCR1: u32 = 0xa000_0000;
/// NE1: the panel's command address.
const LCD_CMD: u32 = 0x6000_0000;
/// The same chip select with `FMC_A16` high, on an eight-bit bank.
const LCD_DATA8: u32 = LCD_CMD | (1 << 16);
/// The same on a sixteen-bit bank, where A16 is byte-address bit 17.
const LCD_DATA16: u64 = LCD_CMD as u64 | (1 << 17);

/// `BCR1`: `MBKEN`, `WREN`, an SRAM (`MTYP = 00`), eight bits wide.
const BCR1_SRAM8: u32 = 0x0000_1001;
/// The same, sixteen bits wide (`MWID = 01`).
const BCR1_SRAM16: u64 = 0x0000_1011;

/// What the image leaves at the bottom of bank 2, for the program to find.
const MARKER: u32 = 0x5a5a_f427;

/// The top of SRAM3, which is the top of contiguous SRAM.
const STACK: u32 = 0x2003_0000;
/// Where the program starts.
const ENTRY: u32 = 0x100;

/// ST7789V commands (datasheet ch. 8).
const SLPOUT: u8 = 0x11;
const DISPON: u8 = 0x29;
const COLMOD: u8 = 0x3a;
const RAMWR: u8 = 0x2c;
const RDDID: u8 = 0x04;

// ---------------------------------------------------------------------------
// A very small Thumb-2 assembler
// ---------------------------------------------------------------------------

/// `MOVW Rd, #imm16` — encoding T3, DDI 0403 A7.7.76.
fn movw(d: u16, imm16: u16) -> [u16; 2] {
    let i = (imm16 >> 11) & 1;
    let imm4 = (imm16 >> 12) & 0xf;
    let imm3 = (imm16 >> 8) & 7;
    let imm8 = imm16 & 0xff;
    [0xf240 | (i << 10) | imm4, (imm3 << 12) | (d << 8) | imm8]
}

/// `MOVT Rd, #imm16` — encoding T1, DDI 0403 A7.7.79.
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

/// `STRB Rt, [Rn, #imm5]` — encoding T1, A7.7.160.
fn strb_imm(t: u16, n: u16, off: u16) -> u16 {
    0x7000 | (off << 6) | (n << 3) | t
}

/// `MOVS Rd, #imm8` — encoding T1, A7.7.76.
fn movs(d: u16, imm8: u8) -> u16 {
    0x2000 | (d << 8) | u16::from(imm8)
}

/// The firmware image.
///
/// ```text
///   ldr  IDCODE      -> [SRAM3 + 0]
///   ldr  [0x08100000] -> [SRAM3 + 4]       ; the marker in bank 2
///   str  BCR1 = MBKEN | WREN, SRAM, 8-bit
///   strb SLPOUT, DISPON, COLMOD -> 0x60000000 ; A16 low: commands
///   strb 0x55 -> 0x60010000                   ; A16 high: COLMOD's parameter
///   strb RAMWR -> 0x60000000
///   strb 0xF8, 0x00 -> 0x60010000             ; one red RGB565 pixel
///   b    .
/// ```
fn firmware() -> Vec<u8> {
    let mut code: Vec<u16> = Vec::new();
    mov32(&mut code, 0, IDCODE as u32);
    code.push(ldr_imm(1, 0, 0));
    mov32(&mut code, 2, SRAM3);
    code.push(str_imm(1, 2, 0));
    mov32(&mut code, 0, BANK2);
    code.push(ldr_imm(1, 0, 0));
    code.push(str_imm(1, 2, 4));

    mov32(&mut code, 0, FMC_BCR1);
    mov32(&mut code, 1, BCR1_SRAM8);
    code.push(str_imm(1, 0, 0));

    mov32(&mut code, 0, LCD_CMD);
    mov32(&mut code, 3, LCD_DATA8);
    for (reg, byte) in [
        (0, SLPOUT),
        (0, DISPON),
        (0, COLMOD),
        (3, 0x55),
        (0, RAMWR),
        (3, 0xf8),
        (3, 0x00),
    ] {
        code.push(movs(1, byte));
        code.push(strb_imm(1, reg, 0));
    }
    code.push(0xe7fe); // b .

    let mut image = vec![0u8; (BANK2 - 0x0800_0000) as usize + 4];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY | 1).to_le_bytes());
    let entry = ENTRY as usize;
    for (i, half) in code.iter().enumerate() {
        image[entry + i * 2..entry + i * 2 + 2].copy_from_slice(&half.to_le_bytes());
    }
    let bank2 = (BANK2 - 0x0800_0000) as usize;
    image[bank2..bank2 + 4].copy_from_slice(&MARKER.to_le_bytes());
    image
}

/// Build the board out of the catalog with `params` and the image above, and
/// take a handle on the panel's picture.
fn boot(params: &[(&str, &str)]) -> (Machine, PanelScanout) {
    let entry = catalog::machine("stm32f427").expect("this build ships stm32f427");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    for (name, value) in params {
        options
            .resolve
            .params
            .push((String::from(*name), String::from(*value)));
    }
    options.realize.media.insert("firmware", firmware());
    capture::install(&mut options).expect("the interception installs");
    let registry = catalog::registry().expect("a registry");
    let machine = match rsemu::machine::build(entry.name, entry.source, &registry, &options) {
        Ok(m) => m,
        Err(e) => panic!("the board does not realize: {e}"),
    };
    let picture = capture::take(&options.realize.hosts).expect("the board has a panel");
    (machine, picture)
}

fn read(m: &Machine, space: &str, addr: u64, width: Width) -> u64 {
    m.space(space)
        .expect("the space")
        .read(addr, width, MemAttrs::DEBUG)
        .expect("a mapped address")
}

/// A guest access (not a debug one): what the core or a DMA stream makes.
fn load(m: &Machine, addr: u64, width: Width) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, width, MemAttrs::DEFAULT)
        .expect("a mapped address")
}

fn store(m: &Machine, addr: u64, width: Width, value: u64) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, width, value, MemAttrs::DEFAULT)
        .expect("a mapped address");
}

fn frame(picture: &PanelScanout) -> Surface {
    let info = picture.info();
    let mut surface = Surface::new(PixelFormat::RGB888, info.width, info.height);
    picture.capture(&mut surface);
    surface
}

// ---------------------------------------------------------------------------

#[test]
fn a_bare_metal_image_reads_idcode_0x419_bank_2_and_drives_the_panel() {
    let (mut m, picture) = boot(&[]);
    assert_eq!(m.name(), "stm32f427");
    m.run_for(GlobalTime::from_nanos(1_000_000))
        .expect("it runs");

    // REV_ID revision A over DEV_ID 0x419.
    let idcode = read(&m, "mem", u64::from(SRAM3), Width::U32);
    assert_eq!(idcode & 0xfff, 0x419, "DEV_ID: {idcode:#010x}");
    assert_eq!(idcode, 0x1000_0419);
    assert_eq!(
        read(&m, "mem", u64::from(SRAM3) + 4, Width::U32),
        u64::from(MARKER),
        "the second flash bank answers at 0x08100000"
    );

    // Commands at A16 low, data at A16 high: the panel woke, took 5-6-5 and
    // put one red pixel at the top left of its 240x240 glass.
    let info = picture.info();
    assert_eq!((info.width, info.height), (240, 240));
    let surface = frame(&picture);
    assert_eq!(surface.get(0, 0), Some([0xff, 0, 0]));
    assert_eq!(surface.get(1, 0), Some([0, 0, 0]));
}

#[test]
fn sram3_is_contiguous_and_on_the_bus_matrix_and_ccm_is_not() {
    let (m, _picture) = boot(&[]);
    let mem = m.space("mem").unwrap();
    let dma = m.space("dmabus").unwrap();
    for at in [0x2001_fffc_u64, 0x2002_0000, 0x2002_fffc] {
        mem.write(at, Width::U32, at, MemAttrs::DEBUG).unwrap();
        assert_eq!(dma.read(at, Width::U32, MemAttrs::DEBUG), Ok(at), "{at:#x}");
    }
    assert!(
        mem.read(0x2003_0000, Width::U32, MemAttrs::DEFAULT)
            .is_err(),
        "192 KiB of SRAM and no more"
    );
    assert!(mem.read(0x1000_0000, Width::U32, MemAttrs::DEBUG).is_ok());
    assert!(dma.read(0x1000_0000, Width::U32, MemAttrs::DEBUG).is_err());
}

#[test]
fn rddid_reads_back_across_the_fmc() {
    let (m, _picture) = boot(&[]);
    store(&m, u64::from(FMC_BCR1), Width::U32, u64::from(BCR1_SRAM8));
    store(&m, u64::from(LCD_CMD), Width::U8, u64::from(RDDID));
    let data = u64::from(LCD_DATA8);
    // A debugger's look moves nothing.
    assert_eq!(read(&m, "mem", data, Width::U8), 0x00);
    let id: Vec<u64> = (0..4).map(|_| load(&m, data, Width::U8)).collect();
    assert_eq!(id, [0x00, 0x85, 0x85, 0x52], "dummy read, then ID1-ID3");
}

#[test]
fn a_sixteen_bit_bank_carries_a_whole_pixel_per_cycle() {
    let (m, picture) = boot(&[("lcd-interface", "i8080-16"), ("lcd-dcx-bit", "17")]);
    store(&m, u64::from(FMC_BCR1), Width::U32, BCR1_SRAM16);
    let cmd = |byte: u8| store(&m, u64::from(LCD_CMD), Width::U16, u64::from(byte));
    let data16 = |value: u64| store(&m, LCD_DATA16, Width::U16, value);
    cmd(SLPOUT);
    cmd(DISPON);
    cmd(COLMOD);
    data16(0x55);
    cmd(RAMWR);
    data16(0x07e0); // green
    // A 32-bit store into a sixteen-bit bank is two cycles, lowest address
    // first (RM0090's FMC chapter): two pixels, blue then red.
    store(&m, LCD_DATA16, Width::U32, 0xf800_001f);
    let surface = frame(&picture);
    assert_eq!(surface.get(0, 0), Some([0, 0xff, 0]));
    assert_eq!(surface.get(1, 0), Some([0, 0, 0xff]));
    assert_eq!(surface.get(2, 0), Some([0xff, 0, 0]));
    assert_eq!(surface.get(3, 0), Some([0, 0, 0]));
}

/// Issue #101, items 1 and 2, and issue #94's second bank: the OTP area is
/// blank across its 528 bytes (RM0090 §3.8), the signature carries a seeded
/// UID and a flash size of 2048 KiB (§39), and the option bytes answer for
/// both banks, at 0x1FFFC000 and 0x1FFEC000 (§3.7.1 Tables 15 and 17).
#[test]
fn the_information_block_has_the_otp_the_signature_and_both_option_banks() {
    let (m, _picture) = boot(&[]);
    for addr in (0x1fff_7800..0x1fff_7a10).step_by(4) {
        assert_eq!(load(&m, addr, Width::U32), 0xffff_ffff, "OTP at {addr:#x}");
    }
    assert_eq!(load(&m, 0x1fff_7a22, Width::U16), 0x0800, "FLASHSIZE_BASE");
    let uid: Vec<u64> = (0..3)
        .map(|k| load(&m, 0x1fff_7a10 + 4 * k, Width::U32))
        .collect();
    assert_ne!(uid, vec![0, 0, 0], "UID_BASE: drawn from the seed");
    // `BFB2` clear, "Bits 1:0 0x3: not used"; `SPRMOD` and `DB1M` clear,
    // "Bits 13:12 0x3: not used", no sector protected; bank 2's rows.
    assert_eq!(load(&m, 0x1fff_c000, Width::U16), 0xaaef);
    assert_eq!(load(&m, 0x1fff_c008, Width::U16), 0x3fff);
    assert_eq!(load(&m, 0x1ffe_c000, Width::U16), 0xffff);
    assert_eq!(load(&m, 0x1ffe_c008, Width::U16), 0xffff);
}
