//! The `stm32f427` board, end to end.
//!
//! Four claims, each one about the *machine* rather than a device, because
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
//! * The blocks issue #105 asked for — USART1/3/6, UART4/5/7/8, SPI1–6,
//!   I2C2/3 and GPIOF–K — answer at their RM0090 Table 1 addresses only once
//!   their RCC clock is on, raise their own Table 62 positions and no
//!   others, and survive a snapshot.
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

/// Build the board out of the catalog with `params` and the image above, and
/// take a handle on the panel's picture.
fn boot(params: &[(&str, &str)]) -> (Machine, PanelScanout) {
    boot_with(params, firmware())
}

/// [`boot`], with `image` as the firmware.
fn boot_with(params: &[(&str, &str)], image: Vec<u8>) -> (Machine, PanelScanout) {
    let entry = catalog::machine("stm32f427").expect("this build ships stm32f427");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    for (name, value) in params {
        options
            .resolve
            .params
            .push((String::from(*name), String::from(*value)));
    }
    engine_from_env(&mut options);
    options.realize.media.insert("firmware", image);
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
    assert_eq!(surface.get(0, 0), Some([0xfb, 0, 0]));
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
    // `RAMCTRL.EPF = 11` (ST7789VW §9.2.1): red and blue take green's low
    // bit as their sixth — 1 for 07E0h, 0 for the other two.
    assert_eq!(surface.get(0, 0), Some([4, 0xff, 4]));
    assert_eq!(surface.get(1, 0), Some([0, 0, 0xfb]));
    assert_eq!(surface.get(2, 0), Some([0xfb, 0, 0]));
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

// ---------------------------------------------------------------------------
// Issue #105: the serial blocks and ports the F407 board does not place
// ---------------------------------------------------------------------------

/// `RCC_AHB1RSTR`, `APB1RSTR`, `APB2RSTR`, `AHB1ENR`, `APB1ENR`, `APB2ENR`
/// (RM0090 §6.3.5, §6.3.8, §6.3.9, §6.3.10, §6.3.13, §6.3.14).
const RCC: u64 = 0x4002_3800;
const AHB1RSTR: u64 = RCC + 0x10;
const APB1RSTR: u64 = RCC + 0x20;
const APB2RSTR: u64 = RCC + 0x24;
const AHB1ENR: u64 = RCC + 0x30;
const APB1ENR: u64 = RCC + 0x40;
const APB2ENR: u64 = RCC + 0x44;

/// One block the issue asked for: where it is, which enable bit clocks it,
/// and a register to prove it — its offset, its reset value, and a value
/// that sticks once the block is clocked.
struct Block {
    name: &'static str,
    base: u64,
    enr: u64,
    bit: u32,
    probe: u64,
    reset: u64,
    value: u64,
}

/// A U(S)ART, probed at `BRR`, which resets to zero (RM0090 §30.6.3).
const fn usart(name: &'static str, base: u64, enr: u64, bit: u32) -> Block {
    Block {
        name,
        base,
        enr,
        bit,
        probe: 0x08,
        reset: 0,
        value: 0x016d,
    }
}

/// An SPI, probed at `CRCPR`, which resets to 7 (§28.5.5).
const fn spi(name: &'static str, base: u64, enr: u64, bit: u32) -> Block {
    Block {
        name,
        base,
        enr,
        bit,
        probe: 0x10,
        reset: 7,
        value: 0x11,
    }
}

/// An I2C, on APB1, probed at `CCR`, which resets to zero (§27.6.8).
const fn i2c(name: &'static str, base: u64, bit: u32) -> Block {
    Block {
        name,
        base,
        enr: APB1ENR,
        bit,
        probe: 0x1c,
        reset: 0,
        value: 0xd2,
    }
}

/// A GPIO port, on AHB1, probed at `ODR`, which resets to zero (§8.4.6).
const fn gpio(name: &'static str, base: u64, bit: u32) -> Block {
    Block {
        name,
        base,
        enr: AHB1ENR,
        bit,
        probe: 0x14,
        reset: 0,
        value: 0xa5a5,
    }
}

/// RM0090 Table 1 for the addresses, §6.3.10/§6.3.13/§6.3.14 for the bits.
const BLOCKS: &[Block] = &[
    usart("USART1", 0x4001_1000, APB2ENR, 4),
    usart("USART3", 0x4000_4800, APB1ENR, 18),
    usart("UART4", 0x4000_4c00, APB1ENR, 19),
    usart("UART5", 0x4000_5000, APB1ENR, 20),
    usart("USART6", 0x4001_1400, APB2ENR, 5),
    usart("UART7", 0x4000_7800, APB1ENR, 30),
    usart("UART8", 0x4000_7c00, APB1ENR, 31),
    spi("SPI1", 0x4001_3000, APB2ENR, 12),
    spi("SPI2", 0x4000_3800, APB1ENR, 14),
    spi("SPI3", 0x4000_3c00, APB1ENR, 15),
    spi("SPI4", 0x4001_3400, APB2ENR, 13),
    spi("SPI5", 0x4001_5000, APB2ENR, 20),
    spi("SPI6", 0x4001_5400, APB2ENR, 21),
    i2c("I2C2", 0x4000_5800, 22),
    i2c("I2C3", 0x4000_5c00, 23),
    gpio("GPIOF", 0x4002_1400, 5),
    gpio("GPIOG", 0x4002_1800, 6),
    gpio("GPIOI", 0x4002_2000, 8),
    gpio("GPIOJ", 0x4002_2400, 9),
    gpio("GPIOK", 0x4002_2800, 10),
];

/// The `RSTR` that pairs with an `ENR`: the same bit, 0x20 lower.
const fn rstr(enr: u64) -> u64 {
    match enr {
        AHB1ENR => AHB1RSTR,
        APB1ENR => APB1RSTR,
        _ => APB2RSTR,
    }
}

fn set_bits(m: &Machine, reg: u64, bits: u64) {
    let now = load(m, reg, Width::U32);
    store(m, reg, Width::U32, now | bits);
}

fn clear_bits(m: &Machine, reg: u64, bits: u64) {
    let now = load(m, reg, Width::U32);
    store(m, reg, Width::U32, now & !bits);
}

/// Issue #105: every block answers at its Table 1 address — none of them is
/// a bus fault, which is what the OneKey bootloader met first — reads zero
/// and drops writes until its `xxENR` bit is set, and goes back to its reset
/// values when its `xxRSTR` bit is pulsed.
#[test]
fn every_new_block_is_placed_and_deaf_until_rcc_clocks_it() {
    let (m, _picture) = boot(&[]);
    for b in BLOCKS {
        let reg = b.base + b.probe;
        let bit = 1u64 << b.bit;
        store(&m, reg, Width::U32, b.value);
        assert_eq!(
            load(&m, reg, Width::U32),
            0,
            "{}: gated, it reads zero",
            b.name
        );

        set_bits(&m, b.enr, bit);
        assert_eq!(
            load(&m, reg, Width::U32),
            b.reset,
            "{}: the gated write was lost",
            b.name
        );
        store(&m, reg, Width::U32, b.value);
        assert_eq!(
            load(&m, reg, Width::U32),
            b.value,
            "{}: clocked, it sticks",
            b.name
        );

        set_bits(&m, rstr(b.enr), bit);
        clear_bits(&m, rstr(b.enr), bit);
        assert_eq!(
            load(&m, reg, Width::U32),
            b.reset,
            "{}: RSTR resets it",
            b.name
        );
    }
    // A U(S)ART's `SR` comes up `TXE | TC` and an SPI's `TXE` (§30.6.1,
    // §28.5.3): the right class is behind each address.
    assert_eq!(load(&m, 0x4001_1000, Width::U32), 0xc0, "USART1_SR");
    assert_eq!(load(&m, 0x4001_3008, Width::U32), 0x02, "SPI1_SR");
    // The store that found the missing port.
    store(&m, 0x4002_2018, Width::U32, 1 << 3);
    assert_eq!(
        load(&m, 0x4002_2014, Width::U32),
        1 << 3,
        "GPIOI_BSRR sets ODR3"
    );
}

/// `NVIC_ISPR0`: the first of the three words of pending bits.
const NVIC_ISPR0: u32 = 0xe000_e200;
/// Where the watching firmware copies them: SRAM3, clear of anything else.
const PENDING: u32 = SRAM3 + 0x100;

/// A firmware that does nothing but copy `NVIC_ISPR0`–`ISPR2` to [`PENDING`]
/// for ever, so the test drives the peripherals from outside and reads the
/// core's own record of which positions went pending. Nothing is enabled in
/// `ISER`, so nothing is taken; a pending bit latches anyway (DDI 0403
/// B3.4).
///
/// ```text
///   r0 = NVIC_ISPR0 ; r2 = PENDING
/// loop:
///   ldr r1, [r0, #0] ; str r1, [r2, #0]
///   ldr r1, [r0, #4] ; str r1, [r2, #4]
///   ldr r1, [r0, #8] ; str r1, [r2, #8]
///   b loop
/// ```
fn watcher() -> Vec<u8> {
    let mut code: Vec<u16> = Vec::new();
    mov32(&mut code, 0, NVIC_ISPR0);
    mov32(&mut code, 2, PENDING);
    for off in [0, 4, 8] {
        code.push(ldr_imm(1, 0, off));
        code.push(str_imm(1, 2, off));
    }
    // B loop — A7.7.12 T2: back sixteen bytes from the branch's PC, which is
    // its own address plus four.
    code.push(0xe7f8);

    let mut image = vec![0u8; ENTRY as usize + code.len() * 2];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY | 1).to_le_bytes());
    for (i, half) in code.iter().enumerate() {
        let at = ENTRY as usize + i * 2;
        image[at..at + 2].copy_from_slice(&half.to_le_bytes());
    }
    image
}

/// The positions pending, as the firmware last copied them.
fn pending(m: &Machine) -> Vec<u32> {
    let mut out = Vec::new();
    for word in 0..3u32 {
        let bits = read(m, "mem", u64::from(PENDING + 4 * word), Width::U32);
        for bit in 0..32 {
            if bits & (1 << bit) != 0 {
                out.push(word * 32 + bit);
            }
        }
    }
    out
}

/// Run `ms` milliseconds of virtual time. Whole milliseconds, because a run
/// stops on the machine's scheduling rounds (`Machine::run_for`).
fn run_ms(m: &mut Machine, ms: u64) {
    m.run_for(GlobalTime::from_nanos(ms * 1_000_000))
        .expect("it runs");
}

/// Clock every block the issue added.
fn clock_everything(m: &Machine) {
    for b in BLOCKS {
        set_bits(m, b.enr, 1 << b.bit);
    }
}

/// Start an I2C v1 master on its empty bus: 42 MHz `FREQ`, 100 kHz `CCR`,
/// both interrupt enables, then `START`. `SB` raises `I2Cx_EV`.
fn i2c_start(m: &Machine, base: u64) {
    store(m, base + 0x04, Width::U32, (1 << 9) | (1 << 8) | 42); // CR2
    store(m, base + 0x1c, Width::U32, 210); // CCR
    store(m, base, Width::U32, 1); // CR1.PE
    store(m, base, Width::U32, 1 | (1 << 8)); // CR1.START
}

/// Issue #105: each block's interrupt reaches **its** RM0090 Table 62
/// position and no other. The U(S)ARTs and SPIs raise theirs on `TXE`, set
/// out of reset; the I2Cs raise `EV` on a START and `ER` on the NACK an
/// empty bus answers their address with — the I2C round trip: a START, an
/// address byte clocked out, and no acknowledge.
#[test]
fn each_new_block_raises_its_own_table_62_position() {
    const I2C2: u64 = 0x4000_5800;
    const I2C3: u64 = 0x4000_5c00;
    let (mut m, _picture) = boot_with(&[], watcher());
    clock_everything(&m);
    run_ms(&mut m, 2);
    assert_eq!(pending(&m), Vec::<u32>::new(), "nothing is pending yet");

    // `CR1.UE | CR1.TXEIE` (§30.6.4).
    for base in [
        0x4001_1000,
        0x4000_4800,
        0x4000_4c00,
        0x4000_5000,
        0x4001_1400,
        0x4000_7800,
        0x4000_7c00,
    ] {
        store(&m, base + 0x0c, Width::U32, (1 << 13) | (1 << 7));
    }
    // `CR2.TXEIE` (§28.5.2).
    for base in [
        0x4001_3000,
        0x4000_3800,
        0x4000_3c00,
        0x4001_3400,
        0x4001_5000,
        0x4001_5400,
    ] {
        store(&m, base + 0x04, Width::U32, 1 << 7);
    }
    i2c_start(&m, I2C2);
    i2c_start(&m, I2C3);
    run_ms(&mut m, 2);
    for base in [I2C2, I2C3] {
        let sr1 = load(&m, base + 0x14, Width::U32);
        assert_eq!(sr1 & 1, 1, "SB after START: {sr1:#x}");
        // EV5: `SR1` read, then the address into `DR` — a write to 0x50.
        store(&m, base + 0x10, Width::U32, 0xa0);
    }
    run_ms(&mut m, 2);
    for base in [I2C2, I2C3] {
        let sr1 = load(&m, base + 0x14, Width::U32);
        assert_ne!(sr1 & (1 << 10), 0, "AF: nobody answers 0x50: {sr1:#x}");
        store(&m, base, Width::U32, 1 | (1 << 9)); // CR1.STOP
    }
    run_ms(&mut m, 2);

    assert_eq!(
        pending(&m),
        [
            33, 34, 35, 36, 37, 39, 51, 52, 53, 71, 72, 73, 82, 83, 84, 85, 86
        ],
        "I2C2_EV/ER, SPI1, SPI2, USART1, USART3, SPI3, UART4, UART5, USART6, \
         I2C3_EV/ER, UART7, UART8, SPI4, SPI5, SPI6"
    );
}

/// An SPI round trip on SPI1, the block the OneKey bootloader touches
/// first: a one-byte master transfer runs to its end — `RXNE` up, `BSY`
/// down — against the MISO nothing on this board drives, and reading `DR`
/// takes `RXNE` back down (RM0090 §28.3.3).
#[test]
fn spi1_completes_a_master_transfer() {
    const SPI1: u64 = 0x4001_3000;
    let (mut m, _picture) = boot_with(&[], watcher());
    set_bits(&m, APB2ENR, 1 << 12);
    // MSTR, BR = fPCLK/256, SPE, and SSM | SSI so NSS does not fault it.
    store(
        &m,
        SPI1,
        Width::U32,
        (1 << 2) | (7 << 3) | (1 << 6) | (1 << 9) | (1 << 8),
    );
    store(&m, SPI1 + 0x0c, Width::U32, 0xa5);
    run_ms(&mut m, 2);
    let sr = load(&m, SPI1 + 0x08, Width::U32);
    assert_eq!(sr & 0x83, 0x03, "RXNE and TXE, not BSY: {sr:#x}");
    let _ = load(&m, SPI1 + 0x0c, Width::U32);
    assert_eq!(
        load(&m, SPI1 + 0x08, Width::U32) & 1,
        0,
        "a DR read clears RXNE"
    );
}

/// A snapshot of the board with the new blocks clocked and used — a port
/// written, a U(S)ART enabled, an SPI transfer and an I2C round trip run to
/// their ends — restores to a machine that goes on exactly as the saved one
/// does.
#[test]
fn a_snapshot_round_trips_on_the_board() {
    const I2C2: u64 = 0x4000_5800;
    const SPI1: u64 = 0x4001_3000;
    let start = |m: &mut Machine| {
        clock_everything(m);
        store(m, 0x4002_1414, Width::U32, 0x1234); // GPIOF_ODR
        store(m, 0x4001_100c, Width::U32, (1 << 13) | (1 << 7)); // USART1_CR1
        store(
            m,
            SPI1,
            Width::U32,
            (1 << 2) | (7 << 3) | (1 << 6) | (1 << 9) | (1 << 8),
        );
        store(m, SPI1 + 0x0c, Width::U32, 0x5a);
        i2c_start(m, I2C2);
        run_ms(m, 2);
        let _ = load(m, I2C2 + 0x14, Width::U32);
        store(m, I2C2 + 0x10, Width::U32, 0xa0);
        run_ms(m, 2);
        store(m, I2C2, Width::U32, 1 | (1 << 9)); // CR1.STOP
        run_ms(m, 2);
    };
    let (mut m, _picture) = boot_with(&[], watcher());
    start(&mut m);
    let saved = m.save().expect("a snapshot");

    let (mut restored, _picture) = boot_with(&[], watcher());
    restored.load(&saved).expect("it loads");
    assert_eq!(restored.save().expect("a snapshot"), saved);
    assert_eq!(
        load(&restored, 0x4002_1414, Width::U32),
        0x1234,
        "GPIOF_ODR"
    );

    run_ms(&mut m, 2);
    run_ms(&mut restored, 2);
    assert_eq!(
        restored.state_hash().expect("a hash"),
        m.state_hash().expect("a hash")
    );
}
