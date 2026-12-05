//! The `k210` board end to end: the boot ROM loading an image onto both
//! harts, the IPI that releases hart 1, UARTHS output, the FPIOA routing a
//! GPIOHS pin to the panel's D/CX, the SPI0 path into the ST7789, a DVP frame
//! landing in SRAM, privileged-specification 1.9.1 CSRs from firmware, and
//! a board snapshot that resumes into the same state.
//!
//! The firmware is assembled here, a few dozen instructions each, rather
//! than built with a toolchain: the tests need no download and no compiler,
//! and each program says exactly which register it touches. Addresses and
//! fields are the Kendryte standalone SDK's (Apache-2.0) `platform.h`,
//! `uarths.h`, `fpioa.h`, `gpiohs.h`, `spi.h` and `dvp.h`.

#![cfg(feature = "machine-k210")]

use std::collections::BTreeMap;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::chardev::ports;
use rsemu::machine::{Machine, catalog};

// ---------------------------------------------------------------------------
// A small assembler: enough RV64I to write board firmware with labels.
// ---------------------------------------------------------------------------

const ZERO: u32 = 0;
const T0: u32 = 5;
const T1: u32 = 6;
const T2: u32 = 7;
const A0: u32 = 10;
const A1: u32 = 11;
const A2: u32 = 12;

enum Item {
    Word(u32),
    Branch {
        funct3: u32,
        rs1: u32,
        rs2: u32,
        label: &'static str,
    },
    Jump {
        label: &'static str,
    },
}

#[derive(Default)]
struct Asm {
    items: Vec<Item>,
    labels: BTreeMap<&'static str, usize>,
}

const fn i_type(opcode: u32, funct3: u32, rd: u32, rs1: u32, imm: i32) -> u32 {
    ((imm as u32 & 0xfff) << 20) | (rs1 << 15) | (funct3 << 12) | (rd << 7) | opcode
}

impl Asm {
    fn word(&mut self, w: u32) -> &mut Self {
        self.items.push(Item::Word(w));
        self
    }
    fn label(&mut self, name: &'static str) -> &mut Self {
        self.labels.insert(name, self.items.len());
        self
    }
    /// `li rd, value` for any value a `lui`/`addi` pair reaches, plus
    /// `0x8000_0000`-and-up addresses through a shift.
    fn li(&mut self, rd: u32, value: u64) -> &mut Self {
        let v = value as i64;
        if (-2048..2048).contains(&v) {
            return self.word(i_type(0x13, 0, rd, ZERO, v as i32));
        }
        if (0x8000_0000..0x1_0000_0000).contains(&value) {
            // Build it below 2 GiB and add the top bit by a shift and an or.
            self.li(rd, value & 0x7fff_ffff);
            self.li(T2, 1);
            self.word(i_type(0x13, 1, T2, T2, 31));
            return self.word(0x33 | (rd << 7) | (6 << 12) | (rd << 15) | (T2 << 20));
        }
        let lo = ((value as i32) << 20) >> 20;
        let hi = (value as i32).wrapping_sub(lo) as u32;
        self.word(0x37 | (rd << 7) | (hi & 0xffff_f000));
        if lo != 0 {
            self.word(i_type(0x13, 0, rd, rd, lo));
        }
        self
    }
    fn sw(&mut self, rs2: u32, rs1: u32, imm: i32) -> &mut Self {
        let imm = imm as u32;
        self.word(
            0x23 | ((imm & 0x1f) << 7) | (2 << 12) | (rs1 << 15) | (rs2 << 20) | ((imm >> 5) << 25),
        )
    }
    fn sd(&mut self, rs2: u32, rs1: u32, imm: i32) -> &mut Self {
        let imm = imm as u32;
        self.word(
            0x23 | ((imm & 0x1f) << 7) | (3 << 12) | (rs1 << 15) | (rs2 << 20) | ((imm >> 5) << 25),
        )
    }
    fn lw(&mut self, rd: u32, rs1: u32, imm: i32) -> &mut Self {
        self.word(i_type(0x03, 2, rd, rs1, imm))
    }
    fn csrr(&mut self, rd: u32, csr: u32) -> &mut Self {
        self.word(i_type(0x73, 2, rd, ZERO, csr as i32))
    }
    fn csrw(&mut self, csr: u32, rs1: u32) -> &mut Self {
        self.word(i_type(0x73, 1, ZERO, rs1, csr as i32))
    }
    fn andi(&mut self, rd: u32, rs1: u32, imm: i32) -> &mut Self {
        self.word(i_type(0x13, 7, rd, rs1, imm))
    }
    fn bne(&mut self, rs1: u32, rs2: u32, label: &'static str) -> &mut Self {
        self.items.push(Item::Branch {
            funct3: 1,
            rs1,
            rs2,
            label,
        });
        self
    }
    fn j(&mut self, label: &'static str) -> &mut Self {
        self.items.push(Item::Jump { label });
        self
    }
    fn wfi(&mut self) -> &mut Self {
        self.word(0x1050_0073)
    }
    /// Write the low byte of `value` to the 32-bit register at `addr`.
    fn store(&mut self, addr: u64, value: u64) -> &mut Self {
        self.li(T0, addr).li(T1, value).sw(T1, T0, 0)
    }

    fn bytes(&self) -> Vec<u8> {
        let mut out = Vec::new();
        for (n, item) in self.items.iter().enumerate() {
            let target = |label: &str| -> i32 {
                let at = *self
                    .labels
                    .get(label)
                    .unwrap_or_else(|| panic!("no label {label}"));
                (at as i32 - n as i32) * 4
            };
            let w = match item {
                Item::Word(w) => *w,
                Item::Branch {
                    funct3,
                    rs1,
                    rs2,
                    label,
                } => {
                    let imm = target(label) as u32;
                    (((imm >> 12) & 1) << 31)
                        | (((imm >> 5) & 0x3f) << 25)
                        | (rs2 << 20)
                        | (rs1 << 15)
                        | (funct3 << 12)
                        | (((imm >> 1) & 0xf) << 8)
                        | (((imm >> 11) & 1) << 7)
                        | 0x63
                }
                Item::Jump { label } => {
                    let imm = target(label) as u32;
                    (((imm >> 20) & 1) << 31)
                        | (((imm >> 1) & 0x3ff) << 21)
                        | (((imm >> 11) & 1) << 20)
                        | (((imm >> 12) & 0xff) << 12)
                        | 0x6f
                }
            };
            out.extend_from_slice(&w.to_le_bytes());
        }
        out
    }
}

// ---------------------------------------------------------------------------
// The board
// ---------------------------------------------------------------------------

const UARTHS: u64 = 0x3800_0000;
const GPIOHS: u64 = 0x3800_1000;
const CLINT: u64 = 0x0200_0000;
const FPIOA: u64 = 0x502b_0000;
/// Where the firmware leaves results for the test to read.
const MAILBOX: u64 = 0x8010_0000;

const MHARTID: u32 = 0xf14;
const MISA: u32 = 0x301;
const SPTBR: u32 = 0x180;
const MSTATUS: u32 = 0x300;
const MUCOUNTEREN: u32 = 0x320;

fn board(slot: &str, image: Vec<u8>) -> (Machine, rsemu::machine::BuildOptions) {
    board_with(&[], slot, image)
}

fn board_with(
    params: &[(&str, &str)],
    slot: &str,
    image: Vec<u8>,
) -> (Machine, rsemu::machine::BuildOptions) {
    let entry = catalog::machine("k210").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    // Both slots bound, the one not under test empty, as the CLI binds it.
    options.realize.media.insert("firmware", Vec::new());
    options.realize.media.insert("flash", Vec::new());
    options.realize.media.insert(slot, image);
    for (name, value) in params {
        options
            .resolve
            .params
            .push((String::from(*name), String::from(*value)));
    }
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("k210 does not realize: {e}"));
    (machine, options)
}

fn run(m: &mut Machine, micros: u64) {
    m.run_for(GlobalTime::from_nanos(micros * 1000))
        .expect("it runs");
}

fn peek(m: &Machine, at: u64, width: Width) -> u64 {
    m.space("mem")
        .expect("one space")
        .read(at, width, MemAttrs::DEBUG)
        .expect("mapped")
}

fn poke(m: &Machine, at: u64, value: u64) {
    m.space("mem")
        .expect("one space")
        .write(at, Width::U32, value, MemAttrs::DEFAULT)
        .expect("mapped");
}

/// The two-hart program: hart 0 enables UARTHS, prints `A`, leaves its
/// 1.9.1 CSR readings in the mailbox and sends hart 1 its IPI; hart 1,
/// released by the ROM, prints `B` and leaves its `mhartid`.
fn two_hart_program() -> Vec<u8> {
    let mut a = Asm::default();
    a.csrr(A0, MHARTID).bne(A0, ZERO, "hart1");
    // txctrl.txen; the divisor the SDK sets for 115200 at 390 MHz.
    a.store(UARTHS + 0x08, 1).store(UARTHS + 0x18, 3384);
    a.store(UARTHS, u64::from(b'A'));
    // 1.9.1: misa, sptbr (page number only), mstatus.VM, mucounteren.
    a.li(A1, MAILBOX);
    a.csrr(A2, MISA).sd(A2, A1, 0);
    a.li(A2, 0x1234)
        .csrw(SPTBR, A2)
        .csrr(A2, SPTBR)
        .sd(A2, A1, 8);
    a.li(A2, 5)
        .csrw(MUCOUNTEREN, A2)
        .csrr(A2, MUCOUNTEREN)
        .sd(A2, A1, 16);
    a.li(A2, 9 << 24)
        .csrw(MSTATUS, A2)
        .csrr(A2, MSTATUS)
        .sd(A2, A1, 24);
    a.li(A2, 0).csrw(MSTATUS, A2);
    // The IPI: msip[1] = 1.
    a.store(CLINT + 4, 1);
    a.label("idle").wfi().j("idle");
    a.label("hart1");
    a.store(UARTHS, u64::from(b'B'));
    a.li(A1, MAILBOX).sd(A0, A1, 32);
    a.label("idle1").wfi().j("idle1");
    a.bytes()
}

#[test]
fn both_harts_boot_hart_one_on_an_ipi_and_uarths_prints() {
    let (mut m, options) = board("firmware", two_hart_program());
    let console = ports::open(&options.realize.hosts, "console").expect("UARTHS opened it");
    let mut out = String::new();
    for _ in 0..50 {
        run(&mut m, 100);
        out.push_str(&String::from_utf8_lossy(&console.drain()));
        if out.len() >= 2 {
            break;
        }
    }
    assert_eq!(out, "AB", "hart 0 prints, then hart 1 once released");
    assert_eq!(
        peek(&m, MAILBOX + 32, Width::U64),
        1,
        "hart 1 ran the image"
    );
    // The IPI was cleared by the ROM on hart 1's way out.
    assert_eq!(peek(&m, CLINT + 4, Width::U32), 0);
}

#[test]
fn the_1_9_1_csrs_from_firmware() {
    let (mut m, _) = board("firmware", two_hart_program());
    run(&mut m, 2000);
    let misa = peek(&m, MAILBOX, Width::U64);
    assert_eq!(misa >> 62, 2, "RV64");
    for letter in "acdfimsu".bytes() {
        assert_ne!(misa & (1 << (letter - b'a')), 0, "{}", letter as char);
    }
    assert_eq!(peek(&m, MAILBOX + 8, Width::U64), 0x1234, "sptbr");
    assert_eq!(
        peek(&m, MAILBOX + 16, Width::U64),
        5,
        "mucounteren at 0x320"
    );
    assert_eq!(
        peek(&m, MAILBOX + 24, Width::U64) >> 24 & 0x1f,
        9,
        "mstatus.VM = Sv39"
    );
}

#[test]
fn a_kflash_image_in_the_flash_boots_the_same_way() {
    let app = two_hart_program();
    let mut image = vec![0u8];
    image.extend_from_slice(&(app.len() as u32).to_le_bytes());
    image.extend_from_slice(&app);
    let digest = sha256(&image);
    image.extend_from_slice(&digest);
    let (mut m, options) = board("flash", image);
    let console = ports::open(&options.realize.hosts, "console").unwrap();
    run(&mut m, 3000);
    assert_eq!(String::from_utf8_lossy(&console.drain()), "AB");
}

#[test]
fn a_blank_flash_parks_both_harts_in_the_rom() {
    let (mut m, options) = board("flash", vec![]);
    let console = ports::open(&options.realize.hosts, "console").unwrap();
    run(&mut m, 1000);
    assert!(console.drain().is_empty());
    assert_eq!(peek(&m, MAILBOX + 32, Width::U64), 0);
}

#[test]
fn a_board_snapshot_resumes_into_the_same_state() {
    let (mut m, _) = board("firmware", two_hart_program());
    run(&mut m, 30);
    let bytes = m.save().expect("a deterministic board saves");
    let (mut other, _) = board("firmware", two_hart_program());
    other.load(&bytes).expect("and loads");
    assert_eq!(other.state_hash().unwrap(), m.state_hash().unwrap());
    run(&mut m, 2000);
    run(&mut other, 2000);
    let hash = m.state_hash().unwrap();
    assert_eq!(
        other.state_hash().unwrap(),
        hash,
        "the two runs stay in step"
    );
    // The board's regression value: any change to what this firmware leaves
    // behind on the board moves it.
    assert_eq!(hash, TWO_HART_HASH, "{hash:#018x}");
}

/// The state hash after the two-hart program runs 2.03 ms.
const TWO_HART_HASH: u64 = 0x79df_f694_3997_4624;

#[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
#[test]
fn the_translated_engine_and_the_interpreter_hash_alike() {
    // `part = "k210"` runs on the translated engine too. Sleep skipping and
    // coupling are the interpreter's alone, so both engines run without
    // them here, and then they are the same machine at every checkpoint.
    let hashes = |engine: &str| {
        let (mut m, options) = board_with(
            &[
                ("engine", engine),
                ("idle-skip", "false"),
                ("interleave", "0"),
            ],
            "firmware",
            two_hart_program(),
        );
        let console = ports::open(&options.realize.hosts, "console").unwrap();
        let mut out = Vec::new();
        for _ in 0..20 {
            run(&mut m, 100);
            out.push(m.state_hash().unwrap());
        }
        (out, String::from_utf8_lossy(&console.drain()).into_owned())
    };
    let (interp, printed) = hashes("interp");
    assert_eq!(printed, "AB");
    assert_eq!(hashes("jit"), (interp, printed));
}

/// `FUNC_GPIOHS0` (SDK `fpioa.h`).
const FUNC_GPIOHS0: u64 = 24;

#[test]
fn the_fpioa_routes_a_gpiohs_pin_to_a_pad() {
    // Firmware's view: IO38 (the panel's D/CX on a Maix board) set to
    // GPIOHS2, driven high and then low. GPIOHS reads its own pin back
    // through the pad, which is what `gpiohs_get_pin` does.
    let mut a = Asm::default();
    a.store(FPIOA + 38 * 4, (FUNC_GPIOHS0 + 2) | (1 << 12) | (1 << 20));
    a.store(GPIOHS + 0x04, 1 << 2) // input_en
        .store(GPIOHS + 0x08, 1 << 2) // output_en
        .store(GPIOHS + 0x0c, 1 << 2); // output_val
    a.li(A1, MAILBOX);
    a.li(T0, GPIOHS)
        .lw(A2, T0, 0)
        .andi(A2, A2, 4)
        .sd(A2, A1, 40);
    a.store(GPIOHS + 0x0c, 0);
    a.li(T0, GPIOHS)
        .lw(A2, T0, 0)
        .andi(A2, A2, 4)
        .sd(A2, A1, 48);
    a.label("idle").wfi().j("idle");
    let (mut m, _) = board("firmware", a.bytes());
    run(&mut m, 500);
    assert_eq!(peek(&m, MAILBOX + 40, Width::U64), 4, "high on the pad");
    assert_eq!(peek(&m, MAILBOX + 48, Width::U64), 0, "and low again");
}

// ---------------------------------------------------------------------------
// SPI0 into the panel, D/CX on a GPIOHS pin through the FPIOA
// ---------------------------------------------------------------------------

const SPI0: u64 = 0x5200_0000;
const SPI_CTRLR0: u64 = 0x00;
const SPI_SSIENR: u64 = 0x08;
const SPI_SER: u64 = 0x10;
const SPI_BAUDR: u64 = 0x14;
const SPI_SR: u64 = 0x28;
const SPI_DR: u64 = 0x60;
/// `sr`: busy, and transmit FIFO empty.
const SR_BUSY: u64 = 1 << 0;
const SR_TFE: u64 = 1 << 2;
/// The panel's glass and the square painted in it.
const SQUARE: u32 = 16;

/// One byte to the panel, with D/CX as given, waiting for it to leave.
fn lcd_byte(m: &mut Machine, data_not_command: bool, byte: u8) {
    poke(m, GPIOHS + 0x0c, if data_not_command { 1 << 2 } else { 0 });
    poke(m, SPI0 + SPI_DR, u64::from(byte));
    for _ in 0..1000 {
        let sr = peek(m, SPI0 + SPI_SR, Width::U32);
        if sr & SR_TFE != 0 && sr & SR_BUSY == 0 {
            return;
        }
        run(m, 1);
    }
    panic!("SPI0 never drained");
}

fn lcd_command(m: &mut Machine, byte: u8, args: &[u8]) {
    lcd_byte(m, false, byte);
    for a in args {
        lcd_byte(m, true, *a);
    }
}

#[test]
fn spi0_paints_the_panel_with_d_cx_from_a_gpiohs_pin() {
    use rsemu::host::display::panel::capture;
    use rsemu::host::display::{PixelFormat, Scanout, Surface};

    let entry = catalog::machine("k210").unwrap();
    let mut options = catalog::build_options().unwrap();
    options.realize.media.insert("firmware", Vec::new());
    options.realize.media.insert("flash", Vec::new());
    capture::install(&mut options).expect("the interception installs");
    let registry = catalog::registry().unwrap();
    let m = rsemu::machine::build(entry.name, entry.source, &registry, &options).unwrap();
    let picture = capture::take(&options.realize.hosts).expect("the board has a panel");

    // What the SDK's LCD driver does: IO38 to GPIOHS2 as D/CX, IO37 (RESX)
    // to GPIOHS3 held high, SPI0 in 8-bit transmit-only standard frames on
    // chip select 3 (SPI0_SS3, which a Maix board routes to the panel).
    poke(&m, FPIOA + 38 * 4, (FUNC_GPIOHS0 + 2) | (1 << 12));
    poke(&m, FPIOA + 37 * 4, (FUNC_GPIOHS0 + 3) | (1 << 12));
    poke(&m, GPIOHS + 0x08, (1 << 2) | (1 << 3));
    poke(&m, GPIOHS + 0x0c, 1 << 3);
    // ctrlr0: transmit only (tmod 1 at bit 8), 8-bit frames (dfs 7 at bit 16).
    poke(&m, SPI0 + SPI_SSIENR, 0);
    poke(&m, SPI0 + SPI_CTRLR0, (1 << 8) | (7 << 16));
    poke(&m, SPI0 + SPI_BAUDR, 4);
    poke(&m, SPI0 + SPI_SER, 1 << 3);
    poke(&m, SPI0 + SPI_SSIENR, 1);
    let mut m = m;

    lcd_command(&mut m, 0x11, &[]); // SLPOUT
    lcd_command(&mut m, 0x3a, &[0x55]); // COLMOD 5-6-5
    lcd_command(&mut m, 0x36, &[0x00]); // MADCTL
    lcd_command(&mut m, 0x29, &[]); // DISPON
    lcd_command(&mut m, 0x2a, &[0, 0, 0, (SQUARE - 1) as u8]);
    lcd_command(&mut m, 0x2b, &[0, 0, 0, (SQUARE - 1) as u8]);
    lcd_command(&mut m, 0x2c, &[]); // RAMWR
    for _ in 0..SQUARE * SQUARE {
        lcd_byte(&mut m, true, 0x07); // pure green, 07E0h
        lcd_byte(&mut m, true, 0xe0);
    }

    let mut surface = Surface::new(PixelFormat::RGB888, 240, 320);
    picture.capture(&mut surface);
    // 07E0h's green low bit is 1, so `RAMCTRL.EPF = 11` (the reset) gives red
    // and blue a sixth bit of 1: 01h, which widens to 04h (ST7789VW §9.2.1).
    assert_eq!(surface.get(0, 0), Some([4, 0xff, 4]));
    assert_eq!(surface.get(SQUARE - 1, SQUARE - 1), Some([4, 0xff, 4]));
    assert_eq!(surface.get(SQUARE, 0), Some([0, 0, 0]));
    assert_eq!(surface.get(0, SQUARE), Some([0, 0, 0]));
}

// ---------------------------------------------------------------------------
// The DVP: one frame into SRAM
// ---------------------------------------------------------------------------

const DVP: u64 = 0x5043_0000;

#[test]
fn the_dvp_captures_a_frame_into_sram() {
    // `dvp_init`/`dvp_set_image_size`/`dvp_set_display_addr` as the SDK
    // writes them: the sensor clock on, out of reset and power-down, RGB565
    // (format 0), 4-word bursts, 64 pixels a line (two bursts of 32), eight
    // lines, display output only, automatic mode — a frame every period
    // with no DVP_EN handshake. With no sensor on the port the frames are
    // the block's colour bars.
    const FRAME: u64 = 0x8020_0000;
    let (mut m, _) = board("firmware", Vec::new());
    poke(&m, DVP + 0x10, 3 | (1 << 8) | (1 << 16)); // cmos_cfg
    poke(&m, DVP + 0x28, FRAME); // rgb_addr
    let cfg = (1 << 3) | (1 << 4) | (1 << 8) | (2 << 12) | (8 << 20);
    poke(&m, DVP, cfg);
    // Two frame periods of 1/30 s.
    run(&mut m, 70_000);
    assert_ne!(
        peek(&m, DVP + 0x20, Width::U32) & (1 << 8),
        0,
        "a frame finished"
    );
    // Two pixels a word, the first in the high half; the first bar is white
    // and the last (pixels 56-63) black.
    assert_eq!(peek(&m, FRAME, Width::U32), 0xffff_ffff);
    assert_eq!(peek(&m, FRAME + 4 * 31, Width::U32), 0);
    // The second bar, yellow: 5-6-5 FFE0h.
    assert_eq!(peek(&m, FRAME + 4 * 4, Width::U32), 0xffe0_ffe0);
    // And the last line is there too.
    assert_eq!(peek(&m, FRAME + 7 * 128, Width::U32), 0xffff_ffff);
}

/// FIPS 180-4 SHA-256, for building a kflash image here.
fn sha256(message: &[u8]) -> [u8; 32] {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
        0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
        0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
        0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
        0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
        0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];
    let mut h: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
        0x5be0cd19,
    ];
    let mut data = message.to_vec();
    data.push(0x80);
    while data.len() % 64 != 56 {
        data.push(0);
    }
    data.extend_from_slice(&(message.len() as u64 * 8).to_be_bytes());
    for block in data.chunks(64) {
        let mut w = [0u32; 64];
        for t in 0..16 {
            w[t] = u32::from_be_bytes(block[4 * t..4 * t + 4].try_into().unwrap());
        }
        for t in 16..64 {
            let s0 = w[t - 15].rotate_right(7) ^ w[t - 15].rotate_right(18) ^ (w[t - 15] >> 3);
            let s1 = w[t - 2].rotate_right(17) ^ w[t - 2].rotate_right(19) ^ (w[t - 2] >> 10);
            w[t] = w[t - 16]
                .wrapping_add(s0)
                .wrapping_add(w[t - 7])
                .wrapping_add(s1);
        }
        let mut v = h;
        for t in 0..64 {
            let s1 = v[4].rotate_right(6) ^ v[4].rotate_right(11) ^ v[4].rotate_right(25);
            let ch = (v[4] & v[5]) ^ (!v[4] & v[6]);
            let t1 = v[7]
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(K[t])
                .wrapping_add(w[t]);
            let s0 = v[0].rotate_right(2) ^ v[0].rotate_right(13) ^ v[0].rotate_right(22);
            let maj = (v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]);
            let t2 = s0.wrapping_add(maj);
            v = [
                t1.wrapping_add(t2),
                v[0],
                v[1],
                v[2],
                v[3].wrapping_add(t1),
                v[4],
                v[5],
                v[6],
            ];
        }
        for (x, y) in h.iter_mut().zip(v) {
            *x = x.wrapping_add(y);
        }
    }
    let mut out = [0u8; 32];
    for (o, x) in out.chunks_mut(4).zip(h) {
        o.copy_from_slice(&x.to_be_bytes());
    }
    out
}
