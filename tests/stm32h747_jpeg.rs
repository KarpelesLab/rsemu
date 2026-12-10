//! The `stm32h747` board's JPEG codec fed and drained by its MDMA, as the
//! OneKey Touch application drives them (rsemu#216): `RCC_AHB3ENR`'s
//! `MDMAEN` and `JPGDECEN`, MDMA channel 7 on request 17 (the codec's input
//! FIFO threshold) moving the file a byte at a time into `JPEG_DIR` a word at
//! a time in 32-byte buffers, channel 6 on request 19 (the output FIFO
//! threshold) moving `JPEG_DOR` into memory, every channel register written
//! as ST's HAL writes it, then `CONFR0.START`. The codec's `CR` is written
//! without any DMA enable, which the H7's codec has none of (rsemu#234).
//!
//! Then the DMA2D turns the MCUs into RGB565 through its YCbCr foreground
//! (rsemu#235), as the same firmware does next.
//!
//! The image is made here: a 32 × 16 4:2:0 baseline JPEG of flat blocks,
//! with its own `DHT` (Annex K's DC tables, an AC table holding only `EOB`)
//! and a `DQT` of eights, so every sample of a block is exactly 128 plus
//! its DC level. The bytes are this test's own, written from ITU-T T.81.
//!
//! Every address and bit is `stm32h747xx.h`'s (cmsis-device-h7,
//! Apache-2.0), checked against RM0399 §14, §19 and §35. The Thumb-2 encodings
//! are those of `tests/stm32h747_board.rs`.

#![cfg(feature = "machine-stm32h747")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

const RCC_AHB3ENR: u32 = 0x5802_44d4;
const MDMA: u32 = 0x5200_0000;
const JPEG: u32 = 0x5200_3000;
const JPEG_DIR: u32 = JPEG + 0x40;
const JPEG_DOR: u32 = JPEG + 0x44;
const DMA2D: u32 = 0x5200_1000;
/// `NVIC_ISPR3`: external interrupts 96-127.
const NVIC_ISPR3: u32 = 0xe000_e20c;
/// Where the program leaves what it read, the file, and the decoded MCUs.
const OUT: u32 = 0x2400_0000;
const FILE: u32 = 0x2400_1000;
const MCUS: u32 = 0x2400_4000;
/// Where the DMA2D puts the image, RGB565.
const RGB: u32 = 0x2400_6000;
const STACK: u32 = 0x2002_0000;
const ENTRY: u32 = 0x0800_0100;

/// Two MCUs of six blocks.
const OUT_BYTES: u32 = 2 * 6 * 64;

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

fn poll_set(code: &mut Vec<u16>, addr: u32, bit: u16) {
    mov32(code, 0, addr);
    code.push(ldr_imm(6, 0, 0));
    code.push(((31 - bit) << 6) | (6 << 3) | 6);
    code.push(0xd5fc);
}

/// Spin while bit `bit` of `addr` is set: `lsls` it into N, `bmi` back.
fn poll_clear(code: &mut Vec<u16>, addr: u32, bit: u16) {
    mov32(code, 0, addr);
    code.push(ldr_imm(6, 0, 0));
    code.push(((31 - bit) << 6) | (6 << 3) | 6);
    code.push(0xd4fc);
}

fn record(code: &mut Vec<u16>, addr: u32, off: u16) {
    mov32(code, 0, addr);
    code.push(ldr_imm(7, 0, 0));
    mov32(code, 5, OUT);
    code.push(str_imm(7, 5, off));
}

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

// ---------------------------------------------------------------------------
// the image
// ---------------------------------------------------------------------------

/// T.81 Table K.3 and K.4: the DC tables' `BITS`; both `HUFFVAL`s are 0-11.
const DC_BITS: [[u8; 16]; 2] = [
    [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0],
    [0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0],
];

/// C.2: a category's code and length in a DC table.
fn dc_code(table: usize, cat: u32) -> (u32, u32) {
    let (mut code, mut k) = (0u32, 0u32);
    for len in 1..=16u32 {
        for _ in 0..DC_BITS[table][len as usize - 1] {
            if k == cat {
                return (code, len);
            }
            code += 1;
            k += 1;
        }
        code <<= 1;
    }
    unreachable!()
}

#[derive(Default)]
struct Bits {
    out: Vec<u8>,
    acc: u32,
    n: u32,
}

impl Bits {
    fn put(&mut self, value: u32, len: u32) {
        for i in (0..len).rev() {
            self.acc = (self.acc << 1) | ((value >> i) & 1);
            self.n += 1;
            if self.n == 8 {
                self.out.push(self.acc as u8);
                if self.acc == 0xff {
                    self.out.push(0);
                }
                self.acc = 0;
                self.n = 0;
            }
        }
    }
}

/// The DC level of block `i` (in codec order) of the image.
fn level(i: usize) -> i32 {
    (i as i32 * 37) % 101 - 50
}

/// The JPEG file: 32 × 16, Y at 2 × 2 and Cb, Cr at 1 × 1.
fn jpeg() -> Vec<u8> {
    let mut out = vec![0xff, 0xd8];
    let seg = |out: &mut Vec<u8>, m: u8, body: &[u8]| {
        out.extend([0xff, m]);
        out.extend(((body.len() + 2) as u16).to_be_bytes());
        out.extend(body);
    };
    let mut dqt = vec![0u8];
    dqt.extend([8u8; 64]);
    seg(&mut out, 0xdb, &dqt);
    seg(
        &mut out,
        0xc0,
        &[8, 0, 16, 0, 32, 3, 1, 0x22, 0, 2, 0x11, 0, 3, 0x11, 0],
    );
    let mut dht = Vec::new();
    for (id, bits) in DC_BITS.iter().enumerate() {
        dht.push(id as u8);
        dht.extend(bits);
        dht.extend(0..12u8);
        // An AC table of one code, `0`, for EOB.
        dht.push(0x10 | id as u8);
        dht.push(1);
        dht.extend([0u8; 15]);
        dht.push(0x00);
    }
    seg(&mut out, 0xc4, &dht);
    seg(&mut out, 0xda, &[3, 1, 0x00, 2, 0x11, 3, 0x11, 0, 63, 0]);
    let mut bits = Bits::default();
    let mut pred = [0i32; 3];
    let mut i = 0;
    for _mcu in 0..2 {
        for (comp, n) in [(0usize, 4), (1, 1), (2, 1)] {
            for _ in 0..n {
                let dc = level(i);
                i += 1;
                let diff = dc - pred[comp];
                pred[comp] = dc;
                let cat = 32 - diff.unsigned_abs().leading_zeros();
                let extra = if diff < 0 {
                    (diff - 1) as u32
                } else {
                    diff as u32
                };
                let (code, len) = dc_code(comp.min(1), cat);
                bits.put(code, len);
                bits.put(extra & ((1 << cat) - 1), cat);
                bits.put(0, 1); // EOB
            }
        }
    }
    while bits.n != 0 {
        bits.put(1, 1);
    }
    out.extend(bits.out);
    out.extend([0xff, 0xd9]);
    out
}

// ---------------------------------------------------------------------------
// the firmware
// ---------------------------------------------------------------------------

/// MDMA channel `x`'s register at `off` (`CxCR` is 0x0c).
const fn ch(x: u32, off: u32) -> u32 {
    MDMA + 0x40 + 0x40 * x + off
}

/// HAL-style channel set-up: `CxCR` with `EN` clear, then every
/// configuration register, then `CxCR` with the interrupts and `EN`.
#[allow(clippy::too_many_arguments)]
fn channel(
    code: &mut Vec<u16>,
    x: u32,
    tcr: u32,
    len: u32,
    sar: u32,
    dar: u32,
    tsel: u32,
    pl: u32,
) {
    store(code, ch(x, 0x0c), pl << 6);
    store(code, ch(x, 0x04), 0x1f); // IFCR
    for (off, value) in [
        (0x10, tcr),
        (0x14, len),
        (0x18, sar),
        (0x1c, dar),
        (0x20, 0), // BRUR
        (0x24, 0), // LAR
        (0x28, tsel),
        (0x30, 0), // MAR
        (0x34, 0), // MDR
    ] {
        store(code, ch(x, off), value);
    }
    // TEIE, CTCIE, EN.
    store(code, ch(x, 0x0c), (pl << 6) | (1 << 2) | (1 << 1) | 1);
}

fn firmware(file_len: u32) -> Vec<u8> {
    let mut code = Vec::new();
    store(&mut code, RCC_AHB3ENR, (1 << 5) | (1 << 4) | 1); // JPGDECEN, DMA2DEN, MDMAEN
    // The codec: enabled, decoding with header processing, FIFOs flushed,
    // flags cleared, EOC and HPD interrupts on: `CR = 0x61`, as the firmware
    // of rsemu#234 writes it. There is no DMA enable to set — `CR` bits 12:7
    // are reserved on the H7 (RM0399 §35.5.6) and the MDMA triggers follow
    // the FIFO flags (§35.3.3).
    store(&mut code, JPEG + 0x30, 1);
    store(&mut code, JPEG + 0x04, (1 << 3) | (1 << 8));
    store(&mut code, JPEG + 0x30, 1 | (1 << 13) | (1 << 14));
    store(&mut code, JPEG + 0x38, 0x60);
    store(&mut code, JPEG + 0x30, 0x61);
    // TLEN 31 (32-byte buffers), PKE, buffer trigger, bufferable writes.
    let common = (31 << 18) | (1 << 25) | (1 << 31);
    // Channel 7: bytes from the file, incrementing, into DIR as words.
    let tcr7 = common | 0b10 | (2 << 6);
    channel(&mut code, 7, tcr7, file_len, FILE, JPEG_DIR, 17, 2);
    // Channel 6: words from DOR into memory, incrementing by a word.
    let tcr6 = common | (2 << 4) | (2 << 6) | (0b10 << 2) | (2 << 10);
    channel(&mut code, 6, tcr6, OUT_BYTES, JPEG_DOR, MCUS, 19, 3);
    store(&mut code, JPEG, 1); // CONFR0.START
    poll_set(&mut code, JPEG + 0x34, 5); // SR.EOCF
    poll_set(&mut code, ch(6, 0x00), 1); // C6ISR.CTCIF
    record(&mut code, JPEG + 0x34, 0);
    record(&mut code, ch(6, 0x00), 4);
    record(&mut code, ch(7, 0x00), 8);
    record(&mut code, NVIC_ISPR3, 12);
    record(&mut code, JPEG + 0x04, 16);
    record(&mut code, JPEG + 0x10, 20);
    record(&mut code, MDMA, 24); // GISR0
    record(&mut code, ch(6, 0x14), 28); // C6BNDTR
    // A write of the F7/U5's IDMAEN/ODMAEN, which the H7 does not keep.
    store(&mut code, JPEG + 0x30, 0x61 | (1 << 11) | (1 << 12));
    record(&mut code, JPEG + 0x30, 32);
    // The DMA2D turns the MCUs into RGB565, as the firmware of rsemu#235
    // does: M2M_PFC, FGPFCCR = 0xFF09000B (YCbCr, CSS 4:2:0, AM 01, ALPHA
    // 0xFF), OPFCCR RGB565, no offsets, polling CR.START.
    for (off, value) in [
        (0x0c, MCUS),        // FGMAR
        (0x10, 0),           // FGOR
        (0x1c, 0xff09_000b), // FGPFCCR
        (0x34, 2),           // OPFCCR
        (0x3c, RGB),         // OMAR
        (0x40, 0),           // OOR
        (0x44, (32 << 16) | 16),
        (0x00, 0x0001_0001), // CR: M2M_PFC | START
    ] {
        store(&mut code, DMA2D + off, value);
    }
    poll_clear(&mut code, DMA2D, 0); // CR.START
    record(&mut code, DMA2D + 0x04, 36); // ISR
    code.push(0xe7fe); // b .
    image(&code)
}

fn boot(board: &str, firmware: &[u8]) -> Machine {
    let entry = catalog::machine(board).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", firmware.to_vec());
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"))
}

fn mem(m: &Machine) -> &std::sync::Arc<rsemu::core::space::AddressSpace> {
    m.space("mem").expect("the memory space")
}

fn rd(m: &Machine, addr: u32) -> u32 {
    mem(m)
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}")) as u32
}

fn load_file(m: &Machine, file: &[u8]) {
    for (i, b) in file.iter().enumerate() {
        mem(m)
            .write(
                u64::from(FILE) + i as u64,
                Width::U8,
                u64::from(*b),
                MemAttrs::DEFAULT,
            )
            .expect("AXI SRAM");
    }
}

/// T.871 §7, worked in millionths: `(R, G, B)`.
fn jfif(y: u8, cb: u8, cr: u8) -> (u32, u32, u32) {
    let (y, cb, cr) = (
        i64::from(y) * 1_000_000,
        i64::from(cb) - 128,
        i64::from(cr) - 128,
    );
    let round = |v: i64| ((v + 500_000).div_euclid(1_000_000)).clamp(0, 255) as u32;
    (
        round(y + 1_402_000 * cr),
        round(y - 344_136 * cb - 714_136 * cr),
        round(y + 1_772_000 * cb),
    )
}

fn rgb565((r, g, b): (u32, u32, u32)) -> u32 {
    ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)
}

fn boards() -> Vec<&'static str> {
    let mut out = vec!["stm32h747"];
    if cfg!(feature = "machine-stm32h757") {
        out.push("stm32h757");
    }
    out
}

#[test]
fn the_mdma_feeds_the_jpeg_codec_and_drains_its_mcus() {
    let file = jpeg();
    for board in boards() {
        let mut m = boot(board, &firmware(file.len() as u32));
        load_file(&m, &file);
        m.run_for(GlobalTime::from_nanos(2_000_000))
            .expect("it runs");

        let sr = rd(&m, OUT);
        assert_eq!(sr & (1 << 5), 1 << 5, "{board}: EOCF");
        assert_eq!(sr & (1 << 6), 1 << 6, "{board}: HPDF");
        assert_eq!(sr & (1 << 7), 0, "{board}: COF down");
        assert_eq!(
            rd(&m, OUT + 4) & 0x1f,
            0x1e,
            "{board}: C6 TCIF, BTIF, BRTIF, CTCIF"
        );
        assert_ne!(rd(&m, OUT + 8) & 0b10, 0, "{board}: C7 took the whole file");
        let ispr3 = rd(&m, OUT + 12);
        assert_ne!(ispr3 & (1 << (121 - 96)), 0, "{board}: JPEG_IRQn, 121");
        assert_ne!(ispr3 & (1 << (122 - 96)), 0, "{board}: MDMA_IRQn, 122");
        let confr1 = rd(&m, OUT + 16);
        assert_eq!(confr1 >> 16, 16, "{board}: YSIZE");
        assert_eq!(confr1 & 0xf3, 0x92, "{board}: NF 2, YCbCr, NS 2");
        assert_eq!(rd(&m, OUT + 20), 0x2230, "{board}: CONFR4, 2x2 and NB 3");
        assert_eq!(rd(&m, OUT + 24), (1 << 6) | (1 << 7), "{board}: GISR0");
        assert_eq!(rd(&m, OUT + 28) & 0x1ffff, 0, "{board}: C6 BNDT spent");
        assert_eq!(rd(&m, OUT + 32), 0x61, "{board}: CR bits 12:7 reserved");

        // Y0 Y1 Y2 Y3 Cb Cr, twice; each block flat at 128 + its level.
        for block in 0..12usize {
            let want = 128 + level(block);
            for i in 0..16 {
                let word = rd(&m, MCUS + (block as u32) * 64 + i * 4);
                for b in word.to_le_bytes() {
                    assert!(
                        (i32::from(b) - want).abs() <= 1,
                        "{board}: block {block}: {b} against {want}"
                    );
                }
            }
        }
        assert_eq!(rd(&m, MCUS + OUT_BYTES), 0, "{board}: and nothing past");

        // The DMA2D's RGB565, pixel for pixel against T.871 §7 applied to
        // the samples the codec wrote — wherever in its MCU each one is.
        // TCIF, and neither CEIF nor TEIF (TWIF too: LWR is left at zero).
        assert_eq!(rd(&m, OUT + 36) & 0x23, 0x02, "{board}: DMA2D ISR");
        let byte = |addr: u32| (rd(&m, addr & !3) >> (8 * (addr & 3))) as u8;
        for y in 0..16u32 {
            for x in 0..32u32 {
                let mcu = MCUS + (x / 16) * 384;
                let (lx, ly) = (x % 16, y);
                let block = (ly / 8) * 2 + lx / 8;
                let luma = byte(mcu + block * 64 + (ly % 8) * 8 + lx % 8);
                let c = mcu + 256 + (ly / 2) * 8 + lx / 2;
                let want = rgb565(jfif(luma, byte(c), byte(c + 64)));
                let at = RGB + 2 * (y * 32 + x);
                let got = (rd(&m, at & !3) >> (8 * (at & 3))) & 0xffff;
                assert_eq!(got, want, "{board}: pixel ({x}, {y})");
            }
        }
    }
}

#[test]
fn a_snapshot_mid_decode_restores_to_an_identical_state_hash() {
    let file = jpeg();
    let image = firmware(file.len() as u32);
    let mut m = boot("stm32h747", &image);
    load_file(&m, &file);
    // Part of the way: the codec and both channels set up, the decode under
    // way or about to be.
    m.run_for(GlobalTime::from_nanos(20_000)).expect("it runs");
    let bytes = m.save().expect("the machine snapshots");
    let before = m.state_hash().expect("a hash");
    let mut other = boot("stm32h747", &image);
    other.load(&bytes).expect("the snapshot loads");
    assert_eq!(other.state_hash().expect("a hash"), before);
    for machine in [&mut m, &mut other] {
        machine
            .run_for(GlobalTime::from_nanos(2_000_000))
            .expect("it runs");
    }
    assert_eq!(
        other.state_hash().expect("a hash"),
        m.state_hash().expect("a hash")
    );
    assert_eq!(rd(&other, OUT) & (1 << 5), 1 << 5, "EOCF after the restore");
}
