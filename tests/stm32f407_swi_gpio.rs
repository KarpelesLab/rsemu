//! A secure element on a GPIO pin, driven by firmware bit-banging its single
//! wire.
//!
//! An `atmel.atecc` ordered for the single-wire interface sits on `PD13` of an
//! `stm32f407`, one open-drain net with the board's pull-up, the way the OneKey
//! Touch hangs its secure element on one pin of its STM32 (rsemu #180). A
//! **Cortex-M4 running hand-assembled Thumb-2** toggles that pin as the
//! firmware in the wild does — push-pull with the pad's pull-up, an output to
//! send and an input to listen — through a wake, a command flag, a whole
//! `Read` of the configuration zone and a transmit flag, timing every edge on
//! SysTick, and then samples the pin into SRAM for the answer. This test
//! decodes the samples and checks the part said what it holds.
//!
//! The token timings are DS40002249B §8.1's — designed around one 230.4 kBaud
//! UART frame per token, so a 4.34 µs start pulse, a zero's second pulse one
//! bit after it, a token every 39 µs — and DS40002025A Table 5-1's encodings.
//! What makes it a machine test rather than a unit one is time: the part's
//! answer is edges it drives on its own schedule, and the core only reads them
//! because they land at the virtual instants the scheduler puts them on.

#![cfg(feature = "machine-stm32f407")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::atmel::atecc;
use rsemu::machine::{Machine, catalog};

/// `GPIOD`'s base (RM0090 Table 1).
const GPIOD: u32 = 0x4002_0c00;
/// `RCC_AHB1ENR` (RM0090 §7.3.10).
const RCC_AHB1ENR: u32 = 0x4002_3830;
/// DMA1's base (RM0090 Table 1).
const DMA1: u32 = 0x4002_6000;
/// SysTick's register block (DDI 0403 B3.3).
const SYST: u32 = 0xe000_e010;
/// Where the firmware records the pin's changes.
const RECORD: u32 = 0x2000_1000;
/// Where it leaves its "finished" marker, and after it the record's end.
const MARKER: u32 = 0x2000_0100;
const DONE_MARK: u32 = 0xa5;

/// The core runs on the HSI, 16 MHz, which SysTick counts with
/// `CLKSOURCE = 1` (RM0090 §7.2: SYSCLK comes up on the HSI).
const COUNTS_PER_US: u64 = 16;

const ENTRY: u32 = 0x100;
/// The edge table the firmware plays, in flash.
const TABLE: u32 = 0x400;
const STACK: u32 = 0x2002_0000;

/// The board: an F407 with a single-wire secure element on `PD13`.
const BOARD: &str = r#"
include "stm32f407.machine"
machine "stm32f407-swi" extends "stm32f407" {
  object se "atmel.atecc" {
    clock     = hse / 8
    part      = "atecc608a"
    seed      = 7
    interface = "swi"
  }
  # Two statements because the pin is bidirectional and a `wire` is not: the
  # port drives the net and the part senses it, then the part drives it too
  # and `in13` joins the same copper (the keypad's note in stm32f407.machine).
  wire gpiod.p13 -> se.sda { pull = "up" }
  wire se.sda -> gpiod.in13
}
"#;

// ---------------------------------------------------------------------------
// A very small Thumb-2 assembler: the table `tests/stm32f407_i2c.rs` keeps,
// checkable by hand against DDI 0403 A7.7.
// ---------------------------------------------------------------------------

/// `MOVW Rd, #imm16` — T3, A7.7.76.
fn movw(d: u16, imm16: u16) -> [u16; 2] {
    let i = (imm16 >> 11) & 1;
    let imm4 = (imm16 >> 12) & 0xf;
    let imm3 = (imm16 >> 8) & 7;
    let imm8 = imm16 & 0xff;
    [0xf240 | (i << 10) | imm4, (imm3 << 12) | (d << 8) | imm8]
}

/// `MOVT Rd, #imm16` — T1, A7.7.79.
fn movt(d: u16, imm16: u16) -> [u16; 2] {
    let [a, b] = movw(d, imm16);
    [a | 0x0080, b]
}

/// `STR Rt, [Rn, #imm5*4]` — T1, A7.7.158.
fn str_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6000 | ((off / 4) << 6) | (n << 3) | t
}

/// `LDR Rt, [Rn, #imm5*4]` — T1, A7.7.42.
fn ldr_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6800 | ((off / 4) << 6) | (n << 3) | t
}

/// `MOVS Rd, #imm8` — T1, A7.7.76.
fn movs(d: u16, imm8: u16) -> u16 {
    0x2000 | (d << 8) | imm8
}

/// `ADDS Rd, Rn, #imm3` — T1, A7.7.3.
fn adds(d: u16, n: u16, imm3: u16) -> u16 {
    0x1c00 | (imm3 << 6) | (n << 3) | d
}

/// `SUBS Rd, Rn, Rm` — T1, A7.7.175.
fn subs_reg(d: u16, n: u16, m: u16) -> u16 {
    0x1a00 | (m << 6) | (n << 3) | d
}

/// `LSLS Rd, Rm, #imm5` — T1, A7.7.68. `#0` is `MOVS Rd, Rm`.
fn lsls(d: u16, m: u16, imm5: u16) -> u16 {
    (imm5 << 6) | (m << 3) | d
}

/// `LSRS Rd, Rm, #imm5` — T1, A7.7.70.
fn lsrs(d: u16, m: u16, imm5: u16) -> u16 {
    0x0800 | (imm5 << 6) | (m << 3) | d
}

/// `ANDS Rdn, Rm` — T1, A7.7.9.
fn ands(dn: u16, m: u16) -> u16 {
    0x4000 | (m << 3) | dn
}

/// `ORRS Rdn, Rm` — T1, A7.7.91.
fn orrs(dn: u16, m: u16) -> u16 {
    0x4300 | (m << 3) | dn
}

/// `CMP Rn, Rm` — T1, A7.7.28.
fn cmp_reg(n: u16, m: u16) -> u16 {
    0x4280 | (m << 3) | n
}

/// A conditional branch, `imm8` signed and doubled from `PC` = here + 4.
fn bcond(cond: u16, at: usize, target: usize) -> u16 {
    let delta = (target as isize - (at as isize + 2)) as i16;
    assert!((-128..128).contains(&delta), "branch out of range");
    0xd000 | (cond << 8) | (delta as u16 & 0xff)
}

const EQ: u16 = 0;
const CC: u16 = 3;

/// An unconditional `B`, eleven bits of it.
fn b(at: usize, target: usize) -> u16 {
    let delta = (target as isize - (at as isize + 2)) as i16;
    assert!((-1024..1024).contains(&delta), "branch out of range");
    0xe000 | (delta as u16 & 0x7ff)
}

struct Asm {
    code: Vec<u16>,
}

impl Asm {
    fn at(&self) -> usize {
        self.code.len()
    }

    fn push(&mut self, half: u16) {
        self.code.push(half);
    }

    fn li(&mut self, r: u16, value: u32) {
        self.code.extend(movw(r, value as u16));
        self.code.extend(movt(r, (value >> 16) as u16));
    }

    /// `rd` = SysTick counts since the start, `(r3 - CVR) mod 2^24`: the
    /// counter counts down from `0xFFFFFF` (DDI 0403 B3.3.3).
    fn elapsed(&mut self, rd: u16) {
        self.push(ldr_imm(rd, 1, 8));
        self.push(subs_reg(rd, 3, rd));
        self.push(lsls(rd, rd, 8));
        self.push(lsrs(rd, rd, 8));
    }
}

// ---------------------------------------------------------------------------
// What the firmware plays: the host's edges, from the token definitions
// ---------------------------------------------------------------------------

/// One microsecond in SysTick counts, from a figure in nanoseconds.
fn counts(ns: u64) -> u32 {
    (ns * COUNTS_PER_US / 1000) as u32
}

/// The bit time of the 230.4 kBaud the token timings are built on.
const BIT_NS: u64 = 4_340;
/// One token frame: nine of them.
const TOKEN_NS: u64 = 9 * BIT_NS;

/// The edge table: `(counts << 1) | level`, level 1 to let the line go
/// high and 0 to pull it low, ending in `0xFFFF_FFFF` and then the tick the
/// recording stops on. Returns it and where the transmit flag ends, in ns.
fn edges() -> (Vec<u32>, u64) {
    let mut table = Vec::new();
    let mut edge = |ns: u64, high: bool| table.push((counts(ns) << 1) | u32::from(high));
    let mut t = 100_000;
    // The wake: 100 µs low, past tWLO (DS40002249B §7.1.1), then tWHI.
    edge(t, false);
    edge(t + 100_000, true);
    t += 100_000 + 1_600_000;
    let byte = |t: &mut u64, value: u8, edge: &mut dyn FnMut(u64, bool)| {
        for i in 0..8 {
            edge(*t, false);
            edge(*t + BIT_NS, true);
            if (value >> i) & 1 == 0 {
                edge(*t + 2 * BIT_NS, false);
                edge(*t + 3 * BIT_NS, true);
            }
            *t += TOKEN_NS;
        }
    };
    byte(&mut t, atecc_flag::COMMAND, &mut edge);
    // `Read`, 32 bytes of the configuration zone from block 0.
    for value in atecc::command(atecc::OP_READ, 0x80, 0x0000, &[]) {
        byte(&mut t, value, &mut edge);
    }
    // tEXEC for a `Read` is 1 ms (§9.4); give it five.
    t += 5_000_000;
    byte(&mut t, atecc_flag::TRANSMIT, &mut edge);
    let flag_end = t;
    table.push(0xffff_ffff);
    // Listen for the 35-byte answer and a margin.
    table.push(counts(flag_end + 200_000 + 35 * 8 * TOKEN_NS + 1_000_000));
    (table, flag_end)
}

/// The flag bytes (DS40002249B Table 8-1).
mod atecc_flag {
    pub(super) const COMMAND: u8 = 0x77;
    pub(super) const TRANSMIT: u8 = 0x88;
}

/// The firmware image.
///
/// ```text
///   r0 = GPIOD, r1 = SysTick, r2 = the edge table, r3 = SysTick at start,
///   r7 = the record
///
///   PUPDR13 = pull-up; BSRR = 1 << 13 (high); MODER13 = output, push-pull
///   SYST_RVR = 0xFFFFFF; SYST_CVR = 0; SYST_CSR = ENABLE | CLKSOURCE
///   r3 = SYST_CVR
/// play:
///   r4 = *r2++; if r4 == ~0 goto listen
///   r6 = r4 >> 1; spin while elapsed < r6
///   BSRR = (r4 & 1) ? 1 << 13 : 1 << 29;  goto play
/// listen:
///   MODER = input; r4 = *r2 (the end); r2 = 1 (the line's last level)
/// loop:
///   r5 = (IDR >> 13) & 1
///   if r5 != r2 { r2 = r5; *r7++ = (elapsed << 1) | r5 }
///   if elapsed < r4 goto loop
///   *MARKER = 0xA5; *(MARKER + 4) = r7; b .
/// ```
///
/// With `dma`, it first enables DMA1 stream 0 on channel 0 (`SPI3_RX`,
/// RM0090 Table 42), whose request no peripheral on this board drives: the
/// controller then takes a turn every round on the core's crystal, which is
/// the crystal the part runs from too (rsemu #201).
fn firmware(dma: bool) -> (Vec<u8>, u64) {
    let mut a = Asm { code: Vec::new() };
    if dma {
        // `RCC_AHB1ENR.DMA1EN` (21), keeping what is already set.
        a.li(5, RCC_AHB1ENR);
        a.push(ldr_imm(6, 5, 0));
        a.li(4, 1 << 21);
        a.push(orrs(6, 4));
        a.push(str_imm(6, 5, 0));
        // `S0PAR` = SPI3's `DR`, `S0M0AR` = SRAM, `S0NDTR` = 16, then
        // `S0CR` = `MINC | EN`, peripheral to memory (RM0090 §10.5).
        for (offset, value) in [
            (0x18, 0x4000_3c0c),
            (0x1c, 0x2001_0000),
            (0x14, 16),
            (0x10, (1 << 10) | 1),
        ] {
            a.li(5, DMA1 + offset);
            a.li(6, value);
            a.push(str_imm(6, 5, 0));
        }
    }
    a.li(0, GPIOD);
    a.li(1, SYST);
    // PUPDR (0x0C): pin 13 pull-up.
    a.push(movs(6, 1));
    a.push(lsls(6, 6, 26));
    a.push(str_imm(6, 0, 0x0c));
    // BSRR (0x18): set pin 13, so the output comes up high.
    a.push(movs(6, 1));
    a.push(lsls(6, 6, 13));
    a.push(str_imm(6, 0, 0x18));
    // MODER (0x00): pin 13 an output, everything else an input.
    a.push(movs(6, 1));
    a.push(lsls(6, 6, 26));
    a.push(str_imm(6, 0, 0x00));
    // SysTick: reload 0xFFFFFF, clear, enable on the core clock.
    a.li(6, 0x00ff_ffff);
    a.push(str_imm(6, 1, 4));
    a.push(movs(6, 0));
    a.push(str_imm(6, 1, 8));
    a.push(movs(6, 5));
    a.push(str_imm(6, 1, 0));
    a.push(ldr_imm(3, 1, 8));
    a.li(2, TABLE);
    a.li(7, RECORD);

    let play = a.at();
    a.push(ldr_imm(4, 2, 0));
    a.push(adds(2, 2, 4));
    a.push(adds(6, 4, 1));
    let to_listen = a.at();
    a.push(0); // beq listen
    a.push(lsrs(6, 4, 1));
    let wait = a.at();
    a.elapsed(5);
    a.push(cmp_reg(5, 6));
    let at = a.at();
    a.push(bcond(CC, at, wait));
    a.push(lsls(6, 4, 31));
    let to_pull = a.at();
    a.push(0); // beq pull
    a.push(movs(6, 1));
    a.push(lsls(6, 6, 13));
    a.push(str_imm(6, 0, 0x18));
    let at = a.at();
    a.push(b(at, play));
    let pull = a.at();
    a.code[to_pull] = bcond(EQ, to_pull, pull);
    a.push(movs(6, 1));
    a.push(lsls(6, 6, 29));
    a.push(str_imm(6, 0, 0x18));
    let at = a.at();
    a.push(b(at, play));

    let listen = a.at();
    a.code[to_listen] = bcond(EQ, to_listen, listen);
    a.push(movs(6, 0));
    a.push(str_imm(6, 0, 0x00));
    a.push(ldr_imm(4, 2, 0));
    a.push(movs(2, 1));
    let sample = a.at();
    a.push(ldr_imm(5, 0, 0x10));
    a.push(lsrs(5, 5, 13));
    a.push(movs(6, 1));
    a.push(ands(5, 6));
    a.push(cmp_reg(5, 2));
    let to_same = a.at();
    a.push(0); // beq same
    a.push(lsls(2, 5, 0));
    a.elapsed(6);
    a.push(lsls(6, 6, 1));
    a.push(orrs(6, 5));
    a.push(str_imm(6, 7, 0));
    a.push(adds(7, 7, 4));
    let same = a.at();
    a.code[to_same] = bcond(EQ, to_same, same);
    a.elapsed(6);
    a.push(cmp_reg(6, 4));
    let at = a.at();
    a.push(bcond(CC, at, sample));
    a.li(6, MARKER);
    a.push(movs(5, DONE_MARK as u16));
    a.push(str_imm(5, 6, 0));
    a.push(str_imm(7, 6, 4));
    a.push(0xe7fe); // b .

    let (table, flag_end) = edges();
    let mut image = vec![0u8; TABLE as usize + table.len() * 4];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY | 1).to_le_bytes());
    let entry = ENTRY as usize;
    assert!(
        entry + a.code.len() * 2 <= TABLE as usize,
        "program overlaps its table"
    );
    for (i, half) in a.code.iter().enumerate() {
        image[entry + i * 2..entry + i * 2 + 2].copy_from_slice(&half.to_le_bytes());
    }
    for (i, word) in table.iter().enumerate() {
        let at = TABLE as usize + i * 4;
        image[at..at + 4].copy_from_slice(&word.to_le_bytes());
    }
    (image, flag_end)
}

fn peek32(m: &Machine, addr: u32) -> u32 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .expect("a mapped word") as u32
}

/// Bytes out of the answer's falling edges, in ns: a token per falling edge,
/// a second inside half a token frame making it a zero, least significant
/// bit first.
fn decode(falls: &[u64]) -> Vec<u8> {
    let mut bits = Vec::new();
    let mut i = 0;
    while i < falls.len() {
        if i + 1 < falls.len() && falls[i + 1] - falls[i] < TOKEN_NS / 2 {
            bits.push(false);
            i += 2;
        } else {
            bits.push(true);
            i += 1;
        }
    }
    bits.chunks(8)
        .map(|c| {
            c.iter()
                .enumerate()
                .fold(0u8, |b, (k, &v)| b | (u8::from(v) << k))
        })
        .collect()
}

#[test]
fn firmware_bit_banging_pd13_reads_the_configuration_zone_of_a_single_wire_part() {
    reads_the_configuration_zone(false);
}

/// rsemu #201: the same, with a DMA stream waiting beside the core. The
/// controller's turn makes the crystal a shared one, where the part is not
/// caught up past a round's start; each edge must still reach it where the
/// core drove it.
#[test]
fn a_dma_stream_waiting_beside_the_core_does_not_move_its_edges() {
    reads_the_configuration_zone(true);
}

fn reads_the_configuration_zone(dma: bool) {
    let (image, flag_end) = firmware(dma);
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image);
    let registry = catalog::registry().expect("a registry");
    let mut machine =
        match rsemu::machine::build("stm32f407-swi.machine", BOARD, &registry, &options) {
            Ok(m) => m,
            Err(e) => panic!("the board does not realize: {e}"),
        };
    let mut elapsed = 0u64;
    while peek32(&machine, MARKER) != DONE_MARK && elapsed < 200_000_000 {
        machine
            .run_for(GlobalTime::from_nanos(1_000_000))
            .expect("it runs");
        elapsed += 1_000_000;
    }
    assert_eq!(
        peek32(&machine, MARKER),
        DONE_MARK,
        "the firmware never finished"
    );
    let end = peek32(&machine, MARKER + 4);
    let records: Vec<(u64, bool)> = (RECORD..end)
        .step_by(4)
        .map(|at| {
            let word = peek32(&machine, at);
            (u64::from(word >> 1) * 1000 / COUNTS_PER_US, word & 1 == 0)
        })
        .collect();
    let falls: Vec<u64> = records
        .iter()
        .filter(|(at, low)| *low && *at > flag_end)
        .map(|(at, _)| *at)
        .collect();
    assert!(!falls.is_empty(), "the part never answered on PD13");
    assert!(
        falls[0] >= flag_end + 64_000,
        "the answer began {} ns after the transmit flag, inside tTURNAROUND",
        falls[0] - flag_end
    );
    let answer = decode(&falls);
    assert_eq!(answer.len(), 35, "count, 32 bytes, CRC: {answer:02x?}");
    assert_eq!(usize::from(answer[0]), answer.len());
    assert_eq!(atecc::crc16(&answer[..33]), [answer[33], answer[34]]);
    // The configuration zone's head: the serial number starts `01 23`
    // (DS20005927A §2.2.6), and `I2C_Enable` says a single-wire part.
    assert_eq!(&answer[1..3], &[0x01, 0x23]);
    assert_eq!(answer[1 + atecc::I2C_ENABLE_OFFSET], 0x00);
}
