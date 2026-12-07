//! A single-wire secure element bit-banged by a Cortex-M7 at 400 MHz while a
//! DMA stream waits on a request: the edges must reach the part where the
//! core wrote them (rsemu #201).
//!
//! The firmware is `tests/stm32f407_swi_gpio.rs`'s — a wake, a command flag, a
//! whole `Read` of the configuration zone, a transmit flag, then the pin
//! sampled for the answer — timed on `DWT_CYCCNT`, as OneKey's own driver
//! times it, on an `stm32h747` brought to 400 MHz from PLL1 on the 25 MHz
//! HSE. The variants add what the firmware that failed had besides — SysTick
//! interrupting at 1 kHz, PLL2/PLL3 running — and the thing that broke it: a
//! DMA1 stream enabled on a request line that has not risen. A stream fed
//! through DMAMUX1 is not served on demand, so the controller takes a turn
//! every round on the crystal the core and the part both run from, and on a
//! crystal two runnables share nothing is caught up past a round's start:
//! every edge the core drove in a round reached the part stamped with the
//! round's first tick (`LazyHandle::input_tick` is what places it now).
//!
//! The token timings are DS40002249B §8.1's and the encodings DS40002025A
//! Table 5-1's, as in the F407 test; the clock tree is RM0399 §8.7 (the
//! `PLLCKSELR`, `PLL1DIVR`, `PLLCFGR`, `D1CFGR` and `CFGR` fields), the DWT
//! DDI 0403 C1.8 and the DMA's stream registers RM0399 §16.5.

#![cfg(all(feature = "machine-stm32h747", feature = "dev-atecc"))]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::atmel::atecc;
use rsemu::machine::{Machine, catalog};

/// `GPIOD`'s base (`D3_AHB1PERIPH_BASE + 0x0C00`).
const GPIOD: u32 = 0x5802_0c00;
/// The DWT's register block: `CTRL` at +0, `CYCCNT` at +4 (DDI 0403 C1.8).
const DWT: u32 = 0xe000_1000;
/// `DEMCR` (DDI 0403 C1.6.5): `TRCENA` (24) is the DWT's master switch.
const DEMCR: u32 = 0xe000_edfc;
/// SysTick's register block (DDI 0403 B3.3).
const SYST: u32 = 0xe000_e010;
const RCC: u32 = 0x5802_4400;
const PWR: u32 = 0x5802_4800;
const FLASH_ACR: u32 = 0x5200_2000;
const DMA1: u32 = 0x4002_0000;
const DMAMUX1: u32 = 0x4002_0800;

/// Where the firmware records the pin's changes.
const RECORD: u32 = 0x2000_1000;
/// Where it leaves its "finished" marker, and after it the record's end.
const MARKER: u32 = 0x2000_0100;
const DONE_MARK: u32 = 0xa5;

/// Where the image sits: the flash at `FLASH_BANK1_BASE`, `VTOR`'s reset
/// value on this board.
const FLASH: u32 = 0x0800_0000;
const ENTRY: u32 = 0x400;
/// The SysTick handler, which only returns.
const HANDLER: u32 = 0x300;
/// The edge table the firmware plays, in flash.
const TABLE: u32 = 0x1000;
const STACK: u32 = 0x2002_0000;

/// The board: an H747 with a single-wire secure element on `PD13`, wired as
/// the OneKey Touch wires its own.
const BOARD: &str = r#"
include "stm32h747.machine"
machine "stm32h747-swi" extends "stm32h747" {
  object se "atmel.atecc" {
    clock     = hse-osc * 1000000 / hse
    part      = "atecc608a"
    seed      = 7
    interface = "swi"
  }
  wire gpiod.p13 -> se.sda { pull = "up" }
  wire se.sda -> gpiod.in13
}
"#;

/// What the firmware does besides bit-banging.
#[derive(Debug, Clone, Copy)]
struct Setup {
    /// PLL1 to 400 MHz from the HSE; otherwise the reset HSI's 64 MHz.
    pll: bool,
    /// PLL2 and PLL3 on as well.
    pll23: bool,
    /// SysTick at 1 kHz with its interrupt.
    systick: bool,
    /// DMA1 stream 0 enabled on SPI1's receive request, which never rises.
    dma: bool,
}

impl Setup {
    fn mhz(self) -> u64 {
        if self.pll { 400 } else { 64 }
    }
}

// ---------------------------------------------------------------------------
// A very small Thumb-2 assembler (DDI 0403 A7.7), as the F407 test keeps it.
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
const NE: u16 = 1;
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

    /// `*addr = value`, through `r5` and `r6`.
    fn poke(&mut self, addr: u32, value: u32) {
        self.li(5, addr);
        self.li(6, value);
        self.push(str_imm(6, 5, 0));
    }

    /// Spin until `*addr & mask == mask`, through `r4`-`r6`.
    fn wait_set(&mut self, addr: u32, mask: u32) {
        self.li(5, addr);
        self.li(4, mask);
        let top = self.at();
        self.push(ldr_imm(6, 5, 0));
        self.push(ands(6, 4));
        self.push(cmp_reg(6, 4));
        let at = self.at();
        self.push(bcond(NE, at, top));
    }

    /// `rd` = core cycles since the start: `DWT_CYCCNT - r3`.
    fn elapsed(&mut self, rd: u16) {
        self.push(ldr_imm(rd, 1, 4));
        self.push(subs_reg(rd, rd, 3));
    }
}

// ---------------------------------------------------------------------------
// What the firmware plays: the host's edges, from the token definitions
// ---------------------------------------------------------------------------

/// The bit time of the 230.4 kBaud the token timings are built on.
const BIT_NS: u64 = 4_340;
/// One token frame: nine of them.
const TOKEN_NS: u64 = 9 * BIT_NS;

/// The edge table, in core cycles: `(cycles << 1) | level`, level 1 to let
/// the line go high and 0 to pull it low, ending in `0xFFFF_FFFF` and then
/// the cycle the recording stops on. Returns it and where the transmit flag
/// ends, in ns.
fn edges(mhz: u64) -> (Vec<u32>, u64) {
    let counts = |ns: u64| (ns * mhz / 1000) as u32;
    let mut table = Vec::new();
    let mut edge = |ns: u64, high: bool| table.push((counts(ns) << 1) | u32::from(high));
    let mut t = 100_000;
    // The wake: 60 µs low, tWLO (DS40002249B §7.1.1), as OneKey's driver
    // sends it; then tWHI.
    edge(t, false);
    edge(t + 60_000, true);
    t += 60_000 + 1_600_000;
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
    byte(&mut t, 0x77, &mut edge);
    for value in atecc::command(atecc::OP_READ, 0x80, 0x0000, &[]) {
        byte(&mut t, value, &mut edge);
    }
    t += 5_000_000;
    byte(&mut t, 0x88, &mut edge);
    let flag_end = t;
    table.push(0xffff_ffff);
    table.push(counts(flag_end + 200_000 + 35 * 8 * TOKEN_NS + 1_000_000));
    (table, flag_end)
}

/// The firmware image: the clock tree, the distractions, then the F407
/// test's play-and-listen loop timed on `DWT_CYCCNT`.
fn firmware(setup: Setup) -> (Vec<u8>, u64) {
    let mut a = Asm { code: Vec::new() };
    if setup.pll {
        // The LDO as the supply (`HAL_PWREx_ConfigSupply`), and wait for it.
        a.poke(PWR + 0x0c, 0x02);
        a.wait_set(PWR + 0x04, 1 << 13);
        // HSE on.
        a.poke(RCC, 0x0000_c025 | (1 << 16));
        a.wait_set(RCC, 1 << 17);
        // PLL1 from the HSE: /5 = 5 MHz, x160 = 800 MHz VCO, P /2 = 400 MHz.
        a.poke(RCC + 0x28, 0x0202_0000 | (5 << 4) | 2);
        a.poke(RCC + 0x30, 159 | (1 << 9) | (3 << 16) | (1 << 24));
        a.poke(RCC + 0x2c, 0x01ff_0008);
        let on = if setup.pll23 {
            (1 << 24) | (1 << 26) | (1 << 28)
        } else {
            1 << 24
        };
        a.poke(RCC, 0x0000_c025 | (1 << 16) | on);
        a.wait_set(RCC, 1 << 25);
        if setup.pll23 {
            a.wait_set(RCC, (1 << 27) | (1 << 29));
        }
        // HCLK = CPU clock / 2, APB3 / 2: the OneKey's `D1CFGR`.
        a.poke(RCC + 0x18, 0x48);
        a.poke(FLASH_ACR, 0x24);
        // SYSCLK from PLL1, and wait for SWS to say so.
        a.poke(RCC + 0x10, 3);
        a.wait_set(RCC + 0x10, 3 << 3);
    }
    if setup.dma {
        // DMA1 on; DMAMUX1 channel 0 to `spi1_rx_dma` (37); stream 0 from
        // SPI1's RXDR into AXI SRAM, sixteen bytes, enabled. SPI1 is off, so
        // its request never rises.
        a.poke(RCC + 0xd8, 1);
        a.poke(DMAMUX1, 37);
        a.poke(DMA1 + 0x18, 0x4001_3030);
        a.poke(DMA1 + 0x1c, 0x2400_0000);
        a.poke(DMA1 + 0x14, 16);
        a.poke(DMA1 + 0x10, (1 << 10) | 1);
    }
    if setup.systick {
        let reload = (setup.mhz() * 1000 - 1) as u32;
        a.poke(SYST + 4, reload);
        a.poke(SYST + 8, 0);
        a.poke(SYST, 7);
    }
    // GPIOD's clock (`RCC_AHB4ENR.GPIODEN`).
    a.poke(RCC + 0xe0, 1 << 3);
    // The cycle counter.
    a.poke(DEMCR, 1 << 24);
    a.poke(DWT, 1);
    a.li(0, GPIOD);
    a.li(1, DWT);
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
    a.push(ldr_imm(3, 1, 4));
    a.li(2, FLASH + TABLE);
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

    let (table, flag_end) = edges(setup.mhz());
    let mut image = vec![0u8; TABLE as usize + table.len() * 4];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&((FLASH + ENTRY) | 1).to_le_bytes());
    // SysTick, exception 15.
    image[60..64].copy_from_slice(&((FLASH + HANDLER) | 1).to_le_bytes());
    let handler = HANDLER as usize;
    image[handler..handler + 2].copy_from_slice(&0x4770u16.to_le_bytes()); // bx lr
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

/// Bytes out of the answer's falling edges, in ns, as the F407 test decodes
/// them.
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

/// Run the firmware for `setup` and check the part answered its `Read`.
fn reads_the_configuration_zone(setup: Setup) {
    let (image, flag_end) = firmware(setup);
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image);
    if let Ok(engine) = std::env::var("RSEMU_V7M_ENGINE") {
        options
            .resolve
            .params
            .push((String::from("engine"), engine));
    }
    let registry = catalog::registry().expect("a registry");
    let mut machine =
        match rsemu::machine::build("stm32h747-swi.machine", BOARD, &registry, &options) {
            Ok(m) => m,
            Err(e) => panic!("the board does not realize: {e}"),
        };
    let mut elapsed = 0u64;
    while peek32(&machine, MARKER) != DONE_MARK && elapsed < 100_000_000 {
        machine
            .run_for(GlobalTime::from_nanos(1_000_000))
            .expect("it runs");
        elapsed += 1_000_000;
    }
    assert_eq!(
        peek32(&machine, MARKER),
        DONE_MARK,
        "{setup:?}: the firmware never finished"
    );
    let end = peek32(&machine, MARKER + 4);
    let falls: Vec<u64> = (RECORD..end)
        .step_by(4)
        .map(|at| peek32(&machine, at))
        .filter(|word| word & 1 == 0)
        .map(|word| u64::from(word >> 1) * 1000 / setup.mhz())
        .filter(|at| *at > flag_end)
        .collect();
    assert!(!falls.is_empty(), "{setup:?}: the part never answered");
    let answer = decode(&falls);
    assert_eq!(answer.len(), 35, "{setup:?}: {answer:02x?}");
    assert_eq!(usize::from(answer[0]), answer.len());
    assert_eq!(atecc::crc16(&answer[..33]), [answer[33], answer[34]]);
    assert_eq!(&answer[1..3], &[0x01, 0x23]);
}

#[test]
fn edges_reach_the_part_at_64_mhz() {
    reads_the_configuration_zone(Setup {
        pll: false,
        pll23: false,
        systick: false,
        dma: false,
    });
}

#[test]
fn edges_reach_the_part_at_400_mhz() {
    reads_the_configuration_zone(Setup {
        pll: true,
        pll23: false,
        systick: false,
        dma: false,
    });
}

#[test]
fn edges_reach_the_part_with_systick_and_pll2_pll3() {
    reads_the_configuration_zone(Setup {
        pll: true,
        pll23: true,
        systick: true,
        dma: false,
    });
}

#[test]
fn edges_reach_the_part_while_a_dma_stream_waits() {
    reads_the_configuration_zone(Setup {
        pll: true,
        pll23: true,
        systick: true,
        dma: true,
    });
}
