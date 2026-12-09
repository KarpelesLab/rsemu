//! A wired SPI link delivers a frame as one scheduler event, and nothing on
//! the board can tell (#87).
//!
//! `link = "wired"` drives `SCK`, `MOSI` and the chip selects as real wires.
//! Driven one scheduler event per edge, an eight-bit frame is sixteen
//! wake-ups; when every party on the nets is an SPI part that only cares in
//! what order the levels came (`bus::spi`, *Frame-level delivery*), the
//! peripheral publishes the frame's end as its one event and drives the edges
//! whenever it is caught up. This file holds the claim that the two are the
//! same thing to everything on the board.
//!
//! Each case runs the same firmware on three `stm32l476` boards in step:
//!
//! * `edges` — every SPI kept at one event per edge
//!   (`Stm32Spi::deliver_per_edge`), idle skipping off;
//! * `frames` — the wiring decides, idle skipping off;
//! * `skipping` — the wiring decides, idle skipping on.
//!
//! # What is compared, and where
//!
//! Each slice is cut at its instant (`Machine::step_until`), and after every
//! one the three must agree on the core: its cycle count, its program
//! counter and its whole snapshot chunk, so every value any poll loaded.
//! Wherever the lazily advanced devices stand at one tick on every board
//! they must also agree on the whole-machine state, which covers every net's
//! drive, every slave's shift register and contents, and each SPI's `SR`,
//! FIFOs and frame position; each case must make such a comparison with a
//! frame in flight. The slices are of unrelated lengths, so the boards are
//! compared mid-frame as often as between frames.
//!
//! Two things are left out, and both are where the scheduler's rounds end,
//! which is the one thing frame-level delivery exists to change:
//!
//! * the round-robin cursor in `/sched`, which moves on once a round and so
//!   counts them;
//! * a device's position *between* comparisons where the boards stand at
//!   different ticks: the core ends a cut on an instruction boundary past the
//!   instant, the same one on every board, and whether the devices have been
//!   carried over that overshoot yet depends on whether the core's last
//!   round ended at an edge or at a frame's end. The next access, on either
//!   board, brings them level, and the core's own chunk — compared at every
//!   cut — is what such an access would have shown.
//!
//! The DMA cases feed the SPIs from DMA1, as the Coldcard Mk3 draws its
//! panel (#114): a whole frame on SPI1's transmit channel, a receive and
//! transmit pair on SPI2, transfers cut short by the channel, `SPE` and the
//! chip select. DMA1 serves those requests at the instant the SPI raises
//! them (`st.dma`, *Served on demand*), so it takes no turn beside the core
//! and the SPI's frames stay one event each; each case asserts that it saw
//! one in flight while a channel was enabled.
//!
//! A snapshot taken mid-frame is restored into a fresh board, of each
//! delivery, which must then match the original after every slice.
//!
//! The board adds two slaves to the catalog part:
//!
//! * an SSD1306 on SPI1 in its four-wire mode, with `CS̅` and `D/C̅` on GPIOA
//!   pins the firmware drives — so the panel takes levels from the GPIO in
//!   the middle of the SPI's frames, and has to see them after the bits that
//!   came first;
//! * a W25Q-class NOR flash on SPI2, selected by the peripheral's own `NSS`
//!   (`SSOE`) and answering on MISO, whose requests also reach DMA1.
//!
//! The firmware is a small interpreter of register operations (see
//! [`FIRMWARE`]) with an SPI1 interrupt handler that feeds `DR` from a
//! buffer, so a case reads as the register accesses it makes. Register
//! addresses and bits from ST RM0351 Rev 11 (RCC §6.4, GPIO §8.5, DMA §11.6,
//! SPI §42.6) and the W25Q128JV datasheet's `9Fh`, `06h`, `02h` and `03h`.
//! No emulator source of any licence was consulted.

#![cfg(all(
    feature = "machine-stm32l476",
    feature = "dev-ssd1306",
    feature = "dev-flash-spinor"
))]

use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::arm::v7m::ArmV7m;
use rsemu::dev::stm32::spi::Stm32Spi;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32l476";

const RCC_AHB1ENR: u32 = 0x4002_1048;
const RCC_AHB2ENR: u32 = 0x4002_104c;
const RCC_APB1ENR1: u32 = 0x4002_1058;
const RCC_APB2ENR: u32 = 0x4002_1060;
/// `DMA1EN`, with `FLASHEN` (bit 8), which `AHB1ENR` resets with.
const AHB1ENR_DMA1: u32 = 0x101;
const AHB2ENR_GPIOA: u32 = 1 << 0;
const APB1ENR1_SPI2: u32 = 1 << 14;
const APB2ENR_SPI1: u32 = 1 << 12;

const GPIOA_MODER: u32 = 0x4800_0000;
const GPIOA_BSRR: u32 = 0x4800_0018;
/// PA3 (`D/C̅`) and PA4 (`CS̅`) as outputs; the rest at their reset modes.
const GPIOA_MODER_OUT: u32 = 0xabff_fd7f;
const DC: u32 = 1 << 3;
const CS: u32 = 1 << 4;
/// PA5 in alternate-function mode, then as an output: the reconfiguration
/// the GPIO-routed board makes mid-frame.
const GPIOA_MODER_AF5: u32 = 0xabff_f97f;
const GPIOA_MODER_OUT5: u32 = 0xabff_f57f;

const NVIC_ISER1: u32 = 0xe000_e104;
/// SPI1 is IRQ 35.
const ISER1_SPI1: u32 = 1 << 3;

const DMA1_ISR: u32 = 0x4002_0000;
const DMA1_CSELR: u32 = 0x4002_00a8;
/// Channels 4 and 5 on request 1: SPI2's receive and transmit.
const CSELR_SPI2: u32 = (1 << 12) | (1 << 16);
const DMA1_CCR4: u32 = 0x4002_0044;
const DMA1_CNDTR4: u32 = 0x4002_0048;
const DMA1_CPAR4: u32 = 0x4002_004c;
const DMA1_CMAR4: u32 = 0x4002_0050;
const DMA1_CCR5: u32 = 0x4002_0058;
const DMA1_CNDTR5: u32 = 0x4002_005c;
const DMA1_CPAR5: u32 = 0x4002_0060;
const DMA1_CMAR5: u32 = 0x4002_0064;
const TCIF4: u32 = 1 << 13;
/// Channel 3 on request 1: SPI1's transmit, the Coldcard Mk3's display path.
const CSELR_SPI1_TX: u32 = 1 << 8;
const DMA1_CCR3: u32 = 0x4002_0030;
const DMA1_CNDTR3: u32 = 0x4002_0034;
const DMA1_CPAR3: u32 = 0x4002_0038;
const DMA1_CMAR3: u32 = 0x4002_003c;
const TCIF3: u32 = 1 << 9;
/// What the Mk3's firmware writes to `CCR3`: `EN`, `TCIE`, `HTIE`, `TEIE`,
/// `DIR`, `MINC` (no NVIC line is enabled here, so nothing is taken).
const CCR_TX_MK3: u32 = 0x9f;
/// `MINC`, `EN`: peripheral to memory, a byte at a time.
const CCR_RX: u32 = 0x81;
/// `DIR`, `MINC`, `EN`: memory to peripheral.
const CCR_TX: u32 = 0x91;

const SPI1: u32 = 0x4001_3000;
const SPI2: u32 = 0x4000_3800;
const CR1: u32 = 0x00;
const CR2: u32 = 0x04;
const SR: u32 = 0x08;
const DR: u32 = 0x0c;
const CPHA: u32 = 1 << 0;
const CPOL: u32 = 1 << 1;
const MSTR: u32 = 1 << 2;
/// `BR` = 1: `fPCLK / 4`, so an eight-bit frame is 32 core cycles and 16
/// edges two cycles apart.
const BR4: u32 = 1 << 3;
/// `BR` = 5: `fPCLK / 64`, an eight-bit frame of 512 core cycles — long
/// enough for a poll of `SR` to settle and be skipped, and for most of the
/// scheduler's grid to fall inside a frame.
const BR64: u32 = 5 << 3;
const SPE: u32 = 1 << 6;
const SSI: u32 = 1 << 8;
const SSM: u32 = 1 << 9;
const RXDMAEN: u32 = 1 << 0;
const TXDMAEN: u32 = 1 << 1;
const SSOE: u32 = 1 << 2;
const RXNEIE: u32 = 1 << 6;
const TXEIE: u32 = 1 << 7;
const DS8: u32 = 7 << 8;
const DS16: u32 = 15 << 8;
const FRXTH: u32 = 1 << 12;
const RXNE: u32 = 1 << 0;
const TXE: u32 = 1 << 1;
const BSY: u32 = 1 << 7;

/// SRAM1: how many bytes `take` has logged, and the bytes from `+0x10`.
const COUNT: u32 = 0x2000_0100;
const LOG: u64 = 0x2000_0110;
/// The interrupt handler's pointer, count and done flag, and how many bytes
/// it drained from the receive side.
const ISR_PTR: u32 = 0x2000_0200;
const ISR_LEFT: u32 = 0x2000_0204;
const ISR_DONE: u32 = 0x2000_0208;
/// Buffers: what goes out, what comes back by DMA.
const TX_BUF: u32 = 0x2000_1000;
const RX_BUF: u32 = 0x2000_1100;
/// A whole 128×64 SSD1306 frame, as the Mk3 keeps one.
const FRAME_BUF: u32 = 0x2000_2000;
const FRAME_BYTES: usize = 1024;
/// Where the script says it has finished.
const PHASE: u32 = 0x2000_0300;
const DONE: u32 = 9;

/// The firmware: a vector table whose entry 51 (IRQ 35, SPI1) is a handler,
/// and an interpreter of the script at `0x08000200` — three words an
/// operation: what to do, an address, a value.
///
/// ```text
/// 0d2: reset:   ldr r7, =0x08000200 ; ldr r3, =0x20000100
/// 0d6: next:    ldmia r7!, {r0, r1, r2} ; dispatch on r0
///      1 write:   str  r2, [r1]          7 write8:  strb r2, [r1]
///      8 write16: strh r2, [r1]          2 set:     poll until [r1] & r2
///      5 clear:   poll until !([r1] & r2)
///      3 take:    ldrb from [r1], append to the log at 0x20000110
///      4 spin:    ldr [r1], r2 times     0 halt:    b .
/// 128: spi1_isr: SR.RXNE → ldrb DR, count it at 0x2000020c;
///               SR.TXE and CR2.TXEIE → the next byte of [0x20000200]
///               while [0x20000204] lasts, else clear TXEIE and set
///               [0x20000208]
/// ```
///
/// Assembled with GNU `as -mcpu=cortex-m4 -mthumb`, linked at `0x08000000`.
const FIRMWARE: [u8; FIRMWARE_BYTES] = [
    0x00, 0x80, 0x01, 0x20, 0xd3, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08,
    0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08,
    0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08,
    0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08,
    0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08,
    0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08,
    0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08,
    0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08,
    0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08,
    0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08,
    0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08,
    0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08,
    0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0xd1, 0x00, 0x00, 0x08, 0x29, 0x01, 0x00, 0x08,
    0xfe, 0xe7, 0x2a, 0x4f, 0x2a, 0x4b, 0x07, 0xcf, 0x01, 0x28, 0x0c, 0xd0, 0x02, 0x28, 0x10, 0xd0,
    0x03, 0x28, 0x16, 0xd0, 0x04, 0x28, 0x1b, 0xd0, 0x05, 0x28, 0x0e, 0xd0, 0x07, 0x28, 0x04, 0xd0,
    0x08, 0x28, 0x04, 0xd0, 0xfe, 0xe7, 0x0a, 0x60, 0xed, 0xe7, 0x0a, 0x70, 0xeb, 0xe7, 0x0a, 0x80,
    0xe9, 0xe7, 0x0c, 0x68, 0x14, 0x42, 0xfc, 0xd0, 0xe5, 0xe7, 0x0c, 0x68, 0x14, 0x42, 0xfc, 0xd1,
    0xe1, 0xe7, 0x0c, 0x78, 0x1d, 0x68, 0x5e, 0x19, 0x34, 0x74, 0x01, 0x35, 0x1d, 0x60, 0xda, 0xe7,
    0x0c, 0x68, 0x01, 0x3a, 0xfc, 0xd1, 0xd6, 0xe7, 0x16, 0x48, 0x81, 0x68, 0x11, 0xf0, 0x01, 0x0f,
    0x04, 0xd0, 0x02, 0x7b, 0x14, 0x4b, 0x1a, 0x68, 0x01, 0x32, 0x1a, 0x60, 0x11, 0xf0, 0x02, 0x0f,
    0x1a, 0xd0, 0x42, 0x68, 0x12, 0xf0, 0x80, 0x0f, 0x16, 0xd0, 0x10, 0x4b, 0xd3, 0xf8, 0x04, 0xc0,
    0xbc, 0xf1, 0x00, 0x0f, 0x0b, 0xd0, 0xac, 0xf1, 0x01, 0x0c, 0xc3, 0xf8, 0x04, 0xc0, 0xd3, 0xf8,
    0x00, 0xc0, 0x1c, 0xf8, 0x01, 0x1b, 0xc3, 0xf8, 0x00, 0xc0, 0x01, 0x73, 0x70, 0x47, 0x22, 0xf0,
    0x80, 0x02, 0x42, 0x60, 0x01, 0x22, 0x9a, 0x60, 0x70, 0x47, 0x00, 0x00, 0x00, 0x02, 0x00, 0x08,
    0x00, 0x01, 0x00, 0x20, 0x00, 0x30, 0x01, 0x40, 0x0c, 0x02, 0x00, 0x20, 0x00, 0x02, 0x00, 0x20,
];
const FIRMWARE_BYTES: usize = 400;
/// Where the script starts in the image.
const SCRIPT_AT: usize = 0x200;

#[derive(Default)]
struct Script(Vec<u8>);

impl Script {
    fn op(&mut self, op: u32, addr: u32, value: u32) -> &mut Script {
        for word in [op, addr, value] {
            self.0.extend_from_slice(&word.to_le_bytes());
        }
        self
    }
    fn write(&mut self, addr: u32, value: u32) -> &mut Script {
        self.op(1, addr, value)
    }
    fn write8(&mut self, addr: u32, value: u32) -> &mut Script {
        self.op(7, addr, value)
    }
    fn write16(&mut self, addr: u32, value: u32) -> &mut Script {
        self.op(8, addr, value)
    }
    fn until_set(&mut self, addr: u32, mask: u32) -> &mut Script {
        self.op(2, addr, mask)
    }
    fn until_clear(&mut self, addr: u32, mask: u32) -> &mut Script {
        self.op(5, addr, mask)
    }
    fn take(&mut self, addr: u32) -> &mut Script {
        self.op(3, addr, 0)
    }
    fn spin(&mut self, addr: u32, times: u32) -> &mut Script {
        self.op(4, addr, times)
    }
    /// Store `bytes` at `at`, a word at a time.
    fn buffer(&mut self, at: u32, bytes: &[u8]) -> &mut Script {
        for (i, chunk) in bytes.chunks(4).enumerate() {
            let mut word = [0u8; 4];
            word[..chunk.len()].copy_from_slice(chunk);
            self.write(at + 4 * i as u32, u32::from_le_bytes(word));
        }
        self
    }
    fn image(&self) -> Vec<u8> {
        let mut image = FIRMWARE.to_vec();
        image.resize(SCRIPT_AT, 0);
        image.extend_from_slice(&self.0);
        image.extend_from_slice(&[0; 12]);
        image
    }
}

/// The firmware's prologue: clocks, the GPIO pins, both SPIs' framing.
fn prologue(s: &mut Script) {
    s.spin(RCC_AHB2ENR, 3000)
        .write(RCC_AHB2ENR, AHB2ENR_GPIOA)
        .write(RCC_APB2ENR, APB2ENR_SPI1)
        .write(RCC_APB1ENR1, APB1ENR1_SPI2)
        .write(GPIOA_BSRR, CS | DC)
        .write(GPIOA_MODER, GPIOA_MODER_OUT);
}

/// SPI1 as the panel's master in `mode` at baud-rate code `br`, eight-bit
/// frames, `NSS` by software.
fn panel_on(s: &mut Script, mode: u32, cr2: u32, br: u32) {
    s.write(SPI1 + CR2, DS8 | FRXTH | cr2)
        .write(SPI1 + CR1, MSTR | SSM | SSI | br | SPE | mode);
}

/// Send `bytes` to the panel, polling `TXE` for each, with `D/C̅` at `dc`.
fn panel_send(s: &mut Script, dc: bool, bytes: &[u8]) {
    s.write(GPIOA_BSRR, if dc { DC } else { DC << 16 })
        .write(GPIOA_BSRR, CS << 16);
    for &b in bytes {
        s.until_set(SPI1 + SR, TXE).write8(SPI1 + DR, u32::from(b));
    }
    // `BSY` is polled from the middle of the last frame.
    s.until_clear(SPI1 + SR, BSY).write(GPIOA_BSRR, CS);
    // The panel has no MISO; drain what the master clocked in anyway.
    for _ in 0..4 {
        s.spin(SPI1 + SR, 1);
    }
}

/// The SSD1306's own power-up: display off, charge pump, display on, then a
/// page of GDDRAM in horizontal addressing (SSD1306 §10).
const PANEL_INIT: [u8; 8] = [0xae, 0x8d, 0x14, 0x20, 0x00, 0xaf, 0x21, 0x00];
const PANEL_DATA: [u8; 12] = [
    0xff, 0x81, 0xbd, 0xa5, 0xa5, 0xbd, 0x81, 0xff, 0x00, 0x3c, 0x42, 0x81,
];

/// One flash command on SPI2: `SPE` up (which drops `NSS`), the bytes, every
/// reply taken, `SPE` down (which raises it and commits the command).
fn flash_command(s: &mut Script, cr1: u32, cr2: u32, bytes: &[u8], wide: bool) {
    s.write(SPI2 + CR2, cr2).write(SPI2 + CR1, cr1 | SPE);
    if wide {
        for pair in bytes.chunks(2) {
            let word = u32::from(pair[0]) << 8 | u32::from(*pair.get(1).unwrap_or(&0));
            s.until_set(SPI2 + SR, TXE).write16(SPI2 + DR, word);
            s.until_set(SPI2 + SR, RXNE).take(SPI2 + DR);
        }
    } else {
        for &b in bytes {
            s.until_set(SPI2 + SR, TXE).write8(SPI2 + DR, u32::from(b));
            s.until_set(SPI2 + SR, RXNE).take(SPI2 + DR);
        }
    }
    s.until_clear(SPI2 + SR, BSY).write(SPI2 + CR1, cr1);
}

/// What the board file is given: the two slaves, and for `routed` SPI3's
/// clock through a GPIO pad — an observer that must keep it at one event per
/// edge.
fn source(routed: bool) -> String {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut text = entry.source.to_owned();
    let end = text.rfind('}').expect("a machine block");
    let mut extra = String::from(
        "  object oled \"solomon.ssd1306\" { interface = \"spi4\" }\n\
         \x20 wire spi1.sck  -> oled.sck\n\
         \x20 wire spi1.mosi -> oled.mosi\n\
         \x20 wire gpioa.p4  -> oled.cs\n\
         \x20 wire gpioa.p3  -> oled.dc\n\
         \x20 object nor \"flash.spinor\" { size = 1M }\n\
         \x20 wire spi2.sck  -> nor.sck\n\
         \x20 wire spi2.mosi -> nor.mosi\n\
         \x20 wire spi2.nss  -> nor.cs\n\
         \x20 wire nor.miso  -> spi2.miso\n",
    );
    if routed {
        extra.push_str(
            "  object nor3 \"flash.spinor\" { size = 1M }\n\
             \x20 wire spi3.sck  -> gpioa.af5\n\
             \x20 wire gpioa.p5  -> nor3.sck\n\
             \x20 wire spi3.mosi -> nor3.mosi\n\
             \x20 wire spi3.nss  -> nor3.cs\n\
             \x20 wire nor3.miso -> spi3.miso\n",
        );
    }
    text.insert_str(end, &extra);
    text
}

struct Board {
    machine: Machine,
    cpu: Arc<ArmV7m>,
    spis: Vec<Arc<Stm32Spi>>,
}

/// How a board delivers its SPI frames.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Delivery {
    /// One event per edge, idle skipping off.
    Edges,
    /// What the wiring allows, idle skipping off.
    Frames,
    /// What the wiring allows, idle skipping on.
    Skipping,
}

const DELIVERIES: [Delivery; 3] = [Delivery::Edges, Delivery::Frames, Delivery::Skipping];

fn boot(image: &[u8], routed: bool, delivery: Delivery) -> Board {
    let cores: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let spis: Arc<Captured<Stm32Spi>> = Arc::new(Captured::new());
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    let kept = Arc::clone(&cores);
    options.bindings.replace("cpu.arm.v7m", move |props| {
        let cpu = Arc::new(ArmV7m::from_props(props)?);
        cpu.set_idle_skip(delivery == Delivery::Skipping);
        kept.push(&cpu);
        Ok(cpu)
    });
    let kept = Arc::clone(&spis);
    options.bindings.replace("stm32.spi", move |props| {
        let spi = Arc::new(Stm32Spi::new(props)?);
        spi.deliver_per_edge(delivery == Delivery::Edges);
        kept.push(&spi);
        Ok(spi)
    });
    options.realize.media.insert("firmware", image.to_vec());
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(BOARD, &source(routed), &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    let cpu = cores.all().pop().expect("one core");
    Board {
        machine,
        cpu,
        spis: spis.all(),
    }
}

fn peek(m: &Machine, addr: u32) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("peek {addr:#x}: {e:?}"))
}

fn log(m: &Machine) -> Vec<u8> {
    (0..peek(m, COUNT))
        .map(|i| {
            m.space("mem")
                .expect("mem")
                .read(LOG + i, Width::U8, MemAttrs::DEBUG)
                .expect("SRAM1") as u8
        })
        .collect()
}

/// Slice lengths in nanoseconds: none a multiple of another, of a frame or of
/// the scheduler's round, so the boards are compared at every sort of place —
/// mid-frame most of all. Each a whole number of the 4 MHz clock's 250 ns
/// ticks, so a cut never falls inside a tick of the trees the SPIs count in.
const SLICE_NS: [u64; 5] = [7_250, 1_000, 13_250, 2_750, 31_000];

/// The polled panel transfer, long enough to cross several of the
/// scheduler's rounds.
fn polled_panel() -> Script {
    let mut s = script();
    panel_on(&mut s, 0, 0, BR64);
    panel_send(&mut s, false, &PANEL_INIT);
    for _ in 0..4 {
        panel_send(&mut s, true, &PANEL_DATA);
    }
    s
}

/// What [`agree`] found.
struct Outcome {
    log: Vec<u8>,
    /// The panel's snapshot chunk at the end, GDDRAM and all.
    panel: Vec<u8>,
    /// Skips the `skipping` board took.
    skips: u64,
    /// Whether each SPI of the `frames` board delivered frame-level.
    frame_level: Vec<bool>,
    /// Rounds SPI2's events ended on the `edges` board and on the `frames`
    /// board.
    spi2_round_ends: [u64; 2],
    /// Whether each SPI of the `frames` board was seen delivering
    /// frame-level with a frame in flight while a DMA1 channel was enabled —
    /// a round the controller would once have crowded into one event per
    /// edge.
    dma_frame_level: Vec<bool>,
}

/// A machine's snapshot, hashed two ways.
struct MachineState {
    /// FNV-1a over every chunk, with the scheduler's round-robin position
    /// taken out — see [`MachineState::differing`] for why.
    hash: u64,
    /// The chunks, by path.
    chunks: Vec<(String, Vec<u8>)>,
}

/// Where the round-robin cursor sits in the `/sched` chunk:
/// `machine::save_sched` writes the instant (16 bytes), the event sequence
/// counter (8), then the cursor (8).
const CURSOR_AT: std::ops::Range<usize> = 24..32;

fn machine_state(m: &Machine) -> MachineState {
    let bytes = m.save().expect("a snapshot");
    let reader = rsemu::core::state::StateReader::new(&bytes).expect("it parses");
    let mut chunks = Vec::new();
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for info in reader.chunks() {
        let mut data = reader.load_raw(info.path).expect("a chunk").2.to_vec();
        if info.path == "/sched" {
            // Which runnable goes first next round. It moves on once a round,
            // so it counts the rounds run — and running fewer of them is the
            // whole of what frame-level delivery changes. On this board one
            // runnable executes per round — DMA1 serves the SPIs' requests as
            // they rise and takes no turn — so which goes first decides
            // nothing.
            data[CURSOR_AT].fill(0);
        }
        for byte in info.path.bytes().chain(data.iter().copied()) {
            hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3);
        }
        chunks.push((info.path.to_owned(), data));
    }
    MachineState { hash, chunks }
}

/// Where the lazily advanced devices on the core's tree stand: the domain
/// tick each of the three SPIs and a basic timer save first.
fn positions(state: &MachineState) -> Vec<&[u8]> {
    ["spi1", "spi2", "spi3"]
        .iter()
        .map(|path| &state.chunk(path).expect("an SPI")[..8])
        .chain(std::iter::once(
            &state.chunk("tim6").expect("TIM6")[213..221],
        ))
        .collect()
}

impl MachineState {
    /// The chunk at `path`.
    fn chunk(&self, path: &str) -> Option<&[u8]> {
        self.chunks
            .iter()
            .find(|(p, _)| p == path)
            .map(|(_, data)| data.as_slice())
    }

    /// The chunks that differ from `other`'s, for a failure message.
    fn differing(&self, other: &MachineState) -> Vec<String> {
        self.chunks
            .iter()
            .zip(&other.chunks)
            .filter(|(a, b)| a != b)
            .map(|(a, b)| {
                let at = a.1.iter().zip(&b.1).position(|(x, y)| x != y).unwrap_or(0);
                format!(
                    "{} at {at}: {:?} vs {:?}",
                    a.0,
                    &a.1[at..(at + 12).min(a.1.len())],
                    &b.1[at..(at + 12).min(b.1.len())]
                )
            })
            .collect()
    }
}

/// Run `script` on the three boards in step to the end, comparing after
/// every slice.
fn agree(case: &str, script: &mut Script, routed: bool) -> Outcome {
    script.write(PHASE, DONE);
    let image = script.image();
    let mut boards: Vec<Board> = DELIVERIES
        .iter()
        .map(|&d| boot(&image, routed, d))
        .collect();
    let (mut compared, mut mid_frame, mut at_ns) = (0, 0, 0);
    let mut dma_frame_level = vec![false; boards[1].spis.len()];
    for n in 0.. {
        assert!(n < 20_000, "{case}: the script did not finish");
        at_ns += SLICE_NS[n % SLICE_NS.len()];
        let deadline = GlobalTime::from_nanos(at_ns);
        for b in &mut boards {
            // Cut at the instant, not at the end of the round it falls in:
            // where rounds end is the one thing the two deliveries differ in —
            // at every edge, or at every frame's end — so `run_for` would
            // leave each board at a different last round end.
            b.machine.step_until(deadline).expect("it runs");
        }
        let edges = (boards[0].cpu.cycles(), boards[0].cpu.pc());
        let states: Vec<MachineState> = boards.iter().map(|b| machine_state(&b.machine)).collect();
        for ((b, d), state) in boards.iter().zip(DELIVERIES).zip(&states).skip(1) {
            assert_eq!(
                (b.cpu.cycles(), b.cpu.pc()),
                edges,
                "{case}: (cycles, pc) after slice {n}, {d:?} against per-edge"
            );
            // Everything the core holds — every register, so every value its
            // polls loaded — at every cut.
            assert_eq!(
                state.chunk("cpu"),
                states[0].chunk("cpu"),
                "{case}: the core after slice {n}, {d:?} against per-edge"
            );
            // The rest wherever the lazily advanced devices stand at one
            // tick on every board. The core ends a cut on an instruction
            // boundary past the instant, the same one on every board; whether
            // the devices have been carried over that overshoot yet, or wait
            // for the next access to be, depends on where the core's last
            // round ended — at an edge or at a frame's end — so a board can
            // have every device a tick or three short of the others, with an
            // edge or a timer tick still to come that the next access, on any
            // board, delivers first.
            if positions(state) == positions(&states[0]) {
                assert_eq!(
                    state.hash,
                    states[0].hash,
                    "{case}: the state hash after slice {n}, {d:?} against per-edge; chunks \
                     that differ: {:?}",
                    states[0].differing(state)
                );
            }
        }
        if states.iter().all(|s| positions(s) == positions(&states[0])) {
            compared += 1;
            if spi_edges(&boards[0].machine)
                .iter()
                .any(|e| e.is_some_and(|e| e > 0))
            {
                mid_frame += 1;
            }
        }
        if dma1_enabled(&boards[1].machine) {
            let edges = spi_edges(&boards[1].machine);
            for (i, spi) in boards[1].spis.iter().enumerate() {
                if edges.get(i).copied().flatten().is_some() && spi.frame_level() {
                    dma_frame_level[i] = true;
                }
            }
        }
        if peek(&boards[0].machine, PHASE) == u64::from(DONE) {
            break;
        }
    }
    let logs: Vec<Vec<u8>> = boards.iter().map(|b| log(&b.machine)).collect();
    assert!(
        logs.iter().all(|l| *l == logs[0]),
        "{case}: what the firmware logged"
    );
    assert_eq!(boards[0].cpu.idle_stats().0, 0, "{case}: skipping is off");
    assert!(
        mid_frame > 0,
        "{case}: of {compared} comparisons none was made with a frame in flight"
    );
    Outcome {
        log: logs[0].clone(),
        panel: machine_state(&boards[0].machine)
            .chunk("oled")
            .expect("the panel")
            .to_vec(),
        skips: boards[2].cpu.idle_stats().0,
        frame_level: boards[1].spis.iter().map(|s| s.frame_level()).collect(),
        spi2_round_ends: [
            ended_by(&boards[0].machine, "spi2"),
            ended_by(&boards[1].machine, "spi2"),
        ],
        dma_frame_level,
    }
}

/// How many rounds the device at `path` ended with an event of its own.
fn ended_by(m: &Machine, path: &str) -> u64 {
    let (_, ends) = m.scheduler().round_stats();
    m.devices()
        .iter()
        .find(|d| d.path() == path)
        .and_then(|d| ends.get(d.lazy()?.index()).copied())
        .unwrap_or(0)
}

/// A script with the prologue already in it.
fn script() -> Script {
    let mut s = Script::default();
    prologue(&mut s);
    s
}

#[test]
fn a_polled_panel_transfer_is_the_same_frame_by_frame() {
    let out = agree("polled", &mut polled_panel(), false);
    assert_eq!(out.frame_level, [true, true, true], "every SPI frame-level");
    assert!(
        out.panel.windows(PANEL_DATA.len()).any(|w| w == PANEL_DATA),
        "the panel's GDDRAM holds what was sent"
    );
    assert!(out.skips > 0, "a poll of `SR` mid-frame was skipped");
}

#[test]
fn every_mode_and_both_frame_widths_on_the_flash() {
    for mode in [0, CPHA, CPOL, CPOL | CPHA] {
        for wide in [false, true] {
            let mut s = script();
            let cr1 = MSTR | BR4 | mode;
            let ds = if wide { DS16 } else { DS8 | FRXTH };
            // JEDEC id, then write-enable and a page program, then a read of
            // what was programmed — each its own chip-select frame.
            flash_command(&mut s, cr1, ds | SSOE, &[0x9f, 0, 0, 0], wide);
            flash_command(&mut s, cr1, ds | SSOE, &[0x06, 0], wide);
            flash_command(
                &mut s,
                cr1,
                ds | SSOE,
                &[0x02, 0, 0x10, 0, 0xde, 0xad, 0xbe, 0xef],
                wide,
            );
            flash_command(
                &mut s,
                cr1,
                ds | SSOE,
                &[0x03, 0, 0x10, 0, 0, 0, 0, 0],
                wide,
            );
            let case = format!("flash, mode {mode}, wide {wide}");
            let out = agree(&case, &mut s, false);
            assert!(out.frame_level[1], "{case}: SPI2 frame-level");
            assert!(!out.log.is_empty(), "{case}: the replies were taken");
            if mode == 0 && !wide {
                // Mode 0 and eight bits is the part's own framing, so the
                // replies mean something: the id, then the bytes programmed.
                assert_eq!(&out.log[1..4], &[0xef, 0x40, 0x14], "{case}: the JEDEC id");
                assert_eq!(&out.log[out.log.len() - 4..], &[0xde, 0xad, 0xbe, 0xef]);
            }
        }
    }
}

/// A driver programming and erasing the NOR and polling its status in
/// between, `TXE` and `RXNE` polled for every byte and no interrupt or DMA
/// enable, is the per-edge machine at every cut (#219) — and SPI2's frame
/// ends are no scheduler events at all: the flash declares that nothing but
/// its master sees it (`SpiSlave::seen_only_through_master`), so it takes
/// each frame at the next poll of `SR` or at `NSS`'s edge, which a write of
/// `CR1` makes.
///
/// W25Q128JV datasheet rev. F §8.2.5 (`06h`), §8.2.4 (`05h`, the status
/// repeated while CS stays low), §8.2.13 (`02h`), §8.2.15 (`20h`), §8.2.6
/// (`03h`).
#[test]
fn a_polled_program_and_erase_is_the_same_frame_by_frame() {
    let mut s = script();
    let (cr1, cr2) = (MSTR | BR4, DS8 | FRXTH | SSOE);
    let poll = |s: &mut Script| {
        for _ in 0..3 {
            flash_command(s, cr1, cr2, &[0x05, 0, 0], false);
        }
    };
    flash_command(&mut s, cr1, cr2, &[0x06], false);
    flash_command(
        &mut s,
        cr1,
        cr2,
        &[0x02, 0, 0x20, 0, 0x12, 0x34, 0x56, 0x78],
        false,
    );
    poll(&mut s);
    flash_command(&mut s, cr1, cr2, &[0x03, 0, 0x20, 0, 0, 0, 0, 0], false);
    flash_command(&mut s, cr1, cr2, &[0x06], false);
    flash_command(&mut s, cr1, cr2, &[0x20, 0, 0x20, 0], false);
    poll(&mut s);
    flash_command(&mut s, cr1, cr2, &[0x03, 0, 0x20, 0, 0, 0, 0, 0], false);
    let out = agree("polled program and erase", &mut s, false);
    assert!(out.frame_level[1], "SPI2 frame-level");
    let log = &out.log;
    // Each status poll answers zero twice — not busy, write enable clear —
    // then the program reads back, and after the erase the page is ones.
    assert_eq!(&log[log.len() - 4..], &[0xff; 4], "erased");
    let programmed = log.windows(4).position(|w| w == [0x12, 0x34, 0x56, 0x78]);
    assert!(programmed.is_some(), "programmed: {log:x?}");
    let [edges, frames] = out.spi2_round_ends;
    assert!(edges > 300, "SPI2 ended {edges} rounds edge by edge");
    assert_eq!(frames, 0, "SPI2 ended rounds frame by frame");
}

#[test]
fn a_dma_transfer_is_the_same_frame_by_frame() {
    let mut s = script();
    s.buffer(TX_BUF, &[0x9f, 0, 0, 0, 0x03, 0, 0, 0])
        .write(RCC_AHB1ENR, AHB1ENR_DMA1)
        .write(DMA1_CSELR, CSELR_SPI2)
        .write(SPI2 + CR2, DS8 | FRXTH | SSOE | RXDMAEN)
        .write(DMA1_CPAR4, SPI2 + DR)
        .write(DMA1_CMAR4, RX_BUF)
        .write(DMA1_CNDTR4, 4)
        .write(DMA1_CCR4, CCR_RX)
        .write(DMA1_CPAR5, SPI2 + DR)
        .write(DMA1_CMAR5, TX_BUF)
        .write(DMA1_CNDTR5, 4)
        .write(DMA1_CCR5, CCR_TX)
        .write(SPI2 + CR2, DS8 | FRXTH | SSOE | RXDMAEN | TXDMAEN)
        .write(SPI2 + CR1, MSTR | BR4 | SPE)
        // `BSY` polled while the channel is still feeding the FIFO.
        .until_set(DMA1_ISR, TCIF4)
        .until_clear(SPI2 + SR, BSY)
        .write(SPI2 + CR1, MSTR | BR4)
        .take(RX_BUF + 1)
        .take(RX_BUF + 2)
        .take(RX_BUF + 3);
    let out = agree("dma", &mut s, false);
    assert_eq!(out.log, [0xef, 0x40, 0x14], "the JEDEC id came in by DMA");
    assert!(
        out.dma_frame_level[1],
        "SPI2 delivered frame-level while its channels were enabled"
    );
    // DMA1 serves SPI2's requests at the instant SPI2 raises them, so it
    // takes no turn on the core's crystal and the frames stay one event
    // each. Served in its turn instead, as it once was, this case fails
    // twice over: SPI2 drops to one event per edge for every crowded round,
    // and at the same cycle the core's poll loads a different value than on
    // a per-edge board, because DMA1 served a frame-long round only after
    // the core had run all of it.
}

#[test]
fn an_interrupt_driven_transfer_is_the_same_frame_by_frame() {
    let mut s = script();
    let bytes: Vec<u8> = PANEL_INIT.iter().chain(&PANEL_DATA).copied().collect();
    s.buffer(TX_BUF, &bytes)
        .write(ISR_PTR, TX_BUF)
        .write(ISR_LEFT, bytes.len() as u32)
        .write(ISR_DONE, 0)
        .write(NVIC_ISER1, ISER1_SPI1)
        .write(GPIOA_BSRR, CS << 16);
    panel_on(&mut s, CPOL | CPHA, TXEIE | RXNEIE, BR4);
    s.until_set(ISR_DONE, 1)
        .until_clear(SPI1 + SR, BSY)
        .write(GPIOA_BSRR, CS);
    let out = agree("interrupt", &mut s, false);
    assert!(out.frame_level[0], "SPI1 frame-level");
}

#[test]
fn a_frame_cut_short_by_its_pins_is_the_same_frame_by_frame() {
    let mut s = script();
    panel_on(&mut s, 0, 0, BR4);
    // The chip select and `D/C̅` move under a frame in flight, from the GPIO,
    // with nothing read from the SPI first.
    s.write(GPIOA_BSRR, CS << 16).write8(SPI1 + DR, 0xa5);
    s.write(GPIOA_BSRR, DC).write(GPIOA_BSRR, CS);
    s.write(GPIOA_BSRR, CS << 16)
        .write8(SPI1 + DR, 0x5a)
        .write8(SPI1 + DR, 0x3c);
    s.spin(GPIOA_BSRR, 3).write(GPIOA_BSRR, DC << 16);
    s.until_clear(SPI1 + SR, BSY).write(GPIOA_BSRR, CS);
    // The chip select falls under a frame already going: the panel takes
    // only the bits clocked after it, and how many that is depends on the
    // edges before it having been delivered first. Slow frames, so the
    // interpreter's few dozen cycles between the two writes are inside one.
    s.write(SPI1 + CR1, MSTR | SSM | SSI | BR64 | SPE);
    for delay in 1..7 {
        s.write8(SPI1 + DR, 0x81)
            .spin(GPIOA_BSRR, delay)
            .write(GPIOA_BSRR, CS << 16)
            .until_clear(SPI1 + SR, BSY)
            .write(GPIOA_BSRR, CS);
    }
    // `D/C̅` flips at a sweep of moments around the end of a slow frame, so
    // that some flips land between the byte's last bit, where the panel
    // samples it, and the frame's end.
    for delay in (60..140).step_by(3) {
        s.write(GPIOA_BSRR, (CS << 16) | (DC << 16))
            .write8(SPI1 + DR, 0x40)
            .spin(GPIOA_BSRR, delay)
            .write(GPIOA_BSRR, DC)
            .until_clear(SPI1 + SR, BSY)
            .write(GPIOA_BSRR, CS);
    }
    // `SPE` cleared under a frame: the frame stops where it is.
    s.write(SPI1 + CR1, MSTR | SSM | SSI | BR4 | SPE);
    s.write(GPIOA_BSRR, CS << 16).write8(SPI1 + DR, 0xff);
    s.write(SPI1 + CR1, MSTR | SSM | SSI | BR4);
    s.write(GPIOA_BSRR, CS);
    // SPI2's clock gate shut and opened under a frame.
    s.write(SPI2 + CR2, DS8 | FRXTH | SSOE)
        .write(SPI2 + CR1, MSTR | BR4 | SPE)
        .write8(SPI2 + DR, 0x9f)
        .write(RCC_APB1ENR1, 0)
        .spin(GPIOA_BSRR, 4)
        .write(RCC_APB1ENR1, APB1ENR1_SPI2)
        .until_clear(SPI2 + SR, BSY)
        .write(SPI2 + CR1, MSTR | BR4);
    let out = agree("cut short", &mut s, false);
    assert_eq!(
        out.frame_level[..2],
        [true, true],
        "SPI1 and SPI2 frame-level"
    );
}

#[test]
fn a_clock_through_a_gpio_pad_keeps_one_event_per_edge() {
    let mut s = script();
    let spi3 = 0x4000_3c00;
    s.write(RCC_APB1ENR1, APB1ENR1_SPI2 | (1 << 15))
        .write(GPIOA_MODER, GPIOA_MODER_AF5)
        .write(spi3 + CR2, DS8 | FRXTH | SSOE)
        .write(spi3 + CR1, MSTR | BR4 | SPE)
        .write8(spi3 + DR, 0x9f)
        .write8(spi3 + DR, 0x00)
        // PA5 leaves its alternate function under the frame.
        .write(GPIOA_MODER, GPIOA_MODER_OUT5)
        .until_clear(spi3 + SR, BSY)
        .write(spi3 + CR1, MSTR | BR4);
    let out = agree("routed", &mut s, true);
    assert_eq!(
        out.frame_level,
        [true, true, false],
        "SPI3's clock reaches a GPIO pad, which could see each edge"
    );
}

/// How many edges each SPI's frame in flight has made, from the snapshot
/// chunks, or `None` between frames.
///
/// `stm32.spi` writes its tick (8 bytes), ten sixteen-bit registers and
/// buffers, `tx_pending`, the shift register (2), then `busy` at 31, and the
/// edge count at 41 after `crc_frame` and the start tick. Read by position
/// because the frame position has no register of its own.
fn spi_edges(m: &Machine) -> [Option<u32>; 3] {
    let bytes = m.save().expect("a snapshot");
    let reader = rsemu::core::state::StateReader::new(&bytes).expect("it parses");
    ["spi1", "spi2", "spi3"].map(|path| {
        let data = reader.load_raw(path).expect("an SPI").2;
        let edges = u32::from_le_bytes(data[41..45].try_into().expect("four bytes"));
        (data[31] != 0).then_some(edges)
    })
}

/// Whether any DMA1 channel has `EN` set.
fn dma1_enabled(m: &Machine) -> bool {
    (0..7).any(|n| peek(m, 0x4002_0008 + 0x14 * n) & 1 != 0)
}

/// The pattern the panel's frame buffer is filled with.
fn frame_pattern() -> Vec<u8> {
    (0..FRAME_BYTES)
        .map(|i| (i as u8).wrapping_mul(37).wrapping_add(11))
        .collect()
}

/// Arm DMA1 channel 3 to send `count` bytes from `FRAME_BUF` to SPI1's `DR`,
/// the Mk3's way: `CSELR`, the count, the two addresses, then `TXDMAEN` and
/// `CCR3`.
fn panel_dma(s: &mut Script, count: u32) {
    s.write(DMA1_CCR3, 0)
        .write(DMA1_CSELR, CSELR_SPI1_TX)
        .write(DMA1_CNDTR3, count)
        .write(DMA1_CPAR3, SPI1 + DR)
        .write(DMA1_CMAR3, FRAME_BUF)
        .write(SPI1 + CR2, DS8 | FRXTH | TXDMAEN)
        .write(DMA1_CCR3, CCR_TX_MK3);
}

/// What the Coldcard Mk3 does to draw (#114): commands polled with `D/C̅`
/// low, then the whole frame by DMA1 channel 3 with `D/C̅` high and `CS̅` from
/// GPIOA, waiting on `TCIF3` and then `BSY`.
#[test]
fn a_whole_panel_frame_by_dma_is_the_same_frame_by_frame() {
    let mut s = script();
    let frame = frame_pattern();
    s.buffer(FRAME_BUF, &frame).write(RCC_AHB1ENR, AHB1ENR_DMA1);
    panel_on(&mut s, 0, 0, BR4);
    panel_send(&mut s, false, &PANEL_INIT);
    s.write(GPIOA_BSRR, DC).write(GPIOA_BSRR, CS << 16);
    panel_dma(&mut s, FRAME_BYTES as u32);
    // Polled the way a driver waits for its transfer: a loop on `ISR` that
    // `core::idle` may skip, bounded by the SPI's frame ends.
    s.until_set(DMA1_ISR, TCIF3)
        .until_clear(SPI1 + SR, BSY)
        .write(GPIOA_BSRR, CS)
        .write(DMA1_CCR3, 0)
        .write(SPI1 + CR2, DS8 | FRXTH);
    let out = agree("panel by dma", &mut s, false);
    assert!(
        out.dma_frame_level[0],
        "SPI1 delivered frame-level while DMA1 fed it"
    );
    assert!(
        out.panel.windows(64).any(|w| w == &frame[256..320]),
        "the panel's GDDRAM holds the frame"
    );
    assert!(out.skips > 0, "the wait on `TCIF3` was skipped");
}

/// A read of the NOR flash by an RX and TX channel pair, long enough to span
/// many of the scheduler's rounds: a page programmed by polling first, then
/// read back by DMA while the core polls `CNDTR4`.
#[test]
fn a_dma_flash_read_is_the_same_frame_by_frame() {
    let data: Vec<u8> = (0..32u8).map(|i| i.wrapping_mul(29) ^ 0x5a).collect();
    let mut s = script();
    let cr1 = MSTR | BR4;
    flash_command(&mut s, cr1, DS8 | FRXTH | SSOE, &[0x06, 0], false);
    let mut program = vec![0x02, 0, 0x20, 0];
    program.extend_from_slice(&data);
    flash_command(&mut s, cr1, DS8 | FRXTH | SSOE, &program, false);
    let mut read = vec![0x03, 0, 0x20, 0];
    read.extend(std::iter::repeat_n(0, data.len()));
    let count = read.len() as u32;
    s.buffer(TX_BUF, &read)
        .write(RCC_AHB1ENR, AHB1ENR_DMA1)
        .write(DMA1_CSELR, CSELR_SPI2)
        .write(SPI2 + CR2, DS8 | FRXTH | SSOE | RXDMAEN)
        .write(DMA1_CPAR4, SPI2 + DR)
        .write(DMA1_CMAR4, RX_BUF)
        .write(DMA1_CNDTR4, count)
        .write(DMA1_CCR4, CCR_RX)
        .write(DMA1_CPAR5, SPI2 + DR)
        .write(DMA1_CMAR5, TX_BUF)
        .write(DMA1_CNDTR5, count)
        .write(DMA1_CCR5, CCR_TX)
        .write(SPI2 + CR2, DS8 | FRXTH | SSOE | RXDMAEN | TXDMAEN)
        .write(SPI2 + CR1, cr1 | SPE)
        // `CNDTR4` polled while the pair is moving: every value it passes
        // through is loaded at a cycle the boards must agree on.
        .until_clear(DMA1_CNDTR4, 0xffff)
        .until_clear(SPI2 + SR, BSY)
        .write(SPI2 + CR1, cr1)
        .write(DMA1_CCR4, 0)
        .write(DMA1_CCR5, 0);
    for i in 0..data.len() as u32 {
        s.take(RX_BUF + 4 + i);
    }
    let out = agree("flash read by dma", &mut s, false);
    assert_eq!(
        out.log[out.log.len() - data.len()..],
        data[..],
        "the page came back by DMA"
    );
    assert!(out.dma_frame_level[1], "SPI2 frame-level under DMA");
}

/// A DMA transfer to the panel stopped under a frame three ways: the channel
/// disabled, `SPE` cleared, and the chip select raised from the GPIO — each
/// at a sweep of moments, so some land mid-frame and some between frames.
#[test]
fn a_dma_transfer_cut_short_is_the_same_frame_by_frame() {
    let mut s = script();
    s.buffer(FRAME_BUF, &frame_pattern()[..256])
        .write(RCC_AHB1ENR, AHB1ENR_DMA1);
    panel_on(&mut s, 0, 0, BR64);
    s.write(GPIOA_BSRR, DC);
    for delay in [1, 4, 9, 17] {
        // The channel disabled: the FIFO drains what it was given.
        s.write(GPIOA_BSRR, CS << 16);
        panel_dma(&mut s, 64);
        s.spin(GPIOA_BSRR, delay)
            .write(DMA1_CCR3, 0)
            .until_clear(SPI1 + SR, BSY)
            .write(GPIOA_BSRR, CS);
        // `SPE` cleared: the frame stops where it is and the channel waits.
        s.write(GPIOA_BSRR, CS << 16);
        panel_dma(&mut s, 64);
        s.spin(GPIOA_BSRR, delay)
            .write(SPI1 + CR1, MSTR | SSM | SSI | BR64)
            .write(DMA1_CCR3, 0)
            .write(GPIOA_BSRR, CS)
            .write(SPI1 + CR1, MSTR | SSM | SSI | BR64 | SPE);
        // The chip select raised under the transfer, which goes on: the
        // panel takes the bits before it and ignores the rest.
        s.write(GPIOA_BSRR, CS << 16);
        panel_dma(&mut s, 16);
        s.spin(GPIOA_BSRR, delay)
            .write(GPIOA_BSRR, CS)
            .until_set(DMA1_ISR, TCIF3)
            .until_clear(SPI1 + SR, BSY)
            .write(DMA1_CCR3, 0);
    }
    s.write(SPI1 + CR2, DS8 | FRXTH);
    let out = agree("dma cut short", &mut s, false);
    assert!(out.dma_frame_level[0], "SPI1 frame-level under DMA");
}

#[test]
fn a_snapshot_taken_mid_frame_carries_on_the_same() {
    // A snapshot is taken where a round ended, which is what a host's save
    // button gets: per-edge rounds end at every edge, frame-level ones at
    // frame ends and on the scheduler's grid, which falls anywhere in a
    // frame.
    let mut script = polled_panel();
    script.write(PHASE, DONE);
    let image = script.image();
    for delivery in [Delivery::Edges, Delivery::Frames] {
        let mut a = boot(&image, false, delivery);
        let mut b: Option<Board> = None;
        let mut restored = 0;
        for n in 0..20_000 {
            let slice = GlobalTime::from_nanos(SLICE_NS[n % SLICE_NS.len()] * 7);
            a.machine.run_for(slice).expect("it runs");
            if let Some(b) = b.as_mut() {
                b.machine.run_for(slice).expect("it runs");
                assert_eq!(
                    b.machine.state_hash().expect("deterministic"),
                    a.machine.state_hash().expect("deterministic"),
                    "{delivery:?}: the restored board after slice {n}"
                );
            }
            if peek(&a.machine, PHASE) == u64::from(DONE) {
                break;
            }
            if restored < 12 && spi_edges(&a.machine)[0].is_some_and(|e| e > 0) {
                // The board in step is replaced by one restored from a
                // snapshot of the original, taken with a frame in flight.
                let saved = a.machine.save().expect("a snapshot");
                let mut fresh = boot(&image, false, delivery);
                fresh.machine.load(&saved).expect("it restores");
                assert_eq!(
                    fresh.machine.state_hash().expect("deterministic"),
                    a.machine.state_hash().expect("deterministic"),
                    "{delivery:?}: the board as restored after slice {n}: {:?}",
                    machine_state(&a.machine).differing(&machine_state(&fresh.machine))
                );
                b = Some(fresh);
                restored += 1;
            }
        }
        assert_eq!(
            peek(&a.machine, PHASE),
            u64::from(DONE),
            "{delivery:?}: it finished"
        );
        assert!(restored > 0, "{delivery:?}: a snapshot was taken mid-frame");
    }
}
