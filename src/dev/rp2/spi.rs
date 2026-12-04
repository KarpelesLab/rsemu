//! An RP2350 SPI controller (`SPI0`, `SPI1`; datasheet §12.3).
//!
//! The RP2350's SPI is an ARM PrimeCell Synchronous Serial Port, PL022 —
//! the block Arm DDI 0194 describes — behind the same bus interposer the
//! UARTs sit behind. This is that block as a master on [`crate::bus::spi`].
//!
//! # Registers
//!
//! | Offset | Name | Reset | |
//! | --- | --- | --- | --- |
//! | `0x000` | `SSPCR0` | `0` | `DSS` (frame bits − 1), `FRF`, `SPO`, `SPH`, `SCR` |
//! | `0x004` | `SSPCR1` | `0` | `LBM`, `SSE`, `MS`, `SOD` |
//! | `0x008` | `SSPDR` | — | a write pushes the TX FIFO, a read pops the RX FIFO |
//! | `0x00c` | `SSPSR` | `0x3` | `TFE`, `TNF`, `RNE`, `RFF`, `BSY` |
//! | `0x010` | `SSPCPSR` | `0` | `CPSDVSR`; bit 0 reads zero |
//! | `0x014` | `SSPIMSC` | `0` | `RORIM`, `RTIM`, `RXIM`, `TXIM` |
//! | `0x018` | `SSPRIS` | `0x8` | the same four, raw |
//! | `0x01c` | `SSPMIS` | `0` | `SSPRIS & SSPIMSC` |
//! | `0x020` | `SSPICR` | `0` | write one to clear `RORIC`, `RTIC` |
//! | `0x024` | `SSPDMACR` | `0` | `RXDMAE`, `TXDMAE` |
//! | `0xfe0`… | `SSPPERIPHID0-3`, `SSPPCELLID0-3` | | `0x22 0x10 0x34 0x00`, `0x0d 0xf0 0x05 0xb1` |
//!
//! Both FIFOs are eight frames deep. Every other offset reads zero and
//! ignores writes.
//!
//! # The bus interposer (datasheet §2.1.3)
//!
//! As for [`uart`](super::uart): an XOR/SET/CLR alias write is a read of the
//! register, the operation, and a write back, and the read half is made
//! without side effects — an alias write to `SSPDR` does not pop the receive
//! FIFO on its way to transmitting. `SSPICR` reads zero, so the SET alias
//! clears the interrupts written and the CLR alias clears none. pico-sdk
//! reaches `SSPCR0`, `SSPCR1` and `SSPDMACR` through aliases
//! (`hw_set_bits`/`hw_clear_bits`/`hw_write_masked`), where the sequence is
//! exact.
//!
//! # Time
//!
//! The object's `clock` is clk_peri, and a frame costs
//! `(DSS + 1) × CPSDVSR × (1 + SCR)` of its ticks — the PL022's bit rate is
//! `SSPCLK / (CPSDVSR × (1 + SCR))`. The link to the targets is
//! transactional: **the whole word is exchanged with the selected target at
//! the moment its frame starts shifting, and the received word enters the RX
//! FIFO one frame time later.** Between the two `BSY` is set, and the next
//! frame starts exactly where the last one ended for as long as the TX FIFO
//! supplies one.
//!
//! That is the choice `stm32.spi` (`dev::stm32::spi`) makes and for its
//! reason: firmware polls `BSY`/`TNF`/`RNE`, a FIFO only fills up if frames
//! take time, the receive timeout is a number of bit periods, and the frame
//! output below is a function of whether frames are back to back. An
//! instantaneous model answers the blocking SDK calls and gets all four of
//! those wrong. `CPSDVSR` below 2 — its reset value is zero, where the
//! hardware has no bit clock at all — is counted as 2 so that a frame always
//! ends.
//!
//! The targets stay on the named bus ([`Link::Wired`](crate::bus::spi::Link)
//! is not offered), and what the pins decide is whether the controller is
//! connected to it. The pins also carry the frame itself, bit by bit, to
//! whoever watches them, and a frame can be received from them: see "On the
//! wire" below.
//!
//! # The pins (datasheet §9.4, Table 677)
//!
//! `io` names the `rp.io-bank0` the controller's signals are on and `index`
//! says which SPI this is; pin function 1 then carries RX, CSn, SCK and TX
//! on the four pins of a group. With `io` given, a frame reaches the bus
//! only through muxed pins:
//!
//! * **SCK.** With no pin carrying the clock out — none selects it, or its
//!   pad is isolated or has its output disabled
//!   ([`PinFunction::carried`]) — the target is never clocked: no word is
//!   exchanged, and the frame still takes its time and fills the RX FIFO,
//!   as the PL022 neither knows nor cares.
//! * **TX.** With SCK out and no pin carrying TX, the target is clocked and
//!   shifts in zeros.
//! * **RX.** The received word is the target's only if some pin selects RX
//!   with its input buffer enabled. With none it is all zeros — the OR of
//!   no inputs (§9.4) — and with one but no clock it is that pin's own
//!   level in every bit.
//! * **CSn.** `SSPFSS` selects the `cs` target only while a pin carries it.
//!
//! A firmware that forgets `gpio_set_function` reads zeros, as on the part.
//! Without `io` the controller is always connected, as before pins existed.
//!
//! # On the wire
//!
//! **Nobody watching**, the pins cost nothing: CSn follows `SSPFSS` frame by
//! frame, and SCK and TX are worked out only when software reads them (below).
//!
//! **A master's SCK or TX pin observed** — a wire on it (a jumper, a probe),
//! an enabled GPIO interrupt, a PIO program sampling it; see
//! [`pins`](super::pins), "Waveforms" — and each frame is the Motorola
//! waveform of DDI 0194 §2.4.6–2.4.9 on those pins, an event an edge: every
//! bit has the clock at `SPO` for one half and away from it for the other
//! (the second half with `SPH` clear, the first with it set), and TX holds
//! each bit, most significant first, for its whole time. `clocks` names the
//! `rp.clocks` whose clk_peri and clk_sys rates place an edge on the bank's
//! clock; without it the two are taken as equal.
//!
//! **A master's RX pin driven from outside the chip** — a wire into it —
//! and the word a frame receives is the one sampled on that pin in the
//! middle of each bit, not the named bus's. Something that answers the
//! clock it sees on the pins — the other controller as a slave, a PIO
//! program — is thereby heard.
//!
//! **A slave** (`SSPCR1.MS`, pico-sdk's `spi_set_slave`) has no clock of
//! its own: it is clocked by the edges that arrive on its SCK pin while its
//! CSn pin is low (and, like the part, is always selected with no CSn pin
//! muxed, the OR of no inputs being low). It samples its RX pin on the
//! capturing edge and moves its TX pin on the other; a word of `DSS + 1`
//! bits enters the RX FIFO (or sets `RORRIS` if that is full); and once
//! selected its idle shifter takes the next word from the TX FIFO, sending
//! zeros when there is none. It drives TX only while selected with `SOD`
//! clear. So `spi/spi_master_slave` of pico-examples works with the two
//! controllers of one chip jumpered together.
//!
//! **A pin read by software while nobody observes it** shows the frame all
//! the same, at the instant of the read: each frame is placed on the pins'
//! clock as it starts, watched or not, and a read of `GPIO_IN` or a pin's
//! `STATUS` asks for the level there — so is `INTR`'s raw edge latch
//! ([`pins`](super::pins), "Waveforms"). Nothing is scheduled for it.
//!
//! What is approximate: `SSPFSS` between two back-to-back frames with `SPH`
//! clear rises and falls on the same tick — two edges to anything wired to
//! it, and no width for something sampling it; the idle TX level is low
//! rather than the last bit sent.
//!
//! # Chip select, both ways
//!
//! A target is an object on the same named bus (`bus = "spi0"`) with a chip
//! select number of its own (`cs = N`). What asserts that chip select is a
//! board's decision, and a board file says it in one of two ways:
//!
//! * **A GPIO**, which is what nearly all pico-sdk code does: the controller
//!   has eight inputs `csn0`…`csn7`, active low as the pin on the part is,
//!   and a wire into `csnN` selects chip select `N` of this controller's bus
//!   while it is low.
//!
//!   ```text
//!   object nor "flash.spinor" { size = 1M, bus = "spi0", cs = 0 }
//!   wire io_bank0.gpio17 -> spi0.csn0 { pull = "up" }
//!   ```
//!
//!   The pull-up is the resistor a board fits for the same reason: until
//!   firmware drives the pin it floats, and a floating wire reads low.
//!
//! * **`SSPFSS`**, the PL022's own frame output, when a pin has the SPI CSn
//!   function: `cs = N` on the controller names the chip select it drives.
//!   In Motorola format with `SPH` clear it is low for each frame and
//!   *pulsed high between consecutive frames*; with `SPH` set it stays low
//!   while frames are back to back and rises when the TX FIFO runs dry
//!   (DDI 0194 §2.4.6–2.4.9). The first is why most parts cannot be driven
//!   by it in mode 0, and it is modelled as it is. Without `cs` the frame
//!   output goes nowhere, as on a board that has not muxed it to a pin.
//!
//! A bus has one chip select asserted at a time, so the two must not be
//! mixed within one transfer; on different transfers they coexist.
//!
//! A frame is one bus word of `DSS + 1` bits whatever the target's own
//! format says; `SPO`/`SPH` are not checked against it.
//!
//! # Interrupts and DMA requests
//!
//! `irq` is `SSPMIS != 0`. `TXRIS` is the TX FIFO at or below half full —
//! set at reset — and `RXRIS` the RX FIFO at or above it. `RORRIS` latches
//! when a frame completes into a full RX FIFO (the frame is dropped, the
//! FIFO keeps what it had); `RTRIS` rises when the RX FIFO has held data for
//! 32 bit periods with no frame in flight and falls when the FIFO is emptied
//! or a new frame arrives.
//!
//! `tx-dreq` is high while `TXDMAE` is set and the TX FIFO has room;
//! `rx-dreq` while `RXDMAE` is set and the RX FIFO holds a frame. Both are
//! levels.
//!
//! # Not modelled
//!
//! * A slave's receive timeout (`RTRIS`), and a slave on the *named* bus:
//!   it hears only its pins.
//! * The TI and Microwire frame formats (`FRF` ≠ 0): frames move as in
//!   Motorola format and `SSPFSS` behaves as with `SPH` clear.
//! * In loopback (`LBM`) the transmit shifter feeds the receive shifter and
//!   nothing reaches the bus or `SSPFSS`.
//! * Clearing `SSE` mid-frame lets that frame finish and starts no other;
//!   the FIFOs keep their contents.
//!
//! # The `RESETS` line
//!
//! `reset` is the input for `RESETS.RESET.SPI0`/`SPI1` (bits 18 and 19;
//! [`resetin`]), which `spi_init` pulses before it programs
//! anything. Its rising edge is made after the controller has caught up, and
//! then puts every register back to its reset value, empties both FIFOs,
//! abandons a frame in flight, releases `SSPFSS` if it was asserted (the
//! target sees its chip select go high) and drops `irq` and both DMA
//! requests; a held block reads zero and drops writes. The bus binding and
//! the targets on it are not the block's, and the `csnN` levels are other
//! devices' outputs: all stay.
//!
//! Sources: Arm DDI 0194 (PrimeCell SSP PL022 TRM) and the RP2350 datasheet
//! §12.3, which reproduces its register descriptions, and §2.1.3 for the
//! interposer; pico-sdk `hardware/regs/spi.h` and `hardware_spi/spi.c`
//! (BSD-3-Clause) for the reset values and for what firmware polls. No
//! emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::spi::{ChipSelect, MAX_CHIP_SELECTS, SpiBus, buses};
use crate::core::device::{
    Device, DeviceClass, ExportId, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::dev::rp2::clocks::{Clock, Rates};
use crate::dev::rp2::pins::table::{self, Spi as Signal};
use crate::dev::rp2::pins::{FUNCSEL_SPI, PIN_BANK, PinBank, PinClient, PinFunction, PinWave};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::dev::rp2::alias::{AliasOp, Aliased, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema, port_index};
use crate::machine::{BindCtx, Instance};

const CLASS_NAME: &str = "rp.spi";

/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
/// 3: a frame carries its word, its place on the pins' clock and what was
/// sampled off the RX pin; the slave's shifter follows the timeout.
/// 4: a frame carries its place on the pins' clock whether or not anybody
/// watches them, after the rest of it.
const STATE_VERSION: u32 = 4;

/// The name of the interrupt output, `SSPINTR`.
pub const IRQ_PIN: &str = "irq";
/// The name of the transmit DMA request output: `TXDMAE` and room in the TX
/// FIFO.
pub const TX_DREQ_PIN: &str = "tx-dreq";
/// The name of the receive DMA request output: `RXDMAE` and a frame in the
/// RX FIFO.
pub const RX_DREQ_PIN: &str = "rx-dreq";
/// The prefix of the eight active-low chip-select inputs, `csn0`…`csn7`.
pub const CSN_PREFIX: &str = "csn";

const SSPCR0: u64 = 0x000;
const SSPCR1: u64 = 0x004;
const SSPDR: u64 = 0x008;
const SSPSR: u64 = 0x00c;
const SSPCPSR: u64 = 0x010;
const SSPIMSC: u64 = 0x014;
const SSPRIS: u64 = 0x018;
const SSPMIS: u64 = 0x01c;
const SSPICR: u64 = 0x020;
const SSPDMACR: u64 = 0x024;
const SSPPERIPHID0: u64 = 0xfe0;

/// `SSPPERIPHID0-3` then `SSPPCELLID0-3`, as the RP2350 listing gives them.
const IDS: [u32; 8] = [0x22, 0x10, 0x34, 0x00, 0x0d, 0xf0, 0x05, 0xb1];

const CR0_FRF_SHIFT: u32 = 4;
const CR0_SPO: u32 = 1 << 6;
const CR0_SPH: u32 = 1 << 7;
const CR0_SCR_SHIFT: u32 = 8;

const CR1_LBM: u32 = 1 << 0;
const CR1_SSE: u32 = 1 << 1;
const CR1_MS: u32 = 1 << 2;
const CR1_SOD: u32 = 1 << 3;
/// Enabled, and a slave.
const CR1_SLAVE: u32 = CR1_SSE | CR1_MS;

const SR_TFE: u32 = 1 << 0;
const SR_TNF: u32 = 1 << 1;
const SR_RNE: u32 = 1 << 2;
const SR_RFF: u32 = 1 << 3;
const SR_BSY: u32 = 1 << 4;

const INT_ROR: u32 = 1 << 0;
const INT_RT: u32 = 1 << 1;
const INT_RX: u32 = 1 << 2;
const INT_TX: u32 = 1 << 3;

const DMACR_RXDMAE: u32 = 1 << 0;
const DMACR_TXDMAE: u32 = 1 << 1;

/// Both FIFOs' depth, in frames.
const FIFO_DEPTH: usize = 8;
/// The level `TXRIS` and `RXRIS` trip at: half.
const FIFO_HALF: usize = FIFO_DEPTH / 2;
/// How many bit periods of idleness raise the receive timeout.
const TIMEOUT_BITS: u64 = 32;

/// "No deadline".
const NEVER: u64 = u64::MAX;

/// A frame being shifted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Frame {
    /// The tick its last bit is sampled on.
    done_at: u64,
    /// What came back, once the exchange with the bus has been made.
    miso: Option<u16>,
    /// The word being sent.
    mosi: u16,
    /// Where the frame is on the pins' clock, while somebody watches SCK or
    /// TX: it then ends when the pins say so, not at `done_at`.
    wire: Option<Span>,
    /// Where the frame is on the pins' clock whether or not anybody watches
    /// them: what a read of a pin nobody observes is answered from. Equal
    /// to `wire` while that is set.
    shadow: Option<Span>,
    /// RX is a pin something outside the chip drives: the word received is
    /// the one sampled there, `taken` bits of it so far, first bit highest.
    rx_pin: bool,
    sampled: u16,
    taken: u8,
}

/// A frame's place on the pins: the bank tick its first bit begins on, and a
/// bit time of `num / den` bank ticks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Span {
    start: u64,
    num: u128,
    den: u128,
}

impl Span {
    /// The tick half-bit `j` begins on: even ones are bit boundaries, odd
    /// ones the middles.
    fn edge(&self, j: u64) -> u64 {
        self.start
            .saturating_add((u128::from(j) * self.num / (2 * self.den)) as u64)
    }
}

/// The slave's shifter (`SSPCR1.MS`): what the pins have clocked in and out.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Slave {
    /// `SSPFSS` and `SSPCLK` as last seen.
    selected: bool,
    sck: bool,
    /// Bits of the frame in progress received so far, and those bits.
    count: u8,
    shift: u16,
    /// The word being sent, unless the shifter is `empty`; and the level
    /// on TX, which moves on the shifting edge only.
    word: u16,
    empty: bool,
    out: bool,
}

impl Slave {
    const IDLE: Slave = Slave {
        selected: false,
        sck: false,
        count: 0,
        shift: 0,
        word: 0,
        empty: true,
        out: false,
    };
}

/// Everything the guest can see or change, plus the device's place in time.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    cr0: u32,
    cr1: u32,
    cpsr: u32,
    imsc: u32,
    dmacr: u32,
    /// `RORRIS`.
    ror: bool,
    /// `RTRIS`.
    rt: bool,
    tx: VecDeque<u16>,
    rx: VecDeque<u16>,
    frame: Option<Frame>,
    /// When the receive timeout expires, or [`NEVER`].
    rt_at: u64,
    /// Whether `SSPFSS` is asserted.
    fss_low: bool,
    /// Which `csnN` inputs are low.
    csn_low: u8,
    slave: Slave,
    /// The bank tick a frame on the pins ended on, for the one that follows
    /// it to begin on. Only ever set inside one catch-up.
    wire_chain: Option<u64>,
    /// The bank tick a frame ended on by its own clock, for the one that
    /// follows it on the pins (`Frame::shadow`) to begin on. Only ever set
    /// inside one catch-up.
    shadow_chain: Option<u64>,
    /// Where the frame that follows a completed one starts. Only ever set
    /// inside one catch-up, so it is not in a snapshot.
    chain_at: Option<u64>,
    /// The tick this device has been advanced to.
    tick: u64,
}

/// What the engine needs done outside the state lock.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Step {
    /// Nothing more can happen at this tick.
    Idle,
    /// A frame started: exchange `mosi` with the bus, asserting `SSPFSS`
    /// first if `select`.
    Begin { mosi: u16, mask: u16, select: bool },
    /// `SSPFSS` rose.
    Release,
}

impl State {
    fn power_on() -> State {
        State {
            cr0: 0,
            cr1: 0,
            cpsr: 0,
            imsc: 0,
            dmacr: 0,
            ror: false,
            rt: false,
            tx: VecDeque::with_capacity(FIFO_DEPTH),
            rx: VecDeque::with_capacity(FIFO_DEPTH),
            frame: None,
            rt_at: NEVER,
            fss_low: false,
            csn_low: 0,
            slave: Slave::IDLE,
            wire_chain: None,
            shadow_chain: None,
            chain_at: None,
            tick: 0,
        }
    }

    /// Bits in a frame: `DSS + 1`.
    fn bits(&self) -> u32 {
        (self.cr0 & 0xf) + 1
    }

    fn mask(&self) -> u16 {
        ((1u32 << self.bits()) - 1) as u16
    }

    /// One bit period in ticks of clk_peri: `CPSDVSR × (1 + SCR)`.
    fn bit_ticks(&self) -> u64 {
        let prescale = u64::from(self.cpsr).max(2);
        prescale * (1 + u64::from((self.cr0 >> CR0_SCR_SHIFT) & 0xff))
    }

    /// Enabled, and a master.
    fn running(&self) -> bool {
        self.cr1 & CR1_SSE != 0 && self.cr1 & CR1_MS == 0
    }

    /// Whether `SSPFSS` stays low between back-to-back frames: Motorola
    /// format with `SPH` set.
    fn continuous(&self) -> bool {
        (self.cr0 >> CR0_FRF_SHIFT) & 3 == 0 && self.cr0 & CR0_SPH != 0
    }

    fn ris(&self) -> u32 {
        let mut ris = 0;
        if self.ror {
            ris |= INT_ROR;
        }
        if self.rt {
            ris |= INT_RT;
        }
        if self.rx.len() >= FIFO_HALF {
            ris |= INT_RX;
        }
        if self.tx.len() <= FIFO_HALF {
            ris |= INT_TX;
        }
        ris
    }

    fn sr(&self) -> u32 {
        let mut sr = 0;
        if self.tx.is_empty() {
            sr |= SR_TFE;
        }
        if self.tx.len() < FIFO_DEPTH {
            sr |= SR_TNF;
        }
        if !self.rx.is_empty() {
            sr |= SR_RNE;
        }
        if self.rx.len() == FIFO_DEPTH {
            sr |= SR_RFF;
        }
        // DDI 0194: "transmitting and/or receiving a frame or the transmit
        // FIFO is not empty".
        if self.frame.is_some() || !self.tx.is_empty() || self.slave.count != 0 {
            sr |= SR_BSY;
        }
        sr
    }

    /// Run the engine as far as it goes at `self.tick` without an outward
    /// call. `has_fss` is whether `SSPFSS` reaches a chip select.
    fn step(&mut self, has_fss: bool) -> Step {
        loop {
            if let Some(frame) = self.frame {
                let Some(miso) = frame.miso else {
                    // The exchange for this frame is being made elsewhere.
                    return Step::Idle;
                };
                // A frame on watched pins ends when they say it has.
                if frame.done_at > self.tick || frame.wire.is_some() {
                    return Step::Idle;
                }
                self.frame = None;
                let word = if frame.rx_pin {
                    // Bits never sampled — the pins stopped being watched
                    // — read as zeros.
                    frame.sampled << (self.bits() - u32::from(frame.taken).min(self.bits()))
                } else {
                    miso
                };
                if self.rx.len() < FIFO_DEPTH {
                    self.rx.push_back(word);
                } else {
                    self.ror = true;
                }
                // New data restarts the timeout.
                self.rt = false;
                self.rt_at = frame
                    .done_at
                    .saturating_add(TIMEOUT_BITS * self.bit_ticks());
                self.chain_at = Some(frame.done_at);
                self.shadow_chain = frame
                    .shadow
                    .map(|span| span.edge(2 * u64::from(self.bits())));
            }
            let more = self.running() && !self.tx.is_empty();
            if self.fss_low && !(more && self.continuous()) {
                self.fss_low = false;
                return Step::Release;
            }
            if !more {
                self.chain_at = None;
                self.wire_chain = None;
                self.shadow_chain = None;
                return Step::Idle;
            }
            let start = self.chain_at.take().unwrap_or(self.tick);
            let mask = self.mask();
            let mosi = self.tx.pop_front().unwrap_or(0) & mask;
            let done_at = start.saturating_add(u64::from(self.bits()) * self.bit_ticks());
            let frame = Frame {
                done_at,
                miso: None,
                mosi,
                wire: None,
                shadow: None,
                rx_pin: false,
                sampled: 0,
                taken: 0,
            };
            if self.cr1 & CR1_LBM != 0 {
                self.frame = Some(Frame {
                    miso: Some(mosi),
                    ..frame
                });
                continue;
            }
            self.frame = Some(frame);
            // `SSPFSS` is the PL022's output whether or not a board routed
            // it to a chip select of the named bus.
            let select = has_fss && !self.fss_low;
            self.fss_low = true;
            return Step::Begin { mosi, mask, select };
        }
    }

    /// `SSPCLK` and `SSPTXD` at bank tick `tick`, and the tick either next
    /// changes on: a Motorola frame as DDI 0194 §2.4.6–2.4.9 draws it. Each
    /// bit has the clock at its idle level (`SPO`) for one half and away
    /// from it for the other — the second half with `SPH` clear, the first
    /// with it set — so that data is captured in the middle of the bit
    /// either way, and TX holds each bit, most significant first, for its
    /// whole time.
    fn wave(&self, tick: u64) -> (bool, bool, Option<u64>) {
        let spo = self.cr0 & CR0_SPO != 0;
        let Some(span) = self.frame.and_then(|f| f.wire.or(f.shadow)) else {
            return (spo, false, None);
        };
        let mosi = self.frame.map_or(0, |f| f.mosi);
        if tick < span.start {
            return (spo, false, Some(span.start));
        }
        let halves = 2 * u64::from(self.bits());
        if tick >= span.edge(halves) {
            return (spo, false, None);
        }
        let guess = u128::from(tick - span.start) * 2 * span.den / span.num.max(1);
        let mut j = guess.min(u128::from(halves - 1)) as u64;
        while j + 1 < halves && span.edge(j + 1) <= tick {
            j += 1;
        }
        while j > 0 && span.edge(j) > tick {
            j -= 1;
        }
        let second = j & 1 != 0;
        let sph = self.cr0 & CR0_SPH != 0;
        let tx = (mosi >> (halves / 2 - 1 - j / 2)) & 1 != 0;
        (spo ^ (second != sph), tx, Some(span.edge(j + 1)))
    }

    /// Take the RX samples due by bank tick `tick` — the middle of each bit
    /// — at `level`, and say whether the frame on the pins has ended. An
    /// ended frame is handed back to the engine, to complete where it
    /// stands, and its end is where a frame that follows it begins.
    fn wire_to(&mut self, tick: u64, level: bool) -> bool {
        let (now, bits) = (self.tick, u64::from(self.bits()));
        let Some(frame) = &mut self.frame else {
            return false;
        };
        let Some(span) = frame.wire else {
            return false;
        };
        while u64::from(frame.taken) < bits && span.edge(2 * u64::from(frame.taken) + 1) <= tick {
            frame.sampled = (frame.sampled << 1) | u16::from(level);
            frame.taken += 1;
        }
        let end = span.edge(2 * bits);
        if tick < end {
            return false;
        }
        frame.wire = None;
        frame.done_at = now;
        self.wire_chain = Some(end);
        true
    }

    /// The pins are no longer watched: the frame goes back to ending on the
    /// device's own clock.
    fn unwire(&mut self) {
        if let Some(frame) = &mut self.frame {
            frame.wire = None;
        }
        self.wire_chain = None;
    }

    fn is_slave(&self) -> bool {
        self.cr1 & CR1_SLAVE == CR1_SLAVE
    }

    /// The slave's transmit logic: selected, an idle shifter takes the next
    /// word the TX FIFO has. Returns whether it took one.
    fn slave_load(&mut self) -> bool {
        if !self.is_slave()
            || !self.slave.selected
            || !self.slave.empty
            || self.slave.count != 0
        {
            return false;
        }
        let Some(word) = self.tx.pop_front() else {
            return false;
        };
        self.slave.word = word & self.mask();
        self.slave.empty = false;
        true
    }

    /// The bit of the slave's word that belongs on TX after `count` bits.
    fn slave_bit(&self) -> bool {
        let at = self.bits() - 1 - u32::from(self.slave.count).min(self.bits() - 1);
        !self.slave.empty && (self.slave.word >> at) & 1 != 0
    }

    /// The slave's inputs as the pins now have them. Returns whether a FIFO
    /// moved.
    fn slave_edge(&mut self, sck: bool, rx: bool, selected: bool) -> bool {
        if !self.is_slave() {
            return false;
        }
        let mut moved = false;
        if selected != self.slave.selected {
            // A frame cut short is dropped, and the word it was sending
            // with it.
            if self.slave.count != 0 {
                self.slave.count = 0;
                self.slave.shift = 0;
                self.slave.empty = true;
            }
            self.slave.selected = selected;
            self.slave.sck = sck;
            moved = self.slave_load();
            // The first bit is on the line from the select.
            self.slave.out = self.slave_bit();
            return moved;
        }
        if sck == self.slave.sck {
            return false;
        }
        self.slave.sck = sck;
        if !selected {
            return false;
        }
        let away = sck != (self.cr0 & CR0_SPO != 0);
        let capture = away != (self.cr0 & CR0_SPH != 0);
        if capture {
            self.slave.shift = (self.slave.shift << 1) | u16::from(rx);
            self.slave.count += 1;
            if u32::from(self.slave.count) == self.bits() {
                let word = self.slave.shift & self.mask();
                if self.rx.len() < FIFO_DEPTH {
                    self.rx.push_back(word);
                } else {
                    self.ror = true;
                }
                self.slave.count = 0;
                self.slave.shift = 0;
                self.slave.empty = true;
                self.slave_load();
                moved = true;
            }
        } else {
            self.slave.out = self.slave_bit();
        }
        moved
    }

    /// The receive timeout, if its moment has come.
    fn check_timeout(&mut self) {
        if self.rt_at <= self.tick {
            if !self.rx.is_empty() && self.frame.is_none() {
                self.rt = true;
            }
            self.rt_at = NEVER;
        }
    }

    fn read(&mut self, offset: u64, debug: bool) -> u32 {
        match offset {
            SSPCR0 => self.cr0,
            SSPCR1 => self.cr1,
            SSPDR => {
                if debug {
                    return u32::from(self.rx.front().copied().unwrap_or(0));
                }
                let word = self.rx.pop_front().unwrap_or(0);
                if self.rx.is_empty() {
                    self.rt = false;
                    self.rt_at = NEVER;
                }
                u32::from(word)
            }
            SSPSR => self.sr(),
            SSPCPSR => self.cpsr,
            SSPIMSC => self.imsc,
            SSPRIS => self.ris(),
            SSPMIS => self.ris() & self.imsc,
            SSPDMACR => self.dmacr,
            SSPPERIPHID0..=0xffc => IDS[((offset - SSPPERIPHID0) / 4) as usize],
            // SSPICR is write-only; the rest are holes and the test registers.
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, value: u32) {
        match offset {
            SSPCR0 => self.cr0 = value & 0xffff,
            SSPCR1 => self.cr1 = value & 0xf,
            SSPDR => {
                // A write to a full FIFO is ignored.
                if self.tx.len() < FIFO_DEPTH {
                    self.tx.push_back(value as u16);
                }
            }
            // "The least significant bit always returns zero on reads."
            SSPCPSR => self.cpsr = value & 0xfe,
            SSPIMSC => self.imsc = value & 0xf,
            SSPICR => {
                if value & INT_ROR != 0 {
                    self.ror = false;
                }
                if value & INT_RT != 0 {
                    self.rt = false;
                }
            }
            SSPDMACR => self.dmacr = value & 0x3,
            _ => {}
        }
    }
}

/// The three outputs, once a board connects them.
#[derive(Debug, Default)]
struct Outputs {
    irq: Option<WireSource>,
    tx_dreq: Option<WireSource>,
    rx_dreq: Option<WireSource>,
}

/// The register block and the engine behind it.
struct Shared {
    state: Mutex<State>,
    bus: Arc<SpiBus>,
    /// The chip select `SSPFSS` asserts, if a board gave it one.
    cs: Option<ChipSelect>,
    outputs: Mutex<Outputs>,
    /// The `csnN` pins handed out; a net holds its sinks weakly.
    pins: Mutex<Vec<Arc<CsPin>>>,
    /// The lock-free half of the lazy contract.
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    /// The `RESETS` line.
    reset: ResetInput,
    /// The pins, once a board has said which bank they are in.
    io: Mutex<Option<Arc<Pins>>>,
    /// The frame in flight is on watched pins, which decide when it ends.
    on_wire: AtomicBool,
    /// Enabled as a slave: the pins' edges are this block's clock.
    slave: AtomicBool,
    /// The pins last reported as carrying a moving output
    /// ([`PinBank::set_live`]).
    live: AtomicU64,
}

/// Where the controller's signals are: the bank, pin function 1 on it and
/// the pins each signal is on.
#[derive(Debug)]
struct Pins {
    bank: Arc<PinBank>,
    function: Arc<PinFunction>,
    rx: u64,
    csn: u64,
    sck: u64,
    tx: u64,
    /// What clk_peri and clk_sys are, to place an edge on the bank's clock.
    rates: Option<Arc<Rates>>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        s.field("cs", &self.cs);
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Shared {
    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NEVER => None,
            at => Some(at),
        }
    }

    /// Republish what the lock-free lazy surface reads.
    fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        let frame = state
            .frame
            .filter(|f| f.miso.is_some() && f.wire.is_none())
            .map_or(NEVER, |f| f.done_at);
        self.on_wire.store(
            state.frame.is_some_and(|f| f.wire.is_some()),
            Ordering::Release,
        );
        let next = frame.min(state.rt_at);
        self.next_event.store(
            if next > state.tick { next } else { NEVER },
            Ordering::Relaxed,
        );
        self.slave.store(state.is_slave(), Ordering::Release);
    }

    /// Drive the three outputs from the state. **No lock held.**
    fn refresh_outputs(&self) {
        let (irq, tx, rx) = {
            let state = self.state.lock();
            (
                state.ris() & state.imsc != 0,
                state.dmacr & DMACR_TXDMAE != 0 && state.tx.len() < FIFO_DEPTH,
                state.dmacr & DMACR_RXDMAE != 0 && !state.rx.is_empty(),
            )
        };
        let (irq_pin, tx_pin, rx_pin) = {
            let outputs = self.outputs.lock();
            (
                outputs.irq.clone(),
                outputs.tx_dreq.clone(),
                outputs.rx_dreq.clone(),
            )
        };
        for (pin, level) in [(irq_pin, irq), (tx_pin, tx), (rx_pin, rx)] {
            if let Some(pin) = pin {
                pin.set(Level::from_bool(level));
            }
        }
    }

    fn io(&self) -> Option<Arc<Pins>> {
        self.io.lock().clone()
    }

    /// Whether `SSPFSS` reaches a chip select: a board gave it one, and a
    /// pin carries it there.
    fn has_fss(&self) -> bool {
        self.cs.is_some()
            && self
                .io()
                .is_none_or(|pins| pins.function.carried() & pins.csn != 0)
    }

    /// One frame's exchange with the bus, through whichever pins are muxed.
    /// **No lock held.**
    fn exchange(&self, mosi: u16, select: bool) -> u16 {
        let Some(pins) = self.io() else {
            if select {
                self.bus.select(self.cs);
            }
            return self.bus.transfer(u32::from(mosi)) as u16;
        };
        let carried = pins.function.carried();
        let listening = pins.function.listening() & pins.rx;
        let clocked = carried & pins.sck != 0;
        let miso = if clocked {
            if select {
                self.bus.select(self.cs);
            }
            let mosi = if carried & pins.tx != 0 { mosi } else { 0 };
            self.bus.transfer(u32::from(mosi)) as u16
        } else if pins.bank.inputs_now() & listening != 0 {
            // No clock left the chip: RX is whatever its pin sits at.
            u16::MAX
        } else {
            0
        };
        if listening != 0 { miso } else { 0 }
    }

    /// Whether somebody observes SCK or TX edge by edge: only then is a
    /// frame worth a waveform.
    fn watched(pins: &Pins) -> bool {
        pins.function.watched() & (pins.sck | pins.tx) != 0
    }

    /// Put the levels on the mux. A master drives SCK, TX and CSn: CSn
    /// following `SSPFSS`, and SCK and TX as the frame in flight has them
    /// where the device stands on the pins' clock. A slave drives TX alone, while it is selected and
    /// `SOD` is clear. **No lock held.**
    fn drive_pins(&self) {
        let Some(pins) = self.io() else {
            return;
        };
        let all = pins.sck | pins.tx | pins.csn;
        let level = |on: bool, mask: u64| if on { mask } else { 0 };
        let (out, oe) = {
            let state = self.state.lock();
            if state.cr1 & CR1_MS != 0 {
                let on = state.is_slave() && state.slave.selected && state.cr1 & CR1_SOD == 0;
                (level(state.slave.out, pins.tx), level(on, pins.tx))
            } else {
                // Watched or not, the frame as it stands on the pins' clock
                // where the bank is; a read of a pin nobody observes asks
                // again at its own instant.
                let (sck, tx, _) = state.wave(pins.bank.tick());
                let out = level(sck, pins.sck) | level(tx, pins.tx) | level(!state.fss_low, pins.csn);
                (out, all)
            }
        };
        pins.bank.drive_function(&pins.function, all, out, oe);
        // SCK and TX are a waveform while a master's frame is in flight.
        let live = {
            let state = self.state.lock();
            if state.cr1 & CR1_MS == 0 && state.frame.is_some_and(|f| f.shadow.is_some()) {
                pins.sck | pins.tx
            } else {
                0
            }
        };
        if self.live.swap(live, Ordering::AcqRel) != live {
            pins.bank.set_live(&pins.function, pins.sck | pins.tx, live);
        }
    }

    /// A frame nobody watches is about to complete by the device's own
    /// clock, and be forgotten: have the bank latch the edges it made on
    /// pins nobody observes first ([`PinBank::settle_lazy`]). **No lock
    /// held.**
    fn settle_ending_frame(&self) {
        let live = self.live.load(Ordering::Acquire);
        if live == 0 {
            return;
        }
        let end = {
            let state = self.state.lock();
            state
                .frame
                .filter(|f| f.miso.is_some() && f.wire.is_none() && f.done_at <= state.tick)
                .and_then(|f| f.shadow)
                .map(|span| span.edge(2 * u64::from(state.bits())))
        };
        if let Some(end) = end
            && let Some(pins) = self.io()
            && pins.bank.lazy_pins() & live != 0
        {
            pins.bank.settle_lazy(end);
        }
    }

    /// One bit time in bank ticks — clk_sys cycles — as a fraction, for a
    /// bit of `bit` cycles of clk_peri.
    fn bit_time(pins: &Pins, bit: u64) -> (u128, u128) {
        let (num, den) = match &pins.rates {
            Some(rates) => {
                let (sys, peri) = (rates.hz(Clock::SYS), rates.hz(Clock::PERI));
                (
                    u128::from(sys.num()) * u128::from(peri.den()),
                    u128::from(sys.den()) * u128::from(peri.num()),
                )
            }
            None => (1, 1),
        };
        ((u128::from(bit) * num).max(1), den.max(1))
    }

    /// A frame on pins nobody watches any more is the device's own again.
    /// **No lock held.**
    fn check_wire(&self) {
        if self.on_wire.load(Ordering::Acquire)
            && let Some(pins) = self.io()
            && !Shared::watched(&pins)
        {
            let mut state = self.state.lock();
            state.unwire();
            self.republish(&state);
        }
    }

    /// The slave's inputs moved, or may have: clock its shifter from what
    /// the pins show. **No lock held.**
    fn slave_inputs(&self, pins: &Pins) {
        let inputs = pins.bank.inputs_now() & pins.function.listening();
        // `SSPFSS` is active low, and the OR of no pins is low (§9.4): a
        // slave with no CSn pin is always selected.
        let selected = inputs & pins.csn == 0;
        let moved = self.state.lock().slave_edge(
            inputs & pins.sck != 0,
            inputs & pins.rx != 0,
            selected,
        );
        self.drive_pins();
        if moved {
            self.refresh_outputs();
        }
    }

    /// `SSPFSS` rose: let go of the chip select if it is still ours.
    fn release_fss(&self) {
        if self.cs.is_some() && self.bus.selected() == self.cs {
            self.bus.select(None);
        }
    }

    /// Run the engine up to the tick the state stands at. **No lock held**:
    /// the exchange with the bus is an outward call.
    fn pump(&self) {
        self.pump_at(None);
    }

    /// [`Shared::pump`] for a register write: `writer` is where the
    /// processor making it stands on the pins' clock, which is where a
    /// frame it starts begins there.
    fn pump_at(&self, writer: Option<u64>) {
        let before = self.state.lock().frame.map(|f| (f.done_at, f.wire));
        loop {
            let has_fss = self.has_fss();
            self.settle_ending_frame();
            let step = self.state.lock().step(has_fss);
            match step {
                Step::Idle => break,
                Step::Release => {
                    self.release_fss();
                    // On the pin too, before a frame that follows at once
                    // pulls it low again: a pulse of no width, which is
                    // still two edges to whatever is wired to it.
                    self.drive_pins();
                }
                Step::Begin { mosi, mask, select } => {
                    let miso = self.exchange(mosi, select) & mask;
                    // Watched, the frame is on the pins' clock; and a
                    // driven RX pin is where its word comes from.
                    let pins = self.io().filter(|pins| Shared::watched(pins));
                    let rx_pin = pins.as_ref().is_some_and(|pins| {
                        let rx = pins.function.listening() & pins.rx;
                        rx & pins.bank.outside_driven() != 0
                    });
                    let all = self.io();
                    let mut state = self.state.lock();
                    let bit = state.bit_ticks();
                    let chained = state.wire_chain.take();
                    let shadowed = state.shadow_chain.take();
                    if let Some(frame) = &mut state.frame
                        && frame.miso.is_none()
                    {
                        frame.miso = Some(miso);
                        frame.rx_pin = rx_pin;
                        // Placed on the pins' clock whether or not anybody
                        // watches: a read of a pin nobody observes asks.
                        frame.shadow = all.as_ref().map(|pins| {
                            let (num, den) = Shared::bit_time(pins, bit);
                            Span {
                                start: chained
                                    .or(shadowed)
                                    .or(writer)
                                    .unwrap_or_else(|| pins.bank.tick()),
                                num,
                                den,
                            }
                        });
                        frame.wire = frame.shadow.filter(|_| pins.is_some());
                    }
                }
            }
        }
        let after = {
            let mut state = self.state.lock();
            state.check_timeout();
            self.republish(&state);
            state.frame.map(|f| (f.done_at, f.wire))
        };
        self.refresh_outputs();
        self.drive_pins();
        if before != after
            && let Some(pins) = self.io()
            && Shared::watched(&pins)
        {
            // A frame began or ended on pins somebody is watching: the
            // bank has edges to deliver.
            pins.bank.wave_changed();
        }
    }

    fn advance_to(&self, tick: u64) {
        {
            let mut state = self.state.lock();
            if tick <= state.tick {
                return;
            }
            state.tick = tick;
            if state.frame.is_none()
                && state.tx.is_empty()
                && !state.fss_low
                && state.rt_at == NEVER
                && state.chain_at.is_none()
                && state.wire_chain.is_none()
            {
                // Idle: no frame to start or end, no timeout to run out,
                // and every output a function of registers that did not
                // move — every round of a board that does not use the
                // block. Only the cursor moves.
                self.tick.store(tick, Ordering::Relaxed);
                return;
            }
        }
        self.pump();
    }

    /// A `csnN` input moved.
    fn chip_select(&self, index: u8, low: bool) {
        // Frames that were due to start before this edge start first.
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
        let moved = {
            let mut state = self.state.lock();
            let bit = 1u8 << index;
            let was = state.csn_low & bit != 0;
            if low {
                state.csn_low |= bit;
            } else {
                state.csn_low &= !bit;
            }
            was != low
        };
        if !moved {
            return;
        }
        let cs = ChipSelect(index);
        if low {
            self.bus.select(Some(cs));
        } else if self.bus.selected() == Some(cs) {
            self.bus.select(None);
        }
    }
}

impl Shared {
    /// Every register back to its reset value, for a machine reset or the
    /// `RESETS` line. Called with no lock held.
    fn reset_registers(&self) {
        let held = {
            let mut state = self.state.lock();
            let held = state.fss_low;
            // The chip-select inputs are levels other devices drive.
            *state = State {
                tick: state.tick,
                csn_low: state.csn_low,
                ..State::power_on()
            };
            self.republish(&state);
            held
        };

        if held {
            self.release_fss();
        }
        self.refresh_outputs();
        self.drive_pins();
    }
}

impl Resettable for Shared {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn before_reset_change(&self) {
        // Whatever the block was doing up to this instant, it did.
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
    }

    fn line_reset(&self) {
        self.reset_registers();
    }
}

impl RegBlock for Shared {
    fn held_in_reset(&self) -> bool {
        self.reset.held()
    }

    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        if attrs.debug {
            // Answered from where the device stands; a debug read changes
            // nothing.
            return Ok(self.state.lock().read(offset, true));
        }
        self.check_wire();
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        let value = {
            let mut state = self.state.lock();
            let value = state.read(offset, false);
            self.republish(&state);
            value
        };
        self.refresh_outputs();
        self.lazy.settle(self.next_event_tick());
        Ok(value)
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            // A debug write could start a frame; refused rather than guessed.
            return Err(BusError::BadAccess);
        }
        self.check_wire();
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        // Where the writer stands on the pins' clock: a frame this write
        // starts on watched pins begins there.
        let writer = self
            .io()
            .filter(|pins| Shared::watched(pins))
            .map(|pins| pins.bank.now(attrs.requester.0));
        {
            let mut state = self.state.lock();
            let value = match op {
                AliasOp::Write => wdata,
                // The interposer's read-modify-write, its read half without
                // side effects: see the module docs.
                _ => op.apply(state.read(offset, true), wdata),
            };
            state.write(offset, value);
            // A slave's idle shifter takes a word as soon as there is one.
            if state.slave_load() {
                state.slave.out = state.slave_bit();
            }
        }
        self.pump_at(writer);
        if self.slave.load(Ordering::Acquire)
            && let Some(pins) = self.io()
        {
            // Just made a slave, perhaps: it is selected or not by what
            // the pins already show.
            self.slave_inputs(&pins);
        }
        self.lazy.settle(self.next_event_tick());
        Ok(())
    }
}

impl PinWave for Shared {
    fn wave(&self, tick: u64, asked: u64) -> Option<u64> {
        self.wave_at(tick, asked, false)
    }

    fn wave_any(&self, tick: u64, asked: u64) -> Option<u64> {
        self.wave_at(tick, asked, true)
    }
}

impl Shared {
    /// [`PinWave::wave`], and with `any` the next change whether or not
    /// anybody watches the pins ([`PinWave::wave_any`]).
    fn wave_at(&self, tick: u64, asked: u64, any: bool) -> Option<u64> {
        let pins = self.io()?;
        let outputs = pins.sck | pins.tx;
        if asked & pins.function.selected() & outputs == 0 || self.slave.load(Ordering::Acquire) {
            return None;
        }
        // Sample what is due, and let a frame that has ended on the pins
        // complete — and its successor begin where it ended, which may
        // itself be over if the bank came a long way.
        while self.on_wire.load(Ordering::Acquire) {
            let level = pins.bank.inputs_now() & pins.function.listening() & pins.rx != 0;
            if !self.state.lock().wire_to(tick, level) {
                break;
            }
            self.pump();
        }
        let (sck, tx, next) = {
            let state = self.state.lock();
            if state.cr1 & CR1_MS != 0 {
                return None;
            }
            state.wave(tick)
        };
        let level = |on: bool, mask: u64| if on { mask } else { 0 };
        pins.bank.present(
            &pins.function,
            outputs,
            level(sck, pins.sck) | level(tx, pins.tx),
            outputs,
        );
        next.filter(|_| any || Shared::watched(&pins))
    }
}

impl PinClient for Shared {
    fn inputs_changed(&self, _inputs: u64, changed: u64) {
        if !self.slave.load(Ordering::Acquire) {
            return;
        }
        if let Some(pins) = self.io()
            && changed & (pins.sck | pins.csn | pins.rx) != 0
        {
            self.slave_inputs(&pins);
        }
    }

    fn after_mux_change(&self) {
        self.check_wire();
        if self.slave.load(Ordering::Acquire)
            && let Some(pins) = self.io()
        {
            self.slave_inputs(&pins);
        }
    }
}

/// One `csnN` input, as something a wire can drive. Holds its device weakly:
/// the device owns the pin.
#[derive(Debug)]
struct CsPin {
    owner: Weak<Shared>,
    index: u8,
    inputs: FanIn,
}

impl WireSink for CsPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let low = self.inputs.resolve(Resolve::Or).is_low();
        if let Some(owner) = self.owner.upgrade() {
            owner.chip_select(self.index, low);
        }
    }
}

/// An RP2350 SPI controller: a PL022 master on a named SPI bus.
#[derive(Debug)]
pub struct Spi {
    shared: Arc<Shared>,
    region: RegionRef,
    /// The `io` property: the object whose pins the signals are on.
    io: Option<String>,
    /// The `index` property: which SPI this is.
    index: u32,
    /// The `clocks` property: the object that says what clk_peri is.
    clocks: Option<String>,
}

impl Spi {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown, missing or out-of-range property.
    pub fn new(props: &Props) -> Result<Spi> {
        let mut r = props.reader();
        let bus_name = r.require_str("bus")?.to_string();
        let cs = match r.optional::<u64>("cs")? {
            None => None,
            Some(n) if n < MAX_CHIP_SELECTS as u64 => Some(ChipSelect(n as u8)),
            Some(n) => {
                return Err(Error::Property(format!(
                    "`cs` is {n}; an SPI bus routes {MAX_CHIP_SELECTS} chip selects"
                )));
            }
        };
        let io = r.optional_link("io")?.map(|l| String::from(l.as_str()));
        let index = r.or_range("index", 0u64, 0..=1)?;
        let clocks = r.optional_link("clocks")?.map(|l| String::from(l.as_str()));
        r.finish()?;
        let mut spi = Spi::with_bus(buses::attach(props, &bus_name)?, cs);
        spi.io = io;
        spi.index = index as u32;
        spi.clocks = clocks;
        Ok(spi)
    }

    /// Put SPI `unit`'s signals on `bank`'s pins (function 1), with `rates`
    /// saying what clk_peri and clk_sys are. From then on the bus is
    /// reached only through muxed pins. `false` if the signals already are
    /// on a bank.
    pub fn attach(&self, bank: &Arc<PinBank>, unit: u32, rates: Option<Arc<Rates>>) -> bool {
        // Claimed before the leaf lock: the bank's own is a device lock.
        let pins = Arc::new(Pins {
            bank: Arc::clone(bank),
            function: bank.function(FUNCSEL_SPI),
            rx: table::spi(unit, Signal::Rx),
            csn: table::spi(unit, Signal::Csn),
            sck: table::spi(unit, Signal::Sck),
            tx: table::spi(unit, Signal::Tx),
            rates,
        });
        let inputs = pins.rx | pins.csn | pins.sck;
        {
            let mut io = self.shared.io.lock();
            if io.is_some() {
                return false;
            }
            *io = Some(pins);
        }
        bank.wave_source(Arc::downgrade(&self.shared) as Weak<dyn PinWave>);
        bank.watch(Arc::downgrade(&self.shared) as Weak<dyn PinClient>, inputs);
        self.shared.drive_pins();
        true
    }

    /// A controller on a bus the caller already holds, with `SSPFSS` on
    /// chip select `cs` if there is one.
    #[must_use]
    pub fn with_bus(bus: Arc<SpiBus>, cs: Option<ChipSelect>) -> Spi {
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::power_on()),
            bus,
            cs,
            outputs: Mutex::with_rank(LockRank::WIRE, Outputs::default()),
            pins: Mutex::with_rank(LockRank::WIRE, Vec::new()),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NEVER),
            lazy: LazyLink::new(),
            reset: ResetInput::new(),
            io: Mutex::with_rank(LockRank::LEAF, None),
            on_wire: AtomicBool::new(false),
            slave: AtomicBool::new(false),
            live: AtomicU64::new(0),
        });
        let region = Arc::new(Region::io(
            "spi",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&shared))),
        ));
        Spi {
            shared,
            region,
            io: None,
            index: 0,
            clocks: None,
        }
    }

    /// The bus this controller is the master of.
    #[must_use]
    pub fn bus(&self) -> &Arc<SpiBus> {
        &self.shared.bus
    }
}

impl Device for Spi {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.shared.reset_registers();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.shared.reset.save(w)?;
        let state = self.shared.state.lock().clone();
        for word in [state.cr0, state.cr1, state.cpsr, state.imsc, state.dmacr] {
            w.write_u32(word)?;
        }
        w.write_bool(state.ror)?;
        w.write_bool(state.rt)?;
        for fifo in [&state.tx, &state.rx] {
            w.write_u8(fifo.len() as u8)?;
            for word in fifo {
                w.write_u16(*word)?;
            }
        }
        w.write_bool(state.frame.is_some())?;
        let frame = state.frame.unwrap_or(Frame {
            done_at: NEVER,
            miso: None,
            mosi: 0,
            wire: None,
            shadow: None,
            rx_pin: false,
            sampled: 0,
            taken: 0,
        });
        w.write_u64(frame.done_at)?;
        w.write_bool(frame.miso.is_some())?;
        w.write_u16(frame.miso.unwrap_or(0))?;
        w.write_u16(frame.mosi)?;
        let span = frame.wire.unwrap_or(Span {
            start: 0,
            num: 1,
            den: 1,
        });
        w.write_bool(frame.wire.is_some())?;
        w.write_u64(span.start)?;
        for part in [span.num, span.den] {
            w.write_u64((part >> 64) as u64)?;
            w.write_u64(part as u64)?;
        }
        w.write_bool(frame.rx_pin)?;
        w.write_u16(frame.sampled)?;
        w.write_u8(frame.taken)?;
        w.write_u64(state.rt_at)?;
        w.write_bool(state.fss_low)?;
        w.write_u8(state.csn_low)?;
        let slave = state.slave;
        w.write_bool(slave.selected)?;
        w.write_bool(slave.sck)?;
        w.write_u8(slave.count)?;
        w.write_u16(slave.shift)?;
        w.write_u16(slave.word)?;
        w.write_bool(slave.empty)?;
        w.write_bool(slave.out)?;
        w.write_u64(state.tick)?;
        let shadow = frame.shadow.unwrap_or(Span {
            start: 0,
            num: 1,
            den: 1,
        });
        w.write_bool(frame.shadow.is_some())?;
        w.write_u64(shadow.start)?;
        for part in [shadow.num, shadow.den] {
            w.write_u64((part >> 64) as u64)?;
            w.write_u64(part as u64)?;
        }
        Ok(())
        // The output wires are wiring, not chip state.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.shared.reset.load(r)?;
        let mut state = State::power_on();
        state.cr0 = r.read_u32()? & 0xffff;
        state.cr1 = r.read_u32()? & 0xf;
        state.cpsr = r.read_u32()? & 0xfe;
        state.imsc = r.read_u32()? & 0xf;
        state.dmacr = r.read_u32()? & 0x3;
        state.ror = r.read_bool()?;
        state.rt = r.read_bool()?;
        for fifo in [&mut state.tx, &mut state.rx] {
            let len = usize::from(r.read_u8()?);
            if len > FIFO_DEPTH {
                return Err(Error::State("an SPI snapshot overfills a FIFO".to_string()));
            }
            for _ in 0..len {
                fifo.push_back(r.read_u16()?);
            }
        }
        let in_flight = r.read_bool()?;
        let done_at = r.read_u64()?;
        let exchanged = r.read_bool()?;
        let miso = r.read_u16()?;
        // A frame whose exchange was never recorded cannot be resumed; it
        // completes with the pull-up, as on a bus nothing answers.
        let mosi = r.read_u16()?;
        let on_wire = r.read_bool()?;
        let span_start = r.read_u64()?;
        let mut wide = || -> Result<u128> {
            Ok((u128::from(r.read_u64()?) << 64) | u128::from(r.read_u64()?))
        };
        let span = Span {
            start: span_start,
            num: wide()?.max(1),
            den: wide()?.max(1),
        };
        let frame = Frame {
            done_at,
            miso: Some(if exchanged { miso } else { u16::MAX }),
            mosi,
            wire: on_wire.then_some(span),
            shadow: None,
            rx_pin: r.read_bool()?,
            sampled: r.read_u16()?,
            taken: r.read_u8()?.min(16),
        };
        state.frame = in_flight.then_some(frame);
        state.rt_at = r.read_u64()?;
        state.fss_low = r.read_bool()?;
        state.csn_low = r.read_u8()?;
        state.slave = Slave {
            selected: r.read_bool()?,
            sck: r.read_bool()?,
            count: r.read_u8()?.min(15),
            shift: r.read_u16()?,
            word: r.read_u16()?,
            empty: r.read_bool()?,
            out: r.read_bool()?,
        };
        state.tick = r.read_u64()?;
        let shadowed = r.read_bool()?;
        let shadow_start = r.read_u64()?;
        let mut wide = || -> Result<u128> {
            Ok((u128::from(r.read_u64()?) << 64) | u128::from(r.read_u64()?))
        };
        let shadow = Span {
            start: shadow_start,
            num: wide()?.max(1),
            den: wide()?.max(1),
        };
        if let Some(frame) = &mut state.frame {
            frame.shadow = shadowed.then_some(shadow);
        }
        // Which outputs are moving follows from the frame; what is on the
        // pins is the bank's to restore.
        let live = match self.shared.io() {
            Some(pins)
                if state.cr1 & CR1_MS == 0 && state.frame.is_some_and(|f| f.shadow.is_some()) =>
            {
                pins.sck | pins.tx
            }
            _ => 0,
        };
        self.shared.live.store(live, Ordering::Release);
        if let Some(pins) = self.shared.io() {
            pins.bank.set_live(&pins.function, pins.sck | pins.tx, live);
        }

        // A chip select is a line this master drives: re-establish it on the
        // bus, as a level and not an edge (`SpiBus::restore_select`).
        let select = if state.fss_low && self.shared.cs.is_some() {
            self.shared.cs
        } else if state.csn_low != 0 {
            Some(ChipSelect(state.csn_low.trailing_zeros() as u8))
        } else {
            None
        };
        {
            let mut held = self.shared.state.lock();
            *held = state;
            self.shared.republish(&held);
        }
        if select.is_some() {
            self.shared.bus.restore_select(select);
        }
        self.shared.refresh_outputs();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if let Some(pin) = resetin::sink(&self.shared, port, sources) {
            return Some(pin);
        }
        let index = port_index(port, CSN_PREFIX, MAX_CHIP_SELECTS as u32)?;
        let pin = Arc::new(CsPin {
            owner: Arc::downgrade(&self.shared),
            index: index as u8,
            inputs: FanIn::new(sources),
        });
        self.shared.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line: 0 })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        {
            let mut outputs = self.shared.outputs.lock();
            match port {
                IRQ_PIN => outputs.irq = Some(source),
                TX_DREQ_PIN => outputs.tx_dreq = Some(source),
                RX_DREQ_PIN => outputs.rx_dreq = Some(source),
                _ => {
                    return Err(Error::Config {
                        at: port.to_string(),
                        message: format!(
                            "the SPI drives `{IRQ_PIN}`, `{TX_DREQ_PIN}` and `{RX_DREQ_PIN}`"
                        ),
                    });
                }
            }
        }
        self.shared.refresh_outputs();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if matches!(port, IRQ_PIN | TX_DREQ_PIN | RX_DREQ_PIN) {
            self.shared.refresh_outputs();
        }
    }

    fn is_lazy(&self) -> bool {
        // A frame ends at a tick, and the guest's poll of `BSY` is what has
        // to see it end.
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.shared.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        self.shared.lazy.attach(handle);
    }
}

impl Instance for Spi {
    /// Resolve `io` to the bank it names.
    ///
    /// # Errors
    ///
    /// If `io` names something that publishes no pin bank.
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        if let Some(path) = &self.io {
            let bank = ctx.export_as::<PinBank>(path, PIN_BANK)?;
            let rates = match &self.clocks {
                Some(path) => Some(ctx.export_as::<Rates>(path, ExportId::CLOCK_TREE)?),
                None => None,
            };
            self.attach(&bank, self.index, rates);
        }
        Ok(())
    }
}

/// The `rp.spi` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 SPI: a PL022 master on a named SPI bus behind the atomic-alias interposer, \
              with timed frames, GPIO or SSPFSS chip select, the interrupt and DMA requests; \
              bit-level on observed pins, and a slave clocked by its own",
    properties: &[
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: true,
            summary: "the named SPI bus this controller is the master of",
        },
        PropertySpec {
            name: "cs",
            kind: ValueKind::Uint,
            required: false,
            summary: "the chip select SSPFSS asserts, 0 to 7 (default: SSPFSS reaches no pin)",
        },
        PropertySpec {
            name: "io",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.io-bank0 object whose pins carry the signals (default: none — the \
                      controller is always connected to its bus)",
        },
        PropertySpec {
            name: "index",
            kind: ValueKind::Uint,
            required: false,
            summary: "which SPI this is, 0 (default) or 1: decides which pins are its own",
        },
        PropertySpec {
            name: "clocks",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.clocks object whose clk_peri places the edges of a frame on \
                      observed pins",
        },
    ],
    construct: |props| Ok(Box::new(Spi::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Spi::new(props)?)))
}

/// What the validator should know about `rp.spi`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("bus", ValueKind::Str).required())
            .prop(PropSchema::new("cs", ValueKind::Uint).range(0, MAX_CHIP_SELECTS as u64 - 1))
            .prop(PropSchema::new("io", ValueKind::Link))
            .prop(PropSchema::new("index", ValueKind::Uint).range(0, 1))
            .prop(PropSchema::new("clocks", ValueKind::Link))
            .region("")
            .region("regs")
            .port(IRQ_PIN, PortDir::Out)
            .port(TX_DREQ_PIN, PortDir::Out)
            .port(RX_DREQ_PIN, PortDir::Out)
            .port_bank(CSN_PREFIX, PortDir::In, MAX_CHIP_SELECTS as u32)
            .port(resetin::RESET_PIN, PortDir::In),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::spi::{Format, SpiSlave};
    use crate::dev::rp2::tickin::probe::watch;

    const XOR: u64 = 0x1000;
    const SET: u64 = 0x2000;
    const CLR: u64 = 0x3000;

    /// A target that answers each byte with its complement of the previous
    /// one and logs what happened to it.
    #[derive(Debug)]
    struct Echo {
        log: Mutex<Vec<Event>>,
        last: Mutex<u32>,
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum Event {
        Select(bool),
        Word(u32),
    }

    impl Echo {
        fn new() -> Arc<Echo> {
            Arc::new(Echo {
                log: Mutex::with_rank(LockRank::DEVICE, Vec::new()),
                last: Mutex::with_rank(LockRank::DEVICE, 0xa5),
            })
        }

        fn take(&self) -> Vec<Event> {
            core::mem::take(&mut *self.log.lock())
        }
    }

    impl SpiSlave for Echo {
        fn format(&self) -> Format {
            Format::DEFAULT
        }
        fn select(&self, selected: bool) {
            self.log.lock().push(Event::Select(selected));
        }
        fn transfer(&self, mosi: u32) -> u32 {
            self.log.lock().push(Event::Word(mosi));
            core::mem::replace(&mut *self.last.lock(), !mosi & 0xff)
        }
    }

    fn board(cs: Option<u8>) -> (Spi, Arc<Echo>) {
        let bus = Arc::new(SpiBus::new());
        let echo = Echo::new();
        bus.attach(ChipSelect(0), Arc::clone(&echo) as Arc<dyn SpiSlave>)
            .unwrap();
        (Spi::with_bus(bus, cs.map(ChipSelect)), echo)
    }

    fn rd(dev: &Spi, offset: u64) -> u32 {
        dev.shared.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn wr(dev: &Spi, offset: u64, value: u32) {
        let (reg, op) = AliasOp::split(offset);
        dev.shared
            .write_reg(reg, value, op, MemAttrs::DEFAULT)
            .unwrap();
    }

    fn tick(dev: &Spi, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// `spi_init(spi, baud)`, register for register, less the RESETS cycle:
    /// `CPSDVSR` = `prescale`, `SCR` = `postdiv - 1`, 8-bit mode 0, both
    /// DREQs, `SSE`.
    fn spi_init(dev: &Spi, prescale: u32, postdiv: u32) {
        let sse = rd(dev, SSPCR1) & CR1_SSE;
        wr(dev, CLR + SSPCR1, CR1_SSE);
        wr(dev, SSPCPSR, prescale);
        // hw_write_masked(cr0, (postdiv - 1) << 8, SCR)
        wr(
            dev,
            XOR + SSPCR0,
            (rd(dev, SSPCR0) ^ ((postdiv - 1) << 8)) & 0xff00,
        );
        wr(dev, SET + SSPCR1, sse);
        // spi_set_format(8, 0, 0)
        wr(dev, XOR + SSPCR0, (rd(dev, SSPCR0) ^ 7) & 0xcf);
        wr(dev, SET + SSPDMACR, 3);
        wr(dev, SET + SSPCR1, CR1_SSE);
    }

    /// One frame at the rate `spi_init(dev, 2, 3)` sets: 8 × 2 × 3.
    const FRAME: u64 = 48;

    fn select(dev: &Spi, index: u32, low: bool) -> SinkPin {
        let id = crate::core::wire::WireIdAllocator::new().alloc();
        let pin = Device::sink(dev, &format!("csn{index}"), &[id]).unwrap();
        pin.sink.set_level(id, pin.line, Level::from_bool(!low));
        pin
    }

    #[test]
    fn reset_values_and_the_identification_registers() {
        let (dev, _echo) = board(None);
        for (offset, value) in [
            (SSPCR0, 0),
            (SSPCR1, 0),
            (SSPDR, 0),
            (SSPSR, 0x3),
            (SSPCPSR, 0),
            (SSPIMSC, 0),
            (SSPRIS, 0x8),
            (SSPMIS, 0),
            (SSPICR, 0),
            (SSPDMACR, 0),
            (0x028, 0),
            (0x080, 0),
        ] {
            assert_eq!(rd(&dev, offset), value, "reset of {offset:#x}");
        }
        let ids: Vec<u32> = (0..8).map(|i| rd(&dev, 0xfe0 + 4 * i)).collect();
        assert_eq!(ids, IDS);
    }

    #[test]
    fn the_sdk_init_sequence_reads_back() {
        let (dev, _echo) = board(None);
        // 150 MHz / (2 * 75) = 1 MHz.
        spi_init(&dev, 2, 75);
        assert_eq!(rd(&dev, SSPCPSR), 2);
        assert_eq!(rd(&dev, SSPCR0), (74 << 8) | 7);
        assert_eq!(rd(&dev, SSPCR1), CR1_SSE);
        assert_eq!(rd(&dev, SSPDMACR), 3);
        // spi_set_baudrate again, enabled: SSE is put back.
        spi_init(&dev, 4, 10);
        assert_eq!(rd(&dev, SSPCR0), (9 << 8) | 7);
        assert_eq!(rd(&dev, SSPCR1), CR1_SSE);
        // Masks, and the prescaler's dead low bit.
        wr(&dev, SSPCPSR, 0xffff_ffff);
        assert_eq!(rd(&dev, SSPCPSR), 0xfe);
        wr(&dev, SSPCR1, 0xffff_ffff);
        assert_eq!(rd(&dev, SSPCR1), 0xf);
        wr(&dev, SSPIMSC, 0xffff_ffff);
        assert_eq!(rd(&dev, SSPIMSC), 0xf);
    }

    #[test]
    fn a_frame_takes_its_bit_times_and_the_next_follows_it() {
        let (dev, echo) = board(None);
        spi_init(&dev, 2, 3);
        let _pin = select(&dev, 0, true);
        assert_eq!(echo.take(), [Event::Select(true)]);
        wr(&dev, SSPDR, 0x11);
        wr(&dev, SSPDR, 0x22);
        // The first is shifting, the second waits.
        assert_eq!(echo.take(), [Event::Word(0x11)]);
        assert_eq!(rd(&dev, SSPSR), SR_BSY | SR_TNF);
        assert_eq!(Device::next_event_tick(&dev), Some(FRAME));
        tick(&dev, FRAME - 1);
        assert_eq!(rd(&dev, SSPSR) & SR_RNE, 0);
        tick(&dev, 1);
        assert_eq!(echo.take(), [Event::Word(0x22)]);
        assert_eq!(rd(&dev, SSPSR), SR_BSY | SR_RNE | SR_TNF | SR_TFE);
        assert_eq!(Device::next_event_tick(&dev), Some(2 * FRAME));
        // Catching up late does not stretch the second frame.
        tick(&dev, FRAME + 5);
        assert_eq!(rd(&dev, SSPSR), SR_RNE | SR_TNF | SR_TFE);
        assert_eq!(rd(&dev, SSPDR), 0xa5, "what the target held before");
        assert_eq!(rd(&dev, SSPDR), 0xee, "!0x11");
        assert_eq!(rd(&dev, SSPSR), SR_TNF | SR_TFE);
        assert_eq!(echo.take(), []);
    }

    #[test]
    fn the_tx_fifo_fills_and_a_write_to_a_full_one_is_dropped() {
        let (dev, _echo) = board(None);
        spi_init(&dev, 2, 3);
        // One shifting and eight queued.
        for n in 0..9 {
            assert_ne!(rd(&dev, SSPSR) & SR_TNF, 0);
            wr(&dev, SSPDR, n);
        }
        assert_eq!(rd(&dev, SSPSR) & SR_TNF, 0);
        wr(&dev, SSPDR, 0x99);
        // Nine frames in, nothing read: eight kept, one overrun.
        tick(&dev, 9 * FRAME);
        assert_eq!(rd(&dev, SSPSR), SR_RFF | SR_RNE | SR_TNF | SR_TFE);
        assert_eq!(rd(&dev, SSPRIS) & INT_ROR, INT_ROR);
        tick(&dev, FRAME);
        assert_eq!(rd(&dev, SSPSR) & SR_BSY, 0, "the tenth was never queued");
        // spi_write_blocking's epilogue.
        while rd(&dev, SSPSR) & SR_RNE != 0 {
            rd(&dev, SSPDR);
        }
        wr(&dev, SSPICR, INT_ROR);
        assert_eq!(rd(&dev, SSPRIS), INT_TX);
    }

    #[test]
    fn loopback_returns_what_was_sent_and_touches_no_target() {
        let (dev, echo) = board(Some(0));
        spi_init(&dev, 2, 3);
        wr(&dev, SET + SSPCR1, CR1_LBM);
        // 12-bit frames: the word is masked to the frame.
        wr(&dev, XOR + SSPCR0, (rd(&dev, SSPCR0) ^ 11) & 0xf);
        for word in [0x0abc, 0xf123] {
            wr(&dev, SSPDR, word);
        }
        tick(&dev, 2 * 12 * 6);
        assert_eq!(rd(&dev, SSPDR), 0xabc);
        assert_eq!(rd(&dev, SSPDR), 0x123);
        assert_eq!(echo.take(), []);
    }

    use crate::dev::rp2::io_bank0;
    use crate::dev::rp2::pins::IoBank;
    use crate::dev::rp2::pins::testkit::{A, mux, probe};

    /// SPI0 on a bank: RX on GP16, CSn GP17, SCK GP18, TX GP19.
    fn on_pins(cs: Option<u8>) -> (Spi, Arc<Echo>, IoBank) {
        let io = io_bank0::with_pins(30);
        let (dev, echo) = board(cs);
        assert!(dev.attach(io.bank(), 0, None));
        assert!(!dev.attach(io.bank(), 0, None), "once");
        spi_init(&dev, 2, 3);
        (dev, echo, io)
    }

    fn exchange(dev: &Spi, word: u32) -> u32 {
        wr(dev, SSPDR, word);
        tick(dev, FRAME);
        rd(dev, SSPDR)
    }

    #[test]
    fn a_frame_reaches_the_bus_only_through_muxed_pins() {
        let (dev, echo, io) = on_pins(None);
        let bank = io.bank();
        let _cs = select(&dev, 0, true);
        echo.take();
        // Nothing muxed: the target is never clocked and RX is the OR of no
        // pins. The frame still takes its time.
        assert_eq!(exchange(&dev, 0x9f), 0);
        assert_eq!(echo.take(), []);
        for pin in [16, 18, 19] {
            mux(bank, pin, FUNCSEL_SPI);
        }
        assert_eq!(exchange(&dev, 0x9f), 0xa5);
        assert_eq!(echo.take(), [Event::Word(0x9f)]);
        // TX on no pin: the target is clocked and shifts in zeros.
        mux(bank, 19, 5);
        assert_eq!(exchange(&dev, 0x12), 0x60);
        assert_eq!(echo.take(), [Event::Word(0)]);
        mux(bank, 19, FUNCSEL_SPI);
        // RX on no pin: the target answers and nobody hears it.
        mux(bank, 16, 5);
        assert_eq!(exchange(&dev, 0x34), 0);
        assert_eq!(echo.take(), [Event::Word(0x34)]);
        // RX with its input buffer off is no pin either.
        mux(bank, 16, FUNCSEL_SPI);
        bank.pad_write(16, AliasOp::Clear, crate::dev::rp2::pins::PAD_IE);
        assert_eq!(exchange(&dev, 0x56), 0);
        bank.pad_write(16, AliasOp::Set, crate::dev::rp2::pins::PAD_IE);
        echo.take();
        // SCK on no pin — here with its pad's output disabled: nothing is
        // exchanged and RX reads its own pin, pulled down or held up.
        bank.pad_write(18, AliasOp::Set, crate::dev::rp2::pins::PAD_OD);
        assert_eq!(exchange(&dev, 0x78), 0);
        bank.set_external(16, Some(true));
        assert_eq!(exchange(&dev, 0x78), 0xff);
        assert_eq!(echo.take(), []);
    }

    #[test]
    fn the_pins_show_the_idle_levels_and_sspfss() {
        let (dev, echo, io) = on_pins(Some(0));
        let bank = io.bank();
        for pin in [16, 18, 19] {
            mux(bank, pin, FUNCSEL_SPI);
        }
        let level = |pin: u32| bank.inputs(A) & (1 << pin) != 0;
        // SSPFSS on no pin selects nothing.
        assert_eq!(exchange(&dev, 0x9f), 0xff);
        assert_eq!(echo.take(), []);
        mux(bank, 17, FUNCSEL_SPI);
        assert!(level(17) && !level(18) && !level(19), "CSn high, SCK and TX low");
        wr(&dev, SSPDR, 0x9f);
        assert!(!level(17), "low for the frame");
        tick(&dev, FRAME);
        assert!(level(17));
        assert_eq!(
            echo.take(),
            [Event::Select(true), Event::Word(0x9f), Event::Select(false)]
        );
        // Clock polarity is on the pin.
        wr(&dev, SET + SSPCR0, CR0_SPO);
        assert!(level(18));
        // A slave drives none of them.
        wr(&dev, SET + SSPCR1, CR1_MS);
        assert!(!level(17) && !level(18), "released to the pull-downs");
    }

    #[test]
    fn a_gpio_chip_select_frames_a_transfer() {
        let (dev, echo) = board(None);
        spi_init(&dev, 2, 3);
        let id = crate::core::wire::WireIdAllocator::new().alloc();
        let pin = Device::sink(&dev, "csn0", &[id]).unwrap();
        assert!(Device::sink(&dev, "csn8", &[id]).is_none());
        pin.sink.set_level(id, pin.line, Level::High);
        assert_eq!(echo.take(), []);
        pin.sink.set_level(id, pin.line, Level::Low);
        wr(&dev, SSPDR, 0x9f);
        wr(&dev, SSPDR, 0x00);
        tick(&dev, 2 * FRAME);
        pin.sink.set_level(id, pin.line, Level::High);
        assert_eq!(
            echo.take(),
            [
                Event::Select(true),
                Event::Word(0x9f),
                Event::Word(0x00),
                Event::Select(false)
            ]
        );
        // Deselected, the bus answers with the pull-up.
        wr(&dev, SSPDR, 0x55);
        tick(&dev, FRAME);
        rd(&dev, SSPDR);
        rd(&dev, SSPDR);
        assert_eq!(rd(&dev, SSPDR), 0xff);
        assert_eq!(echo.take(), []);
    }

    #[test]
    fn sspfss_pulses_between_frames_unless_sph_is_set() {
        let (dev, echo) = board(Some(0));
        spi_init(&dev, 2, 3);
        wr(&dev, SSPDR, 1);
        wr(&dev, SSPDR, 2);
        tick(&dev, 2 * FRAME);
        assert_eq!(
            echo.take(),
            [
                Event::Select(true),
                Event::Word(1),
                Event::Select(false),
                Event::Select(true),
                Event::Word(2),
                Event::Select(false),
            ]
        );
        wr(&dev, SET + SSPCR0, CR0_SPH);
        wr(&dev, SSPDR, 3);
        wr(&dev, SSPDR, 4);
        tick(&dev, FRAME);
        assert_eq!(
            echo.take(),
            [Event::Select(true), Event::Word(3), Event::Word(4)]
        );
        tick(&dev, FRAME);
        assert_eq!(echo.take(), [Event::Select(false)]);
    }

    /// A jumper: `from`'s level into `to`.
    fn jumper(io: &IoBank, from: &str, to: &str) -> Arc<crate::core::wire::Wire> {
        use crate::core::wire::{Wire, WireIdAllocator};
        let id = WireIdAllocator::new().alloc();
        let back = Device::sink(io, to, &[id]).expect("a pin is an input");
        let wire = Wire::builder()
            .source(id)
            .sink(back.sink, back.line)
            .build_shared();
        Device::connect(io, from, WireSource::new(Arc::clone(&wire), id))
            .expect("a pin is an output");
        wire
    }

    /// Advance the controllers and the bank to `target` the way the
    /// scheduler does — stopping at each one's next event — and call `look`
    /// after each stop.
    fn run_wired(devs: &[&Spi], io: &IoBank, target: u64, mut look: impl FnMut()) {
        loop {
            let next = devs
                .iter()
                .filter_map(|dev| Device::next_event_tick(*dev))
                .chain(Device::next_event_tick(io))
                .filter(|&at| at <= target)
                .min();
            let at = next.unwrap_or(target);
            for dev in devs {
                Device::advance_to(*dev, at);
            }
            Device::advance_to(io, at);
            look();
            if next.is_none() {
                break;
            }
        }
    }

    /// `spi_set_format(spi, 8, cpol, cpha, SPI_MSB_FIRST)`.
    fn set_mode(dev: &Spi, spo: bool, sph: bool) {
        let mode = if spo { CR0_SPO } else { 0 } | if sph { CR0_SPH } else { 0 };
        wr(dev, CLR + SSPCR1, CR1_SSE);
        wr(dev, XOR + SSPCR0, (rd(dev, SSPCR0) ^ (7 | mode)) & 0xcf);
        wr(dev, SET + SSPCR1, CR1_SSE);
    }

    #[test]
    fn a_pin_nobody_observes_shows_the_frame_to_a_read() {
        // GP16–23's raw interrupt word; GP18 is its third nibble.
        const INTR2: u64 = 0x238;
        const SCK_EDGES: u32 = 0b1100 << 8;
        let (dev, _echo, io) = on_pins(None);
        let bank = io.bank();
        for pin in 16..20 {
            mux(bank, pin, FUNCSEL_SPI);
        }
        set_mode(&dev, false, false);
        bank.write_reg(INTR2, u32::MAX, AliasOp::Write, A).unwrap();
        // Software polls SCK and TX through GPIO_IN, tick by tick, while
        // nothing at all is scheduled for them.
        wr(&dev, SSPDR, 0xa5);
        assert_eq!(Device::next_event_tick(&io), None);
        let (mut was, mut edges, mut bits) = (false, 0, 0u32);
        for t in 0..=FRAME {
            Device::advance_to(&io, t);
            let pins = bank.inputs(A);
            let sck = pins >> 18 & 1 != 0;
            if sck != was {
                edges += 1;
                if sck {
                    bits = (bits << 1) | (pins >> 19 & 1) as u32;
                }
                was = sck;
            }
        }
        assert_eq!(edges, 16, "two edges a bit");
        assert_eq!(bits, 0xa5);
        tick(&dev, FRAME);
        Device::advance_to(&io, FRAME + 1);
        assert_eq!(bank.inputs(A) >> 18 & 3, 0, "idle again");
        assert_eq!(bank.read_reg(INTR2, A).unwrap() & SCK_EDGES, SCK_EDGES);
        // A frame no read looked at still left its edges in INTR.
        bank.write_reg(INTR2, u32::MAX, AliasOp::Write, A).unwrap();
        assert_eq!(bank.read_reg(INTR2, A).unwrap() & SCK_EDGES, 0);
        wr(&dev, SSPDR, 0x3c);
        tick(&dev, 2 * FRAME);
        Device::advance_to(&io, 4 * FRAME);
        assert_eq!(bank.read_reg(INTR2, A).unwrap() & SCK_EDGES, SCK_EDGES);
        assert_eq!(Device::next_event_tick(&io), None);
    }

    #[test]
    fn an_observed_frame_is_its_clock_and_its_bits_in_all_four_modes() {
        for (spo, sph) in [(false, false), (false, true), (true, false), (true, true)] {
            let (dev, _echo, io) = on_pins(None);
            let bank = io.bank();
            for pin in 16..20 {
                mux(bank, pin, FUNCSEL_SPI);
            }
            set_mode(&dev, spo, sph);
            // Unobserved, the pins show the idle levels and no event is
            // asked of the bank.
            wr(&dev, SSPDR, 0x12);
            assert_eq!(Device::next_event_tick(&io), None);
            tick(&dev, FRAME);
            Device::advance_to(&io, FRAME);

            // Wires on SCK, TX and CSn: a logic analyser.
            let sck = probe(&io, "gpio18");
            let tx = probe(&io, "gpio19");
            let csn = probe(&io, "gpio17");
            assert_eq!(sck.high(), spo, "the clock idles at SPO");
            assert!(csn.high());
            wr(&dev, SSPDR, 0xa5);
            wr(&dev, SSPDR, 0x3c);
            assert!(!csn.high(), "SSPFSS falls with the frame");
            // Capture as a target would: on the edge away from idle with
            // SPH clear, on the edge back to it with SPH set. (With SPH set
            // the first edge is the write itself.)
            let (mut was, mut bits, mut edges) = (spo, Vec::new(), 0);
            let mut look = || {
                let now = sck.high();
                if now != was {
                    edges += 1;
                    if (now != spo) != sph {
                        bits.push(tx.high());
                    }
                    was = now;
                }
            };
            look();
            run_wired(&[&dev], &io, FRAME + 2 * FRAME + 10, &mut look);
            assert_eq!(edges, 32, "mode {spo}/{sph}: two edges a bit");
            let word = |bits: &[bool]| bits.iter().fold(0u32, |w, &b| (w << 1) | u32::from(b));
            assert_eq!(word(&bits[..8]), 0xa5, "mode {spo}/{sph}");
            assert_eq!(word(&bits[8..]), 0x3c, "mode {spo}/{sph}");
            assert_eq!(sck.high(), spo);
            assert!(csn.high(), "and SSPFSS rises after the last");
            assert_eq!(Device::next_event_tick(&io), None, "idle again");
        }
    }

    /// SPI0 the master and SPI1 a slave on one bank, jumpered: SCK GP18 to
    /// GP14, CSn GP17 to GP13, TX GP19 to RX GP12, and the slave's TX GP15
    /// to the master's RX GP16.
    fn master_and_slave(spo: bool, sph: bool) -> (Spi, Spi, IoBank, Vec<Arc<crate::core::wire::Wire>>) {
        let io = io_bank0::with_pins(30);
        let (master, _) = board(None);
        let (slave, _) = board(None);
        assert!(master.attach(io.bank(), 0, None));
        assert!(slave.attach(io.bank(), 1, None));
        for pin in 12..20 {
            mux(io.bank(), pin, FUNCSEL_SPI);
        }
        let wires = [("gpio18", "gpio14"), ("gpio17", "gpio13"), ("gpio19", "gpio12"), ("gpio15", "gpio16")]
            .map(|(from, to)| jumper(&io, from, to))
            .to_vec();
        spi_init(&master, 2, 3);
        set_mode(&master, spo, sph);
        // spi_init, spi_set_format, spi_set_slave(spi, true).
        spi_init(&slave, 2, 3);
        set_mode(&slave, spo, sph);
        wr(&slave, CLR + SSPCR1, CR1_SSE);
        wr(&slave, SET + SSPCR1, CR1_MS);
        wr(&slave, SET + SSPCR1, CR1_SSE);
        (master, slave, io, wires)
    }

    #[test]
    fn a_slave_answers_a_master_bit_for_bit_over_jumpers() {
        for (spo, sph) in [(false, false), (true, true), (false, true), (true, false)] {
            let (master, slave, io, _wires) = master_and_slave(spo, sph);
            assert!(io.bank().pin_level(13), "deselected");
            assert_eq!(rd(&slave, SSPSR), SR_TNF | SR_TFE);
            // What the slave will say, queued before it is asked.
            for word in [0x81, 0x42, 0x24] {
                wr(&slave, SSPDR, word);
            }
            assert_eq!(rd(&slave, SSPSR) & SR_TFE, 0, "waiting in its FIFO");
            for word in [0x0f, 0xf0, 0x5a] {
                wr(&master, SSPDR, word);
            }
            run_wired(&[&master, &slave], &io, 3 * FRAME + 10, || {});
            for (mine, theirs) in [(0x81, 0x0f), (0x42, 0xf0), (0x24, 0x5a)] {
                assert_eq!(rd(&master, SSPDR), mine, "mode {spo}/{sph}: the master read");
                assert_eq!(rd(&slave, SSPDR), theirs, "mode {spo}/{sph}: the slave read");
            }
            assert_eq!(rd(&master, SSPSR), SR_TNF | SR_TFE);
            assert_eq!(rd(&slave, SSPSR), SR_TNF | SR_TFE);
            assert!(io.bank().pin_level(13), "deselected again");

            // With nothing queued the slave sends zeros, and still receives.
            wr(&master, SSPDR, 0x77);
            run_wired(&[&master, &slave], &io, 5 * FRAME, || {});
            assert_eq!(rd(&master, SSPDR), 0);
            assert_eq!(rd(&slave, SSPDR), 0x77);
        }
    }

    #[test]
    fn a_slave_overruns_and_keeps_what_it_had() {
        let (master, slave, io, _wires) = master_and_slave(false, true);
        let mut at = 0;
        for word in 0..9 {
            wr(&master, SSPDR, 0x10 + word);
            at += FRAME + 4;
            run_wired(&[&master, &slave], &io, at, || {});
            let _ = rd(&master, SSPDR);
        }
        assert_ne!(rd(&slave, SSPRIS) & INT_ROR, 0, "a ninth word into eight");
        assert_eq!(rd(&slave, SSPSR) & SR_RFF, SR_RFF);
        for word in 0..8 {
            assert_eq!(rd(&slave, SSPDR), 0x10 + word);
        }
    }

    #[test]
    fn a_snapshot_resumes_a_wired_frame_and_a_slave_mid_word() {
        let (master, slave, io, _wires) = master_and_slave(false, false);
        wr(&slave, SSPDR, 0xc3);
        wr(&master, SSPDR, 0x96);
        run_wired(&[&master, &slave], &io, FRAME / 2 + 1, || {});
        for (dev, name) in [(&master, "master"), (&slave, "slave")] {
            let (restored, _) = board(None);
            crate::dev::rp2::round_trip(dev, &restored);
            let before = dev.shared.state.lock().clone();
            let after = restored.shared.state.lock().clone();
            assert_eq!(before, after, "{name}");
        }
        let frame = master.shared.state.lock().frame.expect("in flight");
        assert!(frame.wire.is_some() && frame.rx_pin);
        assert_eq!((frame.taken, frame.sampled), (4, 0xc));
        assert_eq!(slave.shared.state.lock().slave.count, 4);
        run_wired(&[&master, &slave], &io, 2 * FRAME, || {});
        assert_eq!(rd(&master, SSPDR), 0xc3);
        assert_eq!(rd(&slave, SSPDR), 0x96);
    }

    #[test]
    fn interrupts_follow_the_fifos_and_the_receive_timeout() {
        let (dev, _echo) = board(None);
        let (_wire, irq) = watch(&dev, IRQ_PIN);
        spi_init(&dev, 2, 3);
        assert!(!irq.is_high());
        wr(&dev, SSPIMSC, INT_RX | INT_RT | INT_ROR);
        for n in 0..3 {
            wr(&dev, SSPDR, n);
        }
        tick(&dev, 3 * FRAME);
        assert_eq!(rd(&dev, SSPRIS), INT_TX);
        assert!(!irq.is_high());
        // 32 bit periods of nothing with data waiting.
        assert_eq!(Device::next_event_tick(&dev), Some(3 * FRAME + 32 * 6));
        tick(&dev, 32 * 6);
        assert_eq!(rd(&dev, SSPMIS), INT_RT);
        assert!(irq.is_high());
        wr(&dev, SSPICR, INT_RT);
        assert!(!irq.is_high());
        // A fourth frame reaches half full.
        wr(&dev, SSPDR, 3);
        tick(&dev, FRAME);
        assert_eq!(rd(&dev, SSPMIS), INT_RX);
        assert!(irq.is_high());
        rd(&dev, SSPDR);
        assert!(!irq.is_high());
        // The timeout again, cleared this time by emptying the FIFO.
        tick(&dev, 32 * 6);
        assert_eq!(rd(&dev, SSPMIS), INT_RT);
        for _ in 0..3 {
            rd(&dev, SSPDR);
        }
        assert_eq!(rd(&dev, SSPRIS), INT_TX);
        // TXIM on an idle controller interrupts at once; five queued frames
        // put the FIFO above half.
        wr(&dev, SSPIMSC, INT_TX);
        assert!(irq.is_high());
        for n in 0..6 {
            wr(&dev, SSPDR, n);
        }
        assert!(!irq.is_high());
        tick(&dev, FRAME);
        assert!(irq.is_high());
    }

    #[test]
    fn the_dma_requests_are_levels_gated_by_sspdmacr() {
        let (dev, _echo) = board(None);
        let (_tx_wire, tx) = watch(&dev, TX_DREQ_PIN);
        let (_rx_wire, rx) = watch(&dev, RX_DREQ_PIN);
        assert!(!tx.is_high() && !rx.is_high());
        spi_init(&dev, 2, 3);
        assert!(tx.is_high() && !rx.is_high());
        for n in 0..9 {
            wr(&dev, SSPDR, n);
        }
        assert!(!tx.is_high(), "the TX FIFO is full");
        tick(&dev, FRAME);
        assert!(tx.is_high() && rx.is_high());
        wr(&dev, CLR + SSPDMACR, DMACR_RXDMAE);
        assert!(!rx.is_high());
        wr(&dev, SET + SSPDMACR, DMACR_RXDMAE);
        rd(&dev, SSPDR);
        assert!(!rx.is_high());
    }

    #[test]
    fn debug_and_alias_accesses_do_not_pop_the_receive_fifo() {
        let (dev, _echo) = board(None);
        spi_init(&dev, 2, 3);
        wr(&dev, SET + SSPCR1, CR1_LBM);
        wr(&dev, SSPDR, 0x42);
        tick(&dev, FRAME);
        assert_eq!(dev.shared.read_reg(SSPDR, MemAttrs::DEBUG).unwrap(), 0x42);
        assert_ne!(rd(&dev, SSPSR) & SR_RNE, 0);
        // The interposer reads SSPDR before it writes it; that read peeks.
        wr(&dev, SET + SSPDR, 0x01);
        tick(&dev, FRAME);
        assert_eq!(rd(&dev, SSPDR), 0x42);
        assert_eq!(rd(&dev, SSPDR), 0x43, "0x42 | 0x01 went out");
        assert_eq!(
            dev.shared
                .write_reg(SSPCR1, 0, AliasOp::Write, MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        assert_eq!(rd(&dev, SSPCR1), CR1_SSE | CR1_LBM);
        // SSPICR through SET clears; through CLR it clears nothing.
        for n in 0..10 {
            wr(&dev, SSPDR, n);
        }
        tick(&dev, 10 * FRAME);
        assert_ne!(rd(&dev, SSPRIS) & INT_ROR, 0);
        wr(&dev, CLR + SSPICR, INT_ROR);
        assert_ne!(rd(&dev, SSPRIS) & INT_ROR, 0);
        wr(&dev, SET + SSPICR, INT_ROR);
        assert_eq!(rd(&dev, SSPRIS) & INT_ROR, 0);
    }

    #[test]
    fn slave_mode_and_a_disabled_port_start_nothing() {
        let (dev, echo) = board(Some(0));
        spi_init(&dev, 2, 3);
        wr(&dev, CLR + SSPCR1, CR1_SSE);
        wr(&dev, SSPDR, 1);
        tick(&dev, 10 * FRAME);
        assert_eq!(rd(&dev, SSPSR), SR_BSY | SR_TNF, "queued, not sent");
        wr(&dev, SSPCR1, CR1_SSE | CR1_MS);
        tick(&dev, 10 * FRAME);
        assert_eq!(echo.take(), []);
        wr(&dev, SSPCR1, CR1_SSE);
        assert_eq!(echo.take(), [Event::Select(true), Event::Word(1)]);
    }

    #[test]
    fn a_snapshot_round_trips_mid_frame() {
        let (saved, _echo) = board(None);
        spi_init(&saved, 2, 3);
        let _pin = select(&saved, 0, true);
        wr(&saved, SSPIMSC, INT_RX);
        for n in 0..4 {
            wr(&saved, SSPDR, 0x10 + n);
        }
        tick(&saved, FRAME + 7);
        let (restored, echo) = board(None);
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = saved.shared.state.lock().clone();
        let after = restored.shared.state.lock().clone();
        assert_eq!(before, after, "identical state");
        assert_eq!(restored.bus().selected(), Some(ChipSelect(0)));
        assert_eq!(echo.take(), [], "a restored select is not an edge");
        assert_eq!(
            Device::next_event_tick(&restored),
            Device::next_event_tick(&saved)
        );
        for dev in [&saved, &restored] {
            tick(dev, 3 * FRAME);
            assert_eq!(rd(dev, SSPSR), SR_RNE | SR_TNF | SR_TFE);
            assert_eq!(rd(dev, SSPDR), 0xa5);
        }
        Device::reset(&restored, ResetKind::Cold);
        assert_eq!(rd(&restored, SSPSR), 0x3);
        assert_eq!(rd(&restored, SSPCR1), 0);
    }


    #[test]
    fn the_resets_line_abandons_the_frame_and_restores_the_registers() {
        use crate::dev::rp2::resetin::testkit as line;

        let (dev, echo) = board(Some(0));
        let (_wi, irq) = watch(&dev, IRQ_PIN);
        let (_wt, tx) = watch(&dev, TX_DREQ_PIN);
        let pin = line::released(&dev);
        spi_init(&dev, 2, 3);
        wr(&dev, SSPIMSC, 0x8);
        wr(&dev, SSPDR, 0x11);
        wr(&dev, SSPDR, 0x22);
        tick(&dev, FRAME / 2);
        assert_eq!(echo.take(), [Event::Select(true), Event::Word(0x11)]);
        assert!(irq.is_high() && tx.is_high());

        // `reset_block(RESET_SPI0)`, half-way through a frame.
        line::set(&pin, true);
        assert_eq!(echo.take(), [Event::Select(false)], "SSPFSS is released");
        assert!(!irq.is_high() && !tx.is_high());
        assert_eq!(Device::next_event_tick(&dev), None, "no frame in flight");
        assert_eq!(line::rd(&dev, SSPSR), 0, "a held block reads zero");
        assert_eq!(line::rd(&dev, 0xfe0), 0, "the identification too");
        line::wr(&dev, SSPDR, 0x33);
        tick(&dev, 4 * FRAME);
        assert_eq!(echo.take(), [], "and sends nothing");

        line::set(&pin, false);
        line::assert_reset_registers(&dev, &board(None).0);
        assert_eq!(rd(&dev, SSPSR), 0x3);
        assert_eq!(rd(&dev, SSPCPSR), 0);
        // The bus and its target are still there: `spi_init` and a transfer.
        spi_init(&dev, 2, 3);
        wr(&dev, SSPDR, 0x44);
        tick(&dev, FRAME);
        assert_eq!(
            echo.take(),
            [Event::Select(true), Event::Word(0x44), Event::Select(false)]
        );
        assert_eq!(rd(&dev, SSPDR), 0xee, "what the target held: !0x11");
    }
}
