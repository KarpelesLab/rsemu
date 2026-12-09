//! The SAM D5x serial communication interface (`samd51.sercom`;
//! DS60001507N §33–36): one block that is a USART, an SPI master or an I²C
//! master as `CTRLA.MODE` says.
//!
//! | Offset | USART (MODE 0, 1) | SPI master (MODE 3) | I²C master (MODE 5) |
//! | --- | --- | --- | --- |
//! | `0x00` | `CTRLA` | `CTRLA` | `CTRLA` |
//! | `0x04` | `CTRLB`: `CHSIZE`, `SBMODE`, `PMODE`, `TXEN`, `RXEN` | `CTRLB`: `CHSIZE`, `MSSEN`, `RXEN` | `CTRLB`: `SMEN`, `CMD` (17:16), `ACKACT` (18) |
//! | `0x08` | `CTRLC` | `CTRLC` | `CTRLC` |
//! | `0x0c` | `BAUD` (16 bits), `RXPL` (`0x0e`) | `BAUD` (8 bits) | `BAUD` (32 bits) |
//! | `0x14`, `0x16`, `0x18` | `INTENCLR`, `INTENSET`, `INTFLAG`: `DRE`, `TXC`, `RXC`, `RXS`, …, `ERROR` | the same: `DRE`, `TXC`, `RXC`, `SSL`, `ERROR` | the same: `MB`, `SB`, `ERROR` |
//! | `0x1a` | `STATUS` | `STATUS` | `STATUS`: `RXNACK` (2), `BUSSTATE` (5:4), … |
//! | `0x1c` | `SYNCBUSY`: always zero | | |
//! | `0x20`, `0x22` | `RXERRCNT`, `LENGTH` | `LENGTH` (`0x22`) | |
//! | `0x24` | | `ADDR` | `ADDR`: address and direction |
//! | `0x28` | `DATA` | `DATA` | `DATA` |
//! | `0x30` | `DBGCTRL` | `DBGCTRL` | `DBGCTRL` |
//!
//! The block has four interrupt lines, as the NVIC table gives each SERCOM:
//! `irq0` is `INTFLAG` bit 0 (`DRE`/`MB`), `irq1` bit 1 (`TXC`/`SB`), `irq2`
//! bit 2 (`RXC`), and `irq3` bits 3 to 7.
//!
//! # USART (§34)
//!
//! On the character port named by `port`, or on a line to another device on
//! the board, `link` (see *A link to another device*). A character is a start bit,
//! `CHSIZE` data bits, a parity bit if `FORM` asks for one, and one or two
//! stop bits (`SBMODE`); its time is that many bits at the rate `BAUD` sets
//! from the object's clock — `GCLK_SERCOMx_CORE`, which `samd51.clocks`
//! re-rates — by Table 33-2's equations: arithmetic (`SAMPR` 0, 2, 4:
//! `f/S × (1 − BAUD/65536)`) or fractional (`SAMPR` 1, 3, 5:
//! `f / (S × (BAUD + FP/8))`), with `S` 16, 8 or 3 samples a bit.
//!
//! * Writing `DATA` with `TXEN` set queues a character: one in the shift
//!   register and one in `DATA` make the transmitter full, and `DRE` is the
//!   room for another. Each leaves for the port when its character time has
//!   passed, and `TXC` is set when the last has gone with nothing behind it.
//! * With `RXEN` set the port is sampled once a character time, a byte at a
//!   time, into a two-deep receive buffer; `RXC` says it holds one, and a
//!   read of `DATA` takes the oldest — except a debugger's, which takes
//!   nothing. A byte the port offers while the buffer is full stays in the
//!   port. Parity, framing and overflow errors do not happen.
//!
//! ## A link to another device
//!
//! `link = "<name>"` puts the USART on one end (`side`, default `"a"`) of a
//! [`bus::uart`](crate::bus::uart) link instead of a character port: the
//! serial line runs to another chip on the board — the BitBox02 Nova's
//! Bluetooth co-processor on SERCOM0 — rather than out of the machine, so
//! nothing on it is recorded as host input. `port` and `link` are two
//! different lines, and naming both is refused.
//!
//! The far end hands its bytes over all at once; the line spaces them out.
//! With `RXEN` set and the receiver idle, a byte waiting on the link starts
//! a frame, which ends a character time later (§34.6.2, "Data Reception"):
//! the character moves into the two-level receive buffer and `RXC` rises,
//! one character a character time, and the next byte's frame starts as the
//! last ends. The link tells the SERCOM when the far end writes
//! ([`LinkEnd::on_arrival`]), so the first frame starts at the SERCOM's next
//! tick rather than wherever the scheduler's round happens to close. Bytes
//! the far end sends while the receiver is off wait on the link, as on
//! `st.usart`.
//!
//! The line does not wait for software. A character that ends with the
//! buffer full stays in the receive shift register, and a start bit that
//! arrives while it is there is an overflow (§34.6.2, "Data Reception";
//! §34.8, `STATUS.BUFOVF`): `BUFOVF` and `INTFLAG.ERROR` are set and that
//! frame is lost. Reading `DATA` makes room, and the waiting character moves
//! into the buffer. `BUFOVF` is set at the overflow whatever `CTRLA.IBON`
//! says; its in-stream position for `IBON` = 0 is not modelled.
//!
//! ### Hardware handshaking
//!
//! With `CTRLA.TXPO` = 2 (RTS on PAD2, CTS on PAD3; §34.8.1) in the
//! asynchronous internal-clock mode, the receiver drives RTS high while it
//! is disabled or its receive buffer is full (§34.6.3.2, "Hardware
//! Handshaking"), and the far end stops after the character in progress,
//! which the receiver keeps in the shift register until the buffer has
//! room. On a link that is the rule above with the overflow taken out: a
//! byte stays on the link while the shift register holds a character the
//! buffer had no room for, and starts its frame once a `DATA` read has
//! moved that character into the buffer. A far end that writes a burst at
//! once therefore loses nothing to a firmware that serves `RXC` late — the
//! buffer and the shift register take three characters, and the rest wait.
//! A receiver that is off leaves the bytes on the link, with or without
//! handshaking. Any other `TXPO` overflows as before.
//!
//! The RTS level is the `rts` output (low whenever handshaking is off), for
//! a board to wire to the pad's PORT function — `fnd_pa6` for SERCOM0's
//! PAD2 on PA06. CTS is not modelled: a link has no wire for it, so the
//! transmitter never waits, and `STATUS.CTS` reads zero.
//!
//! A character written to `DATA` reaches the link when its character time
//! on the wire has passed, as on a port. The frame being received, the
//! character waiting in the shift register and the bytes on the link not yet
//! taken are all in the snapshot.
//!
//! The DMAC's trigger inputs follow `RXC` and `DRE` as for a port; it serves
//! a request a tick of its own clock after it rises (`dev::samd51::dmac`),
//! far inside a character time.
//!
//! # SPI master (§35)
//!
//! Master of the SPI bus `spi`, at chip select `cs`. A write of `DATA`
//! exchanges one character at once — the time on the wire is not modelled —
//! leaving `DRE` set and setting `TXC`, and, with `RXEN`, `RXC` with the
//! byte that came back. The chip select a firmware drives from a GPIO is
//! the `ss` input, active low: wired to the PORT pin, the bus select
//! follows it; left unwired, each character is a selection of its own.
//!
//! # I²C master (§36)
//!
//! Master of the I²C bus `i2c`. Every bus operation completes inside the
//! write that starts it:
//!
//! * a write of `ADDR` sends a start (or a repeated start) and the address;
//!   for a write it sets `MB` and `STATUS.RXNACK` from the acknowledge, for a
//!   read that is acknowledged it reads the first byte into `DATA` and sets
//!   `SB` (a refused read sets `MB` and `RXNACK`, as Case 2 of §36.6.2.4.2);
//! * a write of `DATA` sends the byte and sets `MB` and `RXNACK`;
//! * `CTRLB.CMD` = 1 sends a repeated start with `ADDR` again, 2 reads the
//!   next byte (`SB`), 3 sends a stop and leaves the bus idle;
//! * in smart mode (`SMEN`) a read of `DATA` sends `ACKACT` and, if that is
//!   an acknowledge, reads the next byte — which, like `CMD` = 2's, sets `SB`
//!   only after the nine SCL periods it takes on the wire (`BAUD`'s
//!   `10 + BAUD + BAUDLOW` generic clock cycles each, §36.6.2.4.1). A driver
//!   that reads `DATA` and then writes `SB` to clear the flag it served (as
//!   ASF4-generated code does) would otherwise clear the next byte's too.
//!
//! `BUSSTATE` is `IDLE` after a stop, `OWNER` during a transaction, and
//! firmware's write of `IDLE` out of the reset's `UNKNOWN` is honoured. The
//! acknowledge a byte gets is given to the slave when the byte is taken, so
//! the last byte of a read is acknowledged and then followed by the stop —
//! the bus model has no way to say "acknowledge later".
//!
//! # DMA and what is not here
//!
//! `dma-rx` and `dma-tx` are the requests a board wires to the DMAC's
//! trigger inputs (`SERCOMn_DMAC_ID_RX/TX`): high while `RXC` and `DRE` are,
//! in USART and SPI modes. The SPI and I²C slave modes, the USART's
//! synchronous, IrDA, LIN and ISO 7816 modes, the 32-bit data extension
//! (`DATA32B`) and the I²C `LENEN` automatic length are not modelled.
//!
//! Sources: the DS sections above; offsets from the SAMD51 DFP's
//! `component/sercom.h` (Apache-2.0, © Microchip Technology Inc.). No
//! emulator source of any licence was consulted.

use alloc::collections::VecDeque;
use alloc::format;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::bus::i2c::{self, Ack, Address, Direction, I2cBus};
use crate::bus::spi::{self, ChipSelect, SpiBus};
use crate::core::device::{DeviceClass, PropertySpec, ResetKind};
use crate::bus::uart::{LinkEnd, Side, links};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, merge, read_regs, write_regs};
use crate::host::chardev::{CharDevice, ports};
use crate::machine::validate::{PortDir, PropSchema};

const CLASS_NAME: &str = "samd51.sercom";
/// The snapshot chunk version. Version 3 appended the link's receive frame,
/// the character waiting in the shift register and the bytes in flight
/// toward this end of a `link` ([`migrations`]).
const STATE_VERSION: u32 = 3;

/// "No byte in flight" in [`State::sb_due`].
const NO_BYTE: u64 = u64::MAX;

/// "No character" in [`State::rx_frame`] and [`State::rx_held`].
const NO_CHAR: u32 = u32::MAX;
/// In [`State::rx_frame`]: the frame started while the shift register was
/// still holding a character, so it is lost (`BUFOVF`).
const LOST: u32 = 1 << 31;

/// `STATUS.BUFOVF` (§34.8).
const BUFOVF: u32 = 1 << 2;

const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
/// USART `CTRLA.CMODE`: synchronous communication.
const CMODE: u32 = 1 << 28;
/// USART `CTRLA.TXPO` = 2: TxD on PAD0, RTS on PAD2, CTS on PAD3 (§34.8.1).
const TXPO_FLOW: u32 = 2;

const MODE_USART_INT: u32 = 1;
const MODE_SPI_MASTER: u32 = 3;
const MODE_I2C_MASTER: u32 = 5;

// INTFLAG.
const DRE: u32 = 1 << 0;
const TXC: u32 = 1 << 1;
const RXC: u32 = 1 << 2;
const MB: u32 = 1 << 0;
const SB: u32 = 1 << 1;
const ERROR: u32 = 1 << 7;

// USART CTRLB.
const TXEN: u32 = 1 << 16;
const RXEN: u32 = 1 << 17;

// I2C.
const SMEN: u32 = 1 << 8;
const ACKACT: u32 = 1 << 18;
const RXNACK: u32 = 1 << 2;
const BUSSTATE_IDLE: u32 = 1;
const BUSSTATE_OWNER: u32 = 2;

/// Characters the USART receive buffer holds.
const RX_DEPTH: usize = 2;
/// Characters in flight on the transmit side: the shift register and DATA.
const TX_DEPTH: usize = 2;

// Register identifiers.
const R_CTRLA: u32 = 0;
const R_CTRLB: u32 = 1;
const R_CTRLC: u32 = 2;
const R_BAUD: u32 = 3;
const R_RXPL: u32 = 4;
const R_INTENCLR: u32 = 5;
const R_INTENSET: u32 = 6;
const R_INTFLAG: u32 = 7;
const R_STATUS: u32 = 8;
const R_SYNCBUSY: u32 = 9;
const R_RXERRCNT: u32 = 10;
const R_LENGTH: u32 = 11;
const R_ADDR: u32 = 12;
const R_DATA: u32 = 13;
const R_DBGCTRL: u32 = 14;

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    ctrla: u32,
    ctrlb: u32,
    ctrlc: u32,
    baud: u32,
    rxpl: u32,
    inten: u32,
    /// The flags software clears (`TXC`, the I²C `MB`/`SB`, `ERROR`, …);
    /// `DRE` and `RXC` are computed in USART and SPI modes.
    flag: u32,
    status: u32,
    length: u32,
    addr: u32,
    dbgctrl: u32,
    /// USART: characters in the transmitter, the first in the shift register.
    tx: VecDeque<u16>,
    /// USART: when the character in the shift register has gone.
    tx_done: u64,
    /// USART and SPI: received characters, oldest first.
    rx: VecDeque<u16>,
    /// USART: when the port is next sampled.
    rx_next: u64,
    /// USART on a link: the character being received, with [`LOST`] if the
    /// frame overflowed, or [`NO_CHAR`]; and the tick its frame ends.
    rx_frame: u32,
    rx_end: u64,
    /// USART on a link: a received character waiting in the shift register
    /// for room in the buffer, or [`NO_CHAR`].
    rx_held: u32,
    /// I²C: the byte in `DATA`, and whether the transaction reads.
    data: u32,
    reading: bool,
    /// I²C: the tick a byte the controller is clocking in lands on, setting
    /// `SB`, or [`NO_BYTE`].
    sb_due: u64,
    /// SPI: the `ss` input is low.
    ss_low: bool,
    tick: u64,
}

impl State {
    fn fresh(tick: u64) -> State {
        State {
            ctrla: 0,
            ctrlb: 0,
            ctrlc: 0,
            baud: 0,
            rxpl: 0,
            inten: 0,
            flag: 0,
            status: 0,
            length: 0,
            addr: 0,
            dbgctrl: 0,
            tx: VecDeque::new(),
            tx_done: 0,
            rx: VecDeque::new(),
            rx_next: 0,
            rx_frame: NO_CHAR,
            rx_end: 0,
            rx_held: NO_CHAR,
            data: 0,
            reading: false,
            sb_due: NO_BYTE,
            ss_low: false,
            tick,
        }
    }

    /// I²C: how long a byte and its acknowledge take, in ticks of the
    /// SERCOM's generic clock: nine SCL periods of `10 + BAUD + BAUDLOW`, or
    /// `10 + 2 × BAUD` when `BAUDLOW` is zero (§36.6.2.4.1; the rise time
    /// term is the board's and is left out).
    fn i2c_byte_ticks(&self) -> u64 {
        let baud = u64::from(self.baud & 0xff);
        let low = u64::from(self.baud >> 8 & 0xff);
        9 * (10 + baud + if low == 0 { baud } else { low })
    }

    fn mode(&self) -> u32 {
        self.ctrla >> 2 & 7
    }

    fn enabled(&self) -> bool {
        self.ctrla & ENABLE != 0
    }

    fn usart(&self) -> bool {
        self.mode() <= MODE_USART_INT
    }

    /// The USART's receiver is on.
    fn receiving(&self) -> bool {
        self.enabled() && self.usart() && self.ctrlb & RXEN != 0
    }

    /// Move the character waiting in the shift register into the buffer, if
    /// there is room for it.
    fn unhold(&mut self) {
        if self.rx_held != NO_CHAR && self.rx.len() < RX_DEPTH {
            self.rx.push_back(self.rx_held as u16);
            self.rx_held = NO_CHAR;
        }
    }

    /// Hardware handshaking is on (§34.6.3.2): the USART with the internal
    /// clock, asynchronous, and `CTRLA.TXPO` = 2, which puts RTS on PAD2 and
    /// CTS on PAD3 (§34.8.1).
    fn flow_control(&self) -> bool {
        self.enabled()
            && self.mode() == MODE_USART_INT
            && self.ctrla & CMODE == 0
            && self.ctrla >> 16 & 3 == TXPO_FLOW
    }

    /// The level of RTS while hardware handshaking is on: high (do not send)
    /// while the receiver is disabled or the receive buffer is full
    /// (§34.6.3.2). Low when handshaking is off, as PAD2 is then not RTS.
    fn rts(&self) -> bool {
        self.flow_control() && (self.ctrlb & RXEN == 0 || self.rx.len() >= RX_DEPTH)
    }

    /// With hardware handshaking, the far end holds its next byte: RTS is
    /// high and the frame it sent after RTS rose already waits in the shift
    /// register, so nothing it starts now could land anywhere. RTS rises as
    /// the buffer fills; the far end stops "after the ongoing transmission"
    /// (§34.6.3.2), whose character the receiver keeps in the shift register
    /// until a `DATA` read makes room — the buffer plus the shift register
    /// is the depth a sender that reacts a character late can count on.
    fn held_off(&self) -> bool {
        self.flow_control() && self.rx_held != NO_CHAR
    }

    /// The tick of the receiver's next event on a link: the end of the frame
    /// on the wire, or the next tick if a byte is waiting to start one.
    fn link_rx_event(&self, waiting: bool) -> Option<u64> {
        if self.rx_frame != NO_CHAR {
            Some(self.rx_end)
        } else if waiting && self.receiving() && !self.held_off() {
            Some(self.tick + 1)
        } else {
            None
        }
    }

    fn chsize_mask(&self) -> u16 {
        match self.ctrlb & 7 {
            1 => 0x1ff,
            5 => 0x1f,
            6 => 0x3f,
            7 => 0x7f,
            _ => 0xff,
        }
    }

    /// `INTFLAG` as it reads.
    fn flags(&self) -> u32 {
        let mut f = self.flag;
        match self.mode() {
            m if m <= MODE_USART_INT => {
                if self.enabled() && self.ctrlb & TXEN != 0 && self.tx.len() < TX_DEPTH {
                    f |= DRE;
                }
                if !self.rx.is_empty() {
                    f |= RXC;
                }
            }
            MODE_SPI_MASTER => {
                if self.enabled() {
                    f |= DRE;
                }
                if !self.rx.is_empty() {
                    f |= RXC;
                }
            }
            _ => {}
        }
        f
    }

    /// Clock ticks one character takes on the USART.
    fn char_ticks(&self) -> u64 {
        let data_bits = match self.ctrlb & 7 {
            1 => 9,
            5 => 5,
            6 => 6,
            7 => 7,
            _ => 8,
        };
        let parity = u64::from(self.ctrla >> 24 & 0xf == 1);
        let stop = if self.ctrlb >> 6 & 1 != 0 { 2 } else { 1 };
        let bits = 1 + data_bits + parity + stop;
        let sampr = self.ctrla >> 13 & 7;
        let samples: u64 = match sampr {
            0 | 1 => 16,
            2 | 3 => 8,
            _ => 3,
        };
        let ticks = if sampr.is_multiple_of(2) {
            // Arithmetic: f_baud = f / S × (65536 − BAUD) / 65536.
            let den = 65536 - u64::from(self.baud & 0xffff);
            (bits * samples * 65536).div_ceil(den.max(1))
        } else {
            // Fractional: f_baud = f / (S × (BAUD + FP/8)).
            let int = u64::from(self.baud & 0x1fff);
            let fp = u64::from(self.baud >> 13 & 7);
            (bits * samples * (8 * int + fp)).div_ceil(8)
        };
        ticks.max(1)
    }
}

/// A SAM D5x SERCOM.
#[derive(Debug)]
pub struct Sercom {
    port: Option<Arc<dyn CharDevice>>,
    /// `link = "<name>"`: the USART's line is this end of a link to another
    /// device on the board, in place of `port`.
    link: Option<Arc<LinkEnd>>,
    spi: Option<(Arc<SpiBus>, ChipSelect)>,
    i2c: Option<Arc<I2cBus>>,
    /// Whether a board wired `ss`; configuration, fixed at construction.
    ss_wired: Mutex<bool>,
    state: Mutex<State>,
    /// The DMA request and RTS levels last driven: derived, re-driven by
    /// `announce`.
    driven: Mutex<(bool, bool, bool)>,
}

fn layout(mode: u32) -> impl Fn(u32) -> Option<periph::Place> {
    move |at| match at {
        0x00..=0x03 => Some((R_CTRLA, 0x00, 4)),
        0x04..=0x07 => Some((R_CTRLB, 0x04, 4)),
        0x08..=0x0b => Some((R_CTRLC, 0x08, 4)),
        0x0c..=0x0f if mode == MODE_I2C_MASTER => Some((R_BAUD, 0x0c, 4)),
        0x0c | 0x0d if mode <= MODE_USART_INT => Some((R_BAUD, 0x0c, 2)),
        0x0c => Some((R_BAUD, 0x0c, 1)),
        0x0e if mode <= MODE_USART_INT => Some((R_RXPL, 0x0e, 1)),
        0x14 => Some((R_INTENCLR, 0x14, 1)),
        0x16 => Some((R_INTENSET, 0x16, 1)),
        0x18 => Some((R_INTFLAG, 0x18, 1)),
        0x1a | 0x1b => Some((R_STATUS, 0x1a, 2)),
        0x1c..=0x1f => Some((R_SYNCBUSY, 0x1c, 4)),
        0x20 if mode <= MODE_USART_INT => Some((R_RXERRCNT, 0x20, 1)),
        0x22 | 0x23 if mode != MODE_I2C_MASTER => Some((R_LENGTH, 0x22, 2)),
        0x24..=0x27 if mode > MODE_USART_INT => Some((R_ADDR, 0x24, 4)),
        0x28..=0x2b => Some((R_DATA, 0x28, 4)),
        0x30 => Some((R_DBGCTRL, 0x30, 1)),
        _ => None,
    }
}

/// What a register access asks of the buses, done after the state lock is
/// released.
#[derive(Debug, Default)]
struct Pending {
    spi: Option<u16>,
    i2c: Vec<I2cOp>,
}

#[derive(Debug, Clone, Copy)]
enum I2cOp {
    Start(u32),
    Write(u8),
    Read,
    Stop,
}

impl Sercom {
    fn i2c_address(addr: u32) -> (Address, Direction) {
        let dir = if addr & 1 != 0 { Direction::Read } else { Direction::Write };
        let address = if addr >> 15 & 1 != 0 {
            Address::Ten(((addr >> 1) & 0x3ff) as u16)
        } else {
            Address::Seven(((addr >> 1) & 0x7f) as u8)
        };
        (address, dir)
    }

    /// Run the I²C operations an access queued, updating the flags.
    fn run_i2c(&self, ops: &[I2cOp]) {
        let Some(bus) = self.i2c.as_ref() else {
            // No bus: every address goes unanswered.
            let mut s = self.state.lock();
            for op in ops {
                match op {
                    I2cOp::Start(_) => {
                        s.flag |= MB;
                        s.status |= RXNACK;
                        s.status = s.status & !(3 << 4) | BUSSTATE_OWNER << 4;
                    }
                    I2cOp::Stop => s.status = s.status & !(3 << 4) | BUSSTATE_IDLE << 4,
                    _ => s.flag |= MB,
                }
            }
            return;
        };
        for op in ops {
            match *op {
                I2cOp::Start(addr) => {
                    let (address, dir) = Sercom::i2c_address(addr);
                    let ack = bus.start(address, dir).is_ack();
                    let byte = (ack && dir == Direction::Read).then(|| bus.read(Ack::Ack));
                    let mut s = self.state.lock();
                    s.status = s.status & !(3 << 4) | BUSSTATE_OWNER << 4;
                    s.reading = dir == Direction::Read;
                    if ack {
                        s.status &= !RXNACK;
                    } else {
                        s.status |= RXNACK;
                    }
                    match byte {
                        Some(b) => {
                            s.data = u32::from(b);
                            s.flag |= SB;
                        }
                        None => s.flag |= MB,
                    }
                }
                I2cOp::Write(b) => {
                    let ack = bus.write(b).is_ack();
                    let mut s = self.state.lock();
                    if ack {
                        s.status &= !RXNACK;
                    } else {
                        s.status |= RXNACK;
                    }
                    s.flag |= MB;
                }
                I2cOp::Read => {
                    // The next byte takes nine SCL periods to arrive: `SB`
                    // rises then, not inside the access that asked for it.
                    // A driver that reads `DATA` and then writes `SB` to
                    // clear the flag it just served (ASF4's does) would
                    // otherwise clear the next byte's flag too, and wait for
                    // it forever.
                    let b = bus.read(Ack::Ack);
                    let mut s = self.state.lock();
                    s.data = u32::from(b);
                    s.sb_due = s.tick + s.i2c_byte_ticks();
                }
                I2cOp::Stop => {
                    bus.stop();
                    let mut s = self.state.lock();
                    s.status = s.status & !(3 << 4) | BUSSTATE_IDLE << 4;
                    s.reading = false;
                }
            }
        }
    }

    /// Exchange one SPI character.
    fn run_spi(&self, word: u16) {
        let (rx, keep) = match self.spi.as_ref() {
            Some((bus, cs)) => {
                let wired = *self.ss_wired.lock();
                if !wired {
                    bus.select(Some(*cs));
                }
                let rx = bus.transfer(u32::from(word)) as u16;
                if !wired {
                    bus.select(None);
                }
                (rx, true)
            }
            None => (0xffff, true),
        };
        let mut s = self.state.lock();
        s.flag |= TXC;
        if keep && s.ctrlb & RXEN != 0 {
            let mask = s.chsize_mask();
            if s.rx.len() >= RX_DEPTH {
                // BUFOVF (§35.8.8), and the newest character is lost.
                s.status |= 1 << 2;
                s.flag |= ERROR;
            } else {
                s.rx.push_back(rx & mask);
            }
        }
    }

    /// Drive the DMA requests and RTS where their levels moved.
    fn drive_dma(&self, ctx: &mut Ctx<'_>, force: bool) {
        let (rx, tx, rts) = {
            let s = self.state.lock();
            let f = s.flags();
            let dma_modes = s.enabled() && s.mode() != MODE_I2C_MASTER;
            (dma_modes && f & RXC != 0, dma_modes && f & DRE != 0, s.rts())
        };
        let mut driven = self.driven.lock();
        if force || driven.0 != rx {
            ctx.drive(0, Level::from_bool(rx));
        }
        if force || driven.1 != tx {
            ctx.drive(1, Level::from_bool(tx));
        }
        if force || driven.2 != rts {
            ctx.drive(2, Level::from_bool(rts));
        }
        *driven = (rx, tx, rts);
    }

    /// The USART transmitter took a character into an empty shift register.
    fn start_shift(s: &mut State) {
        s.tx_done = s.tick + s.char_ticks();
    }

    /// Whether a byte is waiting on the link to start a frame.
    fn link_waiting(&self) -> bool {
        self.link.as_ref().is_some_and(|end| end.pending() > 0)
    }

    /// On a link, with the receiver on and idle: start the frame of the next
    /// byte waiting there, at `s.tick`. A start bit that comes while the
    /// shift register holds a character the full buffer had no room for is
    /// an overflow (§34.6.2), and that frame is lost.
    fn start_frame(&self, s: &mut State) {
        let Some(end) = self.link.as_ref() else {
            return;
        };
        if s.rx_frame != NO_CHAR || !s.receiving() || s.held_off() {
            return;
        }
        let Some(byte) = end.read_byte() else {
            return;
        };
        let lost = s.rx_held != NO_CHAR;
        if lost {
            s.status |= BUFOVF;
            s.flag |= ERROR;
        }
        s.rx_frame = u32::from(u16::from(byte) & s.chsize_mask()) | if lost { LOST } else { 0 };
        s.rx_end = s.tick + s.char_ticks();
    }

    /// On a link: the frame on the wire ended at `s.tick`. Its character
    /// moves into the buffer, or waits in the shift register if the buffer
    /// is full; then the next byte waiting starts its frame.
    fn end_frame(&self, s: &mut State) {
        let c = s.rx_frame;
        s.rx_frame = NO_CHAR;
        if c & LOST == 0 && s.receiving() {
            if s.rx.len() < RX_DEPTH {
                s.rx.push_back(c as u16);
            } else {
                s.rx_held = c;
            }
        }
        self.start_frame(s);
    }
}

impl Peripheral for Sercom {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn attached(&self, shared: &Arc<periph::Shared<Self>>) {
        if let Some(end) = &self.link {
            // Told when the far end writes, so the frame its first byte
            // starts is an event the scheduler hears of now rather than at
            // the close of a long round.
            let shared = Arc::downgrade(shared);
            end.on_arrival(Arc::new(move || {
                if let Some(shared) = shared.upgrade() {
                    shared.event_soon();
                }
            }));
        }
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // INTFLAG, STATUS, ADDR and DATA (§33.5.8, §34.5.8-§36.5.8).
        periph::exempt_ranges(offset, &[(0x18, 0x1c), (0x24, 0x2c)])
    }

    fn read(&self, ctx: &mut Ctx<'_>, offset: u32, mask: u32, debug: bool) -> u32 {
        let mut ops = Vec::new();
        let value = {
            let mut s = self.state.lock();
            let mode = s.mode();
            read_regs(offset, mask, layout(mode), |id| match id {
                R_CTRLA => s.ctrla,
                R_CTRLB => s.ctrlb,
                R_CTRLC => s.ctrlc,
                R_BAUD => s.baud,
                R_RXPL => s.rxpl,
                R_INTENCLR | R_INTENSET => s.inten,
                R_INTFLAG => s.flags(),
                R_STATUS => s.status,
                R_LENGTH => s.length,
                R_ADDR => s.addr,
                R_DATA => match mode {
                    MODE_I2C_MASTER => {
                        let d = s.data;
                        if !debug && s.reading {
                            s.flag &= !SB;
                            // Smart mode: the acknowledge action, and the next
                            // byte if it was an acknowledge.
                            if s.ctrlb & SMEN != 0 && s.ctrlb & ACKACT == 0 {
                                ops.push(I2cOp::Read);
                            }
                        }
                        d
                    }
                    _ => {
                        let front = s.rx.front().copied().unwrap_or(0);
                        if !debug {
                            s.rx.pop_front();
                            s.unhold();
                        }
                        u32::from(front)
                    }
                },
                R_DBGCTRL => s.dbgctrl,
                _ => 0,
            })
        };
        if !ops.is_empty() {
            self.run_i2c(&ops);
        }
        if !debug {
            self.drive_dma(ctx, false);
        }
        value
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut pending = Pending::default();
        {
            let mut s = self.state.lock();
            let mode = s.mode();
            write_regs(offset, value, mask, layout(mode), |id, v, m| match id {
                R_CTRLA => {
                    if v & m & SWRST != 0 {
                        let tick = s.tick;
                        *s = State::fresh(tick);
                        return;
                    }
                    let was = s.enabled();
                    // Everything but ENABLE is enable-protected.
                    let writable = if was { ENABLE } else { u32::MAX };
                    s.ctrla = merge(s.ctrla, v, m & writable) & !SWRST;
                    if s.enabled() && !was {
                        s.rx_next = s.tick + s.char_ticks();
                    }
                }
                R_CTRLB => {
                    if mode == MODE_I2C_MASTER {
                        // CMD (17:16) is a strobe; ACKACT and SMEN are kept.
                        s.ctrlb = merge(s.ctrlb, v, m) & !(3 << 16);
                        let cmd = v >> 16 & 3;
                        if m & (3 << 16) != 0 && cmd != 0 {
                            s.flag &= !(MB | SB);
                            match cmd {
                                1 => {
                                    let addr = s.addr;
                                    pending.i2c.push(I2cOp::Start(addr));
                                }
                                2 => pending.i2c.push(I2cOp::Read),
                                _ => pending.i2c.push(I2cOp::Stop),
                            }
                        }
                    } else {
                        s.ctrlb = merge(s.ctrlb, v, m);
                        if s.usart() && s.ctrlb & RXEN != 0 {
                            s.rx_next = s.rx_next.max(s.tick + 1);
                        }
                    }
                }
                R_CTRLC => s.ctrlc = merge(s.ctrlc, v, m),
                R_BAUD => s.baud = merge(s.baud, v, m),
                R_RXPL => s.rxpl = v & 0xff,
                R_INTENCLR => s.inten &= !v,
                R_INTENSET => s.inten |= v & 0xbf,
                R_INTFLAG => {
                    // DRE and RXC are not cleared by a write; the rest are.
                    let clearable = if mode == MODE_I2C_MASTER { 0x83 } else { 0xba };
                    s.flag &= !(v & clearable);
                }
                R_STATUS => {
                    if mode == MODE_I2C_MASTER {
                        // BUSSTATE may be forced to IDLE; the error bits clear
                        // on a written one.
                        if m & (3 << 4) != 0 && v >> 4 & 3 == BUSSTATE_IDLE {
                            s.status = s.status & !(3 << 4) | BUSSTATE_IDLE << 4;
                        }
                        s.status &= !(v & 0x0743);
                    } else {
                        s.status &= !(v & 0x0837);
                    }
                }
                R_LENGTH => s.length = merge(s.length, v, m),
                R_ADDR => {
                    s.addr = merge(s.addr, v, m);
                    if mode == MODE_I2C_MASTER && m & 0xff != 0 && s.enabled() {
                        s.flag &= !(MB | SB | ERROR);
                        let addr = s.addr;
                        pending.i2c.push(I2cOp::Start(addr));
                    }
                }
                R_DATA => {
                    if !s.enabled() {
                        return;
                    }
                    match mode {
                        MODE_I2C_MASTER => {
                            s.flag &= !(MB | SB);
                            pending.i2c.push(I2cOp::Write(v as u8));
                        }
                        MODE_SPI_MASTER => {
                            let mask = s.chsize_mask();
                            pending.spi = Some(v as u16 & mask);
                        }
                        // A character written while the transmitter is full
                        // is lost, as on the part.
                        m if m <= MODE_USART_INT
                            && s.ctrlb & TXEN != 0
                            && s.tx.len() < TX_DEPTH =>
                        {
                            let mask = s.chsize_mask();
                            s.tx.push_back(v as u16 & mask);
                            s.flag &= !TXC;
                            if s.tx.len() == 1 {
                                Sercom::start_shift(&mut s);
                            }
                        }
                        _ => {}
                    }
                }
                R_DBGCTRL => s.dbgctrl = v & 1,
                _ => {}
            });
        }
        if let Some(word) = pending.spi {
            self.run_spi(word);
        }
        if !pending.i2c.is_empty() {
            self.run_i2c(&pending.i2c);
        }
        self.drive_dma(ctx, false);
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &["irq0", "irq1", "irq2", "irq3"]
    }

    fn irq(&self) -> u32 {
        let s = self.state.lock();
        let p = s.flags() & s.inten;
        (p & 7) | u32::from(p & 0xf8 != 0) << 3
    }

    fn outputs(&self) -> &[&'static str] {
        &["dma-rx", "dma-tx", "rts"]
    }

    fn input(&self, port: &str) -> Option<u32> {
        (port == "ss").then_some(0)
    }

    fn set_input(&self, _ctx: &mut Ctx<'_>, _line: u32, level: Level) {
        *self.ss_wired.lock() = true;
        let low = level.is_low();
        let changed = {
            let mut s = self.state.lock();
            let changed = s.ss_low != low;
            s.ss_low = low;
            changed
        };
        if changed && let Some((bus, cs)) = self.spi.as_ref() {
            bus.select(low.then_some(*cs));
        }
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        self.drive_dma(ctx, true);
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        let (tick, ss) = (s.tick, s.ss_low);
        *s = State::fresh(tick);
        s.ss_low = ss;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.state.lock().clone();
        for v in [
            s.ctrla, s.ctrlb, s.ctrlc, s.baud, s.rxpl, s.inten, s.flag, s.status, s.length, s.addr,
            s.dbgctrl, s.data,
        ] {
            w.write_u32(v)?;
        }
        let words = |q: &VecDeque<u16>| q.iter().flat_map(|c| c.to_le_bytes()).collect::<Vec<u8>>();
        w.write_bytes(&words(&s.tx))?;
        w.write_u64(s.tx_done)?;
        w.write_bytes(&words(&s.rx))?;
        w.write_u64(s.rx_next)?;
        w.write_bool(s.reading)?;
        w.write_bool(s.ss_low)?;
        w.write_u64(s.tick)?;
        w.write_u64(s.sb_due)?;
        // Version 3: a link's frame on the wire, the character waiting in
        // the shift register, and the bytes on the link not yet taken.
        w.write_u32(s.rx_frame)?;
        w.write_u64(s.rx_end)?;
        w.write_u32(s.rx_held)?;
        crate::bus::uart::save_in_flight(self.link.as_deref(), w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh(0);
        s.ctrla = r.read_u32()?;
        s.ctrlb = r.read_u32()?;
        s.ctrlc = r.read_u32()?;
        s.baud = r.read_u32()?;
        s.rxpl = r.read_u32()?;
        s.inten = r.read_u32()?;
        s.flag = r.read_u32()?;
        s.status = r.read_u32()?;
        s.length = r.read_u32()?;
        s.addr = r.read_u32()?;
        s.dbgctrl = r.read_u32()?;
        s.data = r.read_u32()?;
        let words = |b: &[u8], depth: usize| -> VecDeque<u16> {
            b.as_chunks::<2>()
                .0
                .iter()
                .map(|c| u16::from_le_bytes(*c))
                .take(depth)
                .collect()
        };
        s.tx = words(r.read_bytes()?, TX_DEPTH);
        s.tx_done = r.read_u64()?;
        s.rx = words(r.read_bytes()?, RX_DEPTH);
        s.rx_next = r.read_u64()?;
        s.reading = r.read_bool()?;
        s.ss_low = r.read_bool()?;
        s.tick = r.read_u64()?;
        s.sb_due = r.read_u64()?;
        let char_or_none = |c: u32, lost: u32| -> Result<u32> {
            if c == NO_CHAR || c & !lost <= 0x1ff {
                Ok(c)
            } else {
                Err(Error::State(format!(
                    "a samd51.sercom snapshot holds {c:#x} as a received character"
                )))
            }
        };
        s.rx_frame = char_or_none(r.read_u32()?, LOST)?;
        s.rx_end = r.read_u64()?;
        s.rx_held = char_or_none(r.read_u32()?, 0)?;
        crate::bus::uart::load_in_flight(self.link.as_deref(), r)?;
        if let Some((bus, cs)) = self.spi.as_ref()
            && s.ss_low
        {
            bus.restore_select(Some(*cs));
        }
        *self.state.lock() = s;
        Ok(())
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        let s = self.state.lock();
        if s.enabled() && s.mode() == MODE_I2C_MASTER && s.sb_due != NO_BYTE {
            return Some(s.sb_due.max(s.tick + 1));
        }
        if !s.enabled() || !s.usart() {
            return None;
        }
        let tx = (!s.tx.is_empty()).then_some(s.tx_done);
        let rx = if self.link.is_some() {
            s.link_rx_event(self.link_waiting())
        } else {
            (s.ctrlb & RXEN != 0 && self.port.is_some()).then_some(s.rx_next)
        };
        let next = match (tx, rx) {
            (Some(a), Some(b)) => a.min(b),
            (a, b) => a.or(b)?,
        };
        Some(next.max(s.tick + 1))
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        let mut sent: Option<u16> = None;
        let mut sample = false;
        {
            let mut s = self.state.lock();
            if to <= s.tick {
                return;
            }
            if s.sb_due != NO_BYTE {
                if s.sb_due > to {
                    s.tick = to;
                    return;
                }
                s.tick = s.sb_due.max(s.tick);
                s.sb_due = NO_BYTE;
                if s.enabled() && s.mode() == MODE_I2C_MASTER {
                    s.flag |= SB;
                }
                return;
            }
            // A byte the link has been holding while the receiver was idle
            // starts its frame where the receiver stands.
            self.start_frame(&mut s);
            let next = if s.enabled() && s.usart() {
                let tx = (!s.tx.is_empty()).then_some(s.tx_done);
                let rx = if self.link.is_some() {
                    (s.rx_frame != NO_CHAR).then_some(s.rx_end)
                } else {
                    (s.ctrlb & RXEN != 0 && self.port.is_some()).then_some(s.rx_next)
                };
                match (tx, rx) {
                    (Some(a), Some(b)) => Some(a.min(b)),
                    (a, b) => a.or(b),
                }
            } else {
                None
            };
            match next {
                Some(at) if at <= to => {
                    s.tick = at.max(s.tick);
                    if !s.tx.is_empty() && s.tx_done <= s.tick {
                        sent = s.tx.pop_front();
                        if s.tx.is_empty() {
                            s.flag |= TXC;
                        } else {
                            Sercom::start_shift(&mut s);
                        }
                    }
                    if self.link.is_some() {
                        if s.rx_frame != NO_CHAR && s.rx_end <= s.tick {
                            self.end_frame(&mut s);
                        }
                    } else if s.ctrlb & RXEN != 0 && s.rx_next <= s.tick {
                        sample = s.rx.len() < RX_DEPTH;
                        s.rx_next = s.tick + s.char_ticks();
                    }
                }
                _ => s.tick = to,
            }
        }
        if let Some(c) = sent {
            // A link that is full drops the character, as a port does: the
            // line does not wait for the far end.
            if let Some(end) = self.link.as_ref() {
                end.write_byte(c as u8);
            } else if let Some(port) = self.port.as_ref() {
                port.write_byte(c as u8);
            }
        }
        if sample && let Some(byte) = self.port.as_ref().and_then(|p| p.read_byte()) {
            self.state.lock().rx.push_back(u16::from(byte));
        }
        self.drive_dma(ctx, false);
    }
}

/// The `samd51.sercom` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x SERCOM: a USART on a character port or a link, an SPI master or an I2C master, as CTRLA.MODE says",
    properties: &[
        PropertySpec {
            name: "port",
            kind: ValueKind::Str,
            required: false,
            summary: "the character port the USART talks to",
        },
        PropertySpec {
            name: "link",
            kind: ValueKind::Str,
            required: false,
            summary: "a serial link to another device on the board, by name, instead of a character port",
        },
        PropertySpec {
            name: "side",
            kind: ValueKind::Str,
            required: false,
            summary: "which end of the `link` this is: \"a\" (the default) or \"b\"",
        },
        PropertySpec {
            name: "spi",
            kind: ValueKind::Str,
            required: false,
            summary: "the SPI bus the SPI master drives",
        },
        PropertySpec {
            name: "cs",
            kind: ValueKind::Uint,
            required: false,
            summary: "the chip select on that bus (default 0)",
        },
        PropertySpec {
            name: "i2c",
            kind: ValueKind::Str,
            required: false,
            summary: "the I2C bus the I2C master drives",
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

pub(super) fn build(props: &Props) -> Result<Block<Sercom>> {
    periph::build(props, |r, props| {
        let port_name = r.optional_str("port")?;
        let link_name = r.optional_str("link")?;
        let side = r.optional_str("side")?;
        let (port, link) = match (port_name, link_name) {
            (Some(_), Some(_)) => {
                return Err(Error::Property(
                    "`port` and `link` are two different lines: a SERCOM USART on a link to \
                     another device has no character port"
                        .to_string(),
                ));
            }
            (_, Some(name)) => {
                let side = match side {
                    None => Side::A,
                    Some(side) => Side::parse(side).ok_or_else(|| {
                        Error::Property(format!("`side` is \"a\" or \"b\", not {side:?}"))
                    })?,
                };
                (None, Some(links::attach(props, name)?.end(side)))
            }
            (Some(name), None) => (
                Some(ports::attach(props, name)? as Arc<dyn CharDevice>),
                None,
            ),
            (None, None) => {
                if side.is_some() {
                    return Err(Error::Property(
                        "`side` is only read with `link`".to_string(),
                    ));
                }
                (None, None)
            }
        };
        let cs = r.or_range("cs", 0u64, 0..=(spi::MAX_CHIP_SELECTS as u64 - 1))? as u8;
        let spi = match r.optional_str("spi")? {
            Some(name) => Some((spi::buses::attach(props, name)?, ChipSelect(cs))),
            None => None,
        };
        let i2c = match r.optional_str("i2c")? {
            Some(name) => Some(i2c::buses::attach(props, name)?),
            None => None,
        };
        Ok(Sercom {
            port,
            link,
            spi,
            i2c,
            ss_wired: Mutex::with_rank(LockRank::DEVICE, false),
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0)),
            driven: Mutex::with_rank(LockRank::DEVICE, (false, false, false)),
        })
    })
}

/// Snapshot upgrades for `samd51.sercom`, which
/// `crate::machine::default_migrations` collects.
///
/// # v2 -> v3: a link's receiver and bytes in flight
///
/// v3 appends the frame a `link` is receiving (`u32`, `u32::MAX` for none),
/// the tick it ends (`u64`), the character waiting in the shift register
/// (`u32`, `u32::MAX` for none) and the bytes in flight toward this end of
/// the link (a byte string). A v2 build had no `link`, so the step appends
/// none of each.
///
/// # Errors
///
/// [`Error::State`] if a step is already registered for this class.
pub fn migrations(migrations: &mut crate::core::state::Migrations) -> Result<()> {
    migrations.register(CLASS_NAME, 2, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        out.write_u32(NO_CHAR)?;
        out.write_u64(0)?;
        out.write_u32(NO_CHAR)?;
        out.write_bytes(&[])
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &["irq0", "irq1", "irq2", "irq3"])
        .prop(PropSchema::new("port", ValueKind::Str))
        .prop(PropSchema::new("link", ValueKind::Str))
        .prop(PropSchema::new("side", ValueKind::Str).values(&["a", "b"]))
        .prop(PropSchema::new("spi", ValueKind::Str))
        .prop(PropSchema::new("cs", ValueKind::Uint))
        .prop(PropSchema::new("i2c", ValueKind::Str))
        .port("dma-rx", PortDir::Out)
        .port("dma-tx", PortDir::Out)
        .port("rts", PortDir::Out)
        .port("ss", PortDir::In)
);

#[cfg(test)]
mod tests;
