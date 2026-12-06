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
//! On the character port named by `port`. A character is a start bit,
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
use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::bus::i2c::{self, Ack, Address, Direction, I2cBus};
use crate::bus::spi::{self, ChipSelect, SpiBus};
use crate::core::device::{DeviceClass, PropertySpec, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, merge, read_regs, write_regs};
use crate::host::chardev::{CharDevice, ports};
use crate::machine::validate::{PortDir, PropSchema};

const CLASS_NAME: &str = "samd51.sercom";
const STATE_VERSION: u32 = 2;

/// "No byte in flight" in [`State::sb_due`].
const NO_BYTE: u64 = u64::MAX;

const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;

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
    spi: Option<(Arc<SpiBus>, ChipSelect)>,
    i2c: Option<Arc<I2cBus>>,
    /// Whether a board wired `ss`; configuration, fixed at construction.
    ss_wired: Mutex<bool>,
    state: Mutex<State>,
    /// The DMA request levels last driven: derived, re-driven by `announce`.
    driven: Mutex<(bool, bool)>,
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

    fn drive_dma(&self, ctx: &mut Ctx<'_>, force: bool) {
        let (rx, tx) = {
            let s = self.state.lock();
            let f = s.flags();
            let dma_modes = s.enabled() && s.mode() != MODE_I2C_MASTER;
            (dma_modes && f & RXC != 0, dma_modes && f & DRE != 0)
        };
        let mut driven = self.driven.lock();
        if force || driven.0 != rx {
            ctx.drive(0, Level::from_bool(rx));
        }
        if force || driven.1 != tx {
            ctx.drive(1, Level::from_bool(tx));
        }
        *driven = (rx, tx);
    }

    /// The USART transmitter took a character into an empty shift register.
    fn start_shift(s: &mut State) {
        s.tx_done = s.tick + s.char_ticks();
    }
}

impl Peripheral for Sercom {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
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
        &["dma-rx", "dma-tx"]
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
        w.write_u64(s.sb_due)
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
        let rx = (s.ctrlb & RXEN != 0 && self.port.is_some()).then_some(s.rx_next);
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
            let next = if s.enabled() && s.usart() {
                let tx = (!s.tx.is_empty()).then_some(s.tx_done);
                let rx = (s.ctrlb & RXEN != 0 && self.port.is_some()).then_some(s.rx_next);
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
                    if s.ctrlb & RXEN != 0 && s.rx_next <= s.tick {
                        sample = s.rx.len() < RX_DEPTH;
                        s.rx_next = s.tick + s.char_ticks();
                    }
                }
                _ => s.tick = to,
            }
        }
        if let (Some(c), Some(port)) = (sent, self.port.as_ref()) {
            port.write_byte(c as u8);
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
    summary: "SAM D5x SERCOM: a USART on a character port, an SPI master or an I2C master, as CTRLA.MODE says",
    properties: &[
        PropertySpec {
            name: "port",
            kind: ValueKind::Str,
            required: false,
            summary: "the character port the USART talks to",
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
        let port = match r.optional_str("port")? {
            Some(name) => Some(ports::attach(props, name)? as Arc<dyn CharDevice>),
            None => None,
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
            spi,
            i2c,
            ss_wired: Mutex::with_rank(LockRank::DEVICE, false),
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0)),
            driven: Mutex::with_rank(LockRank::DEVICE, (false, false)),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &["irq0", "irq1", "irq2", "irq3"])
        .prop(PropSchema::new("port", ValueKind::Str))
        .prop(PropSchema::new("spi", ValueKind::Str))
        .prop(PropSchema::new("cs", ValueKind::Uint))
        .prop(PropSchema::new("i2c", ValueKind::Str))
        .port("dma-rx", PortDir::Out)
        .port("dma-tx", PortDir::Out)
        .port("ss", PortDir::In)
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::hosts::HostObjects;
    use crate::host::chardev::CharPort;

    fn usart() -> (Block<Sercom>, Arc<CharPort>) {
        let hosts = Arc::new(HostObjects::new());
        let props = Props::new().with("port", "u").with_hosts(Arc::clone(&hosts));
        let block = build(&props).unwrap();
        let port: Arc<CharPort> = ports::open(&hosts, "u").unwrap();
        (block, port)
    }

    /// USART on its internal clock, 8N1, TX and RX, BAUD for 16 ticks a bit
    /// (`65536 - 65536/16·16`): arithmetic, BAUD = 0 is f/16.
    fn usart_up(b: &Block<Sercom>) {
        b.poke(0x00, MODE_USART_INT << 2 | 1 << 30);
        b.poke(0x04, TXEN | RXEN);
        b.poke_n(0x0c, 2, 0);
        b.poke(0x00, MODE_USART_INT << 2 | 1 << 30 | ENABLE);
    }

    #[test]
    fn a_usart_character_leaves_after_its_character_time() {
        let (b, port) = usart();
        usart_up(&b);
        let char_ticks = 10 * 16;
        assert_eq!(b.peek_n(0x18, 1) & DRE, DRE);
        b.poke_n(0x28, 1, u32::from(b'h'));
        b.poke_n(0x28, 1, u32::from(b'i'));
        assert_eq!(b.peek_n(0x18, 1) & DRE, 0, "shift register and DATA full");
        periph::run_for(&b, char_ticks - 1);
        assert_eq!(port.drain(), b"");
        periph::run_for(&b, 1);
        assert_eq!(port.drain(), b"h");
        assert_eq!(b.peek_n(0x18, 1) & (DRE | TXC), DRE);
        periph::run_for(&b, char_ticks);
        assert_eq!(port.drain(), b"i");
        assert_eq!(b.peek_n(0x18, 1) & TXC, TXC);
        b.poke_n(0x18, 1, TXC);
        assert_eq!(b.peek_n(0x18, 1) & TXC, 0);
    }

    #[test]
    fn a_usart_receives_a_character_a_character_time_and_a_debug_read_leaves_it() {
        let (b, port) = usart();
        usart_up(&b);
        b.poke_n(0x16, 1, RXC);
        port.feed(b"abc");
        periph::run_for(&b, 160);
        assert_eq!(b.irq(), 1 << 2);
        periph::run_for(&b, 160);
        periph::run_for(&b, 160);
        assert_eq!(b.debug_peek_n(0x28, 1), u32::from(b'a'));
        assert_eq!(b.peek_n(0x28, 1), u32::from(b'a'));
        assert_eq!(b.peek_n(0x28, 1), u32::from(b'b'));
        assert_eq!(b.irq(), 0, "c waited in the port while the buffer was full");
        periph::run_for(&b, 160);
        assert_eq!(b.peek_n(0x28, 1), u32::from(b'c'));
    }

    #[test]
    fn baud_sets_the_character_time() {
        let mut s = State::fresh(0);
        s.ctrla = MODE_USART_INT << 2;
        // 48 MHz, 115200 baud: BAUD = 65536 × (1 − 16 × 115200 / 48e6) = 63019.
        s.baud = 63019;
        // 10 bits at 115200 baud is 4166.7 ticks of 48 MHz; the register's
        // rounding makes it 4166.
        assert_eq!(s.char_ticks(), 4166);
        // Fractional, 16 samples: BAUD 26 + 1/8 → 48e6 / (16 × 26.125).
        s.ctrla |= 1 << 13;
        s.baud = 26 | 1 << 13;
        assert_eq!(s.char_ticks(), 10 * 16 * 209 / 8);
    }

    #[derive(Debug, Default)]
    struct Echo {
        last: Mutex<u8>,
        selects: Mutex<u32>,
    }

    impl crate::bus::spi::SpiSlave for Echo {
        fn format(&self) -> crate::bus::spi::Format {
            crate::bus::spi::Format::DEFAULT
        }

        fn select(&self, selected: bool) {
            if selected {
                *self.selects.lock() += 1;
            }
        }

        fn transfer(&self, word: u32) -> u32 {
            let mut last = self.last.lock();
            let out = u32::from(*last);
            *last = word as u8;
            out
        }
    }

    #[test]
    fn the_spi_master_exchanges_a_byte_per_write() {
        let hosts = Arc::new(HostObjects::new());
        let bus = spi::buses::open(&hosts, "s").unwrap();
        let echo = Arc::new(Echo::default());
        bus.attach(ChipSelect(1), Arc::clone(&echo) as Arc<dyn crate::bus::spi::SpiSlave>)
            .unwrap();
        let props = Props::new()
            .with("spi", "s")
            .with("cs", 1u64)
            .with_hosts(Arc::clone(&hosts));
        let b = build(&props).unwrap();
        b.poke(0x00, MODE_SPI_MASTER << 2);
        b.poke(0x04, RXEN);
        b.poke(0x00, MODE_SPI_MASTER << 2 | ENABLE);
        b.poke_n(0x28, 1, 0x5a);
        assert_eq!(b.peek_n(0x18, 1) & (DRE | TXC | RXC), DRE | TXC | RXC);
        assert_eq!(b.peek_n(0x28, 1), 0);
        b.poke_n(0x28, 1, 0xa5);
        assert_eq!(b.peek_n(0x28, 1), 0x5a, "the echo of the first byte");
        assert_eq!(*echo.selects.lock(), 2, "one selection a character with ss unwired");
        // Wired ss: the bus follows it.
        b.shared().run(|p, ctx| p.set_input(ctx, 0, Level::Low));
        b.poke_n(0x28, 1, 1);
        b.poke_n(0x28, 1, 2);
        assert_eq!(*echo.selects.lock(), 3);
    }

    /// A four-byte register file: the first byte written is the pointer.
    #[derive(Debug, Default)]
    struct Regs {
        /// The pointer, the bytes, and whether the next write is a pointer.
        inner: Mutex<(u8, [u8; 4], bool)>,
    }

    impl crate::bus::i2c::I2cSlave for Regs {
        fn address(&self, address: Address, _dir: Direction) -> Ack {
            self.inner.lock().2 = true;
            if address == Address::Seven(0x60) { Ack::Ack } else { Ack::Nack }
        }

        fn write(&self, byte: u8) -> Ack {
            let mut r = self.inner.lock();
            if r.2 {
                r.0 = byte;
                r.2 = false;
            } else {
                let at = usize::from(r.0 & 3);
                r.1[at] = byte;
                r.0 = r.0.wrapping_add(1);
            }
            Ack::Ack
        }

        fn stop(&self) {}

        fn read(&self) -> u8 {
            let mut r = self.inner.lock();
            let b = r.1[usize::from(r.0 & 3)];
            r.0 = r.0.wrapping_add(1);
            b
        }
    }

    #[test]
    fn the_i2c_master_writes_and_reads_a_register_file() {
        let hosts = Arc::new(HostObjects::new());
        let bus = i2c::buses::open(&hosts, "i").unwrap();
        bus.attach(Arc::new(Regs::default()) as Arc<dyn crate::bus::i2c::I2cSlave>)
            .unwrap();
        let props = Props::new().with("i2c", "i").with_hosts(Arc::clone(&hosts));
        let b = build(&props).unwrap();
        b.poke(0x00, MODE_I2C_MASTER << 2);
        b.poke(0x04, SMEN);
        b.poke(0x00, MODE_I2C_MASTER << 2 | ENABLE);
        b.poke_n(0x1a, 2, BUSSTATE_IDLE << 4);
        // Write 0x11, 0x22 at register 1.
        b.poke(0x24, 0x60 << 1);
        assert_eq!(b.peek_n(0x18, 1), MB);
        assert_eq!(b.peek_n(0x1a, 2) & RXNACK, 0);
        assert_eq!(b.peek_n(0x1a, 2) >> 4 & 3, BUSSTATE_OWNER);
        for byte in [1u32, 0x11, 0x22] {
            b.poke_n(0x28, 1, byte);
            assert_eq!(b.peek_n(0x18, 1), MB);
        }
        b.poke(0x04, SMEN | 3 << 16);
        assert_eq!(b.peek_n(0x1a, 2) >> 4 & 3, BUSSTATE_IDLE);
        // Set the pointer back to 1 and read two bytes in smart mode.
        b.poke(0x24, 0x60 << 1);
        b.poke_n(0x28, 1, 1);
        b.poke(0x24, 0x60 << 1 | 1);
        assert_eq!(b.peek_n(0x18, 1), SB);
        assert_eq!(b.peek_n(0x28, 1), 0x11);
        // Smart mode clocks the next byte in: SB comes nine SCL periods
        // later (BAUD 0: 10 cycles each), so a driver that writes SB to clear
        // the flag it served does not clear the next byte's.
        b.poke_n(0x18, 1, SB);
        assert_eq!(b.peek_n(0x18, 1), 0, "not yet");
        periph::run_for(&b, 89);
        assert_eq!(b.peek_n(0x18, 1), 0, "one cycle short");
        periph::run_for(&b, 1);
        assert_eq!(b.peek_n(0x18, 1), SB, "smart mode read the next byte");
        b.poke(0x04, SMEN | ACKACT | 3 << 16);
        assert_eq!(b.peek_n(0x28, 1), 0x22);
        // Nobody at 0x10.
        b.poke(0x24, 0x10 << 1);
        assert_eq!(b.peek_n(0x18, 1), MB);
        assert_eq!(b.peek_n(0x1a, 2) & RXNACK, RXNACK);
    }

    #[test]
    fn interrupt_lines_follow_the_flag_bits() {
        let (b, _port) = usart();
        usart_up(&b);
        b.poke_n(0x16, 1, DRE | 1 << 7);
        assert_eq!(b.irq(), 1, "DRE on irq0");
        b.poke_n(0x14, 1, DRE);
        assert_eq!(b.irq(), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (a, port) = usart();
        usart_up(&a);
        port.feed(b"z");
        a.poke_n(0x28, 1, u32::from(b'q'));
        periph::run_for(&a, 100);
        let (b, _) = usart();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek_n(0x18, 1), a.peek_n(0x18, 1));
    }
}
