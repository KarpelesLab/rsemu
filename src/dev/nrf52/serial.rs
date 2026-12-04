//! The nRF52 serial instances: UARTE, UART, SPIM, SPIS and TWIM, behind one
//! register block (`nrf.serial`; nRF52832 PS v1.4 §27–35, nRF52840 PS v1.7
//! §6.23–6.35).
//!
//! An nRF52 instance ID can carry several serial peripherals at once — ID 3 is
//! SPIM0, SPIS0, TWIM0, TWIS0, SPI0 and TWI0 — and `ENABLE` (`0x500`) decides
//! which one answers: "peripherals sharing an ID … must be disabled before
//! another is enabled". They share more than an address: the pin selects at
//! `0x508`, the rate at `0x524` and the EasyDMA pointers at `0x534`–`0x550`
//! are at the same offsets in all of them. So they are one class, with a
//! `kind` property for which of them the instance has:
//!
//! | `kind` | instances | `ENABLE` values modelled |
//! | --- | --- | --- |
//! | `"uart"` | UARTE0, UARTE1 | 8 UARTE, 4 UART |
//! | `"spi-twi"` | IDs 3 and 4 | 7 SPIM, 2 SPIS, 6 TWIM |
//! | `"spi"` | ID 35 (and SPIM3 on the 52840) | 7 SPIM, 2 SPIS |
//!
//! The legacy SPI (1) and TWI (5) masters and the TWI slave (9) are not
//! modelled: with one of them enabled the instance does nothing. Registers at
//! `0x400` and above that nothing below gives a meaning to are storage.
//!
//! # UARTE and UART
//!
//! On the character port named by `port`. One tick of the object's domain is
//! one 16 MHz cycle, and a character takes `bits * 2^32 / BAUDRATE` of them
//! — the PS's `BAUDRATE` is the bit rate as a fraction of 16 MHz in 32-bit
//! fixed point, with 1 start bit, 8 data bits, the parity bit `CONFIG.PARITY`
//! adds and the stop bits `CONFIG.STOP` picks.
//!
//! * `STARTTX` (UARTE): `TXSTARTED`, then `TXD.MAXCNT` bytes from `TXD.PTR`
//!   — read by EasyDMA when the transfer starts — leave one character time
//!   apart, each with `TXDRDY`, and `ENDTX` after the last with `TXD.AMOUNT`
//!   set. `STOPTX` ends it early with `ENDTX` and `TXSTOPPED`.
//! * `STARTRX` (UARTE): `RXSTARTED`; each byte the port delivers is written to
//!   `RXD.PTR + n` with `RXDRDY`, and when `RXD.MAXCNT` have arrived `ENDRX`
//!   with `RXD.AMOUNT`. The `ENDRX_STARTRX` shortcut restarts on the pointer
//!   the firmware has since written — the double buffering every driver uses —
//!   and `STOPRX` ends with `ENDRX` and then `RXTO`. The port is read once a
//!   character time while a receive is under way, and not at all otherwise:
//!   a byte typed while no buffer is armed waits in the port rather than in
//!   the part's four-byte FIFO, so `FLUSHRX` finds nothing to flush and
//!   reports an `ENDRX` of zero bytes.
//! * The legacy UART (`ENABLE` = 4): `TXD` (`0x51c`) sends a byte with
//!   `TXDRDY` a character later; received bytes queue in a six-byte FIFO with
//!   `RXDRDY` each, and a read of `RXD` (`0x518`) takes the oldest — except a
//!   debugger's, which takes nothing.
//!
//! Flow control, parity errors, breaks and framing errors do not happen: the
//! port carries bytes.
//!
//! # SPIM, SPIS and TWIM
//!
//! SPIM and TWIM run a whole transaction inside the task that starts it — the
//! events are set when the write that started it returns, and EasyDMA moves the
//! buffers at once. Their time on the wire is not modelled.
//!
//! * **SPIM** is the master of the SPI bus `spi`, on chip select `cs`, which
//!   it asserts for the length of each `START`: a pin a GPIO drives as chip
//!   select is not visible to the bus, so the select is the transaction.
//!   `max(TXD.MAXCNT, RXD.MAXCNT)` bytes are exchanged, `ORC` filling in past
//!   the transmit buffer; `STARTED`, `ENDTX`, `ENDRX`, `END`. `LIST` = 1 (the
//!   array list) moves each pointer on by its count after the transfer, and
//!   the `END_START` shortcut starts the next.
//! * **SPIS** is a slave on the SPI bus `spis`, at chip select `spis-cs`,
//!   with the PS's semaphore: the CPU owns it out of reset (`SEMSTAT` = 1),
//!   `RELEASE` hands it to the SPIS, and only then does a transaction a master
//!   clocks reach the buffers — otherwise the slave answers `DEF`. A granted
//!   transaction reads `TXD` byte by byte and writes `RXD`, `ORC` past the end
//!   with `STATUS.OVERREAD`, `STATUS.OVERFLOW` for bytes past `RXD.MAXCNT`; at
//!   chip-select release `END` (and `ENDRX` if the buffer filled), the
//!   semaphore is free again, and `END_ACQUIRE` gives it straight to the CPU.
//! * **TWIM** is the master of the I²C bus `i2c`, at the 7-bit `ADDRESS`.
//!   `STARTTX` sends a start (or a repeated start), the address and
//!   `TXD.MAXCNT` bytes; `STARTRX` reads `RXD.MAXCNT`, acknowledging all but
//!   the last; `STOP` sends a stop and generates `STOPPED`. An address or data
//!   byte that is not acknowledged sets `ERRORSRC.ANACK` or `DNACK` and
//!   generates `ERROR`, and the transfer ends there, as on the part, until
//!   firmware issues `STOP`. The six `LASTTX_*`/`LASTRX_*` shortcuts chain the
//!   phases.
//!
//! Sources: the PS sections above; offsets, fields, reset values and the
//! `BAUDRATE` encoding from `nrf52840.svd` (nrfx v4.7.1, BSD-3-Clause, ©
//! Nordic Semiconductor ASA). No emulator source of any licence was consulted.

use alloc::collections::VecDeque;
use alloc::string::String;
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;

use crate::bus::i2c::{self, Ack, Address, Direction, I2cBus};
use crate::bus::spi::{self, ChipSelect, Format, SpiBus, SpiSlave};
use crate::core::device::{DeviceClass, PropertySpec, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::nrf52::periph::{self, Block, COMMON_PROPERTIES, Ctx, Peripheral, Shared};
use crate::host::chardev::{CharDevice, ports};
use crate::machine::validate::PropSchema;

const CLASS_NAME: &str = "nrf.serial";
const STATE_VERSION: u32 = 1;

// `ENABLE` values.
const SPIS: u32 = 2;
const UART: u32 = 4;
const TWIM: u32 = 6;
const SPIM: u32 = 7;
const UARTE: u32 = 8;

// UART(E) tasks and events.
const STARTRX: u32 = 0x000;
const STOPRX: u32 = 0x004;
const STARTTX: u32 = 0x008;
const STOPTX: u32 = 0x00c;
const FLUSHRX: u32 = 0x02c;
const RXDRDY: u32 = 0x108;
const ENDRX: u32 = 0x110;
const TXDRDY: u32 = 0x11c;
const ENDTX: u32 = 0x120;
const ERROR: u32 = 0x124;
const RXTO: u32 = 0x144;
const RXSTARTED: u32 = 0x14c;
const TXSTARTED: u32 = 0x150;
const TXSTOPPED: u32 = 0x158;

// SPIM.
const START: u32 = 0x010;
const STOP: u32 = 0x014;
const STOPPED: u32 = 0x104;
const END: u32 = 0x118;
const STARTED: u32 = 0x14c;

// SPIS.
const ACQUIRE: u32 = 0x024;
const RELEASE: u32 = 0x028;
const SPIS_END: u32 = 0x104;
const ACQUIRED: u32 = 0x128;

// TWIM.
const SUSPEND: u32 = 0x01c;
const RESUME: u32 = 0x020;
const SUSPENDED: u32 = 0x148;
const LASTRX: u32 = 0x15c;
const LASTTX: u32 = 0x160;

// Registers.
const SEMSTAT: u32 = 0x400;
const SPIS_STATUS: u32 = 0x440;
const UART_ERRORSRC: u32 = 0x480;
const TWIM_ERRORSRC: u32 = 0x4c4;
const ENABLE: u32 = 0x500;
const RXD: u32 = 0x518;
const TXD: u32 = 0x51c;
const BAUDRATE: u32 = 0x524;
const RXD_PTR: u32 = 0x534;
const RXD_MAXCNT: u32 = 0x538;
const RXD_AMOUNT: u32 = 0x53c;
const RXD_LIST: u32 = 0x540;
const TXD_PTR: u32 = 0x544;
const TXD_MAXCNT: u32 = 0x548;
const TXD_AMOUNT: u32 = 0x54c;
const TXD_LIST: u32 = 0x550;
const DEF: u32 = 0x55c;
const UART_CONFIG: u32 = 0x56c;
const ADDRESS: u32 = 0x588;
const ORC: u32 = 0x5c0;

/// The legacy UART's receive FIFO.
const RX_FIFO: usize = 6;

/// Which serial peripherals an instance carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Kind {
    /// UARTE and UART.
    Uart,
    /// SPIM, SPIS, TWIM (and the unmodelled SPI, TWI, TWIS).
    SpiTwi,
    /// SPIM and SPIS (and the unmodelled SPI).
    Spi,
}

impl Kind {
    fn allows(self, enable: u32) -> bool {
        match self {
            Kind::Uart => matches!(enable, UART | UARTE),
            Kind::SpiTwi => matches!(enable, SPIM | SPIS | TWIM),
            Kind::Spi => matches!(enable, SPIM | SPIS),
        }
    }
}

/// Registers from `0x400` to `0x5fc`, one word each.
const WORDS: usize = 0x80;

fn reg_reset() -> [u32; WORDS] {
    let mut w = [0u32; WORDS];
    let mut set = |o: u32, v: u32| w[((o - 0x400) / 4) as usize] = v;
    set(SEMSTAT, 1);
    set(BAUDRATE, 0x0400_0000);
    for o in (0x508..0x524).step_by(4) {
        set(o, 0xffff_ffff); // PSEL.*: disconnected
    }
    set(0x560, 2); // IFTIMING.RXDELAY
    set(0x564, 2); // IFTIMING.CSNDUR
    set(0x56c, 0); // CONFIG (UARTE) / PSELDCX's slot is per kind
    w
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    regs: [u32; WORDS],
    // The UART(E) transmitter: what is still to go, and when the next byte
    // finishes.
    tx: VecDeque<u8>,
    tx_sent: u32,
    tx_active: bool,
    tx_due: u64,
    /// The legacy UART's `STARTTX`.
    tx_on: bool,
    // The receiver.
    rx_active: bool,
    rx_ptr: u32,
    rx_max: u32,
    rx_amount: u32,
    rx_due: u64,
    rx_fifo: VecDeque<u8>,
    // SPIS: a granted transaction under way, and its counts.
    spis_granted: bool,
    spis_rx: u32,
    spis_tx: u32,
    tick: u64,
}

impl State {
    fn reset() -> State {
        State {
            regs: reg_reset(),
            tx: VecDeque::new(),
            tx_sent: 0,
            tx_active: false,
            tx_due: 0,
            tx_on: false,
            rx_active: false,
            rx_ptr: 0,
            rx_max: 0,
            rx_amount: 0,
            rx_due: 0,
            rx_fifo: VecDeque::new(),
            spis_granted: false,
            spis_rx: 0,
            spis_tx: 0,
            tick: 0,
        }
    }

    fn get(&self, offset: u32) -> u32 {
        self.regs[((offset - 0x400) / 4) as usize]
    }

    fn set(&mut self, offset: u32, value: u32) {
        self.regs[((offset - 0x400) / 4) as usize] = value;
    }

    fn enable(&self) -> u32 {
        self.get(ENABLE) & 0xf
    }

    /// Ticks of 16 MHz one character takes.
    fn char_ticks(&self) -> u64 {
        let config = self.get(UART_CONFIG);
        let bits = 10 + u64::from((config >> 1) & 7 == 7) + u64::from((config >> 4) & 1);
        let rate = u64::from(self.get(BAUDRATE).max(1));
        (bits << 32).div_ceil(rate)
    }
}

/// An nRF52 serial instance.
#[derive(Debug)]
pub struct Serial {
    kind: Kind,
    port: Option<Arc<dyn CharDevice>>,
    spi: Option<(Arc<SpiBus>, ChipSelect)>,
    i2c: Option<Arc<I2cBus>>,
    spis: Option<Arc<SpisPort>>,
    state: Mutex<State>,
}

/// The SPIS as the bus sees it.
#[derive(Debug)]
struct SpisPort {
    shared: Mutex<Option<Weak<Shared<Serial>>>>,
}

impl SpisPort {
    fn with(&self, f: impl FnOnce(&Serial, &mut Ctx<'_>) -> u32) -> u32 {
        let shared = self.shared.lock().clone().and_then(|w| w.upgrade());
        let Some(shared) = shared else {
            return 0xff;
        };
        let mut out = 0xff;
        shared.run(|p, ctx| out = f(p, ctx));
        out
    }
}

impl SpiSlave for SpisPort {
    fn format(&self) -> Format {
        Format::DEFAULT
    }

    fn select(&self, selected: bool) {
        self.with(|p, ctx| {
            p.spis_select(ctx, selected);
            0
        });
    }

    fn transfer(&self, mosi: u32) -> u32 {
        self.with(|p, ctx| u32::from(p.spis_byte(ctx, mosi as u8)))
    }
}

impl Serial {
    fn mode(&self, s: &State) -> Option<u32> {
        let e = s.enable();
        self.kind.allows(e).then_some(e)
    }

    /// `ENABLE`'s value, if it selects a peripheral this model has.
    #[must_use]
    pub fn active(&self) -> Option<u32> {
        let s = self.state.lock();
        self.mode(&s)
    }

    // ----- UART(E) -----

    fn uart_task(&self, ctx: &mut Ctx<'_>, offset: u32, easydma: bool) {
        match offset {
            STARTTX if easydma => {
                let (ptr, max) = {
                    let s = self.state.lock();
                    (s.get(TXD_PTR), s.get(TXD_MAXCNT) & 0xffff)
                };
                let bytes = ctx.dma_read(ptr, max);
                let mut s = self.state.lock();
                ctx.fire(TXSTARTED);
                s.tx = bytes.into_iter().collect();
                s.tx_sent = 0;
                if s.tx.is_empty() {
                    s.tx_active = false;
                    s.set(TXD_AMOUNT, 0);
                    ctx.fire(ENDTX);
                } else {
                    s.tx_active = true;
                    s.tx_due = s.tick + s.char_ticks();
                }
            }
            STARTTX => self.state.lock().tx_on = true,
            STOPTX => {
                let mut s = self.state.lock();
                s.tx_on = false;
                if easydma {
                    if s.tx_active {
                        s.tx_active = false;
                        s.tx.clear();
                        let sent = s.tx_sent;
                        s.set(TXD_AMOUNT, sent);
                        ctx.fire(ENDTX);
                    }
                    ctx.fire(TXSTOPPED);
                }
            }
            STARTRX => {
                let mut s = self.state.lock();
                if easydma {
                    s.rx_ptr = s.get(RXD_PTR);
                    s.rx_max = s.get(RXD_MAXCNT) & 0xffff;
                    s.rx_amount = 0;
                    ctx.fire(RXSTARTED);
                }
                if !s.rx_active {
                    s.rx_due = s.tick + s.char_ticks();
                }
                s.rx_active = true;
            }
            STOPRX => {
                let mut s = self.state.lock();
                if easydma && s.rx_active {
                    let amount = s.rx_amount;
                    s.set(RXD_AMOUNT, amount);
                    ctx.fire(ENDRX);
                }
                s.rx_active = false;
                ctx.fire(RXTO);
            }
            FLUSHRX if easydma => {
                self.state.lock().set(RXD_AMOUNT, 0);
                ctx.fire(ENDRX);
            }
            _ => {}
        }
    }

    /// The transmitter finishes a byte at `s.tx_due`.
    fn tx_byte(&self, s: &mut State, ctx: &mut Ctx<'_>) {
        let Some(byte) = s.tx.pop_front() else {
            return;
        };
        if let Some(port) = &self.port {
            // The port's lock is a leaf; taking it under this device's is
            // the order every UART model here uses.
            port.write_byte(byte);
        }
        s.tx_sent += 1;
        ctx.fire(TXDRDY);
        if s.tx.is_empty() {
            s.tx_active = false;
            if s.enable() == UARTE {
                let sent = s.tx_sent;
                s.set(TXD_AMOUNT, sent);
                ctx.fire(ENDTX);
            }
        } else {
            s.tx_due += s.char_ticks();
        }
    }

    // ----- SPIM -----

    fn spim_start(&self, ctx: &mut Ctx<'_>) {
        let (tx_ptr, tx_max, rx_ptr, rx_max, orc, tx_list, rx_list) = {
            let s = self.state.lock();
            (
                s.get(TXD_PTR),
                s.get(TXD_MAXCNT) & 0xffff,
                s.get(RXD_PTR),
                s.get(RXD_MAXCNT) & 0xffff,
                s.get(ORC) as u8,
                s.get(TXD_LIST) & 3,
                s.get(RXD_LIST) & 3,
            )
        };
        ctx.fire(STARTED);
        let tx = ctx.dma_read(tx_ptr, tx_max);
        let n = tx_max.max(rx_max) as usize;
        let mut rx = Vec::with_capacity(n);
        if let Some((bus, cs)) = &self.spi {
            bus.select(Some(*cs));
            for i in 0..n {
                let out = tx.get(i).copied().unwrap_or(orc);
                rx.push(bus.transfer(u32::from(out)) as u8);
            }
            bus.select(None);
        } else {
            rx.resize(n, 0xff);
        }
        rx.truncate(rx_max as usize);
        ctx.dma_write(rx_ptr, &rx);
        {
            let mut s = self.state.lock();
            s.set(TXD_AMOUNT, tx.len() as u32);
            s.set(RXD_AMOUNT, rx.len() as u32);
            if tx_list == 1 {
                s.set(TXD_PTR, tx_ptr.wrapping_add(tx_max));
            }
            if rx_list == 1 {
                s.set(RXD_PTR, rx_ptr.wrapping_add(rx_max));
            }
        }
        ctx.fire(ENDTX);
        ctx.fire(ENDRX);
        ctx.fire(END);
    }

    // ----- SPIS -----

    fn spis_task(&self, ctx: &mut Ctx<'_>, offset: u32) {
        let mut s = self.state.lock();
        match offset {
            ACQUIRE => match s.get(SEMSTAT) & 3 {
                0 | 1 => {
                    s.set(SEMSTAT, 1);
                    ctx.fire(ACQUIRED);
                }
                2 if !s.spis_granted => {
                    s.set(SEMSTAT, 1);
                    ctx.fire(ACQUIRED);
                }
                _ => s.set(SEMSTAT, 3),
            },
            RELEASE if s.get(SEMSTAT) & 3 == 1 => s.set(SEMSTAT, 2),
            _ => {}
        }
    }

    fn spis_select(&self, ctx: &mut Ctx<'_>, selected: bool) {
        let mut s = self.state.lock();
        if self.mode(&s) != Some(SPIS) {
            return;
        }
        if selected {
            s.spis_granted = s.get(SEMSTAT) & 3 == 2;
            s.spis_rx = 0;
            s.spis_tx = 0;
            return;
        }
        if !s.spis_granted {
            return;
        }
        s.spis_granted = false;
        let (rx, tx) = (s.spis_rx, s.spis_tx);
        let (rx_max, tx_max) = (s.get(RXD_MAXCNT) & 0xffff, s.get(TXD_MAXCNT) & 0xffff);
        s.set(RXD_AMOUNT, rx.min(rx_max));
        s.set(TXD_AMOUNT, tx.min(tx_max));
        let pending = s.get(SEMSTAT) & 3 == 3;
        if pending {
            s.set(SEMSTAT, 1);
            ctx.fire(ACQUIRED);
        } else {
            s.set(SEMSTAT, 0);
        }
        ctx.fire(SPIS_END);
        if rx >= rx_max {
            ctx.fire(ENDRX);
        }
    }

    fn spis_byte(&self, ctx: &mut Ctx<'_>, mosi: u8) -> u8 {
        let (granted, i, rx_ptr, rx_max, tx_ptr, tx_max, orc, def) = {
            let s = self.state.lock();
            (
                s.spis_granted && self.mode(&s) == Some(SPIS),
                s.spis_rx,
                s.get(RXD_PTR),
                s.get(RXD_MAXCNT) & 0xffff,
                s.get(TXD_PTR),
                s.get(TXD_MAXCNT) & 0xffff,
                s.get(ORC) as u8,
                s.get(DEF) as u8,
            )
        };
        if !granted {
            return def;
        }
        let miso = if i < tx_max {
            ctx.dma_read(tx_ptr + i, 1).first().copied().unwrap_or(orc)
        } else {
            orc
        };
        if i < rx_max {
            ctx.dma_write(rx_ptr + i, &[mosi]);
        }
        let mut s = self.state.lock();
        if i >= tx_max {
            let v = s.get(SPIS_STATUS) | 1;
            s.set(SPIS_STATUS, v);
        }
        if i >= rx_max {
            let v = s.get(SPIS_STATUS) | 2;
            s.set(SPIS_STATUS, v);
        }
        s.spis_rx += 1;
        s.spis_tx += 1;
        miso
    }

    // ----- TWIM -----

    fn twim_error(&self, ctx: &mut Ctx<'_>, bit: u32) {
        let mut s = self.state.lock();
        let v = s.get(TWIM_ERRORSRC) | bit;
        s.set(TWIM_ERRORSRC, v);
        ctx.fire(ERROR);
    }

    fn twim_task(&self, ctx: &mut Ctx<'_>, offset: u32) {
        let (addr, tx_ptr, tx_max, rx_ptr, rx_max) = {
            let s = self.state.lock();
            (
                (s.get(ADDRESS) & 0x7f) as u8,
                s.get(TXD_PTR),
                s.get(TXD_MAXCNT) & 0xffff,
                s.get(RXD_PTR),
                s.get(RXD_MAXCNT) & 0xffff,
            )
        };
        let address = Address::seven(addr).unwrap_or(Address::Seven(0));
        match offset {
            STARTTX => {
                ctx.fire(TXSTARTED);
                let bytes = ctx.dma_read(tx_ptr, tx_max);
                let Some(bus) = &self.i2c else {
                    self.twim_error(ctx, 2);
                    return;
                };
                if bus.start(address, Direction::Write) == Ack::Nack {
                    self.twim_error(ctx, 2);
                    return;
                }
                for (i, byte) in bytes.iter().enumerate() {
                    if bus.write(*byte) == Ack::Nack {
                        self.state.lock().set(TXD_AMOUNT, i as u32 + 1);
                        self.twim_error(ctx, 4);
                        return;
                    }
                }
                self.state.lock().set(TXD_AMOUNT, bytes.len() as u32);
                ctx.fire(LASTTX);
            }
            STARTRX => {
                ctx.fire(RXSTARTED);
                let Some(bus) = &self.i2c else {
                    self.twim_error(ctx, 2);
                    return;
                };
                if bus.start(address, Direction::Read) == Ack::Nack {
                    self.twim_error(ctx, 2);
                    return;
                }
                let bytes: Vec<u8> = (0..rx_max)
                    .map(|i| bus.read(if i + 1 == rx_max { Ack::Nack } else { Ack::Ack }))
                    .collect();
                ctx.dma_write(rx_ptr, &bytes);
                self.state.lock().set(RXD_AMOUNT, bytes.len() as u32);
                ctx.fire(LASTRX);
            }
            STOP => {
                if let Some(bus) = &self.i2c {
                    bus.stop();
                }
                ctx.fire(STOPPED);
            }
            SUSPEND => ctx.fire(SUSPENDED),
            RESUME => {}
            _ => {}
        }
    }
}

impl Peripheral for Serial {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn task(&self, ctx: &mut Ctx<'_>, offset: u32) {
        let mode = self.active();
        match mode {
            Some(UARTE) => self.uart_task(ctx, offset, true),
            Some(UART) => self.uart_task(ctx, offset, false),
            Some(SPIM) => match offset {
                START => self.spim_start(ctx),
                STOP => ctx.fire(STOPPED),
                _ => {}
            },
            Some(SPIS) => self.spis_task(ctx, offset),
            Some(TWIM) => self.twim_task(ctx, offset),
            _ => {}
        }
    }

    fn read(&self, offset: u32, debug: bool) -> u32 {
        if !(0x400..0x600).contains(&offset) {
            return 0;
        }
        let mut s = self.state.lock();
        match offset {
            RXD if self.mode(&s) == Some(UART) => {
                let byte = if debug { s.rx_fifo.front().copied() } else { s.rx_fifo.pop_front() };
                u32::from(byte.unwrap_or(0))
            }
            TXD => 0,
            o => s.get(o),
        }
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32) {
        if !(0x400..0x600).contains(&offset) {
            return;
        }
        let mut s = self.state.lock();
        match offset {
            SEMSTAT | RXD_AMOUNT | TXD_AMOUNT => {}
            UART_ERRORSRC | TWIM_ERRORSRC | SPIS_STATUS => {
                let v = s.get(offset) & !value;
                s.set(offset, v);
            }
            TXD if self.mode(&s) == Some(UART) => {
                if s.tx_on {
                    if s.tx.is_empty() {
                        s.tx_due = s.tick + s.char_ticks();
                    }
                    s.tx.push_back(value as u8);
                    s.tx_active = true;
                }
            }
            ENABLE => {
                let was = self.mode(&s);
                s.set(ENABLE, value & 0xf);
                if self.mode(&s) != was {
                    // A peripheral that is switched off stops.
                    s.tx.clear();
                    s.tx_active = false;
                    s.tx_on = false;
                    s.rx_active = false;
                    s.rx_fifo.clear();
                }
            }
            o => s.set(o, value),
        }
        let _ = ctx;
    }

    fn short(&self, bit: u32) -> Option<(u32, u32)> {
        let mode = self.active();
        match (mode, bit) {
            (Some(UARTE), 5) => Some((ENDRX, STARTRX)),
            (Some(UARTE), 6) => Some((ENDRX, STOPRX)),
            (Some(UART), 3) => Some((0x100, STARTRX)), // CTS_STARTRX
            (Some(UART), 4) => Some((0x104, STOPRX)),  // NCTS_STOPRX
            (Some(SPIM), 17) => Some((END, START)),
            (Some(SPIS), 2) => Some((SPIS_END, ACQUIRE)),
            (Some(TWIM), 7) => Some((LASTTX, STARTRX)),
            (Some(TWIM), 8) => Some((LASTTX, SUSPEND)),
            (Some(TWIM), 9) => Some((LASTTX, STOP)),
            (Some(TWIM), 10) => Some((LASTRX, STARTTX)),
            (Some(TWIM), 11) => Some((LASTRX, SUSPEND)),
            (Some(TWIM), 12) => Some((LASTRX, STOP)),
            _ => None,
        }
    }

    fn attached(&self, shared: &Arc<Shared<Self>>) {
        if let Some(slave) = &self.spis_slave() {
            *slave.shared.lock() = Some(Arc::downgrade(shared));
        }
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        let tick = s.tick;
        *s = State::reset();
        s.tick = tick;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.state.lock().clone();
        for v in s.regs {
            w.write_u32(v)?;
        }
        w.write_bytes(&s.tx.iter().copied().collect::<Vec<u8>>())?;
        w.write_u32(s.tx_sent)?;
        w.write_bool(s.tx_active)?;
        w.write_u64(s.tx_due)?;
        w.write_bool(s.tx_on)?;
        w.write_bool(s.rx_active)?;
        w.write_u32(s.rx_ptr)?;
        w.write_u32(s.rx_max)?;
        w.write_u32(s.rx_amount)?;
        w.write_u64(s.rx_due)?;
        w.write_bytes(&s.rx_fifo.iter().copied().collect::<Vec<u8>>())?;
        w.write_bool(s.spis_granted)?;
        w.write_u32(s.spis_rx)?;
        w.write_u32(s.spis_tx)?;
        w.write_u64(s.tick)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset();
        for v in &mut s.regs {
            *v = r.read_u32()?;
        }
        s.tx = r.read_bytes()?.iter().copied().collect();
        s.tx_sent = r.read_u32()?;
        s.tx_active = r.read_bool()?;
        s.tx_due = r.read_u64()?;
        s.tx_on = r.read_bool()?;
        s.rx_active = r.read_bool()?;
        s.rx_ptr = r.read_u32()?;
        s.rx_max = r.read_u32()?;
        s.rx_amount = r.read_u32()?;
        s.rx_due = r.read_u64()?;
        s.rx_fifo = r.read_bytes()?.iter().copied().take(RX_FIFO).collect();
        s.spis_granted = r.read_bool()?;
        s.spis_rx = r.read_u32()?;
        s.spis_tx = r.read_u32()?;
        s.tick = r.read_u64()?;
        *self.state.lock() = s;
        Ok(())
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        let s = self.state.lock();
        let tx = s.tx_active.then_some(s.tx_due);
        let rx = s.rx_active.then_some(s.rx_due);
        match (tx, rx) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        let mut s = self.state.lock();
        // Not `<=`: the transmitter and the receiver can both be due on one
        // tick, and the second is taken on a pass that does not move.
        if to < s.tick {
            return;
        }
        let tx = s.tx_active.then_some(s.tx_due).filter(|t| *t <= to);
        let rx = s.rx_active.then_some(s.rx_due).filter(|t| *t <= to);
        match (tx, rx) {
            (Some(t), r) if r.is_none_or(|r| t <= r) => {
                s.tick = t;
                self.tx_byte(&mut s, ctx);
            }
            (_, Some(r)) => {
                s.tick = r;
                s.rx_due = r + s.char_ticks();
                let easydma = s.enable() == UARTE;
                if !easydma && s.rx_fifo.len() >= RX_FIFO {
                    return;
                }
                let Some(byte) = self.port.as_ref().and_then(|p| p.read_byte()) else {
                    return;
                };
                if !easydma {
                    s.rx_fifo.push_back(byte);
                    ctx.fire(RXDRDY);
                    return;
                }
                let at = s.rx_ptr + s.rx_amount;
                s.rx_amount += 1;
                let (amount, max) = (s.rx_amount, s.rx_max);
                if amount >= max {
                    s.rx_active = false;
                    s.set(RXD_AMOUNT, amount);
                }
                drop(s);
                // EasyDMA, with this block's lock released.
                ctx.dma_write(at, &[byte]);
                ctx.fire(RXDRDY);
                if amount >= max {
                    ctx.fire(ENDRX);
                }
            }
            _ => s.tick = s.tick.max(to),
        }
    }
}

impl Serial {
    fn spis_slave(&self) -> Option<Arc<SpisPort>> {
        self.spis.clone()
    }
}

/// The `nrf.serial` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "nRF52 serial instance: UARTE/UART on a character port, SPIM/SPIS on an SPI bus, TWIM on an I2C bus, by ENABLE",
    properties: &[
        COMMON_PROPERTIES[0],
        COMMON_PROPERTIES[1],
        PropertySpec {
            name: "kind",
            kind: ValueKind::Str,
            required: true,
            summary: "which peripherals the instance has: \"uart\", \"spi-twi\" or \"spi\"",
        },
        PropertySpec {
            name: "port",
            kind: ValueKind::Str,
            required: false,
            summary: "the character port the UART(E) uses",
        },
        PropertySpec {
            name: "spi",
            kind: ValueKind::Str,
            required: false,
            summary: "the SPI bus the SPIM masters",
        },
        PropertySpec {
            name: "cs",
            kind: ValueKind::Uint,
            required: false,
            summary: "the chip select the SPIM asserts for a transfer (default 0)",
        },
        PropertySpec {
            name: "spis",
            kind: ValueKind::Str,
            required: false,
            summary: "the SPI bus the SPIS is a slave on",
        },
        PropertySpec {
            name: "spis-cs",
            kind: ValueKind::Uint,
            required: false,
            summary: "the SPIS's chip select on that bus (default 0)",
        },
        PropertySpec {
            name: "i2c",
            kind: ValueKind::Str,
            required: false,
            summary: "the I2C bus the TWIM masters",
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Serial>> {
    periph::build(props, |r, props| {
        let kind = match r.require_enum("kind", &["uart", "spi-twi", "spi"])? {
            "uart" => Kind::Uart,
            "spi-twi" => Kind::SpiTwi,
            _ => Kind::Spi,
        };
        let port = match r.optional_str("port")? {
            Some(name) => Some(ports::attach(props, name)? as Arc<dyn CharDevice>),
            None => None,
        };
        let cs = r.or_range("cs", 0u64, 0..=(spi::MAX_CHIP_SELECTS as u64 - 1))? as u8;
        let spi = match r.optional_str("spi")? {
            Some(name) => Some((spi::buses::attach(props, name)?, ChipSelect(cs))),
            None => None,
        };
        let spis_cs = r.or_range("spis-cs", 0u64, 0..=(spi::MAX_CHIP_SELECTS as u64 - 1))? as u8;
        let spis = match r.optional_str("spis")? {
            Some(name) => {
                let port = Arc::new(SpisPort {
                    shared: Mutex::with_rank(LockRank::WIRE, None),
                });
                spi::buses::attach(props, name)?
                    .attach(ChipSelect(spis_cs), Arc::clone(&port) as Arc<dyn SpiSlave>)?;
                Some(port)
            }
            None => None,
        };
        let i2c = match r.optional_str("i2c")? {
            Some(name) => Some(i2c::buses::attach(props, name)?),
            None => None,
        };
        if kind == Kind::Uart && (spi.is_some() || spis.is_some() || i2c.is_some()) {
            return Err(Error::Config {
                at: String::from(CLASS_NAME),
                message: String::from("a \"uart\" instance has no SPI or I2C peripheral"),
            });
        }
        Ok(Serial {
            kind,
            port,
            spi,
            i2c,
            spis,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME)
        .prop(PropSchema::new("kind", ValueKind::Str).required().values(&["uart", "spi-twi", "spi"]))
        .prop(PropSchema::new("port", ValueKind::Str))
        .prop(PropSchema::new("spi", ValueKind::Str))
        .prop(PropSchema::new("cs", ValueKind::Uint))
        .prop(PropSchema::new("spis", ValueKind::Str))
        .prop(PropSchema::new("spis-cs", ValueKind::Uint))
        .prop(PropSchema::new("i2c", ValueKind::Str))
);

#[cfg(test)]
mod tests {
    use alloc::vec;

    use super::*;
    use crate::bus::spi::buses as spi_buses;
    use crate::core::hosts::HostObjects;
    use crate::core::space::{AddressSpace, MemAttrs, RequesterId};
    use crate::dev::nrf52::ecb::tests::ram_space;
    use crate::dev::nrf52::periph::run_for;
    use crate::host::chardev::CharPort;

    const BUF: u32 = 0x2000_0100;

    fn block(
        hosts: &Arc<HostObjects>,
        kind: &str,
        extra: &[(&str, &str)],
    ) -> (Block<Serial>, Arc<AddressSpace>) {
        let mut p = Props::new().with("kind", kind).with_hosts(Arc::clone(hosts));
        for (k, v) in extra {
            p.insert(*k, *v);
        }
        let b = build(&p).unwrap();
        let space = ram_space();
        b.attach_bus(&space, RequesterId(7));
        (b, space)
    }

    fn put(space: &AddressSpace, at: u32, bytes: &[u8]) {
        space.write_bytes(u64::from(at), bytes, MemAttrs::DEFAULT).unwrap();
    }

    fn get(space: &AddressSpace, at: u32, n: usize) -> Vec<u8> {
        let mut v = vec![0u8; n];
        space.read_bytes(u64::from(at), &mut v, MemAttrs::DEFAULT).unwrap();
        v
    }

    fn char_ticks(u: &Block<Serial>) -> u64 {
        u.peripheral().state.lock().char_ticks()
    }

    #[test]
    fn uarte_times_its_bytes_and_restarts_through_the_shortcut() {
        let hosts = Arc::new(HostObjects::new());
        let (u, space) = block(&hosts, "uart", &[("port", "u")]);
        let port: Arc<CharPort> = ports::open(&hosts, "u").unwrap();
        u.poke(ENABLE, UARTE);
        let ticks = char_ticks(&u);
        assert_eq!(ticks, (10u64 << 32).div_ceil(0x0400_0000), "250 kbaud");
        put(&space, BUF, b"hey");
        u.poke(TXD_PTR, BUF);
        u.poke(TXD_MAXCNT, 3);
        u.poke(STARTTX, 1);
        assert_eq!(u.peek(TXSTARTED), 1);
        run_for(&u, 2 * ticks);
        assert_eq!(port.drain(), b"he");
        assert_eq!(u.peek(ENDTX), 0);
        run_for(&u, ticks);
        assert_eq!(port.drain(), b"y");
        assert_eq!(u.peek(ENDTX), 1);
        assert_eq!(u.peek(TXD_AMOUNT), 3);

        // Two-byte buffers with ENDRX_STARTRX: the second buffer is armed
        // before the first fills, as a double-buffering driver does it.
        u.poke(0x200, 1 << 5);
        u.poke(RXD_PTR, BUF);
        u.poke(RXD_MAXCNT, 2);
        u.poke(STARTRX, 1);
        u.poke(RXD_PTR, BUF + 0x10);
        port.feed(b"abcd");
        run_for(&u, 5 * ticks);
        assert_eq!(get(&space, BUF, 2), b"ab");
        assert_eq!(get(&space, BUF + 0x10, 2), b"cd");
        assert_eq!(u.peek(ENDRX), 1);
        u.poke(STOPRX, 1);
        assert_eq!(u.peek(RXTO), 1);
        let (b, _) = block(&hosts, "uart", &[("port", "u")]);
        periph::round_trip(&u, &b);
    }

    #[test]
    fn the_legacy_uart_has_a_fifo_a_debugger_does_not_drain() {
        let hosts = Arc::new(HostObjects::new());
        let (u, _space) = block(&hosts, "uart", &[("port", "u")]);
        let port: Arc<CharPort> = ports::open(&hosts, "u").unwrap();
        u.poke(ENABLE, UART);
        u.poke(STARTRX, 1);
        u.poke(STARTTX, 1);
        port.feed(b"xy");
        let ticks = char_ticks(&u);
        run_for(&u, 2 * ticks);
        assert_eq!(u.peek(RXDRDY), 1);
        assert_eq!(u.debug_peek(RXD), u32::from(b'x'));
        assert_eq!(u.peek(RXD), u32::from(b'x'));
        assert_eq!(u.peek(RXD), u32::from(b'y'));
        u.poke(TXD, u32::from(b'!'));
        run_for(&u, ticks);
        assert_eq!(port.drain(), b"!");
        assert_eq!(u.peek(TXDRDY), 1);
    }

    /// An SPI slave that answers each byte with its complement.
    #[derive(Debug)]
    struct Not(Mutex<Vec<u8>>);

    impl SpiSlave for Not {
        fn format(&self) -> Format {
            Format::DEFAULT
        }
        fn select(&self, _selected: bool) {}
        fn transfer(&self, mosi: u32) -> u32 {
            self.0.lock().push(mosi as u8);
            !mosi & 0xff
        }
    }

    #[test]
    fn spim_exchanges_both_buffers_and_pads_with_orc() {
        let hosts = Arc::new(HostObjects::new());
        let (s, space) = block(&hosts, "spi-twi", &[("spi", "bus")]);
        let slave = Arc::new(Not(Mutex::new(Vec::new())));
        spi_buses::open(&hosts, "bus")
            .unwrap()
            .attach(ChipSelect(0), Arc::clone(&slave) as Arc<dyn SpiSlave>)
            .unwrap();
        s.poke(ENABLE, SPIM);
        put(&space, BUF, &[1, 2]);
        s.poke(TXD_PTR, BUF);
        s.poke(TXD_MAXCNT, 2);
        s.poke(RXD_PTR, BUF + 0x10);
        s.poke(RXD_MAXCNT, 3);
        s.poke(ORC, 0x55);
        s.poke(START, 1);
        assert_eq!(s.peek(END), 1);
        let sent = slave.0.lock().clone();
        assert_eq!(sent, [1, 2, 0x55]);
        assert_eq!(get(&space, BUF + 0x10, 3), [0xfe, 0xfd, 0xaa]);
        assert_eq!((s.peek(TXD_AMOUNT), s.peek(RXD_AMOUNT)), (2, 3));
    }

    #[test]
    fn spis_answers_only_with_the_semaphore() {
        let hosts = Arc::new(HostObjects::new());
        let (s, space) = block(&hosts, "spi", &[("spis", "bus")]);
        let bus = spi_buses::open(&hosts, "bus").unwrap();
        s.poke(ENABLE, SPIS);
        s.poke(DEF, 0x0d);
        s.poke(ORC, 0x0e);
        put(&space, BUF, &[0xa0, 0xa1]);
        s.poke(TXD_PTR, BUF);
        s.poke(TXD_MAXCNT, 2);
        s.poke(RXD_PTR, BUF + 0x10);
        s.poke(RXD_MAXCNT, 4);
        let exchange = |out: &[u8]| -> Vec<u8> {
            bus.select(Some(ChipSelect(0)));
            let v = out.iter().map(|b| bus.transfer(u32::from(*b)) as u8).collect();
            bus.select(None);
            v
        };
        assert_eq!(exchange(&[1, 2]), [0x0d, 0x0d], "the CPU holds the semaphore");
        s.poke(RELEASE, 1);
        assert_eq!(s.peek(SEMSTAT), 2);
        s.poke(0x200, 1 << 2); // END_ACQUIRE
        assert_eq!(exchange(&[1, 2, 3]), [0xa0, 0xa1, 0x0e]);
        assert_eq!(s.peek(SPIS_END), 1);
        assert_eq!(s.peek(ACQUIRED), 1);
        assert_eq!(s.peek(SEMSTAT), 1);
        assert_eq!(s.peek(SPIS_STATUS), 1, "OVERREAD");
        assert_eq!(s.peek(RXD_AMOUNT), 3);
        assert_eq!(get(&space, BUF + 0x10, 3), [1, 2, 3]);
    }

    /// A four-byte register file at I2C address 0x50: the first byte written
    /// is the register pointer.
    #[derive(Debug)]
    struct Regfile(Mutex<(u8, bool, [u8; 4])>);

    impl crate::bus::i2c::I2cSlave for Regfile {
        fn address(&self, address: Address, _dir: Direction) -> Ack {
            if address == Address::Seven(0x50) { Ack::Ack } else { Ack::Nack }
        }
        fn write(&self, byte: u8) -> Ack {
            let mut s = self.0.lock();
            if s.1 {
                let i = (s.0 & 3) as usize;
                s.2[i] = byte;
                s.0 += 1;
            } else {
                s.0 = byte;
                s.1 = true;
            }
            Ack::Ack
        }
        fn read(&self) -> u8 {
            let mut s = self.0.lock();
            let v = s.2[(s.0 & 3) as usize];
            s.0 += 1;
            v
        }
        fn stop(&self) {
            self.0.lock().1 = false;
        }
    }

    #[test]
    fn twim_writes_then_reads_through_the_shortcuts_and_reports_a_nack() {
        let hosts = Arc::new(HostObjects::new());
        let (t, space) = block(&hosts, "spi-twi", &[("i2c", "bus")]);
        let slave = Arc::new(Regfile(Mutex::new((0, false, [9, 8, 7, 6]))));
        i2c::buses::open(&hosts, "bus")
            .unwrap()
            .attach(Arc::clone(&slave) as Arc<dyn crate::bus::i2c::I2cSlave>)
            .unwrap();
        t.poke(ENABLE, TWIM);
        t.poke(ADDRESS, 0x50);
        put(&space, BUF, &[1]);
        t.poke(TXD_PTR, BUF);
        t.poke(TXD_MAXCNT, 1);
        t.poke(RXD_PTR, BUF + 0x10);
        t.poke(RXD_MAXCNT, 2);
        t.poke(0x200, 1 << 7 | 1 << 12); // LASTTX_STARTRX, LASTRX_STOP
        t.poke(STARTTX, 1);
        assert_eq!(t.peek(STOPPED), 1);
        assert_eq!(get(&space, BUF + 0x10, 2), [8, 7]);
        assert_eq!(t.peek(ERROR), 0);
        t.poke(STOPPED, 0);
        t.poke(0x200, 0);
        t.poke(ADDRESS, 0x51);
        t.poke(STARTTX, 1);
        assert_eq!(t.peek(ERROR), 1);
        assert_eq!(t.peek(TWIM_ERRORSRC), 2, "ANACK");
        t.poke(STOP, 1);
        assert_eq!(t.peek(STOPPED), 1);
        // The shortcut bits belong to the enabled peripheral.
        t.poke(ENABLE, SPIM);
        t.poke(0x200, 1 << 7);
        assert_eq!(t.peek(0x200), 0);
    }
}
