//! The ST31 ISO 7816-3 UART ("IART"), `st31.iart`.
//!
//! Registers at `0x4000_2500` and the 260-byte RAM buffer at `0x4100_C000`
//! (`docs/platforms/st31h320.md`, "IART"):
//!
//! | Offset | Register | Reset |
//! | --- | --- | --- |
//! | `0x00` | `IART_IO` | `0xFFFF`: `[2]` CLK pad, `[0]` IO0 |
//! | `0x04` | `IART_CWT` | 0 |
//! | `0x08` | `IART_CTRL` | 0 |
//! | `0x0C` | `IART_IRQ_EN` | 0 |
//! | `0x10` | `IART_STAT` | `0x42` (`NO_TX`, `TX_RDY`) |
//! | `0x14` | `IART_BAUD` | 8 |
//! | `0x18` | `IART_TX` | 0 |
//! | `0x1C` | `IART_RX` | 0 |
//! | `0x20` | `IART_EGT` | 0 |
//! | `0x24` | `IART_RX_SIZE` | `0x1FF` |
//! | `0x28` | `IART_RX_INDEX` | 0 |
//! | `0x2C` | `IART_TX_SIZE` | 0 |
//! | `0x30` | `IART_TX_INDEX` | 0 |
//! | `0x34` | `IART_IO_PAD_CTRL` | 1 |
//!
//! # The line
//!
//! The IO0 pin is a byte-level [`bus::uart`](crate::bus::uart) link (`link`,
//! `side`), the same one rsemu's STM32 USART takes in Smartcard mode, so a
//! board puts the reader's USART on the other end. A frame is a byte: the
//! link carries no bits, so parity errors, T=0 error signalling and
//! repetition, inverse convention on the wire, and bit-banging through
//! `IART_IO` are not modelled; the error flags never set.
//!
//! Nothing leaves the chip unless `SEC_IO.IO_EN_OUT` is set
//! (the notes' system/IO chapter): the `io-en` input carries it from
//! [`st31.sec`](super::sec). A byte sent while it is low is lost.
//!
//! # Time
//!
//! The block is lazily advanced on the **CLK pin** (`clock`), one tick per
//! external clock cycle, because the IART is clocked from it. One ETU is
//! `BAUD` clocks (values below 8 forced to 8), **halved by `CTRL[5]`**. That
//! bit is "driver-owned" in the notes; firmware sets it with `BAUD = 8`
//! after a PPS that asks for 4 clocks per ETU, and a logic capture of a
//! working board shows 4 clocks per bit, so that is what it does here. A
//! character is the start bit, eight data bits, the parity bit unless
//! `CTRL[6]`, and one or two stop bits (`CTRL[4]`): 12 ETU in the default
//! framing, as measured.
//!
//! **Transmit.** A byte moves from the RAM buffer (or, in single-byte mode,
//! the holding register) into the shifter when the shifter is free and the
//! extra guard time allows — `EGT` ETU after the end of the last received
//! character, or of the last character either way with `EGT[7]` — and reaches
//! the link when its last stop bit has gone. `TX_RDY` sets when the last byte
//! of a buffer transmission (`TX_INDEX` reaching `TX_SIZE`) has moved to the
//! shifter and is cleared by writing `IART_TX`; writing `TX_SIZE` or
//! `TX_INDEX` does not move it, which firmware relies on. `NO_TX` sets when
//! the shifter is empty with nothing left to send.
//!
//! **Receive.** Bytes are taken from the link while `RUN` is set, one at a
//! time, each arriving one character time after the receiver last looked or
//! the previous character ended, whichever is later: the link has no
//! timestamps, so the earliest instant this side can know of a byte is when
//! it looks. In RAM-buffer mode the byte is stored at `RX_INDEX`, which
//! advances (`RX_FULL` is `RX_INDEX ≥ RX_SIZE`); in single-byte mode it goes
//! to `IART_RX` and sets `RX_FULL`, or `OVR_ERR` if that was still set. The
//! receiver looks whenever the block is brought up to date — on every guest
//! access, which is what a polling driver does continuously, and whenever the
//! scheduler catches it up.
//!
//! `CWT_ERR` sets `CWT` ETU (plus half an ETU, as measured) after the end of
//! the last received character while `CWT` is non-zero.
//!
//! **Interrupts** are raised "on the rising edge of the flag": a flag that
//! rises while its `IRQ_EN` bit is set latches `irq` high, and the handler's
//! read of `IART_STAT` acknowledges it (rsemu's NVIC inputs are levels, so
//! the edge is held until then). A flag already up when its enable is set
//! raises nothing, except `TX_RDY`, which raises at once (as the notes say).
//!
//! **Wake-up.** Every start bit the receiver sees pulses `wake`, which a board
//! wires to the core's `rxev` (and to `st31.stby`), so a `WFE` — standby —
//! ends when a character starts arriving, as on silicon.
//!
//! Nothing is transmitted while `RUN` is clear: IO0 is then not the IART's.
//! A transmission (buffered or single-byte) stops the CWT counter, and a
//! received start bit reloads it.

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use core::fmt;

use crate::bus::uart::{LinkEnd, Side};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::LazyHandle;
use crate::core::space::{
    AccessConstraints, MemAttrs, MemOps, MemResult, RamStore, Region, RegionRef,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, Resolve, WireId, WireSource};
use crate::host::chardev::CharDevice;
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

use super::common::{self, Common, Lazy};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st31.iart";
const STATE_VERSION: u32 = 1;
/// The decoded register window.
pub const REGISTER_BYTES: u64 = 0x38;
/// The RAM buffer.
pub const RAM_BYTES: u64 = 260;

/// `IART_CTRL` bits.
pub mod ctrl {
    /// The IART owns IO0.
    pub const RUN: u32 = 1 << 0;
    /// RAM-buffer mode.
    pub const RAM_BUFFER: u32 = 1 << 2;
    /// One stop bit (else two).
    pub const STOP_BIT: u32 = 1 << 4;
    /// Halves the ETU (inferred; "driver-owned" in the notes).
    pub const HALF_ETU: u32 = 1 << 5;
    /// No parity bit.
    pub const NO_PARITY: u32 = 1 << 6;
    /// The bits that only change while `RUN` is clear.
    pub const LOCKED: u32 = (1 << 8) | HALF_ETU | RAM_BUFFER;
    /// Every implemented bit.
    pub const MASK: u32 = 0x1ff;
}

/// `IART_STAT` bits.
pub mod stat {
    /// A byte is available / `RX_INDEX ≥ RX_SIZE`.
    pub const RX_FULL: u32 = 1 << 0;
    /// The transmit side can take more.
    pub const TX_RDY: u32 = 1 << 1;
    /// Overrun.
    pub const OVR_ERR: u32 = 1 << 4;
    /// Nothing is being transmitted.
    pub const NO_TX: u32 = 1 << 6;
    /// Character waiting time elapsed.
    pub const CWT_ERR: u32 = 1 << 7;
    /// The bits software clears by writing 0.
    pub const SW: u32 = (1 << 7) | (1 << 5) | (1 << 4) | (1 << 3) | (1 << 2);
}

#[derive(Debug, Clone)]
struct State {
    ctrl: u32,
    irq_en: u32,
    /// The software-cleared flags and, in single-byte mode, `RX_FULL`.
    flags: u32,
    tx_rdy: bool,
    cwt: u32,
    baud: u32,
    tx_hold: Option<u8>,
    rx_reg: u8,
    egt: u32,
    rx_size: u32,
    rx_index: u32,
    tx_size: u32,
    tx_index: u32,
    io: u32,
    pad: u32,
    /// A buffer transmission is in progress.
    tx_active: bool,
    /// The byte in the shifter and the tick its frame ends.
    shifter: Option<(u8, u64)>,
    /// The byte arriving and the tick its frame ends.
    rx_frame: Option<(u8, u64)>,
    last_rx_end: Option<u64>,
    last_tx_end: Option<u64>,
    /// When the receiver last looked at the line.
    looked: u64,
    cwt_at: Option<u64>,
    /// The enabled flags as last seen, to find their rising edges.
    seen: u32,
    /// An interrupt raised by a rising edge and not yet acknowledged.
    irq_latch: bool,
    /// A start bit was seen since `wake` was last pulsed.
    wake: bool,
    tick: u64,
}

impl Default for State {
    fn default() -> State {
        State {
            ctrl: 0,
            irq_en: 0,
            flags: 0,
            tx_rdy: true,
            cwt: 0,
            baud: 8,
            tx_hold: None,
            rx_reg: 0,
            egt: 0,
            rx_size: 0x1ff,
            rx_index: 0,
            tx_size: 0,
            tx_index: 0,
            io: 1,
            pad: 1,
            tx_active: false,
            shifter: None,
            rx_frame: None,
            last_rx_end: None,
            last_tx_end: None,
            looked: 0,
            cwt_at: None,
            seen: 0,
            irq_latch: false,
            wake: false,
            tick: 0,
        }
    }
}

impl State {
    fn running(&self) -> bool {
        self.ctrl & ctrl::RUN != 0
    }

    fn buffered(&self) -> bool {
        self.ctrl & ctrl::RAM_BUFFER != 0
    }

    /// Clock cycles per ETU.
    fn etu(&self) -> u64 {
        let base = u64::from(self.baud.max(8));
        if self.ctrl & ctrl::HALF_ETU != 0 {
            base / 2
        } else {
            base
        }
    }

    /// Clock cycles per character.
    fn char_ticks(&self) -> u64 {
        let mut etus = 1 + 8 + 2;
        if self.ctrl & ctrl::NO_PARITY == 0 {
            etus += 1;
        }
        if self.ctrl & ctrl::STOP_BIT != 0 {
            etus -= 1;
        }
        etus * self.etu()
    }

    /// The earliest tick a new character may start transmitting.
    fn tx_earliest(&self) -> u64 {
        let gap = u64::from(self.egt & 0x7f) * self.etu();
        let mut at = self.last_rx_end.map_or(0, |t| t + gap);
        if self.egt & 0x80 != 0 {
            at = at.max(self.last_tx_end.map_or(0, |t| t + gap));
        }
        at
    }

    fn stat(&self) -> u32 {
        let mut v = self.flags & (stat::SW | stat::RX_FULL);
        if self.buffered() {
            v &= !stat::RX_FULL;
            if self.rx_index >= self.rx_size {
                v |= stat::RX_FULL;
            }
        }
        if self.tx_rdy {
            v |= stat::TX_RDY;
        }
        if self.shifter.is_none() && !self.tx_active && self.tx_hold.is_none() {
            v |= stat::NO_TX;
        }
        v
    }

    fn next_event(&self) -> Option<u64> {
        let mut at: Option<u64> = None;
        let mut take = |t: u64| at = Some(at.map_or(t, |a: u64| a.min(t)));
        if let Some((_, end)) = self.shifter {
            take(end);
        } else if self.tx_active || self.tx_hold.is_some() {
            take(self.tx_earliest().max(self.tick + 1));
        }
        if let Some((_, end)) = self.rx_frame {
            take(end);
        }
        if let Some(t) = self.cwt_at {
            take(t);
        }
        at.map(|t| t.max(self.tick + 1))
    }
}

struct Regs {
    common: Arc<Common>,
    state: Mutex<State>,
    ram: Arc<RamStore>,
    lazy: Lazy,
    link: Option<Arc<LinkEnd>>,
    io_en: AtomicBool,
    /// Whether anything drives `io-en`; an undriven input reads high.
    io_en_wired: AtomicBool,
    irq: Mutex<Option<WireSource>>,
    wake: Mutex<Option<WireSource>>,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs").finish_non_exhaustive()
    }
}

impl Regs {
    fn can_drive(&self) -> bool {
        !self.io_en_wired.load(Ordering::Relaxed) || self.io_en.load(Ordering::Relaxed)
    }

    /// Load the next byte into the free shifter, at `at`.
    fn load_shifter(&self, st: &mut State, at: u64) {
        if !st.running() {
            return;
        }
        let start = at.max(st.tx_earliest());
        if st.buffered() {
            if st.tx_active && st.tx_index < st.tx_size {
                let mut b = [0u8];
                let idx = u64::from(st.tx_index);
                if idx < RAM_BYTES {
                    let _ = self.ram.read_at(idx, &mut b);
                }
                st.shifter = Some((b[0], start + st.char_ticks()));
                st.tx_index += 1;
                if st.tx_index >= st.tx_size {
                    st.tx_active = false;
                    st.tx_rdy = true;
                }
            } else if st.tx_active {
                st.tx_active = false;
                st.tx_rdy = true;
            }
        } else if let Some(b) = st.tx_hold.take() {
            st.shifter = Some((b, start + st.char_ticks()));
            st.tx_rdy = true;
        }
    }

    /// Advance to `target`, moving bytes as their frames end. Returns
    /// whether the irq level may have changed.
    fn step(&self, st: &mut State, target: u64) {
        loop {
            // The earliest internal event not after `target`.
            let tx_due = match st.shifter {
                Some((_, end)) if end <= target => Some(end),
                None if st.running()
                    && (st.tx_active || st.tx_hold.is_some())
                    && st.tx_earliest() <= target =>
                {
                    Some(st.tx_earliest().max(st.tick))
                }
                _ => None,
            };
            let rx_due = st
                .rx_frame
                .filter(|&(_, end)| end <= target)
                .map(|(_, end)| end);
            let cwt_due = st.cwt_at.filter(|&t| t <= target);
            let next = [tx_due, rx_due, cwt_due].into_iter().flatten().min();
            let Some(t) = next else { break };
            st.tick = st.tick.max(t);
            if tx_due == Some(t) {
                if let Some((b, end)) = st.shifter.take() {
                    if self.can_drive()
                        && let Some(link) = &self.link
                    {
                        link.write(&[b]);
                    }
                    st.last_tx_end = Some(end);
                }
                self.load_shifter(st, t);
                continue;
            }
            if rx_due == Some(t) {
                if let Some((b, end)) = st.rx_frame.take() {
                    self.deliver(st, b);
                    st.last_rx_end = Some(end);
                    st.cwt_at =
                        (st.cwt != 0).then(|| end + u64::from(st.cwt) * st.etu() + st.etu() / 2);
                }
                self.look(st, t);
                continue;
            }
            if cwt_due == Some(t) {
                st.flags |= stat::CWT_ERR;
                st.cwt_at = Some(t + u64::from(st.cwt.max(1)) * st.etu());
            }
        }
        st.tick = st.tick.max(target);
        self.look(st, st.tick);
    }

    /// Look at the line: start receiving a byte if one is waiting.
    fn look(&self, st: &mut State, now: u64) {
        if st.rx_frame.is_some() || !st.running() {
            st.looked = now;
            return;
        }
        if let Some(link) = &self.link {
            let mut b = [0u8];
            if link.read(&mut b) == 1 {
                let start = st.looked.max(st.last_rx_end.unwrap_or(0));
                st.rx_frame = Some((b[0], start + st.char_ticks()));
                // A start bit reloads the CWT counter; it counts again from
                // the end of this character.
                st.cwt_at = None;
                st.wake = true;
            }
        }
        st.looked = now;
    }

    fn deliver(&self, st: &mut State, b: u8) {
        if st.buffered() {
            let idx = u64::from(st.rx_index);
            if idx < RAM_BYTES {
                let _ = self.ram.write_at(idx, &[b]);
                st.rx_index = (st.rx_index + 1) & 0x1ff;
            } else {
                st.flags |= stat::OVR_ERR;
            }
        } else {
            if st.flags & stat::RX_FULL != 0 {
                st.flags |= stat::OVR_ERR;
            }
            st.rx_reg = b;
            st.flags |= stat::RX_FULL;
        }
    }

    fn publish(&self, st: &State) {
        self.lazy.publish(st.tick, st.next_event());
    }

    /// `IRQ_EN` "enables an IRQ on the rising edge of the flag": a flag that
    /// rises while enabled latches the interrupt, and the handler's read of
    /// `IART_STAT` acknowledges it (rsemu's NVIC inputs are levels, so the
    /// edge is held until then). A flag already up when its enable is set
    /// raises nothing — except `TX_RDY`, which the notes say raises at once.
    fn drive_irq(&self) {
        let level = {
            let mut st = self.state.lock();
            let now = st.stat() & st.irq_en;
            if now & !st.seen != 0 {
                st.irq_latch = true;
            }
            st.seen = now;
            (st.irq_latch, core::mem::take(&mut st.wake))
        };
        let (level, wake) = level;
        if wake {
            let src = self.wake.lock().clone();
            if let Some(src) = src {
                src.pulse(Level::High);
            }
        }
        let src = self.irq.lock().clone();
        if let Some(src) = src {
            src.set(Level::from_bool(level));
        }
    }

    fn advance_to(&self, target: u64) {
        {
            let mut st = self.state.lock();
            let to = target.max(st.tick);
            self.step(&mut st, to);
            self.publish(&st);
        }
        self.drive_irq();
    }

    fn read_reg(&self, offset: u64, debug: bool) -> Option<u32> {
        let mut st = self.state.lock();
        Some(match offset {
            0x00 => 0xfffe | (st.io & 1),
            0x04 => st.cwt,
            0x08 => st.ctrl,
            0x0c => st.irq_en,
            0x10 => {
                if !debug {
                    st.irq_latch = false;
                }
                st.stat()
            }
            0x14 => st.baud,
            0x18 => 0,
            0x1c => {
                let v = u32::from(st.rx_reg);
                if !debug && !st.buffered() {
                    st.flags &= !stat::RX_FULL;
                }
                v
            }
            0x20 => st.egt,
            0x24 => st.rx_size,
            0x28 => st.rx_index,
            0x2c => st.tx_size,
            0x30 => st.tx_index,
            0x34 => st.pad,
            _ => return None,
        })
    }

    fn write_reg(&self, offset: u64, value: u32) -> bool {
        let mut st = self.state.lock();
        let now = st.tick;
        match offset {
            0x00 => st.io = value & 1,
            0x04 => {
                st.cwt = value & 0xff;
                if st.cwt == 0 {
                    st.cwt_at = None;
                }
            }
            0x08 => {
                let was_running = st.running();
                let keep = if was_running {
                    st.ctrl & ctrl::LOCKED
                } else {
                    0
                };
                let new = if was_running {
                    (value & !ctrl::LOCKED) | keep
                } else {
                    value
                };
                st.ctrl = new & ctrl::MASK;
                if !st.running() {
                    // "clearing RUN clears IART_IRQ_EN", and the CWT counter.
                    st.irq_en = 0;
                    st.cwt_at = None;
                } else if !was_running {
                    st.looked = now;
                    self.look(&mut st, now);
                }
            }
            0x0c => {
                if st.running() {
                    let newly = value & 0xff & !st.irq_en;
                    st.irq_en = value & 0xff;
                    // Flags already up are not edges; TX_RDY is the
                    // documented exception ("setting the TX_RDY interrupt
                    // enable while the TX register is empty immediately
                    // raises an interrupt").
                    let up = st.stat() & st.irq_en;
                    st.seen = up & !(newly & stat::TX_RDY);
                }
            }
            0x10 => {
                // Write 0 to clear a software flag, 1 to leave it.
                st.flags &= value | !stat::SW;
            }
            0x14 => st.baud = value & 0x7ff,
            0x18 => {
                if !st.running() {
                    // The IART only drives IO0 while it owns it.
                } else if st.buffered() {
                    st.tx_active = true;
                    st.tx_rdy = false;
                    st.cwt_at = None;
                } else if st.tx_hold.is_none() {
                    st.tx_hold = Some(value as u8);
                    st.tx_rdy = false;
                    st.cwt_at = None;
                }
                if st.shifter.is_none() && st.tx_earliest() <= now {
                    self.load_shifter(&mut st, now);
                }
            }
            0x1c => {}
            0x20 => st.egt = value & 0xff,
            0x24 => st.rx_size = value & 0x1ff,
            0x28 => {
                // Only 0 has an effect (observed).
                if value & 0x1ff == 0 {
                    st.rx_index = 0;
                }
            }
            0x2c => st.tx_size = value & 0x1ff,
            0x30 => st.tx_index = value & 0x1ff,
            0x34 => st.pad = value & 0x7,
            _ => return false,
        }
        self.publish(&st);
        true
    }
}

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !self.common.admit(dst.len(), offset, None, attrs)? {
            dst.fill(0);
            return Ok(());
        }
        if let Some(at) = self.lazy.sync(attrs) {
            self.advance_to(at);
        } else if !attrs.debug {
            let t = self.lazy.tick();
            self.advance_to(t);
        }
        let res = match self.read_reg(offset, attrs.debug) {
            Some(v) => {
                common::put(dst, v);
                Ok(())
            }
            None => self.common.refuse(Some(dst), attrs),
        };
        self.lazy.settle();
        res
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !self.common.admit(src.len(), offset, None, attrs)? {
            return Ok(());
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        if let Some(at) = self.lazy.sync(attrs) {
            self.advance_to(at);
        }
        let res = if self.write_reg(offset, common::word(src)) {
            self.drive_irq();
            Ok(())
        } else {
            self.common.refuse(None, attrs)
        };
        self.lazy.settle();
        res
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// The ST31 ISO 7816 UART.
#[derive(Debug)]
pub struct Iart {
    regs: Arc<Regs>,
    region: RegionRef,
    ram_region: RegionRef,
}

impl Iart {
    /// Validate `props` and build the UART.
    ///
    /// # Errors
    ///
    /// A bad `side`, or an unknown property.
    pub fn new(props: &Props) -> Result<Iart> {
        let mut r = props.reader();
        let link_name: Option<String> = r.optional("link")?;
        let side = match r.or_str("side", "b")? {
            "a" => Side::A,
            "b" => Side::B,
            other => {
                return Err(Error::Property(alloc::format!(
                    "`side` is `a` or `b`, not `{other}`"
                )));
            }
        };
        r.touch("clock");
        r.finish()?;
        let link = match link_name {
            Some(name) => Some(crate::bus::uart::links::attach(props, &name)?.end(side)),
            None => None,
        };
        Iart::build(link)
    }

    /// Build one on `link` (or on no line at all).
    ///
    /// # Errors
    ///
    /// If the RAM buffer cannot be allocated.
    pub fn build(link: Option<Arc<LinkEnd>>) -> Result<Iart> {
        let ram = Arc::new(RamStore::try_new(RAM_BYTES)?);
        let regs = Arc::new(Regs {
            common: Arc::new(Common::new()),
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            ram: Arc::clone(&ram),
            lazy: Lazy::new(),
            link,
            io_en: AtomicBool::new(false),
            io_en_wired: AtomicBool::new(false),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            wake: Mutex::with_rank(LockRank::WIRE, None),
        });
        let region = Arc::new(Region::io(
            "iart",
            REGISTER_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        let ram_region = Arc::new(Region::ram("iart.ram", ram));
        Ok(Iart {
            regs,
            region,
            ram_region,
        })
    }

    /// Advance to `tick` of the CLK domain.
    pub fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    fn warm_reset(regs: &Regs) {
        {
            let mut st = regs.state.lock();
            let tick = st.tick;
            *st = State {
                tick,
                looked: tick,
                ..State::default()
            };
            regs.publish(&st);
        }
        regs.drive_irq();
    }
}

impl Device for Iart {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        Iart::warm_reset(&self.regs);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let st = self.regs.state.lock().clone();
        for v in [
            st.ctrl,
            st.irq_en,
            st.flags,
            st.cwt,
            st.baud,
            st.egt,
            st.rx_size,
            st.rx_index,
            st.tx_size,
            st.tx_index,
            st.io,
            st.pad,
        ] {
            w.write_u32(v)?;
        }
        w.write_bool(st.tx_rdy)?;
        w.write_u8(st.rx_reg)?;
        let opt_byte = |w: &mut ChunkWriter<'_>, v: Option<(u8, u64)>| -> Result<()> {
            w.write_bool(v.is_some())?;
            let (b, t) = v.unwrap_or((0, 0));
            w.write_u8(b)?;
            w.write_u64(t)
        };
        opt_byte(w, st.tx_hold.map(|b| (b, 0)))?;
        w.write_bool(st.tx_active)?;
        opt_byte(w, st.shifter)?;
        opt_byte(w, st.rx_frame)?;
        for t in [st.last_rx_end, st.last_tx_end, st.cwt_at] {
            w.write_u64(t.unwrap_or(u64::MAX))?;
        }
        w.write_u64(st.looked)?;
        w.write_u64(st.tick)?;
        let mut ram = [0u8; RAM_BYTES as usize];
        let _ = self.regs.ram.read_at(0, &mut ram);
        w.write_bytes(&ram)?;
        crate::bus::uart::save_in_flight(self.regs.link.as_deref(), w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut st = State {
            ctrl: r.read_u32()?,
            irq_en: r.read_u32()?,
            flags: r.read_u32()?,
            cwt: r.read_u32()?,
            baud: r.read_u32()?,
            egt: r.read_u32()?,
            rx_size: r.read_u32()?,
            rx_index: r.read_u32()?,
            tx_size: r.read_u32()?,
            tx_index: r.read_u32()?,
            io: r.read_u32()?,
            pad: r.read_u32()?,
            tx_rdy: r.read_bool()?,
            rx_reg: r.read_u8()?,
            ..State::default()
        };
        let mut opt_byte = || -> Result<Option<(u8, u64)>> {
            let some = r.read_bool()?;
            let b = r.read_u8()?;
            let t = r.read_u64()?;
            Ok(some.then_some((b, t)))
        };
        st.tx_hold = opt_byte()?.map(|(b, _)| b);
        st.tx_active = r.read_bool()?;
        st.shifter = {
            let some = r.read_bool()?;
            let b = r.read_u8()?;
            let t = r.read_u64()?;
            some.then_some((b, t))
        };
        st.rx_frame = {
            let some = r.read_bool()?;
            let b = r.read_u8()?;
            let t = r.read_u64()?;
            some.then_some((b, t))
        };
        let opt = |v: u64| (v != u64::MAX).then_some(v);
        st.last_rx_end = opt(r.read_u64()?);
        st.last_tx_end = opt(r.read_u64()?);
        st.cwt_at = opt(r.read_u64()?);
        st.looked = r.read_u64()?;
        st.tick = r.read_u64()?;
        let ram = r.read_bytes()?;
        if ram.len() as u64 != RAM_BYTES {
            return Err(Error::State(
                "snapshot has an IART RAM of the wrong size".into(),
            ));
        }
        let _ = self.regs.ram.write_at(0, ram);
        crate::bus::uart::load_in_flight(self.regs.link.as_deref(), r)?;
        let mut live = self.regs.state.lock();
        *live = st;
        self.regs.publish(&live);
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.region)),
            "ram" => Some(Arc::clone(&self.ram_region)),
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port == "irq" {
            *self.regs.irq.lock() = Some(source);
            return Ok(());
        }
        if port == "wake" {
            *self.regs.wake.lock() = Some(source);
            return Ok(());
        }
        common::ok_or_unknown(self.regs.common.connect(port, &source), port, CLASS_NAME)
    }

    fn announce(&self, port: &str) {
        if port == "irq" {
            self.regs.drive_irq();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if port == "io-en" {
            self.regs
                .io_en_wired
                .store(!sources.is_empty(), Ordering::Relaxed);
            let weak = Arc::downgrade(&self.regs);
            return Some(self.regs.common.input(
                sources,
                Resolve::Or,
                Arc::new(move |high| {
                    if let Some(regs) = weak.upgrade() {
                        regs.io_en.store(high, Ordering::Relaxed);
                    }
                }),
            ));
        }
        let weak = Arc::downgrade(&self.regs);
        Common::sink(
            &self.regs.common,
            port,
            sources,
            Some(Arc::new(move |high| {
                if high && let Some(regs) = weak.upgrade() {
                    regs.lazy.sync_marked();
                    Iart::warm_reset(&regs);
                }
            })),
        )
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.regs.lazy.tick()
    }

    fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.regs.lazy.next()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        self.regs.lazy.attach(handle);
    }
}

impl Instance for Iart {}

/// The `st31.iart` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ST31 ISO 7816-3 UART with its 260-byte RAM buffer, on a byte-level UART link",
    properties: &[
        PropertySpec {
            name: "link",
            kind: ValueKind::Str,
            required: false,
            summary: "the bus::uart link IO0 is on (no line without one)",
        },
        PropertySpec {
            name: "side",
            kind: ValueKind::Str,
            required: false,
            summary: "which end of the link: `a` or `b` (default)",
        },
    ],
    construct: |props| Ok(Box::new(Iart::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Iart::new(props)?)))
}

/// What the validator should know about `st31.iart`.
#[must_use]
pub fn schema() -> ClassSchema {
    common::ports(
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("link", ValueKind::Str))
            .prop(PropSchema::new("side", ValueKind::Str).values(&["a", "b"]))
            .prop(PropSchema::new("clock", ValueKind::Link))
            .region("")
            .region("regs")
            .region("ram")
            .port("irq", PortDir::Out)
            .port("wake", PortDir::Out)
            .port("io-en", PortDir::In),
        true,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::uart::UartLink;

    fn peek(i: &Iart, off: u64) -> u32 {
        let mut b = [0u8; 4];
        i.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn poke(i: &Iart, off: u64, v: u32) {
        i.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn setup() -> (Iart, Arc<LinkEnd>) {
        let link = Arc::new(UartLink::new());
        let iart = Iart::build(Some(link.end(Side::B))).unwrap();
        (iart, link.end(Side::A))
    }

    /// An ATR sent the way firmware sends it, one byte at a time.
    #[test]
    fn a_snapshot_round_trips() {
        let (iart, _reader) = setup();
        poke(&iart, 0x14, 0x10);
        poke(&iart, 0x20, 3);
        poke(&iart, 0x2c, 5);
        let (fresh, _other) = setup();
        crate::dev::st31::common::assert_round_trip(&iart, &fresh);
    }

    #[test]
    fn the_atr_goes_out_byte_by_byte_at_12_etu() {
        let (iart, mcu) = setup();
        poke(&iart, 0x08, 0);
        poke(&iart, 0x08, 4);
        poke(&iart, 0x24, 1);
        poke(&iart, 0x28, 0);
        poke(&iart, 0x2c, 0);
        poke(&iart, 0x30, 0);
        poke(&iart, 0x14, 372);
        poke(&iart, 0x08, 5);
        assert_eq!(peek(&iart, 0x10) & 0x42, 0x42);
        for &b in &[0x3bu8, 0x90, 0x98, 0x10, 0x00] {
            while peek(&iart, 0x10) & stat::TX_RDY == 0 {
                let t = iart.regs.lazy.tick();
                iart.advance_to(iart.regs.lazy.next().unwrap_or(t + 1));
            }
            poke(&iart, 0x2c, 1);
            poke(&iart, 0x30, 0);
            iart.regs.ram.write_at(0, &[b]).unwrap();
            poke(&iart, 0x18, 0);
        }
        iart.advance_to(372 * 12 * 5);
        assert_eq!(peek(&iart, 0x10) & stat::NO_TX, stat::NO_TX);
        let mut got = [0u8; 8];
        assert_eq!(mcu.read(&mut got), 5);
        assert_eq!(&got[..5], &[0x3b, 0x90, 0x98, 0x10, 0x00]);
    }

    #[test]
    fn rx_index_advances_live_and_rx_full_follows_rx_size() {
        let (iart, mcu) = setup();
        poke(&iart, 0x08, 4);
        poke(&iart, 0x14, 8);
        poke(&iart, 0x08, 0x25);
        poke(&iart, 0x24, 4);
        poke(&iart, 0x28, 0);
        mcu.write(&[0xff, 0x10, 0x98, 0x77]);
        // Four clocks per ETU, twelve ETU per character.
        let _ = peek(&iart, 0x10);
        iart.advance_to(48);
        assert_eq!(peek(&iart, 0x28), 1);
        iart.advance_to(48 * 4);
        assert_eq!(peek(&iart, 0x28), 4);
        assert_eq!(peek(&iart, 0x10) & stat::RX_FULL, stat::RX_FULL);
        let mut b = [0u8; 4];
        iart.regs.ram.read_at(0, &mut b).unwrap();
        assert_eq!(b, [0xff, 0x10, 0x98, 0x77]);
        poke(&iart, 0x24, 5);
        assert_eq!(peek(&iart, 0x10) & stat::RX_FULL, 0);
    }

    #[test]
    fn writing_tx_size_does_not_clear_tx_rdy() {
        let (iart, _mcu) = setup();
        poke(&iart, 0x08, 5);
        poke(&iart, 0x2c, 0x1ff);
        poke(&iart, 0x30, 0);
        assert_eq!(peek(&iart, 0x10) & stat::TX_RDY, stat::TX_RDY);
    }

    #[test]
    fn nothing_leaves_without_io_en() {
        let (iart, mcu) = setup();
        iart.regs.io_en_wired.store(true, Ordering::Relaxed);
        poke(&iart, 0x08, 5);
        poke(&iart, 0x2c, 1);
        poke(&iart, 0x18, 0);
        iart.advance_to(1000);
        let mut b = [0u8; 1];
        assert_eq!(mcu.read(&mut b), 0);
    }
}
