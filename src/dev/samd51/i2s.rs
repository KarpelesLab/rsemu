//! The SAM D5x inter-IC sound controller (`samd51.i2s`; DS60001507N §51).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `SWRST`, `ENABLE`, `CKEN0`, `CKEN1`, `TXEN`, `RXEN` |
//! | `0x04`, `0x08` | `CLKCTRL0`, `CLKCTRL1`: `SLOTSIZE`, `NBSLOTS`, `FSWIDTH`, `BITDELAY`, the clock and frame-sync selections, `MCKDIV`, `MCKOUTDIV` |
//! | `0x0c`, `0x10`, `0x14` | `INTENCLR`, `INTENSET`, `INTFLAG`: `RXRDY0/1`, `RXOR0/1`, `TXRDY0/1`, `TXUR0/1` |
//! | `0x18` | `SYNCBUSY`: zero |
//! | `0x20` | `TXCTRL`: `TXDEFAULT`, `TXSAME`, `SLOTADJ`, `DATASIZE`, `WORDADJ`, `EXTEND`, `BITREV`, `SLOTDIS0-7`, `MONO`, `DMA` |
//! | `0x24` | `RXCTRL`: `SERMODE`, `CLKSEL`, `SLOTADJ`, `DATASIZE`, …, `MONO`, `DMA`, `RXLOOP` |
//! | `0x30`, `0x34` | `TXDATA`, `RXDATA` |
//!
//! # A word-level model
//!
//! The serial lines are not toggled bit by bit: the I2S here moves one
//! **slot** at a time, at the time the slot would end. A clock unit's slot
//! lasts `SLOTSIZE` bits of the serial clock, `GCLK_I2S / (MCKDIV + 1)`
//! (§51.6.2.1.4), and a frame `NBSLOTS + 1` slots. The transmit serializer
//! runs on clock unit 0, the receive serializer on the unit `CLKSEL` picks,
//! each while `ENABLE`, its `CKENn` and its `TXEN`/`RXEN` are set.
//!
//! * **Transmit.** At each enabled slot the serializer takes the word in
//!   `TXDATA` — setting `TXRDY` for the next — or, with none written since,
//!   underruns (`TXUR`) and sends zero, or the slot's last word with
//!   `TXSAME`. A disabled slot (`SLOTDISn`) sends nothing. `MONO` repeats
//!   each even slot's word in the odd slot after it; the compact stereo
//!   sizes (`16C`, `8C`) take both channels from one word, the left in the
//!   low half.
//! * **Receive.** At each enabled slot the serializer stores a word in
//!   `RXDATA` and sets `RXRDY`; one arriving while `RXRDY` is still set
//!   overwrites it and sets `RXOR`. `MONO` keeps the even slot's word and
//!   drops the odd one's; compact stereo packs two slots per word. With
//!   `RXLOOP` the word is what the transmitter sent in that slot.
//!
//! Each data word is `DATASIZE` bits (32, 24, 20, 18, 16, 8); `BITREV`
//! reverses its bits, since a receiver taking it MSB first sees exactly that.
//! The slot and word adjustment and the extension bits (`SLOTADJ`,
//! `WORDADJ`, `EXTEND`) only say where a word's bits sit in a slot on the
//! wire, and there is no wire here, so they are storage.
//!
//! The far end is a host link, [`I2sLink`]: with `link = "<name>"` the block
//! opens one under that name ([`LINK`]). Every transmitted slot is appended
//! to its output queue as `(slot, word)`, and each received slot takes the
//! next word from its input queue, zero when it is empty. A link-less block
//! sends into the void and receives zeros.
//!
//! The two indices of each flag (and of the DMA requests `dma-rx0`,
//! `dma-rx1`, `dma-tx0`, `dma-tx1`, triggers 76–79) follow `TXCTRL.DMA` and
//! `RXCTRL.DMA` as Table 51-3 sets them: with one DMA channel every slot
//! uses index 0; with one per data channel the even slots use 0 and the odd
//! ones 1. The interrupt is NVIC 128.
//!
//! # Determinism
//!
//! The words a host queues for the receiver are input the guest sees, so
//! [`LINK`] is a door on the record/replay seam: a recorder registers
//! [`channel`] for the link's name, and a recorded payload — little-endian
//! 32-bit words, [`record`] encodes them — is queued through [`sink`]. The
//! receive queue is part of this block's snapshot, so a snapshot taken with
//! words waiting restores with them waiting. The transmit queue is not: it
//! is output the host drains, as an audio ring is, and nothing the guest
//! sees depends on it.
//!
//! # Not modelled
//!
//! The pins: `MCKn`, `SCKn`, `FSn`, `SDO` and `SDI` are not driven or
//! sampled, so client mode (`SCKSEL`/`FSSEL` from the pins) is timed as host
//! mode would be — from this block's `clock`, `GCLK_I2S_0`, which clock unit
//! 1 also counts — and burst mode's frame sync, `BITDELAY` and the PDM
//! sampling are not seen. `PDM2` receives words as plain receive mode does.
//!
//! Sources: the DS chapter above; offsets from the SAMD51 DFP's
//! `component/i2s.h`, the DMA trigger and generic clock numbers from
//! `instance/i2s.h` (Apache-2.0, © Microchip Technology Inc.). No emulator
//! source of any licence was consulted.

use alloc::collections::VecDeque;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::hosts::{HostKind, HostObjects};
use crate::core::props::{Props, ValueKind};
use crate::core::record::{Channel, FnSink, InputSink};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU32, LockRank, Mutex, Ordering};
use crate::core::wire::Level;
use crate::dev::samd51::periph::{self, Block, Ctx, Ints, Peripheral, merge, read_regs, write_regs};
use crate::machine::validate::{PortDir, PropSchema};

const CLASS_NAME: &str = "samd51.i2s";
const STATE_VERSION: u32 = 2;

/// The host-object kind an [`I2sLink`] is filed under. A door: what a host
/// queues for reception is input the guest sees, and a recorded payload is
/// delivered through [`sink`].
pub const LINK: HostKind = HostKind::door("samd51.i2s", make_sink);

/// Words for the receiver, encoded for [`channel`]: each little-endian.
#[must_use]
pub fn record(words: &[u32]) -> Vec<u8> {
    words.iter().flat_map(|w| w.to_le_bytes()).collect()
}

fn decode(bytes: &[u8]) -> impl Iterator<Item = u32> + '_ {
    bytes.as_chunks::<4>().0.iter().map(|w| u32::from_le_bytes(*w))
}

/// The record/replay channel the link called `name` is fed through:
/// `samd51.i2s:<name>`.
#[must_use]
pub fn channel(name: &str) -> Channel {
    Channel::new(LINK, name)
}

/// The [`InputSink`] that queues a recorded payload's words for the
/// receiver on `link`; a trailing partial word is dropped. No rewind hook:
/// the queue is part of the snapshot a rewind restores.
#[must_use]
pub fn sink(link: &Arc<I2sLink>) -> Arc<dyn InputSink> {
    let link = Arc::clone(link);
    Arc::new(FnSink::new("samd51.i2s", move |payload: &[u8]| {
        link.rx.lock().extend(decode(payload));
    }))
}

fn make_sink(object: &Arc<dyn core::any::Any + Send + Sync>) -> Option<Arc<dyn InputSink>> {
    Some(sink(&Arc::clone(object).downcast::<I2sLink>().ok()?))
}

/// How many transmitted slots a link keeps before dropping the oldest.
pub const TX_QUEUE_LIMIT: usize = 1 << 16;

const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
const CKEN0: u32 = 1 << 2;
const TXEN: u32 = 1 << 4;
const RXEN: u32 = 1 << 5;
const CTRLA_MASK: u32 = 0x3e;

const CLKCTRL_MASK: u32 = 0x3f3f_ffff;
const TXCTRL_MASK: u32 = 0x03ff_f79c;
const RXCTRL_MASK: u32 = 0x07ff_f7a3;
const TXSAME: u32 = 1 << 4;
const CLKSEL: u32 = 1 << 5;
const BITREV: u32 = 1 << 15;
const MONO: u32 = 1 << 24;
const DMA_MULTI: u32 = 1 << 25;
const RXLOOP: u32 = 1 << 26;

const RXRDY0: u32 = 1 << 0;
const RXOR0: u32 = 1 << 4;
const TXRDY0: u32 = 1 << 8;
const TXUR0: u32 = 1 << 12;
const INT_MASK: u32 = 0x3333;

/// `DATASIZE`'s compact stereo codes.
const SIZE_16C: u32 = 5;
const SIZE_8C: u32 = 7;

/// The outputs: the DMA requests.
const OUTPUTS: [&str; 4] = ["dma-rx0", "dma-rx1", "dma-tx0", "dma-tx1"];

/// The far end of an I2S: what the transmitter sent, and what the receiver
/// is to receive.
#[derive(Debug, Default)]
pub struct I2sLink {
    tx: Mutex<VecDeque<(u8, u32)>>,
    rx: Mutex<VecDeque<u32>>,
}

impl I2sLink {
    /// An empty link.
    #[must_use]
    pub fn new() -> I2sLink {
        I2sLink {
            tx: Mutex::with_rank(LockRank::LEAF, VecDeque::new()),
            rx: Mutex::with_rank(LockRank::LEAF, VecDeque::new()),
        }
    }

    /// Take every transmitted `(slot, word)` so far.
    pub fn take_tx(&self) -> Vec<(u8, u32)> {
        self.tx.lock().drain(..).collect()
    }

    /// Queue words for the receiver, one per enabled slot.
    pub fn push_rx(&self, words: &[u32]) {
        self.rx.lock().extend(words.iter().copied());
    }

    /// How many words wait for the receiver.
    #[must_use]
    pub fn rx_pending(&self) -> usize {
        self.rx.lock().len()
    }

    fn sent(&self, slot: u8, word: u32) {
        let mut q = self.tx.lock();
        if q.len() >= TX_QUEUE_LIMIT {
            q.pop_front();
        }
        q.push_back((slot, word));
    }

    fn next_rx(&self) -> u32 {
        self.rx.lock().pop_front().unwrap_or(0)
    }

    fn rx_encoded(&self) -> Vec<u8> {
        self.rx.lock().iter().flat_map(|w| w.to_le_bytes()).collect()
    }

    fn rx_restore(&self, bytes: &[u8]) {
        *self.rx.lock() = decode(bytes).collect();
    }
}

/// The link called `name` in `hosts`, created on first mention.
///
/// # Errors
///
/// If something else claimed the name under [`LINK`].
pub fn open_link(hosts: &HostObjects, name: &str) -> Result<Arc<I2sLink>> {
    hosts.open(LINK, name, I2sLink::new)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Serializer {
    /// The holding register.
    data: u32,
    /// `TXDATA` written since the last take / `RXDATA` unread.
    full: bool,
    /// The slot it stands at in the frame.
    slot: u32,
    /// When that slot ends, while running.
    due: u64,
    /// Compact stereo: the half-assembled word, and the last word per slot
    /// (`TXSAME`, `RXLOOP`).
    partial: u32,
    last: [u32; 8],
}

impl Serializer {
    const RESET: Serializer = Serializer {
        data: 0,
        full: false,
        slot: 0,
        due: 0,
        partial: 0,
        last: [0; 8],
    };
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrla: u32,
    clkctrl: [u32; 2],
    ints: Ints,
    txctrl: u32,
    rxctrl: u32,
    tx: Serializer,
    rx: Serializer,
    tick: u64,
}

/// The data word size in bits.
fn datasize(ctrl: u32) -> u32 {
    match ctrl >> 8 & 7 {
        0 => 32,
        1 => 24,
        2 => 20,
        3 => 18,
        4 | SIZE_16C => 16,
        _ => 8,
    }
}

fn compact(ctrl: u32) -> bool {
    matches!(ctrl >> 8 & 7, SIZE_16C | SIZE_8C)
}

fn reverse(word: u32, bits: u32) -> u32 {
    word.reverse_bits() >> (32 - bits)
}

fn mask(bits: u32) -> u32 {
    if bits >= 32 { u32::MAX } else { (1 << bits) - 1 }
}

impl State {
    fn fresh(tick: u64) -> State {
        State {
            ctrla: 0,
            clkctrl: [0; 2],
            ints: Ints::default(),
            txctrl: 0,
            rxctrl: 0,
            tx: Serializer::RESET,
            rx: Serializer::RESET,
            tick,
        }
    }

    fn slots(&self, unit: usize) -> u32 {
        (self.clkctrl[unit] >> 2 & 7) + 1
    }

    /// Ticks of the block's clock per slot of clock unit `unit`.
    fn slot_ticks(&self, unit: usize) -> u64 {
        let bits = 8 * (u64::from(self.clkctrl[unit] & 3) + 1);
        let mckdiv = u64::from(self.clkctrl[unit] >> 16 & 0x3f) + 1;
        bits * mckdiv
    }

    fn rx_unit(&self) -> usize {
        usize::from(self.rxctrl & CLKSEL != 0)
    }

    fn tx_running(&self) -> bool {
        self.ctrla & (ENABLE | CKEN0 | TXEN) == ENABLE | CKEN0 | TXEN
    }

    fn rx_running(&self) -> bool {
        let cken = CKEN0 << self.rx_unit();
        self.ctrla & ENABLE != 0 && self.ctrla & cken != 0 && self.ctrla & RXEN != 0
    }

    /// The flag index a slot uses (Table 51-3).
    fn index(ctrl: u32, slot: u32) -> u32 {
        if ctrl & DMA_MULTI != 0 { slot & 1 } else { 0 }
    }

    /// The next enabled slot the transmitter takes a new word for, from
    /// `slot`: the flag index the next `TXRDY` belongs to.
    fn tx_wants(&self) -> u32 {
        let slots = self.slots(0);
        let mut slot = self.tx.slot;
        for _ in 0..slots {
            let disabled = self.txctrl >> (16 + slot) & 1 != 0;
            let shares = (self.txctrl & MONO != 0 || compact(self.txctrl)) && slot & 1 == 1;
            if !disabled && !shares {
                return State::index(self.txctrl, slot);
            }
            slot = (slot + 1) % slots;
        }
        0
    }

    /// Recompute `TXRDY`: set while the holding register is empty.
    fn tx_ready(&mut self) {
        self.ints.flag &= !(TXRDY0 | TXRDY0 << 1);
        if self.tx_running() && !self.tx.full {
            self.ints.flag |= TXRDY0 << self.tx_wants();
        }
    }

    /// The transmitter's slot ends.
    fn tx_slot(&mut self, link: Option<&I2sLink>, loopback: &mut Option<(u32, u32)>) {
        let slot = self.tx.slot;
        let bits = datasize(self.txctrl);
        if self.txctrl >> (16 + slot) & 1 == 0 {
            let odd = slot & 1 == 1;
            let word = if odd && compact(self.txctrl) {
                self.tx.partial
            } else if odd && self.txctrl & MONO != 0 {
                self.tx.last[(slot - 1) as usize]
            } else if self.tx.full {
                self.tx.full = false;
                self.tx.data
            } else {
                self.ints.flag |= TXUR0 << State::index(self.txctrl, slot);
                if self.txctrl & TXSAME != 0 {
                    self.tx.last[slot as usize]
                } else {
                    0
                }
            };
            let (sample, rest) = if compact(self.txctrl) && !odd {
                (word & mask(bits), word >> bits & mask(bits))
            } else {
                (word & mask(bits), 0)
            };
            self.tx.partial = rest;
            self.tx.last[slot as usize] = word;
            let out = if self.txctrl & BITREV != 0 { reverse(sample, bits) } else { sample };
            if let Some(link) = link {
                link.sent(slot as u8, out);
            }
            *loopback = Some((slot, out));
        }
        self.tx.slot = (slot + 1) % self.slots(0);
        self.tx_ready();
    }

    /// The receiver's slot ends; `looped` is what the transmitter sent in
    /// the same slot, for `RXLOOP`.
    fn rx_slot(&mut self, link: Option<&I2sLink>, looped: Option<(u32, u32)>) {
        let slot = self.rx.slot;
        let bits = datasize(self.rxctrl);
        let slots = self.slots(self.rx_unit());
        self.rx.slot = (slot + 1) % slots;
        if self.rxctrl >> (16 + slot) & 1 != 0 {
            return;
        }
        let raw = if self.rxctrl & RXLOOP != 0 {
            looped.filter(|&(s, _)| s == slot).map_or(0, |(_, w)| w)
        } else {
            link.map_or(0, I2sLink::next_rx)
        };
        let mut sample = raw & mask(bits);
        if self.rxctrl & BITREV != 0 {
            sample = reverse(sample, bits);
        }
        let odd = slot & 1 == 1;
        let word = if compact(self.rxctrl) {
            if odd {
                self.rx.partial | sample << bits
            } else {
                self.rx.partial = sample;
                return;
            }
        } else if self.rxctrl & MONO != 0 {
            if odd {
                // The right channel is dropped; the left one stands for it.
                return;
            }
            sample
        } else {
            sample
        };
        let index = State::index(self.rxctrl, slot);
        if self.rx.full {
            self.ints.flag |= RXOR0 << index;
        }
        self.rx.data = word;
        self.rx.full = true;
        self.ints.flag |= RXRDY0 << index;
    }

    fn start_tx(&mut self) {
        self.tx.slot = 0;
        self.tx.due = self.tick + self.slot_ticks(0);
        self.tx_ready();
    }

    fn start_rx(&mut self) {
        self.rx.slot = 0;
        self.rx.due = self.tick + self.slot_ticks(self.rx_unit());
    }

    fn next_due(&self) -> Option<u64> {
        let tx = self.tx_running().then_some(self.tx.due);
        let rx = self.rx_running().then_some(self.rx.due);
        match (tx, rx) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }
}

/// A SAM D5x I2S.
#[derive(Debug)]
pub struct I2s {
    state: Mutex<State>,
    link: Option<Arc<I2sLink>>,
    /// The DMA request levels last driven: derived.
    driven: AtomicU32,
}

fn layout(at: u32) -> Option<periph::Place> {
    Some(match at {
        0x00 => (0, 0x00, 1),
        0x04..=0x07 => (1, 0x04, 4),
        0x08..=0x0b => (2, 0x08, 4),
        0x0c..=0x0d => (3, 0x0c, 2),
        0x10..=0x11 => (4, 0x10, 2),
        0x14..=0x15 => (5, 0x14, 2),
        0x18..=0x19 => (6, 0x18, 2),
        0x20..=0x23 => (7, 0x20, 4),
        0x24..=0x27 => (8, 0x24, 4),
        0x30..=0x33 => (9, 0x30, 4),
        0x34..=0x37 => (10, 0x34, 4),
        _ => return None,
    })
}

impl I2s {
    fn drive(&self, s: &State, ctx: &mut Ctx<'_>, force: bool) {
        let f = s.ints.flag;
        let now = (f & 3) | (f >> 8 & 3) << 2;
        let was = self.driven.swap(now, Ordering::Relaxed);
        for line in 0..4 {
            if force || (was ^ now) >> line & 1 != 0 {
                ctx.drive(line, Level::from_bool(now >> line & 1 != 0));
            }
        }
    }
}

impl Peripheral for I2s {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // DATAm, INTFLAG and SYNCBUSY (§51.5.8).
        periph::exempt_ranges(offset, &[(0x14, 0x16), (0x18, 0x1a), (0x30, 0x38)])
    }

    fn read(&self, ctx: &mut Ctx<'_>, offset: u32, mask: u32, debug: bool) -> u32 {
        let mut s = self.state.lock();
        let v = read_regs(offset, mask, layout, |id| match id {
            0 => s.ctrla,
            1 | 2 => s.clkctrl[(id - 1) as usize],
            3 | 4 => s.ints.en,
            5 => s.ints.flag,
            7 => s.txctrl,
            8 => s.rxctrl,
            10 => {
                let v = s.rx.data;
                if !debug {
                    s.rx.full = false;
                    s.ints.flag &= !(RXRDY0 | RXRDY0 << 1);
                }
                v
            }
            _ => 0,
        });
        if !debug {
            self.drive(&s, ctx, false);
        }
        v
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        write_regs(offset, value, mask, layout, |id, v, m| match id {
            0 => {
                if v & SWRST != 0 {
                    *s = State::fresh(s.tick);
                    return;
                }
                let (tx, rx) = (s.tx_running(), s.rx_running());
                s.ctrla = v & CTRLA_MASK;
                if s.tx_running() && !tx {
                    s.start_tx();
                } else if !s.tx_running() {
                    s.ints.flag &= !(TXRDY0 | TXRDY0 << 1);
                }
                if s.rx_running() && !rx {
                    s.start_rx();
                }
            }
            1 | 2 => {
                let n = (id - 1) as usize;
                if s.ctrla & CKEN0 << n == 0 {
                    s.clkctrl[n] = merge(s.clkctrl[n], v, m) & CLKCTRL_MASK;
                }
            }
            3 => s.ints.clear_enable(v),
            4 => s.ints.set_enable(v, INT_MASK),
            5 => {
                // The ready flags follow the holding registers; only the
                // error flags clear on a written one.
                s.ints.ack(v & (RXOR0 | RXOR0 << 1 | TXUR0 | TXUR0 << 1));
            }
            7 => {
                if s.ctrla & TXEN == 0 {
                    s.txctrl = merge(s.txctrl, v, m) & TXCTRL_MASK;
                }
            }
            8 => {
                if s.ctrla & RXEN == 0 {
                    s.rxctrl = merge(s.rxctrl, v, m) & RXCTRL_MASK;
                }
            }
            9 => {
                s.tx.data = merge(s.tx.data, v, m);
                s.tx.full = true;
                s.tx_ready();
            }
            _ => {}
        });
        self.drive(&s, ctx, false);
    }

    fn irq(&self) -> u32 {
        u32::from(self.state.lock().ints.pending() != 0)
    }

    fn outputs(&self) -> &[&'static str] {
        &OUTPUTS
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        let s = self.state.lock();
        self.drive(&s, ctx, true);
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        let s = self.state.lock();
        s.next_due().map(|t| t.max(s.tick + 1))
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        let mut s = self.state.lock();
        if to <= s.tick {
            return;
        }
        let link = self.link.as_deref();
        // Slot by slot, so that a word written between two slots is taken
        // by the right one and a flag stands at its slot's end.
        if let Some(due) = s.next_due().filter(|&d| d <= to) {
            s.tick = due;
            let mut looped = None;
            if s.tx_running() && s.tx.due == due {
                s.tx_slot(link, &mut looped);
                s.tx.due += s.slot_ticks(0);
            }
            if s.rx_running() && s.rx.due == due {
                s.rx_slot(link, looped);
                let unit = s.rx_unit();
                s.rx.due += s.slot_ticks(unit);
            }
            // One slot per call: the scheduler comes back for the next.
        }
        if s.next_due().is_none_or(|d| d > to) {
            s.tick = to;
        }
        self.drive(&s, ctx, false);
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        *s = State::fresh(s.tick);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for v in [s.ctrla, s.clkctrl[0], s.clkctrl[1], s.txctrl, s.rxctrl] {
            w.write_u32(v)?;
        }
        s.ints.save(w)?;
        for ser in [&s.tx, &s.rx] {
            w.write_u32(ser.data)?;
            w.write_bool(ser.full)?;
            w.write_u32(ser.slot)?;
            w.write_u64(ser.due)?;
            w.write_u32(ser.partial)?;
            for v in ser.last {
                w.write_u32(v)?;
            }
        }
        w.write_u64(s.tick)?;
        // The words the receiver has still to take: guest-visible input.
        w.write_bytes(&self.link.as_ref().map(|l| l.rx_encoded()).unwrap_or_default())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh(0);
        s.ctrla = r.read_u32()? & CTRLA_MASK;
        s.clkctrl[0] = r.read_u32()? & CLKCTRL_MASK;
        s.clkctrl[1] = r.read_u32()? & CLKCTRL_MASK;
        s.txctrl = r.read_u32()? & TXCTRL_MASK;
        s.rxctrl = r.read_u32()? & RXCTRL_MASK;
        s.ints = Ints::load(r, INT_MASK)?;
        for ser in [&mut s.tx, &mut s.rx] {
            ser.data = r.read_u32()?;
            ser.full = r.read_bool()?;
            ser.slot = r.read_u32()? & 7;
            ser.due = r.read_u64()?;
            ser.partial = r.read_u32()?;
            for v in &mut ser.last {
                *v = r.read_u32()?;
            }
        }
        s.tick = r.read_u64()?;
        let queued = r.read_bytes()?;
        if let Some(link) = &self.link {
            link.rx_restore(queued);
        }
        let f = s.ints.flag;
        self.driven.store((f & 3) | (f >> 8 & 3) << 2, Ordering::Relaxed);
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.i2s` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x I2S: a transmit and a receive serializer moving slots to and from a host link",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<I2s>> {
    periph::build(props, |r, props| {
        let link = match r.optional_str("link")? {
            Some(name) => Some(props.host(LINK, name, I2sLink::new)?),
            None => None,
        };
        Ok(I2s {
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0)),
            link,
            driven: AtomicU32::new(0),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &[periph::IRQ_PIN])
        .prop(PropSchema::new("link", ValueKind::Str))
        .port_bank(String::from("dma-rx"), PortDir::Out, 2)
        .port_bank(String::from("dma-tx"), PortDir::Out, 2)
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn i2s() -> (Block<I2s>, Arc<I2sLink>) {
        let hosts = Arc::new(HostObjects::new());
        let b = build(&Props::new().with("link", "audio").with_hosts(Arc::clone(&hosts))).unwrap();
        let link = open_link(&hosts, "audio").unwrap();
        (b, link)
    }

    /// Clock unit 0: two 16-bit slots, MCKDIV 0: 16 ticks a slot.
    fn stereo16(b: &Block<I2s>) {
        b.poke(0x04, 1 << 2 | 1);
    }

    #[test]
    fn the_transmitter_sends_a_slot_per_word_and_underruns() {
        let (b, link) = i2s();
        stereo16(&b);
        b.poke(0x20, 4 << 8); // 16-bit
        b.poke_n(0x00, 1, TXEN | CKEN0 | ENABLE);
        assert_eq!(b.peek_n(0x14, 2) & TXRDY0, TXRDY0);
        b.poke(0x30, 0x1111);
        assert_eq!(b.peek_n(0x14, 2) & TXRDY0, 0, "written: not ready");
        periph::run_for(&b, 16);
        assert_eq!(b.peek_n(0x14, 2) & TXRDY0, TXRDY0);
        b.poke(0x30, 0x2222);
        periph::run_for(&b, 16);
        periph::run_for(&b, 16);
        assert_eq!(link.take_tx(), [(0, 0x1111), (1, 0x2222), (0, 0)]);
        assert_eq!(b.peek_n(0x14, 2) & TXUR0, TXUR0);
    }

    #[test]
    fn compact_stereo_and_multi_dma_indices() {
        let (b, link) = i2s();
        stereo16(&b);
        b.poke(0x20, SIZE_16C << 8);
        b.poke_n(0x00, 1, TXEN | CKEN0 | ENABLE);
        b.poke(0x30, 0xbbbb_aaaa);
        periph::run_for(&b, 32);
        assert_eq!(link.take_tx(), [(0, 0xaaaa), (1, 0xbbbb)]);
        // One DMA channel per data channel: the odd slot asks on index 1.
        b.poke_n(0x00, 1, 0);
        b.poke(0x20, 4 << 8 | DMA_MULTI);
        b.poke_n(0x00, 1, TXEN | CKEN0 | ENABLE);
        b.poke(0x30, 1);
        periph::run_for(&b, 16);
        assert_eq!(b.peek_n(0x14, 2) & (TXRDY0 | TXRDY0 << 1), TXRDY0 << 1);
    }

    #[test]
    fn the_receiver_takes_words_and_overruns() {
        let (b, link) = i2s();
        stereo16(&b);
        b.poke(0x24, 4 << 8);
        link.push_rx(&[0x0123, 0x4567, 0x89ab]);
        b.poke_n(0x00, 1, RXEN | CKEN0 | ENABLE);
        periph::run_for(&b, 16);
        assert_eq!(b.debug_peek_n(0x34, 4), 0x0123, "a debugger's read keeps RXRDY");
        assert_eq!(b.peek_n(0x14, 2) & RXRDY0, RXRDY0);
        assert_eq!(b.peek(0x34), 0x0123);
        assert_eq!(b.peek_n(0x14, 2) & RXRDY0, 0);
        periph::run_for(&b, 32);
        assert_eq!(b.peek_n(0x14, 2) & RXOR0, RXOR0);
        assert_eq!(b.peek(0x34), 0x89ab);
    }

    #[test]
    fn loopback_receives_what_was_sent() {
        let (b, _link) = i2s();
        stereo16(&b);
        b.poke(0x20, 4 << 8);
        b.poke(0x24, RXLOOP | 4 << 8);
        b.poke_n(0x00, 1, RXEN | TXEN | CKEN0 | ENABLE);
        b.poke(0x30, 0xbeef);
        periph::run_for(&b, 16);
        assert_eq!(b.peek(0x34), 0xbeef);
    }

    #[test]
    fn a_snapshot_with_words_queued_restores_them() {
        let (a, link_a) = i2s();
        stereo16(&a);
        a.poke(0x24, 4 << 8);
        link_a.push_rx(&[0x1111, 0x2222, 0x3333]);
        a.poke_n(0x00, 1, RXEN | CKEN0 | ENABLE);
        periph::run_for(&a, 16);
        let (b, link_b) = i2s();
        periph::round_trip(&a, &b);
        assert_eq!(link_b.rx_pending(), 2, "the queue came with the snapshot");
        for blk in [&a, &b] {
            assert_eq!(blk.peek(0x34), 0x1111);
            periph::run_for(blk, 16);
            assert_eq!(blk.peek(0x34), 0x2222);
        }
    }

    #[test]
    fn a_recorded_payload_queues_words() {
        let (_b, link) = i2s();
        let mut payload = record(&[0xdead_beef, 7]);
        payload.push(1); // a partial word, dropped
        sink(&link).deliver(&payload);
        assert_eq!(link.rx_pending(), 2);
        assert_eq!(link.next_rx(), 0xdead_beef);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (a, _l) = i2s();
        stereo16(&a);
        a.poke(0x20, 4 << 8);
        a.poke_n(0x00, 1, TXEN | CKEN0 | ENABLE);
        a.poke(0x30, 0x55);
        let (b, lb) = i2s();
        periph::round_trip(&a, &b);
        periph::run_for(&b, 16);
        assert_eq!(lb.take_tx(), [(0, 0x55)]);
        b.reset(ResetKind::Warm);
        assert_eq!(b.peek_n(0x00, 1), 0);
    }
}
