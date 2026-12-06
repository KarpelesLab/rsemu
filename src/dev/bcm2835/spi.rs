//! SPI0, the BCM2835's main SPI master: polled, interrupt-driven or fed by
//! two DMA channels, with a LoSSI mode for nine-bit display links.
//!
//! # Register map
//!
//! Offsets from the block, which Broadcom places at bus address `0x7E204000`
//! (ARM physical `0x20204000`):
//!
//! | Offset | Name | Here |
//! | --- | --- | --- |
//! | `0x00` | `CS` | control and status, below |
//! | `0x04` | `FIFO` | the transmit and receive FIFOs; in DMA mode the first write while `TA` is clear is the `DLEN`/`CS` word |
//! | `0x08` | `CLK` | the clock divider: stored |
//! | `0x0c` | `DLEN` | the DMA-mode transfer length in bytes |
//! | `0x10` | `LTOH` | the LoSSI output hold: stored |
//! | `0x14` | `DC` | the DMA request and panic thresholds |
//!
//! `CS` keeps what software wrote in bits 25:21, 15:8, 7:6 and 3:0, and
//! computes the flags: `RXF` (20) the receive FIFO is full, `RXR` (19) it is
//! three-quarters full while a transfer is active, `TXD` (18) the transmit
//! FIFO has room, `RXD` (17) the receive FIFO holds data, `DONE` (16) the
//! transfer is active and everything queued has gone (in DMA mode: `DLEN`
//! bytes have). `CLEAR` (5:4) empties the transmit (bit 4) and receive
//! (bit 5) FIFOs and reads zero.
//!
//! # The FIFOs
//!
//! Sixty-four bytes each way. The document never states the depth outright;
//! its DMA thresholds do — `RDREQ` resets to 32 and `RPANIC` to 48, which
//! only mean something in a FIFO deeper than both, and §10.6.3 moves the data
//! as four-byte words, sixteen of which are 64 bytes. `RXR`'s threshold is
//! printed as "( full)" with the fraction lost (the errata note the gap);
//! three quarters, 48 bytes, is the reading this model takes, and the one that
//! agrees with §10.6.2's advice to read twelve bytes when it is seen.
//!
//! # Transfers
//!
//! While `TA` is set the chip select `CS` (1:0) names is asserted on the
//! master's [`SpiBus`] — a select of 3 is reserved and asserts nothing — and
//! every byte in the transmit FIFO is exchanged with the slave at once, its
//! answer landing in the receive FIFO. A transfer therefore takes no virtual
//! time: the guest sees `DONE` as soon as it has written its last byte. The
//! one place the part makes software wait is kept: §10.6.4 note 2, "SCLK …
//! pauses … if RXF is set", so a full receive FIFO stops the shifting until
//! software reads, and bytes queue in the transmit FIFO meanwhile. Clearing
//! `TA` releases the chip select. `CSPOL` and the per-line `CSPOLn` bits are
//! electrical polarity, which a logical select on the bus already abstracts;
//! they are stored and do not change who is selected.
//!
//! # Chip selects driven as GPIOs
//!
//! `CE0` and `CE1` are GPIO 8 and 7 in their alternate function, and a
//! driver may instead make them plain GPIO outputs and drive them itself,
//! programming `CS` to 3 so the block asserts nothing of its own (Linux's
//! `cs-gpios`, which the Raspberry Pi trees use). The pin is then the select.
//! So `ce0` and `ce1` are inputs the board wires from those pins: while `TA`
//! is set and `CS` is 3, the slave whose wired `ce` line is low is the one
//! selected. With `CS` naming a line, the block's own select wins, as the
//! pin would then be in its alternate function. An unwired `ce` selects
//! nothing.
//!
//! In LoSSI mode (`LEN`, bit 13) a FIFO write is a nine-bit word, the
//! command/parameter flag above the byte, and goes to the slave as such. The
//! automated LoSSI read commands (§10.3.3–10.3.5) are not modelled: every
//! word exchanged is one write, and what comes back is its low byte.
//!
//! # DMA mode
//!
//! With `DMAEN` (bit 8) the FIFO register moves four-byte words, least
//! significant byte first. While `TA` is clear the first word written is not
//! data: §10.6.3 makes its top sixteen bits `DLEN` and its low eight bits
//! `CS[7:0]` — normally with `TA` set, which starts the transfer. The errata
//! (p158) add that the word disturbs `CS` beyond its low byte, clearing the
//! three `CSPOLn` bits; that is modelled. Only `DLEN` bytes are shifted: a
//! word's bytes beyond the count stay in the transmit FIFO and go first in
//! the next transfer, which is also what the errata describe. When the count
//! runs out with `ADCS` (bit 11) set the chip select is released and `TA`
//! clears — the part does that on the DMA controller's frame-end pulse,
//! which in a zero-time transfer coincides with the last byte. A `DLEN`
//! write while a DMA transfer is active restarts the count.
//!
//! The two request lines are levels, gated by `DMAEN`, with the thresholds in
//! `DC`: `dreq-tx` while the transmit FIFO holds `TDREQ` bytes or fewer —
//! including before `TA`, when the DMA channel's first word is the
//! configuration word — and `dreq-rx` while the receive FIFO holds more than
//! `RDREQ` bytes, or holds anything once the transfer's count has run out.
//! The panic thresholds are stored. The BCM2835 routes them to DMA requests
//! 6 (TX) and 7 (RX) (§4.2.1.3); that is the machine file's wiring.
//!
//! # The interrupt
//!
//! `irq` is a level: `DONE` under `INTD` (bit 9), `RXR` under `INTR`
//! (bit 10). It is GPU interrupt 54.
//!
//! # Sources
//!
//! Broadcom, *BCM2835 ARM Peripherals* (2012), chapter 10 ("SPI"): §10.2
//! and §10.3 for the modes, §10.5 for the registers, §10.6 for the polled,
//! interrupt and DMA sequences and their notes; and the public *BCM2835
//! datasheet errata* (eLinux.org), entries p153, p155, p156 and p158. No
//! driver, firmware or emulator source of any licence was consulted
//! (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::spi::{ChipSelect, SpiBus, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::Width;
use crate::core::wire::{Level, WireId, WireSink, WireSource};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "bcm2835.spi";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the block answers.
pub const REGISTER_WINDOW_LEN: u64 = 0x18;

/// The interrupt output.
pub const IRQ_PIN: &str = "irq";

/// The transmit DMA request.
pub const DREQ_TX_PIN: &str = "dreq-tx";

/// The receive DMA request.
pub const DREQ_RX_PIN: &str = "dreq-rx";

/// Bytes each FIFO holds (module docs).
pub const FIFO_DEPTH: usize = 64;

/// Where `RXR` sets: three quarters full (module docs).
const RXR_LEVEL: usize = 48;

const CS: u64 = 0x00;
const FIFO: u64 = 0x04;
const CLK: u64 = 0x08;
const DLEN: u64 = 0x0c;
const LTOH: u64 = 0x10;
const DC: u64 = 0x14;

const CS_CS: u32 = 0x3;
const CS_CLEAR_TX: u32 = 1 << 4;
const CS_CLEAR_RX: u32 = 1 << 5;
const CS_TA: u32 = 1 << 7;
const CS_DMAEN: u32 = 1 << 8;
const CS_INTD: u32 = 1 << 9;
const CS_INTR: u32 = 1 << 10;
const CS_ADCS: u32 = 1 << 11;
const CS_REN: u32 = 1 << 12;
const CS_LEN: u32 = 1 << 13;
const CS_DONE: u32 = 1 << 16;
const CS_RXD: u32 = 1 << 17;
const CS_TXD: u32 = 1 << 18;
const CS_RXR: u32 = 1 << 19;
const CS_RXF: u32 = 1 << 20;
/// `CSPOL0`..`CSPOL2`, which the DMA configuration word clears (errata, p158).
const CS_CSPOLN: u32 = 0x7 << 21;
/// The bits software writes and reads back.
const CS_WRITABLE: u32 = 0x03e0_ffcf;

/// `DC` out of reset: `RPANIC` 0x30, `RDREQ` 0x20, `TPANIC` 0x10, `TDREQ` 0x20.
const DC_RESET: u32 = 0x3020_1020;

/// Everything guest-visible.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    cs: u32,
    clk: u32,
    dlen: u32,
    ltoh: u32,
    dc: u32,
    /// Bytes (or LoSSI words) waiting to go: nine bits wide.
    tx: VecDeque<u16>,
    rx: VecDeque<u8>,
    /// DMA mode: bytes the current transfer still has to shift.
    remaining: u32,
}

impl State {
    fn reset() -> State {
        State {
            cs: CS_REN,
            clk: 0,
            dlen: 0,
            ltoh: 1,
            dc: DC_RESET,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            remaining: 0,
        }
    }

    fn active(&self) -> bool {
        self.cs & CS_TA != 0
    }

    fn dma(&self) -> bool {
        self.cs & CS_DMAEN != 0
    }

    /// The chip select the master asserts now.
    fn selected(&self) -> Option<u8> {
        let cs = (self.cs & CS_CS) as u8;
        (self.active() && cs < 3).then_some(cs)
    }

    fn done(&self) -> bool {
        self.active() && self.tx.is_empty() && (!self.dma() || self.remaining == 0)
    }

    fn rxr(&self) -> bool {
        self.active() && self.rx.len() >= RXR_LEVEL
    }

    fn read_cs(&self) -> u32 {
        let mut v = self.cs;
        if self.rx.len() >= FIFO_DEPTH {
            v |= CS_RXF;
        }
        if self.rxr() {
            v |= CS_RXR;
        }
        if self.tx.len() < FIFO_DEPTH {
            v |= CS_TXD;
        }
        if !self.rx.is_empty() {
            v |= CS_RXD;
        }
        if self.done() {
            v |= CS_DONE;
        }
        v
    }

    fn irq(&self) -> bool {
        (self.cs & CS_INTD != 0 && self.done()) || (self.cs & CS_INTR != 0 && self.rxr())
    }

    fn dreq_tx(&self) -> bool {
        self.dma() && self.tx.len() <= (self.dc & 0xff) as usize
    }

    fn dreq_rx(&self) -> bool {
        let finished = !self.active() || self.remaining == 0;
        self.dma()
            && (self.rx.len() > ((self.dc >> 16) & 0xff) as usize
                || (finished && !self.rx.is_empty()))
    }

    /// Whether a byte may be shifted now.
    fn can_shift(&self) -> bool {
        self.active()
            && !self.tx.is_empty()
            && self.rx.len() < FIFO_DEPTH
            && (!self.dma() || self.remaining > 0)
    }

    /// Write `CS`. A rising `TA` starts a transfer: in DMA mode its count
    /// is `DLEN`.
    fn write_cs(&mut self, v: u32) {
        if v & CS_CLEAR_TX != 0 {
            self.tx.clear();
        }
        if v & CS_CLEAR_RX != 0 {
            self.rx.clear();
        }
        let was_active = self.active();
        self.cs = v & CS_WRITABLE;
        if !was_active && self.active() {
            self.remaining = self.dlen;
        }
    }

    fn push_tx(&mut self, entry: u16) {
        if self.tx.len() < FIFO_DEPTH {
            self.tx.push_back(entry);
        }
    }

    fn write_fifo(&mut self, v: u32) {
        if self.dma() {
            if !self.active() {
                // The configuration word (§10.6.3, errata p158).
                self.dlen = v >> 16;
                self.write_cs((self.cs & !0xff & !CS_CSPOLN) | (v & 0xff));
                return;
            }
            for byte in v.to_le_bytes() {
                self.push_tx(u16::from(byte));
            }
        } else if self.cs & CS_LEN != 0 {
            self.push_tx((v & 0x1ff) as u16);
        } else {
            self.push_tx(u16::from(v as u8));
        }
    }

    fn read_fifo(&mut self, debug: bool) -> u32 {
        let take = if self.dma() { 4 } else { 1 };
        let mut v = 0u32;
        for i in 0..take {
            let byte = if debug {
                self.rx.get(i).copied()
            } else {
                self.rx.pop_front()
            };
            v |= u32::from(byte.unwrap_or(0)) << (i * 8);
        }
        v
    }
}

struct Registers {
    bus: Option<Arc<SpiBus>>,
    state: Mutex<State>,
    outs: Mutex<[Option<WireSource>; 3]>,
    /// The chip select last put on the bus.
    driven_select: Mutex<Option<u8>>,
    /// The `ce0`/`ce1` inputs: `None` while unwired, else the pin's level.
    /// Another device's output, so not saved: the wire sweep re-announces it.
    ce: Mutex<[Option<Level>; 2]>,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Registers")
            .field("bus", &self.bus.is_some())
            .finish_non_exhaustive()
    }
}

impl Registers {
    /// The slave selected now: `CS`'s line, or with `CS` = 3 a wired `ce`
    /// pin held low (see the module docs).
    fn selected(&self, s: &State) -> Option<u8> {
        if !s.active() {
            return None;
        }
        s.selected().or_else(|| {
            let ce = self.ce.lock();
            (0..2u8).find(|n| ce[usize::from(*n)].is_some_and(Level::is_low))
        })
    }

    /// Put `cs` on the bus if it changed. No lock held.
    fn select(&self, cs: Option<u8>) {
        let changed = {
            let mut last = self.driven_select.lock();
            let changed = *last != cs;
            *last = cs;
            changed
        };
        if changed && let Some(bus) = &self.bus {
            bus.select(cs.map(ChipSelect));
        }
    }

    /// Shift everything that can be shifted, then drive the outputs.
    fn pump(&self) {
        loop {
            let (entry, cs) = {
                let mut s = self.state.lock();
                if !s.can_shift() {
                    break;
                }
                let Some(entry) = s.tx.pop_front() else {
                    break;
                };
                (entry, self.selected(&s))
            };
            // Select before the first clock, outside the lock.
            self.select(cs);
            let back = match &self.bus {
                Some(bus) if cs.is_some() => bus.transfer(u32::from(entry)),
                _ => u32::MAX,
            };
            let mut s = self.state.lock();
            s.rx.push_back(back as u8);
            if s.dma() {
                s.remaining = s.remaining.saturating_sub(1);
                if s.remaining == 0 && s.cs & CS_ADCS != 0 {
                    s.cs &= !CS_TA;
                }
            }
        }
        let cs = {
            let s = self.state.lock();
            self.selected(&s)
        };
        self.select(cs);
        self.refresh();
    }

    /// Drive `irq`, `dreq-tx` and `dreq-rx`. No lock held.
    fn refresh(&self) {
        let levels = {
            let s = self.state.lock();
            [s.irq(), s.dreq_tx(), s.dreq_rx()]
        };
        let outs = self.outs.lock().clone();
        for (out, level) in outs.iter().zip(levels) {
            if let Some(out) = out {
                out.set(Level::from_bool(level));
            }
        }
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if dst.is_empty() || dst.len() > 4 {
            return Err(BusError::BadAccess);
        }
        let lane = offset & 3;
        let debug = attrs.debug || lane != 0;
        let v = {
            let mut s = self.state.lock();
            match offset & !3 {
                CS => s.read_cs(),
                FIFO => s.read_fifo(debug),
                CLK => s.clk,
                DLEN => s.dlen,
                LTOH => s.ltoh,
                DC => s.dc,
                _ => 0,
            }
        };
        let bytes = (v >> (lane * 8)).to_le_bytes();
        dst.copy_from_slice(&bytes[..dst.len()]);
        if !debug && offset & !3 == FIFO {
            // Room in the receive FIFO may restart the shifting.
            self.pump();
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.is_empty() || src.len() > 4 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A debugger write would start a transfer; it cannot be made
            // harmless.
            return Err(BusError::BadAccess);
        }
        if offset & 3 != 0 {
            return Ok(());
        }
        let mut v = 0u32;
        for (i, b) in src.iter().enumerate() {
            v |= u32::from(*b) << (i * 8);
        }
        {
            let mut s = self.state.lock();
            match offset {
                CS => s.write_cs(v),
                FIFO => s.write_fifo(v),
                CLK => s.clk = v & 0xffff,
                DLEN => {
                    s.dlen = v & 0xffff;
                    if s.active() && s.dma() {
                        s.remaining = s.dlen;
                    }
                }
                LTOH => s.ltoh = v & 0xf,
                DC => s.dc = v,
                _ => {}
            }
        }
        self.pump();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
            .with_widths(Width::U8, Width::U32)
            .with_natural_alignment(true)
    }
}

/// SPI0.
#[derive(Debug)]
pub struct Spi {
    regs: Arc<Registers>,
    region: RegionRef,
    /// The `ce0`/`ce1` sink, kept because a net holds its sinks weakly.
    ce: Arc<CePin>,
}

impl Spi {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a malformed or unknown property.
    pub fn new(props: &Props) -> Result<Spi> {
        let mut r = props.reader();
        let bus = r.optional_str("bus")?.map(ToString::to_string);
        r.finish()?;
        let bus = match bus {
            Some(name) => Some(buses::attach(props, &name)?),
            None => None,
        };
        Ok(Spi::with_bus(bus))
    }

    /// A master driving `bus`.
    #[must_use]
    pub fn with_bus(bus: Option<Arc<SpiBus>>) -> Spi {
        let regs = Arc::new(Registers {
            bus,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            outs: Mutex::with_rank(LockRank::LEAF, [None, None, None]),
            driven_select: Mutex::with_rank(LockRank::LEAF, None),
            ce: Mutex::with_rank(LockRank::LEAF, [None, None]),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        let ce = Arc::new(CePin {
            regs: Arc::clone(&regs),
        });
        Spi { regs, region, ce }
    }

    /// Whether the interrupt output is asserted.
    #[must_use]
    pub fn irq_asserted(&self) -> bool {
        self.regs.state.lock().irq()
    }
}

/// The `bcm2835.spi` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "BCM2835 SPI0: an SPI master with 64-byte FIFOs, interrupts, DMA requests and LoSSI",
    properties: &[PropertySpec {
        name: "bus",
        kind: ValueKind::Str,
        required: false,
        summary: "the SPI bus this master drives, by name (none: MISO reads all ones)",
    }],
    construct: |props| Ok(Box::new(Spi::new(props)?)),
};

const PINS: [&str; 3] = [IRQ_PIN, DREQ_TX_PIN, DREQ_RX_PIN];

/// The chip-enable inputs, GPIO 8 and 7 as the board wires them.
const CE_PINS: [&str; 2] = ["ce0", "ce1"];

/// The `ce0`/`ce1` sink; `line` is which.
struct CePin {
    regs: Arc<Registers>,
}

impl fmt::Debug for CePin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("CePin").finish_non_exhaustive()
    }
}

impl WireSink for CePin {
    fn set_level(&self, _src: WireId, line: u32, level: Level) {
        if let Some(slot) = self.regs.ce.lock().get_mut(line as usize) {
            *slot = Some(level);
        }
        let cs = {
            let s = self.regs.state.lock();
            self.regs.selected(&s)
        };
        self.regs.select(cs);
        // A select arriving with bytes queued lets them shift.
        self.regs.pump();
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
        *self.regs.state.lock() = State::reset();
        self.regs.select(None);
        self.regs.refresh();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        let line = CE_PINS.iter().position(|p| *p == port)?;
        self.regs.ce.lock()[line] = Some(Level::High);
        Some(SinkPin {
            sink: Arc::clone(&self.ce) as Arc<dyn WireSink>,
            line: line as u32,
        })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let Some(n) = PINS.iter().position(|p| *p == port) else {
            return Err(Error::Config {
                at: port.to_string(),
                message: String::from("SPI0 drives `irq`, `dreq-tx` and `dreq-rx`"),
            });
        };
        self.regs.outs.lock()[n] = Some(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.regs.state.lock().clone();
        for v in [s.cs, s.clk, s.dlen, s.ltoh, s.dc, s.remaining] {
            w.write_u32(v)?;
        }
        w.write_seq_len(s.tx.len() as u64)?;
        for v in &s.tx {
            w.write_u16(*v)?;
        }
        let rx: Vec<u8> = s.rx.iter().copied().collect();
        w.write_bytes(&rx)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset();
        s.cs = r.read_u32()? & CS_WRITABLE;
        s.clk = r.read_u32()?;
        s.dlen = r.read_u32()?;
        s.ltoh = r.read_u32()?;
        s.dc = r.read_u32()?;
        s.remaining = r.read_u32()?;
        let n = r.read_seq_len(2)? as usize;
        if n > FIFO_DEPTH {
            return Err(Error::State(String::from("an SPI0 FIFO holds 64 bytes")));
        }
        for _ in 0..n {
            s.tx.push_back(r.read_u16()?);
        }
        let rx = r.read_bytes()?;
        if rx.len() > FIFO_DEPTH {
            return Err(Error::State(String::from("an SPI0 FIFO holds 64 bytes")));
        }
        s.rx = rx.iter().copied().collect();
        let selected = self.regs.selected(&s);
        *self.regs.state.lock() = s;
        // The select is a line this master holds: put it back without an
        // edge (`SpiBus::restore_select`).
        *self.regs.driven_select.lock() = selected;
        if let (Some(cs), Some(bus)) = (selected, &self.regs.bus) {
            bus.restore_select(Some(ChipSelect(cs)));
        }
        self.regs.refresh();
        Ok(())
    }
}

impl Instance for Spi {}

/// Add this class to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind this class into the machine graph.
///
/// # Errors
///
/// If the name is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Spi::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str))
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out)
        .port(DREQ_TX_PIN, PortDir::Out)
        .port(DREQ_RX_PIN, PortDir::Out)
        .port(CE_PINS[0], PortDir::In)
        .port(CE_PINS[1], PortDir::In)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::spi::{Format, SpiSlave};
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::core::sync::{AtomicU32, Ordering};
    use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};

    /// Answers each word with its complement; logs selects as -1/-2.
    #[derive(Debug, Default)]
    struct Echo {
        log: Mutex<Vec<i64>>,
    }

    impl SpiSlave for Echo {
        fn format(&self) -> Format {
            Format::default()
        }
        fn select(&self, selected: bool) {
            self.log.lock().push(if selected { -1 } else { -2 });
        }
        fn transfer(&self, mosi: u32) -> u32 {
            self.log.lock().push(i64::from(mosi));
            !mosi
        }
    }

    #[derive(Debug, Default)]
    struct Probe {
        level: AtomicU32,
    }

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.level
                .store(u32::from(level.is_high()), Ordering::Relaxed);
        }
    }

    fn master() -> (Spi, Arc<Echo>, Vec<Arc<Probe>>) {
        let bus = Arc::new(SpiBus::new());
        let echo = Arc::new(Echo::default());
        bus.attach(ChipSelect(0), Arc::clone(&echo) as Arc<dyn SpiSlave>)
            .unwrap();
        let spi = Spi::with_bus(Some(bus));
        let ids = WireIdAllocator::new();
        let mut probes = Vec::new();
        for pin in PINS {
            let id = ids.alloc();
            let probe = Arc::new(Probe::default());
            let wire = Wire::builder()
                .source(id)
                .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
                .build_shared();
            spi.connect(pin, WireSource::new(wire, id)).unwrap();
            probes.push(probe);
        }
        (spi, echo, probes)
    }

    fn level(p: &Probe) -> u32 {
        p.level.load(Ordering::Relaxed)
    }

    fn w(s: &Spi, off: u64, v: u32) {
        s.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn r(s: &Spi, off: u64) -> u32 {
        let mut b = [0u8; 4];
        s.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    #[test]
    fn registers_come_out_of_reset_with_the_document_values() {
        let (s, _, _) = master();
        assert_eq!(r(&s, CS), CS_REN | CS_TXD);
        assert_eq!(r(&s, LTOH), 1);
        assert_eq!(r(&s, DC), DC_RESET);
    }

    #[test]
    fn a_polled_transfer_exchanges_every_byte() {
        let (s, echo, _) = master();
        w(&s, CS, CS_TA | CS_CLEAR_TX | CS_CLEAR_RX);
        for b in [0x9f, 0x00, 0x00] {
            w(&s, FIFO, b);
        }
        assert_ne!(r(&s, CS) & CS_DONE, 0);
        assert_ne!(r(&s, CS) & CS_RXD, 0);
        let back: Vec<u32> = (0..3).map(|_| r(&s, FIFO)).collect();
        assert_eq!(back, [0x60, 0xff, 0xff]);
        assert_eq!(r(&s, CS) & CS_RXD, 0);
        w(&s, CS, 0);
        assert_eq!(*echo.log.lock(), [-1, 0x9f, 0, 0, -2]);
        assert_eq!(r(&s, CS) & CS_DONE, 0, "DONE is 0 with TA clear");
    }

    #[test]
    fn a_gpio_chip_select_selects_while_cs_is_3() {
        let (s, echo, _) = master();
        let pin = s.sink("ce0", &[]).expect("ce0 is an input");
        let id = WireId(0);
        // CS = 3: the block asserts nothing of its own.
        w(&s, CS, CS_TA | 3);
        w(&s, FIFO, 0x11);
        assert_eq!(r(&s, FIFO), 0xff, "nobody selected: MISO floats high");
        pin.sink.set_level(id, pin.line, Level::Low);
        w(&s, FIFO, 0x22);
        assert_eq!(r(&s, FIFO), 0xdd, "the slave behind ce0 answered");
        pin.sink.set_level(id, pin.line, Level::High);
        w(&s, CS, 0);
        assert_eq!(*echo.log.lock(), [-1, 0x22, -2]);
    }

    #[test]
    fn interrupts_follow_done_and_rxr() {
        let (s, _, probes) = master();
        w(&s, CS, CS_INTD | CS_INTR);
        assert_eq!(level(&probes[0]), 0);
        w(&s, CS, CS_INTD | CS_INTR | CS_TA);
        assert_eq!(level(&probes[0]), 1, "TA with nothing to send is DONE");
        assert!(s.irq_asserted());
        w(&s, CS, CS_INTR | CS_TA);
        assert_eq!(level(&probes[0]), 0);
        for i in 0..RXR_LEVEL as u32 {
            w(&s, FIFO, i);
        }
        assert_ne!(r(&s, CS) & CS_RXR, 0);
        assert_eq!(level(&probes[0]), 1, "RXR");
        r(&s, FIFO);
        assert_eq!(level(&probes[0]), 0);
    }

    #[test]
    fn a_full_receive_fifo_stops_the_clock() {
        let (s, echo, _) = master();
        w(&s, CS, CS_TA);
        for i in 0..70 {
            w(&s, FIFO, i);
        }
        assert_ne!(r(&s, CS) & CS_RXF, 0);
        assert_eq!(r(&s, CS) & CS_DONE, 0, "six still waiting");
        let words = |e: &Echo| e.log.lock().iter().filter(|v| **v >= 0).count();
        assert_eq!(words(&echo), 64);
        r(&s, FIFO);
        assert_eq!(words(&echo), 65);
    }

    #[test]
    fn dma_mode_takes_a_configuration_word_then_words() {
        let (s, echo, probes) = master();
        w(&s, CS, CS_DMAEN | CS_ADCS | (1 << 21));
        assert_eq!(level(&probes[1]), 1, "TX DREQ asks for the first word");
        // DLEN 6, TA set, chip select 0.
        w(&s, FIFO, (6 << 16) | CS_TA);
        assert_ne!(r(&s, CS) & CS_TA, 0);
        assert_eq!(r(&s, CS) & (1 << 21), 0, "the word clears CSPOL0 (errata)");
        assert_eq!(r(&s, DLEN), 6);
        w(&s, FIFO, 0x0403_0201);
        assert_eq!(level(&probes[2]), 0, "four bytes is under RDREQ");
        w(&s, FIFO, 0x0807_0605);
        // Six shifted, then ADCS released the select and cleared TA.
        assert_eq!(*echo.log.lock(), [-1, 1, 2, 3, 4, 5, 6, -2]);
        assert_eq!(r(&s, CS) & CS_TA, 0);
        assert_eq!(level(&probes[2]), 1, "finished and not empty");
        assert_eq!(r(&s, FIFO), 0xfbfc_fdfe);
        assert_eq!(r(&s, FIFO), 0x0000_f9fa, "short word pads with zeros");
        assert_eq!(level(&probes[2]), 0);
        // The two bytes past DLEN wait for the next transfer.
        w(&s, DLEN, 2);
        w(&s, CS, CS_DMAEN | CS_TA);
        assert_eq!(&echo.log.lock()[8..], [-1, 7, 8]);
    }

    #[test]
    fn lossi_words_are_nine_bits() {
        let (s, echo, _) = master();
        w(&s, CS, CS_TA | CS_LEN);
        w(&s, FIFO, 0x12a);
        assert_eq!(echo.log.lock()[1], 0x12a);
    }

    #[test]
    fn a_debug_read_of_the_fifo_pops_nothing() {
        let (s, _, _) = master();
        w(&s, CS, CS_TA);
        w(&s, FIFO, 0x0f);
        let mut b = [0u8; 4];
        s.regs.read(FIFO, &mut b, MemAttrs::DEBUG).unwrap();
        assert_eq!(b[0], 0xf0);
        assert_ne!(r(&s, CS) & CS_RXD, 0, "still there");
    }

    fn snapshot(s: &Spi) -> Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("spi", CLASS_NAME).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut c = wr.chunk("spi", CLASS_NAME, STATE_VERSION).unwrap();
            s.save(&mut c).unwrap();
        }
        wr.to_vec().unwrap()
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (s, _, _) = master();
        w(&s, CLK, 64);
        w(&s, CS, CS_TA | CS_INTD);
        w(&s, FIFO, 0x11);
        w(&s, FIFO, 0x22);
        let bytes = snapshot(&s);
        let (back, echo, probes) = master();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("spi", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        back.load(&mut chunk.reader()).unwrap();
        let want = s.regs.state.lock().clone();
        assert_eq!(*back.regs.state.lock(), want);
        assert_eq!(snapshot(&back), bytes);
        assert_eq!(level(&probes[0]), 1);
        assert!(
            echo.log.lock().is_empty(),
            "restoring the select is no edge"
        );
        w(&back, CS, 0);
        assert_eq!(*echo.log.lock(), [-2]);
    }
}
