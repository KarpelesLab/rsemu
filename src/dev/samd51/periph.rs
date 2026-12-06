//! The register-block shape every SAM D5x peripheral here is built on,
//! written once.
//!
//! Microchip's peripherals share a convention rather than a register layout
//! (DS60001507N §13.3, "Register Synchronization", and every chapter's
//! "Register Summary"): registers are 8, 16 or 32 bits wide and **packed** —
//! `INTENCLR` at `0x14`, `INTENSET` at `0x16` and `INTFLAG` at `0x18` share
//! one 32-bit word in a SERCOM — and each may be reached by an access of its
//! own width or narrower. So a store is decoded by **byte lane**, never
//! merged into a read-back of the whole word: a byte store to `INTENSET`
//! that wrote the word's `INTENCLR` lane with the value it reads back would
//! disable every interrupt the block has. [`Peripheral::write`] is handed
//! the word, the value shifted into its lanes and a lane mask, and a
//! `write-one-to-clear` register applies `value & mask` only.
//!
//! What the convention does share is the interrupt shape: `INTENCLR`,
//! `INTENSET` and `INTFLAG`, with each interrupt line the OR of some of the
//! enabled flags. A block says which lines it has ([`Peripheral::irq_lines`])
//! and, after every access, which are high ([`Peripheral::irq`]); [`Block`]
//! drives the wires. On the SAM D5x one peripheral can have several NVIC
//! lines (a SERCOM has four, the DMAC five, the EIC sixteen), and the board
//! wires each to its own vector.
//!
//! [`Block`] is the device every class here is: the register decode, the
//! interrupt and pin outputs, the bus a DMA-capable block masters, and the
//! lazy-advance contract for a block that runs on a clock — the same
//! contract `dev::nrf52::periph` gives the nRF52 blocks, from which the lazy
//! plumbing is carried over.
//!
//! # Synchronisation
//!
//! `SYNCBUSY` and the `CTRLA.SWRST`/`ENABLE` handshakes exist on the part
//! because a peripheral's core clock is asynchronous to the bus. Here every
//! write lands at once, so every `SYNCBUSY` bit reads zero and a firmware
//! poll of it ends on its first read. That is the one deviation every class
//! shares, and it is said here rather than in each.
//!
//! # Write protection
//!
//! A block given `pac = <the samd51.pac>` and `perid = <its PAC peripheral
//! identifier>` asks the PAC before every CPU or DMA store whether it is
//! write-protected; if it is, and the store touches a byte its chapter's
//! "Register Access Protection" list does not exempt
//! ([`Peripheral::pac_exempt`]), the store is discarded, the PAC's flag for
//! the block set, and the access answered with a bus error (DS60001507N
//! §27.5.2.3). A debugger's store is never refused (§27.4.8). A block with
//! windows that are peripherals of their own names their identifiers itself
//! ([`Peripheral::window_perid`]). `dev::samd51::pac` has the account.
//!
//! No emulator source of any licence was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::collections::BTreeMap;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::core::clock::ClockControl;
use crate::core::device::{Device, DeviceClass, Export, ExportId, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{
    AddressSpace, MemAttrs, MemOps, MemResult, Region, RegionRef, RequesterId,
};
use crate::core::state::{ChunkReader, ChunkWriter};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{FanIn, Level, WireId, WireSink, WireSource};
use crate::dev::samd51::pac::{PAC_PORT, Pac};
use crate::machine::realize::{BindCtx, Instance};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// How many bytes one peripheral decodes unless it says otherwise: the APB
/// bridges give each peripheral a 1 KiB slot (DS60001507N §9.2, "Product
/// Mapping").
pub const BLOCK_BYTES: u64 = 0x400;

/// The interrupt output most blocks have.
pub const IRQ_PIN: &str = "irq";

/// How many passes [`Shared::advance_to`] makes before it gives up: a block
/// whose `advance` stops at an event every tick must not hang the host.
const CHAIN_LIMIT: usize = 256;

/// Replace the bytes of `old` that `mask` selects with those of `value`.
#[inline]
#[must_use]
pub const fn merge(old: u32, value: u32, mask: u32) -> u32 {
    (old & !mask) | (value & mask)
}

/// The lane mask of an access of `len` bytes at byte `at` of a word.
#[inline]
#[must_use]
pub const fn lanes(at: usize, len: usize) -> u32 {
    let bits = if len >= 4 { 32 } else { len * 8 };
    let m = if bits == 32 {
        u32::MAX
    } else {
        (1u32 << bits) - 1
    };
    m << (at * 8)
}

/// The lanes of the word at `offset` whose byte offsets `exempt` accepts:
/// what a [`Peripheral::pac_exempt`] is usually written with.
#[must_use]
pub fn exempt_where(offset: u32, exempt: impl Fn(u32) -> bool) -> u32 {
    (0..4u32)
        .filter(|l| exempt(offset + l))
        .fold(0, |m, l| m | 0xff << (8 * l))
}

/// The lanes of the word at `offset` that fall in one of the half-open byte
/// ranges `ranges`.
#[must_use]
pub fn exempt_ranges(offset: u32, ranges: &[(u32, u32)]) -> u32 {
    exempt_where(offset, |b| {
        ranges.iter().any(|(lo, hi)| (*lo..*hi).contains(&b))
    })
}

/// Where a register sits: the identifier its block gives it, its byte offset
/// and its width in bytes. A block's layout function answers for every byte
/// offset inside a register, and `None` for a reserved byte.
pub type Place = (u32, u32, u32);

/// Assemble the word at `offset` from the registers `layout` places there,
/// asking `get` for each register whose bytes `mask` touches. Registers
/// outside the mask are not asked, so a read side effect fires only for a
/// register actually read.
pub fn read_regs(
    offset: u32,
    mask: u32,
    layout: impl Fn(u32) -> Option<Place>,
    mut get: impl FnMut(u32) -> u32,
) -> u32 {
    let mut word = 0u32;
    let mut lane = 0u32;
    while lane < 4 {
        let Some((id, base, width)) = layout(offset + lane) else {
            lane += 1;
            continue;
        };
        let first = lane;
        let last = (base + width - offset).min(4);
        let touched = (first..last).any(|l| mask >> (8 * l) & 0xff != 0);
        if touched {
            let v = get(id);
            for l in first..last {
                let byte = (v >> (8 * (offset + l - base))) & 0xff;
                word |= byte << (8 * l);
            }
        }
        lane = last;
    }
    word
}

/// Split a store of `value`'s `mask` lanes at `offset` into the registers
/// `layout` places there: `put(id, value, mask)` for each, with the value
/// and the written-byte mask shifted to the register's own bit positions.
pub fn write_regs(
    offset: u32,
    value: u32,
    mask: u32,
    layout: impl Fn(u32) -> Option<Place>,
    mut put: impl FnMut(u32, u32, u32),
) {
    let mut lane = 0u32;
    while lane < 4 {
        let Some((id, base, width)) = layout(offset + lane) else {
            lane += 1;
            continue;
        };
        let first = lane;
        let last = (base + width - offset).min(4);
        let (mut v, mut m) = (0u32, 0u32);
        for l in first..last {
            let shift = 8 * (offset + l - base);
            v |= (value >> (8 * l) & 0xff) << shift;
            m |= (mask >> (8 * l) & 0xff) << shift;
        }
        if m != 0 {
            put(id, v & m, m);
        }
        lane = last;
    }
}

/// The `INTENCLR`/`INTENSET`/`INTFLAG` triple nearly every block has: an
/// enable mask both registers read back, and flags a written one clears.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Ints {
    /// The enable mask `INTENSET` and `INTENCLR` read.
    pub en: u32,
    /// `INTFLAG`.
    pub flag: u32,
}

impl Ints {
    /// A write of `v` to `INTENCLR`.
    pub fn clear_enable(&mut self, v: u32) {
        self.en &= !v;
    }

    /// A write of `v` to `INTENSET`, of which `valid` are real bits.
    pub fn set_enable(&mut self, v: u32, valid: u32) {
        self.en |= v & valid;
    }

    /// A write of `v` to `INTFLAG`: a one clears, a zero has no effect.
    pub fn ack(&mut self, v: u32) {
        self.flag &= !v;
    }

    /// The flags that are both set and enabled.
    #[must_use]
    pub const fn pending(&self) -> u32 {
        self.en & self.flag
    }

    /// Write both into a snapshot.
    ///
    /// # Errors
    ///
    /// As the writer.
    pub fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        use crate::core::state::Sink;
        w.write_u32(self.en)?;
        w.write_u32(self.flag)
    }

    /// Read what [`Ints::save`] wrote, keeping `valid` bits.
    ///
    /// # Errors
    ///
    /// As the reader.
    pub fn load(r: &mut ChunkReader<'_>, valid: u32) -> Result<Ints> {
        use crate::core::state::Source;
        Ok(Ints {
            en: r.read_u32()? & valid,
            flag: r.read_u32()? & valid,
        })
    }
}

/// What a peripheral's code is handed while it runs: the pins it drives and
/// the bus a DMA-capable block masters.
///
/// The peripheral may lock its own state while it holds a `Ctx`, but must
/// release it before [`Ctx::bus_read`] or [`Ctx::bus_write`]: a bus access
/// takes the topology lock, which ranks below a device's, and may reach the
/// peripheral itself.
pub struct Ctx<'a> {
    hub: &'a Hub,
    drives: Vec<(u32, Level)>,
}

impl fmt::Debug for Ctx<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Ctx")
            .field("drives", &self.drives)
            .finish_non_exhaustive()
    }
}

impl<'a> Ctx<'a> {
    fn new(hub: &'a Hub) -> Ctx<'a> {
        Ctx {
            hub,
            drives: Vec::new(),
        }
    }

    /// Drive output `line` (an index into [`Peripheral::outputs`]) to `level`
    /// once the call is over.
    pub fn drive(&mut self, line: u32, level: Level) {
        self.drives.push((line, level));
    }

    /// Pulse output `line` once the call is over: high, then straight back
    /// low — an event strobe, which the event system and every event user
    /// here takes on its rising edge.
    pub fn pulse(&mut self, line: u32) {
        self.drives.push((line, Level::High));
        self.drives.push((line, Level::Low));
    }

    /// Whether output `line` is wired to anything. A block asks so as to
    /// schedule an event output or a waveform edge only when something
    /// listens: configuration, not state.
    #[must_use]
    pub fn connected(&self, line: u32) -> bool {
        self.hub.outs.lock().contains_key(&line)
    }

    /// The space this block masters, and the attributes its accesses carry.
    #[must_use]
    pub fn bus(&self) -> Option<(Arc<AddressSpace>, MemAttrs)> {
        let (bus, requester) = self.hub.bus.lock().clone()?;
        Some((bus.upgrade()?, MemAttrs::DEFAULT.with_requester(requester)))
    }

    /// Read `dst.len()` bytes at `addr` as this block's bus master; whether
    /// the bus answered.
    pub fn bus_read(&self, addr: u32, dst: &mut [u8]) -> bool {
        let Some((bus, attrs)) = self.bus() else {
            return false;
        };
        bus.read_bytes(u64::from(addr), dst, attrs).is_ok()
    }

    /// Write `src` at `addr` as this block's bus master; whether it landed.
    pub fn bus_write(&self, addr: u32, src: &[u8]) -> bool {
        let Some((bus, attrs)) = self.bus() else {
            return false;
        };
        bus.write_bytes(u64::from(addr), src, attrs).is_ok()
    }

    /// Read a little-endian word at `addr` by the bus; `None` on a fault.
    #[must_use]
    pub fn bus_read_u32(&self, addr: u32) -> Option<u32> {
        let mut b = [0u8; 4];
        self.bus_read(addr, &mut b).then(|| u32::from_le_bytes(b))
    }
}

/// What one SAM D5x peripheral is, beyond the decode every block shares.
///
/// Every method is called with no lock of [`Block`]'s held. An implementation
/// keeps its state behind a lock of its own and never holds it across a
/// [`Ctx`] bus access.
pub trait Peripheral: Send + Sync + fmt::Debug + Sized + 'static {
    /// The device class.
    fn class(&self) -> &'static DeviceClass;

    /// How many bytes the register block decodes.
    fn size(&self) -> u64 {
        BLOCK_BYTES
    }

    /// Read the word at `offset` (a multiple of four). `mask` is the lanes
    /// the access touches: a register with a read side effect (a FIFO pop, a
    /// read-to-clear) acts only when its lanes are in it, and never for a
    /// `debug` read. Unknown offsets read zero.
    fn read(&self, ctx: &mut Ctx<'_>, offset: u32, mask: u32, debug: bool) -> u32;

    /// Write `value`'s `mask` lanes to the word at `offset`. The lanes outside
    /// `mask` are zero in `value` and must be left alone.
    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32);

    /// The interrupt outputs, in the order [`Peripheral::irq`]'s bits name
    /// them.
    fn irq_lines(&self) -> &'static [&'static str] {
        &[IRQ_PIN]
    }

    /// Which interrupt lines are high, bit *n* for `irq_lines()[n]`.
    fn irq(&self) -> u32;

    /// Whether a read of the word at `offset` is steady (see
    /// [`MemOps::steady_read`]); the default is no.
    fn steady(&self, offset: u32) -> bool {
        let _ = offset;
        false
    }

    /// The block has been built: `shared` is what a handle the block gives
    /// out — a bus slave, an event input — calls back into.
    fn attached(&self, shared: &Arc<Shared<Self>>) {
        let _ = shared;
    }

    /// Put the block's own state back to its reset values.
    fn reset(&self, kind: ResetKind);

    /// Save the block's state.
    ///
    /// # Errors
    ///
    /// As the writer.
    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()>;

    /// Restore what [`Peripheral::save`] wrote.
    ///
    /// # Errors
    ///
    /// As the reader, or for a value out of range.
    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()>;

    /// Whether the block runs on a clock and is advanced lazily.
    const LAZY: bool = false;

    /// The tick of its own clock domain the block stands at.
    fn tick(&self) -> u64 {
        0
    }

    /// The tick of its next event, if it has one coming. Strictly after
    /// [`Peripheral::tick`].
    fn next_event(&self) -> Option<u64> {
        None
    }

    /// Move towards `to`, stopping at the first tick something happens on.
    /// Must make progress: either reach `to`, or stop at a tick past where it
    /// stood having done something.
    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        let _ = (ctx, to);
    }

    /// The output pins besides the interrupt lines, by line number.
    fn outputs(&self) -> &[&'static str] {
        &[]
    }

    /// The input line `port` names, if it is one of this block's.
    fn input(&self, port: &str) -> Option<u32> {
        let _ = port;
        None
    }

    /// Input `line` is now at `level`.
    fn set_input(&self, ctx: &mut Ctx<'_>, line: u32, level: Level) {
        let _ = (ctx, line, level);
    }

    /// Drive every output pin to where it stands: the wire graph has just
    /// been connected, or a snapshot restored.
    fn announce(&self, ctx: &mut Ctx<'_>) {
        let _ = ctx;
    }

    /// Register windows besides the block, by region name and size, which
    /// [`Peripheral::window_read`] and [`Peripheral::window_write`] answer.
    fn windows(&self) -> &[(&'static str, u64)] {
        &[]
    }

    /// Read word `offset` of window `window`, as [`Peripheral::read`].
    fn window_read(
        &self,
        ctx: &mut Ctx<'_>,
        window: usize,
        offset: u32,
        mask: u32,
        debug: bool,
    ) -> u32 {
        let _ = (ctx, window, offset, mask, debug);
        0
    }

    /// Write word `offset` of window `window`, as [`Peripheral::write`].
    fn window_write(&self, ctx: &mut Ctx<'_>, window: usize, offset: u32, value: u32, mask: u32) {
        let _ = (ctx, window, offset, value, mask);
    }

    /// The byte lanes of the register word at `offset` that the PAC does
    /// **not** write-protect: each chapter's "Register Access Protection"
    /// list (an `INTFLAG`, a data register, …). The default, none, protects
    /// the whole block.
    fn pac_exempt(&self, offset: u32) -> u32 {
        let _ = offset;
        0
    }

    /// The PAC peripheral identifier of window `window`, for a block whose
    /// windows are peripherals of their own (`samd51.clocks`); `None` for a
    /// window the PAC does not guard.
    fn window_perid(&self, window: usize) -> Option<u32> {
        let _ = window;
        None
    }

    /// [`Peripheral::pac_exempt`] for window `window`.
    fn window_pac_exempt(&self, window: usize, offset: u32) -> u32 {
        let _ = (window, offset);
        0
    }

    /// A region other than the register block and the windows.
    fn region(&self, name: &str) -> Option<RegionRef> {
        let _ = name;
        None
    }

    /// A handle the block publishes.
    fn export(&self, which: ExportId) -> Option<Export> {
        let _ = which;
        None
    }

    /// Bind-time work beyond the bus: resolving a link to a sibling.
    ///
    /// # Errors
    ///
    /// For a link that names nothing usable.
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let _ = ctx;
        Ok(())
    }

    /// The clock-control seam, for a block that drives clock domains.
    fn attach_clock_control(&self, control: Arc<ClockControl>) {
        let _ = control;
    }

    /// Outward actions at realize.
    ///
    /// # Errors
    ///
    /// As the action.
    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        let _ = ctx;
        Ok(())
    }
}

/// The half of a [`Block`] a [`Ctx`] reaches.
struct Hub {
    irqs: Mutex<Vec<Option<WireSource>>>,
    outs: Mutex<BTreeMap<u32, WireSource>>,
    bus: Mutex<Option<(Weak<AddressSpace>, RequesterId)>>,
    lazy: LazyLink,
    /// The peripheral's tick and next event, published lock-free: the
    /// scheduler asks for them while it holds a lock of its own.
    tick: AtomicU64,
    next: AtomicU64,
    /// The PAC guarding the block's writes, as the `pac` and `perid`
    /// properties name it.
    pac: Mutex<PacLink>,
}

/// The `pac` and `perid` properties, and the PAC they resolve to at bind.
#[derive(Debug, Default)]
struct PacLink {
    path: Option<String>,
    perid: Option<u32>,
    gate: Option<Weak<Shared<Pac>>>,
}

/// "No event" in [`Hub::next`].
const NO_EVENT: u64 = u64::MAX;

impl fmt::Debug for Hub {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Hub")
            .field("tick", &self.tick.load(Ordering::Relaxed))
            .finish_non_exhaustive()
    }
}

/// The shared half of a [`Block`].
#[derive(Debug)]
#[doc(hidden)]
pub struct Shared<P: Peripheral> {
    hub: Hub,
    /// The peripheral.
    pub p: P,
}

impl<P: Peripheral> Shared<P> {
    /// Run `f` with a fresh [`Ctx`], then drive what it changed.
    pub fn run<R>(&self, f: impl FnOnce(&P, &mut Ctx<'_>) -> R) -> R {
        let mut ctx = Ctx::new(&self.hub);
        let out = f(&self.p, &mut ctx);
        self.settle(ctx);
        out
    }

    /// Run `f` as an input that arrives from outside the address space — a
    /// host door or a sibling's call: the block is brought up to the present
    /// first, exactly as for a guest access, and the scheduler is told of
    /// the block's next event afterwards.
    pub fn input<R>(&self, f: impl FnOnce(&P, &mut Ctx<'_>) -> R) -> R {
        if P::LAZY {
            self.hub.lazy.sync(self.published_tick());
        }
        let out = self.run(f);
        if P::LAZY {
            self.hub.lazy.settle(self.published_next());
        }
        out
    }

    /// Publish where the peripheral stands and its next event, for the
    /// scheduler's lock-free reads. Called with no lock held.
    fn republish(&self) {
        if P::LAZY {
            self.hub.tick.store(self.p.tick(), Ordering::Relaxed);
            self.hub
                .next
                .store(self.p.next_event().unwrap_or(NO_EVENT), Ordering::Relaxed);
        }
    }

    fn published_tick(&self) -> u64 {
        self.hub.tick.load(Ordering::Relaxed)
    }

    fn published_next(&self) -> Option<u64> {
        match self.hub.next.load(Ordering::Relaxed) {
            NO_EVENT => None,
            at => Some(at),
        }
    }

    /// Drive the interrupts and the pins `ctx` asked for.
    fn settle(&self, mut ctx: Ctx<'_>) {
        self.republish();
        self.refresh_irq();
        let drives = core::mem::take(&mut ctx.drives);
        if !drives.is_empty() {
            let outs = self.hub.outs.lock().clone();
            for (line, level) in drives {
                if let Some(out) = outs.get(&line) {
                    out.set(level);
                }
            }
        }
    }

    /// Drive every interrupt line from [`Peripheral::irq`].
    pub fn refresh_irq(&self) {
        let levels = self.p.irq();
        let irqs = self.hub.irqs.lock().clone();
        for (n, irq) in irqs.iter().enumerate() {
            if let Some(irq) = irq {
                irq.set(Level::from_bool(levels >> n & 1 != 0));
            }
        }
    }

    fn read_word(&self, offset: u32, mask: u32, debug: bool) -> u32 {
        self.run(|p, ctx| p.read(ctx, offset, mask, debug))
    }

    /// Whether the PAC refuses a store of `len` bytes at `offset` of the
    /// register block (`window` `None`) or of a window: the peripheral is
    /// write-protected and the store touches a byte its chapter does not
    /// exempt. A refusal is reported to the PAC, which raises the
    /// peripheral's flag (DS60001507N §27.5.2.3).
    fn pac_refuses(&self, window: Option<usize>, offset: u64, len: usize) -> bool {
        let (gate, perid) = {
            let link = self.hub.pac.lock();
            let Some(gate) = link.gate.as_ref().and_then(Weak::upgrade) else {
                return false;
            };
            let perid = match window {
                None => link.perid,
                Some(w) => self.p.window_perid(w),
            };
            let Some(perid) = perid else {
                return false;
            };
            (gate, perid)
        };
        if !gate.p.protected(perid) {
            return false;
        }
        let mut done = 0;
        while done < len {
            let (word, _, mask) = decode(offset + done as u64, len - done);
            let exempt = match window {
                None => self.p.pac_exempt(word),
                Some(w) => self.p.window_pac_exempt(w, word),
            };
            if mask & !exempt != 0 {
                gate.run(|p, ctx| p.report(ctx, perid));
                return true;
            }
            done += (mask.count_ones() / 8) as usize;
        }
        false
    }

    fn write_word(&self, offset: u32, value: u32, mask: u32) {
        self.run(|p, ctx| p.write(ctx, offset, value, mask));
    }

    fn advance_to(&self, tick: u64) {
        for _ in 0..CHAIN_LIMIT {
            let mut ctx = Ctx::new(&self.hub);
            self.p.advance(&mut ctx, tick);
            let arrived =
                self.p.tick() >= tick && self.p.next_event().is_none_or(|next| next > tick);
            self.settle(ctx);
            if arrived {
                return;
            }
        }
    }

    /// Tell the scheduler the block's next event has moved, from a path that
    /// is not a bus access — a sibling's call, say.
    pub fn reschedule(&self) {
        self.republish();
        if P::LAZY {
            self.hub.lazy.settle(self.published_next());
        }
    }
}

/// Split an access of `len` bytes at `offset` into the word, the byte within
/// it and the lane mask.
fn decode(offset: u64, len: usize) -> (u32, usize, u32) {
    let aligned = (offset & !3) as u32;
    let at = (offset & 3) as usize;
    let len = len.min(4 - at);
    (aligned, at, lanes(at, len))
}

fn scatter(word: u32, at: usize, dst: &mut [u8]) {
    let bytes = word.to_le_bytes();
    for (i, b) in dst.iter_mut().enumerate() {
        *b = bytes.get(at + i).copied().unwrap_or(0);
    }
}

fn gather(at: usize, src: &[u8]) -> u32 {
    let mut bytes = [0u8; 4];
    for (i, b) in src.iter().enumerate() {
        if let Some(slot) = bytes.get_mut(at + i) {
            *slot = *b;
        }
    }
    u32::from_le_bytes(bytes)
}

/// The register block as the address space sees it.
struct Regs<P: Peripheral>(Arc<Shared<P>>);

impl<P: Peripheral> fmt::Debug for Regs<P> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_tuple("Regs").field(&self.0.p.class().name).finish()
    }
}

impl<P: Peripheral> Regs<P> {
    fn sync(&self, attrs: MemAttrs) {
        if P::LAZY && !attrs.debug {
            self.0.hub.lazy.sync(self.0.published_tick());
        }
    }

    fn settle(&self, attrs: MemAttrs) {
        if P::LAZY && !attrs.debug {
            self.0.hub.lazy.settle(self.0.published_next());
        }
    }
}

impl<P: Peripheral> MemOps for Regs<P> {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        self.sync(attrs);
        // An access wider than a word (a debugger's block read) is a run of
        // word accesses.
        let mut done = 0;
        while done < dst.len() {
            let (word, at, mask) = decode(offset + done as u64, dst.len() - done);
            let n = (mask.count_ones() / 8) as usize;
            let value = self.0.read_word(word, mask, attrs.debug);
            scatter(value, at, &mut dst[done..done + n]);
            done += n;
        }
        self.settle(attrs);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        // "PAC write protection does not apply to accesses through an
        // external debugger" (§27.4.8).
        if !attrs.debug && self.0.pac_refuses(None, offset, src.len()) {
            return Err(BusError::Protected);
        }
        self.sync(attrs);
        let mut done = 0;
        while done < src.len() {
            let (word, at, mask) = decode(offset + done as u64, src.len() - done);
            let n = (mask.count_ones() / 8) as usize;
            self.0
                .write_word(word, gather(at, &src[done..done + n]), mask);
            done += n;
        }
        self.settle(attrs);
        Ok(())
    }

    fn steady_read(&self, offset: u64, len: u64) -> bool {
        let (word, at, _) = decode(offset, len as usize);
        at as u64 + len <= 4 && self.0.p.steady(word)
    }
}

/// One of [`Peripheral::windows`] as the address space sees it.
struct Window<P: Peripheral> {
    shared: Arc<Shared<P>>,
    index: usize,
}

impl<P: Peripheral> fmt::Debug for Window<P> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Window")
            .field("index", &self.index)
            .finish()
    }
}

impl<P: Peripheral> MemOps for Window<P> {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let mut done = 0;
        while done < dst.len() {
            let (word, at, mask) = decode(offset + done as u64, dst.len() - done);
            let n = (mask.count_ones() / 8) as usize;
            let value = self
                .shared
                .run(|p, ctx| p.window_read(ctx, self.index, word, mask, attrs.debug));
            scatter(value, at, &mut dst[done..done + n]);
            done += n;
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !attrs.debug && self.shared.pac_refuses(Some(self.index), offset, src.len()) {
            return Err(BusError::Protected);
        }
        let mut done = 0;
        while done < src.len() {
            let (word, at, mask) = decode(offset + done as u64, src.len() - done);
            let n = (mask.count_ones() / 8) as usize;
            let value = gather(at, &src[done..done + n]);
            self.shared
                .run(|p, ctx| p.window_write(ctx, self.index, word, value, mask));
            done += n;
        }
        Ok(())
    }
}

/// One input pin of a block.
struct Input<P: Peripheral> {
    shared: Arc<Shared<P>>,
    fan: FanIn,
}

impl<P: Peripheral> WireSink for Input<P> {
    fn set_level(&self, src: WireId, line: u32, level: Level) {
        self.fan.set(src, level);
        let level = Level::from_bool(self.fan.any_high());
        if P::LAZY {
            self.shared
                .hub
                .lazy
                .sync_marked(self.shared.published_tick());
        }
        self.shared.run(|p, ctx| p.set_input(ctx, line, level));
        if P::LAZY {
            self.shared.hub.lazy.settle(self.shared.published_next());
        }
    }
}

/// A SAM D5x peripheral as a device.
pub struct Block<P: Peripheral> {
    shared: Arc<Shared<P>>,
    regs: RegionRef,
    windows: Vec<(&'static str, RegionRef)>,
    /// The input pins handed out by [`Device::sink`]. A net holds its sinks
    /// weakly ([`SinkPin`]'s contract), so the strong reference has to live
    /// here: without it every input pin was dropped the moment the machine
    /// wired it, and no level ever arrived.
    inputs: Mutex<Vec<Arc<dyn WireSink>>>,
}

impl<P: Peripheral> fmt::Debug for Block<P> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Block")
            .field("shared", &self.shared)
            .finish()
    }
}

impl<P: Peripheral> Block<P> {
    /// Wrap `p` with the register decode.
    #[must_use]
    pub fn new(p: P) -> Block<P> {
        let lines = p.irq_lines().len();
        let shared = Arc::new(Shared {
            hub: Hub {
                irqs: Mutex::with_rank(LockRank::WIRE, vec![None; lines]),
                outs: Mutex::with_rank(LockRank::WIRE, BTreeMap::new()),
                bus: Mutex::with_rank(LockRank::WIRE, None),
                lazy: LazyLink::new(),
                tick: AtomicU64::new(0),
                next: AtomicU64::new(NO_EVENT),
                pac: Mutex::with_rank(LockRank::WIRE, PacLink::default()),
            },
            p,
        });
        shared.p.attached(&shared);
        shared.republish();
        let regs: RegionRef = Arc::new(Region::io(
            shared.p.class().name,
            shared.p.size(),
            Arc::new(Regs(Arc::clone(&shared))) as Arc<dyn MemOps>,
        ));
        let windows = shared
            .p
            .windows()
            .iter()
            .enumerate()
            .map(|(index, (name, size))| {
                let region: RegionRef = Arc::new(Region::io(
                    *name,
                    *size,
                    Arc::new(Window {
                        shared: Arc::clone(&shared),
                        index,
                    }) as Arc<dyn MemOps>,
                ));
                (*name, region)
            })
            .collect();
        Block {
            shared,
            regs,
            windows,
            inputs: Mutex::with_rank(LockRank::WIRE, Vec::new()),
        }
    }

    /// The shared half.
    #[must_use]
    pub fn shared(&self) -> &Arc<Shared<P>> {
        &self.shared
    }

    /// The peripheral.
    #[must_use]
    pub fn peripheral(&self) -> &P {
        &self.shared.p
    }

    /// Point the block's bus master at `space`, as `bind` does from
    /// `space = mem`.
    pub fn attach_bus(&self, space: &Arc<AddressSpace>, requester: RequesterId) {
        *self.shared.hub.bus.lock() = Some((Arc::downgrade(space), requester));
    }

    /// A bus write of `value` to the `len`-byte register at `offset`, for a
    /// test.
    pub fn poke_n(&self, offset: u32, len: usize, value: u32) {
        let bytes = value.to_le_bytes();
        let _ = MemOps::write(
            &Regs(Arc::clone(&self.shared)),
            u64::from(offset),
            &bytes[..len],
            MemAttrs::DEFAULT,
        );
    }

    /// A bus read of the `len`-byte register at `offset`, for a test.
    #[must_use]
    pub fn peek_n(&self, offset: u32, len: usize) -> u32 {
        let mut b = [0u8; 4];
        let _ = MemOps::read(
            &Regs(Arc::clone(&self.shared)),
            u64::from(offset),
            &mut b[..len],
            MemAttrs::DEFAULT,
        );
        u32::from_le_bytes(b)
    }

    /// A 32-bit bus write, for a test.
    pub fn poke(&self, offset: u32, value: u32) {
        self.poke_n(offset, 4, value);
    }

    /// A 32-bit bus read, for a test.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        self.peek_n(offset, 4)
    }

    /// A debugger's read of the `len`-byte register at `offset`, for a test.
    #[must_use]
    pub fn debug_peek_n(&self, offset: u32, len: usize) -> u32 {
        let mut b = [0u8; 4];
        let _ = MemOps::read(
            &Regs(Arc::clone(&self.shared)),
            u64::from(offset),
            &mut b[..len],
            MemAttrs::DEBUG,
        );
        u32::from_le_bytes(b)
    }

    /// Put the block behind `pac` as peripheral `perid`, as the `pac` and
    /// `perid` properties do at bind, for a test.
    #[cfg(test)]
    pub(crate) fn attach_pac(&self, pac: &Arc<Shared<Pac>>, perid: Option<u32>) {
        *self.shared.hub.pac.lock() = PacLink {
            path: None,
            perid,
            gate: Some(Arc::downgrade(pac)),
        };
    }

    /// The interrupt lines, as [`Peripheral::irq`] has them.
    #[must_use]
    pub fn irq(&self) -> u32 {
        self.shared.p.irq()
    }
}

impl<P: Peripheral> Device for Block<P> {
    fn class(&self) -> &'static DeviceClass {
        self.shared.p.class()
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        self.shared.p.realize(ctx)
    }

    fn reset(&self, kind: ResetKind) {
        self.shared.p.reset(kind);
        // Outputs back to their reset levels too: a watchdog's `reset` line,
        // high when it fired, must fall with the reset it caused.
        self.shared.run(|p, ctx| p.announce(ctx));
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        self.shared.p.save(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.shared.p.load(r)?;
        self.shared.republish();
        self.shared.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.regs)),
            _ => self
                .windows
                .iter()
                .find(|(n, _)| *n == name)
                .map(|(_, r)| Arc::clone(r))
                .or_else(|| self.shared.p.region(name)),
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if let Some(n) = self.shared.p.irq_lines().iter().position(|p| *p == port) {
            self.shared.hub.irqs.lock()[n] = Some(source);
            self.shared.refresh_irq();
            return Ok(());
        }
        let Some(line) = self.shared.p.outputs().iter().position(|p| *p == port) else {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("`{}` has no output `{port}`", self.shared.p.class().name),
            });
        };
        self.shared.hub.outs.lock().insert(line as u32, source);
        Ok(())
    }

    fn announce(&self, port: &str) {
        if self.shared.p.irq_lines().contains(&port) {
            self.shared.refresh_irq();
        } else {
            self.shared.run(|p, ctx| p.announce(ctx));
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let line = self.shared.p.input(port)?;
        let sink: Arc<dyn WireSink> = Arc::new(Input {
            shared: Arc::clone(&self.shared),
            fan: FanIn::new(sources),
        });
        self.inputs.lock().push(Arc::clone(&sink));
        Some(SinkPin { sink, line })
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        self.shared.p.export(which)
    }

    fn is_lazy(&self) -> bool {
        P::LAZY
    }

    fn quiet_between_events(&self) -> bool {
        P::LAZY
    }

    fn current_tick(&self) -> u64 {
        self.shared.published_tick()
    }

    fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.shared.published_next()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        self.shared.hub.lazy.attach(handle);
    }

    fn attach_clock_control(&self, control: Arc<ClockControl>) {
        self.shared.p.attach_clock_control(control);
    }
}

impl<P: Peripheral> Instance for Block<P> {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        if let Some(space) = ctx.space() {
            self.attach_bus(space, ctx.requester());
        }
        let path = self.shared.hub.pac.lock().path.clone();
        if let Some(path) = path {
            let gate = ctx.export_as::<Shared<Pac>>(&path, PAC_PORT)?;
            self.shared.hub.pac.lock().gate = Some(Arc::downgrade(&gate));
        }
        self.shared.p.bind(ctx)
    }
}

/// The schema every class here starts from: the register region and the
/// interrupt lines `lines`.
#[must_use]
pub fn schema(class: &str, lines: &[&str]) -> ClassSchema {
    let mut s = ClassSchema::new(class)
        .region("")
        .region("regs")
        .prop(PropSchema::new("pac", ValueKind::Link))
        .prop(PropSchema::new("perid", ValueKind::Uint));
    for line in lines {
        s = s.port(*line, PortDir::Out);
    }
    s
}

/// Construct `P` from `props` through `make`, for a `DeviceClass` and a
/// binding alike.
///
/// # Errors
///
/// As `make`, or for a property nobody read.
pub fn build<P: Peripheral>(
    props: &Props,
    make: impl FnOnce(&mut crate::core::props::Reader<'_>, &Props) -> Result<P>,
) -> Result<Block<P>> {
    let mut r = props.reader();
    let p = make(&mut r, props)?;
    let path = r.optional_link("pac")?.map(|l| l.as_str().to_string());
    let perid = r.optional::<u64>("perid")?;
    r.finish()?;
    let perid = perid
        .map(|id| {
            u32::try_from(id)
                .ok()
                .filter(|id| *id < 128)
                .ok_or_else(|| Error::Config {
                    at: String::from("perid"),
                    message: format!("{id} is not a PAC peripheral identifier (0 to 127)"),
                })
        })
        .transpose()?;
    let block = Block::new(p);
    *block.shared.hub.pac.lock() = PacLink {
        path,
        perid,
        gate: None,
    };
    Ok(block)
}

/// Box a block, for [`DeviceClass::construct`].
///
/// # Errors
///
/// As [`build`].
pub fn boxed<P: Peripheral>(block: Result<Block<P>>) -> Result<Box<dyn Device>> {
    Ok(Box::new(block?))
}

/// Save `saved`, load it into `restored`, and check both hold the same state:
/// what every class's snapshot test does.
#[cfg(test)]
pub(crate) fn round_trip<P: Peripheral>(saved: &Block<P>, restored: &Block<P>) {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    let class = saved.class();
    let image = |dev: &Block<P>| {
        let mut shape = MachineShape::new();
        shape.add_device("dev", class.name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("dev", class.name, class.version).unwrap();
            dev.save(&mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    };
    let bytes = image(saved);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("dev", class.name, class.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();
    assert_eq!(
        image(restored),
        bytes,
        "the restored block saves the same bytes"
    );
}

/// A tick-counting test harness: a machine-free way to run a lazy block.
#[cfg(test)]
pub(crate) fn run_for<P: Peripheral>(block: &Block<P>, ticks: u64) {
    let to = block.current_tick() + ticks;
    loop {
        match block.next_event_tick() {
            Some(at) if at <= to => block.advance_to(at),
            _ => {
                block.advance_to(to);
                return;
            }
        }
    }
}

/// The handler behind an I/O region, for a test.
#[cfg(test)]
pub(crate) fn io_of(region: &RegionRef) -> Arc<dyn MemOps> {
    match region.kind() {
        crate::core::space::RegionKind::Io(ops) => Arc::clone(ops),
        other => panic!("not an I/O region: {other:?}"),
    }
}

/// A bus write of a word to `region` at `offset`, for a test.
#[cfg(test)]
pub(crate) fn region_poke(region: &RegionRef, offset: u32, value: u32) {
    io_of(region)
        .write(u64::from(offset), &value.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

/// A bus read of a word from `region` at `offset`, for a test.
#[cfg(test)]
pub(crate) fn region_peek(region: &RegionRef, offset: u32) -> u32 {
    let mut b = [0u8; 4];
    io_of(region)
        .read(u64::from(offset), &mut b, MemAttrs::DEFAULT)
        .unwrap();
    u32::from_le_bytes(b)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lanes_cover_the_bytes_an_access_touches() {
        assert_eq!(lanes(0, 4), u32::MAX);
        assert_eq!(lanes(0, 1), 0xff);
        assert_eq!(lanes(2, 1), 0x00ff_0000);
        assert_eq!(lanes(2, 2), 0xffff_0000);
        assert_eq!(decode(0x16, 1), (0x14, 2, 0x00ff_0000));
        assert_eq!(decode(0x18, 4), (0x18, 0, u32::MAX));
        assert_eq!(merge(0x1122_3344, 0x00aa_0000, 0x00ff_0000), 0x11aa_3344);
    }

    /// A wired input pin delivers. The machine holds a net's sinks weakly,
    /// so a block that handed out an `Input` it did not keep had every input
    /// dropped as soon as it was wired: here the PORT's EXTINT0 routing must
    /// reach the EIC through a real machine graph.
    #[test]
    fn a_wired_input_pin_receives_its_level() {
        let mut options = crate::machine::BuildOptions::new();
        for s in crate::dev::samd51::schemas()
            .into_iter()
            .chain(crate::machine::builtin::schemas())
        {
            options.classes.insert(s);
        }
        crate::dev::samd51::bind(&mut options.bindings).expect("bindings");
        crate::machine::builtin::bind(&mut options.bindings).expect("builtins");
        let mut registry = crate::core::Registry::new();
        crate::dev::samd51::register(&mut registry).expect("classes");
        crate::machine::builtin::register(&mut registry).expect("builtins");
        let text = concat!(
            "machine \"m\" {\n",
            "  space mem { width = 32 }\n",
            "  object port \"samd51.port\" { }\n",
            "  object eic \"samd51.eic\" { }\n",
            "  map mem 0x41008000 size 0x200 = port\n",
            "  map mem 0x40002800 size 0x400 = eic\n",
            "  wire port.extint0 -> eic.extint0\n",
            "}\n"
        );
        let m = crate::machine::build("t.machine", text, &registry, &options).expect("it builds");
        let mem = m.space("mem").expect("the space");
        let poke = |addr: u64, width: crate::core::value::Width, v: u64| {
            mem.write(addr, width, v, MemAttrs::DEFAULT)
                .expect("it answers");
        };
        use crate::core::value::Width;
        // EXTINT0 senses a rising edge; the EIC on.
        poke(0x4000_281c, Width::U32, 1);
        poke(0x4000_2800, Width::U8, 2);
        // PA00 on function A (EXTINT0) with its pull-up: the pad rises.
        poke(0x4100_8040, Width::U8, 5);
        poke(0x4100_8018, Width::U32, 1);
        let flags = mem
            .read(0x4000_2814, Width::U32, MemAttrs::DEBUG)
            .expect("it answers");
        assert_eq!(flags & 1, 1, "the rising edge reached the EIC");
    }
}
