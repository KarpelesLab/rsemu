//! The STM32H7 master DMA controller (`MDMA`, ST **RM0399** §14, the same
//! block as RM0433 §14 on the H743/H753).
//!
//! Sixteen channels, each moving data between any two addresses of the bus
//! it masters in **buffers** of `TLEN + 1` bytes, grouped into a **block** of
//! `BNDT` bytes, the block repeated `BRC` more times with the addresses
//! moved by `BRUR` between repeats, and the channel's whole configuration
//! reloaded from memory at `LAR` when that is done — a linked list.
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `GISR0` | one bit a channel: an enabled flag is up |
//! | `0x40 + 0x40 × x` | `CxISR` | `TEIF`, `CTCIF`, `BRTIF`, `BTIF`, `TCIF`; `CRQA` (16) |
//! | `… + 0x04` | `CxIFCR` | write one to clear each flag |
//! | `… + 0x08` | `CxESR` | `TEA`, `TED`, `TELD`, `TEMD`: what the last transfer error was |
//! | `… + 0x0c` | `CxCR` | `EN`, the five interrupt enables, `PL`, `BEX`/`HEX`/`WEX`, `SWRQ` |
//! | `… + 0x10` | `CxTCR` | sizes, increments, `TLEN`, `PKE`, `PAM`, `TRGM`, `SWRM`, `BWM` |
//! | `… + 0x14` | `CxBNDTR` | `BNDT`, `BRSUM`/`BRDUM`, `BRC` |
//! | `… + 0x18`, `0x1c` | `CxSAR`, `CxDAR` | the source and destination addresses, as they advance |
//! | `… + 0x20` | `CxBRUR` | `SUV`/`DUV`: the address update between repeated blocks |
//! | `… + 0x24` | `CxLAR` | the next linked-list node, or zero |
//! | `… + 0x28` | `CxTBR` | `TSEL`, the request the channel answers; `SBUS`/`DBUS` |
//! | `… + 0x30`, `0x34` | `CxMAR`, `CxMDR` | the mask address and data written at the end of each request |
//!
//! Offsets are `stm32h747xx.h`'s `MDMA_TypeDef`/`MDMA_Channel_TypeDef`
//! (cmsis-device-h7, Apache-2.0) and bit positions its `MDMA_C*_*`, checked
//! against RM0399 §14.5.
//!
//! # Requests and triggers
//!
//! A channel with `CxTCR.SWRM` clear answers the hardware request `TSEL`
//! names, one of the sixty-four input pins `req0`…`req63`. RM0399 §14's request
//! mapping numbers them: the DMA1/DMA2 streams' transfer-complete flags 0-15, the
//! LTDC's line interrupt 16, the JPEG codec's input-FIFO threshold and
//! not-full 17-18, its output-FIFO threshold and not-empty 19-20 and its end
//! of conversion 21, QUADSPI 22-23, DMA2D 24-26, and so on. Which peripheral
//! drives which pin is the board's to say with a `wire`, as with every
//! request matrix in this tree; a pin no board drives stays low. Several
//! drivers on one pin are a wired OR.
//!
//! **A request is a level.** A peripheral holds its pin high while a
//! transfer to or from it is good, and the transfer itself — an ordinary
//! access to the peripheral's register — is what makes it drop the pin. A
//! channel takes a request standing while it is idle as a *trigger* and
//! sets `CRQA`; with `SWRM` set it ignores its pin and `CxCR.SWRQ` is the
//! trigger instead (memory to memory).
//!
//! What one trigger moves is `TRGM`'s: a buffer (00), a block (01), the
//! repeated block (10) or the whole linked list (11). When that is done
//! `CRQA` falls, the mask data is written if `CxMAR` is not zero, and the
//! next trigger is waited for.
//!
//! # The flags
//!
//! `TCIF` at the end of each buffer, `BTIF` of each block, `BRTIF` of the
//! last repeat, `CTCIF` when the last node's last repeat is done and the
//! channel switches itself off — or when software clears `EN`, which aborts
//! a channel and is reported the same way. `TEIF` on a bus error, with
//! `CxESR` saying where (`TEA`, the address's low seven bits), which way
//! (`TED`) and whether it was a link-node load (`TELD`) or the mask write
//! (`TEMD`); the channel switches off. `CxIFCR` clears them, `CTEIF`
//! clearing `CxESR` with `TEIF`. `GISR0` has a channel's bit while one of
//! its flags is up with its enable set, and the one `irq` output (`MDMA_IRQn`
//! 122) is any of those.
//!
//! # The data
//!
//! A buffer reads `SSIZE` items from `SAR` and writes `DSIZE` items to
//! `DAR`, each address stepping by its `xINCOS` size up or down (`xINC`) or
//! not at all. With `PKE` set, or with both sizes equal, the bytes are
//! packed or unpacked in order, least significant first — byte reads into
//! word writes is four bytes a word. Otherwise each source item is one
//! destination item, by `PAM`: right-aligned and zero-padded (00), right
//! aligned and sign-extended (01) or left-aligned (10) when the destination
//! is wider; its low or high bytes when it is narrower. `BEX`, `HEX` and
//! `WEX` swap bytes in a half-word, half-words in a word and words in a
//! double-word on the way out. A buffer cut short by the end of a block
//! writes its last partial destination item zero-padded.
//!
//! # A transfer takes time
//!
//! The controller is **lazily advanced** on its clock domain, the AHB clock
//! on a board. A buffer costs one tick per item on its busier side — the
//! larger of its read and write counts — and a link-node load ten more;
//! the channels are served one buffer at a time, highest `PL` first and the
//! lower-numbered channel among equals. Its events are the end of the next
//! buffer of a channel a hardware request is driving, or with `TCIE` set,
//! and the end of the current block of a memory-to-memory one; a request
//! rising for an idle channel catches the controller up and sets the event
//! from there. Ticks with nothing to move are not banked.
//!
//! # What is not modelled
//!
//! `SBURST`/`DBURST`, `BWM` and the `SBUS`/`DBUS` port choice are stored and
//! change nothing: one space is mastered, and the TCMs are in it. `ASE` and
//! `BSE` (the address and block-size errors of a misaligned or
//! inconsistent configuration) are never raised: the configuration is used
//! as it is. A request that is a pulse rather than a level is not
//! distinguished.
//!
//! No emulator, driver or HAL source was consulted (ROADMAP.md §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{
    AccessConstraints, AddressSpace, MemAttrs, MemOps, MemResult, Region, RegionRef, RequesterId,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::realize::{BindCtx, Instance};
use crate::machine::validate::{self, ClassSchema, PortDir};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st.mdma";

/// The snapshot chunk version.
const STATE_VERSION: u32 = 1;

/// How many channels.
pub const CHANNELS: usize = 16;
/// How many hardware requests `TSEL` can name.
pub const REQUESTS: u32 = 64;
/// The register window: the block's 4 KiB, of which `0x440` decode.
pub const WINDOW: u64 = 0x1000;
/// The interrupt output, `MDMA_IRQn`.
pub const IRQ_PIN: &str = "irq";
/// The request inputs are `req0`…`req63`.
pub const REQ_PREFIX: &str = "req";

/// `GISR0`.
pub const GISR0: u64 = 0x00;
/// Channel 0's registers; channel `x` is `0x40 × x` further.
pub const CH0: u64 = 0x40;
/// The distance between two channels' registers.
pub const CH_STRIDE: u64 = 0x40;
/// Offsets within a channel's registers.
pub const ISR: u64 = 0x00;
/// `CxIFCR`.
pub const IFCR: u64 = 0x04;
/// `CxESR`.
pub const ESR: u64 = 0x08;
/// `CxCR`.
pub const CR: u64 = 0x0c;
/// `CxTCR`.
pub const TCR: u64 = 0x10;
/// `CxBNDTR`.
pub const BNDTR: u64 = 0x14;
/// `CxSAR`.
pub const SAR: u64 = 0x18;
/// `CxDAR`.
pub const DAR: u64 = 0x1c;
/// `CxBRUR`.
pub const BRUR: u64 = 0x20;
/// `CxLAR`.
pub const LAR: u64 = 0x24;
/// `CxTBR`.
pub const TBR: u64 = 0x28;
/// `CxMAR`.
pub const MAR: u64 = 0x30;
/// `CxMDR`.
pub const MDR: u64 = 0x34;

/// `CxISR.TEIF`.
pub const ISR_TEIF: u32 = 1 << 0;
/// `CxISR.CTCIF`: the channel's transfer is complete.
pub const ISR_CTCIF: u32 = 1 << 1;
/// `CxISR.BRTIF`: the repeated block is complete.
pub const ISR_BRTIF: u32 = 1 << 2;
/// `CxISR.BTIF`: a block is complete.
pub const ISR_BTIF: u32 = 1 << 3;
/// `CxISR.TCIF`: a buffer is complete.
pub const ISR_TCIF: u32 = 1 << 4;
/// `CxISR.CRQA`: a request is being served.
pub const ISR_CRQA: u32 = 1 << 16;
const ISR_FLAGS: u32 = 0x1f;

/// `CxCR.EN`.
pub const CR_EN: u32 = 1 << 0;
/// `CxCR.TEIE`; `CTCIE`, `BRTIE`, `BTIE`, `TCIE` follow, each one above its
/// flag.
pub const CR_TEIE: u32 = 1 << 1;
/// `CxCR.CTCIE`.
pub const CR_CTCIE: u32 = 1 << 2;
/// `CxCR.BRTIE`.
pub const CR_BRTIE: u32 = 1 << 3;
/// `CxCR.BTIE`.
pub const CR_BTIE: u32 = 1 << 4;
/// `CxCR.TCIE`.
pub const CR_TCIE: u32 = 1 << 5;
const CR_IE: u32 = 0x3e;
const CR_BEX: u32 = 1 << 12;
const CR_HEX: u32 = 1 << 13;
const CR_WEX: u32 = 1 << 14;
/// `CxCR.SWRQ`: a software request. Write-only.
pub const CR_SWRQ: u32 = 1 << 16;
const CR_MASK: u32 = 0x0000_70ff;

/// `CxTCR.SWRM`: requests come from `SWRQ`, not the pin.
pub const TCR_SWRM: u32 = 1 << 30;
const TCR_PKE: u32 = 1 << 25;
const BNDTR_MASK: u32 = 0xfffd_ffff;
const BNDTR_BRSUM: u32 = 1 << 18;
const BNDTR_BRDUM: u32 = 1 << 19;
const TBR_MASK: u32 = 0x0003_003f;

const ESR_TED: u32 = 1 << 7;
const ESR_TELD: u32 = 1 << 8;
const ESR_TEMD: u32 = 1 << 9;

/// Buffers one catch-up moves at most: the rest wait for the next.
const MAX_BUFFERS_PER_CALL: u32 = 4096;
/// The longest a controller with a channel moving goes without an event.
const MAX_EVENT_GAP: u64 = 1 << 16;
/// Ticks a link-node load costs.
const LINK_TICKS: u64 = 10;

const NO_EVENT: u64 = u64::MAX;

// ---------------------------------------------------------------------------
// state
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Channel {
    isr: u32,
    esr: u32,
    cr: u32,
    tcr: u32,
    bndtr: u32,
    sar: u32,
    dar: u32,
    brur: u32,
    lar: u32,
    tbr: u32,
    mar: u32,
    mdr: u32,
    /// `BNDT` as the block began: what a repeat reloads.
    reload: u32,
    /// `CRQA`: a trigger was taken and its transfer is not done.
    crqa: bool,
}

impl Channel {
    fn enabled(&self) -> bool {
        self.cr & CR_EN != 0
    }

    fn swrm(&self) -> bool {
        self.tcr & TCR_SWRM != 0
    }

    fn tsel(&self) -> usize {
        (self.tbr & 0x3f) as usize
    }

    fn pl(&self) -> u32 {
        (self.cr >> 6) & 3
    }

    fn trgm(&self) -> u32 {
        (self.tcr >> 28) & 3
    }

    fn bndt(&self) -> u32 {
        self.bndtr & 0x1ffff
    }

    fn tlen(&self) -> u32 {
        ((self.tcr >> 18) & 0x7f) + 1
    }

    fn ssize(&self) -> u32 {
        1 << ((self.tcr >> 4) & 3)
    }

    fn dsize(&self) -> u32 {
        1 << ((self.tcr >> 6) & 3)
    }

    /// `GISR0`'s bit for this channel.
    fn pending(&self) -> bool {
        self.isr & ((self.cr & CR_IE) >> 1) != 0
    }

    /// The bytes of the next buffer.
    fn next_len(&self) -> u32 {
        self.tlen().min(self.bndt())
    }

    /// Whether the bytes are moved in order rather than item for item.
    fn packed(&self) -> bool {
        self.tcr & TCR_PKE != 0 || self.ssize() == self.dsize()
    }

    /// What a buffer of `n` bytes costs.
    fn cost(&self, n: u32) -> u64 {
        let reads = n.div_ceil(self.ssize());
        let writes = if self.packed() {
            n.div_ceil(self.dsize())
        } else {
            reads
        };
        u64::from(reads.max(writes).max(1))
    }

    /// The step of the source (`dst` false) or destination address per
    /// item: `xINCOS`'s size, up, down or not at all.
    fn step(&self, dst: bool) -> i64 {
        let shift = if dst { 2 } else { 0 };
        let inc = (self.tcr >> shift) & 3;
        let os = 1i64 << ((self.tcr >> (8 + shift)) & 3);
        match inc {
            0b10 => os,
            0b11 => -os,
            _ => 0,
        }
    }
}

#[derive(Debug, Clone)]
struct State {
    ch: [Channel; CHANNELS],
    /// Ticks earned toward the next buffer.
    credit: u64,
    /// Bumped by every register write to a channel, so that a buffer planned
    /// before one is not committed after it. Derived.
    epoch: [u32; CHANNELS],
}

impl State {
    fn reset() -> State {
        State {
            ch: [Channel::default(); CHANNELS],
            credit: 0,
            epoch: [0; CHANNELS],
        }
    }

    fn gisr(&self) -> u32 {
        self.ch
            .iter()
            .enumerate()
            .fold(0, |acc, (i, c)| acc | (u32::from(c.pending()) << i))
    }
}

/// A buffer planned under the lock and moved without it.
#[derive(Debug, Clone, Copy)]
struct Plan {
    ch: usize,
    epoch: u32,
    c: Channel,
    n: u32,
}

/// How a buffer went.
#[derive(Debug, Clone, Copy)]
enum Outcome {
    Moved { sar: u32, dar: u32 },
    Fault { addr: u32, write: bool },
}

/// What committing a buffer leaves to do outside the lock.
#[derive(Debug, Clone, Copy, Default)]
struct After {
    /// Load the linked-list node at this address.
    link: Option<u32>,
    /// Write `CxMDR` to `CxMAR`.
    mask: Option<(u32, u32)>,
}

// ---------------------------------------------------------------------------
// the shared object
// ---------------------------------------------------------------------------

struct Shared {
    state: Mutex<State>,
    /// The request levels, one bit a pin.
    req: AtomicU64,
    irq: Mutex<Option<WireSource>>,
    irq_level: AtomicBool,
    bus: Mutex<Option<(Weak<AddressSpace>, RequesterId)>>,
    tick: AtomicU64,
    next_event: AtomicU64,
    /// A catch-up is moving buffers: a request rising now is seen by it.
    pumping: AtomicBool,
    lazy: LazyLink,
    gate: ClockGate,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        s.field("req", &self.req.load(Ordering::Relaxed));
        match self.state.try_lock() {
            Some(state) => s.field("state", &state.ch).finish_non_exhaustive(),
            None => s.field("state", &"<in use>").finish_non_exhaustive(),
        }
    }
}

impl Shared {
    fn new() -> Shared {
        Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            req: AtomicU64::new(0),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            irq_level: AtomicBool::new(false),
            bus: Mutex::with_rank(LockRank::LEAF, None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            pumping: AtomicBool::new(false),
            lazy: LazyLink::new(),
            gate: ClockGate::new(),
        }
    }

    fn bus(&self) -> Option<(Arc<AddressSpace>, RequesterId)> {
        let handle = self.bus.lock().clone()?;
        Some((handle.0.upgrade()?, handle.1))
    }

    fn requesting(&self, n: usize) -> bool {
        self.req.load(Ordering::Relaxed) & (1 << n) != 0
    }

    /// Whether channel `c` has work: a trigger taken, or one standing.
    fn eligible(&self, c: &Channel) -> bool {
        c.enabled() && (c.crqa || (!c.swrm() && self.requesting(c.tsel())))
    }

    /// The channel served next: highest `PL`, then the lowest number.
    fn pick(&self, st: &State) -> Option<usize> {
        let mut best: Option<usize> = None;
        for (i, c) in st.ch.iter().enumerate() {
            if self.eligible(c) && best.is_none_or(|b| c.pl() > st.ch[b].pl()) {
                best = Some(i);
            }
        }
        best
    }

    // -- time ------------------------------------------------------------------

    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            at => Some(at),
        }
    }

    /// Work out the next event for a controller at `tick`: see the module
    /// docs.
    fn republish(&self, st: &State) {
        let tick = self.tick.load(Ordering::Relaxed);
        let mut next = NO_EVENT;
        if self.gate.live() && self.bus.lock().is_some() {
            for c in st.ch.iter().filter(|c| self.eligible(c)) {
                let ticks = if c.swrm() && c.cr & CR_TCIE == 0 {
                    // Nothing outside watches its buffers: the block's end.
                    let (full, rest) = (c.bndt() / c.tlen(), c.bndt() % c.tlen());
                    let mut ticks = u64::from(full).saturating_mul(c.cost(c.tlen()));
                    if rest > 0 || full == 0 {
                        ticks = ticks.saturating_add(c.cost(rest));
                    }
                    ticks
                } else {
                    c.cost(c.next_len())
                };
                let gap = ticks.saturating_sub(st.credit).clamp(1, MAX_EVENT_GAP);
                next = next.min(tick.saturating_add(gap));
            }
        }
        self.next_event.store(next, Ordering::Relaxed);
        // A round's close may pass the controller by exactly when it has no
        // event: every buffer it moves is paid for by credit spent toward
        // one, so with none — no channel eligible, gated, or with no bus —
        // nothing of it moves until a register access, a request edge with a
        // channel waiting on it, a gate edge or a load works its event out
        // again, each of which comes through here.
        self.lazy.set_quiet(next == NO_EVENT);
    }

    fn advance_to(&self, tick: u64) {
        let from = self.tick.load(Ordering::Relaxed);
        if tick <= from {
            return;
        }
        self.tick.store(tick, Ordering::Relaxed);
        if self.gate.live() {
            self.pump(tick - from);
        }
        {
            let st = self.state.lock();
            self.republish(&st);
        }
        self.refresh_irq();
    }

    /// Spend `ticks` on buffers, highest priority first.
    fn pump(&self, ticks: u64) {
        let Some((bus, requester)) = self.bus() else {
            return;
        };
        let attrs = MemAttrs::DEFAULT.with_requester(requester);
        self.pumping.store(true, Ordering::Relaxed);
        {
            let mut st = self.state.lock();
            st.credit = st.credit.saturating_add(ticks);
        }
        for _ in 0..MAX_BUFFERS_PER_CALL {
            let plan = {
                let mut st = self.state.lock();
                let Some(ch) = self.pick(&st) else {
                    // Nothing to move: idle ticks are not banked.
                    st.credit = 0;
                    break;
                };
                let c = st.ch[ch];
                let n = c.next_len();
                let cost = c.cost(n);
                if st.credit < cost {
                    // Not started: a request that drops meanwhile is not
                    // taken as a trigger.
                    break;
                }
                st.credit -= cost;
                st.ch[ch].crqa = true;
                Plan {
                    ch,
                    epoch: st.epoch[ch],
                    c: st.ch[ch],
                    n,
                }
            };
            let outcome = move_buffer(&bus, attrs, &plan);
            let after = self.commit(&plan, outcome);
            self.after(&bus, attrs, plan.ch, after);
        }
        self.pumping.store(false, Ordering::Relaxed);
    }

    /// Account for a buffer that has moved (or faulted).
    fn commit(&self, plan: &Plan, outcome: Outcome) -> After {
        let mut st = self.state.lock();
        if st.epoch[plan.ch] != plan.epoch {
            // Reconfigured, or switched off, while it moved.
            return After::default();
        }
        let c = &mut st.ch[plan.ch];
        let (sar, dar) = match outcome {
            Outcome::Fault { addr, write } => {
                c.isr |= ISR_TEIF;
                c.esr = (addr & 0x7f) | if write { ESR_TED } else { 0 };
                c.cr &= !CR_EN;
                c.crqa = false;
                return After::default();
            }
            Outcome::Moved { sar, dar } => (sar, dar),
        };
        c.sar = sar;
        c.dar = dar;
        let bndt = c.bndt() - plan.n;
        c.bndtr = (c.bndtr & !0x1ffff) | bndt;
        c.isr |= ISR_TCIF;
        let trgm = c.trgm();
        let mut done = trgm == 0;
        let mut after = After::default();
        if bndt == 0 {
            c.isr |= ISR_BTIF;
            done |= trgm == 1;
            let brc = c.bndtr >> 20;
            if brc > 0 {
                let suv = c.brur & 0xffff;
                let duv = c.brur >> 16;
                c.sar = if c.bndtr & BNDTR_BRSUM != 0 {
                    c.sar.wrapping_sub(suv)
                } else {
                    c.sar.wrapping_add(suv)
                };
                c.dar = if c.bndtr & BNDTR_BRDUM != 0 {
                    c.dar.wrapping_sub(duv)
                } else {
                    c.dar.wrapping_add(duv)
                };
                c.bndtr = (c.bndtr & 0x000f_ffff & !0x1ffff) | ((brc - 1) << 20) | c.reload;
            } else {
                c.isr |= ISR_BRTIF;
                done |= trgm == 2;
                if c.lar != 0 {
                    after.link = Some(c.lar);
                } else {
                    c.isr |= ISR_CTCIF;
                    c.cr &= !CR_EN;
                    done = true;
                }
            }
        }
        if done {
            c.crqa = false;
            if c.mar != 0 {
                after.mask = Some((c.mar, c.mdr));
            }
        }
        after
    }

    /// The node load and the mask write a buffer left, with no lock held.
    fn after(&self, bus: &AddressSpace, attrs: MemAttrs, ch: usize, after: After) {
        if let Some((mar, mdr)) = after.mask
            && bus
                .write(u64::from(mar), Width::U32, u64::from(mdr), attrs)
                .is_err()
        {
            let mut st = self.state.lock();
            let c = &mut st.ch[ch];
            c.isr |= ISR_TEIF;
            c.esr = (mar & 0x7f) | ESR_TED | ESR_TEMD;
            c.cr &= !CR_EN;
            c.crqa = false;
        }
        let Some(lar) = after.link else { return };
        let mut node = [0u32; 10];
        let mut fault = None;
        for (i, word) in node.iter_mut().enumerate() {
            let at = lar.wrapping_add(4 * i as u32);
            match bus.read(u64::from(at), Width::U32, attrs) {
                Ok(v) => *word = v as u32,
                Err(_) => {
                    fault = Some(at);
                    break;
                }
            }
        }
        let mut st = self.state.lock();
        st.credit = st.credit.saturating_sub(LINK_TICKS);
        let c = &mut st.ch[ch];
        if let Some(at) = fault {
            c.isr |= ISR_TEIF;
            c.esr = (at & 0x7f) | ESR_TELD;
            c.cr &= !CR_EN;
            c.crqa = false;
            return;
        }
        // The node is the registers from `CxTCR` to `CxMDR`, the reserved
        // word between `CxTBR` and `CxMAR` included.
        c.tcr = node[0];
        c.bndtr = node[1] & BNDTR_MASK;
        c.sar = node[2];
        c.dar = node[3];
        c.brur = node[4];
        c.lar = node[5];
        c.tbr = node[6] & TBR_MASK;
        c.mar = node[8];
        c.mdr = node[9];
        c.reload = c.bndt();
    }

    // -- the interrupt ---------------------------------------------------------

    fn refresh_irq(&self) {
        let level = self.state.lock().gisr() != 0;
        if self.irq_level.swap(level, Ordering::Relaxed) == level {
            return;
        }
        let irq = self.irq.lock().clone();
        if let Some(irq) = irq {
            irq.set(Level::from_bool(level));
        }
    }

    fn force_irq(&self) {
        let level = self.state.lock().gisr() != 0;
        self.irq_level.store(level, Ordering::Relaxed);
        let irq = self.irq.lock().clone();
        if let Some(irq) = irq {
            irq.set(Level::from_bool(level));
        }
    }

    fn reset_state(&self) {
        {
            let mut st = self.state.lock();
            *st = State::reset();
            self.republish(&st);
        }
        self.refresh_irq();
    }

    // -- registers -------------------------------------------------------------

    fn read_register(&self, st: &State, offset: u64) -> u32 {
        if offset == GISR0 {
            return st.gisr();
        }
        let Some((ch, reg)) = decode(offset) else {
            return 0;
        };
        let c = &st.ch[ch];
        match reg {
            ISR => c.isr | if c.crqa { ISR_CRQA } else { 0 },
            ESR => c.esr,
            CR => c.cr,
            TCR => c.tcr,
            BNDTR => c.bndtr,
            SAR => c.sar,
            DAR => c.dar,
            BRUR => c.brur,
            LAR => c.lar,
            TBR => c.tbr,
            MAR => c.mar,
            MDR => c.mdr,
            _ => 0,
        }
    }

    fn write_register(&self, st: &mut State, offset: u64, value: u32) {
        let Some((ch, reg)) = decode(offset) else {
            return;
        };
        st.epoch[ch] = st.epoch[ch].wrapping_add(1);
        let c = &mut st.ch[ch];
        let on = c.enabled();
        match reg {
            IFCR => {
                c.isr &= !(value & ISR_FLAGS);
                if value & ISR_TEIF != 0 {
                    c.esr = 0;
                }
            }
            CR => {
                if on {
                    // Only the enables move while the channel runs.
                    c.cr = (c.cr & !(CR_EN | CR_IE)) | (value & (CR_EN | CR_IE));
                } else {
                    c.cr = value & CR_MASK;
                }
                match (on, c.enabled()) {
                    (false, true) => {
                        c.reload = c.bndt();
                        c.crqa = false;
                    }
                    (true, false) => {
                        // Switched off by software: the transfer is
                        // abandoned where it stands, and reported done.
                        c.crqa = false;
                        c.isr |= ISR_CTCIF;
                    }
                    _ => {}
                }
                if value & CR_SWRQ != 0 && c.enabled() && c.swrm() {
                    c.crqa = true;
                }
            }
            _ if on => {} // the configuration is read-only while enabled
            TCR => c.tcr = value,
            BNDTR => c.bndtr = value & BNDTR_MASK,
            SAR => c.sar = value,
            DAR => c.dar = value,
            BRUR => c.brur = value,
            LAR => c.lar = value,
            TBR => c.tbr = value & TBR_MASK,
            MAR => c.mar = value,
            MDR => c.mdr = value,
            _ => {}
        }
    }

    /// A request pin's level changed.
    fn request(&self, index: usize, high: bool) {
        let bit = 1u64 << index;
        let was = self.req.load(Ordering::Relaxed) & bit != 0;
        if high == was {
            return;
        }
        let waiting = high
            && !self.pumping.load(Ordering::Relaxed)
            && self
                .state
                .lock()
                .ch
                .iter()
                .any(|c| c.enabled() && !c.swrm() && !c.crqa && c.tsel() == index);
        if waiting {
            // The ticks before the rise were not this request's.
            self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
        }
        if high {
            self.req.fetch_or(bit, Ordering::Relaxed);
        } else {
            self.req.fetch_and(!bit, Ordering::Relaxed);
        }
        if waiting {
            {
                let st = self.state.lock();
                self.republish(&st);
            }
            if let Some(handle) = self.lazy.handle() {
                handle.event_moved();
            }
        }
    }
}

/// `(channel, register)` for an offset in a channel's block.
fn decode(offset: u64) -> Option<(usize, u64)> {
    if offset < CH0 {
        return None;
    }
    let ch = ((offset - CH0) / CH_STRIDE) as usize;
    (ch < CHANNELS).then_some((ch, (offset - CH0) % CH_STRIDE))
}

/// Swap bytes in each half-word, half-words in each word and words in the
/// double-word of an item of `size` bytes, as `BEX`, `HEX` and `WEX` ask.
fn exchange(mut v: u64, size: u32, cr: u32) -> u64 {
    if cr & CR_BEX != 0 && size >= 2 {
        v = ((v & 0x00ff_00ff_00ff_00ff) << 8) | ((v >> 8) & 0x00ff_00ff_00ff_00ff);
    }
    if cr & CR_HEX != 0 && size >= 4 {
        v = ((v & 0x0000_ffff_0000_ffff) << 16) | ((v >> 16) & 0x0000_ffff_0000_ffff);
    }
    if cr & CR_WEX != 0 && size >= 8 {
        v = v.rotate_left(32);
    }
    v
}

fn width(size: u32) -> Width {
    match size {
        1 => Width::U8,
        2 => Width::U16,
        4 => Width::U32,
        _ => Width::U64,
    }
}

/// Move one buffer, no lock held.
fn move_buffer(bus: &AddressSpace, attrs: MemAttrs, plan: &Plan) -> Outcome {
    let c = &plan.c;
    let (ss, ds) = (c.ssize(), c.dsize());
    let (sstep, dstep) = (c.step(false), c.step(true));
    let mut sar = c.sar;
    let mut dar = c.dar;
    let reads = plan.n.div_ceil(ss);
    // At most 128 bytes, eight to an item.
    let mut items = [0u64; 128];
    for item in items.iter_mut().take(reads as usize) {
        match bus.read(u64::from(sar), width(ss), attrs) {
            Ok(v) => *item = v,
            Err(_) => {
                return Outcome::Fault {
                    addr: sar,
                    write: false,
                };
            }
        }
        sar = (i64::from(sar) + sstep) as u32;
    }
    let mut put = |value: u64| -> Option<u32> {
        let at = dar;
        let value = exchange(value, ds, c.cr);
        match bus.write(u64::from(at), width(ds), value, attrs) {
            Ok(()) => {
                dar = (i64::from(dar) + dstep) as u32;
                None
            }
            Err(_) => Some(at),
        }
    };
    if c.packed() {
        let mut bytes = [0u8; 136];
        for (i, item) in items.iter().take(reads as usize).enumerate() {
            let at = i * ss as usize;
            bytes[at..at + ss as usize].copy_from_slice(&item.to_le_bytes()[..ss as usize]);
        }
        let n = plan.n as usize;
        bytes[n..].fill(0);
        for w in 0..plan.n.div_ceil(ds) as usize {
            let at = w * ds as usize;
            let mut word = [0u8; 8];
            word[..ds as usize].copy_from_slice(&bytes[at..at + ds as usize]);
            if let Some(addr) = put(u64::from_le_bytes(word)) {
                return Outcome::Fault { addr, write: true };
            }
        }
    } else {
        let pam = (c.tcr >> 26) & 3;
        for &v in items.iter().take(reads as usize) {
            let out = if ds > ss {
                let pad = (ds - ss) * 8;
                match pam {
                    0b01 => {
                        let bits = ss * 8;
                        (((v << (64 - bits)) as i64) >> (64 - bits)) as u64
                    }
                    0b10 => v << pad,
                    _ => v,
                }
            } else {
                let cut = (ss - ds) * 8;
                if pam == 0b10 { v >> cut } else { v }
            };
            let mask = if ds >= 8 {
                u64::MAX
            } else {
                (1u64 << (ds * 8)) - 1
            };
            if let Some(addr) = put(out & mask) {
                return Outcome::Fault { addr, write: true };
            }
        }
    }
    Outcome::Moved { sar, dar }
}

impl Gated for Shared {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        self.reset_state();
    }

    fn gate_enable(&self, high: bool) {
        if self.gate.clocked() == high {
            self.gate.set_enable(high);
            return;
        }
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
        self.gate.set_enable(high);
        {
            let mut st = self.state.lock();
            st.credit = 0;
            self.republish(&st);
        }
        if let Some(handle) = self.lazy.handle() {
            handle.event_moved();
        }
    }
}

// ---------------------------------------------------------------------------
// the MMIO face
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct Registers {
    shared: Arc<Shared>,
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = dst else {
            return Err(BusError::BadAccess);
        };
        let shared = &self.shared;
        if !shared.gate.live() {
            (*a, *b, *c, *d) = (0, 0, 0, 0);
            return Ok(());
        }
        // No read here has a side effect; a debugger's only does not catch
        // the controller up first.
        if !attrs.debug {
            shared.lazy.sync(shared.tick.load(Ordering::Relaxed));
        }
        let value = shared.read_register(&shared.state.lock(), offset & !3);
        if !attrs.debug {
            shared.lazy.settle(shared.next_event_tick());
        }
        [*a, *b, *c, *d] = value.to_le_bytes();
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // A debug write would start or stop a channel: refused.
            return Err(BusError::BadAccess);
        }
        let shared = &self.shared;
        if !shared.gate.live() {
            return Ok(());
        }
        shared.lazy.sync(shared.tick.load(Ordering::Relaxed));
        {
            let mut st = shared.state.lock();
            shared.write_register(&mut st, offset & !3, u32::from_le_bytes([*a, *b, *c, *d]));
            shared.republish(&st);
        }
        shared.refresh_irq();
        shared.lazy.settle(shared.next_event_tick());
        Ok(())
    }

    fn steady_read(&self, _offset: u64, len: u64) -> bool {
        // No read has a side effect. While a channel has work its counters
        // and addresses move with every catch-up, which need not be an event
        // of ours; while none has, only a write or a request changes them.
        len == 4 && {
            let st = self.shared.state.lock();
            !st.ch.iter().any(|c| self.shared.eligible(c))
        }
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

/// One request pin, with the wired OR of everything driving it.
#[derive(Debug)]
struct ReqPin {
    shared: Arc<Shared>,
    index: usize,
    drivers: FanIn,
}

impl WireSink for ReqPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.drivers.set(src, level);
        let high = self.drivers.resolve(Resolve::Or).is_high();
        self.shared.request(self.index, high);
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// The STM32H7 MDMA controller.
#[derive(Debug)]
pub struct Mdma {
    shared: Arc<Shared>,
    region: RegionRef,
    /// The request pins handed out: a net holds its sinks weakly.
    pins: Mutex<Vec<Arc<ReqPin>>>,
}

impl Default for Mdma {
    fn default() -> Mdma {
        Mdma::new_controller()
    }
}

impl Mdma {
    /// Validate `props` and build the controller.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property was given: the class takes none
    /// beyond the `clock` and `space` the machine layer reads.
    pub fn new(props: &Props) -> Result<Mdma> {
        props.reader().finish()?;
        Ok(Mdma::new_controller())
    }

    /// Build one directly — the route a test takes.
    #[must_use]
    pub fn new_controller() -> Mdma {
        let shared = Arc::new(Shared::new());
        let region = Arc::new(Region::io(
            "mdma",
            WINDOW,
            Arc::new(Registers {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        Mdma {
            shared,
            region,
            pins: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        }
    }

    /// Point the controller at the space it masters.
    pub fn attach_bus(&self, space: &Arc<AddressSpace>, requester: RequesterId) {
        *self.shared.bus.lock() = Some((Arc::downgrade(space), requester));
        let st = self.shared.state.lock();
        self.shared.republish(&st);
    }

    /// Drive request `n` directly — the route a test with no wire takes.
    pub fn set_request(&self, n: u32, level: Level) {
        if n < REQUESTS {
            self.shared.request(n as usize, level.is_high());
        }
    }

    /// Whether channel `ch` is enabled.
    #[must_use]
    pub fn is_enabled(&self, ch: usize) -> bool {
        ch < CHANNELS && self.shared.state.lock().ch[ch].enabled()
    }
}

impl Device for Mdma {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: `bind` takes the space and a `map` statement
        // places the registers.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.shared.reset_state();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let st = self.shared.state.lock().clone();
        for c in &st.ch {
            for v in [
                c.isr, c.esr, c.cr, c.tcr, c.bndtr, c.sar, c.dar, c.brur, c.lar, c.tbr, c.mar,
                c.mdr, c.reload,
            ] {
                w.write_u32(v)?;
            }
            w.write_bool(c.crqa)?;
        }
        w.write_u64(st.credit)?;
        w.write_u64(self.shared.tick.load(Ordering::Relaxed))
        // The request levels are not saved: a load is followed by every net
        // being announced again.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut st = State::reset();
        for c in &mut st.ch {
            let mut v = [0u32; 13];
            for x in &mut v {
                *x = r.read_u32()?;
            }
            *c = Channel {
                isr: v[0] & ISR_FLAGS,
                esr: v[1] & 0xfff,
                cr: v[2] & CR_MASK,
                tcr: v[3],
                bndtr: v[4] & BNDTR_MASK,
                sar: v[5],
                dar: v[6],
                brur: v[7],
                lar: v[8],
                tbr: v[9] & TBR_MASK,
                mar: v[10],
                mdr: v[11],
                reload: v[12] & 0x1ffff,
                crqa: r.read_bool()?,
            };
        }
        st.credit = r.read_u64()?;
        let tick = r.read_u64()?;
        self.shared.tick.store(tick, Ordering::Relaxed);
        {
            let mut held = self.shared.state.lock();
            *held = st;
            self.shared.republish(&held);
        }
        self.shared.force_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: format!("a `{CLASS_NAME}` drives one pin, `{IRQ_PIN}`"),
            });
        }
        *self.shared.irq.lock() = Some(source);
        self.shared.force_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN {
            self.shared.force_irq();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        if let Some(pin) = gate::sink(&self.shared, port, sources) {
            return Some(pin);
        }
        let index = validate::port_index(port, REQ_PREFIX, REQUESTS)? as usize;
        let pin = Arc::new(ReqPin {
            shared: Arc::clone(&self.shared),
            index,
            drivers: FanIn::new(sources),
        });
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line: 0 })
    }

    fn is_lazy(&self) -> bool {
        // A transfer takes bus time, and the scheduler owns time.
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

    /// Yes, while it has no event (#219). Between its events a channel
    /// moves buffers from one address to another as the credit pays for
    /// them, and a core reading that memory does not catch the controller
    /// up: passed by mid-transfer, the core would see the work as far as
    /// wherever the controller was last reached rather than as far as the
    /// last close took it. So `Shared::republish` turns the promise off
    /// (`LazyLink::set_quiet`) whenever an event is pending and back on when
    /// none is; while off the controller is caught up at every close, as a
    /// device that never declared.
    ///
    /// With no event, the three promises hold: no channel is eligible, so
    /// nothing moves, idle ticks are not banked and the IRQ level stands;
    /// and the event moves only by a register access through the link, a
    /// request edge a channel waits on or a gate edge (both of which catch
    /// up through `sync_marked` and call `event_moved`), or a load or
    /// reset, which the scheduler sees. A request edge no channel waits on
    /// changes no eligibility. `tests/stm32h753_quiet_devices.rs` reads a
    /// buffer while it moves and compares every round with a board that
    /// catches every device up.
    fn quiet_between_events(&self) -> bool {
        true
    }
}

/// The machine layer's half: the controller is a bus master.
impl Instance for Mdma {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let space = ctx.space().ok_or_else(|| Error::Config {
            at: String::from(ctx.path()),
            message: String::from(
                "the MDMA masters the bus it transfers across: add `space = mem` to the object \
                 that declares it",
            ),
        })?;
        self.attach_bus(space, ctx.requester());
        Ok(())
    }
}

/// The `st.mdma` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32H7 MDMA: sixteen channels of buffer, block, repeated-block and linked-list \
              transfers on peripheral or software requests, packing, the mask write, per-channel \
              flags and one interrupt (RM0399 §14)",
    properties: &[],
    construct: |props| Ok(Box::new(Mdma::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Mdma::new(props)?)))
}

/// What the validator should know about `st.mdma`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
        .port(IRQ_PIN, PortDir::Out)
        .port_bank(REQ_PREFIX, PortDir::In, REQUESTS);
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
