//! The BCM2835 DMA controller: sixteen channels that walk linked lists of
//! control blocks in memory, paced by the peripherals' data requests.
//!
//! # Register map
//!
//! Channels 0–14 sit `0x100` apart from bus address `0x7e007000`, with two
//! global registers at the top of the same page; channel 15 is on its own at
//! `0x7ee05000` (Peripherals §4.2, Table 4-1). So this device has two
//! regions: `""` (also `"regs"`), `0x1000` long, and `"ch15"`, `0x100` long.
//! Within one channel:
//!
//! | Offset | Name | Here |
//! | --- | --- | --- |
//! | `0x00` | `CS` | `ACTIVE` (RW), `END` and `INT` (write 1 to clear), `DREQ`, `PAUSED`, `DREQ_STOPS_DMA`, `ERROR` (read-only, computed), `PRIORITY`, `PANIC_PRIORITY`, `WAIT_FOR_OUTSTANDING_WRITES`, `DISDEBUG` (stored), `ABORT` and `RESET` (write 1, self-clearing) |
//! | `0x04` | `CONBLK_AD` | the control block to load next, or the one running; the low five bits are forced to zero |
//! | `0x08`–`0x18` | `TI`, `SOURCE_AD`, `DEST_AD`, `TXFR_LEN`, `STRIDE` | loaded from the control block, read-only, and updated as the transfer runs |
//! | `0x1c` | `NEXTCONBK` | loaded from the control block; a write replaces it (§4.2.1.2 says so, "only safe … when paused") |
//! | `0x20` | `DEBUG` | the three error flags, write 1 to clear; `LITE`, `VERSION` = 2 |
//!
//! and in the first region `0xfe0` `INT_STATUS` (bit *n* is channel *n*'s
//! `INT`, read-only here) and `0xff0` `ENABLE` (channels 0–14, reset all
//! set; a cleared bit holds its channel). Channel 15 is not in `ENABLE`
//! (bits 31:15 are reserved) and is always enabled.
//!
//! Accesses are 32-bit, as every register is.
//!
//! # Control blocks
//!
//! Eight words, 32-byte aligned (§4.2.1.1): `TI`, `SOURCE_AD`, `DEST_AD`,
//! `TXFR_LEN`, `STRIDE`, `NEXTCONBK` and two reserved words. Setting `ACTIVE`
//! with a non-zero `CONBLK_AD` loads the block there; at the end of its
//! transfer the channel sets `END`, sets `INT` if `TI.INTEN`, moves
//! `NEXTCONBK` into `CONBLK_AD` and loads that — or, if it is zero, clears
//! `ACTIVE` and stops. A control-block fetch that faults sets
//! `DEBUG.READ_ERROR`, clears `ACTIVE` and raises `INT` (§4.4).
//!
//! The public errata list carries a community report that `INTEN` only
//! interrupts on the last block of a chain. It is a report, not Broadcom's
//! text, and it contradicts §4.2.1.2's description of `INT` ("set when the
//! transfer for the CB ends and INTEN is set"); this model follows the
//! document.
//!
//! # What a transfer moves
//!
//! `TXFR_LEN` bytes, or in 2D mode (`TI.TDMODE`) `YLENGTH` rows of
//! `XLENGTH` bytes with the signed 16-bit `S_STRIDE`/`D_STRIDE` added to the
//! addresses after each row. "Y transfers each of length X" is taken
//! literally: `YLENGTH = 0` moves nothing. `TXFR_LEN` and the two addresses
//! read back the progress, as §4.2.1.2 says they do.
//!
//! Data moves in 32-bit beats. An address that does not increment (a
//! peripheral FIFO) is always accessed with a 32-bit access at its word
//! address; an incrementing one with bytes where it is unaligned or the last
//! beat is short — the "byte aligned transfers" §4.1 promises, packed rather
//! than widened. `SRC_IGNORE` suppresses the read and, with its zeroed write
//! strobes, the write as well (it exists to fill a cache this model does not
//! have); `DEST_IGNORE` performs the reads, with their side effects on a
//! FIFO, and drops the data. `SRC_WIDTH`/`DEST_WIDTH`, `BURST_LENGTH`,
//! `WAITS`, `WAIT_RESP`, `NO_WIDE_BURSTS` and the AXI priorities change how
//! the bus is used, not which bytes arrive, and are stored.
//!
//! The lite channels 7–14 (§4.5, and the errata for bits 7 and 11): no 2D
//! mode, no ignore modes, and a 16-bit length — the `TI` and `TXFR_LEN` bits
//! they lack are ignored. Channels 0–6 and 15 are full engines; the
//! document's channel tables stop at 14 and §4.3 groups 15 with channel 0
//! (both carry the external read FIFO), so 15 is taken to be full.
//!
//! A read that faults sets `DEBUG.READ_ERROR`, clears `ACTIVE` and raises
//! `INT` (§4.4). A write that faults is dropped: §4.4 describes error
//! handling for read responses only.
//!
//! # Bus addresses
//!
//! The engine is programmed with VideoCore bus addresses (§1.2.4, §4.1), and
//! the `space` it masters is the ARM physical one. [`bus_to_phys`] is the
//! translation §1.2.3 describes: the peripherals at bus `0x7e000000`–
//! `0x7effffff` are ARM physical `0x20000000` upwards, and SDRAM appears four
//! times, at bus `0x00000000`, `0x40000000`, `0x80000000` and `0xc0000000`,
//! the top two bits choosing how the access goes past the L2 cache (§1.2.3's
//! footnote) — so they are dropped.
//!
//! # Pacing
//!
//! `dreq0`–`dreq31` are the peripherals' request lines (§4.2.1.3's table:
//! 6/7 SPI, 11 e.MMC, 12/14 the UART, …). `TI.PERMAP` selects one, and with
//! `SRC_DREQ` or `DEST_DREQ` set the channel moves a beat only while it is
//! high: a peripheral that drops its request when its FIFO fills stops the
//! transfer at exactly that beat, and the transfer resumes when the line
//! rises. `DREQ 0` is "always on" and reads high whatever drives it. A
//! request line nothing in the machine drives also reads high, so a channel
//! paced on a peripheral the board does not model runs through rather than
//! hanging — `rcar.hpbdmac`'s convention.
//!
//! A request sink only records the level. It never starts work: the sink
//! runs inside the peripheral's wire delivery, usually inside one of this
//! engine's own accesses, and work started there would race the very drop
//! it is about to deliver. Work starts from this device's own register
//! writes and from its scheduler slot, where a level change made by an
//! earlier access is already visible.
//!
//! # Time, and why a chain cannot run forever
//!
//! A transfer takes no virtual time: no guest on this board measures DMA
//! bandwidth, and the peripherals' FIFOs, which are what software does
//! observe, are modelled through their request lines. But a kick is bounded.
//! A `NEXTCONBK` chain may legitimately be a cycle (a ring of buffers), so
//! one kick moves at most [`BLOCKS_PER_KICK`] control blocks and
//! [`BYTES_PER_KICK`] bytes per channel, and the channel carries on in the
//! next one. Kicks come from a write to `CS` and from the device's scheduler
//! slot (`clock = …` in the machine file), one per round — a function of
//! virtual time alone, so the split of a long chain over rounds is
//! deterministic. With no channel active the device reports itself idle and
//! costs nothing.
//!
//! # Interrupts
//!
//! `irq0`–`irq15`, one level per channel, high while its `INT` is set. The
//! Peripherals interrupt table (§7.5) leaves GPU IRQs 16–31 blank; which GPU
//! interrupt each channel's line reaches is the machine file's wiring.
//!
//! # Sources
//!
//! Broadcom, *BCM2835 ARM Peripherals*, chapter 4 (§4.1 overview, §4.2.1
//! register map and control block, §4.2.1.3 DREQ table, §4.3 bursts, §4.4
//! error handling, §4.5 lite engines) and §1.2 (address spaces); the public
//! BCM2835 errata list (lite engines' ignore bits, the `INTEN` report). No
//! driver, firmware or emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::sched::{Budget, Consumed};
use crate::core::space::{
    AccessConstraints, AddressSpace, MemAttrs, MemOps, MemResult, Region, RegionRef, RequesterId,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU32, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSink, WireSource};
use crate::machine::realize::{BindCtx, Instance};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "bcm2835.dma";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How many channels.
pub const CHANNELS: usize = 16;

/// The length of the main region: channels 0–14 and the global registers.
pub const REGS_LEN: u64 = 0x1000;

/// The length of channel 15's region.
pub const CH15_LEN: u64 = 0x100;

/// How many request inputs.
pub const DREQS: usize = 32;

/// The most control blocks one channel loads in one kick.
pub const BLOCKS_PER_KICK: u32 = 64;

/// The most bytes one channel moves in one kick.
pub const BYTES_PER_KICK: u64 = 1 << 20;

/// `INT_STATUS`, in the main region.
const INT_STATUS: u64 = 0xfe0;
/// `ENABLE`, in the main region.
const ENABLE: u64 = 0xff0;
/// `ENABLE`'s reset value and writable bits: channels 0–14.
const ENABLE_MASK: u32 = 0x7fff;

// -- per-channel offsets --------------------------------------------------------

const CS: u64 = 0x00;
const CONBLK_AD: u64 = 0x04;
const TI: u64 = 0x08;
const SOURCE_AD: u64 = 0x0c;
const DEST_AD: u64 = 0x10;
const TXFR_LEN: u64 = 0x14;
const STRIDE: u64 = 0x18;
const NEXTCONBK: u64 = 0x1c;
const DEBUG: u64 = 0x20;

// -- CS ---------------------------------------------------------------------------

const CS_ACTIVE: u32 = 1 << 0;
const CS_END: u32 = 1 << 1;
const CS_INT: u32 = 1 << 2;
const CS_DREQ: u32 = 1 << 3;
const CS_PAUSED: u32 = 1 << 4;
const CS_DREQ_STOPS_DMA: u32 = 1 << 5;
const CS_ERROR: u32 = 1 << 8;
const CS_ABORT: u32 = 1 << 30;
const CS_RESET: u32 = 1 << 31;
/// The bits a write stores: `ACTIVE`, the priorities,
/// `WAIT_FOR_OUTSTANDING_WRITES` and `DISDEBUG`.
const CS_STORED: u32 = CS_ACTIVE | 0x00ff_0000 | (1 << 28) | (1 << 29);

// -- TI ---------------------------------------------------------------------------

const TI_INTEN: u32 = 1 << 0;
const TI_TDMODE: u32 = 1 << 1;
const TI_DEST_INC: u32 = 1 << 4;
const TI_DEST_DREQ: u32 = 1 << 6;
const TI_DEST_IGNORE: u32 = 1 << 7;
const TI_SRC_INC: u32 = 1 << 8;
const TI_SRC_DREQ: u32 = 1 << 10;
const TI_SRC_IGNORE: u32 = 1 << 11;
const TI_PERMAP_SHIFT: u32 = 16;

// -- DEBUG ------------------------------------------------------------------------

const DEBUG_READ_ERROR: u32 = 1 << 2;
const DEBUG_ERRORS: u32 = 0x7;
const DEBUG_LITE: u32 = 1 << 28;
const DEBUG_VERSION: u32 = 2 << 25;

/// Whether channel `n` is a lite engine (§4.5): 7 to 14.
const fn is_lite(n: usize) -> bool {
    n >= 7 && n <= 14
}

/// Translate a VideoCore bus address into the ARM physical address it
/// reaches (§1.2.3): peripherals at bus `0x7exxxxxx` are physical
/// `0x20xxxxxx`; every other address is SDRAM through one of the four cache
/// aliases, which the top two bits select.
#[must_use]
pub const fn bus_to_phys(bus: u32) -> u32 {
    if bus & 0xff00_0000 == 0x7e00_0000 {
        0x2000_0000 | (bus & 0x00ff_ffff)
    } else {
        bus & 0x3fff_ffff
    }
}

/// One channel's registers and the progress of its transfer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Channel {
    /// The stored `CS` bits plus `END` and `INT`.
    cs: u32,
    conblk: u32,
    ti: u32,
    source: u32,
    dest: u32,
    /// `TXFR_LEN` as it reads: what is left.
    len: u32,
    stride: u32,
    next: u32,
    /// The `DEBUG` error flags.
    errors: u32,
    /// A control block is loaded and its transfer is under way.
    loaded: bool,
    /// The `XLENGTH` each row of a 2D transfer starts from.
    xlen: u32,
    /// Moved by every `CS` write that changes the transfer under a running
    /// kick (`RESET`, `ABORT`, a new block), so that kick's progress update
    /// is discarded rather than applied to the wrong transfer. Derived state:
    /// not saved.
    epoch: u32,
}

impl Channel {
    fn active(&self) -> bool {
        self.cs & CS_ACTIVE != 0
    }

    fn two_d(&self, lite: bool) -> bool {
        !lite && self.ti & TI_TDMODE != 0
    }

    fn permap(&self) -> usize {
        ((self.ti >> TI_PERMAP_SHIFT) & 0x1f) as usize
    }

    fn paced(&self) -> bool {
        self.ti & (TI_SRC_DREQ | TI_DEST_DREQ) != 0 && self.permap() != 0
    }

    /// Bytes left in the current row (or in the whole of a linear transfer).
    fn row_left(&self, lite: bool) -> u32 {
        if lite {
            self.len & 0xffff
        } else if self.two_d(lite) {
            if (self.len >> 16) & 0x3fff == 0 {
                0
            } else {
                self.len & 0xffff
            }
        } else {
            self.len & 0x3fff_ffff
        }
    }

    /// Load the eight words of a control block.
    fn load_block(&mut self, cb: [u32; 8]) {
        self.ti = cb[0];
        self.source = cb[1];
        self.dest = cb[2];
        self.len = cb[3];
        self.stride = cb[4];
        self.next = cb[5] & !0x1f;
        self.xlen = cb[3] & 0xffff;
        self.loaded = true;
    }

    /// The block's transfer is done: flags, then on to the next.
    fn finish_block(&mut self) {
        self.cs |= CS_END;
        if self.ti & TI_INTEN != 0 {
            self.cs |= CS_INT;
        }
        self.conblk = self.next;
        self.loaded = false;
        if self.conblk == 0 {
            self.cs &= !CS_ACTIVE;
        }
    }

    /// A read faulted (§4.4).
    fn read_error(&mut self) {
        self.errors |= DEBUG_READ_ERROR;
        self.cs &= !CS_ACTIVE;
        self.cs |= CS_INT;
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    ch: [Channel; CHANNELS],
    enable: u32,
}

impl State {
    fn new() -> State {
        State {
            ch: [Channel::default(); CHANNELS],
            enable: ENABLE_MASK,
        }
    }

    fn enabled(&self, n: usize) -> bool {
        n == 15 || self.enable & (1 << n) != 0
    }

    fn int_status(&self) -> u32 {
        (0..CHANNELS).fold(0, |acc, n| {
            acc | (u32::from(self.ch[n].cs & CS_INT != 0) << n)
        })
    }

    /// Whether any channel can make progress without a register write.
    fn busy(&self) -> bool {
        (0..CHANNELS).any(|n| self.ch[n].active() && self.enabled(n))
    }
}

/// One beat of data, described with the lock held and performed without it.
#[derive(Debug, Clone, Copy)]
struct Beat {
    src: u32,
    dst: u32,
    bytes: u32,
    ti: u32,
}

/// What a kick of one channel found to do next.
enum Step {
    /// Nothing more this kick.
    Stop,
    /// Fetch the control block at this bus address.
    Fetch(u32),
    /// Move one beat.
    Move(Beat),
}

struct Shared {
    state: Mutex<State>,
    /// The request levels, outside the state lock: a peripheral drives them
    /// from inside an access this engine made.
    dreq: AtomicU32,
    /// Which request inputs something is wired to.
    wired: AtomicU32,
    /// A kick is running; a nested one (a control block writing this
    /// device's own `CS`) returns at once and the running kick picks the
    /// change up.
    busy: AtomicBool,
    bus: Mutex<Option<Weak<AddressSpace>>>,
    requester: Mutex<RequesterId>,
    irqs: Mutex<[Option<WireSource>; CHANNELS]>,
    /// The levels last driven on the interrupt outputs.
    driven: Mutex<Option<u32>>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("dreq", &self.dreq.load(Ordering::Relaxed))
            .finish_non_exhaustive()
    }
}

/// Read a 32-bit word from the bus.
fn read32(space: &AddressSpace, addr: u32, attrs: MemAttrs) -> MemResult<u32> {
    space
        .read(u64::from(addr), Width::U32, attrs)
        .map(|v| v as u32)
}

impl Shared {
    /// Whether request line `n` is high. Line 0 always is, and so is a line
    /// nothing drives.
    fn requesting(&self, n: usize) -> bool {
        let bit = 1u32 << n;
        n == 0 || self.wired.load(Ordering::Acquire) & bit == 0 || {
            self.dreq.load(Ordering::Acquire) & bit != 0
        }
    }

    /// What channel `n` should do next, if anything.
    fn plan(&self, s: &State, n: usize) -> Step {
        let c = &s.ch[n];
        if !c.active() || !s.enabled(n) {
            return Step::Stop;
        }
        if !c.loaded {
            return Step::Fetch(c.conblk);
        }
        let lite = is_lite(n);
        let left = c.row_left(lite);
        if left == 0 {
            // Handled by `settle`, which never leaves a loaded block here.
            return Step::Stop;
        }
        if c.paced() && !self.requesting(c.permap()) {
            return Step::Stop;
        }
        // A beat ends at the next word boundary of an incrementing address,
        // so the rest of the transfer is word-aligned.
        let mut bytes = left.min(4);
        for (inc, addr) in [(TI_SRC_INC, c.source), (TI_DEST_INC, c.dest)] {
            if c.ti & inc != 0 && addr & 3 != 0 {
                bytes = bytes.min(4 - (addr & 3));
            }
        }
        let ti = if lite {
            c.ti & !(TI_SRC_IGNORE | TI_DEST_IGNORE | TI_TDMODE)
        } else {
            c.ti
        };
        Step::Move(Beat {
            src: c.source,
            dst: c.dest,
            bytes,
            ti,
        })
    }

    /// Perform one beat on the bus. `Err` only for a read that faulted; a
    /// retry propagates as `Err(BusError::Retry)`.
    fn perform(space: &AddressSpace, b: Beat, attrs: MemAttrs) -> MemResult {
        if b.ti & TI_SRC_IGNORE != 0 {
            // Zero write strobes: nothing lands.
            return Ok(());
        }
        let src = bus_to_phys(b.src);
        let mut data = [0u8; 4];
        if b.ti & TI_SRC_INC != 0 && (b.bytes < 4 || src & 3 != 0) {
            for (i, byte) in data.iter_mut().enumerate().take(b.bytes as usize) {
                *byte = space.read(u64::from(src) + i as u64, Width::U8, attrs)? as u8;
            }
        } else {
            data = read32(space, src & !3, attrs)?.to_le_bytes();
        }
        if b.ti & TI_DEST_IGNORE != 0 {
            return Ok(());
        }
        let dst = bus_to_phys(b.dst);
        let wrote = if b.ti & TI_DEST_INC != 0 && (b.bytes < 4 || dst & 3 != 0) {
            (0..b.bytes as usize).try_for_each(|i| {
                space.write(
                    u64::from(dst) + i as u64,
                    Width::U8,
                    u64::from(data[i]),
                    attrs,
                )
            })
        } else {
            space.write(
                u64::from(dst & !3),
                Width::U32,
                u64::from(u32::from_le_bytes(data)),
                attrs,
            )
        };
        match wrote {
            // A retry is the bus asking again, not a fault.
            Err(BusError::Retry) => Err(BusError::Retry),
            // A faulted write is dropped (see the module docs).
            _ => Ok(()),
        }
    }

    /// Advance channel `n` past a beat of `bytes` that completed.
    fn advance(c: &mut Channel, lite: bool, bytes: u32) {
        if c.ti & TI_SRC_INC != 0 {
            c.source = c.source.wrapping_add(bytes);
        }
        if c.ti & TI_DEST_INC != 0 {
            c.dest = c.dest.wrapping_add(bytes);
        }
        if lite {
            c.len = (c.len & 0xffff).saturating_sub(bytes);
        } else if c.two_d(lite) {
            let x = (c.len & 0xffff).saturating_sub(bytes);
            c.len = (c.len & 0xffff_0000) | x;
        } else {
            c.len = (c.len & 0x3fff_ffff).saturating_sub(bytes);
        }
    }

    /// Finish rows and blocks that have nothing left to move. Returns whether
    /// a block finished.
    fn settle(c: &mut Channel, lite: bool) -> bool {
        if !c.loaded {
            return false;
        }
        if c.two_d(lite) {
            loop {
                let y = (c.len >> 16) & 0x3fff;
                if y == 0 {
                    break;
                }
                if c.len & 0xffff != 0 {
                    return false;
                }
                // A row ended: the strides, then the next row.
                let (ss, ds) = (c.stride as u16 as i16, (c.stride >> 16) as u16 as i16);
                c.source = c.source.wrapping_add(i32::from(ss) as u32);
                c.dest = c.dest.wrapping_add(i32::from(ds) as u32);
                let y = y - 1;
                c.len = (y << 16) | if y == 0 { 0 } else { c.xlen };
            }
        } else if c.row_left(lite) != 0 {
            return false;
        }
        c.finish_block();
        true
    }

    /// Run every channel as far as its bounds allow. Called from a `CS`
    /// write and from the scheduler slot, never from a request sink.
    fn kick(&self) {
        if self.busy.swap(true, Ordering::AcqRel) {
            return;
        }
        let bus = self.bus.lock().as_ref().and_then(Weak::upgrade);
        let attrs = MemAttrs::DEFAULT.with_requester(*self.requester.lock());
        if let Some(space) = &bus {
            for n in 0..CHANNELS {
                self.kick_channel(space, attrs, n);
            }
        }
        self.busy.store(false, Ordering::Release);
        self.drive();
    }

    /// Run channel `n` until it stalls, stops or uses its kick's bounds.
    fn kick_channel(&self, space: &AddressSpace, attrs: MemAttrs, n: usize) {
        let lite = is_lite(n);
        let (mut blocks, mut bytes) = (0u32, 0u64);
        loop {
            let (step, epoch) = {
                let s = self.state.lock();
                (self.plan(&s, n), s.ch[n].epoch)
            };
            match step {
                Step::Stop => return,
                Step::Fetch(addr) => {
                    if blocks >= BLOCKS_PER_KICK {
                        return;
                    }
                    blocks += 1;
                    let base = bus_to_phys(addr);
                    let mut cb = [0u32; 8];
                    let mut fault = None;
                    for (i, w) in cb.iter_mut().enumerate() {
                        match read32(space, base.wrapping_add(4 * i as u32), attrs) {
                            Ok(v) => *w = v,
                            Err(e) => {
                                fault = Some(e);
                                break;
                            }
                        }
                    }
                    let mut s = self.state.lock();
                    let c = &mut s.ch[n];
                    if c.epoch != epoch || c.loaded {
                        continue;
                    }
                    match fault {
                        Some(BusError::Retry) => return,
                        Some(_) => c.read_error(),
                        None => {
                            c.load_block(cb);
                            Self::settle(c, lite);
                        }
                    }
                }
                Step::Move(beat) => {
                    if bytes >= BYTES_PER_KICK {
                        return;
                    }
                    bytes += u64::from(beat.bytes);
                    let result = Self::perform(space, beat, attrs);
                    let mut s = self.state.lock();
                    let c = &mut s.ch[n];
                    if c.epoch != epoch || !c.loaded {
                        continue;
                    }
                    match result {
                        Err(BusError::Retry) => return,
                        Err(_) => c.read_error(),
                        Ok(()) => {
                            Self::advance(c, lite, beat.bytes);
                            Self::settle(c, lite);
                        }
                    }
                }
            }
        }
    }

    /// Drive every interrupt output whose level changed.
    fn drive(&self) {
        let levels = self.state.lock().int_status();
        let changed = {
            let mut last = self.driven.lock();
            let changed = match *last {
                Some(prev) => prev ^ levels,
                None => u32::MAX,
            };
            *last = Some(levels);
            changed
        };
        if changed == 0 {
            return;
        }
        let outs = self.irqs.lock().clone();
        for (n, out) in outs.iter().enumerate() {
            if changed & (1 << n) != 0
                && let Some(out) = out
            {
                out.set(Level::from_bool(levels & (1 << n) != 0));
            }
        }
    }

    /// Read channel `n`'s register at `reg`.
    fn read_channel(&self, s: &State, n: usize, reg: u64) -> u32 {
        let c = &s.ch[n];
        let lite = is_lite(n);
        match reg {
            CS => {
                let dreq = !c.loaded || c.permap() == 0 || self.requesting(c.permap());
                let stalled = c.active() && c.loaded && c.paced() && !dreq;
                let paused = (!c.active() && c.loaded) || stalled || (c.active() && !s.enabled(n));
                (c.cs & (CS_STORED | CS_END | CS_INT))
                    | (u32::from(c.loaded && dreq) * CS_DREQ)
                    | (u32::from(paused) * CS_PAUSED)
                    | (u32::from(stalled) * CS_DREQ_STOPS_DMA)
                    | (u32::from(c.errors & DEBUG_ERRORS != 0) * CS_ERROR)
            }
            CONBLK_AD => c.conblk,
            TI => c.ti,
            SOURCE_AD => c.source,
            DEST_AD => c.dest,
            TXFR_LEN => {
                if lite {
                    c.len & 0xffff
                } else {
                    c.len & 0x3fff_ffff
                }
            }
            STRIDE if !lite => c.stride,
            NEXTCONBK => c.next,
            DEBUG => (u32::from(lite) * DEBUG_LITE) | DEBUG_VERSION | (c.errors & DEBUG_ERRORS),
            _ => 0,
        }
    }

    /// Write channel `n`'s register at `reg`. Returns whether to kick.
    fn write_channel(s: &mut State, n: usize, reg: u64, v: u32) -> bool {
        let c = &mut s.ch[n];
        match reg {
            CS => {
                if v & CS_RESET != 0 {
                    let epoch = c.epoch.wrapping_add(1);
                    *c = Channel {
                        epoch,
                        ..Channel::default()
                    };
                    return false;
                }
                if v & CS_ABORT != 0 && c.loaded {
                    // Drop this block and go on with the next (§4.2.1.2).
                    c.epoch = c.epoch.wrapping_add(1);
                    c.loaded = false;
                    c.conblk = c.next;
                    if c.conblk == 0 {
                        c.cs &= !CS_ACTIVE;
                    }
                }
                let cleared = c.cs & (CS_END | CS_INT) & !(v & (CS_END | CS_INT));
                c.cs = (v & CS_STORED) | cleared;
                if !c.loaded && c.active() && c.conblk == 0 {
                    // "The DMA will start if this bit is set and the
                    // CB_ADDR is non zero."
                    c.cs &= !CS_ACTIVE;
                }
                c.active()
            }
            CONBLK_AD => {
                c.conblk = v & !0x1f;
                false
            }
            NEXTCONBK => {
                c.next = v & !0x1f;
                false
            }
            DEBUG => {
                c.errors &= !(v & DEBUG_ERRORS);
                false
            }
            // TI through STRIDE are loaded from memory, not written.
            _ => false,
        }
    }
}

/// The main region: channels 0–14 and the global registers.
struct MainRegs(Arc<Shared>);

/// Channel 15's region.
struct Ch15Regs(Arc<Shared>);

impl fmt::Debug for MainRegs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("MainRegs")
    }
}

impl fmt::Debug for Ch15Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("Ch15Regs")
    }
}

fn word(src: &[u8]) -> Option<u32> {
    (src.len() == 4).then(|| u32::from_le_bytes([src[0], src[1], src[2], src[3]]))
}

impl MemOps for MainRegs {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 {
            return Err(BusError::BadAccess);
        }
        // No read has a side effect, so a debugger's read is the guest's.
        let v = {
            let s = self.0.state.lock();
            match offset & !3 {
                INT_STATUS => s.int_status(),
                ENABLE => s.enable,
                o if o < 0xf00 => self.0.read_channel(&s, (o / 0x100) as usize, o % 0x100),
                _ => 0,
            }
        };
        dst.copy_from_slice(&v.to_le_bytes());
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        let v = word(src).ok_or(BusError::BadAccess)?;
        let kick = {
            let mut s = self.0.state.lock();
            match offset & !3 {
                ENABLE => {
                    s.enable = v & ENABLE_MASK;
                    true
                }
                // INT_STATUS mirrors the channels' INT flags, which are
                // cleared through each channel's CS.
                INT_STATUS => false,
                o if o < 0xf00 => Shared::write_channel(&mut s, (o / 0x100) as usize, o % 0x100, v),
                _ => false,
            }
        };
        if kick {
            self.0.kick();
        } else {
            self.0.drive();
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

impl MemOps for Ch15Regs {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 {
            return Err(BusError::BadAccess);
        }
        let v = self.0.read_channel(&self.0.state.lock(), 15, offset & 0xfc);
        dst.copy_from_slice(&v.to_le_bytes());
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        let v = word(src).ok_or(BusError::BadAccess)?;
        let kick = Shared::write_channel(&mut self.0.state.lock(), 15, offset & 0xfc, v);
        if kick {
            self.0.kick();
        } else {
            self.0.drive();
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

/// One request input.
struct DreqPin(Arc<Shared>);

impl fmt::Debug for DreqPin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("DreqPin")
    }
}

impl WireSink for DreqPin {
    fn set_level(&self, _src: WireId, line: u32, level: Level) {
        // Record, never act: see "Pacing" in the module docs.
        let bit = 1u32 << (line & 31);
        if level.is_high() {
            self.0.dreq.fetch_or(bit, Ordering::AcqRel);
        } else {
            self.0.dreq.fetch_and(!bit, Ordering::AcqRel);
        }
    }
}

/// The DMA controller.
#[derive(Debug)]
pub struct Dma {
    shared: Arc<Shared>,
    regs: RegionRef,
    ch15: RegionRef,
    pins: Mutex<Vec<Arc<DreqPin>>>,
}

impl Dma {
    /// Build one from machine-description properties. It takes none: the
    /// space it masters is the object's `space = …`, bound by the machine
    /// layer.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property was given.
    pub fn new(props: &Props) -> Result<Dma> {
        props.reader().finish()?;
        Ok(Dma::create())
    }

    /// Build one with nothing bound.
    #[must_use]
    pub fn create() -> Dma {
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::new()),
            dreq: AtomicU32::new(0),
            wired: AtomicU32::new(0),
            busy: AtomicBool::new(false),
            bus: Mutex::with_rank(LockRank::LEAF, None),
            requester: Mutex::with_rank(LockRank::LEAF, RequesterId::ANONYMOUS),
            irqs: Mutex::with_rank(LockRank::LEAF, [const { None }; CHANNELS]),
            driven: Mutex::with_rank(LockRank::LEAF, None),
        });
        let regs: RegionRef = Arc::new(Region::io(
            "bcm2835.dma",
            REGS_LEN,
            Arc::new(MainRegs(Arc::clone(&shared))) as Arc<dyn MemOps>,
        ));
        let ch15: RegionRef = Arc::new(Region::io(
            "bcm2835.dma.ch15",
            CH15_LEN,
            Arc::new(Ch15Regs(Arc::clone(&shared))) as Arc<dyn MemOps>,
        ));
        Dma {
            shared,
            regs,
            ch15,
            pins: Mutex::with_rank(LockRank::LEAF, Vec::new()),
        }
    }

    /// Give it the space it masters (what `bind` does from a machine file).
    pub fn attach_space(&self, space: &Arc<AddressSpace>) {
        *self.shared.bus.lock() = Some(Arc::downgrade(space));
    }

    /// Drive request line `n` from outside, as a test or a host would. The
    /// line counts as wired from then on.
    pub fn set_dreq(&self, n: usize, high: bool) {
        let bit = 1u32 << (n & 31);
        self.shared.wired.fetch_or(bit, Ordering::AcqRel);
        if high {
            self.shared.dreq.fetch_or(bit, Ordering::AcqRel);
        } else {
            self.shared.dreq.fetch_and(!bit, Ordering::AcqRel);
        }
    }

    /// Run the channels now, as the scheduler slot would.
    pub fn kick(&self) {
        self.shared.kick();
    }

    /// Whether channel `n`'s interrupt output is asserted.
    #[must_use]
    pub fn irq_asserted(&self, n: usize) -> bool {
        self.shared.state.lock().ch[n].cs & CS_INT != 0
    }
}

fn pin_number(port: &str, prefix: &str, count: usize) -> Option<usize> {
    let n: usize = port.strip_prefix(prefix)?.parse().ok()?;
    (n < count).then_some(n)
}

/// The `bcm2835.dma` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "BCM2835 DMA controller: 16 channels walking control-block chains, DREQ-paced",
    properties: &[],
    construct: |props| Ok(Box::new(Dma::new(props)?)),
};

impl Device for Dma {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.shared.state.lock() = State::new();
        self.shared.drive();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.regs)),
            "ch15" => Some(Arc::clone(&self.ch15)),
            _ => None,
        }
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        let n = pin_number(port, "dreq", DREQS)?;
        self.shared.wired.fetch_or(1 << n, Ordering::AcqRel);
        // A wired line reads its net, which idles low until its driver says
        // otherwise.
        self.shared.dreq.fetch_and(!(1 << n), Ordering::AcqRel);
        let pin = Arc::new(DreqPin(Arc::clone(&self.shared)));
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin {
            sink: pin,
            line: n as u32,
        })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let Some(n) = pin_number(port, "irq", CHANNELS) else {
            return Err(Error::Config {
                at: port.to_string(),
                message: String::from("the DMA controller drives `irq0`..`irq15`, one per channel"),
            });
        };
        self.shared.irqs.lock()[n] = Some(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        *self.shared.driven.lock() = None;
        self.shared.drive();
    }

    fn is_runnable(&self) -> bool {
        true
    }

    fn run(&self, budget: Budget) -> Consumed {
        self.shared.kick();
        Consumed::new(budget.ticks)
    }

    fn run_idle(&self) -> bool {
        // With no channel active, only a register write can start one.
        !self.shared.state.lock().busy()
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.shared.state.lock();
        w.write_u32(s.enable)?;
        for c in &s.ch {
            for v in [
                c.cs, c.conblk, c.ti, c.source, c.dest, c.len, c.stride, c.next, c.errors, c.xlen,
            ] {
                w.write_u32(v)?;
            }
            w.write_bool(c.loaded)?;
        }
        w.write_u32(self.shared.dreq.load(Ordering::Acquire))
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::new();
        s.enable = r.read_u32()? & ENABLE_MASK;
        for c in &mut s.ch {
            c.cs = r.read_u32()? & (CS_STORED | CS_END | CS_INT);
            c.conblk = r.read_u32()?;
            c.ti = r.read_u32()?;
            c.source = r.read_u32()?;
            c.dest = r.read_u32()?;
            c.len = r.read_u32()?;
            c.stride = r.read_u32()?;
            c.next = r.read_u32()?;
            c.errors = r.read_u32()? & DEBUG_ERRORS;
            c.xlen = r.read_u32()?;
            c.loaded = r.read_bool()?;
        }
        let dreq = r.read_u32()?;
        {
            let mut slot = self.shared.state.lock();
            // Whatever a kick in flight was doing is not this state's.
            for (new, old) in s.ch.iter_mut().zip(slot.ch.iter()) {
                new.epoch = old.epoch.wrapping_add(1);
            }
            *slot = s;
        }
        self.shared.dreq.store(dreq, Ordering::Release);
        *self.shared.driven.lock() = None;
        self.shared.drive();
        Ok(())
    }
}

impl Instance for Dma {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let space = ctx.space().ok_or_else(|| Error::Config {
            at: String::from(ctx.path()),
            message: String::from(
                "the DMA controller is a bus master and needs the space it moves data in \
                 (`space = mem`)",
            ),
        })?;
        self.attach_space(space);
        *self.shared.requester.lock() = ctx.requester();
        Ok(())
    }
}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Dma::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir};
    let mut s = ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
        .region("ch15");
    for n in 0..DREQS {
        s = s.port(alloc::format!("dreq{n}"), PortDir::In);
    }
    for n in 0..CHANNELS {
        s = s.port(alloc::format!("irq{n}"), PortDir::Out);
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::{RamStore, RegionKind};

    /// 64 KiB of RAM at physical zero, and a DMA mastering it.
    fn board() -> (Dma, Arc<AddressSpace>, Arc<RamStore>) {
        let ram = Arc::new(RamStore::new(0x1_0000));
        let space = Arc::new(AddressSpace::new("mem", 32));
        space
            .topology()
            .map(Region::ram("ram", Arc::clone(&ram)), 0)
            .unwrap();
        let d = Dma::create();
        d.attach_space(&space);
        (d, space, ram)
    }

    fn ops(region: &RegionRef) -> &Arc<dyn MemOps> {
        let RegionKind::Io(ops) = region.kind() else {
            unreachable!()
        };
        ops
    }

    fn w(d: &Dma, off: u64, v: u32) {
        ops(&d.regs)
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn r(d: &Dma, off: u64) -> u32 {
        let mut b = [0u8; 4];
        ops(&d.regs).read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    /// Write a control block at physical `at`.
    fn cb(ram: &RamStore, at: u64, words: [u32; 6]) {
        for (i, v) in words.iter().enumerate() {
            ram.write_at(at + 4 * i as u64, &v.to_le_bytes()).unwrap();
        }
    }

    /// Start channel `n` on the block at bus address `bus`.
    fn start(d: &Dma, n: u64, bus: u32) {
        w(d, n * 0x100 + CONBLK_AD, bus);
        w(d, n * 0x100 + CS, CS_ACTIVE);
    }

    #[test]
    fn bus_addresses_reach_the_arm_physical_map() {
        assert_eq!(bus_to_phys(0x7e20_1000), 0x2020_1000, "the PL011");
        assert_eq!(bus_to_phys(0xc000_1234), 0x0000_1234, "uncached SDRAM");
        assert_eq!(bus_to_phys(0x4000_1234), 0x0000_1234);
        assert_eq!(bus_to_phys(0x8000_1234), 0x0000_1234);
        assert_eq!(bus_to_phys(0x0000_1234), 0x0000_1234);
    }

    #[test]
    fn a_chain_copies_linear_then_2d_and_interrupts_at_its_end() {
        let (d, _space, ram) = board();
        ram.write_at(0x1000, b"0123456789abcdef").unwrap();
        // Block 1 (bus 0xc0000100): 10 bytes, linear, both addresses
        // incrementing, into 0x2000; then block 2.
        cb(
            &ram,
            0x100,
            [
                TI_SRC_INC | TI_DEST_INC,
                0xc000_1000,
                0xc000_2000,
                10,
                0,
                0xc000_0120,
            ],
        );
        // Block 2: 2D, three rows of 4 bytes, the source stepping 4 between
        // rows (so rows start 8 apart), the destination packed; INTEN.
        cb(
            &ram,
            0x120,
            [
                TI_SRC_INC | TI_DEST_INC | TI_TDMODE | TI_INTEN,
                0xc000_1000,
                0xc000_3000,
                (3 << 16) | 4,
                4,
                0,
            ],
        );
        start(&d, 0, 0xc000_0100);
        let mut out = [0u8; 12];
        ram.read_at(0x2000, &mut out[..10]).unwrap();
        assert_eq!(&out[..10], b"0123456789");
        ram.read_at(0x3000, &mut out).unwrap();
        assert_eq!(&out[..4], b"0123");
        assert_eq!(&out[4..8], b"89ab");
        assert_eq!(&out[8..12], &[0; 4], "the third row reads past the text");
        let cs = r(&d, CS);
        assert_eq!(cs & CS_ACTIVE, 0, "a zero NEXTCONBK stops the channel");
        assert_ne!(cs & CS_END, 0);
        assert_ne!(cs & CS_INT, 0);
        assert!(d.irq_asserted(0));
        assert_eq!(r(&d, INT_STATUS), 1);
        assert_eq!(r(&d, TXFR_LEN), 0);
        w(&d, CS, CS_INT | CS_END);
        assert!(!d.irq_asserted(0));
        assert_eq!(r(&d, CS) & (CS_INT | CS_END), 0);
    }

    #[test]
    fn a_paced_transfer_stops_with_its_request_and_resumes() {
        let (d, _space, ram) = board();
        ram.write_at(0x1000, &[1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12])
            .unwrap();
        // Into a "FIFO" at 0x4000 (not incrementing), paced on DREQ 6.
        cb(
            &ram,
            0x100,
            [
                TI_SRC_INC | TI_DEST_DREQ | (6 << TI_PERMAP_SHIFT) | TI_INTEN,
                0xc000_1000,
                0xc000_4000,
                12,
                0,
                0,
            ],
        );
        d.set_dreq(6, false);
        start(&d, 1, 0xc000_0100);
        let cs = r(&d, 0x100 + CS);
        assert_ne!(cs & CS_ACTIVE, 0);
        assert_ne!(cs & CS_DREQ_STOPS_DMA, 0, "waiting on its request");
        assert_eq!(cs & CS_DREQ, 0);
        assert_eq!(r(&d, 0x100 + TXFR_LEN), 12, "nothing moved");
        d.set_dreq(6, true);
        d.kick();
        assert_eq!(r(&d, 0x100 + TXFR_LEN), 0);
        let mut fifo = [0u8; 4];
        ram.read_at(0x4000, &mut fifo).unwrap();
        assert_eq!(fifo, [9, 10, 11, 12], "the last word written");
        assert!(d.irq_asserted(1));
    }

    #[test]
    fn a_request_that_drops_mid_transfer_stops_it_at_that_beat() {
        // A sink that drops DREQ 7 once it has taken two words.
        #[derive(Debug)]
        struct Fifo {
            taken: AtomicU32,
            dma: Weak<Dma>,
        }
        impl MemOps for Fifo {
            fn read(&self, _o: u64, dst: &mut [u8], _a: MemAttrs) -> MemResult {
                dst.fill(0);
                Ok(())
            }
            fn write(&self, _o: u64, _src: &[u8], _a: MemAttrs) -> MemResult {
                if self.taken.fetch_add(1, Ordering::AcqRel) + 1 == 2
                    && let Some(d) = self.dma.upgrade()
                {
                    d.set_dreq(7, false);
                }
                Ok(())
            }
        }
        let (d, space, ram) = board();
        let d = Arc::new(d);
        let fifo = Arc::new(Fifo {
            taken: AtomicU32::new(0),
            dma: Arc::downgrade(&d),
        });
        space
            .topology()
            .map(
                Region::io("fifo", 4, Arc::clone(&fifo) as Arc<dyn MemOps>),
                0x2020_4004,
            )
            .unwrap();
        cb(
            &ram,
            0x100,
            [
                TI_SRC_INC | TI_DEST_DREQ | (7 << TI_PERMAP_SHIFT),
                0xc000_1000,
                0x7e20_4004,
                16,
                0,
                0,
            ],
        );
        d.set_dreq(7, true);
        start(&d, 2, 0xc000_0100);
        assert_eq!(fifo.taken.load(Ordering::Acquire), 2);
        assert_eq!(r(&d, 0x200 + TXFR_LEN), 8, "two words left");
        d.set_dreq(7, true);
        d.kick();
        assert_eq!(fifo.taken.load(Ordering::Acquire), 4);
        assert_eq!(r(&d, 0x200 + CS) & CS_ACTIVE, 0);
    }

    #[test]
    fn a_cyclic_chain_is_bounded_per_kick_and_keeps_going() {
        let (d, _space, ram) = board();
        // One block that links to itself.
        cb(
            &ram,
            0x100,
            [
                TI_SRC_INC | TI_DEST_INC,
                0xc000_1000,
                0xc000_2000,
                4,
                0,
                0xc000_0100,
            ],
        );
        start(&d, 0, 0xc000_0100);
        assert_ne!(r(&d, CS) & CS_ACTIVE, 0, "a ring never ends");
        assert!(!d.run_idle());
        d.kick();
        assert_ne!(r(&d, CS) & CS_ACTIVE, 0);
        // Stop it: abort with NEXTCONBK cleared.
        w(&d, NEXTCONBK, 0);
        w(&d, CS, CS_ABORT);
        assert_eq!(r(&d, CS) & CS_ACTIVE, 0);
        assert!(d.run_idle());
    }

    #[test]
    fn a_faulting_fetch_flags_a_read_error() {
        let (d, _space, _ram) = board();
        start(&d, 3, 0xc010_0000); // past the RAM
        let cs = r(&d, 0x300 + CS);
        assert_eq!(cs & CS_ACTIVE, 0);
        assert_ne!(cs & CS_ERROR, 0);
        assert_ne!(cs & CS_INT, 0);
        assert_eq!(r(&d, 0x300 + DEBUG) & DEBUG_READ_ERROR, DEBUG_READ_ERROR);
        w(&d, 0x300 + DEBUG, DEBUG_READ_ERROR);
        assert_eq!(r(&d, 0x300 + CS) & CS_ERROR, 0);
    }

    #[test]
    fn lite_channels_say_so_and_ignore_2d() {
        let (d, _space, ram) = board();
        assert_ne!(r(&d, 0x700 + DEBUG) & DEBUG_LITE, 0);
        assert_eq!(r(&d, DEBUG) & DEBUG_LITE, 0);
        assert_eq!(r(&d, DEBUG) & (7 << 25), DEBUG_VERSION);
        ram.write_at(0x1000, b"abcdefgh").unwrap();
        // TDMODE is ignored: a linear 8-byte copy whatever YLENGTH says.
        cb(
            &ram,
            0x100,
            [
                TI_SRC_INC | TI_DEST_INC | TI_TDMODE,
                0xc000_1000,
                0xc000_2000,
                (5 << 16) | 8,
                0,
                0,
            ],
        );
        start(&d, 8, 0xc000_0100);
        let mut out = [0u8; 8];
        ram.read_at(0x2000, &mut out).unwrap();
        assert_eq!(&out, b"abcdefgh");
    }

    #[test]
    fn a_disabled_channel_holds_until_enabled() {
        let (d, _space, ram) = board();
        ram.write_at(0x1000, b"zz").unwrap();
        cb(
            &ram,
            0x100,
            [TI_SRC_INC | TI_DEST_INC, 0xc000_1000, 0xc000_2000, 2, 0, 0],
        );
        assert_eq!(r(&d, ENABLE), ENABLE_MASK);
        w(&d, ENABLE, ENABLE_MASK & !(1 << 4));
        start(&d, 4, 0xc000_0100);
        assert_eq!(r(&d, 0x400 + CONBLK_AD), 0xc000_0100);
        assert_ne!(r(&d, 0x400 + CS) & CS_ACTIVE, 0);
        w(&d, ENABLE, ENABLE_MASK);
        assert_eq!(r(&d, 0x400 + CS) & CS_ACTIVE, 0);
        let mut out = [0u8; 2];
        ram.read_at(0x2000, &mut out).unwrap();
        assert_eq!(&out, b"zz");
    }

    #[test]
    fn channel_15_has_its_own_window() {
        let (d, _space, ram) = board();
        ram.write_at(0x1000, b"15").unwrap();
        cb(
            &ram,
            0x100,
            [
                TI_SRC_INC | TI_DEST_INC | TI_INTEN,
                0xc000_1000,
                0xc000_2000,
                2,
                0,
                0,
            ],
        );
        let ch15 = ops(&d.ch15);
        ch15.write(CONBLK_AD, &0xc000_0100u32.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        ch15.write(CS, &CS_ACTIVE.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(r(&d, INT_STATUS), 1 << 15);
        let mut out = [0u8; 2];
        ram.read_at(0x2000, &mut out).unwrap();
        assert_eq!(&out, b"15");
    }

    #[test]
    fn a_debug_access_cannot_write() {
        let (d, _space, _ram) = board();
        assert!(
            ops(&d.regs)
                .write(CS, &1u32.to_le_bytes(), MemAttrs::DEFAULT.with_debug(true))
                .is_err()
        );
    }

    fn snapshot(d: &Dma) -> Vec<u8> {
        use crate::core::state::{MachineShape, StateWriter};
        let mut shape = MachineShape::new();
        shape.add_device("dma", CLASS_NAME).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut c = wr.chunk("dma", CLASS_NAME, STATE_VERSION).unwrap();
            d.save(&mut c).unwrap();
        }
        wr.to_vec().unwrap()
    }

    #[test]
    fn a_snapshot_round_trips_mid_transfer() {
        use crate::core::state::{Migrations, StateReader};
        let (d, _space, ram) = board();
        ram.write_at(0x1000, &[7; 8]).unwrap();
        cb(
            &ram,
            0x100,
            [
                TI_SRC_INC | TI_DEST_DREQ | (6 << TI_PERMAP_SHIFT),
                0xc000_1000,
                0xc000_4000,
                8,
                0,
                0,
            ],
        );
        d.set_dreq(6, false);
        start(&d, 5, 0xc000_0100);
        let bytes = snapshot(&d);
        let (other, _space2, ram2) = board();
        ram2.write_at(0x1000, &[7; 8]).unwrap();
        other.set_dreq(6, false);
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("dma", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        other.load(&mut chunk.reader()).unwrap();
        assert_eq!(snapshot(&other), bytes);
        other.set_dreq(6, true);
        other.kick();
        assert_eq!(r(&other, 0x500 + TXFR_LEN), 0, "it carries on after a load");
    }
}
