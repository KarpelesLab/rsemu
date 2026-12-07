//! The RP2350 QSPI memory interface and execute-in-place windows (`QMI`,
//! datasheet §12.14; `XIP_CTRL` and `XIP_AUX`, §4.4).
//!
//! One device, because the three register blocks and the address windows are
//! one mechanism: `XIP_CTRL` decides whether a window is writable, the QMI's
//! `ATRANSn` translate it, and direct mode takes the pins away from it.
//!
//! | Region | RP2350 address | What |
//! | --- | --- | --- |
//! | `regs` (or unnamed) | `0x400d0000` | the QMI registers, with the atomic aliases |
//! | `xip-ctrl` | `0x400c8000` | `XIP_CTRL`, with the atomic aliases |
//! | `xip-aux` | `0x50500000` | `XIP_AUX`: the stream FIFO and the direct-mode FIFOs again |
//! | `xip` | `0x10000000` | the translated window (the cached one on silicon) |
//! | `xip-nocache` | `0x14000000` | the same, bypassing the cache — identical here |
//! | `xip-maint` | `0x18000000` | cache maintenance: invalidate, clean and pin ([`xipcache`](super::xipcache)) |
//! | `xip-notrans` | `0x1c000000` | untranslated: `ATRANSn` are bypassed |
//! | `xip-direct` | — | chip select 0's array as plain read-only memory; see "Speed" |
//!
//! Each window is 64 MiB (a 26-bit space): chip select 0 in the first 16 MiB,
//! chip select 1 in the next 16, and the upper half reserved, where an access
//! faults.
//!
//! # The memories are on an SPI bus
//!
//! The QMI is a master on a named [`bus::spi`](crate::bus::spi) bus; the
//! flash ([`flash.spinor`](crate::dev::flash::spinor)) sits on chip select 0
//! and a board may put a [`psram.qspi`](crate::dev::psram) on chip select 1.
//!
//! **Direct mode really drives the bus.** Each `DIRECT_TX` entry is clocked
//! to whichever chip select `DIRECT_CSR` asserts, at the entry's width, and
//! the byte that came back is pushed to `DIRECT_RX` unless `NOPUSH`. That is
//! how the boot ROM leaves XIP, and how its and the SDK's flash helpers
//! identify, erase and program the part: the flash model's own rules decide
//! what those frames do, and the result is in the array the windows read.
//!
//! * A transfer takes no time: `BUSY` reads set only while the interface is
//!   stalled on a full RX FIFO, as the datasheet has it stall rather than
//!   drop. `CLKDIV` and `RXDELAY` are storage.
//! * Entries pushed with `EN` clear wait in the TX FIFO and go out when it
//!   is set, which the ROM relies on.
//! * The FIFOs are four entries deep (`TXLEVEL`/`RXLEVEL` are three bits; the
//!   datasheet does not state the depth).
//! * The bus has one chip select at a time. With both asserted, chip select
//!   0 wins.
//! * Because a transfer is instantaneous, `AUTO_CSxN` holds the chip select
//!   low for exactly the entries that were queued when the interface started
//!   shifting: entries pushed one at a time with `EN` set are one frame
//!   each, where on silicon a quick enough second push would extend the
//!   first. Queue a frame before setting `EN`, or use `ASSERT_CSxN` as the
//!   ROM and the SDK do.
//!
//! # A window read is the array, not a frame
//!
//! [`stm32.octospi`](crate::dev::stm32::octospi) serves its window by
//! clocking a whole read frame per access. This is the instruction-fetch
//! path of every firmware image, so a window read here goes straight to the
//! part's array through [`SpiSlave::memory`](crate::bus::spi::SpiSlave::memory)
//! — after checking what a frame would have depended on:
//!
//! * `DIRECT_CSR.EN` is clear. While direct mode is on, a window access is a
//!   bus fault, as on silicon.
//! * The window's `Mx_RFMT`/`Mx_RCMD` describe a read a serial memory
//!   honours: an 8-bit prefix that is one of `03h`, `0Bh`, `3Bh`, `BBh`,
//!   `6Bh`, `EBh`. Anything else reads all-ones, as an undriven bus would.
//!   A format with **no prefix** (continuous read) is accepted on trust.
//!
//! What is *not* checked: that the widths, suffix and dummy length match the
//! opcode, that the flash's `QE` bit allows a quad read, or that the part is
//! awake and idle. So the boot ROM's read-mode search locks onto the first
//! mode it tries (`EBh`, divisor 3) where a real board with `QE` clear would
//! fall back to `BBh`; either is a working configuration for the image.
//! Nothing is mapped on an empty chip select: it reads all-ones.
//!
//! A write to a window is dropped unless `XIP_CTRL.WRITABLE_Mx` is set — the
//! silicon downgrades it to a read — and then lands only in a part whose
//! array is writable (a PSRAM) with a write prefix of `02h` or `38h` in
//! `Mx_WCMD`. A flash never changes through a window.
//!
//! # Address translation (§12.14.4)
//!
//! Each 16 MiB chip-select window is four 4 MiB panes, one `ATRANSn` each:
//! the offset within the pane must be below `SIZE` 4 kB sectors or the access
//! faults, and `BASE` sectors are added, wrapping at 16 MiB. The part itself
//! ignores address bits above its size, so a 4 MiB flash repeats through the
//! window. `xip-notrans` skips all of it.
//!
//! # Speed
//!
//! A window is a device call per access: one reader lock, a translation and
//! a store read. That is every instruction fetch of every firmware image, and
//! it was most of what running from flash cost. So where it can the device
//! presents the flash **as plain memory**, which a processor reads through
//! its own caches without coming here at all — and it can exactly where a
//! read could not tell the difference.
//!
//! ## When a stretch of a window is plain memory
//!
//! Per 4 MiB pane of chip select 0, in the translated, uncached and
//! untranslated windows, when **all** of these hold (`Xip::layout`):
//!
//! * `DIRECT_CSR.EN` is clear — otherwise an access is a bus fault;
//! * there is an array on chip select 0 and `M0_RFMT`/`M0_RCMD` describe a
//!   read it answers — otherwise the read is all-ones;
//! * `XIP_CTRL` has not closed that window (`NO_UNCACHED_SEC`,
//!   `NO_UNTRANSLATED_SEC`);
//! * `CTR_ACC` is not counting (below);
//! * the pane's `ATRANSn` puts its first `SIZE` sectors on one stretch of
//!   the array. Identity is not required: a translated pane is mapped onto
//!   the array at its translated offset, which is how an image in a
//!   partition runs. What is mapped is that stretch and no more — past
//!   `SIZE`, where an access faults, and past the end of a part smaller than
//!   the stretch, where it repeats, the device still answers.
//!
//! The mapping never grants a write, so a store falls through to the window
//! and is dropped or lands in a PSRAM as before. Chip select 1 is always the
//! device's. A flash programmed or erased through direct mode needs nothing:
//! the mapping *is* the part's array, and no processor in the tree keeps a
//! copy of what it fetched from it.
//!
//! ## When it stops being
//!
//! At the register write that changes any of the conditions, **before the
//! next instruction**. A write handler cannot remap the space it was called
//! through ([`core::space`](crate::core::space), "A remap from a write
//! handler"), so the device is lazily advanced on a clock for one purpose:
//! the write marks the mapping stale and gives the device an event at once,
//! the processor that wrote stops at its next instruction boundary
//! (`TickCursor::settle`), the round ends there, and the scheduler calls
//! `advance_to` with nothing in flight, where the retopology is made. Going
//! the other way — direct mode switched off again — is the same mechanism,
//! so what is mapped is a function of the registers at every instruction
//! boundary, a snapshot does not carry it, and a restored machine works it
//! out again.
//!
//! That needs three things, and without any of them nothing is ever mapped
//! and every access is the device's, as it always was:
//!
//! * the object is given `space =` (the space the windows are mapped in) and
//!   `clock =` in the machine file;
//! * the scheduler ends a round at a device's new event
//!   ([`LazyHandle::ends_runs`]): the deterministic and parallel modes. Under
//!   `--accel` a round runs to its end whatever happens in it, so a stale
//!   mapping would be read for up to a round — a changed `ATRANS` among
//!   them — and the device does not map;
//! * the processor honours the stop. `cpu.arm.v7m` does. A board that drives
//!   this device from a core which does not ask (`TickCursor::settle`) must
//!   not give it a space.
//!
//! The other processor on a two-core board sees the change where the round
//! ends, as it sees everything else the first one does — under `parallel`
//! too, where it is in flight at the write and runs on to the round's
//! planned end through the mapping as it was. Firmware that rewrites the
//! translation does it with the other core parked in RAM
//! (`multicore_lockout`), which reads nothing through it.
//!
//! ## `CTR_ACC`
//!
//! Counting every access is the one effect a window read has, and it costs
//! the whole of the above. Firmware almost never looks: pico-sdk 2.2.0 and
//! the boot ROM define `CTR_ACC` and `CTR_HIT` and use them nowhere. So the
//! counter runs **from the first guest access to either register** — a write, which is how a measurement is
//! started (they are write-to-clear), or a read — until the device is reset:
//!
//! * before that it reads zero and no access is counted, by either path;
//! * from then on every window access is counted exactly, which makes every
//!   one the device's to answer: nothing is mapped while it counts.
//!
//! So a measurement — clear, run, read; or read, run, read and subtract — is
//! exact. What is not is the absolute value at the first look, which on
//! silicon is every cache access since reset and here is zero.
//!
//! ## `xip-direct`
//!
//! The older, unconditional form: chip select 0's array as read-only memory,
//! the size of the part, for a board to map over the start of `xip` itself.
//! It bypasses `ATRANS0..3`, the direct-mode fault, the read-format check and
//! the counter, and a store to it faults rather than being dropped, so it is
//! right only for an image at flash offset 0 that never reprograms the part.
//! No shipped machine uses it; give the object a space instead.
//!
//! # The XIP cache (§4.4.1)
//!
//! Its tag memory and the data memory of pinned lines are
//! [`xipcache::Cache`](super::xipcache::Cache): 2 ways × 1024 sets of 8-byte
//! lines, random eviction, the five maintenance operations.
//!
//! * **Cache-as-SRAM is exact.** A line pinned by a maintenance write (op
//!   7) anywhere in the 26-bit space answers cached reads and writes from
//!   its own 8 bytes — in direct mode too, since it never reaches the QMI
//!   — until it is invalidated; nothing unpinned answers in the upper half,
//!   where an access faults. That is how the boot ROM's `pin_xip_ram`
//!   makes `0x13ffc000` 16 kB of RAM for the USB bootloader, and how
//!   `flash_flush_cache` takes it away again. A line pinned over the flash
//!   takes its 4 MiB pane of the cached window off the plain-memory path
//!   (below) while it is there. Pinned lines are not reachable with the
//!   cache disabled for the access's security state (`EN_SECURE`,
//!   `EN_NONSECURE`; `POWER_DOWN` clears both), through the uncached
//!   windows, or above a read-only `WRITABLE_Mx` for a write. The tag
//!   memory survives a warm reset and a restart of the block, as the XIP
//!   memory domain does (§4.4.1.3), and is cleared at power-on.
//! * **`CTR_HIT` counts hits**, kept while `CTR_ACC` counts ("`CTR_ACC`"):
//!   every cached access then looks the line up, allocates on a miss and
//!   is a hit or not as the tags say, `SPLIT_WAYS` included. The tags are
//!   not kept while nobody counts — that would cost the plain-memory path —
//!   so a measurement starts from a cache that holds only its pinned lines,
//!   as after `flash_flush_cache`, rather than from whatever the program
//!   had touched before. Hits of a clean line are served from the array.
//! * **What the cache would hold is the array.** Flash changes only
//!   through direct mode, after which pico-sdk and the ROM flush; a model
//!   whose windows read the array cannot show a stale line, and does not
//!   try. A write through a writable window goes straight to the part.
//! * Maintenance is Secure-only unless `MAINT_NONSEC`: a Non-secure write
//!   to the window is a bus error. Reading the window returns zero (the
//!   datasheet does not say).
//!
//! # Not modelled
//!
//! * **Security of the windows.** Every window access is treated as
//!   Secure for `NO_UNCACHED_SEC` and `NO_UNTRANSLATED_SEC`, which fault
//!   their windows; the `NO_*_NONSEC` bits are storage.
//! * **Timing.** `Mx_TIMING` is storage. The stream (`STREAM_ADDR/CTR/FIFO`)
//!   is lazy: while `STREAM_CTR` is non-zero the FIFO reads as holding data
//!   and each pop fetches the next word through the translated window.
//!   `stream-dreq` (`DREQ_XIP_STREAM`) is high exactly then, so a DMA channel
//!   paced by it takes `STREAM_CTR` words; `qmitx-dreq` and `qmirx-dreq`
//!   (`DREQ_XIP_QMITX`/`QMIRX`) say the direct-mode TX FIFO has room and the
//!   RX FIFO holds an entry.
//!   `STREAM_ADDR` is taken as an address within the 26-bit XIP space.
//!
//! Sources: the RP2350 datasheet §12.14 and §4.4; pico-sdk
//! `hardware/regs/qmi.h`, `xip.h`, `xip_aux.h` and `hardware_flash/flash.c`
//! (BSD-3-Clause); pico-bootrom-rp2350 `varm_generic_flash.c` and
//! `native_generic_flash.c` (BSD-3-Clause) for the direct-mode sequences.
//! No emulator source of any licence was consulted.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::string::ToString;
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::spi::{ChipSelect, Lines, MemoryArray, SpiBus, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::sched::LazyHandle;
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{
    AccessConstraints, AddressSpace, Mapping, MappingId, MemAttrs, MemOps, MemResult, Perms,
    RamStore, Region, RegionRef, RequesterId,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU32, AtomicU64, LockRank, Mutex, Ordering, RwLock};
use crate::core::wire::{Level, WireSource};
use crate::dev::rp2::resetin::{RESTART_PIN, Strobed, Strobes};

/// The input POWMAN pulses when the XIP power domain is switched off
/// (`rp.powman`'s `xip-lost`): the cache's contents are lost.
pub const POWER_LOST_PIN: &str = "power-lost";
/// The [`Strobes`] index of [`POWER_LOST_PIN`]; `restart` is 0.
const STROBE_POWER_LOST: u32 = 1;
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::xipcache::{Cache, LINE, Outcome, Ways};
use crate::machine::{BindCtx, Instance};
use crate::machine::validate::{ClassSchema, PropSchema};

const CLASS_NAME: &str = "rp.qmi";
/// 4: the chunk ends with the cache's tags, its eviction generator, its
/// data memory and `CTR_HIT`.
const STATE_VERSION: u32 = 4;


/// How many bytes one XIP window decodes: a 26-bit space.
pub const WINDOW_BYTES: u64 = 0x0400_0000;
/// How much of it a chip select answers in.
const CS_BYTES: u64 = 0x0100_0000;
const PANE_BYTES: u64 = 0x0040_0000;
/// Depth of the direct-mode FIFOs.
const FIFO_DEPTH: usize = 4;

// -- QMI registers -----------------------------------------------------------

const DIRECT_CSR: u64 = 0x00;
const DIRECT_TX: u64 = 0x04;
const DIRECT_RX: u64 = 0x08;
/// `M0_TIMING`; the five per-window registers repeat at `M1_TIMING`.
const M0: u64 = 0x0c;
const ATRANS0: u64 = 0x34;
const ATRANS7: u64 = 0x50;

const CSR_EN: u32 = 1 << 0;
const CSR_BUSY: u32 = 1 << 1;
const CSR_ASSERT_SHIFT: u32 = 2;
const CSR_AUTO_SHIFT: u32 = 6;
const CSR_TXFULL: u32 = 1 << 10;
const CSR_TXEMPTY: u32 = 1 << 11;
const CSR_TXLEVEL_SHIFT: u32 = 12;
const CSR_RXEMPTY: u32 = 1 << 16;
const CSR_RXFULL: u32 = 1 << 17;
const CSR_RXLEVEL_SHIFT: u32 = 18;
/// The software-writable part of `DIRECT_CSR`.
const CSR_RW: u32 = 0xffc0_00cd;
const CSR_RESET: u32 = 0x0180_0000;

const TX_MASK: u32 = 0x001f_ffff;
const TX_NOPUSH: u32 = 1 << 20;
const TX_DWIDTH: u32 = 1 << 18;

/// The per-window registers, in offset order: masks and reset values.
const M_MASK: [u32; 5] = [0xf3ff_f7ff, 0x1007_d3ff, 0xffff, 0x1007_d3ff, 0xffff];
const M_RESET: [u32; 5] = [0x4000_0004, 0x1000, 0xa003, 0x1000, 0xa002];
const RFMT: usize = 1;
const RCMD: usize = 2;
const WFMT: usize = 3;
const WCMD: usize = 4;
/// `PREFIX_LEN` in `RFMT`/`WFMT`.
const FMT_PREFIX: u32 = 1 << 12;

const ATRANS_MASK: u32 = 0x07ff_0fff;

const fn atrans_reset(n: usize) -> u32 {
    0x0400_0000 | ((n as u32 & 3) << 10)
}

// -- XIP_CTRL registers ------------------------------------------------------

const CTRL: u64 = 0x00;
const STAT: u64 = 0x08;
const CTR_HIT: u64 = 0x0c;
const CTR_ACC: u64 = 0x10;
const STREAM_ADDR: u64 = 0x14;
const STREAM_CTR: u64 = 0x18;
const STREAM_FIFO: u64 = 0x1c;

const CTRL_MASK: u32 = 0xffb;
const CTRL_RESET: u32 = 0x83;
const CTRL_EN: u32 = 0b11;
const CTRL_EN_SECURE: u32 = 1 << 0;
const CTRL_EN_NONSECURE: u32 = 1 << 1;
const CTRL_MAINT_NONSEC: u32 = 1 << 8;
const CTRL_SPLIT_WAYS: u32 = 1 << 9;
const CTRL_POWER_DOWN: u32 = 1 << 3;
const CTRL_NO_UNCACHED_SEC: u32 = 1 << 4;
const CTRL_NO_UNTRANSLATED_SEC: u32 = 1 << 6;
const CTRL_WRITABLE_SHIFT: u32 = 10;
const STAT_FIFO_EMPTY: u32 = 1 << 1;
const STAT_FIFO_FULL: u32 = 1 << 2;
const STREAM_CTR_MASK: u32 = 0x003f_ffff;

// -- XIP_AUX registers -------------------------------------------------------

const AUX_STREAM: u64 = 0x0;
const AUX_DIRECT_TX: u64 = 0x4;
const AUX_DIRECT_RX: u64 = 0x8;

/// Whether a read format describes a read a serial memory answers.
fn read_honoured(rfmt: u32, rcmd: u32) -> bool {
    // Without a prefix the part is assumed to be in a continuous-read state
    // somebody put it in; there is nothing here to check that against.
    rfmt & FMT_PREFIX == 0 || matches!(rcmd as u8, 0x03 | 0x0b | 0x3b | 0xbb | 0x6b | 0xeb)
}

/// Whether a write format describes a write a serial RAM answers.
fn write_honoured(wfmt: u32, wcmd: u32) -> bool {
    wfmt & FMT_PREFIX != 0 && matches!(wcmd as u8, 0x02 | 0x38)
}

/// A window access the cache takes part in.
enum Access<'a> {
    Read(&'a mut [u8]),
    Write(&'a [u8]),
}

impl WindowOps {
    /// A cached-window access with the cache enabled: line by line, a
    /// pinned line is served from the data memory, and anything else goes
    /// on to the QMI (§4.4.1.3: "it behaves the same as a dirty line"). The
    /// tags are kept only while `CTR_HIT` is counting; see "The XIP cache".
    fn cached(
        &self,
        xip: &Xip,
        offset: u64,
        mut access: Access<'_>,
        ways: Ways,
        attrs: MemAttrs,
    ) -> MemResult {
        let len = match &access {
            Access::Read(dst) => dst.len(),
            Access::Write(src) => src.len(),
        };
        let writable = |at: u64| {
            at >= 2 * CS_BYTES
                || xip.ctrl & (1 << (CTRL_WRITABLE_SHIFT + (at / CS_BYTES) as u32)) != 0
        };
        let count = xip.counting && !attrs.debug;
        let mut done = 0;
        let mut first = true;
        while done < len {
            let at = offset + done as u64;
            let piece = ((LINE - at % LINE) as usize).min(len - done);
            let line = {
                let mut cache = self.shared.cache.lock();
                let line = if count {
                    let write = matches!(access, Access::Write(_)) && writable(at);
                    match cache.access(at, ways, write) {
                        Outcome::Hit(line) => {
                            if first {
                                self.shared.hits.fetch_add(1, Ordering::Relaxed);
                            }
                            line
                        }
                        Outcome::Allocated | Outcome::Demoted => None,
                    }
                } else {
                    cache.pinned_line(at, ways)
                };
                if let Some(line) = line {
                    match &mut access {
                        Access::Read(dst) => {
                            cache.read_line(line, at, &mut dst[done..done + piece]);
                        }
                        Access::Write(src) => {
                            if writable(at) {
                                cache.write_line(line, at, &src[done..done + piece]);
                            }
                        }
                    }
                }
                line
            };
            first = false;
            if line.is_none() {
                // To the QMI, which faults in direct mode and above the chip
                // selects.
                if !attrs.debug && xip.direct {
                    return Err(BusError::Protected);
                }
                match &mut access {
                    Access::Read(dst) => xip.read(self.window, at, &mut dst[done..done + piece])?,
                    Access::Write(src) => xip.write(self.window, at, &src[done..done + piece])?,
                }
            }
            done += piece;
        }
        Ok(())
    }

    /// A write to the maintenance window: the three low address bits are
    /// the operation, the data is ignored (§4.4.1.1). "By default, cache
    /// maintenance is Secure-only. Non-secure writes ... have no effect and
    /// return a bus error" unless `MAINT_NONSEC`.
    fn maintain(&self, offset: u64, attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            return Ok(());
        }
        if !attrs.secure && self.shared.xip.read().ctrl & CTRL_MAINT_NONSEC == 0 {
            return Err(BusError::Protected);
        }
        let panes = {
            let mut cache = self.shared.cache.lock();
            cache.maintain(offset % WINDOW_BYTES);
            cache.pinned_panes()
        };
        let changed = {
            let mut xip = self.shared.xip.write();
            core::mem::replace(&mut xip.pinned_panes, panes) != panes
        };
        if changed {
            // A line pinned over the flash: that pane of the cached window
            // is the cache's from the next instruction.
            self.shared.refresh_from(Some(attrs.requester));
        }
        Ok(())
    }
}

/// Which of the four windows an access came through.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Window {
    Cached,
    Uncached,
    Maintenance,
    Untranslated,
}

/// Everything a window access consults, behind a reader lock so that two
/// cores fetching from flash do not serialise on each other.
#[derive(Debug, Clone)]
struct Xip {
    /// `Mx_TIMING`, `RFMT`, `RCMD`, `WFMT`, `WCMD` for each chip select.
    m: [[u32; 5]; 2],
    atrans: [u32; 8],
    ctrl: u32,
    /// A copy of `DIRECT_CSR.EN`: the windows fault while it is set.
    direct: bool,
    /// Whether `CTR_ACC` is counting: set by the first guest access to
    /// `CTR_ACC` or `CTR_HIT`, cleared by a reset. See "Speed".
    counting: bool,
    /// One bit per 4 MiB pane of chip select 0 with a pinned cache line in
    /// it: the cached window there is the cache's, not the array's.
    pinned_panes: u8,
    /// The array on each chip select, resolved at realize.
    mem: [Option<MemoryArray>; 2],
}

/// The windows that can present the flash as plain memory, as indices into
/// [`WINDOWS`]: every one but the maintenance window.
const FAST_WINDOWS: [usize; 3] = [0, 1, 3];

/// What one 4 MiB pane of chip select 0 presents as plain memory from its
/// first byte: this many bytes of the array, from this offset in it. `None`
/// for a pane the device answers.
type Span = Option<(u64, u64)>;

/// A [`Span`] for each pane of each of [`FAST_WINDOWS`].
type Layout = [[Span; 4]; 3];

const NO_LAYOUT: Layout = [[None; 4]; 3];

impl Xip {
    fn reset(&mut self) {
        self.m = [M_RESET; 2];
        self.atrans = core::array::from_fn(atrans_reset);
        self.ctrl = CTRL_RESET;
        self.direct = false;
        self.counting = false;
    }

    /// Which stretches of the windows are, as the registers stand, **exactly**
    /// chip select 0's array: a read anywhere in one returns what
    /// [`Xip::read`] would, cannot fault, and has no effect.
    ///
    /// Every condition is one [`WindowOps::read`] or [`Xip::read`] tests on
    /// the way to the store, taken for a whole pane at once:
    ///
    /// * direct mode is off, or the read faults;
    /// * `CTR_ACC` is not counting, or the read is counted;
    /// * there is an array on chip select 0 and `M0_RFMT`/`M0_RCMD` describe
    ///   a read it answers, or the read is all-ones;
    /// * the window is not closed to Secure accesses by `XIP_CTRL`;
    /// * the pane's `ATRANSn` — none for the untranslated window — lands its
    ///   first `SIZE` sectors on one stretch of the array without wrapping
    ///   at 16 MiB. A part smaller than that stretch repeats; the first
    ///   repeat is the span and the device answers the rest. Past `SIZE` an
    ///   access faults, and the device answers that too.
    fn layout(&self) -> Layout {
        let mut layout = NO_LAYOUT;
        let Some(mem) = self.mem[0]
            .as_ref()
            .filter(|_| read_honoured(self.m[0][RFMT], self.m[0][RCMD]))
        else {
            return layout;
        };
        if self.direct || self.counting {
            return layout;
        }
        let len = mem.store.len();
        for (panes, which) in layout.iter_mut().zip(FAST_WINDOWS) {
            let window = WINDOWS[which].1;
            let blocked = match window {
                Window::Uncached => self.ctrl & CTRL_NO_UNCACHED_SEC != 0,
                Window::Untranslated => self.ctrl & CTRL_NO_UNTRANSLATED_SEC != 0,
                _ => false,
            };
            if blocked {
                continue;
            }
            for (pane, span) in panes.iter_mut().enumerate() {
                if window == Window::Cached && self.pinned_panes >> pane & 1 != 0 {
                    continue;
                }
                let (first, open) = if window == Window::Untranslated {
                    (pane as u64 * PANE_BYTES, PANE_BYTES)
                } else {
                    let atrans = self.atrans[pane];
                    let size = u64::from((atrans >> 16) & 0x7ff) << 12;
                    (u64::from(atrans & 0xfff) << 12, size.min(PANE_BYTES))
                };
                if len == 0 || first + open > CS_BYTES {
                    continue;
                }
                let at = first % len;
                let run = open.min(len - at);
                if run != 0 {
                    *span = Some((at, run));
                }
            }
        }
        layout
    }

    /// Which ways a cached access may use, or `None` with the cache disabled
    /// for its security state (`EN_SECURE`/`EN_NONSECURE`; `POWER_DOWN`
    /// clears both) — when even pinned lines are out of reach.
    fn ways(&self, attrs: MemAttrs) -> Option<Ways> {
        let enable = if attrs.secure { CTRL_EN_SECURE } else { CTRL_EN_NONSECURE };
        if self.ctrl & enable == 0 {
            return None;
        }
        Some(if self.ctrl & CTRL_SPLIT_WAYS == 0 {
            Ways::Both
        } else {
            Ways::Only(usize::from(!attrs.secure))
        })
    }

    /// Where a window offset lands: the chip select and the address the part
    /// would be sent.
    fn resolve(&self, window: Window, offset: u64) -> core::result::Result<(usize, u64), BusError> {
        let blocked = match window {
            Window::Uncached => self.ctrl & CTRL_NO_UNCACHED_SEC != 0,
            Window::Untranslated => self.ctrl & CTRL_NO_UNTRANSLATED_SEC != 0,
            _ => false,
        };
        if blocked {
            return Err(BusError::Protected);
        }
        if offset >= 2 * CS_BYTES {
            // The half of the 26-bit space that only pinned cache lines
            // would populate.
            return Err(BusError::Unassigned);
        }
        let cs = (offset / CS_BYTES) as usize;
        let va = offset % CS_BYTES;
        if window == Window::Untranslated {
            return Ok((cs, va));
        }
        let atrans = self.atrans[cs * 4 + (va / PANE_BYTES) as usize];
        let within = va % PANE_BYTES;
        let size = u64::from((atrans >> 16) & 0x7ff);
        if within >> 12 >= size {
            return Err(BusError::Unassigned);
        }
        let base = u64::from(atrans & 0xfff) << 12;
        Ok((cs, (within + base) % CS_BYTES))
    }

    /// Read `dst.len()` bytes that do not cross a 4 kB sector.
    fn read(&self, window: Window, offset: u64, dst: &mut [u8]) -> MemResult {
        let (cs, addr) = self.resolve(window, offset)?;
        let Some(mem) = self.mem[cs]
            .as_ref()
            .filter(|_| read_honoured(self.m[cs][RFMT], self.m[cs][RCMD]))
        else {
            dst.fill(0xff);
            return Ok(());
        };
        let len = mem.store.len();
        let at = addr % len;
        if at + dst.len() as u64 <= len {
            return mem.store.read_at(at, dst);
        }
        for (i, byte) in dst.iter_mut().enumerate() {
            *byte = mem.store.read_u8((at + i as u64) % len)?;
        }
        Ok(())
    }

    fn write(&self, window: Window, offset: u64, src: &[u8]) -> MemResult {
        // A write to a read-only window is downgraded to a read: it faults
        // where the read would and otherwise does nothing.
        let (cs, addr) = self.resolve(window, offset)?;
        if self.ctrl & (1 << (CTRL_WRITABLE_SHIFT + cs as u32)) == 0 {
            return Ok(());
        }
        let Some(mem) = self.mem[cs]
            .as_ref()
            .filter(|mem| mem.writable && write_honoured(self.m[cs][WFMT], self.m[cs][WCMD]))
        else {
            return Ok(());
        };
        let len = mem.store.len();
        for (i, byte) in src.iter().enumerate() {
            mem.store.write_u8((addr + i as u64) % len, *byte)?;
        }
        Ok(())
    }
}

/// Direct mode and the stream: what only register accesses touch.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Direct {
    /// The writable bits of `DIRECT_CSR`.
    csr: u32,
    tx: VecDeque<u32>,
    rx: VecDeque<u16>,
    stream_addr: u32,
    stream_ctr: u32,
}

impl Direct {
    fn reset() -> Direct {
        Direct {
            csr: CSR_RESET,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            stream_addr: 0,
            stream_ctr: 0,
        }
    }

    /// Shifting, or would be if the RX FIFO had room.
    fn busy(&self) -> bool {
        self.csr & CSR_EN != 0 && !self.tx.is_empty()
    }

    fn status(&self) -> u32 {
        let mut value = self.csr;
        if self.busy() {
            value |= CSR_BUSY;
        }
        if self.tx.is_empty() {
            value |= CSR_TXEMPTY;
        }
        if self.tx.len() >= FIFO_DEPTH {
            value |= CSR_TXFULL;
        }
        value |= (self.tx.len() as u32) << CSR_TXLEVEL_SHIFT;
        if self.rx.is_empty() {
            value |= CSR_RXEMPTY;
        }
        if self.rx.len() >= FIFO_DEPTH {
            value |= CSR_RXFULL;
        }
        value | ((self.rx.len() as u32) << CSR_RXLEVEL_SHIFT)
    }

    /// Which chip select the pins hold low. `ASSERT_CSxN` applies whatever
    /// `EN` says; `AUTO_CSxN` follows `BUSY`, or `shifting`.
    fn selected(&self, shifting: bool) -> Option<ChipSelect> {
        let mut lines = (self.csr >> CSR_ASSERT_SHIFT) & 3;
        if shifting || self.busy() {
            lines |= (self.csr >> CSR_AUTO_SHIFT) & 3;
        }
        match lines {
            0 => None,
            l if l & 1 != 0 => Some(ChipSelect(0)),
            _ => Some(ChipSelect(1)),
        }
    }
}

struct Shared {
    /// The `restart` input: the power-on state machine's stage for this
    /// block ([`Strobed`]).
    strobes: Strobes,
    bus: Arc<SpiBus>,
    xip: RwLock<Xip>,
    direct: Mutex<Direct>,
    /// `CTR_ACC`. Wider than the register so it saturates rather than wraps.
    accesses: AtomicU64,
    /// `CTR_HIT`, likewise.
    hits: AtomicU64,
    /// The cache's tag memory and the data memory of its pinned lines.
    cache: Mutex<Cache>,
    /// The plain-memory presentation of the windows; see "Speed".
    fast: Mutex<Fast>,
    /// Whether [`Fast::space`] is set, where a register write can ask
    /// without a lock.
    bound: AtomicBool,
    /// Set while what is mapped is not what the registers call for, because
    /// the change was made from inside an access and has to wait for the
    /// scheduler. Never serialized: it is cleared by the retopology it asks
    /// for, and a restored machine maps from its registers.
    stale: AtomicBool,
    /// The tick the change is owed at: the next one after the write that
    /// made it, where its writer stood.
    owed_at: AtomicU64,
    /// The tick of this device's clock domain it was last advanced to.
    tick: AtomicU64,
    /// The DMA requests, in [`DREQ_PINS`] order, where connected.
    dreqs: Mutex<[Option<WireSource>; 3]>,
    /// The levels last driven on them, one bit each; [`DREQS_UNDRIVEN`]
    /// before the first.
    dreq_levels: AtomicU32,
}

/// The three DMA requests (datasheet §12.6.4.1, `dreq.h`): `stream-dreq`
/// is `DREQ_XIP_STREAM` (49), high while the stream FIFO holds a word;
/// `qmitx-dreq` is `DREQ_XIP_QMITX` (50), high while `DIRECT_TX` has room;
/// `qmirx-dreq` is `DREQ_XIP_QMIRX` (51), high while `DIRECT_RX` holds an
/// entry.
pub const DREQ_PINS: [&str; 3] = ["stream-dreq", "qmitx-dreq", "qmirx-dreq"];
const DREQS_UNDRIVEN: u32 = !0;

/// The windows as plain memory: derived state, a function of the registers
/// and of what is on chip select 0, never serialized.
#[derive(Debug, Default)]
struct Fast {
    /// The space the windows are mapped in, from the machine layer. Weak:
    /// the space holds the windows, and a window holds this device.
    space: Option<Weak<AddressSpace>>,
    /// How the scheduler is told a change is owed.
    handle: Option<LazyHandle>,
    /// The windows of [`FAST_WINDOWS`], to find where the board put them.
    /// Weak: a window holds this device.
    windows: [Weak<Region>; 3],
    /// What is mapped now.
    layout: Layout,
    ids: [[Option<MappingId>; 4]; 3],
    /// The array `layout` is spans of, and a region of it to alias.
    store: Option<Arc<RamStore>>,
    array: Option<RegionRef>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Qmi");
        match self.direct.try_lock() {
            Some(direct) => s.field("direct", &*direct).finish(),
            None => s.field("direct", &"<in use>").finish(),
        }
    }
}

impl Shared {
    /// What the windows should present as plain memory, and of which array.
    ///
    /// Nothing unless a change can be made before the next instruction: the
    /// device has been given its space and a scheduler whose rounds end at a
    /// device's new event ([`LazyHandle::ends_runs`]).
    fn wanted(&self) -> (Layout, Option<Arc<RamStore>>) {
        let prompt = {
            let fast = self.fast.lock();
            fast.space.is_some() && fast.handle.as_ref().is_some_and(LazyHandle::ends_runs)
        };
        let xip = self.xip.read();
        let store = xip.mem[0].as_ref().map(|mem| Arc::clone(&mem.store));
        if prompt {
            (xip.layout(), store)
        } else {
            (NO_LAYOUT, store)
        }
    }

    /// Bring the mappings into line with the registers, now if the space
    /// can be retopologised from here and otherwise at the next instruction
    /// boundary. Called, with no lock held, after anything [`Xip::layout`]
    /// reads has changed.
    ///
    /// From inside a register write the space is held by that very access,
    /// so the change is owed instead: `stale` is set, the scheduler is told
    /// this device has an event, the processor whose write it was stops at
    /// its next instruction boundary (`TickCursor::settle`), and
    /// [`Device::advance_to`] runs this again with nothing in flight.
    fn refresh(&self) {
        self.refresh_from(None);
    }

    /// [`Shared::refresh`] for a register write by `writer`.
    ///
    /// The change is owed where the *writer* stands
    /// ([`LazyHandle::writer_tick`]), which is where the scheduler ends its
    /// round. The device's own tick is where the round began, and on a board
    /// whose processors share a crystal an event there is one the writer has
    /// already passed and does not stop for: the boot ROM's four `ATRANS`
    /// writes for an image in a partition then ran on, with the first pane
    /// still the untranslated one, to the vector table it launches the image
    /// through — which it read from the start of the flash, where the
    /// partition table is.
    fn refresh_from(&self, writer: Option<RequesterId>) {
        if !self.bound.load(Ordering::Relaxed) {
            return;
        }
        let (layout, store) = self.wanted();
        let (space, handle, current) = {
            let fast = self.fast.lock();
            let same = fast.layout == layout
                && (layout == NO_LAYOUT || same_store(fast.store.as_ref(), store.as_ref()));
            (fast.space.as_ref().and_then(Weak::upgrade), fast.handle.clone(), same)
        };
        if current {
            self.stale.store(false, Ordering::Relaxed);
            return;
        }
        let Some(space) = space else {
            return;
        };
        if self.remap(&space, layout, store) {
            self.stale.store(false, Ordering::Relaxed);
        } else {
            // Where the writer stands, and no later: an event a tick past
            // that would let it run one more instruction — the very load
            // the remap is for — before its round ended. Only never at or
            // behind the device's own tick, which an event may not be.
            let here = self.tick.load(Ordering::Relaxed);
            let at = handle
                .as_ref()
                .zip(writer)
                .and_then(|(handle, writer)| handle.writer_tick(writer.0))
                .map_or(here + 1, |tick| tick.max(here + 1));
            self.owed_at.store(at, Ordering::Relaxed);
            self.stale.store(true, Ordering::Relaxed);
            if let Some(handle) = handle {
                handle.event_moved();
            }
        }
    }

    /// Replace the mappings with `layout`. **Retopology**, by the try-lock:
    /// false when the space is in use, which from a register write it is.
    fn remap(
        &self,
        space: &Arc<AddressSpace>,
        layout: Layout,
        store: Option<Arc<RamStore>>,
    ) -> bool {
        // Cloned out and the lock released: nothing of this device's is held
        // while the space is retopologised (`CLAUDE.md`, re-entrancy).
        let (windows, old, mut ids, mut array) = {
            let fast = self.fast.lock();
            let keep = same_store(fast.store.as_ref(), store.as_ref());
            (
                fast.windows.clone(),
                if keep { fast.layout } else { NO_LAYOUT },
                fast.ids,
                fast.array.clone().filter(|_| keep),
            )
        };
        let Some(mut topo) = space.try_topology() else {
            return false;
        };
        for (w, window) in windows.iter().enumerate() {
            // Where the board put this window, and on what terms: the spans
            // go over it, one priority up, and never grant a write — a store
            // is the window's to drop.
            let placed = window.upgrade().and_then(|region| {
                topo.mappings()
                    .find(|(_, m)| Arc::ptr_eq(&m.region, &region))
                    .map(|(_, m)| (m.base, m.priority, m.perms, m.masters))
            });
            for pane in 0..4 {
                let wanted = layout[w][pane];
                if old[w][pane] == wanted && (ids[w][pane].is_some() || wanted.is_none()) {
                    continue;
                }
                if let Some(id) = ids[w][pane].take() {
                    // The only error is "not a mapping of this space", and
                    // the id came from this space.
                    let _ = topo.unmap(id);
                }
                let (Some((at, run)), Some((base, priority, perms, masters)), Some(store)) =
                    (wanted, placed, store.as_ref())
                else {
                    continue;
                };
                let target = array.get_or_insert_with(|| {
                    // A container, so that a window onto it is a fixed one:
                    // an alias straight onto the store could be slid without
                    // a retopology, and no cache may keep its offset.
                    Arc::new(Region::container(
                        "xip-fast.array",
                        store.len(),
                        vec![Mapping::new(
                            Arc::new(Region::ram("xip-fast.store", Arc::clone(store))),
                            0,
                        )],
                    ))
                });
                let Ok(span) = Region::alias("xip-fast", Arc::clone(target), at, run) else {
                    continue;
                };
                ids[w][pane] = topo
                    .map_with(
                        Mapping::new(Arc::new(span), base + pane as u64 * PANE_BYTES)
                            .with_priority(priority.saturating_add(1))
                            .with_perms(perms.without(Perms::WRITE))
                            // ACCESSCTRL's `XIP_MAIN` filter, which a pane
                            // over the window answers to as the window does.
                            .with_masters(masters),
                    )
                    .ok();
            }
        }
        drop(topo);
        let mut fast = self.fast.lock();
        fast.layout = layout;
        fast.ids = ids;
        fast.store = store;
        fast.array = array;
        true
    }

    /// Clock out whatever direct mode has queued, then leave the chip
    /// selects where `DIRECT_CSR` puts them.
    ///
    /// The bus is reached with no lock of this device held: a slave commits
    /// a command from inside `select`.
    fn pump(&self) {
        loop {
            let (entry, cs) = {
                let mut direct = self.direct.lock();
                let stalled = direct.rx.len() >= FIFO_DEPTH
                    && direct.tx.front().is_some_and(|e| e & TX_NOPUSH == 0);
                if direct.csr & CSR_EN == 0 || stalled {
                    break;
                }
                let Some(entry) = direct.tx.pop_front() else {
                    break;
                };
                (entry, direct.selected(true))
            };
            self.bus.select(cs);
            let lines = match (entry >> 16) & 3 {
                0 => Lines::SINGLE,
                1 => Lines::DUAL,
                _ => Lines::QUAD,
            };
            // "For 16-bit data, the least-significant byte is transmitted
            // first", and the first byte received is the least significant.
            let mut received = self.bus.transfer_wide(entry & 0xff, lines) & 0xff;
            if entry & TX_DWIDTH != 0 {
                received |= (self.bus.transfer_wide((entry >> 8) & 0xff, lines) & 0xff) << 8;
            }
            if entry & TX_NOPUSH == 0 {
                self.direct.lock().rx.push_back(received as u16);
            }
        }
        let cs = self.direct.lock().selected(false);
        self.bus.select(cs);
    }

    fn push_tx(&self, wdata: u32) {
        {
            let mut direct = self.direct.lock();
            // "If the processor tries to write more data, that data will be
            // ignored."
            if direct.tx.len() < FIFO_DEPTH {
                direct.tx.push_back(wdata & TX_MASK);
            }
        }
        self.pump();
        self.refresh_dreqs();
    }

    /// Drive the three DMA requests from the FIFOs, where a level changed.
    /// Called with **no lock held**, after anything that moves a FIFO.
    ///
    /// The stream FIFO is filled lazily (see [`Shared::pop_stream`]): it
    /// holds a word whenever `STREAM_CTR` is non-zero, so that is the
    /// request — and a DMA channel draining it through `XIP_AUX` drops the
    /// line inside the access that takes the last word, as the credit
    /// scheme in [`rp.dma`](super::dma) needs.
    fn refresh_dreqs(&self) {
        let levels = {
            let direct = self.direct.lock();
            u32::from(direct.stream_ctr != 0)
                | u32::from(direct.tx.len() < FIFO_DEPTH) << 1
                | u32::from(!direct.rx.is_empty()) << 2
        };
        let old = self.dreq_levels.swap(levels, Ordering::Relaxed);
        if old == levels {
            return;
        }
        let lines = self.dreqs.lock().clone();
        for (n, line) in lines.iter().enumerate() {
            if let Some(line) = line
                && (old == DREQS_UNDRIVEN || (old ^ levels) >> n & 1 != 0)
            {
                line.set(Level::from_bool(levels >> n & 1 != 0));
            }
        }
    }

    fn pop_rx(&self, debug: bool) -> u32 {
        if debug {
            return u32::from(self.direct.lock().rx.front().copied().unwrap_or(0));
        }
        // An empty FIFO is not disturbed; the value is undefined, zero here.
        let value = self.direct.lock().rx.pop_front().unwrap_or(0);
        // Room in the FIFO releases a stalled interface.
        self.pump();
        self.refresh_dreqs();
        u32::from(value)
    }

    /// The next word of the stream, as `STREAM_FIFO` and `XIP_AUX.STREAM`
    /// pop it.
    fn pop_stream(&self, debug: bool) -> u32 {
        let addr = {
            let mut direct = self.direct.lock();
            if direct.stream_ctr == 0 {
                return 0;
            }
            let addr = direct.stream_addr;
            if !debug {
                direct.stream_addr = addr.wrapping_add(4);
                direct.stream_ctr -= 1;
            }
            addr
        };
        if !debug {
            self.refresh_dreqs();
        }
        let mut word = [0xffu8; 4];
        let _ = self.xip.read().read(
            Window::Cached,
            u64::from(addr) % WINDOW_BYTES,
            &mut word,
        );
        u32::from_le_bytes(word)
    }
}

/// Whether two arrays are the one store.
fn same_store(a: Option<&Arc<RamStore>>, b: Option<&Arc<RamStore>>) -> bool {
    match (a, b) {
        (Some(a), Some(b)) => Arc::ptr_eq(a, b),
        (None, None) => true,
        _ => false,
    }
}

// ---------------------------------------------------------------------------
// the register blocks
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct QmiRegs(Arc<Shared>);

impl RegBlock for QmiRegs {
    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        Ok(match offset {
            DIRECT_CSR => self.0.direct.lock().status(),
            DIRECT_RX => self.0.pop_rx(attrs.debug),
            M0..ATRANS0 => {
                let index = (offset - M0) / 4;
                self.0.xip.read().m[(index / 5) as usize][(index % 5) as usize]
            }
            ATRANS0..=ATRANS7 => self.0.xip.read().atrans[((offset - ATRANS0) / 4) as usize],
            // DIRECT_TX is write-only.
            _ => 0,
        })
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        // Whose write a change of mapping is owed to; nobody's, for a
        // debugger.
        let writer = (!attrs.debug).then_some(attrs.requester);
        match offset {
            DIRECT_CSR => {
                let enabled = {
                    let mut direct = self.0.direct.lock();
                    direct.csr = op.apply(direct.csr, wdata) & CSR_RW;
                    direct.csr & CSR_EN != 0
                };
                let changed = {
                    let mut xip = self.0.xip.write();
                    core::mem::replace(&mut xip.direct, enabled) != enabled
                };
                if changed {
                    // Before the frame goes out: nothing of the windows may
                    // be plain memory while direct mode has the pins.
                    self.0.refresh_from(writer);
                }
                self.0.pump();
                self.0.refresh_dreqs();
            }
            // A FIFO push is the write data itself, whichever alias.
            DIRECT_TX => self.0.push_tx(wdata),
            M0..ATRANS0 => {
                let index = (offset - M0) / 4;
                let (cs, reg) = ((index / 5) as usize, (index % 5) as usize);
                {
                    let mut xip = self.0.xip.write();
                    xip.m[cs][reg] = op.apply(xip.m[cs][reg], wdata) & M_MASK[reg];
                }
                self.0.refresh_from(writer);
            }
            ATRANS0..=ATRANS7 => {
                let n = ((offset - ATRANS0) / 4) as usize;
                {
                    let mut xip = self.0.xip.write();
                    xip.atrans[n] = op.apply(xip.atrans[n], wdata) & ATRANS_MASK;
                }
                self.0.refresh_from(writer);
            }
            _ => {}
        }
        Ok(())
    }
}

#[derive(Debug)]
struct CtrlRegs(Arc<Shared>);

impl CtrlRegs {
    /// A guest access to `CTR_ACC` or `CTR_HIT`: somebody is measuring, so
    /// from here every window access is counted — which means every one is
    /// the device's to answer.
    fn start_counting(&self, attrs: MemAttrs) {
        if attrs.debug || self.0.xip.read().counting {
            return;
        }
        self.0.xip.write().counting = true;
        self.0.refresh_from(Some(attrs.requester));
    }
}

impl RegBlock for CtrlRegs {
    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        if matches!(offset, CTR_ACC | CTR_HIT) {
            self.start_counting(attrs);
        }
        Ok(match offset {
            CTRL => self.0.xip.read().ctrl,
            STAT => {
                // The stream FIFO is two entries deep and filled lazily: it
                // holds as much of what is left as fits.
                match self.0.direct.lock().stream_ctr {
                    0 => STAT_FIFO_EMPTY,
                    1 => 0,
                    _ => STAT_FIFO_FULL,
                }
            }
            CTR_ACC => self.0.accesses.load(Ordering::Relaxed).min(u64::from(u32::MAX)) as u32,
            STREAM_ADDR => self.0.direct.lock().stream_addr,
            STREAM_CTR => self.0.direct.lock().stream_ctr,
            STREAM_FIFO => self.0.pop_stream(attrs.debug),
            CTR_HIT => self.0.hits.load(Ordering::Relaxed).min(u64::from(u32::MAX)) as u32,
            _ => 0,
        })
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        if matches!(offset, CTR_ACC | CTR_HIT) {
            self.start_counting(attrs);
        }
        match offset {
            CTRL => {
                {
                    let mut xip = self.0.xip.write();
                    let mut value = op.apply(xip.ctrl, wdata) & CTRL_MASK;
                    if value & CTRL_POWER_DOWN != 0 {
                        // "The cache cannot be enabled when powered down."
                        value &= !CTRL_EN;
                    }
                    xip.ctrl = value;
                }
                self.0.refresh_from((!attrs.debug).then_some(attrs.requester));
            }
            // "Write any value to clear."
            CTR_ACC => self.0.accesses.store(0, Ordering::Relaxed),
            CTR_HIT => self.0.hits.store(0, Ordering::Relaxed),
            STREAM_ADDR => {
                let mut direct = self.0.direct.lock();
                direct.stream_addr = op.apply(direct.stream_addr, wdata) & !3;
            }
            STREAM_CTR => {
                {
                    let mut direct = self.0.direct.lock();
                    direct.stream_ctr = op.apply(direct.stream_ctr, wdata) & STREAM_CTR_MASK;
                }
                self.0.refresh_dreqs();
            }
            _ => {}
        }
        Ok(())
    }
}

/// `XIP_AUX`: an AHB port onto three FIFOs. No atomic aliases.
#[derive(Debug)]
struct Aux(Arc<Shared>);

impl MemOps for Aux {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let lane = (offset & 3) as usize;
        if lane + dst.len() > 4 {
            return Err(BusError::BadAccess);
        }
        let word = match offset & !3 {
            AUX_STREAM => self.0.pop_stream(attrs.debug),
            AUX_DIRECT_RX => self.0.pop_rx(attrs.debug),
            _ => 0,
        };
        dst.copy_from_slice(&word.to_le_bytes()[lane..lane + dst.len()]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], _attrs: MemAttrs) -> MemResult {
        let lane = (offset & 3) as usize;
        if lane + src.len() > 4 {
            return Err(BusError::BadAccess);
        }
        if offset & !3 == AUX_DIRECT_TX {
            let mut word = [0u8; 4];
            word[lane..lane + src.len()].copy_from_slice(src);
            self.0.push_tx(u32::from_le_bytes(word));
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

/// One of the four XIP windows.
#[derive(Debug)]
struct WindowOps {
    shared: Arc<Shared>,
    window: Window,
}

/// Split an access at 4 kB sector boundaries, where the translation may
/// change, and hand each piece to `each` with its offset.
fn by_sector(offset: u64, len: usize, mut each: impl FnMut(u64, usize, usize) -> MemResult) -> MemResult {
    let mut done = 0;
    while done < len {
        let at = offset + done as u64;
        let room = (0x1000 - (at & 0xfff)) as usize;
        let piece = room.min(len - done);
        each(at, done, piece)?;
        done += piece;
    }
    Ok(())
}

impl MemOps for WindowOps {
    #[inline]
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if self.window == Window::Maintenance {
            dst.fill(0);
            return Ok(());
        }
        let xip = self.shared.xip.read();
        if !attrs.debug && xip.counting {
            self.shared.accesses.fetch_add(1, Ordering::Relaxed);
        }
        // The cache is consulted on a cached access while it is enabled for
        // the access's security state, and only then: when it is counting,
        // to keep the tags `CTR_HIT` needs, or when a line is pinned.
        let ways = (self.window == Window::Cached)
            .then(|| xip.ways(attrs))
            .flatten();
        if let Some(ways) = ways
            && (xip.counting || offset >= 2 * CS_BYTES || xip.pinned_panes != 0)
        {
            return self.cached(&xip, offset, Access::Read(dst), ways, attrs);
        }
        if !attrs.debug && xip.direct {
            // "Memory-mapped accesses will generate bus errors when direct
            // serial mode is enabled."
            return Err(BusError::Protected);
        }
        let window = self.window;
        if (offset & 0xfff) as usize + dst.len() <= 0x1000 {
            return xip.read(window, offset, dst);
        }
        by_sector(offset, dst.len(), |at, done, piece| {
            xip.read(window, at, &mut dst[done..done + piece])
        })
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if self.window == Window::Maintenance {
            return self.maintain(offset, attrs);
        }
        let xip = self.shared.xip.read();
        if !attrs.debug && xip.counting {
            self.shared.accesses.fetch_add(1, Ordering::Relaxed);
        }
        let ways = (self.window == Window::Cached)
            .then(|| xip.ways(attrs))
            .flatten();
        if let Some(ways) = ways
            && (xip.counting || offset >= 2 * CS_BYTES || xip.pinned_panes != 0)
        {
            return self.cached(&xip, offset, Access::Write(src), ways, attrs);
        }
        if xip.direct && !attrs.debug {
            return Err(BusError::Protected);
        }
        let window = self.window;
        by_sector(offset, src.len(), |at, done, piece| {
            xip.write(window, at, &src[done..done + piece])
        })
    }

    fn constraints(&self) -> AccessConstraints {
        // Memory to its masters: any width, and a loader may burst.
        AccessConstraints::ANY
    }

    fn steady_read(&self, _offset: u64, _len: u64) -> bool {
        // A window read pops nothing and what it returns moves only with a
        // register write or a frame through direct mode, both of them writes
        // on the bus — unless it is being counted, or faults.
        let xip = self.shared.xip.read();
        !xip.counting && !xip.direct
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

const WINDOWS: [(&str, Window); 4] = [
    ("xip", Window::Cached),
    ("xip-nocache", Window::Uncached),
    ("xip-maint", Window::Maintenance),
    ("xip-notrans", Window::Untranslated),
];

/// The RP2350 QMI with its XIP windows.
#[derive(Debug)]
pub struct Qmi {
    shared: Arc<Shared>,
    regs: RegionRef,
    ctrl: RegionRef,
    aux: RegionRef,
    windows: [RegionRef; 4],
}

impl Qmi {
    /// Validate `props` and build the device.
    ///
    /// Properties:
    ///
    /// * `bus` — the named SPI bus the flash (chip select 0) and an optional
    ///   second memory (chip select 1) are on. Required.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown or missing property.
    pub fn new(props: &Props) -> Result<Qmi> {
        let mut r = props.reader();
        let bus_name = r.require_str("bus")?.to_string();
        r.finish()?;
        Ok(Qmi::with_bus(buses::attach(props, &bus_name)?))
    }

    /// A QMI on a bus the caller already holds.
    #[must_use]
    pub fn with_bus(bus: Arc<SpiBus>) -> Qmi {
        let mut xip = Xip {
            m: [M_RESET; 2],
            atrans: [0; 8],
            ctrl: 0,
            direct: false,
            counting: false,
            pinned_panes: 0,
            mem: [None, None],
        };
        xip.reset();
        let shared = Arc::new(Shared {
            strobes: Strobes::new(),
            bus,
            xip: RwLock::with_rank(LockRank::DEVICE, xip),
            direct: Mutex::with_rank(LockRank::DEVICE, Direct::reset()),
            accesses: AtomicU64::new(0),
            hits: AtomicU64::new(0),
            cache: Mutex::with_rank(LockRank::LEAF, Cache::new()),
            fast: Mutex::with_rank(LockRank::LEAF, Fast::default()),
            bound: AtomicBool::new(false),
            stale: AtomicBool::new(false),
            owed_at: AtomicU64::new(0),
            tick: AtomicU64::new(0),
            dreqs: Mutex::with_rank(LockRank::WIRE, [None, None, None]),
            dreq_levels: AtomicU32::new(DREQS_UNDRIVEN),
        });
        let regs = Arc::new(Region::io(
            "qmi",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::new(QmiRegs(Arc::clone(&shared))))),
        ));
        let ctrl = Arc::new(Region::io(
            "xip-ctrl",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::new(CtrlRegs(Arc::clone(&shared))))),
        ));
        let aux = Arc::new(Region::io(
            "xip-aux",
            BLOCK_BYTES,
            Arc::new(Aux(Arc::clone(&shared))),
        ));
        let windows = core::array::from_fn(|i| {
            let (name, window) = WINDOWS[i];
            Arc::new(Region::io(
                name,
                WINDOW_BYTES,
                Arc::new(WindowOps {
                    shared: Arc::clone(&shared),
                    window,
                }),
            )) as RegionRef
        });
        shared.fast.lock().windows = FAST_WINDOWS.map(|which| Arc::downgrade(&windows[which]));
        Qmi {
            shared,
            regs,
            ctrl,
            aux,
            windows,
        }
    }

    /// Find the memories on chip selects 0 and 1.
    ///
    /// Done at realize, when every part has been constructed and attached;
    /// an embedder that attaches a part to the bus later calls it again.
    pub fn attach_memories(&self) {
        let found = [0u8, 1].map(|cs| self.shared.bus.slave(ChipSelect(cs)).and_then(|s| s.memory()));
        self.shared.xip.write().mem = found;
        self.shared.refresh();
    }

    /// Give the device the space its windows are mapped in, so that it can
    /// present the flash there as plain memory ("Speed"). What
    /// [`Instance::bind`] does for an object that says `space =`.
    ///
    /// Nothing is mapped until a scheduler has also handed the device its
    /// [`LazyHandle`]: without one a change of mapping owed from inside a
    /// register write would have nowhere to land.
    pub fn attach_space(&self, space: &Arc<AddressSpace>) {
        self.shared.fast.lock().space = Some(Arc::downgrade(space));
        self.shared.bound.store(true, Ordering::Relaxed);
        self.shared.refresh();
    }
}

impl Strobed for Shared {
    /// The block's stage of the power-on state machine restarted: what a
    /// warm reset does to it.
    fn strobe(&self, which: u32) {
        if which == STROBE_POWER_LOST {
            // The XIP power domain went down: the cache's tags and data —
            // pinned lines and cache-as-SRAM included — are gone. Invalid is
            // what they come back as here (§6.2.1, §4.4.1).
            *self.cache.lock() = Cache::new();
            self.xip.write().pinned_panes = 0;
            self.refresh();
            return;
        }
        self.xip.write().reset();
        *self.direct.lock() = Direct::reset();
        self.accesses.store(0, Ordering::Relaxed);
        self.hits.store(0, Ordering::Relaxed);
        // The tag memory is in the XIP memory power domain: "pinned lines
        // remain pinned across resets" (§4.4.1.3).
        let panes = self.cache.lock().pinned_panes();
        self.xip.write().pinned_panes = panes;
        // The chip selects go back high; a frame cut short is not executed.
        self.bus.select(None);
        self.refresh();
        self.refresh_dreqs();
    }
}

impl Device for Qmi {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        self.attach_memories();
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        self.shared.xip.write().reset();
        *self.shared.direct.lock() = Direct::reset();
        self.shared.accesses.store(0, Ordering::Relaxed);
        self.shared.hits.store(0, Ordering::Relaxed);
        // The tag memory keeps its lines through anything short of power
        // (§4.4.1.3); at power-on they are undefined, and invalid here.
        if kind == ResetKind::Cold {
            *self.shared.cache.lock() = Cache::new();
        }
        let panes = self.shared.cache.lock().pinned_panes();
        self.shared.xip.write().pinned_panes = panes;
        // The chip selects go back high; a frame cut short is not executed.
        self.shared.bus.select(None);
        self.shared.refresh();
        self.shared.refresh_dreqs();
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let Some(n) = DREQ_PINS.iter().position(|p| *p == port) else {
            return Err(Error::Config {
                at: port.to_string(),
                message: "a QMI drives `stream-dreq`, `qmitx-dreq` and `qmirx-dreq`".to_string(),
            });
        };
        self.shared.dreqs.lock()[n] = Some(source);
        self.shared.dreq_levels.store(DREQS_UNDRIVEN, Ordering::Relaxed);
        self.shared.refresh_dreqs();
        Ok(())
    }

    // A moment with no access in flight, which is what a retopology needs
    // and a register write does not have (`dev::q35::mch` has the long form
    // of the argument). The device counts nothing; it is lazily advanced so
    // that a change of mapping owed by a write is an *event*, at once: the
    // processor that wrote stops at its next instruction boundary, the round
    // ends there, and the scheduler calls `advance_to` before anything
    // executes again. `next_event_tick` is `None` unless something is owed,
    // so an idle QMI costs the scheduler nothing.

    fn is_lazy(&self) -> bool {
        self.shared.bound.load(Ordering::Relaxed)
    }

    fn current_tick(&self) -> u64 {
        self.shared.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.shared.tick.fetch_max(tick, Ordering::Relaxed);
        if self.shared.stale.load(Ordering::Relaxed) {
            self.shared.refresh();
        }
    }

    fn next_event_tick(&self) -> Option<u64> {
        // Plain atomic loads: the scheduler asks under its own leaf lock.
        // Never at or behind the device's own tick, which is the one thing
        // an event tick may not be.
        self.shared.stale.load(Ordering::Relaxed).then(|| {
            let tick = self.shared.tick.load(Ordering::Relaxed);
            self.shared.owed_at.load(Ordering::Relaxed).max(tick + 1)
        })
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        // A line in every processor's view of the round, which is what lets
        // an event this device takes on in the middle of one end the round
        // of the processor whose write it was: on a board whose two cores
        // share a crystal nothing else places the event at its writer
        // (`core::sched`, `LazySlot::places_writes_for`; `rp.accessctrl`
        // does the same, for the same reason).
        handle.read_at_readers();
        self.shared.fast.lock().handle = Some(handle);
        self.shared.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let counting = {
            let xip = self.shared.xip.read();
            for word in xip.m.iter().flatten().chain(&xip.atrans) {
                w.write_u32(*word)?;
            }
            w.write_u32(xip.ctrl)?;
            xip.counting
        };
        let direct = self.shared.direct.lock();
        w.write_u32(direct.csr)?;
        w.write_u8(direct.tx.len() as u8)?;
        for entry in &direct.tx {
            w.write_u32(*entry)?;
        }
        w.write_u8(direct.rx.len() as u8)?;
        for entry in &direct.rx {
            w.write_u16(*entry)?;
        }
        w.write_u32(direct.stream_addr)?;
        w.write_u32(direct.stream_ctr)?;
        w.write_u64(self.shared.accesses.load(Ordering::Relaxed))?;
        w.write_u8(u8::from(counting))?;
        self.shared.cache.lock().save(w)?;
        w.write_u64(self.shared.hits.load(Ordering::Relaxed))
        // The arrays belong to the parts on the bus, which save them. What
        // is mapped as plain memory is derived from the above, and is not
        // here.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut m = [[0u32; 5]; 2];
        for (i, word) in m.iter_mut().flatten().enumerate() {
            *word = r.read_u32()? & M_MASK[i % 5];
        }
        let mut atrans = [0u32; 8];
        for word in &mut atrans {
            *word = r.read_u32()? & ATRANS_MASK;
        }
        let ctrl = r.read_u32()? & CTRL_MASK;
        let mut direct = Direct::reset();
        direct.csr = r.read_u32()? & CSR_RW;
        let fifo = |len: u8| {
            if usize::from(len) > FIFO_DEPTH {
                Err(Error::State("a QMI snapshot overfills a direct-mode FIFO".into()))
            } else {
                Ok(len)
            }
        };
        for _ in 0..fifo(r.read_u8()?)? {
            direct.tx.push_back(r.read_u32()? & TX_MASK);
        }
        for _ in 0..fifo(r.read_u8()?)? {
            direct.rx.push_back(r.read_u16()?);
        }
        direct.stream_addr = r.read_u32()? & !3;
        direct.stream_ctr = r.read_u32()? & STREAM_CTR_MASK;
        self.shared.accesses.store(r.read_u64()?, Ordering::Relaxed);
        let counting = r.read_u8()? != 0;
        let cache = Cache::load(r)?;
        self.shared.hits.store(r.read_u64()?, Ordering::Relaxed);
        let pinned_panes = cache.pinned_panes();
        *self.shared.cache.lock() = cache;
        let held = direct.selected(false);
        {
            let mut xip = self.shared.xip.write();
            xip.m = m;
            xip.atrans = atrans;
            xip.ctrl = ctrl;
            xip.direct = direct.csr & CSR_EN != 0;
            xip.counting = counting;
            xip.pinned_panes = pinned_panes;
        }
        *self.shared.direct.lock() = direct;
        // A claim only, and no edge: the part restores its own frame.
        if held.is_some() {
            self.shared.bus.restore_select(held);
        }
        // The mappings are a function of the registers, so they are rebuilt
        // rather than saved (`CLAUDE.md`: derived state is never serialized).
        self.shared.refresh();
        self.shared.refresh_dreqs();
        Ok(())
    }

    fn sink(
        &self,
        port: &str,
        sources: &[crate::core::wire::WireId],
    ) -> Option<crate::core::device::SinkPin> {
        match port {
            RESTART_PIN => Some(self.shared.strobes.sink(&self.shared, 0, sources)),
            POWER_LOST_PIN => Some(self.shared.strobes.sink(
                &self.shared,
                STROBE_POWER_LOST,
                sources,
            )),
            _ => None,
        }
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.regs)),
            "xip-ctrl" => Some(Arc::clone(&self.ctrl)),
            "xip-aux" => Some(Arc::clone(&self.aux)),
            "xip-direct" => {
                let store = Arc::clone(&self.shared.xip.read().mem[0].as_ref()?.store);
                let len = store.len();
                // Read-only whatever the board's `map` says: the array
                // changes through the part's program and erase frames.
                Some(Arc::new(Region::container(
                    "xip-direct",
                    len,
                    vec![
                        Mapping::new(Arc::new(Region::ram("xip-direct.array", store)), 0)
                            .with_perms(Perms::RX),
                    ],
                )))
            }
            _ => WINDOWS
                .iter()
                .position(|(n, _)| *n == name)
                .map(|i| Arc::clone(&self.windows[i])),
        }
    }
}

impl Instance for Qmi {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        // Optional: without `space =` the windows are the device's to answer
        // every time, as they were before the device could map anything.
        if let Some(space) = ctx.space() {
            self.attach_space(space);
        }
        Ok(())
    }
}

/// The `rp.qmi` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 QSPI memory interface: direct mode on an SPI bus, the four XIP windows with \
              address translation, XIP_CTRL and XIP_AUX",
    properties: &[PropertySpec {
        name: "bus",
        kind: ValueKind::Str,
        required: true,
        summary: "the named SPI bus the flash (cs 0) and an optional PSRAM (cs 1) are on",
    }],
    construct: |props| Ok(Box::new(Qmi::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Qmi::new(props)?)))
}

/// What the validator should know about `rp.qmi`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .port(RESTART_PIN, crate::machine::validate::PortDir::In)
        .port(POWER_LOST_PIN, crate::machine::validate::PortDir::In)
        .port(DREQ_PINS[0], crate::machine::validate::PortDir::Out)
        .port(DREQ_PINS[1], crate::machine::validate::PortDir::Out)
        .port(DREQ_PINS[2], crate::machine::validate::PortDir::Out)
        .prop(PropSchema::new("bus", ValueKind::Str).required())
        .region("")
        .region("regs")
        .region("xip-ctrl")
        .region("xip-aux")
        .region("xip-direct");
    for (name, _) in WINDOWS {
        schema = schema.region(name);
    }
    vec![schema]
}

#[cfg(all(test, feature = "dev-flash-spinor"))]
mod tests {
    use super::*;
    use crate::core::props::{Media, Value};
    use crate::dev::flash::spinor::SpiNor;

    /// The RP2 family and the flash on its QSPI bus, composed alone: the
    /// classes the board files below name.
    fn family() -> crate::machine::Catalog {
        let mut c = crate::machine::Catalog::new();
        crate::dev::rp2::register(&mut c).expect("the RP2 family composes");
        crate::dev::storage::register(&mut c).expect("the storage family composes");
        c
    }

    const FLASH: u64 = 4 * 1024 * 1024;
    const M1: u64 = 0x20;

    /// A QMI and a 4 MiB W25Q32 on chip select 0 whose byte at `n` is a
    /// function of `n`.
    fn board() -> (Qmi, SpiNor) {
        let bus = Arc::new(SpiBus::new());
        let image: Vec<u8> = (0..0x3000u32).map(pattern).collect();
        let nor = SpiNor::new(
            &Props::new()
                .with("size", Value::Uint(FLASH))
                .with("image", Value::Media(Media::new("fw", image))),
        )
        .unwrap();
        bus.attach(ChipSelect(0), nor.slave()).unwrap();
        let qmi = Qmi::with_bus(bus);
        qmi.attach_memories();
        (qmi, nor)
    }

    fn pattern(n: u32) -> u8 {
        (n ^ (n >> 8) ^ 0x5a) as u8
    }

    fn regs(qmi: &Qmi) -> Aliased<QmiRegs> {
        Aliased(Arc::new(QmiRegs(Arc::clone(&qmi.shared))))
    }

    fn reg(qmi: &Qmi, offset: u64) -> u32 {
        QmiRegs(Arc::clone(&qmi.shared))
            .read_reg(offset, MemAttrs::DEFAULT)
            .unwrap()
    }

    fn set(qmi: &Qmi, offset: u64, value: u32) {
        regs(qmi)
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn window(qmi: &Qmi, which: usize) -> WindowOps {
        WindowOps {
            shared: Arc::clone(&qmi.shared),
            window: WINDOWS[which].1,
        }
    }

    fn xip(qmi: &Qmi, which: usize, offset: u64) -> core::result::Result<u32, BusError> {
        let mut word = [0u8; 4];
        window(qmi, which).read(offset, &mut word, MemAttrs::DEFAULT)?;
        Ok(u32::from_le_bytes(word))
    }

    fn expect(n: u32) -> u32 {
        u32::from_le_bytes([pattern(n), pattern(n + 1), pattern(n + 2), pattern(n + 3)])
    }

    /// The ROM's `flash_put_get`: toggle `EN | ASSERT_CS0N` through the XOR
    /// alias around a frame of `tx`, popping one byte per byte pushed.
    fn frame(qmi: &Qmi, prefix: &[u8], tx: &[u8]) -> Vec<u8> {
        // Command and address are queued first, as the ROM does; what does
        // not fit in the FIFO follows once the interface is running.
        let (queued, rest) = prefix.split_at(prefix.len().min(FIFO_DEPTH));
        for byte in queued {
            set(qmi, DIRECT_TX, TX_NOPUSH | u32::from(*byte));
        }
        set(qmi, 0x1000 + DIRECT_CSR, 0x5);
        for byte in rest {
            set(qmi, DIRECT_TX, TX_NOPUSH | u32::from(*byte));
        }
        let mut rx = Vec::new();
        let mut sent = 0;
        while rx.len() < tx.len() {
            let status = reg(qmi, DIRECT_CSR);
            if sent < tx.len() && status & CSR_TXFULL == 0 {
                set(qmi, DIRECT_TX, u32::from(tx[sent]));
                sent += 1;
            }
            if status & CSR_RXEMPTY == 0 {
                rx.push(reg(qmi, DIRECT_RX) as u8);
            }
        }
        assert_eq!(reg(qmi, DIRECT_CSR) & CSR_BUSY, 0);
        set(qmi, 0x1000 + DIRECT_CSR, 0x5);
        rx
    }

    fn wait_idle(qmi: &Qmi) {
        loop {
            let status = frame(qmi, &[0x05], &[0])[0];
            if status & 1 == 0 {
                break;
            }
        }
    }

    #[test]
    fn the_registers_reset_as_the_header_says() {
        let (qmi, _nor) = board();
        assert_eq!(reg(&qmi, DIRECT_CSR), CSR_RESET | CSR_TXEMPTY | CSR_RXEMPTY);
        assert_eq!(reg(&qmi, M0), 0x4000_0004);
        assert_eq!(reg(&qmi, M0 + 4), 0x1000);
        assert_eq!(reg(&qmi, M0 + 8), 0xa003);
        assert_eq!(reg(&qmi, M1 + 16), 0xa002);
        for n in 0..8u64 {
            assert_eq!(reg(&qmi, ATRANS0 + 4 * n), 0x0400_0000 | ((n as u32 & 3) << 10));
        }
        let ctrl = CtrlRegs(Arc::clone(&qmi.shared));
        assert_eq!(ctrl.read_reg(CTRL, MemAttrs::DEFAULT).unwrap(), 0x83);
        assert_eq!(ctrl.read_reg(STAT, MemAttrs::DEFAULT).unwrap(), 2);
    }

    #[test]
    fn the_roms_exit_xip_sequence_leaves_the_bus_idle() {
        let (qmi, _nor) = board();
        let busy_clear = |qmi: &Qmi| {
            assert_eq!(reg(qmi, DIRECT_CSR) & CSR_BUSY, 0);
        };
        // 0. select_xip_read_mode(0, 12).
        set(&qmi, DIRECT_CSR, 0x0300_0000);
        // 1. Enable, drain, disable.
        set(&qmi, 0x1000 + DIRECT_CSR, 0x1);
        assert_eq!(reg(&qmi, DIRECT_CSR) & 0x0001_0002, 0x0001_0000);
        assert_eq!(xip(&qmi, 0, 0), Err(BusError::Protected), "direct mode owns the pins");
        set(&qmi, 0x1000 + DIRECT_CSR, 0x1);
        // 2. 32 clocks with the chip select high.
        set(&qmi, 0x1000 + DIRECT_CSR, 0x1);
        set(&qmi, DIRECT_TX, 0x0014_ffff);
        set(&qmi, DIRECT_TX, 0x0014_ffff);
        busy_clear(&qmi);
        set(&qmi, 0x1000 + DIRECT_CSR, 0x1);
        // 3. 32 clocks with it low.
        set(&qmi, 0x1000 + DIRECT_CSR, 0x5);
        assert_eq!(qmi.shared.bus.selected(), Some(ChipSelect(0)));
        set(&qmi, DIRECT_TX, 0x0014_ffff);
        set(&qmi, DIRECT_TX, 0x0014_ffff);
        busy_clear(&qmi);
        set(&qmi, 0x1000 + DIRECT_CSR, 0x5);
        assert_eq!(qmi.shared.bus.selected(), None);
        // 4-6. Queue while disabled, then enable: F5h quad, FFh FFh, FFh quad.
        for word in [0x001a_00f5, 0x0014_ffff, 0x001a_00ff] {
            set(&qmi, DIRECT_TX, word);
            assert_eq!(reg(&qmi, DIRECT_CSR) & CSR_TXEMPTY, 0, "held until EN");
            set(&qmi, 0x1000 + DIRECT_CSR, 0x5);
            busy_clear(&qmi);
            set(&qmi, 0x1000 + DIRECT_CSR, 0x5);
        }
        // Nothing was pushed, nothing is selected, and the windows are back.
        let status = reg(&qmi, DIRECT_CSR);
        assert_eq!(status & (CSR_RXEMPTY | CSR_BUSY | CSR_EN), CSR_RXEMPTY);
        assert_eq!(status & CSR_TXEMPTY, CSR_TXEMPTY);
        assert_eq!(qmi.shared.bus.selected(), None);
        assert_eq!(xip(&qmi, 3, 0), Ok(expect(0)));
        // And the flash still understands a command.
        assert_eq!(frame(&qmi, &[0x9f], &[0; 3]), [0xef, 0x40, 0x16]);
    }

    #[test]
    fn direct_mode_reads_the_chips_id_and_status() {
        let (qmi, nor) = board();
        assert_eq!(frame(&qmi, &[0x9f], &[0; 3]), nor.jedec_id());
        assert_eq!(frame(&qmi, &[0x05], &[0]), [0x00]);
        frame(&qmi, &[0x06], &[]);
        assert_eq!(frame(&qmi, &[0x05], &[0, 0]), [0x02, 0x02], "WEL after 06h");
        // The SDK's flash_do_cmd shape: every byte pushed is popped.
        assert_eq!(frame(&qmi, &[], &[0x9f, 0, 0, 0]), [0xff, 0xef, 0x40, 0x16]);
        // A 16-bit entry is two bytes, least significant first.
        set(&qmi, 0x1000 + DIRECT_CSR, 0x5);
        set(&qmi, DIRECT_TX, TX_NOPUSH | 0x9f);
        set(&qmi, DIRECT_TX, TX_DWIDTH);
        assert_eq!(reg(&qmi, DIRECT_RX), 0x40ef);
        set(&qmi, 0x1000 + DIRECT_CSR, 0x5);
        // Nothing on chip select 1: the bus floats high.
        set(&qmi, 0x1000 + DIRECT_CSR, 0x9);
        set(&qmi, DIRECT_TX, 0x9f);
        set(&qmi, DIRECT_TX, 0);
        assert_eq!(reg(&qmi, DIRECT_RX), 0xff);
        assert_eq!(reg(&qmi, DIRECT_RX), 0xff);
        set(&qmi, 0x1000 + DIRECT_CSR, 0x9);
    }

    #[test]
    fn a_full_rx_fifo_stalls_the_interface_instead_of_dropping() {
        let (qmi, _nor) = board();
        set(&qmi, 0x1000 + DIRECT_CSR, 0x5);
        set(&qmi, DIRECT_TX, TX_NOPUSH | 0x9f);
        for _ in 0..FIFO_DEPTH {
            set(&qmi, DIRECT_TX, 0);
        }
        let status = reg(&qmi, DIRECT_CSR);
        assert_eq!(status & (CSR_RXFULL | CSR_BUSY), CSR_RXFULL);
        assert_eq!((status >> CSR_RXLEVEL_SHIFT) & 7, 4);
        // A fifth byte has nowhere to go: BUSY, and it waits in TX.
        set(&qmi, DIRECT_TX, 0);
        let status = reg(&qmi, DIRECT_CSR);
        assert_eq!(status & CSR_BUSY, CSR_BUSY);
        assert_eq!((status >> CSR_TXLEVEL_SHIFT) & 7, 1);
        // A debugger's look pops nothing.
        let peek = QmiRegs(Arc::clone(&qmi.shared))
            .read_reg(DIRECT_RX, MemAttrs::DEBUG)
            .unwrap();
        assert_eq!(peek, 0xef);
        assert_eq!(reg(&qmi, DIRECT_CSR) & CSR_BUSY, CSR_BUSY);
        // Popping one lets it through. The id repeats: EF 40 16 EF 40.
        assert_eq!(reg(&qmi, DIRECT_RX), 0xef);
        assert_eq!(reg(&qmi, DIRECT_CSR) & (CSR_BUSY | CSR_RXFULL), CSR_RXFULL);
        let rest: Vec<u32> = (0..4).map(|_| reg(&qmi, DIRECT_RX)).collect();
        assert_eq!(rest, [0x40, 0x16, 0xef, 0x40]);
        set(&qmi, 0x1000 + DIRECT_CSR, 0x5);
    }

    #[test]
    fn auto_chip_select_frames_what_was_queued() {
        let (qmi, _nor) = board();
        // EN | AUTO_CS0N: no manual assert at all.
        set(&qmi, DIRECT_CSR, CSR_RESET | CSR_EN | (1 << CSR_AUTO_SHIFT));
        set(&qmi, DIRECT_TX, 0x9f);
        assert_eq!(qmi.shared.bus.selected(), None, "released when not busy");
        assert_eq!(reg(&qmi, DIRECT_RX), 0xff);
        // The select rose in between, so this is a new frame, not the id.
        set(&qmi, DIRECT_TX, 0x05);
        set(&qmi, DIRECT_TX, 0x00);
        assert_eq!(reg(&qmi, DIRECT_RX), 0xff);
        assert_eq!(reg(&qmi, DIRECT_RX), 0xff);
    }

    #[test]
    fn program_and_erase_through_direct_mode_show_in_the_windows() {
        let (qmi, nor) = board();
        assert_eq!(xip(&qmi, 0, 0x1000), Ok(expect(0x1000)));
        // Sector erase 0x1000.
        frame(&qmi, &[0x06], &[]);
        frame(&qmi, &[0x20, 0x00, 0x10, 0x00], &[]);
        wait_idle(&qmi);
        assert_eq!(xip(&qmi, 0, 0x1000), Ok(0xffff_ffff));
        assert_eq!(xip(&qmi, 0, 0x1ffc), Ok(0xffff_ffff));
        assert_eq!(xip(&qmi, 0, 0x0ffc), Ok(expect(0x0ffc)), "the sector below");
        assert_eq!(xip(&qmi, 0, 0x2000), Ok(expect(0x2000)), "and above");
        // Page program at 0x1010.
        frame(&qmi, &[0x06], &[]);
        let mut page = vec![0x02, 0x00, 0x10, 0x10];
        page.extend_from_slice(&[0xde, 0xc0, 0xad, 0x0b]);
        frame(&qmi, &page, &[]);
        wait_idle(&qmi);
        for which in [0, 1, 3] {
            assert_eq!(xip(&qmi, which, 0x1010), Ok(0x0bad_c0de));
        }
        // It is the flash's own array, so it is what the part saves.
        let mut stored = [0u8; 4];
        nor.read_contents(0x1010, &mut stored).unwrap();
        assert_eq!(stored, [0xde, 0xc0, 0xad, 0x0b]);
        // Without a write enable the part refuses, as the part would.
        frame(&qmi, &[0x02, 0x00, 0x10, 0x10, 0x00, 0x00, 0x00, 0x00], &[]);
        assert_eq!(xip(&qmi, 0, 0x1010), Ok(0x0bad_c0de));
        // A program only clears bits.
        frame(&qmi, &[0x06], &[]);
        frame(&qmi, &[0x02, 0x00, 0x10, 0x10, 0x0f], &[]);
        assert_eq!(xip(&qmi, 0, 0x1010), Ok(0x0bad_c00e));
    }

    #[test]
    fn atrans_translates_the_cached_window_and_not_the_untranslated_one() {
        let (qmi, _nor) = board();
        // The ROM's rolling window: 1 MiB of pane 0 from flash offset 0x2000.
        set(&qmi, ATRANS0, (0x100 << 16) | 0x002);
        assert_eq!(reg(&qmi, ATRANS0), 0x0100_0002);
        assert_eq!(xip(&qmi, 0, 0), Ok(expect(0x2000)));
        assert_eq!(xip(&qmi, 1, 0x0ffc), Ok(expect(0x2ffc)));
        assert_eq!(xip(&qmi, 3, 0), Ok(expect(0)), "0x1c000000 is untranslated");
        assert_eq!(xip(&qmi, 3, 0x2000), Ok(expect(0x2000)));
        // Past SIZE: a bus error, and nothing downstream.
        assert_eq!(xip(&qmi, 0, 0x000f_fffc), Ok(0xffff_ffff));
        assert_eq!(xip(&qmi, 0, 0x0010_0000), Err(BusError::Unassigned));
        assert_eq!(xip(&qmi, 3, 0x0010_0000), Ok(0xffff_ffff));
        // SIZE 0 closes a pane; the next pane is its own register.
        set(&qmi, ATRANS0 + 4, 0);
        assert_eq!(xip(&qmi, 0, 0x0040_0000), Err(BusError::Unassigned));
        assert_eq!(xip(&qmi, 0, 0x0080_0000), Ok(expect(0)), "a 4 MiB part repeats");
        // BASE wraps at 16 MiB.
        set(&qmi, ATRANS0 + 8, (0x400 << 16) | 0xfff);
        assert_eq!(xip(&qmi, 0, 0x0080_1000), Ok(expect(0)));
        // An unaligned read across a sector boundary is translated per side.
        set(&qmi, ATRANS0, (0x001 << 16) | 0x001);
        assert_eq!(xip(&qmi, 0, 0x0ffe), Err(BusError::Unassigned));
        set(&qmi, ATRANS0, (0x002 << 16) | 0x001);
        assert_eq!(xip(&qmi, 0, 0x0ffe), Ok(expect(0x1ffe)));
        // Chip select 1 is empty, and the top half of the space is not there.
        assert_eq!(xip(&qmi, 0, 0x0100_0000), Ok(0xffff_ffff));
        assert_eq!(xip(&qmi, 0, 0x0200_0000), Err(BusError::Unassigned));
        assert_eq!(xip(&qmi, 0, 0x03ff_bffc), Err(BusError::Unassigned));
        assert_eq!(xip(&qmi, 1, 0x03ff_c000), Err(BusError::Unassigned));
    }

    /// A maintenance write through the window, as firmware makes it.
    fn maint(qmi: &Qmi, offset: u64) {
        window(qmi, 2)
            .write(offset, &[0], FIRMWARE)
            .unwrap();
    }

    const FIRMWARE: MemAttrs = MemAttrs::DEFAULT.with_secure(true);

    /// The boot ROM's `pin_xip_ram`: op 7 over the last 16 kB.
    fn pin_xip_ram(qmi: &Qmi) {
        for k in (0..0x800u64).rev() {
            maint(qmi, 0x03ff_c007 + 8 * k);
        }
    }

    /// Cache-as-SRAM (§4.4.1.3): nothing is there until the lines are
    /// pinned; then the last 16 kB of the cached window is storage, in
    /// direct mode too, through a reset and a snapshot, until a flush.
    #[test]
    fn pinned_cache_lines_are_ram_and_a_flush_releases_them() {
        let (qmi, _nor) = board();
        let cached = window(&qmi, 0);
        assert_eq!(xip(&qmi, 0, 0x03ff_c000), Err(BusError::Unassigned), "not pinned");
        pin_xip_ram(&qmi);
        assert_eq!(xip(&qmi, 0, 0x03ff_c000), Ok(0));
        cached
            .write(0x03ff_c000, &0x1234_5678u32.to_le_bytes(), FIRMWARE)
            .unwrap();
        cached
            .write(0x03ff_fffc, &0x9abc_def0u32.to_le_bytes(), FIRMWARE)
            .unwrap();
        set(&qmi, DIRECT_CSR, CSR_EN);
        assert_eq!(xip(&qmi, 0, 0x03ff_c000), Ok(0x1234_5678));
        assert_eq!(xip(&qmi, 0, 0x03ff_fffc), Ok(0x9abc_def0));
        set(&qmi, DIRECT_CSR, 0);
        // Not through the uncached window, and not with the cache disabled.
        assert_eq!(xip(&qmi, 1, 0x03ff_c000), Err(BusError::Unassigned));
        let ctrl = CtrlRegs(Arc::clone(&qmi.shared));
        ctrl.write_reg(CTRL, CTRL_EN_SECURE, AliasOp::Clear, MemAttrs::DEFAULT)
            .unwrap();
        let mut word = [0u8; 4];
        assert_eq!(
            cached.read(0x03ff_c000, &mut word, FIRMWARE),
            Err(BusError::Unassigned)
        );
        ctrl.write_reg(CTRL, CTRL_EN_SECURE, AliasOp::Set, MemAttrs::DEFAULT)
            .unwrap();
        let (other, _nor2) = board();
        crate::dev::rp2::round_trip(&qmi, &other);
        assert_eq!(xip(&other, 0, 0x03ff_c000), Ok(0x1234_5678));
        // A warm reset keeps the tag memory; flash_flush_cache does not.
        Device::reset(&qmi, ResetKind::Warm);
        assert_eq!(xip(&qmi, 0, 0x03ff_c000), Ok(0x1234_5678));
        for k in 0..0x800u64 {
            maint(&qmi, 0x03ff_c000 + 8 * k);
        }
        assert_eq!(xip(&qmi, 0, 0x03ff_c000), Err(BusError::Unassigned));
        // A Non-secure maintenance write is a bus error unless MAINT_NONSEC.
        assert_eq!(
            window(&qmi, 2).write(0x7, &[0], MemAttrs::DEFAULT),
            Err(BusError::Protected)
        );
    }

    /// `CTR_HIT` counts real hits: a second read of a line hits, a read
    /// of the uncached window never does, and an invalidate makes the next
    /// read miss.
    #[test]
    fn the_hit_counter_counts_what_the_cache_would_hit() {
        let (qmi, _nor) = board();
        let ctrl = CtrlRegs(Arc::clone(&qmi.shared));
        let rd = |offset| ctrl.read_reg(offset, MemAttrs::DEFAULT).unwrap();
        ctrl.write_reg(CTR_HIT, 0, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
        ctrl.write_reg(CTR_ACC, 0, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
        let mut word = [0u8; 4];
        let cached = window(&qmi, 0);
        for offset in [0x100u64, 0x104, 0x100, 0x108, 0x10c] {
            cached.read(offset, &mut word, FIRMWARE).unwrap();
        }
        assert_eq!(u32::from_le_bytes(word), expect(0x10c));
        assert_eq!((rd(CTR_ACC), rd(CTR_HIT)), (5, 3));
        window(&qmi, 1).read(0x100, &mut word, FIRMWARE).unwrap();
        assert_eq!((rd(CTR_ACC), rd(CTR_HIT)), (6, 3), "uncached");
        maint(&qmi, 0x100 + 2);
        cached.read(0x100, &mut word, FIRMWARE).unwrap();
        assert_eq!((rd(CTR_ACC), rd(CTR_HIT)), (7, 3), "invalidated by address");
        cached.read(0x100, &mut word, FIRMWARE).unwrap();
        assert_eq!(rd(CTR_HIT), 4);
        // A pinned line over the flash is the cache's, not the array's.
        maint(&qmi, 0x200 + 7);
        cached
            .write(0x200, &0xfeed_beefu32.to_le_bytes(), FIRMWARE)
            .unwrap();
        assert_eq!(xip(&qmi, 0, 0x200), Ok(0), "WRITABLE_M0 is clear: downgraded");
        assert_eq!(xip(&qmi, 1, 0x200), Ok(expect(0x200)), "uncached: the array");
        assert_eq!(qmi.shared.xip.read().pinned_panes, 1);
    }

    #[test]
    fn a_read_command_no_flash_answers_reads_a_floating_bus() {
        let (qmi, _nor) = board();
        // The ROM's four modes all read the array.
        for (rfmt, rcmd) in [
            (0x0004_92a8, 0xeb),
            (0x0000_9154, 0xbb),
            (0x0002_1000, 0x0b),
            (0x0000_1000, 0x03),
        ] {
            set(&qmi, M0 + 4, rfmt);
            set(&qmi, M0 + 8, rcmd);
            assert_eq!(xip(&qmi, 3, 0x100), Ok(expect(0x100)));
        }
        // A page program opcode in the read slot is a bug, and looks like one.
        set(&qmi, M0 + 8, 0x02);
        assert_eq!(xip(&qmi, 3, 0x100), Ok(0xffff_ffff));
        assert_eq!(xip(&qmi, 0, 0x100), Ok(0xffff_ffff));
        // Prefix-less continuous read is taken on trust.
        set(&qmi, M0 + 4, 0x0004_82a8);
        assert_eq!(xip(&qmi, 0, 0x100), Ok(expect(0x100)));
    }

    #[test]
    fn the_maintenance_window_accepts_byte_writes() {
        let (qmi, _nor) = board();
        let maint = window(&qmi, 2);
        // flash_flush_cache: strb to 0x1bffc000 + 8k, and the pin op at +7.
        for k in 0..2048u64 {
            maint
                .write(0x03ff_c000 + 8 * k, &[k as u8], FIRMWARE)
                .unwrap();
        }
        maint.write(0x03ff_c007, &[0], FIRMWARE).unwrap();
        maint.write(0, &[0; 4], FIRMWARE).unwrap();
        // Even in direct mode: it is not a QSPI access.
        set(&qmi, DIRECT_CSR, CSR_EN);
        maint.write(0x10, &[0], FIRMWARE).unwrap();
        set(&qmi, DIRECT_CSR, 0);
        assert_eq!(xip(&qmi, 0, 0), Ok(expect(0)));
    }

    #[test]
    fn a_window_write_never_changes_a_flash() {
        let (qmi, _nor) = board();
        let cached = window(&qmi, 0);
        cached.write(0, &[0; 4], MemAttrs::DEFAULT).unwrap();
        assert_eq!(xip(&qmi, 0, 0), Ok(expect(0)));
        // Even with the window declared writable.
        let ctrl = Aliased(Arc::new(CtrlRegs(Arc::clone(&qmi.shared))));
        ctrl.write(0x2000 + CTRL, &(1u32 << 10).to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        cached.write(0, &[0; 4], MemAttrs::DEFAULT).unwrap();
        assert_eq!(xip(&qmi, 0, 0), Ok(expect(0)));
        // A downgraded write still faults where the read would.
        set(&qmi, ATRANS0, 0);
        assert!(cached.write(0, &[0; 4], MemAttrs::DEFAULT).is_err());
    }

    #[cfg(feature = "dev-psram-qspi")]
    #[test]
    fn a_psram_on_chip_select_1_is_written_through_its_window() {
        use crate::dev::psram::Psram;

        let (qmi, _nor) = board();
        let ram = Psram::new(&Props::new().with("size", Value::Uint(1024 * 1024))).unwrap();
        qmi.shared.bus.attach(ChipSelect(1), ram.slave()).unwrap();
        qmi.attach_memories();
        let cached = window(&qmi, 0);
        let word = 0x1234_5678u32.to_le_bytes();
        // Read-only until XIP_CTRL says otherwise.
        cached.write(0x0100_0040, &word, MemAttrs::DEFAULT).unwrap();
        assert_ne!(xip(&qmi, 0, 0x0100_0040), Ok(0x1234_5678));
        let ctrl = Aliased(Arc::new(CtrlRegs(Arc::clone(&qmi.shared))));
        ctrl.write(0x2000 + CTRL, &(1u32 << 11).to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        cached.write(0x0100_0040, &word, MemAttrs::DEFAULT).unwrap();
        assert_eq!(xip(&qmi, 0, 0x0100_0040), Ok(0x1234_5678));
        assert_eq!(xip(&qmi, 3, 0x0100_0040), Ok(0x1234_5678));
        // The flash window next door is untouched.
        assert_eq!(xip(&qmi, 0, 0x40), Ok(expect(0x40)));
    }

    #[test]
    fn the_stream_reads_words_through_the_translated_window() {
        let (qmi, _nor) = board();
        let ctrl = CtrlRegs(Arc::clone(&qmi.shared));
        let rd = |offset| ctrl.read_reg(offset, MemAttrs::DEFAULT).unwrap();
        let wr = |offset, value| {
            ctrl.write_reg(offset, value, AliasOp::Write, MemAttrs::DEFAULT)
                .unwrap();
        };
        wr(STREAM_ADDR, 0x1000_0100);
        wr(STREAM_CTR, 3);
        assert_eq!(rd(STAT), STAT_FIFO_FULL);
        assert_eq!(rd(STREAM_FIFO), expect(0x100));
        assert_eq!(rd(STREAM_FIFO), expect(0x104));
        assert_eq!(rd(STAT), 0);
        // The last word through XIP_AUX.
        let mut word = [0u8; 4];
        Aux(Arc::clone(&qmi.shared))
            .read(AUX_STREAM, &mut word, MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(u32::from_le_bytes(word), expect(0x108));
        assert_eq!(rd(STAT), STAT_FIFO_EMPTY);
        assert_eq!(rd(STREAM_CTR), 0);
        assert_eq!(rd(STREAM_ADDR), 0x1000_010c);
        // Window accesses are counted from the first look at the counter,
        // and any write clears the count.
        xip(&qmi, 0, 0).unwrap();
        let before = rd(CTR_ACC);
        assert_eq!(before, 0, "nobody had asked");
        xip(&qmi, 0, 0).unwrap();
        assert_eq!(rd(CTR_ACC), before + 1);
        wr(CTR_ACC, 0x1234);
        assert_eq!(rd(CTR_ACC), 0);
        assert_eq!(rd(CTR_HIT), 0);
        // Powering the cache down disables it.
        wr(CTRL, 0x8b);
        assert_eq!(rd(CTRL), 0x88);
    }

    #[test]
    fn the_dma_requests_follow_the_fifos() {
        use crate::dev::rp2::clksrc::testing::watch;
        let (qmi, _nor) = board();
        let (_ws, stream) = watch(&qmi, DREQ_PINS[0]);
        let (_wt, tx) = watch(&qmi, DREQ_PINS[1]);
        let (_wr, rx) = watch(&qmi, DREQ_PINS[2]);
        assert!(!stream.is_high() && tx.is_high() && !rx.is_high());
        // flash_xip_stream.c: STREAM_ADDR, STREAM_CTR, then a DMA channel
        // paced by DREQ_XIP_STREAM reading XIP_AUX.
        let ctrl = CtrlRegs(Arc::clone(&qmi.shared));
        ctrl.write_reg(STREAM_ADDR, 0x1000_0100, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
        ctrl.write_reg(STREAM_CTR, 2, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
        assert!(stream.is_high());
        let aux = Aux(Arc::clone(&qmi.shared));
        let mut word = [0u8; 4];
        aux.read(AUX_STREAM, &mut word, MemAttrs::DEBUG).unwrap();
        assert!(stream.is_high(), "a debug read takes nothing");
        aux.read(AUX_STREAM, &mut word, MemAttrs::DEFAULT).unwrap();
        assert!(stream.is_high());
        aux.read(AUX_STREAM, &mut word, MemAttrs::DEFAULT).unwrap();
        assert!(!stream.is_high(), "the last word dropped it");
        // Direct mode: four entries fill TX while EN is clear; with EN set
        // they go out and RX holds the replies.
        for _ in 0..4 {
            set(&qmi, DIRECT_TX, 0x9f);
        }
        assert!(!tx.is_high() && !rx.is_high());
        set(&qmi, DIRECT_CSR, CSR_EN);
        assert!(tx.is_high() && rx.is_high());
        for _ in 0..4 {
            reg(&qmi, DIRECT_RX);
        }
        assert!(!rx.is_high());
    }

    #[test]
    fn xip_direct_is_the_flash_as_read_only_memory() {
        use crate::core::space::AddressSpace;
        use crate::core::value::Width;

        let (qmi, _nor) = board();
        let space = AddressSpace::new("mem", 32);
        space
            .topology()
            .map(qmi.region("xip-direct").unwrap(), 0x1000_0000)
            .unwrap();
        assert_eq!(
            space.read(0x1000_0200, Width::U32, MemAttrs::DEFAULT),
            Ok(u64::from(expect(0x200)))
        );
        assert!(space.direct_span(0x1000_0000, 0x1000, Perms::READ).is_some());
        assert!(
            space
                .write(0x1000_0200, Width::U32, 0, MemAttrs::DEFAULT)
                .is_err()
        );
        // Programmed bytes show up: it is the same array.
        frame(&qmi, &[0x06], &[]);
        frame(&qmi, &[0x02, 0x00, 0x02, 0x00, 0x00], &[]);
        let low = space.read(0x1000_0200, Width::U8, MemAttrs::DEFAULT);
        assert_eq!(low, Ok(0));
    }

    /// The flash path of an RP2350 board as a machine file writes it.
    const BOARD: &str = r#"
machine "rp2350-flash" {
  space mem { width = 32 }

  object flash "flash.spinor" { size = 4M, bus = "qspi", cs = 0, image = "firmware" }
  object qmi "rp.qmi" { bus = "qspi" }
  object bootram "rp.bootram" { }
  object otp "rp.otp" { seed = 42 }

  map mem 0x10000000 size 0x04000000 = qmi.xip
  map mem 0x10000000 size 4M         = qmi.xip-direct { priority = 1, perms = "r-x" }
  map mem 0x14000000 size 0x04000000 = qmi.xip-nocache
  map mem 0x18000000 size 0x04000000 = qmi.xip-maint
  map mem 0x1c000000 size 0x04000000 = qmi.xip-notrans
  map mem 0x400c8000 size 0x4000     = qmi.xip-ctrl
  map mem 0x400d0000 size 0x4000     = qmi
  map mem 0x400e0000 size 0x4000     = bootram
  map mem 0x40120000 size 0x4000     = otp
  map mem 0x40130000 size 0x4000     = otp.ecc
  map mem 0x40134000 size 0x4000     = otp.raw
  map mem 0x40138000 size 0x4000     = otp.ecc-guarded
  map mem 0x4013c000 size 0x4000     = otp.raw-guarded
  map mem 0x50500000 size 0x4000     = qmi.xip-aux
}
"#;

    #[test]
    fn a_board_file_puts_the_flash_path_together() {
        use crate::core::value::Width;

        let image: Vec<u8> = (0..0x2000u32).map(pattern).collect();
        let options = crate::machine::BuildOptions::new()
            .with_bindings(family().bindings().clone())
            .with_classes(family().classes().clone())
            .with_media("firmware", image);
        let machine = match crate::machine::build(
            "rp2350-flash.machine",
            BOARD,
            family().registry(),
            &options,
        ) {
            Ok(m) => m,
            Err(e) => panic!("{e}"),
        };
        let space = Arc::clone(machine.space("mem").expect("mem"));
        let rd = |addr: u64, width| space.read(addr, width, MemAttrs::DEFAULT);
        let wr = |addr: u64, value: u64| {
            space
                .write(addr, Width::U32, value, MemAttrs::DEFAULT)
                .expect("mapped");
        };
        // The image, where the ROM scans it and where it is launched.
        assert_eq!(rd(0x1c00_0100, Width::U32), Ok(u64::from(expect(0x100))));
        assert_eq!(rd(0x1000_0100, Width::U32), Ok(u64::from(expect(0x100))));
        assert_eq!(rd(0x1400_0100, Width::U32), Ok(u64::from(expect(0x100))));
        // The fetch path at 0x10000000 is memory, and the pane beyond the
        // part still answers through the device.
        assert!(space.direct_span(0x1000_0000, 0x1000, Perms::READ).is_some());
        assert_eq!(rd(0x1040_0100, Width::U32), Ok(u64::from(expect(0x100))));
        // flash_flush_cache.
        space
            .write(0x1bff_c000, Width::U8, 0, MemAttrs::DEFAULT.with_secure(true))
            .expect("maintenance");
        // A JEDEC id through the XOR alias and the FIFOs.
        wr(0x400d_0004, u64::from(TX_NOPUSH | 0x9f));
        wr(0x400d_1000, 0x5);
        let mut id = [0u64; 3];
        for byte in &mut id {
            wr(0x400d_0004, 0);
            *byte = rd(0x400d_0008, Width::U32).unwrap();
        }
        assert_eq!(id, [0xef, 0x40, 0x16]);
        // Direct mode owns the pins: the windows fault, the fast path cannot.
        assert!(rd(0x1c00_0000, Width::U32).is_err());
        wr(0x400d_1000, 0x5);
        assert_eq!(rd(0x400d_0000, Width::U32).unwrap() & 0x0001_0003, 0x0001_0000);
        assert_eq!(rd(0x400c_8000, Width::U32), Ok(0x83));
        // The boot RAM's SET alias, by halfword; the OTP's CHIPID and flags.
        space
            .write(0x400e_235c, Width::U16, 0x4000, MemAttrs::DEFAULT)
            .expect("boot RAM alias");
        assert_eq!(rd(0x400e_035c, Width::U32), Ok(0x4000));
        assert_ne!(rd(0x4013_0000, Width::U32), Ok(0));
        assert_eq!(rd(0x4013_c100, Width::U32), Ok(0));
        assert_eq!(rd(0x4012_0148, Width::U32), Ok(0));
        assert_eq!(rd(0x4013_4000 + 4 * 0xf81, Width::U32), Ok(0x0015_1515));
    }

    /// A board that gives the QMI what it needs to map the flash: its space
    /// and a clock. No processor — the registers are written through the
    /// space, as one would write them, and the scheduler is run a
    /// microsecond for the change to land.
    const MAPPING_BOARD: &str = r#"
machine "rp2350-xip-mapped" {
  osc xosc = 12000000 Hz
  space mem { width = 32 }
  @THREADING@

  object flash "flash.spinor" { size = @SIZE@, bus = "qspi", cs = 0, image = "firmware" }
  object qmi "rp.qmi" { bus = "qspi", clock = xosc, space = mem }

  map mem 0x10000000 size 0x04000000 = qmi.xip
  map mem 0x14000000 size 0x04000000 = qmi.xip-nocache
  map mem 0x18000000 size 0x04000000 = qmi.xip-maint
  map mem 0x1c000000 size 0x04000000 = qmi.xip-notrans
  map mem 0x400c8000 size 0x4000     = qmi.xip-ctrl
  map mem 0x400d0000 size 0x4000     = qmi
}
"#;

    const REGS: u64 = 0x400d_0000;
    const XIP_CTRL: u64 = 0x400c_8000;
    const CACHED: u64 = 0x1000_0000;
    const UNCACHED: u64 = 0x1400_0000;
    const UNTRANSLATED: u64 = 0x1c00_0000;

    struct Mapped {
        machine: crate::machine::Machine,
        space: Arc<crate::core::space::AddressSpace>,
    }

    impl Mapped {
        fn new(size: &str, threading: &str) -> Mapped {
            let image: Vec<u8> = (0..0x1_0000u32).map(pattern).collect();
            let options = crate::machine::BuildOptions::new()
                .with_bindings(family().bindings().clone())
                .with_classes(family().classes().clone())
                .with_media("firmware", image);
            let source = MAPPING_BOARD
                .replace("@SIZE@", size)
                .replace("@THREADING@", threading);
            let machine = match crate::machine::build(
                "rp2350-xip-mapped.machine",
                &source,
                family().registry(),
                &options,
            ) {
                Ok(m) => m,
                Err(e) => panic!("{e}"),
            };
            let space = Arc::clone(machine.space("mem").expect("mem"));
            Mapped { machine, space }
        }

        /// A register write as firmware makes it, and the moment with
        /// nothing in flight that a processor's stop would have provided.
        fn set(&mut self, addr: u64, value: u32) {
            use crate::core::value::Width;
            self.space
                .write(addr, Width::U32, u64::from(value), MemAttrs::DEFAULT)
                .expect("a register");
            self.settle();
        }

        fn settle(&mut self) {
            self.machine
                .run_for(crate::core::clock::GlobalTime::from_nanos(1_000))
                .expect("it runs");
        }

        fn get(&self, addr: u64) -> core::result::Result<u32, BusError> {
            use crate::core::value::Width;
            self.space
                .read(addr, Width::U32, MemAttrs::DEFAULT)
                .map(|v| v as u32)
        }

        /// Whether the page at `addr` is plain memory to a reader.
        fn plain(&self, addr: u64) -> bool {
            self.space.direct_span(addr, 0x1000, Perms::EXEC).is_some()
        }

        /// `flash_put_get` through the space: one frame, nothing read back.
        fn frame(&mut self, bytes: &[u8]) {
            self.set(REGS + 0x1000 + DIRECT_CSR, 0x5);
            for byte in bytes {
                self.set(REGS + DIRECT_TX, TX_NOPUSH | u32::from(*byte));
            }
            self.set(REGS + 0x1000 + DIRECT_CSR, 0x5);
        }
    }

    #[test]
    fn the_layout_is_the_translation_a_pane_at_a_time() {
        let (qmi, _nor) = board();
        let layout = |qmi: &Qmi| qmi.shared.xip.read().layout();
        // Out of reset every pane of a 4 MiB part is the whole part: the
        // translation is the identity and the part repeats.
        let whole = Some((0, FLASH));
        assert_eq!(layout(&qmi), [[whole; 4]; 3]);
        // The ROM's rolling window, and a pane closed.
        set(&qmi, ATRANS0, (0x100 << 16) | 0x002);
        set(&qmi, ATRANS0 + 4, 0);
        let got = layout(&qmi);
        assert_eq!(got[0], [Some((0x2000, 0x10_0000)), None, whole, whole]);
        assert_eq!(got[1], got[0], "the uncached window is translated too");
        assert_eq!(got[2], [whole; 4], "and the untranslated one is not");
        // A stretch that runs off the end of the part is mapped up to the
        // end; one that wraps at 16 MiB is not mapped at all.
        set(&qmi, ATRANS0, (0x400 << 16) | 0x3ff);
        set(&qmi, ATRANS0 + 8, (0x400 << 16) | 0xfff);
        let got = layout(&qmi);
        assert_eq!(got[0][0], Some((0x3f_f000, 0x1000)));
        assert_eq!(got[0][2], None);
        // SIZE has eleven bits and a pane has room for 0x400 sectors.
        set(&qmi, ATRANS0, 0x07ff_0000);
        assert_eq!(layout(&qmi)[0][0], whole);
        // Each of the things a read tests on its way to the array.
        set(&qmi, DIRECT_CSR, CSR_EN);
        assert_eq!(layout(&qmi), NO_LAYOUT);
        set(&qmi, DIRECT_CSR, 0);
        set(&qmi, M0 + 8, 0x02);
        assert_eq!(layout(&qmi), NO_LAYOUT);
        set(&qmi, M0 + 8, 0xeb);
        let ctrl = CtrlRegs(Arc::clone(&qmi.shared));
        let wr = |offset, value| {
            ctrl.write_reg(offset, value, AliasOp::Write, MemAttrs::DEFAULT)
                .unwrap();
        };
        wr(CTRL, CTRL_RESET | CTRL_NO_UNCACHED_SEC);
        assert_eq!(layout(&qmi)[1], [None; 4]);
        assert_ne!(layout(&qmi)[0], [None; 4]);
        wr(CTRL, CTRL_RESET | CTRL_NO_UNTRANSLATED_SEC);
        assert_eq!(layout(&qmi)[2], [None; 4]);
        assert_ne!(layout(&qmi)[1], [None; 4]);
        wr(CTRL, CTRL_RESET);
        // A debugger's look at the counter starts nothing; firmware's does.
        ctrl.read_reg(CTR_ACC, MemAttrs::DEBUG).unwrap();
        assert_ne!(layout(&qmi), NO_LAYOUT);
        ctrl.read_reg(CTR_HIT, MemAttrs::DEFAULT).unwrap();
        assert_eq!(layout(&qmi), NO_LAYOUT);
        Device::reset(&qmi, ResetKind::Cold);
        assert_eq!(layout(&qmi), [[whole; 4]; 3]);
        // Nothing on chip select 0, nothing to map.
        let empty = Qmi::with_bus(Arc::new(SpiBus::new()));
        empty.attach_memories();
        assert_eq!(layout(&empty), NO_LAYOUT);
    }

    #[test]
    fn a_device_with_no_scheduler_maps_nothing() {
        use crate::core::space::AddressSpace;

        // A space, but nothing that could end a round at a register write:
        // a stale mapping would have nowhere to be dropped.
        let (qmi, _nor) = board();
        let space = Arc::new(AddressSpace::new("mem", 32));
        space
            .topology()
            .map(qmi.region("xip").unwrap(), CACHED)
            .unwrap();
        qmi.attach_space(&space);
        assert!(!Device::is_lazy(&Qmi::with_bus(Arc::new(SpiBus::new()))));
        assert!(Device::is_lazy(&qmi));
        assert!(space.direct_span(CACHED, 0x1000, Perms::READ).is_none());
        assert_eq!(Device::next_event_tick(&qmi), None);
    }

    #[test]
    fn the_flash_is_plain_memory_exactly_while_the_registers_allow_it() {
        let mut b = Mapped::new("4M", "");
        let everywhere = [CACHED, UNCACHED, UNTRANSLATED];
        for base in everywhere {
            // Every pane of chip select 0, and nothing of chip select 1.
            for pane in 0..4u64 {
                assert!(b.plain(base + pane * PANE_BYTES), "{base:#x} pane {pane}");
                assert!(b.plain(base + pane * PANE_BYTES + PANE_BYTES - 0x1000));
                assert_eq!(b.get(base + pane * PANE_BYTES + 0x100), Ok(expect(0x100)));
            }
            assert!(!b.plain(base + CS_BYTES));
            assert_eq!(b.get(base + CS_BYTES), Ok(0xffff_ffff));
        }
        assert!(!b.plain(0x1800_0000), "the maintenance window is not memory");

        // A store is the window's to drop, mapped or not.
        use crate::core::value::Width;
        b.space
            .write(CACHED + 0x100, Width::U32, 0, MemAttrs::DEFAULT)
            .expect("dropped, not refused");
        assert_eq!(b.get(CACHED + 0x100), Ok(expect(0x100)));

        // Direct mode: every window faults, and comes back.
        b.set(REGS + DIRECT_CSR, CSR_EN);
        for base in everywhere {
            assert!(!b.plain(base));
            assert_eq!(b.get(base), Err(BusError::Protected));
        }
        b.set(REGS + DIRECT_CSR, 0);
        for base in everywhere {
            assert!(b.plain(base));
            assert_eq!(b.get(base + 0x100), Ok(expect(0x100)));
        }

        // A translation: mapped where it lands, the device's past SIZE.
        b.set(REGS + ATRANS0, (0x004 << 16) | 0x002);
        assert!(b.plain(CACHED) && b.plain(CACHED + 0x3000));
        assert_eq!(b.get(CACHED + 0x10), Ok(expect(0x2010)));
        assert_eq!(b.get(UNCACHED + 0x3ffc), Ok(expect(0x5ffc)));
        assert!(!b.plain(CACHED + 0x4000));
        assert_eq!(b.get(CACHED + 0x4000), Err(BusError::Unassigned));
        assert_eq!(b.get(UNTRANSLATED + 0x10), Ok(expect(0x10)));
        assert!(b.plain(UNTRANSLATED));
        // One that wraps at 16 MiB is the device's, and still right.
        b.set(REGS + ATRANS0, (0x400 << 16) | 0xfff);
        assert!(!b.plain(CACHED));
        assert_eq!(b.get(CACHED + 0x1010), Ok(expect(0x10)));
        b.set(REGS + ATRANS0, atrans_reset(0));

        // A read command no flash answers.
        b.set(REGS + M0 + 8, 0x02);
        assert!(everywhere.iter().all(|base| !b.plain(*base)));
        assert_eq!(b.get(CACHED + 0x100), Ok(0xffff_ffff));
        b.set(REGS + M0 + 8, 0xeb);
        assert!(everywhere.iter().all(|base| b.plain(*base)));

        // A window closed to Secure accesses.
        b.set(XIP_CTRL + CTRL, CTRL_RESET | CTRL_NO_UNCACHED_SEC);
        assert!(b.plain(CACHED) && !b.plain(UNCACHED) && b.plain(UNTRANSLATED));
        assert_eq!(b.get(UNCACHED), Err(BusError::Protected));
        b.set(XIP_CTRL + CTRL, CTRL_RESET | CTRL_NO_UNTRANSLATED_SEC);
        assert!(b.plain(CACHED) && b.plain(UNCACHED) && !b.plain(UNTRANSLATED));
        assert_eq!(b.get(UNTRANSLATED), Err(BusError::Protected));
        b.set(XIP_CTRL + CTRL, CTRL_RESET);
        assert!(everywhere.iter().all(|base| b.plain(*base)));

        // Erase and program through direct mode: the mapping is the array.
        b.frame(&[0x06]);
        b.frame(&[0x20, 0x00, 0x10, 0x00]);
        b.frame(&[0x06]);
        b.frame(&[0x02, 0x00, 0x10, 0x10, 0xde, 0xc0, 0xad, 0x0b]);
        assert!(b.plain(CACHED + 0x1000));
        assert_eq!(b.get(CACHED + 0x1000), Ok(0xffff_ffff));
        assert_eq!(b.get(CACHED + 0x1010), Ok(0x0bad_c0de));
        assert_eq!(b.get(UNTRANSLATED + 0x1010), Ok(0x0bad_c0de));

        // The counter: zero and not counting until somebody looks, then
        // every access, which makes every access the device's.
        let debug = |b: &Mapped| {
            b.space
                .read(XIP_CTRL + CTR_ACC, Width::U32, MemAttrs::DEBUG)
                .unwrap()
        };
        assert_eq!(debug(&b), 0);
        assert!(b.plain(CACHED), "a debugger's look starts nothing");
        b.set(XIP_CTRL + CTR_ACC, 0);
        assert!(everywhere.iter().all(|base| !b.plain(*base)));
        for base in everywhere {
            assert_eq!(b.get(base + 0x100), Ok(expect(0x100)));
        }
        assert_eq!(b.get(XIP_CTRL + CTR_ACC), Ok(3));
        // Until the device is reset.
        b.machine.reset(ResetKind::Cold);
        assert_eq!(debug(&b), 0);
        assert!(everywhere.iter().all(|base| b.plain(*base)));
    }

    #[test]
    fn a_part_smaller_than_a_pane_is_mapped_once_and_repeats_through_the_device() {
        let b = Mapped::new("64K", "");
        assert!(b.plain(CACHED) && b.plain(CACHED + 0xf000));
        assert!(!b.plain(CACHED + 0x1_0000));
        assert_eq!(b.get(CACHED + 0x1_0100), Ok(expect(0x100)));
        assert_eq!(b.get(CACHED + 0xfffe), Ok(u32::from_le_bytes([
            pattern(0xfffe),
            pattern(0xffff),
            pattern(0),
            pattern(1),
        ])));
    }

    /// `parallel` threading ends a round at a device's new event too, so the
    /// flash is mapped there as it is in `deterministic`, and taken away at
    /// the write that falsifies it. (Only `accel`, which a machine file
    /// cannot ask for, does not end a round there, and gets no mapping.)
    #[test]
    fn a_parallel_scheduler_ends_a_round_at_a_write_and_gets_the_mapping() {
        let mut b = Mapped::new("4M", "threading parallel");
        assert!(b.plain(CACHED) && b.plain(UNTRANSLATED));
        assert_eq!(b.get(CACHED + 0x100), Ok(expect(0x100)));
        b.set(REGS + DIRECT_CSR, CSR_EN);
        assert_eq!(b.get(CACHED), Err(BusError::Protected));
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let (saved, _nor) = board();
        set(&saved, M0 + 4, 0x0004_92a8);
        set(&saved, M0 + 8, 0xeb);
        set(&saved, M1, 0x6000_7203);
        set(&saved, ATRANS0 + 12, 0x0123_0456);
        // Mid-frame: chip select held, a byte waiting in each FIFO.
        set(&saved, DIRECT_CSR, 0x00c0_0004);
        set(&saved, DIRECT_TX, TX_NOPUSH | 0x9f);
        set(&saved, 0x1000 + DIRECT_CSR, CSR_EN);
        set(&saved, DIRECT_TX, 0);
        set(&saved, 0x1000 + DIRECT_CSR, CSR_EN);
        set(&saved, DIRECT_TX, 0x55);
        CtrlRegs(Arc::clone(&saved.shared))
            .write_reg(STREAM_CTR, 9, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
        // Somebody is measuring: three accesses since the clear.
        CtrlRegs(Arc::clone(&saved.shared))
            .write_reg(CTR_ACC, 0, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
        for _ in 0..3 {
            xip(&saved, 0, 0).unwrap();
        }

        let (restored, _other) = board();
        crate::dev::rp2::round_trip(&saved, &restored);
        // One lock at a time: all are DEVICE rank.
        let direct = saved.shared.direct.lock().clone();
        assert_eq!(direct, *restored.shared.direct.lock());
        assert_ne!(direct, Direct::reset());
        assert_eq!(direct.tx.len(), 1);
        assert_eq!(direct.rx.len(), 1);
        let (m, atrans, ctrl) = {
            let xip = saved.shared.xip.read();
            (xip.m, xip.atrans, xip.ctrl)
        };
        let xip = restored.shared.xip.read();
        assert_eq!((m, atrans, ctrl), (xip.m, xip.atrans, xip.ctrl));
        assert!(!xip.direct);
        assert!(xip.counting, "and still measuring");
        drop(xip);
        assert_eq!(restored.shared.accesses.load(Ordering::Relaxed), 3);
        // The claim on the chip select came back without an edge.
        assert_eq!(restored.shared.bus.selected(), Some(ChipSelect(0)));
        Device::reset(&restored, ResetKind::Cold);
        assert_eq!(restored.shared.bus.selected(), None);
        assert_eq!(reg(&restored, DIRECT_CSR), CSR_RESET | CSR_TXEMPTY | CSR_RXEMPTY);
    }
}
