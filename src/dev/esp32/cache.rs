//! The external-memory caches' MMUs: virtual pages of the instruction and
//! data buses onto the SPI flash and PSRAM arrays.
//!
//! # The ESP32 (`esp32.cache`; TRM v5.9 §4.3.2.2 "External Memory")
//!
//! The flash is reached through four virtual windows of 64 KiB pages — VAddr0
//! `0x3f40_0000` on the data bus, VAddr1–3 `0x4000_0000`/`0x4040_0000`/
//! `0x4080_0000` on the instruction bus (Table 4.3-9; the first 776 KiB of
//! VAddr1 are internal memory, so the instruction window here starts at
//! `0x400c_2000`) — and the PSRAM through VAddrRAM, `0x3f80_0000`, in 32 KiB
//! pages. Each page has an MMU entry, a 32-bit register: bits 7:0 the
//! physical page, bit 8 set for "invalid" (§4.3.2.2). The entries are one
//! table of 4096 words at `0x3ff1_0000`, and each CPU has its own mappings —
//! the APP CPU's entry numbers are the PRO CPU's plus 2048 (Tables 4.3-10,
//! 4.3-11). For processes with PID 0/1, which is every process here (no PID
//! controller is modelled): VAddr0 from entry 0, VAddr1 from 64, VAddr2 from
//! 128, VAddr3 from 192; the PSRAM's L entries from 1152 for the PRO CPU and
//! its R entries from 3200 for the APP CPU, which is "normal mode"
//! (Table 4.3-18). The low-high and even-odd PSRAM modes and the special
//! single-IRAM mode are not modelled.
//!
//! Which CPU is asking is the requester an access carries
//! ([`MemAttrs::requester`]): the machine file names the two cores in
//! `processors = [pro, app]`, resolved at bind time. Anything else — a DMA
//! engine, a debugger — sees the PRO CPU's mappings.
//!
//! # The ESP32-S3 (`esp32s3.cache`; TRM v1.8 §4.3.3 and the cache chapter)
//!
//! One MMU of 512 entries at `0x600c_5000` serves both buses — the
//! instruction bus at `0x4200_0000` and the data bus at `0x3c00_0000`, 32 MiB
//! each — with an entry per 64 KiB page of the low 25 address bits
//! (`soc/ext_mem_defs.h`: `SOC_MMU_VADDR_MASK` `0x1ffffff`, 512 entries).
//! Bits 13:0 are the physical page, bit 14 "invalid", and bit 15 picks the
//! PSRAM over the flash (`SOC_MMU_ACCESS_SPIRAM`), so the octal PSRAM in the
//! package is mapped through the same table as the flash. Both cores share
//! it.
//!
//! # The arrays
//!
//! The flash is the `flash.spinor` at chip select 0 on the SPI bus named by
//! `bus`, the PSRAM the `psram.qspi` at chip select 1, and the cache reads
//! their arrays directly ([`SpiSlave::memory`](crate::bus::spi::SpiSlave::memory)),
//! as a cache line fill does without the frame-level detail. Flash through
//! the cache is read-only — a store faults — and PSRAM is read-write. An
//! access through an invalid entry, or past the end of an array, is a bus
//! error (on silicon the cache stalls or raises an exception; either way
//! the program has gone wrong).
//!
//! There is no cache *content* to model: every access reads the array, so
//! a flush is trivially complete and a write-back cache never holds a stale
//! line. What the firmware sees is the mapping, which is what this is.
//! Transparent flash decryption (flash encryption) is not modelled.
//!
//! # The processors' direct path
//!
//! Nearly every instruction either board runs comes through here, so a
//! window that is a device on the bus costs a call into it per fetch — and
//! the bus's topology guard per fetch, which under `parallel` threading both
//! cores take on every instruction and bounce between them. So each window
//! is also a **filter** (`core::space::passage`): it publishes, page by
//! page, where it would read exactly the array and nothing else, and the
//! processors' caches read the array there themselves. Behind each window is
//! a small space of its own holding, at each such page's window offset, an
//! alias of the page of the array the MMU puts there. A page is published
//! only where the PRO and APP CPUs' entries agree — everybody else reads
//! through the PRO CPU's — and the whole of it lies inside the array; flash
//! pages for loads and fetches, PSRAM pages for stores too. Anything else is
//! the window's, as before.
//!
//! The contract is the passage's: what is published is withdrawn before the
//! entry that falsifies it is stored, and published again once the space
//! behind matches the table. Nothing of it is in a snapshot; a load works it
//! out again from the table.

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::Chip;
use crate::bus::spi::{ChipSelect, SpiBus, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{
    AccessConstraints, AddressSpace, Clear, Mapping, MappingId, MemAttrs, MemOps, MemResult, Perms,
    RamStore, Region, RegionRef, RequesterId, Transparency,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU32, AtomicU64, Mutex, Ordering};
use crate::machine::{BindCtx, Instance};

/// The ESP32 class's name.
pub const CLASS_NAME: &str = "esp32.cache";
/// The ESP32-S3 class's name.
pub const S3_CLASS_NAME: &str = "esp32s3.cache";

const STATE_VERSION: u32 = 1;

/// The ESP32's data-bus flash window, VAddr0.
pub const ESP32_DROM: u64 = 0x3f40_0000;
/// The ESP32's instruction-bus flash window as mapped: VAddr1 past internal
/// memory, through VAddr3.
pub const ESP32_IROM: u64 = 0x400c_2000;
/// Its end.
pub const ESP32_IROM_END: u64 = 0x40c0_0000;
/// The ESP32's PSRAM window, VAddrRAM.
pub const ESP32_PSRAM: u64 = 0x3f80_0000;
/// The S3's instruction-bus window.
pub const S3_IBUS: u64 = 0x4200_0000;
/// The S3's data-bus window.
pub const S3_DBUS: u64 = 0x3c00_0000;

const ESP32_ENTRIES: usize = 4096;
const S3_ENTRIES: usize = 512;
const ESP32_INVALID: u32 = 1 << 8;
const S3_INVALID: u32 = 1 << 14;
const S3_SPIRAM: u32 = 1 << 15;

/// Which window an access came through.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Win {
    /// ESP32 VAddr0..3 by its base, or the S3's buses.
    Flash(u64),
    /// The ESP32's VAddrRAM.
    Psram,
}

/// What every fetch through the cache reads, kept so that two cores fetching
/// at once share nothing they write.
///
/// Every instruction a core runs from flash comes through here, so this is
/// the board's hottest path, and it used to take three locks a byte — the
/// table's, the arrays' and the cores'. Under `parallel` threading the two
/// cores took the same three locks for every fetch, and the line each lock
/// lives on bounced between them on every one. So the table is a row of
/// atomics (a fetch only loads it), the cores' requesters are atomics, and
/// each accessor finds the arrays through a lock of its own.
struct Shared {
    chip: Chip,
    bus: Arc<SpiBus>,
    /// The MMU entries. Each one is a register on its own, written by one
    /// store, so relaxed loads and stores are exactly what the table is.
    mmu: Vec<AtomicU32>,
    /// The arrays at chip selects 0 and 1, once found: one copy for the PRO
    /// CPU, one for the APP CPU and one for everybody else ([`Shared::core`]),
    /// so that no lock here is taken by two cores.
    arrays: [Lane; 3],
    /// The PRO and APP CPUs' requesters, [`NO_CORE`] for none.
    cores: [AtomicU64; 2],
    processors: Vec<String>,
    /// Per window, in the order [`Cache::with_bus`] makes them, what it
    /// publishes to the processors' caches (the module documentation's
    /// "direct path").
    fast: Vec<Fast>,
    /// The arrays at chip selects 0 and 1 as regions to alias pages of,
    /// once found.
    containers: Mutex<[Option<RegionRef>; 2]>,
}

/// One window's direct path ([`Shared::fast`]).
struct Fast {
    win: Win,
    base: u64,
    len: u64,
    /// What the window publishes as passing straight to `down`.
    through: Arc<Transparency>,
    /// At each published page's window offset, an alias of the array.
    down: Arc<AddressSpace>,
    /// The aliases mapped in `down` now.
    ids: Mutex<Vec<MappingId>>,
    /// A rebuild is under way: another one asked for meanwhile is left to it
    /// ([`Shared::refresh`]).
    busy: AtomicBool,
    /// The table changed since the rebuild under way read it.
    dirty: AtomicBool,
    /// The last rebuild left a page out for want of its array, or could not
    /// have the space behind: the next access through the window tries again.
    wanting: AtomicBool,
}

/// A stretch of a window that reads one stretch of one array.
#[derive(Debug, Clone, Copy)]
struct Run {
    /// Window offset.
    offset: u64,
    cs: u8,
    /// Array offset.
    phys: u64,
    len: u64,
}

/// A core slot with no requester in it.
const NO_CORE: u64 = u64::MAX;

/// One accessor's copy of the arrays ([`Shared::arrays`]), alone on its
/// cache lines: three locks side by side would share one line, and two
/// cores taking "their own" lock would bounce it between them all the same.
#[repr(align(128))]
struct Lane(Mutex<[Option<Arc<RamStore>>; 2]>);

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("chip", &self.chip)
            .finish_non_exhaustive()
    }
}

impl Shared {
    fn entries(chip: Chip) -> usize {
        match chip {
            Chip::Esp32 => ESP32_ENTRIES,
            Chip::Esp32S3 => S3_ENTRIES,
        }
    }

    fn invalid_entry(chip: Chip) -> u32 {
        match chip {
            Chip::Esp32 => ESP32_INVALID,
            Chip::Esp32S3 => S3_INVALID,
        }
    }

    fn invalid_table(chip: Chip) -> Vec<AtomicU32> {
        let v = Self::invalid_entry(chip);
        (0..Self::entries(chip))
            .map(|_| AtomicU32::new(v))
            .collect()
    }

    /// Every entry back to invalid.
    fn invalidate(&self) {
        let v = Self::invalid_entry(self.chip);
        for e in &self.mmu {
            e.store(v, Ordering::Relaxed);
        }
    }

    /// MMU entry `n`.
    fn entry(&self, n: usize) -> Option<u32> {
        self.mmu.get(n).map(|e| e.load(Ordering::Relaxed))
    }

    /// `f` of the array at chip select `cs`, found the first time `who`
    /// wants it ([`Shared::arrays`]), or `None` with no array there.
    ///
    /// Lent rather than cloned: an `Arc` clone is a write to the count the
    /// other core's clone writes too.
    fn with_array<T>(&self, who: usize, cs: u8, f: impl FnOnce(&RamStore) -> T) -> Option<T> {
        let mine = &self.arrays[who].0;
        {
            let arrays = mine.lock();
            if let Some(store) = arrays[cs as usize].as_deref() {
                return Some(f(store));
            }
        }
        // The fabric's lock ranks above this one: ask with nothing held.
        let store = self
            .bus
            .slave(ChipSelect(cs))
            .and_then(|s| s.memory())
            .map(|m| m.store)?;
        let out = f(&store);
        mine.lock()[cs as usize] = Some(store);
        Some(out)
    }

    /// Who an access belongs to: 0 for the PRO CPU, 1 for the APP CPU, 2
    /// for anything else. Only the APP CPU's mappings differ, so the
    /// mapping a caller translates through is `min(who, 1)` with 2 going to
    /// 0 — what [`Shared::mappings`] says.
    fn core(&self, attrs: MemAttrs) -> usize {
        let id = u64::from(attrs.requester.0);
        let pro = self.cores[0].load(Ordering::Relaxed);
        let app = self.cores[1].load(Ordering::Relaxed);
        if id == pro {
            0
        } else if id == app {
            1
        } else {
            2
        }
    }

    /// The set of mappings accessor `who` translates through: 1 for the APP
    /// CPU, 0 for everybody else.
    fn mappings(who: usize) -> usize {
        usize::from(who == 1)
    }

    /// Set the PRO and APP CPUs' requesters.
    fn set_cores(&self, ids: [Option<RequesterId>; 2]) {
        for (slot, id) in self.cores.iter().zip(ids) {
            slot.store(id.map_or(NO_CORE, |r| u64::from(r.0)), Ordering::Relaxed);
        }
    }

    /// The window index of every window entry `idx` of the table maps.
    fn windows_of(&self, idx: usize) -> &'static [usize] {
        match self.chip {
            // One table serves both buses.
            Chip::Esp32S3 => &[0, 1],
            Chip::Esp32 => {
                let psram = |first: usize| (first..first + 128).contains(&idx);
                if psram(1152) || psram(3200) {
                    &[2]
                } else {
                    match idx % 2048 {
                        0..64 => &[0],
                        64..256 => &[1],
                        _ => &[],
                    }
                }
            }
        }
    }

    /// Stop publishing anything through window `w`: before an entry it
    /// published from changes.
    fn withdraw(&self, w: usize) {
        if let Some(fast) = self.fast.get(w) {
            fast.through.publish(Vec::new());
        }
    }

    /// Bring window `w`'s direct path into line with the table. With no
    /// lock of this device held, and nothing of the space the window is in
    /// taken: the space behind is the window's own, and it is taken only if
    /// it is free.
    fn refresh(&self, w: usize) {
        let Some(fast) = self.fast.get(w) else {
            return;
        };
        fast.dirty.store(true, Ordering::Release);
        if fast.busy.swap(true, Ordering::Acquire) {
            // The rebuild under way sees `dirty` and goes round again.
            return;
        }
        loop {
            fast.dirty.store(false, Ordering::Release);
            self.rebuild(fast);
            fast.busy.store(false, Ordering::Release);
            if !fast.dirty.load(Ordering::Acquire) || fast.busy.swap(true, Ordering::Acquire) {
                break;
            }
        }
    }

    /// Every window's [`Shared::refresh`].
    fn refresh_all(&self) {
        for w in 0..self.fast.len() {
            self.withdraw(w);
            self.refresh(w);
        }
    }

    /// The array at chip select `cs` as a region to alias, found the first
    /// time it is wanted. A container, so that an alias of it is a fixed
    /// window rather than one that could slide without a retopology.
    fn container(&self, cs: u8) -> Option<RegionRef> {
        if let Some(found) = self.containers.lock()[cs as usize].clone() {
            return Some(found);
        }
        // The fabric's lock ranks above this one: ask with nothing held.
        let store = self
            .bus
            .slave(ChipSelect(cs))
            .and_then(|s| s.memory())
            .map(|m| m.store)?;
        let found: RegionRef = Arc::new(Region::container(
            "esp32-cache.array",
            store.len(),
            alloc::vec![Mapping::new(
                Arc::new(Region::ram("esp32-cache.store", store)),
                0,
            )],
        ));
        self.containers.lock()[cs as usize] = Some(Arc::clone(&found));
        Some(found)
    }

    /// Where window `fast` reads one array straight through, by the table
    /// as it stands: every page the PRO and APP CPUs map alike, onto an
    /// array that holds the whole page, joined where they are contiguous.
    fn runs(&self, fast: &Fast) -> Vec<Run> {
        let mut out: Vec<Run> = Vec::new();
        let mut o = 0;
        while o < fast.len {
            let vaddr = fast.base + o;
            let seg = self.page_left(fast.win, vaddr).min(fast.len - o);
            let pro = self.translate(fast.win, vaddr, 0);
            let alike = match self.chip {
                Chip::Esp32 => pro == self.translate(fast.win, vaddr, 1),
                Chip::Esp32S3 => true,
            };
            if let (Some((cs, phys)), true) = (pro, alike)
                && self
                    .with_array(2, cs, |store| phys.saturating_add(seg) <= store.len())
                    .unwrap_or(false)
            {
                match out.last_mut() {
                    Some(run)
                        if run.cs == cs
                            && run.offset + run.len == o
                            && run.phys + run.len == phys =>
                    {
                        run.len += seg;
                    }
                    _ => out.push(Run {
                        offset: o,
                        cs,
                        phys,
                        len: seg,
                    }),
                }
            }
            o += seg;
        }
        out
    }

    /// Map in `fast`'s space what [`Shared::runs`] finds, and publish it.
    fn rebuild(&self, fast: &Fast) {
        let runs = self.runs(fast);
        let mut wanting = false;
        let mut targets: [Option<RegionRef>; 2] = [None, None];
        for cs in 0..2u8 {
            if runs.iter().any(|r| r.cs == cs) {
                targets[cs as usize] = self.container(cs);
                wanting |= targets[cs as usize].is_none();
            }
        }
        let old = core::mem::take(&mut *fast.ids.lock());
        let Some(mut topo) = fast.down.try_topology() else {
            // Somebody is reading the space behind: publish nothing, which
            // is always right, and try again at the next access.
            *fast.ids.lock() = old;
            fast.wanting.store(true, Ordering::Relaxed);
            return;
        };
        for id in old {
            // The only error is "not a mapping of this space", and every id
            // came from this space.
            let _ = topo.unmap(id);
        }
        let mut ids = Vec::with_capacity(runs.len());
        let mut clear = Vec::with_capacity(runs.len());
        for run in runs {
            let Some(target) = targets[run.cs as usize].as_ref() else {
                continue;
            };
            let Ok(span) = Region::alias("esp32-cache.page", Arc::clone(target), run.phys, run.len)
            else {
                continue;
            };
            // A page of PSRAM takes a store as the window would; a page of
            // flash faults one, which only the window can do.
            let perms = if run.cs == 0 {
                Perms::READ.union(Perms::EXEC)
            } else {
                Perms::RWX
            };
            let Ok(id) = topo.map_with(Mapping::new(Arc::new(span), run.offset).with_perms(perms))
            else {
                continue;
            };
            ids.push(id);
            clear.push(Clear::new(run.offset, run.len, perms));
        }
        drop(topo);
        *fast.ids.lock() = ids;
        fast.wanting.store(wanting, Ordering::Relaxed);
        if !fast.dirty.load(Ordering::Acquire) {
            fast.through.publish(clear);
        }
    }

    /// How many bytes from `vaddr` lie on its page, in `win`.
    fn page_left(&self, win: Win, vaddr: u64) -> u64 {
        let size: u64 = match (self.chip, win) {
            (Chip::Esp32, Win::Psram) => 0x8000,
            _ => 0x1_0000,
        };
        size - (vaddr & (size - 1))
    }

    /// Translate one byte's virtual address: `(chip select, physical)`.
    fn translate(&self, win: Win, vaddr: u64, core: usize) -> Option<(u8, u64)> {
        let mmu = &self.mmu;
        match (self.chip, win) {
            (Chip::Esp32, Win::Flash(_)) => {
                let (first, base) = if vaddr >= 0x4080_0000 {
                    (192, 0x4080_0000)
                } else if vaddr >= 0x4040_0000 {
                    (128, 0x4040_0000)
                } else if vaddr >= 0x4000_0000 {
                    (64, 0x4000_0000)
                } else {
                    (0, ESP32_DROM)
                };
                let idx = core * 2048 + first + ((vaddr - base) >> 16) as usize;
                let e = mmu.get(idx)?.load(Ordering::Relaxed);
                (e & ESP32_INVALID == 0)
                    .then(|| (0, (u64::from(e & 0xff) << 16) | (vaddr & 0xffff)))
            }
            (Chip::Esp32, Win::Psram) => {
                let first = if core == 1 { 3200 } else { 1152 };
                let idx = first + ((vaddr - ESP32_PSRAM) >> 15) as usize;
                let e = mmu.get(idx)?.load(Ordering::Relaxed);
                (e & ESP32_INVALID == 0)
                    .then(|| (1, (u64::from(e & 0xff) << 15) | (vaddr & 0x7fff)))
            }
            (Chip::Esp32S3, _) => {
                let idx = ((vaddr & 0x1ff_ffff) >> 16) as usize;
                let e = mmu.get(idx)?.load(Ordering::Relaxed);
                if e & S3_INVALID != 0 {
                    return None;
                }
                let cs = u8::from(e & S3_SPIRAM != 0);
                Some((cs, (u64::from(e & 0x3fff) << 16) | (vaddr & 0xffff)))
            }
        }
    }

    fn access(
        &self,
        win: Win,
        base: u64,
        offset: u64,
        buf: &mut [u8],
        write: Option<&[u8]>,
        attrs: MemAttrs,
    ) -> MemResult {
        let who = self.core(attrs);
        let core = Self::mappings(who);
        // The whole access at once when it stays on one page and inside the
        // array, which is every fetch and every aligned load: one
        // translation, one array, one copy. Anything else goes byte by byte,
        // as every access used to, so that an access straddling two pages,
        // or running off the end of an array part-way, does exactly what it
        // always did.
        let first = base + offset;
        if buf.len() as u64 <= self.page_left(win, first)
            && let Some((cs, phys)) = self.translate(win, first, core)
            && let Some(Some(done)) = self.with_array(who, cs, |store| {
                (phys.saturating_add(buf.len() as u64) <= store.len()).then(|| match write {
                    Some(_) if cs == 0 => Err(BusError::BadAccess),
                    Some(src) => store.write_at(phys, src),
                    None => store.read_at(phys, buf),
                })
            })
        {
            return done;
        }
        for i in 0..buf.len() {
            let vaddr = base + offset + i as u64;
            let (cs, phys) = self
                .translate(win, vaddr, core)
                .ok_or(BusError::Unassigned)?;
            self.with_array(who, cs, |store| {
                if phys >= store.len() {
                    return Err(BusError::Unassigned);
                }
                match write {
                    Some(src) => {
                        if cs == 0 {
                            // Flash through the cache is read-only.
                            return Err(BusError::BadAccess);
                        }
                        store.write_at(phys, &src[i..=i])
                    }
                    None => store.read_at(phys, &mut buf[i..=i]),
                }
            })
            .ok_or(BusError::Unassigned)??;
        }
        Ok(())
    }
}

/// One window onto the cache.
struct View {
    shared: Arc<Shared>,
    win: Win,
    base: u64,
    /// Which of [`Shared::fast`] is this window's.
    fast: usize,
}

impl View {
    /// A rebuild that wanted something it could not have is tried again.
    #[inline]
    fn retry(&self) {
        if self.shared.fast[self.fast].wanting.load(Ordering::Relaxed) {
            self.shared.refresh(self.fast);
        }
    }
}

impl fmt::Debug for View {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("View").field("base", &self.base).finish()
    }
}

impl MemOps for View {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        self.retry();
        self.shared
            .access(self.win, self.base, offset, dst, None, attrs)
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        self.retry();
        let mut scratch = alloc::vec![0u8; src.len()];
        self.shared
            .access(self.win, self.base, offset, &mut scratch, Some(src), attrs)
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::ANY
    }

    /// The window forwards, at the same offset, to the space behind it
    /// wherever it publishes a page clear — the module documentation's
    /// "direct path".
    fn transparency(&self) -> Option<Arc<Transparency>> {
        Some(Arc::clone(&self.shared.fast[self.fast].through))
    }

    fn steady_read(&self, _offset: u64, _len: u64) -> bool {
        // An array changes only through a bus write or a flash program,
        // never with the passage of time.
        true
    }

    fn plain_write(&self, _offset: u64, _len: u64) -> bool {
        self.win == Win::Psram || self.shared.chip == Chip::Esp32S3
    }
}

/// The MMU table as registers.
struct Table(Arc<Shared>);

impl fmt::Debug for Table {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Table").finish_non_exhaustive()
    }
}

impl MemOps for Table {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        let v = self
            .0
            .entry((offset / 4) as usize)
            .ok_or(BusError::Unassigned)?;
        dst.copy_from_slice(&v.to_le_bytes());
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 || !offset.is_multiple_of(4) || attrs.debug {
            return Err(BusError::BadAccess);
        }
        let v = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        let mask = match self.0.chip {
            Chip::Esp32 => 0x1ff,
            Chip::Esp32S3 => 0xffff,
        };
        let idx = (offset / 4) as usize;
        self.0.set(idx, v & mask)
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

impl Shared {
    /// Store MMU entry `idx`, keeping the windows' direct paths true to it.
    fn set(&self, idx: usize, value: u32) -> MemResult {
        let slot = self.mmu.get(idx).ok_or(BusError::Unassigned)?;
        if slot.load(Ordering::Relaxed) == value {
            return Ok(());
        }
        let windows = self.windows_of(idx);
        for &w in windows {
            self.withdraw(w);
        }
        slot.store(value, Ordering::Relaxed);
        for &w in windows {
            self.refresh(w);
        }
        Ok(())
    }
}

/// A cache MMU.
pub struct Cache {
    shared: Arc<Shared>,
    regions: Vec<(&'static str, RegionRef)>,
}

impl fmt::Debug for Cache {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Cache")
            .field("shared", &self.shared)
            .finish_non_exhaustive()
    }
}

impl Cache {
    /// A cache for `chip` over the arrays on `bus`, its cores named by
    /// `processors` (machine-file paths, PRO first).
    #[must_use]
    pub fn with_bus(chip: Chip, bus: Arc<SpiBus>, processors: Vec<String>) -> Cache {
        // The windows, in the order `Shared::windows_of` numbers them.
        let windows: Vec<(Win, u64, u64, &'static str)> = match chip {
            Chip::Esp32 => alloc::vec![
                (Win::Flash(ESP32_DROM), ESP32_DROM, 0x40_0000, "drom"),
                (
                    Win::Flash(ESP32_IROM),
                    ESP32_IROM,
                    ESP32_IROM_END - ESP32_IROM,
                    "irom"
                ),
                (Win::Psram, ESP32_PSRAM, 0x40_0000, "psram"),
            ],
            Chip::Esp32S3 => alloc::vec![
                (Win::Flash(S3_IBUS), S3_IBUS, 0x200_0000, "ibus"),
                (Win::Flash(S3_DBUS), S3_DBUS, 0x200_0000, "dbus"),
            ],
        };
        let fast = windows
            .iter()
            .map(|&(win, base, len, name)| {
                let down = Arc::new(AddressSpace::new(alloc::format!("esp32-cache.{name}"), 32));
                let through = Arc::new(Transparency::new());
                through.attach(&down);
                Fast {
                    win,
                    base,
                    len,
                    through,
                    down,
                    ids: Mutex::new(Vec::new()),
                    busy: AtomicBool::new(false),
                    dirty: AtomicBool::new(false),
                    wanting: AtomicBool::new(false),
                }
            })
            .collect();
        let shared = Arc::new(Shared {
            chip,
            bus,
            mmu: Shared::invalid_table(chip),
            arrays: core::array::from_fn(|_| Lane(Mutex::new([None, None]))),
            cores: [AtomicU64::new(NO_CORE), AtomicU64::new(NO_CORE)],
            processors,
            fast,
            containers: Mutex::new([None, None]),
        });
        let mut regions: Vec<(&'static str, RegionRef)> = windows
            .iter()
            .enumerate()
            .map(|(fast, &(win, base, len, name))| {
                let view = View {
                    shared: Arc::clone(&shared),
                    win,
                    base,
                    fast,
                };
                let region: RegionRef =
                    Arc::new(Region::io(name, len, Arc::new(view) as Arc<dyn MemOps>));
                (name, region)
            })
            .collect();
        let table_len = 4 * Shared::entries(chip) as u64;
        regions.push((
            "mmu",
            Arc::new(Region::io(
                "mmu",
                table_len,
                Arc::new(Table(Arc::clone(&shared))) as Arc<dyn MemOps>,
            )),
        ));
        Cache { shared, regions }
    }

    fn from_props(chip: Chip, props: &Props) -> Result<Cache> {
        let mut r = props.reader();
        let bus_name = r.or_str("bus", "flash")?.to_string();
        let processors = match r.optional_list("processors")? {
            Some(list) => list
                .iter()
                .map(|v| Ok(v.to_link("processors")?.as_str().to_string()))
                .collect::<Result<Vec<_>>>()?,
            None => Vec::new(),
        };
        r.finish()?;
        if processors.len() > 2 {
            return Err(Error::Property(String::from(
                "a cache serves two processors at most: `processors = [pro, app]`",
            )));
        }
        let bus = buses::attach(props, &bus_name)?;
        Ok(Cache::with_bus(chip, bus, processors))
    }

    /// Build the ESP32's from properties: `bus` (default `"flash"`) and
    /// `processors`.
    ///
    /// # Errors
    ///
    /// An unknown or ill-typed property.
    pub fn new_esp32(props: &Props) -> Result<Cache> {
        Cache::from_props(Chip::Esp32, props)
    }

    /// Build the ESP32-S3's from properties.
    ///
    /// # Errors
    ///
    /// An unknown or ill-typed property.
    pub fn new_esp32s3(props: &Props) -> Result<Cache> {
        Cache::from_props(Chip::Esp32S3, props)
    }

    /// MMU entry `n`.
    #[must_use]
    pub fn entry(&self, n: usize) -> Option<u32> {
        self.shared.entry(n)
    }

    /// Set MMU entry `n`, as a bootloader does.
    pub fn set_entry(&self, n: usize, value: u32) {
        let _ = self.shared.set(n, value);
    }

    /// Tell the cache which requesters are the PRO and APP CPUs.
    pub fn set_cores(&self, pro: Option<RequesterId>, app: Option<RequesterId>) {
        self.shared.set_cores([pro, app]);
    }
}

const PROPS: &[PropertySpec] = &[
    PropertySpec {
        name: "bus",
        kind: ValueKind::Str,
        required: false,
        summary: "the SPI bus the flash (cs 0) and PSRAM (cs 1) are on (default `flash`)",
    },
    PropertySpec {
        name: "processors",
        kind: ValueKind::List,
        required: false,
        summary: "the PRO and APP cores, `[pro, app]`, whose mappings differ (ESP32)",
    },
];

/// The `esp32.cache` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32 flash and PSRAM cache MMU: per-CPU 64 KiB flash pages and 32 KiB PSRAM pages",
    properties: PROPS,
    construct: |props| Ok(Box::new(Cache::new_esp32(props)?)),
};

/// The `esp32s3.cache` class.
pub static S3_CLASS: DeviceClass = DeviceClass {
    name: S3_CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32-S3 cache MMU: one table of 64 KiB pages onto the flash and the PSRAM for both buses",
    properties: PROPS,
    construct: |props| Ok(Box::new(Cache::new_esp32s3(props)?)),
};

impl Device for Cache {
    fn class(&self) -> &'static DeviceClass {
        match self.shared.chip {
            Chip::Esp32 => &CLASS,
            Chip::Esp32S3 => &S3_CLASS,
        }
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        if kind.is_power_on() {
            for w in 0..self.shared.fast.len() {
                self.shared.withdraw(w);
            }
            self.shared.invalidate();
            self.shared.refresh_all();
        }
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        self.regions
            .iter()
            .find(|(n, _)| *n == name)
            .map(|(_, r)| Arc::clone(r))
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        for v in &self.shared.mmu {
            w.write_u32(v.load(Ordering::Relaxed))?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        // Read whole before any of it is applied, so a short chunk leaves
        // the table as it was.
        let mut table = Vec::with_capacity(self.shared.mmu.len());
        for _ in 0..self.shared.mmu.len() {
            table.push(r.read_u32()?);
        }
        for w in 0..self.shared.fast.len() {
            self.shared.withdraw(w);
        }
        for (slot, v) in self.shared.mmu.iter().zip(table) {
            slot.store(v, Ordering::Relaxed);
        }
        self.shared.refresh_all();
        Ok(())
    }
}

impl Instance for Cache {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let mut ids = [None, None];
        for (i, path) in self.shared.processors.iter().enumerate() {
            ids[i] = Some(ctx.peer(path)?.requester());
        }
        self.shared.set_cores(ids);
        Ok(())
    }
}

/// Add both classes to a registry.
///
/// # Errors
///
/// If something already claimed a name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)?;
    registry.add(&S3_CLASS)
}

/// Bind both classes into the machine graph.
///
/// # Errors
///
/// If a class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Cache::new_esp32(props)?)))?;
    bindings.bind(S3_CLASS_NAME, |props| {
        Ok(Arc::new(Cache::new_esp32s3(props)?))
    })
}

/// The validator's view of both classes.
#[must_use]
pub fn schemas() -> Vec<crate::machine::validate::ClassSchema> {
    use crate::machine::validate::{ClassSchema, PropSchema};
    let common = |s: ClassSchema| {
        s.prop(PropSchema::new("bus", ValueKind::Str))
            .prop(PropSchema::new("processors", ValueKind::List))
            .region("mmu")
    };
    alloc::vec![
        common(ClassSchema::new(CLASS_NAME))
            .region("drom")
            .region("irom")
            .region("psram"),
        common(ClassSchema::new(S3_CLASS_NAME))
            .region("ibus")
            .region("dbus"),
    ]
}

#[cfg(test)]
mod tests;
