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
    AccessConstraints, MemAttrs, MemOps, MemResult, RamStore, Region, RegionRef, RequesterId,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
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

struct Shared {
    chip: Chip,
    bus: Arc<SpiBus>,
    mmu: Mutex<Vec<u32>>,
    arrays: Mutex<[Option<Arc<RamStore>>; 2]>,
    cores: Mutex<[Option<RequesterId>; 2]>,
    processors: Vec<String>,
}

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

    fn invalid_table(chip: Chip) -> Vec<u32> {
        let v = match chip {
            Chip::Esp32 => ESP32_INVALID,
            Chip::Esp32S3 => S3_INVALID,
        };
        alloc::vec![v; Self::entries(chip)]
    }

    /// The array at chip select `cs`, found the first time it is wanted.
    fn array(&self, cs: u8) -> Option<Arc<RamStore>> {
        if let Some(store) = self.arrays.lock()[cs as usize].clone() {
            return Some(store);
        }
        // The fabric's lock ranks above this one: ask with nothing held.
        let store = self
            .bus
            .slave(ChipSelect(cs))
            .and_then(|s| s.memory())
            .map(|m| m.store)?;
        self.arrays.lock()[cs as usize] = Some(Arc::clone(&store));
        Some(store)
    }

    /// Which core an access belongs to: 1 for the APP CPU, else 0.
    fn core(&self, attrs: MemAttrs) -> usize {
        let cores = self.cores.lock();
        usize::from(cores[1] == Some(attrs.requester) && cores[0] != Some(attrs.requester))
    }

    /// Translate one byte's virtual address: `(chip select, physical)`.
    fn translate(&self, win: Win, vaddr: u64, core: usize) -> Option<(u8, u64)> {
        let mmu = self.mmu.lock();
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
                let e = *mmu.get(idx)?;
                (e & ESP32_INVALID == 0)
                    .then(|| (0, (u64::from(e & 0xff) << 16) | (vaddr & 0xffff)))
            }
            (Chip::Esp32, Win::Psram) => {
                let first = if core == 1 { 3200 } else { 1152 };
                let idx = first + ((vaddr - ESP32_PSRAM) >> 15) as usize;
                let e = *mmu.get(idx)?;
                (e & ESP32_INVALID == 0)
                    .then(|| (1, (u64::from(e & 0xff) << 15) | (vaddr & 0x7fff)))
            }
            (Chip::Esp32S3, _) => {
                let idx = ((vaddr & 0x1ff_ffff) >> 16) as usize;
                let e = *mmu.get(idx)?;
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
        let core = self.core(attrs);
        for i in 0..buf.len() {
            let vaddr = base + offset + i as u64;
            let (cs, phys) = self
                .translate(win, vaddr, core)
                .ok_or(BusError::Unassigned)?;
            let store = self.array(cs).ok_or(BusError::Unassigned)?;
            if phys >= store.len() {
                return Err(BusError::Unassigned);
            }
            match write {
                Some(src) => {
                    if cs == 0 {
                        // Flash through the cache is read-only.
                        return Err(BusError::BadAccess);
                    }
                    store.write_at(phys, &src[i..=i])?;
                }
                None => store.read_at(phys, &mut buf[i..=i])?,
            }
        }
        Ok(())
    }
}

/// One window onto the cache.
struct View {
    shared: Arc<Shared>,
    win: Win,
    base: u64,
}

impl fmt::Debug for View {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("View").field("base", &self.base).finish()
    }
}

impl MemOps for View {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        self.shared
            .access(self.win, self.base, offset, dst, None, attrs)
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let mut scratch = alloc::vec![0u8; src.len()];
        self.shared
            .access(self.win, self.base, offset, &mut scratch, Some(src), attrs)
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::ANY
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
        let v = *self
            .0
            .mmu
            .lock()
            .get((offset / 4) as usize)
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
        let mut mmu = self.0.mmu.lock();
        let slot = mmu
            .get_mut((offset / 4) as usize)
            .ok_or(BusError::Unassigned)?;
        *slot = v & mask;
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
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
        let shared = Arc::new(Shared {
            chip,
            bus,
            mmu: Mutex::with_rank(LockRank::DEVICE, Shared::invalid_table(chip)),
            arrays: Mutex::new([None, None]),
            cores: Mutex::new([None, None]),
            processors,
        });
        let view =
            |win: Win, base: u64, len: u64, name: &'static str| -> (&'static str, RegionRef) {
                (
                    name,
                    Arc::new(Region::io(
                        name,
                        len,
                        Arc::new(View {
                            shared: Arc::clone(&shared),
                            win,
                            base,
                        }) as Arc<dyn MemOps>,
                    )),
                )
            };
        let mut regions = match chip {
            Chip::Esp32 => alloc::vec![
                view(Win::Flash(ESP32_DROM), ESP32_DROM, 0x40_0000, "drom"),
                view(
                    Win::Flash(ESP32_IROM),
                    ESP32_IROM,
                    ESP32_IROM_END - ESP32_IROM,
                    "irom"
                ),
                view(Win::Psram, ESP32_PSRAM, 0x40_0000, "psram"),
            ],
            Chip::Esp32S3 => alloc::vec![
                view(Win::Flash(S3_IBUS), S3_IBUS, 0x200_0000, "ibus"),
                view(Win::Flash(S3_DBUS), S3_DBUS, 0x200_0000, "dbus"),
            ],
        };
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
        self.shared.mmu.lock().get(n).copied()
    }

    /// Set MMU entry `n`, as a bootloader does.
    pub fn set_entry(&self, n: usize, value: u32) {
        if let Some(slot) = self.shared.mmu.lock().get_mut(n) {
            *slot = value;
        }
    }

    /// Tell the cache which requesters are the PRO and APP CPUs.
    pub fn set_cores(&self, pro: Option<RequesterId>, app: Option<RequesterId>) {
        *self.shared.cores.lock() = [pro, app];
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
            *self.shared.mmu.lock() = Shared::invalid_table(self.shared.chip);
        }
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        self.regions
            .iter()
            .find(|(n, _)| *n == name)
            .map(|(_, r)| Arc::clone(r))
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        for v in self.shared.mmu.lock().iter() {
            w.write_u32(*v)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut table = Shared::invalid_table(self.shared.chip);
        for v in &mut table {
            *v = r.read_u32()?;
        }
        *self.shared.mmu.lock() = table;
        Ok(())
    }
}

impl Instance for Cache {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let mut ids = [None, None];
        for (i, path) in self.shared.processors.iter().enumerate() {
            ids[i] = Some(ctx.peer(path)?.requester());
        }
        *self.shared.cores.lock() = ids;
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
mod tests {
    use super::*;
    use crate::bus::spi::{Format, SpiSlave};
    use crate::dev::esp32::testutil::snapshot_round_trip;

    /// A memory part: just an array on the bus.
    #[derive(Debug)]
    struct Part(Arc<RamStore>, bool);

    impl SpiSlave for Part {
        fn format(&self) -> Format {
            Format::default()
        }
        fn select(&self, _selected: bool) {}
        fn transfer(&self, _mosi: u32) -> u32 {
            0
        }
        fn memory(&self) -> Option<crate::bus::spi::MemoryArray> {
            Some(crate::bus::spi::MemoryArray {
                store: Arc::clone(&self.0),
                writable: self.1,
            })
        }
    }

    fn rig(chip: Chip) -> (Cache, Arc<RamStore>, Arc<RamStore>) {
        let bus = Arc::new(SpiBus::new());
        let flash = Arc::new(RamStore::new(0x40_0000));
        let psram = Arc::new(RamStore::new(0x40_0000));
        bus.attach(ChipSelect(0), Arc::new(Part(Arc::clone(&flash), false)))
            .unwrap();
        bus.attach(ChipSelect(1), Arc::new(Part(Arc::clone(&psram), true)))
            .unwrap();
        let c = Cache::with_bus(chip, bus, Vec::new());
        (c, flash, psram)
    }

    fn rd(
        c: &Cache,
        region: &str,
        off: u64,
        attrs: MemAttrs,
    ) -> core::result::Result<u32, BusError> {
        let r = c.region(region).unwrap();
        let ops = match r.kind() {
            crate::core::space::RegionKind::Io(ops) => Arc::clone(ops),
            _ => unreachable!(),
        };
        let mut b = [0u8; 4];
        ops.read(off, &mut b, attrs)?;
        Ok(u32::from_le_bytes(b))
    }

    #[test]
    fn the_esp32_maps_flash_pages_per_cpu_and_refuses_invalid_ones() {
        let (c, flash, _) = rig(Chip::Esp32);
        flash
            .write_at(0x7_2374, &0xaabb_ccddu32.to_le_bytes())
            .unwrap();
        flash.write_at(0x44_0488 - 0x40_0000, &[0; 4]).unwrap();
        // TRM Example 1: VAddr0 page 0x30 -> flash page 7.
        c.set_entry(0x30, 7);
        assert_eq!(
            rd(&c, "drom", 0x30_2374, MemAttrs::DEFAULT).unwrap(),
            0xaabb_ccdd
        );
        assert!(
            rd(&c, "drom", 0x31_0000, MemAttrs::DEFAULT).is_err(),
            "invalid"
        );
        // The instruction window: 0x400d_0000 is VAddr1 page 13, entry 77.
        c.set_entry(64 + 13, 7);
        assert_eq!(
            rd(&c, "irom", 0x400d_2374 - ESP32_IROM, MemAttrs::DEFAULT).unwrap(),
            0xaabb_ccdd
        );
        // The APP CPU uses entries 2048 up.
        let app = RequesterId(9);
        c.set_cores(Some(RequesterId(8)), Some(app));
        let app_attrs = MemAttrs::DEFAULT.with_requester(app);
        assert!(rd(&c, "drom", 0x30_2374, app_attrs).is_err());
        c.set_entry(2048 + 0x30, 7);
        assert_eq!(rd(&c, "drom", 0x30_2374, app_attrs).unwrap(), 0xaabb_ccdd);
    }

    #[test]
    fn the_esp32_psram_is_read_write_in_32k_pages() {
        let (c, _, psram) = rig(Chip::Esp32);
        c.set_entry(1152 + 2, 0x10);
        let r = c.region("psram").unwrap();
        let crate::core::space::RegionKind::Io(ops) = r.kind() else {
            unreachable!()
        };
        ops.write(0x1_0004, &[1, 2, 3, 4], MemAttrs::DEFAULT)
            .unwrap();
        let mut b = [0u8; 4];
        psram.read_at(0x10 * 0x8000 + 4, &mut b).unwrap();
        assert_eq!(b, [1, 2, 3, 4]);
        // Flash through the cache is read-only.
        c.set_entry(0, 0);
        let d = c.region("drom").unwrap();
        let crate::core::space::RegionKind::Io(ops) = d.kind() else {
            unreachable!()
        };
        assert!(ops.write(0, &[1], MemAttrs::DEFAULT).is_err());
    }

    #[test]
    fn the_s3_maps_flash_and_psram_through_one_table() {
        let (c, flash, psram) = rig(Chip::Esp32S3);
        flash
            .write_at(0x2_0010, &0x1234_5678u32.to_le_bytes())
            .unwrap();
        psram
            .write_at(0x3_0020, &0x9abc_def0u32.to_le_bytes())
            .unwrap();
        c.set_entry(0, 2);
        c.set_entry(5, 3 | S3_SPIRAM);
        assert_eq!(
            rd(&c, "ibus", 0x10, MemAttrs::DEFAULT).unwrap(),
            0x1234_5678
        );
        assert_eq!(
            rd(&c, "dbus", 0x10, MemAttrs::DEFAULT).unwrap(),
            0x1234_5678
        );
        assert_eq!(
            rd(&c, "dbus", 0x5_0020, MemAttrs::DEFAULT).unwrap(),
            0x9abc_def0
        );
        assert!(rd(&c, "dbus", 0x6_0000, MemAttrs::DEFAULT).is_err());
        assert_eq!(c.entry(6), Some(S3_INVALID));
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (c, _, _) = rig(Chip::Esp32);
        c.set_entry(77, 3);
        let (restored, _, _) = rig(Chip::Esp32);
        snapshot_round_trip(&c, &restored, CLASS_NAME, STATE_VERSION);
        assert_eq!(restored.entry(77), Some(3));
    }
}
