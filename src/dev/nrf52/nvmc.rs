//! The nRF52 non-volatile memory controller, with the flash and the UICR it
//! programs (`nrf.nvmc`; nRF52832 PS v1.4 §11–13, nRF52840 PS v1.7 §4.3–4.5).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x400`, `0x408` | `READY`, `READYNEXT`: always 1 here |
//! | `0x504` | `CONFIG.WEN`: 0 read-only, 1 write enabled, 2 erase enabled |
//! | `0x508`, `0x510` | `ERASEPAGE` (also `ERASEPCR1`), `ERASEPCR0`: erase the page at the address written |
//! | `0x50c`, `0x514` | `ERASEALL`, `ERASEUICR`: write 1 |
//! | `0x518`, `0x51c` | `ERASEPAGEPARTIAL`, `ERASEPAGEPARTIALCFG` (reset 10) |
//! | `0x540`…`0x54c` | `ICACHECNF`, `IHIT`, `IMISS`: storage |
//!
//! # The array and the UICR
//!
//! The device publishes two more regions: `flash`, the code array (mapped at
//! zero), and `uicr`, the 4 KiB user configuration page (at `0x10001000`).
//! Each is the shape `st.flash` argues for — a RAM store that answers reads
//! and fetches, so a fetch never calls into a device, overlapped by a
//! write-only handler that applies the controller's rules before it touches
//! the store:
//!
//! * with `CONFIG.WEN` = 1, a word-aligned 32-bit store programs the word —
//!   and programming can only clear bits, so the array keeps `old & new`;
//! * any other store, or one made while writing is not enabled, changes
//!   nothing (the PS leaves both undefined; refusing is the reading that
//!   cannot corrupt a neighbouring word);
//! * an erase, with `CONFIG.WEN` = 2, sets the page — or the whole array and
//!   the UICR for `ERASEALL`, or the UICR for `ERASEUICR` — to `0xff`.
//!
//! A debugger's store ([`MemAttrs::debug`]) is a direct write into the array:
//! a debug probe programs flash through its own access port, not through the
//! AHB, and it is the loader's door.
//!
//! Programming and erasing take no time here (the PS gives 41 µs a word and
//! 85 ms a page): `READY` is never low, and the core does not stall on a
//! store. `ERASEPAGEPARTIAL` erases the whole page at the first slice, where
//! the part needs the slices to add up to a full erase time.
//!
//! Sources: the PS sections above; offsets and reset values from
//! `nrf52840.svd` (nrfx v4.7.1, BSD-3-Clause, © Nordic Semiconductor ASA). No
//! emulator source of any licence was consulted.

use alloc::format;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec;

use crate::core::device::{DeviceClass, PropertySpec, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{
    Mapping, MemAttrs, MemOps, MemResult, Perms, RamStore, Region, RegionRef,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU32, LockRank, Mutex, Ordering};
use crate::dev::nrf52::periph::{self, Block, COMMON_PROPERTIES, Ctx, Peripheral};
use crate::machine::validate::PropSchema;

const CLASS_NAME: &str = "nrf.nvmc";
const STATE_VERSION: u32 = 1;

const READY: u32 = 0x400;
const READYNEXT: u32 = 0x408;
const CONFIG: u32 = 0x504;
const ERASEPAGE: u32 = 0x508;
const ERASEALL: u32 = 0x50c;
const ERASEPCR0: u32 = 0x510;
const ERASEUICR: u32 = 0x514;
const ERASEPAGEPARTIAL: u32 = 0x518;
const ERASEPAGEPARTIALCFG: u32 = 0x51c;
const ICACHECNF: u32 = 0x540;
const IHIT: u32 = 0x548;
const IMISS: u32 = 0x54c;

/// How big the UICR page is.
pub const UICR_BYTES: u64 = 0x1000;

const WEN: u32 = 1;
const EEN: u32 = 2;

/// The two arrays and the write-enable they obey.
#[derive(Debug)]
struct Arrays {
    flash: Arc<RamStore>,
    uicr: Arc<RamStore>,
    page: u64,
    wen: AtomicU32,
}

impl Arrays {
    fn erase(store: &RamStore, at: u64, len: u64) {
        let ones = vec![0xffu8; len as usize];
        let _ = store.write_at(at, &ones);
    }

    fn erase_page(&self, addr: u32) {
        let addr = u64::from(addr);
        if addr < self.flash.len() {
            Arrays::erase(&self.flash, addr - addr % self.page, self.page);
        }
    }
}

/// The write side of one array.
#[derive(Debug)]
struct Program {
    arrays: Arc<Arrays>,
    uicr: bool,
}

impl MemOps for Program {
    fn read(&self, _offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        // Never reached: the read side is the store. Answer as erased.
        dst.fill(0xff);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let store = if self.uicr { &self.arrays.uicr } else { &self.arrays.flash };
        if attrs.debug {
            return store.write_at(offset, src);
        }
        if self.arrays.wen.load(Ordering::Relaxed) != WEN || !offset.is_multiple_of(4) || src.len() != 4 {
            return Ok(());
        }
        let mut old = [0u8; 4];
        store.read_at(offset, &mut old)?;
        let new: [u8; 4] = core::array::from_fn(|i| old[i] & src[i]);
        store.write_at(offset, &new)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    partial_cfg: u32,
    icachecnf: u32,
    ihit: u32,
    imiss: u32,
}

impl State {
    const RESET: State = State {
        partial_cfg: 10,
        icachecnf: 0,
        ihit: 0,
        imiss: 0,
    };
}

/// An nRF52 NVMC with its flash and UICR.
#[derive(Debug)]
pub struct Nvmc {
    arrays: Arc<Arrays>,
    state: Mutex<State>,
    flash: RegionRef,
    uicr: RegionRef,
}

fn split(name: &str, store: &Arc<RamStore>, program: Program) -> RegionRef {
    let size = store.len();
    Arc::new(Region::container(
        String::from(name),
        size,
        vec![
            Mapping::new(Arc::new(Region::ram(format!("{name}.array"), Arc::clone(store))), 0)
                .with_perms(Perms::RX),
            Mapping::new(
                Arc::new(Region::io(format!("{name}.program"), size, Arc::new(program))),
                0,
            )
            .with_perms(Perms::WRITE),
        ],
    ))
}

impl Nvmc {
    fn new(size: u64, page: u64, image: Option<&[u8]>, uicr: Option<&[u8]>) -> Result<Nvmc> {
        let flash_store = Arc::new(RamStore::try_new(size)?);
        let uicr_store = Arc::new(RamStore::try_new(UICR_BYTES)?);
        Arrays::erase(&flash_store, 0, size);
        Arrays::erase(&uicr_store, 0, UICR_BYTES);
        let refuse = |what: &str| Error::Config {
            at: String::from(CLASS_NAME),
            message: format!("the {what} image does not fit"),
        };
        if let Some(image) = image {
            flash_store.write_at(0, image).map_err(|_| refuse("flash"))?;
        }
        if let Some(image) = uicr {
            uicr_store.write_at(0, image).map_err(|_| refuse("UICR"))?;
        }
        let arrays = Arc::new(Arrays {
            flash: flash_store,
            uicr: uicr_store,
            page,
            wen: AtomicU32::new(0),
        });
        let flash = split(
            "flash",
            &arrays.flash,
            Program {
                arrays: Arc::clone(&arrays),
                uicr: false,
            },
        );
        let uicr = split(
            "uicr",
            &arrays.uicr,
            Program {
                arrays: Arc::clone(&arrays),
                uicr: true,
            },
        );
        Ok(Nvmc {
            arrays,
            state: Mutex::with_rank(LockRank::DEVICE, State::RESET),
            flash,
            uicr,
        })
    }

    /// The flash array, for a test or a loader.
    #[must_use]
    pub fn flash(&self) -> &Arc<RamStore> {
        &self.arrays.flash
    }
}

impl Peripheral for Nvmc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn task(&self, _ctx: &mut Ctx<'_>, _offset: u32) {}

    fn read(&self, offset: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        match offset {
            READY | READYNEXT => 1,
            CONFIG => self.arrays.wen.load(Ordering::Relaxed),
            ERASEPAGEPARTIALCFG => s.partial_cfg,
            ICACHECNF => s.icachecnf,
            IHIT => s.ihit,
            IMISS => s.imiss,
            _ => 0,
        }
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32) {
        let erasing = self.arrays.wen.load(Ordering::Relaxed) == EEN;
        match offset {
            CONFIG => self.arrays.wen.store(value & 3, Ordering::Relaxed),
            ERASEPAGE | ERASEPCR0 | ERASEPAGEPARTIAL if erasing => self.arrays.erase_page(value),
            ERASEALL if erasing && value & 1 != 0 => {
                Arrays::erase(&self.arrays.flash, 0, self.arrays.flash.len());
                Arrays::erase(&self.arrays.uicr, 0, UICR_BYTES);
            }
            ERASEUICR if erasing && value & 1 != 0 => {
                Arrays::erase(&self.arrays.uicr, 0, UICR_BYTES);
            }
            ERASEPAGEPARTIALCFG => self.state.lock().partial_cfg = value & 0x7f,
            ICACHECNF => self.state.lock().icachecnf = value & 0x101,
            IHIT => self.state.lock().ihit = value,
            IMISS => self.state.lock().imiss = value,
            _ => {}
        }
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "flash" => Some(Arc::clone(&self.flash)),
            "uicr" => Some(Arc::clone(&self.uicr)),
            _ => None,
        }
    }

    fn reset(&self, _kind: ResetKind) {
        // The arrays are non-volatile: a reset of any kind keeps them.
        self.arrays.wen.store(0, Ordering::Relaxed);
        *self.state.lock() = State::RESET;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        w.write_u32(self.arrays.wen.load(Ordering::Relaxed))?;
        w.write_u32(s.partial_cfg)?;
        w.write_u32(s.icachecnf)?;
        w.write_u32(s.ihit)?;
        w.write_u32(s.imiss)?;
        for store in [&self.arrays.flash, &self.arrays.uicr] {
            let mut bytes = vec![0u8; store.len() as usize];
            store.read_at(0, &mut bytes).map_err(|_| Error::Config {
                at: String::from(CLASS_NAME),
                message: String::from("the array could not be read for a snapshot"),
            })?;
            w.write_bytes(&bytes)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.arrays.wen.store(r.read_u32()? & 3, Ordering::Relaxed);
        let s = State {
            partial_cfg: r.read_u32()? & 0x7f,
            icachecnf: r.read_u32()? & 0x101,
            ihit: r.read_u32()?,
            imiss: r.read_u32()?,
        };
        for store in [&self.arrays.flash, &self.arrays.uicr] {
            let bytes = r.read_bytes()?;
            if bytes.len() as u64 != store.len() {
                return Err(Error::Config {
                    at: String::from(CLASS_NAME),
                    message: String::from("the snapshot's array is another size"),
                });
            }
            let _ = store.write_at(0, bytes);
        }
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `nrf.nvmc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "nRF52 NVMC: flash and UICR programming and page erase, and the arrays themselves as `flash` and `uicr`",
    properties: &[
        COMMON_PROPERTIES[0],
        COMMON_PROPERTIES[1],
        PropertySpec {
            name: "size",
            kind: ValueKind::Size,
            required: true,
            summary: "the flash array's size (512K on an nRF52832, 1M on an nRF52840)",
        },
        PropertySpec {
            name: "page",
            kind: ValueKind::Size,
            required: false,
            summary: "the erase page (4K, FICR.CODEPAGESIZE)",
        },
        PropertySpec {
            name: "image",
            kind: ValueKind::Media,
            required: false,
            summary: "a media slot whose bytes the flash starts out holding",
        },
        PropertySpec {
            name: "uicr-image",
            kind: ValueKind::Media,
            required: false,
            summary: "a media slot whose bytes the UICR starts out holding (else erased)",
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Nvmc>> {
    periph::build(props, |r, _| {
        let size = r.require_size("size")?;
        let page = r.or_size("page", 0x1000)?;
        if page == 0 || size % page != 0 {
            return Err(Error::Config {
                at: String::from(CLASS_NAME),
                message: format!("a {size}-byte array is not whole {page}-byte pages"),
            });
        }
        let image = r.optional_media("image")?.map(crate::core::props::Media::to_bytes);
        let uicr = r.optional_media("uicr-image")?.map(crate::core::props::Media::to_bytes);
        Nvmc::new(size, page, image.as_deref(), uicr.as_deref())
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME)
        .prop(PropSchema::new("size", ValueKind::Size).required())
        .prop(PropSchema::new("page", ValueKind::Size))
        .prop(PropSchema::new("image", ValueKind::Media))
        .prop(PropSchema::new("uicr-image", ValueKind::Media))
        .region("flash")
        .region("uicr")
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn nvmc() -> Block<Nvmc> {
        build(&Props::new().with("size", 0x4000u64)).unwrap()
    }

    fn program(n: &Block<Nvmc>) -> Arc<dyn MemOps> {
        let flash = n.region("flash").unwrap();
        let c = flash.as_container().unwrap();
        let write = &c.children()[1];
        periph::io_of(&write.region)
    }

    fn word(n: &Block<Nvmc>, at: u64) -> u32 {
        let mut b = [0u8; 4];
        n.peripheral().flash().read_at(at, &mut b).unwrap();
        u32::from_le_bytes(b)
    }

    #[test]
    fn program_clears_bits_only_while_enabled_and_erase_sets_them() {
        let n = nvmc();
        let p = program(&n);
        assert_eq!(word(&n, 0x1000), 0xffff_ffff);
        p.write(0x1000, &0x1234_5678u32.to_le_bytes(), MemAttrs::DEFAULT).unwrap();
        assert_eq!(word(&n, 0x1000), 0xffff_ffff, "CONFIG.WEN is off");
        n.poke(CONFIG, WEN);
        p.write(0x1000, &0x1234_5678u32.to_le_bytes(), MemAttrs::DEFAULT).unwrap();
        p.write(0x1000, &0xffff_00ffu32.to_le_bytes(), MemAttrs::DEFAULT).unwrap();
        assert_eq!(word(&n, 0x1000), 0x1234_0078);
        p.write(0x1006, &[0, 0], MemAttrs::DEFAULT).unwrap();
        assert_eq!(word(&n, 0x1004), 0xffff_ffff, "only whole words program");
        n.poke(ERASEPAGE, 0x1abc);
        assert_eq!(word(&n, 0x1000), 0x1234_0078, "erase is not enabled");
        n.poke(CONFIG, EEN);
        n.poke(ERASEPAGE, 0x1abc);
        assert_eq!(word(&n, 0x1000), 0xffff_ffff);
        assert_eq!(n.peek(READY), 1);
        // A debugger writes straight in.
        p.write(0x2000, &[1, 2, 3], MemAttrs::DEBUG).unwrap();
        assert_eq!(word(&n, 0x2000), 0xff03_0201);
    }

    #[test]
    fn a_snapshot_round_trips_the_arrays() {
        let a = nvmc();
        a.poke(CONFIG, WEN);
        program(&a).write(0x10, &[0, 0, 0, 0], MemAttrs::DEFAULT).unwrap();
        let b = nvmc();
        periph::round_trip(&a, &b);
        assert_eq!(word(&b, 0x10), 0);
    }
}
