//! The STM32F0 embedded flash and its interface, `st.flash-f0`.
//!
//! ST **RM0091** Rev 10 §3 ("Embedded flash memory") and §3.5 (registers).
//! rsemu's `st.flash` models the F4/L4/U5/WB/C0 interfaces; the F0's is the
//! older F1-style one, with half-word programming and an address register for
//! erases, so it is a class of its own here.
//!
//! | Offset | Register | Reset |
//! | --- | --- | --- |
//! | `0x00` | `FLASH_ACR` | `0x30` (`PRFTBE`, `PRFTBS`); `LATENCY` in bit 0 |
//! | `0x04` | `FLASH_KEYR` | write-only |
//! | `0x08` | `FLASH_OPTKEYR` | write-only |
//! | `0x0C` | `FLASH_SR` | 0: `EOP` (5), `WRPRTERR` (4), `PGERR` (2) rc_w1; `BSY` (0) |
//! | `0x10` | `FLASH_CR` | `0x80` (`LOCK`) |
//! | `0x14` | `FLASH_AR` | 0 |
//! | `0x1C` | `FLASH_OBR` | from the option bytes |
//! | `0x20` | `FLASH_WRPR` | from the option bytes |
//!
//! # What the interface does
//!
//! * **Unlock**: `KEY1 = 0x4567_0123` then `KEY2 = 0xCDEF_89AB` to `KEYR`
//!   clears `CR.LOCK`; a wrong key locks it until reset. Writing `LOCK`
//!   relocks.
//! * **Program** (`CR.PG`): a half-word store into the array programs it. The
//!   target must be erased (`0xFFFF`) unless the value written is zero;
//!   otherwise `PGERR` and nothing changes (§3.2.4). A byte or word store is
//!   refused with `PGERR` too ("the flash interface only supports
//!   half-word"). `EOP` sets after each.
//! * **Page erase** (`CR.PER`, `AR`, `CR.STRT`): the 1 KiB page holding `AR`
//!   becomes `0xFF`. **Mass erase** (`CR.MER`, `CR.STRT`): all of it.
//! * Operations complete at once: `BSY` never reads 1.
//! * A store into the array with neither `PG` nor anything else set does
//!   nothing (on the part it is a bus error; a guest that relies on that is
//!   not modelled).
//!
//! **Option bytes** are read-only here: `OBR` reports read protection level
//! 0 and the user bits from the `obr` property (default `0x00FF_FF00`:
//! `nBOOT1`, `VDDA_MONITOR`, `nRST_STDBY`, `nRST_STOP`, `WDG_SW` set, `RDPRT`
//! 0 — the factory state), and `WRPR` is `0xFFFF_FFFF` (nothing
//! write-protected). `OPTPG`/`OPTER` are accepted and change nothing.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{
    AccessConstraints, FlashLayout, Mapping, MemAttrs, MemOps, MemResult, Perms, RamStore, Region,
    RegionRef,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PropSchema};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st.flash-f0";
const STATE_VERSION: u32 = 1;
/// The interface's register window.
pub const REGISTER_BYTES: u64 = 0x24;
/// A page on an F04x.
pub const PAGE: u64 = 1024;

const KEY1: u32 = 0x4567_0123;
const KEY2: u32 = 0xcdef_89ab;

const SR_BSY: u32 = 1 << 0;
const SR_PGERR: u32 = 1 << 2;
const SR_WRPRTERR: u32 = 1 << 4;
const SR_EOP: u32 = 1 << 5;

const CR_PG: u32 = 1 << 0;
const CR_PER: u32 = 1 << 1;
const CR_MER: u32 = 1 << 2;
const CR_STRT: u32 = 1 << 6;
const CR_LOCK: u32 = 1 << 7;
const CR_MASK: u32 = 0x3ff7;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    acr: u32,
    sr: u32,
    cr: u32,
    ar: u32,
    /// How many keys of the unlock sequence have been seen; 3 = locked out.
    key_step: u8,
}

impl Default for State {
    fn default() -> State {
        State {
            acr: 0x30,
            sr: 0,
            cr: CR_LOCK,
            ar: 0,
            key_step: 0,
        }
    }
}

struct Shared {
    state: Mutex<State>,
    array: Arc<RamStore>,
    size: u64,
    obr: u32,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("size", &self.size)
            .finish_non_exhaustive()
    }
}

struct Regs(Arc<Shared>);

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs").finish_non_exhaustive()
    }
}

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        let st = self.0.state.lock();
        let v = match offset & !3 {
            0x00 => st.acr,
            0x04 | 0x08 | 0x18 => 0,
            0x0c => st.sr & !SR_BSY,
            0x10 => st.cr,
            0x14 => st.ar,
            0x1c => self.0.obr,
            0x20 => u32::MAX,
            _ => return Err(BusError::BadAccess),
        } >> (8 * (offset & 3));
        for (k, b) in dst.iter_mut().enumerate() {
            *b = (v >> (8 * k)) as u8;
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        let mut w = [0u8; 4];
        w[..src.len()].copy_from_slice(src);
        let v = u32::from_le_bytes(w);
        let mut st = self.0.state.lock();
        match offset {
            0x00 => st.acr = (st.acr & !0x13) | (v & 0x13),
            0x04 => {
                st.key_step = match (st.key_step, v) {
                    (0, KEY1) => 1,
                    (1, KEY2) => {
                        st.cr &= !CR_LOCK;
                        0
                    }
                    _ => {
                        st.cr |= CR_LOCK;
                        3
                    }
                };
            }
            0x08 => {}
            0x0c => st.sr &= !(v & (SR_EOP | SR_WRPRTERR | SR_PGERR)),
            0x10 => {
                if st.cr & CR_LOCK != 0 {
                    // Locked: only the error interrupts and LOCK itself stay
                    // writable in effect; everything else is ignored.
                    return Ok(());
                }
                st.cr = v & CR_MASK & !CR_STRT;
                if v & CR_STRT != 0 {
                    if v & CR_MER != 0 {
                        let _ = self.0.array.fill(0, self.0.size, 0xff);
                        st.sr |= SR_EOP;
                    } else if v & CR_PER != 0 {
                        let base = u64::from(st.ar & 0x0fff_ffff) & !(PAGE - 1);
                        let off = base.wrapping_sub(0x0800_0000) % (1 << 27);
                        let off = if base >= 0x0800_0000 { off } else { base };
                        if off < self.0.size {
                            let _ = self.0.array.fill(off, PAGE.min(self.0.size - off), 0xff);
                        }
                        st.sr |= SR_EOP;
                    }
                }
            }
            0x14 => st.ar = v,
            _ => return Err(BusError::BadAccess),
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// The write side of the array.
struct Program(Arc<Shared>);

impl fmt::Debug for Program {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Program").finish_non_exhaustive()
    }
}

impl MemOps for Program {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        self.0.array.read_at(offset, dst)
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            return self.0.array.write_at(offset, src);
        }
        let mut st = self.0.state.lock();
        if st.cr & CR_PG == 0 {
            return Ok(());
        }
        if src.len() != 2 || offset & 1 != 0 {
            st.sr |= SR_PGERR;
            return Ok(());
        }
        let mut cur = [0u8; 2];
        self.0.array.read_at(offset, &mut cur)?;
        let new = u16::from_le_bytes([src[0], src[1]]);
        if u16::from_le_bytes(cur) != 0xffff && new != 0 {
            st.sr |= SR_PGERR;
            return Ok(());
        }
        self.0.array.write_at(offset, src)?;
        st.sr |= SR_EOP;
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }

    fn flash_layout(&self) -> Option<FlashLayout> {
        // A debug write is the loader's door — a direct poke into the array
        // that moves no status bit — and an erase is that poke with `0xff`.
        Some(FlashLayout::uniform(self.0.size, PAGE))
    }
}

/// The STM32F0 flash and its interface.
#[derive(Debug)]
pub struct FlashF0 {
    shared: Arc<Shared>,
    regs: RegionRef,
    array: RegionRef,
}

impl FlashF0 {
    /// Validate `props` and build the flash.
    ///
    /// # Errors
    ///
    /// A missing size, an image larger than it, an unknown property.
    pub fn new(props: &Props) -> Result<FlashF0> {
        let mut r = props.reader();
        let size = r.require_size("size")?;
        let image = r.optional_media("image")?.map(|m| m.to_bytes());
        let obr: u64 = r.or("obr", 0x00ff_ff00u64)?;
        r.touch("clock");
        r.finish()?;
        if size == 0 || !size.is_multiple_of(PAGE) || usize::try_from(size).is_err() {
            return Err(Error::Property(alloc::format!(
                "a flash array of {size} byte(s): an F0's is built from whole 1 KiB pages"
            )));
        }
        let array = Arc::new(RamStore::try_new(size)?);
        array
            .fill(0, size, 0xff)
            .map_err(|_| Error::Property("flash".into()))?;
        if let Some(image) = image {
            if image.len() as u64 > size {
                return Err(Error::Property(alloc::format!(
                    "the flash image is {} bytes, more than the {size} the part has",
                    image.len()
                )));
            }
            array
                .write_at(0, &image)
                .map_err(|_| Error::Property("flash".into()))?;
        }
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            array: Arc::clone(&array),
            size,
            obr: obr as u32,
        });
        let regs = Arc::new(Region::io(
            "flash.regs",
            REGISTER_BYTES,
            Arc::new(Regs(Arc::clone(&shared))) as Arc<dyn MemOps>,
        ));
        let read_side: RegionRef = Arc::new(Region::ram("flash.array", array));
        let write_side: RegionRef = Arc::new(Region::io(
            "flash.program",
            size,
            Arc::new(Program(Arc::clone(&shared))) as Arc<dyn MemOps>,
        ));
        let array: RegionRef = Arc::new(Region::container(
            "flash",
            size,
            alloc::vec![
                Mapping::new(read_side, 0).with_perms(Perms::RX),
                Mapping::new(write_side, 0).with_perms(Perms::WRITE),
            ],
        ));
        Ok(FlashF0 {
            shared,
            regs,
            array,
        })
    }

    /// The array as it stands.
    #[must_use]
    pub fn bytes(&self) -> Vec<u8> {
        let mut v = alloc::vec![0u8; self.shared.size as usize];
        let _ = self.shared.array.read_at(0, &mut v);
        v
    }
}

impl Device for FlashF0 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.shared.state.lock() = State::default();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let st = *self.shared.state.lock();
        for v in [st.acr, st.sr, st.cr, st.ar] {
            w.write_u32(v)?;
        }
        w.write_u8(st.key_step)?;
        w.write_bytes(&self.bytes())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let st = State {
            acr: r.read_u32()?,
            sr: r.read_u32()?,
            cr: r.read_u32()?,
            ar: r.read_u32()?,
            key_step: r.read_u8()?,
        };
        let bytes = r.read_bytes()?;
        if bytes.len() as u64 != self.shared.size {
            return Err(Error::State("snapshot has a flash of another size".into()));
        }
        let _ = self.shared.array.write_at(0, bytes);
        *self.shared.state.lock() = st;
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.regs)),
            "array" => Some(Arc::clone(&self.array)),
            _ => None,
        }
    }
}

impl Instance for FlashF0 {}

/// The `st.flash-f0` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32F0 embedded flash and its interface (RM0091 §3): half-word program, page and mass erase",
    properties: &[
        PropertySpec {
            name: "size",
            kind: ValueKind::Size,
            required: true,
            summary: "the array's size",
        },
        PropertySpec {
            name: "image",
            kind: ValueKind::Media,
            required: false,
            summary: "the media slot the array is loaded from (erased if absent)",
        },
        PropertySpec {
            name: "obr",
            kind: ValueKind::Uint,
            required: false,
            summary: "what FLASH_OBR reads (default 0x00FFFF00: factory option bytes, RDP level 0)",
        },
    ],
    construct: |props| Ok(Box::new(FlashF0::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(FlashF0::new(props)?)))
}

/// What the validator should know about `st.flash-f0`.
#[must_use]
pub fn schema() -> ClassSchema {
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("size", ValueKind::Size).required())
        .prop(PropSchema::new("image", ValueKind::Media))
        .prop(PropSchema::new("obr", ValueKind::Uint))
        .prop(PropSchema::new("clock", ValueKind::Link))
        .region("")
        .region("regs")
        .region("array")
}

#[cfg(test)]
mod tests;
