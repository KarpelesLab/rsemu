//! The ST31 boot ROM, `st31.rom`: the user-readable part, and a behavioural
//! stand-in for the part nobody can read.
//!
//! # The two halves
//!
//! `0x0000_0000`–`0x0000_37FF` is readable by user code on the ST31H320 and
//! identical on seven chips (observed): the vector table, the exception
//! handlers and the flash driver services. It is
//! the `image` media slot, mapped as the `rom` region — or, without an image,
//! the stand-in [`synthetic`] builds.
//!
//! `0x0000_3800`–`0x000F_FFFF` is the rest of the boot ROM, a bad address to
//! user code (observed at `0x3800`, `0x4000`, `0xC000` and at the reset
//! handler `0x0004_2080` itself). Its contents are unknown. Yet the ROM's own
//! vector table sends reset to `0x0004_2081` and NMI to `0x0004_2085`, so a
//! core reset has to find *something* there. The `hidden` region provides it:
//! **instruction fetches** from `0x0004_2080`–`0x0004_2087` return the two
//! entry points below, and every other access — a data read, any write,
//! a fetch anywhere else — is a bad address, as on silicon.
//!
//! # What is there
//!
//! Two instructions, both `b .`: at the reset entry `0x0004_2080` and at the
//! NMI entry `0x0004_2084` (each followed by a `nop`). They are not an
//! implementation of anything: [`st31.core`](super::core) notices a core
//! parked on the reset entry and does the boot's work in Rust — presets the
//! ROM flash driver's RAM the way the vendor loader does and enters the user
//! code at `0x0010_0100` (`docs/platforms/st31h320.md`, "Power, reset and standby", boot
//! step 3) with the stack pointer the vector table gave. The NMI entry just
//! parks; firmware that takes NMIs installs its own vector table first.
//!
//! What the boot does **not** do: the life-cycle decisions (install mode,
//! the vendor secure loader), the ROM firewall, the integrity checks of the
//! boot flow. A part in this model is always in user configuration with a
//! valid application, and the step counter reads its documented `0x7FF`
//! because that is its reset value, not because a boot flow advanced it.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{
    AccessConstraints, AccessPurpose, MemAttrs, MemOps, MemResult, Region, RegionRef, RomStore,
    RomWrite,
};
use crate::core::value::{Endian, Width};
use crate::core::wire::WireSource;
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PropSchema};

use super::common::{self, Common};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st31.rom";
const STATE_VERSION: u32 = 1;

/// The readable part's size.
pub const ROM_BYTES: u64 = 0x3800;
/// Where the hidden part starts.
pub const HIDDEN_BASE: u64 = 0x3800;
/// The hidden part's size: up to the start of user flash's 1 MiB slot.
pub const HIDDEN_BYTES: u64 = 0x10_0000 - HIDDEN_BASE;
/// Where the reset vector points (less the Thumb bit).
pub const RESET_HANDLER: u64 = 0x0004_2080;

/// What the hidden entry points hold: `b .; nop` at reset, then at NMI.
const STUB: [u16; 4] = [0xe7fe, 0x46c0, 0xe7fe, 0x46c0];

/// Where the stand-in ROM parks every exception but reset and NMI.
const PARK_AT: usize = 0x100;

/// A stand-in for the readable ROM, for a board with no image of it.
///
/// The readable ROM holds the vector table, default exception handlers and
/// the vendor flash services. Firmware need use none of it once running —
/// it installs its own vector table through VTOR before enabling interrupts,
/// and reaches flash through the system area (see
/// [`sysarea`](super::sysarea)) — so the stand-in keeps only what a reset
/// needs: the initial stack pointer `0x2000_2800`, reset `0x0004_2081` and
/// NMI `0x0004_2085` as the real table has them (observed), every other
/// exception vector at a `b .` at `0x100`, and the rest erased (`0xFF`).
/// The vendor's system-area code calls into the readable ROM, so a vendor
/// system-area image needs the vendor ROM image beside it.
#[must_use]
pub fn synthetic() -> alloc::vec::Vec<u8> {
    let mut rom = alloc::vec![0xffu8; ROM_BYTES as usize];
    // 25 vectors: SP, reset, NMI, HardFault, 7 reserved, SVC, 2 reserved,
    // PendSV, SysTick, IRQ0..8 (docs/platforms/st31h320.md, "Core and interrupts").
    for i in 0..25 {
        let v: u32 = match i {
            0 => 0x2000_2800,
            1 => (RESET_HANDLER as u32) | 1,
            2 => (RESET_HANDLER as u32 + 4) | 1,
            4..=10 | 12 | 13 => 0,
            _ => PARK_AT as u32 | 1,
        };
        rom[i * 4..i * 4 + 4].copy_from_slice(&v.to_le_bytes());
    }
    rom[PARK_AT..PARK_AT + 2].copy_from_slice(&0xe7feu16.to_le_bytes());
    rom
}

/// The hidden part: fetches of the two entry points answer `b .`, everything
/// else is a bad address.
struct Hidden {
    common: Arc<Common>,
    stub: Vec<u8>,
}

impl fmt::Debug for Hidden {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Hidden").finish_non_exhaustive()
    }
}

impl MemOps for Hidden {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let start = RESET_HANDLER - HIDDEN_BASE;
        let fetch = attrs.purpose == AccessPurpose::FETCH;
        if (fetch || attrs.debug)
            && offset >= start
            && offset + dst.len() as u64 <= start + self.stub.len() as u64
        {
            let at = (offset - start) as usize;
            dst.copy_from_slice(&self.stub[at..at + dst.len()]);
            return Ok(());
        }
        self.common.refuse(Some(dst), attrs)
    }

    fn write(&self, _offset: u64, _src: &[u8], attrs: MemAttrs) -> MemResult {
        self.common.refuse(None, attrs)
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// The ST31 boot ROM.
#[derive(Debug)]
pub struct Rom {
    rom: RegionRef,
    hidden: RegionRef,
    common: Arc<Common>,
}

impl Rom {
    /// Validate `props` and build the ROM.
    ///
    /// # Errors
    ///
    /// No `image`, or one of the wrong size.
    pub fn new(props: &Props) -> Result<Rom> {
        let mut r = props.reader();
        let image = r
            .optional_media("image")?
            .filter(|m| !m.is_empty())
            .map(|m| m.to_bytes());
        r.finish()?;
        match image {
            Some(image) => Rom::build(&image),
            None => Rom::build(&synthetic()),
        }
    }

    /// Build one from the readable ROM's bytes.
    ///
    /// # Errors
    ///
    /// An image that is not 14 KiB.
    pub fn build(image: &[u8]) -> Result<Rom> {
        if image.len() as u64 != ROM_BYTES {
            return Err(Error::Property(alloc::format!(
                "the ST31 ROM image is {} bytes (0x0000-0x37FF), not {}",
                ROM_BYTES,
                image.len()
            )));
        }
        let store = Arc::new(RomStore::from_slice(image));
        let rom = Arc::new(Region::rom("st31.rom", store, RomWrite::Ignore));
        let common = Arc::new(Common::new());
        let stub = STUB.iter().flat_map(|h| h.to_le_bytes()).collect();
        let hidden = Arc::new(Region::io(
            "st31.rom.hidden",
            HIDDEN_BYTES,
            Arc::new(Hidden {
                common: Arc::clone(&common),
                stub,
            }) as Arc<dyn MemOps>,
        ));
        Ok(Rom {
            rom,
            hidden,
            common,
        })
    }
}

impl Device for Rom {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {}

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "rom" => Some(Arc::clone(&self.rom)),
            "hidden" => Some(Arc::clone(&self.hidden)),
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        common::ok_or_unknown(self.common.connect(port, &source), port, CLASS_NAME)
    }
}

impl Instance for Rom {}

/// The `st31.rom` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ST31 boot ROM: the readable 14 KiB and a stand-in reset handler for the hidden part",
    properties: &[PropertySpec {
        name: "image",
        kind: ValueKind::Media,
        required: false,
        summary: "the media slot with the readable ROM, 0x0000-0x37FF (14 KiB); a stand-in without it",
    }],
    construct: |props| Ok(Box::new(Rom::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Rom::new(props)?)))
}

/// What the validator should know about `st31.rom`.
#[must_use]
pub fn schema() -> ClassSchema {
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("image", ValueKind::Media))
        .region("")
        .region("rom")
        .region("hidden")
        .port(common::ADDR_ERR, crate::machine::validate::PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::error::BusError;

    fn hidden(r: &Rom) -> Arc<dyn MemOps> {
        match r.hidden.kind() {
            crate::core::space::RegionKind::Io(ops) => Arc::clone(ops),
            _ => unreachable!(),
        }
    }

    #[test]
    fn the_stub_is_fetchable_and_nothing_else_is() {
        let r = Rom::build(&[0u8; 0x3800]).unwrap();
        let h = hidden(&r);
        let mut b = [0u8; 2];
        let mut fetch = MemAttrs::DEFAULT;
        fetch.purpose = AccessPurpose::FETCH;
        h.read(RESET_HANDLER - HIDDEN_BASE, &mut b, fetch).unwrap();
        assert_eq!(u16::from_le_bytes(b), 0xe7fe);
        // A data read of the same address answers zero (and would reset the
        // chip); a debugger is told it is not there.
        h.read(RESET_HANDLER - HIDDEN_BASE, &mut b, MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(b, [0, 0]);
        let mut w = [0u8; 4];
        assert_eq!(h.read(0, &mut w, MemAttrs::DEBUG), Err(BusError::BadAccess));
    }
}
