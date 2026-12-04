//! The nRF52 factory information configuration registers (`nrf.ficr`;
//! nRF52832 PS v1.4 §14, nRF52840 PS v1.7 §4.4).
//!
//! A read-only page at `0x10000000` that Nordic programs at the factory and
//! firmware reads at start-up: the flash geometry (`CODEPAGESIZE`,
//! `CODESIZE`), the part identification (`INFO.PART`, `VARIANT`, `PACKAGE`,
//! `RAM`, `FLASH`), the 64-bit `DEVICEID`, the BLE identity and encryption
//! roots (`IR`, `ER`), the device address, the temperature sensor's
//! calibration and the NFC tag header. Every word nothing here programs reads
//! `0xffffffff`, as an unprogrammed word of the page does.
//!
//! The per-chip numbers — `DEVICEID`, `ER`, `IR`, `DEVICEADDR` — come from
//! the board's `seed` ([`derive_seed`]), never from the host, so a board run
//! twice is the same chip twice and `-p seed=…` makes another one. The rest
//! comes from properties, with the 52832's values as defaults.
//!
//! Writes are ignored. Nothing here has state, so the class saves nothing.
//!
//! Sources: the PS sections above; offsets, enumerations and the calibration
//! words' values from `nrf52.svd` and `nrf52840.svd` (nrfx v4.7.1,
//! BSD-3-Clause, © Nordic Semiconductor ASA). No emulator source of any
//! licence was consulted.

use alloc::boxed::Box;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::rand::{Stream, derive_seed};
use crate::core::space::{MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::machine::realize::Instance;
use crate::machine::validate::{ClassSchema, PropSchema};

const CLASS_NAME: &str = "nrf.ficr";
const STATE_VERSION: u32 = 1;

/// How many bytes the page decodes.
pub const FICR_BYTES: u64 = 0x1000;

/// The temperature sensor's calibration, `TEMP.A0` at `0x404` to `TEMP.T4` at
/// `0x444`, as the MDK gives the factory values.
const TEMP_CAL: [u32; 17] = [
    0x320, 0x343, 0x35d, 0x400, 0x452, 0x37b, 0x3fcc, 0x3f98, 0x3f98, 0x12, 0x4d, 0x3e10, 0xe2,
    0x0, 0x14, 0x19, 0x50,
];

#[derive(Debug)]
struct Page(Vec<u8>);

impl MemOps for Page {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        for (i, b) in dst.iter_mut().enumerate() {
            *b = self.0.get(offset as usize + i).copied().unwrap_or(0xff);
        }
        Ok(())
    }

    fn write(&self, _offset: u64, _src: &[u8], _attrs: MemAttrs) -> MemResult {
        Ok(())
    }
}

/// An nRF52 FICR.
#[derive(Debug)]
pub struct Ficr {
    region: RegionRef,
}

impl Ficr {
    /// Build the page from `props`.
    ///
    /// # Errors
    ///
    /// For a `variant` that is not four ASCII characters, or a value out of
    /// range.
    pub fn new(props: &Props) -> Result<Ficr> {
        let mut r = props.reader();
        let part: u64 = r.or("part", 0x52832u64)?;
        let variant = r.or_str("variant", "AAE0")?;
        let package: u64 = r.or("package", 0x2000u64)?;
        let ram_kb: u64 = r.or("ram-kb", 64u64)?;
        let flash_kb: u64 = r.or("flash-kb", 512u64)?;
        let seed: u64 = r.or("seed", 1u64)?;
        r.finish()?;
        let Ok(variant): core::result::Result<[u8; 4], _> = variant.as_bytes().try_into() else {
            return Err(Error::Config {
                at: "variant".to_string(),
                message: "a variant is four characters, as \"AAE0\"".to_string(),
            });
        };
        let mut page = vec![0xffu8; FICR_BYTES as usize];
        let mut put = |offset: usize, value: u32| {
            page[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        };
        put(0x010, 0x1000);
        put(0x014, (flash_kb * 1024 / 0x1000) as u32);
        let mut stream = Stream::new(derive_seed(seed, CLASS_NAME));
        for offset in [0x060, 0x064, 0x080, 0x084, 0x088, 0x08c, 0x090, 0x094, 0x098, 0x09c, 0x0a4] {
            put(offset, stream.next_u32());
        }
        // The upper half-word of the address: sixteen bits, the rest unset.
        put(0x0a8, 0xffff_0000 | (stream.next_u32() & 0xffff));
        put(0x0a0, 1); // DEVICEADDRTYPE: random
        put(0x100, part as u32);
        put(0x104, u32::from_be_bytes(variant));
        put(0x108, package as u32);
        put(0x10c, ram_kb as u32);
        put(0x110, flash_kb as u32);
        for (i, v) in TEMP_CAL.iter().enumerate() {
            put(0x404 + 4 * i, *v);
        }
        put(0x450, 0xffff_ff5f); // NFC.TAGHEADER0: Nordic's manufacturer ID
        let region = Arc::new(Region::io("ficr", FICR_BYTES, Arc::new(Page(page))));
        Ok(Ficr { region })
    }
}

impl Device for Ficr {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {}

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }
}

impl Instance for Ficr {}

const fn prop(name: &'static str, kind: ValueKind, summary: &'static str) -> PropertySpec {
    PropertySpec {
        name,
        kind,
        required: false,
        summary,
    }
}

/// The `nrf.ficr` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "nRF52 FICR: the factory page — flash geometry, part code, device ID and BLE roots from the seed",
    properties: &[
        prop("part", ValueKind::Uint, "INFO.PART (default 0x52832)"),
        prop("variant", ValueKind::Str, "INFO.VARIANT, four ASCII characters (default \"AAE0\")"),
        prop("package", ValueKind::Uint, "INFO.PACKAGE (default 0x2000, QF)"),
        prop("ram-kb", ValueKind::Uint, "INFO.RAM, KiB (default 64)"),
        prop("flash-kb", ValueKind::Uint, "INFO.FLASH, KiB (default 512); CODESIZE follows"),
        prop("seed", ValueKind::Uint, "the board's seed: DEVICEID, ER, IR and DEVICEADDR are drawn from it"),
    ],
    construct: |props| Ok(Box::new(Ficr::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If the name is taken.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Ficr::new(props)?)))
}

/// What the validator should know about `nrf.ficr`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("part", ValueKind::Uint))
            .prop(PropSchema::new("variant", ValueKind::Str))
            .prop(PropSchema::new("package", ValueKind::Uint))
            .prop(PropSchema::new("ram-kb", ValueKind::Uint))
            .prop(PropSchema::new("flash-kb", ValueKind::Uint))
            .prop(PropSchema::new("seed", ValueKind::Uint))
            .region("")
            .region("regs"),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::nrf52::periph::region_peek;

    #[test]
    fn the_page_says_what_part_this_is_and_the_seed_makes_the_chip() {
        let props = Props::new()
            .with("part", 0x52840u64)
            .with("flash-kb", 1024u64)
            .with("variant", "AAD0");
        let f = Ficr::new(&props).unwrap();
        let r = f.region("").unwrap();
        assert_eq!(region_peek(&r, 0x10), 4096);
        assert_eq!(region_peek(&r, 0x14), 256);
        assert_eq!(region_peek(&r, 0x100), 0x52840);
        assert_eq!(region_peek(&r, 0x104), 0x4141_4430);
        assert_eq!(region_peek(&r, 0x200), 0xffff_ffff);
        let id = region_peek(&r, 0x60);
        let again = Ficr::new(&props).unwrap();
        assert_eq!(region_peek(&again.region("").unwrap(), 0x60), id);
        let other = Ficr::new(&props.clone().with("seed", 2u64)).unwrap();
        assert_ne!(region_peek(&other.region("").unwrap(), 0x60), id);
    }
}
