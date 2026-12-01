//! The RP2350 system information block (`SYSINFO`, datasheet §12.15.1).
//!
//! Four read-only words that say what chip this is:
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `CHIP_ID` | JEP-106 identifier: `REVISION[31:28]`, `PART[27:12]` = `0x0004`, `MANUFACTURER[11:1]` = `0x493`, a stop bit |
//! | `0x04` | `PACKAGE_SEL` | 0 = QFN-80 (RP2350B), 1 = QFN-60 (RP2350A) |
//! | `0x08` | `PLATFORM` | `ASIC` (bit 1) and nothing else: production silicon, not a simulation |
//! | `0x14` | `GITREF_RP2350` | git hash of the chip source |
//!
//! Every write is ignored, through any alias.
//!
//! # Held in reset
//!
//! The block has a `reset` input for `RESETS.RESET.SYSINFO` (bit 21;
//! [`resetin`]). There is no register state for it to reset,
//! but a held block **reads zero**, which is exactly what erratum RP2350-E23
//! describes: the A2 boot ROM never releases SYSINFO (its release mask is
//! TRNG and SHA256; A3 added SYSINFO), so `PACKAGE_SEL` read through the A2
//! ROM's PICOBOOT `GET_INFO` is zero. With the line wired, an A2 ROM here
//! sees the same until firmware releases the block.
//!
//! # Which revision
//!
//! `CHIP_ID.REVISION` pairs with the boot ROM the machine loads: A2 silicon
//! reports revision 2 and carries the A2 ROM; A3 and A4 silicon both report
//! revision 3 (the datasheet's reset value, and its "no hardware changes in
//! A4" note) with the A3/A4 ROMs. The default here is the A2 identifier,
//! `0x2000_4927`; a machine that loads the A4 ROM writes `revision = 3`.
//! pico-sdk 2.2.0 has no runtime branch on the value (`rp2350_chip_version`
//! has no callers), so a mismatch is cosmetic today.
//!
//! `GITREF_RP2350` has no documented value — the datasheet and the header
//! both give its reset as "-" — so it is the `gitref` property and reads zero
//! unless a machine sets it.
//!
//! Sources: the RP2350 datasheet §12.15.1 and its hardware revision history;
//! pico-sdk `hardware/regs/sysinfo.h` (BSD-3-Clause) for the masks.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{
    Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{BusError, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter};
use crate::core::wire::WireId;
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PropSchema};

const CLASS_NAME: &str = "rp.sysinfo";
/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
const STATE_VERSION: u32 = 2;

const CHIP_ID: u64 = 0x00;
const PACKAGE_SEL: u64 = 0x04;
const PLATFORM: u64 = 0x08;
const GITREF_RP2350: u64 = 0x14;

/// `CHIP_ID` of RP2350 A2 silicon: revision 2, part 4, manufacturer `0x493`.
pub const CHIP_ID_A2: u32 = 0x2000_4927;
/// `CHIP_ID.REVISION`.
const REVISION_SHIFT: u32 = 28;
/// `PLATFORM.ASIC`.
const PLATFORM_ASIC: u32 = 1 << 1;

/// What the block reports. Fixed at construction; there is no state.
#[derive(Debug)]
struct Registers {
    chip_id: u32,
    package_sel: u32,
    gitref: u32,
    /// The `RESETS` line.
    reset: ResetInput,
}

impl Resettable for Registers {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn line_reset(&self) {
        // Nothing to put back: every register is a constant.
    }
}

impl RegBlock for Registers {
    fn read_reg(&self, offset: u64, _attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        Ok(match offset {
            CHIP_ID => self.chip_id,
            PACKAGE_SEL => self.package_sel,
            PLATFORM => PLATFORM_ASIC,
            GITREF_RP2350 => self.gitref,
            _ => 0,
        })
    }

    fn write_reg(&self, _offset: u64, _wdata: u32, _op: AliasOp, _attrs: MemAttrs) -> MemResult {
        // Every register is read-only.
        Ok(())
    }

    fn held_in_reset(&self) -> bool {
        self.reset.held()
    }
}

/// The RP2350 system information block.
#[derive(Debug)]
pub struct Sysinfo {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Sysinfo {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`](crate::core::error::Error::Property) if a property
    /// is of the wrong kind or out of range, or is one this class does not
    /// know.
    pub fn new(props: &Props) -> Result<Sysinfo> {
        let mut r = props.reader();
        let chip_id = r.or_range("chip-id", u64::from(CHIP_ID_A2), 0..=u64::from(u32::MAX))? as u32;
        let revision = r
            .optional::<u64>("revision")?
            .map(|rev| {
                if rev > 15 {
                    Err(crate::core::error::Error::Property(alloc::format!(
                        "`revision` is a 4-bit field, and {rev} does not fit"
                    )))
                } else {
                    Ok(rev as u32)
                }
            })
            .transpose()?;
        let package_sel = r.or_range("package-sel", 1u64, 0..=1)? as u32;
        let gitref = r.or_range("gitref", 0u64, 0..=u64::from(u32::MAX))? as u32;
        r.finish()?;
        let chip_id = match revision {
            Some(rev) => (chip_id & !(0xf << REVISION_SHIFT)) | (rev << REVISION_SHIFT),
            None => chip_id,
        };
        Ok(Sysinfo::with_values(chip_id, package_sel, gitref))
    }

    /// Build one directly — the route a test takes.
    #[must_use]
    pub fn with_values(chip_id: u32, package_sel: u32, gitref: u32) -> Sysinfo {
        let regs = Arc::new(Registers {
            chip_id,
            package_sel: package_sel & 1,
            gitref,
            reset: ResetInput::new(),
        });
        let region = Arc::new(Region::io(
            "sysinfo",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Sysinfo { regs, region }
    }

    /// What `CHIP_ID` reads.
    #[must_use]
    pub fn chip_id(&self) -> u32 {
        self.regs.chip_id
    }
}

impl Device for Sysinfo {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {}

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.regs.reset.save(w)?;
        // Nothing else here changes after construction: the values are the
        // machine description's, not the machine's state.
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.regs.reset.load(r)?;
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        resetin::sink(&self.regs, port, sources)
    }
}

impl Instance for Sysinfo {}

/// The `rp.sysinfo` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 system information: CHIP_ID, PACKAGE_SEL, PLATFORM and GITREF_RP2350",
    properties: &[
        PropertySpec {
            name: "chip-id",
            kind: ValueKind::Uint,
            required: false,
            summary: "the whole CHIP_ID word (default 0x20004927, RP2350 A2)",
        },
        PropertySpec {
            name: "revision",
            kind: ValueKind::Uint,
            required: false,
            summary: "CHIP_ID.REVISION alone, replacing chip-id's top nibble: 2 = A2, 3 = A3/A4",
        },
        PropertySpec {
            name: "package-sel",
            kind: ValueKind::Uint,
            required: false,
            summary: "PACKAGE_SEL: 1 = QFN-60 / RP2350A (default), 0 = QFN-80 / RP2350B",
        },
        PropertySpec {
            name: "gitref",
            kind: ValueKind::Uint,
            required: false,
            summary: "GITREF_RP2350, which has no documented value (default 0)",
        },
    ],
    construct: |props| Ok(Box::new(Sysinfo::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Sysinfo::new(props)?)))
}

/// What the validator should know about `rp.sysinfo`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![resetin::port(
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("chip-id", ValueKind::Uint).range(0, u64::from(u32::MAX)))
            .prop(PropSchema::new("revision", ValueKind::Uint).range(0, 15))
            .prop(PropSchema::new("package-sel", ValueKind::Uint).range(0, 1))
            .prop(PropSchema::new("gitref", ValueKind::Uint).range(0, u64::from(u32::MAX)))
            .region("")
            .region("regs"),
    )]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::props::Value;
    use crate::core::space::MemOps;

    fn read(dev: &Sysinfo, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    #[test]
    fn the_defaults_are_an_rp2350a_a2() {
        let dev = Sysinfo::new(&Props::new()).unwrap();
        assert_eq!(read(&dev, CHIP_ID), 0x2000_4927);
        assert_eq!(read(&dev, PACKAGE_SEL), 1);
        assert_eq!(read(&dev, PLATFORM), 0x2);
        assert_eq!(read(&dev, GITREF_RP2350), 0);
        assert_eq!(read(&dev, 0x0c), 0);
    }

    #[test]
    fn the_revision_property_replaces_the_top_nibble() {
        let mut props = Props::new();
        props.insert("revision", Value::Uint(3));
        props.insert("package-sel", Value::Uint(0));
        props.insert("gitref", Value::Uint(0x1234_5678));
        let dev = Sysinfo::new(&props).unwrap();
        assert_eq!(read(&dev, CHIP_ID), 0x3000_4927);
        assert_eq!(read(&dev, PACKAGE_SEL), 0);
        assert_eq!(read(&dev, GITREF_RP2350), 0x1234_5678);

        let mut bad = Props::new();
        bad.insert("revision", Value::Uint(16));
        assert!(Sysinfo::new(&bad).is_err());
    }

    #[test]
    fn writes_change_nothing_through_any_alias() {
        let dev = Sysinfo::new(&Props::new()).unwrap();
        let ops = Aliased(Arc::clone(&dev.regs));
        for alias in [0x0000, 0x1000, 0x2000, 0x3000] {
            for reg in [CHIP_ID, PACKAGE_SEL, PLATFORM, GITREF_RP2350] {
                ops.write(alias + reg, &[0xff; 4], MemAttrs::DEFAULT)
                    .unwrap();
            }
        }
        assert_eq!(read(&dev, CHIP_ID), 0x2000_4927);
        assert_eq!(read(&dev, PACKAGE_SEL), 1);
        assert_eq!(read(&dev, PLATFORM), 0x2);
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let saved = Sysinfo::with_values(0x3000_4927, 1, 7);
        let restored = Sysinfo::with_values(0x3000_4927, 1, 7);
        crate::dev::rp2::round_trip(&saved, &restored);
        assert_eq!(saved.chip_id(), restored.chip_id());
        assert_eq!(read(&restored, GITREF_RP2350), 7);
    }

    #[test]
    fn a_block_held_in_reset_reads_zero() {
        use crate::dev::rp2::resetin::testkit as line;

        // RP2350-E23: PACKAGE_SEL "is read as zero" while SYSINFO is in reset.
        let dev = Sysinfo::new(&Props::new()).unwrap();
        let ops = Aliased(Arc::clone(&dev.regs));
        let rd = |offset: u64| {
            let mut word = [0u8; 4];
            ops.read(offset, &mut word, MemAttrs::DEFAULT).unwrap();
            u32::from_le_bytes(word)
        };
        assert_eq!(rd(PACKAGE_SEL), 1, "no wire, no reset");
        let pin = line::wire(&dev);
        assert_eq!(rd(PACKAGE_SEL), 0);
        assert_eq!(rd(CHIP_ID), 0);
        line::set(&pin, false);
        assert_eq!(rd(PACKAGE_SEL), 1);
        assert_eq!(rd(CHIP_ID), 0x2000_4927);
    }
}
