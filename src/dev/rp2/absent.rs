//! A register block that is on the die and not in this model (`rp.absent`).
//!
//! Every register reads zero and ignores writes, through all four aliases.
//! It exists for one case: a block real firmware touches in passing, at
//! start-up, without depending on the answer. pico-sdk's
//! `runtime_init_usb_power_down` reads `USBCTRL_REGS.SIE_CTRL` on every boot
//! to see whether the boot ROM left the USB transceiver pulled up — with no
//! USB controller modelled that read was a BusFault before `main`, on a path
//! where the silicon answers and the answer ("no") is the one zero gives.
//!
//! **This is not a way to make a missing peripheral look present.** A driver
//! talking to an `rp.absent` block gets nothing back and will usually hang
//! on a status bit that never sets, which is harder to diagnose than the
//! fault an unmapped address gives. A board maps it only where something
//! reads a block it does not use; everything else stays unmapped.
//!
//! Stateless: nothing to save.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Result};
use crate::core::props::Props;
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter};
use crate::dev::rp2::alias::{AliasOp, Aliased, BLOCK_BYTES, RegBlock};
use crate::machine::Instance;
use crate::machine::validate::ClassSchema;

const CLASS_NAME: &str = "rp.absent";
const STATE_VERSION: u32 = 1;

#[derive(Debug)]
struct Registers;

impl RegBlock for Registers {
    fn read_reg(&self, _offset: u64, _attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        Ok(0)
    }

    fn write_reg(&self, _offset: u64, _wdata: u32, _op: AliasOp, _attrs: MemAttrs) -> MemResult {
        Ok(())
    }
}

/// A block that answers and does nothing.
#[derive(Debug)]
pub struct Absent {
    region: RegionRef,
}

impl Absent {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`](crate::core::error::Error::Property) if a property
    /// was given: this class takes none.
    pub fn new(props: &Props) -> Result<Absent> {
        props.reader().finish()?;
        Ok(Absent::default())
    }
}

impl Default for Absent {
    fn default() -> Absent {
        Absent {
            region: Arc::new(Region::io(
                "absent",
                BLOCK_BYTES,
                Arc::new(Aliased(Arc::new(Registers))),
            )),
        }
    }
}

impl Device for Absent {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {}

    fn save(&self, _w: &mut ChunkWriter<'_>) -> Result<()> {
        Ok(())
    }

    fn load(&self, _r: &mut ChunkReader<'_>) -> Result<()> {
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }
}

impl Instance for Absent {}

/// The `rp.absent` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "an RP2350 register block that is not modelled: reads zero, ignores writes",
    properties: &[],
    construct: |props| Ok(Box::new(Absent::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Absent::new(props)?)))
}

/// What the validator should know about `rp.absent`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![ClassSchema::new(CLASS_NAME).region("").region("regs")]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::MemOps;

    #[test]
    fn it_reads_zero_through_every_alias_whatever_was_written() {
        let ops = Aliased(Arc::new(Registers));
        for alias in [0u64, 0x1000, 0x2000, 0x3000] {
            ops.write(alias + 0x4c, &[0xff; 4], MemAttrs::DEFAULT).unwrap();
            let mut word = [0xaau8; 4];
            ops.read(alias + 0x4c, &mut word, MemAttrs::DEFAULT).unwrap();
            assert_eq!(word, [0; 4]);
        }
    }

    #[test]
    fn a_snapshot_round_trips() {
        crate::dev::rp2::round_trip(&Absent::default(), &Absent::default());
    }
}
