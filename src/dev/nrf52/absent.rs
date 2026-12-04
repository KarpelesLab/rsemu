//! A block on the die and not in this model (`nrf.absent`): it reads zero and
//! ignores writes.
//!
//! An nRF52 board maps one over each peripheral the model does not have, so
//! that firmware which merely *configures* such a block — a start-up routine
//! clearing `PSEL` registers, a power-management loop disabling everything it
//! knows of — runs on rather than taking a bus fault the part would never
//! raise. It is also mapped over the undocumented pages Nordic's start-up code
//! pokes for its errata workarounds, which the PS does not describe and the
//! model therefore cannot.
//!
//! A firmware that *uses* an absent block waits for an event that never comes,
//! and that is the honest failure: the board's file lists every block mapped
//! this way, and the RADIO is one of them.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::space::{MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::machine::realize::Instance;
use crate::machine::validate::{ClassSchema, PropSchema};

const CLASS_NAME: &str = "nrf.absent";

#[derive(Debug)]
struct Nothing;

impl MemOps for Nothing {
    fn read(&self, _offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        dst.fill(0);
        Ok(())
    }

    fn write(&self, _offset: u64, _src: &[u8], _attrs: MemAttrs) -> MemResult {
        Ok(())
    }
}

/// A block that reads zero and ignores writes.
#[derive(Debug)]
pub struct Absent {
    region: RegionRef,
}

impl Absent {
    /// Build one `size` bytes long (4 KiB by default).
    ///
    /// # Errors
    ///
    /// For a property it does not take.
    pub fn new(props: &Props) -> Result<Absent> {
        let mut r = props.reader();
        let size = r.or_size("size", 0x1000)?;
        r.finish()?;
        Ok(Absent {
            region: Arc::new(Region::io("absent", size, Arc::new(Nothing))),
        })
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

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }
}

impl Instance for Absent {}

/// The `nrf.absent` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: 1,
    summary: "an nRF52 block not modelled: reads zero, ignores writes",
    properties: &[PropertySpec {
        name: "size",
        kind: ValueKind::Size,
        required: false,
        summary: "how many bytes it decodes (default 4K)",
    }],
    construct: |props| Ok(Box::new(Absent::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Absent::new(props)?)))
}

/// What the validator should know about `nrf.absent`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("size", ValueKind::Size))
            .region("")
            .region("regs"),
    ]
}
