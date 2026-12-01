//! The RP2350 subsystem reset controller (`RESETS`, datasheet §7.5).
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x0` | `RESET` | one bit per peripheral; set holds it in reset. Resets to all ones |
//! | `0x4` | `WDSEL` | which peripherals a watchdog reset also resets. Storage |
//! | `0x8` | `RESET_DONE` | read-only: the peripheral has come out of reset |
//!
//! A peripheral leaves reset in the cycle its bit clears, so `RESET_DONE` is
//! the complement of `RESET`. That is the whole contract firmware has with
//! this block: the boot ROM and the SDK's `unreset_block_wait` both clear
//! bits through the CLR alias and spin until the same bits read back set in
//! `RESET_DONE`.
//!
//! **The reset lines themselves are not wired.** A block whose bit is set
//! here still answers and keeps its state; pulling a bit does not put the
//! peripheral back to its reset values. Firmware that resets a block and
//! relies on the registers reading their defaults afterwards will see stale
//! values.
//!
//! Sources: the RP2350 datasheet §7.5; pico-sdk `hardware/regs/resets.h`
//! (BSD-3-Clause) for the masks.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Result};
use crate::core::props::Props;
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::machine::Instance;
use crate::machine::validate::ClassSchema;

const CLASS_NAME: &str = "rp.resets";
const STATE_VERSION: u32 = 1;

const RESET: u64 = 0x0;
const WDSEL: u64 = 0x4;
const RESET_DONE: u64 = 0x8;

/// The implemented bits: `RESETS_RESET_BITS`, ADC (0) to USBCTRL (28).
const MASK: u32 = 0x1fff_ffff;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    reset: u32,
    wdsel: u32,
}

impl State {
    const POWER_ON: State = State {
        reset: MASK,
        wdsel: 0,
    };
}

#[derive(Debug)]
struct Registers {
    state: Mutex<State>,
}

impl RegBlock for Registers {
    fn read_reg(&self, offset: u64, _attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        let state = *self.state.lock();
        Ok(match offset {
            RESET => state.reset,
            WDSEL => state.wdsel,
            RESET_DONE => !state.reset & MASK,
            _ => 0,
        })
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, _attrs: MemAttrs) -> MemResult {
        let mut state = self.state.lock();
        match offset {
            RESET => state.reset = op.apply(state.reset, wdata) & MASK,
            WDSEL => state.wdsel = op.apply(state.wdsel, wdata) & MASK,
            _ => {}
        }
        Ok(())
    }
}

/// The RP2350 reset controller.
#[derive(Debug)]
pub struct Resets {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Resets {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`](crate::core::error::Error::Property) if a property
    /// was given: this class takes none.
    pub fn new(props: &Props) -> Result<Resets> {
        props.reader().finish()?;
        Ok(Resets::default())
    }
}

impl Default for Resets {
    fn default() -> Resets {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::POWER_ON),
        });
        let region = Arc::new(Region::io(
            "resets",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Resets { regs, region }
    }
}

impl Device for Resets {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::POWER_ON;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        w.write_u32(state.reset)?;
        w.write_u32(state.wdsel)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let state = State {
            reset: r.read_u32()? & MASK,
            wdsel: r.read_u32()? & MASK,
        };
        *self.regs.state.lock() = state;
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }
}

impl Instance for Resets {}

/// The `rp.resets` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 subsystem reset controller: RESET, WDSEL and a RESET_DONE that follows",
    properties: &[],
    construct: |props| Ok(Box::new(Resets::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Resets::new(props)?)))
}

/// What the validator should know about `rp.resets`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![ClassSchema::new(CLASS_NAME).region("").region("regs")]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::MemOps;

    fn read(dev: &Resets, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    #[test]
    fn reset_done_follows_a_release_through_the_clr_alias() {
        let dev = Resets::default();
        assert_eq!(read(&dev, RESET), MASK);
        assert_eq!(read(&dev, RESET_DONE), 0);
        // What the boot ROM does for TRNG, SHA256 and SYSINFO: 0x40023000.
        let ops = Aliased(Arc::clone(&dev.regs));
        ops.write(0x3000, &0x0222_0000u32.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(&dev, RESET_DONE), 0x0222_0000);
        ops.write(0x2000, &0x0020_0000u32.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(&dev, RESET_DONE), 0x0202_0000);
        // RESET_DONE is read-only, and bits 29-31 do not exist.
        ops.write(RESET_DONE, &[0xff; 4], MemAttrs::DEFAULT).unwrap();
        ops.write(RESET, &[0xff; 4], MemAttrs::DEFAULT).unwrap();
        assert_eq!(read(&dev, RESET), MASK);
        assert_eq!(read(&dev, RESET_DONE), 0);
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let saved = Resets::default();
        saved
            .regs
            .write_reg(RESET, 0x0123_4567, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
        saved
            .regs
            .write_reg(WDSEL, 0x0000_ffff, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
        let restored = Resets::default();
        crate::dev::rp2::round_trip(&saved, &restored);
        // One lock at a time: both are DEVICE rank.
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::POWER_ON);
    }

    #[test]
    fn a_reset_restores_power_on_values() {
        let dev = Resets::default();
        dev.regs
            .write_reg(RESET, 0, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(*dev.regs.state.lock(), State::POWER_ON);
    }
}
