//! The RP2350 system configuration block (`SYSCFG`, datasheet §12.15.2).
//!
//! | Offset | Register | Mask | Reset | |
//! | --- | --- | --- | --- | --- |
//! | `0x00` | `PROC_CONFIG` | `0x3` | 0 | read-only `PROC0_HALTED`/`PROC1_HALTED` |
//! | `0x04` | `PROC_IN_SYNC_BYPASS` | `0xffff_ffff` | 0 | GPIO 0-31 input synchroniser bypass |
//! | `0x08` | `PROC_IN_SYNC_BYPASS_HI` | `0xff00_ffff` | 0 | the same for GPIO 32-47, USB and QSPI |
//! | `0x0c` | `DBGFORCE` | `0xe` writable | `0x6` | bit-bang the SWD port: `ATTACH`, `SWCLK`, `SWDI`; `SWDO` (bit 0) is read-only |
//! | `0x10` | `MEMPOWERDOWN` | `0x1fff` | 0 | power down SRAM0-9, USB, ROM and boot RAM memories |
//! | `0x14` | `AUXCTRL` | `0xff` | 0 | auxiliary controls |
//!
//! **Storage with the right masks and reset values, and nothing behind it.**
//! Specifically:
//!
//! * `PROC_CONFIG` always reads zero: the halted flags are not connected to
//!   the processors' halt state.
//! * `DBGFORCE.SWDO` reads zero: there is no debug port to bit-bang.
//! * `MEMPOWERDOWN` powers nothing down — a memory whose bit is set keeps its
//!   contents and stays readable.
//! * The synchroniser bypass and `AUXCTRL` bits change nothing observable.
//!
//! The block has a `reset` input for `RESETS.RESET.SYSCFG` (bit 20;
//! [`resetin`]): the rising edge puts every register back to
//! the reset value above, and a held block reads zero and drops writes.
//! pico-sdk never pulses it — `runtime_init_early_resets` leaves SYSCFG
//! alone — and only releases it with everything else.
//!
//! Sources: the RP2350 datasheet §12.15.2; pico-sdk `hardware/regs/syscfg.h`
//! (BSD-3-Clause) for the masks and reset values.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Result};
use crate::core::props::Props;
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::WireId;
use crate::dev::rp2::alias::{Aliased, AliasOp, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::machine::Instance;
use crate::machine::validate::ClassSchema;

const CLASS_NAME: &str = "rp.syscfg";
/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
const STATE_VERSION: u32 = 2;

/// The writable registers, as `(offset, writable mask, reset value)`, in the
/// order the snapshot holds them. `PROC_CONFIG` at `0x00` is read-only and
/// has no entry.
const REGS: [(u64, u32, u32); 5] = [
    (0x04, 0xffff_ffff, 0), // PROC_IN_SYNC_BYPASS
    (0x08, 0xff00_ffff, 0), // PROC_IN_SYNC_BYPASS_HI
    (0x0c, 0x0000_000e, 6), // DBGFORCE: SWCLK and SWDI reset high
    (0x10, 0x0000_1fff, 0), // MEMPOWERDOWN
    (0x14, 0x0000_00ff, 0), // AUXCTRL
];

type Words = [u32; REGS.len()];

fn power_on() -> Words {
    REGS.map(|(_, _, reset)| reset)
}

#[derive(Debug)]
struct Registers {
    words: Mutex<Words>,
    /// The `RESETS` line.
    reset: ResetInput,
}

impl Resettable for Registers {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn line_reset(&self) {
        *self.words.lock() = power_on();
    }
}

impl RegBlock for Registers {
    fn read_reg(&self, offset: u64, _attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        let words = self.words.lock();
        Ok(REGS
            .iter()
            .position(|&(at, _, _)| at == offset)
            .map_or(0, |i| words[i]))
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, _attrs: MemAttrs) -> MemResult {
        if let Some(i) = REGS.iter().position(|&(at, _, _)| at == offset) {
            let mut words = self.words.lock();
            words[i] = op.apply(words[i], wdata) & REGS[i].1;
        }
        Ok(())
    }

    fn held_in_reset(&self) -> bool {
        self.reset.held()
    }
}

/// The RP2350 system configuration block.
#[derive(Debug)]
pub struct Syscfg {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Syscfg {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`](crate::core::error::Error::Property) if a property
    /// was given: this class takes none.
    pub fn new(props: &Props) -> Result<Syscfg> {
        props.reader().finish()?;
        Ok(Syscfg::default())
    }
}

impl Default for Syscfg {
    fn default() -> Syscfg {
        let regs = Arc::new(Registers {
            words: Mutex::with_rank(LockRank::DEVICE, power_on()),
            reset: ResetInput::new(),
        });
        let region = Arc::new(Region::io(
            "syscfg",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&regs))),
        ));
        Syscfg { regs, region }
    }
}

impl Device for Syscfg {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.words.lock() = power_on();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.regs.reset.save(w)?;
        let words = *self.regs.words.lock();
        for word in words {
            w.write_u32(word)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.regs.reset.load(r)?;
        let mut words = power_on();
        for (word, (_, mask, _)) in words.iter_mut().zip(REGS) {
            *word = r.read_u32()? & mask;
        }
        *self.regs.words.lock() = words;
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        resetin::sink(&self.regs, port, sources)
    }
}

impl Instance for Syscfg {}

/// The `rp.syscfg` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 system configuration: input sync bypass, DBGFORCE, MEMPOWERDOWN and AUXCTRL \
              as storage",
    properties: &[],
    construct: |props| Ok(Box::new(Syscfg::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Syscfg::new(props)?)))
}

/// What the validator should know about `rp.syscfg`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![resetin::port(
        ClassSchema::new(CLASS_NAME).region("").region("regs"),
    )]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::MemOps;

    fn read(dev: &Syscfg, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Syscfg, offset: u64, value: u32) {
        Aliased(Arc::clone(&dev.regs))
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    #[test]
    fn reset_values_and_masks() {
        let dev = Syscfg::default();
        for (offset, reset) in [(0x00, 0), (0x04, 0), (0x08, 0), (0x0c, 6), (0x10, 0), (0x14, 0)] {
            assert_eq!(read(&dev, offset), reset, "reset of {offset:#x}");
        }
        for offset in (0x00..=0x18).step_by(4) {
            write(&dev, offset, 0xffff_ffff);
        }
        // PROC_CONFIG is read-only, and SWDO in DBGFORCE is too.
        assert_eq!(read(&dev, 0x00), 0);
        assert_eq!(read(&dev, 0x04), 0xffff_ffff);
        assert_eq!(read(&dev, 0x08), 0xff00_ffff);
        assert_eq!(read(&dev, 0x0c), 0xe);
        assert_eq!(read(&dev, 0x10), 0x1fff);
        assert_eq!(read(&dev, 0x14), 0xff);
        assert_eq!(read(&dev, 0x18), 0);
    }

    fn bus_read(dev: &Syscfg, offset: u64) -> u32 {
        let mut word = [0u8; 4];
        Aliased(Arc::clone(&dev.regs))
            .read(offset, &mut word, MemAttrs::DEFAULT)
            .unwrap();
        u32::from_le_bytes(word)
    }

    #[test]
    fn the_resets_line_restores_the_reset_values_and_holds_the_block_deaf() {
        use crate::dev::rp2::resetin::testkit as line;

        let dev = Syscfg::default();
        write(&dev, 0x14, 0x5a);
        write(&dev, 0x0c, 0x8);
        let pin = line::wire(&dev);
        assert_eq!(bus_read(&dev, 0x0c), 0, "a held block reads zero");
        write(&dev, 0x14, 0xff);
        line::set(&pin, false);
        assert_eq!(bus_read(&dev, 0x0c), 6);
        assert_eq!(bus_read(&dev, 0x14), 0, "and the write was dropped");
        write(&dev, 0x10, 0x1fff);
        line::pulse(&pin);
        assert_eq!(bus_read(&dev, 0x10), 0);
    }

    #[test]
    fn the_aliases_set_and_clear_fields() {
        let dev = Syscfg::default();
        // hw_set_bits(&syscfg_hw->dbgforce, ATTACH), then clear SWCLK.
        write(&dev, 0x2000 + 0x0c, 0x8);
        assert_eq!(read(&dev, 0x0c), 0xe);
        write(&dev, 0x3000 + 0x0c, 0x4);
        assert_eq!(read(&dev, 0x0c), 0xa);
        write(&dev, 0x1000 + 0x0c, 0xf);
        assert_eq!(read(&dev, 0x0c), 0x4);
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let saved = Syscfg::default();
        write(&saved, 0x04, 0x1234_5678);
        write(&saved, 0x10, 0x0155);
        write(&saved, 0x0c, 0x8);
        let restored = Syscfg::default();
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.words.lock();
        assert_eq!(before, *restored.regs.words.lock());
        assert_ne!(before, power_on());
        Device::reset(&saved, ResetKind::Cold);
        assert_eq!(*saved.regs.words.lock(), power_on());
    }
}
