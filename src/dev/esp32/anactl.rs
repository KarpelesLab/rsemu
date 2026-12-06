//! The analog-control registers at `0x6000_e000` on both parts: the ESP32's
//! `ANA_CONFIG` (`0x44`) and the S3's internal I2C master for the analog
//! blocks (`I2C_MST_ANA_CONF0`, `0x40`; `ANA_CONFIG`/`ANA_CONFIG2`, `0x44` and
//! `0x48`), as ESP-IDF's `soc/regi2c_defs.h` places them.
//!
//! The analog blocks themselves — the BBPLL, the APLL, the SAR ADC — are not
//! modelled: their internal registers are what the ROM's `rom_i2c_writeReg`
//! family keeps (`super::rom`), and the clocks run at the rates the machine
//! file gives whatever is written. So everything here is stored, with one
//! exception: `I2C_MST_ANA_CONF0`'s `BBPLL_CAL_DONE` (bit 24) reads set. ESP-IDF
//! waits for it after reprogramming the S3's PLL (`rtc_clk.c`), and a PLL
//! that is not modelled has nothing to calibrate.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::{Block, Window, merge};
use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::space::{MemOps, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::machine::Instance;

/// The class name.
pub const CLASS_NAME: &str = "esp32.ana-ctl";

const STATE_VERSION: u32 = 1;

/// The register window.
pub const WINDOW_LEN: u64 = 0x100;

const WORDS: usize = (WINDOW_LEN / 4) as usize;

/// `I2C_MST_ANA_CONF0_REG`'s offset and its `BBPLL_CAL_DONE`.
const ANA_CONF0: u32 = 0x40;
const BBPLL_CAL_DONE: u32 = 1 << 24;

struct Regs {
    words: Mutex<Vec<u32>>,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs").finish_non_exhaustive()
    }
}

impl Block for Regs {
    fn read(&self, offset: u32, _debug: bool) -> u32 {
        let v = self.words.lock()[(offset / 4) as usize];
        if offset == ANA_CONF0 {
            v | BBPLL_CAL_DONE
        } else {
            v
        }
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        let mut w = self.words.lock();
        let slot = &mut w[(offset / 4) as usize];
        *slot = merge(*slot, value, mask);
    }
}

/// The analog-control block.
pub struct AnaCtl {
    regs: Arc<Regs>,
    region: RegionRef,
}

impl fmt::Debug for AnaCtl {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("AnaCtl").finish_non_exhaustive()
    }
}

impl Default for AnaCtl {
    fn default() -> AnaCtl {
        AnaCtl::fresh()
    }
}

impl AnaCtl {
    /// A block in its reset state: every register zero.
    #[must_use]
    pub fn fresh() -> AnaCtl {
        let regs = Arc::new(Regs {
            words: Mutex::with_rank(LockRank::DEVICE, alloc::vec![0; WORDS]),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::clone(&regs))) as Arc<dyn MemOps>,
        ));
        AnaCtl { regs, region }
    }

    /// Build one from properties: it has none.
    ///
    /// # Errors
    ///
    /// Any property at all.
    pub fn new(props: &Props) -> Result<AnaCtl> {
        props.reader().finish()?;
        Ok(AnaCtl::fresh())
    }

    /// A register as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        self.regs.read(offset & !3, true)
    }
}

/// The `esp32.ana-ctl` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32/ESP32-S3 analog control at 0x6000e000: ANA_CONFIG and the S3's analog I2C master, stored; the BBPLL reads calibrated",
    properties: &[],
    construct: |props| Ok(Box::new(AnaCtl::new(props)?)),
};

impl Device for AnaCtl {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.regs.words.lock().fill(0);
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        for v in self.regs.words.lock().iter() {
            w.write_u32(*v)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut words = alloc::vec![0u32; WORDS];
        for v in &mut words {
            *v = r.read_u32()?;
        }
        *self.regs.words.lock() = words;
        Ok(())
    }
}

impl Instance for AnaCtl {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(AnaCtl::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::ClassSchema;
    ClassSchema::new(CLASS_NAME).region("").region("regs")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::esp32::testutil::snapshot_round_trip;

    #[test]
    fn the_pll_reads_calibrated_and_the_rest_stores() {
        let a = AnaCtl::fresh();
        assert_eq!(a.peek(ANA_CONF0), BBPLL_CAL_DONE);
        a.regs.write(ANA_CONF0, 0x0c, !0);
        assert_eq!(a.peek(ANA_CONF0), BBPLL_CAL_DONE | 0x0c);
        a.regs.write(0x44, 0xffff_0000, 0xffff_0000);
        assert_eq!(a.peek(0x44), 0xffff_0000);
        let b = AnaCtl::fresh();
        snapshot_round_trip(&a, &b, CLASS_NAME, STATE_VERSION);
        assert_eq!(b.peek(0x44), 0xffff_0000);
    }
}
