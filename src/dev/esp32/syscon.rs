//! SYSCON / APB_CTRL (`0x3ff6_6000` on the ESP32, `0x6002_6000` on the S3):
//! the system clock and tick configuration, stored, and the date register
//! the ESP32's chip revision is read from.
//!
//! Every register here is stored with the reset value `soc/syscon_reg.h`
//! (ESP32) or `soc/apb_ctrl_reg.h` (S3) gives, and changes nothing: the
//! clock tree is fixed in this model, so `SYSCLK_CONF`'s divider and the
//! tick configurations are only read back.
//!
//! One bit matters. ESP-IDF reads an ESP32's revision from two eFuse bits
//! and a third "ECO" bit, bit 31 of `SYSCON_DATE` (`0x7c`): set on a v3.x
//! part. `eco3 = true` (the default for `chip = "esp32"`) makes `DATE` read
//! `0x96042000`, the header's reset value with that bit set, which with the
//! eFuse bits [`super::efuse`] mints is an ESP32-D0WDQ6-V3.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::{Block, Chip, Window, merge};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::space::{MemOps, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::machine::Instance;

/// The class name.
pub const CLASS_NAME: &str = "esp32.syscon";

const STATE_VERSION: u32 = 1;

/// The register window.
pub const WINDOW_LEN: u64 = 0x400;

const WORDS: usize = (WINDOW_LEN / 4) as usize;
const ESP32_DATE: u32 = 0x7c;
const ECO_BIT: u32 = 1 << 31;

const RESET_ESP32: &[(u32, u32)] = &[
    (0x000, 0x0000_2000),
    (0x004, 0x0000_0027),
    (0x008, 0x0000_004f),
    (0x00c, 0x0000_000b),
    (0x010, 0x007f_8240),
    (0x014, 0x0000_01fe),
    (0x018, 0x0208_ff08),
    (0x01c, 0x0f0f_0f0f),
    (0x020, 0x0f0f_0f0f),
    (0x024, 0x0f0f_0f0f),
    (0x028, 0x0f0f_0f0f),
    (0x02c, 0x0f0f_0f0f),
    (0x030, 0x0f0f_0f0f),
    (0x034, 0x0f0f_0f0f),
    (0x038, 0x0f0f_0f0f),
    (0x03c, 0x0000_0063),
    (0x07c, 0x1604_2000),
];

const RESET_S3: &[(u32, u32)] = &[
    (0x000, 0x0000_0001),
    (0x004, 0x0001_0727),
    (0x008, 0x0000_07ff),
    (0x014, 0xfffc_e030),
    (0x028, 0x0000_00ff),
    (0x02c, 0x0000_00ff),
    (0x030, 0x0000_00ff),
    (0x034, 0x0000_00ff),
    (0x03c, 0x1000_0000),
    (0x040, 0x2000_0000),
    (0x044, 0x3000_0000),
    (0x048, 0x0000_1000),
    (0x04c, 0x0000_1000),
    (0x050, 0x0000_1000),
    (0x054, 0x0000_1000),
    (0x058, 0x0000_00ff),
    (0x05c, 0x0000_00ff),
    (0x060, 0x0000_00ff),
    (0x064, 0x0000_00ff),
    (0x06c, 0x1000_0000),
    (0x070, 0x2000_0000),
    (0x074, 0x3000_0000),
    (0x078, 0x0000_1000),
    (0x07c, 0x0000_1000),
    (0x080, 0x0000_1000),
    (0x084, 0x0000_1000),
    (0x09c, 0x0000_0055),
    (0x0a0, 0x0020_0000),
    (0x0bc, 0x001f_eff0),
    (0x0c0, 0x003f_fff0),
];

struct Regs {
    chip: Chip,
    eco3: bool,
    words: Mutex<Vec<u32>>,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs")
            .field("chip", &self.chip)
            .finish_non_exhaustive()
    }
}

impl Regs {
    fn reset_words(&self) -> Vec<u32> {
        let mut w = alloc::vec![0u32; WORDS];
        let table = match self.chip {
            Chip::Esp32 => RESET_ESP32,
            Chip::Esp32S3 => RESET_S3,
        };
        for &(off, v) in table {
            w[(off / 4) as usize] = v;
        }
        if self.chip == Chip::Esp32 && self.eco3 {
            w[(ESP32_DATE / 4) as usize] |= ECO_BIT;
        }
        w
    }
}

impl Block for Regs {
    fn read(&self, offset: u32, _debug: bool) -> u32 {
        self.words.lock()[(offset / 4) as usize]
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        if self.chip == Chip::Esp32 && offset == ESP32_DATE {
            return;
        }
        let mut w = self.words.lock();
        let slot = &mut w[(offset / 4) as usize];
        *slot = merge(*slot, value, mask);
    }
}

/// SYSCON / APB_CTRL.
pub struct Syscon {
    regs: Arc<Regs>,
    region: RegionRef,
}

impl fmt::Debug for Syscon {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Syscon")
            .field("regs", &self.regs)
            .finish_non_exhaustive()
    }
}

impl Syscon {
    /// A block for `chip`, with the ESP32's ECO bit as `eco3` says.
    #[must_use]
    pub fn with_chip(chip: Chip, eco3: bool) -> Syscon {
        let regs = Arc::new(Regs {
            chip,
            eco3,
            words: Mutex::with_rank(LockRank::DEVICE, Vec::new()),
        });
        *regs.words.lock() = regs.reset_words();
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::clone(&regs))) as Arc<dyn MemOps>,
        ));
        Syscon { regs, region }
    }

    /// Build one from properties: `chip` and `eco3` (default true).
    ///
    /// # Errors
    ///
    /// An unknown or ill-typed property.
    pub fn new(props: &Props) -> Result<Syscon> {
        let mut r = props.reader();
        let chip = Chip::from_reader(&mut r)?;
        let eco3: bool = r.or("eco3", true)?;
        r.finish()?;
        Ok(Syscon::with_chip(chip, eco3))
    }

    /// A register as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        self.regs.read(offset & !3, true)
    }
}

/// The `esp32.syscon` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32/ESP32-S3 SYSCON (APB_CTRL): stored clock configuration, the ESP32's ECO revision bit",
    properties: &[
        PropertySpec {
            name: "chip",
            kind: ValueKind::Str,
            required: false,
            summary: "the register layout: `esp32` (default) or `esp32s3`",
        },
        PropertySpec {
            name: "eco3",
            kind: ValueKind::Bool,
            required: false,
            summary: "the ESP32's DATE bit 31, set on a v3 part (default true)",
        },
    ],
    construct: |props| Ok(Box::new(Syscon::new(props)?)),
};

impl Device for Syscon {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        let w = self.regs.reset_words();
        *self.regs.words.lock() = w;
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

impl Instance for Syscon {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Syscon::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("chip", ValueKind::Str).values(Chip::NAMES))
        .prop(PropSchema::new("eco3", ValueKind::Bool))
        .region("")
        .region("regs")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::esp32::testutil::snapshot_round_trip;

    #[test]
    fn the_esp32_date_carries_the_eco_bit_and_the_rest_stores() {
        let s = Syscon::with_chip(Chip::Esp32, true);
        assert_eq!(s.peek(ESP32_DATE), 0x9604_2000);
        assert_eq!(
            Syscon::with_chip(Chip::Esp32, false).peek(ESP32_DATE),
            0x1604_2000
        );
        s.regs.write(0, 0x1234, !0);
        assert_eq!(s.peek(0), 0x1234);
        s.regs.write(ESP32_DATE, 0, !0);
        assert_eq!(s.peek(ESP32_DATE), 0x9604_2000, "read-only here");
        let r = Syscon::with_chip(Chip::Esp32, true);
        snapshot_round_trip(&s, &r, CLASS_NAME, STATE_VERSION);
        assert_eq!(
            Syscon::with_chip(Chip::Esp32S3, true).peek(0x004),
            0x0001_0727
        );
    }
}
