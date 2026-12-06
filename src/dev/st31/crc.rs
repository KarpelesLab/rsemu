//! The ST31 CRC-16 / CRC-32 accelerator, `st31.crc`.
//!
//! A single-cycle engine with no busy flag at `0x4000_2200`
//! (`docs/platforms/st31h320.md`, "CRC"):
//!
//! | Offset | Register | Access | Reset |
//! | --- | --- | --- | --- |
//! | `0x00` | `CRC_IN` | w | 0 |
//! | `0x04` | `CRC_OUT` | r | `0xFFFF` |
//! | `0x08` | `CRC_INIT` | w (reads 0) | 0 |
//! | `0x0C` | `CRC_CTRL` | rw | `0x4` |
//!
//! # The engine ("model L")
//!
//! The notes leave open which way the internal register shifts, and the
//! ST31H320 answered it: a **left-shifting** register with the plain
//! polynomial (`0x1021` or `0x04C11DB7`) reproduces all 96 measured
//! combinations (the silicon measurements, "CRC"). So, per input bit
//! `b`:
//!
//! ```text
//! top = reg[W-1]; reg <<= 1; if top ^ b { reg ^= poly }
//! ```
//!
//! with the bits of each byte taken LSB first unless `CTRL[0]`
//! (`IN_BIT_BIG_ENDIAN`) is set, and a 32-bit `CRC_IN` (`CTRL[3]`) consumed
//! least significant byte first (observed). `CRC_OUT` is the register,
//! complemented unless `CTRL[1]` (`CRC_COMP_DIS`), then bit-reversed over the
//! register width when `CTRL[2]` (`INV_ISO`). The reset value `CTRL = 0x4`
//! with an initial value of `0xFFFF` is then CRC-16/X-25 (`"123456789"` →
//! `0x906E`), and the vendor's residue recipe ends on `0x1D0F`, both as
//! measured.
//!
//! `CRC_OUT` resets to `0xFFFF` with complementing on, so the register itself
//! resets to zero. Writing `CRC_INIT` loads it (the low sixteen bits in
//! CRC-16 mode). Changing `CRC_CTRL` does not reload anything.
//!
//! # Pins
//!
//! `addr-err`, `park` (`CLK_PARK` bit 4) and `rst`, as every block
//! ([`common`]).

use alloc::boxed::Box;
use alloc::sync::Arc;
use core::fmt;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{WireId, WireSource};
use crate::machine::Instance;
use crate::machine::validate::ClassSchema;

use super::common::{self, Common};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st31.crc";
const STATE_VERSION: u32 = 1;
/// The decoded window: four registers.
pub const REGISTER_BYTES: u64 = 0x10;

const CTRL_IN_MSB_FIRST: u32 = 1 << 0;
const CTRL_COMP_DIS: u32 = 1 << 1;
const CTRL_INV_ISO: u32 = 1 << 2;
const CTRL_DAT32: u32 = 1 << 3;
const CTRL_CRC32: u32 = 1 << 4;
const CTRL_MASK: u32 = 0x1f;
const CTRL_RESET: u32 = CTRL_INV_ISO;

const POLY16: u32 = 0x1021;
const POLY32: u32 = 0x04c1_1db7;

/// The engine's state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    reg: u32,
    ctrl: u32,
}

impl Default for State {
    fn default() -> State {
        State {
            reg: 0,
            ctrl: CTRL_RESET,
        }
    }
}

impl State {
    fn width(&self) -> u32 {
        if self.ctrl & CTRL_CRC32 != 0 { 32 } else { 16 }
    }

    fn mask(&self) -> u32 {
        if self.width() == 32 { u32::MAX } else { 0xffff }
    }

    fn feed_byte(&mut self, byte: u8) {
        let width = self.width();
        let mask = self.mask();
        let poly = if width == 32 { POLY32 } else { POLY16 };
        for i in 0..8 {
            let bit = if self.ctrl & CTRL_IN_MSB_FIRST != 0 {
                (byte >> (7 - i)) & 1
            } else {
                (byte >> i) & 1
            };
            let top = (self.reg >> (width - 1)) & 1;
            self.reg = (self.reg << 1) & mask;
            if top ^ u32::from(bit) != 0 {
                self.reg ^= poly;
            }
        }
    }

    fn feed(&mut self, value: u32) {
        if self.ctrl & CTRL_DAT32 != 0 {
            for byte in value.to_le_bytes() {
                self.feed_byte(byte);
            }
        } else {
            self.feed_byte(value as u8);
        }
    }

    fn output(&self) -> u32 {
        let mut v = self.reg & self.mask();
        if self.ctrl & CTRL_COMP_DIS == 0 {
            v = !v & self.mask();
        }
        if self.ctrl & CTRL_INV_ISO != 0 {
            v = v.reverse_bits() >> (32 - self.width());
        }
        v
    }
}

struct Regs {
    common: Arc<Common>,
    state: Mutex<State>,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs")
            .field("common", &self.common)
            .finish_non_exhaustive()
    }
}

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !self.common.admit(dst.len(), offset, None, attrs)? {
            dst.fill(0);
            return Ok(());
        }
        let state = self.state.lock();
        let value = match offset {
            // `CRC_IN` and `CRC_INIT` are write-only: they read 0 (observed for
            // `CRC_INIT`).
            0x00 | 0x08 => 0,
            0x04 => state.output(),
            0x0c => state.ctrl,
            _ => {
                drop(state);
                return self.common.refuse(Some(dst), attrs);
            }
        };
        common::put(dst, value);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !self.common.admit(src.len(), offset, None, attrs)? {
            return Ok(());
        }
        if attrs.debug {
            // Feeding the engine from a debugger would corrupt the guest's sum.
            return Err(crate::core::error::BusError::BadAccess);
        }
        let value = common::word(src);
        let mut state = self.state.lock();
        match offset {
            0x00 => state.feed(value),
            0x04 => {}
            0x08 => state.reg = value & state.mask(),
            0x0c => state.ctrl = value & CTRL_MASK,
            _ => {
                drop(state);
                return self.common.refuse(None, attrs);
            }
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// The ST31 CRC accelerator.
#[derive(Debug)]
pub struct Crc {
    regs: Arc<Regs>,
    region: RegionRef,
}

impl Crc {
    /// Validate `props` and build the block.
    ///
    /// # Errors
    ///
    /// An unknown property.
    pub fn new(props: &Props) -> Result<Crc> {
        props.reader().finish()?;
        Ok(Crc::build())
    }

    /// Build one directly.
    #[must_use]
    pub fn build() -> Crc {
        let regs = Arc::new(Regs {
            common: Arc::new(Common::new()),
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
        });
        let region = Arc::new(Region::io(
            "crc",
            REGISTER_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Crc { regs, region }
    }

    /// What `CRC_OUT` reads.
    #[must_use]
    pub fn output(&self) -> u32 {
        self.regs.state.lock().output()
    }
}

impl Device for Crc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::default();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.regs.state.lock();
        w.write_u32(s.reg)?;
        w.write_u32(s.ctrl)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let s = State {
            reg: r.read_u32()?,
            ctrl: r.read_u32()? & CTRL_MASK,
        };
        *self.regs.state.lock() = s;
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        common::ok_or_unknown(self.regs.common.connect(port, &source), port, CLASS_NAME)
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let weak = Arc::downgrade(&self.regs);
        Common::sink(
            &self.regs.common,
            port,
            sources,
            Some(Arc::new(move |high| {
                if high && let Some(regs) = weak.upgrade() {
                    *regs.state.lock() = State::default();
                }
            })),
        )
    }
}

impl Instance for Crc {}

/// The `st31.crc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ST31 CRC-16/CRC-32 accelerator",
    properties: &[],
    construct: |props| Ok(Box::new(Crc::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Crc::new(props)?)))
}

/// What the validator should know about `st31.crc`.
#[must_use]
pub fn schema() -> ClassSchema {
    common::ports(ClassSchema::new(CLASS_NAME).region("").region("regs"), true)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn poke(c: &Crc, off: u64, v: u32) {
        c.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn run(ctrl: u32, init: u32, data: &[u8]) -> u32 {
        let c = Crc::build();
        poke(&c, 0x0c, ctrl);
        poke(&c, 0x08, init);
        for &b in data {
            poke(&c, 0x00, u32::from(b));
        }
        c.output()
    }

    #[test]
    fn a_snapshot_round_trips() {
        let c = Crc::build();
        poke(&c, 0x0c, 0x1);
        poke(&c, 0x00, 0x31);
        crate::dev::st31::common::assert_round_trip(&c, &Crc::build());
    }

    #[test]
    fn the_reset_ctrl_gives_x25() {
        assert_eq!(Crc::build().output(), 0xffff);
        assert_eq!(run(0x4, 0xffff, b"123456789"), 0x906e);
    }

    #[test]
    fn model_l_table_from_the_notes() {
        assert_eq!(run(0x1, 0xffff, b"123456789"), 0xd64e);
        assert_eq!(run(0x6, 0xc6c6, b"123456789"), 0xbf05);
        assert_eq!(run(0x14, 0xffff_ffff, b"123456789"), 0xcbf4_3926);
    }

    #[test]
    fn word_input_is_least_significant_byte_first() {
        let c = Crc::build();
        poke(&c, 0x0c, 0x14 | CTRL_DAT32);
        poke(&c, 0x08, 0xffff_ffff);
        poke(&c, 0x00, 0x3433_3231);
        poke(&c, 0x00, 0x3837_3635);
        poke(&c, 0x0c, 0x14);
        poke(&c, 0x00, u32::from(b'9'));
        assert_eq!(c.output(), 0xcbf4_3926);
    }

    #[test]
    fn the_vendor_residue_recipe_ends_on_1d0f() {
        let c = Crc::build();
        poke(&c, 0x0c, 0x0);
        poke(&c, 0x08, 0xffff);
        for &b in b"123456789" {
            poke(&c, 0x00, u32::from(b));
        }
        let out = c.output();
        poke(&c, 0x0c, CTRL_COMP_DIS | CTRL_IN_MSB_FIRST);
        // Feed bytes MSB-first from the start, as the recipe's reading needs.
        let c2 = Crc::build();
        poke(&c2, 0x0c, CTRL_IN_MSB_FIRST);
        poke(&c2, 0x08, 0xffff);
        for &b in b"123456789" {
            poke(&c2, 0x00, u32::from(b));
        }
        let out2 = c2.output();
        poke(&c2, 0x0c, CTRL_COMP_DIS | CTRL_IN_MSB_FIRST);
        poke(&c2, 0x00, out2 >> 8);
        poke(&c2, 0x00, out2 & 0xff);
        assert_eq!(c2.output(), 0x1d0f);
        let _ = out;
    }
}
