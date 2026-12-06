//! The ESP32-S3's EXTMEM (`0x600c_4000`): the caches' control registers
//! (S3 TRM v1.8 chapter 4, "Cache"; offsets and bits from ESP-IDF's
//! `soc/extmem_reg.h`).
//!
//! rsemu's caches hold no lines (`super::cache` reads the arrays directly),
//! so every operation the cache controller would carry out — sync, lock,
//! occupy, preload, autoload, freeze — is finished the moment it is asked
//! for. Everything is stored, and every "done" flag reads set: `LOCK_DONE`,
//! `SYNC_DONE`, `OCCUPY_DONE`, `PRELOAD_DONE`, `AUTOLOAD_DONE` and
//! `FREEZE_DONE` in their control registers, and `EXTMEM_CACHE_STATE`
//! (`0x130`) shows both caches idle (state 1 in `ICACHE_STATE`, bits 11:0,
//! and `DCACHE_STATE`, bits 23:12), which ESP-IDF polls before it touches a
//! cache.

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
pub const CLASS_NAME: &str = "esp32s3.extmem";

const STATE_VERSION: u32 = 1;

/// The register window.
pub const WINDOW_LEN: u64 = 0x1000;

const WORDS: usize = (WINDOW_LEN / 4) as usize;

/// The registers with a "done" flag, and the flag.
const DONE: &[(u32, u32)] = &[
    (0x01c, 1 << 2),
    (0x028, 1 << 3),
    (0x034, 1 << 1),
    (0x040, 1 << 1),
    (0x04c, 1 << 3),
    (0x07c, 1 << 2),
    (0x088, 1 << 1),
    (0x094, 1 << 1),
    (0x0a0, 1 << 3),
    (0x150, 1 << 2),
    (0x154, 1 << 2),
];
/// `EXTMEM_CACHE_STATE_REG`, both caches idle.
const CACHE_STATE: u32 = 0x130;
const IDLE: u32 = (1 << 12) | 1;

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
        if offset == CACHE_STATE {
            return IDLE;
        }
        match DONE.iter().find(|(o, _)| *o == offset) {
            Some(&(_, bit)) => v | bit,
            None => v,
        }
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        let mut w = self.words.lock();
        let slot = &mut w[(offset / 4) as usize];
        *slot = merge(*slot, value, mask);
    }
}

/// The S3's EXTMEM.
pub struct Extmem {
    regs: Arc<Regs>,
    region: RegionRef,
}

impl fmt::Debug for Extmem {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Extmem").finish_non_exhaustive()
    }
}

impl Default for Extmem {
    fn default() -> Extmem {
        Extmem::fresh()
    }
}

impl Extmem {
    /// A block in its reset state: every register zero.
    #[must_use]
    pub fn fresh() -> Extmem {
        let regs = Arc::new(Regs {
            words: Mutex::with_rank(LockRank::DEVICE, alloc::vec![0; WORDS]),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::clone(&regs))) as Arc<dyn MemOps>,
        ));
        Extmem { regs, region }
    }

    /// Build one from properties: it has none.
    ///
    /// # Errors
    ///
    /// Any property at all.
    pub fn new(props: &Props) -> Result<Extmem> {
        props.reader().finish()?;
        Ok(Extmem::fresh())
    }

    /// A register as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        self.regs.read(offset & !3, true)
    }
}

/// The `esp32s3.extmem` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32-S3 EXTMEM: the caches' control registers, stored, every operation done and both caches idle",
    properties: &[],
    construct: |props| Ok(Box::new(Extmem::new(props)?)),
};

impl Device for Extmem {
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

impl Instance for Extmem {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Extmem::new(props)?)))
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
    fn every_operation_is_done_and_the_caches_idle() {
        let a = Extmem::fresh();
        assert_eq!(a.peek(CACHE_STATE), IDLE);
        a.regs.write(0x028, 1, !0);
        assert_eq!(a.peek(0x028), 1 | (1 << 3), "sync done");
        a.regs.write(0x200, 0x1234, !0);
        assert_eq!(a.peek(0x200), 0x1234);
        let b = Extmem::fresh();
        snapshot_round_trip(&a, &b, CLASS_NAME, STATE_VERSION);
        assert_eq!(b.peek(0x200), 0x1234);
    }
}
