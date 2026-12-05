//! The random number register (`RNG_DATA_REG`): `0x3ff75144` on the ESP32
//! (TRM v5.9 chapter 18, "Random Number Generator"), `0x6003507c` on the S3
//! (TRM v1.8 chapter 25).
//!
//! On silicon each read returns 32 bits from a generator fed by the radio's
//! thermal noise and an asynchronous clock. Here each read draws the next
//! word of a [`Stream`] seeded from the board's `seed` and this instance's
//! path ([`derive_seed`]): the machine runs the same way twice, which is the
//! point of an emulator and exactly what a guest that wants unpredictable
//! bytes must not rely on (`core::rand`'s contract). A debug read peeks
//! without drawing. The stream's position is saved and restored.

use alloc::boxed::Box;
use alloc::sync::Arc;
use core::fmt;

use super::{Block, Window};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::rand::{Stream, derive_seed};
use crate::core::space::{MemOps, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter};
use crate::core::sync::{LockRank, Mutex};
use crate::machine::Instance;

/// The class name.
pub const CLASS_NAME: &str = "esp32.rng";

const STATE_VERSION: u32 = 1;

/// The register: one word.
pub const WINDOW_LEN: u64 = 4;

struct Regs {
    stream: Mutex<Stream>,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs").finish_non_exhaustive()
    }
}

impl Block for Regs {
    fn read(&self, _offset: u32, debug: bool) -> u32 {
        let mut s = self.stream.lock();
        if debug {
            let mut copy = *s;
            copy.next_u32()
        } else {
            s.next_u32()
        }
    }

    fn write(&self, _offset: u32, _value: u32, _mask: u32) {}
}

/// The random number register.
pub struct Rng {
    regs: Arc<Regs>,
    region: RegionRef,
    seed: u64,
}

impl fmt::Debug for Rng {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Rng")
            .field("seed", &self.seed)
            .finish_non_exhaustive()
    }
}

impl Rng {
    /// A register drawing from `seed` until realize mixes the path in.
    #[must_use]
    pub fn with_seed(seed: u64) -> Rng {
        let regs = Arc::new(Regs {
            stream: Mutex::with_rank(LockRank::DEVICE, Stream::new(seed)),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::clone(&regs))) as Arc<dyn MemOps>,
        ));
        Rng { regs, region, seed }
    }

    /// Build one from properties: `seed` (default 1), the board's seed.
    ///
    /// # Errors
    ///
    /// An unknown or ill-typed property.
    pub fn new(props: &Props) -> Result<Rng> {
        let mut r = props.reader();
        let seed: u64 = r.or("seed", 1)?;
        r.finish()?;
        Ok(Rng::with_seed(seed))
    }
}

/// The `esp32.rng` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32/ESP32-S3 random number register: a seeded, reproducible stream",
    properties: &[PropertySpec {
        name: "seed",
        kind: ValueKind::Uint,
        required: false,
        summary: "the board's seed; the instance path is mixed in (default 1)",
    }],
    construct: |props| Ok(Box::new(Rng::new(props)?)),
};

impl Device for Rng {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        *self.regs.stream.lock() = Stream::new(derive_seed(self.seed, ctx.path()));
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.regs.stream.lock().rewind();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        self.regs.stream.lock().save(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.regs.stream.lock().load(r)
    }
}

impl Instance for Rng {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Rng::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("seed", ValueKind::Uint))
        .region("")
        .region("regs")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::esp32::testutil::snapshot_round_trip;

    #[test]
    fn reads_draw_a_reproducible_stream_and_a_debug_read_does_not() {
        let a = Rng::with_seed(7);
        let b = Rng::with_seed(7);
        let peek = a.regs.read(0, true);
        let first = a.regs.read(0, false);
        assert_eq!(peek, first);
        assert_ne!(a.regs.read(0, false), first);
        assert_eq!(b.regs.read(0, false), first);
        let restored = Rng::with_seed(99);
        snapshot_round_trip(&a, &restored, CLASS_NAME, STATE_VERSION);
        assert_eq!(restored.regs.read(0, false), a.regs.read(0, false));
    }
}
