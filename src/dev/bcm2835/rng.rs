//! The BCM2835 hardware random number generator, minimally.
//!
//! The block (bus `0x7E104000`) is absent from Broadcom's *BCM2835 ARM
//! Peripherals*; it is known publicly only by how it behaves, so this is the
//! smallest model of that behaviour a driver can use:
//!
//! | Offset | Name | Here |
//! | --- | --- | --- |
//! | `0x00` | `RNG_CTRL` | bit 0 enables generation; the rest is stored |
//! | `0x04` | `RNG_STATUS` | bits 31–24: words available — four while enabled, none while not; bits 19–0: the warm-up count, stored and read back |
//! | `0x08` | `RNG_DATA` | the next word; reading it takes the word |
//! | `0x0c` | `RNG_FF_THRESHOLD` | stored |
//! | `0x10` | `RNG_INT_MASK` | stored; the block raises no interrupt |
//!
//! Generation is ready at once — there is no warm-up period to wait out, and
//! the FIFO never runs dry — because how long the real noise source takes is
//! not a documented fact, and a guest that polls the count stops polling on
//! its first read either way.
//!
//! # Where the numbers come from
//!
//! Not from the host: a run must reproduce bit for bit. The words are
//! [`core::rand::Stream`](crate::core::rand::Stream), seeded with
//! [`derive_seed`] of the board's `seed`
//! property and this instance's path, exactly as `st.rng` does and for the
//! reasons its documentation gives. Each word delivered to the guest is
//! counted on an [`EntropyMeter`].
//!
//! The word is drawn **before** it is read and held until a guest read takes
//! it, so a debugger's read of `RNG_DATA` returns the held word and consumes
//! nothing (`ROADMAP.md` §15, invariant 5).
//!
//! No driver, firmware or emulator source was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::sync::Arc;
use core::fmt;

use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind,
};
use crate::core::entropy::EntropyMeter;
use crate::core::error::{BusError, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::rand::{Stream, derive_seed};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "bcm2835.rng";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How much address space the block answers.
pub const REGISTER_WINDOW_LEN: u64 = 0x1000;

/// `RNG_CTRL`.
pub const CTRL: u64 = 0x00;
/// `RNG_STATUS`.
pub const STATUS: u64 = 0x04;
/// `RNG_DATA`.
pub const DATA: u64 = 0x08;
/// `RNG_FF_THRESHOLD`.
pub const FF_THRESHOLD: u64 = 0x0c;
/// `RNG_INT_MASK`.
pub const INT_MASK: u64 = 0x10;

/// `RNG_CTRL.EN`.
const CTRL_EN: u32 = 1;
/// How many words `RNG_STATUS` reports while enabled.
const AVAILABLE: u32 = 4;
/// `RNG_STATUS`'s warm-up count field.
const WARMUP_MASK: u32 = 0x000f_ffff;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrl: u32,
    warmup: u32,
    threshold: u32,
    int_mask: u32,
    stream: Stream,
    /// The next word, drawn and waiting.
    held: u32,
}

impl State {
    fn reset(mut stream: Stream) -> State {
        stream.rewind();
        let held = stream.next_u32();
        State {
            ctrl: 0,
            warmup: 0,
            threshold: 0,
            int_mask: 0,
            stream,
            held,
        }
    }

    fn enabled(&self) -> bool {
        self.ctrl & CTRL_EN != 0
    }
}

struct Regs {
    state: Mutex<State>,
    meter: Arc<EntropyMeter>,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("Regs")
    }
}

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 {
            return Err(BusError::BadAccess);
        }
        let mut s = self.state.lock();
        let v = match offset & !3 {
            CTRL => s.ctrl,
            STATUS => {
                let avail = if s.enabled() { AVAILABLE } else { 0 };
                (avail << 24) | s.warmup
            }
            DATA => {
                if !s.enabled() {
                    0
                } else if attrs.debug {
                    s.held
                } else {
                    let word = s.held;
                    s.held = s.stream.next_u32();
                    self.meter.deliver(4);
                    word
                }
            }
            FF_THRESHOLD => s.threshold,
            INT_MASK => s.int_mask,
            _ => 0,
        };
        dst.copy_from_slice(&v.to_le_bytes());
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        let v = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        let mut s = self.state.lock();
        match offset & !3 {
            CTRL => s.ctrl = v,
            STATUS => s.warmup = v & WARMUP_MASK,
            FF_THRESHOLD => s.threshold = v,
            INT_MASK => s.int_mask = v,
            _ => {}
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

/// The random number generator.
#[derive(Debug)]
pub struct Rng {
    regs: Arc<Regs>,
    region: RegionRef,
    board_seed: u64,
}

impl Rng {
    /// Validate `props` and build the block. `seed` (default 1) is the
    /// board's seed; the instance path is mixed in at realize.
    ///
    /// # Errors
    ///
    /// [`crate::Error::Property`] for an unknown or ill-typed property.
    pub fn new(props: &Props) -> Result<Rng> {
        let mut r = props.reader();
        let seed: u64 = r.or("seed", 1)?;
        r.finish()?;
        Ok(Rng::with_seed(seed))
    }

    /// A block whose stream starts from `seed` until realize mixes the path
    /// in.
    #[must_use]
    pub fn with_seed(seed: u64) -> Rng {
        let regs = Arc::new(Regs {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(Stream::new(seed))),
            meter: Arc::new(EntropyMeter::new()),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            REGISTER_WINDOW_LEN,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Rng {
            regs,
            region,
            board_seed: seed,
        }
    }

    /// Re-seed from the board seed and this instance's path, as realize does.
    pub fn seed_from_path(&self, path: &str) {
        let mut s = self.regs.state.lock();
        *s = State::reset(Stream::new(derive_seed(self.board_seed, path)));
    }

    /// What the guest has been dealt.
    #[must_use]
    pub fn entropy_meter(&self) -> &Arc<EntropyMeter> {
        &self.regs.meter
    }
}

/// The `bcm2835.rng` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "BCM2835 hardware RNG: a seeded, reproducible stream behind the enable, status and data registers",
    properties: &[PropertySpec {
        name: "seed",
        kind: ValueKind::Uint,
        required: false,
        summary: "the board's seed; each instance mixes in its path (default 1)",
    }],
    construct: |props| Ok(Box::new(Rng::new(props)?)),
};

impl Device for Rng {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        self.seed_from_path(ctx.path());
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.regs.state.lock();
        *s = State::reset(s.stream);
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        self.regs.meter.answer(which)
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.regs.state.lock();
        for v in [s.ctrl, s.warmup, s.threshold, s.int_mask, s.held] {
            w.write_u32(v)?;
        }
        s.stream.save(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = *self.regs.state.lock();
        s.ctrl = r.read_u32()?;
        s.warmup = r.read_u32()? & WARMUP_MASK;
        s.threshold = r.read_u32()?;
        s.int_mask = r.read_u32()?;
        s.held = r.read_u32()?;
        s.stream.load(r)?;
        *self.regs.state.lock() = s;
        Ok(())
    }
}

impl Instance for Rng {}

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// [`crate::Error::Config`] if something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// [`crate::Error::Config`] if the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Rng::new(props)?)))
}

/// What the validator should know about `bcm2835.rng`.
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

    fn w(g: &Rng, off: u64, v: u32) {
        g.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn r(g: &Rng, off: u64, debug: bool) -> u32 {
        let attrs = MemAttrs {
            debug,
            ..MemAttrs::DEFAULT
        };
        let mut b = [0u8; 4];
        g.regs.read(off, &mut b, attrs).unwrap();
        u32::from_le_bytes(b)
    }

    #[test]
    fn disabled_it_deals_nothing_and_enabled_it_reports_words() {
        let g = Rng::with_seed(7);
        assert_eq!(r(&g, STATUS, false) >> 24, 0);
        assert_eq!(r(&g, DATA, false), 0);
        w(&g, STATUS, 0x40000);
        w(&g, CTRL, 1);
        assert_eq!(r(&g, STATUS, false), (AVAILABLE << 24) | 0x40000);
    }

    #[test]
    fn the_words_are_reproducible_and_debug_reads_consume_none() {
        let a = Rng::with_seed(7);
        let b = Rng::with_seed(7);
        a.seed_from_path("rng");
        b.seed_from_path("rng");
        w(&a, CTRL, 1);
        w(&b, CTRL, 1);
        let peek = r(&a, DATA, true);
        assert_eq!(r(&a, DATA, true), peek, "a debug read takes nothing");
        let words_a: alloc::vec::Vec<u32> = (0..4).map(|_| r(&a, DATA, false)).collect();
        let words_b: alloc::vec::Vec<u32> = (0..4).map(|_| r(&b, DATA, false)).collect();
        assert_eq!(words_a[0], peek, "the guest gets the word the debugger saw");
        assert_eq!(words_a, words_b);
        assert_ne!(words_a[0], words_a[1]);
        assert_eq!(a.entropy_meter().delivered(), 16);
        let other = Rng::with_seed(7);
        other.seed_from_path("rng2");
        w(&other, CTRL, 1);
        assert_ne!(r(&other, DATA, false), words_a[0], "the path is mixed in");
    }

    #[test]
    fn a_reset_deals_the_same_words_again() {
        let g = Rng::with_seed(3);
        w(&g, CTRL, 1);
        let first = r(&g, DATA, false);
        let _ = r(&g, DATA, false);
        g.reset(ResetKind::Warm);
        w(&g, CTRL, 1);
        assert_eq!(r(&g, DATA, false), first);
    }

    #[test]
    fn state_round_trips() {
        use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
        let save = |d: &Rng| {
            let mut shape = MachineShape::new();
            shape.add_device("rng", CLASS_NAME).unwrap();
            let mut wr = StateWriter::new(shape);
            {
                let mut ch = wr.chunk("rng", CLASS_NAME, STATE_VERSION).unwrap();
                d.save(&mut ch).unwrap();
            }
            wr.to_vec().unwrap()
        };
        let g = Rng::with_seed(9);
        w(&g, CTRL, 1);
        w(&g, FF_THRESHOLD, 2);
        let _ = r(&g, DATA, false);
        let bytes = save(&g);
        let other = Rng::with_seed(9);
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("rng", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        other.load(&mut chunk.reader()).unwrap();
        assert_eq!(save(&other), bytes);
        assert_eq!(r(&other, DATA, false), r(&g, DATA, false));
    }
}
