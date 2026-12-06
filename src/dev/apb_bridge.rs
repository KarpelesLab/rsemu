//! An AHB-to-APB bridge: what a processor's access to an APB peripheral
//! costs.
//!
//! One class, `amba.apb-bridge`. Its clock domain is the APB clock (`PCLK`),
//! and a `map` statement puts a peripheral behind it with `{ bridge = "…" }`
//! (`core::space`'s `bridge` module); every access to that peripheral is then
//! charged to its master for crossing.
//!
//! # What an access costs
//!
//! An APB transfer is two phases of the APB clock at the least: `SETUP`, one
//! cycle with `PSEL` asserted, then `ACCESS`, one more with `PENABLE`, and
//! the transfer completes at the end of `ACCESS` (ARM IHI 0024, *AMBA APB
//! Protocol Specification*, §3.1 "Write transfers" and §3.3 "Read
//! transfers"; a peripheral that drives `PREADY` low adds cycles to
//! `ACCESS`, which `cycles` covers). A bridge begins `SETUP` on an edge of
//! `PCLK`, so a transfer starts on the first edge after the access reaches
//! it and ends `cycles` edges later. On an STM32F4 the APB clocks are the
//! AHB clock divided by the `PPRE1`/`PPRE2` prescalers (ST RM0090 §2.1.11,
//! §7.2), so behind `PCLK1 = HCLK / 4` a load holds the core for nine to
//! twelve of its own cycles where a load from SRAM holds it for one. Firmware
//! that bounds a hardware wait by counting polls is tuned to that.
//!
//! * **A read** holds its master until its transfer ends: the data comes
//!   back on the last edge of `ACCESS`.
//! * **A write is posted.** The Cortex-M3/M4 put a store whose data phase the
//!   bus waits in a one-entry write buffer and carry on (Cortex-M4 TRM, ARM
//!   DDI 0439, "Write buffer"; `ACTLR.DISDEFWBUF` is the bit that turns it
//!   off for the default memory map). So a write costs its master nothing
//!   unless a transfer is still in flight, in which case it waits for that
//!   one, as a store into a full buffer does. Either way the bridge is busy
//!   until the write's own transfer ends.
//! * **Anything after** a transfer still in flight waits for it: a read
//!   that follows a posted write begins its own transfer only once the
//!   write's has finished.
//!
//! Charged through the scheduler's per-access stall
//! ([`LazyHandle::stall_requester`]), after the peripheral has answered, so
//! the cycles land where every other cycle a processor spends does, and the
//! interpreter and the translated engines — which make their device accesses
//! through the same code — agree on them. A master the scheduler cannot
//! charge (an anonymous one, or one outside a `run` call) crosses for
//! nothing, which is what it did before this class existed.
//!
//! # What is not modelled
//!
//! * The buffered write is the bridge's to hold, not the core's: a load
//!   from SRAM straight after a posted APB write does not wait for it here.
//! * The peripheral sees the access at the instant it reaches the bridge,
//!   not at the end of `SETUP`. A register read returns its value at the
//!   access rather than one or two `PCLK` cycles on.
//! * The bus matrix: two masters' transfers through one bridge are not
//!   arbitrated against each other. A board puts only the processor's own
//!   space behind a bridge.
//!
//! # Sources
//!
//! ARM **IHI 0024** (AMBA APB Protocol Specification) §3; ARM **DDI 0439**
//! (Cortex-M4 Technical Reference Manual) on the write buffer; ST **RM0090**
//! §2.1.11 (the AHB/APB bridges) and §7.2 (the prescalers). No emulator
//! source of any licence was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::sync::Arc;

use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind,
};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{AccessKind, LazyHandle};
use crate::core::space::{BridgePort, BridgeTiming, MemAttrs};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "amba.apb-bridge";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// `SETUP` and `ACCESS`: the shortest APB transfer.
const DEFAULT_CYCLES: u64 = 2;

/// What the bridge and its timing share.
#[derive(Debug)]
struct Shared {
    /// How many `PCLK` cycles one transfer takes.
    cycles: u64,
    /// The tick, in `PCLK`, the bridge has been brought to.
    tick: AtomicU64,
    /// The edge the transfer in flight ends on; at or below `tick` when
    /// there is none.
    busy_until: AtomicU64,
    /// The catch-up handle, once the machine has attached it.
    lazy: Mutex<Option<LazyHandle>>,
}

impl Shared {
    /// Bring the bridge to where the master of `attrs` stands, and say
    /// where that is.
    fn now(&self, handle: &LazyHandle, attrs: MemAttrs) -> u64 {
        // A refusal means this bridge's catch-up is already running further
        // up the stack; where it stands is the only answer there is.
        let _ = handle.sync(AccessKind::Guest);
        // On a crystal another runnable drives, catch-up has no live view of
        // the master and stops where the round began; where the master
        // stands is then asked for (`LazyHandle::writer_tick`), as `st.i2c`
        // and `st.usart` ask for it.
        if let Some(at) = handle.writer_tick(attrs.requester.0) {
            self.tick.fetch_max(at, Ordering::Relaxed);
        }
        self.tick.load(Ordering::Relaxed)
    }
}

impl BridgeTiming for Shared {
    fn charge(&self, attrs: MemAttrs, write: bool) {
        let handle = self.lazy.lock().clone();
        let Some(handle) = handle else {
            return;
        };
        let now = self.now(&handle, attrs);
        let busy = self.busy_until.load(Ordering::Relaxed);
        // `SETUP` on the first edge after the access arrives, or once the
        // transfer in flight has ended.
        let start = now.saturating_add(1).max(busy);
        let end = start.saturating_add(self.cycles);
        self.busy_until.store(end, Ordering::Relaxed);
        let until = if write {
            // Posted: the master waits only for a transfer already in
            // flight, as a store into a full write buffer does.
            busy
        } else {
            end
        };
        if until > now {
            let _ = handle.stall_requester(attrs.requester.0, until);
        }
    }
}

/// An AHB-to-APB bridge.
#[derive(Debug)]
pub struct ApbBridge {
    shared: Arc<Shared>,
}

impl ApbBridge {
    /// Validate `props` and build the bridge.
    ///
    /// Properties: `cycles`, how many `PCLK` cycles one transfer takes — two,
    /// `SETUP` and `ACCESS`, unless the peripherals behind it add wait states.
    ///
    /// # Errors
    ///
    /// [`Error::Property`](crate::core::error::Error::Property) on a
    /// `cycles` of zero or a property this class does not know.
    pub fn new(props: &Props) -> Result<ApbBridge> {
        let mut r = props.reader();
        let cycles = r.or_range("cycles", DEFAULT_CYCLES, 1..=1024)?;
        r.finish()?;
        Ok(ApbBridge::with_cycles(cycles))
    }

    /// A bridge whose transfers take `cycles` cycles of its clock.
    #[must_use]
    pub fn with_cycles(cycles: u64) -> ApbBridge {
        ApbBridge {
            shared: Arc::new(Shared {
                cycles,
                tick: AtomicU64::new(0),
                busy_until: AtomicU64::new(0),
                lazy: Mutex::with_rank(LockRank::LEAF, None),
            }),
        }
    }
}

/// The `amba.apb-bridge` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "an AHB-to-APB bridge: a mapping behind it costs its master the APB transfer \
              (`map … { bridge = \"name\" }`)",
    properties: &[PropertySpec {
        name: "cycles",
        kind: ValueKind::Uint,
        required: false,
        summary: "cycles of the bridge's clock one transfer takes (default 2: SETUP and ACCESS)",
    }],
    construct: |props| Ok(Box::new(ApbBridge::new(props)?)),
};

impl Device for ApbBridge {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: a bridge is reached through the mappings put
        // behind it, which the machine layer builds.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // Whatever was in flight is gone with the bus it was on.
        let tick = self.shared.tick.load(Ordering::Relaxed);
        self.shared.busy_until.store(tick, Ordering::Relaxed);
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        (which == ExportId::BUS_BRIDGE).then(|| {
            let port = BridgePort(Arc::clone(&self.shared) as Arc<dyn BridgeTiming>);
            Export::Opaque(Arc::new(port))
        })
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.shared.tick.fetch_max(tick, Ordering::Relaxed);
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        // So that an access is placed where its master stands, and its
        // stall converted back to the master's cycles, on a crystal another
        // runnable also drives.
        handle.read_at_readers();
        *self.shared.lazy.lock() = Some(handle);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        w.write_u64(self.shared.tick.load(Ordering::Relaxed))?;
        w.write_u64(self.shared.busy_until.load(Ordering::Relaxed))
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let tick = r.read_u64()?;
        let busy = r.read_u64()?;
        self.shared.tick.store(tick, Ordering::Relaxed);
        self.shared.busy_until.store(busy, Ordering::Relaxed);
        Ok(())
    }
}

impl Instance for ApbBridge {}

/// Add this class to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind this class into the machine graph.
///
/// # Errors
///
/// If the name is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(ApbBridge::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PropSchema};
    ClassSchema::new(CLASS_NAME).prop(PropSchema::new("cycles", ValueKind::Uint))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::props::Value;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    #[test]
    fn cycles_defaults_to_setup_and_access_and_refuses_zero() {
        let b = ApbBridge::new(&Props::new()).expect("no properties");
        assert_eq!(b.shared.cycles, 2);
        assert!(ApbBridge::new(&Props::new().with("cycles", Value::Uint(0))).is_err());
        assert!(ApbBridge::new(&Props::new().with("cycles", Value::Uint(3))).is_ok());
    }

    #[test]
    fn it_publishes_a_bridge_and_nothing_else() {
        let b = ApbBridge::with_cycles(2);
        let export = b.export(ExportId::BUS_BRIDGE).expect("a bridge");
        let handle = export.opaque().expect("opaque");
        assert!(Arc::clone(handle).downcast::<BridgePort>().is_ok());
        assert!(b.export(ExportId::CLOCK_TREE).is_none());
    }

    fn snapshot(d: &ApbBridge) -> alloc::vec::Vec<u8> {
        let mut shape = MachineShape::new();
        shape.add_device("apb1", CLASS.name).expect("a fresh shape");
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w
                .chunk("apb1", CLASS.name, CLASS.version)
                .expect("one chunk");
            d.save(&mut chunk).expect("it saves");
        }
        w.to_vec().expect("a snapshot")
    }

    #[test]
    fn a_snapshot_round_trips_to_an_identical_chunk() {
        let b = ApbBridge::with_cycles(2);
        b.advance_to(1234);
        b.shared.busy_until.store(1237, Ordering::Relaxed);
        let first = snapshot(&b);
        let other = ApbBridge::with_cycles(2);
        let reader = StateReader::new(&first).expect("a snapshot");
        let chunk = reader
            .load("apb1", CLASS.name, CLASS.version, &Migrations::new())
            .expect("the chunk is there");
        other.load(&mut chunk.reader()).expect("it loads");
        assert_eq!(snapshot(&other), first, "identical bytes");
        assert_eq!(other.current_tick(), 1234);
    }
}
