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
//! * **Unless the core has no write buffer.** The Cortex-M0+ has none: a
//!   store holds the core until the bus completes its data phase (its one
//!   AHB-Lite master interface, Cortex-M0+ TRM, ARM DDI 0484), so behind a
//!   bridge it waits for its whole transfer, exactly as a read does.
//!   `posted-writes = false` models that; it defaults to `true`, the M3/M4
//!   behaviour above. Firmware on an M0+ relies on it: a store
//!   that drops a SPI chip select after polling the FIFO empty lands a
//!   transfer later than the poll, not at the poll's instant.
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
//! (Cortex-M4 Technical Reference Manual) on the write buffer; ARM **DDI
//! 0484** (Cortex-M0+ Technical Reference Manual) on the bus interface; ST
//! **RM0090** §2.1.11 (the AHB/APB bridges) and §7.2 (the prescalers). No emulator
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

/// Where a transfer the bridge accepts at `now` ends, and what its master
/// waits until: `(busy_until, wait_until)`.
///
/// `busy` is the edge the transfer already in flight ends on. A transfer's
/// `SETUP` is on the first edge after `now`, or once that one has ended; a
/// read, and a write the bridge does not post, holds its master until its
/// own transfer ends, and a posted write only until the one in flight has.
fn transfer(now: u64, busy: u64, cycles: u64, write: bool, posted: bool) -> (u64, u64) {
    let start = now.saturating_add(1).max(busy);
    let end = start.saturating_add(cycles);
    let wait = if write && posted { busy } else { end };
    (end, wait)
}

/// What the bridge and its timing share.
#[derive(Debug)]
struct Shared {
    /// How many `PCLK` cycles one transfer takes.
    cycles: u64,
    /// Whether a write is posted (the master carries on) or waits for its
    /// transfer, as on a core with no write buffer.
    posted_writes: bool,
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
        let (end, until) = transfer(now, busy, self.cycles, write, self.posted_writes);
        self.busy_until.store(end, Ordering::Relaxed);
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
    /// `SETUP` and `ACCESS`, unless the peripherals behind it add wait states;
    /// `posted-writes`, whether a write lets its master carry on (`true`, the
    /// default: a Cortex-M3/M4's write buffer) or holds it for the transfer
    /// (`false`: a core with no write buffer, such as the Cortex-M0+).
    ///
    /// # Errors
    ///
    /// [`Error::Property`](crate::core::error::Error::Property) on a
    /// `cycles` of zero or a property this class does not know.
    pub fn new(props: &Props) -> Result<ApbBridge> {
        let mut r = props.reader();
        let cycles = r.or_range("cycles", DEFAULT_CYCLES, 1..=1024)?;
        let posted = r.or("posted-writes", true)?;
        r.finish()?;
        let mut bridge = ApbBridge::with_cycles(cycles);
        if !posted {
            bridge = bridge.with_waiting_writes();
        }
        Ok(bridge)
    }

    /// A bridge whose transfers take `cycles` cycles of its clock, with its
    /// writes posted.
    #[must_use]
    pub fn with_cycles(cycles: u64) -> ApbBridge {
        ApbBridge::build(cycles, true)
    }

    /// This bridge, with each write holding its master until the write's
    /// transfer ends (`posted-writes = false`).
    #[must_use]
    pub fn with_waiting_writes(self) -> ApbBridge {
        ApbBridge::build(self.shared.cycles, false)
    }

    fn build(cycles: u64, posted_writes: bool) -> ApbBridge {
        ApbBridge {
            shared: Arc::new(Shared {
                cycles,
                posted_writes,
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
    properties: &[
        PropertySpec {
            name: "cycles",
            kind: ValueKind::Uint,
            required: false,
            summary: "cycles of the bridge's clock one transfer takes (default 2: SETUP and \
                      ACCESS)",
        },
        PropertySpec {
            name: "posted-writes",
            kind: ValueKind::Bool,
            required: false,
            summary: "whether a write lets its master carry on (default true, a Cortex-M3/M4 \
                      write buffer) or waits for its transfer (false, a Cortex-M0+)",
        },
    ],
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
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("cycles", ValueKind::Uint))
        .prop(PropSchema::new("posted-writes", ValueKind::Bool))
}

#[cfg(test)]
mod tests;
