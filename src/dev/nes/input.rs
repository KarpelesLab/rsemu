//! The two controller ports at `$4016` and `$4017`.
//!
//! Sources: the NESdev wiki, [Standard
//! controller](https://www.nesdev.org/wiki/Standard_controller), [Controller
//! port registers](https://www.nesdev.org/wiki/Controller_port_registers) and
//! [Input devices](https://www.nesdev.org/wiki/Input_devices).
//!
//! # What the hardware is
//!
//! Almost nothing. Each port carries a clock line, a latch line and a data
//! line. Inside a standard controller a 4021 shift register samples all eight
//! buttons in parallel while the latch line is high and shifts one bit out on
//! every subsequent clock. The console drives both latch lines from bit 0 of
//! `$4016` and clocks a port's register by *reading* that port.
//!
//! ```text
//!   $4016 write   bit 0 -> OUT0, the latch (strobe) line of both ports
//!   $4016 read    bit 0 <- controller 1 serial data; bits 7-5 open bus
//!   $4017 read    bit 0 <- controller 2 serial data; bits 7-5 open bus
//! ```
//!
//! Three consequences follow, and software depends on all three:
//!
//! * **While the strobe is high the register reloads continuously**, so every
//!   read of `$4016` returns the A button and nothing advances.
//! * **The bit order is the register's output order**: A, B, Select, Start, Up,
//!   Down, Left, Right — which is why [`buttons`] numbers A as bit 7.
//! * **After the eighth read an official NES pad returns 1 forever** (until the
//!   next strobe), because the 4021's serial input is tied high. A Famicom's
//!   hardwired pads return 0 instead. The NES behaviour is the one modelled;
//!   `AccuracyCoin` and most late software rely on it to count the pads.
//!
//! # `$4017` is shared with the APU
//!
//! On the real chip `$4017` is the controller-2 port on a **read** and the APU
//! frame counter on a **write**. `core::space` routes a whole mapping to one
//! device, so a machine description can give `$4017` to the APU or to this
//! device but not to both, and the shipped NES machines give it to the APU —
//! losing the frame counter is much worse than losing player two. [`PORT2`] is
//! published regardless, so a machine that wants controller 2 more than it
//! wants the frame IRQ can map it. Splitting the address properly wants a
//! read/write-split mapping in `core::space`, which is a framework change and
//! not this device's to make.
//!
//! # Where the buttons come from
//!
//! Through [`pads`], the build's named pad ports — the same shape as
//! [`crate::host::chardev::ports`], and for the same reason: a *name* is the
//! only thing that can travel from a machine description into a device
//! constructor. The host (or a test) opens the port by name and stores a byte;
//! the device reads it when the guest strobes. Input crossing into the machine
//! by exactly one narrow, named seam is what makes it recordable
//! (`CLAUDE.md`, determinism).
//!
//! The table is the *build's* — [`core::hosts`](crate::core::hosts) — not the
//! process's, so two consoles in one process each have their own `player1`.

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{AccessKind, LazyHandle};
use crate::core::space::{
    AccessConstraints, MemAttrs, MemOps, MemResult, Region as MmioRegion, RegionRef,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU8, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::machine::realize::Instance;

/// The class name a machine description would use.
const CLASS_NAME: &str = "nes.ports";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The name of the region that decodes `$4016`.
pub const PORT1: &str = "port1";

/// The name of the region that decodes `$4017` — see the [module docs](self)
/// for why the shipped machines do not map it.
pub const PORT2: &str = "port2";

/// The pad port a machine gets when its description names none.
pub const DEFAULT_PAD_PORT: &str = "nes-pads";

/// Which bits of a `$4016`/`$4017` read the port does *not* drive.
///
/// Bits 7-5 are not connected to the controller at all: they float, and what
/// floats is whatever the master last left on the data bus — for an ordinary
/// `LDA $4016` that is `$40`, the high byte of the address it just put out
/// (NESdev, "Open bus behavior"). Bits 4-0 belong to the port, and on an
/// NES-001 only D0, D3 and D4 have anything on them.
const OPEN_BUS_BITS: u8 = 0xe0;

/// Controller button bits, in the shift register's output order.
///
/// Bit 7 is what the *first* read after a strobe returns. That is the order the
/// hardware shifts in and the order every NES read routine assembles, so it is
/// the order the host seam speaks.
pub mod buttons {
    /// The A button — the first bit out.
    pub const A: u8 = 0x80;
    /// The B button.
    pub const B: u8 = 0x40;
    /// Select.
    pub const SELECT: u8 = 0x20;
    /// Start.
    pub const START: u8 = 0x10;
    /// D-pad up.
    pub const UP: u8 = 0x08;
    /// D-pad down.
    pub const DOWN: u8 = 0x04;
    /// D-pad left.
    pub const LEFT: u8 = 0x02;
    /// D-pad right — the last bit out.
    pub const RIGHT: u8 = 0x01;
    /// Nothing held.
    pub const NONE: u8 = 0x00;
}

// ---------------------------------------------------------------------------
// the host seam
// ---------------------------------------------------------------------------

/// What the host holds: the current button state of one console's two pads.
///
/// Level, not events. The console samples this whenever the guest strobes, so a
/// button is "held" for as long as the host leaves the bit set — which is also
/// what makes the seam replayable: the state at each sample is the whole of the
/// input.
#[derive(Debug, Default)]
pub struct Pad {
    /// Controller 1 and controller 2, in [`buttons`] order.
    ///
    /// Atomics rather than a lock: the host thread writes and the emulation
    /// thread reads, on the guest's hot path, and there is nothing to keep
    /// consistent between the two bytes.
    held: [AtomicU8; 2],
}

impl Pad {
    /// A pad port with nothing held.
    #[must_use]
    pub fn new() -> Pad {
        Pad::default()
    }

    /// Set what controller `port` (0 or 1) is holding.
    ///
    /// Out-of-range ports are ignored: a host that asks for controller 5 has a
    /// bug, but dropping the press is better than panicking inside a frame.
    pub fn set(&self, port: usize, held: u8) {
        if let Some(cell) = self.held.get(port) {
            cell.store(held, Ordering::Relaxed);
        }
    }

    /// What controller `port` is holding. Nothing, for a port that does not
    /// exist.
    #[must_use]
    pub fn get(&self, port: usize) -> u8 {
        self.held
            .get(port)
            .map_or(buttons::NONE, |c| c.load(Ordering::Relaxed))
    }
}

/// The build's named pad ports.
///
/// See the [module docs](self) for why a name is the only thing that can travel
/// from a machine description into a device constructor, and
/// [`core::hosts`](crate::core::hosts) for the table this is a view onto.
pub mod pads {
    use super::Pad;
    use alloc::string::String;
    use alloc::sync::Arc;
    use alloc::vec::Vec;

    use crate::core::error::Result;
    use crate::core::hosts::{HostKind, HostObjects};
    use crate::core::props::Props;
    use crate::core::record::{Channel, FnSink, InputSink};

    /// The kind a pad port is filed under in a build's
    /// [`HostObjects`].
    pub const KIND: HostKind = HostKind::door("pad", make_sink);

    /// The a pad port `name` refers to in `hosts`, creating it on first mention.
    ///
    /// The **host** side of the rendezvous: called before the host starts
    /// pressing buttons, or after the build to pick up what a device opened.
    ///
    /// # Errors
    ///
    /// [`crate::Error::Config`] if another kind of host object is already open
    /// under that name, which is a collision between two host modules rather
    /// than anything a machine file can cause.
    pub fn open(hosts: &HostObjects, name: &str) -> Result<Arc<Pad>> {
        hosts.open(KIND, name, Pad::new)
    }

    /// The a pad port `name` refers to in the build these properties are being read
    /// for, creating it on first mention.
    ///
    /// The **device** side, called from `new(props)` — acquiring a host object
    /// is allocation, and [`core::hosts`](crate::core::hosts) argues why. A
    /// `Props` that belongs to no build gets a private one, so a device a unit
    /// test constructed directly still works and simply meets nobody.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn attach(props: &Props, name: &str) -> Result<Arc<Pad>> {
        props.host(KIND, name, Pad::new)
    }

    /// The a pad port called `name`, if it has been opened.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn get(hosts: &HostObjects, name: &str) -> Result<Option<Arc<Pad>>> {
        hosts.get(KIND, name)
    }

    /// Forget `name`, reporting whether there was one.
    ///
    /// Anything still holding the `Arc` keeps working; this only removes the
    /// table's own reference, so a later [`open`] of the same name is a fresh
    /// one.
    pub fn close(hosts: &HostObjects, name: &str) -> bool {
        hosts.close(KIND, name)
    }

    /// Every open name, in order.
    #[must_use]
    pub fn names(hosts: &HostObjects) -> Vec<String> {
        hosts.names(KIND)
    }

    /// How many bytes one recorded press is: controller 1, then controller 2.
    ///
    /// One byte per controller, which is `dev::sms::io::pads`'s shape without
    /// its third byte — a Master System has two buttons on the console itself
    /// and an NES-001 has none that reach the port. Both ports in one record
    /// for the same reason either way: a console samples them off one strobe,
    /// so what a recording holds is the state of both at that instant.
    pub const RECORD_BYTES: usize = 2;

    /// The record/replay channel the pads called `name` are pressed through.
    ///
    /// `pad:nes-pads`, which is the same `(kind, name)` pair the host-object
    /// table files the port under — so a board whose controllers have no
    /// channel is named by this string when
    /// [`HostObjects::seal`](crate::core::hosts::HostObjects::seal) refuses it.
    #[must_use]
    pub fn channel(name: &str) -> Channel {
        Channel::new(KIND, name)
    }

    /// The [`InputSink`] that applies a recorded payload to `pad`.
    ///
    /// [`RECORD_BYTES`] bytes: the held mask of controller 1 and then of
    /// controller 2, in [`buttons`](super::buttons) order. Level rather than
    /// edge, because that is what a 4021's parallel inputs are; a *press* is
    /// two payloads, one with the bit set and one without.
    ///
    /// A longer payload is that state changing more than once and each group is
    /// applied in turn; a short trailing group applies the bytes it has, so a
    /// host that only ever touches controller 1 may post one byte.
    ///
    /// No rewind hook: a held mask is a level, and the level is part of the
    /// machine snapshot a rewind restores.
    ///
    /// This pair did not exist, which is the failure `core::record` calls the
    /// invisible one: `open()` shipped without it, nothing failed, and a
    /// recorded NES session simply had no buttons in it.
    #[must_use]
    pub fn sink(pad: &Arc<Pad>) -> Arc<dyn InputSink> {
        let pad = Arc::clone(pad);
        Arc::new(FnSink::new("pad", move |payload: &[u8]| {
            for group in payload.chunks(RECORD_BYTES) {
                for (port, held) in group.iter().enumerate() {
                    pad.set(port, *held);
                }
            }
        }))
    }

    /// [`sink`], reached through the erased handle the host-object table holds.
    ///
    /// What [`KIND`] carries so that
    /// [`HostObjects::seal`](crate::core::hosts::HostObjects::seal) can wire
    /// this pad port to a recorder without the caller having to name it. `None`
    /// means something that is not a [`Pad`] is filed under `pad` — two
    /// modules claiming one kind name, which the seal reports rather than
    /// guesses at.
    fn make_sink(object: &Arc<dyn core::any::Any + Send + Sync>) -> Option<Arc<dyn InputSink>> {
        Some(sink(&Arc::clone(object).downcast::<Pad>().ok()?))
    }

    /// The first pad port this build opened, whatever its name: what a
    /// frontend drives when it has one set of buttons to give.
    #[must_use]
    pub fn find(hosts: &HostObjects) -> Option<Arc<Pad>> {
        names(hosts)
            .iter()
            .find_map(|n| get(hosts, n).ok().flatten())
    }

    /// [`find`] as the seam sees it.
    #[must_use]
    pub fn port(hosts: &HostObjects) -> Option<Arc<dyn crate::host::input::PadPort>> {
        find(hosts).map(|pad| pad as Arc<dyn crate::host::input::PadPort>)
    }

    /// This family's [`PadHook`](crate::host::input::PadHook): how a frontend
    /// finds its pads without naming the family.
    pub const HOOK: crate::host::input::PadHook = crate::host::input::PadHook::new("nes", port);
}

/// The host's button mask is this console's own order, so the low byte passes
/// straight through; the SNES's four extra buttons are not on this pad.
/// (`host::input`'s tests assert the two orders agree bit for bit.)
impl crate::host::input::PadPort for Pad {
    fn set(&self, port: usize, mask: u16) {
        #[allow(clippy::cast_possible_truncation)]
        Pad::set(self, port, mask as u8);
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// The latch and the two shift registers — everything `$4016` writes touch.
///
/// `Default` is power-on: the strobe line low and the registers holding
/// whatever the last latch left. Zero is the reproducible choice, and
/// determinism is the non-negotiable one (`ROADMAP.md` §0).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Regs {
    /// OUT0. While set, both registers reload from the pads continuously.
    strobe: bool,
    /// The two shift registers, MSB first: bit 7 is the next bit out.
    ///
    /// Shifting in a 1 at the bottom is what gives an official NES pad its
    /// "1 forever after the eighth read" behaviour, for free and for the same
    /// reason the hardware has it — the 4021's serial input is tied high.
    shift: [u8; 2],
    /// The CPU cycle the latch line last went high on.
    ///
    /// The 4021 is transparent while the line is high, but the console only
    /// *drives* it on **put** cycles — the second half of an APU cycle — so a
    /// pulse that is high across nothing but a get cycle never reaches the
    /// pads at all. Holding the cycle here is what lets the falling edge ask
    /// whether any put happened in between.
    raised_at: u64,
}

/// What the device and its two memory ports both hold.
struct Shared {
    /// Where the buttons come from.
    pad: Arc<Pad>,
    /// The port's own registers. `DEVICE`-ranked and never held across an
    /// outward call — there are none to make.
    regs: Mutex<Regs>,
    /// Which CPU cycles are puts: cycle `c` is a get iff `c - 1 + phase` is
    /// even. Must agree with the APU's `put-phase` and the DMA unit's.
    phase: u64,
    /// The CPU cycle this device has been caught up to.
    ///
    /// The ports have no state that advances on its own; what they need the
    /// clock for is the *phase* of the cycle an access lands on, which is not
    /// something a memory operation is told.
    cycle: AtomicU64,
    /// The catch-up handle, so an access can ask what cycle it is on.
    lazy: Mutex<Option<LazyHandle>>,
}

/// Whether CPU cycle `cycle` is a get cycle.
#[inline]
const fn is_get(cycle: u64, phase: u64) -> bool {
    (cycle.wrapping_sub(1).wrapping_add(phase)) & 1 == 0
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared")
            .field("regs", &self.regs)
            .field("cycle", &self.cycle.load(Ordering::Relaxed))
            .finish()
    }
}

impl Shared {
    /// Reload both registers from the pads, as a high latch line does.
    fn latch(&self, regs: &mut Regs) {
        regs.shift = [self.pad.get(0), self.pad.get(1)];
    }

    /// One read of a port, as a byte on the CPU data bus.
    ///
    /// `advance` is false for a debug read: a monitor looking at `$4016` must
    /// not clock the controller (`ROADMAP.md` §15, invariant 5).
    fn read_port(&self, port: usize, bus: u8, advance: bool) -> u8 {
        let mut regs = self.regs.lock();
        if regs.strobe && !advance {
            // A monitor looking at a transparent register sees through it to
            // the pad, the same bit a guest read would return — but the reload
            // is the guest's to do. Storing it here would make a debug read
            // change the snapshot, and change what the guest later shifts out
            // if it drops the strobe where the falling edge does not latch.
            return (bus & OPEN_BUS_BITS) | (self.pad.get(port) >> 7);
        }
        if regs.strobe {
            // Latched continuously while the line is high, so every read is the
            // A button and nothing shifts.
            self.latch(&mut regs);
        }
        let bit = regs.shift[port] >> 7;
        if advance && !regs.strobe {
            regs.shift[port] = (regs.shift[port] << 1) | 1;
        }
        (bus & OPEN_BUS_BITS) | bit
    }

    /// A write of `value` to `$4016`, on CPU cycle `cycle`.
    ///
    /// The 4021 is *transparent* while the latch line is high, not
    /// edge-triggered: it tracks the buttons the whole time and freezes them on
    /// the falling edge. So the pads are sampled both while the line is high
    /// and on the write that takes it low — otherwise a game that strobes,
    /// waits and then releases would read the buttons as they were at the
    /// rising edge.
    ///
    /// **But the console only drives OUT0 on put cycles.** A pulse raised on a
    /// get and dropped on the next put reaches the pads; one raised on a put
    /// and dropped on the next get never does, and the registers keep whatever
    /// they had. `DEC $4016` is a six-cycle instruction whose two writes land
    /// on consecutive cycles, which is exactly how AccuracyCoin's "Controller
    /// Strobing" tests 3 and 4 tell the two apart.
    fn write_strobe(&self, value: u8, cycle: u64) {
        let mut regs = self.regs.lock();
        let was = regs.strobe;
        regs.strobe = value & 1 != 0;
        if regs.strobe {
            if !was {
                regs.raised_at = cycle;
            }
            // Nothing is sampled *by the write*: the line has only just gone
            // high, and the pads see it on the next put. A program that holds
            // the strobe and reads gets its latch from `read_port`, which is
            // where "transparent while high" is modelled; one that holds it and
            // then drops it gets it from the falling edge below.
            return;
        }
        if was {
            // The falling edge. The line was high across cycles
            // `raised_at + 1 ..= cycle`; the pads saw it only if one of those
            // was a put.
            let raised = regs.raised_at;
            let saw_put = cycle > raised + 1 || !is_get(cycle, self.phase);
            if saw_put {
                self.latch(&mut regs);
            }
        }
    }

    /// Catch up to the cycle this access is on, and report it.
    fn sync(&self, attrs: MemAttrs) -> u64 {
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            let kind = if attrs.debug {
                AccessKind::Debug
            } else {
                AccessKind::Guest
            };
            if let Ok(tick) = handle.sync(kind) {
                self.cycle.store(tick, Ordering::Relaxed);
            }
        }
        self.cycle.load(Ordering::Relaxed)
    }
}

/// The NES's two controller ports.
///
/// Cloneable handles onto one piece of hardware: [`Device::region`] hands out
/// the two one-byte apertures while the machine keeps the device.
#[derive(Debug)]
pub struct NesPorts {
    shared: Arc<Shared>,
    /// `$4016`, built once at construction so two `map` statements naming it
    /// get one region.
    port1: RegionRef,
    /// `$4017`.
    port2: RegionRef,
    /// The pad port's name, for diagnostics.
    port_name: String,
}

impl NesPorts {
    /// Validate properties and allocate. Performs no outward action.
    ///
    /// Properties: `pads`, the name of the host pad port to read
    /// ([`DEFAULT_PAD_PORT`] if absent).
    ///
    /// # Errors
    ///
    /// [`crate::Error::Property`] for an unknown or ill-typed property.
    pub fn new(props: &Props) -> Result<NesPorts> {
        let mut r = props.reader();
        let name: String = r.or("pads", String::from(DEFAULT_PAD_PORT))?;
        let phase = r.or_range::<u64>("put-phase", 0, 0..=1)?;
        r.finish()?;
        Ok(NesPorts::with_pad_phase(
            pads::attach(props, &name)?,
            name,
            phase,
        ))
    }

    /// Build one against a pad port held directly, for a caller assembling a
    /// NES without the DSL.
    #[must_use]
    pub fn with_pad(pad: Arc<Pad>, port_name: String) -> NesPorts {
        NesPorts::with_pad_phase(pad, port_name, 0)
    }

    /// The same, with the console's get/put phase.
    #[must_use]
    pub fn with_pad_phase(pad: Arc<Pad>, port_name: String, phase: u64) -> NesPorts {
        let shared = Arc::new(Shared {
            pad,
            regs: Mutex::with_rank(LockRank::DEVICE, Regs::default()),
            phase: phase & 1,
            cycle: AtomicU64::new(0),
            lazy: Mutex::new(None),
        });
        let port = |index: usize, name: &'static str| {
            Arc::new(MmioRegion::io(
                name,
                1,
                Arc::new(PortWindow {
                    shared: Arc::clone(&shared),
                    index,
                }) as Arc<dyn MemOps>,
            )) as RegionRef
        };
        NesPorts {
            port1: port(0, "nes.ports.4016"),
            port2: port(1, "nes.ports.4017"),
            shared,
            port_name,
        }
    }

    /// The pad port this device reads its buttons from.
    #[must_use]
    pub fn pad(&self) -> &Arc<Pad> {
        &self.shared.pad
    }

    /// The name that pad port is registered under.
    #[must_use]
    pub fn pad_name(&self) -> &str {
        &self.port_name
    }
}

/// One of the two one-byte windows onto a [`NesPorts`].
#[derive(Debug)]
struct PortWindow {
    shared: Arc<Shared>,
    /// 0 for `$4016`, 1 for `$4017`.
    index: usize,
}

impl MemOps for PortWindow {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let ([byte], 0) = (dst, offset) else {
            return Err(BusError::BadAccess);
        };
        *byte = self.shared.read_port(self.index, attrs.bus, !attrs.debug);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let ([value], 0) = (src, offset) else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // A debug write would latch the pads for real; the monitor has to
            // go through the device's own API to say it meant it.
            return Ok(());
        }
        // Only `$4016` carries OUT0. A write to `$4017` is the APU frame
        // counter's, and the port hardware ignores it — see the module docs.
        if self.index == 0 {
            let cycle = self.shared.sync(attrs);
            self.shared.write_strobe(*value, cycle);
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U8, Endian::Little)
    }
}

impl Device for NesPorts {
    fn class(&self) -> &'static DeviceClass {
        &PORTS_CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward. The ports drive no line and are placed by `map`
        // statements like every other aperture.
        Ok(())
    }

    /// Yes — not because anything here advances on its own, but because the
    /// **phase** of the CPU cycle an access lands on decides whether a `$4016`
    /// write reaches the pads, and a memory operation is not told what cycle it
    /// is on. Registering as lazily-advanced is how a device asks.
    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.cycle.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.shared.cycle.store(tick, Ordering::Relaxed);
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        *self.shared.lazy.lock() = Some(handle);
    }

    fn reset(&self, _kind: ResetKind) {
        // Both kinds: /RES clears the output latch, and the shift registers
        // hold nothing a reset would preserve. What the *host* is holding is
        // not the machine's state and is deliberately untouched — releasing
        // the player's thumb on reset would be a strange thing to model.
        *self.shared.regs.lock() = Regs::default();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let regs = *self.shared.regs.lock();
        w.write_bool(regs.strobe)?;
        w.write_u8(regs.shift[0])?;
        w.write_u8(regs.shift[1])?;
        // Appended: the cycle the latch line went high on, which decides
        // whether a one-cycle pulse ever reached the pads.
        w.write_u64(regs.raised_at)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let strobe = r.read_bool()?;
        let first = r.read_u8()?;
        let second = r.read_u8()?;
        let raised_at = r.read_u64().unwrap_or(0);
        *self.shared.regs.lock() = Regs {
            strobe,
            shift: [first, second],
            raised_at,
        };
        Ok(())
    }

    /// One of the two ports, by name.
    ///
    /// The empty name gets nothing: a device with two identical one-byte
    /// apertures has no "the" region, and quietly handing back `$4016` would
    /// leave a machine that looked complete with player two unmapped.
    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            PORT1 => Some(Arc::clone(&self.port1)),
            PORT2 => Some(Arc::clone(&self.port2)),
            _ => None,
        }
    }
}

/// The machine layer's half: the ports take no clock, no space and no pin, so
/// binding them is nothing at all.
///
/// The `impl` still has to exist — a class with no [`Instance`] publishes no
/// regions to the machine graph, and `map cpubus 0x4016 = ports.port1` would be
/// told the class publishes none.
impl Instance for NesPorts {}

/// The properties [`PORTS_CLASS`] accepts.
static PORTS_PROPERTIES: &[PropertySpec] = &[
    PropertySpec {
        name: "pads",
        kind: ValueKind::Str,
        required: false,
        summary: "the host pad port to read buttons from, by name (default \"nes-pads\")",
    },
    PropertySpec {
        name: "put-phase",
        kind: ValueKind::Uint,
        required: false,
        summary: "which CPU cycles are puts (0 or 1); must match the APU's",
    },
];

/// The device class, as `nes.ports` in a machine description.
pub static PORTS_CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "NES controller ports ($4016/$4017): the OUT0 latch and two 8-bit shift registers",
    properties: PORTS_PROPERTIES,
    construct: |props| Ok(Box::new(NesPorts::new(props)?) as Box<dyn Device>),
};

/// Add [`PORTS_CLASS`] to a registry.
///
/// # Errors
///
/// [`crate::Error::Config`] if the class name is already taken.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&PORTS_CLASS)
}

/// Bind [`PORTS_CLASS`] into the machine graph.
///
/// # Errors
///
/// [`crate::Error::Config`] if the class name is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(NesPorts::new(props)?)))
}

/// What the validator should know about `nes.ports`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("pads", ValueKind::Str))
        .prop(PropSchema::new("put-phase", ValueKind::Uint).range(0, 1))
        .region(PORT1)
        .region(PORT2)
}

#[cfg(test)]
mod tests;
