//! An I²C bridge: two open-drain pins on one side, a named transactional bus
//! on the other.
//!
//! # What it is for
//!
//! rsemu carries an I²C bus two ways (`crate::bus::i2c`): as two wired-AND
//! nets that anything can pull low, and as a transactional [`I2cBus`] that
//! a controller calls once per bus event. A board picks one per bus, and
//! usually that is the end of it. It stops being the end of it when the two
//! ends of one piece of copper are modelled differently:
//!
//! * a **host that bit-bangs** the bus on two GPIO pins — the pins are nets,
//!   and the only way to see what the guest is doing is to watch the edges;
//! * a **target that is a transactional slave** — ST's system-memory
//!   bootloader (`st.sysboot`) answers on a named bus and has no pins at
//!   all, and the controller beside it in the same chip (`st.i2c-v2` with
//!   `link = "transactional"`) answers its own address on that bus too.
//!
//! A two-chip board has exactly that: the Coldcard Q's main MCU reaches its
//! STM32C011 co-processor over I²C1 bit-banged on PB6/PB7, and the C011
//! answers through its bootloader at `0x64` and later through its
//! firmware's own I²C slave at `0x65`. `i2c.bridge` is the C011's two pads
//! as the main chip sees them: a [`SlaveWires`] front end on the board's
//! nets whose face forwards every address, byte and acknowledge onto the
//! chip's transactional bus as that bus's master. Whatever answers there
//! answers the bit-banging host, and a slave on that bus cannot tell a
//! wired master from a transactional one — which is the property
//! `crate::bus::i2c` keeps everywhere else.
//!
//! ```text
//!   object gpubus "i2c.bridge" { clock = gpu.blclk, bus = "gpu-i2c" }
//!   wire gpiob.p6 -> gpubus.scl { pull = "up" }   # the host's pad
//!   wire gpubus.scl -> gpiob.in6                  # one net, both ways
//!   wire gpiob.p7 -> gpubus.sda { pull = "up" }
//!   wire gpubus.sda -> gpiob.in7
//! ```
//!
//! # The face
//!
//! [`I2cSlave`] in, [`I2cBus`] out, one call for one call:
//!
//! | the wire sees | the bus is told |
//! | --- | --- |
//! | START, address | [`I2cBus::start`] — its answer is the ACK on the ninth clock |
//! | a byte written | [`I2cBus::write`] |
//! | a byte read | [`I2cBus::read_byte`] on the falling edge that starts it, [`I2cBus::read_ack`] on the ninth clock |
//! | STOP | [`I2cBus::stop`] |
//!
//! An address nobody acknowledges ends the bus's transaction at once: the
//! wire engine says nothing more until the next START (UM10204 §3.1.6, a
//! NACKed address), so the fabric would otherwise stay busy with nobody on
//! it.
//!
//! # Clock stretching
//!
//! A slave on the bus that needs time stretches (§3.1.9) — on a
//! transactional link that is a question, [`I2cBus::stretching`], and on the
//! wire it is SCL held low. The bridge turns one into the other: the wire
//! engine pulls SCL down at the end of a byte while the bus says so, and the
//! bridge **polls** the bus every `poll` ticks of its own clock until it
//! stops, then lets go. A stretch is therefore seen up to one poll late,
//! which is the resolution the board picks with the bridge's clock; between
//! stretches the bridge has no events at all.
//!
//! # Where it is not the part
//!
//! The pads belong to the target chip's GPIO port on silicon, and its
//! alternate-function setting decides whether I²C1 reaches them. The bridge
//! is wired to the board's nets directly, so the target's `MODER`/`AFR` do
//! not gate it — which is also what `st.sysboot` assumes of the ROM (it
//! never touches the GPIOs; see its module docs).
//!
//! # Locking
//!
//! The face calls the fabric from inside the wire engine's lock, so that
//! lock takes [`BRIDGE_RANK`] rather than the [`WIRES_RANK`] a device's own
//! pins take: `crate::bus::i2c`'s ladder puts it under the fabric. The
//! slaves on the bus are called with the fabric's lock released, as always.
//!
//! [`WIRES_RANK`]: crate::bus::i2c::WIRES_RANK
//!
//! # Sources
//!
//! NXP **UM10204** Rev. 7.0 for the bus, cited by section. Nothing else:
//! the bridge is rsemu's seam between its two link models, not a part. No
//! emulator source of any licence was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use core::fmt;

use crate::bus::i2c::wires::{SlaveWires, SlaveWiresState, pin as line};
use crate::bus::i2c::{Ack, Address, BRIDGE_RANK, Direction, I2cBus, I2cSlave, Transaction, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::LazyHandle;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{WireId, WireSource};
use crate::machine::realize::Instance;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "i2c.bridge";

/// The snapshot chunk version. Bump with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// The default stretch poll, in ticks of the bridge's clock.
pub const DEFAULT_POLL: u64 = 1;

/// The face the wire engine calls: every call forwarded to the bus.
struct Face {
    bus: Arc<I2cBus>,
    /// The scheduler's handle, so that a stretch that begins in the middle of
    /// another runnable's round gives the bridge its first poll on time.
    lazy: Mutex<Option<LazyHandle>>,
}

impl fmt::Debug for Face {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("i2c.bridge face")
            .field("bus", &self.bus.state())
            .finish()
    }
}

impl I2cSlave for Face {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        let ack = self.bus.start(address, dir);
        if !ack.is_ack() {
            // The wire engine goes quiet until the next START and will not
            // report the STOP, so the fabric's transaction ends here.
            self.bus.stop();
        }
        ack
    }

    fn ten_bit_header(&self, high: u8) -> bool {
        self.bus.ten_bit_header(high).is_ack()
    }

    fn write(&self, byte: u8) -> Ack {
        self.bus.write(byte)
    }

    fn read(&self) -> u8 {
        self.bus.read_byte()
    }

    fn read_ack(&self, ack: Ack) {
        self.bus.read_ack(ack);
    }

    fn stop(&self) {
        self.bus.stop();
    }

    fn stretching(&self) -> bool {
        let stretching = self.bus.stretching();
        if stretching {
            // The engine is about to hold SCL (or already does): make sure the
            // scheduler asks for our next poll. Takes no lock of its own.
            let handle = self.lazy.lock().clone();
            if let Some(handle) = handle {
                handle.event_moved();
            }
        }
        stretching
    }

    fn peek(&self) -> u8 {
        self.bus.peek()
    }
}

/// The bridge.
#[derive(Debug)]
pub struct I2cBridge {
    face: Arc<Face>,
    wires: Arc<SlaveWires>,
    /// Domain ticks simulated.
    ticks: AtomicU64,
    /// Ticks between two looks at a stretching bus.
    poll: u64,
}

impl I2cBridge {
    /// Validate `props` and build the bridge.
    ///
    /// * `bus` — the named I²C bus the bridge masters. Required.
    /// * `poll` — ticks of the bridge's clock between two looks at a bus that
    ///   is stretching SCL ([`DEFAULT_POLL`] by default).
    ///
    /// The machine gives it a `clock`, which a stretch is timed in.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a missing, malformed or unknown property;
    /// [`Error::Config`] for a `poll` of zero.
    pub fn new(props: &Props) -> Result<I2cBridge> {
        let mut r = props.reader();
        let bus = r.require_str("bus")?;
        let poll: u64 = r.or("poll", DEFAULT_POLL)?;
        r.finish()?;
        if poll == 0 {
            return Err(Error::Config {
                at: String::from(CLASS_NAME),
                message: String::from(
                    "`poll` is 0; a stretching bus is looked at every `poll` ticks, at least one",
                ),
            });
        }
        // Opening the bus is allocation in this build's own host-object table
        // (as `atmel.at24c` argues), and the bridge is the bus's master rather
        // than a device on it, so there is nothing to attach in `realize`.
        let bus = buses::attach(props, bus)?;
        Ok(I2cBridge::with_bus(bus, poll))
    }

    /// A bridge onto `bus`, for a test or an embedder holding the bus itself.
    #[must_use]
    pub fn with_bus(bus: Arc<I2cBus>, poll: u64) -> I2cBridge {
        let face = Arc::new(Face {
            bus,
            lazy: Mutex::with_rank(LockRank::WIRE, None),
        });
        let wires = Arc::new(SlaveWires::with_rank(
            Arc::clone(&face) as Arc<dyn I2cSlave>,
            BRIDGE_RANK,
        ));
        I2cBridge {
            face,
            wires,
            ticks: AtomicU64::new(0),
            poll: poll.max(1),
        }
    }

    /// The bus side.
    #[must_use]
    pub fn bus(&self) -> &Arc<I2cBus> {
        &self.face.bus
    }

    /// The pin side.
    #[must_use]
    pub fn wires(&self) -> &Arc<SlaveWires> {
        &self.wires
    }

    /// Whether the bridge is holding SCL low for a stretching bus.
    #[must_use]
    pub fn holding(&self) -> bool {
        self.wires.scl().driving().is_low()
    }

    /// Run to `target` ticks, letting go of SCL if the bus has stopped
    /// stretching.
    pub fn advance_to(&self, target: u64) {
        if self.ticks.fetch_max(target, Ordering::Relaxed) >= target {
            return;
        }
        if self.holding() {
            self.wires.refresh_stretch();
        }
    }
}

/// The `i2c.bridge` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "an I2C bridge: open-drain scl/sda pins whose traffic is forwarded onto a named \
              transactional bus as its master",
    properties: &[
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: true,
            summary: "the named I2C bus the bridge masters",
        },
        PropertySpec {
            name: "poll",
            kind: ValueKind::Uint,
            required: false,
            summary: "ticks between two looks at a bus that is stretching SCL (default 1)",
        },
    ],
    construct: |props| Ok(Box::new(I2cBridge::new(props)?)),
};

impl Device for I2cBridge {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // The tick is not rewound (`Machine::reset` does not rewind clock
        // domains). The fabric's transaction belongs to the devices on it,
        // which a machine reset resets as well.
        self.wires.reset();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        w.write_u64(self.ticks.load(Ordering::Relaxed))?;
        self.wires.snapshot().write(w)?;
        // The fabric is not a device and has no chunk: its master carries the
        // open transaction (`I2cBus::restore_transaction`).
        Transaction::save(self.face.bus.transaction(), w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let ticks = r.read_u64()?;
        let bits = SlaveWiresState::read(r)?;
        let open = Transaction::load(r)?;
        self.ticks.store(ticks, Ordering::Relaxed);
        self.wires.restore(bits);
        if let Some(open) = open {
            self.face.bus.restore_transaction(open);
        }
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        match port {
            line::SCL_NAME => Some(SinkPin {
                sink: self.wires.sink(line::SCL, sources),
                line: line::SCL,
            }),
            line::SDA_NAME => Some(SinkPin {
                sink: self.wires.sink(line::SDA, sources),
                line: line::SDA,
            }),
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            line::SCL_NAME => self.wires.connect(line::SCL, source),
            line::SDA_NAME => self.wires.connect(line::SDA, source),
            _ => {
                return Err(Error::Config {
                    at: String::from(port),
                    message: alloc::format!(
                        "an i2c.bridge has two pins, `{}` and `{}`, both open-drain",
                        line::SCL_NAME,
                        line::SDA_NAME
                    ),
                });
            }
        }
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.wires.announce();
    }

    // -- lazily advanced (`ROADMAP.md` §4.2), for the stretch poll ------------

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.ticks.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        I2cBridge::advance_to(self, tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.holding()
            .then(|| self.ticks.load(Ordering::Relaxed).saturating_add(self.poll))
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        *self.face.lazy.lock() = Some(handle);
    }
}

impl Instance for I2cBridge {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(I2cBridge::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str).required())
        .prop(PropSchema::new("poll", ValueKind::Uint).range(1, u64::MAX))
        // Open drain: each line is an input and an output, and a board names
        // it in two `wire` statements that fold into one net.
        .port(line::SCL_NAME, PortDir::InOut)
        .port(line::SDA_NAME, PortDir::InOut)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::i2c::wires::{MasterEvent, MasterOp, MasterWires, pin};
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    use crate::core::sync::AtomicBool;
    use crate::core::wire::{Wire, WireSource};
    use alloc::vec::Vec;

    /// A register file at one address, which can be told to stretch.
    #[derive(Debug)]
    struct Target {
        state: Mutex<(u8, [u8; 16], bool)>,
        stretch: AtomicBool,
    }

    impl Target {
        fn new() -> Arc<Target> {
            Arc::new(Target {
                state: Mutex::with_rank(LockRank::DEVICE, (0, [0; 16], false)),
                stretch: AtomicBool::new(false),
            })
        }
    }

    impl I2cSlave for Target {
        fn address(&self, address: Address, dir: Direction) -> Ack {
            if address != Address::Seven(0x50) {
                return Ack::Nack;
            }
            self.state.lock().2 = dir == Direction::Write;
            Ack::Ack
        }
        fn write(&self, byte: u8) -> Ack {
            let mut s = self.state.lock();
            if s.2 {
                s.0 = byte & 0xf;
                s.2 = false;
            } else {
                let at = usize::from(s.0);
                s.1[at] = byte;
                s.0 = (s.0 + 1) & 0xf;
            }
            Ack::Ack
        }
        fn read(&self) -> u8 {
            let s = self.state.lock();
            s.1[usize::from(s.0)]
        }
        fn read_ack(&self, _ack: Ack) {
            let mut s = self.state.lock();
            s.0 = (s.0 + 1) & 0xf;
        }
        fn stop(&self) {}
        fn stretching(&self) -> bool {
            self.stretch.load(Ordering::Relaxed)
        }
    }

    /// A wired master and the bridge on two nets, the bridge's bus holding
    /// `target`.
    struct Rig {
        master: Arc<MasterWires>,
        bridge: I2cBridge,
        _nets: (Arc<Wire>, Arc<Wire>),
    }

    fn rig(target: &Arc<Target>) -> Rig {
        let bus = Arc::new(I2cBus::new());
        bus.attach(Arc::clone(target) as Arc<dyn I2cSlave>).unwrap();
        let bridge = I2cBridge::with_bus(bus, 1);
        let master = Arc::new(MasterWires::new());
        let scl_ids = [WireId::new(1), WireId::new(2)];
        let sda_ids = [WireId::new(3), WireId::new(4)];
        let scl = Wire::builder()
            .sources(&scl_ids)
            .sink(master.sink(pin::SCL, &scl_ids), pin::SCL)
            .sink(bridge.wires().sink(pin::SCL, &scl_ids), pin::SCL)
            .build_shared();
        let sda = Wire::builder()
            .sources(&sda_ids)
            .sink(master.sink(pin::SDA, &sda_ids), pin::SDA)
            .sink(bridge.wires().sink(pin::SDA, &sda_ids), pin::SDA)
            .build_shared();
        master.connect(pin::SCL, WireSource::new(Arc::clone(&scl), scl_ids[0]));
        master.connect(pin::SDA, WireSource::new(Arc::clone(&sda), sda_ids[0]));
        bridge
            .wires()
            .connect(pin::SCL, WireSource::new(Arc::clone(&scl), scl_ids[1]));
        bridge
            .wires()
            .connect(pin::SDA, WireSource::new(Arc::clone(&sda), sda_ids[1]));
        master.announce();
        bridge.wires().announce();
        Rig {
            master,
            bridge,
            _nets: (scl, sda),
        }
    }

    impl Rig {
        /// One bus event, and how many half periods it spent stretched.
        fn run(&self, op: MasterOp) -> (MasterEvent, u32) {
            assert!(self.master.submit(op));
            let mut stretched = 0;
            for _ in 0..1024 {
                match self.master.tick() {
                    MasterEvent::Working => {}
                    MasterEvent::Stretched => stretched += 1,
                    other => return (other, stretched),
                }
            }
            panic!("{op:?} never finished");
        }

        fn script(&self, ops: &[MasterOp]) -> Vec<MasterEvent> {
            ops.iter().map(|op| self.run(*op).0).collect()
        }
    }

    use MasterOp::{Read, Start, Stop, Write};

    #[test]
    fn a_wired_master_writes_and_reads_a_transactional_slave_through_it() {
        let target = Target::new();
        let rig = rig(&target);
        let events = rig.script(&[
            Start,
            Write(0x50 << 1),
            Write(0x04),
            Write(0xaa),
            Write(0x55),
            Stop,
        ]);
        assert!(events.iter().all(|e| *e != MasterEvent::Wrote(Ack::Nack)));
        assert_eq!(target.state.lock().1[4..6], [0xaa, 0x55]);
        let events = rig.script(&[
            Start,
            Write(0x50 << 1),
            Write(0x04),
            Start,
            Write(0x50 << 1 | 1),
            Read(Ack::Ack),
            Read(Ack::Nack),
            Stop,
        ]);
        assert_eq!(events[5], MasterEvent::Read(0xaa));
        assert_eq!(events[6], MasterEvent::Read(0x55));
        assert!(
            !rig.bridge.bus().state().is_busy(),
            "the STOP reached the bus"
        );
    }

    #[test]
    fn an_address_nobody_answers_is_nacked_and_leaves_the_bus_free() {
        let target = Target::new();
        let rig = rig(&target);
        let events = rig.script(&[Start, Write(0x51 << 1)]);
        assert_eq!(events[1], MasterEvent::Wrote(Ack::Nack));
        assert!(!rig.bridge.bus().state().is_busy());
        rig.run(Stop);
    }

    #[test]
    fn a_stretching_bus_holds_scl_until_a_poll_finds_it_done() {
        let target = Target::new();
        let rig = rig(&target);
        rig.script(&[Start, Write(0x50 << 1), Write(0x00)]);
        target.stretch.store(true, Ordering::Relaxed);
        // The next byte's acknowledge slot ends with the bus stretching.
        rig.run(Write(0x11));
        assert!(rig.bridge.holding(), "SCL is held for the stretching bus");
        assert_eq!(rig.bridge.next_event_tick(), Some(1));
        rig.bridge.advance_to(1);
        assert!(rig.bridge.holding(), "still stretching at the first poll");
        target.stretch.store(false, Ordering::Relaxed);
        rig.bridge.advance_to(2);
        assert!(!rig.bridge.holding(), "let go once the bus is done");
        assert_eq!(rig.bridge.next_event_tick(), None);
        let (event, _) = rig.run(Write(0x22));
        assert_eq!(event, MasterEvent::Wrote(Ack::Ack));
        rig.run(Stop);
        assert_eq!(target.state.lock().1[..2], [0x11, 0x22]);
    }

    #[test]
    fn a_snapshot_mid_transaction_round_trips() {
        let target = Target::new();
        let rig = rig(&target);
        rig.script(&[Start, Write(0x50 << 1), Write(0x02)]);
        rig.bridge.advance_to(7);
        let save = |d: &I2cBridge| {
            let mut shape = MachineShape::new();
            shape.add_device("br", CLASS.name).unwrap();
            let mut wr = StateWriter::new(shape);
            {
                let mut chunk = wr.chunk("br", CLASS.name, CLASS.version).unwrap();
                d.save(&mut chunk).unwrap();
            }
            wr.to_vec().unwrap()
        };
        let bytes = save(&rig.bridge);
        let fresh = I2cBridge::with_bus(Arc::new(I2cBus::new()), 1);
        fresh
            .bus()
            .attach(Arc::clone(&target) as Arc<dyn I2cSlave>)
            .unwrap();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("br", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        fresh.load(&mut chunk.reader()).unwrap();
        assert_eq!(fresh.current_tick(), 7);
        assert_eq!(
            fresh.bus().transaction(),
            rig.bridge.bus().transaction(),
            "the open transaction came with it"
        );
        assert_eq!(save(&fresh), bytes);
    }
}
