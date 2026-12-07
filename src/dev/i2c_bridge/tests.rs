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
    rig_on(bus)
}

/// A wired master and the bridge on two nets, the bridge mastering `bus`.
fn rig_on(bus: Arc<I2cBus>) -> Rig {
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

#[test]
fn a_read_from_a_stretching_bus_takes_the_byte_when_the_stretch_ends() {
    // Issue #193: a target stretches at the start of a byte it transmits
    // because it does not have the byte yet. The bridge must fetch it from the
    // bus when the stretch ends, not on the falling edge that began it.
    let target = Target::new();
    let rig = rig(&target);
    rig.script(&[Start, Write(0x50 << 1), Write(0x03)]);
    target.state.lock().1[3] = 0x11;
    target.stretch.store(true, Ordering::Relaxed);
    rig.script(&[Start, Write(0x50 << 1 | 1)]);
    assert!(rig.bridge.holding(), "SCL is held for the stretching bus");
    // The device produces its byte during the stretch, then lets go.
    target.state.lock().1[3] = 0x76;
    target.stretch.store(false, Ordering::Relaxed);
    rig.bridge.advance_to(1);
    assert!(!rig.bridge.holding());
    let (event, _) = rig.run(Read(Ack::Nack));
    assert_eq!(event, MasterEvent::Read(0x76), "the byte after the stretch");
    rig.run(Stop);
}
