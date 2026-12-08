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

#[test]
fn posted_writes_defaults_to_true_and_can_be_turned_off() {
    let b = ApbBridge::new(&Props::new()).expect("no properties");
    assert!(b.shared.posted_writes);
    let b =
        ApbBridge::new(&Props::new().with("posted-writes", Value::Bool(false))).expect("a bool");
    assert!(!b.shared.posted_writes);
    assert_eq!(b.shared.cycles, 2);
    assert!(ApbBridge::new(&Props::new().with("posted-writes", Value::Uint(0))).is_err());
}

/// What a master waits for, in `PCLK` edges past where it stands.
fn wait(now: u64, busy: u64, write: bool, posted: bool) -> u64 {
    let (_, until) = transfer(now, busy, 2, write, posted);
    until.saturating_sub(now)
}

#[test]
fn a_read_costs_setup_and_access_from_the_next_edge() {
    // Idle bridge at tick 10: SETUP on 11, ACCESS to 13.
    assert_eq!(transfer(10, 0, 2, false, true), (13, 13));
    assert_eq!(wait(10, 0, false, true), 3);
    // Behind a transfer in flight to 20: it starts there.
    assert_eq!(transfer(10, 20, 2, false, true), (22, 22));
}

#[test]
fn a_posted_write_costs_nothing_on_an_idle_bridge_and_a_waiting_one_the_transfer() {
    // Posted: the bridge is busy to 13, the master carries on at once.
    assert_eq!(transfer(10, 0, 2, true, true), (13, 0));
    assert_eq!(wait(10, 0, true, true), 0);
    // A posted write behind one in flight waits only for that one.
    assert_eq!(wait(10, 20, true, true), 10);
    // Waiting (a Cortex-M0+): a write costs what a read does, its whole
    // transfer, at least SETUP + ACCESS.
    assert_eq!(transfer(10, 0, 2, true, false), (13, 13));
    assert_eq!(wait(10, 0, true, false), wait(10, 0, false, false));
    assert!(wait(10, 0, true, false) >= 2);
    assert_eq!(wait(10, 20, true, false), 12);
}
