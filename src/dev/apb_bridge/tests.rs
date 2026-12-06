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
