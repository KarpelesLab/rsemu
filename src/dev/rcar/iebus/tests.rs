use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn w(b: &IeBus, off: u64, v: u8) {
    Registers(Arc::clone(&b.shared))
        .write(off, &[v], MemAttrs::DEFAULT)
        .unwrap();
}

fn r(b: &IeBus, off: u64) -> u8 {
    let mut x = [0u8; 1];
    Registers(Arc::clone(&b.shared))
        .read(off, &mut x, MemAttrs::DEFAULT)
        .unwrap();
    x[0]
}

#[test]
fn a_transmission_completes_and_interrupts_when_enabled() {
    let b = IeBus::default();
    w(&b, TX_ENABLE, 0x2f);
    assert_eq!(r(&b, FLAGS), 0, "idle before sending");
    w(&b, 0x100, 0x55);
    w(&b, 0x07, 1);
    assert!(!b.shared.state.lock().irq());
    w(&b, COMMAND, COMMAND_SEND);
    assert_eq!(r(&b, TX_STATUS), TX_SENT);
    assert!(b.shared.state.lock().irq());
    // The handler writes back what it read.
    let st = r(&b, TX_STATUS);
    w(&b, TX_STATUS, st);
    assert_eq!(r(&b, TX_STATUS), 0);
    assert!(!b.shared.state.lock().irq());
}

#[test]
fn a_completion_stays_quiet_while_disabled() {
    let b = IeBus::default();
    w(&b, COMMAND, COMMAND_SEND);
    assert_eq!(r(&b, TX_STATUS), TX_SENT);
    assert!(!b.shared.state.lock().irq());
}

#[test]
fn nothing_is_received_and_flags_read_idle() {
    let b = IeBus::default();
    w(&b, RX_ENABLE, 0xaf);
    w(&b, FLAGS, 0xff);
    assert_eq!(r(&b, FLAGS), 0);
    assert_eq!(r(&b, RX_STATUS), 0);
    assert!(!b.shared.state.lock().irq());
}

#[test]
fn buffers_and_set_up_are_storage() {
    let b = IeBus::default();
    w(&b, 0x18, 37);
    w(&b, 0x11f, 0xa5);
    assert_eq!(r(&b, 0x18), 37);
    assert_eq!(r(&b, 0x11f), 0xa5);
}

#[test]
fn a_snapshot_round_trips() {
    let b = IeBus::default();
    w(&b, TX_ENABLE, 0x2f);
    w(&b, COMMAND, COMMAND_SEND);
    w(&b, 0x05, 0x10);
    let save = |b: &IeBus| {
        let mut shape = MachineShape::new();
        shape.add_device("ieb", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("ieb", CLASS.name, CLASS.version).unwrap();
            b.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&b);
    let back = IeBus::default();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("ieb", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let want = b.shared.state.lock().clone();
    assert_eq!(*back.shared.state.lock(), want);
    assert_eq!(save(&back), bytes);
}
