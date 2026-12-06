use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn w(c: &Scac, off: u64, v: u16) {
    Registers(Arc::clone(&c.state))
        .write(off, &v.to_be_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r(c: &Scac, off: u64) -> u16 {
    let mut b = [0u8; 2];
    Registers(Arc::clone(&c.state))
        .read(off, &mut b, MemAttrs::DEFAULT)
        .unwrap();
    u16::from_be_bytes(b)
}

#[test]
fn it_is_present_from_power_on() {
    let c = Scac::default();
    let s = r(&c, STATUS);
    assert_eq!(s, 0x0001, "what the driver accepts as present");
    assert!(s != 0 && s != 0xffff, "never a value the driver spins on");
    assert_eq!(s & 0x009f, 0x0001, "the library's idle check");
    assert_eq!(s & 0x8000, 0, "unprovisioned");
}

#[test]
fn the_registers_are_big_endian() {
    let c = Scac::default();
    let mut b = [0u8; 2];
    Registers(Arc::clone(&c.state))
        .read(STATUS, &mut b, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(b, [0x00, 0x01], "high byte at the lower address");
}

#[test]
fn initialize_completes_and_the_empty_response_returns_it_to_idle() {
    let c = Scac::default();
    w(&c, STATUS, CMD_INITIALIZE);
    let s = r(&c, STATUS);
    assert_eq!(s & 0x0006, 0x0004, "done, not busy");
    assert_eq!(s & 0x1f00, 0, "no error");
    assert_eq!(r(&c, STATUS), s, "reading STATUS changes nothing");
    assert_eq!(r(&c, RDATALEN) & 0x7ff, 0);
    assert_eq!(r(&c, STATUS), 0x0001, "idle again");
}

#[test]
fn verification_fails_and_other_commands_are_refused() {
    let c = Scac::default();
    w(&c, RDATA, 0x0000);
    w(&c, RDATA, 0x0000);
    w(&c, STATUS, CMD_INTEGRITY_FINAL_ID);
    assert_eq!(r(&c, STATUS) >> 8 & 0x1f, 10, "verification failed");
    assert_eq!(r(&c, RDATALEN), 0);
    assert_eq!(r(&c, RDATA), 0, "a padded read past the end is harmless");
    assert_eq!(r(&c, STATUS), 0x0001);
    w(&c, STATUS, 0x5f66);
    assert_eq!(r(&c, STATUS) >> 8 & 0x1f, 1, "no keys, no random numbers");
}

#[test]
fn a_debug_read_takes_nothing() {
    let c = Scac::default();
    w(&c, STATUS, CMD_PING);
    let mut b = [0u8; 2];
    Registers(Arc::clone(&c.state))
        .read(RDATALEN, &mut b, MemAttrs::DEBUG)
        .unwrap();
    assert_ne!(r(&c, STATUS) & RESPONSE, 0, "still waiting to be read");
}

#[test]
fn a_snapshot_round_trips() {
    let c = Scac::default();
    w(&c, RDATA, 0x1234);
    w(&c, STATUS, CMD_PING);
    w(&c, RDATA, 0xbeef);
    let save = |c: &Scac| {
        let mut shape = MachineShape::new();
        shape.add_device("scac", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("scac", CLASS.name, CLASS.version).unwrap();
            c.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&c);
    let back = Scac::default();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("scac", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let restored = back.state.lock().clone();
    assert_eq!(restored, *c.state.lock());
    assert_eq!(save(&back), bytes);
}
