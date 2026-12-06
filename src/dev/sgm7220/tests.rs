use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use alloc::vec::Vec;

const ADDR: Address = Address::Seven(DEFAULT_ADDRESS);

fn dev() -> Sgm7220 {
    Sgm7220::with_bus(None, DEFAULT_ADDRESS)
}

fn write(d: &Sgm7220, reg: u8, data: &[u8]) {
    let t = &d.target;
    assert_eq!(t.address(ADDR, Direction::Write), Ack::Ack);
    t.write(reg);
    for b in data {
        assert_eq!(t.write(*b), Ack::Ack);
    }
    t.stop();
}

/// `n` bytes from wherever the pointer is.
fn read_on(d: &Sgm7220, n: usize) -> Vec<u8> {
    let t = &d.target;
    assert_eq!(t.address(ADDR, Direction::Read), Ack::Ack);
    let out = (0..n)
        .map(|i| {
            let b = t.read();
            t.read_ack(if i + 1 == n { Ack::Nack } else { Ack::Ack });
            b
        })
        .collect();
    t.stop();
    out
}

fn read(d: &Sgm7220, reg: u8, n: usize) -> Vec<u8> {
    let t = &d.target;
    t.address(ADDR, Direction::Write);
    t.write(reg);
    read_on(d, n)
}

fn save(d: &Sgm7220) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("typec", CLASS.name).unwrap();
    let mut wr = StateWriter::new(shape);
    {
        let mut chunk = wr.chunk("typec", CLASS.name, CLASS.version).unwrap();
        d.save(&mut chunk).unwrap();
    }
    wr.to_vec().unwrap()
}

/// FNV-1a, so the round trip is stated as one number.
fn hash(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |h, &b| {
        (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
    })
}

#[test]
fn it_answers_only_its_own_address() {
    let d = dev();
    assert_eq!(d.target.address(ADDR, Direction::Write), Ack::Ack);
    assert_eq!(
        d.target
            .address(Address::Seven(ADDRESS_HIGH), Direction::Write),
        Ack::Nack
    );
    let d = Sgm7220::with_bus(None, ADDRESS_HIGH);
    assert_eq!(
        d.target
            .address(Address::Seven(ADDRESS_HIGH), Direction::Read),
        Ack::Ack
    );
    assert_eq!(d.target.address(ADDR, Direction::Read), Ack::Nack);
}

#[test]
fn the_identity_reads_back_through_the_auto_increment() {
    let d = dev();
    // Power-up: a read with no write before it starts at 0x00.
    assert_eq!(read_on(&d, 8), b"023BSUT\0");
    // And carries on one past the last register read.
    assert_eq!(read_on(&d, 3), [0x00, 0x20, 0x00]);
    assert_eq!(read(&d, 0x00, 11), b"023BSUT\0\0\x20\0");
    // The identity ignores writes.
    write(&d, 0x00, &[0xff; 8]);
    assert_eq!(read(&d, 0x00, 8), DEVICE_ID);
}

#[test]
fn a_read_after_a_write_starts_at_the_written_sub_address() {
    let d = dev();
    write(&d, 0x08, &[0x80, 0x01, 0x40]);
    assert_eq!(read_on(&d, 3), [0x80, 0x21, 0x40]);
}

#[test]
fn the_fields_honour_their_access_types() {
    let d = dev();
    write(&d, 0x08, &[0xff, 0xff, 0xff]);
    assert_eq!(
        read(&d, 0x08, 3),
        [
            0xc0, // CURRENT_MODE_ADVERTISE only; the RU fields stay 0
            0x27, // CABLE_DIR still 1, ATTACHED_STATE 00, reserved 0, RW bits set; 1 cleared nothing
            0xf7, // everything but the self-clearing soft reset
        ]
    );
    write(&d, 0x45, &[0xff]);
    assert_eq!(
        read(&d, 0x45, 1),
        [0x07],
        "bits 7:3 are reserved, read-only"
    );
    write(&d, 0x09, &[0x00]);
    assert_eq!(read(&d, 0x09, 1), [0x20], "RU fields ignore a 0 too");
    // Unlisted addresses read 0 and ignore writes.
    write(&d, 0x0b, &[0x5a]);
    assert_eq!(read(&d, 0x0b, 1), [0]);
    assert!(!d.interrupting(), "host writes raise nothing");
}

#[test]
fn interrupt_status_is_cleared_by_writing_one() {
    let d = dev();
    d.target.state.lock().r09 |= INTERRUPT_STATUS;
    assert!(d.interrupting());
    write(&d, 0x09, &[0x00]);
    assert!(d.interrupting(), "writing 0 has no effect");
    write(&d, 0x09, &[INTERRUPT_STATUS | 0x02]);
    assert!(!d.interrupting());
    assert_eq!(read(&d, 0x09, 1), [0x22]);
}

#[test]
fn the_soft_reset_clears_itself_and_resets_the_hardware_fields() {
    let d = dev();
    write(&d, 0x08, &[0x40]);
    write(&d, 0x09, &[0x05]);
    // As if a sink had been attached on CC1 with a medium current.
    {
        let mut s = d.target.state.lock();
        s.r08 |= 0x10;
        s.r09 = (s.r09 & !R09_RU) | 0x80;
    }
    write(&d, 0x0a, &[0x48 | 0x02]);
    assert_eq!(read(&d, 0x08, 3), [0x40, 0x35, 0x42]);
    assert!(d.interrupting(), "the reset changed fields");
    // With nothing to reset, nothing changes and nothing is raised.
    write(&d, 0x09, &[0x10 | 0x05]);
    write(&d, 0x0a, &[0x08]);
    assert_eq!(read(&d, 0x08, 3), [0x40, 0x25, 0x00]);
    assert!(!d.interrupting());
}

#[test]
fn mode_select_is_taken_while_unattached() {
    let d = dev();
    for mode in [0x10, 0x20, 0x30, 0x00] {
        write(&d, 0x0a, &[mode]);
        assert_eq!(read(&d, 0x0a, 1), [mode]);
    }
    // Not while attached (a state this model never reaches by itself).
    write(&d, 0x0a, &[0x20]);
    d.target.state.lock().r09 |= 0x40;
    write(&d, 0x0a, &[0x10 | 0xc0]);
    assert_eq!(read(&d, 0x0a, 1), [0x20 | 0xc0]);
}

#[test]
fn only_a_cold_reset_powers_it_up_again() {
    let d = dev();
    write(&d, 0x0a, &[0x31]);
    d.reset(ResetKind::Warm);
    assert_eq!(read(&d, 0x0a, 1), [0x31]);
    d.reset(ResetKind::Cold);
    assert_eq!(read(&d, 0x0a, 1), [0x00]);
}

#[test]
fn a_debug_read_changes_nothing() {
    let d = dev();
    write(&d, 0x09, &[]);
    d.target.state.lock().r09 |= INTERRUPT_STATUS;
    let before = d.target.state.lock().clone();
    let bytes = save(&d);
    assert_eq!(d.target.peek(), 0x30);
    assert_eq!(d.register(0x09), 0x30);
    assert_eq!(*d.target.state.lock(), before);
    assert_eq!(hash(&save(&d)), hash(&bytes));
}

#[test]
fn a_snapshot_round_trips() {
    let d = dev();
    write(&d, 0x08, &[0x80, 0x03, 0x96]);
    write(&d, 0x45, &[0x04]);
    d.target.state.lock().r09 |= INTERRUPT_STATUS;
    read(&d, 0x00, 3);
    // Mid-transfer: the sub-address still to come.
    d.target.address(ADDR, Direction::Write);
    let bytes = save(&d);
    let back = dev();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("typec", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let restored = back.target.state.lock().clone();
    assert_eq!(restored, *d.target.state.lock());
    assert!(back.interrupting());
    assert_eq!(hash(&save(&back)), hash(&bytes));
}

#[test]
fn the_properties_are_checked() {
    use crate::core::props::Value;
    assert!(Sgm7220::new(&Props::new()).is_err(), "no bus");
    let props = Props::new().with("address", Value::Uint(0x80));
    let mut r = props.reader();
    assert!(
        r.or_range("address", 0x47, 0..=0x7f).is_err(),
        "out of range"
    );
}
