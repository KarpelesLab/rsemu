use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn dev() -> Bu21023 {
    Bu21023::with_bus(None, 0x5c)
}

fn write(d: &Bu21023, bytes: &[u8]) {
    let t = &d.target;
    assert_eq!(t.address(Address::Seven(0x5c), Direction::Write), Ack::Ack);
    for b in bytes {
        t.write(*b);
    }
    t.stop();
}

fn read(d: &Bu21023, reg: u8, n: usize) -> alloc::vec::Vec<u8> {
    let t = &d.target;
    t.address(Address::Seven(0x5c), Direction::Write);
    t.write(reg);
    t.address(Address::Seven(0x5c), Direction::Read);
    let mut out = alloc::vec::Vec::new();
    for i in 0..n {
        out.push(t.read());
        t.read_ack(if i + 1 == n { Ack::Nack } else { Ack::Ack });
    }
    t.stop();
    out
}

/// The driver's init, as seen on the navi, up to the start-up edge.
fn init(d: &Bu21023) {
    write(d, &[0x40, 0x01]);
    write(d, &[0x3e, 0xff]);
    write(d, &[0x30, 0x4e]);
    assert_eq!(read(d, 0x30, 1), [0x4e], "verified by reading back");
    write(d, &[0x70, 0x00]);
    write(d, &[0x71, 0x00]);
    assert!(!d.interrupting());
    let mut download = alloc::vec![0x72];
    download.extend(core::iter::repeat_n(0xa5, 8192));
    write(d, &download);
    assert!(d.interrupting(), "the firmware's start-up edge");
    assert_eq!(read(d, 0x2a, 1), [0x10]);
    write(d, &[0x40, 0x03]);
    write(d, &[0x3e, 0xff]);
    assert!(!d.interrupting());
}

#[test]
fn the_download_starts_the_firmware_and_a_new_hold_rearms_it() {
    let d = dev();
    init(&d);
    assert_eq!(read(&d, 0x72, 1), [0], "the download is not stored");
    write(&d, &[0x40, 0x01]);
    assert_eq!(read(&d, 0x2a, 1), [0], "held again");
    write(&d, &[0x72, 1, 2, 3]);
    assert!(d.interrupting());
}

#[test]
fn a_tap_is_a_press_and_a_release_each_acknowledged() {
    let d = dev();
    init(&d);
    d.advance(GAP_TICKS);
    d.touch(799, 479, true);
    d.touch(799, 479, false);
    d.advance(1);
    assert!(d.interrupting(), "the press");
    let block = read(&d, 0x20, 12);
    let x = u16::from(block[0]) << 2 | u16::from(block[1] & 3);
    let y = u16::from(block[2]) << 2 | u16::from(block[3] & 3);
    assert_eq!((x, y), (0x3ff, 0x3ff), "the far corner is full scale");
    assert_eq!(block[9] & 3, 1, "touching");
    assert_eq!(block[10] & 1, 1, "a sample is ready");
    write(&d, &[0x3e, 0xff]);
    assert!(!d.interrupting());
    d.advance(GAP_TICKS - 1);
    assert!(!d.interrupting(), "not before the driver is waiting again");
    d.advance(1);
    assert!(d.interrupting(), "the release");
    assert_eq!(read(&d, 0x29, 1), [0]);
    assert_eq!(read(&d, 0x20, 4), [0, 0, 0, 0]);
}

#[test]
fn moves_collapse_and_hovering_is_not_a_sample() {
    let d = dev();
    init(&d);
    d.advance(GAP_TICKS);
    d.touch(10, 10, false);
    d.advance(1);
    assert!(!d.interrupting(), "the pointer moved, no finger");
    d.touch(0, 0, true);
    d.touch(100, 0, true);
    d.touch(400, 240, true);
    d.advance(1);
    let block = read(&d, 0x20, 4);
    let x = u16::from(block[0]) << 2 | u16::from(block[1] & 3);
    assert_eq!(u32::from(x), 400 * 0x3ff / 799, "only the newest position");
}

#[test]
fn nothing_is_presented_before_the_firmware_starts() {
    let d = dev();
    d.touch(5, 5, true);
    d.advance(100);
    assert!(!d.interrupting());
    init(&d);
    d.advance(GAP_TICKS);
    assert!(d.interrupting(), "the queued press, once started");
}

#[test]
fn a_snapshot_round_trips() {
    let d = dev();
    init(&d);
    d.touch(1, 2, true);
    d.touch(3, 4, true);
    d.touch(3, 4, false);
    let save = |d: &Bu21023| {
        let mut shape = MachineShape::new();
        shape.add_device("tp", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("tp", CLASS.name, CLASS.version).unwrap();
            d.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&d);
    let back = dev();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("tp", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let restored = back.target.state.lock().clone();
    assert_eq!(restored, *d.target.state.lock());
    assert_eq!(save(&back), bytes);
}
