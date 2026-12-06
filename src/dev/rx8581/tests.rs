use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn rtc(time: &str) -> Rx8581 {
    Rx8581::with_bus(
        None,
        0x51,
        (!time.is_empty()).then(|| parse_time(time).unwrap()),
    )
}

fn write(d: &Rx8581, bytes: &[u8]) {
    let t = &d.target;
    t.address(Address::Seven(0x51), Direction::Write);
    for b in bytes {
        t.write(*b);
    }
    t.stop();
}

fn read(d: &Rx8581, reg: u8, n: usize) -> alloc::vec::Vec<u8> {
    let t = &d.target;
    t.address(Address::Seven(0x51), Direction::Write);
    t.write(reg);
    t.address(Address::Seven(0x51), Direction::Read);
    let out = (0..n)
        .map(|_| {
            let b = t.read();
            t.read_ack(Ack::Ack);
            b
        })
        .collect();
    t.stop();
    out
}

#[test]
fn it_reads_the_date_it_was_given_in_bcd() {
    let d = rtc("2026-11-04T23:59:58");
    assert_eq!(
        read(&d, 0, 7),
        [0x58, 0x59, 0x23, 1 << 3, 0x04, 0x11, 0x26],
        "a Wednesday"
    );
    assert_eq!(read(&d, REG_FLAG, 1)[0] & FLAG_VLF, 0, "the time is valid");
}

#[test]
fn the_gps_librarys_read_wraps_from_the_control_register() {
    let d = rtc("2026-01-01T12:00:00");
    let r = read(&d, REG_FLAG, 10);
    assert_eq!(
        &r[2..9],
        [0x00, 0x00, 0x12, 1 << 4, 0x01, 0x01, 0x26],
        "a Thursday"
    );
}

#[test]
fn the_crystal_carries_into_a_leap_day_and_a_new_year() {
    let d = rtc("2028-02-28T23:59:59");
    d.target.state.lock().advance(TICKS_PER_SECOND);
    assert_eq!(read(&d, REG_DAY, 3), [0x29, 0x02, 0x28]);
    let d = rtc("2026-12-31T23:59:59");
    d.target.state.lock().advance(TICKS_PER_SECOND - 1);
    assert_eq!(read(&d, REG_SEC, 1), [0x59], "not yet");
    d.target.state.lock().advance(1);
    assert_eq!(read(&d, REG_DAY, 3), [0x01, 0x01, 0x27]);
    assert_eq!(read(&d, REG_WEEK, 1), [1 << 5], "2027 starts on a Friday");
}

#[test]
fn without_a_time_it_powers_up_invalid_and_software_sets_it() {
    let d = rtc("");
    assert_ne!(read(&d, REG_FLAG, 1)[0] & FLAG_VLF, 0);
    write(&d, &[REG_SEC, 0x30, 0x15, 0x09, 1 << 2, 0x10, 0x06, 0x26]);
    write(&d, &[REG_FLAG, 0x00]);
    assert_eq!(read(&d, 0, 7), [0x30, 0x15, 0x09, 1 << 2, 0x10, 0x06, 0x26]);
    assert_eq!(
        read(&d, REG_FLAG, 1)[0] & FLAG_VLF,
        0,
        "cleared by writing 0"
    );
    write(&d, &[0x07, 0xa5]);
    assert_eq!(read(&d, 0x07, 1), [0xa5], "the RAM byte");
}

#[test]
fn stop_holds_the_count_and_a_read_sees_one_instant() {
    let d = rtc("2026-01-01T00:00:59");
    write(&d, &[REG_CONTROL, CONTROL_STOP]);
    d.target.state.lock().advance(10 * TICKS_PER_SECOND);
    assert_eq!(read(&d, REG_SEC, 1), [0x59]);
    write(&d, &[REG_CONTROL, 0]);
    let t = &d.target;
    t.address(Address::Seven(0x51), Direction::Write);
    t.write(REG_SEC);
    t.address(Address::Seven(0x51), Direction::Read);
    let sec = t.read();
    t.read_ack(Ack::Ack);
    t.state.lock().advance(TICKS_PER_SECOND);
    let min = t.read();
    t.stop();
    assert_eq!((sec, min), (0x59, 0x00), "the minute did not move mid-read");
    assert_eq!(read(&d, REG_MIN, 1), [0x01], "but it did move");
}

#[test]
fn bad_times_are_refused() {
    for t in [
        "1999-12-31T00:00:00",
        "2026-02-29T00:00:00",
        "2026-01-01T24:00:00",
        "now",
    ] {
        assert!(parse_time(t).is_err(), "{t}");
    }
}

#[test]
fn a_snapshot_round_trips() {
    let d = rtc("2026-05-05T05:05:05");
    d.target.state.lock().advance(12_345);
    write(&d, &[0x07, 0x42]);
    let save = |d: &Rx8581| {
        let mut shape = MachineShape::new();
        shape.add_device("rtc", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("rtc", CLASS.name, CLASS.version).unwrap();
            d.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&d);
    let back = rtc("");
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("rtc", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let restored = back.target.state.lock().clone();
    assert_eq!(restored, *d.target.state.lock());
    assert_eq!(save(&back), bytes);
}
