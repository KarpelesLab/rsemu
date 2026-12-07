use super::*;

#[derive(Debug)]
struct Echo;
impl Responder for Echo {
    fn clock(&self, byte: u8) -> u8 {
        !byte
    }
}

#[test]
fn a_synchronous_peer_answers_inside_the_write() {
    let link = Arc::new(UartLink::new());
    let (a, b) = (link.end(Side::A), link.end(Side::B));
    link.respond_on_b(Arc::new(Echo));
    assert_eq!(a.write(&[0x0f, 0x55]), 2);
    let mut got = [0u8; 4];
    assert_eq!(a.read(&mut got), 2, "already there");
    assert_eq!(&got[..2], [0xf0, 0xaa]);
    assert_eq!(b.read(&mut got), 0, "nothing queued for end b");
}

#[test]
fn what_one_end_writes_the_other_reads() {
    let link = Arc::new(UartLink::new());
    let (a, b) = (link.end(Side::A), link.end(Side::B));
    assert_eq!(a.write(b"ping"), 4);
    let mut buf = [0u8; 8];
    assert_eq!(b.read(&mut buf), 4);
    assert_eq!(&buf[..4], b"ping");
    assert_eq!(a.read(&mut buf), 0, "nothing came back");
    assert!(b.write_byte(0x06));
    assert_eq!(a.read_byte(), Some(0x06));
}

#[test]
fn bytes_in_flight_are_each_ends_own_to_save_and_restore() {
    let link = Arc::new(UartLink::new());
    let (a, b) = (link.end(Side::A), link.end(Side::B));
    assert_eq!(a.write(b"to b"), 4);
    assert_eq!(b.write(b"to a!"), 5);
    // Each end holds what is on its way *to* it.
    assert_eq!(link.in_flight(Side::A), b"to a!");
    assert_eq!(link.in_flight(Side::B), b"to b");
    let (mut for_a, mut for_b) = (Vec::new(), Vec::new());
    a.save_in_flight(&mut for_a).unwrap();
    b.save_in_flight(&mut for_b).unwrap();

    // A restored machine has a fresh link with nothing on it.
    let fresh = Arc::new(UartLink::new());
    let (a2, b2) = (fresh.end(Side::A), fresh.end(Side::B));
    a2.load_in_flight(&mut crate::core::state::SliceSource::new(&for_a))
        .unwrap();
    b2.load_in_flight(&mut crate::core::state::SliceSource::new(&for_b))
        .unwrap();
    let mut buf = [0u8; 8];
    assert_eq!(a2.read(&mut buf), 5);
    assert_eq!(&buf[..5], b"to a!");
    assert_eq!(b2.read(&mut buf), 4);
    assert_eq!(&buf[..4], b"to b");

    // Restoring replaces: it is a snapshot's view, not an append.
    fresh.restore_in_flight(Side::A, b"xy").unwrap();
    fresh.restore_in_flight(Side::A, b"z").unwrap();
    assert_eq!(fresh.in_flight(Side::A), b"z");
}

#[test]
fn more_bytes_in_flight_than_a_direction_holds_is_refused() {
    let link = UartLink::new();
    let too_many = alloc::vec![0u8; LINK_CAPACITY + 1];
    assert!(link.restore_in_flight(Side::B, &too_many).is_err());
    assert!(link.in_flight(Side::B).is_empty(), "and nothing was queued");
    let full = alloc::vec![7u8; LINK_CAPACITY];
    link.restore_in_flight(Side::B, &full).unwrap();
    assert_eq!(link.in_flight(Side::B).len(), LINK_CAPACITY);
}

#[test]
fn a_device_on_a_host_port_saves_no_bytes_and_refuses_any() {
    let mut none = Vec::new();
    save_in_flight(None, &mut none).unwrap();
    load_in_flight(None, &mut crate::core::state::SliceSource::new(&none)).unwrap();

    let link = Arc::new(UartLink::new());
    let (a, b) = (link.end(Side::A), link.end(Side::B));
    a.write(b"hi");
    let mut some = Vec::new();
    save_in_flight(Some(&b), &mut some).unwrap();
    assert!(
        load_in_flight(None, &mut crate::core::state::SliceSource::new(&some)).is_err(),
        "bytes on a link this device is not on"
    );
}

#[test]
fn a_full_direction_pushes_back() {
    let link = Arc::new(UartLink::new());
    let a = link.end(Side::A);
    let big = alloc::vec![0u8; LINK_CAPACITY + 10];
    assert_eq!(a.write(&big), LINK_CAPACITY);
    assert!(!a.writable());
}

#[test]
fn an_end_is_told_when_bytes_arrive_for_it_and_only_then() {
    use core::sync::atomic::{AtomicUsize, Ordering};
    let link = Arc::new(UartLink::new());
    let (a, b) = (link.end(Side::A), link.end(Side::B));
    let told = Arc::new(AtomicUsize::new(0));
    let count = Arc::clone(&told);
    a.on_arrival(Arc::new(move || {
        count.fetch_add(1, Ordering::Relaxed);
    }));
    assert_eq!(a.write(b"out"), 3);
    assert_eq!(told.load(Ordering::Relaxed), 0, "its own write is not news");
    assert_eq!(b.write(b"in"), 2);
    assert_eq!(told.load(Ordering::Relaxed), 1, "one write, one call");
    assert_eq!(b.write(&[]), 0);
    assert_eq!(
        told.load(Ordering::Relaxed),
        1,
        "nothing written, nothing told"
    );
    let mut got = [0u8; 2];
    assert_eq!(a.read(&mut got), 2, "and the bytes are there to take");
}
