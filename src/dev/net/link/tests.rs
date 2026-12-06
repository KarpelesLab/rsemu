use super::*;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec;

#[test]
fn a_mac_round_trips_through_its_text_form() {
    let mac = MacAddr::parse("52:54:00:12:34:56").expect("six octets");
    assert_eq!(mac.octets(), [0x52, 0x54, 0x00, 0x12, 0x34, 0x56]);
    assert_eq!(mac.to_string(), "52:54:00:12:34:56");
    assert_eq!(MacAddr::parse("52-54-00-12-34-56").unwrap(), mac);
    assert!(mac.is_unicast());
    assert!(MacAddr::BROADCAST.is_broadcast());
    assert!(MacAddr::BROADCAST.is_multicast());
}

#[test]
fn a_mac_that_is_not_six_octets_is_rejected() {
    for bad in [
        "",
        "52:54:00:12:34",
        "52:54:00:12:34:56:78",
        "zz:54:00:12:34:56",
        "5:54:00:12:34:56",
    ] {
        assert!(MacAddr::parse(bad).is_err(), "`{bad}` should not parse");
    }
}

#[test]
fn frames_cross_in_both_directions_without_meeting() {
    let port = NetPort::new();
    assert!(port.deliver(b"inbound"));
    port.transmit(0, b"outbound");
    assert_eq!(port.receive(0).as_deref(), Some(&b"inbound"[..]));
    assert_eq!(port.receive(0), None);
    assert_eq!(port.drain(), vec![b"outbound".to_vec()]);
}

#[test]
fn a_frame_from_the_future_is_not_visible_yet() {
    let port = NetPort::new();
    port.deliver_at(100, b"later");
    assert_eq!(port.next_arrival(), Some(100));
    assert_eq!(port.receive(99), None, "99 is before 100");
    assert_eq!(port.receive(100).as_deref(), Some(&b"later"[..]));
    assert_eq!(port.next_arrival(), None);
}

#[test]
fn two_frames_at_one_tick_come_out_in_the_order_they_went_in() {
    // The whole reason the key is (tick, seq) and the map is a BTreeMap.
    let port = NetPort::new();
    for i in 0..8u8 {
        port.deliver_at(7, &[i]);
    }
    for i in 0..8u8 {
        assert_eq!(port.receive(7).as_deref(), Some(&[i][..]));
    }
}

#[test]
fn a_loopback_port_hands_a_transmission_back_after_its_latency() {
    let port = NetPort::loopback(10);
    port.transmit(100, b"hello");
    assert_eq!(port.next_arrival(), Some(110));
    assert_eq!(port.receive(109), None);
    assert_eq!(port.receive(110).as_deref(), Some(&b"hello"[..]));
    // And it still went out, so a test can see both halves.
    assert_eq!(port.drain(), vec![b"hello".to_vec()]);
}

#[test]
fn a_frame_reaches_the_port_through_the_record_seam() {
    // The conversion, in one test: the host posts a frame and nothing
    // happens until the machine drains the recorder at a round boundary.
    use crate::core::clock::GlobalTime;
    use crate::core::record::Recorder;

    let hosts = crate::core::hosts::HostObjects::new();
    let port = ports::open(&hosts, "net0").unwrap();
    let recorder = Recorder::recording();
    recorder
        .register(ports::channel("net0"), ports::sink(&port))
        .unwrap();

    recorder.post(&ports::channel("net0"), b"frame").unwrap();
    assert_eq!(port.pending_input(), 0, "posting delivers nothing");
    recorder.deliver(GlobalTime::from_nanos(1_000)).unwrap();
    assert_eq!(port.receive(0).as_deref(), Some(&b"frame"[..]));

    // And the recording carries it against that boundary, under the same
    // name the host-object table files the port under.
    let log = recorder.log();
    assert_eq!(log.len(), 1);
    assert_eq!(log.events()[0].channel.to_string(), "netdev:net0");
    assert_eq!(log.events()[0].payload, b"frame");
}

#[test]
fn a_rewind_drops_what_the_guest_has_not_taken() {
    // Without this the frames queued at the rewind target arrive twice:
    // once from the queue that survived and once from the log.
    let port = NetPort::new();
    port.deliver(b"queued");
    port.transmit(0, b"sent");
    port.drop_queued();
    assert_eq!(port.pending_input(), 0);
    assert_eq!(port.next_arrival(), None);
    assert_eq!(
        port.pending_output(),
        1,
        "what the guest already transmitted has left and is not rewound"
    );
}

#[test]
fn a_full_port_drops_rather_than_growing() {
    let port = NetPort::new();
    for i in 0..PORT_CAPACITY {
        assert!(port.deliver_at(i as u64, b"x"));
    }
    assert!(!port.deliver(b"one too many"));
    assert_eq!(port.dropped().0, 1);
    for _ in 0..PORT_CAPACITY + 4 {
        port.transmit(0, b"y");
    }
    assert_eq!(port.pending_output(), PORT_CAPACITY);
    assert_eq!(port.dropped().1, 4);
}

#[test]
fn the_carrier_and_the_address_are_part_of_the_seam() {
    let port = NetPort::new();
    assert!(port.link_up());
    port.set_link(false);
    assert!(!port.link_up());
    assert_eq!(port.mac(), MacAddr::ZERO);
    port.set_mac(MacAddr::parse("02:00:00:00:00:01").unwrap());
    assert_eq!(port.mac().to_string(), "02:00:00:00:00:01");
}

#[test]
fn a_name_reaches_the_same_port_from_both_ends() {
    let hosts = crate::core::hosts::HostObjects::new();
    let device_end: Arc<dyn NetLink> = ports::open(&hosts, "net0").unwrap();
    let host_end = ports::open(&hosts, "net0").unwrap();
    host_end.deliver(b"frame");
    assert_eq!(device_end.receive(0).as_deref(), Some(&b"frame"[..]));
    device_end.transmit(0, b"reply");
    assert_eq!(host_end.drain(), vec![b"reply".to_vec()]);
    assert_eq!(ports::names(&hosts), ["net0"]);
    assert!(ports::close(&hosts, "net0"));
    assert!(ports::get(&hosts, "net0").unwrap().is_none());
}

#[test]
fn two_builds_with_one_port_name_are_two_ports() {
    let left = crate::core::hosts::HostObjects::new();
    let right = crate::core::hosts::HostObjects::new();
    let a = ports::open(&left, "net0").unwrap();
    let b = ports::open(&right, "net0").unwrap();
    assert!(!Arc::ptr_eq(&a, &b));
    a.deliver(b"only mine");
    assert_eq!(b.pending_input(), 0);
}

#[test]
fn the_multicast_hash_is_a_function_of_the_address() {
    // The data sheet publishes no worked example, so what is asserted is
    // that the function is one: in range, stable, and discriminating.
    for mac in [
        MacAddr::BROADCAST,
        MacAddr::parse("01:00:5e:00:00:01").unwrap(),
        MacAddr::parse("33:33:00:00:00:01").unwrap(),
    ] {
        assert!(mac.multicast_hash() < 64);
    }
    assert_ne!(
        MacAddr::parse("01:00:5e:00:00:01")
            .unwrap()
            .multicast_hash(),
        MacAddr::parse("01:00:5e:00:00:02")
            .unwrap()
            .multicast_hash(),
    );
}
