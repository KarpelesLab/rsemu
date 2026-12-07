use super::*;
use crate::bus::uart::UartLink;

fn peer() -> (Psc, Arc<crate::bus::uart::LinkEnd>) {
    let link = Arc::new(UartLink::new());
    let host = link.end(Side::A);
    let psc = Psc::with_line(link.end(Side::B), None, 0x42, 40, [1, 2, 3, 4, 5]);
    (psc, host)
}

fn exchange(psc: &Psc, host: &crate::bus::uart::LinkEnd, bytes: &[u8]) -> Vec<u8> {
    host.write(bytes);
    psc.pump();
    let mut out = Vec::new();
    let mut buf = [0u8; 64];
    loop {
        let n = host.read(&mut buf);
        if n == 0 {
            break;
        }
        out.extend_from_slice(&buf[..n]);
    }
    out
}

#[test]
fn the_sync_frame_is_acknowledged() {
    let (psc, host) = peer();
    assert_eq!(exchange(&psc, &host, &[0x0f, 0, 1, 0, 1]), [1, 6, 0, 6]);
}

#[test]
fn verg_is_acknowledged_then_answered_with_the_version() {
    let (psc, host) = peer();
    let reply = exchange(&psc, &host, &frame(VERG, &[]));
    assert_eq!(reply, [1, 6, 0, 6, 1, 0xaa, 1, 0x42, 0xaa + 1 + 0x42]);
}

#[test]
fn start_reports_the_ports_at_the_end_of_stat() {
    let (psc, host) = peer();
    let reply = exchange(&psc, &host, &frame(START, &[]));
    assert_eq!(&reply[4..7], &[1, STAT, 10]);
    assert_eq!(&reply[12..17], &[1, 2, 3, 4, 5]);
}

#[test]
fn a_frame_split_across_reads_is_reassembled() {
    let (psc, host) = peer();
    let f = frame(PORTR, &[]);
    assert!(exchange(&psc, &host, &f[..2]).is_empty());
    let reply = exchange(&psc, &host, &f[2..]);
    assert_eq!(&reply[4..12], &[1, PORTD, 5, 1, 2, 3, 4, 5]);
}

#[test]
fn a_bad_checksum_is_refused() {
    let (psc, host) = peer();
    let mut f = frame(PORTR, &[]);
    *f.last_mut().unwrap() ^= 0xff;
    assert_eq!(exchange(&psc, &host, &f), [1, NAK, 1, 0, NAK + 1]);
}

#[test]
fn portw_writes_the_output_image() {
    let (psc, host) = peer();
    let reply = exchange(
        &psc,
        &host,
        &frame(PORTW, &[0xff, 0, 0, 0, 0, 0x0f, 0, 0, 0, 0]),
    );
    assert_eq!(reply, [1, 6, 0, 6]);
    assert_eq!(psc.outputs(), [0x0f, 0, 0, 0, 0]);
}

#[test]
fn after_start_stat_arrives_every_cycle_until_the_next_sync() {
    let (psc, host) = peer();
    let drain = |host: &crate::bus::uart::LinkEnd| {
        let mut buf = [0u8; 64];
        let mut out = Vec::new();
        loop {
            let n = host.read(&mut buf);
            if n == 0 {
                break out;
            }
            out.extend_from_slice(&buf[..n]);
        }
    };
    psc.advance(1000);
    assert!(drain(&host).is_empty(), "nothing before START");
    exchange(&psc, &host, &frame(START, &[]));
    psc.advance(DEFAULT_CYCLE - 1);
    assert!(drain(&host).is_empty());
    psc.advance(1);
    assert_eq!(drain(&host), stat(&[1, 2, 3, 4, 5]));
    exchange(&psc, &host, &[0x0f, 0, 1, 0, 1]);
    psc.advance(10 * DEFAULT_CYCLE);
    assert!(drain(&host).is_empty(), "a sync stops the notices");
}

#[test]
fn a_snapshot_round_trips() {
    use crate::core::state::{StateReader, StateWriter};
    let (psc, host) = peer();
    exchange(&psc, &host, &frame(START, &[]));
    psc.advance(42);
    let save = |p: &Psc| {
        let mut shape = crate::core::state::MachineShape::new();
        shape.add_device("psc", CLASS.name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("psc", CLASS.name, CLASS.version).unwrap();
            p.save(&mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    };
    let bytes = save(&psc);
    let (back, _host) = peer();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load(
            "psc",
            CLASS.name,
            CLASS.version,
            &crate::core::state::Migrations::new(),
        )
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let want = psc.state.lock().clone();
    assert_eq!(*back.state.lock(), want);
    assert_eq!(save(&back), bytes);
}

/// A peer built the way the machine file builds one: on end `b` of a
/// named link, which is what makes it carry that link's bytes.
fn linked() -> (Psc, Arc<UartLink>) {
    let hosts = Arc::new(crate::core::hosts::HostObjects::new());
    let props = Props::new()
        .with("link", crate::core::props::Value::Str(String::from("psc")))
        .with_hosts(Arc::clone(&hosts));
    let psc = Psc::new(&props).expect("a peer");
    let link = links::open(&hosts, "psc").expect("the link it attached to");
    (psc, link)
}

fn chunk_of(p: &Psc) -> Vec<u8> {
    let mut shape = crate::core::state::MachineShape::new();
    shape.add_device("psc", CLASS.name).unwrap();
    let mut w = crate::core::state::StateWriter::new(shape);
    {
        let mut chunk = w.chunk("psc", CLASS.name, CLASS.version).unwrap();
        p.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn bytes_the_soc_has_sent_and_the_peer_has_not_read_survive_a_snapshot() {
    use crate::core::state::StateReader;

    // A frame is on the wire and the peer has not had its run slice. The
    // link is not a device and a restored machine has a fresh one, so the
    // frame used to vanish — and the SoC, which had already sent it, went
    // on waiting for an answer to nothing.
    let (psc, link) = linked();
    let request = frame(START, &[]);
    assert_eq!(link.end(Side::A).write(&request), request.len());
    let bytes = chunk_of(&psc);

    let (back, fresh) = linked();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load(
            "psc",
            CLASS.name,
            CLASS.version,
            &crate::core::state::Migrations::new(),
        )
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    assert_eq!(
        fresh.in_flight(Side::B),
        request,
        "the frame in flight was not restored"
    );
    assert_eq!(chunk_of(&back), bytes, "identical state bytes");

    // The restored peer answers it, as the saved one was about to.
    back.pump();
    assert!(
        !fresh.in_flight(Side::A).is_empty(),
        "the restored peer never answered the frame"
    );
}

#[test]
fn a_v2_chunk_loads_with_an_idle_line() {
    use crate::core::state::{StateReader, StateWriter};

    let (psc, link) = linked();
    link.end(Side::A).write(b"lost");
    let v3 = chunk_of(&psc);
    let reader = StateReader::new(&v3).unwrap();
    let (class, version, data) = reader.load_raw("psc").unwrap();
    assert_eq!(version, 3, "this test knows how to undo v3");
    // v2 is v3 without the in-flight sequence: its length and four bytes.
    let mut w = StateWriter::new(reader.shape().clone());
    w.raw_chunk("psc", class, 2, &data[..data.len() - 12])
        .unwrap();
    let v2 = w.to_vec().unwrap();

    let (back, fresh) = linked();
    let reader = StateReader::new(&v2).unwrap();
    let chunk = reader
        .load("psc", CLASS.name, CLASS.version, &{
            let mut m = crate::core::state::Migrations::new();
            crate::dev::navi::psc::migrations(&mut m).expect("the component's migrations");
            m
        })
        .unwrap();
    assert!(chunk.migrated(), "the chain ran");
    back.load(&mut chunk.reader()).unwrap();
    assert!(fresh.in_flight(Side::B).is_empty());
    let want = psc.state.lock().clone();
    assert_eq!(*back.state.lock(), want);
}

#[test]
fn a_rising_reset_request_resets_the_machine_once() {
    let (psc, _host) = peer();
    let machine = Arc::new(MachineReset::default());
    *psc.reset.machine.lock() = Some(Arc::clone(&machine));
    let pin = psc.sink(RESET_REQ_PIN, &[]).unwrap().sink;
    pin.set_level(WireId(0), 0, Level::Low);
    assert_eq!(machine.take(), None, "low is quiet");
    pin.set_level(WireId(0), 0, Level::High);
    assert_eq!(
        machine.take(),
        Some(ResetKind::Warm),
        "the rising edge asks"
    );
    pin.set_level(WireId(0), 0, Level::High);
    assert_eq!(machine.take(), None, "holding it high asks once");
}
