use super::*;
use crate::bus::uart::UartLink;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

/// A module on end `b`, and the host's end `a`.
fn linked() -> (Gm65, Arc<LinkEnd>, Arc<UartLink>) {
    let link = Arc::new(UartLink::new());
    let mut m = Gm65::with_line(
        Arc::new(Scanner::new()),
        link.end(Side::B) as Arc<dyn CharDevice>,
    );
    m.link = Some(link.end(Side::B));
    (m, link.end(Side::A), link)
}

fn talk(m: &Gm65, host: &LinkEnd, bytes: &[u8]) -> Vec<u8> {
    assert_eq!(host.write(bytes), bytes.len());
    m.pump();
    let mut out = alloc::vec![0u8; LINK_READ];
    let n = host.read(&mut out);
    out.truncate(n);
    out
}

const LINK_READ: usize = 4096;

#[test]
fn the_crc_matches_the_manuals_frames() {
    assert_eq!(crc(&[0x00, 0x01, 0x00]), 0x3331);
    // §8: the read of 000Ah, and the save.
    assert_eq!(
        command(0x07, 0x000a, &[0x01]),
        [0x7e, 0x00, 0x07, 0x01, 0x00, 0x0a, 0x01, 0xee, 0x8a]
    );
    assert_eq!(
        command(0x09, 0x0000, &[0x00]),
        [0x7e, 0x00, 0x09, 0x01, 0x00, 0x00, 0x00, 0xde, 0xc8]
    );
    assert_eq!(
        command(0x08, 0x002a, &[0x39, 0x01]),
        [0x7e, 0x00, 0x08, 0x02, 0x00, 0x2a, 0x39, 0x01, 0xa7, 0xea]
    );
}

#[test]
fn zones_read_and_write_and_a_bad_crc_is_not_answered() {
    let (m, host, _link) = linked();
    // Specter's probe: read 000Dh with AB CD in place of the CRC.
    let got = talk(
        &m,
        &host,
        &[0x7e, 0, 0x07, 0x01, 0x00, 0x0d, 0x01, 0xab, 0xcd],
    );
    assert_eq!(got, answer(&[0x00]));
    assert_eq!(&got[..4], [0x02, 0x00, 0x00, 0x01]);
    // Settings: command mode, read back.
    assert_eq!(talk(&m, &host, &command(0x08, 0, &[0xd1])), SUCCESS);
    assert_eq!(talk(&m, &host, &command(0x07, 0, &[1])), answer(&[0xd1]));
    // Two bytes at once: the baud divisor, 9600 then 115200.
    assert_eq!(
        talk(&m, &host, &command(0x07, 0x2a, &[2])),
        answer(&[0x39, 0x01])
    );
    assert_eq!(
        talk(
            &m,
            &host,
            &[0x7e, 0, 0x08, 0x02, 0x00, 0x2a, 0x1a, 0x00, 0xab, 0xcd]
        ),
        SUCCESS
    );
    assert_eq!(m.scanner.zone(zone::BAUD), 0x1a);
    // A wrong CRC, and garbage before a frame.
    let mut bad = command(0x08, 0, &[0x00]);
    bad[8] ^= 1;
    assert!(talk(&m, &host, &bad).is_empty());
    assert_eq!(m.scanner.zone(zone::SETTINGS), 0xd1);
    let mut noisy = alloc::vec![0x13, 0x7e, 0x7e];
    noisy.extend(command(0x07, zone::VERSION.into(), &[1]));
    assert_eq!(talk(&m, &host, &noisy), answer(&[DEFAULT_VERSION]));
    // A frame split across two pumps.
    let frame = command(0x07, 0x3f, &[1]);
    assert!(talk(&m, &host, &frame[..5]).is_empty());
    assert_eq!(talk(&m, &host, &frame[5..]), answer(&[0x01]));
}

#[test]
fn continuous_mode_sends_each_code_with_a_cr() {
    let (m, host, _link) = linked();
    let sink = codes::sink(&m.scanner);
    sink.deliver(b"UR:CRYPTO-PSBT/1-2/LPADAO");
    sink.deliver(b"UR:CRYPTO-PSBT/2-2/LPAOAO");
    assert_eq!(
        talk(&m, &host, &[]),
        b"UR:CRYPTO-PSBT/1-2/LPADAO\rUR:CRYPTO-PSBT/2-2/LPAOAO\r"
    );
    assert_eq!(m.scanner.reads(), 2);
    // CR LF, a prefix and a suffix.
    talk(&m, &host, &command(0x08, 0x60, &[0x2b]));
    talk(
        &m,
        &host,
        &command(
            0x08,
            0x62,
            &[0x11, b'<', 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, b'>'],
        ),
    );
    m.scanner.show(b"x");
    assert_eq!(talk(&m, &host, &[]), b"<x>\r\n");
}

#[test]
fn command_mode_reads_one_code_per_trigger_after_the_ack() {
    let (m, host, _link) = linked();
    assert_eq!(talk(&m, &host, &command(0x08, 0, &[0xd1])), SUCCESS);
    m.scanner.show(b"first");
    m.scanner.show(b"second");
    assert!(talk(&m, &host, &[]).is_empty(), "no trigger, no read");
    let trigger = [0x7e, 0, 0x08, 0x01, 0x00, 0x02, 0x01, 0xab, 0xcd];
    let mut want = SUCCESS.to_vec();
    want.extend(b"first\r");
    assert_eq!(talk(&m, &host, &trigger), want);
    assert_eq!(m.scanner.zone(zone::SCAN), 0, "the read is over");
    assert_eq!(m.scanner.waiting(), 1);
    // A trigger with nothing in view waits for a code.
    let mut want = SUCCESS.to_vec();
    want.extend(b"second\r");
    assert_eq!(talk(&m, &host, &trigger), want);
    assert_eq!(talk(&m, &host, &trigger), SUCCESS);
    m.scanner.show(b"third");
    assert_eq!(talk(&m, &host, &[]), b"third\r");
}

#[test]
fn manual_mode_reads_while_trig_is_held_low_once_per_press() {
    let (m, host, _link) = linked();
    talk(&m, &host, &command(0x08, 0, &[0xd4]));
    let pin = m.sink(TRIG_PIN, &[]).expect("trig");
    m.scanner.show(b"a");
    m.scanner.show(b"b");
    assert!(talk(&m, &host, &[]).is_empty());
    pin.sink.set_level(WireId::NONE, 0, Level::Low);
    assert_eq!(talk(&m, &host, &[]), b"a\r");
    assert!(talk(&m, &host, &[]).is_empty(), "one per press");
    pin.sink.set_level(WireId::NONE, 0, Level::High);
    pin.sink.set_level(WireId::NONE, 0, Level::Low);
    assert_eq!(talk(&m, &host, &[]), b"b\r");
}

#[test]
fn settings_survive_a_power_cycle_only_once_saved() {
    let (m, host, _link) = linked();
    talk(&m, &host, &command(0x08, 0, &[0xd1]));
    m.reset(ResetKind::Cold);
    assert_eq!(m.scanner.zone(zone::SETTINGS), 0xd6);
    talk(&m, &host, &command(0x08, 0, &[0xd1]));
    assert_eq!(talk(&m, &host, &command(0x09, 0, &[0])), SUCCESS);
    m.reset(ResetKind::Cold);
    assert_eq!(m.scanner.zone(zone::SETTINGS), 0xd1);
    // Factory defaults through 00D9h.
    talk(&m, &host, &command(0x08, 0xd9, &[0x50]));
    assert_eq!(m.scanner.zone(zone::SETTINGS), 0xd6);
    // USB keyboard: the code goes nowhere on the serial line.
    talk(&m, &host, &command(0x08, 0x0d, &[0x01]));
    m.scanner.show(b"lost");
    assert!(talk(&m, &host, &[]).is_empty());
    assert_eq!(m.scanner.reads(), 1);
}

fn save(m: &Gm65) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("qr", CLASS.name).unwrap();
    let mut wr = StateWriter::new(shape);
    {
        let mut chunk = wr.chunk("qr", CLASS.name, CLASS.version).unwrap();
        m.save(&mut chunk).unwrap();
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
fn a_snapshot_round_trips_with_codes_and_bytes_in_flight() {
    let (m, host, _link) = linked();
    talk(&m, &host, &command(0x08, 0, &[0xd1]));
    m.scanner.show(b"waiting");
    let half = command(0x07, 0, &[1]);
    talk(&m, &host, &half[..3]);
    host.write(&half[3..]);
    let bytes = save(&m);

    let (back, host2, _link2) = linked();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("qr", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let restored = back.scanner.state.lock().clone();
    assert_eq!(restored, *m.scanner.state.lock());
    assert_eq!(hash(&save(&back)), hash(&bytes));
    // The rest of the frame was on the wire, and comes with it.
    assert_eq!(talk(&back, &host2, &[]), answer(&[0xd1]));
    assert_eq!(back.scanner.waiting(), 1);
}

#[cfg(feature = "dev-stm32")]
#[test]
fn a_psbt_qr_scanned_through_an_stm32_usart() {
    use crate::core::clock::GlobalTime;
    use crate::core::space::{AddressSpace, MemAttrs};
    use crate::core::value::Width;
    use crate::dev::stm32::usart::{Usart, Variant};

    // USART on end a, the scanner on end b, as `link = "qr"` wires them.
    let hosts = crate::core::hosts::HostObjects::new();
    let link = links::open(&hosts, "qr").unwrap();
    let usart = Usart::on_link(link.end(Side::A), "link:qr".to_string(), Variant::F4, false);
    let scanner = codes::open(&hosts, "scanner").unwrap();
    let mut gm65 = Gm65::with_line(Arc::clone(&scanner), link.end(Side::B));
    gm65.link = Some(link.end(Side::B));
    let space = AddressSpace::new("mem", 32);
    space
        .topology()
        .map(Device::region(&usart, "").unwrap(), 0)
        .unwrap();
    let (sr, dr, cr1) = (0x00, 0x04, 0x0c);
    let rd = |a: u64| {
        space
            .read(a, Width::U32, MemAttrs::DEFAULT)
            .ok()
            .unwrap_or(0)
    };
    let wr = |a: u64, v: u64| {
        let _ = space.write(a, Width::U32, v, MemAttrs::DEFAULT);
    };
    let tick = || {
        Device::run(
            &usart,
            Budget {
                until: GlobalTime::ZERO,
                ticks: 1,
            },
        );
        gm65.run(Budget {
            until: GlobalTime::ZERO,
            ticks: 1,
        });
    };
    wr(cr1, (1 << 13) | (1 << 3) | (1 << 2));
    let send = |bytes: &[u8]| {
        for &b in bytes {
            while rd(sr) & (1 << 7) == 0 {
                tick();
            }
            wr(dr, u64::from(b));
            tick();
        }
    };
    let receive = |until: u8| {
        let mut got = Vec::new();
        for _ in 0..10_000 {
            tick();
            if rd(sr) & (1 << 5) != 0 {
                let b = rd(dr) as u8;
                got.push(b);
                if b == until {
                    break;
                }
            }
        }
        got
    };

    // Command mode, as Specter sets it, then a trigger.
    send(&command(0x08, 0, &[0xd1]));
    assert_eq!(receive(0x31), SUCCESS);
    // The host shows a PSBT QR through the record/replay sink.
    let psbt = b"cHNidP8BAHECAAAAAfIG2Rk2ddp3+N1D1k5VSQBVeGr7WfzJ5D28Z+1MrJyJAAAAAAD9////";
    codes::sink(&scanner).deliver(psbt);
    send(&[0x7e, 0, 0x08, 0x01, 0x00, 0x02, 0x01, 0xab, 0xcd]);
    let mut want = SUCCESS.to_vec();
    want.extend_from_slice(psbt);
    want.push(b'\r');
    assert_eq!(receive(b'\r'), want);
    assert_eq!(scanner.reads(), 1);
}
