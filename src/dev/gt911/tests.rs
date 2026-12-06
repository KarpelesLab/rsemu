//! `goodix.gt911`, register by register and report by report.

use super::*;
use crate::core::hosts::HostObjects;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::AtomicU32;
use crate::core::wire::{Wire, WireSink};
use alloc::vec::Vec;

/// A 1 kHz domain: a tick is a millisecond, the factory period ten.
fn dev() -> Gt911 {
    Gt911::new(&Props::new().with("clock-hz", 1000u64)).expect("defaults")
}

const PERIOD: u64 = 10;

fn write(d: &Gt911, reg: u16, bytes: &[u8]) {
    let t = d.panel();
    assert_eq!(t.address(Address::Seven(0x5d), Direction::Write), Ack::Ack);
    let [hi, lo] = reg.to_be_bytes();
    t.write(hi);
    t.write(lo);
    for b in bytes {
        t.write(*b);
    }
    t.stop();
}

fn read(d: &Gt911, reg: u16, n: usize) -> Vec<u8> {
    let t = d.panel();
    t.address(Address::Seven(0x5d), Direction::Write);
    let [hi, lo] = reg.to_be_bytes();
    t.write(hi);
    t.write(lo);
    t.address(Address::Seven(0x5d), Direction::Read);
    let mut out = Vec::new();
    for i in 0..n {
        out.push(t.read());
        t.read_ack(if i + 1 == n { Ack::Nack } else { Ack::Ack });
    }
    t.stop();
    out
}

/// Counts falling edges on `int` and remembers the level.
#[derive(Debug, Default)]
struct Edges {
    falls: AtomicU32,
    level: Mutex<Option<Level>>,
}

impl WireSink for Edges {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        let mut last = self.level.lock();
        if *last == Some(Level::High) && level == Level::Low {
            self.falls.fetch_add(1, Ordering::Relaxed);
        }
        *last = Some(level);
    }
}

fn watch(d: &Gt911) -> Arc<Edges> {
    let edges = Arc::new(Edges::default());
    let id = WireId(1);
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&edges) as Arc<dyn WireSink>, 0)
        .build_shared();
    d.connect(INT_PIN, WireSource::new(wire, id)).unwrap();
    d.announce(INT_PIN);
    edges
}

#[test]
fn the_identity_and_factory_configuration_read_back() {
    let d = Gt911::new(
        &Props::new()
            .with("width", 320u64)
            .with("height", 480u64)
            .with("firmware-version", 0x1234u64)
            .with("vendor-id", 3u64),
    )
    .unwrap();
    assert_eq!(
        read(&d, 0x8140, 11),
        [b'9', b'1', b'1', 0, 0x34, 0x12, 0x40, 0x01, 0xe0, 0x01, 3],
        "product ID, firmware version, resolution, vendor"
    );
    let block = read(&d, reg::CONFIG_VERSION, CONFIG_LEN);
    assert_eq!(&block[..7], &[b'A', 0x40, 0x01, 0xe0, 0x01, 5, 0x01]);
    let sum = block[..CONFIG_LEN - 1]
        .iter()
        .fold(0u8, |a, b| a.wrapping_add(*b));
    assert_eq!(sum, 0, "the checksum makes 0x8047..0x80FF sum to zero");
    assert_eq!(read(&d, reg::STATUS, 1), [0], "nothing to read");
    assert_eq!(
        d.panel().address(Address::Seven(0x14), Direction::Write),
        Ack::Nack
    );
    // Read-only registers do not take a write.
    write(&d, 0x8140, b"X");
    assert_eq!(read(&d, 0x8140, 1), [b'9']);
}

#[test]
fn a_tap_reports_a_point_then_none_once_the_host_clears_the_status() {
    let d = dev();
    d.panel().press(100, 200);
    d.advance_to(PERIOD);
    let block = read(&d, reg::STATUS, 9);
    assert_eq!(block[0], 0x81, "buffer ready, one point");
    assert_eq!(block[1], 0, "track id 0");
    assert_eq!(u16::from_le_bytes([block[2], block[3]]), 100);
    assert_eq!(u16::from_le_bytes([block[4], block[5]]), 200);
    assert_eq!(u16::from_le_bytes([block[6], block[7]]), 0x20, "size");

    // Not cleared: the next scan leaves the report alone.
    d.panel().set(0, true, 150, 250);
    d.advance_to(2 * PERIOD);
    assert_eq!(read(&d, 0x8150, 2), [100, 0], "the old report stands");
    write(&d, reg::STATUS, &[0]);
    d.advance_to(3 * PERIOD);
    assert_eq!(read(&d, reg::STATUS, 3), [0x81, 0, 150]);

    d.panel().release();
    write(&d, reg::STATUS, &[0]);
    d.advance_to(4 * PERIOD);
    assert_eq!(
        read(&d, reg::STATUS, 1),
        [0x80],
        "ready, no points: the lift"
    );
    write(&d, reg::STATUS, &[0]);
    d.advance_to(20 * PERIOD);
    assert_eq!(read(&d, reg::STATUS, 1), [0]);
    assert_eq!(d.next_event_tick(), None, "idle");
}

#[test]
fn two_fingers_are_two_points_in_track_id_order() {
    let d = dev();
    d.panel().set(3, true, 30, 40);
    d.panel().set(1, true, 10, 20);
    d.advance_to(PERIOD);
    let block = read(&d, reg::STATUS, 17);
    assert_eq!(block[0], 0x82);
    assert_eq!((block[1], block[2]), (1, 10));
    assert_eq!((block[9], block[10]), (3, 30));
}

#[test]
fn falling_edge_int_pulses_once_per_scan() {
    let d = dev();
    let edges = watch(&d);
    assert_eq!(*edges.level.lock(), Some(Level::High), "idles high");
    d.panel().press(1, 1);
    for n in 1..=4 {
        d.advance_to(n * PERIOD);
        write(&d, reg::STATUS, &[0]);
    }
    assert_eq!(edges.falls.load(Ordering::Relaxed), 4, "one pulse a report");
    d.advance_to(5 * PERIOD - 1);
    assert_eq!(d.panel().int_level(), Level::High, "the pulse ended");
}

#[test]
fn a_committed_configuration_changes_the_period_and_the_int_mechanism() {
    let d = dev();
    let mut block: Vec<u8> = read(&d, reg::CONFIG_VERSION, CONFIG_LEN - 2);
    // Refresh_Rate 0: 5 ms; Module_Switch1 = 10, low level.
    block[usize::from(reg::REFRESH_RATE - reg::CONFIG_VERSION)] = 0;
    block[usize::from(reg::MODULE_SWITCH1 - reg::CONFIG_VERSION)] = 0b10;
    let sum = block.iter().fold(0u8, |a, b| a.wrapping_add(*b));
    // A wrong checksum is refused and the registers fall back.
    write(&d, reg::CONFIG_VERSION, &block);
    write(&d, reg::CONFIG_CHKSUM, &[sum, 1]);
    assert_eq!(
        read(&d, reg::MODULE_SWITCH1, 1),
        [0x01],
        "a bad checksum puts the registers back"
    );
    write(&d, reg::CONFIG_VERSION, &block);
    write(&d, reg::CONFIG_CHKSUM, &[sum.wrapping_neg(), 1]);
    assert_eq!(read(&d, reg::MODULE_SWITCH1, 1), [0b10]);

    d.panel().press(1, 1);
    d.advance_to(5);
    assert_eq!(read(&d, reg::STATUS, 1), [0x81], "a 5 ms period");
    assert_eq!(
        d.panel().int_level(),
        Level::Low,
        "low while the buffer is set"
    );
    write(&d, reg::STATUS, &[0]);
    assert_eq!(
        d.panel().int_level(),
        Level::High,
        "high once it is cleared"
    );
}

#[test]
fn screen_off_stops_reporting() {
    let d = dev();
    write(&d, reg::COMMAND, &[5]);
    d.panel().press(1, 1);
    d.advance_to(10 * PERIOD);
    assert_eq!(read(&d, reg::STATUS, 1), [0]);
    Device::reset(&d, ResetKind::Warm);
    d.advance_to(11 * PERIOD);
    assert_eq!(read(&d, reg::STATUS, 1), [0x81], "a reset wakes it");
}

#[test]
fn a_recorded_movement_reaches_the_panel_by_name() {
    let hosts = HostObjects::new();
    let panel = touch::open(&hosts, "touch").unwrap();
    let sink = touch::sink(&panel);
    sink.deliver(&touch::movement(2, true, 7, 9));
    assert_eq!(panel.contact(2), Some((7, 9)));
    sink.deliver(&touch::movement(2, false, 0, 0));
    assert_eq!(panel.contact(2), None);
    assert_eq!(touch::channel("touch").to_string(), "gt911-touch:touch");
}

#[test]
fn a_snapshot_round_trips_mid_report() {
    let saved = dev();
    saved.panel().press(42, 43);
    saved.advance_to(PERIOD + 1);
    write(&saved, 0x8040, &[0xaa]);
    let mut shape = MachineShape::new();
    shape.add_device("tp", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("tp", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = dev();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("tp", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    let held = saved.panel().state.lock().clone();
    assert_eq!(held, *restored.panel().state.lock());
    assert_eq!(read(&restored, reg::STATUS, 3), [0x81, 0, 42]);
    assert_eq!(restored.next_event_tick(), saved.next_event_tick());
}

#[test]
fn a_debug_peek_moves_nothing() {
    let d = dev();
    write(&d, 0x8140, &[]);
    assert_eq!(d.panel().peek(), b'9');
    assert_eq!(d.panel().peek(), b'9', "the pointer stays");
    assert_eq!(d.panel().register(0x8141), b'1');
}
