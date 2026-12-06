//! `hynitron.cst3xx`, register by register and report by report.

use super::*;
use crate::core::hosts::HostObjects;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::AtomicU32;
use crate::core::wire::{Wire, WireSink};
use alloc::vec::Vec;

/// A 1 kHz domain: a tick is a millisecond, the default period ten.
fn dev() -> Cst3xx {
    Cst3xx::new(&Props::new().with("clock-hz", 1000u64)).expect("defaults")
}

const PERIOD: u64 = 10;
const ADDR: Address = Address::Seven(0x1a);

/// A write of the two address bytes and then `bytes`.
fn write(d: &Cst3xx, reg: u16, bytes: &[u8]) {
    let t = d.panel();
    assert_eq!(t.address(ADDR, Direction::Write), Ack::Ack);
    let [hi, lo] = reg.to_be_bytes();
    t.write(hi);
    t.write(lo);
    for b in bytes {
        t.write(*b);
    }
    t.stop();
}

/// A mode command: the address alone.
fn command(d: &Cst3xx, code: u8) {
    write(d, 0xd100 | u16::from(code), &[]);
}

fn read(d: &Cst3xx, reg: u16, n: usize) -> Vec<u8> {
    let t = d.panel();
    t.address(ADDR, Direction::Write);
    let [hi, lo] = reg.to_be_bytes();
    t.write(hi);
    t.write(lo);
    t.address(ADDR, Direction::Read);
    let mut out = Vec::new();
    for i in 0..n {
        out.push(t.read());
        t.read_ack(if i + 1 == n { Ack::Nack } else { Ack::Ack });
    }
    t.stop();
    out
}

/// Decode a finger record: (id, status, x, y, pressure).
fn record(b: &[u8]) -> (u8, u8, u16, u16, u8) {
    (
        b[0] >> 4,
        b[0] & 0x0f,
        (u16::from(b[1]) << 4) | u16::from(b[3] >> 4),
        (u16::from(b[2]) << 4) | u16::from(b[3] & 0x0f),
        b[4],
    )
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

fn watch(d: &Cst3xx) -> Arc<Edges> {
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
fn an_idle_report_has_no_fingers_and_the_check_byte() {
    let d = dev();
    assert_eq!(read(&d, reg::REPORT, 7), [0, 0, 0, 0, 0, 0, 0xab]);
    assert_eq!(
        d.panel().address(Address::Seven(0x5d), Direction::Write),
        Ack::Nack
    );
}

#[test]
fn the_version_registers_read_back_in_debug_info_mode() {
    let d = Cst3xx::new(
        &Props::new()
            .with("width", 320u64)
            .with("height", 480u64)
            .with("tx-channels", 9u64)
            .with("rx-channels", 15u64)
            .with("ic-type", 0x1234u64)
            .with("project-id", 0x5678u64)
            .with("firmware-version", 0x0102_0304u64)
            .with("firmware-checksum", 0xdead_beefu64),
    )
    .unwrap();
    assert_eq!(read(&d, reg::CHANNELS, 4), [0; 4], "not in normal mode");
    command(&d, cmd::DEBUG_INFO);
    assert_eq!(read(&d, reg::CHANNELS, 4), [9, 0, 15, 0], "TX, -, RX, keys");
    assert_eq!(read(&d, reg::RESOLUTION, 4), [0x40, 0x01, 0xe0, 0x01]);
    assert_eq!(read(&d, reg::BOOT, 4), [0, 0, 0xca, 0xca]);
    assert_eq!(read(&d, reg::CHIP, 4), [0x78, 0x56, 0x34, 0x12]);
    assert_eq!(
        read(&d, reg::FIRMWARE, 8),
        [4, 3, 2, 1, 0xef, 0xbe, 0xad, 0xde]
    );
    assert_eq!(
        read(&d, reg::REPORT, 7),
        [0; 7],
        "no report outside normal mode"
    );
    command(&d, cmd::NORMAL);
    assert_eq!(read(&d, reg::CHIP, 4), [0; 4]);
    assert_eq!(read(&d, reg::CHECK, 1), [0xab]);
}

#[test]
fn a_tap_reports_a_touch_then_a_lift_then_nothing() {
    let d = dev();
    d.panel().press(0x123, 0x2ab);
    d.advance_to(PERIOD);
    let b = read(&d, reg::REPORT, 7);
    assert_eq!(record(&b), (0, 0x06, 0x123, 0x2ab, 0x20));
    assert_eq!(&b[5..], &[1, 0xab], "one finger, the check byte");

    d.panel().set(0, true, 150, 250);
    d.advance_to(2 * PERIOD);
    assert_eq!(record(&read(&d, reg::REPORT, 5)), (0, 0x06, 150, 250, 0x20));

    d.panel().release();
    d.advance_to(3 * PERIOD);
    let b = read(&d, reg::REPORT, 7);
    assert_eq!(
        record(&b),
        (0, 0x00, 150, 250, 0),
        "the lift, where it left"
    );
    assert_eq!(b[5], 1);
    d.advance_to(4 * PERIOD);
    assert_eq!(read(&d, reg::REPORT, 7), [0, 0, 0, 0, 0, 0, 0xab], "empty");
    assert_eq!(d.next_event_tick(), None, "idle");
}

#[test]
fn a_tap_shorter_than_a_period_is_still_reported() {
    let d = dev();
    d.panel().press(5, 6);
    d.panel().release();
    d.advance_to(PERIOD);
    assert_eq!(record(&read(&d, reg::REPORT, 5)).1, 0x06);
    d.advance_to(2 * PERIOD);
    assert_eq!(record(&read(&d, reg::REPORT, 5)).1, 0x00);
}

#[test]
fn two_fingers_are_two_records_in_id_order() {
    let d = dev();
    d.panel().set(3, true, 30, 40);
    d.panel().set(1, true, 10, 20);
    d.advance_to(PERIOD);
    let b = read(&d, reg::REPORT, 12);
    assert_eq!(b[5], 2);
    assert_eq!(record(&b[0..5]), (1, 0x06, 10, 20, 0x20));
    assert_eq!(record(&b[7..12]), (3, 0x06, 30, 40, 0x20));
}

#[test]
fn falling_edge_irq_pulses_once_per_report() {
    let d = dev();
    let edges = watch(&d);
    assert_eq!(*edges.level.lock(), Some(Level::High), "idles high");
    d.panel().press(1, 1);
    for n in 1..=4 {
        d.advance_to(n * PERIOD);
    }
    assert_eq!(edges.falls.load(Ordering::Relaxed), 4, "one pulse a report");
    d.advance_to(5 * PERIOD - 1);
    assert_eq!(d.panel().int_level(), Level::High, "the pulse ended");
    d.panel().release();
    d.advance_to(20 * PERIOD);
    assert_eq!(
        edges.falls.load(Ordering::Relaxed),
        5,
        "and one for the lift; the empty report is silent"
    );
}

#[test]
fn rising_edge_irq_idles_low() {
    let d = Cst3xx::new(
        &Props::new()
            .with("clock-hz", 1000u64)
            .with("int-rising", true),
    )
    .unwrap();
    assert_eq!(d.panel().int_level(), Level::Low);
    d.panel().press(1, 1);
    d.advance_to(PERIOD);
    assert_eq!(d.panel().int_level(), Level::High);
    d.advance_to(PERIOD + PERIOD / 2);
    assert_eq!(d.panel().int_level(), Level::Low);
}

#[test]
fn deep_sleep_stops_reporting_until_a_reset() {
    let d = dev();
    command(&d, cmd::DEEP_SLEEP);
    d.panel().press(1, 1);
    d.advance_to(10 * PERIOD);
    assert_eq!(read(&d, reg::FINGERS, 1), [0]);
    command(&d, cmd::SYSTEM_RESET);
    d.advance_to(11 * PERIOD);
    assert_eq!(read(&d, reg::FINGERS, 1), [1], "System_Reset wakes it");
    command(&d, cmd::DEEP_SLEEP);
    Device::reset(&d, ResetKind::Warm);
    d.advance_to(12 * PERIOD);
    assert_eq!(read(&d, reg::FINGERS, 1), [1], "so does the pin");
}

#[test]
fn a_one_byte_probe_reads_zero_and_the_report_still_follows() {
    let d = dev();
    let t = d.panel();
    t.address(ADDR, Direction::Write);
    t.write(0xa8);
    t.stop();
    t.address(ADDR, Direction::Read);
    assert_eq!(t.read(), 0);
    t.read_ack(Ack::Nack);
    t.stop();
    assert_eq!(read(&d, reg::CHECK, 1), [0xab]);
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
    assert_eq!(touch::channel("touch").to_string(), "cst3xx-touch:touch");
}

#[test]
fn the_mounting_transform_applies() {
    let d = Cst3xx::new(
        &Props::new()
            .with("clock-hz", 1000u64)
            .with("width", 100u64)
            .with("height", 200u64)
            .with("swap-xy", true)
            .with("mirror-x", true),
    )
    .unwrap();
    d.panel().press(10, 20);
    assert_eq!(d.panel().contact(0), Some((79, 10)));
}

#[test]
fn a_snapshot_round_trips_mid_report() {
    let saved = dev();
    saved.panel().press(42, 43);
    saved.advance_to(PERIOD + 1);
    command(&saved, cmd::DEBUG_INFO);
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
    assert_eq!(restored.next_event_tick(), saved.next_event_tick());
    command(&restored, cmd::NORMAL);
    assert_eq!(
        record(&read(&restored, reg::REPORT, 5)),
        (0, 0x06, 42, 43, 0x20)
    );
}

#[test]
fn a_debug_peek_moves_nothing() {
    let d = dev();
    write(&d, reg::CHECK, &[]);
    assert_eq!(d.panel().peek(), 0xab);
    assert_eq!(d.panel().peek(), 0xab, "the pointer stays");
    assert_eq!(d.panel().register(reg::CHECK), 0xab);
}
