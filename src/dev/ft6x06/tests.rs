use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::AtomicU32;
use crate::core::wire::{Wire, WireSink};
use alloc::vec::Vec;

/// A 1 kHz domain, so a tick is a millisecond and `PERIODACTIVE` is in
/// ticks.
fn dev() -> Ft6x06 {
    let props = Props::new().with("clock-hz", 1000u64);
    Ft6x06::new(&props).expect("defaults")
}

fn write(d: &Ft6x06, bytes: &[u8]) {
    let t = d.panel();
    assert_eq!(t.address(Address::Seven(0x38), Direction::Write), Ack::Ack);
    for b in bytes {
        t.write(*b);
    }
    t.stop();
}

fn read(d: &Ft6x06, reg: u8, n: usize) -> Vec<u8> {
    let t = d.panel();
    t.address(Address::Seven(0x38), Direction::Write);
    t.write(reg);
    t.address(Address::Seven(0x38), Direction::Read);
    let mut out = Vec::new();
    for i in 0..n {
        out.push(t.read());
        t.read_ack(if i + 1 == n { Ack::Nack } else { Ack::Ack });
    }
    t.stop();
    out
}

/// Counts falling edges on `int`.
#[derive(Debug, Default)]
struct Falls {
    count: AtomicU32,
    level: Mutex<Option<Level>>,
}

impl WireSink for Falls {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        let mut last = self.level.lock();
        // An undelivered first level is the idle high.
        if last.unwrap_or(Level::High) == Level::High && level == Level::Low {
            self.count.fetch_add(1, Ordering::Relaxed);
        }
        *last = Some(level);
    }
}

fn watch(d: &Ft6x06) -> Arc<Falls> {
    let falls = Arc::new(Falls::default());
    let id = WireId(1);
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&falls) as Arc<dyn WireSink>, 0)
        .build_shared();
    d.connect(INT_PIN, WireSource::new(wire, id)).unwrap();
    d.announce(INT_PIN);
    falls
}

#[test]
fn the_identity_registers_read_back() {
    let props = Props::new()
        .with("chip-id", 0x64u64)
        .with("firmware-id", 0x12u64);
    let d = Ft6x06::new(&props).unwrap();
    assert_eq!(read(&d, reg::CIPHER, 1), [0x64]);
    assert_eq!(read(&d, reg::G_MODE, 1), [0x01], "trigger mode by default");
    assert_eq!(read(&d, reg::FIRMID, 1), [0x12]);
    assert_eq!(read(&d, reg::FOCALTECH_ID, 1), [0x11]);
    assert_eq!(read(&d, reg::PERIODMONITOR, 1), [0x28]);
    assert_eq!(
        read(&d, reg::TD_STATUS, 7),
        [0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff]
    );
    write(&d, &[reg::CIPHER, 0x99]);
    assert_eq!(read(&d, reg::CIPHER, 1), [0x64], "read-only");
    write(&d, &[reg::TH_GROUP, 0x22]);
    assert_eq!(read(&d, reg::TH_GROUP, 1), [0x22]);
    assert_eq!(
        d.panel().address(Address::Seven(0x39), Direction::Write),
        Ack::Nack
    );
}

#[test]
fn press_and_lift_read_td_status_one_then_zero() {
    let d = dev();
    d.panel().press(100, 200);
    d.advance_to(u64::from(DEFAULT_PERIOD_MS));
    let block = read(&d, reg::TD_STATUS, 7);
    assert_eq!(block[0], 1, "one point down");
    assert_eq!(block[1] >> 6, event::PRESS_DOWN);
    let x = u16::from(block[1] & 0x0f) << 8 | u16::from(block[2]);
    let y = u16::from(block[3] & 0x0f) << 8 | u16::from(block[4]);
    assert_eq!((x, y), (100, 200));
    assert_eq!(block[3] >> 4, 0, "touch ID 0");
    assert_eq!(block[5], 0x20, "the weight");

    d.advance_to(2 * u64::from(DEFAULT_PERIOD_MS));
    assert_eq!(
        read(&d, reg::P1_XH, 1)[0] >> 6,
        event::CONTACT,
        "still down"
    );

    d.panel().release();
    d.advance_to(3 * u64::from(DEFAULT_PERIOD_MS));
    let block = read(&d, reg::TD_STATUS, 7);
    assert_eq!(block[0], 0, "nothing down");
    assert_eq!(block[1] >> 6, event::LIFT_UP);
    let x = u16::from(block[1] & 0x0f) << 8 | u16::from(block[2]);
    assert_eq!(x, 100, "lifted where it was");
    assert_eq!(
        d.next_event_tick(),
        Some(3 * 16 + 8),
        "only the pulse's end"
    );
    d.advance_to(10 * u64::from(DEFAULT_PERIOD_MS));
    assert_eq!(d.next_event_tick(), None, "idle: no scans without a finger");
}

#[test]
fn a_tap_inside_one_period_is_still_a_press_and_a_lift() {
    let d = dev();
    d.advance_to(3);
    d.panel().press(5, 6);
    d.panel().release();
    d.advance_to(16);
    assert_eq!(read(&d, reg::TD_STATUS, 2), [1, event::PRESS_DOWN << 6]);
    d.advance_to(32);
    assert_eq!(read(&d, reg::TD_STATUS, 2), [0, event::LIFT_UP << 6]);
}

#[test]
fn trigger_mode_pulses_once_per_report() {
    let d = dev();
    let falls = watch(&d);
    d.panel().press(1, 1);
    d.advance_to(16 * 5);
    assert_eq!(falls.count.load(Ordering::Relaxed), 5, "one pulse a report");
    d.panel().release();
    d.advance_to(16 * 20);
    assert_eq!(
        falls.count.load(Ordering::Relaxed),
        6,
        "one more for the lift, then quiet"
    );
    assert!(!d.panel().interrupting());

    // Halve the period: twice the pulses.
    write(&d, &[reg::PERIODACTIVE, 8]);
    d.panel().press(1, 1);
    d.advance_to(16 * 20 + 8 * 4);
    assert_eq!(falls.count.load(Ordering::Relaxed), 10);
}

#[test]
fn polling_mode_holds_int_while_touched() {
    let d = dev();
    let falls = watch(&d);
    write(&d, &[reg::G_MODE, 0]);
    d.panel().press(1, 1);
    d.advance_to(16 * 5);
    assert!(d.panel().interrupting());
    assert_eq!(falls.count.load(Ordering::Relaxed), 1, "held, not pulsed");
    d.panel().release();
    d.advance_to(16 * 6);
    assert!(!d.panel().interrupting(), "released at the lift report");
}

#[test]
fn two_fingers_list_the_ones_down_first() {
    let d = dev();
    d.panel().set(0, true, 10, 10);
    d.panel().set(1, true, 20, 20);
    d.advance_to(16);
    let b = read(&d, reg::TD_STATUS, 13);
    assert_eq!(b[0], 2);
    assert_eq!((b[3] >> 4, b[9] >> 4), (0, 1), "IDs in order");
    d.panel().set(0, false, 10, 10);
    d.advance_to(32);
    let b = read(&d, reg::TD_STATUS, 13);
    assert_eq!(b[0], 1);
    assert_eq!(
        (b[1] >> 6, b[3] >> 4),
        (event::CONTACT, 1),
        "the finger still down"
    );
    assert_eq!((b[7] >> 6, b[9] >> 4), (event::LIFT_UP, 0), "then the lift");
    d.advance_to(48);
    let b = read(&d, reg::TD_STATUS, 13);
    assert_eq!(&b[7..13], &[0xff; 6], "an unused slot");
}

#[test]
fn the_mounting_transform_applies_swap_then_mirror() {
    let props = Props::new()
        .with("clock-hz", 1000u64)
        .with("width", 320u64)
        .with("height", 240u64)
        .with("swap-xy", true)
        .with("mirror-x", true);
    let d = Ft6x06::new(&props).unwrap();
    d.panel().press(10, 30);
    assert_eq!(d.panel().contact(0), Some((319 - 30, 10)));
    d.panel().press(1000, 1000);
    assert_eq!(d.panel().contact(0), Some((0, 239)), "clamped to the span");
}

#[test]
fn a_recorded_payload_moves_the_fingers() {
    let d = dev();
    let sink = touch::sink(d.panel());
    let mut payload = Vec::new();
    payload.extend_from_slice(&touch::movement(0, true, 7, 8));
    payload.extend_from_slice(&touch::movement(5, true, 1, 1));
    payload.extend_from_slice(&[1, 1, 0]);
    sink.deliver(&payload);
    assert_eq!(d.panel().contact(0), Some((7, 8)));
    assert_eq!(
        d.panel().contact(1),
        None,
        "partial and unknown are ignored"
    );
}

#[test]
fn a_snapshot_round_trips() {
    let d = dev();
    write(&d, &[reg::PERIODACTIVE, 9]);
    d.panel().press(30, 40);
    d.advance_to(20);
    d.panel().set(1, true, 50, 60);
    let save = |d: &Ft6x06| {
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
    let restored = back.panel.state.lock().clone();
    assert_eq!(restored, *d.panel.state.lock());
    assert_eq!(save(&back), bytes);
    assert_eq!(back.next_event_tick(), d.next_event_tick());
    // And they go on the same way.
    d.advance_to(100);
    back.advance_to(100);
    assert_eq!(save(&back), save(&d));
}
