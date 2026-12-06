use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn dev() -> Adp5587 {
    Adp5587::with_bus(None)
}

fn write(d: &Adp5587, bytes: &[u8]) {
    let t = &d.decoder;
    assert_eq!(
        t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Write),
        Ack::Ack
    );
    for b in bytes {
        assert_eq!(t.write(*b), Ack::Ack);
    }
    t.stop();
}

fn read(d: &Adp5587, r: u8, n: usize) -> Vec<u8> {
    let t = &d.decoder;
    t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Write);
    t.write(r);
    t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Read);
    let mut out = Vec::new();
    for i in 0..n {
        out.push(t.read());
        t.read_ack(if i + 1 == n { Ack::Nack } else { Ack::Ack });
    }
    t.stop();
    out
}

/// The whole matrix for the keypad, and key events on `INT`.
fn keypad(d: &Adp5587) {
    write(d, &[reg::KP_GPIO1, 0xff]);
    write(d, &[reg::KP_GPIO1 + 1, 0xff]);
    write(d, &[reg::KP_GPIO1 + 2, 0x03]);
    write(d, &[reg::CFG, cfg::KE_IEN | cfg::OVR_FLOW_IEN]);
}

/// A net that records what the part drives on `int`.
#[derive(Debug, Default)]
struct Probe(Mutex<Vec<Level>>);
impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.0.lock().push(level);
    }
}

#[test]
fn it_answers_at_its_address_and_resets_to_zero() {
    let d = dev();
    assert_eq!(
        d.decoder.address(Address::Seven(0x30), Direction::Write),
        Ack::Nack
    );
    assert_eq!(read(&d, reg::DEV_ID, 1), [0]);
    assert_eq!(read(&d, reg::CFG, 1), [0]);
    assert_eq!(read(&d, reg::KEY_LCK_EC_STAT, 1), [0]);
    write(&d, &[reg::DEV_ID, 0x55]);
    assert_eq!(read(&d, reg::DEV_ID, 1), [0], "read-only");
}

#[test]
fn a_press_and_release_through_the_host_port_queue_two_events_and_int() {
    let hosts = crate::core::hosts::HostObjects::new();
    let decoder = keys::open(&hosts, "keys").unwrap();
    let d = Adp5587::with_decoder(Arc::clone(&decoder), None);
    keypad(&d);
    let probe = Arc::new(Probe::default());
    let id = WireId(1);
    let wire = crate::core::wire::Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    d.connect(INT_PIN, WireSource::new(wire, id)).unwrap();
    d.announce(INT_PIN);
    assert!(!d.decoder.interrupting());

    // R1 C1 is key 12, through the recorded-input path.
    let sink = keys::sink(&decoder);
    sink.deliver(&[12, 1]);
    assert!(decoder.held(12));
    assert_eq!(d.next_event_tick(), Some(25), "the first scan is booked");
    d.advance_to(25);
    assert!(!d.decoder.interrupting(), "one sample is not a press");
    d.advance_to(50);
    assert!(d.decoder.interrupting(), "two are");
    assert_eq!(probe.0.lock().last(), Some(&Level::Low));
    assert_eq!(read(&d, reg::INT_STAT, 1), [int::KE_INT]);
    assert_eq!(read(&d, reg::KEY_LCK_EC_STAT, 1), [1]);
    assert_eq!(d.next_event_tick(), None, "settled: nothing more to scan");

    sink.deliver(&[12, 0]);
    d.advance_to(100);
    assert_eq!(read(&d, reg::KEY_LCK_EC_STAT, 1), [2]);
    // KE_INT will not clear while events wait.
    write(&d, &[reg::INT_STAT, int::KE_INT]);
    assert!(d.decoder.interrupting());
    // Every KEY_EVENT register pops the oldest; without AUTO_INC a burst
    // rereads one register and so drains the FIFO.
    assert_eq!(read(&d, reg::KEY_EVENTA, 3), [PRESS | 12, 12, 0]);
    assert_eq!(read(&d, reg::KEY_LCK_EC_STAT, 1), [0]);
    write(&d, &[reg::INT_STAT, int::KE_INT]);
    assert!(!d.decoder.interrupting());
    assert_eq!(probe.0.lock().last(), Some(&Level::High));
}

#[test]
fn a_tap_shorter_than_a_scan_is_lost_and_a_key_outside_the_matrix_is_silent() {
    let d = dev();
    keypad(&d);
    d.decoder.press(0, 0, true);
    d.advance_to(10);
    d.decoder.press(0, 0, false);
    d.advance_to(200);
    assert!(d.decoder.events().is_empty());

    write(&d, &[reg::KP_GPIO1 + 2, 0x00]);
    d.decoder.press(0, 9, true);
    d.advance_to(300);
    assert!(d.decoder.events().is_empty(), "C9 is a GPIO now");
    d.decoder.press(7, 8, true);
    d.decoder.press(7, 7, true);
    d.advance_to(400);
    assert_eq!(d.decoder.events(), [PRESS | 78]);
}

#[test]
fn a_full_fifo_overflows_by_dropping_the_new_or_the_old() {
    let d = dev();
    keypad(&d);
    for k in 1..=12 {
        d.decoder.set(k, true);
    }
    d.advance_to(50);
    let events = d.decoder.events();
    assert_eq!(events.len(), FIFO_DEPTH);
    assert_eq!(events[0], PRESS | 1);
    assert_eq!(events[9], PRESS | 10, "11 and 12 were dropped");
    assert_eq!(
        read(&d, reg::INT_STAT, 1),
        [int::KE_INT | int::OVR_FLOW_INT]
    );

    let d = dev();
    keypad(&d);
    write(&d, &[reg::CFG, cfg::OVR_FLOW_M | cfg::KE_IEN]);
    for k in 1..=12 {
        d.decoder.set(k, true);
    }
    d.advance_to(50);
    let events = d.decoder.events();
    assert_eq!(events[0], PRESS | 3, "the oldest two made room");
    assert_eq!(events[9], PRESS | 12);
}

#[test]
fn auto_inc_walks_the_registers_and_lock_holds_the_events_back() {
    let d = dev();
    keypad(&d);
    write(&d, &[reg::CFG, cfg::AUTO_INC | cfg::KE_IEN]);
    assert_eq!(read(&d, reg::KP_GPIO1, 3), [0xff, 0xff, 0x03]);
    write(&d, &[reg::KEY_LCK_EC_STAT, 0xff]);
    assert_eq!(read(&d, reg::KEY_LCK_EC_STAT, 1), [K_LCK_EN | LCK_BITS]);
    d.decoder.set(5, true);
    d.advance_to(100);
    assert!(d.decoder.events().is_empty(), "locked");
    write(&d, &[reg::KEY_LCK_EC_STAT, 0]);
    d.decoder.set(6, true);
    d.advance_to(200);
    assert_eq!(d.decoder.events(), [PRESS | 6]);
}

#[test]
fn gpio_outputs_drive_and_inputs_interrupt_or_queue_events() {
    let d = dev();
    // R0 an output driving high.
    write(&d, &[reg::GPIO_DIR1, 0x01]);
    write(&d, &[reg::GPIO_DAT_OUT1, 0x01]);
    assert_eq!(d.decoder.state.lock().drive_of(0), Drive::High);
    assert_eq!(read(&d, reg::GPIO_DAT_STAT1, 1)[0] & 1, 1);
    // R1 an input with its pull-up; unwired it reads high.
    assert_eq!(d.decoder.state.lock().drive_of(1), Drive::WeakHigh);
    assert_eq!(read(&d, reg::GPIO_DAT_STAT1, 1)[0] & 2, 2);

    // R1 active low, interrupting.
    write(&d, &[reg::GPIO_INT_EN1, 0x02]);
    write(&d, &[reg::CFG, cfg::GPI_IEN | cfg::KE_IEN]);
    let pin = d.sink("r1", &[]).expect("a pin");
    pin.sink.set_level(WireId::NONE, pin.line, Level::Low);
    assert!(d.decoder.interrupting());
    assert_eq!(read(&d, reg::GPIO_INT_STAT1, 1), [0x02]);
    assert_eq!(read(&d, reg::GPIO_INT_STAT1, 1), [0], "cleared by the read");
    write(&d, &[reg::INT_STAT, int::GPI_INT]);
    assert!(!d.decoder.interrupting());

    // C9 into the FIFO, active high.
    write(&d, &[reg::GPI_EM_REG1 + 2, 0x02]);
    write(&d, &[reg::GPIO_INT_LVL1 + 2, 0x02]);
    let c9 = d.sink("c9", &[]).expect("a pin");
    c9.sink.set_level(WireId::NONE, c9.line, Level::Low);
    c9.sink.set_level(WireId::NONE, c9.line, Level::High);
    c9.sink.set_level(WireId::NONE, c9.line, Level::Low);
    assert_eq!(d.decoder.events(), [PRESS | 114, 114]);
    assert!(d.sink("c10", &[]).is_none());
    assert!(d.sink("r8", &[]).is_none());
}

#[test]
fn a_debug_read_does_not_pop_the_fifo() {
    let d = dev();
    keypad(&d);
    d.decoder.set(1, true);
    d.advance_to(50);
    write(&d, &[reg::KEY_EVENTA]);
    assert_eq!(d.decoder.peek(), PRESS | 1);
    assert_eq!(d.decoder.register(reg::KEY_EVENTJ), PRESS | 1);
    assert_eq!(d.decoder.events().len(), 1);
}

fn save(d: &Adp5587) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("kp", CLASS.name).unwrap();
    let mut wr = StateWriter::new(shape);
    {
        let mut chunk = wr.chunk("kp", CLASS.name, CLASS.version).unwrap();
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
fn a_snapshot_round_trips() {
    let d = dev();
    keypad(&d);
    d.decoder.set(12, true);
    d.decoder.set(33, true);
    d.advance_to(50);
    d.decoder.set(33, false);
    d.advance_to(60);
    let bytes = save(&d);
    let back = dev();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("kp", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let restored = back.decoder.state.lock().clone();
    assert_eq!(restored, *d.decoder.state.lock());
    assert_eq!(hash(&save(&back)), hash(&bytes));
    // And both go on to the same release.
    d.advance_to(100);
    back.advance_to(100);
    assert_eq!(back.decoder.events(), d.decoder.events());
    assert_eq!(back.decoder.events().last(), Some(&33));
}

#[test]
fn a_reset_clears_the_part_and_keeps_the_held_keys_unreported() {
    let d = dev();
    keypad(&d);
    d.decoder.set(1, true);
    d.advance_to(50);
    d.reset(ResetKind::Cold);
    assert!(d.decoder.events().is_empty());
    assert!(d.decoder.held(1));
    keypad(&d);
    d.advance_to(200);
    assert!(d.decoder.events().is_empty(), "held is not pressed");
}
