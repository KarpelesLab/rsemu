use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

const A: Address = Address::Seven(DEFAULT_ADDRESS);

fn dev() -> St21Nfc {
    St21Nfc::with_bus(
        None,
        DEFAULT_ADDRESS,
        DEFAULT_BOOT_TICKS,
        vec![0; DEFAULT_INFO_LEN],
    )
}

/// One whose start-up is over and whose power-on notification was read.
fn started() -> St21Nfc {
    let d = dev();
    d.target.advance(DEFAULT_BOOT_TICKS);
    assert_eq!(packet_in(&d)[3], TRIGGER_POWER_ON);
    d
}

/// One I2C write. Whether every octet was taken.
fn write(d: &St21Nfc, bytes: &[u8]) -> bool {
    let t = &d.target;
    if t.address(A, Direction::Write) == Ack::Nack {
        return false;
    }
    let ok = bytes.iter().all(|&b| t.write(b) == Ack::Ack);
    t.stop();
    ok
}

/// One I2C read of `n` octets.
fn read(d: &St21Nfc, n: usize) -> Option<Vec<u8>> {
    let t = &d.target;
    if t.address(A, Direction::Read) == Ack::Nack {
        return None;
    }
    let mut out = Vec::new();
    for i in 0..n {
        out.push(t.read());
        t.read_ack(if i + 1 == n { Ack::Nack } else { Ack::Ack });
    }
    t.stop();
    Some(out)
}

/// A packet as a host reads it: the header, then the payload.
fn packet_in(d: &St21Nfc) -> Vec<u8> {
    assert!(d.interrupting(), "no packet waiting");
    let mut p = read(d, 3).expect("the header");
    if p[2] != 0 {
        p.extend(read(d, p[2] as usize).expect("the payload"));
    }
    p
}

/// Up to initialised and idle.
fn initialised() -> St21Nfc {
    let d = started();
    assert!(write(&d, &[0x20, 0x00, 0x01, 0x01]));
    packet_in(&d);
    packet_in(&d);
    assert!(write(&d, &[0x20, 0x01, 0x02, 0x00, 0x00]));
    packet_in(&d);
    packet_in(&d);
    assert_eq!(d.life(), Life::Idle);
    d
}

/// A copy: two device locks are never held at once.
fn state_of(d: &St21Nfc) -> State {
    d.target.state.lock().clone()
}

fn reset_pin(d: &St21Nfc) -> Arc<dyn WireSink> {
    d.sink(RESET_PIN, &[]).expect("the reset input").sink
}

fn save(d: &St21Nfc) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("nfc", CLASS.name).unwrap();
    let mut wr = StateWriter::new(shape);
    {
        let mut chunk = wr.chunk("nfc", CLASS.name, CLASS.version).unwrap();
        d.save(&mut chunk).unwrap();
    }
    wr.to_vec().unwrap()
}

fn load(d: &St21Nfc, bytes: &[u8]) {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("nfc", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    d.load(&mut chunk.reader()).unwrap();
}

#[test]
fn held_in_reset_it_is_off_the_bus_and_released_it_notifies_its_reset() {
    let d = dev();
    let pin = reset_pin(&d);
    assert_eq!(d.life(), Life::InReset, "a wired pin starts low");
    assert!(!d.interrupting());
    assert!(!write(&d, &[0x20, 0x00, 0x01, 0x01]) && read(&d, 3).is_none());
    d.target.advance(1000);
    assert!(!d.interrupting(), "nothing starts while it is held");
    pin.set_level(WireId(1), 0, Level::High);
    d.target.advance(DEFAULT_BOOT_TICKS - 1);
    assert!(!d.interrupting() && read(&d, 3).is_none(), "still starting");
    d.target.advance(1);
    assert!(d.interrupting());
    let ntf = packet_in(&d);
    // Notification, CORE, RESET; power on, configuration reset, NCI 2.0,
    // STMicroelectronics, 26 octets.
    assert_eq!(ntf[..8], [0x60, 0x00, 31, 0x01, 0x01, 0x20, 0x02, 26]);
    assert_eq!(ntf.len(), 34);
    assert!(
        !d.interrupting(),
        "the line goes back up with the last octet"
    );
    // A pulse on the pin starts it over.
    pin.set_level(WireId(1), 0, Level::Low);
    assert_eq!(d.life(), Life::InReset);
    pin.set_level(WireId(1), 0, Level::High);
    pin.set_level(WireId(1), 0, Level::High);
    d.target.advance(DEFAULT_BOOT_TICKS);
    assert_eq!(packet_in(&d)[3], TRIGGER_POWER_ON);
}

#[test]
fn an_unwired_reset_pin_is_released() {
    let d = dev();
    assert_eq!(d.life(), Life::Reset);
    d.run(Budget::of(DEFAULT_BOOT_TICKS));
    assert_eq!(packet_in(&d)[..4], [0x60, 0x00, 31, 0x01]);
}

#[test]
fn the_bring_up_sequence_of_a_host_driver() {
    let d = started();
    // CORE_RESET_CMD, reset configuration: the response, then the
    // notification with the command as its trigger.
    assert!(write(&d, &[0x20, 0x00, 0x01, 0x01]));
    assert_eq!(packet_in(&d), [0x40, 0x00, 0x01, 0x00]);
    assert!(d.interrupting(), "a second packet waits");
    assert_eq!(packet_in(&d)[..5], [0x60, 0x00, 31, 0x02, 0x01]);
    // CORE_INIT_CMD: the response, then a credit.
    assert!(write(&d, &[0x20, 0x01, 0x02, 0x00, 0x00]));
    let init = packet_in(&d);
    assert_eq!(init[..4], [0x40, 0x01, 20, 0x00]);
    assert_eq!(init[16..], [3, 1, 0, 2, 0, 3, 0], "Frame, ISO-DEP, NFC-DEP");
    assert_eq!(packet_in(&d), [0x60, 0x06, 0x03, 0x01, 0x01, 0x01]);
    assert_eq!(d.life(), Life::Idle);
    // CORE_SET_CONFIG_CMD: one parameter.
    assert!(write(&d, &[0x20, 0x02, 0x04, 0x01, 0x85, 0x01, 0x01]));
    assert_eq!(packet_in(&d), [0x40, 0x02, 0x02, 0x00, 0x00]);
    assert_eq!(d.config(0x85), Some(vec![1]));
    // RF_DISCOVER_MAP_CMD: ISO-DEP and NFC-DEP, listening.
    assert!(write(
        &d,
        &[0x21, 0x00, 0x07, 0x02, 0x04, 0x02, 0x02, 0x05, 0x02, 0x03]
    ));
    assert_eq!(packet_in(&d), [0x41, 0x00, 0x01, 0x00]);
    assert_eq!(d.mappings(), [(4, 2, 2), (5, 2, 3)]);
    // RF_DISCOVER_CMD: listen for NFC-A and NFC-B.
    assert!(write(&d, &[0x21, 0x03, 0x05, 0x02, 0x80, 0x01, 0x81, 0x01]));
    assert_eq!(packet_in(&d), [0x41, 0x03, 0x01, 0x00]);
    assert_eq!(d.life(), Life::Discovery);
    assert_eq!(d.discovery(), [(0x80, 1), (0x81, 1)]);
    // Nothing comes: there is no field.
    d.target.advance(10_000_000);
    assert!(!d.interrupting());
    assert_eq!((d.answered(), d.unanswered(), d.stray_reads()), (5, 0, 0));
    // RF_DEACTIVATE_CMD to idle, and a reset from there.
    assert!(write(&d, &[0x21, 0x06, 0x01, 0x00]));
    assert_eq!(packet_in(&d), [0x41, 0x06, 0x01, 0x00]);
    assert_eq!((d.life(), d.discovery()), (Life::Idle, vec![]));
    assert!(write(&d, &[0x20, 0x00, 0x01, 0x00]));
    assert_eq!(packet_in(&d), [0x40, 0x00, 0x01, 0x00]);
    assert_eq!(packet_in(&d)[3..5], [0x02, 0x00], "configuration kept");
    assert_eq!((d.life(), d.config(0x85)), (Life::Reset, Some(vec![1])));
    // Resetting the configuration forgets it.
    assert!(write(&d, &[0x20, 0x00, 0x01, 0x01]));
    assert_eq!(d.config(0x85), None);
}

#[test]
fn what_it_does_not_understand_is_not_answered() {
    let d = started();
    // Out of order: discovery before initialisation.
    assert!(write(&d, &[0x21, 0x03, 0x03, 0x01, 0x00, 0x01]));
    // A length that is not the transfer's.
    assert!(write(&d, &[0x20, 0x00, 0x02, 0x01]));
    // A vendor command.
    assert!(write(&d, &[0x2f, 0x02, 0x00]));
    assert_eq!(d.last_unanswered(), [0x2f, 0x02, 0x00]);
    // A data packet.
    assert!(write(&d, &[0x00, 0x00, 0x01, 0xaa]));
    // A segmented command.
    assert!(write(&d, &[0x30, 0x00, 0x01, 0x01]));
    assert!(!d.interrupting(), "no response");
    assert_eq!((d.answered(), d.unanswered()), (0, 5));
    // A read with nothing waiting is not acknowledged.
    assert_eq!((read(&d, 3), d.stray_reads()), (None, 1));
    // An over-long write is refused from the first octet too many.
    let long = vec![0x20; MAX_PACKET + 1];
    assert!(!write(&d, &long));
}

#[test]
fn configuration_parameters_are_storage() {
    let d = initialised();
    // Two parameters, one of them empty; then one of them again.
    assert!(write(
        &d,
        &[0x20, 0x02, 0x07, 0x02, 0x00, 0x02, 0x34, 0x12, 0xa0, 0x00]
    ));
    assert_eq!(packet_in(&d), [0x40, 0x02, 0x02, 0x00, 0x00]);
    assert_eq!(d.config(0x00), Some(vec![0x34, 0x12]));
    assert_eq!(d.config(0xa0), Some(vec![]));
    assert!(write(&d, &[0x20, 0x02, 0x04, 0x01, 0x00, 0x01, 0x07]));
    packet_in(&d);
    assert_eq!(d.config(0x00), Some(vec![0x07]));
    // One whose parameters do not add up changes nothing.
    assert!(write(&d, &[0x20, 0x02, 0x04, 0x02, 0x00, 0x01, 0x09]));
    assert!(!d.interrupting());
    assert_eq!((d.config(0x00), d.unanswered()), (Some(vec![0x07]), 1));
}

#[test]
fn a_repeated_start_ends_the_command_and_the_answer_is_read_in_the_same_transfer() {
    let d = started();
    let t = &d.target;
    assert_eq!(t.address(A, Direction::Write), Ack::Ack);
    for b in [0x20, 0x00, 0x01, 0x00] {
        assert_eq!(t.write(b), Ack::Ack);
    }
    assert_eq!(t.address(A, Direction::Read), Ack::Ack);
    assert_eq!(t.read(), 0x40);
    t.stop();
    assert_eq!(d.answered(), 1);
}

#[test]
fn a_peek_does_not_take_the_octet() {
    let d = dev();
    d.target.advance(DEFAULT_BOOT_TICKS);
    let t = &d.target;
    assert_eq!(t.peek(), 0xff, "no read in progress");
    assert_eq!(t.address(A, Direction::Read), Ack::Ack);
    assert_eq!((t.peek(), t.peek(), t.read()), (0x60, 0x60, 0x60));
    t.read_ack(Ack::Ack);
    assert_eq!(t.peek(), 0x00);
}

#[test]
fn a_host_that_does_not_read_gets_no_more_answers() {
    let d = started();
    // Each reset is answered with two packets.
    for _ in 0..MAX_PENDING / 2 {
        assert!(write(&d, &[0x20, 0x00, 0x01, 0x00]));
    }
    assert_eq!((d.answered(), d.unanswered()), (8, 0));
    assert!(write(&d, &[0x20, 0x00, 0x01, 0x00]));
    assert_eq!((d.answered(), d.unanswered()), (8, 1));
    for _ in 0..MAX_PENDING {
        packet_in(&d);
    }
    assert!(!d.interrupting());
}

#[test]
fn a_machine_reset_starts_it_over_and_leaves_a_held_one_held() {
    let d = initialised();
    d.reset(ResetKind::Cold);
    assert_eq!((d.life(), d.answered()), (Life::Reset, 0));
    assert!(read(&d, 3).is_none(), "starting again");
    d.target.advance(DEFAULT_BOOT_TICKS);
    assert_eq!(packet_in(&d)[3], TRIGGER_POWER_ON);
    let pin = reset_pin(&d);
    pin.set_level(WireId(1), 0, Level::Low);
    d.reset(ResetKind::Warm);
    assert_eq!(d.life(), Life::InReset);
}

#[test]
fn the_manufacturer_information_is_a_property() {
    assert_eq!(parse_info("01 02 aB").unwrap(), [0x01, 0x02, 0xab]);
    assert_eq!(parse_info("").unwrap(), []);
    assert!(parse_info("012").is_err(), "half an octet");
    assert!(parse_info("zz").is_err());
    assert!(parse_info(&"00".repeat(251)).is_err(), "too long");
    let d = St21Nfc::with_bus(None, DEFAULT_ADDRESS, 0, vec![0xde, 0xad]);
    d.target.advance(0);
    assert_eq!(
        packet_in(&d),
        [0x60, 0x00, 7, 0x01, 0x01, 0x20, 0x02, 2, 0xde, 0xad]
    );
}

#[test]
fn only_irq_is_driven() {
    let d = dev();
    assert!(d.sink(IRQ_PIN, &[]).is_none());
    assert!(d.sink("other", &[]).is_none());
    assert_eq!(d.life(), Life::Reset, "asking for no pin held nothing");
}

#[test]
fn a_snapshot_round_trips() {
    // Mid-life: discovery running, a parameter set, a response half
    // read, an unanswered command, a stray read, a write in progress.
    let d = initialised();
    assert!(write(&d, &[0x20, 0x02, 0x04, 0x01, 0x85, 0x01, 0x01]));
    packet_in(&d);
    assert!(write(&d, &[0x21, 0x00, 0x04, 0x01, 0x04, 0x02, 0x02]));
    packet_in(&d);
    assert!(read(&d, 1).is_none());
    assert!(write(&d, &[0x2f, 0x02, 0x00]));
    assert!(write(&d, &[0x21, 0x03, 0x03, 0x01, 0x80, 0x01]));
    assert_eq!(read(&d, 3).unwrap(), [0x41, 0x03, 0x01]);
    assert_eq!(d.target.address(A, Direction::Write), Ack::Ack);
    d.target.write(0x21);
    let bytes = save(&d);
    let back = dev();
    load(&back, &bytes);
    back.after_load();
    assert_eq!(state_of(&back), state_of(&d));
    assert_eq!(save(&back), bytes);
    assert!(back.interrupting());
    assert_eq!(read(&back, 1).unwrap(), [0x00], "the rest of the response");

    // And while starting.
    let d = dev();
    d.target.advance(2);
    let bytes = save(&d);
    let back = started();
    load(&back, &bytes);
    back.after_load();
    assert_eq!(state_of(&back), state_of(&d));
    assert_eq!(save(&back), bytes);
    back.target.advance(DEFAULT_BOOT_TICKS - 2);
    assert!(back.interrupting());
}

#[test]
fn levels_that_pass_over_reset_during_a_load_are_not_acted_on() {
    let d = initialised();
    let bytes = save(&d);
    let back = dev();
    let pin = reset_pin(&back);
    load(&back, &bytes);
    pin.set_level(WireId(1), 0, Level::Low);
    pin.set_level(WireId(1), 0, Level::High);
    back.after_load();
    assert_eq!(state_of(&back), state_of(&d));
    pin.set_level(WireId(1), 0, Level::Low);
    assert_eq!(back.life(), Life::InReset, "and acted on again after");
}

#[test]
fn a_corrupt_snapshot_is_refused() {
    let d = started();
    let mut s = d.target.state.lock().clone();
    s.read = 7;
    *d.target.state.lock() = s;
    let bytes = save(&d);
    let back = dev();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("nfc", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    assert!(back.load(&mut chunk.reader()).is_err());
    assert_eq!(back.life(), Life::Reset, "and nothing was changed");
}
