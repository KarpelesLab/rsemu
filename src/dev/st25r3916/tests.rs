use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::{Resolve, Wire, WireId};
use alloc::vec::Vec;

const A: Address = Address::Seven(DEFAULT_ADDRESS);

fn dev() -> St25r3916 {
    St25r3916::with_bus(None, DEFAULT_ADDRESS)
}

/// One write transfer: the mode byte and what follows it.
fn write(d: &St25r3916, bytes: &[u8]) {
    let t = &d.target;
    assert_eq!(t.address(A, Direction::Write), Ack::Ack);
    for b in bytes {
        assert_eq!(t.write(*b), Ack::Ack);
    }
    t.stop();
}

/// Write `mode`, restart, read `n` bytes.
fn read(d: &St25r3916, mode: &[u8], n: usize) -> Vec<u8> {
    let t = &d.target;
    t.address(A, Direction::Write);
    for b in mode {
        t.write(*b);
    }
    assert_eq!(t.address(A, Direction::Read), Ack::Ack);
    let mut out = Vec::new();
    for i in 0..n {
        out.push(t.read());
        t.read_ack(if i + 1 == n { Ack::Nack } else { Ack::Ack });
    }
    t.stop();
    out
}

/// The four interrupt registers, read (and so cleared) in one transfer.
fn interrupts(d: &St25r3916) -> Vec<u8> {
    read(d, &[0x40 | 0x1a], 4)
}

#[test]
fn it_answers_its_own_address_only() {
    let d = dev();
    assert_eq!(
        d.target.address(Address::Seven(0x51), Direction::Write),
        Ack::Nack
    );
    assert_eq!(d.target.address(A, Direction::Read), Ack::Ack);
}

#[test]
fn the_identity_reads_as_an_st25r3916_and_cannot_be_written() {
    let d = dev();
    write(&d, &[0xc1]);
    let id = read(&d, &[0x40 | 0x3f], 1)[0];
    assert_eq!(id, 0x2a);
    assert_eq!(id & 0xf8, 0x28, "type 0b00101");
    write(&d, &[0x3f, 0x00]);
    assert_eq!(read(&d, &[0x40 | 0x3f], 1), [0x2a]);
}

#[test]
fn a_register_write_moves_on_and_space_b_is_apart() {
    let d = dev();
    write(&d, &[0x05, 0x80, 0x10]);
    write(&d, &[0xfb, 0x05, 0x33]);
    assert_eq!(
        (
            d.register(false, 5),
            d.register(false, 6),
            d.register(true, 5)
        ),
        (0x80, 0x10, 0x33)
    );
    assert_eq!(read(&d, &[0x40 | 0x05], 2), [0x80, 0x10]);
    assert_eq!(read(&d, &[0xfb, 0x40 | 0x05], 2), [0x33, 0x00]);
    // The space-B prefix lasts one transfer.
    write(&d, &[0x05, 0x81]);
    assert_eq!((d.register(false, 5), d.register(true, 5)), (0x81, 0x33));
}

#[test]
fn the_register_address_wraps_within_its_space() {
    let d = dev();
    write(&d, &[0x3c, 0x11, 0x77, 0x77, 0xff, 0x22]);
    assert_eq!(d.register(false, 0x3c), 0x11);
    assert_eq!(d.register(false, 0x3d), 0x00, "a display register stays");
    assert_eq!(d.register(false, 0x3f), 0x2a, "the identity stays");
    assert_eq!(d.register(false, 0x00), 0x22);
    assert_eq!(read(&d, &[0x40 | 0x3f], 2), [0x2a, 0x22]);
}

#[test]
fn enabling_the_oscillator_sets_osc_ok_and_raises_i_osc() {
    let d = dev();
    assert!(!d.interrupting());
    write(&d, &[0x02, 0x80]);
    assert!(d.interrupting());
    assert_eq!(d.register(false, 0x31) & 0x10, 0x10);
    assert_eq!(interrupts(&d), [0x80, 0, 0, 0]);
    // Writing `en` again while it is set is not a second start.
    write(&d, &[0x02, 0xc0]);
    assert!(!d.interrupting());
    write(&d, &[0x02, 0x00]);
    assert_eq!(d.register(false, 0x31) & 0x10, 0, "stopped");
    assert!(!d.interrupting());
}

#[test]
fn reading_an_interrupt_register_clears_it_and_drops_the_pin() {
    let d = dev();
    write(&d, &[0x02, 0x80]);
    write(&d, &[0xdf]);
    assert_eq!(d.register(false, 0x1a), 0x80, "a look clears nothing");
    // One register at a time: the pin stays up for the other.
    assert_eq!(read(&d, &[0x40 | 0x1a], 1), [0x80]);
    assert!(d.interrupting(), "I_dct is still pending");
    assert_eq!(read(&d, &[0x40 | 0x1b], 1), [0x80]);
    assert!(!d.interrupting());
    assert_eq!(interrupts(&d), [0, 0, 0, 0]);
    // They cannot be set by writing.
    write(&d, &[0x1a, 0xff, 0xff, 0xff, 0xff]);
    assert_eq!(interrupts(&d), [0, 0, 0, 0]);
}

#[test]
fn a_masked_interrupt_is_recorded_but_kept_off_the_pin() {
    let d = dev();
    write(&d, &[0x16, 0x80]);
    write(&d, &[0x02, 0x80]);
    assert!(!d.interrupting());
    assert_eq!(d.register(false, 0x1a), 0x80);
    // Unmasking a pending interrupt raises the pin.
    write(&d, &[0x16, 0x00]);
    assert!(d.interrupting());
    assert_eq!(interrupts(&d), [0x80, 0, 0, 0]);
}

#[test]
fn the_irq_pin_follows_the_interrupt_state() {
    let d = dev();
    let src = WireId::new(1);
    let wire = Wire::builder().source(src).build_shared();
    assert!(
        d.connect("nope", WireSource::new(Arc::clone(&wire), src))
            .is_err()
    );
    d.connect(IRQ_PIN, WireSource::new(Arc::clone(&wire), src))
        .unwrap();
    d.announce(IRQ_PIN);
    assert_eq!(wire.resolve(Resolve::Or), Level::Low);
    write(&d, &[0x02, 0x80]);
    assert_eq!(wire.resolve(Resolve::Or), Level::High);
    interrupts(&d);
    assert_eq!(wire.resolve(Resolve::Or), Level::Low);
    write(&d, &[0xdf]);
    assert_eq!(wire.resolve(Resolve::Or), Level::High);
    d.reset(ResetKind::Cold);
    assert_eq!(wire.resolve(Resolve::Or), Level::Low);
}

#[test]
fn measure_power_supply_reports_the_supply_and_terminates() {
    let d = dev();
    write(&d, &[0xdf]);
    // 3300 mV at 23.4 mV a step.
    assert_eq!(read(&d, &[0x40 | 0x25], 1), [141]);
    assert_eq!(interrupts(&d), [0, 0x80, 0, 0]);
    write(&d, &[0x25, 0x00]);
    assert_eq!(d.register(false, 0x25), 141, "read-only");

    let five = St25r3916::build(None, DEFAULT_ADDRESS, DEFAULT_IDENTITY, 5000);
    write(&five, &[0xdf]);
    assert_eq!(five.register(false, 0x25), 213);
    let over = St25r3916::build(None, DEFAULT_ADDRESS, DEFAULT_IDENTITY, 6000);
    write(&over, &[0xdf]);
    assert_eq!(over.register(false, 0x25), 0xff, "saturated");
}

#[test]
fn adjust_regulators_reports_the_regulated_voltage_and_terminates() {
    let d = dev();
    write(&d, &[0xd6]);
    // 3300 - 250 = 3050 mV: 2.4 V plus six steps of 0.1 V.
    assert_eq!(read(&d, &[0xfb, 0x40 | 0x2c], 1), [0x60]);
    assert_eq!(interrupts(&d), [0, 0x80, 0, 0]);

    let low = St25r3916::build(None, DEFAULT_ADDRESS, DEFAULT_IDENTITY, 2000);
    write(&low, &[0xd6]);
    assert_eq!(low.register(true, 0x2c), 0x00, "clamped below");
    let high = St25r3916::build(None, DEFAULT_ADDRESS, DEFAULT_IDENTITY, 5000);
    write(&high, &[0xd6]);
    assert_eq!(high.register(true, 0x2c), 0xf0, "clamped above");
}

#[test]
fn set_default_returns_both_spaces_to_reset_and_keeps_the_identity() {
    let d = dev();
    write(&d, &[0x02, 0x80]);
    write(&d, &[0x05, 0x44]);
    write(&d, &[0xfb, 0x05, 0x33]);
    write(&d, &[0xd6]);
    assert!(d.interrupting());
    write(&d, &[0xc1]);
    assert!(!d.interrupting());
    for reg in 0..0x3f {
        assert_eq!(d.register(false, reg), 0, "A {reg:#x}");
        assert_eq!(d.register(true, reg), 0, "B {reg:#x}");
    }
    assert_eq!(d.register(false, 0x3f), 0x2a);
}

#[test]
fn other_direct_commands_are_accepted_and_change_nothing() {
    let d = dev();
    write(&d, &[0x05, 0x44]);
    let before = d.target.state.lock().clone();
    // Stop All Activities, Go to Sense, and one the model does not know;
    // bytes after a command are ignored.
    for cmd in [0xc2, 0xcd, 0xc4] {
        write(&d, &[cmd, 0x05, 0x99]);
    }
    let mut after = d.target.state.lock().clone();
    after.mode = before.mode;
    assert_eq!(after, before);
    assert!(!d.interrupting());
}

#[test]
fn the_fifo_takes_a_load_nowhere_and_reads_empty() {
    let d = dev();
    let regs = d.target.state.lock().regs;
    write(&d, &[0x80, 1, 2, 3, 4]);
    assert_eq!(d.target.state.lock().regs, regs);
    assert_eq!(read(&d, &[0x9f], 3), [0, 0, 0]);
}

#[test]
fn the_test_registers_read_back_apart_from_space_a() {
    let d = dev();
    write(&d, &[0xfc, 0x04, 0x10]);
    assert_eq!(read(&d, &[0xfc, 0x04], 1), [0x10]);
    assert_eq!(d.register(false, 0x04), 0);
    assert_eq!(d.register(true, 0x04), 0);
    // Set Default leaves them.
    write(&d, &[0xc1]);
    assert_eq!(read(&d, &[0xfc, 0x04], 1), [0x10]);
}

#[test]
fn the_identity_and_the_supply_are_properties() {
    let d = St25r3916::build(None, 0x51, 0x2b, 5000);
    assert_eq!(d.register(false, 0x3f), 0x2b);
    assert_eq!(
        d.target.address(Address::Seven(0x51), Direction::Write),
        Ack::Ack
    );
    d.reset(ResetKind::Cold);
    assert_eq!(d.register(false, 0x3f), 0x2b, "across a reset");
    assert!(St25r3916::new(&Props::new()).is_err(), "no bus");
}

#[test]
fn a_reset_returns_the_part_to_power_on() {
    let d = dev();
    write(&d, &[0x02, 0x80]);
    write(&d, &[0xfc, 0x04, 0x10]);
    d.reset(ResetKind::Cold);
    assert_eq!(*d.target.state.lock(), State::new(d.target.config));
    assert!(!d.interrupting());
}

#[test]
fn set_default_answers_to_c0_as_well() {
    // DS12484 Rev 8, Table 13: "C0, C1 Set default".
    let d = dev();
    write(&d, &[0x05, 0x44]);
    write(&d, &[0x02, 0x80]);
    write(&d, &[0xc0]);
    assert_eq!(d.register(false, 0x05), 0);
    assert!(!d.interrupting());
    assert_eq!(d.register(false, 0x3f), 0x2a);
}

#[test]
fn display_registers_and_absent_space_b_registers_take_no_write() {
    // §4.3.3: "If the register on the defined address does not exist or
    // it is a read only register no write is performed."
    let d = dev();
    write(&d, &[0x1e, 0xaa, 0xbb, 0xcc, 0xdd]);
    assert_eq!(read(&d, &[0x40 | 0x1e], 4), [0, 0, 0, 0]);
    write(&d, &[0x22, 0x12, 0x34]);
    assert_eq!(read(&d, &[0x40 | 0x22], 2), [0x12, 0x34], "RW");
    // Space B: 0x2B and 0x2C are display registers, 0x00 is not there.
    write(&d, &[0xd6]);
    write(&d, &[0xfb, 0x2b, 0x55, 0x55]);
    write(&d, &[0xfb, 0x00, 0x66]);
    assert_eq!(read(&d, &[0xfb, 0x40 | 0x2b], 2), [0x00, 0x60]);
    assert_eq!(read(&d, &[0xfb, 0x40], 1), [0x00]);
    write(&d, &[0xfb, 0x33, 0x77]);
    assert_eq!(read(&d, &[0xfb, 0x40 | 0x33], 1), [0x77], "RW");
}

#[test]
fn the_test_registers_auto_increment() {
    // §4.4.17: read/write access to test registers "using auto increment".
    let d = dev();
    write(&d, &[0xfc, 0x01, 0x40, 0x07]);
    assert_eq!(read(&d, &[0xfc, 0x41], 2), [0x40, 0x07]);
    write(&d, &[0xfc, 0x3f, 0x11, 0x22]);
    assert_eq!(read(&d, &[0xfc, 0x7f], 2), [0x11, 0x22], "wraps");
}

#[test]
fn space_b_lasts_until_the_stop_not_the_repeated_start() {
    // §4.3.4: "Access to register space-B remains active until an I2C
    // Stop Condition is received."
    let d = dev();
    let t = &d.target;
    t.address(A, Direction::Write);
    t.write(0xfb);
    t.address(A, Direction::Write);
    t.write(0x05);
    t.write(0x5a);
    t.stop();
    assert_eq!((d.register(true, 5), d.register(false, 5)), (0x5a, 0));
    write(&d, &[0x05, 0xa5]);
    assert_eq!((d.register(true, 5), d.register(false, 5)), (0x5a, 0xa5));
}

#[test]
fn adjust_regulators_is_refused_while_reg_s_is_set() {
    // §4.4.10: "not accepted if ... bit reg_s is set to 1".
    let d = dev();
    write(&d, &[0x2c, 0x80]);
    write(&d, &[0xd6]);
    assert_eq!(d.register(true, 0x2c), 0);
    assert!(!d.interrupting());
    write(&d, &[0x2c, 0x00]);
    write(&d, &[0xd6]);
    assert_eq!(d.register(true, 0x2c), 0x60);
    assert!(d.interrupting());
}

#[test]
fn a_debug_peek_shows_the_byte_and_clears_nothing() {
    let d = dev();
    write(&d, &[0x02, 0x80]);
    let t = &d.target;
    t.address(A, Direction::Write);
    t.write(0x40 | 0x1a);
    t.address(A, Direction::Read);
    assert_eq!(t.peek(), 0x80);
    assert_eq!(t.peek(), 0x80, "not advanced");
    assert!(d.interrupting(), "not cleared");
    assert_eq!(t.read(), 0x80);
    t.read_ack(Ack::Nack);
    t.stop();
    assert!(!d.interrupting());
}

fn save(d: &St25r3916) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("nfc", CLASS.name).unwrap();
    let mut wr = StateWriter::new(shape);
    {
        let mut chunk = wr.chunk("nfc", CLASS.name, CLASS.version).unwrap();
        d.save(&mut chunk).unwrap();
    }
    wr.to_vec().unwrap()
}

fn restore(bytes: &[u8]) -> St25r3916 {
    let back = dev();
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("nfc", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    back
}

#[test]
fn a_snapshot_round_trips() {
    let d = dev();
    write(&d, &[0x02, 0x80]);
    write(&d, &[0xdf]);
    write(&d, &[0xd6]);
    write(&d, &[0xfb, 0x05, 0x33]);
    write(&d, &[0xfc, 0x04, 0x10]);
    // Every transfer mode, caught in the middle of the transfer.
    let modes: [&[u8]; 6] = [
        &[],
        &[0xfb, 0x40 | 0x1b],
        &[0x80, 0x01],
        &[0xc2],
        &[0xfc],
        &[0xfc, 0x04],
    ];
    for mode in modes {
        d.target.address(A, Direction::Write);
        for b in mode {
            d.target.write(*b);
        }
        let bytes = save(&d);
        let back = restore(&bytes);
        let restored = back.target.state.lock().clone();
        assert_eq!(restored, *d.target.state.lock());
        assert_eq!(back.interrupting(), d.interrupting());
        assert_eq!(save(&back), bytes);
    }
}

#[test]
fn a_restored_transfer_carries_on_where_it_stopped() {
    let d = dev();
    write(&d, &[0x02, 0x80]);
    d.target.address(A, Direction::Write);
    d.target.write(0x40 | 0x1a);
    let back = restore(&save(&d));
    assert!(back.interrupting());
    assert_eq!(back.target.address(A, Direction::Read), Ack::Ack);
    assert_eq!(back.target.read(), 0x80);
    back.target.read_ack(Ack::Nack);
    assert!(!back.interrupting());
}
