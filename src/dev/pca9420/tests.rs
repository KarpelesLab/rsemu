use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn dev() -> Pca9420 {
    Pca9420::with_bus(None, DEFAULT_ADDRESS)
}

fn write(d: &Pca9420, bytes: &[u8]) {
    let t = &d.target;
    assert_eq!(
        t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Write),
        Ack::Ack
    );
    for b in bytes {
        assert_eq!(t.write(*b), Ack::Ack);
    }
    t.stop();
}

fn read(d: &Pca9420, reg: u8, n: usize) -> Vec<u8> {
    let t = &d.target;
    t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Write);
    t.write(reg);
    t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Read);
    let mut out = Vec::new();
    for i in 0..n {
        out.push(t.read());
        t.read_ack(if i + 1 == n { Ack::Nack } else { Ack::Ack });
    }
    t.stop();
    out
}

#[test]
fn it_answers_only_at_its_own_address() {
    let d = dev();
    let t = &d.target;
    assert_eq!(t.address(Address::Seven(0x60), Direction::Write), Ack::Nack);
    assert_eq!(t.address(Address::Seven(0x61), Direction::Read), Ack::Ack);
    let moved = Pca9420::with_bus(None, 0x62);
    assert_eq!(
        moved.target.address(Address::Seven(0x61), Direction::Write),
        Ack::Nack
    );
}

#[test]
fn a_driver_reads_back_the_charger_and_regulator_setup_it_wrote() {
    let d = dev();
    for (reg, v) in [
        (0x09, 0x40),
        (0x0c, 0x02),
        (0x10, 0xa8),
        (0x11, 0x3f),
        (0x17, 0x01),
        (0x21, 0x0f),
        (0x22, 0x80),
        (0x31, 0x2c),
    ] {
        assert_eq!(read(&d, reg, 1), [0], "{reg:#04x} resets to zero");
        write(&d, &[reg, v]);
        assert_eq!(read(&d, reg, 1), [v], "{reg:#04x}");
    }
}

#[test]
fn the_pointer_moves_on_after_every_byte_and_wraps() {
    let d = dev();
    write(&d, &[0x23, 0x2c, 0x45, 0x2c]);
    assert_eq!(read(&d, 0x23, 3), [0x2c, 0x45, 0x2c]);
    // 0x00 is DEV_INFO, read-only: the write wraps onto it and is dropped,
    // and a read wraps onto it too.
    write(&d, &[0xff, 0x11, 0x22, 0x33]);
    assert_eq!(d.register(0x00), 0, "0xFF wraps to 0x00");
    assert_eq!(d.register(0x01), 0, "and on to TOP_INT, also read-only");
    assert_eq!(
        d.register(0x02),
        0,
        "and SUB_INT0, which a write only clears"
    );
    d.set_register(DEV_INFO, 0x22);
    assert_eq!(read(&d, 0xff, 2), [0x11, 0x22]);
}

#[test]
fn the_charger_status_reads_zero_and_cannot_be_written() {
    let d = dev();
    write(&d, &[CHG_STATUS_1, 0xff, 0xff, 0xff, 0x5a]);
    assert_eq!(read(&d, CHG_STATUS_1, 4), [0, 0, 0, 0x5a]);
    d.set_register(CHG_STATUS_1, 0xc0);
    assert_eq!(read(&d, CHG_STATUS_1, 1), [0xc0], "the board's to give");
}

#[test]
fn a_press_latches_the_on_flag_and_holds_int_low_until_it_is_written_back() {
    let d = dev();
    assert!(!d.interrupting());
    d.set_on_key(true);
    assert!(d.on_key());
    assert!(d.interrupting());
    assert_eq!(read(&d, SUB_INT0, 1), [INT_ON_KEY]);
    assert!(d.interrupting(), "reading the flag does not acknowledge it");
    write(&d, &[SUB_INT0, !INT_ON_KEY]);
    assert!(d.interrupting(), "other bits written back leave it");
    write(&d, &[SUB_INT0, INT_ON_KEY]);
    assert!(!d.interrupting());
    assert_eq!(read(&d, SUB_INT0, 1), [0]);
}

#[test]
fn holding_and_releasing_the_key_latch_nothing_more() {
    let d = dev();
    d.set_on_key(true);
    write(&d, &[SUB_INT0, INT_ON_KEY]);
    d.set_on_key(true);
    assert!(!d.interrupting(), "still held: not a second press");
    d.set_on_key(false);
    assert!(!d.on_key());
    assert!(!d.interrupting(), "a release is not flagged");
    d.set_on_key(true);
    assert!(d.interrupting(), "the next press is");
}

#[test]
fn a_masked_flag_is_latched_without_the_interrupt() {
    let d = dev();
    write(&d, &[SUB_INT0_MSK, INT_ON_KEY]);
    d.set_on_key(true);
    assert!(!d.interrupting());
    assert_eq!(read(&d, SUB_INT0, 1), [INT_ON_KEY], "pending all the same");
    write(&d, &[SUB_INT0_MSK, 0x00]);
    assert!(d.interrupting(), "unmasking lets it through");
}

#[test]
fn the_on_pin_is_the_key_active_low() {
    let d = dev();
    let pin = d.sink(ON_PIN, &[]).expect("an input pin");
    assert!(d.sink("off", &[]).is_none());
    pin.sink.set_level(WireId::NONE, pin.line, Level::High);
    assert!(!d.on_key());
    assert!(!d.interrupting());
    pin.sink.set_level(WireId::NONE, pin.line, Level::Low);
    assert!(d.on_key(), "pulled to ground");
    assert!(d.interrupting());
    pin.sink.set_level(WireId::NONE, pin.line, Level::High);
    assert!(!d.on_key());
    assert!(d.interrupting(), "until acknowledged");
}

#[test]
fn a_register_given_no_behaviour_is_plain_storage() {
    let d = dev();
    assert_eq!(read(&d, 0x71, 1), [0]);
    d.set_on_key(true);
    assert_eq!(read(&d, 0x71, 1), [0], "the key does not show there");
    write(&d, &[0x71, 0x80]);
    assert_eq!(read(&d, 0x71, 1), [0x80]);
    d.set_register(0x71, 0x01);
    assert_eq!(read(&d, 0x71, 1), [0x01], "unless the board puts it there");
}

#[test]
fn top_int_summarises_the_flags_and_cannot_be_written() {
    let d = dev();
    write(&d, &[TOP_INT, 0xff]);
    assert_eq!(read(&d, TOP_INT, 1), [0]);
    d.set_on_key(true);
    assert_eq!(read(&d, TOP_INT, 1), [TOP_SYS]);
    d.set_register(SUB_INT1, 0x01);
    d.set_register(SUB_INT2, 0x08);
    assert_eq!(read(&d, TOP_INT, 1), [TOP_SYS | TOP_CHG | TOP_SW]);
    d.set_register(SUB_INT2, 0x02);
    assert_eq!(d.register(TOP_INT), TOP_SYS | TOP_CHG | TOP_LDO);
    write(&d, &[SUB_INT0, 0xff, 0xff, 0xff, 0xff, 0xff]);
    assert_eq!(read(&d, TOP_INT, 1), [0], "clear once every flag is");
}

#[test]
fn the_charger_and_regulator_flags_clear_on_write_and_drive_int_unmasked() {
    let d = dev();
    write(&d, &[SUB_INT1, 0x7f]);
    write(&d, &[SUB_INT2, 0x0f]);
    assert_eq!(read(&d, SUB_INT1, 1), [0], "a write only clears");
    assert_eq!(read(&d, SUB_INT2, 1), [0]);
    assert!(!d.interrupting());
    write(&d, &[SUB_INT1_MSK, 0x01]);
    d.set_register(SUB_INT1, 0x01);
    assert!(!d.interrupting(), "masked");
    d.set_register(SUB_INT2, 0x04);
    assert!(d.interrupting(), "SUB_INT2 is unmasked");
    write(&d, &[SUB_INT2, 0x04]);
    assert!(!d.interrupting());
    assert_eq!(
        read(&d, SUB_INT1, 1),
        [0x01],
        "still pending under its mask"
    );
}

#[test]
fn the_read_only_registers_ignore_writes() {
    let d = dev();
    for reg in [DEV_INFO, CHG_STATUS_0, CHG_STATUS_3, REG_STATUS] {
        write(&d, &[reg, 0x5a]);
        assert_eq!(read(&d, reg, 1), [0], "{reg:#04x}");
        d.set_register(reg, 0x5a);
        assert_eq!(read(&d, reg, 1), [0x5a], "{reg:#04x}: the board's to give");
    }
}

#[test]
fn a_reset_clears_the_registers_and_leaves_the_key_as_the_board_holds_it() {
    let d = dev();
    write(&d, &[0x10, 0xa8]);
    d.set_on_key(true);
    d.reset(ResetKind::Cold);
    assert_eq!(d.register(0x10), 0);
    assert!(!d.interrupting(), "the flag is gone");
    assert!(d.on_key(), "still held");
    d.set_on_key(true);
    assert!(!d.interrupting(), "and held is not pressed");
}

#[test]
fn a_snapshot_round_trips() {
    let d = dev();
    write(&d, &[0x10, 0xa8, 0x3f]);
    write(&d, &[SUB_INT0_MSK, 0x1f]);
    d.set_on_key(true);
    // Mid-transfer: the pointer set, the register not yet written.
    d.target
        .address(Address::Seven(DEFAULT_ADDRESS), Direction::Write);
    let save = |d: &Pca9420| {
        let mut shape = MachineShape::new();
        shape.add_device("pmic", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("pmic", CLASS.name, CLASS.version).unwrap();
            d.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&d);
    let back = dev();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("pmic", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let restored = back.target.state.lock().clone();
    assert_eq!(restored, *d.target.state.lock());
    assert!(back.interrupting(), "the pending press came with it");
    assert_eq!(save(&back), bytes);
}
