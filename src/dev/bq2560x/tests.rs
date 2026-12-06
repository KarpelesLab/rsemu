use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

const UNPLUGGED: Config = Config {
    address: DEFAULT_ADDRESS,
    part_number: DEFAULT_PART_NUMBER,
    status: 0,
    fault: 0,
    vbus_good: false,
    reg0c: false,
};

/// `REG08` with an adapter in, fast charging, power good.
const ADAPTER_FAST_CHARGE: u8 = 3 << 5 | 2 << 3 | PG_STAT;

fn charger(config: Config) -> Bq2560x {
    Bq2560x::with_bus(None, config)
}

fn write(d: &Bq2560x, bytes: &[u8]) {
    let t = &d.target;
    t.address(Address::Seven(t.config.address), Direction::Write);
    for b in bytes {
        assert_eq!(t.write(*b), Ack::Ack);
    }
    t.stop();
}

fn read(d: &Bq2560x, reg: u8, n: usize) -> alloc::vec::Vec<u8> {
    let t = &d.target;
    t.address(Address::Seven(t.config.address), Direction::Write);
    t.write(reg);
    t.address(Address::Seven(t.config.address), Direction::Read);
    let out = (0..n)
        .map(|_| {
            let b = t.read();
            t.read_ack(Ack::Ack);
            b
        })
        .collect();
    t.stop();
    out
}

/// Build through the property path, on a bus of its own.
fn from_props(props: Props) -> Result<Bq2560x> {
    Bq2560x::new(&props.with("bus", "i2c0"))
}

#[test]
fn it_answers_only_at_its_address() {
    let d = charger(UNPLUGGED);
    let t = &d.target;
    assert_eq!(t.address(Address::Seven(0x6b), Direction::Write), Ack::Ack);
    assert_eq!(t.address(Address::Seven(0x6a), Direction::Write), Ack::Nack);
    let moved = charger(Config {
        address: 0x6a,
        ..UNPLUGGED
    });
    assert_eq!(
        moved.target.address(Address::Seven(0x6a), Direction::Read),
        Ack::Ack
    );
}

#[test]
fn it_powers_up_with_the_data_sheets_values() {
    let d = charger(UNPLUGGED);
    assert_eq!(
        read(&d, 0x00, 8),
        [0x17, 0x1a, 0xa2, 0x22, 0x58, 0x9f, 0x66, 0x4c]
    );
}

#[test]
fn unplugged_it_reports_no_input_no_charge_and_no_fault() {
    let d = charger(UNPLUGGED);
    assert_eq!(read(&d, REG_STATUS, 3), [0, 0, 0]);
}

#[test]
fn it_names_its_part_and_the_board_can_name_another() {
    let d = charger(UNPLUGGED);
    assert_eq!((read(&d, REG_PART, 1)[0] >> 3) & 0xf, 2);
    let other = charger(Config {
        part_number: 8,
        ..UNPLUGGED
    });
    assert_eq!(read(&other, REG_PART, 1), [8 << 3]);
}

#[test]
fn a_multi_byte_write_programs_the_registers_in_order() {
    let d = charger(UNPLUGGED);
    write(&d, &[0x02, 0x2a, 0x11, 0x40, 0x80, 0x55, 0x0c]);
    assert_eq!(read(&d, 0x02, 6), [0x2a, 0x11, 0x40, 0x80, 0x55, 0x0c]);
    assert_eq!(read(&d, 0x00, 2), [0x17, 0x1a], "the others kept");
}

#[test]
fn a_read_without_a_register_goes_on_from_the_pointer() {
    let d = charger(UNPLUGGED);
    assert_eq!(read(&d, 0x03, 1), [0x22]);
    let t = &d.target;
    t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Read);
    assert_eq!(t.read(), 0x58, "register 04");
    assert_eq!(t.read(), 0x58, "not moved until the master takes the byte");
    t.stop();
}

#[test]
fn the_status_and_fault_registers_ignore_writes() {
    let d = charger(Config {
        status: ADAPTER_FAST_CHARGE,
        fault: 0x08,
        ..UNPLUGGED
    });
    write(&d, &[REG_STATUS, 0xff, 0xff]);
    assert_eq!(read(&d, REG_STATUS, 2), [ADAPTER_FAST_CHARGE, 0x08]);
    write(&d, &[REG_STATUS, 0x00, 0x00]);
    assert_eq!(read(&d, REG_STATUS, 2), [ADAPTER_FAST_CHARGE, 0x08]);
}

#[test]
fn the_supply_properties_land_in_their_fields() {
    let d = from_props(
        Props::new()
            .with("vbus-stat", 3u64)
            .with("chrg-stat", 2u64)
            .with("power-good", true)
            .with("vbus-good", true)
            .with("fault", 0x80u64),
    )
    .unwrap();
    assert_eq!(
        read(&d, REG_STATUS, 3),
        [3 << 5 | 2 << 3 | 1 << 2, 0x80, 0x80]
    );
}

#[test]
fn the_watchdog_kick_reads_back_as_zero() {
    let d = charger(UNPLUGGED);
    write(&d, &[REG_POWER_ON, 0x1a | WD_RST | 0x20]);
    assert_eq!(read(&d, REG_POWER_ON, 1), [0x3a]);
}

#[test]
fn only_the_interrupt_masks_of_register_0a_are_writable() {
    let d = charger(Config {
        vbus_good: true,
        ..UNPLUGGED
    });
    write(&d, &[REG_MASK, 0x7f]);
    assert_eq!(read(&d, REG_MASK, 1), [VBUS_GD | INT_MASKS]);
    write(&d, &[REG_MASK, 0x00]);
    assert_eq!(read(&d, REG_MASK, 1), [VBUS_GD], "the status bit stays");
}

#[test]
fn reg_rst_brings_back_the_power_on_values_and_reads_zero() {
    let d = charger(Config {
        reg0c: true,
        ..UNPLUGGED
    });
    write(&d, &[0x02, 0x2a]);
    write(&d, &[REG_MASK, 0x03]);
    write(&d, &[REG_EXTRA, 0x99]);
    write(&d, &[REG_PART, 0x40]);
    assert_eq!(read(&d, 0x02, 1), [0x2a], "without the bit: nothing");
    write(&d, &[REG_PART, REG_RST | 0x40]);
    assert_eq!(read(&d, 0x02, 1), [0xa2]);
    assert_eq!(read(&d, REG_MASK, 3), [0x00, 2 << 3, 0x00]);
}

#[test]
fn past_the_last_register_reads_are_ff_and_writes_are_dropped() {
    let d = charger(UNPLUGGED);
    write(&d, &[REG_EXTRA, 0x5a, 0x5a]);
    assert_eq!(read(&d, REG_PART, 3), [2 << 3, 0xff, 0xff]);
    write(&d, &[0xff, 0x01, 0x33]);
    assert_eq!(
        read(&d, 0xff, 2),
        [0xff, 0x33],
        "the pointer comes round to 00"
    );
}

#[test]
fn reg0c_adds_one_register_of_storage() {
    let d = charger(Config {
        reg0c: true,
        ..UNPLUGGED
    });
    assert_eq!(read(&d, REG_EXTRA, 2), [0x00, 0xff]);
    write(&d, &[REG_EXTRA, 0x5a, 0x77]);
    assert_eq!(read(&d, REG_EXTRA, 2), [0x5a, 0xff]);
}

#[test]
fn only_a_cold_reset_is_a_power_on() {
    let d = charger(UNPLUGGED);
    write(&d, &[0x04, 0x60]);
    d.target
        .address(Address::Seven(DEFAULT_ADDRESS), Direction::Write);
    d.reset(ResetKind::Warm);
    assert!(!d.target.state.lock().select, "the transfer is over");
    assert_eq!(read(&d, 0x04, 1), [0x60], "the charger kept its supply");
    d.reset(ResetKind::Cold);
    assert_eq!(read(&d, 0x04, 1), [0x58]);
}

#[test]
fn bad_properties_are_refused() {
    assert!(Bq2560x::new(&Props::new()).is_err(), "no bus");
    for (name, value) in [
        ("address", 0x80u64),
        ("part-number", 16),
        ("vbus-stat", 8),
        ("chrg-stat", 4),
        ("fault", 0x100),
    ] {
        assert!(
            from_props(Props::new().with(name, value)).is_err(),
            "{name}"
        );
    }
    assert!(from_props(Props::new().with("battery", 50u64)).is_err());
    assert!(from_props(Props::new()).is_ok());
}

#[test]
fn a_snapshot_round_trips() {
    let config = Config {
        reg0c: true,
        ..UNPLUGGED
    };
    let d = charger(config);
    write(&d, &[0x00, 0x3f, 0x3a, 0x91]);
    write(&d, &[REG_MASK, 0x02]);
    write(&d, &[REG_EXTRA, 0x42]);
    // Mid-transfer: addressed for a write, the register not yet named.
    d.target
        .address(Address::Seven(DEFAULT_ADDRESS), Direction::Write);
    let save = |d: &Bq2560x| {
        let mut shape = MachineShape::new();
        shape.add_device("charger", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("charger", CLASS.name, CLASS.version).unwrap();
            d.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&d);
    let back = charger(config);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("charger", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let restored = back.target.state.lock().clone();
    assert_eq!(restored, *d.target.state.lock());
    assert!(restored.select);
    assert_eq!(save(&back), bytes);
}
