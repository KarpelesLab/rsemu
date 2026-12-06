use super::*;
use crate::core::props::Value;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

const ADDR: Address = Address::Seven(DEFAULT_ADDRESS);

fn gauge_on(battery: Battery) -> Stc3115 {
    Stc3115::with_bus(None, DEFAULT_ADDRESS, battery)
}

fn gauge() -> Stc3115 {
    gauge_on(Battery::DEFAULT)
}

fn write(d: &Stc3115, reg: u8, data: &[u8]) {
    let t = &d.target;
    t.address(ADDR, Direction::Write);
    t.write(reg);
    for b in data {
        t.write(*b);
    }
    t.stop();
}

fn read(d: &Stc3115, reg: u8, n: usize) -> alloc::vec::Vec<u8> {
    let t = &d.target;
    t.address(ADDR, Direction::Write);
    t.write(reg);
    t.address(ADDR, Direction::Read);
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

fn run(d: &Stc3115, ticks: u64) {
    d.target.state.lock().advance(ticks, d.target.battery);
}

fn word(bytes: &[u8], reg: usize) -> u16 {
    u16::from_le_bytes([bytes[reg], bytes[reg + 1]])
}

#[test]
fn it_answers_only_its_own_address() {
    let d = gauge();
    let t = &d.target;
    assert_eq!(t.address(ADDR, Direction::Write), Ack::Ack);
    assert_eq!(t.address(Address::Seven(0x71), Direction::Write), Ack::Nack);
    let d = Stc3115::with_bus(None, 0x33, Battery::DEFAULT);
    assert_eq!(d.target.address(ADDR, Direction::Read), Ack::Nack);
    assert_eq!(
        d.target.address(Address::Seven(0x33), Direction::Read),
        Ack::Ack
    );
}

#[test]
fn it_powers_up_with_its_identity_and_pordet_set() {
    let d = gauge();
    assert_eq!(read(&d, 0x18, 1), [0x14]);
    assert_eq!(read(&d, 0x01, 1)[0] & 0x18, 0x10, "PORDET, not BATFAIL");
    assert_eq!(read(&d, 0x00, 1), [0], "the gauge is stopped");
}

#[test]
fn the_configuration_registers_power_up_with_the_data_sheet_defaults() {
    // DocID023755 Rev 9, Table 12: REG_CC_CNF 395, REG_VM_CNF 321,
    // REG_ALARM_SOC 0x02, REG_ALARM_VOLTAGE 0xAA, REG_CURRENT_THRES 0x0A,
    // REG_RELAX_COUNT and REG_RELAX_MAX 0x78.
    let d = gauge();
    let r = read(&d, 0x0f, 9);
    assert_eq!(word(&r, 0), 395);
    assert_eq!(word(&r, 2), 321);
    assert_eq!(r[4..], [0x02, 0xaa, 0x0a, 0x78, 0x78]);
    // A driver's configuration replaces them; a cold start brings them back.
    write(&d, 0x0f, &[0x4d, 0x01, 0x41, 0x01, 0x04]);
    assert_eq!(read(&d, 0x0f, 5), [0x4d, 0x01, 0x41, 0x01, 0x04]);
    d.reset(ResetKind::Cold);
    assert_eq!(read(&d, 0x0f, 9), r);
}

#[test]
fn the_identity_cannot_be_written() {
    let d = gauge();
    write(&d, 0x18, &[0xff, 0x5a]);
    assert_eq!(read(&d, 0x18, 2), [0x14, 0x5a], "0x19 is storage");
}

#[test]
fn a_driver_clears_pordet_and_its_ram_and_ocv_table_read_back() {
    let d = gauge();
    write(&d, 0x01, &[0x03]);
    assert_eq!(read(&d, 0x01, 1), [0x03]);
    write(&d, 0x20, &[0xa9, 0x53, 0x01, 0x02]);
    assert_eq!(read(&d, 0x20, 4), [0xa9, 0x53, 0x01, 0x02]);
    let curve: alloc::vec::Vec<u8> = (0x80..0x90).collect();
    write(&d, 0x30, &curve);
    assert_eq!(read(&d, 0x30, 16), curve);
}

#[test]
fn the_pointer_wraps_from_the_last_register_to_the_first() {
    let d = gauge();
    write(&d, 0x3f, &[0x77, 0x08]);
    assert_eq!(read(&d, 0x3f, 2), [0x77, 0x08], "0x3f, then REG_MODE");
    assert_eq!(read(&d, 0x00, 1), [0x08]);
}

#[test]
fn stopped_it_converts_nothing() {
    let d = gauge();
    run(&d, 4 * TICKS_PER_CONVERSION);
    assert_eq!(
        read(&d, 0x00, 15),
        [0, 0x10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    );
}

#[test]
fn starting_the_gauge_leaves_the_first_results_at_once() {
    let d = gauge();
    write(&d, 0x00, &[0x19]);
    let r = read(&d, 0x00, 15);
    assert_eq!(r[0], 0x19);
    assert_eq!(word(&r, REG_COUNTER), 0);
    assert_eq!(word(&r, REG_SOC), 75 * 512);
    assert_ne!(word(&r, REG_VOLTAGE), 0);
}

#[test]
fn running_it_converts_every_half_second_and_reports_the_battery() {
    let d = gauge();
    write(&d, 0x00, &[0x19]);
    run(&d, TICKS_PER_CONVERSION - 1);
    assert_eq!(read(&d, 0x04, 2), [0, 0], "not yet");
    run(&d, 1);
    assert_eq!(read(&d, 0x04, 2), [1, 0]);
    run(&d, 2 * TICKS_PER_CONVERSION + 1);
    // The one-go read a driver does: registers 0 to 14.
    let r = read(&d, 0x00, 15);
    assert_eq!(word(&r, REG_COUNTER), 3);
    assert_eq!(word(&r, REG_SOC), 75 * 512);
    assert_eq!(word(&r, REG_CURRENT), 0);
    // Back to millivolts at the data sheet's LSBs (DocID023755 Rev 9,
    // §7.2.2 and Table 12): 2.20 mV for REG_VOLTAGE, here as the
    // fixed-point 9011 / 4096 = 2.19995, and 0.55 mV for REG_OCV.
    let mv = u32::from(word(&r, REG_VOLTAGE)) * 9011 / 4096;
    assert!((3945..=3950).contains(&mv), "{mv}");
    let ocv = u32::from(word(&r, REG_OCV)) * 55 / 100;
    assert!((3945..=3950).contains(&ocv), "{ocv}");
    assert_eq!(r[REG_TEMPERATURE], 25);
}

#[test]
fn the_battery_properties_reach_the_registers() {
    let d = gauge_on(Battery {
        millivolts: 4200,
        percent: 100,
        celsius: -10,
        current: -300,
    });
    write(&d, 0x00, &[0x10]);
    let r = read(&d, 0x00, 15);
    assert_eq!(word(&r, REG_SOC), 100 * 512);
    assert_eq!(word(&r, REG_CURRENT) as i16, -300);
    assert_eq!(word(&r, REG_VOLTAGE), 1909, "4200 mV / 2.2 mV");
    assert_eq!(r[REG_TEMPERATURE] as i8, -10);
    assert_eq!(word(&r, REG_OCV), 7636, "4200 mV / 0.55 mV");
}

#[test]
fn a_written_state_of_charge_lasts_until_the_next_conversion() {
    let d = gauge();
    write(&d, 0x00, &[0x10]);
    write(&d, 0x02, &[0x00, 0x20]);
    assert_eq!(read(&d, 0x02, 2), [0x00, 0x20]);
    run(&d, TICKS_PER_CONVERSION);
    assert_eq!(word(&read(&d, 0x02, 2), 0), 75 * 512);
}

#[test]
fn stopping_the_gauge_holds_the_counter_and_restarting_clears_it() {
    let d = gauge();
    write(&d, 0x00, &[0x10]);
    run(&d, 2 * TICKS_PER_CONVERSION + 100);
    write(&d, 0x00, &[0x00]);
    run(&d, 5 * TICKS_PER_CONVERSION);
    assert_eq!(read(&d, 0x04, 2), [2, 0], "held");
    write(&d, 0x00, &[0x10]);
    assert_eq!(read(&d, 0x04, 2), [0, 0], "cleared");
    run(&d, TICKS_PER_CONVERSION - 100);
    assert_eq!(read(&d, 0x04, 2), [0, 0], "the part of a period is gone");
}

#[test]
fn the_conversion_counter_wraps_at_sixteen_bits() {
    let d = gauge();
    write(&d, 0x00, &[0x10]);
    run(&d, 0x1_0002 * TICKS_PER_CONVERSION);
    assert_eq!(read(&d, 0x04, 2), [2, 0]);
}

#[test]
fn writing_pordet_is_a_soft_reset() {
    let d = gauge();
    write(&d, 0x01, &[0x03]);
    write(&d, 0x20, &[0xa9, 0x53]);
    write(&d, 0x00, &[0x10]);
    run(&d, 3 * TICKS_PER_CONVERSION);
    write(&d, 0x01, &[0x10]);
    let r = read(&d, 0x00, 0x30);
    let mut fresh = [0u8; 0x30];
    fresh[REG_CTRL] = 0x10;
    fresh[0x0f..0x19]
        .copy_from_slice(&[0x8b, 0x01, 0x41, 0x01, 0x02, 0xaa, 0x0a, 0x78, 0x78, 0x14]);
    assert_eq!(r, fresh);
    run(&d, 3 * TICKS_PER_CONVERSION);
    assert_eq!(read(&d, 0x04, 2), [0, 0], "and the gauge is stopped");
}

#[test]
fn only_a_cold_reset_powers_it_up_again() {
    let d = gauge();
    write(&d, 0x01, &[0x03]);
    write(&d, 0x00, &[0x10]);
    run(&d, TICKS_PER_CONVERSION);
    d.reset(ResetKind::Warm);
    assert_eq!(read(&d, 0x00, 2), [0x10, 0x03]);
    assert_eq!(read(&d, 0x04, 2), [1, 0]);
    d.reset(ResetKind::Cold);
    assert_eq!(read(&d, 0x00, 2), [0x00, 0x10]);
    assert_eq!(read(&d, 0x04, 2), [0, 0]);
}

#[test]
fn the_battery_defaults_and_its_ranges_come_from_the_properties() {
    let parse = |p: Props| {
        let mut r = p.reader();
        let b = Battery::from_props(&mut r)?;
        r.finish()?;
        Ok::<_, Error>(b)
    };
    assert_eq!(parse(Props::new()).unwrap(), Battery::DEFAULT);
    let b = parse(
        Props::new()
            .with("voltage", Value::Uint(3300))
            .with("charge", Value::Uint(5))
            .with("temperature", Value::Int(-20))
            .with("current", Value::Int(-1234)),
    )
    .unwrap();
    assert_eq!(
        b,
        Battery {
            millivolts: 3300,
            percent: 5,
            celsius: -20,
            current: -1234
        }
    );
    assert!(parse(Props::new().with("voltage", Value::Uint(9001))).is_err());
    assert!(parse(Props::new().with("charge", Value::Uint(101))).is_err());
    assert!(parse(Props::new().with("temperature", Value::Int(128))).is_err());
    assert!(parse(Props::new().with("current", Value::Int(40_000))).is_err());
    assert!(Stc3115::new(&Props::new()).is_err(), "no bus");
}

#[test]
fn a_snapshot_round_trips() {
    let d = gauge();
    write(&d, 0x01, &[0x03]);
    write(&d, 0x20, &[0xa9, 0x53, 0x42]);
    write(&d, 0x00, &[0x19]);
    run(&d, 2 * TICKS_PER_CONVERSION + 1234);
    // Mid-transfer: the pointer set, the data still to come.
    d.target.address(ADDR, Direction::Write);
    let save = |d: &Stc3115| {
        let mut shape = MachineShape::new();
        shape.add_device("gauge", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("gauge", CLASS.name, CLASS.version).unwrap();
            d.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&d);
    let back = gauge();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("gauge", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let restored = back.target.state.lock().clone();
    assert_eq!(restored, *d.target.state.lock());
    assert_eq!(restored.since, 1234);
    assert_eq!(save(&back), bytes);
}
