use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn dev(variant: Variant) -> Axp192 {
    Axp192::with_bus(None, variant)
}

fn write(d: &Axp192, bytes: &[u8]) {
    let t = &d.pmic;
    assert_eq!(
        t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Write),
        Ack::Ack
    );
    for b in bytes {
        assert_eq!(t.write(*b), Ack::Ack);
    }
    t.stop();
}

fn read(d: &Axp192, r: u8, n: usize) -> Vec<u8> {
    let t = &d.pmic;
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

#[test]
fn the_register_defaults_follow_the_variant() {
    let a = dev(Variant::Axp192);
    assert_eq!(read(&a, reg::OUTPUT_CTRL, 1), [0x0f]);
    assert_eq!(read(&a, reg::DCDC2_V, 1), [0x16]);
    assert_eq!(read(&a, reg::DCDC1_V, 3), [0x68, 0x48, 0xcf]);
    assert_eq!(read(&a, reg::PEK, 1), [0x5d]);
    assert_eq!(read(&a, reg::IRQ_EN1, 4), [0xd8, 0xff, 0x3b, 0xc1]);
    assert_eq!(read(&a, reg::ADC_EN1, 2), [0x83, 0x80]);
    assert_eq!(read(&a, 0x35, 1), [0x22]);
    assert_eq!(read(&a, 0x90, 2), [0x07, 0xa0]);
    assert_eq!(read(&a, 0x06, 4), [0xf0, 0x0f, 0x00, 0xff]);
    assert_eq!(a.rail_mv(Rail::Dcdc1), Some((true, 3300)));
    assert_eq!(a.rail_mv(Rail::Dcdc2), Some((false, 1250)));
    assert_eq!(a.rail_mv(Rail::Dcdc3), Some((true, 2500)));
    assert_eq!(a.rail_mv(Rail::Ldo2), Some((true, 3000)));
    assert_eq!(a.rail_mv(Rail::Ldo3), Some((true, 3300)));
    assert_eq!(a.rail_mv(Rail::Ldo4), None);

    let b = dev(Variant::Axp173);
    assert_eq!(read(&b, reg::OUTPUT_CTRL, 1), [0x0f]);
    assert_eq!(read(&b, 0x35, 1), [0], "no backup battery");
    assert_eq!(read(&b, 0x90, 2), [0, 0], "no GPIOs");
    write(&b, &[0x90, 0x55]);
    assert_eq!(read(&b, 0x90, 1), [0]);
    assert_eq!(b.rail_mv(Rail::Ldo4), Some((true, 2500)));
    assert_eq!(b.rail_mv(Rail::Dcdc3), None);
}

#[test]
fn a_voltage_set_reads_back_and_drives_its_rail() {
    let d = dev(Variant::Axp192);
    // LDO2 2.8 V, LDO3 3.0 V (the backlight); DC-DC1 3.35 V.
    write(&d, &[reg::LDO23_V, 0xac]);
    write(&d, &[reg::DCDC1_V, 106]);
    assert_eq!(read(&d, reg::LDO23_V, 1), [0xac]);
    assert_eq!(d.rail_mv(Rail::Ldo2), Some((true, 2800)));
    assert_eq!(d.rail_mv(Rail::Ldo3), Some((true, 3000)));
    assert_eq!(d.rail_mv(Rail::Dcdc1), Some((true, 3350)));
    // DC-DC2 on through 10h, which mirrors into 12h and back.
    write(&d, &[reg::EXTEN_DCDC2, 0x01]);
    assert_eq!(read(&d, reg::OUTPUT_CTRL, 1), [0x1f]);
    write(&d, &[reg::OUTPUT_CTRL, 0x5b]);
    assert_eq!(read(&d, reg::EXTEN_DCDC2, 1)[0] & 0x05, 0x05);
    assert_eq!(d.rail_mv(Rail::Ldo2), Some((false, 2800)));
}

#[test]
fn the_adc_reads_the_board_supply_while_enabled() {
    let props = Props::new()
        .with("battery-mv", 4004u64)
        .with("discharge-ma", 120u64)
        .with("vbus-mv", 5100u64)
        .with("vbus-ma", 300u64)
        .with("die-temp", 400u64);
    let d = Axp192::new(&props).unwrap();
    // 4004 mV / 1.1 = 3640 = 0xE38.
    assert_eq!(read(&d, reg::BAT_V, 2), [0xe3, 0x08]);
    // The current and VBUS channels are off at reset (82h = 83h).
    assert_eq!(read(&d, reg::BAT_DISCHARGE_I, 2), [0, 0]);
    assert_eq!(read(&d, reg::VBUS_V, 2), [0, 0]);
    write(&d, &[reg::ADC_EN1, 0xff]);
    // 120 mA / 0.5 = 240 = 0b0_0111_1000_0 -> 7, 0x10.
    assert_eq!(read(&d, reg::BAT_DISCHARGE_I, 2), [7, 0x10]);
    assert_eq!(read(&d, reg::BAT_CHARGE_I, 2), [0, 0]);
    // 5100 / 1.7 = 3000 = 0xBB8.
    assert_eq!(read(&d, reg::VBUS_V, 2), [0xbb, 0x08]);
    // 300 / 0.375 = 800 = 0x320.
    assert_eq!(read(&d, reg::VBUS_I, 2), [0x32, 0x00]);
    // 40.0 C = (400 + 1447) = 1847 = 0x737.
    assert_eq!(read(&d, reg::TEMP, 2), [0x73, 0x07]);
    // VBUS present and usable, from it at start-up.
    assert_eq!(read(&d, reg::POWER_STATUS, 1), [0b0011_1001]);
    assert_eq!(read(&d, reg::CHARGE_STATUS, 1), [1 << 5]);
    let power = read(&d, reg::BAT_POWER, 3);
    assert_eq!(
        u32::from_be_bytes([0, power[0], power[1], power[2]]),
        3640 * 240
    );
    write(&d, &[reg::BAT_V, 0, 0]);
    assert_eq!(read(&d, reg::BAT_V, 1), [0xe3], "read-only");
}

#[test]
fn a_short_and_a_long_press_raise_their_flags_on_irq() {
    let hosts = crate::core::hosts::HostObjects::new();
    let pmic = pek::open(&hosts, "pek").unwrap();
    pmic.configure(Config::default());
    let d = Axp192 {
        pmic: Arc::clone(&pmic),
        bus: None,
    };
    assert!(!d.pmic.interrupting());
    let sink = pek::sink(&pmic);
    sink.deliver(&[1]);
    d.advance_to(300);
    sink.deliver(&[0]);
    assert!(d.pmic.interrupting(), "42h enables both at reset");
    assert_eq!(read(&d, reg::IRQ_STAT3, 1), [irq3::PEK_SHORT]);
    write(&d, &[reg::IRQ_STAT3, irq3::PEK_SHORT]);
    assert!(!d.pmic.interrupting());

    // 36h = 5Dh: long press at 1.5 s; auto power-off on, at 6 s.
    sink.deliver(&[1]);
    assert_eq!(d.next_event_tick(), Some(1800));
    d.advance_to(1799);
    assert!(!d.pmic.interrupting());
    d.advance_to(1800);
    assert_eq!(read(&d, reg::IRQ_STAT3, 1), [irq3::PEK_LONG]);
    sink.deliver(&[0]);
    assert_eq!(
        read(&d, reg::IRQ_STAT3, 1),
        [irq3::PEK_LONG],
        "a long press is not also a short one"
    );
    // Masked: latched, no IRQ.
    write(&d, &[reg::IRQ_STAT3, 0xff]);
    write(&d, &[reg::IRQ_EN3, 0x00]);
    sink.deliver(&[1, 0]);
    assert!(!d.pmic.interrupting());
    assert_eq!(read(&d, reg::IRQ_STAT3, 1), [irq3::PEK_SHORT]);
}

#[test]
fn shutdown_turns_the_rails_off_and_the_key_brings_them_back() {
    let d = dev(Variant::Axp192);
    write(&d, &[reg::SHUTDOWN, 0xc6]);
    assert!(d.pmic.is_off());
    assert_eq!(d.rail_mv(Rail::Dcdc1), Some((false, 3300)));
    // 36h = 5Dh: power-on after 512 ms held.
    d.pmic.set_key(true);
    d.advance_to(511);
    assert!(d.pmic.is_off());
    d.advance_to(512);
    assert!(!d.pmic.is_off());
    assert_eq!(read(&d, reg::OUTPUT_CTRL, 1), [0x0f]);
    d.pmic.set_key(false);
    assert!(!d.pmic.interrupting(), "the power-on press is spent");

    // Held to the power-off time, the part shuts itself down.
    d.pmic.set_key(true);
    d.advance_to(512 + 6000);
    assert!(d.pmic.is_off());
}

#[test]
fn the_coulomb_counter_clears_and_its_strobes_read_zero() {
    let d = dev(Variant::Axp192);
    write(&d, &[reg::COULOMB_CHARGE, 1, 2, 3, 4, 5, 6, 7, 8]);
    assert_eq!(read(&d, reg::COULOMB_CHARGE, 8), [1, 2, 3, 4, 5, 6, 7, 8]);
    write(&d, &[reg::COULOMB_CTRL, 0xa0]);
    assert_eq!(read(&d, reg::COULOMB_CHARGE, 8), [0; 8]);
    assert_eq!(read(&d, reg::COULOMB_CTRL, 1), [0x80]);
}

fn save(d: &Axp192) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("pmic", CLASS.name).unwrap();
    let mut wr = StateWriter::new(shape);
    {
        let mut chunk = wr.chunk("pmic", CLASS.name, CLASS.version).unwrap();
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
    let d = dev(Variant::Axp173);
    write(&d, &[reg::LDO23_V, 0xaa]);
    d.pmic.set_key(true);
    d.advance_to(700);
    // Mid-transfer: the pointer set, the register not yet written.
    d.pmic
        .address(Address::Seven(DEFAULT_ADDRESS), Direction::Write);
    let bytes = save(&d);
    let back = dev(Variant::Axp173);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("pmic", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let restored = back.pmic.state.lock().clone();
    assert_eq!(restored, *d.pmic.state.lock());
    assert_eq!(hash(&save(&back)), hash(&bytes));
    // The held key goes on to its long press in both.
    d.advance_to(1500);
    back.advance_to(1500);
    assert!(back.pmic.interrupting());
    assert_eq!(hash(&save(&back)), hash(&save(&d)));
}

#[test]
fn a_warm_reset_keeps_the_rails_and_a_cold_one_keeps_the_buffer() {
    let d = dev(Variant::Axp192);
    write(&d, &[reg::LDO23_V, 0x00]);
    write(&d, &[0x06, 0x42]);
    d.reset(ResetKind::Warm);
    assert_eq!(read(&d, reg::LDO23_V, 1), [0x00]);
    d.reset(ResetKind::Cold);
    assert_eq!(read(&d, reg::LDO23_V, 1), [0xcf]);
    assert_eq!(read(&d, 0x06, 1), [0x42]);
}
