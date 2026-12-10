use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::Mutex;

fn dev() -> Npm1300 {
    Npm1300::with_bus(None)
}

fn dev_with(f: impl FnOnce(&mut Config)) -> Npm1300 {
    let mut cfg = Config::default();
    f(&mut cfg);
    Npm1300::from_config(cfg, None)
}

/// A write transfer: the 16-bit address, high byte first, then `data`.
fn write(d: &Npm1300, a: u16, data: &[u8]) {
    let t = &d.core;
    assert_eq!(
        t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Write),
        Ack::Ack
    );
    let [hi, lo] = a.to_be_bytes();
    assert_eq!(t.write(hi), Ack::Ack);
    assert_eq!(t.write(lo), Ack::Ack);
    for b in data {
        assert_eq!(t.write(*b), Ack::Ack);
    }
    t.stop();
}

/// A read transfer: the address written, a repeated start, `n` bytes.
fn read(d: &Npm1300, a: u16, n: usize) -> Vec<u8> {
    let t = &d.core;
    t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Write);
    let [hi, lo] = a.to_be_bytes();
    t.write(hi);
    t.write(lo);
    assert_eq!(
        t.address(Address::Seven(DEFAULT_ADDRESS), Direction::Read),
        Ack::Ack
    );
    let mut out = Vec::new();
    for i in 0..n {
        out.push(t.read());
        t.read_ack(if i + 1 == n { Ack::Nack } else { Ack::Ack });
    }
    t.stop();
    out
}

fn read1(d: &Npm1300, a: u16) -> u8 {
    read(d, a, 1)[0]
}

/// A 10-bit result from its MSB register and the LSB pair at `shift`.
fn result(d: &Npm1300, msb: u16, lsbs: u16, shift: u8) -> u16 {
    (u16::from(read1(d, msb)) << 2) | u16::from((read1(d, lsbs) >> shift) & 3)
}

/// A net that records what the part drives.
#[derive(Debug, Default)]
struct Probe(Mutex<Vec<Level>>);
impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.0.lock().push(level);
    }
}

impl Probe {
    /// The level last driven; a net starts low and a source that drives
    /// the level it already has is not heard.
    fn last(&self) -> Option<Level> {
        Some(self.0.lock().last().copied().unwrap_or(Level::Low))
    }
}

fn probe(d: &Npm1300, port: &str) -> Arc<Probe> {
    let probe = Arc::new(Probe::default());
    let id = WireId(1);
    let wire = crate::core::wire::Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    d.connect(port, WireSource::new(wire, id)).unwrap();
    d.announce(port);
    probe
}

/// 250 µs at the default 1 MHz domain.
const TCONV: u64 = 250;

#[test]
fn it_answers_at_0x6b_with_sixteen_bit_addresses_and_reset_values() {
    let d = dev();
    assert_eq!(
        d.core.address(Address::Seven(0x6a), Direction::Write),
        Ack::Nack
    );
    assert_eq!(read1(&d, reg::BCHGISETMSB), 0x08);
    // A burst read moves through consecutive registers.
    assert_eq!(
        read(&d, 0x0310, 8),
        [0xbb, 0x01, 0xa4, 0x02, 0x54, 0x01, 0x3b, 0x01]
    );
    assert_eq!(read1(&d, 0x0201), 0x01, "VBUSINILIM0: 100 mA");
    assert_eq!(read1(&d, reg::SHPHLDCONFIG), 0x03);
    assert_eq!(read(&d, 0x060f, 5), [1; 5], "pulled down");
    assert_eq!(read1(&d, reg::ADCNTCRSEL), 0x01);
    // A burst write too; tasks read zero, an empty bank reads zero.
    write(&d, 0x0e01, &[0x5a, 0xa5]);
    assert_eq!(read(&d, reg::SCRATCH0, 2), [0x5a, 0xa5]);
    assert_eq!(read1(&d, reg::TASKSWRESET), 0);
    write(&d, 0x0c00, &[0xff]);
    assert_eq!(read1(&d, 0x0c00), 0);
    // VBUS and charger status from the supply: no VBUS, battery present.
    assert_eq!(read1(&d, reg::VBUSINSTATUS), 0);
    assert_eq!(read1(&d, reg::USBCDETECTSTATUS), 0);
    assert_eq!(read1(&d, reg::BCHGCHARGESTATUS), 0x01);
    // The bucks are up by VSET: 1.8 V and 3.3 V.
    assert_eq!(read(&d, reg::BUCK1VOUTSTATUS, 2), [8, 23]);
    assert_eq!(read1(&d, reg::BUCKSTATUS), 0x44);
}

#[test]
fn events_set_and_clear_and_drive_the_interrupt_gpio() {
    let d = dev();
    let irq = probe(&d, "gpio1");
    // GPIO1 as the interrupt output (GPIOMODE 5).
    write(&d, reg::GPIOMODE0 + 1, &[5]);
    assert_eq!(irq.last(), Some(Level::Low));
    // An event with its interrupt disabled does not assert.
    write(&d, reg::EVENTSVBUSIN0SET, &[0x01]);
    assert_eq!(read(&d, reg::EVENTSVBUSIN0SET, 2), [0x01, 0x01]);
    assert!(!d.interrupting());
    // Enabling it does.
    write(&d, reg::EVENTSVBUSIN0SET + 2, &[0x03]);
    assert_eq!(read(&d, reg::EVENTSVBUSIN0SET + 2, 2), [0x03, 0x03]);
    assert!(d.interrupting());
    assert_eq!(irq.last(), Some(Level::High));
    assert_eq!(read1(&d, reg::GPIOSTATUS) & 0x02, 0x02);
    // Clearing the event releases it; the mask bits stay.
    write(&d, reg::EVENTSVBUSIN0SET + 1, &[0x01]);
    assert_eq!(read1(&d, reg::EVENTSVBUSIN0SET), 0);
    assert_eq!(irq.last(), Some(Level::Low));
    write(&d, reg::EVENTSVBUSIN0SET + 3, &[0x01]);
    assert_eq!(read1(&d, reg::EVENTSVBUSIN0SET + 2), 0x02);
    // Undefined bits are not stored.
    write(&d, reg::EVENTSBCHARGER2SET, &[0xff]);
    assert_eq!(read1(&d, reg::EVENTSBCHARGER2SET), 0x07);
    // Plugging VBUS raises its event and shows in the status.
    write(&d, reg::EVENTSVBUSIN0SET + 2, &[0x01]);
    d.set_vbus(true);
    assert_eq!(read1(&d, reg::EVENTSVBUSIN0SET), 0x01);
    assert_eq!(read1(&d, reg::VBUSINSTATUS), 0x01);
    assert_eq!(read1(&d, reg::USBCDETECTSTATUS), 0x01);
    assert_eq!(irq.last(), Some(Level::High));
}

#[test]
fn an_adc_task_writes_its_result_and_event_after_the_conversion_time() {
    let d = dev_with(|c| c.supply.battery_mv = 3700);
    let irq = probe(&d, "gpio0");
    write(&d, reg::GPIOMODE0, &[5]);
    write(
        &d,
        reg::EVENTSADCSET + 2,
        &[adc_event::VBAT | adc_event::IBAT],
    );
    write(&d, reg::ADCIBATMEASEN, &[1]);
    write(&d, reg::TASKVBATMEASURE, &[1]);
    assert_eq!(d.next_event_tick(), Some(TCONV));
    // Not before the conversion time.
    d.advance_to(TCONV - 1);
    assert_eq!(read1(&d, reg::EVENTSADCSET), 0);
    assert_eq!(read1(&d, reg::ADCVBATRESULTMSB), 0);
    assert_eq!(irq.last(), Some(Level::Low));
    d.advance_to(TCONV);
    assert_eq!(read1(&d, reg::EVENTSADCSET), adc_event::VBAT);
    assert_eq!(irq.last(), Some(Level::High));
    // 3.7 V of 5.0 V full scale.
    let k = result(&d, reg::ADCVBATRESULTMSB, reg::ADCGP0RESULTLSBS, 0);
    assert_eq!(k, 757);
    assert_eq!(u32::from(k) * 5000 / 1023, 3699);
    // The IBAT follows the VBAT: on the battery, 50 mA of 1 A × 1.12.
    d.advance_to(2 * TCONV);
    assert_eq!(
        read1(&d, reg::EVENTSADCSET),
        adc_event::VBAT | adc_event::IBAT
    );
    assert_eq!(read1(&d, reg::ADCIBATMEASSTATUS), 0x04, "discharging");
    let i = result(&d, reg::ADCVBAT2RESULTMSB, reg::ADCGP1RESULTLSBS, 4);
    assert_eq!(u32::from(i) * 1120 / 1023, 50);
    assert_eq!(d.next_event_tick(), None);
    // Acknowledging releases the pin.
    write(&d, reg::EVENTSADCSET + 1, &[0xff]);
    assert_eq!(irq.last(), Some(Level::Low));
}

#[test]
fn queued_measurements_run_one_after_another_and_repeats_are_lost() {
    let d = dev_with(|c| {
        c.supply.die_temp = 30_000;
        c.supply.battery_temp = 25_000;
    });
    // VBAT, NTC and die temperature in one burst write, as a driver does.
    write(&d, reg::TASKVBATMEASURE, &[1, 1, 1]);
    // A repeat while the first is running is lost.
    write(&d, reg::TASKVBATMEASURE, &[1]);
    d.advance_to(3 * TCONV - 1);
    assert_eq!(
        read1(&d, reg::EVENTSADCSET),
        adc_event::VBAT | adc_event::NTC
    );
    d.advance_to(3 * TCONV);
    assert_eq!(
        read1(&d, reg::EVENTSADCSET),
        adc_event::VBAT | adc_event::NTC | adc_event::TEMP
    );
    assert_eq!(d.next_event_tick(), None, "the repeat was lost");
    // 25 °C on a β thermistor at its nominal value: half scale.
    assert_eq!(
        result(&d, reg::ADCNTCRESULTMSB, reg::ADCGP0RESULTLSBS, 2),
        512
    );
    // 30 °C: (394.67 − 30) / 0.7926.
    assert_eq!(
        result(&d, reg::ADCTEMPRESULTMSB, reg::ADCGP0RESULTLSBS, 4),
        460
    );
}

#[test]
fn the_thermistor_code_agrees_with_the_reset_thresholds() {
    // For a β 3380 thermistor NTCCOOL (0x292), NTCWARM (0x151) and NTCHOT
    // (0xED) are 10, 45 and 60 °C, and NTCCOLD (0x2ED) is a little above 0.
    assert!(ntc_code(10_000, 3380).abs_diff(0x292) <= 3);
    assert!(ntc_code(45_000, 3380).abs_diff(0x151) <= 3);
    assert!(ntc_code(60_000, 3380).abs_diff(0xed) <= 3);
    assert!(ntc_code(0, 3380).abs_diff(0x2ed) <= 8);
    // DIETEMPSTOP 0x168 is about 110 °C.
    assert_eq!(die_code(109_340), 0x168);
}

#[test]
fn burst_vbat_vbus_and_vsys_land_in_their_registers() {
    let d = dev_with(|c| {
        c.supply.vbus = true;
        c.supply.vbus_mv = 5000;
    });
    write(&d, reg::ADCCONFIG, &[0x02]);
    write(&d, reg::TASKVBATMEASURE, &[1]);
    write(&d, reg::TASKVSYSMEASURE, &[1]);
    write(&d, reg::TASKVBUS7MEASURE, &[1]);
    d.advance_to(4 * TCONV - 1);
    assert_eq!(
        read1(&d, reg::EVENTSADCSET),
        0,
        "a burst is four conversions"
    );
    d.advance_to(6 * TCONV);
    assert_eq!(
        read1(&d, reg::EVENTSADCSET),
        adc_event::VBAT | adc_event::VSYS | adc_event::VBUS
    );
    for i in 0..3 {
        assert_eq!(
            result(
                &d,
                reg::ADCVBAT0RESULTMSB + i,
                reg::ADCGP1RESULTLSBS,
                2 * i as u8
            ),
            777
        );
    }
    assert_eq!(read1(&d, reg::ADCVBATRESULTMSB), 0, "single-shot untouched");
    assert_eq!(
        result(&d, reg::ADCVSYSRESULTMSB, reg::ADCGP0RESULTLSBS, 6),
        802
    );
    assert_eq!(
        result(&d, reg::ADCVBAT3RESULTMSB, reg::ADCGP1RESULTLSBS, 6),
        682
    );
}

#[test]
fn delayed_and_automatic_vbat_are_timed() {
    let d = dev();
    // 4 ms + 2 ms × 3.
    write(&d, reg::ADCDELTIMCONF, &[3]);
    write(&d, reg::TASKDELAYEDVBATMEASURE, &[1]);
    d.advance_to(10_000 + TCONV - 1);
    assert_eq!(read1(&d, reg::EVENTSADCSET), 0);
    d.advance_to(10_000 + TCONV);
    assert_eq!(read1(&d, reg::EVENTSADCSET), adc_event::VBAT);
    write(&d, reg::EVENTSADCSET + 1, &[0xff]);
    // Automatic: one a 1024 ms.
    write(&d, reg::ADCCONFIG, &[0x01]);
    let start = d.current_tick();
    d.advance_to(start + 1_024_000 + TCONV);
    assert_eq!(read1(&d, reg::EVENTSADCSET), adc_event::VBAT);
    assert_eq!(d.next_event_tick(), Some(start + 2_048_000));
    write(&d, reg::ADCCONFIG, &[0x00]);
    assert_eq!(d.next_event_tick(), None);
}

#[test]
fn the_charger_follows_vbus_the_enable_and_the_battery() {
    let d = dev_with(|c| c.supply.battery_mv = 2700);
    write(&d, reg::EVENTSBCHARGER1SET + 2, &[0x3f]);
    // Enabled but no VBUS: idle.
    write(&d, reg::BCHGENABLESET, &[1]);
    assert_eq!(read(&d, reg::BCHGENABLESET, 2), [1, 1]);
    assert_eq!(read1(&d, reg::BCHGCHARGESTATUS), 0x01);
    d.set_vbus(true);
    assert_eq!(read1(&d, reg::BCHGCHARGESTATUS), 0x01 | 0x04, "trickle");
    assert_eq!(read1(&d, reg::EVENTSBCHARGER1SET), charger_event::TRICKLE);
    // Up to 4.2 V termination at 3.9 V: constant current.
    write(&d, reg::BCHGVTERM, &[8]);
    d.set_battery_mv(3900);
    assert_eq!(read1(&d, reg::BCHGCHARGESTATUS), 0x01 | 0x08);
    write(&d, reg::TASKIBATMEASURE, &[1]);
    d.advance_to(TCONV);
    assert_eq!(read1(&d, reg::ADCIBATMEASSTATUS), 0x0f);
    // 32 mA of 32 × 1.25 mA full scale.
    assert_eq!(
        result(&d, reg::ADCVBAT2RESULTMSB, reg::ADCGP1RESULTLSBS, 4),
        818
    );
    d.set_battery_mv(4200);
    assert_eq!(read1(&d, reg::BCHGCHARGESTATUS), 0x01 | 0x02, "completed");
    assert_eq!(
        read1(&d, reg::EVENTSBCHARGER1SET),
        charger_event::TRICKLE | charger_event::CC | charger_event::COMPLETED
    );
    write(&d, reg::BCHGENABLECLR, &[1]);
    assert_eq!(read1(&d, reg::BCHGCHARGESTATUS), 0x01);
}

#[test]
fn bucks_and_load_switches_drive_their_rails() {
    let d = dev_with(|c| c.vset_mv = [0, 3300]);
    let buck1 = probe(&d, "buck1");
    let ldsw2 = probe(&d, "ldsw2");
    assert_eq!(d.rails(), [false, true, false, false]);
    assert_eq!(buck1.last(), Some(Level::Low));
    write(&d, reg::BUCK1ENASET, &[1]);
    assert_eq!(buck1.last(), Some(Level::High));
    assert_eq!(read1(&d, reg::BUCKSTATUS) & 0x04, 0x04);
    // Software takes BUCK1's voltage: 3.0 V.
    write(&d, reg::BUCK1NORMVOUT, &[20]);
    write(&d, reg::BUCKSWCTRLSEL, &[1]);
    assert_eq!(read1(&d, reg::BUCK1VOUTSTATUS), 20);
    write(&d, reg::BUCK1ENACLR, &[1]);
    assert_eq!(buck1.last(), Some(Level::Low));
    // LDSW2 as an LDO.
    write(&d, 0x0809, &[1]);
    write(&d, reg::TASKLDSW1SET + 2, &[1]);
    assert_eq!(ldsw2.last(), Some(Level::High));
    assert_eq!(read1(&d, reg::LDSWSTATUS), 0x18);
}

#[test]
fn ship_mode_powers_off_until_vbus_or_the_button() {
    let d = dev();
    let ship = probe(&d, SHIP_PIN);
    let buck1 = probe(&d, "buck1");
    assert_eq!(ship.last(), Some(Level::Low));
    write(&d, reg::SCRATCH0, &[0x42]);
    write(&d, reg::BCHGISETMSB, &[100]);
    write(&d, reg::TASKENTERSHIPMODE, &[1]);
    assert!(d.is_shipped());
    assert_eq!(ship.last(), Some(Level::High));
    assert_eq!(buck1.last(), Some(Level::Low));
    // No VDDIO: the part does not answer.
    assert_eq!(
        d.core
            .address(Address::Seven(DEFAULT_ADDRESS), Direction::Write),
        Ack::Nack
    );
    // A short press does nothing; one held 96 ms wakes it.
    let pin = d.sink(SHPHLD_PIN, &[]).unwrap();
    pin.sink.set_level(WireId::NONE, 0, Level::Low);
    d.advance_to(50_000);
    pin.sink.set_level(WireId::NONE, 0, Level::High);
    assert_eq!(d.next_event_tick(), None);
    pin.sink.set_level(WireId::NONE, 0, Level::Low);
    d.advance_to(50_000 + 96_000 - 1);
    assert!(d.is_shipped());
    d.advance_to(50_000 + 96_000);
    assert!(!d.is_shipped());
    assert_eq!(ship.last(), Some(Level::Low));
    assert_eq!(buck1.last(), Some(Level::High));
    // An internal reset: registers back, scratch kept, the cause logged.
    assert_eq!(read1(&d, reg::BCHGISETMSB), 0x08);
    assert_eq!(read1(&d, reg::SCRATCH0), 0x42);
    assert_eq!(read1(&d, reg::RSTCAUSE), rst_cause::SHIPMODEEXIT);
    write(&d, reg::TASKCLRERRLOG, &[1]);
    assert_eq!(read1(&d, reg::RSTCAUSE), 0);
    assert_eq!(read1(&d, reg::SCRATCH0), 0x42);
}

#[test]
fn ship_waits_for_vbus_to_go_and_vbus_wakes_it() {
    let d = dev_with(|c| c.supply.vbus = true);
    let ship = probe(&d, SHIP_PIN);
    write(&d, reg::TASKENTERSHIPMODE, &[1]);
    assert!(!d.is_shipped());
    d.set_vbus(false);
    assert!(d.is_shipped());
    assert_eq!(ship.last(), Some(Level::High));
    d.set_vbus(true);
    assert!(!d.is_shipped());
    assert_eq!(ship.last(), Some(Level::Low));
}

#[test]
fn hibernate_wakes_on_its_timer_and_swreset_power_cycles() {
    let d = dev();
    let buck2 = probe(&d, "buck2");
    // Two counts of 16 ms.
    write(&d, reg::TIMERHIBYTE, &[0, 0, 2]);
    write(&d, reg::TIMERTARGETSTROBE, &[1]);
    assert_eq!(read1(&d, reg::TIMERSTATUS), 0x02);
    write(&d, reg::TASKENTERHIBERNATE, &[1]);
    assert!(d.is_shipped());
    d.advance_to(32_000 - 1);
    assert!(d.is_shipped());
    d.advance_to(32_000);
    assert!(!d.is_shipped());
    assert_eq!(buck2.last(), Some(Level::High));
    // TASKSWRESET: 100 ms off, then reset with the cause.
    write(&d, reg::TASKCLRERRLOG, &[1]);
    write(&d, reg::TASKSWRESET, &[1]);
    assert_eq!(buck2.last(), Some(Level::Low));
    assert!(!d.is_shipped());
    let at = d.current_tick();
    d.advance_to(at + 100_000);
    assert_eq!(buck2.last(), Some(Level::High));
    assert_eq!(read1(&d, reg::RSTCAUSE), rst_cause::SWRESET);
}

#[test]
fn the_button_raises_press_and_release_while_on() {
    let d = dev();
    let pin = d.sink(SHPHLD_PIN, &[]).unwrap();
    pin.sink.set_level(WireId::NONE, 0, Level::Low);
    assert_eq!(read1(&d, reg::SHPHLDSTATUS), 0);
    pin.sink.set_level(WireId::NONE, 0, Level::High);
    assert_eq!(read1(&d, reg::SHPHLDSTATUS), 1);
    assert_eq!(
        read1(&d, reg::EVENTSSHPHLDSET),
        shphld_event::PRESS | shphld_event::RELEASE
    );
}

#[test]
fn inspection_has_no_side_effects() {
    let d = dev();
    write(&d, reg::TASKVBATMEASURE, &[1]);
    let before = d.core.state.lock().clone();
    for a in 0..0x1000u16 {
        let _ = d.register(a);
    }
    let _ = d.core.peek();
    let _ = d.interrupting();
    let _ = d.rails();
    assert_eq!(*d.core.state.lock(), before);
}

fn save(d: &Npm1300) -> Vec<u8> {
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
    let d = dev();
    write(&d, reg::EVENTSADCSET + 2, &[0xff]);
    write(&d, reg::ADCIBATMEASEN, &[1]);
    write(&d, reg::TASKVBATMEASURE, &[1, 1]);
    d.set_battery_mv(3555);
    d.set_vbus(true);
    d.advance_to(100);
    // Mid-transfer: the address half written.
    d.core
        .address(Address::Seven(DEFAULT_ADDRESS), Direction::Write);
    d.core.write(0x05);
    let bytes = save(&d);
    let back = dev();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("pmic", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let restored = back.core.state.lock().clone();
    assert_eq!(restored, *d.core.state.lock());
    assert_eq!(hash(&save(&back)), hash(&bytes));
    // Both go on to finish the same conversions.
    d.core.stop();
    back.core.stop();
    d.advance_to(10 * TCONV);
    back.advance_to(10 * TCONV);
    assert_eq!(back.register(reg::EVENTSADCSET), 0x43);
    assert_eq!(hash(&save(&back)), hash(&save(&d)));
}

#[test]
fn a_warm_reset_leaves_the_part_and_a_cold_one_is_its_power_on() {
    let d = dev();
    write(&d, reg::SCRATCH0, &[0x11]);
    write(&d, reg::BUCK1ENACLR, &[1]);
    d.set_battery_mv(3333);
    d.reset(ResetKind::Warm);
    assert_eq!(read1(&d, reg::SCRATCH0), 0x11);
    assert!(!d.rails()[0]);
    d.reset(ResetKind::Cold);
    assert_eq!(read1(&d, reg::SCRATCH0), 0);
    assert!(d.rails()[0]);
    assert_eq!(d.core.state.lock().supply.battery_mv, 3333);
}

#[test]
fn properties_are_validated() {
    let p = Props::new().with("buck1-mv", 1234u64);
    assert!(Npm1300::new(&p).is_err());
    let p = Props::new()
        .with("buck1-mv", 2700u64)
        .with("buck2-mv", 0u64)
        .with("battery-mv", 4000u64)
        .with("vbus", true);
    let d = Npm1300::new(&p).unwrap();
    assert_eq!(d.rails(), [true, false, false, false]);
    assert_eq!(read1(&d, reg::VBUSINSTATUS), 1);
    assert_eq!(read1(&d, reg::BUCK1VOUTSTATUS), 17);
}
