use super::*;
use crate::core::sync::AtomicU32;

#[derive(Debug, Default)]
struct Toy {
    input: ResetInput,
    before: AtomicU32,
    resets: AtomicU32,
    releases: AtomicU32,
}

impl Resettable for Toy {
    fn reset_input(&self) -> &ResetInput {
        &self.input
    }
    fn before_reset_change(&self) {
        self.before.fetch_add(1, Ordering::Relaxed);
    }
    fn line_reset(&self) {
        assert!(self.input.held(), "the flag is set before the reset");
        self.resets.fetch_add(1, Ordering::Relaxed);
    }
    fn line_released(&self) {
        assert!(!self.input.held());
        self.releases.fetch_add(1, Ordering::Relaxed);
    }
}

#[test]
fn an_unwired_input_is_out_of_reset_and_a_drawn_wire_starts_held() {
    let toy = Arc::new(Toy::default());
    assert!(!toy.input.held());
    assert!(sink(&toy, "enable", &[]).is_none());

    let id = WireId::new(7);
    let pin = sink(&toy, RESET_PIN, &[id]).expect("reset");
    assert!(toy.input.held(), "every RESET bit resets to one");
    assert_eq!(toy.resets.load(Ordering::Relaxed), 1);

    pin.sink.set_level(id, pin.line, Level::High);
    assert_eq!(toy.resets.load(Ordering::Relaxed), 1, "no edge, no call");
    pin.sink.set_level(id, pin.line, Level::Low);
    assert!(!toy.input.held());
    assert_eq!(toy.releases.load(Ordering::Relaxed), 1);
    pin.sink.set_level(id, pin.line, Level::High);
    assert_eq!(toy.resets.load(Ordering::Relaxed), 2);
    assert_eq!(toy.before.load(Ordering::Relaxed), 3, "once per edge");
}

/// One chunk of `dev`'s state, as a machine's snapshot holds it.
fn chunk(dev: &dyn crate::core::device::Device) -> Vec<u8> {
    use crate::core::state::{MachineShape, StateReader, StateWriter};
    let class = dev.class();
    let mut shape = MachineShape::new();
    shape.add_device("dev", class.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("dev", class.name, class.version).unwrap();
        dev.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    reader.load_raw("dev").unwrap().2.to_vec()
}

/// Restoring the flag is not an edge, and makes the level the machine
/// then delivers again not one either.
#[test]
fn a_restored_level_is_taken_silently_and_its_redelivery_is_no_edge() {
    use crate::core::state::{MachineShape, StateReader, StateWriter};
    let save = |toy: &Toy| {
        let mut shape = MachineShape::new();
        shape.add_device("toy", "toy").unwrap();
        let mut w = StateWriter::new(shape);
        toy.input
            .save(&mut w.chunk("toy", "toy", 1).unwrap())
            .unwrap();
        w.to_vec().unwrap()
    };
    let load = |toy: &Toy, bytes: &[u8]| {
        let reader = StateReader::new(bytes).unwrap();
        let chunk = reader
            .load("toy", "toy", 1, &crate::core::state::Migrations::new())
            .unwrap();
        toy.input.load(&mut chunk.reader()).unwrap();
    };
    let id = WireId::new(7);
    let calls = |toy: &Toy| {
        (
            toy.before.load(Ordering::Relaxed),
            toy.resets.load(Ordering::Relaxed),
            toy.releases.load(Ordering::Relaxed),
        )
    };

    // Held when saved; released, in the machine that loads it.
    let held = Arc::new(Toy::default());
    let _ = sink(&held, RESET_PIN, &[id]).expect("reset");
    let toy = Arc::new(Toy::default());
    let pin = sink(&toy, RESET_PIN, &[id]).expect("reset");
    pin.sink.set_level(id, pin.line, Level::Low);
    let before = calls(&toy);
    load(&toy, &save(&held));
    assert!(toy.input.held());
    assert_eq!(calls(&toy), before, "the state is the chunk's: no reset");
    // `Machine::load` delivers the saved level to every sink.
    pin.sink.set_level(id, pin.line, Level::High);
    assert_eq!(calls(&toy), before, "and that finds nothing to do");

    // And the other way about.
    let released = Arc::new(Toy::default());
    let other = sink(&released, RESET_PIN, &[id]).expect("reset");
    other.sink.set_level(id, other.line, Level::Low);
    load(&toy, &save(&released));
    assert!(!toy.input.held());
    pin.sink.set_level(id, pin.line, Level::Low);
    assert_eq!(calls(&toy), before);
    // A real edge afterwards is one.
    pin.sink.set_level(id, pin.line, Level::High);
    assert_eq!(toy.resets.load(Ordering::Relaxed), before.1 + 1);
}

/// Every class with the pin, as the registry builds it: a block saved
/// while held restores as held into one that had been released — it
/// answers nothing, and the level a machine then delivers changes
/// nothing — and a block saved released restores as released into one
/// that was held, with its registers.
///
/// Each class has a round-trip test of its own, and each of them loads
/// into a block standing where the saved one stood: unwired, or released
/// alike. So none of them could see that the level was not in the chunk
/// and was left to the wires to say, which a block that restarts
/// something at its reset then took for a reset at the instant of the
/// load (`rp.pio`'s dividers).
#[test]
fn every_class_with_the_pin_restores_whether_it_is_held() {
    use crate::core::props::Props;
    let mut registry = crate::core::Registry::new();
    crate::dev::rp2::register_classes(&mut registry).unwrap();
    let classes: [(&str, Props); 22] = [
        ("rp.adc", Props::new()),
        ("rp.dma", Props::new()),
        ("rp.i2c", Props::new().with("bus", "i2c")),
        ("rp.pads", Props::new()),
        ("rp.pio", Props::new()),
        ("rp.pll", Props::new()),
        ("rp.pwm", Props::new()),
        ("rp.sha256", Props::new()),
        ("rp.spi", Props::new().with("bus", "spi")),
        ("rp.syscfg", Props::new()),
        ("rp.psm", Props::new()),
        ("rp.accessctrl", Props::new()),
        ("rp.busctrl", Props::new()),
        ("rp.tbman", Props::new()),
        ("rp.glitch-detector", Props::new()),
        ("rp.sysinfo", Props::new()),
        ("rp.timer", Props::new()),
        ("rp.trng", Props::new()),
        ("rp.uart", Props::new()),
        ("rp.usb", Props::new().with("bus", "usb")),
        ("rp.io-bank0", Props::new()),
        ("rp.io-qspi", Props::new()),
    ];
    let mut without = Vec::new();
    for (class, props) in &classes {
        let build = || {
            registry
                .create(class, props)
                .unwrap_or_else(|e| panic!("{class}: {e}"))
        };
        if build().sink(RESET_PIN, &[WireId::new(1)]).is_none() {
            without.push(*class);
            continue;
        }

        // Held, into released.
        let held = build();
        let _line = testkit::wire(&*held);
        let restored = build();
        let line = testkit::released(&*restored);
        crate::dev::rp2::round_trip(&*held, &*restored);
        assert_eq!(chunk(&*restored), chunk(&*held), "{class}: as saved");
        // What `Machine::load` does next: the saved level, to every sink.
        testkit::set(&line, true);
        assert_eq!(chunk(&*restored), chunk(&*held), "{class}: no reset");
        for offset in (0..0x40).step_by(4) {
            assert_eq!(testkit::rd(&*restored, offset), 0, "{class}: held");
        }

        // Released, into held.
        let released = build();
        let _line = testkit::released(&*released);
        let restored = build();
        let line = testkit::wire(&*restored);
        crate::dev::rp2::round_trip(&*released, &*restored);
        assert_eq!(chunk(&*restored), chunk(&*released), "{class}: as saved");
        testkit::set(&line, false);
        assert_eq!(chunk(&*restored), chunk(&*released), "{class}");
        testkit::assert_reset_registers(&*restored, &*released);
    }
    // The three that share `sysctl`'s code and have no bit in `RESETS`.
    assert_eq!(without, ["rp.psm", "rp.accessctrl", "rp.glitch-detector"]);
}

#[test]
fn a_pin_does_not_keep_its_device_alive() {
    let toy = Arc::new(Toy::default());
    let weak = Arc::downgrade(&toy);
    let _ = sink(&toy, RESET_PIN, &[WireId::new(1)]);
    drop(toy);
    assert!(weak.upgrade().is_none(), "the pair is not a cycle");
}
