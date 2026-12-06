use super::*;

/// A device with nothing but a gate, which is all these tests need.
#[derive(Debug)]
struct Toy {
    gate: ClockGate,
    resets: AtomicBool,
}

impl Gated for Toy {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        self.resets.store(true, Ordering::Relaxed);
    }
}

fn toy() -> Arc<Toy> {
    Arc::new(Toy {
        gate: ClockGate::new(),
        resets: AtomicBool::new(false),
    })
}

#[test]
fn an_unwired_gate_is_clocked() {
    // The whole reason every board written before the gate keeps working.
    let toy = toy();
    assert!(toy.gate.clocked());
    assert!(toy.gate.live());
}

#[test]
fn a_wired_gate_starts_shut() {
    // An `xxENR` bit resets low, so a board that drew the wire gets a
    // peripheral whose clock its firmware has to switch on.
    let toy = toy();
    let pin = sink(&toy, ENABLE_PIN, &[WireId::new(1)]).expect("the gate offers `enable`");
    assert!(!toy.gate.clocked(), "drawing the wire is the assertion");
    pin.sink.set_level(WireId::new(1), 0, Level::High);
    assert!(toy.gate.clocked());
    pin.sink.set_level(WireId::new(1), 0, Level::Low);
    assert!(!toy.gate.clocked());
}

#[test]
fn the_enable_pin_goes_through_the_device() {
    /// A device that counts its clock: it sees the level it had before
    /// recording the new one.
    #[derive(Debug)]
    struct Counter {
        gate: ClockGate,
        seen: Mutex<Vec<(bool, bool)>>,
    }

    impl Gated for Counter {
        fn clock_gate(&self) -> &ClockGate {
            &self.gate
        }

        fn gate_enable(&self, high: bool) {
            self.seen.lock().push((self.gate.clocked(), high));
            self.gate.set_enable(high);
        }
    }

    let counter = Arc::new(Counter {
        gate: ClockGate::new(),
        seen: Mutex::with_rank(LockRank::DEVICE, Vec::new()),
    });
    let pin = sink(&counter, ENABLE_PIN, &[WireId::new(1)]).expect("`enable`");
    for level in [Level::High, Level::High, Level::Low] {
        pin.sink.set_level(WireId::new(1), 0, level);
    }
    assert_eq!(
        *counter.seen.lock(),
        [(false, true), (true, true), (true, false)],
        "every level the wire delivers, with the one before it"
    );
    assert!(!counter.gate.clocked());
}

#[test]
fn the_reset_pin_resets_on_its_rising_edge_only() {
    let toy = toy();
    let pin = sink(&toy, RESET_PIN, &[WireId::new(2)]).expect("the gate offers `reset`");
    assert!(!toy.gate.in_reset());
    // A reset wire that nobody drives leaves the block alone, and an
    // `enable` nobody drew stays clocked, so the block is live.
    assert!(toy.gate.live());
    pin.sink.set_level(WireId::new(2), 0, Level::High);
    assert!(toy.resets.load(Ordering::Relaxed), "the edge did the work");
    assert!(toy.gate.in_reset());
    assert!(!toy.gate.live(), "a block held in reset answers nothing");
    toy.resets.store(false, Ordering::Relaxed);
    pin.sink.set_level(WireId::new(2), 0, Level::High);
    assert!(
        !toy.resets.load(Ordering::Relaxed),
        "a level that did not move is not an edge"
    );
    pin.sink.set_level(WireId::new(2), 0, Level::Low);
    assert!(
        toy.gate.live(),
        "and the block comes back when it is let go"
    );
}

#[test]
fn a_port_that_is_not_a_gate_pin_is_not_claimed() {
    // The device's own `sink` has to see its own pins.
    let toy = toy();
    assert!(sink(&toy, "irq", &[WireId::new(3)]).is_none());
}

#[test]
fn a_pin_does_not_keep_its_device_alive() {
    // The pin holds the device weakly and the device holds the pin
    // strongly; dropping the device has to drop both.
    let toy = toy();
    let weak = Arc::downgrade(&toy);
    let _ = sink(&toy, ENABLE_PIN, &[WireId::new(1)]);
    drop(toy);
    assert!(weak.upgrade().is_none(), "the pair is not a cycle");
}
