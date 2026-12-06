use super::*;
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireIdAllocator};

fn power() -> Power {
    Power::with_signal(Arc::new(Signal::new()), String::from("test"))
}

/// Drive `port` high, the way a wire from the core would.
fn pulse(p: &Power, port: &str) {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let pin = p.sink(port, &[id]).expect("the controller has that pin");
    pin.sink.set_level(id, 0, Level::High);
    pin.sink.set_level(id, 0, Level::Low);
}

#[test]
fn a_poweroff_request_reaches_the_signal() {
    let p = power();
    assert_eq!(p.signal().peek(), None);
    pulse(&p, "off");
    assert_eq!(p.signal().peek(), Some(Request::Poweroff));
}

#[test]
fn the_first_request_wins() {
    // A shutdown path that asks for a reboot after asking to power off
    // must not get one.
    let p = power();
    pulse(&p, "off");
    pulse(&p, "reboot");
    assert_eq!(p.signal().peek(), Some(Request::Poweroff));
}

#[derive(Debug, Default)]
struct Probe {
    pulses: AtomicU32,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        if level.is_high() {
            self.pulses.fetch_add(1, Ordering::Relaxed);
        }
    }
}

#[test]
fn a_reboot_pulses_the_reset_line() {
    let p = power();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    p.connect("reset", WireSource::new(wire, id))
        .expect("a power controller drives reset");
    pulse(&p, "reboot");
    assert_eq!(probe.pulses.load(Ordering::Relaxed), 1);
    assert_eq!(p.signal().peek(), Some(Request::Reboot));
}

#[test]
fn a_pin_this_device_does_not_have_is_refused() {
    let p = power();
    let ids = WireIdAllocator::new();
    assert!(p.sink("sleep", &[ids.alloc()]).is_none());
    assert!(
        p.connect("off", {
            let id = ids.alloc();
            let wire = Wire::builder().source(id).build_shared();
            WireSource::new(wire, id)
        })
        .is_err()
    );
}

#[test]
fn a_reset_clears_a_pending_request() {
    let p = power();
    pulse(&p, "off");
    p.reset(ResetKind::Cold);
    assert_eq!(p.signal().peek(), None);
}
