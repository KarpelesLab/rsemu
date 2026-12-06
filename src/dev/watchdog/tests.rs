use super::*;

#[test]
fn an_expiry_is_reported_on_the_log_port() {
    let port = Arc::new(crate::host::chardev::CharPort::new());
    let mut w = PinWatchdog::with_timeout(100);
    Arc::get_mut(&mut w.shared).unwrap().log =
        Some(Arc::clone(&port) as Arc<dyn crate::host::chardev::CharDevice>);
    w.shared.kick(true);
    w.shared.advance_to(99);
    assert!(port.drain().is_empty());
    w.shared.advance_to(100);
    let line = String::from_utf8(port.drain()).unwrap();
    assert_eq!(
        line,
        "watchdog: no kick for 100 ticks, reset at tick 100 (expiry 1)\n"
    );
}

#[test]
fn it_waits_for_the_first_kick_then_fires_when_the_kicks_stop() {
    let w = PinWatchdog::with_timeout(100);
    w.shared.advance_to(10_000);
    assert_eq!(w.fired(), 0, "disarmed until kicked");
    w.shared.kick(true);
    w.shared.advance_to(10_050);
    w.shared.kick(false);
    w.shared.advance_to(10_140);
    assert_eq!(w.fired(), 0, "kicked in time");
    w.shared.advance_to(10_150);
    assert_eq!(w.fired(), 1, "100 ticks after the last edge");
    w.shared.advance_to(20_000);
    assert_eq!(w.fired(), 1, "disarmed again after firing");
}

#[test]
fn a_held_level_is_not_a_kick() {
    let w = PinWatchdog::with_timeout(100);
    w.shared.kick(true);
    w.shared.advance_to(90);
    w.shared.kick(true);
    w.shared.advance_to(100);
    assert_eq!(w.fired(), 1);
}

#[test]
fn a_forgotten_timeout_is_reported_as_missing_and_a_zero_one_as_out_of_range() {
    use crate::core::props::Value;
    let missing = PinWatchdog::new(&Props::new()).unwrap_err();
    let text = alloc::format!("{missing}");
    assert!(
        text.contains("missing required property `timeout`"),
        "{text}"
    );
    assert!(!text.contains("out of range"), "{text}");
    let zero = PinWatchdog::new(&Props::new().with("timeout", Value::Uint(0))).unwrap_err();
    let text = alloc::format!("{zero}");
    assert!(text.contains("out of range"), "{text}");
    assert!(PinWatchdog::new(&Props::new().with("timeout", Value::Uint(1))).is_ok());
}

#[test]
fn the_deadline_is_the_next_event() {
    let w = PinWatchdog::with_timeout(100);
    assert_eq!(w.next_event_tick(), None);
    w.shared.advance_to(5);
    w.shared.kick(true);
    assert_eq!(w.next_event_tick(), Some(105));
}
