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

/// The build options and registry of the family this watchdog belongs to.
fn platform_family() -> (crate::machine::BuildOptions, crate::core::Registry) {
    let mut catalog = crate::machine::Catalog::new();
    crate::dev::platform::register(&mut catalog).expect("the platform family composes");
    (catalog.build_options(), catalog.registry().clone())
}

/// A whole-board reset a device asks for is carried out by `run_for` too, not
/// only by `run_quantum`. The CLI and every frontend drive the machine through
/// `run_until`; the navi's hot reboot used to be ignored there, leaving the
/// guest spinning where it asked to be reset.
#[test]
fn run_for_honours_a_requested_board_reset() {
    const TEXT: &str = r#"machine "resettable" {
  osc tick = 1000 Hz
  object wdt "watchdog.pin" { clock = tick, timeout = 10, scope = "machine" }
}"#;
    let (options, registry) = platform_family();
    let mut machine = crate::machine::build("resettable.machine", TEXT, &registry, &options)
        .expect("a watchdog and a clock are a machine");
    let request = alloc::sync::Arc::clone(machine.reset_request().expect("the machine's request"));
    request.request();
    machine
        .run_for(crate::core::clock::GlobalTime::from_nanos(5_000_000))
        .expect("runs");
    assert_eq!(
        request.take(),
        None,
        "the run took the request and reset the board"
    );
    // The run consumed the request, so the caller reads the count instead.
    assert_eq!(machine.requested_resets(), 1);
    assert_eq!(
        machine.last_requested_reset(),
        Some(crate::core::device::ResetKind::Warm)
    );
    // A wake outranks a warm request made in the same quantum, and it is one
    // reset, not two.
    request.request();
    request.request_wake();
    machine
        .run_for(crate::core::clock::GlobalTime::from_nanos(5_000_000))
        .expect("runs");
    assert_eq!(machine.requested_resets(), 2);
    assert_eq!(
        machine.last_requested_reset(),
        Some(crate::core::device::ResetKind::Wake)
    );
    // A reset the caller performs itself is not a requested one.
    machine.reset(crate::core::device::ResetKind::Warm);
    assert_eq!(machine.requested_resets(), 2);
    // Nor does a run in which nothing asked.
    machine
        .run_for(crate::core::clock::GlobalTime::from_nanos(5_000_000))
        .expect("runs");
    assert_eq!(machine.requested_resets(), 2);
}

/// Two machines built from one options value have a reset request each: the
/// options' host-object table is shared between them, and a request filed
/// there was taken by whichever ran a quantum boundary first.
#[test]
fn machines_built_from_one_options_value_reset_independently() {
    const TEXT: &str = r#"machine "resettable" {
  osc tick = 1000 Hz
  object wdt "watchdog.pin" { clock = tick, timeout = 10, scope = "machine" }
}"#;
    let (options, registry) = platform_family();
    let build = || {
        crate::machine::build("resettable.machine", TEXT, &registry, &options)
            .expect("a watchdog and a clock are a machine")
    };
    let mut asked = build();
    let mut other = build();
    let request = alloc::sync::Arc::clone(asked.reset_request().expect("a request"));
    assert!(!alloc::sync::Arc::ptr_eq(
        &request,
        other.reset_request().expect("a request")
    ));
    assert!(
        crate::core::device::MachineReset::open(&options.realize.hosts)
            .map(|shared| !alloc::sync::Arc::ptr_eq(&shared, &request))
            .unwrap_or(true),
        "the request is not filed in the shared table"
    );
    request.request();
    // The other machine runs first and must leave the request where it is.
    other
        .run_for(crate::core::clock::GlobalTime::from_nanos(1_000_000))
        .expect("runs");
    assert_eq!(other.requested_resets(), 0);
    asked
        .run_for(crate::core::clock::GlobalTime::from_nanos(1_000_000))
        .expect("runs");
    assert_eq!(asked.requested_resets(), 1);
    assert_eq!(other.requested_resets(), 0);

    // A chip-scoped request is the machine's own just the same.
    request.request_scope("wdt");
    other
        .run_for(crate::core::clock::GlobalTime::from_nanos(1_000_000))
        .expect("runs");
    assert_eq!(
        request.take_scopes(),
        alloc::vec![alloc::string::String::from("wdt")],
        "still pending for the machine it was made on"
    );
}
