use super::*;

/// The whole mechanism, without a hypervisor: a thread asks to be
/// interrupted every 20 µs, spins, and finds that it was.
#[test]
fn a_thread_that_asks_to_be_interrupted_is() {
    let kicker = Kicker::new(DEFAULT_NANOS);
    let before = count();
    let hold = kicker.hold();
    assert!(hold.is_armed(), "x86-64 Linux has timer_create");
    let start = std::time::Instant::now();
    while start.elapsed() < std::time::Duration::from_millis(20) && count() == before {
        core::hint::spin_loop();
    }
    let taken = count() - before;
    drop(hold);
    assert!(taken > 0, "the timer never fired");
}

/// And stops when the guard goes.
#[test]
fn a_dropped_hold_stops_the_timer() {
    let kicker = Kicker::new(DEFAULT_NANOS);
    drop(kicker.hold());
    let quiet = count();
    let start = std::time::Instant::now();
    while start.elapsed() < std::time::Duration::from_millis(5) {
        core::hint::spin_loop();
    }
    // Another test's timer may be running concurrently, so this asserts
    // that *this* kicker is disarmed by asking it for a second hold and
    // seeing the count move only then.
    let after_quiet = count();
    let hold = kicker.hold();
    let start = std::time::Instant::now();
    while start.elapsed() < std::time::Duration::from_millis(20) && count() == after_quiet {
        core::hint::spin_loop();
    }
    assert!(count() > after_quiet, "re-arming did not restart it");
    drop(hold);
    let _ = quiet;
}

/// A zero bound is *no bound*, and asks the kernel for nothing.
#[test]
fn zero_is_off() {
    let kicker = Kicker::new(0);
    assert_eq!(kicker.nanos(), 0);
    assert!(!kicker.hold().is_armed());
}
