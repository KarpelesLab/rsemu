use super::*;
use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

fn w(t: &SysTimer, off: u32, v: u32) {
    Regs(Arc::clone(&t.shared)).write(off, v, !0);
}

#[test]
fn unit_0_counts_and_latches_on_update() {
    let t = SysTimer::with_defaults();
    t.advance_to(16_000);
    w(&t, UNIT_OP, UPDATE);
    assert_ne!(t.peek(UNIT_OP) & VALUE_VALID, 0);
    assert_eq!(t.peek(UNIT_VALUE_HI + 4), 16_000);
    // Unit 1 is not working out of reset.
    w(&t, 0x08, UPDATE);
    assert_eq!(t.peek(UNIT_VALUE_HI + 12), 0);
}

#[test]
fn a_target_alarm_fires_once_and_a_period_alarm_repeats() {
    let t = SysTimer::with_defaults();
    let p0 = Probe::new();
    let p1 = Probe::new();
    t.connect("target0", probe_wire(&p0)).unwrap();
    t.connect("target1", probe_wire(&p1)).unwrap();
    w(&t, INT_ENA, 0b11);
    // Comparator 0: target 1000.
    w(&t, TARGET_HI + 4, 1000);
    w(&t, COMP_LOAD, 1);
    // Comparator 1: every 300.
    w(&t, TARGET_CONF + 4, PERIOD_MODE | 300);
    w(&t, COMP_LOAD + 4, 1);
    w(&t, CONF, 0x4600_0000 | (1 << 24) | (1 << 23));
    assert_eq!(t.next_event_tick(), Some(300));
    t.advance_to(299);
    assert!(!p1.high());
    t.advance_to(300);
    assert!(p1.high());
    w(&t, INT_CLR, 2);
    t.advance_to(600);
    assert!(p1.high(), "again a period on");
    t.advance_to(1000);
    assert!(p0.high());
    w(&t, INT_CLR, 1);
    t.advance_to(5000);
    assert!(!p0.high(), "a target alarm fires once");
    assert_eq!(t.peek(REAL_TARGET_LO), 1000);
}

#[test]
fn a_snapshot_round_trips() {
    let t = SysTimer::with_defaults();
    w(&t, TARGET_HI + 4, 5000);
    w(&t, COMP_LOAD, 1);
    w(&t, CONF, 0x4600_0000 | (1 << 24));
    t.advance_to(100);
    let restored = SysTimer::with_defaults();
    snapshot_round_trip(&t, &restored, CLASS_NAME, STATE_VERSION);
    assert_eq!(restored.next_event_tick(), Some(5000));
}
