use super::*;
use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

#[test]
fn the_app_cpu_is_held_until_clocked_unstalled_and_let_out_of_reset() {
    let d = Dport::with_defaults();
    let reset = Probe::new();
    let hold = Probe::new();
    d.connect("app-reset", probe_wire(&reset)).unwrap();
    d.connect("app-hold", probe_wire(&hold)).unwrap();
    d.announce("");
    assert!(reset.high() && hold.high(), "held in reset out of power-on");
    // ESP-IDF's order: clock on, stall off, reset pulsed.
    d.regs.write(APPCPU_CTRL_D, 0x4008_1234, !0);
    d.regs.write(APPCPU_CTRL_B, 1, !0);
    d.regs.write(APPCPU_CTRL_C, 0, !0);
    assert!(hold.high());
    d.regs.write(APPCPU_CTRL_A, 1, !0);
    d.regs.write(APPCPU_CTRL_A, 0, !0);
    assert!(!reset.high() && !hold.high());
    assert_eq!(d.peek(APPCPU_CTRL_D), 0x4008_1234);
    // A stall holds it again without a reset.
    d.regs.write(APPCPU_CTRL_C, 1, !0);
    assert!(hold.high() && !reset.high());
}

#[test]
fn a_cross_core_interrupt_is_source_24_through_the_matrix() {
    let d = Dport::with_defaults();
    let app = Probe::new();
    d.connect("app-int2", probe_wire(&app)).unwrap();
    d.regs.write(APP_MAP + 4 * 25, 2, !0);
    d.regs.write(FROM_CPU_0 + 4, 1, !0);
    assert!(app.high());
    assert_eq!(d.peek(APP_STATUS), 1 << 25);
    assert_eq!(d.peek(PRO_STATUS), 1 << 25, "both see the level");
    d.regs.write(FROM_CPU_0 + 4, 0, !0);
    assert!(!app.high());
    assert_eq!(d.peek(PRO_MAP), 16, "maps reset to 16");
    assert_eq!(d.peek(MAP_END - 4), 16);
}

#[test]
fn a_flush_is_done_as_soon_as_it_is_asked_for() {
    let d = Dport::with_defaults();
    assert_eq!(d.peek(PRO_CACHE_CTRL) & 0x30, 0x30);
    d.regs.write(PRO_CACHE_CTRL, 0, !0);
    assert_eq!(d.peek(PRO_CACHE_CTRL) & 0x30, 0);
    d.regs.write(PRO_CACHE_CTRL, CACHE_FLUSH_ENA | 8, !0);
    assert_eq!(d.peek(PRO_CACHE_CTRL), 0x38);
    assert_eq!(d.peek(DATE), 0x0160_5190);
    assert_eq!(d.peek(0x504 + 4 * 7), 7, "IMMU table resets to identity");
}

#[test]
fn a_snapshot_round_trips() {
    let d = Dport::with_defaults();
    d.regs.write(APPCPU_CTRL_B, 1, !0);
    d.regs.write(PRO_MAP + 4 * 34, 5, !0);
    d.regs.write(0x0c0, 0x1234, 0xffff);
    let restored = Dport::with_defaults();
    snapshot_round_trip(&d, &restored, CLASS_NAME, STATE_VERSION);
    assert_eq!(restored.matrix().map(0, 34), 5);
    assert_eq!(restored.peek(APPCPU_CTRL_B), 1);
}
