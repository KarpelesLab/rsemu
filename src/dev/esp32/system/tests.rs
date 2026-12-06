use super::*;
use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

#[test]
fn core_1_is_held_until_clocked_and_let_out_of_reset() {
    let s = System::with_defaults();
    let reset = Probe::new();
    let hold = Probe::new();
    let ipi = Probe::new();
    s.connect("app-reset", probe_wire(&reset)).unwrap();
    s.connect("app-hold", probe_wire(&hold)).unwrap();
    s.connect("from-cpu2", probe_wire(&ipi)).unwrap();
    s.announce("");
    assert!(reset.high() && hold.high());
    s.regs.write(CORE_1_CONTROL_0, CLKGATE_EN | RESETING, !0);
    assert!(reset.high() && hold.high());
    s.regs.write(CORE_1_CONTROL_0, CLKGATE_EN, !0);
    assert!(!reset.high() && !hold.high());
    s.regs.write(FROM_CPU_0 + 8, 1, !0);
    assert!(ipi.high());
    assert_eq!(s.peek(SYSCLK_CONF) >> 12 & 0x7f, 40);
    assert_eq!(s.peek(DATE), 0x0210_1220);
}

#[test]
fn a_snapshot_round_trips() {
    let s = System::with_defaults();
    s.regs.write(CORE_1_CONTROL_1, 0x4037_8000, !0);
    s.regs.write(0x018, 0x55, 0xff);
    let restored = System::with_defaults();
    snapshot_round_trip(&s, &restored, CLASS_NAME, STATE_VERSION);
    assert_eq!(restored.peek(CORE_1_CONTROL_1), 0x4037_8000);
}
