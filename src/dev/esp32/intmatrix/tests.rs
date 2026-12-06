use super::*;
use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

#[test]
fn a_source_reaches_the_input_its_map_names_and_internal_numbers_nothing() {
    let m = S3IntMatrix::with_defaults();
    let probes: Vec<_> = (0..32)
        .map(|n| {
            let p = Probe::new();
            m.connect(&format!("pro-int{n}"), probe_wire(&p)).unwrap();
            p
        })
        .collect();
    let app = Probe::new();
    m.connect("app-int5", probe_wire(&app)).unwrap();
    let mx = m.matrix();
    // UART0 is source 27 on the S3.
    mx.set_source(27, true);
    assert!(probes.iter().all(|p| !p.high()), "16 is internal");
    mx.set_map(0, 27, 3, !0);
    assert!(probes[3].high());
    assert_eq!(mx.status(0), 1 << 27);
    // Two sources ORed onto one input.
    mx.set_map(0, 50, 3, !0);
    mx.set_source(50, true);
    mx.set_source(27, false);
    assert!(probes[3].high());
    mx.set_source(50, false);
    assert!(!probes[3].high());
    // The other core has its own map.
    mx.set_map(1, 50, 5, !0);
    mx.set_source(50, true);
    assert!(app.high());
    // Mapping to an internal number disconnects.
    mx.set_map(1, 50, 29, !0);
    assert!(!app.high());
}

#[test]
fn a_source_one_core_owns_reaches_only_that_core() {
    let m = S3IntMatrix::with_defaults();
    let (pro, app) = (Probe::new(), Probe::new());
    m.connect("pro-int3", probe_wire(&pro)).unwrap();
    m.connect("app-int4", probe_wire(&app)).unwrap();
    let mx = m.matrix();
    // As the ESP32's GPIO interrupt: one source number, both cores
    // mapping it, each core's half driven on its own.
    mx.set_map(0, 22, 3, !0);
    mx.set_map(1, 22, 4, !0);
    mx.set_level(Some(1), 22, true);
    assert!(
        app.high() && !pro.high(),
        "the APP half reaches the APP CPU only"
    );
    assert_eq!(mx.status(0) & (1 << 22), 1 << 22, "status shows either");
    mx.set_level(Some(1), 22, false);
    mx.set_level(Some(0), 22, true);
    assert!(pro.high() && !app.high());
    mx.set_level(Some(0), 22, false);
    assert!(!pro.high() && !app.high());
}

#[test]
fn the_registers_are_where_the_header_puts_them() {
    let m = S3IntMatrix::with_defaults();
    let regs = &m.regs;
    assert_eq!(regs.read(0x000, false), 16);
    assert_eq!(regs.read(0x188, false), 16, "the last source");
    regs.write(0x800 + 4 * 57, 9, !0);
    assert_eq!(m.matrix().map(1, 57), 9);
    assert_eq!(m.matrix().map(0, 57), 16);
    m.matrix().set_source(98, true);
    assert_eq!(regs.read(0x198, false), 1 << 2);
    assert_eq!(regs.read(0x7fc, false), 0x0201_2300);
    assert_eq!(regs.read(0x19c, false), 1);
}

#[test]
fn a_snapshot_round_trips() {
    let m = S3IntMatrix::with_defaults();
    m.matrix().set_map(0, 3, 1, !0);
    m.matrix().set_map(1, 90, 31, !0);
    let restored = S3IntMatrix::with_defaults();
    snapshot_round_trip(&m, &restored, CLASS_NAME, STATE_VERSION);
    assert_eq!(restored.matrix().map(1, 90), 31);
}
