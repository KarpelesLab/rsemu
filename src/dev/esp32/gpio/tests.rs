use super::*;
use crate::core::wire::{Wire, WireIdAllocator};
use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

fn w(g: &Gpio, off: u32, v: u32) {
    Regs(Arc::clone(&g.shared)).write(off, v, !0);
}

#[test]
fn an_enabled_simple_output_drives_its_wire() {
    for chip in [Chip::Esp32, Chip::Esp32S3] {
        let g = Gpio::with_chip(chip, 0x13);
        let p13 = Probe::new();
        let p33 = Probe::new();
        g.connect("out13", probe_wire(&p13)).unwrap();
        g.connect("out33", probe_wire(&p33)).unwrap();
        g.announce("");
        w(&g, OUT + 4, 1 << 13);
        assert!(!p13.high(), "not enabled");
        w(&g, ENABLE + 4, 1 << 13);
        assert!(p13.high());
        assert_eq!(g.peek(IN) & (1 << 13), 1 << 13, "reads back");
        w(&g, OUT + 8, 1 << 13);
        assert!(!p13.high());
        w(&g, ENABLE1 + 4, 1 << 1);
        w(&g, OUT1 + 4, 1 << 1);
        assert!(p33.high());
        // A peripheral signal selected: the GPIO latch no longer drives.
        let lay = layout(chip);
        w(&g, lay.out_sel0 + 4 * 33, 63);
        assert!(!p33.high());
        assert_eq!(g.peek(STRAP), 0x13);
    }
}

#[test]
fn an_input_edge_sets_status_and_raises_the_routed_interrupt() {
    let g = Gpio::with_chip(Chip::Esp32, 0);
    let irq = Probe::new();
    let app = Probe::new();
    g.connect("irq", probe_wire(&irq)).unwrap();
    g.connect("app-irq", probe_wire(&app)).unwrap();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let pin = g.sink("in38", &[id]).unwrap();
    let wire = Wire::builder()
        .source(id)
        .sink(pin.sink, pin.line)
        .build_shared();
    g.announce("");
    let lay = layout(Chip::Esp32);
    // Falling edge, routed to the PRO CPU (INT_ENA bit 2).
    w(&g, lay.pin0 + 4 * 38, (2 << 7) | (0b100 << 13));
    wire.set(id, Level::High);
    assert!(!irq.high());
    wire.set(id, Level::Low);
    assert!(irq.high() && !app.high());
    assert_eq!(g.peek(STATUS1), 1 << 6);
    assert_eq!(g.peek(lay.pcpu_int1), 1 << 6);
    w(&g, STATUS1 + 8, 1 << 6);
    assert!(!irq.high());
    // A high-level type re-asserts while the level holds.
    w(&g, lay.pin0 + 4 * 38, (5 << 7) | (0b001 << 13));
    wire.set(id, Level::High);
    assert!(app.high());
    w(&g, STATUS1 + 8, 1 << 6);
    assert!(app.high(), "the level still holds");
    assert_eq!(g.peek(IN1) & (1 << 6), 1 << 6);
}

#[test]
fn a_snapshot_round_trips() {
    let g = Gpio::with_chip(Chip::Esp32S3, 0x8);
    w(&g, ENABLE + 4, 0xff);
    w(&g, OUT, 0x5a);
    let restored = Gpio::with_chip(Chip::Esp32S3, 0x8);
    snapshot_round_trip(&g, &restored, CLASS_NAME, STATE_VERSION);
    assert_eq!(restored.peek(OUT), 0x5a);
}
