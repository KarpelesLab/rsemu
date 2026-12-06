use super::*;
use crate::core::props::Value;
use crate::core::registry::Registry;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireIdAllocator};

/// An F4's controller: 23 lines, no reserved ones.
fn exti() -> Exti {
    Exti::with_lines(DEFAULT_LINES, [0, 0])
}

fn peek(e: &Exti, offset: u64) -> u32 {
    let mut word = [0u8; 4];
    e.regs
        .read(offset, &mut word, MemAttrs::DEFAULT)
        .expect("a word read is legal");
    u32::from_le_bytes(word)
}

fn poke(e: &Exti, offset: u64, value: u32) {
    e.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write is legal");
}

/// Watches one output pin, so a test can assert on the wire rather than on
/// the device's own view of it.
#[derive(Debug, Default)]
struct Probe {
    level: AtomicU32,
    edges: AtomicU32,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.level
            .store(u32::from(level.is_high()), Ordering::Relaxed);
        if level.is_high() {
            self.edges.fetch_add(1, Ordering::Relaxed);
        }
    }
}

/// Connect `port` to a fresh probe.
fn watch(e: &Exti, port: &str) -> Arc<Probe> {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(e, port, WireSource::new(wire, id)).expect("a pin this device drives");
    probe
}

fn high(p: &Probe) -> bool {
    p.level.load(Ordering::Relaxed) == 1
}

#[test]
fn a_rising_edge_with_rtsr_sets_pr_and_asserts_the_line_s_irq() {
    let e = exti();
    let irq = watch(&e, "irq0");
    poke(&e, 0x00, 1); // IMR1
    poke(&e, 0x08, 1); // RTSR1
    e.set_line(0, true);
    assert_eq!(peek(&e, 0x14), 1, "PR1");
    assert!(e.irq_asserted(0));
    assert!(high(&irq), "the request reached the wire");
}

#[test]
fn a_falling_edge_does_nothing_without_ftsr() {
    let e = exti();
    poke(&e, 0x00, 1);
    poke(&e, 0x08, 1); // rising only
    e.set_line(0, true);
    poke(&e, 0x14, 1); // clear it again
    assert_eq!(peek(&e, 0x14), 0);
    e.set_line(0, false);
    assert_eq!(peek(&e, 0x14), 0, "a falling edge is not asked for");

    // And with `FTSR` it is.
    poke(&e, 0x0c, 1);
    e.set_line(0, true);
    e.set_line(0, false);
    assert_eq!(peek(&e, 0x14), 1);
}

#[test]
fn a_line_with_neither_trigger_latches_nothing() {
    let e = exti();
    poke(&e, 0x00, 0xffff);
    for n in 0..16 {
        e.set_line(n, true);
        e.set_line(n, false);
    }
    assert_eq!(peek(&e, 0x14), 0, "reset leaves every line untriggered");
}

#[test]
fn writing_one_to_pr_clears_it_and_drops_the_irq_wire() {
    let e = exti();
    let irq = watch(&e, "irq3");
    poke(&e, 0x00, 1 << 3);
    poke(&e, 0x08, 1 << 3);
    e.set_line(3, true);
    assert!(high(&irq));

    // A write of zero clears nothing — this is write-one-to-clear.
    poke(&e, 0x14, 0);
    assert!(high(&irq));
    poke(&e, 0x14, 1 << 3);
    assert_eq!(peek(&e, 0x14), 0);
    assert!(!high(&irq), "the request went away with the pending bit");
}

#[test]
fn imr_masks_the_interrupt_but_the_pending_bit_still_sets() {
    let e = exti();
    let irq = watch(&e, "irq7");
    poke(&e, 0x08, 1 << 7); // RTSR only; IMR left clear
    e.set_line(7, true);
    assert!(e.pending(7), "the detector runs whatever IMR says");
    assert!(!high(&irq));
    // Unmasking after the fact posts the request that was waiting, which
    // is the trap a driver that enables the line last falls into.
    poke(&e, 0x00, 1 << 7);
    assert!(high(&irq));
}

#[test]
fn swier_sets_pr_without_a_wire_edge_and_pr_clears_it() {
    let e = exti();
    let irq = watch(&e, "irq2");
    poke(&e, 0x00, 1 << 2);
    poke(&e, 0x10, 1 << 2);
    assert_eq!(peek(&e, 0x14), 1 << 2, "PR1");
    assert_eq!(peek(&e, 0x10), 1 << 2, "SWIER1 reads back");
    assert!(high(&irq));

    // Writing the same one again does nothing: it is the 0→1 transition
    // of SWIER that posts the request.
    poke(&e, 0x14, 1 << 2);
    assert_eq!(peek(&e, 0x14), 0);
    assert_eq!(peek(&e, 0x10), 0, "clearing PR clears SWIER with it");
    poke(&e, 0x10, 1 << 2);
    assert_eq!(peek(&e, 0x14), 1 << 2, "and now it can be raised again");
}

#[test]
fn emr_pulses_the_event_pin_and_imr_does_not() {
    let e = exti();
    let event = watch(&e, "event");
    let irq = watch(&e, "irq1");
    poke(&e, 0x08, 1 << 1); // RTSR1
    poke(&e, 0x00, 1 << 1); // IMR1
    e.set_line(1, true);
    assert!(high(&irq));
    assert_eq!(event.edges.load(Ordering::Relaxed), 0, "no event asked for");

    poke(&e, 0x14, 1 << 1);
    poke(&e, 0x04, 1 << 1); // EMR1
    e.set_line(1, false);
    e.set_line(1, true);
    assert_eq!(event.edges.load(Ordering::Relaxed), 1);
    assert!(!high(&event), "an event is a pulse, not a level");
    // And software can raise one too.
    poke(&e, 0x14, 1 << 1);
    poke(&e, 0x10, 1 << 1);
    assert_eq!(event.edges.load(Ordering::Relaxed), 2);
}

#[test]
fn every_line_has_its_own_request_pin_so_a_board_can_share_one_irq() {
    // RM0090 Table 62 puts lines 5–9 on IRQ 23. That is the board's
    // wiring, and what this class owes it is five separate pins.
    let e = exti();
    let probes: Vec<Arc<Probe>> = (5..10).map(|n| watch(&e, &format!("irq{n}"))).collect();
    poke(&e, 0x00, 0x3e0);
    poke(&e, 0x08, 0x3e0);
    e.set_line(7, true);
    assert!(high(&probes[2]), "line 7");
    for (i, p) in probes.iter().enumerate() {
        if i != 2 {
            assert!(!high(p), "only the line that moved");
        }
    }
}

#[test]
fn a_line_the_part_does_not_have_is_neither_a_pin_nor_a_register_bit() {
    let e = exti();
    assert_eq!(e.lines(), 23);
    assert_eq!(e.register_bytes(), 0x18, "one bank on an F4");
    assert!(Device::sink(&e, "line23", &[WireId::new(1)]).is_none());
    assert!(Device::connect(&e, "irq23", dummy_source()).is_err());
    // A write that names them is masked off rather than remembered.
    poke(&e, 0x00, 0xffff_ffff);
    assert_eq!(peek(&e, 0x00), 0x007f_ffff);
    poke(&e, 0x10, 0xffff_ffff);
    assert_eq!(peek(&e, 0x14), 0x007f_ffff);
    // The second bank does not decode, and reads as zero rather than
    // aliasing the first.
    assert_eq!(peek(&e, 0x20), 0);
}

#[test]
fn a_part_with_forty_lines_decodes_the_second_bank() {
    let e = Exti::with_lines(40, [0, 0]);
    assert_eq!(e.register_bytes(), TWO_BANK_BYTES);
    poke(&e, 0x20, 0xffff_ffff); // IMR2
    assert_eq!(peek(&e, 0x20), 0xff, "lines 32–39 and nothing above");
    poke(&e, 0x28, 0xff); // RTSR2
    e.set_line(35, true);
    assert_eq!(peek(&e, 0x34), 1 << 3, "PR2");
    assert!(e.irq_asserted(35));
    // …and the first bank is untouched by any of it.
    assert_eq!(peek(&e, 0x14), 0);
}

#[test]
fn an_l4_s_masks_reset_to_the_direct_lines_and_stay_writable() {
    // RM0351 Rev 11 §14.5.1: "Reset value: 0xFF82 0000", every IMx `rw`;
    // §14.5.7: "0x0000 0087 for STM32L47x/L48x devices".
    let props = Props::new()
        .with("variant", Value::from("l4"))
        .with("lines", Value::from(40u64))
        .with("imr-reset", Value::from(0xff82_0000u64))
        .with("imr2-reset", Value::from(0x87u64));
    let e = Exti::new(&props).unwrap();
    assert_eq!(peek(&e, 0x00), 0xff82_0000);
    assert_eq!(peek(&e, 0x20), 0x87);
    poke(&e, 0x00, 0x0000_2000);
    poke(&e, 0x20, 0);
    assert_eq!(peek(&e, 0x00), 0x0000_2000, "software may mask them");
    assert_eq!(peek(&e, 0x20), 0);
    Device::reset(&e, ResetKind::Warm);
    assert_eq!(peek(&e, 0x00), 0xff82_0000, "and reset puts them back");
    assert_eq!(peek(&e, 0x20), 0x87);
    // The same properties on `f4` keep the older meaning.
    let props = Props::new()
        .with("lines", Value::from(40u64))
        .with("imr-reset", Value::from(0xc0u64));
    let e = Exti::new(&props).unwrap();
    poke(&e, 0x00, 0);
    assert_eq!(peek(&e, 0x00), 0xc0);
}

#[test]
fn imr_reserved_bits_read_back_as_ones() {
    // An L4 reserves part of `IMR1` as ones (RM0351 §13.5.1); the machine
    // file says which, because the set differs between parts.
    let e = Exti::with_lines(40, [0x0000_00c0, 0x0000_0003]);
    assert_eq!(peek(&e, 0x00), 0xc0, "the reset value is the ones");
    poke(&e, 0x00, 0);
    assert_eq!(
        peek(&e, 0x00),
        0xc0,
        "and a write of zero does not clear it"
    );
    assert_eq!(peek(&e, 0x20), 3);
    Device::reset(&e, ResetKind::Cold);
    assert_eq!(peek(&e, 0x00), 0xc0);
}

#[test]
fn a_wire_drives_a_line_through_its_sink() {
    let e = exti();
    let src = WireId::new(1);
    let pin = Device::sink(&e, "line4", &[src]).expect("line4");
    assert_eq!(pin.line, 4);
    // A net holds its sinks weakly, so the device has to own this one.
    let weak = Arc::downgrade(&pin.sink);
    drop(pin);
    let alive = weak.upgrade().expect("the controller still owns the pin");
    poke(&e, 0x00, 1 << 4);
    poke(&e, 0x08, 1 << 4);
    alive.set_level(src, 0, Level::High);
    assert!(e.irq_asserted(4));
}

#[test]
fn a_debug_access_changes_nothing() {
    let e = exti();
    poke(&e, 0x00, 1);
    poke(&e, 0x08, 1);
    e.set_line(0, true);
    let mut word = [0u8; 4];
    e.regs
        .read(0x14, &mut word, MemAttrs::DEBUG)
        .expect("reading PR is free");
    assert_eq!(u32::from_le_bytes(word), 1);
    assert!(e.pending(0), "a peek did not clear it");
    // A debug write would drop it, so it is refused.
    assert_eq!(
        e.regs.write(0x14, &1u32.to_le_bytes(), MemAttrs::DEBUG),
        Err(BusError::BadAccess)
    );
    assert!(e.pending(0));
}

#[test]
fn only_a_full_word_is_a_legal_access() {
    let e = exti();
    let mut byte = [0u8; 1];
    assert_eq!(
        e.regs.read(0x14, &mut byte, MemAttrs::DEFAULT),
        Err(BusError::BadAccess)
    );
    assert_eq!(
        e.regs.constraints(),
        AccessConstraints::word(Width::U32, Endian::Little)
    );
}

#[test]
fn a_reset_clears_every_pending_bit_and_the_detector_with_them() {
    let e = exti();
    poke(&e, 0x00, 0xffff);
    poke(&e, 0x08, 0xffff);
    poke(&e, 0x0c, 0xffff);
    e.set_line(5, true);
    assert!(e.pending(5));
    Device::reset(&e, ResetKind::Warm);
    assert_eq!(peek(&e, 0x14), 0);
    assert_eq!(peek(&e, 0x00), 0);
    // A line nothing is wired to has no level to keep, so the line
    // coming back down is not an edge it reports.
    poke(&e, 0x0c, 0xffff);
    e.set_line(5, false);
    assert_eq!(peek(&e, 0x14), 0);
}

/// Issue #162: a line held high across a reset — a pulled-up keypad
/// column, through SYSCFG's mux — is still high, so the first press
/// after the reset is a falling edge and the release a rising one.
#[test]
fn a_line_held_high_across_a_reset_reports_its_next_falling_edge() {
    let e = exti();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let pin = Device::sink(&e, "line2", &[id]).expect("an F4/L4 EXTI takes `line2`");
    pin.sink.set_level(id, 2, Level::High);
    Device::reset(&e, ResetKind::Cold);
    assert_eq!(peek(&e, 0x14), 0, "a level is not an edge");
    poke(&e, 0x00, 1 << 2); // IMR1
    poke(&e, 0x08, 1 << 2); // RTSR1
    poke(&e, 0x0c, 1 << 2); // FTSR1
    pin.sink.set_level(id, 2, Level::Low);
    assert_eq!(peek(&e, 0x14), 1 << 2, "the press is a falling edge");
    poke(&e, 0x14, 1 << 2);
    pin.sink.set_level(id, 2, Level::High);
    assert_eq!(peek(&e, 0x14), 1 << 2, "and the release a rising one");
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let saved = Exti::with_lines(40, [0x0000_00c0, 0]);
    poke(&saved, 0x00, 0x0000_1234);
    poke(&saved, 0x04, 0x0000_00f0);
    poke(&saved, 0x08, 0x0000_ffff);
    poke(&saved, 0x0c, 0x000f_0000);
    poke(&saved, 0x20, 0x0000_0055);
    poke(&saved, 0x28, 0x0000_00ff);
    saved.set_line(1, true);
    saved.set_line(33, true);
    poke(&saved, 0x10, 1 << 4);
    assert!(saved.pending(1) && saved.pending(33) && saved.pending(4));

    let mut shape = MachineShape::new();
    shape.add_device("exti", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("exti", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = Exti::with_lines(40, [0x0000_00c0, 0]);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("exti", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    let offsets = [
        0x00, 0x04, 0x08, 0x0c, 0x10, 0x14, 0x20, 0x24, 0x28, 0x2c, 0x30, 0x34,
    ];
    let before: Vec<u32> = offsets.iter().map(|o| peek(&saved, *o)).collect();
    let after: Vec<u32> = offsets.iter().map(|o| peek(&restored, *o)).collect();
    assert_eq!(before, after);

    // And the edge detector came across with its memory intact: line 1 is
    // *already high*, so driving it high again is not an edge, while
    // taking it low is.
    poke(&restored, 0x14, 0xffff_ffff);
    poke(&restored, 0x0c, 1 << 1);
    restored.set_line(1, true);
    assert!(
        !restored.pending(1),
        "no phantom edge on the restored level"
    );
    restored.set_line(1, false);
    assert!(restored.pending(1));
}

#[test]
fn a_snapshot_from_a_wider_part_is_refused() {
    let saved = Exti::with_lines(40, [0, 0]);
    let mut shape = MachineShape::new();
    shape.add_device("exti", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("exti", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("exti", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    assert!(Device::load(&exti(), &mut chunk.reader()).is_err());
}

#[test]
fn a_property_this_class_does_not_know_is_a_typo() {
    let props = Props::new().with("lines", Value::from(40u64));
    assert_eq!(Exti::new(&props).unwrap().lines(), 40);
    let props = Props::new().with("line-count", Value::from(40u64));
    assert!(Exti::new(&props).is_err());
    let props = Props::new().with("lines", Value::from(41u64));
    assert_eq!(Exti::new(&props).unwrap().lines(), 41, "an L49x's");
    let props = Props::new().with("lines", Value::from(42u64));
    assert!(Exti::new(&props).is_err(), "past the widest part modelled");
}

#[test]
fn the_class_is_registrable_and_constructs_through_the_registry() {
    let mut reg = Registry::new();
    register(&mut reg).unwrap();
    assert!(register(&mut reg).is_err(), "twice is a collision");
    let device = reg.create(CLASS_NAME, &Props::new()).unwrap();
    assert_eq!(device.class().name, CLASS_NAME);
}

#[test]
fn the_schema_and_the_device_agree_about_pins_and_regions() {
    let e = Exti::with_lines(MAX_LINES, [0, 0]);
    let schema = schema();
    let src = WireId::new(1);
    for n in [0u32, MAX_LINES - 1] {
        assert!(schema.port_named(&format!("line{n}")).is_some());
        assert!(schema.port_named(&format!("irq{n}")).is_some());
        assert!(Device::sink(&e, &format!("line{n}"), &[src]).is_some());
        assert!(Device::connect(&e, &format!("irq{n}"), dummy_source()).is_ok());
    }
    assert!(schema.port_named("event").is_some());
    assert!(schema.port_named("c2event").is_some());
    // The banks are declared at the widest map's size, the H7's 88.
    assert!(
        schema
            .port_named(&format!("line{}", H7_LINES - 1))
            .is_some()
    );
    assert!(schema.port_named(&format!("line{H7_LINES}")).is_none());
    assert!(Device::sink(&e, &format!("line{MAX_LINES}"), &[src]).is_none());
    assert!(Device::region(&e, "").is_some());
    assert!(Device::region(&e, "regs").is_some());
    assert!(Device::region(&e, "lines").is_none());
}

/// A wire with one source, so a pin has something to drive.
fn dummy_source() -> WireSource {
    let id = WireId::new(9);
    WireSource::new(Wire::builder().source(id).build_shared(), id)
}

// -- the U5 (RM0456 §22; offsets from `EXTI_TypeDef`) --------------------

const RTSR1: u64 = 0x00;
const FTSR1: u64 = 0x04;
const SWIER1: u64 = 0x08;
const RPR1: u64 = 0x0c;
const FPR1: u64 = 0x10;
const SECCFGR1: u64 = 0x14;
const PRIVCFGR1: u64 = 0x18;
const EXTICR1: u64 = 0x60;
const EXTICR4: u64 = 0x6c;
const LOCKR: u64 = 0x70;
const IMR1: u64 = 0x80;
const EMR1: u64 = 0x84;

/// A U585: 24 lines, ports A–I.
fn u5() -> Exti {
    Exti::new(&Props::new().with("variant", Value::from("u5"))).expect("a U5 EXTI")
}

#[test]
fn a_u5_has_24_lines_nine_ports_and_the_rm0456_map() {
    let e = u5();
    assert_eq!(e.variant(), Variant::U5);
    assert_eq!(e.lines(), U5_LINES);
    assert_eq!(e.register_bytes(), 0x88, "through EMR1");
    poke(&e, IMR1, 0xffff_ffff);
    assert_eq!(peek(&e, IMR1), 0x00ff_ffff, "IM0..IM23");
    // `ports` is the U5's, and only the U5's.
    let props = Props::new()
        .with("variant", Value::from("u5"))
        .with("ports", Value::from(11u64));
    assert!(Exti::new(&props).is_ok());
    let props = Props::new().with("ports", Value::from(9u64));
    assert!(Exti::new(&props).is_err(), "the F4's mux is st.syscfg");
    let props = Props::new()
        .with("variant", Value::from("u5"))
        .with("ports", Value::from(12u64));
    assert!(Exti::new(&props).is_err());
}

#[test]
fn a_u5_rising_edge_sets_rpr_and_a_falling_one_fpr() {
    let e = u5();
    let irq = watch(&e, "irq16");
    poke(&e, IMR1, 1 << 16);
    poke(&e, RTSR1, 1 << 16);
    poke(&e, FTSR1, 1 << 16);
    e.set_line(16, true);
    assert_eq!(peek(&e, RPR1), 1 << 16);
    assert_eq!(peek(&e, FPR1), 0);
    assert!(high(&irq));
    poke(&e, RPR1, 1 << 16);
    assert!(!high(&irq), "write one to clear");
    e.set_line(16, false);
    assert_eq!(peek(&e, RPR1), 0);
    assert_eq!(peek(&e, FPR1), 1 << 16);
    assert!(high(&irq), "either pending register raises the line");
    poke(&e, RPR1, 1 << 16);
    assert!(high(&irq), "clearing RPR leaves FPR");
    poke(&e, FPR1, 1 << 16);
    assert!(!high(&irq));
}

#[test]
fn a_u5_swier_is_a_strobe_into_rpr_that_reads_zero() {
    let e = u5();
    let event = watch(&e, "event");
    poke(&e, EMR1, 1 << 3);
    poke(&e, SWIER1, 1 << 3);
    assert_eq!(peek(&e, SWIER1), 0);
    assert_eq!(peek(&e, RPR1), 1 << 3);
    assert_eq!(event.edges.load(Ordering::Relaxed), 1);
    // Not a level: writing it again raises it again.
    poke(&e, SWIER1, 1 << 3);
    assert_eq!(event.edges.load(Ordering::Relaxed), 2);
}

#[test]
fn exticr_routes_a_port_pin_to_its_line_and_re_latches_on_a_change() {
    let e = u5();
    let irq = watch(&e, "irq13");
    poke(&e, IMR1, 1 << 13);
    poke(&e, RTSR1, 1 << 13);
    // Port C pin 13 (the user button on ST's U5 boards) moves, but line
    // 13 is on port A out of reset.
    e.set_port_pin(2, 13, true);
    assert!(!e.pending(13));
    // EXTICR4 field for line 13 is bits 11:8; port C is 2. Selecting a pin
    // already high is a rising edge.
    poke(&e, EXTICR4, 2 << 8);
    assert_eq!(peek(&e, EXTICR4), 2 << 8);
    assert!(e.pending(13));
    assert!(high(&irq));
    poke(&e, RPR1, 1 << 13);
    e.set_port_pin(2, 13, false);
    e.set_port_pin(2, 13, true);
    assert!(e.pending(13), "and now the pin itself reaches the line");
    // A pin of another line does nothing to line 13.
    poke(&e, RPR1, 1 << 13);
    e.set_port_pin(2, 12, true);
    assert!(!e.pending(13));
    // The fields are four bits, eight apart.
    poke(&e, EXTICR1, 0xffff_ffff);
    assert_eq!(peek(&e, EXTICR1), 0x0f0f_0f0f);
}

#[test]
fn a_u5_mux_field_naming_a_missing_port_selects_nothing() {
    let e = u5();
    poke(&e, RTSR1, 1);
    poke(&e, FTSR1, 1);
    e.set_port_pin(0, 0, true);
    assert!(e.pending(0), "PA0 on line 0 out of reset");
    poke(&e, RPR1, 1);
    // Port J (9) is not bonded on a nine-port part: the line falls.
    poke(&e, EXTICR1, 9);
    assert_eq!(peek(&e, FPR1), 1);
}

#[test]
fn a_u5_takes_port_pins_and_peripheral_lines_by_name() {
    let e = u5();
    let src = WireId::new(1);
    let pc13 = Device::sink(&e, "pc13", &[src]).expect("pc13");
    assert_eq!(pc13.line, 13);
    assert!(Device::sink(&e, "pi15", &[src]).is_some());
    assert!(
        Device::sink(&e, "pj0", &[src]).is_none(),
        "port J is not bonded"
    );
    assert!(Device::sink(&e, "line16", &[src]).is_some(), "PVD");
    assert!(Device::sink(&e, "line23", &[src]).is_some());
    assert!(Device::sink(&e, "line24", &[src]).is_none());
    assert!(
        Device::sink(&e, "line5", &[src]).is_none(),
        "the mux drives lines 0-15"
    );
    assert!(Device::connect(&e, "irq15", dummy_source()).is_ok());
    assert!(Device::connect(&e, "irq23", dummy_source()).is_ok());
    // And the wire reaches the detector through the mux.
    poke(&e, EXTICR4, 2 << 8);
    poke(&e, RTSR1, 1 << 13);
    pc13.sink.set_level(src, 0, Level::High);
    assert!(e.pending(13));
    // The classic map has no port pins.
    assert!(Device::sink(&exti(), "pa0", &[src]).is_none());
    let schema = schema();
    assert!(schema.port_named("pa0").is_some());
    assert!(schema.port_named("pk15").is_some());
}

#[test]
fn a_u5_lock_freezes_privcfgr_and_seccfgr_is_raz_wi() {
    let e = u5();
    poke(&e, SECCFGR1, 0xffff_ffff);
    assert_eq!(peek(&e, SECCFGR1), 0, "TZEN = 0");
    poke(&e, PRIVCFGR1, 0x0000_00ff);
    assert_eq!(peek(&e, PRIVCFGR1), 0xff);
    poke(&e, LOCKR, 1);
    assert_eq!(peek(&e, LOCKR), 1);
    poke(&e, PRIVCFGR1, 0);
    assert_eq!(peek(&e, PRIVCFGR1), 0xff, "locked");
    poke(&e, LOCKR, 0);
    assert_eq!(peek(&e, LOCKR), 1, "set once");
    Device::reset(&e, ResetKind::Warm);
    assert_eq!(peek(&e, LOCKR), 0, "until reset");
    assert_eq!(peek(&e, PRIVCFGR1), 0);
}

#[test]
fn a_u5_reset_keeps_the_port_levels_and_latches_them_without_an_edge() {
    let e = u5();
    e.set_port_pin(0, 4, true);
    Device::reset(&e, ResetKind::Warm);
    // PA4 is still high and line 4 is on port A: no phantom edge, and a
    // falling edge is still seen.
    poke(&e, RTSR1, 1 << 4);
    poke(&e, FTSR1, 1 << 4);
    e.set_port_pin(0, 4, true);
    assert!(!e.pending(4));
    e.set_port_pin(0, 4, false);
    assert_eq!(peek(&e, FPR1), 1 << 4);
}

#[test]
fn a_u5_debug_read_moves_nothing_and_a_debug_write_is_refused() {
    let e = u5();
    poke(&e, RTSR1, 1);
    e.set_port_pin(0, 0, true);
    let mut word = [0u8; 4];
    e.regs.read(RPR1, &mut word, MemAttrs::DEBUG).unwrap();
    assert_eq!(u32::from_le_bytes(word), 1);
    assert!(e.pending(0));
    assert_eq!(
        e.regs.write(RPR1, &1u32.to_le_bytes(), MemAttrs::DEBUG),
        Err(BusError::BadAccess)
    );
    assert!(e.pending(0));
}

#[test]
fn a_u5_snapshot_round_trips_to_identical_state() {
    let saved = u5();
    poke(&saved, IMR1, 0x00f0_1234);
    poke(&saved, EMR1, 0x0000_00f0);
    poke(&saved, RTSR1, 0x0000_ffff);
    poke(&saved, FTSR1, 0x00ff_0000);
    poke(&saved, EXTICR4, 0x0002_0200);
    poke(&saved, PRIVCFGR1, 0x55);
    poke(&saved, LOCKR, 1);
    saved.set_port_pin(2, 13, true);
    saved.set_port_pin(8, 0, true);
    saved.set_line(17, true);
    saved.set_line(17, false);
    assert!(saved.pending(13) && saved.pending(17));

    let save = |e: &Exti| {
        let mut shape = MachineShape::new();
        shape.add_device("exti", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("exti", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(e, &mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    };
    let load = |e: &Exti, bytes: &[u8]| {
        let reader = StateReader::new(bytes).unwrap();
        let chunk = reader
            .load("exti", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(e, &mut chunk.reader())
    };
    let bytes = save(&saved);
    let restored = u5();
    load(&restored, &bytes).unwrap();
    assert_eq!(save(&restored), bytes, "identical state");
    for offset in [
        RTSR1, FTSR1, RPR1, FPR1, PRIVCFGR1, EXTICR1, EXTICR4, LOCKR, IMR1, EMR1,
    ] {
        assert_eq!(peek(&saved, offset), peek(&restored, offset), "{offset:#x}");
    }
    // The port levels came across: PC13 is already high, so driving it
    // high again is no edge.
    poke(&restored, RPR1, 0xffff_ffff);
    restored.set_port_pin(2, 13, true);
    assert!(!restored.pending(13));

    // And neither map loads the other's chunk.
    assert!(load(&exti(), &bytes).is_err());
    let classic = Exti::with_lines(U5_LINES, [0, 0]);
    assert!(load(&u5(), &save(&classic)).is_err());
}

// -- the WB -------------------------------------------------------------

const WB_RTSR1: u64 = 0x00;
const WB_FTSR1: u64 = 0x04;
const WB_SWIER1: u64 = 0x08;
const WB_PR1: u64 = 0x0c;
const WB_RTSR2: u64 = 0x20;
const WB_SWIER2: u64 = 0x28;
const WB_PR2: u64 = 0x2c;
const WB_C1IMR1: u64 = 0x80;
const WB_C1EMR1: u64 = 0x84;
const WB_C1IMR2: u64 = 0x90;
const WB_C1EMR2: u64 = 0x94;
const WB_C2IMR1: u64 = 0xc0;
const WB_C2EMR1: u64 = 0xc4;
const WB_C2IMR2: u64 = 0xd0;
const WB_C2EMR2: u64 = 0xd4;

fn wb() -> Exti {
    Exti::new(&Props::new().with("variant", Value::from("wb"))).expect("a WB EXTI")
}

#[test]
fn a_wb_has_49_lines_the_rm0434_map_and_its_reset_masks() {
    let e = wb();
    assert_eq!(e.variant(), Variant::Wb);
    assert_eq!(e.lines(), WB_LINES);
    assert_eq!(e.register_bytes(), 0x400);
    assert_eq!(e.direct_lines(), WB55_DIRECT_LINES);
    // RM0434 §16.6.9–§16.6.14: the direct lines come up enabled for both
    // CPUs, every event mask clear.
    for (offset, value) in [
        (WB_C1IMR1, 0x7fc0_0000),
        (WB_C1IMR2, 0x0001_fcfd),
        (WB_C2IMR1, 0x7fc0_0000),
        (WB_C2IMR2, 0x0001_fcfd),
        (WB_C1EMR1, 0),
        (WB_C2EMR2, 0),
    ] {
        assert_eq!(peek(&e, offset), value, "{offset:#x}");
    }
    // Only the configurable lines have trigger bits (`EXTI_RTSR1_RT_Msk`,
    // `EXTI_RTSR2_RT_Msk`); only the event-capable ones have EMR bits.
    poke(&e, WB_RTSR1, u32::MAX);
    poke(&e, WB_RTSR2, u32::MAX);
    poke(&e, WB_C1EMR1, u32::MAX);
    poke(&e, WB_C2EMR2, u32::MAX);
    poke(&e, WB_C1IMR2, u32::MAX);
    assert_eq!(peek(&e, WB_RTSR1), 0x803f_ffff);
    assert_eq!(peek(&e, WB_RTSR2), 0x0000_0302);
    assert_eq!(peek(&e, WB_C1EMR1), 0x003e_ffff);
    assert_eq!(peek(&e, WB_C2EMR2), 0x0000_0300);
    assert_eq!(
        peek(&e, WB_C1IMR2),
        0x0001_ffff,
        "IM[48:32], all read-write"
    );
    // The properties that belong to other maps are refused.
    for (name, value) in [("ports", 8u64), ("imr-reset", 1), ("lines", 40)] {
        let props = Props::new()
            .with("variant", Value::from("wb"))
            .with(name, Value::from(value));
        assert!(Exti::new(&props).is_err(), "{name}");
    }
    let props = Props::new().with("direct-lines", Value::from(WB55_DIRECT_LINES));
    assert!(Exti::new(&props).is_err(), "direct-lines is the WB's");
}

#[test]
fn a_wb_edge_latches_pr_only_when_some_cpu_unmasks_it() {
    let e = wb();
    let irq = watch(&e, "irq13");
    poke(&e, WB_RTSR1, 1 << 13);
    e.set_line(13, true);
    assert!(
        !e.pending(13),
        "masked for both CPUs: not latched (Table 79)"
    );
    assert!(!high(&irq));
    e.set_line(13, false);
    // CPU2's mask alone is enough, and the one request goes out on irq13.
    poke(&e, WB_C2IMR1, 0x7fc0_0000 | (1 << 13));
    e.set_line(13, true);
    assert_eq!(peek(&e, WB_PR1), 1 << 13);
    assert!(high(&irq));
    // Masking it afterwards does not drop a latched request.
    poke(&e, WB_C2IMR1, 0x7fc0_0000);
    assert!(high(&irq));
    poke(&e, WB_PR1, 1 << 13);
    assert!(!high(&irq), "write one to clear");
    // Falling edges, for CPU1 this time.
    poke(&e, WB_C1IMR1, 0x7fc0_0000 | (1 << 13));
    poke(&e, WB_FTSR1, 1 << 13);
    e.set_line(13, false);
    assert!(e.pending(13));
}

#[test]
fn a_wb_has_an_event_output_per_cpu_and_events_set_no_pending_bit() {
    let e = wb();
    let c1 = watch(&e, "event");
    let c2 = watch(&e, "c2event");
    poke(&e, WB_RTSR2, 1 << 8);
    poke(&e, WB_C2EMR2, 1 << 8);
    // Line 40 is C2SEV; unmask it for CPU1's interrupt only, as RM0434
    // Table 74 note 3 tells CPU1 to.
    let c2imr2 = peek(&e, WB_C2IMR2);
    poke(&e, WB_C1IMR2, peek(&e, WB_C1IMR2) | (1 << 8));
    e.set_line(40, true);
    assert_eq!(c2.edges.load(Ordering::Relaxed), 1);
    assert_eq!(c1.edges.load(Ordering::Relaxed), 0);
    assert!(e.pending(40));
    poke(&e, WB_PR2, 1 << 8);
    e.set_line(40, false);
    // With only an event mask set, there is an event and no pending bit.
    poke(&e, WB_C1IMR2, c2imr2);
    poke(&e, WB_C1EMR2, 1 << 8);
    e.set_line(40, true);
    assert_eq!(c1.edges.load(Ordering::Relaxed), 1);
    assert_eq!(c2.edges.load(Ordering::Relaxed), 2);
    assert!(!e.pending(40));
}

#[test]
fn a_wb_swier_is_a_strobe_judged_by_the_masks() {
    let e = wb();
    let irq = watch(&e, "irq3");
    let c1 = watch(&e, "event");
    poke(&e, WB_SWIER1, 1 << 3);
    assert_eq!(peek(&e, WB_SWIER1), 0, "always reads 0");
    assert!(!e.pending(3), "no CPU unmasked it");
    poke(&e, WB_C1IMR1, 0x7fc0_0000 | (1 << 3));
    poke(&e, WB_C1EMR1, 1 << 3);
    poke(&e, WB_SWIER1, 1 << 3);
    assert!(e.pending(3));
    assert!(high(&irq));
    assert_eq!(c1.edges.load(Ordering::Relaxed), 1);
    // Not a latch: again is another event.
    poke(&e, WB_SWIER1, 1 << 3);
    assert_eq!(c1.edges.load(Ordering::Relaxed), 2);
    // A direct line has no software trigger.
    poke(&e, WB_SWIER2, 1 << 4);
    assert_eq!(peek(&e, WB_PR2), 0);
}

#[test]
fn a_wb_direct_line_is_an_input_without_a_pending_bit_or_an_irq() {
    let e = wb();
    let ids = WireIdAllocator::new();
    assert!(e.sink("line22", &[ids.alloc()]).is_some(), "I2C1 wakeup");
    assert!(e.sink("line43", &[ids.alloc()]).is_some(), "LCD wakeup");
    assert!(e.sink("line26", &[ids.alloc()]).is_none(), "reserved");
    assert!(e.sink("line47", &[ids.alloc()]).is_none(), "reserved");
    assert!(e.connect("irq22", dummy_source()).is_err(), "direct");
    assert!(e.connect("irq26", dummy_source()).is_err(), "reserved");
    assert!(e.connect("irq41", dummy_source()).is_ok(), "C1SEV");
    assert!(e.connect("c2event", dummy_source()).is_ok());
    assert!(exti().connect("c2event", dummy_source()).is_err());
    poke(&e, WB_RTSR1, u32::MAX);
    e.set_line(22, true);
    assert!(!e.pending(22));
    assert_eq!(peek(&e, WB_PR1), 0);
}

#[test]
fn a_wb35_lacks_line_43() {
    let props = Props::new()
        .with("variant", Value::from("wb"))
        .with("direct-lines", Value::from(WB35_DIRECT_LINES));
    let e = Exti::new(&props).expect("a WB35 EXTI");
    assert_eq!(e.direct_lines(), WB35_DIRECT_LINES);
    let ids = WireIdAllocator::new();
    assert!(e.sink("line43", &[ids.alloc()]).is_none());
    assert!(e.sink("line44", &[ids.alloc()]).is_some());
    // A configurable line, or one past 48, is not a direct line.
    for bad in [1u64 << 13, 1 << 49] {
        let props = Props::new()
            .with("variant", Value::from("wb"))
            .with("direct-lines", Value::from(bad));
        assert!(Exti::new(&props).is_err(), "{bad:#x}");
    }
}

#[test]
fn a_wb_takes_byte_and_halfword_accesses_on_their_own_lanes() {
    let e = wb();
    let write = |offset: u64, bytes: &[u8]| {
        e.regs
            .write(offset, bytes, MemAttrs::DEFAULT)
            .expect("any width is legal");
    };
    poke(&e, WB_C1IMR1, 0x7fc0_ffff);
    poke(&e, WB_RTSR1, 0xffff);
    for n in [1, 9] {
        e.set_line(n, true);
    }
    assert_eq!(peek(&e, WB_PR1), (1 << 1) | (1 << 9));
    // A byte write of all ones to PR1's second byte clears line 9 only.
    write(WB_PR1 + 1, &[0xff]);
    assert_eq!(peek(&e, WB_PR1), 1 << 1, "the second byte lane only");
    // A half-word write to C2IMR1's top half keeps the bottom half.
    poke(&e, WB_C2IMR1, 0x0000_1234);
    write(WB_C2IMR1 + 2, &[0xcd, 0xab]);
    assert_eq!(peek(&e, WB_C2IMR1), 0xabcd_1234);
    let mut byte = [0u8; 1];
    e.regs
        .read(WB_C2IMR1 + 3, &mut byte, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(byte, [0xab]);
    // A debug write is still refused, and a debug read moves nothing.
    assert_eq!(
        e.regs.write(WB_PR1, &[0xff], MemAttrs::DEBUG),
        Err(BusError::BadAccess)
    );
    e.regs.read(WB_PR1, &mut byte, MemAttrs::DEBUG).unwrap();
    assert_eq!(peek(&e, WB_PR1), 1 << 1);
}

#[test]
fn a_wb_reset_restores_the_rm0434_masks() {
    let e = wb();
    poke(&e, WB_C1IMR1, u32::MAX);
    poke(&e, WB_C2EMR1, u32::MAX);
    poke(&e, WB_RTSR1, 1);
    e.set_line(0, true);
    assert!(e.pending(0));
    Device::reset(&e, ResetKind::Cold);
    assert!(!e.pending(0));
    assert_eq!(peek(&e, WB_C1IMR1), 0x7fc0_0000);
    assert_eq!(peek(&e, WB_C2IMR2), 0x0001_fcfd);
    assert_eq!(peek(&e, WB_C2EMR1), 0);
}

#[test]
fn a_wb_snapshot_round_trips_to_identical_state() {
    let saved = wb();
    poke(&saved, WB_C1IMR1, 0x7fc0_00ff);
    poke(&saved, WB_C2IMR1, 0x7fc0_ff00);
    poke(&saved, WB_C1EMR1, 0x0000_000f);
    poke(&saved, WB_C2EMR2, 0x0000_0200);
    poke(&saved, WB_C2IMR2, 0x0001_fefd);
    poke(&saved, WB_RTSR1, 0x0000_ffff);
    poke(&saved, WB_RTSR2, 0x0000_0200);
    saved.set_line(2, true);
    saved.set_line(41, true);
    saved.set_line(22, true);
    assert!(saved.pending(2) && saved.pending(41));

    let save = |e: &Exti| {
        let mut shape = MachineShape::new();
        shape.add_device("exti", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("exti", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(e, &mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    };
    let load = |e: &Exti, bytes: &[u8]| {
        let reader = StateReader::new(bytes).unwrap();
        let chunk = reader
            .load("exti", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(e, &mut chunk.reader())
    };
    let bytes = save(&saved);
    let restored = wb();
    load(&restored, &bytes).unwrap();
    assert_eq!(save(&restored), bytes, "identical state");
    for offset in [
        WB_RTSR1, WB_FTSR1, WB_PR1, WB_RTSR2, WB_PR2, WB_C1IMR1, WB_C1EMR1, WB_C1IMR2, WB_C1EMR2,
        WB_C2IMR1, WB_C2EMR1, WB_C2IMR2, WB_C2EMR2,
    ] {
        assert_eq!(peek(&saved, offset), peek(&restored, offset), "{offset:#x}");
    }
    // The detector's memory came across: line 2 is already high.
    poke(&restored, WB_PR1, u32::MAX);
    restored.set_line(2, true);
    assert!(!restored.pending(2));

    // No other map loads it, and a WB35 does not load a WB55's.
    assert!(load(&exti(), &bytes).is_err());
    assert!(load(&u5(), &bytes).is_err());
    let wb35 = Exti::wb(WB35_DIRECT_LINES);
    assert!(load(&wb35, &bytes).is_err());
    assert!(
        load(
            &wb(),
            &save(&Exti::with_lines(WB_LINES.min(MAX_LINES), [0, 0]))
        )
        .is_err()
    );
}

// -----------------------------------------------------------------------
// The H7 (RM0433 §20)
// -----------------------------------------------------------------------

const H7_RTSR1: u64 = 0x00;
const H7_FTSR1: u64 = 0x04;
const H7_SWIER1: u64 = 0x08;
const H7_D3PMR1: u64 = 0x0c;
const H7_D3PCR1H: u64 = 0x14;
const H7_RTSR2: u64 = 0x20;
const H7_RTSR3: u64 = 0x40;
const H7_CPUIMR1: u64 = 0x80;
const H7_CPUEMR1: u64 = 0x84;
const H7_CPUPR1: u64 = 0x88;
const H7_CPUIMR2: u64 = 0x90;
const H7_CPUIMR3: u64 = 0xa0;
const H7_CPUPR3: u64 = 0xa8;

fn h7() -> Exti {
    Exti::new(&Props::new().with("variant", Value::from("h7"))).expect("an H7 EXTI")
}

#[test]
fn an_h7_has_88_lines_the_rm0433_map_and_its_reset_masks() {
    let e = h7();
    assert_eq!(e.variant(), Variant::H7);
    assert_eq!(e.lines(), H7_LINES);
    assert_eq!(e.register_bytes(), 0x400);
    // RM0433 §20.6.19, §20.6.22, §20.6.25, cut to the header's bits.
    assert_eq!(peek(&e, H7_CPUIMR1), 0xffc0_0000);
    assert_eq!(peek(&e, H7_CPUIMR2), 0xfff5_dfff);
    assert_eq!(peek(&e, H7_CPUIMR3), 0x0081_ffff);
    // Only configurable lines take an edge selection.
    poke(&e, H7_RTSR1, u32::MAX);
    poke(&e, H7_RTSR2, u32::MAX);
    poke(&e, H7_RTSR3, u32::MAX);
    assert_eq!(peek(&e, H7_RTSR1), 0x003f_ffff);
    assert_eq!(peek(&e, H7_RTSR2), 0x000a_0000);
    assert_eq!(peek(&e, H7_RTSR3), 0x0074_0000);
    poke(&e, H7_D3PMR1, u32::MAX);
    poke(&e, H7_D3PCR1H, u32::MAX);
    assert_eq!(peek(&e, H7_D3PMR1), 0x0138_ffff);
    assert_eq!(peek(&e, H7_D3PCR1H), 0x000c_0fc0);
    // Nothing past CPUPR3, and SWIER reads zero.
    poke(&e, H7_SWIER1, 1);
    assert_eq!(peek(&e, H7_SWIER1), 0);
    assert_eq!(peek(&e, 0xc0), 0);
    // The properties of other maps are refused.
    for (name, value) in [("ports", 8u64), ("imr-reset", 1), ("lines", 40)] {
        let props = Props::new()
            .with("variant", Value::from("h7"))
            .with(name, Value::from(value));
        assert!(Exti::new(&props).is_err(), "{name}");
    }
}

#[test]
fn an_h7_gpio_edge_sets_cpupr_only_when_cpuimr_lets_it_through() {
    let e = h7();
    let irq = watch(&e, "irq13");
    poke(&e, H7_RTSR1, 1 << 13);
    // Masked: "the CPU pending register will only be set for an unmasked
    // CPU interrupt" (RM0433 §20.3.1).
    e.set_line(13, true);
    assert!(!e.pending(13));
    e.set_line(13, false);
    poke(&e, H7_CPUIMR1, peek(&e, H7_CPUIMR1) | 1 << 13);
    e.set_line(13, true);
    assert!(e.pending(13));
    assert_eq!(peek(&e, H7_CPUPR1), 1 << 13);
    assert!(high(&irq));
    // Write one to clear.
    poke(&e, H7_CPUPR1, 1 << 13);
    assert!(!e.pending(13));
    assert!(!high(&irq));
    // A falling edge needs FTSR.
    e.set_line(13, false);
    assert!(!e.pending(13));
    poke(&e, H7_FTSR1, 1 << 13);
    e.set_line(13, true);
    poke(&e, H7_CPUPR1, u32::MAX);
    e.set_line(13, false);
    assert!(e.pending(13));
}

#[test]
fn an_h7_swier_is_a_strobe_and_an_event_sets_no_pending_bit() {
    let e = h7();
    let event = watch(&e, "event");
    poke(&e, H7_CPUIMR1, 1 << 3);
    poke(&e, H7_SWIER1, 1 << 3);
    assert!(e.pending(3), "a software trigger through CPUIMR");
    assert_eq!(peek(&e, H7_SWIER1), 0);
    poke(&e, H7_CPUPR1, 1 << 3);
    poke(&e, H7_CPUIMR1, 0);
    poke(&e, H7_CPUEMR1, 1 << 4);
    poke(&e, H7_SWIER1, 1 << 4);
    assert!(!e.pending(4), "an event is not a pending bit");
    assert!(event.edges.load(Ordering::Relaxed) > 0, "but it pulses");
    // A direct line cannot be triggered from software.
    poke(&e, H7_CPUIMR1, 1 << 25);
    poke(&e, H7_SWIER1, 1 << 25);
    assert!(!e.pending(25));
}

#[test]
fn an_h7_direct_line_is_a_level_through_cpuimr_and_has_no_pending_bit() {
    let e = h7();
    // Line 43, the USB1 wakeup: direct, unmasked out of reset.
    let irq = watch(&e, "irq43");
    e.set_line(43, true);
    assert!(high(&irq));
    assert!(!e.pending(43));
    assert_eq!(peek(&e, 0x98), 0, "CPUPR2 holds nothing for it");
    e.set_line(43, false);
    assert!(!high(&irq), "the peripheral clears it, not EXTI");
    // A reserved line is neither an input nor an output.
    assert!(Device::sink(&e, "line45", &[WireId::new(1)]).is_none());
    assert!(Device::connect(&e, "irq45", dummy_source()).is_err());
    // Line 86, the Ethernet wakeup, is configurable and pends in bank 3.
    poke(&e, H7_RTSR3, 1 << 22);
    poke(&e, H7_CPUIMR3, 1 << 22);
    e.set_line(86, true);
    assert_eq!(peek(&e, H7_CPUPR3), 1 << 22);
}

#[test]
fn an_h7_snapshot_round_trips_to_identical_state() {
    let saved = h7();
    poke(&saved, H7_RTSR1, 0x0000_ffff);
    poke(&saved, H7_CPUIMR1, 0xffc0_00ff);
    poke(&saved, H7_CPUEMR1, 0x0000_0f00);
    poke(&saved, H7_D3PMR1, 0x0000_0003);
    poke(&saved, H7_RTSR3, 0x0040_0000);
    poke(&saved, H7_CPUIMR3, 0x0040_0000);
    saved.set_line(2, true);
    saved.set_line(86, true);
    saved.set_line(43, true);
    assert!(saved.pending(2) && saved.pending(86));

    let save = |e: &Exti| {
        let mut shape = MachineShape::new();
        shape.add_device("exti", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("exti", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(e, &mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    };
    let load = |e: &Exti, bytes: &[u8]| {
        let reader = StateReader::new(bytes).unwrap();
        let chunk = reader
            .load("exti", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(e, &mut chunk.reader())
    };
    let bytes = save(&saved);
    let restored = h7();
    load(&restored, &bytes).unwrap();
    assert_eq!(save(&restored), bytes, "identical state");
    assert!(
        restored.irq_asserted(43),
        "the direct line's level came back"
    );
    assert!(restored.pending(86));
    // The detector's memory came across: line 2 is already high.
    poke(&restored, H7_CPUPR1, u32::MAX);
    restored.set_line(2, true);
    assert!(!restored.pending(2));
    // No other map loads it.
    assert!(load(&exti(), &bytes).is_err());
    assert!(load(&wb(), &bytes).is_err());
    assert!(load(&h7(), &save(&wb())).is_err());
}
