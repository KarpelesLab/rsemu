use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::AtomicU32;
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
use alloc::vec::Vec;

fn tcor(n: u64) -> u64 {
    0x08 + 0x0c * n
}
fn tcnt_off(n: u64) -> u64 {
    0x0c + 0x0c * n
}
fn tcr(n: u64) -> u64 {
    0x10 + 0x0c * n
}

fn port(t: &Tmu) -> Port {
    Port {
        shared: Arc::clone(&t.shared),
    }
}

fn read(t: &Tmu, offset: u64, len: usize) -> u32 {
    let mut buf = [0u8; 4];
    port(t)
        .read(offset, &mut buf[..len], MemAttrs::DEFAULT)
        .expect("a register read is legal");
    u32::from_le_bytes(buf)
}

fn write(t: &Tmu, offset: u64, len: usize, value: u32) {
    port(t)
        .write(offset, &value.to_le_bytes()[..len], MemAttrs::DEFAULT)
        .expect("a register write is legal");
}

#[derive(Debug, Default)]
struct Probe {
    level: AtomicU32,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.level
            .store(u32::from(level.is_high()), Ordering::Relaxed);
    }
}

fn with_irqs() -> (Tmu, Vec<Arc<Probe>>) {
    let tmu = Tmu::with_defaults();
    let ids = WireIdAllocator::new();
    let mut probes = Vec::new();
    for pin in IRQ_PINS {
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        tmu.connect(pin, WireSource::new(wire, id)).unwrap();
        probes.push(probe);
    }
    (tmu, probes)
}

fn level(p: &Probe) -> u32 {
    p.level.load(Ordering::Relaxed)
}

#[test]
fn registers_come_out_of_reset_with_the_manual_values() {
    let t = Tmu::with_defaults();
    assert_eq!(read(&t, TOCR, 1), 0);
    assert_eq!(read(&t, TSTR, 1), 0);
    for n in 0..3 {
        assert_eq!(read(&t, tcor(n), 4), u32::MAX);
        assert_eq!(read(&t, tcnt_off(n), 4), u32::MAX);
        assert_eq!(read(&t, tcr(n), 2), 0);
    }
    assert_eq!(read(&t, TCPR2, 4), 0);
    assert_eq!(t.next_event_tick(), None);
}

#[test]
fn the_underflow_period_is_tcor_plus_one_count_clocks_for_every_prescaler() {
    for (tpsc, div) in [(0u32, 4u64), (1, 16), (2, 64), (3, 256), (4, 1024)] {
        let (t, probes) = with_irqs();
        write(&t, tcor(0), 4, 9);
        write(&t, tcnt_off(0), 4, 9);
        write(&t, tcr(0), 2, u32::from(TCR_UNIE) | tpsc);
        write(&t, TSTR, 1, 1);
        assert_eq!(t.next_event_tick(), Some(10 * div), "TPSC {tpsc}");
        t.advance_to(10 * div - 1);
        assert_eq!(read(&t, tcr(0), 2) & u32::from(TCR_UNF), 0);
        assert_eq!(t.tcnt(0), 0, "at zero, one clock short");
        assert_eq!(level(&probes[0]), 0);
        t.advance_to(10 * div);
        assert_ne!(read(&t, tcr(0), 2) & u32::from(TCR_UNF), 0);
        assert_eq!(t.tcnt(0), 9, "reloaded from TCOR");
        assert_eq!(level(&probes[0]), 1);
    }
}

#[test]
fn tcnt_reads_mid_period_come_from_the_arithmetic() {
    let t = Tmu::with_defaults();
    write(&t, tcor(1), 4, 1000);
    write(&t, tcnt_off(1), 4, 1000);
    write(&t, tcr(1), 2, 1); // Pφ/16
    write(&t, TSTR, 1, 2);
    t.advance_to(16 * 3 + 15);
    assert_eq!(read(&t, tcnt_off(1), 4), 997);
    t.advance_to(16 * 4);
    assert_eq!(read(&t, tcnt_off(1), 4), 996);
    // Halfword reads of the counter give its halves.
    assert_eq!(read(&t, tcnt_off(1), 2), 996);
    assert_eq!(read(&t, tcnt_off(1) + 2, 2), 0);
    assert_eq!(t.next_event_tick(), None, "UNIE is clear");
}

#[test]
fn reload_repeats_and_many_underflows_in_one_span_set_unf_once() {
    let t = Tmu::with_defaults();
    write(&t, tcor(2), 4, 4);
    write(&t, tcnt_off(2), 4, 4);
    write(&t, TSTR, 1, 4); // Pφ/4, period 5 × 4 = 20 ticks
    t.advance_to(20);
    assert_eq!(t.tcnt(2), 4);
    t.advance_to(24);
    assert_eq!(t.tcnt(2), 3);
    t.advance_to(20 * 7 + 8);
    assert_eq!(t.tcnt(2), 2);
    assert_ne!(read(&t, tcr(2), 2) & u32::from(TCR_UNF), 0);
}

#[test]
fn unf_clears_on_a_written_zero_and_ignores_a_one() {
    let (t, probes) = with_irqs();
    write(&t, tcor(0), 4, 0);
    write(&t, tcnt_off(0), 4, 0);
    write(&t, tcr(0), 2, u32::from(TCR_UNIE));
    write(&t, TSTR, 1, 1);
    t.advance_to(4);
    assert_eq!(level(&probes[0]), 1);
    assert_eq!(t.next_event_tick(), None, "the line is already up");
    // Writing 1 to UNF (with UNIE) leaves it.
    write(&t, tcr(0), 2, u32::from(TCR_UNF | TCR_UNIE));
    assert_eq!(level(&probes[0]), 1);
    // A byte write of 0 to the high byte clears UNF alone.
    write(&t, tcr(0) + 1, 1, 0);
    assert_eq!(read(&t, tcr(0), 2), u32::from(TCR_UNIE));
    assert_eq!(level(&probes[0]), 0);
    assert_eq!(
        t.next_event_tick(),
        Some(8),
        "and the next underflow is scheduled"
    );
    assert_eq!(level(&probes[1]), 0);
    assert_eq!(level(&probes[2]), 0);
}

#[test]
fn tstr_stops_and_starts_a_channel() {
    let t = Tmu::with_defaults();
    write(&t, tcnt_off(0), 4, 100);
    write(&t, TSTR, 1, 1);
    t.advance_to(4 * 10 + 2);
    write(&t, TSTR, 1, 0);
    assert_eq!(read(&t, tcnt_off(0), 4), 90);
    t.advance_to(10_000);
    assert_eq!(read(&t, tcnt_off(0), 4), 90, "stopped");
    write(&t, TSTR, 1, 1);
    t.advance_to(10_000 + 3);
    assert_eq!(read(&t, tcnt_off(0), 4), 90, "the prescaler restarted");
    t.advance_to(10_000 + 4);
    assert_eq!(read(&t, tcnt_off(0), 4), 89);
}

#[test]
fn a_tcnt_write_while_running_keeps_the_prescaler_phase() {
    let t = Tmu::with_defaults();
    write(&t, tcr(0), 2, 1); // /16
    write(&t, TSTR, 1, 1);
    t.advance_to(16 * 5 + 10);
    write(&t, tcnt_off(0), 4, 50);
    t.advance_to(16 * 6 - 1);
    assert_eq!(t.tcnt(0), 50);
    t.advance_to(16 * 6);
    assert_eq!(t.tcnt(0), 49, "the next clock came on the old phase");
}

#[test]
fn an_external_clock_selection_does_not_count() {
    let t = Tmu::with_defaults();
    write(&t, tcr(0), 2, 7);
    write(&t, TSTR, 1, 1);
    t.advance_to(1 << 20);
    assert_eq!(t.tcnt(0), u32::MAX);
}

#[test]
fn a_debug_access_reads_without_effect_and_cannot_write() {
    let t = Tmu::with_defaults();
    write(&t, TSTR, 1, 1);
    t.advance_to(8);
    let mut b = [0u8; 4];
    port(&t).read(tcnt_off(0), &mut b, MemAttrs::DEBUG).unwrap();
    assert_eq!(u32::from_le_bytes(b), u32::MAX - 2);
    assert!(port(&t).write(TSTR, &[0], MemAttrs::DEBUG).is_err());
    assert_eq!(read(&t, TSTR, 1), 1);
}

fn snapshot(t: &Tmu) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("tmu", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("tmu", CLASS.name, CLASS.version).unwrap();
        t.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let saved = Tmu::with_defaults();
    write(&saved, tcor(1), 4, 77);
    write(&saved, tcr(1), 2, u32::from(TCR_UNIE) | 2);
    write(&saved, TOCR, 1, 1);
    write(&saved, TSTR, 1, 2);
    saved.advance_to(64 * 3 + 5);
    let bytes = snapshot(&saved);

    let restored = Tmu::with_defaults();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("tmu", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();
    let want = *saved.shared.regs.lock();
    assert_eq!(*restored.shared.regs.lock(), want);
    assert_eq!(snapshot(&restored), bytes, "identical state bytes");
    assert_eq!(restored.next_event_tick(), saved.next_event_tick());
    // And both carry on identically.
    saved.advance_to(100_000);
    restored.advance_to(100_000);
    assert_eq!(restored.tcnt(1), saved.tcnt(1));
    assert_eq!(restored.irq_asserted(1), saved.irq_asserted(1));
}

#[test]
fn a_board_binds_the_clock_and_the_scheduler_raises_the_underflow() {
    use crate::core::clock::GlobalTime;
    use crate::core::value::Width;

    let mut options = crate::machine::BuildOptions::new();
    options.classes.insert(schema());
    for s in crate::machine::builtin::schemas() {
        options.classes.insert(s);
    }
    bind(&mut options.bindings).expect("nothing else claims rcar.tmu");
    crate::machine::builtin::bind(&mut options.bindings).expect("ram");
    let mut registry = crate::core::Registry::new();
    register(&mut registry).expect("nothing else claims rcar.tmu");
    crate::machine::builtin::register(&mut registry).expect("ram");

    // `clock` is Pφ itself: 64 MHz here, so Pφ/4 with TCOR = 15999 is a
    // millisecond.
    let text = concat!(
        "machine \"m\" {\n",
        "  osc p = 64000000 Hz\n",
        "  space mem { width = 32 }\n",
        "  object sram \"ram\" { size = 4K }\n",
        "  object tmu0 \"rcar.tmu\" { clock = p }\n",
        "  map mem 0x20000000 size 4K = sram\n",
        "  map mem 0xffd80000 size 0x30 = tmu0\n",
        "}\n"
    );
    let mut machine =
        crate::machine::build("t.machine", text, &registry, &options).expect("the board builds");
    let space = Arc::clone(machine.space("mem").expect("mem"));
    let base = 0xffd8_0000u64;
    let poke = |offset: u64, width: Width, value: u32| {
        space
            .write(base + offset, width, u64::from(value), MemAttrs::DEFAULT)
            .expect("a write reaches the TMU");
    };
    let peek = |offset: u64, width: Width| -> u32 {
        space
            .read(base + offset, width, MemAttrs::DEFAULT)
            .expect("a read reaches the TMU") as u32
    };
    poke(tcor(0), Width::U32, 15_999);
    poke(tcnt_off(0), Width::U32, 15_999);
    poke(tcr(0), Width::U16, u32::from(TCR_UNIE));
    poke(TSTR, Width::U8, 1);

    machine
        .run_for(GlobalTime::from_nanos(500_000))
        .expect("the machine runs");
    assert_eq!(peek(tcr(0), Width::U16) & u32::from(TCR_UNF), 0);
    let cnt = peek(tcnt_off(0), Width::U32);
    assert!(
        (7_990..=8_010).contains(&cnt),
        "half a millisecond in: {cnt}"
    );

    machine
        .run_for(GlobalTime::from_nanos(500_100))
        .expect("the machine runs");
    assert_ne!(
        peek(tcr(0), Width::U16) & u32::from(TCR_UNF),
        0,
        "the underflow landed"
    );
}

#[test]
fn properties_are_refused() {
    assert!(Tmu::new(&Props::new()).is_ok());
    assert!(Tmu::new(&Props::new().with("clock-hz", 1u64)).is_err());
}
