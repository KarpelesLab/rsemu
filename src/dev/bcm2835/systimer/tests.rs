use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::AtomicU32;
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
use alloc::vec::Vec;

fn port(t: &SysTimer) -> Port {
    Port {
        shared: Arc::clone(&t.shared),
    }
}

fn read(t: &SysTimer, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    port(t).read(offset, &mut buf, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(buf)
}

fn write(t: &SysTimer, offset: u64, value: u32) {
    port(t)
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn c(n: u64) -> u64 {
    C0 + 4 * n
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

fn with_outs() -> (SysTimer, Vec<Arc<Probe>>) {
    let t = SysTimer::with_defaults();
    let ids = WireIdAllocator::new();
    let mut probes = Vec::new();
    for pin in MATCH_PINS {
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        t.connect(pin, WireSource::new(wire, id)).unwrap();
        probes.push(probe);
    }
    (t, probes)
}

fn level(p: &Probe) -> u32 {
    p.level.load(Ordering::Relaxed)
}

#[test]
fn the_counter_counts_ticks_across_both_halves() {
    let t = SysTimer::with_defaults();
    assert_eq!(read(&t, CLO), 0);
    t.advance_to(1234);
    assert_eq!(read(&t, CLO), 1234);
    assert_eq!(read(&t, CHI), 0);
    t.advance_to((5u64 << 32) + 7);
    assert_eq!(read(&t, CLO), 7);
    assert_eq!(read(&t, CHI), 5);
    write(&t, CLO, 0);
    assert_eq!(read(&t, CLO), 7, "read-only");
}

#[test]
fn a_match_sets_its_flag_and_output_until_written_one() {
    let (t, probes) = with_outs();
    t.advance_to(100);
    write(&t, c(1), 600);
    write(&t, c(3), 150);
    assert_eq!(t.next_event_tick(), Some(150));
    t.advance_to(149);
    assert_eq!(read(&t, CS), 0);
    t.advance_to(150);
    assert_eq!(read(&t, CS), 0b1000);
    assert_eq!(level(&probes[3]), 1);
    assert_eq!(t.next_event_tick(), Some(600), "channel 3 is already up");
    t.advance_to(10_000);
    assert_eq!(read(&t, CS), 0b1010);
    write(&t, CS, 0b0010);
    assert_eq!(read(&t, CS), 0b1000);
    assert_eq!(level(&probes[1]), 0);
    assert_eq!(level(&probes[3]), 1);
}

#[test]
fn a_compare_equal_to_the_counter_waits_for_the_wrap() {
    let t = SysTimer::with_defaults();
    t.advance_to(500);
    for n in 0..4 {
        write(&t, c(n), 500);
    }
    assert_eq!(t.next_event_tick(), Some(500 + (1 << 32)));
}

#[test]
fn reset_restarts_the_counter() {
    let t = SysTimer::with_defaults();
    t.advance_to(1000);
    t.reset(ResetKind::Warm);
    assert_eq!(read(&t, CLO), 0);
    t.advance_to(1010);
    assert_eq!(read(&t, CLO), 10);
}

#[test]
fn a_debug_read_is_harmless_and_a_debug_write_refused() {
    let t = SysTimer::with_defaults();
    write(&t, c(0), 10);
    t.advance_to(20);
    let mut b = [0u8; 4];
    port(&t).read(CS, &mut b, MemAttrs::DEBUG).unwrap();
    assert_eq!(u32::from_le_bytes(b), 1);
    assert!(port(&t).write(CS, &[1, 0, 0, 0], MemAttrs::DEBUG).is_err());
    assert_eq!(read(&t, CS), 1);
}

fn snapshot(t: &SysTimer) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("st", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("st", CLASS.name, CLASS.version).unwrap();
        t.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let saved = SysTimer::with_defaults();
    write(&saved, c(0), 40);
    write(&saved, c(2), 9000);
    saved.advance_to(1000);
    let bytes = snapshot(&saved);
    let restored = SysTimer::with_defaults();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("st", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();
    let want = *saved.shared.regs.lock();
    assert_eq!(*restored.shared.regs.lock(), want);
    assert_eq!(snapshot(&restored), bytes, "identical state bytes");
    assert_eq!(restored.next_event_tick(), saved.next_event_tick());
    saved.advance_to(20_000);
    restored.advance_to(20_000);
    assert_eq!(restored.matched(2), saved.matched(2));
    assert_eq!(restored.counter(), saved.counter());
}

#[test]
fn a_board_binds_the_clock_and_the_scheduler_raises_the_match() {
    use crate::core::clock::GlobalTime;

    let mut options = crate::machine::BuildOptions::new();
    options.classes.insert(schema());
    for s in crate::machine::builtin::schemas() {
        options.classes.insert(s);
    }
    bind(&mut options.bindings).unwrap();
    crate::machine::builtin::bind(&mut options.bindings).unwrap();
    let mut registry = crate::core::Registry::new();
    register(&mut registry).unwrap();
    crate::machine::builtin::register(&mut registry).unwrap();

    let text = concat!(
        "machine \"m\" {\n",
        "  osc st = 1000000 Hz\n",
        "  space mem { width = 32 }\n",
        "  object sram \"ram\" { size = 4K }\n",
        "  object stc \"bcm2835.systimer\" { clock = st }\n",
        "  map mem 0x00000000 size 4K = sram\n",
        "  map mem 0x20003000 size 0x1c = stc\n",
        "}\n"
    );
    let mut machine =
        crate::machine::build("t.machine", text, &registry, &options).expect("the board builds");
    let space = Arc::clone(machine.space("mem").expect("mem"));
    let base = 0x2000_3000u64;
    let peek = |offset: u64| -> u32 {
        space
            .read(base + offset, Width::U32, MemAttrs::DEFAULT)
            .unwrap() as u32
    };
    let now = peek(CLO);
    space
        .write(
            base + c(1),
            Width::U32,
            u64::from(now + 1000),
            MemAttrs::DEFAULT,
        )
        .unwrap();
    machine.run_for(GlobalTime::from_nanos(500_000)).unwrap();
    let clo = peek(CLO);
    assert!((495..=505).contains(&clo), "half a millisecond: {clo}");
    assert_eq!(peek(CS), 0);
    machine.run_for(GlobalTime::from_nanos(600_000)).unwrap();
    assert_eq!(peek(CS), 0b10, "the match landed");
}
