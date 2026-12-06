use super::*;
use crate::core::props::Value;
use crate::core::sched::TickCursor;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};

fn clint() -> Clint {
    Clint::with_harts(2, DEFAULT_TIMEBASE_HZ)
}

fn read64(c: &Clint, offset: u64) -> u64 {
    let mut bytes = [0u8; 8];
    c.regs
        .read(offset, &mut bytes, MemAttrs::DEFAULT)
        .expect("a 64-bit read is legal");
    u64::from_le_bytes(bytes)
}

fn write64(c: &Clint, offset: u64, value: u64) {
    c.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a 64-bit write is legal");
}

fn write32(c: &Clint, offset: u64, value: u32) {
    c.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a 32-bit write is legal");
}

/// A sink that just records the last level it was told.
#[derive(Debug, Default)]
struct Probe {
    level: crate::core::sync::AtomicU32,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.level
            .store(u32::from(level.is_high()), Ordering::Relaxed);
    }
}

impl Probe {
    fn high(&self) -> bool {
        self.level.load(Ordering::Relaxed) != 0
    }
}

/// Wire `mtip0` to a probe.
fn wired() -> (Clint, Arc<Probe>) {
    let clint = clint();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    clint
        .connect("mtip0", WireSource::new(wire, id))
        .expect("the block drives mtip0");
    (clint, probe)
}

#[test]
fn the_published_cell_tracks_mtime() {
    // What a hart holding only the cell — a board with no scheduler, a
    // test — sees: `mtime` at this block's own tick, on every change.
    let c = clint();
    let cell = c.mtime_cell();
    assert_eq!(cell.load(Ordering::Relaxed), 0);
    c.advance_to(77);
    assert_eq!(cell.load(Ordering::Relaxed), 77);
    write64(&c, MTIME_OFFSET, 9_000);
    assert_eq!(cell.load(Ordering::Relaxed), 9_000);
    assert_eq!(cell.load(Ordering::Relaxed), c.mtime());
}

/// The timebase travels as a counter, and a hart with no view of its own
/// position reads the same number the cell holds.
///
/// That is the fallback the whole read path rests on: `LiveCounter` is
/// `max(this block's tick, the reader's) + offset`, so a reader that
/// cannot be placed — outside a scheduled run, a board with no
/// scheduler — gets exactly what it got before the counter existed.
#[test]
fn the_timebase_is_a_counter_and_falls_back_to_the_cell() {
    let c = clint();
    let export = Device::export(&c, ExportId::TIMEBASE).expect("a timebase");
    let counter = export.counter().expect("as a counter").clone();
    assert!(export.cell().is_some(), "and still as a cell");
    c.advance_to(77);
    write64(&c, MTIME_OFFSET, 9_000);
    c.advance_to(100);
    assert_eq!(counter.value(), 9_023);
    assert_eq!(
        counter.read_at(&TickCursor::new(), 12_345),
        9_023,
        "a cursor with no view is the value at this block's own tick"
    );
}

#[test]
fn mtime_counts_in_the_clock_domain_and_nothing_else() {
    let c = clint();
    assert_eq!(read64(&c, MTIME_OFFSET), 0);
    c.advance_to(1234);
    assert_eq!(read64(&c, MTIME_OFFSET), 1234);
    // Running backwards is a no-op, not an error: a stale catch-up target
    // must not rewind a counter the guest has already seen.
    c.advance_to(1000);
    assert_eq!(read64(&c, MTIME_OFFSET), 1234);
}

#[test]
fn writing_mtime_moves_the_origin_rather_than_the_clock() {
    let c = clint();
    c.advance_to(100);
    write64(&c, MTIME_OFFSET, 5_000);
    assert_eq!(c.mtime(), 5_000);
    c.advance_to(150);
    assert_eq!(c.mtime(), 5_050, "and it keeps counting from there");
}

#[test]
fn the_timer_line_follows_the_comparator_in_both_directions() {
    let (c, probe) = wired();
    assert!(!probe.high(), "a fresh comparator is u64::MAX");

    write64(&c, MTIMECMP_BASE, 50);
    assert!(!probe.high(), "not yet");
    c.advance_to(49);
    assert!(!probe.high());
    c.advance_to(50);
    assert!(probe.high(), "mtime >= mtimecmp");

    // The only way to clear it is to reprogram the comparator — there is
    // no acknowledge bit, and a handler that forgets this livelocks.
    write64(&c, MTIMECMP_BASE, 1_000);
    assert!(!probe.high());
}

#[test]
fn the_next_event_is_the_soonest_comparator_and_never_the_past() {
    let c = clint();
    assert_eq!(Device::next_event_tick(&c), None, "nothing programmed");
    write64(&c, MTIMECMP_BASE, 900);
    write64(&c, MTIMECMP_BASE + 8, 400);
    assert_eq!(Device::next_event_tick(&c), Some(400));
    c.advance_to(400);
    assert_eq!(
        Device::next_event_tick(&c),
        Some(900),
        "the one that fired is not reported again"
    );
    c.advance_to(1_000);
    assert_eq!(Device::next_event_tick(&c), None);
}

#[test]
fn a_32_bit_guest_reaches_both_halves_of_a_64_bit_register() {
    let c = clint();
    write32(&c, MTIMECMP_BASE, 0xdead_beef);
    write32(&c, MTIMECMP_BASE + 4, 0x0000_00ff);
    assert_eq!(c.mtimecmp(0), 0x0000_00ff_dead_beef);

    let mut half = [0u8; 4];
    c.regs
        .read(MTIMECMP_BASE + 4, &mut half, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(u32::from_le_bytes(half), 0x0000_00ff);
}

#[test]
fn the_software_interrupt_is_one_bit_per_hart() {
    let c = clint();
    write32(&c, MSIP_BASE, 1);
    assert!(c.msip(0));
    assert!(!c.msip(1), "and it is not shared");
    // Only bit 0 is implemented.
    write32(&c, MSIP_BASE + 4, 0xffff_fffe);
    assert!(!c.msip(1));
    write32(&c, MSIP_BASE + 4, 0xffff_ffff);
    assert!(c.msip(1));
}

#[test]
fn an_access_the_block_does_not_take_is_refused_rather_than_guessed_at() {
    let c = clint();
    // A byte write to a 32-bit register file.
    assert!(c.regs.write(0, &[1], MemAttrs::DEFAULT).is_err());
    // A 64-bit access spanning two harts' MSIP registers.
    assert!(c.regs.write(0, &[0u8; 8], MemAttrs::DEFAULT).is_err());
    // A misaligned comparator access.
    assert!(
        c.regs
            .write(MTIMECMP_BASE + 2, &[0u8; 4], MemAttrs::DEFAULT)
            .is_err()
    );
    // And a debug write, which cannot be made harmless.
    assert!(
        c.regs
            .write(MTIMECMP_BASE, &[0u8; 8], MemAttrs::DEBUG)
            .is_err()
    );
}

#[test]
fn a_debug_read_advances_nothing_and_sees_the_present() {
    let c = clint();
    c.advance_to(7);
    let mut bytes = [0u8; 8];
    c.regs
        .read(MTIME_OFFSET, &mut bytes, MemAttrs::DEBUG)
        .expect("a debugger may look");
    assert_eq!(u64::from_le_bytes(bytes), 7);
}

#[test]
fn a_snapshot_round_trips_every_register() {
    let saved = clint();
    saved.advance_to(4_242);
    write64(&saved, MTIMECMP_BASE, 9_000);
    write64(&saved, MTIMECMP_BASE + 8, 12);
    write32(&saved, MSIP_BASE + 4, 1);
    write64(&saved, MTIME_OFFSET, 1_000_000);

    let mut shape = MachineShape::new();
    shape.add_device("clint", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("clint", CLASS.name, CLASS.version).unwrap();
        saved.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = clint();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("clint", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();

    assert_eq!(restored.mtime(), saved.mtime());
    assert_eq!(restored.mtimecmp(0), 9_000);
    assert_eq!(restored.mtimecmp(1), 12);
    assert!(restored.msip(1));
    assert_eq!(
        Device::current_tick(&restored),
        Device::current_tick(&saved),
        "the domain position comes back too"
    );
}

#[test]
fn a_snapshot_from_a_differently_sized_block_is_refused() {
    let saved = Clint::with_harts(2, DEFAULT_TIMEBASE_HZ);
    let mut shape = MachineShape::new();
    shape.add_device("clint", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("clint", CLASS.name, CLASS.version).unwrap();
        saved.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let small = Clint::with_harts(1, DEFAULT_TIMEBASE_HZ);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("clint", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    let e = small.load(&mut chunk.reader()).unwrap_err().to_string();
    assert!(e.contains("2") && e.contains("1"), "{e}");
}

#[test]
fn properties_are_checked_rather_than_clamped() {
    let ok = Clint::new(&Props::new().with("harts", 4u64)).expect("four harts");
    assert_eq!(ok.harts(), 4);
    assert!(Clint::new(&Props::new().with("harts", 0u64)).is_err());
    assert!(Clint::new(&Props::new().with("harts", MAX_HARTS + 1)).is_err());
    assert!(
        Clint::new(&Props::new().with("hartz", Value::Uint(1))).is_err(),
        "a typo is not silently ignored"
    );
}

#[test]
fn a_reset_disarms_every_comparator() {
    let (c, probe) = wired();
    write64(&c, MTIMECMP_BASE, 0);
    c.advance_to(1);
    assert!(probe.high());
    c.reset(ResetKind::Cold);
    assert!(!probe.high());
    assert_eq!(c.mtime(), 0);
    assert_eq!(c.mtimecmp(0), u64::MAX);
}
