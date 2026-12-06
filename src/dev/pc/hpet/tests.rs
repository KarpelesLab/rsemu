use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering as AtomicOrdering};
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};

/// One HPET with all three timer outputs and the `legacy` pin wired to
/// probes.
struct Bench {
    hpet: Hpet,
    probes: [Arc<Probe>; TIMERS],
    legacy: Arc<Probe>,
}

#[derive(Debug, Default)]
struct Probe {
    level: AtomicU32,
    edges: AtomicU32,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.level
            .store(u32::from(level.is_high()), AtomicOrdering::Relaxed);
        if level.is_high() {
            self.edges.fetch_add(1, AtomicOrdering::Relaxed);
        }
    }
}

impl Probe {
    fn high(&self) -> bool {
        self.level.load(AtomicOrdering::Relaxed) != 0
    }

    fn edges(&self) -> u32 {
        self.edges.load(AtomicOrdering::Relaxed)
    }
}

fn bench() -> Bench {
    let hpet = Hpet::default_device();
    let ids = WireIdAllocator::new();
    let probes: [Arc<Probe>; TIMERS] = core::array::from_fn(|_| Arc::new(Probe::default()));
    for (index, probe) in probes.iter().enumerate() {
        let src = ids.alloc();
        let wire = Wire::builder()
            .source(src)
            .sink(Arc::clone(probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        hpet.connect(&format!("t{index}"), WireSource::new(wire, src))
            .expect("every timer has an output pin");
    }
    let legacy = Arc::new(Probe::default());
    let src = ids.alloc();
    let wire = Wire::builder()
        .source(src)
        .sink(Arc::clone(&legacy) as Arc<dyn WireSink>, 0)
        .build_shared();
    hpet.connect(LEGACY_PIN, WireSource::new(wire, src))
        .expect("and the legacy replacement route is a pin too");
    Bench {
        hpet,
        probes,
        legacy,
    }
}

impl Bench {
    fn poke(&self, offset: u64, value: u64) {
        self.hpet
            .regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("an aligned 64-bit write is legal");
    }

    fn peek(&self, offset: u64) -> u64 {
        self.peek_with(offset, MemAttrs::DEFAULT)
    }

    fn peek_with(&self, offset: u64, attrs: MemAttrs) -> u64 {
        let mut bytes = [0u8; 8];
        self.hpet
            .regs
            .read(offset, &mut bytes, attrs)
            .expect("an aligned 64-bit read is legal");
        u64::from_le_bytes(bytes)
    }

    fn timer(&self, index: u64) -> u64 {
        REG_TIMER_BASE + index * REG_TIMER_STRIDE
    }

    fn enable(&self) {
        self.poke(REG_CONF, CONF_ENABLE);
    }
}

#[test]
fn the_legacy_replacement_route_is_a_pin_the_board_can_gate_with() {
    // `LEG_RT_CNF` disconnects the 8254 from IRQ0 and the RTC from IRQ8
    // (IA-PC HPET specification 2.3.5), which is a gate on the *board*
    // between three chips rather than a register in any of them. This part
    // can only say whether the bit is set; a machine file does the rest
    // with `wire.not` and `wire.and`.
    let b = bench();
    assert!(!b.legacy.high(), "clear out of reset");
    assert!(!b.hpet.legacy_asserted());

    b.poke(REG_CONF, CONF_ENABLE | CONF_LEGACY);
    assert!(b.legacy.high(), "the write raised the pin");
    assert!(b.hpet.legacy_asserted());
    assert_eq!(b.peek(REG_CONF) & CONF_LEGACY, CONF_LEGACY);

    // Enabling the counter is not a legacy write, and the pin is a level:
    // it does not pulse and it does not follow the other bit.
    let edges = b.legacy.edges();
    b.poke(REG_CONF, CONF_LEGACY);
    assert!(b.legacy.high());
    assert_eq!(b.legacy.edges(), edges, "a level, not a strobe");

    b.poke(REG_CONF, CONF_ENABLE);
    assert!(!b.legacy.high(), "and clearing the bit drops it again");
    assert!(!b.hpet.legacy_asserted());
}

#[test]
fn a_reset_opens_the_boards_gates_again() {
    let b = bench();
    b.poke(REG_CONF, CONF_LEGACY);
    assert!(b.legacy.high());
    b.hpet.reset(ResetKind::Cold);
    assert!(
        !b.legacy.high(),
        "ENABLE_CNF and LEG_RT_CNF are both zero after a reset (2.3.5)"
    );
}

#[test]
fn a_restored_machine_announces_the_route_it_came_back_with() {
    // The realize sweep asks every source what level it drives, and a
    // machine restored with `LEG_RT_CNF` set must answer high — otherwise
    // the board's gates and the register disagree and two timers end up on
    // IRQ0.
    let b = bench();
    b.poke(REG_CONF, CONF_LEGACY);
    let mut shape = MachineShape::new();
    shape.add_device("hpet", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("hpet", CLASS.name, CLASS.version).unwrap();
        b.hpet.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = bench();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("hpet", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.hpet.load(&mut chunk.reader()).unwrap();
    assert!(restored.hpet.legacy_asserted(), "the bit came back");
    restored.hpet.announce(LEGACY_PIN);
    assert!(restored.legacy.high(), "and so did the pin");
}

#[test]
fn the_capability_register_describes_the_part() {
    let b = bench();
    let cap = b.peek(REG_CAP);
    assert_eq!(cap & 0xff, REV_ID);
    assert_eq!((cap >> 8) & 0x1f, TIMERS as u64 - 1, "three timers");
    assert_ne!(cap & (1 << 13), 0, "a 64-bit main counter");
    assert_ne!(cap & (1 << 15), 0, "and the legacy replacement route");
    assert_eq!((cap >> 16) & 0xffff, 0x8086);
    assert_eq!(
        cap >> 32,
        DEFAULT_PERIOD_FS,
        "100 ns in femtoseconds, exactly as declared and never derived"
    );
    const { assert!(DEFAULT_PERIOD_FS <= MAX_PERIOD_FS) };
}

#[test]
fn the_counter_stands_still_until_it_is_enabled() {
    let b = bench();
    b.hpet.advance_to(1_000);
    assert_eq!(b.peek(REG_COUNTER), 0, "halted means halted");
    assert_eq!(Device::next_event_tick(&b.hpet), None);
    b.enable();
    b.hpet.advance_to(1_500);
    assert_eq!(
        b.peek(REG_COUNTER),
        500,
        "and it counts from where the enable happened, not from the epoch"
    );
}

#[test]
fn a_one_shot_comparator_fires_on_the_tick_the_scheduler_was_told_about() {
    let b = bench();
    b.enable();
    b.poke(b.timer(0), TIMER_ENABLE | TIMER_LEVEL);
    b.poke(b.timer(0) + 8, 100);

    // The tick the interrupt lands on is arithmetic on the counter and the
    // comparator — two integers — published for the scheduler to stop at.
    // No clock is read to compute it, and this is the assertion that would
    // fail if one were.
    assert_eq!(Device::next_event_tick(&b.hpet), Some(100));

    b.hpet.advance_to(99);
    assert!(!b.probes[0].high());
    assert_eq!(b.peek(REG_STATUS), 0);

    b.hpet.advance_to(100);
    assert!(b.probes[0].high(), "the line went up on the match");
    assert_eq!(b.peek(REG_STATUS) & 1, 1, "and the status bit with it");

    // Write one to clear, which is the acknowledge (spec 2.3.6).
    b.poke(REG_STATUS, 1);
    assert!(!b.probes[0].high());
    assert_eq!(b.peek(REG_STATUS), 0);
}

#[test]
fn a_counter_read_ahead_is_the_counter_a_step_would_leave_there() {
    // `counter_at` is what a processor standing ahead of this part's own
    // tick reads; it must be exactly what stepping there would leave,
    // comparators or not, and nothing at all while the counter is halted.
    let mut state = State {
        counter: 0xffff_fff0,
        tick: 7,
        ..State::default()
    };
    state.timers[0].conf = TIMER_ENABLE | TIMER_32BIT;
    state.timers[0].comp = 5;
    for delta in [0u64, 1, 15, 16, 21, 1_000] {
        assert_eq!(
            state.counter_at(state.tick + delta),
            state.counter,
            "halted"
        );
    }
    state.conf = CONF_ENABLE;
    for delta in [0u64, 1, 15, 16, 21, 1_000] {
        let mut stepped = state.clone();
        stepped.step(delta);
        assert_eq!(
            state.counter_at(state.tick + delta),
            stepped.counter,
            "{delta} ticks ahead"
        );
    }
    // A reader behind the part reads the part.
    assert_eq!(state.counter_at(0), state.counter);
}

#[test]
fn the_counters_position_is_a_function_of_its_tick_and_nothing_else() {
    // The falsifiable form of "a device never reads the wall clock": a
    // thousand reads take real time and move the counter by nothing.
    let b = bench();
    b.enable();
    b.hpet.advance_to(42);
    for _ in 0..1_000 {
        assert_eq!(b.peek(REG_COUNTER), 42);
    }
}

#[test]
fn a_periodic_timer_takes_its_accumulator_then_its_period() {
    let b = bench();
    b.enable();
    // The sequence every driver uses (spec 2.3.9.2.2): set the periodic and
    // value-set bits, write the first expiry, then write the period.
    b.poke(
        b.timer(1),
        TIMER_ENABLE | TIMER_LEVEL | TIMER_PERIODIC | TIMER_VAL_SET,
    );
    b.poke(b.timer(1) + 8, 100);
    assert_eq!(
        b.peek(b.timer(1)) & TIMER_VAL_SET,
        0,
        "the write clears the value-set bit"
    );
    b.poke(b.timer(1) + 8, 50);
    assert_eq!(
        b.peek(b.timer(1) + 8),
        100,
        "the comparator stands where it was"
    );

    assert_eq!(Device::next_event_tick(&b.hpet), Some(100));
    b.hpet.advance_to(100);
    assert!(b.probes[1].high());
    assert_eq!(
        b.peek(b.timer(1) + 8),
        150,
        "and hardware added the last value written"
    );
    assert_eq!(Device::next_event_tick(&b.hpet), Some(150));

    b.poke(REG_STATUS, 1 << 1);
    // A long step covering seven periods collapses into one interrupt and
    // leaves the phase exactly where the arithmetic says.
    b.hpet.advance_to(487);
    assert_eq!(b.peek(b.timer(1) + 8), 500);
}

#[test]
fn an_edge_triggered_timer_pulses_and_sets_no_status_bit() {
    let b = bench();
    b.enable();
    b.poke(b.timer(2), TIMER_ENABLE);
    b.poke(b.timer(2) + 8, 10);
    b.hpet.advance_to(10);
    assert_eq!(b.probes[2].edges(), 1, "one edge");
    assert!(!b.probes[2].high(), "and the line came back down");
    assert_eq!(
        b.peek(REG_STATUS),
        0,
        "the status bit is a level-triggered timer's, not an edge one's"
    );
}

#[test]
fn a_thirty_two_bit_timer_compares_only_the_low_half() {
    let b = bench();
    b.enable();
    b.poke(b.timer(0), TIMER_ENABLE | TIMER_LEVEL | TIMER_32BIT);
    // A comparator whose top half is nonsense: in 32-bit mode it is not
    // looked at, so the match is at 0x20 of the low half.
    b.poke(b.timer(0) + 8, 0xdead_beef_0000_0020);
    assert_eq!(Device::next_event_tick(&b.hpet), Some(0x20));
    b.hpet.advance_to(0x20);
    assert!(b.probes[0].high());
}

#[test]
fn a_thirty_two_bit_access_reaches_one_half_of_a_sixty_four_bit_register() {
    let b = bench();
    b.enable();
    b.hpet.advance_to(0x1_0000_0005);
    let mut low = [0u8; 4];
    let mut high = [0u8; 4];
    b.hpet
        .regs
        .read(REG_COUNTER, &mut low, MemAttrs::DEFAULT)
        .unwrap();
    b.hpet
        .regs
        .read(REG_COUNTER + 4, &mut high, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(u32::from_le_bytes(low), 5);
    assert_eq!(u32::from_le_bytes(high), 1);

    // And a 32-bit write leaves the other half alone, which is what makes
    // a two-step comparator write work.
    b.poke(b.timer(0) + 8, 0);
    b.hpet
        .regs
        .write(b.timer(0) + 12, &7u32.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(b.peek(b.timer(0) + 8), 7 << 32);
}

#[test]
fn a_debug_read_moves_nothing_and_a_debug_write_is_refused() {
    let b = bench();
    b.enable();
    b.poke(b.timer(0), TIMER_ENABLE | TIMER_LEVEL);
    b.poke(b.timer(0) + 8, 10);
    // A debugger read must not advance the counter, which is the one thing
    // a lazily advanced device does on a guest access.
    assert_eq!(b.peek_with(REG_COUNTER, MemAttrs::DEBUG), 0);
    assert_eq!(b.hpet.tick(), 0);
    assert!(
        b.hpet
            .regs
            .write(REG_STATUS, &1u64.to_le_bytes(), MemAttrs::DEBUG)
            .is_err(),
        "and there is no harmless write on this part"
    );
}

/// A counter a processor ahead of this part started holds its value until
/// that processor's tick and counts from there.
///
/// What `ENABLE_CNF` does at the instruction that sets it (§2.3.5), on a
/// board where this part may not be carried to the writer because another
/// processor has not reached it.
#[test]
fn a_counter_started_by_a_writer_ahead_counts_from_there() {
    let b = bench();
    b.enable();
    {
        let mut state = b.hpet.regs.state.lock();
        state.start = 100;
        b.hpet.regs.publish(&state);
    }
    b.hpet.advance_to(50);
    assert_eq!(b.peek(REG_COUNTER), 0, "it has not started yet");
    assert_eq!(
        b.hpet.regs.state.lock().counter_at(60),
        0,
        "nor for a reader"
    );
    b.hpet.advance_to(150);
    assert_eq!(b.peek(REG_COUNTER), 50, "fifty ticks since it did");
    assert_eq!(
        b.hpet.regs.state.lock().start,
        0,
        "and the hold-off is spent"
    );
}

/// A comparator written by a processor ahead of this part does not match
/// on the way from here to there.
///
/// The comparison is made on each increment of the counter (§2.3.8), so a
/// comparator the counter has already passed at the instant it was
/// written waits for a wrap — it does not fire on the increments this part
/// has yet to make, which all happened before the write.
#[test]
fn a_comparator_written_ahead_does_not_match_on_the_way_there() {
    let b = bench();
    b.enable();
    b.poke(b.timer(0), TIMER_ENABLE | TIMER_LEVEL | TIMER_32BIT);
    b.poke(b.timer(0) + 8, 10);
    {
        let mut state = b.hpet.regs.state.lock();
        // Written where the counter already reads 20.
        state.timers[0].from = 21;
        b.hpet.regs.publish(&state);
    }
    assert_eq!(
        Device::next_event_tick(&b.hpet),
        Some(10 + (1 << 32)),
        "the next equality is a whole 32-bit wrap away"
    );
    b.hpet.advance_to(30);
    assert!(!b.probes[0].high(), "no interrupt on the way to the write");
    assert_eq!(b.peek(REG_STATUS), 0);
}

/// Both hold-offs are state: a snapshot taken while one is still ahead of
/// this part has to carry it, and one taken with none writes the bytes it
/// always did.
#[test]
fn a_snapshot_carries_a_hold_off_a_writer_ahead_left() {
    let saved = bench();
    saved.enable();
    saved.poke(saved.timer(0), TIMER_ENABLE | TIMER_LEVEL);
    saved.poke(saved.timer(0) + 8, 5_000);
    let plain = save_bytes(&saved.hpet);
    {
        let mut state = saved.hpet.regs.state.lock();
        state.start = 900;
        state.timers[0].from = 901;
        saved.hpet.regs.publish(&state);
    }
    let bytes = save_bytes(&saved.hpet);
    assert!(
        bytes.len() > plain.len(),
        "a part with a hold-off says so, one without writes what it always did"
    );

    let restored = bench();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("hpet", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.hpet.load(&mut chunk.reader()).unwrap();
    let after = restored.hpet.regs.state.lock().clone();
    let before = saved.hpet.regs.state.lock().clone();
    assert_eq!(after, before, "every field came back, hold-offs included");
    assert_eq!(save_bytes(&restored.hpet), bytes);
}

/// One part's snapshot chunk, as bytes.
fn save_bytes(hpet: &Hpet) -> alloc::vec::Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("hpet", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("hpet", CLASS.name, CLASS.version).unwrap();
        hpet.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn a_snapshot_round_trips_the_whole_part() {
    let saved = bench();
    saved.enable();
    saved.poke(
        saved.timer(0),
        TIMER_ENABLE | TIMER_LEVEL | TIMER_PERIODIC | TIMER_VAL_SET,
    );
    saved.poke(saved.timer(0) + 8, 64);
    saved.poke(saved.timer(0) + 8, 64);
    saved.poke(saved.timer(2), TIMER_ENABLE);
    saved.poke(saved.timer(2) + 8, 1_000);
    saved.hpet.advance_to(70);

    let mut shape = MachineShape::new();
    shape.add_device("hpet", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("hpet", CLASS.name, CLASS.version).unwrap();
        saved.hpet.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = bench();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("hpet", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.hpet.load(&mut chunk.reader()).unwrap();

    // Copied out one at a time: two parts' state locks are both at
    // `LockRank::DEVICE`.
    let after = restored.hpet.regs.state.lock().clone();
    let before = saved.hpet.regs.state.lock().clone();
    assert_eq!(after, before, "every field came back");
    assert_eq!(restored.hpet.tick(), 70, "the position in its domain too");
    assert_eq!(
        Device::next_event_tick(&restored.hpet),
        Device::next_event_tick(&saved.hpet)
    );
    assert!(
        restored.probes[0].high(),
        "and a level-triggered timer that was asserting still is"
    );

    let mut shape = MachineShape::new();
    shape.add_device("hpet", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("hpet", CLASS.name, CLASS.version).unwrap();
        restored.hpet.save(&mut chunk).unwrap();
    }
    assert_eq!(w.to_vec().unwrap(), bytes);
}

#[test]
fn a_reset_halts_the_counter_and_drops_every_line() {
    let b = bench();
    b.enable();
    b.poke(b.timer(0), TIMER_ENABLE | TIMER_LEVEL);
    b.poke(b.timer(0) + 8, 5);
    b.hpet.advance_to(5);
    assert!(b.probes[0].high());
    b.hpet.reset(crate::core::device::ResetKind::Cold);
    assert!(!b.probes[0].high());
    assert_eq!(b.peek(REG_COUNTER), 0);
    assert_eq!(Device::next_event_tick(&b.hpet), None);

    // The main counter goes back to zero; the chip's position in its clock
    // domain does not, because a reset line does not move a crystal. The
    // reason is `pc.apic`'s: with the cursor zeroed, a warm reset of a
    // running board leaves the device and its domain disagreeing by the
    // whole uptime, and the next catch-up hands the counter all of it.
    assert_eq!(Device::current_tick(&b.hpet), 5);
    b.enable();
    b.poke(b.timer(0), TIMER_ENABLE | TIMER_LEVEL);
    b.poke(b.timer(0) + 8, 5);
    b.hpet.advance_to(9);
    assert!(
        !b.probes[0].high(),
        "four ticks have passed since the reset, not nine: a cursor left at zero would have              dragged the counter past a comparator the guest set after the reset"
    );
    b.hpet.advance_to(10);
    assert!(b.probes[0].high(), "and on the fifth it fires");
}

#[test]
fn a_period_longer_than_a_hundred_nanoseconds_is_refused() {
    // The specification's own cap (2.3.4). A machine file that declared a
    // slower counter would be describing a part no driver will accept.
    let props = Props::new().with("period", MAX_PERIOD_FS + 1);
    assert!(Hpet::new(&props).is_err());
    let props = Props::new().with("period", MAX_PERIOD_FS);
    assert!(Hpet::new(&props).is_ok());
}
