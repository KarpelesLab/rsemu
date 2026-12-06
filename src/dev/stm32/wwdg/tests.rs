use super::*;
use crate::core::props::Value;
use crate::core::registry::Registry;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::AtomicU32;
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
use alloc::vec::Vec;

/// An F4's: `WDGTB` at bits [8:7].
fn wwdg() -> Wwdg {
    Wwdg::with_shift(F4_WDGTB_SHIFT)
}

fn peek(d: &Wwdg, offset: u64) -> u32 {
    let mut word = [0u8; 4];
    d.regs
        .read(offset, &mut word, MemAttrs::DEFAULT)
        .expect("a word read is legal");
    u32::from_le_bytes(word)
}

fn poke(d: &Wwdg, offset: u64, value: u32) {
    d.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write is legal");
}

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

fn watch(d: &Wwdg, port: &str) -> Arc<Probe> {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(d, port, WireSource::new(wire, id)).expect("a pin this device drives");
    probe
}

fn edges(p: &Probe) -> u32 {
    p.edges.load(Ordering::Relaxed)
}

fn high(p: &Probe) -> bool {
    p.level.load(Ordering::Relaxed) == 1
}

#[test]
fn the_reset_values_are_the_manual_s() {
    let d = wwdg();
    assert_eq!(peek(&d, 0x00), 0x7f, "CR");
    assert_eq!(peek(&d, 0x04), 0x7f, "CFR");
    assert_eq!(peek(&d, 0x08), 0, "SR");
    assert!(!d.active());
}

#[test]
fn wwdg_resets_when_t_passes_0x3f_and_ewi_fires_one_tick_before() {
    let d = wwdg();
    let reset = watch(&d, "reset");
    let irq = watch(&d, "ewi");
    poke(&d, 0x04, CFR_EWI | 0x7f); // EWI on, window wide open
    poke(&d, 0x00, CR_WDGA | 0x43); // arm with T = 0x43
    // Three decrements take it to 0x40; the interrupt lands there.
    d.advance_to(3 * BASE_DIVIDER);
    assert_eq!(d.counter(), 0x40);
    assert!(d.early_wakeup());
    assert!(high(&irq), "EWIF is a level, not a pulse");
    assert_eq!(edges(&reset), 0, "one decrement still to go");

    d.advance_to(4 * BASE_DIVIDER);
    assert_eq!(edges(&reset), 1);
    assert_eq!(d.counter(), 0x3f);
    assert!(!d.active(), "a fired watchdog is a stopped watchdog");
    // Clearing EWIF is a write of *zero*; a write of one leaves it.
    poke(&d, 0x08, 1);
    assert!(d.early_wakeup());
    poke(&d, 0x08, 0);
    assert!(!d.early_wakeup());
    assert!(!high(&irq));
}

#[test]
fn without_ewi_nothing_interrupts_and_the_reset_still_lands() {
    let d = wwdg();
    let reset = watch(&d, "reset");
    let irq = watch(&d, "ewi");
    poke(&d, 0x00, CR_WDGA | 0x41);
    d.advance_to(2 * BASE_DIVIDER);
    assert_eq!(edges(&reset), 1);
    assert_eq!(edges(&irq), 0);
    assert!(!d.early_wakeup());
}

#[test]
fn lowering_wdgtb_under_a_running_counter_keeps_the_prescaler_in_range() {
    // Twenty thousand cycles into a 32768-cycle decrement, the divider is
    // dropped to 4096. The phase is more than one new period, and a model
    // that kept it as it stood subtracted it from the divider: a panic in
    // a debug build, a watchdog that never counts again in a release one.
    let d = wwdg();
    poke(&d, 0x04, (3 << F4_WDGTB_SHIFT) | 0x7f);
    poke(&d, 0x00, CR_WDGA | 0x7f);
    d.advance_to(20_000);
    assert_eq!(peek(&d, 0x00) & T_MASK, 0x7f, "no decrement yet");
    poke(&d, 0x04, 0x7f);
    // The low twelve bits of the phase survive: 20000 mod 4096 is 3616,
    // so the next decrement is 480 cycles away.
    let next = d.next_event_tick().expect("the watchdog is running");
    assert!(
        next > 20_000,
        "the next event is ahead, not wrapped: {next}"
    );
    d.advance_to(20_000 + 479);
    assert_eq!(peek(&d, 0x00) & T_MASK, 0x7f);
    d.advance_to(20_000 + 480);
    assert_eq!(peek(&d, 0x00) & T_MASK, 0x7e);
    d.advance_to(20_000 + 480 + BASE_DIVIDER);
    assert_eq!(
        peek(&d, 0x00) & T_MASK,
        0x7d,
        "and a whole period after that"
    );
}

#[test]
fn wdgtb_scales_the_period() {
    // WDGTB = 2 is a further divide by four, so a decrement costs 16384
    // PCLK1 cycles.
    let d = wwdg();
    let reset = watch(&d, "reset");
    poke(&d, 0x04, (2 << F4_WDGTB_SHIFT) | 0x7f);
    assert_eq!(peek(&d, 0x04) >> F4_WDGTB_SHIFT & 3, 2);
    poke(&d, 0x00, CR_WDGA | 0x41);
    d.advance_to(2 * 4 * BASE_DIVIDER - 1);
    assert_eq!(edges(&reset), 0);
    d.advance_to(2 * 4 * BASE_DIVIDER);
    assert_eq!(edges(&reset), 1);
}

#[test]
fn an_l4_puts_wdgtb_somewhere_else() {
    let d = Wwdg::with_shift(L4_WDGTB_SHIFT);
    assert_eq!(d.wdgtb_shift(), 11);
    poke(&d, 0x04, (3 << L4_WDGTB_SHIFT) | 0x7f);
    assert_eq!(peek(&d, 0x04), (3 << L4_WDGTB_SHIFT) | 0x7f);
    // And the F4's position is not a field here, so it reads back as zero.
    let d = Wwdg::with_shift(L4_WDGTB_SHIFT);
    poke(&d, 0x04, (3 << F4_WDGTB_SHIFT) | 0x7f);
    assert_eq!(peek(&d, 0x04), 0x7f);
}

#[test]
fn refreshing_wwdg_while_t_is_above_w_resets_immediately() {
    let d = wwdg();
    let reset = watch(&d, "reset");
    poke(&d, 0x04, 0x50); // window at 0x50
    poke(&d, 0x00, CR_WDGA | 0x7f);
    assert_eq!(edges(&reset), 0, "arming is not a refresh");
    // 0x7f is above the window, so this kick is too early.
    poke(&d, 0x00, CR_WDGA | 0x7f);
    assert_eq!(edges(&reset), 1);
    assert!(!d.active());
}

#[test]
fn a_refresh_inside_the_window_is_accepted() {
    let d = wwdg();
    let reset = watch(&d, "reset");
    poke(&d, 0x04, 0x50);
    poke(&d, 0x00, CR_WDGA | 0x7f);
    // 0x7f down to 0x4f is 48 decrements, which is inside the window.
    d.advance_to(48 * BASE_DIVIDER);
    assert_eq!(d.counter(), 0x4f);
    poke(&d, 0x00, CR_WDGA | 0x7f);
    assert_eq!(edges(&reset), 0);
    assert_eq!(d.counter(), 0x7f);
    assert!(d.active());
}

#[test]
fn the_window_is_wide_open_until_firmware_narrows_it() {
    // W resets to 0x7f, which no counter value exceeds, so every refresh
    // is in time however soon it comes.
    let d = wwdg();
    let reset = watch(&d, "reset");
    poke(&d, 0x00, CR_WDGA | 0x7f);
    for _ in 0..10 {
        poke(&d, 0x00, CR_WDGA | 0x7f);
    }
    assert_eq!(edges(&reset), 0);
}

#[test]
fn arming_with_t6_clear_resets_at_once() {
    // A counter below 0x40 has already run out, so activating there is a
    // reset rather than a very short timeout.
    let d = wwdg();
    let reset = watch(&d, "reset");
    poke(&d, 0x00, CR_WDGA | 0x3f);
    assert_eq!(edges(&reset), 1);
    assert!(!d.active());
}

#[test]
fn wdga_and_ewi_are_set_only() {
    let d = wwdg();
    poke(&d, 0x00, CR_WDGA | 0x7f);
    assert!(d.active());
    poke(&d, 0x00, 0x7f); // no WDGA in the value
    assert!(d.active(), "only a reset clears WDGA");
    assert_eq!(peek(&d, 0x00) & CR_WDGA, CR_WDGA);

    poke(&d, 0x04, CFR_EWI | 0x7f);
    poke(&d, 0x04, 0x7f);
    assert_eq!(peek(&d, 0x04) & CFR_EWI, CFR_EWI, "only a reset clears EWI");

    Device::reset(&d, ResetKind::Cold);
    assert!(!d.active());
    assert_eq!(peek(&d, 0x04) & CFR_EWI, 0);
}

#[test]
fn a_stopped_watchdog_has_no_next_event() {
    let d = wwdg();
    assert_eq!(Device::next_event_tick(&d), None);
    poke(&d, 0x00, CR_WDGA | 0x42);
    // Three decrements to the reset, and no EWI armed.
    assert_eq!(Device::next_event_tick(&d), Some(3 * BASE_DIVIDER));
    assert!(Device::is_lazy(&d));
    // With EWI armed the interrupt is the nearer event.
    let d = wwdg();
    poke(&d, 0x04, CFR_EWI | 0x7f);
    poke(&d, 0x00, CR_WDGA | 0x42);
    assert_eq!(Device::next_event_tick(&d), Some(2 * BASE_DIVIDER));
}

#[test]
fn a_debug_write_is_refused_and_a_debug_read_advances_nothing() {
    let d = wwdg();
    assert_eq!(
        d.regs
            .write(0x00, &(CR_WDGA | 0x7f).to_le_bytes(), MemAttrs::DEBUG),
        Err(BusError::BadAccess)
    );
    assert!(!d.active(), "a peek did not arm it");
    poke(&d, 0x00, CR_WDGA | 0x7f);
    let mut word = [0u8; 4];
    d.regs
        .read(0x00, &mut word, MemAttrs::DEBUG)
        .expect("reading CR is free");
    assert_eq!(u32::from_le_bytes(word), CR_WDGA | 0x7f);
    assert_eq!(d.tick(), 0, "and it did not advance time to answer");
}

#[test]
fn only_a_full_word_is_a_legal_access() {
    let d = wwdg();
    let mut byte = [0u8; 1];
    assert_eq!(
        d.regs.read(0x00, &mut byte, MemAttrs::DEFAULT),
        Err(BusError::BadAccess)
    );
    assert_eq!(
        d.regs.constraints(),
        AccessConstraints::word(Width::U32, Endian::Little)
    );
}

#[test]
fn a_u5_wdgtb_is_three_bits_and_divides_by_up_to_128() {
    let d = Wwdg::with_field(L4_WDGTB_SHIFT, U5_WDGTB_WIDTH);
    poke(&d, 0x04, 0xffff_ffff);
    assert_eq!(peek(&d, 0x04), 0x7f | CFR_EWI | (7 << 11));
    // WDGTB = 7: one decrement every 4096 * 128 PCLK cycles.
    poke(&d, 0x00, CR_WDGA | 0x7f);
    d.advance_to(4096 * 128 - 1);
    assert_eq!(d.counter(), 0x7f);
    d.advance_to(4096 * 128);
    assert_eq!(d.counter(), 0x7e);

    let mut shape = MachineShape::new();
    shape.add_device("wwdg", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("wwdg", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&d, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("wwdg", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    let restored = Wwdg::with_field(L4_WDGTB_SHIFT, U5_WDGTB_WIDTH);
    Device::load(&restored, &mut chunk.reader()).unwrap();
    assert_eq!(peek(&restored, 0x04), peek(&d, 0x04));
    // A two-bit part refuses the same snapshot: WDGTB = 7 does not fit.
    let chunk = reader
        .load("wwdg", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    let l4 = Wwdg::with_shift(L4_WDGTB_SHIFT);
    assert!(Device::load(&l4, &mut chunk.reader()).is_err());

    let props = Props::new()
        .with("wdgtb-shift", Value::from(11u64))
        .with("wdgtb-width", Value::from(3u64));
    assert!(Wwdg::new(&props).is_ok());
    let props = Props::new().with("wdgtb-width", Value::from(3u64));
    assert!(Wwdg::new(&props).is_err(), "three bits at 7 would hit EWI");
}

#[test]
fn a_snapshot_round_trips_to_identical_state_and_keeps_the_time_left() {
    let saved = wwdg();
    poke(&saved, 0x04, CFR_EWI | (1 << F4_WDGTB_SHIFT) | 0x60);
    poke(&saved, 0x00, CR_WDGA | 0x7f);
    // Twenty decrements of 8192 cycles each, plus a bit.
    saved.advance_to(20 * 2 * BASE_DIVIDER + 11);
    assert_eq!(saved.counter(), 0x7f - 20);

    let mut shape = MachineShape::new();
    shape.add_device("wwdg", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("wwdg", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = wwdg();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("wwdg", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    let offsets = [0x00, 0x04, 0x08];
    let before: Vec<u32> = offsets.iter().map(|o| peek(&saved, *o)).collect();
    let after: Vec<u32> = offsets.iter().map(|o| peek(&restored, *o)).collect();
    assert_eq!(before, after);
    assert_eq!(restored.tick(), saved.tick());
    assert_eq!(
        Device::next_event_tick(&restored),
        Device::next_event_tick(&saved),
        "a snapshot with 3 ms left has 3 ms left"
    );

    // And both fire at the same instant.
    let reset_saved = watch(&saved, "reset");
    let reset_restored = watch(&restored, "reset");
    let deadline = Device::next_event_tick(&saved).unwrap() + 64 * 2 * BASE_DIVIDER;
    saved.advance_to(deadline);
    restored.advance_to(deadline);
    assert_eq!(edges(&reset_saved), 1);
    assert_eq!(edges(&reset_restored), 1);
}

#[test]
fn a_corrupt_snapshot_is_refused() {
    let saved = wwdg();
    {
        let mut state = saved.regs.state.lock();
        state.t = 0xff; // past seven bits
    }
    let mut shape = MachineShape::new();
    shape.add_device("wwdg", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("wwdg", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("wwdg", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    assert!(Device::load(&wwdg(), &mut chunk.reader()).is_err());
}

#[test]
fn a_property_this_class_does_not_know_is_a_typo() {
    let props = Props::new().with("wdgtb-shift", Value::from(11u64));
    assert_eq!(Wwdg::new(&props).unwrap().wdgtb_shift(), 11);
    assert_eq!(Wwdg::new(&Props::new()).unwrap().wdgtb_shift(), 7);
    assert!(Wwdg::new(&Props::new().with("wdgtb", Value::from(11u64))).is_err());
    assert!(Wwdg::new(&Props::new().with("wdgtb-shift", Value::from(3u64))).is_err());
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
fn the_freeze_pin_holds_the_counter_while_a_debugger_has_the_core() {
    // A breakpoint inside the loop that refreshes `CR` is the case this
    // exists for: `DBGMCU_APB1_FZ.DBG_WWDG_STOP` stops the countdown
    // rather than letting it reset the board under the debugger.
    let d = wwdg();
    let reset = watch(&d, "reset");
    poke(&d, 0x00, CR_WDGA | T_MASK); // 64 decrements to the reset
    let deadline = 64 * BASE_DIVIDER;

    d.advance_to(deadline / 2);
    let held = d.counter();
    d.set_frozen(true);
    assert!(d.frozen());
    // Well past the deadline, and the counter has not moved.
    d.advance_to(deadline * 4);
    assert_eq!(d.counter(), held, "a frozen counter does not count");
    assert_eq!(edges(&reset), 0);
    assert_eq!(
        Device::next_event_tick(&d),
        None,
        "and it asks the scheduler for nothing"
    );

    // Released, it picks up exactly where it was: the remaining half of
    // the timeout, not the time the debugger spent looking at it.
    d.set_frozen(false);
    d.advance_to(deadline * 4 + deadline / 2 - 1);
    assert_eq!(edges(&reset), 0, "not yet");
    d.advance_to(deadline * 4 + deadline / 2);
    assert_eq!(edges(&reset), 1);
}

#[test]
fn the_schema_and_the_device_agree_about_pins_and_regions() {
    let d = wwdg();
    let schema = schema();
    assert!(schema.port_named("reset").is_some());
    assert!(schema.port_named("ewi").is_some());
    assert!(schema.port_named("freeze").is_some());
    // `freeze` is an input the debug unit drives, not an output: a
    // `connect` to it is still wrong.
    assert!(Device::connect(&d, "freeze", dummy_source()).is_err());
    assert!(Device::sink(&d, "freeze", &[WireId::new(1)]).is_some());
    assert!(Device::sink(&d, "reset", &[WireId::new(1)]).is_none());
    assert!(Device::region(&d, "").is_some());
    assert!(Device::region(&d, "regs").is_some());
    assert!(Device::region(&d, "counter").is_none());
}

// -- the clock gate (`super::super::gate`) -------------------------------

/// Draw the `enable` wire and hand back the source that drives it.
///
/// Drawing it is the assertion that RCC owns this clock, so the watchdog
/// is unclocked from that moment until something sets the bit — which is
/// what `RCC_APB1ENR` reads out of reset.
fn draw_enable(d: &Wwdg) -> WireSource {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let pin = Device::sink(d, gate::ENABLE_PIN, &[id]).expect("a WWDG has `enable`");
    let wire = Wire::builder()
        .source(id)
        .sink(pin.sink, pin.line)
        .build_shared();
    WireSource::new(wire, id)
}

#[test]
fn a_gated_watchdog_reads_as_zero_and_drops_writes() {
    // RM0090 §7.3.11: with `WWDGEN` clear the registers are not readable
    // and an access to them is not effective.
    let d = wwdg();
    poke(&d, 0x04, CFR_EWI | 0x40); // a window, and the early wakeup
    let enable = draw_enable(&d);

    assert_eq!(peek(&d, 0x00), 0, "the whole block reads as zero");
    assert_eq!(peek(&d, 0x04), 0);
    assert_eq!(peek(&d, 0x08), 0);

    poke(&d, 0x00, CR_WDGA | T_MASK);
    assert!(!d.active(), "the write armed nothing");

    // Removing a clock is not a reset: what was programmed is still there.
    enable.set(Level::High);
    assert_eq!(peek(&d, 0x04), CFR_EWI | 0x40);
    assert_eq!(peek(&d, 0x00), T_MASK, "`WDGA` never got set");
}

#[test]
fn a_gated_watchdog_does_not_count_and_cannot_reset_the_board() {
    // PCLK1 is the only clock this counter has, and `WWDGEN` is what
    // gives it: with the bit clear there is nothing to count out on.
    let d = wwdg();
    let reset = watch(&d, "reset");
    poke(&d, 0x00, CR_WDGA | T_MASK); // 64 decrements to the reset
    let deadline = 64 * BASE_DIVIDER;

    d.advance_to(deadline / 2);
    let held = d.counter();
    let enable = draw_enable(&d);
    assert_eq!(
        Device::next_event_tick(&d),
        None,
        "nothing for the scheduler to come back for"
    );

    // Well past the deadline, and the counter has not moved.
    d.advance_to(deadline * 4);
    assert_eq!(d.counter(), held, "an unclocked counter does not count");
    assert_eq!(edges(&reset), 0, "and a board it cannot count out on");

    enable.set(Level::High);
    assert!(
        Device::next_event_tick(&d).is_some(),
        "and the scheduler is armed again"
    );
    // It picks up from where it stopped: the decrements it did not make
    // while the clock was off are not owed to it.
    d.advance_to(deadline * 4 + BASE_DIVIDER);
    assert_eq!(d.counter(), held - 1, "one decrement, not thirty-two");
    assert_eq!(edges(&reset), 0);
    d.advance_to(deadline * 4 + (u64::from(held) - 0x3f) * BASE_DIVIDER);
    assert_eq!(edges(&reset), 1, "and the rest of the countdown is exact");
}

#[test]
fn an_unwired_enable_leaves_the_watchdog_counting() {
    // Every board written before the gate draws no wire, and none of them
    // may stop watching because this landed.
    let d = wwdg();
    let reset = watch(&d, "reset");
    poke(&d, 0x00, CR_WDGA | T_MASK);
    d.advance_to(64 * BASE_DIVIDER);
    assert_eq!(edges(&reset), 1);
}

#[test]
fn the_gate_takes_the_enable_pin_and_leaves_reset_to_the_output() {
    // `APB1RSTR.WWDGRST` has no pin here: `reset` is already the name of
    // the pulse this device drives at the board, and the two cannot share
    // it. So the class declares `enable` alone.
    let d = wwdg();
    let schema = schema();
    assert!(Device::sink(&d, gate::ENABLE_PIN, &[WireId::new(1)]).is_some());
    assert!(schema.port_named(gate::ENABLE_PIN).is_some());
    assert!(
        Device::sink(&d, gate::RESET_PIN, &[WireId::new(2)]).is_none(),
        "`reset` is an output, and a sink for it would shadow one"
    );
    assert!(Device::connect(&d, gate::RESET_PIN, dummy_source()).is_ok());
    assert!(
        Device::connect(&d, gate::ENABLE_PIN, dummy_source()).is_err(),
        "and `enable` is an input, so it drives nothing"
    );
}

/// A wire with one source, so a pin has something to drive.
fn dummy_source() -> WireSource {
    let id = WireId::new(9);
    WireSource::new(Wire::builder().source(id).build_shared(), id)
}
