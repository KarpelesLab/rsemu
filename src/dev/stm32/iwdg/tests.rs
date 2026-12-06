use super::*;
use crate::core::props::Value;
use crate::core::registry::Registry;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::AtomicU32;
use crate::core::wire::{Wire, WireIdAllocator};

/// An F4's: no window register.
fn iwdg() -> Iwdg {
    Iwdg::with_window(false)
}

fn peek(d: &Iwdg, offset: u64) -> u32 {
    let mut word = [0u8; 4];
    d.regs
        .read(offset, &mut word, MemAttrs::DEFAULT)
        .expect("a word read is legal");
    u32::from_le_bytes(word)
}

fn poke(d: &Iwdg, offset: u64, value: u32) {
    d.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write is legal");
}

/// Counts the rising edges of the reset line.
#[derive(Debug, Default)]
struct Probe {
    edges: AtomicU32,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        if level.is_high() {
            self.edges.fetch_add(1, Ordering::Relaxed);
        }
    }
}

fn watch(d: &Iwdg) -> Arc<Probe> {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(d, "reset", WireSource::new(wire, id)).expect("the reset pin");
    probe
}

fn resets(p: &Probe) -> u32 {
    p.edges.load(Ordering::Relaxed)
}

/// Unlock, set the prescaler and the reload, then start.
fn arm(d: &Iwdg, pr: u32, rlr: u32) {
    poke(d, 0x00, KEY_UNLOCK);
    poke(d, 0x04, pr);
    poke(d, 0x08, rlr);
    poke(d, 0x00, KEY_START);
}

// -- the u5 variant ------------------------------------------------------

/// Follows the level of the early wakeup line.
#[derive(Debug, Default)]
struct Level1 {
    high: AtomicU32,
}

impl WireSink for Level1 {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.high
            .store(u32::from(level.is_high()), Ordering::Relaxed);
    }
}

fn watch_irq(d: &Iwdg) -> Arc<Level1> {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Level1::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(d, IRQ_PIN, WireSource::new(wire, id)).expect("a u5 has irq");
    probe
}

#[test]
fn the_u5_hal_init_sequence_completes() {
    // `HAL_IWDG_Init`: start, unlock, PR, RLR, EWCR, poll SR for all four
    // update flags, then WINR (which reloads).
    let d = Iwdg::u5();
    assert_eq!(d.region.len(), REGISTER_BYTES_U5);
    poke(&d, 0x00, KEY_START);
    poke(&d, 0x00, KEY_UNLOCK);
    poke(&d, 0x04, 0x8); // /1024
    poke(&d, 0x08, 0xfff);
    poke(&d, 0x14, EWCR_EWIE | EWCR_EWIC | 0x100);
    assert_eq!(peek(&d, 0x0c), SR_PVU | SR_RVU | SR_EWU);
    d.advance_to(d.tick() + UPDATE_CYCLES);
    assert_eq!(peek(&d, 0x0c), 0, "the poll ends");
    assert_eq!(peek(&d, 0x04), 0x8, "four bits of PR");
    assert_eq!(peek(&d, 0x14), EWCR_EWIE | 0x100, "EWIC reads zero");
    poke(&d, 0x10, 0xfff);
    assert_eq!(d.counter(), 0xfff);
    // /1024 per decrement.
    d.advance_to(d.tick() + 1024);
    assert_eq!(d.counter(), 0xffe);
}

#[test]
fn the_u5_early_wakeup_fires_at_ewit_and_ewic_clears_it() {
    let d = Iwdg::u5();
    let irq = watch_irq(&d);
    let reset = watch(&d);
    poke(&d, 0x00, KEY_UNLOCK);
    poke(&d, 0x14, EWCR_EWIE | 0x10);
    poke(&d, 0x08, 0x20);
    poke(&d, 0x00, KEY_START);
    // From 0x20 to 0x10 is sixteen decrements of four cycles; the event
    // is published, so a scheduler lands on it exactly.
    let start = d.tick();
    // `EWU` clears first.
    assert_eq!(Device::next_event_tick(&d), Some(start + UPDATE_CYCLES));
    d.advance_to(start + UPDATE_CYCLES);
    assert_eq!(Device::next_event_tick(&d), Some(start + 16 * 4));
    d.advance_to(start + 16 * 4 - 1);
    assert!(!d.early_wakeup());
    d.advance_to(start + 16 * 4);
    assert!(d.early_wakeup());
    assert_eq!(peek(&d, 0x0c) & SR_EWIF, SR_EWIF);
    assert_eq!(irq.high.load(Ordering::Relaxed), 1);
    // The handler acknowledges with the registers locked.
    poke(&d, 0x14, EWCR_EWIC);
    assert!(!d.early_wakeup());
    assert_eq!(irq.high.load(Ordering::Relaxed), 0);
    assert_eq!(
        peek(&d, 0x14),
        EWCR_EWIE | 0x10,
        "the lock kept EWIT and EWIE"
    );
    // And the reset still comes when nobody kicks.
    d.advance_to(start + 0x21 * 4);
    assert_eq!(resets(&reset), 1);

    // Without EWIE, no flag.
    let quiet = Iwdg::u5();
    poke(&quiet, 0x00, KEY_UNLOCK);
    poke(&quiet, 0x14, 0x10);
    poke(&quiet, 0x08, 0x20);
    poke(&quiet, 0x00, KEY_START);
    quiet.advance_to(quiet.tick() + 20 * 4);
    assert!(!quiet.early_wakeup());

    // An F4 has neither the register nor the pin.
    assert_eq!(peek(&iwdg(), 0x14), 0);
    assert!(Device::connect(&iwdg(), IRQ_PIN, watch_source()).is_err());
}

#[test]
fn a_u5_snapshot_round_trips_to_identical_state() {
    let saved = Iwdg::u5();
    poke(&saved, 0x00, KEY_UNLOCK);
    poke(&saved, 0x04, 0xa);
    poke(&saved, 0x14, EWCR_EWIE | 0xff0);
    poke(&saved, 0x00, KEY_START);
    saved.advance_to(saved.tick() + 20_000);
    assert!(saved.early_wakeup());

    let mut shape = MachineShape::new();
    shape.add_device("iwdg", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("iwdg", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = Iwdg::u5();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("iwdg", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    let before = *saved.regs.state.lock();
    let after = *restored.regs.state.lock();
    assert_eq!(after, before);
    assert_eq!(
        Iwdg::new(&Props::new().with("variant", Value::from("u5")))
            .unwrap()
            .variant(),
        Variant::U5
    );
}

fn watch_source() -> WireSource {
    let id = WireId::new(3);
    WireSource::new(Wire::builder().source(id).build_shared(), id)
}

#[test]
fn an_unkicked_watchdog_resets_after_prescaler_times_reload_lsi_ticks() {
    // PR = 0 is a divider of four and RLR = 0xFFF is 4096 decrements, so
    // the timeout is 4 * 4096 = 16384 LSI cycles — the 512 ms at 32 kHz
    // RM0090 Table 96 gives for this pair.
    let d = iwdg();
    let reset = watch(&d);
    arm(&d, 0, 0xfff);
    d.advance_to(16_383);
    assert_eq!(resets(&reset), 0, "not yet");
    d.advance_to(16_384);
    assert_eq!(resets(&reset), 1);
    // And it is a one-shot: nothing wired the pulse to a reset, so the
    // counter stops rather than pulsing forever.
    d.advance_to(100_000);
    assert_eq!(resets(&reset), 1);
    assert!(!d.started());
}

#[test]
fn the_prescaler_scales_the_timeout() {
    // /256 with a reload of 1 is 2 * 256 = 512 LSI cycles.
    let d = iwdg();
    let reset = watch(&d);
    arm(&d, 6, 1);
    d.advance_to(511);
    assert_eq!(resets(&reset), 0);
    d.advance_to(512);
    assert_eq!(resets(&reset), 1);

    // "111: divider /256" is reserved and the table stops there, so a
    // seven behaves as a six rather than as a divider of 512.
    let d = iwdg();
    let reset = watch(&d);
    arm(&d, 7, 1);
    d.advance_to(512);
    assert_eq!(resets(&reset), 1);
}

#[test]
fn reloading_with_aaaa_restarts_the_count() {
    let d = iwdg();
    let reset = watch(&d);
    arm(&d, 0, 0xff); // 4 * 256 = 1024 cycles
    d.advance_to(1000);
    assert_eq!(resets(&reset), 0);
    poke(&d, 0x00, KEY_RELOAD);
    assert_eq!(d.counter(), 0xff);
    d.advance_to(2000);
    assert_eq!(resets(&reset), 0, "the kick landed");
    d.advance_to(1000 + 1024);
    assert_eq!(resets(&reset), 1);
}

#[test]
fn pr_and_rlr_are_writable_only_after_5555() {
    let d = iwdg();
    // The reset values, and a write that lands nowhere.
    assert_eq!(peek(&d, 0x04), 0);
    assert_eq!(peek(&d, 0x08), 0xfff);
    poke(&d, 0x04, 5);
    poke(&d, 0x08, 0x123);
    assert_eq!(peek(&d, 0x04), 0, "still locked");
    assert_eq!(peek(&d, 0x08), 0xfff);

    poke(&d, 0x00, KEY_UNLOCK);
    poke(&d, 0x04, 5);
    poke(&d, 0x08, 0x123);
    assert_eq!(peek(&d, 0x04), 5);
    assert_eq!(peek(&d, 0x08), 0x123);

    // Any other key closes it again — including the kick, which is the
    // trap: a driver that reloads between two configuration writes loses
    // the second.
    poke(&d, 0x00, KEY_RELOAD);
    poke(&d, 0x08, 0x456);
    assert_eq!(peek(&d, 0x08), 0x123, "the kick re-locked it");
}

#[test]
fn kr_is_write_only() {
    let d = iwdg();
    poke(&d, 0x00, KEY_START);
    assert_eq!(peek(&d, 0x00), 0, "a read of KR returns zero");
    assert!(d.started(), "even though the write took effect");
}

#[test]
fn a_started_watchdog_cannot_be_stopped_by_any_key() {
    let d = iwdg();
    let reset = watch(&d);
    arm(&d, 0, 0x0f); // 4 * 16 = 64 cycles
    for key in [0u32, 0x5555, 0x1234, 0xffff, 0xcccc] {
        poke(&d, 0x00, key);
    }
    assert!(d.started());
    // Starting an already-started watchdog is not a reload either, so the
    // original deadline stands.
    d.advance_to(64);
    assert_eq!(resets(&reset), 1);
}

#[test]
fn the_update_flags_stay_set_for_five_lsi_cycles() {
    let d = iwdg();
    poke(&d, 0x00, KEY_UNLOCK);
    assert_eq!(peek(&d, 0x0c), 0, "SR is clear to begin with");
    poke(&d, 0x04, 3);
    assert_eq!(peek(&d, 0x0c), SR_PVU);
    poke(&d, 0x08, 0x20);
    assert_eq!(peek(&d, 0x0c), SR_PVU | SR_RVU);
    d.advance_to(UPDATE_CYCLES - 1);
    assert_eq!(peek(&d, 0x0c), SR_PVU | SR_RVU, "still crossing");
    d.advance_to(UPDATE_CYCLES);
    assert_eq!(peek(&d, 0x0c), 0);
    // SR is read-only.
    poke(&d, 0x0c, 0xffff_ffff);
    assert_eq!(peek(&d, 0x0c), 0);
}

#[test]
fn the_window_rejects_an_early_reload_with_a_reset() {
    let d = Iwdg::with_window(true);
    let reset = watch(&d);
    poke(&d, 0x00, KEY_UNLOCK);
    poke(&d, 0x04, 0); // /4
    poke(&d, 0x08, 0xff); // reload 255
    poke(&d, 0x00, KEY_UNLOCK);
    poke(&d, 0x10, 0x40); // window 64 — and this reloads too
    assert_eq!(peek(&d, 0x10), 0x40);
    poke(&d, 0x00, KEY_START);
    assert_eq!(resets(&reset), 0);

    // A kick while the counter is still above the window is too early.
    poke(&d, 0x00, KEY_RELOAD);
    assert_eq!(resets(&reset), 1, "255 is above the window of 64");
    assert!(!d.started());
}

#[test]
fn a_reload_inside_the_window_is_accepted() {
    let d = Iwdg::with_window(true);
    let reset = watch(&d);
    poke(&d, 0x00, KEY_UNLOCK);
    poke(&d, 0x08, 0xff);
    poke(&d, 0x00, KEY_UNLOCK);
    poke(&d, 0x10, 0x40);
    poke(&d, 0x00, KEY_START);
    // 4 cycles per decrement; 200 decrements takes it to 55, under 64.
    d.advance_to(4 * 200);
    assert_eq!(d.counter(), 0xff - 200);
    poke(&d, 0x00, KEY_RELOAD);
    assert_eq!(resets(&reset), 0);
    assert_eq!(d.counter(), 0xff);
}

#[test]
fn a_part_without_a_window_has_no_winr() {
    let d = iwdg();
    assert!(!d.has_window());
    poke(&d, 0x00, KEY_UNLOCK);
    poke(&d, 0x10, 0x40);
    assert_eq!(peek(&d, 0x10), 0, "an F4 has no window register");
    // …and no reload came with the write, so a started watchdog's deadline
    // is untouched by it.
    let reset = watch(&d);
    arm(&d, 0, 0x0f);
    d.advance_to(32);
    poke(&d, 0x00, KEY_UNLOCK);
    poke(&d, 0x10, 0x40);
    d.advance_to(64);
    assert_eq!(resets(&reset), 1);
}

#[test]
fn a_frozen_counter_does_not_advance() {
    let d = iwdg();
    let reset = watch(&d);
    arm(&d, 0, 0x0f); // 64 cycles
    d.advance_to(32);
    assert_eq!(d.counter(), 7);
    d.set_frozen(true);
    d.advance_to(10_000);
    assert_eq!(resets(&reset), 0, "the debugger has it held");
    assert_eq!(d.counter(), 7);
    assert_eq!(
        Device::next_event_tick(&d),
        None,
        "nothing is coming while it is held"
    );
    d.set_frozen(false);
    d.advance_to(10_032);
    assert_eq!(resets(&reset), 1, "and it picks up where it stopped");
}

#[test]
fn the_freeze_pin_is_what_the_debug_unit_drives() {
    let d = iwdg();
    let src = WireId::new(1);
    let pin = Device::sink(&d, "freeze", &[src]).expect("freeze");
    // A net holds its sinks weakly, so the device has to own this one.
    let weak = Arc::downgrade(&pin.sink);
    drop(pin);
    let alive = weak.upgrade().expect("the watchdog still owns it");
    arm(&d, 0, 0x0f);
    alive.set_level(src, 0, Level::High);
    d.advance_to(10_000);
    assert!(d.started(), "held");
    alive.set_level(src, 0, Level::Low);
    d.advance_to(10_064);
    assert!(!d.started());
    assert!(Device::sink(&d, "halt", &[src]).is_none());
}

#[test]
fn the_next_event_is_the_reset_or_the_soonest_flag() {
    let d = iwdg();
    assert_eq!(Device::next_event_tick(&d), None, "stopped, nothing to do");
    poke(&d, 0x00, KEY_UNLOCK);
    poke(&d, 0x04, 0);
    assert_eq!(
        Device::next_event_tick(&d),
        Some(UPDATE_CYCLES),
        "PVU has to clear"
    );
    d.advance_to(UPDATE_CYCLES);
    poke(&d, 0x08, 0x0f);
    d.advance_to(2 * UPDATE_CYCLES);
    poke(&d, 0x00, KEY_START);
    assert_eq!(Device::next_event_tick(&d), Some(2 * UPDATE_CYCLES + 64));
    assert!(Device::is_lazy(&d));
}

#[test]
fn a_debug_write_is_refused_and_a_debug_read_advances_nothing() {
    let d = iwdg();
    assert_eq!(
        d.regs
            .write(0x00, &KEY_START.to_le_bytes(), MemAttrs::DEBUG),
        Err(BusError::BadAccess)
    );
    assert!(!d.started(), "a peek did not arm it");
    arm(&d, 0, 0x0f);
    let mut word = [0u8; 4];
    d.regs
        .read(0x08, &mut word, MemAttrs::DEBUG)
        .expect("reading RLR is free");
    assert_eq!(u32::from_le_bytes(word), 0x0f);
    assert_eq!(d.tick(), 0, "and it did not advance time to answer");
}

#[test]
fn only_a_full_word_is_a_legal_access() {
    let d = iwdg();
    let mut byte = [0u8; 1];
    assert_eq!(
        d.regs.read(0x08, &mut byte, MemAttrs::DEFAULT),
        Err(BusError::BadAccess)
    );
    assert_eq!(
        d.regs.constraints(),
        AccessConstraints::word(Width::U32, Endian::Little)
    );
}

#[test]
fn a_reset_stops_it_and_restores_the_reset_values_but_not_the_tick() {
    let d = iwdg();
    arm(&d, 5, 0x123);
    d.advance_to(500);
    Device::reset(&d, ResetKind::Cold);
    assert!(!d.started());
    assert_eq!(peek(&d, 0x04), 0);
    assert_eq!(peek(&d, 0x08), 0xfff);
    assert_eq!(d.tick(), 500, "the domain did not rewind");
}

#[test]
fn a_snapshot_round_trips_to_identical_state_and_keeps_the_time_left() {
    let saved = Iwdg::with_window(true);
    poke(&saved, 0x00, KEY_UNLOCK);
    poke(&saved, 0x04, 2); // /16
    poke(&saved, 0x08, 0x0ff);
    poke(&saved, 0x00, KEY_UNLOCK);
    poke(&saved, 0x10, 0x010);
    poke(&saved, 0x00, KEY_START);
    saved.advance_to(16 * 200 + 7);
    let left = saved.counter();
    assert_eq!(left, 0xff - 200);

    let mut shape = MachineShape::new();
    shape.add_device("iwdg", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("iwdg", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = Iwdg::with_window(true);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("iwdg", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    let offsets = [0x00, 0x04, 0x08, 0x0c, 0x10];
    let before: Vec<u32> = offsets.iter().map(|o| peek(&saved, *o)).collect();
    let after: Vec<u32> = offsets.iter().map(|o| peek(&restored, *o)).collect();
    assert_eq!(before, after);
    assert_eq!(restored.counter(), left);
    assert_eq!(restored.tick(), saved.tick());
    assert_eq!(
        Device::next_event_tick(&restored),
        Device::next_event_tick(&saved),
        "a snapshot with 3 ms left has 3 ms left"
    );

    // And it expires at the same instant the original would have.
    let reset_saved = watch(&saved);
    let reset_restored = watch(&restored);
    let deadline = saved.tick() + 16 * (u64::from(left) + 1) - 7;
    saved.advance_to(deadline);
    restored.advance_to(deadline);
    assert_eq!(resets(&reset_saved), 1);
    assert_eq!(resets(&reset_restored), 1);
}

#[test]
fn a_corrupt_snapshot_is_refused() {
    let saved = iwdg();
    {
        let mut state = saved.regs.state.lock();
        state.counter = 0x1234; // past twelve bits
    }
    let mut shape = MachineShape::new();
    shape.add_device("iwdg", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("iwdg", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("iwdg", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    assert!(Device::load(&iwdg(), &mut chunk.reader()).is_err());
}

#[test]
fn a_property_this_class_does_not_know_is_a_typo() {
    let props = Props::new().with("window", Value::from(true));
    assert!(Iwdg::new(&props).unwrap().has_window());
    assert!(!Iwdg::new(&Props::new()).unwrap().has_window());
    assert!(Iwdg::new(&Props::new().with("windowed", Value::from(true))).is_err());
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
    let d = iwdg();
    let schema = schema();
    assert!(schema.port_named("reset").is_some());
    assert!(schema.port_named("freeze").is_some());
    // The schema has the `u5`'s early wakeup pin; an F4 refuses it.
    assert!(schema.port_named("irq").is_some());
    assert!(Device::sink(&d, "freeze", &[WireId::new(1)]).is_some());
    assert!(Device::connect(&d, "irq", dummy_source()).is_err());
    assert!(Device::region(&d, "").is_some());
    assert!(Device::region(&d, "regs").is_some());
    assert!(Device::region(&d, "counter").is_none());
}

/// A wire with one source, so a pin has something to drive.
fn dummy_source() -> WireSource {
    let id = WireId::new(9);
    WireSource::new(Wire::builder().source(id).build_shared(), id)
}
