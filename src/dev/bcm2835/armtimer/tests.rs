use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::AtomicU32;
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
use alloc::vec::Vec;

fn port(t: &ArmTimer) -> Port {
    Port {
        shared: Arc::clone(&t.shared),
    }
}

fn read(t: &ArmTimer, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    port(t).read(offset, &mut buf, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(buf)
}

fn write(t: &ArmTimer, offset: u64, value: u32) {
    port(t)
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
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

fn with_irq() -> (ArmTimer, Arc<Probe>) {
    let t = ArmTimer::with_defaults();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    t.connect(IRQ_PIN, WireSource::new(wire, id)).unwrap();
    (t, probe)
}

#[test]
fn registers_come_out_of_reset_with_the_documented_values() {
    let t = ArmTimer::with_defaults();
    assert_eq!(read(&t, CONTROL), 0x003e_0020);
    assert_eq!(read(&t, PREDIV), 0x7d);
    assert_eq!(read(&t, IRQ_CLEAR), 0x544d_5241, "\"ARMT\"");
    assert_eq!(read(&t, RAW_IRQ), 0);
    assert_eq!(t.next_event_tick(), None);
}

#[test]
fn the_period_is_load_plus_one_count_clocks_of_apb_over_the_dividers() {
    // Pre-divider 0 and prescale /16: sixteen APB ticks a count clock.
    let (t, probe) = with_irq();
    write(&t, PREDIV, 0);
    write(&t, LOAD, 9);
    write(&t, CONTROL, CTL_32BIT | (1 << 2) | CTL_IE | CTL_ENABLE);
    assert_eq!(t.next_event_tick(), Some(160));
    t.advance_to(159);
    assert_eq!(read(&t, VALUE), 0);
    assert_eq!(read(&t, RAW_IRQ), 0);
    t.advance_to(160);
    assert_eq!(read(&t, VALUE), 9, "reloaded");
    assert_eq!(read(&t, RAW_IRQ), 1);
    assert_eq!(read(&t, MASKED_IRQ), 1);
    assert_eq!(probe.level.load(Ordering::Relaxed), 1);
    write(&t, IRQ_CLEAR, 0);
    assert_eq!(probe.level.load(Ordering::Relaxed), 0);
    assert_eq!(t.next_event_tick(), Some(320));
}

#[test]
fn the_reset_predivider_divides_by_126() {
    let t = ArmTimer::with_defaults();
    write(&t, LOAD, 1000);
    write(&t, CONTROL, CTL_32BIT | CTL_ENABLE);
    t.advance_to(126 * 3 + 125);
    assert_eq!(read(&t, VALUE), 997);
}

#[test]
fn reload_waits_for_the_next_wrap_and_sixteen_bit_mode_truncates() {
    let t = ArmTimer::with_defaults();
    write(&t, PREDIV, 0);
    write(&t, LOAD, 0x1_0004);
    write(&t, CONTROL, CTL_ENABLE); // 16-bit, /1
    assert_eq!(read(&t, VALUE), 4, "the low half of Load");
    write(&t, RELOAD, 2);
    t.advance_to(3);
    assert_eq!(read(&t, VALUE), 1, "Reload does not reload at once");
    t.advance_to(5);
    assert_eq!(read(&t, VALUE), 2, "but the wrap takes it");
    assert_eq!(read(&t, RAW_IRQ), 1, "raw sets with the interrupt off");
    assert_eq!(read(&t, MASKED_IRQ), 0);
}

#[test]
fn the_free_running_counter_counts_on_its_own_prescaler() {
    let t = ArmTimer::with_defaults();
    // Pre-scaler 0x3e: APB / 63.
    write(&t, CONTROL, CONTROL_RESET | CTL_FRC_ENABLE);
    t.advance_to(63 * 10 + 5);
    assert_eq!(read(&t, FREE_RUNNING), 10);
    write(&t, CONTROL, CONTROL_RESET);
    t.advance_to(100_000);
    assert_eq!(read(&t, FREE_RUNNING), 10, "frozen while disabled");
}

#[test]
fn a_debug_read_is_harmless_and_a_debug_write_refused() {
    let t = ArmTimer::with_defaults();
    let mut b = [0u8; 4];
    port(&t).read(CONTROL, &mut b, MemAttrs::DEBUG).unwrap();
    assert_eq!(u32::from_le_bytes(b), CONTROL_RESET);
    assert!(
        port(&t)
            .write(CONTROL, &[0, 0, 0, 0], MemAttrs::DEBUG)
            .is_err()
    );
    assert_eq!(read(&t, CONTROL), CONTROL_RESET);
}

fn snapshot(t: &ArmTimer) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("at", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("at", CLASS.name, CLASS.version).unwrap();
        t.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let saved = ArmTimer::with_defaults();
    write(&saved, PREDIV, 3);
    write(&saved, LOAD, 500);
    write(
        &saved,
        CONTROL,
        CONTROL_RESET | CTL_32BIT | CTL_ENABLE | CTL_FRC_ENABLE,
    );
    saved.advance_to(12_345);
    let bytes = snapshot(&saved);
    let restored = ArmTimer::with_defaults();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("at", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();
    let want = *saved.shared.regs.lock();
    assert_eq!(*restored.shared.regs.lock(), want);
    assert_eq!(snapshot(&restored), bytes, "identical state bytes");
    saved.advance_to(99_999);
    restored.advance_to(99_999);
    assert_eq!(restored.value(), saved.value());
    assert_eq!(read(&restored, FREE_RUNNING), read(&saved, FREE_RUNNING));
    assert_eq!(restored.next_event_tick(), saved.next_event_tick());
}

#[test]
fn a_board_binds_the_apb_clock_and_the_scheduler_raises_the_interrupt() {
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
        "  osc apb = 250000000 Hz\n",
        "  space mem { width = 32 }\n",
        "  object sram \"ram\" { size = 4K }\n",
        "  object timer \"bcm2835.armtimer\" { clock = apb }\n",
        "  map mem 0x00000000 size 4K = sram\n",
        "  map mem 0x2000b400 size 0x24 = timer\n",
        "}\n"
    );
    let mut machine =
        crate::machine::build("t.machine", text, &registry, &options).expect("the board builds");
    let space = Arc::clone(machine.space("mem").expect("mem"));
    let base = 0x2000_b400u64;
    let poke = |offset: u64, value: u32| {
        space
            .write(
                base + offset,
                Width::U32,
                u64::from(value),
                MemAttrs::DEFAULT,
            )
            .unwrap();
    };
    let peek = |offset: u64| -> u32 {
        space
            .read(base + offset, Width::U32, MemAttrs::DEFAULT)
            .unwrap() as u32
    };
    // 250 MHz / (249 + 1) = 1 MHz count clock; Load 999 is a millisecond.
    poke(PREDIV, 249);
    poke(LOAD, 999);
    poke(CONTROL, CTL_32BIT | CTL_IE | CTL_ENABLE);
    machine.run_for(GlobalTime::from_nanos(500_000)).unwrap();
    assert_eq!(peek(RAW_IRQ), 0);
    let v = peek(VALUE);
    assert!((495..=505).contains(&v), "half a millisecond: {v}");
    machine.run_for(GlobalTime::from_nanos(500_100)).unwrap();
    assert_eq!(peek(MASKED_IRQ), 1, "the interrupt landed");
}
