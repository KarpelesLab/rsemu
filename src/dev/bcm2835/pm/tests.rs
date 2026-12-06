use super::*;

fn w(p: &Pm, off: u64, v: u32) {
    let port = Port {
        shared: Arc::clone(&p.shared),
    };
    port.write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r(p: &Pm, off: u64) -> u32 {
    let port = Port {
        shared: Arc::clone(&p.shared),
    };
    let mut b = [0u8; 4];
    port.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(b)
}

#[test]
fn the_watchdog_counts_down_and_fires_once_armed() {
    let p = Pm::new(&Props::new()).unwrap();
    w(&p, WDOG, PASSWORD | 1000);
    assert_eq!(p.next_event_tick(), None, "loaded but not armed");
    w(&p, RSTC, PASSWORD | WRCFG_FULL_RESET);
    assert_eq!(p.next_event_tick(), Some(1000));
    p.shared.advance_to(400);
    assert_eq!(r(&p, WDOG), 600);
    p.shared.advance_to(999);
    assert_eq!(p.fired(), 0);
    p.shared.advance_to(1000);
    assert_eq!(p.fired(), 1);
    assert_eq!(r(&p, RSTC) & WRCFG_MASK, 0, "disarmed by firing");
    assert_eq!(p.next_event_tick(), None);
}

#[test]
fn feeding_restarts_the_count_and_a_wrong_password_is_ignored() {
    let p = Pm::new(&Props::new()).unwrap();
    w(&p, WDOG, PASSWORD | 100);
    w(&p, RSTC, PASSWORD | WRCFG_FULL_RESET);
    p.shared.advance_to(90);
    w(&p, WDOG, PASSWORD | 100);
    assert_eq!(p.next_event_tick(), Some(190));
    w(&p, WDOG, 100); // no password
    assert_eq!(p.next_event_tick(), Some(190));
    w(&p, RSTC, PASSWORD);
    assert_eq!(p.next_event_tick(), None, "WRCFG cleared disarms");
}

#[test]
fn rsts_survives_a_warm_reset_and_not_a_cold_one() {
    let p = Pm::new(&Props::new()).unwrap();
    w(&p, RSTS, PASSWORD | 0x555);
    w(&p, WDOG, PASSWORD | 7);
    p.reset(ResetKind::Warm);
    assert_eq!(p.rsts(), 0x555);
    assert_eq!(r(&p, WDOG), 0);
    p.reset(ResetKind::Cold);
    assert_eq!(p.rsts(), 0);
}

#[test]
fn a_debug_read_has_no_effect_and_a_debug_write_is_refused() {
    let p = Pm::new(&Props::new()).unwrap();
    let port = Port {
        shared: Arc::clone(&p.shared),
    };
    let attrs = MemAttrs {
        debug: true,
        ..MemAttrs::DEFAULT
    };
    let mut b = [0u8; 4];
    port.read(WDOG, &mut b, attrs).unwrap();
    assert!(
        port.write(WDOG, &(PASSWORD | 5).to_le_bytes(), attrs)
            .is_err()
    );
}

#[test]
fn state_round_trips() {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    let save = |d: &Pm| {
        let mut shape = MachineShape::new();
        shape.add_device("pm", CLASS_NAME).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut ch = wr.chunk("pm", CLASS_NAME, STATE_VERSION).unwrap();
            d.save(&mut ch).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let p = Pm::new(&Props::new()).unwrap();
    p.shared.advance_to(50);
    w(&p, WDOG, PASSWORD | 500);
    w(&p, RSTC, PASSWORD | WRCFG_FULL_RESET);
    w(&p, RSTS, PASSWORD | 0x15);
    let bytes = save(&p);
    let other = Pm::new(&Props::new()).unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("pm", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    assert_eq!(save(&other), bytes);
    assert_eq!(other.next_event_tick(), Some(550));
}

/// The whole path: a described board, a guest arming the watchdog
/// through the bus, and the scheduler resetting the machine when it
/// expires.
#[test]
fn an_expiry_resets_the_whole_machine() {
    use crate::core::clock::GlobalTime;
    let mut options = crate::machine::BuildOptions::new();
    options.classes.insert(schema());
    bind(&mut options.bindings).unwrap();
    let mut registry = crate::core::Registry::new();
    register(&mut registry).unwrap();
    let text = concat!(
        "machine \"m\" {\n",
        "  osc wd = 65536 Hz\n",
        "  space mem { width = 32 }\n",
        "  object pm \"bcm2835.pm\" { clock = wd }\n",
        "  map mem 0x20100000 size 4K = pm\n",
        "}\n"
    );
    let mut machine =
        crate::machine::build("t.machine", text, &registry, &options).expect("builds");
    let space = Arc::clone(machine.space("mem").unwrap());
    let poke = |off: u64, v: u32| {
        space
            .write(
                0x2010_0000 + off,
                Width::U32,
                u64::from(v),
                MemAttrs::DEFAULT,
            )
            .unwrap();
    };
    poke(RSTS, PASSWORD | 0x3f);
    // About 10 ms.
    poke(WDOG, PASSWORD | 655);
    poke(RSTC, PASSWORD | WRCFG_FULL_RESET);
    machine.run_for(GlobalTime::from_nanos(5_000_000)).unwrap();
    assert_eq!(machine.requested_resets(), 0);
    machine.run_for(GlobalTime::from_nanos(10_000_000)).unwrap();
    assert_eq!(machine.requested_resets(), 1);
    assert_eq!(
        machine.last_requested_reset(),
        Some(ResetKind::Warm),
        "a warm reset of the board"
    );
    let rsts = space
        .read(0x2010_0000 + RSTS, Width::U32, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(rsts, 0x3f, "the boot partition survives");
}
