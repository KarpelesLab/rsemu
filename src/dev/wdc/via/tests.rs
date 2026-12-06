use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::{Wire, WireId};
use alloc::string::ToString;
use alloc::vec::Vec;

fn port(via: &Via) -> Arc<ViaPort> {
    Arc::new(ViaPort {
        shared: Arc::clone(&via.shared),
    })
}

fn peek(via: &Via, index: u64) -> u8 {
    let mut byte = [0u8; 1];
    port(via)
        .read(index, &mut byte, MemAttrs::DEFAULT)
        .expect("a byte read is legal");
    byte[0]
}

fn peek_debug(via: &Via, index: u64) -> u8 {
    let mut byte = [0u8; 1];
    port(via)
        .read(index, &mut byte, MemAttrs::DEBUG)
        .expect("a byte read is legal");
    byte[0]
}

fn poke(via: &Via, index: u64, value: u8) {
    port(via)
        .write(index, &[value], MemAttrs::DEFAULT)
        .expect("a byte write is legal");
}

/// A wire with one source, so the IRQ pin has something to drive.
fn dummy_source() -> WireSource {
    let src = WireId::new(1);
    WireSource::new(Wire::builder().source(src).build_shared(), src)
}

#[test]
fn the_two_ports_read_back_differently_and_that_is_the_point() {
    let via = Via::bare();
    // Port B: outputs read the register, inputs read the pin.
    poke(&via, 0x2, 0x0f); // DDRB: low nibble out
    poke(&via, 0x0, 0xff); // ORB
    via.set_port_b(0xa0);
    assert_eq!(peek(&via, 0x0), 0xaf, "0xA from the pins, 0xF from ORB");
    assert_eq!(via.port_b(), 0xaf);

    // Port A: every pin reads the pin, and nothing but the output register
    // is driving the ones that are outputs here.
    poke(&via, 0x3, 0xf0); // DDRA: high nibble out
    poke(&via, 0x1, 0x55); // ORA
    via.set_port_a(0x0f);
    assert_eq!(peek(&via, 0x1), 0x5f);
    assert_eq!(peek(&via, 0xf), 0x5f, "$F is $1 without the handshake");
    assert_eq!(peek(&via, 0x2), 0x0f);
    assert_eq!(peek(&via, 0x3), 0xf0);
}

#[test]
fn timer_one_counts_phi2_down_and_sets_its_flag_once() {
    let via = Via::bare();
    // Both timers come up armed at zero, so both time out on tick 1 and
    // are then done. Get that out of the way, and with it the check that
    // it happens at all: an unarmed timer would report no event.
    assert_eq!(via.shared.next_event.load(Ordering::Relaxed), 1);
    via.advance_to(1);
    assert_eq!(via.ifr() & (IFR_T1 | IFR_T2), IFR_T1 | IFR_T2);
    poke(&via, 0xd, IFR_T1 | IFR_T2);
    assert_eq!(via.shared.next_event.load(Ordering::Relaxed), NO_EVENT);

    // A count of 9 in one-shot mode: loading T1C-H starts it.
    poke(&via, 0x4, 0x09); // T1L-L
    poke(&via, 0x5, 0x00); // T1C-H: transfer and go
    assert_eq!(via.timer1(), 9);
    assert_eq!(via.ifr() & IFR_T1, 0);
    assert_eq!(
        via.shared.next_event.load(Ordering::Relaxed),
        11,
        "a counter of 9 loaded on tick 1 times out on tick 11"
    );

    via.advance_to(10);
    assert_eq!(via.timer1(), 0);
    assert_eq!(via.ifr() & IFR_T1, 0, "not yet");

    via.advance_to(11);
    assert_eq!(via.ifr() & IFR_T1, IFR_T1, "IFR6 on the count to zero");
    assert_eq!(via.timer1(), 0xffff, "and it rolls over");

    // One-shot: a second pass through zero raises nothing, and there is no
    // further event to schedule.
    poke(&via, 0xd, IFR_T1); // clear it by writing a 1
    assert_eq!(via.ifr() & IFR_T1, 0);
    via.advance_to(11 + 0x1_0000);
    assert_eq!(via.ifr() & IFR_T1, 0, "one shot means one");
    assert_eq!(via.shared.next_event.load(Ordering::Relaxed), NO_EVENT);
}

#[test]
fn reading_the_low_counter_clears_the_flag_and_reading_the_latch_does_not() {
    // The distinction Table 2-7 exists to draw.
    let via = Via::bare();
    poke(&via, 0x4, 0x02);
    poke(&via, 0x5, 0x00);
    via.advance_to(3);
    assert_eq!(via.ifr() & IFR_T1, IFR_T1);

    assert_eq!(peek(&via, 0x6), 0x02, "T1L-L");
    assert_eq!(peek(&via, 0x7), 0x00, "T1L-H");
    assert_eq!(via.ifr() & IFR_T1, IFR_T1, "a latch read clears nothing");

    let _ = peek(&via, 0x4);
    assert_eq!(via.ifr() & IFR_T1, 0, "a counter read does");
}

#[test]
fn free_run_reloads_from_the_latches_and_keeps_going() {
    let via = Via::bare();
    poke(&via, 0xb, ACR_T1_FREE_RUN);
    poke(&via, 0x4, 0x03);
    poke(&via, 0x5, 0x00); // period 4
    via.advance_to(4);
    assert_eq!(via.ifr() & IFR_T1, IFR_T1);
    assert_eq!(via.timer1(), 3, "reloaded from the latches");

    poke(&via, 0xd, IFR_T1);
    via.advance_to(8);
    assert_eq!(via.ifr() & IFR_T1, IFR_T1, "and again");
    assert_eq!(via.timer1(), 3);

    // Many periods in one budget is still one flag and the right phase.
    poke(&via, 0xd, IFR_T1);
    via.advance_to(8 + 4 * 1000 + 2);
    assert_eq!(via.ifr() & IFR_T1, IFR_T1);
    assert_eq!(via.timer1(), 1);
}

#[test]
fn timer_two_counts_phi2_unless_it_is_told_to_count_pb6() {
    let via = Via::bare();
    poke(&via, 0x8, 0x05); // T2 low latch
    poke(&via, 0x9, 0x00); // T2C-H: transfer and go
    assert_eq!(via.timer2(), 5);
    via.advance_to(6);
    assert_eq!(via.ifr() & IFR_T2, IFR_T2);
    // Reading T2C-L clears it (Table 2-9).
    let _ = peek(&via, 0x8);
    assert_eq!(via.ifr() & IFR_T2, 0);

    // Pulse-counting mode: nothing drives PB6, so nothing counts.
    let via = Via::bare();
    poke(&via, 0xb, ACR_T2_PULSE);
    poke(&via, 0x8, 0x05);
    poke(&via, 0x9, 0x00);
    via.advance_to(1000);
    assert_eq!(via.timer2(), 5, "no pulses, no counting");
    assert_eq!(via.ifr() & IFR_T2, 0);
}

#[test]
fn the_enable_register_sets_and_clears_by_its_top_bit() {
    let via = Via::bare();
    assert_eq!(peek(&via, 0xe), 0x80, "read back with bit 7 set");

    poke(&via, 0xe, 0x80 | IFR_T1 | IFR_T2); // set both timer enables
    assert_eq!(peek(&via, 0xe), 0x80 | IFR_T1 | IFR_T2);
    poke(&via, 0xe, IFR_T2); // bit 7 clear: clear timer 2's
    assert_eq!(peek(&via, 0xe), 0x80 | IFR_T1);
    poke(&via, 0xe, 0x00);
    assert_eq!(peek(&via, 0xe), 0x80 | IFR_T1, "a zero changes nothing");
}

#[test]
fn the_interrupt_output_follows_the_flags_and_their_enables() {
    let via = Via::bare();
    via.connect_irq(dummy_source());
    assert_eq!(via.irq_level(), Level::Low);

    // A flag with no enable does not interrupt, and bit 7 stays clear.
    poke(&via, 0x4, 0x01);
    poke(&via, 0x5, 0x00);
    via.advance_to(2);
    assert_eq!(via.ifr() & IFR_T1, IFR_T1);
    assert_eq!(via.ifr() & IFR_ANY, 0, "IFR7 is the *enabled* wired-OR");
    assert_eq!(via.irq_level(), Level::Low);

    // Enabling it asserts immediately — the expression is combinational.
    poke(&via, 0xe, 0x80 | IFR_T1);
    assert_eq!(via.irq_level(), Level::High);
    assert_eq!(via.ifr() & IFR_ANY, IFR_ANY);

    // And clearing the flag deasserts it.
    poke(&via, 0xd, IFR_T1);
    assert_eq!(via.irq_level(), Level::Low);
}

#[test]
fn a_debug_access_advances_nothing_and_clears_nothing() {
    let via = Via::bare();
    poke(&via, 0x4, 0x01);
    poke(&via, 0x5, 0x00);
    via.advance_to(2);
    assert_eq!(via.ifr() & IFR_T1, IFR_T1);
    assert_eq!(peek_debug(&via, 0x4), 0xff, "the counter rolled over");
    assert_eq!(via.ifr() & IFR_T1, IFR_T1, "and the flag is still there");

    assert_eq!(
        port(&via).write(0x5, &[0x00], MemAttrs::DEBUG),
        Err(BusError::BadAccess)
    );
}

#[test]
fn only_byte_accesses_are_accepted() {
    let via = Via::bare();
    let p = port(&via);
    assert_eq!(
        p.read(0, &mut [0u8; 2], MemAttrs::DEFAULT),
        Err(BusError::BadAccess)
    );
    assert_eq!(
        p.write(0, &[0, 0], MemAttrs::DEFAULT),
        Err(BusError::BadAccess)
    );
    assert_eq!(p.constraints().min, Width::U8);
}

#[test]
fn a_reset_clears_the_control_registers_and_leaves_the_timers() {
    let via = Via::bare();
    poke(&via, 0x2, 0xff);
    poke(&via, 0x0, 0xa5);
    poke(&via, 0x4, 0x34);
    poke(&via, 0x5, 0x12);
    poke(&via, 0xe, 0x80 | IFR_T1);
    via.reset(ResetKind::Cold);
    assert_eq!(peek(&via, 0x2), 0, "DDRB");
    assert_eq!(peek(&via, 0xe), 0x80, "IER");
    assert_eq!(via.timer1(), 0x1234, "§3.9: the counters survive it");
    assert_eq!(peek(&via, 0x6), 0x34, "and so do the latches");
}

#[test]
fn the_whole_register_block_is_the_region() {
    let via = Via::bare();
    assert_eq!(via.region("").expect("mapped").len(), REGISTER_COUNT);
    assert!(via.region("regs").is_some());
    assert!(via.region("porta").is_none());
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let saved = Via::bare();
    poke(&saved, 0x3, 0xff);
    poke(&saved, 0x1, 0x5a);
    poke(&saved, 0xb, ACR_T1_FREE_RUN);
    poke(&saved, 0x4, 0xff);
    poke(&saved, 0x5, 0x01);
    poke(&saved, 0xe, 0x80 | IFR_T1);
    saved.advance_to(200);

    let mut shape = MachineShape::new();
    shape.add_device("via", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("via", CLASS_NAME, STATE_VERSION).unwrap();
        saved.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = Via::bare();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("via", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();

    let before: Vec<u8> = (0..16).map(|i| peek_debug(&saved, i)).collect();
    let after: Vec<u8> = (0..16).map(|i| peek_debug(&restored, i)).collect();
    assert_eq!(before, after);
    assert_eq!(restored.ticks(), 200, "and it resumes from the same tick");

    // Both keep running identically from there.
    saved.advance_to(1000);
    restored.advance_to(1000);
    assert_eq!(saved.timer1(), restored.timer1());
    assert_eq!(saved.ifr(), restored.ifr());
}

#[test]
fn the_class_is_registrable_and_takes_no_properties() {
    let mut registry = crate::core::Registry::new();
    register(&mut registry).expect("a fresh registry");
    let class = registry.get(CLASS_NAME).expect("registered");
    assert_eq!(class.version, STATE_VERSION);
    assert!(class.properties.is_empty());
    let device = (class.construct)(&Props::new()).expect("nothing to give it");
    assert_eq!(device.class().name, CLASS_NAME);
    assert!(device.is_lazy(), "the timers are sampled");
    assert!(device.connect("ca1", dummy_source()).is_err());

    let e = Via::new(&Props::new().with("port", "console"))
        .expect_err("a property it does not have")
        .to_string();
    assert!(e.contains("port"), "{e}");
}
