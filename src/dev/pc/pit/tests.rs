use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::{Wire, WireIdAllocator};

/// The counter-latch command for `counter`.
const fn latch(counter: u8) -> u8 {
    counter << 6
}

/// A control word: counter, access mode, timer mode, BCD.
const fn control(counter: u8, access: u8, mode: u8, bcd: bool) -> u8 {
    (counter << 6) | (access << 4) | (mode << 1) | (bcd as u8)
}

fn peek(pit: &Pit8254, port: u64) -> u8 {
    let mut byte = [0u8; 1];
    pit.regs
        .read(port, &mut byte, MemAttrs::DEFAULT)
        .expect("a byte read is legal");
    byte[0]
}

fn peek_debug(pit: &Pit8254, port: u64) -> u8 {
    let mut byte = [0u8; 1];
    pit.regs
        .read(port, &mut byte, MemAttrs::DEBUG)
        .expect("a debugger may look");
    byte[0]
}

fn poke(pit: &Pit8254, port: u64, value: u8) {
    pit.regs
        .write(port, &[value], MemAttrs::DEFAULT)
        .expect("a byte write is legal");
}

/// Program `counter` and give it a 16-bit reload through the low/high
/// access mode, returning the tick the counting element is loaded on.
fn program(pit: &Pit8254, counter: u8, mode: u8, reload: u16) -> u64 {
    poke(pit, 3, control(counter, 3, mode, false));
    poke(pit, u64::from(counter), reload as u8);
    poke(pit, u64::from(counter), (reload >> 8) as u8);
    // The count reaches the counting element on the next clock pulse.
    let at = pit.tick() + 1;
    pit.advance_to(at);
    at
}

/// The level of `counter`'s output at each of `n` consecutive ticks,
/// starting from wherever the chip already stands.
fn samples(pit: &Pit8254, counter: usize, n: u64) -> alloc::vec::Vec<bool> {
    let start = pit.tick();
    let mut out = alloc::vec::Vec::new();
    for i in 0..n {
        pit.advance_to(start + i);
        out.push(pit.out(counter));
    }
    out
}

/// The chip caught up to `target` exactly as [`Registers::advance_to`]
/// does it — one event at a time, the soonest of the three — minus the
/// pins.
fn caught_up(state: &State, target: u64) -> State {
    let mut s = state.clone();
    while s.tick < target {
        let span = target - s.tick;
        s.step(s.next_event().unwrap_or(span).clamp(1, span));
    }
    s
}

/// A counter read at a processor's own position ([`Counter::at`]) is the
/// counter catch-up would leave there, field for field — output, null
/// count and all — in every mode, across reloads and terminal counts.
///
/// It steps by *this* counter's own events where catch-up steps by the
/// soonest of all three, so the two only agree because a counter's
/// behaviour between two of its events composes; this is what says so.
#[test]
fn a_counter_read_ahead_is_the_counter_catch_up_would_leave_there() {
    for mode in 0..=5u8 {
        for (reload, bcd) in [
            (2u16, false),
            (3, false),
            (5, false),
            (7, false),
            (0x10, true),
        ] {
            let pit = Pit8254::default_device();
            poke(&pit, 3, control(0, 3, mode, bcd));
            poke(&pit, 0, reload as u8);
            poke(&pit, 0, (reload >> 8) as u8);
            // Counter 1 on a different period, so that catch-up's steps
            // are cut by events this counter does not have.
            poke(&pit, 3, control(1, 3, 2, false));
            poke(&pit, 1, 3);
            poke(&pit, 1, 0);
            let state = pit.regs.state.lock().clone();
            for delta in 0..64 {
                let ahead = state.counters[0].at(delta);
                let there = caught_up(&state, state.tick + delta);
                assert_eq!(
                    ahead, there.counters[0],
                    "mode {mode}, reload {reload:#x}, {delta} ticks ahead"
                );
            }
        }
    }
}

/// Wire `gate2` up so a test can drive it as the board would.
fn gate2(pit: &Pit8254) -> WireSource {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let pin = pit.sink("gate2", &[id]).expect("counter 2 has a gate pin");
    let wire = Wire::builder()
        .source(id)
        .sink(pin.sink, pin.line)
        .build_shared();
    let source = WireSource::new(wire, id);
    source.raise();
    source
}

#[test]
fn mode_3_is_a_square_wave_and_an_odd_count_spends_the_extra_tick_high() {
    // The BIOS's own control word for counter 0: low-then-high, mode 3.
    let pit = Pit8254::default_device();
    assert_eq!(program(&pit, 0, 3, 6), 1);
    assert_eq!(
        samples(&pit, 0, 12),
        [
            true, true, true, false, false, false, true, true, true, false, false, false
        ],
        "an even count splits evenly, over several periods"
    );

    let pit = Pit8254::default_device();
    program(&pit, 0, 3, 5);
    assert_eq!(
        samples(&pit, 0, 10),
        [
            true, true, true, false, false, true, true, true, false, false
        ],
        "five is three high and two low, and the period is still five"
    );
}

#[test]
fn mode_2_pulses_low_for_one_tick_of_each_period() {
    let pit = Pit8254::default_device();
    program(&pit, 0, 2, 4);
    assert_eq!(
        samples(&pit, 0, 9),
        [true, true, true, false, true, true, true, false, true],
        "one low tick every four, which is what makes IRQ0 a rate"
    );
}

#[test]
fn a_mode_2_reload_of_zero_means_65536() {
    // How the PC gets its 18.2 Hz tick: the BIOS writes zero, not 65536,
    // because 65536 does not fit in the sixteen bits it has.
    let pit = Pit8254::default_device();
    let loaded = program(&pit, 0, 2, 0);
    pit.advance_to(loaded + 65_534);
    assert!(pit.out(0), "still counting");
    pit.advance_to(loaded + 65_535);
    assert!(!pit.out(0), "the count reached one");
    pit.advance_to(loaded + 65_536);
    assert!(pit.out(0), "and the period is 65536 ticks, not zero");
}

#[test]
fn mode_0_goes_high_at_terminal_count_and_stays_there() {
    let pit = Pit8254::default_device();
    let loaded = program(&pit, 0, 0, 3);
    assert!(!pit.out(0), "mode 0 takes OUT low on the control word");
    pit.advance_to(loaded + 2);
    assert!(!pit.out(0));
    pit.advance_to(loaded + 3);
    assert!(pit.out(0), "terminal count");
    pit.advance_to(loaded + 3 + 70_000);
    assert!(pit.out(0), "and it stays high while the counter wraps");
    assert_eq!(
        Device::next_event_tick(&pit),
        None,
        "a spent mode-0 counter has nothing left to do"
    );
}

#[test]
fn the_low_then_high_access_mode_takes_two_writes_and_two_reads() {
    let pit = Pit8254::default_device();
    poke(&pit, 3, control(0, 3, 2, false));
    poke(&pit, 0, 0x34);
    assert_eq!(
        Device::next_event_tick(&pit),
        None,
        "half a count is not a count: nothing is loaded yet"
    );
    pit.advance_to(50);
    poke(&pit, 0, 0x12);
    assert_eq!(
        Device::next_event_tick(&pit),
        Some(51),
        "and the second byte arms it for the next clock"
    );
    pit.advance_to(51);

    // Reading it back takes two reads too, low byte first.
    poke(&pit, 3, latch(0));
    assert_eq!(peek(&pit, 0), 0x34);
    assert_eq!(peek(&pit, 0), 0x12);
}

#[test]
fn the_latch_command_freezes_what_a_later_read_returns() {
    let pit = Pit8254::default_device();
    let loaded = program(&pit, 0, 2, 1_000);
    pit.advance_to(loaded + 100);
    poke(&pit, 3, latch(0));
    // The counter keeps counting while the latch holds.
    pit.advance_to(loaded + 400);
    let low = peek(&pit, 0);
    let high = peek(&pit, 0);
    assert_eq!(u16::from_le_bytes([low, high]), 900, "the latched value");

    // With the latch consumed, a read sees the counting element itself.
    poke(&pit, 3, latch(0));
    let live = u16::from_le_bytes([peek(&pit, 0), peek(&pit, 0)]);
    assert_eq!(live, 600, "and the counter never stopped");
}

#[test]
fn the_read_back_command_reports_the_output_and_the_null_count() {
    let pit = Pit8254::default_device();
    poke(&pit, 3, control(0, 3, 2, false));
    poke(&pit, 0, 4);
    poke(&pit, 0, 0);

    // Latch status only, for counter 0: bit 4 clear, bit 5 set.
    poke(&pit, 3, 0xc0 | 0x20 | 0x02);
    let status = peek(&pit, 0);
    assert_eq!(status & 0x40, 0x40, "written but not yet loaded");
    assert_eq!(status & 0x80, 0x80, "mode 2 idles OUT high");
    assert_eq!(status & 0x0f, control(0, 0, 2, false) & 0x0f);
    assert_eq!((status >> 4) & 3, 3, "the access mode, read back");

    // One clock loads the counting element and clears the null count.
    pit.advance_to(pit.tick() + 1);
    poke(&pit, 3, 0xc0 | 0x20 | 0x02);
    assert_eq!(peek(&pit, 0) & 0x40, 0, "loaded now");

    // Both halves at once: the status byte comes back before the count.
    poke(&pit, 3, 0xc0 | 0x02);
    assert_eq!(peek(&pit, 0) & 0x80, 0x80, "the status byte first");
    assert_eq!(peek(&pit, 0), 4, "then the latched count, low byte first");
}

#[test]
fn a_low_gate_stops_counter_2_in_the_periodic_modes() {
    for mode in [2u8, 3] {
        let pit = Pit8254::default_device();
        let gate = gate2(&pit);
        let loaded = program(&pit, 2, mode, 10);
        pit.advance_to(loaded + 4);
        poke(&pit, 3, latch(2));
        let running = u16::from_le_bytes([peek(&pit, 2), peek(&pit, 2)]);

        gate.lower();
        pit.advance_to(loaded + 400);
        assert!(pit.out(2), "a low gate forces OUT high in modes 2 and 3");
        poke(&pit, 3, latch(2));
        let stopped = u16::from_le_bytes([peek(&pit, 2), peek(&pit, 2)]);
        assert_eq!(stopped, running, "and the counting element is frozen");

        // Raising it again restarts the period on the next clock.
        gate.raise();
        pit.advance_to(pit.tick() + 1);
        poke(&pit, 3, latch(2));
        let restarted = u16::from_le_bytes([peek(&pit, 2), peek(&pit, 2)]);
        assert_eq!(restarted, 10, "a rising gate reloads");
        pit.advance_to(pit.tick() + 3);
        poke(&pit, 3, latch(2));
        let moved = u16::from_le_bytes([peek(&pit, 2), peek(&pit, 2)]);
        assert!(moved < 10, "and the counter is running again: {moved}");
    }
}

#[test]
fn a_debug_read_consumes_neither_the_byte_toggle_nor_the_latch() {
    let pit = Pit8254::default_device();
    let loaded = program(&pit, 0, 2, 0x1234);
    pit.advance_to(loaded + 0x34);
    poke(&pit, 3, latch(0));

    // Three debug reads, all of them the low byte of the latched value.
    assert_eq!(peek_debug(&pit, 0), 0x00);
    assert_eq!(peek_debug(&pit, 0), 0x00);
    assert_eq!(peek_debug(&pit, 0), 0x00);
    // And the guest's own sequence is exactly where it left it.
    assert_eq!(peek(&pit, 0), 0x00);
    assert_eq!(peek(&pit, 0), 0x12);

    // A debug read of the control port is the open bus, and a debug write
    // is refused outright.
    assert_eq!(peek_debug(&pit, 3), OPEN_BUS);
    assert!(pit.regs.write(3, &[0], MemAttrs::DEBUG).is_err());
    assert!(pit.regs.write(0, &[0], MemAttrs::DEBUG).is_err());
}

#[test]
fn a_debug_read_advances_nothing() {
    let pit = Pit8254::default_device();
    program(&pit, 0, 2, 100);
    let before = pit.tick();
    let _ = peek_debug(&pit, 0);
    assert_eq!(pit.tick(), before);
}

#[test]
fn the_next_event_is_always_ahead_of_the_current_tick() {
    let pit = Pit8254::default_device();
    assert_eq!(
        Device::next_event_tick(&pit),
        None,
        "an unprogrammed chip has nothing to do"
    );
    for mode in [0u8, 1, 2, 3, 4, 5] {
        let pit = Pit8254::default_device();
        let gate = gate2(&pit);
        program(&pit, 2, mode, 7);
        // Modes 1 and 5 wait for a gate edge, so give them one.
        gate.lower();
        gate.raise();
        for _ in 0..40 {
            let now = Device::current_tick(&pit);
            let Some(at) = Device::next_event_tick(&pit) else {
                break;
            };
            assert!(at > now, "mode {mode}: {at} must be past {now}");
            pit.advance_to(at);
        }
    }
}

#[test]
fn the_control_port_is_write_only_and_only_bytes_are_taken() {
    let pit = Pit8254::default_device();
    assert_eq!(peek(&pit, 3), OPEN_BUS);
    assert!(pit.regs.read(0, &mut [0u8; 2], MemAttrs::DEFAULT).is_err());
    assert!(pit.regs.write(0, &[0u8; 4], MemAttrs::DEFAULT).is_err());
    assert!(pit.region("").is_some());
    assert!(pit.region("regs").is_some());
    assert!(pit.region("nope").is_none());
}

/// A count written by a processor standing five clocks past this chip's
/// own tick is loaded on the clock after *that*, not on the next one here.
///
/// The data sheet loads a written count on the next CLK pulse after the
/// write; on a crystal two processors share the chip stands where the
/// round began, so the write's own instant is where the pulse belongs.
/// Loading it here instead starts the count — and so the terminal count
/// that raises IRQ 0 — that many clocks early.
#[test]
fn a_count_written_ahead_of_the_chip_loads_where_it_was_written() {
    let mut ahead = State::default();
    ahead.counters[0].program(control(0, 3, 0, false));
    ahead.counters[0].write(16, 0);
    ahead.counters[0].write(0, 5);
    assert_eq!(
        ahead.next_event(),
        Some(6),
        "five clocks to the write, then the pulse that loads"
    );
    ahead.step(6);
    assert!(ahead.counters[0].loaded, "loaded on that pulse");
    assert_eq!(ahead.counters[0].load_delay, 0, "and the delay is spent");
    assert_eq!(
        ahead.next_event(),
        Some(16),
        "terminal count a whole count after the load"
    );

    // The same write made where the chip stands: everything five clocks
    // earlier, which is the whole of the difference.
    let mut here = State::default();
    here.counters[0].program(control(0, 3, 0, false));
    here.counters[0].write(16, 0);
    here.counters[0].write(0, 0);
    assert_eq!(here.next_event(), Some(1));
    here.step(1);
    assert!(here.counters[0].loaded);
    assert_eq!(here.next_event(), Some(16));
    assert_eq!(ahead.tick, here.tick + 5);
}

/// A delayed load is state: a snapshot taken before the pulse has to carry
/// it, and one taken with no delay writes the bytes it always did.
#[test]
fn a_snapshot_carries_a_delayed_load() {
    let saved = Pit8254::default_device();
    poke(&saved, 3, control(0, 3, 0, false));
    poke(&saved, 0, 0x10);
    poke(&saved, 0, 0x00);
    let plain = save_bytes(&saved);
    saved.regs.state.lock().counters[0].load_delay = 7;
    let bytes = save_bytes(&saved);
    assert!(
        bytes.len() > plain.len(),
        "a chip with a delayed load says so, one without writes what it always did"
    );

    let restored = Pit8254::default_device();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("pit", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();
    assert_eq!(
        restored.regs.state.lock().counters[0].load_delay,
        7,
        "the delay came back"
    );
    assert_eq!(save_bytes(&restored), bytes);
}

#[test]
fn a_snapshot_round_trips_every_counter() {
    let saved = Pit8254::default_device();
    program(&saved, 0, 2, 0);
    program(&saved, 1, 3, 18);
    poke(&saved, 3, control(2, 1, 0, true));
    poke(&saved, 2, 0x25);
    saved.advance_to(saved.tick() + 5_000);
    // Leave a half-read latch and a half-written count behind, because
    // those toggles are exactly what a naive snapshot loses.
    poke(&saved, 3, latch(0));
    let _ = peek(&saved, 0);
    poke(&saved, 3, control(1, 3, 2, false));
    poke(&saved, 1, 0x99);

    let bytes = save_bytes(&saved);
    let restored = Pit8254::default_device();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("pit", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();

    assert_eq!(
        save_bytes(&restored),
        bytes,
        "the two images are byte-identical"
    );
    assert_eq!(
        Device::current_tick(&restored),
        Device::current_tick(&saved)
    );
    // And the restored chip carries on where the saved one stopped.
    saved.advance_to(saved.tick() + 1_000);
    restored.advance_to(restored.tick() + 1_000);
    assert_eq!(save_bytes(&restored), save_bytes(&saved));
}

fn save_bytes(pit: &Pit8254) -> alloc::vec::Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("pit", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("pit", CLASS.name, CLASS.version).unwrap();
        pit.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn a_reset_stops_every_counter() {
    let pit = Pit8254::default_device();
    program(&pit, 0, 2, 12);
    pit.advance_to(100);
    pit.reset(ResetKind::Cold);
    assert_eq!(Device::next_event_tick(&pit), None);
    assert!(!pit.out(0), "and every output idles low again");
    // But the chip stays where its clock domain is. A reset line does not
    // move a crystal, and this counter is not architectural state — it is
    // where this part has been advanced to. This test used to assert 0,
    // which is the bug `pc.apic`'s `reset` describes: on a warm reset of a
    // running board the device and its domain end up disagreeing by the
    // whole uptime, and the next catch-up advances the chip by all of it.
    assert_eq!(Device::current_tick(&pit), 100);

    // And the proof that it matters: a counter programmed after the reset
    // reaches its first event 50 ticks from *now*, not 50 ticks from a
    // zero the domain left behind long ago.
    let loaded = program(&pit, 0, 2, 50);
    assert!(loaded >= 100, "the reload lands where the domain is");
    let at = Device::next_event_tick(&pit).expect("a running counter has one");
    assert!(
        at > 100,
        "the next event is {at}, which is in the past: the chip is counting from a zero its              clock domain left behind"
    );
}

#[test]
fn connecting_the_gate_pin_lowers_a_gate_that_was_only_pulled_up() {
    // An undriven GATE is pulled up, which is why counters 0 and 1 count
    // with nothing wired to them. The instant something *is* wired to
    // counter 2's, that stops being true — and nothing will ever tell the
    // chip so, because a driver idling low announces a level the wire
    // already holds and `Wire::set` delivers only changes.
    let pit = Pit8254::default_device();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let pin = pit.sink("gate2", &[id]).expect("counter 2 has a gate pin");
    let wire = Wire::builder()
        .source(id)
        .sink(pin.sink, pin.line)
        .build_shared();
    let source = WireSource::new(wire, id);
    assert!(!source.level().is_high(), "a fresh net idles low");

    // Mode 3 with a low gate holds OUT high and does not count.
    let loaded = program(&pit, 2, 3, 4);
    pit.advance_to(loaded + 100);
    assert!(
        pit.out(2),
        "counter 2 counted through a gate the board is holding low"
    );
    // And it starts on the rising edge, which is the same pin working.
    source.raise();
    assert_eq!(
        samples(&pit, 2, 9),
        [true, true, true, false, false, true, true, false, false],
        "a raised gate reloads and starts the square wave"
    );
}

#[test]
fn a_reset_does_not_lift_a_gate_the_board_is_holding_low() {
    // GATE is an input. The 8254 has no RESET pin, so a board reset reaches
    // this chip only through what drives its pins — and on an AT port 0x61
    // bit 0 resets to zero and re-drives *low*, an unchanged level the wire
    // does not deliver. A chip that helped itself to the power-on default
    // here would come out of reset believing its gate was high.
    let pit = Pit8254::default_device();
    let gate = gate2(&pit);
    gate.lower();
    pit.reset(ResetKind::Cold);
    let loaded = program(&pit, 2, 3, 4);
    pit.advance_to(loaded + 100);
    assert!(pit.out(2), "the gate came back high across the reset");

    // The converse, so this is not merely a test that the gate is always
    // low: a gate the board holds high survives a reset too.
    gate.raise();
    pit.reset(ResetKind::Cold);
    program(&pit, 2, 3, 4);
    assert_eq!(
        samples(&pit, 2, 9),
        [true, true, false, false, true, true, false, false, true],
        "and a high gate is not lost either"
    );
}

#[test]
fn properties_are_checked_rather_than_ignored() {
    assert!(Pit8254::new(&Props::new()).is_ok());
    assert!(Pit8254::new(&Props::new().with("frequency", 1u64)).is_err());
}

#[test]
fn bcd_counts_in_decimal() {
    let pit = Pit8254::default_device();
    poke(&pit, 3, control(0, 3, 0, true));
    poke(&pit, 0, 0x00);
    poke(&pit, 0, 0x01);
    let loaded = pit.tick() + 1;
    pit.advance_to(loaded);
    poke(&pit, 3, latch(0));
    assert_eq!(
        u16::from_le_bytes([peek(&pit, 0), peek(&pit, 0)]),
        0x0100,
        "a hundred, in packed BCD"
    );
    pit.advance_to(loaded + 1);
    poke(&pit, 3, latch(0));
    assert_eq!(
        u16::from_le_bytes([peek(&pit, 0), peek(&pit, 0)]),
        0x0099,
        "and it borrows in decimal, not in binary"
    );
    pit.advance_to(loaded + 100);
    assert!(pit.out(0), "terminal count after a hundred clocks");
}
