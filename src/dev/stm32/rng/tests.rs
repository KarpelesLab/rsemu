use super::*;
use crate::core::device::Deferred;
use crate::core::hosts::HostObjects;
use crate::core::props::Value;
use crate::core::space::RequesterId;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::AtomicBool;
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
use alloc::vec::Vec;

const CR: u64 = 0x00;
const SR: u64 = 0x04;
const DR: u64 = 0x08;

/// A block at `seed`, realized at `path` the way the machine layer does.
fn rng_at(seed: u64, path: &str) -> Rng {
    let d = Rng::build(seed, 40, false, Fault::None);
    realize(&d, path);
    d
}

/// The default test block: one instance called `rng`.
fn rng_at_seed(seed: u64) -> Rng {
    rng_at(seed, "rng")
}

/// Run the realize phase, which is where the path reaches the seed.
fn realize(d: &Rng, path: &str) {
    let hosts = HostObjects::new();
    let mut deferred = Deferred::new();
    let mut ctx = RealizeCtx::new(path, RequesterId(1), &mut deferred, &hosts);
    Device::realize(d, &mut ctx).expect("an RNG realizes");
}

fn read(d: &Rng, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    d.regs
        .read(offset, &mut buf, MemAttrs::DEFAULT)
        .expect("a word read is legal");
    u32::from_le_bytes(buf)
}

fn peek(d: &Rng, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    d.regs
        .read(offset, &mut buf, MemAttrs::DEBUG)
        .expect("a debug word read is legal");
    u32::from_le_bytes(buf)
}

fn write(d: &Rng, offset: u64, value: u32) {
    d.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write is legal");
}

/// Switch the block on and run out the first word's latency.
fn enable(d: &Rng) {
    write(d, CR, CR_RNGEN);
    d.advance_to(d.tick() + d.latency());
}

/// `n` words out of a block, polling the way firmware does.
fn words(d: &Rng, n: usize) -> Vec<u32> {
    write(d, CR, CR_RNGEN);
    let mut out = Vec::new();
    while out.len() < n {
        if read(d, SR) & SR_DRDY == 0 {
            d.advance_to(d.tick() + 1);
            continue;
        }
        out.push(read(d, DR));
    }
    out
}

// -----------------------------------------------------------------------
// The register face
// -----------------------------------------------------------------------

#[test]
fn drdy_is_clear_until_rngen_and_dr_reads_zero_meanwhile() {
    let d = rng_at_seed(1);
    assert_eq!(read(&d, SR), 0);
    assert_eq!(read(&d, DR), 0);
    // And time passing on a disabled block produces nothing.
    d.advance_to(10_000);
    assert_eq!(read(&d, SR), 0);
    assert_eq!(read(&d, DR), 0);
}

#[test]
fn cr_reads_back_only_the_bits_the_part_implements() {
    let d = rng_at_seed(1);
    write(&d, CR, 0xffff_ffff);
    // An F4 has `RNGEN` and `IE` and nothing else in `CR`.
    assert_eq!(read(&d, CR), CR_RNGEN | CR_IE);

    let l4 = Rng::build(1, 40, true, Fault::None);
    realize(&l4, "rng");
    write(&l4, CR, 0xffff_ffff);
    assert_eq!(read(&l4, CR), CR_RNGEN | CR_IE | CR_CED);
}

#[test]
fn the_aperture_stops_at_dr_and_dr_is_read_only() {
    let d = rng_at_seed(1);
    let mut buf = [0u8; 4];
    assert!(d.regs.read(0x0c, &mut buf, MemAttrs::DEFAULT).is_err());
    // A write to `DR` is dropped rather than faulting: it is a read-only
    // register inside the block, not a hole.
    enable(&d);
    let before = read(&d, SR);
    write(&d, DR, 0xdead_beef);
    assert_eq!(read(&d, SR), before);
}

#[test]
fn drdy_clears_on_read_and_comes_back_after_the_latency() {
    let d = rng_at_seed(3);
    write(&d, CR, CR_RNGEN);
    // Nothing until the forty ticks are up.
    d.advance_to(d.latency() - 1);
    assert_eq!(read(&d, SR) & SR_DRDY, 0);
    d.advance_to(d.latency());
    assert_eq!(read(&d, SR) & SR_DRDY, SR_DRDY);

    let first = read(&d, DR);
    assert_eq!(read(&d, SR) & SR_DRDY, 0, "a read of DR clears DRDY");
    assert_eq!(read(&d, DR), 0, "and DR reads zero while DRDY is clear");

    d.advance_to(d.tick() + d.latency());
    assert_eq!(read(&d, SR) & SR_DRDY, SR_DRDY);
    let second = read(&d, DR);
    assert_ne!(first, second, "the stream moved on");
}

// -----------------------------------------------------------------------
// Determinism — the substance of the device
// -----------------------------------------------------------------------

#[test]
fn the_same_seed_gives_the_same_words_and_a_different_seed_does_not() {
    let a = words(&rng_at_seed(7), 16);
    assert_eq!(a, words(&rng_at_seed(7), 16));
    assert_ne!(a, words(&rng_at_seed(8), 16));
}

#[test]
fn two_instances_in_one_machine_do_not_share_a_stream() {
    // One board seed, two objects: the instance path is what separates
    // them, and without the derivation this assertion is an equality.
    let a = words(&rng_at(1, "rng"), 8);
    let b = words(&rng_at(1, "rng2"), 8);
    assert_ne!(a, b);
    assert_ne!(
        rng_at(1, "rng").stream_seed(),
        rng_at(1, "rng2").stream_seed()
    );
    // And the derivation is a function of the two, so it survives a
    // rebuild of the same board.
    assert_eq!(
        rng_at(1, "rng").stream_seed(),
        rng_at(1, "rng").stream_seed()
    );
}

#[test]
fn a_reset_deals_the_same_numbers_again() {
    let d = rng_at_seed(5);
    let first = words(&d, 4);
    Device::reset(&d, ResetKind::Cold);
    assert_eq!(read(&d, CR), 0, "and the registers are back to reset");
    assert_eq!(words(&d, 4), first);
}

// -----------------------------------------------------------------------
// `MemAttrs::debug`
// -----------------------------------------------------------------------

#[test]
fn a_debug_read_of_dr_neither_consumes_a_word_nor_clears_drdy() {
    let d = rng_at_seed(11);
    enable(&d);
    assert_eq!(read(&d, SR) & SR_DRDY, SR_DRDY);

    // Ten refreshes of a debugger's memory window.
    let seen = peek(&d, DR);
    for _ in 0..10 {
        assert_eq!(peek(&d, DR), seen, "a debug read is repeatable");
        assert_eq!(peek(&d, SR) & SR_DRDY, SR_DRDY, "and does not clear DRDY");
    }
    // The guest then gets exactly the word the debugger was looking at,
    // and the stream is where it would have been with no debugger at all.
    assert_eq!(read(&d, DR), seen);

    let undisturbed = rng_at_seed(11);
    enable(&undisturbed);
    assert_eq!(read(&undisturbed, DR), seen);
}

#[test]
fn every_register_but_dr_is_steady() {
    // `core::idle` may skip a poll of `SR.DRDY`; never one of `DR`, whose
    // read pops the word — even while it reads zero, since the catch-up
    // before the read can be what sets `DRDY`.
    let d = Rng::build(1, 40, false, Fault::None);
    let ops: &dyn MemOps = d.regs.as_ref();
    assert!(ops.steady_read(0x00, 4) && ops.steady_read(0x04, 4));
    assert!(!ops.steady_read(0x08, 4));
    assert!(!ops.steady_read(0x04, 2) && !ops.steady_read(0x0c, 4));
    let u5 = Rng::build_variant(1, 40, Variant::U5, Fault::None);
    let ops: &dyn MemOps = u5.regs.as_ref();
    assert!(ops.steady_read(0x0c, 4) && ops.steady_read(0x10, 4));
}

#[test]
fn a_debug_read_advances_no_time_and_a_debug_write_is_refused() {
    let d = rng_at_seed(2);
    enable(&d);
    let before = d.tick();
    assert_eq!(peek(&d, SR) & SR_DRDY, SR_DRDY);
    assert_eq!(d.tick(), before);

    let buf = [0u8; 4];
    assert!(d.regs.write(CR, &buf, MemAttrs::DEBUG).is_err());
    assert!(d.regs.write(SR, &buf, MemAttrs::DEBUG).is_err());
    assert_eq!(read(&d, CR), CR_RNGEN, "the refused writes changed nothing");
}

// -----------------------------------------------------------------------
// The interrupt
// -----------------------------------------------------------------------

/// Counts the edges on a pin.
#[derive(Debug, Default)]
struct Probe {
    high: AtomicBool,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.high.store(level.is_high(), Ordering::Relaxed);
    }
}

fn watch(d: &Rng) -> Arc<Probe> {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(d, IRQ_PIN, WireSource::new(wire, id)).expect("the irq pin");
    probe
}

#[test]
fn a_word_is_an_event_only_while_ie_is_set() {
    // #125: with `IE` clear nothing needs the word at its instant, so it
    // is no event — but `SR` still changes there, which a skip of a poll
    // on it has to know.
    let d = rng_at_seed(4);
    let probe = watch(&d);
    write(&d, CR, CR_RNGEN);
    let due = d.latency();
    assert_eq!(Device::next_event_tick(&d), None);
    assert_eq!(Device::next_read_change_tick(&d), Some(due));

    // Setting `IE` with the word pending makes it one, at the same tick.
    d.advance_to(due - 1);
    write(&d, CR, CR_RNGEN | CR_IE);
    assert_eq!(Device::next_event_tick(&d), Some(due));
    assert_eq!(Device::next_read_change_tick(&d), Some(due));
    assert!(!probe.high.load(Ordering::Relaxed));
    d.advance_to(due);
    assert!(probe.high.load(Ordering::Relaxed), "the word, on its tick");
    assert_eq!(Device::next_event_tick(&d), None, "nothing more is coming");

    // And clearing it takes the next word's event away again.
    read(&d, DR);
    assert_eq!(Device::next_event_tick(&d), Some(2 * due));
    write(&d, CR, CR_RNGEN);
    assert_eq!(Device::next_event_tick(&d), None);
    assert_eq!(Device::next_read_change_tick(&d), Some(2 * due));
    // A catch-up straight past it lands the word all the same.
    d.advance_to(5 * due);
    assert_eq!(read(&d, SR) & SR_DRDY, SR_DRDY);
    assert_eq!(Device::next_read_change_tick(&d), None);
}

#[test]
fn eager_events_publish_every_word() {
    // What the block did before #125, for a test to hold the two to
    // each other.
    let d = rng_at_seed(4);
    d.set_eager_events(true);
    write(&d, CR, CR_RNGEN);
    assert_eq!(Device::next_event_tick(&d), Some(d.latency()));
    d.set_eager_events(false);
    assert_eq!(Device::next_event_tick(&d), None);
}

#[test]
fn ie_raises_the_interrupt_wire_when_a_word_is_ready() {
    let d = rng_at_seed(4);
    let probe = watch(&d);
    assert!(!probe.high.load(Ordering::Relaxed));

    // `RNGEN` alone does not interrupt, and neither does a ready word
    // while `IE` is clear.
    write(&d, CR, CR_RNGEN);
    d.advance_to(d.latency());
    assert_eq!(read(&d, SR) & SR_DRDY, SR_DRDY);
    assert!(!probe.high.load(Ordering::Relaxed));

    write(&d, CR, CR_RNGEN | CR_IE);
    assert!(probe.high.load(Ordering::Relaxed), "DRDY and IE");

    // Taking the word drops it, and the next one raises it again.
    read(&d, DR);
    assert!(!probe.high.load(Ordering::Relaxed));
    d.advance_to(d.tick() + d.latency());
    assert!(probe.high.load(Ordering::Relaxed));
}

#[test]
fn the_irq_is_the_only_output_and_the_gate_adds_two_inputs() {
    let d = rng_at_seed(1);
    assert!(Device::connect(&d, "nreset", dummy_source()).is_err());
    assert_eq!(
        schema().port_named(IRQ_PIN).map(|p| p.dir),
        Some(PortDir::Out)
    );
    let id = WireId::new(1);
    for pin in [gate::ENABLE_PIN, gate::RESET_PIN] {
        assert!(schema().port_named(pin).is_some());
        assert!(Device::sink(&d, pin, &[id]).is_some());
    }
    assert!(Device::sink(&d, IRQ_PIN, &[id]).is_none(), "an output");
}

// -----------------------------------------------------------------------
// The clock gate
// -----------------------------------------------------------------------

#[test]
fn a_block_whose_clock_is_disabled_reads_as_zero_and_produces_nothing() {
    // GitHub issue #14, and what `gate` exists for: with
    // `RCC_AHB2ENR.RNGEN` clear the block is not readable — every register
    // answers zero — a write to it is not effective, and no word lands
    // however long the guest waits, because there is no `RNG_CLK` whose
    // periods to count.
    let d = rng_at_seed(5);
    write(&d, CR, CR_RNGEN | CR_IE);

    let id = WireId::new(1);
    let pin = Device::sink(&d, gate::ENABLE_PIN, &[id]).expect("an RNG has `enable`");
    // Drawing the wire is the assertion that the clock is RCC's to give,
    // and an `xxENR` bit resets low.
    assert_eq!(read(&d, CR), 0, "the whole block reads as zero");
    assert_eq!(read(&d, SR), 0);
    assert_eq!(peek(&d, CR), 0, "and so does a debug read");

    // Ten latencies of a domain that is running produce no word at all.
    d.advance_to(d.tick() + 10 * d.latency());
    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(read(&d, SR) & SR_DRDY, 0, "nothing was counted");
    assert_eq!(read(&d, CR), CR_RNGEN | CR_IE, "and `CR` kept what it had");

    // The wait resumes from where it stopped rather than being over: the
    // forty periods still have to elapse, and they start from here.
    d.advance_to(d.tick() + d.latency() - 1);
    assert_eq!(read(&d, SR) & SR_DRDY, 0, "one period short");
    d.advance_to(d.tick() + 1);
    assert_eq!(read(&d, SR) & SR_DRDY, SR_DRDY);
}

#[test]
fn a_word_already_drawn_survives_the_gating() {
    // Removing a clock is not a reset: the word that was sitting in `DR`
    // when the gate shut is the word the guest gets when it opens again,
    // and the gated reads of it consumed nothing.
    let d = rng_at_seed(7);
    enable(&d);
    assert_eq!(read(&d, SR) & SR_DRDY, SR_DRDY);
    let waiting = peek(&d, DR);

    let id = WireId::new(1);
    let pin = Device::sink(&d, gate::ENABLE_PIN, &[id]).expect("an RNG has `enable`");
    assert_eq!(read(&d, DR), 0, "not readable, and it takes nothing away");
    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(read(&d, SR) & SR_DRDY, SR_DRDY, "`DRDY` is where it was");
    assert_eq!(read(&d, DR), waiting);
}

#[test]
fn an_unwired_enable_leaves_the_block_clocked() {
    // Every board written before the gate existed draws no `enable` wire,
    // and none of them may go deaf because this landed.
    let d = rng_at_seed(11);
    enable(&d);
    assert_eq!(read(&d, SR) & SR_DRDY, SR_DRDY);
    assert_ne!(read(&d, DR), 0);
}

#[test]
fn the_reset_pin_puts_the_register_file_back() {
    // `RCC_AHB2RSTR.RNGRST`, as a level: the block is deaf while it stands
    // and comes back at its reset values — stream included — when it is
    // let go.
    let d = rng_at_seed(13);
    enable(&d);
    write(&d, CR, CR_RNGEN | CR_IE);
    assert_eq!(read(&d, SR) & SR_DRDY, SR_DRDY);

    let id = WireId::new(2);
    let pin = Device::sink(&d, gate::RESET_PIN, &[id]).expect("an RNG has `reset`");
    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(read(&d, CR), 0, "held in reset, the block is deaf");
    write(&d, CR, CR_RNGEN);
    pin.sink.set_level(id, 0, Level::Low);
    assert_eq!(read(&d, CR), 0, "and what it kept is the reset value");
    assert_eq!(read(&d, SR), 0, "`DRDY` with it");
    assert_eq!(d.irq_level(), Level::Low);
    // The stream went back to its seed, so the block deals what it would
    // have dealt from cold — which is what makes the reset path
    // reproducible rather than merely deterministic-ish.
    assert_eq!(words(&d, 2), words(&rng_at_seed(13), 2));
}

fn dummy_source() -> WireSource {
    let id = WireId::new(9);
    WireSource::new(Wire::builder().source(id).build_shared(), id)
}

// -----------------------------------------------------------------------
// Errors
// -----------------------------------------------------------------------

#[test]
fn a_seeded_fault_sets_seis_and_recovers_only_after_rngen_is_toggled() {
    let d = Rng::build(1, 40, false, Fault::Seed);
    realize(&d, "rng");
    let probe = watch(&d);

    write(&d, CR, CR_RNGEN | CR_IE);
    let sr = read(&d, SR);
    assert_eq!(sr & SR_SECS, SR_SECS);
    assert_eq!(sr & SR_SEIS, SR_SEIS);
    assert!(
        probe.high.load(Ordering::Relaxed),
        "SEIS interrupts under IE"
    );

    // No data comes while the seed error stands, however long is waited.
    d.advance_to(10_000);
    assert_eq!(read(&d, SR) & SR_DRDY, 0);

    // Clearing `SEIS` alone is the half of the sequence that does not work.
    write(&d, SR, !SR_SEIS);
    assert_eq!(read(&d, SR) & SR_SEIS, 0);
    assert_eq!(read(&d, SR) & SR_SECS, SR_SECS, "SECS is hardware's");
    d.advance_to(d.tick() + 10_000);
    assert_eq!(read(&d, SR) & SR_DRDY, 0, "still halted");

    // "clear and set the RNGEN bit to reinitialize and restart the RNG."
    write(&d, CR, CR_IE);
    assert_eq!(read(&d, SR) & SR_SECS, 0);
    write(&d, CR, CR_RNGEN | CR_IE);
    d.advance_to(d.tick() + d.latency());
    assert_eq!(read(&d, SR) & SR_DRDY, SR_DRDY, "and it restarts");
    assert!(probe.high.load(Ordering::Relaxed));
}

#[test]
fn a_clock_fault_latches_ceis_and_still_produces_data() {
    let d = Rng::build(1, 40, false, Fault::Clock);
    realize(&d, "rng");
    write(&d, CR, CR_RNGEN);
    let sr = read(&d, SR);
    assert_eq!(sr & SR_CECS, SR_CECS);
    assert_eq!(sr & SR_CEIS, SR_CEIS);

    // A slow clock does not stop the block; it means the numbers are not
    // to be trusted.
    d.advance_to(d.latency());
    assert_eq!(read(&d, SR) & SR_DRDY, SR_DRDY);
    assert_ne!(read(&d, DR), 0);

    write(&d, SR, !SR_CEIS);
    assert_eq!(read(&d, SR) & SR_CEIS, 0);
}

#[test]
fn ced_switches_the_clock_error_off_entirely() {
    let d = Rng::build(1, 40, true, Fault::Clock);
    realize(&d, "rng");
    // "1: Clock error detection is disabled" — set before the block is
    // enabled, which is what the manual requires.
    write(&d, CR, CR_CED);
    write(&d, CR, CR_CED | CR_RNGEN);
    assert_eq!(read(&d, SR) & (SR_CECS | SR_CEIS), 0);
    d.advance_to(d.latency());
    assert_eq!(read(&d, SR) & SR_DRDY, SR_DRDY);
}

// -----------------------------------------------------------------------
// Idle skipping
// -----------------------------------------------------------------------

/// The device's saved state, as bytes.
fn saved(d: &Rng) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("rng", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("rng", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(d, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn a_status_poll_is_steady_and_a_read_of_dr_is_not() {
    let f4 = rng_at_seed(5);
    let u5 = Rng::build_variant(5, 40, Variant::U5, Fault::None);
    realize(&u5, "rng");
    for (d, registers) in [(&f4, &[CR, SR][..]), (&u5, &[CR, SR, 0x0c, 0x10][..])] {
        // Waiting for a word, holding one, and with one taken: what a
        // `DRDY` poll meets.
        write(d, CR, CR_RNGEN);
        for phase in 0..3 {
            if phase == 1 {
                d.advance_to(d.tick() + d.latency());
            } else if phase == 2 {
                let _ = read(d, DR);
            }
            for &r in registers {
                assert!(d.regs.steady_read(r, 4), "{r:#x} in phase {phase}");
                // Steady means a real read moves nothing a snapshot holds.
                let before = saved(d);
                let _ = read(d, r);
                assert_eq!(saved(d), before, "a read of {r:#x} moved the state");
            }
            // `DR` takes the word, so is never steady, word or not.
            assert!(!d.regs.steady_read(DR, 4));
            // Narrow, misaligned or outside the block: not an access the
            // block answers as a plain read.
            assert!(!d.regs.steady_read(SR, 2));
            assert!(!d.regs.steady_read(SR + 1, 4));
            assert!(!d.regs.steady_read(d.regs.register_bytes(), 4));
        }
    }
}

// -----------------------------------------------------------------------
// Snapshots
// -----------------------------------------------------------------------

#[test]
fn the_stream_position_is_part_of_the_state_hash() {
    let saved = rng_at_seed(13);
    let first = words(&saved, 3);
    let at = saved.tick();

    let mut shape = MachineShape::new();
    shape.add_device("rng", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("rng", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    // The saved block runs on; what it produces next is what a restore has
    // to reproduce.
    let next = words(&saved, 3);
    assert_ne!(first, next);

    let restored = rng_at_seed(13);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("rng", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    assert_eq!(
        restored.tick(),
        at,
        "the cursor in the clock domain comes back"
    );
    assert_eq!(words(&restored, 3), next, "and it deals the same three");
}

#[test]
fn a_snapshot_round_trips_to_an_identical_state() {
    let saved = rng_at_seed(17);
    write(&saved, CR, CR_RNGEN | CR_IE);
    saved.advance_to(saved.latency());
    read(&saved, SR);

    let mut shape = MachineShape::new();
    shape.add_device("rng", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("rng", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = rng_at_seed(17);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("rng", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    // Copied out one at a time: two `LockRank::DEVICE` locks at once is a
    // lock-order violation, and `core::sync` says so rather than hanging.
    let before = *saved.regs.state.lock();
    let after = *restored.regs.state.lock();
    assert_eq!(after, before);
    assert_eq!(restored.tick(), saved.tick());
    assert_eq!(
        Device::next_event_tick(&restored),
        Device::next_event_tick(&saved)
    );
    assert_eq!(restored.irq_level(), saved.irq_level());
    // And re-saving gives the same bytes, which is the state hash.
    let mut shape = MachineShape::new();
    shape.add_device("rng", CLASS_NAME).unwrap();
    let mut again = StateWriter::new(shape);
    {
        let mut chunk = again.chunk("rng", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&restored, &mut chunk).unwrap();
    }
    assert_eq!(again.to_vec().unwrap(), bytes);
}

#[test]
fn a_corrupt_snapshot_is_refused() {
    let d = rng_at_seed(1);
    let mut shape = MachineShape::new();
    shape.add_device("rng", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("rng", CLASS_NAME, STATE_VERSION).unwrap();
        // cr, sr, dr, then a deadline in the past of the tick after it.
        chunk.write_u32(CR_RNGEN).unwrap();
        chunk.write_u32(0).unwrap();
        chunk.write_u32(0).unwrap();
        chunk.write_u64(10).unwrap();
        chunk.write_u64(100).unwrap();
        chunk.write_bool(false).unwrap();
        chunk.write_u64(0).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("rng", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    assert!(Device::load(&d, &mut chunk.reader()).is_err());
}

// -----------------------------------------------------------------------
// The u5 variant
// -----------------------------------------------------------------------

const NSCR: u64 = 0x0c;
const HTCR: u64 = 0x10;

fn u5(fault: Fault) -> Rng {
    let d = Rng::build_variant(5, 40, Variant::U5, fault);
    realize(&d, "rng");
    d
}

/// What `HAL_RNG_Init` does on a U5, up to its `DRDY` poll.
fn hal_init(d: &Rng) {
    write(d, CR, 0);
    write(d, CR, 0x00f0_0d00 | CR_CONDRST);
    write(d, HTCR, 0xa2b0);
    write(d, NSCR, 0x1_7cbb);
    let cr = read(d, CR);
    write(d, CR, cr & !CR_CONDRST);
    assert_eq!(read(d, CR) & CR_CONDRST, 0, "the CONDRST spin ends");
    write(d, CR, read(d, CR) | CR_RNGEN);
}

#[test]
fn the_u5_hal_init_sequence_reaches_drdy() {
    let d = u5(Fault::None);
    assert_eq!(d.region.len(), REGISTER_BYTES_U5);
    assert_eq!(read(&d, NSCR), NSCR_RESET);
    hal_init(&d);
    assert_eq!(read(&d, CR), 0x00f0_0d00 | CR_RNGEN, "NIST config kept");
    assert_eq!(read(&d, HTCR), 0xa2b0);
    assert_eq!(read(&d, NSCR), 0x1_7cbb);
    assert_eq!(read(&d, SR) & SR_SEIS, 0);
    d.advance_to(d.tick() + d.latency());
    assert_eq!(read(&d, SR) & SR_DRDY, SR_DRDY);
    assert_ne!(read(&d, DR), 0);
    let mut buf = [0u8; 4];
    assert!(d.regs.read(0x14, &mut buf, MemAttrs::DEFAULT).is_err());
}

#[test]
fn the_u5_configuration_moves_only_under_condrst_and_locks() {
    let d = u5(Fault::None);
    // Outside a conditioning reset the configuration does not take.
    write(&d, CR, CR_RNGEN | 0x00f0_0d00 | CR_CED);
    assert_eq!(read(&d, CR), CR_RNGEN);
    // While held there, nothing is generated.
    write(&d, CR, CR_RNGEN | CR_CONDRST | 0x00f0_0d00);
    d.advance_to(d.tick() + 1000);
    assert_eq!(read(&d, SR) & SR_DRDY, 0);
    write(&d, CR, CR_RNGEN | 0x00f0_0d00 | CR_CONFIGLOCK);
    d.advance_to(d.tick() + d.latency());
    assert_eq!(read(&d, SR) & SR_DRDY, SR_DRDY, "released, it generates");
    // Locked: neither CONDRST nor anything else reaches the configuration,
    // and CONFIGLOCK cannot be cleared.
    write(&d, CR, CR_CONDRST | CR_CED);
    write(&d, CR, 0);
    assert_eq!(read(&d, CR), 0x00f0_0d00 | CR_CONFIGLOCK);
    write(&d, HTCR, 0x1234);
    write(&d, NSCR, 0);
    assert_eq!((read(&d, HTCR), read(&d, NSCR)), (0, NSCR_RESET));
    Device::reset(&d, ResetKind::Cold);
    assert_eq!(read(&d, CR), 0, "only a reset unlocks");
}

#[test]
fn the_u5_recovers_a_seed_error_through_condrst() {
    let d = u5(Fault::Seed);
    hal_init(&d);
    assert_eq!(read(&d, SR) & (SR_SECS | SR_SEIS), SR_SECS | SR_SEIS);
    d.advance_to(d.tick() + 1000);
    assert_eq!(read(&d, SR) & SR_DRDY, 0, "halted");
    // Clear SEIS, then pulse CONDRST.
    write(&d, SR, 0);
    let cr = read(&d, CR);
    write(&d, CR, cr | CR_CONDRST);
    assert_eq!(read(&d, SR) & SR_SECS, 0);
    write(&d, CR, cr);
    d.advance_to(d.tick() + d.latency());
    assert_eq!(read(&d, SR) & SR_DRDY, SR_DRDY);
}

#[test]
fn a_u5_snapshot_round_trips_to_an_identical_state() {
    let saved = u5(Fault::None);
    hal_init(&saved);
    write(&saved, CR, read(&saved, CR) | CR_CONFIGLOCK);
    saved.advance_to(saved.latency() * 2);

    let mut shape = MachineShape::new();
    shape.add_device("rng", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("rng", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = u5(Fault::None);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("rng", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    let before = *saved.regs.state.lock();
    let after = *restored.regs.state.lock();
    assert_eq!(after, before);
    assert_eq!(read(&restored, HTCR), 0xa2b0);
    assert_eq!(read(&restored, DR), read(&saved, DR));

    assert_eq!(
        Rng::new(&Props::new().with("variant", "u5"))
            .unwrap()
            .variant(),
        Variant::U5
    );
    assert!(Rng::new(&Props::new().with("variant", "h7")).is_err());
}

// -----------------------------------------------------------------------
// Properties
// -----------------------------------------------------------------------

#[test]
fn the_class_takes_its_four_properties_and_nothing_else() {
    let props = Props::new()
        .with("seed", 3u64)
        .with("latency", 8u64)
        .with("ced", true)
        .with("fault", "clock");
    let d = Rng::new(&props).expect("every property is legal");
    assert_eq!(d.board_seed(), 3);
    assert_eq!(d.latency(), 8);
    assert_eq!(d.fault(), Fault::Clock);

    assert!(Rng::new(&Props::new().with("fault", "sometimes")).is_err());
    assert!(Rng::new(&Props::new().with("bits", 32u64)).is_err());
    // `clock` belongs to the machine and is accepted without complaint.
    assert!(Rng::new(&Props::new().with("clock", Value::Uint(48_000_000))).is_ok());
}

// -----------------------------------------------------------------------
// The entropy meter
// -----------------------------------------------------------------------

#[test]
fn a_dr_pop_counts_four_delivered_bytes_and_a_debug_peek_counts_nothing() {
    let d = rng_at_seed(1);
    let meter = Arc::clone(d.entropy_meter());
    enable(&d);
    // A debugger's window: as many refreshes as it likes, no draw.
    for _ in 0..5 {
        peek(&d, DR);
    }
    assert_eq!(meter.read(), crate::core::EntropyReading::default());
    // `SR` and `CR` are not the generator.
    read(&d, SR);
    read(&d, CR);
    assert_eq!(meter.draws(), 0);

    read(&d, DR);
    assert_eq!(
        (meter.draws(), meter.delivered(), meter.internal()),
        (1, 4, 0)
    );
    // `DRDY` is clear now: `DR` reads zero and popped nothing.
    assert_eq!(read(&d, DR), 0);
    assert_eq!(meter.draws(), 1);

    // Reset does not clear it: it describes the run, not the machine.
    Device::reset(&d, ResetKind::Cold);
    assert_eq!(meter.delivered(), 4);
    let export = Device::export(&d, ExportId::ENTROPY_METER).expect("published");
    let published = EntropyMeter::from_export(&export).expect("an entropy meter");
    assert!(Arc::ptr_eq(&published, &meter));
    assert!(Device::export(&d, ExportId::TIMEBASE).is_none());
}

/// A board with two `st.rng` blocks on a 48 MHz `RNG_CLK`.
fn two_rng_board() -> crate::machine::Machine {
    let mut options = crate::machine::BuildOptions::new();
    options.classes.insert(schema());
    for s in crate::machine::builtin::schemas() {
        options.classes.insert(s);
    }
    bind(&mut options.bindings).expect("nothing else claims st.rng");
    crate::machine::builtin::bind(&mut options.bindings).expect("builtins");
    let mut registry = crate::core::Registry::new();
    register(&mut registry).expect("nothing else claims st.rng");
    crate::machine::builtin::register(&mut registry).expect("builtins");
    let text = concat!(
        "machine \"m\" {\n",
        "  osc rngclk = 48000000 Hz\n",
        "  space mem { width = 32 }\n",
        "  object rng1 \"st.rng\" { clock = rngclk, seed = 5 }\n",
        "  object rng2 \"st.rng\" { clock = rngclk, seed = 5 }\n",
        "  map mem 0x50060800 size 0xc = rng1\n",
        "  map mem 0x50060c00 size 0xc = rng2\n",
        "}\n"
    );
    crate::machine::build("t.machine", text, &registry, &options).expect("the board builds")
}

const RNG1: u64 = 0x5006_0800;
const RNG2: u64 = 0x5006_0c00;

/// Switch both blocks on, then pop `pops.0` words from the first and
/// `pops.1` from the second through the bus, letting each word mature.
fn drive(machine: &mut crate::machine::Machine, pops: (u32, u32)) {
    use crate::core::clock::GlobalTime;
    let space = Arc::clone(machine.space("mem").expect("mem"));
    for base in [RNG1, RNG2] {
        space
            .write(
                base + CR,
                Width::U32,
                u64::from(CR_RNGEN),
                MemAttrs::DEFAULT,
            )
            .expect("CR takes a write");
    }
    for (base, n) in [(RNG1, pops.0), (RNG2, pops.1)] {
        for _ in 0..n {
            machine
                .run_for(GlobalTime::from_nanos(2_000))
                .expect("the machine runs");
            let word = space
                .read(base + DR, Width::U32, MemAttrs::DEFAULT)
                .expect("DR reads");
            assert_ne!(word, 0, "a word had matured");
        }
    }
}

#[test]
fn two_instances_on_one_machine_count_independently() {
    let mut machine = two_rng_board();
    drive(&mut machine, (3, 1));
    // A debugger reading the second block's `DR` through the bus.
    let space = Arc::clone(machine.space("mem").expect("mem"));
    machine
        .run_for(crate::core::clock::GlobalTime::from_nanos(2_000))
        .expect("the machine runs");
    for _ in 0..4 {
        space
            .read(RNG2 + DR, Width::U32, MemAttrs::DEBUG)
            .expect("a debug read of DR");
    }

    let one = machine.entropy_meter("rng1").expect("rng1 has a meter");
    let two = machine.entropy_meter("rng2").expect("rng2 has a meter");
    assert_eq!((one.draws(), one.delivered()), (3, 12));
    assert_eq!((two.draws(), two.delivered()), (1, 4));
    assert_eq!(one.internal() + two.internal(), 0);
    let all: Vec<&str> = machine.entropy_meters().iter().map(|(p, _)| *p).collect();
    assert_eq!(all, ["rng1", "rng2"]);
    assert!(machine.entropy_meter("nothing").is_none());
}

#[test]
fn reading_the_meters_does_not_change_the_state_hash() {
    let mut watched = two_rng_board();
    let mut unwatched = two_rng_board();
    let meter = watched.entropy_meter("rng1").expect("a meter");
    for _ in 0..3 {
        drive(&mut watched, (1, 2));
        drive(&mut unwatched, (1, 2));
        let _ = meter.read();
        let _ = watched.entropy_meters();
    }
    assert_eq!(meter.delivered(), 12);
    assert_eq!(
        watched.state_hash().expect("a hash"),
        unwatched.state_hash().expect("a hash")
    );
    assert_eq!(
        watched.save().expect("a snapshot"),
        unwatched.save().expect("a snapshot")
    );
}

#[test]
fn snapshot_and_restore_leave_the_meters_alone() {
    let mut machine = two_rng_board();
    drive(&mut machine, (2, 0));
    let snapshot = machine.save().expect("a snapshot");
    let meter = machine.entropy_meter("rng1").expect("a meter");
    assert_eq!(meter.delivered(), 8);
    drive(&mut machine, (3, 0));
    assert_eq!(meter.delivered(), 20);
    machine.load(&snapshot).expect("the snapshot restores");
    // The guest is back where it was; the run still drew five words.
    assert_eq!(meter.draws(), 5);
    assert_eq!(meter.delivered(), 20);
    drive(&mut machine, (1, 0));
    assert_eq!(meter.draws(), 6);
}
