use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicBool, Ordering};
use crate::core::wire::{Wire, WireIdAllocator, WireSink};
use alloc::vec::Vec;

const C1IER: u64 = 0x100;
const C1ICR: u64 = 0x104;
const C1ISR: u64 = 0x108;
const C1MISR: u64 = 0x10c;
const C2IER: u64 = 0x110;
const C2ICR: u64 = 0x114;
const C2ISR: u64 = 0x118;
const C2MISR: u64 = 0x11c;
const CR: u64 = 0x140;
const KEYR: u64 = 0x144;

/// The requester the tests make CPU2.
const CPU2: RequesterId = RequesterId(2);

const fn r(n: u64) -> u64 {
    4 * n
}

const fn rlr(n: u64) -> u64 {
    0x80 + 4 * n
}

/// `Rn`'s value for a lock by `core` with `procid`.
const fn locked(core: u32, procid: u32) -> u32 {
    R_LOCK | (core << COREID_SHIFT) | procid
}

fn hsem() -> Hsem {
    Hsem::build(Some(CPU2))
}

fn attrs(cpu2: bool) -> MemAttrs {
    if cpu2 {
        MemAttrs::DEFAULT.with_requester(CPU2)
    } else {
        MemAttrs::DEFAULT
    }
}

fn read_as(d: &Hsem, cpu2: bool, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    d.regs
        .read(offset, &mut buf, attrs(cpu2))
        .expect("a word read is legal");
    u32::from_le_bytes(buf)
}

fn write_as(d: &Hsem, cpu2: bool, offset: u64, value: u32) {
    d.regs
        .write(offset, &value.to_le_bytes(), attrs(cpu2))
        .expect("a word write is legal");
}

fn read(d: &Hsem, offset: u64) -> u32 {
    read_as(d, false, offset)
}

fn write(d: &Hsem, offset: u64, value: u32) {
    write_as(d, false, offset, value);
}

fn peek(d: &Hsem, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    d.regs
        .read(offset, &mut buf, MemAttrs::DEBUG)
        .expect("a debug word read is legal");
    u32::from_le_bytes(buf)
}

#[derive(Debug, Default)]
struct Probe {
    high: AtomicBool,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.high.store(level.is_high(), Ordering::Relaxed);
    }
}

impl Probe {
    fn high(&self) -> bool {
        self.high.load(Ordering::Relaxed)
    }
}

fn watch(d: &Hsem) -> Vec<Arc<Probe>> {
    let ids = WireIdAllocator::new();
    PINS.iter()
        .map(|pin| {
            let id = ids.alloc();
            let probe = Arc::new(Probe::default());
            let wire = Wire::builder()
                .source(id)
                .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
                .build_shared();
            Device::connect(d, pin, WireSource::new(wire, id)).expect("an HSEM output");
            probe
        })
        .collect()
}

// -----------------------------------------------------------------------
// The register face
// -----------------------------------------------------------------------

#[test]
fn reset_values_and_identification() {
    let d = hsem();
    for n in 0..32 {
        assert_eq!(read(&d, r(n)), 0, "R{n} free");
    }
    for offset in [C1IER, C1ISR, C1MISR, C2IER, C2ISR, C2MISR, CR, KEYR] {
        assert_eq!(read(&d, offset), 0);
    }
    assert_eq!(read(&d, 0x3ec), 0x84, "MASTERID 4 and 8");
    assert_eq!(read(&d, 0x3f0), 0x220, "two interrupts, 32 semaphores");
    assert_eq!(read(&d, 0x3f4), 0x20);
    assert_eq!(read(&d, 0x3f8), 0x0010_0072);
    assert_eq!(read(&d, 0x3fc), 0xa3c5_dd01);
    let mut buf = [0u8; 4];
    assert!(d.regs.read(0x400, &mut buf, MemAttrs::DEFAULT).is_err());
}

// -----------------------------------------------------------------------
// Locking
// -----------------------------------------------------------------------

#[test]
fn the_two_step_lock_as_hal_hsem_take_uses_it() {
    // `HAL_HSEM_Take`: write PROCID | COREID_CURRENT | LOCK, read it back.
    let d = hsem();
    write(&d, r(5), locked(COREID_CPU1, 0x12));
    assert_eq!(read(&d, r(5)), locked(COREID_CPU1, 0x12), "taken");
    // Another process on the same core loses, and so does CPU2.
    write(&d, r(5), locked(COREID_CPU1, 0x34));
    assert_eq!(read(&d, r(5)), locked(COREID_CPU1, 0x12));
    write_as(&d, true, r(5), locked(COREID_CPU2, 0x12));
    assert_eq!(read_as(&d, true, r(5)), locked(COREID_CPU1, 0x12));
    // Reserved bits in the write are not stored.
    write(&d, r(6), locked(COREID_CPU1, 1) | 0x7000_f000);
    assert_eq!(read(&d, r(6)), locked(COREID_CPU1, 1));
}

#[test]
fn a_core_cannot_lock_or_unlock_with_another_cores_id() {
    let d = hsem();
    write(&d, r(1), locked(COREID_CPU2, 0));
    assert_eq!(read(&d, r(1)), 0, "CPU1 writing CPU2's id takes nothing");
    write_as(&d, true, r(1), locked(COREID_CPU2, 7));
    assert_eq!(read(&d, r(1)), locked(COREID_CPU2, 7), "CPU2 itself can");
    write(&d, r(1), (COREID_CPU2 << COREID_SHIFT) | 7);
    assert_eq!(
        read(&d, r(1)),
        locked(COREID_CPU2, 7),
        "nor free it for CPU2"
    );
    assert_eq!(read(&d, C2ISR), 0, "and raises nothing");
    write_as(&d, true, r(1), (COREID_CPU2 << COREID_SHIFT) | 7);
    assert_eq!(read(&d, r(1)), 0, "but CPU2 can");
}

#[test]
fn unlock_needs_the_holders_coreid_and_procid() {
    let d = hsem();
    write(&d, r(9), locked(COREID_CPU1, 3));
    write(&d, r(9), (COREID_CPU1 << COREID_SHIFT) | 4);
    assert_eq!(read(&d, r(9)), locked(COREID_CPU1, 3), "wrong PROCID");
    assert_eq!(read(&d, C1ISR), 0, "and no free event");
    // `HAL_HSEM_Release`: PROCID | COREID_CURRENT, no LOCK.
    write(&d, r(9), (COREID_CPU1 << COREID_SHIFT) | 3);
    assert_eq!(read(&d, r(9)), 0);
    assert_eq!(read(&d, C1ISR), 1 << 9, "the free event");
    // Releasing a free semaphore changes nothing and raises nothing.
    write(&d, C1ICR, 1 << 9);
    write(&d, C1IER, 1 << 9);
    write(&d, r(9), COREID_CPU1 << COREID_SHIFT);
    assert_eq!(read(&d, C1ISR), 0);
}

#[test]
fn the_one_step_lock_as_ll_hsem_1steplock_uses_it() {
    // `LL_HSEM_1StepLock`: success is RLR reading LOCK | own COREID.
    let d = hsem();
    assert_eq!(read(&d, rlr(3)), locked(COREID_CPU1, 0), "taken");
    assert_eq!(read(&d, r(3)), locked(COREID_CPU1, 0));
    // CPU2's attempt answers CPU1, which is the failure it compares for.
    assert_eq!(read_as(&d, true, rlr(3)), locked(COREID_CPU1, 0));
    // CPU2 takes a free one with its own id.
    assert_eq!(read_as(&d, true, rlr(4)), locked(COREID_CPU2, 0));
    // RLRn is read-only.
    write(&d, rlr(4), 0);
    assert_eq!(read(&d, r(4)), locked(COREID_CPU2, 0));
    // And a one-step lock is freed like any other, PROCID zero.
    write(&d, r(3), COREID_CPU1 << COREID_SHIFT);
    assert_eq!(read(&d, r(3)), 0);
}

#[test]
fn byte_and_halfword_accesses_are_bus_errors() {
    // RM0434 §8.4: "ignored and have no effect on the semaphores, they
    // generate a bus error". The region refuses them before `write`.
    let c = hsem().regs.constraints();
    for width in [Width::U8, Width::U16] {
        for offset in [r(0), rlr(0), C1IER, CR, KEYR] {
            assert!(c.check(offset, width, MemAttrs::DEFAULT).is_err());
        }
    }
    assert!(c.check(r(0), Width::U32, MemAttrs::DEFAULT).is_ok());
}

#[test]
fn a_debug_read_of_rlr_takes_nothing() {
    let d = hsem();
    for n in 0..32 {
        assert_eq!(peek(&d, rlr(n)), 0);
        assert_eq!(peek(&d, r(n)), 0);
    }
    assert_eq!(d.semaphore(0), 0, "a memory window locked nothing");
    // Over a held one it shows the holder, as RLR does.
    write(&d, r(2), locked(COREID_CPU1, 9));
    assert_eq!(peek(&d, rlr(2)), locked(COREID_CPU1, 9));
    // And a debug write is refused outright.
    let buf = locked(COREID_CPU1, 1).to_le_bytes();
    assert!(d.regs.write(r(0), &buf, MemAttrs::DEBUG).is_err());
    assert_eq!(d.semaphore(0), 0);
}

#[test]
fn without_cpu2_requester_every_access_is_cpu1() {
    let d = Hsem::build(None);
    assert_eq!(read_as(&d, true, rlr(0)), locked(COREID_CPU1, 0));
}

// -----------------------------------------------------------------------
// Clear by key
// -----------------------------------------------------------------------

#[test]
fn cr_clears_one_cores_semaphores_when_the_key_matches() {
    let d = hsem();
    write(&d, r(0), locked(COREID_CPU1, 1));
    write(&d, r(1), locked(COREID_CPU1, 2));
    write_as(&d, true, r(2), locked(COREID_CPU2, 3));
    write(&d, KEYR, 0xbeef_1234);
    assert_eq!(read(&d, KEYR), 0xbeef_0000, "KEY only");
    // The wrong key does nothing.
    write(&d, CR, 0xbeee_0000 | (COREID_CPU1 << COREID_SHIFT));
    assert_eq!(read(&d, r(0)), locked(COREID_CPU1, 1));
    assert_eq!(read(&d, C1ISR), 0);
    // CPU1 clears CPU2's — the after-a-reset case.
    write(&d, CR, 0xbeef_0000 | (COREID_CPU2 << COREID_SHIFT));
    assert_eq!(read(&d, r(2)), 0);
    assert_eq!(read(&d, r(0)), locked(COREID_CPU1, 1), "CPU1's kept");
    write(&d, CR, 0xbeef_0000 | (COREID_CPU1 << COREID_SHIFT));
    assert_eq!(read(&d, r(0)), 0);
    assert_eq!(read(&d, r(1)), 0);
    assert_eq!(read(&d, CR), 0, "CR reads as zero");
}

#[test]
fn a_zero_key_matches_the_reset_keyr() {
    let d = hsem();
    write(&d, r(7), locked(COREID_CPU1, 0));
    write(&d, CR, COREID_CPU1 << COREID_SHIFT);
    assert_eq!(read(&d, r(7)), 0);
}

// -----------------------------------------------------------------------
// The free interrupt
// -----------------------------------------------------------------------

#[test]
fn freeing_sets_both_statuses_and_the_enables_pick_the_line() {
    let d = hsem();
    let probes = watch(&d);
    write(&d, r(4), locked(COREID_CPU1, 0));
    write(&d, r(5), locked(COREID_CPU1, 0));
    // `HAL_HSEM_ActivateNotification` on CPU2 for 4, on CPU1 for 5.
    write_as(&d, true, C2IER, 1 << 4);
    write(&d, C1IER, 1 << 5);
    write(&d, r(4), COREID_CPU1 << COREID_SHIFT);
    assert_eq!(read(&d, C2ISR), 1 << 4);
    assert_eq!(read(&d, C2MISR), 1 << 4);
    // CPU1 did not ask about 4: its status is set — ISR is "before the
    // enable" — but its masked status and its line are not.
    assert_eq!(read(&d, C1ISR), 1 << 4);
    assert_eq!(read(&d, C1MISR), 0);
    assert!(probes[1].high() && !probes[0].high());
    write(&d, r(5), COREID_CPU1 << COREID_SHIFT);
    assert_eq!(read(&d, C1MISR), 1 << 5);
    assert!(probes[0].high(), "c1-irq");
    assert_eq!(d.irq_level(false), Level::High);

    // `HAL_HSEM_IRQHandler`: read MISR, drop the enables, clear the status.
    let misr = read(&d, C1MISR);
    write(&d, C1IER, read(&d, C1IER) & !misr);
    assert!(!probes[0].high(), "masked");
    assert_eq!(
        read(&d, C1ISR),
        0b11 << 4,
        "the status is kept, only masked"
    );
    write(&d, C1ICR, misr);
    assert_eq!(read(&d, C1ISR), 1 << 4, "ICR clears only the bits written");
    assert_eq!(read(&d, C1ICR), 0);
    assert_eq!(read(&d, C2ISR), 0b11 << 4, "and only this core's");
    write_as(&d, true, C2ICR, 1 << 4);
    assert!(!probes[1].high());
}

#[test]
fn a_status_set_while_disabled_raises_the_line_when_enabled() {
    // Why RM0434 §8.3.7's procedure clears `CxICR` before it enables.
    let d = hsem();
    let probes = watch(&d);
    write(&d, r(8), locked(COREID_CPU1, 0));
    write(&d, r(8), COREID_CPU1 << COREID_SHIFT);
    assert_eq!(read(&d, C1ISR), 1 << 8, "set with no enable");
    assert_eq!(read(&d, C1MISR), 0);
    assert!(!probes[0].high());
    write(&d, C1IER, 1 << 8);
    assert_eq!(read(&d, C1MISR), 1 << 8);
    assert!(probes[0].high(), "the stale status reaches the line");
    // The procedure's order: clear, then enable — no interrupt.
    write(&d, C1IER, 0);
    write(&d, r(8), locked(COREID_CPU1, 0));
    write(&d, r(8), COREID_CPU1 << COREID_SHIFT);
    write(&d, C1ICR, 1 << 8);
    write(&d, C1IER, 1 << 8);
    assert!(!probes[0].high());
}

#[test]
fn a_clear_by_key_raises_the_free_event_too() {
    let d = hsem();
    let probes = watch(&d);
    write(&d, C1IER, 0b11);
    write_as(&d, true, r(0), locked(COREID_CPU2, 0));
    write_as(&d, true, r(1), locked(COREID_CPU2, 0));
    write(&d, CR, COREID_CPU2 << COREID_SHIFT);
    assert_eq!(read(&d, C1ISR), 0b11);
    assert!(probes[0].high());
}

#[test]
fn the_outputs_are_two_and_the_gate_adds_two_inputs() {
    let d = hsem();
    let id = WireId::new(9);
    let dummy = || WireSource::new(Wire::builder().source(id).build_shared(), id);
    assert!(Device::connect(&d, "irq", dummy()).is_err());
    for pin in PINS {
        assert_eq!(schema().port_named(pin).map(|p| p.dir), Some(PortDir::Out));
        assert!(Device::sink(&d, pin, &[id]).is_none(), "an output");
    }
    for pin in [gate::ENABLE_PIN, gate::RESET_PIN] {
        assert!(schema().port_named(pin).is_some());
        assert!(Device::sink(&d, pin, &[id]).is_some());
    }
}

// -----------------------------------------------------------------------
// The clock gate and reset
// -----------------------------------------------------------------------

#[test]
fn a_gated_block_reads_zero_takes_nothing_and_drops_writes() {
    let d = hsem();
    write(&d, r(0), locked(COREID_CPU1, 1));
    let id = WireId::new(1);
    let pin = Device::sink(&d, gate::ENABLE_PIN, &[id]).expect("`enable`");
    assert_eq!(read(&d, r(0)), 0);
    assert_eq!(read(&d, rlr(1)), 0);
    write(&d, r(0), COREID_CPU1 << COREID_SHIFT);
    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(read(&d, r(0)), locked(COREID_CPU1, 1), "kept");
    assert_eq!(d.semaphore(1), 0, "the gated RLR read took nothing");
}

#[test]
fn the_reset_pin_and_device_reset_free_everything_silently() {
    let d = hsem();
    let probes = watch(&d);
    write(&d, C1IER, u32::MAX);
    write(&d, r(3), locked(COREID_CPU1, 0));
    let id = WireId::new(2);
    let pin = Device::sink(&d, gate::RESET_PIN, &[id]).expect("`reset`");
    pin.sink.set_level(id, 0, Level::High);
    pin.sink.set_level(id, 0, Level::Low);
    assert_eq!(*d.regs.state.lock(), State::default());
    assert!(!probes[0].high());

    read(&d, rlr(6));
    Device::reset(&d, ResetKind::Cold);
    assert_eq!(d.semaphore(6), 0);
}

// -----------------------------------------------------------------------
// Snapshots and properties
// -----------------------------------------------------------------------

fn snapshot(d: &Hsem) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("hsem", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("hsem", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(d, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(d: &Hsem, bytes: &[u8]) -> Result<()> {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("hsem", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(d, &mut chunk.reader())
}

#[test]
fn a_snapshot_round_trips_to_an_identical_state() {
    let saved = hsem();
    write(&saved, r(0), locked(COREID_CPU1, 0x55));
    read_as(&saved, true, rlr(31));
    write(&saved, C1IER, 1 << 2);
    write(&saved, r(2), locked(COREID_CPU1, 0));
    write(&saved, r(2), COREID_CPU1 << COREID_SHIFT);
    write_as(&saved, true, C2IER, 0xf0);
    write(&saved, KEYR, 0x1234_0000);
    let bytes = snapshot(&saved);

    let restored = hsem();
    let probes = watch(&restored);
    restore(&restored, &bytes).unwrap();
    let before = *saved.regs.state.lock();
    let after = *restored.regs.state.lock();
    assert_eq!(after, before);
    assert!(probes[0].high(), "the pending free survives and is driven");
    assert_eq!(restored.irq_level(true), saved.irq_level(true));
    assert_eq!(snapshot(&restored), bytes, "the state hash");
}

#[test]
fn a_snapshot_no_lock_could_produce_is_refused() {
    let d = hsem();
    let mut shape = MachineShape::new();
    shape.add_device("hsem", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("hsem", CLASS_NAME, STATE_VERSION).unwrap();
        // A free semaphore with an owner.
        chunk.write_u32(COREID_CPU1 << COREID_SHIFT).unwrap();
        for _ in 1..SEMAPHORES + 5 {
            chunk.write_u32(0).unwrap();
        }
    }
    let bytes = w.to_vec().unwrap();
    assert!(restore(&d, &bytes).is_err());
}

#[test]
fn the_class_takes_cpu2_requester_and_nothing_else() {
    let d = Hsem::new(&Props::new().with("cpu2-requester", 2u64)).unwrap();
    assert_eq!(d.regs.cpu2, Some(RequesterId(2)));
    assert_eq!(Hsem::new(&Props::new()).unwrap().regs.cpu2, None);
    assert!(Hsem::new(&Props::new().with("cpu2-requester", 1u64 << 40)).is_err());
    assert!(Hsem::new(&Props::new().with("semaphores", 32u64)).is_err());
    assert!(Hsem::new(&Props::new().with("clock", 64_000_000u64)).is_ok());
}

#[test]
fn an_h7_block_records_the_m7_as_3_and_the_m4_as_1_and_has_no_id_block() {
    let d = Hsem::with_variant(Variant::H7, Some(CPU2));
    // The M7's one-step lock: COREID 3, PROCID 0.
    assert_eq!(read(&d, rlr(0)), locked(H7_COREID_CPU1, 0));
    // The two-step lock only takes the writer's own COREID: the M7 writing
    // the WB's 4 is refused, writing 3 wins.
    write(&d, r(1), locked(COREID_CPU1, 0x22));
    assert_eq!(read(&d, r(1)), 0, "COREID 4 is not the M7's");
    write(&d, r(1), locked(H7_COREID_CPU1, 0x22));
    assert_eq!(read(&d, r(1)), locked(H7_COREID_CPU1, 0x22));
    // The M4 is COREID 1.
    assert_eq!(read_as(&d, true, rlr(2)), locked(H7_COREID_CPU2, 0));
    // Clear by key frees the M7's semaphores and leaves the M4's.
    write(&d, 0x140, H7_COREID_CPU1 << COREID_SHIFT);
    assert_eq!(read(&d, r(0)), 0);
    assert_eq!(read(&d, r(1)), 0);
    assert_eq!(read(&d, r(2)), locked(H7_COREID_CPU2, 0));
    // RM0399's map stops at KEYR.
    for id in [0x3ec, 0x3f0, 0x3f4, 0x3f8, 0x3fc] {
        assert_eq!(read(&d, id), 0, "{id:#x}");
    }
}
