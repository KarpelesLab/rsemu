use super::*;
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireIdAllocator};

fn plic() -> Plic {
    Plic::build(31, 1, true)
}

fn read(p: &Plic, offset: u64) -> u32 {
    let mut bytes = [0u8; 4];
    p.regs
        .read(offset, &mut bytes, MemAttrs::DEFAULT)
        .expect("a word read is legal");
    u32::from_le_bytes(bytes)
}

fn write(p: &Plic, offset: u64, value: u32) {
    p.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write is legal");
}

fn priority(source: u64) -> u64 {
    PRIORITY_BASE + 4 * source
}

fn enable(context: u64) -> u64 {
    ENABLE_BASE + ENABLE_STRIDE * context
}

fn threshold(context: u64) -> u64 {
    CONTEXT_BASE + CONTEXT_STRIDE * context
}

fn claim(context: u64) -> u64 {
    threshold(context) + 4
}

/// A sink that records the last level it was told.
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

impl Probe {
    fn high(&self) -> bool {
        self.level.load(Ordering::Relaxed) != 0
    }
}

/// A PLIC with `meip0` on a probe, and source 10 set up for context 0.
fn armed() -> (Plic, Arc<Probe>) {
    let plic = plic();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    plic.connect("meip0", WireSource::new(wire, id))
        .expect("the PLIC drives meip0");
    write(&plic, priority(10), 1);
    write(&plic, enable(0), 1 << 10);
    (plic, probe)
}

#[test]
fn a_source_only_interrupts_when_enabled_and_above_the_threshold() {
    let (plic, probe) = armed();
    plic.set_source(10, true);
    assert!(probe.high());

    // Threshold 1 masks priority 1: the comparison is strictly greater.
    write(&plic, threshold(0), 1);
    assert!(!probe.high());
    write(&plic, threshold(0), 0);
    assert!(probe.high());

    // Disabling it in this context masks it too.
    write(&plic, enable(0), 0);
    assert!(!probe.high());
}

#[test]
fn priority_zero_never_interrupts() {
    let (plic, probe) = armed();
    write(&plic, priority(10), 0);
    plic.set_source(10, true);
    assert!(!probe.high(), "priority 0 means never (spec §2)");
    assert!(plic.is_pending(10), "but the gateway still has the request");
}

#[test]
fn a_claim_takes_the_highest_priority_and_leaves_the_rest() {
    let (plic, _probe) = armed();
    write(&plic, priority(5), 3);
    write(&plic, enable(0), (1 << 5) | (1 << 10));
    plic.set_source(5, true);
    plic.set_source(10, true);

    assert_eq!(read(&plic, claim(0)), 5, "priority 3 beats priority 1");
    assert_eq!(read(&plic, claim(0)), 10);
    assert_eq!(read(&plic, claim(0)), 0, "and then there are none");
}

/// PLIC specification, "Interrupt Claim Process": "The PLIC can perform a
/// claim at any time and the claim operation is not affected by the
/// setting of the priority threshold register."
#[test]
fn a_claim_is_not_affected_by_the_threshold() {
    // The polling arrangement the same section describes: "a hart could
    // set the threshold value to maximum to disable interrupt
    // notifications and instead poll for active interrupts using periodic
    // claim requests".
    let (plic, probe) = armed();
    write(&plic, threshold(0), PRIORITY_MASK);
    plic.set_source(10, true);
    assert!(!probe.high(), "the threshold masks the notification");
    assert_eq!(read(&plic, claim(0)), 10, "and not the claim");
    assert!(
        !plic.is_pending(10),
        "which clears the pending bit as usual"
    );
    assert_eq!(read(&plic, claim(0)), 0);
    write(&plic, claim(0), 10);
    assert!(
        plic.is_pending(10),
        "still asserted, so the gateway re-raises"
    );

    // Priority zero is "never interrupt" for a claim as well: it is the
    // source that is switched off, not the notification.
    write(&plic, priority(10), 0);
    assert_eq!(read(&plic, claim(0)), 0);
}

#[test]
fn ties_break_toward_the_lowest_source_number() {
    let (plic, _probe) = armed();
    write(&plic, priority(3), 1);
    write(&plic, priority(7), 1);
    write(&plic, enable(0), (1 << 3) | (1 << 7));
    plic.set_source(7, true);
    plic.set_source(3, true);
    assert_eq!(read(&plic, claim(0)), 3);
}

#[test]
fn a_still_asserted_source_re_raises_at_completion_and_not_before() {
    // The gateway rule, and the one worth a test: a level-sensitive device
    // that has not been serviced must not re-enter its own handler.
    let (plic, probe) = armed();
    plic.set_source(10, true);
    assert_eq!(read(&plic, claim(0)), 10);
    assert!(!probe.high(), "claimed, so nothing is offered");
    assert!(!plic.is_pending(10));

    write(&plic, claim(0), 10);
    assert!(plic.is_pending(10), "the line is still asserted");
    assert!(probe.high());

    // And once the device drops its line, completing ends it.
    assert_eq!(read(&plic, claim(0)), 10);
    plic.set_source(10, false);
    write(&plic, claim(0), 10);
    assert!(!plic.is_pending(10));
    assert!(!probe.high());
}

#[test]
fn a_completion_for_a_source_this_context_cannot_see_is_ignored() {
    let (plic, _probe) = armed();
    plic.set_source(10, true);
    assert_eq!(read(&plic, claim(0)), 10);
    // Context 1 has nothing enabled, so its completion must not cancel
    // context 0's handler.
    write(&plic, claim(1), 10);
    plic.set_source(10, false);
    write(&plic, claim(1), 10);
    assert!(!plic.is_pending(10));
    write(&plic, claim(0), 10);
    assert!(!plic.is_pending(10), "and now it really is done");
}

#[test]
fn the_pending_array_is_read_only() {
    let (plic, _probe) = armed();
    write(&plic, PENDING_BASE, 0xffff_ffff);
    assert_eq!(read(&plic, PENDING_BASE), 0);
    plic.set_source(10, true);
    assert_eq!(read(&plic, PENDING_BASE), 1 << 10);
}

#[test]
fn source_zero_does_not_exist() {
    let (plic, _probe) = armed();
    write(&plic, priority(0), 7);
    assert_eq!(read(&plic, priority(0)), 0);
    // Nor can it be enabled, whatever bit 0 of the enable word says.
    write(&plic, enable(0), 0xffff_ffff);
    plic.set_source(0, true);
    assert!(!plic.is_pending(0));
}

#[test]
fn the_priority_register_reports_how_many_levels_there_are() {
    let (plic, _probe) = armed();
    write(&plic, priority(1), 0xffff_ffff);
    assert_eq!(read(&plic, priority(1)), PRIORITY_MASK);
}

#[test]
fn a_debug_access_neither_claims_nor_configures() {
    let (plic, _probe) = armed();
    plic.set_source(10, true);
    let mut bytes = [0u8; 4];
    assert!(
        plic.regs
            .read(claim(0), &mut bytes, MemAttrs::DEBUG)
            .is_err(),
        "reading the claim register is the claim"
    );
    assert!(plic.is_pending(10), "so nothing was taken");
    assert!(
        plic.regs
            .write(priority(1), &1u32.to_le_bytes(), MemAttrs::DEBUG)
            .is_err()
    );
    // Ordinary registers are still readable by a debugger.
    plic.regs
        .read(priority(10), &mut bytes, MemAttrs::DEBUG)
        .expect("a debugger may look at a priority");
    assert_eq!(u32::from_le_bytes(bytes), 1);
}

#[test]
fn an_access_that_is_not_an_aligned_word_is_refused() {
    let plic = plic();
    assert!(plic.regs.read(1, &mut [0u8; 4], MemAttrs::DEFAULT).is_err());
    assert!(plic.regs.read(0, &mut [0u8; 8], MemAttrs::DEFAULT).is_err());
    assert!(plic.regs.write(0, &[0u8; 1], MemAttrs::DEFAULT).is_err());
}

#[test]
fn a_snapshot_round_trips_the_whole_block() {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    let (saved, _probe) = armed();
    saved.set_source(10, true);
    write(&saved, threshold(1), 2);
    write(&saved, enable(1), 1 << 3);

    let mut shape = MachineShape::new();
    shape.add_device("plic", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("plic", CLASS.name, CLASS.version).unwrap();
        saved.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = plic();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("plic", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();

    assert!(restored.is_pending(10));
    assert_eq!(read(&restored, priority(10)), 1);
    assert_eq!(read(&restored, threshold(1)), 2);
    assert_eq!(read(&restored, enable(1)), 1 << 3);
    assert_eq!(read(&restored, claim(0)), 10, "and it can still be claimed");
}

#[test]
fn contexts_are_two_per_hart_with_supervisor_and_one_without() {
    let both = Plic::build(31, 2, true);
    assert_eq!(both.contexts(), 4);
    assert_eq!(both.context_of(1, true), Some(3));
    let machine_only = Plic::build(31, 2, false);
    assert_eq!(machine_only.contexts(), 2);
    assert_eq!(machine_only.context_of(1, true), None);
    assert_eq!(machine_only.context_of(1, false), Some(1));
}

#[test]
fn a_source_pin_wire_ors_its_drivers() {
    // Two devices sharing one PLIC source is ordinary; the source must stay
    // asserted until both have dropped it (§4.3).
    let plic = plic();
    let ids = WireIdAllocator::new();
    let (a, b) = (ids.alloc(), ids.alloc());
    let pin = Device::sink(&plic, "irq10", &[a, b]).expect("source 10 exists");
    pin.sink.set_level(a, pin.line, Level::High);
    assert!(plic.is_pending(10));
    // Clear the gateway by claiming, then check the line is still up.
    write(&plic, priority(10), 1);
    write(&plic, enable(0), 1 << 10);
    assert_eq!(read(&plic, claim(0)), 10);
    pin.sink.set_level(a, pin.line, Level::Low);
    pin.sink.set_level(b, pin.line, Level::High);
    write(&plic, claim(0), 10);
    assert!(plic.is_pending(10), "b is still driving it");
}

#[test]
fn the_pin_table_is_what_the_device_tree_reads_the_interrupt_number_from() {
    let plic = plic();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    Device::sink(&plic, "irq10", &[id]).expect("source 10 exists");
    assert_eq!(plic.regs.dt_plic_source(id), Some(10));
    assert_eq!(plic.regs.dt_plic_source(ids.alloc()), None);
    assert!(
        Device::sink(&plic, "irq99", &[id]).is_none(),
        "out of range"
    );
    assert!(Device::sink(&plic, "irq0", &[id]).is_none(), "reserved");
}
