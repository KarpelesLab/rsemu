use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireIdAllocator};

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

fn dist_read(g: &Gic, offset: u64) -> u32 {
    let mut bytes = [0u8; 4];
    g.regs
        .read(offset, &mut bytes, MemAttrs::DEFAULT)
        .expect("a word read is legal");
    u32::from_le_bytes(bytes)
}

fn dist_write(g: &Gic, offset: u64, value: u32) {
    g.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write is legal");
}

fn cpu_read(g: &Gic, offset: u64) -> u32 {
    let iface = CpuIface {
        regs: Arc::clone(&g.regs),
    };
    let mut bytes = [0u8; 4];
    iface
        .read(offset, &mut bytes, MemAttrs::DEFAULT)
        .expect("a word read is legal");
    u32::from_le_bytes(bytes)
}

fn cpu_write(g: &Gic, offset: u64, value: u32) {
    let iface = CpuIface {
        regs: Arc::clone(&g.regs),
    };
    iface
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write is legal");
}

/// A GIC with `irq0` on a probe and the distributor and interface enabled,
/// which is the state a kernel leaves them in.
fn armed() -> (Gic, Arc<Probe>) {
    let gic = Gic::build(1, 96);
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    gic.connect("irq0", WireSource::new(wire, id))
        .expect("a GIC drives irq0");
    dist_write(&gic, 0x000, 1);
    cpu_write(&gic, 0x000, 1);
    // Mask everything weaker than 0xf0, which is what a kernel does.
    cpu_write(&gic, 0x004, 0xf0);
    (gic, probe)
}

/// Enable shared interrupt `n` at priority `priority`, targeted at CPU 0.
///
/// Read-modify-write, because one word of `GICD_IPRIORITYR` holds four
/// interrupts' priorities and one word of `GICD_ITARGETSR` holds four
/// interrupts' target masks — a helper that wrote the word whole would
/// disable the three interrupts either side of the one it was enabling,
/// which is exactly the mistake a driver makes once.
fn enable_spi(g: &Gic, n: u32, priority: u8) {
    let intid = n + SPI_BASE;
    let shift = (intid & 3) * 8;
    let word = u64::from(intid & !3);
    let merge = |g: &Gic, at: u64, byte: u32| {
        let was = dist_read(g, at) & !(0xff << shift);
        dist_write(g, at, was | (byte << shift));
    };
    merge(g, 0x400 + word, u32::from(priority));
    merge(g, 0x800 + word, 1);
    dist_write(g, 0x100 + u64::from(intid / 32) * 4, 1 << (intid % 32));
}

#[test]
fn typer_reports_the_shape_the_block_was_built_with() {
    let gic = Gic::build(1, 96);
    let typer = dist_read(&gic, 0x004);
    // 128 interrupt ids: (128 / 32) - 1 = 3.
    assert_eq!(typer & 0x1f, 3, "ITLinesNumber");
    assert_eq!((typer >> 5) & 7, 0, "one CPU interface");
    assert_eq!(dist_read(&gic, 0x008), GICD_IIDR);
}

#[test]
fn a_level_source_is_signalled_claimed_and_completed() {
    let (gic, probe) = armed();
    enable_spi(&gic, 1, 0xa0);
    assert!(!probe.high(), "nothing is asserting yet");

    gic.set_source(SPI_BASE + 1, true);
    assert!(probe.high(), "an enabled pending interrupt must signal");
    assert_eq!(cpu_read(&gic, 0x018), SPI_BASE + 1, "GICC_HPPIR");

    let claimed = cpu_read(&gic, 0x00c);
    assert_eq!(claimed, SPI_BASE + 1, "GICC_IAR");
    assert!(
        !probe.high(),
        "the line drops while the handler holds the priority"
    );
    assert_eq!(cpu_read(&gic, 0x014), 0xa0, "GICC_RPR is the handler's");

    // The device clears its own status, then the handler ends the
    // interrupt: the line must stay low afterwards.
    gic.set_source(SPI_BASE + 1, false);
    cpu_write(&gic, 0x010, claimed);
    assert_eq!(cpu_read(&gic, 0x014), u32::from(IDLE_PRIORITY));
    assert!(!probe.high());
}

#[test]
fn a_level_source_that_is_still_asserted_at_eoi_comes_straight_back() {
    // The behaviour a device with a sticky status register depends on, and
    // the one a model that clears pending on claim gets wrong.
    let (gic, probe) = armed();
    enable_spi(&gic, 2, 0xa0);
    gic.set_source(SPI_BASE + 2, true);
    let claimed = cpu_read(&gic, 0x00c);
    assert_eq!(claimed, SPI_BASE + 2);
    cpu_write(&gic, 0x010, claimed);
    assert!(probe.high(), "the line is still asserted, so it re-pends");
}

#[test]
fn an_edge_source_latches_and_a_claim_is_what_clears_it() {
    let (gic, probe) = armed();
    enable_spi(&gic, 3, 0xa0);
    let intid = SPI_BASE + 3;
    // Configure it edge-triggered: two bits per interrupt, the top one set.
    let word = 0xc00 + u64::from(intid / 16) * 4;
    let shift = (intid % 16) * 2;
    dist_write(&gic, word, u32::from(CFG_EDGE) << shift);

    gic.set_source(intid, true);
    gic.set_source(intid, false);
    assert!(probe.high(), "the pulse latched");
    assert_eq!(cpu_read(&gic, 0x00c), intid);
    cpu_write(&gic, 0x010, intid);
    assert!(!probe.high(), "and the latch is gone");
}

#[test]
fn the_priority_mask_and_the_running_priority_both_gate_delivery() {
    let (gic, probe) = armed();
    enable_spi(&gic, 4, 0xf0);
    gic.set_source(SPI_BASE + 4, true);
    // Priority 0xf0 is not *above* a mask of 0xf0: the comparison is
    // strictly less-than, which is the whole difference between a masked
    // and an unmasked interrupt.
    assert!(!probe.high());
    cpu_write(&gic, 0x004, 0xf8);
    assert!(probe.high());

    // A second, weaker interrupt must not preempt the first.
    enable_spi(&gic, 5, 0xf0);
    let first = cpu_read(&gic, 0x00c);
    assert_eq!(first, SPI_BASE + 4);
    gic.set_source(SPI_BASE + 5, true);
    assert!(!probe.high(), "same priority does not preempt");
    cpu_write(&gic, 0x010, first);
    assert!(probe.high(), "and it is delivered once the first ends");
}

#[test]
fn a_stronger_interrupt_preempts_a_running_handler() {
    let (gic, probe) = armed();
    enable_spi(&gic, 6, 0xa0);
    enable_spi(&gic, 7, 0x80);
    gic.set_source(SPI_BASE + 6, true);
    assert_eq!(cpu_read(&gic, 0x00c), SPI_BASE + 6);
    assert!(!probe.high());
    gic.set_source(SPI_BASE + 7, true);
    assert!(probe.high(), "0x80 is stronger than 0xa0");
    assert_eq!(cpu_read(&gic, 0x00c), SPI_BASE + 7);
    assert_eq!(cpu_read(&gic, 0x014), 0x80, "the inner handler's priority");
    cpu_write(&gic, 0x010, SPI_BASE + 7);
    assert_eq!(cpu_read(&gic, 0x014), 0xa0, "back to the outer one");
}

#[test]
fn a_private_interrupt_is_banked_and_a_shared_one_is_not() {
    let gic = Gic::build(2, 96);
    dist_write(&gic, 0x000, 1);
    // Enabling PPI 27 through CPU 0's view must not enable it for CPU 1.
    let intid = 27u32;
    dist_write(&gic, 0x100, 1 << intid);
    let state = gic.regs.state.lock();
    assert!(state.banked_enabled[0][intid as usize]);
    assert!(!state.banked_enabled[1][intid as usize]);
}

#[test]
fn one_interrupts_affinity_is_a_byte_write_and_leaves_its_neighbours_alone() {
    // What `gic_set_affinity` does, and what a word-only model refuses.
    let (gic, _) = armed();
    for n in 0..4 {
        enable_spi(&gic, n, 0xa0);
    }
    let intid = SPI_BASE + 2;
    let at = 0x800 + u64::from(intid);
    gic.regs
        .write(at, &[0x01], MemAttrs::DEFAULT)
        .expect("a byte write to GICD_ITARGETSR is legal");
    let mut byte = [0u8; 1];
    gic.regs
        .read(at, &mut byte, MemAttrs::DEFAULT)
        .expect("and so is a byte read");
    assert_eq!(byte[0], 1);
    // The three interrupts sharing that word still target CPU 0.
    assert_eq!(dist_read(&gic, 0x800 + u64::from(intid & !3)), 0x0101_0101);

    // The same for a priority, which is the other byte-per-interrupt
    // array — and the low three bits still read back as zero.
    gic.regs
        .write(0x400 + u64::from(intid), &[0xff], MemAttrs::DEFAULT)
        .expect("a byte write to GICD_IPRIORITYR is legal");
    assert_eq!(dist_read(&gic, 0x400 + u64::from(intid & !3)), 0xa0f8_a0a0);
}

#[test]
fn a_narrow_write_to_a_bit_array_is_refused_rather_than_approximated() {
    // `GICD_ISENABLER` is write-one-to-set: a read-modify-write of the
    // containing word would enable interrupts the guest never named.
    let (gic, _) = armed();
    assert!(gic.regs.write(0x100, &[1], MemAttrs::DEFAULT).is_err());
    assert!(gic.regs.write(0x000, &[1], MemAttrs::DEFAULT).is_err());
}

#[test]
fn only_five_priority_bits_are_implemented() {
    // A driver discovers the number of implemented bits exactly this way,
    // and uses the answer to decide which priorities can preempt.
    let (gic, _) = armed();
    dist_write(&gic, 0x400 + 4 * 8, 0xffff_ffff);
    assert_eq!(dist_read(&gic, 0x400 + 4 * 8), 0xf8f8_f8f8);
}

#[test]
fn a_debug_read_of_the_acknowledge_register_is_refused() {
    // Reading `GICC_IAR` is the acknowledgement, so a debugger must not.
    let (gic, _) = armed();
    enable_spi(&gic, 8, 0xa0);
    gic.set_source(SPI_BASE + 8, true);
    let iface = CpuIface {
        regs: Arc::clone(&gic.regs),
    };
    let mut bytes = [0u8; 4];
    assert!(iface.read(0x00c, &mut bytes, MemAttrs::DEBUG).is_err());
    assert_eq!(
        cpu_read(&gic, 0x00c),
        SPI_BASE + 8,
        "still there for the guest"
    );
}

#[test]
fn a_disabled_distributor_forwards_nothing() {
    let (gic, probe) = armed();
    enable_spi(&gic, 9, 0xa0);
    gic.set_source(SPI_BASE + 9, true);
    assert!(probe.high());
    dist_write(&gic, 0x000, 0);
    assert!(!probe.high(), "GICD_CTLR.Enable gates everything");
}

#[test]
fn a_software_generated_interrupt_reaches_the_named_cpu() {
    let (gic, probe) = armed();
    // SGI 3 at the default priority of zero, which beats everything.
    dist_write(&gic, 0x100, 1 << 3);
    // Target list filter 0b00: the list names the CPUs, and this
    // one names CPU 0.
    dist_write(&gic, 0xf00, (1 << 16) | 3);
    assert!(probe.high());
    assert_eq!(cpu_read(&gic, 0x00c) & 0x3ff, 3);
}

/// Everything `save` writes, as bytes — the state hash, in the only form
/// this crate has one.
fn snapshot(g: &Gic) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("gic", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("gic", CLASS.name, CLASS.version).unwrap();
        g.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn state_round_trips_to_an_identical_hash() {
    let (gic, _) = armed();
    enable_spi(&gic, 10, 0xa0);
    gic.set_source(SPI_BASE + 10, true);
    assert_eq!(cpu_read(&gic, 0x00c), SPI_BASE + 10, "one handler running");
    let bytes = snapshot(&gic);

    let restored = Gic::build(1, 96);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("gic", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();

    assert_eq!(snapshot(&gic), snapshot(&restored), "the state hash");
    // And the restored controller knows a handler is still running, which
    // is the part a snapshot that forgot the active stack would lose.
    assert_eq!(cpu_read(&restored, 0x014), 0xa0);
}

// -- two CPU interfaces -------------------------------------------------

/// The requester ids two processors would be allocated. Arbitrary and
/// non-adjacent on purpose: an id is not an interface number.
const CPU0: RequesterId = RequesterId(6);
const CPU1: RequesterId = RequesterId(11);

/// A two-interface GIC with both processors claimed, both `nIRQ` lines on
/// probes, and the distributor and both interfaces enabled.
fn paired() -> (Gic, Arc<Probe>, Arc<Probe>) {
    paired_from(Gic::build(2, 96))
}

/// [`paired`] around a GIC built some other way.
fn paired_from(gic: Gic) -> (Gic, Arc<Probe>, Arc<Probe>) {
    assert!(gic.attach_processor(0, CPU0));
    assert!(gic.attach_processor(1, CPU1));
    let ids = WireIdAllocator::new();
    let mut probes = Vec::new();
    for cpu in 0..2 {
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        gic.connect(&format!("irq{cpu}"), WireSource::new(wire, id))
            .expect("a GIC drives one line per interface");
        probes.push(probe);
    }
    dist_write(&gic, 0x000, 1);
    for cpu in [CPU0, CPU1] {
        as_cpu_write(&gic, 0x000, 1, cpu);
        as_cpu_write(&gic, 0x004, 0xf0, cpu);
    }
    let second = probes.pop().expect("two");
    let first = probes.pop().expect("two");
    (gic, first, second)
}

/// A distributor write made the way `requester` would make it.
fn as_dist_write(g: &Gic, offset: u64, value: u32, requester: RequesterId) {
    g.regs
        .write(
            offset,
            &value.to_le_bytes(),
            MemAttrs::DEFAULT.with_requester(requester),
        )
        .expect("a word write is legal");
}

/// A CPU interface access made the way `requester` would make it.
fn as_cpu_write(g: &Gic, offset: u64, value: u32, requester: RequesterId) {
    let iface = CpuIface {
        regs: Arc::clone(&g.regs),
    };
    iface
        .write(
            offset,
            &value.to_le_bytes(),
            MemAttrs::DEFAULT.with_requester(requester),
        )
        .expect("a word write is legal");
}

fn as_cpu_read(g: &Gic, offset: u64, requester: RequesterId) -> u32 {
    let iface = CpuIface {
        regs: Arc::clone(&g.regs),
    };
    let mut bytes = [0u8; 4];
    iface
        .read(
            offset,
            &mut bytes,
            MemAttrs::DEFAULT.with_requester(requester),
        )
        .expect("a word read is legal");
    u32::from_le_bytes(bytes)
}

#[test]
fn a_banked_register_answers_the_core_that_is_asking() {
    // The whole of what `cpu_of` buys: `GICD_ISENABLER0` is one address
    // and two registers, and which one a write lands in is decided by who
    // wrote it. A model that answered interface 0 to everybody would have
    // one core enabling the other core's timer.
    let (gic, _, _) = paired();
    let intid = 27u32; // the virtual timer's private interrupt
    as_dist_write(&gic, 0x100, 1 << intid, CPU1);
    {
        let state = gic.regs.state.lock();
        assert!(!state.banked_enabled[0][intid as usize], "not CPU 0's");
        assert!(state.banked_enabled[1][intid as usize], "CPU 1's");
    }
    // And reading it back through each interface says the same.
    let mut bytes = [0u8; 4];
    gic.regs
        .read(0x100, &mut bytes, MemAttrs::DEFAULT.with_requester(CPU1))
        .expect("a word read is legal");
    assert_eq!(u32::from_le_bytes(bytes), 1 << intid);
    gic.regs
        .read(0x100, &mut bytes, MemAttrs::DEFAULT.with_requester(CPU0))
        .expect("a word read is legal");
    assert_eq!(u32::from_le_bytes(bytes), 0);
}

#[test]
fn a_private_interrupt_reaches_only_its_own_core() {
    let (gic, first, second) = paired();
    let intid = 27u32;
    // Enable it on CPU 1 only, at a priority that beats the mask.
    as_dist_write(&gic, 0x100, 1 << intid, CPU1);
    as_dist_write(&gic, 0x400 + 24, 0xa0 << 24, CPU1);
    // CPU 1's own timer line, which is what `wire cpu1.cntv ->
    // gic.cpu1ppi11` drives.
    gic.regs.set_level(1, intid, true);
    assert!(!first.high(), "CPU 0 has no business with CPU 1's timer");
    assert!(second.high());
    assert_eq!(as_cpu_read(&gic, 0x00c, CPU1), intid, "GICC_IAR");
    assert_eq!(
        as_cpu_read(&gic, 0x00c, CPU0),
        SPURIOUS,
        "and there is nothing for CPU 0 to claim"
    );
}

#[test]
fn an_interprocessor_interrupt_reaches_the_other_core() {
    // `GICD_SGIR` with target list filter 0b01 is "everyone but me", and
    // *me* is only knowable because the write carried a requester
    // (IHI 0048 §4.3.15).
    let (gic, first, second) = paired();
    for cpu in [CPU0, CPU1] {
        as_dist_write(&gic, 0x100, 1 << 3, cpu);
    }
    as_dist_write(&gic, 0xf00, (1 << 24) | 3, CPU1);
    assert!(first.high(), "CPU 0 was told");
    assert!(!second.high(), "and the sender was not");
    assert_eq!(as_cpu_read(&gic, 0x00c, CPU0) & 0x3ff, 3);

    // And the other direction, with the target list naming CPU 1.
    as_dist_write(&gic, 0xf00, (2 << 16) | 3, CPU0);
    assert!(second.high());
}

#[test]
fn with_sgis_enabled_an_ipi_needs_no_enable_and_cannot_be_disabled() {
    // The Cortex-A9 MPCore's distributor: the navi's kernel brings a
    // secondary's interface up with PMR and CTLR alone and still expects
    // its IPIs to arrive.
    let (gic, first, second) = paired_from(Gic::build_full(2, 96, 1, true));
    assert_eq!(dist_read(&gic, 0x100) & 0xffff, 0xffff, "SGIs read enabled");
    as_dist_write(&gic, 0x180, 0xffff, CPU1);
    as_dist_write(&gic, 0xf00, (1 << 24) | 3, CPU0);
    assert!(second.high(), "CPU 1 was told, its disable ignored");
    assert!(!first.high());
    // PPIs are still the guest's to enable.
    assert_eq!(dist_read(&gic, 0x100) & 0xffff_0000, 0);
}

#[test]
fn an_access_from_something_that_is_not_a_processor_reads_the_boot_cores_view() {
    // A debugger, a DMA engine, a test rig: none is a CPU interface, and
    // interface 0's view is what a person reading the machine expects.
    let (gic, _, _) = paired();
    assert_eq!(gic.interface_of(CPU0), 0);
    assert_eq!(gic.interface_of(CPU1), 1);
    assert_eq!(gic.interface_of(RequesterId::ANONYMOUS), 0);
    assert_eq!(gic.interface_of(RequesterId(4242)), 0);
}

#[test]
fn one_processor_cannot_own_two_cpu_interfaces() {
    let gic = Gic::build(2, 96);
    assert!(gic.attach_processor(0, CPU0));
    assert!(!gic.attach_processor(1, CPU0), "already interface 0's");
    assert!(!gic.attach_processor(2, CPU1), "no such interface");
    assert!(
        !gic.attach_processor(1, RequesterId::ANONYMOUS),
        "not a processor"
    );
}

#[test]
fn a_multiprocessor_block_that_names_no_processors_is_refused() {
    // Without the map every core reads interface 0's banked registers,
    // which is the defect the property exists to remove.
    let props = Props::new().with("cpus", 2u64);
    let e = Gic::new(&props).expect_err("no map").to_string();
    assert!(e.contains("processors"), "{e}");
    // And a list that does not agree with the count.
    let props = Props::new().with("cpus", 2u64).with(
        "processors",
        alloc::vec![crate::core::props::Value::Link(
            crate::core::props::Link::new("cpu0").unwrap(),
        )],
    );
    assert!(Gic::new(&props).is_err(), "one name for two interfaces");
    // One interface needs none of it.
    assert!(Gic::new(&Props::new()).is_ok());
}

#[test]
fn two_interfaces_state_round_trips_to_an_identical_hash() {
    let (gic, _, _) = paired();
    let intid = 30u32;
    as_dist_write(&gic, 0x100, 1 << intid, CPU1);
    as_dist_write(&gic, 0x400 + 28, 0xa0 << 16, CPU1);
    gic.regs.set_level(1, intid, true);
    assert_eq!(as_cpu_read(&gic, 0x00c, CPU1), intid);

    let mut shape = MachineShape::new();
    shape.add_device("gic", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("gic", CLASS.name, CLASS.version).unwrap();
        gic.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = Gic::build(2, 96);
    assert!(restored.attach_processor(0, CPU0));
    assert!(restored.attach_processor(1, CPU1));
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("gic", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();
    assert_eq!(snapshot(&gic), snapshot(&restored), "the state hash");
    // CPU 1's handler is still running and CPU 0 is still idle, which is
    // the part a snapshot that banked nothing would lose.
    assert_eq!(as_cpu_read(&restored, 0x014, CPU1), 0xa0);
    assert_eq!(
        as_cpu_read(&restored, 0x014, CPU0),
        u32::from(IDLE_PRIORITY)
    );
}

#[test]
fn version_one_identifies_as_the_cortex_a9_controller_and_answers_the_same_map() {
    let props = Props::new().with("version", 1u64).with("spis", 64u64);
    let gic = Gic::new(&props).expect("a version 1 block");
    assert_eq!(gic.version(), 1);
    assert_eq!(dist_read(&gic, 0x008), ICDIIDR_A9, "ICDIIDR");
    assert_eq!(cpu_read(&gic, 0x0fc), ICCIIDR_A9, "ICCIIDR");
    assert_eq!((cpu_read(&gic, 0x0fc) >> 16) & 0xf, 1, "architecture 1");
    // `ICDICTR` sizes the block exactly as `GICD_TYPER` does: 96 ids.
    assert_eq!(dist_read(&gic, 0x004) & 0x1f, 2, "ITLinesNumber");
    assert_eq!(dist_read(&gic, 0x004) & (1 << 10), 0, "no SecurityExtn");
    // 256 bytes of CPU interface, so a map at +0x100 of an A9 private
    // region stops short of the distributor at +0x1000.
    assert_eq!(gic.region("cpu").unwrap().len(), CPU_WINDOW_LEN_V1);
    assert_eq!(gic.region("dist").unwrap().len(), DIST_WINDOW_LEN);

    // And the GICv1 sequence a period driver runs works unchanged:
    // ICDDCR, ICCICR, ICCPMR, enable one SPI, claim it through ICCIAR,
    // end it through ICCEOIR.
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    gic.connect("irq0", WireSource::new(wire, id)).unwrap();
    dist_write(&gic, 0x000, 1);
    cpu_write(&gic, 0x000, 1);
    cpu_write(&gic, 0x004, 0xf0);
    enable_spi(&gic, 5, 0xa0);
    gic.set_source(SPI_BASE + 5, true);
    assert!(probe.high());
    assert_eq!(cpu_read(&gic, 0x00c), SPI_BASE + 5);
    gic.set_source(SPI_BASE + 5, false);
    cpu_write(&gic, 0x010, SPI_BASE + 5);
    assert!(!probe.high());
    // The default is still version 2, which is what every existing board
    // has always been.
    assert_eq!(Gic::build(1, 96).version(), 2);
    assert_eq!(dist_read(&Gic::build(1, 96), 0x008), GICD_IIDR);
    assert!(Gic::new(&Props::new().with("version", 3u64)).is_err());
}

#[test]
fn a_pin_name_says_which_interrupt_it_is() {
    assert_eq!(parse_input("spi0", 1, 96), Some((0, 32)));
    assert_eq!(parse_input("spi95", 1, 96), Some((0, 127)));
    assert_eq!(parse_input("spi96", 1, 96), None, "past the block");
    assert_eq!(parse_input("ppi11", 1, 96), Some((0, 27)));
    assert_eq!(parse_input("cpu1ppi14", 2, 96), Some((1, 30)));
    assert_eq!(parse_input("cpu1ppi14", 1, 96), None, "one CPU only");
    assert_eq!(parse_input("ppi16", 1, 96), None, "there are sixteen");
    assert_eq!(parse_output("irq0", 1), Some(0));
    assert_eq!(parse_output("irq1", 1), None);
}
