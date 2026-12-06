use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireIdAllocator};

/// A machine file's ICW1 for an edge-triggered chip that will be sent an
/// ICW3 and an ICW4.
const ICW1_CASCADE: u8 = ICW1_INIT | ICW1_IC4;
/// ICW4 selecting 8086 mode and nothing else.
const ICW4_8086: u8 = 0x01;
/// The vector base the PC/AT BIOS gives the master.
const MASTER_BASE: u8 = 0x08;
/// The vector base the PC/AT BIOS gives the slave.
const SLAVE_BASE: u8 = 0x70;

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

/// A chip with all eight inputs and its `INT` wired to a probe.
struct Bench {
    pic: Pic8259,
    ids: WireIdAllocator,
    src: WireId,
    pins: Vec<Arc<dyn WireSink>>,
    int: Arc<Wire>,
    int_id: WireId,
    probe: Arc<Probe>,
}

fn bench(mode: &str) -> Bench {
    let pic = Pic8259::new(&Props::new().with("mode", mode)).expect("a legal mode");
    let ids = WireIdAllocator::new();
    let src = ids.alloc();
    let pins: Vec<Arc<dyn WireSink>> = (0..INPUTS)
        .map(|line| {
            pic.sink(&format!("ir{line}"), &[src])
                .expect("every IR pin exists")
                .sink
        })
        .collect();
    let int_id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let int = Wire::builder()
        .source(int_id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    pic.connect("int", WireSource::new(Arc::clone(&int), int_id))
        .expect("an 8259A drives int");
    Bench {
        pic,
        ids,
        src,
        pins,
        int,
        int_id,
        probe,
    }
}

impl Bench {
    fn poke(&self, port: u64, value: u8) {
        self.pic
            .regs
            .write(port, &[value], MemAttrs::DEFAULT)
            .expect("a byte write is legal");
    }

    fn peek(&self, port: u64) -> u8 {
        let mut byte = [0u8; 1];
        self.pic
            .regs
            .read(port, &mut byte, MemAttrs::DEFAULT)
            .expect("a byte read is legal");
        byte[0]
    }

    fn peek_debug(&self, port: u64) -> u8 {
        let mut byte = [0u8; 1];
        self.pic
            .regs
            .read(port, &mut byte, MemAttrs::DEBUG)
            .expect("a debug byte read is legal");
        byte[0]
    }

    fn set(&self, line: u8, high: bool) {
        self.pins[line as usize].set_level(self.src, u32::from(line), Level::from_bool(high));
    }

    fn raise(&self, line: u8) {
        self.set(line, true);
    }

    /// The AT BIOS's initialization, with `icw1` chosen by the caller so a
    /// test can select level triggering or auto-EOI.
    fn init(&self, icw1: u8, base: u8, icw3: u8, icw4: u8) {
        self.poke(0, icw1);
        self.poke(1, base);
        if icw1 & ICW1_SNGL == 0 {
            self.poke(1, icw3);
        }
        if icw1 & ICW1_IC4 != 0 {
            self.poke(1, icw4);
        }
    }

    fn ack(&self) -> u32 {
        self.pic
            .regs
            .acknowledge(IntAckCycle::vector_only())
            .vector()
            .expect("an 8259A answers every acknowledge, spuriously if need be")
    }

    /// The ELCR's `MemOps`. A second `Elcr` over the same `Registers` is
    /// the same register: it holds nothing of its own.
    fn elcr_ops(&self) -> Elcr {
        Elcr {
            regs: Arc::clone(&self.pic.regs),
        }
    }

    fn poke_elcr(&self, value: u8) {
        self.elcr_ops()
            .write(0, &[value], MemAttrs::DEFAULT)
            .expect("a byte write is legal");
    }

    fn peek_elcr(&self) -> u8 {
        let mut byte = [0u8; 1];
        self.elcr_ops()
            .read(0, &mut byte, MemAttrs::DEFAULT)
            .expect("a byte read is legal");
        byte[0]
    }
}

#[test]
fn the_initialization_sequence_leaves_the_documented_state() {
    let b = bench("master");
    b.poke(1, 0xff); // a mask ICW1 must clear
    b.poke(0, ICW1_CASCADE | ICW1_LTIM);
    {
        let state = b.pic.regs.state.lock();
        assert_eq!(state.init_step, 1, "ICW2 is expected next");
        assert_eq!(state.imr, 0, "ICW1 clears the mask");
        assert_eq!(state.isr, 0);
        assert_eq!(state.priority_base, 0, "IR0 is highest");
        assert!(!state.read_isr, "and a read of port 0 returns IRR");
        assert!(!state.special_mask);
        assert!(state.level_triggered);
    }
    b.poke(1, MASTER_BASE | 0x03); // the low three bits are ignored
    assert_eq!(b.pic.regs.state.lock().init_step, 2);
    b.poke(1, 0x04);
    assert_eq!(b.pic.regs.state.lock().init_step, 3);
    b.poke(1, ICW4_8086 | ICW4_AEOI);

    let state = b.pic.regs.state.lock();
    assert_eq!(state.init_step, 0, "the sequence is over");
    assert_eq!(state.vector_base, MASTER_BASE);
    assert_eq!(state.icw3, 0x04);
    assert!(state.auto_eoi);
    assert!(!state.sfnm);
}

#[test]
fn a_chip_told_it_is_alone_is_not_sent_an_icw3() {
    let b = bench("single");
    b.poke(0, ICW1_INIT | ICW1_SNGL | ICW1_IC4);
    b.poke(1, MASTER_BASE);
    assert_eq!(
        b.pic.regs.state.lock().init_step,
        3,
        "ICW4 comes straight after ICW2"
    );
    b.poke(1, ICW4_8086);
    assert_eq!(b.pic.regs.state.lock().init_step, 0);
}

#[test]
fn a_request_asserts_int_and_the_acknowledge_returns_its_vector() {
    let b = bench("master");
    b.init(ICW1_CASCADE, MASTER_BASE, 0x04, ICW4_8086);
    assert!(!b.probe.high(), "nothing is pending yet");

    b.raise(0);
    assert!(b.probe.high());
    assert_eq!(b.peek(0), 0x01, "IRR bit 0");

    assert_eq!(b.ack(), u32::from(MASTER_BASE));
    assert_eq!(b.pic.in_service(), 0x01);
    assert!(!b.probe.high(), "and INT falls, because nothing else is up");
}

#[test]
fn a_lower_priority_request_waits_for_the_end_of_interrupt() {
    let b = bench("master");
    b.init(ICW1_CASCADE, MASTER_BASE, 0x04, ICW4_8086);
    b.raise(1);
    assert_eq!(b.ack(), u32::from(MASTER_BASE | 1));

    b.raise(3);
    assert!(!b.probe.high(), "IR3 is below IR1, which is in service");
    assert_eq!(b.pic.requested() & 0x08, 0x08, "but it is still requested");

    b.poke(0, 0x20); // non-specific EOI
    assert!(b.probe.high(), "and now it gets through");
    assert_eq!(b.ack(), u32::from(MASTER_BASE | 3));
    assert_eq!(b.pic.in_service(), 0x08);
}

#[test]
fn a_higher_priority_request_preempts_one_in_service() {
    let b = bench("master");
    b.init(ICW1_CASCADE, MASTER_BASE, 0x04, ICW4_8086);
    b.raise(5);
    assert_eq!(b.ack(), u32::from(MASTER_BASE | 5));

    b.raise(2);
    assert!(b.probe.high(), "IR2 outranks IR5");
    assert_eq!(b.ack(), u32::from(MASTER_BASE | 2));
    assert_eq!(b.pic.in_service(), 0x24, "both are in service, nested");

    // And unwinding is in the opposite order, because a non-specific EOI
    // always clears the highest-priority in-service bit.
    b.poke(0, 0x20);
    assert_eq!(b.pic.in_service(), 0x20);
    b.poke(0, 0x20);
    assert_eq!(b.pic.in_service(), 0x00);
}

#[test]
fn rotating_on_end_of_interrupt_moves_the_level_to_the_back() {
    let b = bench("master");
    b.init(ICW1_CASCADE, MASTER_BASE, 0x04, ICW4_8086);
    b.raise(0);
    assert_eq!(b.ack(), u32::from(MASTER_BASE));
    b.poke(0, 0xa0); // rotate on non-specific EOI
    assert_eq!(
        b.pic.regs.state.lock().priority_base,
        1,
        "IR1 is now highest and IR0 lowest"
    );

    // With IR0 at the back, a simultaneous IR0 and IR4 goes to IR4.
    b.raise(0);
    b.raise(4);
    assert_eq!(b.ack(), u32::from(MASTER_BASE | 4));
}

#[test]
fn a_masked_line_does_not_assert_int() {
    let b = bench("master");
    b.init(ICW1_CASCADE, MASTER_BASE, 0x04, ICW4_8086);
    b.poke(1, 0x02); // mask IR1
    assert_eq!(b.peek(1), 0x02, "OCW1 reads back");

    b.raise(1);
    assert!(!b.probe.high());
    assert_eq!(b.peek(0), 0x02, "the request is latched all the same");

    b.poke(1, 0x00);
    assert!(b.probe.high(), "unmasking releases it");
    assert_eq!(b.ack(), u32::from(MASTER_BASE | 1));
}

#[test]
fn special_mask_mode_lets_a_handler_unmask_below_itself() {
    let b = bench("master");
    b.init(ICW1_CASCADE, MASTER_BASE, 0x04, ICW4_8086);
    b.raise(2);
    assert_eq!(b.ack(), u32::from(MASTER_BASE | 2));

    b.raise(6);
    assert!(!b.probe.high(), "IR2 is in service and blocks IR6");
    b.poke(0, OCW3_SELECT | OCW3_ESMM | OCW3_SMM);
    assert!(b.probe.high(), "special mask mode ignores the ISR");
    assert_eq!(b.ack(), u32::from(MASTER_BASE | 6));
}

#[test]
fn acknowledging_with_nothing_pending_gives_the_spurious_vector() {
    let b = bench("master");
    b.init(ICW1_CASCADE, MASTER_BASE, 0x04, ICW4_8086);
    // The race the data sheet describes: the request went away between the
    // CPU sampling INT and acknowledging it.
    assert_eq!(b.ack(), u32::from(MASTER_BASE | SPURIOUS_LEVEL));
    assert_eq!(b.pic.in_service(), 0, "and no in-service bit is set");
    assert!(!b.probe.high());
}

#[test]
fn automatic_end_of_interrupt_sets_no_in_service_bit() {
    let b = bench("master");
    b.init(ICW1_CASCADE, MASTER_BASE, 0x04, ICW4_8086 | ICW4_AEOI);
    b.raise(4);
    assert_eq!(b.ack(), u32::from(MASTER_BASE | 4));
    assert_eq!(b.pic.in_service(), 0);
    // Which is exactly why AEOI does not nest: a second request is taken
    // with nothing holding it off.
    b.raise(6);
    assert!(b.probe.high());
}

#[test]
fn an_edge_triggered_line_requests_once_but_a_level_re_requests() {
    let edge = bench("master");
    edge.init(ICW1_CASCADE, MASTER_BASE, 0x04, ICW4_8086);
    edge.raise(3); // and the device keeps the line high
    assert_eq!(edge.ack(), u32::from(MASTER_BASE | 3));
    edge.poke(0, 0x20);
    assert!(
        !edge.probe.high(),
        "the latch was consumed; only a new rising edge requests again"
    );
    edge.set(3, false);
    edge.set(3, true);
    assert!(edge.probe.high());

    let level = bench("master");
    level.init(ICW1_CASCADE | ICW1_LTIM, MASTER_BASE, 0x04, ICW4_8086);
    level.raise(3);
    assert_eq!(level.ack(), u32::from(MASTER_BASE | 3));
    level.poke(0, 0x20);
    assert!(
        level.probe.high(),
        "the line is still asserted, so the request is still there"
    );
    // Until the device withdraws it, at which point IRR follows.
    level.set(3, false);
    assert!(!level.probe.high());
    assert_eq!(level.pic.requested() & 0x08, 0);
}

#[test]
fn the_elcr_selects_the_trigger_mode_one_line_at_a_time() {
    let b = bench("master");
    b.init(ICW1_CASCADE, MASTER_BASE, 0x04, ICW4_8086);
    assert_eq!(b.peek_elcr(), 0, "an AT powers up with every line edge");

    // IR5 level-triggered, IR6 left edge-triggered: one byte, two senses.
    b.poke_elcr(0x20);
    assert_eq!(b.peek_elcr(), 0x20);

    b.raise(5); // and the device keeps the line asserted
    assert_eq!(b.ack(), u32::from(MASTER_BASE | 5));
    b.poke(0, 0x20);
    assert!(
        b.probe.high(),
        "a level line still asserted after EOI requests again"
    );
    assert_eq!(b.ack(), u32::from(MASTER_BASE | 5));
    b.poke(0, 0x20);

    // Clearing the bit puts the same line back to edge triggering. The
    // request it is already holding stays — the ELCR changes the input
    // path, it does not reach into the latch — but it is now a latch, so
    // once acknowledged the still-asserted device stops re-interrupting.
    b.poke_elcr(0x00);
    assert!(b.probe.high(), "the request it already held survives");
    assert_eq!(b.ack(), u32::from(MASTER_BASE | 5));
    b.poke(0, 0x20);
    assert!(
        !b.probe.high(),
        "and as an edge input it does not re-request"
    );
    b.set(5, false);
    b.set(5, true);
    assert!(b.probe.high(), "only a fresh edge gets through now");
}

#[test]
fn the_lines_the_board_hardwires_read_back_as_edge() {
    // A board fact, not a chip one: the AT's timer, keyboard and cascade
    // lines are edge-triggered whatever firmware writes.
    let master = bench("master");
    master.poke_elcr(0xff);
    assert_eq!(master.peek_elcr(), 0xf8, "IR0, IR1 and IR2 are fixed");

    let slave = bench("slave");
    slave.poke_elcr(0xff);
    assert_eq!(slave.peek_elcr(), 0xde, "IRQ8 and IRQ13 are fixed");

    // And a chip on no such board has nothing hardwired.
    let single = bench("single");
    single.poke_elcr(0xff);
    assert_eq!(single.peek_elcr(), 0xff);
}

#[test]
fn an_unwritten_elcr_leaves_the_trigger_mode_to_ltim() {
    // A board with no ELCR at all: an all-zero latch must not be read as
    // "every line edge-triggered" and override LTIM.
    let b = bench("master");
    b.init(ICW1_CASCADE | ICW1_LTIM, MASTER_BASE, 0x04, ICW4_8086);
    b.raise(4);
    assert_eq!(b.ack(), u32::from(MASTER_BASE | 4));
    b.poke(0, 0x20);
    assert!(b.probe.high(), "LTIM still says level");

    // Writing the latch, even with the same value it already read, is what
    // hands the decision over: IR4 is edge-triggered from here on, so the
    // request it is holding is the last one it makes.
    b.poke_elcr(0x00);
    assert_eq!(b.ack(), u32::from(MASTER_BASE | 4));
    b.poke(0, 0x20);
    assert!(!b.probe.high());
}

#[test]
fn a_debug_write_to_the_elcr_is_refused_but_a_debug_read_is_not() {
    let b = bench("master");
    b.poke_elcr(0x18);
    let mut byte = [0u8; 1];
    b.elcr_ops().read(0, &mut byte, MemAttrs::DEBUG).unwrap();
    assert_eq!(byte[0], 0x18);
    assert!(b.elcr_ops().write(0, &[0x00], MemAttrs::DEBUG).is_err());
    assert_eq!(b.peek_elcr(), 0x18, "and nothing changed");
}

#[test]
fn a_poll_acknowledges_and_a_debug_read_does_not() {
    let b = bench("master");
    b.init(ICW1_CASCADE, MASTER_BASE, 0x04, ICW4_8086);
    b.raise(5);

    b.poke(0, OCW3_SELECT | OCW3_POLL);
    assert_eq!(
        b.peek_debug(0),
        0x20,
        "a debug read answers with IRR and leaves the poll armed"
    );
    assert_eq!(b.pic.in_service(), 0, "and acknowledges nothing");
    assert!(b.probe.high());

    assert_eq!(b.peek(0), POLL_PENDING | 5);
    assert_eq!(b.pic.in_service(), 0x20, "the guest's read did acknowledge");
    assert!(!b.probe.high());

    // With nothing pending the poll byte says so.
    b.poke(0, OCW3_SELECT | OCW3_POLL);
    assert_eq!(b.peek(0) & POLL_PENDING, 0);
}

#[test]
fn ocw3_selects_which_register_port_zero_reads() {
    let b = bench("master");
    b.init(ICW1_CASCADE, MASTER_BASE, 0x04, ICW4_8086);
    b.raise(1);
    b.ack();
    b.raise(0);

    assert_eq!(b.peek(0), 0x01, "IRR by default");
    b.poke(0, OCW3_SELECT | OCW3_RR | OCW3_RIS);
    assert_eq!(b.peek(0), 0x02, "and now ISR");
    b.poke(0, OCW3_SELECT | OCW3_RR);
    assert_eq!(b.peek(0), 0x01);
}

#[test]
fn a_debug_write_is_refused_because_no_value_is_harmless() {
    let b = bench("master");
    assert!(b.pic.regs.write(0, &[0x20], MemAttrs::DEBUG).is_err());
    assert!(b.pic.regs.write(1, &[0xff], MemAttrs::DEBUG).is_err());
}

#[test]
fn an_access_that_is_not_a_single_byte_is_refused() {
    let b = bench("master");
    assert!(
        b.pic
            .regs
            .read(0, &mut [0u8; 2], MemAttrs::DEFAULT)
            .is_err()
    );
    assert!(b.pic.regs.write(0, &[0u8; 2], MemAttrs::DEFAULT).is_err());
}

/// A master with a slave on IR2, wired the way the AT is and the way the
/// realizer would do it: one net carrying the slave's `INT` to the
/// master's `IR2`, and the slave's acknowledge handler attached to that
/// same pin.
fn cascade() -> (Bench, Bench) {
    let master = bench("master");
    let slave = bench("slave");

    // The slave's INT drives the master's IR2: one net, two pins. The
    // master's IR2 already has a pin from `bench`, but a second one on the
    // same line is what a machine file wiring two nets to one pin would
    // produce, and the chip's state is shared, so it behaves the same.
    let slave_int = slave.ids.alloc();
    let ir2 = master.pic.sink("ir2", &[slave_int]).expect("IR2 exists");
    let net = Wire::builder()
        .source(slave_int)
        .sink(ir2.sink, ir2.line)
        .build_shared();
    slave
        .pic
        .connect("int", WireSource::new(net, slave_int))
        .expect("a slave drives int");
    let ack = slave.pic.int_ack("int").expect("a slave answers INTA");
    master.pic.attach_int_ack("ir2", Arc::downgrade(&ack));

    master.init(ICW1_CASCADE, MASTER_BASE, 0x04, ICW4_8086);
    slave.init(ICW1_CASCADE, SLAVE_BASE, 0x02, ICW4_8086);
    (master, slave)
}

#[test]
fn a_cascaded_slave_supplies_the_vector_and_the_master_records_the_level() {
    let (master, slave) = cascade();
    slave.raise(3); // IRQ11 on an AT
    assert!(
        master.probe.high(),
        "the slave's INT reached the master's IR2"
    );

    assert_eq!(
        master.ack(),
        u32::from(SLAVE_BASE | 3),
        "the second INTA pulse is answered by the slave"
    );
    assert_eq!(master.pic.in_service(), 0x04, "master ISR bit 2");
    assert_eq!(slave.pic.in_service(), 0x08, "slave ISR bit 3");
    assert!(!master.probe.high());

    // Which is why the handler must EOI both, and in that order: the
    // master still has IR2 in service after the slave is done.
    slave.poke(0, 0x20);
    assert_eq!(slave.pic.in_service(), 0);
    assert_eq!(master.pic.in_service(), 0x04);
    master.poke(0, 0x20);
    assert_eq!(master.pic.in_service(), 0);
}

#[test]
fn a_cascade_level_the_master_does_not_know_about_is_answered_by_the_master() {
    let (master, slave) = cascade();
    // Re-initialize the master with an empty cascade mask: ICW3 is what
    // decides, not the presence of a handler.
    master.init(ICW1_CASCADE, MASTER_BASE, 0x00, ICW4_8086);
    slave.raise(3);
    assert_eq!(master.ack(), u32::from(MASTER_BASE | 2));
}

#[test]
fn a_snapshot_round_trips_the_whole_chip() {
    let saved = bench("master");
    saved.init(ICW1_CASCADE | ICW1_LTIM, MASTER_BASE, 0x04, ICW4_8086);
    saved.raise(1);
    saved.ack();
    saved.raise(4);
    saved.poke(1, 0x40); // mask IR6
    saved.poke(0, 0xc0 | 3); // set priority: IR3 lowest
    saved.poke(0, OCW3_SELECT | OCW3_RR | OCW3_RIS);
    saved.poke(0, OCW3_SELECT | OCW3_POLL);
    saved.poke_elcr(0x28);

    let mut shape = MachineShape::new();
    shape.add_device("pic", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("pic", CLASS.name, CLASS.version).unwrap();
        saved.pic.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = bench("master");
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("pic", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.pic.load(&mut chunk.reader()).unwrap();

    // Copied out one at a time: two chips' state locks are both at
    // `LockRank::DEVICE`, and holding one while taking the other is the
    // rank violation `core::sync` exists to catch.
    let after = restored.pic.regs.state.lock().clone();
    let before = saved.pic.regs.state.lock().clone();
    assert_eq!(after, before, "every field came back");
    assert!(
        restored.probe.high(),
        "and the INT output was recomputed from it"
    );

    // The bytes of a second save are the bytes of the first, which is the
    // property the other devices in this tree assert.
    let mut shape = MachineShape::new();
    shape.add_device("pic", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("pic", CLASS.name, CLASS.version).unwrap();
        restored.pic.save(&mut chunk).unwrap();
    }
    assert_eq!(w.to_vec().unwrap(), bytes);
}

#[test]
fn a_reset_puts_every_line_down() {
    let b = bench("master");
    b.init(ICW1_CASCADE, MASTER_BASE, 0x04, ICW4_8086);
    b.raise(0);
    assert!(b.probe.high());
    b.pic.reset(ResetKind::Cold);
    assert!(!b.probe.high());
    assert_eq!(b.pic.requested(), 0);
    assert_eq!(b.pic.in_service(), 0);
}

#[test]
fn a_reset_does_not_forget_which_lines_the_board_is_still_driving() {
    // The edge sense circuit is reset, so the latched request goes. The
    // *pin level* does not: nothing moved out there, and the chip is never
    // told a line it already believes is high is high.
    let b = bench("master");
    b.init(ICW1_CASCADE, MASTER_BASE, 0x04, ICW4_8086);
    b.raise(3);
    assert_eq!(b.pic.requested(), 1 << 3);
    b.pic.reset(ResetKind::Cold);
    assert_eq!(b.pic.requested(), 0, "the edge sense circuit is reset");

    // A re-announcement of that unchanged high — which is what
    // `Wire::refresh` delivers to every sink on a snapshot load — is not an
    // edge, and must not invent a request the saved machine did not have.
    b.set(3, true);
    assert_eq!(
        b.pic.requested(),
        0,
        "a level that never moved was read as a rising edge"
    );

    // And the level really is remembered rather than merely not latched:
    // making the still-high line level-triggered gives it a request at
    // once, because a level-triggered IRR is a mirror of the pins.
    b.init(ICW1_CASCADE, MASTER_BASE, 0x04, ICW4_8086);
    b.poke_elcr(1 << 3);
    assert_eq!(
        b.pic.requested(),
        1 << 3,
        "the chip forgot the board was still driving IR3"
    );
}

#[test]
fn properties_and_pins_are_checked_rather_than_ignored() {
    let pic = Pic8259::new(&Props::new().with("mode", "slave")).expect("slave is a mode");
    assert_eq!(pic.mode(), "slave");
    assert!(Pic8259::new(&Props::new().with("mode", "primary")).is_err());
    assert!(Pic8259::new(&Props::new().with("mdoe", "master")).is_err());

    let pic = Pic8259::default_device();
    assert_eq!(pic.mode(), "master");
    assert!(pic.sink("ir8", &[WireId::new(1)]).is_none());
    assert!(pic.sink("int", &[WireId::new(1)]).is_none());
    assert!(pic.int_ack("ir0").is_none());
    assert!(
        pic.connect("ir0", WireSource::new(dummy_wire(), WireId::new(1)))
            .is_err()
    );
    assert!(pic.region("").is_some());
    assert_eq!(
        pic.region("elcr").expect("the ELCR is published").len(),
        ELCR_WINDOW_LEN
    );
    assert!(pic.region("porta").is_none());
}

fn dummy_wire() -> Arc<Wire> {
    Wire::builder().source(WireId::new(1)).build_shared()
}

#[test]
fn the_int_net_settles_low_when_the_last_request_is_taken() {
    // `announce` must drive, because a fresh net is low and a chip that
    // came back from a snapshot with a request pending would otherwise
    // never tell anyone.
    let b = bench("master");
    b.init(ICW1_CASCADE, MASTER_BASE, 0x04, ICW4_8086);
    b.raise(7);
    assert!(b.probe.high());
    b.pic.announce("int");
    assert!(b.probe.high());
    assert_eq!(b.int.level_of(b.int_id), Some(Level::High));
    b.ack();
    b.pic.announce("int");
    assert!(!b.probe.high());
}
