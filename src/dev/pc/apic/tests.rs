use super::*;
use crate::core::space::RequesterId;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering as AtomicOrdering};
use crate::core::wire::{Wire, WireIdAllocator};

/// A vector a guest would actually use: above the sixteen the architecture
/// keeps for itself.
const TIMER_VECTOR: u8 = 0x40;

/// The three local vector table entries these tests reach, at their own
/// offsets rather than as indices into the array.
const REG_LVT_TIMER: u64 = REG_LVT_BASE + LVT_TIMER as u64 * REG_STRIDE;
const REG_LVT_LINT0: u64 = REG_LVT_BASE + LVT_LINT0 as u64 * REG_STRIDE;
const REG_LVT_LINT1: u64 = REG_LVT_BASE + LVT_LINT1 as u64 * REG_STRIDE;

#[derive(Debug, Default)]
struct Probe {
    level: AtomicU32,
    edges: AtomicU32,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.level
            .store(u32::from(level.is_high()), AtomicOrdering::Relaxed);
        if level.is_high() {
            self.edges.fetch_add(1, AtomicOrdering::Relaxed);
        }
    }
}

impl Probe {
    fn high(&self) -> bool {
        self.level.load(AtomicOrdering::Relaxed) != 0
    }

    fn edges(&self) -> u32 {
        self.edges.load(AtomicOrdering::Relaxed)
    }
}

/// An 8259A-shaped stub: something that answers an acknowledge with a fixed
/// vector, so `ExtINT` forwarding can be observed without a whole 8259A.
#[derive(Debug)]
struct Stub8259 {
    vector: u32,
    asked: AtomicU32,
}

impl IntAck for Stub8259 {
    fn acknowledge(&self, _cycle: IntAckCycle) -> IntAckResponse {
        self.asked.fetch_add(1, AtomicOrdering::Relaxed);
        IntAckResponse::Vector(self.vector)
    }
}

/// One APIC, its `INTR` and `NMI` wired to probes and both LINT pins driven.
struct Bench {
    apic: LocalApic,
    lint: Vec<Arc<dyn WireSink>>,
    src: WireId,
    intr: Arc<Probe>,
    nmi: Arc<Probe>,
}

fn bench_on(bus: &Arc<ApicBus>, id: u8, bsp: bool) -> Bench {
    let apic = LocalApic::with_bus(id, bsp, Arc::clone(bus));
    let ids = WireIdAllocator::new();
    let src = ids.alloc();
    let lint: Vec<Arc<dyn WireSink>> = ["lint0", "lint1"]
        .iter()
        .map(|port| apic.sink(port, &[src]).expect("both LINT pins exist").sink)
        .collect();
    let intr = Arc::new(Probe::default());
    let nmi = Arc::new(Probe::default());
    for (port, probe) in [("intr", &intr), ("nmi", &nmi)] {
        let out = ids.alloc();
        let wire = Wire::builder()
            .source(out)
            .sink(Arc::clone(probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        apic.connect(port, WireSource::new(wire, out))
            .expect("both output pins exist");
    }
    // What `realize` does. Called by hand because a unit test has no
    // machine to realize it, and delivery is meaningless until it happens.
    bus.attach(Arc::downgrade(&apic.regs) as Weak<dyn Target>);
    Bench {
        apic,
        lint,
        src,
        intr,
        nmi,
    }
}

fn bench() -> Bench {
    bench_on(&Arc::new(ApicBus::new()), 0, true)
}

impl Bench {
    fn poke(&self, offset: u64, value: u32) {
        self.apic
            .regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a 32-bit aligned write is legal");
    }

    fn peek(&self, offset: u64) -> u32 {
        self.peek_with(offset, MemAttrs::DEFAULT)
    }

    fn peek_with(&self, offset: u64, attrs: MemAttrs) -> u32 {
        let mut bytes = [0u8; 4];
        self.apic
            .regs
            .read(offset, &mut bytes, attrs)
            .expect("a 32-bit aligned read is legal");
        u32::from_le_bytes(bytes)
    }

    /// Software-enable the APIC, which is what firmware does before it can
    /// unmask anything.
    fn enable(&self) {
        self.poke(REG_SVR, SVR_ENABLE | 0xff);
    }

    fn drive_lint(&self, index: usize, level: Level) {
        self.lint[index].set_level(self.src, index as u32, level);
    }

    fn ack(&self) -> IntAckResponse {
        IntAck::acknowledge(&*self.apic.regs, IntAckCycle::vector_only())
    }
}

#[test]
fn the_version_register_says_what_this_part_is() {
    let b = bench();
    let version = b.peek(REG_VERSION);
    assert_eq!(version & 0xff, VERSION, "an integrated APIC");
    assert_eq!(
        (version >> 16) & 0xff,
        LVT_COUNT as u32 - 1,
        "six local vector table entries, reported as the highest index"
    );
    assert_eq!(b.peek(REG_ID) >> 24, 0, "and the ID it was built with");
}

#[test]
fn a_register_is_only_reachable_on_its_own_sixteen_byte_boundary() {
    let b = bench();
    let mut bytes = [0u8; 4];
    // "Any access that touches bytes 4 through 15 of an APIC register may
    // cause undefined behavior" (SDM Vol 3A §10.4.1).
    assert!(
        b.apic
            .regs
            .read(REG_VERSION + 4, &mut bytes, MemAttrs::DEFAULT)
            .is_err()
    );
    assert!(
        b.apic
            .regs
            .read(REG_VERSION, &mut [0u8; 1], MemAttrs::DEFAULT)
            .is_err(),
        "and a byte access is not a 32-bit load"
    );
}

#[test]
fn the_timer_fires_on_the_tick_the_scheduler_was_told_about() {
    let b = bench();
    b.enable();
    b.poke(REG_LVT_TIMER, u32::from(TIMER_VECTOR));
    // Divide by 16: bits [3,1,0] = 011 (SDM Vol 3A §10.5.4).
    b.poke(REG_TIMER_DIV, 0b0011);
    b.poke(REG_TIMER_INIT, 100);

    // The whole point of a lazily advanced device: the tick the interrupt
    // lands on is a number the device *publishes*, computed from the count
    // and the divisor by exact integer arithmetic, and the scheduler stops
    // there. Nothing here consults a clock, and this assertion is what
    // would fail if it did -- the answer is 1600 because 100 x 16 is 1600,
    // not because 1600 of anything has elapsed anywhere.
    assert_eq!(Device::next_event_tick(&b.apic), Some(1600));
    assert_eq!(b.peek(REG_TIMER_CUR), 100, "and nothing has counted yet");

    b.apic.advance_to(1599);
    assert_eq!(b.peek(REG_TIMER_CUR), 1, "one count left");
    assert!(!b.intr.high(), "and no interrupt yet");

    b.apic.advance_to(1600);
    assert_eq!(b.peek(REG_TIMER_CUR), 0);
    assert!(b.intr.high(), "the count reached zero and INTR went up");
    assert_eq!(
        Device::next_event_tick(&b.apic),
        None,
        "a one-shot timer has nothing further to say"
    );
    assert_eq!(
        b.ack(),
        IntAckResponse::Vector(u32::from(TIMER_VECTOR)),
        "and the acknowledge cycle answers with the vector the LVT names"
    );
    assert!(!b.intr.high(), "which drops INTR, the request having moved");
}

#[test]
fn the_timers_position_is_a_function_of_its_tick_and_nothing_else() {
    // The falsifiable form of "a device never reads the wall clock": the
    // current count is fully determined by the tick it was last advanced
    // to, so reading it a thousand times -- which takes real time -- moves
    // nothing at all.
    let b = bench();
    b.enable();
    b.poke(REG_TIMER_DIV, 0b1011); // divide by 1
    b.poke(REG_TIMER_INIT, 5_000);
    for _ in 0..1_000 {
        assert_eq!(b.peek(REG_TIMER_CUR), 5_000);
    }
    assert_eq!(b.apic.tick(), 0, "and the device has not moved either");
    b.apic.advance_to(1_234);
    assert_eq!(b.peek(REG_TIMER_CUR), 5_000 - 1_234);
}

#[test]
fn a_periodic_timer_reloads_and_several_periods_collapse_into_one_request() {
    let b = bench();
    b.enable();
    b.poke(REG_LVT_TIMER, TIMER_PERIODIC | u32::from(TIMER_VECTOR));
    b.poke(REG_TIMER_DIV, 0b1011); // divide by 1
    b.poke(REG_TIMER_INIT, 10);
    assert_eq!(Device::next_event_tick(&b.apic), Some(10));

    b.apic.advance_to(10);
    assert!(b.intr.high());
    assert_eq!(
        Device::next_event_tick(&b.apic),
        Some(20),
        "and it re-arms for the next period"
    );

    // Twenty-five periods inside one step. The request bit is already set,
    // so they collapse -- which is what the hardware does with an interrupt
    // whose predecessor has not been serviced -- and the phase is preserved
    // exactly.
    b.apic.advance_to(263);
    assert_eq!(Device::next_event_tick(&b.apic), Some(270));
    assert_eq!(b.peek(REG_TIMER_CUR), 7);
}

#[test]
fn a_masked_timer_still_counts_and_simply_does_not_interrupt() {
    let b = bench();
    b.enable();
    b.poke(REG_LVT_TIMER, LVT_MASK | u32::from(TIMER_VECTOR));
    b.poke(REG_TIMER_DIV, 0b1011);
    b.poke(REG_TIMER_INIT, 8);
    b.apic.advance_to(8);
    assert!(!b.intr.high(), "the mask blocks the interrupt");
    assert_eq!(b.peek(REG_TIMER_CUR), 0, "but not the counting");
}

#[test]
fn a_debug_read_moves_nothing_and_a_debug_write_is_refused() {
    let b = bench();
    b.enable();
    b.poke(REG_LVT_TIMER, u32::from(TIMER_VECTOR));
    b.poke(REG_TIMER_DIV, 0b1011);
    b.poke(REG_TIMER_INIT, 4);
    b.apic.advance_to(4);
    b.ack();
    let debug = MemAttrs::DEBUG;
    // A debugger looking at the in-service register must not end the
    // interrupt it is looking at.
    assert_ne!(b.peek_with(REG_ISR + 2 * REG_STRIDE, debug), 0);
    assert!(
        b.apic
            .regs
            .write(REG_EOI, &0u32.to_le_bytes(), debug)
            .is_err(),
        "and there is no harmless write on this part"
    );
    assert_ne!(
        b.peek(REG_ISR + 2 * REG_STRIDE),
        0,
        "so the in-service bit is still there for the guest"
    );
}

#[test]
fn nothing_pending_is_answered_with_the_spurious_vector() {
    let b = bench();
    b.poke(REG_SVR, SVR_ENABLE | 0xef);
    assert_eq!(b.ack(), IntAckResponse::Vector(0xef));
    assert_eq!(b.peek(REG_ISR + 7 * REG_STRIDE), 0, "and sets no ISR bit");
}

#[test]
fn the_task_priority_holds_an_interrupt_off_until_it_is_lowered() {
    let bus = Arc::new(ApicBus::new());
    let b = bench_on(&bus, 0, true);
    b.enable();
    // Priority class 4 refuses everything in class 4 and below.
    b.poke(REG_TPR, 0x40);
    bus.deliver(Message::fixed(0x44, 0), None, Shorthand::Dest);
    assert_ne!(b.peek(REG_IRR + 2 * REG_STRIDE), 0, "the request is held");
    assert!(!b.intr.high(), "but not offered");
    b.poke(REG_TPR, 0x30);
    assert!(b.intr.high(), "and lowering the task priority offers it");
    assert_eq!(b.ack(), IntAckResponse::Vector(0x44));
    assert_eq!(
        b.peek(REG_PPR) & 0xf0,
        0x40,
        "the in-service vector now sets the processor priority"
    );
    b.poke(REG_EOI, 0);
    assert_eq!(b.peek(REG_PPR) & 0xf0, 0x30, "and the EOI gives it back");
}

#[test]
fn a_vector_below_sixteen_is_refused_and_recorded() {
    let bus = Arc::new(ApicBus::new());
    let b = bench_on(&bus, 0, true);
    b.enable();
    bus.deliver(Message::fixed(0x0f, 0), None, Shorthand::Dest);
    assert_eq!(b.peek(REG_IRR), 0, "the architecture's own vectors are not");
    // The error is latched by a write and read afterwards, which is the
    // register's protocol (SDM Vol 3A §10.5.3).
    b.poke(REG_ESR, 0);
    assert_eq!(b.peek(REG_ESR), ESR_RECV_ILLEGAL_VECTOR);
}

#[test]
fn an_extint_pin_forwards_the_acknowledge_to_the_controller_behind_it() {
    let b = bench();
    b.enable();
    let pic = Arc::new(Stub8259 {
        vector: 0x08,
        asked: AtomicU32::new(0),
    });
    b.apic
        .attach_int_ack("lint0", Arc::downgrade(&pic) as Weak<dyn IntAck>);
    // Virtual wire mode: LINT0 in ExtINT delivery, unmasked.
    b.poke(REG_LVT_LINT0, u32::from(Delivery::EXTINT.0) << 8);

    assert!(!b.intr.high());
    b.drive_lint(0, Level::High);
    assert!(b.intr.high(), "the 8259A's INT reaches the processor");
    assert_eq!(
        b.ack(),
        IntAckResponse::Vector(0x08),
        "and the vector comes from the 8259A, not from this part"
    );
    assert_eq!(pic.asked.load(AtomicOrdering::Relaxed), 1);
    assert_eq!(b.peek(REG_ISR), 0, "no local in-service bit is set");
}

#[test]
fn a_nmi_lint_delivers_an_edge_and_a_fixed_one_a_vector() {
    let b = bench();
    b.enable();
    b.poke(REG_LVT_LINT1, u32::from(Delivery::NMI.0) << 8);
    b.drive_lint(1, Level::High);
    assert_eq!(b.nmi.edges(), 1, "one edge on the NMI pin");
    b.drive_lint(1, Level::Low);
    b.drive_lint(1, Level::High);
    assert_eq!(b.nmi.edges(), 2);

    b.poke(REG_LVT_LINT0, 0x33);
    b.drive_lint(0, Level::High);
    assert_eq!(b.ack(), IntAckResponse::Vector(0x33));
}

#[test]
fn a_software_disabled_apic_masks_every_lvt_entry() {
    let b = bench();
    // Not enabled: SVR bit 8 is clear out of reset.
    b.poke(REG_LVT_LINT0, 0x33);
    assert_eq!(
        b.peek(REG_LVT_LINT0) & LVT_MASK,
        LVT_MASK,
        "the mask reads back set however it was written (SDM 10.4.7.2)"
    );
    b.drive_lint(0, Level::High);
    assert!(!b.intr.high(), "so nothing is delivered");
    b.enable();
    b.poke(REG_LVT_LINT0, 0x33);
    b.drive_lint(0, Level::Low);
    b.drive_lint(0, Level::High);
    assert!(b.intr.high(), "and enabling it makes the same pin work");
}

#[test]
fn an_interprocessor_interrupt_reaches_the_apic_it_names() {
    let bus = Arc::new(ApicBus::new());
    let zero = bench_on(&bus, 0, true);
    let one = bench_on(&bus, 1, false);
    one.enable();

    // Destination 1, fixed delivery, vector 0x51: the ICR's high half first,
    // because writing the low half is what sends (SDM Vol 3A 10.6.1).
    zero.poke(REG_ICR_HIGH, 1 << 24);
    zero.poke(REG_ICR_LOW, 0x51);

    assert!(one.intr.high(), "the destination took it");
    assert!(!zero.intr.high(), "and the sender did not");
    assert_eq!(one.ack(), IntAckResponse::Vector(0x51));
}

#[test]
fn the_shorthands_pick_out_the_sender_and_everyone_else() {
    let bus = Arc::new(ApicBus::new());
    let zero = bench_on(&bus, 0, true);
    let one = bench_on(&bus, 1, false);
    zero.enable();
    one.enable();

    zero.poke(REG_ICR_LOW, (Shorthand::SelfOnly.bits() << 18) | 0x61);
    assert!(zero.intr.high());
    assert!(!one.intr.high());
    assert_eq!(zero.ack(), IntAckResponse::Vector(0x61));
    zero.poke(REG_EOI, 0);

    zero.poke(REG_ICR_LOW, (Shorthand::AllButSelf.bits() << 18) | 0x62);
    assert!(!zero.intr.high());
    assert_eq!(one.ack(), IntAckResponse::Vector(0x62));
}

#[test]
fn a_logical_destination_in_the_flat_model_is_a_bitmap() {
    let bus = Arc::new(ApicBus::new());
    let zero = bench_on(&bus, 0, true);
    let one = bench_on(&bus, 1, false);
    for (b, ldr) in [(&zero, 0x01u32), (&one, 0x02)] {
        b.enable();
        b.poke(REG_DFR, 0xf << 28);
        b.poke(REG_LDR, ldr << 24);
    }
    // Bit 1 only: APIC 1.
    zero.poke(REG_ICR_HIGH, 0x02 << 24);
    zero.poke(REG_ICR_LOW, (1 << 11) | 0x71);
    assert!(!zero.intr.high());
    assert!(one.intr.high());

    // Both bits: a broadcast to the two of them.
    zero.poke(REG_ICR_HIGH, 0x03 << 24);
    zero.poke(REG_ICR_LOW, (1 << 11) | 0x72);
    assert!(zero.intr.high());
}

#[test]
fn lowest_priority_picks_the_processor_bidding_least() {
    let bus = Arc::new(ApicBus::new());
    let zero = bench_on(&bus, 0, true);
    let one = bench_on(&bus, 1, false);
    zero.enable();
    one.enable();
    // Processor 0 is busy at priority class 8, processor 1 is idle.
    zero.poke(REG_TPR, 0x80);
    zero.poke(REG_ICR_HIGH, 0xff << 24);
    zero.poke(REG_ICR_LOW, (u32::from(Delivery::LOWEST.0) << 8) | 0x73);
    assert!(one.intr.high(), "the idle one takes it");
    assert_eq!(zero.peek(REG_IRR + 3 * REG_STRIDE), 0);
}

#[test]
fn init_then_start_up_leaves_a_processor_with_a_page_to_start_at() {
    let bus = Arc::new(ApicBus::new());
    let bsp = bench_on(&bus, 0, true);
    let ap = bench_on(&bus, 1, false);
    ap.enable();
    ap.poke(REG_TPR, 0x50);

    // The MP specification's universal startup algorithm (B.4): an INIT
    // level assert, an INIT level de-assert, then a Start-Up naming the
    // page the processor begins executing at.
    bsp.poke(REG_ICR_HIGH, 1 << 24);
    let init = (u32::from(Delivery::INIT.0) << 8) | (1 << 14) | (1 << 15);
    bsp.poke(REG_ICR_LOW, init);
    assert!(ap.apic.waiting_for_startup(), "the AP is held at INIT");
    assert!(ap.apic.init_asserted());
    assert_eq!(ap.peek(REG_TPR), 0, "and its APIC came back reset");
    assert_eq!(ap.apic.id(), 1, "except for its ID (SDM 10.4.7.1)");

    bsp.poke(REG_ICR_LOW, init & !(1 << 14));
    assert!(!ap.apic.init_asserted(), "the de-assert drops the line");
    assert!(ap.apic.waiting_for_startup(), "but it is still waiting");

    // Start-Up: the vector is the page, so 0x08 means 0x8000.
    bsp.poke(REG_ICR_LOW, (u32::from(Delivery::STARTUP.0) << 8) | 0x08);
    assert!(!ap.apic.waiting_for_startup());
    assert_eq!(ap.apic.take_startup(), Some(0x08));
    assert_eq!(ap.apic.take_startup(), None, "and it is taken once");

    // The second Start-Up the algorithm always sends is ignored, because
    // the processor is no longer waiting for one.
    bsp.poke(REG_ICR_LOW, (u32::from(Delivery::STARTUP.0) << 8) | 0x08);
    assert_eq!(ap.apic.take_startup(), None);
}

#[test]
fn the_processor_takes_the_whole_sequence_through_its_controller() {
    // What a processor actually sees, and it is the same three messages as
    // the test above — asked for through `LocalController` rather than
    // through this device's own accessors, because that is the seam a core
    // is wired to.
    let bus = Arc::new(ApicBus::new());
    let bsp = bench_on(&bus, 0, true);
    let ap = bench_on(&bus, 1, false);
    let link = ap
        .apic
        .local_controller("intr")
        .expect("a local APIC is its processor's own controller");
    assert!(
        ap.apic.local_controller("lint0").is_none(),
        "and only on the pin that drives INTR"
    );
    assert_eq!(link.take_startup(), Startup::NONE, "nothing has happened");

    bsp.poke(REG_ICR_HIGH, 1 << 24);
    let init = (u32::from(Delivery::INIT.0) << 8) | (1 << 14) | (1 << 15);
    bsp.poke(REG_ICR_LOW, init);
    assert_eq!(
        link.take_startup(),
        Startup {
            init: true,
            held: true,
            page: None
        },
        "an INIT to run the sequence for, and the line still holding it"
    );
    assert_eq!(
        link.take_startup(),
        Startup {
            init: false,
            held: true,
            page: None
        },
        "the edge is reported once; the level is reported while it lasts"
    );

    bsp.poke(REG_ICR_LOW, init & !(1 << 14));
    assert_eq!(link.take_startup(), Startup::NONE, "the line dropped");

    bsp.poke(REG_ICR_LOW, (u32::from(Delivery::STARTUP.0) << 8) | 0x08);
    assert_eq!(
        link.take_startup(),
        Startup {
            init: false,
            held: false,
            page: Some(0x08)
        }
    );
    assert_eq!(link.take_startup(), Startup::NONE, "and taken once");
}

#[test]
fn a_processor_that_was_not_asking_sees_the_whole_sequence_at_once() {
    // The case `Startup`'s three separate fields exist for: an application
    // processor is not executing while the bootstrap processor sends all
    // three messages, so its first ask is also its last.
    let bus = Arc::new(ApicBus::new());
    let bsp = bench_on(&bus, 0, true);
    let ap = bench_on(&bus, 1, false);
    bsp.poke(REG_ICR_HIGH, 1 << 24);
    let init = (u32::from(Delivery::INIT.0) << 8) | (1 << 14) | (1 << 15);
    bsp.poke(REG_ICR_LOW, init);
    bsp.poke(REG_ICR_LOW, init & !(1 << 14));
    bsp.poke(REG_ICR_LOW, (u32::from(Delivery::STARTUP.0) << 8) | 0x08);

    let link = ap.apic.local_controller("intr").expect("its controller");
    assert_eq!(
        link.take_startup(),
        Startup {
            init: true,
            held: false,
            page: Some(0x08)
        }
    );
}

#[test]
fn a_reset_parks_an_application_processor_and_leaves_the_bootstrap_one_running() {
    // The MP initialization protocol at power-up (SDM Vol 3A 8.4.3): the
    // processor that loses it never fetches an instruction. This part is the
    // half of the pair that knows which one it is in front of.
    let bus = Arc::new(ApicBus::new());
    let bsp = bench_on(&bus, 0, true);
    let ap = bench_on(&bus, 1, false);
    bsp.apic.reset(ResetKind::Cold);
    ap.apic.reset(ResetKind::Cold);

    assert!(!bsp.apic.waiting_for_startup());
    assert_eq!(
        bsp.apic
            .local_controller("intr")
            .expect("its controller")
            .take_startup(),
        Startup::NONE,
        "the bootstrap processor is told nothing and runs the reset vector"
    );

    assert!(ap.apic.waiting_for_startup());
    let link = ap.apic.local_controller("intr").expect("its controller");
    assert_eq!(
        link.take_startup(),
        Startup {
            init: true,
            held: false,
            page: None
        },
        "an INIT with no line behind it: run the sequence and wait"
    );
    assert_eq!(link.take_startup(), Startup::NONE);
}

/// An APIC with a processor's notice handed to it and already taken, the
/// way a core that has asked once holds it.
fn watched(b: &Bench) -> Arc<Notice> {
    let notice = Arc::new(Notice::new());
    let link = b.apic.local_controller("intr").expect("offered on `intr`");
    assert!(link.watch(&notice), "a local APIC makes the promise");
    assert!(notice.take(), "and being listed is itself worth one ask");
    assert!(!notice.is_raised());
    notice
}

/// The three interrupt command register values of the MP specification's
/// startup algorithm, addressed by whatever `REG_ICR_HIGH` holds.
const ICR_INIT_ASSERT: u32 = ((Delivery::INIT.0 as u32) << 8) | (1 << 14) | (1 << 15);
const ICR_INIT_DEASSERT: u32 = ICR_INIT_ASSERT & !(1 << 14);
const ICR_STARTUP: u32 = ((Delivery::STARTUP.0 as u32) << 8) | 0x08;

#[test]
fn an_init_raises_the_processors_notice() {
    let bus = Arc::new(ApicBus::new());
    let bsp = bench_on(&bus, 0, true);
    let ap = bench_on(&bus, 1, false);
    let notice = watched(&ap);
    bsp.poke(REG_ICR_HIGH, 1 << 24);
    bsp.poke(REG_ICR_LOW, ICR_INIT_ASSERT);
    assert!(notice.take(), "an INIT accepted is something to ask about");
    let link = ap.apic.local_controller("intr").unwrap();
    assert_eq!(
        link.take_startup(),
        Startup {
            init: true,
            held: true,
            page: None
        }
    );
    assert!(!notice.is_raised(), "and being asked raises nothing");
}

#[test]
fn the_init_line_dropping_raises_the_processors_notice() {
    // The half a processor that only listened for *arrivals* would miss:
    // it is holding itself in reset on the level it was last told, and
    // nothing but another ask tells it the level has gone.
    let bus = Arc::new(ApicBus::new());
    let bsp = bench_on(&bus, 0, true);
    let ap = bench_on(&bus, 1, false);
    let notice = watched(&ap);
    let link = ap.apic.local_controller("intr").unwrap();
    bsp.poke(REG_ICR_HIGH, 1 << 24);
    bsp.poke(REG_ICR_LOW, ICR_INIT_ASSERT);
    assert!(notice.take());
    assert!(link.take_startup().held);
    bsp.poke(REG_ICR_LOW, ICR_INIT_DEASSERT);
    assert!(notice.take(), "the de-assert is a change too");
    assert_eq!(link.take_startup(), Startup::NONE);
}

#[test]
fn a_start_up_raises_the_processors_notice() {
    let bus = Arc::new(ApicBus::new());
    let bsp = bench_on(&bus, 0, true);
    let ap = bench_on(&bus, 1, false);
    let notice = watched(&ap);
    let link = ap.apic.local_controller("intr").unwrap();
    bsp.poke(REG_ICR_HIGH, 1 << 24);
    bsp.poke(REG_ICR_LOW, ICR_INIT_ASSERT);
    bsp.poke(REG_ICR_LOW, ICR_INIT_DEASSERT);
    assert!(notice.take());
    link.take_startup();
    bsp.poke(REG_ICR_LOW, ICR_STARTUP);
    assert!(
        notice.take(),
        "a Start-Up latched is something to ask about"
    );
    assert_eq!(
        link.take_startup(),
        Startup {
            init: false,
            held: false,
            page: Some(0x08)
        }
    );
    // The second Start-Up of the algorithm is ignored by an APIC that is
    // no longer waiting, changes no answer, and so need raise nothing.
    bsp.poke(REG_ICR_LOW, ICR_STARTUP);
    assert_eq!(link.take_startup(), Startup::NONE);
}

#[test]
fn a_reset_raises_the_processors_notice_on_either_kind_of_processor() {
    let bus = Arc::new(ApicBus::new());
    let bsp = bench_on(&bus, 0, true);
    let ap = bench_on(&bus, 1, false);
    // The application processor is parked by a reset, which it has to be
    // told about; the bootstrap one has an INIT line and a Start-Up latch
    // cleared by it, which it has to be told about as well.
    let parked = watched(&ap);
    ap.apic.reset(ResetKind::Cold);
    assert!(parked.take());
    assert!(
        ap.apic
            .local_controller("intr")
            .unwrap()
            .take_startup()
            .init
    );

    let running = watched(&bsp);
    let link = bsp.apic.local_controller("intr").unwrap();
    bsp.poke(REG_ICR_HIGH, 0);
    bsp.poke(REG_ICR_LOW, ICR_INIT_ASSERT);
    assert!(running.take());
    assert!(link.take_startup().held, "held by its own INIT");
    bsp.apic.reset(ResetKind::Cold);
    assert!(running.take(), "the reset dropped the line");
    assert_eq!(link.take_startup(), Startup::NONE);
}

#[test]
fn a_snapshot_load_raises_the_processors_notice() {
    // The notice is derived and is not in the chunk. What the processor
    // last heard was about the state the load has just replaced, so the
    // load is what says "ask again" -- here an APIC that was idle when its
    // processor last asked and comes back holding a Start-Up.
    let bus = Arc::new(ApicBus::new());
    let bsp = bench_on(&bus, 0, true);
    let saved = bench_on(&bus, 1, false);
    bsp.poke(REG_ICR_HIGH, 1 << 24);
    bsp.poke(REG_ICR_LOW, ICR_INIT_ASSERT);
    bsp.poke(REG_ICR_LOW, ICR_INIT_DEASSERT);
    bsp.poke(REG_ICR_LOW, ICR_STARTUP);
    let mut shape = MachineShape::new();
    shape.add_device("lapic", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("lapic", CLASS.name, CLASS.version).unwrap();
        saved.apic.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = bench_on(&Arc::new(ApicBus::new()), 1, true);
    let notice = watched(&restored);
    let link = restored.apic.local_controller("intr").unwrap();
    assert_eq!(link.take_startup(), Startup::NONE, "idle before the load");
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("lapic", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.apic.load(&mut chunk.reader()).unwrap();
    assert!(notice.take(), "the load re-derived it");
    assert_eq!(
        link.take_startup(),
        Startup {
            init: true,
            held: false,
            page: Some(0x08)
        }
    );
}

#[test]
fn an_ordinary_interrupt_leaves_the_notice_alone() {
    // What makes the notice worth having: the events a running guest
    // produces by the thousand reach the processor on its `INTR` and `NMI`
    // pins, which it reads for itself, and none of them is an INIT or a
    // Start-Up. A notice they raised would be asked about every time.
    let b = bench();
    b.enable();
    let notice = watched(&b);
    b.poke(REG_LVT_TIMER, u32::from(TIMER_VECTOR));
    b.poke(REG_TIMER_INIT, 10);
    b.apic.advance_to(100);
    assert!(b.intr.high(), "the timer interrupted");
    assert_eq!(b.ack(), IntAckResponse::Vector(u32::from(TIMER_VECTOR)));
    b.poke(REG_TPR, 0x20);
    b.poke(REG_EOI, 0);
    b.poke(REG_ICR_HIGH, 0);
    b.poke(REG_ICR_LOW, 0x41);
    b.poke(REG_ICR_LOW, u32::from(Delivery::NMI.0) << 8);
    b.poke(REG_LVT_LINT0, 0x39);
    b.drive_lint(0, Level::High);
    b.drive_lint(0, Level::Low);
    assert!(!notice.is_raised());
}

#[test]
fn a_processor_listed_twice_is_kept_once_and_freed_with_the_apic() {
    let b = bench();
    let notice = Arc::new(Notice::new());
    let link = b.apic.local_controller("intr").unwrap();
    assert!(link.watch(&notice));
    assert!(link.watch(&notice), "two nets, one processor");
    assert_eq!(Arc::strong_count(&notice), 2, "one reference, not two");
    // And the reference runs one way: the notice names nothing, so the
    // APIC going away is all it takes to give it back.
    drop(link);
    drop(b);
    assert_eq!(Arc::strong_count(&notice), 1);
}

#[test]
fn the_base_register_a_processor_reads_is_this_parts_own() {
    // `IA32_APIC_BASE` is reached by `RDMSR`, which is a *processor*
    // instruction naming state that lives here (SDM Vol 3A 10.4.3).
    let bench = bench_on(&Arc::new(ApicBus::new()), 0, true);
    let link = bench.apic.local_controller("intr").expect("its controller");
    assert_eq!(link.base_register(), bench.apic.apic_base());
    assert_eq!(
        link.base_register() & APIC_BASE_BSP,
        APIC_BASE_BSP,
        "and it says this is the bootstrap processor"
    );

    link.set_base_register(link.base_register() & !APIC_BASE_ENABLE);
    assert_eq!(bench.apic.apic_base() & APIC_BASE_ENABLE, 0);
    assert!(
        !bench.apic.regs.state.lock().hardware_enabled(),
        "and a hardware-disabled APIC is transparent"
    );
}

#[test]
fn a_snapshot_round_trips_the_whole_part() {
    let bus = Arc::new(ApicBus::new());
    let saved = bench_on(&bus, 3, false);
    saved.enable();
    saved.poke(REG_TPR, 0x20);
    saved.poke(REG_LDR, 0x08 << 24);
    saved.poke(REG_LVT_TIMER, TIMER_PERIODIC | u32::from(TIMER_VECTOR));
    saved.poke(REG_TIMER_DIV, 0b0001); // divide by 4
    saved.poke(REG_TIMER_INIT, 250);
    saved.poke(REG_LVT_LINT0, 0x39);
    saved.drive_lint(0, Level::High);
    saved.apic.advance_to(1_003);
    saved.ack();

    let mut shape = MachineShape::new();
    shape.add_device("lapic", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("lapic", CLASS.name, CLASS.version).unwrap();
        saved.apic.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = bench_on(&Arc::new(ApicBus::new()), 0, true);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("lapic", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.apic.load(&mut chunk.reader()).unwrap();

    // Copied out one at a time: two parts' state locks are both at
    // `LockRank::DEVICE`, and holding one while taking the other is the
    // rank violation `core::sync` exists to catch.
    let after = restored.apic.regs.state.lock().clone();
    let before = saved.apic.regs.state.lock().clone();
    assert_eq!(after, before, "every field came back");
    assert_eq!(
        restored.apic.tick(),
        1_003,
        "the position in its domain too"
    );
    assert_eq!(
        Device::next_event_tick(&restored.apic),
        Device::next_event_tick(&saved.apic),
        "so the scheduler is told the same next event"
    );

    // The bytes of a second save are the bytes of the first, which is the
    // state hash this rule is really about.
    let mut shape = MachineShape::new();
    shape.add_device("lapic", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("lapic", CLASS.name, CLASS.version).unwrap();
        restored.apic.save(&mut chunk).unwrap();
    }
    assert_eq!(w.to_vec().unwrap(), bytes);
}

#[test]
fn a_reset_stops_the_timer_and_drops_intr() {
    let b = bench();
    b.enable();
    b.poke(REG_LVT_TIMER, u32::from(TIMER_VECTOR));
    b.poke(REG_TIMER_DIV, 0b1011);
    b.poke(REG_TIMER_INIT, 3);
    b.apic.advance_to(3);
    assert!(b.intr.high());
    b.apic.reset(ResetKind::Cold);
    assert!(!b.intr.high());
    assert_eq!(Device::next_event_tick(&b.apic), None);
    assert_eq!(b.peek(REG_IRR + 2 * REG_STRIDE), 0);
}

// -----------------------------------------------------------------
// the architectural page
// -----------------------------------------------------------------

/// The requester ids two processors would be allocated. Arbitrary and
/// non-adjacent on purpose: nothing about the decode may depend on them
/// being 1 and 2, which is what a machine that declared the APICs first
/// would give them.
const CPU0: RequesterId = RequesterId(7);
const CPU1: RequesterId = RequesterId(9);

/// Two APICs on one bus with a window over them, each having claimed its
/// processor the way [`Instance::bind`] does.
fn windowed() -> (Arc<ApicBus>, ApicWindow, Bench, Bench) {
    let bus = Arc::new(ApicBus::new());
    let a = bench_on(&bus, 0, true);
    let b = bench_on(&bus, 1, false);
    assert!(bus.attach_local(CPU0, Arc::downgrade(&a.apic.regs) as Weak<dyn MemOps>));
    assert!(bus.attach_local(CPU1, Arc::downgrade(&b.apic.regs) as Weak<dyn MemOps>));
    let window = ApicWindow {
        bus: Arc::clone(&bus),
        fallback: Arc::clone(&a.apic.regs),
    };
    (bus, window, a, b)
}

/// A 32-bit read of `offset` through `window`, as `requester` would make it.
fn through(window: &ApicWindow, offset: u64, requester: RequesterId) -> u32 {
    let mut bytes = [0u8; 4];
    window
        .read(
            offset,
            &mut bytes,
            MemAttrs::DEFAULT.with_requester(requester),
        )
        .expect("the window answers");
    u32::from_le_bytes(bytes)
}

#[test]
fn one_page_gives_each_processor_its_own_apic() {
    let (_bus, window, _a, _b) = windowed();
    // The whole claim, in four lines: the same offset, two initiators, two
    // answers (SDM Vol 3A §10.4.6, the local APIC ID register).
    assert_eq!(through(&window, REG_ID, CPU0) >> 24, 0);
    assert_eq!(through(&window, REG_ID, CPU1) >> 24, 1);
}

#[test]
fn an_access_from_nothing_on_the_bus_reaches_the_apic_that_published_it() {
    let (_bus, window, _a, _b) = windowed();
    // A debugger, a DMA engine, a snapshot: none of them is a processor and
    // none of them has an APIC, so the page they see is the one the board
    // put the window on — the bootstrap processor's.
    assert_eq!(through(&window, REG_ID, RequesterId::ANONYMOUS) >> 24, 0);
    assert_eq!(through(&window, REG_ID, RequesterId(4242)) >> 24, 0);
}

#[test]
fn a_write_through_the_window_lands_on_the_writers_own_apic() {
    let (_bus, window, a, b) = windowed();
    // The task-priority register, because it is per-processor state a real
    // scheduler writes on every context switch (SDM Vol 3A §10.8.3.1) —
    // the write that was silently going to the wrong APIC.
    window
        .write(
            REG_TPR,
            &0x40u32.to_le_bytes(),
            MemAttrs::DEFAULT.with_requester(CPU1),
        )
        .expect("the window takes it");
    assert_eq!(through(&window, REG_TPR, CPU1), 0x40);
    assert_eq!(through(&window, REG_TPR, CPU0), 0);
    assert_eq!(b.apic.regs.state.lock().tpr, 0x40);
    assert_eq!(a.apic.regs.state.lock().tpr, 0);
}

#[test]
fn a_debug_access_keeps_its_attributes_through_the_window() {
    let (_bus, window, _a, _b) = windowed();
    // Passed through untouched, so the register block's own rules still
    // apply: a debug read is answered and a debug *write* is refused,
    // because there is no harmless write to an APIC (`ROADMAP.md` §15,
    // invariant 5).
    let mut bytes = [0u8; 4];
    window
        .read(REG_ID, &mut bytes, MemAttrs::DEBUG.with_requester(CPU1))
        .expect("a debug read is answered");
    assert_eq!(u32::from_le_bytes(bytes) >> 24, 1);
    assert!(
        window
            .write(
                REG_EOI,
                &0u32.to_le_bytes(),
                MemAttrs::DEBUG.with_requester(CPU1),
            )
            .is_err()
    );
}

#[test]
fn a_processor_cannot_have_two_local_apics() {
    let bus = Arc::new(ApicBus::new());
    let a = bench_on(&bus, 0, true);
    let b = bench_on(&bus, 1, false);
    assert!(bus.attach_local(CPU0, Arc::downgrade(&a.apic.regs) as Weak<dyn MemOps>));
    // Two `pc.lapic` objects naming one processor is a board that cannot
    // mean anything, and `bind` turns this into a configuration error
    // naming both rather than picking whichever bound first.
    assert!(!bus.attach_local(CPU0, Arc::downgrade(&b.apic.regs) as Weak<dyn MemOps>));
    assert_eq!(bus.local_count(), 1);
}

#[test]
fn asking_for_the_window_is_what_tells_the_bus_it_has_one() {
    let bus = Arc::new(ApicBus::new());
    let apic = LocalApic::with_bus(0, true, Arc::clone(&bus));
    assert!(!bus.has_window(), "nothing has asked for the aperture");
    assert!(apic.region("regs").is_some());
    assert!(
        !bus.has_window(),
        "the register page is not the architectural page"
    );
    // A `map` statement resolving `lapicN.window` is the only route to one,
    // and it happens before any device is bound — which is what lets
    // `bind` insist that every APIC on the bus knows its processor.
    assert!(apic.region(WINDOW_REGION).is_some());
    assert!(bus.has_window());
}
