use super::*;
use crate::core::device::ResetKind;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::{IntAckCycle, IntAckResponse, WireIdAllocator};
use crate::dev::pc::apic::LocalApic;

/// The vector the tests route their line to.
const VECTOR: u8 = 0x33;
/// Which input the tests use. Not zero, so an off-by-one in the index
/// arithmetic cannot pass by landing on the entry it started at.
const LINE: usize = 5;

/// An I/O APIC and one local APIC on the same bus, with every input driven.
struct Bench {
    io: IoApic,
    lapic: LocalApic,
    pins: Vec<Arc<dyn WireSink>>,
    src: WireId,
}

fn bench() -> Bench {
    let bus = Arc::new(ApicBus::new());
    let io = IoApic::with_bus(0, INPUTS, Arc::clone(&bus));
    let lapic = LocalApic::with_bus(0, true, Arc::clone(&bus));
    let ids = WireIdAllocator::new();
    let src = ids.alloc();
    let pins: Vec<Arc<dyn WireSink>> = (0..INPUTS)
        .map(|index| {
            io.sink(&format!("irq{index}"), &[src])
                .expect("every input exists")
                .sink
        })
        .collect();
    // What `realize` does for each of them. A unit test has no machine to
    // realize it, and nothing is delivered until both are on the bus.
    realize(&io);
    realize(&lapic);
    // The local APIC has to be software-enabled before it accepts anything
    // through its local vector table; the message inbox is open regardless,
    // which is what this test relies on.
    write_lapic(&lapic, 0x0f0, 0x1ff);
    Bench {
        io,
        lapic,
        pins,
        src,
    }
}

/// Run a device's `realize`, which is the only thing that puts it on the
/// APIC bus. A unit test has no machine to do it.
fn realize(device: &dyn Device) {
    let hosts = crate::core::hosts::HostObjects::new();
    let mut deferred = crate::core::device::Deferred::new();
    let mut ctx = crate::core::device::RealizeCtx::new(
        "test",
        crate::core::space::RequesterId::default(),
        &mut deferred,
        &hosts,
    );
    device.realize(&mut ctx).expect("realize cannot fail here");
    deferred.drain();
}

/// The `MemOps` behind a device's named region.
fn ops(device: &dyn Device, name: &str) -> Arc<dyn MemOps> {
    match device.region(name).expect("the region exists").kind() {
        crate::core::space::RegionKind::Io(ops) => Arc::clone(ops),
        _ => unreachable!("a register block is an I/O region"),
    }
}

fn write_lapic(lapic: &LocalApic, offset: u64, value: u32) {
    ops(lapic, "regs")
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a 32-bit aligned write is legal");
}

fn read_lapic(lapic: &LocalApic, offset: u64) -> u32 {
    let mut bytes = [0u8; 4];
    ops(lapic, "regs")
        .read(offset, &mut bytes, MemAttrs::DEFAULT)
        .expect("a 32-bit aligned read is legal");
    u32::from_le_bytes(bytes)
}

impl Bench {
    /// Write one indirect register, the way a driver does: index, then
    /// data.
    fn write_indirect(&self, index: u8, value: u32) {
        self.poke(IOREGSEL, u32::from(index));
        self.poke(IOWIN, value);
    }

    fn read_indirect(&self, index: u8) -> u32 {
        self.poke(IOREGSEL, u32::from(index));
        self.peek(IOWIN)
    }

    fn poke(&self, offset: u64, value: u32) {
        self.io
            .regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a 32-bit aligned write is legal");
    }

    fn peek(&self, offset: u64) -> u32 {
        let mut bytes = [0u8; 4];
        self.io
            .regs
            .read(offset, &mut bytes, MemAttrs::DEFAULT)
            .expect("a 32-bit aligned read is legal");
        u32::from_le_bytes(bytes)
    }

    /// Program one redirection entry, low half then high half.
    fn program(&self, line: usize, low: u32, dest: u8) {
        self.write_indirect(IDX_REDIR + 2 * line as u8 + 1, u32::from(dest) << 24);
        self.write_indirect(IDX_REDIR + 2 * line as u8, low);
    }

    fn drive(&self, line: usize, level: Level) {
        self.pins[line].set_level(self.src, line as u32, level);
    }

    /// The local APIC's request register bit for `vector`.
    fn requested(&self, vector: u8) -> bool {
        let word = read_lapic(&self.lapic, 0x200 + 0x10 * u64::from(vector >> 5));
        word & (1 << (vector & 31)) != 0
    }

    fn ack(&self) -> IntAckResponse {
        self.lapic
            .int_ack("intr")
            .expect("a local APIC answers the acknowledge")
            .acknowledge(IntAckCycle::vector_only())
    }

    fn eoi(&self) {
        write_lapic(&self.lapic, 0x0b0, 0);
    }
}

#[test]
fn the_version_register_says_how_many_inputs_there_are() {
    let b = bench();
    let version = b.read_indirect(IDX_VERSION);
    assert_eq!(version & 0xff, VERSION, "an 82093AA");
    assert_eq!(
        (version >> 16) & 0xff,
        INPUTS as u32 - 1,
        "twenty-four inputs, reported as the highest entry"
    );
}

#[test]
fn the_identification_register_keeps_four_bits() {
    let b = bench();
    b.write_indirect(IDX_ID, 0xff << 24);
    assert_eq!(
        b.read_indirect(IDX_ID) >> 24,
        0x0f,
        "the 82093AA carries the ID in bits 27:24 (datasheet 3.2.1)"
    );
}

#[test]
fn every_entry_comes_out_of_reset_masked() {
    let b = bench();
    for line in 0..INPUTS {
        assert_eq!(
            b.read_indirect(IDX_REDIR + 2 * line as u8) & (ENTRY_MASK as u32),
            ENTRY_MASK as u32,
            "entry {line}"
        );
    }
    b.drive(LINE, Level::High);
    assert!(!b.requested(VECTOR), "so nothing gets through");
}

#[test]
fn an_edge_entry_sends_once_per_rising_edge() {
    let b = bench();
    b.program(LINE, u32::from(VECTOR), 0);
    b.drive(LINE, Level::High);
    assert!(b.requested(VECTOR), "the edge became a message");
    assert_eq!(b.ack(), IntAckResponse::Vector(u32::from(VECTOR)));
    assert!(!b.requested(VECTOR));

    // Still high, and that is not another edge.
    b.eoi();
    assert!(
        !b.requested(VECTOR),
        "a level that never fell sends nothing"
    );

    b.drive(LINE, Level::Low);
    b.drive(LINE, Level::High);
    assert!(b.requested(VECTOR), "and a fresh edge does");
}

#[test]
fn a_level_entry_holds_its_remote_irr_until_the_end_of_interrupt() {
    let b = bench();
    b.program(LINE, (ENTRY_LEVEL as u32) | u32::from(VECTOR), 0);
    b.drive(LINE, Level::High);
    assert!(b.requested(VECTOR));
    assert_eq!(
        b.io.entry(LINE).unwrap() & ENTRY_REMOTE_IRR,
        ENTRY_REMOTE_IRR,
        "the entry latched that it had sent"
    );

    // The processor takes it. The line is still asserted, and the entry
    // must not flood: remote IRR is what stops it.
    assert_eq!(b.ack(), IntAckResponse::Vector(u32::from(VECTOR)));
    assert!(!b.requested(VECTOR));

    // The end-of-interrupt is broadcast to this part, which drops remote
    // IRR and, the line still being asserted, sends again. That is a shared
    // level-triggered interrupt working.
    b.eoi();
    assert!(
        b.requested(VECTOR),
        "still asserting, so it interrupts again"
    );
    assert_eq!(
        b.io.entry(LINE).unwrap() & ENTRY_REMOTE_IRR,
        ENTRY_REMOTE_IRR
    );

    // Once the device stops asserting, the next end-of-interrupt is the
    // last of it.
    assert_eq!(b.ack(), IntAckResponse::Vector(u32::from(VECTOR)));
    b.drive(LINE, Level::Low);
    b.eoi();
    assert!(!b.requested(VECTOR));
    assert_eq!(b.io.entry(LINE).unwrap() & ENTRY_REMOTE_IRR, 0);
}

#[test]
fn unmasking_a_level_entry_whose_line_is_already_high_delivers() {
    // The wire contract: the condition was true the whole time, and nothing
    // else will ever announce it (`ROADMAP.md` 4.3).
    let b = bench();
    b.program(
        LINE,
        (ENTRY_MASK as u32) | (ENTRY_LEVEL as u32) | u32::from(VECTOR),
        0,
    );
    b.drive(LINE, Level::High);
    assert!(!b.requested(VECTOR), "masked, so nothing yet");
    b.write_indirect(
        IDX_REDIR + 2 * LINE as u8,
        (ENTRY_LEVEL as u32) | u32::from(VECTOR),
    );
    assert!(b.requested(VECTOR), "and unmasking delivers it");
}

#[test]
fn unmasking_an_edge_entry_whose_line_is_already_high_does_not() {
    // The other half of the same contract: an edge is an event, and the
    // event is over. Inventing one here is the bug this asserts against.
    let b = bench();
    b.program(LINE, (ENTRY_MASK as u32) | u32::from(VECTOR), 0);
    b.drive(LINE, Level::High);
    b.write_indirect(IDX_REDIR + 2 * LINE as u8, u32::from(VECTOR));
    assert!(!b.requested(VECTOR));
}

#[test]
fn an_active_low_entry_still_reads_its_net_as_an_assertion() {
    // This test used to assert the opposite, and asserting the opposite is
    // what stopped `machines/q35-linux.machine` booting: a
    // `core::wire` net carries an assertion rather than a voltage, and
    // exclusive-oring the polarity bit into it makes an idle input read as
    // asserted. See `ENTRY_ACTIVE_LOW`.
    //
    // A PCI interrupt is the case that matters, because PCI Local Bus 3.0
    // §2.2.6 makes `INTx#` level-sensitive and active low and a kernel
    // therefore programs every one of them this way.
    let b = bench();
    b.program(
        LINE,
        (ENTRY_ACTIVE_LOW as u32) | (ENTRY_LEVEL as u32) | u32::from(VECTOR),
        0,
    );
    assert!(
        !b.requested(VECTOR),
        "an unmasked level entry over an idle net must interrupt nobody"
    );
    assert_eq!(
        b.io.entry(LINE).unwrap() & ENTRY_ACTIVE_LOW,
        ENTRY_ACTIVE_LOW,
        "and the bit the guest wrote still reads back"
    );

    // And the device asserting is what delivers it, once.
    b.drive(LINE, Level::High);
    assert!(b.requested(VECTOR));
    assert_eq!(b.ack(), IntAckResponse::Vector(u32::from(VECTOR)));
    b.drive(LINE, Level::Low);
    b.eoi();
    assert!(!b.requested(VECTOR), "and a quiet device does not repeat");
    assert_eq!(b.io.entry(LINE).unwrap() & ENTRY_REMOTE_IRR, 0);
}

/// The whole lifecycle, at the moment a driver unmasks a level-triggered
/// entry for a line its device may already be holding — which is what
/// `irq_startup()` does and where the `q35-linux` board stopped.
///
/// Every transition the 82093AA datasheet §3.2.4 names, in order: masked
/// and asserted delivers nothing; the unmask delivers exactly one message
/// and latches remote IRR; the acknowledge moves it into the local APIC's
/// in-service register without the entry sending again; the
/// end-of-interrupt clears remote IRR and, the line still being held,
/// sends once more; and the device letting go is what finally ends it. The
/// count is the point — a level entry that re-sent on anything but an
/// end-of-interrupt would be an interrupt storm, and a processor in one
/// never retires another instruction.
#[test]
fn an_active_low_level_entry_delivers_once_per_end_of_interrupt_and_no_more() {
    let low = (ENTRY_ACTIVE_LOW as u32) | (ENTRY_LEVEL as u32) | u32::from(VECTOR);
    let b = bench();
    b.program(LINE, (ENTRY_MASK as u32) | low, 0);

    // The device asserts while the entry is still masked, which is the
    // ordering a shared PCI interrupt makes ordinary.
    b.drive(LINE, Level::High);
    assert!(!b.requested(VECTOR), "masked");
    assert_eq!(b.io.entry(LINE).unwrap() & ENTRY_REMOTE_IRR, 0);

    // `irq_startup()`.
    b.write_indirect(IDX_REDIR + 2 * LINE as u8, low);
    assert!(b.requested(VECTOR), "the condition was true the whole time");
    assert_eq!(
        b.io.entry(LINE).unwrap() & ENTRY_REMOTE_IRR,
        ENTRY_REMOTE_IRR
    );

    // Three round trips with the device still holding the line: one
    // interrupt each, and never two.
    for round in 0..3 {
        assert_eq!(
            b.ack(),
            IntAckResponse::Vector(u32::from(VECTOR)),
            "round {round}"
        );
        assert!(!b.requested(VECTOR), "round {round}: not while in service");
        b.eoi();
        assert!(b.requested(VECTOR), "round {round}: still asserting");
    }

    // The driver quiets the device, then ends the interrupt: the order a
    // level-triggered handler has to use.
    assert_eq!(b.ack(), IntAckResponse::Vector(u32::from(VECTOR)));
    b.drive(LINE, Level::Low);
    b.eoi();
    assert!(!b.requested(VECTOR));
    assert_eq!(b.io.entry(LINE).unwrap() & ENTRY_REMOTE_IRR, 0);
}

#[test]
fn a_message_reaches_the_local_apic_the_destination_field_names() {
    let bus = Arc::new(ApicBus::new());
    let io = IoApic::with_bus(0, INPUTS, Arc::clone(&bus));
    let zero = LocalApic::with_bus(0, true, Arc::clone(&bus));
    let one = LocalApic::with_bus(1, false, Arc::clone(&bus));
    realize(&io);
    realize(&zero);
    realize(&one);
    write_lapic(&zero, 0x0f0, 0x1ff);
    write_lapic(&one, 0x0f0, 0x1ff);

    let ids = WireIdAllocator::new();
    let src = ids.alloc();
    let pin = io.sink("irq1", &[src]).unwrap().sink;

    // Written the long way, since the helper lives on `Bench`.
    for (index, value) in [
        (IDX_REDIR + 3, 1u32 << 24),
        (IDX_REDIR + 2, u32::from(VECTOR)),
    ] {
        io.regs
            .write(IOREGSEL, &u32::from(index).to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
        io.regs
            .write(IOWIN, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }
    pin.set_level(src, 1, Level::High);

    let word = read_lapic(&one, 0x200 + 0x10 * u64::from(VECTOR >> 5));
    assert_ne!(word & (1 << (VECTOR & 31)), 0, "APIC 1 has it");
    let word = read_lapic(&zero, 0x200 + 0x10 * u64::from(VECTOR >> 5));
    assert_eq!(word & (1 << (VECTOR & 31)), 0, "and APIC 0 does not");
}

#[test]
fn a_debug_write_is_refused_and_a_debug_read_is_harmless() {
    let b = bench();
    b.write_indirect(IDX_VERSION, 0);
    // The index register is half of a protocol the guest is in the middle
    // of; a debugger that moved it would break the next write.
    assert!(
        b.io.regs
            .write(IOREGSEL, &0u32.to_le_bytes(), MemAttrs::DEBUG)
            .is_err()
    );
    let mut bytes = [0u8; 4];
    b.io.regs
        .read(IOWIN, &mut bytes, MemAttrs::DEBUG)
        .expect("but reading the window is free");
    assert_eq!(u32::from_le_bytes(bytes) & 0xff, VERSION);
    assert_eq!(
        b.peek(IOREGSEL),
        u32::from(IDX_VERSION),
        "and moved nothing"
    );
}

#[test]
fn the_window_decodes_two_registers_and_nothing_between_them() {
    let b = bench();
    let mut bytes = [0u8; 4];
    assert!(b.io.regs.read(0x04, &mut bytes, MemAttrs::DEFAULT).is_err());
    assert!(b.io.regs.read(0x18, &mut bytes, MemAttrs::DEFAULT).is_err());
}

#[test]
fn a_snapshot_round_trips_the_whole_part() {
    let saved = bench();
    saved.program(LINE, (ENTRY_LEVEL as u32) | u32::from(VECTOR), 2);
    saved.program(9, u32::from(VECTOR) + 1, 0);
    saved.drive(LINE, Level::High);
    saved.write_indirect(IDX_ID, 0x0e << 24);
    saved.poke(IOREGSEL, u32::from(IDX_REDIR + 4));

    let mut shape = MachineShape::new();
    shape.add_device("ioapic", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("ioapic", CLASS.name, CLASS.version).unwrap();
        saved.io.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = bench();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("ioapic", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    restored.io.load(&mut chunk.reader()).unwrap();

    // Copied out one at a time: two parts' state locks are both at
    // `LockRank::DEVICE`.
    let after = restored.io.regs.state.lock().clone();
    let before = saved.io.regs.state.lock().clone();
    assert_eq!(after, before, "every field came back");
    assert!(
        !restored.requested(VECTOR),
        "and the interrupt already sent was not sent again"
    );

    let mut shape = MachineShape::new();
    shape.add_device("ioapic", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("ioapic", CLASS.name, CLASS.version).unwrap();
        restored.io.save(&mut chunk).unwrap();
    }
    assert_eq!(w.to_vec().unwrap(), bytes);
}

#[test]
fn a_reset_masks_every_entry_again() {
    let b = bench();
    b.program(LINE, u32::from(VECTOR), 0);
    b.io.reset(ResetKind::Cold);
    assert_eq!(b.io.entry(LINE).unwrap(), ENTRY_MASK);
    b.drive(LINE, Level::High);
    assert!(!b.requested(VECTOR));
}
