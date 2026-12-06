use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::{Wire, WireIdAllocator};
use core::sync::atomic::{AtomicU32, Ordering};

/// A pin that remembers the last level it was told.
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
        self.level.load(Ordering::Relaxed) == 1
    }
}

/// An 8259A that answers one vector, so an acknowledge that arrives is
/// distinguishable from one that was dropped.
#[derive(Debug)]
struct Stub8259(u32);

impl IntAck for Stub8259 {
    fn acknowledge(&self, _cycle: IntAckCycle) -> IntAckResponse {
        IntAckResponse::Vector(self.0)
    }
}

/// The device with both outputs probed and the input pin wired, plus the
/// id the imaginary 8259A drives that pin with.
struct Wired {
    imcr: Imcr,
    intr: Arc<Probe>,
    lint0: Arc<Probe>,
    pin: Arc<dyn WireSink>,
    src: WireId,
}

fn wired() -> Wired {
    let imcr = Imcr::build();
    let ids = WireIdAllocator::new();
    let mut probes = Vec::new();
    for port in ["intr", "lint0"] {
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        Device::connect(&imcr, port, WireSource::new(wire, id)).expect("both outputs exist");
        // What `Machine::sweep` does after realize (§4.3).
        Device::announce(&imcr, port);
        probes.push(probe);
    }
    let src = ids.alloc();
    let pin = Device::sink(&imcr, "int", &[src]).expect("the input pin exists");
    let lint0 = probes.pop().expect("two");
    let intr = probes.pop().expect("two");
    Wired {
        imcr,
        intr,
        lint0,
        pin: pin.sink,
        src,
    }
}

impl Wired {
    /// Drive the input pin, as the master 8259A would.
    fn drive_int(&self, level: Level) {
        self.pin.set_level(self.src, LINE_INT, level);
    }
}

fn read(imcr: &Imcr, offset: u64) -> u8 {
    let mut byte = [0u8; 1];
    Ports(Arc::clone(&imcr.regs))
        .read(offset, &mut byte, MemAttrs::DEFAULT)
        .expect("a byte read is legal");
    byte[0]
}

fn write(imcr: &Imcr, offset: u64, value: u8) {
    Ports(Arc::clone(&imcr.regs))
        .write(offset, &[value], MemAttrs::DEFAULT)
        .expect("a byte write is legal");
}

/// Select the IMCR and write it, the way §3.6.2.1 says to.
fn set_imcr(imcr: &Imcr, value: u8) {
    write(imcr, 0, IMCR_INDEX);
    write(imcr, 1, value);
}

#[test]
fn the_power_on_default_is_pic_mode() {
    let w = wired();
    assert!(!w.imcr.via_apic(), "MP spec 3.6.2.1: the default is zero");
    w.drive_int(Level::High);
    assert!(w.intr.high(), "the 8259A reaches the processor directly");
    assert!(!w.lint0.high(), "and the APIC is bypassed");
}

#[test]
fn writing_one_moves_the_line_to_the_apic_and_writing_zero_moves_it_back() {
    let w = wired();
    w.drive_int(Level::High);

    set_imcr(&w.imcr, 0x01);
    assert!(w.imcr.via_apic());
    assert!(!w.intr.high(), "the direct path is released");
    assert!(w.lint0.high(), "and LINT0 picks the pending interrupt up");

    set_imcr(&w.imcr, 0x00);
    assert!(w.intr.high(), "and back, with the interrupt still pending");
    assert!(!w.lint0.high());
}

#[test]
fn the_register_answers_only_when_it_is_selected() {
    let w = wired();
    set_imcr(&w.imcr, 0x01);
    write(&w.imcr, 0, IMCR_INDEX);
    assert_eq!(read(&w.imcr, 1), 0x01);
    assert_eq!(read(&w.imcr, 0), IMCR_INDEX, "the index reads back");

    // Any other index selects nothing at all: the data port answers ones
    // and a write to it changes nothing.
    write(&w.imcr, 0, 0x71);
    assert_eq!(read(&w.imcr, 1), 0xff);
    write(&w.imcr, 1, 0x00);
    assert!(
        w.imcr.via_apic(),
        "a write to an unselected register moved the mode"
    );
}

#[test]
fn only_bit_zero_of_the_register_exists() {
    let w = wired();
    set_imcr(&w.imcr, 0xfe);
    assert!(
        !w.imcr.via_apic(),
        "bit 0 clear is PIC mode whatever else is set"
    );
    write(&w.imcr, 0, IMCR_INDEX);
    assert_eq!(read(&w.imcr, 1), 0x00, "and the rest did not latch");
}

#[test]
fn the_acknowledge_reaches_the_8259a_through_whichever_output_is_selected() {
    let w = wired();
    let pic: Arc<dyn IntAck> = Arc::new(Stub8259(0x08));
    Device::attach_int_ack(&w.imcr, "int", Arc::downgrade(&pic));
    let intr = Device::int_ack(&w.imcr, "intr").expect("the direct path vectors");
    let lint0 = Device::int_ack(&w.imcr, "lint0").expect("the APIC path vectors");

    // The 8259A is driving its `INT` pin, which is what makes the cycle
    // below this device's to answer. With the pin low neither path answers
    // at all, whatever the register says — see
    // [`an_idle_8259a_answers_no_acknowledge_in_either_mode`].
    w.drive_int(Level::High);

    // PIC mode: the direct path carries the vector and the APIC path
    // declines, so a local APIC sharing the processor's `INTR` net cannot
    // answer a cycle this device is the one driving.
    assert_eq!(
        intr.acknowledge(IntAckCycle::vector_only()),
        IntAckResponse::Vector(0x08)
    );
    assert_eq!(
        lint0.acknowledge(IntAckCycle::vector_only()),
        IntAckResponse::Declined
    );

    set_imcr(&w.imcr, 0x01);
    assert_eq!(
        intr.acknowledge(IntAckCycle::vector_only()),
        IntAckResponse::Declined,
        "in APIC mode this device is not driving the processor's pin"
    );
    assert_eq!(
        lint0.acknowledge(IntAckCycle::vector_only()),
        IntAckResponse::Vector(0x08)
    );

    assert!(
        Device::int_ack(&w.imcr, "int").is_none(),
        "an input pin offers nothing"
    );
}

/// An acknowledge that arrives while the 8259A is idle is not this device's
/// to answer, in **either** mode.
///
/// The other half of the gate above, and the half a board notices. On the
/// hardware §3.6.2.1's PIC mode bypasses the APIC outright, so the local
/// APIC's `INTR` cannot be asserted while the direct path is selected and
/// the question never comes up. rsemu's PC boards wire both drivers onto one
/// `INTR` net, so it comes up constantly: a 64-bit operating system never
/// writes this register — Linux's `imcr_pic_to_apic` is `CONFIG_X86_32`
/// only, and the MP specification's `IMCRP` flag exists because a board may
/// have no IMCR at all — and every interrupt it routes through an I/O APIC
/// therefore arrives with the board still in PIC mode.
///
/// Answering those cycles from the 8259A hands the processor the spurious
/// `IR7` of a controller with nothing pending, and the interrupt the local
/// APIC actually had is lost. That is one defect with two faces: a kernel
/// that routes its 8254 through an I/O APIC prints `MP-BIOS bug: 8254 timer
/// not connected to IO-APIC`, and a kernel that uses the local APIC's own
/// timer stops dead the moment it switches its tick over to it.
#[test]
fn an_idle_8259a_answers_no_acknowledge_in_either_mode() {
    let w = wired();
    let pic: Arc<dyn IntAck> = Arc::new(Stub8259(0x08));
    Device::attach_int_ack(&w.imcr, "int", Arc::downgrade(&pic));
    let intr = Device::int_ack(&w.imcr, "intr").expect("the direct path vectors");
    let lint0 = Device::int_ack(&w.imcr, "lint0").expect("the APIC path vectors");

    // PIC mode, the pin low: this device is the selected route and is
    // routing nothing, so it declines and whoever else is on the net gets
    // asked.
    assert!(!w.imcr.via_apic(), "the power-on default");
    assert_eq!(
        intr.acknowledge(IntAckCycle::vector_only()),
        IntAckResponse::Declined,
        "the 8259A is not asserting, so this cycle is not its to answer"
    );
    assert_eq!(
        lint0.acknowledge(IntAckCycle::vector_only()),
        IntAckResponse::Declined
    );

    // The same in APIC mode, where the far end is a local APIC's `LINT0`.
    set_imcr(&w.imcr, 0x01);
    assert_eq!(
        lint0.acknowledge(IntAckCycle::vector_only()),
        IntAckResponse::Declined
    );

    // And the moment the 8259A does assert, the selected path answers
    // again — the gate is the pin, not a latch that has to be cleared.
    w.drive_int(Level::High);
    assert_eq!(
        lint0.acknowledge(IntAckCycle::vector_only()),
        IntAckResponse::Vector(0x08)
    );
    w.drive_int(Level::Low);
    assert_eq!(
        lint0.acknowledge(IntAckCycle::vector_only()),
        IntAckResponse::Declined
    );
}

#[test]
fn a_debug_write_cannot_move_the_interrupt_path() {
    let w = wired();
    let ops = Ports(Arc::clone(&w.imcr.regs));
    assert!(ops.write(0, &[IMCR_INDEX], MemAttrs::DEBUG).is_err());
    assert!(ops.write(1, &[0x01], MemAttrs::DEBUG).is_err());
    assert!(!w.imcr.via_apic(), "and nothing moved");
    // A debug *read* is the same read, because neither port has a side
    // effect: the index latch only moves on a write.
    let mut byte = [0u8; 1];
    ops.read(0, &mut byte, MemAttrs::DEBUG).expect("legal");
    assert_eq!(byte[0], 0x00, "nothing has been selected");
}

#[test]
fn a_reset_returns_to_pic_mode_without_forgetting_the_pending_interrupt() {
    let w = wired();
    set_imcr(&w.imcr, 0x01);
    w.drive_int(Level::High);
    assert!(w.lint0.high());

    Device::reset(&w.imcr, ResetKind::Warm);
    assert!(
        !w.imcr.via_apic(),
        "a warm reset is a power-on for this latch"
    );
    assert!(
        w.intr.high(),
        "and the pending interrupt found the new path"
    );
    assert!(!w.lint0.high());
}

#[test]
fn an_access_that_is_not_a_single_byte_is_refused() {
    let w = wired();
    let ops = Ports(Arc::clone(&w.imcr.regs));
    let mut two = [0u8; 2];
    assert!(ops.read(0, &mut two, MemAttrs::DEFAULT).is_err());
    assert!(ops.write(0, &[0, 0], MemAttrs::DEFAULT).is_err());
}

#[test]
fn a_pin_this_device_does_not_drive_is_a_configuration_error() {
    let imcr = Imcr::build();
    let id = WireIdAllocator::new().alloc();
    let wire = Wire::builder().source(id).build_shared();
    assert!(Device::connect(&imcr, "nmi", WireSource::new(wire, id)).is_err());
    assert!(Device::sink(&imcr, "nmi", &[]).is_none());
    assert!(Device::region(&imcr, "nmi").is_none());
    assert!(Device::region(&imcr, "regs").is_some());
}

#[test]
fn a_snapshot_round_trips_every_bit_of_architectural_state() {
    let w = wired();
    write(&w.imcr, 0, 0x71);
    set_imcr(&w.imcr, 0x01);
    w.drive_int(Level::High);

    let image = |dev: &Imcr| {
        let mut shape = MachineShape::new();
        shape.add_device("imcr", CLASS.name).unwrap();
        let mut out = StateWriter::new(shape);
        {
            let mut chunk = out.chunk("imcr", CLASS.name, CLASS.version).unwrap();
            Device::save(dev, &mut chunk).unwrap();
        }
        out.to_vec().unwrap()
    };

    let first = image(&w.imcr);
    let r = wired();
    let reader = StateReader::new(&first).unwrap();
    let chunk = reader
        .load("imcr", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    Device::load(&r.imcr, &mut chunk.reader()).unwrap();

    assert_eq!(image(&r.imcr), first, "the two images are identical");
    assert!(r.imcr.via_apic(), "the mode came back");
    assert!(r.lint0.high(), "and so did the interrupt it was routing");
    assert!(!r.intr.high());
}

#[test]
fn properties_are_checked_rather_than_ignored() {
    assert!(Imcr::new(&Props::new()).is_ok());
    assert!(Imcr::new(&Props::new().with("mode", "apic")).is_err());
}
