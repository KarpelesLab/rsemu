use super::*;
use crate::bus::pci::{ConfigSpace, PciFunction, config};
use crate::core::sync::{LockRank, Mutex};

/// A function that answers with a fixed vendor and device id.
#[derive(Debug)]
struct Stub(Mutex<ConfigSpace>);

impl Stub {
    fn new(vendor: u16, device: u16) -> Arc<Stub> {
        let mut c = ConfigSpace::new();
        c.hardwire(config::VENDOR_ID, u32::from(vendor), 2);
        c.hardwire(config::DEVICE_ID, u32::from(device), 2);
        c.allow(config::COMMAND, 2);
        Arc::new(Stub(Mutex::with_rank(LockRank::DEVICE, c)))
    }
}

impl PciFunction for Stub {
    fn config_read(&self, offset: u16, dst: &mut [u8], _attrs: MemAttrs) {
        self.0.lock().read(offset, dst);
    }
    fn config_write(&self, offset: u16, src: &[u8], _attrs: MemAttrs) {
        self.0.lock().write(offset, src);
    }
}

fn fabric() -> (Arc<PciBus>, Ecam) {
    let bus = Arc::new(PciBus::new());
    let ecam = Ecam::new(&bus);
    (bus, ecam)
}

#[test]
fn a_window_onto_a_fabric_that_has_gone_reads_as_ones() {
    let ecam = {
        let bus = Arc::new(PciBus::new());
        bus.attach(Bdf::default(), Stub::new(0x8086, 0x29b0))
            .expect("empty");
        Ecam::new(&bus)
    };
    assert!(ecam.bus().is_none(), "the fabric was dropped");
    let mut id = [0u8; 4];
    ecam.read(0, &mut id, MemAttrs::DEFAULT).expect("ok");
    assert_eq!(u32::from_le_bytes(id), 0xffff_ffff);
    // And a write is dropped rather than faulting: an unclaimed cycle is
    // not an error.
    ecam.write(0x04, &[0x07, 0x00], MemAttrs::DEFAULT)
        .expect("ok");
}

#[test]
fn the_address_is_the_address() {
    // §5.1.16's arithmetic, read backwards.
    assert_eq!(Ecam::split(0).0, Bdf::default());
    assert_eq!(
        Ecam::split(BUS_STRIDE * 3 + DEVICE_STRIDE * 31 + FUNCTION_STRIDE * 7 + 0x24),
        (
            Bdf {
                bus: 3,
                device: 31,
                function: 7
            },
            0x24
        )
    );
}

#[test]
fn a_function_answers_where_the_formula_puts_it() {
    let (bus, ecam) = fabric();
    let at = Bdf::new(0, 31, 0).expect("a legal address");
    bus.attach(at, Stub::new(0x8086, 0x2918)).expect("empty");
    let base = DEVICE_STRIDE * 31;
    let mut id = [0u8; 4];
    ecam.read(base, &mut id, MemAttrs::DEFAULT).expect("ok");
    assert_eq!(u32::from_le_bytes(id), 0x2918_8086);
    // And a byte read of the header type, because firmware does that.
    let mut byte = [0u8; 1];
    ecam.read(base + 0x0e, &mut byte, MemAttrs::DEFAULT)
        .expect("ok");
    assert_eq!(byte[0], 0);
}

#[test]
fn an_empty_address_master_aborts_and_reads_as_ones() {
    let (_bus, ecam) = fabric();
    let mut id = [0u8; 4];
    ecam.read(DEVICE_STRIDE * 5, &mut id, MemAttrs::DEFAULT)
        .expect("ok");
    assert_eq!(u32::from_le_bytes(id), 0xffff_ffff);
}

#[test]
fn extended_space_is_zero_not_ones() {
    let (bus, ecam) = fabric();
    bus.attach(Bdf::default(), Stub::new(0x8086, 0x29b0))
        .expect("empty");
    let mut header = [0u8; 4];
    ecam.read(0x100, &mut header, MemAttrs::DEFAULT)
        .expect("ok");
    assert_eq!(
        u32::from_le_bytes(header),
        0,
        "an all-zero extended capability header terminates the list"
    );
    // Even at an address nothing answers: the master abort belongs to the
    // 256-byte header, and above it the answer is the function's own
    // unimplemented registers either way.
    ecam.read(DEVICE_STRIDE * 9 + 0x800, &mut header, MemAttrs::DEFAULT)
        .expect("ok");
    assert_eq!(u32::from_le_bytes(header), 0);
}

#[test]
fn a_write_reaches_the_function_and_a_debug_write_does_not() {
    let (bus, ecam) = fabric();
    let stub = Stub::new(0x8086, 0x29b0);
    bus.attach(Bdf::default(), Arc::clone(&stub) as Arc<dyn PciFunction>)
        .expect("empty");
    ecam.write(u64::from(config::COMMAND), &[0x07, 0x00], MemAttrs::DEFAULT)
        .expect("ok");
    let mut cmd = [0u8; 2];
    ecam.read(u64::from(config::COMMAND), &mut cmd, MemAttrs::DEFAULT)
        .expect("ok");
    assert_eq!(u16::from_le_bytes(cmd), 0x0007);

    let debug = MemAttrs {
        debug: true,
        ..MemAttrs::DEFAULT
    };
    assert!(
        ecam.write(u64::from(config::COMMAND), &[0x00, 0x00], debug)
            .is_err()
    );
    ecam.read(u64::from(config::COMMAND), &mut cmd, MemAttrs::DEFAULT)
        .expect("ok");
    assert_eq!(u16::from_le_bytes(cmd), 0x0007, "a debug write changed it");
}

#[test]
fn a_debug_read_is_allowed_because_there_is_no_latch_to_disturb() {
    let (bus, ecam) = fabric();
    bus.attach(Bdf::default(), Stub::new(0x8086, 0x29b0))
        .expect("empty");
    let mut id = [0u8; 4];
    ecam.read(
        0,
        &mut id,
        MemAttrs {
            debug: true,
            ..MemAttrs::DEFAULT
        },
    )
    .expect("ok");
    assert_eq!(u32::from_le_bytes(id), 0x29b0_8086);
}

#[test]
fn the_three_window_lengths_are_the_datasheets() {
    assert_eq!(window_len(0), Some(256 * 1024 * 1024));
    assert_eq!(window_len(1), Some(128 * 1024 * 1024));
    assert_eq!(window_len(2), Some(64 * 1024 * 1024));
    assert_eq!(window_len(3), None, "11 is reserved");
    // And each window is exactly the buses it claims to cover.
    assert_eq!(WINDOW_LENGTHS[0] / BUS_STRIDE, 256);
    assert_eq!(WINDOW_LENGTHS[1] / BUS_STRIDE, 128);
    assert_eq!(WINDOW_LENGTHS[2] / BUS_STRIDE, 64);
}

#[test]
fn an_access_that_straddles_the_header_is_refused() {
    let (_bus, ecam) = fabric();
    let mut wide = [0u8; 4];
    assert!(ecam.read(0xfe, &mut wide, MemAttrs::DEFAULT).is_err());
    assert!(
        ecam.read(FUNCTION_STRIDE - 2, &mut wide, MemAttrs::DEFAULT)
            .is_err()
    );
}
