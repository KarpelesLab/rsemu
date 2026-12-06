use super::*;
use crate::core::space::{RamStore, Region as CoreRegion};
use crate::core::value::Width as W;

/// A transport over a backend that records what it was asked to do.
#[derive(Debug, Default)]
struct Echo {
    calls: Mutex<u32>,
}

impl Backend for Echo {
    fn device_id(&self) -> u32 {
        0xbeef
    }

    fn queue_count(&self) -> usize {
        1
    }

    fn config_read(&self, _offset: u64, dst: &mut [u8]) {
        dst.fill(0xa5);
    }

    fn handle(&self, _queue: usize, q: &Queue<'_>, chain: &[Descriptor]) -> u32 {
        *self.calls.lock() += 1;
        q.write_chain(chain, 0, b"ok").unwrap_or(0) as u32
    }

    fn reset(&self) {
        *self.calls.lock() = 0;
    }
}

struct Fixture {
    device: VirtioMmio,
    space: Arc<AddressSpace>,
    echo: Arc<Echo>,
}

static ECHO_CLASS: DeviceClass = DeviceClass {
    name: "virtio.test",
    version: 1,
    summary: "a virtio device for the transport's own tests",
    properties: &[],
    construct: |_| Err(Error::Unimplemented("test only")),
};

const DESC: u64 = 0x1000;
const AVAIL: u64 = 0x2000;
const USED: u64 = 0x3000;
const BUF: u64 = 0x4000;

impl Fixture {
    fn new() -> Fixture {
        let echo = Arc::new(Echo::default());
        let device = VirtioMmio::new(Arc::clone(&echo) as Arc<dyn Backend>, &ECHO_CLASS);
        let space = AddressSpace::new("mem", 64);
        space
            .topology()
            .map(CoreRegion::ram("ram", Arc::new(RamStore::new(0x1_0000))), 0)
            .unwrap();
        let space = Arc::new(space);
        device.attach_space(&space, RequesterId(2));
        Fixture {
            device,
            space,
            echo,
        }
    }

    fn read(&self, offset: u64) -> u32 {
        let mut bytes = [0u8; 4];
        self.device
            .regs
            .read(offset, &mut bytes, MemAttrs::DEFAULT)
            .expect("a word read is legal");
        u32::from_le_bytes(bytes)
    }

    fn write(&self, offset: u64, value: u32) {
        self.device
            .regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a word write is legal");
    }

    fn poke(&self, at: u64, width: W, value: u64) {
        self.space
            .write(at, width, value, MemAttrs::DEFAULT)
            .unwrap();
    }

    /// Take the device through the whole §2.1 handshake and set up queue 0.
    fn bring_up(&self) {
        self.write(0x070, STATUS_ACKNOWLEDGE);
        self.write(0x070, STATUS_ACKNOWLEDGE | STATUS_DRIVER);
        self.write(0x024, 1);
        self.write(0x020, 1); // VIRTIO_F_VERSION_1 is bit 32
        self.write(
            0x070,
            STATUS_ACKNOWLEDGE | STATUS_DRIVER | STATUS_FEATURES_OK,
        );
        self.write(0x030, 0);
        self.write(0x038, 8);
        self.write(0x080, DESC as u32);
        self.write(0x084, 0);
        self.write(0x090, AVAIL as u32);
        self.write(0x094, 0);
        self.write(0x0a0, USED as u32);
        self.write(0x0a4, 0);
        self.write(0x044, 1);
        self.write(
            0x070,
            STATUS_ACKNOWLEDGE | STATUS_DRIVER | STATUS_FEATURES_OK | STATUS_DRIVER_OK,
        );
    }

    /// Offer one writable descriptor at `BUF`.
    fn offer(&self, idx: u16) {
        self.poke(DESC, W::U64, BUF);
        self.poke(DESC + 8, W::U32, 8);
        self.poke(
            DESC + 12,
            W::U16,
            u64::from(crate::dev::virtio::queue::DESC_F_WRITE),
        );
        self.poke(DESC + 14, W::U16, 0);
        self.poke(AVAIL + 4, W::U16, 0);
        self.poke(AVAIL + 2, W::U16, u64::from(idx));
    }
}

/// The `virtio_mmio` fuzz target's finding, as something the ordinary
/// suite can see without a sanitizer.
///
/// LeakSanitizer reported 6.5 MB a run, every allocation under
/// `RamStore::new` — the fixture's guest RAM, kept alive by a cycle of
/// `Arc`s: the space owns the mapping, the mapping owns the register block
/// as its `MemOps`, and the register block owned the space. A cycle is not
/// visible as a leak from inside a `Drop`, but it is exactly visible as a
/// `Weak` that still upgrades after the last strong handle is gone.
#[test]
fn the_device_does_not_keep_the_space_it_masters_alive() {
    let device = VirtioMmio::new(Arc::new(Echo::default()) as Arc<dyn Backend>, &ECHO_CLASS);
    let space = Arc::new(AddressSpace::new("mem", 64));
    // The cycle needs both halves: the device in the space's map, and the
    // space in the device's links. Either alone is harmless.
    space
        .topology()
        .map(device.region("").expect("a register window"), 0x1000)
        .unwrap();
    device.attach_space(&space, RequesterId(4));

    let watch = Arc::downgrade(&space);
    drop(space);
    assert!(
        watch.upgrade().is_none(),
        "the address space outlived its last owner: the device holds it strongly"
    );
    // And the device is still a device — a dropped space means no DMA,
    // not a panic.
    assert_eq!(device.status(), 0);
    device.notify(0);
}

#[test]
fn the_identity_registers_are_what_a_driver_probes_for() {
    let f = Fixture::new();
    assert_eq!(f.read(0x000), MAGIC);
    assert_eq!(f.read(0x004), VERSION, "modern, not legacy");
    assert_eq!(f.read(0x008), 0xbeef);
    assert_eq!(f.read(0x00c), VENDOR_ID);
    assert_eq!(f.read(0x034), QUEUE_SIZE_MAX);
}

#[test]
fn a_queue_the_device_does_not_have_reports_a_maximum_size_of_zero() {
    // §4.2.2: `QueueNumMax` reads "zero (0x0) if the queue is not
    // available". The echo device has one queue, so queue 1 is not.
    let f = Fixture::new();
    f.write(0x030, 1);
    assert_eq!(f.read(0x034), 0, "queue 1 does not exist");
    f.write(0x030, 0xffff_ffff);
    assert_eq!(f.read(0x034), 0);
    f.write(0x030, 0);
    assert_eq!(f.read(0x034), QUEUE_SIZE_MAX, "queue 0 does");
}

#[test]
fn the_feature_words_are_selected_one_at_a_time() {
    let f = Fixture::new();
    f.write(0x014, 0);
    assert_eq!(f.read(0x010), 0, "nothing in the low word");
    f.write(0x014, 1);
    assert_eq!(f.read(0x010), 1, "VIRTIO_F_VERSION_1 is bit 32");
    f.write(0x014, 2);
    assert_eq!(f.read(0x010), 0, "and nothing above 63");
}

#[test]
fn features_ok_is_refused_unless_the_driver_accepted_version_1() {
    // §2.1: the device gets to say no, and a driver that ignores this is
    // one that would otherwise be handed a legacy layout it did not ask
    // for.
    let f = Fixture::new();
    f.write(0x070, STATUS_ACKNOWLEDGE | STATUS_DRIVER);
    f.write(
        0x070,
        STATUS_ACKNOWLEDGE | STATUS_DRIVER | STATUS_FEATURES_OK,
    );
    assert_eq!(f.read(0x070) & STATUS_FEATURES_OK, 0, "refused");

    f.write(0x024, 1);
    f.write(0x020, 1);
    f.write(
        0x070,
        STATUS_ACKNOWLEDGE | STATUS_DRIVER | STATUS_FEATURES_OK,
    );
    assert_eq!(f.read(0x070) & STATUS_FEATURES_OK, STATUS_FEATURES_OK);
}

#[test]
fn a_notify_before_driver_ok_does_nothing() {
    let f = Fixture::new();
    f.offer(1);
    f.write(0x050, 0);
    assert_eq!(*f.echo.calls.lock(), 0);
}

#[test]
fn a_notify_runs_every_available_chain_and_raises_the_interrupt() {
    let f = Fixture::new();
    f.bring_up();
    f.offer(1);
    f.write(0x050, 0);
    assert_eq!(*f.echo.calls.lock(), 1);
    assert_eq!(f.read(0x060), INT_USED_BUFFER);
    assert!(f.device.irq_asserted());

    // The used ring got the head and the length.
    let head = f.space.read(USED + 4, W::U32, MemAttrs::DEBUG).unwrap();
    let len = f.space.read(USED + 8, W::U32, MemAttrs::DEBUG).unwrap();
    assert_eq!((head, len), (0, 2));
    assert_eq!(f.space.read(USED + 2, W::U16, MemAttrs::DEBUG).unwrap(), 1);

    // Acknowledging drops the line.
    f.write(0x064, INT_USED_BUFFER);
    assert_eq!(f.read(0x060), 0);
    assert!(!f.device.irq_asserted());
}

#[test]
fn an_available_index_past_the_ring_buys_one_rings_worth_and_no_more() {
    // The ring has eight entries, so eight buffers is the most a driver
    // can have made available (virtio 1.2 §2.7). An `idx` of 65535 is a
    // lie, and believing it serves the same eight slots 8191 times over
    // inside a single notify.
    let f = Fixture::new();
    f.bring_up();
    f.offer(0xffff);
    f.write(0x050, 0);
    assert_eq!(*f.echo.calls.lock(), 8, "one ring's worth of chains");
    assert_eq!(f.space.read(USED + 2, W::U16, MemAttrs::DEBUG).unwrap(), 8);

    // An honest driver that fills the whole ring still gets all of it.
    let f = Fixture::new();
    f.bring_up();
    f.offer(8);
    f.write(0x050, 0);
    assert_eq!(*f.echo.calls.lock(), 8);
    f.write(0x050, 0);
    assert_eq!(*f.echo.calls.lock(), 8, "and nothing is left over");
}

#[test]
fn a_second_notify_with_nothing_new_does_no_work() {
    let f = Fixture::new();
    f.bring_up();
    f.offer(1);
    f.write(0x050, 0);
    f.write(0x064, INT_USED_BUFFER);
    f.write(0x050, 0);
    assert_eq!(*f.echo.calls.lock(), 1, "the ring has not moved");
    assert!(!f.device.irq_asserted());
}

#[test]
fn a_queue_size_that_is_not_a_power_of_two_is_refused() {
    let f = Fixture::new();
    f.write(0x030, 0);
    f.write(0x038, 7);
    f.write(0x044, 1);
    assert_eq!(f.read(0x044), 1, "ready is what the driver wrote");
    // But the queue is not live, so a notify does nothing.
    f.write(0x070, STATUS_DRIVER_OK);
    f.write(0x050, 0);
    assert_eq!(*f.echo.calls.lock(), 0);
}

#[test]
fn writing_zero_to_status_resets_everything() {
    let f = Fixture::new();
    f.bring_up();
    f.offer(1);
    f.write(0x050, 0);
    assert!(f.device.irq_asserted());
    f.write(0x070, 0);
    assert_eq!(f.read(0x070), 0);
    assert_eq!(f.read(0x060), 0);
    assert!(!f.device.irq_asserted());
    assert_eq!(*f.echo.calls.lock(), 0, "and the backend was told");
}

#[test]
fn the_configuration_space_is_the_backends_and_is_byte_addressable() {
    let f = Fixture::new();
    let mut byte = [0u8; 1];
    f.device
        .regs
        .read(CONFIG_OFFSET + 3, &mut byte, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(byte[0], 0xa5);
}

#[test]
fn a_register_access_that_is_not_an_aligned_word_is_refused() {
    let f = Fixture::new();
    assert!(
        f.device
            .regs
            .read(0x002, &mut [0u8; 4], MemAttrs::DEFAULT)
            .is_err()
    );
    assert!(
        f.device
            .regs
            .read(0x000, &mut [0u8; 2], MemAttrs::DEFAULT)
            .is_err()
    );
    assert!(
        f.device
            .regs
            .write(0x070, &[0u8; 4], MemAttrs::DEBUG)
            .is_err(),
        "and a debug write is refused outright"
    );
}

/// A backend that writes four zero bytes into the chain — which is a
/// `QueueNotify` of queue 0 if the driver aimed the descriptor at this
/// device's own register block.
#[derive(Debug, Default)]
struct Zeros {
    calls: Mutex<u32>,
}

impl Backend for Zeros {
    fn device_id(&self) -> u32 {
        0xfeed
    }

    fn queue_count(&self) -> usize {
        1
    }

    fn config_read(&self, _offset: u64, dst: &mut [u8]) {
        dst.fill(0);
    }

    fn handle(&self, _queue: usize, q: &Queue<'_>, chain: &[Descriptor]) -> u32 {
        *self.calls.lock() += 1;
        q.write_chain(chain, 0, &[0u8; 4]).unwrap_or(0) as u32
    }

    fn reset(&self) {}
}

#[test]
fn a_descriptor_aimed_at_this_devices_own_doorbell_does_not_recurse() {
    // The register block is in the address space this device masters, so a
    // driver can point a writable descriptor at `QueueNotify` and be
    // re-entered from inside its own transfer. Four zero bytes of disk data
    // are a notify of queue 0, which is not an exotic value: it is what a
    // blank sector holds. The device's position in the available ring is
    // not committed until the pass ends, so a recursive engine would re-run
    // the same chain for ever.
    let zeros = Arc::new(Zeros::default());
    let device = VirtioMmio::new(Arc::clone(&zeros) as Arc<dyn Backend>, &ECHO_CLASS);
    let space = AddressSpace::new("mem", 64);
    space
        .topology()
        .map(CoreRegion::ram("ram", Arc::new(RamStore::new(0x1_0000))), 0)
        .unwrap();
    // The device, in the space it masters.
    const SELF: u64 = 0x2_0000;
    space
        .topology()
        .map(device.region("").expect("a register window"), SELF)
        .unwrap();
    let space = Arc::new(space);
    device.attach_space(&space, RequesterId(3));

    let poke = |at: u64, width: W, value: u64| {
        space.write(at, width, value, MemAttrs::DEFAULT).unwrap();
    };
    let set = |off: u64, value: u32| {
        poke(SELF + off, W::U32, u64::from(value));
    };

    set(0x070, STATUS_ACKNOWLEDGE | STATUS_DRIVER);
    set(0x024, 1);
    set(0x020, 1);
    set(
        0x070,
        STATUS_ACKNOWLEDGE | STATUS_DRIVER | STATUS_FEATURES_OK,
    );
    set(0x030, 0);
    set(0x038, 8);
    set(0x080, DESC as u32);
    set(0x090, AVAIL as u32);
    set(0x0a0, USED as u32);
    set(0x044, 1);
    set(
        0x070,
        STATUS_ACKNOWLEDGE | STATUS_DRIVER | STATUS_FEATURES_OK | STATUS_DRIVER_OK,
    );

    // One writable descriptor, four bytes, aimed at `QueueNotify`.
    poke(DESC, W::U64, SELF + 0x050);
    poke(DESC + 8, W::U32, 4);
    poke(
        DESC + 12,
        W::U16,
        u64::from(crate::dev::virtio::queue::DESC_F_WRITE),
    );
    poke(DESC + 14, W::U16, 0);
    poke(AVAIL + 4, W::U16, 0);
    poke(AVAIL + 2, W::U16, 1);

    set(0x050, 0);
    assert_eq!(
        *zeros.calls.lock(),
        1,
        "the chain ran once; the re-entrant notify found the engine busy"
    );
    assert_eq!(
        space.read(USED + 2, W::U16, MemAttrs::DEBUG).unwrap(),
        1,
        "and it was completed exactly once"
    );
}

#[test]
fn a_snapshot_round_trips_the_transport() {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    let saved = Fixture::new();
    saved.bring_up();
    saved.offer(1);
    saved.write(0x050, 0);

    let mut shape = MachineShape::new();
    shape.add_device("vio", ECHO_CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("vio", ECHO_CLASS.name, ECHO_CLASS.version).unwrap();
        saved.device.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = Fixture::new();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load(
            "vio",
            ECHO_CLASS.name,
            ECHO_CLASS.version,
            &Migrations::new(),
        )
        .unwrap();
    restored.device.load(&mut chunk.reader()).unwrap();

    assert_eq!(restored.read(0x070), saved.read(0x070));
    assert_eq!(restored.read(0x060), INT_USED_BUFFER);
    assert!(restored.device.irq_asserted());
    // And the device's position in the ring came back: re-notifying with
    // the same available index must not run the chain twice.
    restored.offer(1);
    restored.write(0x050, 0);
    assert_eq!(*restored.echo.calls.lock(), 0);
}

#[test]
fn a_snapshot_with_a_queue_size_no_driver_could_have_set_is_refused() {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    // `QueueNum` is clamped to `QueueNumMax` and must be a power of two
    // when a driver writes it; a snapshot has to meet the same bar,
    // because the queue size is what bounds every walk of the rings.
    for size in [0x8000_0000u32, QUEUE_SIZE_MAX * 2, 3] {
        let mut shape = MachineShape::new();
        shape.add_device("vio", ECHO_CLASS.name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("vio", ECHO_CLASS.name, ECHO_CLASS.version).unwrap();
            // The eight transport words, then one queue.
            for _ in 0..8 {
                chunk.write_u32(0).unwrap();
            }
            chunk.write_seq_len(1).unwrap();
            chunk.write_u32(size).unwrap();
            chunk.write_u64(DESC).unwrap();
            chunk.write_u64(AVAIL).unwrap();
            chunk.write_u64(USED).unwrap();
            chunk.write_bool(true).unwrap();
            chunk.write_u16(0).unwrap();
            chunk.write_u16(0).unwrap();
        }
        let bytes = w.to_vec().unwrap();

        let f = Fixture::new();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load(
                "vio",
                ECHO_CLASS.name,
                ECHO_CLASS.version,
                &Migrations::new(),
            )
            .unwrap();
        assert!(
            f.device.load(&mut chunk.reader()).is_err(),
            "a queue of {size} entries was believed"
        );
    }
}
