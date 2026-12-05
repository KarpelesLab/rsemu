use super::*;
use crate::core::space::RamStore;
use crate::core::wire::{WireId, WireSink};

const RAM: u64 = 16 << 20;
const GPU: u64 = 4 << 20;
const BUF: u64 = 0x1000;

fn board() -> (Mbox, Arc<AddressSpace>) {
    let props = Props::new()
        .with("ram-size", crate::core::props::Value::Size(RAM))
        .with("gpu-mem", crate::core::props::Value::Size(GPU))
        .with("cmdline", "console=ttyAMA0 root=/dev/mmcblk0p2")
        .with("serial", 0x0000_0001_dead_beefu64);
    let m = Mbox::new(&props).expect("a valid board");
    let space = Arc::new(AddressSpace::new("mem", 32));
    let ram = Arc::new(RamStore::new(RAM));
    space
        .topology()
        .map(Region::ram("sdram", ram), 0)
        .expect("maps");
    m.attach_space(&space);
    (m, space)
}

fn port(m: &Mbox) -> Port {
    Port {
        shared: Arc::clone(&m.shared),
    }
}

fn reg_w(m: &Mbox, off: u64, v: u32) {
    port(m)
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn reg_r(m: &Mbox, off: u64, debug: bool) -> u32 {
    let attrs = MemAttrs {
        debug,
        ..MemAttrs::DEFAULT
    };
    let mut b = [0u8; 4];
    port(m).read(off, &mut b, attrs).unwrap();
    u32::from_le_bytes(b)
}

fn put(space: &AddressSpace, at: u64, words: &[u32]) {
    let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    space.write_bytes(at, &bytes, MemAttrs::DEFAULT).unwrap();
}

fn get(space: &AddressSpace, at: u64, n: usize) -> Vec<u32> {
    let mut bytes = vec![0u8; n * 4];
    space.read_bytes(at, &mut bytes, MemAttrs::DEFAULT).unwrap();
    bytes
        .chunks(4)
        .map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]]))
        .collect()
}

/// Build a property buffer from `(tag, value buffer words)` and send it.
fn call(m: &Mbox, space: &AddressSpace, tags: &[(u32, Vec<u32>)]) -> Vec<u32> {
    let mut words = vec![0u32, 0];
    for (id, value) in tags {
        words.push(*id);
        words.push((value.len() * 4) as u32);
        words.push(0);
        words.extend_from_slice(value);
    }
    words.push(0);
    words[0] = (words.len() * 4) as u32;
    put(space, BUF, &words);
    reg_w(m, MB1_WRITE, BUF as u32 | CHANNEL_PROPERTY);
    assert_eq!(
        reg_r(m, MB0_READ, false),
        BUF as u32 | CHANNEL_PROPERTY,
        "the reply names the buffer"
    );
    get(space, BUF, words.len())
}

#[test]
fn board_identity_memory_and_clocks_answer_with_the_response_bits() {
    let (m, space) = board();
    let out = call(
        &m,
        &space,
        &[
            (0x0001_0002, vec![0]),
            (0x0001_0005, vec![0, 0]),
            (0x0001_0006, vec![0, 0]),
            (0x0001_0004, vec![0, 0]),
            (0x0003_0002, vec![CLOCK_ARM, 0]),
            (0x0003_8002, vec![CLOCK_ARM, 800_000_000, 0]),
            (0x0003_0002, vec![CLOCK_ARM, 0]),
            (0x0003_8002, vec![CLOCK_ARM, 5, 0]),
            (0x0003_0002, vec![99, 0]),
            (0x1234_5678, vec![0xaaaa_aaaa]),
        ],
    );
    assert_eq!(out[1], RESPONSE_OK);
    // Board revision: tag, size, response word, value.
    assert_eq!(&out[2..6], &[0x0001_0002, 4, RESPONSE_OK | 4, 0x0090_0093]);
    // ARM memory: from 0 to the GPU split; VC memory: the split.
    let vc = (RAM - GPU) as u32;
    assert_eq!(&out[9..11], &[0, vc]);
    assert_eq!(&out[14..16], &[vc, GPU as u32]);
    assert_eq!(
        &out[19..21],
        &[0xdead_beef, 1],
        "the serial, low word first"
    );
    assert_eq!(out[25], 1_000_000_000);
    assert_eq!(out[30], 800_000_000, "set returns the new rate");
    assert_eq!(out[36], 800_000_000, "and get sees it");
    assert_eq!(out[41], ARM_MIN_HZ, "clamped to the supported range");
    assert_eq!(
        &out[45..48],
        &[RESPONSE_OK | 8, 99, 0],
        "no such clock: rate 0"
    );
    assert_eq!(
        &out[48..52],
        &[0x1234_5678, 4, 0, 0xaaaa_aaaa],
        "an unknown tag is left alone"
    );
}

#[test]
fn the_command_line_and_mac_are_truncated_to_the_value_buffer() {
    let (m, space) = board();
    let out = call(
        &m,
        &space,
        &[(0x0005_0001, vec![0; 2]), (0x0001_0003, vec![0; 2])],
    );
    let wanted = "console=ttyAMA0 root=/dev/mmcblk0p2".len() as u32;
    assert_eq!(out[4], RESPONSE_OK | wanted, "the length it wanted");
    assert_eq!(&out[5].to_le_bytes(), b"cons");
    assert_eq!(&out[6].to_le_bytes(), b"ole=");
    assert_eq!(out[9], RESPONSE_OK | 6);
    assert_eq!(&out[10].to_le_bytes(), &[0x02, 0x00, 0xde, 0xad]);
}

#[test]
fn a_malformed_buffer_answers_the_parse_error() {
    let (m, space) = board();
    // A tag claiming a 64-byte value in a 24-byte buffer.
    put(&space, BUF, &[24, 0, 0x0001_0002, 64, 0, 0]);
    reg_w(&m, MB1_WRITE, BUF as u32 | CHANNEL_PROPERTY);
    let _ = reg_r(&m, MB0_READ, false);
    assert_eq!(get(&space, BUF, 2)[1], RESPONSE_ERROR);
}

#[test]
fn power_and_clock_state_are_remembered() {
    let (m, space) = board();
    let out = call(
        &m,
        &space,
        &[
            (0x0002_0001, vec![0, 0]),
            (0x0002_8001, vec![0, 3]),
            (0x0002_0001, vec![0, 0]),
            (0x0002_0001, vec![42, 0]),
            (0x0003_0001, vec![2, 0]),
        ],
    );
    assert_eq!(out[6], 0, "the SD card starts off");
    assert_eq!(out[11], 1, "set on, the wait bit costing nothing");
    assert_eq!(out[16], 1);
    assert_eq!(out[21], 2, "device 42 does not exist");
    assert_eq!(out[26], 1, "the UART clock is running");
}

#[test]
fn a_framebuffer_is_allocated_in_the_gpu_split_and_scanned_out() {
    let (m, space) = board();
    let out = call(
        &m,
        &space,
        &[
            (0x0004_8003, vec![4, 2]),
            (0x0004_8004, vec![4, 2]),
            (0x0004_8005, vec![32]),
            (0x0004_8006, vec![1]),
            (0x0004_0001, vec![4096, 0]),
            (0x0004_0008, vec![0]),
        ],
    );
    let base = out[23];
    let size = out[24];
    let pitch = out[28];
    assert_eq!(pitch, 16, "four 32-bit pixels");
    assert_eq!(size, 32);
    assert!(u64::from(base) >= RAM - GPU && u64::from(base) + 32 <= RAM);
    assert_eq!(base % 4096, 0);
    // Red, green, blue, white along the top row; RGB order puts red first.
    put(
        &space,
        u64::from(base),
        &[0x0000_00ff, 0x0000_ff00, 0x00ff_0000, 0x00ff_ffff],
    );
    let (w, h, pixels) = m.read_frame();
    assert_eq!((w, h), (4, 2));
    assert_eq!(pixels[0], [0xff, 0, 0]);
    assert_eq!(pixels[1], [0, 0xff, 0]);
    assert_eq!(pixels[2], [0, 0, 0xff]);
    assert_eq!(pixels[4], [0, 0, 0], "the second row is still black");
    let hash = pixels.iter().fold(0xcbf2_9ce4_8422_2325u64, |h, p| {
        p.iter()
            .fold(h, |h, b| (h ^ u64::from(*b)).wrapping_mul(0x0100_0000_01b3))
    });
    assert_eq!(hash, 0xdd7e_be0c_28e4_6331, "the picture, hashed");
    assert!(
        m.next_event_tick().is_some(),
        "an allocated buffer has frames"
    );
    // Blanking turns it black without forgetting the buffer.
    call(&m, &space, &[(0x0004_0002, vec![1])]);
    assert!(m.read_frame().2.iter().all(|p| *p == [0, 0, 0]));
}

#[test]
fn sixteen_bit_pixels_honour_the_pixel_order() {
    let (m, space) = board();
    let out = call(
        &m,
        &space,
        &[
            (0x0004_8003, vec![2, 1]),
            (0x0004_8004, vec![2, 1]),
            (0x0004_8005, vec![16]),
            (0x0004_8006, vec![0]),
            (0x0004_0001, vec![16, 0]),
        ],
    );
    let base = u64::from(out[23]);
    space
        .write_bytes(base, &[0x00, 0xf8, 0x1f, 0x00], MemAttrs::DEFAULT)
        .unwrap();
    let (_, _, px) = m.read_frame();
    assert_eq!(px[0], [0, 0, 0xff], "BGR: the top field is blue");
    assert_eq!(px[1], [0xff, 0, 0]);
}

#[test]
fn a_set_without_allocate_applies_only_if_it_fits() {
    let (m, space) = board();
    call(
        &m,
        &space,
        &[
            (0x0004_8004, vec![8, 8]),
            (0x0004_8005, vec![32]),
            (0x0004_0001, vec![0, 0]),
        ],
    );
    let grow = call(&m, &space, &[(0x0004_8004, vec![64, 64])]);
    assert_eq!(&grow[5..7], &[8, 8], "too big for the buffer: unchanged");
    let shrink = call(&m, &space, &[(0x0004_8004, vec![4, 4])]);
    assert_eq!(&shrink[5..7], &[4, 4]);
    let bad = call(&m, &space, &[(0x0004_8005, vec![7])]);
    assert_eq!(bad[5], 32, "an unsupported depth answers the previous one");
}

#[test]
fn test_tags_change_nothing_and_cannot_be_mixed_with_sets() {
    let (m, space) = board();
    let test = call(&m, &space, &[(0x0004_4005, vec![24])]);
    assert_eq!(test[5], 24);
    assert_eq!(m.fb_info().depth, 16, "a test is not a set");
    let mixed = call(
        &m,
        &space,
        &[(0x0004_4005, vec![24]), (0x0004_8005, vec![32])],
    );
    assert_eq!(mixed[4] & RESPONSE_OK, 0, "no framebuffer tag answered");
    assert_eq!(mixed[8] & RESPONSE_OK, 0);
    assert_eq!(m.fb_info().depth, 16);
}

#[test]
fn the_palette_feeds_eight_bit_pixels() {
    let (m, space) = board();
    let out = call(
        &m,
        &space,
        &[
            (0x0004_8003, vec![1, 1]),
            (0x0004_8004, vec![1, 1]),
            (0x0004_8005, vec![8]),
            (0x0004_800b, vec![5, 1, 0x0030_2010]),
            (0x0004_0001, vec![0, 0]),
        ],
    );
    assert_eq!(out[19], 0, "a valid palette");
    space
        .write_bytes(u64::from(out[25]), &[5], MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(m.read_frame().2[0], [0x10, 0x20, 0x30]);
}

#[test]
fn the_legacy_channel_allocates_and_returns_a_bus_address() {
    let (m, space) = board();
    put(&space, 0x2000, &[16, 8, 16, 8, 0, 16, 0, 0, 0, 0]);
    reg_w(&m, MB1_WRITE, 0x4000_2000 | CHANNEL_FRAMEBUFFER);
    assert_eq!(
        reg_r(&m, MB0_READ, false),
        CHANNEL_FRAMEBUFFER,
        "data 0: success"
    );
    let s = get(&space, 0x2000, 10);
    assert_eq!(s[4], 32, "the pitch");
    assert_eq!(s[8] & 0xc000_0000, 0x4000_0000, "a bus address");
    assert!(u64::from(s[8] & 0x3fff_ffff) >= RAM - GPU);
    assert_eq!(s[9], 32 * 8);
    // A request it cannot meet answers non-zero data.
    put(&space, 0x2000, &[0, 8, 16, 8, 0, 16, 0, 0, 0, 0]);
    reg_w(&m, MB1_WRITE, 0x2000 | CHANNEL_FRAMEBUFFER);
    assert_ne!(reg_r(&m, MB0_READ, false) >> 4, 0);
}

#[test]
fn status_the_interrupt_and_debug_reads() {
    #[derive(Debug, Default)]
    struct Probe(core::sync::atomic::AtomicBool);
    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.0
                .store(level.is_high(), core::sync::atomic::Ordering::Relaxed);
        }
    }
    let (m, space) = board();
    let probe = Arc::new(Probe::default());
    let ids = crate::core::wire::WireIdAllocator::new();
    let id = ids.alloc();
    let wire = crate::core::wire::Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    m.connect(IRQ_PIN, WireSource::new(wire, id)).unwrap();
    let high = || probe.0.load(core::sync::atomic::Ordering::Relaxed);

    assert_eq!(reg_r(&m, MB0_STATUS, false), STATUS_EMPTY);
    put(&space, BUF, &[12, 0, 0]);
    reg_w(&m, MB1_WRITE, BUF as u32 | CHANNEL_PROPERTY);
    assert_eq!(reg_r(&m, MB0_STATUS, false), 0, "one word waiting");
    assert!(!high(), "the interrupt is off until config enables it");
    reg_w(&m, MB0_CONFIG, 1);
    assert!(high());
    assert!(m.irq_asserted());
    // A debugger looks without taking.
    assert_eq!(reg_r(&m, MB0_READ, true), BUF as u32 | CHANNEL_PROPERTY);
    assert_eq!(reg_r(&m, MB0_PEEK, false), BUF as u32 | CHANNEL_PROPERTY);
    assert_eq!(reg_r(&m, MB0_STATUS, false), 0);
    let _ = reg_r(&m, MB0_READ, false);
    assert_eq!(reg_r(&m, MB0_STATUS, false), STATUS_EMPTY);
    assert!(!high());
    // Eight unanswered replies fill mailbox 0, and mailbox 1 says FULL.
    for _ in 0..FIFO_DEPTH {
        reg_w(&m, MB1_WRITE, BUF as u32 | CHANNEL_PROPERTY);
    }
    assert_eq!(reg_r(&m, MB0_STATUS, false), STATUS_FULL);
    assert_ne!(reg_r(&m, MB1_STATUS, false) & STATUS_FULL, 0);
    // Other channels are unanswered.
    let _ = reg_r(&m, MB0_READ, false);
    reg_w(&m, MB1_WRITE, 0x3);
    assert_eq!(reg_r(&m, MB0_STATUS, false), 0, "seven left, none added");
}

fn snapshot(m: &Mbox) -> Vec<u8> {
    use crate::core::state::{MachineShape, StateWriter};
    let mut shape = MachineShape::new();
    shape.add_device("mbox", CLASS_NAME).unwrap();
    let mut wr = StateWriter::new(shape);
    {
        let mut ch = wr.chunk("mbox", CLASS_NAME, STATE_VERSION).unwrap();
        m.save(&mut ch).unwrap();
    }
    wr.to_vec().unwrap()
}

#[test]
fn a_snapshot_round_trips_the_framebuffer_and_the_fifo() {
    use crate::core::state::{Migrations, StateReader};
    let (m, space) = board();
    call(
        &m,
        &space,
        &[
            (0x0004_8003, vec![32, 16]),
            (0x0004_8004, vec![32, 32]),
            (0x0004_8009, vec![0, 16]),
            (0x0004_800b, vec![0, 2, 0x11, 0x22]),
            (0x0004_0001, vec![0, 0]),
            (0x0003_8002, vec![CLOCK_ARM, 900_000_000, 0]),
            (0x0002_8001, vec![3, 1]),
        ],
    );
    reg_w(&m, MB1_WRITE, BUF as u32 | CHANNEL_PROPERTY);
    reg_w(&m, MB0_CONFIG, 1);
    m.advance_to(42);
    let bytes = snapshot(&m);
    let (other, _space) = board();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("mbox", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    assert_eq!(snapshot(&other), bytes);
    assert_eq!(other.fb_info(), m.fb_info());
    assert_eq!(other.frames(), 42);
    assert!(other.irq_asserted());
}

#[test]
fn properties_are_checked() {
    assert!(Mbox::new(&Props::new()).is_ok());
    assert!(Mbox::new(&Props::new().with("bogus", 1u64)).is_err());
    assert!(
        Mbox::new(&Props::new().with("gpu-mem", crate::core::props::Value::Size(1 << 30))).is_err()
    );
    assert!(Mbox::new(&Props::new().with("mac", "01:02:03")).is_err());
    assert!(Mbox::new(&Props::new().with("mac", "b8:27:eb:01:02:03")).is_ok());
}
