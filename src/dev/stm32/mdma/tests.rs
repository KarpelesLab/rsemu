//! Tests for the MDMA, against RM0399 §14's description of each behaviour.

use super::*;

use alloc::vec::Vec;

use crate::core::registry::Registry;
use crate::core::space::{RamStore, Region as MemRegion};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::AtomicU32;
use crate::core::wire::{Wire, WireIdAllocator, WireSink};

const RAM: u32 = 0x2400_0000;
const RAM_LEN: u64 = 0x1_0000;
const SRC: u32 = RAM;
const DST: u32 = RAM + 0x4000;
const LIST: u32 = RAM + 0x8000;
/// Nothing is mapped here.
const HOLE: u32 = 0x6000_0000;

// `CxTCR` fields.
const SINC_INC: u32 = 0b10;
const DINC_INC: u32 = 0b10 << 2;
const fn ssize(log2: u32) -> u32 {
    log2 << 4
}
const fn dsize(log2: u32) -> u32 {
    log2 << 6
}
const fn sincos(log2: u32) -> u32 {
    log2 << 8
}
const fn dincos(log2: u32) -> u32 {
    log2 << 10
}
const fn tlen(bytes: u32) -> u32 {
    (bytes - 1) << 18
}
const PKE: u32 = 1 << 25;
const fn pam(v: u32) -> u32 {
    v << 26
}
const fn trgm(v: u32) -> u32 {
    v << 28
}
/// Bytes in, bytes out, both incrementing.
const BYTES: u32 = SINC_INC | DINC_INC;

#[derive(Debug, Default)]
struct Probe {
    high: AtomicU32,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.high
            .store(u32::from(level.is_high()), Ordering::Relaxed);
    }
}

struct Rig {
    dev: Mdma,
    space: Arc<AddressSpace>,
    regs: Registers,
    irq: Arc<Probe>,
    _wire: Arc<Wire>,
}

impl Rig {
    fn new() -> Rig {
        let space = Arc::new(AddressSpace::new("mem", 32));
        space
            .topology()
            .map(
                Arc::new(MemRegion::ram("ram", Arc::new(RamStore::new(RAM_LEN)))),
                u64::from(RAM),
            )
            .expect("maps");
        let dev = Mdma::new_controller();
        dev.attach_bus(&space, RequesterId::ANONYMOUS);
        let regs = Registers {
            shared: Arc::clone(&dev.shared),
        };
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let irq = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&irq) as Arc<dyn WireSink>, 0)
            .build_shared();
        Device::connect(&dev, IRQ_PIN, WireSource::new(Arc::clone(&wire), id)).unwrap();
        Rig {
            dev,
            space,
            regs,
            irq,
            _wire: wire,
        }
    }

    fn irq(&self) -> bool {
        self.irq.high.load(Ordering::Relaxed) != 0
    }

    fn poke(&self, offset: u64, value: u32) {
        self.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a word write");
    }

    fn peek(&self, offset: u64) -> u32 {
        let mut bytes = [0u8; 4];
        self.regs
            .read(offset, &mut bytes, MemAttrs::DEFAULT)
            .expect("a word read");
        u32::from_le_bytes(bytes)
    }

    fn peek_debug(&self, offset: u64) -> u32 {
        let mut bytes = [0u8; 4];
        self.regs
            .read(offset, &mut bytes, MemAttrs::DEBUG)
            .expect("a debug read");
        u32::from_le_bytes(bytes)
    }

    fn set(&self, ch: usize, reg: u64, value: u32) {
        self.poke(CH0 + CH_STRIDE * ch as u64 + reg, value);
    }

    fn get(&self, ch: usize, reg: u64) -> u32 {
        self.peek(CH0 + CH_STRIDE * ch as u64 + reg)
    }

    /// Program a channel HAL-style: every configuration register, then `CR`.
    #[allow(clippy::too_many_arguments)]
    fn program(&self, ch: usize, tcr: u32, bndtr: u32, sar: u32, dar: u32, tbr: u32, cr: u32) {
        self.set(ch, TCR, tcr);
        self.set(ch, BNDTR, bndtr);
        self.set(ch, SAR, sar);
        self.set(ch, DAR, dar);
        self.set(ch, BRUR, 0);
        self.set(ch, LAR, 0);
        self.set(ch, TBR, tbr);
        self.set(ch, MAR, 0);
        self.set(ch, MDR, 0);
        self.set(ch, CR, cr);
    }

    fn tick(&self, ticks: u64) {
        let now = Device::current_tick(&self.dev);
        Device::advance_to(&self.dev, now + ticks);
    }

    /// Run through every event, and say how many ticks that took.
    fn finish(&self) -> u64 {
        let start = Device::current_tick(&self.dev);
        for _ in 0..100_000 {
            match Device::next_event_tick(&self.dev) {
                Some(at) => Device::advance_to(&self.dev, at),
                None => return Device::current_tick(&self.dev) - start,
            }
        }
        panic!("it never settles");
    }

    fn put(&self, addr: u32, width: Width, value: u64) {
        self.space
            .write(u64::from(addr), width, value, MemAttrs::DEFAULT)
            .expect("mapped");
    }

    fn byte(&self, addr: u32) -> u8 {
        self.space
            .read(u64::from(addr), Width::U8, MemAttrs::DEFAULT)
            .expect("mapped") as u8
    }

    fn word(&self, addr: u32) -> u32 {
        self.space
            .read(u64::from(addr), Width::U32, MemAttrs::DEFAULT)
            .expect("mapped") as u32
    }

    fn pattern(&self, addr: u32, len: u32) {
        for i in 0..len {
            self.put(addr + i, Width::U8, u64::from(i as u8 ^ 0x5a));
        }
    }
}

const SW: u32 = TCR_SWRM;

fn hash(bytes: &[u8]) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for &b in bytes {
        h = (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
    }
    h
}

fn snapshot(dev: &Mdma) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("mdma", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("mdma", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(dev, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(dev: &Mdma, bytes: &[u8]) {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("mdma", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(dev, &mut chunk.reader()).unwrap();
}

#[test]
fn a_software_block_copies_in_buffers_and_raises_every_flag() {
    let rig = Rig::new();
    rig.pattern(SRC, 40);
    rig.program(
        0,
        SW | BYTES | tlen(16) | trgm(1),
        40,
        SRC,
        DST,
        0,
        CR_EN | CR_CTCIE | CR_TEIE,
    );
    assert_eq!(rig.get(0, ISR) & ISR_CRQA, 0, "no request yet");
    rig.set(0, CR, CR_EN | CR_CTCIE | CR_TEIE | CR_SWRQ);
    assert_ne!(rig.get(0, ISR) & ISR_CRQA, 0, "SWRQ is a request");
    // 16 + 16 + 8 bytes, a tick a byte.
    assert_eq!(rig.finish(), 40);
    for i in 0..40 {
        assert_eq!(rig.byte(DST + i), i as u8 ^ 0x5a, "byte {i}");
    }
    let isr = rig.get(0, ISR);
    assert_eq!(
        isr,
        ISR_TCIF | ISR_BTIF | ISR_BRTIF | ISR_CTCIF,
        "every flag but TEIF, and CRQA down"
    );
    assert_eq!(rig.get(0, CR) & CR_EN, 0, "the channel switched itself off");
    assert_eq!(rig.get(0, BNDTR) & 0x1ffff, 0);
    assert_eq!(rig.get(0, SAR), SRC + 40);
    assert_eq!(rig.peek(GISR0), 1, "CTCIE: channel 0's bit");
    assert!(rig.irq());
    rig.set(0, IFCR, 0x1f);
    assert_eq!(rig.get(0, ISR), 0);
    assert_eq!(rig.peek(GISR0), 0);
    assert!(!rig.irq());
}

#[test]
fn a_buffer_trigger_moves_one_buffer_a_request() {
    let rig = Rig::new();
    rig.pattern(SRC, 24);
    rig.program(
        3,
        SW | BYTES | tlen(8) | trgm(0),
        24,
        SRC,
        DST,
        0,
        CR_EN | CR_TCIE,
    );
    rig.set(3, CR, CR_EN | CR_TCIE | CR_SWRQ);
    rig.finish();
    assert_eq!(rig.get(3, BNDTR) & 0x1ffff, 16, "one buffer");
    assert_eq!(rig.get(3, ISR), ISR_TCIF);
    assert_eq!(rig.peek(GISR0), 1 << 3);
    assert_eq!(rig.byte(DST + 7), 7 ^ 0x5a);
    assert_eq!(rig.byte(DST + 8), 0, "and no further");
    for _ in 0..2 {
        rig.set(3, CR, CR_EN | CR_TCIE | CR_SWRQ);
        rig.finish();
    }
    assert_eq!(rig.get(3, ISR) & ISR_CTCIF, ISR_CTCIF);
    assert_eq!(rig.byte(DST + 23), 23 ^ 0x5a);
}

#[test]
fn a_repeated_block_steps_its_addresses_by_brur() {
    // Three rows of eight bytes from a sixteen-byte stride, packed tight.
    let rig = Rig::new();
    rig.pattern(SRC, 48);
    let bndtr = 8 | (2 << 20);
    rig.program(
        1,
        SW | BYTES | tlen(8) | trgm(2),
        bndtr,
        SRC,
        DST,
        0,
        CR_EN | CR_BRTIE,
    );
    rig.set(1, BRUR, 8); // SUV 8, DUV 0 -- refused: the channel is enabled
    assert_eq!(rig.get(1, BRUR), 0, "configuration is read-only while EN");
    rig.set(1, CR, 0);
    rig.set(1, BRUR, 8);
    rig.set(1, IFCR, 0x1f);
    rig.set(1, CR, CR_EN | CR_BRTIE | CR_SWRQ);
    assert_eq!(rig.finish(), 24);
    for row in 0..3 {
        for i in 0..8 {
            assert_eq!(
                rig.byte(DST + row * 8 + i),
                (row * 16 + i) as u8 ^ 0x5a,
                "row {row}, byte {i}"
            );
        }
    }
    assert_eq!(rig.get(1, BNDTR), 0, "BRC and BNDT both spent");
    assert_ne!(rig.get(1, ISR) & ISR_BRTIF, 0);
    assert!(rig.irq());
}

#[test]
fn a_linked_list_reloads_the_channel_from_memory() {
    let rig = Rig::new();
    rig.pattern(SRC, 64);
    // The second node: 8 bytes from SRC + 32 to DST + 100, the end of the
    // list, with a mask write.
    let node = [
        SW | BYTES | tlen(4) | trgm(3),
        8,
        SRC + 32,
        DST + 100,
        0,
        0,
        0,
        0,
        DST + 200,
        0xfeed_f00d,
    ];
    for (i, w) in node.iter().enumerate() {
        rig.put(LIST + 4 * i as u32, Width::U32, u64::from(*w));
    }
    rig.program(2, SW | BYTES | tlen(4) | trgm(3), 12, SRC, DST, 0, 0);
    rig.set(2, LAR, LIST);
    rig.set(2, CR, CR_EN | CR_CTCIE | CR_SWRQ);
    rig.finish();
    for i in 0..12 {
        assert_eq!(rig.byte(DST + i), i as u8 ^ 0x5a);
    }
    for i in 0..8 {
        assert_eq!(rig.byte(DST + 100 + i), (32 + i) as u8 ^ 0x5a);
    }
    assert_eq!(rig.word(DST + 200), 0xfeed_f00d, "the mask write");
    assert_eq!(rig.get(2, LAR), 0, "the last node's LAR");
    assert_eq!(rig.get(2, ISR) & ISR_CTCIF, ISR_CTCIF);
    assert_eq!(rig.get(2, CR) & CR_EN, 0);
}

#[test]
fn a_hardware_request_is_served_while_it_stands() {
    let rig = Rig::new();
    rig.pattern(SRC, 64);
    rig.program(7, BYTES | tlen(4) | trgm(0), 64, SRC, DST, 17, CR_EN);
    assert_eq!(
        Device::next_event_tick(&rig.dev),
        None,
        "no request, no work"
    );
    rig.dev.set_request(17, Level::High);
    assert_eq!(
        Device::next_event_tick(&rig.dev),
        Some(Device::current_tick(&rig.dev) + 4)
    );
    rig.tick(12);
    assert_eq!(rig.get(7, BNDTR) & 0x1ffff, 64 - 12, "three buffers");
    rig.dev.set_request(17, Level::Low);
    rig.tick(100);
    assert_eq!(rig.get(7, BNDTR) & 0x1ffff, 64 - 12, "none without it");
    assert_eq!(Device::next_event_tick(&rig.dev), None);
    // A pin it is not listening to does nothing.
    rig.dev.set_request(18, Level::High);
    rig.tick(100);
    assert_eq!(rig.get(7, BNDTR) & 0x1ffff, 64 - 12);
    // Through the wire, as a board drives it.
    let pin = Device::sink(&rig.dev, "req17", &[WireId::new(3)]).expect("req17");
    pin.sink.set_level(WireId::new(3), 0, Level::High);
    rig.finish();
    assert_eq!(rig.get(7, BNDTR) & 0x1ffff, 0);
    assert_eq!(rig.byte(DST + 63), 63 ^ 0x5a);
    assert!(Device::sink(&rig.dev, "req64", &[WireId::new(4)]).is_none());
}

#[test]
fn software_mode_ignores_the_pin() {
    let rig = Rig::new();
    rig.program(0, SW | BYTES | tlen(4) | trgm(0), 8, SRC, DST, 5, CR_EN);
    rig.dev.set_request(5, Level::High);
    rig.tick(100);
    assert_eq!(rig.get(0, BNDTR), 8);
}

#[test]
fn bytes_pack_into_words_at_a_fixed_destination() {
    // What the JPEG input channel does: bytes from memory, words into DIR.
    let rig = Rig::new();
    rig.pattern(SRC, 10);
    let tcr = SW | SINC_INC | ssize(0) | dsize(2) | tlen(32) | PKE | trgm(1);
    rig.program(4, tcr, 10, SRC, DST, 0, CR_EN | CR_SWRQ);
    // Ten byte reads, three word writes: the busier side is the reads.
    assert_eq!(rig.finish(), 10);
    assert_eq!(rig.get(4, DAR), DST, "a fixed destination");
    // The last write is the partial word, zero-padded.
    assert_eq!(
        rig.word(DST),
        u32::from_le_bytes([8 ^ 0x5a, 9 ^ 0x5a, 0, 0])
    );
}

#[test]
fn unpacked_items_follow_pam() {
    let rig = Rig::new();
    rig.put(SRC, Width::U16, 0x8001);
    rig.put(SRC + 2, Width::U16, 0x1234);
    let base = SW | SINC_INC | DINC_INC | ssize(1) | dsize(2) | sincos(1) | dincos(2) | tlen(4);
    for (p, want) in [
        (0, [0x0000_8001, 0x0000_1234]),
        (1, [0xffff_8001, 0x0000_1234]),
        (2, [0x8001_0000, 0x1234_0000]),
    ] {
        rig.program(5, base | pam(p) | trgm(1), 4, SRC, DST, 0, CR_EN | CR_SWRQ);
        rig.finish();
        assert_eq!([rig.word(DST), rig.word(DST + 4)], want, "PAM {p}");
    }
    // Narrower: a word's low half, or with PAM 10 its high half.
    rig.put(SRC, Width::U32, 0xaabb_ccdd);
    let narrow = SW | SINC_INC | DINC_INC | ssize(2) | dsize(1) | sincos(2) | dincos(1) | tlen(4);
    rig.program(5, narrow | trgm(1), 4, SRC, DST, 0, CR_EN | CR_SWRQ);
    rig.finish();
    assert_eq!(rig.word(DST) & 0xffff, 0xccdd);
    rig.program(
        5,
        narrow | pam(2) | trgm(1),
        4,
        SRC,
        DST,
        0,
        CR_EN | CR_SWRQ,
    );
    rig.finish();
    assert_eq!(rig.word(DST) & 0xffff, 0xaabb);
}

#[test]
fn the_exchanges_swap_bytes_and_half_words() {
    let rig = Rig::new();
    rig.put(SRC, Width::U32, 0x1122_3344);
    let tcr = SW | SINC_INC | DINC_INC | ssize(2) | dsize(2) | sincos(2) | dincos(2) | tlen(4);
    rig.program(0, tcr | trgm(1), 4, SRC, DST, 0, CR_EN | CR_BEX | CR_SWRQ);
    rig.finish();
    assert_eq!(rig.word(DST), 0x2211_4433, "BEX");
    rig.program(0, tcr | trgm(1), 4, SRC, DST, 0, CR_EN | CR_HEX | CR_SWRQ);
    rig.finish();
    assert_eq!(rig.word(DST), 0x3344_1122, "HEX");
}

#[test]
fn a_bus_error_is_teif_with_the_address_in_esr() {
    let rig = Rig::new();
    rig.program(
        6,
        SW | BYTES | tlen(4) | trgm(1),
        8,
        SRC,
        HOLE + 0x45,
        0,
        CR_EN | CR_TEIE | CR_SWRQ,
    );
    rig.finish();
    let isr = rig.get(6, ISR);
    assert_eq!(isr & (ISR_TEIF | ISR_CTCIF), ISR_TEIF);
    assert_eq!(rig.get(6, ESR), 0x45 | ESR_TED, "TEA and a write");
    assert_eq!(rig.get(6, CR) & CR_EN, 0);
    assert!(rig.irq());
    rig.set(6, IFCR, ISR_TEIF);
    assert_eq!(rig.get(6, ESR), 0, "CTEIF clears ESR too");
    // A link-node load that faults says so.
    rig.program(6, SW | BYTES | tlen(4) | trgm(3), 4, SRC, DST, 0, 0);
    rig.set(6, LAR, HOLE);
    rig.set(6, CR, CR_EN | CR_SWRQ);
    rig.finish();
    assert_eq!(rig.get(6, ESR) & ESR_TELD, ESR_TELD);
}

#[test]
fn switching_a_channel_off_aborts_it_with_ctcif() {
    let rig = Rig::new();
    rig.program(
        0,
        BYTES | tlen(4) | trgm(0),
        64,
        SRC,
        DST,
        17,
        CR_EN | CR_CTCIE,
    );
    rig.dev.set_request(17, Level::High);
    rig.tick(8);
    rig.set(0, CR, CR_CTCIE);
    assert_eq!(rig.get(0, ISR) & ISR_CTCIF, ISR_CTCIF);
    assert!(rig.irq());
    let left = rig.get(0, BNDTR);
    rig.tick(100);
    assert_eq!(rig.get(0, BNDTR), left, "nothing after");
}

#[test]
fn the_higher_priority_channel_goes_first() {
    let rig = Rig::new();
    rig.pattern(SRC, 16);
    let tcr = SW | BYTES | tlen(4) | trgm(1);
    rig.program(0, tcr, 8, SRC, DST, 0, CR_EN);
    rig.program(9, tcr, 8, SRC + 8, DST + 8, 0, CR_EN | (3 << 6));
    rig.set(0, CR, CR_EN | CR_SWRQ);
    rig.set(9, CR, CR_EN | (3 << 6) | CR_SWRQ);
    rig.tick(8);
    assert_eq!(rig.get(9, BNDTR) & 0x1ffff, 0, "PL 3 first");
    assert_eq!(rig.get(0, BNDTR) & 0x1ffff, 8);
    rig.finish();
    assert_eq!(rig.get(0, BNDTR) & 0x1ffff, 0);
}

#[test]
fn a_debug_read_changes_nothing_and_a_debug_write_is_refused() {
    let rig = Rig::new();
    rig.program(
        0,
        SW | BYTES | tlen(4) | trgm(1),
        8,
        SRC,
        DST,
        0,
        CR_EN | CR_SWRQ,
    );
    let now = Device::current_tick(&rig.dev);
    let regs: Vec<u32> = (0..WINDOW / 4).map(|i| rig.peek_debug(i * 4)).collect();
    let again: Vec<u32> = (0..WINDOW / 4).map(|i| rig.peek_debug(i * 4)).collect();
    assert_eq!(regs, again);
    assert_eq!(Device::current_tick(&rig.dev), now);
    assert!(
        rig.regs
            .write(CH0 + CR, &0u32.to_le_bytes(), MemAttrs::DEBUG)
            .is_err()
    );
    assert_eq!(rig.get(0, CR) & CR_EN, CR_EN);
}

#[test]
fn a_snapshot_mid_transfer_round_trips_to_the_same_state_hash() {
    let saved = Rig::new();
    saved.pattern(SRC, 64);
    saved.program(
        2,
        SW | BYTES | tlen(8) | trgm(1),
        64,
        SRC,
        DST,
        0,
        CR_EN | CR_CTCIE | CR_SWRQ,
    );
    saved.tick(21);
    let bytes = snapshot(&saved.dev);

    let restored = Rig::new();
    restore(&restored.dev, &bytes);
    assert_eq!(
        hash(&snapshot(&restored.dev)),
        hash(&bytes),
        "the state hash"
    );
    let image = |rig: &Rig| -> Vec<u32> { (0..0x110).map(|i| rig.peek_debug(i * 4)).collect() };
    assert_eq!(image(&saved), image(&restored));
    assert_eq!(
        Device::next_event_tick(&saved.dev),
        Device::next_event_tick(&restored.dev)
    );
    restored.pattern(SRC, 64);
    assert_eq!(saved.finish(), restored.finish());
    assert_eq!(hash(&snapshot(&saved.dev)), hash(&snapshot(&restored.dev)));
    assert!(restored.irq());
    assert_eq!(restored.byte(DST + 63), 63 ^ 0x5a);
    assert_eq!(restored.byte(DST), 0, "and did not start over");
}

#[test]
fn a_reset_puts_everything_back_but_time() {
    let rig = Rig::new();
    rig.program(
        0,
        SW | BYTES | tlen(8) | trgm(1),
        64,
        SRC,
        DST,
        0,
        CR_EN | CR_SWRQ,
    );
    rig.tick(5);
    Device::reset(&rig.dev, ResetKind::Cold);
    assert_eq!(rig.get(0, CR), 0);
    assert_eq!(rig.get(0, TCR), 0);
    assert_eq!(Device::current_tick(&rig.dev), 5);
    assert_eq!(Device::next_event_tick(&rig.dev), None);
}

#[test]
fn a_gated_controller_reads_zero_and_waits() {
    let rig = Rig::new();
    let pin = Device::sink(&rig.dev, gate::ENABLE_PIN, &[WireId::new(9)]).expect("enable");
    pin.sink.set_level(WireId::new(9), 0, Level::High);
    rig.program(
        0,
        SW | BYTES | tlen(8) | trgm(1),
        16,
        SRC,
        DST,
        0,
        CR_EN | CR_SWRQ,
    );
    pin.sink.set_level(WireId::new(9), 0, Level::Low);
    assert_eq!(rig.get(0, CR), 0, "MDMAEN clear: reads zero");
    rig.tick(100);
    pin.sink.set_level(WireId::new(9), 0, Level::High);
    assert_eq!(rig.get(0, BNDTR) & 0x1ffff, 16, "no clock, no bytes");
    assert_eq!(rig.finish(), 16);
}

#[test]
fn the_class_is_registrable_and_agrees_with_its_schema() {
    let mut reg = Registry::new();
    register(&mut reg).unwrap();
    assert!(register(&mut reg).is_err());
    let device = reg.create(CLASS_NAME, &Props::new()).unwrap();
    assert_eq!(device.class().name, CLASS_NAME);
    let schema = schema();
    assert_eq!(
        schema.port_named(IRQ_PIN).map(|p| p.dir),
        Some(PortDir::Out)
    );
    assert_eq!(schema.port_named("req17").map(|p| p.dir), Some(PortDir::In));
    assert!(schema.port_named(gate::ENABLE_PIN).is_some());
    let dev = Mdma::new_controller();
    assert!(Device::is_lazy(&dev));
    assert_eq!(Device::region(&dev, "").map(|r| r.len()), Some(WINDOW));
}
