use super::*;
use crate::bus::spi::{Format, SpiSlave};
use crate::core::space::{RamStore, Region as SpaceRegion};
use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

/// A slave that records what it is sent and answers a counter.
#[derive(Debug, Default)]
struct Recorder {
    seen: Mutex<Vec<u8>>,
    frames: Mutex<u32>,
    next: Mutex<u8>,
}

impl SpiSlave for Recorder {
    fn format(&self) -> Format {
        Format::default()
    }
    fn select(&self, selected: bool) {
        if selected {
            *self.frames.lock() += 1;
        }
    }
    fn transfer(&self, mosi: u32) -> u32 {
        self.seen.lock().push(mosi as u8);
        let mut n = self.next.lock();
        *n = n.wrapping_add(1);
        u32::from(*n)
    }
}

fn rig(layout: Layout) -> (Spi, Arc<Recorder>) {
    let bus = Arc::new(SpiBus::new());
    let rec = Arc::new(Recorder::default());
    bus.attach(ChipSelect(0), Arc::clone(&rec) as Arc<dyn SpiSlave>)
        .unwrap();
    (Spi::with_bus(layout, bus), rec)
}

fn w(s: &Spi, off: u32, v: u32) {
    Regs(Arc::clone(&s.shared)).write(off, v, !0);
}

#[test]
fn a_user_transaction_sends_command_address_and_buffer() {
    let (s, rec) = rig(Layout::Esp32);
    let m = ESP32_MAP;
    // 8-bit command 0x2c, 24-bit address 0x123456 (MSB-aligned), 3
    // bytes of data.
    w(&s, m.user, (1 << 31) | (1 << 30) | (1 << 27));
    w(&s, m.user1, 23 << 26);
    w(&s, m.user2, (7 << 28) | 0x2c);
    w(&s, m.addr, 0x1234_5600);
    w(&s, m.dlen.0, 23);
    w(&s, m.w0, 0x00cc_bbaa);
    let done = Probe::new();
    s.connect("irq", probe_wire(&done)).unwrap();
    w(&s, 0, 1 << 18);
    assert_eq!(*rec.seen.lock(), [0x2c, 0x12, 0x34, 0x56, 0xaa, 0xbb, 0xcc]);
    assert_eq!(*rec.frames.lock(), 1, "one chip-select assertion");
    assert_eq!(s.peek(0), 0, "SPI_USR clears");
    assert_ne!(s.peek(0x38) & TRANS_DONE, 0);
    assert!(done.high(), "INT_EN bit 4 resets set");
}

#[test]
fn a_read_lands_in_the_buffer_and_the_s3_raises_trans_done() {
    let (s, _rec) = rig(Layout::Esp32S3);
    let m = S3_MAP;
    w(&s, m.user, 1 << 28);
    w(&s, m.dlen.1, 31);
    w(&s, 0x34, S3_TRANS_DONE);
    let irq = Probe::new();
    s.connect("irq", probe_wire(&irq)).unwrap();
    w(&s, 0, 1 << 24);
    assert_eq!(s.peek(m.w0), 0x0403_0201);
    assert!(irq.high());
    w(&s, 0x38, S3_TRANS_DONE);
    assert!(!irq.high());
}

#[test]
fn the_flash_commands_send_the_standard_opcodes() {
    let (s, rec) = rig(Layout::Esp32S3Mem);
    let m = S3_MEM_MAP;
    w(&s, 0, 1 << 30);
    w(&s, m.addr, (2 << 24) | 0x01_0203);
    w(&s, m.w0, 0xbeef);
    w(&s, 0, 1 << 25);
    w(&s, 0, 1 << 24);
    assert_eq!(
        *rec.seen.lock(),
        [
            0x06, 0x02, 0x01, 0x02, 0x03, 0xef, 0xbe, 0x20, 0x01, 0x02, 0x03
        ]
    );
    w(&s, 0, 1 << 27);
    assert_eq!(s.peek(0x2c) & 0xff, u32::from(*rec.next.lock()));
    assert_eq!(s.peek(0), 0);
    // A user-mode program or erase sets SPI_MEM_FLASH_PE (bit 17) with
    // SPI_MEM_USR, and ESP-IDF waits for the whole register to clear.
    w(&s, 0, (1 << 18) | (1 << 17));
    assert_eq!(s.peek(0), 0, "SPI_MEM_FLASH_PE clears with SPI_MEM_USR");
}

#[test]
fn the_esp32_spi_dma_walks_an_out_link() {
    let (s, rec) = rig(Layout::Esp32);
    let ram = Arc::new(RamStore::new(0x1_0000));
    let space = Arc::new(AddressSpace::new("mem", 32));
    space
        .topology()
        .map(SpaceRegion::ram("dram", Arc::clone(&ram)), 0x3ffb_0000)
        .unwrap();
    s.attach_space(Arc::clone(&space), RequesterId(3));
    // Two descriptors: 2 bytes, then 3 bytes with eof, owner = DMA.
    let d0 = 0x3ffb_0100u32;
    let d1 = 0x3ffb_0110u32;
    let put = |at: u32, v: u32| {
        ram.write_at(u64::from(at - 0x3ffb_0000), &v.to_le_bytes())
            .unwrap()
    };
    put(d0, (1 << 31) | (2 << 12) | 4);
    put(d0 + 4, 0x3ffb_0200);
    put(d0 + 8, d1);
    put(d1, (1 << 31) | (1 << 30) | (3 << 12) | 4);
    put(d1 + 4, 0x3ffb_0204);
    put(d1 + 8, 0);
    ram.write_at(0x200, &[1, 2, 0, 0, 3, 4, 5]).unwrap();
    let m = ESP32_MAP;
    w(&s, m.user, 1 << 27);
    w(&s, m.dlen.0, 39);
    w(&s, DMA_OUT_LINK, LINK_START | (d0 & 0xf_ffff));
    w(&s, 0, 1 << 18);
    assert_eq!(*rec.seen.lock(), [1, 2, 3, 4, 5]);
    let mut b = [0u8; 4];
    ram.read_at(0x100, &mut b).unwrap();
    assert_eq!(u32::from_le_bytes(b) >> 31, 0, "owner handed back");
    assert_eq!(s.peek(DMA_INT_RAW) & OUT_TOTAL_EOF, OUT_TOTAL_EOF);
    assert_eq!(s.peek(DMA_OUT_LINK) & LINK_START, 0);
}

#[test]
fn a_snapshot_round_trips() {
    let (s, _) = rig(Layout::Esp32);
    w(&s, ESP32_MAP.w0 + 8, 0x1234);
    w(&s, DMA_INT_ENA, 0x40);
    let (restored, _) = rig(Layout::Esp32);
    snapshot_round_trip(&s, &restored, CLASS_NAME, STATE_VERSION);
    assert_eq!(restored.peek(ESP32_MAP.w0 + 8), 0x1234);
}
