use super::*;
use crate::bus::spi::{Format, SpiSlave};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};

/// Answers each word with its complement; logs selects as -1/-2.
#[derive(Debug, Default)]
struct Echo {
    log: Mutex<Vec<i64>>,
}

impl SpiSlave for Echo {
    fn format(&self) -> Format {
        Format::default()
    }
    fn select(&self, selected: bool) {
        self.log.lock().push(if selected { -1 } else { -2 });
    }
    fn transfer(&self, mosi: u32) -> u32 {
        self.log.lock().push(i64::from(mosi));
        !mosi
    }
}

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

fn master() -> (Spi, Arc<Echo>, Vec<Arc<Probe>>) {
    let bus = Arc::new(SpiBus::new());
    let echo = Arc::new(Echo::default());
    bus.attach(ChipSelect(0), Arc::clone(&echo) as Arc<dyn SpiSlave>)
        .unwrap();
    let spi = Spi::with_bus(Some(bus));
    let ids = WireIdAllocator::new();
    let mut probes = Vec::new();
    for pin in PINS {
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        spi.connect(pin, WireSource::new(wire, id)).unwrap();
        probes.push(probe);
    }
    (spi, echo, probes)
}

fn level(p: &Probe) -> u32 {
    p.level.load(Ordering::Relaxed)
}

fn w(s: &Spi, off: u64, v: u32) {
    s.regs
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r(s: &Spi, off: u64) -> u32 {
    let mut b = [0u8; 4];
    s.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(b)
}

#[test]
fn registers_come_out_of_reset_with_the_document_values() {
    let (s, _, _) = master();
    assert_eq!(r(&s, CS), CS_REN | CS_TXD);
    assert_eq!(r(&s, LTOH), 1);
    assert_eq!(r(&s, DC), DC_RESET);
}

#[test]
fn a_polled_transfer_exchanges_every_byte() {
    let (s, echo, _) = master();
    w(&s, CS, CS_TA | CS_CLEAR_TX | CS_CLEAR_RX);
    for b in [0x9f, 0x00, 0x00] {
        w(&s, FIFO, b);
    }
    assert_ne!(r(&s, CS) & CS_DONE, 0);
    assert_ne!(r(&s, CS) & CS_RXD, 0);
    let back: Vec<u32> = (0..3).map(|_| r(&s, FIFO)).collect();
    assert_eq!(back, [0x60, 0xff, 0xff]);
    assert_eq!(r(&s, CS) & CS_RXD, 0);
    w(&s, CS, 0);
    assert_eq!(*echo.log.lock(), [-1, 0x9f, 0, 0, -2]);
    assert_eq!(r(&s, CS) & CS_DONE, 0, "DONE is 0 with TA clear");
}

#[test]
fn a_gpio_chip_select_selects_while_cs_is_3() {
    let (s, echo, _) = master();
    let pin = s.sink("ce0", &[]).expect("ce0 is an input");
    let id = WireId(0);
    // CS = 3: the block asserts nothing of its own.
    w(&s, CS, CS_TA | 3);
    w(&s, FIFO, 0x11);
    assert_eq!(r(&s, FIFO), 0xff, "nobody selected: MISO floats high");
    pin.sink.set_level(id, pin.line, Level::Low);
    w(&s, FIFO, 0x22);
    assert_eq!(r(&s, FIFO), 0xdd, "the slave behind ce0 answered");
    pin.sink.set_level(id, pin.line, Level::High);
    w(&s, CS, 0);
    assert_eq!(*echo.log.lock(), [-1, 0x22, -2]);
}

#[test]
fn interrupts_follow_done_and_rxr() {
    let (s, _, probes) = master();
    w(&s, CS, CS_INTD | CS_INTR);
    assert_eq!(level(&probes[0]), 0);
    w(&s, CS, CS_INTD | CS_INTR | CS_TA);
    assert_eq!(level(&probes[0]), 1, "TA with nothing to send is DONE");
    assert!(s.irq_asserted());
    w(&s, CS, CS_INTR | CS_TA);
    assert_eq!(level(&probes[0]), 0);
    for i in 0..RXR_LEVEL as u32 {
        w(&s, FIFO, i);
    }
    assert_ne!(r(&s, CS) & CS_RXR, 0);
    assert_eq!(level(&probes[0]), 1, "RXR");
    r(&s, FIFO);
    assert_eq!(level(&probes[0]), 0);
}

#[test]
fn a_full_receive_fifo_stops_the_clock() {
    let (s, echo, _) = master();
    w(&s, CS, CS_TA);
    for i in 0..70 {
        w(&s, FIFO, i);
    }
    assert_ne!(r(&s, CS) & CS_RXF, 0);
    assert_eq!(r(&s, CS) & CS_DONE, 0, "six still waiting");
    let words = |e: &Echo| e.log.lock().iter().filter(|v| **v >= 0).count();
    assert_eq!(words(&echo), 64);
    r(&s, FIFO);
    assert_eq!(words(&echo), 65);
}

#[test]
fn dma_mode_takes_a_configuration_word_then_words() {
    let (s, echo, probes) = master();
    w(&s, CS, CS_DMAEN | CS_ADCS | (1 << 21));
    assert_eq!(level(&probes[1]), 1, "TX DREQ asks for the first word");
    // DLEN 6, TA set, chip select 0.
    w(&s, FIFO, (6 << 16) | CS_TA);
    assert_ne!(r(&s, CS) & CS_TA, 0);
    assert_eq!(r(&s, CS) & (1 << 21), 0, "the word clears CSPOL0 (errata)");
    assert_eq!(r(&s, DLEN), 6);
    w(&s, FIFO, 0x0403_0201);
    assert_eq!(level(&probes[2]), 0, "four bytes is under RDREQ");
    w(&s, FIFO, 0x0807_0605);
    // Six shifted, then ADCS released the select and cleared TA.
    assert_eq!(*echo.log.lock(), [-1, 1, 2, 3, 4, 5, 6, -2]);
    assert_eq!(r(&s, CS) & CS_TA, 0);
    assert_eq!(level(&probes[2]), 1, "finished and not empty");
    assert_eq!(r(&s, FIFO), 0xfbfc_fdfe);
    assert_eq!(r(&s, FIFO), 0x0000_f9fa, "short word pads with zeros");
    assert_eq!(level(&probes[2]), 0);
    // The two bytes past DLEN wait for the next transfer.
    w(&s, DLEN, 2);
    w(&s, CS, CS_DMAEN | CS_TA);
    assert_eq!(&echo.log.lock()[8..], [-1, 7, 8]);
}

#[test]
fn lossi_words_are_nine_bits() {
    let (s, echo, _) = master();
    w(&s, CS, CS_TA | CS_LEN);
    w(&s, FIFO, 0x12a);
    assert_eq!(echo.log.lock()[1], 0x12a);
}

#[test]
fn a_debug_read_of_the_fifo_pops_nothing() {
    let (s, _, _) = master();
    w(&s, CS, CS_TA);
    w(&s, FIFO, 0x0f);
    let mut b = [0u8; 4];
    s.regs.read(FIFO, &mut b, MemAttrs::DEBUG).unwrap();
    assert_eq!(b[0], 0xf0);
    assert_ne!(r(&s, CS) & CS_RXD, 0, "still there");
}

fn snapshot(s: &Spi) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("spi", CLASS_NAME).unwrap();
    let mut wr = StateWriter::new(shape);
    {
        let mut c = wr.chunk("spi", CLASS_NAME, STATE_VERSION).unwrap();
        s.save(&mut c).unwrap();
    }
    wr.to_vec().unwrap()
}

#[test]
fn a_snapshot_round_trips() {
    let (s, _, _) = master();
    w(&s, CLK, 64);
    w(&s, CS, CS_TA | CS_INTD);
    w(&s, FIFO, 0x11);
    w(&s, FIFO, 0x22);
    let bytes = snapshot(&s);
    let (back, echo, probes) = master();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("spi", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let want = s.regs.state.lock().clone();
    assert_eq!(*back.regs.state.lock(), want);
    assert_eq!(snapshot(&back), bytes);
    assert_eq!(level(&probes[0]), 1);
    assert!(
        echo.log.lock().is_empty(),
        "restoring the select is no edge"
    );
    w(&back, CS, 0);
    assert_eq!(*echo.log.lock(), [-2]);
}
