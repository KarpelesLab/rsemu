use super::*;
use crate::bus::spi::{Format, SpiSlave};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

/// A slave that answers each byte with its complement and records the
/// select edges.
#[derive(Debug, Default)]
struct Echo {
    log: Mutex<alloc::vec::Vec<i32>>,
}

impl SpiSlave for Echo {
    fn format(&self) -> Format {
        Format::default()
    }
    fn select(&self, selected: bool) {
        self.log.lock().push(if selected { -1 } else { -2 });
    }
    fn transfer(&self, mosi: u32) -> u32 {
        self.log.lock().push(mosi as i32);
        !mosi & 0xff
    }
}

fn w(h: &Hspi, off: u64, v: u32) {
    h.regs
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r(h: &Hspi, off: u64) -> u32 {
    let mut b = [0u8; 4];
    h.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(b)
}

fn channel() -> (Hspi, Arc<Echo>) {
    let bus = Arc::new(SpiBus::new());
    let echo = Arc::new(Echo::default());
    bus.attach(ChipSelect(0), Arc::clone(&echo) as Arc<dyn SpiSlave>)
        .unwrap();
    (Hspi::with_bus(Some(bus), ChipSelect(0)), echo)
}

#[test]
fn every_byte_sent_brings_one_back() {
    let (h, echo) = channel();
    // Software select, asserted; FIFOs on.
    w(&h, SPSCR, SPSCR_SOFT_SS | SPSCR_FFEN | 1);
    assert_ne!(r(&h, SPSR) & SPSR_RXEMPTY, 0);
    for b in [0x02, 0x80, 0x01, 0x83] {
        assert_eq!(r(&h, SPSR) & SPSR_TXFULL, 0);
        w(&h, TBR, b);
    }
    assert_eq!(r(&h, SPSR) & SPSR_RXEMPTY, 0);
    assert_ne!(r(&h, SPSR) & SPSR_RXHALF, 0, "four in the receive FIFO");
    let back: alloc::vec::Vec<u32> = (0..4).map(|_| r(&h, RBR)).collect();
    assert_eq!(back, [0xfd, 0x7f, 0xfe, 0x7c]);
    assert_ne!(r(&h, SPSR) & SPSR_RXEMPTY, 0);
    assert_eq!(*echo.log.lock(), [-1, 0x02, 0x80, 0x01, 0x83]);
    w(&h, SPSCR, SPSCR_SOFT_SS | SPSCR_SS_LEVEL | SPSCR_FFEN);
    assert_eq!(echo.log.lock().last(), Some(&-2), "bit 6 deselects");
}

#[test]
fn the_interrupt_follows_only_enabled_conditions() {
    let (h, _) = channel();
    w(&h, SPSCR, SPSCR_FFEN | 1);
    assert!(!h.irq_asserted(), "nothing enabled");
    w(&h, TBR, 0x55);
    assert!(!h.irq_asserted(), "a byte waiting is not enough by itself");
    w(&h, SPSCR, SPSCR_FFEN | 1 | SPSCR_RXNE_IE);
    assert!(h.irq_asserted(), "not-empty, enabled");
    r(&h, RBR);
    assert!(!h.irq_asserted(), "reading it back drops the line");
    w(
        &h,
        SPSCR,
        SPSCR_FFEN | 1 | SPSCR_TXHALF_IE | SPSCR_RXHALF_IE,
    );
    assert!(h.irq_asserted(), "an empty transmitter is under half");
}

#[test]
fn a_ninth_unread_byte_overruns() {
    let (h, _) = channel();
    w(&h, SPSCR, SPSCR_FFEN | 1);
    for b in 0..9 {
        w(&h, TBR, b);
    }
    assert_ne!(r(&h, SPSR) & SPSR_RXOO, 0);
    w(&h, SPSR, r(&h, SPSR) & 0x7e7);
    assert_eq!(r(&h, SPSR) & SPSR_RXOO, 0, "cleared by writing 0");
    w(&h, SPSCR, 1);
    assert_ne!(r(&h, SPSR) & SPSR_RXEMPTY, 0, "dropping FFEN flushes");
}

#[test]
fn hardware_select_spans_the_transfer() {
    let (h, echo) = channel();
    w(&h, SPSCR, SPSCR_FFEN | 1);
    w(&h, TBR, 0xaa);
    w(&h, SPSCR, SPSCR_FFEN | 1 | SPSCR_RXNE_IE);
    r(&h, RBR);
    w(&h, SPSCR, SPSCR_FFEN | 1);
    assert_eq!(*echo.log.lock(), [-1, 0xaa, -2]);
}

#[test]
fn nothing_on_the_bus_reads_all_ones() {
    let h = Hspi::with_bus(None, ChipSelect(0));
    w(&h, SPSCR, SPSCR_FFEN | 1);
    w(&h, TBR, 0x12);
    assert_eq!(r(&h, RBR), 0xff);
}

#[test]
fn a_debugger_read_of_the_receive_buffer_pops_nothing() {
    let (h, _) = channel();
    w(&h, SPSCR, SPSCR_FFEN | 1);
    w(&h, TBR, 0x0f);
    let mut b = [0u8; 4];
    h.regs.read(RBR, &mut b, MemAttrs::DEBUG).unwrap();
    assert_eq!(b[0], 0xf0);
    assert_eq!(r(&h, SPSR) & SPSR_RXEMPTY, 0, "still there");
}

#[test]
fn a_snapshot_round_trips() {
    let (h, _) = channel();
    w(&h, SPCR, 0xce);
    w(&h, SPSCR, SPSCR_SOFT_SS | SPSCR_FFEN | 1);
    w(&h, TBR, 0x01);
    w(&h, TBR, 0x02);
    let save = |h: &Hspi| {
        let mut shape = MachineShape::new();
        shape.add_device("hspi", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("hspi", CLASS.name, CLASS.version).unwrap();
            h.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&h);
    let (back, _) = channel();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("hspi", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let want = h.regs.state.lock().clone();
    assert_eq!(*back.regs.state.lock(), want);
    assert_eq!(save(&back), bytes);
}
