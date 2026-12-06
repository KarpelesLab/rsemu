use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireIdAllocator};

fn w(g: &Gpio, off: u64, v: u32) {
    g.regs
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r(g: &Gpio, off: u64) -> u32 {
    let mut b = [0u8; 4];
    g.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(b)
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

fn probe(g: &Gpio, port: &str) -> Arc<Probe> {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    g.connect(port, WireSource::new(wire, id)).unwrap();
    g.announce(port);
    probe
}

fn up(p: &Probe) -> bool {
    p.level.load(Ordering::Relaxed) != 0
}

#[test]
fn past_the_registers_the_page_reads_the_block_name() {
    let g = Gpio::with_pulls(0);
    let mut word = [0u8; 4];
    for at in [0xb4, 0xe4, 0xf0, 0xffc] {
        g.regs.read(at, &mut word, MemAttrs::DEFAULT).unwrap();
        assert_eq!(u32::from_le_bytes(word), UNIMPLEMENTED, "{at:#x}");
        assert_eq!(&word, b"oipg", "\"gpio\" as a little-endian word");
    }
    g.regs
        .write(0xf0, &[1, 2, 3, 4], MemAttrs::DEFAULT)
        .unwrap();
    g.regs.read(0xf0, &mut word, MemAttrs::DEFAULT).unwrap();
    assert_eq!(
        u32::from_le_bytes(word),
        UNIMPLEMENTED,
        "writes are ignored"
    );
}

#[test]
fn reset_levels_are_table_6_31s_pulls() {
    let g = Gpio::with_pulls(DEFAULT_PULL_UPS);
    assert_eq!(r(&g, GPLEV0), 0x0000_01ff);
    assert_eq!(r(&g, 0x38), 0x003f_c01c);
    for off in [GPFSEL0, 0x04, 0x08, 0x0c, 0x10, GPFSEL5] {
        assert_eq!(r(&g, off), 0, "every pin resets to input");
    }
}

#[test]
fn an_output_pin_drives_and_reads_its_latch() {
    let g = Gpio::with_pulls(0);
    let out = probe(&g, "out47");
    // GPIO 47: FSEL47 is bits 23:21 of GPFSEL4.
    w(&g, GPSET0 + 4, 1 << 15);
    assert!(!g.level(47), "an input ignores the latch");
    w(&g, 0x10, 0b001 << 21);
    assert_eq!(g.function(47), FSEL_OUTPUT);
    assert!(g.level(47), "the last set/clear takes effect");
    assert!(up(&out));
    w(&g, GPCLR0 + 4, 1 << 15);
    assert!(!g.level(47));
    assert!(!up(&out));
    assert_eq!(r(&g, GPSET0), 0, "write-only");
}

#[test]
fn function_codes_decode_as_the_alternate_table() {
    let g = Gpio::with_pulls(0);
    w(&g, 0x04, 0b100 << 12 | 0b100 << 15); // GPIO 14/15: ALT0 (TXD0/RXD0)
    assert_eq!(g.function(14), 0b100);
    assert_eq!(g.function(15), 0b100);
    assert_eq!(g.function(16), 0);
    w(&g, GPFSEL5, u32::MAX);
    assert_eq!(r(&g, GPFSEL5), 0xfff, "only pins 50-53 exist");
}

#[test]
fn edges_latch_in_eds_and_raise_the_bank_and_shared_lines() {
    let g = Gpio::with_pulls(0);
    let irqs: Vec<_> = IRQ_PINS.iter().map(|p| probe(&g, p)).collect();
    w(&g, GPFEN0, 1 << 17);
    g.set_input(17, true);
    assert_eq!(r(&g, GPEDS0), 0, "a rising edge, falling enabled");
    g.set_input(17, false);
    assert_eq!(r(&g, GPEDS0), 1 << 17);
    assert!(up(&irqs[0]) && !up(&irqs[1]) && up(&irqs[2]) && up(&irqs[3]));
    w(&g, GPEDS0, 1 << 17);
    assert_eq!(r(&g, GPEDS0), 0);
    assert!(!up(&irqs[0]) && !up(&irqs[2]));

    w(&g, GPAREN0 + 4, 1 << 8); // pin 40, asynchronous rising
    g.set_input(40, true);
    assert_eq!(r(&g, GPEDS0 + 4), 1 << 8);
    assert!(!up(&irqs[0]) && up(&irqs[1]) && up(&irqs[3]));
}

#[test]
fn a_level_detect_survives_clearing_while_the_level_holds() {
    let g = Gpio::with_pulls(0);
    w(&g, GPLEN0, 1 << 5);
    assert_eq!(r(&g, GPEDS0), 1 << 5, "the pin is low now");
    w(&g, GPEDS0, 1 << 5);
    assert_eq!(r(&g, GPEDS0), 1 << 5, "and still low");
    g.set_input(5, true);
    w(&g, GPEDS0, 1 << 5);
    assert_eq!(r(&g, GPEDS0), 0);
}

#[test]
fn the_pull_sequence_latches_on_the_clock_edge() {
    let g = Gpio::with_pulls(0);
    w(&g, GPPUD, 0b10);
    w(&g, GPPUDCLK0, 1 << 4);
    assert!(g.level(4), "pulled up");
    w(&g, GPPUD, 0); // step 5, the clock still asserted
    assert!(g.level(4), "no new edge, no change");
    w(&g, GPPUDCLK0, 0);
    assert!(g.level(4));
    w(&g, GPPUD, 0b01);
    w(&g, GPPUDCLK0, 1 << 4);
    assert!(!g.level(4), "pulled down");
    // A warm reset keeps the pull; a power-on restores the table's.
    w(&g, GPPUD, 0b10);
    w(&g, GPPUDCLK0, 0);
    w(&g, GPPUDCLK0, 1 << 4);
    g.reset(ResetKind::Warm);
    assert!(g.level(4));
    g.reset(ResetKind::Cold);
    assert!(!g.level(4));
}

#[test]
fn a_wired_input_reads_its_net_not_its_pull() {
    let g = Gpio::with_pulls(1 << 2);
    let pin = g.sink("in2", &[]).unwrap();
    assert!(!g.level(2), "a fresh net idles low");
    pin.sink.set_level(WireId(0), pin.line, Level::High);
    assert!(g.level(2));
}

#[test]
fn a_debug_write_is_refused() {
    let g = Gpio::with_pulls(0);
    assert!(
        g.regs
            .write(GPFSEL0, &[1, 0, 0, 0], MemAttrs::DEBUG)
            .is_err()
    );
    assert_eq!(r(&g, GPFSEL0), 0);
}

#[test]
fn state_round_trips() {
    let save = |d: &Gpio| {
        let mut shape = MachineShape::new();
        shape.add_device("g", CLASS_NAME).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut c = wr.chunk("g", CLASS_NAME, STATE_VERSION).unwrap();
            d.save(&mut c).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let g = Gpio::with_pulls(DEFAULT_PULL_UPS);
    w(&g, 0x08, 0b001 << 15); // GPIO 25 output
    w(&g, GPSET0, 1 << 25);
    w(&g, GPREN0, 1 << 3);
    w(&g, GPHEN0 + 4, 1);
    g.set_input(3, true);
    let bytes = save(&g);
    let other = Gpio::with_pulls(DEFAULT_PULL_UPS);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("g", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    assert_eq!(save(&other), bytes);
    assert_eq!(r(&other, GPLEV0), r(&g, GPLEV0));
    assert_eq!(r(&other, GPEDS0), r(&g, GPEDS0));
    assert_eq!(other.irqs(), g.irqs());
}
