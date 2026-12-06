use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireIdAllocator};

fn port(i: &Intc) -> Port {
    Port {
        shared: Arc::clone(&i.shared),
    }
}

fn w(i: &Intc, off: u64, v: u32) {
    port(i)
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r(i: &Intc, off: u64) -> u32 {
    let mut b = [0u8; 4];
    port(i).read(off, &mut b, MemAttrs::DEFAULT).unwrap();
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

fn probed() -> (Intc, Arc<Probe>, Arc<Probe>) {
    let intc = Intc::with_defaults();
    let ids = WireIdAllocator::new();
    let mut probes = Vec::new();
    for pin in [IRQ_PIN, FIQ_PIN] {
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        intc.connect(pin, WireSource::new(wire, id)).unwrap();
        probes.push(probe);
    }
    let fiq = probes.pop().unwrap();
    let irq = probes.pop().unwrap();
    (intc, irq, fiq)
}

fn up(p: &Probe) -> bool {
    p.level.load(Ordering::Relaxed) != 0
}

#[test]
fn only_enabled_sources_are_pending_and_raise_irq() {
    let (i, irq, _) = probed();
    i.set_source(1, true); // system timer match 1
    assert_eq!(r(&i, PENDING1), 0, "disabled: invisible");
    assert!(!up(&irq));
    w(&i, ENABLE1, 1 << 1);
    assert_eq!(r(&i, PENDING1), 1 << 1);
    assert_eq!(r(&i, BASIC_PENDING), 1 << 8, "more in pending 1");
    assert!(up(&irq));
    assert_eq!(r(&i, ENABLE1), 1 << 1);
    assert_eq!(
        r(&i, DISABLE1),
        1 << 1,
        "the disable register reads the enables"
    );
    w(&i, DISABLE1, 1 << 1);
    assert!(!up(&irq));
    assert_eq!(r(&i, ENABLE1), 0);
    i.set_source(1, false);
}

#[test]
fn shortcut_sources_appear_in_basic_and_do_not_set_bits_8_or_9() {
    let i = Intc::with_defaults();
    w(&i, ENABLE1, u32::MAX);
    w(&i, ENABLE2, u32::MAX);
    for (bit, src) in SHORTCUTS.iter().enumerate() {
        i.set_source(*src, true);
        assert_eq!(r(&i, BASIC_PENDING), 1 << (10 + bit), "source {src}");
        i.set_source(*src, false);
    }
    i.set_source(57, true); // the PL011
    assert_eq!(r(&i, PENDING2), 1 << 25, "still in pending 2");
    i.set_source(49, true); // gpio_int[0]: not a shortcut
    assert_eq!(r(&i, BASIC_PENDING), (1 << 9) | (1 << 19));
    i.set_source(29, true); // AUX
    assert_eq!(r(&i, BASIC_PENDING), (1 << 8) | (1 << 9) | (1 << 19));
}

#[test]
fn arm_sources_live_in_the_basic_register() {
    let (i, irq, _) = probed();
    i.set_source(64, true); // the ARM timer
    i.set_source(65, true); // the mailbox
    assert_eq!(r(&i, BASIC_PENDING), 0);
    w(&i, ENABLE_BASIC, 0b10);
    assert_eq!(r(&i, BASIC_PENDING), 0b10);
    assert!(up(&irq));
    w(&i, ENABLE_BASIC, 0b01);
    assert_eq!(r(&i, ENABLE_BASIC), 0b11, "enables accumulate");
    w(&i, DISABLE_BASIC, 0b10);
    assert_eq!(r(&i, BASIC_PENDING), 0b01);
}

#[test]
fn fiq_follows_the_selected_raw_source_whatever_the_enables() {
    let (i, irq, fiq) = probed();
    w(&i, FIQ_CONTROL, 0x80 | 64); // the ARM timer
    i.set_source(64, true);
    assert!(up(&fiq));
    assert!(!up(&irq), "not enabled as an IRQ");
    w(&i, ENABLE_BASIC, 1);
    assert!(up(&irq), "and both fire if it is, as §7.3 warns");
    w(&i, FIQ_CONTROL, 64);
    assert!(!up(&fiq), "FIQ enable clear");
    w(&i, FIQ_CONTROL, 0x80 | 3);
    i.set_source(3, true);
    assert!(up(&fiq), "a GPU source");
    w(&i, FIQ_CONTROL, 0x80 | 100);
    assert!(!up(&fiq), "\"do not use\" selects nothing");
    assert_eq!(r(&i, FIQ_CONTROL), 0x80 | 100);
}

#[test]
fn ports_resolve_to_their_lines() {
    assert_eq!(line_of("gpu0"), Some(0));
    assert_eq!(line_of("gpu63"), Some(63));
    assert_eq!(line_of("gpu64"), None);
    assert_eq!(line_of("arm-timer"), Some(64));
    assert_eq!(line_of("illegal-type0"), Some(71));
    assert_eq!(line_of("nope"), None);
}

#[test]
fn a_debug_write_is_refused() {
    let i = Intc::with_defaults();
    assert!(
        port(&i)
            .write(ENABLE1, &[1, 0, 0, 0], MemAttrs::DEBUG)
            .is_err()
    );
    assert_eq!(r(&i, ENABLE1), 0);
}

fn snapshot(i: &Intc) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("ic", CLASS_NAME).unwrap();
    let mut wr = StateWriter::new(shape);
    {
        let mut c = wr.chunk("ic", CLASS_NAME, STATE_VERSION).unwrap();
        i.save(&mut c).unwrap();
    }
    wr.to_vec().unwrap()
}

#[test]
fn state_round_trips() {
    let i = Intc::with_defaults();
    w(&i, ENABLE1, 0x0000_000f);
    w(&i, ENABLE2, 0x0200_0000);
    w(&i, ENABLE_BASIC, 3);
    w(&i, FIQ_CONTROL, 0x80 | 57);
    i.set_source(57, true);
    i.set_source(65, true);
    let bytes = snapshot(&i);
    let other = Intc::with_defaults();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("ic", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    assert_eq!(snapshot(&other), bytes);
    assert_eq!(r(&other, BASIC_PENDING), r(&i, BASIC_PENDING));
    assert!(other.fiq_asserted());
    assert!(other.irq_asserted());
}
