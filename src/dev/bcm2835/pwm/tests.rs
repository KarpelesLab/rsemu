use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};
use alloc::vec::Vec;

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

fn block() -> (Pwm, Arc<Probe>) {
    let p = Pwm::with_defaults();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    p.connect(DREQ_PIN, WireSource::new(wire, id)).unwrap();
    (p, probe)
}

fn w(p: &Pwm, off: u64, v: u32) {
    p.regs
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn r(p: &Pwm, off: u64) -> u32 {
    let mut b = [0u8; 4];
    p.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(b)
}

#[test]
fn registers_come_out_of_reset_with_the_document_values() {
    let (p, _) = block();
    assert_eq!(r(&p, STA), STA_EMPT1);
    assert_eq!(r(&p, DMAC), 0x0707);
    assert_eq!(r(&p, RNG1), 32);
    assert_eq!(r(&p, RNG2), 32);
    w(&p, DAT2, 7);
    assert_eq!(r(&p, DAT2), 7);
    assert_eq!(r(&p, FIF1), 0, "write-only");
}

#[test]
fn an_idle_fifo_fills_then_errors_and_clears() {
    let (p, _) = block();
    for i in 0..9 {
        w(&p, FIF1, i);
    }
    assert_eq!(r(&p, STA) & (STA_FULL1 | STA_WERR1), STA_FULL1 | STA_WERR1);
    w(&p, STA, STA_WERR1);
    assert_eq!(r(&p, STA) & STA_WERR1, 0);
    w(&p, CTL, CTL_CLRF1);
    assert_eq!(r(&p, STA), STA_EMPT1);
    assert_eq!(r(&p, CTL), 0, "CLRF reads zero");
}

#[test]
fn an_enabled_fifo_channel_drains_and_dreq_follows_the_threshold() {
    let (p, probe) = block();
    w(&p, DMAC, DMAC_ENAB | 0x0707);
    assert_eq!(probe.level.load(Ordering::Relaxed), 1);
    for i in 0..7 {
        w(&p, FIF1, i);
    }
    assert_eq!(probe.level.load(Ordering::Relaxed), 0, "seven queued");
    w(&p, CTL, CTL_PWEN1 | CTL_USEF1);
    assert_eq!(r(&p, STA), STA_EMPT1 | STA_STA1);
    assert_eq!(probe.level.load(Ordering::Relaxed), 1);
    assert!(p.dreq_asserted());
}

fn snapshot(p: &Pwm) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("pwm", CLASS_NAME).unwrap();
    let mut wr = StateWriter::new(shape);
    {
        let mut c = wr.chunk("pwm", CLASS_NAME, STATE_VERSION).unwrap();
        p.save(&mut c).unwrap();
    }
    wr.to_vec().unwrap()
}

#[test]
fn a_snapshot_round_trips() {
    let (p, _) = block();
    w(&p, CTL, 0x0101);
    w(&p, RNG1, 1024);
    w(&p, FIF1, 0xdead_beef);
    w(&p, DMAC, DMAC_ENAB | 0x0304);
    let bytes = snapshot(&p);
    let (back, probe) = block();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("pwm", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let want = p.regs.state.lock().clone();
    assert_eq!(*back.regs.state.lock(), want);
    assert_eq!(snapshot(&back), bytes);
    assert_eq!(probe.level.load(Ordering::Relaxed), 1);
}
