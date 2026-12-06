use super::*;

use crate::core::props::Value;
use crate::core::registry::Registry;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::AtomicU32;
use crate::core::wire::{Wire, WireIdAllocator, WireSink};
use alloc::vec::Vec;

const DELAY: u64 = 4;

fn cache(variant: Variant) -> Icache {
    Icache::with_config(variant, DELAY)
}

fn peek(dev: &Icache, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    dev.regs
        .read(offset, &mut buf, MemAttrs::DEFAULT)
        .expect("a word read");
    u32::from_le_bytes(buf)
}

fn peek_debug(dev: &Icache, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    dev.regs
        .read(offset, &mut buf, MemAttrs::DEBUG)
        .expect("a debug word read");
    u32::from_le_bytes(buf)
}

fn poke(dev: &Icache, offset: u64, value: u32) {
    dev.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write");
}

fn tick(dev: &Icache, ticks: u64) {
    let now = Device::current_tick(dev);
    Device::advance_to(dev, now + ticks);
}

#[derive(Debug, Default)]
struct Probe {
    high: AtomicU32,
}

impl Probe {
    fn is_high(&self) -> bool {
        self.high.load(Ordering::Relaxed) != 0
    }
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.high
            .store(u32::from(level.is_high()), Ordering::Relaxed);
    }
}

fn watch_irq(dev: &Icache) -> (Arc<Wire>, Arc<Probe>) {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let sink = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&sink) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(dev, IRQ_PIN, WireSource::new(Arc::clone(&wire), id)).unwrap();
    (wire, sink)
}

#[test]
fn the_icache_resets_two_way_and_disabled() {
    let ic = cache(Variant::Icache);
    assert_eq!(peek(&ic, CR), IC_CR_WAYSEL);
    assert_eq!(peek(&ic, SR), 0);
    for i in 0..4 {
        assert_eq!(peek(&ic, CRR0 + 4 * i), CRR_RESET);
    }
}

#[test]
fn hal_icache_invalidate_terminates() {
    let ic = cache(Variant::Icache);
    assert_eq!(peek(&ic, SR) & SR_BUSYF, 0);
    poke(&ic, CR, peek(&ic, CR) | CR_CACHEINV);
    assert_eq!(peek(&ic, SR), SR_BUSYF, "busy");
    assert_ne!(peek(&ic, CR) & CR_CACHEINV, 0, "CACHEINV stands while busy");
    let mut spins = 0;
    while peek(&ic, SR) & SR_BSYENDF == 0 {
        tick(&ic, 1);
        spins += 1;
        assert!(spins < 100);
    }
    assert_eq!(spins, DELAY);
    assert_eq!(peek(&ic, SR), SR_BSYENDF);
    assert_eq!(peek(&ic, CR) & CR_CACHEINV, 0);
    poke(&ic, FCR, SR_BSYENDF);
    assert_eq!(peek(&ic, SR), 0);
    assert_eq!(peek(&ic, FCR), 0, "FCR reads zero");
}

#[test]
fn disabling_the_icache_starts_an_invalidation() {
    let ic = cache(Variant::Icache);
    poke(&ic, CR, CR_EN | IC_CR_WAYSEL);
    assert_eq!(peek(&ic, SR), 0, "enabling starts nothing");
    poke(&ic, FCR, SR_BSYENDF);
    poke(&ic, CR, IC_CR_WAYSEL);
    assert_eq!(peek(&ic, CR) & CR_EN, 0, "HAL_ICACHE_Disable's spin ends");
    assert_eq!(peek(&ic, SR), SR_BUSYF);
    tick(&ic, DELAY);
    assert_eq!(peek(&ic, SR), SR_BSYENDF);
}

#[test]
fn waysel_and_the_regions_are_frozen_while_enabled() {
    let ic = cache(Variant::Icache);
    poke(&ic, CR, CR_EN | IC_CR_WAYSEL);
    poke(&ic, CR, CR_EN);
    assert_eq!(peek(&ic, CR), CR_EN | IC_CR_WAYSEL, "WAYSEL kept");
    poke(&ic, CRR0, 0xffff_ffff);
    assert_eq!(peek(&ic, CRR0), CRR_RESET);
    poke(&ic, CR, 0);
    tick(&ic, DELAY);
    poke(&ic, CR, 0);
    assert_eq!(peek(&ic, CR), 0, "one-way now");
    poke(&ic, CRR0, 0xffff_ffff);
    assert_eq!(peek(&ic, CRR0), CRR_MASK);
}

#[test]
fn bsyendie_drives_the_irq() {
    let ic = cache(Variant::Icache);
    let (_w, probe) = watch_irq(&ic);
    poke(&ic, IER, 0xffff_ffff);
    assert_eq!(peek(&ic, IER), SR_BSYENDF | SR_ERRF);
    poke(&ic, CR, CR_CACHEINV);
    assert!(!probe.is_high());
    assert_eq!(Device::next_event_tick(&ic), Some(DELAY));
    tick(&ic, DELAY);
    assert!(probe.is_high());
    poke(&ic, FCR, SR_BSYENDF);
    assert!(!probe.is_high());
}

#[test]
fn the_monitors_read_zero() {
    let ic = cache(Variant::Icache);
    poke(&ic, CR, IC_CR_MONEN | (0b11 << 18));
    assert_eq!(peek(&ic, CR), IC_CR_MONEN, "the reset bits read zero");
    assert_eq!(peek(&ic, 0x10), 0);
    assert_eq!(peek(&ic, 0x14), 0);
}

#[test]
fn a_dcache_command_runs_to_cmdendf() {
    let dc = cache(Variant::Dcache);
    let (_w, probe) = watch_irq(&dc);
    poke(&dc, IER, SR_CMDENDF);
    poke(&dc, CMDRSADDRR, 0x2000_0013);
    poke(&dc, CMDREADDRR, 0x2000_00ff);
    assert_eq!(peek(&dc, CMDRSADDRR), 0x2000_0010);
    // Clean and invalidate (CACHECMD = 011) by address.
    poke(&dc, CR, CR_EN | (0b011 << 8));
    poke(&dc, CR, CR_EN | (0b011 << 8) | DC_CR_STARTCMD);
    assert_eq!(peek(&dc, SR), SR_BUSYCMDF);
    assert_eq!(peek(&dc, CR), CR_EN | (0b011 << 8), "STARTCMD reads zero");
    tick(&dc, DELAY);
    assert_eq!(peek(&dc, SR), SR_CMDENDF);
    assert!(probe.is_high());
    poke(&dc, FCR, SR_CMDENDF);
    assert_eq!(peek(&dc, SR), 0);
    assert!(!probe.is_high());

    // No command selected: STARTCMD does nothing.
    poke(&dc, CR, CR_EN | DC_CR_STARTCMD);
    assert_eq!(peek(&dc, SR), 0);
}

#[test]
fn a_dcache_full_invalidate_clears_busyf() {
    let dc = cache(Variant::Dcache);
    poke(&dc, CR, CR_EN | CR_CACHEINV);
    assert_eq!(peek(&dc, SR) & SR_BUSYF, SR_BUSYF);
    tick(&dc, DELAY);
    assert_eq!(peek(&dc, SR), SR_BSYENDF);
    // Disabling a DCACHE starts nothing (see the module notes).
    poke(&dc, FCR, SR_BSYENDF);
    poke(&dc, CR, 0);
    assert_eq!(peek(&dc, SR), 0);
}

#[test]
fn a_zero_delay_finishes_inside_the_write() {
    let ic = Icache::with_config(Variant::Icache, 0);
    poke(&ic, CR, CR_CACHEINV);
    assert_eq!(peek(&ic, SR), SR_BSYENDF);
    assert_eq!(Device::next_event_tick(&ic), None);
}

#[test]
fn a_debug_access_changes_nothing() {
    let ic = cache(Variant::Icache);
    poke(&ic, CR, CR_CACHEINV);
    assert_eq!(peek_debug(&ic, SR), SR_BUSYF);
    assert_eq!(Device::current_tick(&ic), 0);
    assert!(
        ic.regs
            .write(FCR, &u32::MAX.to_le_bytes(), MemAttrs::DEBUG)
            .is_err()
    );
    let mut half = [0u8; 2];
    assert!(ic.regs.read(SR, &mut half, MemAttrs::DEFAULT).is_err());
}

#[test]
fn a_gated_dcache_reads_zero_and_waits() {
    let dc = cache(Variant::Dcache);
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let pin = Device::sink(&dc, gate::ENABLE_PIN, &[id]).expect("enable");
    pin.sink.set_level(id, pin.line, Level::High);
    poke(&dc, CR, CR_CACHEINV);
    pin.sink.set_level(id, pin.line, Level::Low);
    assert_eq!(peek(&dc, SR), 0, "a gated block answers nothing");
    tick(&dc, DELAY * 2);
    pin.sink.set_level(id, pin.line, Level::High);
    assert_eq!(peek(&dc, SR), SR_BUSYF, "and counted nothing");
    tick(&dc, DELAY);
    assert_eq!(peek(&dc, SR), SR_BSYENDF);
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    for variant in [Variant::Icache, Variant::Dcache] {
        let saved = cache(variant);
        poke(&saved, IER, SR_BSYENDF);
        poke(&saved, CR, CR_CACHEINV | (0b001 << 8));
        if variant == Variant::Dcache {
            poke(&saved, CR, (0b001 << 8) | DC_CR_STARTCMD);
        }
        tick(&saved, 1);

        let mut shape = MachineShape::new();
        shape.add_device("cache", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("cache", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(&saved, &mut chunk).unwrap();
        }
        let bytes = w.to_vec().unwrap();
        let restored = cache(variant);
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("cache", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(&restored, &mut chunk.reader()).unwrap();

        let saved_state = *saved.regs.state.lock();
        assert_eq!(saved_state, *restored.regs.state.lock());
        let words = REGISTER_BYTES / 4;
        let before: Vec<u32> = (0..words).map(|i| peek_debug(&saved, i * 4)).collect();
        let after: Vec<u32> = (0..words).map(|i| peek_debug(&restored, i * 4)).collect();
        assert_eq!(before, after, "{variant:?}");
        assert_eq!(
            Device::next_event_tick(&saved),
            Device::next_event_tick(&restored)
        );
        tick(&restored, DELAY);
        assert_ne!(peek(&restored, SR) & SR_BSYENDF, 0);
    }
}

#[test]
fn the_class_is_registrable_and_agrees_with_its_schema() {
    let mut reg = Registry::new();
    register(&mut reg).unwrap();
    assert!(register(&mut reg).is_err());
    let device = reg.create(CLASS_NAME, &Props::new()).unwrap();
    assert_eq!(device.class().name, CLASS_NAME);

    let props = Props::new().with("variant", Value::from("dcache"));
    assert_eq!(Icache::new(&props).unwrap().variant(), Variant::Dcache);
    assert!(Icache::new(&Props::new().with("variant", Value::from("l2"))).is_err());
    assert!(Icache::new(&Props::new().with("busy_delay", Value::from(1u64))).is_err());

    let schema = schema();
    assert_eq!(
        schema.port_named(IRQ_PIN).map(|p| p.dir),
        Some(PortDir::Out)
    );
    assert!(schema.port_named(gate::ENABLE_PIN).is_some());
    let ic = cache(Variant::Icache);
    assert!(Device::region(&ic, "").is_some());
    assert!(Device::region(&ic, "fifo").is_none());
    assert!(Device::is_lazy(&ic));
    let ids = WireIdAllocator::new();
    let wire = Wire::builder().source(ids.alloc()).build_shared();
    assert!(Device::connect(&ic, "busy", WireSource::new(wire, ids.alloc())).is_err());
}
