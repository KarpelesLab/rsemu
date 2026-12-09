//! Unit tests for `st.gtzc`. Every expected value is RM0456 Rev 7's, by the
//! section named beside it.

use super::*;

use crate::core::props::{Link, Value};
use crate::core::registry::Registry;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};

const SP: MemAttrs = MemAttrs::DEFAULT.with_secure(true).with_privileged(true);
const SU: MemAttrs = MemAttrs::DEFAULT.with_secure(true);
const NSP: MemAttrs = MemAttrs::DEFAULT.with_privileged(true);
const NSU: MemAttrs = MemAttrs::DEFAULT;

const SECCFGR1: u64 = 0x10;
const SECCFGR2: u64 = 0x14;
const PRIVCFGR2: u64 = 0x24;
const IER4: u64 = 0x40c;
const SR2: u64 = 0x414;
const SR4: u64 = 0x41c;
const FCR2: u64 = 0x424;
const FCR4: u64 = 0x42c;
const MPCBB1: u64 = 0x800;

/// USART1: `SECCFGR2` bit 3.
const USART1: u32 = 1 << 3;
/// SRAM1's flag and its register flag, `TZIC_SR4` bits 24 and 25.
const SRAM1F: u32 = 1 << 24;
const MPCBB1_REGF: u32 = 1 << 25;
const TZSC1F: u32 = 1 << 14;
const TZIC1F: u32 = 1 << 15;

/// The behaviour behind an I/O region.
fn ops(region: &RegionRef) -> Arc<dyn MemOps> {
    match region.kind() {
        RegionKind::Io(ops) => Arc::clone(ops),
        _ => panic!("an I/O region"),
    }
}

fn read(g: &Gtzc, offset: u64, attrs: MemAttrs) -> u32 {
    let mut buf = [0u8; 4];
    ops(&g.region)
        .read(offset, &mut buf, attrs)
        .expect("a word read");
    u32::from_le_bytes(buf)
}

fn write(g: &Gtzc, offset: u64, value: u32, attrs: MemAttrs) {
    ops(&g.region)
        .write(offset, &value.to_le_bytes(), attrs)
        .expect("a word write");
}

fn peek(g: &Gtzc, offset: u64) -> u32 {
    read(g, offset, MemAttrs::DEBUG)
}

/// A gate's region, by name.
fn gate(g: &Gtzc, name: &str) -> Arc<dyn MemOps> {
    ops(&Device::region(g, name).expect("the gate"))
}

fn gate_read(g: &Gtzc, name: &str, offset: u64, attrs: MemAttrs) -> MemResult<u32> {
    let mut buf = [0u8; 4];
    gate(g, name).read(offset, &mut buf, attrs)?;
    Ok(u32::from_le_bytes(buf))
}

fn gate_write(g: &Gtzc, name: &str, offset: u64, value: u32, attrs: MemAttrs) -> MemResult {
    gate(g, name).write(offset, &value.to_le_bytes(), attrs)
}

/// GTZC1 with `TZEN = 1`, a 64-byte RAM standing in for USART1's registers
/// and a real SRAM1 behind MPCBB1.
fn gtzc1() -> (Gtzc, Arc<RamStore>, Arc<RamStore>) {
    let g = Gtzc::with_config(Variant::U5Gtzc1, true);
    let periph = Arc::new(RamStore::new(0x40));
    let region: RegionRef = Arc::new(Region::ram("usart1", Arc::clone(&periph)));
    g.attach("usart1", &region).unwrap();
    let sram = Arc::new(RamStore::new(192 * 1024));
    let region: RegionRef = Arc::new(Region::ram("sram1", Arc::clone(&sram)));
    g.attach("sram1", &region).unwrap();
    (g, periph, sram)
}

#[derive(Debug, Default)]
struct Probe {
    high: AtomicBool,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.high.store(level.is_high(), Ordering::Relaxed);
    }
}

fn watch_irq(g: &Gtzc) -> (Arc<Wire>, Arc<Probe>) {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let sink = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&sink) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(g, IRQ_PIN, WireSource::new(Arc::clone(&wire), id)).unwrap();
    (wire, sink)
}

#[test]
fn everything_resets_as_section_5_4_6_says() {
    let (g, _, _) = gtzc1();
    for offset in [
        0x00, 0x10, 0x14, 0x18, 0x20, 0x24, 0x28, 0x40, 0x44, 0x400, 0x410,
    ] {
        assert_eq!(peek(&g, offset), 0, "{offset:#x}");
    }
    // TZEN = 1: every MPCBB block Secure and privileged.
    for (mpcbb, words) in [(0x800, 12), (0xc00, 4), (0x1000, 32)] {
        for x in 0..words {
            assert_eq!(peek(&g, mpcbb + 0x100 + 4 * x), u32::MAX);
            assert_eq!(peek(&g, mpcbb + 0x200 + 4 * x), u32::MAX);
        }
        assert_eq!(peek(&g, mpcbb + 0x100 + 4 * words), 0, "past the SRAM");
    }
    // TZEN = 0: Non-secure and unprivileged.
    let plain = Gtzc::with_config(Variant::U5Gtzc1, false);
    assert_eq!(peek(&plain, MPCBB1 + 0x100), 0);
    assert_eq!(peek(&plain, MPCBB1 + 0x200), 0);
    assert_eq!(Variant::U5Gtzc1.register_bytes(), 0x1400);
    assert_eq!(Variant::U5Gtzc2.register_bytes(), 0xc00);
}

#[test]
fn only_a_secure_transaction_writes_seccfgr_and_a_non_secure_one_is_flagged() {
    let (g, _, _) = gtzc1();
    write(&g, SECCFGR2, 0xffff_ffff, NSP);
    assert_eq!(peek(&g, SECCFGR2), 0, "§5.6.3: write-secure only");
    assert_eq!(peek(&g, SR4), TZSC1F, "an illegal access to the TZSC");
    // Anyone may read it.
    write(&g, SECCFGR2, 0xffff_ffff, SU);
    assert_eq!(read(&g, SECCFGR2, NSU), 0x1ff, "the U585's nine bits");
    // §5.6.2: a bit whose PRIV is set wants a privileged writer.
    write(&g, PRIVCFGR2, USART1, SP);
    write(&g, SECCFGR2, 0, SU);
    assert_eq!(peek(&g, SECCFGR2), USART1);
    write(&g, SECCFGR2, 0, SP);
    assert_eq!(peek(&g, SECCFGR2), 0);
    // Out-of-part bits never stick.
    write(&g, SECCFGR1, u32::MAX, SP);
    assert_eq!(peek(&g, SECCFGR1), 0x000f_ffff);
}

#[test]
fn privcfgr_takes_privileged_writes_and_holds_secure_bits_for_the_secure_world() {
    let (g, _, _) = gtzc1();
    write(&g, PRIVCFGR2, 0xff, NSU);
    assert_eq!(peek(&g, PRIVCFGR2), 0, "unprivileged: ignored");
    assert_eq!(peek(&g, SR4), 0, "and silently");
    write(&g, SECCFGR2, USART1, SP);
    write(&g, PRIVCFGR2, 0xff, NSP);
    assert_eq!(
        peek(&g, PRIVCFGR2),
        0xff & !USART1,
        "§5.6.5: USART1 is Secure, so its PRIV bit is not the Non-secure world's"
    );
    assert_eq!(peek(&g, SR4), TZSC1F);
    write(&g, PRIVCFGR2, 0xff, SP);
    assert_eq!(peek(&g, PRIVCFGR2), 0xff);
}

#[test]
fn lck_freezes_the_configuration_until_reset() {
    let (g, _, _) = gtzc1();
    write(&g, 0x00, 1, SU);
    assert_eq!(peek(&g, 0x00), 0, "CR is Secure privileged only");
    write(&g, 0x00, 1, SP);
    assert_eq!(peek(&g, 0x00), 1);
    write(&g, 0x00, 0, SP);
    assert_eq!(peek(&g, 0x00), 1, "set-only");
    write(&g, SECCFGR2, USART1, SP);
    write(&g, PRIVCFGR2, USART1, SP);
    assert_eq!(peek(&g, SECCFGR2), 0);
    assert_eq!(peek(&g, PRIVCFGR2), 0);
    Device::reset(&g, ResetKind::Warm);
    assert_eq!(peek(&g, 0x00), 0);
}

#[test]
fn a_non_secure_access_to_a_secure_peripheral_reads_zero_and_raises_its_flag() {
    let (g, periph, _) = gtzc1();
    let (_w, irq) = watch_irq(&g);
    periph.write_at(0, &0x1234_5678u32.to_le_bytes()).unwrap();
    // Non-secure peripheral: both worlds reach it.
    assert_eq!(gate_read(&g, "usart1", 0, NSU), Ok(0x1234_5678));
    assert_eq!(gate_read(&g, "usart1", 0, SP), Ok(0x1234_5678));

    write(&g, SECCFGR2, USART1, SP);
    write(&g, 0x404, USART1, SP); // IER2
    assert_eq!(gate_read(&g, "usart1", 0, NSP), Ok(0), "RAZ");
    assert_eq!(gate_write(&g, "usart1", 0, 0xdead_beef, NSP), Ok(()));
    let mut word = [0u8; 4];
    periph.read_at(0, &mut word).unwrap();
    assert_eq!(u32::from_le_bytes(word), 0x1234_5678, "WI");
    assert_eq!(
        peek(&g, SR2),
        USART1,
        "§5.4.2: the illegal access is recorded"
    );
    assert!(irq.high.load(Ordering::Relaxed), "and, enabled, interrupts");
    // The Secure world still reaches it.
    assert_eq!(gate_read(&g, "usart1", 0, SU), Ok(0x1234_5678));
    // FCR clears it, and the line falls.
    write(&g, FCR2, USART1, SP);
    assert_eq!(peek(&g, SR2), 0);
    assert!(!irq.high.load(Ordering::Relaxed));
    // A debug read is not judged and raises nothing.
    assert_eq!(gate_read(&g, "usart1", 0, MemAttrs::DEBUG), Ok(0x1234_5678));
    assert_eq!(peek(&g, SR2), 0);
}

#[test]
fn an_unprivileged_access_to_a_privileged_peripheral_fails_silently() {
    let (g, periph, _) = gtzc1();
    periph.write_at(4, &7u32.to_le_bytes()).unwrap();
    write(&g, PRIVCFGR2, USART1, NSP);
    assert_eq!(gate_read(&g, "usart1", 4, NSU), Ok(0));
    assert_eq!(gate_read(&g, "usart1", 4, NSP), Ok(7));
    assert_eq!(peek(&g, SR2) | peek(&g, SR4), 0, "no event (§5.4.2)");
    // Nothing executes from a register block.
    let fetch = SP.with_purpose(crate::core::space::AccessPurpose::FETCH);
    assert_eq!(gate_read(&g, "usart1", 4, fetch), Err(BusError::Protected));
}

#[test]
fn mpcbb_blocks_are_judged_one_by_one() {
    let (g, _, sram) = gtzc1();
    sram.write_at(0, &0x1111_1111u32.to_le_bytes()).unwrap();
    sram.write_at(512, &0x2222_2222u32.to_le_bytes()).unwrap();
    // Out of reset every block is Secure and privileged.
    assert_eq!(gate_read(&g, "sram1", 0, SP), Ok(0x1111_1111));
    assert_eq!(gate_read(&g, "sram1", 0, NSP), Ok(0), "RAZ");
    assert_eq!(peek(&g, SR4), SRAM1F);
    write(&g, FCR4, SRAM1F, SP);
    assert_eq!(gate_read(&g, "sram1", 0, SU), Ok(0), "privileged block");
    assert_eq!(peek(&g, SR4), 0, "unprivileged: no event");

    // Block 1 Non-secure and unprivileged.
    write(&g, MPCBB1 + 0x200, !2, SP);
    write(&g, MPCBB1 + 0x100, !2, SP);
    assert_eq!(gate_read(&g, "sram1", 512, NSU), Ok(0x2222_2222));
    assert_eq!(gate_write(&g, "sram1", 516, 0x3333_3333, NSU), Ok(()));
    let mut word = [0u8; 4];
    sram.read_at(516, &mut word).unwrap();
    assert_eq!(u32::from_le_bytes(word), 0x3333_3333);
    // A Secure data access to a Non-secure block is illegal ...
    assert_eq!(gate_read(&g, "sram1", 512, SP), Ok(0));
    assert_eq!(peek(&g, SR4), SRAM1F);
    write(&g, FCR4, SRAM1F, SP);
    // ... unless SRWILADIS says otherwise.
    write(&g, MPCBB1, MPCBB_CR_SRWILADIS, SP);
    assert_eq!(gate_read(&g, "sram1", 512, SP), Ok(0x2222_2222));
    // A Secure fetch from it never is: a bus error and the flag.
    let fetch = SP.with_purpose(crate::core::space::AccessPurpose::FETCH);
    assert_eq!(gate_read(&g, "sram1", 512, fetch), Err(BusError::Protected));
    assert_eq!(peek(&g, SR4), SRAM1F);
    // Nor is a Non-secure fetch from a Secure block.
    let ns_fetch = NSP.with_purpose(crate::core::space::AccessPurpose::FETCH);
    assert_eq!(
        gate_read(&g, "sram1", 0, ns_fetch),
        Err(BusError::Protected)
    );
    // An access straddling a Secure and a Non-secure block is refused whole.
    assert_eq!(gate_read(&g, "sram1", 510, NSU), Ok(0));
}

#[test]
fn mpcbb_registers_keep_their_rules() {
    let (g, _, _) = gtzc1();
    // SECCFGR: Secure writes only, and flagged otherwise.
    write(&g, MPCBB1 + 0x100, 0, NSP);
    assert_eq!(peek(&g, MPCBB1 + 0x100), u32::MAX);
    assert_eq!(peek(&g, SR4), MPCBB1_REGF);
    // A block whose PRIV is set wants a privileged writer.
    write(&g, MPCBB1 + 0x100, 0, SU);
    assert_eq!(peek(&g, MPCBB1 + 0x100), u32::MAX);
    write(&g, MPCBB1 + 0x200, 0xffff_0000, SP);
    write(&g, MPCBB1 + 0x100, 0, SU);
    assert_eq!(peek(&g, MPCBB1 + 0x100), 0xffff_0000);
    // The super-block lock freezes both words of super-block 0.
    write(&g, MPCBB1 + 0x10, u32::MAX, SP);
    assert_eq!(peek(&g, MPCBB1 + 0x10), 0xfff, "twelve super-blocks");
    write(&g, MPCBB1 + 0x100, u32::MAX, SP);
    write(&g, MPCBB1 + 0x200, 0, SP);
    assert_eq!(peek(&g, MPCBB1 + 0x100), 0xffff_0000);
    assert_eq!(peek(&g, MPCBB1 + 0x200), 0xffff_0000);
    // CR: Secure privileged, GLOCK set-only and freezing it.
    write(&g, MPCBB1, MPCBB_CR_GLOCK | MPCBB_CR_SRWILADIS, SP);
    write(&g, MPCBB1, 0, SP);
    assert_eq!(peek(&g, MPCBB1), MPCBB_CR_GLOCK | MPCBB_CR_SRWILADIS);
    assert_eq!(read(&g, MPCBB1, NSP), 0);
}

#[test]
fn the_tzic_is_secure_privileged_and_flags_its_own_misuse() {
    let (g, _, _) = gtzc1();
    write(&g, IER4, u32::MAX, SP);
    assert_eq!(peek(&g, IER4), 0x3f0f_c01f, "the U585's TZIC4 sources");
    assert_eq!(read(&g, IER4, NSP), 0);
    assert_eq!(peek(&g, SR4), TZIC1F, "§5.5: TZIC is a secure peripheral");
    assert_eq!(read(&g, IER4, SU), 0, "unprivileged: zero");
    write(&g, 0x41c, 0, SP);
    assert_eq!(peek(&g, SR4), TZIC1F, "SR is read-only");
    assert_eq!(read(&g, FCR4, SP), 0, "FCR reads zero");
}

#[test]
fn gtzc2_guards_the_apb3_peripherals_and_sram4() {
    let g = Gtzc::with_config(Variant::U5Gtzc2, true);
    let sram = Arc::new(RamStore::new(16 * 1024));
    let region: RegionRef = Arc::new(Region::ram("sram4", sram));
    g.attach("sram4", &region).unwrap();
    assert!(g.attach("sram1", &region).is_err(), "SRAM1 is GTZC1's");
    write(&g, SECCFGR1, u32::MAX, SP);
    assert_eq!(peek(&g, SECCFGR1), 0x1bff);
    assert_eq!(gate_read(&g, "sram4", 0, NSP), Ok(0));
    assert_eq!(peek(&g, 0x414), 1 << 24, "GTZC2_TZIC_SR2.SRAM4F");
    assert_eq!(peek(&g, 0x800 + 0x104), 0, "one super-block");
    assert!(Device::region(&g, "lpuart1").is_some());
    assert!(Device::region(&g, "usart1").is_none());
}

#[test]
fn with_tzen_clear_only_privilege_remains() {
    let g = Gtzc::with_config(Variant::U5Gtzc1, false);
    let sram = Arc::new(RamStore::new(192 * 1024));
    let region: RegionRef = Arc::new(Region::ram("sram1", sram));
    g.attach("sram1", &region).unwrap();
    write(&g, SECCFGR2, u32::MAX, NSP);
    assert_eq!(peek(&g, SECCFGR2), 0, "§3.5.5: RAZ/WI");
    write(&g, IER4, u32::MAX, NSP);
    assert_eq!(peek(&g, IER4), 0);
    assert_eq!(gate_read(&g, "sram1", 0, NSU), Ok(0x0000_0000));
    write(&g, MPCBB1 + 0x200, 1, NSP);
    assert_eq!(peek(&g, MPCBB1 + 0x200), 1, "privilege works without TZEN");
    assert_eq!(gate_write(&g, "sram1", 0, 5, NSU), Ok(()));
    assert_eq!(
        gate_read(&g, "sram1", 0, NSP),
        Ok(0),
        "the write was refused"
    );
}

#[test]
fn registers_take_words_only_and_refuse_a_debug_write() {
    let (g, _, _) = gtzc1();
    let ops = ops(&g.region);
    let mut half = [0u8; 2];
    assert!(ops.read(0x10, &mut half, SP).is_err());
    assert!(ops.write(0x10, &[0, 0, 0, 0], MemAttrs::DEBUG).is_err());
    let unbound = Gtzc::with_config(Variant::U5Gtzc1, true);
    assert_eq!(
        gate_read(&unbound, "usart2", 0, SP),
        Err(BusError::Unassigned)
    );
}

/// DMA2D's bit in `SECCFGR3`/`PRIVCFGR3` (`GTZC_CFGR3_DMA2D_Pos`).
const DMA2D: u32 = 1 << 5;
const SECCFGR3: u64 = 0x18;
const PRIVCFGR3: u64 = 0x28;

#[test]
fn a_securable_master_carries_what_the_tzsc_says() {
    use crate::dev::stm32::master::MasterAttrs;
    let g = Gtzc::with_config(Variant::U5Gtzc1, true);
    let m = Arc::new(MasterAttrs::new());
    m.set(true, true);
    g.attach_master("dma2d", Arc::clone(&m)).unwrap();
    // Attached, it takes the registers' reset value at once (§5.4.6).
    assert!(!m.secure() && !m.privileged());
    write(&g, SECCFGR3, DMA2D, SP);
    assert!(m.secure() && !m.privileged());
    write(&g, PRIVCFGR3, DMA2D, SP);
    assert!(m.secure() && m.privileged());
    // A refused write moves nothing.
    write(&g, SECCFGR3, 0, NSP);
    assert!(m.secure());
    // A reset does, and so does a load.
    Device::reset(&g, ResetKind::Cold);
    assert!(!m.secure() && !m.privileged());
    write(&g, SECCFGR3, DMA2D, SP);
    let mut shape = MachineShape::new();
    shape.add_device("gtzc1", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("gtzc1", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&g, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = Gtzc::with_config(Variant::U5Gtzc1, true);
    let m2 = Arc::new(MasterAttrs::new());
    restored.attach_master("dma2d", Arc::clone(&m2)).unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("gtzc1", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    assert!(m2.secure() && !m2.privileged());
    // With TZEN = 0 there is no Secure master, whatever the bit.
    let plain = Gtzc::with_config(Variant::U5Gtzc1, false);
    let m3 = Arc::new(MasterAttrs::new());
    plain.attach_master("dma2d", Arc::clone(&m3)).unwrap();
    write(&plain, SECCFGR3, DMA2D, SP);
    write(&plain, PRIVCFGR3, DMA2D, SP);
    assert!(!m3.secure() && m3.privileged());
    assert!(
        g.attach_master("sram1", Arc::new(MasterAttrs::new()))
            .is_err()
    );
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let (saved, _, _) = gtzc1();
    write(&saved, SECCFGR2, USART1 | 1, SP);
    write(&saved, PRIVCFGR2, 2, SP);
    write(&saved, 0x40, 0x303, SP);
    write(&saved, 0x44, 0x0012_0034, SP);
    write(&saved, IER4, SRAM1F, SP);
    write(&saved, MPCBB1 + 0x104, 0x5555_5555, SP);
    write(&saved, MPCBB1 + 0x10, 3, SP);
    write(&saved, 0xc00, MPCBB_CR_SRWILADIS, SP);
    let _ = gate_read(&saved, "sram1", 0, NSP);

    let mut shape = MachineShape::new();
    shape.add_device("gtzc1", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("gtzc1", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = Gtzc::with_config(Variant::U5Gtzc1, true);
    let (_w, irq) = watch_irq(&restored);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("gtzc1", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    let words = Variant::U5Gtzc1.register_bytes() / 4;
    let before: Vec<u32> = (0..words).map(|i| peek(&saved, i * 4)).collect();
    let after: Vec<u32> = (0..words).map(|i| peek(&restored, i * 4)).collect();
    assert_eq!(before, after);
    assert!(
        irq.high.load(Ordering::Relaxed),
        "the pending flag drives irq"
    );

    // And saving the restored copy writes the same bytes.
    let mut shape = MachineShape::new();
    shape.add_device("gtzc1", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("gtzc1", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&restored, &mut chunk).unwrap();
    }
    assert_eq!(w.to_vec().unwrap(), bytes, "an identical state hash");
}

#[test]
fn the_class_is_registrable_and_agrees_with_its_schema() {
    let mut reg = Registry::new();
    register(&mut reg).unwrap();
    assert!(register(&mut reg).is_err());
    let props = Props::new().with("variant", Value::from("u5-gtzc1"));
    let device = reg.create(CLASS_NAME, &props).unwrap();
    assert_eq!(device.class().name, CLASS_NAME);
    assert!(
        reg.create(CLASS_NAME, &Props::new()).is_err(),
        "variant is required"
    );

    let link = |name: &str| Value::Link(Link::new(name).unwrap());
    let ok = Props::new()
        .with("variant", Value::from("u5-gtzc2"))
        .with("tzen", Value::from(true))
        .with("lpuart1", link("lpuart1"));
    assert!(Gtzc::new(&ok).unwrap().tzen());
    let wrong = Props::new()
        .with("variant", Value::from("u5-gtzc2"))
        .with("usart1", link("usart1"));
    assert!(Gtzc::new(&wrong).is_err(), "USART1 is behind GTZC1");

    // Every port and SRAM is a property and a region of the schema, and the
    // class's property list says the same.
    let schema = schema();
    for v in [Variant::U5Gtzc1, Variant::U5Gtzc2] {
        for name in v
            .ports()
            .iter()
            .map(|p| p.name)
            .chain(v.srams().iter().map(|s| s.name))
        {
            assert!(ALL_LINKS.contains(&name), "{name}");
            assert!(CLASS.properties.iter().any(|p| p.name == name), "{name}");
        }
    }
    assert_eq!(CLASS.properties.len(), ALL_LINKS.len() + 2);
    assert_eq!(
        schema.port_named(IRQ_PIN).map(|p| p.dir),
        Some(PortDir::Out)
    );
}

/// A U5G9's GTZC1 with `TZEN = 1` and every SRAM behind its MPCBB.
fn gtzc1_u5g9() -> (Gtzc, Vec<Arc<RamStore>>) {
    let g = Gtzc::with_config(Variant::U5g9Gtzc1, true);
    let mut stores = Vec::new();
    for (name, kib) in [
        ("sram1", 768),
        ("sram2", 64),
        ("sram3", 832),
        ("sram5", 832),
        ("sram6", 512),
    ] {
        let store = Arc::new(RamStore::new(kib * 1024));
        let region: RegionRef = Arc::new(Region::ram(name, Arc::clone(&store)));
        g.attach(name, &region).unwrap();
        stores.push(store);
    }
    (g, stores)
}

/// MPCBB5 and MPCBB6: `GTZC_MPCBB5_BASE` and `GTZC_MPCBB6_BASE` less
/// `GTZC_TZSC1_BASE`.
const MPCBB5: u64 = 0x1400;
const MPCBB6: u64 = 0x1800;
const SRAM5F: u32 = 1 << 30;
const MPCBB5_REGF: u32 = 1 << 31;
const SRAM6F: u32 = 1 << 22;

#[test]
fn a_u5g9_gtzc1_has_mpcbb5_and_mpcbb6_and_the_larger_parts_bits() {
    let (g, stores) = gtzc1_u5g9();
    assert_eq!(Variant::U5g9Gtzc1.register_bytes(), 0x1c00);
    // The TZSC's writable bits are the U5Fx/5Gx column's.
    write(&g, SECCFGR1, u32::MAX, SP);
    write(&g, SECCFGR2, u32::MAX, SP);
    write(&g, 0x18, u32::MAX, SP);
    assert_eq!(peek(&g, SECCFGR1), 0x00ff_ffff, "USART6, I2C5, I2C6");
    assert_eq!(peek(&g, SECCFGR2), 0x0fff, "LTDC, DSI, GFXTIM");
    assert_eq!(peek(&g, 0x18), 0x1fff_ffff, "GPU2D ... JPEG");
    write(&g, IER4, u32::MAX, SP);
    assert_eq!(peek(&g, IER4), 0xffdf_c01f, "SRAM5/6 and their MPCBBs");

    // SRAM5 and SRAM6 start Secure and privileged, as every SRAM does.
    stores[3]
        .write_at(0, &0x5555_5555u32.to_le_bytes())
        .unwrap();
    stores[4]
        .write_at(0, &0x6666_6666u32.to_le_bytes())
        .unwrap();
    assert_eq!(gate_read(&g, "sram5", 0, SP), Ok(0x5555_5555));
    assert_eq!(gate_read(&g, "sram6", 0, SP), Ok(0x6666_6666));
    assert_eq!(gate_read(&g, "sram5", 0, NSP), Ok(0));
    assert_eq!(gate_read(&g, "sram6", 0, NSP), Ok(0));
    assert_eq!(peek(&g, SR4), SRAM5F | SRAM6F);
    write(&g, FCR4, SRAM5F | SRAM6F, SP);

    // Opening block 0 of each through its own MPCBB lets the Non-secure
    // side in.
    write(&g, MPCBB5 + 0x200, !1, SP);
    write(&g, MPCBB5 + 0x100, !1, SP);
    write(&g, MPCBB6 + 0x200, !1, SP);
    write(&g, MPCBB6 + 0x100, !1, SP);
    assert_eq!(gate_read(&g, "sram5", 0, NSU), Ok(0x5555_5555));
    assert_eq!(gate_read(&g, "sram6", 0, NSU), Ok(0x6666_6666));
    // The last word of SRAM5 is super-block 51, still Secure.
    let last = 832 * 1024 - 4;
    assert_eq!(gate_read(&g, "sram5", last, NSU), Ok(0));
    assert_eq!(peek(&g, SR4), SRAM5F);
    // A Non-secure write to MPCBB5's configuration is its register flag.
    write(&g, MPCBB5 + 0x100, 0, NSP);
    assert_eq!(peek(&g, SR4), SRAM5F | MPCBB5_REGF);

    // SRAM5's fifty-two super-blocks: SECCFGR51 is there, SECCFGR52 is not,
    // and CFGLOCKR2 locks super-blocks 32-51.
    write(&g, MPCBB5 + 0x100 + 4 * 51, 0, SP);
    assert_eq!(peek(&g, MPCBB5 + 0x100 + 4 * 51), 0);
    assert_eq!(peek(&g, MPCBB5 + 0x100 + 4 * 52), 0, "no such register");
    write(&g, MPCBB5 + 0x14, u32::MAX, SP);
    assert_eq!(peek(&g, MPCBB5 + 0x14), 0x000f_ffff, "twenty super-blocks");
    write(&g, MPCBB5 + 0x100 + 4 * 51, u32::MAX, SP);
    assert_eq!(peek(&g, MPCBB5 + 0x100 + 4 * 51), 0, "locked");
    // SRAM6's thirty-two fit CFGLOCKR1; it has no CFGLOCKR2.
    write(&g, MPCBB6 + 0x14, u32::MAX, SP);
    assert_eq!(peek(&g, MPCBB6 + 0x14), 0);

    // The larger parts' peripherals are ports here and nowhere else.
    let u585 = Gtzc::with_config(Variant::U5Gtzc1, true);
    for name in [
        "ltdc",
        "dsi",
        "gfxmmu",
        "gfxmmu-vb",
        "gpu2d",
        "jpeg",
        "dcache2",
    ] {
        assert!(Device::region(&g, name).is_some(), "{name}");
        assert!(
            Device::region(&u585, name).is_none(),
            "{name} is not a U585's"
        );
    }
}

#[test]
fn a_u5g9_gtzc1_snapshot_round_trips_with_cfglockr2() {
    let (saved, _) = gtzc1_u5g9();
    write(&saved, SECCFGR2, 1 << 9, SP);
    write(&saved, MPCBB5 + 0x14, 0x8_0001, SP);
    write(&saved, MPCBB6 + 0x104, 0x1234_5678, SP);
    write(&saved, MPCBB1 + 0x14, 0xffff, SP);

    let save = |g: &Gtzc| {
        let mut shape = MachineShape::new();
        shape.add_device("gtzc1", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("gtzc1", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(g, &mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    };
    let bytes = save(&saved);
    let restored = Gtzc::with_config(Variant::U5g9Gtzc1, true);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("gtzc1", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    let words = Variant::U5g9Gtzc1.register_bytes() / 4;
    let before: Vec<u32> = (0..words).map(|i| peek(&saved, i * 4)).collect();
    let after: Vec<u32> = (0..words).map(|i| peek(&restored, i * 4)).collect();
    assert_eq!(before, after);
    assert_eq!(peek(&restored, MPCBB5 + 0x14), 0x8_0001);
    assert_eq!(save(&restored), bytes, "an identical state hash");
}
