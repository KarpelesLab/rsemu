use super::*;
use crate::core::props::Value;
use crate::core::registry::Registry;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Wire, WireIdAllocator};

/// An F407's: the F4 map and the nine ports RM0090 §9.2.3 lists.
fn syscfg() -> Syscfg {
    Syscfg::build(Variant::F4, 9, 0)
}

fn peek(s: &Syscfg, offset: u64) -> u32 {
    let mut word = [0u8; 4];
    s.regs
        .read(offset, &mut word, MemAttrs::DEFAULT)
        .expect("a word read is legal");
    u32::from_le_bytes(word)
}

fn poke(s: &Syscfg, offset: u64, value: u32) {
    s.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write is legal");
}

/// Point line `n` at port `port` (A = 0).
fn select(s: &Syscfg, n: u32, port: u32) {
    let offset = 0x08 + u64::from(n / 4) * 4;
    let shift = (n % 4) * 4;
    let value = (peek(s, offset) & !(0xf << shift)) | (port << shift);
    poke(s, offset, value);
}

#[derive(Debug, Default)]
struct Probe {
    level: AtomicU32,
    changes: AtomicU32,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.level
            .store(u32::from(level.is_high()), Ordering::Relaxed);
        self.changes.fetch_add(1, Ordering::Relaxed);
    }
}

fn watch(s: &Syscfg, port: &str) -> Arc<Probe> {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(s, port, WireSource::new(wire, id)).expect("a pin this device drives");
    probe
}

fn high(p: &Probe) -> bool {
    p.level.load(Ordering::Relaxed) == 1
}

#[test]
fn exticr_picks_which_port_drives_a_line() {
    let s = syscfg();
    let line0 = watch(&s, "exti0");
    // Reset is port A for every line.
    assert_eq!(s.selected_port(0), Some(0));
    s.set_pin(1, 0, true); // PB0 high
    assert!(!high(&line0), "line 0 is watching port A");
    s.set_pin(0, 0, true); // PA0 high
    assert!(high(&line0));

    // Point it at B; A goes low but B is high, so the line stays high.
    s.set_pin(0, 0, false);
    assert!(!high(&line0));
    select(&s, 0, 1);
    assert_eq!(s.selected_port(0), Some(1));
    assert!(high(&line0), "switching the mux republishes at once");
}

#[test]
fn each_line_selects_its_own_pin_of_the_selected_port() {
    let s = syscfg();
    let line5 = watch(&s, "exti5");
    select(&s, 5, 2); // port C
    s.set_pin(2, 4, true);
    assert!(!high(&line5), "line 5 is pin 5, not pin 4");
    s.set_pin(2, 5, true);
    assert!(high(&line5));
    assert!(s.line_level(5));
}

#[test]
fn exticr_fields_are_four_bits_and_four_to_a_register() {
    let s = syscfg();
    poke(&s, 0x08, 0x0000_3210);
    assert_eq!(peek(&s, 0x08), 0x3210);
    for n in 0..4 {
        assert_eq!(s.selected_port(n), Some(n));
    }
    // EXTICR2 covers lines 4–7, EXTICR3 8–11, EXTICR4 12–15.
    poke(&s, 0x14, 0x0000_0004);
    assert_eq!(s.selected_port(12), Some(4));
    // Only the low half-word is writable.
    poke(&s, 0x0c, 0xffff_ffff);
    assert_eq!(peek(&s, 0x0c), 0xffff);
}

#[test]
fn a_port_this_package_does_not_bond_selects_nothing() {
    // An F407VG in an LQFP100 has A–E and H. Naming port J is a field the
    // die decodes and the package has no pin for.
    let s = syscfg();
    let line0 = watch(&s, "exti0");
    s.set_pin(0, 0, true);
    assert!(high(&line0));
    select(&s, 0, 9); // port J, past `ports = 9`
    assert_eq!(s.selected_port(0), None);
    assert!(!high(&line0));
    assert!(Device::sink(&s, "pj0", &[WireId::new(1)]).is_none());
    assert!(Device::sink(&s, "pi0", &[WireId::new(1)]).is_some());
}

#[test]
fn a_pin_reaches_the_mux_through_a_wire() {
    let s = syscfg();
    let line3 = watch(&s, "exti3");
    select(&s, 3, 3); // port D
    let src = WireId::new(1);
    let pin = Device::sink(&s, "pd3", &[src]).expect("pd3");
    assert_eq!(pin.line, 3);
    // A net holds its sinks weakly, so the device has to own this one.
    let weak = Arc::downgrade(&pin.sink);
    drop(pin);
    let alive = weak.upgrade().expect("the controller still owns it");
    alive.set_level(src, 0, Level::High);
    assert!(high(&line3));
    alive.set_level(src, 0, Level::Low);
    assert!(!high(&line3));
}

#[test]
fn memrmp_reads_back_and_only_mem_mode_is_writable() {
    let s = Syscfg::build(Variant::F4, 9, 0);
    assert_eq!(peek(&s, 0x00), 0);
    poke(&s, 0x00, 0x3);
    assert_eq!(peek(&s, 0x00), 0x3, "MEM_MODE = SRAM at zero");
    assert_eq!(s.mem_mode(), 3);
    poke(&s, 0x00, 0xffff_ffff);
    assert_eq!(peek(&s, 0x00), 0x3, "and only MEM_MODE is writable");

    // A board whose BOOT pins select the system bootloader says so.
    let boot = Syscfg::build(Variant::F4, 9, 1);
    assert_eq!(peek(&boot, 0x00), 1);
    poke(&boot, 0x00, 0);
    Device::reset(&boot, ResetKind::Cold);
    assert_eq!(peek(&boot, 0x00), 1);
}

/// An F407-shaped board: 64 KiB of "flash" at 0x08000000 and 16 KiB of
/// "SRAM" at 0x20000000, with the alias over both at zero.
///
/// Small stores rather than the part's real sizes, because what is being
/// tested is the decode and not the geometry.
fn boot_rig() -> (Arc<Syscfg>, Arc<AddressSpace>) {
    use crate::core::space::RamStore;

    const FLASH: u64 = 0x0800_0000;
    const SRAM: u64 = 0x2000_0000;
    let s = Arc::new(Syscfg::build_with_boot(
        Variant::F4,
        9,
        0,
        0x1_0000,
        [
            FLASH, NO_SOURCE, NO_SOURCE, SRAM, NO_SOURCE, NO_SOURCE, NO_SOURCE, NO_SOURCE,
        ],
    ));
    // Shared as a machine shares it, so the alias's passage is used.
    let space = AddressSpace::new("mem", 32).into_shared();
    {
        let mut topo = space.topology();
        topo.map(
            Arc::new(Region::ram("flash", Arc::new(RamStore::new(0x1_0000)))) as RegionRef,
            FLASH,
        )
        .expect("flash maps");
        topo.map(
            Arc::new(Region::ram("sram", Arc::new(RamStore::new(0x4000)))) as RegionRef,
            SRAM,
        )
        .expect("sram maps");
        topo.map(Device::region(s.as_ref(), "boot").expect("a boot alias"), 0)
            .expect("the alias maps");
        topo.map(Arc::clone(&s.region), 0x4001_3800)
            .expect("the registers map");
    }
    (s, space)
}

/// Bind `s` to `space` the way the machine layer would.
fn bind_boot(s: &Syscfg, space: &Arc<AddressSpace>) {
    s.attach_boot_sources("syscfg", space)
        .expect("the sources resolve");
}

#[test]
fn memrmp_switches_the_boot_alias_to_sram() {
    // The whole point of the register: what is at zero changes.
    let (s, space) = boot_rig();
    bind_boot(&s, &space);

    let attrs = MemAttrs::DEFAULT;
    space
        .write(0x0800_0010, Width::U32, 0xf1a5_4001, attrs)
        .expect("flash is writable in this rig");
    space
        .write(0x2000_0010, Width::U32, 0x5a5a_0001, attrs)
        .expect("sram");

    assert_eq!(s.boot_target(), Some(0x0800_0000));
    assert_eq!(space.read(0x10, Width::U32, attrs).ok(), Some(0xf1a5_4001));

    // MEM_MODE = 11: SRAM1 at zero (RM0090 §9.2.1).
    space
        .write(0x4001_3800, Width::U32, 3, attrs)
        .expect("MEMRMP is writable");
    assert_eq!(s.boot_target(), Some(0x2000_0000));
    assert_eq!(
        space.read(0x10, Width::U32, attrs).ok(),
        Some(0x5a5a_0001),
        "0x00000000 still reads flash after a remap to SRAM"
    );

    // And it is the same memory, not a copy: a store through the alias is
    // visible at SRAM's own address.
    space
        .write(0x20, Width::U32, 0xdead_beef, attrs)
        .expect("the alias is writable");
    assert_eq!(
        space.read(0x2000_0020, Width::U32, MemAttrs::DEBUG).ok(),
        Some(0xdead_beef)
    );

    // Back to flash, and a reset takes the window back with the register.
    space
        .write(0x4001_3800, Width::U32, 0, attrs)
        .expect("back");
    assert_eq!(space.read(0x10, Width::U32, attrs).ok(), Some(0xf1a5_4001));
    space
        .write(0x4001_3800, Width::U32, 3, attrs)
        .expect("sram");
    Device::reset(s.as_ref(), ResetKind::Cold);
    assert_eq!(s.boot_target(), Some(0x0800_0000));
}

#[test]
fn the_boot_alias_is_plain_memory_to_a_cache_and_a_remap_moves_the_generation() {
    use crate::core::space::{AccessCache, Perms};

    let (s, space) = boot_rig();
    bind_boot(&s, &space);
    let attrs = MemAttrs::DEFAULT;
    space
        .write(0x0800_0010, Width::U32, 0xf1a5_4001, attrs)
        .expect("flash");
    space
        .write(0x2000_0010, Width::U32, 0x5a5a_0001, attrs)
        .expect("sram");

    // The window publishes itself clear, so a fetch cache finds the flash
    // behind it — what lets a translated core run blocks at zero.
    let span = space
        .direct_span(0, 0x1000, Perms::EXEC)
        .expect("the alias resolves to the memory behind it");
    assert_eq!(span.read_value(0x10, Width::U32), Some(0xf1a5_4001));
    let mut others = Vec::new();
    space
        .aliasing()
        .expect("a map")
        .each_other(0x10, 0x14, |a, b| others.push((a, b)));
    assert_eq!(
        others,
        [(0x0800_0010, 0x0800_0014)],
        "this rig's flash is RAM"
    );

    // A remap is a new generation, and the same cache then reads SRAM.
    let mut cache = AccessCache::new();
    assert_eq!(cache.load(&space, 0x10, Width::U32, attrs), Ok(0xf1a5_4001));
    let g = space.generation();
    space
        .write(0x4001_3800, Width::U32, 3, attrs)
        .expect("MEMRMP");
    assert_ne!(space.generation(), g, "a remap is a generation");
    assert_eq!(cache.load(&space, 0x10, Width::U32, attrs), Ok(0x5a5a_0001));
    // Rewriting MEMRMP with the value it holds moves nothing.
    let g = space.generation();
    space
        .write(0x4001_3800, Width::U32, 3, attrs)
        .expect("MEMRMP");
    assert_eq!(space.generation(), g);

    // And SRAM now has two names, each the other's.
    let aliasing = space.aliasing().expect("a map");
    others.clear();
    aliasing.each_other(0x10, 0x14, |a, b| others.push((a, b)));
    assert_eq!(others, [(0x2000_0010, 0x2000_0014)]);
    others.clear();
    aliasing.each_other(0x2000_0010, 0x2000_0014, |a, b| others.push((a, b)));
    assert_eq!(others, [(0x10, 0x14)]);

    // An encoding with no memory publishes nothing: the window is the
    // decoder's again, and faults.
    space
        .write(0x4001_3800, Width::U32, 1, attrs)
        .expect("MEMRMP");
    assert!(space.direct_span(0, 4, Perms::READ).is_none());
    assert!(cache.load(&space, 0x10, Width::U32, attrs).is_err());
}

#[test]
fn a_mem_mode_this_board_gave_no_memory_faults_rather_than_aliasing_the_wrong_thing() {
    // MEM_MODE = 01 is the system bootloader and 10 the FSMC; an F407VG in
    // an LQFP100 has neither modelled here, and a silent alias to flash
    // would be a board that lies about what it is.
    let (s, space) = boot_rig();
    bind_boot(&s, &space);
    space
        .write(0x4001_3800, Width::U32, 1, MemAttrs::DEFAULT)
        .expect("MEMRMP");
    assert_eq!(s.boot_target(), None);
    assert!(space.read(0x10, Width::U32, MemAttrs::DEFAULT).is_err());
}

#[test]
fn an_unbound_alias_and_a_bad_source_are_both_refused_rather_than_silent() {
    // Nothing bound: the window has no space to forward into.
    let (_s, space) = boot_rig();
    assert!(space.read(0x10, Width::U32, MemAttrs::DEFAULT).is_err());

    // A `boot-sources` entry naming an address the space has nothing at is
    // a machine-file bug, and bind is where it is caught.
    let other = Arc::new(Syscfg::build_with_boot(
        Variant::F4,
        9,
        0,
        0x1000,
        [
            0xdead_0000,
            NO_SOURCE,
            NO_SOURCE,
            NO_SOURCE,
            NO_SOURCE,
            NO_SOURCE,
            NO_SOURCE,
            NO_SOURCE,
        ],
    ));
    assert!(other.attach_boot_sources("syscfg", &space).is_err());

    // And a block with no `boot-sources` publishes no alias at all.
    assert!(Device::region(&syscfg(), "boot").is_none());
}

#[test]
fn boot_sources_without_a_window_is_a_property_error() {
    let props = Props::new().with(
        "boot-sources",
        Value::from(alloc::vec![Value::from(0x0800_0000u64)]),
    );
    assert!(Syscfg::new(&props).is_err(), "no `boot-size`");
    let sized = Props::new()
        .with(
            "boot-sources",
            Value::from(alloc::vec![Value::from(0x0800_0000u64)]),
        )
        .with("boot-size", Value::from(0x1000u64));
    assert!(Syscfg::new(&sized).is_ok());
}

#[test]
fn the_f4_compensation_cell_is_ready_once_it_is_powered() {
    let s = syscfg();
    assert_eq!(peek(&s, 0x20), 0);
    poke(&s, 0x20, CMPCR_CMP_PD);
    assert_eq!(peek(&s, 0x20), CMPCR_CMP_PD | CMPCR_READY);
    // READY is read-only: writing it without CMP_PD leaves it clear.
    poke(&s, 0x20, CMPCR_READY);
    assert_eq!(peek(&s, 0x20), 0);
}

#[test]
fn the_l4_map_is_a_different_map() {
    let s = Syscfg::build(Variant::L4, 8, 0);
    assert_eq!(s.variant().register_bytes(), L4_BYTES);
    // FWDIS comes up set and software may only ever clear it.
    assert_eq!(peek(&s, 0x04) & CFGR1_FWDIS, CFGR1_FWDIS);
    poke(&s, 0x04, 0);
    assert_eq!(peek(&s, 0x04) & CFGR1_FWDIS, 0);
    poke(&s, 0x04, CFGR1_FWDIS);
    assert_eq!(peek(&s, 0x04) & CFGR1_FWDIS, 0, "only a reset sets it");
    Device::reset(&s, ResetKind::Cold);
    assert_eq!(peek(&s, 0x04) & CFGR1_FWDIS, CFGR1_FWDIS);

    // CFGR2's locks are set-only and SPF is write-one-to-clear.
    poke(&s, 0x1c, CFGR2_LOCKS);
    assert_eq!(peek(&s, 0x1c), CFGR2_LOCKS);
    poke(&s, 0x1c, 0);
    assert_eq!(peek(&s, 0x1c), CFGR2_LOCKS);

    // SWPR and SWPR2 are set-only; SKR is write-only.
    poke(&s, 0x20, 0x0000_00f0);
    poke(&s, 0x20, 0x0000_0003);
    assert_eq!(peek(&s, 0x20), 0x0000_00f3);
    poke(&s, 0x28, 0x8000_0000);
    assert_eq!(peek(&s, 0x28), 0x8000_0000);
    poke(&s, 0x24, 0xca);
    assert_eq!(peek(&s, 0x24), 0, "SKR is write-only");
    // And the erase never leaves SRAM2 busy, so a polling loop finishes.
    poke(&s, 0x18, 1);
    assert_eq!(peek(&s, 0x18), 0);
}

#[test]
fn an_f4_does_not_decode_the_l4_s_registers() {
    let s = syscfg();
    assert_eq!(s.variant().register_bytes(), F4_BYTES);
    poke(&s, 0x1c, 0xffff_ffff);
    assert_eq!(peek(&s, 0x1c), 0, "CFGR2 is not an F4 register");
}

#[test]
fn a_debug_write_is_refused_and_a_debug_read_is_free() {
    let s = syscfg();
    s.set_pin(1, 0, true);
    assert_eq!(
        s.regs.write(0x08, &1u32.to_le_bytes(), MemAttrs::DEBUG),
        Err(BusError::BadAccess)
    );
    assert_eq!(s.selected_port(0), Some(0), "the mux did not move");
    let mut word = [0u8; 4];
    s.regs
        .read(0x08, &mut word, MemAttrs::DEBUG)
        .expect("a peek at EXTICR1 is free");
    assert_eq!(u32::from_le_bytes(word), 0);
}

#[test]
fn a_reset_clears_the_mux_but_not_the_levels_the_ports_are_driving() {
    let s = syscfg();
    let line0 = watch(&s, "exti0");
    select(&s, 0, 1);
    s.set_pin(1, 0, true);
    s.set_pin(0, 0, true);
    assert!(high(&line0));
    Device::reset(&s, ResetKind::Warm);
    assert_eq!(s.selected_port(0), Some(0), "back to port A");
    assert!(high(&line0), "PA0 is still being held high by its port");
}

#[test]
fn only_a_full_word_is_a_legal_access() {
    let s = syscfg();
    let mut byte = [0u8; 1];
    assert_eq!(
        s.regs.read(0x08, &mut byte, MemAttrs::DEFAULT),
        Err(BusError::BadAccess)
    );
    assert_eq!(
        s.regs.constraints(),
        AccessConstraints::word(Width::U32, Endian::Little)
    );
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let saved = Syscfg::build(Variant::L4, 8, 1);
    poke(&saved, 0x00, 0x7);
    poke(&saved, 0x04, 0x0080_0100);
    poke(&saved, 0x08, 0x0000_1234);
    poke(&saved, 0x0c, 0x0000_5670);
    poke(&saved, 0x10, 0x0000_0007);
    poke(&saved, 0x14, 0x0000_0021);
    poke(&saved, 0x1c, 0x5);
    poke(&saved, 0x20, 0x0f0f_0f0f);
    poke(&saved, 0x28, 0x1234_5678);
    // EXTICR1 = 0x1234 points line 2 at port C, and EXTICR4's top field
    // is zero, so line 15 is still watching port A.
    saved.set_pin(2, 2, true);
    saved.set_pin(0, 15, true);

    let mut shape = MachineShape::new();
    shape.add_device("syscfg", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("syscfg", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = Syscfg::build(Variant::L4, 8, 1);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("syscfg", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    let offsets = [
        0x00, 0x04, 0x08, 0x0c, 0x10, 0x14, 0x18, 0x1c, 0x20, 0x24, 0x28,
    ];
    let before: Vec<u32> = offsets.iter().map(|o| peek(&saved, *o)).collect();
    let after: Vec<u32> = offsets.iter().map(|o| peek(&restored, *o)).collect();
    assert_eq!(before, after);
    // And the levels came across: the mux publishes the same lines.
    let lines_before: Vec<bool> = (0..LINES).map(|n| saved.line_level(n)).collect();
    let lines_after: Vec<bool> = (0..LINES).map(|n| restored.line_level(n)).collect();
    assert_eq!(lines_before, lines_after);
    assert!(lines_after.iter().any(|v| *v), "something was high");
}

#[test]
fn a_snapshot_of_another_variant_is_refused() {
    let saved = Syscfg::build(Variant::L4, 8, 0);
    let mut shape = MachineShape::new();
    shape.add_device("syscfg", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("syscfg", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("syscfg", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    assert!(Device::load(&syscfg(), &mut chunk.reader()).is_err());
}

#[test]
fn a_property_this_class_does_not_know_is_a_typo() {
    let props = Props::new().with("variant", Value::from("l4"));
    assert_eq!(Syscfg::new(&props).unwrap().variant(), Variant::L4);
    assert!(Syscfg::new(&Props::new().with("variant", Value::from("f7"))).is_err());
    assert!(Syscfg::new(&Props::new().with("port-count", Value::from(9u64))).is_err());
    assert_eq!(Syscfg::new(&Props::new()).unwrap().ports(), MAX_PORTS);
}

#[test]
fn the_class_is_registrable_and_constructs_through_the_registry() {
    let mut reg = Registry::new();
    register(&mut reg).unwrap();
    assert!(register(&mut reg).is_err(), "twice is a collision");
    let device = reg.create(CLASS_NAME, &Props::new()).unwrap();
    assert_eq!(device.class().name, CLASS_NAME);
}

// -----------------------------------------------------------------------
// The clock gate
// -----------------------------------------------------------------------

#[test]
fn a_block_whose_clock_is_disabled_reads_as_zero_and_drops_writes() {
    // GitHub issue #14, and the classic EXTI bug in one test: with
    // `RCC_APB2ENR.SYSCFGEN` clear the block is not readable — every
    // register answers zero — and `EXTICR` will not take a value, so every
    // line stays pointed where it was.
    let s = syscfg();
    select(&s, 4, 1);
    poke(&s, 0x04, 0x0004_0000);

    let id = WireId::new(1);
    let pin = Device::sink(&s, gate::ENABLE_PIN, &[id]).expect("a SYSCFG has `enable`");
    // Drawing the wire is the assertion that the clock is RCC's to give,
    // and an `xxENR` bit resets low.
    assert_eq!(peek(&s, 0x08), 0, "the whole block reads as zero");
    assert_eq!(peek(&s, 0x04), 0, "PMC included");
    let mut word = [0u8; 4];
    s.regs
        .read(0x08, &mut word, MemAttrs::DEBUG)
        .expect("a debug read of a gated block is answered");
    assert_eq!(u32::from_le_bytes(word), 0, "and so does a debug read");

    select(&s, 4, 2);
    assert_eq!(
        s.selected_port(4),
        Some(1),
        "the write was not effective, so the mux did not move"
    );

    pin.sink.set_level(id, 0, Level::High);
    // The registers kept their values across the gating: removing a clock
    // is not a reset, and `SYSCFGRST` is the pin that resets.
    assert_eq!(peek(&s, 0x0c) & 0xf, 1, "EXTICR2's line 4 field");
    assert_eq!(peek(&s, 0x04), 0x0004_0000);
    select(&s, 4, 2);
    assert_eq!(s.selected_port(4), Some(2), "and now the clock is running");
}

#[test]
fn a_pin_handed_out_twice_is_the_wired_or_of_both() {
    // The port's own wire and a button's copper on one GPIO input: the
    // port re-publishing its pin (nothing, for an input) must not drop
    // the button, or its release makes no edge.
    let s = syscfg();
    let line2 = watch(&s, "exti2");
    let (port, button) = (WireId::new(1), WireId::new(2));
    let from_port = Device::sink(&s, "pa2", &[port]).expect("pa2");
    let from_button = Device::sink(&s, "pa2", &[button]).expect("pa2 again");
    from_button.sink.set_level(button, 2, Level::High);
    assert!(high(&line2), "pressed");
    from_port.sink.set_level(port, 2, Level::Low);
    assert!(high(&line2), "the port's low does not overrule the button");
    from_button.sink.set_level(button, 2, Level::Low);
    assert!(!high(&line2), "released");
    from_port.sink.set_level(port, 2, Level::High);
    assert!(high(&line2), "either input alone raises it");
}

#[test]
fn a_gated_mux_still_forwards_a_pin_to_its_line() {
    // The mux between two clocked devices is combinational routing, and
    // `EXTICR` cannot move while the gate is shut, so a level arriving
    // from a port reaches its EXTI line as it did. Dropping it would leave
    // this block's record of what the ports drive quietly wrong, with
    // nothing to re-announce it when the clock came back.
    let s = syscfg();
    let line0 = watch(&s, "exti0");
    let _enable = Device::sink(&s, gate::ENABLE_PIN, &[WireId::new(1)]);
    let src = WireId::new(2);
    let pa0 = Device::sink(&s, "pa0", &[src]).expect("pa0");
    pa0.sink.set_level(src, 0, Level::High);
    assert!(high(&line0), "the line followed the pin");
    assert_eq!(peek(&s, 0x08), 0, "though the block cannot be read to see");
    pa0.sink.set_level(src, 0, Level::Low);
    assert!(!high(&line0));
}

#[test]
fn the_boot_alias_is_not_gated() {
    // The alias at zero answers the reset vector fetch, which happens
    // before any software has enabled any clock, so a window that went
    // dead without `SYSCFGEN` would be a machine that cannot start. What
    // *does* stop is moving it: `MEMRMP` is a register like any other.
    let (s, space) = boot_rig();
    bind_boot(&s, &space);
    let attrs = MemAttrs::DEFAULT;
    space
        .write(0x0800_0010, Width::U32, 0xf1a5_4001, attrs)
        .expect("flash is writable in this rig");

    let _enable = Device::sink(s.as_ref(), gate::ENABLE_PIN, &[WireId::new(1)]).expect("`enable`");
    assert_eq!(
        space.read(0x10, Width::U32, attrs).ok(),
        Some(0xf1a5_4001),
        "the core still fetches through the alias"
    );
    assert_eq!(
        space.read(0x4001_3800, Width::U32, attrs).ok(),
        Some(0),
        "while the registers beside it answer nothing"
    );
    // MEM_MODE = 11 would put SRAM at zero, if the write reached anything.
    space
        .write(0x4001_3800, Width::U32, 3, attrs)
        .expect("a gated write is dropped, not faulted");
    assert_eq!(
        s.boot_target(),
        Some(0x0800_0000),
        "the window did not move"
    );
}

#[test]
fn an_unwired_enable_leaves_the_block_clocked() {
    // Every board written before the gate existed draws no `enable` wire,
    // and none of them may go deaf because this landed.
    let s = syscfg();
    select(&s, 7, 3);
    assert_eq!(s.selected_port(7), Some(3));
}

#[test]
fn the_reset_pin_puts_the_register_file_back() {
    // `RCC_APB2RSTR.SYSCFGRST`, as a level: the block is deaf while it
    // stands and comes back at its reset values when it is let go.
    let s = syscfg();
    let line0 = watch(&s, "exti0");
    s.set_pin(1, 0, true); // PB0 high
    select(&s, 0, 1);
    assert!(high(&line0));

    let id = WireId::new(2);
    let pin = Device::sink(&s, gate::RESET_PIN, &[id]).expect("a SYSCFG has `reset`");
    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(peek(&s, 0x08), 0, "held in reset, the block is deaf");
    assert_eq!(
        s.selected_port(0),
        Some(0),
        "and every line is back on port A"
    );
    assert!(!high(&line0), "which nothing is driving");
    select(&s, 0, 1);
    pin.sink.set_level(id, 0, Level::Low);
    assert_eq!(peek(&s, 0x08), 0, "what it kept is the reset value");
    // The pin levels survived, so pointing a line back at PB0 finds it
    // still high rather than publishing an edge nothing made.
    select(&s, 0, 1);
    assert!(high(&line0));
}

#[test]
fn the_schema_and_the_device_agree_about_pins_and_regions() {
    let s = Syscfg::build(Variant::F4, MAX_PORTS, 0);
    let schema = schema();
    let src = WireId::new(1);
    for name in ["pa0", "pb15", "pk7"] {
        assert!(schema.port_named(name).is_some(), "{name}");
        assert!(Device::sink(&s, name, &[src]).is_some(), "{name}");
    }
    assert!(schema.port_named("pl0").is_none());
    assert!(schema.port_named("pa16").is_none());
    for n in [0u32, 15] {
        assert!(schema.port_named(&format!("exti{n}")).is_some());
    }
    assert!(schema.port_named("exti16").is_none());
    // And the two the clock gate brings.
    for pin in [gate::ENABLE_PIN, gate::RESET_PIN] {
        assert!(schema.port_named(pin).is_some());
        assert!(Device::sink(&s, pin, &[src]).is_some());
    }
    assert!(Device::region(&s, "").is_some());
    assert!(Device::region(&s, "regs").is_some());
    assert!(Device::region(&s, "mux").is_none());
}

// -- the WB -------------------------------------------------------------

/// A wire with one source, so an output has something to drive.
fn dummy_source() -> WireSource {
    let id = WireId::new(9);
    WireSource::new(Wire::builder().source(id).build_shared(), id)
}

/// A WB55's SYSCFG: ports A–H behind the mux (F and G are never wired).
fn wb() -> Syscfg {
    Syscfg::build(Variant::Wb, 8, 0)
}

#[test]
fn a_wb_has_the_rm0434_map_and_reset_values() {
    let s = wb();
    assert_eq!(s.variant().register_bytes(), 0x114, "through SIPCR");
    assert_eq!(peek(&s, 0x04), 0x7c00_0001, "CFGR1: FPU_IE[4:0], bit 0");
    assert_eq!(peek(&s, 0x30), 0x0000_0002, "VREFBUF_CSR: HIZ");
    for offset in [0x00, 0x18, 0x1c, 0x34, 0x100, 0x104, 0x108, 0x10c, 0x110] {
        assert_eq!(peek(&s, offset), 0, "{offset:#x}");
    }
    // MEM_MODE is three bits and alone; CFGR1 keeps its reserved bit 0.
    poke(&s, 0x00, u32::MAX);
    assert_eq!(peek(&s, 0x00), 0x7);
    poke(&s, 0x04, 0);
    assert_eq!(peek(&s, 0x04), 1);
    poke(&s, 0x04, u32::MAX);
    assert_eq!(peek(&s, 0x04), 0xfc5f_0101);
    // There is no firewall to switch on.
    assert!(s.connect(FWDIS_PIN, dummy_source()).is_err());
    let built = Syscfg::new(&Props::new().with("variant", Value::from("wb")));
    assert_eq!(built.map(|s| s.variant()).ok(), Some(Variant::Wb));
}

#[test]
fn wb_exticr_fields_are_three_bits_and_seven_is_port_h() {
    let s = wb();
    poke(&s, 0x08, 0xffff_ffff);
    assert_eq!(peek(&s, 0x08), 0x7777, "EXTI0[2:0]…EXTI3[2:0]");
    poke(&s, 0x08, 0x0007);
    assert_eq!(s.selected_port(0), Some(7), "PH0");
    s.set_pin(7, 0, true);
    assert!(s.line_level(0));
}

#[test]
fn wb_sram2_erase_needs_the_key_and_c2rfd_is_set_only() {
    let s = wb();
    // Without the key the erase does not start; with it, it is done at
    // once, so SRAM2BSY never holds a polling loop.
    poke(&s, 0x18, 1);
    assert_eq!(peek(&s, 0x18), 0);
    poke(&s, 0x24, 0xca);
    poke(&s, 0x24, 0x53);
    assert!(s.regs.state.lock().skr_unlocked);
    poke(&s, 0x18, 1);
    assert_eq!(peek(&s, 0x18) & 0b11, 0);
    // A wrong key re-protects it.
    poke(&s, 0x24, 0x11);
    assert!(!s.regs.state.lock().skr_unlocked);
    poke(&s, 0x18, 1 << 31);
    poke(&s, 0x18, 0);
    assert_eq!(peek(&s, 0x18), 1 << 31, "C2RFD: writing 0 has no effect");
    Device::reset(&s, ResetKind::Warm);
    assert_eq!(peek(&s, 0x18), 0);
}

#[test]
fn wb_premasks_keep_their_defined_bits_and_sipcr_is_cpu2_s() {
    let s = wb();
    for (offset, mask) in [
        (0x100, 0xffe0_e000u32),
        (0x104, 0x0015_0000),
        (0x108, 0xffff_1f79),
        (0x10c, 0x0075_ff7f),
    ] {
        poke(&s, offset, u32::MAX);
        assert_eq!(peek(&s, offset), mask, "{offset:#x}");
    }
    assert_eq!(
        s.regs
            .write(0x110, &u32::MAX.to_le_bytes(), MemAttrs::DEFAULT),
        Err(BusError::Protected),
        "CPU1 may not write SIPCR"
    );
    assert_eq!(peek(&s, 0x110), 0);
}

#[test]
fn wb_vrefbuf_is_ready_as_soon_as_it_is_enabled() {
    let s = wb();
    // HAL_SYSCFG_EnableVREFBUF: clear HIZ, set ENVR, wait for VRR.
    poke(&s, 0x30, 0b0001);
    assert_eq!(peek(&s, 0x30), 0b1001);
    poke(&s, 0x30, u32::MAX);
    assert_eq!(peek(&s, 0x30), 0b1111);
    poke(&s, 0x34, u32::MAX);
    assert_eq!(peek(&s, 0x34), 0x3f, "TRIM[5:0]");
    poke(&s, 0x30, 0);
    assert_eq!(peek(&s, 0x30), 0);
}

#[test]
fn a_wb_snapshot_round_trips_to_identical_state() {
    let saved = wb();
    poke(&saved, 0x04, 0x0010_0100);
    poke(&saved, 0x0c, 0x0000_7071);
    poke(&saved, 0x18, 1 << 31);
    poke(&saved, 0x20, 0x0000_ff00);
    poke(&saved, 0x24, 0xca);
    poke(&saved, 0x30, 0b0101);
    poke(&saved, 0x34, 0x21);
    poke(&saved, 0x100, 0x0020_e000);
    poke(&saved, 0x10c, 0x0040_0001);
    saved.set_pin(7, 7, true);

    let save = |s: &Syscfg| {
        let mut shape = MachineShape::new();
        shape.add_device("syscfg", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("syscfg", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(s, &mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    };
    let load = |s: &Syscfg, bytes: &[u8]| {
        let reader = StateReader::new(bytes).unwrap();
        let chunk = reader
            .load("syscfg", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(s, &mut chunk.reader())
    };
    let bytes = save(&saved);
    let restored = wb();
    load(&restored, &bytes).unwrap();
    assert_eq!(save(&restored), bytes, "identical state");
    for offset in [
        0x04, 0x0c, 0x18, 0x20, 0x30, 0x34, 0x100, 0x104, 0x108, 0x10c,
    ] {
        assert_eq!(peek(&saved, offset), peek(&restored, offset), "{offset:#x}");
    }
    // Half a key sequence came across too.
    poke(&restored, 0x24, 0x53);
    assert!(restored.regs.state.lock().skr_unlocked);
    // An L4 does not load it.
    assert!(load(&Syscfg::build(Variant::L4, 8, 0), &bytes).is_err());
}

#[test]
fn a_c0_has_cfgr1_at_zero_and_no_exticr() {
    let s = Syscfg::build(Variant::C0, 6, 0);
    assert_eq!(s.variant().register_bytes(), 0x100, "through ITLINE31");
    for offset in (0..0x100).step_by(4) {
        assert_eq!(peek(&s, offset), 0, "{offset:#x}");
    }
    poke(&s, 0x00, u32::MAX);
    assert_eq!(peek(&s, 0x00), C0_CFGR1_MASK, "CFGR1's defined bits");
    assert_eq!(C0_CFGR1_MASK, 0x01df_00fb);
    poke(&s, 0x08, u32::MAX);
    assert_eq!(peek(&s, 0x08), 0, "no EXTICR on a C0");
    poke(&s, 0x18, u32::MAX);
    assert_eq!(peek(&s, 0x18), 1, "CFGR2: LOCKUP_LOCK");
    poke(&s, 0x3c, u32::MAX);
    assert_eq!(peek(&s, 0x3c), 0x0fff, "CFGR3: PINMUX0..5");
    poke(&s, 0x80, u32::MAX);
    assert_eq!(peek(&s, 0x80), 0, "ITLINE0 is read-only");
    let built = Syscfg::new(&Props::new().with("variant", Value::from("c0")));
    assert_eq!(built.map(|s| s.variant()).ok(), Some(Variant::C0));
}

#[test]
fn the_mem_mode_inputs_set_the_reset_value_and_only_at_a_reset() {
    let s = Syscfg::build(Variant::C0, 6, 0);
    let ids = WireIdAllocator::new();
    let (a, b) = (ids.alloc(), ids.alloc());
    let bit0 = Device::sink(&s, "mem-mode0", &[a]).expect("mem-mode0");
    let bit1 = Device::sink(&s, "mem-mode1", &[b]).expect("mem-mode1");
    assert!(Device::sink(&s, "mem-mode2", &[a]).is_none());
    // System memory: 01.
    bit0.sink.set_level(a, bit0.line, Level::High);
    assert_eq!(s.mem_mode(), 0, "latched at reset, not on the edge");
    Device::reset(&s, ResetKind::Warm);
    assert_eq!(s.mem_mode(), 1);
    // SRAM: 11, again only from the next reset.
    bit1.sink.set_level(b, bit1.line, Level::High);
    assert_eq!(s.mem_mode(), 1);
    Device::reset(&s, ResetKind::Cold);
    assert_eq!(s.mem_mode(), 3);
    // Software still moves it after reset (RM0490 §3.1.1).
    poke(&s, 0x00, 0);
    assert_eq!(s.mem_mode(), 0);
    // Unwired, `memrmp-reset` decides as before.
    let plain = Syscfg::build(Variant::C0, 6, 3);
    Device::reset(&plain, ResetKind::Cold);
    assert_eq!(plain.mem_mode(), 3);
}

#[test]
fn a_c0_mem_mode_moves_the_boot_alias() {
    use crate::core::space::RamStore;

    const FLASH: u64 = 0x0800_0000;
    const SRAM: u64 = 0x2000_0000;
    let s = Arc::new(Syscfg::build_with_boot(
        Variant::C0,
        6,
        0,
        0x1000,
        [
            FLASH, NO_SOURCE, FLASH, SRAM, NO_SOURCE, NO_SOURCE, NO_SOURCE, NO_SOURCE,
        ],
    ));
    let space = Arc::new(AddressSpace::new("mem", 32));
    {
        let mut topo = space.topology();
        topo.map(
            Arc::new(Region::ram("flash", Arc::new(RamStore::new(0x1000)))) as RegionRef,
            FLASH,
        )
        .unwrap();
        topo.map(
            Arc::new(Region::ram("sram", Arc::new(RamStore::new(0x1000)))) as RegionRef,
            SRAM,
        )
        .unwrap();
        topo.map(Device::region(s.as_ref(), "boot").unwrap(), 0)
            .unwrap();
        topo.map(Arc::clone(&s.region), 0x4001_0000).unwrap();
    }
    bind_boot(&s, &space);
    assert_eq!(s.boot_target(), Some(FLASH));
    let attrs = MemAttrs::DEFAULT;
    // MEM_MODE = 11, with PA11_RMP beside it: SRAM at zero.
    space.write(0x4001_0000, Width::U32, 0x0b, attrs).unwrap();
    assert_eq!(s.boot_target(), Some(SRAM));
    // 10 is the main flash again (RM0490 §9.1.1).
    space.write(0x4001_0000, Width::U32, 0x02, attrs).unwrap();
    assert_eq!(s.boot_target(), Some(FLASH));
}

#[test]
fn a_c0_snapshot_round_trips_to_identical_state() {
    let saved = Syscfg::build(Variant::C0, 6, 0);
    poke(&saved, 0x00, 0x0010_0018);
    poke(&saved, 0x18, 1);
    poke(&saved, 0x3c, 0x0a5);
    let save = |s: &Syscfg| {
        let mut shape = MachineShape::new();
        shape.add_device("syscfg", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("syscfg", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(s, &mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    };
    let bytes = save(&saved);
    let restored = Syscfg::build(Variant::C0, 6, 0);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("syscfg", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    assert_eq!(save(&restored), bytes, "identical state");
    for offset in [0x00, 0x18, 0x3c] {
        assert_eq!(peek(&saved, offset), peek(&restored, offset), "{offset:#x}");
    }
    // Another variant does not load it.
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("syscfg", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    assert!(Device::load(&Syscfg::build(Variant::Wb, 6, 0), &mut chunk.reader()).is_err());
}

#[test]
fn an_h7_has_pmcr_exticr_the_compensation_cell_and_the_user_registers() {
    let s = Syscfg::new(
        &Props::new()
            .with("variant", Value::from("h7"))
            .with("package", Value::from(2u64)),
    )
    .expect("an H7 SYSCFG");
    assert_eq!(s.variant(), Variant::H7);
    assert_eq!(s.variant().register_bytes(), 0x400);
    // No MEMRMP: the boot address is an option byte.
    poke(&s, 0x00, u32::MAX);
    assert_eq!(peek(&s, 0x00), 0);
    poke(&s, 0x04, u32::MAX);
    assert_eq!(peek(&s, 0x04), 0x0fe0_03ff, "PMCR's bits");
    // EXTICR is where an F4 has it, four bits a line.
    poke(&s, 0x14, 0x2000);
    assert_eq!(peek(&s, 0x14), 0x2000);
    assert_eq!(s.selected_port(15), Some(2));
    // CFGR's locks are set-only.
    poke(&s, 0x18, 0x8000);
    poke(&s, 0x18, 0);
    assert_eq!(peek(&s, 0x18), 0x8000);
    // The compensation cell is ready once it is enabled, which is what
    // HAL_EnableCompensationCell waits on.
    assert_eq!(peek(&s, 0x20), 0);
    poke(&s, 0x20, 1);
    assert_eq!(peek(&s, 0x20), 0x101);
    poke(&s, 0x28, 0x1ff);
    assert_eq!(peek(&s, 0x28), 0xff);
    // PWRCR.ODEN, on the way to VOS0.
    poke(&s, 0x2c, 1);
    assert_eq!(peek(&s, 0x2c), 1);
    // Read-only identification.
    assert_eq!(peek(&s, 0x124), 2, "TQFP144");
    poke(&s, 0x124, 0);
    assert_eq!(peek(&s, 0x124), 2);
    assert_eq!(peek(&s, 0x300), 0x00aa_0001, "RDP level 0, banks unswapped");
    assert_eq!(peek(&s, 0x308) >> 16, 0x0800, "BOOT_ADD0");
    assert_eq!(peek(&s, 0x30c), 0x1ff0, "BOOT_ADD1");
    // `package` belongs to the H7.
    assert!(Syscfg::new(&Props::new().with("package", Value::from(2u64))).is_err());
}

#[test]
fn an_h7_snapshot_round_trips_to_identical_state() {
    let saved = Syscfg::build(Variant::H7, 11, 0);
    poke(&saved, 0x04, 0x0000_0101);
    poke(&saved, 0x08, 0x4321);
    poke(&saved, 0x18, 0x0004);
    poke(&saved, 0x20, 0x0001_0001);
    poke(&saved, 0x28, 0x77);
    poke(&saved, 0x2c, 1);
    let save = |s: &Syscfg| {
        let mut shape = MachineShape::new();
        shape.add_device("syscfg", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("syscfg", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(s, &mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    };
    let bytes = save(&saved);
    let restored = Syscfg::build(Variant::H7, 11, 0);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("syscfg", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    assert_eq!(save(&restored), bytes, "identical state");
    for offset in [0x04, 0x08, 0x18, 0x20, 0x28, 0x2c] {
        assert_eq!(peek(&saved, offset), peek(&restored, offset), "{offset:#x}");
    }
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("syscfg", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    assert!(Device::load(&Syscfg::build(Variant::F4, 11, 0), &mut chunk.reader()).is_err());
}

#[test]
fn a_dual_core_h7_mirrors_bcm4_bcm7_and_the_m4s_boot_addresses() {
    use crate::core::props::Value;
    let h7 = |cores: u64| {
        Props::new()
            .with("variant", Value::from("h7"))
            .with("cores", Value::from(cores))
    };
    let s = Syscfg::new(&h7(2)).unwrap();
    assert_eq!(peek(&s, 0x304), 0x0001_0001, "UR1: BCM7, BCM4");
    assert_eq!(peek(&s, 0x30c), 0x0810_1ff0, "UR3: BCM4_ADD0, BCM7_ADD1");
    assert_eq!(peek(&s, 0x310), 0x0000_1000, "UR4: BCM4_ADD1");
    assert_eq!(peek(&s, 0x308), 0x0800_0000, "UR2: BCM7_ADD0, as BOOT_ADD0");
    let held = Syscfg::new(&h7(2).with("boot-cm4", Value::from(false))).unwrap();
    assert_eq!(peek(&held, 0x304), 0x0001_0000, "UR1: BCM7 alone");
    // The single-core part's mirrors are unchanged, and the dual-core
    // properties are the H7's.
    let single = Syscfg::new(&h7(1)).unwrap();
    assert_eq!(peek(&single, 0x304), 0);
    assert_eq!(peek(&single, 0x30c), 0x0000_1ff0);
    assert!(Syscfg::new(&h7(1).with("boot-cm4", Value::from(true))).is_err());
    assert!(Syscfg::new(&h7(3)).is_err());
    let f4 = Props::new()
        .with("variant", Value::from("f4"))
        .with("cores", Value::from(2u64));
    assert!(Syscfg::new(&f4).is_err());
}

/// A Secure, privileged access: what a U5's Secure boot code makes.
const S_PRIV: MemAttrs = MemAttrs::DEFAULT.with_secure(true).with_privileged(true);
/// A Non-secure, privileged one.
const NS_PRIV: MemAttrs = MemAttrs::DEFAULT.with_privileged(true);

fn peek_as(s: &Syscfg, offset: u64, attrs: MemAttrs) -> u32 {
    let mut word = [0u8; 4];
    s.regs
        .read(offset, &mut word, attrs)
        .expect("a word read is legal");
    u32::from_le_bytes(word)
}

fn poke_as(s: &Syscfg, offset: u64, value: u32, attrs: MemAttrs) {
    s.regs
        .write(offset, &value.to_le_bytes(), attrs)
        .expect("a refused U5 access is RAZ/WI, never a bus error");
}

#[test]
fn a_u5_has_the_rm0456_reset_values() {
    // RM0456 Table 133, the U535/545/575/585 column.
    let s = Syscfg::build_tz(Variant::U5, true);
    for (offset, value) in [
        (0x00, 0),
        (0x04, 0),
        (0x08, 0x1f),
        (0x0c, 0),
        (0x10, 0),
        (0x14, 0),
        // MCLR: the power-on erase is done.
        (0x18, 1),
        (0x1c, 0x0a),
        (0x20, 0),
        (0x24, 0x7878),
        (0x2c, 0),
        (0x74, 0),
        (0x7c, 0),
    ] {
        assert_eq!(peek_as(&s, offset, S_PRIV), value, "{offset:#x}");
    }
    // The U5Fx/5Gx column.
    let g9 = Syscfg::build_tz(Variant::U5g9, true);
    assert_eq!(peek_as(&g9, 0x04, S_PRIV), 0x1000_0000, "SRAMCACHED");
    assert_eq!(peek_as(&g9, 0x1c, S_PRIV), 0x2a);
    assert_eq!(peek_as(&g9, 0x24, S_PRIV), 0x0078_7878);
    assert_eq!(peek_as(&g9, 0x7c, S_PRIV), 0x81cd_06b2);
}

#[test]
fn u5_writable_masks_and_set_only_locks() {
    let s = Syscfg::build_tz(Variant::U5g9, true);
    poke_as(&s, 0x00, 0xffff_ffff, S_PRIV);
    assert_eq!(peek_as(&s, 0x00, S_PRIV), 0b1011, "SECCFGR");
    poke_as(&s, 0x04, 0xffff_ffff, S_PRIV);
    assert_eq!(peek_as(&s, 0x04, S_PRIV), 0x130f_0300, "CFGR1");
    poke_as(&s, 0x08, 0xffff_ffff, S_PRIV);
    assert_eq!(peek_as(&s, 0x08, S_PRIV), 0x3f, "FPUIMR");
    // The lock registers are set-only.
    for (offset, mask) in [(0x0c, 0x3), (0x10, 0x7), (0x14, 0xf)] {
        poke_as(&s, offset, 1, S_PRIV);
        poke_as(&s, offset, 0, S_PRIV);
        assert_eq!(peek_as(&s, offset, S_PRIV), 1, "{offset:#x} stays set");
        poke_as(&s, offset, 0xffff_ffff, S_PRIV);
        assert_eq!(peek_as(&s, offset, S_PRIV), mask, "{offset:#x}");
    }
    // MESR is write-one-to-clear.
    poke_as(&s, 0x18, 0, S_PRIV);
    assert_eq!(peek_as(&s, 0x18, S_PRIV), 1);
    poke_as(&s, 0x18, 1, S_PRIV);
    assert_eq!(peek_as(&s, 0x18, S_PRIV), 0);
    // CCVR is read-only; CCCR keeps its three cells' codes.
    poke_as(&s, 0x20, 0xffff_ffff, S_PRIV);
    assert_eq!(peek_as(&s, 0x20, S_PRIV), 0);
    poke_as(&s, 0x24, 0xffff_ffff, S_PRIV);
    assert_eq!(peek_as(&s, 0x24, S_PRIV), 0x00ff_ffff);
    poke_as(&s, 0x2c, 0xffff_ffff, S_PRIV);
    assert_eq!(peek_as(&s, 0x2c, S_PRIV), 0xffff);
    poke_as(&s, 0x74, 0xffff_ffff, S_PRIV);
    assert_eq!(peek_as(&s, 0x74, S_PRIV), 0x3f);
    // TUNER2's reserved bits keep their reset value.
    poke_as(&s, 0x7c, 0, S_PRIV);
    assert_eq!(peek_as(&s, 0x7c, S_PRIV), 0x81cd_0680);
    // A U575 has neither the HSPI cell nor the OTG_HS PHY.
    let u5 = Syscfg::build_tz(Variant::U5, true);
    poke_as(&u5, 0x04, 0xffff_ffff, S_PRIV);
    assert_eq!(peek_as(&u5, 0x04, S_PRIV), 0x000f_0300);
    poke_as(&u5, 0x1c, 0xff, S_PRIV);
    assert_eq!(peek_as(&u5, 0x1c, S_PRIV), 0x30f);
    poke_as(&u5, 0x74, 1, S_PRIV);
    assert_eq!(peek_as(&u5, 0x74, S_PRIV), 0);
}

#[test]
fn u5_compensation_cells_are_ready_once_enabled() {
    let s = Syscfg::build_tz(Variant::U5g9, true);
    assert_eq!(
        peek_as(&s, 0x1c, S_PRIV) & 0x700,
        0,
        "not ready out of reset"
    );
    // EN1 alone: RDY1.
    poke_as(&s, 0x1c, 0x2a | 1, S_PRIV);
    assert_eq!(peek_as(&s, 0x1c, S_PRIV), 0x12b);
    // EN1, EN2, EN3: all three.
    poke_as(&s, 0x1c, 0x15, S_PRIV);
    assert_eq!(peek_as(&s, 0x1c, S_PRIV), 0x715);
    // Disabled again: not ready.
    poke_as(&s, 0x1c, 0x2a, S_PRIV);
    assert_eq!(peek_as(&s, 0x1c, S_PRIV), 0x2a);
}

#[test]
fn u5_seccfgr_and_privilege_follow_table_131() {
    let s = Syscfg::build_tz(Variant::U5, true);
    let ns_unpriv = MemAttrs::DEFAULT;
    let s_unpriv = MemAttrs::DEFAULT.with_secure(true);
    // A Non-secure SECCFGR write is ignored; reads are free.
    poke_as(&s, 0x00, 0b1011, NS_PRIV);
    assert_eq!(peek_as(&s, 0x00, NS_PRIV), 0);
    // FPUSEC needs privilege; the others do not.
    poke_as(&s, 0x00, 0b1011, s_unpriv);
    assert_eq!(peek_as(&s, 0x00, NS_PRIV), 0b0011);
    poke_as(&s, 0x00, 0b1011, S_PRIV);
    assert_eq!(peek_as(&s, 0x00, ns_unpriv), 0b1011);
    // Now FPUIMR, CFGR2 and the compensation cell are Secure-only: a
    // Non-secure access reads zero and writes nothing.
    for offset in [0x08, 0x14, 0x18, 0x1c, 0x24] {
        let before = peek_as(&s, offset, S_PRIV);
        assert_eq!(peek_as(&s, offset, NS_PRIV), 0, "{offset:#x}");
        poke_as(&s, offset, 0x5, NS_PRIV);
        assert_eq!(peek_as(&s, offset, S_PRIV), before, "{offset:#x}");
    }
    // CSLCKR and RSSCMDR are Secure-only whatever SECCFGR says.
    poke_as(&s, 0x10, 1, NS_PRIV);
    poke_as(&s, 0x2c, 1, NS_PRIV);
    assert_eq!(peek_as(&s, 0x10, S_PRIV), 0);
    assert_eq!(peek_as(&s, 0x2c, S_PRIV), 0);
    // FPUIMR, CNSLCKR and CSLCKR are privileged-only.
    poke_as(&s, 0x0c, 1, s_unpriv);
    assert_eq!(peek_as(&s, 0x0c, S_PRIV), 0);
    poke_as(&s, 0x0c, 1, NS_PRIV);
    assert_eq!(peek_as(&s, 0x0c, s_unpriv), 0, "RAZ unprivileged");
    assert_eq!(peek_as(&s, 0x0c, S_PRIV), 1);
    assert_eq!(peek_as(&s, 0x08, s_unpriv), 0);
    // A debugger sees everything and changes nothing on a read.
    assert_eq!(peek_as(&s, 0x08, MemAttrs::DEBUG), 0x1f);
    assert_eq!(peek_as(&s, 0x18, MemAttrs::DEBUG), 1);
    assert_eq!(peek_as(&s, 0x18, MemAttrs::DEBUG), 1);
    assert!(
        s.regs
            .write(0x18, &1u32.to_le_bytes(), MemAttrs::DEBUG)
            .is_err(),
        "a debug write is refused"
    );
    assert_eq!(peek_as(&s, 0x18, S_PRIV), 1);

    // TZEN = 0: SECCFGR, CSLCKR and RSSCMDR are RAZ/WI; the rest has no
    // security, and privilege still counts.
    let open = Syscfg::build_tz(Variant::U5, false);
    for offset in [0x00, 0x10, 0x2c] {
        poke_as(&open, offset, 1, S_PRIV);
        assert_eq!(peek_as(&open, offset, MemAttrs::DEBUG), 0, "{offset:#x}");
    }
    poke_as(&open, 0x1c, 1, ns_unpriv);
    assert_eq!(peek_as(&open, 0x1c, ns_unpriv), 0x101);
    assert_eq!(peek_as(&open, 0x08, ns_unpriv), 0);
    // `tzen` is the U5's alone.
    let tz = |variant: &str| {
        Props::new()
            .with("variant", Value::from(variant))
            .with("tzen", Value::from(true))
    };
    assert!(Syscfg::new(&tz("u5g9")).is_ok());
    assert!(Syscfg::new(&tz("h7")).is_err());
}

#[test]
fn u5_mclr_and_rsscmdr_survive_all_but_a_power_on_reset() {
    let s = Syscfg::build_tz(Variant::U5, true);
    poke_as(&s, 0x18, 1, S_PRIV); // clear MCLR
    poke_as(&s, 0x2c, 0x1234, S_PRIV);
    poke_as(&s, 0x14, 1, S_PRIV);
    poke_as(&s, 0x24, 0x1111, S_PRIV);
    Device::reset(&s, ResetKind::Warm);
    assert_eq!(peek_as(&s, 0x18, S_PRIV), 0, "MCLR kept");
    assert_eq!(peek_as(&s, 0x2c, S_PRIV), 0x1234, "RSSCMDR kept");
    assert_eq!(peek_as(&s, 0x14, S_PRIV), 0, "CFGR2's locks cleared");
    assert_eq!(peek_as(&s, 0x24, S_PRIV), 0x7878);
    Device::reset(&s, ResetKind::Cold);
    assert_eq!(peek_as(&s, 0x18, S_PRIV), 1, "the power-on erase is done");
    assert_eq!(peek_as(&s, 0x2c, S_PRIV), 0);
}

#[test]
fn a_u5_snapshot_round_trips_to_identical_state() {
    let saved = Syscfg::build_tz(Variant::U5g9, true);
    for (offset, value) in [
        (0x00, 0b1011),
        (0x04, 0x0102_0100),
        (0x08, 0x21),
        (0x0c, 2),
        (0x10, 5),
        (0x14, 0xa),
        (0x18, 1),
        (0x1c, 0x15),
        (0x24, 0x0012_3456),
        (0x2c, 0xbeef),
        (0x74, 0x0d),
        (0x7c, 0x2032),
    ] {
        poke_as(&saved, offset, value, S_PRIV);
    }
    let save = |s: &Syscfg| {
        let mut shape = MachineShape::new();
        shape.add_device("syscfg", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("syscfg", CLASS_NAME, STATE_VERSION).unwrap();
            Device::save(s, &mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    };
    let bytes = save(&saved);
    let restored = Syscfg::build_tz(Variant::U5g9, true);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("syscfg", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    assert_eq!(save(&restored), bytes, "identical state");
    for offset in (0..0x80).step_by(4) {
        assert_eq!(
            peek_as(&saved, offset, MemAttrs::DEBUG),
            peek_as(&restored, offset, MemAttrs::DEBUG),
            "{offset:#x}"
        );
    }
    // A U575's chunk is not a U5G9's.
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("syscfg", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    assert!(Device::load(&Syscfg::build_tz(Variant::U5, true), &mut chunk.reader()).is_err());
}
