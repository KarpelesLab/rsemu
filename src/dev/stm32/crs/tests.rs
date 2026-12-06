use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicBool, Ordering};
use crate::core::wire::{Wire, WireIdAllocator, WireSink};
use alloc::vec::Vec;

const CR: u64 = 0x00;
const CFGR: u64 = 0x04;
const ISR: u64 = 0x08;
const ICR: u64 = 0x0c;

const SYNCOKIE: u32 = 1 << 0;
const ESYNCIE: u32 = 1 << 3;

fn read(d: &Crs, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    d.regs
        .read(offset, &mut buf, MemAttrs::DEFAULT)
        .expect("a word read is legal");
    u32::from_le_bytes(buf)
}

fn write(d: &Crs, offset: u64, value: u32) {
    d.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write is legal");
}

fn peek(d: &Crs, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    d.regs
        .read(offset, &mut buf, MemAttrs::DEBUG)
        .expect("a debug word read is legal");
    u32::from_le_bytes(buf)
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

impl Probe {
    fn high(&self) -> bool {
        self.high.load(Ordering::Relaxed)
    }
}

fn watch(d: &Crs) -> Arc<Probe> {
    let id = WireIdAllocator::new().alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(d, IRQ_PIN, WireSource::new(wire, id)).expect("the CRS output");
    probe
}

// -----------------------------------------------------------------------
// The register face
// -----------------------------------------------------------------------

#[test]
fn reset_values_are_the_reference_manuals() {
    let d = Crs::build();
    assert_eq!(read(&d, CR), 0x0000_2000);
    assert_eq!(read(&d, CFGR), 0x2022_bb7f);
    assert_eq!(read(&d, ISR), 0);
    assert_eq!(read(&d, ICR), 0);
    assert_eq!(d.trim(), 32);
    assert!(!d.enabled());
    let mut buf = [0u8; 4];
    assert!(d.regs.read(0x10, &mut buf, MemAttrs::DEFAULT).is_err());
    assert!(d.regs.write(0x10, &buf, MemAttrs::DEFAULT).is_err());
}

#[test]
fn cr_stores_its_fields_and_nothing_reserved() {
    let d = Crs::build();
    write(&d, CR, !CR_SWSYNC);
    assert_eq!(read(&d, CR), 0x0000_3f6f);
    assert_eq!(d.trim(), 0x3f);
    assert!(d.enabled());
    write(&d, CR, 0x0000_2a00);
    assert_eq!(read(&d, CR), 0x0000_2a00);
    assert_eq!(d.trim(), 0x2a);
}

#[test]
fn cfgr_takes_writes_only_while_the_counter_is_disabled() {
    let d = Crs::build();
    write(&d, CFGR, 0x2022_bb7e);
    assert_eq!(read(&d, CFGR), 0x2022_bb7e);
    // Reserved bits 27 and 30 are not stored.
    write(&d, CFGR, u32::MAX);
    assert_eq!(read(&d, CFGR), 0xb7ff_ffff);
    write(&d, CFGR, 0x2022_bb7e);
    // Once the counter is enabled the register is locked...
    write(&d, CR, CR_CEN | 0x2a00);
    write(&d, CFGR, 0);
    assert_eq!(read(&d, CFGR), 0x2022_bb7e);
    assert_eq!(read(&d, CR), CR_CEN | 0x2a00);
    // ...until it is disabled again.
    write(&d, CR, 0x2a00);
    write(&d, CFGR, 0x0001_0000);
    assert_eq!(read(&d, CFGR), 0x0001_0000);
}

#[test]
fn a_software_sync_is_in_step_with_no_frequency_error() {
    let d = Crs::build();
    write(&d, CR, CR_CEN | CR_SWSYNC | 0x2000);
    assert_eq!(read(&d, CR), CR_CEN | 0x2000, "SWSYNC reads as zero");
    let isr = read(&d, ISR);
    assert_eq!(isr, ISR_ESYNCF | ISR_SYNCOKF);
    assert_eq!(isr >> 16, 0, "FECAP: no error captured");
    assert_eq!(isr & (1 << 15), 0, "FEDIR");
    assert_eq!(d.trim(), 32, "and nothing retrims");
    // Without CEN it is answered the same way.
    let d = Crs::build();
    write(&d, CR, CR_SWSYNC | 0x2000);
    assert_eq!(read(&d, ISR), ISR_ESYNCF | ISR_SYNCOKF);
}

#[test]
fn icr_clears_the_flags_written_and_isr_is_read_only() {
    let d = Crs::build();
    write(&d, ISR, u32::MAX);
    assert_eq!(read(&d, ISR), 0, "a write to ISR sets nothing");
    write(&d, CR, CR_SWSYNC | 0x2000);
    write(&d, ISR, 0);
    assert_eq!(
        read(&d, ISR),
        ISR_ESYNCF | ISR_SYNCOKF,
        "and clears nothing"
    );
    write(&d, ICR, ISR_SYNCOKF);
    assert_eq!(read(&d, ISR), ISR_ESYNCF, "only the bit written");
    assert_eq!(read(&d, ICR), 0);
    write(&d, ICR, u32::MAX);
    assert_eq!(read(&d, ISR), 0);
}

#[test]
fn bytes_and_halfwords_reach_only_their_lanes() {
    let d = Crs::build();
    // TRIM alone, as a byte at CR + 1: the enables and CEN are untouched.
    write(&d, CR, CR_CEN | SYNCOKIE | 0x2000);
    d.regs.write(CR + 1, &[0x15], MemAttrs::DEFAULT).unwrap();
    assert_eq!(read(&d, CR), CR_CEN | SYNCOKIE | 0x1500);
    let mut byte = [0u8; 1];
    d.regs.read(CR + 1, &mut byte, MemAttrs::DEFAULT).unwrap();
    assert_eq!(byte[0], 0x15);
    // A byte that does not cover SWSYNC raises no sync.
    d.regs.write(CR + 1, &[0xff], MemAttrs::DEFAULT).unwrap();
    assert_eq!(read(&d, ISR), 0);
    // The upper half of CFGR, with the counter off.
    write(&d, CR, 0x2000);
    d.regs
        .write(CFGR + 2, &[0x34, 0x12], MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(read(&d, CFGR), 0x1234_bb7f);
    let mut half = [0u8; 2];
    d.regs.read(CFGR + 2, &mut half, MemAttrs::DEFAULT).unwrap();
    assert_eq!(u16::from_le_bytes(half), 0x1234);
    // An access that runs off the end of its word is refused.
    let mut word = [0u8; 4];
    assert!(d.regs.read(CR + 2, &mut word, MemAttrs::DEFAULT).is_err());
    assert!(d.regs.write(CR + 2, &word, MemAttrs::DEFAULT).is_err());
    let c = d.regs.constraints();
    for width in [Width::U8, Width::U16, Width::U32] {
        assert!(c.check(CR, width, MemAttrs::DEFAULT).is_ok());
    }
}

#[test]
fn a_debug_read_is_the_same_read_and_changes_nothing() {
    let d = Crs::build();
    write(&d, CR, CR_CEN | CR_SWSYNC | 0x2000);
    let before = *d.regs.state.lock();
    for offset in [CR, CFGR, ISR, ICR] {
        assert_eq!(peek(&d, offset), read(&d, offset));
    }
    assert_eq!(*d.regs.state.lock(), before);
}

// -----------------------------------------------------------------------
// The interrupt
// -----------------------------------------------------------------------

#[test]
fn the_interrupt_follows_a_flag_and_its_enable() {
    let d = Crs::build();
    let probe = watch(&d);
    assert!(!probe.high());
    // A sync with nothing enabled sets the flags and not the line.
    write(&d, CR, CR_CEN | CR_SWSYNC | 0x2000);
    assert!(!probe.high());
    assert_eq!(d.irq_level(), Level::Low);
    // Enabling over a standing flag raises it at once.
    write(&d, CR, CR_CEN | SYNCOKIE | 0x2000);
    assert!(probe.high());
    assert_eq!(d.irq_level(), Level::High);
    // Clearing the other flag changes nothing; clearing this one lowers it.
    write(&d, ICR, ISR_ESYNCF);
    assert!(probe.high());
    write(&d, ICR, ISR_SYNCOKF);
    assert!(!probe.high());
    // A sync with the enable already set raises it, and dropping the
    // enable masks the flag without clearing it.
    write(&d, CR, CR_CEN | ESYNCIE | CR_SWSYNC | 0x2000);
    assert!(probe.high());
    write(&d, CR, CR_CEN | 0x2000);
    assert!(!probe.high());
    assert_eq!(read(&d, ISR), ISR_ESYNCF | ISR_SYNCOKF);
}

#[test]
fn the_output_is_one_and_the_gate_adds_two_inputs() {
    let d = Crs::build();
    let id = WireId::new(9);
    let dummy = || WireSource::new(Wire::builder().source(id).build_shared(), id);
    assert!(Device::connect(&d, "sync", dummy()).is_err());
    assert_eq!(
        schema().port_named(IRQ_PIN).map(|p| p.dir),
        Some(PortDir::Out)
    );
    assert!(Device::sink(&d, IRQ_PIN, &[id]).is_none(), "an output");
    for pin in [gate::ENABLE_PIN, gate::RESET_PIN] {
        assert!(schema().port_named(pin).is_some());
        assert!(Device::sink(&d, pin, &[id]).is_some());
    }
    assert!(Device::region(&d, "").is_some());
    assert!(Device::region(&d, "regs").is_some());
    assert!(Device::region(&d, "pma").is_none());
}

// -----------------------------------------------------------------------
// The clock gate and reset
// -----------------------------------------------------------------------

#[test]
fn a_gated_block_reads_zero_and_drops_writes() {
    let d = Crs::build();
    write(&d, CFGR, 0x2022_bb7e);
    let id = WireId::new(1);
    let pin = Device::sink(&d, gate::ENABLE_PIN, &[id]).expect("`enable`");
    assert_eq!(read(&d, CR), 0);
    assert_eq!(read(&d, CFGR), 0);
    write(&d, CFGR, 0);
    write(&d, CR, CR_SWSYNC);
    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(read(&d, CFGR), 0x2022_bb7e, "kept");
    assert_eq!(read(&d, CR), CR_RESET);
    assert_eq!(read(&d, ISR), 0, "the gated SWSYNC raised nothing");
}

#[test]
fn the_reset_pin_and_device_reset_restore_the_reset_values() {
    // What firmware does first: pulse the peripheral reset, then
    // configure.
    let d = Crs::build();
    let probe = watch(&d);
    write(&d, CFGR, 0x0001_0000);
    write(&d, CR, CR_CEN | SYNCOKIE | CR_SWSYNC | 0x1500);
    assert!(probe.high());
    let id = WireId::new(2);
    let pin = Device::sink(&d, gate::RESET_PIN, &[id]).expect("`reset`");
    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(read(&d, CR), 0, "deaf while held in reset");
    pin.sink.set_level(id, 0, Level::Low);
    assert_eq!(*d.regs.state.lock(), State::reset(Variant::L4));
    assert!(!probe.high());
    // And CFGR is writable again: the reset cleared CEN.
    write(&d, CFGR, 0x2022_bb7e);
    assert_eq!(read(&d, CFGR), 0x2022_bb7e);

    write(&d, CR, CR_CEN | SYNCOKIE | CR_SWSYNC | 0x1500);
    Device::reset(&d, ResetKind::Cold);
    assert_eq!(*d.regs.state.lock(), State::reset(Variant::L4));
    assert!(!probe.high());
}

// -----------------------------------------------------------------------
// Snapshots and properties
// -----------------------------------------------------------------------

fn chunk_of(words: [u32; 3]) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("crs", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("crs", CLASS_NAME, STATE_VERSION).unwrap();
        for word in words {
            chunk.write_u32(word).unwrap();
        }
    }
    w.to_vec().unwrap()
}

fn snapshot(d: &Crs) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("crs", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("crs", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(d, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(d: &Crs, bytes: &[u8]) -> Result<()> {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("crs", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(d, &mut chunk.reader())
}

#[test]
fn a_snapshot_round_trips_to_an_identical_state() {
    let saved = Crs::build();
    write(&saved, CFGR, 0x2022_bb7e);
    write(
        &saved,
        CR,
        CR_CEN | CR_AUTOTRIMEN | SYNCOKIE | CR_SWSYNC | 0x1500,
    );
    write(&saved, ICR, ISR_ESYNCF);
    let bytes = snapshot(&saved);

    let restored = Crs::build();
    let probe = watch(&restored);
    restore(&restored, &bytes).unwrap();
    let before = *saved.regs.state.lock();
    let after = *restored.regs.state.lock();
    assert_eq!(after, before);
    assert!(probe.high(), "the pending flag survives and is driven");
    assert_eq!(restored.irq_level(), saved.irq_level());
    assert_eq!(snapshot(&restored), bytes, "the state hash");
    // CEN came back with it, so CFGR is still locked.
    write(&restored, CFGR, 0);
    assert_eq!(read(&restored, CFGR), 0x2022_bb7e);
}

#[test]
fn a_snapshot_no_register_could_hold_is_refused() {
    let d = Crs::build();
    // SWSYNC stored in CR, a reserved CFGR bit, an error flag in ISR.
    for words in [
        [CR_RESET | CR_SWSYNC, CFGR_RESET, 0],
        [CR_RESET, CFGR_RESET | (1 << 27), 0],
        [CR_RESET, CFGR_RESET, 1 << 2],
    ] {
        assert!(restore(&d, &chunk_of(words)).is_err());
        assert_eq!(
            *d.regs.state.lock(),
            State::reset(Variant::L4),
            "and nothing moved"
        );
    }
    assert!(restore(&d, &chunk_of([CR_RESET, CFGR_RESET, ISR_SYNCOKF])).is_ok());
}

#[test]
fn the_class_takes_a_clock_and_a_variant() {
    assert!(Crs::new(&Props::new()).is_ok());
    assert!(Crs::new(&Props::new().with("clock", 48_000_000u64)).is_ok());
    assert!(Crs::new(&Props::new().with("trim", 32u64)).is_err());
    assert!(Crs::new(&Props::new().with("variant", "h7")).is_err());
    assert_eq!(
        Crs::new(&Props::new().with("variant", "u5"))
            .expect("u5")
            .variant(),
        Variant::U5
    );
    assert_eq!(CLASS.name, "st.crs");
    assert_eq!(CLASS.properties.len(), 1);
}

#[test]
fn the_u5_variant_has_a_seven_bit_trim_resetting_to_64() {
    // RM0456 `CRS_CR`: TRIM is bits 14:8, reset 64 (`CRS_CR_TRIM_Msk`,
    // 0x7F << 8, in stm32u585xx.h).
    let d = Crs::build_variant(Variant::U5);
    assert_eq!(read(&d, CR), 0x0000_4000);
    assert_eq!(d.trim(), 64);
    write(&d, CR, !CR_SWSYNC);
    assert_eq!(read(&d, CR), 0x0000_7f6f);
    assert_eq!(d.trim(), 0x7f);
    Device::reset(&d, ResetKind::Cold);
    assert_eq!(read(&d, CR), CR_RESET_U5);
    // A snapshot with bit 14 set is one the u5 block can hold.
    write(&d, CR, 0x0000_4a00);
    let bytes = snapshot(&d);
    let restored = Crs::build_variant(Variant::U5);
    restore(&restored, &bytes).expect("a u5 CR round-trips");
    assert_eq!(read(&restored, CR), 0x0000_4a00);
    // The 6-bit block refuses it.
    assert!(restore(&Crs::build(), &bytes).is_err());
}
