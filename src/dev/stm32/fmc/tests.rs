use super::*;
use crate::core::props::Value;
use crate::core::registry::Registry;
use crate::core::space::RamStore;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicBool, Ordering};
use crate::core::wire::{Wire, WireIdAllocator, WireSink};
use alloc::vec::Vec;

const BCR1: u64 = 0x00;
const BTR1: u64 = 0x04;
const BCR2: u64 = 0x08;
const PCR: u64 = 0x80;
const SR: u64 = 0x84;
const BWTR1: u64 = 0x104;

/// `BCRx` for an SRAM (`MTYP` = `00`) of the given `MWID`, enabled and
/// writable — what an LCD's init programs.
const fn sram(mwid: u32) -> u32 {
    BCR_MBKEN | BCR_WREN | (mwid << BCR_MWID_SHIFT)
}

/// One cycle on the external bus, as the far end saw it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Cycle {
    Read { at: u64, len: usize, debug: bool },
    Write { at: u64, value: u64, len: usize },
}

/// A far end that records every cycle and answers reads with the low
/// bytes of the address, so each cycle's data says where it came from.
#[derive(Debug)]
struct Probe {
    seen: Mutex<Vec<Cycle>>,
}

impl Probe {
    fn take(&self) -> Vec<Cycle> {
        core::mem::take(&mut *self.seen.lock())
    }
}

impl MemOps for Probe {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        self.seen.lock().push(Cycle::Read {
            at: offset,
            len: dst.len(),
            debug: attrs.debug,
        });
        for (i, slot) in dst.iter_mut().enumerate() {
            *slot = (offset as u8).wrapping_add(i as u8).wrapping_add(0xa0);
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], _attrs: MemAttrs) -> MemResult {
        let mut bytes = [0u8; 8];
        bytes[..src.len()].copy_from_slice(src);
        self.seen.lock().push(Cycle::Write {
            at: offset,
            value: u64::from_le_bytes(bytes),
            len: src.len(),
        });
        Ok(())
    }
}

/// A controller with a probe on NE1 and 64 KiB of RAM on NE2.
fn rig() -> (Fmc, Arc<Probe>) {
    let d = Fmc::build();
    let probe = Arc::new(Probe {
        seen: Mutex::with_rank(LockRank::LEAF, Vec::new()),
    });
    let bus = Arc::new(AddressSpace::new("fmcbus", 28));
    {
        let mut topo = bus.topology();
        topo.map(
            Region::io("probe", 0x10_0000, Arc::clone(&probe) as Arc<dyn MemOps>),
            0,
        )
        .expect("NE1 maps");
        topo.map(
            Region::ram("xram", Arc::new(RamStore::new(0x1_0000))),
            SUBBANK_BYTES,
        )
        .expect("NE2 maps");
    }
    d.attach_bus(bus);
    (d, probe)
}

fn peek(d: &Fmc, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    d.regs
        .read(offset, &mut buf, MemAttrs::DEFAULT)
        .expect("a word read is legal");
    u32::from_le_bytes(buf)
}

fn poke(d: &Fmc, offset: u64, value: u32) {
    d.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write is legal");
}

/// The bank-1 window in a space of its own, at zero — an access goes
/// through the region's constraints, as the guest's does.
fn window(d: &Fmc) -> AddressSpace {
    let mem = AddressSpace::new("mem", 32);
    mem.topology()
        .map(Arc::clone(&d.bank1), 0)
        .expect("the window maps");
    mem
}

fn width(len: usize) -> Width {
    Width::from_bytes(len as u64).expect("1, 2 or 4")
}

/// A load from the bank-1 window.
fn load_as(
    d: &Fmc,
    offset: u64,
    len: usize,
    attrs: MemAttrs,
) -> core::result::Result<u32, BusError> {
    window(d)
        .read(offset, width(len), attrs)
        .map(|value| value as u32)
}

fn load(d: &Fmc, offset: u64, len: usize) -> core::result::Result<u32, BusError> {
    load_as(d, offset, len, MemAttrs::DEFAULT)
}

/// A store to the bank-1 window.
fn store(d: &Fmc, offset: u64, value: u32, len: usize) -> MemResult {
    window(d).write(offset, width(len), u64::from(value), MemAttrs::DEFAULT)
}

#[test]
fn the_registers_reset_to_the_manual_s_values() {
    // RM0351 §16.6.6: "Reset value: 0x0000 30DB, 0x0000 30D2, 0x0000
    // 30D2, 0x0000 30D2"; BTRx and BWTRx "0x0FFF FFFF". §16.7.7: PCR
    // "0x0000 0018", SR "0x0000 0040", PMEM and PATT "0xFCFC FCFC", ECCR
    // "0x0000 0000".
    let d = Fmc::build();
    assert_eq!(peek(&d, 0x00), 0x0000_30db);
    for x in 1..4 {
        assert_eq!(peek(&d, 0x08 * x), 0x0000_30d2, "BCR{}", x + 1);
    }
    for x in 0..4 {
        assert_eq!(peek(&d, 0x04 + 0x08 * x), 0x0fff_ffff, "BTR{}", x + 1);
        assert_eq!(peek(&d, 0x104 + 0x08 * x), 0x0fff_ffff, "BWTR{}", x + 1);
    }
    assert_eq!(peek(&d, PCR), 0x0000_0018);
    assert_eq!(peek(&d, SR), 0x0000_0040);
    assert_eq!(peek(&d, 0x88), 0xfcfc_fcfc);
    assert_eq!(peek(&d, 0x8c), 0xfcfc_fcfc);
    assert_eq!(peek(&d, 0x94), 0);
}

#[test]
fn reserved_bits_keep_their_reset_value_whatever_is_written() {
    let d = Fmc::build();
    // BCR1: 31:21, 10 and 7 are reserved, and 7 resets to one. WFDIS
    // (21) is reserved on an L47x; CCLKEN (20) is BCR1's alone.
    poke(&d, BCR1, 0xffff_ffff);
    assert_eq!(peek(&d, BCR1), 0x001f_fbff);
    poke(&d, BCR1, 0);
    assert_eq!(peek(&d, BCR1), 0x0000_0080);
    poke(&d, BCR2, 0xffff_ffff);
    assert_eq!(peek(&d, BCR2), 0x000f_fbff, "no CCLKEN in BCR2");
    // BTRx: "Bits 31:30 Reserved".
    poke(&d, BTR1, 0xffff_ffff);
    assert_eq!(peek(&d, BTR1), 0x3fff_ffff);
    poke(&d, BTR1, 0);
    assert_eq!(peek(&d, BTR1), 0);
    // BWTRx: "Bits 27:20 Reserved", at the ones the stated reset value
    // gives them.
    poke(&d, BWTR1, 0);
    assert_eq!(peek(&d, BWTR1), 0x0ff0_0000);
    poke(&d, BWTR1, 0xffff_ffff);
    assert_eq!(peek(&d, BWTR1), 0x3fff_ffff);
    // PCR: 31:20, 8:7 and 0.
    poke(&d, PCR, 0xffff_ffff);
    assert_eq!(peek(&d, PCR), 0x000f_fe7e);
    // SR: FEMPT is read-only and stays set.
    poke(&d, SR, 0);
    assert_eq!(peek(&d, SR), 0x40);
    // ECCR is read-only.
    poke(&d, 0x94, 0xffff_ffff);
    assert_eq!(peek(&d, 0x94), 0);
}

#[test]
fn a_hole_and_a_narrow_access_are_faults() {
    let d = Fmc::build();
    let mut word = [0u8; 4];
    for hole in [0x20, 0x7c, 0x90, 0x98, 0x100, 0x108] {
        assert_eq!(
            d.regs.read(hole, &mut word, MemAttrs::DEFAULT),
            Err(BusError::BadAccess),
            "{hole:#x}"
        );
        assert_eq!(
            d.regs.write(hole, &word, MemAttrs::DEFAULT),
            Err(BusError::BadAccess)
        );
    }
    let c = d.regs.constraints();
    assert!(c.check(BCR1, Width::U32, MemAttrs::DEFAULT).is_ok());
    assert!(c.check(BCR1, Width::U8, MemAttrs::DEFAULT).is_err());
    assert!(c.check(BCR1, Width::U16, MemAttrs::DEFAULT).is_err());
}

#[test]
fn sub_bank_1_answers_out_of_reset_and_the_other_three_fault() {
    // "After reset Bank1 is enabled, all others are disabled. Accessing a
    // disabled bank causes an ERROR on AHB bus."
    let (d, probe) = rig();
    assert!(load(&d, 0, 2).is_ok());
    assert_eq!(
        probe.take(),
        [Cycle::Read {
            at: 0,
            len: 2,
            debug: false
        }]
    );
    for n in 1..4 {
        let at = SUBBANK_BYTES * n;
        assert_eq!(load(&d, at, 2), Err(BusError::Unassigned), "NE{}", n + 1);
        assert_eq!(store(&d, at, 0, 2), Err(BusError::Unassigned));
    }
    assert!(probe.take().is_empty());
}

#[test]
fn mbken_is_what_lets_an_access_out() {
    let (d, probe) = rig();
    poke(&d, BCR1, sram(1) & !BCR_MBKEN);
    assert_eq!(store(&d, 0, 0x2c, 2), Err(BusError::Unassigned));
    assert_eq!(load(&d, 0, 2), Err(BusError::Unassigned));
    assert!(probe.take().is_empty(), "nothing reached the bus");
    poke(&d, BCR1, sram(1));
    store(&d, 0, 0x2c, 2).expect("enabled");
    assert_eq!(
        probe.take(),
        [Cycle::Write {
            at: 0,
            value: 0x2c,
            len: 2
        }]
    );
    // NE2 has RAM behind it.
    poke(&d, BCR2, sram(1));
    store(&d, SUBBANK_BYTES + 0x10, 0xbeef, 2).expect("NE2 enabled");
    assert_eq!(load(&d, SUBBANK_BYTES + 0x10, 2), Ok(0xbeef));
}

#[test]
fn a_write_with_wren_clear_is_an_error_and_a_read_is_not() {
    // "0: Write operations are disabled in the bank by the FMC, an AHB
    // error is reported."
    let (d, probe) = rig();
    poke(&d, BCR1, sram(1) & !BCR_WREN);
    assert_eq!(store(&d, 0, 1, 2), Err(BusError::Protected));
    assert!(probe.take().is_empty());
    assert!(load(&d, 0, 2).is_ok());
    assert_eq!(probe.take().len(), 1);
}

#[test]
fn a_nor_bank_without_faccen_is_an_error() {
    // "When reading or writing to the NOR flash bank while the FACCEN bit
    // is reset in the FMC_BCRx register."
    let (d, probe) = rig();
    let nor = sram(1) | (MTYP_NOR << BCR_MTYP_SHIFT);
    poke(&d, BCR1, nor);
    assert_eq!(load(&d, 0, 2), Err(BusError::Unassigned));
    assert_eq!(store(&d, 0, 0, 2), Err(BusError::Unassigned));
    assert!(probe.take().is_empty());
    poke(&d, BCR1, nor | BCR_FACCEN);
    assert!(load(&d, 0, 2).is_ok());
    // FACCEN means nothing to an SRAM bank.
    poke(&d, BCR1, sram(1));
    assert!(load(&d, 0, 2).is_ok());
}

#[test]
fn a_wide_access_is_split_to_the_memory_s_width() {
    // "the FMC splits the AHB transaction into smaller consecutive memory
    // accesses to meet the external data width."
    let (d, probe) = rig();
    poke(&d, BCR1, sram(1));
    store(&d, 0x100, 0x1122_3344, 4).unwrap();
    assert_eq!(
        probe.take(),
        [
            Cycle::Write {
                at: 0x100,
                value: 0x3344,
                len: 2
            },
            Cycle::Write {
                at: 0x102,
                value: 0x1122,
                len: 2
            },
        ]
    );
    assert_eq!(load(&d, 0x100, 4), Ok(0xa3a2_a1a0));
    assert_eq!(
        probe.take(),
        [
            Cycle::Read {
                at: 0x100,
                len: 2,
                debug: false
            },
            Cycle::Read {
                at: 0x102,
                len: 2,
                debug: false
            },
        ]
    );

    // An eight-bit device: four cycles for a word, two for a half-word.
    poke(&d, BCR1, sram(0));
    store(&d, 0x200, 0xaabb_ccdd, 4).unwrap();
    let cycles = probe.take();
    assert_eq!(cycles.len(), 4);
    assert_eq!(
        cycles[0],
        Cycle::Write {
            at: 0x200,
            value: 0xdd,
            len: 1
        }
    );
    assert_eq!(
        cycles[3],
        Cycle::Write {
            at: 0x203,
            value: 0xaa,
            len: 1
        }
    );
    store(&d, 0x200, 0x1234, 2).unwrap();
    assert_eq!(probe.take().len(), 2);
    assert_eq!(load(&d, 0x201, 1), Ok(0xa1));
    assert_eq!(probe.take().len(), 1);
}

#[test]
fn a_byte_access_to_a_sixteen_bit_device_uses_the_byte_lanes() {
    // "Bytes to be written are addressed by NBL[1:0]. All memory bytes
    // are read … and the useless ones are discarded."
    let (d, probe) = rig();
    poke(&d, BCR1, sram(1));
    store(&d, 0x41, 0x7e, 1).unwrap();
    assert_eq!(
        probe.take(),
        [Cycle::Write {
            at: 0x41,
            value: 0x7e,
            len: 1
        }]
    );
    // The read is of the whole word at 0x40; the upper byte is kept.
    assert_eq!(load(&d, 0x41, 1), Ok(0xe1));
    assert_eq!(
        probe.take(),
        [Cycle::Read {
            at: 0x40,
            len: 2,
            debug: false
        }]
    );
    // And against RAM, where it can be checked end to end.
    poke(&d, BCR2, sram(1));
    store(&d, SUBBANK_BYTES, 0xffff, 2).unwrap();
    store(&d, SUBBANK_BYTES + 1, 0x12, 1).unwrap();
    assert_eq!(load(&d, SUBBANK_BYTES, 2), Ok(0x12ff));
    assert_eq!(load(&d, SUBBANK_BYTES + 1, 1), Ok(0x12));
    assert_eq!(load(&d, SUBBANK_BYTES, 1), Ok(0xff));
}

#[test]
fn a_reserved_mwid_is_refused() {
    // "10: reserved", "11: reserved" — and the refusal is this model's
    // choice, since the manual says no more than that.
    let (d, probe) = rig();
    for mwid in [2, 3] {
        poke(&d, BCR1, sram(mwid));
        assert_eq!(load(&d, 0, 2), Err(BusError::BadAccess));
        assert_eq!(store(&d, 0, 0, 2), Err(BusError::BadAccess));
    }
    assert!(probe.take().is_empty());
}

#[test]
fn an_enabled_bank_with_nothing_attached_reads_zero_and_drops_writes() {
    let d = Fmc::build();
    poke(&d, BCR1, sram(1));
    assert_eq!(load(&d, 0, 4), Ok(0));
    store(&d, 0, 0xffff_ffff, 4).expect("dropped");
    // With a bus attached, the space's own policy is what answers.
    let bus = Arc::new(
        AddressSpace::new("fmcbus", 28).with_unassigned(crate::core::space::UnassignedPolicy::ONES),
    );
    d.attach_bus(bus);
    assert_eq!(load(&d, 0, 2), Ok(0xffff));
    let faulting = Arc::new(AddressSpace::new("fmcbus", 28));
    d.attach_bus(faulting);
    assert_eq!(load(&d, 0, 2), Err(BusError::Unassigned));
}

#[test]
fn a_debug_access_moves_nothing_here_and_arrives_marked() {
    let (d, probe) = rig();
    poke(&d, BCR1, sram(1));
    poke(&d, SR, 0x09);
    let before = *d.regs.state.lock();
    let mut word = [0u8; 4];
    d.regs
        .read(SR, &mut word, MemAttrs::DEBUG)
        .expect("a debug read of a register");
    assert_eq!(u32::from_le_bytes(word), 0x49);
    // A debug write to the register file is refused outright.
    assert_eq!(
        d.regs.write(BCR1, &[0; 4], MemAttrs::DEBUG),
        Err(BusError::BadAccess)
    );
    assert_eq!(
        d.regs.write(SR, &[0; 4], MemAttrs::DEBUG),
        Err(BusError::BadAccess)
    );
    // Through the window it is forwarded with the flag set, so the far
    // end can tell a debugger from a read strobe.
    load_as(&d, 0x20, 2, MemAttrs::DEBUG).expect("a debug read through the window");
    assert_eq!(
        probe.take(),
        [Cycle::Read {
            at: 0x20,
            len: 2,
            debug: true
        }]
    );
    // And a disabled bank is as closed to a debugger as to the guest.
    assert_eq!(
        load_as(&d, SUBBANK_BYTES, 2, MemAttrs::DEBUG),
        Err(BusError::Unassigned)
    );
    assert_eq!(*d.regs.state.lock(), before);
    assert_eq!(d.irq_level(), Level::High, "still pending");
}

#[test]
fn a_gated_controller_reads_zero_keeps_its_registers_and_closes_the_window() {
    let (d, probe) = rig();
    poke(&d, BCR1, sram(1));
    let id = WireId::new(1);
    let pin = Device::sink(&d, gate::ENABLE_PIN, &[id]).expect("an FMC has `enable`");
    // Drawing the wire says the clock is RCC's to give, and FMCEN resets
    // low.
    assert_eq!(peek(&d, BCR1), 0, "not readable");
    poke(&d, BCR1, 0xffff_ffff);
    assert_eq!(load(&d, 0, 2), Err(BusError::BadAccess));
    assert_eq!(store(&d, 0, 0, 2), Err(BusError::BadAccess));
    assert!(probe.take().is_empty());
    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(
        peek(&d, BCR1),
        sram(1) | 0x80,
        "the write was not effective"
    );
    assert!(load(&d, 0, 2).is_ok());
}

#[test]
fn the_reset_pin_puts_the_register_file_back() {
    let (d, _probe) = rig();
    poke(&d, BCR1, sram(0) & !BCR_MBKEN);
    poke(&d, BCR2, sram(1));
    poke(&d, BTR1, 0x0000_0f01);
    let id = WireId::new(2);
    let pin = Device::sink(&d, gate::RESET_PIN, &[id]).expect("an FMC has `reset`");
    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(load(&d, 0, 2), Err(BusError::BadAccess), "held in reset");
    pin.sink.set_level(id, 0, Level::Low);
    assert_eq!(peek(&d, BCR1), BCR1_RESET);
    assert_eq!(peek(&d, BCR2), BCR_RESET);
    assert_eq!(peek(&d, BTR1), BTR_RESET);
    assert!(load(&d, 0, 2).is_ok(), "sub-bank 1 is enabled again");
    assert_eq!(load(&d, SUBBANK_BYTES, 2), Err(BusError::Unassigned));
}

#[derive(Debug, Default)]
struct Line {
    high: AtomicBool,
}

impl WireSink for Line {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.high.store(level.is_high(), Ordering::Relaxed);
    }
}

#[test]
fn the_interrupt_is_a_flag_and_its_enable() {
    let d = Fmc::build();
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let line = Arc::new(Line::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&line) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(&d, IRQ_PIN, WireSource::new(wire, id)).expect("the irq pin");
    assert!(
        Device::connect(
            &d,
            "nwait",
            WireSource::new(Wire::builder().source(id).build_shared(), id)
        )
        .is_err()
    );

    // A flag with no enable, then an enable with no flag.
    poke(&d, SR, 0x01);
    assert!(!line.high.load(Ordering::Relaxed));
    poke(&d, SR, 0x10);
    assert!(!line.high.load(Ordering::Relaxed));
    // IRS and IREN; then ILS with ILEN; then IFS with IFEN.
    for bits in [0x09, 0x12, 0x24] {
        poke(&d, SR, bits);
        assert!(line.high.load(Ordering::Relaxed), "{bits:#x}");
        poke(&d, SR, bits & 0x38);
        assert!(!line.high.load(Ordering::Relaxed), "cleared by software");
    }
    poke(&d, SR, 0x09);
    Device::reset(&d, ResetKind::Warm);
    assert!(!line.high.load(Ordering::Relaxed), "a reset drops it");
    assert_eq!(peek(&d, SR), SR_RESET);
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let (saved, _) = rig();
    poke(&saved, BCR1, sram(1) | (1 << 14));
    poke(&saved, BCR2, sram(0));
    poke(&saved, BTR1, 0x1020_0f02);
    poke(&saved, BWTR1, 0x000f_0301);
    poke(&saved, PCR, 0x0002_0044);
    poke(&saved, SR, 0x0a);
    poke(&saved, 0x88, 0x0102_0304);
    poke(&saved, 0x8c, 0x0506_0708);

    let mut shape = MachineShape::new();
    shape.add_device("fmc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("fmc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let (restored, probe) = rig();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("fmc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    let before = *saved.regs.state.lock();
    let after = *restored.regs.state.lock();
    assert_eq!(before, after);
    assert_ne!(after, State::default(), "and it is not the reset state");
    assert_eq!(restored.irq_level(), saved.irq_level());
    // And the window behaves the same way, which the bytes alone do not
    // prove: NE2 is an eight-bit device in the restored controller too.
    store(&restored, SUBBANK_BYTES, 0x1234, 2).unwrap();
    assert_eq!(load(&restored, SUBBANK_BYTES, 2), Ok(0x1234));
    store(&restored, 0, 0x55, 2).unwrap();
    assert_eq!(probe.take().len(), 1, "NE1 is still sixteen bits wide");
}

#[test]
fn a_snapshot_cannot_set_a_reserved_bit() {
    let d = Fmc::build();
    let mut shape = MachineShape::new();
    shape.add_device("fmc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("fmc", CLASS_NAME, STATE_VERSION).unwrap();
        for _ in 0..16 {
            chunk.write_u32(0xffff_ffff).unwrap();
        }
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("fmc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&d, &mut chunk.reader()).unwrap();
    assert_eq!(peek(&d, BCR1), 0x001f_fbff);
    assert_eq!(peek(&d, BWTR1), 0x3fff_ffff);
    assert_eq!(peek(&d, PCR), 0x000f_fe7e);
    assert_eq!(peek(&d, SR), 0x7f);
}

#[test]
fn a_property_this_class_does_not_know_is_a_typo() {
    assert!(Fmc::new(&Props::new()).is_ok());
    let named = Fmc::new(&Props::new().with("bus", Value::from("fmcbus"))).unwrap();
    assert_eq!(named.bus_name.as_deref(), Some("fmcbus"));
    assert!(Fmc::new(&Props::new().with("bus", Value::from(7u64))).is_err());
    assert!(Fmc::new(&Props::new().with("width", Value::from(16u64))).is_err());
}

#[test]
fn the_class_is_registrable_and_constructs_through_the_registry() {
    let mut reg = Registry::new();
    register(&mut reg).unwrap();
    assert!(register(&mut reg).is_err(), "twice is a collision");
    let device = reg.create(CLASS_NAME, &Props::new()).unwrap();
    assert_eq!(device.class().name, CLASS_NAME);
}

#[test]
fn the_schema_and_the_device_agree_about_regions_and_pins() {
    let d = Fmc::build();
    let schema = schema();
    assert_eq!(schema.ports.len(), 3);
    assert_eq!(
        schema.port_named(IRQ_PIN).map(|p| p.dir),
        Some(PortDir::Out)
    );
    let id = WireId::new(1);
    for pin in [gate::ENABLE_PIN, gate::RESET_PIN] {
        assert!(schema.port_named(pin).is_some());
        assert!(Device::sink(&d, pin, &[id]).is_some());
    }
    assert!(Device::sink(&d, IRQ_PIN, &[id]).is_none(), "an output");
    for name in ["", "regs", "bank1"] {
        assert!(Device::region(&d, name).is_some(), "`{name}`");
    }
    assert!(Device::region(&d, "bank3").is_none());
    assert_eq!(Device::region(&d, "regs").unwrap().len(), REGS_BYTES);
    assert_eq!(Device::region(&d, "bank1").unwrap().len(), BANK1_BYTES);
}

// -- the F4 variants --------------------------------------------------

/// Save `d` and load the bytes into a fresh controller of the same variant.
fn round_trip(d: &Fmc) -> Fmc {
    let mut shape = MachineShape::new();
    shape.add_device("fmc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("fmc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(d, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let sizes = [0, 1].map(|bank| d.sdram(bank).map_or(0, |s| s.len()));
    let restored = Fmc::with_sdram(d.variant(), sizes).unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("fmc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    restored
}

fn read_reg(d: &Fmc, offset: u64) -> core::result::Result<u32, BusError> {
    let mut buf = [0u8; 4];
    d.regs.read(offset, &mut buf, MemAttrs::DEFAULT)?;
    Ok(u32::from_le_bytes(buf))
}

#[test]
fn an_f4_decodes_three_nand_pc_card_banks_and_an_l4_one() {
    // RM0090's map: PCR2/3/4 at 0x60/0x80/0xA0, PIO4 at 0xB0, ECCR2/3
    // at 0x74/0x94, every PCRx resetting to 0x18 and PIO4 to 0xFCFCFCFC.
    for variant in [Variant::F4, Variant::F42x] {
        let d = Fmc::build_variant(variant);
        for pcr in [0x60, 0x80, 0xa0] {
            assert_eq!(peek(&d, pcr), PCR_RESET, "{variant:?} {pcr:#x}");
            assert_eq!(peek(&d, pcr + 4), SR_RESET);
            assert_eq!(peek(&d, pcr + 8), PMEM_RESET);
            assert_eq!(peek(&d, pcr + 0xc), PMEM_RESET);
        }
        assert_eq!(peek(&d, 0xb0), PMEM_RESET, "PIO4");
        assert_eq!(peek(&d, 0x74), 0, "ECCR2");
        assert_eq!(read_reg(&d, 0xb4), Err(BusError::BadAccess), "no ECCR4");
        assert_eq!(read_reg(&d, 0x70), Err(BusError::BadAccess));
        poke(&d, 0xa0, 0xffff_ffff);
        assert_eq!(peek(&d, 0xa0), 0x000f_fe7e);
    }
    let l4 = Fmc::build();
    assert_eq!(read_reg(&l4, 0x60), Err(BusError::BadAccess));
    assert_eq!(read_reg(&l4, 0xb0), Err(BusError::BadAccess));
}

#[test]
fn the_bcr_fields_follow_the_part() {
    // F405/407 FSMC: WRAPMOD (10) and CBURSTRW (19); no CPSIZE, no CCLKEN.
    let f4 = Fmc::build_variant(Variant::F4);
    poke(&f4, BCR1, 0xffff_ffff);
    assert_eq!(peek(&f4, BCR1), 0x0008_ffff);
    // F42x FMC: CPSIZE (18:16), and CCLKEN (20) in BCR1 alone.
    let f42x = Fmc::build_variant(Variant::F42x);
    poke(&f42x, BCR1, 0xffff_ffff);
    assert_eq!(peek(&f42x, BCR1), 0x001f_ffff);
    poke(&f42x, BCR2, 0xffff_ffff);
    assert_eq!(peek(&f42x, BCR2), 0x000f_ffff);
    // Bit 7 is reserved at one, as on the L4.
    poke(&f42x, BCR2, 0);
    assert_eq!(peek(&f42x, BCR2), 0x0000_0080);
}

#[test]
fn only_an_f42x_has_the_sdram_registers_and_they_let_an_init_finish() {
    let f4 = Fmc::build_variant(Variant::F4);
    assert_eq!(read_reg(&f4, 0x140), Err(BusError::BadAccess));
    assert_eq!(
        Device::region(&f4, "regs").unwrap().len(),
        REGS_BYTES,
        "through BWTR4"
    );

    let d = Fmc::build_variant(Variant::F42x);
    assert_eq!(
        Device::region(&d, "regs").unwrap().len(),
        F42X_REGS_BYTES,
        "through SDSR"
    );
    assert_eq!(peek(&d, 0x140), SDCR_RESET);
    assert_eq!(peek(&d, 0x144), SDCR_RESET);
    assert_eq!(peek(&d, 0x148), BTR_RESET);
    assert_eq!(peek(&d, 0x14c), BTR_RESET);
    assert_eq!(peek(&d, 0x150), 0);
    assert_eq!(peek(&d, 0x154), 0);
    assert_eq!(peek(&d, 0x158), 0);
    poke(&d, 0x140, 0xffff_ffff);
    assert_eq!(peek(&d, 0x140), 0x0000_7fff);
    poke(&d, 0x148, 0xffff_ffff);
    assert_eq!(peek(&d, 0x148), 0x0fff_ffff);
    // A clock-enable command, then the refresh count: what HAL_SDRAM_Init
    // writes, polling SDSR.BUSY between them — which never sets.
    poke(&d, 0x150, 0x0000_0011);
    assert_eq!(peek(&d, 0x158) & (1 << 5), 0, "not busy");
    poke(&d, 0x154, 0x0000_0a83);
    assert_eq!(peek(&d, 0x154), 0x0000_0a82, "CRE is a strobe");
    poke(&d, 0x158, 0xffff_ffff);
    assert_eq!(peek(&d, 0x158), 0, "SDSR is read-only");
}

#[test]
fn any_f4_bank_raises_the_interrupt() {
    let d = Fmc::build_variant(Variant::F4);
    assert_eq!(d.irq_level(), Level::Low);
    // SR4: IRS and IREN.
    poke(&d, 0xa4, 0x09);
    assert_eq!(d.irq_level(), Level::High);
    poke(&d, 0xa4, 0x01);
    assert_eq!(d.irq_level(), Level::Low, "a flag without its enable");
    poke(&d, 0x64, 0x12);
    assert_eq!(d.irq_level(), Level::High, "SR2: ILS and ILEN");
}

#[test]
fn an_f42x_snapshot_round_trips_every_bank_and_the_sdram_registers() {
    let d = Fmc::build_variant(Variant::F42x);
    poke(&d, BCR1, sram(1) | (1 << 20) | (0b011 << 16));
    poke(&d, 0x60, 0x0002_0044);
    poke(&d, 0x64, 0x0a);
    poke(&d, 0xa8, 0x0102_0304);
    poke(&d, 0xb0, 0x0506_0708);
    poke(&d, 0x140, 0x0000_19d4);
    poke(&d, 0x14c, 0x0111_6361);
    poke(&d, 0x150, 0x0000_0123);
    poke(&d, 0x154, 0x0000_0a82);
    let restored = round_trip(&d);
    let before = *d.regs.state.lock();
    assert_eq!(*restored.regs.state.lock(), before);
    assert_ne!(before, State::default());
    assert_eq!(restored.irq_level(), d.irq_level());

    // An L4's chunk is the bytes it always was: a snapshot of an L4 with
    // a bank-2 value in state (unreachable by a guest) does not carry it.
    let l4 = Fmc::build();
    poke(&l4, PCR, 0x0002_0044);
    let back = round_trip(&l4);
    let want = *l4.regs.state.lock();
    assert_eq!(*back.regs.state.lock(), want);
}

// -- the H7 ---------------------------------------------------------------

const SDCR1: u64 = 0x140;
const SDCR2: u64 = 0x144;
const SDTR1: u64 = 0x148;
const SDCMR: u64 = 0x150;
const SDRTR: u64 = 0x154;
const SDSR: u64 = 0x158;

/// `SDCMR` for `mode` on the banks `ctb1`/`ctb2` name.
const fn command(mode: u32, ctb1: bool, ctb2: bool) -> u32 {
    mode | ((ctb1 as u32) << 4) | ((ctb2 as u32) << 3)
}

/// RM0433 §22.9.3's initialisation sequence for a 16-bit, 4-bank
/// SDRAM with 12 row and 9 column bits on bank 2 (`SDNE1`), the shape of
/// an IS42S16400J or a W9825G6KH — then `WP` cleared and `FMCEN` set.
fn init_bank2(d: &Fmc) {
    // Step 1: SDCLK, RBURST and RPIPE in SDCR1, the device's geometry in
    // SDCR2: NC = 01 (9), NR = 01 (12), MWID = 01, NB = 1, CAS = 11.
    poke(d, SDCR1, (2 << 10) | (1 << 12));
    poke(
        d,
        SDCR2,
        0x1 | (0x1 << 2) | (0x1 << 4) | (1 << 6) | (3 << 7) | SDCR_WP,
    );
    // Step 2: timings; TRP and TRC in SDTR1.
    poke(d, SDTR1, 0x0111_6361);
    poke(d, 0x14c, 0x0111_6361);
    // Steps 3-7: clock enable, PALL, eight auto-refreshes, load mode.
    poke(d, SDCMR, command(0b001, false, true));
    poke(d, SDCMR, command(0b010, false, true));
    poke(d, SDCMR, command(0b011, false, true) | (7 << 5));
    poke(d, SDCMR, command(0b100, false, true) | (0x230 << 9));
    // Step 8: the refresh rate.
    poke(d, SDRTR, 0x0603 << 1);
    // Out of write protection, and the controller on.
    poke(d, SDCR2, peek(d, SDCR2) & !SDCR_WP);
    poke(d, BCR1, peek(d, BCR1) | BCR1_FMCEN);
}

/// An H7 controller with 8 MiB on SDRAM bank 2.
fn h7_rig() -> Fmc {
    Fmc::with_sdram(Variant::H7, [0, 8 << 20]).expect("an 8 MiB SDRAM fits")
}

/// A space with the SDRAM windows at the H7's default mapping.
fn sdram_space(d: &Fmc) -> AddressSpace {
    let mem = AddressSpace::new("mem", 32);
    {
        let mut topo = mem.topology();
        topo.map(Device::region(d, "sdram1").unwrap(), 0xc000_0000)
            .expect("bank 1 maps");
        topo.map(Device::region(d, "sdram2").unwrap(), 0xd000_0000)
            .expect("bank 2 maps");
    }
    mem
}

#[test]
fn an_f42x_sdram_answers_after_its_init_with_no_fmcen() {
    // The F469I-DISCO's 16 MiB on SDNE0: a 32-bit part, 8 column and 12
    // row bits, four internal banks (RM0386's FMC chapter, UM1932).
    let d = Fmc::with_sdram(Variant::F42x, [16 << 20, 0]).expect("16 MiB fits");
    let mem = sdram_space(&d);
    let sdcr1 = (2 << 10) | (1 << 12) | (1 << 2) | (2 << 4) | (1 << 6) | (3 << 7);
    // Uninitialised, the bank faults.
    assert!(
        mem.read(0xc000_0000, Width::U32, MemAttrs::DEFAULT)
            .is_err()
    );
    poke(&d, SDCR1, sdcr1 | SDCR_WP);
    poke(&d, SDCMR, command(0b001, true, false));
    poke(&d, SDCMR, command(0b010, true, false));
    poke(&d, SDCMR, command(0b011, true, false) | (3 << 5));
    poke(&d, SDCMR, command(0b100, true, false) | (0x230 << 9));
    assert_eq!(peek(&d, SDSR) & (1 << 5), 0, "never BUSY");
    // Readable, and still write-protected out of reset.
    assert_eq!(mem.read(0xc000_0000, Width::U32, MemAttrs::DEFAULT), Ok(0));
    assert!(
        mem.write(0xc000_0000, Width::U32, 1, MemAttrs::DEFAULT)
            .is_err()
    );
    poke(&d, SDCR1, sdcr1);
    mem.write(0xc0ff_fffc, Width::U32, 0x1234_5678, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(
        mem.read(0xc0ff_fffc, Width::U32, MemAttrs::DEBUG),
        Ok(0x1234_5678)
    );
    // Past what the geometry addresses (16 MiB here) is a fault.
    assert!(mem.read(0xc100_0000, Width::U32, MemAttrs::DEBUG).is_err());
    // Self-refresh shows in SDSR's MODES1, and the bytes survive a
    // snapshot.
    poke(&d, SDCMR, command(0b101, true, false));
    assert_eq!(peek(&d, SDSR), 1 << 1);
    let restored = round_trip(&d);
    assert_eq!(peek(&restored, SDSR), 1 << 1);
    let mut word = [0u8; 4];
    restored
        .sdram(0)
        .unwrap()
        .read_at(0xff_fffc, &mut word)
        .unwrap();
    assert_eq!(u32::from_le_bytes(word), 0x1234_5678);
}

#[test]
fn an_h7_has_bank_3_alone_fmcen_bmap_and_a_32_bit_mwid() {
    let d = Fmc::build_variant(Variant::H7);
    assert_eq!(read_reg(&d, 0x60), Err(BusError::BadAccess), "no PCR2");
    assert_eq!(peek(&d, PCR), PCR_RESET, "PCR3");
    assert_eq!(peek(&d, BCR1), BCR1_RESET);
    poke(&d, BCR1, 0xffff_ffff);
    // FMCEN, BMAP, WFDIS, CCLKEN, CBURSTRW, CPSIZE … and bit 7 stays one,
    // bit 10 zero.
    assert_eq!(peek(&d, BCR1), 0x833f_fbff);

    // FMCEN out of reset is clear: bank 1 does not answer though MBKEN is
    // set, and does once it is.
    let d = Fmc::build_variant(Variant::H7);
    assert_eq!(load(&d, 0, 2), Err(BusError::Unassigned));
    poke(&d, BCR1, BCR1_FMCEN | sram(0b10));
    // A 32-bit device with nothing on the pins reads zero, a byte too.
    assert_eq!(load(&d, 0, 4), Ok(0));
    assert_eq!(load(&d, 3, 1), Ok(0));
    // An L4 knows no MWID = 10.
    let l4 = Fmc::build();
    poke(&l4, BCR1, sram(0b10));
    assert_eq!(load(&l4, 0, 4), Err(BusError::BadAccess));
}

#[test]
fn a_u5_has_fmcen_nblset_datahld_and_pcscntr() {
    let d = Fmc::build_variant(Variant::U5);
    assert_eq!(d.variant().name(), "u5");
    assert_eq!(peek(&d, BCR1), BCR1_RESET, "RM0456 §27.6.6");
    assert_eq!(read_reg(&d, 0x60), Err(BusError::BadAccess), "bank 3 alone");
    assert_eq!(read_reg(&d, 0x140), Err(BusError::BadAccess), "no SDRAM");
    poke(&d, BCR1, 0xffff_ffff);
    // FMCEN, NBLSET, WFDIS, CCLKEN … with bit 7 still one, 10 zero.
    assert_eq!(peek(&d, BCR1), 0x80ff_fbff);
    poke(&d, BTR1, 0xffff_ffff);
    assert_eq!(peek(&d, BTR1), 0xffff_ffff, "DATAHLD is 31:30");
    poke(&d, BWTR1, 0);
    // DATAHLD and ACCMOD clear; 27:20 keep their reset ones.
    assert_eq!(peek(&d, BWTR1), 0x0ff0_0000);
    assert_eq!(peek(&d, 0x20), 0, "PCSCNTR resets clear");
    poke(&d, 0x20, 0xffff_ffff);
    assert_eq!(peek(&d, 0x20), 0x000f_ffff);
    assert_eq!(read_reg(&Fmc::build(), 0x20), Err(BusError::BadAccess));

    // FMCEN out of reset is clear, so bank 1 is silent until it is set;
    // MWID = 10 is reserved here as on the L4.
    let d = Fmc::build_variant(Variant::U5);
    assert_eq!(load(&d, 0, 2), Err(BusError::Unassigned));
    poke(&d, BCR1, BCR1_FMCEN | sram(0b01));
    assert_eq!(load(&d, 0, 2), Ok(0));
    poke(&d, BCR1, BCR1_FMCEN | sram(0b10));
    assert_eq!(load(&d, 0, 4), Err(BusError::BadAccess));

    // The snapshot carries PCSCNTR and the new fields.
    let d = Fmc::build_variant(Variant::U5);
    poke(&d, BCR1, BCR1_FMCEN | sram(0b01) | (0b11 << 22));
    poke(&d, BTR1, 0x8000_0f02);
    poke(&d, 0x20, 0x0001_0040);
    let restored = round_trip(&d);
    let before = *d.regs.state.lock();
    assert_eq!(*restored.regs.state.lock(), before);
    assert_eq!(peek(&restored, 0x20), 0x0001_0040);
}

#[test]
fn a_32_bit_bank_1_device_keeps_its_lanes() {
    let d = Fmc::build_variant(Variant::H7);
    let bus = Arc::new(AddressSpace::new("fmcbus", 28));
    bus.topology()
        .map(Region::ram("xram", Arc::new(RamStore::new(0x1_0000))), 0)
        .unwrap();
    d.attach_bus(bus);
    poke(&d, BCR1, BCR1_FMCEN | sram(0b10));
    store(&d, 0, 0x4433_2211, 4).unwrap();
    assert_eq!(load(&d, 2, 1), Ok(0x33), "a byte of the word");
    assert_eq!(load(&d, 2, 2), Ok(0x4433), "a half of the word");
    store(&d, 1, 0xaa, 1).unwrap();
    store(&d, 2, 0xccbb, 2).unwrap();
    assert_eq!(load(&d, 0, 4), Ok(0xccbb_aa11), "only the lanes written");
}

#[test]
fn h7_sdram_answers_after_its_init_sequence_and_not_before() {
    let d = h7_rig();
    let mem = sdram_space(&d);
    let at = 0xd000_0100;
    // Before anything: the controller is off.
    assert_eq!(
        mem.read(at, Width::U32, MemAttrs::DEFAULT),
        Err(BusError::Unassigned)
    );
    // FMCEN alone is not enough: the device has not been initialised.
    poke(&d, BCR1, BCR1_RESET | BCR1_FMCEN);
    assert_eq!(
        mem.read(at, Width::U32, MemAttrs::DEFAULT),
        Err(BusError::Unassigned)
    );

    init_bank2(&d);
    assert_eq!(peek(&d, SDSR), 0, "both banks in normal mode, RE clear");
    mem.write(at, Width::U32, 0xdead_beef, MemAttrs::DEFAULT)
        .expect("an initialised, writable bank");
    mem.write(at + 4, Width::U16, 0x1234, MemAttrs::DEFAULT)
        .unwrap();
    mem.write(at + 7, Width::U8, 0x56, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(mem.read(at, Width::U32, MemAttrs::DEFAULT), Ok(0xdead_beef));
    assert_eq!(
        mem.read(at + 4, Width::U32, MemAttrs::DEFAULT),
        Ok(0x5600_1234)
    );
    // The bytes are the device's, at the offset within the bank.
    let mut back = [0u8; 4];
    d.sdram(1).unwrap().read_at(0x100, &mut back).unwrap();
    assert_eq!(u32::from_le_bytes(back), 0xdead_beef);

    // Bank 1 was never initialised (and has nothing fitted).
    assert_eq!(
        mem.read(0xc000_0000, Width::U32, MemAttrs::DEFAULT),
        Err(BusError::Unassigned)
    );
}

#[test]
fn h7_sdram_write_protection_range_and_mirroring() {
    let d = h7_rig();
    let mem = sdram_space(&d);
    init_bank2(&d);
    // WP back on: a store is an AXI slave error, a load is not.
    poke(&d, SDCR2, peek(&d, SDCR2) | SDCR_WP);
    assert_eq!(
        mem.write(0xd000_0000, Width::U32, 1, MemAttrs::DEFAULT),
        Err(BusError::Protected)
    );
    assert!(mem.read(0xd000_0000, Width::U32, MemAttrs::DEFAULT).is_ok());
    poke(&d, SDCR2, peek(&d, SDCR2) & !SDCR_WP);

    // 9 + 12 column and row bits, 16 bits wide, 4 banks: 16 MiB of
    // address. Past it is reserved.
    assert_eq!(
        mem.read(0xd100_0000, Width::U32, MemAttrs::DEFAULT),
        Err(BusError::Unassigned)
    );
    // The 8 MiB device repeats through the 16 MiB the geometry names.
    mem.write(0xd000_0040, Width::U32, 0x0bad_f00d, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(
        mem.read(0xd080_0040, Width::U32, MemAttrs::DEFAULT),
        Ok(0x0bad_f00d)
    );
    // A bulk read — a display controller's line — wraps with it.
    mem.write(0xd07f_fffc, Width::U32, 0x4433_2211, MemAttrs::DEFAULT)
        .unwrap();
    mem.write(0xd000_0000, Width::U32, 0x8877_6655, MemAttrs::DEFAULT)
        .unwrap();
    let mut line = [0u8; 8];
    mem.read_bytes(0xd07f_fffc, &mut line, MemAttrs::DEBUG)
        .unwrap();
    assert_eq!(line, [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88]);
    // And a bulk read that runs past the geometry is the range fault.
    let mut over = [0u8; 8];
    assert_eq!(
        mem.read_bytes(0xd0ff_fffc, &mut over, MemAttrs::DEBUG),
        Err(BusError::Unassigned)
    );
}

#[test]
fn h7_sdram_modes_follow_the_commands_and_an_access_wakes_a_bank() {
    let d = h7_rig();
    let mem = sdram_space(&d);
    init_bank2(&d);
    // Self-refresh on bank 2: MODES2 = 01.
    poke(&d, SDCMR, command(0b101, false, true));
    assert_eq!(peek(&d, SDSR), 0b01 << 3);
    // A debug read leaves it there; a guest access brings it back.
    assert!(mem.read(0xd000_0000, Width::U32, MemAttrs::DEBUG).is_ok());
    assert_eq!(peek(&d, SDSR), 0b01 << 3);
    assert!(mem.read(0xd000_0000, Width::U32, MemAttrs::DEFAULT).is_ok());
    assert_eq!(peek(&d, SDSR), 0);
    // Power-down on bank 1, which an untargeted command never reaches.
    poke(&d, SDCMR, command(0b110, true, false));
    assert_eq!(peek(&d, SDSR), 0b10 << 1);
    poke(&d, SDCMR, command(0b000, false, false));
    assert_eq!(peek(&d, SDSR), 0b10 << 1, "no CTB: ignored");
    poke(&d, SDCMR, command(0b000, true, false));
    assert_eq!(peek(&d, SDSR), 0);
    // MRD is fourteen bits on an H7.
    // And the command and its targets read back as zero.
    poke(&d, SDCMR, !0x7);
    assert_eq!(peek(&d, SDCMR), 0x007f_ffe0);
}

#[test]
fn an_h7_snapshot_carries_the_sdram_and_its_state() {
    let d = h7_rig();
    let mem = sdram_space(&d);
    init_bank2(&d);
    mem.write(0xd000_1000, Width::U32, 0x1357_9bdf, MemAttrs::DEFAULT)
        .unwrap();
    poke(&d, SDCMR, command(0b110, false, true));

    let mut shape = MachineShape::new();
    shape.add_device("fmc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("fmc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&d, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let load_into = |target: &Fmc| -> Result<()> {
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("fmc", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        Device::load(target, &mut chunk.reader())
    };

    let restored = h7_rig();
    load_into(&restored).unwrap();
    let want = *d.regs.state.lock();
    assert_eq!(*restored.regs.state.lock(), want);
    let mem2 = sdram_space(&restored);
    assert_eq!(
        mem2.read(0xd000_1000, Width::U32, MemAttrs::DEBUG),
        Ok(0x1357_9bdf)
    );
    // A controller with a different device fitted refuses the chunk.
    let other = Fmc::with_sdram(Variant::H7, [0, 4 << 20]).unwrap();
    assert!(load_into(&other).is_err());

    // Power clears the device; a reset line keeps it.
    Device::reset(&restored, ResetKind::Warm);
    let mut word = [0u8; 4];
    restored
        .sdram(1)
        .unwrap()
        .read_at(0x1000, &mut word)
        .unwrap();
    assert_eq!(u32::from_le_bytes(word), 0x1357_9bdf);
    assert_eq!(peek(&restored, SDSR), 0, "the registers are back at reset");
    Device::reset(&restored, ResetKind::Cold);
    restored
        .sdram(1)
        .unwrap()
        .read_at(0x1000, &mut word)
        .unwrap();
    assert_eq!(word, [0; 4]);
}

#[test]
fn an_sdram_is_fitted_to_an_f42x_or_an_h7_and_sized_as_a_part_is() {
    let fitted = |variant: &str, size: u64| {
        Fmc::new(
            &Props::new()
                .with("variant", Value::from(variant))
                .with("sdram2", Value::Size(size)),
        )
    };
    assert!(fitted("h7", 32 << 20).is_ok());
    assert!(fitted("h7", 0).is_ok());
    assert!(fitted("f42x", 16 << 20).is_ok(), "an F469I-DISCO's");
    assert!(
        fitted("f4", 16 << 20).is_err(),
        "an FSMC has no SDRAM controller"
    );
    assert!(fitted("h7", 3 << 20).is_err(), "not a power of two");
    assert!(fitted("h7", 512 << 20).is_err(), "larger than the bank");
    // The windows are an F42x's and an H7's.
    assert!(Device::region(&Fmc::build_variant(Variant::F4), "sdram1").is_none());
    assert!(Device::region(&Fmc::build_variant(Variant::F42x), "sdram1").is_some());
    let h7 = Fmc::build_variant(Variant::H7);
    assert_eq!(
        Device::region(&h7, "sdram2").map(|r| r.len()),
        Some(SDRAM_BANK_BYTES)
    );
}

#[test]
fn a_variant_is_named_or_refused() {
    let f42x = Fmc::new(&Props::new().with("variant", Value::from("f42x"))).unwrap();
    assert_eq!(f42x.variant(), Variant::F42x);
    assert_eq!(Fmc::new(&Props::new()).unwrap().variant(), Variant::L4);
    assert!(Fmc::new(&Props::new().with("variant", Value::from("f7"))).is_err());
}
