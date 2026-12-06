use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicBool, Ordering};
use crate::core::wire::{Wire, WireIdAllocator, WireSink};
use alloc::vec::Vec;

const C1CR: u64 = 0x00;
const C1MR: u64 = 0x04;
const C1SCR: u64 = 0x08;
const C1TOC2SR: u64 = 0x0c;
const C2CR: u64 = 0x10;
const C2MR: u64 = 0x14;
const C2SCR: u64 = 0x18;
const C2TOC1SR: u64 = 0x1c;

/// `CHnS` / `CHnFM` for channel `n` (1-based, as ST numbers them).
const fn high(n: u32) -> u32 {
    1 << (HIGH_SHIFT + n - 1)
}

/// `CHnC` / `CHnOM` / `CHnF` for channel `n` (1-based).
const fn low(n: u32) -> u32 {
    1 << (n - 1)
}

fn read(d: &Ipcc, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    d.regs
        .read(offset, &mut buf, MemAttrs::DEFAULT)
        .expect("a word read is legal");
    u32::from_le_bytes(buf)
}

fn peek(d: &Ipcc, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    d.regs
        .read(offset, &mut buf, MemAttrs::DEBUG)
        .expect("a debug word read is legal");
    u32::from_le_bytes(buf)
}

fn write(d: &Ipcc, offset: u64, value: u32) {
    d.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write is legal");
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

/// A probe on each of the four outputs, in [`PINS`] order.
fn watch(d: &Ipcc) -> Vec<Arc<Probe>> {
    let ids = WireIdAllocator::new();
    PINS.iter()
        .map(|pin| {
            let id = ids.alloc();
            let probe = Arc::new(Probe::default());
            let wire = Wire::builder()
                .source(id)
                .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
                .build_shared();
            Device::connect(d, pin, WireSource::new(wire, id)).expect("an IPCC output");
            probe
        })
        .collect()
}

fn levels(probes: &[Arc<Probe>]) -> [bool; 4] {
    [
        probes[0].high(),
        probes[1].high(),
        probes[2].high(),
        probes[3].high(),
    ]
}

// -----------------------------------------------------------------------
// The register face
// -----------------------------------------------------------------------

#[test]
fn reset_values_and_identification() {
    let d = Ipcc::build();
    assert_eq!(read(&d, C1CR), 0);
    assert_eq!(read(&d, C1MR), 0xffff_ffff, "every interrupt masked");
    assert_eq!(read(&d, C1TOC2SR), 0);
    assert_eq!(read(&d, C2CR), 0);
    assert_eq!(read(&d, C2MR), 0xffff_ffff);
    assert_eq!(read(&d, C2TOC1SR), 0);
    assert_eq!(read(&d, 0x3f0), 6, "six channels");
    assert_eq!(read(&d, 0x3f4), 0x10);
    assert_eq!(read(&d, 0x3f8), 0x0010_0071);
    assert_eq!(read(&d, 0x3fc), 0xa3c5_dd01);
    assert_eq!(read(&d, 0x20), 0, "reserved reads as zero");
}

#[test]
fn control_and_mask_keep_only_their_bits() {
    let d = Ipcc::build();
    write(&d, C1CR, 0xffff_ffff);
    assert_eq!(read(&d, C1CR), CR_RXOIE | CR_TXFIE);
    write(&d, C2MR, 0);
    assert_eq!(read(&d, C2MR), !MR_MASK, "reserved bits stay at reset");
    write(&d, C2MR, low(3) | high(5));
    assert_eq!(read(&d, C2MR), !MR_MASK | low(3) | high(5));
    assert_eq!(read(&d, C1MR), 0xffff_ffff, "the other side is untouched");
}

#[test]
fn set_and_clear_go_through_the_right_status_register() {
    let d = Ipcc::build();
    // CPU1 fills channels 1 and 6.
    write(&d, C1SCR, high(1) | high(6));
    assert_eq!(read(&d, C1TOC2SR), low(1) | low(6));
    assert_eq!(read(&d, C2TOC1SR), 0);
    // CPU1's own CHnC does not free its own channel: that is the other
    // side's to do.
    write(&d, C1SCR, low(1));
    assert_eq!(read(&d, C1TOC2SR), low(1) | low(6));
    // CPU2 takes channel 1.
    write(&d, C2SCR, low(1));
    assert_eq!(read(&d, C1TOC2SR), low(6));
    // CPU2 fills channel 2; CPU1 takes it.
    write(&d, C2SCR, high(2));
    assert_eq!(read(&d, C2TOC1SR), low(2));
    write(&d, C1SCR, low(2));
    assert_eq!(read(&d, C2TOC1SR), 0);
    // One write may carry both a set and a clear.
    write(&d, C2SCR, high(4) | low(6));
    assert_eq!(read(&d, C2TOC1SR), low(4));
    assert_eq!(read(&d, C1TOC2SR), 0);
    // Bits past channel 6 do nothing.
    write(&d, C1SCR, 0xffc0_ffc0);
    assert_eq!(read(&d, C1TOC2SR), 0);
}

#[test]
fn the_scr_is_write_only_and_the_status_registers_read_only() {
    let d = Ipcc::build();
    write(&d, C1SCR, high(3));
    assert_eq!(read(&d, C1SCR), 0);
    assert_eq!(read(&d, C2SCR), 0);
    write(&d, C1TOC2SR, 0);
    write(&d, C2TOC1SR, 0x3f);
    assert_eq!(read(&d, C1TOC2SR), low(3));
    assert_eq!(read(&d, C2TOC1SR), 0);
    write(&d, 0x3f0, 0);
    assert_eq!(read(&d, 0x3f0), HWCFGR);
}

#[test]
fn byte_and_halfword_accesses_do_nothing_and_raise_no_fault() {
    // RM0434 §9.4: "not permitted and do not generate a bus error".
    let d = Ipcc::build();
    let c = d.regs.constraints();
    for width in [Width::U8, Width::U16, Width::U32] {
        assert!(
            c.check(C1SCR, width, MemAttrs::DEFAULT).is_ok(),
            "{width:?}"
        );
    }
    // A byte of C1SCR's CHnS lane rings nothing.
    d.regs
        .write(C1SCR + 2, &[0x3f], MemAttrs::DEFAULT)
        .expect("no bus error");
    d.regs
        .write(C1MR, &[0, 0], MemAttrs::DEFAULT)
        .expect("no bus error");
    assert_eq!(read(&d, C1TOC2SR), 0);
    assert_eq!(read(&d, C1MR), MR_RESET);
    // And a narrow read of a set register answers zero.
    let mut half = [0xaa; 2];
    d.regs
        .read(C1MR, &mut half, MemAttrs::DEFAULT)
        .expect("no bus error");
    assert_eq!(half, [0, 0]);
}

#[test]
fn the_aperture_is_one_kilobyte() {
    let d = Ipcc::build();
    let mut buf = [0u8; 4];
    assert!(d.regs.read(0x400, &mut buf, MemAttrs::DEFAULT).is_err());
    assert!(d.regs.write(0x400, &buf, MemAttrs::DEFAULT).is_err());
}

#[test]
fn debug_reads_match_and_debug_writes_are_refused() {
    let d = Ipcc::build();
    write(&d, C1SCR, high(2));
    assert_eq!(peek(&d, C1TOC2SR), read(&d, C1TOC2SR));
    assert_eq!(peek(&d, C1MR), 0xffff_ffff);
    let before = *d.regs.state.lock();
    let ring = high(5).to_le_bytes();
    assert!(d.regs.write(C1SCR, &ring, MemAttrs::DEBUG).is_err());
    assert_eq!(*d.regs.state.lock(), before, "no doorbell rang");
}

// -----------------------------------------------------------------------
// The interrupts
// -----------------------------------------------------------------------

#[test]
fn nothing_interrupts_out_of_reset() {
    let d = Ipcc::build();
    let probes = watch(&d);
    assert_eq!(levels(&probes), [false; 4]);
    // Enabled but every channel masked: still nothing.
    write(&d, C1CR, CR_RXOIE | CR_TXFIE);
    write(&d, C2CR, CR_RXOIE | CR_TXFIE);
    assert_eq!(levels(&probes), [false; 4]);
}

#[test]
fn rx_occupied_follows_the_other_sides_flag_and_this_sides_mask() {
    let d = Ipcc::build();
    let probes = watch(&d);
    write(&d, C1CR, CR_RXOIE);
    write(&d, C1MR, !low(2));
    // CPU2 fills channel 1, which CPU1 has masked: no interrupt.
    write(&d, C2SCR, high(1));
    assert!(!probes[0].high());
    // Channel 2, which it has not.
    write(&d, C2SCR, high(2));
    assert!(probes[0].high(), "c1-rx");
    assert_eq!(d.level(Output::C1Rx), Level::High);
    // CPU1 takes channel 2 and the line drops, channel 1 still pending.
    write(&d, C1SCR, low(2));
    assert!(!probes[0].high());
    // Unmasking channel 1 raises it again.
    write(&d, C1MR, !(low(1) | low(2)));
    assert!(probes[0].high());
    // RXOIE off drops it.
    write(&d, C1CR, 0);
    assert!(!probes[0].high());
    // None of that reached CPU2's lines.
    assert!(!probes[2].high() && !probes[3].high());
}

#[test]
fn tx_free_is_the_wpan_wait_for_the_other_side() {
    // ST's WPAN transport: fill a channel, then unmask its TX-free
    // interrupt and wait for CPU2 to take the message.
    let d = Ipcc::build();
    let probes = watch(&d);
    write(&d, C1CR, CR_RXOIE | CR_TXFIE);
    write(&d, C1SCR, high(4));
    write(&d, C1MR, !high(4));
    assert!(!probes[1].high(), "channel 4 is occupied");
    // CPU2 sees it on its RX line, once it unmasks channel 4.
    write(&d, C2CR, CR_RXOIE);
    write(&d, C2MR, !low(4));
    assert!(probes[2].high(), "c2-rx");
    // And frees it.
    write(&d, C2SCR, low(4));
    assert!(!probes[2].high());
    assert!(probes[1].high(), "c1-tx: channel 4 is free");
    // CPU1's handler masks it again.
    write(&d, C1MR, 0xffff_ffff);
    assert!(!probes[1].high());
}

#[test]
fn processor_two_is_the_mirror_image() {
    let d = Ipcc::build();
    let probes = watch(&d);
    write(&d, C2CR, CR_TXFIE);
    write(&d, C2MR, !high(6));
    assert!(probes[3].high(), "c2-tx: channel 6 is free");
    write(&d, C2SCR, high(6));
    assert!(!probes[3].high());
    write(&d, C1SCR, low(6));
    assert!(probes[3].high());
    assert!(!probes[0].high() && !probes[1].high());
}

#[test]
fn the_outputs_are_four_and_the_gate_adds_two_inputs() {
    let d = Ipcc::build();
    let id = WireId::new(9);
    let dummy = || WireSource::new(Wire::builder().source(id).build_shared(), id);
    assert!(Device::connect(&d, "irq", dummy()).is_err());
    for pin in PINS {
        assert_eq!(schema().port_named(pin).map(|p| p.dir), Some(PortDir::Out));
        assert!(Device::sink(&d, pin, &[id]).is_none(), "an output");
    }
    for pin in [gate::ENABLE_PIN, gate::RESET_PIN] {
        assert!(schema().port_named(pin).is_some());
        assert!(Device::sink(&d, pin, &[id]).is_some());
    }
}

// -----------------------------------------------------------------------
// The clock gate and reset
// -----------------------------------------------------------------------

#[test]
fn a_gated_block_reads_zero_and_drops_writes() {
    let d = Ipcc::build();
    write(&d, C1SCR, high(1));
    let id = WireId::new(1);
    let pin = Device::sink(&d, gate::ENABLE_PIN, &[id]).expect("`enable`");
    assert_eq!(read(&d, C1TOC2SR), 0);
    assert_eq!(read(&d, C1MR), 0);
    write(&d, C1SCR, high(2));
    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(read(&d, C1TOC2SR), low(1), "kept, and the gated write lost");
}

#[test]
fn the_reset_pin_and_device_reset_empty_every_channel() {
    let d = Ipcc::build();
    let probes = watch(&d);
    write(&d, C1CR, CR_TXFIE);
    write(&d, C1MR, 0);
    assert!(probes[1].high());
    write(&d, C1SCR, 0x3f << HIGH_SHIFT);
    let id = WireId::new(2);
    let pin = Device::sink(&d, gate::RESET_PIN, &[id]).expect("`reset`");
    pin.sink.set_level(id, 0, Level::High);
    pin.sink.set_level(id, 0, Level::Low);
    assert_eq!(*d.regs.state.lock(), State::default());
    assert_eq!(levels(&probes), [false; 4]);

    write(&d, C2SCR, high(3));
    Device::reset(&d, ResetKind::Warm);
    assert_eq!(d.c2_to_c1(), 0);
}

// -----------------------------------------------------------------------
// Snapshots
// -----------------------------------------------------------------------

fn snapshot(d: &Ipcc) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("ipcc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("ipcc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(d, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(d: &Ipcc, bytes: &[u8]) -> Result<()> {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("ipcc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(d, &mut chunk.reader())
}

#[test]
fn a_snapshot_round_trips_to_an_identical_state() {
    let saved = Ipcc::build();
    write(&saved, C1CR, CR_RXOIE | CR_TXFIE);
    write(&saved, C1MR, !(low(2) | high(1)));
    write(&saved, C2CR, CR_RXOIE);
    write(&saved, C2MR, !low(5));
    write(&saved, C1SCR, high(5));
    write(&saved, C2SCR, high(2));
    let bytes = snapshot(&saved);

    let restored = Ipcc::build();
    let probes = watch(&restored);
    restore(&restored, &bytes).unwrap();
    let before = *saved.regs.state.lock();
    let after = *restored.regs.state.lock();
    assert_eq!(after, before);
    for out in [Output::C1Rx, Output::C1Tx, Output::C2Rx, Output::C2Tx] {
        assert_eq!(restored.level(out), saved.level(out));
    }
    assert!(
        probes[0].high() && probes[2].high(),
        "restored levels driven"
    );
    assert_eq!(snapshot(&restored), bytes, "the state hash");
}

#[test]
fn a_snapshot_with_bits_the_block_lacks_is_refused() {
    let d = Ipcc::build();
    let mut shape = MachineShape::new();
    shape.add_device("ipcc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("ipcc", CLASS_NAME, STATE_VERSION).unwrap();
        for word in [0, MR_RESET, 1 << 7, 0, MR_RESET, 0] {
            chunk.write_u32(word).unwrap();
        }
    }
    let bytes = w.to_vec().unwrap();
    assert!(restore(&d, &bytes).is_err(), "a seventh channel");
}

#[test]
fn the_class_takes_no_properties() {
    assert!(Ipcc::new(&Props::new()).is_ok());
    assert!(Ipcc::new(&Props::new().with("clock", 64_000_000u64)).is_ok());
    assert!(Ipcc::new(&Props::new().with("channels", 6u64)).is_err());
}
