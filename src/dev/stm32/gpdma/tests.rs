//! Unit tests for `st.gpdma`. Every expected value is RM0456 Rev 7 §17's.

use super::*;

use crate::core::registry::Registry;
use crate::core::space::RamStore;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::{Wire, WireIdAllocator};

const SP: MemAttrs = MemAttrs::DEFAULT.with_secure(true).with_privileged(true);
const NSP: MemAttrs = MemAttrs::DEFAULT.with_privileged(true);
const NSU: MemAttrs = MemAttrs::DEFAULT;

/// A controller on a 64 KiB RAM at zero, `tzen` as asked.
fn board(tzen: bool) -> (Gpdma, Arc<AddressSpace>, Arc<RamStore>) {
    let dma = Gpdma::with_config(tzen);
    let ram = Arc::new(RamStore::new(0x1_0000));
    let space = Arc::new(AddressSpace::new("mem", 32));
    space
        .topology()
        .map(Region::ram("ram", Arc::clone(&ram)), 0)
        .unwrap();
    dma.attach_bus(&space, RequesterId(2));
    (dma, space, ram)
}

fn ops(d: &Gpdma) -> Arc<dyn MemOps> {
    match d.region.kind() {
        crate::core::space::RegionKind::Io(ops) => Arc::clone(ops),
        _ => unreachable!(),
    }
}

fn rd(d: &Gpdma, offset: u64, attrs: MemAttrs) -> u32 {
    let mut b = [0u8; 4];
    ops(d).read(offset, &mut b, attrs).unwrap();
    u32::from_le_bytes(b)
}

fn wr(d: &Gpdma, offset: u64, value: u32, attrs: MemAttrs) {
    ops(d).write(offset, &value.to_le_bytes(), attrs).unwrap();
}

fn ch(n: usize, reg: u64) -> u64 {
    CH_BASE + CH_STRIDE * n as u64 + reg
}

fn fill(ram: &RamStore, at: u64, bytes: &[u8]) {
    ram.write_at(at, bytes).unwrap();
}

fn bytes(ram: &RamStore, at: u64, len: usize) -> Vec<u8> {
    let mut v = alloc::vec![0u8; len];
    ram.read_at(at, &mut v).unwrap();
    v
}

/// Program channel `n` for a software-requested copy.
fn program(d: &Gpdma, n: usize, tr1: u32, bndt: u32, sar: u32, dar: u32, attrs: MemAttrs) {
    wr(d, ch(n, TR1), tr1, attrs);
    wr(d, ch(n, TR2), TR2_SWREQ, attrs);
    wr(d, ch(n, BR1), bndt, attrs);
    wr(d, ch(n, SAR), sar, attrs);
    wr(d, ch(n, DAR), dar, attrs);
}

/// Words, incrementing both sides.
const WORDS: u32 = 2 | TR1_SINC | (2 << TR1_DDW_SHIFT) | TR1_DINC;

#[test]
fn a_memory_to_memory_copy_runs_a_beat_a_tick_and_ends_idle() {
    let (d, _space, ram) = board(false);
    fill(
        &ram,
        0x100,
        &[1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16],
    );
    assert_eq!(rd(&d, ch(0, SR), NSU), SR_IDLEF, "IDLEF resets set");
    program(&d, 0, WORDS, 16, 0x100, 0x200, NSU);
    wr(&d, ch(0, CR), CR_EN | (1 << 8), NSU);
    assert_eq!(rd(&d, ch(0, SR), NSU), 0, "running");
    assert_eq!(d.pump(2), 2);
    assert_eq!(rd(&d, ch(0, BR1), NSU), 8, "BNDT counts bytes down");
    assert_eq!(rd(&d, ch(0, SR), NSU) & SR_HTF, SR_HTF, "half way");
    assert_eq!(d.pump(10), 2);
    assert_eq!(bytes(&ram, 0x200, 16), bytes(&ram, 0x100, 16));
    assert_eq!(rd(&d, ch(0, SR), NSU), SR_IDLEF | SR_TCF | SR_HTF);
    assert_eq!(rd(&d, ch(0, CR), NSU) & CR_EN, 0, "EN cleared by hardware");
    assert_eq!(rd(&d, ch(0, SAR), NSU), 0x110);
    assert_eq!(rd(&d, ch(0, DAR), NSU), 0x210);
    assert_eq!(rd(&d, MISR, NSU), 1, "TCIE: channel 0 interrupting");
    wr(&d, ch(0, FCR), SR_TCF | SR_HTF, NSU);
    assert_eq!(rd(&d, MISR, NSU), 0);
}

#[test]
fn widths_differ_as_pam_says() {
    let (d, _space, ram) = board(false);
    fill(&ram, 0x100, &[0x81, 0x02, 0x83, 0x04]);
    // Bytes to half-words, sign extended (PAM_1 = 01).
    let tr1 = TR1_SINC | (1 << TR1_DDW_SHIFT) | TR1_DINC | (1 << TR1_PAM_SHIFT);
    program(&d, 1, tr1, 2, 0x100, 0x200, NSU);
    wr(&d, ch(1, CR), CR_EN, NSU);
    d.pump(8);
    assert_eq!(bytes(&ram, 0x200, 4), [0x81, 0xff, 0x02, 0x00]);
    // Bytes packed into a word (PAM = 10).
    let tr1 = TR1_SINC | (2 << TR1_DDW_SHIFT) | TR1_DINC | (2 << TR1_PAM_SHIFT);
    program(&d, 1, tr1, 4, 0x100, 0x300, NSU);
    wr(&d, ch(1, CR), CR_EN, NSU);
    d.pump(8);
    assert_eq!(bytes(&ram, 0x300, 4), [0x81, 0x02, 0x83, 0x04]);
    // A word to a byte, left-aligned (PAM_2 = 01): the top byte.
    let tr1 = 2 | TR1_SINC | TR1_DINC | (1 << TR1_PAM_SHIFT);
    program(&d, 1, tr1, 4, 0x100, 0x400, NSU);
    wr(&d, ch(1, CR), CR_EN, NSU);
    d.pump(8);
    assert_eq!(bytes(&ram, 0x400, 1), [0x04]);
}

#[test]
fn a_linked_list_reloads_the_register_file_between_blocks() {
    let (d, _space, ram) = board(false);
    fill(&ram, 0x100, b"abcdefgh");
    fill(&ram, 0x180, b"ABCDEFGH");
    // LLI1 at 0x4000: BR1, SAR, DAR, LLR = 0 (the end).
    let lli: [u32; 4] = [8, 0x180, 0x208, 0];
    for (i, w) in lli.iter().enumerate() {
        fill(&ram, 0x4000 + 4 * i as u64, &w.to_le_bytes());
    }
    program(&d, 3, WORDS, 8, 0x100, 0x200, NSU);
    wr(&d, ch(3, LBAR), 0x0000_ffff, NSU);
    assert_eq!(rd(&d, ch(3, LBAR), NSU), 0, "LBA is bits 31:16");
    wr(
        &d,
        ch(3, LLR),
        LLR_UB1 | LLR_USA | LLR_UDA | LLR_ULL | 0x4000,
        NSU,
    );
    // TCEM = 11: one complete flag, at the end of the list.
    wr(&d, ch(3, TR2), TR2_SWREQ | (3 << TR2_TCEM_SHIFT), NSU);
    wr(&d, ch(3, CR), CR_EN, NSU);
    d.pump(2);
    assert_eq!(rd(&d, ch(3, SR), NSU) & SR_TCF, 0, "not at the first block");
    assert_eq!(rd(&d, ch(3, SAR), NSU), 0x180, "the link transfer happened");
    assert_eq!(rd(&d, ch(3, LLR), NSU), 0);
    d.pump(10);
    assert_eq!(bytes(&ram, 0x200, 16), b"abcdefghABCDEFGH");
    assert_eq!(
        rd(&d, ch(3, SR), NSU) & (SR_TCF | SR_IDLEF),
        SR_TCF | SR_IDLEF
    );
}

#[test]
fn link_step_mode_stops_after_each_lli() {
    let (d, _space, ram) = board(false);
    // LLI1 updates BNDT and LLR only: SAR and DAR carry on where LLI0 left
    // them.
    fill(&ram, 0x100, b"abcdefgh");
    fill(&ram, 0x4000, &4u32.to_le_bytes());
    fill(&ram, 0x4004, &0u32.to_le_bytes());
    program(&d, 2, WORDS, 4, 0x100, 0x200, NSU);
    wr(&d, ch(2, LLR), LLR_UB1 | LLR_ULL | 0x4000, NSU);
    wr(&d, ch(2, CR), CR_EN | CR_LSM, NSU);
    d.pump(10);
    assert_eq!(rd(&d, ch(2, CR), NSU) & CR_EN, 0, "stopped after LLI0");
    assert_eq!(rd(&d, ch(2, BR1), NSU), 4, "with LLI1 loaded");
    wr(&d, ch(2, CR), CR_EN | CR_LSM, NSU);
    d.pump(10);
    assert_eq!(bytes(&ram, 0x200, 8), b"abcdefgh");
}

#[test]
fn bad_settings_are_usef_and_a_bus_error_is_dtef() {
    let (d, _space, _) = board(false);
    // An unaligned source word.
    program(&d, 4, WORDS, 8, 0x101, 0x200, NSU);
    wr(&d, ch(4, CR), CR_EN, NSU);
    d.pump(4);
    assert_eq!(rd(&d, ch(4, SR), NSU), SR_IDLEF | SR_USEF);
    // A null block with no UB1.
    program(&d, 4, WORDS, 0, 0x100, 0x200, NSU);
    wr(&d, ch(4, FCR), SR_USEF, NSU);
    wr(&d, ch(4, CR), CR_EN, NSU);
    d.pump(4);
    assert_eq!(rd(&d, ch(4, SR), NSU), SR_IDLEF | SR_USEF);
    // A destination nothing answers.
    program(&d, 5, WORDS, 8, 0x100, 0x8000_0000, NSU);
    wr(&d, ch(5, CR), CR_EN, NSU);
    d.pump(4);
    assert_eq!(rd(&d, ch(5, SR), NSU), SR_IDLEF | SR_DTEF);
}

#[test]
fn suspend_holds_a_channel_and_reset_aborts_it() {
    let (d, _space, ram) = board(false);
    fill(&ram, 0x100, &[0x55; 16]);
    program(&d, 6, WORDS, 16, 0x100, 0x200, NSU);
    wr(&d, ch(6, CR), CR_EN, NSU);
    d.pump(1);
    wr(&d, ch(6, CR), CR_EN | CR_SUSP, NSU);
    assert_eq!(rd(&d, ch(6, SR), NSU), SR_IDLEF | SR_SUSPF);
    assert_eq!(d.pump(4), 0, "suspended");
    wr(&d, ch(6, CR), CR_EN, NSU);
    assert_eq!(d.pump(1), 1, "resumed");
    wr(&d, ch(6, CR), CR_RESET, NSU);
    assert_eq!(rd(&d, ch(6, CR), NSU) & (CR_EN | CR_SUSP), 0);
    assert_eq!(d.pump(4), 0);
    assert_eq!(rd(&d, ch(6, BR1), NSU), 8, "the registers are as they were");
}

#[test]
fn a_hardware_request_paces_the_channel() {
    let (d, _space, ram) = board(false);
    fill(&ram, 0x100, &[1, 2, 3, 4]);
    let tr1 = TR1_SINC | TR1_DINC;
    wr(&d, ch(7, TR1), tr1, NSU);
    wr(&d, ch(7, TR2), 25, NSU); // REQSEL 25, no SWREQ
    wr(&d, ch(7, BR1), 4, NSU);
    wr(&d, ch(7, SAR), 0x100, NSU);
    wr(&d, ch(7, DAR), 0x200, NSU);
    wr(&d, ch(7, CR), CR_EN, NSU);
    assert_eq!(d.pump(4), 0, "no request, no beat");
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let pin = Device::sink(&d, "req25", &[id]).expect("a request pin");
    // A pulse buys one beat.
    pin.sink.set_level(id, 0, Level::High);
    pin.sink.set_level(id, 0, Level::Low);
    assert_eq!(d.pump(4), 1);
    // A held level buys as many as it is held for.
    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(d.pump(10), 3);
    assert_eq!(bytes(&ram, 0x200, 4), [1, 2, 3, 4]);
    assert!(Device::sink(&d, "req128", &[id]).is_none());
}

#[test]
fn a_request_raised_through_a_wire_latches_without_the_state_lock() {
    // A pin's `set_level` runs inside the wire's delivery, under the wire's
    // lock, so the edge latch cannot take the `DEVICE`-ranked state lock:
    // `core::sync`'s rank check panics on exactly that (#148, a hash
    // processor raising its request from its own `DIN` write).
    let (d, _space, ram) = board(false);
    fill(&ram, 0x100, &[9, 8, 7, 6]);
    program(&d, 3, TR1_SINC | TR1_DINC, 4, 0x100, 0x200, NSU);
    wr(&d, ch(3, TR2), 89, NSU);
    wr(&d, ch(3, CR), CR_EN, NSU);
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let pin = Device::sink(&d, "req89", &[id]).expect("a request pin");
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&pin.sink), pin.line)
        .build_shared();
    let source = WireSource::new(wire, id);
    source.set(Level::High);
    source.set(Level::Low);
    assert_eq!(d.pump(4), 1, "the pulse was latched");

    // And the latch is state: it survives a snapshot.
    source.set(Level::High);
    source.set(Level::Low);
    let mut shape = MachineShape::new();
    shape.add_device("gpdma1", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("gpdma1", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&d, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let (other, _s, _r) = board(false);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("gpdma1", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&other, &mut chunk.reader()).unwrap();
    assert_eq!(other.shared.pending_word(), 1u128 << 89);
    assert_eq!(d.shared.pending_word(), 1u128 << 89);
}

#[test]
fn a_secure_channel_is_invisible_to_the_non_secure_world() {
    let (d, space, ram) = board(true);
    // Only a Secure privileged agent allocates a channel.
    wr(&d, SECCFGR, 1 << 8, NSP);
    assert_eq!(rd(&d, SECCFGR, NSU), 0);
    wr(&d, SECCFGR, 1 << 8, SP);
    assert_eq!(rd(&d, SECCFGR, NSU), 1 << 8, "readable by anyone");
    // Its registers read zero and ignore Non-secure writes.
    wr(&d, ch(8, SAR), 0x1234, SP);
    assert_eq!(rd(&d, ch(8, SAR), NSP), 0);
    wr(&d, ch(8, SAR), 0x5678, NSP);
    assert_eq!(rd(&d, ch(8, SAR), SP), 0x1234);
    // SSEC/DSEC land only from a Secure writer on a Secure channel.
    wr(&d, ch(8, TR1), WORDS | TR1_SSEC | TR1_DSEC, SP);
    assert_eq!(rd(&d, ch(8, TR1), SP), WORDS | TR1_SSEC | TR1_DSEC);
    wr(&d, ch(9, TR1), WORDS | TR1_SSEC, SP);
    assert_eq!(rd(&d, ch(9, TR1), SP), WORDS, "channel 9 is Non-secure");
    // The transfer carries the channel's attributes: a Secure-only region
    // refuses the Non-secure channel and serves the Secure one.
    let secure_ram = Arc::new(RamStore::new(0x100));
    secure_ram.write_at(0, &[9; 8]).unwrap();
    space
        .topology()
        .map_with(
            crate::core::space::Mapping::new(
                Region::ram("sram", Arc::clone(&secure_ram)),
                0x2_0000,
            )
            .with_masters(crate::core::space::Masters::ALL.secure_only()),
        )
        .unwrap();
    program(&d, 9, WORDS, 8, 0x2_0000, 0x200, NSU);
    wr(&d, ch(9, CR), CR_EN, NSU);
    d.pump(4);
    assert_eq!(rd(&d, ch(9, SR), NSU), SR_IDLEF | SR_DTEF);
    program(&d, 8, WORDS | TR1_SSEC, 8, 0x2_0000, 0x300, SP);
    wr(&d, ch(8, CR), CR_EN | (1 << 8), SP);
    d.pump(4);
    assert_eq!(bytes(&ram, 0x300, 8), [9; 8]);
    assert_eq!(rd(&d, SMISR, SP), 1 << 8, "the Secure status");
    assert_eq!(rd(&d, SMISR, NSP), 0);
    assert_eq!(rd(&d, MISR, NSP), 0, "not in the Non-secure one");
    // The lock holds SECx until reset.
    wr(&d, RCFGLOCKR, 1 << 8, SP);
    wr(&d, SECCFGR, 0, SP);
    assert_eq!(rd(&d, SECCFGR, SP), 1 << 8);
}

#[test]
fn channels_12_to_15_repeat_blocks_with_offsets() {
    let (d, _space, ram) = board(false);
    // A 2x2-word window out of a 4-word-wide picture: two blocks of 8
    // bytes, the source skipping 8 bytes between them.
    let src: Vec<u8> = (0u8..32).collect();
    fill(&ram, 0x100, &src);
    program(&d, 12, WORDS, 8, 0x100, 0x200, NSU);
    wr(&d, ch(12, BR1), 8 | (1 << BR1_BRC_SHIFT), NSU);
    wr(&d, ch(12, BR2), 8, NSU); // BRSAO = 8
    wr(&d, ch(12, CR), CR_EN, NSU);
    d.pump(10);
    let mut expect: Vec<u8> = (0u8..8).collect();
    expect.extend(16u8..24);
    assert_eq!(bytes(&ram, 0x200, 16), expect);
    assert_eq!(rd(&d, ch(12, SR), NSU) & SR_TCF, SR_TCF);
    // Channel 0 has no TR3.
    wr(&d, ch(0, TR3), u32::MAX, NSU);
    assert_eq!(rd(&d, ch(0, TR3), NSU), 0);
}

#[test]
fn the_interrupt_follows_the_enabled_flags() {
    let (d, _space, ram) = board(false);
    fill(&ram, 0x100, &[0; 4]);
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let wire = Wire::builder().source(id).build_shared();
    Device::connect(&d, "irq10", WireSource::new(Arc::clone(&wire), id)).unwrap();
    program(&d, 10, WORDS, 4, 0x100, 0x200, NSU);
    wr(&d, ch(10, CR), CR_EN | (1 << 8), NSU);
    d.pump(4);
    assert_eq!(wire.level_of(id), Some(Level::High));
    wr(&d, ch(10, FCR), SR_TCF, NSU);
    assert_eq!(wire.level_of(id), Some(Level::Low));
    assert!(Device::connect(&d, "irq16", WireSource::new(wire, id)).is_err());
}

#[test]
fn a_debug_read_moves_nothing_and_a_debug_write_is_refused() {
    let (d, _space, _) = board(false);
    let mut b = [0u8; 4];
    assert!(
        ops(&d)
            .write(ch(0, CR), &[1, 0, 0, 0], MemAttrs::DEBUG)
            .is_err()
    );
    ops(&d).read(ch(0, SR), &mut b, MemAttrs::DEBUG).unwrap();
    assert_eq!(u32::from_le_bytes(b), SR_IDLEF);
    let mut half = [0u8; 2];
    assert!(
        ops(&d).read(ch(0, SR), &mut half, NSU).is_err(),
        "words only"
    );
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let (saved, _space, ram) = board(true);
    fill(&ram, 0x100, &[7; 32]);
    wr(&saved, SECCFGR, 0b11, SP);
    program(&saved, 1, WORDS | TR1_DSEC, 32, 0x100, 0x200, SP);
    wr(&saved, ch(1, CR), CR_EN | (1 << 9), SP);
    saved.pump(3);
    let mut shape = MachineShape::new();
    shape.add_device("gpdma1", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape.clone());
    {
        let mut chunk = w.chunk("gpdma1", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes1 = w.to_vec().unwrap();
    let (restored, _space2, _) = board(true);
    let reader = StateReader::new(&bytes1).unwrap();
    let chunk = reader
        .load("gpdma1", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    let before: Vec<u32> = (0..REGISTER_BYTES / 4)
        .map(|i| rd(&saved, i * 4, MemAttrs::DEBUG))
        .collect();
    let after: Vec<u32> = (0..REGISTER_BYTES / 4)
        .map(|i| rd(&restored, i * 4, MemAttrs::DEBUG))
        .collect();
    assert_eq!(before, after);
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("gpdma1", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&restored, &mut chunk).unwrap();
    }
    assert_eq!(w.to_vec().unwrap(), bytes1, "an identical state hash");
}

#[test]
fn the_class_is_registrable_and_agrees_with_its_schema() {
    let mut reg = Registry::new();
    register(&mut reg).unwrap();
    assert!(register(&mut reg).is_err());
    assert!(reg.create(CLASS_NAME, &Props::new()).is_ok());
    let schema = schema();
    assert_eq!(
        schema.port_named("irq15").map(|p| p.dir),
        Some(PortDir::Out)
    );
    assert_eq!(
        schema.port_named("req127").map(|p| p.dir),
        Some(PortDir::In)
    );
    assert!(schema.port_named(gate::ENABLE_PIN).is_some());
    let (d, _space, _) = board(false);
    assert!(Device::is_runnable(&d));
    assert!(Device::run_idle(&d));
}

#[test]
fn a_linear_channel_runs_past_256_beats() {
    // Issue #242: the burst counters only exist on channels 12-15; a linear
    // channel that counted them overflowed a `u8` at its 256th beat.
    let (d, _space, ram) = board(false);
    let src: Vec<u8> = (0..1200u32).map(|i| (i * 7 + 3) as u8).collect();
    fill(&ram, 0x1000, &src);
    program(&d, 0, WORDS, 1200, 0x1000, 0x4000, NSU);
    wr(&d, ch(0, CR), CR_EN, NSU);
    assert_eq!(d.pump(1000), 300, "300 word beats");
    assert_eq!(bytes(&ram, 0x4000, 1200), src);
    assert_eq!(rd(&d, ch(0, SR), NSU) & SR_TCF, SR_TCF);
}
