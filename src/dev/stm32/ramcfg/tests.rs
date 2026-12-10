use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn peek(d: &Ramcfg, offset: u64) -> u32 {
    let mut word = [0u8; 4];
    d.regs.read(offset, &mut word, MemAttrs::DEFAULT).unwrap();
    u32::from_le_bytes(word)
}

fn poke(d: &Ramcfg, offset: u64, value: u32) {
    d.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

const BKPRAM: u64 = 4 * SET_BYTES;

#[test]
fn every_set_reads_back_its_storage() {
    let d = Ramcfg::default();
    for set in 0..SETS as u64 {
        let base = set * SET_BYTES;
        poke(&d, base + CR, CR_ALE | (3 << 16) | 0x8000_0000);
        poke(&d, base + IER, 0xffff_ffff);
        poke(&d, base + WPR1, 0x1234_5678 + set as u32);
        poke(&d, base + WPR2, 0x8765_4321);
        assert_eq!(peek(&d, base + CR), CR_ALE | (3 << 16), "set {set}");
        assert_eq!(peek(&d, base + IER), IER_MASK);
        assert_eq!(peek(&d, base + WPR1), 0x1234_5678 + set as u32);
        assert_eq!(peek(&d, base + WPR2), 0x8765_4321);
        assert_eq!(peek(&d, base + ISR), 0);
    }
}

#[test]
fn ecce_needs_its_key_and_stays_set() {
    let d = Ramcfg::default();
    poke(&d, SET_BYTES + CR, CR_ECCE);
    assert_eq!(peek(&d, SET_BYTES + CR), 0, "no key");
    poke(&d, SET_BYTES + ECCKEY, 0xca);
    poke(&d, SET_BYTES + ECCKEY, 0x00);
    poke(&d, SET_BYTES + CR, CR_ECCE);
    assert_eq!(peek(&d, SET_BYTES + CR), 0, "a broken sequence");
    poke(&d, SET_BYTES + ECCKEY, 0xca);
    poke(&d, SET_BYTES + ECCKEY, 0x53);
    poke(&d, SET_BYTES + CR, CR_ECCE);
    assert_eq!(peek(&d, SET_BYTES + CR), CR_ECCE);
    poke(&d, SET_BYTES + CR, 0);
    assert_eq!(
        peek(&d, SET_BYTES + CR),
        CR_ECCE,
        "software does not clear it"
    );
    Device::reset(&d, ResetKind::Cold);
    assert_eq!(peek(&d, SET_BYTES + CR), 0);
}

#[test]
fn an_erase_with_the_key_zeroes_the_linked_sram_and_one_without_does_not() {
    let d = Ramcfg::default();
    let ram = Arc::new(RamStore::new(0x800));
    ram.fill(0, 0x800, 0xa5).unwrap();
    d.attach_ram(4, Arc::clone(&ram));
    poke(&d, BKPRAM + CR, CR_SRAMER);
    assert_eq!(ram.read_u8(0x7ff).unwrap(), 0xa5, "no key, no erase");
    poke(&d, BKPRAM + ERKEYR, 0xca);
    poke(&d, BKPRAM + ERKEYR, 0x53);
    poke(&d, BKPRAM + CR, CR_SRAMER);
    assert_eq!(ram.read_u8(0).unwrap(), 0);
    assert_eq!(ram.read_u8(0x7ff).unwrap(), 0);
    assert_eq!(peek(&d, BKPRAM + ISR), 0, "SRAMBUSY: already done");
    assert_eq!(peek(&d, BKPRAM + CR), 0, "SRAMER: cleared by hardware");
    ram.fill(0, 0x800, 0xa5).unwrap();
    poke(&d, BKPRAM + CR, CR_SRAMER);
    assert_eq!(ram.read_u8(0).unwrap(), 0xa5, "the key closed behind it");
}

#[test]
fn an_ungated_block_reads_zero_and_drops_writes() {
    let d = Ramcfg::default();
    d.regs.gate.set_enable(false);
    poke(&d, WPR1, 1);
    d.regs.gate.set_enable(true);
    assert_eq!(peek(&d, WPR1), 0);
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let saved = Ramcfg::default();
    poke(&saved, SET_BYTES + ECCKEY, 0xca);
    poke(&saved, SET_BYTES + ECCKEY, 0x53);
    poke(&saved, SET_BYTES + CR, CR_ECCE | CR_ALE);
    poke(&saved, 6 * SET_BYTES + WPR2, 0xdead_beef);
    poke(&saved, BKPRAM + ERKEYR, 0xca);

    let mut shape = MachineShape::new();
    shape.add_device("ramcfg", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("ramcfg", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = Ramcfg::default();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("ramcfg", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    let sets = |d: &Ramcfg| *d.regs.sets.lock();
    assert_eq!(sets(&restored), sets(&saved));
}
