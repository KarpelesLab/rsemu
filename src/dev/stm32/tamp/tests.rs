//! `st.tamp` driven through its registers and pins.

use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

const NS: MemAttrs = MemAttrs::DEFAULT;

fn secure() -> MemAttrs {
    MemAttrs::DEFAULT.with_secure(true).with_privileged(true)
}

fn non_secure() -> MemAttrs {
    MemAttrs::DEFAULT.with_secure(false).with_privileged(true)
}

fn unprivileged() -> MemAttrs {
    MemAttrs::DEFAULT.with_secure(true).with_privileged(false)
}

fn rd(t: &Tamp, offset: u64, attrs: MemAttrs) -> u32 {
    let mut b = [0u8; 4];
    t.shared.read(offset, &mut b, attrs).expect("a word read");
    u32::from_le_bytes(b)
}

fn wr(t: &Tamp, offset: u64, value: u32, attrs: MemAttrs) {
    t.shared
        .write(offset, &value.to_le_bytes(), attrs)
        .expect("a word write");
}

fn bkp(x: u64) -> u64 {
    BKP0R + 4 * x
}

fn save(t: &Tamp) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("tamp", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("tamp", CLASS.name, CLASS.version).unwrap();
        t.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn load(t: &Tamp, bytes: &[u8]) {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("tamp", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    t.load(&mut chunk.reader()).unwrap();
}

#[test]
fn the_reset_values_are_rm0456s() {
    let t = Tamp::build(false);
    for off in [
        CR1, CR2, CR3, FLTCR, ATCR2, SECCFGR, PRIVCFGR, IER, SR, COUNT1R,
    ] {
        assert_eq!(rd(&t, off, NS), 0, "{off:#x}");
    }
    assert_eq!(rd(&t, ATCR1, NS), 0x0007_0000, "§64.7.5");
    for x in 0..32 {
        assert_eq!(rd(&t, bkp(x), NS), 0);
    }
    let mut half = [0u8; 2];
    assert!(t.shared.read(CR1, &mut half, NS).is_err(), "words only");
    assert!(
        t.shared
            .write(bkp(0), &[1, 0, 0, 0], MemAttrs::DEBUG)
            .is_err(),
        "a debug write is refused"
    );
}

#[test]
fn backup_registers_survive_a_system_reset_and_not_a_backup_domain_one() {
    let t = Tamp::build(false);
    wr(&t, bkp(3), 0xcafe_f00d, NS);
    wr(&t, COUNT1R, 0, NS);
    t.reset(ResetKind::Warm);
    t.reset(ResetKind::Wake);
    assert_eq!(rd(&t, bkp(3), NS), 0xcafe_f00d, "a system reset keeps them");
    assert_eq!(rd(&t, COUNT1R, NS), 1);
    t.reset(ResetKind::Cold);
    assert_eq!(rd(&t, bkp(3), NS), 0, "power-on is a backup-domain reset");
    // And BDRST.
    wr(&t, bkp(3), 7, NS);
    let pin = t.sink(pin::BDRST, &[WireId::new(1)]).expect("bdrst");
    pin.sink.set_level(WireId::new(1), 0, Level::High);
    assert_eq!(rd(&t, bkp(3), NS), 0, "RCC_BDCR.BDRST");
}

#[test]
fn dbp_write_protects_the_block_once_wired() {
    let t = Tamp::build(false);
    wr(&t, bkp(0), 1, NS);
    assert_eq!(rd(&t, bkp(0), NS), 1, "an unwired dbp leaves it writable");
    let pin = t.sink(pin::DBP, &[WireId::new(2)]).expect("dbp");
    wr(&t, bkp(0), 2, NS);
    assert_eq!(rd(&t, bkp(0), NS), 1, "DBP low after reset: protected");
    pin.sink.set_level(WireId::new(2), 0, Level::High);
    wr(&t, bkp(0), 3, NS);
    assert_eq!(rd(&t, bkp(0), NS), 3, "PWR_DBPR.DBP set");
}

#[test]
fn a_confirmed_edge_tamper_erases_and_interrupts() {
    let t = Tamp::build(false);
    for x in 0..32 {
        wr(&t, bkp(x), 0x100 + x as u32, NS);
    }
    wr(&t, SECCFGR, SECCFGR_BHKLOCK, NS);
    let erasures = t.secrets().erasures();
    wr(&t, IER, 1, NS);
    wr(&t, CR1, 1, NS);
    t.set_input(0, false);
    assert_eq!(rd(&t, SR, NS), 0, "no edge yet");
    t.set_input(0, true);
    assert_eq!(rd(&t, SR, NS), 1, "TAMP1F on the rising edge (TRG = 0)");
    assert!(t.irq_asserted());
    assert_eq!(rd(&t, MISR, NS), 1);
    assert_eq!(
        t.backup(20),
        0,
        "confirmed: the backup registers are erased"
    );
    assert_eq!(
        rd(&t, SECCFGR, NS) & SECCFGR_BHKLOCK,
        0,
        "and BHKLOCK with them"
    );
    assert_eq!(
        t.secrets().erasures(),
        erasures + 1,
        "and the device secrets"
    );
    wr(&t, SCR, 1, NS);
    assert_eq!(rd(&t, SR, NS), 0);
    assert!(!t.irq_asserted());
    // A falling edge with TRG = 0 is not a detection.
    t.set_input(0, false);
    assert_eq!(rd(&t, SR, NS), 0);
}

#[test]
fn a_potential_tamper_blocks_without_erasing() {
    let t = Tamp::build(false);
    wr(&t, bkp(5), 0x5555, NS);
    // TAMP2NOER and TAMP2TRG: potential mode, falling edge.
    wr(&t, CR2, (1 << 1) | (1 << 25), NS);
    t.set_input(1, true);
    wr(&t, CR1, 1 << 1, NS);
    t.set_input(1, false);
    assert_eq!(rd(&t, SR, NS), 1 << 1, "TAMP2F");
    assert_eq!(t.backup(5), 0x5555, "nothing erased");
    assert_eq!(
        rd(&t, bkp(5), NS),
        0,
        "but every backup register reads zero"
    );
    wr(&t, bkp(5), 1, NS);
    assert_eq!(t.backup(5), 0x5555, "and drops writes");
    assert_eq!(t.secrets().bhk(), None, "and the BHK bus is blocked");
    wr(&t, SCR, 1 << 1, NS);
    assert_eq!(rd(&t, bkp(5), NS), 0x5555, "until the flag is cleared");
    // BKBLOCK does the same by software, and BKERASE erases.
    wr(&t, CR2, CR2_BKBLOCK, NS);
    assert_eq!(rd(&t, bkp(5), NS), 0);
    wr(&t, CR2, CR2_BKERASE, NS);
    assert_eq!(rd(&t, CR2, NS) & CR2_BKERASE, 0, "BKERASE reads zero");
    assert_eq!(t.backup(5), 0, "BKERASE");
}

#[test]
fn a_masked_tamper_neither_flags_nor_erases() {
    let t = Tamp::build(false);
    wr(&t, bkp(0), 9, NS);
    wr(&t, CR2, 1 << 16, NS); // TAMP1MSK
    wr(&t, CR1, 1, NS);
    t.set_input(0, true);
    assert_eq!(rd(&t, SR, NS), 0);
    assert_eq!(rd(&t, bkp(0), NS), 9);
}

#[test]
fn level_detection_sees_an_input_already_there() {
    let t = Tamp::build(false);
    wr(&t, bkp(0), 9, NS);
    wr(&t, FLTCR, 1 << 3, NS); // TAMPFLT = 01: level, two samples
    // TRG = 0: "staying low triggers". The input is low.
    wr(&t, CR2, 1 << 2, NS); // TAMP3NOER: potential, so nothing is erased
    wr(&t, CR1, 1 << 2, NS);
    assert_eq!(rd(&t, SR, NS), 1 << 2, "enabled at its active level");
    assert_eq!(t.backup(0), 9);
}

#[test]
fn bhklock_hides_the_key_from_software_and_hands_it_to_saes() {
    let t = Tamp::build(false);
    for x in 0..8 {
        wr(&t, bkp(x), 0x1000 + x as u32, NS);
    }
    wr(&t, bkp(8), 0x8888, NS);
    wr(&t, SECCFGR, SECCFGR_BHKLOCK, NS);
    wr(&t, SECCFGR, 0, NS);
    assert_ne!(rd(&t, SECCFGR, NS) & SECCFGR_BHKLOCK, 0, "set-only");
    assert_eq!(rd(&t, bkp(0), NS), 0, "read as 0");
    wr(&t, bkp(0), 0, NS);
    assert_eq!(t.backup(0), 0x1000, "and write ignored");
    assert_eq!(rd(&t, bkp(8), NS), 0x8888, "BKP8R is not part of the key");
    assert_eq!(
        t.secrets().bhk(),
        Some(core::array::from_fn(|i| 0x1000 + i as u32))
    );
    assert_eq!(
        rd(&t, bkp(0), MemAttrs::DEBUG),
        0x1000,
        "a debugger sees what is stored"
    );
}

#[test]
fn the_monotonic_counter_counts_writes_and_freezes() {
    let t = Tamp::build(false);
    for _ in 0..3 {
        wr(&t, COUNT1R, 0xdead_beef, NS);
    }
    assert_eq!(
        rd(&t, COUNT1R, NS),
        3,
        "a write increments, whatever it carries"
    );
    t.shared.state.lock().count1 = u32::MAX - 1;
    wr(&t, CR1, ITAMP8, NS);
    wr(&t, COUNT1R, 0, NS);
    assert_eq!(rd(&t, COUNT1R, NS), u32::MAX);
    assert_eq!(rd(&t, SR, NS), 0, "reaching the maximum is not an overflow");
    wr(&t, COUNT1R, 0, NS);
    assert_eq!(rd(&t, COUNT1R, NS), u32::MAX, "it does not roll over");
    assert_eq!(rd(&t, SR, NS), ITAMP8, "ITAMP8F: the counter overflowed");
}

#[test]
fn trustzone_zones_and_the_secure_configuration() {
    let t = Tamp::build(true);
    for x in 0..12 {
        wr(&t, bkp(x), 0x10 + x as u32, secure());
    }
    // Zone 1 is BKP0-3, zone 2 BKP4-7, zone 3 the rest.
    wr(&t, SECCFGR, 4 | (8 << 16), non_secure());
    assert_eq!(rd(&t, SECCFGR, secure()), 0, "SECCFGR takes Secure writes");
    wr(&t, SECCFGR, 4 | (8 << 16), secure());
    assert_eq!(rd(&t, bkp(0), non_secure()), 0, "zone 1: Secure reads only");
    assert_eq!(rd(&t, bkp(0), secure()), 0x10);
    wr(&t, bkp(0), 0, non_secure());
    wr(&t, bkp(5), 0, non_secure());
    assert_eq!(t.backup(0), 0x10, "zone 1: Secure writes only");
    assert_eq!(rd(&t, bkp(5), non_secure()), 0x15, "zone 2: anyone reads");
    assert_eq!(t.backup(5), 0x15, "zone 2: Secure writes only");
    wr(&t, bkp(9), 0x99, non_secure());
    assert_eq!(rd(&t, bkp(9), non_secure()), 0x99, "zone 3: anyone's");
    // BKPRWPRIV: zone 1 privileged only.
    wr(&t, PRIVCFGR, PRIVCFGR_BKPRWPRIV, non_secure());
    assert_eq!(rd(&t, PRIVCFGR, secure()), 0, "BKPRWPRIV is Secure-only");
    wr(&t, PRIVCFGR, PRIVCFGR_BKPRWPRIV, secure());
    assert_eq!(rd(&t, bkp(1), unprivileged()), 0);
    assert_eq!(rd(&t, bkp(1), secure()), 0x11);
    // TAMPSEC: the configuration is the Secure world's.
    wr(&t, SECCFGR, SECCFGR_TAMPSEC | 4 | (8 << 16), secure());
    wr(&t, IER, 1, non_secure());
    assert_eq!(rd(&t, IER, secure()), 0, "a Non-secure write is dropped");
    wr(&t, IER, 1, secure());
    wr(&t, CR1, 1, secure());
    assert_eq!(
        rd(&t, CR1, non_secure()),
        0,
        "and a Non-secure read reads zero"
    );
    t.set_input(0, true);
    assert_eq!(rd(&t, MISR, non_secure()), 0, "TAMPSEC: not in MISR");
    assert_eq!(rd(&t, SMISR, secure()), 1, "but in SMISR");
    assert!(t.irq_asserted());
    // CNT1SEC.
    wr(&t, SECCFGR, SECCFGR_CNT1SEC, secure());
    wr(&t, COUNT1R, 0, non_secure());
    assert_eq!(
        rd(&t, COUNT1R, secure()),
        0,
        "a Non-secure write does not count"
    );
    wr(&t, COUNT1R, 0, secure());
    assert_eq!(rd(&t, COUNT1R, non_secure()), 0, "nor read");
    assert_eq!(rd(&t, COUNT1R, secure()), 1);
}

#[test]
fn without_tzen_every_access_is_taken_as_secure() {
    let t = Tamp::build(false);
    wr(&t, SECCFGR, 4, non_secure());
    assert_eq!(rd(&t, SECCFGR, non_secure()), 4);
    wr(&t, bkp(0), 0x42, non_secure());
    assert_eq!(rd(&t, bkp(0), non_secure()), 0x42, "no zones with TZEN = 0");
    // Privilege still counts.
    wr(
        &t,
        PRIVCFGR,
        PRIVCFGR_TAMPPRIV,
        MemAttrs::DEFAULT.with_privileged(false),
    );
    assert_eq!(rd(&t, PRIVCFGR, NS), 0, "PRIVCFGR takes privileged writes");
}

#[test]
fn a_snapshot_round_trips_with_an_identical_hash() {
    let t = Tamp::build(true);
    wr(&t, bkp(7), 0x77, secure());
    wr(&t, SECCFGR, SECCFGR_TAMPSEC | 2 | SECCFGR_BHKLOCK, secure());
    wr(&t, CR2, (1 << 1) | (1 << 25), secure());
    wr(&t, CR1, 3, secure());
    wr(&t, COUNT1R, 0, secure());
    t.set_input(1, true);
    t.set_input(1, false);
    let bytes = save(&t);
    let other = Tamp::build(true);
    load(&other, &bytes);
    assert_eq!(save(&other), bytes, "an identical state hash");
    assert_eq!(other.status(), 1 << 1);
    assert_eq!(other.backup(7), 0x77);
    assert_eq!(
        other.secrets().bhk(),
        None,
        "the restored flag still blocks"
    );
    // No spurious edge when a driver re-announces the level it had.
    other.set_input(1, false);
    assert_eq!(other.status(), 1 << 1);
}
