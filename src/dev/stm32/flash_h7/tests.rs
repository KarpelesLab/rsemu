use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn flash() -> FlashH7 {
    FlashH7::with_config(2 * 1024 * 1024, true, [8, 64, 512]).unwrap()
}

fn tick(f: &FlashH7, n: u64) {
    let now = Device::current_tick(f);
    Device::advance_to(f, now + n);
}

fn unlock(f: &FlashH7, bank: u64) {
    f.poke(KEYR + bank * BANK2, KEY1);
    f.poke(KEYR + bank * BANK2, KEY2);
}

fn program_word(f: &FlashH7, at: u64, fill: u32) {
    for k in 0..8 {
        f.store(at + k * 4, &fill.to_le_bytes()).unwrap();
    }
}

#[test]
fn the_reset_values_are_rm0433s() {
    let f = flash();
    assert_eq!(f.peek(ACR), 0x37);
    assert_eq!(f.peek(CR), CR_RESET);
    assert_eq!(f.peek(CR + BANK2), CR_RESET);
    assert_eq!(f.peek(OPTCR), OPTCR_OPTLOCK);
    assert_eq!(f.peek(OPTSR_CUR), OPTSR_FACTORY);
    assert_eq!(f.peek(BOOT_CUR), BOOT_FACTORY);
    assert_eq!(f.peek(WPSN_CUR + BANK2), 0xff);
    // ACR is visible at both offsets.
    assert_eq!(f.peek(BANK2), 0x37);
    assert!(f.contents().iter().all(|b| *b == 0xff));
}

#[test]
fn a_flash_word_programs_when_the_buffer_fills() {
    let f = flash();
    unlock(&f, 0);
    assert_eq!(f.peek(CR) & CR_LOCK, 0);
    f.poke(CR, CR_PG | (0b11 << 4));
    for k in 0..7u64 {
        f.store(0x40 + k * 4, &0x1234_5678u32.to_le_bytes())
            .unwrap();
        assert_eq!(f.peek(SR) & SR_WBNE, SR_WBNE);
    }
    f.store(0x40 + 28, &0xaabb_ccddu32.to_le_bytes()).unwrap();
    assert_eq!(f.peek(SR) & (SR_QW | SR_BSY | SR_WBNE), SR_QW | SR_BSY);
    assert_eq!(f.contents()[0x40], 0xff, "not before the program finishes");
    tick(&f, 8);
    assert_eq!(f.peek(SR) & (SR_QW | SR_BSY | SR_EOP), SR_EOP);
    assert_eq!(&f.contents()[0x40..0x44], &[0x78, 0x56, 0x34, 0x12]);
    assert_eq!(&f.contents()[0x5c..0x60], &[0xdd, 0xcc, 0xbb, 0xaa]);
    f.poke(CCR, SR_EOP);
    assert_eq!(f.peek(SR) & SR_EOP, 0);
}

#[test]
fn a_store_without_pg_is_a_sequence_error_and_writes_nothing() {
    let f = flash();
    f.store(0, &[0]).unwrap();
    assert_eq!(f.peek(SR) & SR_PGSERR, SR_PGSERR);
    unlock(&f, 0);
    f.poke(CR, CR_PG);
    // PGSERR blocks new programs until cleared.
    program_word(&f, 0, 0);
    assert_eq!(f.peek(SR) & (SR_QW | SR_WBNE), 0);
    f.poke(CCR, SR_PGSERR);
    program_word(&f, 0, 0);
    tick(&f, 8);
    assert_eq!(f.contents()[0], 0);
}

#[test]
fn force_write_fills_the_rest_with_ones_and_errors_are_flagged() {
    let f = flash();
    unlock(&f, 1);
    let bank2 = f.size() / 2;
    f.poke(CR + BANK2, CR_PG);
    f.store(bank2 + 0x20, &[0x11]).unwrap();
    f.store(bank2 + 0x20, &[0x22]).unwrap();
    assert_eq!(f.peek(SR + BANK2) & SR_STRBERR, SR_STRBERR);
    // A different flash word before this one is full.
    f.store(bank2 + 0x40, &[0x33]).unwrap();
    assert_eq!(f.peek(SR + BANK2) & (SR_INCERR | SR_WBNE), SR_INCERR);
    f.poke(CCR + BANK2, SR_INCERR | SR_STRBERR);
    f.store(bank2 + 0x20, &[0x22]).unwrap();
    f.poke(CR + BANK2, CR_PG | CR_FW);
    tick(&f, 8);
    let c = f.contents();
    assert_eq!(c[(bank2 + 0x20) as usize], 0x22);
    assert!(
        c[(bank2 + 0x21) as usize..(bank2 + 0x40) as usize]
            .iter()
            .all(|b| *b == 0xff)
    );
    // Bank 1 is still locked.
    assert_eq!(f.peek(CR) & CR_LOCK, CR_LOCK);
}

#[test]
fn a_sector_erase_takes_time_and_respects_write_protection() {
    let f = flash();
    unlock(&f, 0);
    f.poke(CR, CR_PG);
    program_word(&f, SECTOR, 0);
    program_word(&f, 2 * SECTOR, 0);
    tick(&f, 16);
    assert_eq!(f.contents()[SECTOR as usize], 0);
    f.poke(CR, CR_SER | (1 << 8) | CR_START);
    assert_eq!(f.peek(SR) & SR_BSY, SR_BSY);
    tick(&f, 64);
    assert_eq!(f.peek(SR) & SR_BSY, 0);
    assert_eq!(f.contents()[SECTOR as usize], 0xff);
    assert_eq!(f.contents()[2 * SECTOR as usize], 0);
    // Write-protect sector 2 through the option bytes.
    f.poke(OPTKEYR, OPTKEY1);
    f.poke(OPTKEYR, OPTKEY2);
    assert_eq!(f.peek(OPTCR) & OPTCR_OPTLOCK, 0);
    f.poke(WPSN_PRG, 0xff & !(1 << 2));
    f.poke(OPTCR, OPTCR_OPTSTART);
    assert_eq!(f.peek(WPSN_CUR), 0xfb);
    f.poke(CR, CR_SER | (2 << 8) | CR_START);
    assert_eq!(f.peek(SR) & (SR_WRPERR | SR_BSY), SR_WRPERR);
    assert_eq!(f.contents()[2 * SECTOR as usize], 0);
    // The option bytes survive a reset; the unlock does not.
    Device::reset(&f, ResetKind::Warm);
    assert_eq!(f.peek(WPSN_CUR), 0xfb);
    assert_eq!(f.peek(CR) & CR_LOCK, CR_LOCK);
}

#[test]
fn a_wrong_key_locks_until_reset() {
    let f = flash();
    f.poke(KEYR, 0xdead_beef);
    unlock(&f, 0);
    assert_eq!(f.peek(CR) & CR_LOCK, CR_LOCK);
    Device::reset(&f, ResetKind::Warm);
    unlock(&f, 0);
    assert_eq!(f.peek(CR) & CR_LOCK, 0);
    // A second unlock of an unlocked register fuses it too.
    unlock(&f, 0);
    f.poke(CR, CR_LOCK);
    unlock(&f, 0);
    assert_eq!(f.peek(CR) & CR_LOCK, CR_LOCK);
}

#[test]
fn a_word_programmed_twice_reads_as_a_double_ecc_error() {
    let f = flash();
    unlock(&f, 0);
    f.poke(CR, CR_PG);
    program_word(&f, 0x100, 0xffff_0000);
    tick(&f, 8);
    let mut b = [0u8; 4];
    f.load(0x100, &mut b).unwrap();
    program_word(&f, 0x100, 0x0000_ffff);
    tick(&f, 8);
    assert_eq!(f.load(0x104, &mut b), Err(BusError::BadAccess));
    assert_eq!(f.peek(SR) & SR_DBECCERR, SR_DBECCERR);
    assert_eq!(f.peek(ECC_FA), 0x100 / 32);
    f.poke(CCR, SR_DBECCERR);
    assert_eq!(f.peek(ECC_FA), 0);
    // A neighbouring word is fine, and an erase heals the sector.
    f.load(0x120, &mut b).unwrap();
    f.poke(CR, CR_SER | CR_START);
    tick(&f, 64);
    f.load(0x100, &mut b).unwrap();
    assert_eq!(b, [0xff; 4]);
}

#[test]
fn a_mass_erase_clears_both_banks() {
    let f = flash();
    f.load_image(0, &[0u8; 64]).unwrap();
    f.load_image(f.size() / 2, &[0u8; 64]).unwrap();
    f.poke(OPTKEYR, OPTKEY1);
    f.poke(OPTKEYR, OPTKEY2);
    f.poke(OPTCR, OPTCR_MER);
    assert_eq!(f.peek(SR) & SR_BSY, SR_BSY);
    assert_eq!(f.peek(SR + BANK2) & SR_BSY, SR_BSY);
    tick(&f, 512);
    assert!(f.contents().iter().all(|b| *b == 0xff));
}

#[test]
fn the_state_round_trips() {
    let f = flash();
    unlock(&f, 0);
    f.poke(CR, CR_PG);
    program_word(&f, 0, 0x0102_0304);
    f.store(0x20, &[7]).unwrap();
    f.poke(ACR, 0x24);
    let save = |d: &FlashH7| {
        let mut shape = MachineShape::new();
        shape.add_device("f", CLASS.name).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut c = w.chunk("f", CLASS.name, CLASS.version).unwrap();
            Device::save(d, &mut c).unwrap();
        }
        w.to_vec().unwrap()
    };
    let bytes = save(&f);
    let g = flash();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("f", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    Device::load(&g, &mut chunk.reader()).unwrap();
    assert_eq!(save(&g), bytes);
    assert_eq!(g.peek(SR) & (SR_QW | SR_WBNE), SR_QW | SR_WBNE);
    tick(&g, 8);
    assert_eq!(&g.contents()[0..4], &[4, 3, 2, 1]);
    assert_eq!(g.latency(), 4);
}

#[test]
fn a_size_that_is_not_two_banks_of_sectors_is_refused() {
    assert!(FlashH7::with_config(3 * SECTOR, false, [1, 1, 1]).is_err());
    assert!(FlashH7::with_config(18 * SECTOR, false, [1, 1, 1]).is_err());
    assert!(FlashH7::with_config(2 * SECTOR, false, [1, 1, 1]).is_ok());
}
fn dual(boot_cm4: bool) -> FlashH7 {
    FlashH7::dual_core(2 * 1024 * 1024, false, [8, 64, 512], boot_cm4).unwrap()
}

fn unlock_options(f: &FlashH7) {
    f.poke(OPTKEYR, OPTKEY1);
    f.poke(OPTKEYR, OPTKEY2);
}

#[test]
fn a_dual_core_part_has_rm0399s_factory_options_and_the_m4s_boot_address() {
    let f = dual(true);
    assert_eq!(
        f.peek(OPTSR_CUR),
        0x03c6_aaf0,
        "BCM4, BCM7 and the D2 options set"
    );
    assert_eq!(f.peek(BOOT_CUR), BOOT_FACTORY, "BOOT_CM7_ADD0 = 0x0800");
    assert_eq!(f.peek(BOOT4_CUR), 0x1000_0810, "BOOT_CM4_ADD0 = 0x0810");
    assert_eq!(f.peek(BOOT4_PRG), 0x1000_0810);
    // The M4 held: BCM4 clear, the rest as the factory leaves it.
    assert_eq!(dual(false).peek(OPTSR_CUR), 0x0386_aaf0);
    // A single-core part has no BOOT4.
    let single = flash();
    assert_eq!(single.peek(BOOT4_CUR), 0);
    single.poke(BOOT4_PRG, 0x1234_5678);
    assert_eq!(single.peek(BOOT4_PRG), 0);
}

#[test]
fn a_dual_core_part_programs_bcm4_and_boot4_and_keeps_them_over_a_reset() {
    let f = dual(true);
    unlock_options(&f);
    f.poke(OPTSR_PRG, f.peek(OPTSR_CUR) & !OPTSR_BCM4);
    f.poke(BOOT4_PRG, 0x1000_0820);
    assert_eq!(f.peek(BOOT4_CUR), 0x1000_0810, "not before OPTSTART");
    f.poke(OPTCR, OPTCR_OPTSTART);
    assert_eq!(f.peek(OPTSR_CUR) & OPTSR_BCM4, 0);
    assert_eq!(f.peek(BOOT4_CUR), 0x1000_0820);
    Device::reset(&f, ResetKind::Cold);
    assert_eq!(f.peek(OPTSR_CUR) & OPTSR_BCM4, 0, "option bytes are flash");
    assert_eq!(f.peek(BOOT4_CUR), 0x1000_0820);
    assert_eq!(f.peek(BOOT4_PRG), 0x1000_0820);
    // On a single-core part the same bit is reserved and does not take.
    let single = flash();
    unlock_options(&single);
    single.poke(OPTSR_PRG, single.peek(OPTSR_CUR) | OPTSR_BCM4);
    single.poke(OPTCR, OPTCR_OPTSTART);
    assert_eq!(single.peek(OPTSR_CUR) & OPTSR_BCM4, 0);
}

#[test]
fn a_dual_core_snapshot_round_trips_its_boot4() {
    let saved = dual(false);
    unlock_options(&saved);
    saved.poke(BOOT4_PRG, 0x1000_0830);
    saved.poke(OPTCR, OPTCR_OPTSTART);
    let mut shape = MachineShape::new();
    shape.add_device("flash", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("flash", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = dual(true);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("flash", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    let held = saved.shared.state.lock().clone();
    assert_eq!(held, *restored.shared.state.lock());
    assert_eq!(restored.peek(BOOT4_CUR), 0x1000_0830);
    assert_eq!(restored.peek(OPTSR_CUR) & OPTSR_BCM4, 0);
}

#[test]
fn boot_cm4_needs_two_cores() {
    use crate::core::props::Value;
    let base = || Props::new().with("size", Value::from(2u64 * 1024 * 1024));
    assert!(FlashH7::new(&base().with("boot-cm4", Value::from(false))).is_err());
    assert!(FlashH7::new(&base().with("cores", Value::from(3u64))).is_err());
    let f = FlashH7::new(
        &base()
            .with("cores", Value::from(2u64))
            .with("boot-cm4", Value::from(false)),
    )
    .unwrap();
    assert_eq!(f.peek(OPTSR_CUR) & OPTSR_BCM4, 0);
}

/// `dev`'s snapshot chunk body, as this build writes it.
fn mig_body(dev: &dyn Device) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("d", dev.class().name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("d", dev.class().name, dev.class().version).unwrap();
        dev.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load(
            "d",
            dev.class().name,
            dev.class().version,
            &Migrations::new(),
        )
        .unwrap();
    let mut r = chunk.reader();
    r.take(r.remaining()).unwrap().to_vec()
}

/// `body` as a chunk of `version`, loaded into `into` through the shipped
/// migration table — the route `Machine::load` takes.
fn mig_load(into: &dyn Device, version: u32, body: &[u8]) {
    let mut shape = MachineShape::new();
    shape.add_device("d", into.class().name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("d", into.class().name, version).unwrap();
        chunk.write_all(body).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let table = {
        let mut m = crate::core::state::Migrations::new();
        crate::dev::stm32::flash_h7::migrations(&mut m).expect("the component's migrations");
        m
    };
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("d", into.class().name, into.class().version, &table)
        .unwrap();
    into.load(&mut chunk.reader()).unwrap();
}

#[test]
fn a_v1_snapshot_of_a_single_core_part_loads() {
    let saved = flash();
    unlock(&saved, 0);
    saved.poke(CR, CR_PG | (0b11 << 4));
    program_word(&saved, 0x40, 0x1234_5678);
    tick(&saved, 8);
    let v2 = mig_body(&saved);
    // v1: the same, without BOOT4_CUR/PRG after the six option words.
    let at = 8 + saved.contents().len() + 6 * 4;
    let mut v1 = v2[..at].to_vec();
    v1.extend_from_slice(&v2[at + 8..]);
    let restored = flash();
    mig_load(&restored, 1, &v1);
    let held = saved.shared.state.lock().clone();
    assert_eq!(held, *restored.shared.state.lock());
    assert_eq!(restored.contents(), saved.contents());
    assert_eq!(mig_body(&restored), v2, "and it saves as v2");
}
