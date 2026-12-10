//! `st.flash`, register by register and sector by sector.
//!
//! As in [`pwr`](super::super::pwr), the device is lazily advanced and the
//! tests drive [`Device::advance_to`] themselves rather than standing a
//! scheduler up.

use super::*;

use crate::core::props::Value;
use crate::core::space::{AddressSpace, FlatEntry, UnassignedPolicy};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::{Wire, WireIdAllocator, WireSink};

/// A 1 MiB F407, the part `machines/stm32f407.machine` models.
const F4_SIZE: u64 = 1024 * 1024;
/// A 1 MiB dual-bank L476, which is what makes `BKER` mean anything.
const L4_SIZE: u64 = 1024 * 1024;

fn build(variant: Variant, size: u64, optr: Option<u64>) -> Flash {
    let mut props = Props::new()
        .with("variant", Value::Str(String::from(variant.as_str())))
        .with("size", Value::Uint(size));
    if let Some(optr) = optr {
        props = props.with("optr", Value::Uint(optr));
    }
    Flash::new(&props).expect("a flash")
}

fn f4() -> Flash {
    build(Variant::F4, F4_SIZE, None)
}

/// An L4 with `OPTR.DUALBANK` set, so bank 2 exists and `BKER` selects it.
fn l4() -> Flash {
    build(Variant::L4, L4_SIZE, Some(0xffef_f8aa | (1 << 21)))
}

fn tick(flash: &Flash, ticks: u64) {
    let now = Device::current_tick(flash);
    Device::advance_to(flash, now + ticks);
}

/// Run whatever is pending to completion.
fn settle(flash: &Flash) {
    tick(flash, DEFAULT_MASS_ERASE_TIME + 1);
}

/// The unlock sequence, as firmware writes it.
fn unlock(flash: &Flash) {
    let keyr = match flash.variant() {
        Variant::F4 => F4_KEYR,
        Variant::U5 => U5_NSKEYR,
        Variant::L4 | Variant::L4Plus | Variant::Wb | Variant::C0 => L4_KEYR,
    };
    flash.poke(keyr, KEY1).expect("KEY1");
    flash.poke(keyr, KEY2).expect("KEY2");
}

/// The option unlock sequence.
fn opt_unlock(flash: &Flash) {
    let reg = match flash.variant() {
        Variant::F4 => F4_OPTKEYR,
        Variant::U5 => U5_OPTKEYR,
        Variant::L4 | Variant::L4Plus | Variant::Wb | Variant::C0 => L4_OPTKEYR,
    };
    flash.poke(reg, OPTKEY1).expect("OPTKEY1");
    flash.poke(reg, OPTKEY2).expect("OPTKEY2");
}

fn sr(flash: &Flash) -> u32 {
    flash.peek(flash.shared.sr_offset())
}

fn clear_sr(flash: &Flash) {
    let offset = flash.shared.sr_offset();
    flash.poke(offset, 0xffff_ffff).expect("a status clear");
}

fn cr(flash: &Flash) -> u64 {
    flash.shared.cr_offset()
}

/// A word out of the array, straight off the store — never through the
/// controller, so a test can read what a fetch would see.
fn word(flash: &Flash, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    flash
        .shared
        .array
        .read_at(offset, &mut buf)
        .expect("a read");
    u32::from_le_bytes(buf)
}

/// A level probe, for the `irq` and `reset` outputs.
#[derive(Debug, Default)]
struct Probe {
    high: crate::core::sync::AtomicU32,
    edges: crate::core::sync::AtomicU32,
}

impl Probe {
    fn is_high(&self) -> bool {
        self.high.load(Ordering::Relaxed) != 0
    }

    fn rising_edges(&self) -> u32 {
        self.edges.load(Ordering::Relaxed)
    }
}

impl WireSink for Probe {
    fn set_level(&self, _src: crate::core::wire::WireId, _line: u32, level: Level) {
        if level.is_high() {
            self.edges.fetch_add(1, Ordering::Relaxed);
        }
        self.high
            .store(u32::from(level.is_high()), Ordering::Relaxed);
    }
}

/// Wire `port` of `flash` to a fresh probe.
fn probe(flash: &Flash, port: &str) -> Arc<Probe> {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let sink = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&sink) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(flash, port, WireSource::new(wire, id)).expect("a connection");
    sink
}

// ---------------------------------------------------------------------------
// Geometry — RM0090 Table 5 is the detail most often got wrong
// ---------------------------------------------------------------------------

#[test]
fn the_f4_sector_map_has_four_small_sectors_one_medium_and_the_rest_large() {
    // RM0090 Table 5, "Flash module organization" for a 1 MiB part.
    let expect: [(u64, u64); 12] = [
        (0x0_0000, 16 * 1024),
        (0x0_4000, 16 * 1024),
        (0x0_8000, 16 * 1024),
        (0x0_c000, 16 * 1024),
        (0x1_0000, 64 * 1024),
        (0x2_0000, 128 * 1024),
        (0x4_0000, 128 * 1024),
        (0x6_0000, 128 * 1024),
        (0x8_0000, 128 * 1024),
        (0xa_0000, 128 * 1024),
        (0xc_0000, 128 * 1024),
        (0xe_0000, 128 * 1024),
    ];
    for (snb, want) in expect.iter().enumerate() {
        assert_eq!(
            f4_sector(F4_SIZE, BANK, snb as u32),
            Some(*want),
            "sector {snb} of a 1 MiB F4"
        );
    }
    // The sectors tile the part exactly and there is no sector 12 on 1 MiB.
    assert_eq!(f4_sector(F4_SIZE, BANK, 12), None);
    let total: u64 = expect.iter().map(|&(_, len)| len).sum();
    assert_eq!(total, F4_SIZE);

    // A 2 MiB part repeats the pattern from sector 12 (RM0090 Table 6).
    assert_eq!(f4_sector(2 * BANK, BANK, 12), Some((BANK, 16 * 1024)));
    assert_eq!(
        f4_sector(2 * BANK, BANK, 16),
        Some((BANK + 0x1_0000, 64 * 1024))
    );
    assert_eq!(
        f4_sector(2 * BANK, BANK, 23),
        Some((BANK + 0xe_0000, 128 * 1024))
    );
    assert_eq!(f4_sector(2 * BANK, BANK, 24), None);

    // And a half-megabyte part simply stops.
    assert_eq!(f4_sector(512 * 1024, BANK, 7), Some((0x6_0000, 128 * 1024)));
    assert_eq!(f4_sector(512 * 1024, BANK, 8), None);
}

#[test]
fn a_sector_lookup_finds_the_right_unequal_sector() {
    assert_eq!(f4_sector_of(F4_SIZE, BANK, 0), Some(0));
    assert_eq!(f4_sector_of(F4_SIZE, BANK, 16 * 1024 - 1), Some(0));
    assert_eq!(f4_sector_of(F4_SIZE, BANK, 16 * 1024), Some(1));
    assert_eq!(f4_sector_of(F4_SIZE, BANK, 0x1_0000), Some(4));
    assert_eq!(f4_sector_of(F4_SIZE, BANK, 0x1_ffff), Some(4));
    assert_eq!(f4_sector_of(F4_SIZE, BANK, 0x2_0000), Some(5));
    assert_eq!(f4_sector_of(F4_SIZE, BANK, F4_SIZE - 1), Some(11));
    assert_eq!(f4_sector_of(F4_SIZE, BANK, F4_SIZE), None);
}

/// An F42x of `size` bytes, with `optcr` as its programmed option word.
fn f42x(size: u64, optcr: Option<u64>) -> Flash {
    let mut props = Props::new()
        .with("variant", Value::Str(String::from("f42x")))
        .with("size", Value::Uint(size));
    if let Some(optcr) = optcr {
        props = props.with("optr", Value::Uint(optcr));
    }
    Flash::new(&props).expect("an F42x flash")
}

/// Erase with `cr` (`SER`/`MER`/`MER1` and an `SNB`) and say what happened:
/// `Some(range)` for the bytes that went to `0xFF`, `None` for a `PGSERR`.
fn erase_f4(flash: &Flash, cr: u32) -> Option<(u64, u64)> {
    let size = flash.shared.size;
    flash
        .load_image(0, &alloc::vec![0u8; size as usize])
        .unwrap();
    clear_sr(flash);
    flash.poke(F4_CR, cr | CR_STRT).unwrap();
    if sr(flash) & SR_PGSERR != 0 {
        clear_sr(flash);
        return None;
    }
    settle(flash);
    let erased = |at: u64| word(flash, at) == 0xffff_ffff;
    let first = (0..size).step_by(0x4000).find(|&at| erased(at))?;
    let end = (first..size)
        .step_by(0x4000)
        .find(|&at| !erased(at))
        .unwrap_or(size);
    Some((first, end - first))
}

#[test]
fn an_f42x_names_bank_2_sectors_with_a_five_bit_snb() {
    let flash = f42x(2 * BANK, None);
    unlock(&flash);
    // RM0090 §3.9.7: SNB[4:0] = 0-11 for bank 1, 16-27 for sectors 12-23.
    assert_eq!(erase_f4(&flash, F4_CR_SER), Some((0, 0x4000)));
    assert_eq!(
        erase_f4(&flash, F4_CR_SER | (11 << 3)),
        Some((0xe_0000, 0x2_0000))
    );
    assert_eq!(
        erase_f4(&flash, F4_CR_SER | (16 << 3)),
        Some((BANK, 0x4000)),
        "sector 12"
    );
    assert_eq!(
        erase_f4(&flash, F4_CR_SER | (27 << 3)),
        Some((BANK + 0xe_0000, 0x2_0000)),
        "sector 23"
    );
    for nothing in [12, 15, 28, 31] {
        assert_eq!(
            erase_f4(&flash, F4_CR_SER | (nothing << 3)),
            None,
            "{nothing}"
        );
    }
    // MER is bank 1, MER1 bank 2, both the whole array.
    assert_eq!(erase_f4(&flash, F4_CR_MER), Some((0, BANK)));
    assert_eq!(erase_f4(&flash, F4_CR_MER1), Some((BANK, BANK)));
    assert_eq!(
        erase_f4(&flash, F4_CR_MER | F4_CR_MER1),
        Some((0, 2 * BANK))
    );

    // An F405/407 decodes four bits: SNB 16 is sector 0 with bit 7 dropped.
    let f407 = build(Variant::F4, F4_SIZE, None);
    unlock(&f407);
    assert_eq!(erase_f4(&f407, F4_CR_SER | (16 << 3)), Some((0, 0x4000)));
}

#[test]
fn db1m_splits_a_1_mib_f42x_into_two_banks_of_eight_sectors() {
    // Factory option word with DB1M (bit 30) programmed.
    let flash = f42x(BANK, Some(0x0fff_aaed | (1 << 30)));
    unlock(&flash);
    let half = BANK / 2;
    assert_eq!(
        erase_f4(&flash, F4_CR_SER | (7 << 3)),
        Some((0x6_0000, 0x2_0000))
    );
    assert_eq!(erase_f4(&flash, F4_CR_SER | (8 << 3)), None, "no sector 8");
    assert_eq!(
        erase_f4(&flash, F4_CR_SER | (16 << 3)),
        Some((half, 0x4000)),
        "sector 12 opens bank 2"
    );
    assert_eq!(
        erase_f4(&flash, F4_CR_SER | (23 << 3)),
        Some((half + 0x6_0000, 0x2_0000)),
        "sector 19 ends it"
    );
    assert_eq!(
        erase_f4(&flash, F4_CR_SER | (24 << 3)),
        None,
        "no sector 20"
    );
    assert_eq!(erase_f4(&flash, F4_CR_MER), Some((0, half)));
    assert_eq!(erase_f4(&flash, F4_CR_MER1), Some((half, half)));

    // Without DB1M the same part is one bank of twelve sectors, and MER1
    // has nothing to erase.
    let single = f42x(BANK, None);
    unlock(&single);
    assert_eq!(
        erase_f4(&single, F4_CR_SER | (8 << 3)),
        Some((0x8_0000, 0x2_0000))
    );
    assert_eq!(erase_f4(&single, F4_CR_MER1), None);
}

// ---------------------------------------------------------------------------
// The mapping: reads come off the store, writes reach the controller
// ---------------------------------------------------------------------------

#[test]
fn the_array_region_reads_from_the_store_and_writes_through_the_controller() {
    let flash = f4();
    flash.load_image(0, &0xdead_beefu32.to_le_bytes()).unwrap();

    let space = AddressSpace::new("mem", 32).with_unassigned(UnassignedPolicy::FAULT);
    let region = Device::region(&flash, "array").expect("the array region");
    space.topology().map(region, 0x0800_0000).unwrap();

    // A read resolves to the store, not to this device.
    assert_eq!(
        space
            .read(0x0800_0000, Width::U32, MemAttrs::DEFAULT)
            .unwrap(),
        0xdead_beef
    );
    let view = space.view();
    let entry: &FlatEntry = view
        .locate(0x0800_0000)
        .and_then(|i| view.flat_view().entry(i))
        .expect("an entry");
    assert!(
        entry.write_to().is_some(),
        "the write side is a separate leaf — the directed split the design rests on"
    );
    assert!(
        !entry.is_direct_ram(),
        "which is what costs the RAM fast path"
    );
    drop(view);

    // A write with `LOCK` set is swallowed by the controller.
    space
        .write(0x0800_0000, Width::U32, 0, MemAttrs::DEFAULT)
        .expect("no bus fault");
    assert_eq!(
        space
            .read(0x0800_0000, Width::U32, MemAttrs::DEFAULT)
            .unwrap(),
        0xdead_beef,
        "the array is unchanged"
    );
    assert_eq!(sr(&flash) & SR_PGSERR, SR_PGSERR);
}

#[test]
fn a_read_only_mapping_of_the_array_refuses_writes_outright() {
    // What a board gets when it writes `perms = "r--"` on a flash window — the
    // `dmabus` line on `machines/stm32f407.machine`, where nothing should be
    // able to program flash. The permission narrows *both* children, so there
    // is no write winner left and the access is refused on terms rather than
    // reaching the controller to be dropped.
    let flash = f4();
    let space = AddressSpace::new("dmabus", 32).with_unassigned(UnassignedPolicy::FAULT);
    let region = Device::region(&flash, "array").expect("the array region");
    space
        .topology()
        .map_with_perms(region, 0x0800_0000, Perms::READ)
        .unwrap();
    assert_eq!(
        space.write(0x0800_0000, Width::U32, 0, MemAttrs::DEFAULT),
        Err(BusError::Protected)
    );
    assert_eq!(sr(&flash), 0, "the controller never saw it");
}

#[test]
fn the_array_is_fetchable() {
    let flash = f4();
    flash.load_image(0, &0x1234_5678u32.to_le_bytes()).unwrap();
    let space = AddressSpace::new("mem", 32).with_unassigned(UnassignedPolicy::FAULT);
    let region = Device::region(&flash, "array").expect("the array region");
    space.topology().map(region, 0x0800_0000).unwrap();
    let fetch = MemAttrs::DEFAULT.with_purpose(crate::core::space::AccessPurpose::FETCH);
    assert_eq!(
        space.read(0x0800_0000, Width::U32, fetch).unwrap(),
        0x1234_5678,
        "a Cortex-M fetches every instruction through this window"
    );
}

// ---------------------------------------------------------------------------
// Locking
// ---------------------------------------------------------------------------

#[test]
fn the_array_is_read_only_while_lock_is_set() {
    for flash in [f4(), l4()] {
        assert!(!flash.unlocked(), "the interface comes up locked");
        assert_eq!(word(&flash, 0x800), 0xffff_ffff);

        // A CPU `str` to 0x0800_0800 with `LOCK` set.
        flash
            .store(0x800, &0xdead_beefu32.to_le_bytes())
            .expect("the flash interface reports through SR, so a locked store is not a bus fault");
        assert_eq!(word(&flash, 0x800), 0xffff_ffff, "the value is unchanged");
        assert_eq!(
            sr(&flash) & SR_PGSERR,
            SR_PGSERR,
            "and PGSERR says the control register was not configured for it"
        );
        assert_eq!(sr(&flash) & SR_BSY, 0, "nothing was started");
    }
}

#[test]
fn the_unlock_sequence_clears_lock_and_a_wrong_key_locks_until_reset() {
    let flash = f4();
    assert!(!flash.unlocked());
    flash.poke(F4_KEYR, KEY1).unwrap();
    assert!(!flash.unlocked(), "half a sequence unlocks nothing");
    flash.poke(F4_KEYR, KEY2).unwrap();
    assert!(flash.unlocked());

    // Re-locking is a plain `CR.LOCK` write.
    flash.poke(F4_CR, CR_LOCK).unwrap();
    assert!(!flash.unlocked());

    // A wrong key locks the interface until the next reset.
    flash.poke(F4_KEYR, KEY1).unwrap();
    flash.poke(F4_KEYR, 0).unwrap();
    unlock(&flash);
    assert!(!flash.unlocked(), "the correct sequence no longer works");
    Device::reset(&flash, ResetKind::Warm);
    unlock(&flash);
    assert!(flash.unlocked(), "and a reset is what clears that");

    // An L4 reports the second attempt on the bus rather than ignoring it.
    let flash = l4();
    flash.poke(L4_KEYR, KEY1).unwrap();
    flash.poke(L4_KEYR, 0xbad).unwrap();
    assert_eq!(
        flash.poke(L4_KEYR, KEY1),
        Err(BusError::BadAccess),
        "RM0351 §3.3.5: a bus error is detected if KEYR is written again"
    );
    Device::reset(&flash, ResetKind::Warm);
    unlock(&flash);
    assert!(flash.unlocked());
}

// ---------------------------------------------------------------------------
// Programming
// ---------------------------------------------------------------------------

#[test]
fn a_double_word_program_takes_two_word_writes_and_ends_in_eop() {
    let flash = l4();
    unlock(&flash);
    flash.poke(L4_CR, CR_PG | CR_EOPIE).unwrap();
    let irq = probe(&flash, IRQ_PIN);
    assert!(!irq.is_high());

    flash.store(0x800, &0xdead_beefu32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash) & SR_BSY, 0, "the first word only latches");
    assert_eq!(word(&flash, 0x800), 0xffff_ffff);

    flash.store(0x804, &0xcafe_babeu32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash) & SR_BSY, SR_BSY, "the second word starts it");
    assert_eq!(sr(&flash) & SR_EOP, 0);
    assert_eq!(word(&flash, 0x800), 0xffff_ffff, "not yet committed");

    settle(&flash);
    assert_eq!(sr(&flash) & SR_BSY, 0);
    assert_eq!(sr(&flash) & SR_EOP, SR_EOP);
    assert_eq!(word(&flash, 0x800), 0xdead_beef);
    assert_eq!(word(&flash, 0x804), 0xcafe_babe);
    assert!(irq.is_high(), "EOPIE was set, so the line is asserted");

    clear_sr(&flash);
    assert!(!irq.is_high(), "and clearing EOP drops it again");
}

#[test]
fn programming_a_non_erased_double_word_sets_progerr_and_changes_nothing() {
    let flash = l4();
    unlock(&flash);
    flash.poke(L4_CR, CR_PG).unwrap();
    flash.store(0x800, &0xdead_beefu32.to_le_bytes()).unwrap();
    flash.store(0x804, &0xcafe_babeu32.to_le_bytes()).unwrap();
    settle(&flash);
    clear_sr(&flash);

    // The same double word again, over a location that is no longer erased.
    flash.poke(L4_CR, CR_PG).unwrap();
    flash.store(0x800, &0x0000_0000u32.to_le_bytes()).unwrap();
    flash.store(0x804, &0x0000_0000u32.to_le_bytes()).unwrap();
    assert_eq!(
        sr(&flash) & SR_PROGERR,
        SR_PROGERR,
        "RM0351 §3.7.6: PROGERR is set if the word to write is not previously erased"
    );
    assert_eq!(sr(&flash) & SR_BSY, 0, "and no operation was started");
    settle(&flash);
    assert_eq!(word(&flash, 0x800), 0xdead_beef, "nothing changed");
    assert_eq!(word(&flash, 0x804), 0xcafe_babe);
}

#[test]
fn an_l4_rejects_a_byte_write_and_a_misaligned_double_word() {
    let flash = l4();
    unlock(&flash);
    flash.poke(L4_CR, CR_PG).unwrap();

    flash.store(0x800, &[0x5a]).unwrap();
    assert_eq!(sr(&flash) & L4_SR_SIZERR, L4_SR_SIZERR);
    clear_sr(&flash);

    flash.store(0x804, &0u32.to_le_bytes()).unwrap();
    assert_eq!(
        sr(&flash) & SR_PGAERR,
        SR_PGAERR,
        "the first word must be double-word aligned"
    );
    clear_sr(&flash);

    // A correct first word followed by a word from a different double word.
    flash.store(0x800, &0u32.to_le_bytes()).unwrap();
    flash.store(0x80c, &0u32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash) & SR_PGAERR, SR_PGAERR);
    assert_eq!(word(&flash, 0x800), 0xffff_ffff);
}

#[test]
fn an_f4_programs_at_the_width_psize_selects_and_only_clears_bits() {
    let flash = f4();
    unlock(&flash);
    // `PSIZE` = 10, x32.
    flash.poke(F4_CR, CR_PG | (0b10 << 8)).unwrap();
    flash.store(0x100, &0xf0f0_f0f0u32.to_le_bytes()).unwrap();
    settle(&flash);
    assert_eq!(word(&flash, 0x100), 0xf0f0_f0f0);

    // A second program over the same word can only clear further bits
    // (RM0090 §3.6.2).
    clear_sr(&flash);
    flash.poke(F4_CR, CR_PG | (0b10 << 8)).unwrap();
    flash.store(0x100, &0xffff_00ffu32.to_le_bytes()).unwrap();
    settle(&flash);
    assert_eq!(word(&flash, 0x100), 0xf0f0_00f0);

    // A byte write while `PSIZE` says x32 is a parallelism error.
    clear_sr(&flash);
    flash.poke(F4_CR, CR_PG | (0b10 << 8)).unwrap();
    flash.store(0x200, &[0x5a]).unwrap();
    assert_eq!(sr(&flash) & F4_SR_PGPERR, F4_SR_PGPERR);
    assert_eq!(word(&flash, 0x200), 0xffff_ffff);

    // And a x32 write to an odd address is an alignment error.
    clear_sr(&flash);
    flash.poke(F4_CR, CR_PG | (0b10 << 8)).unwrap();
    flash.store(0x202, &0u32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash) & SR_PGAERR, SR_PGAERR);
}

// ---------------------------------------------------------------------------
// Erase
// ---------------------------------------------------------------------------

#[test]
fn a_hal_read_modify_write_of_cr_keeps_it_unlocked() {
    // ST's HAL unlocks `LOCK` alone and then changes `CR` by read-modify-
    // write, writing back the `OPTLOCK` it reads: that is not a lock.
    let flash = l4();
    let stamp = alloc::vec![0x5au8; 2 * 2048];
    flash.load_image(0, &stamp).unwrap();
    unlock(&flash);
    let cr = flash.peek(L4_CR);
    assert_eq!(cr, L4_CR_OPTLOCK, "LOCK clear, OPTLOCK still set");
    flash.poke(L4_CR, cr | (1 << 3)).unwrap();
    flash.poke(L4_CR, flash.peek(L4_CR) | L4_CR_PER).unwrap();
    assert_eq!(flash.peek(L4_CR) & CR_LOCK, 0, "still unlocked");
    flash.poke(L4_CR, flash.peek(L4_CR) | CR_STRT).unwrap();
    settle(&flash);
    assert!(
        flash.contents()[2048..4096].iter().all(|&b| b == 0xff),
        "the page erased"
    );
    // Setting `OPTLOCK` from clear still locks both.
    opt_unlock(&flash);
    assert_eq!(flash.peek(L4_CR) & L4_CR_OPTLOCK, 0);
    flash.poke(L4_CR, L4_CR_OPTLOCK).unwrap();
    assert_eq!(
        flash.peek(L4_CR) & (CR_LOCK | L4_CR_OPTLOCK),
        CR_LOCK | L4_CR_OPTLOCK
    );
}

#[test]
fn a_page_erase_leaves_2048_bytes_of_ones_and_only_those() {
    let flash = l4();
    // Stamp the first three pages so the edges are visible.
    let stamp = alloc::vec![0x5au8; 3 * 2048];
    flash.load_image(0, &stamp).unwrap();

    unlock(&flash);
    // `PER` with `PNB` = 1: the second 2 KiB page of bank 1.
    flash.poke(L4_CR, L4_CR_PER | (1 << 3) | CR_STRT).unwrap();
    assert_eq!(sr(&flash) & SR_BSY, SR_BSY);
    settle(&flash);
    assert_eq!(sr(&flash) & SR_EOP, SR_EOP);

    let contents = flash.contents();
    assert!(
        contents[..2048].iter().all(|&b| b == 0x5a),
        "the page below is untouched"
    );
    assert!(
        contents[2048..4096].iter().all(|&b| b == 0xff),
        "exactly 2048 bytes of ones"
    );
    assert!(
        contents[4096..3 * 2048].iter().all(|&b| b == 0x5a),
        "and the page above is untouched"
    );
}

#[test]
fn a_sector_erase_costs_exactly_its_unequal_sector() {
    let flash = f4();
    flash
        .load_image(0, &alloc::vec![0x5au8; F4_SIZE as usize])
        .unwrap();
    unlock(&flash);
    // Sector 4 is the 64 KiB one at 0x0801_0000.
    flash.poke(F4_CR, F4_CR_SER | (4 << 3) | CR_STRT).unwrap();
    settle(&flash);

    let contents = flash.contents();
    assert!(contents[0..0x1_0000].iter().all(|&b| b == 0x5a));
    assert!(
        contents[0x1_0000..0x2_0000].iter().all(|&b| b == 0xff),
        "64 KiB, not 16 and not 128"
    );
    assert!(contents[0x2_0000..0x2_1000].iter().all(|&b| b == 0x5a));
}

#[test]
fn a_bank_erase_takes_the_bank_and_bker_picks_which() {
    let flash = l4();
    flash
        .load_image(0, &alloc::vec![0x5au8; L4_SIZE as usize])
        .unwrap();
    unlock(&flash);
    flash.poke(L4_CR, L4_CR_MER2 | CR_STRT).unwrap();
    settle(&flash);

    let contents = flash.contents();
    let half = (L4_SIZE / 2) as usize;
    assert!(contents[..half].iter().all(|&b| b == 0x5a), "bank 1 stands");
    assert!(
        contents[half..].iter().all(|&b| b == 0xff),
        "bank 2 is gone"
    );

    // A page in bank 2, reached through `BKER`.
    flash
        .load_image(0, &alloc::vec![0x5au8; L4_SIZE as usize])
        .unwrap();
    clear_sr(&flash);
    flash
        .poke(L4_CR, L4_CR_PER | L4_CR_BKER | (3 << 3) | CR_STRT)
        .unwrap();
    settle(&flash);
    let contents = flash.contents();
    let page = half + 3 * 2048;
    assert!(contents[page..page + 2048].iter().all(|&b| b == 0xff));
    assert!(contents[page - 1] == 0x5a && contents[page + 2048] == 0x5a);
}

#[test]
fn an_erase_with_no_operation_bit_is_a_sequence_error() {
    let flash = l4();
    unlock(&flash);
    flash.poke(L4_CR, CR_STRT).unwrap();
    assert_eq!(sr(&flash) & SR_PGSERR, SR_PGSERR);
    assert_eq!(sr(&flash) & SR_BSY, 0);
}

// ---------------------------------------------------------------------------
// Write protection
// ---------------------------------------------------------------------------

#[test]
fn a_write_protected_page_sets_wrperr() {
    let flash = l4();
    unlock(&flash);
    opt_unlock(&flash);
    // `WRP1AR`: pages 4 through 7 of bank 1, inclusive (RM0351 §3.7.12).
    flash.poke(L4_WRP1AR, 4 | (7 << 16)).unwrap();

    // An erase of page 5 is refused.
    flash.poke(L4_CR, L4_CR_PER | (5 << 3) | CR_STRT).unwrap();
    assert_eq!(sr(&flash) & SR_WRPERR, SR_WRPERR);
    assert_eq!(sr(&flash) & SR_BSY, 0);
    clear_sr(&flash);

    // And so is a program into it.
    flash.poke(L4_CR, CR_PG).unwrap();
    flash.store(5 * 2048, &0u32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash) & SR_WRPERR, SR_WRPERR);
    assert_eq!(word(&flash, 5 * 2048), 0xffff_ffff);
    clear_sr(&flash);

    // Page 8 is outside the range and programs normally.
    flash.poke(L4_CR, CR_PG).unwrap();
    flash.store(8 * 2048, &0u32.to_le_bytes()).unwrap();
    flash.store(8 * 2048 + 4, &0u32.to_le_bytes()).unwrap();
    settle(&flash);
    assert_eq!(sr(&flash) & SR_WRPERR, 0);
    assert_eq!(word(&flash, 8 * 2048), 0);
}

#[test]
fn an_f4_nwrp_zero_protects_its_sector() {
    let flash = f4();
    unlock(&flash);
    opt_unlock(&flash);
    // `nWRP` bit 16 + n is **zero** when sector n is protected
    // (RM0090 §3.9.8). Protect sector 2 and nothing else.
    let optcr = flash.peek(F4_OPTCR) & !(1 << (16 + 2));
    flash.poke(F4_OPTCR, optcr).unwrap();

    flash.poke(F4_CR, F4_CR_SER | (2 << 3) | CR_STRT).unwrap();
    assert_eq!(sr(&flash) & SR_WRPERR, SR_WRPERR);
    clear_sr(&flash);

    flash.poke(F4_CR, F4_CR_SER | (3 << 3) | CR_STRT).unwrap();
    assert_eq!(sr(&flash) & SR_WRPERR, 0, "sector 3 is not protected");
    settle(&flash);
    assert_eq!(sr(&flash) & SR_EOP, SR_EOP);
}

// ---------------------------------------------------------------------------
// Option bytes
// ---------------------------------------------------------------------------

#[test]
fn option_bytes_are_applied_by_obl_launch_through_a_reset() {
    let flash = l4();
    let reset = probe(&flash, RESET_PIN);
    /// `OPTR.nBOOT0` (RM0351 §3.4.1 bit 27).
    const NBOOT0: u32 = 1 << 27;
    let before = flash.peek(L4_OPTR);
    assert_eq!(before & NBOOT0, NBOOT0, "a factory part has nBOOT0 set");

    unlock(&flash);
    opt_unlock(&flash);
    flash.poke(L4_OPTR, before & !NBOOT0).unwrap();
    assert_eq!(flash.peek(L4_OPTR) & NBOOT0, 0, "the shadow moved");

    // `OPTSTRT` commits the shadow into the option bytes themselves.
    flash.poke(L4_CR, L4_CR_OPTSTRT).unwrap();
    assert_eq!(sr(&flash) & SR_BSY, SR_BSY);
    settle(&flash);
    assert_eq!(sr(&flash) & SR_EOP, SR_EOP);
    clear_sr(&flash);

    // `OBL_LAUNCH` reloads them and resets the device.
    assert_eq!(reset.rising_edges(), 0);
    let asked = flash.poke(L4_CR, L4_CR_OBL_LAUNCH).unwrap();
    assert!(asked, "OBL_LAUNCH generates a reset of the device");
    assert_eq!(reset.rising_edges(), 1, "and the reset line was pulsed");

    // The board wires that pulse to the core's reset input, which brings every
    // device back through `Device::reset` — including this one.
    Device::reset(&flash, ResetKind::Warm);
    assert_eq!(
        flash.peek(L4_OPTR) & NBOOT0,
        0,
        "OPTR reads the new value after the reset"
    );
    assert!(!flash.unlocked(), "and the interface is locked again");
}

/// `OBL_LAUNCH` through a real `st.rcc`: the flag the RCC has had a pin for
/// since it was written, and which nothing drove until this device existed.
///
/// A board writes `wire flash.reset -> rcc.oblrst` beside
/// `wire flash.reset -> cpu.reset`, exactly as `machines/stm32f407.machine`
/// already does for the two watchdogs — one pulse, two destinations: the
/// reboot and the reason for it.
#[cfg(feature = "dev-stm32-rcc")]
#[test]
fn obl_launch_latches_oblrstf_in_the_rcc() {
    use crate::dev::stm32::rcc::{self, Rcc};

    let flash = l4();
    let rcc = Rcc::with_config(rcc::Variant::L4, rcc::Frequencies::default(), 16);

    // The wire the machine file would build: this device drives it, the RCC
    // sinks it on the `oblrst` pin.
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let pin = Device::sink(&rcc, "oblrst", &[id]).expect("rcc.oblrst");
    assert_eq!(pin.line, 25, "OBLRSTF is bit 25 of the L4's CSR");
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&pin.sink), pin.line)
        .build_shared();
    Device::connect(&flash, RESET_PIN, WireSource::new(wire, id)).unwrap();

    // `RCC_CSR` is read the way a guest reads it, through a space.
    let space = AddressSpace::new("mem", 32).with_unassigned(UnassignedPolicy::FAULT);
    space
        .topology()
        .map(
            Device::region(&rcc, "regs").expect("the RCC registers"),
            0x4002_3800,
        )
        .unwrap();
    let csr = || {
        space
            .read(0x4002_3800 + 0x94, Width::U32, MemAttrs::DEFAULT)
            .expect("CSR")
    };
    assert_eq!(csr() & (1 << 25), 0, "nothing has reset yet");

    unlock(&flash);
    opt_unlock(&flash);
    flash.poke(L4_CR, L4_CR_OBL_LAUNCH).unwrap();
    assert_eq!(
        csr() & (1 << 25),
        1 << 25,
        "RCC_CSR.OBLRSTF says the part reset because the option bytes were reloaded"
    );
}

#[test]
fn an_uncommitted_option_write_does_not_survive_a_reset() {
    let flash = l4();
    unlock(&flash);
    opt_unlock(&flash);
    let before = flash.peek(L4_OPTR);
    flash.poke(L4_OPTR, before ^ (1 << 27)).unwrap();
    Device::reset(&flash, ResetKind::Warm);
    assert_eq!(
        flash.peek(L4_OPTR),
        before,
        "without OPTSTRT the shadow is all there ever was"
    );
}

#[test]
fn an_f4_comes_back_from_a_reset_with_its_option_register_locked() {
    // The F4 keeps `OPTLOCK` in the same register as its option bytes, and it
    // is not one of them: "Reset value: 0x0FFF AAED" has bit 0 set
    // (RM0090 §3.9.8), and the only way out is the key sequence. Committing
    // the options while unlocked used to store the *unlocked* register, so the
    // part came back from a reset able to reprogram its own protections.
    let flash = f4();
    unlock(&flash);
    opt_unlock(&flash);
    let value = flash.peek(F4_OPTCR) & !(1 << (16 + 5));
    flash.poke(F4_OPTCR, value | F4_OPTCR_OPTSTRT).unwrap();
    settle(&flash);

    Device::reset(&flash, ResetKind::Warm);
    assert_eq!(
        flash.peek(F4_OPTCR) & F4_OPTCR_OPTLOCK,
        F4_OPTCR_OPTLOCK,
        "the option register is locked out of reset"
    );
    assert_eq!(
        flash.peek(F4_OPTCR) & F4_OPTCR_OPTSTRT,
        0,
        "and OPTSTRT is a strobe, never stored"
    );
    assert_eq!(
        flash.peek(F4_OPTCR) & (1 << (16 + 5)),
        0,
        "while the option byte that was committed survived"
    );

    // And it is locked in earnest: a write is dropped until the key sequence.
    flash
        .poke(F4_OPTCR, flash.peek(F4_OPTCR) | (1 << (16 + 5)))
        .unwrap();
    assert_eq!(flash.peek(F4_OPTCR) & (1 << (16 + 5)), 0);
}

#[test]
fn the_option_registers_are_read_only_while_optlock_is_set() {
    let flash = l4();
    unlock(&flash);
    let before = flash.peek(L4_WRP1AR);
    flash.poke(L4_WRP1AR, 0x00ff_0000).unwrap();
    assert_eq!(flash.peek(L4_WRP1AR), before);
    opt_unlock(&flash);
    flash.poke(L4_WRP1AR, 0x00ff_0000).unwrap();
    assert_eq!(flash.peek(L4_WRP1AR), 0x00ff_0000);
}

// ---------------------------------------------------------------------------
// ACR and the debug seam
// ---------------------------------------------------------------------------

#[test]
fn acr_records_the_latency_and_reads_the_cache_bits_back() {
    let flash = f4();
    assert_eq!(flash.latency(), 0);
    // `LATENCY` = 5, `PRFTEN`, `ICEN`, `DCEN` — the F4 vendor startup write.
    flash
        .poke(ACR, 5 | (1 << 8) | (1 << 9) | (1 << 10))
        .unwrap();
    assert_eq!(flash.latency(), 5);
    assert_eq!(flash.peek(ACR), 5 | (1 << 8) | (1 << 9) | (1 << 10));

    // An L4 comes up with the caches already on (RM0351 §3.7.1).
    let flash = l4();
    assert_eq!(flash.peek(ACR), 0x0000_0600);
}

#[test]
fn a_debug_access_never_moves_the_controller() {
    let flash = l4();
    unlock(&flash);
    flash.poke(L4_CR, CR_PG).unwrap();
    flash.store(0x800, &0xdead_beefu32.to_le_bytes()).unwrap();
    let latched = flash.shared.state.lock().latch;
    assert!(latched.is_some());

    // A debug *write* to the array is the SWD loader's door: it pokes the
    // bytes and touches nothing else.
    let write = Program {
        shared: Arc::clone(&flash.shared),
    };
    write
        .write(0x1000, &0x1234_5678u32.to_le_bytes(), MemAttrs::DEBUG)
        .unwrap();
    assert_eq!(word(&flash, 0x1000), 0x1234_5678);
    assert_eq!(
        flash.shared.state.lock().latch,
        latched,
        "the double-word latch was not consumed"
    );
    assert_eq!(sr(&flash) & (SR_BSY | SR_EOP | L4_ERRORS), 0);

    // A debug *write* to a register is refused rather than guessed at.
    let regs = Registers {
        shared: Arc::clone(&flash.shared),
    };
    assert_eq!(
        regs.write(L4_KEYR, &KEY1.to_le_bytes(), MemAttrs::DEBUG),
        Err(BusError::BadAccess)
    );

    // A debug read is the same word an ordinary read gives.
    let mut buf = [0u8; 4];
    regs.read(cr(&flash), &mut buf, MemAttrs::DEBUG).unwrap();
    assert_eq!(u32::from_le_bytes(buf), flash.peek(L4_CR));
}

// ---------------------------------------------------------------------------
// Snapshots
// ---------------------------------------------------------------------------

/// Save `flash` into a fresh chunk and hand back the bytes.
fn save(flash: &Flash) -> alloc::vec::Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("flash", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("flash", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(flash, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(flash: &Flash, bytes: &[u8]) {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("flash", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(flash, &mut chunk.reader()).unwrap();
}

#[test]
fn flash_contents_survive_save_and_load() {
    let saved = l4();
    unlock(&saved);
    saved.poke(L4_CR, CR_PG | CR_EOPIE).unwrap();
    saved.store(0x800, &0xdead_beefu32.to_le_bytes()).unwrap();
    saved.store(0x804, &0xcafe_babeu32.to_le_bytes()).unwrap();
    settle(&saved);
    clear_sr(&saved);
    // Saved mid-double-word, with the first half latched and not committed:
    // the state a snapshot is most likely to drop.
    saved.poke(L4_CR, CR_PG).unwrap();
    saved.store(0x810, &0x1111_2222u32.to_le_bytes()).unwrap();

    let bytes = save(&saved);
    let restored = l4();
    restore(&restored, &bytes);

    // The identical-state assertion: a second save of the restored device is
    // byte-for-byte the first. Nothing survived that the encoding does not
    // carry, and nothing was invented on the way back in.
    assert_eq!(save(&restored), bytes, "identical state");

    assert_eq!(restored.contents(), saved.contents());
    assert_eq!(word(&restored, 0x800), 0xdead_beef);
    assert!(restored.unlocked(), "and the lock came across");

    // The latched half completes on the other side, which is the point of
    // carrying it.
    restored
        .store(0x814, &0x3333_4444u32.to_le_bytes())
        .unwrap();
    settle(&restored);
    assert_eq!(word(&restored, 0x810), 0x1111_2222);
    assert_eq!(word(&restored, 0x814), 0x3333_4444);
}

#[test]
fn a_snapshot_carries_an_operation_that_had_not_finished() {
    let saved = f4();
    unlock(&saved);
    saved.poke(F4_CR, F4_CR_SER | (1 << 3) | CR_STRT).unwrap();
    assert_eq!(sr(&saved) & SR_BSY, SR_BSY);

    let bytes = save(&saved);
    let restored = f4();
    restore(&restored, &bytes);
    assert_eq!(save(&restored), bytes, "identical state");
    assert_eq!(sr(&restored) & SR_BSY, SR_BSY);
    assert_eq!(
        Device::next_event_tick(&saved),
        Device::next_event_tick(&restored)
    );

    settle(&restored);
    assert_eq!(sr(&restored) & SR_EOP, SR_EOP);
    let contents = restored.contents();
    assert!(contents[0x4000..0x8000].iter().all(|&b| b == 0xff));
}

#[test]
fn a_snapshot_from_a_differently_sized_part_is_refused() {
    let saved = build(Variant::L4, 2048 * 4, None);
    let bytes = save(&saved);
    let other = build(Variant::L4, 2048 * 8, None);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("flash", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    assert!(Device::load(&other, &mut chunk.reader()).is_err());
}

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------

#[test]
fn the_array_starts_erased_and_takes_an_image() {
    let flash = build(Variant::F4, 16 * 1024, None);
    assert!(flash.contents().iter().all(|&b| b == 0xff));

    let image: Arc<[u8]> = Arc::from(&[1u8, 2, 3, 4][..]);
    let props = Props::new()
        .with("variant", Value::Str(String::from("f4")))
        .with("size", Value::Uint(16 * 1024))
        .with(
            "image",
            Value::Media(crate::core::props::Media::new("fw", image)),
        );
    let flash = Flash::new(&props).unwrap();
    let contents = flash.contents();
    assert_eq!(&contents[..4], &[1, 2, 3, 4]);
    assert!(contents[4..].iter().all(|&b| b == 0xff));
}

#[test]
fn an_impossible_geometry_is_refused() {
    let props = Props::new()
        .with("variant", Value::Str(String::from("f4")))
        .with("size", Value::Uint(4 * BANK));
    let e = Flash::new(&props).unwrap_err().to_string();
    assert!(e.contains("2 MiB"), "{e}");

    let props = Props::new().with("size", Value::Uint(100));
    let e = Flash::new(&props).unwrap_err().to_string();
    assert!(e.contains("2 KiB"), "{e}");
}

#[test]
fn the_register_block_is_word_only_except_where_rm0090_says_otherwise() {
    let flash = f4();
    let regs = Registers {
        shared: Arc::clone(&flash.shared),
    };
    // RM0090 §3.9: the F2/F4 registers take bytes and half-words too.
    assert_eq!(regs.constraints().min, Width::U8);
    assert_eq!(regs.constraints().max, Width::U32);
    assert!(regs.constraints().natural_alignment);
    let l4 = l4();
    let regs = Registers {
        shared: Arc::clone(&l4.shared),
    };
    assert_eq!(
        regs.constraints(),
        AccessConstraints::word(Width::U32, Endian::Little)
    );
    assert_eq!(
        Device::region(&flash, "regs").map(|r| r.len()),
        Some(Variant::F4.register_bytes())
    );
    assert_eq!(
        Device::region(&flash, "array").map(|r| r.len()),
        Some(F4_SIZE)
    );
    assert!(Device::region(&flash, "nowhere").is_none());
}

/// The F4's register file at `FLASH_R_BASE`, as `stm32f4xxxx.h` places it.
fn f4_regs_mapped(flash: &Flash) -> AddressSpace {
    let space = AddressSpace::new("mem", 32).with_unassigned(UnassignedPolicy::FAULT);
    let region = Device::region(flash, "regs").expect("the register region");
    space.topology().map(region, 0x4002_3c00).unwrap();
    space
}

#[test]
fn an_f4_takes_byte_and_half_word_accesses_to_its_registers() {
    // rsemu#171: `strb` of the latency into `ACR_BYTE0_ADDRESS`, then each
    // `OPTCR` byte through `OPTCR_BYTE0..3_ADDRESS`, as ST's drivers and
    // Specter DIY's boot loader do.
    let flash = f4();
    let space = f4_regs_mapped(&flash);
    let base = 0x4002_3c00u64;
    flash.poke(ACR, (1 << 8) | (1 << 9)).unwrap();
    space
        .write(base, Width::U8, 5, MemAttrs::DEFAULT)
        .expect("a byte store into ACR");
    assert_eq!(flash.latency(), 5);
    assert_eq!(
        flash.peek(ACR),
        5 | (1 << 8) | (1 << 9),
        "the untouched lanes keep their value"
    );
    assert_eq!(space.read(base, Width::U8, MemAttrs::DEFAULT).unwrap(), 5);
    assert_eq!(
        space.read(base + 1, Width::U8, MemAttrs::DEFAULT).unwrap(),
        3
    );
    assert_eq!(
        space.read(base, Width::U16, MemAttrs::DEFAULT).unwrap(),
        0x0305
    );

    // OPTCR, byte by byte: nWRP (byte 2) first, which must not start a
    // program, then RDP (byte 1), then OPTSTRT through byte 0.
    opt_unlock(&flash);
    let optcr = base + F4_OPTCR;
    let before = flash.peek(F4_OPTCR);
    space
        .write(optcr + 2, Width::U8, 0xfe, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(flash.peek(F4_OPTCR), (before & !0x00ff_0000) | 0x00fe_0000);
    assert_eq!(
        sr(&flash) & SR_BSY,
        0,
        "a byte without OPTSTRT starts nothing"
    );
    space
        .write(optcr + 1, Width::U8, 0xbb, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!((flash.peek(F4_OPTCR) >> 8) & 0xff, 0xbb);
    assert_eq!(sr(&flash) & SR_BSY, 0);
    let byte0 = space.read(optcr, Width::U8, MemAttrs::DEFAULT).unwrap();
    space
        .write(optcr, Width::U8, byte0 | 2, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(sr(&flash) & SR_BSY, SR_BSY, "OPTSTRT starts the program");
    settle(&flash);
    assert_eq!(
        flash.shared.state.lock().stored[0] & 0x00ff_ff00,
        0x00fe_bb00
    );

    // SR's flags are write-1-to-clear: a byte clears only its own lane.
    clear_sr(&flash);
    unlock(&flash);
    flash.poke(F4_CR, F4_CR_SER | CR_STRT).unwrap(); // SNB 0 under nWRP0 = 0
    assert_eq!(sr(&flash) & SR_WRPERR, SR_WRPERR);
    flash.store(0, &[0]).unwrap(); // PG clear: PGSERR
    assert_eq!(sr(&flash) & (SR_WRPERR | SR_PGSERR), SR_WRPERR | SR_PGSERR);
    space
        .write(
            base + F4_SR,
            Width::U8,
            u64::from(SR_PGSERR),
            MemAttrs::DEFAULT,
        )
        .unwrap();
    assert_eq!(sr(&flash) & (SR_WRPERR | SR_PGSERR), SR_WRPERR);

    // A half-word store into CR's top half: STRT and SER's sector come from
    // what is stored, and the erase starts.
    clear_sr(&flash);
    flash.poke(F4_CR, F4_CR_SER | (5 << 3)).unwrap();
    space
        .write(base + F4_CR + 2, Width::U16, 1, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(sr(&flash) & (SR_BSY | F4_ERRORS), SR_BSY);
}

#[test]
fn an_f4_key_register_is_word_only_and_an_l4_register_file_is_too() {
    let flash = f4();
    let space = f4_regs_mapped(&flash);
    let keyr = 0x4002_3c00 + F4_KEYR;
    assert!(
        space
            .write(keyr, Width::U8, 0x23, MemAttrs::DEFAULT)
            .is_err(),
        "RM0090 §3.9.2: KEYR is word access"
    );
    assert!(
        space
            .write(keyr + 4, Width::U16, 0x2a3b, MemAttrs::DEFAULT)
            .is_err()
    );
    // And a debugger still cannot store into any of them.
    assert!(
        space
            .write(0x4002_3c00, Width::U8, 5, MemAttrs::DEBUG)
            .is_err()
    );
    assert_eq!(flash.latency(), 0);

    let flash = l4();
    let space = AddressSpace::new("mem", 32).with_unassigned(UnassignedPolicy::FAULT);
    let region = Device::region(&flash, "regs").expect("the register region");
    space.topology().map(region, 0x4002_2000).unwrap();
    assert!(
        space
            .write(0x4002_2000, Width::U8, 4, MemAttrs::DEFAULT)
            .is_err()
    );
}

// ---------------------------------------------------------------------------
// Protection: PCROP and RDP (RM0351 §3.5, RM0090 §3.6.3)
// ---------------------------------------------------------------------------

/// The factory `OPTR` these tests start from, dual-bank so `PCROP2` exists.
const L4_OPTR_FACTORY: u64 = 0xffef_f8aa | (1 << 21);

/// An L4 whose option bytes arm bank 1's `PCROP` over the **double words**
/// `[first, last]` — the granularity RM0351 §3.5.2 defines the area in.
fn l4_pcrop(first: u32, last: u32, pcrop_rdp: bool) -> Flash {
    let er = u64::from(last) | if pcrop_rdp { 1 << 31 } else { 0 };
    let props = Props::new()
        .with("variant", Value::Str(String::from("l4")))
        .with("size", Value::Uint(L4_SIZE))
        .with("optr", Value::Uint(L4_OPTR_FACTORY))
        .with("pcrop1sr", Value::Uint(u64::from(first)))
        .with("pcrop1er", Value::Uint(er));
    Flash::new(&props).expect("a PCROP part")
}

/// A part whose `RDP` option byte is `rdp` — `0xAA` level 0, `0xCC` level 2,
/// anything else level 1 (RM0351 Table 14).
fn with_rdp(variant: Variant, rdp: u32) -> Flash {
    let optr = if variant.is_f4() {
        u64::from((0x0fff_aaed_u32 & !(0xff << 8)) | (rdp << 8))
    } else {
        (L4_OPTR_FACTORY & !0xff) | u64::from(rdp)
    };
    let props = Props::new()
        .with("variant", Value::Str(String::from(variant.as_str())))
        .with(
            "size",
            Value::Uint(if variant.is_f4() { F4_SIZE } else { L4_SIZE }),
        )
        .with("optr", Value::Uint(optr));
    Flash::new(&props).expect("a read-protected part")
}

/// Map the array at `0x0800_0000`, the way every STM32 board does.
fn mapped(flash: &Flash) -> AddressSpace {
    let space = AddressSpace::new("mem", 32).with_unassigned(UnassignedPolicy::FAULT);
    let region = Device::region(flash, "array").expect("the array region");
    space.topology().map(region, 0x0800_0000).unwrap();
    space
}

/// The name of the child that answers reads — the whole of "does this part pay
/// for a guarded read side".
fn read_child(flash: &Flash) -> String {
    let region = Device::region(flash, "array").expect("the array region");
    let children = region.as_container().expect("a container").children();
    String::from(children[0].region.name())
}

/// What a Cortex-M's I-code fetch carries, and the D-bus does not.
fn fetch() -> MemAttrs {
    MemAttrs::DEFAULT.with_purpose(crate::core::space::AccessPurpose::FETCH)
}

#[test]
fn only_a_protected_part_pays_for_a_guarded_read_side() {
    // Nothing armed: the read side is the store, and a fetch never calls this
    // device at all.
    assert_eq!(read_child(&f4()), "flash.array");
    assert_eq!(read_child(&l4()), "flash.array");

    // Option bytes that arm either protection buy the guard …
    assert_eq!(read_child(&l4_pcrop(0x200, 0x21f, true)), "flash.guarded");
    assert_eq!(read_child(&with_rdp(Variant::L4, 0x55)), "flash.guarded");
    assert_eq!(read_child(&with_rdp(Variant::F4, 0x55)), "flash.guarded");

    // … and so does a board that says its firmware will arm them itself.
    let props = Props::new()
        .with("variant", Value::Str(String::from("l4")))
        .with("size", Value::Uint(L4_SIZE))
        .with("read-guard", Value::Bool(true));
    assert_eq!(read_child(&Flash::new(&props).unwrap()), "flash.guarded");
}

#[test]
fn an_f4_refuses_the_l4s_pcrop_properties() {
    let props = Props::new()
        .with("variant", Value::Str(String::from("f4")))
        .with("size", Value::Uint(F4_SIZE))
        .with("pcrop1sr", Value::Uint(0x200));
    let e = Flash::new(&props).unwrap_err().to_string();
    assert!(e.contains("SPRMOD"), "{e}");
}

#[test]
fn a_pcrop_area_may_be_fetched_and_not_read() {
    // Double words 0x200..=0x21f — bytes 0x1000..0x1100 of bank 1.
    let flash = l4_pcrop(0x200, 0x21f, true);
    flash
        .load_image(0x1000, &0x1234_5678u32.to_le_bytes())
        .unwrap();
    flash
        .load_image(0x1100, &0xdead_beefu32.to_le_bytes())
        .unwrap();
    let space = mapped(&flash);

    // An instruction fetch reaches the bytes: the area is execute-only, and
    // execute is the one thing it is.
    assert_eq!(
        space.read(0x0800_1000, Width::U32, fetch()).unwrap(),
        0x1234_5678
    );
    assert_eq!(sr(&flash) & L4_SR_RDERR, 0, "a fetch is not a read error");

    // A load of the same address is a D-bus read and the bytes are not
    // delivered: "Any read access performed through the D-bus to a PCROP
    // protected area will trigger RDERR flag error" (RM0351 §3.5.2).
    assert_eq!(
        space
            .read(0x0800_1000, Width::U32, MemAttrs::DEFAULT)
            .unwrap(),
        0
    );
    assert_eq!(sr(&flash) & L4_SR_RDERR, L4_SR_RDERR);
    assert_eq!(sr(&flash) & SR_OPERR, 0, "RDERR is not an operation error");
    clear_sr(&flash);

    // One double word past the end is ordinary flash.
    assert_eq!(
        space
            .read(0x0800_1100, Width::U32, MemAttrs::DEFAULT)
            .unwrap(),
        0xdead_beef
    );
    assert_eq!(sr(&flash) & L4_SR_RDERR, 0);
}

#[test]
fn a_literal_pool_load_is_refused_like_any_other_data_read() {
    // The nuance PCROP is famous for. `LDR r0, =const` inside the protected
    // range is a D-bus read *of* the range *by code in* it, and the part
    // refuses it exactly as it refuses a debugger's — the hardware keys on the
    // bus, not on the PC, which is why this model has no PC to consult and why
    // firmware for a PCROP'd part is built execute-only.
    let flash = l4_pcrop(0x200, 0x21f, true);
    flash
        .load_image(0x10f8, &0xcafe_babeu32.to_le_bytes())
        .unwrap();
    let space = mapped(&flash);

    // The code runs …
    assert_eq!(
        space.read(0x0800_1000, Width::U32, fetch()).unwrap(),
        0xffff_ffff
    );
    // … and cannot read its own constant pool at the end of the same range.
    assert_eq!(
        space
            .read(0x0800_10f8, Width::U32, MemAttrs::DEFAULT)
            .unwrap(),
        0
    );
    assert_eq!(sr(&flash) & L4_SR_RDERR, L4_SR_RDERR);
}

#[test]
fn a_pcrop_read_error_raises_the_interrupt_only_through_rderrie() {
    let flash = l4_pcrop(0x200, 0x21f, true);
    let irq = probe(&flash, IRQ_PIN);
    let space = mapped(&flash);

    // `ERRIE` alone does nothing for it: `RDERR` has its own enable
    // (RM0351 Table 16).
    unlock(&flash);
    flash.poke(L4_CR, CR_ERRIE).unwrap();
    space
        .read(0x0800_1000, Width::U32, MemAttrs::DEFAULT)
        .unwrap();
    assert!(!irq.is_high(), "ERRIE does not cover RDERR");
    clear_sr(&flash);

    flash.poke(L4_CR, L4_CR_RDERRIE).unwrap();
    space
        .read(0x0800_1000, Width::U32, MemAttrs::DEFAULT)
        .unwrap();
    assert!(irq.is_high(), "RDERRIE does");
    clear_sr(&flash);
    assert!(!irq.is_high());
}

#[test]
fn a_debug_read_of_a_pcrop_area_gets_nothing_and_moves_nothing() {
    let flash = l4_pcrop(0x200, 0x21f, true);
    flash
        .load_image(0x1000, &0x1234_5678u32.to_le_bytes())
        .unwrap();
    let space = mapped(&flash);

    // "all other accesses (DMA, debug and CPU data read, write and erase) are
    // strictly prohibited" — so a monitor sees zeros …
    assert_eq!(
        space
            .read(0x0800_1000, Width::U32, MemAttrs::DEBUG)
            .unwrap(),
        0
    );
    // … and no status bit moved, which is the debug invariant
    // (`ROADMAP.md` §15, invariant 5).
    assert_eq!(sr(&flash), 0, "a debug access never sets RDERR");
}

#[test]
fn a_pcrop_area_cannot_be_programmed_or_erased() {
    let flash = l4_pcrop(0x200, 0x21f, true);
    unlock(&flash);

    // "Any PCROP protected address is also write protected and any write
    // access to one of these addresses will trigger WRPERR" (§3.5.2).
    flash.poke(L4_CR, CR_PG).unwrap();
    flash.store(0x1000, &0u32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash) & SR_WRPERR, SR_WRPERR);
    assert_eq!(word(&flash, 0x1000), 0xffff_ffff);
    clear_sr(&flash);

    // "Any PCROP area is also erase protected" — and the protection is by
    // page, "including the page containing the start address and the end
    // address of this zone": bytes 0x1000..0x1100 are in page 2.
    flash.poke(L4_CR, L4_CR_PER | (2 << 3) | CR_STRT).unwrap();
    assert_eq!(sr(&flash) & SR_WRPERR, SR_WRPERR);
    clear_sr(&flash);

    // And "a software mass erase cannot be performed if one zone is PCROP
    // protected": the erase asks about the whole bank, which contains it.
    flash.poke(L4_CR, L4_CR_MER1 | CR_STRT).unwrap();
    assert_eq!(sr(&flash) & SR_WRPERR, SR_WRPERR);
    clear_sr(&flash);

    // Page 1 is outside the area and erases normally.
    flash.poke(L4_CR, L4_CR_PER | (1 << 3) | CR_STRT).unwrap();
    assert_eq!(sr(&flash) & SR_WRPERR, 0);
    settle(&flash);
    assert_eq!(sr(&flash) & SR_EOP, SR_EOP);
}

#[test]
fn a_pcrop_area_may_grow_but_never_shrink() {
    let flash = l4_pcrop(0x200, 0x21f, true);
    unlock(&flash);
    opt_unlock(&flash);

    // "If the user options modification tries to clear PCROP or to decrease
    // the PCROP area … PCROP area stays unchanged" (§3.5.2).
    flash.poke(L4_PCROP1SR, 0x208).unwrap();
    assert_eq!(flash.peek(L4_PCROP1SR), 0x200, "a later start is a shrink");
    flash.poke(L4_PCROP1ER, 0x210).unwrap();
    assert_eq!(
        flash.peek(L4_PCROP1ER) & 0xffff,
        0x21f,
        "an earlier end is a shrink"
    );
    // Clearing it outright — the factory "start above end" — is the same
    // request, and is refused the same way.
    flash.poke(L4_PCROP1SR, 0xffff).unwrap();
    assert_eq!(flash.peek(L4_PCROP1SR), 0x200);

    // "On the contrary, it is possible to increase the PCROP area."
    flash.poke(L4_PCROP1SR, 0x100).unwrap();
    assert_eq!(flash.peek(L4_PCROP1SR), 0x100);
    flash.poke(L4_PCROP1ER, 0x2ff).unwrap();
    assert_eq!(flash.peek(L4_PCROP1ER) & 0xffff, 0x2ff);
    assert_eq!(
        flash.peek(L4_PCROP1ER) & L4_PCROP_RDP,
        L4_PCROP_RDP,
        "PCROP_RDP is set-only, and a write that omitted it did not clear it"
    );
}

#[test]
fn rdp_level_1_shuts_the_debugger_out_of_the_array() {
    for variant in [Variant::F4, Variant::L4] {
        let flash = with_rdp(variant, 0x55);
        flash.load_image(0, &0x1234_5678u32.to_le_bytes()).unwrap();
        let space = mapped(&flash);

        // "In debug mode … a read or write access to the Flash generates a bus
        // error" (RM0351 §3.5.1; RM0090 §3.6.3).
        assert_eq!(
            space.read(0x0800_0000, Width::U32, MemAttrs::DEBUG),
            Err(BusError::Protected)
        );
        assert_eq!(
            space.write(0x0800_0000, Width::U32, 0, MemAttrs::DEBUG),
            Err(BusError::Protected),
            "the loader's door is exactly the door read protection closes"
        );

        // The guest's own code is unaffected: "Code executing in user mode
        // (Boot Flash) can access Flash main memory … with all operations."
        assert_eq!(
            space
                .read(0x0800_0000, Width::U32, MemAttrs::DEFAULT)
                .unwrap(),
            0x1234_5678
        );
        assert_eq!(
            space.read(0x0800_0000, Width::U32, fetch()).unwrap(),
            0x1234_5678
        );
    }

    // Level 0 is the part everybody ships: the debugger reads it.
    let flash = with_rdp(Variant::L4, 0xaa);
    flash.load_image(0, &0x1234_5678u32.to_le_bytes()).unwrap();
    let space = mapped(&flash);
    assert_eq!(
        space
            .read(0x0800_0000, Width::U32, MemAttrs::DEBUG)
            .unwrap(),
        0x1234_5678
    );
}

#[test]
fn rdp_level_1_refuses_to_program_while_a_debugger_has_the_core() {
    // The half of "debug mode" that no access attribute carries: an ordinary
    // guest store, made while something has the core stopped (RM0351 §3.5.3).
    let flash = with_rdp(Variant::L4, 0x55);
    unlock(&flash);

    Device::debug_halt(&flash, true);
    flash.poke(L4_CR, CR_PG).unwrap();
    flash.store(0x800, &0u32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash) & SR_WRPERR, SR_WRPERR);
    assert_eq!(word(&flash, 0x800), 0xffff_ffff);
    clear_sr(&flash);

    flash.poke(L4_CR, L4_CR_PER | (1 << 3) | CR_STRT).unwrap();
    assert_eq!(sr(&flash) & SR_WRPERR, SR_WRPERR, "nor an erase");
    clear_sr(&flash);

    // The debugger lets go, and the same sequence programs.
    Device::debug_halt(&flash, false);
    flash.poke(L4_CR, CR_PG).unwrap();
    flash.store(0x800, &0u32.to_le_bytes()).unwrap();
    flash.store(0x804, &0u32.to_le_bytes()).unwrap();
    settle(&flash);
    assert_eq!(sr(&flash) & SR_WRPERR, 0);
    assert_eq!(word(&flash, 0x800), 0);

    // At level 0 a debugger may sit there all day.
    let flash = l4();
    unlock(&flash);
    Device::debug_halt(&flash, true);
    flash.poke(L4_CR, CR_PG).unwrap();
    flash.store(0x800, &0u32.to_le_bytes()).unwrap();
    flash.store(0x804, &0u32.to_le_bytes()).unwrap();
    settle(&flash);
    assert_eq!(sr(&flash) & SR_WRPERR, 0);
    assert_eq!(word(&flash, 0x800), 0);
}

#[test]
fn dropping_rdp_from_level_1_to_level_0_mass_erases_the_array() {
    for variant in [Variant::F4, Variant::L4] {
        let flash = with_rdp(variant, 0x55);
        flash
            .load_image(0x2000, &0x1234_5678u32.to_le_bytes())
            .unwrap();
        let optr = if variant.is_f4() { F4_OPTCR } else { L4_OPTR };
        unlock(&flash);
        opt_unlock(&flash);

        // Another option byte, *committed*, to prove the rest survives the
        // erase: "The other option bytes including write protections remain
        // unchanged from before the mass-erase operation" (RM0090 §3.6.3), and
        // "the user options except PCROP protection are set to their previous
        // values" (RM0351 §3.5.1) — previous meaning as programmed, so an
        // uncommitted shadow write is not what survives.
        if variant.is_f4() {
            let value = flash.peek(F4_OPTCR) & !(1 << (16 + 3));
            flash.poke(F4_OPTCR, value | F4_OPTCR_OPTSTRT).unwrap();
        } else {
            flash.poke(L4_WRP1AR, 4 | (7 << 16)).unwrap();
            flash.poke(L4_CR, L4_CR_OPTSTRT).unwrap();
        }
        settle(&flash);
        clear_sr(&flash);

        // "programming the protection option byte (RDP) to Level 0 causes the
        // Flash memory … to be mass-erased" (RM0090 §3.6.3, RM0351 §3.5.1).
        let level0 = if variant.is_f4() {
            (flash.peek(F4_OPTCR) & !(0xff << 8)) | (0xaa << 8)
        } else {
            (flash.peek(L4_OPTR) & !0xff) | 0xaa
        };
        flash.poke(optr, level0).unwrap();
        if variant.is_f4() {
            flash.poke(F4_OPTCR, level0 | F4_OPTCR_OPTSTRT).unwrap();
        } else {
            flash.poke(L4_CR, L4_CR_OPTSTRT).unwrap();
        }
        assert_eq!(sr(&flash) & SR_BSY, SR_BSY, "the erase takes time");
        settle(&flash);
        assert_eq!(sr(&flash) & SR_EOP, SR_EOP);

        assert!(
            flash.contents().iter().all(|&b| b == 0xff),
            "the user code area is cleared before the protection is removed"
        );
        Device::reset(&flash, ResetKind::Warm);
        let (mask, want) = if variant.is_f4() {
            (0xff00, 0xaa00)
        } else {
            (0xff, 0xaa)
        };
        assert_eq!(
            flash.peek(optr) & mask,
            want,
            "and the part is at level 0 afterwards"
        );
        if variant.is_f4() {
            assert_eq!(
                flash.peek(F4_OPTCR) & (1 << (16 + 3)),
                0,
                "the other option bytes remain unchanged"
            );
        } else {
            assert_eq!(flash.peek(L4_WRP1AR), 4 | (7 << 16));
        }

        // A debugger may read it now.
        let space = mapped(&flash);
        assert_eq!(
            space
                .read(0x0800_0000, Width::U32, MemAttrs::DEBUG)
                .unwrap(),
            0xffff_ffff
        );
    }
}

#[test]
fn a_cleared_pcrop_rdp_turns_the_mass_erase_into_a_partial_one() {
    // "If the bit PCROP_RDP is cleared … the full mass erase is replaced by a
    // partial mass erase that is successive page erases … except for the pages
    // protected by PCROP" (RM0351 §3.5.1).
    let flash = l4_pcrop(0x200, 0x21f, false);
    unlock(&flash);
    opt_unlock(&flash);
    // Arm level 1 the way a part in the field is: through the option bytes.
    flash
        .poke(L4_OPTR, (flash.peek(L4_OPTR) & !0xff) | 0x55)
        .unwrap();
    flash.poke(L4_CR, L4_CR_OPTSTRT).unwrap();
    settle(&flash);
    clear_sr(&flash);

    flash
        .load_image(0x1000, &0xaaaa_aaaau32.to_le_bytes())
        .unwrap();
    flash
        .load_image(0x4000, &0xbbbb_bbbbu32.to_le_bytes())
        .unwrap();

    flash
        .poke(L4_OPTR, (flash.peek(L4_OPTR) & !0xff) | 0xaa)
        .unwrap();
    flash.poke(L4_CR, L4_CR_OPTSTRT).unwrap();
    settle(&flash);

    assert_eq!(
        word(&flash, 0x1000),
        0xaaaa_aaaa,
        "the PCROP page is kept, which is what PCROP_RDP is for"
    );
    assert_eq!(word(&flash, 0x4000), 0xffff_ffff, "everything else went");
    assert_eq!(
        flash.peek(L4_PCROP1SR),
        0x200,
        "and PCROP itself survives a partial erase"
    );
}

#[test]
fn a_full_regression_erase_disables_pcrop() {
    let flash = l4_pcrop(0x200, 0x21f, true);
    unlock(&flash);
    opt_unlock(&flash);
    flash
        .poke(L4_OPTR, (flash.peek(L4_OPTR) & !0xff) | 0x55)
        .unwrap();
    flash.poke(L4_CR, L4_CR_OPTSTRT).unwrap();
    settle(&flash);
    clear_sr(&flash);

    flash
        .poke(L4_OPTR, (flash.peek(L4_OPTR) & !0xff) | 0xaa)
        .unwrap();
    flash.poke(L4_CR, L4_CR_OPTSTRT).unwrap();
    settle(&flash);

    // "Deactivation of PCROP can only occur when the RDP is changing from
    // level 1 to level 0", and `PCROP_RDP` "is reset after a full mass erase"
    // (§3.5.2, §3.7.10).
    assert_eq!(flash.peek(L4_PCROP1SR), 0xffff);
    assert_eq!(flash.peek(L4_PCROP1ER), 0);
    let space = mapped(&flash);
    assert_eq!(
        space
            .read(0x0800_1000, Width::U32, MemAttrs::DEFAULT)
            .unwrap(),
        0xffff_ffff,
        "the area reads as ordinary erased flash again"
    );
}

#[test]
fn read_protection_level_2_is_permanent() {
    let flash = l4();
    unlock(&flash);
    opt_unlock(&flash);

    // 0 → 2 directly, which erases nothing: "When the protection level is
    // increased (0->1, 1->2, 0->2) there is no mass erase."
    flash
        .load_image(0x2000, &0x1234_5678u32.to_le_bytes())
        .unwrap();
    flash
        .poke(L4_OPTR, (flash.peek(L4_OPTR) & !0xff) | 0xcc)
        .unwrap();
    flash.poke(L4_CR, L4_CR_OPTSTRT).unwrap();
    settle(&flash);
    assert_eq!(word(&flash, 0x2000), 0x1234_5678);
    clear_sr(&flash);

    // "Thus, the level 2 cannot be removed at all: it is an irreversible
    // operation. When attempting to modify the options bytes, the protection
    // error flag WRPERR is set" (RM0351 §3.5.1).
    flash
        .poke(L4_OPTR, (flash.peek(L4_OPTR) & !0xff) | 0xaa)
        .unwrap();
    assert_eq!(sr(&flash) & SR_WRPERR, SR_WRPERR);
    assert_eq!(flash.peek(L4_OPTR) & 0xff, 0xcc, "the shadow did not move");
    clear_sr(&flash);

    flash.poke(L4_CR, L4_CR_OPTSTRT).unwrap();
    assert_eq!(sr(&flash) & SR_WRPERR, SR_WRPERR);
    assert_eq!(sr(&flash) & SR_BSY, 0, "and nothing was started");
    clear_sr(&flash);

    Device::reset(&flash, ResetKind::Cold);
    assert_eq!(flash.peek(L4_OPTR) & 0xff, 0xcc, "a reset does not help");

    // An F4 refuses the same write silently: RM0090 §3.6.3 says the option
    // bytes "can no longer be changed" and names no flag for the attempt.
    let flash = with_rdp(Variant::F4, 0xcc);
    unlock(&flash);
    opt_unlock(&flash);
    let before = flash.peek(F4_OPTCR);
    flash
        .poke(F4_OPTCR, (before & !(0xff << 8)) | (0xaa << 8))
        .unwrap();
    assert_eq!(flash.peek(F4_OPTCR), before);
    assert_eq!(sr(&flash), 0);
}

/// The geometry a loader is told about, which has to be the part's own: GDB
/// aligns every `vFlashErase` to the blocksize declared here, so a single
/// blocksize over unequal sectors would have it erase ranges the silicon
/// cannot.
#[test]
fn the_published_erase_geometry_is_the_part_s_own() {
    let layout = Program {
        shared: Arc::clone(&f4().shared),
    }
    .flash_layout()
    .expect("an F4 array is programmable by a loader");
    assert_eq!(layout.erased, 0xff, "RM0090 §3.6.3: an erased cell is ones");
    // RM0090 Table 5: four of 16 KiB, one of 64 KiB, seven of 128 KiB.
    assert_eq!(
        layout.blocks,
        alloc::vec![
            EraseBlocks {
                offset: 0,
                length: 4 * 16 * 1024,
                blocksize: 16 * 1024,
            },
            EraseBlocks {
                offset: 64 * 1024,
                length: 64 * 1024,
                blocksize: 64 * 1024,
            },
            EraseBlocks {
                offset: 128 * 1024,
                length: 7 * 128 * 1024,
                blocksize: 128 * 1024,
            },
        ]
    );
    // The whole megabyte is covered, with no gap and no overlap.
    let covered: u64 = layout.blocks.iter().map(|b| b.length).sum();
    assert_eq!(covered, F4_SIZE);

    // The L4's pages are uniform (RM0351 §3.2), both banks alike, so it is one
    // run whatever `DUALBANK` says.
    let l4 = l4();
    let page = l4.shared.page;
    let layout = Program {
        shared: Arc::clone(&l4.shared),
    }
    .flash_layout()
    .expect("an L4 array is programmable too");
    assert_eq!(
        layout.blocks,
        alloc::vec![EraseBlocks {
            offset: 0,
            length: L4_SIZE,
            blocksize: page,
        }]
    );
}

// ---------------------------------------------------------------------------
// The U5 (RM0456 §7; offsets and bits from ST CMSIS `stm32u585xx.h`)
// ---------------------------------------------------------------------------

/// A 2 MiB STM32U585: two banks of 1 MiB, 8 KiB pages.
const U5_SIZE: u64 = 2 * 1024 * 1024;

fn u5() -> Flash {
    build(Variant::U5, U5_SIZE, None)
}

/// Store one quad-word as HAL's `FLASH_Program_QuadWord` does: four word
/// writes, lowest address first.
fn u5_quad(flash: &Flash, offset: u64, words: [u32; 4]) {
    for (i, w) in words.iter().enumerate() {
        flash
            .store(offset + 4 * i as u64, &w.to_le_bytes())
            .unwrap();
    }
}

#[test]
fn a_u5_comes_out_of_reset_locked_with_tzen_clear_and_rdp_level_0() {
    let flash = u5();
    assert_eq!(flash.peek(U5_NSCR), 0xc000_0000, "LOCK and OPTLOCK");
    assert_eq!(flash.peek(ACR), 0);
    assert_eq!(flash.peek(U5_NSSR), 0);
    let optr = flash.peek(U5_OPTR);
    assert_eq!(optr & 0xff, 0xaa, "RDP level 0");
    assert_eq!(optr & U5_OPTR_TZEN, 0, "TrustZone off");
    assert_ne!(optr & (1 << 21), 0, "DUALBANK");
    assert_eq!(flash.peek(U5_NSBOOTADD0R) & U5_BOOTADD_MASK, 0x0800_0000);
    assert_eq!(
        Device::region(&flash, "regs").map(|r| r.len()),
        Some(0x110),
        "FLASH_TypeDef runs to PRIVBB2R8 at +0x10C"
    );
    // A board cannot ask for TrustZone, and a U5 has no PCROP.
    let props = Props::new()
        .with("variant", Value::Str(String::from("u5")))
        .with("size", Value::Uint(U5_SIZE))
        .with("optr", Value::Uint(0x9fef_f8aa));
    assert!(Flash::new(&props).is_err());
    let props = Props::new()
        .with("variant", Value::Str(String::from("u5")))
        .with("size", Value::Uint(U5_SIZE))
        .with("pcrop1sr", Value::Uint(0));
    assert!(Flash::new(&props).is_err());
    // 4 MiB is 256 pages a bank, a U5G9's `PNB[7:0]`; 8 MiB is past it.
    let props = Props::new()
        .with("variant", Value::Str(String::from("u5")))
        .with("size", Value::Uint(2 * U5_SIZE));
    assert!(Flash::new(&props).is_ok());
    let props = Props::new()
        .with("variant", Value::Str(String::from("u5")))
        .with("size", Value::Uint(4 * U5_SIZE));
    assert!(Flash::new(&props).is_err());
}

#[test]
fn the_u5_key_sequences_unlock_and_a_wrong_key_is_a_bus_error_until_reset() {
    let flash = u5();
    unlock(&flash);
    assert!(flash.unlocked());
    assert_eq!(flash.peek(U5_NSKEYR), 0, "the key register is write-only");
    opt_unlock(&flash);
    assert_eq!(flash.peek(U5_NSCR) & L4_CR_OPTLOCK, 0);
    // Setting OPTLOCK leaves LOCK alone on a U5.
    flash.poke(U5_NSCR, L4_CR_OPTLOCK).unwrap();
    assert!(flash.unlocked());

    let flash = u5();
    flash.poke(U5_NSKEYR, 0x1234_5678).unwrap();
    assert_eq!(flash.poke(U5_NSKEYR, KEY1), Err(BusError::BadAccess));
    Device::reset(&flash, ResetKind::Warm);
    unlock(&flash);
    assert!(flash.unlocked(), "a reset clears the key error");
}

#[test]
fn a_u5_quad_word_is_four_words_and_wdw_says_the_buffer_is_waiting() {
    let flash = u5();
    let irq = probe(&flash, IRQ_PIN);
    unlock(&flash);
    flash.poke(U5_NSCR, CR_PG | CR_EOPIE).unwrap();
    let words: [u32; 4] = [0x1111_1111, 0x2222_2222, 0x3333_3333, 0x4444_4444];
    for (i, w) in words.iter().enumerate().take(3) {
        flash.store(0x100 + 4 * i as u64, &w.to_le_bytes()).unwrap();
        assert_eq!(
            sr(&flash),
            U5_SR_WDW,
            "waiting for the rest of the quad-word"
        );
    }
    assert_eq!(
        word(&flash, 0x100),
        0xffff_ffff,
        "nothing is programmed yet"
    );
    flash.store(0x10c, &words[3].to_le_bytes()).unwrap();
    assert_eq!(sr(&flash), SR_BSY, "the fourth word starts the program");
    settle(&flash);
    assert_eq!(sr(&flash), SR_EOP);
    assert!(irq.is_high(), "EOPIE");
    for (i, w) in words.iter().enumerate() {
        assert_eq!(word(&flash, 0x100 + 4 * i as u64), *w);
    }
    clear_sr(&flash);
    assert!(!irq.is_high());

    // The words may arrive in any order within the quad-word, and without
    // EOPIE no EOP is set at all.
    flash.poke(U5_NSCR, CR_PG).unwrap();
    for i in [3u64, 1, 0, 2] {
        flash
            .store(0x200 + 4 * i, &(i as u32).to_le_bytes())
            .unwrap();
    }
    settle(&flash);
    assert_eq!(sr(&flash), 0, "EOP needs EOPIE on a U5");
    assert_eq!(word(&flash, 0x20c), 3);
}

#[test]
fn a_u5_refuses_a_programmed_quad_word_but_allows_zeroing_it() {
    let flash = u5();
    unlock(&flash);
    flash.poke(U5_NSCR, CR_PG).unwrap();
    u5_quad(&flash, 0x40, [0x0f0f_0f0f; 4]);
    settle(&flash);
    u5_quad(&flash, 0x40, [0x0000_0f0f; 4]);
    assert_eq!(sr(&flash) & SR_PROGERR, SR_PROGERR);
    assert_eq!(sr(&flash) & SR_OPERR, 0, "OPERR only with ERRIE");
    assert_eq!(word(&flash, 0x40), 0x0f0f_0f0f, "nothing was programmed");

    // An uncleared program error makes the next program a sequence error.
    u5_quad(&flash, 0x80, [0; 4]);
    assert_eq!(sr(&flash) & SR_PGSERR, SR_PGSERR);
    assert_eq!(word(&flash, 0x80), 0xffff_ffff);
    clear_sr(&flash);

    // All zeroes is allowed over programmed cells.
    u5_quad(&flash, 0x40, [0; 4]);
    settle(&flash);
    assert_eq!(sr(&flash) & U5_ERRORS, 0);
    assert_eq!(word(&flash, 0x40), 0);
}

#[test]
fn a_u5_rejects_narrow_stores_stray_quad_words_and_a_clear_pg() {
    let flash = u5();
    let irq = probe(&flash, IRQ_PIN);
    unlock(&flash);
    flash.poke(U5_NSCR, CR_PG | CR_ERRIE).unwrap();
    flash.store(0x0, &[0u8; 2]).unwrap();
    assert_eq!(sr(&flash), L4_SR_SIZERR | SR_OPERR);
    assert!(irq.is_high(), "ERRIE");
    clear_sr(&flash);

    // A word into another quad-word while one is half-filled.
    flash.store(0x10, &0u32.to_le_bytes()).unwrap();
    flash.store(0x24, &0u32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash), SR_PGAERR | SR_OPERR, "and WDW is gone");
    clear_sr(&flash);
    assert_eq!(word(&flash, 0x10), 0xffff_ffff);

    flash.poke(U5_NSCR, 0).unwrap();
    flash.store(0x30, &0u32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash) & SR_PGSERR, SR_PGSERR, "PG clear");
}

#[test]
fn a_u5_burst_programs_eight_quad_words_at_once() {
    let flash = u5();
    unlock(&flash);
    flash.poke(U5_NSCR, CR_PG | U5_CR_BWR).unwrap();
    for i in 0..32u32 {
        flash
            .store(0x400 + 4 * u64::from(i), &i.to_le_bytes())
            .unwrap();
        if i < 31 {
            assert_eq!(sr(&flash), U5_SR_WDW);
        }
    }
    assert_eq!(sr(&flash), SR_BSY);
    settle(&flash);
    for i in 0..32u32 {
        assert_eq!(word(&flash, 0x400 + 4 * u64::from(i)), i);
    }
}

#[test]
fn a_u5_page_erase_takes_8_kib_of_the_bank_bker_names() {
    let flash = u5();
    flash
        .load_image(0, &alloc::vec![0u8; U5_SIZE as usize])
        .unwrap();
    unlock(&flash);
    flash
        .poke(U5_NSCR, L4_CR_PER | L4_CR_BKER | (3 << 3) | CR_STRT)
        .unwrap();
    assert_eq!(sr(&flash) & SR_BSY, SR_BSY);
    settle(&flash);
    let contents = flash.contents();
    let page = (U5_SIZE / 2 + 3 * U5_PAGE) as usize;
    assert!(contents[page..page + 8192].iter().all(|&b| b == 0xff));
    assert_eq!(contents[page - 1], 0);
    assert_eq!(contents[page + 8192], 0);
    assert!(contents[..U5_SIZE as usize / 2].iter().all(|&b| b == 0));

    // A 1 MiB U575 puts bank 2 at 512 KiB.
    let small = build(Variant::U5, U5_SIZE / 2, None);
    small
        .load_image(0, &alloc::vec![0u8; (U5_SIZE / 2) as usize])
        .unwrap();
    unlock(&small);
    small
        .poke(U5_NSCR, L4_CR_PER | L4_CR_BKER | CR_STRT)
        .unwrap();
    settle(&small);
    let contents = small.contents();
    assert!(
        contents[512 * 1024..512 * 1024 + 8192]
            .iter()
            .all(|&b| b == 0xff)
    );
    assert_eq!(contents[0], 0);
    // Page 64 is past a 512 KiB bank.
    small
        .poke(U5_NSCR, L4_CR_PER | (64 << 3) | CR_STRT)
        .unwrap();
    assert_eq!(sr(&small) & SR_PGSERR, SR_PGSERR);
}

#[test]
fn a_4_mib_u5_counts_256_pages_a_bank_in_eight_bit_page_fields() {
    // `stm32u5g9xx.h`: `FLASH_NSCR_PNB_Msk` is 0xFF << 3, the watermark and
    // WRP page fields 0xFF.
    let size = 2 * U5_SIZE;
    let flash = build(Variant::U5, size, None);
    flash
        .load_image(0, &alloc::vec![0u8; size as usize])
        .unwrap();
    unlock(&flash);
    flash
        .poke(U5_NSCR, L4_CR_PER | L4_CR_BKER | (200 << 3) | CR_STRT)
        .unwrap();
    settle(&flash);
    assert_eq!(sr(&flash) & SR_PGSERR, 0);
    let page = (size / 2 + 200 * U5_PAGE) as usize;
    let contents = flash.contents();
    assert!(contents[page..page + 8192].iter().all(|&b| b == 0xff));
    assert_eq!(contents[page - 1], 0);
    // The factory "no area": a start page of 0xFF above an end of 0.
    assert_eq!(flash.peek(U5_WRP1AR), 0x8000_00ff);
    assert_eq!(flash.peek(U5_SECWM2R1), 0x0000_00ff);
    // With TZEN, every page of both banks is Secure: 0..=0xFF.
    let tz = Flash::new(
        &Props::new()
            .with("variant", Value::Str(String::from("u5")))
            .with("size", Value::Uint(size))
            .with("tzen", Value::Bool(true)),
    )
    .expect("a 4 MiB TrustZone U5");
    assert_eq!(tz.peek(U5_SECWM1R1), 0x00ff_0000);
}

#[test]
fn hal_s_back_to_back_bank_erases_erase_the_whole_u5() {
    let flash = u5();
    flash
        .load_image(0, &alloc::vec![0u8; U5_SIZE as usize])
        .unwrap();
    unlock(&flash);
    // `FLASH_MassErase(FLASH_BANK_BOTH)`: two read-modify-writes, no wait.
    flash.poke(U5_NSCR, L4_CR_MER1 | CR_STRT).unwrap();
    let cr = flash.peek(U5_NSCR);
    flash.poke(U5_NSCR, cr | L4_CR_MER2 | CR_STRT).unwrap();
    assert_eq!(sr(&flash) & U5_ERRORS, 0, "not a sequence error");
    settle(&flash);
    assert!(flash.contents().iter().all(|&b| b == 0xff));

    // One bank alone leaves the other.
    let flash = u5();
    flash
        .load_image(0, &alloc::vec![0u8; U5_SIZE as usize])
        .unwrap();
    unlock(&flash);
    flash.poke(U5_NSCR, L4_CR_MER2 | CR_STRT).unwrap();
    settle(&flash);
    let contents = flash.contents();
    assert!(contents[..U5_SIZE as usize / 2].iter().all(|&b| b == 0));
    assert!(contents[U5_SIZE as usize / 2..].iter().all(|&b| b == 0xff));
}

#[test]
fn a_u5_wrp_area_refuses_program_and_erase() {
    let flash = u5();
    unlock(&flash);
    opt_unlock(&flash);
    // Bank 2, pages 2..=3.
    flash.poke(U5_WRP2AR, 0x8003_0002).unwrap();
    assert_eq!(flash.peek(U5_WRP2AR), 0x8003_0002);
    flash.poke(U5_NSCR, CR_PG).unwrap();
    u5_quad(&flash, U5_SIZE / 2 + 2 * U5_PAGE, [0; 4]);
    assert_eq!(sr(&flash) & SR_WRPERR, SR_WRPERR);
    clear_sr(&flash);
    flash.poke(U5_NSCR, 0).unwrap();
    flash.poke(U5_NSCR, L4_CR_MER2 | CR_STRT).unwrap();
    assert_eq!(sr(&flash) & SR_WRPERR, SR_WRPERR);
    clear_sr(&flash);
    // The same page in bank 1 is not protected.
    flash.poke(U5_NSCR, CR_PG).unwrap();
    u5_quad(&flash, 2 * U5_PAGE, [0; 4]);
    settle(&flash);
    assert_eq!(sr(&flash) & U5_ERRORS, 0);
}

#[test]
fn u5_option_bytes_commit_with_optstrt_and_load_with_obl_launch() {
    /// `OPTR.nBOOT0` (`FLASH_OPTR_nBOOT0_Pos` = 27).
    const NBOOT0: u32 = 1 << 27;
    let flash = u5();
    let reset = probe(&flash, RESET_PIN);
    // Locked: the write does nothing.
    flash.poke(U5_OPTR, 0).unwrap();
    assert_eq!(flash.peek(U5_OPTR), 0x1fef_f8aa);

    unlock(&flash);
    opt_unlock(&flash);
    let before = flash.peek(U5_OPTR);
    // TZEN cannot be set; everything else defined can.
    flash
        .poke(U5_OPTR, (before & !NBOOT0) | U5_OPTR_TZEN)
        .unwrap();
    assert_eq!(flash.peek(U5_OPTR), before & !NBOOT0);
    flash.poke(U5_NSBOOTADD0R, 0x0810_0000).unwrap();
    assert_eq!(
        flash.peek(U5_NSBOOTADD0R),
        0x0810_007f,
        "reserved bits kept"
    );

    flash.poke(U5_NSCR, L4_CR_OPTSTRT | CR_EOPIE).unwrap();
    assert_eq!(sr(&flash) & SR_BSY, SR_BSY);
    settle(&flash);
    assert_eq!(sr(&flash) & SR_EOP, SR_EOP);

    assert!(flash.poke(U5_NSCR, L4_CR_OBL_LAUNCH).unwrap());
    assert_eq!(reset.rising_edges(), 1);
    Device::reset(&flash, ResetKind::Warm);
    assert_eq!(flash.peek(U5_OPTR) & NBOOT0, 0, "committed");
    assert_eq!(flash.peek(U5_NSBOOTADD0R), 0x0810_007f);
    assert_eq!(flash.peek(U5_NSCR), 0xc000_0000);
}

#[test]
fn the_u5_secure_registers_are_raz_wi_on_a_tzen_0_part() {
    let flash = u5();
    unlock(&flash);
    for offset in [U5_SECKEYR, 0x24, 0x2c, 0x80, 0xa0, 0xc0] {
        flash.poke(offset, 0xffff_ffff).unwrap();
        assert_eq!(flash.peek(offset), 0, "{offset:#x}");
    }
    flash.poke(U5_PRIVCFGR, 0xffff_ffff).unwrap();
    assert_eq!(flash.peek(U5_PRIVCFGR), 0b11);
    flash.poke(ACR, 0xffff_ffff).unwrap();
    assert_eq!(flash.peek(ACR), U5_ACR_MASK, "PDREQx are not kept");
    assert_eq!(flash.latency(), 15);
}

#[test]
fn a_u5_debug_access_never_moves_the_write_buffer() {
    let flash = u5();
    unlock(&flash);
    flash.poke(U5_NSCR, CR_PG).unwrap();
    flash.store(0x0, &0u32.to_le_bytes()).unwrap();
    let before = sr(&flash);
    // A debugger poking the array goes through the loader's door.
    Program {
        shared: Arc::clone(&flash.shared),
    }
    .write(0x1000, &0u32.to_le_bytes(), MemAttrs::DEBUG)
    .unwrap();
    assert_eq!(word(&flash, 0x1000), 0);
    let mut buf = [0u8; 4];
    Registers {
        shared: Arc::clone(&flash.shared),
    }
    .read(U5_NSSR, &mut buf, MemAttrs::DEBUG)
    .unwrap();
    assert_eq!(u32::from_le_bytes(buf), before);
    assert_eq!(sr(&flash), U5_SR_WDW, "the half-filled quad-word is intact");
    // And it still completes.
    for i in 1..4u64 {
        flash.store(4 * i, &0u32.to_le_bytes()).unwrap();
    }
    assert_eq!(sr(&flash), SR_BSY);
}

#[test]
fn a_u5_snapshot_round_trips_a_half_filled_quad_word() {
    let saved = u5();
    unlock(&saved);
    saved.poke(U5_NSCR, CR_PG | CR_EOPIE).unwrap();
    u5_quad(&saved, 0x2000, [1, 2, 3, 4]);
    settle(&saved);
    clear_sr(&saved);
    saved.store(0x3000, &0xaaaa_5555u32.to_le_bytes()).unwrap();
    saved.store(0x3008, &0x1234_5678u32.to_le_bytes()).unwrap();

    let bytes = save(&saved);
    let restored = u5();
    restore(&restored, &bytes);
    assert_eq!(save(&restored), bytes, "identical state");
    assert_eq!(word(&restored, 0x2004), 2);
    assert_eq!(sr(&restored), U5_SR_WDW);

    restored.store(0x3004, &7u32.to_le_bytes()).unwrap();
    restored.store(0x300c, &9u32.to_le_bytes()).unwrap();
    settle(&restored);
    assert_eq!(word(&restored, 0x3000), 0xaaaa_5555);
    assert_eq!(word(&restored, 0x3008), 0x1234_5678);
    assert_eq!(word(&restored, 0x300c), 9);

    // And a running burst survives too, all 128 bytes of it.
    let saved = u5();
    unlock(&saved);
    saved.poke(U5_NSCR, CR_PG | U5_CR_BWR).unwrap();
    for i in 0..32u32 {
        saved
            .store(0x4000 + 4 * u64::from(i), &(!i).to_le_bytes())
            .unwrap();
    }
    let bytes = save(&saved);
    let restored = u5();
    restore(&restored, &bytes);
    assert_eq!(save(&restored), bytes);
    settle(&restored);
    assert_eq!(word(&restored, 0x407c), !31u32);
}

// ---------------------------------------------------------------------------
// The WB (RM0434 §3; offsets and bits from ST CMSIS `stm32wb55xx.h`)
// ---------------------------------------------------------------------------

/// A 1 MiB STM32WB55xG: 256 pages of 4 KiB.
const WB_SIZE: u64 = 1024 * 1024;

/// A WB55 with the default option bytes: the full BLE stack's secure area
/// from page 0xD0.
fn wb() -> Flash {
    build(Variant::Wb, WB_SIZE, None)
}

/// A WB with no secure area at all (`SFR.FSD` set), for the tests that are
/// about the program engine rather than about CPU2.
fn wb_open() -> Flash {
    let props = Props::new()
        .with("variant", Value::Str(String::from("wb")))
        .with("size", Value::Uint(WB_SIZE))
        .with("sfr", Value::Uint(u64::from(WB_SFR_FSD)));
    Flash::new(&props).expect("a WB flash")
}

/// Map the array at its address and read a word through it.
fn wb_read(flash: &Flash, offset: u64, attrs: MemAttrs) -> MemResult<u64> {
    let space = AddressSpace::new("mem", 32).with_unassigned(UnassignedPolicy::FAULT);
    let region = Device::region(flash, "array").expect("the array region");
    space.topology().map(region, 0x0800_0000).unwrap();
    space.read(0x0800_0000 + offset, Width::U32, attrs)
}

/// Program one double word as HAL's `FLASH_Program_DoubleWord` does.
fn wb_double(flash: &Flash, offset: u64, low: u32, high: u32) -> MemResult {
    flash.store(offset, &low.to_le_bytes())?;
    flash.store(offset + 4, &high.to_le_bytes())
}

#[test]
fn a_wb_comes_out_of_reset_as_rm0434_and_the_header_say() {
    let flash = wb();
    assert_eq!(flash.variant(), Variant::Wb);
    assert_eq!(
        Device::region(&flash, "regs").map(|r| r.len()),
        Some(0x88),
        "FLASH_TypeDef runs to SRRVR at +0x84"
    );
    assert_eq!(flash.peek(L4_CR), 0xc000_0000, "LOCK and OPTLOCK");
    assert_eq!(
        flash.peek(ACR),
        0x0000_0600 | WB_ACR_EMPTY,
        "caches on, and an empty part says so"
    );
    assert_eq!(flash.peek(WB_C2ACR), 0x0000_0600);
    let optr = flash.peek(L4_OPTR);
    assert_eq!(optr & 0xff, 0xaa, "RDP level 0");
    assert_ne!(optr & WB_OPTR_ESE, 0, "security enabled: FSD is clear");
    // SFSA = 0xD0 for the full BLE stack on 1 MiB, DDS set; SBRV at SFSA.
    assert_eq!(flash.peek(WB_SFR), WB_SFR_DDS | 0xd0);
    assert_eq!(flash.peek(WB_SRRVR) & 0x3_ffff, 0xd_0000 / 4);
    assert_ne!(
        flash.peek(WB_SRRVR) & (1 << 31),
        0,
        "C2OPT: CPU2 boots from flash"
    );
    assert_eq!(flash.peek(L4_WRP1AR), 0x0000_00ff, "no WRP area");
    // The other sizes ST publishes an install address for.
    for (size, sfsa) in [(0x8_0000u64, 0x5c), (0x4_0000, 0x1c), (0xa_0000, 0x7c)] {
        let flash = build(Variant::Wb, size, None);
        assert_eq!(flash.peek(WB_SFR) & WB_SFR_SFSA, sfsa, "{size:#x}");
    }
    // A WB array is whole 4 KiB pages, at most 256 of them.
    for size in [WB_SIZE + 2048, 2 * WB_SIZE] {
        let props = Props::new()
            .with("variant", Value::Str(String::from("wb")))
            .with("size", Value::Uint(size));
        assert!(Flash::new(&props).is_err(), "{size}");
    }
    // `sfr` is the WB's; `pcrop2sr` is not.
    let props = Props::new()
        .with("variant", Value::Str(String::from("l4")))
        .with("size", Value::Uint(L4_SIZE))
        .with("sfr", Value::Uint(0x1100));
    assert!(Flash::new(&props).is_err());
    let props = Props::new()
        .with("variant", Value::Str(String::from("wb")))
        .with("size", Value::Uint(WB_SIZE))
        .with("pcrop2sr", Value::Uint(0));
    assert!(Flash::new(&props).is_err());
}

#[test]
fn a_wb_key_written_twice_or_wrongly_is_a_bus_error() {
    let flash = wb_open();
    unlock(&flash);
    assert!(flash.unlocked());
    assert_eq!(
        flash.poke(L4_KEYR, KEY1),
        Err(BusError::BadAccess),
        "after unlocking"
    );
    opt_unlock(&flash);
    assert_eq!(flash.poke(L4_OPTKEYR, OPTKEY1), Err(BusError::BadAccess));
    // Setting LOCK sets OPTLOCK with it.
    flash.poke(L4_CR, CR_LOCK).unwrap();
    assert_eq!(
        flash.peek(L4_CR) & (CR_LOCK | L4_CR_OPTLOCK),
        CR_LOCK | L4_CR_OPTLOCK
    );

    let flash = wb_open();
    assert_eq!(flash.poke(L4_KEYR, 0x1234_5678), Err(BusError::BadAccess));
    assert_eq!(
        flash.poke(L4_KEYR, KEY1),
        Err(BusError::BadAccess),
        "until reset"
    );
    Device::reset(&flash, ResetKind::Warm);
    unlock(&flash);
    assert!(flash.unlocked());
}

#[test]
fn a_wb_double_word_sets_cfgbsy_from_the_first_word_and_eop_only_with_eopie() {
    let flash = wb_open();
    unlock(&flash);
    flash.poke(L4_CR, CR_PG).unwrap();
    flash.store(0x1000, &0x1111_2222u32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash), WB_SR_CFGBSY, "the first word is in");
    assert_eq!(
        flash.poke(L4_CR, CR_PG | CR_EOPIE),
        Err(BusError::BadAccess),
        "CR may not change between the two words"
    );
    flash.store(0x1004, &0x3333_4444u32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash), SR_BSY | WB_SR_CFGBSY);
    settle(&flash);
    assert_eq!(sr(&flash), 0, "done, and no EOP without EOPIE");
    assert_eq!(word(&flash, 0x1000), 0x1111_2222);
    assert_eq!(word(&flash, 0x1004), 0x3333_4444);
    // With EOPIE, EOP; zeroing a programmed double word is allowed.
    flash.poke(L4_CR, CR_PG | CR_EOPIE).unwrap();
    wb_double(&flash, 0x1000, 0, 0).unwrap();
    settle(&flash);
    assert_eq!(sr(&flash), SR_EOP);
    assert_eq!(word(&flash, 0x1000), 0);
    clear_sr(&flash);
    // Anything else over a programmed double word is PROGERR, and OPERR only
    // with ERRIE.
    wb_double(&flash, 0x1000, 1, 1).unwrap();
    assert_eq!(sr(&flash), SR_PROGERR);
    // An uncleared program error makes the next program a sequence error.
    flash.store(0x2000, &0u32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash), SR_PROGERR | SR_PGSERR);
    clear_sr(&flash);
    flash.poke(L4_CR, CR_PG | CR_ERRIE).unwrap();
    flash.store(0x2002, &[0, 0]).unwrap();
    assert_eq!(sr(&flash), L4_SR_SIZERR | SR_OPERR);
}

#[test]
fn a_wb_page_erase_is_4_kib_and_a_mass_erase_by_cpu1_is_a_bus_error() {
    let flash = wb_open();
    flash.load_image(0x3000, &[0u8; 0x2000]).unwrap();
    unlock(&flash);
    flash.poke(L4_CR, L4_CR_PER | (4 << 3) | CR_STRT).unwrap();
    assert_eq!(sr(&flash), SR_BSY | WB_SR_CFGBSY);
    settle(&flash);
    assert_eq!(word(&flash, 0x3ffc), 0, "page 3 untouched");
    assert_eq!(word(&flash, 0x4000), 0xffff_ffff);
    assert_eq!(word(&flash, 0x4ffc), 0xffff_ffff);
    // HAL's FLASH_MassErase from CPU1: ignored, and the bus says so.
    flash.load_image(0, &[0u8; 8]).unwrap();
    assert_eq!(
        flash.poke(L4_CR, WB_CR_MER | CR_STRT),
        Err(BusError::Protected)
    );
    settle(&flash);
    assert_eq!(word(&flash, 0), 0, "nothing erased");
    // PER with PG beside it is a sequence error; so is a page past the end.
    flash.poke(L4_CR, L4_CR_PER | CR_PG | CR_STRT).unwrap();
    assert_ne!(sr(&flash) & SR_PGSERR, 0);
    clear_sr(&flash);
    let small = build(Variant::Wb, 0x8_0000, None);
    unlock(&small);
    small
        .poke(L4_CR, L4_CR_PER | (0xff << 3) | CR_STRT)
        .unwrap();
    assert_ne!(sr(&small) & SR_PGSERR, 0, "page 255 of a 512 KiB part");
}

#[test]
fn cpu1_is_shut_out_of_the_wb_secure_area() {
    let flash = wb();
    let secure = 0xd0 * WB_PAGE;
    flash
        .load_image(secure, &0x5157_ac4bu32.to_le_bytes())
        .unwrap();
    flash.load_image(0, &0x2000_8000u32.to_le_bytes()).unwrap();
    // Reads below SFSA are ordinary; reads above it are zeroes and RDERR.
    assert_eq!(wb_read(&flash, 0, MemAttrs::DEFAULT), Ok(0x2000_8000));
    assert_eq!(wb_read(&flash, secure, MemAttrs::DEFAULT), Ok(0));
    assert_ne!(sr(&flash) & L4_SR_RDERR, 0);
    clear_sr(&flash);
    let fetch = MemAttrs::DEFAULT.with_purpose(crate::core::space::AccessPurpose::FETCH);
    assert_eq!(wb_read(&flash, secure, fetch), Ok(0), "no execution either");
    clear_sr(&flash);
    // A debugger is refused outright, and moves no flag.
    assert_eq!(
        wb_read(&flash, secure, MemAttrs::DEBUG),
        Err(BusError::Protected)
    );
    assert_eq!(sr(&flash) & L4_SR_RDERR, 0);
    // A program there is a bus error and writes nothing.
    unlock(&flash);
    flash.poke(L4_CR, CR_PG).unwrap();
    assert_eq!(
        flash.store(secure + 8, &0u32.to_le_bytes()),
        Err(BusError::Protected)
    );
    flash.poke(L4_CR, 0).unwrap();
    // A page erase of a secure page too, with no WRPERR (RM0434 Table 5).
    assert_eq!(
        flash.poke(L4_CR, L4_CR_PER | (0xd0 << 3) | CR_STRT),
        Err(BusError::Protected)
    );
    settle(&flash);
    assert_eq!(sr(&flash) & SR_WRPERR, 0);
    assert_eq!(word(&flash, secure), 0x5157_ac4b, "the stack survives");
    // The page below SFSA is the application's.
    flash
        .poke(L4_CR, L4_CR_PER | (0xcf << 3) | CR_STRT)
        .unwrap();
    settle(&flash);
    // SFR and SRRVR are CPU2's to write.
    assert_eq!(flash.poke(WB_SFR, WB_SFR_FSD), Err(BusError::Protected));
    assert_eq!(flash.poke(WB_SRRVR, 0), Err(BusError::Protected));
    assert_eq!(flash.peek(WB_SFR) & WB_SFR_SFSA, 0xd0);
    // A debugger cannot load there either, though the device's own door can.
    assert_eq!(
        flash.shared.program(secure, &[0; 4], MemAttrs::DEBUG),
        Err(BusError::Protected)
    );
    assert!(flash.load_image(secure, &[1, 2, 3, 4]).is_ok());
}

#[test]
fn a_wb_pes_suspends_a_new_operation_until_it_clears() {
    let flash = wb_open();
    unlock(&flash);
    flash.poke(ACR, WB_ACR_RESET | WB_ACR_PES).unwrap();
    assert_ne!(sr(&flash) & WB_SR_PESD, 0);
    assert_ne!(flash.peek(WB_C2SR) & WB_SR_PESD, 0, "both CPUs see it");
    flash.poke(L4_CR, CR_PG).unwrap();
    wb_double(&flash, 0x100, 0xdead_beef, 0x0bad_f00d).unwrap();
    settle(&flash);
    assert_eq!(sr(&flash), SR_BSY | WB_SR_CFGBSY | WB_SR_PESD, "held back");
    assert_eq!(word(&flash, 0x100), 0xffff_ffff);
    assert_eq!(
        flash.poke(L4_CR, 0),
        Err(BusError::BadAccess),
        "a CR write while PESD holds an operation"
    );
    // CPU2's PES holds it too, and only both clear lets it go.
    flash.poke(WB_C2ACR, WB_ACR_RESET | WB_ACR_PES).unwrap();
    flash.poke(ACR, WB_ACR_RESET).unwrap();
    settle(&flash);
    assert_ne!(sr(&flash) & SR_BSY, 0);
    flash.poke(WB_C2ACR, WB_ACR_RESET).unwrap();
    settle(&flash);
    assert_eq!(sr(&flash), 0);
    assert_eq!(word(&flash, 0x100), 0xdead_beef);
}

#[test]
fn a_wb_wrp_and_pcrop_area_refuse_program_and_erase() {
    let flash = wb_open();
    unlock(&flash);
    opt_unlock(&flash);
    // WRP area A over pages 2..=3; PCROP area A over 2 KiB units 20..=23
    // (pages 10 and 11).
    flash.poke(L4_WRP1AR, (3 << 16) | 2).unwrap();
    flash.poke(WB_PCROP1ASR, 20).unwrap();
    flash.poke(WB_PCROP1AER, WB_PCROP_RDP | 23).unwrap();
    flash.poke(L4_CR, L4_CR_PER | (3 << 3) | CR_STRT).unwrap();
    assert_ne!(sr(&flash) & SR_WRPERR, 0);
    clear_sr(&flash);
    flash.poke(L4_CR, L4_CR_PER | (11 << 3) | CR_STRT).unwrap();
    assert_ne!(sr(&flash) & SR_WRPERR, 0, "PCROP is erase-protected");
    clear_sr(&flash);
    flash.poke(L4_CR, L4_CR_PER | (12 << 3) | CR_STRT).unwrap();
    settle(&flash);
    assert_eq!(sr(&flash) & SR_WRPERR, 0);
    // A PCROP area can grow but not shrink.
    flash.poke(WB_PCROP1AER, 21).unwrap();
    assert_eq!(flash.peek(WB_PCROP1AER), WB_PCROP_RDP | 23);
    flash.poke(WB_PCROP1AER, 30).unwrap();
    assert_eq!(flash.peek(WB_PCROP1AER), WB_PCROP_RDP | 30);
    // Start equal to end protects the whole flash (RM0434 Table 15).
    assert_eq!(ab_pcrop_area(5, 5, WB_SIZE, WB_PCROP_GRAIN), (0, WB_SIZE));
    assert_eq!(ab_pcrop_area(6, 5, WB_SIZE, WB_PCROP_GRAIN), (0, 0));
    assert_eq!(
        ab_pcrop_area(2, 3, WB_SIZE, WB_PCROP_GRAIN),
        (0x1000, 0x1000)
    );
}

#[test]
fn wb_option_bytes_commit_with_optstrt_keep_ese_read_only_and_reload() {
    let flash = wb();
    unlock(&flash);
    opt_unlock(&flash);
    let optr = flash.peek(L4_OPTR);
    // ESE cannot be written; BOR_LEV can.
    flash
        .poke(L4_OPTR, (optr & !WB_OPTR_ESE) | (2 << 9))
        .unwrap();
    assert_ne!(flash.peek(L4_OPTR) & WB_OPTR_ESE, 0);
    flash.poke(WB_IPCCBR, 0xffff_ffff).unwrap();
    assert_eq!(flash.peek(WB_IPCCBR), 0x3fff);
    flash.poke(L4_CR, L4_CR_OPTSTRT).unwrap();
    settle(&flash);
    Device::reset(&flash, ResetKind::Warm);
    assert_eq!((flash.peek(L4_OPTR) >> 9) & 7, 2, "committed");
    assert_eq!(flash.peek(WB_IPCCBR), 0x3fff);
    assert_eq!(flash.peek(WB_SFR) & WB_SFR_SFSA, 0xd0, "SFR untouched");
}

#[test]
fn a_wb_rdp_regression_keeps_the_secure_pages() {
    // RDP level 1 in the option bytes, with the stack installed.
    let props = Props::new()
        .with("variant", Value::Str(String::from("wb")))
        .with("size", Value::Uint(WB_SIZE))
        .with("optr", Value::Uint(0x2d8f_70bb));
    let flash = Flash::new(&props).expect("a WB at RDP 1");
    let secure = 0xd0 * WB_PAGE;
    flash.load_image(0, &[0u8; 16]).unwrap();
    flash.load_image(secure, &[0u8; 16]).unwrap();
    unlock(&flash);
    opt_unlock(&flash);
    let optr = flash.peek(L4_OPTR);
    flash.poke(L4_OPTR, (optr & !0xff) | 0xaa).unwrap();
    flash.poke(L4_CR, L4_CR_OPTSTRT).unwrap();
    settle(&flash);
    assert_eq!(word(&flash, 0), 0xffff_ffff, "the application is erased");
    assert_eq!(word(&flash, secure), 0, "CPU2's stack is not");
    assert_eq!(flash.peek(L4_OPTR) & 0xff, 0xaa);
}

#[test]
fn a_wb_empty_check_follows_the_first_double_word_across_a_reset() {
    let flash = wb_open();
    assert_ne!(flash.peek(ACR) & WB_ACR_EMPTY, 0);
    flash.load_image(0, &0x2003_0000u32.to_le_bytes()).unwrap();
    // A system reset is not an option-byte load (RM0434 §2.3): the flag
    // stays until power-on.
    Device::reset(&flash, ResetKind::Warm);
    assert_ne!(flash.peek(ACR) & WB_ACR_EMPTY, 0);
    Device::reset(&flash, ResetKind::Cold);
    assert_eq!(flash.peek(ACR) & WB_ACR_EMPTY, 0);
    // Firmware may overwrite it.
    flash.poke(ACR, WB_ACR_RESET | WB_ACR_EMPTY | 3).unwrap();
    assert_eq!(flash.peek(ACR), WB_ACR_RESET | WB_ACR_EMPTY | 3);
    assert_eq!(flash.latency(), 3);
}

#[test]
fn an_l4plus_latency_is_four_bits_and_an_l4s_three() {
    // RM0432 §3.7.1: an L4+'s `ACR.LATENCY` is [3:0], for wait states up to
    // fifteen; RM0351 §3.7.1 gives an L4 [2:0].
    let plus = build(Variant::L4Plus, L4_SIZE, Some(0xffef_f8aa | (1 << 21)));
    plus.poke(ACR, 0x0000_060f).unwrap();
    assert_eq!(plus.peek(ACR) & 0xf, 0xf);
    assert_eq!(plus.latency(), 15);
    let l4 = l4();
    l4.poke(ACR, 0x0000_060f).unwrap();
    assert_eq!(l4.peek(ACR) & 0xf, 0x7);
    assert_eq!(l4.latency(), 7);
}

#[test]
fn a_wb_snapshot_round_trips_a_suspended_operation_and_a_half_double_word() {
    let saved = wb();
    unlock(&saved);
    saved.poke(ACR, WB_ACR_RESET | WB_ACR_PES).unwrap();
    saved.poke(L4_CR, L4_CR_PER | (7 << 3) | CR_STRT).unwrap();
    let bytes = save(&saved);
    let restored = wb();
    restore(&restored, &bytes);
    assert_eq!(save(&restored), bytes, "identical state");
    assert_eq!(sr(&restored), SR_BSY | WB_SR_CFGBSY | WB_SR_PESD);
    restored.load_image(7 * WB_PAGE, &[0u8; 4]).unwrap();
    restored.poke(ACR, WB_ACR_RESET).unwrap();
    settle(&restored);
    assert_eq!(word(&restored, 7 * WB_PAGE), 0xffff_ffff, "the erase ran");

    let saved = wb_open();
    unlock(&saved);
    saved.poke(L4_CR, CR_PG).unwrap();
    saved.store(0x800, &0x0102_0304u32.to_le_bytes()).unwrap();
    let bytes = save(&saved);
    let restored = wb_open();
    restore(&restored, &bytes);
    assert_eq!(save(&restored), bytes);
    restored
        .store(0x804, &0x0506_0708u32.to_le_bytes())
        .unwrap();
    settle(&restored);
    assert_eq!(word(&restored, 0x800), 0x0102_0304);
    assert_eq!(word(&restored, 0x804), 0x0506_0708);
}

// ---------------------------------------------------------------------------
// The WB's read side: the store below CPU2's secure area, the guard over it
// ---------------------------------------------------------------------------

/// The names and extents of what answers reads, in order.
fn read_layout(flash: &Flash) -> alloc::vec::Vec<(String, u64, u64)> {
    let region = Device::region(flash, "array").expect("the array region");
    let read = &region.as_container().expect("a container").children()[0].region;
    match read.as_container() {
        Some(inner) => inner
            .children()
            .iter()
            .map(|m| (String::from(m.region.name()), m.base, m.region.len()))
            .collect(),
        None => alloc::vec![(String::from(read.name()), 0, read.len())],
    }
}

/// A WB's CPU1 code is fetched from below `SFSA`, and that is every
/// instruction the core runs — so that part of the array is the store, where
/// a fetch never calls this device, and only the secure area is judged.
#[test]
fn a_wb_serves_everything_below_its_secure_area_from_the_store() {
    let secure = 0xd0 * WB_PAGE;
    assert_eq!(
        read_layout(&wb()),
        [
            (String::from("flash.array"), 0, secure),
            (String::from("flash.guarded"), secure, WB_SIZE - secure),
        ]
    );
    // No secure area: nothing to judge, the whole array is the store.
    assert_eq!(
        read_layout(&wb_open()),
        [(String::from("flash.array"), 0, WB_SIZE)]
    );
    // Something that reaches below the area buys the guard throughout: a
    // PCROP range in the option bytes, or a board that says its firmware arms
    // one at run time.
    let base = || {
        Props::new()
            .with("variant", Value::Str(String::from("wb")))
            .with("size", Value::Uint(WB_SIZE))
    };
    for props in [
        base().with("read-guard", Value::Bool(true)),
        base()
            .with("pcrop1sr", Value::Uint(2))
            .with("pcrop1er", Value::Uint(3)),
    ] {
        assert_eq!(
            read_layout(&Flash::new(&props).expect("a WB")),
            [(String::from("flash.guarded"), 0, WB_SIZE)]
        );
    }
}

/// The line between the two sides is `SFSA` to the byte, and each side
/// answers its own half of a read laid across it.
#[test]
fn the_wb_read_split_is_exact_at_the_secure_boundary() {
    let flash = wb();
    let secure = 0xd0 * WB_PAGE;
    flash
        .load_image(
            secure - 4,
            &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88],
        )
        .unwrap();
    let space = mapped(&flash);
    let read = |offset: u64, width, attrs| space.read(0x0800_0000 + offset, width, attrs);

    // The last word below the line is CPU1's, and reading it sets nothing.
    assert_eq!(
        read(secure - 4, Width::U32, MemAttrs::DEFAULT),
        Ok(0x4433_2211)
    );
    assert_eq!(read(secure - 1, Width::U8, fetch()), Ok(0x44));
    assert_eq!(sr(&flash) & L4_SR_RDERR, 0);
    // The first byte above it is CPU2's: zero, and RDERR.
    assert_eq!(read(secure, Width::U8, MemAttrs::DEFAULT), Ok(0));
    assert_ne!(sr(&flash) & L4_SR_RDERR, 0);
    clear_sr(&flash);
    // Across it, CPU1's bytes are CPU1's and the rest read as zero.
    assert_eq!(
        read(secure - 2, Width::U32, MemAttrs::DEFAULT),
        Ok(0x0000_4433)
    );
    assert_ne!(
        sr(&flash) & L4_SR_RDERR,
        0,
        "the secure half was a read error"
    );
    clear_sr(&flash);
    // A debugger is refused the secure side and moves no flag; below the
    // line it reads the store like anything else.
    assert_eq!(
        read(secure, Width::U32, MemAttrs::DEBUG),
        Err(BusError::Protected)
    );
    assert_eq!(
        read(secure - 4, Width::U32, MemAttrs::DEBUG),
        Ok(0x4433_2211)
    );
    assert_eq!(sr(&flash) & L4_SR_RDERR, 0);
}

/// The tree is built around where this board's secure area starts, so a
/// snapshot that puts it lower would leave secure pages readable. It is
/// another board's snapshot and is refused, with the array untouched.
#[test]
fn a_wb_refuses_a_snapshot_whose_secure_area_starts_lower() {
    let lower = Flash::new(
        &Props::new()
            .with("variant", Value::Str(String::from("wb")))
            .with("size", Value::Uint(WB_SIZE))
            .with("sfr", Value::Uint(0x1080)),
    )
    .expect("a WB whose secure area starts at page 0x80");
    lower.load_image(0, &0xdead_beefu32.to_le_bytes()).unwrap();
    let bytes = save(&lower);

    let flash = wb();
    flash.load_image(0, &0x2000_8000u32.to_le_bytes()).unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("flash", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    let refused = Device::load(&flash, &mut chunk.reader()).unwrap_err();
    assert!(refused.to_string().contains("secure area"), "{refused}");
    assert_eq!(word(&flash, 0), 0x2000_8000, "nothing was loaded");

    // The same board's own snapshot, and one with a *smaller* secure area,
    // load: the guard still covers everything the area can reach.
    restore(&flash, &save(&wb()));
    restore(&lower, &save(&wb()));
}

// ---------------------------------------------------------------------------
// The C0 (RM0490 §4; `FLASH_*` in ST CMSIS `stm32c011xx.h`)
// ---------------------------------------------------------------------------

/// A 32 KiB STM32C011x6: sixteen pages of 2 KiB.
const C0_SIZE: u64 = 32 * 1024;

fn c0() -> Flash {
    build(Variant::C0, C0_SIZE, None)
}

#[test]
fn a_c0_comes_out_of_reset_as_rm0490_says() {
    let flash = c0();
    assert_eq!(flash.variant(), Variant::C0);
    assert_eq!(
        Device::region(&flash, "regs").map(|r| r.len()),
        Some(0x84),
        "FLASH_TypeDef runs to SECR at +0x80"
    );
    assert_eq!(flash.peek(L4_CR), 0xc000_0000, "LOCK and OPTLOCK");
    assert_eq!(
        flash.peek(ACR),
        C0_ACR_RESET | WB_ACR_EMPTY,
        "DBG_SWEN, ICEN, and an empty part says so"
    );
    // RM0490 Table 18's factory option bytes.
    for (name, reg, value) in [
        ("OPTR", L4_OPTR, 0x3fef_feaa),
        ("PCROP1ASR", WB_PCROP1ASR, 0x1ff),
        ("PCROP1AER", WB_PCROP1AER, 0),
        ("WRP1AR", L4_WRP1AR, 0x7f),
        ("WRP1BR", L4_WRP1BR, 0x7f),
        ("PCROP1BSR", WB_PCROP1BSR, 0x1ff),
        ("PCROP1BER", WB_PCROP1BER, 0),
        ("SECR", C0_SECR, 0),
    ] {
        assert_eq!(flash.peek(reg), value, "{name}");
    }
    let props = Props::new()
        .with("variant", Value::Str(String::from("c0")))
        .with("size", Value::Uint(258 * 1024));
    assert!(Flash::new(&props).is_err(), "more than 128 pages");
}

#[test]
fn a_c0_programs_a_double_word_with_cfgbsy_between_the_halves() {
    let flash = c0();
    unlock(&flash);
    flash.poke(L4_CR, CR_PG).unwrap();
    flash.store(0x1000, &0x1122_3344u32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash) & WB_SR_CFGBSY, WB_SR_CFGBSY, "first word sent");
    flash.store(0x1004, &0x5566_7788u32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash) & SR_BSY, SR_BSY);
    settle(&flash);
    assert_eq!(sr(&flash), 0, "EOP only under EOPIE");
    assert_eq!(word(&flash, 0x1000), 0x1122_3344);
    assert_eq!(word(&flash, 0x1004), 0x5566_7788);

    // A half-word is SIZERR; a programmed double word is PROGERR.
    flash.store(0x1008, &0x1234u16.to_le_bytes()).unwrap();
    assert_ne!(sr(&flash) & L4_SR_SIZERR, 0);
    clear_sr(&flash);
    flash.store(0x1000, &0u32.to_le_bytes()).unwrap();
    flash.store(0x1004, &1u32.to_le_bytes()).unwrap();
    assert_ne!(sr(&flash) & SR_PROGERR, 0);
}

#[test]
fn a_c0_erases_a_2k_page_and_the_whole_array() {
    let flash = c0();
    flash.load_image(0, &[0u8; C0_SIZE as usize]).unwrap();
    unlock(&flash);
    flash
        .poke(L4_CR, CR_EOPIE | L4_CR_PER | (3 << 3) | CR_STRT)
        .unwrap();
    settle(&flash);
    assert_eq!(sr(&flash), SR_EOP);
    assert_eq!(word(&flash, 3 * C0_PAGE - 4), 0, "page 2 untouched");
    assert_eq!(word(&flash, 3 * C0_PAGE), 0xffff_ffff);
    assert_eq!(word(&flash, 4 * C0_PAGE - 4), 0xffff_ffff);
    assert_eq!(word(&flash, 4 * C0_PAGE), 0, "page 4 untouched");
    clear_sr(&flash);
    // Page 16 is past a 32 KiB array.
    flash.poke(L4_CR, L4_CR_PER | (16 << 3) | CR_STRT).unwrap();
    assert_ne!(sr(&flash) & SR_PGSERR, 0);
    clear_sr(&flash);
    // CPU1 of a WB may not mass-erase; a C0's CPU may.
    flash.poke(L4_CR, WB_CR_MER | CR_STRT).unwrap();
    settle(&flash);
    assert_eq!(word(&flash, 0), 0xffff_ffff);
    assert_eq!(word(&flash, C0_SIZE - 4), 0xffff_ffff);
}

#[test]
fn a_c0_wrong_key_is_a_bus_error_and_locks_until_reset() {
    let flash = c0();
    flash.poke(L4_KEYR, KEY1).unwrap();
    assert!(flash.poke(L4_KEYR, 0xdead_beef).is_err());
    assert!(flash.poke(L4_KEYR, KEY1).is_err());
    assert_eq!(flash.peek(L4_CR) & CR_LOCK, CR_LOCK);
    Device::reset(&flash, ResetKind::Cold);
    unlock(&flash);
    assert_eq!(flash.peek(L4_CR) & CR_LOCK, 0);
}

#[test]
fn a_c0_write_protected_page_is_not_erased_and_a_pcrop_area_blocks_mass_erase() {
    let flash = c0();
    unlock(&flash);
    opt_unlock(&flash);
    // WRP area A over pages 2..=3.
    flash.poke(L4_WRP1AR, (3 << 16) | 2).unwrap();
    flash.poke(L4_CR, L4_CR_PER | (2 << 3) | CR_STRT).unwrap();
    assert_ne!(sr(&flash) & SR_WRPERR, 0);
    clear_sr(&flash);
    flash.poke(L4_CR, WB_CR_MER | CR_STRT).unwrap();
    assert_ne!(sr(&flash) & SR_WRPERR, 0, "mass erase aborted");
    clear_sr(&flash);
    flash.poke(L4_WRP1AR, 0x7f).unwrap();
    // PCROP A over subpages 4..=9: 0x0800 0800..0x0800 13FF, RM0490
    // §4.5.2's own example — page 1 and page 2 both meet it.
    flash.poke(WB_PCROP1ASR, 4).unwrap();
    flash.poke(WB_PCROP1AER, 9).unwrap();
    assert_eq!(
        flash.shared.pcrop_range(&flash.shared.state.lock(), 0),
        (0x800, 0xc00)
    );
    flash.poke(L4_CR, L4_CR_PER | (2 << 3) | CR_STRT).unwrap();
    assert_ne!(sr(&flash) & SR_WRPERR, 0);
    clear_sr(&flash);
    flash.poke(L4_CR, L4_CR_PER | (3 << 3) | CR_STRT).unwrap();
    settle(&flash);
    assert_eq!(sr(&flash) & SR_WRPERR, 0, "page 3 is clear of it");
}

#[test]
fn a_c0_secr_and_sec_prot_are_kept() {
    let flash = c0();
    unlock(&flash);
    opt_unlock(&flash);
    flash.poke(C0_SECR, 0xffff_ffff).unwrap();
    assert_eq!(flash.peek(C0_SECR), C0_SECR_MASK);
    flash.poke(L4_CR, C0_CR_SEC_PROT).unwrap();
    flash.poke(L4_CR, 0).unwrap();
    assert_eq!(
        flash.peek(L4_CR) & C0_CR_SEC_PROT,
        C0_CR_SEC_PROT,
        "set-only"
    );
}

#[test]
fn a_c0_snapshot_round_trips_a_half_double_word_and_a_pending_erase() {
    let saved = c0();
    unlock(&saved);
    saved.poke(L4_CR, CR_PG).unwrap();
    saved.store(0x800, &0x0102_0304u32.to_le_bytes()).unwrap();
    let bytes = save(&saved);
    let restored = c0();
    restore(&restored, &bytes);
    assert_eq!(save(&restored), bytes, "identical state");
    restored
        .store(0x804, &0x0506_0708u32.to_le_bytes())
        .unwrap();
    settle(&restored);
    assert_eq!(word(&restored, 0x800), 0x0102_0304);
    assert_eq!(word(&restored, 0x804), 0x0506_0708);

    let saved = c0();
    saved.load_image(5 * C0_PAGE, &[0u8; 4]).unwrap();
    unlock(&saved);
    saved.poke(L4_CR, L4_CR_PER | (5 << 3) | CR_STRT).unwrap();
    let bytes = save(&saved);
    let restored = c0();
    restore(&restored, &bytes);
    assert_eq!(save(&restored), bytes);
    settle(&restored);
    assert_eq!(word(&restored, 5 * C0_PAGE), 0xffff_ffff, "the erase ran");
}

/// `ACR.EMPTY` "is not affected by the system reset ... The bit can be set
/// and reset by software" and is "updated only at OBL" (RM0490 Rev 6
/// §4.7.1, §3.1.4): a warm reset keeps what software wrote, and a power-on
/// reset or `OBL_LAUNCH` reruns the check.
#[test]
fn a_c0_empty_flag_survives_a_system_reset_and_is_rechecked_at_option_byte_loading() {
    let flash = c0();
    flash.load_image(0, &0x2000_1800u32.to_le_bytes()).unwrap();
    Device::reset(&flash, ResetKind::Cold);
    assert_eq!(flash.peek(ACR) & WB_ACR_EMPTY, 0, "programmed");

    // Software sets it, and a system reset keeps it.
    flash.poke(ACR, C0_ACR_RESET | WB_ACR_EMPTY).unwrap();
    Device::reset(&flash, ResetKind::Warm);
    assert_eq!(flash.peek(ACR), C0_ACR_RESET | WB_ACR_EMPTY, "kept");
    // So does a snapshot.
    let bytes = save(&flash);
    let restored = c0();
    restore(&restored, &bytes);
    assert_ne!(restored.peek(ACR) & WB_ACR_EMPTY, 0, "restored");
    assert_eq!(save(&restored), bytes, "identical state");
    // A power-on reset reruns the check.
    Device::reset(&flash, ResetKind::Cold);
    assert_eq!(flash.peek(ACR) & WB_ACR_EMPTY, 0, "rechecked at power-on");
    // As does leaving Shutdown.
    flash.poke(ACR, C0_ACR_RESET | WB_ACR_EMPTY).unwrap();
    Device::reset(&flash, ResetKind::Wake);
    assert_eq!(flash.peek(ACR) & WB_ACR_EMPTY, 0, "rechecked on wake");

    // Software clears it on a blank part, and a system reset keeps that too.
    let blank = c0();
    assert_ne!(blank.peek(ACR) & WB_ACR_EMPTY, 0);
    blank.poke(ACR, C0_ACR_RESET).unwrap();
    Device::reset(&blank, ResetKind::Warm);
    assert_eq!(blank.peek(ACR) & WB_ACR_EMPTY, 0, "a clear is kept");

    // `OBL_LAUNCH` loads the option bytes, and the empty check with them.
    unlock(&blank);
    opt_unlock(&blank);
    assert!(blank.poke(L4_CR, L4_CR_OBL_LAUNCH).unwrap(), "it resets");
    assert_ne!(blank.peek(ACR) & WB_ACR_EMPTY, 0, "rechecked by OBL_LAUNCH");
    // The system reset it generates keeps the loader's answer.
    Device::reset(&blank, ResetKind::Warm);
    assert_ne!(blank.peek(ACR) & WB_ACR_EMPTY, 0);
}

// ---------------------------------------------------------------------------
// The information block: option-byte areas and the F2/F4 OTP
// ---------------------------------------------------------------------------

/// A space with `flash`'s array, its option-byte areas and (on an F4) its OTP
/// mapped where the part has them.
fn info_block(flash: &Flash) -> AddressSpace {
    let space = mapped(flash);
    let (bank1, bank2) = if flash.variant().is_f4() {
        (0x1fff_c000, 0x1ffe_c000)
    } else {
        (0x1fff_7800, 0x1fff_f800)
    };
    let mut topology = space.topology();
    topology
        .map(
            Device::region(flash, "options").expect("bank 1's area"),
            bank1,
        )
        .unwrap();
    if let Some(area) = Device::region(flash, "options2") {
        topology.map(area, bank2).unwrap();
    }
    if let Some(otp) = Device::region(flash, "otp") {
        // RM0090 Table 19 and RM0351 Table 8: the F4's OTP sits where the
        // L4's option bytes do.
        let at = if flash.variant().is_f4() {
            0x1fff_7800
        } else {
            0x1fff_7000
        };
        topology.map(otp, at).unwrap();
    }
    drop(topology);
    space
}

fn read32(space: &AddressSpace, addr: u64) -> u32 {
    space.read(addr, Width::U32, MemAttrs::DEFAULT).unwrap() as u32
}

/// Issue #94: a fresh F205/F4 reads RDP level 0 and the factory user byte at
/// `0x1FFF C000` and every sector unprotected at `0x1FFF C008`, with the bits
/// RM0090 Table 16 marks "not used" set; an `OPTCR` program shows there as
/// soon as it completes; a store changes nothing and says so in `SR`.
#[test]
fn an_f4_option_byte_area_mirrors_what_optcr_programmed() {
    let flash = f4();
    let space = info_block(&flash);
    // `RDP` = 0xAA; `nRST_STDBY`, `nRST_STOP`, `WDG_SW`, `BOR_LEV` = 11 from
    // `OPTCR`'s 0x0FFFAAED, and bit 4 and bits 1:0 "not used" = 1.
    assert_eq!(read32(&space, 0x1fff_c000), 0x0000_aaff);
    // "Bits 15:12 0xF: Not used" over `nWRP` = 0xFFF.
    assert_eq!(read32(&space, 0x1fff_c008), 0x0000_ffff);
    assert_eq!(
        read32(&space, 0x1fff_c004),
        0,
        "the reserved bits 63:32 read zero"
    );
    // A byte read of `RDP` alone, as boot loaders do it.
    assert_eq!(
        space
            .read(0x1fff_c001, Width::U8, MemAttrs::DEFAULT)
            .unwrap(),
        0xaa
    );
    assert!(
        Device::region(&flash, "options2").is_none(),
        "an F405/407 has one bank"
    );

    // What the Trezor Model One boot loader does: `RDP` = 0xCC, sectors 0
    // and 1 write-protected.
    opt_unlock(&flash);
    let optcr = (flash.peek(F4_OPTCR) & !0x0fff_ff00) | (0xffc << 16) | (0xcc << 8);
    flash.poke(F4_OPTCR, optcr | F4_OPTCR_OPTSTRT).unwrap();
    assert_eq!(sr(&flash) & SR_BSY, SR_BSY);
    assert_eq!(
        read32(&space, 0x1fff_c000),
        0x0000_aaff,
        "nothing moves before the program completes"
    );
    settle(&flash);
    assert_eq!(sr(&flash) & SR_BSY, 0);
    assert_eq!(read32(&space, 0x1fff_c000), 0x0000_ccff);
    assert_eq!(read32(&space, 0x1fff_c008), 0x0000_fffc);
    // A debug read sees the same and moves nothing.
    assert_eq!(
        space
            .read(0x1fff_c008, Width::U32, MemAttrs::DEBUG)
            .unwrap(),
        0xfffc
    );

    // A store is no bus fault and changes nothing: without `PG` it is a
    // sequence error, with it a write-protection error (RM0090 §3.7.4).
    clear_sr(&flash);
    space
        .write(0x1fff_c000, Width::U32, 0x0000_55aa, MemAttrs::DEFAULT)
        .expect("no bus fault");
    assert_eq!(sr(&flash) & SR_PGSERR, SR_PGSERR);
    clear_sr(&flash);
    unlock(&flash);
    flash.poke(F4_CR, CR_PG | (0b10 << 8)).unwrap();
    space
        .write(0x1fff_c000, Width::U32, 0x0000_55aa, MemAttrs::DEFAULT)
        .expect("no bus fault");
    assert_eq!(sr(&flash) & (SR_WRPERR | SR_BSY), SR_WRPERR);
    assert_eq!(read32(&space, 0x1fff_c000), 0x0000_ccff);
    // And a debug store moves no flag at all.
    clear_sr(&flash);
    space
        .write(0x1fff_c000, Width::U32, 0, MemAttrs::DEBUG)
        .expect("no bus fault");
    assert_eq!(sr(&flash), 0);
    assert_eq!(read32(&space, 0x1fff_c000), 0x0000_ccff);

    // And the programmed bytes come back from a snapshot.
    let bytes = save(&flash);
    let restored = f4();
    restore(&restored, &bytes);
    assert_eq!(save(&restored), bytes, "identical state");
    let space = info_block(&restored);
    assert_eq!(read32(&space, 0x1fff_c000), 0x0000_ccff);
    assert_eq!(read32(&space, 0x1fff_c008), 0x0000_fffc);
}

/// An F42x has bank 2's area at `0x1FFE C000` (RM0090 Table 17): "0xFFFF:
/// not used", then `OPTCR1`'s `nWRP` for sectors 12–23. Bank 1's user byte
/// carries `BFB2` in bit 4, and its second row `SPRMOD` and `DB1M`.
#[test]
fn an_f42x_has_a_second_option_byte_area() {
    let flash = f42x(2 * 1024 * 1024, None);
    let space = info_block(&flash);
    assert_eq!(read32(&space, 0x1fff_c000), 0xaaef, "BFB2 clear");
    assert_eq!(read32(&space, 0x1fff_c008), 0x3fff);
    assert_eq!(read32(&space, 0x1ffe_c000), 0xffff);
    assert_eq!(read32(&space, 0x1ffe_c008), 0xffff);

    opt_unlock(&flash);
    flash.poke(F4_OPTCR1, 0x0ff0_0000).unwrap();
    let optcr = flash.peek(F4_OPTCR) | F4_OPTCR_DB1M;
    flash.poke(F4_OPTCR, optcr | F4_OPTCR_OPTSTRT).unwrap();
    settle(&flash);
    assert_eq!(read32(&space, 0x1ffe_c008), 0xfff0);
    assert_eq!(read32(&space, 0x1fff_c008), 0x7fff, "DB1M in bit 14");
}

/// Issue #97: both L4 areas are each option word followed by its
/// complement, and follow an option program and `OBL_LAUNCH`.
#[test]
fn an_l4_option_byte_area_is_each_word_and_its_complement() {
    let flash = l4();
    let space = info_block(&flash);
    let optr = flash.peek(L4_OPTR);
    let bank1 = [
        optr,
        flash.peek(L4_PCROP1SR),
        flash.peek(L4_PCROP1ER),
        flash.peek(L4_WRP1AR),
        flash.peek(L4_WRP1BR),
    ];
    for (row, value) in bank1.into_iter().enumerate() {
        let at = 0x1fff_7800 + row as u64 * 8;
        assert_eq!(read32(&space, at), value, "bank 1 row {row}");
        assert_eq!(
            read32(&space, at + 4),
            !value,
            "bank 1 row {row}'s complement"
        );
    }
    let bank2 = [
        flash.peek(L4_PCROP2SR),
        flash.peek(L4_PCROP2ER),
        flash.peek(L4_WRP2AR),
        flash.peek(L4_WRP2BR),
    ];
    assert_eq!(read32(&space, 0x1fff_f800), u32::MAX, "the unused row");
    assert_eq!(read32(&space, 0x1fff_f804), u32::MAX);
    for (row, value) in bank2.into_iter().enumerate() {
        let at = 0x1fff_f808 + row as u64 * 8;
        assert_eq!(read32(&space, at), value, "bank 2 row {row}");
        assert_eq!(read32(&space, at + 4), !value);
    }
    // A debug read of the whole area agrees with the guest's.
    for at in (0x1fff_7800..0x1fff_7828).step_by(4) {
        assert_eq!(
            space.read(at, Width::U32, MemAttrs::DEBUG).unwrap() as u32,
            read32(&space, at)
        );
    }

    // Program `nBOOT0` clear, then `OBL_LAUNCH`: the area follows.
    const NBOOT0: u32 = 1 << 27;
    unlock(&flash);
    opt_unlock(&flash);
    flash.poke(L4_OPTR, optr & !NBOOT0).unwrap();
    assert_eq!(
        read32(&space, 0x1fff_7800),
        optr,
        "a shadow write is not an option program"
    );
    flash.poke(L4_CR, L4_CR_OPTSTRT).unwrap();
    settle(&flash);
    assert_eq!(read32(&space, 0x1fff_7800), optr & !NBOOT0);
    assert_eq!(read32(&space, 0x1fff_7804), !(optr & !NBOOT0));
    flash.poke(L4_CR, L4_CR_OBL_LAUNCH).unwrap();
    Device::reset(&flash, ResetKind::Warm);
    assert_eq!(read32(&space, 0x1fff_7800), optr & !NBOOT0);
    assert_eq!(flash.peek(L4_OPTR), optr & !NBOOT0);

    // Read-only from the bus.
    space
        .write(0x1fff_7800, Width::U32, 0, MemAttrs::DEFAULT)
        .expect("no bus fault");
    assert_eq!(read32(&space, 0x1fff_7800), optr & !NBOOT0);
}

// ---------------------------------------------------------------------------
// The U5 with TrustZone (RM0456 §7.5)
// ---------------------------------------------------------------------------

/// A Secure, privileged access: what Secure firmware's stores carry.
const S: MemAttrs = MemAttrs::DEFAULT.with_secure(true).with_privileged(true);
/// A Non-secure, privileged one.
const NS: MemAttrs = MemAttrs::DEFAULT.with_privileged(true);

/// A 2 MiB U585 with `TZEN = 1`.
fn u5_tz() -> Flash {
    Flash::new(
        &Props::new()
            .with("variant", Value::Str(String::from("u5")))
            .with("size", Value::Uint(U5_SIZE))
            .with("tzen", Value::Bool(true)),
    )
    .expect("a TrustZone U5")
}

fn unlock_as(flash: &Flash, keyr: u64, attrs: MemAttrs) {
    flash.poke_as(keyr, KEY1, attrs).expect("KEY1");
    flash.poke_as(keyr, KEY2, attrs).expect("KEY2");
}

fn quad_as(flash: &Flash, offset: u64, words: [u32; 4], attrs: MemAttrs) {
    for (i, w) in words.iter().enumerate() {
        flash
            .store_as(offset + 4 * i as u64, &w.to_le_bytes(), attrs)
            .unwrap();
    }
}

/// Bank 1's first eight pages Secure and the rest Non-secure, as a Secure
/// image that keeps itself at the bottom of the flash leaves it.
fn split_bank1(flash: &Flash) {
    unlock_as(flash, U5_NSKEYR, S);
    flash.poke_as(U5_OPTKEYR, OPTKEY1, S).unwrap();
    flash.poke_as(U5_OPTKEYR, OPTKEY2, S).unwrap();
    flash.poke_as(U5_SECWM1R1, 7 << 16, S).unwrap();
    assert_eq!(flash.peek(U5_SECWM1R1), 7 << 16);
    flash.poke_as(U5_NSCR, CR_LOCK | L4_CR_OPTLOCK, S).unwrap();
}

#[test]
fn a_tzen_u5_has_two_locked_register_sets_and_every_page_secure() {
    let flash = u5_tz();
    assert_eq!(flash.peek(U5_OPTR) & U5_OPTR_TZEN, U5_OPTR_TZEN);
    assert_eq!(flash.peek(U5_NSCR), CR_LOCK | L4_CR_OPTLOCK);
    assert_eq!(flash.peek(U5_SECCR), CR_LOCK);
    assert_eq!(
        flash.peek(U5_SECWM1R1),
        0x007f_0000,
        "the factory watermark"
    );
    assert_eq!(flash.peek(U5_SECWM2R1), 0x007f_0000);
    // TZEN is the board's: no write moves it.
    unlock(&flash);
    opt_unlock(&flash);
    flash.poke_as(U5_OPTR, 0x1fef_f8aa, S).unwrap();
    assert_eq!(flash.peek(U5_OPTR) & U5_OPTR_TZEN, U5_OPTR_TZEN);

    // The Secure set is RAZ/WI to a Non-secure access.
    let mut buf = [0u8; 4];
    let regs = Registers {
        shared: Arc::clone(&flash.shared),
    };
    regs.read(U5_SECCR, &mut buf, NS).unwrap();
    assert_eq!(u32::from_le_bytes(buf), 0);
    regs.read(U5_SECCR, &mut buf, S).unwrap();
    assert_eq!(u32::from_le_bytes(buf), CR_LOCK);
    unlock_as(&flash, U5_SECKEYR, NS);
    assert_eq!(
        flash.peek(U5_SECCR),
        CR_LOCK,
        "a Non-secure SECKEYR write is ignored"
    );
    // So are the Secure option registers.
    flash.poke_as(U5_SECWM1R1, 0x7f, NS).unwrap();
    assert_eq!(flash.peek(U5_SECWM1R1), 0x007f_0000);

    // TZEN without the property is still refused, and the property is a U5's.
    let props = Props::new()
        .with("variant", Value::Str(String::from("l4")))
        .with("size", Value::Uint(L4_SIZE))
        .with("tzen", Value::Bool(true));
    assert!(Flash::new(&props).is_err());
}

#[test]
fn seckeyr_and_nskeyr_unlock_their_own_set_and_a_wrong_secure_key_faults_until_reset() {
    let flash = u5_tz();
    unlock_as(&flash, U5_SECKEYR, S);
    assert_eq!(flash.peek(U5_SECCR) & CR_LOCK, 0, "SECCR unlocked");
    assert_eq!(flash.peek(U5_NSCR) & CR_LOCK, CR_LOCK, "NSCR still locked");
    assert_eq!(flash.peek(U5_SECKEYR), 0, "write-only");
    flash.poke_as(U5_SECCR, CR_LOCK, S).unwrap();
    assert_eq!(flash.peek(U5_SECCR) & CR_LOCK, CR_LOCK, "LOCK is set-only");

    let flash = u5_tz();
    unlock_as(&flash, U5_NSKEYR, NS);
    assert_eq!(flash.peek(U5_NSCR) & CR_LOCK, 0);
    assert_eq!(flash.peek(U5_SECCR) & CR_LOCK, CR_LOCK);

    let flash = u5_tz();
    flash.poke_as(U5_SECKEYR, 0x1234_5678, S).unwrap();
    assert_eq!(flash.poke_as(U5_SECKEYR, KEY1, S), Err(BusError::BadAccess));
    // NSKEYR's sequence is its own.
    unlock_as(&flash, U5_NSKEYR, NS);
    assert_eq!(flash.peek(U5_NSCR) & CR_LOCK, 0);
    Device::reset(&flash, ResetKind::Warm);
    assert_eq!(flash.peek(U5_SECCR), CR_LOCK);
    unlock_as(&flash, U5_SECKEYR, S);
    assert_eq!(flash.peek(U5_SECCR) & CR_LOCK, 0, "a reset clears it");
}

#[test]
fn secure_firmware_programs_a_secure_page_through_seccr() {
    let flash = u5_tz();
    let irq = probe(&flash, IRQ_PIN);
    let irq_s = probe(&flash, IRQ_S_PIN);
    unlock_as(&flash, U5_SECKEYR, S);
    flash.poke_as(U5_SECCR, CR_PG | CR_EOPIE, S).unwrap();
    flash
        .store_as(0x4000, &0x1111_1111u32.to_le_bytes(), S)
        .unwrap();
    assert_eq!(flash.peek(U5_SECSR), U5_SR_WDW, "WDW shows in SECSR");
    assert_eq!(flash.peek(U5_NSSR), U5_SR_WDW, "and in NSSR: one buffer");
    for (i, w) in [0x2222_2222u32, 0x3333_3333, 0x4444_4444]
        .iter()
        .enumerate()
    {
        flash
            .store_as(0x4004 + 4 * i as u64, &w.to_le_bytes(), S)
            .unwrap();
    }
    assert_eq!(flash.peek(U5_SECSR), SR_BSY);
    assert_eq!(flash.peek(U5_NSSR), SR_BSY, "one engine");
    settle(&flash);
    assert_eq!(word(&flash, 0x4000), 0x1111_1111);
    assert_eq!(word(&flash, 0x400c), 0x4444_4444);
    assert_eq!(
        flash.peek(U5_SECSR),
        SR_EOP,
        "EOP in the Secure set's status"
    );
    assert_eq!(flash.peek(U5_NSSR), 0);
    assert!(irq_s.is_high(), "FLASH_S");
    assert!(!irq.is_high(), "not FLASH");
    flash.poke_as(U5_SECSR, SR_EOP, S).unwrap();
    assert!(!irq_s.is_high());

    // A Secure page erase through SECCR.
    flash
        .poke_as(U5_SECCR, L4_CR_PER | (2 << 3) | CR_STRT, S)
        .unwrap();
    settle(&flash);
    assert_eq!(word(&flash, 0x4000), 0xffff_ffff);
    assert_eq!(flash.peek(U5_SECSR) & U5_SEC_ERRORS, 0);
}

#[test]
fn non_secure_firmware_is_refused_on_a_secure_page_and_allowed_on_a_non_secure_one() {
    let flash = u5_tz();
    split_bank1(&flash);
    unlock_as(&flash, U5_NSKEYR, NS);
    flash.poke_as(U5_NSCR, CR_PG | CR_ERRIE, NS).unwrap();

    // Page 2 is Secure: refused with WRPERR in NSSR, the cells untouched.
    flash.store_as(0x4000, &0u32.to_le_bytes(), NS).unwrap();
    assert_eq!(flash.peek(U5_NSSR), SR_WRPERR | SR_OPERR);
    assert_eq!(flash.peek(U5_SECSR), 0, "the Secure set saw nothing");
    assert_eq!(word(&flash, 0x4000), 0xffff_ffff);
    clear_sr(&flash);

    // Page 8 is Non-secure: programmed.
    quad_as(&flash, 0x1_0000, [5, 6, 7, 8], NS);
    settle(&flash);
    assert_eq!(word(&flash, 0x1_0000), 5);
    assert_eq!(flash.peek(U5_NSSR) & U5_ERRORS, 0);

    // A Non-secure erase of a Secure page, and of the bank that holds one.
    flash
        .poke_as(U5_NSCR, L4_CR_PER | (2 << 3) | CR_STRT, NS)
        .unwrap();
    assert_eq!(flash.peek(U5_NSSR) & SR_WRPERR, SR_WRPERR);
    clear_sr(&flash);
    flash.poke_as(U5_NSCR, L4_CR_MER1 | CR_STRT, NS).unwrap();
    assert_eq!(flash.peek(U5_NSSR) & SR_WRPERR, SR_WRPERR);
    clear_sr(&flash);
    // Its own page erases.
    flash
        .poke_as(U5_NSCR, L4_CR_PER | (8 << 3) | CR_STRT, NS)
        .unwrap();
    settle(&flash);
    assert_eq!(word(&flash, 0x1_0000), 0xffff_ffff);

    // The Secure set is refused on a Non-secure page, unless INV says that
    // is the side it works on.
    unlock_as(&flash, U5_SECKEYR, S);
    flash.poke_as(U5_SECCR, CR_PG, S).unwrap();
    flash.store_as(0x1_0000, &0u32.to_le_bytes(), S).unwrap();
    assert_eq!(flash.peek(U5_SECSR) & SR_WRPERR, SR_WRPERR);
    flash.poke_as(U5_SECSR, 0xffff_ffff, S).unwrap();
    flash.poke_as(U5_SECCR, CR_PG | U5_SECCR_INV, S).unwrap();
    quad_as(&flash, 0x1_0000, [9, 9, 9, 9], S);
    settle(&flash);
    assert_eq!(word(&flash, 0x1_0000), 9);
    // And the OTP is the Non-secure set's, whoever stores into it.
    flash.poke_as(U5_SECSR, 0xffff_ffff, S).unwrap();
    flash.poke_as(U5_NSCR, CR_PG, NS).unwrap();
    let otp = OtpProgram {
        shared: Arc::clone(&flash.shared),
    };
    for i in 0..4u64 {
        otp.write(4 * i, &0x1234_5678u32.to_le_bytes(), S).unwrap();
    }
    settle(&flash);
    assert_eq!(flash.peek(U5_SECSR) & U5_SEC_ERRORS, 0);
    assert_eq!(flash.peek(U5_NSSR) & U5_ERRORS, 0);
    assert_eq!(
        flash.otp_contents().unwrap()[..4],
        0x1234_5678u32.to_le_bytes()
    );
}

#[test]
fn a_word_from_the_other_world_does_not_join_a_half_filled_quad_word() {
    let flash = u5_tz();
    split_bank1(&flash);
    unlock_as(&flash, U5_NSKEYR, NS);
    unlock_as(&flash, U5_SECKEYR, S);
    flash.poke_as(U5_NSCR, CR_PG, NS).unwrap();
    flash.poke_as(U5_SECCR, CR_PG, S).unwrap();
    flash.store_as(0x1_0000, &1u32.to_le_bytes(), NS).unwrap();
    flash.store_as(0x1_0004, &2u32.to_le_bytes(), S).unwrap();
    assert_eq!(flash.peek(U5_SECSR) & SR_PGAERR, SR_PGAERR);
    assert_eq!(
        flash.peek(U5_NSSR) & U5_SR_WDW,
        0,
        "the quad-word is dropped"
    );
}

#[test]
fn a_tzen_u5_snapshot_round_trips_its_secure_half() {
    let saved = u5_tz();
    split_bank1(&saved);
    unlock_as(&saved, U5_SECKEYR, S);
    saved.poke_as(U5_SECCR, CR_PG | CR_EOPIE, S).unwrap();
    // Half a Secure quad-word in the buffer, and NSKEYR half-way through.
    saved
        .store_as(0x2000, &0xaaaa_5555u32.to_le_bytes(), S)
        .unwrap();
    saved.poke_as(U5_NSKEYR, KEY1, NS).unwrap();

    let bytes = save(&saved);
    let restored = u5_tz();
    restore(&restored, &bytes);
    assert_eq!(save(&restored), bytes, "identical state");
    assert_eq!(restored.peek(U5_SECCR), CR_PG | CR_EOPIE);
    assert_eq!(restored.peek(U5_SECWM1R1), 7 << 16);
    for i in 1..4u64 {
        restored
            .store_as(0x2000 + 4 * i, &0u32.to_le_bytes(), S)
            .unwrap();
    }
    settle(&restored);
    assert_eq!(word(&restored, 0x2000), 0xaaaa_5555);
    assert_eq!(
        restored.peek(U5_SECSR),
        SR_EOP,
        "the Secure set's operation"
    );
    restored.poke_as(U5_NSKEYR, KEY2, NS).unwrap();
    assert_eq!(
        restored.peek(U5_NSCR) & CR_LOCK,
        0,
        "the key step came across"
    );

    // A TZEN = 1 snapshot is not a TZEN = 0 part's.
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("flash", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    assert!(Device::load(&u5(), &mut chunk.reader()).is_err());
}

#[test]
fn a_v1_snapshot_loads_through_the_upgrade_step() {
    let parts: [fn() -> Flash; 3] = [u5, l4, f4];
    for fresh in parts {
        let flash = fresh();
        unlock(&flash);
        let v2 = save(&flash);
        // The v1 chunk is the v2 body without its first four bytes.
        let reader = StateReader::new(&v2).unwrap();
        let chunk = reader
            .load("flash", CLASS_NAME, STATE_VERSION, &Migrations::new())
            .unwrap();
        let mut r = chunk.reader();
        let body = r.take(r.remaining()).unwrap();
        assert_eq!(&body[..4], &[0, 0, 0, 0]);
        let mut shape = MachineShape::new();
        shape.add_device("flash", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("flash", CLASS_NAME, 1).unwrap();
            chunk.write_all(&body[4..]).unwrap();
        }
        let v1 = w.to_vec().unwrap();

        let mut steps = Migrations::new();
        migrations(&mut steps).unwrap();
        let restored = fresh();
        let reader = StateReader::new(&v1).unwrap();
        let chunk = reader
            .load("flash", CLASS_NAME, STATE_VERSION, &steps)
            .unwrap();
        Device::load(&restored, &mut chunk.reader()).unwrap();
        assert_eq!(save(&restored), v2, "{:?}", flash.variant());
    }
}

#[test]
fn a_v2_l4_snapshot_loads_through_the_upgrade_step_with_its_otp_erased() {
    // A v2 L4 chunk is the v3 body without the OTP tail (a u64 length and
    // the 1 KiB area): its OTP was a `rom` then, and is erased now.
    let flash = l4();
    unlock(&flash);
    let v3 = save(&flash);
    let reader = StateReader::new(&v3).unwrap();
    let chunk = reader
        .load("flash", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    let mut r = chunk.reader();
    let body = r.take(r.remaining()).unwrap();
    let cut = body.len() - 8 - L4_OTP_BYTES as usize;
    assert_eq!(&body[cut..cut + 8], &L4_OTP_BYTES.to_le_bytes());
    let mut shape = MachineShape::new();
    shape.add_device("flash", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("flash", CLASS_NAME, 2).unwrap();
        chunk.write_all(&body[..cut]).unwrap();
    }
    let v2 = w.to_vec().unwrap();

    let mut steps = Migrations::new();
    migrations(&mut steps).unwrap();
    let restored = l4();
    // Something to overwrite, so that "erased" is the load's doing.
    restored.shared.otp.as_ref().unwrap().fill(0, 8, 0).unwrap();
    let reader = StateReader::new(&v2).unwrap();
    let chunk = reader
        .load("flash", CLASS_NAME, STATE_VERSION, &steps)
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    assert_eq!(save(&restored), v3);
    assert!(restored.otp_contents().unwrap().iter().all(|&b| b == 0xff));
}

#[test]
fn only_the_f4_and_l4_families_publish_option_areas_and_all_but_wb_and_c0_an_otp() {
    let l4 = l4();
    assert!(Device::region(&l4, "options2").is_some());
    assert_eq!(
        Device::region(&l4, "otp").map(|r| r.len()),
        Some(1024),
        "RM0351 Table 8: 1 Kbyte"
    );
    let u5 = build(Variant::U5, 2 * 1024 * 1024, None);
    assert!(Device::region(&u5, "options").is_none());
    assert_eq!(
        Device::region(&u5, "otp").map(|r| r.len()),
        Some(512),
        "RM0456 §7.3.1: 512 bytes, 32 quad-words"
    );
}

/// Issue #170: an L4's OTP area at `0x1FFF_7000` starts erased, programs a
/// double word at a time under `CR.PG` as the main memory does (RM0351
/// §3.3.7, "Main memory and OTP area programming"), refuses a double word
/// that is not all ones with `PROGERR`, and no erase reaches it.
#[test]
fn an_l4_otp_double_word_programs_once_and_survives_every_erase() {
    for variant in [Variant::L4, Variant::L4Plus] {
        let flash = build(variant, L4_SIZE, Some(L4_OPTR_FACTORY));
        let otp = Device::region(&flash, "otp").unwrap();
        let space = AddressSpace::new("mem", 32).with_unassigned(UnassignedPolicy::FAULT);
        space.topology().map(otp, 0x1fff_7000).unwrap();
        assert_eq!(read32(&space, 0x1fff_7000), 0xffff_ffff, "erased");
        let store = |addr: u64, value: u32| {
            space
                .write(addr, Width::U32, u64::from(value), MemAttrs::DEFAULT)
                .unwrap();
        };
        // Without PG: a sequence error, nothing written.
        store(0x1fff_7008, 0);
        assert_eq!(sr(&flash) & SR_PGSERR, SR_PGSERR);
        clear_sr(&flash);
        unlock(&flash);
        flash.poke(L4_CR, CR_PG).unwrap();
        // The Coldcard boot loader's high-water slot: one double word.
        store(0x1fff_7008, 0x6312_0000);
        store(0x1fff_700c, 0x0000_0042);
        assert_eq!(sr(&flash) & SR_BSY, SR_BSY);
        settle(&flash);
        assert_eq!(sr(&flash) & L4_ERRORS, 0);
        assert_eq!(read32(&space, 0x1fff_7008), 0x6312_0000);
        assert_eq!(read32(&space, 0x1fff_700c), 0x0000_0042);
        assert_eq!(word(&flash, 0x8), 0xffff_ffff, "the array is untouched");

        // Once only, even to zeroes.
        store(0x1fff_7008, 0);
        store(0x1fff_700c, 0);
        assert_eq!(sr(&flash) & SR_PROGERR, SR_PROGERR);
        assert_eq!(read32(&space, 0x1fff_7008), 0x6312_0000);
        clear_sr(&flash);
        // A byte is SIZERR, a misaligned first word PGAERR, and a double
        // word half in the array and half in the OTP PGAERR too.
        space
            .write(0x1fff_7010, Width::U8, 0, MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(sr(&flash) & L4_SR_SIZERR, L4_SR_SIZERR);
        clear_sr(&flash);
        store(0x1fff_7014, 0);
        assert_eq!(sr(&flash) & SR_PGAERR, SR_PGAERR);
        clear_sr(&flash);
        flash.store(0x10, &0u32.to_le_bytes()).unwrap();
        store(0x1fff_7014, 0);
        assert_eq!(sr(&flash) & SR_PGAERR, SR_PGAERR);
        clear_sr(&flash);
        assert_eq!(read32(&space, 0x1fff_7010), 0xffff_ffff);
        assert_eq!(word(&flash, 0x10), 0xffff_ffff);

        // Write protection is the main memory's: a WRP area over page 0
        // does not keep the OTP from being programmed.
        opt_unlock(&flash);
        flash.poke(L4_WRP1AR, 0x0000_0000).unwrap(); // page 0 to page 0
        store(0x1fff_7018, 0x1234_5678);
        store(0x1fff_701c, 0x9abc_def0);
        settle(&flash);
        assert_eq!(sr(&flash) & L4_ERRORS, 0);
        assert_eq!(read32(&space, 0x1fff_7018), 0x1234_5678);
        flash.poke(L4_WRP1AR, 0x0000_00ff).unwrap(); // disabled again

        // Neither a page erase nor a mass erase touches it.
        flash.poke(L4_CR, L4_CR_PER | CR_STRT).unwrap();
        settle(&flash);
        flash
            .poke(L4_CR, L4_CR_MER1 | L4_CR_MER2 | CR_STRT)
            .unwrap();
        settle(&flash);
        assert_eq!(sr(&flash) & L4_ERRORS, 0);
        assert_eq!(read32(&space, 0x1fff_7008), 0x6312_0000);
        assert_eq!(read32(&space, 0x1fff_7018), 0x1234_5678);

        // And it is in the snapshot.
        let bytes = save(&flash);
        let restored = build(variant, L4_SIZE, Some(L4_OPTR_FACTORY));
        restore(&restored, &bytes);
        assert_eq!(save(&restored), bytes, "identical state");
        assert_eq!(restored.otp_contents(), flash.otp_contents());
    }
}

/// Issue #117: a U5's OTP area at `0x0BFA_0000` starts erased, programs a
/// quad-word at a time through the write buffer under `NSCR.PG`, refuses a
/// second program of a quad-word with `PROGERR` (RM0456 Table 71: "if not
/// virgin: WI, nonsecure PROGERR flag set"), and cannot be executed from.
#[test]
fn a_u5_otp_quad_word_programs_once() {
    let flash = u5();
    let otp = Device::region(&flash, "otp").unwrap();
    let space = AddressSpace::new("mem", 32).with_unassigned(UnassignedPolicy::FAULT);
    space.topology().map(otp, 0x0bfa_0000).unwrap();
    assert_eq!(read32(&space, 0x0bfa_0000), 0xffff_ffff, "erased");
    let store = |addr: u64, value: u32| {
        space
            .write(addr, Width::U32, u64::from(value), MemAttrs::DEFAULT)
            .unwrap();
    };
    // Without PG: a sequence error, nothing written.
    store(0x0bfa_0010, 0);
    assert_eq!(sr(&flash) & SR_PGSERR, SR_PGSERR);
    clear_sr(&flash);
    unlock(&flash);
    flash.poke(U5_NSCR, CR_PG).unwrap();
    for (i, w) in [0x1111_1111u32, 0x2222_2222, 0x3333_3333, 0x4444_4444]
        .into_iter()
        .enumerate()
    {
        store(0x0bfa_0010 + 4 * i as u64, w);
    }
    settle(&flash);
    assert_eq!(sr(&flash) & U5_ERRORS, 0);
    assert_eq!(read32(&space, 0x0bfa_0014), 0x2222_2222);
    assert_eq!(word(&flash, 0x10), 0xffff_ffff, "the array is untouched");
    // Once only, even to zeroes.
    for i in 0..4 {
        store(0x0bfa_0010 + 4 * i, 0);
    }
    assert_eq!(sr(&flash) & SR_PROGERR, SR_PROGERR);
    assert_eq!(read32(&space, 0x0bfa_0010), 0x1111_1111);
    clear_sr(&flash);
    // A quad-word half in the array and half in the OTP is PGAERR.
    store(0x0bfa_0020, 0);
    flash.store(0x24, &0u32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash) & SR_PGAERR, SR_PGAERR);
    clear_sr(&flash);
    // No fetch.
    let fetch = MemAttrs::DEFAULT.with_purpose(crate::core::space::AccessPurpose::FETCH);
    assert!(space.read(0x0bfa_0010, Width::U16, fetch).is_err());
    // And it is in the snapshot.
    let bytes = save(&flash);
    let restored = u5();
    restore(&restored, &bytes);
    assert_eq!(save(&restored), bytes, "identical state");
    assert_eq!(restored.otp_contents(), flash.otp_contents());
}

/// Issue #101: the F2/F4 OTP area starts erased, programs through `CR.PG`
/// at `PSIZE`'s width, and a block whose lock byte is `0x00` refuses.
#[test]
fn the_f4_otp_area_programs_through_pg_until_its_block_is_locked() {
    let flash = f4();
    let space = info_block(&flash);
    for at in (0x1fff_7800..0x1fff_7a10).step_by(4) {
        assert_eq!(read32(&space, at), u32::MAX, "erased at {at:#x}");
    }
    assert!(
        space
            .read(0x1fff_7a10, Width::U8, MemAttrs::DEFAULT)
            .is_err(),
        "528 bytes and no more"
    );

    // Without `PG`, a store is a sequence error and changes nothing.
    space
        .write(0x1fff_7820, Width::U32, 0x1234_5678, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(sr(&flash) & SR_PGSERR, SR_PGSERR);
    assert_eq!(read32(&space, 0x1fff_7820), u32::MAX);
    clear_sr(&flash);

    // With it, block 1's first word programs, clearing bits only.
    unlock(&flash);
    flash.poke(F4_CR, CR_PG | (0b10 << 8)).unwrap();
    space
        .write(0x1fff_7820, Width::U32, 0x1234_5678, MemAttrs::DEFAULT)
        .unwrap();
    settle(&flash);
    assert_eq!(read32(&space, 0x1fff_7820), 0x1234_5678);
    assert_eq!(sr(&flash) & SR_EOP, SR_EOP);
    clear_sr(&flash);

    // Lock block 1 (byte 1 of the lock block), as x8.
    flash.poke(F4_CR, CR_PG).unwrap();
    space
        .write(0x1fff_7a01, Width::U8, 0, MemAttrs::DEFAULT)
        .unwrap();
    settle(&flash);
    assert_eq!(
        space
            .read(0x1fff_7a01, Width::U8, MemAttrs::DEFAULT)
            .unwrap(),
        0
    );
    clear_sr(&flash);

    // Block 1 now refuses; block 0 still programs.
    flash.poke(F4_CR, CR_PG | (0b10 << 8)).unwrap();
    space
        .write(0x1fff_7824, Width::U32, 0, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(sr(&flash) & SR_WRPERR, SR_WRPERR);
    settle(&flash);
    assert_eq!(read32(&space, 0x1fff_7824), u32::MAX);
    clear_sr(&flash);
    space
        .write(0x1fff_7800, Width::U32, 0xa5a5_a5a5, MemAttrs::DEFAULT)
        .unwrap();
    settle(&flash);
    assert_eq!(read32(&space, 0x1fff_7800), 0xa5a5_a5a5);

    // A byte store with `PSIZE` at x32 is a parallelism error.
    clear_sr(&flash);
    space
        .write(0x1fff_7808, Width::U8, 0, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(sr(&flash) & F4_SR_PGPERR, F4_SR_PGPERR);

    // A debug write is the loader's door, and moves no flag.
    clear_sr(&flash);
    space
        .write(0x1fff_7900, Width::U32, 0x0bad_f00d, MemAttrs::DEBUG)
        .unwrap();
    assert_eq!(
        space
            .read(0x1fff_7900, Width::U32, MemAttrs::DEBUG)
            .unwrap(),
        0x0bad_f00d
    );
    assert_eq!(sr(&flash), 0);

    // The OTP survives a reset and is in the snapshot.
    Device::reset(&flash, ResetKind::Cold);
    assert_eq!(read32(&space, 0x1fff_7820), 0x1234_5678);
    let bytes = save(&flash);
    let restored = f4();
    restore(&restored, &bytes);
    assert_eq!(save(&restored), bytes, "identical state");
    assert_eq!(restored.otp_contents(), flash.otp_contents());
}

/// A snapshot taken while an OTP program is still running finishes it on the
/// other side.
#[test]
fn a_snapshot_carries_an_otp_program_that_had_not_finished() {
    let flash = f4();
    unlock(&flash);
    flash.poke(F4_CR, CR_PG | (0b10 << 8)).unwrap();
    let otp = Device::region(&flash, "otp").unwrap();
    let space = AddressSpace::new("mem", 32).with_unassigned(UnassignedPolicy::FAULT);
    space.topology().map(otp, 0x1fff_7800).unwrap();
    space
        .write(0x1fff_7840, Width::U32, 0x0000_ffff, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(sr(&flash) & SR_BSY, SR_BSY);

    let bytes = save(&flash);
    let restored = f4();
    restore(&restored, &bytes);
    assert_eq!(save(&restored), bytes);
    settle(&restored);
    assert_eq!(
        restored.otp_contents().unwrap()[0x40..0x44],
        0x0000_ffffu32.to_le_bytes()
    );
}

// ---------------------------------------------------------------------------
// The F2/F4 bus stall (RM0090 §3.5, RM0033 §2.3)
// ---------------------------------------------------------------------------

/// An F4 with `PG` and `PSIZE` = x32 set, as a driver leaves it to program
/// words.
fn f4_programming(flash: &Flash) {
    unlock(flash);
    flash.poke(F4_CR, CR_PG | (0b10 << 8)).unwrap();
}

#[test]
fn an_f4_word_reads_back_programmed_the_moment_its_store_is_taken() {
    // "Read operations are processed correctly once the program operation
    // has completed": a read the store serves cannot be held, so it has to
    // see what the held read would have.
    let flash = f4();
    f4_programming(&flash);
    flash.store(0x4000, &0x1234_5678u32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash) & SR_BSY, SR_BSY, "the program still runs");
    assert_eq!(word(&flash, 0x4000), 0x1234_5678);
    settle(&flash);
    assert_eq!(
        word(&flash, 0x4000),
        0x1234_5678,
        "completing changes nothing"
    );
    assert_eq!(sr(&flash) & (SR_EOP | F4_ERRORS), SR_EOP);
}

#[test]
fn a_second_f4_store_while_busy_waits_for_the_first_instead_of_pgserr() {
    let flash = f4();
    f4_programming(&flash);
    flash.store(0x4000, &0x1234_5678u32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash) & SR_BSY, SR_BSY);
    // No `BSY` poll in between, as Trezor One 1.6.2–1.9.3 store.
    flash.store(0x4004, &0x9abc_def0u32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash) & SR_PGSERR, 0, "the store waited, not failed");
    assert_eq!(
        sr(&flash) & (SR_EOP | SR_BSY),
        SR_EOP | SR_BSY,
        "the first program ended at the second store, which now runs"
    );
    settle(&flash);
    assert_eq!(word(&flash, 0x4000), 0x1234_5678);
    assert_eq!(word(&flash, 0x4004), 0x9abc_def0);
    assert_eq!(sr(&flash) & F4_ERRORS, 0);
}

#[test]
fn the_second_program_runs_its_whole_time_from_the_end_of_the_first() {
    // The second store's operation begins where the stall ends, so it costs
    // its own `program-time` after the first one's, not alongside it.
    let flash = f4();
    f4_programming(&flash);
    let t0 = Device::current_tick(&flash);
    flash.store(0x4000, &0u32.to_le_bytes()).unwrap();
    let first = Device::next_event_tick(&flash).expect("a deadline");
    assert_eq!(first, t0 + DEFAULT_PROGRAM_TIME);
    flash.store(0x4004, &0u32.to_le_bytes()).unwrap();
    assert_eq!(
        Device::next_event_tick(&flash),
        Some(first + DEFAULT_PROGRAM_TIME)
    );
}

#[test]
fn an_f4_sector_reads_erased_while_its_erase_still_runs() {
    let flash = f4();
    flash.load_image(0x4000, &alloc::vec![0u8; 0x4000]).unwrap();
    unlock(&flash);
    flash.poke(F4_CR, F4_CR_SER | (1 << 3) | CR_STRT).unwrap();
    assert_eq!(sr(&flash) & SR_BSY, SR_BSY);
    assert!(flash.contents()[0x4000..0x8000].iter().all(|&b| b == 0xff));
    assert!(
        flash.contents()[0x8000..0x8010].iter().all(|&b| b == 0xff),
        "and nothing past the sector, which was erased to begin with"
    );
}

#[test]
fn a_guarded_f4_read_during_an_operation_completes_it_and_a_debug_read_does_not() {
    let props = Props::new()
        .with("variant", Value::Str(String::from("f4")))
        .with("size", Value::Uint(F4_SIZE))
        .with("read-guard", Value::Bool(true));
    let flash = Flash::new(&props).expect("a guarded F4");
    assert_eq!(read_child(&flash), "flash.guarded");
    let space = mapped(&flash);
    unlock(&flash);
    flash.poke(F4_CR, F4_CR_SER | (1 << 3) | CR_STRT).unwrap();

    // A debugger looks: it reads the cells and moves nothing.
    assert_eq!(
        space
            .read(0x0800_4000, Width::U32, MemAttrs::DEBUG)
            .unwrap(),
        0xffff_ffff
    );
    assert_eq!(sr(&flash) & SR_BSY, SR_BSY, "a debug read never waits");

    // A fetch is held until the erase is over, and so ends it.
    assert_eq!(
        space.read(0x0800_4000, Width::U16, fetch()).unwrap(),
        0xffff
    );
    assert_eq!(sr(&flash) & (SR_BSY | SR_EOP), SR_EOP);
    assert_eq!(Device::next_event_tick(&flash), None);
}

#[test]
fn an_l4_store_while_busy_is_still_a_sequence_error() {
    // The stall is the F2/F4's. The L4 keeps its documented behaviour.
    let flash = l4();
    unlock(&flash);
    let cr = cr(&flash);
    flash.poke(cr, flash.peek(cr) | 1).unwrap();
    flash.store(0x100, &0u32.to_le_bytes()).unwrap();
    flash.store(0x104, &0u32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash) & SR_BSY, SR_BSY);
    flash.store(0x108, &0u32.to_le_bytes()).unwrap();
    assert_eq!(sr(&flash) & SR_PGSERR, SR_PGSERR);
}

// ---------------------------------------------------------------------------
// The system bootloader's port
// ---------------------------------------------------------------------------

#[test]
fn only_a_one_bank_part_publishes_a_bootloader_port() {
    assert!(c0().port().is_some());
    assert!(Device::export(&c0(), ExportId::FLASH_PORT).is_some());
    assert!(f4().port().is_none());
    assert!(Device::export(&f4(), ExportId::FLASH_PORT).is_none());
    assert!(Device::export(&c0(), ExportId::TIMEBASE).is_none());
}

#[test]
fn the_port_programs_double_words_once_and_pads_a_partial_one() {
    let flash = c0();
    let port = flash.port().unwrap();
    assert_eq!(port.size(), C0_SIZE);
    assert_eq!(port.page_size(), C0_PAGE);
    port.program(0x10, &[1, 2, 3, 4, 5, 6, 7, 8, 9]).unwrap();
    let c = flash.contents();
    assert_eq!(&c[0x10..0x19], &[1, 2, 3, 4, 5, 6, 7, 8, 9]);
    assert_eq!(&c[0x19..0x20], &[0xff; 7], "the rest of the double word");
    // The padded double word is programmed now, so its tail is not erased.
    assert_eq!(port.program(0x19, &[0x42]), Err(PortError::NotErased));
    // But all-zero is allowed over anything (RM0490 §4.3.6).
    port.program(0x18, &[0; 8]).unwrap();
    assert_eq!(&flash.contents()[0x18..0x20], &[0; 8]);
    assert_eq!(
        port.program(C0_SIZE - 4, &[0; 8]),
        Err(PortError::OutOfRange)
    );
    // None of it touched the registers.
    assert_eq!(flash.peek(L4_SR), 0);
    assert_eq!(flash.peek(L4_CR), CR_LOCK | L4_CR_OPTLOCK);
}

#[test]
fn the_port_skips_protected_pages_and_refuses_a_mass_erase_under_them() {
    let flash = c0();
    flash.load_image(0, &[0u8; 4 * 2048]).unwrap();
    unlock(&flash);
    opt_unlock(&flash);
    flash.poke(L4_WRP1AR, (2 << 16) | 2).unwrap(); // page 2
    let port = flash.port().unwrap();
    assert_eq!(port.erase_page(1), Ok(true));
    assert_eq!(
        port.erase_page(2),
        Ok(false),
        "skipped, no error (AN4221 §2.7)"
    );
    assert_eq!(port.erase_page(16), Err(PortError::OutOfRange));
    let c = flash.contents();
    assert!(c[2048..4096].iter().all(|&b| b == 0xff));
    assert!(c[4096..6144].iter().all(|&b| b == 0));
    // A program into the protected page is skipped too.
    port.program(4096, &[0x55; 8]).unwrap();
    assert_eq!(&flash.contents()[4096..4104], &[0; 8]);
    assert_eq!(port.mass_erase(), Err(PortError::Protected));
    flash.poke(L4_WRP1AR, 0x7f).unwrap();
    port.mass_erase().unwrap();
    assert!(flash.contents().iter().all(|&b| b == 0xff));
    // And the empty check sees it at the next option-byte load.
    Device::reset(&flash, ResetKind::Cold);
    assert_ne!(port.register(ACR) & WB_ACR_EMPTY, 0);
}

// ---------------------------------------------------------------------------
// The F2/F4 datasheet times (rsemu#175)
// ---------------------------------------------------------------------------

/// An F407 on the 8 MHz HSE its boards give it, told that rate.
fn f4_timed(extra: &[(&str, u64)]) -> Flash {
    let mut props = Props::new()
        .with("variant", Value::Str(String::from("f4")))
        .with("size", Value::Uint(F4_SIZE))
        .with("clock-hz", Value::Uint(8_000_000));
    for (name, value) in extra {
        props = props.with(*name, Value::Uint(*value));
    }
    Flash::new(&props).expect("a timed F4")
}

/// The ticks the running operation has left.
fn left(flash: &Flash) -> u64 {
    Device::next_event_tick(flash).expect("an operation") - Device::current_tick(flash)
}

#[test]
fn an_f4_given_its_clock_takes_the_datasheet_times_for_its_psize() {
    // tPROG: 16 µs, 128 ticks of 8 MHz, at every PSIZE.
    for psize in 0..3u32 {
        let flash = f4_timed(&[]);
        unlock(&flash);
        flash.poke(F4_CR, CR_PG | (psize << 8)).unwrap();
        let width = 1usize << psize;
        flash.store(0x4000, &[0u8; 8][..width]).unwrap();
        assert_eq!(sr(&flash) & F4_ERRORS, 0);
        assert_eq!(left(&flash), 128, "PSIZE {psize}");
    }
    // tERASE16KB, tERASE64KB and tERASE128KB by the sector, at x8 and x32.
    for (psize, snb, ms) in [
        (0u32, 1u32, 400u64),
        (2, 1, 250),
        (0, 4, 1200),
        (2, 4, 550),
        (1, 5, 1300),
        (2, 5, 1000),
        (3, 5, 875),
    ] {
        let flash = f4_timed(&[]);
        unlock(&flash);
        flash
            .poke(F4_CR, F4_CR_SER | (snb << 3) | (psize << 8) | CR_STRT)
            .unwrap();
        assert_eq!(left(&flash), ms * 8_000, "sector {snb} at PSIZE {psize}");
    }
    // tME: 8 s at x32.
    let flash = f4_timed(&[]);
    unlock(&flash);
    flash.poke(F4_CR, F4_CR_MER | (2 << 8) | CR_STRT).unwrap();
    assert_eq!(left(&flash), 64_000_000);

    // A time the board writes still wins.
    let flash = f4_timed(&[("program-time", 3)]);
    unlock(&flash);
    flash.poke(F4_CR, CR_PG | (2 << 8)).unwrap();
    flash.store(0x4000, &[0u8; 4]).unwrap();
    assert_eq!(left(&flash), 3);

    // Without `clock-hz`, the short defaults, as before.
    let flash = f4();
    unlock(&flash);
    flash.poke(F4_CR, CR_PG | (2 << 8)).unwrap();
    flash.store(0x4000, &[0u8; 4]).unwrap();
    assert_eq!(left(&flash), DEFAULT_PROGRAM_TIME);
}

#[test]
fn clock_hz_is_the_f4_s_alone_and_never_zero() {
    for (variant, hz) in [("l4", 8_000_000u64), ("f4", 0)] {
        let props = Props::new()
            .with("variant", Value::Str(String::from(variant)))
            .with("size", Value::Uint(F4_SIZE))
            .with("clock-hz", Value::Uint(hz));
        assert!(Flash::new(&props).is_err(), "{variant} at {hz} Hz");
    }
}

// ---------------------------------------------------------------------------
// The block-based words on a part with 256-page banks (RM0456 §7.9)
// ---------------------------------------------------------------------------

/// A 4 MiB U5G9 with `TZEN = 1`: 256 pages a bank, eight block-based words.
fn u5g9_tz() -> Flash {
    Flash::new(
        &Props::new()
            .with("variant", Value::Str(String::from("u5")))
            .with("size", Value::Uint(4 * 1024 * 1024))
            .with("tzen", Value::Bool(true)),
    )
    .expect("a 4 MiB TrustZone U5")
}

#[test]
fn a_4_mib_part_decodes_eight_block_based_words_a_bank_and_a_2_mib_part_four() {
    let wide = u5g9_tz();
    let narrow = u5_tz();
    // SECBB1R1-R8 at 0x80, SECBB2R1-R8 at 0xA0, PRIVBB1R1-R8 at 0xD0,
    // PRIVBB2R1-R8 at 0xF0 (`FLASH_TypeDef`, stm32u5g9xx.h).
    for first in [0x80u64, 0xa0, 0xd0, 0xf0] {
        for i in 0..8u64 {
            let offset = first + 4 * i;
            let value = 0x5a00_0000 | offset as u32;
            for flash in [&wide, &narrow] {
                flash.poke_as(offset, value, S).unwrap();
            }
            assert_eq!(wide.peek(offset), value, "{offset:#x} on 4 MiB");
            let expect = if i < 4 { value } else { 0 };
            assert_eq!(narrow.peek(offset), expect, "{offset:#x} on 2 MiB");
        }
    }
    assert_eq!(
        Device::region(&wide, "regs").map(|r| r.len()),
        Some(0x110),
        "through PRIVBB2R8 at +0x10C"
    );
    // SECBB takes Secure writes only; PRIVBB anyone's.
    wide.poke_as(0x84, 0, NS).unwrap();
    assert_eq!(wide.peek(0x84), 0x5a00_0084);
    wide.poke_as(0x10c, 0, NS).unwrap();
    assert_eq!(wide.peek(0x10c), 0);
    // On a TZEN = 0 part SECBB is RAZ/WI.
    let plain = u5();
    plain.poke_as(0x80, 1, S).unwrap();
    assert_eq!(plain.peek(0x80), 0);
}

#[test]
fn a_secbb_bit_makes_its_page_secure_beside_the_watermark() {
    let flash = u5g9_tz();
    split_bank1(&flash);
    // Page 128 of bank 1: SECBB1R5 bit 0 (pages 128-159).
    flash.poke_as(0x90, 1, S).unwrap();
    unlock_as(&flash, U5_NSKEYR, NS);
    flash.poke_as(U5_NSCR, CR_PG | CR_ERRIE, NS).unwrap();
    flash
        .store_as(128 * 0x2000, &0u32.to_le_bytes(), NS)
        .unwrap();
    assert_eq!(
        flash.peek(U5_NSSR),
        SR_WRPERR | SR_OPERR,
        "page 128 is Secure"
    );
    clear_sr(&flash);
    quad_as(&flash, 129 * 0x2000, [1, 2, 3, 4], NS);
    settle(&flash);
    assert_eq!(word(&flash, 129 * 0x2000), 1, "page 129 is not");
}

/// `flash`'s snapshot chunk, as raw bytes.
fn raw_chunk(flash: &Flash) -> alloc::vec::Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("eflash", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("eflash", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(flash, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("eflash", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    let mut r = chunk.reader();
    r.take(r.remaining()).unwrap().to_vec()
}

/// Load raw chunk bytes into `flash`.
fn load_raw(flash: &Flash, raw: &[u8]) {
    let mut shape = MachineShape::new();
    shape.add_device("eflash", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("eflash", CLASS_NAME, STATE_VERSION).unwrap();
        chunk.write_all(raw).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("eflash", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(flash, &mut chunk.reader()).unwrap();
}

#[test]
fn the_last_four_words_survive_a_snapshot_and_an_older_one_loads_them_as_zero() {
    let saved = u5g9_tz();
    saved.poke_as(0x108, 0x1234_5678, S).unwrap();
    saved.poke_as(0xfc, 0x0bad_cafe, S).unwrap();
    let raw = raw_chunk(&saved);
    let restored = u5g9_tz();
    load_raw(&restored, &raw);
    assert_eq!(restored.peek(0x108), 0x1234_5678);
    assert_eq!(restored.peek(0xfc), 0x0bad_cafe);
    let words = |f: &Flash| f.shared.state.lock().words;
    assert_eq!(words(&restored), words(&saved));

    // What a build before the four words wrote: the same chunk, short of them.
    let old = u5g9_tz();
    load_raw(&old, &raw[..raw.len() - 16]);
    assert_eq!(old.peek(0x108), 0, "PRIVBB2R7 at its reset value");
    assert_eq!(old.peek(0xfc), 0x0bad_cafe);
}
