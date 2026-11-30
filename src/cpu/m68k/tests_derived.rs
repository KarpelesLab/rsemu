//! Tests for the interpreter's derived state: that a core which remembers
//! where its memory is behaves, to the last bus access, like one that asks
//! the address space every time.
//!
//! Two kinds. The first names each thing that can make a remembered answer
//! stale — a store by another master, a remap, a bank switch, a move to
//! another space — and shows the core following it. The second is the oracle:
//! the same core with every cache bypassed (`Derived::bypass`), run beside
//! the cached one over random code on a space with one of everything, and
//! held to the same registers, the same cycle count, the same memory and the
//! same accesses reaching the same device in the same order.

use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::core::space::{
    AddressSpace, MemAttrs, MemOps, MemResult, RamStore, Region, RegionRef, RomStore, RomWrite,
    UnassignedPolicy,
};
use crate::core::sync;
use crate::core::value::{Endian, Width};

use super::{Config, Coprocessor, M68k, Regs, isa};

const PAGE: u64 = 0x1000;
/// Where the test programs start.
const ENTRY: u32 = 0x400;

/// `NOP`.
const NOP: u16 = 0x4e71;

/// A device that answers every read from its offset and logs every access:
/// which way, where, how wide and what was written.
#[derive(Debug)]
struct Recorder {
    log: sync::Mutex<Vec<(bool, u64, usize, u64)>>,
    /// What a read returns in every word, or `None` for a pattern of the
    /// offset.
    word: Option<u16>,
}

impl Recorder {
    fn new(word: Option<u16>) -> Arc<Recorder> {
        Arc::new(Recorder {
            log: sync::Mutex::new(Vec::new()),
            word,
        })
    }

    fn log(&self) -> Vec<(bool, u64, usize, u64)> {
        self.log.lock().clone()
    }
}

impl MemOps for Recorder {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        self.log.lock().push((false, offset, dst.len(), 0));
        for (i, byte) in dst.iter_mut().enumerate() {
            let at = offset + i as u64;
            *byte = match self.word {
                Some(word) => word.to_be_bytes()[(at & 1) as usize],
                None => (at as u8).wrapping_mul(0x9d) ^ 0x5a,
            };
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], _attrs: MemAttrs) -> MemResult {
        let value = src.iter().fold(0u64, |acc, b| (acc << 8) | u64::from(*b));
        self.log.lock().push((true, offset, src.len(), value));
        Ok(())
    }
}

fn poke_word(ram: &RamStore, addr: u64, value: u16) {
    ram.write_at(addr, &value.to_be_bytes()).unwrap();
}

fn poke_long(ram: &RamStore, addr: u64, value: u32) {
    ram.write_at(addr, &value.to_be_bytes()).unwrap();
}

/// 64 KiB of RAM at zero holding a reset vector and `code` at [`ENTRY`].
fn program(code: &[u16]) -> Arc<RamStore> {
    let ram = Arc::new(RamStore::new(0x1_0000));
    poke_long(&ram, 0, 0x8000);
    poke_long(&ram, 4, ENTRY);
    for (i, word) in code.iter().enumerate() {
        poke_word(&ram, u64::from(ENTRY) + 2 * i as u64, *word);
    }
    ram
}

/// A 24-bit big-endian space with `ram` at zero.
fn space_over(ram: &Arc<RamStore>) -> Arc<AddressSpace> {
    let space = AddressSpace::new("cpu", 24)
        .with_endian(Endian::Big)
        .with_unassigned(UnassignedPolicy::FAULT);
    space
        .topology()
        .map(Region::ram("ram", ram.clone()).with_endian(Endian::Big), 0)
        .unwrap();
    Arc::new(space)
}

/// A 68000 attached to `space`, with the reset sequence run.
fn core_on(space: &Arc<AddressSpace>) -> Arc<M68k> {
    let cpu = Arc::new(M68k::new(Config::MC68000));
    cpu.attach_space(space.clone());
    cpu.step();
    cpu
}

/// `MOVEQ #n,D0`, three `NOP`s and a `BRA` back: a loop that says which
/// version of itself is being fetched.
fn marker(n: u8) -> [u16; 5] {
    [0x7000 | u16::from(n), NOP, NOP, NOP, 0x60f6]
}

#[test]
fn a_fetch_sees_a_store_another_master_made() {
    let ram = program(&marker(1));
    let space = space_over(&ram);
    let cpu = core_on(&space);
    // Long enough that every word of the loop has been fetched many times
    // over, so the page is as remembered as it will ever be.
    cpu.run(4_000);
    assert_eq!(cpu.regs().d[0], 1);
    // Another master rewrites the first instruction — through the space, as
    // a DMA would, and then straight into the store, as a loader would.
    space
        .write(u64::from(ENTRY), Width::U16, 0x7002, MemAttrs::DEFAULT)
        .unwrap();
    cpu.run(400);
    assert_eq!(cpu.regs().d[0], 2, "a store through the space was not seen");
    poke_word(&ram, u64::from(ENTRY), 0x7003);
    cpu.run(400);
    assert_eq!(cpu.regs().d[0], 3, "a store into the store was not seen");
}

#[test]
fn a_fetch_follows_a_remap() {
    let ram = program(&marker(1));
    let space = space_over(&ram);
    let cpu = core_on(&space);
    cpu.run(4_000);
    assert_eq!(cpu.regs().d[0], 1);
    // The same page, now answered by other memory.
    let over = program(&marker(9));
    let generation = space.generation();
    space
        .topology()
        .map_with_priority(Region::ram("over", over).with_endian(Endian::Big), 0, 1)
        .unwrap();
    assert_ne!(space.generation(), generation);
    cpu.run(400);
    assert_eq!(cpu.regs().d[0], 9, "the core went on fetching the old page");
}

#[test]
fn a_core_moved_to_another_space_fetches_from_it() {
    // Two spaces built the same way are at the same generation, which is the
    // one test a remembered page is put to. Only being told stands between
    // the core and the space it left.
    let first = space_over(&program(&marker(1)));
    let second = space_over(&program(&marker(5)));
    assert_eq!(first.generation(), second.generation());
    let cpu = core_on(&first);
    cpu.run(4_000);
    assert_eq!(cpu.regs().d[0], 1);
    cpu.attach_space(second);
    cpu.run(400);
    assert_eq!(
        cpu.regs().d[0],
        5,
        "the core is still reading the old space"
    );
}

#[test]
fn code_in_a_bank_switched_window_follows_the_bank() {
    // A bank switch slides a window's offset and bumps no generation, so a
    // page behind one must never be remembered at all.
    let ram = program(&[]);
    poke_long(&ram, 4, 0x2_0000);
    let banks = Arc::new(RamStore::new(2 * PAGE));
    for (bank, n) in [(0u64, 1u8), (1, 2)] {
        for (i, word) in marker(n).iter().enumerate() {
            poke_word(&banks, bank * PAGE + 2 * i as u64, *word);
        }
    }
    let space = space_over(&ram);
    let store: RegionRef = Region::ram("banks", banks).with_endian(Endian::Big).into();
    let window: RegionRef = Region::alias("bank", store.clone(), 0, PAGE)
        .unwrap()
        .into();
    {
        let mut topology = space.topology();
        topology.map(store, 0x4_0000).unwrap();
        topology.map(window.clone(), 0x2_0000).unwrap();
    }
    let cpu = core_on(&space);
    cpu.run(4_000);
    assert_eq!(cpu.regs().d[0], 1);
    let generation = space.generation();
    space.rebase(&window, PAGE).unwrap();
    assert_eq!(space.generation(), generation);
    cpu.run(400);
    assert_eq!(
        cpu.regs().d[0],
        2,
        "the window slid and the core did not see"
    );
}

#[test]
fn code_behind_a_device_is_fetched_from_the_device_every_time() {
    // A device is a call, every time: an instruction stream that comes out
    // of one costs it exactly one read per word fetched, in order.
    let ram = program(&[]);
    poke_long(&ram, 4, 0x2_0000);
    let space = space_over(&ram);
    let device = Recorder::new(Some(NOP));
    space
        .topology()
        .map(
            Region::io("device", PAGE, device.clone() as Arc<dyn MemOps>).with_endian(Endian::Big),
            0x2_0000,
        )
        .unwrap();
    let cpu = core_on(&space);
    // The reset sequence fetched the first two words; each NOP fetches one.
    assert_eq!(cpu.run(4 * 100), 4 * 100);
    let log = device.log();
    assert_eq!(log.len(), 102);
    for (i, access) in log.iter().enumerate() {
        assert_eq!(*access, (false, 2 * i as u64, 2, 0), "fetch {i}");
    }
}

/// `MOVE.W addr.L,D0` and a `BRA` back: a loop that says what a load from
/// `addr` currently returns. Twenty-six clocks an iteration — sixteen for
/// the move, three fetches and the load, and ten for the branch.
fn loader(addr: u32) -> [u16; 4] {
    [0x3039, (addr >> 16) as u16, addr as u16, 0x60f8]
}

/// The low word of `D0`: what [`loader`] last loaded.
fn loaded(cpu: &M68k) -> u16 {
    cpu.regs().d[0] as u16
}

#[test]
fn a_load_sees_a_store_another_master_made() {
    let ram = program(&loader(0x9000));
    poke_word(&ram, 0x9000, 0x1111);
    let space = space_over(&ram);
    let cpu = core_on(&space);
    cpu.run(4_000);
    assert_eq!(loaded(&cpu), 0x1111);
    space
        .write(0x9000, Width::U16, 0x2222, MemAttrs::DEFAULT)
        .unwrap();
    cpu.run(400);
    assert_eq!(
        loaded(&cpu),
        0x2222,
        "a store through the space was not seen"
    );
    poke_word(&ram, 0x9000, 0x3333);
    cpu.run(400);
    assert_eq!(loaded(&cpu), 0x3333, "a store into the store was not seen");
}

#[test]
fn a_load_follows_a_remap() {
    let ram = program(&loader(0x9000));
    poke_word(&ram, 0x9000, 0x1111);
    let space = space_over(&ram);
    let cpu = core_on(&space);
    cpu.run(4_000);
    assert_eq!(loaded(&cpu), 0x1111);
    // Other memory over the data page alone; the code stays where it was.
    let over = Arc::new(RamStore::new(PAGE));
    poke_word(&over, 0, 0x9999);
    space
        .topology()
        .map_with_priority(
            Region::ram("over", over).with_endian(Endian::Big),
            0x9000,
            1,
        )
        .unwrap();
    cpu.run(400);
    assert_eq!(
        loaded(&cpu),
        0x9999,
        "the core went on loading the old page"
    );
}

#[test]
fn a_core_moved_to_another_space_loads_from_it() {
    let (a, b) = (program(&loader(0x9000)), program(&loader(0x9000)));
    poke_word(&a, 0x9000, 0x1111);
    poke_word(&b, 0x9000, 0x5555);
    let (first, second) = (space_over(&a), space_over(&b));
    assert_eq!(first.generation(), second.generation());
    let cpu = core_on(&first);
    cpu.run(4_000);
    assert_eq!(loaded(&cpu), 0x1111);
    cpu.attach_space(second);
    cpu.run(400);
    assert_eq!(
        loaded(&cpu),
        0x5555,
        "the core is still reading the old space"
    );
}

#[test]
fn a_load_through_a_bank_switched_window_follows_the_bank() {
    let ram = program(&loader(0x2_0000));
    let banks = Arc::new(RamStore::new(2 * PAGE));
    poke_word(&banks, 0, 0x1111);
    poke_word(&banks, PAGE, 0x2222);
    let space = space_over(&ram);
    let store: RegionRef = Region::ram("banks", banks).with_endian(Endian::Big).into();
    let window: RegionRef = Region::alias("bank", store.clone(), 0, PAGE)
        .unwrap()
        .into();
    {
        let mut topology = space.topology();
        topology.map(store, 0x4_0000).unwrap();
        topology.map(window.clone(), 0x2_0000).unwrap();
    }
    let cpu = core_on(&space);
    cpu.run(4_000);
    assert_eq!(loaded(&cpu), 0x1111);
    space.rebase(&window, PAGE).unwrap();
    cpu.run(400);
    assert_eq!(
        loaded(&cpu),
        0x2222,
        "the window slid and the core did not see"
    );
}

#[test]
fn a_load_from_a_device_reaches_the_device_every_time() {
    // The read of a status register is an event the device counts: a loop
    // that polls one fifty times must have asked it fifty times.
    let ram = program(&loader(0x2_0000));
    let space = space_over(&ram);
    let device = Recorder::new(Some(0xbeef));
    space
        .topology()
        .map(
            Region::io("device", PAGE, device.clone() as Arc<dyn MemOps>).with_endian(Endian::Big),
            0x2_0000,
        )
        .unwrap();
    let cpu = core_on(&space);
    assert_eq!(cpu.run(26 * 50), 26 * 50);
    assert_eq!(loaded(&cpu), 0xbeef);
    assert_eq!(device.log(), alloc::vec![(false, 0, 2, 0); 50]);
}

/// `ADDQ.W #1,D0`, `MOVE.W D0,addr.L` and a `BRA` back: a loop that stores a
/// count at `addr`. Thirty clocks an iteration — four, sixteen and ten.
fn storer(addr: u32) -> [u16; 5] {
    [0x5240, 0x33c0, (addr >> 16) as u16, addr as u16, 0x60f6]
}

/// Run [`storer`] for `n` more iterations.
fn store_times(cpu: &M68k, n: u64) {
    assert_eq!(cpu.run(30 * n), 30 * n);
}

fn peek_word(store: &RamStore, at: u64) -> u16 {
    let mut bytes = [0u8; 2];
    store.read_at(at, &mut bytes).unwrap();
    u16::from_be_bytes(bytes)
}

#[test]
fn a_store_lands_in_the_store_and_marks_its_page() {
    let ram = program(&storer(0x9000));
    let space = space_over(&ram);
    let cpu = core_on(&space);
    ram.clear_dirty();
    store_times(&cpu, 10);
    assert_eq!(peek_word(&ram, 0x9000), 10);
    assert_eq!(space.read(0x9000, Width::U16, MemAttrs::DEFAULT), Ok(10));
    // The dirty bitmap is how a snapshot and a display find what changed; a
    // store that skipped it would be a store nobody redraws.
    let mut dirty = Vec::new();
    ram.for_each_dirty_page(|page| dirty.push(page));
    assert_eq!(dirty.len(), 1, "one page was written: {dirty:?}");
}

#[test]
fn a_store_follows_a_remap() {
    let ram = program(&storer(0x9000));
    let space = space_over(&ram);
    let cpu = core_on(&space);
    store_times(&cpu, 10);
    let over = Arc::new(RamStore::new(PAGE));
    space
        .topology()
        .map_with_priority(
            Region::ram("over", over.clone()).with_endian(Endian::Big),
            0x9000,
            1,
        )
        .unwrap();
    store_times(&cpu, 5);
    assert_eq!(peek_word(&over, 0), 15, "the store missed the new mapping");
    assert_eq!(peek_word(&ram, 0x9000), 10, "and went on into the old one");
}

#[test]
fn a_core_moved_to_another_space_stores_into_it() {
    let (a, b) = (program(&storer(0x9000)), program(&storer(0x9000)));
    let (first, second) = (space_over(&a), space_over(&b));
    assert_eq!(first.generation(), second.generation());
    let cpu = core_on(&first);
    store_times(&cpu, 10);
    cpu.attach_space(second);
    store_times(&cpu, 5);
    assert_eq!(peek_word(&b, 0x9000), 15);
    assert_eq!(
        peek_word(&a, 0x9000),
        10,
        "a store reached the space it left"
    );
}

#[test]
fn a_store_through_a_bank_switched_window_follows_the_bank() {
    let ram = program(&storer(0x2_0000));
    let banks = Arc::new(RamStore::new(2 * PAGE));
    let space = space_over(&ram);
    let store: RegionRef = Region::ram("banks", banks.clone())
        .with_endian(Endian::Big)
        .into();
    let window: RegionRef = Region::alias("bank", store.clone(), 0, PAGE)
        .unwrap()
        .into();
    {
        let mut topology = space.topology();
        topology.map(store, 0x4_0000).unwrap();
        topology.map(window.clone(), 0x2_0000).unwrap();
    }
    let cpu = core_on(&space);
    store_times(&cpu, 10);
    space.rebase(&window, PAGE).unwrap();
    store_times(&cpu, 5);
    assert_eq!(peek_word(&banks, PAGE), 15, "the store missed the new bank");
    assert_eq!(peek_word(&banks, 0), 10, "and went on into the old one");
}

#[test]
fn a_store_to_a_device_reaches_the_device_every_time() {
    // A write to a register is an event: fifty of them are fifty calls, with
    // the data each one carried, in order.
    let ram = program(&storer(0x2_0000));
    let space = space_over(&ram);
    let device = Recorder::new(None);
    space
        .topology()
        .map(
            Region::io("device", PAGE, device.clone() as Arc<dyn MemOps>).with_endian(Endian::Big),
            0x2_0000,
        )
        .unwrap();
    let cpu = core_on(&space);
    store_times(&cpu, 50);
    let expected: Vec<_> = (1..=50u64).map(|n| (true, 0, 2, n)).collect();
    assert_eq!(device.log(), expected);
}

#[test]
fn a_store_to_rom_is_what_the_rom_makes_of_it() {
    // ROM is plain memory to read and not to write: a store has to reach
    // the space, which swallows it or refuses it as the region says.
    for (on_write, faults) in [(RomWrite::Ignore, false), (RomWrite::Fault, true)] {
        let ram = program(&storer(0x2_0000));
        // A bus error parks on a `BRA` to itself.
        poke_long(&ram, 2 * 4, 0x600);
        poke_word(&ram, 0x600, 0x60fe);
        let space = space_over(&ram);
        let image = alloc::vec![0xa5u8; PAGE as usize];
        space
            .topology()
            .map(
                Region::rom("rom", Arc::new(RomStore::new(image)), on_write)
                    .with_endian(Endian::Big),
                0x2_0000,
            )
            .unwrap();
        let cpu = core_on(&space);
        cpu.run(30 * 10);
        assert_eq!(
            space.read(0x2_0000, Width::U16, MemAttrs::DEFAULT),
            Ok(0xa5a5),
            "{on_write:?}: the ROM changed"
        );
        assert_eq!(cpu.bus_faults().0 != 0, faults, "{on_write:?}");
        assert_eq!(cpu.regs().pc == 0x600, faults, "{on_write:?}");
    }
}

/// A space with one of everything a core's access can land on, and the
/// handles a test needs to move it and to see what reached the device.
struct Mixed {
    cpu: Arc<M68k>,
    space: Arc<AddressSpace>,
    ram: Arc<RamStore>,
    banks: Arc<RamStore>,
    window: RegionRef,
    device: Arc<Recorder>,
}

/// Where the regions of [`Mixed`] sit.
const ROM_AT: u32 = 0x1_0000;
const DEVICE_AT: u32 = 0x2_0000;
const WINDOW_AT: u32 = 0x3_0000;
const MIRROR_AT: u32 = 0x4_0000;
const BANKS_AT: u32 = 0x5_0000;

fn xorshift(x: &mut u64) -> u64 {
    *x ^= *x << 13;
    *x ^= *x >> 7;
    *x ^= *x << 17;
    *x
}

/// RAM (code, vectors, stack), a ROM, a logging device, a bank-switched
/// window, a mirror of the RAM and a hole, all filled from `seed`.
fn mixed(cfg: Config, seed: u64) -> Mixed {
    let mut x = seed | 1;
    let ram = Arc::new(RamStore::new(0x1_0000));
    for at in (0x400..0x1_0000u64).step_by(2) {
        poke_word(&ram, at, xorshift(&mut x) as u16);
    }
    for vector in 0..256u64 {
        poke_long(&ram, vector * 4, 0x400 + (xorshift(&mut x) as u32 & 0xfbfe));
    }
    poke_long(&ram, 0, 0x8000 + (xorshift(&mut x) as u32 & 0x3ffe));
    let image: Vec<u8> = (0..2 * PAGE).map(|_| xorshift(&mut x) as u8).collect();
    let banks = Arc::new(RamStore::new(2 * PAGE));
    for at in (0..2 * PAGE).step_by(2) {
        poke_word(&banks, at, xorshift(&mut x) as u16);
    }
    let device = Recorder::new(None);

    let bits = if cfg.model.address_mask() == 0x00ff_ffff {
        24
    } else {
        32
    };
    let space = AddressSpace::new("cpu", bits)
        .with_endian(Endian::Big)
        .with_unassigned(UnassignedPolicy::FAULT);
    let main: RegionRef = Region::ram("ram", ram.clone())
        .with_endian(Endian::Big)
        .into();
    let store: RegionRef = Region::ram("banks", banks.clone())
        .with_endian(Endian::Big)
        .into();
    let window: RegionRef = Region::alias("bank", store.clone(), 0, PAGE)
        .unwrap()
        .into();
    {
        let mut topology = space.topology();
        topology.map(main.clone(), 0).unwrap();
        topology
            .map(
                Region::rom("rom", Arc::new(RomStore::new(image)), RomWrite::Ignore)
                    .with_endian(Endian::Big),
                u64::from(ROM_AT),
            )
            .unwrap();
        topology
            .map(
                Region::io("device", PAGE, device.clone() as Arc<dyn MemOps>)
                    .with_endian(Endian::Big),
                u64::from(DEVICE_AT),
            )
            .unwrap();
        topology.map(window.clone(), u64::from(WINDOW_AT)).unwrap();
        topology
            .map(
                Region::mirror("mirror", main, 0x2_0000).unwrap(),
                u64::from(MIRROR_AT),
            )
            .unwrap();
        topology.map(store, u64::from(BANKS_AT)).unwrap();
    }
    let space = Arc::new(space);
    let cpu = Arc::new(M68k::new(cfg));
    cpu.attach_space(space.clone());
    Mixed {
        cpu,
        space,
        ram,
        banks,
        window,
        device,
    }
}

/// Point the address registers at one region each, so random code's
/// `(An)` modes land on all of them rather than on the hole.
fn aim(board: &Mixed, x: &mut u64) {
    let mut regs = board.cpu.regs();
    let bases = [
        0x9000, ROM_AT, DEVICE_AT, WINDOW_AT, MIRROR_AT, BANKS_AT, 0xa000,
    ];
    for (reg, base) in bases.into_iter().enumerate() {
        // Even, and far enough inside that a displacement stays inside.
        regs.a[reg] = base + 0x400 + (xorshift(x) as u32 & 0x3fe);
    }
    board.cpu.set_regs(regs);
}

fn core_state(board: &Mixed) -> (Regs, u64, u64, bool, bool, (u64, u32)) {
    (
        board.cpu.regs(),
        board.cpu.cycles(),
        board.cpu.cycle_debt(),
        board.cpu.is_halted(),
        board.cpu.is_stopped(),
        board.cpu.bus_faults(),
    )
}

fn image(store: &RamStore) -> Vec<u8> {
    let mut bytes = alloc::vec![0u8; store.len() as usize];
    store.read_at(0, &mut bytes).unwrap();
    bytes
}

/// The pages of `store` that have been written since it was made.
fn dirty(store: &RamStore) -> Vec<u64> {
    let mut pages = Vec::new();
    store.for_each_dirty_page(|page| pages.push(page));
    pages
}

/// The oracle. One core with everything it remembers switched off, so every
/// access is [`AddressSpace::read`] or [`AddressSpace::write`]; one as
/// shipped. Random code, on every processor, over a space with RAM, ROM, a
/// device, a bank-switched window, a mirror and a hole, with the window slid
/// and a region mapped over the code part way through.
///
/// What is compared is everything a guest or a device could tell the two
/// apart by: the register file and the prefetch queue, the cycle count and
/// the debt, the fault count, every byte of both stores, and the device's
/// log — each access that reached it, its direction, offset, width and data,
/// in order.
#[test]
fn a_core_that_remembers_is_a_core_that_asks() {
    let mut configs: Vec<Config> = isa::Model::ALL
        .iter()
        .map(|model| Config::MC68000.with_model(*model))
        .collect();
    configs.push(Config::MC68020.with_fpu(Coprocessor::M68881));
    configs.push(Config::MC68040);
    let mut reached_device = 0usize;
    let mut cycles = 0u64;
    for cfg in configs {
        for seed in 1..=48u64 {
            let seed = seed.wrapping_mul(0x9e37_79b9_7f4a_7c15);
            let asks = mixed(cfg, seed);
            let remembers = mixed(cfg, seed);
            asks.cpu.session.lock().derived.bypass = true;
            let mut x = seed ^ 0xaaaa;
            for round in 0..40 {
                let ticks = 1 + (xorshift(&mut x) >> 8) % 400;
                let pointers = xorshift(&mut x);
                for board in [&asks, &remembers] {
                    if round % 4 == 0 {
                        // Fresh pointers now and then: random code soon
                        // walks its own off into the hole.
                        aim(board, &mut { pointers });
                    }
                    match round {
                        // The window slides: no generation moves.
                        13 => board.space.rebase(&board.window, PAGE).unwrap(),
                        // Other memory answers where the code was.
                        22 => {
                            let over = Arc::new(RamStore::new(0x4000));
                            let mut fill = seed ^ 0x1234;
                            for at in (0..0x4000u64).step_by(2) {
                                poke_word(&over, at, xorshift(&mut fill) as u16);
                            }
                            board
                                .space
                                .topology()
                                .map_with_priority(
                                    Region::ram("over", over).with_endian(Endian::Big),
                                    0x4000,
                                    1,
                                )
                                .unwrap();
                        }
                        29 => board.space.rebase(&board.window, 0).unwrap(),
                        _ => {}
                    }
                    assert_eq!(board.cpu.run_budget(ticks), ticks);
                }
                assert_eq!(
                    core_state(&remembers),
                    core_state(&asks),
                    "{cfg:?} seed {seed:#x} round {round}"
                );
            }
            assert!(
                image(&remembers.ram) == image(&asks.ram),
                "{cfg:?} seed {seed:#x}: the two cores left different RAM"
            );
            assert!(
                image(&remembers.banks) == image(&asks.banks),
                "{cfg:?} seed {seed:#x}: the two cores left different banks"
            );
            assert_eq!(
                (dirty(&remembers.ram), dirty(&remembers.banks)),
                (dirty(&asks.ram), dirty(&asks.banks)),
                "{cfg:?} seed {seed:#x}: the two cores dirtied different pages"
            );
            let log = remembers.device.log();
            assert_eq!(
                log,
                asks.device.log(),
                "{cfg:?} seed {seed:#x}: the device saw different accesses"
            );
            reached_device += log.len();
            cycles += remembers.cpu.cycles();
        }
    }
    // Two cores that both halted at once, or never left RAM, would agree and
    // prove nothing.
    assert!(
        reached_device > 1_000,
        "only {reached_device} device accesses"
    );
    assert!(cycles > 1_000_000, "only {cycles} cycles were compared");
}
