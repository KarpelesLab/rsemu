use super::*;
use crate::core::space::{Mapping, MonitorSlot, Perms, RamStore, Region};
use crate::cpu::riscv::{Engine, Hart};
use alloc::format;

/// How much RAM a test hart gets, at address zero.
const RAM: u64 = 0x1_0000;

/// A one-register block that asserts this hart's machine timer line when
/// it is read, and does nothing else.
#[derive(Debug)]
struct RaiseOnRead {
    hart: crate::core::sync::Mutex<alloc::sync::Weak<Hart>>,
}

impl crate::core::space::MemOps for RaiseOnRead {
    fn read(&self, _offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        dst.fill(0);
        if attrs.debug {
            return Ok(());
        }
        if let Some(hart) = self.hart.lock().upgrade() {
            hart.set_interrupt(crate::cpu::riscv::irq::MTI, true);
        }
        Ok(())
    }

    fn write(&self, _offset: u64, _src: &[u8], _attrs: MemAttrs) -> MemResult {
        Ok(())
    }
}

/// `RAISER` at zero with [`RaiseOnRead`] mapped just past the RAM.
fn raising_hart(engine: Engine) -> Arc<Hart> {
    let ram = Arc::new(RamStore::new(RAM));
    write_words(&ram, 0, &RAISER);
    let dev = Arc::new(RaiseOnRead {
        hart: crate::core::sync::Mutex::with_rank(
            crate::core::sync::LockRank::LEAF,
            alloc::sync::Weak::new(),
        ),
    });
    let space = AddressSpace::new("mem", 64);
    {
        let mut topo = space.topology();
        topo.map_with_perms(Region::ram("ram", ram), 0, Perms::RWX)
            .expect("nothing else is mapped");
        topo.map(
            Region::io(
                "raiser",
                0x1000,
                Arc::clone(&dev) as Arc<dyn crate::core::space::MemOps>,
            ),
            RAM,
        )
        .expect("it does not overlap the RAM");
    }
    let hart = Arc::new(Hart::new(Config::rv64gc().with_reset_vector(0)).with_engine(engine));
    hart.attach_space(Arc::new(space));
    *dev.hart.lock() = Arc::downgrade(&hart);
    hart
}

/// A load from a device that raises an interrupt, four instructions from
/// the end of a lifted trace.
const RAISER: [u32; 9] = [
    0x0001_03b7, // lui    x7, 0x10        ; the device, just past the RAM
    0x3004_6073, // csrrsi x0, mstatus, 8  ; MIE
    0x0800_0313, // addi   x6, x0, 0x80    ; MTI
    0x3043_2073, // csrrs  x0, mie, x6
    0x0003_be03, // ld     x28, 0(x7)      ; raises MTI   <- 0x10
    0x0012_8293, // addi   x5, x5, 1
    0x0012_8293, // addi   x5, x5, 1
    0x0012_8293, // addi   x5, x5, 1
    0xff1f_f06f, // jal    x0, -16
];

#[test]
fn a_load_that_raises_an_interrupt_is_taken_where_the_interpreter_takes_it() {
    for engine in [Engine::Jit, Engine::JitHost] {
        let interp = raising_hart(Engine::Interp);
        let jit = raising_hart(engine);
        for n in 0..8 {
            let a = interp.run_budget(1000);
            let b = jit.run_budget(1000);
            assert_eq!(a, b, "quantum {n}: different budgets under {engine:?}");
        }
        assert_eq!(
            interp.csrs().mcause,
            (1u64 << 63) | 7,
            "the fixture never took a machine timer interrupt"
        );
        assert_eq!(
            interp.csrs().mepc,
            jit.csrs().mepc,
            "mepc under {engine:?}: interpreter {:#x}, translated {:#x}",
            interp.csrs().mepc,
            jit.csrs().mepc,
        );
        assert_eq!(interp.x(5), jit.x(5), "x5 under {engine:?}");
        assert_eq!(interp.cycles(), jit.cycles(), "cycles under {engine:?}");
    }
}

/// A one-register block that asserts this hart's machine timer line when it
/// is **written**, and does nothing else.
///
/// The store half of [`RaiseOnRead`], and the first of the two answers
/// [`Smc::HostGuard`] owes. It used to need no answer at all: a store ended
/// its block, so whatever it raised was seen by the next boundary's
/// [`admit`]. `riscv.clint` is this device on the shipped board — a write
/// to `mtimecmp` republishes, and a comparator the guest moved into the
/// round that is already running is crossed there and then.
#[derive(Debug)]
struct RaiseOnWrite {
    hart: crate::core::sync::Mutex<alloc::sync::Weak<Hart>>,
}

impl crate::core::space::MemOps for RaiseOnWrite {
    fn read(&self, _offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        dst.fill(0);
        Ok(())
    }

    fn write(&self, _offset: u64, _src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            return Ok(());
        }
        if let Some(hart) = self.hart.lock().upgrade() {
            hart.set_interrupt(crate::cpu::riscv::irq::MTI, true);
        }
        Ok(())
    }
}

/// [`STORE_RAISER`] at zero with [`RaiseOnWrite`] mapped just past the RAM.
fn store_raising_hart(engine: Engine) -> Arc<Hart> {
    let ram = Arc::new(RamStore::new(RAM));
    write_words(&ram, 0, &STORE_RAISER);
    let dev = Arc::new(RaiseOnWrite {
        hart: crate::core::sync::Mutex::with_rank(
            crate::core::sync::LockRank::LEAF,
            alloc::sync::Weak::new(),
        ),
    });
    let space = AddressSpace::new("mem", 64);
    {
        let mut topo = space.topology();
        topo.map_with_perms(Region::ram("ram", ram), 0, Perms::RWX)
            .expect("nothing else is mapped");
        topo.map(
            Region::io(
                "raiser",
                0x1000,
                Arc::clone(&dev) as Arc<dyn crate::core::space::MemOps>,
            ),
            RAM,
        )
        .expect("it does not overlap the RAM");
    }
    let hart = Arc::new(Hart::new(Config::rv64gc().with_reset_vector(0)).with_engine(engine));
    hart.attach_space(Arc::new(space));
    *dev.hart.lock() = Arc::downgrade(&hart);
    hart
}

/// A store to a device that raises an interrupt, three instructions from
/// the end of a lifted trace.
///
/// [`RAISER`] with the `ld` replaced by an `sd`, so the two fixtures differ
/// in exactly the thing under test. Under [`Smc::EndBlock`] the `sd` was
/// the last instruction of its block and this ran identically for a reason
/// that no longer exists.
const STORE_RAISER: [u32; 9] = [
    0x0001_03b7, // lui    x7, 0x10        ; the device, just past the RAM
    0x3004_6073, // csrrsi x0, mstatus, 8  ; MIE
    0x0800_0313, // addi   x6, x0, 0x80    ; MTI
    0x3043_2073, // csrrs  x0, mie, x6
    0x01c3_b023, // sd     x28, 0(x7)      ; raises MTI   <- 0x10
    0x0012_8293, // addi   x5, x5, 1
    0x0012_8293, // addi   x5, x5, 1
    0x0012_8293, // addi   x5, x5, 1
    0xff1f_f06f, // jal    x0, -16
];

#[test]
fn a_store_that_raises_an_interrupt_is_taken_where_the_interpreter_takes_it() {
    for engine in [Engine::Jit, Engine::JitHost] {
        let interp = store_raising_hart(Engine::Interp);
        let jit = store_raising_hart(engine);
        for n in 0..8 {
            let a = interp.run_budget(1000);
            let b = jit.run_budget(1000);
            assert_eq!(a, b, "quantum {n}: different budgets under {engine:?}");
        }
        assert_eq!(
            interp.csrs().mcause,
            (1u64 << 63) | 7,
            "the fixture never took a machine timer interrupt"
        );
        assert_eq!(
            interp.csrs().mepc,
            jit.csrs().mepc,
            "mepc under {engine:?}: interpreter {:#x}, translated {:#x}. A block \
                 that ran on past the store it raised on takes the trap three \
                 instructions late.",
            interp.csrs().mepc,
            jit.csrs().mepc,
        );
        assert_eq!(interp.x(5), jit.x(5), "x5 under {engine:?}");
        assert_eq!(interp.cycles(), jit.cycles(), "cycles under {engine:?}");
    }
}

/// A one-register block that pulses this hart's reset pin when it is
/// written: `riscv.syscon` taking its reset command, which is this device
/// on the shipped board (`wire test.reset -> cpu0.reset`).
#[derive(Debug)]
struct ResetOnWrite {
    hart: crate::core::sync::Mutex<alloc::sync::Weak<Hart>>,
}

impl crate::core::space::MemOps for ResetOnWrite {
    fn read(&self, _offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        dst.fill(0);
        Ok(())
    }

    fn write(&self, _offset: u64, _src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            return Ok(());
        }
        // Cloned out, so the pin is driven with this device's lock
        // released.
        let hart = self.hart.lock().upgrade();
        if let Some(hart) = hart {
            hart.request_reset();
        }
        Ok(())
    }
}

/// Where [`RESETTER`]'s second store lands if it runs.
const RESET_MARK: u64 = 0x400;

/// A store that resets the hart, with a store into RAM behind it that a
/// reset hart never makes. RAM is what survives the reset to say so.
const RESETTER: [u32; 5] = [
    0x0001_03b7, // lui  x7, 0x10       ; the device, just past the RAM
    0x0010_0e13, // addi x28, x0, 1
    0x01c3_b023, // sd   x28, 0(x7)     ; pulses reset
    0x41c0_3023, // sd   x28, 0x400(x0) ; must not run
    0x0000_006f, // jal  x0, 0
];

/// [`RESETTER`] at zero with [`ResetOnWrite`] mapped just past the RAM.
fn resetting_hart(engine: Engine) -> (Arc<Hart>, Arc<RamStore>) {
    let ram = Arc::new(RamStore::new(RAM));
    write_words(&ram, 0, &RESETTER);
    let dev = Arc::new(ResetOnWrite {
        hart: crate::core::sync::Mutex::with_rank(
            crate::core::sync::LockRank::LEAF,
            alloc::sync::Weak::new(),
        ),
    });
    let space = AddressSpace::new("mem", 64);
    {
        let mut topo = space.topology();
        topo.map_with_perms(Region::ram("ram", Arc::clone(&ram)), 0, Perms::RWX)
            .expect("nothing else is mapped");
        topo.map(
            Region::io(
                "resetter",
                0x1000,
                Arc::clone(&dev) as Arc<dyn crate::core::space::MemOps>,
            ),
            RAM,
        )
        .expect("it does not overlap the RAM");
    }
    let hart = Arc::new(Hart::new(Config::rv64gc().with_reset_vector(0)).with_engine(engine));
    hart.attach_space(Arc::new(space));
    *dev.hart.lock() = Arc::downgrade(&hart);
    (hart, ram)
}

/// The reset latch is the interpreter's to fold in before every
/// instruction, and a translated run folds it in once, before the chain.
/// A store that pulses the pin therefore has to end the run at its own
/// boundary, or the rest of the chain executes on a hart that was reset
/// before it.
#[test]
fn a_store_that_resets_the_hart_is_taken_where_the_interpreter_takes_it() {
    for engine in [Engine::Jit, Engine::JitHost] {
        let (interp, interp_ram) = resetting_hart(Engine::Interp);
        let (jit, jit_ram) = resetting_hart(engine);
        for n in 0..8 {
            let a = interp.run_budget(1000);
            let b = jit.run_budget(1000);
            assert_eq!(a, b, "quantum {n}: different budgets under {engine:?}");
            assert_eq!(interp.pc(), jit.pc(), "pc, quantum {n} under {engine:?}");
            assert_eq!(
                interp.cycles(),
                jit.cycles(),
                "cycles, quantum {n} under {engine:?}"
            );
        }
        assert_eq!(
            interp_ram.read_u8(RESET_MARK).expect("in range"),
            0,
            "the fixture: the interpreter resets before the second store"
        );
        assert_eq!(
            jit_ram.read_u8(RESET_MARK).expect("in range"),
            0,
            "{engine:?} ran the store behind the one that reset the hart"
        );
    }
}

/// An Sv39 root page table that lives **in a device** rather than in DRAM,
/// and asserts this hart's machine timer line on the `at`-th walk that
/// reads it.
///
/// Not a hypothetical shape. `satp` is a guest-written register with no
/// range check on either side of it — `mmu::root` is a field mask —
/// and a walk reads its entries through the ordinary
/// [`AddressSpace`], with `MemAttrs::debug` clear, so whatever is mapped
/// there answers and gets to do what it likes. `machines/riscv-virt.machine`
/// maps `riscv.clint` at `0x0200_0000` with constraints of `U32`..`U64` on
/// natural alignment, which is exactly what an eight-byte Sv39 descriptor
/// read is; the CLINT is lazily advanced, so answering catches it up to
/// this hart and drives `mtip` for every comparator that crossed. That is
/// this device, with the incidental parts removed.
#[derive(Debug)]
struct TableThatRaises {
    hart: crate::core::sync::Mutex<alloc::sync::Weak<Hart>>,
    /// How many walks have read it, and which one raises.
    seen: crate::core::sync::AtomicU64,
    at: u64,
}

/// The one descriptor [`TableThatRaises`] holds: a **level-2 leaf**, so
/// virtual `0` to 1 GiB identity-maps onto physical `0` to 1 GiB in one
/// access.
///
/// `V | R | W | X | A | D`, with a zero `PPN`. `A` and `D` are set so that
/// `mmu::translate` owes no write-back — a walk that updated the bits would
/// be a *store* into the device, which is a second question and not this
/// one.
const GIGAPAGE: u64 = 0xcf;

impl crate::core::space::MemOps for TableThatRaises {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        // Only index 0 is ever asked for: every virtual address this
        // fixture uses is below 1 GiB, so `VPN[2]` is zero.
        let word = if offset == 0 { GIGAPAGE } else { 0 };
        for (i, byte) in dst.iter_mut().enumerate() {
            *byte = (word >> (8 * i)) as u8;
        }
        if attrs.debug {
            return Ok(());
        }
        if self.seen.fetch_add(1, crate::core::sync::Ordering::Relaxed) == self.at
            && let Some(hart) = self.hart.lock().upgrade()
        {
            hart.set_interrupt(crate::cpu::riscv::irq::MTI, true);
        }
        Ok(())
    }

    fn write(&self, _offset: u64, _src: &[u8], _attrs: MemAttrs) -> MemResult {
        Ok(())
    }
}

/// Where [`TableThatRaises`] is mapped, and therefore what `satp` points
/// at.
const TABLE: u64 = RAM;

/// A hart in supervisor mode whose page table is [`TableThatRaises`].
///
/// `pmp_count` is zero because PMP is a *protection* on the physical
/// accesses a walk makes, and with entries present and none programmed an
/// S-mode walk is refused before the device is ever reached. A `virt`
/// board's firmware programs one covering entry and gets the same effect;
/// this is the shorter road to it.
fn walking_hart(engine: Engine, at: u64) -> Arc<Hart> {
    let ram = Arc::new(RamStore::new(RAM));
    write_words(&ram, 0, &SFENCE_LOOP);
    write_words(&ram, 0x1000, &SFENCE_LOOP_TAIL);
    let table = Arc::new(TableThatRaises {
        hart: crate::core::sync::Mutex::with_rank(
            crate::core::sync::LockRank::LEAF,
            alloc::sync::Weak::new(),
        ),
        seen: crate::core::sync::AtomicU64::new(0),
        at,
    });
    let space = AddressSpace::new("mem", 64);
    {
        let mut topo = space.topology();
        topo.map_with_perms(Region::ram("ram", ram), 0, Perms::RWX)
            .expect("nothing else is mapped");
        topo.map(
            Region::io(
                "table",
                0x1000,
                Arc::clone(&table) as Arc<dyn crate::core::space::MemOps>,
            ),
            TABLE,
        )
        .expect("it does not overlap the RAM");
    }
    let cfg = Config {
        pmp_count: 0,
        ..Config::rv64gc()
    }
    .with_reset_vector(0);
    let hart = Arc::new(Hart::new(cfg).with_engine(engine));
    hart.attach_space(Arc::new(space));
    let mut csrs = hart.csrs();
    csrs.priv_mode = crate::cpu::riscv::Priv::Supervisor;
    // Sv39, rooted at the device.
    csrs.satp = (8 << 60) | (TABLE >> 12);
    // A machine timer interrupt taken from supervisor mode needs no
    // `mstatus` bit: the current mode is below the target, so it is enabled
    // unconditionally (`Exec::pending_interrupt`).
    csrs.mie = crate::cpu::riscv::irq::MTI;
    hart.set_csrs(csrs);
    *table.hart.lock() = Arc::downgrade(&hart);
    hart
}

/// A loop that flushes its own translations and then runs **across a page
/// boundary**, so both of the two places a cold walk can happen are on it.
///
/// `sfence.vma` is outside the lifted subset, so `advance` interprets it
/// and returns; the next call starts at `0x08` with nothing in the fetch
/// set and walks in [`admit`]'s **prologue**. The `jal` at `0x10` then
/// leaves the page, and the successor's entry translation is a second cold
/// walk — this one inside `Frontend::enter`, at a *chained* boundary,
/// which is a different call site with the same window. Sweeping which
/// walk raises puts the interrupt on each of them in turn.
const SFENCE_LOOP: [u32; 5] = [
    0x0012_8293, // addi      x5, x5, 1
    0x1200_0073, // sfence.vma            ; every pass makes both pages cold
    0x0013_0313, // addi      x6, x6, 1
    0x0013_0313, // addi      x6, x6, 1
    0x7f10_006f, // jal       x0, +0xff0  ; to 0x1000, the next page
];

/// The other page of [`SFENCE_LOOP`], at `0x1000`.
const SFENCE_LOOP_TAIL: [u32; 4] = [
    0x0013_8393, // addi      x7, x7, 1
    0x0013_8393, // addi      x7, x7, 1
    0x0013_8393, // addi      x7, x7, 1
    0xff5f_e06f, // jal       x0, -0x100c ; back to 0
];

#[test]
fn a_walk_that_raises_an_interrupt_is_taken_where_the_interpreter_takes_it() {
    // The window `admit` closes with `Admitted::leave`, and the one the
    // module docs used to argue away with "a `virt` board puts page tables
    // in DRAM". Where a *board* puts them is not the question — `satp` is
    // the guest's, and nothing between it and the bus says a descriptor
    // has to come out of RAM.
    //
    // `admit` asks `Exec::pending_interrupt` and *then* charges the entry
    // fetch translation, so the walk in between used to be unwatched: the
    // wire came up, nothing looked again, and the block ran on to its
    // natural end with `mepc` naming an instruction the interpreter had
    // already passed. Sweeping which walk raises is what puts one of them
    // on the entry fetch rather than on a chained boundary the next
    // `admit` would have caught anyway.
    for engine in [Engine::Jit, Engine::JitHost] {
        let mut taken = 0usize;
        for at in 0..10u64 {
            let interp = walking_hart(Engine::Interp, at);
            let jit = walking_hart(engine, at);
            for n in 0..6 {
                let a = interp.run_budget(1000);
                let b = jit.run_budget(1000);
                assert_eq!(
                    a, b,
                    "walk {at}, quantum {n}: different budgets under {engine:?}"
                );
            }
            if interp.csrs().mcause == (1u64 << 63) | 7 {
                taken += 1;
            }
            assert_eq!(
                interp.csrs().mepc,
                jit.csrs().mepc,
                "walk {at} under {engine:?}: mepc {:#x} against {:#x}",
                interp.csrs().mepc,
                jit.csrs().mepc,
            );
            assert_eq!(interp.x(5), jit.x(5), "walk {at}: x5 under {engine:?}");
            assert_eq!(interp.x(6), jit.x(6), "walk {at}: x6 under {engine:?}");
            assert_eq!(interp.x(7), jit.x(7), "walk {at}: x7 under {engine:?}");
            assert_eq!(
                interp.cycles(),
                jit.cycles(),
                "walk {at}: cycles under {engine:?}"
            );
            let stats = jit.jit_stats().expect("a jit hart keeps statistics");
            assert!(stats.blocks > 0, "walk {at}: no block ran under {engine:?}");
        }
        assert!(
            taken > 0,
            "the fixture never took a machine timer interrupt under \
                 {engine:?}, so it proves nothing"
        );
    }
}

/// The page a declined boundary stands on, at **physical** `0x4000` and
/// virtual zero.
///
/// `sfence.vma` is outside the lifted subset, so every pass round this
/// loop makes both pages' fetch translations cold again — and it is on
/// *this* page, so the second page is not fetched between the flush and
/// the chained boundary that reaches it.
const DECLINE_LOOP: [u32; 5] = [
    0x0012_8293, // addi      x5, x5, 1
    0x1200_0073, // sfence.vma            ; cools both pages
    0x0013_0313, // addi      x6, x6, 1
    0x0013_0313, // addi      x6, x6, 1
    0x7f10_006f, // jal       x0, +0xff0  ; to 0x1000, off this page
];

/// The other page, at physical `0x5000` and virtual `0x1000`.
///
/// `fence` is outside the lifted subset, so the chained boundary the `jal`
/// above exits to is **declined** — with its cold entry translation
/// already charged.
const DECLINE_LOOP_TAIL: [u32; 3] = [
    0x0ff0_000f, // fence                 ; outside the subset
    0x0013_8393, // addi      x7, x7, 1
    0xffdf_e06f, // jal       x0, -0x1004 ; back to virtual zero
];

/// A supervisor-mode hart running [`DECLINE_LOOP`] under a **three-level**
/// Sv39 table.
///
/// Three levels rather than [`walking_hart`]'s one gigapage, because what
/// has to be reached is an allowance that runs out *inside* the walk: a
/// gigapage is one descriptor read and one tick, and three is a window
/// three times as wide.
fn declining_hart(engine: Engine) -> Hart {
    use super::super::mmu::pte;
    let ram = Arc::new(RamStore::new(RAM));
    write_words(&ram, 0x4000, &DECLINE_LOOP);
    write_words(&ram, 0x5000, &DECLINE_LOOP_TAIL);
    let poke = |addr: u64, value: u64| {
        for i in 0..8 {
            ram.write_u8(addr + i, (value >> (8 * i)) as u8)
                .expect("in range");
        }
    };
    // Virtual `0x0000` to physical `0x4000` and virtual `0x1000` to
    // physical `0x5000`. Both are inside one 2 MiB region, so they share
    // the upper two levels and differ only in the last table's index.
    let leaf = pte::V | pte::R | pte::X | pte::A;
    poke(0x1000, ((0x2000 >> 12) << 10) | pte::V);
    poke(0x2000, ((0x3000 >> 12) << 10) | pte::V);
    poke(0x3000, ((0x4000 >> 12) << 10) | leaf);
    poke(0x3008, ((0x5000 >> 12) << 10) | leaf);
    let space = AddressSpace::new("mem", 64);
    space
        .topology()
        .map_with_perms(Region::ram("ram", ram), 0, Perms::RWX)
        .expect("nothing else is mapped");
    // No PMP entries, as `mmu`'s own Sv39 fixture does it: with entries
    // implemented and none configured, an S-mode access is denied and the
    // walk under test never happens.
    let cfg = Config {
        pmp_count: 0,
        ..Config::rv64gc()
    }
    .with_reset_vector(0);
    let hart = Hart::new(cfg).with_engine(engine);
    hart.attach_space(Arc::new(space));
    let mut csrs = hart.csrs();
    csrs.priv_mode = crate::cpu::riscv::Priv::Supervisor;
    csrs.satp = (8 << 60) | (0x1000 >> 12);
    hart.set_csrs(csrs);
    hart
}

/// A chained boundary the frontend declines, on a page whose fetch
/// translation is **cold**, swept over the budgets that end a quantum
/// inside the walk.
///
/// This is `cpu::x86::engine`'s
/// `a_declined_boundary_over_a_cold_page_retires_its_instruction` on this
/// core, and it is here because that core's own report said the defect was
/// latent here: `jit::dispatch` charges a boundary's entry fetch
/// translation through `Frontend::enter` **before** it asks the frontend
/// whether a block may run there, so a declined boundary used to leave an
/// Sv39 walk charged with none of the instruction executed — and
/// `Hart::run_budget`'s `used < allowance` test then stood in exactly that
/// window, where the interpreter's stands in front of the whole of
/// `Exec::step`.
///
/// The budgets are swept over a **contiguous** range because the window is
/// only three ticks wide, and every column is compared after **every**
/// quantum rather than at the end of the run. That second half is the part
/// that had to be learned: the divergence self-corrects within two or three
/// quanta — the translated hart interprets the declined instruction on its
/// next call and the debts converge — so an `agree_built` over twelve
/// quanta that compares only the final state passes with the defect
/// present. Measured: 33 of these 61 budgets part on some quantum without
/// [`advance`]'s `Stop::Declined` arm, `pc` `0x1004` interpreted against
/// `0x1000` translated with `cycles` and `debt` each short by two, and 0 of
/// 61 with it.
#[test]
fn a_declined_boundary_over_a_cold_page_retires_its_instruction() {
    for engine in [Engine::Jit, Engine::JitHost] {
        for budget in 60u64..=120 {
            let interp = declining_hart(Engine::Interp);
            let jit = declining_hart(engine);
            for n in 0..12 {
                let a = interp.run_budget(budget);
                let b = jit.run_budget(budget);
                let at = || alloc::format!("budget {budget}, quantum {n}, {engine:?}");
                assert_eq!(a, b, "{}: different budgets consumed", at());
                assert_eq!(
                    interp.pc(),
                    jit.pc(),
                    "{}: the quantum ended on a different instruction — {:#x} \
                         interpreted against {:#x} translated",
                    at(),
                    interp.pc(),
                    jit.pc(),
                );
                assert_eq!(interp.cycles(), jit.cycles(), "{}: cycles", at());
                assert_eq!(
                    interp.cycle_debt(),
                    jit.cycle_debt(),
                    "{}: the carried overrun",
                    at(),
                );
                assert_eq!(interp.instret(), jit.instret(), "{}: instructions", at());
                for x in 0..32 {
                    assert_eq!(interp.x(x), jit.x(x), "{}: x{x}", at());
                }
            }
            let stats = jit.jit_stats().expect("a jit hart keeps statistics");
            assert!(
                stats.blocks > 0 && stats.interpreted > 0,
                "budget {budget} under {engine:?}: {} blocks and {} interpreted \
                     instructions, so this guest never reached a declined boundary at all",
                stats.blocks,
                stats.interpreted,
            );
        }
    }
}

/// Whether this build has a host code generator for this host, and so
/// whether anything can be served inline at all.
///
/// Written as a `cfg!` expression rather than a `#[cfg]` item so it is
/// compiled in every configuration and read by plain `if`s: a `const` whose
/// only readers sit inside `#[cfg]` blocks is dead code in the builds that
/// gate them out, and `dead_code` is denied.
const HOST_COMPILES: bool = cfg!(any(
    all(
        feature = "jit-x86",
        target_os = "linux",
        target_arch = "x86_64"
    ),
    all(
        feature = "jit-arm64",
        any(target_os = "linux", target_os = "macos"),
        target_arch = "aarch64"
    )
));

/// An inlined access publishes this hart's position, and an interpreted one
/// publishes the same number.
///
/// `TickCursor::set` is not bookkeeping: it compares the position against
/// the first tick at which some lazily-advanced device has an event of its
/// own and calls `TickCursor::reach`, which syncs every such device and
/// lets it drive its wires. **A lazily-advanced device's own event is
/// delivered by a publication and by nothing else**, so a block whose
/// accesses are all served inline used to stand still as far as the CLINT
/// was concerned — and on `riscv-virt` the CLINT is what `mtimecmp` arms
/// and what every timer interrupt comes out of.
///
/// Measured on [`FAR_LOOP`] before the publication existed: over one
/// 4 000-tick round the interpreter published 4 001 and the translated hart
/// **14**, and 14 again after eight rounds — once the shadow is warm
/// nothing in this loop leaves the fast path, so the cursor froze at the
/// last access a plan did not cover. `cpu::x86::engine`'s own numbers were
/// 4 010 against 118 on a comparable fixture, and it parted from its
/// interpreter on a real kernel because of it.
///
/// What is asserted is the publication rather than the delivery, because
/// arming a deadline is `core::sched`'s to do and is tested there. Two
/// harts, one budget at a time, and the published position compared after
/// each: they end every round on the same instruction with the same charge
/// count, so the last access of a round is the same access and the number
/// it published is the same number.
#[test]
fn an_inlined_access_publishes_the_position_an_interpreted_one_publishes() {
    use crate::core::sched::TickCursor;

    let interp = hart(Engine::Interp, &FAR_LOOP);
    let jit = hart(Engine::JitHost, &FAR_LOOP);
    let (left, right) = (TickCursor::new(), TickCursor::new());
    interp.attach_cursor(&left);
    jit.attach_cursor(&right);
    for round in 0..8 {
        interp.run_budget(4_000);
        jit.run_budget(4_000);
        assert_eq!(
            left.get(),
            right.get(),
            "round {round}: the interpreter published position {} and the \
                 translated hart {}. A lazily-advanced device's event is \
                 delivered by a publication and by nothing else",
            left.get(),
            right.get(),
        );
    }
    let s = jit.jit_stats().expect("a jit hart keeps statistics");
    assert!(
        !HOST_COMPILES || (s.fast_loads > 0 && s.fast_stores > 0),
        "nothing was served inline, so this proves nothing"
    );
}

/// x5 counts up, storing and reloading through x7, closed by a backward
/// `jal`. Every instruction is in the lifted subset, the loop's back edge
/// is direct so a trace merges it, and the store is what ends each block.
const LOOP: [u32; 7] = [
    0x0000_0397, // auipc x7, 0        ; x7 = 0
    0x0000_0293, // addi  x5, x0, 0
    0x0010_0313, // addi  x6, x0, 1
    0x0062_82b3, // add   x5, x5, x6   ; the loop starts here
    0x0453_b823, // sd    x5, 80(x7)
    0x0503_be03, // ld    x28, 80(x7)
    0xff5f_f06f, // jal   x0, -12
];

/// [`LOOP`] with its scratch word on a **different page** from its code.
///
/// `LOOP` stores at 80, which is inside the page it was lifted from, so
/// every block invalidates itself, every pass re-lifts, and nothing is
/// ever chained. That makes it the right fixture for self-modifying code
/// and a useless one for the block cache — measured, on the way to writing
/// `a_chain_really_chains_now_that_a_boundary_has_a_hook`: 1 024 blocks,
/// 1 024 translations and 1 024 invalidations. `lui x7, 1` moves the
/// scratch word to 0x1050 and the loop starts behaving like code.
const FAR_LOOP: [u32; 7] = [
    0x0000_13b7, // lui   x7, 1        ; x7 = 0x1000, the next page
    0x0000_0293, // addi  x5, x0, 0
    0x0010_0313, // addi  x6, x0, 1
    0x0062_82b3, // add   x5, x5, x6   ; the loop starts here
    0x0453_b823, // sd    x5, 80(x7)
    0x0503_be03, // ld    x28, 80(x7)
    0xff5f_f06f, // jal   x0, -12
];

/// A hart with `program` at zero and [`RAM`] bytes of RAM under it.
fn hart(engine: Engine, program: &[u32]) -> Hart {
    hart_mapped(engine, program, Perms::RWX)
}

/// [`hart`], with the RAM mapped on `perms` rather than on everything.
fn hart_mapped(engine: Engine, program: &[u32], perms: Perms) -> Hart {
    let ram = Arc::new(RamStore::new(RAM));
    write_words(&ram, 0, program);
    let space = AddressSpace::new("mem", 64);
    space
        .topology()
        .map_with_perms(Region::ram("ram", ram), 0, perms)
        .expect("nothing else is mapped");
    let hart = Hart::new(Config::rv64gc().with_reset_vector(0)).with_engine(engine);
    hart.attach_space(Arc::new(space));
    hart
}

/// `words` into `store`, little-endian, starting at `at`.
fn write_words(store: &RamStore, at: u64, words: &[u32]) {
    for (i, word) in words.iter().enumerate() {
        for (j, byte) in word.to_le_bytes().iter().enumerate() {
            store
                .write_u8(at + (i * 4 + j) as u64, *byte)
                .expect("in range");
        }
    }
}

/// Run both harts on the same budgets and compare everything a guest, a
/// snapshot or a state hash can see.
///
/// Every case runs twice, once against each JIT engine: the host code
/// generator is a third implementation of the same block, and the claim is
/// about all three.
fn agree(program: &[u32], budget: u64, quanta: usize) -> (Hart, Hart) {
    let out = agree_on(Engine::Jit, program, budget, quanta);
    agree_on(Engine::JitHost, program, budget, quanta);
    // Every backend this build has, over every fixture in this file. The
    // wasm one lowers each block to a `WebAssembly.Module` and runs the
    // module, so it is a genuinely different execution of the same guest
    // and the cheapest place to find out it is not the same guest is here
    // — a dozen fixtures, rather than one state hash at the machine level.
    #[cfg(feature = "jit-wasm")]
    agree_on(Engine::JitWasm, program, budget, quanta);
    out
}

fn agree_on(engine: Engine, program: &[u32], budget: u64, quanta: usize) -> (Hart, Hart) {
    agree_built(engine, |e| hart(e, program), budget, quanta)
}

/// [`agree_on`], over a fixture that builds its own address space.
///
/// The permission cases need two mappings with different [`Perms`] rather
/// than one flat RAM, and every column [`agree_on`] compares is exactly the
/// set they care about — an instruction access fault is `mcause`, `mepc`,
/// `mtval` and a PC.
fn agree_built(
    engine: Engine,
    build: impl Fn(Engine) -> Hart,
    budget: u64,
    quanta: usize,
) -> (Hart, Hart) {
    let interp = build(Engine::Interp);
    let jit = build(engine);
    for n in 0..quanta {
        let a = interp.run_budget(budget);
        let b = jit.run_budget(budget);
        assert_eq!(
            a, b,
            "quantum {n}: {engine:?} and the interpreter consumed different budgets"
        );
    }
    for n in 0..32 {
        assert_eq!(
            interp.x(n),
            jit.x(n),
            "x{n} under {engine:?}: the interpreter says {:#018x}, the JIT says {:#018x}",
            interp.x(n),
            jit.x(n),
        );
    }
    assert_eq!(interp.pc(), jit.pc(), "the program counter");
    assert_eq!(
        interp.cycles(),
        jit.cycles(),
        "the cycle counter. A compiled block must charge exactly what an \
             interpreted one charges (ROADMAP.md §0)"
    );
    assert_eq!(interp.instret(), jit.instret(), "instructions retired");
    assert_eq!(
        interp.cycle_debt(),
        jit.cycle_debt(),
        "the carried overrun. A block that ran past the budget where an \
             instruction would not have puts the two engines on different \
             instructions for the rest of the run"
    );
    assert_eq!(interp.csrs().mcause, jit.csrs().mcause, "the trap cause");
    assert_eq!(interp.csrs().mepc, jit.csrs().mepc, "mepc");
    assert_eq!(interp.csrs().mtval, jit.csrs().mtval, "mtval");
    (interp, jit)
}

/// Two instructions on an executable page, the second a jump into the
/// *next* page — which is mapped without [`Perms::EXEC`].
///
/// The jump leaves the page, so the block ends and the refusal lands at a
/// **chained** boundary, through `Frontend::enter` and
/// `Frontend::translate` rather than through [`advance`]'s prologue.
const INTO_NX: [u32; 2] = [
    0x0010_0313, // addi x6, x0, 1
    0x7fd0_006f, // jal  x0, 0xffc     ; from 0x4 to 0x1000
];

/// What sits on the page that may not be fetched.
///
/// Both instructions are inside the lifted subset and neither traps, so a
/// lifter that never asks about execute permission produces a real block
/// out of it and runs it — which is exactly the divergence.
const NX_PAGE: [u32; 2] = [
    0x0070_0293, // addi x5, x0, 7
    0x0000_006f, // jal  x0, 0
];

/// A hart whose first page may be fetched and whose second may not.
///
/// Two stores and two mappings rather than one store and two permissions,
/// because permission is a property of the mapping — and this is the shape
/// a board with a data-only aperture beside its ROM actually has.
fn split_hart(engine: Engine) -> Hart {
    let code = Arc::new(RamStore::new(0x1000));
    write_words(&code, 0, &INTO_NX);
    let data = Arc::new(RamStore::new(0x1000));
    write_words(&data, 0, &NX_PAGE);
    let space = AddressSpace::new("mem", 64);
    {
        let mut topo = space.topology();
        topo.map_with_perms(Region::ram("code", code), 0, Perms::RX)
            .expect("nothing else is mapped");
        topo.map_with_perms(Region::ram("nx", data), 0x1000, Perms::RW)
            .expect("it does not overlap the code");
    }
    let hart = Hart::new(Config::rv64gc().with_reset_vector(0)).with_engine(engine);
    hart.attach_space(Arc::new(space));
    hart
}

/// [`Perms::EXEC`] is enforced against a *translated* block, not only
/// against an interpreted fetch.
///
/// `MemAttrs::purpose` makes a fetch a fetch and `FlatLeaf::read` refuses
/// one on a mapping without [`Perms::EXEC`] — but only the interpreter's
/// fetch *is* that read. A lift reads ahead of the guest and therefore
/// reads with [`MemAttrs::DEBUG`], which by design never asks for `EXEC`,
/// and [`admit`] consults the *MMU* and PMP rather than the mapping. Before
/// `jit::executable_run` this fixture ran the whole loop under the JIT
/// while the interpreter took an instruction access fault on its first
/// instruction.
///
/// The reset vector itself is on the refusing mapping here, so the refusal
/// is in [`advance`]'s prologue: the very first lift.
#[test]
fn a_mapping_without_exec_refuses_a_translated_block_too() {
    for engine in [Engine::Jit, Engine::JitHost] {
        let (interp, jit) = agree_built(engine, |e| hart_mapped(e, &LOOP, Perms::RW), 1000, 4);
        assert_eq!(
            interp.csrs().mcause,
            cause::INSN_ACCESS,
            "the interpreter took some other trap, so this fixture is not \
                 about execute permission under {engine:?}"
        );
        assert_eq!(
            interp.x(5),
            0,
            "the loop body ran on a mapping that refuses a fetch"
        );
        assert_eq!(
            jit.jit_stats().expect("a jit hart").blocks,
            0,
            "a block ran out of a mapping whose fetch the interpreter \
                 refuses, under {engine:?}"
        );
    }
}

/// The same claim at a **chained** boundary, which is the only way to reach
/// `Frontend::enter` and the one path [`advance`]'s prologue does not
/// cover.
#[test]
fn a_chain_into_a_non_executable_page_faults_where_the_interpreter_does() {
    for engine in [Engine::Jit, Engine::JitHost] {
        let (interp, jit) = agree_built(engine, split_hart, 1000, 4);
        assert_eq!(
            interp.csrs().mcause,
            cause::INSN_ACCESS,
            "the interpreter took some other trap under {engine:?}"
        );
        assert_eq!(
            interp.x(5),
            0,
            "the non-executable page ran under the interpreter, so the \
                 fixture is not testing what it says it is"
        );
        let blocks = jit.jit_stats().expect("a jit hart").blocks;
        assert!(
            blocks > 0,
            "the executable page never produced a block, so nothing was \
                 chained *from* and the boundary is untested"
        );
    }
}

#[test]
fn a_translated_hart_and_an_interpreted_one_agree_on_every_column() {
    let (interp, jit) = agree(&LOOP, 1000, 64);
    assert!(interp.cycles() > 1000, "the run was too short to mean much");
    let blocks = jit.jit_stats().expect("a JIT hart keeps statistics").blocks;
    assert!(blocks > 0, "no block ran, so nothing was compared");
}

#[test]
fn a_chained_run_agrees_with_the_interpreter_on_every_column_too() {
    // The columns `agree` compares are the ones a chain could move: the
    // cycle counter, because a chained successor still owes its entry
    // translation; the retired count, because it is now summed over
    // several blocks; and the carried debt, because the tick allowance is
    // asked at every boundary of every block of a chain.
    let (interp, jit) = agree(&FAR_LOOP, 1000, 64);
    assert!(interp.cycles() > 1000, "the run was too short to mean much");
    assert_eq!(interp.x(28), jit.x(28), "the value reloaded from memory");
}

#[test]
fn the_same_agreement_holds_over_budgets_a_block_leaves_part_way_through() {
    // Twelve ticks is under what most blocks here charge end to end, so
    // nearly every block leaves at a guest instruction boundary rather
    // than at its terminator — which must give the same answer as
    // interpreting everything, and as blocks that run to the end.
    agree(&LOOP, 12, 400);
}

#[test]
fn a_fault_in_the_middle_of_a_block_traps_where_the_interpreter_traps() {
    // The same loop with its data pointer moved off the end of RAM, so the
    // store faults — mid-block, after two instructions have retired into
    // temporaries that only the fault path publishes.
    let mut program = LOOP;
    program[0] = 0x0001_0397; // auipc x7, 0x10 ; x7 = 0x10000, past the RAM
    let (interp, jit) = agree(&program, 1000, 8);
    assert_ne!(interp.csrs().mcause, 0, "the fixture never faulted");
    assert_eq!(jit.csrs().mcause, interp.csrs().mcause);
}

#[test]
fn a_store_into_the_code_page_is_honoured_by_the_next_block() {
    // `sd` writes x5 over the instruction at 0x18 (the `jal`), which the
    // block was lifted from. The next time round the loop both engines
    // must execute the new bytes.
    let program = [
        0x0000_0397, // auipc x7, 0
        0x0000_0293, // addi  x5, x0, 0
        0x0010_0313, // addi  x6, x0, 1
        0x0062_82b3, // add   x5, x5, x6
        0x0183_b823, // sd    x5, 16(x7)   ; over 0x10 and 0x14
        0x0000_0013, // nop
        0xff1f_f06f, // jal   x0, -16
    ];
    agree(&program, 1000, 32);
}

#[test]
fn an_instruction_outside_the_subset_is_interpreted_and_charged_the_same() {
    // `csrr x5, mcycle` is outside the lifted subset, so every pass round
    // this loop leaves the block cache and comes back.
    let program = [
        0x0000_0397, // auipc x7, 0
        0xb002_92f3, // csrrs x5, mcycle, x5
        0x0053_b823, // sd    x5, 16(x7)
        0xff9f_f06f, // jal   x0, -8
    ];
    agree(&program, 1000, 32);
}

/// A block that ends by jumping past the end of RAM, so the *next*
/// boundary's entry fetch faults.
///
/// The fault is at a chained boundary rather than in [`advance`]'s
/// prologue, which is the only way to reach [`Admit::Trap`] through
/// [`Frontend::enter`]. `mtvec` is zero, so the trap lands back at the top
/// and the fixture loops.
const FETCH_FAULT: [u32; 2] = [
    0x0002_03b7, // lui  x7, 0x20     ; x7 = 0x20000, past the end of RAM
    0x0003_8067, // jalr x0, 0(x7)
];

/// [`FAR_LOOP`] with its load and store misaligned by one byte.
///
/// `Config::misaligned` says this core performs them, byte by byte, and
/// each byte is a bus access — so one of these costs eight ticks where an
/// aligned one costs one, and a budget guard that assumed alignment would
/// admit a block into eight times too little budget.
const MISALIGNED: [u32; 7] = [
    0x0000_13b7, // lui   x7, 1       ; x7 = 0x1000, the next page
    0x0000_0293, // addi  x5, x0, 0
    0x0010_0313, // addi  x6, x0, 1
    0x0062_82b3, // add   x5, x5, x6  ; the loop starts here
    0x0453_b8a3, // sd    x5, 81(x7)
    0x0513_be03, // ld    x28, 81(x7)
    0xff5f_f06f, // jal   x0, -12
];

/// `addi x5, x5, 1` — one liftable instruction, used to fill a page.
const COUNT_UP: u32 = 0x0012_8293;

/// A hart taken apart, so that [`advance`] and [`admit`] can be driven
/// directly.
///
/// `Hart` is the wrong instrument for three of the four answers [`admit`]
/// gives, and that is not an accident of its API: an interrupt arrives
/// over a wire, a `WFI` from an instruction, and a *cold* cost table only
/// exists before the first lift. Each is one line here.
struct Bench {
    space: Arc<AddressSpace>,
    cfg: Config,
    state: State,
    tlb: mmu::Tlb,
    lines: Lines,
    jit: Jit,
}

impl Bench {
    /// `program` at address zero, [`RAM`] bytes of RAM under it.
    fn new(program: &[u32]) -> Bench {
        let ram = Arc::new(RamStore::new(RAM));
        for (i, word) in program.iter().enumerate() {
            for (j, byte) in word.to_le_bytes().iter().enumerate() {
                ram.write_u8((i * 4 + j) as u64, *byte).expect("in range");
            }
        }
        let space = AddressSpace::new("mem", 64);
        space
            .topology()
            .map(Region::ram("ram", ram), 0)
            .expect("nothing else is mapped");
        let cfg = Config::rv64gc().with_reset_vector(0);
        Bench {
            space: Arc::new(space),
            state: State::new(&cfg),
            cfg,
            tlb: mmu::Tlb::new(),
            lines: Lines::default(),
            jit: Jit::new(Engine::Jit),
        }
    }

    /// Write `value` into guest physical memory, for building page tables.
    fn poke(&self, addr: u64, value: u64) {
        for i in 0..8 {
            self.space
                .write(
                    addr + i,
                    Width::U8,
                    (value >> (8 * i)) & 0xff,
                    MemAttrs::DEFAULT,
                )
                .expect("in RAM");
        }
    }

    /// The same bench with Sv39 translation on, `program` at **physical**
    /// `0x4000`, and virtual page zero mapped to it.
    ///
    /// Three levels, root at 0x1000, exactly as `mmu`'s own fixture builds
    /// them. It exists because nothing else in `cargo test` runs a
    /// **paged** JIT hart: the block key, the walk's tick cost and the
    /// per-access split all take a different branch under translation, and
    /// until this fixture every one of them was reached only by a Linux
    /// guest nobody's `cargo test` downloads.
    fn paged(program: &[u32]) -> Bench {
        use super::super::mmu::pte;
        let mut b = Bench::new(&[]);
        // No PMP entries, as `mmu`'s own Sv39 fixture does it: with
        // entries implemented and none configured, an S-mode access is
        // denied and the walk under test never happens.
        b.cfg.pmp_count = 0;
        b.state = State::new(&b.cfg);
        for (i, word) in program.iter().enumerate() {
            b.poke(0x4000 + (i as u64) * 4, u64::from(*word));
        }
        let leaf = pte::V | pte::R | pte::X | pte::A;
        b.poke(0x1000, ((0x2000 >> 12) << 10) | pte::V);
        b.poke(0x2000, ((0x3000 >> 12) << 10) | pte::V);
        b.poke(0x3000, ((0x4000 >> 12) << 10) | leaf);
        b.state.csrs.satp = (8 << 60) | (0x1000 >> 12);
        b.state.csrs.priv_mode = super::super::csr::Priv::Supervisor;
        b.state.pc = 0;
        b
    }

    /// [`Bench::paged`] with its whole mapped page full of [`COUNT_UP`].
    ///
    /// A block never leaves the page it started on ([`lift`]), so the last
    /// block on this page ends *at the page boundary* and exits to
    /// `0x1000` — which nothing maps. That makes the fault land at a
    /// **chained** boundary, which is the only way to reach
    /// [`Admit::Trap`] through [`Frontend::enter`].
    ///
    /// Two earlier shapes of this fixture reached the *prologue*'s trap
    /// instead, and both are worth writing down because either mistake
    /// silently tests nothing:
    ///
    /// * a `jalr` to an unmapped page — but `jalr` is outside the lifted
    ///   subset, so the instruction before the jump is interpreted and the
    ///   fault lands in the next `advance`'s prologue;
    /// * entering at the *start* of the page — 1 024 instructions is
    ///   exactly [`CHAIN`] × [`lift::MAX_INSNS`], so the chain runs out of
    ///   budget on the boundary before the fault.
    ///
    /// Entering sixty-four instructions from the end makes the second
    /// boundary of the first chain the faulting one, which is the arm.
    fn paged_off_the_end() -> Bench {
        let mut b = Bench::paged(&[]);
        let pair = u64::from(COUNT_UP) | (u64::from(COUNT_UP) << 32);
        for i in 0..512 {
            b.poke(0x4000 + i * 8, pair);
        }
        b.state.pc = 0x1000 - (lift::MAX_INSNS as u64) * 4;
        b
    }

    /// The same bench with the host code generator, and with the shadow
    /// the inlined fast path probes.
    ///
    /// Both, together, because they are one mechanism: the portable
    /// backend never reads a shadow and the code generator can only reach
    /// one that this hart's own TLB is keeping in lockstep.
    fn with_host_code(mut self) -> Bench {
        self.jit = Jit::new(Engine::JitHost);
        if self.jit.wants_shadow() {
            self.tlb.attach_shadow(Arc::clone(&self.space));
        }
        self
    }

    /// What the shadow has been asked to do.
    ///
    /// The counters, not the timing: a fixture whose two pages evict each
    /// other never serves a load inline at all, so `fast_loads` cannot say
    /// whether it reached the arm it was built for. These can.
    fn shadow_stats(&mut self) -> crate::jit::TlbStats {
        self.tlb
            .shadow_mut()
            .map_or_else(Default::default, |s| s.stats())
    }

    /// How many guest loads the compiled path served without a call.
    ///
    /// Zero on a host with no code generator, which is why every test that
    /// asserts a *positive* count is gated on having one: a fixture that
    /// silently reaches nothing is worse than no fixture.
    fn fast_loads(&self) -> u64 {
        #[cfg(any(
            all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
            all(
                feature = "jit-arm64",
                any(target_os = "linux", target_os = "macos"),
                target_arch = "aarch64"
            )
        ))]
        {
            self.jit
                .disp
                .backend()
                .map_or(0, |engine| engine.stats().fast_loads)
        }
        #[cfg(not(any(
            all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
            all(
                feature = "jit-arm64",
                any(target_os = "linux", target_os = "macos"),
                target_arch = "aarch64"
            )
        )))]
        {
            0
        }
    }

    /// How many guest stores the compiled path served without the host's
    /// own store path.
    ///
    /// Zero on a host with no code generator, exactly as
    /// [`Bench::fast_loads`] is, and for the same reason.
    fn fast_stores(&self) -> u64 {
        #[cfg(any(
            all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
            all(
                feature = "jit-arm64",
                any(target_os = "linux", target_os = "macos"),
                target_arch = "aarch64"
            )
        ))]
        {
            self.jit
                .disp
                .backend()
                .map_or(0, |engine| engine.stats().fast_stores)
        }
        #[cfg(not(any(
            all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
            all(
                feature = "jit-arm64",
                any(target_os = "linux", target_os = "macos"),
                target_arch = "aarch64"
            )
        )))]
        {
            0
        }
    }

    /// Map one more virtual page, at `vpn`, onto physical `phys`.
    ///
    /// [`Bench::paged`]'s tables are three levels with the leaf table at
    /// 0x3000, and every `vpn` below 512 indexes it directly — so a second
    /// page is one write.
    fn map_page(&self, vpn: u64, phys: u64) {
        use super::super::mmu::pte;
        let leaf = pte::V | pte::R | pte::W | pte::X | pte::A | pte::D;
        self.poke(0x3000 + vpn * 8, ((phys >> 12) << 10) | leaf);
    }

    /// Run `engine` until the guest takes a trap, and say what it cost.
    ///
    /// The tick count *to the trap* is the measurement: delivering an
    /// entry fault a round trip late walks the same faulting fetch twice,
    /// and a walk that faults fills no TLB entry to make the second one
    /// free.
    fn run_until_trap(&mut self, engine: fn(&mut Bench, u64) -> u64) -> u64 {
        let mut used = 0;
        while self.state.csrs.mcause == 0 && used < 100_000 {
            let n = engine(self, 100_000 - used);
            if n == 0 {
                break;
            }
            used += n;
        }
        used
    }

    /// Ask [`admit`] what it would do at the current PC.
    fn admit(&mut self) -> Admit {
        let Bench {
            space,
            cfg,
            state,
            tlb,
            lines,
            jit,
        } = self;
        let mut exec = Exec::new(state, tlb, space, cfg, lines, ExitMask::NONE, None);
        let pc = exec.st.pc;
        admit(cfg, &jit.unlifted, &mut exec, pc)
    }

    /// One [`advance`], reporting what it consumed.
    fn advance(&mut self, budget: u64) -> u64 {
        let Bench {
            space,
            cfg,
            state,
            tlb,
            lines,
            jit,
        } = self;
        advance(
            jit,
            state,
            tlb,
            space,
            cfg,
            lines,
            ExitMask::NONE,
            None,
            &Timing::default(),
            // Nothing is watching in a bench: `Watch::default()` is
            // disarmed, which is the same shape an unarmed machine has.
            &mut Watch::default(),
            None,
            budget,
        )
        .0
    }

    /// One interpreted instruction, reporting what it consumed.
    fn step(&mut self) -> u64 {
        let Bench {
            space,
            cfg,
            state,
            tlb,
            lines,
            ..
        } = self;
        Exec::new(state, tlb, space, cfg, lines, ExitMask::NONE, None).step()
    }
}

/// Drive [`advance`] directly, so the dispatcher's own statistics are
/// reachable — `Hart::jit_stats` reports only two of them.
///
/// Returns the statistics and the ticks the run consumed.
fn drive(program: &[u32], budget: u64, calls: usize) -> (crate::jit::DispatchStats, u64) {
    let mut b = Bench::new(program);
    let mut used = 0;
    for _ in 0..calls {
        used += b.advance(budget);
    }
    (b.jit.disp.stats(), used)
}

#[test]
fn a_pending_interrupt_keeps_a_block_from_running_at_any_boundary() {
    // `admit` asks this first, and asking it *per block* is the whole
    // argument that a sixteen-block chain is as prompt as sixteen
    // one-block calls: `Exec::step` is what takes the trap, and a block
    // run instead would take it up to `lift::MAX_INSNS` instructions late.
    use crate::cpu::riscv::csr::{irq, status};
    let mut b = Bench::new(&FAR_LOOP);
    assert!(
        matches!(b.admit(), Admit::Ready(_)),
        "the fixture has to be liftable, or this proves nothing"
    );
    b.state.csrs.mie |= irq::MTI;
    b.state.csrs.mstatus |= status::MIE;
    b.lines.set_pending(irq::MTI, true);
    assert!(
        matches!(b.admit(), Admit::Interpret),
        "a hart with a pending machine timer interrupt must reach the \
             interpreter, whatever is liftable at its PC"
    );
}

#[test]
fn a_stalled_wfi_keeps_a_block_from_running_too() {
    // The other half of the same guard. A `WFI` that has not been woken is
    // not an instruction a block can retire past.
    let mut b = Bench::new(&FAR_LOOP);
    assert!(matches!(b.admit(), Admit::Ready(_)));
    b.state.wfi = true;
    assert!(matches!(b.admit(), Admit::Interpret));
}

#[test]
fn a_budget_no_whole_block_fits_in_still_retires_inside_one() {
    // What adopting [`IrHost::spent`] is *for*, asserted rather than left
    // to a boot log. Sixteen ticks is far under what a full-length block
    // of this fixture charges — a `lift::MAX_INSNS` trace of uncompressed
    // instructions with accesses spends hundreds — so under the guard this
    // replaced every one of these calls interpreted a single instruction
    // and no block ever ran. Now the block runs and leaves at the first
    // boundary past the allowance.
    let mut b = Bench::new(&FAR_LOOP);
    // Warm the cache at a budget everything fits, so the measurement is
    // about admission rather than about a first lift.
    b.advance(u64::MAX / 2);
    let before = b.jit.disp.stats().blocks;
    assert!(before > 0, "nothing ran, so nothing was warmed");
    for _ in 0..64 {
        b.advance(16);
    }
    assert!(
        b.jit.disp.stats().blocks > before + 32,
        "a budget smaller than a whole block ran {} blocks in 64 calls: a \
             block is being refused for ticks it could have left part-way \
             through ({:?})",
        b.jit.disp.stats().blocks - before,
        b.jit.disp.stats()
    );
}

#[test]
fn an_entry_fetch_that_faults_traps_where_the_interpreter_traps() {
    // The `Admit::Trap` arm, and the only path that reaches it: a block
    // that *ends* by jumping somewhere unmapped, so the fault happens at
    // the next boundary of a chain rather than in `advance`'s prologue.
    // Interpreting instead would walk and charge for the fetch twice —
    // once here and once in `Exec::step` — because a faulting translation
    // fills no TLB entry.
    let (interp, jit) = agree(&FETCH_FAULT, 1000, 8);
    assert_ne!(
        interp.csrs().mcause,
        0,
        "the fixture never faulted, so it tests nothing"
    );
    assert_eq!(interp.csrs().mepc, jit.csrs().mepc);
    assert_eq!(
        interp.csrs().mtval,
        jit.csrs().mtval,
        "and the faulting address, which is the PC the chain jumped to"
    );
}

#[test]
fn a_misaligned_access_costs_a_block_what_it_costs_the_interpreter() {
    // A misaligned access on this core is one bus cycle *per byte*, so
    // this fixture's hot block spends eight ticks of fetch and sixteen of
    // access rather than the two an aligned block would — and a budget
    // inside that window is one where a block that miscounted its own
    // charges, or asked [`Host::spent`] at the wrong boundary, stops
    // somewhere the interpreter does not. Every column below — cycles,
    // debt, `instret`, the register file — moves when it does.
    //
    // The budget has to be one where the *interpreter* would stop
    // somewhere else: at sixteen it runs the same four instructions and
    // overruns to twenty-four exactly as the block does, because the last
    // instruction is the expensive one. So the budget is swept rather than
    // picked; two picked by eye let a mutant of the cost model this
    // replaced walk out.
    //
    // Warm at a budget everything fits, then squeeze.
    for (engine, squeeze) in [Engine::Jit, Engine::JitHost]
        .into_iter()
        .flat_map(|e| [10, 12, 14, 18, 20, 22].map(|b| (e, b)))
    {
        let interp = hart(Engine::Interp, &MISALIGNED);
        let jit = hart(engine, &MISALIGNED);
        for _ in 0..8 {
            assert_eq!(interp.run_budget(1000), jit.run_budget(1000));
        }
        for n in 0..200 {
            assert_eq!(
                interp.run_budget(squeeze),
                jit.run_budget(squeeze),
                "quantum {n} under {engine:?} at a budget of {squeeze}"
            );
        }
        assert_eq!(interp.cycles(), jit.cycles(), "the cycle counter");
        assert_eq!(interp.cycle_debt(), jit.cycle_debt(), "the carried debt");
        assert_eq!(interp.instret(), jit.instret(), "instructions retired");
        for r in 0..32 {
            assert_eq!(interp.x(r), jit.x(r), "x{r} under {engine:?}");
        }
    }
}

#[test]
fn a_chained_entry_fetch_that_page_faults_traps_where_the_interpreter_traps() {
    // The [`Admit::Trap`] arm, and the only hart that can reach it: in
    // bare mode with no PMP `Exec::translate` cannot fail, so a bad PC
    // faults later, in the *fetch*, and never through `admit` at all. A
    // paged hart faults in the walk.
    //
    // The block here ends by jumping to a virtual page nothing maps, so
    // the fault is at the chain's next boundary. Handing the PC back
    // instead of delivering it there would walk and charge for the same
    // fetch twice, because a faulting translation fills no TLB entry —
    // which is a cycle-counter divergence, and `ROADMAP.md` §0 makes that
    // a state-hash divergence.
    let mut jit = Bench::paged_off_the_end();
    let mut oracle = Bench::paged_off_the_end();
    let jit_ticks = jit.run_until_trap(Bench::advance);
    let oracle_ticks = oracle.run_until_trap(|b, _| b.step());
    assert_ne!(
        jit.state.csrs.mcause, 0,
        "the fixture never faulted, so it tests nothing"
    );
    assert_eq!(jit.state.csrs.mcause, oracle.state.csrs.mcause, "the cause");
    assert_eq!(
        jit.state.csrs.mepc, oracle.state.csrs.mepc,
        "mepc, which is the PC the chain fell through to and not the one \
             it started at"
    );
    assert_eq!(jit.state.csrs.mtval, oracle.state.csrs.mtval, "mtval");
    assert_eq!(
        jit.state.csrs.minstret, oracle.state.csrs.minstret,
        "instructions retired before the trap"
    );
    assert_eq!(
        jit_ticks, oracle_ticks,
        "and the ticks the trap cost to reach: a chained entry fault \
             delivered a round trip late walks the same fetch twice"
    );
}

#[test]
fn a_paged_block_is_named_by_the_physical_page_its_entry_resolved_to() {
    // `key_origin`, which is the fix a Linux boot needed: keyed on
    // `Csrs::translation_gen` the cache missed on every `SRET` and ran
    // four times slower than the interpreter. Keyed on the physical page
    // the entry translation just produced, it is exact — and until this
    // fixture existed nothing but that Linux boot ever took the branch.
    let mut b = Bench::paged(&FAR_LOOP);
    let Admit::Ready(at) = b.admit() else {
        panic!("the mapped page must be liftable");
    };
    assert_eq!(at.base, 0x4000, "the bytes come from the mapped page");
    assert_eq!(at.origin, Origin::Paged { generation: 0x4 });
    assert_ne!(
        at.key,
        lift::key(&b.cfg, Origin::Bare, SHAPE, SMC),
        "a paged block must not key identically to a bare one at the same PC"
    );

    // The same virtual page, a different physical one. The bytes have
    // changed, so the key must: a stale block must be unreachable rather
    // than merely unlikely.
    use super::super::mmu::pte;
    b.poke(
        0x3000,
        ((0x5000 >> 12) << 10) | pte::V | pte::R | pte::X | pte::A,
    );
    b.tlb.flush();
    let Admit::Ready(moved) = b.admit() else {
        panic!("still liftable");
    };
    assert_ne!(moved.key, at.key, "a remapped page is a different block");
    assert_eq!(moved.base, 0x5000);
}

#[test]
fn a_topology_change_throws_the_translations_away() {
    // `Frontend::epoch` is read at every boundary and answered from the
    // address space's own generation. Answering it with a constant — or
    // reading it once per run — leaves a chained successor executing a
    // block lifted through a topology that no longer exists.
    let mut b = Bench::new(&FAR_LOOP);
    for _ in 0..8 {
        b.advance(u64::MAX / 2);
    }
    let before = b.jit.disp.stats().translated;
    let resyncs = b.jit.disp.stats().resyncs;
    assert!(before > 0, "nothing was translated, so nothing can be lost");
    b.space
        .topology()
        .map(
            Region::ram("more", Arc::new(RamStore::new(0x1000))),
            0x20000,
        )
        .expect("that address is free");
    b.advance(u64::MAX / 2);
    assert_eq!(
        b.jit.disp.stats().resyncs,
        resyncs + 1,
        "the epoch move was missed"
    );
    assert!(
        b.jit.disp.stats().translated > before,
        "the cache survived a retopology"
    );
}

#[test]
fn a_remap_under_a_warm_shadow_is_not_served_from_the_old_store() {
    // The one path on which a stale shadow entry is *wrong bytes* rather
    // than a wrong tick, and the reason the plan is resynchronised at
    // every block boundary rather than only where the table is filled.
    //
    // A retopology does not flush the hart's own TLB — nothing about a
    // guest translation changed — so the load after it **hits** that TLB
    // and never reaches `refresh_shadow`, which is where the other sync
    // lives. If the plan a block publishes were not synchronised too, the
    // inlined probe would match an entry whose host address still points
    // into the store that used to be there. The old store is still
    // allocated, so there is no fault to notice: the guest simply reads
    // the bytes it read before the remap.
    // The data lives in a region of its own, so the remap can replace what
    // the load reads without also replacing the code that reads it.
    let mut b = Bench::new(&REMOTE_LOAD).with_host_code();
    let first_store = Arc::new(RamStore::new(0x1000));
    for i in 0..8u64 {
        first_store.write_u8(i, 0x11).expect("in range");
    }
    let id = b
        .space
        .topology()
        .map(Region::ram("data", first_store), DATA)
        .expect("that address is free");
    for _ in 0..8 {
        b.advance(10_000);
    }
    assert_eq!(
        b.state.x[28], 0x1111_1111_1111_1111,
        "the fixture never read the region it is about to replace"
    );
    #[cfg(any(
        all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
        all(
            feature = "jit-arm64",
            any(target_os = "linux", target_os = "macos"),
            target_arch = "aarch64"
        )
    ))]
    assert!(b.fast_loads() > 0, "the shadow was never warm");
    // Put different bytes behind the very page the shadow has cached.
    let replacement = Arc::new(RamStore::new(0x1000));
    for i in 0..8u64 {
        replacement.write_u8(i, 0xa5).expect("in range");
    }
    b.space
        .topology()
        .replace(id, Mapping::new(Region::ram("swapped", replacement), DATA))
        .expect("the same span, a different store");
    for _ in 0..8 {
        b.advance(10_000);
    }
    assert_eq!(
        b.state.x[28], 0xa5a5_a5a5_a5a5_a5a5,
        "the compiled hart read the store the remap replaced"
    );
}

#[test]
fn the_safe_point_bound_is_the_number_the_documentation_states() {
    // `CHAIN` is a tunable and this is not a second opinion about its
    // value: it is the claim that goes with it. `ROADMAP.md` §4.7's flag
    // is tested between `advance` calls, so what one call may execute is
    // the bound, and the docs say 1 024 guest instructions. Moving the
    // constant without moving the claim is what this catches.
    assert_eq!(CHAIN * lift::MAX_INSNS, 1024);
}

#[test]
fn a_chain_really_chains_now_that_a_boundary_has_a_hook() {
    // The measurement this exists for: `DispatchStats::chained` was zero
    // in *every* run of a real guest, because a dispatcher without
    // `Frontend::enter` had to be driven one block at a time. `LOOP` is
    // four blocks round a back edge, so after the first pass every edge is
    // a patched exit.
    let (stats, _) = drive(&FAR_LOOP, 100_000, 64);
    assert!(stats.blocks > 64, "the run was too short to chain anything");
    assert!(
        stats.chained > 0,
        "no block was reached by following a patched exit: {stats:?}"
    );
    // Per `advance` call, at most one block is looked up or translated and
    // the rest are followed, so the chained share is the bulk of it.
    assert!(
        stats.chained > stats.blocks / 2,
        "chaining is reaching only {} of {} blocks: {stats:?}",
        stats.chained,
        stats.blocks
    );
}

#[test]
fn a_chain_is_bounded_by_the_stated_safe_point_number() {
    // `Hart::run_budget` tests the safe-point flag between `advance`
    // calls, so what one call may execute *is* the safe-point bound
    // (`ROADMAP.md` §4.7). One call, an unbounded budget, and the answer
    // must be `CHAIN` rather than "as many as the budget allowed".
    let (stats, _) = drive(&FAR_LOOP, u64::MAX / 2, 1);
    assert!(
        stats.blocks <= CHAIN as u64,
        "one advance ran {} blocks, and the safe point is stated as {CHAIN}",
        stats.blocks
    );
    assert_eq!(
        stats.blocks, CHAIN as u64,
        "and a loop with nothing to decline should reach the bound exactly"
    );
}

#[test]
fn a_chain_never_spends_more_than_the_budget_it_was_given() {
    // The other half of the bound, and the one that keeps the two engines
    // on the same instruction: [`Host::spent`] is asked at every boundary
    // of every block of a chain against what the chain has *left*, so a
    // run overruns by **one guest instruction**, exactly as an interpreted
    // hart does. The bound asserted here is therefore the worst any single
    // instruction in this fixture can charge and not a block's worth of
    // them — a guard reinstated in any form would still pass the loose
    // version of this and a chain that ignored the allowance would not
    // pass this one.
    //
    // Twelve ticks: an uncompressed instruction charges two for its fetch
    // and this fixture's widest access is an aligned doubleword, which is
    // one more; twelve is comfortably over that and far under the 128 a
    // full `lift::MAX_INSNS` block of them would spend.
    for budget in [1, 4, 12, 64, 512] {
        let (stats, used) = drive(&FAR_LOOP, budget, 1);
        assert!(
            used <= budget.max(1) + 12,
            "a run given {budget} spent {used} over {} blocks",
            stats.blocks
        );
    }
}

#[test]
fn a_hart_that_never_ran_has_no_statistics_and_one_that_did_has_some() {
    let jit = hart(Engine::Jit, &LOOP);
    assert_eq!(jit.jit_stats(), None, "nothing has run yet");
    jit.run_budget(1000);
    assert!(jit.jit_stats().is_some());
}

#[test]
fn the_host_code_generator_is_asked_for_only_by_the_engine_that_names_it() {
    // `jit` and `jit-host` are the same guest and a different backend, and
    // the statistic is the only thing that can tell them apart — which is
    // exactly why it exists.
    let plain = hart(Engine::Jit, &LOOP);
    let host = hart(Engine::JitHost, &LOOP);
    for _ in 0..16 {
        plain.run_budget(1000);
        host.run_budget(1000);
    }
    let Stats {
        blocks, compiled, ..
    } = plain.jit_stats().expect("statistics");
    assert!(blocks > 0);
    assert_eq!(compiled, 0, "`jit` must not reach for a code generator");
    let Stats {
        blocks, compiled, ..
    } = host.jit_stats().expect("statistics");
    assert!(blocks > 0);
    #[cfg(any(
        all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
        all(
            feature = "jit-arm64",
            any(target_os = "linux", target_os = "macos"),
            target_arch = "aarch64"
        )
    ))]
    assert!(
        compiled > 0,
        "`jit-host` on a host with a code generator must compile something"
    );
    #[cfg(not(any(
        all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
        all(
            feature = "jit-arm64",
            any(target_os = "linux", target_os = "macos"),
            target_arch = "aarch64"
        )
    )))]
    assert_eq!(compiled, 0, "no backend on this host, so nothing compiles");
}

#[test]
#[cfg(feature = "jit-wasm")]
fn the_wasm_backend_really_lowers_this_guests_blocks_and_agrees_about_them() {
    // `tests/riscv_virt_engines.rs` compares state hashes across the
    // engines, and that comparison passes trivially if `jit-wasm` refused
    // every block and quietly interpreted. This is the assertion that it
    // did not — the same shape, and for the same reason, as the
    // `jit-host` one above.
    let (interp, wasm) = agree_on(Engine::JitWasm, &LOOP, 1000, 16);
    assert!(interp.cycles() > 1000, "the run was too short to mean much");
    let Stats {
        blocks, compiled, ..
    } = wasm.jit_stats().expect("statistics");
    assert!(blocks > 0, "the wasm hart executed no block at all");
    assert!(
        compiled > 0,
        "`jit-wasm` must lower this guest's blocks to modules, not refuse them"
    );
}

#[test]
fn a_reset_throws_the_translations_away_and_the_run_still_agrees() {
    use crate::core::device::{Device, ResetKind};
    let interp = hart(Engine::Interp, &LOOP);
    let jit = hart(Engine::JitHost, &LOOP);
    for _ in 0..8 {
        interp.run_budget(1000);
        jit.run_budget(1000);
    }
    let before = jit.jit_stats().expect("statistics").blocks;
    assert!(
        before > 0,
        "nothing was cached, so there is nothing to drop"
    );
    Device::reset(&interp, ResetKind::Warm);
    Device::reset(&jit, ResetKind::Warm);
    // A reset is a topology-free way to change every byte a block was
    // lifted from, so the translations go; the run after it must still be
    // the interpreter's, tick for tick.
    for _ in 0..8 {
        interp.run_budget(1000);
        jit.run_budget(1000);
    }
    assert_eq!(interp.x(5), jit.x(5));
    assert_eq!(interp.pc(), jit.pc());
    assert_eq!(interp.cycles(), jit.cycles());
    assert_eq!(interp.instret(), jit.instret());
}

#[test]
fn the_unliftable_table_answers_only_for_the_block_it_recorded() {
    let mut unlifted = Unlifted::new();
    unlifted.note(0x1000, 7);
    assert!(unlifted.holds(0x1000, 7));
    assert!(!unlifted.holds(0x1000, 8), "a different world");
    assert!(!unlifted.holds(0x1002, 7), "a different pc");
    unlifted.clear();
    assert!(!unlifted.holds(0x1000, 7));
}

// -----------------------------------------------------------------
// The inlined fast path
// -----------------------------------------------------------------

/// `x7 = 0`, then a load from virtual zero in a tight loop.
///
/// Virtual page zero is the page [`Bench::paged`] maps, so the load reads
/// the code it is running — which is exactly what makes this a load of
/// plain RAM through a translation the hart's TLB holds. No store, so the
/// block never invalidates itself and the loop is a trace.
const PAGED_LOAD: [u32; 3] = [
    0x0000_0393, // addi x7, x0, 0
    0x0003_be03, // ld   x28, 0(x7)   ; the loop starts here
    0xffdf_f06f, // jal  x0, -4
];

/// Two loads a megabyte apart, so they collide in one TLB slot.
///
/// 256 pages is [`mmu::TLB_ENTRIES`], and both tables index a page by the
/// same low bits — so each load evicts the other's translation and every
/// one of them walks. That is the fixture the whole lockstep argument
/// turns on: a shadow that did *not* evict in step with the hart's own TLB
/// would keep both entries, serve both loads inline, and charge one tick
/// where the interpreter charges a walk as well.
const PAGED_COLLIDE: [u32; 5] = [
    0x0000_0393, // addi x7, x0, 0
    0x0010_0437, // lui  x8, 0x100    ; x8 = 0x100000, vpn 256
    0x0003_be03, // ld   x28, 0(x7)   ; the loop starts here
    0x0004_3e83, // ld   x29, 0(x8)
    0xff9f_f06f, // jal  x0, -8
];

/// Run `program` on a paged hart under both engines and assert they agree
/// on every column a guest can see — the cycle count above all, because
/// that is the one an inlined load is most able to get wrong.
///
/// Returns the compiled bench, so a caller can go on to ask whether the
/// path it meant to test was reached at all.
fn paged_engines_agree(fixture: fn() -> Bench, calls: usize) -> Bench {
    let mut jit = fixture().with_host_code();
    for _ in 0..calls {
        jit.advance(10_000);
    }
    assert!(jit.state.csrs.minstret > 0, "the compiled hart ran nothing");
    let mut interp = fixture();
    while interp.state.csrs.minstret < jit.state.csrs.minstret {
        interp.step();
    }
    assert_eq!(
        interp.state.csrs.minstret, jit.state.csrs.minstret,
        "the two harts retired different instructions"
    );
    assert_eq!(
        interp.state.cycles, jit.state.cycles,
        "the compiled hart charged a different number of bus cycles"
    );
    assert_eq!(interp.state.x, jit.state.x, "registers");
    assert_eq!(interp.state.pc, jit.state.pc, "pc");
    jit
}

/// [`PAGED_COLLIDE`] with its second page mapped, a megabyte up.
fn paged_collide() -> Bench {
    let b = Bench::paged(&PAGED_COLLIDE);
    b.map_page(mmu::TLB_ENTRIES as u64, 0x5000);
    b
}

/// [`PAGED_LOAD`] on the page [`Bench::paged`] already maps.
fn paged_load() -> Bench {
    Bench::paged(&PAGED_LOAD)
}

/// [`paged_collide`] with PMP made non-uniform over **one** of its two
/// pages.
///
/// The two pages share a TLB slot, so each load evicts the other's
/// translation; one of them can be cached and the other cannot. That is
/// the combination a page the shadow *refuses* has to survive: refusing is
/// not "leave the slot alone", it is "write the slot, saying no". A
/// refusal that skipped the write would leave the **other** page's entry
/// sitting in it — live, matching its own tag, and standing for a
/// translation this hart's TLB has just evicted.
///
/// Entry 0 lies strictly inside physical 0x4000 and grants everything the
/// guest actually does, so nothing traps and nothing changes except which
/// of the two pages may be served inline.
fn paged_collide_split_pmp() -> Bench {
    use super::super::csr::{PMP_ENTRIES, Priv};
    let mut b = paged_collide();
    b.cfg.pmp_count = PMP_ENTRIES;
    b.state = State::new(&b.cfg);
    b.state.csrs.satp = (8 << 60) | (0x1000 >> 12);
    b.state.csrs.priv_mode = Priv::Supervisor;
    b.state.pc = 0;
    b.state.csrs.pmpaddr[0] = (0x4010u64 >> 2) | 1; // 16 bytes at 0x4010
    b.state.csrs.pmpcfg[0] = 0b0001_1111; // NAPOT, R, W and X
    b.state.csrs.pmpaddr[1] = u64::MAX >> 10; // everything else
    b.state.csrs.pmpcfg[1] = 0b0001_1111; // NAPOT, R, W and X
    b
}

/// `x7 = 0`, then a load from a fixed address in a tight loop, in **bare
/// mode** — no `satp`, no walk, no page table.
///
/// A bare hart reaches [`Exec::refresh_shadow`] down its other arm: the
/// hart's own TLB is not consulted at all, so there is no eviction to be
/// in lockstep with and the shadow is filled on demand instead. Nothing
/// tested that arm until a mutant that disabled it walked out.
const BARE_LOAD: [u32; 3] = [
    0x0000_0393, // addi x7, x0, 0
    0x0003_be03, // ld   x28, 0(x7)   ; the loop starts here
    0xffdf_f06f, // jal  x0, -4
];

/// Where [`REMOTE_LOAD`] reads from: a region of its own, clear of the
/// code, so a remap can replace one without the other.
const DATA: u64 = 0x2_0000;

/// [`BARE_LOAD`], reading from [`DATA`] instead of from its own code page.
const REMOTE_LOAD: [u32; 3] = [
    0x0002_03b7, // lui  x7, 0x20      ; x7 = 0x20000
    0x0003_be03, // ld   x28, 0(x7)    ; the loop starts here
    0xffdf_f06f, // jal  x0, -4
];

#[test]
fn a_bare_load_is_served_inline_too() {
    // Bare mode is the *easy* half of the argument — one bus cycle whether
    // the resolution was cached or not, because there is no walk to skip —
    // and it was the half with no test. Both that it happens and that it
    // costs the same are asserted, because a fill on the wrong arm shows
    // up only as a fast path that quietly never fires.
    let mut jit = Bench::new(&BARE_LOAD).with_host_code();
    for _ in 0..8 {
        jit.advance(10_000);
    }
    assert!(jit.state.csrs.minstret > 0, "the compiled hart ran nothing");
    #[cfg(any(
        all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
        all(
            feature = "jit-arm64",
            any(target_os = "linux", target_os = "macos"),
            target_arch = "aarch64"
        )
    ))]
    assert!(
        jit.fast_loads() > 0,
        "a bare hart never served a load inline"
    );
    let mut interp = Bench::new(&BARE_LOAD);
    while interp.state.csrs.minstret < jit.state.csrs.minstret {
        interp.step();
    }
    assert_eq!(interp.state.csrs.minstret, jit.state.csrs.minstret);
    assert_eq!(
        interp.state.cycles, jit.state.cycles,
        "the compiled hart charged a different number of bus cycles"
    );
    assert_eq!(interp.state.x, jit.state.x, "registers");
    // And the page really was resolved once rather than on every access:
    // the bare arm asks the flat view only when the slot is empty. Only
    // where there is a shadow at all — a build or a host without a code
    // generator attaches none, and a table nothing reads is a cost with no
    // benefit (`Jit::wants_shadow`).
    let stats = jit.shadow_stats();
    #[cfg(any(
        all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
        all(
            feature = "jit-arm64",
            any(target_os = "linux", target_os = "macos"),
            target_arch = "aarch64"
        )
    ))]
    {
        assert!(stats.fills > 0, "nothing was ever cached");
        assert!(
            stats.fills < jit.state.csrs.minstret,
            "the bare arm re-resolved the page on every access"
        );
    }
    let _ = stats;
}

/// A machine-mode hart whose **loads** translate and whose fetches do not.
///
/// `MPRV` with `MPP = S` is how firmware reads a supervisor's memory, and
/// it is the one configuration in which `effective_priv` gives a different
/// answer for a fetch than for a load. The distinction is not cosmetic:
/// the plan a block publishes and the tag a fill writes have to agree
/// about *which* answer, or a load under `MPRV` probes with the tag a
/// plain machine-mode load left behind — same address, no translation,
/// different physical page, no fault. Wrong bytes, silently.
///
/// The program loads from virtual zero, which S-mode maps to physical
/// 0x4000 while machine mode would read the reset vector at zero. So the
/// two answers are distinguishable in the register file, not merely in the
/// cycle count.
fn mprv_bench() -> Bench {
    use super::super::csr::{Priv, status};
    let mut b = Bench::paged(&PAGED_LOAD);
    // Machine mode, but MPRV is set and MPP is Supervisor, so a *load*
    // translates through `satp` and a fetch does not.
    b.state.csrs.priv_mode = Priv::Machine;
    b.state.csrs.mstatus |= status::MPRV;
    b.state.csrs.mstatus =
        (b.state.csrs.mstatus & !status::MPP) | ((Priv::Supervisor.bits()) << status::MPP_SHIFT);
    // The code has to be fetched *untranslated*, so it goes at physical
    // zero as well as at 0x4000 where the page table points.
    for (i, word) in PAGED_LOAD.iter().enumerate() {
        b.poke((i as u64) * 4, u64::from(*word));
    }
    b.state.pc = 0;
    b
}

#[test]
fn a_load_under_mprv_is_tagged_with_the_privilege_it_actually_translates_in() {
    let mut jit = mprv_bench().with_host_code();
    for _ in 0..8 {
        jit.advance(10_000);
    }
    assert!(jit.state.csrs.minstret > 0, "the compiled hart ran nothing");
    let mut interp = mprv_bench();
    while interp.state.csrs.minstret < jit.state.csrs.minstret {
        interp.step();
    }
    assert_eq!(interp.state.csrs.minstret, jit.state.csrs.minstret);
    assert_eq!(
        interp.state.cycles, jit.state.cycles,
        "the compiled hart charged a different number of bus cycles"
    );
    assert_eq!(
        interp.state.x, jit.state.x,
        "the compiled hart read different bytes"
    );
    // The fixture is only a test of the tag if the load really did
    // translate: virtual zero resolves to physical 0x4000, whose first
    // word is the program, not the reset vector at physical zero.
    assert_eq!(
        jit.state.x[28] & 0xffff_ffff,
        u64::from(PAGED_LOAD[0]),
        "the load did not go through the page table"
    );
    #[cfg(any(
        all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
        all(
            feature = "jit-arm64",
            any(target_os = "linux", target_os = "macos"),
            target_arch = "aarch64"
        )
    ))]
    assert!(
        jit.fast_loads() > 0,
        "the fixture never reached the inlined path"
    );
}

/// `x7 = 0x800`, then a store and a reload in a tight loop, in **bare
/// mode**.
///
/// The store target is clear of the code, so the write never lands on the
/// instructions and the block cache is not invalidated every pass — which
/// is what lets the loop reach the compiled path more than once.
const BARE_STORE: [u32; 5] = [
    0x0000_0013, // nop                ; x7 is seeded, so this is filler
    0x0000_0293, // addi x5, x0, 0
    0x0052_8293, // addi x5, x5, 5     ; the loop starts here
    0x0053_b023, // sd   x5, 0(x7)
    0xff9f_f06f, // jal  x0, -8
];

/// [`BARE_STORE`] with `x7` seeded, because `addi` cannot express a
/// positive 0x800 in one instruction and a second one would add a block
/// boundary the fixture is not about.
fn bare_store() -> Bench {
    let mut b = Bench::new(&BARE_STORE);
    b.state.x[7] = 0x800;
    b.state.pc = 4;
    b
}

#[test]
fn a_bare_store_is_served_inline_too() {
    let mut jit = bare_store().with_host_code();
    for _ in 0..8 {
        jit.advance(10_000);
    }
    assert!(jit.state.csrs.minstret > 0, "the compiled hart ran nothing");
    #[cfg(any(
        all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
        all(
            feature = "jit-arm64",
            any(target_os = "linux", target_os = "macos"),
            target_arch = "aarch64"
        )
    ))]
    assert!(
        jit.fast_stores() > 0,
        "a bare hart never served a store inline"
    );
    let mut interp = bare_store();
    while interp.state.csrs.minstret < jit.state.csrs.minstret {
        interp.step();
    }
    assert_eq!(interp.state.csrs.minstret, jit.state.csrs.minstret);
    assert_eq!(
        interp.state.cycles, jit.state.cycles,
        "the compiled hart charged a different number of bus cycles for a store"
    );
    assert_eq!(interp.state.x, jit.state.x, "registers");
    // And the bytes really landed: the two harts wrote the same word, and
    // it is the word the register file says they wrote. A fast path that
    // wrote nowhere would pass every column above.
    let read = |b: &Bench| {
        b.space
            .read(0x800, Width::U64, MemAttrs::DEFAULT)
            .expect("in RAM")
    };
    assert_eq!(read(&jit), read(&interp), "guest memory");
    assert_eq!(read(&jit), jit.state.x[5], "the store wrote the wrong word");
}

/// A loop that rewrites an instruction it is about to execute.
///
/// `sb x5, 0x43(x0)` writes the **top byte** of the word at 0x40, which is
/// `imm[11:4]` of an `addi` — so the opcode stays valid and the increment
/// changes on every pass. `x28` therefore accumulates a different number
/// each time round, and only a hart that re-lifted the page after the
/// write gets the same total as the interpreter.
///
/// The store is inlined from the second pass onward: the block cache is
/// invalidated by the write, but the shadow's store entry is not. That is
/// the arm where nothing except `note_fast_store` pays the guest-physical
/// dirty log, and a compiled hart that skipped it runs the *previous*
/// pass's instruction — which is exactly the bug Linux hits in module
/// loading and in alternatives patching.
const SELF_MODIFY: [u32; 18] = [
    0x0012_8293, // 0x00: addi x5, x5, 1
    0x0450_01a3, // 0x04: sb   x5, 0x43(x0)   ; imm[11:4] of the word at 0x40
    0x0380_006f, // 0x08: jal  x0, +0x38      ; -> 0x40
    0x0000_0013, // 0x0c: nop
    0x0000_0013, // 0x10
    0x0000_0013, // 0x14
    0x0000_0013, // 0x18
    0x0000_0013, // 0x1c
    0x0000_0013, // 0x20
    0x0000_0013, // 0x24
    0x0000_0013, // 0x28
    0x0000_0013, // 0x2c
    0x0000_0013, // 0x30
    0x0000_0013, // 0x34
    0x0000_0013, // 0x38
    0x0000_0013, // 0x3c
    0x000e_0e13, // 0x40: addi x28, x28, 0    ; the immediate is rewritten
    0xfbdf_f06f, // 0x44: jal  x0, -0x44      ; -> 0x00
];

#[test]
fn a_store_the_backend_inlined_still_invalidates_the_block_it_landed_on() {
    let mut jit = Bench::new(&SELF_MODIFY).with_host_code();
    for _ in 0..16 {
        jit.advance(10_000);
    }
    assert!(jit.state.csrs.minstret > 0, "the compiled hart ran nothing");
    #[cfg(any(
        all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
        all(
            feature = "jit-arm64",
            any(target_os = "linux", target_os = "macos"),
            target_arch = "aarch64"
        )
    ))]
    assert!(
        jit.fast_stores() > 0,
        "the self-modifying store was never inlined, so this tests nothing"
    );
    let mut interp = Bench::new(&SELF_MODIFY);
    while interp.state.csrs.minstret < jit.state.csrs.minstret {
        interp.step();
    }
    assert_eq!(interp.state.csrs.minstret, jit.state.csrs.minstret);
    assert!(
        jit.state.x[5] > 2,
        "the fixture never got past its second pass"
    );
    assert_eq!(
        interp.state.x, jit.state.x,
        "the compiled hart executed different bytes after rewriting them"
    );
    assert_eq!(interp.state.pc, jit.state.pc, "pc");
    assert_eq!(interp.state.cycles, jit.state.cycles, "the cycle counter");
}

/// `lr.d`, an ordinary store into the reservation, then `sc.d`.
///
/// The reservation is the one piece of guest-visible state a store touches
/// that has nothing to do with memory, and an inlined store never reaches
/// `Exec::store` where the rule lives. An `sc` that succeeded because the
/// compiled path forgot to break the reservation is a lost update in guest
/// software and shows up nowhere else.
///
/// `lr.d` and `sc.d` are outside the lifted subset, so they are
/// interpreted and the `sd` between them sits in a compiled block of its
/// own. `x11` accumulates `sc.d`'s result: 1 on every pass if the
/// reservation was broken, 0 if it was not.
const RESERVED_STORE: [u32; 9] = [
    0x0000_0013, // 0x00: nop                 ; x7 is seeded
    0x0013_0313, // 0x04: addi x6, x6, 1      ; the loop starts here
    0x1003_b2af, // 0x08: lr.d  x5, (x7)
    0x0014_8493, // 0x0c: addi x9, x9, 1
    0x0063_b023, // 0x10: sd    x6, 0(x7)     ; breaks the reservation
    0x0015_0513, // 0x14: addi x10, x10, 1
    0x1863_b42f, // 0x18: sc.d  x8, x6, (x7)  ; must fail
    0x0085_85b3, // 0x1c: add   x11, x11, x8
    0xfe5f_f06f, // 0x20: jal   x0, -0x1c
];

/// [`RESERVED_STORE`] with its scratch word on the page above the code, so
/// the store does not invalidate the block it is in.
fn reserved_store() -> Bench {
    let mut b = Bench::new(&RESERVED_STORE);
    b.state.x[7] = 0x1000;
    b.state.pc = 4;
    b
}

/// `note_fast_store` in isolation, under **translation**: the global
/// monitor is keyed on the physical address, and an inlined store is the
/// one place in this core that has to translate the pair itself.
///
/// Driven directly rather than through a run, because a run cannot be made
/// to prove it: with the MMU off a virtual address and a physical one are
/// the same number, and a paged run interleaves interpreted stores that
/// reach the monitor through `SpaceView::write_span` anyway. One call, one
/// page table, no ambiguity.
#[test]
fn note_fast_store_reports_the_physical_address() {
    use super::super::mmu::pte;
    // `Bench::paged` maps virtual page 0 onto physical 0x4000, but its leaf
    // is read-execute; a store needs write and dirty.
    let mut b = Bench::paged(&[]);
    b.poke(
        0x3000,
        ((0x4000 >> 12) << 10) | pte::V | pte::R | pte::W | pte::X | pte::A | pte::D,
    );
    let sibling = MonitorSlot::new(Arc::clone(&b.space), 3).expect("a free slot");
    b.tlb.attach_shadow(Arc::clone(&b.space));

    let Bench {
        space,
        cfg,
        state,
        tlb,
        lines,
        ..
    } = &mut b;
    let mut exec = Exec::new(state, tlb, space, cfg, lines, ExitMask::NONE, None);
    // One ordinary store first, so the software TLB and the shadow beside
    // it hold an entry for the page: an inlined store is only ever issued
    // against an entry generated code has already resolved.
    exec.store(0x40, 8, 0).expect("the page is writable RAM");

    // Virtual 0x40 is physical 0x4040, and those are the two numbers a
    // virtual key would confuse.
    sibling.reserve(0x4040);
    assert!(sibling.holds(), "the reservation was taken");
    exec.note_fast_store(0x40, 8);
    assert!(
        !sibling.holds(),
        "an inlined store named its virtual address to the global monitor, \
             which is keyed on the physical one"
    );
}

/// Ask [`again`] and then [`admit`] about a boundary at `pc`, in a run
/// whose first block [`admit`] has just admitted at the bench's own PC
/// and in which `change` then happened.
///
/// Each test below changes **one** thing a boundary can find changed, and
/// this holds the two answers together — so a shortcut that answered where
/// it should have asked is caught by the oracle rather than by a
/// hand-written expectation. Returns what [`again`] said and how many
/// ticks [`admit`] charged to answer the same question.
fn boundary(
    b: &mut Bench,
    pc: u64,
    change: impl FnOnce(&mut State, &Lines, &mut Unlifted, u64),
) -> (Again, u64) {
    let Bench {
        space,
        cfg,
        state,
        tlb,
        lines,
        jit,
    } = b;
    let entry = state.pc;
    let mut exec = Exec::new(state, tlb, space, cfg, lines, ExitMask::NONE, None);
    let Admit::Ready(at) = admit(cfg, &jit.unlifted, &mut exec, entry) else {
        panic!("the fixture's entry is a block");
    };
    change(exec.st, lines, &mut jit.unlifted, at.key);

    let said = again(&at, &jit.unlifted, &mut exec, pc);
    let before = exec.used;
    let full = admit(cfg, &jit.unlifted, &mut exec, pc);
    let charged = exec.used - before;
    match said {
        Again::Same => {
            let Admit::Ready(now) = full else {
                panic!("the shortcut admitted a boundary `admit` answers {full:?} for");
            };
            assert_eq!(
                (
                    now.origin,
                    now.key,
                    now.page,
                    now.base,
                    now.mode,
                    now.generation
                ),
                (at.origin, at.key, at.page, at.base, at.mode, at.generation),
                "the shortcut kept an `Admitted` that `admit` would have replaced"
            );
            assert!(!now.leave, "and `admit` would have handed the run back");
            assert_eq!(
                charged, 0,
                "the shortcut skipped a translation that charges"
            );
        }
        Again::Interpret => {
            assert!(
                matches!(full, Admit::Interpret),
                "the shortcut declined a boundary `admit` answers {full:?} for"
            );
            assert_eq!(
                charged, 0,
                "the shortcut skipped a translation that charges"
            );
        }
        Again::Ask => {}
    }
    (said, charged)
}

/// [`Bench::paged`] with a second virtual page mapped, so a boundary onto
/// it is a cold walk rather than a fault.
fn two_pages() -> Bench {
    use super::super::mmu::pte;
    let b = Bench::paged(&FAR_LOOP);
    b.poke(
        0x3008,
        ((0x5000 >> 12) << 10) | pte::V | pte::R | pte::X | pte::A,
    );
    b
}

#[test]
fn a_boundary_that_changed_nothing_is_answered_without_admit() {
    // Every PC on the entry's page, the entry itself included — a loop's
    // back edge is a boundary onto its own first instruction — under
    // translation and without it.
    for fixture in [two_pages, || Bench::new(&FAR_LOOP)] {
        for pc in (0..0x1000).step_by(2) {
            let (said, _) = boundary(&mut fixture(), pc, |_, _, _, _| {});
            assert_eq!(said, Again::Same, "pc {pc:#x}");
        }
    }
}

#[test]
fn a_boundary_on_another_page_defeats_the_shortcut() {
    // The page after, its last halfword, and a page far enough away to
    // share the entry's slot in a direct-mapped set.
    for pc in [0x1000, 0x1ffe, (mmu::TLB_ENTRIES as u64) << 12] {
        let (said, _) = boundary(&mut two_pages(), pc, |_, _, _, _| {});
        assert_eq!(said, Again::Ask, "pc {pc:#x}");
    }
    // And it is not a formality: the page after is cold, so `admit`
    // walks for it and charges the walk.
    let (_, charged) = boundary(&mut two_pages(), 0x1000, |_, _, _, _| {});
    assert_ne!(
        charged, 0,
        "the cold page's walk is ticks the shortcut would have lost"
    );
}

#[test]
fn a_change_of_privilege_defeats_the_shortcut() {
    // The mode is part of a fetch entry's tag, so the entry the first
    // block's translation left does not answer for another mode. From
    // supervisor to machine the translation stops being a translation at
    // all: the same PC names a different physical page.
    let (said, _) = boundary(&mut two_pages(), 0, |st, _, _, _| {
        st.csrs.priv_mode = Priv::Machine;
    });
    assert_eq!(said, Again::Ask);
    // And to user mode it is a walk, which is ticks.
    let (said, charged) = boundary(&mut two_pages(), 0, |st, _, _, _| {
        st.csrs.priv_mode = Priv::User;
    });
    assert_eq!(said, Again::Ask);
    assert_ne!(charged, 0, "user mode's translation of the same page walks");
}

#[test]
fn a_new_translation_generation_defeats_the_shortcut() {
    // What `SFENCE.VMA` does, and a write to `satp`, `mstatus` or
    // `sstatus`, an `xRET`, and a PMP write: every cached translation is
    // stale, so the same PC on the same page in the same mode walks again.
    let (said, charged) = boundary(&mut two_pages(), 0, |st, _, _, _| {
        st.csrs.bump_translation();
    });
    assert_eq!(said, Again::Ask);
    assert_ne!(charged, 0, "the walk after an `SFENCE.VMA` is ticks");
}

#[test]
fn a_pending_interrupt_defeats_the_shortcut() {
    use crate::cpu::riscv::csr::{irq, status};
    let (said, _) = boundary(&mut Bench::new(&FAR_LOOP), 0, |st, lines, _, _| {
        st.csrs.mie |= irq::MTI;
        st.csrs.mstatus |= status::MIE;
        lines.set_pending(irq::MTI, true);
    });
    assert_eq!(said, Again::Interpret);
    // Raised and not enabled, it is not pending, and the boundary is an
    // ordinary one again.
    let (said, _) = boundary(&mut Bench::new(&FAR_LOOP), 0, |_, lines, _, _| {
        lines.set_pending(irq::MTI, true);
    });
    assert_eq!(said, Again::Same);
}

#[test]
fn a_stalled_wfi_defeats_the_shortcut() {
    let (said, _) = boundary(&mut two_pages(), 0, |st, _, _, _| st.wfi = true);
    assert_eq!(said, Again::Interpret);
}

#[test]
fn a_pc_known_to_be_unliftable_defeats_the_shortcut() {
    let (said, _) = boundary(&mut two_pages(), 4, |_, _, unlifted, key| {
        unlifted.note(4, key);
    });
    assert_eq!(said, Again::Interpret);
    // An answer for another PC, or under another block key, is not that.
    let (said, _) = boundary(&mut two_pages(), 4, |_, _, unlifted, key| {
        unlifted.note(8, key);
    });
    assert_eq!(said, Again::Same);
    let (said, _) = boundary(&mut two_pages(), 4, |_, _, unlifted, key| {
        unlifted.note(4, key ^ 1);
    });
    assert_eq!(said, Again::Same);
}

/// A machine-mode bench whose code page PMP splits: the first half may be
/// executed and the second may not.
///
/// Two top-of-range entries, both **locked** — an unlocked entry does not
/// constrain machine mode at all — so the page is one translation (the
/// identity) and two answers.
fn split_pmp() -> Bench {
    const LOCK: u8 = 0x80;
    const TOR: u8 = 1 << 3;
    let mut b = Bench::new(&FAR_LOOP);
    b.state.csrs.pmpaddr[0] = 0x800 >> 2;
    b.state.csrs.pmpcfg[0] = LOCK | TOR | 0b111;
    b.state.csrs.pmpaddr[1] = 0x1000 >> 2;
    b.state.csrs.pmpcfg[1] = LOCK | TOR | 0b011;
    b.state.csrs.bump_pmp();
    b
}

#[test]
fn a_pmp_region_that_ends_inside_the_page_defeats_the_shortcut() {
    // PMP is asked about the bytes at the PC, not about the page, so the
    // same page under the same translation is two answers here.
    for pc in [0u64, 0x7fc, 0x7fe] {
        let (said, _) = boundary(&mut split_pmp(), pc, |_, _, _, _| {});
        assert_eq!(said, Again::Same, "pc {pc:#x} is in the executable half");
    }
    for pc in [0x800u64, 0x802, 0xffe] {
        let mut b = split_pmp();
        let (said, _) = boundary(&mut b, pc, |_, _, _, _| {});
        assert_eq!(said, Again::Ask, "pc {pc:#x} is in the half PMP refuses");
        b.state.pc = pc;
        assert!(
            matches!(b.admit(), Admit::Trap(_)),
            "and `admit` raises the access fault there"
        );
    }
}

/// A loop of blocks that never leaves its page: two computed jumps, which
/// a trace cannot merge and which are inside the lifted subset.
const SAME_PAGE: [u32; 6] = [
    0x0100_0493, // addi  x9, x0, 16
    0x0180_0513, // addi  x10, x0, 24
    0x0004_8067, // jalr  x0, 0(x9)     ; 0x08 -> 0x10
    0x0000_0013, // nop
    0x0012_8293, // addi  x5, x5, 1     ; 0x10
    0x0005_0067, // jalr  x0, 0(x10)    ; 0x14 -> 0x18
];

#[test]
fn a_chain_that_stays_on_its_page_translates_its_entry_once_a_run() {
    // The mechanism, as distinct from the agreement: without the shortcut
    // every block boundary is one lookup in `mmu::Tlb`, and with it only
    // a run's first is. The program makes no load and no store, so every
    // lookup the hart counts is an entry translation.
    let mut program = SAME_PAGE.to_vec();
    program.push(0xff1f_f06f); // jal x0, -16      ; 0x18 -> 0x08
    let mut b = Bench::paged(&program);
    let mut oracle = Bench::paged(&program);
    // One `advance` is one chain of at most `CHAIN` blocks, whatever the
    // budget, so the run is counted in calls.
    for n in 0..12 {
        let used = b.advance(997);
        let mut stepped = 0;
        while stepped < used {
            stepped += oracle.step();
        }
        assert_eq!(
            (used, b.state.pc, b.state.x),
            (stepped, oracle.state.pc, oracle.state.x),
            "quantum {n}"
        );
    }
    let stats = b.jit.disp.stats();
    let (hits, misses) = b.tlb.stats();
    assert!(stats.blocks > 100, "the loop ran as blocks: {stats:?}");
    assert!(
        (hits + misses) * 4 < stats.blocks,
        "{} lookups for {} blocks: every boundary still translates its entry",
        hits + misses,
        stats.blocks
    );
}

/// Whether two plans name the same set under the same tag.
fn same_plan(a: Option<MemPlan>, b: Option<MemPlan>) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(a), Some(b)) => {
            core::ptr::eq(a.set.base, b.set.base) && a.set.mask == b.set.mask && a.tag == b.tag
        }
        _ => false,
    }
}

#[test]
fn both_plans_at_once_are_the_two_plans_asked_one_at_a_time() {
    // `FastMem::mem_plans` is the pair a backend used to take with two
    // calls, and "exactly what the two calls would have returned" is the
    // whole of its contract — so it is held against them in every world
    // that changes an answer: no shadow at all, bare and paged, `MPRV`
    // redirecting a machine-mode access to supervisor's address space,
    // and a translation generation that has moved since the shadow last
    // synchronised, which is the one case where the first of the two
    // calls does something the second does not.
    use crate::cpu::riscv::csr::status;
    type World = (&'static str, fn() -> Bench);
    let worlds: [World; 3] = [
        ("bare", || Bench::new(&FAR_LOOP)),
        ("paged", || Bench::paged(&FAR_LOOP)),
        ("mprv", || {
            let mut b = Bench::paged(&FAR_LOOP);
            b.state.csrs.priv_mode = Priv::Machine;
            b.state.csrs.mstatus |= status::MPRV | (1 << status::MPP_SHIFT);
            b
        }),
    ];
    for (name, world) in worlds {
        for shadow in [false, true] {
            for bump in [0u64, 1, 1 << crate::jit::STAMP_BITS] {
                let what = format!("{name}, shadow {shadow}, bump {bump}");
                let build = || {
                    let mut b = world();
                    if shadow {
                        b.tlb.attach_shadow(Arc::clone(&b.space));
                    }
                    b
                };
                let ask = |b: &mut Bench, together: bool| {
                    let Bench {
                        space,
                        cfg,
                        state,
                        tlb,
                        lines,
                        ..
                    } = b;
                    let mut exec = Exec::new(state, tlb, space, cfg, lines, ExitMask::NONE, None);
                    // One access each way, so the shadow has been
                    // synchronised once and holds something.
                    let _ = exec.load(0x100, 8);
                    let _ = exec.store(0x100, 8, 0);
                    for _ in 0..bump {
                        exec.st.csrs.bump_translation();
                    }
                    let mut host = Host::new(&mut exec, 0, 1000, 0);
                    if together {
                        let (loads, stores) = host.mem_plans();
                        // Asked again one at a time on the same table:
                        // the same sets as well as the same tags.
                        assert!(same_plan(loads, host.load_plan()));
                        assert!(same_plan(stores, host.store_plan()));
                        if let (Some(l), Some(s)) = (loads, stores) {
                            assert!(
                                !core::ptr::eq(l.set.base, s.set.base),
                                "one set was published as both"
                            );
                        }
                        (loads, stores)
                    } else {
                        (host.load_plan(), host.store_plan())
                    }
                };
                // Two tables, so that neither question is answered from a
                // shadow the other has already synchronised.
                let (loads, stores) = ask(&mut build(), true);
                let (load, store) = ask(&mut build(), false);
                assert_eq!(loads.is_some(), shadow, "{what}");
                assert_eq!(stores.is_some(), shadow, "{what}");
                assert_eq!(loads.map(|p| p.tag), load.map(|p| p.tag), "{what}");
                assert_eq!(stores.map(|p| p.tag), store.map(|p| p.tag), "{what}");
                assert_eq!(loads.map(|p| p.set.mask), load.map(|p| p.set.mask));
                assert_eq!(stores.map(|p| p.set.mask), store.map(|p| p.set.mask));
            }
        }
    }
}

/// What [`FastMem::slot_store_plan`] promises, asked of the method it is
/// a promise about: for every slot — `x0`'s included, which the frontend
/// never writes and this host does not guard — a `write_slot` is the cell
/// at `base + 8 × slot` changing, and the array is the one an in-place
/// read comes out of.
#[test]
fn a_slot_write_is_a_store_into_the_published_array_and_nothing_else() {
    let mut b = Bench::new(&[]);
    let Bench {
        space,
        cfg,
        state,
        tlb,
        lines,
        ..
    } = &mut b;
    let mut exec = Exec::new(state, tlb, space, cfg, lines, ExitMask::NONE, None);
    let mut host = Host::new(&mut exec, 0, 1000, 0);
    let plan = host.slot_store_plan().expect("this host publishes one");
    assert_eq!(plan.len, lift::SLOT_COUNT as usize, "every slot is a cell");
    let read = host.slot_plan().expect("and reads in place").base;
    assert!(
        core::ptr::eq(read, plan.base.cast_const()),
        "the two plans name two arrays, and the backend runs no storing block"
    );
    let (used, allowance) = (host.exec.used, host.allowance);
    for slot in 0..lift::SLOT_COUNT {
        let value = 0xdead_beef_0000_0000 | u64::from(slot);
        // The high half is what "truncated to sixty-four bits" is about.
        host.write_slot(RegSlot(slot), (u128::from(slot) << 64) | u128::from(value));
        assert_eq!(host.slots[slot as usize], value, "slot {slot}");
        assert_eq!(host.read_slot(RegSlot(slot)), u128::from(value));
    }
    assert_eq!(
        (host.exec.used, host.allowance),
        (used, allowance),
        "a slot write charged or retired something"
    );
    assert!(host.trap.is_none() && host.mark.is_none() && host.dirty.is_empty());
}

#[test]
fn an_inlined_store_breaks_a_siblings_reservation_too() {
    // The other half, and the one SMP needs.
    // [`an_inlined_store_breaks_a_reservation_it_lands_in`] proves a
    // compiled store breaks the *storing* hart's own reservation; this one
    // proves it reaches the **global** monitor, where a sibling hart's
    // reservation lives. An inlined store never calls
    // `SpaceView::write_span`, so `Exec::note_fast_store` has to tell the
    // monitor itself — and 99.8% of this core's stores are inlined.
    //
    // The sibling is a bare `MonitorSlot` rather than a second hart because
    // what is under test is the hook, not the interleaving: a registration
    // on the same space is exactly what a second hart would hold.
    let mut jit = bare_store().with_host_code();
    // Warm the loop first, so the stores in the budget under test come out
    // of generated code rather than out of the interpreter.
    for _ in 0..8 {
        jit.advance(10_000);
    }
    let before = jit.fast_stores();

    let sibling = MonitorSlot::new(Arc::clone(&jit.space), 3).expect("the space has a free slot");
    // `BARE_STORE` stores to `x7` = 0x800, and with no translation active
    // that is also the physical address.
    sibling.reserve(0x800);
    assert!(sibling.holds(), "the reservation was taken");
    jit.advance(10_000);

    #[cfg(any(
        all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
        all(
            feature = "jit-arm64",
            any(target_os = "linux", target_os = "macos"),
            target_arch = "aarch64"
        )
    ))]
    assert!(
        jit.fast_stores() > before,
        "no store was inlined in the budget under test"
    );
    let _ = before;
    assert!(
        !sibling.holds(),
        "a compiled store left a sibling's reservation standing, so its              `sc.d` would succeed against a word this hart had already              overwritten"
    );
}

#[test]
fn an_inlined_store_breaks_a_reservation_it_lands_in() {
    let mut jit = reserved_store().with_host_code();
    // More calls than the other fixtures need: `lr.d` and `sc.d` are
    // outside the lifted subset, so each pass leaves the compiled path
    // twice and one `advance` gets through less than one iteration.
    for _ in 0..200 {
        jit.advance(10_000);
    }
    assert!(jit.state.csrs.minstret > 0, "the compiled hart ran nothing");
    #[cfg(any(
        all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
        all(
            feature = "jit-arm64",
            any(target_os = "linux", target_os = "macos"),
            target_arch = "aarch64"
        )
    ))]
    assert!(
        jit.fast_stores() > 0,
        "the store between the pair was never inlined"
    );
    assert!(
        jit.state.x[11] > 1,
        "every store-conditional succeeded, so the reservation survived a \
             store into it"
    );
    let mut interp = reserved_store();
    while interp.state.csrs.minstret < jit.state.csrs.minstret {
        interp.step();
    }
    assert_eq!(interp.state.csrs.minstret, jit.state.csrs.minstret);
    assert_eq!(interp.state.x, jit.state.x, "registers");
    assert_eq!(interp.state.cycles, jit.state.cycles, "the cycle counter");
}

/// [`BARE_STORE`] at a **byte** width, so the truncation the fast path
/// applies is visible in the neighbouring bytes.
///
/// A `mov` of the wrong width through a host pointer overwrites guest
/// bytes the store never named, and nothing about the storing register
/// would show it.
const BARE_STORE_BYTE: [u32; 5] = [
    0x0000_0013, // nop
    0x0000_0293, // addi x5, x0, 0
    0x0052_8293, // addi x5, x5, 5     ; the loop starts here
    0x0053_8023, // sb   x5, 0(x7)
    0xff9f_f06f, // jal  x0, -8
];

#[test]
fn an_inlined_store_writes_its_width_and_not_a_byte_more() {
    let mut jit = Bench::new(&BARE_STORE_BYTE).with_host_code();
    jit.state.x[7] = 0x800;
    jit.state.pc = 4;
    // A recognisable pattern in the seven bytes above the target, so an
    // over-wide store shows up as a changed neighbour rather than as a
    // zero that was already there.
    for i in 1..8u64 {
        jit.poke(0x800 + i, 0xa5);
    }
    for _ in 0..8 {
        jit.advance(10_000);
    }
    #[cfg(any(
        all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
        all(
            feature = "jit-arm64",
            any(target_os = "linux", target_os = "macos"),
            target_arch = "aarch64"
        )
    ))]
    assert!(jit.fast_stores() > 0, "the byte store was never inlined");
    for i in 1..8u64 {
        assert_eq!(
            jit.space
                .read(0x800 + i, Width::U8, MemAttrs::DEFAULT)
                .expect("in RAM"),
            0xa5,
            "a one-byte store disturbed the byte at +{i}"
        );
    }
}

/// [`Bench::paged`] with a **writable** leaf, and a store loop on it.
///
/// The leaf carries `A` but deliberately **not** `D`, because that is a
/// store plan's hardest promise: a compiled store skips the walk, and it
/// may only do so because the walk that filled the store entry set the
/// dirty bit first.
const PAGED_STORE: [u32; 4] = [
    0x0000_0393, // addi x7, x0, 0
    0x0052_8293, // addi x5, x5, 5    ; the loop starts here
    0x0453_b823, // sd   x5, 80(x7)
    0xff9f_f06f, // jal  x0, -8
];

fn paged_store() -> Bench {
    use super::super::mmu::pte;
    let b = Bench::paged(&PAGED_STORE);
    // Readable, writable, executable and accessed — but not dirty.
    let leaf = pte::V | pte::R | pte::W | pte::X | pte::A;
    b.poke(0x3000, ((0x4000 >> 12) << 10) | leaf);
    b
}

#[test]
fn a_paged_store_is_served_inline_and_costs_what_the_interpreter_charged() {
    let jit = paged_engines_agree(paged_store, 8);
    #[cfg(any(
        all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
        all(
            feature = "jit-arm64",
            any(target_os = "linux", target_os = "macos"),
            target_arch = "aarch64"
        )
    ))]
    assert!(
        jit.fast_stores() > 0,
        "the fixture never reached the path it exists to test"
    );
    let _ = jit;
}

#[test]
fn a_store_to_a_clean_page_sets_its_dirty_bit_before_anything_is_inlined() {
    use super::super::mmu::pte;
    let mut jit = paged_store().with_host_code();
    let leaf = |b: &Bench| {
        b.space
            .read(0x3000, Width::U64, MemAttrs::DEFAULT)
            .expect("in RAM")
    };
    assert_eq!(leaf(&jit) & pte::D, 0, "the fixture starts clean");
    for _ in 0..8 {
        jit.advance(10_000);
    }
    #[cfg(any(
        all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
        all(
            feature = "jit-arm64",
            any(target_os = "linux", target_os = "macos"),
            target_arch = "aarch64"
        )
    ))]
    assert!(jit.fast_stores() > 0, "no store was ever inlined");
    assert_ne!(
        leaf(&jit) & pte::D,
        0,
        "a compiled store left the page's dirty bit clear, which is the one \
             thing a store plan may never do"
    );
}

/// [`PAGED_STORE`] on a page the guest may **read** but not write.
///
/// The two sets are the point: a load may be inlined here and a store may
/// not, because `W` is a different bit from `R` and the shadow's store set
/// is filled only by a walk that checked it. A store plan that reused the
/// load set would write straight through a read-only mapping.
fn paged_read_only() -> Bench {
    use super::super::mmu::pte;
    let b = Bench::paged(&PAGED_STORE);
    let leaf = pte::V | pte::R | pte::X | pte::A;
    b.poke(0x3000, ((0x4000 >> 12) << 10) | leaf);
    b
}

#[test]
fn a_store_to_a_page_without_write_permission_traps_under_both_engines() {
    use super::super::csr::cause;
    // Only as far as the first trap: `mtvec` is zero and machine mode
    // fetches virtual zero untranslated, where this fixture has nothing,
    // so running on would replace the cause under test with an illegal
    // instruction.
    let mut jit = paged_read_only().with_host_code();
    let jit_ticks = jit.run_until_trap(Bench::advance);
    let mut interp = paged_read_only();
    let interp_ticks = interp.run_until_trap(|b, _| b.step());
    assert_eq!(
        jit.state.csrs.mcause,
        cause::STORE_PAGE_FAULT,
        "the compiled hart wrote through a read-only mapping"
    );
    assert_eq!(interp.state.csrs.mcause, jit.state.csrs.mcause);
    assert_eq!(interp.state.csrs.mtval, jit.state.csrs.mtval);
    assert_eq!(
        interp_ticks, jit_ticks,
        "the trap cost a different number of ticks"
    );
    // The word the store aimed at is still what the page was built with,
    // not the register the loop was counting in.
    assert_eq!(
        jit.space
            .read(0x4050, Width::U64, MemAttrs::DEFAULT)
            .expect("in RAM"),
        0,
        "the refused store landed anyway"
    );
}

#[test]
fn a_paged_load_is_served_inline_and_costs_what_the_interpreter_charged() {
    let jit = paged_engines_agree(paged_load, 8);
    #[cfg(any(
        all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
        all(
            feature = "jit-arm64",
            any(target_os = "linux", target_os = "macos"),
            target_arch = "aarch64"
        )
    ))]
    assert!(
        jit.fast_loads() > 0,
        "the fixture never reached the path it exists to test"
    );
    let _ = jit;
}

#[test]
fn a_translation_the_hart_evicted_is_not_served_inline() {
    // Two pages one slot apart. The agreement is the assertion — if the
    // shadow outlived the hart's own entry, the compiled hart would charge
    // one tick for a load the interpreter walks for, and `cycles` would
    // part company.
    let jit = paged_engines_agree(paged_collide, 8);
    assert_ne!(jit.state.x[28], 0, "the first load read the code page");
    assert_eq!(jit.state.x[8], 0x10_0000, "the second page was addressed");
}

/// [`Bench::paged`] with PMP on and an entry lying *wholly inside* the
/// page the load reads.
///
/// Everything the guest does is still permitted — the point is that the
/// answer is reached through two different entries depending on where in
/// the page you ask, and the compiled path cannot see which.
fn paged_with_split_pmp() -> Bench {
    use super::super::csr::{PMP_ENTRIES, Priv};
    let mut b = Bench::paged(&PAGED_LOAD);
    b.cfg.pmp_count = PMP_ENTRIES;
    b.state = State::new(&b.cfg);
    b.state.csrs.satp = (8 << 60) | (0x1000 >> 12);
    b.state.csrs.priv_mode = Priv::Supervisor;
    b.state.pc = 0;
    // Strictly inside the page, touching neither end of it — the case
    // `pmp_allows` asked about the whole page cannot see.
    b.state.csrs.pmpaddr[0] = (0x4010u64 >> 2) | 1; // 16 bytes at 0x4010
    b.state.csrs.pmpcfg[0] = 0b0001_1101; // NAPOT, R and X
    b.state.csrs.pmpaddr[1] = u64::MAX >> 10; // everything else
    b.state.csrs.pmpcfg[1] = 0b0001_1111; // NAPOT, R, W and X
    b
}

/// [`Bench::paged`] with a store loop, and PMP over its page granting
/// **loads but not stores**.
///
/// PMP is *uniform* over the page here — no entry's edge falls inside it —
/// so the question `Exec::refresh_shadow` asks is not "is this page
/// uniform" but "what does PMP say about the access kind I am filling
/// for". A fill that asked about loads would cache the page and let a
/// compiled store write straight through a refusal the interpreter takes
/// an access fault on.
///
/// Entry 0 covers exactly the 4 KiB page at physical 0x4000 with `R` and
/// `X` and no `W`; entry 1 grants everything else, so the walk's own PTE
/// reads still pass.
fn paged_store_denied_by_pmp() -> Bench {
    use super::super::csr::{PMP_ENTRIES, Priv};
    use super::super::mmu::pte;
    let mut b = Bench::paged(&PAGED_STORE);
    let leaf = pte::V | pte::R | pte::W | pte::X | pte::A | pte::D;
    b.poke(0x3000, ((0x4000 >> 12) << 10) | leaf);
    b.cfg.pmp_count = PMP_ENTRIES;
    b.state = State::new(&b.cfg);
    b.state.csrs.satp = (8 << 60) | (0x1000 >> 12);
    b.state.csrs.priv_mode = Priv::Supervisor;
    b.state.pc = 0;
    // NAPOT, 4 KiB at 0x4000: the base is `0x4000 >> 2` with nine trailing
    // ones, which is what encodes 2^12 bytes.
    b.state.csrs.pmpaddr[0] = (0x4000u64 >> 2) | 0x1ff;
    b.state.csrs.pmpcfg[0] = 0b0001_1101; // NAPOT, R and X — no W
    b.state.csrs.pmpaddr[1] = u64::MAX >> 10;
    b.state.csrs.pmpcfg[1] = 0b0001_1111; // NAPOT, R, W and X
    b
}

#[test]
fn a_page_pmp_denies_stores_over_is_never_stored_to_inline() {
    use super::super::csr::cause;
    // Only as far as the first trap: `mtvec` is zero and machine mode
    // fetches virtual zero untranslated, where this fixture has nothing.
    let mut jit = paged_store_denied_by_pmp().with_host_code();
    let jit_ticks = jit.run_until_trap(Bench::advance);
    let mut interp = paged_store_denied_by_pmp();
    let interp_ticks = interp.run_until_trap(|b, _| b.step());
    assert_eq!(
        jit.state.csrs.mcause,
        cause::STORE_ACCESS,
        "the fixture did not reach the refusal it exists for"
    );
    assert_eq!(interp.state.csrs.mcause, jit.state.csrs.mcause);
    assert_eq!(interp.state.csrs.mtval, jit.state.csrs.mtval);
    assert_eq!(
        interp_ticks, jit_ticks,
        "the trap cost a different number of ticks"
    );
    assert_eq!(
        jit.fast_stores(),
        0,
        "a page PMP refuses stores over must never be stored to inline"
    );
    // And it is a refusal rather than an absence: the shadow *was* asked,
    // and said no every time. A fill that asked the load question would
    // have said yes, and the counters are the only place that shows.
    let stats = jit.shadow_stats();
    #[cfg(any(
        all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
        all(
            feature = "jit-arm64",
            any(target_os = "linux", target_os = "macos"),
            target_arch = "aarch64"
        )
    ))]
    {
        assert!(stats.fills > 0, "the shadow was never asked about the page");
        assert_eq!(
            stats.refused, stats.fills,
            "the page was cached for stores although PMP refuses them"
        );
    }
    let _ = stats;
}

#[test]
fn a_page_the_shadow_refuses_still_evicts_what_shared_its_slot() {
    // One page cacheable, one not, both in the same slot. If a refusal
    // left the slot as it found it, the cacheable page's entry would
    // outlive the translation it stands for and the compiled hart would
    // serve a load the interpreter walks for. The cycle counts are the
    // assertion.
    let mut jit = paged_engines_agree(paged_collide_split_pmp, 8);
    assert_eq!(jit.state.csrs.mcause, 0, "the guest trapped");
    // And the fixture really is the mixed case, which the timing cannot
    // show: these two pages evict each other every iteration, so *neither*
    // is ever served inline and `fast_loads` is zero either way. What
    // matters is that both arms of `refresh_shadow` ran — some page was
    // cached, some page was refused — because a refusal that never
    // happened cannot fail to evict.
    let stats = jit.shadow_stats();
    #[cfg(any(
        all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
        all(
            feature = "jit-arm64",
            any(target_os = "linux", target_os = "macos"),
            target_arch = "aarch64"
        )
    ))]
    {
        assert!(stats.refused > 0, "no page was ever refused");
        assert!(
            stats.fills > stats.refused,
            "no page was ever cacheable, so nothing was refused *against*"
        );
    }
    let _ = stats;
}

#[test]
fn a_page_pmp_does_not_answer_uniformly_over_is_never_served_inline() {
    let mut jit = paged_with_split_pmp().with_host_code();
    for _ in 0..8 {
        jit.advance(10_000);
    }
    assert!(jit.state.csrs.minstret > 0, "the compiled hart ran nothing");
    assert_eq!(
        jit.fast_loads(),
        0,
        "a page PMP is not uniform over must never be served inline"
    );
    // And it is a refusal to go fast, not a refusal to run: the guest took
    // no trap and reached the same state a purely interpreted one would.
    assert_eq!(jit.state.csrs.mcause, 0, "the guest trapped");
    let mut interp = paged_with_split_pmp();
    while interp.state.csrs.minstret < jit.state.csrs.minstret {
        interp.step();
    }
    assert_eq!(interp.state.csrs.minstret, jit.state.csrs.minstret);
    assert_eq!(interp.state.cycles, jit.state.cycles);
    assert_eq!(interp.state.x, jit.state.x);
}

#[test]
fn a_hart_without_a_code_generator_never_grows_a_shadow() {
    // The shadow is not free — a fill probes the flat view — and only the
    // host code generator reads one. The portable backend must not pay for
    // a table nothing looks at.
    let plain = hart(Engine::Jit, &LOOP);
    for _ in 0..8 {
        plain.run_budget(1000);
    }
    assert!(!plain.has_shadow(), "`jit` asked for a shadow");
    let host = hart(Engine::JitHost, &LOOP);
    for _ in 0..8 {
        host.run_budget(1000);
    }
    #[cfg(any(
        all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
        all(
            feature = "jit-arm64",
            any(target_os = "linux", target_os = "macos"),
            target_arch = "aarch64"
        )
    ))]
    assert!(host.has_shadow(), "`jit-host` did not ask for one");
    #[cfg(not(any(
        all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
        all(
            feature = "jit-arm64",
            any(target_os = "linux", target_os = "macos"),
            target_arch = "aarch64"
        )
    )))]
    assert!(
        !host.has_shadow(),
        "no backend on this host, so nothing reads a shadow"
    );
    let interp = hart(Engine::Interp, &LOOP);
    for _ in 0..8 {
        interp.run_budget(1000);
    }
    assert!(!interp.has_shadow(), "the oracle asked for a shadow");
}
