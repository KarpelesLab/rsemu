//! The translated execution engine: this hart's blocks, through [`jit`].
//!
//! `ROADMAP.md` §9's translation pipeline had a frontend
//! ([`lift`](super::lift)), a runtime ([`jit`]) and a backend
//! ([`jit::x86`](crate::jit::x86)) — and nothing joining them to a *machine*.
//! Both differential harnesses drove the dispatcher from a synthetic hart, so
//! the speedup the code generator measures was real and unreachable: every
//! core's `engine` property accepted only `"interp"`. This module is the join.
//! `engine = "jit"` on a `cpu.riscv` object reaches [`advance`], and
//! `machines/riscv-virt.machine` boots on it.
//!
//! [`jit`]: crate::jit
//!
//! # The claim, and what it costs to keep
//!
//! *A cache hit, a cache miss, an interpreted run and a compiled run are
//! indistinguishable to the guest, **including cycle counts**.*
//! (`ROADMAP.md` §0.) That is not a hope here, it is the shape of the file —
//! each rule below exists because the alternative diverges:
//!
//! * **The memory path is the interpreter's, literally.** [`IrHost::load`] and
//!   [`IrHost::store`] here call `Exec::load` and `Exec::store` — the same
//!   functions `Exec::step` calls, over the same [`mmu::Tlb`], charging the
//!   same ticks through the same `Exec::charge`. Not *a* memory path that
//!   agrees, *the* memory path. A second implementation would have to
//!   reproduce the misaligned split, the per-byte translation, the PMP check
//!   and a walk's tick cost, and `differential`'s own host is the evidence
//!   that reproducing them is a job rather than a line. The one thing that
//!   does *not* take that path is an aligned load of plain RAM whose
//!   translation this hart's TLB already holds, which compiled code serves
//!   inline — and the whole of [`FastMem`] below is the argument that those
//!   two are the same thing.
//! * **The entry fetch translation happens on every block execution**, not
//!   once at lift time. A translated block skips the fetch, but the
//!   interpreter's first fetch *translates*, and a translation that misses the
//!   hart's TLB walks and charges for the walk. A cached block that skipped it
//!   would run the same instructions for fewer ticks the second time round.
//!   That used to bound a dispatcher call to **one block**, because
//!   [`Frontend`] had no per-entry hook and a chained successor would have
//!   skipped its own translation — so block chaining, `ROADMAP.md` §9's second
//!   mechanism, never ran. It has one now ([`Frontend::enter`]), [`admit`] is
//!   what it calls, and a call runs up to [`CHAIN`] blocks.
//! * **A block leaves at a guest instruction boundary when the caller's ticks
//!   run out.** Otherwise the guest's *stopping point* inside a scheduler
//!   quantum would depend on the engine: an interpreter overruns its budget by
//!   one instruction and a trace by up to sixty-four, the overrun is carried
//!   as `State::debt`, and both numbers are in the snapshot a machine's state
//!   hash is taken over. [`Host::spent`] is the whole of it — `Exec::used`
//!   against what [`advance`] was handed, asked at every boundary but a
//!   block's first and an exit, and answered by publishing the boundary's live
//!   map exactly as a fault does.
//!
//!   It replaced a *guard*: a block used to run only where its worst case,
//!   read off its ops, fitted what was left, so the tail of every quantum was
//!   interpreted. That was sound and it was expensive — on the x86 core, which
//!   has the fatter blocks and the bigger measurement, it was 2.02% of the
//!   whole guest instruction stream, three times everything outside the lifted
//!   subset put together. Nothing here computes a block's cost any more, and
//!   [`Unlifted`] is what is left of the table that used to hold one.
//! * **A pending interrupt is looked for at every block boundary**, chained
//!   ones included, which is what keeps a sixteen-block chain
//!   indistinguishable from sixteen one-block calls. A store into the CLINT or
//!   the PLIC ends its block by construction, so the interrupt it raises is
//!   seen before the next block starts.
//!
//! # What it buys, measured
//!
//! On the guest this exists for — `machines/riscv-virt.machine` booting
//! OpenSBI 1.6 and a Debian RISC-V `Image` with a busybox initramfs, 512 MiB of
//! DRAM, `--headless` — one binary, three engines, over two spans of guest
//! time: sixty seconds, which is the boot, and four minutes, which is well
//! past the shell prompt:
//!
//! | `engine` | 60 s of guest time | 240 s of guest time |
//! | --- | --- | --- |
//! | `interp` | 36.6 s | 156.9 s |
//! | `jit` | 25.2 s (1.45×) | 120.4 s (1.30×) |
//! | `jit-host` | **14.9 s (2.45×)** | **68.7 s (2.28×)** |
//!
//! Median of six **interleaved** reps at sixty seconds and three at four
//! minutes — one of each engine, in turn, round and round — because the
//! interpreter is the control and a control measured in a different sitting is
//! not one. Not merely good practice: this table's predecessor was taken on a
//! different host CPU, where the same binary varied by 12% between sweeps
//! twenty minutes apart, which was larger than most of the effects below.
//! Numbers from two sittings cannot be reconciled, only re-measured.
//!
//! All three end on the same guest state, byte for byte:
//! `state hash 0x267fac762c374054` at four minutes.
//! `tests/riscv_virt_engines.rs` asserts that equality on every commit, on a
//! cheaper guest.
//!
//! **The host code generator used to lose to the portable one**, at 0.50× the
//! interpreter. Three things fixed it, and none of them was the code it emits.
//!
//! **Blocks are chained.** [`Frontend::enter`] is the hook that allows it,
//! [`CHAIN`] is how far, and on this guest **86% of blocks are reached by
//! following a patched exit** — 43.2 million of 50.0 million over sixty
//! seconds of guest time, against a `chained` count that was previously zero
//! in every run. What that buys is not the hash lookup it skips; it is
//! everything around a four-instruction block that a one-block call had to
//! pay in full.
//!
//! **A compile stopped costing 144 µs.** The 256 MiB code buffer this engine
//! asks for was being `mprotect`ed end to end twice per compiled block —
//! 433 600 cycles a block, against 13 850 for the code generation it was
//! protecting. `jit::x86::buf` flips a page-sized window instead, and the same
//! sixty seconds of guest time went from **25.6 billion cycles in `mprotect`
//! to 1.3 billion**.
//!
//! **And a guest load stopped costing a call.** The last of `ROADMAP.md` §9's
//! four mechanisms — the software TLB, *inlined* — is reached from a hart now
//! that this one publishes a [`MemPlan`](crate::jit::MemPlan); [`FastMem`]
//! below is what it may cover and why. Over three seconds of this guest's boot
//! the backend serves **3 250 549 of 3 340 050 compiled loads inline, 97.3%**,
//! and the host instructions the whole run executes fall from 18.17 billion to
//! 16.09 billion. Set beside the run's fixed tail — the CLI hashes 512 MiB of
//! guest RAM when it ends, which is 7.76 billion of either figure and has
//! nothing to do with the engine — the emulation itself went from 10.42
//! billion instructions to 8.34, **20% fewer**. It is worth 13% of the wall
//! clock rather than 20% (78.9 s to 68.7 s over four minutes), which is the
//! usual gap between an instruction count and a clock: what was removed —
//! `pmp_allows`, the flat-view walk, `AddressSpace::read` — is branch-heavy
//! ALU work, and what replaced it is a dependent load out of an 8 KiB table.
//!
//! What is left is honest and worth knowing. The compiled path's *execution*
//! was never the problem — measured over the same run it costs 768 cycles a
//! block against the IR interpreter's 896, so it was ahead before compilation
//! was counted. A block here lifts to about forty-seven IR instructions and
//! compiles to 949 bytes of host code; 59 269 of them are compiled in sixty
//! seconds and none is refused. And what that profile said costs most was not
//! the load path at all: the PMP check every translation still made, and the
//! stores the backend deliberately did not inline.
//!
//! **Both are done now.** Measured the same way — `Hart::advance` taken
//! *inclusively* under callgrind, which is emulation and nothing else: no
//! machine build, no loaders, and not the 512 MiB state hash the CLI takes
//! when a run ends — over the same three seconds of the same guest:
//!
//! | | host instructions in `Hart::advance` |
//! | --- | --- |
//! | as the inlined load left it | 7.37 G |
//! | with the PMP scan memoized | 5.99 G (−18.8%) |
//! | with stores inlined as well | **5.25 G (−28.7%)** |
//!
//! **`pmp_allows` was a fifth of it**, and that was a surprise rather than a
//! plan: a linear scan of sixteen entries, each decoding an address register,
//! **265 host instructions a call over 5 515 181 calls** — one per guest
//! access *and* one per block `admit` lets through. `mmu`'s `PmpSpan`
//! memoizes that scan over the largest interval its answer is provably
//! constant on, one slot per privilege mode, thrown away when
//! `Csrs::pmp_gen` moves. The interpreter gains as much as the JIT does,
//! because the scan was on the path both take.
//!
//! **And a guest store stopped costing a call too.** **1 749 886 of 1 753 140
//! compiled stores — 99.8%** — are now the same inlined probe a load makes
//! plus one thunk that pays what moving the bytes did not: the tick, the
//! **live position**, the `RamStore`'s own dirty bitmap, a broken reservation,
//! and the guest-physical page the block cache invalidates translations on.
//! `jit::fast`'s `FastMem::store_plan` states what a store plan promises and
//! why it is a stronger promise than a load's; `Exec::refresh_shadow` is
//! where the store set is filled, and the PTE dirty bit an inlined store never
//! sets was set by the walk that filled it.
//!
//! What the profile says now, over that same three seconds: `jit::x86::rt`'s
//! flush thunk (13.3 M calls, 1.16 G — but most of that is the charges and
//! the boundaries it *replays*, which is work the interpreter does too, so the
//! call overhead in it is nearer 0.13 G), `admit`'s per-block entry
//! translation (0.68 G), the dispatcher itself (0.47 G), and the guest-slot
//! reads a lifted block still makes (8.4 M calls, 0.26 G). The largest call
//! *count* is now `get_slot`, and the flush emitted ahead of each one is the
//! other half of it.
//!
//! # What is checked at a block boundary rather than at an instruction
//!
//! **Pending interrupts**, and it is worth being exact about why that is
//! sound. Within a block nothing this hart does can raise one *unwatched*: a
//! CSR write, an `MRET`, a `WFI` and an `SFENCE.VMA` are all outside the
//! lifted subset and end the block; a **store** no longer ends the block
//! ([`Smc::HostGuard`]) and so asks the question itself, in [`IrHost::store`];
//! and the platform timer raises nothing when it is read — `time` is computed
//! at this hart's own position out of what the CLINT published
//! (`core::sched::LiveCounter`) and advances no device, and a CSR instruction
//! is outside the lifted subset in any case. What is left is a **load** from a
//! device that raises an interrupt as a side effect of being read.
//!
//! **That last sentence used to end "which nothing on a `virt` board does",
//! and it was wrong.** The CLINT does exactly that, and by design: it is a
//! lazily-advanced device (`ROADMAP.md` §4.2), so `MemOps::read` catches it up
//! to this hart's *live* position before it answers, and a comparator crossed
//! inside that catch-up drives `mtip` there and then. Ordinarily the
//! comparator is also where the round ends —
//! `Scheduler::natural_target` takes the soonest event a lazily-advanced
//! device has of its own — so the rise lands on a quantum boundary and both
//! engines see it in the same place. The window is a comparator the guest
//! moves **into the round that is already running**: `natural_target` was
//! computed when the round began and does not move, so the next read of
//! `mtime` crosses it. `mtip` then rises between two instructions of a lifted
//! block, where `Exec::step` would have taken the trap at the next one — and
//! the block ran on to its natural end, up to [`lift::MAX_INSNS`] instructions
//! later, with `mepc` naming the wrong instruction and the two engines on
//! different cycle counts for the rest of the run.
//!
//! [`IrHost::load`] closes it, and [`Host::hand_back`] is how the answer
//! reaches the boundary without [`IrHost::spent`] growing a second load. It is
//! the same *class* as the three A64 defects `docs/testing/long-run.md`
//! records — where a quantum ends, not what an instruction computes — and a
//! different mechanism: A64's generic timer is counted off the core's own
//! cycle counter, so the walk in [`admit`] could cross it; nothing on this
//! hart is driven off its tick count, and the raiser is a device on the other
//! side of a load.
//!
//! The interrupt check is asked **per block**, and that is unchanged by
//! chaining: [`admit`] runs it at every boundary, so a chain is as prompt as
//! the one-block calls it replaced. The **safe-point flag** is not, and that
//! is the price of chaining, stated rather than implied: `Hart::run_budget`
//! tests it between calls to [`advance`], so it used to be honoured within one
//! block and is now honoured within [`CHAIN`] of them. See that constant.
//!
//! # What is still not covered, and what would make it reachable
//!
//! **A sibling hart's IPI** — a store into another hart's `MSIP` — was the
//! hypothesis this was looked into for, and under
//! `ThreadingMode::Deterministic` it cannot be reached: the sibling only runs
//! in its own quantum, so the write lands while this hart is between quanta
//! and both engines see it at the next [`admit`]. Under
//! `ThreadingMode::Parallel` two harts really are inside the same round at
//! once and the wire really can move mid-block — but that mode gives up
//! reproducibility by construction and `Machine::state_hash` refuses in it, so
//! there is no oracle to diverge from. [`IrHost::load`] happens to cover the
//! `MSIP` case anyway, because a hart that *reads* anything in the CLINT
//! window asks the same question; a hart that reads nothing does not.
//!
//! **A page table in a device** was the other half of this, and it is closed
//! rather than argued away. [`admit`] asks `Exec::pending_interrupt` and
//! *then* charges the entry translation, so a walk between the two used to be
//! unwatched — the window A64's `admit` closes from the other side: there the
//! walk's own **ticks** cross a comparator, here the walk's own **reads**
//! reach a device. This paragraph used to end "a `virt` board puts page tables
//! in DRAM", which is a statement about what a *guest* does: `satp` is a
//! guest-written register, `mmu::root` masks its `PPN` and range-checks
//! nothing, and a descriptor read leaves through `AddressSpace::read` with
//! `MemAttrs::debug` clear. Point `satp` at `0x0200_0000` on
//! `machines/riscv-virt.machine` and the walk reads the **CLINT**, whose
//! constraints are `U32`..`U64` on natural alignment — the width of an Sv39
//! descriptor exactly — and which is lazily advanced, so answering drives
//! `mtip`. [`Admitted::leave`] carries the answer: [`admit`] re-asks the
//! predicate when — and only when — the translation charged, and
//! [`Host::hand_back`] retires the run's allowance so one instruction retires
//! and the boundary comes back, which is what `Exec::step` does with the same
//! fetch.
//!
//! # Self-modifying code, and the one case that is not covered
//!
//! A store from a **translated block** is reported through [`StoreLog`] and
//! drained by the dispatcher at the next boundary. A store from an
//! **interpreted instruction** — an `AMO`, an `SC`, anything outside the
//! subset — is reported through the same `Exec` field the interpreter fills,
//! and [`advance`] drains it the same way. Between them that is every byte
//! *this hart* writes, invalidated by guest-physical page, which is the
//! contract `jit::dispatch` states: a host accumulates the pages **it** wrote.
//!
//! Bytes written by something that is **not** this hart — a DMA engine filling
//! a page cache, another hart — are outside that contract and are not caught
//! here. The obvious hook is `FENCE.I`, which is the only notice RISC-V gives
//! that bytes one did not write are now code, and it was tried: it makes the
//! block cache useless. Linux issues one from `flush_icache_pte` on essentially
//! every executable page it maps and from `switch_mm` besides — **39 442 of
//! them in thirty seconds of guest time**, one per ~750 blocks executed, each
//! throwing the whole cache away before it could warm. Measured: 3.6 million
//! translations instead of 59 thousand, and a boot that took thirty-eight
//! times as long as the interpreter's.
//!
//! So it is not the hook, and the honest statement is that this is a **known
//! gap** rather than a solved problem: a guest that demand-pages an executable
//! off a virtio disk and runs it at a virtual address whose *physical* page
//! previously held other code, without any store from this hart in between,
//! can execute a stale translation. Closing it needs a write notification from
//! the address space for masters that are not the CPU — a `core::space` seam
//! that does not exist — not another architectural instruction.

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec;

use super::Timing;
use crate::core::error::{BusError, Result};
use crate::core::exec::{Exit, ExitMask};
use crate::core::sched::Stops;
use crate::core::space::{AddressSpace, MemAttrs, MemResult, MonitorSlot};
use crate::core::spin::Watch;
use crate::core::value::Width;
use crate::ir::{InsnStart, IrHost, MemOp, RegSlot, Stretch, verify};
use crate::jit::{
    BlockCache, DirtyPages, Dispatcher, Entry, Epoch, FastMem, Frontend, MemPlan, PAGE_MASK, Stop,
    StoreLog, Translation,
};

use super::Config;
use super::csr::{Lines, Priv, cause};
use super::exec::{Exec, State, Trap};
use super::lift::{self, Origin, PC, Shape, Smc};
use super::mmu::{self, Access};

/// How much of a block the frontend is allowed to swallow.
///
/// [`Shape::Trace`] is the dispatcher's shape: direct branches are merged, so
/// a loop unrolls into one translation and a guest register stays in a
/// temporary across the whole of it.
const SHAPE: Shape = Shape::Trace;

/// What a store does to the block it is in.
///
/// [`Smc::HostGuard`], because this hart can afford the better of the two
/// answers: it sees the guest-**physical** page of every store on the way into
/// [`StoreLog`], and [`Admitted::base`] is the physical page the entry
/// translation resolved to, so the comparison the policy needs is two numbers
/// this file already has.
///
/// [`Smc::EndBlock`] is what this hart shipped first, and what it cost is the
/// reason the policy exists — measured on twenty guest seconds of a real
/// riscv64 Linux boot, it bounded a block at **5.51** guest instructions
/// against a `MAX_INSNS` of 64, and every per-block cost in
/// `benches/riscv_linux_boot.rs`'s census was divided by that number.
/// `docs/platforms/riscv-virt.md` has the two profiles side by side.
const SMC: Smc = Smc::HostGuard;

/// How many blocks one [`advance`] may chain before it hands control back.
///
/// `ROADMAP.md` §9's second mechanism is a block cache *"with block chaining
/// (patch the exit jump directly to the successor)"*, and until
/// [`Frontend::enter`] existed this engine could not use it: a chained
/// successor would have skipped the entry translation every block owes, so the
/// dispatcher had to be driven one block at a time and `DispatchStats::chained`
/// was zero in every run of a real guest. It is not a hash lookup this buys
/// back — that was never the expensive part — it is everything *around* a
/// block: an `Exec`, a `Host` and its register-file copy in and out, a
/// `Lifter`, a cache resynchronisation and a trip through `Hart::run_budget`,
/// all of which a four-instruction block used to pay in full.
///
/// **What it costs is the safe point, and the new bound is stated rather than
/// implied.** `Hart::run_budget` tests `ROADMAP.md` §4.7's exit flag between
/// calls to [`advance`], so a raised flag used to be honoured within one block
/// — at most [`lift::MAX_INSNS`] guest instructions. It is now honoured within
/// at most `CHAIN` blocks, so **1 024 guest instructions**, and still within
/// what is left of the quantum's tick budget, because every block of the chain
/// is asked [`Host::spent`] before it runs and every boundary inside one is
/// asked it too.
/// `a_chain_is_bounded_by_the_stated_safe_point_number` asserts the block half
/// of that, and
/// `the_same_agreement_holds_over_budgets_a_block_leaves_part_way_through` the
/// tick half.
///
/// Sixteen rather than sixty-four because the curve is flat past it — the
/// per-block cost being amortized is a fixed overhead, so the second block of
/// a chain removes half of it and the sixteenth removes a fifteenth — and a
/// safe point is worth more than the last percent.
const CHAIN: usize = 16;

/// How many blocks this hart's cache holds before it evicts.
///
/// `jit::BlockCache`'s own default is 8 192, and a Linux guest wants more than
/// that: measured over four minutes of guest time, 8 192 gave **1 096 143
/// insertions against 1 079 470 evictions** — a working set thrashing a cache
/// too small to hold it, where every eviction is a re-lift and, with a host
/// code generator attached, a re-compile. At 65 536 the same run inserts 138
/// 290 and evicts 55 825, and the compiled path stops spending most of its
/// time in the compiler.
///
/// The number is a bound, not an allocation: a board whose guest has a small
/// working set never fills it.
const BLOCKS: usize = 65536;

/// How many *"there is no block at this PC"* answers are remembered.
///
/// Direct-mapped and keyed by the guest PC, exactly as the block cache is, and
/// sized with it so a resident block usually has a resident answer. A miss
/// costs one wasted lift, never a wrong decision.
const UNLIFTED_SLOTS: usize = 65536;

/// How big a host code buffer this hart asks for: 256 MiB.
///
/// `jit::x86`'s own default is one mebibyte, sized against *"a block compiles
/// to a few hundred bytes"*. A real guest says otherwise. A RISC-V block under
/// Linux is a handful of guest instructions — a store ends a block, and so does
/// every instruction outside the lifted subset — and lifts to about forty-seven
/// IR instructions, which this backend emits **949 bytes** of host code for
/// (measured over 59 269 compiles of a Linux boot). [`BLOCKS`] live blocks
/// therefore want about sixty mebibytes, and the buffer is append-only and
/// reclaimed only by a reset that throws every compiled block away, so
/// undersizing it is not a small cost: at one mebibyte it reset **2 626 times
/// in ten seconds of guest time** and compiled nineteen thousand blocks 886 000
/// times, and at 32 MiB it reset 111 times in four minutes. At 256 MiB a
/// four-minute boot writes about 225 MB and resets once.
///
/// The mapping is anonymous, so what is not written is not resident, and it is
/// only asked for at all by `engine = "jit-host"`. Asking for too much costs
/// address space and **nothing per compile** — that last part is new, and it is
/// why the number can stand: `jit::x86::buf` flips a page-sized window rather
/// than the whole mapping, so a bigger buffer no longer makes every `mprotect`
/// slower. It did, and the two together were the largest single cost in the
/// compiled engine.
#[cfg(any(
    all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
    all(
        feature = "jit-arm64",
        any(target_os = "linux", target_os = "macos"),
        target_arch = "aarch64"
    )
))]
const CODE_BUFFER: u64 = 256 << 20;

/// How many wasm modules `engine = "jit-wasm"` keeps resident.
///
/// A module per block, bounded with eviction because `ROADMAP.md` §11.4 asks
/// for that and because an embedder's module table is not free memory. Sized
/// well below [`BLOCKS`] deliberately: this is the *compiled* working set, and
/// a block that falls out of it costs one recompile and no wrong answer.
#[cfg(feature = "jit-wasm")]
const MODULES: usize = 8192;

// ---------------------------------------------------------------------------
// What a hart keeps between blocks
// ---------------------------------------------------------------------------

/// This hart's translation state: the dispatcher, and the PCs there is no
/// block at beside it.
///
/// **Derived state in the strict sense** (`ROADMAP.md` §4.5): never
/// serialized, and thrown away by a reset, by a snapshot restore and by a
/// debugger overwriting the CSR file. That is also what makes a snapshot
/// interchangeable between any two engines — there is nothing engine-specific
/// in one to interchange.
#[derive(Debug)]
pub(super) struct Jit {
    disp: Dispatcher,
    unlifted: Unlifted,
    retired: u64,
    interpreted: u64,
    /// Translations an *interpreted* store invalidated.
    ///
    /// Counted here rather than read off `DispatchStats::smc`, which only sees
    /// what a **block** wrote: the dispatcher drains [`StoreLog`] itself and
    /// never learns about [`drain`], so a statistic that read only its counter
    /// would report zero however well the other half worked. `cpu::arm::a64`
    /// found that with a mutation pass, and this hart carries the split for
    /// the same reason.
    smc: u64,
}

/// What this hart's translated engine has done.
///
/// A statistic and never a behaviour — the engines are indistinguishable to
/// the guest — but a per-block cost cannot be attributed without the number it
/// is divided by, and until `benches/riscv_linux_boot.rs` there was nowhere on
/// this core to read **guest instructions per block** from: `Jit` kept the
/// two dispatcher totals, and the retired count went straight into the
/// architectural `minstret`, which counts interpreted instructions too.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Blocks executed.
    pub blocks: u64,
    /// Blocks executed as host code rather than interpreted IR.
    pub compiled: u64,
    /// Blocks reached by following a patched exit rather than a lookup.
    pub chained: u64,
    /// Distinct blocks lifted.
    pub translated: u64,
    /// Translations a store from a **block** invalidated, through
    /// [`StoreLog`].
    pub smc: u64,
    /// Translations a store from an **interpreted instruction** invalidated,
    /// through `drain`.
    ///
    /// Separate from [`Stats::smc`] because they are separate mechanisms on
    /// separate paths, and a single total lets either of them stop working
    /// while the other keeps the number above zero.
    pub smc_interpreted: u64,
    /// Guest instructions that retired **inside** a block.
    pub retired: u64,
    /// Guest instructions the interpreter executed, one per call.
    pub interpreted: u64,
    /// Compiled loads served from an **inlined** software-TLB probe, with no
    /// call back into this hart's memory path.
    pub fast_loads: u64,
    /// Compiled stores served the same way.
    pub fast_stores: u64,
    /// Under `engine = "jit-wasm"`: modules a **host** engine instantiated.
    ///
    /// Zero everywhere the reference executor is the only thing that can run
    /// one, which is every native host — `jit::wasm::embed` has the argument.
    /// Separate from [`compiled`](Stats::compiled) because a host engine may
    /// refuse a module it is offered and the block still runs; the difference
    /// is the only place that refusal is visible.
    pub wasm_instantiated: u64,
    /// Under `engine = "jit-wasm"`: blocks entered **in** one of those.
    ///
    /// The number `ROADMAP.md` §11.4 is ultimately about. A browser run whose
    /// hash matches the interpreter's but whose count here is zero has proved
    /// nothing about this backend, which is why `web/check.mjs` reads it.
    pub wasm_embedded: u64,
}

impl Jit {
    /// A fresh engine.
    ///
    /// `engine` says which backend to attach. A build or a host without the
    /// one asked for gets the portable backend instead, which is not a failure
    /// and not a different guest (`ROADMAP.md` §9, "Backends") — the same
    /// fallback for all three, so a machine file is portable and a
    /// measurement is not silently of something else.
    pub(super) fn new(engine: super::Engine) -> Jit {
        let disp = Dispatcher::with_cache(BlockCache::with_capacity(BLOCKS));
        #[cfg(any(
            all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
            all(
                feature = "jit-arm64",
                any(target_os = "linux", target_os = "macos"),
                target_arch = "aarch64"
            )
        ))]
        let disp = match (engine == super::Engine::JitHost)
            .then(|| crate::jit::host::Engine::with_capacity(CODE_BUFFER))
            .flatten()
        {
            Some(host) => disp.with_backend(host),
            None => disp,
        };
        // Not gated on a target: `jit::wasm` emits bytes and executes them in
        // safe Rust, so it is available wherever the feature is (`jit::wasm`,
        // "The five files").
        #[cfg(feature = "jit-wasm")]
        let disp = if engine == super::Engine::JitWasm {
            disp.with_wasm(crate::jit::wasm::Engine::with_capacity(MODULES))
        } else {
            disp
        };
        let _ = engine;
        Jit {
            disp,
            unlifted: Unlifted::new(),
            retired: 0,
            interpreted: 0,
            smc: 0,
        }
    }

    /// Throw every translation away.
    pub(super) fn flush(&mut self) {
        self.disp.cache_mut().flush();
        self.unlifted.clear();
    }

    /// The whole census: what the dispatcher counted, and what this file
    /// counted beside it.
    pub(super) fn stats(&self) -> Stats {
        let s = self.disp.stats();
        Stats {
            blocks: s.blocks,
            compiled: s.compiled,
            chained: s.chained,
            translated: s.translated,
            smc: s.smc,
            smc_interpreted: self.smc,
            retired: self.retired,
            interpreted: self.interpreted,
            fast_loads: self.fast().0,
            fast_stores: self.fast().1,
            wasm_instantiated: self.wasm().0,
            wasm_embedded: self.wasm().1,
        }
    }

    /// What the wasm backend's host embedder took and ran, if there is one.
    fn wasm(&self) -> (u64, u64) {
        #[cfg(feature = "jit-wasm")]
        {
            self.disp
                .wasm()
                .map(crate::jit::wasm::Engine::stats)
                .map_or((0, 0), |s| (s.instantiated, s.embedded))
        }
        #[cfg(not(feature = "jit-wasm"))]
        (0, 0)
    }

    /// What the host code generator's inlined probes served, if there is one.
    fn fast(&self) -> (u64, u64) {
        #[cfg(any(
            all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
            all(
                feature = "jit-arm64",
                any(target_os = "linux", target_os = "macos"),
                target_arch = "aarch64"
            )
        ))]
        {
            self.disp
                .backend()
                .map(crate::jit::host::Engine::stats)
                .map_or((0, 0), |s| (s.fast_loads, s.fast_stores))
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
            (0, 0)
        }
    }

    /// Whether this engine can use a [`mmu::Tlb`] shadow.
    ///
    /// Only the host code generator inlines a load ([`FastMem`]); the portable
    /// backend calls [`IrHost::load`] for every access, so a shadow attached
    /// for it would be filled and never read. The shadow is not free — a fill
    /// probes the flat view — so it is asked for by the one engine that reads
    /// it, and a `jit-host` that fell back to the portable backend — no
    /// `jit::host` backend for this target — does not ask.
    pub(super) fn wants_shadow(&self) -> bool {
        #[cfg(any(
            all(feature = "jit-x86", target_os = "linux", target_arch = "x86_64"),
            all(
                feature = "jit-arm64",
                any(target_os = "linux", target_os = "macos"),
                target_arch = "aarch64"
            )
        ))]
        {
            self.disp.backend().is_some()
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
            false
        }
    }
}

/// A direct-mapped table of the `(pc, key)` pairs there is **no block** at.
///
/// One job, and it is about not paying for the same answer twice: the
/// instruction at that PC is outside the lifted subset, so there is nothing to
/// translate and the interpreter should be reached directly. Without it every
/// `amoadd`, every `csrrw` and every `ecall` costs a dispatcher round trip and
/// a fresh [`lift::lift`] that fails at its first instruction — measured at
/// **42 million wasted lifts** in four minutes of guest time on a Linux boot,
/// against 1.1 million real ones, because RISC-V atomics are not in the subset
/// and a kernel is full of them.
///
/// It used to hold a *number* as well — the most ticks the block at that PC
/// could charge, computed once where the block was lifted because walking a
/// block's ops costs more than running the compiled block does. [`Host::spent`]
/// retired the guard that number was for, so the only answer left is the
/// negative one, and recording only negatives means a positive answer can no
/// longer evict a negative one from the slot they share.
///
/// It is discarded whenever a guest write invalidates a translation, because
/// the bytes it was an answer about may be different now.
#[derive(Debug)]
struct Unlifted {
    slots: Box<[Slot]>,
}

#[derive(Debug, Clone, Copy, Default)]
struct Slot {
    pc: u64,
    key: u64,
    live: bool,
}

impl Unlifted {
    fn new() -> Unlifted {
        Unlifted {
            slots: vec![Slot::default(); UNLIFTED_SLOTS].into_boxed_slice(),
        }
    }

    /// The low bit of a guest PC is always zero, so it carries nothing.
    #[inline]
    fn index(pc: u64) -> usize {
        ((pc >> 1) as usize) & (UNLIFTED_SLOTS - 1)
    }

    /// Whether the last lift at this `(pc, key)` produced nothing.
    #[inline]
    fn holds(&self, pc: u64, key: u64) -> bool {
        let slot = &self.slots[Unlifted::index(pc)];
        slot.live && slot.pc == pc && slot.key == key
    }

    #[inline]
    fn note(&mut self, pc: u64, key: u64) {
        self.slots[Unlifted::index(pc)] = Slot {
            pc,
            key,
            live: true,
        };
    }

    fn clear(&mut self) {
        self.slots.fill(Slot::default());
    }
}

/// What names a block besides its guest PC: the world it was lifted in.
///
/// [`Origin::of`] answers this from `satp` and `Csrs::translation_gen`, and
/// under a real operating system that counter is **the wrong one** — not
/// unsound, but so pessimistic that the cache stops working. It is bumped by
/// every `SRET` and `MRET` and by every `sstatus` write, because `SUM`, `MXR`
/// and `MPRV` change what a translation *permits* and the hart's own TLB is
/// tagged with it. Linux returns from a trap thousands of times per
/// millisecond, so a block cache keyed on it misses every time, re-lifts
/// sixty-four instructions, and is slower than the interpreter it replaced.
/// Measured: a `riscv-virt` Linux boot ran four times slower under the JIT
/// than under the interpreter until this was keyed differently.
///
/// What actually names a block is the **physical page its bytes came from**,
/// which the entry translation has just resolved:
///
/// * a different mapping means different bytes, a different physical page and
///   a different key, so a stale block cannot be served;
/// * the same physical page with its bytes rewritten is caught by the block
///   cache's own self-modifying-code invalidation, which is *already* by
///   physical page;
/// * the same physical page with changed permissions is caught by the entry
///   translation, which is redone on every execution and faults before the
///   block runs;
/// * every access inside the block translates live, through the hart's MMU.
///
/// So this is strictly *more* precise than the generation rather than less: it
/// distinguishes exactly what decides the block's meaning and nothing else. It
/// rides in [`Origin::Paged`]'s field because that is the sanctioned encoder
/// for a block key ([`lift::key`]), and a second encoding of the same bits is
/// how two of them drift apart.
const fn key_origin(translating: bool, phys: u64) -> Origin {
    if translating {
        Origin::Paged {
            generation: phys >> 12,
        }
    } else {
        // Bare: the guest PC *is* the physical address, so the PC half of the
        // cache key already carries everything the page would.
        Origin::Bare
    }
}

// ---------------------------------------------------------------------------
// Admitting a block
// ---------------------------------------------------------------------------

/// What entering a block resolved to, once it is going to run.
///
/// The entry translation names the block ([`key_origin`]) and bounds what the
/// lifter may read, so it is carried rather than recomputed.
#[derive(Debug, Clone, Copy)]
struct Admitted {
    origin: Origin,
    key: u64,
    /// The virtual page the entry PC is on, and the physical page it resolved
    /// to. A block never leaves that page, so one translation covers every
    /// byte the lifter may read.
    page: u64,
    base: u64,
    /// Whether the **entry translation itself** raised an interrupt, so this
    /// block must leave at its first guest instruction boundary.
    ///
    /// [`admit`]'s two halves are asked in this order and cannot be swapped:
    /// the interrupt question decides whether a block runs at all, and the
    /// translation is what names it. So there is a window between them, and a
    /// page-table walk lives in it — see [`admit`]'s own docs for why this
    /// answer is only ever computed when a walk actually happened.
    leave: bool,
    /// The privilege mode and `Csrs::translation_gen` the entry translation
    /// was made under: with [`Admitted::page`], everything that tags the
    /// fetch entry it hit or filled. What [`again`] compares.
    mode: Priv,
    generation: u64,
}

/// Whether a block may run at `pc`.
#[derive(Debug)]
enum Admit {
    /// It may.
    Ready(Admitted),
    /// It may not, and the reason is one the interpreter answers: a pending
    /// interrupt, a stalled `WFI`, or an instruction outside the lifted
    /// subset.
    Interpret,
    /// The entry fetch itself faulted.
    Trap(Trap),
}

/// Everything a block owes before it runs — for the first block of a run and
/// for every chained successor alike, which is the whole point of it being one
/// function.
///
/// Two things happen here and the order is load-bearing.
///
/// **The interrupt check first.** A pending interrupt, a stalled `WFI` and an
/// instruction outside the lifted subset are all the interpreter's, and
/// `Exec::step` is how each is taken. Asking first is not an optimization:
/// `step` takes the trap, and a block run instead would take it up to
/// sixty-four instructions late. Asking it *per block* rather than per run is
/// what keeps a chained run indistinguishable from a sequence of one-block
/// ones: a store into the CLINT or the PLIC hands the run's allowance back
/// from [`IrHost::store`], so the block leaves at the boundary after it and
/// the interrupt it raises is seen here.
///
/// **Then the entry fetch translation**, charged exactly as the interpreter's
/// first fetch charges it, and performed on every execution rather than at
/// lift time, because a cached block must cost what an uncached one cost. Two
/// bytes is the low halfword's width: `exec::fetch` translates for that first,
/// and translates again for the high half, which then hits. It is also what
/// *names* the block, which is why the lookup below comes after it.
///
/// There used to be a third — the budget guard — and [`Host::spent`] is what
/// removed it: a block no longer has to prove that its worst case fits what is
/// left of the caller's ticks, because a block that overruns leaves at a guest
/// instruction boundary instead.
///
/// # The window between the two, and [`Admitted::leave`]
///
/// The order above means the interrupt inputs are looked at and *then* the
/// entry translation runs, so anything the translation does to those inputs
/// happens after the last look. A translation that hits the TLB does nothing
/// at all — but a **miss walks the page tables**, and a page-table read is an
/// ordinary physical access that the address space answers however the board
/// decided: put a page table over a lazily-advanced device and the walk is a
/// device read, which is exactly the thing [`IrHost::load`] had to start
/// asking about. `mtip` would then rise between `Exec::pending_interrupt` and
/// the first instruction of the block, and the block would run to its natural
/// end with nobody having looked again.
///
/// `riscv.clint` is that device on the shipped board: it takes an eight-byte
/// naturally-aligned read, which is what an Sv39 descriptor read is, and
/// `satp` is the guest's. A64 reached the same window from the other side,
/// where the walk's own *ticks* cross the generic timer's comparator, and its
/// `admit` now carries the identical flag.
///
/// Closing it costs one comparison of `Exec::used` against itself, because
/// **only a walk charges**: on a hit, on a bare-mode hart and on every block
/// whose page is already in the fetch set, the count is unchanged and the
/// interpreter's predicate is never asked a second time.
///
/// # The one exit that is still not covered
///
/// [`Admitted::leave`] answers for a block that runs. It cannot answer for the
/// third way out of this function: a **known-unliftable PC on a cold page**,
/// where the walk happens, raises, and then `unlifted.holds` sends the
/// instruction to `Exec::step` — whose own first act is to take the pending
/// interrupt, so the instruction never runs and `mepc` names it rather than
/// its successor. An interpreted hart would have run it: its `step` looked at
/// the wire *before* its fetch charged the walk.
///
/// It is the same window with the same reachability — the walk still has to
/// read a device — and closing it needs something this file does not have:
/// a way to ask `Exec` for one step with the interrupt check already
/// discharged. `Exec::step` cannot simply stop asking, because it is also the
/// whole of the interpreted engine.
fn admit(cfg: &Config, unlifted: &Unlifted, exec: &mut Exec<'_>, pc: u64) -> Admit {
    if exec.pending_interrupt().is_some() || exec.st.wfi {
        return Admit::Interpret;
    }
    let mode = exec.st.csrs.priv_mode;
    let generation = exec.st.csrs.translation_gen;
    let translating = mmu::translation_active(&exec.st.csrs, mode);
    let charged = exec.used;
    let phys = match exec.translate(pc, Access::Fetch, 2) {
        Ok(phys) => phys,
        Err(trap) => return Admit::Trap(trap),
    };
    // A walk, and only a walk, can have moved the answer above — and the end
    // of the budget, which the interpreter asks about at the fetch the walk
    // was for (`Exec::settle`). The run's allowance takes it from the exec.
    let walked = exec.used != charged;
    if walked {
        exec.settle();
    }
    let leave = walked && exec.pending_interrupt().is_some();
    let origin = key_origin(translating, phys);
    let key = lift::key(cfg, origin, SHAPE, SMC);

    // Known unliftable: the interpreter takes this instruction, and reaching
    // it without a lift that fails at its first instruction is the whole point
    // of remembering it.
    if unlifted.holds(pc, key) {
        return Admit::Interpret;
    }

    Admit::Ready(Admitted {
        origin,
        key,
        page: pc & !PAGE_MASK,
        base: phys & !PAGE_MASK,
        leave,
        mode,
        generation,
    })
}

/// What [`again`] says about a chained boundary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Again {
    /// [`admit`] would answer [`Admit::Ready`] with the [`Admitted`] this
    /// run already holds, and would charge nothing to say so.
    Same,
    /// [`admit`] would answer [`Admit::Interpret`], and would charge nothing
    /// to say so.
    Interpret,
    /// Not decided here: ask [`admit`].
    Ask,
}

/// [`admit`], for a boundary that changed nothing it reads — answered without
/// the translation, the key and the record.
///
/// The successor of a direct branch is usually on the page its predecessor was
/// fetched from, and then everything [`admit`] computes is what it computed
/// one block ago. This is that observation with every input it depends on
/// compared rather than assumed, so that it is an **equality with [`admit`]**
/// and not an approximation of it — a test below holds the two against each
/// other, and one more per condition shows that condition alone defeats it.
///
/// `at` must be what [`admit`] answered **earlier in this same run**, with
/// nothing but blocks executed since. What each comparison is for:
///
/// * **The page.** A different page is a different translation.
/// * **The privilege mode and the translation generation.** With the page
///   they are the whole tag of the fetch entry `at`'s translation hit or
///   filled — `mmu::Tlb::lookup` compares the page, the mode, the generation
///   and the ASID, and the ASID is a field of `satp`, a write to which moves
///   the generation. The same counter covers `SFENCE.VMA`, `mstatus`,
///   `sstatus`, an `xRET` and every PMP write (`Csrs::bump_pmp`), and the mode
///   and `satp` between them decide whether translation is on at all. Nothing
///   a block does moves either — every CSR access, `xRET` and `SFENCE.VMA`
///   is outside the lifted subset — so on today's frontend both compares
///   always pass; they are here so that the shortcut's correctness does not
///   rest on that list staying as it is.
/// * **A pending interrupt and a stalled `WFI`**, asked exactly as [`admit`]
///   asks them and before anything else it would do.
/// * **PMP**, which `Exec::translate` asks about the two bytes at the PC
///   rather than about the page, because a region may be smaller than one.
///   The same page is therefore not the same answer, and it is asked again —
///   through the span memo `Exec::translate` asks through, so on the same
///   span it is a compare and a bit test. A refusal is [`admit`]'s to raise.
/// * **The unliftable table**, under the key `at` carries, because the PC is
///   new even though the page is not.
///
/// # Why the translation it skips would have hit
///
/// A hit charges nothing and changes nothing but `mmu::Tlb`'s hit counter,
/// which is a statistic; so skipping one is unobservable, and skipping a
/// *miss* would not be — the walk is ticks, and on a board with a page table
/// over a device it is a device read. The entry is there because `at`'s
/// translation put it there or found it there, and between that moment and
/// this one **no other fetch translation has run**: within a run the only
/// caller of `Exec::translate` for a fetch is [`admit`], every `admit` that
/// answers [`Admit::Ready`] replaces `at`, and one that answers anything else
/// ends the run. A block's own accesses are loads and stores, which
/// `mmu::Tlb` keeps in two other sets, and nothing flushes a TLB from inside
/// a run. With translation off there is no entry and no walk either: the
/// fetch translation is the identity and PMP is the whole of it.
///
/// So [`Admitted::leave`] is `false` for this boundary whatever it was for
/// the last one — only a walk can set it — and the caller has nothing to
/// hand back.
#[inline]
fn again(at: &Admitted, unlifted: &Unlifted, exec: &mut Exec<'_>, pc: u64) -> Again {
    if pc & !PAGE_MASK != at.page
        || exec.st.csrs.priv_mode != at.mode
        || exec.st.csrs.translation_gen != at.generation
    {
        return Again::Ask;
    }
    if exec.pending_interrupt().is_some() || exec.st.wfi {
        return Again::Interpret;
    }
    if !exec.pmp_allows_fetch(at.base | (pc & PAGE_MASK)) {
        return Again::Ask;
    }
    if unlifted.holds(pc, at.key) {
        return Again::Interpret;
    }
    Again::Same
}

// ---------------------------------------------------------------------------
// One step of the run loop
// ---------------------------------------------------------------------------

/// Execute a chain of blocks, or — where a block would be wrong — nothing, and
/// leave the instruction to the interpreter.
///
/// Reports the bus accesses charged and the [`Exit`] the step produced, in the
/// same currency and with the same meaning as `Hart::step_to_exit`, so a run
/// loop cannot tell which engine it is driving.
///
/// `remaining` is what is left of the caller's budget, and it is the hart's
/// tick allowance rather than advice: [`Host::spent`] compares it against
/// `Exec::used` at every guest instruction boundary but a block's first and an
/// exit, and a block that has spent it leaves there — at the same instruction
/// an interpreted hart would have stopped at, with the same `State::debt`.
///
/// `stops` is what an access asks whether it moved the end of the budget in
/// (`Exec::settle`), and the third number returned is the allowance as that
/// left it: `remaining` unless an access reached a lazily-advanced device that
/// now has an event inside the budget. The interpreter asks after the same
/// accesses and lowers the same allowance, and [`Host::spent`] reads the
/// lowered one ([`Host::settled`]), so a block leaves at the boundary an
/// interpreted hart would have stopped at.
///
/// # Panics
///
/// If a lifted block reaches an op the IR backend does not implement. That is
/// not a guest condition and not a host condition — it is this crate's own
/// frontend emitting something its own backend cannot execute — and the
/// architectural state at that point is not reconstructible, so it is reported
/// loudly rather than papered over.
#[allow(clippy::too_many_arguments)]
pub(super) fn advance(
    jit: &mut Jit,
    state: &mut State,
    tlb: &mut mmu::Tlb,
    space: &Arc<AddressSpace>,
    cfg: &Config,
    lines: &Lines,
    exits: ExitMask,
    monitor: Option<&MonitorSlot>,
    timing: &Timing,
    spin: &mut Watch,
    stops: Option<&Stops>,
    remaining: u64,
) -> (u64, Option<Exit>, u64) {
    let Jit {
        disp,
        unlifted,
        retired,
        interpreted,
        smc,
    } = jit;
    let mut exec = Exec::new(state, tlb, space, cfg, lines, exits, monitor)
        .with_timing(timing)
        .with_spin(spin)
        .with_stretch(0, stops, remaining, 0);
    let pc = exec.st.pc;

    // The entry work for the *first* block, done here rather than through
    // [`Frontend::enter`], because the overwhelmingly common answer on a real
    // guest is "not a block at all" — an `amoadd`, a `csrrw`, an `ecall`,
    // forty-two million of them in four minutes — and reaching the interpreter
    // for one should not cost a frontend, a host and a dispatcher round trip.
    // The dispatcher's first `enter` is then a no-op; see `Lifter::admitted`.
    let at = match admit(cfg, unlifted, &mut exec, pc) {
        Admit::Ready(at) => at,
        Admit::Interpret => return interpret(interpreted, smc, disp, unlifted, exec),
        Admit::Trap(trap) => return deliver(smc, disp, unlifted, exec, trap, pc, pc),
    };

    let mut front = Lifter {
        cfg,
        at,
        space,
        // Lifting reads *ahead* of the guest: up to sixty-four instructions it
        // has not asked for. A fetch is an ordinary access and a read-ahead is
        // not, so this is the one place in the core that reads guest memory
        // the way a debugger does — CLAUDE.md's "a debugger read must not pop
        // a FIFO" is exactly the hazard, and a NOR bank in its command state
        // is exactly the device. Nothing about the *translation* is relaxed:
        // that happened above, through the fetch path, with its walk and its
        // accessed bit.
        //
        // What a debug read does relax is the **mapping's** `Perms::EXEC`, and
        // deliberately — `MemAttrs::read_perm` will not ask for it when
        // `MemAttrs::debug` is set. `Lifter::translate` therefore asks for it
        // separately rather than through these attributes.
        attrs: MemAttrs::DEBUG.with_requester(cfg.requester),
        unlifted,
        admitted: true,
        entry_trap: None,
        rejected: None,
    };

    // `admit`'s walk may already have moved the end in.
    let room = exec.room();
    let mut host = Host::new(&mut exec, pc, room, front.at.base);
    if front.at.leave {
        // The entry translation walked, and the walk raised the wire. One
        // instruction retires and the run hands the boundary back, which is
        // what `Exec::step` does: it charges the fetch, runs the instruction,
        // and takes the trap on its next call.
        host.hand_back();
    }
    let run = match disp.run(&mut front, &mut host, pc, CHAIN) {
        Ok(run) => run,
        // The only refusal this frontend has is an RV32 configuration, which
        // the property reader rejects before a hart is built. Degrade rather
        // than fail the machine (`ROADMAP.md` §9).
        Err(_) => {
            drop(host);
            let Lifter { unlifted, .. } = front;
            return interpret(interpreted, smc, disp, unlifted, exec);
        }
    };
    let Host {
        slots, trap, mark, ..
    } = host;
    let Lifter {
        unlifted,
        entry_trap,
        rejected,
        ..
    } = front;
    debug_assert!(
        rejected.is_none(),
        "the RISC-V frontend emitted a block the verifier rejects: {rejected:?}"
    );

    if run.blocks == 0 {
        // Nothing executed: the instruction at `pc` is outside the lifted
        // subset, and `Frontend::translate` has just recorded that so the next
        // pass skips straight to here. The interpreter takes it, and its own
        // fetch translation now hits the TLB the translation above filled — so
        // what it charges is what a purely interpreted hart would have
        // charged.
        return interpret(interpreted, smc, disp, unlifted, exec);
    }

    *retired = retired.wrapping_add(run.insns as u64);

    // Every retired instruction, back into the architectural register file.
    // `x0` is hard-wired: the frontend never binds it, and forcing it here
    // costs one store and removes the question.
    exec.st.x[1..32].copy_from_slice(&slots[1..32]);
    exec.st.x[0] = 0;
    if exec.st.csrs.mcountinhibit & 0b100 == 0 {
        exec.st.csrs.minstret = exec.st.csrs.minstret.wrapping_add(run.insns as u64);
    }

    match run.stop {
        Stop::Fault(fault) => {
            // The block stopped *at* the faulting instruction with the
            // architectural state that instruction should see — which is what
            // `differential::precise_state` asserts, and why nothing is
            // reconstructed here. The trap is the one the memory path raised,
            // carrying the cause and the `mtval` the interpreter would carry.
            let trap = trap.unwrap_or(Trap {
                cause: cause::LOAD_ACCESS,
                tval: fault.pc,
            });
            let next = mark.map_or(fault.pc, |m| m.1);
            deliver(smc, disp, unlifted, exec, trap, fault.pc, next)
        }
        Stop::Unsupported { op, at } => panic!(
            "the RISC-V frontend emitted {op} at index {at}, which the IR backend cannot execute"
        ),
        // A chained boundary whose entry fetch faulted. The instruction at
        // `run.pc` has not started, so its own PC is both where the trap is
        // taken and where it resumes — the same pair the prologue's `deliver`
        // above passes, and the same one `Exec::step`'s fetch would produce.
        Stop::Declined if entry_trap.is_some() => {
            let trap = entry_trap.expect("just tested");
            deliver(smc, disp, unlifted, exec, trap, run.pc, run.pc)
        }
        // A chained boundary the frontend declined, and a block whose lift
        // produced nothing: both mean the instruction at `run.pc` is one the
        // **interpreter** has to take, and it is taken here rather than after
        // a return to the run loop.
        //
        // # Why it cannot wait for the next call
        //
        // [`Frontend::enter`] has already charged that instruction's entry
        // fetch translation through [`admit`] — an Sv39 walk, on a TLB miss,
        // which is three descriptor reads and three ticks. Returning here
        // leaves those charged with *nothing of that instruction executed*,
        // and `Hart::run_budget` then tests `used < allowance` in exactly that
        // window. The interpreter has no such window: `Exec::step` charges the
        // walk, the fetch and the operation inside one call, so its budget
        // test stands in front of all three. A quantum whose allowance runs
        // out in that gap therefore ends on a **different instruction** on the
        // two engines — the interpreter runs it, the translated hart stops in
        // front of it — and `State::debt`, which `Machine::state_hash` covers,
        // parts with them.
        //
        // Measured on `declining_hart` before this arm existed: the declined
        // boundary at virtual `0x1000` costs three ticks of walk, and a sweep
        // of consecutive budgets reports `pc` `0x1004` interpreted against
        // `0x1000` translated, `cycles` short by two and `debt` short by two —
        // the two being what is left of the interpreter's five-tick step once
        // the walk has already been paid for. The same shape
        // `cpu::x86::engine` parted on 112 s into a Debian boot, and the
        // reason `cpu::arm::a64::engine` has this arm too.
        //
        // Both arms are reached only with [`Host::spent`] **false**:
        // `jit::dispatch` asks it at every block boundary before it calls
        // `Frontend::enter`, so a boundary that got as far as being charged is
        // a boundary an interpreted hart would have started an instruction at.
        // It costs nothing else — the instruction was going to be interpreted
        // by the next `advance` anyway, which is what [`admit`] answers
        // `Admit::Interpret` for, one dispatcher round trip earlier.
        Stop::Declined | Stop::Untranslatable { .. } => {
            exec.st.pc = cfg.xlen.trunc(run.pc);
            interpret(interpreted, smc, disp, unlifted, exec)
        }
        // `Budget` ends a full chain and `Spent` a block that left part-way
        // through because the hart's ticks ran out; both leave the guest at
        // `run.pc` for the run loop to pick up, and neither has charged
        // anything at that boundary — `jit::dispatch` asks the chain budget and
        // [`Host::spent`] *before* `Frontend::enter`, which is what makes the
        // arm above a different case rather than the same one. `Spent` needs no
        // arm of its own for that reason: the state is published from the
        // boundary's live map and `run.pc` is the guest instruction that has
        // not started, which is what this arm already does. `Exit` cannot
        // happen: no safe-point flag is given to the dispatcher, because the
        // run loop above checks it between calls.
        _ => {
            exec.st.pc = cfg.xlen.trunc(run.pc);
            let used = exec.used;
            drain(smc, disp, unlifted, &mut exec);
            (used.max(1), None, exec.room())
        }
    }
}

/// Interpret one instruction, and tell the block cache what it wrote.
fn interpret(
    interpreted: &mut u64,
    smc: &mut u64,
    disp: &mut Dispatcher,
    unlifted: &mut Unlifted,
    mut exec: Exec<'_>,
) -> (u64, Option<Exit>, u64) {
    *interpreted = interpreted.wrapping_add(1);
    let used = exec.step();
    let exit = exec.take_exit();
    drain(smc, disp, unlifted, &mut exec);
    (used, exit, exec.room())
}

/// Take a trap the block or the entry fetch raised, exactly as `Exec::step`
/// takes one: out of the hart when the mask says so, into the guest's handler
/// otherwise.
fn deliver(
    smc: &mut u64,
    disp: &mut Dispatcher,
    unlifted: &mut Unlifted,
    mut exec: Exec<'_>,
    trap: Trap,
    at: u64,
    next: u64,
) -> (u64, Option<Exit>, u64) {
    exec.this_pc = at;
    exec.next_pc = next;
    let out = match exec.exit_for(&trap) {
        Some(exit) => {
            exec.st.pc = exec.cfg.xlen.trunc(exit.resume_pc());
            Some(exit)
        }
        None => {
            exec.enter_trap(trap, false);
            exec.st.pc = exec.next_pc;
            None
        }
    };
    let used = exec.used;
    drain(smc, disp, unlifted, &mut exec);
    (used.max(1), out, exec.room())
}

/// Hand what an interpreted instruction wrote to the block cache.
///
/// The block path reports its stores through [`StoreLog`] and the dispatcher
/// drains those itself; this is the other half, for every instruction outside
/// the lifted subset — an `AMO`, an `SC`, a byte written by a trap handler
/// running through the interpreter.
fn drain(smc: &mut u64, disp: &mut Dispatcher, unlifted: &mut Unlifted, exec: &mut Exec<'_>) {
    let mut hit = 0usize;
    for &addr in &exec.wrote[..exec.wrote_n as usize] {
        hit += disp.cache_mut().note_write(addr, 1);
    }
    exec.wrote_n = 0;
    *smc = smc.wrapping_add(hit as u64);
    if hit > 0 {
        // A page a translation came from has changed, so every answer in
        // [`Unlifted`] may have changed with it — an instruction that was
        // outside the subset can have been overwritten by one that is not.
        // Clearing the lot is a blunt answer to a rare event: eight thousand
        // of these in four minutes of guest time, against three hundred
        // million blocks.
        unlifted.clear();
    }
}

// ---------------------------------------------------------------------------
// The frontend
// ---------------------------------------------------------------------------

/// The RISC-V half of the dispatcher's contract, over a real hart.
struct Lifter<'a> {
    cfg: &'a Config,
    /// What the current block's entry resolved to — replaced at every
    /// boundary by [`Lifter::enter`], because a chained successor is on its
    /// own page, under its own key.
    at: Admitted,
    space: &'a AddressSpace,
    attrs: MemAttrs,
    unlifted: &'a mut Unlifted,
    /// Whether [`advance`]'s prologue has already admitted the entry PC, so
    /// the dispatcher's first `enter` neither translates nor charges twice.
    /// Consumed by the first call and false ever after.
    admitted: bool,
    /// A trap raised by a *chained* boundary's entry fetch. The prologue's own
    /// trap never lands here — it is delivered before a dispatcher exists.
    entry_trap: Option<Trap>,
    /// The first block the verifier rejected, if any. A frontend bug rather
    /// than a guest one, so it is asserted on in a debug build and ignored in
    /// a release one — the block still runs, and the differential harness is
    /// where a malformed block is supposed to be caught.
    rejected: Option<String>,
}

impl<'h, 'e> Frontend<Host<'h, 'e>> for Lifter<'_> {
    fn epoch(&mut self) -> Epoch {
        Epoch {
            // Read live, at every boundary: a chained successor must not be
            // served out of a cache lifted through a topology a store in the
            // block before it replaced. One relaxed atomic load.
            topology: self.space.generation(),
            // Zero, and deliberately: `Epoch::translation` is what a cache
            // keyed on the guest MMU's generation is stale against, and these
            // blocks are not keyed on it — `key_origin` puts the physical page
            // in the key instead, which is both narrower and exact. A
            // generation here would ask for a full flush on every `SRET`.
            translation: 0,
        }
    }

    fn enter(&mut self, pc: u64, host: &mut Host<'h, 'e>) -> Result<Entry> {
        // The first block of a run was admitted by `advance` before this
        // frontend existed, and admitting it twice would translate twice and
        // charge the walk twice.
        if core::mem::take(&mut self.admitted) {
            return Ok(Entry::Ready);
        }
        host.topology = host.exec.topology();
        // The boundary that changed nothing, which is most of them: the same
        // page under the same translation, so the same block key, the same
        // code page for the store guard, and no walk to have raised anything.
        match again(&self.at, self.unlifted, host.exec, pc) {
            Again::Same => return Ok(Entry::Ready),
            // The run ends here, so the code page the store guard compares
            // against is not read again and is left as it stands.
            Again::Interpret => return Ok(Entry::Leave),
            Again::Ask => {}
        }
        // Whatever this boundary resolves to, the block that runs after it is
        // a different block on a different page, so the code page the store
        // guard compares against is replaced rather than kept. Set before
        // `admit` can decline, because a declined boundary interprets and an
        // interpreted store is drained by [`drain`] rather than by this host.
        host.code_page = u64::MAX;
        // Registers live in the host's slots between the blocks of a chain and
        // are written back only when the run ends. Nothing `admit` reads is
        // one of them — it reads the CSR file, the hart's TLB and the tick
        // counter — so a chained boundary sees the same world a fresh
        // `advance` would have seen.
        let entry = match admit(self.cfg, self.unlifted, host.exec, pc) {
            Admit::Ready(at) => {
                host.code_page = at.base;
                host.settled();
                if at.leave {
                    // The same window as the prologue's, at a chained
                    // boundary: `Dispatcher::run` asked [`Host::spent`] before
                    // this call and the walk below it raised the wire, so the
                    // answer has changed since. One instruction of this block
                    // retires and the run ends.
                    host.hand_back();
                }
                self.at = at;
                Entry::Ready
            }
            Admit::Interpret => Entry::Leave,
            Admit::Trap(trap) => {
                self.entry_trap = Some(trap);
                Entry::Leave
            }
        };
        Ok(entry)
    }

    fn key(&mut self) -> u64 {
        self.at.key
    }

    fn pc_slot(&self) -> RegSlot {
        PC
    }

    /// Lift at `pc`, reading only what the entry translation covers **and what
    /// the bus would let this hart fetch**.
    ///
    /// The second half is the one that is not obvious. [`admit`] has already
    /// run the *MMU* fetch path, so `satp`'s page tables and PMP have had their
    /// say; what it has not consulted is the mapping's
    /// [`Perms::EXEC`](crate::core::space::Perms::EXEC), because that is
    /// enforced against a read carrying `AccessPurpose::FETCH` and the reads
    /// below deliberately carry [`MemAttrs::DEBUG`] instead — a lift must not
    /// put a NOR bank into its command state. So the permission is asked for
    /// separately, by [`jit::executable_run`](crate::jit::executable_run), and
    /// the bytes still come out with no side effects.
    ///
    /// Per *halfword* rather than per page, because a flat entry is not a page:
    /// a 4 KiB page can hold an executable mapping and a non-executable one,
    /// and the interpreter would fetch its way to the boundary and take an
    /// instruction access fault there. A lift that stops at the same halfword
    /// leaves the interpreter standing on the same instruction, which is what
    /// makes the two engines report the same cause at the same `mepc`. The
    /// probe is memoised over the run the entry covers, so the ordinary
    /// whole-page-one-mapping case pays for one.
    ///
    /// **Nothing here is on the block-entry path.** This runs once per
    /// translation; a cached block re-enters through [`admit`] and touches none
    /// of it. That is sound because a permission change is a retopology, and
    /// [`Frontend::epoch`] already drops every block lifted before it.
    fn translate(&mut self, pc: u64) -> Result<Translation> {
        let space = self.space;
        let attrs = self.attrs;
        let base = self.at.base;
        let page = self.at.page;
        // Empty: `run.0 > run.1`, so nothing is inside it and the first
        // halfword probes.
        let mut run = (1u64, 0u64);
        let mut refused = false;
        let mut src = |addr: u64| {
            // Outside the entry page there is no translation to read through,
            // so the lifter is told the bytes are unreadable and ends the
            // block. It would have ended it at the page bound anyway; this is
            // the belt.
            if addr & !PAGE_MASK != page {
                return None;
            }
            let phys = base | (addr & PAGE_MASK);
            let end = phys.wrapping_add(2);
            if phys < run.0 || end > run.1 {
                match crate::jit::executable_run(space, phys) {
                    // The whole halfword has to be inside one permitting run.
                    // One straddling two of them is refused rather than
                    // stitched: the interpreter would ask the bus twice and
                    // this would have to model both answers, and handing the
                    // instruction to the interpreter is always right.
                    Some(r) if phys >= r.0 && end <= r.1 => run = r,
                    _ => {
                        refused = true;
                        return None;
                    }
                }
            }
            space.read(phys, Width::U16, attrs).ok().map(|v| v as u16)
        };
        let lifted = lift::lift(
            self.cfg,
            self.at.origin,
            pc,
            &mut src,
            lift::MAX_INSNS,
            SHAPE,
            SMC,
        )?;
        if self.rejected.is_none()
            && let Err(e) = verify(&lifted.block)
        {
            self.rejected = Some(alloc::format!("{e}"));
        }
        // A lift that produced nothing is remembered, which is what sends the
        // next pass straight to the interpreter instead of back through here.
        //
        // Except a lift the **bus** refused outright. That is the same outcome
        // and a different fact: [`Unlifted`]'s only cleaner is a store into a
        // lifted page, so an entry written here would outlive the retopology
        // that granted `Perms::EXEC` and pin the PC to the interpreter for the
        // rest of the run. Never a wrong answer — the interpreter is the
        // oracle — just a permanent one.
        if lifted.insns == 0 && !refused {
            self.unlifted.note(pc, self.at.key);
        }
        Ok(Translation {
            page: base,
            insns: lifted.insns,
            block: lifted.block,
        })
    }
}

// ---------------------------------------------------------------------------
// The host
// ---------------------------------------------------------------------------

/// The guest state a block reads and writes, over the interpreter's own memory
/// path.
struct Host<'a, 'e> {
    exec: &'a mut Exec<'e>,
    /// What [`advance`] was given: the ticks this run may charge before a
    /// block has to stop at its next guest instruction boundary.
    ///
    /// The whole of what this hart owes [`IrHost::spent`]. It is a function of
    /// ticks already charged and it is monotone, because `Exec::used` only
    /// ever grows within one [`advance`].
    allowance: u64,
    slots: [u64; lift::SLOT_COUNT as usize],
    /// The trap the memory path raised, kept because [`IrHost::load`] can only
    /// report a [`BusError`] and a RISC-V trap is a cause *and* an `mtval`.
    trap: Option<Trap>,
    /// The last guest instruction boundary the block announced, as
    /// `(pc, next_pc)`. A fault names its own PC; the length that
    /// [`Exit::len`] is derived from comes from here.
    mark: Option<(u64, u64)>,
    dirty: DirtyPages,
    /// The guest-**physical** page the running block's instructions came from,
    /// replaced at every block boundary by [`Lifter::enter`].
    ///
    /// The whole of [`Smc::HostGuard`] on this side: [`Host::note_writes`]
    /// compares every store's physical page against it, and a match retires
    /// the allowance so the block leaves at the boundary the store's own
    /// instruction ends at — which is exactly where [`Smc::EndBlock`] used to
    /// put a block boundary, reached only when a store really did land in the
    /// code.
    code_page: u64,
    /// The address space's topology generation as of this block's entry.
    ///
    /// A backend takes the inlined memory path's host pointers out of the
    /// shadow TLB **once per block**, and they are valid until the topology
    /// moves — which used to be impossible inside a block because a store
    /// ended one. [`IrHost::store`] compares this against the live generation
    /// and leaves the block when it moved.
    ///
    /// **What this is not.** `cpu::arm::a64::engine` files the same field
    /// under *"a store to a device that remaps"*, and on this tree that
    /// particular route does not exist: `core::space`'s ladder puts
    /// `LockRank::TOPOLOGY` above `LockRank::BUS`, the access path holds the
    /// space's topology lock for **reading** while a handler runs, and a
    /// handler that reached back for the write guard is a lock-order violation
    /// that panics in a debug build and deadlocks in a release one. The
    /// sanctioned spelling is `core::device::Deferred`, whose queue is drained
    /// by `Machine` between quanta rather than by whoever drove the access —
    /// so a remap a *guest store* asks for lands at a quantum boundary, not
    /// inside a block, and this comparison would not see it either way.
    ///
    /// What it does cover is a retopology from **outside** this hart: a
    /// monitor hot-plugging through `AddressSpace::try_topology`, or another
    /// runnable under `ThreadingMode::Parallel`. Those are supposed to arrive
    /// through the safe-point protocol (`ROADMAP.md` §4.7), which is a block
    /// boundary — so this is the belt rather than the braces, and it costs one
    /// relaxed atomic load on the store path a memory plan does not cover,
    /// which is 0.2% of this guest's stores. It is kept because the thing that
    /// makes it unnecessary is a property of `core::space`'s lock ladder
    /// rather than of this file, and a seam that gained a synchronous remap
    /// would silently make it load-bearing again.
    ///
    /// Nothing this hart does can move it from inside a block in any case:
    /// `SFENCE.VMA`, every CSR write and `MRET` are outside the lifted subset,
    /// and an inlined store reaches plain RAM only.
    topology: u64,
}

impl<'a, 'e> Host<'a, 'e> {
    fn new(exec: &'a mut Exec<'e>, pc: u64, allowance: u64, code_page: u64) -> Host<'a, 'e> {
        let mut slots = [0u64; lift::SLOT_COUNT as usize];
        slots[..32].copy_from_slice(&exec.st.x);
        slots[PC.0 as usize] = pc;
        Host {
            topology: exec.topology(),
            exec,
            allowance,
            slots,
            trap: None,
            mark: None,
            dirty: DirtyPages::new(),
            code_page,
        }
    }

    /// Retire what is left of this run's `allowance`, so the block leaves at
    /// its next guest instruction boundary.
    ///
    /// The whole of how an interrupt reaches [`IrHost::spent`], and it costs
    /// that function *nothing*, in the strong sense that its body is
    /// unchanged: a boundary already loads `allowance` and compares
    /// `Exec::used` against it, and zero is the value that comparison is
    /// always true for. A second field would have been a second load on the
    /// hottest path in the file — asked at every guest instruction boundary of
    /// every block — to carry one bit that this one already has room for.
    ///
    /// What is left to pay for is the question in [`IrHost::load`], and it was
    /// measured under callgrind rather than on a clock, because the host this
    /// was written on was carrying a load average of thirty and the wall-clock
    /// spread between two runs of the *unmodified* binary was larger than the
    /// effect. `Hart::advance` taken inclusively over the whole of
    /// `benches/jit_dispatch --smoke` — three engines, four workloads, six
    /// quanta — went from **1 038 017 036 host instructions to 1 039 145 936,
    /// +0.11%**. The variant that carried a separate `bool` measured
    /// 1 037 957 044, *below* the baseline: the two bracket it, so the honest
    /// reading is that both are under this instrument's resolution on this mix
    /// and the fold is worth having for the shape rather than for the number.
    ///
    /// The ticks are not lost. `advance` reports `Exec::used`, and
    /// `Hart::run_budget` loops until *its* allowance is spent, so what this
    /// gives up is the rest of the **run**, not the rest of the quantum —
    /// which is exactly right, because the rest of the quantum now belongs to
    /// the interpreter and to the trap it is about to take.
    #[inline]
    fn hand_back(&mut self) {
        self.allowance = 0;
    }

    /// Lower this run's `allowance` to where an access moved the end of the
    /// budget in, if one did (`Exec::settle`).
    ///
    /// The interpreter's own question, asked inside `Exec::load` and
    /// `Exec::store` — which is where a device access goes, since an inlined
    /// one reaches plain RAM and touches no device — and carried to
    /// [`IrHost::spent`] the way [`Host::hand_back`] carries an interrupt: by
    /// the one number that function already compares. `Exec::room` and
    /// `allowance` count the same ticks from the same start, because the
    /// exec's stretch was opened at this run's first charge.
    #[inline]
    fn settled(&mut self) {
        self.allowance = self.allowance.min(self.exec.room());
    }

    /// Report a trap as the bus error the IR speaks, keeping the cause.
    fn fault(&mut self, trap: Trap) -> BusError {
        self.trap = Some(trap);
        BusError::BadAccess
    }

    /// Move whatever the last access wrote into the dirty log, and leave the
    /// block if any of it landed in the block's own code.
    ///
    /// Whatever landed, landed: a misaligned store that faulted on its second
    /// page still wrote the first, and a translation of those bytes is stale
    /// either way.
    ///
    /// The one place [`Smc::HostGuard`] is implemented, and the reason it is
    /// one place: an inlined store reaches it through
    /// [`FastMem::note_fast_store`] and every other store through
    /// [`IrHost::store`], so the compiled path and the interpreted one cannot
    /// disagree about what a store into the code page does.
    fn note_writes(&mut self) {
        for i in 0..self.exec.wrote_n as usize {
            let page = self.exec.wrote[i];
            self.dirty.note(page, 1);
            // [`Smc::HostGuard`], and the whole of it. A store into the page
            // this block's own instructions came from means every instruction
            // after it is a translation of bytes that no longer exist, so the
            // block leaves at its next guest instruction boundary — where
            // `Dispatcher::run` drains the log above into the block cache and
            // the next pass lifts the bytes the store left.
            //
            // Physical at both ends: `Exec::note_write` records the page the
            // bus transaction reached and [`Admitted::base`] is what the entry
            // translation resolved to, so a store through a second mapping of
            // the code page is caught. That is the case `cpu::x86::lift`'s
            // linear guard cannot see, and it is why this hart does not need
            // to fall back to [`Smc::EndBlock`] under translation.
            if page == self.code_page {
                self.hand_back();
            }
        }
        self.exec.wrote_n = 0;
    }
}

impl IrHost for Host<'_, '_> {
    fn read_slot(&mut self, slot: RegSlot) -> u128 {
        u128::from(self.slots[slot.0 as usize])
    }

    fn write_slot(&mut self, slot: RegSlot, value: u128) {
        self.slots[slot.0 as usize] = value as u64;
    }

    /// The interpreter's own load, and then the interpreter's own interrupt
    /// question — because this is the one call a block makes that can change
    /// the answer to it.
    ///
    /// Everything else inside a block leaves the interrupt inputs alone.
    /// `Exec::charge` counts ticks and nothing on this hart is driven off that
    /// count; a **store** asks this same question in [`IrHost::store`], which
    /// is what it owes for no longer ending the block ([`Smc::HostGuard`]);
    /// and every CSR write, `MRET`, `WFI` and `SFENCE.VMA` is outside the
    /// lifted subset, so the enables and the delegation this hart decides with
    /// are constant for the length of a run. A **load** is what is left, and
    /// the module docs used to dismiss it: *"a load from a device that raises
    /// an interrupt as a side effect of being read, which nothing on a `virt`
    /// board does"*. The
    /// CLINT does. It is a lazily-advanced device
    /// (`ROADMAP.md` §4.2), so `MemOps::read` catches it up to this hart's
    /// live position before answering — and a comparator the guest moved into
    /// the current round, after `Scheduler::natural_target` had already chosen
    /// where the round ends, is crossed by that catch-up rather than by the
    /// round. `mtip` then rises **between two instructions of a lifted
    /// block**, where `Exec::step` would have taken the trap at the next one
    /// and a block would run on to its natural end.
    ///
    /// So the answer is asked here rather than at every boundary: one call on
    /// a path that already crosses the whole memory path, against a load and a
    /// compare per boundary in [`IrHost::spent`]. `Exec::pending_interrupt` is
    /// the interpreter's predicate rather than a second copy of it, and its
    /// own first act is one atomic read masked with `mie`, so a load that
    /// raises nothing pays for that and stops.
    fn load(&mut self, mem: &MemOp, addr: u64) -> MemResult<u64> {
        let done = self.exec.load(addr, mem.size.bytes());
        // The reset latch beside the interrupt, for the reason
        // [`IrHost::store`] gives.
        if self.exec.pending_interrupt().is_some() || self.exec.reset_requested() {
            self.hand_back();
        }
        self.settled();
        match done {
            Ok(v) => Ok(v),
            Err(trap) => Err(self.fault(trap)),
        }
    }

    /// Perform a store, and answer the two questions a store used to answer by
    /// ending the block.
    ///
    /// Both are asked here rather than at every guest instruction boundary
    /// because this is where the answer can change, and [`Host::hand_back`]
    /// carries it to the boundary for free.
    ///
    /// The **topology** half cannot arrive through
    /// [`FastMem::note_fast_store`]: a plan covers plain little-endian RAM over
    /// a whole page, so an inlined store reaches no device and remaps nothing.
    /// The **interrupt** half can, and the argument that it could not was
    /// wrong: an inlined store publishes this hart's position, and a
    /// publication is what delivers a lazily-advanced device's own event —
    /// which is every such device on the machine rather than the one the access
    /// reached. So [`FastMem::note_fast_store`] asks the same question there,
    /// and `Exec::publish_position` says why.
    ///
    /// * **An interrupt this store raised.** A write to the CLINT's
    ///   `mtimecmp`, to `msip`, or to the PLIC brings a line up between two
    ///   instructions of a lifted block — where `Exec::step` would take it at
    ///   the next one. [`admit`] cannot see it, because it runs at a block
    ///   boundary and under [`Smc::HostGuard`] there no longer is one after a
    ///   store. It is the same argument [`IrHost::load`] already makes for a
    ///   lazily-advanced device answering a *read*, and the CLINT is that
    ///   device on the shipped board at both ends.
    /// * **A topology change**, which retires the host pointers the backend
    ///   took out of the shadow TLB at block entry. The other two cores file
    ///   this as *"a store that remaps"*; on this tree a guest store cannot
    ///   remap synchronously at all, and [`Host::topology`] says exactly what
    ///   stops it and what the comparison does still cover.
    /// * **A reset this store asked for.** The reset pin latches outside the
    ///   session lock, and the latch becomes state where a run folds it in:
    ///   before every instruction under the interpreter, once per chain here.
    ///   `riscv.syscon` pulses the pin from inside the write that carries its
    ///   reset command, so without this the rest of the chain ran on a hart
    ///   the interpreter had already reset. **Not asked on the inlined
    ///   path**, and that is a narrower claim than it looks: an inlined access
    ///   reaches RAM, but it also publishes this hart's position, and a
    ///   lazily-advanced device that pulsed the pin from its own event — a
    ///   watchdog — would be missed there. No device in the tree does that;
    ///   one that did would need the question asked in
    ///   [`FastMem::note_fast_load`] and [`FastMem::note_fast_store`] too.
    ///
    /// The cost is only on the path a plan does not cover — a device access, a
    /// misaligned store, a page whose shadow entry has been evicted — and
    /// against what [`admit`] asks the first of these once per block it is not
    /// a new question, only an earlier one. Measured over twenty guest seconds
    /// of a riscv64 Linux boot, `Exec::pending_interrupt` went **down**, from
    /// 139 684 790 host instructions to 51 600 108, because there are 65%
    /// fewer blocks to admit.
    fn store(&mut self, mem: &MemOp, addr: u64, value: u64) -> MemResult {
        let done = self.exec.store(addr, mem.size.bytes(), value);
        self.note_writes();
        if self.exec.pending_interrupt().is_some()
            || self.exec.topology() != self.topology
            || self.exec.reset_requested()
        {
            self.hand_back();
        }
        self.settled();
        match done {
            Ok(()) => Ok(()),
            Err(trap) => Err(self.fault(trap)),
        }
    }

    fn charge(&mut self, ticks: u64) {
        // One call rather than a loop over `Exec::charge`, with the
        // `mcountinhibit` test read once for the whole charge rather than once
        // per tick — nothing inside a charge can write that CSR.
        self.exec.charge_n(ticks);
    }

    /// One load and one compare, at every guest instruction boundary but a
    /// block's first and an exit.
    ///
    /// `>=` rather than `>`: `Hart::run_budget` loops while `used < allowance`,
    /// so an interpreted hart stops at the first instruction that takes the
    /// count to the budget or past it, and a block that stopped one
    /// instruction later would leave the two engines on different instructions
    /// with different `State::debt` for the rest of the run.
    ///
    /// It answers a **second** question with the same compare: an interrupt
    /// that arrived inside this run. [`Host::hand_back`] retires the allowance
    /// when [`IrHost::load`] finds one, so the block leaves at the boundary
    /// after the load, [`advance`] returns, and the next call's [`admit`]
    /// finds the interrupt pending and hands the instruction to the
    /// interpreter — which is exactly the sequence an interpreted hart runs,
    /// one `step` charging the load and the next taking the trap.
    #[inline]
    fn spent(&self) -> bool {
        self.exec.used >= self.allowance
    }

    /// [`Host::spent`] as a distance.
    ///
    /// The three promises [`IrHost::headroom`] asks for, each by construction:
    /// zero exactly when `spent` is `true`; lowered by a charge by exactly the
    /// charge, because `Exec::charge_n` adds its count to `used`; additive,
    /// because that function is three additions and reads `mcountinhibit`,
    /// which no charge and no boundary writes; and [`IrHost::insn_start`]
    /// keeps one pair of PCs.
    #[inline]
    fn headroom(&self) -> Option<u64> {
        Some(self.allowance.saturating_sub(self.exec.used))
    }

    /// The default with what it would overwrite left out: one charge for the
    /// two, since `Exec::charge_n` only adds, and the last boundary's pair of
    /// PCs, since [`IrHost::insn_start`] keeps no other.
    #[inline]
    fn stretch(&mut self, stretch: &Stretch<'_>) {
        self.exec
            .charge_n(stretch.before.wrapping_add(stretch.after));
        self.mark = Some((stretch.last.pc, stretch.last.next_pc));
    }

    fn insn_start(&mut self, mark: &InsnStart) {
        self.mark = Some((mark.pc, mark.next_pc));
    }
}

impl StoreLog for Host<'_, '_> {
    fn drain_dirty(&mut self, sink: &mut dyn FnMut(u64)) {
        self.dirty.drain_dirty(sink);
    }
}

/// The inlined fast path, and exactly what a plan may cover.
///
/// A backend that inlines a load skips [`IrHost::load`] entirely — and with it
/// this hart's page-table walk, its PMP check, and the ticks both spend. That
/// used to be the argument for publishing nothing: a walk cannot be skipped
/// per access, so a plan whose validity is decided per access is not a plan.
///
/// **The plan is not per access. It is per page, and it is decided by the
/// table the walk already filled.** `mmu::Tlb` gained a shadow
/// ([`mmu::Tlb::attach_shadow`]) which `Exec::translate` writes in the same
/// breath as its own entry, at the same index, for the same virtual page. So a
/// shadow entry exists only where this hart's TLB *also* holds the
/// translation, and an inlined load that hits one is a load whose walk had
/// already been performed and charged for — which is why the whole cost it
/// still owes is the one tick [`FastMem::note_fast_load`] charges, plus the
/// **live position** it publishes and the pin that publication can raise.
///
/// The three things the compiled path cannot do are therefore done once, at
/// fill time, rather than never:
///
/// * the **walk**, by the hart, on the miss that filled the entry — and the
///   entry dies with the hart's own, because both are written by the same
///   eviction and both carry `Csrs::translation_gen`;
/// * **PMP**, whose answer must be uniform over the whole page before the page
///   may be cached at all (`mmu::pmp_page_uniform`) — a page it refuses is
///   remembered as slow, and a page it answers unevenly over is never cached;
/// * the **fault**, which cannot arise: an entry exists only over plain
///   little-endian RAM covering its whole page, with the permissions the slow
///   path checks and no constraint left to apply (`jit::Tlb::fill`).
///
/// Everything a plan does not cover still calls [`IrHost::load`] and gets this
/// hart's answer — a store, a fetch, a misaligned access, an access to a
/// device, a page whose translation has been evicted, and every access at all
/// on a build without a shadow.
impl FastMem for Host<'_, '_> {
    fn load_plan(&mut self) -> Option<MemPlan> {
        self.exec.mem_plan(Access::Load)
    }

    fn note_fast_load(&mut self) {
        // `Exec::read_once`, with the translation known cached and the access
        // itself already done: one bus access is one cycle, and the walk was
        // charged when the entry was filled.
        self.exec.charge();
        // And the live position, which is **not** bookkeeping:
        // `TickCursor::set` compares it against the first tick at which some
        // lazily-advanced device has an event of its own and calls
        // `TickCursor::reach`, which syncs every one of them and lets it drive
        // its wires. A lazily-advanced device's own event is delivered by a
        // publication and by nothing else, so a block whose loads are all
        // served inline stood still as far as the CLINT was concerned and
        // `mtimecmp`'s edge arrived at the next access a plan did not cover.
        // `Exec::publish_position` has the measurement.
        self.exec.publish_position();
        // The pin that publication can have raised, carried to this block's
        // next guest instruction boundary exactly as [`IrHost::load`] carries
        // the one a device answering a read raises. Without it the block runs
        // on to its natural end, up to `lift::MAX_INSNS` instructions past
        // where `Exec::step` would have taken the trap.
        if self.exec.pending_interrupt().is_some() {
            self.hand_back();
        }
    }

    fn store_plan(&mut self) -> Option<MemPlan> {
        self.exec.mem_plan(Access::Store)
    }

    /// Both, from one synchronisation of the shadow: the level, the
    /// generation and the epoch are read once rather than once per plan.
    #[inline]
    fn mem_plans(&mut self) -> (Option<MemPlan>, Option<MemPlan>) {
        match self.exec.mem_plans() {
            Some((loads, stores)) => (Some(loads), Some(stores)),
            None => (None, None),
        }
    }

    /// The slot array, which is all [`IrHost::read_slot`] reads: a pure index
    /// into it, whatever has been charged or announced.
    fn slot_plan(&mut self) -> Option<crate::jit::SlotPlan> {
        Some(crate::jit::SlotPlan {
            base: self.slots.as_ptr(),
        })
    }

    /// The same array, for writing: [`IrHost::write_slot`] on this host is
    /// the cell changing and nothing else — no flag raised, no slot refused
    /// or narrowed, no count taken — for every slot the frontend names, so a
    /// block's exit may store its own live registers instead of calling once
    /// per register.
    ///
    /// The promise is about that method's body, and it is three lines above:
    /// a host that ever makes a slot write do more has to withdraw this or
    /// stop [`SlotStorePlan::len`](crate::jit::SlotStorePlan::len) short of
    /// the slot.
    fn slot_store_plan(&mut self) -> Option<crate::jit::SlotStorePlan> {
        Some(crate::jit::SlotStorePlan {
            base: self.slots.as_mut_ptr(),
            len: self.slots.len(),
        })
    }

    fn note_fast_store(&mut self, addr: u64, bytes: u64) {
        // `Exec::write_once` minus the bytes — the tick, the live position and
        // the global monitor — and then the same move of `Exec::wrote` into
        // this host's dirty log that `IrHost::store` makes, so a page written
        // by a compiled store and one written by an interpreted store reach
        // `StoreLog` by the same route.
        self.exec.note_fast_store(addr, bytes);
        self.note_writes();
        // As in [`FastMem::note_fast_load`], and for the same reason: the
        // publication inside `Exec::note_fast_store` can have brought a line
        // up. `note_writes` may already have handed back for a store into this
        // block's own page; asking again is one compare.
        if self.exec.pending_interrupt().is_some() {
            self.hand_back();
        }
    }
}

#[cfg(test)]
mod tests;
