//! RISC-V — an RV64GC / RV32 interpreter with the privileged architecture.
//!
//! `ROADMAP.md` §6 picks RISC-V as the first architecture to boot a real
//! operating system, because it is the smallest credible target that boots
//! upstream Linux and because its entire specification set is freely and
//! legitimately available. This core is the interpreter half of that: the
//! oracle the IR frontend will be differentially tested against forever.
//!
//! # What is here
//!
//! | Piece | Module |
//! | --- | --- |
//! | the one declarative instruction table, decode, and `C` expansion | [`isa`] |
//! | the disassembler generated from that table | [`disasm`] |
//! | the IR frontend, behind `cpu-riscv-lift` | `lift` |
//! | the interpreter | `exec` |
//! | CSRs, privilege modes, trap causes, interrupt lines | [`csr`] |
//! | Sv39/Sv32 walk, PMP, the software TLB | [`mmu`] |
//! | stretches, sleep skipping, coupling, the Hazard3's pins | `sched` |
//! | software IEEE-754 binary32 and binary64 | [`crate::float`] |
//! | the `riscv-tests` runner and its ELF loader | `conformance`, [`elf`] |
//!
//! **RV64I and RV32I are the same core**, selected by [`Config::xlen`] — a
//! construction property, never a `#[cfg]`, so one build of rsemu runs an RV64
//! Linux machine and an RV32 microcontroller (`ROADMAP.md` §6). `M`, `A`, `F`,
//! `D` and `C` are individually selectable for the same reason, and so are
//! `Zba`, `Zbb`, `Zbs`, `Zbkb`, `Zcb` and `Zcmp`.
//!
//! # A particular processor
//!
//! `part = "hazard3"` is the processor of the RP2350, as that chip
//! configures it ([`Config::hazard3`]). It is the same interpreter with
//! [`csr::Part::Hazard3`] selected, which changes the corners the
//! specification leaves to an implementation — and adds the part's four
//! custom extensions, its external interrupt controller, its `unblock` pins
//! and its published instruction timings. `csr` and `exec` say what each is
//! taken from.
//!
//! `part = "k210"` is the Kendryte K210's core ([`Config::k210`]): RV64GC
//! whose privileged architecture is specification **1.9.1** — `sptbr` and
//! `mstatus.VM` rather than `satp`, `PUM` rather than `SUM`, `mucounteren`
//! and `mscounteren`, `sfence.vm`. [`csr`]'s module docs have the table. It
//! has no published timings, so unlike a Hazard3 it runs on every engine.
//!
//! # Floating point is software, and that is the point
//!
//! `ROADMAP.md` §9.1 names a software IEEE-754 implementation as a deliverable
//! rather than an assumption, because guest floating point executed on host
//! floating point cannot be bit-identical across hosts. [`crate::float`] is
//! that implementation — it is shared with every other guest rather than owned
//! by this core, and RISC-V's rules reach it as
//! [`Env::RISCV`](crate::float::Env::RISCV) — and there is **no host-float
//! path in this core at all** —
//! not even behind a flag — so `F` and `D` results, including NaN payloads,
//! subnormals and the sticky `fcsr` flags, are reproducible on x86, AArch64
//! and wasm alike.
//!
//! # Assembling one
//!
//! ```
//! use std::sync::Arc;
//! use rsemu::core::space::{AddressSpace, RamStore, Region};
//! use rsemu::cpu::riscv::{Config, Hart};
//!
//! // 64 KiB of RAM at 0, holding `addi a0, x0, 42`.
//! let ram = Arc::new(RamStore::new(0x1_0000));
//! for (i, b) in 0x02a0_0513u32.to_le_bytes().iter().enumerate() {
//!     ram.write_u8(i as u64, *b).unwrap();
//! }
//!
//! let space = AddressSpace::new("mem", 64);
//! space.topology().map(Region::ram("ram", ram), 0).unwrap();
//!
//! let hart = Hart::new(Config::rv64gc().with_reset_vector(0));
//! hart.attach_space(Arc::new(space));
//! hart.step();
//! assert_eq!(hart.x(10), 42);
//! ```
//!
//! # Timing
//!
//! RISC-V does not architecturally define instruction timing, so there is no
//! cycle table anywhere in this core. A cycle is charged *because a bus access
//! happened* — an instruction fetch, a page-table read during a walk, a load,
//! a store — which is the accounting `ROADMAP.md` §6 asks for and the only
//! kind that is a fact rather than an invention.
//!
//! # Sources
//!
//! *The RISC-V Instruction Set Manual*, Volume I (Unprivileged ISA) and Volume
//! II (Privileged Architecture), both **CC-BY-4.0** and therefore quotable
//! with attribution — see `docs/cpu/riscv.md`. Nothing else was consulted; in
//! particular no emulator source of any licence was opened for any part of
//! this core.

pub mod csr;
pub mod disasm;
pub mod elf;
mod exec;
pub mod gdb;
pub mod isa;
mod sched;
#[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
pub mod trace;

pub use sched::{HoldPin, IrqPin, UnblockPin};

// The IR frontend needs both this core and `src/ir`, so it has its own feature
// rather than riding on either (ROADMAP.md §9).
#[cfg(feature = "cpu-riscv-lift")]
#[cfg_attr(docsrs, doc(cfg(feature = "cpu-riscv-lift")))]
pub mod differential;
#[cfg(feature = "cpu-riscv-lift")]
#[cfg_attr(docsrs, doc(cfg(feature = "cpu-riscv-lift")))]
pub mod lift;

// The translated execution engine needs the frontend *and* the translation
// runtime, so it is gated on both rather than on either (`ROADMAP.md` §9).
#[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
mod engine;

#[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
#[cfg_attr(docsrs, doc(cfg(feature = "cpu-riscv-lift")))]
pub use engine::Stats as JitStats;

pub mod mmu;

#[cfg(test)]
mod h3tests;
#[cfg(test)]
mod k210tests;
#[cfg(test)]
mod tests;

// The conformance runner reads a downloaded corpus off the filesystem, so it
// exists only where there is one (`ROADMAP.md` §12).
#[cfg(all(test, feature = "std"))]
mod conformance;

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::core::device::{
    DebugTranslation, Device, DeviceClass, ExportId, Initiator, PropertySpec, RealizeCtx,
    ResetKind, SinkPin,
};
use crate::core::error::{Error, Result};
use crate::core::exec::{Exit, ExitMask, ExitingCore, Run};
use crate::core::props::{Props, ValueKind};
use crate::core::registry::Registry;
use crate::core::sched::{Budget, Consumed, ExitFlag, LiveCounter, Peers, Stops, TickCursor};
use crate::core::space::{AddressSpace, MemAttrs, MonitorSlot, RequesterId};
use crate::core::spin;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{self, AtomicU32, AtomicU64, LockRank, Ordering};
use crate::core::value::Width;
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};

use csr::{Csrs, Extensions, Lines, Part, Priv, irq};
use exec::{Exec, State};
use isa::Xlen;
use mmu::Tlb;

/// A mask of the bits below a page boundary.
pub(crate) const PAGE_MASK: u64 = mmu::PAGE_SIZE - 1;

/// The reservation granule, as a shift: eight bytes.
///
/// Volume I, "Load-Reserved/Store-Conditional Instructions": the reservation
/// set must contain at least the naturally aligned `XLEN`-bit word the `LR`
/// read, and an implementation may make it larger. Larger is where the
/// *eventuality* guarantee goes to die — a set the size of a cache line lets
/// unrelated traffic on the same line fail a constrained LR/SC sequence
/// forever — so this model reserves exactly the word, which is also what
/// `Exec::store`'s own `>> 3` has always compared.
const RESERVATION_SHIFT: u32 = 3;

/// The ABI names of the integer registers, in numeric order.
///
/// These are what a disassembler, gdb and the monitor print. `x8` has two
/// names — `s0` and `fp` — and the specification's ABI table lists `s0` first,
/// so that is the one used.
pub const X_NAMES: [&str; 32] = [
    "zero", "ra", "sp", "gp", "tp", "t0", "t1", "t2", "s0", "s1", "a0", "a1", "a2", "a3", "a4",
    "a5", "a6", "a7", "s2", "s3", "s4", "s5", "s6", "s7", "s8", "s9", "s10", "s11", "t3", "t4",
    "t5", "t6",
];

/// The ABI names of the floating-point registers, in numeric order.
pub const F_NAMES: [&str; 32] = [
    "ft0", "ft1", "ft2", "ft3", "ft4", "ft5", "ft6", "ft7", "fs0", "fs1", "fa0", "fa1", "fa2",
    "fa3", "fa4", "fa5", "fa6", "fa7", "fs2", "fs3", "fs4", "fs5", "fs6", "fs7", "fs8", "fs9",
    "fs10", "fs11", "ft8", "ft9", "ft10", "ft11",
];

/// Look an integer register up by ABI or `xN` name.
#[must_use]
pub fn x_by_name(name: &str) -> Option<u32> {
    if let Some(rest) = name.strip_prefix('x')
        && let Ok(n) = rest.parse::<u32>()
        && n < 32
    {
        return Some(n);
    }
    if name == "fp" {
        return Some(8);
    }
    X_NAMES.iter().position(|n| *n == name).map(|i| i as u32)
}

/// How this particular hart is configured.
///
/// Construction properties, never `#[cfg]`: the difference between an RV64GC
/// application processor and an RV32IMAC microcontroller is these fields, and
/// one build of rsemu has to be able to run both.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The register and address width.
    pub xlen: Xlen,
    /// Which extensions and privilege modes are implemented.
    pub ext: Extensions,
    /// The value `mhartid` reports.
    pub hartid: u64,
    /// Where the program counter starts after a reset.
    pub reset_vector: u64,
    /// How many PMP entries are implemented.
    ///
    /// Zero means PMP is absent, which the specification defines as every
    /// access passing — the right choice for a hart with no firmware to
    /// program it. Any other count means an S-mode or U-mode access matching
    /// no entry is refused, which is what real hardware does and what OpenSBI
    /// expects.
    pub pmp_count: usize,
    /// Whether misaligned loads and stores are performed rather than trapped.
    ///
    /// Volume I leaves this to the implementation. Performing them is what
    /// most hardware does and what lets code written for such a hart run;
    /// turning it off is how you find out whether your guest depends on it.
    pub misaligned: bool,
    /// This hart's identity in `MemAttrs::requester`.
    pub requester: RequesterId,
    /// Whose implementation-defined corners this hart has, and — for a
    /// processor whose timings are published — whose pipeline it is charged
    /// by.
    pub part: Part,
}

impl Config {
    /// RV64GC with machine, supervisor and user mode and 16 PMP entries: the
    /// configuration a `virt` board's hart needs to boot Linux through
    /// OpenSBI.
    #[must_use]
    pub const fn rv64gc() -> Config {
        Config {
            xlen: Xlen::Rv64,
            ext: Extensions::GC,
            hartid: 0,
            reset_vector: 0x8000_0000,
            pmp_count: csr::PMP_ENTRIES,
            misaligned: true,
            requester: RequesterId::ANONYMOUS,
            part: Part::Generic,
        }
    }

    /// A Hazard3 as the RP2350 configures it (RP2350 datasheet §3.8):
    /// RV32IMAC with Zba, Zbb, Zbs, Zbkb, Zcb and Zcmp, machine and user
    /// mode, the four Hazard3 custom extensions, eight PMP regions and three
    /// hardwired ones, and a misaligned load or store raising its exception.
    ///
    /// The reset vector is the RP2350's: the last word of the RISC-V half of
    /// its boot ROM (datasheet §5.4.1, table 465, "RISC-V Entry Point").
    #[must_use]
    pub const fn hazard3() -> Config {
        Config {
            xlen: Xlen::Rv32,
            ext: Extensions::HAZARD3,
            hartid: 0,
            reset_vector: 0x7dfc,
            pmp_count: 11,
            misaligned: false,
            requester: RequesterId::ANONYMOUS,
            part: Part::Hazard3,
        }
    }

    /// A Kendryte K210 core: RV64GC with machine, supervisor and user mode,
    /// the privileged architecture of specification 1.9.1 ([`Part::K210`]),
    /// no PMP, and misaligned loads and stores raising their exceptions —
    /// the Kendryte standalone SDK emulates them in its trap handler
    /// (`lib/bsp/syscalls.c`, Apache-2.0), which it would not if the core
    /// performed them.
    ///
    /// The reset vector is the boot ROM's base, 0x88000000 (SDK
    /// `platform.h`, `ROM_BASE_ADDR`).
    #[must_use]
    pub const fn k210() -> Config {
        Config {
            xlen: Xlen::Rv64,
            ext: Extensions::GC,
            hartid: 0,
            reset_vector: 0x8800_0000,
            pmp_count: 0,
            misaligned: false,
            requester: RequesterId::ANONYMOUS,
            part: Part::K210,
        }
    }

    /// RV32GC, otherwise identical to [`Config::rv64gc`].
    #[must_use]
    pub const fn rv32gc() -> Config {
        Config {
            xlen: Xlen::Rv32,
            ..Config::rv64gc()
        }
    }

    /// A bare machine-mode integer core with no extensions and no PMP: the
    /// smallest thing that runs, and what the unit tests use.
    #[must_use]
    pub const fn rv64i() -> Config {
        Config {
            xlen: Xlen::Rv64,
            ext: Extensions::I,
            pmp_count: 0,
            ..Config::rv64gc()
        }
    }

    /// The same configuration with a different reset vector.
    #[must_use]
    pub const fn with_reset_vector(mut self, pc: u64) -> Self {
        self.reset_vector = pc;
        self
    }

    /// The same configuration with a different hart id.
    #[must_use]
    pub const fn with_hartid(mut self, id: u64) -> Self {
        self.hartid = id;
        self
    }

    /// The same configuration with a different requester id.
    #[must_use]
    pub const fn with_requester(mut self, id: RequesterId) -> Self {
        self.requester = id;
        self
    }

    /// The same configuration with a different extension set.
    #[must_use]
    pub const fn with_ext(mut self, ext: Extensions) -> Self {
        self.ext = ext;
        self
    }

    /// The ISA string this configuration describes, as `misa` spells it.
    #[must_use]
    pub fn isa_string(&self) -> String {
        let mut s = String::from(self.xlen.name());
        s.push('i');
        for (present, letter) in [
            (self.ext.m, 'm'),
            (self.ext.a, 'a'),
            (self.ext.f, 'f'),
            (self.ext.d, 'd'),
            (self.ext.c, 'c'),
        ] {
            if present {
                s.push(letter);
            }
        }
        for (present, name) in [
            (self.ext.zba, "zba"),
            (self.ext.zbb, "zbb"),
            (self.ext.zbs, "zbs"),
            (self.ext.zbkb, "zbkb"),
            (self.ext.zcb, "zcb"),
            (self.ext.zcmp, "zcmp"),
            (self.ext.xh3bextm, "xh3bextm"),
            (self.ext.xh3irq, "xh3irq"),
            (self.ext.xh3pmpm, "xh3pmpm"),
            (self.ext.xh3power, "xh3power"),
        ] {
            if present {
                s.push('_');
                s.push_str(name);
            }
        }
        s
    }
}

impl Default for Config {
    fn default() -> Self {
        Config::rv64gc()
    }
}

/// Which execution engine a hart runs on.
///
/// A construction property rather than a `#[cfg]`, exactly as [`Config::xlen`]
/// is: one build of rsemu runs the same board both ways, which is what makes
/// *"a bit-identical state hash across the interpreter and the JIT for the
/// same guest"* (`ROADMAP.md` §0) a thing a test can assert rather than a
/// claim about two builds.
///
/// All of them are **indistinguishable to the guest** — same registers, same
/// memory, same faults, same cycle counts, same scheduler debt — so this is a
/// speed knob and never a semantic one. `cpu::riscv::engine` has what that
/// costs to keep true, and what each is worth measured on a Linux boot.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Engine {
    /// The interpreter, and the oracle everything else is measured against
    /// (CLAUDE.md, "CPU cores").
    #[default]
    Interp,
    /// The translation runtime: guest instructions lifted into IR blocks,
    /// cached under `(pc, physical page)`, and executed by the **portable** IR
    /// backend.
    ///
    /// Runs anywhere the crate does, `no_std` and every wasm target included,
    /// and is the faster of the two JIT engines today — measured 1.4× the
    /// interpreter on a `riscv-virt` Linux boot, against 0.5× for
    /// [`JitHost`](Engine::JitHost). See `cpu::riscv::engine` for why.
    ///
    /// **The variant only exists in a build with `cpu-riscv-lift` and `jit`**,
    /// so a build that cannot run this engine cannot be asked to and quietly
    /// interpret instead — `from_props` refuses the property with a message
    /// naming the features, and the Rust API does not compile. An engine that
    /// silently is not the one you asked for is how a JIT stays unmeasured for
    /// a year, which is what happened to this one.
    #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
    #[cfg_attr(docsrs, doc(cfg(all(feature = "cpu-riscv-lift", feature = "jit"))))]
    Jit,
    /// [`Jit`](Engine::Jit), with the **host code generator** attached: the
    /// same blocks from the same cache, lowered to machine code by whichever
    /// backend `jit::host` names — `jit::x86` on x86-64 Linux with `jit-x86`,
    /// `jit::arm64` on aarch64 Linux with `jit-arm64`.
    ///
    /// Falls back rather than refusing, unlike the features above: a build
    /// with neither feature, or a host neither backend emits for, runs the
    /// same blocks on the portable backend and gets the same answers. That is
    /// the difference between a configuration error and a portability
    /// property, and they are treated differently on purpose.
    ///
    /// It is a **separate value rather than what `jit` does where it can**
    /// because on this guest today it is the slower of the two, by a factor of
    /// three, and a knob that silently picks the slower one is not a knob
    /// anybody can measure with. The overhead is per-instruction bookkeeping
    /// over four-instruction blocks rather than the code emitted; when that is
    /// collapsed this becomes the obvious default, and it stays selectable
    /// from one binary in the meantime — which is what made the comparison
    /// above possible at all.
    #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
    #[cfg_attr(docsrs, doc(cfg(all(feature = "cpu-riscv-lift", feature = "jit"))))]
    JitHost,
    /// [`Jit`](Engine::Jit), with the **WebAssembly** code generator attached:
    /// the same blocks from the same cache, lowered to a `WebAssembly.Module`
    /// by `jit::wasm` (`ROADMAP.md` §11.4).
    ///
    /// Falls back rather than refusing, exactly as
    /// [`JitHost`](Engine::JitHost) does and for the same reason: a build
    /// without `jit-wasm` runs the same blocks on the portable backend and
    /// gets the same answers.
    ///
    /// **Slower than both other JIT engines on a native host, and selectable
    /// anyway.** With no embedder there is nothing to execute a module but
    /// `jit::wasm::exec`, so a block is interpreted twice over. What it buys
    /// is that the translation is *executed* rather than merely encoded on
    /// every target — which is what lets `tests/riscv_virt_engines.rs` assert
    /// the state hash across it on the runner that gates every commit, a
    /// claim `jit::arm64` cannot make. In a browser the same modules would go
    /// to the embedder instead; `docs/techniques/wasm-jit.md` says what that
    /// takes and what is not yet measured.
    #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
    #[cfg_attr(docsrs, doc(cfg(all(feature = "cpu-riscv-lift", feature = "jit"))))]
    JitWasm,
}

#[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
impl Engine {
    /// Whether this engine runs blocks through the translation runtime.
    fn translates(self) -> bool {
        matches!(self, Engine::Jit | Engine::JitHost | Engine::JitWasm)
    }
}

/// What the scheduler wired into this hart, as one borrow.
///
/// A [`TickCursor`] to publish this hart's position into, and the platform
/// timer it answers `time` from ([`LiveCounter`]) — one struct rather than two
/// fields because [`Exec`] was built **per guest instruction** under the
/// interpreter — it still is for [`Hart::step`] and for a translating
/// engine's single steps, though a scheduled budget now builds one
/// (`Hart::run_interpreted`) — and every reference it carries is a word
/// copied on every one of them. Measured on `benches/frame_time --only riscv-virt` under
/// callgrind — same workload, same state hash, so the guest work is identical
/// to the instruction — a second reference beside the cursor cost 3.56 G host
/// instructions, **+0.72%** of the whole program, all of it in
/// `Hart::step_to_exit` where the borrow is built. Through one borrow the same
/// program runs 488 600 407 037 against master's 491 265 275 294: **−0.54%**,
/// because the borrow is a pointer where the cursor alone was an `Option`.
#[derive(Debug, Default)]
pub(crate) struct Timing {
    /// Where this hart publishes how far into its round it has got, or `None`
    /// on a hart nothing scheduled.
    pub(crate) cursor: Option<TickCursor>,
    /// The platform timer, when its owner lets a hart read it at the hart's
    /// own position ([`Hart::attach_counter`]). `Session::time_src` is then
    /// this counter's cell.
    pub(crate) counter: Option<Arc<LiveCounter>>,
}

/// Everything the interpreter mutates, behind one lock.
#[derive(Debug)]
struct Session {
    state: State,
    /// Derived state: never serialized, invalidated by generation
    /// (`ROADMAP.md` §4.5).
    tlb: Tlb,
    space: Option<Arc<AddressSpace>>,
    /// This hart's registration in `space`'s global exclusive monitor.
    ///
    /// Derived state, like the TLB beside it: the architectural reservation is
    /// `State::reservation`, and this is the shared broadcast of it that lets a
    /// sibling hart's store break it. Held here rather than in `state` because
    /// it belongs to the *space*, and because a reset replaces `state` while
    /// leaving the hart plugged into the same memory. `None` if the space had
    /// no free slot, which leaves the reservation core-local.
    monitor: Option<MonitorSlot>,
    /// The platform timer, when a machine has one. Wiring rather than guest
    /// state, so it lives here beside `space` instead of in `state`: `reset`
    /// replaces `state`, and a reset must not unplug the clock.
    time_src: Option<Arc<AtomicU64>>,
    /// The scheduler-side wiring an execution borrow needs: where this hart
    /// publishes how far into its round it has got, and the platform timer it
    /// answers `time` from. See [`Timing`].
    ///
    /// Wiring, like `time_src` and for the same reason. Held inside the
    /// session rather than beside it so that reaching it costs no second lock
    /// on the step path: every route that builds an [`Exec`] already holds
    /// this one. See [`Hart::attach_cursor`].
    timing: Timing,
    /// The spin detector's per-hart state (`core::spin`).
    ///
    /// Wiring, like `cursor` and `time_src` above: a reset replaces `state`
    /// and a snapshot restore replaces it again, and neither must unplug a
    /// detector the machine attached.
    spin: spin::Watch,
    /// The idle-loop tracker (`core::idle`): derived, like `spin` — never
    /// saved, restarted every budget — and enabled with `idle-skip`.
    idle: crate::core::idle::Tracker<exec::IdleSnap>,
    /// What the interpreter has decoded lately, keyed on the encoding
    /// ([`isa::DecodeCache`]). Derived state, and unlike the TLB it is about
    /// no address space and no guest state at all, so nothing ever has to
    /// flush it.
    decode: isa::DecodeCache,
    /// What to add to the cycle count to get this hart's position in its
    /// clock domain, while a scheduled stretch is under way (`sched`).
    offset: Option<u64>,
    /// What to ask whether an access moved the end of the stretch under way.
    stops: Option<Stops>,
    /// The harts executing beside this one in a dispatched round, while a
    /// stretch is under way (`sched`; `core::sched::Peers`).
    peers: Option<Peers>,
    /// Cycles asleep that were stepped over: a diagnostic, not state.
    skipped: u64,
    /// The translation runtime, on a hart configured for it.
    ///
    /// Built on the first run rather than in `new`, because `new` performs no
    /// outward action (`ROADMAP.md` §4.4) and mapping a code buffer is one.
    /// Derived state throughout: never serialized, dropped by a reset and by a
    /// snapshot restore.
    #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
    jit: Option<Box<engine::Jit>>,
}

/// One RISC-V hart.
///
/// # Locking
///
/// Execution state sits behind one [`sync::Mutex`] at [`LockRank::BUS`], for
/// the same reason the 6502's does: a CPU is a bus master and holds this lock
/// while calling into device models, which take their own `DEVICE`-ranked
/// locks. The interrupt lines are *not* under it — they are atomics in
/// [`Lines`] — so a PLIC raising an external interrupt from inside a write the
/// hart itself issued cannot re-enter the hart's own critical section.
#[derive(Debug)]
pub struct Hart {
    cfg: Config,
    /// Which execution engine this hart runs on.
    ///
    /// Not in [`Config`] and not in the snapshot: it is neither architectural
    /// state nor something a lifted block's cache key may depend on, and a
    /// snapshot taken under one engine must restore under the other
    /// (`ROADMAP.md` phase 7's gate).
    engine: Engine,
    /// The instance named by `timer = …`, if a machine file named one. Held as
    /// a path rather than a handle because two-phase construction forbids
    /// reaching a sibling from `new`; it is resolved at bind, through
    /// [`BindCtx::export_cell`](crate::machine::BindCtx::export_cell).
    timer: Option<String>,
    lines: Arc<Lines>,
    session: sync::Mutex<Session>,
    /// Which architectural traps leave the hart instead of vectoring into the
    /// guest ([`ExitMask`]).
    ///
    /// An atomic rather than a field of [`Config`] because a consumer changes
    /// it *while the hart runs* — a level-3 run loop arms it once, a debugger
    /// adds `BREAKPOINT` and takes it away again — and because it must survive
    /// a reset, which replaces the whole execution state. It is deliberately
    /// not in the snapshot: see [`ExitingCore::set_exit_mask`].
    exits: AtomicU32,
    /// This hart's identity in `MemAttrs::requester`, assigned at bind time.
    requester: AtomicU32,
    /// The wire sinks handed out by [`Device::sink`], kept alive here — a net
    /// holds only a weak reference to a sink, so the device owns the strong
    /// one.
    pins: sync::Mutex<Pins>,
    /// *Unwind at your next instruction boundary* (`ROADMAP.md` §4.7), handed
    /// over by the machine layer with the runnable's cursor.
    ///
    /// A leaf-ranked lock read once per budget rather than per instruction, and
    /// wiring rather than state, so it is not snapshotted.
    exit: sync::Mutex<Option<ExitFlag>>,
    /// Whether time asleep in `wfi` or `h3.block` is stepped over (`sched`).
    idle_skip: bool,
    /// The slice this hart asks to be coupled at, or zero (`sched`).
    interleave: u64,
    /// The `unblock-out` output.
    outs: sched::Outputs,
}

/// The sinks this hart has published, one per input pin.
#[derive(Debug, Default)]
struct Pins {
    interrupts: Vec<(u64, Arc<InterruptPin>)>,
    reset: Option<Arc<ResetPin>>,
    irqs: Vec<Arc<IrqPin>>,
    unblock: Option<Arc<UnblockPin>>,
    hold: Option<Arc<HoldPin>>,
}

impl Hart {
    /// A hart in its power-on state, with no address space yet.
    ///
    /// Two-phase construction (`ROADMAP.md` §4.4): nothing observable happens
    /// until [`attach_space`](Hart::attach_space) and [`Device::realize`].
    #[must_use]
    pub fn new(cfg: Config) -> Hart {
        let mut cfg = cfg;
        // D without F is not a configuration the specification allows, and
        // silently honouring it would give a core whose FLW is illegal but
        // whose FLD is not.
        if cfg.ext.d {
            cfg.ext.f = true;
        }
        Hart {
            engine: Engine::Interp,
            timer: None,
            lines: Arc::new(Lines::default()),
            session: sync::Mutex::with_rank(
                LockRank::BUS,
                Session {
                    state: State::new(&cfg),
                    tlb: Tlb::new(),
                    space: None,
                    monitor: None,
                    time_src: None,
                    decode: isa::DecodeCache::new(),
                    offset: None,
                    stops: None,
                    peers: None,
                    skipped: 0,
                    timing: Timing::default(),
                    spin: spin::Watch::new(cfg.requester),
                    idle: crate::core::idle::Tracker::new(),
                    #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
                    jit: None,
                },
            ),
            exits: AtomicU32::new(ExitMask::NONE.bits()),
            requester: AtomicU32::new(cfg.requester.0),
            pins: sync::Mutex::new(Pins::default()),
            exit: sync::Mutex::new(None),
            idle_skip: false,
            interleave: 0,
            outs: sched::Outputs::new(),
            cfg,
        }
    }

    /// Build one from machine-description properties.
    ///
    /// # Errors
    ///
    /// If a property has the wrong type or an out-of-range value, or a
    /// property nothing here accepts was given — a typo'd property that was
    /// silently ignored is an afternoon lost.
    pub fn from_props(props: &Props) -> Result<Hart> {
        let mut r = props.reader();
        // A part is a whole configuration: it fixes the width, the extension
        // list, the privilege modes, the PMP and the alignment rule, so a
        // machine file that names one may not also set those.
        let part = match r.or_enum("part", "generic", PARTS)? {
            "hazard3" => Part::Hazard3,
            "k210" => Part::K210,
            _ => Part::Generic,
        };
        let preset = match part {
            Part::Hazard3 => Some(Config::hazard3()),
            Part::K210 => Some(Config::k210()),
            Part::Generic => None,
        };
        if preset.is_some() {
            for fixed in ["xlen", "isa", "pmp", "misaligned", "supervisor", "user"] {
                if props.contains(fixed) {
                    return Err(Error::Property(alloc::format!(
                        "`{fixed}` cannot be given with `part = \"{}\"`, which fixes it",
                        part.name()
                    )));
                }
            }
        }
        let xlen = match r.or_enum("xlen", "rv64", &["rv32", "rv64"])? {
            "rv32" => Xlen::Rv32,
            _ => Xlen::Rv64,
        };
        let isa = r.or("isa", String::from("imafdc"))?;
        let hartid = r.or("hartid", 0u64)?;
        let reset_vector = r.or("reset", preset.map_or(0x8000_0000u64, |p| p.reset_vector))?;
        let pmp_count = r.or_range("pmp", csr::PMP_ENTRIES as u64, 0..=csr::PMP_ENTRIES as u64)?;
        let misaligned = r.or("misaligned", true)?;
        let supervisor = r.or("supervisor", true)?;
        let user = r.or("user", true)?;
        let idle_skip = r.or("idle-skip", false)?;
        let interleave = r.or_range("interleave", 0u64, 0..=u64::MAX)?;
        // Both values are named in every build, so a machine file validates
        // the same everywhere and a build that cannot run one says *why*
        // rather than "expected one of `interp`".
        let want = r.or_enum(
            "engine",
            "interp",
            &["interp", "jit", "jit-host", "jit-wasm"],
        )?;
        let want_jit = want != "interp";
        // Validated here, resolved at bind: `new` allocates and checks, and
        // performs no outward action at all (`ROADMAP.md` §4.4).
        let timer = r.optional_link("timer")?.map(|l| String::from(l.as_str()));
        r.finish()?;

        let mut ext = Extensions {
            s: supervisor,
            u: user,
            ..Extensions::I
        };
        // The single-letter extensions, then the multi-letter ones separated
        // by underscores, as an ISA string spells them:
        // `imac_zba_zbb_zbs_zbkb_zcb_zcmp`.
        let mut names = isa.split('_');
        for letter in names.next().unwrap_or("").chars() {
            match letter {
                'i' => {}
                'm' => ext.m = true,
                'a' => ext.a = true,
                'f' => ext.f = true,
                'd' => ext.d = true,
                'c' => ext.c = true,
                'g' => {
                    ext.m = true;
                    ext.a = true;
                    ext.f = true;
                    ext.d = true;
                }
                other => {
                    return Err(Error::Property(alloc::format!(
                        "`isa` names extension `{other}`, which this core does not \
                         implement; it understands i, m, a, f, d, c and g, and after \
                         an underscore zba, zbb, zbs, zbkb, zcb and zcmp"
                    )));
                }
            }
        }
        for name in names {
            match name {
                // Always there.
                "zicsr" | "zifencei" => {}
                "zba" => ext.zba = true,
                "zbb" => ext.zbb = true,
                "zbs" => ext.zbs = true,
                "zbkb" => ext.zbkb = true,
                "zcb" => ext.zcb = true,
                "zcmp" => ext.zcmp = true,
                other => {
                    return Err(Error::Property(alloc::format!(
                        "`isa` names extension `{other}`, which this core does not \
                         implement; after an underscore it understands zba, zbb, zbs, \
                         zbkb, zcb and zcmp"
                    )));
                }
            }
        }
        if (ext.zcb || ext.zcmp) && !ext.c {
            return Err(Error::Property(String::from(
                "`isa` names zcb or zcmp without c: both are extensions of the \
                 compressed encodings",
            )));
        }
        if ext.zcmp && ext.d {
            return Err(Error::Property(String::from(
                "`isa` names both zcmp and d: Zcmp takes the encodings the compressed \
                 double-precision stack store has (Zc 1.0.4, \"Zcmp\")",
            )));
        }
        #[cfg(not(all(feature = "cpu-riscv-lift", feature = "jit")))]
        if want_jit {
            return Err(Error::Property(String::from(
                "`engine = \"jit\"` needs a build with the `cpu-riscv-lift` and `jit` \
                 features; this one has only the interpreter. Refused rather than \
                 interpreted silently, because an engine that is not the one you asked \
                 for is a measurement that quietly means nothing",
            )));
        }
        #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
        let engine = if want_jit {
            if !matches!(xlen, Xlen::Rv64) {
                return Err(Error::Property(String::from(
                    "`engine = \"jit\"` is RV64 only: the IR frontend refuses an RV32 \
                     configuration outright rather than silently mis-widening \
                     (`cpu::riscv::lift`). Use `engine = \"interp\"` for an RV32 hart",
                )));
            }
            match want {
                "jit-host" => Engine::JitHost,
                "jit-wasm" => Engine::JitWasm,
                _ => Engine::Jit,
            }
        } else {
            Engine::Interp
        };
        #[cfg(not(all(feature = "cpu-riscv-lift", feature = "jit")))]
        let engine = Engine::Interp;

        let cfg = match preset {
            Some(preset) => Config {
                hartid,
                reset_vector,
                ..preset
            },
            None => Config {
                xlen,
                ext,
                hartid,
                reset_vector,
                pmp_count: pmp_count as usize,
                misaligned,
                requester: RequesterId::ANONYMOUS,
                part,
            },
        };
        // A K210 has no published pipeline timing to model, and the lifted
        // subset is unprivileged code whose meaning 1.9.1 does not change:
        // every CSR access and fence leaves the block for the interpreter.
        if want_jit && part == Part::Hazard3 {
            return Err(Error::Property(alloc::format!(
                "`part = \"{}\"` runs on the interpreter only: the part is charged \
                 by its pipeline, which the translated engines do not model",
                part.name()
            )));
        }
        let mut hart = Hart::new(cfg);
        hart.engine = engine;
        hart.timer = timer;
        hart.idle_skip = idle_skip;
        hart.interleave = interleave;
        Ok(hart)
    }

    /// The same hart, running on `engine`.
    ///
    /// A consuming builder because an engine is chosen when a hart is built,
    /// like every other construction property; a machine file says
    /// `engine = "jit"` and reaches the same place through
    /// [`from_props`](Hart::from_props).
    #[must_use]
    pub fn with_engine(mut self, engine: Engine) -> Hart {
        self.engine = engine;
        self
    }

    /// Which execution engine this hart runs on.
    #[must_use]
    pub fn engine(&self) -> Engine {
        self.engine
    }

    /// What this hart's translated engine has done, or `None` on a hart
    /// running the interpreter.
    ///
    /// A statistic and never a behaviour — the engines are indistinguishable
    /// to the guest — but a backend whose coverage is unmeasured is a backend
    /// whose coverage rots, and this is what tells `jit` and `jit-host`
    /// apart. It also carries the number every per-block cost in a profile is
    /// divided by: [`JitStats::retired`] over [`JitStats::blocks`], which is
    /// what `benches/riscv_linux_boot.rs` prints.
    #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
    #[cfg_attr(docsrs, doc(cfg(all(feature = "cpu-riscv-lift", feature = "jit"))))]
    #[must_use]
    pub fn jit_stats(&self) -> Option<JitStats> {
        self.session.lock().jit.as_ref().map(|jit| jit.stats())
    }

    /// This hart's configuration.
    #[must_use]
    pub fn config(&self) -> Config {
        self.cfg
    }

    /// Give the hart the address space it executes from.
    pub fn attach_space(&self, space: Arc<AddressSpace>) {
        let mut session = self.session.lock();
        // The old registration goes back to the old space as this is replaced;
        // a reservation held over a change of address space is meaningless
        // anyway.
        session.monitor = MonitorSlot::new(Arc::clone(&space), RESERVATION_SHIFT);
        session.space = Some(space);
        // Everything derived from the old space is now about the wrong one:
        // the hart's translations, the shadow that carries host addresses out
        // of it, and every block lifted through it.
        session.tlb = Tlb::new();
        #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
        if let Some(jit) = session.jit.as_mut() {
            jit.flush();
        }
    }

    /// The address space this hart executes from, if one is attached.
    #[must_use]
    pub fn space(&self) -> Option<Arc<AddressSpace>> {
        self.session.lock().space.clone()
    }

    /// Set the id accesses this hart initiates carry.
    pub fn set_requester(&self, id: RequesterId) {
        self.requester.store(id.0, Ordering::Relaxed);
    }

    /// The configuration as it stands, with the bind-time requester folded in.
    fn effective_config(&self) -> Config {
        Config {
            requester: RequesterId(self.requester.load(Ordering::Relaxed)),
            ..self.cfg
        }
    }

    /// Read an integer register. `x0` reads as zero.
    #[must_use]
    pub fn x(&self, index: u32) -> u64 {
        self.session.lock().state.x[(index & 31) as usize]
    }

    /// Write an integer register. A write to `x0` is discarded.
    pub fn set_x(&self, index: u32, value: u64) {
        if index & 31 != 0 {
            let value = self.cfg.xlen.sext(value);
            self.session.lock().state.x[(index & 31) as usize] = value;
        }
    }

    /// Read a floating-point register, as raw bits.
    #[must_use]
    pub fn f(&self, index: u32) -> u64 {
        self.session.lock().state.f[(index & 31) as usize]
    }

    /// Write a floating-point register, as raw bits.
    pub fn set_f(&self, index: u32, value: u64) {
        self.session.lock().state.f[(index & 31) as usize] = value;
    }

    /// The program counter.
    #[must_use]
    pub fn pc(&self) -> u64 {
        self.session.lock().state.pc
    }

    /// Set the program counter.
    ///
    /// Truncated to the configured width rather than sign-extended: an RV32
    /// hart's address bus is 32 bits wide, so `0x8000_0000` is an address and
    /// not a negative number.
    pub fn set_pc(&self, pc: u64) {
        let pc = self.cfg.xlen.trunc(pc);
        self.session.lock().state.pc = pc;
    }

    /// The current privilege mode.
    #[must_use]
    pub fn priv_mode(&self) -> Priv {
        self.session.lock().state.csrs.priv_mode
    }

    /// A copy of the CSR file, for a debugger or a test.
    #[must_use]
    pub fn csrs(&self) -> Csrs {
        self.session.lock().state.csrs.clone()
    }

    /// Overwrite the CSR file.
    ///
    /// The TLB is dropped as well, because the new `satp` and `mstatus` are
    /// almost certainly not the old ones.
    pub fn set_csrs(&self, csrs: Csrs) {
        let mut session = self.session.lock();
        session.state.csrs = csrs;
        session.tlb.flush();
        #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
        if let Some(jit) = session.jit.as_mut() {
            jit.flush();
        }
    }

    /// Bus accesses charged since reset.
    #[must_use]
    pub fn cycles(&self) -> u64 {
        self.session.lock().state.cycles
    }

    /// Instructions retired since reset.
    #[must_use]
    pub fn instret(&self) -> u64 {
        self.session.lock().state.csrs.minstret
    }

    /// Whether a `WFI` is currently stalling the hart.
    #[must_use]
    pub fn is_waiting(&self) -> bool {
        self.session.lock().state.wfi
    }

    /// How many accesses the address space refused.
    ///
    /// Unlike a 6502, a RISC-V hart *can* report a bus fault to the guest — it
    /// becomes an access-fault exception — so this counter is a diagnostic
    /// rather than the only evidence. A machine whose memory map has a hole
    /// will show it climbing.
    #[must_use]
    pub fn bus_faults(&self) -> u64 {
        self.session.lock().state.faults
    }

    /// How many TLB lookups hit and how many missed.
    #[must_use]
    pub fn tlb_stats(&self) -> (u64, u64) {
        self.session.lock().tlb.stats()
    }

    /// Whether this hart's TLB carries the shadow the compiled fast path
    /// probes.
    ///
    /// Only the engine that reads one asks for it, and the point of being able
    /// to see that from outside is that a table nothing looks at is a cost
    /// with no benefit.
    // The gate is the one `mod engine` carries, not `jit` alone: the only
    // callers are that module's tests, and it needs the frontend *and* the
    // runtime. Gated on `jit` by itself this is dead code in any build that
    // takes the runtime without the RISC-V lift — which the sweep's random
    // feature combinations do draw, and `dead_code` is denied.
    #[cfg(all(test, feature = "cpu-riscv-lift", feature = "jit"))]
    pub(super) fn has_shadow(&self) -> bool {
        self.session.lock().tlb.has_shadow()
    }

    /// Drive one of the interrupt-pending bits directly.
    ///
    /// `mask` is one of the [`irq`] constants. This is the method a test or a
    /// hand-wired machine uses; a realized machine drives the same bits
    /// through [`InterruptPin`].
    pub fn set_interrupt(&self, mask: u64, asserted: bool) {
        self.lines.set_pending(mask, asserted);
    }

    /// The current interrupt-pending register.
    #[must_use]
    pub fn interrupts(&self) -> u64 {
        self.lines.pending()
    }

    /// Request a reset. It happens on the next [`step`](Hart::step), because
    /// a reset is a signal rather than a method call.
    pub fn request_reset(&self) {
        self.lines.request_reset();
    }

    /// Set the value the `time` CSR reports.
    ///
    /// The platform timer belongs to a CLINT, not to the hart, so a machine
    /// without one supplies the value this way. Nothing in the core reads a
    /// host clock (`ROADMAP.md` §0).
    ///
    /// A hart with a timer attached through [`attach_time`](Hart::attach_time)
    /// overwrites this on its next step, which is the intended precedence:
    /// the CLINT owns `mtime` whenever there is a CLINT.
    pub fn set_time(&self, now: u64) {
        self.session.lock().state.csrs.mtime = now;
    }

    /// Attach the platform timer the `time` CSR reads.
    ///
    /// `time` is architecturally a *view of the platform timer*, not a counter
    /// the hart owns: Volume II defines it as a read-only shadow of the memory
    /// mapped `mtime`, which belongs to the CLINT. Handing the hart the same
    /// cell the CLINT publishes is what makes the two agree.
    ///
    /// Without this, `time` reads whatever [`set_time`](Hart::set_time) last
    /// left — zero, in a machine that never calls it. That is not a small
    /// inaccuracy: an operating system computes its next deadline as
    /// `time + delta`, the CLINT's `mtime` is already past it, the timer
    /// interrupt fires immediately, and the guest live-locks reprogramming a
    /// timer that is always expired.
    ///
    /// The value is sampled once per [`step`](Hart::step), which is as often
    /// as a guest can observe it: reading `time` takes an instruction.
    pub fn attach_time(&self, timer: Arc<AtomicU64>) {
        let mut session = self.session.lock();
        session.time_src = Some(timer);
        session.timing.counter = None;
    }

    /// Attach the platform timer as a counter this hart reads **at its own
    /// position**.
    ///
    /// What [`attach_time`](Hart::attach_time) cannot do. A cell holds `mtime`
    /// at the CLINT's own tick, and the CLINT is caught up to a hart's live
    /// position only when the hart touches it — and, on a crystal two harts
    /// share, not even then, since neither may drag a shared device into the
    /// other's future. Linux reads `time` for every printk timestamp and
    /// every `sched_clock`, never touches the CLINT to do it, and so saw a
    /// clock that moved once per scheduler round: a millisecond, a million
    /// instructions at 1 GHz.
    ///
    /// With a counter, an instruction that reads `time` gets
    /// `max(CLINT tick, this hart's position in the CLINT's domain) + offset`
    /// (`core::sched::LiveCounter`), computed when the instruction executes
    /// and nowhere else. That is not a relaxation of Volume II's "`time` …
    /// reflects `mtime`": it is the value `mtime` holds at the instant this
    /// hart reads it, which is the value a load of `mtime` returns too.
    ///
    /// The per-step sample of the cell stays exactly as it was. What does *not*
    /// stay as it was is the one [`run_budget`](Hart::run_budget) takes as it
    /// returns: that used to read this counter's cell too, and a cell is only as
    /// fresh as the last catch-up, so the snapshot's `csrs.mtime` was **not**
    /// the same number on every engine. It is computed from the hart's own
    /// position now, through [`LiveCounter::read_at`] and for the same reason
    /// this method exists; `run_budget` has the measurement.
    pub fn attach_counter(&self, counter: Arc<LiveCounter>) {
        let mut session = self.session.lock();
        session.time_src = Some(counter.cell());
        session.timing.counter = Some(counter);
    }

    /// Execute one instruction, one trap entry, or one stalled `WFI` cycle.
    ///
    /// Returns the bus accesses charged, which is at least one — a caller can
    /// always make progress, and a stalled hart is visible through
    /// [`is_waiting`](Hart::is_waiting) rather than through a zero return.
    pub fn step(&self) -> u64 {
        self.step_to_exit().0
    }

    /// Execute one instruction, reporting an [`Exit`] if it produced one.
    ///
    /// The single-step half of [`ExitingCore::run_to_exit`]; `step` is this
    /// with the exit discarded, which is exactly right for a level-1 machine
    /// where the mask is empty and there is never one.
    pub fn step_to_exit(&self) -> (u64, Option<Exit>) {
        let (used, exit, _) = self.step_within(1);
        (used, exit)
    }

    /// [`step_to_exit`](Hart::step_to_exit) with `remaining` of a scheduler
    /// budget left, and what is left of it once an access has had its say:
    /// lower than `remaining` when the step reached a lazily-advanced device
    /// that now has an event inside the budget (`Exec::settle`).
    fn step_within(&self, remaining: u64) -> (u64, Option<Exit>, u64) {
        let cfg = self.effective_config();
        let exits = self.exit_mask();
        let mut session = self.session.lock();
        if self.lines.take_reset_request() {
            session.state = State::new(&cfg);
            session.tlb.flush();
        }
        let Session {
            state,
            tlb,
            space,
            monitor,
            time_src,
            timing,
            spin,
            decode,
            stops,
            ..
        } = &mut *session;
        if let Some(timer) = time_src {
            // Relaxed: `mtime` is a standalone counter, and nothing else the
            // CLINT publishes is ordered against it.
            state.csrs.mtime = timer.load(Ordering::Relaxed);
        }
        // Borrowed out of the session, not cloned: the lock is held for the
        // whole step, so the space cannot be detached underneath it, and a
        // clone here was a reference-count round trip -- two locked
        // read-modify-writes -- per guest instruction.
        let Some(space) = space.as_deref() else {
            return (0, None, remaining);
        };
        if cfg.ext.xh3power && self.lines.take_unblock() {
            state.unblocked = true;
        }
        let mut exec = Exec::new(
            state,
            tlb,
            space,
            &cfg,
            &self.lines,
            exits,
            monitor.as_ref(),
        )
        .with_timing(timing)
        .with_spin(spin)
        .with_decode(decode)
        // Offset zero: off a stretch, this hart's cycle count is the position
        // it publishes. `stops` is `None` outside `run_budget`.
        .with_stretch(0, stops.as_ref(), remaining, 0);
        let used = exec.step();
        let exit = exec.take_exit();
        let unblock = exec.unblock;
        let room = exec.room();
        drop(session);
        if unblock {
            // With the lock released, as every output is driven.
            self.outs.pulse_unblock();
        }
        (used, exit, room)
    }

    /// Advance the hart by one *unit of the configured engine*: one
    /// instruction under `Engine::Interp`, one translated block — or one
    /// instruction, where a block would be wrong — under either JIT engine.
    ///
    /// `remaining` is what is left of the caller's budget, and it is not
    /// advisory: a block that spends it leaves at its next guest instruction
    /// boundary, so a hart stops on the same instruction whichever engine
    /// drives it. See `engine`'s module documentation for why that matters as
    /// far as the machine's state hash.
    ///
    /// The third number is what is left of `remaining` once the unit's
    /// accesses have had their say: `remaining` itself unless one reached a
    /// lazily-advanced device that now has an event inside the budget, in
    /// which case it is where that event falls, counted from the start of
    /// this call (`Exec::settle`). The caller lowers its allowance to it.
    fn advance(&self, remaining: u64) -> (u64, Option<Exit>, u64) {
        #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
        if self.engine.translates() {
            let cfg = self.effective_config();
            let exits = self.exit_mask();
            let mut session = self.session.lock();
            if self.lines.take_reset_request() {
                session.state = State::new(&cfg);
                session.tlb.flush();
                if let Some(jit) = session.jit.as_mut() {
                    jit.flush();
                }
            }
            if session.jit.is_none() {
                session.jit = Some(Box::new(engine::Jit::new(self.engine)));
            }
            // The shadow the compiled fast path probes, over the space this
            // hart is on. It lives inside the hart's own TLB
            // (`mmu::Tlb::attach_shadow`) because every path that evicts from
            // that TLB has to evict from this one, and only some of them go
            // through the engine — so it is also re-attached rather than
            // assumed, since `attach_space` throws the whole TLB away.
            if !session.tlb.has_shadow()
                && session.jit.as_ref().is_some_and(|jit| jit.wants_shadow())
                && let Some(space) = session.space.clone()
            {
                session.tlb.attach_shadow(space);
            }
            let Session {
                state,
                tlb,
                space,
                monitor,
                time_src,
                timing,
                spin,
                jit,
                stops,
                ..
            } = &mut *session;
            if let Some(timer) = time_src {
                state.csrs.mtime = timer.load(Ordering::Relaxed);
            }
            let Some(space) = space.clone() else {
                return (0, None, remaining);
            };
            let jit = jit.as_mut().expect("just installed");
            return engine::advance(
                jit,
                state,
                tlb,
                &space,
                &cfg,
                &self.lines,
                exits,
                monitor.as_ref(),
                timing,
                spin,
                stops.as_ref(),
                remaining,
            );
        }
        self.step_within(remaining)
    }

    /// Execute until at least `budget` accesses have been charged.
    ///
    /// On the configured engine, so a hart running a JIT engine runs blocks
    /// here as it does under the scheduler. Unlike
    /// [`run_budget`](Hart::run_budget) this carries no debt: it is the plain
    /// "run about this much" helper, and the overrun is in the number it
    /// returns.
    pub fn run(&self, budget: u64) -> u64 {
        self.session.lock().spin.refresh();
        let mut used = 0;
        while used < budget {
            let (n, ..) = self.advance(budget - used);
            if n == 0 {
                break;
            }
            used += n;
        }
        used
    }

    /// Run a scheduler budget, reporting exactly what was consumed — never
    /// more.
    ///
    /// An instruction cannot be stopped half way, so the last one of a budget
    /// usually runs past its end. The scheduler treats an overrun as fatal,
    /// and rightly: the overrun has already executed past an event that should
    /// have stopped it. So the overshoot is *carried* — deducted from the next
    /// budget — which keeps the hart's access count and the domain's tick
    /// count in step over any number of quanta while never letting a single
    /// one overrun.
    ///
    /// # It also re-samples the platform timer as it returns
    ///
    /// `csrs.mtime` is a cache of the CLINT's `mtime` cell, refreshed at the
    /// start of every `Hart::advance` so that a `rdtime` reads a
    /// current value. That much is engine-independent on its own: a CSR access
    /// is outside the lifted subset, so it gets an `advance` of its own under
    /// every engine.
    ///
    /// It is not enough for the *snapshot*, and it stops being enough the
    /// moment `mtime` can move inside a scheduler round. The cache would then
    /// hold the cell as of the last instruction under `interp` and as of the
    /// start of the last **block** under either JIT — one guest state, two
    /// hashes, which `ROADMAP.md` §0 forbids. So the budget takes one more
    /// sample as it returns, and it is taken once per round rather than once
    /// per instruction, which is why it is here rather than beside the other
    /// one.
    ///
    /// **That sample is computed from this hart's own position, not read out of
    /// the cell**, and the difference is a defect a real kernel found. This
    /// used to say *"all three engines finish a budget on the same guest
    /// instruction … so that sample is the same number on all three"*. The
    /// premise is true and the conclusion does not follow: `Session::time_src`
    /// is the CLINT's *published* cell, and a cell is only as fresh as the last
    /// catch-up. A catch-up happens where a hart publishes a position that
    /// crosses the chip's deadline, and the interpreter publishes on **every
    /// bus cycle including every instruction fetch** while a translated block
    /// makes no fetches at all. So a chain that touched no device left the cell
    /// where the previous round's last access had put it, and two harts that
    /// had retired the same instruction cached different numbers.
    ///
    /// Measured on `riscv-virt` with Debian's installer kernel through
    /// `tests/engine_longrun.rs`: `engine=jit` parted from the interpreter at
    /// quantum 308, 0.307 s of guest time, naming this one field — `mtime`
    /// `0x2eda06` interpreted against `0x2ed830` translated, 470 ticks of the
    /// board's 10 MHz timer behind. `jit` and not only `jit-host`, which is
    /// what says it is not the inlined memory path.
    ///
    /// [`LiveCounter::read_at`] is the repair and it is the same call
    /// `Exec::refresh_time` already makes for a guest's own `rdtime`: the value
    /// is a function of `State::cycles`, which every engine agrees on at every
    /// instruction boundary, so it cannot depend on how many times this hart
    /// happened to publish. A board that wired only a cell and no counter, or a
    /// hart nothing scheduled, keeps the old read — there is no position to ask
    /// about, and nothing on such a board moves `mtime` inside a round either.
    ///
    /// It is load-bearing on every board with a CLINT: `mtime` moves inside a
    /// round wherever a hart's own access catches the chip up, and the cache
    /// would otherwise hold the cell as of a different guest instruction on
    /// each engine. What a guest *reads* from `time` does not come from this
    /// cache any more — [`attach_counter`](Hart::attach_counter) computes that
    /// at the hart's own position when the instruction executes — so this
    /// sample's only consumer is the snapshot, which is exactly what it is
    /// for.
    ///
    /// # It can end short of `ticks`, at an event a device took on
    ///
    /// A round's end is fixed before the hart runs, from the events the
    /// board's lazily-advanced devices have then; a write to `mtimecmp` gives
    /// the CLINT one the round was not bounded by, and the CLINT drives `mtip`
    /// where it is caught up. A hart that arms its timer and then runs out of
    /// RAM catches nothing up, so the interrupt used to wait for the round's
    /// end — a millisecond on `riscv-virt`. Every access now asks the
    /// scheduler whether it moved the end of the budget in (`Exec::settle`,
    /// `core::sched::TickCursor::settle`), and the answer lowers this loop's
    /// allowance: the hart stops at the first instruction boundary at or past
    /// the event, reports the lowered allowance as consumed, carries the
    /// overrun as debt, and the scheduler ends the round there.
    /// `tests/riscv_virt_midround_timer.rs` is the reproduction, on every
    /// engine.
    pub fn run_budget(&self, ticks: u64) -> u64 {
        if self.stretches() {
            return self.run_budget_stretch(ticks);
        }
        let owed = {
            let mut session = self.session.lock();
            // Once per scheduler round, which is the granularity a change of
            // arming takes effect at — the per-load path holds a copy and
            // touches no atomic (`core::spin`).
            session.spin.refresh();
            session.state.debt
        };
        if owed >= ticks {
            self.session.lock().state.debt = owed - ticks;
            return ticks;
        }
        if self.lines.held() {
            // Clock or supply off for the budget (`sched::HoldPin`). Checked
            // once a budget on this path: a hold begins at a scheduling
            // boundary, where the device that raises it is caught up.
            let mut session = self.session.lock();
            Self::hold_for(&mut session, ticks - owed);
            session.state.debt = 0;
            return ticks;
        }
        // What every access of this call asks whether it moved the end of the
        // budget in (`Exec::settle`): taken once per call, as a stretch takes
        // it, and dropped as the call returns because it answers for this
        // round alone.
        {
            let mut session = self.session.lock();
            session.stops = session.timing.cursor.as_ref().and_then(TickCursor::stops);
        }
        let exit = self.exit.lock().clone();
        let mut allowance = ticks - owed;
        let mut used = 0u64;
        if self.interprets() {
            (used, allowance) = self.run_interpreted(allowance, exit.as_ref());
        } else {
            while used < allowance {
                let (n, _, room) = self.advance(allowance - used);
                if n == 0 {
                    break;
                }
                // A write that started a timer, a comparator moved into this
                // round: the device's new event is where this budget now ends,
                // and from here on it is an end like any other — the first
                // instruction boundary at or past it stops the loop, under every
                // engine, and the overrun is carried as debt.
                allowance = allowance.min(used.saturating_add(room));
                used += n;
                // `ROADMAP.md` §4.7's block-boundary check. Nothing raises the flag
                // during an ordinary run, so this is bit-identical to the loop
                // without it until somebody stops the world, and returning early is
                // already a legal report — the `n == 0` arm above takes the same
                // exit and the debt bookkeeping below already handles it.
                if exit.as_ref().is_some_and(ExitFlag::raised) {
                    break;
                }
            }
        }
        let mut session = self.session.lock();
        // The platform-timer cache, brought level one last time — see this
        // method's documentation for why the per-`advance` sample is not enough
        // for the snapshot, and why this one is computed from the hart's own
        // position instead of read out of the CLINT's cell.
        let sampled = match (&session.timing.counter, &session.timing.cursor) {
            (Some(counter), Some(cursor)) => Some(counter.read_at(cursor, session.state.cycles)),
            // No counter (a board that wired only a cell) or no cursor (a hart
            // nobody scheduled): there is no position to ask about, so the cell
            // is all there is — which is what this line was for every board
            // before `attach_counter` existed.
            _ => session
                .time_src
                .as_ref()
                .map(|timer| timer.load(Ordering::Relaxed)),
        };
        if let Some(now) = sampled {
            session.state.csrs.mtime = now;
        }
        session.stops = None;
        if used >= allowance {
            // `ticks`, unless an access moved the end of the budget in: then
            // the lowered allowance, which the scheduler ends the round on.
            session.state.debt = used - allowance;
            owed + allowance
        } else {
            session.state.debt = 0;
            owed + used
        }
    }

    /// Whether this hart runs on the interpreter (`Engine::Interp`).
    #[inline]
    fn interprets(&self) -> bool {
        matches!(self.engine, Engine::Interp)
    }

    /// [`run_budget`](Hart::run_budget)'s loop under the interpreter: step
    /// until `allowance` cycles have been charged, and return the cycles
    /// charged and the allowance as an access may have lowered it.
    ///
    /// # One lock and one borrow per budget, not per instruction
    ///
    /// This used to be [`advance`](Hart::advance) in a loop, which is
    /// [`step_within`](Hart::step_within): the session lock, the reset
    /// latch's swap, a fresh [`Exec`] — and with it a fresh fetch page, so
    /// every instruction's first fetch went back to the read cache for a
    /// span and dropped it again — all paid per guest instruction. Profiled
    /// with `perf` on the frame-time bench's `riscv-virt` loop, the lock,
    /// the swap, the span's reference count going up and down, and the span
    /// lookup were over four fifths of the host's time; the row ran at
    /// 432 ms a frame against 146 ms with this. Here they are paid once per
    /// budget, as a stretch pays them (`sched`), and the per-instruction
    /// checks that remain are loads.
    ///
    /// # And nothing a device can see moves
    ///
    /// This is *not* a stretch, whose published position is anchored to the
    /// scheduler and whose fetches publish only from a new page: a hart on
    /// this path publishes its own cycle count (offset zero), and the first
    /// fetch of every step still publishes it, as the per-step borrow's
    /// always did (`Exec::publishing_first_fetch`). Everything else a step
    /// read at its start is read at the same point here: the reset latch,
    /// the unblock latch, the platform-timer cache, and the safe point's
    /// exit flag after it. The stretch's count of cycles is re-anchored at
    /// every step (`Exec::rearm_at`), so where an access moves the end of
    /// the budget in is computed exactly as it was. The frame-hash golden,
    /// `riscv_virt_engines`' cross-engine hashes and the differential tests
    /// are what hold this to that.
    fn run_interpreted(&self, mut allowance: u64, exit: Option<&ExitFlag>) -> (u64, u64) {
        /// Why the inner loop let go of its borrow.
        enum Paused {
            /// The budget is spent, the world is stopping, or there is no
            /// address space: the call is over.
            Stop,
            /// The reset input latched a request.
            Reset,
            /// The step posted an unblock signal, pulsed with the lock
            /// released.
            Pulse,
        }
        let cfg = self.effective_config();
        let exits = self.exit_mask();
        let mut used = 0u64;
        let mut session = self.session.lock();
        while used < allowance {
            let paused = {
                let Session {
                    state,
                    tlb,
                    space,
                    monitor,
                    time_src,
                    timing,
                    spin,
                    decode,
                    stops,
                    ..
                } = &mut *session;
                let Some(space) = space.as_deref() else {
                    break;
                };
                let mut exec = Exec::new(
                    state,
                    tlb,
                    space,
                    &cfg,
                    &self.lines,
                    exits,
                    monitor.as_ref(),
                )
                .with_timing(timing)
                .with_spin(spin)
                .with_decode(decode)
                .with_stretch(0, stops.as_ref(), allowance, used)
                .publishing_first_fetch();
                let paused = loop {
                    // A load, not the latch's swap: a reset is taken where
                    // the borrow is let go of.
                    if self.lines.reset_requested() {
                        break Paused::Reset;
                    }
                    if let Some(timer) = time_src {
                        // Relaxed: as `step_within`'s.
                        exec.st.csrs.mtime = timer.load(Ordering::Relaxed);
                    }
                    if cfg.ext.xh3power && self.lines.take_unblock() {
                        exec.st.unblocked = true;
                    }
                    exec.rearm_at(used);
                    let n = exec.step();
                    // Discarded, as `run_budget` always discarded it: a
                    // scheduled hart has no one to report an exit to.
                    let _ = exec.take_exit();
                    used += n;
                    allowance = exec.room();
                    if exec.unblock {
                        break Paused::Pulse;
                    }
                    if exit.is_some_and(ExitFlag::raised) || used >= allowance {
                        break Paused::Stop;
                    }
                };
                // The borrow's allowance stands whether or not the last step
                // lowered it; one that stopped for a reset or a pulse carries
                // on under a new borrow from where this one left it.
                allowance = exec.room();
                paused
            };
            match paused {
                Paused::Stop => break,
                Paused::Reset => {
                    if self.lines.take_reset_request() {
                        session.state = State::new(&cfg);
                        session.tlb.flush();
                    }
                }
                Paused::Pulse => {
                    drop(session);
                    self.outs.pulse_unblock();
                    if exit.is_some_and(ExitFlag::raised) {
                        return (used, allowance);
                    }
                    session = self.session.lock();
                }
            }
        }
        (used, allowance)
    }

    /// Keep the cursor the machine layer hands every runnable device: **both**
    /// halves of it.
    ///
    /// The safe point's exit flag is cached beside the session so
    /// [`run_budget`](Hart::run_budget) can test it between blocks without
    /// taking a lock. The *position* half goes into the session, where
    /// `exec::Exec::publish_position` publishes this hart's bus-access counter
    /// to it as the hart runs.
    ///
    /// # Why the position half is not optional
    ///
    /// It used to be dropped, on the argument that "nothing on a RISC-V board
    /// is sampled inside an instruction the way a PPU is". The CLINT is: it is
    /// a lazily advanced device, `Registers::read` catches it up before
    /// answering, and what it catches up *to* is whatever the running
    /// runnable last published. With nothing published, every `mtime` a guest
    /// reads inside a round is the value the round opened with — `mtime`
    /// quantised to the scheduler's grid — and a comparator can only be
    /// crossed at a round boundary, which makes `engine`'s `mtip`-inside-a-
    /// block seam unreachable from any guest.
    /// `engine_longrun`'s `the_clint_advances_while_the_hart_is_running` is
    /// the reproduction.
    pub fn attach_cursor(&self, cursor: &TickCursor) {
        *self.exit.lock() = Some(cursor.exit_flag());
        self.couple(cursor);
        self.session.lock().timing.cursor = Some(cursor.clone());
    }

    /// Bring `sleepdeep` into line with the hart's state (`sched::Outputs`).
    /// Called with no lock held; one load for a hart nothing listens to.
    fn publish_sleep(&self, force: bool) {
        if !self.outs.deep_wired() {
            return;
        }
        let deep = sched::sleeping_deep(&self.session.lock().state);
        self.outs.drive_deep(deep, force);
    }

    /// Accesses owed to the next budget — see [`run_budget`](Hart::run_budget).
    #[must_use]
    pub fn cycle_debt(&self) -> u64 {
        self.session.lock().state.debt
    }

    /// Run until the budget is exhausted or an armed trap leaves the hart.
    ///
    /// The level-3 run loop (`ROADMAP.md` §2.1). Scheduler debt is paid down
    /// exactly as [`run_budget`](Hart::run_budget) pays it, so a hart can be
    /// driven this way and by the machine scheduler without two tick
    /// accountings — and an exit reports only what it really consumed, because
    /// the caller resumes it rather than the scheduler.
    pub fn run_to_exit_ticks(&self, ticks: u64) -> Run {
        let owed = self.session.lock().state.debt;
        if owed >= ticks {
            self.session.lock().state.debt = owed - ticks;
            return Run::completed(Consumed::new(ticks));
        }
        let allowance = ticks - owed;
        let mut used = 0u64;
        while used < allowance {
            let (n, exit, _) = self.advance(allowance - used);
            if n == 0 {
                break;
            }
            used += n;
            if let Some(exit) = exit {
                // An exit ends the quantum early. The instruction that exited
                // may still have overrun the budget, so the overshoot is
                // carried exactly as `run_budget` carries it: over any number
                // of quanta the reported ticks and the executed accesses stay
                // in step, and no single quantum ever overruns.
                let total = owed + used;
                self.session.lock().state.debt = total.saturating_sub(ticks);
                return Run::exited(Consumed::new(total.min(ticks)), exit);
            }
        }
        if used >= allowance {
            self.session.lock().state.debt = used - allowance;
            Run::completed(Consumed::new(ticks))
        } else {
            self.session.lock().state.debt = 0;
            Run::completed(Consumed::new(owed + used))
        }
    }

    /// Where a virtual address is mapped, as a debugger asks it.
    ///
    /// `None` is "the tables map nothing there". With `satp` in bare mode — and
    /// always in machine mode, which RISC-V never translates — this is the
    /// identity and cannot fail.
    ///
    /// Side-effect free by construction rather than by care: the walk is handed
    /// a [`mmu::ReadPte`] and so **cannot** set an accessed or dirty bit, it
    /// does not consult or fill the hart's TLB, it charges no cycles, and its
    /// descriptor reads carry [`MemAttrs::DEBUG`]. It is also permission-free —
    /// it answers where the page is, not whether an access would be allowed —
    /// so a supervisor with `SUM` clear can still be asked to show a user page.
    /// See [`Device::debug_translate`].
    #[must_use]
    pub fn translate_debug(&self, va: u64) -> Option<u64> {
        let cfg = self.effective_config();
        let session = self.session.lock();
        let space = session.space.as_ref()?;
        exec::debug_translate(&session.state, space, &cfg, va)
    }

    /// Disassemble `count` instructions starting at the **virtual** address
    /// `pc`, reading guest memory with debug attributes.
    ///
    /// This is the one to hand [`pc`](Hart::pc). Every halfword is translated
    /// through [`translate_debug`](Hart::translate_debug), so a listing that
    /// runs off the end of a mapped page carries on with a hole naming
    /// [`Missing::Untranslated`](disasm::Missing::Untranslated) rather than
    /// stopping — the count is always what was asked for.
    ///
    /// Debug attributes are the point: a monitor listing the code around the
    /// program counter must not pop a FIFO or clear a status bit on the way,
    /// and neither must the page-table walk that finds it.
    #[must_use]
    pub fn disassemble_virtual(&self, pc: u64, count: usize) -> Vec<disasm::Disassembled> {
        let Some(space) = self.space() else {
            return Vec::new();
        };
        let xlen = self.cfg.xlen;
        let attrs = MemAttrs::DEBUG.with_requester(self.effective_config().requester);
        disasm::disassemble_run_with(pc, count, xlen, self.cfg.ext.zc(), |addr| {
            let phys = self
                .translate_debug(addr)
                .ok_or(disasm::Missing::Untranslated)?;
            space
                .read(phys, Width::U16, attrs)
                .map(|v| v as u16)
                .map_err(|_| disasm::Missing::Unmapped)
        })
    }

    /// Disassemble `count` instructions starting at the **physical** address
    /// `addr`.
    ///
    /// The untranslated form, and it is not a legacy shim: a monitor inspecting
    /// a firmware image, a board bring-up test and every conformance harness in
    /// the tree genuinely want a bus address. The caller says which it means —
    /// that is why neither of these is called `disassemble`.
    #[must_use]
    pub fn disassemble_physical(&self, addr: u64, count: usize) -> Vec<disasm::Disassembled> {
        let Some(space) = self.space() else {
            return Vec::new();
        };
        let xlen = self.cfg.xlen;
        let attrs = MemAttrs::DEBUG.with_requester(self.effective_config().requester);
        disasm::disassemble_run_with(addr, count, xlen, self.cfg.ext.zc(), |at| {
            space
                .read(at, Width::U16, attrs)
                .map(|v| v as u16)
                .map_err(|_| disasm::Missing::Unmapped)
        })
    }
}

/// The processors `part = …` names.
const PARTS: &[&str] = &["generic", "hazard3", "k210"];

/// The `cpu.riscv` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: "cpu.riscv",
    version: 1,
    summary: "RISC-V RV64GC / RV32 hart with M/S/U modes, Sv39 paging and software IEEE-754",
    properties: &[
        PropertySpec {
            name: "part",
            kind: ValueKind::Str,
            required: false,
            summary: "a particular processor: `hazard3` is the RP2350's, with its extensions, \
                      CSRs, interrupt controller and instruction timings; `k210` the Kendryte K210's RV64GC \
                      with privileged specification 1.9.1 (default `generic`)",
        },
        PropertySpec {
            name: "idle-skip",
            kind: ValueKind::Bool,
            required: false,
            summary: "step over the time a hart spends asleep in `wfi` or `h3.block`, and \
                      the iterations of a confirmed idle loop (default false)",
        },
        PropertySpec {
            name: "interleave",
            kind: ValueKind::Uint,
            required: false,
            summary: "couple this hart to the others on its board that ask the same, so a \
                      signal between them lands at the instruction that sent it; the value \
                      is how many cycles two awake harts may run apart (default 0: off)",
        },
        PropertySpec {
            name: "xlen",
            kind: ValueKind::Str,
            required: false,
            summary: "register width: `rv32` or `rv64` (default rv64)",
        },
        PropertySpec {
            name: "isa",
            kind: ValueKind::Str,
            required: false,
            summary: "extension letters beyond I: any of `mafdc`, or `g` for `imafd`; then \
                      any of `_zba`, `_zbb`, `_zbs`, `_zbkb`, `_zcb`, `_zcmp`",
        },
        PropertySpec {
            name: "hartid",
            kind: ValueKind::Uint,
            required: false,
            summary: "the value `mhartid` reports",
        },
        PropertySpec {
            name: "reset",
            kind: ValueKind::Uint,
            required: false,
            summary: "the address the program counter starts at (default 0x80000000)",
        },
        PropertySpec {
            name: "pmp",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many PMP entries are implemented; 0 means PMP is absent",
        },
        PropertySpec {
            name: "misaligned",
            kind: ValueKind::Bool,
            required: false,
            summary: "whether misaligned loads and stores are performed rather than trapped",
        },
        PropertySpec {
            name: "supervisor",
            kind: ValueKind::Bool,
            required: false,
            summary: "whether supervisor mode is implemented",
        },
        PropertySpec {
            name: "user",
            kind: ValueKind::Bool,
            required: false,
            summary: "whether user mode is implemented",
        },
        PropertySpec {
            name: "engine",
            kind: ValueKind::Str,
            required: false,
            summary: "which execution engine: `interp`, `jit` (the translation runtime), \
                      or `jit-host` (the same, with the host code generator). Both JIT \
                      values are RV64 only and need `cpu-riscv-lift` and `jit`",
        },
        PropertySpec {
            name: "timer",
            kind: ValueKind::Link,
            required: false,
            summary: "the object whose platform timer the `time` CSR reads (`timer = clint`)",
        },
    ],
    construct: |props| Ok(Box::new(Hart::from_props(props)?)),
};

/// Register the RISC-V core with a
/// [`Catalog`](crate::machine::Catalog), under the family key `cpu-riscv`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
pub fn register(c: &mut crate::machine::Catalog) -> crate::core::Result<()> {
    c.family("cpu-riscv", |c| {
        #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
        c.add_trace_hook(trace::HOOK);
        c.add_gdb_arch(&gdb::RISCV);
        c.add_classes(register_classes, bind, [schema()])
    })
}

/// Add this core's class to a registry.
///
/// Registration is explicit per feature rather than link-time magic
/// (`ROADMAP.md` §4.4), so the machine assembly layer calls this from its own
/// `#[cfg(feature = "cpu-riscv")]` arm.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register_classes(reg: &mut Registry) -> Result<()> {
    reg.add(&CLASS)
}

/// Which interrupt-pending bit a named input pin drives.
///
/// The names are the specification's, minus the trailing `P`: `meip` is the
/// machine external interrupt pin a PLIC drives, `mtip` the timer a CLINT
/// drives, `msip` the software interrupt, and the two supervisor pins the same
/// for a delegated platform.
fn pin_mask(port: &str) -> Option<u64> {
    match port {
        "meip" => Some(irq::MEI),
        "mtip" => Some(irq::MTI),
        "msip" => Some(irq::MSI),
        "seip" => Some(irq::SEI),
        "stip" => Some(irq::STI),
        _ => None,
    }
}

impl Device for Hart {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    /// The debug surface's route to the MMU: this is how a gdb `m` packet
    /// naming a virtual address reaches the right physical one.
    fn debug_translate(&self, va: u64) -> DebugTranslation {
        match self.translate_debug(va) {
            Some(pa) => DebugTranslation::Mapped(pa),
            None => DebugTranslation::Unmapped,
        }
    }

    fn exceptions(&self) -> Option<Vec<crate::core::trace::ExceptionCount>> {
        Some(self.lines.trap_report())
    }

    fn set_spin_detector(&self, cpu: u32, detector: Option<Arc<spin::Detector>>) -> bool {
        self.session.lock().spin.attach(cpu, detector);
        true
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward. A hart with no address space cannot fetch, but
        // realize runs *before* the machine binds one — that check belongs to
        // `Instance::bind`, which is where the space arrives.
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        // The fan-in can only be built now: it is told its sources at
        // construction and no `WireId` existed when this hart was made.
        let mut pins = self.pins.lock();
        if port == "reset" {
            let pin = Arc::new(ResetPin::new(Arc::clone(&self.lines), sources));
            pins.reset = Some(Arc::clone(&pin));
            return Some(SinkPin { sink: pin, line: 0 });
        }
        if port == "hold" {
            let pin = Arc::new(HoldPin::new(Arc::clone(&self.lines), sources));
            pins.hold = Some(Arc::clone(&pin));
            return Some(SinkPin { sink: pin, line: 0 });
        }
        if port == "unblock-in" && self.cfg.ext.xh3power {
            let pin = Arc::new(UnblockPin::new(Arc::clone(&self.lines), sources));
            pins.unblock = Some(Arc::clone(&pin));
            return Some(SinkPin { sink: pin, line: 0 });
        }
        if let Some(line) = sched::irq_line(port, self.cfg.ext.xh3irq) {
            let pin = Arc::new(IrqPin::new(Arc::clone(&self.lines), line, sources));
            pins.irqs.push(Arc::clone(&pin));
            return Some(SinkPin { sink: pin, line });
        }
        // On a hart with an Xh3irq controller `meip` is the controller's
        // output, not a pin.
        if port == "meip" && self.cfg.ext.xh3irq {
            return None;
        }
        let mask = pin_mask(port)?;
        let pin = Arc::new(InterruptPin::new(Arc::clone(&self.lines), mask, sources));
        pins.interrupts.push((mask, Arc::clone(&pin)));
        Some(SinkPin {
            sink: pin,
            line: mask.trailing_zeros(),
        })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port == "unblock-out" && self.cfg.ext.xh3power {
            self.outs.connect(source);
            return Ok(());
        }
        if port == "sleepdeep" && self.cfg.ext.xh3power {
            self.outs.connect_sleepdeep(source);
            self.publish_sleep(true);
            return Ok(());
        }
        Err(Error::Config {
            at: port.to_string(),
            message: "a RISC-V hart drives `unblock-out` and `sleepdeep`, and only one with \
                      Xh3power (`part = \"hazard3\"`)"
                .to_string(),
        })
    }

    fn is_runnable(&self) -> bool {
        true
    }

    fn run_parked(&self) -> Option<u64> {
        self.parked()
    }

    fn run(&self, budget: Budget) -> Consumed {
        let used = self.run_budget(budget.ticks);
        self.publish_sleep(false);
        Consumed::new(used)
    }

    fn attach_cursor(&self, cursor: TickCursor) {
        Hart::attach_cursor(self, &cursor);
    }

    fn reset(&self, kind: ResetKind) {
        let cfg = self.effective_config();
        let mut session = self.session.lock();
        session.state = State::new(&cfg);
        // `State::new` drops the architectural reservation; the global half
        // lives in the space and has to be dropped with it.
        if let Some(monitor) = session.monitor.as_ref() {
            monitor.clear();
        }
        session.tlb.flush();
        // Translations are derived state and a reset is a topology-free way to
        // change every byte in RAM (`ROADMAP.md` §4.5).
        #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
        if let Some(jit) = session.jit.as_mut() {
            jit.flush();
        }
        drop(session);
        self.publish_sleep(false);
        if kind.is_power_on() {
            // A cold start has nothing driving the interrupt pins yet. A warm
            // one does, and clearing them would make the reset lie about the
            // machine.
            self.lines.set_all_pending(0);
            self.lines.set_all_irq(0);
            self.lines.take_unblock();
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let session = self.session.lock();
        let s = &session.state;
        for r in s.x {
            w.write_u64(r)?;
        }
        for r in s.f {
            w.write_u64(r)?;
        }
        w.write_u64(s.pc)?;
        w.write_u64(s.cycles)?;
        w.write_u64(s.debt)?;
        w.write_u64(s.faults)?;
        w.write_bool(s.wfi)?;
        match s.reservation {
            None => w.write_bool(false)?,
            Some(addr) => {
                w.write_bool(true)?;
                w.write_u64(addr)?;
            }
        }
        let c = &s.csrs;
        w.write_u8(c.priv_mode.bits() as u8)?;
        for v in [
            c.mstatus,
            c.medeleg,
            c.mideleg,
            c.mie,
            c.mtvec,
            c.mcounteren,
            c.mcountinhibit,
            c.mscratch,
            c.mepc,
            c.mcause,
            c.mtval,
            c.menvcfg,
            c.stvec,
            c.scounteren,
            c.sscratch,
            c.sepc,
            c.scause,
            c.stval,
            c.satp,
            c.senvcfg,
            c.fcsr,
            c.minstret,
            c.mcycle,
            c.mtime,
        ] {
            w.write_u64(v)?;
        }
        w.write_u64(c.pmp_count as u64)?;
        for byte in c.pmpcfg {
            w.write_u8(byte)?;
        }
        for addr in c.pmpaddr {
            w.write_u64(addr)?;
        }
        // The interrupt lines are architectural: a restored machine whose
        // timer was already firing must still see it. The raw word, so that
        // the controller's supervisor line and the software `SEIP` bit come
        // back as the two things they are.
        w.write_u64(self.lines.raw())?;
        if self.cfg.part == Part::Hazard3 {
            // What a Hazard3 has that a generic hart does not, after
            // everything the two share so that a generic hart's chunk is
            // what it always was.
            w.write_bool(s.blocked)?;
            // An unblock signal still on the input is written as taken, so
            // that a restored hart needs no latch of its own to be the hart
            // that was saved (`Hart::parked` answers alike for both).
            w.write_bool(s.unblocked || self.lines.unblock_pending())?;
            w.write_u64(s.btb)?;
            w.write_u8(s.load_rd)?;
            w.write_bool(s.jumped)?;
            w.write_u16(c.pmpcfgm0)?;
            w.write_u8(c.msleep)?;
            w.write_u64(c.meiea)?;
            w.write_u64(c.meifa)?;
            for word in c.meipra {
                w.write_u64(word)?;
            }
            w.write_u32(c.meicontext)?;
            w.write_u64(self.lines.irq())?;
        }
        // A reset the input has latched and the hart has not yet taken — a
        // hart whose clock is not running takes it only when it next runs.
        // Written only when there is one, after everything else, so that
        // every other snapshot, and its hash, is what it always was.
        if self.lines.reset_requested() {
            w.write_bool(true)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let cfg = self.effective_config();
        let mut s = State::new(&cfg);
        for slot in &mut s.x {
            *slot = r.read_u64()?;
        }
        // x0 is architecturally zero whatever a snapshot claims.
        s.x[0] = 0;
        for slot in &mut s.f {
            *slot = r.read_u64()?;
        }
        s.pc = r.read_u64()?;
        s.cycles = r.read_u64()?;
        s.debt = r.read_u64()?;
        s.faults = r.read_u64()?;
        s.wfi = r.read_bool()?;
        s.reservation = if r.read_bool()? {
            Some(r.read_u64()?)
        } else {
            None
        };
        let mode = r.read_u8()?;
        s.csrs.priv_mode = Priv::from_bits(u64::from(mode))
            .ok_or_else(|| Error::State(alloc::format!("unknown privilege mode {mode}")))?;
        let c = &mut s.csrs;
        for slot in [
            &mut c.mstatus,
            &mut c.medeleg,
            &mut c.mideleg,
            &mut c.mie,
            &mut c.mtvec,
            &mut c.mcounteren,
            &mut c.mcountinhibit,
            &mut c.mscratch,
            &mut c.mepc,
            &mut c.mcause,
            &mut c.mtval,
            &mut c.menvcfg,
            &mut c.stvec,
            &mut c.scounteren,
            &mut c.sscratch,
            &mut c.sepc,
            &mut c.scause,
            &mut c.stval,
            &mut c.satp,
            &mut c.senvcfg,
            &mut c.fcsr,
            &mut c.minstret,
            &mut c.mcycle,
            &mut c.mtime,
        ] {
            *slot = r.read_u64()?;
        }
        c.pmp_count = (r.read_u64()? as usize).min(csr::PMP_ENTRIES);
        for slot in &mut c.pmpcfg {
            *slot = r.read_u8()?;
        }
        for slot in &mut c.pmpaddr {
            *slot = r.read_u64()?;
        }
        let pending = r.read_u64()?;
        let mut levels = 0;
        if self.cfg.part == Part::Hazard3 {
            s.blocked = r.read_bool()?;
            s.unblocked = r.read_bool()?;
            s.btb = r.read_u64()?;
            s.load_rd = r.read_u8()?;
            s.jumped = r.read_bool()?;
            let c = &mut s.csrs;
            c.pmpcfgm0 = r.read_u16()?;
            c.msleep = r.read_u8()? & 0b111;
            c.meiea = r.read_u64()?;
            c.meifa = r.read_u64()?;
            for word in &mut c.meipra {
                *word = r.read_u64()?;
            }
            c.meicontext = r.read_u32()? & csr::meicontext::STORED;
            levels = r.read_u64()?;
        }
        let mut session = self.session.lock();
        session.state = s;
        // The *global* half of the reservation is derived and is not in the
        // chunk, so it is still whatever this hart last broadcast — a granule
        // from before the restore. Leaving it would be unsound in the
        // dangerous direction: an `sc` could succeed against a stale claim
        // that a foreign store to the restored address no longer breaks.
        // Dropping it costs one store-conditional failure, which the
        // unprivileged ISA permits as an implementation-specific cause and
        // which the eventuality guarantee tolerates because it happens once.
        if let Some(monitor) = session.monitor.as_ref() {
            monitor.clear();
        }
        // The TLB is derived state and is never restored: it comes back empty,
        // which is always correct (`ROADMAP.md` §4.5). So are the
        // translations, which is half of why a snapshot is interchangeable
        // between any two engines: there is nothing engine-specific in it.
        session.tlb.flush();
        #[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
        if let Some(jit) = session.jit.as_mut() {
            jit.flush();
        }
        drop(session);
        self.lines.set_all_pending(pending);
        self.lines.set_all_irq(levels);
        self.lines.take_unblock();
        // The latch is the saved hart's, not this one's: absent, there was
        // none.
        self.lines.take_reset_request();
        if r.remaining() > 0 && r.read_bool()? {
            self.lines.request_reset();
        }
        self.publish_sleep(true);
        Ok(())
    }
}

/// The level-3 seam (`ROADMAP.md` §2.1): a hart that can stop *at* an `ecall`
/// and hand control out rather than vectoring to a guest handler.
///
/// Arming [`ExitMask::USER`] is what turns this core from a machine's CPU into
/// a `qemu-user`-shaped one. Nothing else about the hart changes: the same
/// interpreter, the same address space, the same snapshot.
impl ExitingCore for Hart {
    fn exit_mask(&self) -> ExitMask {
        // Relaxed: the mask is configuration, and a change to it is ordered
        // against nothing but the next instruction fetch.
        ExitMask::from_bits(self.exits.load(Ordering::Relaxed))
    }

    fn set_exit_mask(&self, mask: ExitMask) {
        self.exits.store(mask.bits(), Ordering::Relaxed);
    }

    fn run_to_exit(&self, budget: Budget) -> Run {
        self.run_to_exit_ticks(budget.ticks)
    }

    fn pc(&self) -> u64 {
        Hart::pc(self)
    }

    fn set_pc(&self, pc: u64) {
        Hart::set_pc(self, pc);
    }

    fn sp(&self) -> u64 {
        self.x(2)
    }

    fn set_sp(&self, sp: u64) {
        self.set_x(2, sp);
    }
}

impl Initiator for Hart {
    fn requester(&self) -> RequesterId {
        RequesterId(self.requester.load(Ordering::Relaxed))
    }
}

/// The machine layer's half: a hart needs an address space, and this is where
/// the machine gives it one.
impl crate::machine::Instance for Hart {
    fn bind(&self, ctx: &crate::machine::BindCtx<'_>) -> Result<()> {
        let space = ctx.space().ok_or_else(|| Error::Config {
            at: ctx.path().to_string(),
            message: "a RISC-V hart needs an address space to fetch from (`space = mem`)"
                .to_string(),
        })?;
        self.attach_space(Arc::clone(space));
        self.set_requester(ctx.requester());
        // `time` is a view of the platform timer, and the platform timer is
        // somebody else's device. A board that names one gets a `time` CSR that
        // agrees with the CLINT's `mtime`; a board that names none keeps
        // whatever `set_time` last left, which is what a machine with no timer
        // at all wants.
        if let Some(path) = &self.timer {
            match ctx.export(path, ExportId::TIMEBASE)?.counter() {
                Some(counter) => self.attach_counter(Arc::clone(counter)),
                None => self.attach_time(ctx.export_cell(path, ExportId::TIMEBASE)?),
            }
        }
        Ok(())
    }
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class name is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS.name, |props| Ok(Arc::new(Hart::from_props(props)?)))
}

/// What the validator should know about `cpu.riscv`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS.name)
        .prop(PropSchema::new("part", ValueKind::Str).values(PARTS))
        .prop(PropSchema::new("idle-skip", ValueKind::Bool))
        .prop(PropSchema::new("interleave", ValueKind::Uint))
        .prop(PropSchema::new("xlen", ValueKind::Str).values(&["rv32", "rv64"]))
        .prop(PropSchema::new("isa", ValueKind::Str))
        .prop(PropSchema::new("hartid", ValueKind::Uint))
        .prop(PropSchema::new("reset", ValueKind::Uint))
        .prop(PropSchema::new("pmp", ValueKind::Uint).range(0, csr::PMP_ENTRIES as u64))
        .prop(PropSchema::new("misaligned", ValueKind::Bool))
        .prop(PropSchema::new("supervisor", ValueKind::Bool))
        .prop(PropSchema::new("user", ValueKind::Bool))
        .prop(
            PropSchema::new("engine", ValueKind::Str)
                .values(&["interp", "jit", "jit-host", "jit-wasm"]),
        )
        .prop(PropSchema::new("timer", ValueKind::Link))
        // Inputs only: a hart drives no line this core models.
        .port("meip", PortDir::In)
        .port("mtip", PortDir::In)
        .port("msip", PortDir::In)
        .port("seip", PortDir::In)
        .port("stip", PortDir::In)
        .port("reset", PortDir::In)
        .port("hold", PortDir::In)
        // A Hazard3's: the external interrupt controller's inputs, and the
        // unblock signal `h3.unblock` posts and `h3.block` waits for —
        // cross-wire two harts' and feed each back into its own input, as
        // the RP2350 does.
        .port_bank("irq", PortDir::In, csr::H3_IRQS)
        .port("unblock-in", PortDir::In)
        .port("unblock-out", PortDir::Out)
        .port("sleepdeep", PortDir::Out)
}

/// One of the hart's interrupt inputs, as something a wire can drive.
///
/// A wire hands each sink the level of the *driver that changed*, not the
/// resolved level of the net, so this keeps a [`FanIn`] and wire-ORs the
/// sources — which is what a shared interrupt line does in hardware.
///
/// The pin keeps a handle on the hart's *input latches*, not on the hart: the
/// hart owns the pin, and a pin that owned the hart back would be a cycle the
/// machine could never drop.
#[derive(Debug)]
pub struct InterruptPin {
    lines: Arc<Lines>,
    mask: u64,
    inputs: FanIn,
    resolve: Resolve,
}

impl InterruptPin {
    /// Connect the pin selected by `mask` — one of the [`irq`] constants — to
    /// a net driven by `sources`.
    #[must_use]
    pub fn new(lines: Arc<Lines>, mask: u64, sources: &[WireId]) -> InterruptPin {
        InterruptPin {
            lines,
            mask,
            inputs: FanIn::new(sources),
            resolve: Resolve::Or,
        }
    }

    /// The same pin with an explicit resolution rule.
    #[must_use]
    pub fn with_resolve(mut self, resolve: Resolve) -> Self {
        self.resolve = resolve;
        self
    }

    /// Which interrupt-pending bit this pin drives.
    #[must_use]
    pub fn mask(&self) -> u64 {
        self.mask
    }

    /// The per-source levels currently seen.
    #[must_use]
    pub fn inputs(&self) -> &FanIn {
        &self.inputs
    }
}

impl WireSink for InterruptPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let asserted = self.inputs.resolve(self.resolve).is_high();
        self.lines.set_pending(self.mask, asserted);
    }
}

/// The hart's reset input, as something a wire can drive.
///
/// Separate from [`InterruptPin`] because a reset is not an interrupt: it has
/// no `mip` bit, no mask and no handler. Asserting the line latches a request;
/// the reset itself happens on the next [`Hart::step`].
#[derive(Debug)]
pub struct ResetPin {
    lines: Arc<Lines>,
    inputs: FanIn,
    resolve: Resolve,
}

impl ResetPin {
    /// Connect the reset pin to a net driven by `sources`.
    #[must_use]
    pub fn new(lines: Arc<Lines>, sources: &[WireId]) -> ResetPin {
        ResetPin {
            lines,
            inputs: FanIn::new(sources),
            resolve: Resolve::Or,
        }
    }

    /// The per-source levels currently seen.
    #[must_use]
    pub fn inputs(&self) -> &FanIn {
        &self.inputs
    }
}

impl WireSink for ResetPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        // Latch on assertion rather than on release: a machine whose reset
        // button is still held should still come up, instead of waiting for a
        // release nobody modelled.
        if self.inputs.resolve(self.resolve).is_high() {
            self.lines.request_reset();
        }
    }
}

/// A description of this core for `rsemu describe cpu.riscv`.
///
/// Built from [`isa::TABLE`], so it cannot drift from what the interpreter
/// implements.
#[must_use]
pub fn describe_isa() -> String {
    use core::fmt::Write as _;
    let mut out = String::new();
    for insn in isa::TABLE {
        let _ = writeln!(
            out,
            "{:08x}/{:08x} {:<10} {:<8} {}",
            insn.bits,
            insn.mask,
            insn.op.mnemonic(),
            insn.ext.name(),
            insn.op.summary()
        );
    }
    for insn in isa::CTABLE {
        let _ = writeln!(
            out,
            "    {:04x}/{:04x} {:<10} {:<8} {}",
            insn.bits,
            insn.mask,
            insn.op.mnemonic(),
            insn.ext.name(),
            insn.op.summary()
        );
    }
    out
}
