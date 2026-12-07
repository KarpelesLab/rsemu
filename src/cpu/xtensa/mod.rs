//! Xtensa — a Cadence/Tensilica Xtensa LX6/LX7 interpreter in the ESP32 and
//! ESP32-S3 configurations.
//!
//! The core ISA in its 24- and 16-bit encodings; the windowed register file
//! (64 physical registers, `WindowBase`/`WindowStart`, `CALL4/8/12`,
//! `ENTRY`, `RETW`, the overflow and underflow exceptions and their six
//! vectors); zero-overhead loops; the exception architecture (XEA2) with the
//! ESP32's seven interrupt levels, the NMI, `EPC`/`EPS`/`EXCSAVE` per level
//! and `VECBASE`; `CCOUNT` with three `CCOMPARE` timers; `MUL16`, `MUL32`,
//! `MUL32_HIGH`, `DIV32`, `NSA`, `MIN`/`MAX`, `SEXT`, `CLAMPS`; MAC16;
//! the Boolean registers; the single-precision floating-point coprocessor
//! with its divide and square-root helpers, on `crate::float` (no host
//! floats); `CPENABLE` and the coprocessor-disabled exceptions; `S32C1I`,
//! `L32AI`/`S32RI`, `THREADPTR`, `PRID`, `MISC0..3`; and the region
//! protection the ESP32's startup code programs. This is the interpreter half
//! of the core, and therefore the **oracle** anything later is measured
//! against (CLAUDE.md, "CPU cores").
//!
//! # What is here
//!
//! | Piece | Module |
//! | --- | --- |
//! | the one declarative instruction table and decode | [`isa`] |
//! | the disassembler generated from that table | [`disasm`] |
//! | the interpreter, the window, exceptions and interrupts | `exec` |
//! | the floating-point coprocessor | `fpu` |
//! | the ESP32-S3's vector unit (PIE), coprocessor 3 | `pie` |
//!
//! # A configuration, not a fork
//!
//! An Xtensa is a set of options chosen when the silicon was generated, not a
//! version number (`ROADMAP.md` §6.1.1), and the ESP32 (LX6) and ESP32-S3
//! (LX7) are two such sets. They are [`Config::ESP32`] and
//! [`Config::ESP32S3`]: the same [`Options`], interrupt table and vectors —
//! Espressif generated both with the same core options (`core-isa.h` for each
//! part agrees option by option) — differing in the core release, the
//! S3's second coprocessor (`CPENABLE` bit 3, its vector unit) and the
//! ESP32's double-precision helper registers. Decode is gated **per table
//! row** against [`Options`] ([`isa::Req`]), so an instruction a
//! configuration lacks raises `IllegalInstructionCause` — exactly how
//! firmware probes for an option.
//!
//! ```
//! use rsemu::cpu::xtensa::Config;
//!
//! assert!(Config::ESP32.options.fp);
//! assert!(Config::ESP32.options.mac16);
//! assert_eq!(Config::ESP32.interrupts.level(16), 5); // CCOMPARE2
//! assert_eq!(Config::ESP32S3.options.coprocessors, 0b1001);
//! ```
//!
//! # Running one
//!
//! ```
//! use std::sync::Arc;
//! use rsemu::core::space::{AddressSpace, RamStore, Region};
//! use rsemu::cpu::xtensa::{Config, Cpu};
//!
//! // `movi a2, 42` at 0x4000_0400, the ESP32's reset vector.
//! let ram = Arc::new(RamStore::new(0x1000));
//! for (i, b) in [0x22u8, 0xa0, 0x2a].iter().enumerate() {
//!     ram.write_u8(0x400 + i as u64, *b).unwrap();
//! }
//! let space = AddressSpace::new("mem", 32);
//! space.topology().map(Region::ram("rom", ram), 0x4000_0000).unwrap();
//!
//! let cpu = Cpu::new(Config::ESP32);
//! cpu.attach_space(Arc::new(space));
//! cpu.step();
//! assert_eq!(cpu.a(2), 42);
//! ```
//!
//! # Timing
//!
//! A cycle is charged *because a bus access happened* (`exec` has the
//! details), and `CCOUNT` counts them. A sleeping core (`WAITI`) skips to its
//! next `CCOMPARE` match or the end of its budget at once rather than
//! stepping, which is exact because nothing inside the processor moves while
//! it waits.
//!
//! With `interleave` set the core is coupled to the scheduler
//! ([`Cpu::set_interleave`]): asleep in `WAITI` it reports itself parked
//! until its next enabled `CCOMPARE` match, takes its turn last, and is woken
//! on the cycle another runnable raises one of its inputs, whose writes are
//! held back while it waits for its turn — how the second core of an ESP32
//! sees a cross-core interrupt where the first core raised it.
//!
//! # What is deliberately not here
//!
//! Each is a line in `tests/conformance/ledgers/cpu-xtensa.txt`, which only
//! shrinks: the ESP32's undocumented
//! double-precision helper instructions (their user registers exist); the
//! Debug Option's breakpoint, watchpoint and instruction-count *triggers*
//! (the registers are stored, `BREAK` works); any device behind the
//! processor-external register bus (`RER` reads zero, [`Options::extern_regs`]);
//! the caches' test instructions, which no
//! ESP32 has; a JIT. The Unaligned behaviour is the configuration's
//! (`core-isa.h`: hardware handles it), except on the instruction bus, where
//! both parts take data only as aligned words ([`Config::word_only`]).
//!
//! # Sources
//!
//! * Tensilica, *Xtensa Instruction Set Architecture (ISA) Reference Manual*
//!   (PD-09-0801-10-01, 2010) — the architecture, every option used here,
//!   chapter 6's instruction operations and chapter 7's encodings.
//! * Cadence, *Xtensa ISA Summary for all Xtensa LX Processors* (2022) — the
//!   floating-point option the ESP32 has, including the divide and
//!   square-root helpers the 2010 manual predates.
//! * Espressif, *ESP32 Technical Reference Manual* v5.9, Table 8.3-2 and
//!   *ESP32-S3 Technical Reference Manual* v1.8, Table 9.3-2 — the 32 CPU
//!   interrupts' types and levels.
//! * Espressif's per-chip `xtensa/config/core-isa.h` and `tie.h` (ESP-IDF
//!   v5.2; Copyright (c) 1999-2021 Tensilica Inc. / Cadence Design Systems,
//!   MIT licence) — which options, which vector offsets, which coprocessors
//!   and user registers each part was generated with. Facts read from them
//!   are attributed where they are used; no code was taken from them.
//!
//! No emulator source of any licence, and no GPL toolchain source, was opened
//! for any part of this core.

pub mod disasm;
mod exec;
mod fpu;
pub mod isa;
pub mod native;
mod pie;

#[doc(hidden)]
pub mod asm;

#[cfg(test)]
mod rig;

#[cfg(test)]
mod tests;

#[cfg(test)]
mod conformance;

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::core::device::{
    Device, DeviceClass, Export, ExportId, Initiator, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{Error, Result};
use crate::core::exec::{Exit, ExitMask, ExitingCore, Run};
use crate::core::props::{Props, ValueKind};
use crate::core::registry::Registry;
use crate::core::sched::{Budget, Consumed};
use crate::core::space::{AccessCache, AddressSpace, MemAttrs, RequesterId};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{self, AtomicBool, AtomicU32, AtomicU64, LockRank, Ordering};
use crate::core::value::Width;
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink};

use exec::{Exec, State, trace_code};
use isa::Req;

pub use exec::{cause, debugcause, ps};

/// What a misaligned load or store does.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Unaligned {
    /// The core architecture's rule: the low address bits are ignored
    /// (*ISA Reference Manual*, `L32I`).
    Ignore,
    /// The Unaligned Exception Option: `LoadStoreAlignmentCause`.
    Exception,
    /// Hardware handles it — what the ESP32 and ESP32-S3 were generated
    /// with (`core-isa.h`: `XCHAL_UNALIGNED_LOAD_HW`, `..._STORE_HW`).
    Hardware,
}

/// The type of one of the 32 interrupts (*ISA Reference Manual*,
/// Table 4–73).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum IntType {
    /// Level-sensitive: `INTERRUPT` shows the live pin.
    Level,
    /// Edge-triggered: a rising edge latches, `INTCLEAR` clears.
    Edge,
    /// The non-maskable interrupt: a rising edge, taken whatever the level.
    Nmi,
    /// Software: `INTSET` sets, `INTCLEAR` clears.
    Software,
    /// A `CCOMPARE` match: writing the comparator clears it.
    Timer,
    /// The profiling interrupt: latched like a software one, raised by
    /// nothing this core models.
    Profiling,
}

/// The configuration options this core implements (*ISA Reference Manual*,
/// chapter 4). Each gates the table rows that need it ([`Req`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
#[allow(clippy::struct_excessive_bools)]
pub struct Options {
    /// The Code Density Option.
    pub density: bool,
    /// The Loop Option.
    pub loops: bool,
    /// The 16-bit Integer Multiply Option.
    pub mul16: bool,
    /// The 32-bit Integer Multiply Option.
    pub mul32: bool,
    /// Its high-word half.
    pub mul32_high: bool,
    /// The 32-bit Integer Divide Option.
    pub div32: bool,
    /// The MAC16 Option.
    pub mac16: bool,
    /// `NSA`/`NSAU`.
    pub nsa: bool,
    /// `MIN`/`MAX`/`MINU`/`MAXU`.
    pub minmax: bool,
    /// `SEXT`.
    pub sext: bool,
    /// `CLAMPS`.
    pub clamps: bool,
    /// The Boolean Option.
    pub booleans: bool,
    /// The Floating-Point Coprocessor Option, single precision, as
    /// coprocessor 0.
    pub fp: bool,
    /// The divide and square-root helpers of the current floating-point
    /// option.
    pub fp_div: bool,
    /// Whether the `LSIP`/`SSIP`/`LSXP`/`SSXP` encodings post-increment (the
    /// current option) rather than pre-update (the older option's
    /// `LSIU`/`SSIU`/`LSXU`/`SSXU`).
    pub fp_post_increment: bool,
    /// The ESP32's double-precision helper user registers (234..236).
    pub dfp_regs: bool,
    /// The Multiprocessor Synchronization Option.
    pub sync: bool,
    /// The Conditional Store Option.
    pub s32c1i: bool,
    /// The Region Protection Option.
    pub region_protection: bool,
    /// The Windowed Register Option, with 64 physical registers.
    pub windowed: bool,
    /// The Debug Option.
    pub debug: bool,
    /// A `DEPC` register for double exceptions.
    pub depc: bool,
    /// `THREADPTR`.
    pub threadptr: bool,
    /// Which coprocessors `CPENABLE` covers, as a mask.
    pub coprocessors: u8,
    /// How many `CCOMPARE` registers (0..3).
    pub ccompare: u8,
    /// How many `MISC` registers (0..4).
    pub misc: u8,
    /// What a misaligned access does.
    pub unaligned: Unaligned,
    /// `MEMCTL` (special register 97): a configuration with a
    /// zero-overhead loop buffer has one, its bit 0 the buffer's enable
    /// (`core.h`: `XCHAL_USE_MEMCTL` when `XCHAL_LOOP_BUFFER_SIZE > 0`;
    /// both Espressif parts have a 256-byte buffer, and ESP-IDF writes
    /// `MEMCTL` at boot for erratum 572). Stored; there is no loop buffer to
    /// switch.
    pub memctl: bool,
    /// `RER`/`WER` to the processor-external register bus (§4.7.2). The
    /// bus's devices on an ESP32 are the debug module's (OCD, TRAX, the
    /// performance monitor), none of which is modelled: every register
    /// reads zero — which is what ESP-IDF's "is a debugger attached" test
    /// (`DSR`, ERI `0x10200c`, bit 0) needs to hear — and a write is
    /// dropped.
    pub extern_regs: bool,
    /// `SALT`/`SALTU`, set-if-less-than (Cadence, *Xtensa ISA Summary for
    /// all Xtensa LX Processors*, 2022): the LX7's, which ESP-IDF's
    /// compiler emits for the S3. The 2010 manual predates them.
    pub salt: bool,
    /// The ESP32-S3's Processor Instruction Extensions (`pie`; TRM v1.8
    /// chapter 1): the vector unit, as coprocessor 3.
    pub pie: bool,
}

impl Options {
    /// Whether a table row's requirement is met.
    #[must_use]
    pub const fn has(&self, req: Req) -> bool {
        match req {
            Req::Core | Req::Exception | Req::Interrupt | Req::HighPri => true,
            Req::Density => self.density,
            Req::Loop => self.loops,
            Req::Mul16 => self.mul16,
            Req::Mul32 => self.mul32,
            Req::Mul32High => self.mul32_high,
            Req::Div32 => self.div32,
            Req::Mac16 => self.mac16,
            Req::Nsa => self.nsa,
            Req::MinMax => self.minmax,
            Req::Sext => self.sext,
            Req::Clamps => self.clamps,
            Req::Boolean => self.booleans,
            Req::Fp => self.fp,
            Req::FpDiv => self.fp && self.fp_div,
            Req::Sync => self.sync,
            Req::S32c1i => self.s32c1i,
            Req::Region => self.region_protection,
            Req::Windowed => self.windowed,
            Req::Debug => self.debug,
            Req::ExternRegs => self.extern_regs,
            Req::Salt => self.salt,
            Req::Pie | Req::PieGpio => self.pie,
            Req::DensityWindowed => self.density && self.windowed,
            Req::DensityDebug => self.density && self.debug,
        }
    }

    /// The options Espressif generated the ESP32 and the ESP32-S3 with
    /// (`core-isa.h`, both parts: `XCHAL_HAVE_DENSITY`, `_LOOPS`, `_MUL16`,
    /// `_MUL32`, `_MUL32_HIGH`, `_DIV32`, `_MAC16`, `_NSA`, `_MINMAX`,
    /// `_SEXT`, `_CLAMPS`, `_BOOLEANS`, `_FP`, `_FP_DIV`, `_FP_SQRT`,
    /// `_RELEASE_SYNC`, `_S32C1I`, `_WINDOWED` with 64 registers,
    /// `_DEBUG`, `_THREADPTR`, `_MIMIC_CACHEATTR`, three timers, four
    /// `MISC` registers, unaligned accesses in hardware).
    pub const ESPRESSIF: Options = Options {
        density: true,
        loops: true,
        mul16: true,
        mul32: true,
        mul32_high: true,
        div32: true,
        mac16: true,
        nsa: true,
        minmax: true,
        sext: true,
        clamps: true,
        booleans: true,
        fp: true,
        fp_div: true,
        fp_post_increment: true,
        dfp_regs: false,
        sync: true,
        s32c1i: true,
        region_protection: true,
        windowed: true,
        debug: true,
        depc: true,
        threadptr: true,
        coprocessors: 0b0001,
        ccompare: 3,
        misc: 4,
        unaligned: Unaligned::Hardware,
        memctl: true,
        extern_regs: true,
        salt: false,
        pie: false,
    };
}

/// The interrupt configuration: each interrupt's level and type, and the
/// levels that mean something.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct Interrupts {
    level: [u8; 32],
    kind: [IntType; 32],
    /// `EXCMLEVEL`: the highest level `PS.EXCM` masks.
    pub excm_level: u8,
    /// `DEBUGLEVEL`.
    pub debug_level: u8,
    /// The NMI's level, one above the highest maskable one.
    pub nmi_level: u8,
    /// Which interrupt each `CCOMPARE` raises.
    pub timer: [u8; 3],
    level_mask: u32,
    edge_mask: u32,
    software_mask: u32,
    nmi_mask: u32,
}

impl Interrupts {
    /// A configuration, with its masks derived once.
    #[must_use]
    pub const fn new(
        level: [u8; 32],
        kind: [IntType; 32],
        excm_level: u8,
        debug_level: u8,
        nmi_level: u8,
        timer: [u8; 3],
    ) -> Interrupts {
        let mut level_mask = 0;
        let mut edge_mask = 0;
        let mut software_mask = 0;
        let mut nmi_mask = 0;
        let mut i = 0;
        while i < 32 {
            let bit = 1u32 << i;
            match kind[i] {
                IntType::Level => level_mask |= bit,
                IntType::Edge => edge_mask |= bit,
                IntType::Nmi => nmi_mask |= bit,
                IntType::Software | IntType::Profiling => software_mask |= bit,
                IntType::Timer => {}
            }
            i += 1;
        }
        Interrupts {
            level,
            kind,
            excm_level,
            debug_level,
            nmi_level,
            timer,
            level_mask,
            edge_mask,
            software_mask,
            nmi_mask,
        }
    }

    /// Interrupt `n`'s level.
    #[must_use]
    pub const fn level(&self, n: u32) -> u8 {
        self.level[(n & 31) as usize]
    }

    /// Interrupt `n`'s type.
    #[must_use]
    pub const fn kind(&self, n: u32) -> IntType {
        self.kind[(n & 31) as usize]
    }

    pub(crate) const fn level_mask(&self) -> u32 {
        self.level_mask
    }

    pub(crate) const fn edge_mask(&self) -> u32 {
        self.edge_mask
    }

    pub(crate) const fn software_mask(&self) -> u32 {
        self.software_mask
    }

    pub(crate) const fn nmi_mask(&self) -> u32 {
        self.nmi_mask
    }

    /// The ESP32's and ESP32-S3's table: *ESP32 TRM* Table 8.3-2 and
    /// *ESP32-S3 TRM* Table 9.3-2 give the same 32 entries. `EXCMLEVEL` 3,
    /// `DEBUGLEVEL` 6, the NMI at 7, and the three timers on 6, 15 and 16
    /// (`core-isa.h`: `XCHAL_EXCM_LEVEL`, `XCHAL_DEBUGLEVEL`,
    /// `XCHAL_NMILEVEL`, `XCHAL_TIMERn_INTERRUPT`).
    pub const ESPRESSIF: Interrupts = {
        use IntType::{Edge, Level as L, Nmi, Profiling, Software, Timer};
        Interrupts::new(
            [
                1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 3, 1, 1, 7, 3, 5, 1, 1, 2, 2, 2, 3, 3, 4, 4, 5, 3,
                4, 3, 4, 5,
            ],
            [
                L, L, L, L, L, L, Timer, Software, L, L, Edge, Profiling, L, L, Nmi, Timer, Timer,
                L, L, L, L, L, Edge, L, L, L, L, L, Edge, Software, Edge, L,
            ],
            3,
            6,
            7,
            [6, 15, 16],
        )
    };
}

/// Where the exception vectors are, as offsets from `VECBASE`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct Vectors {
    /// `VECBASE` after reset.
    pub vecbase_reset: u32,
    /// `WindowOverflow4/8/12`.
    pub overflow: [u32; 3],
    /// `WindowUnderflow4/8/12`.
    pub underflow: [u32; 3],
    /// `InterruptVector[2..7]`, indexed by level; 0 and 1 unused.
    pub level: [u32; 8],
    /// `KernelExceptionVector`.
    pub kernel: u32,
    /// `UserExceptionVector`.
    pub user: u32,
    /// `DoubleExceptionVector`.
    pub double: u32,
}

impl Vectors {
    /// The ESP32's and ESP32-S3's offsets (`core-isa.h`:
    /// `XCHAL_VECBASE_RESET_VADDR` 0x4000_0000, `XCHAL_WINDOW_OF4_VECOFS`
    /// 0x00 through `XCHAL_DOUBLEEXC_VECOFS` 0x3C0; identical on both).
    pub const ESPRESSIF: Vectors = Vectors {
        vecbase_reset: 0x4000_0000,
        overflow: [0x000, 0x080, 0x100],
        underflow: [0x040, 0x0c0, 0x140],
        level: [0, 0, 0x180, 0x1c0, 0x200, 0x240, 0x280, 0x2c0],
        kernel: 0x300,
        user: 0x340,
        double: 0x3c0,
    };
}

/// Which Xtensa release a configuration was generated from. Informational:
/// every architectural difference between the two parts this core models is
/// an [`Options`] field, not a version comparison.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Release {
    /// Xtensa LX6 — the ESP32 (`core-isa.h`: `"LX6.0.3"`).
    Lx6,
    /// Xtensa LX7 — the ESP32-S3 (`"LX7.0.12"`).
    Lx7,
}

/// How a particular processor is configured.
///
/// Construction properties, never `#[cfg]`: one build of rsemu runs an ESP32
/// and an ESP32-S3 side by side.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct Config {
    /// The core release.
    pub release: Release,
    /// The configuration options.
    pub options: Options,
    /// The interrupt table.
    pub interrupts: Interrupts,
    /// The vector offsets.
    pub vectors: Vectors,
    /// What `PRID` reports. Espressif's two cores report `0xCDCD` (PRO) and
    /// `0xABAB` (APP), and ESP-IDF tells them apart by bit 13.
    pub prid: u32,
    /// Where the program counter starts after reset (`core-isa.h`:
    /// `XCHAL_RESET_VECTOR1_VADDR` 0x4000_0400 on both parts).
    pub reset_vector: u32,
    /// This processor's identity in `MemAttrs::requester`.
    pub requester: RequesterId,
    /// An address range in which a data load or store must be an aligned
    /// 32-bit access: anything else raises `LoadStoreErrorCause`. Both
    /// Espressif parts reach their instruction bus (`0x4000_0000` up to
    /// `0x5000_0000`) this way — "The CPU can read and write data through the
    /// instruction bus, but only in a word aligned manner; non-word-aligned
    /// access will cause a CPU exception" (ESP32 TRM v5.9 §3.3.1; ESP32-S3
    /// TRM v1.8 §4.3.1 says the same). The TRM does not name the cause; this
    /// core raises the one the ISA gives for an access the memory system
    /// refuses (*ISA Reference Manual* Table 4–64). `None` for no such rule.
    pub word_only: Option<(u32, u32)>,
}

impl Config {
    /// The ESP32's PRO CPU: Xtensa LX6, with the double-precision helper
    /// registers (`tie.h`: `f64r_lo`, `f64r_hi`, `f64s` in coprocessor 0).
    pub const ESP32: Config = Config {
        release: Release::Lx6,
        options: Options {
            dfp_regs: true,
            ..Options::ESPRESSIF
        },
        interrupts: Interrupts::ESPRESSIF,
        vectors: Vectors::ESPRESSIF,
        prid: 0xcdcd,
        reset_vector: 0x4000_0400,
        requester: RequesterId::ANONYMOUS,
        word_only: Some(INSTRUCTION_BUS),
    };

    /// The ESP32-S3's core 0: Xtensa LX7, with coprocessor 3 (the vector
    /// unit, `tie.h`: `XCHAL_CP_MASK` 0x09) in `CPENABLE`.
    pub const ESP32S3: Config = Config {
        release: Release::Lx7,
        options: Options {
            coprocessors: 0b1001,
            salt: true,
            pie: true,
            ..Options::ESPRESSIF
        },
        interrupts: Interrupts::ESPRESSIF,
        vectors: Vectors::ESPRESSIF,
        prid: 0xcdcd,
        reset_vector: 0x4000_0400,
        requester: RequesterId::ANONYMOUS,
        word_only: Some(INSTRUCTION_BUS),
    };

    /// Every preset, with the name a machine file uses.
    pub const PRESETS: &'static [(&'static str, Config)] =
        &[("esp32", Config::ESP32), ("esp32s3", Config::ESP32S3)];

    /// A preset by name.
    #[must_use]
    pub fn by_name(name: &str) -> Option<Config> {
        Config::PRESETS
            .iter()
            .find(|(n, _)| *n == name)
            .map(|(_, c)| *c)
    }

    /// The same configuration with a different `PRID`.
    #[must_use]
    pub const fn with_prid(mut self, prid: u32) -> Self {
        self.prid = prid;
        self
    }

    /// The same configuration with a different reset vector.
    #[must_use]
    pub const fn with_reset_vector(mut self, pc: u32) -> Self {
        self.reset_vector = pc;
        self
    }

    /// The same configuration with different options.
    #[must_use]
    pub const fn with_options(mut self, options: Options) -> Self {
        self.options = options;
        self
    }

    /// The same configuration with a different requester id.
    #[must_use]
    pub const fn with_requester(mut self, id: RequesterId) -> Self {
        self.requester = id;
        self
    }

    /// The same configuration with a different word-only data range
    /// ([`Config::word_only`]); `None` lifts the rule.
    #[must_use]
    pub const fn with_word_only(mut self, range: Option<(u32, u32)>) -> Self {
        self.word_only = range;
        self
    }
}

/// The instruction-bus window both Espressif parts allow only aligned 32-bit
/// data accesses into ([`Config::word_only`]).
pub const INSTRUCTION_BUS: (u32, u32) = (0x4000_0000, 0x5000_0000);

impl Default for Config {
    fn default() -> Self {
        Config::ESP32
    }
}

/// The processor's inputs: the 32 interrupt pins and reset.
///
/// Atomics rather than state behind the execution lock, so a device raising
/// an interrupt from inside a store this processor issued cannot re-enter the
/// lock. A rising edge on any pin is latched in `edges` here, at the moment
/// the wire moves; the processor folds the edge-triggered and NMI ones into
/// its state at the next instruction boundary.
#[derive(Debug)]
pub struct Lines {
    pins: AtomicU32,
    edges: AtomicU32,
    reset: AtomicBool,
    hold: AtomicBool,
    exceptions: crate::core::trace::Exceptions,
    /// Whether the processor asked the scheduler to couple it
    /// ([`Cpu::set_interleave`]); one relaxed load on every input write
    /// when it did not.
    coupled: AtomicBool,
    /// The inputs held back from a processor waiting for its turn.
    gate: sync::Mutex<Gate>,
    /// The pins whose rising would end the processor's sleep, as of the
    /// last time it said it was parked.
    wakes: AtomicU32,
}

/// The scheduler's hold on a coupled processor's inputs (`TickCursor::couple`).
///
/// While the scheduler holds a waiting processor's inputs back, every write
/// lands in [`Held`] instead of the pins the processor samples, and letting go
/// copies the levels over: what is held is where each input *stands*, so a
/// raise and a drop inside the hold cancel out as on the wire.
#[derive(Debug, Default)]
struct Gate {
    cursor: Option<crate::core::sched::TickCursor>,
    held: Option<Held>,
}

/// The inputs as their drivers have them while a [`Gate`] holds them.
#[derive(Debug, Clone, Copy)]
struct Held {
    pins: u32,
    edges: u32,
    hold: bool,
    reset: bool,
}

impl Default for Lines {
    fn default() -> Lines {
        Lines {
            pins: AtomicU32::new(0),
            edges: AtomicU32::new(0),
            reset: AtomicBool::new(false),
            hold: AtomicBool::new(false),
            exceptions: crate::core::trace::Exceptions::new(trace_code::WIDTH),
            coupled: AtomicBool::new(false),
            gate: sync::Mutex::with_rank(LockRank::LEAF, Gate::default()),
            wakes: AtomicU32::new(0),
        }
    }
}

impl Lines {
    /// Couple these inputs to the scheduler through `cursor`.
    fn couple(&self, cursor: &crate::core::sched::TickCursor) {
        self.gate.lock().cursor = Some(cursor.clone());
        self.coupled.store(true, Ordering::Relaxed);
    }

    /// Whether a write is to be kept from the processor for now, and if a
    /// [`Held`] is to keep it, put it there with `apply`.
    #[inline]
    fn defer(&self, wakes: bool, apply: impl FnOnce(&mut Held)) -> bool {
        if !self.coupled.load(Ordering::Relaxed) {
            return false;
        }
        let mut gate = self.gate.lock();
        let hold = gate.cursor.as_ref().is_some_and(|c| c.hold_input(wakes));
        if gate.held.is_none() {
            if !hold {
                return false;
            }
            gate.held = Some(Held {
                pins: self.pins(),
                edges: 0,
                hold: self.held(),
                reset: false,
            });
        }
        if let Some(held) = gate.held.as_mut() {
            apply(held);
        }
        hold
    }

    /// Show the processor what was held back: the scheduler's call as the
    /// round it was held in closes.
    fn release(&self) {
        let Some(held) = self.gate.lock().held.take() else {
            return;
        };
        self.pins.store(held.pins, Ordering::Relaxed);
        if held.edges != 0 {
            self.edges.fetch_or(held.edges, Ordering::Relaxed);
        }
        self.hold.store(held.hold, Ordering::Relaxed);
        if held.reset {
            self.reset.store(true, Ordering::Relaxed);
        }
    }

    /// Drive interrupt input `n` (0..31).
    pub fn set_pin(&self, n: u32, asserted: bool) {
        if n >= 32 {
            return;
        }
        let bit = 1u32 << n;
        let wakes = asserted && self.wakes.load(Ordering::Relaxed) & bit != 0;
        if self.defer(wakes, |held| {
            if asserted {
                if held.pins & bit == 0 {
                    held.edges |= bit;
                }
                held.pins |= bit;
            } else {
                held.pins &= !bit;
            }
        }) {
            return;
        }
        // Relaxed: a pin level is a standalone fact; the processor samples it
        // once per instruction.
        let old = if asserted {
            self.pins.fetch_or(bit, Ordering::Relaxed)
        } else {
            self.pins.fetch_and(!bit, Ordering::Relaxed)
        };
        if asserted && old & bit == 0 {
            self.edges.fetch_or(bit, Ordering::Relaxed);
        }
    }

    /// The current level of the 32 interrupt inputs.
    #[must_use]
    pub fn pins(&self) -> u32 {
        self.pins.load(Ordering::Relaxed)
    }

    /// Replace every pin at once — how a snapshot restores them. No edge is
    /// latched: a restored level is not a transition.
    pub fn set_all_pins(&self, level: u32) {
        self.pins.store(level, Ordering::Relaxed);
    }

    /// Take the rising edges latched since the last call.
    fn take_edges(&self) -> u32 {
        if self.edges.load(Ordering::Relaxed) == 0 {
            return 0;
        }
        self.edges.swap(0, Ordering::Relaxed)
    }

    /// Latch a reset request; it takes effect at the next step.
    pub fn request_reset(&self) {
        if self.defer(true, |held| held.reset = true) {
            return;
        }
        self.reset.store(true, Ordering::Relaxed);
    }

    /// Take a latched reset request, if there is one.
    pub fn take_reset_request(&self) -> bool {
        self.reset.swap(false, Ordering::Relaxed)
    }

    /// Hold the processor, or let it go. A held processor executes nothing
    /// and its `CCOUNT` stands still: its clock is gated, it is stalled, or
    /// it is held in reset — the three ways an ESP32 parks its APP CPU
    /// (`DPORT_APPCPU_CTRL_A..C`, TRM v5.9 §12.3.6).
    pub fn set_hold(&self, held: bool) {
        if self.defer(true, |h| h.hold = held) {
            return;
        }
        self.hold.store(held, Ordering::Relaxed);
    }

    /// Whether the processor is held.
    #[must_use]
    pub fn held(&self) -> bool {
        self.hold.load(Ordering::Relaxed)
    }

    /// Count one exception or interrupt taken into the guest.
    fn count(&self, code: u32) {
        self.exceptions.count(code);
    }

    /// Every exception taken so far: `EXCCAUSE` values by name, interrupts
    /// as `int.l<n>`, window exceptions and debug exceptions by kind.
    fn exception_report(&self) -> Vec<crate::core::trace::ExceptionCount> {
        self.exceptions.report(|code| {
            if (trace_code::INTERRUPT..trace_code::INTERRUPT + 8).contains(&code) {
                return (
                    alloc::format!("int.l{}", code - trace_code::INTERRUPT),
                    true,
                );
            }
            let name = match code {
                0 => "illegal",
                1 => "syscall",
                2 => "ifetch-error",
                3 => "loadstore-error",
                4 => "level1",
                5 => "alloca",
                6 => "divide-by-zero",
                9 => "alignment",
                20 => "ifetch-prohibited",
                28 => "load-prohibited",
                29 => "store-prohibited",
                32..=39 => return (alloc::format!("cp{}-disabled", code - 32), false),
                72 => "overflow4",
                73 => "overflow8",
                74 => "overflow12",
                75 => "underflow4",
                76 => "underflow8",
                77 => "underflow12",
                78 => "debug",
                _ => return (alloc::format!("exccause-{code}"), false),
            };
            (String::from(name), false)
        })
    }
}

/// Everything the interpreter mutates, behind one lock.
#[derive(Debug)]
struct Session {
    state: State,
    space: Option<Arc<AddressSpace>>,
    /// The core's path to the space's plain memory ([`AccessCache`]).
    /// Derived state, emptied whenever the space is replaced.
    cache: AccessCache,
    /// The scheduler's cursor, once attached: what a sleep in a dispatched
    /// round is paced through ([`crate::core::sched::Peers`]).
    cursor: Option<crate::core::sched::TickCursor>,
}

/// How often, in instructions, a core with peers says where it has got to
/// ([`crate::core::sched::TickCursor::progress`]).
const PROGRESS_EVERY: u32 = 64;

/// One Xtensa processor.
///
/// # Locking
///
/// Execution state sits behind one [`sync::Mutex`] at [`LockRank::BUS`], as
/// every core's does: a CPU is a bus master and holds this lock while calling
/// into device models. The inputs are atomics in [`Lines`], outside it.
#[derive(Debug)]
pub struct Cpu {
    cfg: Config,
    lines: Arc<Lines>,
    /// Where a reset starts the processor, when the board says
    /// ([`ExportId::RESET_ADDRESS`]); [`NO_RESET_ADDRESS`] means the
    /// configuration's vector.
    reset_address: Arc<AtomicU64>,
    /// Zero, or the slice in cycles this core is coupled to the board's other
    /// runnables at ([`Cpu::set_interleave`]).
    interleave: AtomicU64,
    session: sync::Mutex<Session>,
    exits: AtomicU32,
    requester: AtomicU32,
    pins: sync::Mutex<Pins>,
    /// The board's native stand-in for code at fixed addresses
    /// ([`native`]), published as [`ExportId::NATIVE_CODE`].
    native: Arc<native::NativeSlot>,
}

/// The sinks this processor has published, kept alive here.
#[derive(Debug, Default)]
struct Pins {
    interrupts: Vec<(u32, Arc<InterruptPin>)>,
    reset: Option<Arc<ResetPin>>,
    hold: Option<Arc<HoldPin>>,
}

impl Cpu {
    /// A processor in its reset state, with no address space yet.
    #[must_use]
    pub fn new(cfg: Config) -> Cpu {
        Cpu {
            lines: Arc::new(Lines::default()),
            reset_address: Arc::new(AtomicU64::new(NO_RESET_ADDRESS)),
            interleave: AtomicU64::new(0),
            session: sync::Mutex::with_rank(
                LockRank::BUS,
                Session {
                    state: State::new(&cfg),
                    space: None,
                    cache: AccessCache::new(),
                    cursor: None,
                },
            ),
            exits: AtomicU32::new(ExitMask::NONE.bits()),
            requester: AtomicU32::new(cfg.requester.0),
            pins: sync::Mutex::new(Pins::default()),
            native: Arc::new(native::NativeSlot::new()),
            cfg,
        }
    }

    /// Build one from machine-description properties.
    ///
    /// # Errors
    ///
    /// If a property has the wrong type or value, or is not one this class
    /// accepts.
    pub fn from_props(props: &Props) -> Result<Cpu> {
        let mut r = props.reader();
        let names: Vec<&'static str> = Config::PRESETS.iter().map(|(n, _)| *n).collect();
        let variant = r.or_enum("variant", "esp32", &names)?;
        let cfg = Config::by_name(variant).unwrap_or(Config::ESP32);
        let prid = r.or_range("prid", u64::from(cfg.prid), 0..=0xffff_ffff)?;
        let reset = r.or_range("reset", u64::from(cfg.reset_vector), 0..=0xffff_ffff)?;
        let _ = r.or_enum("engine", "interp", &["interp"])?;
        let interleave = r.or_range("interleave", 0u64, 0..=u64::MAX)?;
        r.finish()?;
        let cpu = Cpu::new(cfg.with_prid(prid as u32).with_reset_vector(reset as u32));
        cpu.set_interleave(interleave);
        Ok(cpu)
    }

    /// This processor's configuration.
    #[must_use]
    pub fn config(&self) -> Config {
        self.cfg
    }

    /// Give the processor the address space it executes from.
    pub fn attach_space(&self, space: Arc<AddressSpace>) {
        let mut session = self.session.lock();
        session.space = Some(space);
        session.cache.clear();
    }

    /// The address space this processor executes from, if one is attached.
    #[must_use]
    pub fn space(&self) -> Option<Arc<AddressSpace>> {
        self.session.lock().space.clone()
    }

    /// Set the id accesses this processor initiates carry.
    pub fn set_requester(&self, id: RequesterId) {
        self.requester.store(id.0, Ordering::Relaxed);
    }

    fn effective_config(&self) -> Config {
        let cfg = self
            .cfg
            .with_requester(RequesterId(self.requester.load(Ordering::Relaxed)));
        match self.reset_address.load(Ordering::Relaxed) {
            NO_RESET_ADDRESS => cfg,
            at => cfg.with_reset_vector(at as u32),
        }
    }

    /// Couple this core to the other runnables on its board that ask the
    /// same, at a slice of `cycles`; zero, the default, leaves it as it was.
    /// Takes effect when the machine layer attaches the scheduler's cursor.
    ///
    /// Coupled (`core::sched::TickCursor::couple` has the rules): an input
    /// another runnable changes reaches this core at the instruction that
    /// changed it — a cross-core interrupt, the other core's release of this
    /// one from reset — because the inputs of a core waiting for its turn are
    /// held back and the round ends there; a core asleep in `WAITI` takes its
    /// turn last and is woken on the cycle of its wake-up
    /// ([`Cpu::parked`]); and two cores both awake run at most `cycles`
    /// apart. Deterministic threading only.
    pub fn set_interleave(&self, cycles: u64) {
        self.interleave.store(cycles, Ordering::Relaxed);
    }

    /// Keep the scheduler's cursor and, if this core is coupled, couple it.
    pub fn attach_cursor(&self, cursor: &crate::core::sched::TickCursor) {
        self.session.lock().cursor = Some(cursor.clone());
        // A sleep in a dispatched round keeps no further ahead than the other
        // core awake (`Cpu::advance`, `core::sched::Peers`).
        cursor.pace_against_peers();
        let slice = self.interleave.load(Ordering::Relaxed);
        if slice != 0 {
            // Weak, because the cursor is kept by the inputs it lets go of.
            let lines = Arc::downgrade(&self.lines);
            cursor.couple(
                slice,
                Arc::new(move || {
                    if let Some(lines) = lines.upgrade() {
                        lines.release();
                    }
                }),
            );
            self.lines.couple(cursor);
        }
    }

    /// Whether the core is asleep with nothing to wake it but an input, and
    /// for how many of its own cycles from where its clock domain stands
    /// (`core::sched::Runnable::parked`).
    ///
    /// Held, it is parked indefinitely: nothing but the `hold` input falling
    /// ends that. Otherwise it is parked only in `WAITI` with no reset
    /// latched, no NMI pending and no edge waiting to be folded in, and with
    /// no interrupt pending that the next step would take. The answer is good
    /// until the first `CCOMPARE` match whose interrupt is enabled above the
    /// level `WAITI` left — the one wake-up the core arranges for itself —
    /// or for ever. The pins whose rising would wake it are published for the
    /// inputs to test ([`Lines`]). Asking changes nothing.
    #[must_use]
    pub fn parked(&self) -> Option<u64> {
        if self.lines.held() {
            return Some(u64::MAX);
        }
        let cfg = self.effective_config();
        let session = self.session.lock();
        let st = &session.state;
        if !st.waiting
            || st.nmi_pending
            || self.lines.reset.load(Ordering::Relaxed)
            || self.lines.edges.load(Ordering::Relaxed) != 0
        {
            return None;
        }
        let ints = &cfg.interrupts;
        let cint = st.cintlevel(&cfg);
        let mut wakes = ints.nmi_mask();
        for i in 0..32 {
            if st.intenable & (1 << i) != 0 && u32::from(ints.level(i)) > cint {
                wakes |= 1 << i;
            }
        }
        self.lines.wakes.store(wakes, Ordering::Relaxed);
        if st.interrupt_reg(&cfg, self.lines.pins()) & wakes & !ints.nmi_mask() != 0 {
            return None;
        }
        let mut until = u64::MAX;
        for t in 0..usize::from(cfg.options.ccompare) {
            if wakes & (1 << ints.timer[t]) == 0 {
                continue;
            }
            let d = st.ccompare[t].wrapping_sub(st.ccount);
            let d = if d == 0 { 1u64 << 32 } else { u64::from(d) };
            until = until.min(d);
        }
        // Cycles already spent ahead of the domain shift the match later.
        Some(until.saturating_add(st.debt))
    }

    /// Where the board has said a reset starts this processor, if it has
    /// ([`ExportId::RESET_ADDRESS`]).
    #[must_use]
    pub fn reset_address(&self) -> Option<u32> {
        match self.reset_address.load(Ordering::Relaxed) {
            NO_RESET_ADDRESS => None,
            at => Some(at as u32),
        }
    }

    /// Say where a reset starts this processor; `None` returns it to the
    /// configuration's vector. Takes effect at the next reset.
    pub fn set_reset_address(&self, at: Option<u32>) {
        self.reset_address
            .store(at.map_or(NO_RESET_ADDRESS, u64::from), Ordering::Relaxed);
    }

    /// The processor's inputs, for a board that wires them directly.
    #[must_use]
    pub fn lines(&self) -> Arc<Lines> {
        Arc::clone(&self.lines)
    }

    /// Address register `i` of the current window.
    #[must_use]
    pub fn a(&self, i: u32) -> u32 {
        self.session.lock().state.a(i)
    }

    /// Write address register `i` of the current window.
    pub fn set_a(&self, i: u32, v: u32) {
        self.session.lock().state.set_a(i, v);
    }

    /// Physical address register `i` (0..63), whatever the window.
    #[must_use]
    pub fn ar(&self, i: u32) -> u32 {
        self.session.lock().state.ar[(i & 63) as usize]
    }

    /// The program counter.
    #[must_use]
    pub fn pc(&self) -> u32 {
        self.session.lock().state.pc
    }

    /// Jump somewhere, abandoning a `WAITI`.
    pub fn set_pc(&self, pc: u32) {
        let mut s = self.session.lock();
        s.state.pc = pc;
        s.state.waiting = false;
    }

    /// Read special register `n` as `RSR` would, or `None` if this
    /// configuration has no such readable register.
    #[must_use]
    pub fn sr(&self, n: u32) -> Option<u32> {
        self.with_exec(|ex| ex.read_sr(n))
    }

    /// Write special register `n` as `WSR` would; `false` if this
    /// configuration has no such writable register.
    pub fn set_sr(&self, n: u32, v: u32) -> bool {
        self.with_exec(|ex| ex.write_sr(n, v))
    }

    /// Floating-point register `i`, as raw bits.
    #[must_use]
    pub fn fr(&self, i: u32) -> u32 {
        self.session.lock().state.fr[(i & 15) as usize]
    }

    /// Write floating-point register `i`.
    pub fn set_fr(&self, i: u32, v: u32) {
        self.session.lock().state.fr[(i & 15) as usize] = v;
    }

    /// `FCR` and `FSR`.
    #[must_use]
    pub fn fcr_fsr(&self) -> (u32, u32) {
        let s = self.session.lock();
        (s.state.fcr, s.state.fsr)
    }

    /// `THREADPTR`.
    #[must_use]
    pub fn threadptr(&self) -> u32 {
        self.session.lock().state.threadptr
    }

    /// Whether the processor is asleep in `WAITI`.
    #[must_use]
    pub fn is_waiting(&self) -> bool {
        self.session.lock().state.waiting
    }

    /// Bus accesses charged since reset.
    #[must_use]
    pub fn cycles(&self) -> u64 {
        self.session.lock().state.cycles
    }

    /// How many accesses the address space refused.
    #[must_use]
    pub fn bus_faults(&self) -> u64 {
        self.session.lock().state.faults
    }

    /// Drive interrupt input `n` directly.
    pub fn set_interrupt(&self, n: u32, asserted: bool) {
        self.lines.set_pin(n, asserted);
    }

    /// Request a reset; it happens on the next step.
    pub fn request_reset(&self) {
        self.lines.request_reset();
    }

    /// Run `f` against an execution borrow with no address space work —
    /// for the register accessors that share `exec`'s rules.
    fn with_exec<T>(&self, f: impl FnOnce(&mut Exec<'_>) -> T) -> T {
        let cfg = self.effective_config();
        let mut session = self.session.lock();
        let Session {
            state,
            space,
            cache,
            ..
        } = &mut *session;
        let scratch;
        let space = match space.as_deref() {
            Some(s) => s,
            None => {
                scratch = AddressSpace::new("xtensa-scratch", 32);
                &scratch
            }
        };
        let mut ex = Exec::new(state, space, cache, &cfg, &self.lines, ExitMask::NONE);
        f(&mut ex)
    }

    /// Execute one instruction, or take one interrupt.
    pub fn step(&self) -> u64 {
        self.step_to_exit().0
    }

    /// Execute one instruction, reporting an [`Exit`] if it produced one.
    pub fn step_to_exit(&self) -> (u64, Option<Exit>) {
        let (n, exit) = self.advance(1, true, None);
        (n, exit)
    }

    /// Execute until about `allowance` cycles are spent, an exit is
    /// produced, or (with `single`) one step is done.
    ///
    /// `pace` is a scheduler budget's: where in its domain the core stands
    /// as the allowance begins, for a core with peers in a dispatched round
    /// ([`crate::core::sched::Peers`]). With peers a sleep keeps no further
    /// ahead than the slowest one awake, and waits for it, rather than
    /// stepping over the rest of the allowance at once.
    fn advance(&self, allowance: u64, single: bool, pace: Option<u64>) -> (u64, Option<Exit>) {
        let cfg = self.effective_config();
        let exits = self.exit_mask();
        let native = self.native.get();
        let mut session = self.session.lock();
        if self.lines.take_reset_request() {
            let (cycles, debt) = (session.state.cycles, session.state.debt);
            session.state = State::new(&cfg);
            session.state.cycles = cycles;
            session.state.debt = debt;
        }
        if self.lines.held() {
            // Parked: time passes, nothing inside the processor moves.
            return (if single { 0 } else { allowance }, None);
        }
        let Session {
            state,
            space,
            cache,
            cursor,
        } = &mut *session;
        let Some(space) = space.as_deref() else {
            return (0, None);
        };
        // Peers only inside a scheduler budget of a dispatched round.
        let paced = pace.and_then(|base| {
            let cursor = cursor.as_ref()?;
            Some((cursor.peers()?, cursor, base))
        });
        let mut ex =
            Exec::new(state, space, cache, &cfg, &self.lines, exits).with_native(native.as_deref());
        let mut used = 0u64;
        let mut steps = 0u32;
        loop {
            if !single && ex.idle() {
                let room = allowance.saturating_sub(used);
                match &paced {
                    Some((peers, cursor, base)) if !cursor.exit_requested() => {
                        let from = base.wrapping_add(used);
                        let want = ex.sleep_room(room);
                        let (to, ends) =
                            peers.sleep(cursor, from, from.saturating_add(want), || !ex.idle());
                        let n = to.saturating_sub(from);
                        if n > 0 {
                            used += ex.sleep(n);
                        }
                        if ends {
                            // The round closes where a peer stopped, and
                            // this core with it.
                            break;
                        }
                    }
                    _ => used += ex.sleep(room),
                }
                if used >= allowance {
                    break;
                }
                continue;
            }
            used += ex.step();
            if let Some(exit) = ex.take_exit() {
                return (used, Some(exit));
            }
            if single || used >= allowance {
                break;
            }
            if let Some((_, cursor, base)) = &paced {
                steps = steps.wrapping_add(1);
                if steps.is_multiple_of(PROGRESS_EVERY) {
                    cursor.progress(base.wrapping_add(used));
                    // A peer returned short of where this allowance ends: it
                    // stopped at an event and the round closes there, so
                    // this core stops too (`core::sched::Peers::gone_bound`).
                    let end = base.wrapping_add(allowance);
                    if paced
                        .as_ref()
                        .and_then(|(peers, _, _)| peers.gone_bound())
                        .is_some_and(|gone| gone < end)
                    {
                        break;
                    }
                }
            }
        }
        (used, None)
    }

    /// Execute until at least `budget` cycles have been charged.
    pub fn run(&self, budget: u64) -> u64 {
        self.advance(budget, false, None).0
    }

    /// Run a scheduler budget, reporting exactly what was consumed — never
    /// more. The last instruction's overshoot is carried as debt into the
    /// next budget, as every core in this tree does.
    pub fn run_budget(&self, ticks: u64) -> u64 {
        let owed = self.session.lock().state.debt;
        if owed >= ticks {
            self.session.lock().state.debt = owed - ticks;
            return ticks;
        }
        let allowance = ticks - owed;
        // Where the allowance begins in the core's domain: where the call
        // began, plus the debt the budget has just paid.
        let base = self
            .session
            .lock()
            .cursor
            .as_ref()
            .map(|c| c.anchor().wrapping_add(owed));
        let (used, _) = self.advance(allowance, false, base);
        if used >= allowance {
            self.session.lock().state.debt = used - allowance;
            ticks
        } else {
            self.session.lock().state.debt = 0;
            owed + used
        }
    }

    /// Run until the budget is exhausted or an armed trap leaves the core.
    pub fn run_to_exit_ticks(&self, ticks: u64) -> Run {
        let owed = self.session.lock().state.debt;
        if owed >= ticks {
            self.session.lock().state.debt = owed - ticks;
            return Run::completed(Consumed::new(ticks));
        }
        let allowance = ticks - owed;
        let base = self
            .session
            .lock()
            .cursor
            .as_ref()
            .map(|c| c.anchor().wrapping_add(owed));
        let (used, exit) = self.advance(allowance, false, base);
        if let Some(exit) = exit {
            let total = owed + used;
            self.session.lock().state.debt = total.saturating_sub(ticks);
            return Run::exited(Consumed::new(total.min(ticks)), exit);
        }
        if used >= allowance {
            self.session.lock().state.debt = used - allowance;
            Run::completed(Consumed::new(ticks))
        } else {
            self.session.lock().state.debt = 0;
            Run::completed(Consumed::new(owed + used))
        }
    }

    /// Disassemble `count` instructions starting at `pc`, reading guest
    /// memory with debug attributes — a listing must not pop a FIFO.
    #[must_use]
    pub fn disassemble(&self, pc: u32, count: usize) -> Vec<disasm::Disassembled> {
        let Some(space) = self.space() else {
            return Vec::new();
        };
        let density = self.cfg.options.density;
        disasm::disassemble_run(pc, count, density, |addr| {
            space
                .read(u64::from(addr), Width::U8, MemAttrs::DEBUG)
                .ok()
                .map(|v| v as u8)
        })
    }
}

/// The `cpu.xtensa` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: "cpu.xtensa",
    version: 1,
    summary: "Xtensa LX6/LX7 interpreter in the ESP32/ESP32-S3 configuration: windows, interrupts, MAC16, FP",
    properties: &[
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "which configuration: `esp32` (LX6, default) or `esp32s3` (LX7)",
        },
        PropertySpec {
            name: "prid",
            kind: ValueKind::Uint,
            required: false,
            summary: "the value PRID reports (0xCDCD for a PRO CPU, 0xABAB for an APP CPU)",
        },
        PropertySpec {
            name: "reset",
            kind: ValueKind::Uint,
            required: false,
            summary: "where the program counter starts (default 0x40000400)",
        },
        PropertySpec {
            name: "engine",
            kind: ValueKind::Str,
            required: false,
            summary: "which execution engine; only `interp` exists",
        },
        PropertySpec {
            name: "interleave",
            kind: ValueKind::Uint,
            required: false,
            summary: "couple this core to the board's other coupled runnables: an input another one changes arrives at the instruction that changed it, a core asleep in WAITI is woken on the cycle of its wake-up, and two cores both awake run at most this many cycles apart (deterministic threading; 0, the default, is off)",
        },
    ],
    construct: |props| Ok(Box::new(Cpu::from_props(props)?)),
};

/// Register the Xtensa core with a
/// [`Catalog`](crate::machine::Catalog), under the family key `cpu-xtensa`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
pub fn register(c: &mut crate::machine::Catalog) -> crate::core::Result<()> {
    c.family("cpu-xtensa", |c| {
        c.add_classes(register_classes, bind, [schema()])
    })
}

/// Add this core's class to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register_classes(reg: &mut Registry) -> Result<()> {
    reg.add(&CLASS)
}

/// Which interrupt input a named port drives: `int0` to `int31`.
fn pin_number(port: &str) -> Option<u32> {
    let n = port.strip_prefix("int")?.parse::<u32>().ok()?;
    (n < 32).then_some(n)
}

/// Snapshot format version of [`Cpu`]'s chunk.
const SNAPSHOT_VERSION: u32 = 4;

impl Device for Cpu {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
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
        let n = pin_number(port)?;
        let pin = Arc::new(InterruptPin::new(Arc::clone(&self.lines), n, sources));
        pins.interrupts.push((n, Arc::clone(&pin)));
        Some(SinkPin { sink: pin, line: n })
    }

    fn is_runnable(&self) -> bool {
        true
    }

    fn run(&self, budget: Budget) -> Consumed {
        Consumed::new(self.run_budget(budget.ticks))
    }

    fn run_parked(&self) -> Option<u64> {
        self.parked()
    }

    fn attach_cursor(&self, cursor: crate::core::sched::TickCursor) {
        Cpu::attach_cursor(self, &cursor);
    }

    fn exceptions(&self) -> Option<Vec<crate::core::trace::ExceptionCount>> {
        Some(self.lines.exception_report())
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        match which {
            ExportId::RESET_ADDRESS => Some(Export::Cell(Arc::clone(&self.reset_address))),
            ExportId::NATIVE_CODE => Some(Export::Opaque(
                Arc::clone(&self.native) as Arc<dyn core::any::Any + Send + Sync>
            )),
            _ => None,
        }
    }

    fn reset(&self, kind: ResetKind) {
        let cfg = self.effective_config();
        self.session.lock().state = State::new(&cfg);
        if kind.is_power_on() {
            self.lines.set_all_pins(0);
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let session = self.session.lock();
        let s = &session.state;
        w.write_u32(SNAPSHOT_VERSION)?;
        for v in s.ar {
            w.write_u32(v)?;
        }
        for v in [
            s.pc,
            s.windowbase,
            s.windowstart,
            s.sar,
            s.lbeg,
            s.lend,
            s.lcount,
            s.br,
            s.scompare1,
        ] {
            w.write_u32(v)?;
        }
        w.write_u64(s.acc)?;
        for v in s.m {
            w.write_u32(v)?;
        }
        w.write_u32(s.ps)?;
        for arr in [&s.epc, &s.eps, &s.excsave] {
            for v in arr {
                w.write_u32(*v)?;
            }
        }
        for v in [
            s.depc,
            s.exccause,
            s.excvaddr,
            s.vecbase,
            s.intenable,
            s.interrupt,
            s.ccount,
        ] {
            w.write_u32(v)?;
        }
        for v in s.ccompare {
            w.write_u32(v)?;
        }
        w.write_u32(s.cpenable)?;
        for v in s.misc {
            w.write_u32(v)?;
        }
        for v in [
            s.threadptr,
            s.debugcause,
            s.icount,
            s.icountlevel,
            s.ibreakenable,
            s.ibreaka[0],
            s.ibreaka[1],
            s.dbreaka[0],
            s.dbreaka[1],
            s.dbreakc[0],
            s.dbreakc[1],
            s.ddr,
        ] {
            w.write_u32(v)?;
        }
        w.write_bytes(&s.itlb)?;
        w.write_bytes(&s.dtlb)?;
        for v in s.fr {
            w.write_u32(v)?;
        }
        for v in [s.fcr, s.fsr, s.f64[0], s.f64[1], s.f64[2]] {
            w.write_u32(v)?;
        }
        w.write_bool(s.waiting)?;
        w.write_bool(s.nmi_pending)?;
        w.write_u64(s.cycles)?;
        w.write_u64(s.debt)?;
        w.write_u64(s.faults)?;
        // The inputs are architectural: a restored machine whose timer was
        // already asserting must still see it.
        w.write_u32(self.lines.pins())?;
        w.write_u32(s.memctl)?;
        let p = &s.pie;
        for q in p.q {
            w.write_u64(q as u64)?;
            w.write_u64((q >> 64) as u64)?;
        }
        for v in p.qacc_h.iter().chain(p.qacc_l.iter()) {
            w.write_u32(*v)?;
        }
        w.write_u64(p.accx)?;
        w.write_u32(p.sar_byte)?;
        w.write_u32(p.fft_bit_width)?;
        w.write_u64(p.ua_state as u64)?;
        w.write_u64((p.ua_state >> 64) as u64)?;
        w.write_u32(p.gpio_out)?;
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let cfg = self.effective_config();
        let version = r.read_u32()?;
        if version != SNAPSHOT_VERSION {
            return Err(Error::Property(alloc::format!(
                "cpu.xtensa snapshot version {version}, expected {SNAPSHOT_VERSION}"
            )));
        }
        let mut s = State::new(&cfg);
        for slot in &mut s.ar {
            *slot = r.read_u32()?;
        }
        for slot in [
            &mut s.pc,
            &mut s.windowbase,
            &mut s.windowstart,
            &mut s.sar,
            &mut s.lbeg,
            &mut s.lend,
            &mut s.lcount,
            &mut s.br,
            &mut s.scompare1,
        ] {
            *slot = r.read_u32()?;
        }
        s.acc = r.read_u64()?;
        for slot in &mut s.m {
            *slot = r.read_u32()?;
        }
        s.ps = r.read_u32()?;
        for slot in s
            .epc
            .iter_mut()
            .chain(s.eps.iter_mut())
            .chain(s.excsave.iter_mut())
        {
            *slot = r.read_u32()?;
        }
        for slot in [
            &mut s.depc,
            &mut s.exccause,
            &mut s.excvaddr,
            &mut s.vecbase,
            &mut s.intenable,
            &mut s.interrupt,
            &mut s.ccount,
        ] {
            *slot = r.read_u32()?;
        }
        for slot in &mut s.ccompare {
            *slot = r.read_u32()?;
        }
        s.cpenable = r.read_u32()?;
        for slot in &mut s.misc {
            *slot = r.read_u32()?;
        }
        let [ia0, ia1] = &mut s.ibreaka;
        let [da0, da1] = &mut s.dbreaka;
        let [dc0, dc1] = &mut s.dbreakc;
        for slot in [
            &mut s.threadptr,
            &mut s.debugcause,
            &mut s.icount,
            &mut s.icountlevel,
            &mut s.ibreakenable,
            ia0,
            ia1,
            da0,
            da1,
            dc0,
            dc1,
            &mut s.ddr,
        ] {
            *slot = r.read_u32()?;
        }
        for (dst, name) in [(&mut s.itlb, "itlb"), (&mut s.dtlb, "dtlb")] {
            let bytes = r.read_bytes()?;
            if bytes.len() != 8 {
                return Err(Error::Property(alloc::format!(
                    "cpu.xtensa snapshot: {name} has {} entries, expected 8",
                    bytes.len()
                )));
            }
            dst.copy_from_slice(bytes);
        }
        for slot in &mut s.fr {
            *slot = r.read_u32()?;
        }
        let [f0, f1, f2] = &mut s.f64;
        for slot in [&mut s.fcr, &mut s.fsr, f0, f1, f2] {
            *slot = r.read_u32()?;
        }
        s.waiting = r.read_bool()?;
        s.nmi_pending = r.read_bool()?;
        s.cycles = r.read_u64()?;
        s.debt = r.read_u64()?;
        s.faults = r.read_u64()?;
        let pins = r.read_u32()?;
        s.memctl = r.read_u32()?;
        for q in &mut s.pie.q {
            let lo = r.read_u64()?;
            let hi = r.read_u64()?;
            *q = u128::from(lo) | (u128::from(hi) << 64);
        }
        for v in s.pie.qacc_h.iter_mut().chain(s.pie.qacc_l.iter_mut()) {
            *v = r.read_u32()?;
        }
        s.pie.accx = r.read_u64()? & pie::ACCX_MASK;
        s.pie.sar_byte = r.read_u32()? & 0xf;
        s.pie.fft_bit_width = r.read_u32()? & 0xf;
        let lo = r.read_u64()?;
        let hi = r.read_u64()?;
        s.pie.ua_state = u128::from(lo) | (u128::from(hi) << 64);
        s.pie.gpio_out = r.read_u32()? & 0xff;
        self.session.lock().state = s;
        self.lines.set_all_pins(pins);
        Ok(())
    }
}

/// The level-3 seam (`ROADMAP.md` §2.1): a processor that can stop *at* a
/// `SYSCALL`, a `BREAK` or a fault and hand control out.
impl ExitingCore for Cpu {
    fn exit_mask(&self) -> ExitMask {
        ExitMask::from_bits(self.exits.load(Ordering::Relaxed))
    }

    fn set_exit_mask(&self, mask: ExitMask) {
        self.exits.store(mask.bits(), Ordering::Relaxed);
    }

    fn run_to_exit(&self, budget: Budget) -> Run {
        self.run_to_exit_ticks(budget.ticks)
    }

    fn pc(&self) -> u64 {
        u64::from(Cpu::pc(self))
    }

    fn set_pc(&self, pc: u64) {
        Cpu::set_pc(self, pc as u32);
    }

    fn sp(&self) -> u64 {
        u64::from(self.a(1))
    }

    fn set_sp(&self, sp: u64) {
        self.set_a(1, sp as u32);
    }
}

impl Initiator for Cpu {
    fn requester(&self) -> RequesterId {
        RequesterId(self.requester.load(Ordering::Relaxed))
    }
}

/// The machine layer's half: where the machine gives the core its space.
impl crate::machine::Instance for Cpu {
    fn bind(&self, ctx: &crate::machine::BindCtx<'_>) -> Result<()> {
        let space = ctx.space().ok_or_else(|| Error::Config {
            at: ctx.path().to_string(),
            message: "an Xtensa core needs an address space to fetch from (`space = mem`)"
                .to_string(),
        })?;
        self.attach_space(Arc::clone(space));
        self.set_requester(ctx.requester());
        Ok(())
    }
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class name is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS.name, |props| Ok(Arc::new(Cpu::from_props(props)?)))
}

/// What the validator should know about `cpu.xtensa`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    const PORTS: [&str; 32] = [
        "int0", "int1", "int2", "int3", "int4", "int5", "int6", "int7", "int8", "int9", "int10",
        "int11", "int12", "int13", "int14", "int15", "int16", "int17", "int18", "int19", "int20",
        "int21", "int22", "int23", "int24", "int25", "int26", "int27", "int28", "int29", "int30",
        "int31",
    ];
    let mut schema = ClassSchema::new(CLASS.name)
        .prop(PropSchema::new("variant", ValueKind::Str).values(&["esp32", "esp32s3"]))
        .prop(PropSchema::new("prid", ValueKind::Uint))
        .prop(PropSchema::new("reset", ValueKind::Uint))
        .prop(PropSchema::new("engine", ValueKind::Str).values(&["interp"]))
        .prop(PropSchema::new("interleave", ValueKind::Uint));
    for port in PORTS {
        schema = schema.port(port, PortDir::In);
    }
    schema.port("reset", PortDir::In).port("hold", PortDir::In)
}

/// One of the 32 interrupt inputs, as something a wire can drive.
///
/// The pin keeps a handle on the processor's input latches, not on the
/// processor, so the core owning the pin is not a cycle.
#[derive(Debug)]
pub struct InterruptPin {
    lines: Arc<Lines>,
    pin: u32,
    inputs: FanIn,
    resolve: Resolve,
}

impl InterruptPin {
    /// Connect interrupt input `pin` (0..31) to a net driven by `sources`.
    #[must_use]
    pub fn new(lines: Arc<Lines>, pin: u32, sources: &[WireId]) -> InterruptPin {
        InterruptPin {
            lines,
            pin,
            inputs: FanIn::new(sources),
            resolve: Resolve::Or,
        }
    }

    /// Which input this pin drives.
    #[must_use]
    pub fn pin(&self) -> u32 {
        self.pin
    }
}

impl WireSink for InterruptPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let asserted = self.inputs.resolve(self.resolve).is_high();
        self.lines.set_pin(self.pin, asserted);
    }
}

/// The processor's reset input, as something a wire can drive.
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
}

impl WireSink for ResetPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        if self.inputs.resolve(self.resolve).is_high() {
            self.lines.request_reset();
        }
    }
}

/// The processor's hold input, as something a wire can drive: while any
/// driver holds it high the processor executes nothing ([`Lines::set_hold`]).
#[derive(Debug)]
pub struct HoldPin {
    lines: Arc<Lines>,
    inputs: FanIn,
}

impl HoldPin {
    /// Connect the hold input to a net driven by `sources`.
    #[must_use]
    pub fn new(lines: Arc<Lines>, sources: &[WireId]) -> HoldPin {
        HoldPin {
            lines,
            inputs: FanIn::new(sources),
        }
    }
}

impl WireSink for HoldPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        self.lines
            .set_hold(self.inputs.resolve(Resolve::Or).is_high());
    }
}

/// [`ExportId::RESET_ADDRESS`]'s "no address": a reset takes the
/// configuration's vector.
pub const NO_RESET_ADDRESS: u64 = u64::MAX;

/// A description of this core for `rsemu describe cpu.xtensa`, built from
/// [`isa::TABLE`] so it cannot drift from what the interpreter implements.
#[must_use]
pub fn describe_isa() -> String {
    use core::fmt::Write as _;
    let mut out = String::new();
    for insn in isa::TABLE {
        let _ = writeln!(
            out,
            "{:06x}/{:06x} {:<18} {:<14} {}",
            insn.bits,
            insn.mask,
            insn.op.mnemonic(),
            insn.req.name(),
            insn.op.summary()
        );
    }
    out
}
