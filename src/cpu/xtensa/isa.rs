//! The Xtensa instruction set, described **once**.
//!
//! CLAUDE.md forbids writing an instruction table twice — once for decode and
//! once for disassembly — because the two then drift, and the disassembler is
//! not a side project: gdb and the monitor both need it (`ROADMAP.md` §6). So
//! [`TABLE`] is the only description of the instruction set in this core, and
//! both [`decode`] and [`disasm`](super::disasm) read from it.
//!
//! # Encodings
//!
//! Xtensa instructions are 24 bits wide, or 16 with the Code Density Option,
//! and the length is decided by the low four bits of the first byte alone —
//! `op0` 8 to 13 is a narrow instruction (*Xtensa ISA Reference Manual*,
//! Table 7–192, "Whole Opcode Space"). Every row here is a (mask, match) pair
//! over the little-endian instruction word as the manual's §7.1 numbers its
//! bits: `op0` in 3..0, `t` in 7..4, `s` in 11..8, `r` in 15..12, `op1` in
//! 19..16 and `op2` in 23..20. The narrow formats (§7.1.10–7.1.12) put `t`,
//! `s` and `r` in the same places, which is why one set of field extractors
//! serves both lengths.
//!
//! [`INDEX`] buckets the rows by `op0` at compile time, so [`decode`] scans
//! one bucket — at most a few dozen rows for `QRST`, and one or two for most
//! of the others. The **first** match wins, and the table's own test requires
//! an overlap to be strictly more specific than the row it precedes.
//!
//! # Per-entry requirements, not a version number
//!
//! `ROADMAP.md` §6.1.1: an Xtensa is a set of configuration options, not a
//! version, and decode is gated **per row** against the configured options
//! ([`Req`]). An instruction the configuration lacks raises
//! `IllegalInstructionCause` rather than executing — which is how firmware
//! probes for an option, and how one build runs both an ESP32 and an
//! ESP32-S3.
//!
//! # Why there is no cycle column
//!
//! A cycle is charged *because a bus access happened*, not because a table
//! says an instruction takes N of them (CLAUDE.md, "CPU cores"). See
//! `exec`'s module documentation for what that means on this core.
//!
//! # Sources
//!
//! Tensilica, *Xtensa Instruction Set Architecture (ISA) Reference Manual*
//! (PD-09-0801-10-01, 2010): chapter 7's opcode maps (Tables 7–192 to 7–241)
//! for every row, chapter 6 for the operand forms. Cadence, *Xtensa ISA
//! Summary for all Xtensa LX Processors* (2022): Tables 227 and 228 for the
//! floating-point rows the 2010 manual predates (`MADDN.S`, `DIVN.S`,
//! `CONST.S` and the divide and square-root helpers).

use core::fmt;

/// Which configuration option an encoding needs.
///
/// The `ROADMAP.md` §6.1.1 gate. The names follow the manual's option names
/// (chapter 4), so a row's requirement can be checked against the option list
/// a part's documentation publishes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Req {
    /// The Core Architecture (§4.2): present on every Xtensa.
    Core,
    /// The Code Density Option (§4.3.1): the 16-bit encodings.
    Density,
    /// The Loop Option (§4.3.2).
    Loop,
    /// The 16-bit Integer Multiply Option (§4.3.4).
    Mul16,
    /// The 32-bit Integer Multiply Option (§4.3.5), low word.
    Mul32,
    /// The 32-bit Integer Multiply Option's high-word half (`MULUH`/`MULSH`).
    Mul32High,
    /// The 32-bit Integer Divide Option (§4.3.6).
    Div32,
    /// The MAC16 Option (§4.3.7).
    Mac16,
    /// The Miscellaneous Operations Option's `NSA`/`NSAU` group (§4.3.8).
    Nsa,
    /// The Miscellaneous Operations Option's `MIN`/`MAX` group.
    MinMax,
    /// The Miscellaneous Operations Option's `SEXT`.
    Sext,
    /// The Miscellaneous Operations Option's `CLAMPS`.
    Clamps,
    /// The Boolean Option (§4.3.10).
    Boolean,
    /// The Floating-Point Coprocessor Option (§4.3.11), single precision.
    Fp,
    /// The divide and square-root helper instructions the newer
    /// floating-point option adds (ISA Summary §4.3.11.5).
    FpDiv,
    /// The Multiprocessor Synchronization Option (§4.3.12): `L32AI`/`S32RI`.
    Sync,
    /// The Conditional Store Option (§4.3.13): `S32C1I`.
    S32c1i,
    /// The Exception Option (§4.4.1).
    Exception,
    /// The Interrupt Option (§4.4.4): `RSIL`, `WAITI`.
    Interrupt,
    /// The High-Priority Interrupt Option (§4.4.5): `RFI`.
    HighPri,
    /// The Region Protection Option (§4.6.3): the TLB instructions.
    Region,
    /// The Windowed Register Option (§4.7.1).
    Windowed,
    /// The Debug Option (§4.7.6): `BREAK`.
    Debug,
    /// Processor-interface external registers: `RER`/`WER` (§4.7.2).
    ExternRegs,
    /// The Code Density Option *and* the Windowed Register Option:
    /// `RETW.N`.
    DensityWindowed,
    /// The Code Density Option *and* the Debug Option: `BREAK.N`.
    DensityDebug,
    /// `SALT`/`SALTU`, the LX7's set-if-less-than.
    Salt,
    /// The ESP32-S3's Processor Instruction Extensions, coprocessor 3
    /// (`pie/mod.rs`).
    Pie,
    /// The ESP32-S3's dedicated-GPIO instructions (`EE.GET_GPIO_IN` and the
    /// `GPIO_OUT` writes): PIE's, but touching no coprocessor-3 state, so
    /// not gated by `CPENABLE[3]` (`pie/mod.rs`).
    PieGpio,
}

impl Req {
    /// A short name, for `rsemu describe` and the monitor.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Req::Core => "core",
            Req::Density => "density",
            Req::Loop => "loop",
            Req::Mul16 => "mul16",
            Req::Mul32 => "mul32",
            Req::Mul32High => "mul32h",
            Req::Div32 => "div32",
            Req::Mac16 => "mac16",
            Req::Nsa => "nsa",
            Req::MinMax => "minmax",
            Req::Sext => "sext",
            Req::Clamps => "clamps",
            Req::Boolean => "bool",
            Req::Fp => "fp",
            Req::FpDiv => "fpdiv",
            Req::Sync => "sync",
            Req::S32c1i => "s32c1i",
            Req::Exception => "exc",
            Req::Interrupt => "int",
            Req::HighPri => "hipri",
            Req::Region => "region",
            Req::Windowed => "window",
            Req::Debug => "debug",
            Req::ExternRegs => "extreg",
            Req::DensityWindowed => "density+window",
            Req::DensityDebug => "density+debug",
            Req::Salt => "salt",
            Req::Pie => "pie",
            Req::PieGpio => "pie-gpio",
        }
    }

    /// Whether the instruction belongs to coprocessor 0 — the floating-point
    /// unit — and therefore raises `Coprocessor0Disabled` while
    /// `CPENABLE[0]` is clear (§4.3.9).
    #[must_use]
    pub const fn coprocessor(self) -> Option<u32> {
        match self {
            Req::Fp | Req::FpDiv => Some(0),
            Req::Pie => Some(3),
            _ => None,
        }
    }
}

/// How an instruction's operands are laid out: what the disassembler prints,
/// and which fields name address registers — which the window-overflow check
/// needs (§4.7.1.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Fmt {
    /// No operands.
    None,
    /// `ar, as, at`.
    Rrr,
    /// `ar, at`.
    Rt,
    /// `ar, as`.
    Rs,
    /// `at, as`.
    Ts,
    /// `as`.
    S,
    /// `ar, as, sa` — `SLLI`, whose amount is stored as `32 - sa`.
    Slli,
    /// `ar, at, sa` — `SRAI`.
    Srai,
    /// `ar, at, sa` — `SRLI`, whose amount is the four-bit `s` field.
    Srli,
    /// `ar, at, shift, bits` — `EXTUI`.
    Extui,
    /// `sa` — `SSAI`.
    Ssai,
    /// `ar, as, t + 7` — `SEXT` and `CLAMPS`.
    Sext,
    /// `at, sr` — `RSR`, `WSR`, `XSR`.
    Sr,
    /// `ar, ur` — `RUR`.
    Rur,
    /// `at, ur` — `WUR`.
    Wur,
    /// `at, level` — `RSIL`.
    Rsil,
    /// `imm4` in `s` — `WAITI`, `RFI`.
    ImmS,
    /// `s, t` — `BREAK`.
    Break,
    /// `imm4` in `t`, signed — `ROTW`.
    Rotw,
    /// `bt, bs` — `ANY4` and friends.
    BoolReduce,
    /// `br, bs, bt` — `ANDB` and friends.
    Bool3,
    /// `ar, as, bt` — `MOVF`, `MOVT`.
    MovBool,
    /// `at, as` — the TLB reads, probes and writes.
    Tlb,
    /// `as` — the TLB invalidates.
    TlbS,
    /// `at, label` — `L32R`.
    L32r,
    /// `at, as, imm8` — a byte access.
    Mem1,
    /// `at, as, imm8 * 2` — a halfword access.
    Mem2,
    /// `at, as, imm8 * 4` — a word access.
    Mem4,
    /// `at, as, simm8` — `ADDI`.
    Addi,
    /// `at, as, simm8 * 256` — `ADDMI`.
    Addmi,
    /// `at, simm12` — `MOVI`.
    Movi,
    /// `label` — `CALLn`, word-aligned target.
    Call,
    /// `label` — `J`.
    Jump,
    /// `as, at, label`.
    BranchRr,
    /// `as, b4const, label`.
    BranchImm,
    /// `as, b4constu, label`.
    BranchImmU,
    /// `as, bit, label` — `BBCI`, `BBSI`.
    BranchBit,
    /// `as, label` — the twelve-bit compares against zero.
    BranchZ,
    /// `bs, label` — `BF`, `BT`.
    BranchBool,
    /// `as, label` — `LOOP` and friends.
    Loop,
    /// `as, imm12 * 8` — `ENTRY`.
    Entry,
    /// `at, as, -64..-4` — `L32E`, `S32E`.
    E32,
    /// `at, as, r * 4` — `L32I.N`, `S32I.N`.
    NarrowMem,
    /// `ar, as, imm` — `ADDI.N`, where 0 means -1.
    NarrowAddi,
    /// `as, imm7` — `MOVI.N`.
    NarrowMovi,
    /// `as, label` — `BEQZ.N`, `BNEZ.N`.
    NarrowBranch,
    /// `imm4` in `s` — `BREAK.N`.
    NarrowBreak,
    /// `fr, fs, ft`.
    FRrr,
    /// `fr, fs`.
    FRs,
    /// `fr, imm` — `CONST.S`.
    FConst,
    /// `ar, fs, scale` — float to fixed.
    FToInt,
    /// `fr, as, scale` — fixed to float.
    IntToF,
    /// `ar, fs` — `RFR`.
    Rfr,
    /// `fr, as` — `WFR`.
    Wfr,
    /// `br, fs, ft` — the comparisons.
    FCmp,
    /// `fr, fs, at` — the conditional moves on an address register.
    FMovA,
    /// `fr, fs, bt` — the conditional moves on a boolean.
    FMovB,
    /// `ft, as, imm8 * 4` — `LSI` and friends.
    FMem,
    /// `fr, as, at` — `LSX` and friends.
    FMemX,
    /// `as, at` — MAC16 on two address registers.
    MacAa,
    /// `as, my` — an address register and `m2`/`m3`.
    MacAd,
    /// `mx, at` — `m0`/`m1` and an address register.
    MacDa,
    /// `mx, my`.
    MacDd,
    /// `mw, as, mx, at` — a multiply-accumulate with a parallel load.
    MacDaLd,
    /// `mw, as, mx, my`.
    MacDdLd,
    /// `mw, as` — `LDINC`, `LDDEC`.
    MacLd,
    /// An ESP32-S3 PIE row: its fields and operand order are in `pie/mod.rs`.
    Pie,
}

/// The address-register fields a format reads or writes.
pub mod ar {
    /// The `r` field names an address register.
    pub const R: u8 = 1;
    /// The `s` field names an address register.
    pub const S: u8 = 2;
    /// The `t` field names an address register.
    pub const T: u8 = 4;
}

impl Fmt {
    /// Which of `r`, `s` and `t` name address registers ([`ar`]).
    ///
    /// What `WindowCheck` reads (§4.7.1.3): the first reference to a
    /// register whose window is still occupied by a caller's frame is what
    /// raises the overflow, so getting this wrong either spills too eagerly
    /// or lets an instruction clobber a frame nobody saved.
    #[must_use]
    pub const fn ar_fields(self) -> u8 {
        use ar::{R, S, T};
        match self {
            Fmt::Rrr => R | S | T,
            Fmt::Rt | Fmt::Srai | Fmt::Srli | Fmt::Extui => R | T,
            Fmt::Rs | Fmt::Slli | Fmt::Sext | Fmt::MovBool => R | S,
            Fmt::Ts
            | Fmt::Tlb
            | Fmt::Mem1
            | Fmt::Mem2
            | Fmt::Mem4
            | Fmt::Addi
            | Fmt::Addmi
            | Fmt::E32
            | Fmt::NarrowMem => S | T,
            Fmt::S
            | Fmt::TlbS
            | Fmt::BranchImm
            | Fmt::BranchImmU
            | Fmt::BranchBit
            | Fmt::BranchZ
            | Fmt::Loop
            | Fmt::Entry
            | Fmt::NarrowMovi
            | Fmt::NarrowBranch
            | Fmt::IntToF
            | Fmt::Wfr
            | Fmt::FMem
            | Fmt::MacAd
            | Fmt::MacDdLd
            | Fmt::MacLd => S,
            Fmt::Sr | Fmt::Wur | Fmt::Rsil | Fmt::L32r | Fmt::Movi | Fmt::FMovA | Fmt::MacDa => T,
            Fmt::Rur | Fmt::FToInt | Fmt::Rfr => R,
            Fmt::NarrowAddi => R | S,
            Fmt::BranchRr | Fmt::FMemX | Fmt::MacAa | Fmt::MacDaLd => S | T,
            Fmt::None
            | Fmt::Ssai
            | Fmt::ImmS
            | Fmt::Break
            | Fmt::Rotw
            | Fmt::BoolReduce
            | Fmt::Bool3
            | Fmt::Call
            | Fmt::Jump
            | Fmt::BranchBool
            | Fmt::NarrowBreak
            | Fmt::FRrr
            | Fmt::FRs
            | Fmt::FConst
            | Fmt::FCmp
            | Fmt::FMovB
            | Fmt::MacDd
            | Fmt::Pie => 0,
        }
    }
}

/// One row of the instruction description.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Insn {
    /// What it does.
    pub op: Op,
    /// The bits of the encoding that are fixed.
    pub mask: u32,
    /// What those bits must be.
    pub bits: u32,
    /// The encoded length in bytes: 2, 3, or 4 for a wide PIE row.
    pub len: u8,
    /// Operand layout, and therefore the disassembly.
    pub fmt: Fmt,
    /// What the configuration must have for this to decode.
    pub req: Req,
}

/// Declare the operation enum, its mnemonics, its summaries and the decode
/// table from one list of rows.
macro_rules! isa {
    ($($mask:literal $bits:literal $len:literal $op:ident $mn:literal $fmt:ident $req:ident $summary:literal;)*) => {
        /// One operation, independent of how it is encoded.
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
        #[non_exhaustive]
        pub enum Op {
            $(
                #[doc = $summary]
                $op,
            )*
        }

        impl Op {
            /// The assembler mnemonic. A `*` stands for the MAC16 operand
            /// halves (`ll`, `hl`, `lh`, `hh`), which the disassembler fills
            /// in from the encoding.
            #[must_use]
            pub const fn mnemonic(self) -> &'static str {
                match self { $(Op::$op => $mn,)* }
            }

            /// A one-line description, for `rsemu describe` and the monitor.
            #[must_use]
            pub const fn summary(self) -> &'static str {
                match self { $(Op::$op => $summary,)* }
            }

            /// Every operation this core implements, in table order.
            pub const ALL: &'static [Op] = &[$(Op::$op,)*];
        }

        /// The decode table: the only description of the instruction set in
        /// this core.
        pub static TABLE: &[Insn] = &[
            $(Insn {
                op: Op::$op,
                mask: $mask,
                bits: $bits,
                len: $len,
                fmt: Fmt::$fmt,
                req: Req::$req,
            },)*
        ];
    };
}

isa! {
    // -- QRST / RST0 / ST0 / SNM0 (Tables 7-193 to 7-198) ------------------
    0xffffff 0x000000 3 Ill      "ill"      None     Core       "illegal instruction, guaranteed";
    0xffffff 0x000080 3 Ret      "ret"      None     Core       "return from a CALL0 subroutine";
    0xffffff 0x000090 3 Retw     "retw"     None     Windowed   "windowed return: unrotate and jump";
    0xfff0ff 0x0000a0 3 Jx       "jx"       S        Core       "jump to an address register";
    0xfff0ff 0x0000c0 3 Callx0   "callx0"   S        Core       "call through a register, no rotation";
    0xfff0ff 0x0000d0 3 Callx4   "callx4"   S        Windowed   "call through a register, rotating by four";
    0xfff0ff 0x0000e0 3 Callx8   "callx8"   S        Windowed   "call through a register, rotating by eight";
    0xfff0ff 0x0000f0 3 Callx12  "callx12"  S        Windowed   "call through a register, rotating by twelve";
    0xfff00f 0x001000 3 Movsp    "movsp"    Ts       Windowed   "move to the stack pointer, checking the caller's window";
    // SYNC (Table 7-199): every form requires s = 0.
    0xffffff 0x002000 3 Isync    "isync"    None     Core       "instruction fetch synchronize";
    0xffffff 0x002010 3 Rsync    "rsync"    None     Core       "register read synchronize";
    0xffffff 0x002020 3 Esync    "esync"    None     Core       "execute synchronize";
    0xffffff 0x002030 3 Dsync    "dsync"    None     Core       "load/store synchronize";
    0xffffff 0x002080 3 Excw     "excw"     None     Exception  "wait for prior instructions' exceptions";
    0xffffff 0x0020c0 3 Memw     "memw"     None     Core       "order memory accesses";
    0xffffff 0x0020d0 3 Extw     "extw"     None     Core       "order external effects";
    0xffffff 0x0020f0 3 Nop      "nop"      None     Core       "no operation";
    // RFEI and RFET (Tables 7-200 and 7-201).
    0xffffff 0x003000 3 Rfe      "rfe"      None     Exception  "return from a general exception";
    0xffffff 0x003200 3 Rfde     "rfde"     None     Exception  "return from a double exception";
    0xffffff 0x003400 3 Rfwo     "rfwo"     None     Windowed   "return from a window-overflow handler";
    0xffffff 0x003500 3 Rfwu     "rfwu"     None     Windowed   "return from a window-underflow handler";
    0xfff0ff 0x003010 3 Rfi      "rfi"      ImmS     HighPri    "return from a high-priority interrupt";
    0xfff00f 0x004000 3 Break    "break"    Break    Debug      "raise a debug exception";
    0xffffff 0x005000 3 Syscall  "syscall"  None     Exception  "raise a system-call exception";
    0xfff00f 0x006000 3 Rsil     "rsil"     Rsil     Interrupt  "read PS and set the interrupt level";
    0xfff0ff 0x007000 3 Waiti    "waiti"    ImmS     Interrupt  "set the interrupt level and wait for an interrupt";
    0xfff00f 0x008000 3 Any4     "any4"     BoolReduce Boolean  "OR of four booleans";
    0xfff00f 0x009000 3 All4     "all4"     BoolReduce Boolean  "AND of four booleans";
    0xfff00f 0x00a000 3 Any8     "any8"     BoolReduce Boolean  "OR of eight booleans";
    0xfff00f 0x00b000 3 All8     "all8"     BoolReduce Boolean  "AND of eight booleans";

    // -- RST0, the three-register ALU (Table 7-194) ------------------------
    0xff000f 0x100000 3 And      "and"      Rrr      Core       "bitwise AND";
    0xff000f 0x200000 3 Or       "or"       Rrr      Core       "bitwise OR";
    0xff000f 0x300000 3 Xor      "xor"      Rrr      Core       "bitwise exclusive-OR";
    // ST1 (Table 7-202).
    0xfff0ff 0x400000 3 Ssr      "ssr"      S        Core       "set the shift amount for a right shift";
    0xfff0ff 0x401000 3 Ssl      "ssl"      S        Core       "set the shift amount for a left shift";
    0xfff0ff 0x402000 3 Ssa8l    "ssa8l"    S        Core       "set the shift amount for a little-endian byte align";
    0xfff0ff 0x403000 3 Ssa8b    "ssa8b"    S        Core       "set the shift amount for a big-endian byte align";
    0xfff0ef 0x404000 3 Ssai     "ssai"     Ssai     Core       "set the shift amount from an immediate";
    0xfff00f 0x406000 3 Rer      "rer"      Ts       ExternRegs "read an external register";
    0xfff00f 0x407000 3 Wer      "wer"      Ts       ExternRegs "write an external register";
    0xffff0f 0x408000 3 Rotw     "rotw"     Rotw     Windowed   "rotate the register window";
    0xfff00f 0x40e000 3 Nsa      "nsa"      Ts       Nsa        "normalization shift amount, signed";
    0xfff00f 0x40f000 3 Nsau     "nsau"     Ts       Nsa        "normalization shift amount, unsigned";
    // TLB (Table 7-203), as the Region Protection Option defines them.
    0xfff00f 0x503000 3 Ritlb0   "ritlb0"   Tlb      Region     "read an instruction TLB entry's virtual part";
    0xfff0ff 0x504000 3 Iitlb    "iitlb"    TlbS     Region     "invalidate an instruction TLB entry";
    0xfff00f 0x505000 3 Pitlb    "pitlb"    Tlb      Region     "probe the instruction TLB";
    0xfff00f 0x506000 3 Witlb    "witlb"    Tlb      Region     "write an instruction TLB entry";
    0xfff00f 0x507000 3 Ritlb1   "ritlb1"   Tlb      Region     "read an instruction TLB entry's translation";
    0xfff00f 0x50b000 3 Rdtlb0   "rdtlb0"   Tlb      Region     "read a data TLB entry's virtual part";
    0xfff0ff 0x50c000 3 Idtlb    "idtlb"    TlbS     Region     "invalidate a data TLB entry";
    0xfff00f 0x50d000 3 Pdtlb    "pdtlb"    Tlb      Region     "probe the data TLB";
    0xfff00f 0x50e000 3 Wdtlb    "wdtlb"    Tlb      Region     "write a data TLB entry";
    0xfff00f 0x50f000 3 Rdtlb1   "rdtlb1"   Tlb      Region     "read a data TLB entry's translation";
    // RT0 (Table 7-204).
    0xff0f0f 0x600000 3 Neg      "neg"      Rt       Core       "negate";
    0xff0f0f 0x600100 3 Abs      "abs"      Rt       Core       "absolute value";
    0xff000f 0x800000 3 Add      "add"      Rrr      Core       "add";
    0xff000f 0x900000 3 Addx2    "addx2"    Rrr      Core       "add, the first operand shifted left by one";
    0xff000f 0xa00000 3 Addx4    "addx4"    Rrr      Core       "add, the first operand shifted left by two";
    0xff000f 0xb00000 3 Addx8    "addx8"    Rrr      Core       "add, the first operand shifted left by three";
    0xff000f 0xc00000 3 Sub      "sub"      Rrr      Core       "subtract";
    0xff000f 0xd00000 3 Subx2    "subx2"    Rrr      Core       "subtract, the first operand shifted left by one";
    0xff000f 0xe00000 3 Subx4    "subx4"    Rrr      Core       "subtract, the first operand shifted left by two";
    0xff000f 0xf00000 3 Subx8    "subx8"    Rrr      Core       "subtract, the first operand shifted left by three";

    // -- RST1 (Table 7-205) ------------------------------------------------
    0xef000f 0x010000 3 Slli     "slli"     Slli     Core       "shift left logical by an immediate";
    0xef000f 0x210000 3 Srai     "srai"     Srai     Core       "shift right arithmetic by an immediate";
    0xff000f 0x410000 3 Srli     "srli"     Srli     Core       "shift right logical by an immediate (0..15)";
    0xff000f 0x610000 3 Xsr      "xsr"      Sr       Core       "exchange a special register";
    0xff000f 0x810000 3 Src      "src"      Rrr      Core       "funnel shift right by SAR";
    0xff0f0f 0x910000 3 Srl      "srl"      Rt       Core       "shift right logical by SAR";
    0xff00ff 0xa10000 3 Sll      "sll"      Rs       Core       "shift left logical by 32 - SAR";
    0xff0f0f 0xb10000 3 Sra      "sra"      Rt       Core       "shift right arithmetic by SAR";
    0xff000f 0xc10000 3 Mul16u   "mul16u"   Rrr      Mul16      "unsigned 16 x 16 multiply";
    0xff000f 0xd10000 3 Mul16s   "mul16s"   Rrr      Mul16      "signed 16 x 16 multiply";

    // -- RST2 (Table 7-209) ------------------------------------------------
    0xff000f 0x020000 3 Andb     "andb"     Bool3    Boolean    "boolean AND";
    0xff000f 0x120000 3 Andbc    "andbc"    Bool3    Boolean    "boolean AND with complement";
    0xff000f 0x220000 3 Orb      "orb"      Bool3    Boolean    "boolean OR";
    0xff000f 0x320000 3 Orbc     "orbc"     Bool3    Boolean    "boolean OR with complement";
    0xff000f 0x420000 3 Xorb     "xorb"     Bool3    Boolean    "boolean exclusive-OR";
    0xff000f 0x620000 3 Saltu    "saltu"    Rrr      Salt       "set to 1 if less than, unsigned";
    0xff000f 0x720000 3 Salt     "salt"     Rrr      Salt       "set to 1 if less than, signed";
    0xff000f 0x820000 3 Mull     "mull"     Rrr      Mul32      "multiply, low 32 bits";
    0xff000f 0xa20000 3 Muluh    "muluh"    Rrr      Mul32High  "multiply unsigned, high 32 bits";
    0xff000f 0xb20000 3 Mulsh    "mulsh"    Rrr      Mul32High  "multiply signed, high 32 bits";
    0xff000f 0xc20000 3 Quou     "quou"     Rrr      Div32      "quotient, unsigned";
    0xff000f 0xd20000 3 Quos     "quos"     Rrr      Div32      "quotient, signed";
    0xff000f 0xe20000 3 Remu     "remu"     Rrr      Div32      "remainder, unsigned";
    0xff000f 0xf20000 3 Rems     "rems"     Rrr      Div32      "remainder, signed";

    // -- RST3 (Table 7-210) ------------------------------------------------
    0xff000f 0x030000 3 Rsr      "rsr"      Sr       Core       "read a special register";
    0xff000f 0x130000 3 Wsr      "wsr"      Sr       Core       "write a special register";
    0xff000f 0x230000 3 Sext     "sext"     Sext     Sext       "sign-extend from bit t + 7";
    0xff000f 0x330000 3 Clamps   "clamps"   Sext     Clamps     "clamp to a signed (t + 8)-bit range";
    0xff000f 0x430000 3 Min      "min"      Rrr      MinMax     "signed minimum";
    0xff000f 0x530000 3 Max      "max"      Rrr      MinMax     "signed maximum";
    0xff000f 0x630000 3 Minu     "minu"     Rrr      MinMax     "unsigned minimum";
    0xff000f 0x730000 3 Maxu     "maxu"     Rrr      MinMax     "unsigned maximum";
    0xff000f 0x830000 3 Moveqz   "moveqz"   Rrr      Core       "move if the test register is zero";
    0xff000f 0x930000 3 Movnez   "movnez"   Rrr      Core       "move if the test register is non-zero";
    0xff000f 0xa30000 3 Movltz   "movltz"   Rrr      Core       "move if the test register is negative";
    0xff000f 0xb30000 3 Movgez   "movgez"   Rrr      Core       "move if the test register is not negative";
    0xff000f 0xc30000 3 Movf     "movf"     MovBool  Boolean    "move if a boolean is false";
    0xff000f 0xd30000 3 Movt     "movt"     MovBool  Boolean    "move if a boolean is true";
    0xff000f 0xe30000 3 Rur      "rur"      Rur      Core       "read a user register";
    0xff000f 0xf30000 3 Wur      "wur"      Wur      Core       "write a user register";

    0x0e000f 0x040000 3 Extui    "extui"    Extui    Core       "extract an unsigned field";

    // -- LSCX and LSC4 (Tables 7-211 and 7-212) ----------------------------
    0xff000f 0x080000 3 Lsx      "lsx"      FMemX    Fp         "load single, indexed";
    0xff000f 0x180000 3 Lsxp     "lsxp"     FMemX    Fp         "load single, indexed, base post-increment";
    0xff000f 0x480000 3 Ssx      "ssx"      FMemX    Fp         "store single, indexed";
    0xff000f 0x580000 3 Ssxp     "ssxp"     FMemX    Fp         "store single, indexed, base post-increment";
    0xff000f 0x090000 3 L32e     "l32e"     E32      Windowed   "load for a window exception handler";
    0xff000f 0x490000 3 S32e     "s32e"     E32      Windowed   "store for a window exception handler";

    // -- FP0, FP1OP and FP1 (Summary Tables 227 to 229) ---------------------
    0xff000f 0x0a0000 3 AddS     "add.s"    FRrr     Fp         "single-precision add";
    0xff000f 0x1a0000 3 SubS     "sub.s"    FRrr     Fp         "single-precision subtract";
    0xff000f 0x2a0000 3 MulS     "mul.s"    FRrr     Fp         "single-precision multiply";
    0xff000f 0x4a0000 3 MaddS    "madd.s"   FRrr     Fp         "single-precision fused multiply-add";
    0xff000f 0x5a0000 3 MsubS    "msub.s"   FRrr     Fp         "single-precision fused multiply-subtract";
    0xff000f 0x6a0000 3 MaddnS   "maddn.s"  FRrr     FpDiv      "fused multiply-add, rounded to nearest, no flags";
    0xff000f 0x7a0000 3 DivnS    "divn.s"   FRrr     FpDiv      "the final step of a divide or square-root sequence";
    0xff000f 0x8a0000 3 RoundS   "round.s"  FToInt   Fp         "to signed fixed point, rounding to nearest";
    0xff000f 0x9a0000 3 TruncS   "trunc.s"  FToInt   Fp         "to signed fixed point, rounding toward zero";
    0xff000f 0xaa0000 3 FloorS   "floor.s"  FToInt   Fp         "to signed fixed point, rounding down";
    0xff000f 0xba0000 3 CeilS    "ceil.s"   FToInt   Fp         "to signed fixed point, rounding up";
    0xff000f 0xca0000 3 FloatS   "float.s"  IntToF   Fp         "from signed fixed point";
    0xff000f 0xda0000 3 UfloatS  "ufloat.s" IntToF   Fp         "from unsigned fixed point";
    0xff000f 0xea0000 3 UtruncS  "utrunc.s" FToInt   Fp         "to unsigned fixed point, rounding toward zero";
    0xff00ff 0xfa0000 3 MovS     "mov.s"    FRs      Fp         "single-precision move";
    0xff00ff 0xfa0010 3 AbsS     "abs.s"    FRs      Fp         "single-precision absolute value";
    0xff00ff 0xfa0030 3 ConstS   "const.s"  FConst   FpDiv      "load a floating-point constant";
    0xff00ff 0xfa0040 3 Rfr      "rfr"      Rfr      Fp         "move a floating-point register to an address register";
    0xff00ff 0xfa0050 3 Wfr      "wfr"      Wfr      Fp         "move an address register to a floating-point register";
    0xff00ff 0xfa0060 3 NegS     "neg.s"    FRs      Fp         "single-precision negate";
    0xff00ff 0xfa0070 3 Div0S    "div0.s"   FRs      FpDiv      "the first step of a divide sequence";
    0xff00ff 0xfa0080 3 Recip0S  "recip0.s" FRs      FpDiv      "a reciprocal approximation";
    0xff00ff 0xfa0090 3 Sqrt0S   "sqrt0.s"  FRs      FpDiv      "the first step of a square-root sequence";
    0xff00ff 0xfa00a0 3 Rsqrt0S  "rsqrt0.s" FRs      FpDiv      "a reciprocal square-root approximation";
    0xff00ff 0xfa00b0 3 Nexp01S  "nexp01.s" FRs      FpDiv      "narrow the exponent range and negate";
    0xff00ff 0xfa00c0 3 MksadjS  "mksadj.s" FRs      FpDiv      "make the square-root adjustment";
    0xff00ff 0xfa00d0 3 MkdadjS  "mkdadj.s" FRs      FpDiv      "make the divide adjustment";
    0xff00ff 0xfa00e0 3 AddexpS  "addexp.s" FRs      FpDiv      "add an exponent adjustment";
    0xff00ff 0xfa00f0 3 AddexpmS "addexpm.s" FRs     FpDiv      "add an exponent adjustment from the mantissa";
    0xff000f 0x1b0000 3 UnS      "un.s"     FCmp     Fp         "compare unordered";
    0xff000f 0x2b0000 3 OeqS     "oeq.s"    FCmp     Fp         "compare ordered and equal";
    0xff000f 0x3b0000 3 UeqS     "ueq.s"    FCmp     Fp         "compare unordered or equal";
    0xff000f 0x4b0000 3 OltS     "olt.s"    FCmp     Fp         "compare ordered and less than";
    0xff000f 0x5b0000 3 UltS     "ult.s"    FCmp     Fp         "compare unordered or less than";
    0xff000f 0x6b0000 3 OleS     "ole.s"    FCmp     Fp         "compare ordered and less than or equal";
    0xff000f 0x7b0000 3 UleS     "ule.s"    FCmp     Fp         "compare unordered or less than or equal";
    0xff000f 0x8b0000 3 MoveqzS  "moveqz.s" FMovA    Fp         "move if an address register is zero";
    0xff000f 0x9b0000 3 MovnezS  "movnez.s" FMovA    Fp         "move if an address register is non-zero";
    0xff000f 0xab0000 3 MovltzS  "movltz.s" FMovA    Fp         "move if an address register is negative";
    0xff000f 0xbb0000 3 MovgezS  "movgez.s" FMovA    Fp         "move if an address register is not negative";
    0xff000f 0xcb0000 3 MovfS    "movf.s"   FMovB    Fp         "move if a boolean is false";
    0xff000f 0xdb0000 3 MovtS    "movt.s"   FMovB    Fp         "move if a boolean is true";
    // ESP32-S3 PIE (pie/mod.rs): its two 24-bit rows in op0 0, the CUST0 and
    // CUST1 spaces (op1 6 and 7) of the 2010 opcode map.
    0x0f000f 0x060000 3 EeLdf64Xp                    "ee.ldf.64.xp"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.28";
    0x0f000f 0x070000 3 EeStf64Xp                    "ee.stf.64.xp"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.68";

    // -- L32R, LSAI and LSCI (Tables 7-192, 7-216, 7-220) -------------------
    0x00000f 0x000001 3 L32r     "l32r"     L32r     Core       "load a PC-relative literal";
    0x00f00f 0x000002 3 L8ui     "l8ui"     Mem1     Core       "load an unsigned byte";
    0x00f00f 0x001002 3 L16ui    "l16ui"    Mem2     Core       "load an unsigned halfword";
    0x00f00f 0x002002 3 L32i     "l32i"     Mem4     Core       "load a word";
    0x00f00f 0x004002 3 S8i      "s8i"      Mem1     Core       "store a byte";
    0x00f00f 0x005002 3 S16i     "s16i"     Mem2     Core       "store a halfword";
    0x00f00f 0x006002 3 S32i     "s32i"     Mem4     Core       "store a word";
    0x00f00f 0x009002 3 L16si    "l16si"    Mem2     Core       "load a signed halfword";
    0x00f00f 0x00a002 3 Movi     "movi"     Movi     Core       "move a twelve-bit signed immediate";
    0x00f00f 0x00b002 3 L32ai    "l32ai"    Mem4     Sync       "load a word with acquire semantics";
    0x00f00f 0x00c002 3 Addi     "addi"     Addi     Core       "add an eight-bit signed immediate";
    0x00f00f 0x00d002 3 Addmi    "addmi"    Addmi    Core       "add an eight-bit signed immediate times 256";
    0x00f00f 0x00e002 3 S32c1i   "s32c1i"   Mem4     S32c1i     "store a word if memory equals SCOMPARE1";
    0x00f00f 0x00f002 3 S32ri    "s32ri"    Mem4     Sync       "store a word with release semantics";
    0x00f00f 0x000003 3 Lsi      "lsi"      FMem     Fp         "load single";
    0x00f00f 0x004003 3 Ssi      "ssi"      FMem     Fp         "store single";
    0x00f00f 0x008003 3 Lsip     "lsip"     FMem     Fp         "load single, base post-increment";
    0x00f00f 0x00c003 3 Ssip     "ssip"     FMem     Fp         "store single, base post-increment";

    // -- MAC16 (Tables 7-221 to 7-231) -------------------------------------
    //
    // One row per operation *family*: the low two bits of `op1` pick the
    // operand halves (LL, HL, LH, HH), which the interpreter reads from the
    // word and the disassembler spells out in place of the `*`.
    // ESP32-S3 PIE, coprocessor 3 (pie/mod.rs; TRM v1.8 §1.8). The S3 carries
    // MAC16 too, and a PIE word is never a valid MAC16 one; the MAC16 rows
    // below leave fields free that a real MAC16 instruction holds at zero, so
    // PIE's more specific rows come first, and among them a row whose mask is
    // a superset of an overlapping one precedes it (generated in that order).
    0xffffff 0x250804 3 EeZeroAccx                   "ee.zero.accx"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.215";
    0xffffff 0x250844 3 EeZeroQacc                   "ee.zero.qacc"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.217";
    0xcf7fff 0xcd7f24 3 EeMovS16Qacc                 "ee.mov.s16.qacc"                  Pie      Pie      "ESP32-S3 PIE, TRM 1.8.38";
    0xcf7fff 0xcd7f34 3 EeMovS8Qacc                  "ee.mov.s8.qacc"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.39";
    0xcf7fff 0xcd7f64 3 EeMovU16Qacc                 "ee.mov.u16.qacc"                  Pie      Pie      "ESP32-S3 PIE, TRM 1.8.40";
    0xcf7fff 0xcd7f74 3 EeMovU8Qacc                  "ee.mov.u8.qacc"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.41";
    0xcf7fff 0xcd7fa4 3 EeZeroQ                      "ee.zero.q"                        Pie      Pie      "ESP32-S3 PIE, TRM 1.8.216";
    0xffff0f 0x650804 3 EeGetGpioIn                  "ee.get_gpio_in"                   Pie      PieGpio  "ESP32-S3 PIE, TRM 1.8.16";
    0xcf7f2f 0xcd7f04 3 EeNotq                       "ee.notq"                          Pie      Pie      "ESP32-S3 PIE, TRM 1.8.44";
    0xffa0ff 0x1a0084 3 EeVmulasS16Accx              "ee.vmulas.s16.accx"               Pie      Pie      "ESP32-S3 PIE, TRM 1.8.134";
    0xffa0ff 0x1a2084 3 EeVmulasS16Qacc              "ee.vmulas.s16.qacc"               Pie      Pie      "ESP32-S3 PIE, TRM 1.8.139";
    0xffa0ff 0x1a00c4 3 EeVmulasS8Accx               "ee.vmulas.s8.accx"                Pie      Pie      "ESP32-S3 PIE, TRM 1.8.146";
    0xffa0ff 0x1a20c4 3 EeVmulasS8Qacc               "ee.vmulas.s8.qacc"                Pie      Pie      "ESP32-S3 PIE, TRM 1.8.151";
    0xffa0ff 0x0a0084 3 EeVmulasU16Accx              "ee.vmulas.u16.accx"               Pie      Pie      "ESP32-S3 PIE, TRM 1.8.158";
    0xffa0ff 0x0a2084 3 EeVmulasU16Qacc              "ee.vmulas.u16.qacc"               Pie      Pie      "ESP32-S3 PIE, TRM 1.8.163";
    0xffa0ff 0x0a00c4 3 EeVmulasU8Accx               "ee.vmulas.u8.accx"                Pie      Pie      "ESP32-S3 PIE, TRM 1.8.170";
    0xffa0ff 0x0a20c4 3 EeVmulasU8Qacc               "ee.vmulas.u8.qacc"                Pie      Pie      "ESP32-S3 PIE, TRM 1.8.175";
    0xcf7f8f 0xcd3f04 3 EeVsl32                      "ee.vsl.32"                        Pie      Pie      "ESP32-S3 PIE, TRM 1.8.186";
    0xcf7f8f 0xcd3f84 3 EeVsr32                      "ee.vsr.32"                        Pie      Pie      "ESP32-S3 PIE, TRM 1.8.191";
    0xcf0fff 0xcc0384 3 EeVunzip16                   "ee.vunzip.16"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.207";
    0xcf0fff 0xcc0394 3 EeVunzip32                   "ee.vunzip.32"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.208";
    0xcf0fff 0xcc03a4 3 EeVunzip8                    "ee.vunzip.8"                      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.209";
    0xcf0fff 0xcc03b4 3 EeVzip16                     "ee.vzip.16"                       Pie      Pie      "ESP32-S3 PIE, TRM 1.8.210";
    0xcf0fff 0xcc03c4 3 EeVzip32                     "ee.vzip.32"                       Pie      Pie      "ESP32-S3 PIE, TRM 1.8.211";
    0xcf0fff 0xcc03d4 3 EeVzip8                      "ee.vzip.8"                        Pie      Pie      "ESP32-S3 PIE, TRM 1.8.212";
    0xcf73df 0x8f0004 3 MvQr                         "mv.qr"                            Pie      Pie      "ESP32-S3 PIE, TRM 1.8.220";
    0xcf7f0f 0xcd7b04 3 EeBitrev                     "ee.bitrev"                        Pie      Pie      "ESP32-S3 PIE, TRM 1.8.2";
    0xcf7f0f 0xcd7204 3 EeSrcmbS16Qacc               "ee.srcmb.s16.qacc"                Pie      Pie      "ESP32-S3 PIE, TRM 1.8.54";
    0xcf7f0f 0xcd7a04 3 EeSrcmbS8Qacc                "ee.srcmb.s8.qacc"                 Pie      Pie      "ESP32-S3 PIE, TRM 1.8.55";
    0xcf7f0f 0xcd7304 3 EeVldbc16                    "ee.vldbc.16"                      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.94";
    0xcf7f0f 0xcd7704 3 EeVldbc32                    "ee.vldbc.32"                      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.97";
    0xcf7f0f 0xcd3b04 3 EeVldbc8                     "ee.vldbc.8"                       Pie      Pie      "ESP32-S3 PIE, TRM 1.8.100";
    0xfff00f 0x764004 3 EeClrBitGpioOut              "ee.clr_bit_gpio_out"              Pie      PieGpio  "ESP32-S3 PIE, TRM 1.8.3";
    0xcf7b0f 0xcd3304 3 EeFftVstR32Decp              "ee.fft.vst.r32.decp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.15";
    0xfff00f 0x7e4004 3 EeLdqaS16128Xp               "ee.ldqa.s16.128.xp"               Pie      Pie      "ESP32-S3 PIE, TRM 1.8.30";
    0xfff00f 0x714004 3 EeLdqaS8128Xp                "ee.ldqa.s8.128.xp"                Pie      Pie      "ESP32-S3 PIE, TRM 1.8.32";
    0xfff00f 0x7a4004 3 EeLdqaU16128Xp               "ee.ldqa.u16.128.xp"               Pie      Pie      "ESP32-S3 PIE, TRM 1.8.34";
    0xfff00f 0x704004 3 EeLdqaU8128Xp                "ee.ldqa.u8.128.xp"                Pie      Pie      "ESP32-S3 PIE, TRM 1.8.36";
    0xfff00f 0x754004 3 EeSetBitGpioOut              "ee.set_bit_gpio_out"              Pie      PieGpio  "ESP32-S3 PIE, TRM 1.8.46";
    0xfff00f 0x7e1004 3 EeSrsAccx                    "ee.srs.accx"                      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.58";
    0xfff00f 0x724004 3 EeWrMaskGpioOut              "ee.wr_mask_gpio_out"              Pie      PieGpio  "ESP32-S3 PIE, TRM 1.8.213";
    0xcf730f 0xcd3004 3 EeAndq                       "ee.andq"                          Pie      Pie      "ESP32-S3 PIE, TRM 1.8.1";
    0xcf730f 0xcd7104 3 EeMovi32A                    "ee.movi.32.a"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.42";
    0xcf730f 0xcd3204 3 EeMovi32Q                    "ee.movi.32.q"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.43";
    0xcf730f 0xcd7004 3 EeOrq                        "ee.orq"                           Pie      Pie      "ESP32-S3 PIE, TRM 1.8.45";
    0xcf0f8f 0xcc0304 3 EeSrcQ                       "ee.src.q"                         Pie      Pie      "ESP32-S3 PIE, TRM 1.8.49";
    0xcf0f8f 0xcc0704 3 EeSrcQQup                    "ee.src.q.qup"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.52";
    0xcf20ff 0x8e0064 3 EeVaddsS16                   "ee.vadds.s16"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.70";
    0xcf20ff 0x8e0074 3 EeVaddsS32                   "ee.vadds.s32"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.73";
    0xcf20ff 0x8e0084 3 EeVaddsS8                    "ee.vadds.s8"                      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.76";
    0xcf20ff 0x8e0094 3 EeVcmpEqS16                  "ee.vcmp.eq.s16"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.79";
    0xcf20ff 0x8e00a4 3 EeVcmpEqS32                  "ee.vcmp.eq.s32"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.80";
    0xcf20ff 0x8e00b4 3 EeVcmpEqS8                   "ee.vcmp.eq.s8"                    Pie      Pie      "ESP32-S3 PIE, TRM 1.8.81";
    0xcf20ff 0x8e00c4 3 EeVcmpGtS16                  "ee.vcmp.gt.s16"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.82";
    0xcf20ff 0x8e00d4 3 EeVcmpGtS32                  "ee.vcmp.gt.s32"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.83";
    0xcf20ff 0x8e00e4 3 EeVcmpGtS8                   "ee.vcmp.gt.s8"                    Pie      Pie      "ESP32-S3 PIE, TRM 1.8.84";
    0xcf20ff 0x8e00f4 3 EeVcmpLtS16                  "ee.vcmp.lt.s16"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.85";
    0xcf20ff 0x8e2004 3 EeVcmpLtS32                  "ee.vcmp.lt.s32"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.86";
    0xcf20ff 0x8e2014 3 EeVcmpLtS8                   "ee.vcmp.lt.s8"                    Pie      Pie      "ESP32-S3 PIE, TRM 1.8.87";
    0xcf20ff 0x8e2024 3 EeVmaxS16                    "ee.vmax.s16"                      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.104";
    0xcf20ff 0x8e2034 3 EeVmaxS32                    "ee.vmax.s32"                      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.107";
    0xcf20ff 0x8e2044 3 EeVmaxS8                     "ee.vmax.s8"                       Pie      Pie      "ESP32-S3 PIE, TRM 1.8.110";
    0xcf20ff 0x8e2054 3 EeVminS16                    "ee.vmin.s16"                      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.113";
    0xcf20ff 0x8e2064 3 EeVminS32                    "ee.vmin.s32"                      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.116";
    0xcf20ff 0x8e2074 3 EeVminS8                     "ee.vmin.s8"                       Pie      Pie      "ESP32-S3 PIE, TRM 1.8.119";
    0xcf20ff 0x8e2084 3 EeVmulS16                    "ee.vmul.s16"                      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.122";
    0xcf20ff 0x8e2094 3 EeVmulS8                     "ee.vmul.s8"                       Pie      Pie      "ESP32-S3 PIE, TRM 1.8.125";
    0xcf20ff 0x8e20a4 3 EeVmulU16                    "ee.vmul.u16"                      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.128";
    0xcf20ff 0x8e20b4 3 EeVmulU8                     "ee.vmul.u8"                       Pie      Pie      "ESP32-S3 PIE, TRM 1.8.131";
    0xcf20ff 0x8e20c4 3 EeVsmulasS16Qacc             "ee.vsmulas.s16.qacc"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.187";
    0xcf20ff 0x8e20d4 3 EeVsubsS16                   "ee.vsubs.s16"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.198";
    0xcf20ff 0x8e20e4 3 EeVsubsS32                   "ee.vsubs.s32"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.201";
    0xcf20ff 0x8e20f4 3 EeVsubsS8                    "ee.vsubs.s8"                      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.204";
    0xcf730f 0xcd3104 3 EeXorq                       "ee.xorq"                          Pie      Pie      "ESP32-S3 PIE, TRM 1.8.214";
    0xcf0f0f 0xcc0604 3 EeSlci2q                     "ee.slci.2q"                       Pie      Pie      "ESP32-S3 PIE, TRM 1.8.47";
    0xcf0f0f 0xcc0a04 3 EeSrci2q                     "ee.srci.2q"                       Pie      Pie      "ESP32-S3 PIE, TRM 1.8.53";
    0xcf0f0f 0xcc0e04 3 EeSrcq128StIncp              "ee.srcq.128.st.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.56";
    0xcf0f0f 0xcc0204 3 EeVldhbc16Incp               "ee.vldhbc.16.incp"                Pie      Pie      "ESP32-S3 PIE, TRM 1.8.103";
    0xcf20ef 0x8e0044 3 EeVsmulasS8Qacc              "ee.vsmulas.s8.qacc"               Pie      Pie      "ESP32-S3 PIE, TRM 1.8.189";
    0xcf20cf 0x8e0004 3 EeCmulS16                    "ee.cmul.s16"                      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.4";
    0xcf700f 0x8d0004 3 EeLd128UsarXp                "ee.ld.128.usar.xp"                Pie      Pie      "ESP32-S3 PIE, TRM 1.8.18";
    0xcf700f 0x8d2004 3 EeVld128Xp                   "ee.vld.128.xp"                    Pie      Pie      "ESP32-S3 PIE, TRM 1.8.89";
    0xcf700f 0x8d6004 3 EeVldH64Xp                   "ee.vld.h.64.xp"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.91";
    0xcf700f 0x8d3004 3 EeVldL64Xp                   "ee.vld.l.64.xp"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.93";
    0xcf700f 0x8d4004 3 EeVldbc16Xp                  "ee.vldbc.16.xp"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.96";
    0xcf700f 0x8d1004 3 EeVldbc32Xp                  "ee.vldbc.32.xp"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.99";
    0xcf700f 0x8d5004 3 EeVldbc8Xp                   "ee.vldbc.8.xp"                    Pie      Pie      "ESP32-S3 PIE, TRM 1.8.102";
    0xcf700f 0xcd1004 3 EeVreluS16                   "ee.vrelu.s16"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.184";
    0xcf700f 0xcd5004 3 EeVreluS8                    "ee.vrelu.s8"                      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.185";
    0xcf700f 0x8d7004 3 EeVst128Xp                   "ee.vst.128.xp"                    Pie      Pie      "ESP32-S3 PIE, TRM 1.8.193";
    0xcf700f 0xcd0004 3 EeVstH64Xp                   "ee.vst.h.64.xp"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.195";
    0xcf700f 0xcd4004 3 EeVstL64Xp                   "ee.vst.l.64.xp"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.197";
    0xcf700f 0xcd2004 3 LdQr                         "ld.qr"                            Pie      Pie      "ESP32-S3 PIE, TRM 1.8.218";
    0xcf700f 0xcd6004 3 StQr                         "st.qr"                            Pie      Pie      "ESP32-S3 PIE, TRM 1.8.219";
    0xbf800f 0x0e0004 3 EeLdAccxIp                   "ee.ld.accx.ip"                    Pie      Pie      "ESP32-S3 PIE, TRM 1.8.19";
    0xbf800f 0x1e0004 3 EeLdQaccHH32Ip               "ee.ld.qacc_h.h.32.ip"             Pie      Pie      "ESP32-S3 PIE, TRM 1.8.20";
    0xbf800f 0x060004 3 EeLdQaccHL128Ip              "ee.ld.qacc_h.l.128.ip"            Pie      Pie      "ESP32-S3 PIE, TRM 1.8.21";
    0xbf800f 0x160004 3 EeLdQaccLH32Ip               "ee.ld.qacc_l.h.32.ip"             Pie      Pie      "ESP32-S3 PIE, TRM 1.8.22";
    0xbf800f 0x000004 3 EeLdQaccLL128Ip              "ee.ld.qacc_l.l.128.ip"            Pie      Pie      "ESP32-S3 PIE, TRM 1.8.23";
    0xbf800f 0x100004 3 EeLdUaStateIp                "ee.ld.ua_state.ip"                Pie      Pie      "ESP32-S3 PIE, TRM 1.8.24";
    0xbf800f 0x010004 3 EeLdqaS16128Ip               "ee.ldqa.s16.128.ip"               Pie      Pie      "ESP32-S3 PIE, TRM 1.8.29";
    0xbf800f 0x110004 3 EeLdqaS8128Ip                "ee.ldqa.s8.128.ip"                Pie      Pie      "ESP32-S3 PIE, TRM 1.8.31";
    0xbf800f 0x050004 3 EeLdqaU16128Ip               "ee.ldqa.u16.128.ip"               Pie      Pie      "ESP32-S3 PIE, TRM 1.8.33";
    0xbf800f 0x150004 3 EeLdqaU8128Ip                "ee.ldqa.u8.128.ip"                Pie      Pie      "ESP32-S3 PIE, TRM 1.8.35";
    0xbf800f 0x020004 3 EeStAccxIp                   "ee.st.accx.ip"                    Pie      Pie      "ESP32-S3 PIE, TRM 1.8.59";
    0xbf800f 0x120004 3 EeStQaccHH32Ip               "ee.st.qacc_h.h.32.ip"             Pie      Pie      "ESP32-S3 PIE, TRM 1.8.60";
    0xbf800f 0x0d0004 3 EeStQaccHL128Ip              "ee.st.qacc_h.l.128.ip"            Pie      Pie      "ESP32-S3 PIE, TRM 1.8.61";
    0xbf800f 0x1d0004 3 EeStQaccLH32Ip               "ee.st.qacc_l.h.32.ip"             Pie      Pie      "ESP32-S3 PIE, TRM 1.8.62";
    0xbf800f 0x0c0004 3 EeStQaccLL128Ip              "ee.st.qacc_l.l.128.ip"            Pie      Pie      "ESP32-S3 PIE, TRM 1.8.63";
    0xbf800f 0x1c0004 3 EeStUaStateIp                "ee.st.ua_state.ip"                Pie      Pie      "ESP32-S3 PIE, TRM 1.8.64";
    0xcf020f 0xcc0004 3 EeFftR2bfS16                 "ee.fft.r2bf.s16"                  Pie      Pie      "ESP32-S3 PIE, TRM 1.8.13";
    0xef000f 0x870004 3 EeVmulasS16QaccLdbcIncp      "ee.vmulas.s16.qacc.ldbc.incp"     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.144";
    0xef000f 0xa70004 3 EeVmulasS8QaccLdbcIncp       "ee.vmulas.s8.qacc.ldbc.incp"      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.156";
    0xef000f 0xc70004 3 EeVmulasU16QaccLdbcIncp      "ee.vmulas.u16.qacc.ldbc.incp"     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.168";
    0xef000f 0xe70004 3 EeVmulasU8QaccLdbcIncp       "ee.vmulas.u8.qacc.ldbc.incp"      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.180";
    0xcf200f 0x8c0004 3 EeVpreluS16                  "ee.vprelu.s16"                    Pie      Pie      "ESP32-S3 PIE, TRM 1.8.182";
    0xcf200f 0x8c2004 3 EeVpreluS8                   "ee.vprelu.s8"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.183";
    0xcf000f 0x860004 3 EeSlcxxp2q                   "ee.slcxxp.2q"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.48";
    0xcf000f 0xc60004 3 EeSrcxxp2q                   "ee.srcxxp.2q"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.57";
    0xcf000f 0x850004 3 EeVldbc16Ip                  "ee.vldbc.16.ip"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.95";
    0xcf000f 0xc50004 3 EeVldbc8Ip                   "ee.vldbc.8.ip"                    Pie      Pie      "ESP32-S3 PIE, TRM 1.8.101";
    0x8f000f 0x810004 3 EeLd128UsarIp                "ee.ld.128.usar.ip"                Pie      Pie      "ESP32-S3 PIE, TRM 1.8.17";
    0x8f000f 0x830004 3 EeVld128Ip                   "ee.vld.128.ip"                    Pie      Pie      "ESP32-S3 PIE, TRM 1.8.88";
    0x8f000f 0x880004 3 EeVldH64Ip                   "ee.vld.h.64.ip"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.90";
    0x8f000f 0x890004 3 EeVldL64Ip                   "ee.vld.l.64.ip"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.92";
    0x8f000f 0x820004 3 EeVldbc32Ip                  "ee.vldbc.32.ip"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.98";
    0x8f000f 0x8a0004 3 EeVst128Ip                   "ee.vst.128.ip"                    Pie      Pie      "ESP32-S3 PIE, TRM 1.8.192";
    0x8f000f 0x8b0004 3 EeVstH64Ip                   "ee.vst.h.64.ip"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.194";
    0x8f000f 0x840004 3 EeVstL64Ip                   "ee.vst.l.64.ip"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.196";
    0xfc000f 0x080004 3 MulaDdLdinc "mula.dd.*.ldinc" MacDdLd Mac16 "multiply-accumulate two MAC16 registers, load with increment";
    0xfc000f 0x180004 3 MulaDdLddec "mula.dd.*.lddec" MacDdLd Mac16 "multiply-accumulate two MAC16 registers, load with decrement";
    0xfc000f 0x240004 3 MulDd    "mul.dd.*"  MacDd   Mac16      "multiply two MAC16 registers";
    0xfc000f 0x280004 3 MulaDd   "mula.dd.*" MacDd   Mac16      "multiply-accumulate two MAC16 registers";
    0xfc000f 0x2c0004 3 MulsDd   "muls.dd.*" MacDd   Mac16      "multiply-subtract two MAC16 registers";
    0xfc000f 0x340004 3 MulAd    "mul.ad.*"  MacAd   Mac16      "multiply an address and a MAC16 register";
    0xfc000f 0x380004 3 MulaAd   "mula.ad.*" MacAd   Mac16      "multiply-accumulate an address and a MAC16 register";
    0xfc000f 0x3c0004 3 MulsAd   "muls.ad.*" MacAd   Mac16      "multiply-subtract an address and a MAC16 register";
    0xfc000f 0x480004 3 MulaDaLdinc "mula.da.*.ldinc" MacDaLd Mac16 "multiply-accumulate a MAC16 and an address register, load with increment";
    0xfc000f 0x580004 3 MulaDaLddec "mula.da.*.lddec" MacDaLd Mac16 "multiply-accumulate a MAC16 and an address register, load with decrement";
    0xfc000f 0x640004 3 MulDa    "mul.da.*"  MacDa   Mac16      "multiply a MAC16 and an address register";
    0xfc000f 0x680004 3 MulaDa   "mula.da.*" MacDa   Mac16      "multiply-accumulate a MAC16 and an address register";
    0xfc000f 0x6c0004 3 MulsDa   "muls.da.*" MacDa   Mac16      "multiply-subtract a MAC16 and an address register";
    0xfc000f 0x700004 3 UmulAa   "umul.aa.*" MacAa   Mac16      "multiply two address registers, unsigned";
    0xfc000f 0x740004 3 MulAa    "mul.aa.*"  MacAa   Mac16      "multiply two address registers";
    0xfc000f 0x780004 3 MulaAa   "mula.aa.*" MacAa   Mac16      "multiply-accumulate two address registers";
    0xfc000f 0x7c0004 3 MulsAa   "muls.aa.*" MacAa   Mac16      "multiply-subtract two address registers";
    0xff00ff 0x800004 3 Ldinc    "ldinc"    MacLd    Mac16      "load a MAC16 register with increment";
    0xff00ff 0x900004 3 Lddec    "lddec"    MacLd    Mac16      "load a MAC16 register with decrement";

    // -- CALLN, SI, BZ, BI0, BI1, B1 (Tables 7-232 to 7-237) ---------------
    0x00003f 0x000005 3 Call0    "call0"    Call     Core       "call, no rotation";
    0x00003f 0x000015 3 Call4    "call4"    Call     Windowed   "call, rotating by four";
    0x00003f 0x000025 3 Call8    "call8"    Call     Windowed   "call, rotating by eight";
    0x00003f 0x000035 3 Call12   "call12"   Call     Windowed   "call, rotating by twelve";
    0x00003f 0x000006 3 J        "j"        Jump     Core       "jump";
    0x0000ff 0x000016 3 Beqz     "beqz"     BranchZ  Core       "branch if zero";
    0x0000ff 0x000056 3 Bnez     "bnez"     BranchZ  Core       "branch if not zero";
    0x0000ff 0x000096 3 Bltz     "bltz"     BranchZ  Core       "branch if negative";
    0x0000ff 0x0000d6 3 Bgez     "bgez"     BranchZ  Core       "branch if not negative";
    0x0000ff 0x000026 3 Beqi     "beqi"     BranchImm Core      "branch if equal to a constant";
    0x0000ff 0x000066 3 Bnei     "bnei"     BranchImm Core      "branch if not equal to a constant";
    0x0000ff 0x0000a6 3 Blti     "blti"     BranchImm Core      "branch if less than a constant";
    0x0000ff 0x0000e6 3 Bgei     "bgei"     BranchImm Core      "branch if greater than or equal to a constant";
    0x0000ff 0x000036 3 Entry    "entry"    Entry    Windowed   "rotate the window and allocate a stack frame";
    0x00f0ff 0x000076 3 Bf       "bf"       BranchBool Boolean  "branch if a boolean is false";
    0x00f0ff 0x001076 3 Bt       "bt"       BranchBool Boolean  "branch if a boolean is true";
    0x00f0ff 0x008076 3 Loop     "loop"     Loop     Loop       "set up a zero-overhead loop";
    0x00f0ff 0x009076 3 Loopnez  "loopnez"  Loop     Loop       "set up a zero-overhead loop, skipped if the count is zero";
    0x00f0ff 0x00a076 3 Loopgtz  "loopgtz"  Loop     Loop       "set up a zero-overhead loop, skipped if the count is not positive";
    0x0000ff 0x0000b6 3 Bltui    "bltui"    BranchImmU Core     "branch if unsigned less than a constant";
    0x0000ff 0x0000f6 3 Bgeui    "bgeui"    BranchImmU Core     "branch if unsigned greater than or equal to a constant";

    // -- B (Table 7-238) ---------------------------------------------------
    0x00f00f 0x000007 3 Bnone    "bnone"    BranchRr Core       "branch if no masked bit is set";
    0x00f00f 0x001007 3 Beq      "beq"      BranchRr Core       "branch if equal";
    0x00f00f 0x002007 3 Blt      "blt"      BranchRr Core       "branch if less than";
    0x00f00f 0x003007 3 Bltu     "bltu"     BranchRr Core       "branch if unsigned less than";
    0x00f00f 0x004007 3 Ball     "ball"     BranchRr Core       "branch if every masked bit is set";
    0x00f00f 0x005007 3 Bbc      "bbc"      BranchRr Core       "branch if a register-numbered bit is clear";
    0x00e00f 0x006007 3 Bbci     "bbci"     BranchBit Core      "branch if an immediate-numbered bit is clear";
    0x00f00f 0x008007 3 Bany     "bany"     BranchRr Core       "branch if any masked bit is set";
    0x00f00f 0x009007 3 Bne      "bne"      BranchRr Core       "branch if not equal";
    0x00f00f 0x00a007 3 Bge      "bge"      BranchRr Core       "branch if greater than or equal";
    0x00f00f 0x00b007 3 Bgeu     "bgeu"     BranchRr Core       "branch if unsigned greater than or equal";
    0x00f00f 0x00c007 3 Bnall    "bnall"    BranchRr Core       "branch if some masked bit is clear";
    0x00f00f 0x00d007 3 Bbs      "bbs"      BranchRr Core       "branch if a register-numbered bit is set";
    0x00e00f 0x00e007 3 Bbsi     "bbsi"     BranchBit Core      "branch if an immediate-numbered bit is set";

    // -- The narrow instructions (Tables 7-192, 7-239 to 7-241) ------------
    0x00000f 0x000008 2 L32iN    "l32i.n"   NarrowMem  Density  "load a word, narrow";
    0x00000f 0x000009 2 S32iN    "s32i.n"   NarrowMem  Density  "store a word, narrow";
    0x00000f 0x00000a 2 AddN     "add.n"    Rrr        Density  "add, narrow";
    0x00000f 0x00000b 2 AddiN    "addi.n"   NarrowAddi Density  "add an immediate, narrow";
    0x00008f 0x00000c 2 MoviN    "movi.n"   NarrowMovi Density  "move an immediate, narrow";
    0x0000cf 0x00008c 2 BeqzN    "beqz.n"   NarrowBranch Density "branch forward if zero, narrow";
    0x0000cf 0x0000cc 2 BnezN    "bnez.n"   NarrowBranch Density "branch forward if not zero, narrow";
    0x00f00f 0x00000d 2 MovN     "mov.n"    Ts         Density  "move, narrow";
    0x00ffff 0x00f00d 2 RetN     "ret.n"    None       Density  "return from a CALL0 subroutine, narrow";
    0x00ffff 0x00f01d 2 RetwN    "retw.n"   None       DensityWindowed "windowed return, narrow";
    0x00f0ff 0x00f02d 2 BreakN   "break.n"  NarrowBreak DensityDebug "raise a debug exception, narrow";
    0x00ffff 0x00f03d 2 NopN     "nop.n"    None       Density  "no operation, narrow";
    0x00ffff 0x00f06d 2 IllN     "ill.n"    None       Density  "illegal instruction, narrow";
    // ESP32-S3 PIE, 32 bits wide: op0 is 111x, the low bit a register field.
    0xff082f0e 0xe808040e 4 EeFftR2bfS16StIncp           "ee.fft.r2bf.s16.st.incp"          Pie      Pie      "ESP32-S3 PIE, TRM 1.8.14";
    0xfe700f0e 0xe0700d0e 4 EeLdxq32                     "ee.ldxq.32"                       Pie      Pie      "ESP32-S3 PIE, TRM 1.8.37";
    0xfe070f0e 0xe600000e 4 EeStxq32                     "ee.stxq.32"                       Pie      Pie      "ESP32-S3 PIE, TRM 1.8.69";
    0xfc700f0e 0xe0200d0e 4 EeVaddsS16LdIncp             "ee.vadds.s16.ld.incp"             Pie      Pie      "ESP32-S3 PIE, TRM 1.8.71";
    0xff080f0e 0xe408000e 4 EeVaddsS16StIncp             "ee.vadds.s16.st.incp"             Pie      Pie      "ESP32-S3 PIE, TRM 1.8.72";
    0xfc700f0e 0xe0300d0e 4 EeVaddsS32LdIncp             "ee.vadds.s32.ld.incp"             Pie      Pie      "ESP32-S3 PIE, TRM 1.8.74";
    0xff080f0e 0xe408010e 4 EeVaddsS32StIncp             "ee.vadds.s32.st.incp"             Pie      Pie      "ESP32-S3 PIE, TRM 1.8.75";
    0xfc700f0e 0xe0100c0e 4 EeVaddsS8LdIncp              "ee.vadds.s8.ld.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.77";
    0xff080f0e 0xe408020e 4 EeVaddsS8StIncp              "ee.vadds.s8.st.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.78";
    0xfc700f0e 0xe0100d0e 4 EeVmaxS16LdIncp              "ee.vmax.s16.ld.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.105";
    0xff080f0e 0xe408030e 4 EeVmaxS16StIncp              "ee.vmax.s16.st.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.106";
    0xfc700f0e 0xe0100e0e 4 EeVmaxS32LdIncp              "ee.vmax.s32.ld.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.108";
    0xff080f0e 0xe500000e 4 EeVmaxS32StIncp              "ee.vmax.s32.st.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.109";
    0xfc700f0e 0xe0100f0e 4 EeVmaxS8LdIncp               "ee.vmax.s8.ld.incp"               Pie      Pie      "ESP32-S3 PIE, TRM 1.8.111";
    0xff080f0e 0xe508000e 4 EeVmaxS8StIncp               "ee.vmax.s8.st.incp"               Pie      Pie      "ESP32-S3 PIE, TRM 1.8.112";
    0xfc700f0e 0xe0200e0e 4 EeVminS16LdIncp              "ee.vmin.s16.ld.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.114";
    0xff080f0e 0xe500010e 4 EeVminS16StIncp              "ee.vmin.s16.st.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.115";
    0xfc700f0e 0xe0300e0e 4 EeVminS32LdIncp              "ee.vmin.s32.ld.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.117";
    0xff080f0e 0xe508010e 4 EeVminS32StIncp              "ee.vmin.s32.st.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.118";
    0xfc700f0e 0xe0200f0e 4 EeVminS8LdIncp               "ee.vmin.s8.ld.incp"               Pie      Pie      "ESP32-S3 PIE, TRM 1.8.120";
    0xff080f0e 0xe500020e 4 EeVminS8StIncp               "ee.vmin.s8.st.incp"               Pie      Pie      "ESP32-S3 PIE, TRM 1.8.121";
    0xfc700f0e 0xe0300f0e 4 EeVmulS16LdIncp              "ee.vmul.s16.ld.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.123";
    0xff080f0e 0xe508020e 4 EeVmulS16StIncp              "ee.vmul.s16.st.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.124";
    0xfc700f0e 0xe0400c0e 4 EeVmulS8LdIncp               "ee.vmul.s8.ld.incp"               Pie      Pie      "ESP32-S3 PIE, TRM 1.8.126";
    0xff080f0e 0xe500030e 4 EeVmulS8StIncp               "ee.vmul.s8.st.incp"               Pie      Pie      "ESP32-S3 PIE, TRM 1.8.127";
    0xfc700f0e 0xe0500c0e 4 EeVmulU16LdIncp              "ee.vmul.u16.ld.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.129";
    0xff080f0e 0xe508030e 4 EeVmulU16StIncp              "ee.vmul.u16.st.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.130";
    0xfc700f0e 0xe0600c0e 4 EeVmulU8LdIncp               "ee.vmul.u8.ld.incp"               Pie      Pie      "ESP32-S3 PIE, TRM 1.8.132";
    0xff080f0e 0xe808000e 4 EeVmulU8StIncp               "ee.vmul.u8.st.incp"               Pie      Pie      "ESP32-S3 PIE, TRM 1.8.133";
    0xfc700f0e 0xe0700c0e 4 EeVsmulasS16QaccLdIncp       "ee.vsmulas.s16.qacc.ld.incp"      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.188";
    0xfc700f0e 0xe0400d0e 4 EeVsubsS16LdIncp             "ee.vsubs.s16.ld.incp"             Pie      Pie      "ESP32-S3 PIE, TRM 1.8.199";
    0xff080f0e 0xe808010e 4 EeVsubsS16StIncp             "ee.vsubs.s16.st.incp"             Pie      Pie      "ESP32-S3 PIE, TRM 1.8.200";
    0xfc700f0e 0xe0500d0e 4 EeVsubsS32LdIncp             "ee.vsubs.s32.ld.incp"             Pie      Pie      "ESP32-S3 PIE, TRM 1.8.202";
    0xff080f0e 0xe808020e 4 EeVsubsS32StIncp             "ee.vsubs.s32.st.incp"             Pie      Pie      "ESP32-S3 PIE, TRM 1.8.203";
    0xfc700f0e 0xe0600d0e 4 EeVsubsS8LdIncp              "ee.vsubs.s8.ld.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.205";
    0xff080f0e 0xe808030e 4 EeVsubsS8StIncp              "ee.vsubs.s8.st.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.206";
    0xff88300e 0xe800000e 4 EeSrcQLdXp                   "ee.src.q.ld.xp"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.51";
    0xfc77000e 0xf010000e 4 EeVmulasS16AccxLdXp          "ee.vmulas.s16.accx.ld.xp"         Pie      Pie      "ESP32-S3 PIE, TRM 1.8.137";
    0xfc77000e 0xf011000e 4 EeVmulasS16QaccLdXp          "ee.vmulas.s16.qacc.ld.xp"         Pie      Pie      "ESP32-S3 PIE, TRM 1.8.142";
    0xfc77000e 0xf012000e 4 EeVmulasS8AccxLdXp           "ee.vmulas.s8.accx.ld.xp"          Pie      Pie      "ESP32-S3 PIE, TRM 1.8.149";
    0xfc77000e 0xf013000e 4 EeVmulasS8QaccLdXp           "ee.vmulas.s8.qacc.ld.xp"          Pie      Pie      "ESP32-S3 PIE, TRM 1.8.154";
    0xfc77000e 0xf014000e 4 EeVmulasU16AccxLdXp          "ee.vmulas.u16.accx.ld.xp"         Pie      Pie      "ESP32-S3 PIE, TRM 1.8.161";
    0xfc77000e 0xf015000e 4 EeVmulasU16QaccLdXp          "ee.vmulas.u16.qacc.ld.xp"         Pie      Pie      "ESP32-S3 PIE, TRM 1.8.166";
    0xfc77000e 0xf016000e 4 EeVmulasU8AccxLdXp           "ee.vmulas.u8.accx.ld.xp"          Pie      Pie      "ESP32-S3 PIE, TRM 1.8.173";
    0xfc77000e 0xf017000e 4 EeVmulasU8QaccLdXp           "ee.vmulas.u8.qacc.ld.xp"          Pie      Pie      "ESP32-S3 PIE, TRM 1.8.178";
    0xfc600f0e 0xe0200c0e 4 EeVsmulasS8QaccLdIncp        "ee.vsmulas.s8.qacc.ld.incp"       Pie      Pie      "ESP32-S3 PIE, TRM 1.8.190";
    0xfc700c0e 0xe0000c0e 4 EeCmulS16LdIncp              "ee.cmul.s16.ld.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.5";
    0xff080c0e 0xe400000e 4 EeCmulS16StIncp              "ee.cmul.s16.st.incp"              Pie      Pie      "ESP32-S3 PIE, TRM 1.8.6";
    0xf077000e 0xf000000e 4 EeVmulasS16AccxLdIp          "ee.vmulas.s16.accx.ld.ip"         Pie      Pie      "ESP32-S3 PIE, TRM 1.8.135";
    0xf077000e 0xf001000e 4 EeVmulasS16QaccLdIp          "ee.vmulas.s16.qacc.ld.ip"         Pie      Pie      "ESP32-S3 PIE, TRM 1.8.140";
    0xfc000f0e 0xe000080e 4 EeVmulasS16QaccLdbcIncpQup   "ee.vmulas.s16.qacc.ldbc.incp.qup" Pie      Pie      "ESP32-S3 PIE, TRM 1.8.145";
    0xf077000e 0xf002000e 4 EeVmulasS8AccxLdIp           "ee.vmulas.s8.accx.ld.ip"          Pie      Pie      "ESP32-S3 PIE, TRM 1.8.147";
    0xf077000e 0xf003000e 4 EeVmulasS8QaccLdIp           "ee.vmulas.s8.qacc.ld.ip"          Pie      Pie      "ESP32-S3 PIE, TRM 1.8.152";
    0xfc000f0e 0xe000090e 4 EeVmulasS8QaccLdbcIncpQup    "ee.vmulas.s8.qacc.ldbc.incp.qup"  Pie      Pie      "ESP32-S3 PIE, TRM 1.8.157";
    0xf077000e 0xf004000e 4 EeVmulasU16AccxLdIp          "ee.vmulas.u16.accx.ld.ip"         Pie      Pie      "ESP32-S3 PIE, TRM 1.8.159";
    0xf077000e 0xf005000e 4 EeVmulasU16QaccLdIp          "ee.vmulas.u16.qacc.ld.ip"         Pie      Pie      "ESP32-S3 PIE, TRM 1.8.164";
    0xfc000f0e 0xe0000a0e 4 EeVmulasU16QaccLdbcIncpQup   "ee.vmulas.u16.qacc.ldbc.incp.qup" Pie      Pie      "ESP32-S3 PIE, TRM 1.8.169";
    0xf077000e 0xf006000e 4 EeVmulasU8AccxLdIp           "ee.vmulas.u8.accx.ld.ip"          Pie      Pie      "ESP32-S3 PIE, TRM 1.8.171";
    0xf077000e 0xf007000e 4 EeVmulasU8QaccLdIp           "ee.vmulas.u8.qacc.ld.ip"          Pie      Pie      "ESP32-S3 PIE, TRM 1.8.176";
    0xfc000f0e 0xe0000b0e 4 EeVmulasU8QaccLdbcIncpQup    "ee.vmulas.u8.qacc.ldbc.incp.qup"  Pie      Pie      "ESP32-S3 PIE, TRM 1.8.181";
    0xfc000e0e 0xe000040e 4 EeLdf64Ip                    "ee.ldf.64.ip"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.27";
    0xfc000e0e 0xe000060e 4 EeStf64Ip                    "ee.stf.64.ip"                     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.67";
    0xfc000c0e 0xe000000e 4 EeSrcQLdIp                   "ee.src.q.ld.ip"                   Pie      Pie      "ESP32-S3 PIE, TRM 1.8.50";
    0xfc00000e 0xd000000e 4 EeFftAmsS16LdIncp            "ee.fft.ams.s16.ld.incp"           Pie      Pie      "ESP32-S3 PIE, TRM 1.8.7";
    0xfc00000e 0xd400000e 4 EeFftAmsS16LdIncpUaup        "ee.fft.ams.s16.ld.incp.uaup"      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.8";
    0xfc00000e 0xd800000e 4 EeFftAmsS16LdR32Decp         "ee.fft.ams.s16.ld.r32.decp"       Pie      Pie      "ESP32-S3 PIE, TRM 1.8.9";
    0xfc00000e 0xdc00000e 4 EeFftCmulS16LdXp             "ee.fft.cmul.s16.ld.xp"            Pie      Pie      "ESP32-S3 PIE, TRM 1.8.11";
    0xfc00000e 0xb000000e 4 EeVmulasS16AccxLdXpQup       "ee.vmulas.s16.accx.ld.xp.qup"     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.138";
    0xfc00000e 0xb400000e 4 EeVmulasS16QaccLdXpQup       "ee.vmulas.s16.qacc.ld.xp.qup"     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.143";
    0xfc00000e 0xb800000e 4 EeVmulasS8AccxLdXpQup        "ee.vmulas.s8.accx.ld.xp.qup"      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.150";
    0xfc00000e 0xbc00000e 4 EeVmulasS8QaccLdXpQup        "ee.vmulas.s8.qacc.ld.xp.qup"      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.155";
    0xfc00000e 0xc000000e 4 EeVmulasU16AccxLdXpQup       "ee.vmulas.u16.accx.ld.xp.qup"     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.162";
    0xfc00000e 0xc400000e 4 EeVmulasU16QaccLdXpQup       "ee.vmulas.u16.qacc.ld.xp.qup"     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.167";
    0xfc00000e 0xc800000e 4 EeVmulasU8AccxLdXpQup        "ee.vmulas.u8.accx.ld.xp.qup"      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.174";
    0xfc00000e 0xcc00000e 4 EeVmulasU8QaccLdXpQup        "ee.vmulas.u8.qacc.ld.xp.qup"      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.179";
    0xf800000e 0xa000000e 4 EeFftAmsS16StIncp            "ee.fft.ams.s16.st.incp"           Pie      Pie      "ESP32-S3 PIE, TRM 1.8.10";
    0xf800000e 0xa800000e 4 EeFftCmulS16StXp             "ee.fft.cmul.s16.st.xp"            Pie      Pie      "ESP32-S3 PIE, TRM 1.8.12";
    0xf800000e 0x8000000e 4 EeLdf128Ip                   "ee.ldf.128.ip"                    Pie      Pie      "ESP32-S3 PIE, TRM 1.8.25";
    0xf800000e 0x8800000e 4 EeLdf128Xp                   "ee.ldf.128.xp"                    Pie      Pie      "ESP32-S3 PIE, TRM 1.8.26";
    0xf800000e 0x9000000e 4 EeStf128Ip                   "ee.stf.128.ip"                    Pie      Pie      "ESP32-S3 PIE, TRM 1.8.65";
    0xf800000e 0x9800000e 4 EeStf128Xp                   "ee.stf.128.xp"                    Pie      Pie      "ESP32-S3 PIE, TRM 1.8.66";
    0xf000000e 0x0000000e 4 EeVmulasS16AccxLdIpQup       "ee.vmulas.s16.accx.ld.ip.qup"     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.136";
    0xf000000e 0x1000000e 4 EeVmulasS16QaccLdIpQup       "ee.vmulas.s16.qacc.ld.ip.qup"     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.141";
    0xf000000e 0x2000000e 4 EeVmulasS8AccxLdIpQup        "ee.vmulas.s8.accx.ld.ip.qup"      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.148";
    0xf000000e 0x3000000e 4 EeVmulasS8QaccLdIpQup        "ee.vmulas.s8.qacc.ld.ip.qup"      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.153";
    0xf000000e 0x4000000e 4 EeVmulasU16AccxLdIpQup       "ee.vmulas.u16.accx.ld.ip.qup"     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.160";
    0xf000000e 0x5000000e 4 EeVmulasU16QaccLdIpQup       "ee.vmulas.u16.qacc.ld.ip.qup"     Pie      Pie      "ESP32-S3 PIE, TRM 1.8.165";
    0xf000000e 0x6000000e 4 EeVmulasU8AccxLdIpQup        "ee.vmulas.u8.accx.ld.ip.qup"      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.172";
    0xf000000e 0x7000000e 4 EeVmulasU8QaccLdIpQup        "ee.vmulas.u8.qacc.ld.ip.qup"      Pie      Pie      "ESP32-S3 PIE, TRM 1.8.177";
}

/// Where each `op0`'s rows start and end in [`TABLE`].
///
/// Built from `TABLE` by a `const fn`, so it cannot disagree with the table it
/// indexes. The rows of one `op0` are contiguous, which the build asserts.
#[doc(hidden)]
pub static INDEX: [(u16, u16); 16] = build_index(TABLE);

/// Compute [`INDEX`] at compile time.
const fn build_index(table: &[Insn]) -> [(u16, u16); 16] {
    let mut index = [(0u16, 0u16); 16];
    let mut op0 = 0usize;
    while op0 < 16 {
        let mut first = 0u16;
        let mut last = 0u16;
        let mut found = false;
        let mut i = 0usize;
        while i < table.len() {
            if (op0 as u32 & table[i].mask & 0xf) == table[i].bits & 0xf {
                if !found {
                    first = i as u16;
                    found = true;
                }
                last = i as u16 + 1;
            }
            i += 1;
        }
        index[op0] = if found { (first, last) } else { (0, 0) };
        op0 += 1;
    }
    index
}

/// The length in bytes of the instruction whose first byte is `byte0`.
///
/// `op0` 8 to 13 is a narrow instruction when the Code Density Option is
/// configured; 14 and 15 are reserved in the 2010 opcode map and are where
/// wider (FLIX/TIE) instructions live on parts that have them — this core
/// decodes none, and reports them as three bytes so a listing stays aligned
/// with what an LX6 does (raise `IllegalInstructionCause`).
#[inline]
#[must_use]
pub const fn length(byte0: u8, density: bool) -> u8 {
    length_with(byte0, density, false)
}

/// [`length`], on a core that also has the ESP32-S3's PIE, whose wide
/// instructions are four bytes with `op0` 14 or 15 (TRM v1.8 §1.8: every
/// 32-bit PIE encoding ends `111x`).
#[inline]
#[must_use]
pub const fn length_with(byte0: u8, density: bool, pie: bool) -> u8 {
    let op0 = byte0 & 0xf;
    if pie && op0 >= 14 {
        return 4;
    }
    if density && op0 >= 8 && op0 <= 13 {
        2
    } else {
        3
    }
}

/// Decode an instruction word, or `None` if nothing in the table matches.
///
/// `word` holds the instruction's bytes little-endian, in its low 16 or 24
/// bits. Requirements are **not** checked here: the caller knows the
/// configuration, which is why [`Insn::req`] comes back rather than being
/// consumed.
#[must_use]
pub fn decode(word: u32) -> Option<&'static Insn> {
    let (first, last) = INDEX[(word & 0xf) as usize];
    let mut i = first as usize;
    while i < last as usize {
        let insn = &TABLE[i];
        if word & insn.mask == insn.bits {
            return Some(insn);
        }
        i += 1;
    }
    None
}

// ---------------------------------------------------------------------------
// Field extraction (§7.1, little-endian numbering)
// ---------------------------------------------------------------------------

/// The `t` field, bits 7..4.
#[inline]
#[must_use]
pub const fn t(w: u32) -> u32 {
    (w >> 4) & 0xf
}

/// The `s` field, bits 11..8.
#[inline]
#[must_use]
pub const fn s(w: u32) -> u32 {
    (w >> 8) & 0xf
}

/// The `r` field, bits 15..12.
#[inline]
#[must_use]
pub const fn r(w: u32) -> u32 {
    (w >> 12) & 0xf
}

/// The `op1` field, bits 19..16.
#[inline]
#[must_use]
pub const fn op1(w: u32) -> u32 {
    (w >> 16) & 0xf
}

/// The `op2` field, bits 23..20.
#[inline]
#[must_use]
pub const fn op2(w: u32) -> u32 {
    (w >> 20) & 0xf
}

/// The eight-bit immediate of the RRI8 and BRI8 formats, bits 23..16.
#[inline]
#[must_use]
pub const fn imm8(w: u32) -> u32 {
    (w >> 16) & 0xff
}

/// The special-register number of the RSR format, bits 15..8.
#[inline]
#[must_use]
pub const fn sr(w: u32) -> u32 {
    (w >> 8) & 0xff
}

/// The user-register number `RUR` reads: `s` and `t`, bits 11..4.
#[inline]
#[must_use]
pub const fn ur_read(w: u32) -> u32 {
    (w >> 4) & 0xff
}

/// Sign-extend the low `bits` of `v`.
#[inline]
#[must_use]
pub const fn sext(v: u32, bits: u32) -> u32 {
    (((v << (32 - bits)) as i32) >> (32 - bits)) as u32
}

/// `B4CONST`, the signed branch-immediate table (§2.2 and `BEQI`).
pub const B4CONST: [u32; 16] = [
    0xffff_ffff,
    1,
    2,
    3,
    4,
    5,
    6,
    7,
    8,
    10,
    12,
    16,
    32,
    64,
    128,
    256,
];

/// `B4CONSTU`, the unsigned branch-immediate table (`BLTUI`, `BGEUI`).
pub const B4CONSTU: [u32; 16] = [
    32768, 65536, 2, 3, 4, 5, 6, 7, 8, 10, 12, 16, 32, 64, 128, 256,
];

/// The PC-relative target of a BRI8 branch: `pc + 4 + sext(imm8)`.
#[inline]
#[must_use]
pub const fn bri8_target(pc: u32, w: u32) -> u32 {
    pc.wrapping_add(4).wrapping_add(sext(imm8(w), 8))
}

/// The target of a BRI12 branch: `pc + 4 + sext(imm12)`.
#[inline]
#[must_use]
pub const fn bri12_target(pc: u32, w: u32) -> u32 {
    pc.wrapping_add(4).wrapping_add(sext((w >> 12) & 0xfff, 12))
}

/// The target of `J`: `pc + 4 + sext(offset)`.
#[inline]
#[must_use]
pub const fn jump_target(pc: u32, w: u32) -> u32 {
    pc.wrapping_add(4).wrapping_add(sext(w >> 6, 18))
}

/// The target of `CALLn`: the word-aligned `pc`, plus `sext(offset) * 4`,
/// plus 4 (`CALL0`'s operation, §6).
#[inline]
#[must_use]
pub const fn call_target(pc: u32, w: u32) -> u32 {
    (pc & !3)
        .wrapping_add(sext(w >> 6, 18) << 2)
        .wrapping_add(4)
}

/// The literal address of `L32R`: the word-aligned `pc + 3`, plus a
/// one-extended `imm16 * 4` — always backwards (`L32R`'s operation, without
/// the Extended L32R Option).
#[inline]
#[must_use]
pub const fn l32r_addr(pc: u32, w: u32) -> u32 {
    (pc.wrapping_add(3) & !3).wrapping_add(0xfffc_0000 | ((w >> 8) << 2))
}

/// The forward target of `BEQZ.N`/`BNEZ.N`: `pc + 4 + imm6`, zero-extended.
#[inline]
#[must_use]
pub const fn narrow_branch_target(pc: u32, w: u32) -> u32 {
    let imm6 = (((w >> 4) & 3) << 4) | r(w);
    pc.wrapping_add(4).wrapping_add(imm6)
}

/// The `MOVI.N` immediate: seven bits, -32..95.
#[inline]
#[must_use]
pub const fn movi_n_imm(w: u32) -> u32 {
    let imm7 = (((w >> 4) & 7) << 4) | r(w);
    if imm7 >= 96 {
        imm7.wrapping_sub(128)
    } else {
        imm7
    }
}

/// The `ADDI.N` immediate: the `t` field, with 0 meaning -1.
#[inline]
#[must_use]
pub const fn addi_n_imm(w: u32) -> u32 {
    if t(w) == 0 { 0xffff_ffff } else { t(w) }
}

/// The `MOVI` immediate: twelve bits, `s` on top of `imm8`, sign-extended.
#[inline]
#[must_use]
pub const fn movi_imm(w: u32) -> u32 {
    sext((s(w) << 8) | imm8(w), 12)
}

/// The `L32E`/`S32E` offset: `r * 4 - 64`, so -64..-4.
#[inline]
#[must_use]
pub const fn e32_offset(w: u32) -> u32 {
    (r(w) << 2).wrapping_sub(64)
}

/// The `LOOP` end: `pc + 4 + imm8`, zero-extended.
#[inline]
#[must_use]
pub const fn loop_end(pc: u32, w: u32) -> u32 {
    pc.wrapping_add(4).wrapping_add(imm8(w))
}

/// The `SLLI` amount, 1..31 (stored as `32 - sa` in `op2[0]:t`).
#[inline]
#[must_use]
pub const fn slli_amount(w: u32) -> u32 {
    32 - ((((w >> 20) & 1) << 4) | t(w))
}

/// The `SRAI` amount, 0..31 (`op2[0]:t`).
#[inline]
#[must_use]
pub const fn srai_amount(w: u32) -> u32 {
    (((w >> 20) & 1) << 4) | s(w)
}

/// The `EXTUI` shift, 0..31 (`op1[0]:s`).
#[inline]
#[must_use]
pub const fn extui_shift(w: u32) -> u32 {
    (((w >> 16) & 1) << 4) | s(w)
}

/// The `EXTUI` field width, 1..16 (`op2 + 1`).
#[inline]
#[must_use]
pub const fn extui_bits(w: u32) -> u32 {
    op2(w) + 1
}

/// The `SSAI` amount, 0..31 (`t[0]:s`).
#[inline]
#[must_use]
pub const fn ssai_amount(w: u32) -> u32 {
    ((t(w) & 1) << 4) | s(w)
}

/// The `BBCI`/`BBSI` bit number, 0..31 (`r[0]:t`).
#[inline]
#[must_use]
pub const fn bbi_bit(w: u32) -> u32 {
    ((r(w) & 1) << 4) | t(w)
}

/// Which operand halves a MAC16 instruction multiplies: `(first_high,
/// second_high)`, from `op1[0]` and `op1[1]` (Table 7-221's `qq`).
#[inline]
#[must_use]
pub const fn mac_halves(w: u32) -> (bool, bool) {
    (op1(w) & 1 != 0, op1(w) & 2 != 0)
}

/// `ar` names, as the windowed ABI's assembler syntax prints them.
pub const AR_NAMES: [&str; 16] = [
    "a0", "a1", "a2", "a3", "a4", "a5", "a6", "a7", "a8", "a9", "a10", "a11", "a12", "a13", "a14",
    "a15",
];

/// The name of special register `n` (*ISA Reference Manual*, Table 5–128), or
/// `None` for an unassigned number.
///
/// This is the architecture's list; which of them a configured part has is
/// `exec`'s question, not the disassembler's.
#[must_use]
pub const fn sr_name(n: u32) -> Option<&'static str> {
    Some(match n {
        0 => "lbeg",
        1 => "lend",
        2 => "lcount",
        3 => "sar",
        4 => "br",
        5 => "litbase",
        12 => "scompare1",
        16 => "acclo",
        17 => "acchi",
        32 => "m0",
        33 => "m1",
        34 => "m2",
        35 => "m3",
        72 => "windowbase",
        73 => "windowstart",
        83 => "ptevaddr",
        89 => "mmid",
        90 => "rasid",
        91 => "itlbcfg",
        92 => "dtlbcfg",
        96 => "ibreakenable",
        97 => "memctl",
        98 => "cacheattr",
        99 => "atomctl",
        104 => "ddr",
        128 => "ibreaka0",
        129 => "ibreaka1",
        144 => "dbreaka0",
        145 => "dbreaka1",
        160 => "dbreakc0",
        161 => "dbreakc1",
        177 => "epc1",
        178 => "epc2",
        179 => "epc3",
        180 => "epc4",
        181 => "epc5",
        182 => "epc6",
        183 => "epc7",
        192 => "depc",
        194 => "eps2",
        195 => "eps3",
        196 => "eps4",
        197 => "eps5",
        198 => "eps6",
        199 => "eps7",
        209 => "excsave1",
        210 => "excsave2",
        211 => "excsave3",
        212 => "excsave4",
        213 => "excsave5",
        214 => "excsave6",
        215 => "excsave7",
        224 => "cpenable",
        226 => "interrupt",
        227 => "intclear",
        228 => "intenable",
        230 => "ps",
        231 => "vecbase",
        232 => "exccause",
        233 => "debugcause",
        234 => "ccount",
        235 => "prid",
        236 => "icount",
        237 => "icountlevel",
        238 => "excvaddr",
        240 => "ccompare0",
        241 => "ccompare1",
        242 => "ccompare2",
        244 => "misc0",
        245 => "misc1",
        246 => "misc2",
        247 => "misc3",
        _ => return None,
    })
}

/// The name of user register `n`, or `None` for one this file does not know.
///
/// 231 to 233 are the architecture's (`THREADPTR`, `FCR`, `FSR`); 234 to 236
/// are the ESP32's double-precision acceleration registers, named as
/// Espressif's `tie.h` names them.
#[must_use]
pub const fn ur_name(n: u32) -> Option<&'static str> {
    Some(match n {
        // The ESP32-S3's PIE state (ESP-IDF's `tie-asm.h` for the S3).
        0 => "accx_0",
        1 => "accx_1",
        2 => "qacc_h_0",
        3 => "qacc_h_1",
        4 => "qacc_h_2",
        5 => "qacc_h_3",
        6 => "qacc_h_4",
        7 => "qacc_l_0",
        8 => "qacc_l_1",
        9 => "qacc_l_2",
        10 => "qacc_l_3",
        11 => "qacc_l_4",
        13 => "sar_byte",
        14 => "fft_bit_width",
        15 => "ua_state_0",
        16 => "ua_state_1",
        17 => "ua_state_2",
        18 => "ua_state_3",
        231 => "threadptr",
        232 => "fcr",
        233 => "fsr",
        234 => "f64r_lo",
        235 => "f64r_hi",
        236 => "f64s",
        _ => return None,
    })
}

impl fmt::Display for Op {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.mnemonic())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_row_is_reachable_through_the_index() {
        for insn in TABLE {
            let found = decode(insn.bits).expect("its own encoding must decode");
            assert_eq!(
                found.op,
                insn.op,
                "{} decoded as {}",
                insn.op.mnemonic(),
                found.op.mnemonic()
            );
        }
    }

    #[test]
    fn an_overlapping_row_is_always_the_more_specific_one_and_comes_first() {
        for (i, a) in TABLE.iter().enumerate() {
            for b in &TABLE[i + 1..] {
                let common = a.mask & b.mask;
                if a.bits & common != b.bits & common {
                    continue;
                }
                assert!(
                    a.mask & b.mask == b.mask && a.mask != b.mask,
                    "{} and {} overlap without the first being more specific",
                    a.op.mnemonic(),
                    b.op.mnemonic()
                );
            }
        }
    }

    #[test]
    fn the_rows_of_one_op0_are_contiguous() {
        // `INDEX` scans `first..last`; a row of this `op0` outside that run
        // would be unreachable.
        for op0 in 0..16u32 {
            let (first, last) = INDEX[op0 as usize];
            for (i, insn) in TABLE.iter().enumerate() {
                if insn.bits & 0xf == op0 {
                    assert!(
                        (first as usize..last as usize).contains(&i),
                        "{} sits outside its op0 bucket",
                        insn.op.mnemonic()
                    );
                }
            }
        }
    }

    #[test]
    fn a_rows_length_agrees_with_its_op0() {
        for insn in TABLE {
            assert_eq!(
                length_with(insn.bits as u8, true, insn.req == Req::Pie),
                insn.len,
                "{}",
                insn.op.mnemonic()
            );
        }
    }

    #[test]
    fn masks_and_bits_agree_and_fit_the_length() {
        for insn in TABLE {
            assert_eq!(insn.bits & !insn.mask, 0, "{}", insn.op.mnemonic());
            let width = u32::from(insn.len) * 8;
            assert_eq!(
                insn.mask.checked_shr(width).unwrap_or(0),
                0,
                "{}",
                insn.op.mnemonic()
            );
        }
    }

    #[test]
    fn known_encodings_from_the_manual_decode_to_what_the_manual_says() {
        // Words assembled by hand from the instruction-word figures in
        // chapter 6, independently of the table: if a row's mask or match is
        // mistyped, this is where it shows.
        let cases: &[(u32, Op)] = &[
            (0x000080, Op::Ret),   // RET: op2=0 op1=0 r=0 s=0 m=2 n=0
            (0x000090, Op::Retw),  // RETW
            (0x0020f0, Op::Nop),   // NOP
            (0x0020c0, Op::Memw),  // MEMW
            (0x002000, Op::Isync), // ISYNC
            (0x003000, Op::Rfe),   // RFE
            (0x004136, Op::Entry), // ENTRY a1, 32
            (0xf00d, Op::RetN),    // RET.N
            (0xf01d, Op::RetwN),   // RETW.N
            (0xf03d, Op::NopN),    // NOP.N
            (0x0c0c, Op::MoviN),   // MOVI.N a12, 0
            (0x2d0a, Op::AddN),    // ADD.N a2, a13, a0
            (0x0228, Op::L32iN),   // L32I.N a2, a2, 0
        ];
        for &(word, op) in cases {
            let insn = decode(word).unwrap_or_else(|| panic!("{word:06x} did not decode"));
            assert_eq!(insn.op, op, "{word:06x}");
        }
        // `OR a3, a2, a2` is how the assembler spells `MOV a3, a2`.
        let or = decode(0x203220).expect("or");
        assert_eq!(or.op, Op::Or);
    }
}
