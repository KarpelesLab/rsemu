//! The instruction set, described **once**.
//!
//! CLAUDE.md forbids writing an instruction table twice — once for decode and
//! once for disassembly — because the two then drift, and the disassembler is
//! not a side project: gdb and the monitor both need it (`ROADMAP.md` §6). So
//! this file holds two declarative descriptions and nothing else derives from
//! anywhere but them:
//!
//! * [`TABLE`] — the 32-bit encodings, one row per instruction, from which the
//!   interpreter's [`decode`] and the disassembler both read.
//! * [`CTABLE`] — the 16-bit `C` encodings, from which [`decode_compressed`]
//!   and [`expand`] both read. Every compressed instruction is defined by the
//!   specification as an alias for one 32-bit instruction, so `expand` is the
//!   whole of the `C` extension's semantics and the interpreter needs no
//!   second implementation of anything.
//!
//! # Why there is no cycle column
//!
//! Deliberate, and for the same reason the 6502 has none: a cycle is charged
//! *because* an access was made, not because a table says an instruction takes
//! four of them. RISC-V does not architecturally define instruction timing at
//! all — that is a property of a particular implementation's pipeline — so a
//! cycle table here would be invention. What the interpreter counts is bus
//! accesses, which is a fact about the machine being modelled.
//!
//! # Decoding
//!
//! Every row is a (mask, match) pair, which is how the specification's opcode
//! maps are actually organised. A linear scan over 200 rows per instruction
//! would be absurd, so [`INDEX`] buckets the rows by the seven-bit opcode
//! field at compile time and [`decode`] scans only that bucket — typically two
//! or three rows. The index is built by a `const fn` from `TABLE` itself, so
//! it cannot fall out of step with it.
//!
//! # Sources
//!
//! *The RISC-V Instruction Set Manual, Volume I: Unprivileged ISA* (CC-BY-4.0)
//! — the RV32I and RV64I base chapters, the "M", "A", "F", "D" and "C"
//! standard extension chapters and their opcode maps — and *Volume II:
//! Privileged Architecture* for `ECALL`/`EBREAK`/`MRET`/`SRET`/`WFI` and
//! `SFENCE.VMA`. Field positions and immediate scrambles are transcribed from
//! the instruction-format figures in Volume I.
//!
//! The bit-manipulation rows are from *RISC-V Bit-Manipulation ISA-extensions*
//! 1.0.0 (Zba, Zbb, Zbs) and *RISC-V Cryptography Extensions Volume I: Scalar
//! & Entropy Source Instructions* 1.0.1 (Zbkb); the `Zcb` and `Zcmp` encodings
//! from *RISC-V Code Size Reduction* (Zc) 1.0.4 — all CC-BY-4.0. The two
//! Hazard3 custom extensions are from the **RP2350 datasheet**, §3.8.6.3
//! (Xh3power) and §3.8.6.4 (Xh3bextm), which give the encodings bit by bit.
//! Every new encoding's unit test compares against what GNU `as` assembles
//! for the mnemonic — a black-box use of the tool.

use alloc::vec::Vec;
use core::fmt;

/// The register width a core is configured for.
///
/// A construction property, never a `#[cfg]`: one build of rsemu has to be
/// able to run an RV64 Linux machine and an RV32 microcontroller, and the
/// difference between their cores is this value (`ROADMAP.md` §6).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Xlen {
    /// 32-bit registers and addresses.
    Rv32,
    /// 64-bit registers and addresses.
    Rv64,
}

impl Xlen {
    /// Register width in bits.
    #[inline]
    #[must_use]
    pub const fn bits(self) -> u32 {
        match self {
            Xlen::Rv32 => 32,
            Xlen::Rv64 => 64,
        }
    }

    /// Sign-extend a value from this width to the 64 bits a register is held
    /// in.
    ///
    /// RV32 register values are kept in their sign-extended 64-bit form, which
    /// is what makes the shared interpreter possible: signed comparison,
    /// unsigned comparison and equality all give the same answers on the
    /// widened values as they do on the originals.
    #[inline]
    #[must_use]
    pub const fn sext(self, value: u64) -> u64 {
        match self {
            Xlen::Rv32 => value as u32 as i32 as i64 as u64,
            Xlen::Rv64 => value,
        }
    }

    /// Truncate a value to this width, zero-extending the result.
    ///
    /// This is the *address* rule, and it is not [`Xlen::sext`]: an RV32
    /// hart's address bus is 32 bits wide, so a program counter or an
    /// effective address is the low 32 bits and nothing above them. Register
    /// *values* are held sign-extended, which is a different convention for a
    /// different reason — mixing the two is how an RV32 guest ends up fetching
    /// from `0xffff_ffff_8000_0000`.
    #[inline]
    #[must_use]
    pub const fn trunc(self, value: u64) -> u64 {
        match self {
            Xlen::Rv32 => value & 0xffff_ffff,
            Xlen::Rv64 => value,
        }
    }

    /// The name the `.machine` file and `misa` use: `rv32` or `rv64`.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Xlen::Rv32 => "rv32",
            Xlen::Rv64 => "rv64",
        }
    }
}

impl fmt::Display for Xlen {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

/// Which standard extension an encoding belongs to.
///
/// Used to gate decoding on the core's configuration — an `F` instruction on a
/// core built without `F` raises an illegal-instruction exception rather than
/// executing — and to build the `misa` CSR.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Ext {
    /// The base integer set.
    I,
    /// Integer multiply and divide.
    M,
    /// Atomics: `LR`/`SC` and the `AMO` family.
    A,
    /// Single-precision floating point.
    F,
    /// Double-precision floating point.
    D,
    /// The compressed 16-bit encodings.
    C,
    /// CSR access.
    Zicsr,
    /// Instruction-stream fence.
    Zifencei,
    /// The privileged architecture: traps, returns and fences.
    Priv,
    /// Address generation: the shift-and-add family.
    Zba,
    /// Basic bit manipulation.
    Zbb,
    /// The instructions `Zbb` and `Zbkb` both contain — `andn`, `orn`,
    /// `xnor`, the rotates, `rev8` — and `zext.h`, which is `pack` with a
    /// zero second operand. Present when either extension is.
    ZbbZbkb,
    /// Single-bit manipulation.
    Zbs,
    /// Bit manipulation for cryptography: what `Zbb` does not already hold.
    Zbkb,
    /// Compressed push, pop and double move. These rows are reachable only
    /// as the expansion of a 16-bit encoding ([`expand_with`]); see
    /// [`ZCMP_OPCODE`].
    Zcmp,
    /// Hazard3's bit-extract-multiple (RP2350 datasheet §3.8.6.4).
    Xh3bextm,
    /// Hazard3's `h3.block`/`h3.unblock` hints (RP2350 datasheet §3.8.6.3).
    Xh3power,
}

impl Ext {
    /// The letter or name as `misa` and the ISA string spell it.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Ext::I => "i",
            Ext::M => "m",
            Ext::A => "a",
            Ext::F => "f",
            Ext::D => "d",
            Ext::C => "c",
            Ext::Zicsr => "zicsr",
            Ext::Zifencei => "zifencei",
            Ext::Priv => "priv",
            Ext::Zba => "zba",
            Ext::Zbb => "zbb",
            Ext::ZbbZbkb => "zbb/zbkb",
            Ext::Zbs => "zbs",
            Ext::Zbkb => "zbkb",
            Ext::Zcmp => "zcmp",
            Ext::Xh3bextm => "xh3bextm",
            Ext::Xh3power => "xh3power",
        }
    }
}

/// Which register widths an encoding exists on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Width {
    /// Both RV32 and RV64.
    Any,
    /// RV32 only — the encoding means something else on RV64.
    Rv32,
    /// RV64 only: the `*W` word instructions and the 64-bit widths.
    Rv64,
}

impl Width {
    /// Whether this encoding exists on `xlen`.
    #[inline]
    #[must_use]
    pub const fn allows(self, xlen: Xlen) -> bool {
        matches!(
            (self, xlen),
            (Width::Any, _) | (Width::Rv32, Xlen::Rv32) | (Width::Rv64, Xlen::Rv64)
        )
    }
}

/// How an instruction's operands are laid out, and therefore how the
/// disassembler prints it.
///
/// The specification's format letters, plus the handful of shapes that print
/// differently even though they share a format — a load prints `rd, imm(rs1)`
/// where an ordinary I-type prints `rd, rs1, imm`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Fmt {
    /// `rd, rs1, rs2`.
    R,
    /// `rd, rs1, imm`.
    I,
    /// `rd, rs1, shamt`.
    Shift,
    /// `rd, imm(rs1)` — a load, or `JALR`.
    Load,
    /// `rs2, imm(rs1)` — a store.
    Store,
    /// `rs1, rs2, target`.
    Branch,
    /// `rd, imm` with a 20-bit upper immediate.
    U,
    /// `rd, target`.
    Jump,
    /// `pred, succ` — `FENCE`'s two ordering sets.
    Fence,
    /// No operands at all.
    None,
    /// `rs1, rs2` — `SFENCE.VMA`'s address and ASID.
    Sfence,
    /// `rd, csr, rs1`.
    Csr,
    /// `rd, csr, uimm`.
    CsrImm,
    /// `rd, (rs1)` — `LR`.
    AmoLoad,
    /// `rd, rs2, (rs1)` — `SC` and every `AMO`.
    Amo,
    /// `fd, imm(rs1)`.
    FpLoad,
    /// `fs2, imm(rs1)`.
    FpStore,
    /// `fd, fs1, fs2` (plus a rounding mode).
    FpR,
    /// `fd, fs1` (plus a rounding mode).
    FpUnary,
    /// `fd, fs1, fs2, fs3` (plus a rounding mode).
    FpR4,
    /// `rd, fs1, fs2` — a comparison, whose result is an integer.
    FpCmp,
    /// `rd, fs1` — a move or convert out of the float registers.
    FpToInt,
    /// `fd, rs1` — a move or convert into the float registers.
    FpFromInt,
    /// `rd, rs1` — a one-operand bit manipulation (`clz`, `rev8`, `sext.b`).
    Unary,
    /// `{ra, s0-sN}, ±adj` — a `Zcmp` push or pop.
    CmPush,
    /// `r1s', r2s'` — a `Zcmp` double move.
    CmMv,
    /// `rd, rs1, rs2, nbits` — Hazard3's `h3.bextm`.
    Bextm,
    /// `rd, rs1, shamt, nbits` — Hazard3's `h3.bextmi`.
    Bextmi,
    /// `rs1` — privileged 1.9.1's `SFENCE.VM` and its one address.
    SfenceVm,
}

/// One row of the instruction description.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Insn {
    /// What it does.
    pub op: Op,
    /// The bits of the encoding that are fixed.
    pub mask: u32,
    /// What those bits must be.
    pub bits: u32,
    /// Operand layout, and therefore the disassembly.
    pub fmt: Fmt,
    /// Which extension it belongs to.
    pub ext: Ext,
    /// Which register widths it exists on.
    pub width: Width,
}

/// Declare the operation enum, its mnemonics, its summaries and the decode
/// table from one list of rows.
///
/// The mnemonic is a literal beside the variant, because RISC-V mnemonics
/// contain dots (`fmadd.s`, `amoswap.w`) and a Rust identifier cannot.
macro_rules! isa {
    ($($mask:literal $bits:literal $op:ident $mn:literal $fmt:ident $ext:ident $width:ident $summary:literal;)*) => {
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
            /// The assembler mnemonic.
            #[must_use]
            pub const fn mnemonic(self) -> &'static str {
                match self { $(Op::$op => $mn,)* }
            }

            /// A one-line description, for `rsemu describe` and the monitor.
            #[must_use]
            pub const fn summary(self) -> &'static str {
                match self { $(Op::$op => $summary,)* }
            }

            /// Every operation this core implements, in encoding order.
            pub const ALL: &'static [Op] = &[$(Op::$op,)*];
        }

        /// The decode table: the only description of the 32-bit instruction
        /// set in the crate.
        pub static TABLE: &[Insn] = &[
            $(Insn {
                op: Op::$op,
                mask: $mask,
                bits: $bits,
                fmt: Fmt::$fmt,
                ext: Ext::$ext,
                width: Width::$width,
            },)*
        ];
    };
}

isa! {
    // -- LOAD ---------------------------------------------------------------
    0x0000707f 0x00000003 Lb    "lb"    Load  I Any   "load a sign-extended byte";
    0x0000707f 0x00001003 Lh    "lh"    Load  I Any   "load a sign-extended halfword";
    0x0000707f 0x00002003 Lw    "lw"    Load  I Any   "load a sign-extended word";
    0x0000707f 0x00003003 Ld    "ld"    Load  I Rv64  "load a doubleword";
    0x0000707f 0x00004003 Lbu   "lbu"   Load  I Any   "load a zero-extended byte";
    0x0000707f 0x00005003 Lhu   "lhu"   Load  I Any   "load a zero-extended halfword";
    0x0000707f 0x00006003 Lwu   "lwu"   Load  I Rv64  "load a zero-extended word";

    // -- LOAD-FP ------------------------------------------------------------
    0x0000707f 0x00002007 Flw   "flw"   FpLoad F Any  "load a single-precision float, NaN-boxed";
    0x0000707f 0x00003007 Fld   "fld"   FpLoad D Any  "load a double-precision float";

    // -- MISC-MEM -----------------------------------------------------------
    0x0000707f 0x0000000f Fence "fence" Fence I Any        "order memory accesses";
    0x0000707f 0x0000100f FenceI "fence.i" None Zifencei Any "synchronise the instruction stream";

    // -- OP-IMM -------------------------------------------------------------
    0x0000707f 0x00000013 Addi  "addi"  I     I Any   "add a sign-extended immediate";
    0xfc00707f 0x00001013 Slli  "slli"  Shift I Any   "shift left logical by an immediate";
    0x0000707f 0x00002013 Slti  "slti"  I     I Any   "set if less than an immediate, signed";
    0x0000707f 0x00003013 Sltiu "sltiu" I     I Any   "set if less than an immediate, unsigned";
    0x0000707f 0x00004013 Xori  "xori"  I     I Any   "exclusive-OR with an immediate";
    0xfc00707f 0x00005013 Srli  "srli"  Shift I Any   "shift right logical by an immediate";
    0xfc00707f 0x40005013 Srai  "srai"  Shift I Any   "shift right arithmetic by an immediate";
    0x0000707f 0x00006013 Ori   "ori"   I     I Any   "OR with an immediate";
    0x0000707f 0x00007013 Andi  "andi"  I     I Any   "AND with an immediate";
    // Zbb, Zbs and Zbkb share OP-IMM's two shift `funct3` values, told apart
    // by the bits above the shift amount.
    0xfff0707f 0x60001013 Clz    "clz"    Unary Zbb     Any  "count leading zero bits";
    0xfff0707f 0x60101013 Ctz    "ctz"    Unary Zbb     Any  "count trailing zero bits";
    0xfff0707f 0x60201013 Cpop   "cpop"   Unary Zbb     Any  "count set bits";
    0xfff0707f 0x60401013 SextB  "sext.b" Unary Zbb     Any  "sign-extend the low byte";
    0xfff0707f 0x60501013 SextH  "sext.h" Unary Zbb     Any  "sign-extend the low halfword";
    0xfff0707f 0x28705013 OrcB   "orc.b"  Unary Zbb     Any  "set every byte that has a bit set";
    0xfff0707f 0x69805013 Rev8   "rev8"   Unary ZbbZbkb Rv32 "reverse the byte order";
    0xfff0707f 0x6b805013 Rev8D  "rev8"   Unary ZbbZbkb Rv64 "reverse the byte order of a doubleword";
    0xfff0707f 0x68705013 Brev8  "brev8"  Unary Zbkb    Any  "reverse the bits in each byte";
    0xfff0707f 0x08f01013 Zip    "zip"    Unary Zbkb    Rv32 "interleave the two halves bit by bit";
    0xfff0707f 0x08f05013 Unzip  "unzip"  Unary Zbkb    Rv32 "separate the odd and the even bits";
    0xfc00707f 0x60005013 Rori   "rori"   Shift ZbbZbkb Any  "rotate right by an immediate";
    0xfc00707f 0x48001013 Bclri  "bclri"  Shift Zbs     Any  "clear the bit an immediate names";
    0xfc00707f 0x48005013 Bexti  "bexti"  Shift Zbs     Any  "extract the bit an immediate names";
    0xfc00707f 0x68001013 Binvi  "binvi"  Shift Zbs     Any  "invert the bit an immediate names";
    0xfc00707f 0x28001013 Bseti  "bseti"  Shift Zbs     Any  "set the bit an immediate names";

    // -- custom-0: Hazard3's Xh3bextm (RP2350 datasheet §3.8.6.4) ------------
    0xe200707f 0x0000000b H3Bextm  "h3.bextm"  Bextm  Xh3bextm Any "extract up to eight bits at a register's position";
    0xe200707f 0x0000400b H3Bextmi "h3.bextmi" Bextmi Xh3bextm Any "extract up to eight bits at an immediate position";

    // -- AUIPC --------------------------------------------------------------
    0x0000007f 0x00000017 Auipc "auipc" U     I Any   "add an upper immediate to the PC";

    // -- OP-IMM-32 ----------------------------------------------------------
    0x0000707f 0x0000001b Addiw "addiw" I     I Rv64  "add an immediate to a word, sign-extended";
    0xfe00707f 0x0000101b Slliw "slliw" Shift I Rv64  "shift a word left logical by an immediate";
    0xfe00707f 0x0000501b Srliw "srliw" Shift I Rv64  "shift a word right logical by an immediate";
    0xfe00707f 0x4000501b Sraiw "sraiw" Shift I Rv64  "shift a word right arithmetic by an immediate";
    0xfff0707f 0x6000101b Clzw   "clzw"    Unary Zbb     Rv64 "count leading zero bits of a word";
    0xfff0707f 0x6010101b Ctzw   "ctzw"    Unary Zbb     Rv64 "count trailing zero bits of a word";
    0xfff0707f 0x6020101b Cpopw  "cpopw"   Unary Zbb     Rv64 "count set bits of a word";
    0xfe00707f 0x6000501b Roriw  "roriw"   Shift ZbbZbkb Rv64 "rotate a word right by an immediate";
    0xfc00707f 0x0800101b SlliUw "slli.uw" Shift Zba     Rv64 "shift a zero-extended word left by an immediate";

    // -- STORE --------------------------------------------------------------
    0x0000707f 0x00000023 Sb    "sb"    Store I Any   "store a byte";
    0x0000707f 0x00001023 Sh    "sh"    Store I Any   "store a halfword";
    0x0000707f 0x00002023 Sw    "sw"    Store I Any   "store a word";
    0x0000707f 0x00003023 Sd    "sd"    Store I Rv64  "store a doubleword";

    // -- STORE-FP -----------------------------------------------------------
    0x0000707f 0x00002027 Fsw   "fsw"   FpStore F Any "store a single-precision float";
    0x0000707f 0x00003027 Fsd   "fsd"   FpStore D Any "store a double-precision float";

    // -- AMO ----------------------------------------------------------------
    0xf800707f 0x1000202f LrW      "lr.w"      AmoLoad A Any "load reserved, word";
    0xf800707f 0x1800202f ScW      "sc.w"      Amo     A Any "store conditional, word";
    0xf800707f 0x0800202f AmoswapW "amoswap.w" Amo     A Any "atomic swap, word";
    0xf800707f 0x0000202f AmoaddW  "amoadd.w"  Amo     A Any "atomic add, word";
    0xf800707f 0x2000202f AmoxorW  "amoxor.w"  Amo     A Any "atomic exclusive-OR, word";
    0xf800707f 0x6000202f AmoandW  "amoand.w"  Amo     A Any "atomic AND, word";
    0xf800707f 0x4000202f AmoorW   "amoor.w"   Amo     A Any "atomic OR, word";
    0xf800707f 0x8000202f AmominW  "amomin.w"  Amo     A Any "atomic signed minimum, word";
    0xf800707f 0xa000202f AmomaxW  "amomax.w"  Amo     A Any "atomic signed maximum, word";
    0xf800707f 0xc000202f AmominuW "amominu.w" Amo     A Any "atomic unsigned minimum, word";
    0xf800707f 0xe000202f AmomaxuW "amomaxu.w" Amo     A Any "atomic unsigned maximum, word";
    0xf800707f 0x1000302f LrD      "lr.d"      AmoLoad A Rv64 "load reserved, doubleword";
    0xf800707f 0x1800302f ScD      "sc.d"      Amo     A Rv64 "store conditional, doubleword";
    0xf800707f 0x0800302f AmoswapD "amoswap.d" Amo     A Rv64 "atomic swap, doubleword";
    0xf800707f 0x0000302f AmoaddD  "amoadd.d"  Amo     A Rv64 "atomic add, doubleword";
    0xf800707f 0x2000302f AmoxorD  "amoxor.d"  Amo     A Rv64 "atomic exclusive-OR, doubleword";
    0xf800707f 0x6000302f AmoandD  "amoand.d"  Amo     A Rv64 "atomic AND, doubleword";
    0xf800707f 0x4000302f AmoorD   "amoor.d"   Amo     A Rv64 "atomic OR, doubleword";
    0xf800707f 0x8000302f AmominD  "amomin.d"  Amo     A Rv64 "atomic signed minimum, doubleword";
    0xf800707f 0xa000302f AmomaxD  "amomax.d"  Amo     A Rv64 "atomic signed maximum, doubleword";
    0xf800707f 0xc000302f AmominuD "amominu.d" Amo     A Rv64 "atomic unsigned minimum, doubleword";
    0xf800707f 0xe000302f AmomaxuD "amomaxu.d" Amo     A Rv64 "atomic unsigned maximum, doubleword";

    // -- OP -----------------------------------------------------------------
    // Hazard3's two hints are `slt x0, x0, x0` and `slt x0, x0, x1`: exact
    // encodings, so they sit ahead of the row they are special cases of. A
    // core without Xh3power executes them as that `slt`, which writes `x0`.
    0xffffffff 0x00002033 H3Block   "h3.block"   None Xh3power Any "sleep until an unblock signal or an interrupt";
    0xffffffff 0x00102033 H3Unblock "h3.unblock" None Xh3power Any "post an unblock signal to the other processors";
    0xfe00707f 0x00000033 Add    "add"    R I Any "add";
    0xfe00707f 0x40000033 Sub    "sub"    R I Any "subtract";
    0xfe00707f 0x00001033 Sll    "sll"    R I Any "shift left logical";
    0xfe00707f 0x00002033 Slt    "slt"    R I Any "set if less than, signed";
    0xfe00707f 0x00003033 Sltu   "sltu"   R I Any "set if less than, unsigned";
    0xfe00707f 0x00004033 Xor    "xor"    R I Any "exclusive-OR";
    0xfe00707f 0x00005033 Srl    "srl"    R I Any "shift right logical";
    0xfe00707f 0x40005033 Sra    "sra"    R I Any "shift right arithmetic";
    0xfe00707f 0x00006033 Or     "or"     R I Any "OR";
    0xfe00707f 0x00007033 And    "and"    R I Any "AND";
    0xfe00707f 0x02000033 Mul    "mul"    R M Any "multiply, low half";
    0xfe00707f 0x02001033 Mulh   "mulh"   R M Any "multiply high, signed by signed";
    0xfe00707f 0x02002033 Mulhsu "mulhsu" R M Any "multiply high, signed by unsigned";
    0xfe00707f 0x02003033 Mulhu  "mulhu"  R M Any "multiply high, unsigned by unsigned";
    0xfe00707f 0x02004033 Div    "div"    R M Any "divide, signed";
    0xfe00707f 0x02005033 Divu   "divu"   R M Any "divide, unsigned";
    0xfe00707f 0x02006033 Rem    "rem"    R M Any "remainder, signed";
    0xfe00707f 0x02007033 Remu   "remu"   R M Any "remainder, unsigned";
    0xfe00707f 0x20002033 Sh1add "sh1add" R Zba     Any "shift left by one and add";
    0xfe00707f 0x20004033 Sh2add "sh2add" R Zba     Any "shift left by two and add";
    0xfe00707f 0x20006033 Sh3add "sh3add" R Zba     Any "shift left by three and add";
    0xfe00707f 0x40007033 Andn   "andn"   R ZbbZbkb Any "AND with the complement of the second operand";
    0xfe00707f 0x40006033 Orn    "orn"    R ZbbZbkb Any "OR with the complement of the second operand";
    0xfe00707f 0x40004033 Xnor   "xnor"   R ZbbZbkb Any "exclusive-NOR";
    0xfe00707f 0x0a006033 Max    "max"    R Zbb     Any "maximum, signed";
    0xfe00707f 0x0a007033 Maxu   "maxu"   R Zbb     Any "maximum, unsigned";
    0xfe00707f 0x0a004033 Min    "min"    R Zbb     Any "minimum, signed";
    0xfe00707f 0x0a005033 Minu   "minu"   R Zbb     Any "minimum, unsigned";
    0xfe00707f 0x60001033 Rol    "rol"    R ZbbZbkb Any "rotate left";
    0xfe00707f 0x60005033 Ror    "ror"    R ZbbZbkb Any "rotate right";
    0xfe00707f 0x48001033 Bclr   "bclr"   R Zbs     Any "clear the bit a register names";
    0xfe00707f 0x48005033 Bext   "bext"   R Zbs     Any "extract the bit a register names";
    0xfe00707f 0x68001033 Binv   "binv"   R Zbs     Any "invert the bit a register names";
    0xfe00707f 0x28001033 Bset   "bset"   R Zbs     Any "set the bit a register names";
    // `zext.h` is `pack rd, rs1, x0` on RV32, so it is in both extensions and
    // ahead of the row it is a special case of.
    0xfff0707f 0x08004033 ZextH  "zext.h" Unary ZbbZbkb Rv32 "zero-extend the low halfword";
    0xfe00707f 0x08004033 Pack   "pack"   R Zbkb    Any "pack the low halves of two registers";
    0xfe00707f 0x08007033 Packh  "packh"  R Zbkb    Any "pack the low bytes of two registers";

    // -- LUI ----------------------------------------------------------------
    0x0000007f 0x00000037 Lui   "lui"   U I Any "load an upper immediate";

    // -- OP-32 --------------------------------------------------------------
    0xfe00707f 0x0000003b Addw  "addw"  R I Rv64 "add words, sign-extended";
    0xfe00707f 0x4000003b Subw  "subw"  R I Rv64 "subtract words, sign-extended";
    0xfe00707f 0x0000103b Sllw  "sllw"  R I Rv64 "shift a word left logical";
    0xfe00707f 0x0000503b Srlw  "srlw"  R I Rv64 "shift a word right logical";
    0xfe00707f 0x4000503b Sraw  "sraw"  R I Rv64 "shift a word right arithmetic";
    0xfe00707f 0x0200003b Mulw  "mulw"  R M Rv64 "multiply words, sign-extended";
    0xfe00707f 0x0200403b Divw  "divw"  R M Rv64 "divide words, signed";
    0xfe00707f 0x0200503b Divuw "divuw" R M Rv64 "divide words, unsigned";
    0xfe00707f 0x0200603b Remw  "remw"  R M Rv64 "remainder of words, signed";
    0xfe00707f 0x0200703b Remuw "remuw" R M Rv64 "remainder of words, unsigned";
    0xfe00707f 0x0800003b AddUw    "add.uw"    R Zba     Rv64 "add a zero-extended word";
    0xfe00707f 0x2000203b Sh1addUw "sh1add.uw" R Zba     Rv64 "shift a zero-extended word left by one and add";
    0xfe00707f 0x2000403b Sh2addUw "sh2add.uw" R Zba     Rv64 "shift a zero-extended word left by two and add";
    0xfe00707f 0x2000603b Sh3addUw "sh3add.uw" R Zba     Rv64 "shift a zero-extended word left by three and add";
    0xfe00707f 0x6000103b Rolw     "rolw"      R ZbbZbkb Rv64 "rotate a word left";
    0xfe00707f 0x6000503b Rorw     "rorw"      R ZbbZbkb Rv64 "rotate a word right";
    // `zext.h` on RV64 is `packw rd, rs1, x0`.
    0xfff0707f 0x0800403b ZextHW   "zext.h"    Unary ZbbZbkb Rv64 "zero-extend the low halfword of a word";
    0xfe00707f 0x0800403b Packw    "packw"     R Zbkb    Rv64 "pack the low halfwords of two registers into a word";

    // -- fused multiply-add -------------------------------------------------
    0x0600007f 0x00000043 FmaddS  "fmadd.s"  FpR4 F Any "fused multiply-add, single";
    0x0600007f 0x02000043 FmaddD  "fmadd.d"  FpR4 D Any "fused multiply-add, double";
    0x0600007f 0x00000047 FmsubS  "fmsub.s"  FpR4 F Any "fused multiply-subtract, single";
    0x0600007f 0x02000047 FmsubD  "fmsub.d"  FpR4 D Any "fused multiply-subtract, double";
    0x0600007f 0x0000004b FnmsubS "fnmsub.s" FpR4 F Any "negated fused multiply-subtract, single";
    0x0600007f 0x0200004b FnmsubD "fnmsub.d" FpR4 D Any "negated fused multiply-subtract, double";
    0x0600007f 0x0000004f FnmaddS "fnmadd.s" FpR4 F Any "negated fused multiply-add, single";
    0x0600007f 0x0200004f FnmaddD "fnmadd.d" FpR4 D Any "negated fused multiply-add, double";

    // -- OP-FP --------------------------------------------------------------
    0xfe00007f 0x00000053 FaddS  "fadd.s"  FpR F Any "add, single";
    0xfe00007f 0x08000053 FsubS  "fsub.s"  FpR F Any "subtract, single";
    0xfe00007f 0x10000053 FmulS  "fmul.s"  FpR F Any "multiply, single";
    0xfe00007f 0x18000053 FdivS  "fdiv.s"  FpR F Any "divide, single";
    0xfe00007f 0x02000053 FaddD  "fadd.d"  FpR D Any "add, double";
    0xfe00007f 0x0a000053 FsubD  "fsub.d"  FpR D Any "subtract, double";
    0xfe00007f 0x12000053 FmulD  "fmul.d"  FpR D Any "multiply, double";
    0xfe00007f 0x1a000053 FdivD  "fdiv.d"  FpR D Any "divide, double";
    0xfff0007f 0x58000053 FsqrtS "fsqrt.s" FpUnary F Any "square root, single";
    0xfff0007f 0x5a000053 FsqrtD "fsqrt.d" FpUnary D Any "square root, double";
    0xfe00707f 0x20000053 FsgnjS  "fsgnj.s"  FpR F Any "copy with the sign of the second operand, single";
    0xfe00707f 0x20001053 FsgnjnS "fsgnjn.s" FpR F Any "copy with the negated sign of the second operand, single";
    0xfe00707f 0x20002053 FsgnjxS "fsgnjx.s" FpR F Any "copy with the exclusive-OR of the signs, single";
    0xfe00707f 0x22000053 FsgnjD  "fsgnj.d"  FpR D Any "copy with the sign of the second operand, double";
    0xfe00707f 0x22001053 FsgnjnD "fsgnjn.d" FpR D Any "copy with the negated sign of the second operand, double";
    0xfe00707f 0x22002053 FsgnjxD "fsgnjx.d" FpR D Any "copy with the exclusive-OR of the signs, double";
    0xfe00707f 0x28000053 FminS "fmin.s" FpR F Any "minimum, single";
    0xfe00707f 0x28001053 FmaxS "fmax.s" FpR F Any "maximum, single";
    0xfe00707f 0x2a000053 FminD "fmin.d" FpR D Any "minimum, double";
    0xfe00707f 0x2a001053 FmaxD "fmax.d" FpR D Any "maximum, double";
    0xfe00707f 0xa0002053 FeqS  "feq.s"  FpCmp F Any "equal, single (quiet)";
    0xfe00707f 0xa0001053 FltS  "flt.s"  FpCmp F Any "less than, single (signaling)";
    0xfe00707f 0xa0000053 FleS  "fle.s"  FpCmp F Any "less than or equal, single (signaling)";
    0xfe00707f 0xa2002053 FeqD  "feq.d"  FpCmp D Any "equal, double (quiet)";
    0xfe00707f 0xa2001053 FltD  "flt.d"  FpCmp D Any "less than, double (signaling)";
    0xfe00707f 0xa2000053 FleD  "fle.d"  FpCmp D Any "less than or equal, double (signaling)";
    0xfff0007f 0xc0000053 FcvtWS  "fcvt.w.s"  FpToInt F Any  "convert single to a signed word";
    0xfff0007f 0xc0100053 FcvtWuS "fcvt.wu.s" FpToInt F Any  "convert single to an unsigned word";
    0xfff0007f 0xc0200053 FcvtLS  "fcvt.l.s"  FpToInt F Rv64 "convert single to a signed doubleword";
    0xfff0007f 0xc0300053 FcvtLuS "fcvt.lu.s" FpToInt F Rv64 "convert single to an unsigned doubleword";
    0xfff0007f 0xd0000053 FcvtSW  "fcvt.s.w"  FpFromInt F Any  "convert a signed word to single";
    0xfff0007f 0xd0100053 FcvtSWu "fcvt.s.wu" FpFromInt F Any  "convert an unsigned word to single";
    0xfff0007f 0xd0200053 FcvtSL  "fcvt.s.l"  FpFromInt F Rv64 "convert a signed doubleword to single";
    0xfff0007f 0xd0300053 FcvtSLu "fcvt.s.lu" FpFromInt F Rv64 "convert an unsigned doubleword to single";
    0xfff0007f 0xc2000053 FcvtWD  "fcvt.w.d"  FpToInt D Any  "convert double to a signed word";
    0xfff0007f 0xc2100053 FcvtWuD "fcvt.wu.d" FpToInt D Any  "convert double to an unsigned word";
    0xfff0007f 0xc2200053 FcvtLD  "fcvt.l.d"  FpToInt D Rv64 "convert double to a signed doubleword";
    0xfff0007f 0xc2300053 FcvtLuD "fcvt.lu.d" FpToInt D Rv64 "convert double to an unsigned doubleword";
    0xfff0007f 0xd2000053 FcvtDW  "fcvt.d.w"  FpFromInt D Any  "convert a signed word to double";
    0xfff0007f 0xd2100053 FcvtDWu "fcvt.d.wu" FpFromInt D Any  "convert an unsigned word to double";
    0xfff0007f 0xd2200053 FcvtDL  "fcvt.d.l"  FpFromInt D Rv64 "convert a signed doubleword to double";
    0xfff0007f 0xd2300053 FcvtDLu "fcvt.d.lu" FpFromInt D Rv64 "convert an unsigned doubleword to double";
    0xfff0007f 0x40100053 FcvtSD  "fcvt.s.d"  FpUnary D Any "convert double to single";
    0xfff0007f 0x42000053 FcvtDS  "fcvt.d.s"  FpUnary D Any "convert single to double";
    0xfff0707f 0xe0000053 FmvXW   "fmv.x.w"   FpToInt   F Any  "move the raw bits of a single to an integer register";
    0xfff0707f 0xe0001053 FclassS "fclass.s"  FpToInt   F Any  "classify a single";
    0xfff0707f 0xf0000053 FmvWX   "fmv.w.x"   FpFromInt F Any  "move raw bits from an integer register to a single";
    0xfff0707f 0xe2000053 FmvXD   "fmv.x.d"   FpToInt   D Rv64 "move the raw bits of a double to an integer register";
    0xfff0707f 0xe2001053 FclassD "fclass.d"  FpToInt   D Any  "classify a double";
    0xfff0707f 0xf2000053 FmvDX   "fmv.d.x"   FpFromInt D Rv64 "move raw bits from an integer register to a double";

    // -- BRANCH -------------------------------------------------------------
    0x0000707f 0x00000063 Beq  "beq"  Branch I Any "branch if equal";
    0x0000707f 0x00001063 Bne  "bne"  Branch I Any "branch if not equal";
    0x0000707f 0x00004063 Blt  "blt"  Branch I Any "branch if less than, signed";
    0x0000707f 0x00005063 Bge  "bge"  Branch I Any "branch if greater or equal, signed";
    0x0000707f 0x00006063 Bltu "bltu" Branch I Any "branch if less than, unsigned";
    0x0000707f 0x00007063 Bgeu "bgeu" Branch I Any "branch if greater or equal, unsigned";

    // -- JALR / JAL ---------------------------------------------------------
    0x0000707f 0x00000067 Jalr "jalr" Load I Any "jump and link register";
    0x0000007f 0x0000006f Jal  "jal"  Jump I Any "jump and link";

    // -- SYSTEM -------------------------------------------------------------
    0xffffffff 0x00000073 Ecall     "ecall"      None   Priv Any "call the supporting execution environment";
    0xffffffff 0x00100073 Ebreak    "ebreak"     None   Priv Any "return control to the debugger";
    0xffffffff 0x10200073 Sret      "sret"       None   Priv Any "return from a supervisor trap";
    0xffffffff 0x30200073 Mret      "mret"       None   Priv Any "return from a machine trap";
    0xffffffff 0x10500073 Wfi       "wfi"        None   Priv Any "wait for an interrupt";
    0xfe007fff 0x12000073 SfenceVma "sfence.vma" Sfence Priv Any "order address-translation structure updates";
    // Privileged specification 1.9.1's fence, which the current one replaced
    // with `sfence.vma`: decoded always, legal only on a 1.9.1 hart (`exec`).
    0xfff07fff 0x10400073 SfenceVm  "sfence.vm"  SfenceVm Priv Any "order address-translation structure updates (privileged 1.9.1)";
    0x0000707f 0x00001073 Csrrw  "csrrw"  Csr    Zicsr Any "read a CSR and write a register into it";
    0x0000707f 0x00002073 Csrrs  "csrrs"  Csr    Zicsr Any "read a CSR and set the bits a register names";
    0x0000707f 0x00003073 Csrrc  "csrrc"  Csr    Zicsr Any "read a CSR and clear the bits a register names";
    0x0000707f 0x00005073 Csrrwi "csrrwi" CsrImm Zicsr Any "read a CSR and write an immediate into it";
    0x0000707f 0x00006073 Csrrsi "csrrsi" CsrImm Zicsr Any "read a CSR and set the bits an immediate names";
    0x0000707f 0x00007073 Csrrci "csrrci" CsrImm Zicsr Any "read a CSR and clear the bits an immediate names";

    // -- Zcmp, as the expansion of its 16-bit encodings ----------------------
    // Not 32-bit instructions: see `ZCMP_OPCODE`. The halfword is in the top
    // sixteen bits, so the masks are the Zc specification's shifted up.
    0xff03007f 0xb802007f CmPush    "cm.push"    CmPush Zcmp Any "push ra and saved registers, and move the stack pointer down";
    0xff03007f 0xba02007f CmPop     "cm.pop"     CmPush Zcmp Any "pop ra and saved registers, and move the stack pointer up";
    0xff03007f 0xbc02007f CmPopretz "cm.popretz" CmPush Zcmp Any "pop, move the stack pointer up, zero a0 and return";
    0xff03007f 0xbe02007f CmPopret  "cm.popret"  CmPush Zcmp Any "pop, move the stack pointer up and return";
    0xfc63007f 0xac22007f CmMvsa01  "cm.mvsa01"  CmMv   Zcmp Any "copy a0 and a1 into two saved registers";
    0xfc63007f 0xac62007f CmMva01s  "cm.mva01s"  CmMv   Zcmp Any "copy two saved registers into a0 and a1";
}

/// The opcode field of the pseudo-encoding a `Zcmp` instruction expands to.
///
/// Every other compressed instruction is an alias for one 32-bit instruction,
/// which is what lets [`expand`] be the whole of `C`. A push or a pop is not:
/// it is a sequence. So [`expand_with`] turns one into a word that no 32-bit
/// instruction can be — the halfword in the top sixteen bits over the all-ones
/// opcode, which Volume I reserves for encodings of 80 bits and more — and
/// [`TABLE`] has rows for it, which is how the disassembler and the interpreter
/// both get these from the one description like everything else.
///
/// [`decode`] refuses such a word, because one that was *fetched* as 32 bits
/// is not an instruction; [`decode_expanded`] is the lookup that admits them.
pub const ZCMP_OPCODE: u32 = 0x7f;

/// Where each seven-bit opcode's rows start and end in [`TABLE`].
///
/// Built from `TABLE` by a `const fn`, so it is a derived cache in the strict
/// sense — it cannot disagree with the table it indexes, and adding a row
/// needs no second edit.
pub static INDEX: [(u16, u16); 128] = build_index(TABLE);

/// Compute [`INDEX`] at compile time.
const fn build_index(table: &[Insn]) -> [(u16, u16); 128] {
    let mut index = [(0u16, 0u16); 128];
    let mut opcode = 0usize;
    while opcode < 128 {
        let mut first = 0u16;
        let mut last = 0u16;
        let mut found = false;
        let mut i = 0usize;
        while i < table.len() {
            if (table[i].bits & 0x7f) as usize == opcode {
                if !found {
                    first = i as u16;
                    found = true;
                }
                last = i as u16 + 1;
            }
            i += 1;
        }
        index[opcode] = if found { (first, last) } else { (0, 0) };
        opcode += 1;
    }
    index
}

/// Decode a 32-bit instruction word, or `None` if nothing matches.
///
/// Rows whose [`Width`] excludes `xlen` are skipped here rather than rejected
/// later, because on RV32 those encodings are simply not instructions.
#[must_use]
pub fn decode(word: u32, xlen: Xlen) -> Option<&'static Insn> {
    if word & 0x7f == ZCMP_OPCODE {
        return None;
    }
    decode_expanded(word, xlen)
}

/// [`decode`], for a word that may be what [`expand_with`] made of a
/// compressed instruction: the `Zcmp` rows are admitted ([`ZCMP_OPCODE`]).
#[must_use]
pub fn decode_expanded(word: u32, xlen: Xlen) -> Option<&'static Insn> {
    let (first, last) = INDEX[(word & 0x7f) as usize];
    let mut i = first as usize;
    while i < last as usize {
        let insn = &TABLE[i];
        if word & insn.mask == insn.bits && insn.width.allows(xlen) {
            return Some(insn);
        }
        i += 1;
    }
    None
}

/// Which question a [`Decoded`] slot holds the answer to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Asked {
    /// The slot is empty.
    Nothing,
    /// [`decode`], of a 32-bit word.
    Word,
    /// [`expand`], of a halfword.
    Half,
}

/// One remembered answer of a [`DecodeCache`].
#[derive(Debug, Clone, Copy)]
struct Decoded {
    /// The encoding asked about: a 32-bit word, or a halfword in the low
    /// sixteen bits.
    raw: u32,
    /// Which of the two questions this slot answers, or [`Asked::Nothing`].
    ///
    /// Part of the key. An interpreter only ever asks [`expand`] about a
    /// halfword whose low two bits are not `11` and [`decode`] about a word
    /// whose low two bits are, so its two kinds of key never coincide — but
    /// nothing stops another caller asking about `0x3073` as a halfword and
    /// then as `csrrc`, and the second answer must not be the first's.
    asked: Asked,
    /// For a halfword, what [`expand`] made of it; `None` is "reserved".
    word: Option<u32>,
    /// For a word, the row [`decode`] found; `None` is "not an instruction".
    /// For a halfword, the row [`decode_expanded`] finds for `word`, so that
    /// an interpreter which asks about the halfword and then about what it
    /// expanded to finds both answers in the one slot.
    insn: Option<&'static Insn>,
}

/// A memo of [`decode`] and [`expand`], for an interpreter that asks both of
/// them about the same few hundred encodings millions of times.
///
/// Both are **pure functions** of the encoding and the register width: a scan
/// of [`TABLE`] within an opcode's rows, and for a compressed instruction a
/// scan of [`CTABLE`], an immediate unscrambled out of it, and then the first
/// scan again on the result. So the answer for an encoding can be remembered
/// against the encoding itself — not against an address, which is what makes
/// this indifferent to self-modifying code, to paging, and to everything else
/// that can change what is *at* a program counter. A guest that rewrites an
/// instruction fetches different bits, and different bits are a different key.
///
/// Direct-mapped, [`DecodeCache::SLOTS`] entries, allocated on first use.
/// Derived state: never serialized, and safe to drop at any moment.
#[derive(Debug, Default)]
pub struct DecodeCache {
    slots: Vec<Decoded>,
    /// The width and the `Zc` selection the remembered answers were computed
    /// for.
    profile: Option<(Xlen, Zc)>,
}

impl DecodeCache {
    /// How many encodings are remembered. A power of two, because the index
    /// is a mask.
    pub const SLOTS: usize = 1024;

    /// An empty memo.
    #[must_use]
    pub const fn new() -> DecodeCache {
        DecodeCache {
            slots: Vec::new(),
            profile: None,
        }
    }

    /// The slot an encoding lives in, with the memo made ready for `xlen`
    /// and `zc`.
    #[inline]
    fn slot(&mut self, raw: u32, xlen: Xlen, zc: Zc) -> &mut Decoded {
        if self.profile != Some((xlen, zc)) || self.slots.is_empty() {
            self.reset(xlen, zc);
        }
        // A multiplicative hash, so that the opcode and the register fields —
        // the bits that vary least and most — both reach the index.
        let index = (raw.wrapping_mul(0x9e37_79b9) >> 22) as usize & (Self::SLOTS - 1);
        &mut self.slots[index]
    }

    fn reset(&mut self, xlen: Xlen, zc: Zc) {
        self.slots.clear();
        self.slots.resize(
            Self::SLOTS,
            Decoded {
                raw: 0,
                asked: Asked::Nothing,
                word: None,
                insn: None,
            },
        );
        self.profile = Some((xlen, zc));
    }

    /// [`decode`], remembered.
    #[inline]
    pub fn decode(&mut self, word: u32, xlen: Xlen) -> Option<&'static Insn> {
        if word & 0x7f == ZCMP_OPCODE {
            return None;
        }
        self.decode_expanded(word, xlen)
    }

    /// [`decode_expanded`], remembered.
    ///
    /// A row does not depend on the `Zc` selection, so the memo is asked with
    /// whichever one it already holds answers for.
    #[inline]
    pub fn decode_expanded(&mut self, word: u32, xlen: Xlen) -> Option<&'static Insn> {
        let zc = match self.profile {
            Some((_, zc)) => zc,
            None => Zc::NONE,
        };
        let slot = self.slot(word, xlen, zc);
        if !(slot.asked == Asked::Word && slot.raw == word) {
            *slot = Decoded {
                raw: word,
                asked: Asked::Word,
                word: None,
                insn: decode_expanded(word, xlen),
            };
        }
        slot.insn
    }

    /// [`expand`], remembered.
    #[inline]
    pub fn expand(&mut self, half: u16, xlen: Xlen) -> Option<u32> {
        self.expand_with(half, xlen, Zc::NONE)
    }

    /// [`expand_with`], remembered.
    #[inline]
    pub fn expand_with(&mut self, half: u16, xlen: Xlen, zc: Zc) -> Option<u32> {
        self.expand_decoded(half, xlen, zc).map(|(word, _)| word)
    }

    /// [`expand_with`], and [`decode_expanded`] of the word it makes,
    /// remembered together: what a compressed instruction is, in one look.
    ///
    /// `None` for a reserved halfword; otherwise the expansion and the row
    /// it decodes to, which is `None` when the expansion is no instruction
    /// this width has. The pair is exactly what the two functions return one
    /// after the other — both are pure, and the second is asked about what
    /// the first answered — so remembering them in the halfword's slot
    /// saves the second slot the word would have been looked up in.
    #[inline]
    pub fn expand_decoded(
        &mut self,
        half: u16,
        xlen: Xlen,
        zc: Zc,
    ) -> Option<(u32, Option<&'static Insn>)> {
        let raw = u32::from(half);
        let slot = self.slot(raw, xlen, zc);
        if !(slot.asked == Asked::Half && slot.raw == raw) {
            let word = expand_with(half, xlen, zc);
            *slot = Decoded {
                raw,
                asked: Asked::Half,
                word,
                insn: match word {
                    Some(word) => decode_expanded(word, xlen),
                    None => None,
                },
            };
        }
        match slot.word {
            Some(word) => Some((word, slot.insn)),
            None => None,
        }
    }
}

// ---------------------------------------------------------------------------
// Field extraction
// ---------------------------------------------------------------------------

/// The destination register field.
#[inline]
#[must_use]
pub const fn rd(word: u32) -> u32 {
    (word >> 7) & 31
}

/// The first source register field.
#[inline]
#[must_use]
pub const fn rs1(word: u32) -> u32 {
    (word >> 15) & 31
}

/// The second source register field.
#[inline]
#[must_use]
pub const fn rs2(word: u32) -> u32 {
    (word >> 20) & 31
}

/// The third source register field, used only by the fused multiply-adds.
#[inline]
#[must_use]
pub const fn rs3(word: u32) -> u32 {
    (word >> 27) & 31
}

/// The `funct3` field, which doubles as the rounding mode on FP instructions.
#[inline]
#[must_use]
pub const fn funct3(word: u32) -> u32 {
    (word >> 12) & 7
}

/// The shift amount: six bits, of which RV32 may only use five.
#[inline]
#[must_use]
pub const fn shamt(word: u32) -> u32 {
    (word >> 20) & 63
}

/// The CSR number.
#[inline]
#[must_use]
pub const fn csr(word: u32) -> u32 {
    word >> 20
}

/// How many bits a Hazard3 `h3.bextm`/`h3.bextmi` extracts: one to eight,
/// from the three-bit size field at bits 28:26 (RP2350 datasheet, tables 379
/// and 380).
#[inline]
#[must_use]
pub const fn h3_nbits(word: u32) -> u32 {
    ((word >> 26) & 7) + 1
}

/// The `aq` (acquire) ordering bit of an atomic.
#[inline]
#[must_use]
pub const fn aq(word: u32) -> bool {
    word & (1 << 26) != 0
}

/// The `rl` (release) ordering bit of an atomic.
#[inline]
#[must_use]
pub const fn rl(word: u32) -> bool {
    word & (1 << 25) != 0
}

/// The I-type immediate, sign-extended.
#[inline]
#[must_use]
pub const fn imm_i(word: u32) -> i64 {
    (word as i32 as i64) >> 20
}

/// The S-type immediate, sign-extended.
#[inline]
#[must_use]
pub const fn imm_s(word: u32) -> i64 {
    (((word & 0xfe00_0000) as i32 as i64) >> 20) | ((word >> 7) & 0x1f) as i64
}

/// The B-type immediate, sign-extended. Always even.
#[inline]
#[must_use]
pub const fn imm_b(word: u32) -> i64 {
    let v = (((word >> 31) & 1) << 12)
        | (((word >> 25) & 0x3f) << 5)
        | (((word >> 8) & 0xf) << 1)
        | (((word >> 7) & 1) << 11);
    (((v << 19) as i32) >> 19) as i64
}

/// The U-type immediate: the top 20 bits, sign-extended from bit 31.
#[inline]
#[must_use]
pub const fn imm_u(word: u32) -> i64 {
    (word & 0xffff_f000) as i32 as i64
}

/// The J-type immediate, sign-extended. Always even.
#[inline]
#[must_use]
pub const fn imm_j(word: u32) -> i64 {
    let v = (((word >> 31) & 1) << 20)
        | (((word >> 21) & 0x3ff) << 1)
        | (((word >> 20) & 1) << 11)
        | (((word >> 12) & 0xff) << 12);
    (((v << 11) as i32) >> 11) as i64
}

/// Whether a halfword begins a 32-bit instruction rather than a compressed
/// one.
///
/// Volume I: an instruction is 16 bits wide unless its two lowest bits are
/// both set. Longer encodings exist in the specification but no ratified
/// extension uses them, so anything else is an illegal instruction here.
#[inline]
#[must_use]
pub const fn is_32bit(half: u16) -> bool {
    half & 3 == 3
}

// ---------------------------------------------------------------------------
// The C extension
// ---------------------------------------------------------------------------

/// One row of the compressed instruction description.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CInsn {
    /// Which compressed operation this is.
    pub op: COp,
    /// The bits of the 16-bit encoding that are fixed.
    pub mask: u16,
    /// What those bits must be.
    pub bits: u16,
    /// Which register widths it exists on.
    pub width: Width,
    /// Which of the compressed extensions it belongs to.
    pub ext: CExt,
}

/// Which extension a 16-bit encoding belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CExt {
    /// The `C` extension proper (`Zca`, and the float loads and stores).
    C,
    /// `Zcb`: byte and halfword loads and stores, extensions, `not`, `mul`.
    Zcb,
    /// `Zcmp`: push, pop and double move. It takes the encodings `C` gives
    /// the stack-relative double-precision store, so a core has one or the
    /// other.
    Zcmp,
}

impl CExt {
    /// The name as an ISA string spells it.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            CExt::C => "c",
            CExt::Zcb => "zcb",
            CExt::Zcmp => "zcmp",
        }
    }
}

/// Which of the `Zc` extensions beyond `C` a core decodes.
///
/// What [`expand_with`] and [`decode_compressed_with`] need to know and
/// [`expand`] does not: the same sixteen bits are `c.fsdsp` on a core with
/// `C` and `D` and `cm.push` on one with `Zcmp`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Zc {
    /// `Zcb` is implemented.
    pub zcb: bool,
    /// `Zcmp` is implemented.
    pub zcmp: bool,
}

impl Zc {
    /// `C` alone.
    pub const NONE: Zc = Zc {
        zcb: false,
        zcmp: false,
    };

    /// Both: what a Hazard3 decodes.
    pub const ALL: Zc = Zc {
        zcb: true,
        zcmp: true,
    };

    /// Whether a row of `ext` decodes under this selection.
    #[inline]
    #[must_use]
    pub const fn allows(self, ext: CExt) -> bool {
        match ext {
            CExt::C => true,
            CExt::Zcb => self.zcb,
            CExt::Zcmp => self.zcmp,
        }
    }
}

/// Declare the compressed operation enum and its table from one list of rows.
macro_rules! rvc {
    ($($mask:literal $bits:literal $op:ident $mn:literal $width:ident $ext:ident $summary:literal;)*) => {
        /// One compressed operation.
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
        #[non_exhaustive]
        pub enum COp {
            $(
                #[doc = $summary]
                $op,
            )*
        }

        impl COp {
            /// The assembler mnemonic.
            #[must_use]
            pub const fn mnemonic(self) -> &'static str {
                match self { $(COp::$op => $mn,)* }
            }

            /// A one-line description.
            #[must_use]
            pub const fn summary(self) -> &'static str {
                match self { $(COp::$op => $summary,)* }
            }

            /// Every compressed operation, in encoding order.
            pub const ALL: &'static [COp] = &[$(COp::$op,)*];
        }

        /// The compressed decode table.
        ///
        /// Order is load-bearing where two rows overlap: `c.addi16sp` is
        /// `c.lui` with `rd = x2`, and `c.jr`/`c.jalr` are `c.mv`/`c.add` with
        /// `rs2 = x0`, so the specific row is written first and [`decode_compressed`]
        /// takes the first match. The `Zcb` and `Zcmp` rows come first for the
        /// same reason: where one overlaps a `C` row it is the one a core
        /// that implements it decodes, and a core that does not skips it.
        pub static CTABLE: &[CInsn] = &[
            $(CInsn {
                op: COp::$op,
                mask: $mask,
                bits: $bits,
                width: Width::$width,
                ext: CExt::$ext,
            },)*
        ];
    };
}

rvc! {
    // -- Zcb (Zc 1.0.4, "Zcb") ------------------------------------------------
    0xfc03 0x8000 CLbu      "c.lbu"      Any  Zcb "load a zero-extended byte";
    0xfc43 0x8400 CLhu      "c.lhu"      Any  Zcb "load a zero-extended halfword";
    0xfc43 0x8440 CLh       "c.lh"       Any  Zcb "load a sign-extended halfword";
    0xfc03 0x8800 CSb       "c.sb"       Any  Zcb "store a byte";
    0xfc43 0x8c00 CSh       "c.sh"       Any  Zcb "store a halfword";
    0xfc7f 0x9c61 CZextB    "c.zext.b"   Any  Zcb "zero-extend the low byte in place";
    0xfc7f 0x9c65 CSextB    "c.sext.b"   Any  Zcb "sign-extend the low byte in place";
    0xfc7f 0x9c69 CZextH    "c.zext.h"   Any  Zcb "zero-extend the low halfword in place";
    0xfc7f 0x9c6d CSextH    "c.sext.h"   Any  Zcb "sign-extend the low halfword in place";
    0xfc7f 0x9c71 CZextW    "c.zext.w"   Rv64 Zcb "zero-extend the low word in place";
    0xfc7f 0x9c75 CNot      "c.not"      Any  Zcb "complement in place";
    0xfc63 0x9c41 CMul      "c.mul"      Any  Zcb "multiply in place";

    // -- Zcmp (Zc 1.0.4, "Zcmp") ----------------------------------------------
    0xff03 0xb802 CmPush    "cm.push"    Any  Zcmp "push ra and saved registers";
    0xff03 0xba02 CmPop     "cm.pop"     Any  Zcmp "pop ra and saved registers";
    0xff03 0xbc02 CmPopretz "cm.popretz" Any  Zcmp "pop, zero a0 and return";
    0xff03 0xbe02 CmPopret  "cm.popret"  Any  Zcmp "pop and return";
    0xfc63 0xac22 CmMvsa01  "cm.mvsa01"  Any  Zcmp "copy a0 and a1 into two saved registers";
    0xfc63 0xac62 CmMva01s  "cm.mva01s"  Any  Zcmp "copy two saved registers into a0 and a1";

    // -- quadrant 0 ---------------------------------------------------------
    0xe003 0x0000 CAddi4spn "c.addi4spn" Any  C "add a scaled immediate to the stack pointer";
    0xe003 0x2000 CFld      "c.fld"      Any  C "load a double";
    0xe003 0x4000 CLw       "c.lw"       Any  C "load a word";
    0xe003 0x6000 CFlw      "c.flw"      Rv32 C "load a single";
    0xe003 0x6000 CLd       "c.ld"       Rv64 C "load a doubleword";
    0xe003 0xa000 CFsd      "c.fsd"      Any  C "store a double";
    0xe003 0xc000 CSw       "c.sw"       Any  C "store a word";
    0xe003 0xe000 CFsw      "c.fsw"      Rv32 C "store a single";
    0xe003 0xe000 CSd       "c.sd"       Rv64 C "store a doubleword";

    // -- quadrant 1 ---------------------------------------------------------
    0xe003 0x0001 CAddi     "c.addi"     Any  C "add an immediate in place";
    0xe003 0x2001 CJal      "c.jal"      Rv32 C "jump and link to x1";
    0xe003 0x2001 CAddiw    "c.addiw"    Rv64 C "add an immediate to a word in place";
    0xe003 0x4001 CLi       "c.li"       Any  C "load an immediate";
    0xef83 0x6101 CAddi16sp "c.addi16sp" Any  C "add a scaled immediate to the stack pointer in place";
    0xe003 0x6001 CLui      "c.lui"      Any  C "load an upper immediate";
    0xec03 0x8001 CSrli     "c.srli"     Any  C "shift right logical in place";
    0xec03 0x8401 CSrai     "c.srai"     Any  C "shift right arithmetic in place";
    0xec03 0x8801 CAndi     "c.andi"     Any  C "AND with an immediate in place";
    0xfc63 0x8c01 CSub      "c.sub"      Any  C "subtract in place";
    0xfc63 0x8c21 CXor      "c.xor"      Any  C "exclusive-OR in place";
    0xfc63 0x8c41 COr       "c.or"       Any  C "OR in place";
    0xfc63 0x8c61 CAnd      "c.and"      Any  C "AND in place";
    0xfc63 0x9c01 CSubw     "c.subw"     Rv64 C "subtract words in place";
    0xfc63 0x9c21 CAddw     "c.addw"     Rv64 C "add words in place";
    0xe003 0xa001 CJ        "c.j"        Any  C "jump";
    0xe003 0xc001 CBeqz     "c.beqz"     Any  C "branch if zero";
    0xe003 0xe001 CBnez     "c.bnez"     Any  C "branch if not zero";

    // -- quadrant 2 ---------------------------------------------------------
    0xe003 0x0002 CSlli     "c.slli"     Any  C "shift left logical in place";
    0xe003 0x2002 CFldsp    "c.fldsp"    Any  C "load a double from the stack";
    0xe003 0x4002 CLwsp     "c.lwsp"     Any  C "load a word from the stack";
    0xe003 0x6002 CFlwsp    "c.flwsp"    Rv32 C "load a single from the stack";
    0xe003 0x6002 CLdsp     "c.ldsp"     Rv64 C "load a doubleword from the stack";
    0xf07f 0x8002 CJr       "c.jr"       Any  C "jump to a register";
    0xf003 0x8002 CMv       "c.mv"       Any  C "copy a register";
    0xffff 0x9002 CEbreak   "c.ebreak"   Any  C "return control to the debugger";
    0xf07f 0x9002 CJalr     "c.jalr"     Any  C "jump to a register and link to x1";
    0xf003 0x9002 CAdd      "c.add"      Any  C "add in place";
    0xe003 0xa002 CFsdsp    "c.fsdsp"    Any  C "store a double to the stack";
    0xe003 0xc002 CSwsp     "c.swsp"     Any  C "store a word to the stack";
    0xe003 0xe002 CFswsp    "c.fswsp"    Rv32 C "store a single to the stack";
    0xe003 0xe002 CSdsp     "c.sdsp"     Rv64 C "store a doubleword to the stack";
}

/// Decode a compressed instruction of the `C` extension, or `None` if nothing
/// matches.
#[must_use]
pub fn decode_compressed(half: u16, xlen: Xlen) -> Option<&'static CInsn> {
    decode_compressed_with(half, xlen, Zc::NONE)
}

/// Decode a compressed instruction on a core that implements `zc` as well as
/// `C`, or `None` if nothing matches.
#[must_use]
pub fn decode_compressed_with(half: u16, xlen: Xlen, zc: Zc) -> Option<&'static CInsn> {
    // The all-zero halfword is defined as permanently illegal, which is what
    // makes a run into zeroed memory stop rather than execute.
    if half == 0 {
        return None;
    }
    CTABLE
        .iter()
        .find(|c| half & c.mask == c.bits && c.width.allows(xlen) && zc.allows(c.ext))
}

/// The registers a `Zcmp` push or pop names, lowest-numbered first, for the
/// four-bit `rlist` field — or `None` for the reserved values below 4.
///
/// Zc 1.0.4, "Zcmp": 4 is `{ra}`, 5 `{ra, s0}`, and each value above adds the
/// next saved register, except that 15 adds both `s10` and `s11` — there is no
/// encoding for `{ra, s0-s10}`.
#[must_use]
pub const fn zcmp_registers(rlist: u32) -> Option<&'static [u8]> {
    /// `ra`, then `s0`..`s11` by register number.
    const LIST: [u8; 13] = [1, 8, 9, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27];
    let n = match rlist {
        4..=14 => rlist as usize - 3,
        15 => 13,
        _ => return None,
    };
    Some(LIST.split_at(n).0)
}

/// How far a `Zcmp` push or pop moves the stack pointer, in bytes: the
/// frame the register list needs rounded up to sixteen, plus sixteen times
/// the two-bit `spimm` field.
///
/// Zc 1.0.4's `stack_adj_base` table, which is that rounding written out:
/// 16, 32, 48 or 64 on RV32 and 16 to 112 on RV64.
#[must_use]
pub const fn zcmp_stack_adj(rlist: u32, spimm: u32, xlen: Xlen) -> u64 {
    let count: u64 = match rlist {
        15 => 13,
        n => n.saturating_sub(3) as u64,
    };
    let bytes: u64 = match xlen {
        Xlen::Rv32 => 4,
        Xlen::Rv64 => 8,
    };
    (count * bytes).div_ceil(16) * 16 + (spimm as u64 & 3) * 16
}

/// The `rlist` field of an expanded `Zcmp` push or pop ([`ZCMP_OPCODE`]).
#[inline]
#[must_use]
pub const fn zcmp_rlist(word: u32) -> u32 {
    (word >> 20) & 15
}

/// The `spimm` field of an expanded `Zcmp` push or pop.
#[inline]
#[must_use]
pub const fn zcmp_spimm(word: u32) -> u32 {
    (word >> 18) & 3
}

/// The two saved registers an expanded `cm.mvsa01` or `cm.mva01s` names, as
/// register numbers: `r1s'` and `r2s'`.
///
/// The three-bit fields count `s0`, `s1`, then `s2`..`s7`, which are not
/// consecutive register numbers.
#[inline]
#[must_use]
pub const fn zcmp_sregs(word: u32) -> (u32, u32) {
    const fn sreg(field: u32) -> u32 {
        let field = field & 7;
        if field < 2 { field + 8 } else { field + 16 }
    }
    (sreg(word >> 23), sreg(word >> 18))
}

/// A three-bit compressed register field, which names `x8`..`x15`.
#[inline]
const fn creg(field: u16) -> u32 {
    (field & 7) as u32 + 8
}

/// The `rd'`/`rs1'` field at bits 9:7.
#[inline]
const fn crs1(half: u16) -> u32 {
    creg(half >> 7)
}

/// The `rd'`/`rs2'` field at bits 4:2.
#[inline]
const fn crs2(half: u16) -> u32 {
    creg(half >> 2)
}

/// The full five-bit register field at bits 11:7.
#[inline]
const fn cwide_rd(half: u16) -> u32 {
    ((half >> 7) & 31) as u32
}

/// The full five-bit register field at bits 6:2.
#[inline]
const fn cwide_rs2(half: u16) -> u32 {
    ((half >> 2) & 31) as u32
}

/// Sign-extend `value` from bit `bit`.
#[inline]
const fn sext(value: u32, bit: u32) -> i64 {
    let shift = 63 - bit;
    (((value as u64) << shift) as i64) >> shift
}

/// Reassemble an I-type instruction.
const fn make_i(opcode: u32, rd: u32, funct3: u32, rs1: u32, imm: i64) -> u32 {
    opcode | (rd << 7) | (funct3 << 12) | (rs1 << 15) | (((imm as u64) as u32 & 0xfff) << 20)
}

/// Reassemble an S-type instruction.
const fn make_s(opcode: u32, funct3: u32, rs1: u32, rs2: u32, imm: i64) -> u32 {
    let imm = (imm as u64) as u32;
    opcode
        | ((imm & 0x1f) << 7)
        | (funct3 << 12)
        | (rs1 << 15)
        | (rs2 << 20)
        | (((imm >> 5) & 0x7f) << 25)
}

/// Reassemble an R-type instruction.
const fn make_r(opcode: u32, rd: u32, funct3: u32, rs1: u32, rs2: u32, funct7: u32) -> u32 {
    opcode | (rd << 7) | (funct3 << 12) | (rs1 << 15) | (rs2 << 20) | (funct7 << 25)
}

/// Reassemble a B-type instruction.
const fn make_b(opcode: u32, funct3: u32, rs1: u32, rs2: u32, imm: i64) -> u32 {
    let imm = (imm as u64) as u32;
    opcode
        | (((imm >> 11) & 1) << 7)
        | (((imm >> 1) & 0xf) << 8)
        | (funct3 << 12)
        | (rs1 << 15)
        | (rs2 << 20)
        | (((imm >> 5) & 0x3f) << 25)
        | (((imm >> 12) & 1) << 31)
}

/// Reassemble a J-type instruction.
const fn make_j(opcode: u32, rd: u32, imm: i64) -> u32 {
    let imm = (imm as u64) as u32;
    opcode
        | (rd << 7)
        | (((imm >> 12) & 0xff) << 12)
        | (((imm >> 11) & 1) << 20)
        | (((imm >> 1) & 0x3ff) << 21)
        | (((imm >> 20) & 1) << 31)
}

/// Reassemble a U-type instruction.
const fn make_u(opcode: u32, rd: u32, imm: i64) -> u32 {
    opcode | (rd << 7) | (((imm as u64) as u32) & 0xffff_f000)
}

/// Expand a compressed instruction into the 32-bit instruction it aliases.
///
/// Volume I, "Compressed Instruction Formats": *every* RVC instruction is
/// defined as expanding to exactly one base instruction, so this function is
/// the complete semantics of the `C` extension. The interpreter therefore has
/// no compressed-instruction code path at all, which is one fewer place for
/// the two to disagree.
///
/// `None` means the encoding is reserved — `c.addi4spn` with a zero immediate,
/// `c.lui` with a zero immediate, `c.jr` with `rs1 = x0`, `c.addiw` with
/// `rd = x0`, a stack load into `x0`, or a shift by 32 or more on RV32 — all of
/// which raise an illegal-instruction exception.
#[must_use]
pub fn expand(half: u16, xlen: Xlen) -> Option<u32> {
    expand_with(half, xlen, Zc::NONE)
}

/// [`expand`], on a core that implements `zc` as well as `C`.
///
/// A `Zcb` instruction expands to the base, `M` or `Zbb` instruction it
/// aliases, so the extension that instruction needs is checked where every
/// other is. A `Zcmp` instruction expands to its own row under
/// [`ZCMP_OPCODE`], because it aliases nothing.
#[must_use]
pub fn expand_with(half: u16, xlen: Xlen, zc: Zc) -> Option<u32> {
    let insn = decode_compressed_with(half, xlen, zc)?;
    let h = half as u32;
    // Immediate scrambles, transcribed from the RVC format figures. Each one
    // is named for the instruction group that uses it.
    let bit = |n: u32| (h >> n) & 1;
    let bits = |hi: u32, lo: u32| (h >> lo) & ((1 << (hi - lo + 1)) - 1);

    let word = match insn.op {
        // Zc 1.0.4: `uimm[0|1]` at bits 6:5 for the byte forms, `uimm[1]` at
        // bit 5 for the halfword ones.
        COp::CLbu => {
            let imm = (bit(5) << 1) | bit(6);
            make_i(0x03, crs2(half), 4, crs1(half), i64::from(imm))
        }
        COp::CLhu | COp::CLh => {
            let funct3 = if insn.op == COp::CLhu { 5 } else { 1 };
            make_i(0x03, crs2(half), funct3, crs1(half), i64::from(bit(5) << 1))
        }
        COp::CSb => {
            let imm = (bit(5) << 1) | bit(6);
            make_s(0x23, 0, crs1(half), crs2(half), i64::from(imm))
        }
        COp::CSh => make_s(0x23, 1, crs1(half), crs2(half), i64::from(bit(5) << 1)),
        COp::CZextB => make_i(0x13, crs1(half), 7, crs1(half), 0xff),
        // `sext.b`, `sext.h` (Zbb): funct12 in the immediate field.
        COp::CSextB => make_i(0x13, crs1(half), 1, crs1(half), 0x604),
        COp::CSextH => make_i(0x13, crs1(half), 1, crs1(half), 0x605),
        // `zext.h` (Zbb) is `pack`/`packw` with a zero second operand.
        COp::CZextH => {
            let opcode = if matches!(xlen, Xlen::Rv32) {
                0x33
            } else {
                0x3b
            };
            make_r(opcode, crs1(half), 4, crs1(half), 0, 0x04)
        }
        // `add.uw rd, rd, x0` (Zba).
        COp::CZextW => make_r(0x3b, crs1(half), 0, crs1(half), 0, 0x04),
        COp::CNot => make_i(0x13, crs1(half), 4, crs1(half), -1),
        COp::CMul => make_r(0x33, crs1(half), 0, crs1(half), crs2(half), 0x01),
        COp::CmPush | COp::CmPop | COp::CmPopretz | COp::CmPopret => {
            // `rlist` values below 4 are reserved (on RV32E-less cores, all
            // of them).
            if bits(7, 4) < 4 {
                return None;
            }
            (h << 16) | ZCMP_OPCODE
        }
        COp::CmMvsa01 | COp::CmMva01s => {
            // Zc 1.0.4: `cm.mvsa01` with `r1s' == r2s'` is reserved, as the
            // two copies would land in one register.
            if insn.op == COp::CmMvsa01 && bits(9, 7) == bits(4, 2) {
                return None;
            }
            (h << 16) | ZCMP_OPCODE
        }
        COp::CAddi4spn => {
            let imm = (bits(12, 11) << 4) | (bits(10, 7) << 6) | (bit(6) << 2) | (bit(5) << 3);
            if imm == 0 {
                return None;
            }
            make_i(0x13, crs2(half), 0, 2, i64::from(imm))
        }
        COp::CFld => {
            let imm = (bits(12, 10) << 3) | (bits(6, 5) << 6);
            make_i(0x07, crs2(half), 3, crs1(half), i64::from(imm))
        }
        COp::CLw => {
            let imm = (bits(12, 10) << 3) | (bit(6) << 2) | (bit(5) << 6);
            make_i(0x03, crs2(half), 2, crs1(half), i64::from(imm))
        }
        COp::CFlw => {
            let imm = (bits(12, 10) << 3) | (bit(6) << 2) | (bit(5) << 6);
            make_i(0x07, crs2(half), 2, crs1(half), i64::from(imm))
        }
        COp::CLd => {
            let imm = (bits(12, 10) << 3) | (bits(6, 5) << 6);
            make_i(0x03, crs2(half), 3, crs1(half), i64::from(imm))
        }
        COp::CFsd => {
            let imm = (bits(12, 10) << 3) | (bits(6, 5) << 6);
            make_s(0x27, 3, crs1(half), crs2(half), i64::from(imm))
        }
        COp::CSw => {
            let imm = (bits(12, 10) << 3) | (bit(6) << 2) | (bit(5) << 6);
            make_s(0x23, 2, crs1(half), crs2(half), i64::from(imm))
        }
        COp::CFsw => {
            let imm = (bits(12, 10) << 3) | (bit(6) << 2) | (bit(5) << 6);
            make_s(0x27, 2, crs1(half), crs2(half), i64::from(imm))
        }
        COp::CSd => {
            let imm = (bits(12, 10) << 3) | (bits(6, 5) << 6);
            make_s(0x23, 3, crs1(half), crs2(half), i64::from(imm))
        }
        COp::CAddi => {
            let imm = sext((bit(12) << 5) | bits(6, 2), 5);
            let rd = cwide_rd(half);
            make_i(0x13, rd, 0, rd, imm)
        }
        COp::CJal => make_j(0x6f, 1, cj_offset(h)),
        COp::CAddiw => {
            let rd = cwide_rd(half);
            if rd == 0 {
                return None;
            }
            let imm = sext((bit(12) << 5) | bits(6, 2), 5);
            make_i(0x1b, rd, 0, rd, imm)
        }
        COp::CLi => {
            let imm = sext((bit(12) << 5) | bits(6, 2), 5);
            make_i(0x13, cwide_rd(half), 0, 0, imm)
        }
        COp::CAddi16sp => {
            let imm = sext(
                (bit(12) << 9) | (bit(6) << 4) | (bit(5) << 6) | (bits(4, 3) << 7) | (bit(2) << 5),
                9,
            );
            if imm == 0 {
                return None;
            }
            make_i(0x13, 2, 0, 2, imm)
        }
        COp::CLui => {
            let imm = sext((bit(12) << 17) | (bits(6, 2) << 12), 17);
            if imm == 0 {
                return None;
            }
            make_u(0x37, cwide_rd(half), imm)
        }
        COp::CSrli | COp::CSrai => {
            let shamt = (bit(12) << 5) | bits(6, 2);
            if xlen == Xlen::Rv32 && shamt >= 32 {
                return None;
            }
            let rd = crs1(half);
            // SRAI is funct6 = 010000, which is bits 31:26 — so the funct7
            // field the R-type builder takes is 0100000, and shamt[5] is the
            // bit below it.
            let funct7 = if insn.op == COp::CSrai { 0x20 } else { 0 };
            make_r(0x13, rd, 5, rd, shamt & 31, funct7 | (shamt >> 5))
        }
        COp::CAndi => {
            let imm = sext((bit(12) << 5) | bits(6, 2), 5);
            let rd = crs1(half);
            make_i(0x13, rd, 7, rd, imm)
        }
        COp::CSub => make_r(0x33, crs1(half), 0, crs1(half), crs2(half), 0x20),
        COp::CXor => make_r(0x33, crs1(half), 4, crs1(half), crs2(half), 0),
        COp::COr => make_r(0x33, crs1(half), 6, crs1(half), crs2(half), 0),
        COp::CAnd => make_r(0x33, crs1(half), 7, crs1(half), crs2(half), 0),
        COp::CSubw => make_r(0x3b, crs1(half), 0, crs1(half), crs2(half), 0x20),
        COp::CAddw => make_r(0x3b, crs1(half), 0, crs1(half), crs2(half), 0),
        COp::CJ => make_j(0x6f, 0, cj_offset(h)),
        COp::CBeqz | COp::CBnez => {
            let imm = sext(
                (bit(12) << 8)
                    | (bits(11, 10) << 3)
                    | (bits(6, 5) << 6)
                    | (bits(4, 3) << 1)
                    | (bit(2) << 5),
                8,
            );
            let funct3 = if insn.op == COp::CBeqz { 0 } else { 1 };
            make_b(0x63, funct3, crs1(half), 0, imm)
        }
        COp::CSlli => {
            let shamt = (bit(12) << 5) | bits(6, 2);
            if xlen == Xlen::Rv32 && shamt >= 32 {
                return None;
            }
            let rd = cwide_rd(half);
            make_i(0x13, rd, 1, rd, i64::from(shamt))
        }
        COp::CFldsp => {
            let imm = (bit(12) << 5) | (bits(6, 5) << 3) | (bits(4, 2) << 6);
            make_i(0x07, cwide_rd(half), 3, 2, i64::from(imm))
        }
        COp::CLwsp => {
            let rd = cwide_rd(half);
            if rd == 0 {
                return None;
            }
            let imm = (bit(12) << 5) | (bits(6, 4) << 2) | (bits(3, 2) << 6);
            make_i(0x03, rd, 2, 2, i64::from(imm))
        }
        COp::CFlwsp => {
            let imm = (bit(12) << 5) | (bits(6, 4) << 2) | (bits(3, 2) << 6);
            make_i(0x07, cwide_rd(half), 2, 2, i64::from(imm))
        }
        COp::CLdsp => {
            let rd = cwide_rd(half);
            if rd == 0 {
                return None;
            }
            let imm = (bit(12) << 5) | (bits(6, 5) << 3) | (bits(4, 2) << 6);
            make_i(0x03, rd, 3, 2, i64::from(imm))
        }
        COp::CJr => {
            let rs1 = cwide_rd(half);
            if rs1 == 0 {
                return None;
            }
            make_i(0x67, 0, 0, rs1, 0)
        }
        COp::CMv => make_r(0x33, cwide_rd(half), 0, 0, cwide_rs2(half), 0),
        COp::CEbreak => 0x0010_0073,
        COp::CJalr => make_i(0x67, 1, 0, cwide_rd(half), 0),
        COp::CAdd => {
            let rd = cwide_rd(half);
            make_r(0x33, rd, 0, rd, cwide_rs2(half), 0)
        }
        COp::CFsdsp => {
            let imm = (bits(12, 10) << 3) | (bits(9, 7) << 6);
            make_s(0x27, 3, 2, cwide_rs2(half), i64::from(imm))
        }
        COp::CSwsp => {
            let imm = (bits(12, 9) << 2) | (bits(8, 7) << 6);
            make_s(0x23, 2, 2, cwide_rs2(half), i64::from(imm))
        }
        COp::CFswsp => {
            let imm = (bits(12, 9) << 2) | (bits(8, 7) << 6);
            make_s(0x27, 2, 2, cwide_rs2(half), i64::from(imm))
        }
        COp::CSdsp => {
            let imm = (bits(12, 10) << 3) | (bits(9, 7) << 6);
            make_s(0x23, 3, 2, cwide_rs2(half), i64::from(imm))
        }
    };
    Some(word)
}

/// The `CJ` format's scrambled jump offset.
const fn cj_offset(h: u32) -> i64 {
    let v = (((h >> 12) & 1) << 11)
        | (((h >> 11) & 1) << 4)
        | (((h >> 9) & 3) << 8)
        | (((h >> 8) & 1) << 10)
        | (((h >> 7) & 1) << 6)
        | (((h >> 6) & 1) << 7)
        | (((h >> 3) & 7) << 1)
        | (((h >> 2) & 1) << 5);
    sext(v, 11)
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec::Vec;

    #[test]
    fn the_index_covers_every_row() {
        // Every row must be reachable through its opcode bucket, or an
        // instruction silently stops decoding.
        for (i, insn) in TABLE.iter().enumerate() {
            let (first, last) = INDEX[(insn.bits & 0x7f) as usize];
            assert!(
                (first as usize..last as usize).contains(&i),
                "{} is outside its bucket",
                insn.op.mnemonic()
            );
        }
    }

    #[test]
    fn every_row_fixes_its_opcode() {
        for insn in TABLE {
            assert_eq!(
                insn.mask & 0x7f,
                0x7f,
                "{} does not fix its opcode field",
                insn.op.mnemonic()
            );
            assert_eq!(
                insn.bits & !insn.mask,
                0,
                "{} has match bits outside its mask",
                insn.op.mnemonic()
            );
        }
    }

    #[test]
    fn no_two_rows_are_ambiguous_at_the_same_width() {
        // Two rows may share bits only if the first one listed is strictly
        // more specific — that is the ordering `decode` relies on.
        for (i, a) in TABLE.iter().enumerate() {
            for b in &TABLE[i + 1..] {
                let common = a.mask & b.mask;
                if a.bits & common != b.bits & common {
                    continue;
                }
                let overlap_width = matches!((a.width, b.width), (Width::Any, _) | (_, Width::Any))
                    || a.width == b.width;
                assert!(
                    !overlap_width || a.mask & !b.mask != 0,
                    "{} and {} are ambiguous",
                    a.op.mnemonic(),
                    b.op.mnemonic()
                );
            }
        }
    }

    #[test]
    fn mnemonics_are_unique() {
        // At one width: `rev8` and `zext.h` are each one mnemonic with a
        // different encoding on RV32 and on RV64, which is two rows.
        for xlen in [Xlen::Rv32, Xlen::Rv64] {
            let mut seen: Vec<&str> = TABLE
                .iter()
                .filter(|i| i.width.allows(xlen))
                .map(|i| i.op.mnemonic())
                .collect();
            seen.sort_unstable();
            let before = seen.len();
            seen.dedup();
            assert_eq!(before, seen.len(), "a mnemonic is used twice on {xlen}");
        }
    }

    #[test]
    fn decodes_the_canonical_encodings() {
        // Hand-assembled from the Volume I format figures.
        let add = 0x00c5_8533; // add a0, a1, a2
        let insn = decode(add, Xlen::Rv64).unwrap();
        assert_eq!(insn.op, Op::Add);
        assert_eq!(rd(add), 10);
        assert_eq!(rs1(add), 11);
        assert_eq!(rs2(add), 12);

        let addi = 0xffb5_0513; // addi a0, a0, -5
        assert_eq!(decode(addi, Xlen::Rv64).unwrap().op, Op::Addi);
        assert_eq!(imm_i(addi), -5);

        let lw = 0x0080_a503; // lw a0, 8(ra)
        assert_eq!(decode(lw, Xlen::Rv64).unwrap().op, Op::Lw);
        assert_eq!(imm_i(lw), 8);

        let sw = 0x00b1_2423; // sw a1, 8(sp)
        assert_eq!(decode(sw, Xlen::Rv64).unwrap().op, Op::Sw);
        assert_eq!(imm_s(sw), 8);

        assert_eq!(decode(0x0000_0073, Xlen::Rv64).unwrap().op, Op::Ecall);
        assert_eq!(decode(0x0010_0073, Xlen::Rv64).unwrap().op, Op::Ebreak);
        assert_eq!(decode(0x3020_0073, Xlen::Rv64).unwrap().op, Op::Mret);
        assert_eq!(decode(0x1020_0073, Xlen::Rv64).unwrap().op, Op::Sret);
        assert_eq!(decode(0x1050_0073, Xlen::Rv64).unwrap().op, Op::Wfi);
        assert_eq!(decode(0x1200_0073, Xlen::Rv64).unwrap().op, Op::SfenceVma);
        // A CSR access and a SYSTEM instruction share an opcode.
        assert_eq!(decode(0x3400_2573, Xlen::Rv64).unwrap().op, Op::Csrrs);
        assert_eq!(csr(0x3400_2573), 0x340);
    }

    #[test]
    fn the_word_instructions_are_rv64_only() {
        assert_eq!(decode(0x0000_001b, Xlen::Rv64).unwrap().op, Op::Addiw);
        assert!(decode(0x0000_001b, Xlen::Rv32).is_none());
        assert_eq!(decode(0x0000_3003, Xlen::Rv64).unwrap().op, Op::Ld);
        assert!(decode(0x0000_3003, Xlen::Rv32).is_none());
    }

    #[test]
    fn branch_and_jump_immediates_are_signed_and_even() {
        // beq a0, a1, -4  => the offset scramble must round-trip.
        let word = make_b(0x63, 0, 10, 11, -4);
        assert_eq!(decode(word, Xlen::Rv64).unwrap().op, Op::Beq);
        assert_eq!(imm_b(word), -4);
        for offset in [-4096, -2, 0, 2, 4094] {
            assert_eq!(imm_b(make_b(0x63, 0, 1, 2, offset)), offset);
        }
        for offset in [-1_048_576, -2, 0, 2, 1_048_574] {
            assert_eq!(imm_j(make_j(0x6f, 1, offset)), offset);
        }
    }

    #[test]
    fn compressed_expansions_match_their_base_instructions() {
        // c.addi a0, 1  ->  addi a0, a0, 1
        let word = expand(0x0505, Xlen::Rv64).unwrap();
        assert_eq!(decode(word, Xlen::Rv64).unwrap().op, Op::Addi);
        assert_eq!(rd(word), 10);
        assert_eq!(rs1(word), 10);
        assert_eq!(imm_i(word), 1);

        // c.nop
        assert_eq!(expand(0x0001, Xlen::Rv64).unwrap(), 0x0000_0013);
        // c.ebreak
        assert_eq!(expand(0x9002, Xlen::Rv64).unwrap(), 0x0010_0073);
        // c.jr ra  ->  jalr x0, 0(ra)
        let word = expand(0x8082, Xlen::Rv64).unwrap();
        assert_eq!(decode(word, Xlen::Rv64).unwrap().op, Op::Jalr);
        assert_eq!(rd(word), 0);
        assert_eq!(rs1(word), 1);
        // c.mv a0, a1  ->  add a0, x0, a1
        let word = expand(0x852e, Xlen::Rv64).unwrap();
        assert_eq!(rd(word), 10);
        assert_eq!(rs1(word), 0);
        assert_eq!(rs2(word), 11);
    }

    #[test]
    fn compressed_shifts_expand_to_the_right_funct6() {
        // c.srai a1, 7 — the encoding that catches a funct6/funct7 mix-up,
        // because c.srli with the same shamt is a valid instruction too.
        let word = expand(0x859d, Xlen::Rv64).unwrap();
        assert_eq!(decode(word, Xlen::Rv64).unwrap().op, Op::Srai);
        assert_eq!(rd(word), 11);
        assert_eq!(rs1(word), 11);
        assert_eq!(shamt(word), 7);
        // c.srli a1, 7
        let word = expand(0x819d, Xlen::Rv64).unwrap();
        assert_eq!(decode(word, Xlen::Rv64).unwrap().op, Op::Srli);
        assert_eq!(shamt(word), 7);
        // A shift of 32 or more sets shamt[5], which lives inside funct7.
        let word = expand(0x9081, Xlen::Rv64).unwrap();
        assert_eq!(decode(word, Xlen::Rv64).unwrap().op, Op::Srli);
        assert_eq!(shamt(word), 32);
    }

    #[test]
    fn reserved_compressed_encodings_are_rejected() {
        assert!(expand(0x0000, Xlen::Rv64).is_none(), "the zero halfword");
        assert!(expand(0x8002, Xlen::Rv64).is_none(), "c.jr x0");
        // c.addi4spn with a zero immediate.
        assert!(expand(0x0008, Xlen::Rv64).is_none());
        // c.lui with a zero immediate: rd = a0, imm = 0.
        assert!(expand(0x6501 & !0x107c, Xlen::Rv64).is_none());
    }

    #[test]
    fn the_stack_pointer_forms_scale_their_offsets() {
        // c.addi4spn a0, sp, 8  (nzuimm[3] is bit 5 of the encoding)
        let word = expand(0x0028, Xlen::Rv64).unwrap();
        assert_eq!(rd(word), 10);
        assert_eq!(rs1(word), 2);
        assert_eq!(imm_i(word), 8);
        // The same field one bit over is nzuimm[2] = 4.
        assert_eq!(imm_i(expand(0x0048, Xlen::Rv64).unwrap()), 4);
        // c.addi16sp 16
        let word = expand(0x6141, Xlen::Rv64).unwrap();
        assert_eq!(rd(word), 2);
        assert_eq!(rs1(word), 2);
        assert_eq!(imm_i(word), 16);
    }

    #[test]
    fn quadrant_zero_and_two_disagree_by_width() {
        // 0x6000-family: c.flw on RV32, c.ld on RV64.
        assert_eq!(decode_compressed(0x6108, Xlen::Rv32).unwrap().op, COp::CFlw);
        assert_eq!(decode_compressed(0x6108, Xlen::Rv64).unwrap().op, COp::CLd);
    }

    #[test]
    fn thirty_two_bit_encodings_are_recognised_by_their_low_bits() {
        assert!(is_32bit(0x0033));
        assert!(!is_32bit(0x0001));
        assert!(!is_32bit(0x4000));
    }

    /// The same row, compared by identity rather than by value.
    fn same(a: Option<&'static Insn>, b: Option<&'static Insn>) -> bool {
        match (a, b) {
            (None, None) => true,
            (Some(a), Some(b)) => core::ptr::eq(a, b),
            _ => false,
        }
    }

    #[test]
    fn the_memo_expands_every_halfword_as_the_table_does() {
        // All 65 536 of them, on both widths, in one memo — sixty-four times
        // its size, so every slot is evicted over and over — and each asked
        // twice, so both the fill and the hit are checked.
        let mut memo = DecodeCache::new();
        for xlen in [Xlen::Rv64, Xlen::Rv32, Xlen::Rv64] {
            for half in 0..=u16::MAX {
                assert_eq!(memo.expand(half, xlen), expand(half, xlen), "{half:#06x}");
                assert_eq!(memo.expand(half, xlen), expand(half, xlen), "{half:#06x}");
            }
        }
    }

    #[test]
    fn the_memo_decodes_words_as_the_table_does() {
        // Every row's own encoding with its free bits walked, every expansion
        // of a compressed instruction, and a run of words that are nothing —
        // interleaved with halfwords, which share the slots.
        let mut memo = DecodeCache::new();
        let mut words: Vec<u32> = Vec::new();
        for insn in TABLE {
            for free in [0u32, 0x5555_5555, 0xaaaa_aaaa, u32::MAX, 0x0123_4567] {
                words.push(insn.bits | (free & !insn.mask));
            }
        }
        for half in (0..=u16::MAX).step_by(7) {
            if let Some(word) = expand(half, Xlen::Rv64) {
                words.push(word);
            }
        }
        for n in 0..4096u32 {
            words.push(n.wrapping_mul(0x9e37_79b9) | 3);
        }
        for xlen in [Xlen::Rv64, Xlen::Rv32] {
            for (n, word) in words.iter().copied().enumerate() {
                assert!(
                    same(memo.decode(word, xlen), decode(word, xlen)),
                    "{word:#010x} on {xlen:?}"
                );
                let half = (n as u16).wrapping_mul(0x9e37);
                assert_eq!(memo.expand(half, xlen), expand(half, xlen));
                assert!(
                    same(memo.decode(word, xlen), decode(word, xlen)),
                    "{word:#010x} on {xlen:?}, asked again"
                );
            }
        }
    }
}
