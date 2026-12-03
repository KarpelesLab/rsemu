//! Tests for what the RP2350's Hazard3 adds to the core: the bit-manipulation
//! and code-size extensions, the Hazard3 custom extensions and CSRs, the
//! Xh3irq interrupt controller, its PMP, and its instruction timings.
//!
//! Every encoding here is what GNU `as` 2.44 assembles for the mnemonic with
//! `-march=rv32imac_zba_zbb_zbs_zbkb_zcb_zcmp` (or the `rv64` equivalent) —
//! the tool used as a black box, so that a field put in the wrong place shows
//! up as a disagreement with a second reading of the specification rather
//! than as two copies of one mistake. The expected *results* in
//! [`BITMANIP`] were computed from the specifications' pseudo-code by a
//! separate script, not by this crate.

use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::core::device::{Device, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, Value};
use crate::core::space::{AddressSpace, RamStore, Region};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

use super::csr::{Part, Priv, cause, irq, meicontext, num, status};
use super::isa::{self, Op, Xlen, Zc};
use super::{CLASS, Config, Hart, disasm};

/// Where the test programs live: SRAM's address on the part.
const BASE: u64 = 0x2000_0000;
const RAM_SIZE: u64 = 0x1_0000;
/// Where [`H3::aside`] runs its one instruction.
const SCRATCH: u64 = BASE + 0xf000;

/// A Hazard3 with RAM at [`BASE`] and a program — 16-bit parcels — loaded.
struct H3 {
    hart: Hart,
    ram: Arc<RamStore>,
}

/// Split 32-bit instructions into the parcels [`H3::new`] takes.
fn words(program: &[u32]) -> Vec<u16> {
    program
        .iter()
        .flat_map(|w| [*w as u16, (*w >> 16) as u16])
        .collect()
}

impl H3 {
    fn with(cfg: Config, parcels: &[u16]) -> H3 {
        let ram = Arc::new(RamStore::new(RAM_SIZE));
        for (n, half) in parcels.iter().enumerate() {
            for (k, byte) in half.to_le_bytes().iter().enumerate() {
                ram.write_u8(n as u64 * 2 + k as u64, *byte).unwrap();
            }
        }
        let space = AddressSpace::new("mem", 32);
        space
            .topology()
            .map(Region::ram("ram", Arc::clone(&ram)), BASE)
            .unwrap();
        let hart = Hart::new(cfg.with_reset_vector(BASE));
        hart.attach_space(Arc::new(space));
        H3 { hart, ram }
    }

    fn new(parcels: &[u16]) -> H3 {
        H3::with(Config::hazard3(), parcels)
    }

    fn steps(&self, n: usize) -> u64 {
        (0..n).map(|_| self.hart.step()).sum()
    }

    /// A register as the guest sees it: 32 bits.
    fn x(&self, reg: u32) -> u32 {
        self.hart.x(reg) as u32
    }

    fn word(&self, addr: u64) -> u32 {
        let mut v = 0u32;
        for k in 0..4 {
            v |= u32::from(self.ram.read_u8(addr - BASE + k).unwrap()) << (8 * k);
        }
        v
    }

    fn put_word(&self, addr: u64, value: u32) {
        for (k, byte) in value.to_le_bytes().iter().enumerate() {
            self.ram.write_u8(addr - BASE + k as u64, *byte).unwrap();
        }
    }

    /// Run one instruction at [`SCRATCH`] with `a0` holding `operand`, and
    /// return what it left in `a1` — with the program counter and both
    /// registers put back, so a test can do this between the steps of the
    /// program it is about.
    fn aside(&self, word: u32, operand: u32) -> u32 {
        let (pc, a0, a1) = (self.hart.pc(), self.hart.x(10), self.hart.x(11));
        self.hart.set_x(10, u64::from(operand));
        self.put_word(SCRATCH, word);
        self.hart.set_pc(SCRATCH);
        self.hart.step();
        assert_eq!(self.hart.pc(), SCRATCH + 4, "{word:#010x} trapped");
        let read = self.x(11);
        self.hart.set_pc(pc);
        self.hart.set_x(10, a0);
        self.hart.set_x(11, a1);
        read
    }

    /// Run one CSR instruction `funct3` (1 write, 2 set, 3 clear; +4 for the
    /// immediate forms) on `csr` with `operand` — a register's value, or the
    /// immediate — and return what it read.
    fn csr(&self, funct3: u32, csr: u32, operand: u32) -> u32 {
        let rs1 = if funct3 >= 5 { operand & 31 } else { 10 };
        self.aside(
            0x73 | (11 << 7) | (funct3 << 12) | (rs1 << 15) | (csr << 20),
            operand,
        )
    }

    /// `csrrs a1, csr, x0`.
    fn csrr(&self, csr: u32) -> u32 {
        self.aside(0x73 | (11 << 7) | (2 << 12) | (csr << 20), 0)
    }

    fn csrw(&self, csr: u32, value: u32) {
        self.csr(1, csr, value);
    }
}

const A0: u32 = 10;
const A1: u32 = 11;
const A2: u32 = 12;

// ---------------------------------------------------------------------------
// Encodings
// ---------------------------------------------------------------------------

#[test]
fn the_bit_manipulation_rows_decode_what_the_assembler_encodes() {
    for (word, op) in [
        (0x20c5_a533, Op::Sh1add),
        (0x20c5_c533, Op::Sh2add),
        (0x20c5_e533, Op::Sh3add),
        (0x40c5_f533, Op::Andn),
        (0x40c5_e533, Op::Orn),
        (0x40c5_c533, Op::Xnor),
        (0x6005_9513, Op::Clz),
        (0x6015_9513, Op::Ctz),
        (0x6025_9513, Op::Cpop),
        (0x0ac5_e533, Op::Max),
        (0x0ac5_f533, Op::Maxu),
        (0x0ac5_c533, Op::Min),
        (0x0ac5_d533, Op::Minu),
        (0x6045_9513, Op::SextB),
        (0x6055_9513, Op::SextH),
        (0x0805_c533, Op::ZextH),
        (0x60c5_9533, Op::Rol),
        (0x60c5_d533, Op::Ror),
        (0x6075_d513, Op::Rori),
        (0x2875_d513, Op::OrcB),
        (0x6985_d513, Op::Rev8),
        (0x48c5_9533, Op::Bclr),
        (0x4875_9513, Op::Bclri),
        (0x48c5_d533, Op::Bext),
        (0x4875_d513, Op::Bexti),
        (0x68c5_9533, Op::Binv),
        (0x6875_9513, Op::Binvi),
        (0x28c5_9533, Op::Bset),
        (0x2875_9513, Op::Bseti),
        (0x08c5_c533, Op::Pack),
        (0x08c5_f533, Op::Packh),
        (0x6875_d513, Op::Brev8),
        (0x08f5_9513, Op::Zip),
        (0x08f5_d513, Op::Unzip),
        (0x0000_2033, Op::H3Block),
        (0x0010_2033, Op::H3Unblock),
        (0x08c5_850b, Op::H3Bextm),
        (0x1c55_c50b, Op::H3Bextmi),
    ] {
        let insn = isa::decode(word, Xlen::Rv32).unwrap_or_else(|| panic!("{word:#010x}"));
        assert_eq!(insn.op, op, "{word:#010x}");
    }
    for (word, op) in [
        (0x08c5_853b, Op::AddUw),
        (0x20c5_a53b, Op::Sh1addUw),
        (0x20c5_c53b, Op::Sh2addUw),
        (0x20c5_e53b, Op::Sh3addUw),
        (0x0875_951b, Op::SlliUw),
        (0x6005_951b, Op::Clzw),
        (0x6015_951b, Op::Ctzw),
        (0x6025_951b, Op::Cpopw),
        (0x60c5_953b, Op::Rolw),
        (0x60c5_d53b, Op::Rorw),
        (0x6075_d51b, Op::Roriw),
        (0x6275_d513, Op::Rori),
        (0x6b85_d513, Op::Rev8D),
        (0x0805_c53b, Op::ZextHW),
        (0x08c5_c53b, Op::Packw),
        (0x4a75_d513, Op::Bexti),
    ] {
        let insn = isa::decode(word, Xlen::Rv64).unwrap_or_else(|| panic!("{word:#010x}"));
        assert_eq!(insn.op, op, "{word:#010x}");
    }
    // The two widths' `rev8` and the RV32-only `zip` are not each other's.
    assert!(isa::decode(0x6985_d513, Xlen::Rv64).is_none());
    assert!(isa::decode(0x08f5_9513, Xlen::Rv64).is_none());
    // A plain `slt` is still a `slt`.
    assert_eq!(isa::decode(0x00c5_a533, Xlen::Rv32).unwrap().op, Op::Slt);
}

#[test]
fn zcb_expands_to_the_instruction_each_aliases() {
    let expand = |half: u16| isa::expand_with(half, Xlen::Rv32, Zc::ALL).unwrap();
    for (half, word) in [
        (0x81e8u16, 0x0035_c503u32), // c.lbu a0, 3(a1)  -> lbu a0, 3(a1)
        (0x81c8, 0x0015_c503),       // c.lbu a0, 1(a1)
        (0x81a8, 0x0025_c503),       // c.lbu a0, 2(a1)
        (0x85a8, 0x0025_d503),       // c.lhu a0, 2(a1)  -> lhu
        (0x85e8, 0x0025_9503),       // c.lh  a0, 2(a1)  -> lh
        (0x89e8, 0x00a5_81a3),       // c.sb  a0, 3(a1)  -> sb a0, 3(a1)
        (0x89c8, 0x00a5_80a3),       // c.sb  a0, 1(a1)
        (0x8da8, 0x00a5_9123),       // c.sh  a0, 2(a1)  -> sh
        (0x9d61, 0x0ff5_7513),       // c.zext.b a0      -> andi a0, a0, 0xff
        (0x9d65, 0x6045_1513),       // c.sext.b a0      -> sext.b a0, a0
        (0x9d69, 0x0805_4533),       // c.zext.h a0      -> zext.h a0, a0
        (0x9d6d, 0x6055_1513),       // c.sext.h a0      -> sext.h a0, a0
        (0x9d75, 0xfff5_4513),       // c.not a0         -> xori a0, a0, -1
        (0x9d4d, 0x02b5_0533),       // c.mul a0, a1     -> mul a0, a0, a1
    ] {
        assert_eq!(expand(half), word, "{half:#06x}");
    }
    // `c.zext.w` is RV64's, and expands to `add.uw a0, a0, zero`.
    assert!(isa::expand_with(0x9d71, Xlen::Rv32, Zc::ALL).is_none());
    assert_eq!(
        isa::expand_with(0x9d71, Xlen::Rv64, Zc::ALL),
        Some(0x0805_053b)
    );
    // Without Zcb the encodings are reserved, as they always were.
    for half in [0x81e8u16, 0x9d61, 0x9d4d] {
        assert!(isa::expand(half, Xlen::Rv32).is_none(), "{half:#06x}");
    }
}

#[test]
fn zcmp_takes_the_double_stack_stores_encodings_only_where_it_exists() {
    // `cm.push {ra, s0-s2}, -64`.
    let half = 0xb87eu16;
    let c = isa::decode_compressed(half, Xlen::Rv32).unwrap();
    assert_eq!(c.op.mnemonic(), "c.fsdsp");
    let c = isa::decode_compressed_with(half, Xlen::Rv32, Zc::ALL).unwrap();
    assert_eq!(c.op.mnemonic(), "cm.push");
    let word = isa::expand_with(half, Xlen::Rv32, Zc::ALL).unwrap();
    assert_eq!(
        isa::decode_expanded(word, Xlen::Rv32).unwrap().op,
        Op::CmPush
    );
    // The pseudo-encoding is not a 32-bit instruction.
    assert!(isa::decode(word, Xlen::Rv32).is_none());
    assert_eq!(disasm::format_word(word, 0, Xlen::Rv32), ".word 0xb87e007f");
    // Reserved: a register list below `{ra}`, and `cm.mvsa01` into one
    // register twice.
    assert!(isa::expand_with(0xb832, Xlen::Rv32, Zc::ALL).is_none());
    assert!(isa::expand_with(0xac22 | (3 << 7) | (3 << 2), Xlen::Rv32, Zc::ALL).is_none());
    // `cm.mva01s s3, s3` is fine.
    assert!(isa::expand_with(0xadee, Xlen::Rv32, Zc::ALL).is_some());
}

#[test]
fn the_zcmp_frame_is_the_register_list_rounded_up_to_sixteen() {
    // Zc 1.0.4's `stack_adj_base` table.
    for (rlist, rv32, rv64) in [
        (4, 16, 16),
        (5, 16, 16),
        (6, 16, 32),
        (7, 16, 32),
        (8, 32, 48),
        (9, 32, 48),
        (10, 32, 64),
        (11, 32, 64),
        (12, 48, 80),
        (13, 48, 80),
        (14, 48, 96),
        (15, 64, 112),
    ] {
        assert_eq!(isa::zcmp_stack_adj(rlist, 0, Xlen::Rv32), rv32, "{rlist}");
        assert_eq!(isa::zcmp_stack_adj(rlist, 0, Xlen::Rv64), rv64, "{rlist}");
        assert_eq!(isa::zcmp_stack_adj(rlist, 3, Xlen::Rv32), rv32 + 48);
    }
    assert_eq!(isa::zcmp_registers(3), None);
    assert_eq!(isa::zcmp_registers(4), Some(&[1u8][..]));
    assert_eq!(isa::zcmp_registers(7), Some(&[1u8, 8, 9, 18][..]));
    // 15 adds both s10 and s11: there is no `{ra, s0-s10}`.
    assert_eq!(isa::zcmp_registers(14).unwrap().len(), 11);
    assert_eq!(isa::zcmp_registers(15).unwrap().len(), 13);
    assert_eq!(isa::zcmp_registers(15).unwrap().last(), Some(&27));
}

#[test]
fn the_disassembler_gets_the_new_rows_for_free() {
    let d = |word: u32| disasm::format_word(word, 0, Xlen::Rv32);
    assert_eq!(d(0x20c5_a533), "sh1add a0, a1, a2");
    assert_eq!(d(0x6005_9513), "clz a0, a1");
    assert_eq!(d(0x6075_d513), "rori a0, a1, 7");
    assert_eq!(d(0x6985_d513), "rev8 a0, a1");
    assert_eq!(d(0x0805_c533), "zext.h a0, a1");
    assert_eq!(d(0x08c5_c533), "pack a0, a1, a2");
    assert_eq!(d(0x0000_2033), "h3.block");
    assert_eq!(d(0x0010_2033), "h3.unblock");
    assert_eq!(d(0x08c5_850b), "h3.bextm a0, a1, a2, 3");
    assert_eq!(d(0x1c55_c50b), "h3.bextmi a0, a1, 5, 8");
    assert_eq!(d(0xbe00_2573), "csrrs a0, meiea, zero");

    let c = |half: u16, xlen: Xlen| {
        let mut read = |_| Some(half);
        disasm::disassemble_one_with(0, xlen, Zc::ALL, &mut read)
            .unwrap()
            .text
    };
    assert_eq!(c(0xb842, Xlen::Rv32), "cm.push {ra}, -16");
    assert_eq!(c(0xb856, Xlen::Rv32), "cm.push {ra, s0}, -32");
    assert_eq!(c(0xb87e, Xlen::Rv32), "cm.push {ra, s0-s2}, -64");
    assert_eq!(c(0xb8fe, Xlen::Rv32), "cm.push {ra, s0-s11}, -112");
    assert_eq!(c(0xb87a, Xlen::Rv64), "cm.push {ra, s0-s2}, -64");
    assert_eq!(c(0xba76, Xlen::Rv32), "cm.pop {ra, s0-s2}, 32");
    assert_eq!(c(0xbe76, Xlen::Rv32), "cm.popret {ra, s0-s2}, 32");
    assert_eq!(c(0xbc76, Xlen::Rv32), "cm.popretz {ra, s0-s2}, 32");
    assert_eq!(c(0xac26, Xlen::Rv32), "cm.mvsa01 s0, s1");
    assert_eq!(c(0xad3e, Xlen::Rv32), "cm.mvsa01 s2, s7");
    assert_eq!(c(0xace2, Xlen::Rv32), "cm.mva01s s1, s0");
    assert_eq!(c(0x81e8, Xlen::Rv32), "c.lbu a0, 3(a1)");
    assert_eq!(c(0x9d4d, Xlen::Rv32), "c.mul a0, a0, a1");
    // The same bits on a core without Zcmp.
    let mut read = |_| Some(0xb87eu16);
    let plain = disasm::disassemble_one(0, Xlen::Rv32, &mut read).unwrap();
    assert!(plain.text.starts_with("c.fsdsp"), "{}", plain.text);
}

// ---------------------------------------------------------------------------
// Bit manipulation
// ---------------------------------------------------------------------------

/// `(mnemonic, encoding of "op a0, a1, a2" / "op a0, a1" / "op a0, a1, 7",
/// the result for each of [`OPERANDS`])`.
const BITMANIP: &[(&str, u32, [u32; 4])] = &[
    (
        "sh1add",
        0x20c5a533,
        [0x02468aed, 0x01dfffe4, 0x00000009, 0x7ffeff00],
    ),
    (
        "sh2add",
        0x20c5c533,
        [0x048d15bb, 0x03bfffe4, 0x00000009, 0x7ffdfe00],
    ),
    (
        "sh3add",
        0x20c5e533,
        [0x091a2b57, 0x077fffe4, 0x00000009, 0x7ffbfc00],
    ),
    (
        "andn",
        0x40c5f533,
        [0x81234560, 0x00000000, 0x00000000, 0x7fff7f80],
    ),
    (
        "orn",
        0x40c5e533,
        [0xffffffe7, 0x00f0001b, 0xfffffff6, 0xffffffff],
    ),
    (
        "xnor",
        0x40c5c533,
        [0x7edcba87, 0x00f0001b, 0xfffffff6, 0x8000807f],
    ),
    (
        "clz",
        0x60059513,
        [0x00000000, 0x00000008, 0x00000020, 0x00000000],
    ),
    (
        "ctz",
        0x60159513,
        [0x00000000, 0x00000014, 0x00000020, 0x00000007],
    ),
    (
        "cpop",
        0x60259513,
        [0x0000000d, 0x00000004, 0x00000000, 0x00000018],
    ),
    (
        "max",
        0x0ac5e533,
        [0x0000001f, 0x00f00000, 0x00000009, 0xffff7f80],
    ),
    (
        "maxu",
        0x0ac5f533,
        [0x81234567, 0xffffffe4, 0x00000009, 0xffff7f80],
    ),
    (
        "min",
        0x0ac5c533,
        [0x81234567, 0xffffffe4, 0x00000000, 0x80000000],
    ),
    (
        "minu",
        0x0ac5d533,
        [0x0000001f, 0x00f00000, 0x00000000, 0x80000000],
    ),
    (
        "sext.b",
        0x60459513,
        [0x00000067, 0x00000000, 0x00000000, 0xffffff80],
    ),
    (
        "sext.h",
        0x60559513,
        [0x00004567, 0x00000000, 0x00000000, 0x00007f80],
    ),
    (
        "zext.h",
        0x0805c533,
        [0x00004567, 0x00000000, 0x00000000, 0x00007f80],
    ),
    (
        "rol",
        0x60c59533,
        [0xc091a2b3, 0x0f000000, 0x00000000, 0xffff7f80],
    ),
    (
        "ror",
        0x60c5d533,
        [0x02468acf, 0x000f0000, 0x00000000, 0xffff7f80],
    ),
    (
        "rori",
        0x6075d513,
        [0xcf02468a, 0x0001e000, 0x00000000, 0x01fffeff],
    ),
    (
        "orc.b",
        0x2875d513,
        [0xffffffff, 0x00ff0000, 0x00000000, 0xffffffff],
    ),
    (
        "rev8",
        0x6985d513,
        [0x67452381, 0x0000f000, 0x00000000, 0x807fffff],
    ),
    (
        "bclr",
        0x48c59533,
        [0x01234567, 0x00f00000, 0x00000000, 0xffff7f80],
    ),
    (
        "bclri",
        0x48759513,
        [0x81234567, 0x00f00000, 0x00000000, 0xffff7f00],
    ),
    (
        "bext",
        0x48c5d533,
        [0x00000001, 0x00000000, 0x00000000, 0x00000000],
    ),
    (
        "bexti",
        0x4875d513,
        [0x00000000, 0x00000000, 0x00000000, 0x00000001],
    ),
    (
        "binv",
        0x68c59533,
        [0x01234567, 0x00f00010, 0x00000200, 0xffff7f81],
    ),
    (
        "binvi",
        0x68759513,
        [0x812345e7, 0x00f00080, 0x00000080, 0xffff7f00],
    ),
    (
        "bset",
        0x28c59533,
        [0x81234567, 0x00f00010, 0x00000200, 0xffff7f81],
    ),
    (
        "bseti",
        0x28759513,
        [0x812345e7, 0x00f00080, 0x00000080, 0xffff7f80],
    ),
    (
        "pack",
        0x08c5c533,
        [0x001f4567, 0xffe40000, 0x00090000, 0x00007f80],
    ),
    (
        "packh",
        0x08c5f533,
        [0x00001f67, 0x0000e400, 0x00000900, 0x00000080],
    ),
    (
        "brev8",
        0x6875d513,
        [0x81c4a2e6, 0x000f0000, 0x00000000, 0xfffffe01],
    ),
    (
        "zip",
        0x08f59513,
        [0x90131c1f, 0x0000aa00, 0x00000000, 0xbfffeaaa],
    ),
    (
        "unzip",
        0x08f5d513,
        [0x850511bb, 0x0c000c00, 0x00000000, 0xff78fff0],
    ),
    (
        "h3.bextm",
        0x08c5850b,
        [0x00000001, 0x00000000, 0x00000000, 0x00000000],
    ),
    (
        "h3.bextmi",
        0x1c55c50b,
        [0x0000002b, 0x00000000, 0x00000000, 0x000000fc],
    ),
];

/// The `(a1, a2)` pairs [`BITMANIP`]'s results are for.
const OPERANDS: [(u32, u32); 4] = [
    (0x8123_4567, 0x0000_001f),
    (0x00f0_0000, 0xffff_ffe4),
    (0x0000_0000, 0x0000_0009),
    (0xffff_7f80, 0x8000_0000),
];

#[test]
fn bit_manipulation_matches_the_specifications_pseudo_code() {
    for (name, word, expected) in BITMANIP {
        for ((a, b), want) in OPERANDS.iter().zip(expected) {
            let h = H3::new(&words(&[*word]));
            h.hart.set_x(A1, u64::from(*a));
            h.hart.set_x(A2, u64::from(*b));
            h.steps(1);
            assert_eq!(h.x(A0), *want, "{name} {a:#x}, {b:#x}");
            assert_eq!(h.hart.pc(), BASE + 4, "{name} trapped");
        }
    }
}

#[test]
fn the_word_forms_work_on_the_low_half_on_rv64() {
    let mut cfg = Config::rv64gc();
    cfg.pmp_count = 0;
    cfg.ext.zba = true;
    cfg.ext.zbb = true;
    cfg.ext.zbs = true;
    cfg.ext.zbkb = true;
    let run = |word: u32, a: u64, b: u64| {
        let h = H3::with(cfg, &words(&[word]));
        h.hart.set_x(A1, a);
        h.hart.set_x(A2, b);
        h.steps(1);
        assert_eq!(h.hart.pc(), BASE + 4, "{word:#x} trapped");
        h.hart.x(A0)
    };
    let a = 0xffff_ffff_8000_0010u64;
    assert_eq!(run(0x08c5_853b, a, 1), 0x8000_0011, "add.uw");
    assert_eq!(run(0x20c5_c53b, a, 1), 0x2_0000_0041, "sh2add.uw");
    assert_eq!(run(0x0875_951b, a, 0), 0x40_0000_0800, "slli.uw");
    assert_eq!(run(0x6005_951b, 0x1_0000_0100, 0), 23, "clzw");
    assert_eq!(run(0x6015_951b, 0x1_0000_0000, 0), 32, "ctzw");
    assert_eq!(run(0x6025_951b, 0xff_0000_0003, 0), 2, "cpopw");
    assert_eq!(
        run(0x60c5_953b, 0x4000_0001, 1),
        0xffff_ffff_8000_0002,
        "rolw"
    );
    assert_eq!(run(0x60c5_d53b, 0x1, 1), 0xffff_ffff_8000_0000, "rorw");
    assert_eq!(run(0x6075_d51b, 0x80, 0), 1, "roriw");
    assert_eq!(run(0x6275_d513, 1 << 39, 0), 1, "rori by 39");
    assert_eq!(
        run(0x6b85_d513, 0x0102_0304_0506_0708, 0),
        0x0807_0605_0403_0201
    );
    assert_eq!(run(0x0805_c53b, a | 0xf_ffff, 0), 0xffff, "zext.h");
    assert_eq!(
        run(0x08c5_c53b, 0x1234, 0x8765),
        0xffff_ffff_8765_1234,
        "packw"
    );
    assert_eq!(run(0x4a75_d513, 1 << 39, 0), 1, "bexti 39");
    assert_eq!(run(0x6005_9513, 1, 0), 63, "clz");
    assert_eq!(run(0x6015_9513, 0, 0), 64, "ctz of zero");
}

#[test]
fn an_extension_a_hart_lacks_is_an_illegal_instruction() {
    // `sh1add` on a hart with M only.
    let mut cfg = Config::hazard3();
    cfg.ext.zba = false;
    let h = H3::with(cfg, &words(&[0x20c5_a533]));
    h.steps(1);
    assert_eq!(h.hart.csrs().mcause, cause::ILLEGAL_INSN);
    // `andn` is in both Zbb and Zbkb: either is enough, neither is not.
    for (zbb, zbkb, legal) in [
        (true, false, true),
        (false, true, true),
        (false, false, false),
    ] {
        let mut cfg = Config::hazard3();
        cfg.ext.zbb = zbb;
        cfg.ext.zbkb = zbkb;
        let h = H3::with(cfg, &words(&[0x40c5_f533]));
        h.steps(1);
        assert_eq!(h.hart.pc() == BASE + 4, legal, "zbb={zbb} zbkb={zbkb}");
    }
    // A shift amount of 32 does not exist on RV32.
    let h = H3::new(&words(&[0x6205_d513])); // rori a0, a1, 32
    h.steps(1);
    assert_eq!(h.hart.csrs().mcause, cause::ILLEGAL_INSN);
    // A fetched word that looks like an expanded push is not an instruction.
    let h = H3::new(&words(&[0xb87e_007f]));
    h.steps(1);
    assert_eq!(h.hart.csrs().mcause, cause::ILLEGAL_INSN);
    // And without Xh3power the hints are the `slt x0, x0, …` they encode.
    let mut cfg = Config::hazard3();
    cfg.ext.xh3power = false;
    let h = H3::with(cfg, &words(&[0x0000_2033, 0x0010_2033]));
    h.steps(2);
    assert_eq!(h.hart.pc(), BASE + 8);
    assert!(!h.hart.is_waiting());
}

// ---------------------------------------------------------------------------
// Zcb and Zcmp
// ---------------------------------------------------------------------------

#[test]
fn zcb_loads_and_stores_reach_memory() {
    // c.sb a0, 3(a1); c.sh a0, 2(a1) would overwrite, so use two bases.
    let h = H3::new(&[0x89e8, 0x81e8, 0x85a8, 0x85e8, 0x9d75, 0x9d6d]);
    h.hart.set_x(A0, 0x1234_56f7);
    h.hart.set_x(A1, BASE + 0x100);
    h.steps(1);
    assert_eq!(h.word(BASE + 0x100), 0xf700_0000, "c.sb at +3");
    h.steps(1);
    assert_eq!(h.x(A0), 0xf7, "c.lbu zero-extends");
    h.put_word(BASE + 0x100, 0x8001_0000);
    h.steps(1);
    assert_eq!(h.x(A0), 0x8001, "c.lhu zero-extends");
    h.steps(1);
    assert_eq!(h.x(A0), 0xffff_8001, "c.lh sign-extends");
    h.steps(1);
    assert_eq!(h.x(A0), 0x0000_7ffe, "c.not");
    h.hart.set_x(A0, 0x1_8000);
    h.steps(1);
    assert_eq!(h.x(A0), 0xffff_8000, "c.sext.h");
}

#[test]
fn a_push_stores_the_list_below_the_stack_pointer_and_a_pop_reads_it_back() {
    // cm.push {ra, s0-s2}, -64 ; cm.pop {ra, s0-s2}, 64 (rlist 7, spimm 3)
    let h = H3::new(&[0xb87e, 0xba7e]);
    let sp = BASE + 0x800;
    h.hart.set_x(2, sp);
    for (reg, value) in [(1u32, 0x1111u64), (8, 0x8888), (9, 0x9999), (18, 0x1818)] {
        h.hart.set_x(reg, value);
    }
    h.steps(1);
    assert_eq!(u64::from(h.x(2)), sp - 64);
    // Highest-numbered register at the highest address, `ra` lowest.
    assert_eq!(h.word(sp - 4), 0x1818);
    assert_eq!(h.word(sp - 8), 0x9999);
    assert_eq!(h.word(sp - 12), 0x8888);
    assert_eq!(h.word(sp - 16), 0x1111);
    for reg in [1u32, 8, 9, 18] {
        h.hart.set_x(reg, 0);
    }
    h.steps(1);
    assert_eq!(u64::from(h.x(2)), sp);
    assert_eq!(
        (h.x(1), h.x(8), h.x(9), h.x(18)),
        (0x1111, 0x8888, 0x9999, 0x1818)
    );
    assert_eq!(h.hart.pc(), BASE + 4);
}

#[test]
fn popret_returns_through_the_ra_it_loaded_and_popretz_zeroes_a0() {
    for (half, zeroes) in [(0xbe56u16, false), (0xbc56, true)] {
        // rlist 5 ({ra, s0}), spimm 1: a 32-byte frame.
        let h = H3::new(&[half]);
        let sp = BASE + 0x800;
        h.hart.set_x(2, sp);
        h.hart.set_x(A0, 77);
        h.put_word(sp + 32 - 4, 0x5050_5050); // s0
        h.put_word(sp + 32 - 8, (BASE + 0x400) as u32); // ra
        h.steps(1);
        assert_eq!(h.hart.pc(), BASE + 0x400);
        assert_eq!(u64::from(h.x(2)), sp + 32);
        assert_eq!(h.x(8), 0x5050_5050);
        assert_eq!(h.x(A0), if zeroes { 0 } else { 77 });
    }
}

#[test]
fn a_push_that_faults_changes_no_register() {
    // The stack pointer is just above the bottom of RAM: the second store
    // lands on nothing.
    let h = H3::new(&[0xb87e]);
    h.hart.set_x(2, BASE + 4);
    h.steps(1);
    assert_eq!(h.hart.csrs().mcause, cause::STORE_ACCESS);
    assert_eq!(
        u64::from(h.x(2)),
        BASE + 4,
        "sp moves only once every store has landed"
    );
    assert_eq!(h.hart.csrs().mepc, BASE);
}

#[test]
fn the_double_moves_copy_between_the_argument_and_the_saved_registers() {
    // cm.mvsa01 s2, s7 ; cm.mva01s s1, s0
    let h = H3::new(&[0xad3e, 0xace2]);
    h.hart.set_x(A0, 100);
    h.hart.set_x(A1, 200);
    h.steps(1);
    assert_eq!((h.x(18), h.x(23)), (100, 200));
    h.hart.set_x(9, 9);
    h.hart.set_x(8, 8);
    h.steps(1);
    assert_eq!((h.x(A0), h.x(A1)), (9, 8));
}

// ---------------------------------------------------------------------------
// The part's CSRs (RP2350 datasheet §3.8.9)
// ---------------------------------------------------------------------------

#[test]
fn the_identification_registers_are_the_rp2350s() {
    let h = H3::new(&[]);
    assert_eq!(h.csrr(num::MVENDORID), 0x493);
    assert_eq!(h.csrr(num::MARCHID), 0x1b);
    assert_eq!(h.csrr(num::MIMPID), 0x86fc_4e3f);
    assert_eq!(h.csrr(num::MCONFIGPTR), 0);
    assert_eq!(h.csrr(num::MHARTID), 0);
    // MXL = 1; X, U, M, I, C and A; and no B, which the part predates.
    assert_eq!(h.csrr(num::MISA), 0x4090_1105);
    assert_eq!(
        H3::with(Config::hazard3().with_hartid(1), &[]).csrr(num::MHARTID),
        1
    );
}

#[test]
fn the_reset_values_are_the_datasheets() {
    let h = H3::new(&[]);
    assert_eq!(h.csrr(num::MTVEC), 0x7ffc);
    assert_eq!(h.csrr(num::MCOUNTINHIBIT), 0b101);
    assert_eq!(h.csrr(num::MEICONTEXT), 0x8000, "NOIRQ");
    assert_eq!(
        u64::from(h.csrr(num::MSTATUS)),
        status::MPP,
        "MPP resets to M"
    );
    assert_eq!(h.csrr(num::MSLEEP), 0);
    assert_eq!(h.csrr(num::PMPCFGM0), 0);
    // The three hardwired regions: ROM, peripherals, SIO, each NAPOT + RWX.
    assert_eq!(h.csrr(num::PMPCFG0 + 2), 0x001f_1f1f);
    assert_eq!(h.csrr(num::PMPADDR0 + 8), 0x01ff_ffff);
    assert_eq!(h.csrr(num::PMPADDR0 + 9), 0x13ff_ffff);
    assert_eq!(h.csrr(num::PMPADDR0 + 10), 0x35ff_ffff);
    assert_eq!(h.csrr(num::PMPADDR0 + 11), 0);
    // The counters are inhibited out of reset.
    let before = h.csrr(num::MCYCLE);
    assert_eq!(h.csrr(num::MCYCLE), before);
    assert_eq!(h.csrr(num::MINSTRET), 0);
}

#[test]
fn only_the_fields_the_part_implements_hold_a_value() {
    let h = H3::new(&[]);
    h.csrw(num::MSTATUS, 0xffff_ffff);
    assert_eq!(
        u64::from(h.csrr(num::MSTATUS)),
        status::MIE | status::MPIE | status::MPP | status::MPRV | status::TW
    );
    h.csrw(num::MSTATUS, 0);
    h.csrw(num::MIE, 0xffff_ffff);
    assert_eq!(h.csrr(num::MIE), 0x888);
    h.csrw(num::MIE, 0);
    h.csrw(num::MTVEC, 0xffff_ffff);
    assert_eq!(h.csrr(num::MTVEC), 0xffff_fffd);
    h.csrw(num::MCAUSE, 0xffff_ffff);
    assert_eq!(h.csrr(num::MCAUSE), 0x8000_000f);
    h.csrw(num::MTVAL, 0x1234);
    assert_eq!(h.csrr(num::MTVAL), 0);
    h.csrw(num::MCOUNTEREN, 0xffff_ffff);
    assert_eq!(h.csrr(num::MCOUNTEREN), 7);
    h.csrw(num::MCOUNTINHIBIT, 0xffff_ffff);
    assert_eq!(h.csrr(num::MCOUNTINHIBIT), 5);
    h.csrw(num::MENVCFG, 0xffff_ffff);
    assert_eq!(h.csrr(num::MENVCFG), 0);
    h.csrw(num::MSLEEP, 0xffff_ffff);
    assert_eq!(h.csrr(num::MSLEEP), 7);
    h.csrw(num::MEPC, 0xffff_ffff);
    assert_eq!(h.csrr(num::MEPC), 0xffff_fffe);
    h.csrw(num::MIP, 0xffff_ffff);
    assert_eq!(h.csrr(num::MIP), 0, "mip is read-only");
}

#[test]
fn the_registers_the_part_does_not_have_are_illegal() {
    for csr in [
        num::MEDELEG,
        num::MIDELEG,
        num::TIME,
        num::TIMEH,
        num::SSTATUS,
        num::SATP,
        num::FCSR,
        0x7b0, // dcsr, outside Debug Mode
    ] {
        let h = H3::new(&words(&[0x73 | (11 << 7) | (2 << 12) | (csr << 20)]));
        h.steps(1);
        assert_eq!(h.hart.csrs().mcause, cause::ILLEGAL_INSN, "csr {csr:#x}");
        assert_eq!(h.hart.csrs().mtval, 0, "mtval is hardwired to zero");
    }
}

#[test]
fn a_misaligned_access_and_a_bus_fault_report_no_address() {
    // lw a0, 1(a1)
    let h = H3::new(&words(&[0x0015_a503]));
    h.hart.set_x(A1, BASE + 0x100);
    h.steps(1);
    let csrs = h.hart.csrs();
    assert_eq!(csrs.mcause, cause::LOAD_MISALIGNED);
    assert_eq!(csrs.mtval, 0);
    assert_eq!(csrs.mepc, BASE);
    // sw a0, 0(a1) to nothing.
    let h = H3::new(&words(&[0x00a5_a023]));
    h.hart.set_x(A1, 0x9000_0000);
    h.steps(1);
    assert_eq!(h.hart.csrs().mcause, cause::STORE_ACCESS);
    assert_eq!(h.hart.csrs().mtval, 0);
}

// ---------------------------------------------------------------------------
// PMP (§3.8.3, §3.8.8.1)
// ---------------------------------------------------------------------------

/// `mret` into U-mode at `BASE + 0x40`, where `program` is.
fn user_mode(program: &[u32]) -> H3 {
    let h = H3::new(&[]);
    for (n, word) in program.iter().enumerate() {
        h.put_word(BASE + 0x40 + 4 * n as u64, *word);
    }
    h
}

fn enter_user(h: &H3) {
    h.csrw(num::MEPC, (BASE + 0x40) as u32);
    h.csrw(num::MTVEC, (BASE + 0x200) as u32);
    // MPP = U, keeping whatever else the test put in `mstatus`.
    h.csr(3, num::MSTATUS, status::MPP as u32);
    let at = h.hart.pc();
    h.put_word(at, 0x3020_0073); // mret
    h.steps(1);
    assert_eq!(h.hart.priv_mode(), Priv::User);
    assert_eq!(h.hart.pc(), BASE + 0x40);
}

#[test]
fn user_mode_has_only_what_a_region_grants_and_the_bits_are_transposed() {
    // lw a0, 0(a1) ; sw a0, 0(a1)
    let program = [0x0005_a503, 0x00a5_a023];
    // No dynamic region covers SRAM: the fetch itself is refused.
    let h = user_mode(&program);
    enter_user(&h);
    h.steps(1);
    assert_eq!(h.hart.csrs().mcause, cause::INSN_ACCESS);

    // Region 0 over all of SRAM. On this part the permission bits are R, W,
    // X from bit 2 down (RP2350-E6): 0b101 is read and execute.
    let h = user_mode(&program);
    h.csrw(num::PMPADDR0, ((BASE >> 2) as u32) | 0x1_ffff);
    h.csrw(num::PMPCFG0, 0x18 | 0b101);
    h.hart.set_x(A1, BASE + 0x100);
    enter_user(&h);
    h.steps(1);
    assert_eq!(h.hart.pc(), BASE + 0x44, "the load is allowed");
    h.steps(1);
    assert_eq!(
        h.hart.csrs().mcause,
        cause::STORE_ACCESS,
        "the store is not"
    );
    assert_eq!(h.hart.priv_mode(), Priv::Machine);

    // The hardwired regions give U-mode the peripherals' addresses: the
    // access gets as far as the bus, which has nothing there in this test,
    // and the ROM's likewise. A region no entry covers never reaches it.
    let h = user_mode(&program);
    h.csrw(num::PMPADDR0, ((BASE >> 2) as u32) | 0x1_ffff);
    h.csrw(num::PMPCFG0, 0x18 | 0b111);
    h.hart.set_x(A1, 0x4000_0000);
    enter_user(&h);
    let faults = h.hart.bus_faults();
    h.steps(1);
    assert_eq!(h.hart.csrs().mcause, cause::LOAD_ACCESS);
    assert_eq!(
        h.hart.bus_faults(),
        faults + 1,
        "PMP let it through to the bus"
    );
    let h = user_mode(&program);
    h.csrw(num::PMPADDR0, ((BASE >> 2) as u32) | 0x1_ffff);
    h.csrw(num::PMPCFG0, 0x18 | 0b111);
    h.hart.set_x(A1, 0x3000_0000);
    enter_user(&h);
    let faults = h.hart.bus_faults();
    h.steps(1);
    assert_eq!(h.hart.csrs().mcause, cause::LOAD_ACCESS);
    assert_eq!(h.hart.bus_faults(), faults, "PMP refused it");
}

#[test]
fn a_region_is_off_or_napot_with_a_32_byte_granule() {
    let h = H3::new(&[]);
    // TOR and NA4 are not supported and read back as OFF.
    h.csrw(num::PMPCFG0, 0x0f | (0x17 << 8) | (0x1f << 16));
    assert_eq!(h.csrr(num::PMPCFG0), 0x07 | (0x07 << 8) | (0x1f << 16));
    // The two low address bits are ones while a region is on, and the low
    // three read zero while it is off; two address bits do not exist.
    h.csrw(num::PMPADDR0, 0xffff_fff0);
    assert_eq!(h.csrr(num::PMPADDR0), 0x3fff_fff0, "region 0 is off");
    h.csrw(num::PMPADDR0 + 2, 0x0800_0000);
    assert_eq!(h.csrr(num::PMPADDR0 + 2), 0x0800_0003, "region 2 is NAPOT");
    // A hardwired region ignores writes.
    h.csrw(num::PMPADDR0 + 8, 0);
    assert_eq!(h.csrr(num::PMPADDR0 + 8), 0x01ff_ffff);
    h.csrw(num::PMPCFG0 + 2, 0);
    assert_eq!(h.csrr(num::PMPCFG0 + 2), 0x001f_1f1f);
    // A locked region ignores them too.
    h.csrw(num::PMPCFG0, 0x9f);
    h.csrw(num::PMPADDR0, 0x1234_5678);
    h.csrw(num::PMPCFG0, 0);
    assert_eq!(h.csrr(num::PMPCFG0) & 0xff, 0x9f);
    assert_eq!(h.csrr(num::PMPADDR0), 0x3fff_fff3);
}

#[test]
fn pmpcfgm0_applies_a_region_to_machine_mode_without_locking_it() {
    // sw a0, 0(a1) twice.
    let h = H3::new(&words(&[0x00a5_a023, 0x00a5_a023]));
    h.hart.set_x(A1, BASE + 0x1000);
    // Region 1: 32 bytes at BASE + 0x1000, read-only (R is bit 2).
    h.csrw(num::PMPADDR0 + 1, (((BASE + 0x1000) >> 2) as u32) | 0b011);
    h.csrw(num::PMPCFG0, (0x18 | 0b100) << 8);
    h.steps(1);
    assert_eq!(h.hart.pc(), BASE + 4, "unlocked, so M-mode ignores it");
    h.csrw(num::PMPCFGM0, 0xffff);
    assert_eq!(
        h.csrr(num::PMPCFGM0),
        0xff,
        "the hardwired regions have no bit"
    );
    h.steps(1);
    assert_eq!(h.hart.csrs().mcause, cause::STORE_ACCESS);
    // And it can be taken away again, which a lock cannot.
    h.csrw(num::PMPCFGM0, 0);
    h.hart.set_pc(BASE + 4);
    h.steps(1);
    assert_eq!(h.hart.pc(), BASE + 8);
}

// ---------------------------------------------------------------------------
// Xh3irq (§3.8.6.1)
// ---------------------------------------------------------------------------

#[test]
fn the_array_registers_are_windows_indexed_by_the_operand() {
    let h = H3::new(&[]);
    // The datasheet's own example: 0xa5a5 into bits 47:32.
    h.csrw(num::MEIEA, 0xa5a5_0002);
    assert_eq!(h.hart.csrs().meiea, 0xa5a5 << 32);
    // A set with the index and a mask sets bits of that window …
    assert_eq!(h.csr(2, num::MEIEA, (1 << 16) | 1), 0);
    assert_eq!(h.hart.csrs().meiea, (0xa5a5 << 32) | (1 << 16));
    // … a `csrrsi` with only an index reads it and changes nothing …
    assert_eq!(h.csr(6, num::MEIEA, 2), 0xa5a5_0000);
    assert_eq!(h.csr(6, num::MEIEA, 1), 0x0001_0000);
    // … and a clear with the index and a mask clears.
    h.csr(3, num::MEIEA, (0x00a5 << 16) | 2);
    assert_eq!(h.hart.csrs().meiea, (0xa500 << 32) | (1 << 16));
    // Lines 52 and up do not exist.
    h.csrw(num::MEIEA, 0xffff_0003);
    assert_eq!(h.hart.csrs().meiea >> 48, 0xf);
    assert_eq!(h.csr(6, num::MEIEA, 4), 0);

    // The priority array holds four bits a line, four lines a window, and
    // its index is seven bits wide.
    h.csrw(num::MEIPRA, 0x4321_0000);
    h.csrw(num::MEIPRA, 0xf000_000c); // line 51
    let csrs = h.hart.csrs();
    assert_eq!(
        [0, 1, 2, 3, 51].map(|n| csrs.irq_priority(n)),
        [1, 2, 3, 4, 0xf]
    );
    assert_eq!(h.csr(6, num::MEIPRA, 0), 0x4321_0000);

    // The pending array shows the inputs whether enabled or not, and the
    // forced bits; it is read-only.
    h.hart.lines.set_irq(33, true);
    h.csrw(num::MEIFA, 0x0004_0000);
    assert_eq!(h.csr(6, num::MEIPA, 2), 0x0002_0000);
    assert_eq!(h.csr(6, num::MEIPA, 0), 0x0004_0000);
    h.csrw(num::MEIPA, 0xffff_0001);
    assert_eq!(h.csr(6, num::MEIPA, 1), 0);
}

#[test]
fn meip_is_an_interrupt_that_is_pending_enabled_and_at_or_above_preempt() {
    let h = H3::new(&[]);
    h.hart.lines.set_irq(5, true);
    assert_eq!(h.csrr(num::MIP), 0, "pending but not enabled");
    h.csrw(num::MEIEA, 1 << (16 + 5));
    assert_eq!(u64::from(h.csrr(num::MIP)), irq::MEI);
    // Raise the preemption level above the interrupt's priority (zero).
    h.csrw(num::MEICONTEXT, 1 << 16);
    assert_eq!(h.csrr(num::MIP), 0, "below meicontext.preempt");
    h.csrw(num::MEIPRA, 0x0010_0001); // line 5 -> priority 1
    assert_eq!(u64::from(h.csrr(num::MIP)), irq::MEI);
    h.hart.lines.set_irq(5, false);
    assert_eq!(h.csrr(num::MIP), 0, "a level: it clears with the source");
}

#[test]
fn meinext_orders_by_priority_then_number_and_hides_what_is_below_ppreempt() {
    let h = H3::new(&[]);
    assert_eq!(h.csrr(num::MEINEXT), 0x8000_0000, "NOIRQ");
    h.csrw(num::MEIEA, 0xffff_0000);
    h.csrw(num::MEIEA, 0xffff_0001);
    for line in [3, 9, 20] {
        h.hart.lines.set_irq(line, true);
    }
    assert_eq!(
        h.csrr(num::MEINEXT),
        3 << 2,
        "equal priority: lowest number"
    );
    h.csrw(num::MEIPRA, 0x0020_0002); // line 9 -> priority 2
    h.csrw(num::MEIPRA, 0x0002_0005); // line 20 -> priority 2
    assert_eq!(
        h.csrr(num::MEINEXT),
        9 << 2,
        "highest priority, then lowest number"
    );
    // ppreempt = 1 hides line 3 (priority 0) once the others are serviced.
    h.csrw(num::MEICONTEXT, 1 << 24);
    h.hart.lines.set_irq(9, false);
    h.hart.lines.set_irq(20, false);
    assert_eq!(h.csrr(num::MEINEXT), 0x8000_0000);
    h.csrw(num::MEICONTEXT, 0);
    assert_eq!(h.csrr(num::MEINEXT), 3 << 2);
}

#[test]
fn a_forced_interrupt_is_taken_once() {
    let h = H3::new(&[]);
    h.csrw(num::MEIEA, 0xffff_0003);
    h.csrw(num::MEIFA, 0x0001_0003); // line 48, a spare
    assert_eq!(u64::from(h.csrr(num::MIP)), irq::MEI);
    // A write that reads nothing (`csrrw x0`) samples nothing.
    let at = h.hart.pc();
    h.put_word(at, 0x73 | (1 << 12) | (num::MEINEXT << 20)); // csrrw x0, meinext, x0
    h.steps(1);
    assert_eq!(h.hart.csrs().meifa, 1 << 48);
    assert_eq!(h.csrr(num::MEINEXT), 48 << 2);
    assert_eq!(
        h.hart.csrs().meifa,
        0,
        "reading meinext clears the force bit"
    );
    assert_eq!(h.csrr(num::MEINEXT), 0x8000_0000);
}

#[test]
fn entering_the_external_vector_pushes_the_priority_stack_and_mret_pops_it() {
    // The handler at mtvec: `csrrsi a0, meinext, 1` then `mret`.
    let h = H3::new(&[]);
    let handler = BASE + 0x200;
    h.put_word(
        handler,
        0x73 | (A0 << 7) | (6 << 12) | (1 << 15) | (num::MEINEXT << 20),
    );
    h.put_word(handler + 4, 0x3020_0073);
    h.csrw(num::MTVEC, handler as u32);
    h.csrw(num::MEIEA, 0xffff_0000);
    h.csrw(num::MEIPRA, 0x0500_0001); // line 6 -> priority 5
    h.csrw(num::MIE, irq::MEI as u32);
    h.csrw(num::MSTATUS, status::MIE as u32);
    let resume = h.hart.pc();
    h.hart.lines.set_irq(6, true);
    h.steps(1);
    assert_eq!(h.hart.pc(), handler);
    let csrs = h.hart.csrs();
    assert_eq!(csrs.mcause, 0x8000_000b);
    assert_eq!(csrs.mepc, resume);
    assert_eq!(
        csrs.meicontext,
        (6 << meicontext::PREEMPT_SHIFT) | meicontext::NOIRQ | meicontext::MRETEIRQ,
        "preempt is one above the interrupt's priority"
    );
    assert_eq!(h.csrr(num::MIP), 0, "the interrupt cannot preempt itself");
    h.hart.set_pc(handler);
    h.steps(1);
    assert_eq!(h.x(A0), 6 << 2);
    let csrs = h.hart.csrs();
    assert_eq!(csrs.meicontext & meicontext::NOIRQ, 0);
    assert_eq!(
        (csrs.meicontext & meicontext::IRQ) >> meicontext::IRQ_SHIFT,
        6
    );
    // A higher-priority interrupt does preempt, once interrupts are back on.
    h.csrw(num::MEIPRA, 0x9500_0001); // line 7 -> priority 9, line 6 as it was
    h.hart.lines.set_irq(7, true);
    assert_eq!(u64::from(h.csrr(num::MIP)), irq::MEI);
    h.hart.lines.set_irq(7, false);
    h.hart.lines.set_irq(6, false);
    h.hart.set_pc(handler + 4);
    h.steps(1);
    assert_eq!(h.hart.pc(), resume);
    let csrs = h.hart.csrs();
    assert_eq!(csrs.meicontext & meicontext::MRETEIRQ, 0);
    assert_eq!(
        csrs.meicontext & meicontext::PREEMPT,
        0,
        "popped back to zero"
    );
    assert_eq!(csrs.meicontext & meicontext::PPREEMPT, 0);
}

#[test]
fn a_trap_that_is_not_the_external_interrupt_clears_mreteirq() {
    let h = H3::new(&[]);
    h.csrw(num::MTVEC, (BASE + 0x200) as u32);
    h.csrw(num::MEICONTEXT, (3 << 16) | 1);
    let at = h.hart.pc();
    h.put_word(at, 0x0000_0073); // ecall
    h.steps(1);
    let csrs = h.hart.csrs();
    assert_eq!(csrs.mcause, cause::ECALL_M);
    assert_eq!(
        csrs.meicontext,
        3 << 16,
        "MRETEIRQ cleared, the stack untouched"
    );
}

#[test]
fn clearts_parks_the_timer_and_soft_enables_and_writing_them_back_restores() {
    let h = H3::new(&[]);
    h.csrw(num::MIE, 0x888);
    // `csrrsi a1, meicontext, 2`: clear, and read what was there.
    let saved = h.csr(6, num::MEICONTEXT, 2);
    assert_eq!(saved & 0xc, 0xc, "mtiesave and msiesave");
    assert_eq!(h.csrr(num::MIE), 0x800);
    assert_eq!(
        h.csrr(num::MEICONTEXT) & 0xe,
        0,
        "they read zero without clearts"
    );
    // Restoring the saved value ORs them back in.
    h.csrw(num::MEICONTEXT, saved);
    assert_eq!(h.csrr(num::MIE), 0x888);
    // A clear-form write of the bit does not clear the enables.
    h.csr(3, num::MEICONTEXT, 2);
    assert_eq!(h.csrr(num::MIE), 0x888);
}

#[test]
fn the_standard_interrupts_take_external_then_soft_then_timer() {
    let h = H3::new(&[]);
    h.csrw(num::MTVEC, ((BASE + 0x200) as u32) | 1);
    h.csrw(num::MEIEA, 0x0001_0000);
    h.csrw(num::MIE, 0x888);
    h.hart.lines.set_irq(0, true);
    h.hart.set_interrupt(irq::MSI | irq::MTI, true);
    h.csrw(num::MSTATUS, status::MIE as u32);
    h.steps(1);
    // Vectored: 4 * cause from the base.
    assert_eq!(h.hart.pc(), BASE + 0x200 + 4 * 11);
    h.hart.lines.set_irq(0, false);
    h.hart.set_pc(BASE + 0x400);
    h.csrw(num::MSTATUS, status::MIE as u32);
    h.steps(1);
    assert_eq!(h.hart.pc(), BASE + 0x200 + 4 * 3);
    h.hart.set_interrupt(irq::MSI, false);
    h.hart.set_pc(BASE + 0x400);
    h.csrw(num::MSTATUS, status::MIE as u32);
    h.steps(1);
    assert_eq!(h.hart.pc(), BASE + 0x200 + 4 * 7);
}

// ---------------------------------------------------------------------------
// Xh3power (§3.8.6.3) and wfi
// ---------------------------------------------------------------------------

const H3_BLOCK: u32 = 0x0000_2033;
const H3_UNBLOCK: u32 = 0x0010_2033;
const WFI: u32 = 0x1050_0073;
const NOP: u32 = 0x0000_0013;

#[test]
fn a_block_sleeps_until_an_unblock_and_the_signal_is_sticky() {
    let h = H3::new(&words(&[
        H3_BLOCK, NOP, H3_BLOCK, NOP, H3_BLOCK, NOP, H3_BLOCK, NOP,
    ]));
    h.steps(4);
    assert_eq!(h.hart.pc(), BASE + 4, "blocked");
    h.hart.lines.set_unblock();
    h.steps(1);
    assert_eq!(h.hart.pc(), BASE + 8, "the signal ended the block");
    // That signal was used up: the next block sleeps again.
    h.steps(4);
    assert_eq!(h.hart.pc(), BASE + 12);
    h.hart.lines.set_unblock();
    h.steps(1);
    assert_eq!(h.hart.pc(), BASE + 16);
    // Signals that arrive while awake let the next block fall through …
    h.hart.lines.set_unblock();
    h.hart.lines.set_unblock();
    h.steps(2);
    assert_eq!(h.hart.pc(), BASE + 24, "sticky");
    // … once: two signals are one.
    h.steps(3);
    assert_eq!(h.hart.pc(), BASE + 28);
    assert!(h.hart.session.lock().state.blocked);
}

#[test]
fn a_block_also_ends_on_an_interrupt_that_would_end_a_wfi() {
    let h = H3::new(&words(&[H3_BLOCK, NOP, WFI, NOP]));
    h.csrw(num::MIE, irq::MTI as u32);
    h.steps(3);
    assert_eq!(h.hart.pc(), BASE + 4);
    // Pending and enabled in `mie`, with `mstatus.mie` clear: no trap, but
    // the sleep ends.
    h.hart.set_interrupt(irq::MTI, true);
    h.steps(1);
    assert_eq!(h.hart.pc(), BASE + 8);
    // And a `wfi` then falls straight through.
    h.steps(2);
    assert_eq!(h.hart.pc(), BASE + 16);
    // An unblock signal does not end a `wfi`.
    let h = H3::new(&words(&[WFI, NOP]));
    h.steps(2);
    h.hart.lines.set_unblock();
    h.steps(3);
    assert_eq!(h.hart.pc(), BASE + 4);
    assert!(h.hart.is_waiting());
}

/// `hold` (RP2350 §6.5.3, §6.2.3): a held hart executes nothing for any
/// budget, its `mcycle` stands still, it is parked for the scheduler's
/// purposes, and a reset that arrives meanwhile waits for the level to fall.
#[test]
fn a_held_hart_executes_nothing_until_the_level_falls() {
    let h = H3::new(&words(&[NOP, NOP, NOP, NOP, NOP, NOP, NOP, NOP]));
    h.hart.run_budget(2);
    let pc = h.hart.pc();
    let mcycle = h.hart.csrs().mcycle;
    let pin = h.hart.sink("hold", &[]).expect("a hold input");
    assert!(h.hart.parked().is_none(), "awake and not held");
    h.hart.lines.set_hold(true);
    assert_eq!(h.hart.parked(), Some(u64::MAX));
    assert_eq!(h.hart.run_budget(1000), 1000, "the whole budget passes");
    assert_eq!(h.hart.pc(), pc, "and nothing executed");
    assert_eq!(h.hart.csrs().mcycle, mcycle, "on a stopped clock");
    h.hart.request_reset();
    assert_eq!(h.hart.run_budget(500), 500);
    assert_eq!(h.hart.pc(), pc, "the reset waits for the supply");
    h.hart.lines.set_hold(false);
    assert!(h.hart.parked().is_none());
    h.hart.run_budget(1);
    assert_eq!(h.hart.pc(), BASE + 4, "reset, then one instruction");
    drop(pin);
}

#[test]
fn the_hints_trap_in_user_mode_under_tw() {
    for word in [H3_BLOCK, H3_UNBLOCK, WFI] {
        let h = user_mode(&[word]);
        h.csrw(num::PMPADDR0, ((BASE >> 2) as u32) | 0x1_ffff);
        h.csrw(num::PMPCFG0, 0x18 | 0b111);
        h.csrw(num::MSTATUS, status::TW as u32);
        enter_user(&h);
        h.steps(1);
        assert_eq!(h.hart.csrs().mcause, cause::ILLEGAL_INSN, "{word:#x}");
    }
}

// ---------------------------------------------------------------------------
// Timing (§3.8.7)
// ---------------------------------------------------------------------------

/// The cycles `program` takes from reset to `n` steps on, with `setup`
/// applied first.
fn cycles(program: &[u32], n: usize, setup: impl FnOnce(&H3)) -> u64 {
    let h = H3::new(&words(program));
    setup(&h);
    h.steps(n)
}

const fn op_r(funct7: u32, funct3: u32, rd: u32, rs1: u32, rs2: u32) -> u32 {
    0x33 | (rd << 7) | (funct3 << 12) | (rs1 << 15) | (rs2 << 20) | (funct7 << 25)
}
const fn addi(rd: u32, rs1: u32, imm: i32) -> u32 {
    0x13 | (rd << 7) | (rs1 << 15) | (((imm as u32) & 0xfff) << 20)
}
const fn lw(rd: u32, rs1: u32, imm: i32) -> u32 {
    0x2003 | (rd << 7) | (rs1 << 15) | (((imm as u32) & 0xfff) << 20)
}
const fn sw(rs2: u32, rs1: u32) -> u32 {
    0x2023 | (rs1 << 15) | (rs2 << 20)
}
const fn branch(funct3: u32, rs1: u32, rs2: u32, imm: i32) -> u32 {
    let imm = imm as u32;
    0x63 | (((imm >> 11) & 1) << 7)
        | (((imm >> 1) & 0xf) << 8)
        | (funct3 << 12)
        | (rs1 << 15)
        | (rs2 << 20)
        | (((imm >> 5) & 0x3f) << 25)
        | (((imm >> 12) & 1) << 31)
}
const fn jal(rd: u32, imm: i32) -> u32 {
    let imm = imm as u32;
    0x6f | (rd << 7)
        | (((imm >> 12) & 0xff) << 12)
        | (((imm >> 11) & 1) << 20)
        | (((imm >> 1) & 0x3ff) << 21)
        | (((imm >> 20) & 1) << 31)
}

#[test]
fn an_instruction_is_a_cycle_whatever_it_reads_or_writes() {
    let ram = |h: &H3| h.hart.set_x(A1, BASE + 0x100);
    assert_eq!(cycles(&[addi(A0, A0, 1)], 1, |_| ()), 1);
    assert_eq!(cycles(&[op_r(1, 0, A0, A1, A2)], 1, |_| ()), 1, "mul");
    assert_eq!(cycles(&[lw(A0, A1, 0)], 1, ram), 1, "a load");
    assert_eq!(cycles(&[sw(A0, A1)], 1, ram), 1, "a store");
    assert_eq!(
        cycles(&[0x73 | (A0 << 7) | (2 << 12) | (0x340 << 20)], 1, |_| ()),
        1,
        "csrr"
    );
    // A generic hart of the same shape still counts bus accesses.
    let mut cfg = Config::hazard3();
    cfg.part = Part::Generic;
    cfg.pmp_count = 0;
    let h = H3::with(cfg, &words(&[lw(A0, A1, 0)]));
    h.hart.set_x(A1, BASE + 0x100);
    assert_eq!(h.steps(1), 3, "two fetch parcels and the load");
}

#[test]
fn a_load_stalls_the_instruction_that_needs_its_result_a_stage_early() {
    let ram = |h: &H3| {
        h.hart.set_x(A1, BASE + 0x100);
        h.put_word(BASE + 0x100, (BASE + 0x100) as u32);
    };
    // Independent: 1 + 1.
    assert_eq!(cycles(&[lw(A0, A1, 0), addi(A2, A2, 1)], 2, ram), 2);
    // Dependent: 1 + 2.
    assert_eq!(cycles(&[lw(A0, A1, 0), addi(A2, A0, 1)], 2, ram), 3);
    // "load data -> load address would qualify".
    assert_eq!(cycles(&[lw(A0, A1, 0), lw(A2, A0, 0)], 2, ram), 3);
    // "A load data -> store data dependency is not an example of this".
    assert_eq!(cycles(&[lw(A0, A1, 0), sw(A0, A1)], 2, ram), 2);
    // … but the store's address is.
    assert_eq!(cycles(&[lw(A0, A1, 0), sw(A2, A0)], 2, ram), 3);
    // Only the very next instruction.
    assert_eq!(
        cycles(&[lw(A0, A1, 0), addi(A2, A2, 1), addi(A2, A0, 1)], 3, ram),
        3
    );
}

#[test]
fn jumps_are_two_cycles_and_a_misaligned_32_bit_target_one_more() {
    assert_eq!(cycles(&[jal(0, 8)], 1, |_| ()), 2);
    // jalr x0, 0(a1)
    assert_eq!(
        cycles(&[0x0005_8067], 1, |h| h.hart.set_x(A1, BASE + 0x100)),
        2
    );
    // To a 32-bit instruction at an address that is 2 mod 4: 2, then 1 + 1.
    let h = H3::new(&[]);
    h.put_word(BASE, jal(0, 0x102));
    h.put_word(BASE + 0x102, addi(A0, A0, 1));
    h.put_word(BASE + 0x106, addi(A0, A0, 1));
    assert_eq!(h.steps(1), 2);
    assert_eq!(h.steps(1), 2, "the target's fetch is two bus cycles");
    assert_eq!(h.steps(1), 1, "and sequential fetch after it is not");
    // A 16-bit instruction there costs nothing extra.
    let h = H3::new(&[]);
    h.put_word(BASE, jal(0, 0x102));
    h.put_word(BASE + 0x102, 0x0505_0505); // c.addi a0, 1 twice
    h.steps(1);
    assert_eq!(h.steps(1), 1);
    // mret is two.
    assert_eq!(
        cycles(&[0x3020_0073], 1, |h| {
            let mut csrs = h.hart.csrs();
            csrs.mepc = BASE + 0x100;
            csrs.mstatus |= status::MPP;
            h.hart.set_csrs(csrs);
        }),
        2
    );
    // An exception is three.
    assert_eq!(cycles(&[0x0000_0073], 1, |_| ()), 3, "ecall");
    assert_eq!(cycles(&[0x0010_0073], 1, |_| ()), 3, "ebreak");
}

#[test]
fn the_predictor_learns_a_backward_branch_and_forgets_it_when_wrong() {
    // loop: addi a0, a0, -1 ; nop ; bnez a0, loop ; nop
    let program = [addi(A0, A0, -1), NOP, branch(1, A0, 0, -8), NOP];
    let h = H3::new(&words(&program));
    h.hart.set_x(A0, 4);
    // First pass: the taken backward branch is a misprediction.
    assert_eq!(h.steps(3), 1 + 1 + 2);
    // Second and third: predicted, one cycle.
    assert_eq!(h.steps(3), 3);
    assert_eq!(h.steps(3), 3);
    // Last: predicted taken and not taken, so a penalty, and it is forgotten.
    assert_eq!(h.steps(3), 1 + 1 + 2);
    assert_eq!(h.hart.pc(), BASE + 12);

    // A forward branch is predicted not taken: free when it is not, a cycle
    // when it is, and it never enters the buffer.
    assert_eq!(
        cycles(&[branch(0, A0, A1, 8)], 1, |h| h.hart.set_x(A0, 1)),
        1
    );
    let taken = [branch(0, 0, 0, 8), NOP, jal(0, -8)];
    let h = H3::new(&words(&taken));
    assert_eq!(h.steps(1), 2);
    h.steps(1);
    assert_eq!(h.steps(1), 2, "still not predicted");
}

#[test]
fn the_datasheets_copy_loop_takes_fifty_two_cycles_for_ten_bytes() {
    // §3.8.7.10: beqz a2, 2f ; add a2, a2, a1 ;
    // 1: lbu a3, (a1) ; sb a3, (a0) ; addi a0, a0, 1 ; addi a1, a1, 1 ;
    //    bltu a1, a2, 1b ; 2:
    let program = [
        branch(0, A2, 0, 28),
        op_r(0, 0, A2, A2, A1),
        0x0005_c683, // lbu a3, 0(a1)
        0x00d5_0023, // sb a3, 0(a0)
        addi(A0, A0, 1),
        addi(A1, A1, 1),
        branch(6, A1, A2, -16),
    ];
    let h = H3::new(&words(&program));
    h.hart.set_x(A0, BASE + 0x200);
    h.hart.set_x(A1, BASE + 0x100);
    h.hart.set_x(A2, 10);
    h.steps(2);
    assert_eq!(h.steps(50), 52, "5 an iteration, and a penalty at each end");
    assert_eq!(h.hart.pc(), BASE + 28);
}

#[test]
fn a_delay_loop_of_one_16_bit_instruction_is_never_predicted() {
    // §3.8.7.10.1. `c.addi a0, -1` at a 32-bit-aligned address, then
    // `bgez a0, .-2`: three cycles an iteration.
    let h = H3::new(&[
        0x157d,
        (branch(5, A0, 0, -2) & 0xffff) as u16,
        (branch(5, A0, 0, -2) >> 16) as u16,
    ]);
    h.hart.set_x(A0, 10);
    for _ in 0..5 {
        assert_eq!(h.steps(2), 3);
    }
    // The same loop with a 32-bit body is two.
    let h = H3::new(&words(&[addi(A0, A0, -1), branch(5, A0, 0, -4)]));
    h.hart.set_x(A0, 10);
    assert_eq!(h.steps(2), 3, "the first branch mispredicts");
    for _ in 0..5 {
        assert_eq!(h.steps(2), 2);
    }
}

#[test]
fn division_atomics_and_the_stack_instructions_cost_what_the_table_says() {
    let operands = |a: u32, b: u32| {
        move |h: &H3| {
            h.hart.set_x(A1, u64::from(a));
            h.hart.set_x(A2, u64::from(b));
        }
    };
    assert_eq!(
        cycles(&[op_r(1, 5, A0, A1, A2)], 1, operands(100, 7)),
        18,
        "divu"
    );
    assert_eq!(
        cycles(&[op_r(1, 7, A0, A1, A2)], 1, operands(100, 7)),
        18,
        "remu"
    );
    assert_eq!(
        cycles(&[op_r(1, 4, A0, A1, A2)], 1, operands(100, 7)),
        18,
        "div"
    );
    assert_eq!(
        cycles(&[op_r(1, 4, A0, A1, A2)], 1, operands(-100i32 as u32, 7)),
        19,
        "div with a sign to correct"
    );
    // amoadd.w a0, a2, (a1)
    assert_eq!(
        cycles(&[0x00c5_a52f], 1, |h| h.hart.set_x(A1, BASE + 0x100)),
        4
    );
    let stack = |h: &H3| {
        h.hart.set_x(2, BASE + 0x800);
        h.put_word(BASE + 0x800 + 16 - 4, (BASE + 0x400) as u32);
        h.put_word(BASE + 0x800 + 16 - 8, (BASE + 0x400) as u32);
        h.put_word(BASE + 0x800 + 16 - 16, (BASE + 0x400) as u32);
    };
    let c = |half: u16| {
        let h = H3::new(&[half]);
        stack(&h);
        h.steps(1)
    };
    assert_eq!(c(0xb842), 2, "cm.push {{ra}}: 1 + n");
    assert_eq!(c(0xb872), 5, "cm.push {{ra, s0-s2}}");
    assert_eq!(c(0xba42), 2, "cm.pop {{ra}}");
    assert_eq!(c(0xba72), 5, "cm.pop {{ra, s0-s2}}");
    assert_eq!(c(0xbe42), 4, "cm.popret {{ra}}: 4");
    assert_eq!(c(0xbe52), 4, "cm.popret {{ra, s0}}: 2 + n");
    assert_eq!(c(0xbe72), 6, "cm.popret {{ra, s0-s2}}");
    assert_eq!(c(0xbc42), 5, "cm.popretz {{ra}}: 5");
    assert_eq!(c(0xbc72), 7, "cm.popretz {{ra, s0-s2}}: 3 + n");
    assert_eq!(c(0xac26), 2, "cm.mvsa01");
    assert_eq!(c(0xace2), 2, "cm.mva01s");
    // wfi: "2+", and a block likewise.
    assert_eq!(cycles(&[WFI], 1, |_| ()), 2);
    assert_eq!(cycles(&[H3_BLOCK], 1, |_| ()), 2);
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

#[test]
fn part_hazard3_is_a_whole_configuration() {
    let props = Props::new().with("part", Value::Str(String::from("hazard3")));
    let hart = Hart::from_props(&props).unwrap();
    assert_eq!(hart.config(), Config::hazard3());
    assert_eq!(hart.pc(), 0x7dfc);
    assert_eq!(
        hart.config().isa_string(),
        "rv32imac_zba_zbb_zbs_zbkb_zcb_zcmp_xh3bextm_xh3irq_xh3pmpm_xh3power"
    );
    for fixed in ["xlen", "isa"] {
        let props = props.clone().with(fixed, Value::Str(String::from("rv32")));
        assert!(Hart::from_props(&props).is_err(), "{fixed} with a part");
    }
    let jit = props
        .clone()
        .with("engine", Value::Str(String::from("jit")));
    assert!(Hart::from_props(&jit).is_err());

    // A generic hart takes the same extensions by name.
    let props = Props::new()
        .with("xlen", Value::Str(String::from("rv32")))
        .with(
            "isa",
            Value::Str(String::from("imac_zba_zbb_zbs_zbkb_zcb_zcmp")),
        );
    let hart = Hart::from_props(&props).unwrap();
    let ext = hart.config().ext;
    assert!(ext.zba && ext.zbb && ext.zbs && ext.zbkb && ext.zcb && ext.zcmp);
    assert!(!ext.xh3irq && hart.config().part == Part::Generic);
    for bad in ["imafdc_zcmp", "ima_zcb", "imac_zfoo"] {
        let props = Props::new().with("isa", Value::Str(String::from(bad)));
        assert!(Hart::from_props(&props).is_err(), "{bad}");
    }
}

#[test]
fn the_pins_are_the_interrupt_controllers_and_the_unblock_signal() {
    let hart = Hart::new(Config::hazard3());
    assert!(hart.sink("irq0", &[]).is_some());
    assert!(hart.sink("irq51", &[]).is_some());
    assert!(hart.sink("irq52", &[]).is_none());
    assert!(hart.sink("unblock-in", &[]).is_some());
    assert!(hart.sink("mtip", &[]).is_some());
    assert!(hart.sink("msip", &[]).is_some());
    assert!(
        hart.sink("meip", &[]).is_none(),
        "meip is the controller's output"
    );
    let generic = Hart::new(Config::rv64gc());
    assert!(generic.sink("irq0", &[]).is_none());
    assert!(generic.sink("unblock-in", &[]).is_none());
    assert!(generic.sink("meip", &[]).is_some());
}

#[test]
fn a_hazard3_saves_and_loads_to_an_identical_state() -> Result<()> {
    let h = H3::new(&words(&[lw(A0, A1, 0), H3_BLOCK]));
    h.hart.set_x(A1, BASE + 0x100);
    h.csrw(num::MEIEA, 0x00ff_0001);
    h.csrw(num::MEIFA, 0x0003_0002);
    h.csrw(num::MEIPRA, 0x4321_0003);
    h.csrw(num::MEICONTEXT, 0x5403_0121);
    h.csrw(num::PMPCFGM0, 0x5a);
    h.csrw(num::MSLEEP, 5);
    h.csrw(num::PMPADDR0 + 3, 0x0800_00ff);
    h.hart.lines.set_irq(17, true);
    h.hart.lines.set_irq(44, true);
    // A block under way, and an unblock on the input.
    h.steps(2);
    h.hart.lines.set_unblock();

    let snapshot = |hart: &Hart| -> Result<Vec<u8>> {
        let mut shape = MachineShape::new();
        shape.add_device("hart", CLASS.name)?;
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("hart", CLASS.name, CLASS.version)?;
            hart.save(&mut chunk)?;
        }
        w.to_vec()
    };
    let bytes = snapshot(&h.hart)?;

    let other = H3::new(&[]);
    let reader = StateReader::new(&bytes)?;
    let chunk = reader.load("hart", CLASS.name, CLASS.version, &Migrations::new())?;
    let mut cr = chunk.reader();
    other.hart.load(&mut cr)?;
    cr.end()?;
    assert_eq!(
        snapshot(&other.hart)?,
        bytes,
        "a round trip must be a fixed point"
    );
    assert_eq!(other.hart.lines.irq(), (1 << 17) | (1 << 44));
    let csrs = other.hart.csrs();
    assert_eq!(csrs.meiea, 0xff << 16);
    assert_eq!(csrs.pmpcfgm0, 0x5a);
    // The restored hart is blocked with the signal latched: its next step
    // goes on past the block, as the saved one's would.
    for (n, word) in [lw(A0, A1, 0), H3_BLOCK, NOP].iter().enumerate() {
        other.put_word(BASE + 4 * n as u64, *word);
    }
    other.steps(1);
    assert_eq!(other.hart.pc(), BASE + 12);

    // And a reset puts the part's own values back.
    other.hart.reset(ResetKind::Cold);
    assert_eq!(other.hart.csrs().mtvec, 0x7ffc);
    assert_eq!(other.hart.lines.irq(), 0);
    Ok(())
}
