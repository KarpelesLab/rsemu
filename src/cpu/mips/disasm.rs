//! The disassembler, generated from the same table the interpreter decodes
//! with.
//!
//! CLAUDE.md is explicit that the disassembler is not a side project: gdb and
//! the monitor both need it, and writing the instruction set out twice is how
//! the two drift. So nothing here knows an opcode: every mnemonic comes from
//! [`isa::Op::mnemonic`] and every operand layout from [`isa::Fmt`]. Adding an
//! instruction to [`isa::TABLE`] makes it disassemble with no edit here.
//!
//! Branch and jump targets are resolved to absolute addresses, because that is
//! what a listing is for. Note that a MIPS displacement is relative to the
//! **delay slot** rather than to the branch, so the arithmetic here is not
//! `pc + imm * 4` and a reader who assumes it is will be one word out.

use alloc::format;
use alloc::string::{String, ToString};
use alloc::vec::Vec;
use core::fmt;

use super::cp0;
use super::isa::{self, Fmt, Op, REG_NAMES};

/// One disassembled instruction.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Disassembled {
    /// Where it starts.
    pub addr: u64,
    /// How many bytes it occupies. Always four — every MIPS I instruction is
    /// one word — and present so a caller can walk a listing the same way it
    /// walks a variable-length one.
    pub len: u64,
    /// The raw encoding.
    pub encoding: u32,
    /// The assembly text.
    pub text: String,
    /// Whether the instruction that follows is in this one's **delay slot**.
    ///
    /// A listing that does not say so is misleading: the next line executes
    /// before control transfers, which is the opposite of what a reader used
    /// to any other architecture will assume.
    pub delay_slot: bool,
}

impl fmt::Display for Disassembled {
    /// The one-line form a monitor listing wants.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:08x}: {:08x}  {}", self.addr, self.encoding, self.text)
    }
}

/// A general register's ABI name.
fn r(i: u32) -> &'static str {
    REG_NAMES[(i & 31) as usize]
}

/// A signed immediate, in the form an assembler would accept.
fn simm(word: u32) -> String {
    let v = (word & 0xffff) as u16 as i16;
    if v.unsigned_abs() < 10 {
        format!("{v}")
    } else if v < 0 {
        format!("-0x{:x}", v.unsigned_abs())
    } else {
        format!("0x{v:x}")
    }
}

/// A CP0 register, by name where it has one.
fn cp0_reg(n: u32) -> String {
    match cp0::reg::name(n) {
        Some(name) => format!("${name}"),
        None => format!("$c0_{n}"),
    }
}

/// Format one instruction word.
///
/// `pc` is the instruction's own address, which is what branch and jump
/// targets are resolved against.
#[must_use]
pub fn format_word(word: u32, pc: u32) -> String {
    // The canonical `nop`. Every MIPS assembler emits `sll $zero, $zero, 0`
    // for it, and printing the long form would make a listing unreadable.
    if word == 0 {
        return "nop".to_string();
    }
    let Some(insn) = isa::decode(word) else {
        return format!(".word 0x{word:08x}");
    };
    let m = insn.op.mnemonic();
    let rs = isa::rs(word);
    let rt = isa::rt(word);
    let rd = isa::rd(word);
    let delay_pc = pc.wrapping_add(4);

    match insn.fmt {
        Fmt::R => format!("{m} {}, {}, {}", r(rd), r(rs), r(rt)),
        Fmt::Shift => format!("{m} {}, {}, {}", r(rd), r(rt), isa::sa(word)),
        Fmt::ShiftV => format!("{m} {}, {}, {}", r(rd), r(rt), r(rs)),
        Fmt::I => {
            // The logical immediates are zero-extended and read better in hex;
            // the arithmetic ones are sign-extended and read better signed.
            match insn.op {
                Op::Andi | Op::Ori | Op::Xori => {
                    format!("{m} {}, {}, 0x{:x}", r(rt), r(rs), isa::imm(word))
                }
                _ => format!("{m} {}, {}, {}", r(rt), r(rs), simm(word)),
            }
        }
        Fmt::Mem => format!("{m} {}, {}({})", r(rt), simm(word), r(rs)),
        Fmt::Lui => format!("{m} {}, 0x{:x}", r(rt), isa::imm(word)),
        Fmt::Branch => format!(
            "{m} {}, {}, 0x{:08x}",
            r(rs),
            r(rt),
            isa::branch_target(delay_pc, word)
        ),
        Fmt::BranchZ => format!(
            "{m} {}, 0x{:08x}",
            r(rs),
            isa::branch_target(delay_pc, word)
        ),
        Fmt::Jump => format!("{m} 0x{:08x}", isa::jump_target(delay_pc, word)),
        Fmt::Rs | Fmt::MoveTo => format!("{m} {}", r(rs)),
        Fmt::JumpLink => {
            // `jalr $ra, rs` is the common form and the assembler lets it be
            // written with one operand, so print it that way. `$zero` is *not*
            // the same thing — it discards the link — so it prints in full.
            if rd == 31 {
                format!("{m} {}", r(rs))
            } else {
                format!("{m} {}, {}", r(rd), r(rs))
            }
        }
        Fmt::Rd => format!("{m} {}", r(rd)),
        Fmt::HiLo => format!("{m} {}, {}", r(rs), r(rt)),
        Fmt::Code => {
            let code = isa::code(word);
            if code == 0 {
                m.to_string()
            } else {
                format!("{m} 0x{code:x}")
            }
        }
        Fmt::Cop0Move => format!("{m} {}, {}", r(rt), cp0_reg(rd)),
        Fmt::None => m.to_string(),
        Fmt::CopFun => format!("{m} 0x{:07x}", isa::cofun(word)),
        Fmt::CopMem => format!("{m} $c{rt}, {}({})", simm(word), r(rs)),
    }
}

/// Disassemble one instruction, reading its word through `read`.
///
/// `read` returns `None` for an address that cannot be read at all, which is
/// what a listing that walks off the end of a mapped region gets.
#[must_use]
pub fn disassemble_one(pc: u32, read: &mut impl FnMut(u64) -> Option<u32>) -> Option<Disassembled> {
    let word = read(u64::from(pc))?;
    Some(Disassembled {
        addr: u64::from(pc),
        len: 4,
        encoding: word,
        text: format_word(word, pc),
        delay_slot: isa::decode(word).is_some_and(|i| i.is_branch()),
    })
}

/// Disassemble a run of instructions.
#[must_use]
pub fn disassemble_run(
    pc: u32,
    count: usize,
    mut read: impl FnMut(u64) -> Option<u32>,
) -> Vec<Disassembled> {
    let mut out = Vec::with_capacity(count);
    let mut at = pc;
    for _ in 0..count {
        let Some(one) = disassemble_one(at, &mut read) else {
            break;
        };
        at = at.wrapping_add(4);
        out.push(one);
    }
    out
}

#[cfg(test)]
mod tests;
