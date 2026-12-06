//! The disassembler, generated from the same table the interpreter decodes
//! with.
//!
//! Nothing here knows an opcode: every mnemonic comes from
//! [`isa::Op::mnemonic`] and every operand layout from [`isa::Fmt`], so a row
//! added to [`isa::TABLE`] disassembles with no edit here. Branch, call and
//! literal targets are resolved to absolute addresses, and the operand
//! spelling follows the manual's assembler syntax (chapter 6, "Assembler
//! Syntax") so a listing can be fed back to an assembler.

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;
use core::fmt;

use super::isa::{self, AR_NAMES, Fmt};

/// One disassembled instruction.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Disassembled {
    /// Where it starts.
    pub addr: u64,
    /// How many bytes it occupies: 2 or 3.
    pub len: u64,
    /// The raw encoding, little-endian in the low bytes.
    pub encoding: u32,
    /// The assembly text.
    pub text: String,
}

impl fmt::Display for Disassembled {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.len == 2 {
            write!(
                f,
                "{:08x}: {:04x}    {}",
                self.addr, self.encoding, self.text
            )
        } else {
            write!(f, "{:08x}: {:06x}  {}", self.addr, self.encoding, self.text)
        }
    }
}

fn a(i: u32) -> &'static str {
    AR_NAMES[(i & 15) as usize]
}

/// A signed decimal, as the assembler accepts it.
fn signed(v: u32) -> String {
    format!("{}", v as i32)
}

/// The MAC16 operand halves, `ll`/`hl`/`lh`/`hh`, from `op1[1:0]`.
fn halves(w: u32) -> &'static str {
    match isa::op1(w) & 3 {
        0 => "ll",
        1 => "hl",
        2 => "lh",
        _ => "hh",
    }
}

/// Format one instruction word at `pc`.
///
/// `word` carries the instruction's bytes little-endian; a word no row
/// decodes is printed as data.
#[must_use]
pub fn disassemble(word: u32, pc: u32) -> String {
    let Some(insn) = isa::decode(word) else {
        return format!(
            ".byte 0x{:02x}, 0x{:02x}, 0x{:02x}",
            word & 0xff,
            (word >> 8) & 0xff,
            (word >> 16) & 0xff
        );
    };
    let w = word;
    let (r, s, t) = (isa::r(w), isa::s(w), isa::t(w));
    let mnemonic = insn.op.mnemonic().replace('*', halves(w));
    let ops = match insn.fmt {
        Fmt::None => String::new(),
        Fmt::Rrr => format!("{}, {}, {}", a(r), a(s), a(t)),
        Fmt::Rt => format!("{}, {}", a(r), a(t)),
        Fmt::Rs => format!("{}, {}", a(r), a(s)),
        Fmt::Ts => format!("{}, {}", a(t), a(s)),
        Fmt::S | Fmt::TlbS => a(s).into(),
        Fmt::Slli => format!("{}, {}, {}", a(r), a(s), isa::slli_amount(w)),
        Fmt::Srai => format!("{}, {}, {}", a(r), a(t), isa::srai_amount(w)),
        Fmt::Srli => format!("{}, {}, {}", a(r), a(t), s),
        Fmt::Extui => format!(
            "{}, {}, {}, {}",
            a(r),
            a(t),
            isa::extui_shift(w),
            isa::extui_bits(w)
        ),
        Fmt::Ssai => format!("{}", isa::ssai_amount(w)),
        Fmt::Sext => format!("{}, {}, {}", a(r), a(s), t + 7),
        Fmt::Sr => match isa::sr_name(isa::sr(w)) {
            Some(name) => {
                return format!("{}.{name} {}", insn.op.mnemonic(), a(t));
            }
            None => format!("{}, {}", a(t), isa::sr(w)),
        },
        Fmt::Rur => match isa::ur_name(isa::ur_read(w)) {
            Some(name) => return format!("rur.{name} {}", a(r)),
            None => format!("{}, {}", a(r), isa::ur_read(w)),
        },
        Fmt::Wur => match isa::ur_name(isa::sr(w)) {
            Some(name) => return format!("wur.{name} {}", a(t)),
            None => format!("{}, {}", a(t), isa::sr(w)),
        },
        Fmt::Rsil => format!("{}, {}", a(t), s),
        Fmt::ImmS | Fmt::NarrowBreak => format!("{s}"),
        Fmt::Break => format!("{s}, {t}"),
        Fmt::Rotw => signed(isa::sext(t, 4)),
        Fmt::BoolReduce => format!("b{t}, b{s}"),
        Fmt::Bool3 => format!("b{r}, b{s}, b{t}"),
        Fmt::MovBool => format!("{}, {}, b{t}", a(r), a(s)),
        Fmt::Tlb => format!("{}, {}", a(t), a(s)),
        Fmt::L32r => format!("{}, 0x{:08x}", a(t), isa::l32r_addr(pc, w)),
        Fmt::Mem1 => format!("{}, {}, {}", a(t), a(s), isa::imm8(w)),
        Fmt::Mem2 => format!("{}, {}, {}", a(t), a(s), isa::imm8(w) << 1),
        Fmt::Mem4 => format!("{}, {}, {}", a(t), a(s), isa::imm8(w) << 2),
        Fmt::Addi => format!("{}, {}, {}", a(t), a(s), signed(isa::sext(isa::imm8(w), 8))),
        Fmt::Addmi => format!(
            "{}, {}, {}",
            a(t),
            a(s),
            signed(isa::sext(isa::imm8(w), 8) << 8)
        ),
        Fmt::Movi => format!("{}, {}", a(t), signed(isa::movi_imm(w))),
        Fmt::Call => format!("0x{:08x}", isa::call_target(pc, w)),
        Fmt::Jump => format!("0x{:08x}", isa::jump_target(pc, w)),
        Fmt::BranchRr => format!("{}, {}, 0x{:08x}", a(s), a(t), isa::bri8_target(pc, w)),
        Fmt::BranchImm => format!(
            "{}, {}, 0x{:08x}",
            a(s),
            signed(isa::B4CONST[r as usize]),
            isa::bri8_target(pc, w)
        ),
        Fmt::BranchImmU => format!(
            "{}, {}, 0x{:08x}",
            a(s),
            isa::B4CONSTU[r as usize],
            isa::bri8_target(pc, w)
        ),
        Fmt::BranchBit => format!(
            "{}, {}, 0x{:08x}",
            a(s),
            isa::bbi_bit(w),
            isa::bri8_target(pc, w)
        ),
        Fmt::BranchZ => format!("{}, 0x{:08x}", a(s), isa::bri12_target(pc, w)),
        Fmt::BranchBool => format!("b{s}, 0x{:08x}", isa::bri8_target(pc, w)),
        Fmt::Loop => format!("{}, 0x{:08x}", a(s), isa::loop_end(pc, w)),
        Fmt::Entry => format!("{}, {}", a(s), ((w >> 12) & 0xfff) << 3),
        Fmt::E32 => format!("{}, {}, {}", a(t), a(s), signed(isa::e32_offset(w))),
        Fmt::NarrowMem => format!("{}, {}, {}", a(t), a(s), r << 2),
        Fmt::NarrowAddi => format!("{}, {}, {}", a(r), a(s), signed(isa::addi_n_imm(w))),
        Fmt::NarrowMovi => format!("{}, {}", a(s), signed(isa::movi_n_imm(w))),
        Fmt::NarrowBranch => format!("{}, 0x{:08x}", a(s), isa::narrow_branch_target(pc, w)),
        Fmt::FRrr => format!("f{r}, f{s}, f{t}"),
        Fmt::FRs => format!("f{r}, f{s}"),
        Fmt::FConst => format!("f{r}, {s}"),
        Fmt::FToInt => format!("{}, f{s}, {t}", a(r)),
        Fmt::IntToF => format!("f{r}, {}, {t}", a(s)),
        Fmt::Rfr => format!("{}, f{s}", a(r)),
        Fmt::Wfr => format!("f{r}, {}", a(s)),
        Fmt::FCmp => format!("b{r}, f{s}, f{t}"),
        Fmt::FMovA => format!("f{r}, f{s}, {}", a(t)),
        Fmt::FMovB => format!("f{r}, f{s}, b{t}"),
        Fmt::FMem => format!("f{t}, {}, {}", a(s), isa::imm8(w) << 2),
        Fmt::FMemX => format!("f{r}, {}, {}", a(s), a(t)),
        Fmt::MacAa => format!("{}, {}", a(s), a(t)),
        Fmt::MacAd => format!("{}, m{}", a(s), 2 + ((t >> 2) & 1)),
        Fmt::MacDa => format!("m{}, {}", (r >> 2) & 1, a(t)),
        Fmt::MacDd => format!("m{}, m{}", (r >> 2) & 1, 2 + ((t >> 2) & 1)),
        Fmt::MacDaLd => format!("m{}, {}, m{}, {}", r & 3, a(s), (r >> 2) & 1, a(t)),
        Fmt::MacDdLd => format!(
            "m{}, {}, m{}, m{}",
            r & 3,
            a(s),
            (r >> 2) & 1,
            2 + ((t >> 2) & 1)
        ),
        Fmt::MacLd => format!("m{}, {}", r & 3, a(s)),
        Fmt::Pie => super::pie::operands_text(insn.op, w),
    };
    if ops.is_empty() {
        mnemonic
    } else {
        format!("{mnemonic} {ops}")
    }
}

/// Disassemble `count` instructions starting at `pc`, reading bytes through
/// `read`. Stops early at a byte that cannot be read.
pub fn disassemble_run(
    pc: u32,
    count: usize,
    density: bool,
    mut read: impl FnMut(u32) -> Option<u8>,
) -> Vec<Disassembled> {
    let mut out = Vec::with_capacity(count);
    let mut at = pc;
    for _ in 0..count {
        let Some(b0) = read(at) else { break };
        let len = u32::from(isa::length(b0, density));
        let mut word = u32::from(b0);
        let mut ok = true;
        for i in 1..len {
            match read(at.wrapping_add(i)) {
                Some(b) => word |= u32::from(b) << (8 * i),
                None => {
                    ok = false;
                    break;
                }
            }
        }
        if !ok {
            break;
        }
        out.push(Disassembled {
            addr: u64::from(at),
            len: u64::from(len),
            encoding: word,
            text: disassemble(word, at),
        });
        at = at.wrapping_add(len);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_listing_reads_like_the_manuals_syntax() {
        let cases: &[(u32, u32, &str)] = &[
            (0x004136, 0x4000_0000, "entry a1, 32"),
            (0x00f01d, 0x4000_0000, "retw.n"),
            (0x203220, 0x4000_0000, "or a3, a2, a2"),
            (0x2aa022, 0x4000_0000, "movi a2, 42"),
            (0x0c0c, 0, "movi.n a12, 0"),
            (0x13e620, 0, "wsr.ps a2"),
            (0x03e620, 0, "rsr.ps a2"),
            (0x0020f0, 0, "nop"),
        ];
        for &(word, pc, text) in cases {
            assert_eq!(disassemble(word, pc), text, "{word:06x}");
        }
    }

    #[test]
    fn every_row_disassembles_to_its_own_mnemonic() {
        for insn in isa::TABLE {
            let text = disassemble(insn.bits, 0);
            let want = insn.op.mnemonic().replace('*', "ll");
            assert!(
                text == want
                    || text.starts_with(&format!("{want} "))
                    || text.starts_with(&format!("{want}.")),
                "{} printed as {text}",
                insn.op.mnemonic()
            );
        }
    }

    #[test]
    fn targets_are_resolved_to_absolute_addresses() {
        // `j` with offset -4 at 0x100: 0x100 + 4 - 4 = 0x100 (a spin).
        let j = (0x3ffffc << 6) | 0x06;
        assert_eq!(disassemble(j, 0x100), "j 0x00000100");
        // `beqz a2, .+8`: imm12 = 4 → pc + 4 + 4.
        let beqz = (4 << 12) | (2 << 8) | 0x16;
        assert_eq!(disassemble(beqz, 0x200), "beqz a2, 0x00000208");
    }
}
