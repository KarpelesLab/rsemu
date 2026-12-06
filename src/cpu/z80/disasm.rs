//! The disassembler, generated from the same tables the interpreter decodes
//! with.
//!
//! Not a side project: gdb's `disassemble`, the monitor's single-step display
//! and any trace log need it, and CLAUDE.md forbids describing the instruction
//! set twice. Everything here reads [`isa`](super::isa); there is no second
//! opcode list to keep in step, and the index pages are derived by the same
//! two functions the interpreter uses.
//!
//! ```
//! use rsemu::cpu::z80::disasm::disassemble;
//!
//! let d = disassemble(0x8000, &[0xdd, 0x36, 0x05, 0x42]);
//! assert_eq!(format!("{d}"), "LD (IX+$05),$42");
//! assert_eq!(d.len, 4);
//!
//! // The undocumented DDCB forms write a register as well as memory, and the
//! // disassembly says so rather than hiding it.
//! let d = disassemble(0x8000, &[0xdd, 0xcb, 0xfe, 0x00]);
//! assert_eq!(format!("{d}"), "RLC (IX-$02),B");
//! ```

use alloc::string::String;
use core::fmt;

use super::isa::{Class, Cond, Index, Insn, Operand, decode, decode_cb, decode_ddcb};
use super::isa::{decode_ed, index_substitute};

/// Which opcode page an encoding ended up on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Page {
    /// No prefix.
    Base,
    /// The `$cb` page.
    Cb,
    /// The `$ed` page.
    Ed,
    /// The `$dd`/`$fd` view of the base page.
    Index,
    /// The `$dd $cb d` / `$fd $cb d` page.
    IndexCb,
}

/// How many bytes [`disassemble`] will look at.
///
/// Four is the longest Z80 instruction (`DD CB d op`). A run of redundant
/// index prefixes needs no extra room: every prefix but the last decodes as a
/// one-byte unit of its own, which is also how the core steps through it.
pub const WINDOW: usize = 4;

/// One decoded instruction at a known address.
///
/// Carries the decoded row *and* the raw fields, so a monitor can print
/// `8000: dd 36 05 42  LD (IX+$05),$42` without decoding twice.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Disassembled {
    /// Address the instruction was decoded at.
    pub pc: u16,
    /// The opcode byte of the page the instruction finally landed on.
    pub opcode: u8,
    /// Which page that was.
    pub page: Page,
    /// The index register a `$dd`/`$fd` prefix selected, if any.
    pub index: Option<Index>,
    /// The table row for this encoding, index substitution applied.
    pub insn: Insn,
    /// The signed displacement of an `(IX+d)` operand. Zero when there is
    /// none.
    pub displacement: i8,
    /// The immediate operand, whether one byte or two. Zero when there is
    /// none.
    pub immediate: u16,
    /// How many bytes the instruction occupies, every prefix included.
    pub len: u8,
    /// Whether every byte the instruction needs was available.
    ///
    /// A monitor disassembling to the end of a buffer, or across an unmapped
    /// page, gets a best-effort decode with the missing bytes read as zero
    /// rather than a panic — but it is told.
    pub truncated: bool,
}

impl Disassembled {
    /// The address a [`Operand::Rel`] branch would jump to.
    ///
    /// The displacement is signed and counts from the *next* instruction.
    /// Returns `None` for everything but `JR` and `DJNZ`.
    #[must_use]
    pub const fn branch_target(&self) -> Option<u16> {
        if matches!(self.insn.src, Operand::Rel) {
            // Guest arithmetic wraps: a branch near $ffff wraps to $0000, and
            // that is the address the CPU jumps to.
            Some(
                self.pc
                    .wrapping_add(self.len as u16)
                    .wrapping_add(self.immediate as u8 as i8 as u16),
            )
        } else {
            None
        }
    }

    /// The address the instruction ultimately reads or writes, where that can
    /// be known without the register file.
    #[must_use]
    pub const fn static_target(&self) -> Option<u16> {
        if matches!(self.insn.dst, Operand::Abs) || matches!(self.insn.src, Operand::Abs) {
            Some(self.immediate)
        } else {
            self.branch_target()
        }
    }

    /// Whether the encoding is undocumented.
    #[must_use]
    pub const fn is_undocumented(&self) -> bool {
        matches!(self.insn.class, Class::Undocumented)
    }
}

/// Render one operand with the instruction's actual bytes filled in.
fn write_operand(f: &mut fmt::Formatter<'_>, d: &Disassembled, operand: Operand) -> fmt::Result {
    match operand {
        Operand::None => Ok(()),
        Operand::Reg(r) => f.write_str(r.name()),
        Operand::Reg16(r) => f.write_str(r.name()),
        Operand::Ind(r) => write!(f, "({})", r.name()),
        Operand::Ptr(r) => write!(f, "({})", r.name()),
        Operand::Idx(r) => {
            // Assembler convention writes the sign, so an unsigned magnitude
            // reads correctly either way.
            if d.displacement < 0 {
                write!(f, "({}-${:02x})", r.name(), d.displacement.unsigned_abs())
            } else {
                write!(f, "({}+${:02x})", r.name(), d.displacement)
            }
        }
        Operand::Imm8 => write!(f, "${:02x}", d.immediate as u8),
        Operand::Imm16 => write!(f, "${:04x}", d.immediate),
        Operand::Abs => write!(f, "(${:04x})", d.immediate),
        // A branch is far more useful as a target than as a displacement,
        // which is why the raw byte stays in `immediate` for anyone who wants
        // it.
        Operand::Rel => write!(
            f,
            "${:04x}",
            d.branch_target().expect("a relative operand has a target")
        ),
        Operand::Bit(n) => write!(f, "{n}"),
        Operand::Rst(n) => write!(f, "${n:02x}"),
        Operand::Mode(n) => write!(f, "{n}"),
        Operand::PortC => f.write_str("(C)"),
        Operand::PortImm => write!(f, "(${:02x})", d.immediate as u8),
        Operand::Zero => f.write_str("0"),
    }
}

impl fmt::Display for Disassembled {
    /// Standard Z80 assembler syntax: uppercase mnemonic, lowercase hex.
    ///
    /// Undocumented encodings are printed with no marker; the caller has
    /// [`Insn::class`] and can decide whether its audience wants a `*`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.insn.op.mnemonic())?;
        let mut wrote = false;
        if self.insn.cond != Cond::Always {
            write!(f, " {}", self.insn.cond)?;
            wrote = true;
        }
        for operand in [self.insn.dst, self.insn.src] {
            if operand == Operand::None {
                continue;
            }
            f.write_str(if wrote { "," } else { " " })?;
            wrote = true;
            write_operand(f, self, operand)?;
        }
        // The undocumented DDCB forms write a register as well as memory. It
        // is the third operand in everything but name, so it prints like one.
        if let Some(also) = self.insn.also {
            write!(f, ",{}", also.name())?;
        }
        Ok(())
    }
}

/// Decode the instruction at `pc` from `bytes`, which start at `pc`.
///
/// Never fails: every encoding on every page is defined, and the `ED` page's
/// holes decode as an undocumented `NOP` because that is what they do. A
/// buffer too short for the operand yields a decode with zeroed operand bytes
/// and [`Disassembled::truncated`] set.
///
/// An index prefix followed by another index prefix decodes as a one-byte
/// [`Op::PREFIX`](super::isa::Op::PREFIX) on its own, and only the last of a
/// run joins the instruction it modifies — Sean Young, *The Undocumented Z80
/// Documented* v0.91 §3.7: "In a large sequence of DD and FD bytes, it is the
/// last one that counts", with the listing `FD DD 00 21 00 10` → `NOP NOP NOP
/// LD HL,1000h`. The executor ends a step at the same places.
#[must_use]
pub fn disassemble(pc: u16, bytes: &[u8]) -> Disassembled {
    disassemble_from(pc, bytes, None)
}

/// [`disassemble`], for a core stopped inside a run of index prefixes.
///
/// `carried` is the prefix the core has already fetched
/// ([`Z80::pending_prefix`](super::Z80::pending_prefix)): the byte at `pc` is
/// then the opcode it applies to — or one more prefix, which replaces it and
/// decodes exactly as it would with nothing carried.
#[must_use]
pub fn disassemble_from(pc: u16, bytes: &[u8], carried: Option<Index>) -> Disassembled {
    let mut at = 0usize;
    let mut truncated = false;
    let take = |at: &mut usize, truncated: &mut bool| -> u8 {
        match bytes.get(*at) {
            Some(b) => {
                *at += 1;
                *b
            }
            None => {
                *truncated = true;
                *at += 1;
                0
            }
        }
    };

    let mut index = carried;
    let mut page = Page::Base;
    let mut opcode = take(&mut at, &mut truncated);
    if let Some(i) = Index::from_prefix(opcode) {
        // A prefix that is followed by another is a unit of its own: one
        // `M1`, and the selection passes to the later byte.
        let next_is_prefix = bytes
            .get(at)
            .is_some_and(|b| Index::from_prefix(*b).is_some());
        if next_is_prefix {
            return finish(pc, opcode, page, Some(i), decode(opcode), at, truncated);
        }
        index = Some(i);
        opcode = take(&mut at, &mut truncated);
    }
    let insn = match opcode {
        0xcb => match index {
            Some(i) => {
                page = Page::IndexCb;
                let d = take(&mut at, &mut truncated);
                opcode = take(&mut at, &mut truncated);
                let insn = decode_ddcb(opcode, i);
                let mut out = finish(pc, opcode, page, index, insn, at, truncated);
                out.displacement = d as i8;
                return out;
            }
            None => {
                page = Page::Cb;
                opcode = take(&mut at, &mut truncated);
                decode_cb(opcode)
            }
        },
        // The ED page is not indexable: a prefix in front of it is discarded.
        0xed => {
            page = Page::Ed;
            opcode = take(&mut at, &mut truncated);
            decode_ed(opcode)
        }
        other => match index {
            Some(i) => {
                page = Page::Index;
                index_substitute(decode(other), i)
            }
            None => decode(other),
        },
    };

    // The trailing operand bytes, in encoding order: an index displacement
    // comes before an immediate, which is why `LD (IX+d),n` reads `d` first.
    let mut displacement = 0i8;
    let mut immediate = 0u16;
    for operand in [insn.dst, insn.src] {
        match operand {
            Operand::Idx(_) => displacement = take(&mut at, &mut truncated) as i8,
            Operand::Imm8 | Operand::Rel | Operand::PortImm => {
                immediate = u16::from(take(&mut at, &mut truncated));
            }
            Operand::Imm16 | Operand::Abs => {
                let lo = take(&mut at, &mut truncated);
                let hi = take(&mut at, &mut truncated);
                immediate = u16::from(lo) | (u16::from(hi) << 8);
            }
            _ => {}
        }
    }
    let mut out = finish(pc, opcode, page, index, insn, at, truncated);
    out.displacement = displacement;
    out.immediate = immediate;
    out
}

fn finish(
    pc: u16,
    opcode: u8,
    page: Page,
    index: Option<Index>,
    insn: Insn,
    len: usize,
    truncated: bool,
) -> Disassembled {
    Disassembled {
        pc,
        opcode,
        page,
        index,
        insn,
        displacement: 0,
        immediate: 0,
        len: len as u8,
        truncated,
    }
}

/// Decode `count` instructions starting at `pc`, calling `fetch` for each
/// byte.
///
/// The closure is how a monitor reaches guest memory without this module
/// knowing what an address space is — and how a debugger passes a
/// side-effect-free read (`MemAttrs::debug`, `ROADMAP.md` §15 invariant 5).
/// Iteration stops early if `fetch` returns `None`.
pub fn disassemble_run(
    pc: u16,
    count: usize,
    fetch: impl FnMut(u16) -> Option<u8>,
) -> alloc::vec::Vec<Disassembled> {
    disassemble_run_from(pc, None, count, fetch)
}

/// [`disassemble_run`], with the index prefix the core has already fetched
/// applied to the first instruction — see [`disassemble_from`].
pub fn disassemble_run_from(
    pc: u16,
    carried: Option<Index>,
    count: usize,
    mut fetch: impl FnMut(u16) -> Option<u8>,
) -> alloc::vec::Vec<Disassembled> {
    let mut out = alloc::vec::Vec::with_capacity(count);
    let mut at = pc;
    let mut carried = carried;
    for _ in 0..count {
        let mut window = [0u8; WINDOW];
        let mut got = 0usize;
        for (i, slot) in window.iter_mut().enumerate() {
            // Guest arithmetic wraps: a run that reaches $ffff continues at
            // $0000, which is what the CPU would do.
            match fetch(at.wrapping_add(i as u16)) {
                Some(b) => {
                    *slot = b;
                    got += 1;
                }
                None => break,
            }
        }
        if got == 0 {
            break;
        }
        // Only the instruction at `pc` can have a prefix behind it.
        let d = disassemble_from(at, &window[..got], carried.take());
        at = at.wrapping_add(u16::from(d.len));
        let stop = d.truncated;
        out.push(d);
        if stop {
            break;
        }
    }
    out
}

/// The symbolic form of a row: mnemonic and operand *shapes*, with `n`, `nn`
/// and `d` standing in for bytes there is no instruction stream to read.
///
/// This is what `rsemu describe cpu.z80` prints, so the description of the
/// instruction set and the thing that executes it come from one table.
#[must_use]
pub fn mnemonic_and_operands(insn: Insn) -> String {
    use core::fmt::Write as _;
    let mut out = String::from(insn.op.mnemonic());
    let mut wrote = false;
    if insn.cond != Cond::Always {
        let _ = write!(out, " {}", insn.cond);
        wrote = true;
    }
    for operand in [insn.dst, insn.src] {
        if operand == Operand::None {
            continue;
        }
        out.push(if wrote { ',' } else { ' ' });
        wrote = true;
        let _ = match operand {
            Operand::Reg(r) => write!(out, "{}", r.name()),
            Operand::Reg16(r) => write!(out, "{}", r.name()),
            Operand::Ind(r) | Operand::Ptr(r) => write!(out, "({})", r.name()),
            Operand::Idx(r) => write!(out, "({}+d)", r.name()),
            Operand::Imm8 => write!(out, "n"),
            Operand::Imm16 => write!(out, "nn"),
            Operand::Abs => write!(out, "(nn)"),
            Operand::Rel => write!(out, "e"),
            Operand::Bit(n) => write!(out, "{n}"),
            Operand::Rst(n) => write!(out, "${n:02x}"),
            Operand::Mode(n) => write!(out, "{n}"),
            Operand::PortC => write!(out, "(C)"),
            Operand::PortImm => write!(out, "(n)"),
            Operand::Zero => write!(out, "0"),
            Operand::None => Ok(()),
        };
    }
    if let Some(also) = insn.also {
        let _ = write!(out, ",{}", also.name());
    }
    out
}

#[cfg(test)]
mod tests;
