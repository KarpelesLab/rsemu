//! The ESP32-S3's Processor Instruction Extensions (PIE): the vector unit
//! the LX7 in the S3 carries as coprocessor 3.
//!
//! # Sources
//!
//! The ESP32-S3 Technical Reference Manual v1.8, chapter 1 ("Processor
//! Instruction Extensions"): the register file (§1.3), and for every
//! instruction its encoding, assembler syntax and operation (§1.8). The
//! encodings below are the manual's, checked against the GNU assembler run
//! as a tool (`xtensa-esp32s3-elf-as`, assembling each row's syntax and
//! comparing the words) — which caught two of the manual's misprints:
//! `MV.QR`'s encoding is 24 bits, `10 qu[2:1] 1111 qu[0] 000 qs[2:1] 0000
//! qs[0] 00100` (the manual prints 23; `qs[0]` is bit 5, which a first
//! reading of the missing bit put at bit 6), and
//! `ST.QR`'s syntax line repeats `LD.QR`'s. `EE.ST.ACCX.IP`'s offset is
//! scaled by 8, as its operation says, not by 4 as its stated range does.
//! The user-register numbers of the state (`ACCX_0` .. `UA_STATE_3`) are
//! ESP-IDF's `tie-asm.h` for the S3 (Cadence, MIT).
//!
//! # What is here
//!
//! The register file — eight 128-bit `Q` registers, the 160-bit `QACC_H`
//! and `QACC_L`, the 40-bit `ACCX`, `SAR_BYTE`, `FFT_BIT_WIDTH` and the
//! 128-bit `UA_STATE` — with its `RUR`/`WUR` names, and the instructions
//! that move data: the loads and stores (with and without the unaligned
//! `SAR_BYTE` funnel), the byte-granular shifts of a register pair, the
//! broadcasts, the moves and the bitwise logic. That is what the
//! toolchain's `memcpy` and `memset` and ESP-IDF's coprocessor-3 context
//! switch run. The arithmetic (the `VMULAS`/`VADDS`/`FFT` families) is not
//! decoded yet: those words raise `IllegalInstructionCause`, which names
//! the gap in a panic dump.
//!
//! The rows live in [`super::isa`]'s table (requirement `pie`, operand
//! layout `Pie`); this module carries what the generic layouts cannot: each
//! row's split operand fields and its assembler operand order, both
//! generated from the manual's encoding and syntax lines, so the decoder,
//! the interpreter and the disassembler read the same description.

use super::isa::Op;

/// A named operand field of a PIE encoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum F {
    Qa,
    Qu,
    Qv,
    Qs,
    Qs0,
    Qs1,
    Qx,
    Qy,
    As,
    Ad,
    Au,
    /// The offset immediate (`imm16`/`imm8`/`imm4`/`imm` in the manual).
    Imm,
    Sar16,
    Sel4,
}

/// One operand, in assembler order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum O {
    /// A register field: `q` or `a` by the field's name.
    R(F),
    /// The signed offset, scaled by `1 << n`.
    Simm(u32),
    /// An unsigned immediate field, printed as it is.
    U(F),
    /// A literal 0 the syntax carries (`EE.SRS.ACCX au, as, 0`).
    Zero,
}

/// Each row's operand fields, as pieces `(field, low bit of the field, width,
/// position in the word)`.
fn pieces(op: Op) -> &'static [(F, u8, u8, u8)] {
    match op {
        Op::EeAndq => &[
            (F::Qa, 1, 2, 20),
            (F::Qa, 0, 1, 15),
            (F::Qy, 1, 2, 10),
            (F::Qx, 1, 2, 6),
            (F::Qy, 0, 1, 5),
            (F::Qx, 0, 1, 4),
        ],
        Op::EeLd128UsarIp => &[
            (F::Imm, 7, 1, 22),
            (F::Qu, 1, 2, 20),
            (F::Qu, 0, 1, 15),
            (F::Imm, 0, 7, 8),
            (F::As, 0, 4, 4),
        ],
        Op::EeLd128UsarXp => &[
            (F::Qu, 1, 2, 20),
            (F::Qu, 0, 1, 15),
            (F::Ad, 0, 4, 8),
            (F::As, 0, 4, 4),
        ],
        Op::EeLdAccxIp => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeLdQaccHH32Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeLdQaccHL128Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeLdQaccLH32Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeLdQaccLL128Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeLdUaStateIp => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeMovi32A => &[
            (F::Qs, 1, 2, 20),
            (F::Qs, 0, 1, 15),
            (F::Sel4, 0, 2, 10),
            (F::Au, 0, 4, 4),
        ],
        Op::EeMovi32Q => &[
            (F::Qu, 1, 2, 20),
            (F::Qu, 0, 1, 15),
            (F::Sel4, 0, 2, 10),
            (F::As, 0, 4, 4),
        ],
        Op::EeNotq => &[
            (F::Qa, 1, 2, 20),
            (F::Qa, 0, 1, 15),
            (F::Qx, 1, 2, 6),
            (F::Qx, 0, 1, 4),
        ],
        Op::EeOrq => &[
            (F::Qa, 1, 2, 20),
            (F::Qa, 0, 1, 15),
            (F::Qy, 1, 2, 10),
            (F::Qx, 1, 2, 6),
            (F::Qy, 0, 1, 5),
            (F::Qx, 0, 1, 4),
        ],
        Op::EeSlci2q => &[
            (F::Qs1, 1, 2, 20),
            (F::Qs1, 0, 1, 15),
            (F::Qs0, 0, 3, 12),
            (F::Sar16, 0, 4, 4),
        ],
        Op::EeSlcxxp2q => &[
            (F::Qs1, 1, 2, 20),
            (F::Qs1, 0, 1, 15),
            (F::Qs0, 0, 3, 12),
            (F::Ad, 0, 4, 8),
            (F::As, 0, 4, 4),
        ],
        Op::EeSrcQ => &[
            (F::Qs1, 1, 2, 20),
            (F::Qs1, 0, 1, 15),
            (F::Qs0, 0, 3, 12),
            (F::Qa, 0, 3, 4),
        ],
        Op::EeSrcQLdIp => &[
            (F::Imm, 6, 2, 24),
            (F::Imm, 2, 1, 23),
            (F::Qs1, 0, 3, 20),
            (F::Imm, 5, 1, 19),
            (F::Qu, 0, 3, 16),
            (F::Qs0, 0, 2, 14),
            (F::Imm, 3, 2, 12),
            (F::Imm, 0, 2, 8),
            (F::As, 0, 4, 4),
            (F::Qs0, 2, 1, 0),
        ],
        Op::EeSrcQLdXp => &[
            (F::Qs1, 0, 3, 20),
            (F::Qu, 0, 3, 16),
            (F::Qs0, 0, 2, 14),
            (F::Ad, 0, 4, 8),
            (F::As, 0, 4, 4),
            (F::Qs0, 2, 1, 0),
        ],
        Op::EeSrcQQup => &[
            (F::Qs1, 1, 2, 20),
            (F::Qs1, 0, 1, 15),
            (F::Qs0, 0, 3, 12),
            (F::Qa, 0, 3, 4),
        ],
        Op::EeSrci2q => &[
            (F::Qs1, 1, 2, 20),
            (F::Qs1, 0, 1, 15),
            (F::Qs0, 0, 3, 12),
            (F::Sar16, 0, 4, 4),
        ],
        Op::EeSrcxxp2q => &[
            (F::Qs1, 1, 2, 20),
            (F::Qs1, 0, 1, 15),
            (F::Qs0, 0, 3, 12),
            (F::Ad, 0, 4, 8),
            (F::As, 0, 4, 4),
        ],
        Op::EeSrsAccx => &[(F::Au, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeStAccxIp => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeStQaccHH32Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeStQaccHL128Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeStQaccLH32Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeStQaccLL128Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeStUaStateIp => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeVld128Ip => &[
            (F::Imm, 7, 1, 22),
            (F::Qu, 1, 2, 20),
            (F::Qu, 0, 1, 15),
            (F::Imm, 0, 7, 8),
            (F::As, 0, 4, 4),
        ],
        Op::EeVld128Xp => &[
            (F::Qu, 1, 2, 20),
            (F::Qu, 0, 1, 15),
            (F::Ad, 0, 4, 8),
            (F::As, 0, 4, 4),
        ],
        Op::EeVldH64Ip => &[
            (F::Imm, 7, 1, 22),
            (F::Qu, 1, 2, 20),
            (F::Qu, 0, 1, 15),
            (F::Imm, 0, 7, 8),
            (F::As, 0, 4, 4),
        ],
        Op::EeVldH64Xp => &[
            (F::Qu, 1, 2, 20),
            (F::Qu, 0, 1, 15),
            (F::Ad, 0, 4, 8),
            (F::As, 0, 4, 4),
        ],
        Op::EeVldL64Ip => &[
            (F::Imm, 7, 1, 22),
            (F::Qu, 1, 2, 20),
            (F::Qu, 0, 1, 15),
            (F::Imm, 0, 7, 8),
            (F::As, 0, 4, 4),
        ],
        Op::EeVldL64Xp => &[
            (F::Qu, 1, 2, 20),
            (F::Qu, 0, 1, 15),
            (F::Ad, 0, 4, 8),
            (F::As, 0, 4, 4),
        ],
        Op::EeVldbc16 => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::As, 0, 4, 4)],
        Op::EeVldbc32 => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::As, 0, 4, 4)],
        Op::EeVldbc8 => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::As, 0, 4, 4)],
        Op::EeVst128Ip => &[
            (F::Imm, 7, 1, 22),
            (F::Qv, 1, 2, 20),
            (F::Qv, 0, 1, 15),
            (F::Imm, 0, 7, 8),
            (F::As, 0, 4, 4),
        ],
        Op::EeVst128Xp => &[
            (F::Qv, 1, 2, 20),
            (F::Qv, 0, 1, 15),
            (F::Ad, 0, 4, 8),
            (F::As, 0, 4, 4),
        ],
        Op::EeVstH64Ip => &[
            (F::Imm, 7, 1, 22),
            (F::Qv, 1, 2, 20),
            (F::Qv, 0, 1, 15),
            (F::Imm, 0, 7, 8),
            (F::As, 0, 4, 4),
        ],
        Op::EeVstH64Xp => &[
            (F::Qv, 1, 2, 20),
            (F::Qv, 0, 1, 15),
            (F::Ad, 0, 4, 8),
            (F::As, 0, 4, 4),
        ],
        Op::EeVstL64Ip => &[
            (F::Imm, 7, 1, 22),
            (F::Qv, 1, 2, 20),
            (F::Qv, 0, 1, 15),
            (F::Imm, 0, 7, 8),
            (F::As, 0, 4, 4),
        ],
        Op::EeVstL64Xp => &[
            (F::Qv, 1, 2, 20),
            (F::Qv, 0, 1, 15),
            (F::Ad, 0, 4, 8),
            (F::As, 0, 4, 4),
        ],
        Op::EeXorq => &[
            (F::Qa, 1, 2, 20),
            (F::Qa, 0, 1, 15),
            (F::Qy, 1, 2, 10),
            (F::Qx, 1, 2, 6),
            (F::Qy, 0, 1, 5),
            (F::Qx, 0, 1, 4),
        ],
        Op::EeZeroAccx => &[],
        Op::EeZeroQ => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15)],
        Op::EeZeroQacc => &[],
        Op::LdQr => &[
            (F::Qu, 1, 2, 20),
            (F::Qu, 0, 1, 15),
            (F::Imm, 0, 4, 8),
            (F::As, 0, 4, 4),
        ],
        Op::StQr => &[
            (F::Qs, 1, 2, 20),
            (F::Qs, 0, 1, 15),
            (F::Imm, 0, 4, 8),
            (F::As, 0, 4, 4),
        ],
        Op::MvQr => &[
            (F::Qu, 1, 2, 20),
            (F::Qu, 0, 1, 15),
            (F::Qs, 1, 2, 10),
            (F::Qs, 0, 1, 5),
        ],
        _ => &[],
    }
}

/// Each row's operands in assembler order.
pub(super) fn syntax(op: Op) -> &'static [O] {
    match op {
        Op::EeAndq => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeLd128UsarIp => &[O::R(F::Qu), O::R(F::As), O::Simm(4)],
        Op::EeLd128UsarXp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad)],
        Op::EeLdAccxIp => &[O::R(F::As), O::Simm(3)],
        Op::EeLdQaccHH32Ip => &[O::R(F::As), O::Simm(2)],
        Op::EeLdQaccHL128Ip => &[O::R(F::As), O::Simm(4)],
        Op::EeLdQaccLH32Ip => &[O::R(F::As), O::Simm(2)],
        Op::EeLdQaccLL128Ip => &[O::R(F::As), O::Simm(4)],
        Op::EeLdUaStateIp => &[O::R(F::As), O::Simm(4)],
        Op::EeMovi32A => &[O::R(F::Qs), O::R(F::Au), O::U(F::Sel4)],
        Op::EeMovi32Q => &[O::R(F::Qu), O::R(F::As), O::U(F::Sel4)],
        Op::EeNotq => &[O::R(F::Qa), O::R(F::Qx)],
        Op::EeOrq => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeSlci2q => &[O::R(F::Qs1), O::R(F::Qs0), O::U(F::Sar16)],
        Op::EeSlcxxp2q => &[O::R(F::Qs1), O::R(F::Qs0), O::R(F::As), O::R(F::Ad)],
        Op::EeSrcQ => &[O::R(F::Qa), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeSrcQLdIp => &[
            O::R(F::Qu),
            O::R(F::As),
            O::Simm(4),
            O::R(F::Qs0),
            O::R(F::Qs1),
        ],
        Op::EeSrcQLdXp => &[
            O::R(F::Qu),
            O::R(F::As),
            O::R(F::Ad),
            O::R(F::Qs0),
            O::R(F::Qs1),
        ],
        Op::EeSrcQQup => &[O::R(F::Qa), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeSrci2q => &[O::R(F::Qs1), O::R(F::Qs0), O::U(F::Sar16)],
        Op::EeSrcxxp2q => &[O::R(F::Qs1), O::R(F::Qs0), O::R(F::As), O::R(F::Ad)],
        Op::EeSrsAccx => &[O::R(F::Au), O::R(F::As), O::Zero],
        Op::EeStAccxIp => &[O::R(F::As), O::Simm(3)],
        Op::EeStQaccHH32Ip => &[O::R(F::As), O::Simm(2)],
        Op::EeStQaccHL128Ip => &[O::R(F::As), O::Simm(4)],
        Op::EeStQaccLH32Ip => &[O::R(F::As), O::Simm(2)],
        Op::EeStQaccLL128Ip => &[O::R(F::As), O::Simm(4)],
        Op::EeStUaStateIp => &[O::R(F::As), O::Simm(4)],
        Op::EeVld128Ip => &[O::R(F::Qu), O::R(F::As), O::Simm(4)],
        Op::EeVld128Xp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad)],
        Op::EeVldH64Ip => &[O::R(F::Qu), O::R(F::As), O::Simm(3)],
        Op::EeVldH64Xp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad)],
        Op::EeVldL64Ip => &[O::R(F::Qu), O::R(F::As), O::Simm(3)],
        Op::EeVldL64Xp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad)],
        Op::EeVldbc16 => &[O::R(F::Qu), O::R(F::As)],
        Op::EeVldbc32 => &[O::R(F::Qu), O::R(F::As)],
        Op::EeVldbc8 => &[O::R(F::Qu), O::R(F::As)],
        Op::EeVst128Ip => &[O::R(F::Qv), O::R(F::As), O::Simm(4)],
        Op::EeVst128Xp => &[O::R(F::Qv), O::R(F::As), O::R(F::Ad)],
        Op::EeVstH64Ip => &[O::R(F::Qv), O::R(F::As), O::Simm(3)],
        Op::EeVstH64Xp => &[O::R(F::Qv), O::R(F::As), O::R(F::Ad)],
        Op::EeVstL64Ip => &[O::R(F::Qv), O::R(F::As), O::Simm(3)],
        Op::EeVstL64Xp => &[O::R(F::Qv), O::R(F::As), O::R(F::Ad)],
        Op::EeXorq => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeZeroAccx => &[],
        Op::EeZeroQ => &[O::R(F::Qa)],
        Op::EeZeroQacc => &[],
        Op::LdQr => &[O::R(F::Qu), O::R(F::As), O::Simm(4)],
        Op::StQr => &[O::R(F::Qs), O::R(F::As), O::Simm(4)],
        Op::MvQr => &[O::R(F::Qu), O::R(F::Qs)],
        _ => &[],
    }
}

/// Assemble field `f` of `op`'s encoding `w` from its pieces.
pub(super) fn field(op: Op, w: u32, f: F) -> u32 {
    let mut v = 0;
    for &(name, lo, width, pos) in pieces(op) {
        if name == f {
            let bits = (w >> pos) & ((1 << width) - 1);
            v |= bits << lo;
        }
    }
    v
}

/// The width in bits of field `f` of `op`.
fn width(op: Op, f: F) -> u32 {
    pieces(op)
        .iter()
        .filter(|p| p.0 == f)
        .map(|p| u32::from(p.1) + u32::from(p.2))
        .max()
        .unwrap_or(0)
}

/// The signed, scaled offset of `op` (0 if it has none).
pub(super) fn offset(op: Op, w: u32) -> u32 {
    let Some(shift) = syntax(op).iter().find_map(|o| match o {
        O::Simm(n) => Some(*n),
        _ => None,
    }) else {
        return 0;
    };
    let bits = width(op, F::Imm);
    let raw = field(op, w, F::Imm);
    let signed = ((raw << (32 - bits)) as i32) >> (32 - bits);
    (signed as u32) << shift
}

/// The highest address-register quad `op` names, for `WindowCheck`.
pub(super) fn ar_quad(op: Op, w: u32) -> u32 {
    syntax(op)
        .iter()
        .filter_map(|o| match o {
            O::R(f @ (F::As | F::Ad | F::Au)) => Some(field(op, w, *f) >> 2),
            _ => None,
        })
        .max()
        .unwrap_or(0)
}

/// Whether `f` names a `q` register.
pub(super) const fn is_q(f: F) -> bool {
    matches!(
        f,
        F::Qa | F::Qu | F::Qv | F::Qs | F::Qs0 | F::Qs1 | F::Qx | F::Qy
    )
}

/// The operands of `op`'s encoding `w`, in the manual's assembler syntax.
pub(super) fn operands_text(op: Op, w: u32) -> alloc::string::String {
    use alloc::format;
    use alloc::string::String;
    let mut out = String::new();
    for (i, o) in syntax(op).iter().enumerate() {
        if i > 0 {
            out.push_str(", ");
        }
        let text = match *o {
            O::R(f) if is_q(f) => format!("q{}", field(op, w, f) & 7),
            O::R(f) => format!("a{}", field(op, w, f) & 15),
            O::Simm(_) => format!("{}", offset(op, w) as i32),
            O::U(f) => format!("{}", field(op, w, f)),
            O::Zero => String::from("0"),
        };
        out.push_str(&text);
    }
    out
}

/// The PIE register file.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub(crate) struct PieState {
    /// `q0`..`q7`.
    pub q: [u128; 8],
    /// `QACC_H`, 160 bits as five words, least significant first.
    pub qacc_h: [u32; 5],
    /// `QACC_L`, likewise.
    pub qacc_l: [u32; 5],
    /// `ACCX`, 40 bits.
    pub accx: u64,
    /// `SAR_BYTE`, 4 bits.
    pub sar_byte: u32,
    /// `FFT_BIT_WIDTH`, 4 bits.
    pub fft_bit_width: u32,
    /// `UA_STATE`, 128 bits.
    pub ua_state: u128,
}

/// `ACCX`'s 40 bits.
pub(super) const ACCX_MASK: u64 = (1 << 40) - 1;

impl PieState {
    /// User register `n` (`tie-asm.h`'s numbering), if it is one of PIE's.
    pub(super) fn ur(&self, n: u32) -> Option<u32> {
        Some(match n {
            0 => self.accx as u32,
            1 => ((self.accx >> 32) & 0xff) as u32,
            2..=6 => self.qacc_h[(n - 2) as usize],
            7..=11 => self.qacc_l[(n - 7) as usize],
            13 => self.sar_byte,
            14 => self.fft_bit_width,
            15..=18 => (self.ua_state >> (32 * (n - 15))) as u32,
            _ => return None,
        })
    }

    /// Write user register `n`; `false` if it is not one of PIE's.
    pub(super) fn set_ur(&mut self, n: u32, v: u32) -> bool {
        match n {
            0 => self.accx = (self.accx & !0xffff_ffff) | u64::from(v),
            1 => self.accx = (self.accx & 0xffff_ffff) | (u64::from(v & 0xff) << 32),
            2..=6 => self.qacc_h[(n - 2) as usize] = v,
            7..=11 => self.qacc_l[(n - 7) as usize] = v,
            13 => self.sar_byte = v & 0xf,
            14 => self.fft_bit_width = v & 0xf,
            15..=18 => {
                let sh = 32 * (n - 15);
                self.ua_state = (self.ua_state & !(0xffff_ffff_u128 << sh)) | (u128::from(v) << sh);
            }
            _ => return false,
        }
        true
    }
}

/// `{hi, lo} >> bytes*8`, the low 128 bits: `EE.SRC.Q`'s funnel.
pub(super) fn funnel(lo: u128, hi: u128, bytes: u32) -> u128 {
    let sh = (bytes & 15) * 8;
    if sh == 0 {
        lo
    } else {
        (lo >> sh) | (hi << (128 - sh))
    }
}

/// The 256-bit pair `{hi, lo}` shifted left by `bytes*8` (`bytes` 1..=16),
/// zeros in.
pub(super) fn pair_shl(lo: u128, hi: u128, bytes: u32) -> (u128, u128) {
    let sh = bytes * 8;
    if sh >= 128 {
        (0, lo << (sh - 128))
    } else {
        (lo << sh, (hi << sh) | (lo >> (128 - sh)))
    }
}

/// The pair shifted right by `bytes*8` (`bytes` 1..=16), zeros in.
pub(super) fn pair_shr(lo: u128, hi: u128, bytes: u32) -> (u128, u128) {
    let sh = bytes * 8;
    if sh >= 128 {
        (hi >> (sh - 128), 0)
    } else {
        ((lo >> sh) | (hi << (128 - sh)), hi >> sh)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cpu::xtensa::isa;

    /// Words the GNU assembler produced for these rows (run as a tool, see
    /// the module documentation), each decoding to its row and no other.
    #[test]
    fn assembled_words_decode_to_their_rows() {
        // A raw listing prints the bytes in memory order (`a4 7f cd`); the
        // core holds them little-endian (0xcd7fa4). The assembler's object
        // listing prints the word itself (`dd6594`).
        assert_eq!(isa::decode(0xcd7fa4).map(|i| i.op), Some(Op::EeZeroQ));
        assert_eq!(isa::decode(0x8a0124).map(|i| i.op), Some(Op::EeVst128Ip));
        assert_eq!(isa::decode(0x840124).map(|i| i.op), Some(Op::EeVstL64Ip));
        assert_eq!(isa::decode(0xcd32a4).map(|i| i.op), Some(Op::EeMovi32Q));
        assert_eq!(isa::decode(0xdd6594).map(|i| i.op), Some(Op::StQr));
        assert_eq!(isa::decode(0x9f8404).map(|i| i.op), Some(Op::MvQr));
        // mv.qr q1, q3: an odd source register.
        assert_eq!(isa::decode(0x8f8424).map(|i| i.op), Some(Op::MvQr));
    }

    #[test]
    fn fields_and_offsets_come_apart_as_the_manual_lays_them() {
        // ee.vst.128.ip q0, a2, 16 (from the toolchain's memset).
        let w = 0x8a0124;
        assert_eq!(field(Op::EeVst128Ip, w, F::Qv), 0);
        assert_eq!(field(Op::EeVst128Ip, w, F::As), 2);
        assert_eq!(offset(Op::EeVst128Ip, w), 16);
        // st.qr q2, a9, 80.
        let w = 0xdd6594;
        assert_eq!(field(Op::StQr, w, F::Qs), 2);
        assert_eq!(field(Op::StQr, w, F::As), 9);
        assert_eq!(offset(Op::StQr, w), 80);
        // mv.qr q3, q2, and mv.qr q1, q3: an odd qs sets bit 5.
        assert_eq!(field(Op::MvQr, 0x9f8404, F::Qu), 3);
        assert_eq!(field(Op::MvQr, 0x9f8404, F::Qs), 2);
        assert_eq!(field(Op::MvQr, 0x8f8424, F::Qu), 1);
        assert_eq!(field(Op::MvQr, 0x8f8424, F::Qs), 3);
    }

    #[test]
    fn the_funnel_and_pair_shifts_move_whole_bytes() {
        let lo = 0x0f0e_0d0c_0b0a_0908_0706_0504_0302_0100_u128;
        let hi = 0x1f1e_1d1c_1b1a_1918_1716_1514_1312_1110_u128;
        assert_eq!(funnel(lo, hi, 0), lo);
        assert_eq!(funnel(lo, hi, 1) & 0xff, 0x01);
        assert_eq!(funnel(lo, hi, 1) >> 120, 0x10);
        assert_eq!(pair_shl(lo, hi, 16), (0, lo));
        assert_eq!(pair_shr(lo, hi, 16), (hi, 0));
        assert_eq!(pair_shr(lo, hi, 1).1 >> 120, 0);
    }

    #[test]
    fn the_user_registers_round_trip() {
        let mut s = PieState::default();
        for n in [0, 1, 2, 6, 7, 11, 13, 14, 15, 18] {
            assert!(s.set_ur(n, 0x8765_4321));
        }
        assert_eq!(s.ur(1), Some(0x21));
        assert_eq!(s.ur(13), Some(1));
        assert_eq!(s.ur(18), Some(0x8765_4321));
        assert_eq!(s.ur(12), None);
        assert!(!s.set_ur(19, 0));
    }
}
