//! The ESP32-S3's Processor Instruction Extensions (PIE): the vector unit
//! the LX7 in the S3 carries as coprocessor 3.
//!
//! # Sources
//!
//! The ESP32-S3 Technical Reference Manual v1.8, chapter 1 ("Processor
//! Instruction Extensions"): the register file (§1.3, §1.5), and for every
//! instruction its encoding, assembler syntax and operation (§1.8, all 220
//! entries). The user-register numbers of the state (`ACCX_0` ..
//! `UA_STATE_3`) are ESP-IDF's `tie-asm.h` for the S3 (Cadence, MIT).
//!
//! Every encoding and operand order below is the manual's, checked against
//! the GNU assembler run as a tool (`xtensa-esp32s3-elf-as`): each row's
//! syntax was assembled with randomly chosen distinct registers and
//! immediates, six times over, and the words compared with the ones this
//! table builds. The decode test carries one assembled word per row.
//!
//! # The manual's misprints
//!
//! What the assembler, or the manual's own other sections, contradict:
//!
//! - `MV.QR`'s encoding is 24 bits, `10 qu[2:1] 1111 qu[0] 000 qs[2:1] 0000
//!   qs[0] 00100`; the manual prints 23. (This table's first reading of the
//!   missing bit put `qs[0]` at bit 6, which decoded `mv.qr` from an odd
//!   register wrongly.)
//! - `ST.QR`'s syntax line repeats `LD.QR`'s.
//! - `EE.ST.ACCX.IP`'s offset is scaled by 8, as its operation says, not by 4
//!   as its stated range (-512..508) does.
//! - `EE.ST.QACC_H.L.128.IP` and `EE.ST.QACC_L.L.128.IP` say `as +=
//!   imm4 << 2` (the `.H.32` forms' line); the range, the description and
//!   the assembler scale by 16.
//! - The `EE.VMULAS.*.ACCX.LD.IP` forms (and their `.QUP`) sign-extend an
//!   8-bit `imm16[7:0]` in their operation; the field is six bits
//!   (-512..496), as the description says.
//! - `EE.VMULAS.S8.ACCX.LD.IP` and its `.QUP` form omit the line that
//!   writes the saturated sum back to `ACCX`; every sibling has it.
//! - `EE.MOV.S16.QACC` sign-extends lanes 6 and 7 from `qs[79]` and
//!   `qs[95]`; read as `qs[111]` and `qs[127]`, the lanes' own sign bits.
//! - `EE.LDXQ.32` and `EE.STXQ.32` take lane 3 as `qs[63:47]`; read as
//!   `qs[63:48]`.
//! - `EE.CMUL.S16.LD.INCP` and `.ST.INCP` give `sel4` as 0..7; it is two bits.
//! - Table 1.4-1 gives `imm4`'s interval as 8; `EE.VLDBC.32.IP`'s -256..252
//!   is an interval of 4.
//! - `EE.SRCI.2Q` and `EE.SRCXXP.2Q` clear `qs1[127:127-8*n]` after a shift
//!   that already zero-filled more than that; the line changes nothing.
//! - §1.5.1.2 has `FFT_BIT_WIDTH` 0..7 meaning 3- to 10-bit; `EE.BITREV`'s
//!   operation compares it with 3..10. The operation is what is modelled.
//!
//! # The dedicated-GPIO instructions
//!
//! `EE.GET_GPIO_IN` and the three `GPIO_OUT` writes touch no coprocessor-3
//! state (`tie.h` lists no `GPIO_OUT` in any save area), so their rows are
//! not gated by `CPENABLE[3]` (requirement [`Req::PieGpio`]).
//!
//! # What runs
//!
//! Every row decodes and disassembles. The data-movement rows execute; the
//! arithmetic ones (the `VMULAS`/`VADDS`/`FFT` families and the rest) still
//! raise `IllegalInstructionCause`, which names the gap in a panic dump.
//!
//! # How the description is laid out
//!
//! The rows live in [`super::isa`]'s table (requirement `pie`, operand
//! layout `Pie`); this module carries what the generic layouts cannot: each
//! row's split operand fields and its assembler operand order, both
//! generated from the manual's encoding and syntax lines, so the decoder,
//! the interpreter and the disassembler read the same description.
//!
//! [`Req::PieGpio`]: super::isa::Req::PieGpio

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
    Qz,
    Qz1,
    Qm,
    Qu1,
    Qa0,
    Qa1,
    As,
    Ad,
    Au,
    At,
    Ax,
    Ay,
    /// The floating-point operands (`fu0`..`fu3`, `fv0`..`fv3`).
    F0,
    F1,
    F2,
    F3,
    /// The immediate of a row that has one: an offset (`imm16`, `imm8`,
    /// `imm4`, `imm16f`, `imm2`, `imm1`, `imm`) or `imm256`'s bit mask.
    Imm,
    Sar16,
    Sel4,
    Sel2,
    Sel8,
    Sel16,
    Upd4,
    Sar4,
    Sar2,
}

/// One operand, in assembler order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum O {
    /// A register field: `q`, `a` or `f` by the field's name.
    R(F),
    /// The signed offset, scaled by `1 << n`.
    Simm(u32),
    /// The unsigned offset, scaled by `1 << n`.
    Uimm(u32),
    /// An unsigned immediate field, printed as it is.
    U(F),
    /// A literal 0 the syntax carries (`EE.SRS.ACCX au, as, 0`).
    Zero,
}

/// Each row's operand fields, as pieces `(field, low bit of the field, width,
/// position in the word)`.
#[rustfmt::skip]
fn pieces(op: Op) -> &'static [(F, u8, u8, u8)] {
    match op {
        Op::EeAndq => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 1, 2, 10), (F::Qx, 1, 2, 6), (F::Qy, 0, 1, 5), (F::Qx, 0, 1, 4)],
        Op::EeBitrev => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::As, 0, 4, 4)],
        Op::EeClrBitGpioOut => &[(F::Imm, 0, 8, 4)],
        Op::EeCmulS16 => &[(F::Qz, 1, 2, 20), (F::Qz, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8), (F::Sel4, 0, 2, 4)],
        Op::EeCmulS16LdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qz, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Sel4, 0, 2, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeCmulS16StIncp => &[(F::Qy, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Qz, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Sel4, 0, 2, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeFftAmsS16LdIncp => &[(F::Sel2, 0, 1, 25), (F::Qz1, 2, 1, 24), (F::Qz, 0, 1, 23), (F::Qy, 0, 3, 20), (F::Qz1, 1, 1, 19), (F::Qm, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qz, 1, 2, 12), (F::Qz1, 0, 1, 11), (F::Qu, 0, 3, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeFftAmsS16LdIncpUaup => &[(F::Sel2, 0, 1, 25), (F::Qz1, 2, 1, 24), (F::Qz, 0, 1, 23), (F::Qy, 0, 3, 20), (F::Qz1, 1, 1, 19), (F::Qm, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qz, 1, 2, 12), (F::Qz1, 0, 1, 11), (F::Qu, 0, 3, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeFftAmsS16LdR32Decp => &[(F::Sel2, 0, 1, 25), (F::Qz1, 2, 1, 24), (F::Qz, 0, 1, 23), (F::Qy, 0, 3, 20), (F::Qz1, 1, 1, 19), (F::Qm, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qz, 1, 2, 12), (F::Qz1, 0, 1, 11), (F::Qu, 0, 3, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeFftAmsS16StIncp => &[(F::Sel2, 0, 1, 26), (F::Qz1, 1, 2, 24), (F::Qm, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Qz1, 0, 1, 19), (F::Qx, 0, 3, 16), (F::Qy, 0, 2, 14), (F::Qm, 1, 2, 12), (F::As, 0, 4, 8), (F::At, 0, 4, 4), (F::Qy, 2, 1, 0)],
        Op::EeFftCmulS16LdXp => &[(F::Sel8, 1, 2, 24), (F::Qu, 0, 1, 23), (F::Qy, 0, 3, 20), (F::Sel8, 0, 1, 19), (F::Qz, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qu, 1, 2, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeFftCmulS16StXp => &[(F::Sar4, 0, 2, 25), (F::Upd4, 1, 1, 24), (F::Sel8, 0, 1, 23), (F::Qy, 0, 3, 20), (F::Upd4, 0, 1, 19), (F::Qv, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Sel8, 1, 2, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeFftR2bfS16 => &[(F::Qa0, 1, 2, 20), (F::Qa0, 0, 1, 15), (F::Qa1, 0, 3, 12), (F::Qy, 1, 2, 10), (F::Sel2, 0, 1, 8), (F::Qx, 1, 2, 6), (F::Qy, 0, 1, 5), (F::Qx, 0, 1, 4)],
        Op::EeFftR2bfS16StIncp => &[(F::Sar4, 0, 1, 23), (F::Qy, 0, 3, 20), (F::Qa0, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Sar4, 1, 1, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeFftVstR32Decp => &[(F::Qv, 1, 2, 20), (F::Qv, 0, 1, 15), (F::Sar2, 0, 1, 10), (F::As, 0, 4, 4)],
        Op::EeGetGpioIn => &[(F::Au, 0, 4, 4)],
        Op::EeLd128UsarIp => &[(F::Imm, 7, 1, 22), (F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeLd128UsarXp => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeLdAccxIp => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeLdQaccHH32Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeLdQaccHL128Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeLdQaccLH32Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeLdQaccLL128Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeLdUaStateIp => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeLdf128Ip => &[(F::F3, 1, 3, 24), (F::F0, 0, 4, 20), (F::F3, 0, 1, 19), (F::F2, 1, 3, 16), (F::F1, 0, 4, 12), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4), (F::F2, 0, 1, 0)],
        Op::EeLdf128Xp => &[(F::F3, 1, 3, 24), (F::F0, 0, 4, 20), (F::F3, 0, 1, 19), (F::F2, 1, 3, 16), (F::F1, 0, 4, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::F2, 0, 1, 0)],
        Op::EeLdf64Ip => &[(F::Imm, 6, 2, 24), (F::F0, 0, 4, 20), (F::Imm, 2, 4, 16), (F::F1, 0, 4, 12), (F::Imm, 0, 1, 8), (F::As, 0, 4, 4), (F::Imm, 1, 1, 0)],
        Op::EeLdf64Xp => &[(F::F0, 0, 4, 20), (F::F1, 0, 4, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeLdqaS16128Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeLdqaS16128Xp => &[(F::Ad, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeLdqaS8128Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeLdqaS8128Xp => &[(F::Ad, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeLdqaU16128Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeLdqaU16128Xp => &[(F::Ad, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeLdqaU8128Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeLdqaU8128Xp => &[(F::Ad, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeLdxq32 => &[(F::Sel4, 1, 1, 24), (F::Sel8, 0, 1, 23), (F::Sel4, 0, 1, 19), (F::Qu, 0, 3, 16), (F::Qs, 0, 2, 14), (F::Sel8, 1, 2, 12), (F::As, 0, 4, 4), (F::Qs, 2, 1, 0)],
        Op::EeMovS16Qacc => &[(F::Qs, 1, 2, 20), (F::Qs, 0, 1, 15)],
        Op::EeMovS8Qacc => &[(F::Qs, 1, 2, 20), (F::Qs, 0, 1, 15)],
        Op::EeMovU16Qacc => &[(F::Qs, 1, 2, 20), (F::Qs, 0, 1, 15)],
        Op::EeMovU8Qacc => &[(F::Qs, 1, 2, 20), (F::Qs, 0, 1, 15)],
        Op::EeMovi32A => &[(F::Qs, 1, 2, 20), (F::Qs, 0, 1, 15), (F::Sel4, 0, 2, 10), (F::Au, 0, 4, 4)],
        Op::EeMovi32Q => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::Sel4, 0, 2, 10), (F::As, 0, 4, 4)],
        Op::EeNotq => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qx, 1, 2, 6), (F::Qx, 0, 1, 4)],
        Op::EeOrq => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 1, 2, 10), (F::Qx, 1, 2, 6), (F::Qy, 0, 1, 5), (F::Qx, 0, 1, 4)],
        Op::EeSetBitGpioOut => &[(F::Imm, 0, 8, 4)],
        Op::EeSlci2q => &[(F::Qs1, 1, 2, 20), (F::Qs1, 0, 1, 15), (F::Qs0, 0, 3, 12), (F::Sar16, 0, 4, 4)],
        Op::EeSlcxxp2q => &[(F::Qs1, 1, 2, 20), (F::Qs1, 0, 1, 15), (F::Qs0, 0, 3, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeSrcQ => &[(F::Qs1, 1, 2, 20), (F::Qs1, 0, 1, 15), (F::Qs0, 0, 3, 12), (F::Qa, 0, 3, 4)],
        Op::EeSrcQLdIp => &[(F::Imm, 6, 2, 24), (F::Imm, 2, 1, 23), (F::Qs1, 0, 3, 20), (F::Imm, 5, 1, 19), (F::Qu, 0, 3, 16), (F::Qs0, 0, 2, 14), (F::Imm, 3, 2, 12), (F::Imm, 0, 2, 8), (F::As, 0, 4, 4), (F::Qs0, 2, 1, 0)],
        Op::EeSrcQLdXp => &[(F::Qs1, 0, 3, 20), (F::Qu, 0, 3, 16), (F::Qs0, 0, 2, 14), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qs0, 2, 1, 0)],
        Op::EeSrcQQup => &[(F::Qs1, 1, 2, 20), (F::Qs1, 0, 1, 15), (F::Qs0, 0, 3, 12), (F::Qa, 0, 3, 4)],
        Op::EeSrci2q => &[(F::Qs1, 1, 2, 20), (F::Qs1, 0, 1, 15), (F::Qs0, 0, 3, 12), (F::Sar16, 0, 4, 4)],
        Op::EeSrcmbS16Qacc => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::As, 0, 4, 4)],
        Op::EeSrcmbS8Qacc => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::As, 0, 4, 4)],
        Op::EeSrcq128StIncp => &[(F::Qs1, 1, 2, 20), (F::Qs1, 0, 1, 15), (F::Qs0, 0, 3, 12), (F::As, 0, 4, 4)],
        Op::EeSrcxxp2q => &[(F::Qs1, 1, 2, 20), (F::Qs1, 0, 1, 15), (F::Qs0, 0, 3, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeSrsAccx => &[(F::Au, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeStAccxIp => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeStQaccHH32Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeStQaccHL128Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeStQaccLH32Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeStQaccLL128Ip => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeStUaStateIp => &[(F::Imm, 7, 1, 22), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeStf128Ip => &[(F::F3, 1, 3, 24), (F::F0, 0, 4, 20), (F::F3, 0, 1, 19), (F::F2, 1, 3, 16), (F::F1, 0, 4, 12), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4), (F::F2, 0, 1, 0)],
        Op::EeStf128Xp => &[(F::F3, 1, 3, 24), (F::F0, 0, 4, 20), (F::F3, 0, 1, 19), (F::F2, 1, 3, 16), (F::F1, 0, 4, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::F2, 0, 1, 0)],
        Op::EeStf64Ip => &[(F::Imm, 6, 2, 24), (F::F0, 0, 4, 20), (F::Imm, 2, 4, 16), (F::F1, 0, 4, 12), (F::Imm, 0, 1, 8), (F::As, 0, 4, 4), (F::Imm, 1, 1, 0)],
        Op::EeStf64Xp => &[(F::F0, 0, 4, 20), (F::F1, 0, 4, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeStxq32 => &[(F::Sel4, 1, 1, 24), (F::Sel8, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Sel4, 0, 1, 19), (F::Qs, 0, 2, 14), (F::Sel8, 1, 2, 12), (F::As, 0, 4, 4), (F::Qs, 2, 1, 0)],
        Op::EeVaddsS16 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVaddsS16LdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVaddsS16StIncp => &[(F::Qy, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVaddsS32 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVaddsS32LdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVaddsS32StIncp => &[(F::Qy, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVaddsS8 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVaddsS8LdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVaddsS8StIncp => &[(F::Qy, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVcmpEqS16 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVcmpEqS32 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVcmpEqS8 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVcmpGtS16 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVcmpGtS32 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVcmpGtS8 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVcmpLtS16 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVcmpLtS32 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVcmpLtS8 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVld128Ip => &[(F::Imm, 7, 1, 22), (F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeVld128Xp => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeVldH64Ip => &[(F::Imm, 7, 1, 22), (F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeVldH64Xp => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeVldL64Ip => &[(F::Imm, 7, 1, 22), (F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeVldL64Xp => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeVldbc16 => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::As, 0, 4, 4)],
        Op::EeVldbc16Ip => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeVldbc16Xp => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeVldbc32 => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::As, 0, 4, 4)],
        Op::EeVldbc32Ip => &[(F::Imm, 7, 1, 22), (F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeVldbc32Xp => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeVldbc8 => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::As, 0, 4, 4)],
        Op::EeVldbc8Ip => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeVldbc8Xp => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeVldhbc16Incp => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::Qu1, 0, 3, 12), (F::As, 0, 4, 4)],
        Op::EeVmaxS16 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVmaxS16LdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmaxS16StIncp => &[(F::Qy, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmaxS32 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVmaxS32LdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmaxS32StIncp => &[(F::Qy, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmaxS8 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVmaxS8LdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmaxS8StIncp => &[(F::Qy, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVminS16 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVminS16LdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVminS16StIncp => &[(F::Qy, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVminS32 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVminS32LdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVminS32StIncp => &[(F::Qy, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVminS8 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVminS8LdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVminS8StIncp => &[(F::Qy, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulS16 => &[(F::Qz, 1, 2, 20), (F::Qz, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVmulS16LdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qz, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulS16StIncp => &[(F::Qy, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Qz, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulS8 => &[(F::Qz, 1, 2, 20), (F::Qz, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVmulS8LdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qz, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulS8StIncp => &[(F::Qy, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Qz, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulU16 => &[(F::Qz, 1, 2, 20), (F::Qz, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVmulU16LdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qz, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulU16StIncp => &[(F::Qy, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Qz, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulU8 => &[(F::Qz, 1, 2, 20), (F::Qz, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVmulU8LdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qz, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulU8StIncp => &[(F::Qy, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Qz, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasS16Accx => &[(F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVmulasS16AccxLdIp => &[(F::Imm, 4, 2, 26), (F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasS16AccxLdIpQup => &[(F::Imm, 4, 2, 26), (F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasS16AccxLdXp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasS16AccxLdXpQup => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasS16Qacc => &[(F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVmulasS16QaccLdIp => &[(F::Imm, 4, 2, 26), (F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasS16QaccLdIpQup => &[(F::Imm, 4, 2, 26), (F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasS16QaccLdXp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasS16QaccLdXpQup => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasS16QaccLdbcIncp => &[(F::Qu, 2, 1, 20), (F::Qu, 1, 1, 15), (F::Qy, 2, 1, 14), (F::Qu, 0, 1, 13), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8), (F::As, 0, 4, 4)],
        Op::EeVmulasS16QaccLdbcIncpQup => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasS8Accx => &[(F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVmulasS8AccxLdIp => &[(F::Imm, 4, 2, 26), (F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasS8AccxLdIpQup => &[(F::Imm, 4, 2, 26), (F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasS8AccxLdXp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasS8AccxLdXpQup => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasS8Qacc => &[(F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVmulasS8QaccLdIp => &[(F::Imm, 4, 2, 26), (F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasS8QaccLdIpQup => &[(F::Imm, 4, 2, 26), (F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasS8QaccLdXp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasS8QaccLdXpQup => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasS8QaccLdbcIncp => &[(F::Qu, 2, 1, 20), (F::Qu, 1, 1, 15), (F::Qy, 2, 1, 14), (F::Qu, 0, 1, 13), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8), (F::As, 0, 4, 4)],
        Op::EeVmulasS8QaccLdbcIncpQup => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasU16Accx => &[(F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVmulasU16AccxLdIp => &[(F::Imm, 4, 2, 26), (F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasU16AccxLdIpQup => &[(F::Imm, 4, 2, 26), (F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasU16AccxLdXp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasU16AccxLdXpQup => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasU16Qacc => &[(F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVmulasU16QaccLdIp => &[(F::Imm, 4, 2, 26), (F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasU16QaccLdIpQup => &[(F::Imm, 4, 2, 26), (F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasU16QaccLdXp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasU16QaccLdXpQup => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasU16QaccLdbcIncp => &[(F::Qu, 2, 1, 20), (F::Qu, 1, 1, 15), (F::Qy, 2, 1, 14), (F::Qu, 0, 1, 13), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8), (F::As, 0, 4, 4)],
        Op::EeVmulasU16QaccLdbcIncpQup => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasU8Accx => &[(F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVmulasU8AccxLdIp => &[(F::Imm, 4, 2, 26), (F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasU8AccxLdIpQup => &[(F::Imm, 4, 2, 26), (F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasU8AccxLdXp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasU8AccxLdXpQup => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasU8Qacc => &[(F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVmulasU8QaccLdIp => &[(F::Imm, 4, 2, 26), (F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasU8QaccLdIpQup => &[(F::Imm, 4, 2, 26), (F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasU8QaccLdXp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasU8QaccLdXpQup => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVmulasU8QaccLdbcIncp => &[(F::Qu, 2, 1, 20), (F::Qu, 1, 1, 15), (F::Qy, 2, 1, 14), (F::Qu, 0, 1, 13), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8), (F::As, 0, 4, 4)],
        Op::EeVmulasU8QaccLdbcIncpQup => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qs0, 0, 3, 20), (F::Qu, 0, 1, 19), (F::Qs1, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVpreluS16 => &[(F::Qz, 1, 2, 20), (F::Qz, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8), (F::Ay, 0, 4, 4)],
        Op::EeVpreluS8 => &[(F::Qz, 1, 2, 20), (F::Qz, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8), (F::Ay, 0, 4, 4)],
        Op::EeVreluS16 => &[(F::Qs, 1, 2, 20), (F::Qs, 0, 1, 15), (F::Ax, 0, 4, 8), (F::Ay, 0, 4, 4)],
        Op::EeVreluS8 => &[(F::Qs, 1, 2, 20), (F::Qs, 0, 1, 15), (F::Ax, 0, 4, 8), (F::Ay, 0, 4, 4)],
        Op::EeVsl32 => &[(F::Qs, 1, 2, 20), (F::Qs, 0, 1, 15), (F::Qa, 0, 3, 4)],
        Op::EeVsmulasS16Qacc => &[(F::Sel8, 1, 2, 20), (F::Sel8, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVsmulasS16QaccLdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Sel8, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVsmulasS8Qacc => &[(F::Sel16, 2, 2, 20), (F::Sel16, 1, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8), (F::Sel16, 0, 1, 4)],
        Op::EeVsmulasS8QaccLdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Sel16, 0, 1, 20), (F::Qu, 0, 1, 19), (F::Sel16, 1, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVsr32 => &[(F::Qs, 1, 2, 20), (F::Qs, 0, 1, 15), (F::Qa, 0, 3, 4)],
        Op::EeVst128Ip => &[(F::Imm, 7, 1, 22), (F::Qv, 1, 2, 20), (F::Qv, 0, 1, 15), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeVst128Xp => &[(F::Qv, 1, 2, 20), (F::Qv, 0, 1, 15), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeVstH64Ip => &[(F::Imm, 7, 1, 22), (F::Qv, 1, 2, 20), (F::Qv, 0, 1, 15), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeVstH64Xp => &[(F::Qv, 1, 2, 20), (F::Qv, 0, 1, 15), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeVstL64Ip => &[(F::Imm, 7, 1, 22), (F::Qv, 1, 2, 20), (F::Qv, 0, 1, 15), (F::Imm, 0, 7, 8), (F::As, 0, 4, 4)],
        Op::EeVstL64Xp => &[(F::Qv, 1, 2, 20), (F::Qv, 0, 1, 15), (F::Ad, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeVsubsS16 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVsubsS16LdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVsubsS16StIncp => &[(F::Qy, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVsubsS32 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVsubsS32LdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVsubsS32StIncp => &[(F::Qy, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVsubsS8 => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 2, 1, 14), (F::Qy, 0, 2, 11), (F::Qx, 0, 3, 8)],
        Op::EeVsubsS8LdIncp => &[(F::Qu, 1, 2, 24), (F::Qy, 0, 1, 23), (F::Qu, 0, 1, 19), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVsubsS8StIncp => &[(F::Qy, 0, 1, 23), (F::Qv, 0, 3, 20), (F::Qa, 0, 3, 16), (F::Qx, 0, 2, 14), (F::Qy, 1, 2, 12), (F::As, 0, 4, 4), (F::Qx, 2, 1, 0)],
        Op::EeVunzip16 => &[(F::Qs1, 1, 2, 20), (F::Qs1, 0, 1, 15), (F::Qs0, 0, 3, 12)],
        Op::EeVunzip32 => &[(F::Qs1, 1, 2, 20), (F::Qs1, 0, 1, 15), (F::Qs0, 0, 3, 12)],
        Op::EeVunzip8 => &[(F::Qs1, 1, 2, 20), (F::Qs1, 0, 1, 15), (F::Qs0, 0, 3, 12)],
        Op::EeVzip16 => &[(F::Qs1, 1, 2, 20), (F::Qs1, 0, 1, 15), (F::Qs0, 0, 3, 12)],
        Op::EeVzip32 => &[(F::Qs1, 1, 2, 20), (F::Qs1, 0, 1, 15), (F::Qs0, 0, 3, 12)],
        Op::EeVzip8 => &[(F::Qs1, 1, 2, 20), (F::Qs1, 0, 1, 15), (F::Qs0, 0, 3, 12)],
        Op::EeWrMaskGpioOut => &[(F::Ax, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::EeXorq => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15), (F::Qy, 1, 2, 10), (F::Qx, 1, 2, 6), (F::Qy, 0, 1, 5), (F::Qx, 0, 1, 4)],
        Op::EeZeroAccx => &[],
        Op::EeZeroQ => &[(F::Qa, 1, 2, 20), (F::Qa, 0, 1, 15)],
        Op::EeZeroQacc => &[],
        Op::LdQr => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4)],
        Op::MvQr => &[(F::Qu, 1, 2, 20), (F::Qu, 0, 1, 15), (F::Qs, 1, 2, 10), (F::Qs, 0, 1, 5)],
        Op::StQr => &[(F::Qs, 1, 2, 20), (F::Qs, 0, 1, 15), (F::Imm, 0, 4, 8), (F::As, 0, 4, 4)],
        _ => &[],
    }
}

/// Each row's operands in assembler order.
#[rustfmt::skip]
pub(super) fn syntax(op: Op) -> &'static [O] {
    match op {
        Op::EeAndq => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeBitrev => &[O::R(F::Qa), O::R(F::As)],
        Op::EeClrBitGpioOut => &[O::U(F::Imm)],
        Op::EeCmulS16 => &[O::R(F::Qz), O::R(F::Qx), O::R(F::Qy), O::U(F::Sel4)],
        Op::EeCmulS16LdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qz), O::R(F::Qx), O::R(F::Qy), O::U(F::Sel4)],
        Op::EeCmulS16StIncp => &[O::R(F::Qv), O::R(F::As), O::R(F::Qz), O::R(F::Qx), O::R(F::Qy), O::U(F::Sel4)],
        Op::EeFftAmsS16LdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qz), O::R(F::Qz1), O::R(F::Qx), O::R(F::Qy), O::R(F::Qm), O::U(F::Sel2)],
        Op::EeFftAmsS16LdIncpUaup => &[O::R(F::Qu), O::R(F::As), O::R(F::Qz), O::R(F::Qz1), O::R(F::Qx), O::R(F::Qy), O::R(F::Qm), O::U(F::Sel2)],
        Op::EeFftAmsS16LdR32Decp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qz), O::R(F::Qz1), O::R(F::Qx), O::R(F::Qy), O::R(F::Qm), O::U(F::Sel2)],
        Op::EeFftAmsS16StIncp => &[O::R(F::Qv), O::R(F::Qz1), O::R(F::At), O::R(F::As), O::R(F::Qx), O::R(F::Qy), O::R(F::Qm), O::U(F::Sel2)],
        Op::EeFftCmulS16LdXp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad), O::R(F::Qz), O::R(F::Qx), O::R(F::Qy), O::U(F::Sel8)],
        Op::EeFftCmulS16StXp => &[O::R(F::Qx), O::R(F::Qy), O::R(F::Qv), O::R(F::As), O::R(F::Ad), O::U(F::Sel8), O::U(F::Upd4), O::U(F::Sar4)],
        Op::EeFftR2bfS16 => &[O::R(F::Qa0), O::R(F::Qa1), O::R(F::Qx), O::R(F::Qy), O::U(F::Sel2)],
        Op::EeFftR2bfS16StIncp => &[O::R(F::Qa0), O::R(F::Qx), O::R(F::Qy), O::R(F::As), O::U(F::Sar4)],
        Op::EeFftVstR32Decp => &[O::R(F::Qv), O::R(F::As), O::U(F::Sar2)],
        Op::EeGetGpioIn => &[O::R(F::Au)],
        Op::EeLd128UsarIp => &[O::R(F::Qu), O::R(F::As), O::Simm(4)],
        Op::EeLd128UsarXp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad)],
        Op::EeLdAccxIp => &[O::R(F::As), O::Simm(3)],
        Op::EeLdQaccHH32Ip => &[O::R(F::As), O::Simm(2)],
        Op::EeLdQaccHL128Ip => &[O::R(F::As), O::Simm(4)],
        Op::EeLdQaccLH32Ip => &[O::R(F::As), O::Simm(2)],
        Op::EeLdQaccLL128Ip => &[O::R(F::As), O::Simm(4)],
        Op::EeLdUaStateIp => &[O::R(F::As), O::Simm(4)],
        Op::EeLdf128Ip => &[O::R(F::F3), O::R(F::F2), O::R(F::F1), O::R(F::F0), O::R(F::As), O::Simm(4)],
        Op::EeLdf128Xp => &[O::R(F::F3), O::R(F::F2), O::R(F::F1), O::R(F::F0), O::R(F::As), O::R(F::Ad)],
        Op::EeLdf64Ip => &[O::R(F::F1), O::R(F::F0), O::R(F::As), O::Simm(3)],
        Op::EeLdf64Xp => &[O::R(F::F1), O::R(F::F0), O::R(F::As), O::R(F::Ad)],
        Op::EeLdqaS16128Ip => &[O::R(F::As), O::Simm(4)],
        Op::EeLdqaS16128Xp => &[O::R(F::As), O::R(F::Ad)],
        Op::EeLdqaS8128Ip => &[O::R(F::As), O::Simm(4)],
        Op::EeLdqaS8128Xp => &[O::R(F::As), O::R(F::Ad)],
        Op::EeLdqaU16128Ip => &[O::R(F::As), O::Simm(4)],
        Op::EeLdqaU16128Xp => &[O::R(F::As), O::R(F::Ad)],
        Op::EeLdqaU8128Ip => &[O::R(F::As), O::Simm(4)],
        Op::EeLdqaU8128Xp => &[O::R(F::As), O::R(F::Ad)],
        Op::EeLdxq32 => &[O::R(F::Qu), O::R(F::Qs), O::R(F::As), O::U(F::Sel4), O::U(F::Sel8)],
        Op::EeMovS16Qacc => &[O::R(F::Qs)],
        Op::EeMovS8Qacc => &[O::R(F::Qs)],
        Op::EeMovU16Qacc => &[O::R(F::Qs)],
        Op::EeMovU8Qacc => &[O::R(F::Qs)],
        Op::EeMovi32A => &[O::R(F::Qs), O::R(F::Au), O::U(F::Sel4)],
        Op::EeMovi32Q => &[O::R(F::Qu), O::R(F::As), O::U(F::Sel4)],
        Op::EeNotq => &[O::R(F::Qa), O::R(F::Qx)],
        Op::EeOrq => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeSetBitGpioOut => &[O::U(F::Imm)],
        Op::EeSlci2q => &[O::R(F::Qs1), O::R(F::Qs0), O::U(F::Sar16)],
        Op::EeSlcxxp2q => &[O::R(F::Qs1), O::R(F::Qs0), O::R(F::As), O::R(F::Ad)],
        Op::EeSrcQ => &[O::R(F::Qa), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeSrcQLdIp => &[O::R(F::Qu), O::R(F::As), O::Simm(4), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeSrcQLdXp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeSrcQQup => &[O::R(F::Qa), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeSrci2q => &[O::R(F::Qs1), O::R(F::Qs0), O::U(F::Sar16)],
        Op::EeSrcmbS16Qacc => &[O::R(F::Qu), O::R(F::As), O::Zero],
        Op::EeSrcmbS8Qacc => &[O::R(F::Qu), O::R(F::As), O::Zero],
        Op::EeSrcq128StIncp => &[O::R(F::Qs0), O::R(F::Qs1), O::R(F::As)],
        Op::EeSrcxxp2q => &[O::R(F::Qs1), O::R(F::Qs0), O::R(F::As), O::R(F::Ad)],
        Op::EeSrsAccx => &[O::R(F::Au), O::R(F::As), O::Zero],
        Op::EeStAccxIp => &[O::R(F::As), O::Simm(3)],
        Op::EeStQaccHH32Ip => &[O::R(F::As), O::Simm(2)],
        Op::EeStQaccHL128Ip => &[O::R(F::As), O::Simm(4)],
        Op::EeStQaccLH32Ip => &[O::R(F::As), O::Simm(2)],
        Op::EeStQaccLL128Ip => &[O::R(F::As), O::Simm(4)],
        Op::EeStUaStateIp => &[O::R(F::As), O::Simm(4)],
        Op::EeStf128Ip => &[O::R(F::F3), O::R(F::F2), O::R(F::F1), O::R(F::F0), O::R(F::As), O::Simm(4)],
        Op::EeStf128Xp => &[O::R(F::F3), O::R(F::F2), O::R(F::F1), O::R(F::F0), O::R(F::As), O::R(F::Ad)],
        Op::EeStf64Ip => &[O::R(F::F1), O::R(F::F0), O::R(F::As), O::Simm(3)],
        Op::EeStf64Xp => &[O::R(F::F1), O::R(F::F0), O::R(F::As), O::R(F::Ad)],
        Op::EeStxq32 => &[O::R(F::Qv), O::R(F::Qs), O::R(F::As), O::U(F::Sel4), O::U(F::Sel8)],
        Op::EeVaddsS16 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVaddsS16LdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVaddsS16StIncp => &[O::R(F::Qv), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVaddsS32 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVaddsS32LdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVaddsS32StIncp => &[O::R(F::Qv), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVaddsS8 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVaddsS8LdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVaddsS8StIncp => &[O::R(F::Qv), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVcmpEqS16 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVcmpEqS32 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVcmpEqS8 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVcmpGtS16 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVcmpGtS32 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVcmpGtS8 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVcmpLtS16 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVcmpLtS32 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVcmpLtS8 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVld128Ip => &[O::R(F::Qu), O::R(F::As), O::Simm(4)],
        Op::EeVld128Xp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad)],
        Op::EeVldH64Ip => &[O::R(F::Qu), O::R(F::As), O::Simm(3)],
        Op::EeVldH64Xp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad)],
        Op::EeVldL64Ip => &[O::R(F::Qu), O::R(F::As), O::Simm(3)],
        Op::EeVldL64Xp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad)],
        Op::EeVldbc16 => &[O::R(F::Qu), O::R(F::As)],
        Op::EeVldbc16Ip => &[O::R(F::Qu), O::R(F::As), O::Uimm(1)],
        Op::EeVldbc16Xp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad)],
        Op::EeVldbc32 => &[O::R(F::Qu), O::R(F::As)],
        Op::EeVldbc32Ip => &[O::R(F::Qu), O::R(F::As), O::Simm(2)],
        Op::EeVldbc32Xp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad)],
        Op::EeVldbc8 => &[O::R(F::Qu), O::R(F::As)],
        Op::EeVldbc8Ip => &[O::R(F::Qu), O::R(F::As), O::Uimm(0)],
        Op::EeVldbc8Xp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad)],
        Op::EeVldhbc16Incp => &[O::R(F::Qu), O::R(F::Qu1), O::R(F::As)],
        Op::EeVmaxS16 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmaxS16LdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmaxS16StIncp => &[O::R(F::Qv), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmaxS32 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmaxS32LdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmaxS32StIncp => &[O::R(F::Qv), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmaxS8 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmaxS8LdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmaxS8StIncp => &[O::R(F::Qv), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVminS16 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVminS16LdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVminS16StIncp => &[O::R(F::Qv), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVminS32 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVminS32LdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVminS32StIncp => &[O::R(F::Qv), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVminS8 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVminS8LdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVminS8StIncp => &[O::R(F::Qv), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulS16 => &[O::R(F::Qz), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulS16LdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qz), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulS16StIncp => &[O::R(F::Qv), O::R(F::As), O::R(F::Qz), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulS8 => &[O::R(F::Qz), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulS8LdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qz), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulS8StIncp => &[O::R(F::Qv), O::R(F::As), O::R(F::Qz), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulU16 => &[O::R(F::Qz), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulU16LdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qz), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulU16StIncp => &[O::R(F::Qv), O::R(F::As), O::R(F::Qz), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulU8 => &[O::R(F::Qz), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulU8LdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qz), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulU8StIncp => &[O::R(F::Qv), O::R(F::As), O::R(F::Qz), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasS16Accx => &[O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasS16AccxLdIp => &[O::R(F::Qu), O::R(F::As), O::Simm(4), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasS16AccxLdIpQup => &[O::R(F::Qu), O::R(F::As), O::Simm(4), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasS16AccxLdXp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasS16AccxLdXpQup => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasS16Qacc => &[O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasS16QaccLdIp => &[O::R(F::Qu), O::R(F::As), O::Simm(4), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasS16QaccLdIpQup => &[O::R(F::Qu), O::R(F::As), O::Simm(4), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasS16QaccLdXp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasS16QaccLdXpQup => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasS16QaccLdbcIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasS16QaccLdbcIncpQup => &[O::R(F::Qu), O::R(F::As), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasS8Accx => &[O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasS8AccxLdIp => &[O::R(F::Qu), O::R(F::As), O::Simm(4), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasS8AccxLdIpQup => &[O::R(F::Qu), O::R(F::As), O::Simm(4), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasS8AccxLdXp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasS8AccxLdXpQup => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasS8Qacc => &[O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasS8QaccLdIp => &[O::R(F::Qu), O::R(F::As), O::Simm(4), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasS8QaccLdIpQup => &[O::R(F::Qu), O::R(F::As), O::Simm(4), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasS8QaccLdXp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasS8QaccLdXpQup => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasS8QaccLdbcIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasS8QaccLdbcIncpQup => &[O::R(F::Qu), O::R(F::As), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasU16Accx => &[O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasU16AccxLdIp => &[O::R(F::Qu), O::R(F::As), O::Simm(4), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasU16AccxLdIpQup => &[O::R(F::Qu), O::R(F::As), O::Simm(4), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasU16AccxLdXp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasU16AccxLdXpQup => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasU16Qacc => &[O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasU16QaccLdIp => &[O::R(F::Qu), O::R(F::As), O::Simm(4), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasU16QaccLdIpQup => &[O::R(F::Qu), O::R(F::As), O::Simm(4), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasU16QaccLdXp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasU16QaccLdXpQup => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasU16QaccLdbcIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasU16QaccLdbcIncpQup => &[O::R(F::Qu), O::R(F::As), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasU8Accx => &[O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasU8AccxLdIp => &[O::R(F::Qu), O::R(F::As), O::Simm(4), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasU8AccxLdIpQup => &[O::R(F::Qu), O::R(F::As), O::Simm(4), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasU8AccxLdXp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasU8AccxLdXpQup => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasU8Qacc => &[O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasU8QaccLdIp => &[O::R(F::Qu), O::R(F::As), O::Simm(4), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasU8QaccLdIpQup => &[O::R(F::Qu), O::R(F::As), O::Simm(4), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasU8QaccLdXp => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasU8QaccLdXpQup => &[O::R(F::Qu), O::R(F::As), O::R(F::Ad), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVmulasU8QaccLdbcIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVmulasU8QaccLdbcIncpQup => &[O::R(F::Qu), O::R(F::As), O::R(F::Qx), O::R(F::Qy), O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVpreluS16 => &[O::R(F::Qz), O::R(F::Qx), O::R(F::Qy), O::R(F::Ay)],
        Op::EeVpreluS8 => &[O::R(F::Qz), O::R(F::Qx), O::R(F::Qy), O::R(F::Ay)],
        Op::EeVreluS16 => &[O::R(F::Qs), O::R(F::Ax), O::R(F::Ay)],
        Op::EeVreluS8 => &[O::R(F::Qs), O::R(F::Ax), O::R(F::Ay)],
        Op::EeVsl32 => &[O::R(F::Qa), O::R(F::Qs)],
        Op::EeVsmulasS16Qacc => &[O::R(F::Qx), O::R(F::Qy), O::U(F::Sel8)],
        Op::EeVsmulasS16QaccLdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qx), O::R(F::Qy), O::U(F::Sel8)],
        Op::EeVsmulasS8Qacc => &[O::R(F::Qx), O::R(F::Qy), O::U(F::Sel16)],
        Op::EeVsmulasS8QaccLdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qx), O::R(F::Qy), O::U(F::Sel16)],
        Op::EeVsr32 => &[O::R(F::Qa), O::R(F::Qs)],
        Op::EeVst128Ip => &[O::R(F::Qv), O::R(F::As), O::Simm(4)],
        Op::EeVst128Xp => &[O::R(F::Qv), O::R(F::As), O::R(F::Ad)],
        Op::EeVstH64Ip => &[O::R(F::Qv), O::R(F::As), O::Simm(3)],
        Op::EeVstH64Xp => &[O::R(F::Qv), O::R(F::As), O::R(F::Ad)],
        Op::EeVstL64Ip => &[O::R(F::Qv), O::R(F::As), O::Simm(3)],
        Op::EeVstL64Xp => &[O::R(F::Qv), O::R(F::As), O::R(F::Ad)],
        Op::EeVsubsS16 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVsubsS16LdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVsubsS16StIncp => &[O::R(F::Qv), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVsubsS32 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVsubsS32LdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVsubsS32StIncp => &[O::R(F::Qv), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVsubsS8 => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVsubsS8LdIncp => &[O::R(F::Qu), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVsubsS8StIncp => &[O::R(F::Qv), O::R(F::As), O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeVunzip16 => &[O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVunzip32 => &[O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVunzip8 => &[O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVzip16 => &[O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVzip32 => &[O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeVzip8 => &[O::R(F::Qs0), O::R(F::Qs1)],
        Op::EeWrMaskGpioOut => &[O::R(F::As), O::R(F::Ax)],
        Op::EeXorq => &[O::R(F::Qa), O::R(F::Qx), O::R(F::Qy)],
        Op::EeZeroAccx => &[],
        Op::EeZeroQ => &[O::R(F::Qa)],
        Op::EeZeroQacc => &[],
        Op::LdQr => &[O::R(F::Qu), O::R(F::As), O::Simm(4)],
        Op::MvQr => &[O::R(F::Qu), O::R(F::Qs)],
        Op::StQr => &[O::R(F::Qs), O::R(F::As), O::Simm(4)],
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

/// The scaled offset of `op` (0 if it has none): sign-extended for a
/// `Simm`, zero-extended for a `Uimm`.
pub(super) fn offset(op: Op, w: u32) -> u32 {
    let Some((shift, signed)) = syntax(op).iter().find_map(|o| match o {
        O::Simm(n) => Some((*n, true)),
        O::Uimm(n) => Some((*n, false)),
        _ => None,
    }) else {
        return 0;
    };
    let bits = width(op, F::Imm);
    let raw = field(op, w, F::Imm);
    let v = if signed {
        (((raw << (32 - bits)) as i32) >> (32 - bits)) as u32
    } else {
        raw
    };
    v << shift
}

/// The highest address-register quad `op` names, for `WindowCheck`.
pub(super) fn ar_quad(op: Op, w: u32) -> u32 {
    syntax(op)
        .iter()
        .filter_map(|o| match o {
            O::R(f @ (F::As | F::Ad | F::Au | F::At | F::Ax | F::Ay)) => {
                Some(field(op, w, *f) >> 2)
            }
            _ => None,
        })
        .max()
        .unwrap_or(0)
}

/// Whether `f` names a `q` register.
pub(super) const fn is_q(f: F) -> bool {
    matches!(
        f,
        F::Qa
            | F::Qu
            | F::Qv
            | F::Qs
            | F::Qs0
            | F::Qs1
            | F::Qx
            | F::Qy
            | F::Qz
            | F::Qz1
            | F::Qm
            | F::Qu1
            | F::Qa0
            | F::Qa1
    )
}

/// Whether `f` names a floating-point register.
pub(super) const fn is_f(f: F) -> bool {
    matches!(f, F::F0 | F::F1 | F::F2 | F::F3)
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
            O::R(f) if is_f(f) => format!("f{}", field(op, w, f) & 15),
            O::R(f) => format!("a{}", field(op, w, f) & 15),
            O::Simm(_) => format!("{}", offset(op, w) as i32),
            O::Uimm(_) => format!("{}", offset(op, w)),
            O::U(f) => format!("{}", field(op, w, f)),
            O::Zero => String::from("0"),
        };
        out.push_str(&text);
    }
    out
}

// ---------------------------------------------------------------------------
// The register file
// ---------------------------------------------------------------------------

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
mod tests;
