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
//! # Reading the operations
//!
//! Where the pseudocode leaves a width open, this module takes the one that
//! loses nothing: products and the sums inside a butterfly are computed at
//! full precision, shifted (arithmetically for signed data, logically for
//! unsigned), and only then truncated to the destination lane — the
//! wraparound §1.5.4 specifies for every result not marked as saturating.
//! Register operands are all read before any is written, as in any TIE
//! operation, and the memory access comes first, so a faulting access
//! leaves the register file as it was. Where the manual leaves a value
//! undefined, the pattern of the defined ones is continued:
//! `EE.FFT.CMUL.S16.LD.XP`'s `sel8` 6 and 7 and `.ST.XP`'s 0..5 pick the
//! complex pair `sel8 >> 1` as their siblings do, and `.ST.XP`'s `upd4` 3
//! stores as 0 does. `EE.BITREV` with an `FFT_BIT_WIDTH` outside 3..10
//! leaves `qa` alone (and still steps `as`).
//!
//! `EE.LDF.*` and `EE.STF.*` move the floating-point registers, which are
//! coprocessor 0's: they need `CPENABLE[0]` as well as `CPENABLE[3]`, so
//! a lazily switched FPU context is never read or written behind its
//! owner's back.
//!
//! # The dedicated-GPIO instructions
//!
//! `EE.GET_GPIO_IN`, `EE.SET_BIT_GPIO_OUT`, `EE.CLR_BIT_GPIO_OUT` and
//! `EE.WR_MASK_GPIO_OUT` drive an 8-bit port that the GPIO matrix routes to
//! pins (§1.5.2). The port is not wired out of the core here: `GPIO_OUT` is
//! held as processor state (and snapshotted) and `GPIO_IN` reads 0. A
//! board that routes the port would read and drive it through the core;
//! none does yet. The instructions touch no coprocessor-3
//! state (`tie.h` lists no `GPIO_OUT` in any save area), so they are not
//! gated by `CPENABLE[3]` (requirement [`Req::PieGpio`]).
//!
//! # How the description is laid out
//!
//! The rows live in [`super::isa`]'s table (requirement `pie`, operand
//! layout `Pie`); this module carries what the generic layouts cannot: each
//! row's split operand fields and its assembler operand order, both
//! generated from the manual's encoding and syntax lines, so the decoder,
//! the interpreter and the disassembler read the same description — and
//! the arithmetic, as pure functions on the 128-bit registers.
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
// The arithmetic families
// ---------------------------------------------------------------------------

/// The memory half of a row that pairs an operation with an access.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Mem {
    /// No access.
    None,
    /// `.LD.INCP`: load 16 bytes at `as` (aligned) into `qu`, `as += 16`.
    LdIncp,
    /// `.ST.INCP`: store `qv` at `as` (aligned), `as += 16`.
    StIncp,
    /// `.LD.IP`: load 16 bytes into `qu`, `as +=` the scaled offset.
    LdIp,
    /// `.LD.XP`: load 16 bytes into `qu`, `as += ad`.
    LdXp,
    /// `.LDBC.INCP`: load one element and broadcast it into `qu`, `as +=`
    /// the element's size.
    LdbcIncp,
}

/// An element-wise operation on two `q` registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Bin {
    /// `EE.VADDS`: saturating add.
    Adds,
    /// `EE.VSUBS`: saturating subtract.
    Subs,
    /// `EE.VMAX`.
    Max,
    /// `EE.VMIN`.
    Min,
    /// `EE.VCMP.EQ`: all ones where equal.
    Eq,
    /// `EE.VCMP.GT`.
    Gt,
    /// `EE.VCMP.LT`.
    Lt,
    /// `EE.VMUL.S*`: signed product, arithmetically shifted by `SAR`.
    MulS,
    /// `EE.VMUL.U*`: unsigned product, logically shifted by `SAR`.
    MulU,
    /// `EE.CMUL.S16`: complex product of one half, shifted by `SAR`.
    Cmul,
}

/// The element-wise rows: operation, element width and memory half.
pub(super) fn binop(op: Op) -> Option<(Bin, u32, Mem)> {
    Some(match op {
        Op::EeCmulS16 => (Bin::Cmul, 16, Mem::None),
        Op::EeCmulS16LdIncp => (Bin::Cmul, 16, Mem::LdIncp),
        Op::EeCmulS16StIncp => (Bin::Cmul, 16, Mem::StIncp),
        Op::EeVaddsS16 => (Bin::Adds, 16, Mem::None),
        Op::EeVaddsS16LdIncp => (Bin::Adds, 16, Mem::LdIncp),
        Op::EeVaddsS16StIncp => (Bin::Adds, 16, Mem::StIncp),
        Op::EeVaddsS32 => (Bin::Adds, 32, Mem::None),
        Op::EeVaddsS32LdIncp => (Bin::Adds, 32, Mem::LdIncp),
        Op::EeVaddsS32StIncp => (Bin::Adds, 32, Mem::StIncp),
        Op::EeVaddsS8 => (Bin::Adds, 8, Mem::None),
        Op::EeVaddsS8LdIncp => (Bin::Adds, 8, Mem::LdIncp),
        Op::EeVaddsS8StIncp => (Bin::Adds, 8, Mem::StIncp),
        Op::EeVcmpEqS16 => (Bin::Eq, 16, Mem::None),
        Op::EeVcmpEqS32 => (Bin::Eq, 32, Mem::None),
        Op::EeVcmpEqS8 => (Bin::Eq, 8, Mem::None),
        Op::EeVcmpGtS16 => (Bin::Gt, 16, Mem::None),
        Op::EeVcmpGtS32 => (Bin::Gt, 32, Mem::None),
        Op::EeVcmpGtS8 => (Bin::Gt, 8, Mem::None),
        Op::EeVcmpLtS16 => (Bin::Lt, 16, Mem::None),
        Op::EeVcmpLtS32 => (Bin::Lt, 32, Mem::None),
        Op::EeVcmpLtS8 => (Bin::Lt, 8, Mem::None),
        Op::EeVmaxS16 => (Bin::Max, 16, Mem::None),
        Op::EeVmaxS16LdIncp => (Bin::Max, 16, Mem::LdIncp),
        Op::EeVmaxS16StIncp => (Bin::Max, 16, Mem::StIncp),
        Op::EeVmaxS32 => (Bin::Max, 32, Mem::None),
        Op::EeVmaxS32LdIncp => (Bin::Max, 32, Mem::LdIncp),
        Op::EeVmaxS32StIncp => (Bin::Max, 32, Mem::StIncp),
        Op::EeVmaxS8 => (Bin::Max, 8, Mem::None),
        Op::EeVmaxS8LdIncp => (Bin::Max, 8, Mem::LdIncp),
        Op::EeVmaxS8StIncp => (Bin::Max, 8, Mem::StIncp),
        Op::EeVminS16 => (Bin::Min, 16, Mem::None),
        Op::EeVminS16LdIncp => (Bin::Min, 16, Mem::LdIncp),
        Op::EeVminS16StIncp => (Bin::Min, 16, Mem::StIncp),
        Op::EeVminS32 => (Bin::Min, 32, Mem::None),
        Op::EeVminS32LdIncp => (Bin::Min, 32, Mem::LdIncp),
        Op::EeVminS32StIncp => (Bin::Min, 32, Mem::StIncp),
        Op::EeVminS8 => (Bin::Min, 8, Mem::None),
        Op::EeVminS8LdIncp => (Bin::Min, 8, Mem::LdIncp),
        Op::EeVminS8StIncp => (Bin::Min, 8, Mem::StIncp),
        Op::EeVmulS16 => (Bin::MulS, 16, Mem::None),
        Op::EeVmulS16LdIncp => (Bin::MulS, 16, Mem::LdIncp),
        Op::EeVmulS16StIncp => (Bin::MulS, 16, Mem::StIncp),
        Op::EeVmulS8 => (Bin::MulS, 8, Mem::None),
        Op::EeVmulS8LdIncp => (Bin::MulS, 8, Mem::LdIncp),
        Op::EeVmulS8StIncp => (Bin::MulS, 8, Mem::StIncp),
        Op::EeVmulU16 => (Bin::MulU, 16, Mem::None),
        Op::EeVmulU16LdIncp => (Bin::MulU, 16, Mem::LdIncp),
        Op::EeVmulU16StIncp => (Bin::MulU, 16, Mem::StIncp),
        Op::EeVmulU8 => (Bin::MulU, 8, Mem::None),
        Op::EeVmulU8LdIncp => (Bin::MulU, 8, Mem::LdIncp),
        Op::EeVmulU8StIncp => (Bin::MulU, 8, Mem::StIncp),
        Op::EeVsubsS16 => (Bin::Subs, 16, Mem::None),
        Op::EeVsubsS16LdIncp => (Bin::Subs, 16, Mem::LdIncp),
        Op::EeVsubsS16StIncp => (Bin::Subs, 16, Mem::StIncp),
        Op::EeVsubsS32 => (Bin::Subs, 32, Mem::None),
        Op::EeVsubsS32LdIncp => (Bin::Subs, 32, Mem::LdIncp),
        Op::EeVsubsS32StIncp => (Bin::Subs, 32, Mem::StIncp),
        Op::EeVsubsS8 => (Bin::Subs, 8, Mem::None),
        Op::EeVsubsS8LdIncp => (Bin::Subs, 8, Mem::LdIncp),
        Op::EeVsubsS8StIncp => (Bin::Subs, 8, Mem::StIncp),
        _ => return None,
    })
}

/// A multiply-accumulate row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Mac {
    /// Element width: 8 or 16.
    pub bits: u32,
    /// Signed elements and a signed accumulator.
    pub signed: bool,
    /// Accumulate the sum into `ACCX`, rather than each product into its
    /// `QACC` lane.
    pub accx: bool,
    /// `EE.VSMULAS`: one element of `qy`, chosen by `sel`, times every
    /// element of `qx`.
    pub scalar: bool,
    /// The access the row makes alongside.
    pub mem: Mem,
    /// `.QUP`: also funnel `{qs1, qs0}` by `SAR_BYTE` into `qs0`.
    pub qup: bool,
}

const fn mac(bits: u32, signed: bool, accx: bool, scalar: bool, mem: Mem, qup: bool) -> Mac {
    Mac {
        bits,
        signed,
        accx,
        scalar,
        mem,
        qup,
    }
}

/// The multiply-accumulate rows (`EE.VMULAS.*`, `EE.VSMULAS.*`).
pub(super) fn mac_of(op: Op) -> Option<Mac> {
    Some(match op {
        Op::EeVmulasS16Accx => mac(16, true, true, false, Mem::None, false),
        Op::EeVmulasS16AccxLdIp => mac(16, true, true, false, Mem::LdIp, false),
        Op::EeVmulasS16AccxLdIpQup => mac(16, true, true, false, Mem::LdIp, true),
        Op::EeVmulasS16AccxLdXp => mac(16, true, true, false, Mem::LdXp, false),
        Op::EeVmulasS16AccxLdXpQup => mac(16, true, true, false, Mem::LdXp, true),
        Op::EeVmulasS16Qacc => mac(16, true, false, false, Mem::None, false),
        Op::EeVmulasS16QaccLdIp => mac(16, true, false, false, Mem::LdIp, false),
        Op::EeVmulasS16QaccLdIpQup => mac(16, true, false, false, Mem::LdIp, true),
        Op::EeVmulasS16QaccLdXp => mac(16, true, false, false, Mem::LdXp, false),
        Op::EeVmulasS16QaccLdXpQup => mac(16, true, false, false, Mem::LdXp, true),
        Op::EeVmulasS16QaccLdbcIncp => mac(16, true, false, false, Mem::LdbcIncp, false),
        Op::EeVmulasS16QaccLdbcIncpQup => mac(16, true, false, false, Mem::LdbcIncp, true),
        Op::EeVmulasS8Accx => mac(8, true, true, false, Mem::None, false),
        Op::EeVmulasS8AccxLdIp => mac(8, true, true, false, Mem::LdIp, false),
        Op::EeVmulasS8AccxLdIpQup => mac(8, true, true, false, Mem::LdIp, true),
        Op::EeVmulasS8AccxLdXp => mac(8, true, true, false, Mem::LdXp, false),
        Op::EeVmulasS8AccxLdXpQup => mac(8, true, true, false, Mem::LdXp, true),
        Op::EeVmulasS8Qacc => mac(8, true, false, false, Mem::None, false),
        Op::EeVmulasS8QaccLdIp => mac(8, true, false, false, Mem::LdIp, false),
        Op::EeVmulasS8QaccLdIpQup => mac(8, true, false, false, Mem::LdIp, true),
        Op::EeVmulasS8QaccLdXp => mac(8, true, false, false, Mem::LdXp, false),
        Op::EeVmulasS8QaccLdXpQup => mac(8, true, false, false, Mem::LdXp, true),
        Op::EeVmulasS8QaccLdbcIncp => mac(8, true, false, false, Mem::LdbcIncp, false),
        Op::EeVmulasS8QaccLdbcIncpQup => mac(8, true, false, false, Mem::LdbcIncp, true),
        Op::EeVmulasU16Accx => mac(16, false, true, false, Mem::None, false),
        Op::EeVmulasU16AccxLdIp => mac(16, false, true, false, Mem::LdIp, false),
        Op::EeVmulasU16AccxLdIpQup => mac(16, false, true, false, Mem::LdIp, true),
        Op::EeVmulasU16AccxLdXp => mac(16, false, true, false, Mem::LdXp, false),
        Op::EeVmulasU16AccxLdXpQup => mac(16, false, true, false, Mem::LdXp, true),
        Op::EeVmulasU16Qacc => mac(16, false, false, false, Mem::None, false),
        Op::EeVmulasU16QaccLdIp => mac(16, false, false, false, Mem::LdIp, false),
        Op::EeVmulasU16QaccLdIpQup => mac(16, false, false, false, Mem::LdIp, true),
        Op::EeVmulasU16QaccLdXp => mac(16, false, false, false, Mem::LdXp, false),
        Op::EeVmulasU16QaccLdXpQup => mac(16, false, false, false, Mem::LdXp, true),
        Op::EeVmulasU16QaccLdbcIncp => mac(16, false, false, false, Mem::LdbcIncp, false),
        Op::EeVmulasU16QaccLdbcIncpQup => mac(16, false, false, false, Mem::LdbcIncp, true),
        Op::EeVmulasU8Accx => mac(8, false, true, false, Mem::None, false),
        Op::EeVmulasU8AccxLdIp => mac(8, false, true, false, Mem::LdIp, false),
        Op::EeVmulasU8AccxLdIpQup => mac(8, false, true, false, Mem::LdIp, true),
        Op::EeVmulasU8AccxLdXp => mac(8, false, true, false, Mem::LdXp, false),
        Op::EeVmulasU8AccxLdXpQup => mac(8, false, true, false, Mem::LdXp, true),
        Op::EeVmulasU8Qacc => mac(8, false, false, false, Mem::None, false),
        Op::EeVmulasU8QaccLdIp => mac(8, false, false, false, Mem::LdIp, false),
        Op::EeVmulasU8QaccLdIpQup => mac(8, false, false, false, Mem::LdIp, true),
        Op::EeVmulasU8QaccLdXp => mac(8, false, false, false, Mem::LdXp, false),
        Op::EeVmulasU8QaccLdXpQup => mac(8, false, false, false, Mem::LdXp, true),
        Op::EeVmulasU8QaccLdbcIncp => mac(8, false, false, false, Mem::LdbcIncp, false),
        Op::EeVmulasU8QaccLdbcIncpQup => mac(8, false, false, false, Mem::LdbcIncp, true),
        Op::EeVsmulasS16Qacc => mac(16, true, false, true, Mem::None, false),
        Op::EeVsmulasS16QaccLdIncp => mac(16, true, false, true, Mem::LdIncp, false),
        Op::EeVsmulasS8Qacc => mac(8, true, false, true, Mem::None, false),
        Op::EeVsmulasS8QaccLdIncp => mac(8, true, false, true, Mem::LdIncp, false),
        _ => return None,
    })
}

// ---------------------------------------------------------------------------
// The register file
// ---------------------------------------------------------------------------

/// The PIE register file, and the dedicated-GPIO output port.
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
    /// `GPIO_OUT`, 8 bits (§1.5.2.1).
    pub gpio_out: u32,
}

/// `ACCX`'s 40 bits.
pub(super) const ACCX_MASK: u64 = (1 << 40) - 1;

/// `bits` (at most 40) of a 160-bit accumulator half, from bit `pos`.
fn get160(words: &[u32; 5], pos: u32, bits: u32) -> u64 {
    let first = (pos / 32) as usize;
    let mut acc = 0u128;
    for (k, w) in words.iter().skip(first).take(3).enumerate() {
        acc |= u128::from(*w) << (32 * k);
    }
    ((acc >> (pos % 32)) as u64) & mask(bits)
}

/// Write `bits` of `v` into a 160-bit accumulator half at bit `pos`.
fn set160(words: &mut [u32; 5], pos: u32, bits: u32, v: u64) {
    let first = (pos / 32) as usize;
    let sh = pos % 32;
    let mut acc = 0u128;
    for (k, w) in words.iter().skip(first).take(3).enumerate() {
        acc |= u128::from(*w) << (32 * k);
    }
    let m = u128::from(mask(bits)) << sh;
    acc = (acc & !m) | ((u128::from(v) << sh) & m);
    for (k, w) in words.iter_mut().skip(first).take(3).enumerate() {
        *w = (acc >> (32 * k)) as u32;
    }
}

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

    /// `QACC` lane `i`, `bits` (20 or 40) wide, as raw bits: lanes
    /// `0..160/bits` are `QACC_L`'s, the rest `QACC_H`'s.
    pub(super) fn qacc_lane(&self, bits: u32, i: u32) -> u64 {
        let half = 160 / bits;
        if i < half {
            get160(&self.qacc_l, i * bits, bits)
        } else {
            get160(&self.qacc_h, (i - half) * bits, bits)
        }
    }

    /// Write `QACC` lane `i`, truncating `v` to `bits`.
    pub(super) fn set_qacc_lane(&mut self, bits: u32, i: u32, v: u64) {
        let half = 160 / bits;
        if i < half {
            set160(&mut self.qacc_l, i * bits, bits, v);
        } else {
            set160(&mut self.qacc_h, (i - half) * bits, bits, v);
        }
    }

    /// `EE.MOV.*.QACC` and `EE.LDQA.*`: each `bits`-wide element of `v`,
    /// sign- or zero-extended into its `QACC` lane (20 bits for bytes, 40
    /// for halfwords).
    pub(super) fn set_qacc_from(&mut self, v: u128, bits: u32, signed: bool) {
        let acc = acc_bits(bits);
        for i in 0..128 / bits {
            let e = if signed {
                lane_s(v, bits, i) as u64
            } else {
                lane_u(v, bits, i)
            };
            self.set_qacc_lane(acc, i, e);
        }
    }

    /// `EE.VMULAS.*.QACC` and `EE.VSMULAS`: each product into its `QACC`
    /// lane, saturated to the lane.
    pub(super) fn mac_qacc(&mut self, x: u128, y: u128, bits: u32, signed: bool) {
        let acc = acc_bits(bits);
        for i in 0..128 / bits {
            let old = self.qacc_lane(acc, i);
            let v = if signed {
                let sum = sext(old, acc) + lane_s(x, bits, i) * lane_s(y, bits, i);
                sat_s(sum, acc) as u64
            } else {
                (old + lane_u(x, bits, i) * lane_u(y, bits, i)).min(mask(acc))
            };
            self.set_qacc_lane(acc, i, v);
        }
    }

    /// `EE.SRCMB.S8.QACC` (`bits` 8) and `.S16` (16): every `QACC` lane
    /// shifted right arithmetically by `shift` and written back, and the
    /// lanes saturated to `bits` into the result.
    pub(super) fn srcmb(&mut self, bits: u32, shift: u32) -> u128 {
        let acc = acc_bits(bits);
        let mut out = 0;
        for i in 0..128 / bits {
            let v = sext(self.qacc_lane(acc, i), acc) >> shift.min(63);
            self.set_qacc_lane(acc, i, v as u64);
            out = set_lane(out, bits, i, sat_s(v, bits) as u64);
        }
        out
    }
}

// ---------------------------------------------------------------------------
// Lane arithmetic (TRM v1.8 §1.8's operations)
// ---------------------------------------------------------------------------

/// The low `bits` (at most 64) set.
const fn mask(bits: u32) -> u64 {
    if bits >= 64 {
        u64::MAX
    } else {
        (1 << bits) - 1
    }
}

/// A `QACC` lane's width for `bits`-wide elements (§1.3.3).
const fn acc_bits(bits: u32) -> u32 {
    if bits == 8 { 20 } else { 40 }
}

/// Sign-extend the low `bits` of `v`.
pub(super) const fn sext(v: u64, bits: u32) -> i64 {
    ((v << (64 - bits)) as i64) >> (64 - bits)
}

/// Saturate `v` to a signed `bits`-wide value.
fn sat_s(v: i64, bits: u32) -> i64 {
    v.clamp(-(1 << (bits - 1)), (1 << (bits - 1)) - 1)
}

/// Element `i` of `v`, `bits` wide, zero-extended.
#[inline]
pub(super) fn lane_u(v: u128, bits: u32, i: u32) -> u64 {
    ((v >> (bits * i)) as u64) & mask(bits)
}

/// Element `i` of `v`, `bits` wide, sign-extended.
#[inline]
pub(super) fn lane_s(v: u128, bits: u32, i: u32) -> i64 {
    sext(lane_u(v, bits, i), bits)
}

/// `v` with element `i` replaced by the low `bits` of `x`.
#[inline]
pub(super) fn set_lane(v: u128, bits: u32, i: u32, x: u64) -> u128 {
    let m = u128::from(mask(bits)) << (bits * i);
    (v & !m) | ((u128::from(x) << (bits * i)) & m)
}

/// Element `i` of `v` in every lane.
pub(super) fn broadcast(v: u128, bits: u32, i: u32) -> u128 {
    splat(lane_u(v, bits, i), bits)
}

/// `x`'s low `bits` in every lane.
pub(super) fn splat(x: u64, bits: u32) -> u128 {
    (0..128 / bits).fold(0, |acc, i| set_lane(acc, bits, i, x))
}

/// The element-wise operations. `sar` is `SAR[5:0]`, `sel` `EE.CMUL`'s
/// `sel4`, and `old` the destination's value, which `EE.CMUL` writes half
/// of.
pub(super) fn binary(
    kind: Bin,
    bits: u32,
    x: u128,
    y: u128,
    sar: u32,
    sel: u32,
    old: u128,
) -> u128 {
    if kind == Bin::Cmul {
        return cmul(x, y, sar, sel, old);
    }
    let ones = mask(bits);
    let mut out = 0;
    for i in 0..128 / bits {
        let (a, b) = (lane_s(x, bits, i), lane_s(y, bits, i));
        let r = match kind {
            Bin::Adds => sat_s(a + b, bits) as u64,
            Bin::Subs => sat_s(a - b, bits) as u64,
            Bin::Max => a.max(b) as u64,
            Bin::Min => a.min(b) as u64,
            Bin::Eq => u64::from(a == b) * ones,
            Bin::Gt => u64::from(a > b) * ones,
            Bin::Lt => u64::from(a < b) * ones,
            Bin::MulS => ((a * b) >> sar) as u64,
            Bin::MulU => (lane_u(x, bits, i) * lane_u(y, bits, i)) >> sar,
            Bin::Cmul => continue,
        };
        out = set_lane(out, bits, i, r);
    }
    out
}

/// `EE.CMUL.S16`: `sel` 0 and 1 multiply the complex pairs of the low and
/// the high half, 2 and 3 the same by the conjugate; the other half of
/// `old` is kept.
fn cmul(x: u128, y: u128, sar: u32, sel: u32, old: u128) -> u128 {
    let conj = sel & 2 != 0;
    let mut out = old;
    for p in [2 * (sel & 1), 2 * (sel & 1) + 1] {
        let (x0, x1) = (lane_s(x, 16, 2 * p), lane_s(x, 16, 2 * p + 1));
        let (y0, y1) = (lane_s(y, 16, 2 * p), lane_s(y, 16, 2 * p + 1));
        let (lo, hi) = if conj {
            (x0 * y0 + x1 * y1, x0 * y1 - x1 * y0)
        } else {
            (x0 * y0 - x1 * y1, x0 * y1 + x1 * y0)
        };
        out = set_lane(out, 16, 2 * p, (lo >> sar) as u64);
        out = set_lane(out, 16, 2 * p + 1, (hi >> sar) as u64);
    }
    out
}

/// `EE.FFT.CMUL.S16`'s complex product of pair `sel >> 1` (16-bit lanes
/// `2p` and `2p + 1`), by the conjugate of `qy` for an even `sel`, as the
/// 32-bit `{high, low}` result.
pub(super) fn fft_cmul(x: u128, y: u128, sar: u32, sel: u32) -> u32 {
    let p = (sel >> 1) & 3;
    let (x0, x1) = (lane_s(x, 16, 2 * p), lane_s(x, 16, 2 * p + 1));
    let (y0, y1) = (lane_s(y, 16, 2 * p), lane_s(y, 16, 2 * p + 1));
    let (lo, hi) = if sel & 1 == 0 {
        (x0 * y0 + x1 * y1, x1 * y0 - x0 * y1)
    } else {
        (x0 * y0 - x1 * y1, x1 * y0 + x0 * y1)
    };
    (((lo >> sar) as u32) & 0xffff) | (((hi >> sar) as u32) << 16)
}

/// `EE.FFT.AMS.S16`'s butterfly on complex pair `p` (16-bit lanes `2p`,
/// `2p + 1`) of `qx`, `qy` and the twiddle `qm`: `(sum, difference)` as
/// 32-bit `{high, low}` pairs — what goes to `qz` (or `at`) and to `qz1`.
pub(super) fn fft_ams(x: u128, y: u128, m: u128, p: u32, sel: u32, sar: u32) -> (u32, u32) {
    let l = |v: u128, k: u32| lane_s(v, 16, 2 * p + k);
    let (x0, x1, y0, y1, m0, m1) = (l(x, 0), l(x, 1), l(y, 0), l(y, 1), l(m, 0), l(m, 1));
    let t0 = x0 + y0;
    let t1 = x1 - y1;
    let (d, s) = (x0 - y0, x1 + y1);
    let (t2, t3) = if sel & 1 == 0 {
        ((d * m0 - s * m1) >> sar, (d * m1 + s * m0) >> sar)
    } else {
        ((s * m1 + d * m0) >> sar, (s * m0 - d * m1) >> sar)
    };
    // Every temporary is 16 bits wide; the sums wrap.
    let h = |v: i64| (v as u32) & 0xffff;
    let (t0, t1, t2, t3) = (h(t0), h(t1), h(t2), h(t3));
    let sum = (t0.wrapping_add(t2) & 0xffff) | (t1.wrapping_add(t3) << 16);
    let diff = (t0.wrapping_sub(t2) & 0xffff) | (t3.wrapping_sub(t1) << 16);
    (sum, diff)
}

/// `EE.FFT.R2BF.S16`: the radix-2 butterfly, `(qa0, qa1)`.
pub(super) fn r2bf(x: u128, y: u128, sel: u32) -> (u128, u128) {
    let w = |v: u128, k: u32| (v >> (32 * k)) as u32 as u128;
    let d = |v: u128, k: u32| (v >> (64 * k)) as u64 as u128;
    let (a, b) = if sel & 1 == 0 {
        (d(x, 0) | (d(y, 0) << 64), d(x, 1) | (d(y, 1) << 64))
    } else {
        (
            w(x, 0) | (w(x, 2) << 32) | (w(y, 0) << 64) | (w(y, 2) << 96),
            w(x, 1) | (w(x, 3) << 32) | (w(y, 1) << 64) | (w(y, 3) << 96),
        )
    };
    let (mut q0, mut q1) = (0, 0);
    for i in 0..4 {
        let (a0, b0) = (lane_u(a, 16, i), lane_u(b, 16, i));
        let (a1, b1) = (lane_u(a, 16, i + 4), lane_u(b, 16, i + 4));
        q0 = set_lane(q0, 16, i, a0.wrapping_add(b0));
        q0 = set_lane(q0, 16, i + 4, a0.wrapping_sub(b0));
        q1 = set_lane(q1, 16, i, a1.wrapping_add(b1));
        q1 = set_lane(q1, 16, i + 4, a1.wrapping_sub(b1));
    }
    (q0, q1)
}

/// Every 16-bit lane of `v` arithmetically shifted right by `sh`.
pub(super) fn sra16(v: u128, sh: u32) -> u128 {
    (0..8).fold(0, |acc, i| {
        set_lane(acc, 16, i, (lane_s(v, 16, i) >> sh) as u64)
    })
}

/// `v` with its four words in the opposite order (the `.R32` forms'
/// big-endian word order).
pub(super) fn words_reversed(v: u128) -> u128 {
    let w = |k: u32| u128::from((v >> (32 * k)) as u32);
    (w(0) << 96) | (w(1) << 64) | (w(2) << 32) | w(3)
}

/// `EE.BITREV`: for the eight 16-bit lanes, `max(n, reverse(n))` of the low
/// `width` bits of `n = base + i` — six lanes and zeros above for a width
/// of 3. `None` for a width outside 3..=10, which the manual leaves
/// undefined.
pub(super) fn bitrev(base: u32, width: u32) -> Option<u128> {
    if !(3..=10).contains(&width) {
        return None;
    }
    let lanes = if width == 3 { 6 } else { 8 };
    let mut out = 0;
    for i in 0..lanes {
        let n = (base.wrapping_add(i) & 0xffff) & ((1 << width) - 1);
        let r = n.reverse_bits() >> (32 - width);
        out = set_lane(out, 16, i, u64::from(n.max(r)));
    }
    Some(out)
}

/// `EE.VZIP`: the elements of `a` (`qs0`) and `b` (`qs1`) interleaved,
/// `a0 b0 a1 b1 ..`, the low half into the first result.
pub(super) fn zip(a: u128, b: u128, bits: u32) -> (u128, u128) {
    let n = 128 / bits;
    let (mut lo, mut hi) = (0, 0);
    for k in 0..2 * n {
        let v = if k % 2 == 0 {
            lane_u(a, bits, k / 2)
        } else {
            lane_u(b, bits, k / 2)
        };
        if k < n {
            lo = set_lane(lo, bits, k, v);
        } else {
            hi = set_lane(hi, bits, k - n, v);
        }
    }
    (lo, hi)
}

/// `EE.VUNZIP`: the even elements of `{b, a}` into the first result, the
/// odd ones into the second — `zip`'s inverse.
pub(super) fn unzip(a: u128, b: u128, bits: u32) -> (u128, u128) {
    let n = 128 / bits;
    let (mut even, mut odd) = (0, 0);
    for k in 0..2 * n {
        let v = if k < n {
            lane_u(a, bits, k)
        } else {
            lane_u(b, bits, k - n)
        };
        if k % 2 == 0 {
            even = set_lane(even, bits, k / 2, v);
        } else {
            odd = set_lane(odd, bits, k / 2, v);
        }
    }
    (even, odd)
}

/// `EE.VPRELU` (and `EE.VRELU`, with `y` one value in every lane): each
/// element of `x` not greater than 0 becomes `(x * y) >> sh`.
pub(super) fn prelu(x: u128, y: u128, bits: u32, sh: u32) -> u128 {
    let mut out = x;
    for i in 0..128 / bits {
        let a = lane_s(x, bits, i);
        if a <= 0 {
            out = set_lane(out, bits, i, ((a * lane_s(y, bits, i)) >> sh) as u64);
        }
    }
    out
}

/// `EE.VSL.32` (`left`) and `EE.VSR.32`: each word shifted by `SAR[5:0]`,
/// zeros in on the left and the sign on the right.
pub(super) fn shift32(v: u128, sar: u32, left: bool) -> u128 {
    (0..4).fold(0, |acc, i| {
        let w = lane_u(v, 32, i);
        let r = if left {
            (w << sar) & 0xffff_ffff
        } else {
            (sext(w, 32) >> sar) as u64
        };
        set_lane(acc, 32, i, r)
    })
}

/// `EE.VMULAS.*.ACCX`: the sum of the element products added to `ACCX`
/// and saturated to 40 bits, signed or unsigned.
pub(super) fn mac_accx(accx: u64, x: u128, y: u128, bits: u32, signed: bool) -> u64 {
    let n = 128 / bits;
    if signed {
        let sum = (0..n).fold(sext(accx, 40), |s, i| {
            s + lane_s(x, bits, i) * lane_s(y, bits, i)
        });
        sat_s(sum, 40) as u64 & ACCX_MASK
    } else {
        let sum = (0..n).fold(accx & ACCX_MASK, |s, i| {
            s + lane_u(x, bits, i) * lane_u(y, bits, i)
        });
        sum.min(ACCX_MASK)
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
