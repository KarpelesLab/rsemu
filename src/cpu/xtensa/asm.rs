//! A test-only assembler: instruction words built from the manual's field
//! layouts (*ISA Reference Manual* §7.1) rather than from [`isa::TABLE`].
//!
//! No Xtensa assembler is installed on the machines this was written on —
//! the host LLVM was built without the experimental Xtensa target and no
//! `xtensa-*-elf-as` is present — so every test program is hand-encoded
//! here. The encoders place fields by the format figures, and the opcode
//! values come from chapter 7's maps; `isa`'s own tests check a handful of
//! words against chapter 6's instruction-word figures, and every encoder
//! below is decoded back through the table in `tests::the_assembler_agrees_with_the_table`.
//! A typo in a row's mask therefore shows as a disagreement rather than as
//! two halves of one mistake agreeing with each other.
//!
//! [`isa::TABLE`]: super::isa::TABLE

use alloc::vec::Vec;

/// A label: a position resolved when [`Asm::finish`] runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct L(usize);

#[derive(Debug, Clone, Copy)]
enum Fix {
    Bri8,
    Bri12,
    Jump,
    Call,
    Loop,
    NarrowBz,
    L32r,
}

/// The assembler.
#[derive(Debug)]
pub(super) struct Asm {
    /// The address the first byte assembles at.
    pub base: u32,
    code: Vec<u8>,
    labels: Vec<Option<u32>>,
    fixups: Vec<(usize, u32, Fix, L)>,
}

/// RRR: `op2 op1 r s t op0`.
pub(super) const fn rrr(op0: u32, op1: u32, op2: u32, r: u32, s: u32, t: u32) -> u32 {
    (op2 << 20) | (op1 << 16) | (r << 12) | (s << 8) | (t << 4) | op0
}

/// RRI8: `imm8 r s t op0`.
pub(super) const fn rri8(op0: u32, r: u32, s: u32, t: u32, imm8: u32) -> u32 {
    ((imm8 & 0xff) << 16) | (r << 12) | (s << 8) | (t << 4) | op0
}

/// RRRN: `r s t op0`.
pub(super) const fn rrrn(op0: u32, r: u32, s: u32, t: u32) -> u32 {
    (r << 12) | (s << 8) | (t << 4) | op0
}

/// RSR: `op2 op1 sr t op0`.
pub(super) const fn rsr(op1: u32, op2: u32, sr: u32, t: u32) -> u32 {
    (op2 << 20) | (op1 << 16) | (sr << 8) | (t << 4)
}

impl Asm {
    pub(super) fn new(base: u32) -> Asm {
        Asm {
            base,
            code: Vec::new(),
            labels: Vec::new(),
            fixups: Vec::new(),
        }
    }

    /// The address the next instruction assembles at.
    pub(super) fn here(&self) -> u32 {
        self.base + self.code.len() as u32
    }

    /// A fresh, unbound label.
    pub(super) fn label(&mut self) -> L {
        self.labels.push(None);
        L(self.labels.len() - 1)
    }

    /// Bind `l` here.
    pub(super) fn bind(&mut self, l: L) {
        self.labels[l.0] = Some(self.here());
    }

    /// A label bound here.
    pub(super) fn mark(&mut self) -> L {
        let l = self.label();
        self.bind(l);
        l
    }

    /// Pad with `NOP.N`/zero bytes until `here() % align == phase`.
    pub(super) fn align(&mut self, align: u32, phase: u32) {
        while self.here() % align != phase {
            self.code.push(0);
        }
    }

    /// Emit raw bytes.
    pub(super) fn bytes(&mut self, b: &[u8]) {
        self.code.extend_from_slice(b);
    }

    /// Emit a 32-bit little-endian data word.
    pub(super) fn word(&mut self, v: u32) {
        self.code.extend_from_slice(&v.to_le_bytes());
    }

    pub(super) fn w3(&mut self, w: u32) {
        self.code.extend_from_slice(&w.to_le_bytes()[..3]);
    }

    pub(super) fn w2(&mut self, w: u32) {
        self.code.extend_from_slice(&w.to_le_bytes()[..2]);
    }

    fn fix3(&mut self, w: u32, kind: Fix, l: L) {
        let at = self.code.len();
        let pc = self.here();
        self.w3(w);
        self.fixups.push((at, pc, kind, l));
    }

    /// Resolve every label and return the bytes.
    pub(super) fn finish(mut self) -> Vec<u8> {
        for &(at, pc, kind, l) in &self.fixups {
            let target = self.labels[l.0].expect("unbound label");
            let mut w = u32::from_le_bytes([
                self.code[at],
                self.code[at + 1],
                if matches!(kind, Fix::NarrowBz) {
                    0
                } else {
                    self.code[at + 2]
                },
                0,
            ]);
            let d = target.wrapping_sub(pc.wrapping_add(4)) as i32;
            match kind {
                Fix::Bri8 => {
                    assert!((-128..128).contains(&d), "branch out of range");
                    w |= ((d as u32) & 0xff) << 16;
                }
                Fix::Bri12 => {
                    assert!((-2048..2048).contains(&d), "branch out of range");
                    w |= ((d as u32) & 0xfff) << 12;
                }
                Fix::Jump => {
                    w |= ((d as u32) & 0x3_ffff) << 6;
                }
                Fix::Call => {
                    assert_eq!(target & 3, 0, "a call target must be word-aligned");
                    let off = (target.wrapping_sub((pc & !3) + 4) as i32) >> 2;
                    w |= ((off as u32) & 0x3_ffff) << 6;
                }
                Fix::Loop => {
                    assert!((0..256).contains(&d), "loop end out of range");
                    w |= (d as u32) << 16;
                }
                Fix::NarrowBz => {
                    assert!((0..64).contains(&d), "narrow branch out of range");
                    let d = d as u32;
                    w |= ((d & 15) << 12) | ((d >> 4) << 4);
                }
                Fix::L32r => {
                    let base = pc.wrapping_add(3) & !3;
                    assert_eq!(target & 3, 0, "a literal must be word-aligned");
                    let off = (target.wrapping_sub(base) as i32) >> 2;
                    assert!((-65536..0).contains(&off), "literal out of range");
                    w |= ((off as u32) & 0xffff) << 8;
                }
            }
            let b = w.to_le_bytes();
            let n = if matches!(kind, Fix::NarrowBz) { 2 } else { 3 };
            self.code[at..at + n].copy_from_slice(&b[..n]);
        }
        self.code
    }

    // -- the RRR ALU ---------------------------------------------------------
    pub(super) fn and(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 0, 1, r, s, t));
    }
    pub(super) fn or(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 0, 2, r, s, t));
    }
    pub(super) fn xor(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 0, 3, r, s, t));
    }
    pub(super) fn mov(&mut self, t: u32, s: u32) {
        self.or(t, s, s);
    }
    pub(super) fn add(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 0, 8, r, s, t));
    }
    pub(super) fn addx(&mut self, n: u32, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 0, 8 + n, r, s, t));
    }
    pub(super) fn sub(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 0, 12, r, s, t));
    }
    pub(super) fn subx(&mut self, n: u32, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 0, 12 + n, r, s, t));
    }
    pub(super) fn neg(&mut self, r: u32, t: u32) {
        self.w3(rrr(0, 0, 6, r, 0, t));
    }
    pub(super) fn abs(&mut self, r: u32, t: u32) {
        self.w3(rrr(0, 0, 6, r, 1, t));
    }
    pub(super) fn addi(&mut self, t: u32, s: u32, imm: i32) {
        self.w3(rri8(2, 12, s, t, imm as u32));
    }
    pub(super) fn addmi(&mut self, t: u32, s: u32, imm: i32) {
        self.w3(rri8(2, 13, s, t, (imm >> 8) as u32));
    }
    pub(super) fn movi(&mut self, t: u32, imm: i32) {
        let imm = imm as u32 & 0xfff;
        self.w3(rri8(2, 10, imm >> 8, t, imm & 0xff));
    }
    pub(super) fn moveqz(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 3, 8, r, s, t));
    }
    pub(super) fn movnez(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 3, 9, r, s, t));
    }
    pub(super) fn movltz(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 3, 10, r, s, t));
    }
    pub(super) fn movgez(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 3, 11, r, s, t));
    }
    pub(super) fn min(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 3, 4, r, s, t));
    }
    pub(super) fn max(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 3, 5, r, s, t));
    }
    pub(super) fn minu(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 3, 6, r, s, t));
    }
    pub(super) fn maxu(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 3, 7, r, s, t));
    }
    pub(super) fn sext(&mut self, r: u32, s: u32, bit: u32) {
        self.w3(rrr(0, 3, 2, r, s, bit - 7));
    }
    pub(super) fn clamps(&mut self, r: u32, s: u32, bit: u32) {
        self.w3(rrr(0, 3, 3, r, s, bit - 7));
    }
    pub(super) fn nsa(&mut self, t: u32, s: u32) {
        self.w3(rrr(0, 0, 4, 14, s, t));
    }
    pub(super) fn nsau(&mut self, t: u32, s: u32) {
        self.w3(rrr(0, 0, 4, 15, s, t));
    }
    pub(super) fn extui(&mut self, r: u32, t: u32, shift: u32, bits: u32) {
        self.w3(rrr(0, 4 | (shift >> 4), bits - 1, r, shift & 15, t));
    }

    // -- shifts --------------------------------------------------------------
    pub(super) fn slli(&mut self, r: u32, s: u32, sa: u32) {
        let f = 32 - sa;
        self.w3(rrr(0, 1, f >> 4, r, s, f & 15));
    }
    pub(super) fn srai(&mut self, r: u32, t: u32, sa: u32) {
        self.w3(rrr(0, 1, 2 | (sa >> 4), r, sa & 15, t));
    }
    pub(super) fn srli(&mut self, r: u32, t: u32, sa: u32) {
        self.w3(rrr(0, 1, 4, r, sa, t));
    }
    pub(super) fn src(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 1, 8, r, s, t));
    }
    pub(super) fn srl(&mut self, r: u32, t: u32) {
        self.w3(rrr(0, 1, 9, r, 0, t));
    }
    pub(super) fn sll(&mut self, r: u32, s: u32) {
        self.w3(rrr(0, 1, 10, r, s, 0));
    }
    pub(super) fn sra(&mut self, r: u32, t: u32) {
        self.w3(rrr(0, 1, 11, r, 0, t));
    }
    pub(super) fn ssr(&mut self, s: u32) {
        self.w3(rrr(0, 0, 4, 0, s, 0));
    }
    pub(super) fn ssl(&mut self, s: u32) {
        self.w3(rrr(0, 0, 4, 1, s, 0));
    }
    pub(super) fn ssa8l(&mut self, s: u32) {
        self.w3(rrr(0, 0, 4, 2, s, 0));
    }
    pub(super) fn ssa8b(&mut self, s: u32) {
        self.w3(rrr(0, 0, 4, 3, s, 0));
    }
    pub(super) fn ssai(&mut self, sa: u32) {
        self.w3(rrr(0, 0, 4, 4, sa & 15, sa >> 4));
    }

    // -- multiply and divide -------------------------------------------------
    pub(super) fn mul16u(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 1, 12, r, s, t));
    }
    pub(super) fn mul16s(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 1, 13, r, s, t));
    }
    pub(super) fn mull(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 2, 8, r, s, t));
    }
    pub(super) fn muluh(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 2, 10, r, s, t));
    }
    pub(super) fn mulsh(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 2, 11, r, s, t));
    }
    pub(super) fn quou(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 2, 12, r, s, t));
    }
    pub(super) fn quos(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 2, 13, r, s, t));
    }
    pub(super) fn remu(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 2, 14, r, s, t));
    }
    pub(super) fn rems(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 2, 15, r, s, t));
    }

    // -- special and user registers -----------------------------------------
    pub(super) fn rsr(&mut self, t: u32, sr: u32) {
        self.w3(rsr(3, 0, sr, t));
    }
    pub(super) fn wsr(&mut self, t: u32, sr: u32) {
        self.w3(rsr(3, 1, sr, t));
    }
    pub(super) fn xsr(&mut self, t: u32, sr: u32) {
        self.w3(rsr(1, 6, sr, t));
    }
    pub(super) fn rur(&mut self, r: u32, ur: u32) {
        self.w3(rrr(0, 3, 14, r, ur >> 4, ur & 15));
    }
    pub(super) fn wur(&mut self, t: u32, ur: u32) {
        self.w3(rsr(3, 15, ur, t));
    }
    pub(super) fn rsil(&mut self, t: u32, level: u32) {
        self.w3(rrr(0, 0, 0, 6, level, t));
    }
    pub(super) fn waiti(&mut self, level: u32) {
        self.w3(rrr(0, 0, 0, 7, level, 0));
    }

    // -- control -------------------------------------------------------------
    pub(super) fn nop(&mut self) {
        self.w3(0x0020f0);
    }
    pub(super) fn ill(&mut self) {
        self.w3(0);
    }
    pub(super) fn isync(&mut self) {
        self.w3(0x002000);
    }
    pub(super) fn memw(&mut self) {
        self.w3(0x0020c0);
    }
    pub(super) fn ret(&mut self) {
        self.w3(0x000080);
    }
    pub(super) fn retw(&mut self) {
        self.w3(0x000090);
    }
    pub(super) fn rfe(&mut self) {
        self.w3(0x003000);
    }
    pub(super) fn rfde(&mut self) {
        self.w3(0x003200);
    }
    pub(super) fn rfwo(&mut self) {
        self.w3(0x003400);
    }
    pub(super) fn rfwu(&mut self) {
        self.w3(0x003500);
    }
    pub(super) fn rfi(&mut self, level: u32) {
        self.w3(rrr(0, 0, 0, 3, level, 1));
    }
    pub(super) fn syscall(&mut self) {
        self.w3(0x005000);
    }
    pub(super) fn brk(&mut self, s: u32, t: u32) {
        self.w3(rrr(0, 0, 0, 4, s, t));
    }
    pub(super) fn jx(&mut self, s: u32) {
        self.w3(rrr(0, 0, 0, 0, s, 0xa));
    }
    pub(super) fn callx(&mut self, n: u32, s: u32) {
        self.w3(rrr(0, 0, 0, 0, s, 0xc | n));
    }
    pub(super) fn movsp(&mut self, t: u32, s: u32) {
        self.w3(rrr(0, 0, 0, 1, s, t));
    }
    pub(super) fn rotw(&mut self, n: i32) {
        self.w3(rrr(0, 0, 4, 8, 0, (n as u32) & 15));
    }
    pub(super) fn entry(&mut self, s: u32, frame: u32) {
        self.w3(((frame >> 3) << 12) | (s << 8) | 0x36);
    }
    pub(super) fn j(&mut self, l: L) {
        self.fix3(0x06, Fix::Jump, l);
    }
    pub(super) fn call(&mut self, n: u32, l: L) {
        self.fix3((n << 4) | 0x05, Fix::Call, l);
    }
    pub(super) fn l32r(&mut self, t: u32, l: L) {
        self.fix3((t << 4) | 0x01, Fix::L32r, l);
    }

    // -- branches ------------------------------------------------------------
    /// The `B` group: `r` selects the condition (Table 7-238).
    pub(super) fn b(&mut self, cond: u32, s: u32, t: u32, l: L) {
        self.fix3((cond << 12) | (s << 8) | (t << 4) | 7, Fix::Bri8, l);
    }
    pub(super) fn beq(&mut self, s: u32, t: u32, l: L) {
        self.b(1, s, t, l);
    }
    pub(super) fn bne(&mut self, s: u32, t: u32, l: L) {
        self.b(9, s, t, l);
    }
    pub(super) fn bltu(&mut self, s: u32, t: u32, l: L) {
        self.b(3, s, t, l);
    }
    pub(super) fn bgeu(&mut self, s: u32, t: u32, l: L) {
        self.b(11, s, t, l);
    }
    pub(super) fn bbci(&mut self, s: u32, bit: u32, l: L) {
        self.b(6 | (bit >> 4), s, bit & 15, l);
    }
    pub(super) fn bbsi(&mut self, s: u32, bit: u32, l: L) {
        self.b(14 | (bit >> 4), s, bit & 15, l);
    }
    /// BZ: `m` 0 BEQZ, 1 BNEZ, 2 BLTZ, 3 BGEZ.
    pub(super) fn bz(&mut self, m: u32, s: u32, l: L) {
        self.fix3((s << 8) | (m << 6) | (1 << 4) | 6, Fix::Bri12, l);
    }
    pub(super) fn beqz(&mut self, s: u32, l: L) {
        self.bz(0, s, l);
    }
    pub(super) fn bnez(&mut self, s: u32, l: L) {
        self.bz(1, s, l);
    }
    /// BI0: `m` 0 BEQI, 1 BNEI, 2 BLTI, 3 BGEI; `idx` indexes `B4CONST`.
    pub(super) fn bi0(&mut self, m: u32, s: u32, idx: u32, l: L) {
        self.fix3(
            (idx << 12) | (s << 8) | (m << 6) | (2 << 4) | 6,
            Fix::Bri8,
            l,
        );
    }
    /// BI1: `m` 2 BLTUI, 3 BGEUI.
    pub(super) fn bi1(&mut self, m: u32, s: u32, idx: u32, l: L) {
        self.fix3(
            (idx << 12) | (s << 8) | (m << 6) | (3 << 4) | 6,
            Fix::Bri8,
            l,
        );
    }
    /// B1 with `r` = 1: BT.
    pub(super) fn bt(&mut self, bs: u32, l: L) {
        self.fix3(
            (1 << 12) | (bs << 8) | (1 << 6) | (3 << 4) | 6,
            Fix::Bri8,
            l,
        );
    }
    /// LOOP (`kind` 8), LOOPNEZ (9), LOOPGTZ (10) to `end`.
    pub(super) fn lp(&mut self, kind: u32, s: u32, end: L) {
        self.fix3(
            (kind << 12) | (s << 8) | (1 << 6) | (3 << 4) | 6,
            Fix::Loop,
            end,
        );
    }

    // -- loads and stores ----------------------------------------------------
    pub(super) fn l8ui(&mut self, t: u32, s: u32, off: u32) {
        self.w3(rri8(2, 0, s, t, off));
    }
    pub(super) fn l16ui(&mut self, t: u32, s: u32, off: u32) {
        self.w3(rri8(2, 1, s, t, off >> 1));
    }
    pub(super) fn l16si(&mut self, t: u32, s: u32, off: u32) {
        self.w3(rri8(2, 9, s, t, off >> 1));
    }
    pub(super) fn l32i(&mut self, t: u32, s: u32, off: u32) {
        self.w3(rri8(2, 2, s, t, off >> 2));
    }
    pub(super) fn s8i(&mut self, t: u32, s: u32, off: u32) {
        self.w3(rri8(2, 4, s, t, off));
    }
    pub(super) fn s16i(&mut self, t: u32, s: u32, off: u32) {
        self.w3(rri8(2, 5, s, t, off >> 1));
    }
    pub(super) fn s32i(&mut self, t: u32, s: u32, off: u32) {
        self.w3(rri8(2, 6, s, t, off >> 2));
    }
    pub(super) fn l32ai(&mut self, t: u32, s: u32, off: u32) {
        self.w3(rri8(2, 11, s, t, off >> 2));
    }
    pub(super) fn s32ri(&mut self, t: u32, s: u32, off: u32) {
        self.w3(rri8(2, 15, s, t, off >> 2));
    }
    pub(super) fn s32c1i(&mut self, t: u32, s: u32, off: u32) {
        self.w3(rri8(2, 14, s, t, off >> 2));
    }
    pub(super) fn l32e(&mut self, t: u32, s: u32, off: i32) {
        self.w3(rrr(0, 9, 0, ((off + 64) >> 2) as u32, s, t));
    }
    pub(super) fn s32e(&mut self, t: u32, s: u32, off: i32) {
        self.w3(rrr(0, 9, 4, ((off + 64) >> 2) as u32, s, t));
    }

    // -- the narrow instructions --------------------------------------------
    pub(super) fn l32i_n(&mut self, t: u32, s: u32, off: u32) {
        self.w2(rrrn(8, off >> 2, s, t));
    }
    pub(super) fn s32i_n(&mut self, t: u32, s: u32, off: u32) {
        self.w2(rrrn(9, off >> 2, s, t));
    }
    pub(super) fn add_n(&mut self, r: u32, s: u32, t: u32) {
        self.w2(rrrn(10, r, s, t));
    }
    pub(super) fn addi_n(&mut self, r: u32, s: u32, imm: i32) {
        let t = if imm == -1 { 0 } else { imm as u32 };
        self.w2(rrrn(11, r, s, t));
    }
    pub(super) fn movi_n(&mut self, s: u32, imm: i32) {
        let v = (imm as u32) & 0x7f;
        self.w2(rrrn(12, v & 15, s, v >> 4));
    }
    pub(super) fn mov_n(&mut self, t: u32, s: u32) {
        self.w2(rrrn(13, 0, s, t));
    }
    pub(super) fn ret_n(&mut self) {
        self.w2(0xf00d);
    }
    pub(super) fn retw_n(&mut self) {
        self.w2(0xf01d);
    }
    pub(super) fn nop_n(&mut self) {
        self.w2(0xf03d);
    }
    pub(super) fn break_n(&mut self, s: u32) {
        self.w2(rrrn(13, 15, s, 2));
    }
    pub(super) fn beqz_n(&mut self, s: u32, l: L) {
        let at = self.code.len();
        let pc = self.here();
        self.w2(rrrn(12, 0, s, 8));
        self.fixups.push((at, pc, Fix::NarrowBz, l));
    }
    pub(super) fn bnez_n(&mut self, s: u32, l: L) {
        let at = self.code.len();
        let pc = self.here();
        self.w2(rrrn(12, 0, s, 12));
        self.fixups.push((at, pc, Fix::NarrowBz, l));
    }

    // -- booleans -------------------------------------------------------------
    pub(super) fn andb(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 2, 0, r, s, t));
    }
    pub(super) fn orbc(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 2, 3, r, s, t));
    }
    pub(super) fn xorb(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 2, 4, r, s, t));
    }
    pub(super) fn any4(&mut self, t: u32, s: u32) {
        self.w3(rrr(0, 0, 0, 8, s, t));
    }
    pub(super) fn all4(&mut self, t: u32, s: u32) {
        self.w3(rrr(0, 0, 0, 9, s, t));
    }
    pub(super) fn movt(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 3, 13, r, s, t));
    }
    pub(super) fn movf(&mut self, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 3, 12, r, s, t));
    }

    // -- region protection --------------------------------------------------
    pub(super) fn wdtlb(&mut self, t: u32, s: u32) {
        self.w3(rrr(0, 0, 5, 14, s, t));
    }
    pub(super) fn witlb(&mut self, t: u32, s: u32) {
        self.w3(rrr(0, 0, 5, 6, s, t));
    }
    pub(super) fn rdtlb1(&mut self, t: u32, s: u32) {
        self.w3(rrr(0, 0, 5, 15, s, t));
    }

    // -- MAC16 (op0 = 4) ------------------------------------------------------
    /// A MAC16 multiply: `op2` the family, `kind` 0 UMUL/1 MUL/2 MULA/3 MULS,
    /// `qq` the halves (0 LL, 1 HL, 2 LH, 3 HH).
    pub(super) fn mac(&mut self, op2: u32, kind: u32, qq: u32, r: u32, s: u32, t: u32) {
        self.w3(rrr(4, (kind << 2) | qq, op2, r, s, t));
    }
    pub(super) fn ldinc(&mut self, w: u32, s: u32) {
        self.w3(rrr(4, 0, 8, w, s, 0));
    }
    pub(super) fn lddec(&mut self, w: u32, s: u32) {
        self.w3(rrr(4, 0, 9, w, s, 0));
    }

    // -- floating point -------------------------------------------------------
    pub(super) fn fp0(&mut self, op2: u32, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 10, op2, r, s, t));
    }
    pub(super) fn fp1op(&mut self, t: u32, r: u32, s: u32) {
        self.w3(rrr(0, 10, 15, r, s, t));
    }
    pub(super) fn fp1(&mut self, op2: u32, r: u32, s: u32, t: u32) {
        self.w3(rrr(0, 11, op2, r, s, t));
    }
    pub(super) fn wfr(&mut self, fr: u32, s: u32) {
        self.fp1op(5, fr, s);
    }
    pub(super) fn rfr(&mut self, r: u32, fs: u32) {
        self.fp1op(4, r, fs);
    }
    pub(super) fn lsi(&mut self, ft: u32, s: u32, off: u32) {
        self.w3(rri8(3, 0, s, ft, off >> 2));
    }
    pub(super) fn ssi(&mut self, ft: u32, s: u32, off: u32) {
        self.w3(rri8(3, 4, s, ft, off >> 2));
    }
    pub(super) fn lsip(&mut self, ft: u32, s: u32, off: u32) {
        self.w3(rri8(3, 8, s, ft, off >> 2));
    }
    pub(super) fn ssip(&mut self, ft: u32, s: u32, off: u32) {
        self.w3(rri8(3, 12, s, ft, off >> 2));
    }
}

// ---------------------------------------------------------------------------
// A test board: two RAMs and the ESP32's vector layout
// ---------------------------------------------------------------------------

use alloc::sync::Arc;

use crate::core::space::{AddressSpace, RamStore, Region};

use super::{Config, Cpu};

/// Instruction RAM, where `VECBASE` and the reset vector point.
pub(super) const IRAM: u32 = 0x4000_0000;
/// Data RAM.
pub(super) const DRAM: u32 = 0x3ffe_0000;
/// Where the test programs put their stack.
pub(super) const STACK: u32 = 0x3fff_f000;
/// Where self-checking programs report: a word they write 1 (pass) or a
/// failure number to.
pub(super) const RESULT: u32 = 0x3fff_fff0;

// The scratch addresses really are inside the data RAM.
const _: () = assert!(RESULT > DRAM && RESULT < DRAM + 0x2_0000);
const _: () = assert!(STACK > DRAM && STACK < DRAM + 0x2_0000);

/// A processor on two RAMs.
pub(super) struct Rig {
    pub cpu: Cpu,
    pub iram: Arc<RamStore>,
    pub dram: Arc<RamStore>,
}

impl Rig {
    pub(super) fn new(cfg: Config) -> Rig {
        let iram = Arc::new(RamStore::new(0x2_0000));
        let dram = Arc::new(RamStore::new(0x2_0000));
        let space = AddressSpace::new("mem", 32);
        space
            .topology()
            .map(Region::ram("iram", Arc::clone(&iram)), u64::from(IRAM))
            .unwrap();
        space
            .topology()
            .map(Region::ram("dram", Arc::clone(&dram)), u64::from(DRAM))
            .unwrap();
        let cpu = Cpu::new(cfg);
        cpu.attach_space(Arc::new(space));
        Rig { cpu, iram, dram }
    }

    pub(super) fn esp32() -> Rig {
        Rig::new(Config::ESP32)
    }

    fn store(&self, addr: u32) -> (&RamStore, u64) {
        if addr >= IRAM {
            (&self.iram, u64::from(addr - IRAM))
        } else {
            (&self.dram, u64::from(addr - DRAM))
        }
    }

    pub(super) fn load(&self, addr: u32, bytes: &[u8]) {
        let (ram, off) = self.store(addr);
        ram.write_at(off, bytes).unwrap();
    }

    pub(super) fn r32(&self, addr: u32) -> u32 {
        let (ram, off) = self.store(addr);
        let mut b = [0u8; 4];
        ram.read_at(off, &mut b).unwrap();
        u32::from_le_bytes(b)
    }

    pub(super) fn w32(&self, addr: u32, v: u32) {
        self.load(addr, &v.to_le_bytes());
    }

    /// Assemble at `addr` and load it.
    pub(super) fn asm_at(&self, addr: u32, f: impl FnOnce(&mut Asm)) {
        let mut a = Asm::new(addr);
        f(&mut a);
        let code = a.finish();
        self.load(addr, &code);
    }

    /// Assemble the program at the reset vector.
    pub(super) fn program(&self, f: impl FnOnce(&mut Asm)) {
        self.asm_at(self.cpu.config().reset_vector, f);
    }

    pub(super) fn steps(&self, n: usize) {
        for _ in 0..n {
            self.cpu.step();
        }
    }

    /// `PS` as an operating system runs: user vector mode, windows on,
    /// interrupts at level 0, `EXCM` clear.
    pub(super) fn normal_ps(&self) {
        assert!(self.cpu.set_sr(230, super::ps::WOE | super::ps::UM));
    }

    /// Install the window-exception handlers of *ISA Reference Manual*
    /// §4.7.1.6 at their `VECBASE` offsets.
    pub(super) fn window_vectors(&self) {
        let v = self.cpu.config().vectors;
        let base = v.vecbase_reset;
        self.asm_at(base + v.overflow[0], |a| {
            a.s32e(0, 5, -16);
            a.s32e(1, 5, -12);
            a.s32e(2, 5, -8);
            a.s32e(3, 5, -4);
            a.rfwo();
        });
        self.asm_at(base + v.underflow[0], |a| {
            a.l32e(0, 5, -16);
            a.l32e(1, 5, -12);
            a.l32e(2, 5, -8);
            a.l32e(3, 5, -4);
            a.rfwu();
        });
        self.asm_at(base + v.overflow[1], |a| {
            a.s32e(0, 9, -16);
            a.l32e(0, 1, -12);
            a.s32e(1, 9, -12);
            a.s32e(2, 9, -8);
            a.s32e(3, 9, -4);
            a.s32e(4, 0, -32);
            a.s32e(5, 0, -28);
            a.s32e(6, 0, -24);
            a.s32e(7, 0, -20);
            a.rfwo();
        });
        self.asm_at(base + v.underflow[1], |a| {
            a.l32e(0, 9, -16);
            a.l32e(1, 9, -12);
            a.l32e(2, 9, -8);
            a.l32e(7, 1, -12);
            a.l32e(3, 9, -4);
            a.l32e(4, 7, -32);
            a.l32e(5, 7, -28);
            a.l32e(6, 7, -24);
            a.l32e(7, 7, -20);
            a.rfwu();
        });
        self.asm_at(base + v.overflow[2], |a| {
            a.s32e(0, 13, -16);
            a.l32e(0, 1, -12);
            a.s32e(1, 13, -12);
            a.s32e(2, 13, -8);
            a.s32e(3, 13, -4);
            for (i, off) in (4..12).zip((-48..=-20).step_by(4)) {
                a.s32e(i, 0, off);
            }
            a.rfwo();
        });
        self.asm_at(base + v.underflow[2], |a| {
            a.l32e(0, 13, -16);
            a.l32e(1, 13, -12);
            a.l32e(2, 13, -8);
            a.l32e(11, 1, -12);
            a.l32e(3, 13, -4);
            for (i, off) in (4..11).zip((-48..=-24).step_by(4)) {
                a.l32e(i, 11, off);
            }
            a.l32e(11, 11, -20);
            a.rfwu();
        });
    }

    /// Put `L: j L` at every general and interrupt vector, so a test can
    /// see which one was taken by where the processor parks.
    pub(super) fn parking_vectors(&self) {
        let v = self.cpu.config().vectors;
        let base = v.vecbase_reset;
        let mut spots = alloc::vec![v.kernel, v.user, v.double];
        spots.extend_from_slice(&v.level[2..]);
        for off in spots {
            self.asm_at(base + off, |a| {
                let l = a.mark();
                a.j(l);
            });
        }
    }
}
