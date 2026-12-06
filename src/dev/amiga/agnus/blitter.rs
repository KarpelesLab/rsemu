//! The blitter: four DMA channels, a function generator, area fill and line
//! drawing.
//!
//! # Sources
//!
//! *Amiga Hardware Reference Manual*, 3rd edition: chapter 6 ("Blitter
//! Hardware") throughout, Appendix A's `BLTCON0`/`BLTCON1`, `BLTSIZE`,
//! `BLTxPT`, `BLTxMOD`, `BLTxDAT` and `BLTAFWM`/`BLTALWM` entries, and
//! Appendix C, *Big Blits* and *Other ECS Modifications*.
//!
//! # Area mode, word by word
//!
//! Chapter 6's *Blitter Key Points*: "The order of operations in the blitter
//! is masking, shifting, logical combination of sources, area fill, and zero
//! flag setting." For each word of each row:
//!
//! 1. Each **enabled** source is fetched and its pointer moves by two bytes —
//!    up in ascending mode, down in descending (`BLTCON1` `DESC`). A disabled
//!    source contributes the constant in its data register.
//! 2. **A** is ANDed with `BLTAFWM` on the first word of the row and `BLTALWM`
//!    on the last, both when the row is one word wide. In descending mode "the
//!    first word mask masks the last word in a row (which is still the first
//!    word fetched)".
//! 3. **A and B are shifted** by `ASH` (`BLTCON0` 15–12) and `BSH` (`BLTCON1`
//!    15–12): right in ascending mode, left in descending, with the bits
//!    shifted out of the previous word shifted in — "for the first word of the
//!    blit, zeros are shifted in; for each subsequent word of the same blit, the
//!    data shifted out from the previous word is shifted in", across rows too.
//! 4. The **minterm** byte (`BLTCON0` 7–0) selects which of the eight
//!    combinations of A, B and C produce a one (table 6-1's truth table:
//!    bit 0 is A̅B̅C̅, bit 7 is ABC).
//! 5. **Fill**, if `IFE` or `EFE` is set: "The blitter uses the fill carry-in
//!    bit as the starting fill state beginning at the rightmost edge of each
//!    line. For each '1' bit in the source area, the blitter flips the fill
//!    state." Inclusive fill keeps the line bits; exclusive fill outputs the
//!    fill state alone. The manual's worked patterns (`00100100-00011000` and
//!    its three fills) are this module's tests.
//! 6. **Zero detect** sees the result, "even if those destination bits are not
//!    written due to the D DMA channel being disabled".
//! 7. **D** is written if enabled, one word late: "the first two sets of
//!    sources are fetched before the first destination is written" (chapter 6,
//!    *Pipeline Register*).
//!
//! At the end of each row every enabled channel's modulo is added to its
//! pointer (subtracted in descending mode) — "the signed 16-bit modulo value
//! for that DMA channel is added to the address pointer" — and the fill state
//! goes back to `FCI`.
//!
//! # Line mode
//!
//! The manual gives the registers' meanings and the octant table but not the
//! stepping inside the chip, so the stepping below is the Bresenham walk those
//! registers are **set up for**, and the parts that are inference are marked:
//!
//! * `BLTAPTL` is the accumulator, preloaded with 4·dy − 2·dx, and `SIGN`
//!   (`BLTCON1` bit 6) its sign. Each pixel: if `SIGN` is clear the minor axis
//!   steps and `BLTAMOD` (4·(dy − dx)) is added; otherwise `BLTBMOD` (4·dy)
//!   is added. The major axis always steps. `SIGN` then follows the
//!   accumulator.
//! * The octant bits, from table 6-3 and the octant figure: **`SUD`** set
//!   means the major axis is horizontal ("sometimes up or down"), **`SUL`**
//!   set means the minor step goes up or left, **`AUL`** set means the major
//!   step does.
//! * The pixel is `BLTADAT` shifted right by `ASH` — the manual has `BLTADAT`
//!   preloaded with `$8000` and `ASH` holding the x coordinate within the word.
//!   A horizontal step moves `ASH`, carrying into the C and D pointers by a
//!   word; a vertical step adds or subtracts `BLTCMOD` — from **both** the C
//!   and D pointers. **Evidence, not the manual:** Appendix A has software
//!   preload both modulos alike, and Kickstart's own line routine loads only
//!   `BLTCMOD`; see `step_vertical`.
//! * The texture bit is bit `BSH` of `BLTBDAT`, fed to the function generator
//!   as a whole word of that bit. **Inference:** `BSH` then counts down, wrapping
//!   from 0 to 15, so successive pixels take successive less significant bits.
//! * `SING` (`ONEDOT`) draws "only a single bit per horizontal line".
//!   **Inference:** the first pixel of each row is the one drawn.
//! * **Inference:** line mode has no pipeline delay; each pixel reads C and
//!   writes D at once.
//!
//! When the line is finished `ASH`, `BSH`, `SIGN`, the accumulator and the C
//! and D pointers are left where the walk ended, as the pointer entries say
//! pointers are after any blit.
//!
//! # Timing
//!
//! Chapter 6, *Blitter Speed*: "The minimum blitter cycle is four ticks; the
//! maximum is eight ticks. Use of the A register is always free. Use of the B
//! register always adds two ticks to the blitter cycle. Use of either C or D is
//! free, but use of both adds another two ticks ... When in line mode, each
//! pixel takes eight ticks." The ticks are the system clock, twice the colour
//! clock Agnus counts in, so a word costs 2, 3 or 4 counts and a line pixel 4.
//!
//! `BBUSY` is set by the write to `BLTSIZE` itself: "Starting with the Fat
//! Agnus the blitter busy bit has been fixed to be set as soon as you write to
//! BLTSIZE", and an A500's Agnus is a fat one.
//!
//! # Not modelled
//!
//! * **Contention.** No display, disk or audio slot is ever taken from the
//!   blitter and it never takes one from the 68000, so a blit always runs at
//!   the speed table's rate and `BLTPRI` does nothing.
//! * **Load-time shifting.** "The act of loading one of the data registers
//!   'draws' the data through the machine and shifts it", so a constant
//!   loaded before a shift change keeps the old shift. Here the shift is
//!   applied as each word is used.
//! * **`IFE` and `EFE` together.** Unspecified; exclusive wins.

/// `BLTCON0` bit 11: use source A.
pub const USEA: u16 = 1 << 11;
/// `BLTCON0` bit 10: use source B.
pub const USEB: u16 = 1 << 10;
/// `BLTCON0` bit 9: use source C.
pub const USEC: u16 = 1 << 9;
/// `BLTCON0` bit 8: use destination D.
pub const USED: u16 = 1 << 8;

/// `BLTCON1` bit 0: line mode.
pub const LINE: u16 = 1 << 0;
/// `BLTCON1` bit 1, area mode: descending.
pub const DESC: u16 = 1 << 1;
/// `BLTCON1` bit 2, area mode: fill carry input.
pub const FCI: u16 = 1 << 2;
/// `BLTCON1` bit 3, area mode: inclusive fill.
pub const IFE: u16 = 1 << 3;
/// `BLTCON1` bit 4, area mode: exclusive fill.
pub const EFE: u16 = 1 << 4;
/// `BLTCON1` bit 7: disable the D output (Appendix C).
pub const DOFF: u16 = 1 << 7;
/// `BLTCON1` bit 1, line mode: one dot per horizontal line.
pub const SING: u16 = 1 << 1;
/// `BLTCON1` bit 2, line mode: always up or left.
pub const AUL: u16 = 1 << 2;
/// `BLTCON1` bit 3, line mode: sometimes up or left.
pub const SUL: u16 = 1 << 3;
/// `BLTCON1` bit 4, line mode: sometimes up or down — the major axis is x.
pub const SUD: u16 = 1 << 4;
/// `BLTCON1` bit 6, line mode: the accumulator's sign.
pub const SIGN: u16 = 1 << 6;

/// Channel indices into the pointer, modulo and data arrays.
pub const A: usize = 0;
/// Source B.
pub const B: usize = 1;
/// Source C.
pub const C: usize = 2;
/// Destination D.
pub const D: usize = 3;

/// What the blitter reads and writes chip RAM with.
pub trait Memory {
    /// Read a word.
    fn read(&mut self, addr: u32) -> u16;
    /// Write a word.
    fn write(&mut self, addr: u32, value: u16);
}

/// The blitter's registers and the state of a blit in progress.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Blitter {
    /// `BLTCON0`.
    pub con0: u16,
    /// `BLTCON1`.
    pub con1: u16,
    /// `BLTAFWM`.
    pub afwm: u16,
    /// `BLTALWM`.
    pub alwm: u16,
    /// `BLTAPT`, `BLTBPT`, `BLTCPT`, `BLTDPT`, indexed by [`A`]…[`D`].
    pub ptr: [u32; 4],
    /// `BLTAMOD`…`BLTDMOD`.
    pub modulo: [u16; 4],
    /// `BLTADAT`, `BLTBDAT`, `BLTCDAT`; the fourth slot is the last D output
    /// (`BLTDDAT`, which nothing can read).
    pub data: [u16; 4],
    /// `BLTSIZV`'s height, for an ECS big blit.
    pub sizv: u16,

    /// `BBUSY`.
    pub busy: bool,
    /// `BZERO`: every output word so far was zero.
    pub zero: bool,
    /// Rows in this blit.
    pub height: u32,
    /// Words per row.
    pub width: u32,
    /// Rows finished.
    pub row: u32,
    /// Words of the current row finished.
    pub col: u32,
    /// The previous masked A word, for the shifter.
    pub prev_a: u16,
    /// The previous B word.
    pub prev_b: u16,
    /// The fill state.
    pub fill: bool,
    /// The D write the pipeline is holding: address and word.
    pub pending: Option<(u32, u16)>,
    /// Counts accumulated toward the next word.
    pub credit: u32,
    /// Line mode: a dot has been drawn on the current row.
    pub dotted: bool,
}

impl Default for Blitter {
    fn default() -> Blitter {
        Blitter::new()
    }
}

impl Blitter {
    /// Power-on: every register zero and nothing running.
    #[must_use]
    pub const fn new() -> Blitter {
        Blitter {
            con0: 0,
            con1: 0,
            afwm: 0,
            alwm: 0,
            ptr: [0; 4],
            modulo: [0; 4],
            data: [0; 4],
            sizv: 0,
            busy: false,
            zero: false,
            height: 0,
            width: 0,
            row: 0,
            col: 0,
            prev_a: 0,
            prev_b: 0,
            fill: false,
            pending: None,
            credit: 0,
            dotted: false,
        }
    }

    /// A write to `BLTSIZE`: "h9..h0, w5..w0", zero meaning 1024 rows or 64
    /// words (chapter 6, *Blitter counting*).
    pub fn start_bltsize(&mut self, value: u16) {
        let height = match u32::from(value >> 6) {
            0 => 1024,
            h => h,
        };
        let width = match u32::from(value & 0x3f) {
            0 => 64,
            w => w,
        };
        self.start(height, width);
    }

    /// A write to `BLTSIZH` after `BLTSIZV`: Appendix C's 15-bit height and
    /// 11-bit width.
    ///
    /// **Inference:** a zero in either field is read the way `BLTSIZE` reads
    /// one — as the largest value — because Appendix C does not say.
    pub fn start_bltsizh(&mut self, value: u16) {
        let height = match u32::from(self.sizv & 0x7fff) {
            0 => 0x8000,
            h => h,
        };
        let width = match u32::from(value & 0x07ff) {
            0 => 0x800,
            w => w,
        };
        self.start(height, width);
    }

    fn start(&mut self, height: u32, width: u32) {
        self.busy = true;
        self.zero = true;
        self.height = height;
        self.width = width;
        self.row = 0;
        self.col = 0;
        self.prev_a = 0;
        self.prev_b = 0;
        self.fill = self.con1 & FCI != 0;
        self.pending = None;
        self.credit = 0;
        self.dotted = false;
    }

    /// Whether the current blit is a line.
    #[must_use]
    pub const fn line_mode(&self) -> bool {
        self.con1 & LINE != 0
    }

    /// Colour-clock counts per word (or per pixel, in line mode).
    #[must_use]
    pub const fn cost(&self) -> u32 {
        if self.line_mode() {
            return 4;
        }
        let mut ticks = 4;
        if self.con0 & USEB != 0 {
            ticks += 2;
        }
        if self.con0 & USEC != 0 && self.con0 & USED != 0 {
            ticks += 2;
        }
        ticks / 2
    }

    /// Words (or pixels) still to do.
    #[must_use]
    pub const fn remaining(&self) -> u64 {
        if !self.busy {
            return 0;
        }
        if self.line_mode() {
            return (self.height - self.row) as u64;
        }
        (self.height - self.row) as u64 * self.width as u64 - self.col as u64
    }

    /// Counts until the blit completes, if it runs uninterrupted.
    #[must_use]
    pub const fn ticks_to_finish(&self) -> u64 {
        let remaining = self.remaining();
        if remaining == 0 {
            return 0;
        }
        // The word in progress lands when its credit reaches the cost, and on
        // the next count if it already has — `BLTCON0` and `BLTCON1` are
        // writable while a blit runs, and a rewrite that drops a source makes
        // the word cheaper than what it has already been charged. Saturating,
        // deliberately: that case is "overdue", not a wrap.
        let cost = self.cost() as u64;
        let first = match cost.saturating_sub(self.credit as u64) {
            0 => 1,
            n => n,
        };
        first + (remaining - 1) * cost
    }

    /// Spend one count. Returns `true` if this count finished the blit.
    pub fn tick(&mut self, mem: &mut impl Memory) -> bool {
        if !self.busy {
            return false;
        }
        self.credit += 1;
        if self.credit < self.cost() {
            return false;
        }
        self.credit = 0;
        if self.line_mode() {
            self.pixel(mem);
            self.row += 1;
            if self.row >= self.height {
                self.busy = false;
                return true;
            }
        } else {
            self.word(mem);
            if self.row >= self.height {
                if let Some((addr, value)) = self.pending.take() {
                    mem.write(addr, value);
                }
                self.busy = false;
                return true;
            }
        }
        false
    }

    /// Run the whole blit at once, ignoring time. For tests.
    pub fn run_to_completion(&mut self, mem: &mut impl Memory) {
        while self.busy {
            self.credit = self.cost().saturating_sub(1);
            self.tick(mem);
        }
    }

    /// One word of an area-mode blit.
    fn word(&mut self, mem: &mut impl Memory) {
        let desc = self.con1 & DESC != 0;
        let step = if desc { 2u32.wrapping_neg() } else { 2 };
        let first = self.col == 0;
        let last = self.col + 1 == self.width;

        for (channel, bit) in [(A, USEA), (B, USEB), (C, USEC)] {
            if self.con0 & bit != 0 {
                self.data[channel] = mem.read(self.ptr[channel]);
                self.ptr[channel] = self.ptr[channel].wrapping_add(step);
            }
        }
        // The pipeline: the previous word's destination lands after this
        // word's sources were fetched.
        if let Some((addr, value)) = self.pending.take() {
            mem.write(addr, value);
        }

        let mut a = self.data[A];
        if first {
            a &= self.afwm;
        }
        if last {
            a &= self.alwm;
        }
        let ash = u32::from(self.con0 >> 12);
        let bsh = u32::from(self.con1 >> 12);
        let a_out = shift(a, self.prev_a, ash, desc);
        self.prev_a = a;
        let b = self.data[B];
        let b_out = shift(b, self.prev_b, bsh, desc);
        self.prev_b = b;

        let mut d = minterm(self.con0 as u8, a_out, b_out, self.data[C]);
        if self.con1 & (IFE | EFE) != 0 {
            d = fill(d, &mut self.fill, self.con1 & EFE != 0);
        }
        if d != 0 {
            self.zero = false;
        }
        self.data[D] = d;
        if self.con0 & USED != 0 {
            if self.con1 & DOFF == 0 {
                self.pending = Some((self.ptr[D], d));
            }
            self.ptr[D] = self.ptr[D].wrapping_add(step);
        }

        self.col += 1;
        if self.col >= self.width {
            self.col = 0;
            self.row += 1;
            for (channel, bit) in [(A, USEA), (B, USEB), (C, USEC), (D, USED)] {
                if self.con0 & bit != 0 {
                    let modulo = i32::from(self.modulo[channel] as i16) as u32;
                    self.ptr[channel] = if desc {
                        self.ptr[channel].wrapping_sub(modulo)
                    } else {
                        self.ptr[channel].wrapping_add(modulo)
                    };
                }
            }
            self.fill = self.con1 & FCI != 0;
        }
    }

    /// One pixel of a line.
    fn pixel(&mut self, mem: &mut impl Memory) {
        let ash = u32::from(self.con0 >> 12);
        let bsh = u32::from(self.con1 >> 12);
        let a = self.data[A] >> ash;
        let b = if (self.data[B] >> bsh) & 1 != 0 {
            0xffff
        } else {
            0
        };
        let c = mem.read(self.ptr[C]);
        self.data[C] = c;
        if self.con1 & SING == 0 || !self.dotted {
            let d = minterm(self.con0 as u8, a, b, c);
            if d != 0 {
                self.zero = false;
            }
            self.data[D] = d;
            if self.con0 & USED != 0 && self.con1 & DOFF == 0 {
                mem.write(self.ptr[D], d);
            }
            self.dotted = true;
        }
        // The texture moves on whether or not the dot was drawn.
        let bsh = (bsh + 15) & 15;
        self.con1 = (self.con1 & 0x0fff) | ((bsh as u16) << 12);

        let x_major = self.con1 & SUD != 0;
        let sometimes_negative = self.con1 & SUL != 0;
        let always_negative = self.con1 & AUL != 0;
        let accumulator = self.ptr[A] as u16 as i16;
        let accumulator = if self.con1 & SIGN == 0 {
            // The minor axis steps.
            if x_major {
                self.step_vertical(sometimes_negative);
            } else {
                self.step_horizontal(sometimes_negative);
            }
            accumulator.wrapping_add(self.modulo[A] as i16)
        } else {
            accumulator.wrapping_add(self.modulo[B] as i16)
        };
        self.ptr[A] = (self.ptr[A] & !0xffff) | u32::from(accumulator as u16);
        if accumulator < 0 {
            self.con1 |= SIGN;
        } else {
            self.con1 &= !SIGN;
        }
        if x_major {
            self.step_horizontal(always_negative);
        } else {
            self.step_vertical(always_negative);
        }
    }

    fn step_horizontal(&mut self, left: bool) {
        let ash = self.con0 >> 12;
        let (ash, carry) = if left {
            if ash == 0 {
                (15, true)
            } else {
                (ash - 1, false)
            }
        } else if ash == 15 {
            (0, true)
        } else {
            (ash + 1, false)
        };
        self.con0 = (self.con0 & 0x0fff) | (ash << 12);
        if carry {
            let step = if left { 2u32.wrapping_neg() } else { 2 };
            self.ptr[C] = self.ptr[C].wrapping_add(step);
            self.ptr[D] = self.ptr[D].wrapping_add(step);
        }
    }

    /// A row up or down: both pointers move by **`BLTCMOD`**.
    ///
    /// Appendix A says to preload `BLTCMOD` and `BLTDMOD` alike with the
    /// plane's width, so a program that follows it cannot tell which of the
    /// two the D pointer steps by. Commodore's own graphics library can: the
    /// line-drawing path in Kickstart 3.1 (and in 1.3 and 2.04, which draw
    /// their insert-disk pictures with it) loads `BLTCMOD`, `BLTCPT` and
    /// `BLTDPT` for every line and never `BLTDMOD`, straight after an area
    /// fill that left `BLTDMOD` at `-4`. Stepping D by `BLTDMOD` walked each
    /// such line up through the allocation header in front of its work
    /// buffer, and exec's `FreeMem` then stopped the machine with
    /// `AN_MemCorrupt` (`$81000005`). On the machine those ROMs shipped for,
    /// D's rows are C's rows — which is what this does.
    fn step_vertical(&mut self, up: bool) {
        let modulo = i32::from(self.modulo[C] as i16) as u32;
        for channel in [C, D] {
            self.ptr[channel] = if up {
                self.ptr[channel].wrapping_sub(modulo)
            } else {
                self.ptr[channel].wrapping_add(modulo)
            };
        }
        self.dotted = false;
    }
}

/// The barrel shifter: `sh` bits right (ascending) or left (descending), with
/// the bits shifted out of `prev` shifted in.
#[must_use]
#[inline]
pub fn shift(cur: u16, prev: u16, sh: u32, desc: bool) -> u16 {
    if sh == 0 {
        return cur;
    }
    let (cur, prev) = (u32::from(cur), u32::from(prev));
    let out = if desc {
        (cur << sh) | (prev >> (16 - sh))
    } else {
        (cur >> sh) | (prev << (16 - sh))
    };
    out as u16
}

/// The function generator: minterm bit `n` of `lf` selects the combination of
/// A, B, C whose binary value is `n`, A most significant (table 6-1).
#[must_use]
#[inline]
pub const fn minterm(lf: u8, a: u16, b: u16, c: u16) -> u16 {
    let mut d = 0u16;
    let mut n = 0;
    while n < 8 {
        if lf & (1 << n) != 0 {
            let ta = if n & 4 != 0 { a } else { !a };
            let tb = if n & 2 != 0 { b } else { !b };
            let tc = if n & 1 != 0 { c } else { !c };
            d |= ta & tb & tc;
        }
        n += 1;
    }
    d
}

/// Area fill over one word, right to left, carrying `state` in and out.
#[must_use]
pub fn fill(word: u16, state: &mut bool, exclusive: bool) -> u16 {
    let mut out = 0u16;
    for bit in 0..16 {
        let line = (word >> bit) & 1 != 0;
        if line {
            *state = !*state;
        }
        let set = if exclusive { *state } else { line || *state };
        if set {
            out |= 1 << bit;
        }
    }
    out
}

#[cfg(test)]
mod tests;
