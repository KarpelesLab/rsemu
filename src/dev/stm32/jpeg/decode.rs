//! The baseline sequential decoder behind `st.jpeg`, written from ITU-T
//! **T.81** (09/92): the marker syntax of Annex B, the Huffman decoding
//! procedures of Annex F.2.2 (`DECODE`, `RECEIVE`, `EXTEND`, the
//! `MINCODE`/`MAXCODE`/`VALPTR` tables of F.2.2.3), the inverse DCT of A.3.3
//! and the typical Huffman tables of Annex K.3.
//!
//! It is **incremental**. The codec is fed a word at a time through its input
//! FIFO, so the bitstream arrives in pieces and an MCU may be cut anywhere.
//! A header segment is parsed only once all of it is here; an MCU is decoded
//! from a copy of the bit reader and its DC predictors, and abandoned —
//! nothing consumed — if the bytes run out part way, to be decoded again when
//! more have come. So the result is the same however the stream was cut.
//!
//! Everything here is integer arithmetic. The inverse DCT is the separable
//! form of A.3.3 with the cosines scaled by 2^13 and rounded (the table
//! below), the row pass kept to 2^5 and the column pass rounded to the
//! sample; a block decodes to the same samples on every host. The silicon's
//! own rounding is not documented, and may differ from this by one in a
//! sample.

use alloc::vec::Vec;

use crate::core::error::{Error, Result};
use crate::core::state::{Sink, Source};

/// The natural (row-major) index of each zig-zag position (T.81 Figure A.6).
pub(super) const ZIGZAG: [u8; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20,
    13, 6, 7, 14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59,
    52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
];

/// `C(u)/2 · cos((2x+1)uπ/16)` scaled by 2^13 and rounded, indexed
/// `[u][x]` — one dimension of A.3.3's inverse DCT.
const IDCT: [[i32; 8]; 8] = [
    [2896, 2896, 2896, 2896, 2896, 2896, 2896, 2896],
    [4017, 3406, 2276, 799, -799, -2276, -3406, -4017],
    [3784, 1567, -1567, -3784, -3784, -1567, 1567, 3784],
    [3406, -799, -4017, -2276, 2276, 4017, 799, -3406],
    [2896, -2896, -2896, 2896, 2896, -2896, -2896, 2896],
    [2276, -4017, 799, 3406, -3406, -799, 4017, -2276],
    [1567, -3784, 3784, -1567, -1567, 3784, -3784, 1567],
    [799, -2276, 3406, -4017, 4017, -3406, 2276, -799],
];

/// T.81 Table K.3: the luminance DC table's `BITS` and `HUFFVAL`.
pub(super) const DC_LUM_BITS: [u8; 16] = [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0];
/// T.81 Table K.4: the chrominance DC table's `BITS`.
pub(super) const DC_CHR_BITS: [u8; 16] = [0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0];
/// Both DC tables' `HUFFVAL`: the categories 0-11 in order.
pub(super) const DC_VALS: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
/// T.81 Table K.5 as K.3.3.2 lists it: the luminance AC table's `BITS`.
pub(super) const AC_LUM_BITS: [u8; 16] = [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d];
/// The luminance AC table's `HUFFVAL` (K.3.3.2).
pub(super) const AC_LUM_VALS: [u8; 162] = [
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
    0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
];
/// T.81 Table K.6: the chrominance AC table's `BITS` (K.3.3.2).
pub(super) const AC_CHR_BITS: [u8; 16] = [0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77];
/// The chrominance AC table's `HUFFVAL` (K.3.3.2).
pub(super) const AC_CHR_VALS: [u8; 162] = [
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
    0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
    0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
    0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
    0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
    0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
];

/// The most bytes not yet decoded the decoder takes in: enough for any
/// header segment the codec acts on and for the largest baseline MCU (ten
/// blocks of the longest codes, each byte of them stuffed), so that an MCU is
/// never waiting for bytes it has no room for.
pub(super) const WINDOW: usize = 8192;

/// The most blocks a baseline MCU holds (T.81 B.2.3).
pub(super) const MAX_BLOCKS: u32 = 10;

// ---------------------------------------------------------------------------
// Huffman tables (F.2.2.3)
// ---------------------------------------------------------------------------

/// One Huffman table: what `DHT` carries, and the decoding tables derived
/// from it (`MAXCODE`, `MINCODE` and `VALPTR` of Figure F.15/F.16).
#[derive(Debug, Clone)]
pub(super) struct Huffman {
    bits: [u8; 16],
    vals: Vec<u8>,
    // Derived, rebuilt from the two above: never saved.
    maxcode: [i32; 17],
    mincode: [i32; 17],
    valptr: [i32; 17],
}

impl Huffman {
    /// A table from `BITS` and `HUFFVAL`, or `None` when they do not describe
    /// one (more values than `BITS` counts, or codes that overflow 16 bits).
    pub(super) fn new(bits: &[u8; 16], vals: &[u8]) -> Option<Huffman> {
        let total: usize = bits.iter().map(|&b| usize::from(b)).sum();
        if total != vals.len() || total > 256 {
            return None;
        }
        // C.2: the code sizes and codes in order; F.2.2.3: the decode tables.
        let mut maxcode = [-1i32; 17];
        let mut mincode = [0i32; 17];
        let mut valptr = [0i32; 17];
        let mut code = 0i32;
        let mut k = 0i32;
        for len in 1..=16 {
            let n = i32::from(bits[len - 1]);
            if n > 0 {
                valptr[len] = k;
                mincode[len] = code;
                code += n;
                k += n;
                maxcode[len] = code - 1;
                if code > (1 << len) {
                    return None;
                }
            }
            code <<= 1;
        }
        Some(Huffman {
            bits: *bits,
            vals: vals.to_vec(),
            maxcode,
            mincode,
            valptr,
        })
    }

    /// Annex K's table for DC (`ac` false) or AC, luminance (`chroma` false)
    /// or chrominance.
    pub(super) fn typical(ac: bool, chroma: bool) -> Huffman {
        let made = match (ac, chroma) {
            (false, false) => Huffman::new(&DC_LUM_BITS, &DC_VALS),
            (false, true) => Huffman::new(&DC_CHR_BITS, &DC_VALS),
            (true, false) => Huffman::new(&AC_LUM_BITS, &AC_LUM_VALS),
            (true, true) => Huffman::new(&AC_CHR_BITS, &AC_CHR_VALS),
        };
        made.expect("Annex K's tables are tables")
    }

    /// F.2.2.3 `DECODE`: one value. A code longer than sixteen bits is a
    /// corrupt stream, and decodes as zero.
    fn decode(&self, r: &mut Bits, buf: &[u8]) -> Option<u8> {
        let mut code = r.bit(buf)? as i32;
        let mut len = 1;
        while code > self.maxcode[len] {
            len += 1;
            if len > 16 {
                return Some(0);
            }
            code = (code << 1) | r.bit(buf)? as i32;
        }
        let at = self.valptr[len] + code - self.mincode[len];
        Some(self.vals.get(at as usize).copied().unwrap_or(0))
    }

    fn save(&self, w: &mut impl Sink) -> Result<()> {
        w.write_all(&self.bits)?;
        w.write_bytes(&self.vals)
    }

    fn load<'a>(r: &mut impl Source<'a>) -> Result<Huffman> {
        let mut bits = [0u8; 16];
        bits.copy_from_slice(r.take(16)?);
        let vals = r.read_bytes()?;
        Huffman::new(&bits, vals).ok_or_else(|| Error::State("st.jpeg: a Huffman table".into()))
    }
}

// ---------------------------------------------------------------------------
// the bit reader (F.2.2.5, with the byte stuffing of F.1.2.3)
// ---------------------------------------------------------------------------

/// Where the entropy decoder stands in the buffer: a byte position and the
/// bits of the bytes before it not yet used. Copied to try an MCU.
#[derive(Debug, Clone, Copy, Default)]
struct Bits {
    pos: usize,
    acc: u32,
    n: u32,
}

impl Bits {
    /// The next bit, `None` when its byte has not arrived.
    ///
    /// A marker is not entropy-coded data: it is left where it is and zero
    /// bits are supplied in its place, which is what a decoder does past the
    /// end of a segment's data (T.81 F.2.2.5's note on markers).
    fn bit(&mut self, buf: &[u8]) -> Option<u32> {
        if self.n == 0 {
            let byte = *buf.get(self.pos)?;
            let value = if byte == 0xff {
                match *buf.get(self.pos + 1)? {
                    0x00 => {
                        self.pos += 2;
                        0xff
                    }
                    _ => 0,
                }
            } else {
                self.pos += 1;
                byte
            };
            self.acc = u32::from(value);
            self.n = 8;
        }
        self.n -= 1;
        Some((self.acc >> self.n) & 1)
    }

    /// F.2.2.4 `RECEIVE(s)` and `EXTEND`: an `s`-bit signed value.
    fn receive_extend(&mut self, buf: &[u8], s: u32) -> Option<i32> {
        if s == 0 {
            return Some(0);
        }
        let mut v = 0i32;
        for _ in 0..s.min(16) {
            v = (v << 1) | self.bit(buf)? as i32;
        }
        let s = s.min(16);
        if v < (1 << (s - 1)) {
            v += (-1 << s) + 1;
        }
        Some(v)
    }

    /// Discard the bits left in the current byte: what a restart marker or
    /// the end of a scan aligns to.
    fn align(&mut self) {
        self.n = 0;
    }
}

// ---------------------------------------------------------------------------
// the frame and the scan
// ---------------------------------------------------------------------------

/// One frame component (B.2.2).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(super) struct Component {
    /// `Ci`.
    pub id: u8,
    /// `Hi` and `Vi`, 1-4.
    pub h: u8,
    pub v: u8,
    /// `Tqi`, 0-3.
    pub tq: u8,
    /// The scan's `Tdj`/`Taj` for it: which DC and AC table, 0 or 1.
    pub td: u8,
    pub ta: u8,
}

/// Where the decoder is in the stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Phase {
    /// Reading markers up to the first `SOS`.
    Markers,
    /// Decoding the scan's MCUs.
    Scan,
    /// Every MCU is out, or `EOI` came first.
    Done,
    /// A stream the codec does not decode: not baseline or extended
    /// sequential 8-bit, a scan that is not every component interleaved, or
    /// an MCU of more than ten blocks.
    Unsupported,
}

impl Phase {
    fn code(self) -> u8 {
        match self {
            Phase::Markers => 0,
            Phase::Scan => 1,
            Phase::Done => 2,
            Phase::Unsupported => 3,
        }
    }

    fn from_code(code: u8) -> Result<Phase> {
        Ok(match code {
            0 => Phase::Markers,
            1 => Phase::Scan,
            2 => Phase::Done,
            3 => Phase::Unsupported,
            _ => return Err(Error::State("st.jpeg: decoder phase".into())),
        })
    }
}

/// What one [`Decoder::step`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Step {
    /// The bytes it needs next have not arrived; nothing was consumed.
    NeedMore,
    /// A marker segment was read. `true` when it was the `SOS` that ends the
    /// header: the frame and scan are known and [`Decoder::confr`] has them.
    Header(bool),
    /// One MCU was decoded onto the output.
    Mcu,
    /// The image is finished, or the stream cannot be decoded.
    Done,
}

/// The decoder: the bytes it has been given, where it stands in them, and
/// the tables and frame they defined.
#[derive(Debug, Clone)]
pub(super) struct Decoder {
    buf: Vec<u8>,
    bits: Bits,
    phase: Phase,
    /// Bytes of a segment being skipped that have not arrived yet.
    skip: u32,
    /// `SOF`'s `X`, `Y` and components; `nf` zero before one is read.
    x: u16,
    y: u16,
    nf: u8,
    comps: [Component; 4],
    ns: u8,
    dc: [Huffman; 2],
    ac: [Huffman; 2],
    /// `DRI`'s `Ri`, and how many MCUs remain before the next marker.
    restart: u16,
    rst_left: u16,
    pred: [i32; 4],
    /// MCUs decoded, and how many the scan has.
    mcu: u32,
    mcus: u32,
}

impl Default for Decoder {
    fn default() -> Decoder {
        Decoder::new()
    }
}

impl Decoder {
    /// A decoder with Annex K's tables and no image.
    pub(super) fn new() -> Decoder {
        Decoder {
            buf: Vec::new(),
            bits: Bits::default(),
            phase: Phase::Markers,
            skip: 0,
            x: 0,
            y: 0,
            nf: 0,
            comps: [Component::default(); 4],
            ns: 0,
            dc: [
                Huffman::typical(false, false),
                Huffman::typical(false, true),
            ],
            ac: [Huffman::typical(true, false), Huffman::typical(true, true)],
            restart: 0,
            rst_left: 0,
            pred: [0; 4],
            mcu: 0,
            mcus: 0,
        }
    }

    /// Begin an image whose header is in the stream (`CONFR1.HDR` set). The
    /// Huffman tables are kept: a stream with no `DHT` uses the last ones.
    pub(super) fn start(&mut self) {
        self.buf.clear();
        self.bits = Bits::default();
        self.phase = Phase::Markers;
        self.skip = 0;
        self.x = 0;
        self.y = 0;
        self.nf = 0;
        self.ns = 0;
        self.restart = 0;
        self.rst_left = 0;
        self.pred = [0; 4];
        self.mcu = 0;
        self.mcus = 0;
    }

    /// Begin an image with no header in the stream (`HDR` clear): the frame
    /// is the one `CONFR1`-`CONFR7` describe, and the bytes are the scan's
    /// entropy-coded data from the first.
    pub(super) fn start_raw(&mut self, confr: &[u32; 8]) {
        self.start();
        self.nf = (confr[1] & 3) as u8 + 1;
        self.ns = self.nf;
        self.y = (confr[1] >> 16) as u16;
        self.x = (confr[3] >> 16) as u16;
        for (i, comp) in self.comps.iter_mut().enumerate().take(usize::from(self.nf)) {
            let c = confr[4 + i];
            *comp = Component {
                id: i as u8,
                h: ((c >> 12) & 0xf).clamp(1, 4) as u8,
                v: ((c >> 8) & 0xf).clamp(1, 4) as u8,
                tq: ((c >> 2) & 3) as u8,
                td: (c & 1) as u8,
                ta: ((c >> 1) & 1) as u8,
            };
        }
        self.mcus = (confr[2] & 0x03ff_ffff) + 1;
        self.phase = if self.blocks() > MAX_BLOCKS {
            Phase::Unsupported
        } else {
            Phase::Scan
        };
    }

    /// Where the decoder is.
    pub(super) fn phase(&self) -> Phase {
        self.phase
    }

    /// How many more bytes it will take in.
    pub(super) fn room(&self) -> usize {
        WINDOW.saturating_sub(self.buf.len() - self.bits.pos)
    }

    /// Take in bytes of the stream.
    pub(super) fn absorb(&mut self, bytes: &[u8]) {
        // Drop what is behind the reader first, so the buffer stays small.
        if self.bits.pos >= WINDOW {
            self.buf.drain(..self.bits.pos);
            self.bits.pos = 0;
        }
        self.buf.extend_from_slice(bytes);
    }

    /// Blocks in one MCU of the scan: one for a single component (A.2.2),
    /// `ΣHi·Vi` for an interleaved scan (A.2.3).
    pub(super) fn blocks(&self) -> u32 {
        if self.ns <= 1 {
            return 1;
        }
        self.comps[..usize::from(self.nf)]
            .iter()
            .map(|c| u32::from(c.h) * u32::from(c.v))
            .sum()
    }

    /// MCUs decoded so far, and in the scan.
    #[cfg(test)]
    pub(super) fn progress(&self) -> (u32, u32) {
        (self.mcu, self.mcus)
    }

    /// What the header told the codec, as `CONFR1`-`CONFR7` hold it (RM0399
    /// §36.5): `[1]` is `NF`, `COLSPACE`, `NS` and `YSIZE` (the caller keeps
    /// `DE` and `HDR`), `[2]` `NMCU`, `[3]` `XSIZE`, `[4..8]` each
    /// component's `HD`, `HA`, `QT`, `NB`, `VSF` and `HSF`.
    pub(super) fn confr(&self) -> [u32; 8] {
        let mut out = [0u32; 8];
        let nf = u32::from(self.nf.max(1));
        let colspace = match nf {
            1 => 0b00,
            3 => 0b01,
            4 => 0b11,
            _ => 0b10,
        };
        let ns = u32::from(self.ns.max(1));
        out[1] = (nf - 1) | (colspace << 4) | ((ns - 1) << 6) | (u32::from(self.y) << 16);
        out[2] = self.mcus.saturating_sub(1) & 0x03ff_ffff;
        out[3] = u32::from(self.x) << 16;
        let single = self.ns <= 1;
        for (i, c) in self.comps.iter().enumerate().take(usize::from(self.nf)) {
            let nb = if single {
                0
            } else {
                u32::from(c.h) * u32::from(c.v) - 1
            };
            out[4 + i] = u32::from(c.td)
                | (u32::from(c.ta) << 1)
                | (u32::from(c.tq) << 2)
                | (nb << 4)
                | (u32::from(c.v) << 8)
                | (u32::from(c.h) << 12);
        }
        out
    }

    /// Do the next piece of work: read one marker segment, or decode one MCU
    /// onto `out` as the codec's output FIFO carries it. `qmem` is the four
    /// quantization tables, sixteen words each, four coefficients a word in
    /// zig-zag order, least significant byte first; `DQT` writes them there.
    pub(super) fn step(&mut self, qmem: &mut [u32], out: &mut Vec<u32>) -> Step {
        match self.phase {
            Phase::Markers => self.marker(qmem),
            Phase::Scan => {
                if self.mcu >= self.mcus {
                    self.phase = Phase::Done;
                    return Step::Done;
                }
                self.mcu_step(qmem, out)
            }
            Phase::Done | Phase::Unsupported => Step::Done,
        }
    }

    // -- the header (Annex B) ------------------------------------------------

    fn marker(&mut self, qmem: &mut [u32]) -> Step {
        loop {
            let pos = self.bits.pos;
            let avail = self.buf.len() - pos;
            if self.skip > 0 {
                let n = (self.skip as usize).min(avail);
                self.bits.pos += n;
                self.skip -= n as u32;
                if self.skip > 0 {
                    return Step::NeedMore;
                }
                continue;
            }
            if avail < 2 {
                return Step::NeedMore;
            }
            if self.buf[pos] != 0xff {
                // Not a marker where one belongs: skipped a byte at a time.
                self.bits.pos += 1;
                continue;
            }
            let m = self.buf[pos + 1];
            match m {
                // A fill byte (B.1.1.2) before the marker proper.
                0xff => {
                    self.bits.pos += 1;
                    continue;
                }
                // SOI, RSTn, TEM and a stuffed zero have no length.
                0xd8 | 0xd0..=0xd7 | 0x01 | 0x00 => {
                    self.bits.pos += 2;
                    continue;
                }
                0xd9 => {
                    self.bits.pos += 2;
                    self.phase = Phase::Done;
                    return Step::Done;
                }
                _ => {}
            }
            if avail < 4 {
                return Step::NeedMore;
            }
            let len = usize::from(u16::from_be_bytes([self.buf[pos + 2], self.buf[pos + 3]]));
            if len < 2 {
                self.bits.pos += 2;
                continue;
            }
            // A segment the codec acts on is read whole, so one longer than
            // the window could never be: it is skipped like any other.
            let acted = matches!(m, 0xdb | 0xc4 | 0xdd | 0xda | 0xc0..=0xcf) && 2 + len <= WINDOW;
            if !acted {
                // APPn, COM, DNL and the rest: skipped, however long.
                self.bits.pos += 4;
                self.skip = (len - 2) as u32;
                continue;
            }
            if avail < 2 + len {
                return Step::NeedMore;
            }
            let seg: Vec<u8> = self.buf[pos + 4..pos + 2 + len].to_vec();
            self.bits.pos += 2 + len;
            let done = match m {
                0xdb => {
                    self.dqt(&seg, qmem);
                    false
                }
                0xc4 => {
                    self.dht(&seg);
                    false
                }
                0xdd => {
                    if seg.len() >= 2 {
                        self.restart = u16::from_be_bytes([seg[0], seg[1]]);
                    }
                    false
                }
                0xc0 | 0xc1 => {
                    self.sof(&seg);
                    false
                }
                // JPG and DAC are not frames; every other SOFn is a process
                // the codec does not run (progressive, lossless,
                // hierarchical, arithmetic).
                0xc8 | 0xcc => false,
                0xda => self.sos(&seg),
                _ => {
                    self.phase = Phase::Unsupported;
                    return Step::Done;
                }
            };
            if self.phase == Phase::Unsupported {
                return Step::Done;
            }
            return Step::Header(done);
        }
    }

    /// B.2.4.1: quantization tables into `QMEM`. A sixteen-bit entry is
    /// saturated to the eight bits the memory holds.
    fn dqt(&mut self, seg: &[u8], qmem: &mut [u32]) {
        let mut at = 0;
        while at < seg.len() {
            let pq = seg[at] >> 4;
            let tq = usize::from(seg[at] & 3);
            at += 1;
            let size = if pq == 0 { 1 } else { 2 };
            if at + 64 * size > seg.len() {
                return;
            }
            for k in 0..64 {
                let q = if size == 1 {
                    u32::from(seg[at + k])
                } else {
                    u32::from(u16::from_be_bytes([seg[at + 2 * k], seg[at + 2 * k + 1]])).min(255)
                };
                let word = &mut qmem[tq * 16 + k / 4];
                let shift = (k % 4) * 8;
                *word = (*word & !(0xff << shift)) | (q << shift);
            }
            at += 64 * size;
        }
    }

    /// B.2.4.2: Huffman tables. The codec has two of each class, so `Th`
    /// selects by its low bit.
    fn dht(&mut self, seg: &[u8]) {
        let mut at = 0;
        while at + 17 <= seg.len() {
            let tc = seg[at] >> 4;
            let th = usize::from(seg[at] & 1);
            let mut bits = [0u8; 16];
            bits.copy_from_slice(&seg[at + 1..at + 17]);
            let total: usize = bits.iter().map(|&b| usize::from(b)).sum();
            at += 17;
            if at + total > seg.len() {
                return;
            }
            if let Some(table) = Huffman::new(&bits, &seg[at..at + total]) {
                if tc == 0 {
                    self.dc[th] = table;
                } else {
                    self.ac[th] = table;
                }
            }
            at += total;
        }
    }

    /// B.2.2: the frame header.
    fn sof(&mut self, seg: &[u8]) {
        if seg.len() < 6 || seg[0] != 8 {
            // The codec decodes eight-bit samples only.
            self.phase = Phase::Unsupported;
            return;
        }
        let nf = seg[5];
        if !(1..=4).contains(&nf) || seg.len() < 6 + 3 * usize::from(nf) {
            self.phase = Phase::Unsupported;
            return;
        }
        self.y = u16::from_be_bytes([seg[1], seg[2]]);
        self.x = u16::from_be_bytes([seg[3], seg[4]]);
        self.nf = nf;
        for i in 0..usize::from(nf) {
            let c = &seg[6 + 3 * i..9 + 3 * i];
            self.comps[i] = Component {
                id: c[0],
                h: (c[1] >> 4).clamp(1, 4),
                v: (c[1] & 0xf).clamp(1, 4),
                tq: c[2] & 3,
                td: 0,
                ta: 0,
            };
        }
    }

    /// B.2.3: the scan header, which ends the header.
    fn sos(&mut self, seg: &[u8]) -> bool {
        let ns = seg.first().copied().unwrap_or(0);
        if self.nf == 0
            || ns == 0
            || seg.len() < 1 + 2 * usize::from(ns)
            || (ns != self.nf && self.nf > 1)
        {
            self.phase = Phase::Unsupported;
            return false;
        }
        for j in 0..usize::from(ns) {
            let cs = seg[1 + 2 * j];
            let t = seg[2 + 2 * j];
            let Some(comp) = self.comps[..usize::from(self.nf)]
                .iter_mut()
                .find(|c| c.id == cs)
            else {
                self.phase = Phase::Unsupported;
                return false;
            };
            comp.td = (t >> 4) & 1;
            comp.ta = t & 1;
        }
        self.ns = ns;
        let (x, y) = (u32::from(self.x), u32::from(self.y));
        self.mcus = if ns == 1 {
            x.div_ceil(8) * y.div_ceil(8)
        } else {
            let hmax = self.comps[..usize::from(self.nf)]
                .iter()
                .map(|c| u32::from(c.h))
                .max()
                .unwrap_or(1);
            let vmax = self.comps[..usize::from(self.nf)]
                .iter()
                .map(|c| u32::from(c.v))
                .max()
                .unwrap_or(1);
            x.div_ceil(8 * hmax) * y.div_ceil(8 * vmax)
        };
        if self.blocks() > MAX_BLOCKS {
            self.phase = Phase::Unsupported;
            return false;
        }
        self.bits.align();
        self.mcu = 0;
        self.pred = [0; 4];
        self.rst_left = self.restart;
        self.phase = Phase::Scan;
        true
    }

    // -- the scan (F.2.2) ----------------------------------------------------

    fn mcu_step(&mut self, qmem: &[u32], out: &mut Vec<u32>) -> Step {
        if self.restart > 0 && self.rst_left == 0 {
            // F.2.2.5 note / B.2.1: a restart interval ends on a byte
            // boundary, with RSTn; the predictions start again from zero.
            self.bits.align();
            let pos = self.bits.pos;
            if self.buf.len() < pos + 2 {
                return Step::NeedMore;
            }
            if self.buf[pos] == 0xff && (0xd0..=0xd7).contains(&self.buf[pos + 1]) {
                self.bits.pos += 2;
            }
            self.pred = [0; 4];
            self.rst_left = self.restart;
        }
        let saved = (self.bits, self.pred);
        let start = out.len();
        let blocks = self.blocks();
        out.reserve(blocks as usize * 16);
        let ok = if self.ns <= 1 {
            self.block(0, qmem, out)
        } else {
            let mut ok = true;
            'comps: for ci in 0..usize::from(self.nf) {
                let n = u32::from(self.comps[ci].h) * u32::from(self.comps[ci].v);
                for _ in 0..n {
                    if !self.block(ci, qmem, out) {
                        ok = false;
                        break 'comps;
                    }
                }
            }
            ok
        };
        if !ok {
            (self.bits, self.pred) = saved;
            out.truncate(start);
            return Step::NeedMore;
        }
        self.mcu += 1;
        if self.restart > 0 {
            self.rst_left -= 1;
        }
        if self.mcu >= self.mcus {
            self.phase = Phase::Done;
        }
        Step::Mcu
    }

    /// One block of component `ci`: Huffman-decoded, dequantized, inverse
    /// transformed and level shifted, sixteen words onto `out`. False when
    /// the bytes ran out.
    fn block(&mut self, ci: usize, qmem: &[u32], out: &mut Vec<u32>) -> bool {
        let comp = self.comps[ci];
        let buf = self.buf.as_slice();
        let q = |k: usize| -> i32 {
            let word = qmem[usize::from(comp.tq) * 16 + k / 4];
            ((word >> ((k % 4) * 8)) & 0xff) as i32
        };
        let mut coef = [0i32; 64];
        let dc = &self.dc[usize::from(comp.td)];
        let ac = &self.ac[usize::from(comp.ta)];
        let mut bits = self.bits;
        let Some(t) = dc.decode(&mut bits, buf) else {
            return false;
        };
        let Some(diff) = bits.receive_extend(buf, u32::from(t)) else {
            return false;
        };
        let pred = self.pred[ci].wrapping_add(diff);
        coef[0] = pred.wrapping_mul(q(0));
        let mut k = 1;
        while k < 64 {
            let Some(rs) = ac.decode(&mut bits, buf) else {
                return false;
            };
            let (r, s) = (usize::from(rs >> 4), u32::from(rs & 0xf));
            if s == 0 {
                if r == 15 {
                    k += 16;
                    continue;
                }
                break;
            }
            k += r;
            let Some(v) = bits.receive_extend(buf, s) else {
                return false;
            };
            if k > 63 {
                break;
            }
            coef[usize::from(ZIGZAG[k])] = v.wrapping_mul(q(k));
            k += 1;
        }
        self.bits = bits;
        self.pred[ci] = pred;
        let samples = idct(&coef);
        out.extend(
            samples
                .as_chunks::<4>()
                .0
                .iter()
                .map(|c| u32::from_le_bytes(*c)),
        );
        true
    }

    // -- the snapshot --------------------------------------------------------

    pub(super) fn save(&self, w: &mut impl Sink) -> Result<()> {
        // Only what is ahead of the reader matters; the rest is history.
        w.write_bytes(&self.buf[self.bits.pos..])?;
        w.write_u32(self.bits.acc)?;
        w.write_u32(self.bits.n)?;
        w.write_u8(self.phase.code())?;
        w.write_u32(self.skip)?;
        w.write_u16(self.x)?;
        w.write_u16(self.y)?;
        w.write_u8(self.nf)?;
        w.write_u8(self.ns)?;
        for c in &self.comps {
            w.write_all(&[c.id, c.h, c.v, c.tq, c.td, c.ta])?;
        }
        for table in self.dc.iter().chain(&self.ac) {
            table.save(w)?;
        }
        w.write_u16(self.restart)?;
        w.write_u16(self.rst_left)?;
        for p in self.pred {
            w.write_i32(p)?;
        }
        w.write_u32(self.mcu)?;
        w.write_u32(self.mcus)
    }

    pub(super) fn load<'a>(r: &mut impl Source<'a>) -> Result<Decoder> {
        let buf = r.read_bytes()?.to_vec();
        let acc = r.read_u32()? & 0xff;
        let n = r.read_u32()?.min(8);
        let phase = Phase::from_code(r.read_u8()?)?;
        let skip = r.read_u32()?;
        let x = r.read_u16()?;
        let y = r.read_u16()?;
        let nf = r.read_u8()?.min(4);
        let ns = r.read_u8()?.min(4);
        let mut comps = [Component::default(); 4];
        for c in &mut comps {
            let b = r.take(6)?;
            *c = Component {
                id: b[0],
                // An unused slot holds zeros, and keeps them.
                h: b[1].min(4),
                v: b[2].min(4),
                tq: b[3] & 3,
                td: b[4] & 1,
                ta: b[5] & 1,
            };
        }
        let dc = [Huffman::load(r)?, Huffman::load(r)?];
        let ac = [Huffman::load(r)?, Huffman::load(r)?];
        let restart = r.read_u16()?;
        let rst_left = r.read_u16()?;
        let mut pred = [0i32; 4];
        for p in &mut pred {
            *p = r.read_i32()?;
        }
        let mcu = r.read_u32()?;
        let mcus = r.read_u32()?;
        Ok(Decoder {
            buf,
            bits: Bits { pos: 0, acc, n },
            phase,
            skip,
            x,
            y,
            nf,
            comps,
            ns,
            dc,
            ac,
            restart,
            rst_left,
            pred,
            mcu,
            mcus,
        })
    }
}

/// A.3.3's inverse DCT of one block of dequantized coefficients (natural
/// order), level shifted by 128 and clamped to a sample (A.3.1).
pub(super) fn idct(coef: &[i32; 64]) -> [u8; 64] {
    // Rows: for each vertical frequency v, the horizontal transform, kept at
    // 2^5 of a sample.
    let mut tmp = [0i64; 64];
    for v in 0..8 {
        let row = &coef[v * 8..v * 8 + 8];
        if row.iter().all(|&c| c == 0) {
            continue;
        }
        for x in 0..8 {
            let mut sum = 0i64;
            for (u, &c) in row.iter().enumerate() {
                sum += i64::from(c) * i64::from(IDCT[u][x]);
            }
            tmp[v * 8 + x] = (sum + (1 << 7)) >> 8;
        }
    }
    // Columns: the vertical transform, rounded to the sample.
    let mut out = [0u8; 64];
    for x in 0..8 {
        for y in 0..8 {
            let mut sum = 0i64;
            for v in 0..8 {
                sum += tmp[v * 8 + x] * i64::from(IDCT[v][y]);
            }
            let sample = ((sum + (1 << 17)) >> 18) + 128;
            out[y * 8 + x] = sample.clamp(0, 255) as u8;
        }
    }
    out
}

#[cfg(test)]
pub(super) fn zigzag_reference() -> [u8; 64] {
    // T.81 Figure A.6 walked by its rule: diagonals, alternating direction.
    let mut out = [0u8; 64];
    let (mut x, mut y) = (0i32, 0i32);
    for slot in &mut out {
        *slot = (y * 8 + x) as u8;
        if (x + y) % 2 == 0 {
            if x == 7 {
                y += 1;
            } else if y == 0 {
                x += 1;
            } else {
                x += 1;
                y -= 1;
            }
        } else if y == 7 {
            x += 1;
        } else if x == 0 {
            y += 1;
        } else {
            x -= 1;
            y += 1;
        }
    }
    out
}
