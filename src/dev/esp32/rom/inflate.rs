//! The ROMs' miniz inflater, `tinfl_decompress`, which ESP-IDF's ROM API
//! exports (`esp_rom/include/miniz.h`) and firmware uses for compressed
//! assets and updates.
//!
//! The stream format is DEFLATE (RFC 1951), optionally in a zlib wrapper
//! (RFC 1950) — `TINFL_FLAG_PARSE_ZLIB_HEADER`. The decoder here is written
//! from the RFCs. `tinfl_decompress` is a streaming call: it may be given
//! the input and asked for the output in pieces. This model keeps every byte
//! of input a decompressor has been given (by the decompressor's address,
//! in [`RomState`](super::RomState), so a snapshot holds it), inflates all
//! of it again at each call — DEFLATE needs no more than that, and the
//! prefix it has already handed out never changes — and hands out the next
//! piece. `tinfl_init` is a macro that zeroes the decompressor's `m_state`,
//! its first word; finding it zero starts a stream afresh.

use alloc::vec::Vec;

use super::libc::bytes;
use super::{Func, Rom};
use crate::cpu::xtensa::native::{NativeCall, Outcome};

pub(super) fn functions(t: &mut Vec<(&'static str, Func)>) {
    t.extend_from_slice(&[("tinfl_decompress", tinfl_decompress as Func)]);
}

/// How a pass over the input ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum End {
    /// The final block, and the zlib trailer if one was asked for.
    Done,
    /// The input ran out first.
    Short,
    /// The input is not a valid stream.
    Bad,
}

struct Bits<'a> {
    data: &'a [u8],
    at: usize,
    bit: u32,
    nbits: u32,
}

impl Bits<'_> {
    fn need(&mut self, n: u32) -> Option<u32> {
        while self.nbits < n {
            let b = *self.data.get(self.at)?;
            self.at += 1;
            self.bit |= u32::from(b) << self.nbits;
            self.nbits += 8;
        }
        let v = self.bit & ((1u32 << n) - 1);
        self.bit >>= n;
        self.nbits -= n;
        Some(v)
    }

    /// Drop to a byte boundary.
    fn align(&mut self) {
        self.bit = 0;
        self.nbits = 0;
    }
}

/// A canonical Huffman code: how many codes of each length, and the
/// symbols in code order (RFC 1951 §3.2.2).
struct Huffman {
    count: [u16; 16],
    symbol: Vec<u16>,
}

impl Huffman {
    fn new(lengths: &[u8]) -> Option<Huffman> {
        let mut count = [0u16; 16];
        for &l in lengths {
            count[usize::from(l)] += 1;
        }
        count[0] = 0;
        let mut offs = [0u16; 16];
        for l in 1..16 {
            offs[l] = offs[l - 1] + count[l - 1];
        }
        let mut symbol = alloc::vec![0u16; lengths.len()];
        for (s, &l) in lengths.iter().enumerate() {
            if l != 0 {
                symbol[usize::from(offs[usize::from(l)])] = s as u16;
                offs[usize::from(l)] += 1;
            }
        }
        Some(Huffman { count, symbol })
    }

    /// Decode one symbol, a bit at a time from the code's first bit.
    fn decode(&self, b: &mut Bits<'_>) -> Option<Option<u16>> {
        let (mut code, mut first, mut index) = (0i32, 0i32, 0i32);
        for len in 1..16 {
            let bit = b.need(1)?;
            code |= bit as i32;
            let count = i32::from(self.count[len]);
            if code - count < first {
                return Some(self.symbol.get((index + (code - first)) as usize).copied());
            }
            index += count;
            first += count;
            first <<= 1;
            code <<= 1;
        }
        Some(None)
    }
}

const LEN_BASE: [u16; 29] = [
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131,
    163, 195, 227, 258,
];
const LEN_EXTRA: [u8; 29] = [
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0,
];
const DIST_BASE: [u16; 30] = [
    1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537,
    2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577,
];
const DIST_EXTRA: [u8; 30] = [
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13,
    13,
];

/// One block's symbols into `out`.
fn codes(b: &mut Bits<'_>, out: &mut Vec<u8>, lit: &Huffman, dist: &Huffman) -> Result<(), End> {
    loop {
        let sym = b.decode_or(lit)?;
        match sym {
            0..=255 => out.push(sym as u8),
            256 => return Ok(()),
            257..=285 => {
                let i = usize::from(sym - 257);
                let len = usize::from(LEN_BASE[i])
                    + b.need(u32::from(LEN_EXTRA[i])).ok_or(End::Short)? as usize;
                let d = usize::from(b.decode_or(dist)?);
                if d >= 30 {
                    return Err(End::Bad);
                }
                let dist = usize::from(DIST_BASE[d])
                    + b.need(u32::from(DIST_EXTRA[d])).ok_or(End::Short)? as usize;
                if dist > out.len() {
                    return Err(End::Bad);
                }
                let from = out.len() - dist;
                for k in 0..len {
                    let v = out[from + k];
                    out.push(v);
                }
            }
            _ => return Err(End::Bad),
        }
    }
}

impl Bits<'_> {
    fn decode_or(&mut self, h: &Huffman) -> Result<u16, End> {
        match h.decode(self) {
            None => Err(End::Short),
            Some(None) => Err(End::Bad),
            Some(Some(s)) => Ok(s),
        }
    }
}

/// The fixed codes of RFC 1951 §3.2.6.
fn fixed() -> (Huffman, Huffman) {
    let mut l = [0u8; 288];
    l[..144].fill(8);
    l[144..256].fill(9);
    l[256..280].fill(7);
    l[280..].fill(8);
    let d = [5u8; 30];
    (
        Huffman::new(&l).unwrap_or(Huffman {
            count: [0; 16],
            symbol: Vec::new(),
        }),
        Huffman::new(&d).unwrap_or(Huffman {
            count: [0; 16],
            symbol: Vec::new(),
        }),
    )
}

/// A dynamic block's codes (RFC 1951 §3.2.7).
fn dynamic(b: &mut Bits<'_>) -> Result<(Huffman, Huffman), End> {
    let hlit = b.need(5).ok_or(End::Short)? as usize + 257;
    let hdist = b.need(5).ok_or(End::Short)? as usize + 1;
    let hclen = b.need(4).ok_or(End::Short)? as usize + 4;
    const ORDER: [usize; 19] = [
        16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15,
    ];
    let mut cl = [0u8; 19];
    for &o in ORDER.iter().take(hclen) {
        cl[o] = b.need(3).ok_or(End::Short)? as u8;
    }
    let clh = Huffman::new(&cl).ok_or(End::Bad)?;
    let mut lengths = alloc::vec![0u8; hlit + hdist];
    let mut i = 0;
    while i < hlit + hdist {
        let sym = b.decode_or(&clh)?;
        match sym {
            0..=15 => {
                lengths[i] = sym as u8;
                i += 1;
            }
            16 => {
                let prev = *lengths.get(i.wrapping_sub(1)).ok_or(End::Bad)?;
                let n = 3 + b.need(2).ok_or(End::Short)? as usize;
                for _ in 0..n {
                    *lengths.get_mut(i).ok_or(End::Bad)? = prev;
                    i += 1;
                }
            }
            17 | 18 => {
                let n = if sym == 17 {
                    3 + b.need(3).ok_or(End::Short)? as usize
                } else {
                    11 + b.need(7).ok_or(End::Short)? as usize
                };
                if i + n > lengths.len() {
                    return Err(End::Bad);
                }
                i += n;
            }
            _ => return Err(End::Bad),
        }
    }
    let lit = Huffman::new(&lengths[..hlit]).ok_or(End::Bad)?;
    let dist = Huffman::new(&lengths[hlit..]).ok_or(End::Bad)?;
    Ok((lit, dist))
}

/// Inflate `data` (with a zlib wrapper when `zlib`) as far as it goes.
pub(super) fn inflate(data: &[u8], zlib: bool) -> (Vec<u8>, End) {
    let mut out = Vec::new();
    let mut b = Bits {
        data,
        at: 0,
        bit: 0,
        nbits: 0,
    };
    if zlib {
        let (Some(cmf), Some(flg)) = (b.need(8), b.need(8)) else {
            return (out, End::Short);
        };
        if cmf & 0x0f != 8 || ((cmf << 8) | flg) % 31 != 0 || flg & 0x20 != 0 {
            return (out, End::Bad);
        }
    }
    loop {
        let Some(last) = b.need(1) else {
            return (out, End::Short);
        };
        let Some(kind) = b.need(2) else {
            return (out, End::Short);
        };
        let r = match kind {
            0 => {
                b.align();
                let Some(hdr) = data.get(b.at..b.at + 4) else {
                    return (out, End::Short);
                };
                let len = usize::from(u16::from_le_bytes([hdr[0], hdr[1]]));
                let nlen = u16::from_le_bytes([hdr[2], hdr[3]]);
                if nlen != !(len as u16) {
                    return (out, End::Bad);
                }
                b.at += 4;
                let avail = data.len().saturating_sub(b.at).min(len);
                out.extend_from_slice(&data[b.at..b.at + avail]);
                b.at += avail;
                if avail < len {
                    return (out, End::Short);
                }
                Ok(())
            }
            1 => {
                let (l, d) = fixed();
                codes(&mut b, &mut out, &l, &d)
            }
            2 => match dynamic(&mut b) {
                Ok((l, d)) => codes(&mut b, &mut out, &l, &d),
                Err(e) => Err(e),
            },
            _ => Err(End::Bad),
        };
        if let Err(e) = r {
            return (out, e);
        }
        if last == 1 {
            break;
        }
    }
    if zlib {
        b.align();
        let Some(t) = data.get(b.at..b.at + 4) else {
            return (out, End::Short);
        };
        if u32::from_be_bytes([t[0], t[1], t[2], t[3]]) != adler32(&out) {
            return (out, End::Bad);
        }
    }
    (out, End::Done)
}

/// RFC 1950 §8.2's Adler-32.
pub(super) fn adler32(data: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for &x in data {
        a = (a + u32::from(x)) % 65521;
        b = (b + a) % 65521;
    }
    (b << 16) | a
}

/// `tinfl_status`.
const DONE: u32 = 0;
const NEEDS_MORE_INPUT: u32 = 1;
const HAS_MORE_OUTPUT: u32 = 2;
const FAILED: u32 = (-1i32) as u32;
const ADLER32_MISMATCH: u32 = (-2i32) as u32;
/// `TINFL_FLAG_*`.
const PARSE_ZLIB_HEADER: u32 = 1;
const HAS_MORE_INPUT: u32 = 2;

/// `tinfl_decompress(r, in, &in_size, out_start, out_next, &out_size,
/// flags)`.
fn tinfl_decompress(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (r, input, in_size_p, _start, out, out_size_p) =
        (c.arg(0), c.arg(1), c.arg(2), c.arg(3), c.arg(4), c.arg(5));
    let flags = c.arg(6);
    let in_size = c.read(in_size_p, 4).unwrap_or(0);
    let avail = c.read(out_size_p, 4).unwrap_or(0);
    let fresh = c.read(r, 4).unwrap_or(0) == 0;
    let more = bytes(c, input, in_size.min(16 << 20));
    let (buffered, delivered) = rom.with_state(|s| {
        if fresh {
            s.tinfl.remove(&r);
        }
        let e = s.tinfl.entry(r).or_default();
        e.0.extend_from_slice(&more);
        (e.0.clone(), e.1)
    });
    let zlib = flags & PARSE_ZLIB_HEADER != 0;
    let (all, end) = inflate(&buffered, zlib);
    let start = (delivered as usize).min(all.len());
    let n = (all.len() - start).min(avail as usize);
    c.write_bytes(out, &all[start..start + n]);
    c.charge(buffered.len() as u64 / 4);
    let now = (start + n) as u64;
    rom.with_state(|s| {
        if let Some(e) = s.tinfl.get_mut(&r) {
            e.1 = now;
        }
    });
    // Every input byte is taken (it is buffered here); `out_size` is what
    // was written this call.
    c.write(in_size_p, 4, in_size);
    c.write(out_size_p, 4, n as u32);
    let status = match end {
        _ if now < all.len() as u64 => HAS_MORE_OUTPUT,
        End::Done => DONE,
        End::Short if flags & HAS_MORE_INPUT != 0 => NEEDS_MORE_INPUT,
        _ => FAILED,
    };
    // A nonzero `m_state` until `tinfl_init` clears it again.
    c.write(r, 4, if status == DONE { 2 } else { 1 });
    if matches!(status, DONE | FAILED | ADLER32_MISMATCH) {
        rom.with_state(|s| {
            s.tinfl.remove(&r);
        });
    }
    c.ret(status);
    Outcome::Done
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stored_fixed_and_truncated_streams() {
        // zlib's "hello hello hello\n" at level 9, a fixed-Huffman block.
        let z = [
            0x78, 0xda, 0xcb, 0x48, 0xcd, 0xc9, 0xc9, 0x57, 0xc8, 0x40, 0x90, 0x5c, 0x00, 0x40,
            0xb5, 0x06, 0x87,
        ];
        let (out, end) = inflate(&z, true);
        assert_eq!(end, End::Done);
        assert_eq!(out, b"hello hello hello\n");
        let (part, end) = inflate(&z[..8], true);
        assert_eq!(end, End::Short);
        assert!(b"hello hello hello\n".starts_with(&part));
        // A stored block: BFINAL, BTYPE 00, LEN 3, NLEN.
        let raw = [0x01, 0x03, 0x00, 0xfc, 0xff, b'a', b'b', b'c'];
        assert_eq!(inflate(&raw, false), (b"abc".to_vec(), End::Done));
        assert_eq!(adler32(b"Wikipedia"), 0x11e6_0398);
    }
}
