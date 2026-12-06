//! A baseline JPEG encoder, for `ril.image_encode`.
//!
//! What the VideoCore's image encoder hands back is a JPEG of the frame, and
//! a client — picamera's `capture(format='jpeg')`, the kernel's V4L2 driver
//! in its default format — decodes it with an ordinary decoder. So this is
//! the plainest file such a decoder reads: JFIF, baseline sequential DCT,
//! 8-bit, YCbCr 4:4:4 (no subsampling, so no chroma filter to choose), the
//! example quantisation tables scaled by a quality factor, and the example
//! Huffman tables. Nothing here tries to match the firmware's bytes, which
//! are not documented and would not be reproducible anyway.
//!
//! # Sources
//!
//! ITU-T Recommendation T.81 (1992): the forward DCT (A.3.3), the zig-zag
//! order (figure A.6), the marker segments (B.2), DC differences and AC run
//! lengths (F.1.2), the example tables of Annex K (K.1 quantisation, K.3
//! Huffman). JFIF 1.02 for the APP0 segment and the BT.601 full-range colour
//! conversion. The quality scaling is the common convention (50 is the
//! example tables; below halves, above shrinks linearly); it is a choice, not
//! a standard. Integer arithmetic throughout: the cosine table is fixed-point,
//! so an encode is bit-identical on every host.

use alloc::vec;
use alloc::vec::Vec;

/// `C(u) · cos((2x + 1)uπ/16)`, `C(0) = 1/√2`, scaled by 8192.
const COS: [[i64; 8]; 8] = [
    [5793, 5793, 5793, 5793, 5793, 5793, 5793, 5793],
    [8035, 6811, 4551, 1598, -1598, -4551, -6811, -8035],
    [7568, 3135, -3135, -7568, -7568, -3135, 3135, 7568],
    [6811, -1598, -8035, -4551, 4551, 8035, 1598, -6811],
    [5793, -5793, -5793, 5793, 5793, -5793, -5793, 5793],
    [4551, -8035, 1598, 6811, -6811, -1598, 8035, -4551],
    [3135, -7568, 7568, -3135, -3135, 7568, -7568, 3135],
    [1598, -4551, 6811, -8035, 8035, -6811, 4551, -1598],
];

/// The zig-zag order: position `i` of the stream is coefficient `ZIGZAG[i]`.
const ZIGZAG: [usize; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20,
    13, 6, 7, 14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59,
    52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
];

/// Table K.1: luminance quantisation, in natural (row-major) order.
const QUANT_LUMA: [u16; 64] = [
    16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55, 14, 13, 16, 24, 40, 57, 69, 56,
    14, 17, 22, 29, 51, 87, 80, 62, 18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104, 113,
    92, 49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99,
];

/// Table K.2: chrominance quantisation.
const QUANT_CHROMA: [u16; 64] = [
    17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99, 24, 26, 56, 99, 99, 99, 99, 99,
    47, 66, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
];

/// Table K.3: luminance DC — code counts by length, then the values.
const DC_LUMA_BITS: [u8; 16] = [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0];
const DC_LUMA_VALS: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
/// Table K.4: chrominance DC.
const DC_CHROMA_BITS: [u8; 16] = [0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0];
const DC_CHROMA_VALS: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
/// Table K.5: luminance AC.
const AC_LUMA_BITS: [u8; 16] = [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d];
const AC_LUMA_VALS: [u8; 162] = [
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
/// Table K.6: chrominance AC.
const AC_CHROMA_BITS: [u8; 16] = [0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77];
const AC_CHROMA_VALS: [u8; 162] = [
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

/// A Huffman table as codes: `(code, length)` by symbol (Annex C).
struct Huff {
    code: [(u16, u8); 256],
}

impl Huff {
    fn new(bits: &[u8; 16], vals: &[u8]) -> Huff {
        let mut code = [(0u16, 0u8); 256];
        let mut c: u16 = 0;
        let mut k = 0;
        for (len, &n) in bits.iter().enumerate() {
            for _ in 0..n {
                code[usize::from(vals[k])] = (c, len as u8 + 1);
                c += 1;
                k += 1;
            }
            c <<= 1;
        }
        Huff { code }
    }
}

struct Bits {
    out: Vec<u8>,
    acc: u32,
    n: u32,
}

impl Bits {
    fn put(&mut self, code: u16, len: u8) {
        self.acc = (self.acc << len) | u32::from(code);
        self.n += u32::from(len);
        while self.n >= 8 {
            let b = (self.acc >> (self.n - 8)) as u8;
            self.out.push(b);
            if b == 0xff {
                // Byte stuffing (F.1.2.3).
                self.out.push(0);
            }
            self.n -= 8;
        }
        self.acc &= (1 << self.n) - 1;
    }

    fn flush(&mut self) {
        if self.n > 0 {
            let pad = 8 - self.n;
            self.put((1 << pad) - 1, pad as u8);
        }
    }
}

/// The magnitude category of `v` and its appended bits (F.1.2.1).
fn category(v: i32) -> (u8, u16) {
    let a = v.unsigned_abs();
    let size = (32 - a.leading_zeros()) as u8;
    let bits = if v < 0 { (v - 1) as u16 } else { v as u16 };
    (size, bits & ((1u32 << size) - 1) as u16)
}

fn scaled(table: &[u16; 64], quality: u32) -> [u16; 64] {
    let q = quality.clamp(1, 100);
    let scale = if q < 50 { 5000 / q } else { 200 - 2 * q };
    let mut out = [0u16; 64];
    for (o, &t) in out.iter_mut().zip(table) {
        *o = ((u32::from(t) * scale + 50) / 100).clamp(1, 255) as u16;
    }
    out
}

fn segment(out: &mut Vec<u8>, marker: u8, body: &[u8]) {
    out.extend_from_slice(&[0xff, marker]);
    out.extend_from_slice(&((body.len() + 2) as u16).to_be_bytes());
    out.extend_from_slice(body);
}

/// Encode a `width` × `height` picture whose pixel at `(x, y)` is `rgb(x, y)`.
/// `quality` is 1–100.
pub(super) fn encode(
    width: u32,
    height: u32,
    quality: u32,
    rgb: impl Fn(u32, u32) -> (u8, u8, u8),
) -> Vec<u8> {
    let (width, height) = (width.clamp(1, 65535), height.clamp(1, 65535));
    let quant = [scaled(&QUANT_LUMA, quality), scaled(&QUANT_CHROMA, quality)];
    let mut out = vec![0xff, 0xd8];
    segment(&mut out, 0xe0, b"JFIF\0\x01\x02\0\0\x01\0\x01\0\0");
    for (id, q) in quant.iter().enumerate() {
        let mut body = vec![id as u8];
        body.extend(ZIGZAG.iter().map(|&z| q[z] as u8));
        segment(&mut out, 0xdb, &body);
    }
    let mut sof = vec![8];
    sof.extend_from_slice(&(height as u16).to_be_bytes());
    sof.extend_from_slice(&(width as u16).to_be_bytes());
    sof.extend_from_slice(&[3, 1, 0x11, 0, 2, 0x11, 1, 3, 0x11, 1]);
    segment(&mut out, 0xc0, &sof);
    for (class_id, bits, vals) in [
        (0x00u8, &DC_LUMA_BITS, &DC_LUMA_VALS[..]),
        (0x10, &AC_LUMA_BITS, &AC_LUMA_VALS[..]),
        (0x01, &DC_CHROMA_BITS, &DC_CHROMA_VALS[..]),
        (0x11, &AC_CHROMA_BITS, &AC_CHROMA_VALS[..]),
    ] {
        let mut body = vec![class_id];
        body.extend_from_slice(bits);
        body.extend_from_slice(vals);
        segment(&mut out, 0xc4, &body);
    }
    segment(&mut out, 0xda, &[3, 1, 0x00, 2, 0x11, 3, 0x11, 0, 63, 0]);

    let dc = [
        Huff::new(&DC_LUMA_BITS, &DC_LUMA_VALS),
        Huff::new(&DC_CHROMA_BITS, &DC_CHROMA_VALS),
    ];
    let ac = [
        Huff::new(&AC_LUMA_BITS, &AC_LUMA_VALS),
        Huff::new(&AC_CHROMA_BITS, &AC_CHROMA_VALS),
    ];
    let mut bits = Bits { out, acc: 0, n: 0 };
    let mut pred = [0i32; 3];
    for by in (0..height).step_by(8) {
        for bx in (0..width).step_by(8) {
            // The block's three planes, level-shifted (JFIF full-range BT.601,
            // in 16.16 fixed point).
            let mut planes = [[0i64; 64]; 3];
            for y in 0..8 {
                for x in 0..8 {
                    let (r, g, b) = rgb((bx + x).min(width - 1), (by + y).min(height - 1));
                    let (r, g, b) = (i64::from(r), i64::from(g), i64::from(b));
                    let i = (y * 8 + x) as usize;
                    planes[0][i] = ((19595 * r + 38470 * g + 7471 * b + 32768) >> 16) - 128;
                    planes[1][i] =
                        ((-11059 * r - 21709 * g + 32768 * b + 32768) >> 16).clamp(-128, 127);
                    planes[2][i] =
                        ((32768 * r - 27439 * g - 5329 * b + 32768) >> 16).clamp(-128, 127);
                }
            }
            for (c, plane) in planes.iter().enumerate() {
                let t = usize::from(c != 0);
                let mut coef = [0i32; 64];
                for v in 0..8 {
                    for u in 0..8 {
                        let mut sum = 0i64;
                        for y in 0..8 {
                            let mut row = 0i64;
                            for x in 0..8 {
                                row += COS[u][x] * plane[y * 8 + x];
                            }
                            sum += COS[v][y] * row;
                        }
                        // F = sum / (4 · 8192²), then divided by the step.
                        let q = i64::from(quant[t][v * 8 + u]) * 4 * 8192 * 8192;
                        let r = if sum >= 0 {
                            (sum + q / 2) / q
                        } else {
                            -((-sum + q / 2) / q)
                        };
                        coef[v * 8 + u] = r as i32;
                    }
                }
                let diff = coef[0] - pred[c];
                pred[c] = coef[0];
                let (size, extra) = category(diff);
                let (code, len) = dc[t].code[usize::from(size)];
                bits.put(code, len);
                if size > 0 {
                    bits.put(extra, size);
                }
                let mut run = 0u8;
                for &z in &ZIGZAG[1..] {
                    let v = coef[z];
                    if v == 0 {
                        run += 1;
                        continue;
                    }
                    while run > 15 {
                        let (code, len) = ac[t].code[0xf0];
                        bits.put(code, len);
                        run -= 16;
                    }
                    let (size, extra) = category(v);
                    let (code, len) = ac[t].code[usize::from((run << 4) | size)];
                    bits.put(code, len);
                    bits.put(extra, size);
                    run = 0;
                }
                if run > 0 {
                    let (code, len) = ac[t].code[0];
                    bits.put(code, len);
                }
            }
        }
    }
    bits.flush();
    let mut out = bits.out;
    out.extend_from_slice(&[0xff, 0xd9]);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_frame_has_the_markers_a_decoder_needs_and_is_deterministic() {
        let img = |x: u32, y: u32| ((x * 16) as u8, (y * 16) as u8, 128);
        let a = encode(16, 16, 75, img);
        let b = encode(16, 16, 75, img);
        assert_eq!(a, b);
        assert_eq!(&a[..2], &[0xff, 0xd8]);
        assert_eq!(&a[a.len() - 2..], &[0xff, 0xd9]);
        assert!(
            a.windows(2).any(|w| w == [0xff, 0xc0]),
            "a baseline frame header"
        );
        assert!(a.windows(2).any(|w| w == [0xff, 0xda]), "a scan");
    }

    #[test]
    fn categories_follow_table_f1() {
        assert_eq!(category(0), (0, 0));
        assert_eq!(category(1), (1, 1));
        assert_eq!(category(-1), (1, 0));
        assert_eq!(category(-3), (2, 0));
        assert_eq!(category(255), (8, 255));
    }
}
