//! The ROMs' CRC, MD5 and SHA routines.
//!
//! * CRC: `crc32_le`/`_be`, `crc16_*`, `crc8_*` and `esp_crc8`, with the
//!   polynomials and the "`~` before and after" convention `esp_rom_crc.h`
//!   documents (CRC-32 0x04c11db7, CRC16-CCITT 0x1021, CRC-8 0x07; `_le` is
//!   the reflected form).
//! * MD5 (RFC 1321): `MD5Init`/`MD5Update`/`MD5Final` and their
//!   `esp_rom_md5_*` names, on the context `esp_rom_md5.h` lays out —
//!   `buf[4]` the state, `bits[2]` the length in bits, `in[64]` the pending
//!   block.
//! * SHA (FIPS 180-4): `ets_sha_init`/`update`/`finish`. On the S3 the whole
//!   computation lives in the caller's `SHA_CTX` (`esp32s3/rom/sha.h`: type
//!   at 4, `state[16]` at 8, `buffer[128]` at 72, `total_bits[4]` at 200); the
//!   ESP32's `SHA_CTX` has room only for a start flag and the length, the
//!   ROM keeping the chaining state in the accelerator, so this model keeps
//!   it in [`RomState`](super::RomState).

use alloc::vec::Vec;

use super::libc::bytes;
use super::{Func, Rom};
use crate::cpu::xtensa::native::{NativeCall, Outcome};
use crate::dev::esp32::Chip;
use crate::dev::esp32::sha::{sha1_compress, sha256_compress, sha512_compress};

pub(super) fn functions(t: &mut Vec<(&'static str, Func)>) {
    t.extend_from_slice(&[
        ("crc32_le", crc32_le as Func),
        ("crc32_be", crc32_be),
        ("crc16_le", crc16_le),
        ("crc16_be", crc16_be),
        ("crc8_le", crc8_le),
        ("crc8_be", crc8_be),
        ("esp_crc8", esp_crc8),
        ("MD5Init", md5_init),
        ("MD5Update", md5_update),
        ("MD5Final", md5_final),
        ("esp_rom_md5_init", md5_init),
        ("esp_rom_md5_update", md5_update),
        ("esp_rom_md5_final", md5_final),
        ("ets_sha_enable", nop),
        ("ets_sha_disable", nop),
        ("ets_sha_init", sha_init),
        ("ets_sha_starts", sha_starts),
        ("ets_sha_update", sha_update),
        ("ets_sha_finish", sha_finish),
    ]);
}

fn nop(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    c.ret(0);
    Outcome::Done
}

// ---------------------------------------------------------------------------
// CRC
// ---------------------------------------------------------------------------

/// A bitwise CRC of `width` bits over `data`, reflected or not.
pub(super) fn crc(width: u32, poly: u32, init: u32, reflected: bool, data: &[u8]) -> u32 {
    let mask = if width == 32 {
        u32::MAX
    } else {
        (1 << width) - 1
    };
    let mut r = init & mask;
    if reflected {
        let rpoly = poly.reverse_bits() >> (32 - width);
        for &b in data {
            r ^= u32::from(b);
            for _ in 0..8 {
                r = if r & 1 != 0 { (r >> 1) ^ rpoly } else { r >> 1 };
            }
        }
    } else {
        let top = 1 << (width - 1);
        for &b in data {
            r ^= u32::from(b) << (width - 8);
            for _ in 0..8 {
                r = if r & top != 0 {
                    (r << 1) ^ poly
                } else {
                    r << 1
                };
            }
            r &= mask;
        }
    }
    r & mask
}

fn crc_call(c: &mut NativeCall<'_, '_>, width: u32, poly: u32, reflected: bool) -> Outcome {
    let (init, buf, len) = (c.arg(0), c.arg(1), c.arg(2));
    let data = bytes(c, buf, len.min(1 << 24));
    let mask = if width == 32 {
        u32::MAX
    } else {
        (1 << width) - 1
    };
    let r = !crc(width, poly, !init & mask, reflected, &data) & mask;
    c.ret(r);
    Outcome::Done
}

fn crc32_le(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    crc_call(c, 32, 0x04c1_1db7, true)
}
fn crc32_be(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    crc_call(c, 32, 0x04c1_1db7, false)
}
fn crc16_le(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    crc_call(c, 16, 0x1021, true)
}
fn crc16_be(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    crc_call(c, 16, 0x1021, false)
}
fn crc8_le(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    crc_call(c, 8, 0x07, true)
}
fn crc8_be(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    crc_call(c, 8, 0x07, false)
}

/// `esp_crc8(p, len)`: the MAC address check byte — the Dallas/Maxim CRC-8
/// (reflected polynomial 0x8c, initial 0), as `esp_rom_efuse_mac_address_crc8`
/// documents it being used against the eFuse MAC CRC.
fn esp_crc8(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (p, len) = (c.arg(0), c.arg(1));
    let data = bytes(c, p, len.min(4096));
    c.ret(crc(8, 0x31, 0, true, &data));
    Outcome::Done
}

// ---------------------------------------------------------------------------
// MD5 (RFC 1321)
// ---------------------------------------------------------------------------

const MD5_INIT: [u32; 4] = [0x6745_2301, 0xefcd_ab89, 0x98ba_dcfe, 0x1032_5476];

/// RFC 1321 §3.4's per-round shifts and the sine table `T[i] = floor(2^32 ×
/// |sin(i + 1)|)`.
const MD5_S: [u32; 64] = [
    7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 5, 9, 14, 20, 5, 9, 14, 20, 5, 9,
    14, 20, 5, 9, 14, 20, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 6, 10, 15,
    21, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21,
];
const MD5_T: [u32; 64] = [
    0xd76a_a478,
    0xe8c7_b756,
    0x2420_70db,
    0xc1bd_ceee,
    0xf57c_0faf,
    0x4787_c62a,
    0xa830_4613,
    0xfd46_9501,
    0x6980_98d8,
    0x8b44_f7af,
    0xffff_5bb1,
    0x895c_d7be,
    0x6b90_1122,
    0xfd98_7193,
    0xa679_438e,
    0x49b4_0821,
    0xf61e_2562,
    0xc040_b340,
    0x265e_5a51,
    0xe9b6_c7aa,
    0xd62f_105d,
    0x0244_1453,
    0xd8a1_e681,
    0xe7d3_fbc8,
    0x21e1_cde6,
    0xc337_07d6,
    0xf4d5_0d87,
    0x455a_14ed,
    0xa9e3_e905,
    0xfcef_a3f8,
    0x676f_02d9,
    0x8d2a_4c8a,
    0xfffa_3942,
    0x8771_f681,
    0x6d9d_6122,
    0xfde5_380c,
    0xa4be_ea44,
    0x4bde_cfa9,
    0xf6bb_4b60,
    0xbebf_bc70,
    0x289b_7ec6,
    0xeaa1_27fa,
    0xd4ef_3085,
    0x0488_1d05,
    0xd9d4_d039,
    0xe6db_99e5,
    0x1fa2_7cf8,
    0xc4ac_5665,
    0xf429_2244,
    0x432a_ff97,
    0xab94_23a7,
    0xfc93_a039,
    0x655b_59c3,
    0x8f0c_cc92,
    0xffef_f47d,
    0x8584_5dd1,
    0x6fa8_7e4f,
    0xfe2c_e6e0,
    0xa301_4314,
    0x4e08_11a1,
    0xf753_7e82,
    0xbd3a_f235,
    0x2ad7_d2bb,
    0xeb86_d391,
];

pub(super) fn md5_block(h: &mut [u32; 4], block: &[u8]) {
    let mut x = [0u32; 16];
    for (i, w) in x.iter_mut().enumerate() {
        *w = u32::from_le_bytes([
            block[4 * i],
            block[4 * i + 1],
            block[4 * i + 2],
            block[4 * i + 3],
        ]);
    }
    let [mut a, mut b, mut c, mut d] = *h;
    for i in 0..64 {
        let (f, g) = match i / 16 {
            0 => ((b & c) | (!b & d), i),
            1 => ((d & b) | (!d & c), (5 * i + 1) % 16),
            2 => (b ^ c ^ d, (3 * i + 5) % 16),
            _ => (c ^ (b | !d), (7 * i) % 16),
        };
        let t = d;
        d = c;
        c = b;
        b = b.wrapping_add(
            a.wrapping_add(f)
                .wrapping_add(MD5_T[i])
                .wrapping_add(x[g])
                .rotate_left(MD5_S[i]),
        );
        a = t;
    }
    h[0] = h[0].wrapping_add(a);
    h[1] = h[1].wrapping_add(b);
    h[2] = h[2].wrapping_add(c);
    h[3] = h[3].wrapping_add(d);
}

/// An MD5 context as `esp_rom_md5.h` lays it out.
struct Md5 {
    h: [u32; 4],
    bits: u64,
    pending: [u8; 64],
}

impl Md5 {
    fn read(c: &mut NativeCall<'_, '_>, ctx: u32) -> Md5 {
        let raw = bytes(c, ctx, 88);
        let w = |i: usize| u32::from_le_bytes([raw[i], raw[i + 1], raw[i + 2], raw[i + 3]]);
        let mut pending = [0u8; 64];
        pending.copy_from_slice(&raw[24..88]);
        Md5 {
            h: [w(0), w(4), w(8), w(12)],
            bits: u64::from(w(16)) | (u64::from(w(20)) << 32),
            pending,
        }
    }

    fn write(&self, c: &mut NativeCall<'_, '_>, ctx: u32) {
        let mut raw = Vec::with_capacity(88);
        for v in self.h {
            raw.extend_from_slice(&v.to_le_bytes());
        }
        raw.extend_from_slice(&(self.bits as u32).to_le_bytes());
        raw.extend_from_slice(&((self.bits >> 32) as u32).to_le_bytes());
        raw.extend_from_slice(&self.pending);
        c.write_bytes(ctx, &raw);
    }

    fn update(&mut self, data: &[u8]) {
        for &b in data {
            let at = ((self.bits / 8) % 64) as usize;
            self.pending[at] = b;
            self.bits = self.bits.wrapping_add(8);
            if at == 63 {
                let block = self.pending;
                md5_block(&mut self.h, &block);
            }
        }
    }

    fn finish(&mut self) -> [u8; 16] {
        let len = self.bits;
        self.update(&[0x80]);
        while (self.bits / 8) % 64 != 56 {
            self.update(&[0]);
        }
        self.update(&len.to_le_bytes());
        let mut out = [0u8; 16];
        for (i, v) in self.h.iter().enumerate() {
            out[4 * i..4 * i + 4].copy_from_slice(&v.to_le_bytes());
        }
        out
    }
}

fn md5_init(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let ctx = c.arg(0);
    Md5 {
        h: MD5_INIT,
        bits: 0,
        pending: [0; 64],
    }
    .write(c, ctx);
    c.ret(0);
    Outcome::Done
}

fn md5_update(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (ctx, buf, len) = (c.arg(0), c.arg(1), c.arg(2));
    let mut m = Md5::read(c, ctx);
    let mut done = 0;
    while done < len {
        let k = 4096.min(len - done);
        let data = bytes(c, buf.wrapping_add(done), k);
        m.update(&data);
        done += k;
    }
    m.write(c, ctx);
    c.ret(0);
    Outcome::Done
}

/// `MD5Final(digest, ctx)`: the digest first, as the ROM's prototype has it.
fn md5_final(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (digest, ctx) = (c.arg(0), c.arg(1));
    let mut m = Md5::read(c, ctx);
    let out = m.finish();
    c.write_bytes(digest, &out);
    c.ret(0);
    Outcome::Done
}

/// MD5 of `data`, for the tests.
#[cfg(test)]
pub(super) fn md5(data: &[u8]) -> [u8; 16] {
    let mut m = Md5 {
        h: MD5_INIT,
        bits: 0,
        pending: [0; 64],
    };
    m.update(data);
    m.finish()
}

// ---------------------------------------------------------------------------
// SHA (FIPS 180-4)
// ---------------------------------------------------------------------------

/// The algorithms, by the S3's `SHA_TYPE` numbering.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Alg {
    Sha1,
    Sha224,
    Sha256,
    Sha384,
    Sha512,
    Sha512_224,
    Sha512_256,
}

impl Alg {
    fn from_s3(t: u32) -> Option<Alg> {
        Some(match t {
            0 => Alg::Sha1,
            1 => Alg::Sha224,
            2 => Alg::Sha256,
            3 => Alg::Sha384,
            4 => Alg::Sha512,
            5 => Alg::Sha512_224,
            6 => Alg::Sha512_256,
            _ => return None,
        })
    }

    /// The ESP32's `enum SHA_TYPE`: SHA1, SHA2_256, SHA2_384, SHA2_512.
    fn from_esp32(t: u32) -> Option<Alg> {
        Some(match t {
            0 => Alg::Sha1,
            1 => Alg::Sha256,
            2 => Alg::Sha384,
            3 => Alg::Sha512,
            _ => return None,
        })
    }

    fn block(self) -> usize {
        match self {
            Alg::Sha1 | Alg::Sha224 | Alg::Sha256 => 64,
            _ => 128,
        }
    }

    fn digest_len(self) -> usize {
        match self {
            Alg::Sha1 => 20,
            Alg::Sha224 | Alg::Sha512_224 => 28,
            Alg::Sha256 | Alg::Sha512_256 => 32,
            Alg::Sha384 => 48,
            Alg::Sha512 => 64,
        }
    }

    /// The initial hash value (FIPS 180-4 §5.3), as 64-bit words (the
    /// 32-bit algorithms' words zero-extended).
    fn init(self) -> [u64; 8] {
        match self {
            Alg::Sha1 => [
                0x6745_2301,
                0xefcd_ab89,
                0x98ba_dcfe,
                0x1032_5476,
                0xc3d2_e1f0,
                0,
                0,
                0,
            ],
            Alg::Sha224 => [
                0xc105_9ed8,
                0x367c_d507,
                0x3070_dd17,
                0xf70e_5939,
                0xffc0_0b31,
                0x6858_1511,
                0x64f9_8fa7,
                0xbefa_4fa4,
            ],
            Alg::Sha256 => [
                0x6a09_e667,
                0xbb67_ae85,
                0x3c6e_f372,
                0xa54f_f53a,
                0x510e_527f,
                0x9b05_688c,
                0x1f83_d9ab,
                0x5be0_cd19,
            ],
            Alg::Sha384 => [
                0xcbbb_9d5d_c105_9ed8,
                0x629a_292a_367c_d507,
                0x9159_015a_3070_dd17,
                0x152f_ecd8_f70e_5939,
                0x6733_2667_ffc0_0b31,
                0x8eb4_4a87_6858_1511,
                0xdb0c_2e0d_64f9_8fa7,
                0x47b5_481d_befa_4fa4,
            ],
            Alg::Sha512 => [
                0x6a09_e667_f3bc_c908,
                0xbb67_ae85_84ca_a73b,
                0x3c6e_f372_fe94_f82b,
                0xa54f_f53a_5f1d_36f1,
                0x510e_527f_ade6_82d1,
                0x9b05_688c_2b3e_6c1f,
                0x1f83_d9ab_fb41_bd6b,
                0x5be0_cd19_137e_2179,
            ],
            Alg::Sha512_224 => [
                0x8c3d_37c8_1954_4da2,
                0x73e1_9966_89dc_d4d6,
                0x1dfa_b7ae_32ff_9c82,
                0x679d_d514_582f_9fcf,
                0x0f6d_2b69_7bd4_4da8,
                0x77e3_6f73_04c4_8942,
                0x3f9d_85a8_6a1d_36c8,
                0x1112_e6ad_91d6_92a1,
            ],
            Alg::Sha512_256 => [
                0x2231_2194_fc2b_f72c,
                0x9f55_5fa3_c84c_64c2,
                0x2393_b86b_6f53_b151,
                0x9638_7719_5940_eabd,
                0x9666_3c6c_8445_7db0,
                0x6800_4c49_e1b4_4c1e,
                0xbe5e_1e25_5372_9c7b,
                0x0eb7_2ddc_8125_a3f0,
            ],
        }
    }

    fn compress(self, h: &mut [u64; 8], block: &[u8]) {
        match self {
            Alg::Sha1 => {
                let mut s = [0u32; 5];
                for (d, v) in s.iter_mut().zip(h.iter()) {
                    *d = *v as u32;
                }
                sha1_compress(&mut s, block);
                for (d, v) in h.iter_mut().zip(s) {
                    *d = u64::from(v);
                }
            }
            Alg::Sha224 | Alg::Sha256 => {
                let mut s = [0u32; 8];
                for (d, v) in s.iter_mut().zip(h.iter()) {
                    *d = *v as u32;
                }
                sha256_compress(&mut s, block);
                for (d, v) in h.iter_mut().zip(s) {
                    *d = u64::from(v);
                }
            }
            _ => sha512_compress(h, block),
        }
    }

    /// The digest of the state, big-endian, truncated.
    fn digest(self, h: &[u64; 8]) -> Vec<u8> {
        let mut out = Vec::new();
        match self {
            Alg::Sha1 | Alg::Sha224 | Alg::Sha256 => {
                for v in h {
                    out.extend_from_slice(&(*v as u32).to_be_bytes());
                }
            }
            _ => {
                for v in h {
                    out.extend_from_slice(&v.to_be_bytes());
                }
            }
        }
        out.truncate(self.digest_len());
        out
    }

    /// Pad and finish: `pending` the bytes not yet compressed, `total` the
    /// message length in bytes.
    fn finish(self, h: &mut [u64; 8], pending: &[u8], total: u64) -> Vec<u8> {
        let bs = self.block();
        let len_bytes = if bs == 64 { 8 } else { 16 };
        let mut tail = pending.to_vec();
        tail.push(0x80);
        while tail.len() % bs != bs - len_bytes {
            tail.push(0);
        }
        if len_bytes == 16 {
            tail.extend_from_slice(&[0; 8]);
        }
        tail.extend_from_slice(&(total.wrapping_mul(8)).to_be_bytes());
        for block in tail.chunks(bs) {
            self.compress(h, block);
        }
        self.digest(h)
    }
}

/// The S3's `SHA_CTX` offsets.
const S3_TYPE: u32 = 4;
const S3_STATE: u32 = 8;
const S3_BUFFER: u32 = 72;
const S3_TOTAL: u32 = 200;

struct S3Ctx {
    alg: Alg,
    h: [u64; 8],
    buffer: [u8; 128],
    total: u64,
}

impl S3Ctx {
    fn read(c: &mut NativeCall<'_, '_>, ctx: u32) -> Option<S3Ctx> {
        let raw = bytes(c, ctx, 216);
        let w = |i: u32| {
            let i = i as usize;
            u32::from_le_bytes([raw[i], raw[i + 1], raw[i + 2], raw[i + 3]])
        };
        let alg = Alg::from_s3(w(S3_TYPE))?;
        let mut h = [0u64; 8];
        for (i, v) in h.iter_mut().enumerate() {
            let i = i as u32;
            *v = if alg.block() == 64 {
                u64::from(w(S3_STATE + 4 * i))
            } else {
                (u64::from(w(S3_STATE + 8 * i)) << 32) | u64::from(w(S3_STATE + 8 * i + 4))
            };
        }
        let mut buffer = [0u8; 128];
        buffer.copy_from_slice(&raw[S3_BUFFER as usize..S3_BUFFER as usize + 128]);
        let total = u64::from(w(S3_TOTAL)) | (u64::from(w(S3_TOTAL + 4)) << 32);
        Some(S3Ctx {
            alg,
            h,
            buffer,
            total: total / 8,
        })
    }

    fn write(&self, c: &mut NativeCall<'_, '_>, ctx: u32) {
        let mut raw = alloc::vec![0u8; 216];
        raw[0] = 1;
        raw[S3_TYPE as usize..S3_TYPE as usize + 4]
            .copy_from_slice(&(self.alg as u32).to_le_bytes());
        for (i, v) in self.h.iter().enumerate() {
            if self.alg.block() == 64 {
                let at = S3_STATE as usize + 4 * i;
                raw[at..at + 4].copy_from_slice(&(*v as u32).to_le_bytes());
            } else {
                let at = S3_STATE as usize + 8 * i;
                raw[at..at + 4].copy_from_slice(&((*v >> 32) as u32).to_le_bytes());
                raw[at + 4..at + 8].copy_from_slice(&(*v as u32).to_le_bytes());
            }
        }
        raw[S3_BUFFER as usize..S3_BUFFER as usize + 128].copy_from_slice(&self.buffer);
        let bits = self.total.wrapping_mul(8);
        raw[S3_TOTAL as usize..S3_TOTAL as usize + 8].copy_from_slice(&bits.to_le_bytes());
        c.write_bytes(ctx, &raw);
    }

    fn update(&mut self, data: &[u8]) {
        let bs = self.alg.block() as u64;
        for &b in data {
            let at = (self.total % bs) as usize;
            self.buffer[at] = b;
            self.total = self.total.wrapping_add(1);
            if at as u64 == bs - 1 {
                let block = self.buffer;
                self.alg.compress(&mut self.h, &block[..bs as usize]);
            }
        }
    }
}

fn sha_init(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let ctx = c.arg(0);
    match rom.chip() {
        Chip::Esp32 => {
            // `ets_sha_init(ctx)`: the start flag and the length cleared.
            c.write_bytes(ctx, &[0; 20]);
            rom.with_state(|s| s.sha = None);
            c.ret(0);
        }
        Chip::Esp32S3 => {
            let Some(alg) = Alg::from_s3(c.arg(1)) else {
                c.ret(1);
                return Outcome::Done;
            };
            S3Ctx {
                alg,
                h: alg.init(),
                buffer: [0; 128],
                total: 0,
            }
            .write(c, ctx);
            c.ret(0);
        }
    }
    Outcome::Done
}

/// The S3's `ets_sha_starts(ctx, sha512_t)`: back to the initial value of
/// the context's type. SHA-512/t for any other `t` is not modelled.
fn sha_starts(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let ctx = c.arg(0);
    match S3Ctx::read(c, ctx) {
        Some(mut s) => {
            s.h = s.alg.init();
            s.total = 0;
            s.write(c, ctx);
            c.ret(0);
        }
        None => c.ret(1),
    }
    Outcome::Done
}

fn sha_update(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    match rom.chip() {
        Chip::Esp32 => {
            // `ets_sha_update(ctx, type, input, input_bits)`.
            let (_ctx, t, input, bits) = (c.arg(0), c.arg(1), c.arg(2), c.arg(3));
            let Some(alg) = Alg::from_esp32(t) else {
                c.ret(0);
                return Outcome::Done;
            };
            let data = bytes(c, input, (bits / 8).min(1 << 24));
            rom.with_state(|s| {
                let (kind, mut h, mut pending) = match s.sha.take() {
                    Some((k, h, p)) if k == t => (k, h, p),
                    _ => (t, alg.init(), Vec::new()),
                };
                // The pending buffer carries the byte count past whole
                // blocks in its first eight bytes.
                let mut count = if pending.len() >= 8 {
                    u64::from_le_bytes(pending[..8].try_into().unwrap_or([0; 8]))
                } else {
                    0
                };
                let mut buf: Vec<u8> = pending.split_off(pending.len().min(8));
                for &b in &data {
                    buf.push(b);
                    count += 1;
                    if buf.len() == alg.block() {
                        alg.compress(&mut h, &buf);
                        buf.clear();
                    }
                }
                let mut p = count.to_le_bytes().to_vec();
                p.extend_from_slice(&buf);
                s.sha = Some((kind, h, p));
            });
            c.ret(0);
        }
        Chip::Esp32S3 => {
            // `ets_sha_update(ctx, input, input_bytes, update_ctx)`.
            let (ctx, input, len) = (c.arg(0), c.arg(1), c.arg(2));
            if let Some(mut s) = S3Ctx::read(c, ctx) {
                let mut done = 0;
                while done < len {
                    let k = 4096.min(len - done);
                    let data = bytes(c, input.wrapping_add(done), k);
                    s.update(&data);
                    done += k;
                }
                s.write(c, ctx);
            }
            c.ret(0);
        }
    }
    Outcome::Done
}

fn sha_finish(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    match rom.chip() {
        Chip::Esp32 => {
            // `ets_sha_finish(ctx, type, output)`.
            let (t, out) = (c.arg(1), c.arg(2));
            let Some(alg) = Alg::from_esp32(t) else {
                c.ret(0);
                return Outcome::Done;
            };
            let digest = rom.with_state(|s| {
                let (h, pending) = match s.sha.take() {
                    Some((k, h, p)) if k == t => (h, p),
                    _ => (alg.init(), Vec::new()),
                };
                let mut h = h;
                let count = if pending.len() >= 8 {
                    u64::from_le_bytes(pending[..8].try_into().unwrap_or([0; 8]))
                } else {
                    0
                };
                let tail = pending.get(8..).unwrap_or(&[]);
                alg.finish(&mut h, tail, count)
            });
            c.write_bytes(out, &digest);
            c.ret(0);
        }
        Chip::Esp32S3 => {
            let (ctx, out) = (c.arg(0), c.arg(1));
            match S3Ctx::read(c, ctx) {
                Some(mut s) => {
                    let bs = s.alg.block() as u64;
                    let pending = s.buffer[..(s.total % bs) as usize].to_vec();
                    let digest = s.alg.finish(&mut s.h, &pending, s.total);
                    c.write_bytes(out, &digest);
                    // The ROM leaves the context finished; start it again.
                    c.write(ctx, 1, 0);
                    c.ret(0);
                }
                None => c.ret(1),
            }
        }
    }
    Outcome::Done
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn md5_matches_rfc_1321s_suite() {
        let hex = |d: [u8; 16]| {
            d.iter()
                .map(|b| alloc::format!("{b:02x}"))
                .collect::<String>()
        };
        assert_eq!(hex(md5(b"")), "d41d8cd98f00b204e9800998ecf8427e");
        assert_eq!(hex(md5(b"abc")), "900150983cd24fb0d6963f7d28e17f72");
        assert_eq!(
            hex(md5(
                b"12345678901234567890123456789012345678901234567890123456789012345678901234567890"
            )),
            "57edf4a22be3c955ac49da2e2107b67a"
        );
    }

    #[test]
    fn crcs_match_their_check_values() {
        // The check value of each catalogued CRC over "123456789".
        let d = b"123456789";
        assert_eq!(!crc(32, 0x04c1_1db7, !0, true, d), 0xcbf4_3926, "CRC-32");
        assert_eq!(crc(16, 0x1021, 0xffff, false, d), 0x29b1, "CCITT-FALSE");
        assert_eq!(crc(8, 0x07, 0, false, d), 0xf4, "CRC-8");
        assert_eq!(crc(8, 0x31, 0, true, d), 0xa1, "MAXIM");
    }

    #[test]
    fn sha_pads_as_fips_180_4_says() {
        let mut h = Alg::Sha256.init();
        let d = Alg::Sha256.finish(&mut h, b"abc", 3);
        assert_eq!(d[..4], [0xba, 0x78, 0x16, 0xbf]);
        let mut h = Alg::Sha1.init();
        let d = Alg::Sha1.finish(&mut h, b"abc", 3);
        assert_eq!(d[..4], [0xa9, 0x99, 0x3e, 0x36]);
        let mut h = Alg::Sha512.init();
        let d = Alg::Sha512.finish(&mut h, b"abc", 3);
        assert_eq!(d[..4], [0xdd, 0xaf, 0x35, 0xa1]);
    }

    use alloc::string::String;
}
