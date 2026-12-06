//! The SHA accelerator of the ESP32 (`0x3ff03000`) and the ESP32-S3
//! (`0x6003b000`), one class for both: the `chip` property picks the layout.
//!
//! **ESP32** — TRM v5.9 chapter 16 (SHA Accelerator), offsets from
//! `soc/hwcrypto_reg.h`:
//!
//! * `SHA_TEXT_0..31` (`0x00`-`0x7c`) hold one message block — sixteen
//!   words for SHA-1 and SHA-256, thirty-two for SHA-384 and SHA-512 — each
//!   register being one FIPS 180-4 word, leftmost first (§16.3.1); a 64-bit
//!   word is two registers, high half first.
//! * Each algorithm has its own `START`/`CONTINUE`/`LOAD`/`BUSY` quartet at
//!   `0x80` (SHA-1), `0x90` (SHA-256), `0xa0` (SHA-384) and `0xb0` (SHA-512),
//!   and here its own chaining state, which the guest never sees directly.
//!   `START` begins a hash from the standard initial value with the block in
//!   `SHA_TEXT`; `CONTINUE` folds in the next block; `LOAD` copies the digest
//!   into `SHA_TEXT_0..` (5, 8, 12 or 16 words), where software reads it
//!   (§16.3.3). Padding is software's job, as on silicon.
//!
//! **ESP32-S3** — TRM v1.8 chapter 18 (SHA Accelerator), Typical SHA mode
//! (§18.4.2.1), offsets from `soc/hwcrypto_reg.h`:
//!
//! * `SHA_MODE` (`0x00`) picks one of eight algorithms (Table 18.3-2):
//!   SHA-1, SHA-224, SHA-256, SHA-384, SHA-512, SHA-512/224, SHA-512/256 and
//!   SHA-512/t.
//! * `SHA_M_0..31` (`0x80`-`0xfc`) take the block and `SHA_H_0..15`
//!   (`0x40`-`0x7c`) are the chaining state itself, readable and writable,
//!   which is what makes interleaved hashing work: `START` hashes the block
//!   from the hardware initial value, `CONTINUE` hashes it from whatever
//!   `SHA_H` holds. Both lay their bytes out in memory order — byte `i` of
//!   the block or digest is lane `i % 4` of register `i / 4` — so software
//!   copies words straight from a buffer, as the DMA path (which reads bytes
//!   from memory) requires.
//! * SHA-512/t: `START` in mode 7 derives the initial value from
//!   `SHA_T_STRING` and `SHA_T_LENGTH` — one SHA-512 compression of the
//!   padded string `"SHA-512/t"`, from SHA-512's initial value XORed with
//!   `0xa5` bytes (§18.4.1.3, FIPS 180-4 §5.3.6) — and leaves it in `SHA_H`;
//!   the blocks then follow with `CONTINUE`.
//! * `SHA_BUSY` always reads 0. `SHA_DATE` resets to `0x20190402`.
//!
//! **Timing**: a write that starts an operation finishes it before the write
//! returns, so `BUSY` is never seen set.
//!
//! **Not modelled**: the S3's DMA-SHA mode (`SHA_DMA_START`,
//! `SHA_DMA_CONTINUE`, `SHA_DMA_BLOCK_NUM`) — those registers are stored or
//! ignored and start nothing — and with it the S3's only interrupt source,
//! so `irq` stays low on both parts (the ESP32 block has no interrupt at
//! all). Neither are the HMAC and Digital Signature blocks that borrow the
//! engine on the S3.
//!
//! The two parts' byte orders were confirmed against ESP-IDF v5.2's
//! `hal/esp32/include/hal/sha_ll.h` and `hal/esp32s3/include/hal/sha_ll.h`
//! (Copyright 2020-2023 Espressif Systems (Shanghai) CO LTD, Apache-2.0),
//! read for which way the words go and nothing else.
//!
//! The compression functions are written here from FIPS 180-4 §6.1.2,
//! §6.2.2 and §6.4.2 rather than taken from `purecrypto`, whose hashers keep
//! their chaining state private: this block exposes that state as registers.
//! The tests check them against `purecrypto` and FIPS 180-4's examples.

use alloc::boxed::Box;
use alloc::sync::Arc;
use core::fmt;

use super::{Block, Chip, OutPin, Window, merge};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{MemOps, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::WireSource;
use crate::machine::Instance;

/// The class name.
pub const CLASS_NAME: &str = "esp32.sha";

const STATE_VERSION: u32 = 1;

/// The register window.
pub const WINDOW_LEN: u64 = 0x1000;

/// Registers modelled: everything below `0x100`.
const WORDS: usize = 64;

/// ESP32: `SHA_TEXT_0_REG`.
pub const ESP32_TEXT: u32 = 0x00;
/// ESP32: `SHA_1_START_REG`; the other algorithms follow at `0x10` steps.
pub const ESP32_SHA1_START: u32 = 0x80;

/// ESP32-S3: `SHA_MODE_REG`.
pub const S3_MODE: u32 = 0x00;
/// ESP32-S3: `SHA_T_STRING_REG`.
pub const S3_T_STRING: u32 = 0x04;
/// ESP32-S3: `SHA_T_LENGTH_REG`.
pub const S3_T_LENGTH: u32 = 0x08;
const S3_DMA_BLOCK_NUM: u32 = 0x0c;
/// ESP32-S3: `SHA_START_REG`.
pub const S3_START: u32 = 0x10;
/// ESP32-S3: `SHA_CONTINUE_REG`.
pub const S3_CONTINUE: u32 = 0x14;
/// ESP32-S3: `SHA_BUSY_REG`.
pub const S3_BUSY: u32 = 0x18;
const S3_DMA_START: u32 = 0x1c;
const S3_DMA_CONTINUE: u32 = 0x20;
const S3_INT_CLEAR: u32 = 0x24;
const S3_INT_ENA: u32 = 0x28;
const S3_DATE: u32 = 0x2c;
/// ESP32-S3: `SHA_H_0_REG`.
pub const S3_H: u32 = 0x40;
/// ESP32-S3: `SHA_M_0_REG`.
pub const S3_M: u32 = 0x80;
const S3_DATE_RESET: u32 = 0x2019_0402;

/// The algorithms, by the S3's `SHA_MODE` numbering.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Alg {
    Sha1,
    Sha224,
    Sha256,
    Sha384,
    Sha512,
    Sha512_224,
    Sha512_256,
    Sha512T,
}

impl Alg {
    fn from_mode(mode: u32) -> Alg {
        match mode & 7 {
            0 => Alg::Sha1,
            1 => Alg::Sha224,
            2 => Alg::Sha256,
            3 => Alg::Sha384,
            4 => Alg::Sha512,
            5 => Alg::Sha512_224,
            6 => Alg::Sha512_256,
            _ => Alg::Sha512T,
        }
    }

    /// Whether the algorithm runs on 64-bit words and 128-byte blocks.
    const fn wide(self) -> bool {
        !matches!(self, Alg::Sha1 | Alg::Sha224 | Alg::Sha256)
    }

    /// Registers of chaining state: what `SHA_H` holds on the S3.
    const fn state_words(self) -> usize {
        match self {
            Alg::Sha1 => 5,
            Alg::Sha224 | Alg::Sha256 => 8,
            _ => 16,
        }
    }

    /// The initial hash value H(0), FIPS 180-4 §5.3; 32-bit algorithms use
    /// the low halves. SHA-512/t has none of its own (it is derived).
    fn iv(self) -> [u64; 8] {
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
            Alg::Sha512 | Alg::Sha512T => SHA512_IV,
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
                0x9628_3ee2_a88e_ffe3,
                0xbe5e_1e25_5386_3992,
                0x2b01_99fc_2c85_b8aa,
                0x0eb7_2ddc_81c5_2ca2,
            ],
        }
    }

    /// Fold one block into `h`.
    fn compress(self, h: &mut [u64; 8], block: &[u8]) {
        match self {
            Alg::Sha1 => {
                let mut s: [u32; 5] = core::array::from_fn(|i| h[i] as u32);
                sha1_compress(&mut s, block);
                for (d, v) in h.iter_mut().zip(s) {
                    *d = u64::from(v);
                }
            }
            Alg::Sha224 | Alg::Sha256 => {
                let mut s: [u32; 8] = core::array::from_fn(|i| h[i] as u32);
                sha256_compress(&mut s, block);
                for (d, v) in h.iter_mut().zip(s) {
                    *d = u64::from(v);
                }
            }
            _ => sha512_compress(h, block),
        }
    }
}

const SHA512_IV: [u64; 8] = [
    0x6a09_e667_f3bc_c908,
    0xbb67_ae85_84ca_a73b,
    0x3c6e_f372_fe94_f82b,
    0xa54f_f53a_5f1d_36f1,
    0x510e_527f_ade6_82d1,
    0x9b05_688c_2b3e_6c1f,
    0x1f83_d9ab_fb41_bd6b,
    0x5be0_cd19_137e_2179,
];

/// SHA-1's compression, FIPS 180-4 §6.1.2.
pub(super) fn sha1_compress(h: &mut [u32; 5], block: &[u8]) {
    let mut w = [0u32; 80];
    for (t, c) in block.as_chunks::<4>().0.iter().take(16).enumerate() {
        w[t] = u32::from_be_bytes(*c);
    }
    for t in 16..80 {
        w[t] = (w[t - 3] ^ w[t - 8] ^ w[t - 14] ^ w[t - 16]).rotate_left(1);
    }
    let [mut a, mut b, mut c, mut d, mut e] = *h;
    for (t, &wt) in w.iter().enumerate() {
        let (f, k) = match t {
            0..=19 => ((b & c) ^ (!b & d), 0x5a82_7999),
            20..=39 => (b ^ c ^ d, 0x6ed9_eba1),
            40..=59 => ((b & c) ^ (b & d) ^ (c & d), 0x8f1b_bcdc),
            _ => (b ^ c ^ d, 0xca62_c1d6),
        };
        let tmp = a
            .rotate_left(5)
            .wrapping_add(f)
            .wrapping_add(e)
            .wrapping_add(k)
            .wrapping_add(wt);
        e = d;
        d = c;
        c = b.rotate_left(30);
        b = a;
        a = tmp;
    }
    for (x, v) in h.iter_mut().zip([a, b, c, d, e]) {
        *x = x.wrapping_add(v);
    }
}

/// SHA-256's constants, FIPS 180-4 §4.2.2.
const K256: [u32; 64] = [
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
];

/// SHA-256's compression, FIPS 180-4 §6.2.2.
pub(super) fn sha256_compress(h: &mut [u32; 8], block: &[u8]) {
    let mut w = [0u32; 64];
    for (t, c) in block.as_chunks::<4>().0.iter().take(16).enumerate() {
        w[t] = u32::from_be_bytes(*c);
    }
    for t in 16..64 {
        let s0 = w[t - 15].rotate_right(7) ^ w[t - 15].rotate_right(18) ^ (w[t - 15] >> 3);
        let s1 = w[t - 2].rotate_right(17) ^ w[t - 2].rotate_right(19) ^ (w[t - 2] >> 10);
        w[t] = s1
            .wrapping_add(w[t - 7])
            .wrapping_add(s0)
            .wrapping_add(w[t - 16]);
    }
    let mut v = *h;
    for (&k, &wt) in K256.iter().zip(&w) {
        let [a, b, c, d, e, f, g, hh] = v;
        let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
        let ch = (e & f) ^ (!e & g);
        let t1 = hh
            .wrapping_add(s1)
            .wrapping_add(ch)
            .wrapping_add(k)
            .wrapping_add(wt);
        let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
        let maj = (a & b) ^ (a & c) ^ (b & c);
        let t2 = s0.wrapping_add(maj);
        v = [t1.wrapping_add(t2), a, b, c, d.wrapping_add(t1), e, f, g];
    }
    for (x, y) in h.iter_mut().zip(v) {
        *x = x.wrapping_add(y);
    }
}

/// SHA-512's constants, FIPS 180-4 §4.2.3.
const K512: [u64; 80] = [
    0x428a2f98d728ae22,
    0x7137449123ef65cd,
    0xb5c0fbcfec4d3b2f,
    0xe9b5dba58189dbbc,
    0x3956c25bf348b538,
    0x59f111f1b605d019,
    0x923f82a4af194f9b,
    0xab1c5ed5da6d8118,
    0xd807aa98a3030242,
    0x12835b0145706fbe,
    0x243185be4ee4b28c,
    0x550c7dc3d5ffb4e2,
    0x72be5d74f27b896f,
    0x80deb1fe3b1696b1,
    0x9bdc06a725c71235,
    0xc19bf174cf692694,
    0xe49b69c19ef14ad2,
    0xefbe4786384f25e3,
    0x0fc19dc68b8cd5b5,
    0x240ca1cc77ac9c65,
    0x2de92c6f592b0275,
    0x4a7484aa6ea6e483,
    0x5cb0a9dcbd41fbd4,
    0x76f988da831153b5,
    0x983e5152ee66dfab,
    0xa831c66d2db43210,
    0xb00327c898fb213f,
    0xbf597fc7beef0ee4,
    0xc6e00bf33da88fc2,
    0xd5a79147930aa725,
    0x06ca6351e003826f,
    0x142929670a0e6e70,
    0x27b70a8546d22ffc,
    0x2e1b21385c26c926,
    0x4d2c6dfc5ac42aed,
    0x53380d139d95b3df,
    0x650a73548baf63de,
    0x766a0abb3c77b2a8,
    0x81c2c92e47edaee6,
    0x92722c851482353b,
    0xa2bfe8a14cf10364,
    0xa81a664bbc423001,
    0xc24b8b70d0f89791,
    0xc76c51a30654be30,
    0xd192e819d6ef5218,
    0xd69906245565a910,
    0xf40e35855771202a,
    0x106aa07032bbd1b8,
    0x19a4c116b8d2d0c8,
    0x1e376c085141ab53,
    0x2748774cdf8eeb99,
    0x34b0bcb5e19b48a8,
    0x391c0cb3c5c95a63,
    0x4ed8aa4ae3418acb,
    0x5b9cca4f7763e373,
    0x682e6ff3d6b2b8a3,
    0x748f82ee5defb2fc,
    0x78a5636f43172f60,
    0x84c87814a1f0ab72,
    0x8cc702081a6439ec,
    0x90befffa23631e28,
    0xa4506cebde82bde9,
    0xbef9a3f7b2c67915,
    0xc67178f2e372532b,
    0xca273eceea26619c,
    0xd186b8c721c0c207,
    0xeada7dd6cde0eb1e,
    0xf57d4f7fee6ed178,
    0x06f067aa72176fba,
    0x0a637dc5a2c898a6,
    0x113f9804bef90dae,
    0x1b710b35131c471b,
    0x28db77f523047d84,
    0x32caab7b40c72493,
    0x3c9ebe0a15c9bebc,
    0x431d67c49c100d4c,
    0x4cc5d4becb3e42b6,
    0x597f299cfc657e2a,
    0x5fcb6fab3ad6faec,
    0x6c44198c4a475817,
];

/// SHA-512's compression, FIPS 180-4 §6.4.2.
pub(super) fn sha512_compress(h: &mut [u64; 8], block: &[u8]) {
    let mut w = [0u64; 80];
    for (t, c) in block.as_chunks::<8>().0.iter().take(16).enumerate() {
        w[t] = u64::from_be_bytes(*c);
    }
    for t in 16..80 {
        let s0 = w[t - 15].rotate_right(1) ^ w[t - 15].rotate_right(8) ^ (w[t - 15] >> 7);
        let s1 = w[t - 2].rotate_right(19) ^ w[t - 2].rotate_right(61) ^ (w[t - 2] >> 6);
        w[t] = s1
            .wrapping_add(w[t - 7])
            .wrapping_add(s0)
            .wrapping_add(w[t - 16]);
    }
    let mut v = *h;
    for (&k, &wt) in K512.iter().zip(&w) {
        let [a, b, c, d, e, f, g, hh] = v;
        let s1 = e.rotate_right(14) ^ e.rotate_right(18) ^ e.rotate_right(41);
        let ch = (e & f) ^ (!e & g);
        let t1 = hh
            .wrapping_add(s1)
            .wrapping_add(ch)
            .wrapping_add(k)
            .wrapping_add(wt);
        let s0 = a.rotate_right(28) ^ a.rotate_right(34) ^ a.rotate_right(39);
        let maj = (a & b) ^ (a & c) ^ (b & c);
        let t2 = s0.wrapping_add(maj);
        v = [t1.wrapping_add(t2), a, b, c, d.wrapping_add(t1), e, f, g];
    }
    for (x, y) in h.iter_mut().zip(v) {
        *x = x.wrapping_add(y);
    }
}

/// The chaining state as 32-bit words, most significant first: one per
/// word for SHA-1/224/256, two (high, low) per word for the wide ones.
fn state_to_words(alg: Alg, h: &[u64; 8], out: &mut [u32]) {
    if alg.wide() {
        for (pair, v) in out.as_chunks_mut::<2>().0.iter_mut().zip(h) {
            pair[0] = (v >> 32) as u32;
            pair[1] = *v as u32;
        }
    } else {
        for (o, v) in out.iter_mut().zip(h) {
            *o = *v as u32;
        }
    }
}

/// The inverse of [`state_to_words`].
fn words_to_state(alg: Alg, words: &[u32]) -> [u64; 8] {
    let mut h = [0u64; 8];
    if alg.wide() {
        for (v, pair) in h.iter_mut().zip(words.as_chunks::<2>().0) {
            *v = u64::from(pair[0]) << 32 | u64::from(pair[1]);
        }
    } else {
        for (v, w) in h.iter_mut().zip(words) {
            *v = u64::from(*w);
        }
    }
    h
}

/// The ESP32's four algorithms, by control-register group.
const ESP32_ALGS: [Alg; 4] = [Alg::Sha1, Alg::Sha256, Alg::Sha384, Alg::Sha512];

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// The register file below `0x100`, by word.
    words: [u32; WORDS],
    /// ESP32: each algorithm's hidden chaining state (unused on the S3,
    /// whose state is `SHA_H`).
    engines: [[u64; 8]; 4],
}

impl State {
    fn reset(chip: Chip) -> State {
        let mut s = State {
            words: [0; WORDS],
            engines: [[0; 8]; 4],
        };
        if chip == Chip::Esp32S3 {
            s.words[(S3_DATE / 4) as usize] = S3_DATE_RESET;
        }
        s
    }

    /// ESP32: the block in `SHA_TEXT`, as bytes.
    fn esp32_block(&self, alg: Alg) -> [u8; 128] {
        let n = if alg.wide() { 32 } else { 16 };
        let mut b = [0u8; 128];
        for (i, w) in self.words[..n].iter().enumerate() {
            b[4 * i..4 * i + 4].copy_from_slice(&w.to_be_bytes());
        }
        b
    }

    /// ESP32: a write to one of the control groups.
    fn esp32_control(&mut self, offset: u32) {
        let group = ((offset - ESP32_SHA1_START) / 0x10) as usize;
        let alg = ESP32_ALGS[group];
        match offset & 0xc {
            0x0 => {
                let block = self.esp32_block(alg);
                let mut h = alg.iv();
                alg.compress(&mut h, &block);
                self.engines[group] = h;
            }
            0x4 => {
                let block = self.esp32_block(alg);
                alg.compress(&mut self.engines[group], &block);
            }
            0x8 => {
                let n = match alg {
                    Alg::Sha1 => 5,
                    Alg::Sha256 => 8,
                    Alg::Sha384 => 12,
                    _ => 16,
                };
                let mut out = [0u32; 16];
                state_to_words(alg, &self.engines[group], &mut out);
                self.words[..n].copy_from_slice(&out[..n]);
            }
            _ => {}
        }
    }

    /// S3: the block in `SHA_M`, as bytes in memory order.
    fn s3_block(&self) -> [u8; 128] {
        let mut b = [0u8; 128];
        let m = (S3_M / 4) as usize;
        for (i, w) in self.words[m..m + 32].iter().enumerate() {
            b[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
        }
        b
    }

    /// S3: `SHA_H` as FIPS words.
    fn s3_state(&self, alg: Alg) -> [u64; 8] {
        let h = (S3_H / 4) as usize;
        let words: [u32; 16] = core::array::from_fn(|i| self.words[h + i].swap_bytes());
        words_to_state(alg, &words[..alg.state_words()])
    }

    /// S3: write the state back into `SHA_H`.
    fn set_s3_state(&mut self, alg: Alg, state: &[u64; 8]) {
        let mut words = [0u32; 16];
        state_to_words(alg, state, &mut words);
        let h = (S3_H / 4) as usize;
        let n = alg.state_words();
        for (d, w) in self.words[h..h + n].iter_mut().zip(&words[..n]) {
            *d = w.swap_bytes();
        }
    }

    /// S3: the SHA-512/t initial value from `SHA_T_STRING` and
    /// `SHA_T_LENGTH` (§18.4.1.3): `"SHA-512/"`, the string word holding the
    /// digits of t and the padding bit, and the message length in bits.
    fn s3_t_iv(&self) -> [u64; 8] {
        let mut block = [0u8; 128];
        block[..8].copy_from_slice(b"SHA-512/");
        block[8..12].copy_from_slice(&self.words[(S3_T_STRING / 4) as usize].to_be_bytes());
        let len = u64::from(self.words[(S3_T_LENGTH / 4) as usize]);
        block[120..].copy_from_slice(&len.to_be_bytes());
        let mut h = SHA512_IV.map(|v| v ^ 0xa5a5_a5a5_a5a5_a5a5);
        sha512_compress(&mut h, &block);
        h
    }

    /// S3: `SHA_START` (`cont` false) or `SHA_CONTINUE` (true).
    fn s3_run(&mut self, cont: bool) {
        let alg = Alg::from_mode(self.words[(S3_MODE / 4) as usize]);
        let h = if cont {
            let mut h = self.s3_state(alg);
            alg.compress(&mut h, &self.s3_block());
            h
        } else if alg == Alg::Sha512T {
            self.s3_t_iv()
        } else {
            let mut h = alg.iv();
            alg.compress(&mut h, &self.s3_block());
            h
        };
        self.set_s3_state(alg, &h);
    }
}

struct Regs {
    chip: Chip,
    state: Mutex<State>,
    irq: OutPin,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs")
            .field("chip", &self.chip)
            .finish_non_exhaustive()
    }
}

impl Regs {
    /// Drive `irq`. Only DMA-SHA (not modelled) raises the S3's interrupt,
    /// so this is low; kept so the port behaves like every other output.
    fn refresh(&self) {
        self.irq.drive(false);
    }
}

impl Block for Regs {
    fn read(&self, offset: u32, _debug: bool) -> u32 {
        // No read here has a side effect, so a debugger read is a plain one.
        let i = (offset / 4) as usize;
        if i >= WORDS {
            return 0;
        }
        let s = self.state.lock();
        match self.chip {
            Chip::Esp32 => {
                if offset < ESP32_SHA1_START {
                    s.words[i]
                } else {
                    // START/CONTINUE/LOAD are write-only; BUSY is never set.
                    0
                }
            }
            Chip::Esp32S3 => match offset {
                S3_START | S3_CONTINUE | S3_BUSY | S3_DMA_START | S3_DMA_CONTINUE
                | S3_INT_CLEAR => 0,
                _ => s.words[i],
            },
        }
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        let i = (offset / 4) as usize;
        if i >= WORDS {
            return;
        }
        let go = value & mask & 1 != 0;
        let mut s = self.state.lock();
        match self.chip {
            Chip::Esp32 => {
                if offset < ESP32_SHA1_START {
                    s.words[i] = merge(s.words[i], value, mask);
                } else if go && offset < ESP32_SHA1_START + 0x10 * ESP32_ALGS.len() as u32 {
                    // Four control groups; past them (BUSY and the rest) a
                    // write does nothing.
                    s.esp32_control(offset);
                }
            }
            Chip::Esp32S3 => {
                let field = match offset {
                    S3_MODE => 0x7,
                    S3_T_LENGTH => 0x7f,
                    S3_DMA_BLOCK_NUM => 0x3f,
                    S3_INT_ENA => 0x1,
                    S3_DATE => 0x3fff_ffff,
                    S3_START => {
                        if go {
                            s.s3_run(false);
                        }
                        return;
                    }
                    S3_CONTINUE => {
                        if go {
                            s.s3_run(true);
                        }
                        return;
                    }
                    // DMA-SHA is not modelled; the interrupt it would raise
                    // is never set, so clearing it is a no-op.
                    S3_BUSY | S3_DMA_START | S3_DMA_CONTINUE | S3_INT_CLEAR => return,
                    _ => !0,
                };
                s.words[i] = merge(s.words[i], value, mask) & field;
            }
        }
    }
}

/// The SHA accelerator.
pub struct Sha {
    regs: Arc<Regs>,
    region: RegionRef,
}

impl fmt::Debug for Sha {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Sha")
            .field("chip", &self.regs.chip)
            .finish_non_exhaustive()
    }
}

impl Sha {
    /// The accelerator of `chip`, out of reset.
    #[must_use]
    pub fn for_chip(chip: Chip) -> Sha {
        let regs = Arc::new(Regs {
            chip,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(chip)),
            irq: OutPin::default(),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::clone(&regs))) as Arc<dyn MemOps>,
        ));
        Sha { regs, region }
    }

    /// Build one from properties: `chip` (`"esp32"`, the default, or
    /// `"esp32s3"`).
    ///
    /// # Errors
    ///
    /// If `chip` names neither part, or another property was given.
    pub fn new(props: &Props) -> Result<Sha> {
        let mut r = props.reader();
        let chip = Chip::from_reader(&mut r)?;
        r.finish()?;
        Ok(Sha::for_chip(chip))
    }

    /// Which part this is laid out for.
    #[must_use]
    pub fn chip(&self) -> Chip {
        self.regs.chip
    }

    /// A register, as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        self.regs.read(offset & !3, true)
    }
}

/// The `esp32.sha` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32/ESP32-S3 SHA accelerator: SHA-1, SHA-2 and (S3) SHA-512/t, one block per start",
    properties: &[PropertySpec {
        name: "chip",
        kind: ValueKind::Str,
        required: false,
        summary: "the part's register layout: \"esp32\" (default) or \"esp32s3\"",
    }],
    construct: |props| Ok(Box::new(Sha::new(props)?)),
};

impl Device for Sha {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::reset(self.regs.chip);
        self.regs.refresh();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            "irq" => {
                self.regs.irq.connect(source);
                Ok(())
            }
            _ => Err(super::no_port(CLASS_NAME, port, "`irq`")),
        }
    }

    fn announce(&self, _port: &str) {
        self.regs.irq.forget();
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.regs.state.lock().clone();
        w.write_seq_len(WORDS as u64)?;
        for v in s.words {
            w.write_u32(v)?;
        }
        for engine in s.engines {
            for v in engine {
                w.write_u64(v)?;
            }
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let n = r.read_seq_len(4)?;
        if n != WORDS as u64 {
            return Err(Error::State(alloc::format!(
                "{CLASS_NAME}: {n} registers, expected {WORDS}"
            )));
        }
        let mut s = State::reset(self.regs.chip);
        for v in &mut s.words {
            *v = r.read_u32()?;
        }
        for engine in &mut s.engines {
            for v in engine.iter_mut() {
                *v = r.read_u64()?;
            }
        }
        *self.regs.state.lock() = s;
        self.regs.irq.forget();
        self.regs.refresh();
        Ok(())
    }
}

impl Instance for Sha {}

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Sha::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("chip", ValueKind::Str).values(Chip::NAMES))
        .region("")
        .region("regs")
        .port("irq", PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};
    use alloc::vec::Vec;

    /// FIPS 180-4 padding of `msg`, for a `block`-byte algorithm.
    fn pad(msg: &[u8], block: usize) -> Vec<u8> {
        let len_field = block / 8;
        let mut m = msg.to_vec();
        m.push(0x80);
        while m.len() % block != block - len_field {
            m.push(0);
        }
        let bits = (msg.len() as u128) * 8;
        m.extend_from_slice(&bits.to_be_bytes()[16 - len_field..]);
        m
    }

    /// Hash `msg` on an ESP32 with control group `group`, returning the
    /// digest as bytes.
    fn esp32_hash(sha: &Sha, group: u32, msg: &[u8], out_words: usize) -> Vec<u8> {
        let wide = group >= 2;
        let blk = if wide { 128 } else { 64 };
        let ctl = ESP32_SHA1_START + 0x10 * group;
        for (n, chunk) in pad(msg, blk).chunks(blk).enumerate() {
            for (i, w) in chunk.chunks(4).enumerate() {
                let v = u32::from_be_bytes([w[0], w[1], w[2], w[3]]);
                sha.regs.write(ESP32_TEXT + 4 * i as u32, v, !0);
            }
            let op = if n == 0 { 0 } else { 4 };
            sha.regs.write(ctl + op, 1, !0);
            assert_eq!(sha.peek(ctl + 0xc), 0, "never busy");
        }
        sha.regs.write(ctl + 8, 1, !0);
        (0..out_words)
            .flat_map(|i| sha.peek(ESP32_TEXT + 4 * i as u32).to_be_bytes())
            .collect()
    }

    /// Hash `msg` on an S3 in `mode`, returning `SHA_H` as bytes.
    fn s3_hash(sha: &Sha, mode: u32, msg: &[u8], out_bytes: usize) -> Vec<u8> {
        let blk = if Alg::from_mode(mode).wide() { 128 } else { 64 };
        sha.regs.write(S3_MODE, mode, !0);
        for (n, chunk) in pad(msg, blk).chunks(blk).enumerate() {
            for (i, w) in chunk.chunks(4).enumerate() {
                let v = u32::from_le_bytes([w[0], w[1], w[2], w[3]]);
                sha.regs.write(S3_M + 4 * i as u32, v, !0);
            }
            let reg = if n == 0 && mode != 7 {
                S3_START
            } else {
                S3_CONTINUE
            };
            sha.regs.write(reg, 1, !0);
        }
        (0..16)
            .flat_map(|i| sha.peek(S3_H + 4 * i).to_le_bytes())
            .take(out_bytes)
            .collect()
    }

    fn hex(s: &str) -> Vec<u8> {
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
            .collect()
    }

    const ABC: &[u8] = b"abc";
    const TWO_BLOCK: &[u8] = b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
    const TWO_BLOCK_WIDE: &[u8] = b"abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmnoijklmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu";

    #[test]
    fn esp32_matches_the_fips_180_examples() {
        let sha = Sha::for_chip(Chip::Esp32);
        // FIPS 180-4 examples (NIST CSRC "SHA_All" example values).
        assert_eq!(
            esp32_hash(&sha, 0, ABC, 5),
            hex("a9993e364706816aba3e25717850c26c9cd0d89d")
        );
        assert_eq!(
            esp32_hash(&sha, 1, TWO_BLOCK, 8),
            hex("248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1")
        );
        assert_eq!(
            esp32_hash(&sha, 2, ABC, 12),
            hex(
                "cb00753f45a35e8bb5a03d699ac65007272c32ab0eded1631a8b605a43ff5bed\
                 8086072ba1e7cc2358baeca134c825a7"
            )
        );
        assert_eq!(
            esp32_hash(&sha, 3, TWO_BLOCK_WIDE, 16),
            hex(
                "8e959b75dae313da8cf4f72814fc143f8f7779c6eb9f7fa17299aeadb6889018\
                 501d289e4900f7e4331b99dec4b5433ac7d329eeb6dd26545e96e55b874be909"
            )
        );
    }

    #[test]
    fn esp32_engines_are_independent() {
        let sha = Sha::for_chip(Chip::Esp32);
        // Start a SHA-256, run a whole SHA-1 in between, finish the SHA-256.
        let long: Vec<u8> = (0..200u32).map(|i| i as u8).collect();
        let padded = pad(&long, 64);
        let write_block = |chunk: &[u8]| {
            for (i, w) in chunk.chunks(4).enumerate() {
                let v = u32::from_be_bytes([w[0], w[1], w[2], w[3]]);
                sha.regs.write(4 * i as u32, v, !0);
            }
        };
        write_block(&padded[..64]);
        sha.regs.write(0x90, 1, !0);
        let one = esp32_hash(&sha, 0, ABC, 5);
        assert_eq!(one, purecrypto::hash::sha1(ABC));
        for chunk in padded[64..].chunks(64) {
            write_block(chunk);
            sha.regs.write(0x94, 1, !0);
        }
        sha.regs.write(0x98, 1, !0);
        let got: Vec<u8> = (0..8).flat_map(|i| sha.peek(4 * i).to_be_bytes()).collect();
        assert_eq!(got, purecrypto::hash::sha256(&long));
    }

    #[test]
    fn s3_matches_purecrypto_in_every_fixed_mode() {
        use purecrypto::hash as h;
        let sha = Sha::for_chip(Chip::Esp32S3);
        let msg: Vec<u8> = (0..300u32).map(|i| (i * 7) as u8).collect();
        assert_eq!(s3_hash(&sha, 0, &msg, 20), h::sha1(&msg));
        assert_eq!(s3_hash(&sha, 1, &msg, 28), h::sha224(&msg));
        assert_eq!(s3_hash(&sha, 2, &msg, 32), h::sha256(&msg));
        assert_eq!(s3_hash(&sha, 3, &msg, 48), h::sha384(&msg));
        assert_eq!(s3_hash(&sha, 4, &msg, 64), h::sha512(&msg));
        assert_eq!(s3_hash(&sha, 5, &msg, 28), h::sha512_224(&msg));
        assert_eq!(s3_hash(&sha, 6, &msg, 32), h::sha512_256(&msg));
        assert_eq!(
            s3_hash(&sha, 2, ABC, 32),
            hex("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad")
        );
    }

    /// The `t_string`/`t_length` pair for t, per §18.4.1.3.
    fn t_regs(t: u32) -> (u32, u32) {
        let digits: Vec<u8> = alloc::format!("{t}").into_bytes();
        let mut s = [0u8; 4];
        s[..digits.len()].copy_from_slice(&digits);
        s[digits.len()] = 0x80;
        (u32::from_be_bytes(s), 64 + 8 * digits.len() as u32)
    }

    #[test]
    fn s3_sha512_t_derives_the_standard_initial_values() {
        let sha = Sha::for_chip(Chip::Esp32S3);
        // The TRM's own examples of t_string.
        assert_eq!(t_regs(8), (0x3880_0000, 0x48));
        assert_eq!(t_regs(56), (0x3536_8000, 0x50));
        assert_eq!(t_regs(231), (0x3233_3180, 0x58));
        // t = 224 and 256 must yield FIPS 180-4's §5.3.6 constants.
        for (t, alg) in [(224, Alg::Sha512_224), (256, Alg::Sha512_256)] {
            let (string, len) = t_regs(t);
            sha.regs.write(S3_MODE, 7, !0);
            sha.regs.write(S3_T_STRING, string, !0);
            sha.regs.write(S3_T_LENGTH, len, !0);
            sha.regs.write(S3_START, 1, !0);
            assert_eq!(sha.regs.state.lock().s3_state(Alg::Sha512T), alg.iv());
        }
        // And a whole SHA-512/256 through mode 7 matches mode 6.
        let (string, len) = t_regs(256);
        sha.regs.write(S3_T_STRING, string, !0);
        sha.regs.write(S3_T_LENGTH, len, !0);
        sha.regs.write(S3_MODE, 7, !0);
        sha.regs.write(S3_START, 1, !0);
        let got = s3_hash(&sha, 7, ABC, 32);
        assert_eq!(got, purecrypto::hash::sha512_256(ABC));
    }

    #[test]
    fn s3_registers_reset_and_store() {
        let sha = Sha::for_chip(Chip::Esp32S3);
        let irq = Probe::new();
        sha.connect("irq", probe_wire(&irq)).unwrap();
        sha.announce("");
        assert_eq!(sha.peek(S3_DATE), S3_DATE_RESET);
        assert_eq!(sha.peek(S3_BUSY), 0);
        sha.regs.write(S3_MODE, 0xff, 0xff);
        assert_eq!(sha.peek(S3_MODE), 7);
        // Narrow writes merge into the word.
        sha.regs.write(S3_M, 0xab00, 0xff00);
        assert_eq!(sha.peek(S3_M), 0xab00);
        // DMA-SHA is not modelled: it starts nothing and raises nothing.
        sha.regs.write(S3_INT_ENA, 1, !0);
        sha.regs.write(S3_DMA_START, 1, !0);
        assert!(!irq.high());
        assert_eq!(sha.peek(S3_H), 0);
    }

    #[test]
    fn esp32_writes_past_the_control_groups_do_nothing() {
        let sha = Sha::for_chip(Chip::Esp32);
        for off in (0xc0..0x100).step_by(4) {
            sha.regs.write(off, 1, !0);
        }
        assert_eq!(sha.peek(0xc0), 0);
    }

    #[test]
    fn a_snapshot_round_trips() {
        for chip in [Chip::Esp32, Chip::Esp32S3] {
            let sha = Sha::for_chip(chip);
            for i in 0..32 {
                sha.regs
                    .write(0x80 * u32::from(chip == Chip::Esp32S3) + 4 * i, i, !0);
            }
            if chip == Chip::Esp32 {
                sha.regs.write(0xb0, 1, !0);
            } else {
                sha.regs.write(S3_MODE, 4, !0);
                sha.regs.write(S3_START, 1, !0);
            }
            let restored = Sha::for_chip(chip);
            snapshot_round_trip(&sha, &restored, CLASS_NAME, STATE_VERSION);
            let want = sha.regs.state.lock().clone();
            assert_eq!(*restored.regs.state.lock(), want);
        }
    }
}
