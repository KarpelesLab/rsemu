//! The K210 AES accelerator (`k210.aes`, `AES_BASE_ADDR` 0x50450000).
//!
//! AES-128/192/256 (FIPS 197) in ECB, CBC (NIST SP 800-38A) and GCM (NIST
//! SP 800-38D), written here from the standards, behind the register block
//! the SDK's `aes.h` describes as `aes_t`:
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `aes_key[0..4]` | key words, **last word of the key first** (below) |
//! | `0x10` | `encrypt_sel` | 0 encrypt, 1 decrypt |
//! | `0x14` | `mode_ctl` | `cipher_mode` (2:0: ECB 0, CBC 1, GCM 2), `kmode` (4:3: 128/192/256), `key_order`, `input_order`, `output_order` |
//! | `0x18` | `aes_iv[0..4]` | the IV, last word first: 128 bits for CBC, 96 for GCM |
//! | `0x28` | `aes_endian` | bit 0: text and AAD words are little-endian |
//! | `0x2c` | `aes_finish` | 1 once the whole text has been processed |
//! | `0x30` | `dma_sel` | 1: the output is drained by DMA (`req`) |
//! | `0x34` | `gb_aad_num` | AAD length in bytes, minus one |
//! | `0x3c` | `gb_pc_num` | text length in bytes, minus one |
//! | `0x40` | `aes_text_data` | text in, one word per write |
//! | `0x44` | `aes_aad_data` | AAD in, one word per write |
//! | `0x48` | `tag_chk` | 0 not checked, 1 fail, 2 success |
//! | `0x4c` | `data_in_flag` | 1: a word may be written |
//! | `0x50` | `gcm_in_tag[0..4]` | the tag to check |
//! | `0x60` | `aes_out_data` | text out, one word per read |
//! | `0x64` | `gb_aes_en` | bit 0: start |
//! | `0x68` | `data_out_flag` | 1: a word may be read |
//! | `0x6c` | `tag_in_flag` | 1: the GCM tag is ready and may be checked |
//! | `0x70` | `tag_clear` | any write clears `tag_chk` |
//! | `0x74` | `gcm_out_tag[0..4]` | the computed tag |
//! | `0x84` | `aes_key_ext[0..4]` | key words 4–7, for 192- and 256-bit keys |
//!
//! # Byte order, as the SDK drives it
//!
//! `aes_init` writes key word `i` (`aes_key[i]` for `i < 4`,
//! `aes_key_ext[i - 4]` after) as the little-endian load of key bytes
//! `len - 4i - 4 .. len - 4i`, and the IV the same way over its 12 or 16
//! bytes. The model inverts exactly that. Text and AAD are written as
//! little-endian loads of the buffer with `aes_endian` = 1, and the output
//! read back the same way, so with `aes_endian` set the byte stream is the
//! buffer's. With it clear each word is taken, and returned, big-endian
//! `[?]` — no driver clears it. `key_order`, `input_order` and
//! `output_order` are stored and have no effect `[?]`: the SDK leaves them
//! at zero and that is the combination modelled.
//!
//! The tag: `gcm_get_tag` turns `gcm_out_tag[3 - k]` big-endian into tag
//! bytes `4k..4k + 4`, and then hands those bytes straight back for the
//! check, as little-endian words in reverse order (`gcm_in_tag[3 - k]` is
//! the little-endian load of bytes `4k..`). The check here compares the
//! bytes that decoding recovers with the computed tag, so the SDK's own
//! read-then-check reports success `[?]` — whether the silicon compares the
//! same way is not documented, and it matters only to firmware that checks
//! a tag it did not just read.
//!
//! # Lengths, padding and partial blocks
//!
//! `gb_pc_num + 1` is the number of text bytes and `gb_aad_num + 1` the
//! number of AAD bytes, each wrapping to zero (the SDK writes `0 - 1` for no
//! AAD). For ECB and CBC the SDK pads the text with zero words to a whole
//! number of blocks and says so in `gb_pc_num`; a length that is not a
//! multiple of 16 makes a zero-padded last block here `[?]`. For GCM the
//! last word written may be partial: only the counted bytes are taken, and
//! the last block's output is `ceil(n / 4)` words with the unused bytes
//! zero, which is what `process_less_80_bytes` reads back.
//!
//! # Starting, flow control and DMA
//!
//! Every write of `gb_aes_en` with bit 0 set latches the key, IV, mode and
//! lengths and starts an operation (`aes_init` sets it with a
//! read-modify-write after `sysctl_reset(SYSCTL_RESET_AES)`, which is not
//! wired here). Words are processed as they are written; a block's output
//! goes into an output FIFO at once. `data_in_flag` drops while that FIFO
//! holds more than 28 words `[?]` (the SDK writes 20 words before it reads
//! any, so the depth is at least that), and a word written anyway while it
//! holds 64 is dropped. `req` — the DMA request the sysctl's `AES_REQ`
//! selector routes — is high while `dma_sel` is set and four words (one
//! burst of the SDK's `DMAC_MSIZE_4`) are waiting, or fewer once the text
//! is finished.
//!
//! The OTP-key path (`gb_otp_en` in the OTP block feeding a fused key here)
//! is not modelled.
//!
//! Sources: the Kendryte standalone SDK (Copyright 2018 Canaan Inc.,
//! Apache-2.0) `lib/drivers/include/aes.h` for the layout and
//! `lib/drivers/aes.c` for how firmware drives it; NIST FIPS 197 (the
//! cipher), SP 800-38A §6.1–6.2 (ECB, CBC) and SP 800-38D §6–7 (GCM, GHASH).
//! None of the SDK's code is reproduced.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Level, WireSource};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir};

const CLASS_NAME: &str = "k210.aes";
const STATE_VERSION: u32 = 1;

const BLOCK_BYTES: u64 = 0x100;

const KEY0: u64 = 0x00;
const ENCRYPT_SEL: u64 = 0x10;
const MODE_CTL: u64 = 0x14;
const IV0: u64 = 0x18;
const ENDIAN: u64 = 0x28;
const FINISH: u64 = 0x2c;
const DMA_SEL: u64 = 0x30;
const AAD_NUM: u64 = 0x34;
const PC_NUM: u64 = 0x3c;
const TEXT_DATA: u64 = 0x40;
const AAD_DATA: u64 = 0x44;
const TAG_CHK: u64 = 0x48;
const DATA_IN_FLAG: u64 = 0x4c;
const IN_TAG0: u64 = 0x50;
const OUT_DATA: u64 = 0x60;
const AES_EN: u64 = 0x64;
const DATA_OUT_FLAG: u64 = 0x68;
const TAG_IN_FLAG: u64 = 0x6c;
const TAG_CLEAR: u64 = 0x70;
const OUT_TAG0: u64 = 0x74;
const KEY_EXT0: u64 = 0x84;

/// `mode_ctl`'s defined bits.
const MODE_CTL_MASK: u32 = 0x7ff;

/// `data_in_flag` drops above this many waiting output words.
const OUT_SOFT_LIMIT: usize = 28;
/// A word written while this many are waiting is dropped.
const OUT_HARD_LIMIT: usize = 64;

/// The DMA request output.
const REQ_PIN: &str = "req";

// ---------------------------------------------------------------------------
// The cipher (FIPS 197) and GHASH (SP 800-38D)
// ---------------------------------------------------------------------------

/// Multiplication in GF(2^8) modulo x^8 + x^4 + x^3 + x + 1 (FIPS 197 §4.2).
const fn gmul(mut a: u8, mut b: u8) -> u8 {
    let mut p = 0u8;
    while b != 0 {
        if b & 1 != 0 {
            p ^= a;
        }
        let hi = a & 0x80;
        a <<= 1;
        if hi != 0 {
            a ^= 0x1b;
        }
        b >>= 1;
    }
    p
}

/// The S-box (FIPS 197 §5.1.1): the multiplicative inverse followed by the
/// affine transformation, computed rather than transcribed.
const SBOX: [u8; 256] = {
    let mut table = [0u8; 256];
    let mut a = 0usize;
    while a < 256 {
        // a^254 is the inverse of a, and maps 0 to 0 as §5.1.1 requires.
        let mut inv = 1u8;
        let mut i = 0;
        while i < 254 {
            inv = gmul(inv, a as u8);
            i += 1;
        }
        let b = inv;
        table[a] =
            b ^ b.rotate_left(1) ^ b.rotate_left(2) ^ b.rotate_left(3) ^ b.rotate_left(4) ^ 0x63;
        a += 1;
    }
    table
};

/// The inverse S-box (FIPS 197 §5.3.2).
const INV_SBOX: [u8; 256] = {
    let mut table = [0u8; 256];
    let mut a = 0usize;
    while a < 256 {
        table[SBOX[a] as usize] = a as u8;
        a += 1;
    }
    table
};

/// An expanded key (FIPS 197 §5.2).
struct Schedule {
    round_keys: [[u8; 16]; 15],
    rounds: usize,
}

impl Schedule {
    fn new(key: &[u8]) -> Schedule {
        let nk = key.len() / 4;
        let rounds = nk + 6;
        let total = 4 * (rounds + 1);
        let mut w = [[0u8; 4]; 60];
        for (i, word) in w.iter_mut().enumerate().take(nk) {
            word.copy_from_slice(&key[4 * i..4 * i + 4]);
        }
        let mut rcon = 1u8;
        for i in nk..total {
            let mut t = w[i - 1];
            if i % nk == 0 {
                t = [
                    SBOX[t[1] as usize] ^ rcon,
                    SBOX[t[2] as usize],
                    SBOX[t[3] as usize],
                    SBOX[t[0] as usize],
                ];
                rcon = gmul(rcon, 2);
            } else if nk > 6 && i % nk == 4 {
                t = t.map(|b| SBOX[b as usize]);
            }
            for j in 0..4 {
                w[i][j] = w[i - nk][j] ^ t[j];
            }
        }
        let mut round_keys = [[0u8; 16]; 15];
        for (r, rk) in round_keys.iter_mut().enumerate().take(rounds + 1) {
            for c in 0..4 {
                rk[4 * c..4 * c + 4].copy_from_slice(&w[4 * r + c]);
            }
        }
        Schedule { round_keys, rounds }
    }

    /// The cipher (FIPS 197 §5.1). The state is column-major: byte `4c + r`
    /// is row `r` of column `c`, which is the input's own order.
    fn encrypt(&self, block: &mut [u8; 16]) {
        xor(block, &self.round_keys[0]);
        for round in 1..=self.rounds {
            for b in block.iter_mut() {
                *b = SBOX[*b as usize];
            }
            shift_rows(block);
            if round != self.rounds {
                mix_columns(block);
            }
            xor(block, &self.round_keys[round]);
        }
    }

    /// The inverse cipher (FIPS 197 §5.3).
    fn decrypt(&self, block: &mut [u8; 16]) {
        xor(block, &self.round_keys[self.rounds]);
        for round in (0..self.rounds).rev() {
            inv_shift_rows(block);
            for b in block.iter_mut() {
                *b = INV_SBOX[*b as usize];
            }
            xor(block, &self.round_keys[round]);
            if round != 0 {
                inv_mix_columns(block);
            }
        }
    }
}

fn xor(block: &mut [u8; 16], other: &[u8; 16]) {
    for (b, o) in block.iter_mut().zip(other) {
        *b ^= o;
    }
}

/// §5.1.2: row `r` rotates left by `r` columns.
fn shift_rows(s: &mut [u8; 16]) {
    let old = *s;
    for c in 0..4 {
        for r in 0..4 {
            s[4 * c + r] = old[4 * ((c + r) % 4) + r];
        }
    }
}

/// §5.3.1: row `r` rotates right by `r` columns.
fn inv_shift_rows(s: &mut [u8; 16]) {
    let old = *s;
    for c in 0..4 {
        for r in 0..4 {
            s[4 * ((c + r) % 4) + r] = old[4 * c + r];
        }
    }
}

/// §5.1.3.
fn mix_columns(s: &mut [u8; 16]) {
    for c in 0..4 {
        let a = [s[4 * c], s[4 * c + 1], s[4 * c + 2], s[4 * c + 3]];
        for r in 0..4 {
            s[4 * c + r] =
                gmul(a[r], 2) ^ gmul(a[(r + 1) % 4], 3) ^ a[(r + 2) % 4] ^ a[(r + 3) % 4];
        }
    }
}

/// §5.3.3.
fn inv_mix_columns(s: &mut [u8; 16]) {
    for c in 0..4 {
        let a = [s[4 * c], s[4 * c + 1], s[4 * c + 2], s[4 * c + 3]];
        for r in 0..4 {
            s[4 * c + r] = gmul(a[r], 0x0e)
                ^ gmul(a[(r + 1) % 4], 0x0b)
                ^ gmul(a[(r + 2) % 4], 0x0d)
                ^ gmul(a[(r + 3) % 4], 0x09);
        }
    }
}

/// Multiplication in GF(2^128) as GCM defines it (SP 800-38D §6.3,
/// Algorithm 1): bit 0 of a block is the most significant bit of its first
/// byte, which is a `u128` read big-endian.
fn gf128_mul(x: u128, y: u128) -> u128 {
    const R: u128 = 0xe1 << 120;
    let mut z = 0u128;
    let mut v = y;
    for i in 0..128 {
        if x & (1 << (127 - i)) != 0 {
            z ^= v;
        }
        v = if v & 1 != 0 { (v >> 1) ^ R } else { v >> 1 };
    }
    z
}

/// `inc32` (SP 800-38D §6.2): the last 32 bits as a counter modulo 2^32.
fn inc32(block: &mut [u8; 16]) {
    let n = u32::from_be_bytes([block[12], block[13], block[14], block[15]]).wrapping_add(1);
    block[12..].copy_from_slice(&n.to_be_bytes());
}

// ---------------------------------------------------------------------------
// The block
// ---------------------------------------------------------------------------

const MODE_ECB: u8 = 0;
const MODE_CBC: u8 = 1;
const MODE_GCM: u8 = 2;

/// The software-visible configuration registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Config {
    key: [u32; 8],
    encrypt_sel: u32,
    mode_ctl: u32,
    iv: [u32; 4],
    endian: u32,
    dma_sel: u32,
    aad_num: u32,
    pc_num: u32,
    in_tag: [u32; 4],
    en: u32,
}

/// One operation, latched at the start.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
struct Op {
    active: bool,
    mode: u8,
    decrypt: bool,
    key: [u8; 32],
    key_len: u8,
    little: bool,
    /// The CBC chaining block, or GCM's counter block.
    chain: [u8; 16],
    /// GCM's pre-counter block.
    j0: [u8; 16],
    /// The GHASH accumulator.
    ghash: u128,
    aad_left: u64,
    pc_left: u64,
    aad_total: u64,
    pc_total: u64,
    aad_buf: [u8; 16],
    aad_fill: u8,
    text_buf: [u8; 16],
    text_fill: u8,
    out: VecDeque<u32>,
    finished: bool,
    tag: [u8; 16],
    tag_ready: bool,
    /// `tag_chk`.
    tag_chk: u8,
}

impl Op {
    fn schedule(&self) -> Schedule {
        Schedule::new(&self.key[..usize::from(self.key_len)])
    }

    fn hash_subkey(&self) -> u128 {
        let mut zero = [0u8; 16];
        self.schedule().encrypt(&mut zero);
        u128::from_be_bytes(zero)
    }

    fn absorb(&mut self, block: &[u8; 16]) {
        let h = self.hash_subkey();
        self.ghash = gf128_mul(self.ghash ^ u128::from_be_bytes(*block), h);
    }

    fn word_bytes(&self, word: u32) -> [u8; 4] {
        if self.little {
            word.to_le_bytes()
        } else {
            word.to_be_bytes()
        }
    }

    fn aad(&mut self, word: u32) {
        if !self.active || self.finished || self.mode != MODE_GCM || self.aad_left == 0 {
            return;
        }
        let bytes = self.word_bytes(word);
        let n = self.aad_left.min(4) as usize;
        for &b in &bytes[..n] {
            self.aad_buf[usize::from(self.aad_fill)] = b;
            self.aad_fill += 1;
        }
        self.aad_left -= n as u64;
        self.aad_total += n as u64;
        if self.aad_fill == 16 || self.aad_left == 0 {
            self.flush_aad();
        }
        if self.aad_left == 0 && self.pc_left == 0 {
            self.finish();
        }
    }

    fn flush_aad(&mut self) {
        if self.aad_fill == 0 {
            return;
        }
        let mut block = [0u8; 16];
        block[..usize::from(self.aad_fill)]
            .copy_from_slice(&self.aad_buf[..usize::from(self.aad_fill)]);
        self.absorb(&block);
        self.aad_fill = 0;
    }

    fn text(&mut self, word: u32) {
        if !self.active || self.finished || self.out.len() >= OUT_HARD_LIMIT {
            return;
        }
        if self.aad_left != 0 {
            // Text before the AAD was complete: the AAD is cut short there.
            self.aad_left = 0;
            self.flush_aad();
        }
        let bytes = self.word_bytes(word);
        let n = self.pc_left.min(4) as usize;
        for &b in &bytes[..n] {
            self.text_buf[usize::from(self.text_fill)] = b;
            self.text_fill += 1;
        }
        self.pc_left -= n as u64;
        self.pc_total += n as u64;
        if self.text_fill == 16 || (self.pc_left == 0 && self.text_fill != 0) {
            self.block();
        }
        if self.pc_left == 0 {
            self.finish();
        }
    }

    /// Process the text block in `text_buf`.
    fn block(&mut self) {
        let len = usize::from(self.text_fill);
        self.text_fill = 0;
        let mut input = [0u8; 16];
        input[..len].copy_from_slice(&self.text_buf[..len]);
        let ks = self.schedule();
        let mut out = input;
        match self.mode {
            MODE_CBC if self.decrypt => {
                ks.decrypt(&mut out);
                xor(&mut out, &self.chain);
                self.chain = input;
            }
            MODE_CBC => {
                xor(&mut out, &self.chain);
                ks.encrypt(&mut out);
                self.chain = out;
            }
            MODE_GCM => {
                inc32(&mut self.chain);
                let mut stream = self.chain;
                ks.encrypt(&mut stream);
                for i in 0..16 {
                    out[i] = if i < len { input[i] ^ stream[i] } else { 0 };
                }
                let cipher = if self.decrypt { input } else { out };
                self.absorb(&cipher);
            }
            _ if self.decrypt => ks.decrypt(&mut out),
            _ => ks.encrypt(&mut out),
        }
        let words = if self.mode == MODE_GCM {
            len.div_ceil(4)
        } else {
            4
        };
        for &bytes in out.as_chunks::<4>().0.iter().take(words) {
            self.out.push_back(if self.little {
                u32::from_le_bytes(bytes)
            } else {
                u32::from_be_bytes(bytes)
            });
        }
    }

    fn finish(&mut self) {
        if self.finished {
            return;
        }
        self.finished = true;
        if self.mode == MODE_GCM {
            self.flush_aad();
            let mut lengths = [0u8; 16];
            lengths[..8].copy_from_slice(&self.aad_total.wrapping_mul(8).to_be_bytes());
            lengths[8..].copy_from_slice(&self.pc_total.wrapping_mul(8).to_be_bytes());
            self.absorb(&lengths);
            let mut tag = self.j0;
            self.schedule().encrypt(&mut tag);
            let s = self.ghash.to_be_bytes();
            for (t, s) in tag.iter_mut().zip(s) {
                *t ^= s;
            }
            self.tag = tag;
            self.tag_ready = true;
        }
    }

    fn out_tag(&self, i: usize) -> u32 {
        if !self.tag_ready {
            return 0;
        }
        let k = 3 - i;
        u32::from_be_bytes([
            self.tag[4 * k],
            self.tag[4 * k + 1],
            self.tag[4 * k + 2],
            self.tag[4 * k + 3],
        ])
    }

    fn req(&self, dma: bool) -> bool {
        dma && (self.out.len() >= 4 || (self.finished && !self.out.is_empty()))
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Default)]
struct State {
    config: Config,
    op: Op,
}

impl State {
    /// `gb_aes_en` bit 0: latch everything and start.
    fn start(&mut self) {
        let c = self.config;
        let key_len = match (c.mode_ctl >> 3) & 3 {
            1 => 24,
            2 => 32,
            // 0, and the reserved 3 taken as 128 bits [?].
            _ => 16,
        };
        let mut key = [0u8; 32];
        for (w, word) in c.key.iter().enumerate().take(key_len / 4) {
            let at = key_len - 4 * w - 4;
            key[at..at + 4].copy_from_slice(&word.to_le_bytes());
        }
        let mode = match c.mode_ctl & 7 {
            1 => MODE_CBC,
            2 => MODE_GCM,
            // 0, and the undefined 3-7 taken as ECB [?].
            _ => MODE_ECB,
        };
        let iv_len = if mode == MODE_GCM { 12 } else { 16 };
        let mut iv = [0u8; 16];
        for (i, word) in c.iv.iter().enumerate().take(iv_len / 4) {
            let at = iv_len - 4 * i - 4;
            iv[at..at + 4].copy_from_slice(&word.to_le_bytes());
        }
        let mut op = Op {
            active: true,
            mode,
            decrypt: c.encrypt_sel & 1 != 0,
            key,
            key_len: key_len as u8,
            little: c.endian & 1 != 0,
            aad_left: if mode == MODE_GCM {
                u64::from(c.aad_num.wrapping_add(1))
            } else {
                0
            },
            pc_left: u64::from(c.pc_num.wrapping_add(1)),
            ..Op::default()
        };
        if mode == MODE_GCM {
            // A 96-bit IV: J0 = IV || 0^31 || 1 (SP 800-38D §7.1, step 2).
            iv[12..].copy_from_slice(&1u32.to_be_bytes());
            op.j0 = iv;
        }
        op.chain = iv;
        if op.aad_left == 0 && op.pc_left == 0 {
            op.finish();
        }
        self.op = op;
    }

    fn read(&self, reg: u64) -> u32 {
        let c = &self.config;
        let op = &self.op;
        match reg {
            KEY0..=0x0c => c.key[((reg - KEY0) / 4) as usize],
            KEY_EXT0..=0x90 => c.key[4 + ((reg - KEY_EXT0) / 4) as usize],
            ENCRYPT_SEL => c.encrypt_sel,
            MODE_CTL => c.mode_ctl,
            IV0..=0x24 => c.iv[((reg - IV0) / 4) as usize],
            ENDIAN => c.endian,
            FINISH => u32::from(op.finished),
            DMA_SEL => c.dma_sel,
            AAD_NUM => c.aad_num,
            PC_NUM => c.pc_num,
            TAG_CHK => u32::from(op.tag_chk),
            DATA_IN_FLAG => u32::from(op.active && !op.finished && op.out.len() <= OUT_SOFT_LIMIT),
            IN_TAG0..=0x5c => c.in_tag[((reg - IN_TAG0) / 4) as usize],
            OUT_DATA => op.out.front().copied().unwrap_or(0),
            AES_EN => c.en,
            DATA_OUT_FLAG => u32::from(!op.out.is_empty()),
            TAG_IN_FLAG => u32::from(op.tag_ready),
            OUT_TAG0..=0x80 => op.out_tag(((reg - OUT_TAG0) / 4) as usize),
            _ => 0,
        }
    }

    fn write(&mut self, reg: u64, value: u32) {
        let c = &mut self.config;
        match reg {
            KEY0..=0x0c => c.key[((reg - KEY0) / 4) as usize] = value,
            KEY_EXT0..=0x90 => c.key[4 + ((reg - KEY_EXT0) / 4) as usize] = value,
            ENCRYPT_SEL => c.encrypt_sel = value & 1,
            MODE_CTL => c.mode_ctl = value & MODE_CTL_MASK,
            IV0..=0x24 => c.iv[((reg - IV0) / 4) as usize] = value,
            ENDIAN => c.endian = value & 1,
            DMA_SEL => c.dma_sel = value & 1,
            AAD_NUM => c.aad_num = value,
            PC_NUM => c.pc_num = value,
            TEXT_DATA => self.op.text(value),
            AAD_DATA => self.op.aad(value),
            IN_TAG0..=0x5c => {
                let i = ((reg - IN_TAG0) / 4) as usize;
                c.in_tag[i] = value;
                // The SDK writes the four words in order; the last one is
                // what asks for the check.
                if i == 3 && self.op.tag_ready {
                    let mut given = [0u8; 16];
                    for k in 0..4 {
                        given[4 * k..4 * k + 4].copy_from_slice(&c.in_tag[3 - k].to_le_bytes());
                    }
                    self.op.tag_chk = if given == self.op.tag { 2 } else { 1 };
                }
            }
            AES_EN => {
                c.en = value & 1;
                if value & 1 != 0 {
                    self.start();
                }
            }
            TAG_CLEAR => self.op.tag_chk = 0,
            _ => {}
        }
    }
}

#[derive(Debug)]
struct Registers {
    state: Mutex<State>,
    req: Mutex<Option<WireSource>>,
}

impl Registers {
    /// Drive `req`. Called with no lock held.
    fn refresh(&self) {
        let level = {
            let s = self.state.lock();
            s.op.req(s.config.dma_sel & 1 != 0)
        };
        let line = self.req.lock().clone();
        if let Some(line) = line {
            line.set(Level::from_bool(level));
        }
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let lane = (offset & 3) as usize;
        if lane + dst.len() > 4 {
            return Err(BusError::BadAccess);
        }
        let reg = offset & !3;
        let value = {
            let mut s = self.state.lock();
            let value = s.read(reg);
            // Reading the output pops it; a debugger's read only looks.
            if reg == OUT_DATA && !attrs.debug && lane == 0 {
                s.op.out.pop_front();
            }
            value
        };
        if reg == OUT_DATA && !attrs.debug {
            self.refresh();
        }
        dst.copy_from_slice(&value.to_le_bytes()[lane..lane + dst.len()]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 || offset & 3 != 0 {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // Writes start operations, feed data and check tags: refused.
            return Err(BusError::BadAccess);
        }
        let value = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        self.state.lock().write(offset, value);
        self.refresh();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

/// The K210 AES accelerator.
#[derive(Debug)]
pub struct Aes {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Aes {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property was given: this class takes none.
    pub fn new(props: &Props) -> Result<Aes> {
        props.reader().finish()?;
        Ok(Aes::default())
    }
}

impl Default for Aes {
    fn default() -> Aes {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            req: Mutex::with_rank(LockRank::WIRE, None),
        });
        let region = Arc::new(Region::io(
            "aes",
            BLOCK_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Aes { regs, region }
    }
}

fn save_block<W: Sink + ?Sized>(w: &mut W, block: &[u8; 16]) -> Result<()> {
    w.write_bytes(block)
}

fn load_fixed<'a, R: Source<'a> + ?Sized, const N: usize>(r: &mut R) -> Result<[u8; N]> {
    let bytes = r.read_bytes()?;
    bytes.try_into().map_err(|_| {
        Error::State(alloc::format!(
            "K210 AES snapshot has a {}-byte field where {N} belong",
            bytes.len()
        ))
    })
}

fn load_block<'a, R: Source<'a> + ?Sized>(r: &mut R) -> Result<[u8; 16]> {
    load_fixed(r)
}

impl Device for Aes {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::default();
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.regs.state.lock().clone();
        let c = s.config;
        for word in c.key.iter().chain(&c.iv).chain(&c.in_tag) {
            w.write_u32(*word)?;
        }
        for word in [
            c.encrypt_sel,
            c.mode_ctl,
            c.endian,
            c.dma_sel,
            c.aad_num,
            c.pc_num,
            c.en,
        ] {
            w.write_u32(word)?;
        }
        let op = &s.op;
        w.write_bool(op.active)?;
        w.write_u8(op.mode)?;
        w.write_bool(op.decrypt)?;
        w.write_bytes(&op.key)?;
        w.write_u8(op.key_len)?;
        w.write_bool(op.little)?;
        save_block(w, &op.chain)?;
        save_block(w, &op.j0)?;
        save_block(w, &op.ghash.to_be_bytes())?;
        for n in [op.aad_left, op.pc_left, op.aad_total, op.pc_total] {
            w.write_u64(n)?;
        }
        save_block(w, &op.aad_buf)?;
        w.write_u8(op.aad_fill)?;
        save_block(w, &op.text_buf)?;
        w.write_u8(op.text_fill)?;
        w.write_u32(op.out.len() as u32)?;
        for word in &op.out {
            w.write_u32(*word)?;
        }
        w.write_bool(op.finished)?;
        save_block(w, &op.tag)?;
        w.write_bool(op.tag_ready)?;
        w.write_u8(op.tag_chk)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut c = Config::default();
        for word in c.key.iter_mut().chain(&mut c.iv).chain(&mut c.in_tag) {
            *word = r.read_u32()?;
        }
        c.encrypt_sel = r.read_u32()? & 1;
        c.mode_ctl = r.read_u32()? & MODE_CTL_MASK;
        c.endian = r.read_u32()? & 1;
        c.dma_sel = r.read_u32()? & 1;
        c.aad_num = r.read_u32()?;
        c.pc_num = r.read_u32()?;
        c.en = r.read_u32()? & 1;
        let mut op = Op {
            active: r.read_bool()?,
            mode: r.read_u8()?,
            decrypt: r.read_bool()?,
            ..Op::default()
        };
        op.key = load_fixed(r)?;
        op.key_len = r.read_u8()?;
        op.little = r.read_bool()?;
        op.chain = load_block(r)?;
        op.j0 = load_block(r)?;
        op.ghash = u128::from_be_bytes(load_block(r)?);
        op.aad_left = r.read_u64()?;
        op.pc_left = r.read_u64()?;
        op.aad_total = r.read_u64()?;
        op.pc_total = r.read_u64()?;
        op.aad_buf = load_block(r)?;
        op.aad_fill = r.read_u8()?;
        op.text_buf = load_block(r)?;
        op.text_fill = r.read_u8()?;
        let words = r.read_u32()? as usize;
        if op.mode > MODE_GCM
            || !matches!(op.key_len, 0 | 16 | 24 | 32)
            || op.aad_fill >= 16
            || op.text_fill >= 16
            || words > OUT_HARD_LIMIT + 4
        {
            return Err(Error::State(alloc::format!(
                "K210 AES snapshot is inconsistent: mode {}, {}-byte key, {} AAD and {} text \
                 bytes pending, {words} output words",
                op.mode,
                op.key_len,
                op.aad_fill,
                op.text_fill
            )));
        }
        for _ in 0..words {
            op.out.push_back(r.read_u32()?);
        }
        op.finished = r.read_bool()?;
        op.tag = load_block(r)?;
        op.tag_ready = r.read_bool()?;
        op.tag_chk = r.read_u8()? & 3;
        *self.regs.state.lock() = State { config: c, op };
        self.regs.refresh();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != REQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: alloc::format!("the K210 AES block drives only `{REQ_PIN}`"),
            });
        }
        *self.regs.req.lock() = Some(source);
        self.regs.refresh();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == REQ_PIN {
            self.regs.refresh();
        }
    }
}

impl Instance for Aes {}

/// The `k210.aes` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Kendryte K210 AES accelerator: AES-128/192/256 in ECB, CBC and GCM with the \
              tag check, the data FIFOs and the DMA request",
    properties: &[],
    construct: |props| Ok(Box::new(Aes::new(props)?)),
};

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Aes::new(props)?)))
}

/// What the validator should know about `k210.aes`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .region("")
            .region("regs")
            .port(REQ_PIN, PortDir::Out),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unhex(s: &str) -> Vec<u8> {
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
            .collect()
    }

    fn read(dev: &Aes, offset: u64) -> u32 {
        let mut w = [0u8; 4];
        dev.regs.read(offset, &mut w, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(w)
    }

    fn write(dev: &Aes, offset: u64, value: u32) {
        dev.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn le(bytes: &[u8]) -> u32 {
        u32::from_le_bytes(bytes.try_into().unwrap())
    }

    /// `aes_init`, register for register.
    fn init(dev: &Aes, key: &[u8], iv: &[u8], aad: &[u8], mode: u32, decrypt: bool, len: usize) {
        let padded = if mode == 2 {
            len
        } else {
            len.div_ceil(16) * 16
        };
        write(dev, ENDIAN, read(dev, ENDIAN) | 1);
        for i in 0..key.len() / 4 {
            let word = le(&key[key.len() - 4 * i - 4..key.len() - 4 * i]);
            if i < 4 {
                write(dev, KEY0 + 4 * i as u64, word);
            } else {
                write(dev, KEY_EXT0 + 4 * (i - 4) as u64, word);
            }
        }
        for i in 0..iv.len() / 4 {
            write(
                dev,
                IV0 + 4 * i as u64,
                le(&iv[iv.len() - 4 * i - 4..iv.len() - 4 * i]),
            );
        }
        let kmode = (key.len() / 8 - 2) as u32;
        let ctl = read(dev, MODE_CTL);
        write(dev, MODE_CTL, (ctl & !(3 << 3)) | (kmode << 3));
        let ctl = read(dev, MODE_CTL);
        write(dev, MODE_CTL, (ctl & !7) | mode);
        write(dev, ENCRYPT_SEL, u32::from(decrypt));
        write(dev, AAD_NUM, (aad.len() as u32).wrapping_sub(1));
        write(dev, PC_NUM, (padded as u32).wrapping_sub(1));
        write(dev, AES_EN, read(dev, AES_EN) | 1);
        if mode == 2 {
            for chunk in aad.chunks(4) {
                let mut word = [0u8; 4];
                word[..chunk.len()].copy_from_slice(chunk);
                assert_eq!(read(dev, DATA_IN_FLAG), 1);
                write(dev, AAD_DATA, u32::from_le_bytes(word));
            }
        }
    }

    /// `aes_process`: at most 80 bytes in, then everything out.
    fn process(dev: &Aes, input: &[u8], mode: u32) -> Vec<u8> {
        let mut out = Vec::new();
        for piece in input.chunks(80) {
            let mut words = 0;
            for chunk in piece.chunks(4) {
                let mut word = [0u8; 4];
                word[..chunk.len()].copy_from_slice(chunk);
                assert_eq!(read(dev, DATA_IN_FLAG), 1);
                write(dev, TEXT_DATA, u32::from_le_bytes(word));
                words += 1;
            }
            if mode != 2 {
                while words % 4 != 0 {
                    write(dev, TEXT_DATA, 0);
                    words += 1;
                }
            }
            for _ in 0..words {
                assert_eq!(read(dev, DATA_OUT_FLAG), 1);
                out.extend_from_slice(&read(dev, OUT_DATA).to_le_bytes());
            }
        }
        out.truncate(input.len().div_ceil(16) * 16);
        if mode == 2 {
            out.truncate(input.len());
        }
        out
    }

    /// `gcm_get_tag`, including its check.
    fn get_tag(dev: &Aes) -> (Vec<u8>, u32) {
        let mut tag = Vec::new();
        for i in (0..4).rev() {
            tag.extend_from_slice(&read(dev, OUT_TAG0 + 4 * i).to_be_bytes());
        }
        assert_eq!(read(dev, TAG_IN_FLAG), 1);
        for k in 0..4 {
            write(
                dev,
                IN_TAG0 + 4 * k as u64,
                le(&tag[4 * (3 - k)..4 * (3 - k) + 4]),
            );
        }
        let chk = read(dev, TAG_CHK);
        write(dev, TAG_CLEAR, 0);
        (tag, chk)
    }

    fn run(key: &str, iv: &str, mode: u32, decrypt: bool, input: &str) -> Vec<u8> {
        let dev = Aes::default();
        let input = unhex(input);
        init(
            &dev,
            &unhex(key),
            &unhex(iv),
            &[],
            mode,
            decrypt,
            input.len(),
        );
        let out = process(&dev, &input, mode);
        assert_eq!(read(&dev, FINISH), 1);
        out
    }

    #[test]
    fn fips_197_appendix_c() {
        let pt = "00112233445566778899aabbccddeeff";
        for (key, ct) in [
            (
                "000102030405060708090a0b0c0d0e0f",
                "69c4e0d86a7b0430d8cdb78070b4c55a",
            ),
            (
                "000102030405060708090a0b0c0d0e0f1011121314151617",
                "dda97ca4864cdfe06eaf70a0ec0d7191",
            ),
            (
                "000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f",
                "8ea2b7ca516745bfeafc49904b496089",
            ),
        ] {
            assert_eq!(run(key, "", 0, false, pt), unhex(ct), "encrypt, {key}");
            assert_eq!(run(key, "", 0, true, ct), unhex(pt), "decrypt, {key}");
        }
    }

    const SP_PT: &str = "6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e51\
                         30c81c46a35ce411e5fbc1191a0a52eff69f2445df4f9b17ad2b417be66c3710";
    const KEY128: &str = "2b7e151628aed2a6abf7158809cf4f3c";
    const KEY256: &str = "603deb1015ca71be2b73aef0857d77811f352c073b6108d72d9810a30914dff4";
    const IV: &str = "000102030405060708090a0b0c0d0e0f";

    #[test]
    fn sp_800_38a_ecb_and_cbc() {
        for (key, mode, iv, ct) in [
            (
                KEY128,
                0,
                "",
                "3ad77bb40d7a3660a89ecaf32466ef97f5d3d58503b9699de785895a96fdbaaf\
                 43b1cd7f598ece23881b00e3ed0306887b0c785e27e8ad3f8223207104725dd4",
            ),
            (
                KEY256,
                0,
                "",
                "f3eed1bdb5d2a03c064b5a7e3db181f8591ccb10d410ed26dc5ba74a31362870\
                 b6ed21b99ca6f4f9f153e7b1beafed1d23304b7a39f9f3ff067d8d8f9e24ecc7",
            ),
            (
                KEY128,
                1,
                IV,
                "7649abac8119b246cee98e9b12e9197d5086cb9b507219ee95db113a917678b2\
                 73bed6b8e3c1743b7116e69e222295163ff1caa1681fac09120eca307586e1a7",
            ),
            (
                KEY256,
                1,
                IV,
                "f58c4c04d6e5f1ba779eabfb5f7bfbd69cfc4e967edb808d679f777bc6702c7d\
                 39f23369a9d9bacfa530e26304231461b2eb05e2c39be9fcda6c19078c6a9d1b",
            ),
        ] {
            assert_eq!(run(key, iv, mode, false, SP_PT), unhex(ct), "{key} {mode}");
            assert_eq!(run(key, iv, mode, true, ct), unhex(SP_PT), "{key} {mode}");
        }
    }

    /// The GCM specification's test cases (McGrew and Viega, *The
    /// Galois/Counter Mode of Operation*, which SP 800-38D cites).
    #[test]
    fn gcm_test_cases() {
        let p4 = "d9313225f88406e5a55909c5aff5269a86a7a9531534f7da2e4c303d8a318a72\
                  1c3c0c95956809532fcf0e2449a6b525b16aedf5aa0de657ba637b39";
        let a4 = "feedfacedeadbeeffeedfacedeadbeefabaddad2";
        for (key, iv, aad, pt, ct, tag) in [
            // Test case 1: nothing at all.
            (
                "00000000000000000000000000000000",
                "000000000000000000000000",
                "",
                "",
                "",
                "58e2fccefa7e3061367f1d57a4e7455a",
            ),
            // Test case 2: one zero block.
            (
                "00000000000000000000000000000000",
                "000000000000000000000000",
                "",
                "00000000000000000000000000000000",
                "0388dace60b6a392f328c2b971b2fe78",
                "ab6e47d42cec13bdf53a67b21257bddf",
            ),
            // Test case 4: AAD, and a text that ends mid-word.
            (
                "feffe9928665731c6d6a8f9467308308",
                "cafebabefacedbaddecaf888",
                a4,
                p4,
                "42831ec2217774244b7221b784d0d49ce3aa212f2c02a4e035c17e2329aca12e\
                 21d514b25466931c7d8f6a5aac84aa051ba30b396a0aac973d58e091",
                "5bc94fbc3221a5db94fae95ae7121a47",
            ),
            // Test case 16: the same with AES-256.
            (
                "feffe9928665731c6d6a8f9467308308feffe9928665731c6d6a8f9467308308",
                "cafebabefacedbaddecaf888",
                a4,
                p4,
                "522dc1f099567d07f47f37a32a84427d643a8cdcbfe5c0c97598a2bd2555d1aa\
                 8cb08e48590dbb3da7b08b1056828838c5f61e6393ba7a0abcc9f662",
                "76fc6ece0f4e1768cddf8853bb2d551b",
            ),
        ] {
            for decrypt in [false, true] {
                let dev = Aes::default();
                let (input, want) = if decrypt { (ct, pt) } else { (pt, ct) };
                let input = unhex(input);
                init(
                    &dev,
                    &unhex(key),
                    &unhex(iv),
                    &unhex(aad),
                    2,
                    decrypt,
                    input.len(),
                );
                assert_eq!(process(&dev, &input, 2), unhex(want), "{key} {decrypt}");
                assert_eq!(read(&dev, FINISH), 1);
                let (got, chk) = get_tag(&dev);
                assert_eq!(got, unhex(tag), "tag, {key} {decrypt}");
                assert_eq!(chk, 2, "the SDK's self-check passes");
                assert_eq!(read(&dev, TAG_CHK), 0, "tag_clear");
            }
        }
    }

    #[test]
    fn a_wrong_tag_fails_the_check() {
        let dev = Aes::default();
        init(&dev, &[0; 16], &[0; 12], &[], 2, true, 16);
        process(&dev, &[0; 16], 2);
        for k in 0..4 {
            write(&dev, IN_TAG0 + 4 * k, 0x1234_5678);
        }
        assert_eq!(read(&dev, TAG_CHK), 1);
    }

    #[test]
    fn req_asks_for_a_burst_of_output() {
        use crate::core::sync::{AtomicU32, Ordering};
        use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};

        #[derive(Debug, Default)]
        struct Probe(AtomicU32);
        impl WireSink for Probe {
            fn set_level(&self, _src: WireId, _line: u32, level: Level) {
                self.0.store(u32::from(level.is_high()), Ordering::Relaxed);
            }
        }
        let dev = Aes::default();
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        dev.connect(REQ_PIN, WireSource::new(wire, id)).unwrap();
        let key = unhex(KEY128);
        init(&dev, &key, &[], &[], 0, false, 32);
        write(&dev, DMA_SEL, 1);
        let pt = unhex(SP_PT);
        for chunk in pt[..12].chunks(4) {
            write(&dev, TEXT_DATA, le(chunk));
        }
        assert_eq!(probe.0.load(Ordering::Relaxed), 0, "no block yet");
        write(&dev, TEXT_DATA, le(&pt[12..16]));
        assert_eq!(probe.0.load(Ordering::Relaxed), 1, "a block waiting");
        for _ in 0..4 {
            read(&dev, OUT_DATA);
        }
        assert_eq!(probe.0.load(Ordering::Relaxed), 0, "drained");
    }

    #[test]
    fn a_debug_access_changes_nothing() {
        let dev = Aes::default();
        init(&dev, &unhex(KEY128), &[], &[], 0, false, 16);
        for chunk in unhex(SP_PT)[..16].chunks(4) {
            write(&dev, TEXT_DATA, le(chunk));
        }
        let before = dev.regs.state.lock().clone();
        let mut w = [0u8; 4];
        for offset in (0..0x100).step_by(4) {
            dev.regs.read(offset, &mut w, MemAttrs::DEBUG).unwrap();
        }
        assert_eq!(
            dev.regs.write(TEXT_DATA, &[0; 4], MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        assert_eq!(dev.regs.state.lock().clone(), before);
        assert_eq!(read(&dev, OUT_DATA), le(&unhex("3ad77bb4")));
    }

    #[test]
    fn a_block_never_programmed_round_trips() {
        // The state a board snapshot finds it in when firmware never touched
        // it: no key loaded, so a key length of zero.
        let saved = Aes::default();
        let restored = Aes::default();
        crate::dev::k210::round_trip(&saved, &restored);
    }

    #[test]
    fn a_snapshot_mid_gcm_round_trips_and_finishes_the_same() {
        let saved = Aes::default();
        let key = unhex("feffe9928665731c6d6a8f9467308308");
        let pt = unhex(
            "d9313225f88406e5a55909c5aff5269a86a7a9531534f7da2e4c303d8a318a72\
             1c3c0c95956809532fcf0e2449a6b525b16aedf5aa0de657ba637b39",
        );
        let aad = unhex("feedfacedeadbeeffeedfacedeadbeefabaddad2");
        init(
            &saved,
            &key,
            &unhex("cafebabefacedbaddecaf888"),
            &aad,
            2,
            false,
            pt.len(),
        );
        // A block and a word in, one block's output read.
        for chunk in pt[..20].chunks(4) {
            write(&saved, TEXT_DATA, le(chunk));
        }
        read(&saved, OUT_DATA);
        let restored = Aes::default();
        crate::dev::k210::round_trip(&saved, &restored);
        let before = saved.regs.state.lock().clone();
        assert_eq!(before, restored.regs.state.lock().clone());
        for chunk in pt[20..].chunks(4) {
            let mut word = [0u8; 4];
            word[..chunk.len()].copy_from_slice(chunk);
            write(&restored, TEXT_DATA, u32::from_le_bytes(word));
        }
        let (tag, _) = get_tag(&restored);
        assert_eq!(tag, unhex("5bc94fbc3221a5db94fae95ae7121a47"));
        Device::reset(&saved, ResetKind::Cold);
        assert_eq!(saved.regs.state.lock().clone(), State::default());
    }
}
