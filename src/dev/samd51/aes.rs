//! The SAM D5x AES engine (`samd51.aes`; DS60001507N §42).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `SWRST`, `ENABLE`, `AESMODE` (4:2), `CFBS` (7:5), `KEYSIZE` (9:8), `CIPHER` (10), `STARTMODE` (11), `LOD`, `KEYGEN`, `XORKEY`, `CTYPE` |
//! | `0x04` | `CTRLB`: `START` (0), `NEWMSG` (1), `EOM` (2), `GFMUL` (3) |
//! | `0x05`, `0x06`, `0x07` | `INTENCLR`, `INTENSET`, `INTFLAG`: `ENCCMP` (0), `GFMCMP` (1) |
//! | `0x08` | `DATABUFPTR`: which word of `INDATA` is next |
//! | `0x0c`…`0x28` | `KEYWORD0-7`: write-only |
//! | `0x38` | `INDATA`: the block in, then out, a word at a time |
//! | `0x3c`…`0x48` | `INTVECTV0-3`: write-only |
//! | `0x5c`, `0x6c`, `0x80`, `0x84` | `HASHKEY0-3`, `GHASH0-3`, `CIPLEN`, `RANDSEED` |
//!
//! A block is written to `INDATA` four words at a time, `DATABUFPTR` moving
//! on with each; it is processed when `CTRLB.START` is written (manual
//! start), or when its last word arrives (`STARTMODE` auto). `ENCCMP` is
//! then set, and the result is read back through `INDATA` the same way; the
//! flag clears when the last relevant word of the result has been read, or
//! when written one (§42.6.2). The key is `KEYSIZE`'s 128, 192 or 256 bits
//! of `KEYWORD`, a word at a time in the order the FIPS-197 key bytes run,
//! and `CIPHER` 1 encrypts. With `XORKEY` set a `KEYWORD` write XORs into the
//! key instead of replacing it; any `KEYWORD` write clears `GHASH`
//! (§42.8.12).
//!
//! The modes, each chaining from `INTVECTV` at the first block after the
//! engine is enabled or a block started with `NEWMSG` (§42.6.2.3):
//!
//! * ECB, CBC and OFB.
//! * CFB with 128-, 64-, 32-, 16- or 8-bit segments (`CFBS`): the narrow
//!   ones take and give one or two words (Table 42-1), and auto start fires
//!   when those are written.
//! * CTR, whose counter is "16 bits" (§42.6.2.3): the chaining register's
//!   last two bytes count, big-endian, and wrap without carrying.
//! * CCM (`AESMODE` 5): CTR, or with `LOD` set a CBC-MAC from a zero block,
//!   the running MAC the output (§42.6.2.4). `LOD` in any mode makes a write
//!   to `INDATA`, not the read of the result, clear `ENCCMP`; nothing needs
//!   reading between blocks.
//! * GCM (`AESMODE` 6, §42.6.3), the data sheet's procedure step by step: an
//!   ECB encryption with `CIPLEN` zero leaves its result in `HASHKEY` (the
//!   hash key generation of §42.6.3.1.1); a start with `CTRLB.GFMUL` set
//!   multiplies `GHASH ⊕ INDATA` by `HASHKEY` in GF(2^128) into `GHASH` and
//!   sets `GFMCMP`, with no cipher; any other start is a block of CTR with
//!   GCM's 32-bit increment whose ciphertext — the output encrypting, the
//!   input decrypting — is folded into `GHASH` the same way, and the block
//!   started with `CTRLB.EOM` is cut to `CIPLEN`'s remainder first, the rest
//!   zero, as GHASH pads. `GHASH` and `HASHKEY` hold their 16 bytes in the
//!   order `INDATA`'s words do, which is what lets the tag step load
//!   `GHASH` into `INDATA` word for word. The GF(2^128) product is SP
//!   800-38D's Algorithm 1; the whole is checked against the GCM
//!   specification's Test Case 4.
//!
//! The two DMA requests (§42.5.4; `AES_DMAC_ID_WR` 81 and `_RD` 82) serve
//! auto start: `dma-wr` asks for input while no result waits to be read
//! (in `LOD` mode, always), `dma-rd` for the result while one does.
//!
//! The processing time is not modelled — the result is there when the start
//! completes, so `INDATA` never reads the zeros it does mid-operation, and
//! `KEYGEN` (precomputing the decryption key schedule, a latency only) has
//! nothing to do. The DPA countermeasures (`CTYPE`, `RANDSEED`) change only
//! timing and power, and are storage.
//!
//! Sources: the DS section above; offsets from the SAMD51 DFP's
//! `component/aes.h` and the DMA trigger numbers from `instance/aes.h`
//! (Apache-2.0, © Microchip Technology Inc.); the cipher from FIPS-197
//! through `purecrypto`, checked against Appendix C; the modes from NIST SP
//! 800-38A and 800-38D. No
//! emulator source of any licence was consulted.

use purecrypto::cipher::{Aes128, Aes192, Aes256, BlockCipher};

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::Level;
use crate::machine::validate::PortDir;
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, merge, read_regs, write_regs};

const CLASS_NAME: &str = "samd51.aes";
const STATE_VERSION: u32 = 1;

const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
const CIPHER: u32 = 1 << 10;
const STARTMODE: u32 = 1 << 11;
const LOD: u32 = 1 << 12;
const XORKEY: u32 = 1 << 14;
const START: u32 = 1 << 0;
const NEWMSG: u32 = 1 << 1;
const EOM: u32 = 1 << 2;
const GFMUL: u32 = 1 << 3;
const ENCCMP: u32 = 1 << 0;
const GFMCMP: u32 = 1 << 1;

const ECB: u32 = 0;
const CBC: u32 = 1;
const OFB: u32 = 2;
const CFB: u32 = 3;
const CTR: u32 = 4;
const CCM: u32 = 5;
const GCM: u32 = 6;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrla: u32,
    ctrlb: u32,
    inten: u32,
    flag: u32,
    ptr: u32,
    dbgctrl: u32,
    key: [u32; 8],
    input: [u32; 4],
    output: [u32; 4],
    iv: [u32; 4],
    chain: [u8; 16],
    /// The next block starts a message: chain from `INTVECTV`.
    fresh: bool,
    /// Output words read since the last block.
    read: u32,
    hashkey: [u32; 4],
    ghash: [u32; 4],
    ciplen: u32,
    randseed: u32,
}

impl State {
    fn fresh() -> State {
        State {
            ctrla: 0,
            ctrlb: 0,
            inten: 0,
            flag: 0,
            ptr: 0,
            dbgctrl: 0,
            key: [0; 8],
            input: [0; 4],
            output: [0; 4],
            iv: [0; 4],
            chain: [0; 16],
            fresh: true,
            read: 0,
            hashkey: [0; 4],
            ghash: [0; 4],
            ciplen: 0,
            randseed: 0,
        }
    }

    fn key_bytes(&self) -> [u8; 32] {
        let mut b = [0u8; 32];
        for (i, w) in self.key.iter().enumerate() {
            b[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
        }
        b
    }

    /// One block of the raw cipher.
    fn cipher(&self, block: &mut [u8; 16], encrypt: bool) {
        let key = self.key_bytes();
        macro_rules! with {
            ($t:ty, $n:expr) => {{
                let k: [u8; $n] = key[..$n].try_into().expect("a key's bytes");
                let c = <$t>::new(&k);
                if encrypt {
                    c.encrypt_block(block);
                } else {
                    c.decrypt_block(block);
                }
            }};
        }
        match self.ctrla >> 8 & 3 {
            1 => with!(Aes192, 24),
            2 => with!(Aes256, 32),
            _ => with!(Aes128, 16),
        }
    }

    /// The bytes of a CFB segment: `CFBS` 0-4 is 128, 64, 32, 16 or 8 bits.
    fn segment(&self) -> usize {
        match self.ctrla >> 5 & 7 {
            1 => 8,
            2 => 4,
            3 => 2,
            4 => 1,
            _ => 16,
        }
    }

    /// How many `INDATA` words a block takes in and gives out: all four,
    /// except for the narrow CFB segments (Table 42-1).
    fn words(&self) -> u32 {
        if self.ctrla >> 2 & 7 == CFB {
            (self.segment() as u32).div_ceil(4)
        } else {
            4
        }
    }

    /// The input block, its bytes in the order the words carry them.
    fn input_bytes(&self) -> [u8; 16] {
        let mut data = [0u8; 16];
        for (i, w) in self.input.iter().enumerate() {
            data[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
        }
        data
    }

    /// `GHASH` = (`GHASH` ⊕ `x`) • `HASHKEY`.
    fn ghash_update(&mut self, x: &[u8; 16]) {
        let mut y = words_to_bytes(&self.ghash);
        y.iter_mut().zip(x).for_each(|(a, b)| *a ^= b);
        let h = words_to_bytes(&self.hashkey);
        self.ghash = bytes_to_words(&gf128_mul(&y, &h));
    }

    /// A start: a GF(2^128) multiplication if `CTRLB.GFMUL` is set, a block
    /// of the cipher otherwise.
    fn start(&mut self) {
        if self.ctrlb & GFMUL != 0 && self.ctrla >> 2 & 7 == GCM {
            let data = self.input_bytes();
            self.ghash_update(&data);
            self.flag |= GFMCMP;
            self.ptr = 0;
        } else {
            self.process();
        }
    }

    /// Process the input block into the output.
    fn process(&mut self) {
        let data = self.input_bytes();
        let mode = self.ctrla >> 2 & 7;
        if self.fresh {
            self.chain = if mode == CCM && self.ctrla & LOD != 0 {
                // CBC-MAC "uses a zero block as the initialization
                // vector" (§42.6.2.4).
                [0; 16]
            } else {
                words_to_bytes(&self.iv)
            };
            self.fresh = false;
        }
        let encrypt = self.ctrla & CIPHER != 0;
        let xor = |a: &mut [u8; 16], b: &[u8; 16]| a.iter_mut().zip(b).for_each(|(x, y)| *x ^= y);
        let out = match mode {
            ECB => {
                let mut b = data;
                self.cipher(&mut b, encrypt);
                // Hash key generation (§42.6.3.1.1): an ECB encryption,
                // with CIPLEN zero, leaves its result in HASHKEY.
                if encrypt && self.ciplen == 0 {
                    self.hashkey = bytes_to_words(&b);
                }
                b
            }
            CBC => {
                if encrypt {
                    let mut b = data;
                    xor(&mut b, &self.chain);
                    self.cipher(&mut b, true);
                    self.chain = b;
                    b
                } else {
                    let mut b = data;
                    self.cipher(&mut b, false);
                    xor(&mut b, &self.chain);
                    self.chain = data;
                    b
                }
            }
            OFB => {
                let mut k = self.chain;
                self.cipher(&mut k, true);
                self.chain = k;
                let mut b = data;
                xor(&mut b, &k);
                b
            }
            CFB => {
                let n = self.segment();
                let mut k = self.chain;
                self.cipher(&mut k, true);
                let mut b = [0u8; 16];
                for i in 0..n {
                    b[i] = data[i] ^ k[i];
                }
                // The register shifts left by a segment and takes in the
                // ciphertext segment (SP 800-38A §6.3).
                let seg = if encrypt { b } else { data };
                self.chain.copy_within(n.., 0);
                self.chain[16 - n..].copy_from_slice(&seg[..n]);
                b
            }
            CTR | CCM if mode == CTR || self.ctrla & LOD == 0 => {
                let mut k = self.chain;
                self.cipher(&mut k, true);
                // "The size of the block counter embedded in the module is
                // 16 bits" (§42.6.2.3): the last two bytes count and wrap.
                let c = u16::from_be_bytes([self.chain[14], self.chain[15]]).wrapping_add(1);
                self.chain[14..].copy_from_slice(&c.to_be_bytes());
                let mut b = data;
                xor(&mut b, &k);
                b
            }
            CCM => {
                // LOD in CCM: CBC-MAC, the running MAC the output.
                let mut b = data;
                xor(&mut b, &self.chain);
                self.cipher(&mut b, true);
                self.chain = b;
                b
            }
            GCM => {
                let mut k = self.chain;
                self.cipher(&mut k, true);
                // GCM's inc32 (SP 800-38D §6.2), as the figure in §42.6.3
                // has it.
                let c = u32::from_be_bytes(self.chain[12..].try_into().expect("a word")).wrapping_add(1);
                self.chain[12..].copy_from_slice(&c.to_be_bytes());
                let mut b = data;
                xor(&mut b, &k);
                // The hash runs over the ciphertext: the output encrypting,
                // the input decrypting. The last block of a message is cut
                // to CIPLEN's remainder, the rest of it zero, as GHASH pads.
                let mut c = if encrypt { b } else { data };
                let tail = (self.ciplen % 16) as usize;
                if self.ctrlb & EOM != 0 && tail != 0 {
                    c[tail..].fill(0);
                }
                self.ghash_update(&c);
                b
            }
            // The reserved code: nothing to do.
            _ => data,
        };
        self.output = bytes_to_words(&out);
        self.flag |= ENCCMP;
        self.read = 0;
        self.ptr = 0;
    }
}

fn words_to_bytes(w: &[u32; 4]) -> [u8; 16] {
    let mut b = [0u8; 16];
    for (i, w) in w.iter().enumerate() {
        b[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
    }
    b
}

fn bytes_to_words(b: &[u8; 16]) -> [u32; 4] {
    let mut w = [0u32; 4];
    for (i, w) in w.iter_mut().enumerate() {
        *w = u32::from_le_bytes(b[4 * i..4 * i + 4].try_into().expect("a word"));
    }
    w
}

/// The product of two blocks in GF(2^128), SP 800-38D §6.3 Algorithm 1: the
/// first byte's top bit is the coefficient of x^0, and R = 11100001 || 0^120.
fn gf128_mul(x: &[u8; 16], y: &[u8; 16]) -> [u8; 16] {
    let x = u128::from_be_bytes(*x);
    let mut v = u128::from_be_bytes(*y);
    let mut z = 0u128;
    for i in 0..128 {
        if x >> (127 - i) & 1 != 0 {
            z ^= v;
        }
        v = if v & 1 != 0 { (v >> 1) ^ (0xe1 << 120) } else { v >> 1 };
    }
    z.to_be_bytes()
}

/// A SAM D5x AES engine.
#[derive(Debug)]
pub struct Aes {
    state: Mutex<State>,
    /// The DMA request levels last driven (`dma-wr`, `dma-rd`): derived,
    /// re-driven by `announce`.
    driven: Mutex<(bool, bool)>,
}

impl Aes {
    /// Drive the two DMA requests (§42.5.4). They serve auto start mode,
    /// the one "the DMA operation uses": the write request asks for input
    /// while no result is waiting to be read (in LOD mode, where no read is
    /// needed, always), the read request for the result while one is.
    fn drive_dma(&self, ctx: &mut Ctx<'_>, force: bool) {
        let (wr, rd) = {
            let s = self.state.lock();
            let on = s.ctrla & ENABLE != 0 && s.ctrla & STARTMODE != 0;
            let done = s.flag & ENCCMP != 0;
            (on && (!done || s.ctrla & LOD != 0), on && done && s.ctrla & LOD == 0)
        };
        let mut driven = self.driven.lock();
        if force || driven.0 != wr {
            ctx.drive(0, Level::from_bool(wr));
        }
        if force || driven.1 != rd {
            ctx.drive(1, Level::from_bool(rd));
        }
        *driven = (wr, rd);
    }
}

fn layout(at: u32) -> Option<periph::Place> {
    Some(match at {
        0x00..=0x03 => (0, 0x00, 4),
        0x04 => (1, 0x04, 1),
        0x05 => (2, 0x05, 1),
        0x06 => (3, 0x06, 1),
        0x07 => (4, 0x07, 1),
        0x08 => (5, 0x08, 1),
        0x09 => (6, 0x09, 1),
        0x0c..=0x2b => {
            let n = (at - 0x0c) / 4;
            (0x10 + n, 0x0c + 4 * n, 4)
        }
        0x38..=0x3b => (7, 0x38, 4),
        0x3c..=0x4b => {
            let n = (at - 0x3c) / 4;
            (0x20 + n, 0x3c + 4 * n, 4)
        }
        0x5c..=0x6b => {
            let n = (at - 0x5c) / 4;
            (0x30 + n, 0x5c + 4 * n, 4)
        }
        0x6c..=0x7b => {
            let n = (at - 0x6c) / 4;
            (0x40 + n, 0x6c + 4 * n, 4)
        }
        0x80..=0x83 => (8, 0x80, 4),
        0x84..=0x87 => (9, 0x84, 4),
        _ => return None,
    })
}

impl Aes {
    fn read_locked(&self, offset: u32, mask: u32, debug: bool) -> u32 {
        let mut s = self.state.lock();
        read_regs(offset, mask, layout, |id| match id {
            0 => s.ctrla,
            1 => s.ctrlb,
            2 | 3 => s.inten,
            4 => s.flag,
            5 => s.ptr,
            6 => s.dbgctrl,
            7 => {
                let w = s.output[(s.ptr & 3) as usize];
                if !debug {
                    s.ptr = (s.ptr + 1) % s.words();
                    s.read += 1;
                    // ENCCMP clears once the relevant output words are read
                    // (Table 42-1); in LOD mode a write clears it instead.
                    if s.read == s.words() && s.ctrla & LOD == 0 {
                        s.flag &= !ENCCMP;
                    }
                }
                w
            }
            0x40..=0x43 => s.ghash[(id - 0x40) as usize],
            0x30..=0x33 => s.hashkey[(id - 0x30) as usize],
            8 => s.ciplen,
            // KEYWORD, INTVECTV and RANDSEED are write-only.
            _ => 0,
        })
    }

    fn write_locked(&self, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        write_regs(offset, value, mask, layout, |id, v, m| match id {
            0 => {
                if v & SWRST != 0 {
                    *s = State::fresh();
                    return;
                }
                let was = s.ctrla & ENABLE != 0;
                // Everything but ENABLE is enable-protected.
                let writable = if was { ENABLE } else { 0x000f_7ffe };
                s.ctrla = merge(s.ctrla, v, m & writable);
                if s.ctrla & ENABLE != 0 && !was {
                    s.fresh = true;
                }
            }
            1 => {
                s.ctrlb = v & 0x0e;
                if v & NEWMSG != 0 {
                    s.fresh = true;
                }
                if v & START != 0 && s.ctrla & ENABLE != 0 {
                    s.start();
                }
            }
            2 => s.inten &= !v,
            3 => s.inten |= v & 3,
            4 => s.flag &= !v,
            5 => s.ptr = v & 3,
            6 => s.dbgctrl = v & 1,
            7 => {
                let i = (s.ptr & 3) as usize;
                s.input[i] = merge(s.input[i], v, m);
                // The pointer wraps within the relevant words (Table 42-1).
                s.ptr = (s.ptr + 1) % s.words();
                if s.ctrla & LOD != 0 {
                    s.flag &= !ENCCMP;
                }
                if s.ptr == 0 && s.ctrla & STARTMODE != 0 && s.ctrla & ENABLE != 0 {
                    s.start();
                }
            }
            0x10..=0x17 => {
                let n = (id - 0x10) as usize;
                s.key[n] = if s.ctrla & XORKEY != 0 {
                    s.key[n] ^ v
                } else {
                    merge(s.key[n], v, m)
                };
                // "Writing a new key to KEYWORD registers causes GHASH to be
                // initialized with zeroes" (§42.8.12).
                s.ghash = [0; 4];
            }
            0x20..=0x23 => {
                let n = (id - 0x20) as usize;
                s.iv[n] = merge(s.iv[n], v, m);
            }
            0x30..=0x33 => {
                let n = (id - 0x30) as usize;
                s.hashkey[n] = merge(s.hashkey[n], v, m);
            }
            0x40..=0x43 => {
                let n = (id - 0x40) as usize;
                s.ghash[n] = merge(s.ghash[n], v, m);
            }
            8 => s.ciplen = merge(s.ciplen, v, m),
            9 => s.randseed = merge(s.randseed, v, m),
            _ => {}
        });
    }

}

impl Peripheral for Aes {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // INTFLAG (§42.5.8).
        periph::exempt_ranges(offset, &[(0x07, 0x08)])
    }

    fn read(&self, ctx: &mut Ctx<'_>, offset: u32, mask: u32, debug: bool) -> u32 {
        let v = self.read_locked(offset, mask, debug);
        if !debug {
            self.drive_dma(ctx, false);
        }
        v
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        self.write_locked(offset, value, mask);
        self.drive_dma(ctx, false);
    }

    fn outputs(&self) -> &[&'static str] {
        &["dma-wr", "dma-rd"]
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        self.drive_dma(ctx, true);
    }

    fn irq(&self) -> u32 {
        let s = self.state.lock();
        u32::from(s.flag & s.inten != 0)
    }

    fn reset(&self, _kind: ResetKind) {
        *self.state.lock() = State::fresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for v in [s.ctrla, s.ctrlb, s.inten, s.flag, s.ptr, s.dbgctrl, s.read, s.ciplen, s.randseed] {
            w.write_u32(v)?;
        }
        for v in s
            .key
            .iter()
            .chain(&s.input)
            .chain(&s.output)
            .chain(&s.iv)
            .chain(&s.hashkey)
            .chain(&s.ghash)
        {
            w.write_u32(*v)?;
        }
        w.write_bytes(&s.chain)?;
        w.write_bool(s.fresh)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::fresh();
        s.ctrla = r.read_u32()? & 0x000f_7ffe;
        s.ctrlb = r.read_u32()? & 0x0e;
        s.inten = r.read_u32()? & 3;
        s.flag = r.read_u32()? & 3;
        s.ptr = r.read_u32()? & 3;
        s.dbgctrl = r.read_u32()? & 1;
        s.read = r.read_u32()?.min(4);
        s.ciplen = r.read_u32()?;
        s.randseed = r.read_u32()?;
        let mut words = [0u32; 32];
        for w in &mut words {
            *w = r.read_u32()?;
        }
        s.key.copy_from_slice(&words[0..8]);
        s.input.copy_from_slice(&words[8..12]);
        s.output.copy_from_slice(&words[12..16]);
        s.iv.copy_from_slice(&words[16..20]);
        s.hashkey.copy_from_slice(&words[20..24]);
        s.ghash.copy_from_slice(&words[24..28]);
        let chain = r.read_bytes()?;
        if chain.len() == 16 {
            s.chain.copy_from_slice(chain);
        }
        s.fresh = r.read_bool()?;
        *self.state.lock() = s;
        Ok(())
    }
}

/// The `samd51.aes` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x AES: AES-128/192/256 in ECB, CBC, OFB, CFB, CTR, CCM and GCM, with DMA requests",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Aes>> {
    periph::build(props, |_, _| {
        Ok(Aes {
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh()),
            driven: Mutex::with_rank(LockRank::DEVICE, (false, false)),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &[periph::IRQ_PIN])
        .port("dma-wr", PortDir::Out)
        .port("dma-rd", PortDir::Out)
);

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec::Vec;

    fn words(bytes: &[u8]) -> Vec<u32> {
        bytes
            .chunks(4)
            .map(|c| u32::from_le_bytes(c.try_into().unwrap()))
            .collect()
    }

    fn hex(s: &str) -> Vec<u8> {
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
            .collect()
    }

    fn run(a: &Block<Aes>, block: &[u8]) -> Vec<u8> {
        for w in words(block) {
            a.poke(0x38, w);
        }
        a.poke_n(0x04, 1, START);
        assert_eq!(a.peek_n(0x07, 1) & ENCCMP, ENCCMP);
        let out: Vec<u8> = (0..4).flat_map(|_| a.peek(0x38).to_le_bytes()).collect();
        assert_eq!(a.peek_n(0x07, 1) & ENCCMP, 0, "read out, ENCCMP clears");
        out
    }

    #[test]
    fn fips_197_appendix_c_in_ecb_for_every_key_size() {
        let plain = hex("00112233445566778899aabbccddeeff");
        let key: Vec<u8> = (0u8..32).collect();
        for (size, expect) in [
            (0, "69c4e0d86a7b0430d8cdb78070b4c55a"),
            (1, "dda97ca4864cdfe06eaf70a0ec0d7191"),
            (2, "8ea2b7ca516745bfeafc49904b496089"),
        ] {
            let a = build(&Props::new()).unwrap();
            for (i, w) in words(&key).iter().enumerate() {
                a.poke(0x0c + 4 * i as u32, *w);
            }
            a.poke(0x00, size << 8 | CIPHER | ENABLE);
            assert_eq!(run(&a, &plain), hex(expect), "key size {size}");
            // And back.
            a.poke(0x00, 0);
            a.poke(0x00, size << 8 | ENABLE);
            assert_eq!(run(&a, &hex(expect)), plain);
        }
    }

    #[test]
    fn cbc_chains_from_the_iv_and_auto_start_needs_no_start() {
        // NIST SP 800-38A F.2.1, the first two blocks.
        let key = hex("2b7e151628aed2a6abf7158809cf4f3c");
        let iv = hex("000102030405060708090a0b0c0d0e0f");
        let a = build(&Props::new()).unwrap();
        for (i, w) in words(&key).iter().enumerate() {
            a.poke(0x0c + 4 * i as u32, *w);
        }
        for (i, w) in words(&iv).iter().enumerate() {
            a.poke(0x3c + 4 * i as u32, *w);
        }
        a.poke(0x00, STARTMODE | CIPHER | CBC << 2 | ENABLE);
        for w in words(&hex("6bc1bee22e409f96e93d7e117393172a")) {
            a.poke(0x38, w);
        }
        let out: Vec<u8> = (0..4).flat_map(|_| a.peek(0x38).to_le_bytes()).collect();
        assert_eq!(out, hex("7649abac8119b246cee98e9b12e9197d"));
        for w in words(&hex("ae2d8a571e03ac9c9eb76fac45af8e51")) {
            a.poke(0x38, w);
        }
        let out: Vec<u8> = (0..4).flat_map(|_| a.peek(0x38).to_le_bytes()).collect();
        assert_eq!(out, hex("5086cb9b507219ee95db113a917678b2"));
    }

    #[test]
    fn ctr_counts_the_chaining_register() {
        // NIST SP 800-38A F.5.1, the first two blocks.
        let key = hex("2b7e151628aed2a6abf7158809cf4f3c");
        let ctr = hex("f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff");
        let a = build(&Props::new()).unwrap();
        for (i, w) in words(&key).iter().enumerate() {
            a.poke(0x0c + 4 * i as u32, *w);
        }
        for (i, w) in words(&ctr).iter().enumerate() {
            a.poke(0x3c + 4 * i as u32, *w);
        }
        a.poke(0x00, CIPHER | CTR << 2 | ENABLE);
        assert_eq!(
            run(&a, &hex("6bc1bee22e409f96e93d7e117393172a")),
            hex("874d6191b620e3261bef6864990db6ce")
        );
        assert_eq!(
            run(&a, &hex("ae2d8a571e03ac9c9eb76fac45af8e51")),
            hex("9806f66b7970fdff8617187bb9fffdff")
        );
    }

    fn key(a: &Block<Aes>, key: &[u8]) {
        for (i, w) in words(key).iter().enumerate() {
            a.poke(0x0c + 4 * i as u32, *w);
        }
    }

    fn iv(a: &Block<Aes>, iv: &[u8]) {
        for (i, w) in words(iv).iter().enumerate() {
            a.poke(0x3c + 4 * i as u32, *w);
        }
    }

    fn reg_bytes(a: &Block<Aes>, base: u32) -> Vec<u8> {
        (0..4).flat_map(|i| a.peek(base + 4 * i).to_le_bytes()).collect()
    }

    /// One GF(2^128) multiplication by HASHKEY, the way §42.6.3.1.2 starts
    /// it: GFMUL set, then START.
    fn gfmul(a: &Block<Aes>, block: &[u8]) {
        for w in words(block) {
            a.poke(0x38, w);
        }
        a.poke_n(0x04, 1, GFMUL);
        a.poke_n(0x04, 1, GFMUL | START);
        assert_eq!(a.peek_n(0x07, 1) & GFMCMP, GFMCMP);
        a.poke_n(0x07, 1, GFMCMP);
    }

    /// The GCM specification's Test Case 4 (McGrew and Viega, the vectors
    /// SP 800-38D points to): AES-128, a 96-bit IV, 20 bytes of AAD and 60
    /// of plaintext, so both the AAD and the last block are partial. Run
    /// through the five steps of §42.6.3.1.
    #[test]
    fn gcm_runs_the_data_sheet_procedure_to_the_specification_tag() {
        let k = hex("feffe9928665731c6d6a8f9467308308");
        let plain = hex(
            "d9313225f88406e5a55909c5aff5269a86a7a9531534f7da2e4c303d8a318a72\
             1c3c0c95956809532fcf0e2449a6b525b16aedf5aa0de657ba637b39",
        );
        let aad = hex("feedfacedeadbeeffeedfacedeadbeefabaddad2");
        let expect = hex(
            "42831ec2217774244b7221b784d0d49ce3aa212f2c02a4e035c17e2329aca12e\
             21d514b25466931c7d8f6a5aac84aa051ba30b396a0aac973d58e091",
        );
        let a = build(&Props::new()).unwrap();
        // 1. The hash key: ECB-encrypt zero with CIPLEN zero.
        a.poke(0x00, CIPHER | ECB << 2 | ENABLE);
        a.poke(0x80, 0);
        key(&a, &k);
        run(&a, &[0; 16]);
        let h = reg_bytes(&a, 0x5c);
        assert_eq!(h, hex("b83b533708bf535d0aa6e52980d53b78"));
        // 2. The AAD, zero-padded, through GHASH.
        a.poke(0x00, 0);
        a.poke(0x00, CIPHER | GCM << 2 | ENABLE);
        key(&a, &k);
        for chunk in aad.chunks(16) {
            let mut b = [0u8; 16];
            b[..chunk.len()].copy_from_slice(chunk);
            gfmul(&a, &b);
        }
        // 3. The plaintext, from J0 + 1, the last block marked EOM.
        a.poke_n(0x04, 1, NEWMSG);
        a.poke(0x80, plain.len() as u32);
        let mut j0 = hex("cafebabefacedbaddecaf888");
        j0.extend_from_slice(&[0, 0, 0, 1]);
        let mut j1 = j0.clone();
        j1[15] = 2;
        iv(&a, &j1);
        let mut cipher = Vec::new();
        let blocks: Vec<&[u8]> = plain.chunks(16).collect();
        for (i, chunk) in blocks.iter().enumerate() {
            let mut b = [0u8; 16];
            b[..chunk.len()].copy_from_slice(chunk);
            for w in words(&b) {
                a.poke(0x38, w);
            }
            let last = if i + 1 == blocks.len() { EOM } else { 0 };
            a.poke_n(0x04, 1, last);
            a.poke_n(0x04, 1, last | START);
            let out: Vec<u8> = (0..4).flat_map(|_| a.peek(0x38).to_le_bytes()).collect();
            cipher.extend_from_slice(&out[..chunk.len()]);
        }
        assert_eq!(cipher, expect);
        // The lengths block: [len(A)]64 || [len(C)]64, in bits.
        let mut lens = [0u8; 16];
        lens[..8].copy_from_slice(&(aad.len() as u64 * 8).to_be_bytes());
        lens[8..].copy_from_slice(&(plain.len() as u64 * 8).to_be_bytes());
        gfmul(&a, &lens);
        let s = reg_bytes(&a, 0x6c);
        // 4. The tag: CTR from J0 over GHASH.
        a.poke(0x00, 0);
        a.poke(0x00, CIPHER | CTR << 2 | ENABLE);
        iv(&a, &j0);
        for w in words(&s) {
            a.poke(0x38, w);
        }
        a.poke_n(0x04, 1, NEWMSG | START);
        let tag: Vec<u8> = (0..4).flat_map(|_| a.peek(0x38).to_le_bytes()).collect();
        assert_eq!(tag, hex("5bc94fbc3221a5db94fae95ae7121a47"));
    }

    #[test]
    fn a_new_key_clears_ghash_and_xorkey_xors() {
        let a = build(&Props::new()).unwrap();
        a.poke(0x6c, 0x1234_5678);
        a.poke(0x0c, 0xf0f0);
        assert_eq!(a.peek(0x6c), 0);
        a.poke(0x00, XORKEY);
        a.poke(0x0c, 0x0ff0);
        assert_eq!(a.peripheral().state.lock().key[0], 0xff00);
    }

    #[test]
    fn cfb8_takes_a_byte_at_a_time() {
        // NIST SP 800-38A F.3.7, CFB8-AES128.Encrypt, the first 18 bytes.
        let a = build(&Props::new()).unwrap();
        key(&a, &hex("2b7e151628aed2a6abf7158809cf4f3c"));
        iv(&a, &hex("000102030405060708090a0b0c0d0e0f"));
        a.poke(0x00, STARTMODE | CIPHER | 4 << 5 | CFB << 2 | ENABLE);
        let mut out = Vec::new();
        for b in hex("6bc1bee22e409f96e93d7e117393172aae2d") {
            a.poke(0x38, u32::from(b));
            assert_eq!(a.peek_n(0x07, 1) & ENCCMP, ENCCMP);
            out.push(a.peek(0x38) as u8);
            assert_eq!(a.peek_n(0x07, 1) & ENCCMP, 0, "one word read clears it");
        }
        assert_eq!(out, hex("3b79424c9c0dd436bace9e0ed4586a4f32b9"));
    }

    #[test]
    fn ccm_with_lod_is_a_cbc_mac_from_zero() {
        let a = build(&Props::new()).unwrap();
        key(&a, &hex("2b7e151628aed2a6abf7158809cf4f3c"));
        iv(&a, &hex("ffffffffffffffffffffffffffffffff"));
        a.poke(0x00, STARTMODE | LOD | CIPHER | CCM << 2 | ENABLE);
        for w in words(&hex("6bc1bee22e409f96e93d7e117393172a")) {
            a.poke(0x38, w);
        }
        assert_eq!(a.peek_n(0x07, 1) & ENCCMP, ENCCMP);
        // No read: the next write clears the flag.
        for w in words(&hex("ae2d8a571e03ac9c9eb76fac45af8e51")) {
            a.poke(0x38, w);
        }
        let mac: Vec<u8> = (0..4).flat_map(|_| a.peek(0x38).to_le_bytes()).collect();
        assert_eq!(mac, hex("b148c17f309ee692287ae57cf12add49"));
    }

    #[test]
    fn the_counter_is_sixteen_bits() {
        let a = build(&Props::new()).unwrap();
        key(&a, &[0; 16]);
        iv(&a, &hex("000000000000000000000000ffffffff"));
        a.poke(0x00, CIPHER | CTR << 2 | ENABLE);
        run(&a, &[0; 16]);
        assert_eq!(&a.peripheral().state.lock().chain[12..], &[0xff, 0xff, 0, 0]);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = build(&Props::new()).unwrap();
        a.poke(0x0c, 0x1234);
        a.poke(0x00, CBC << 2 | ENABLE);
        a.poke(0x38, 7);
        let b = build(&Props::new()).unwrap();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek_n(0x08, 1), 1);
    }
}
