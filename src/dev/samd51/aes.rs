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
//! flag clears when the fourth word of the result has been read, or when
//! written one (§42.6.2). The key is `KEYSIZE`'s 128, 192 or 256 bits of
//! `KEYWORD`, a word at a time in the order the FIPS-197 key bytes run, and
//! `CIPHER` 1 encrypts.
//!
//! The modes: ECB, CBC, OFB, CFB with 128-bit segments, and CTR (a 128-bit
//! big-endian counter in the chaining register), each chaining from
//! `INTVECTV` at the first block after the engine is enabled or a block
//! started with `NEWMSG` (§42.6.2.3). The processing time is not modelled:
//! the result is there when the start completes.
//!
//! **Not modelled**: GCM (`AESMODE` 5, the `GFMUL`/`GHASH`/`HASHKEY`
//! machinery and `CIPLEN`: storage), CFB segments narrower than 128 bits,
//! `LOD`, `KEYGEN`, `XORKEY`, the countermeasures (`CTYPE`, `RANDSEED`), and
//! the DMA requests.
//!
//! Sources: the DS section above; offsets from the SAMD51 DFP's
//! `component/aes.h` (Apache-2.0, © Microchip Technology Inc.); the cipher
//! from FIPS-197 through `purecrypto`, checked against Appendix C. No
//! emulator source of any licence was consulted.

use purecrypto::cipher::{Aes128, Aes192, Aes256, BlockCipher};

use crate::core::device::{DeviceClass, ResetKind};
use crate::core::error::Result;
use crate::core::props::Props;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, merge, read_regs, write_regs};

const CLASS_NAME: &str = "samd51.aes";
const STATE_VERSION: u32 = 1;

const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
const CIPHER: u32 = 1 << 10;
const STARTMODE: u32 = 1 << 11;
const START: u32 = 1 << 0;
const NEWMSG: u32 = 1 << 1;
const ENCCMP: u32 = 1 << 0;

const ECB: u32 = 0;
const CBC: u32 = 1;
const OFB: u32 = 2;
const CFB: u32 = 3;
const CTR: u32 = 4;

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

    /// Process the input block into the output.
    fn process(&mut self) {
        let mut data = [0u8; 16];
        for (i, w) in self.input.iter().enumerate() {
            data[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
        }
        if self.fresh {
            for (i, w) in self.iv.iter().enumerate() {
                self.chain[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
            }
            self.fresh = false;
        }
        let encrypt = self.ctrla & CIPHER != 0;
        let xor = |a: &mut [u8; 16], b: &[u8; 16]| a.iter_mut().zip(b).for_each(|(x, y)| *x ^= y);
        let out = match self.ctrla >> 2 & 7 {
            ECB => {
                let mut b = data;
                self.cipher(&mut b, encrypt);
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
                let mut k = self.chain;
                self.cipher(&mut k, true);
                let mut b = data;
                xor(&mut b, &k);
                self.chain = if encrypt { b } else { data };
                b
            }
            CTR => {
                let mut k = self.chain;
                self.cipher(&mut k, true);
                let counter = u128::from_be_bytes(self.chain).wrapping_add(1);
                self.chain = counter.to_be_bytes();
                let mut b = data;
                xor(&mut b, &k);
                b
            }
            // GCM and the reserved codes: nothing modelled.
            _ => data,
        };
        for (i, w) in self.output.iter_mut().enumerate() {
            *w = u32::from_le_bytes(out[4 * i..4 * i + 4].try_into().expect("a word"));
        }
        self.flag |= ENCCMP;
        self.read = 0;
        self.ptr = 0;
    }
}

/// A SAM D5x AES engine.
#[derive(Debug)]
pub struct Aes {
    state: Mutex<State>,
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

impl Peripheral for Aes {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, mask: u32, debug: bool) -> u32 {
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
                    s.ptr = (s.ptr + 1) & 3;
                    s.read += 1;
                    if s.read == 4 {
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

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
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
                    s.process();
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
                s.ptr = (s.ptr + 1) & 3;
                if s.ptr == 0 && s.ctrla & STARTMODE != 0 && s.ctrla & ENABLE != 0 {
                    s.process();
                }
            }
            0x10..=0x17 => {
                let n = (id - 0x10) as usize;
                s.key[n] = merge(s.key[n], v, m);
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
    summary: "SAM D5x AES: AES-128/192/256 in ECB, CBC, OFB, CFB-128 and CTR, a block at a time",
    properties: &[],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Aes>> {
    periph::build(props, |_, _| {
        Ok(Aes {
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh()),
        })
    })
}

glue!(build, periph::schema(CLASS_NAME, &[periph::IRQ_PIN]));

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
