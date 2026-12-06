//! The ST31 AES accelerator, `st31.aes`, at `0x4000_2380`.
//!
//! `docs/platforms/st31h320.md`, "AES":
//!
//! | Offset | Register | Reset |
//! | --- | --- | --- |
//! | `0x00` | `AES_DATA` | `0xFFFF_FFFF`: a 128-bit window, four sequential words |
//! | `0x04` | `AES_KEY` | `0xFFFF_FFFF`: a 256-bit window, 4/6/8 sequential words; reads back the true key (observed) |
//! | `0x08` | `AES_R` (w) | 0: the 152-bit blinding random, five writes; reads 0 |
//! | `0x0C` | `AES_CTRL` | `0x40`: `[7] WFE`, `[6:5] KeySize`, `[4] DisFaultVerif`, `[3] DisBlinding`, `[2] SoftClr`, `[1] KeyMask`, `[0] CBC` |
//! | `0x10` | `AES_OPC` | 0: `[3:0]` opcode, writing starts |
//! | `0x14` | `AES_STAT` (r) | `[0] Busy` |
//! | `0x18` | `AES_RKEY` (w) | `[15:0]` key-mask random; writing destroys the key |
//!
//! Words map to bytes little-endian: register bits `[7:0]` hold the first
//! byte of each group of four, so a 32-bit load of the byte array in order is
//! the right word.
//!
//! # What is modelled
//!
//! The arithmetic is exact: opcodes 5–7 encrypt `DATA` with the key, 11–13
//! replace the key with the *decryption key*, and 8–10 decrypt with one. The
//! decryption key is the last `Nk` words of the expanded key schedule (the
//! "last round key(s)" of the notes); decryption runs the schedule backwards
//! from it to the cipher key (FIPS-197 §5.2 is invertible) and decrypts.
//! `KeyMask` XORs key writes into the key, `CBC` XORs data writes into the
//! block, `SoftClr` wipes data, key, `CTRL`, `OPC` and `R`.
//!
//! The protections are not: blinding, the random `R`, the masked S-boxes and
//! fault verification change nothing observable on a healthy chip, so the
//! S-box init/verify opcodes (1–4) only complete, and the notes' rule that a
//! verify after an unblinded operation is an error is not enforced.
//!
//! **Operations complete at once**: `Busy` never reads 1. Firmware polls it
//! and so never waits; the cycle counts in the notes (216–833 cycles) are not
//! charged. With `CTRL[7]` (WaitForEvent) set, completion pulses `event`,
//! which a board wires to the core's `rxev`, so a `WFE` after the start falls
//! through as it would on silicon.
//!
//! The key-schedule arithmetic below is written from FIPS-197 §5.1.1 and
//! §5.2; the S-box is computed from its definition (the multiplicative
//! inverse in GF(2⁸) followed by the affine map) rather than copied.

use alloc::boxed::Box;
use alloc::sync::Arc;
use core::fmt;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Result};
use crate::core::props::Props;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir};
use purecrypto::cipher::{Aes128, Aes192, Aes256, BlockCipher};

use super::common::{self, Common};

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "st31.aes";
const STATE_VERSION: u32 = 1;
/// The decoded window.
pub const REGISTER_BYTES: u64 = 0x1c;

const CTRL_CBC: u32 = 1 << 0;
const CTRL_KEYMASK: u32 = 1 << 1;
const CTRL_SOFTCLR: u32 = 1 << 2;
const CTRL_WFE: u32 = 1 << 7;
const CTRL_MASK: u32 = 0xff & !CTRL_SOFTCLR;
const CTRL_RESET: u32 = 0x40;

// ---------------------------------------------------------------------------
// FIPS-197 key schedule
// ---------------------------------------------------------------------------

/// Multiply in GF(2⁸) modulo x⁸ + x⁴ + x³ + x + 1 (FIPS-197 §4.2).
fn gmul(mut a: u8, mut b: u8) -> u8 {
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

/// The S-box entry for `x`: its inverse (0 for 0), then the affine map
/// (FIPS-197 §5.1.1).
fn sbox(x: u8) -> u8 {
    let inv = if x == 0 {
        0
    } else {
        // x^254 is the inverse in a field of 256 elements.
        let mut r = 1u8;
        let mut base = x;
        let mut e = 254u32;
        while e > 0 {
            if e & 1 != 0 {
                r = gmul(r, base);
            }
            base = gmul(base, base);
            e >>= 1;
        }
        r
    };
    inv ^ inv.rotate_left(1) ^ inv.rotate_left(2) ^ inv.rotate_left(3) ^ inv.rotate_left(4) ^ 0x63
}

fn sub_word(w: [u8; 4]) -> [u8; 4] {
    [sbox(w[0]), sbox(w[1]), sbox(w[2]), sbox(w[3])]
}

fn xor4(a: [u8; 4], b: [u8; 4]) -> [u8; 4] {
    [a[0] ^ b[0], a[1] ^ b[1], a[2] ^ b[2], a[3] ^ b[3]]
}

fn rcon(i: usize) -> u8 {
    let mut r = 1u8;
    for _ in 1..i {
        r = gmul(r, 2);
    }
    r
}

/// What word `i` of the schedule XORs into `w[i-Nk]`, given `w[i-1]`.
fn schedule_term(i: usize, nk: usize, prev: [u8; 4]) -> [u8; 4] {
    if i.is_multiple_of(nk) {
        let mut t = sub_word([prev[1], prev[2], prev[3], prev[0]]);
        t[0] ^= rcon(i / nk);
        t
    } else if nk > 6 && i % nk == 4 {
        sub_word(prev)
    } else {
        prev
    }
}

fn rounds(nk: usize) -> usize {
    nk + 6
}

/// The last `nk` words of the expanded schedule of `key`.
fn last_round_words(key: &[[u8; 4]], nk: usize) -> alloc::vec::Vec<[u8; 4]> {
    let total = 4 * (rounds(nk) + 1);
    let mut w: alloc::vec::Vec<[u8; 4]> = key[..nk].to_vec();
    for i in nk..total {
        let t = schedule_term(i, nk, w[i - 1]);
        w.push(xor4(w[i - nk], t));
    }
    w[total - nk..].to_vec()
}

/// The cipher key whose schedule ends in `last`, run backwards.
fn key_from_last(last: &[[u8; 4]], nk: usize) -> alloc::vec::Vec<[u8; 4]> {
    let total = 4 * (rounds(nk) + 1);
    let mut w = alloc::vec![[0u8; 4]; total];
    w[total - nk..].copy_from_slice(&last[..nk]);
    for i in (nk..total).rev() {
        let t = schedule_term(i, nk, w[i - 1]);
        w[i - nk] = xor4(w[i], t);
    }
    w[..nk].to_vec()
}

// ---------------------------------------------------------------------------
// The block
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy)]
struct State {
    data: [u32; 4],
    key: [u32; 8],
    ctrl: u32,
    opc: u32,
    data_ptr: usize,
    key_ptr: usize,
    r_ptr: usize,
}

impl Default for State {
    fn default() -> State {
        State {
            data: [u32::MAX; 4],
            key: [u32::MAX; 8],
            ctrl: CTRL_RESET,
            opc: 0,
            data_ptr: 0,
            key_ptr: 0,
            r_ptr: 0,
        }
    }
}

impl State {
    fn nk(&self) -> usize {
        match (self.ctrl >> 5) & 3 {
            0 => 4,
            1 => 6,
            _ => 8,
        }
    }

    fn key_words(&self, nk: usize) -> alloc::vec::Vec<[u8; 4]> {
        self.key[..nk].iter().map(|w| w.to_le_bytes()).collect()
    }

    fn set_key_words(&mut self, words: &[[u8; 4]]) {
        for (slot, w) in self.key.iter_mut().zip(words) {
            *slot = u32::from_le_bytes(*w);
        }
    }

    fn block(&self) -> [u8; 16] {
        let mut b = [0u8; 16];
        for (i, w) in self.data.iter().enumerate() {
            b[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
        }
        b
    }

    fn set_block(&mut self, b: &[u8; 16]) {
        for (i, w) in self.data.iter_mut().enumerate() {
            *w = u32::from_le_bytes([b[i * 4], b[i * 4 + 1], b[i * 4 + 2], b[i * 4 + 3]]);
        }
    }

    fn crypt(&mut self, nk: usize, encrypt: bool) {
        let key: alloc::vec::Vec<u8> = self.key_words(nk).concat();
        let mut b = self.block();
        macro_rules! run {
            ($c:ty, $n:literal) => {{
                let mut k = [0u8; $n];
                k.copy_from_slice(&key);
                let c = <$c>::new(&k);
                if encrypt {
                    c.encrypt_block(&mut b)
                } else {
                    c.decrypt_block(&mut b)
                }
            }};
        }
        match nk {
            4 => run!(Aes128, 16),
            6 => run!(Aes192, 24),
            _ => run!(Aes256, 32),
        }
        self.set_block(&b);
    }

    /// Run `opc`. Returns whether it was a valid operation.
    fn execute(&mut self, opc: u32) -> bool {
        self.data_ptr = 0;
        self.key_ptr = 0;
        match opc {
            0 | 14 | 15 => {}
            1..=4 => {}
            5 => self.crypt(4, true),
            6 => self.crypt(6, true),
            7 => self.crypt(8, true),
            8..=10 => {
                let nk = [4, 6, 8][(opc - 8) as usize];
                let last = self.key_words(nk);
                let key = key_from_last(&last, nk);
                let saved = self.key;
                self.set_key_words(&key);
                self.crypt(nk, false);
                self.key = saved;
            }
            11..=13 => {
                let nk = [4, 6, 8][(opc - 11) as usize];
                let words = self.key_words(nk);
                let last = last_round_words(&words, nk);
                self.set_key_words(&last);
            }
            _ => return false,
        }
        true
    }
}

struct Regs {
    common: Arc<Common>,
    state: Mutex<State>,
    event: Mutex<Option<WireSource>>,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs").finish_non_exhaustive()
    }
}

impl Regs {
    fn read_reg(&self, offset: u64, debug: bool) -> Option<u32> {
        let mut st = self.state.lock();
        Some(match offset {
            0x00 => {
                let v = st.data[st.data_ptr];
                if !debug {
                    st.data_ptr = (st.data_ptr + 1) % 4;
                }
                v
            }
            0x04 => {
                let nk = st.nk();
                let v = st.key[st.key_ptr % nk];
                if !debug {
                    st.key_ptr = (st.key_ptr + 1) % nk;
                }
                v
            }
            0x08 | 0x14 | 0x18 => 0,
            0x0c => st.ctrl,
            0x10 => st.opc,
            _ => return None,
        })
    }

    /// `None` if undecoded; `Some(true)` if completion should pulse `event`.
    fn write_reg(&self, offset: u64, value: u32) -> Option<bool> {
        let mut st = self.state.lock();
        let mut event = false;
        match offset {
            0x00 => {
                let i = st.data_ptr;
                if st.ctrl & CTRL_CBC != 0 {
                    st.data[i] ^= value;
                } else {
                    st.data[i] = value;
                }
                st.data_ptr = (i + 1) % 4;
            }
            0x04 => {
                let nk = st.nk();
                let i = st.key_ptr % nk;
                if st.ctrl & CTRL_KEYMASK != 0 {
                    st.key[i] ^= value;
                } else {
                    st.key[i] = value;
                }
                st.key_ptr = (i + 1) % nk;
            }
            0x08 => st.r_ptr = (st.r_ptr + 1) % 5,
            0x0c => {
                if value & CTRL_SOFTCLR != 0 {
                    *st = State::default();
                } else {
                    st.ctrl = value & CTRL_MASK;
                }
            }
            0x10 => {
                st.opc = value & 0xf;
                if st.execute(value & 0xf) && st.ctrl & CTRL_WFE != 0 {
                    event = true;
                }
            }
            0x14 => {}
            0x18 => {
                // "write before loading the key (writing destroys the key)".
                st.key = [0; 8];
                st.key_ptr = 0;
            }
            _ => return None,
        }
        Some(event)
    }
}

impl MemOps for Regs {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !self.common.admit(dst.len(), offset, None, attrs)? {
            dst.fill(0);
            return Ok(());
        }
        match self.read_reg(offset, attrs.debug) {
            Some(v) => {
                common::put(dst, v);
                Ok(())
            }
            None => self.common.refuse(Some(dst), attrs),
        }
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !self.common.admit(src.len(), offset, None, attrs)? {
            return Ok(());
        }
        if attrs.debug {
            return Err(BusError::BadAccess);
        }
        match self.write_reg(offset, common::word(src)) {
            Some(event) => {
                if event {
                    let src = self.event.lock().clone();
                    if let Some(src) = src {
                        src.pulse(Level::High);
                    }
                }
                Ok(())
            }
            None => self.common.refuse(None, attrs),
        }
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

/// The ST31 AES accelerator.
#[derive(Debug)]
pub struct Aes {
    regs: Arc<Regs>,
    region: RegionRef,
}

impl Aes {
    /// Validate `props` and build the block.
    ///
    /// # Errors
    ///
    /// An unknown property.
    pub fn new(props: &Props) -> Result<Aes> {
        props.reader().finish()?;
        Ok(Aes::build())
    }

    /// Build one directly.
    #[must_use]
    pub fn build() -> Aes {
        let regs = Arc::new(Regs {
            common: Arc::new(Common::new()),
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            event: Mutex::with_rank(LockRank::WIRE, None),
        });
        let region = Arc::new(Region::io(
            "aes",
            REGISTER_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Aes { regs, region }
    }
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
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let st = *self.regs.state.lock();
        for v in st.data.iter().chain(st.key.iter()) {
            w.write_u32(*v)?;
        }
        w.write_u32(st.ctrl)?;
        w.write_u32(st.opc)?;
        w.write_u8(st.data_ptr as u8)?;
        w.write_u8(st.key_ptr as u8)?;
        w.write_u8(st.r_ptr as u8)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut st = State::default();
        for v in st.data.iter_mut() {
            *v = r.read_u32()?;
        }
        for v in st.key.iter_mut() {
            *v = r.read_u32()?;
        }
        st.ctrl = r.read_u32()? & CTRL_MASK;
        st.opc = r.read_u32()? & 0xf;
        st.data_ptr = usize::from(r.read_u8()?) % 4;
        st.key_ptr = usize::from(r.read_u8()?) % 8;
        st.r_ptr = usize::from(r.read_u8()?) % 5;
        *self.regs.state.lock() = st;
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port == "event" {
            *self.regs.event.lock() = Some(source);
            return Ok(());
        }
        common::ok_or_unknown(self.regs.common.connect(port, &source), port, CLASS_NAME)
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        let weak = Arc::downgrade(&self.regs);
        Common::sink(
            &self.regs.common,
            port,
            sources,
            Some(Arc::new(move |high| {
                if high && let Some(regs) = weak.upgrade() {
                    *regs.state.lock() = State::default();
                }
            })),
        )
    }
}

impl Instance for Aes {}

/// The `st31.aes` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ST31 AES-128/192/256 accelerator with key masking, CBC and decryption-key derivation",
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

/// What the validator should know about `st31.aes`.
#[must_use]
pub fn schema() -> ClassSchema {
    common::ports(
        ClassSchema::new(CLASS_NAME)
            .region("")
            .region("regs")
            .port("event", PortDir::Out),
        true,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn peek(a: &Aes, off: u64) -> u32 {
        let mut b = [0u8; 4];
        a.regs.read(off, &mut b, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(b)
    }

    fn poke(a: &Aes, off: u64, v: u32) {
        a.regs
            .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn words(bytes: &[u8]) -> alloc::vec::Vec<u32> {
        bytes
            .chunks(4)
            .map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]]))
            .collect()
    }

    fn hex(s: &str) -> alloc::vec::Vec<u8> {
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
            .collect()
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = Aes::build();
        poke(&a, 0x0c, 0x41);
        for w in [0x0011_2233, 0x4455_6677, 0x8899_aabb] {
            poke(&a, 0x04, w);
        }
        poke(&a, 0x00, 0xdead_beef);
        crate::dev::st31::common::assert_round_trip(&a, &Aes::build());
    }

    #[test]
    fn the_sbox_is_the_standard_one() {
        assert_eq!(sbox(0x00), 0x63);
        assert_eq!(sbox(0x53), 0xed);
        assert_eq!(sbox(0xff), 0x16);
    }

    /// FIPS-197 appendix C, all three key sizes, encrypt then derive and
    /// decrypt back.
    #[test]
    fn fips197_appendix_c_round_trips() {
        let cases = [
            (
                0u32,
                16usize,
                "69c4e0d86a7b0430d8cdb78070b4c55a",
                5u32,
                11u32,
                8u32,
            ),
            (1, 24, "dda97ca4864cdfe06eaf70a0ec0d7191", 6, 12, 9),
            (2, 32, "8ea2b7ca516745bfeafc49904b496089", 7, 13, 10),
        ];
        for (size, kbytes, ct, enc, derive, dec) in cases {
            let a = Aes::build();
            poke(&a, 0x0c, size << 5 | 1 << 3);
            let key: alloc::vec::Vec<u8> = (0..kbytes as u8).collect();
            for w in words(&key) {
                poke(&a, 0x04, w);
            }
            for w in words(&hex("00112233445566778899aabbccddeeff")) {
                poke(&a, 0x00, w);
            }
            poke(&a, 0x10, enc);
            let got: alloc::vec::Vec<u32> = (0..4).map(|_| peek(&a, 0x00)).collect();
            assert_eq!(got, words(&hex(ct)), "AES-{}", kbytes * 8);
            assert_eq!(peek(&a, 0x14), 0);
            poke(&a, 0x10, derive);
            poke(&a, 0x10, dec);
            let back: alloc::vec::Vec<u32> = (0..4).map(|_| peek(&a, 0x00)).collect();
            assert_eq!(back, words(&hex("00112233445566778899aabbccddeeff")));
        }
    }

    #[test]
    fn the_key_reads_back_and_keymask_xors() {
        let a = Aes::build();
        poke(&a, 0x0c, 0);
        for w in [1, 2, 3, 4] {
            poke(&a, 0x04, w);
        }
        poke(&a, 0x0c, CTRL_KEYMASK);
        for w in [1, 2, 3, 4] {
            poke(&a, 0x04, w);
        }
        let k: alloc::vec::Vec<u32> = (0..4).map(|_| peek(&a, 0x04)).collect();
        assert_eq!(k, [0, 0, 0, 0]);
    }
}
