//! The STM32 CRYP cryptographic processor.
//!
//! One class, `st.cryp`: the AES/DES/TDES engine of the STM32H753 (and the
//! H750/H755/H757 and the F4/F7 crypto dies with the same block). Firmware on
//! a crypto-bearing part — the Foundation Passport's STM32H753 among them —
//! uses it for storage encryption and an mbedTLS accelerator shim, and a part
//! without it either faults on the register block or waits for ever on
//! `SR.OFNE`.
//!
//! Written from ST **RM0433** Rev 9 §35 (*Cryptographic processor (CRYP)*),
//! with every offset and bit position checked against `CRYP_TypeDef` and the
//! `CRYP_*` definitions of ST's CMSIS `stm32h753xx.h` (cmsis-device-h7,
//! Apache-2.0). The algorithms are the standards': **FIPS 197** (AES, with its
//! S-box and key expansion, §5.1.1 and §5.2, written out here for the key
//! preparation below), **FIPS 46-3** (DES and the TDEA), **SP 800-38A** (ECB,
//! CBC, CTR), **SP 800-38D** (GCM/GMAC; the GF(2^128) multiply is its
//! Algorithm 1) and **SP 800-38C** (CCM). No emulator, HAL or driver source
//! was consulted (`ROADMAP.md` §1). The AES and DES block primitives are
//! `purecrypto`'s; the chaining is done here, because the chaining state is
//! the peripheral's — the IV registers move after every block and a driver
//! reads them back to suspend a message.
//!
//! # Registers (RM0433 §35.7, Table 300)
//!
//! | Offset | Register | What is modelled |
//! | --- | --- | --- |
//! | `0x00` | `CR` | `ALGODIR` 2, `ALGOMODE[2:0]` 5:3 plus `ALGOMODE[3]` 19, `DATATYPE` 7:6, `KEYSIZE` 9:8, `FFLUSH` 14 (reads 0), `CRYPEN` 15, `GCM_CCMPH` 17:16, `NPBLB` 23:20 |
//! | `0x04` | `SR` | `IFEM` 0, `IFNF` 1, `OFNE` 2, `OFFU` 3, `BUSY` 4; resets to `0x3` |
//! | `0x08` | `DIN` | pushes the IN FIFO; with `CRYPEN = 0` a read pops it, oldest first |
//! | `0x0c` | `DOUT` | pops the OUT FIFO |
//! | `0x10` | `DMACR` | `DIEN` 0, `DOEN` 1 |
//! | `0x14` | `IMSCR` | `INIM` 0, `OUTIM` 1 |
//! | `0x18` | `RISR` | `INRIS`, `OUTRIS`; resets to `0x1` |
//! | `0x1c` | `MISR` | `INMIS`, `OUTMIS` |
//! | `0x20`–`0x3c` | `K0LR`…`K3RR` | write-only: they read as zero |
//! | `0x40`–`0x4c` | `IV0LR`…`IV1RR` | the chaining value, updated after every block |
//! | `0x50`–`0x6c` | `CSGCMCCM0R`…`7R` | the GCM/CCM context swap (see below) |
//! | `0x70`–`0x8c` | `CSGCM0R`…`7R` | the GCM context swap |
//!
//! Keys and IVs are big-endian and not affected by `DATATYPE` (§35.4.17,
//! §35.4.18): an AES-128 key is `K2LR`..`K3RR`, AES-192 `K1LR`..`K3RR`,
//! AES-256 all eight (Table 291); DES uses `K1` and TDES `K1`/`K2`/`K3`, each
//! a `KxLR:KxRR` pair (Table 292).
//!
//! # The data path
//!
//! Two eight-word FIFOs. A block — two words for DES/TDES, four for AES — is
//! taken from the IN FIFO once `CRYPEN` is set, the IN FIFO holds a whole one
//! and the OUT FIFO has room for its result (§35.4.6), and **it is processed
//! at once**: the block costs no virtual time, so `SR.BUSY` is never seen set
//! and a `while (BUSY)` loop exits on its first read. The latencies of
//! §35.6 (14 to 48 cycles a block) are shorter than any polling loop a guest
//! can write, which is why they are not modelled.
//!
//! `DATATYPE` swaps each word on its way into the core and on its way out
//! (§35.4.16): `00` none, `01` the half-words, `10` the bytes, `11` the bits —
//! so a byte buffer copied into `DIN` with `DATATYPE = 10` is encrypted as the
//! byte string it is in memory.
//!
//! # The modes (`ALGOMODE`)
//!
//! | `ALGOMODE` | Mode |
//! | --- | --- |
//! | `0000`/`0001` | TDES-ECB / TDES-CBC: `E_K3(D_K2(E_K1(x)))` (FIPS 46-3) |
//! | `0010`/`0011` | DES-ECB / DES-CBC with `K1` |
//! | `0100`/`0101` | AES-ECB / AES-CBC |
//! | `0110` | AES-CTR: the low 32 bits of the counter block increment (§35.4.12) |
//! | `0111` | AES key preparation for an ECB/CBC decryption (§35.4.7) |
//! | `1000` | AES-GCM and GMAC, by `GCM_CCMPH` phase (§35.4.13, §35.4.14) |
//! | `1001` | AES-CCM, by `GCM_CCMPH` phase (§35.4.15) |
//!
//! The other six encodings are reserved and process nothing; so does
//! `KEYSIZE = 11`.
//!
//! ## Key preparation is real
//!
//! §35.4.7: AES decryption starts from the last round key, so before an ECB
//! or CBC decryption firmware runs `ALGOMODE = 0111` with the encryption key
//! loaded, which leaves "the AES key … available in the CRYP key registers,
//! ready to use for decryption" and clears `CRYPEN`. The model does exactly
//! that: it runs the FIPS 197 §5.2 key expansion and leaves the **last
//! `Nk` words of the schedule** in the key registers, and an ECB/CBC
//! decryption runs the expansion *backwards* from whatever the registers hold.
//! So a driver that prepares its key decrypts correctly, and one that skips
//! the preparation gets the wrong plaintext — the bug the step exists to
//! catch. Which words the silicon keeps is not documented; the registers are
//! write-only, so the choice cannot be observed except through that result.
//!
//! ## GCM, GMAC and CCM
//!
//! Four phases each, selected by `GCM_CCMPH`:
//!
//! * **Init.** GCM: setting `CRYPEN` computes the hash subkey `H = E_K(0)`,
//!   takes `J0` as the IV registers with their counter one lower (Table 287's
//!   registers hold the first payload counter, `J0 + 1`), and clears
//!   `CRYPEN`. CCM: the `B0` block written to `DIN` starts the CBC-MAC, after
//!   which `CRYPEN` clears.
//! * **Header.** Each block is folded into the GHASH or the CBC-MAC; nothing
//!   reaches the OUT FIFO.
//! * **Payload.** Counter mode on the IV registers (32-bit increment for GCM;
//!   for CCM the counter is `8q` bits wide, `q` from the flags byte Table 288
//!   leaves in `IV0LR[26:24]`), with the ciphertext (GCM) or the plaintext
//!   (CCM) folded into the tag.
//! * **Final.** GCM: the length block of Table 286 is folded in and
//!   `GHASH xor E_K(J0)` is output. CCM: the block written is `CTR0` and the
//!   output is `MAC xor E_K(CTR0)`. The accumulator is not reset, so a final
//!   block written twice chains — which is what makes the GCM padding
//!   workaround of §35.4.8 feed its masked last block in this phase.
//!
//! `NPBLB` (bits 23:20, defined in `stm32h753xx.h` though RM0433 Rev 9 marks
//! them reserved) is honoured the way the later CRYP manuals define it: the
//! last `NPBLB` bytes of a GCM-encryption or CCM-decryption payload block are
//! zeroed before they reach the tag. It is zero unless firmware sets it, so a
//! driver that does not know the field is unaffected.
//!
//! What is **not** reproduced is the counter arithmetic §35.4.8's
//! revision-Y workaround assumes for a short last GCM block (decrementing
//! `IV1RR` before switching to CTR): this model's IV registers always hold the
//! *next* counter, as Table 287 initialises them and §35.4.18 describes, so
//! that workaround's CTR step would reuse the last counter. Revision V parts
//! (`REV_ID` 0x2003, which is what the H7 boards here report) use `NPBLB`
//! instead.
//!
//! ## The context swap
//!
//! RM0433 §35.7.21 gives `CSGCMCCMxR` and `CSGCMxR` no layout — they are "the
//! complete internal register states", saved and restored as a block. This
//! model's layout, which round-trips because it is the whole of the state:
//!
//! | Words | Holds |
//! | --- | --- |
//! | `CSGCMCCM0R`–`3R` | the GHASH accumulator (GCM) or the CBC-MAC (CCM), big-endian |
//! | `CSGCMCCM4R`–`7R` | `J0`, the pre-counter block (GCM) |
//! | `CSGCM0R`–`3R` | the hash subkey `H` (GCM) |
//! | `CSGCM4R`–`7R` | unused, stored |
//!
//! # Interrupts and DMA
//!
//! §35.5: `INRIS` is "less than four words in the input FIFO", `OUTRIS` is
//! "one or more words in the output FIFO"; `INMIS` additionally needs
//! `CRYPEN`, `OUTMIS` does not. `irq` is `MISR != 0`. The DMA requests are
//! levels (§35.4.19 — "all request signals are deasserted if the
//! cryptographic peripheral is disabled"): `dma-in` is `CRYPEN && DIEN &&
//! IFNF` and `dma-out` is `CRYPEN && DOEN && OFNE`. On the H7 they are DMAMUX1
//! request lines 76 (`cryp_in_dma`) and 77 (`cryp_out_dma`), RM0433 Table 124.
//!
//! # The clock gate
//!
//! `enable` and `reset` are `RCC_AHB2ENR.CRYPEN` and `RCC_AHB2RSTR.CRYPRST`,
//! bit 4 on the H7. A gated block reads zero, drops writes and drives neither
//! its interrupt nor its DMA requests; [`gate`] has the rules.
//!
//! `no_std + alloc`, no `unsafe`; `purecrypto` for the block ciphers.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::String;
use alloc::sync::Arc;
use core::fmt;

use purecrypto::cipher::{Aes128, Aes192, Aes256, BlockCipher, BlockCipher64, Des, TdesEde3};

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::realize::Instance;
use crate::machine::validate::{ClassSchema, PortDir};

/// The class name a `.machine` file asks for.
const CLASS_NAME: &str = "st.cryp";

/// Bumped when the snapshot encoding below changes.
const STATE_VERSION: u32 = 1;

/// The decoded aperture: up to and including `CSGCM7R` at `0x8c`.
pub const REGISTER_BYTES: u64 = 0x90;

/// The pins this block drives.
pub mod pin {
    /// The interrupt request: `CRYP_MISR != 0`.
    pub const IRQ: &str = "irq";
    /// `cryp_in_dma`: high while `CRYPEN`, `DIEN` and `IFNF`.
    pub const DMA_IN: &str = "dma-in";
    /// `cryp_out_dma`: high while `CRYPEN`, `DOEN` and `OFNE`.
    pub const DMA_OUT: &str = "dma-out";
}

// ---------------------------------------------------------------------------
// The register map (RM0433 §35.7; `CRYP_TypeDef` in stm32h753xx.h)
// ---------------------------------------------------------------------------

const R_CR: u64 = 0x00;
const R_SR: u64 = 0x04;
const R_DIN: u64 = 0x08;
const R_DOUT: u64 = 0x0c;
const R_DMACR: u64 = 0x10;
const R_IMSCR: u64 = 0x14;
const R_RISR: u64 = 0x18;
const R_MISR: u64 = 0x1c;
/// `K0LR`, the first of eight key words.
const R_K: u64 = 0x20;
/// `IV0LR`, the first of four IV words.
const R_IV: u64 = 0x40;
/// `CSGCMCCM0R`.
const R_CSGCMCCM: u64 = 0x50;
/// `CSGCM0R`.
const R_CSGCM: u64 = 0x70;

const CR_ALGODIR: u32 = 1 << 2;
const CR_ALGOMODE_SHIFT: u32 = 3;
const CR_ALGOMODE3: u32 = 1 << 19;
const CR_DATATYPE_SHIFT: u32 = 6;
const CR_KEYSIZE_SHIFT: u32 = 8;
const CR_FFLUSH: u32 = 1 << 14;
const CR_CRYPEN: u32 = 1 << 15;
const CR_GCM_CCMPH_SHIFT: u32 = 16;
const CR_NPBLB_SHIFT: u32 = 20;
/// Every bit of `CR` that holds a value: 9:2, 15, 17:16, 19 and 23:20.
/// `FFLUSH` is a strobe and reads zero.
const CR_MASK: u32 = 0x00fb_83fc;

const SR_IFEM: u32 = 1 << 0;
const SR_IFNF: u32 = 1 << 1;
const SR_OFNE: u32 = 1 << 2;
const SR_OFFU: u32 = 1 << 3;

const DMACR_DIEN: u32 = 1 << 0;
const DMACR_DOEN: u32 = 1 << 1;

const IM_IN: u32 = 1 << 0;
const IM_OUT: u32 = 1 << 1;

/// Each FIFO's depth, in words (§35.2).
const FIFO_WORDS: usize = 8;

// ---------------------------------------------------------------------------
// The modes
// ---------------------------------------------------------------------------

/// What `ALGOMODE[3:0]` selects (RM0433 §35.7.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Mode {
    /// `0000`: TDES-ECB.
    TdesEcb,
    /// `0001`: TDES-CBC.
    TdesCbc,
    /// `0010`: DES-ECB.
    DesEcb,
    /// `0011`: DES-CBC.
    DesCbc,
    /// `0100`: AES-ECB.
    AesEcb,
    /// `0101`: AES-CBC.
    AesCbc,
    /// `0110`: AES-CTR.
    AesCtr,
    /// `0111`: AES key preparation for an ECB or CBC decryption.
    AesKeyPrep,
    /// `1000`: AES-GCM and AES-GMAC.
    AesGcm,
    /// `1001`: AES-CCM.
    AesCcm,
    /// `1010`–`1111`: reserved; processes nothing.
    Reserved,
}

impl Mode {
    /// Decode `CR`'s split `ALGOMODE` field.
    #[must_use]
    pub const fn from_cr(cr: u32) -> Mode {
        let low = (cr >> CR_ALGOMODE_SHIFT) & 0x7;
        let high = if cr & CR_ALGOMODE3 != 0 { 8 } else { 0 };
        match high | low {
            0 => Mode::TdesEcb,
            1 => Mode::TdesCbc,
            2 => Mode::DesEcb,
            3 => Mode::DesCbc,
            4 => Mode::AesEcb,
            5 => Mode::AesCbc,
            6 => Mode::AesCtr,
            7 => Mode::AesKeyPrep,
            8 => Mode::AesGcm,
            9 => Mode::AesCcm,
            _ => Mode::Reserved,
        }
    }

    /// Whether this is one of the four DES/TDES modes.
    const fn is_des(self) -> bool {
        matches!(
            self,
            Mode::TdesEcb | Mode::TdesCbc | Mode::DesEcb | Mode::DesCbc
        )
    }

    /// Words a block takes in the FIFO: two for DES, four for AES.
    const fn block_words(self) -> usize {
        if self.is_des() { 2 } else { 4 }
    }
}

/// `DATATYPE`: the unit reversed in each word, as `st.hash` reads it too.
const fn swap(word: u32, datatype: u32) -> u32 {
    match datatype & 0x3 {
        0 => word,
        1 => word.rotate_left(16),
        2 => word.swap_bytes(),
        _ => word.reverse_bits(),
    }
}

// ---------------------------------------------------------------------------
// FIPS 197: the S-box and the key expansion, for key preparation
// ---------------------------------------------------------------------------

/// FIPS 197 §4.2.1: multiplication by `x` in GF(2^8).
const fn xtime(a: u8) -> u8 {
    (a << 1) ^ if a & 0x80 != 0 { 0x1b } else { 0 }
}

/// FIPS 197 §4.2: multiplication in GF(2^8).
const fn gf_mul(mut a: u8, mut b: u8) -> u8 {
    let mut p = 0u8;
    while b != 0 {
        if b & 1 != 0 {
            p ^= a;
        }
        a = xtime(a);
        b >>= 1;
    }
    p
}

/// FIPS 197 §5.1.1: the multiplicative inverse (`x^254`, so 0 maps to 0)
/// followed by the affine transformation.
const fn sbox_entry(x: u8) -> u8 {
    let mut inv = 1u8;
    let mut i = 0;
    while i < 254 {
        inv = gf_mul(inv, x);
        i += 1;
    }
    inv ^ inv.rotate_left(1) ^ inv.rotate_left(2) ^ inv.rotate_left(3) ^ inv.rotate_left(4) ^ 0x63
}

/// FIPS 197 Figure 7, computed rather than copied.
const SBOX: [u8; 256] = {
    let mut t = [0u8; 256];
    let mut i = 0;
    while i < 256 {
        t[i] = sbox_entry(i as u8);
        i += 1;
    }
    t
};

/// FIPS 197 §5.2 `SubWord`.
fn sub_word(w: u32) -> u32 {
    let b = w.to_be_bytes();
    u32::from_be_bytes([
        SBOX[b[0] as usize],
        SBOX[b[1] as usize],
        SBOX[b[2] as usize],
        SBOX[b[3] as usize],
    ])
}

/// FIPS 197 §5.2: what is XORed into `w[i - Nk]` to make `w[i]`.
fn schedule_term(i: usize, prev: u32, nk: usize) -> u32 {
    if i.is_multiple_of(nk) {
        let mut rcon = 1u8;
        for _ in 1..i / nk {
            rcon = xtime(rcon);
        }
        sub_word(prev.rotate_left(8)) ^ (u32::from(rcon) << 24)
    } else if nk > 6 && i % nk == 4 {
        sub_word(prev)
    } else {
        prev
    }
}

/// Words in the whole schedule: `4 * (Nr + 1)` with `Nr = Nk + 6`.
const fn schedule_len(nk: usize) -> usize {
    4 * (nk + 7)
}

/// Run the expansion forward from `key` (`Nk` words) and return the last `Nk`
/// words of the schedule: what the key registers hold after `ALGOMODE = 0111`.
fn prepare(key: &[u32]) -> [u32; 8] {
    let nk = key.len();
    let total = schedule_len(nk);
    let mut w = [0u32; 60];
    w[..nk].copy_from_slice(key);
    for i in nk..total {
        w[i] = w[i - nk] ^ schedule_term(i, w[i - 1], nk);
    }
    let mut out = [0u32; 8];
    out[..nk].copy_from_slice(&w[total - nk..total]);
    out
}

/// The inverse of [`prepare`]: from the last `Nk` words of a schedule, the
/// cipher key that produced it. Every step of FIPS 197 §5.2 is
/// `w[i] = w[i - Nk] ^ f(w[i - 1])`, so it runs backwards one word at a time.
fn unprepare(last: &[u32]) -> [u32; 8] {
    let nk = last.len();
    let total = schedule_len(nk);
    let mut w = [0u32; 60];
    w[total - nk..total].copy_from_slice(last);
    for i in (nk..total).rev() {
        w[i - nk] = w[i] ^ schedule_term(i, w[i - 1], nk);
    }
    let mut out = [0u32; 8];
    out[..nk].copy_from_slice(&w[..nk]);
    out
}

/// An AES instance for one block operation, keyed from register words.
enum Aes {
    A128(Aes128),
    A192(Aes192),
    A256(Aes256),
}

impl Aes {
    /// `words` is the key, `Nk` words, big-endian (Table 291).
    fn new(words: &[u32]) -> Aes {
        let mut bytes = [0u8; 32];
        for (i, w) in words.iter().enumerate() {
            bytes[i * 4..i * 4 + 4].copy_from_slice(&w.to_be_bytes());
        }
        let mut k16 = [0u8; 16];
        let mut k24 = [0u8; 24];
        let mut k32 = [0u8; 32];
        match words.len() {
            4 => {
                k16.copy_from_slice(&bytes[..16]);
                Aes::A128(Aes128::new(&k16))
            }
            6 => {
                k24.copy_from_slice(&bytes[..24]);
                Aes::A192(Aes192::new(&k24))
            }
            _ => {
                k32.copy_from_slice(&bytes[..32]);
                Aes::A256(Aes256::new(&k32))
            }
        }
    }

    fn encrypt(&self, block: &mut [u8; 16]) {
        match self {
            Aes::A128(c) => c.encrypt_block(block),
            Aes::A192(c) => c.encrypt_block(block),
            Aes::A256(c) => c.encrypt_block(block),
        }
    }

    fn decrypt(&self, block: &mut [u8; 16]) {
        match self {
            Aes::A128(c) => c.decrypt_block(block),
            Aes::A192(c) => c.decrypt_block(block),
            Aes::A256(c) => c.decrypt_block(block),
        }
    }
}

/// SP 800-38D §6.3 Algorithm 1: `X · Y` in GF(2^128), bit 0 the leftmost.
fn gf128_mul(x: u128, y: u128) -> u128 {
    const R: u128 = 0xe1 << 120;
    let mut z = 0u128;
    let mut v = y;
    for i in 0..128 {
        if (x >> (127 - i)) & 1 != 0 {
            z ^= v;
        }
        v = if v & 1 != 0 { (v >> 1) ^ R } else { v >> 1 };
    }
    z
}

fn words_to_u128(w: &[u32]) -> u128 {
    w.iter().fold(0u128, |acc, &x| (acc << 32) | u128::from(x))
}

fn u128_to_words(v: u128) -> [u32; 4] {
    [
        (v >> 96) as u32,
        (v >> 64) as u32,
        (v >> 32) as u32,
        v as u32,
    ]
}

// ---------------------------------------------------------------------------
// The running state
// ---------------------------------------------------------------------------

/// Everything a reset clears and a snapshot carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    cr: u32,
    dmacr: u32,
    imscr: u32,
    /// `K0LR`..`K3RR`.
    key: [u32; 8],
    /// `IV0LR`..`IV1RR`.
    iv: [u32; 4],
    csgcmccm: [u32; 8],
    csgcm: [u32; 8],
    /// The IN FIFO, as written (unswapped), oldest first.
    fifo_in: [u32; FIFO_WORDS],
    in_len: usize,
    /// The OUT FIFO, as `DOUT` will return it, oldest first.
    fifo_out: [u32; FIFO_WORDS],
    out_len: usize,
}

impl State {
    const fn new() -> State {
        State {
            cr: 0,
            dmacr: 0,
            imscr: 0,
            key: [0; 8],
            iv: [0; 4],
            csgcmccm: [0; 8],
            csgcm: [0; 8],
            fifo_in: [0; FIFO_WORDS],
            in_len: 0,
            fifo_out: [0; FIFO_WORDS],
            out_len: 0,
        }
    }

    fn crypen(&self) -> bool {
        self.cr & CR_CRYPEN != 0
    }

    fn decrypting(&self) -> bool {
        self.cr & CR_ALGODIR != 0
    }

    fn datatype(&self) -> u32 {
        (self.cr >> CR_DATATYPE_SHIFT) & 0x3
    }

    fn phase(&self) -> u32 {
        (self.cr >> CR_GCM_CCMPH_SHIFT) & 0x3
    }

    fn npblb(&self) -> usize {
        ((self.cr >> CR_NPBLB_SHIFT) & 0xf) as usize
    }

    /// The AES key's word range in `K0LR`..`K3RR` (Table 291), or `None` for
    /// the reserved `KEYSIZE = 11`.
    fn aes_key_range(&self) -> Option<core::ops::Range<usize>> {
        match (self.cr >> CR_KEYSIZE_SHIFT) & 0x3 {
            0 => Some(4..8),
            1 => Some(2..8),
            2 => Some(0..8),
            _ => None,
        }
    }

    fn sr(&self) -> u32 {
        let mut sr = 0;
        if self.in_len == 0 {
            sr |= SR_IFEM;
        }
        if self.in_len < FIFO_WORDS {
            sr |= SR_IFNF;
        }
        if self.out_len > 0 {
            sr |= SR_OFNE;
        }
        if self.out_len == FIFO_WORDS {
            sr |= SR_OFFU;
        }
        sr
    }

    /// §35.5: input service while fewer than four words wait, output service
    /// while any word does.
    fn risr(&self) -> u32 {
        let mut r = 0;
        if self.in_len < 4 {
            r |= IM_IN;
        }
        if self.out_len > 0 {
            r |= IM_OUT;
        }
        r
    }

    /// `INMIS` is enabled with `CRYPEN`, `OUTMIS` is not (§35.5).
    fn misr(&self) -> u32 {
        let mut m = self.risr() & self.imscr;
        if !self.crypen() {
            m &= !IM_IN;
        }
        m
    }

    fn irq(&self) -> bool {
        self.misr() != 0
    }

    fn dma_in(&self) -> bool {
        self.crypen() && self.dmacr & DMACR_DIEN != 0 && self.in_len < FIFO_WORDS
    }

    fn dma_out(&self) -> bool {
        self.crypen() && self.dmacr & DMACR_DOEN != 0 && self.out_len > 0
    }

    fn push_in(&mut self, word: u32) {
        // A word written to a full FIFO has nowhere to go.
        if self.in_len < FIFO_WORDS {
            self.fifo_in[self.in_len] = word;
            self.in_len += 1;
        }
    }

    fn pop_in(&mut self) -> u32 {
        let word = self.fifo_in[0];
        self.fifo_in.copy_within(1.., 0);
        self.in_len -= 1;
        word
    }

    fn pop_out(&mut self) -> u32 {
        let word = self.fifo_out[0];
        self.fifo_out.copy_within(1.., 0);
        self.out_len -= 1;
        word
    }

    fn flush(&mut self) {
        self.fifo_in = [0; FIFO_WORDS];
        self.in_len = 0;
        self.fifo_out = [0; FIFO_WORDS];
        self.out_len = 0;
    }

    fn aes_key(&self) -> Option<Aes> {
        self.aes_key_range().map(|r| Aes::new(&self.key[r]))
    }

    /// The decryption key of an ECB/CBC decryption: the registers are taken
    /// as the end of a schedule and run backwards (see the module docs).
    fn aes_decrypt_key(&self) -> Option<Aes> {
        let r = self.aes_key_range()?;
        let nk = r.len();
        let original = unprepare(&self.key[r]);
        Some(Aes::new(&original[..nk]))
    }

    /// `ALGOMODE = 0111` with `CRYPEN` set (§35.4.7).
    fn prepare_key(&mut self) {
        if let Some(r) = self.aes_key_range() {
            let nk = r.len();
            let last = prepare(&self.key[r.clone()]);
            self.key[r].copy_from_slice(&last[..nk]);
        }
        self.cr &= !CR_CRYPEN;
    }

    /// The GCM init phase: `H`, `J0`, a zero accumulator, and `CRYPEN` off.
    fn gcm_init(&mut self) {
        if let Some(aes) = self.aes_key() {
            let mut h = [0u8; 16];
            aes.encrypt(&mut h);
            let h = u128::from_be_bytes(h);
            self.csgcm[..4].copy_from_slice(&u128_to_words(h));
            let mut j0 = self.iv;
            j0[3] = j0[3].wrapping_sub(1);
            self.csgcmccm[4..].copy_from_slice(&j0);
            self.csgcmccm[..4].copy_from_slice(&[0; 4]);
        }
        self.cr &= !CR_CRYPEN;
    }

    /// Fold one block into the GCM accumulator: `S = (S ^ X) · H`.
    fn ghash(&mut self, x: u128) {
        let s = words_to_u128(&self.csgcmccm[..4]);
        let h = words_to_u128(&self.csgcm[..4]);
        self.csgcmccm[..4].copy_from_slice(&u128_to_words(gf128_mul(s ^ x, h)));
    }

    /// Fold one block into the CCM CBC-MAC: `MAC = E_K(MAC ^ X)`.
    fn cbc_mac(&mut self, aes: &Aes, x: u128) {
        let mac = words_to_u128(&self.csgcmccm[..4]) ^ x;
        let mut b = mac.to_be_bytes();
        aes.encrypt(&mut b);
        self.csgcmccm[..4].copy_from_slice(&u128_to_words(u128::from_be_bytes(b)));
    }

    /// `E_K(counter block)`, advancing the IV registers' counter by one in
    /// the low `bits` bits.
    fn keystream(&mut self, aes: &Aes, bits: u32) -> u128 {
        let ctr = words_to_u128(&self.iv);
        let mut b = ctr.to_be_bytes();
        aes.encrypt(&mut b);
        let mask = if bits >= 128 {
            u128::MAX
        } else {
            (1u128 << bits) - 1
        };
        let next = (ctr & !mask) | (ctr.wrapping_add(1) & mask);
        self.iv = u128_to_words(next);
        u128::from_be_bytes(b)
    }

    /// The last `NPBLB` bytes of a block zeroed.
    fn mask_npblb(&self, x: u128) -> u128 {
        let pad = self.npblb();
        if pad == 0 {
            x
        } else {
            x & !((1u128 << (pad * 8)) - 1)
        }
    }

    /// Whether `mode` in the current phase writes a result to the OUT FIFO.
    fn produces_output(&self, mode: Mode) -> bool {
        match mode {
            Mode::AesGcm => self.phase() >= 2,
            Mode::AesCcm => self.phase() >= 2,
            _ => true,
        }
    }

    /// Run every block the FIFOs allow (§35.4.6). Instantaneous; see the
    /// module docs on `BUSY`.
    fn pump(&mut self) {
        loop {
            if !self.crypen() {
                return;
            }
            let mode = Mode::from_cr(self.cr);
            match mode {
                Mode::Reserved => return,
                Mode::AesKeyPrep => {
                    self.prepare_key();
                    return;
                }
                Mode::AesGcm if self.phase() == 0 => {
                    self.gcm_init();
                    return;
                }
                _ => {}
            }
            if !mode.is_des() && self.aes_key_range().is_none() {
                return;
            }
            let words = mode.block_words();
            if self.in_len < words {
                return;
            }
            let output = self.produces_output(mode);
            if output && FIFO_WORDS - self.out_len < words {
                return;
            }
            let dt = self.datatype();
            let mut block = [0u32; 4];
            for slot in block.iter_mut().take(words) {
                *slot = swap(self.pop_in(), dt);
            }
            let result = if mode.is_des() {
                let r = self.des_block(mode, [block[0], block[1]]);
                Some([r[0], r[1], 0, 0])
            } else {
                self.aes_block(mode, words_to_u128(&block))
                    .map(u128_to_words)
            };
            if let Some(out) = result {
                for &w in out.iter().take(words) {
                    self.fifo_out[self.out_len] = swap(w, dt);
                    self.out_len += 1;
                }
            }
            if mode == Mode::AesCcm && self.phase() == 0 {
                // §35.7.1: CRYPEN clears after the CCM init phase.
                self.cr &= !CR_CRYPEN;
                return;
            }
        }
    }

    /// One DES/TDES block (FIPS 46-3; SP 800-38A for CBC).
    fn des_block(&mut self, mode: Mode, block: [u32; 2]) -> [u32; 2] {
        let to_bytes = |w: [u32; 2]| {
            let mut b = [0u8; 8];
            b[..4].copy_from_slice(&w[0].to_be_bytes());
            b[4..].copy_from_slice(&w[1].to_be_bytes());
            b
        };
        let from_bytes = |b: [u8; 8]| {
            [
                u32::from_be_bytes([b[0], b[1], b[2], b[3]]),
                u32::from_be_bytes([b[4], b[5], b[6], b[7]]),
            ]
        };
        let cbc = matches!(mode, Mode::TdesCbc | Mode::DesCbc);
        let decrypt = self.decrypting();
        let iv = [self.iv[0], self.iv[1]];
        let mut b = if cbc && !decrypt {
            to_bytes([block[0] ^ iv[0], block[1] ^ iv[1]])
        } else {
            to_bytes(block)
        };
        if matches!(mode, Mode::TdesEcb | Mode::TdesCbc) {
            let mut k = [0u8; 24];
            for (i, w) in self.key[2..8].iter().enumerate() {
                k[i * 4..i * 4 + 4].copy_from_slice(&w.to_be_bytes());
            }
            let c = TdesEde3::new(&k);
            if decrypt {
                c.decrypt_block(&mut b);
            } else {
                c.encrypt_block(&mut b);
            }
        } else {
            let mut k = [0u8; 8];
            k[..4].copy_from_slice(&self.key[2].to_be_bytes());
            k[4..].copy_from_slice(&self.key[3].to_be_bytes());
            let c = Des::new(&k);
            if decrypt {
                c.decrypt_block(&mut b);
            } else {
                c.encrypt_block(&mut b);
            }
        }
        let mut out = from_bytes(b);
        if cbc {
            if decrypt {
                out = [out[0] ^ iv[0], out[1] ^ iv[1]];
                self.iv[0] = block[0];
                self.iv[1] = block[1];
            } else {
                self.iv[0] = out[0];
                self.iv[1] = out[1];
            }
        }
        out
    }

    /// One AES block in any mode and phase; `None` when nothing is output.
    fn aes_block(&mut self, mode: Mode, x: u128) -> Option<u128> {
        let decrypt = self.decrypting();
        match mode {
            Mode::AesEcb | Mode::AesCbc => {
                let cbc = mode == Mode::AesCbc;
                let iv = words_to_u128(&self.iv);
                if decrypt {
                    let aes = self.aes_decrypt_key()?;
                    let mut b = x.to_be_bytes();
                    aes.decrypt(&mut b);
                    let mut p = u128::from_be_bytes(b);
                    if cbc {
                        p ^= iv;
                        self.iv = u128_to_words(x);
                    }
                    Some(p)
                } else {
                    let aes = self.aes_key()?;
                    let mut b = (if cbc { x ^ iv } else { x }).to_be_bytes();
                    aes.encrypt(&mut b);
                    let c = u128::from_be_bytes(b);
                    if cbc {
                        self.iv = u128_to_words(c);
                    }
                    Some(c)
                }
            }
            Mode::AesCtr => {
                let aes = self.aes_key()?;
                Some(x ^ self.keystream(&aes, 32))
            }
            Mode::AesGcm => {
                let aes = self.aes_key()?;
                match self.phase() {
                    1 => {
                        self.ghash(x);
                        None
                    }
                    2 => {
                        let y = x ^ self.keystream(&aes, 32);
                        let c = if decrypt { x } else { self.mask_npblb(y) };
                        self.ghash(c);
                        Some(y)
                    }
                    _ => {
                        self.ghash(x);
                        let mut j0 = words_to_u128(&self.csgcmccm[4..]).to_be_bytes();
                        aes.encrypt(&mut j0);
                        Some(words_to_u128(&self.csgcmccm[..4]) ^ u128::from_be_bytes(j0))
                    }
                }
            }
            Mode::AesCcm => {
                let aes = self.aes_key()?;
                match self.phase() {
                    0 => {
                        // B0 starts the CBC-MAC from zero.
                        self.csgcmccm[..4].copy_from_slice(&[0; 4]);
                        self.cbc_mac(&aes, x);
                        None
                    }
                    1 => {
                        self.cbc_mac(&aes, x);
                        None
                    }
                    2 => {
                        // Table 288: the flags byte keeps q - 1 in its low
                        // three bits, and the counter is 8q bits wide.
                        let q = ((self.iv[0] >> 24) & 0x7) + 1;
                        let y = x ^ self.keystream(&aes, 8 * q);
                        let p = if decrypt { self.mask_npblb(y) } else { x };
                        self.cbc_mac(&aes, p);
                        Some(y)
                    }
                    _ => {
                        let mut s0 = x.to_be_bytes();
                        aes.encrypt(&mut s0);
                        Some(words_to_u128(&self.csgcmccm[..4]) ^ u128::from_be_bytes(s0))
                    }
                }
            }
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// The register face
// ---------------------------------------------------------------------------

struct Registers {
    state: Mutex<State>,
    irq: Mutex<Option<WireSource>>,
    dma_in: Mutex<Option<WireSource>>,
    dma_out: Mutex<Option<WireSource>>,
    /// `RCC_AHB2ENR.CRYPEN` and `RCC_AHB2RSTR.CRYPRST`, as a board's wires
    /// deliver them.
    gate: ClockGate,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Gated for Registers {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        // `CRYPRST`: the whole register file, both FIFOs and the context.
        *self.state.lock() = State::new();
        self.refresh_outputs();
    }
}

impl Registers {
    /// Drive the three outputs from one register image, with no lock held
    /// across the wire calls (the re-entrancy contract in `CLAUDE.md`).
    fn refresh_outputs(&self) {
        let (irq, din, dout) = if self.gate.live() {
            let s = self.state.lock();
            (s.irq(), s.dma_in(), s.dma_out())
        } else {
            (false, false, false)
        };
        if let Some(wire) = self.irq.lock().as_ref() {
            wire.set(Level::from_bool(irq));
        }
        if let Some(wire) = self.dma_in.lock().as_ref() {
            wire.set(Level::from_bool(din));
        }
        if let Some(wire) = self.dma_out.lock().as_ref() {
            wire.set(Level::from_bool(dout));
        }
    }

    fn read_register(&self, offset: u64, debug: bool) -> core::result::Result<u32, BusError> {
        let mut s = self.state.lock();
        let value = match offset {
            R_CR => s.cr & CR_MASK,
            R_SR => s.sr(),
            R_DIN => {
                // §35.7.3: with CRYPEN clear a read pops the IN FIFO, oldest
                // first; with it set the value is undefined, and zero here.
                if s.crypen() || s.in_len == 0 {
                    0
                } else if debug {
                    s.fifo_in[0]
                } else {
                    s.pop_in()
                }
            }
            R_DOUT => {
                if s.out_len == 0 {
                    0
                } else if debug {
                    s.fifo_out[0]
                } else {
                    let w = s.pop_out();
                    // Room in the OUT FIFO may let a waiting block through.
                    s.pump();
                    w
                }
            }
            R_DMACR => s.dmacr,
            R_IMSCR => s.imscr,
            R_RISR => s.risr(),
            R_MISR => s.misr(),
            // The key registers are write-only (§35.7.9).
            o if (R_K..R_IV).contains(&o) && o % 4 == 0 => 0,
            o if (R_IV..R_CSGCMCCM).contains(&o) && o % 4 == 0 => s.iv[((o - R_IV) / 4) as usize],
            o if (R_CSGCMCCM..R_CSGCM).contains(&o) && o % 4 == 0 => {
                s.csgcmccm[((o - R_CSGCMCCM) / 4) as usize]
            }
            o if (R_CSGCM..REGISTER_BYTES).contains(&o) && o % 4 == 0 => {
                s.csgcm[((o - R_CSGCM) / 4) as usize]
            }
            _ => return Err(BusError::BadAccess),
        };
        Ok(value)
    }

    fn write_register(&self, offset: u64, value: u32) -> MemResult {
        let mut s = self.state.lock();
        match offset {
            R_CR => {
                s.cr = value & CR_MASK;
                // §35.7.1: FFLUSH acts only with the processor disabled.
                if value & CR_FFLUSH != 0 && value & CR_CRYPEN == 0 {
                    s.flush();
                }
            }
            R_DIN => s.push_in(value),
            R_DMACR => s.dmacr = value & (DMACR_DIEN | DMACR_DOEN),
            R_IMSCR => s.imscr = value & (IM_IN | IM_OUT),
            // Read-only registers: a write has no effect.
            R_SR | R_DOUT | R_RISR | R_MISR => {}
            o if (R_K..R_IV).contains(&o) && o % 4 == 0 => {
                s.key[((o - R_K) / 4) as usize] = value;
            }
            o if (R_IV..R_CSGCMCCM).contains(&o) && o % 4 == 0 => {
                s.iv[((o - R_IV) / 4) as usize] = value;
            }
            o if (R_CSGCMCCM..R_CSGCM).contains(&o) && o % 4 == 0 => {
                s.csgcmccm[((o - R_CSGCMCCM) / 4) as usize] = value;
            }
            o if (R_CSGCM..REGISTER_BYTES).contains(&o) && o % 4 == 0 => {
                s.csgcm[((o - R_CSGCM) / 4) as usize] = value;
            }
            _ => return Err(BusError::BadAccess),
        }
        s.pump();
        Ok(())
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if offset >= REGISTER_BYTES {
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            dst.fill(0);
            return Ok(());
        }
        let value = self.read_register(offset, attrs.debug)?;
        for (slot, byte) in dst.iter_mut().zip(value.to_le_bytes()) {
            *slot = byte;
        }
        if !attrs.debug {
            // A pop of either FIFO moves the levels.
            self.refresh_outputs();
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if offset >= REGISTER_BYTES || attrs.debug {
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            self.refresh_outputs();
            return Ok(());
        }
        let mut word = [0u8; 4];
        for (slot, byte) in word.iter_mut().zip(src) {
            *slot = *byte;
        }
        self.write_register(offset, u32::from_le_bytes(word))?;
        self.refresh_outputs();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        // §35.2: "accessible through 32-bit word single accesses only".
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// The STM32 CRYP cryptographic processor.
#[derive(Debug)]
pub struct Cryp {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Cryp {
    /// Build one from `.machine` properties. The class has none.
    ///
    /// # Errors
    ///
    /// If any property is set.
    pub fn new(props: &Props) -> Result<Cryp> {
        props.reader().finish()?;
        Ok(Cryp::build())
    }

    /// Build one directly.
    #[must_use]
    pub fn build() -> Cryp {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::new()),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            dma_in: Mutex::with_rank(LockRank::WIRE, None),
            dma_out: Mutex::with_rank(LockRank::WIRE, None),
            gate: ClockGate::new(),
        });
        let region = Arc::new(Region::io(
            "cryp",
            REGISTER_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Cryp { regs, region }
    }

    /// The interrupt line's level (low while the block is gated).
    #[must_use]
    pub fn irq_level(&self) -> Level {
        Level::from_bool(self.regs.gate.live() && self.regs.state.lock().irq())
    }

    /// Whether `cryp_in_dma` is asserted.
    #[must_use]
    pub fn dma_in_requesting(&self) -> bool {
        self.regs.gate.live() && self.regs.state.lock().dma_in()
    }

    /// Whether `cryp_out_dma` is asserted.
    #[must_use]
    pub fn dma_out_requesting(&self) -> bool {
        self.regs.gate.live() && self.regs.state.lock().dma_out()
    }
}

impl Device for Cryp {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::new();
        self.regs.refresh_outputs();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.regs.state.lock();
        w.write_u32(s.cr)?;
        w.write_u32(s.dmacr)?;
        w.write_u32(s.imscr)?;
        for v in s.key.iter().chain(&s.iv).chain(&s.csgcmccm).chain(&s.csgcm) {
            w.write_u32(*v)?;
        }
        w.write_u8(s.in_len as u8)?;
        for v in &s.fifo_in[..s.in_len] {
            w.write_u32(*v)?;
        }
        w.write_u8(s.out_len as u8)?;
        for v in &s.fifo_out[..s.out_len] {
            w.write_u32(*v)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::new();
        s.cr = r.read_u32()? & CR_MASK;
        s.dmacr = r.read_u32()? & (DMACR_DIEN | DMACR_DOEN);
        s.imscr = r.read_u32()? & (IM_IN | IM_OUT);
        for v in s
            .key
            .iter_mut()
            .chain(&mut s.iv)
            .chain(&mut s.csgcmccm)
            .chain(&mut s.csgcm)
        {
            *v = r.read_u32()?;
        }
        let fill = |r: &mut ChunkReader<'_>, fifo: &mut [u32; FIFO_WORDS]| -> Result<usize> {
            let len = usize::from(r.read_u8()?);
            if len > FIFO_WORDS {
                return Err(Error::State(format!(
                    "snapshot has {len} words in an eight-word CRYP FIFO"
                )));
            }
            for slot in fifo.iter_mut().take(len) {
                *slot = r.read_u32()?;
            }
            Ok(len)
        };
        s.in_len = fill(r, &mut s.fifo_in)?;
        s.out_len = fill(r, &mut s.fifo_out)?;
        *self.regs.state.lock() = s;
        self.regs.refresh_outputs();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let slot = match port {
            pin::IRQ => &self.regs.irq,
            pin::DMA_IN => &self.regs.dma_in,
            pin::DMA_OUT => &self.regs.dma_out,
            other => {
                return Err(Error::Config {
                    at: String::from(other),
                    message: format!(
                        "a CRYP processor drives `{}`, `{}` and `{}` and nothing else",
                        pin::IRQ,
                        pin::DMA_IN,
                        pin::DMA_OUT
                    ),
                });
            }
        };
        *slot.lock() = Some(source);
        self.regs.refresh_outputs();
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        gate::sink(&self.regs, port, sources)
    }

    fn announce(&self, _port: &str) {
        self.regs.refresh_outputs();
    }
}

impl Instance for Cryp {}

/// The `st.cryp` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32 CRYP processor: AES ECB/CBC/CTR/GCM/GMAC/CCM with key \
              preparation, DES and TDES ECB/CBC, FIFOs, DMA and interrupts (RM0433 §35)",
    properties: &[],
    construct: |props| Ok(Box::new(Cryp::new(props)?)),
};

/// Add this class to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind this class into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Cryp::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .port(pin::IRQ, PortDir::Out)
        .port(pin::DMA_IN, PortDir::Out)
        .port(pin::DMA_OUT, PortDir::Out)
        .region("")
        .region("regs");
    // `RCC_AHB2ENR.CRYPEN` and `RCC_AHB2RSTR.CRYPRST`.
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
