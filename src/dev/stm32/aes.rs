//! The STM32L4/L4+ AES hardware accelerator.
//!
//! One class, `st.aes`: the AES coprocessor of an STM32L4+ (RM0432 Rev 9
//! §36, "AES hardware accelerator"), at `AES_BASE` = `0x5006_0000` on
//! AHB2 of an STM32L4R/L4S. RM0351 §38 has the same block on the L4 parts
//! that carry one (L4x2, L4x3, L4A6, L4x5's crypto variants). ECB, CBC, CTR,
//! GCM, GMAC and CCM, with 128- or 256-bit keys, one block at a time through
//! four-word `DINR`/`DOUTR` phases. A Coldcard Mk4's boot loader stores its
//! seed through it.
//!
//! It is a different register map from the two AES blocks already here:
//! `st.cryp` (F4/H7) has FIFOs and its own key and context registers, and
//! `st.saes` (U5) has hardware keys, `IER`/`ISR`/`ICR` and no GCM or CCM. The
//! L4's `CR` carries its interrupt enables and the flag clears itself.
//!
//! # The registers
//!
//! Offsets are RM0432 §36.7's register map and the CMSIS `AES_TypeDef` of
//! `stm32l4s5xx.h`. The block takes 32-bit accesses only; anything narrower
//! is refused as a bus error.
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `CR` | `EN`, `DATATYPE`, `MODE`, `CHMOD`, `CCFC`, `ERRC`, `CCFIE`, `ERRIE`, `DMAINEN`, `DMAOUTEN`, `GCMPH`, `KEYSIZE`, `NPBLB` |
//! | `0x04` | `SR` | `CCF`, `RDERR`, `WRERR`, `BUSY` (read-only) |
//! | `0x08` | `DINR` | four writes a block, the most significant word first |
//! | `0x0C` | `DOUTR` | four reads a block, likewise |
//! | `0x10`–`0x1C` | `KEYR0`–`KEYR3` | `KEY[31:0]` … `KEY[127:96]` |
//! | `0x20`–`0x2C` | `IVR0`–`IVR3` | `IVI[31:0]` … `IVI[127:96]`; the counter, or B0 |
//! | `0x30`–`0x3C` | `KEYR4`–`KEYR7` | `KEY[159:128]` … `KEY[255:224]` |
//! | `0x40`–`0x5C` | `SUSP0R`–`SUSP7R` | the suspend context, storage |
//!
//! `DINR`/`DOUTR` words go through the `DATATYPE` swap: none, half-words,
//! bytes or bits within each word. The key and IV registers do not. `CCFC`
//! and `ERRC` are actions — they clear `CCF`, and `RDERR` with `WRERR` — and
//! read as zero.
//!
//! # Modes
//!
//! `CHMOD` is `CR[16]:CR[6:5]`: ECB `000`, CBC `001`, CTR `010`, GCM and GMAC
//! `011`, CCM `100`. `MODE` is `00` encryption, `01` key derivation, `10`
//! decryption and `11` key derivation then decryption.
//!
//! * **ECB/CBC.** A block per four `DINR` writes; CBC chains through the IV
//!   registers, which read back the chaining value. Key derivation (`MODE =
//!   01`) completes as `EN` is set: `CCF` rises and `EN` falls by itself. The
//!   model keeps the cipher key rather than the reversed key schedule, so a
//!   decryption that skipped it decrypts correctly here where the part would
//!   not; and `KEYRx` read back the key written, not a derived one.
//! * **CTR.** Encryption and decryption are one operation: the input XOR the
//!   cipher of the IV registers, after which `IVR0` — the 32-bit counter —
//!   goes up by one and wraps without carrying.
//! * **GCM and GMAC** (SP 800-38D) run in the four phases `GCMPH` names.
//!   *Init* (`00`): `EN` computes the hash subkey `H = E(K, 0)`, records the
//!   pre-counter block `J0` as the IV registers with `IVR0 = 1`, sets `CCF`
//!   and clears `EN`. *Header* (`01`): each block of additional data goes
//!   into the GHASH, `CCF` per block, nothing to read. *Payload* (`10`): CTR
//!   from the IV registers as written (`IVR0 = 2` for a 96-bit IV), the
//!   ciphertext into the GHASH, the result in `DOUTR`. *Final* (`11`): the
//!   length block `len(A) || len(C)` in bits, through `DINR` like any data,
//!   closes the GHASH, and `DOUTR` reads the tag `E(K, J0) XOR S`. GMAC is the
//!   same without a payload phase.
//! * **CCM** (SP 800-38C), the same phases. *Init*: the IV registers hold
//!   `B0`; `EN` starts the CBC-MAC with `E(K, B0)`, derives the counter block
//!   `Ctr0` from `B0`'s flags and nonce, puts it in the IV registers, sets
//!   `CCF` and clears `EN`. *Header*: formatted additional data (its length
//!   prefix and zero padding are the software's, as SP 800-38C §A.2.2 lays
//!   them out) into the MAC. *Payload*: `Ctr1`, `Ctr2`… as the keystream,
//!   the plaintext into the MAC. *Final*: the tag `MAC XOR E(K, Ctr0)` is
//!   ready to read as the phase starts, with `CCF` set; four `DINR` words
//!   written in this phase — a driver that hands back `Ctr0` — are accepted
//!   and change nothing, since the counter block is the engine's own.
//!
//! `NPBLB` (`CR[23:20]`), the padding bytes of a last, partial payload
//! block, keeps them out of the authentication: they read back as zero, and
//! neither the GHASH nor the CBC-MAC sees anything but zero there.
//!
//! A `DINR` write while a result waits is `WRERR`; a `DOUTR` read with none
//! waiting is `RDERR` and reads zero; neither changes anything else, and
//! `ERRIE` raises the interrupt for them as `CCFIE` does for `CCF`. A block
//! costs no virtual time, so `BUSY` is never seen set and `CCF` is set by
//! the fourth write.
//!
//! # DMA
//!
//! `dma-in` is high while `EN`, `DMAINEN` and an input phase stand (a mode
//! and phase that take data, fewer than four words in and no result
//! waiting); `dma-out` while `EN`, `DMAOUTEN` and a result waits. On the
//! L4R/L4S they are DMAMUX1 inputs 91 (`AES_IN`) and 92 (`AES_OUT`), the
//! numbering of RM0432's DMAMUX request table; the interrupt is `AES_IRQn`,
//! vector 79.
//!
//! # Not modelled, stated plainly
//!
//! * The suspend/resume of a long message (§36.4.9 ff.): `SUSPxR` is
//!   storage, and the internal state it would carry stays the model's.
//! * The cost of a block in core cycles; see above.
//!
//! # Sources
//!
//! ST **RM0432** Rev 9 §36 whole; CMSIS `stm32l4s5xx.h` (Apache-2.0) for the
//! register structure and bit positions; **FIPS 197** for AES, **NIST SP
//! 800-38A** for ECB, CBC and CTR, **SP 800-38D** for GCM and GMAC, **SP
//! 800-38C** for CCM. The block cipher is `purecrypto`'s; the chaining is the
//! peripheral's and lives here. No emulator, HAL or driver source was
//! consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::String;
use alloc::sync::Arc;
use core::fmt;

use purecrypto::cipher::{Aes128, Aes256, BlockCipher};

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir};

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.aes";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How many bytes the block decodes: the 1 KiB the memory map gives it.
pub const REGISTER_BYTES: u64 = 0x400;

/// The pin names a machine description wires.
pub mod pin {
    /// `AES_IRQn`.
    pub const IRQ: &str = "irq";
    /// The input DMA request, `AES_IN`.
    pub const DMA_IN: &str = "dma-in";
    /// The output DMA request, `AES_OUT`.
    pub const DMA_OUT: &str = "dma-out";
}

// -- registers -------------------------------------------------------------------

const CR: u64 = 0x00;
const SR: u64 = 0x04;
const DINR: u64 = 0x08;
const DOUTR: u64 = 0x0c;
const KEYR0: u64 = 0x10;
const IVR0: u64 = 0x20;
const KEYR4: u64 = 0x30;
const SUSP0R: u64 = 0x40;

/// `CR.EN`.
pub const CR_EN: u32 = 1 << 0;
const CR_DATATYPE_SHIFT: u32 = 1;
const CR_MODE_SHIFT: u32 = 3;
const CR_CHMOD_LOW: u32 = 0b11 << 5;
/// `CR.CCFC`: write one to clear `CCF`.
pub const CR_CCFC: u32 = 1 << 7;
/// `CR.ERRC`: write one to clear `RDERR` and `WRERR`.
pub const CR_ERRC: u32 = 1 << 8;
const CR_CCFIE: u32 = 1 << 9;
const CR_ERRIE: u32 = 1 << 10;
const CR_DMAINEN: u32 = 1 << 11;
const CR_DMAOUTEN: u32 = 1 << 12;
const CR_GCMPH_SHIFT: u32 = 13;
const CR_CHMOD_HIGH: u32 = 1 << 16;
/// `CR.KEYSIZE`: 256-bit keys.
pub const CR_KEYSIZE: u32 = 1 << 18;
const CR_NPBLB_SHIFT: u32 = 20;
/// Every stored `CR` bit: `CCFC` and `ERRC` are actions.
const CR_MASK: u32 = CR_EN
    | (0b11 << CR_DATATYPE_SHIFT)
    | (0b11 << CR_MODE_SHIFT)
    | CR_CHMOD_LOW
    | CR_CCFIE
    | CR_ERRIE
    | CR_DMAINEN
    | CR_DMAOUTEN
    | (0b11 << CR_GCMPH_SHIFT)
    | CR_CHMOD_HIGH
    | CR_KEYSIZE
    | (0xf << CR_NPBLB_SHIFT);

/// `SR.CCF`.
pub const SR_CCF: u32 = 1 << 0;
/// `SR.RDERR`.
pub const SR_RDERR: u32 = 1 << 1;
/// `SR.WRERR`.
pub const SR_WRERR: u32 = 1 << 2;
const SR_MASK: u32 = SR_CCF | SR_RDERR | SR_WRERR;

/// `MODE`.
const MODE_ENCRYPT: u32 = 0;
const MODE_DERIVE: u32 = 1;

/// `CHMOD`.
const CHMOD_ECB: u32 = 0;
const CHMOD_CBC: u32 = 1;
const CHMOD_CTR: u32 = 2;
const CHMOD_GCM: u32 = 3;
const CHMOD_CCM: u32 = 4;

/// `GCMPH`.
const PHASE_INIT: u32 = 0;
const PHASE_HEADER: u32 = 1;
const PHASE_PAYLOAD: u32 = 2;
const PHASE_FINAL: u32 = 3;

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    cr: u32,
    /// `CCF`, `RDERR`, `WRERR`.
    sr: u32,
    /// `KEYR0`..`KEYR7`.
    key: [u32; 8],
    /// `IVR0`..`IVR3`.
    iv: [u32; 4],
    /// `SUSP0R`..`SUSP7R`.
    susp: [u32; 8],
    din: [u32; 4],
    din_count: u8,
    dout: [u32; 4],
    /// Result words not yet read.
    dout_left: u8,
    /// GCM: the hash subkey `H`.
    h: u128,
    /// GCM: the GHASH so far; CCM: the CBC-MAC so far.
    acc: u128,
    /// GCM: `J0`; CCM: `Ctr0`.
    j0: u128,
}

impl State {
    fn reset() -> State {
        State {
            cr: 0,
            sr: 0,
            key: [0; 8],
            iv: [0; 4],
            susp: [0; 8],
            din: [0; 4],
            din_count: 0,
            dout: [0; 4],
            dout_left: 0,
            h: 0,
            acc: 0,
            j0: 0,
        }
    }

    fn enabled(&self) -> bool {
        self.cr & CR_EN != 0
    }

    fn mode(&self) -> u32 {
        (self.cr >> CR_MODE_SHIFT) & 3
    }

    fn chmod(&self) -> u32 {
        ((self.cr & CR_CHMOD_LOW) >> 5) | if self.cr & CR_CHMOD_HIGH != 0 { 4 } else { 0 }
    }

    fn phase(&self) -> u32 {
        (self.cr >> CR_GCMPH_SHIFT) & 3
    }

    fn npblb(&self) -> u32 {
        (self.cr >> CR_NPBLB_SHIFT) & 0xf
    }

    /// GCM, GMAC or CCM: the modes with phases.
    fn phased(&self) -> bool {
        matches!(self.chmod(), CHMOD_GCM | CHMOD_CCM)
    }

    /// `MODE` 10 or 11: the derivation of `11` is the model's no-op (see the
    /// module header), so both decrypt.
    fn decrypting(&self) -> bool {
        !matches!(self.mode(), MODE_ENCRYPT | MODE_DERIVE)
    }

    fn key_words(&self) -> usize {
        if self.cr & CR_KEYSIZE != 0 { 8 } else { 4 }
    }

    /// Whether `DINR` takes data now: the engine is on, in a mode and phase
    /// that read data, and no result waits.
    fn takes_input(&self) -> bool {
        if !self.enabled() || self.mode() == MODE_DERIVE || self.dout_left > 0 {
            return false;
        }
        if self.phased() {
            return match self.phase() {
                PHASE_INIT => false,
                PHASE_FINAL => self.chmod() == CHMOD_GCM,
                _ => true,
            };
        }
        true
    }

    fn swap(&self, word: u32) -> u32 {
        match (self.cr >> CR_DATATYPE_SHIFT) & 3 {
            0 => word,
            1 => word.rotate_left(16),
            2 => word.swap_bytes(),
            _ => word.reverse_bits(),
        }
    }

    fn irq(&self) -> bool {
        (self.cr & CR_CCFIE != 0 && self.sr & SR_CCF != 0)
            || (self.cr & CR_ERRIE != 0 && self.sr & (SR_RDERR | SR_WRERR) != 0)
    }

    fn dma(&self) -> (bool, bool) {
        let input = self.cr & CR_DMAINEN != 0 && self.din_count < 4 && self.takes_input();
        let output = self.enabled() && self.cr & CR_DMAOUTEN != 0 && self.dout_left > 0;
        (input, output)
    }

    fn iv_block(&self) -> u128 {
        words_to_u128(&[self.iv[3], self.iv[2], self.iv[1], self.iv[0]])
    }

    fn set_iv_block(&mut self, value: u128) {
        let w = u128_to_words(value);
        self.iv = [w[3], w[2], w[1], w[0]];
    }

    /// The IV registers with `IVR0`, the 32-bit counter, one further on.
    fn step_counter(&mut self) {
        self.iv[0] = self.iv[0].wrapping_add(1);
    }

    /// `block` with its last `NPBLB` bytes zeroed.
    fn mask_padding(&self, block: u128) -> u128 {
        match self.npblb() {
            0 => block,
            pad => block & !((1u128 << (pad * 8)) - 1),
        }
    }

    /// Stop whatever block was half written or half read.
    fn abort_data(&mut self) {
        self.din_count = 0;
        self.dout_left = 0;
    }
}

/// Four words, the most significant first, as one 128-bit block.
fn words_to_u128(w: &[u32; 4]) -> u128 {
    w.iter().fold(0u128, |acc, &x| (acc << 32) | u128::from(x))
}

fn u128_to_words(v: u128) -> [u32; 4] {
    core::array::from_fn(|i| (v >> (96 - 32 * i)) as u32)
}

/// Multiplication in GF(2^128) with GCM's bit order (SP 800-38D §6.3,
/// Algorithm 1).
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

/// The AES core keyed with `n` words of `KEYRx`.
enum Core {
    A128(Aes128),
    A256(Aes256),
}

impl Core {
    fn new(words: &[u32; 8], n: usize) -> Core {
        // `KEYR(n-1)` is the most significant word: the first bytes of the
        // FIPS 197 key.
        let mut bytes = [0u8; 32];
        for i in 0..n {
            bytes[i * 4..i * 4 + 4].copy_from_slice(&words[n - 1 - i].to_be_bytes());
        }
        if n == 8 {
            Core::A256(Aes256::new(&bytes))
        } else {
            let mut k = [0u8; 16];
            k.copy_from_slice(&bytes[..16]);
            Core::A128(Aes128::new(&k))
        }
    }

    fn encrypt(&self, block: u128) -> u128 {
        let mut b = block.to_be_bytes();
        match self {
            Core::A128(c) => c.encrypt_block(&mut b),
            Core::A256(c) => c.encrypt_block(&mut b),
        }
        u128::from_be_bytes(b)
    }

    fn decrypt(&self, block: u128) -> u128 {
        let mut b = block.to_be_bytes();
        match self {
            Core::A128(c) => c.decrypt_block(&mut b),
            Core::A256(c) => c.decrypt_block(&mut b),
        }
        u128::from_be_bytes(b)
    }
}

// ---------------------------------------------------------------------------
// The shared half
// ---------------------------------------------------------------------------

struct Shared {
    state: Mutex<State>,
    irq: Mutex<Option<WireSource>>,
    dma_in: Mutex<Option<WireSource>>,
    dma_out: Mutex<Option<WireSource>>,
    levels: [AtomicBool; 3],
    gate: ClockGate,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Shared").finish_non_exhaustive()
    }
}

impl Gated for Shared {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        // `RCC_AHB2RSTR.AESRST`.
        *self.state.lock() = State::reset();
        self.drive(true);
    }
}

impl Shared {
    /// Drive `irq` and the DMA requests where they moved, or all of them.
    /// Called with no lock held.
    fn drive(&self, force: bool) {
        let (irq, (din, dout)) = {
            let s = self.state.lock();
            (s.irq(), s.dma())
        };
        let irq_pin = self.irq.lock().clone();
        let in_pin = self.dma_in.lock().clone();
        let out_pin = self.dma_out.lock().clone();
        for (i, (level, pin)) in [(irq, irq_pin), (din, in_pin), (dout, out_pin)]
            .into_iter()
            .enumerate()
        {
            let was = self.levels[i].swap(level, Ordering::Relaxed);
            if (force || was != level)
                && let Some(pin) = pin
            {
                pin.set(Level::from_bool(level));
            }
        }
    }

    fn write_cr(state: &mut State, value: u32) {
        if value & CR_CCFC != 0 {
            state.sr &= !SR_CCF;
        }
        if value & CR_ERRC != 0 {
            state.sr &= !(SR_RDERR | SR_WRERR);
        }
        let old = state.cr;
        state.cr = value & CR_MASK;
        let was_on = old & CR_EN != 0;
        if !state.enabled() {
            state.abort_data();
            return;
        }
        let new_phase = !was_on || (old ^ state.cr) & (0b11 << CR_GCMPH_SHIFT) != 0;
        if !was_on {
            state.abort_data();
        }
        if !new_phase {
            return;
        }
        if !was_on && state.mode() == MODE_DERIVE {
            // Key derivation is over as it starts: `CCF`, and `EN` falls by
            // itself. The model keeps the cipher key (see the module header).
            state.sr |= SR_CCF;
            state.cr &= !CR_EN;
            return;
        }
        if !state.phased() {
            return;
        }
        let core = Core::new(&state.key, state.key_words());
        match (state.chmod(), state.phase()) {
            (CHMOD_GCM, PHASE_INIT) => {
                state.h = core.encrypt(0);
                state.acc = 0;
                state.j0 = (state.iv_block() & !0xffff_ffff) | 1;
                state.sr |= SR_CCF;
                state.cr &= !CR_EN;
            }
            (CHMOD_CCM, PHASE_INIT) => {
                // SP 800-38C §A.3: `Ctr0` is `B0`'s flags' `q - 1` field and
                // its nonce, with the counter field zero.
                let b0 = state.iv_block();
                let q = ((b0 >> 120) & 7) as u32 + 1;
                let flags = (b0 >> 120) & 7;
                let nonce_mask = (u128::MAX >> 8) & !((1u128 << (8 * q)) - 1);
                state.j0 = (flags << 120) | (b0 & nonce_mask);
                state.acc = core.encrypt(b0);
                state.set_iv_block(state.j0);
                state.sr |= SR_CCF;
                state.cr &= !CR_EN;
            }
            (CHMOD_CCM, PHASE_FINAL) => {
                state.dout = u128_to_words(state.acc ^ core.encrypt(state.j0));
                state.dout_left = 4;
                state.din_count = 0;
                state.sr |= SR_CCF;
            }
            _ => {}
        }
    }

    /// Four words are in: run the block the mode and phase say.
    fn process(state: &mut State) {
        let core = Core::new(&state.key, state.key_words());
        let input = words_to_u128(&state.din);
        state.sr |= SR_CCF;
        let out = match state.chmod() {
            CHMOD_ECB | CHMOD_CBC => {
                let cbc = state.chmod() == CHMOD_CBC;
                if state.decrypting() {
                    let mut block = core.decrypt(input);
                    if cbc {
                        block ^= state.iv_block();
                        state.set_iv_block(input);
                    }
                    block
                } else {
                    let block = if cbc { input ^ state.iv_block() } else { input };
                    let block = core.encrypt(block);
                    if cbc {
                        state.set_iv_block(block);
                    }
                    block
                }
            }
            CHMOD_CTR => {
                let out = input ^ core.encrypt(state.iv_block());
                state.step_counter();
                out
            }
            CHMOD_GCM => match state.phase() {
                PHASE_HEADER => {
                    state.acc = gf128_mul(state.acc ^ input, state.h);
                    return;
                }
                PHASE_PAYLOAD => {
                    let out = state.mask_padding(input ^ core.encrypt(state.iv_block()));
                    state.step_counter();
                    let hashed = if state.decrypting() {
                        state.mask_padding(input)
                    } else {
                        out
                    };
                    state.acc = gf128_mul(state.acc ^ hashed, state.h);
                    out
                }
                PHASE_FINAL => {
                    let s = gf128_mul(state.acc ^ input, state.h);
                    s ^ core.encrypt(state.j0)
                }
                _ => return,
            },
            CHMOD_CCM => match state.phase() {
                PHASE_HEADER => {
                    state.acc = core.encrypt(state.acc ^ input);
                    return;
                }
                PHASE_PAYLOAD => {
                    state.step_counter();
                    let out = state.mask_padding(input ^ core.encrypt(state.iv_block()));
                    let plain = if state.decrypting() {
                        out
                    } else {
                        state.mask_padding(input)
                    };
                    state.acc = core.encrypt(state.acc ^ plain);
                    out
                }
                // The tag was ready as the phase began; a block written now
                // is a driver handing back `Ctr0`, and changes nothing.
                _ => return,
            },
            // `CHMOD` 101–111 are reserved: nothing comes out.
            _ => return,
        };
        state.dout = u128_to_words(out);
        state.dout_left = 4;
    }

    fn read_register(&self, offset: u64, debug: bool) -> u32 {
        let mut state = self.state.lock();
        match offset {
            CR => state.cr,
            SR => state.sr,
            DOUTR => {
                let k = usize::from(4 - state.dout_left.min(4));
                if debug {
                    // A debugger looks at the next word and moves nothing.
                    return if state.dout_left > 0 {
                        state.swap(state.dout[k])
                    } else {
                        0
                    };
                }
                if !state.enabled() {
                    return 0;
                }
                if state.dout_left == 0 {
                    state.sr |= SR_RDERR;
                    return 0;
                }
                state.dout_left -= 1;
                state.swap(state.dout[k])
            }
            o if (KEYR0..KEYR0 + 16).contains(&o) => state.key[((o - KEYR0) / 4) as usize],
            o if (IVR0..IVR0 + 16).contains(&o) => state.iv[((o - IVR0) / 4) as usize],
            o if (KEYR4..KEYR4 + 16).contains(&o) => state.key[4 + ((o - KEYR4) / 4) as usize],
            o if (SUSP0R..SUSP0R + 32).contains(&o) => state.susp[((o - SUSP0R) / 4) as usize],
            _ => 0,
        }
    }

    fn write_register(&self, offset: u64, value: u32) {
        let mut state = self.state.lock();
        match offset {
            CR => Shared::write_cr(&mut state, value),
            DINR => {
                if !state.enabled() {
                    return;
                }
                if state.chmod() == CHMOD_CCM && state.phase() == PHASE_FINAL {
                    // See the module header: `Ctr0` handed back, ignored.
                    return;
                }
                if state.dout_left > 0 {
                    state.sr |= SR_WRERR;
                    return;
                }
                if !state.takes_input() {
                    return;
                }
                let k = usize::from(state.din_count);
                state.din[k] = state.swap(value);
                state.din_count += 1;
                if state.din_count == 4 {
                    state.din_count = 0;
                    Shared::process(&mut state);
                }
            }
            // The key and IV registers are written with `EN` clear; a write
            // while a computation runs would change it under the engine.
            o if (KEYR0..KEYR0 + 16).contains(&o) => {
                if !state.enabled() {
                    state.key[((o - KEYR0) / 4) as usize] = value;
                }
            }
            o if (KEYR4..KEYR4 + 16).contains(&o) => {
                if !state.enabled() {
                    state.key[4 + ((o - KEYR4) / 4) as usize] = value;
                }
            }
            o if (IVR0..IVR0 + 16).contains(&o) => {
                if !state.enabled() {
                    state.iv[((o - IVR0) / 4) as usize] = value;
                }
            }
            o if (SUSP0R..SUSP0R + 32).contains(&o) => {
                state.susp[((o - SUSP0R) / 4) as usize] = value;
            }
            _ => {}
        }
    }
}

impl MemOps for Shared {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if dst.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            dst.fill(0);
            return Ok(());
        }
        let value = self.read_register(offset, attrs.debug);
        dst.copy_from_slice(&value.to_le_bytes());
        if !attrs.debug {
            self.drive(false);
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 || !offset.is_multiple_of(4) {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A debug write to `DINR` would run a block, to `CR` start one.
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            return Ok(());
        }
        let value = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        self.write_register(offset, value);
        self.drive(false);
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// An STM32L4/L4+ AES hardware accelerator.
#[derive(Debug)]
pub struct Aes {
    shared: Arc<Shared>,
    region: RegionRef,
}

impl Aes {
    /// Validate `props` (there are none) and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for a property this class does not have.
    pub fn new(props: &Props) -> Result<Aes> {
        props.reader().finish()?;
        Ok(Aes::build())
    }

    /// The device, out of reset.
    #[must_use]
    pub fn build() -> Aes {
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            dma_in: Mutex::with_rank(LockRank::WIRE, None),
            dma_out: Mutex::with_rank(LockRank::WIRE, None),
            levels: [const { AtomicBool::new(false) }; 3],
            gate: ClockGate::new(),
        });
        let region = Arc::new(Region::io(
            "aes",
            REGISTER_BYTES,
            Arc::clone(&shared) as Arc<dyn MemOps>,
        ));
        Aes { shared, region }
    }

    /// `SR`, for a test or a debugger. No side effect.
    #[must_use]
    pub fn status(&self) -> u32 {
        self.shared.state.lock().sr
    }

    /// Whether the input and output DMA requests stand, in that order.
    #[must_use]
    pub fn dma_requesting(&self) -> (bool, bool) {
        self.shared.state.lock().dma()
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
        *self.shared.state.lock() = State::reset();
        self.shared.drive(true);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.shared.state.lock().clone();
        w.write_u32(state.cr)?;
        w.write_u32(state.sr)?;
        for word in state
            .key
            .iter()
            .chain(&state.iv)
            .chain(&state.susp)
            .chain(&state.din)
            .chain(&state.dout)
        {
            w.write_u32(*word)?;
        }
        w.write_u8(state.din_count)?;
        w.write_u8(state.dout_left)?;
        for v in [state.h, state.acc, state.j0] {
            w.write_u64((v >> 64) as u64)?;
            w.write_u64(v as u64)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset();
        s.cr = r.read_u32()? & CR_MASK;
        s.sr = r.read_u32()? & SR_MASK;
        for word in s
            .key
            .iter_mut()
            .chain(s.iv.iter_mut())
            .chain(s.susp.iter_mut())
            .chain(s.din.iter_mut())
            .chain(s.dout.iter_mut())
        {
            *word = r.read_u32()?;
        }
        s.din_count = r.read_u8()?;
        s.dout_left = r.read_u8()?;
        let mut wide = [0u128; 3];
        for v in &mut wide {
            let hi = r.read_u64()?;
            let lo = r.read_u64()?;
            *v = (u128::from(hi) << 64) | u128::from(lo);
        }
        [s.h, s.acc, s.j0] = wide;
        if s.din_count > 3 || s.dout_left > 4 {
            return Err(Error::State(String::from(
                "st.aes: a data phase no sequence of accesses reaches",
            )));
        }
        *self.shared.state.lock() = s;
        self.shared.drive(true);
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        gate::sink(&self.shared, port, sources)
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let slot = match port {
            pin::IRQ => &self.shared.irq,
            pin::DMA_IN => &self.shared.dma_in,
            pin::DMA_OUT => &self.shared.dma_out,
            _ => {
                return Err(Error::Config {
                    at: String::from(port),
                    message: format!(
                        "st.aes drives `{}`, `{}` and `{}`",
                        pin::IRQ,
                        pin::DMA_IN,
                        pin::DMA_OUT
                    ),
                });
            }
        };
        *slot.lock() = Some(source);
        self.shared.drive(true);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.shared.drive(true);
    }
}

impl Instance for Aes {}

/// The `st.aes` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32L4/L4+ AES accelerator: AES-128/256 in ECB, CBC, CTR, GCM, GMAC and CCM \
              through four-word DINR/DOUTR phases, key derivation, DATATYPE swaps, NPBLB, \
              CCF/RDERR/WRERR with their interrupt, and DMA requests",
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

/// What a machine description may write for [`CLASS`].
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
        .port(pin::IRQ, PortDir::Out)
        .port(pin::DMA_IN, PortDir::Out)
        .port(pin::DMA_OUT, PortDir::Out);
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
