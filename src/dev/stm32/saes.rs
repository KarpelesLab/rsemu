//! The STM32U5 secure AES coprocessor (SAES).
//!
//! One class, `st.saes`: the AES engine of an STM32U545/585/5Ax/5Gx (RM0456
//! Rev 7 §50) at `0x420C0C00`, ECB and CBC with 128- or 256-bit keys, whose
//! key can come from the registers, from the **derived hardware unique key**
//! (DHUK), from the **boot hardware key** (BHK) the TAMP block holds, or from
//! the two XOR-ed; which can **wrap** a key — encrypt it under the DHUK — and
//! unwrap one straight into its key registers without software ever seeing
//! it. Trezor's Safe 5 firmware polls `SAES_SR.CCF`, so a storage stand-in
//! does not do.
//!
//! # The registers
//!
//! Offsets are Table 483's and the CMSIS `AES_TypeDef`. "SAES is an AMBA AHB
//! slave peripheral accessible through 32-bit single accesses only. Other
//! access types generate an AHB error" (§50.1): anything narrower is a bus
//! error.
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x000` | `CR` | `EN`, `DATATYPE`, `MODE`, `CHMOD`, `DMAINEN`/`DMAOUTEN`, `KEYSIZE`, `KEYPROT`, `KMOD`, `KSHAREID`, `KEYSEL`, `IPRST` |
//! | `0x004` | `SR` | `CCF` (mirror), `RDERR`, `WRERR`, `BUSY`, `KEYVALID` |
//! | `0x008` | `DINR` | four writes a block, the most significant word first |
//! | `0x00C` | `DOUTR` | four reads a block, likewise |
//! | `0x010`–`0x01C` | `KEYR0`–`KEYR3` | write-only: `KEY[31:0]` … `KEY[127:96]` |
//! | `0x020`–`0x02C` | `IVR0`–`IVR3` | `IVI[31:0]` … `IVI[127:96]`, moving as CBC chains |
//! | `0x030`–`0x03C` | `KEYR4`–`KEYR7` | `KEY[159:128]` … `KEY[255:224]` |
//! | `0x300` | `IER` | `CCFIE`, `RWEIE`, `KEIE`, `RNGEIE` |
//! | `0x304` | `ISR` | `CCF`, `RWEIF`, `KEIF`, `RNGEIF` |
//! | `0x308` | `ICR` | write one to clear; `RWEIF` clears `RDERR` and `WRERR` too |
//!
//! `DINR`/`DOUTR` words go through the `DATATYPE` swap (§50.4.11, Figure
//! 497): none, half-words, bytes or bits within each word. The key and IV
//! registers do not.
//!
//! # Keys (§50.4.12)
//!
//! * **`KEYSEL = 000`**, the registers: `KEYR0`..`KEYR3` (or `KEYR7` with
//!   `KEYSIZE`) written "in either ascending or descending order" with `EN`
//!   clear. When the last one lands `KEYVALID` sets; a write out of order is
//!   `KEIF` with `KEYVALID` clear. `KEIF` "must be cleared by the
//!   application software, otherwise KEYVALID cannot be set".
//! * **`001`, the DHUK**, "computed inside the SAES engine from a
//!   non-volatile OTP-based root hardware unique key". Neither the RHUK nor
//!   the derivation is published — they are what makes the key secret — so
//!   this model's RHUK is drawn from the board's `seed` and its DHUK is
//!   SHA-256 of the RHUK and the context the manual says the DHUK depends on
//!   ("privilege, KMOD\[1:0\], KEYSEL, CHMOD\[2:0\], and on whether SAES
//!   peripheral is secure or nonsecure", plus `KEYSIZE` and `KSHAREID`),
//!   truncated to the key size. What a firmware can observe is preserved: the
//!   key is stable for a board, differs between boards with different seeds,
//!   and differs between contexts. Nothing wrapped by a real part unwraps
//!   here, and nothing could.
//! * **`010`, the BHK**: `TAMP_BKP0R`..`BKP3R` (or `BKP7R`), `BKP0R` being
//!   `KEY[31:0]` (Table 480), over the bus from the TAMP block the `tamp`
//!   link names. On the part the key "is entirely transferred into key
//!   registers upon a secure application performing a single read of all
//!   TAMP_BKPxR registers"; here it is transferred the moment `KEYSEL` is
//!   written, and the reads firmware makes afterwards change nothing. While
//!   TAMP blocks the secrets (a tamper flag, `BKBLOCK`), or with no TAMP
//!   linked, the load fails with `KEIF`.
//! * **`100`, DHUK XOR BHK**; **`111`, the test key**, 256 bits of `0xA5`.
//!   Any other value is reserved and fails with `KEIF`.
//!
//! Writing a different `KEYSEL` erases the key registers and clears
//! `KEYVALID`; a hardware key loads at once, so `BUSY` is never seen set.
//! "KEYSEL\[2:0\] values different from zero … automatically protect the key
//! registers", as `KEYPROT` does a software key: once `KEYVALID` is set, an
//! access to `CR` or `DOUTR` whose security differs from the one that loaded
//! the key raises `KEIF` and clears `KEYVALID` and `EN` (Figure 498).
//!
//! # A cipher operation (§50.4.4–§50.4.8)
//!
//! `EN` cannot be set without `KEYVALID`. **Mode 1** encrypts and **Mode 3**
//! decrypts, a block per four `DINR` writes, its result in `DOUTR` with `CCF`
//! set; CBC chains through the IV registers, which read back the chaining
//! value. **Mode 2**, key preparation, completes as `EN` is set: `CCF`
//! rises and `EN` falls by itself (§50.4.5). The model keeps the cipher key
//! rather than the reversed key schedule, so a decryption that skipped
//! Mode 2 decrypts correctly here where the part would not.
//!
//! A `DINR` write while a result waits is `WRERR`; a `DOUTR` read with none
//! waiting is `RDERR` and reads zero; both raise `RWEIF` and change nothing
//! else. A block costs no virtual time: the 528 or 743 cycles of Table 482
//! are shorter than any polling loop, so `CCF` is set by the fourth write.
//!
//! **Wrapped keys** (`KMOD = 01`, §50.4.9): encryption is ordinary — the
//! wrapped key comes out of `DOUTR` — and in decryption the result goes into
//! the key registers instead (128 bits a block, `KEY[255:128]` first for a
//! 256-bit key), `DOUTR` reads as an error, and when the key is complete
//! `KEYVALID` sets and `KEYSEL` clears, leaving the unwrapped key in use.
//! **Shared keys** (`KMOD = 10`) unwrap the same way; the AES peripheral that
//! would take the key over its bus is not modelled.
//!
//! # DMA
//!
//! `dma-in` is high while `EN`, `DMAINEN` and the input phase stand (Mode 1
//! or 3, fewer than four words in and no result waiting); `dma-out` while
//! `EN`, `DMAOUTEN` and a result waits. RM0456 Table 137 puts them on GPDMA1
//! requests 103 and 104.
//!
//! # Tamper, and the reset
//!
//! A confirmed tamper event or `BKERASE` erases the device secrets, SAES's
//! key among them (Table 644): the next access finds the key registers
//! cleared, `KEYVALID` and `EN` down. `IPRST` "resets the SAES peripheral,
//! putting all registers to their default values, except the IPRST bit
//! itself"; so do `RCC_AHB2RSTR.SAESRST` and a system reset.
//!
//! # Not modelled, stated plainly
//!
//! * The RNG link: SAES "fetches random numbers from the RNG peripheral
//!   automatically after an IP reset"; here the fetch is instant and never
//!   fails, so `BUSY` stays clear and `RNGEIF` never rises.
//! * The side-channel countermeasures and their internal tamper
//!   (`saes_itamp_out`), and `KEIF` for a key-sharing size mismatch.
//! * The TZIC event of a Non-secure access when GTZC makes SAES Secure:
//!   that is the gate's, and the gate raises it.
//!
//! # Sources
//!
//! ST **RM0456** Rev 7 §50 (SAES) whole, §64 for the BHK's registers;
//! CMSIS `stm32u585xx.h` (Apache-2.0) for the register structure and bit
//! positions; **FIPS 197** for AES and **NIST SP 800-38A** for CBC; the
//! block cipher and SHA-256 are `purecrypto`'s. No emulator, HAL, LL or TF-M
//! source was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use core::fmt;

use purecrypto::cipher::{Aes128, Aes256, BlockCipher};
use purecrypto::hash::{Digest, Sha256};

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU32, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::dev::stm32::secrets::{DeviceSecrets, TAMP_SECRETS};
use crate::machine::Instance;
use crate::machine::realize::BindCtx;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.saes";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
const STATE_VERSION: u32 = 1;

/// How many bytes the block decodes: through `ICR`, in the 1 KiB the memory
/// map gives it.
pub const REGISTER_BYTES: u64 = 0x400;

/// The pin names a machine description wires.
pub mod pin {
    /// `SAES_IRQn`.
    pub const IRQ: &str = "irq";
    /// The input DMA request, `saes_in_dma`.
    pub const DMA_IN: &str = "dma-in";
    /// The output DMA request, `saes_out_dma`.
    pub const DMA_OUT: &str = "dma-out";
}

// -- registers -------------------------------------------------------------------

const CR: u64 = 0x000;
const SR: u64 = 0x004;
const DINR: u64 = 0x008;
const DOUTR: u64 = 0x00c;
const KEYR0: u64 = 0x010;
const IVR0: u64 = 0x020;
const KEYR4: u64 = 0x030;
const IER: u64 = 0x300;
const ISR: u64 = 0x304;
const ICR: u64 = 0x308;

/// `CR` fields (§50.7.1).
pub const CR_EN: u32 = 1 << 0;
const CR_DATATYPE_SHIFT: u32 = 1;
const CR_MODE_SHIFT: u32 = 3;
const CR_CHMOD_LOW: u32 = 0b11 << 5;
const CR_DMAINEN: u32 = 1 << 11;
const CR_DMAOUTEN: u32 = 1 << 12;
const CR_CHMOD_HIGH: u32 = 1 << 16;
/// `CR.KEYSIZE`: 256-bit keys.
pub const CR_KEYSIZE: u32 = 1 << 18;
const CR_KEYPROT: u32 = 1 << 19;
const CR_KMOD_SHIFT: u32 = 24;
const CR_KSHAREID_SHIFT: u32 = 26;
const CR_KEYSEL_SHIFT: u32 = 28;
const CR_KEYSEL: u32 = 0b111 << CR_KEYSEL_SHIFT;
/// `CR.IPRST`.
pub const CR_IPRST: u32 = 1 << 31;
/// The fields frozen while `EN` stays set: everything but `EN`, the DMA
/// enables and `IPRST` ("Attempts to write the bitfield are ignored … when
/// the EN bit … is set before the write access and it is not cleared by that
/// write access").
const CR_FROZEN: u32 = (0b11 << CR_DATATYPE_SHIFT)
    | (0b11 << CR_MODE_SHIFT)
    | CR_CHMOD_LOW
    | CR_CHMOD_HIGH
    | CR_KEYSIZE
    | CR_KEYPROT
    | (0b11 << CR_KMOD_SHIFT)
    | (0b11 << CR_KSHAREID_SHIFT)
    | CR_KEYSEL;
/// Every defined `CR` bit.
const CR_MASK: u32 = CR_FROZEN | CR_EN | CR_DMAINEN | CR_DMAOUTEN | CR_IPRST;

/// `SR` bits (§50.7.2).
pub const SR_CCF: u32 = 1 << 0;
const SR_RDERR: u32 = 1 << 1;
const SR_WRERR: u32 = 1 << 2;
/// `SR.KEYVALID`.
pub const SR_KEYVALID: u32 = 1 << 7;

/// `ISR`/`IER`/`ICR` bits (§50.7.17–19).
const IS_CCF: u32 = 1 << 0;
const IS_RWEIF: u32 = 1 << 1;
/// `ISR.KEIF`.
pub const IS_KEIF: u32 = 1 << 2;
const IS_MASK: u32 = 0xf;

/// `MODE`: encryption, key preparation, decryption.
const MODE_ENCRYPT: u32 = 0;
const MODE_PREPARE: u32 = 1;
const MODE_DECRYPT: u32 = 2;

/// `KEYSEL` values.
const KEYSEL_SOFTWARE: u32 = 0b000;
const KEYSEL_DHUK: u32 = 0b001;
const KEYSEL_BHK: u32 = 0b010;
const KEYSEL_XOR: u32 = 0b100;
const KEYSEL_TEST: u32 = 0b111;

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// Which way a software key is being written (§50.4.12).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum KeyOrder {
    None,
    Up(u8),
    Down(u8),
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    cr: u32,
    /// `RDERR`, `WRERR` and `KEYVALID`; `CCF` is the `ISR` bit.
    sr: u32,
    isr: u32,
    ier: u32,
    /// `KEYR0`..`KEYR7`.
    key: [u32; 8],
    /// `IVR0`..`IVR3`.
    iv: [u32; 4],
    din: [u32; 4],
    din_count: u8,
    dout: [u32; 4],
    /// Result words not yet read.
    dout_left: u8,
    order: KeyOrder,
    /// The security of the access that loaded the key.
    owner_secure: bool,
    /// The key the core computes with, latched as `EN` rises: during an
    /// unwrap the registers fill with the result while the core keeps the
    /// wrapping key.
    core_key: [u32; 8],
    /// Unwrapped blocks so far, of a key being unwrapped.
    unwrapped: u8,
}

impl State {
    fn reset() -> State {
        State {
            cr: 0,
            sr: 0,
            isr: 0,
            ier: 0,
            key: [0; 8],
            iv: [0; 4],
            din: [0; 4],
            din_count: 0,
            dout: [0; 4],
            dout_left: 0,
            order: KeyOrder::None,
            owner_secure: false,
            core_key: [0; 8],
            unwrapped: 0,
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

    fn kmod(&self) -> u32 {
        (self.cr >> CR_KMOD_SHIFT) & 3
    }

    fn keysel(&self) -> u32 {
        (self.cr & CR_KEYSEL) >> CR_KEYSEL_SHIFT
    }

    fn key_words(&self) -> usize {
        if self.cr & CR_KEYSIZE != 0 { 8 } else { 4 }
    }

    fn keyvalid(&self) -> bool {
        self.sr & SR_KEYVALID != 0
    }

    /// A decryption whose result is a key rather than data (§50.4.9–10).
    fn unwrapping(&self) -> bool {
        self.kmod() != 0 && self.mode() == MODE_DECRYPT
    }

    fn protected(&self) -> bool {
        self.keyvalid() && (self.cr & CR_KEYPROT != 0 || self.keysel() != KEYSEL_SOFTWARE)
    }

    /// Clear the key: registers, validity, the order of a key half written.
    fn erase_key(&mut self) {
        self.key = [0; 8];
        self.core_key = [0; 8];
        self.sr &= !SR_KEYVALID;
        self.order = KeyOrder::None;
        self.unwrapped = 0;
    }

    /// A key error: `KEIF`, and the key is gone with `EN`.
    fn key_error(&mut self) {
        self.isr |= IS_KEIF;
        self.erase_key();
        self.cr &= !CR_EN;
        self.din_count = 0;
        self.dout_left = 0;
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
        self.isr & self.ier & IS_MASK != 0
    }

    fn dma(&self) -> (bool, bool) {
        let data_mode = matches!(self.mode(), MODE_ENCRYPT | MODE_DECRYPT);
        let input = self.enabled()
            && self.cr & CR_DMAINEN != 0
            && data_mode
            && self.dout_left == 0
            && self.din_count < 4;
        let output = self.enabled() && self.cr & CR_DMAOUTEN != 0 && self.dout_left > 0;
        (input, output)
    }

    fn sr_value(&self) -> u32 {
        (self.sr & (SR_RDERR | SR_WRERR | SR_KEYVALID)) | (self.isr & IS_CCF)
    }
}

/// The AES core keyed with `words` (`KEYR0` first) of `n` words.
enum Core {
    A128(Aes128),
    A256(Aes256),
}

impl Core {
    fn new(words: &[u32; 8], n: usize) -> Core {
        // Table 480: KEYR(n-1) is the most significant word, the first bytes
        // of the FIPS 197 key.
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

    fn encrypt(&self, block: &mut [u8; 16]) {
        match self {
            Core::A128(c) => c.encrypt_block(block),
            Core::A256(c) => c.encrypt_block(block),
        }
    }

    fn decrypt(&self, block: &mut [u8; 16]) {
        match self {
            Core::A128(c) => c.decrypt_block(block),
            Core::A256(c) => c.decrypt_block(block),
        }
    }
}

/// Four words, the most significant first, as a FIPS 197 block.
fn to_block(words: &[u32; 4]) -> [u8; 16] {
    let mut b = [0u8; 16];
    for (i, w) in words.iter().enumerate() {
        b[i * 4..i * 4 + 4].copy_from_slice(&w.to_be_bytes());
    }
    b
}

fn from_block(b: &[u8; 16]) -> [u32; 4] {
    core::array::from_fn(|i| {
        u32::from_be_bytes([b[i * 4], b[i * 4 + 1], b[i * 4 + 2], b[i * 4 + 3]])
    })
}

/// The IV registers (`IVR0` least significant) as a block, and back.
fn iv_block(iv: &[u32; 4]) -> [u8; 16] {
    to_block(&[iv[3], iv[2], iv[1], iv[0]])
}

fn iv_words(b: &[u8; 16]) -> [u32; 4] {
    let w = from_block(b);
    [w[3], w[2], w[1], w[0]]
}

// ---------------------------------------------------------------------------
// The shared half
// ---------------------------------------------------------------------------

struct Shared {
    /// The root hardware unique key, from the board's `seed`.
    rhuk: [u8; 32],
    state: Mutex<State>,
    /// A leaf: taken under the state lock, and nothing is taken under it.
    secrets: Mutex<Option<Arc<DeviceSecrets>>>,
    /// The TAMP erasure count last seen. Derived, not saved.
    erasures_seen: AtomicU32,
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
        // `RCC_AHB2RSTR.SAESRST`.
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

    /// Apply a tamper erasure TAMP has published since the last look.
    fn check_erasure(&self, state: &mut State) {
        let Some(secrets) = self.secrets.lock().clone() else {
            return;
        };
        let now = secrets.erasures();
        if self.erasures_seen.swap(now, Ordering::Relaxed) != now {
            state.erase_key();
            state.cr &= !CR_EN;
            state.din_count = 0;
            state.dout_left = 0;
        }
    }

    /// The DHUK for the context `state` and `attrs` describe, `KEYR0` first.
    fn dhuk(&self, state: &State, attrs: MemAttrs) -> [u32; 8] {
        let mut h = Sha256::new();
        h.update(b"rsemu st.saes DHUK");
        h.update(&self.rhuk);
        h.update(&[
            u8::from(attrs.secure),
            u8::from(attrs.privileged),
            state.kmod() as u8,
            state.keysel() as u8,
            state.chmod() as u8,
            ((state.cr >> CR_KSHAREID_SHIFT) & 3) as u8,
            u8::from(state.cr & CR_KEYSIZE != 0),
        ]);
        let digest = h.finalize();
        let d = digest.as_ref();
        let n = state.key_words();
        let mut words = [0u32; 8];
        for i in 0..n {
            // The digest's first word is the key's most significant.
            words[n - 1 - i] =
                u32::from_be_bytes([d[i * 4], d[i * 4 + 1], d[i * 4 + 2], d[i * 4 + 3]]);
        }
        words
    }

    /// Load the hardware key `KEYSEL` names. On failure, `KEIF`.
    fn load_hardware_key(&self, state: &mut State, attrs: MemAttrs) {
        let n = state.key_words();
        let bhk = || self.secrets.lock().as_ref().and_then(|s| s.bhk());
        let key = match state.keysel() {
            KEYSEL_DHUK => Some(self.dhuk(state, attrs)),
            KEYSEL_BHK => bhk(),
            KEYSEL_XOR => bhk().map(|b| {
                let d = self.dhuk(state, attrs);
                core::array::from_fn(|i| d[i] ^ b[i])
            }),
            KEYSEL_TEST => Some([0xa5a5_a5a5; 8]),
            _ => None,
        };
        match key {
            Some(mut key) if state.isr & IS_KEIF == 0 => {
                for word in key.iter_mut().skip(n) {
                    *word = 0;
                }
                state.key = key;
                state.sr |= SR_KEYVALID;
                state.owner_secure = attrs.secure;
            }
            _ => {
                state.isr |= IS_KEIF;
                state.erase_key();
            }
        }
    }

    fn write_cr(&self, state: &mut State, value: u32, attrs: MemAttrs) {
        if value & CR_IPRST != 0 {
            *state = State {
                cr: CR_IPRST,
                ..State::reset()
            };
            return;
        }
        let old = state.cr;
        let frozen = old & CR_EN != 0 && value & CR_EN != 0;
        let mut new = value & CR_MASK & !CR_IPRST;
        if frozen {
            new = (new & !CR_FROZEN) | (old & CR_FROZEN);
        }
        // KEYSIZE first: it says how many words a key has.
        if (new ^ old) & CR_KEYSIZE != 0 {
            state.cr = (state.cr & !CR_KEYSIZE) | (new & CR_KEYSIZE);
            state.erase_key();
        }
        let old_sel = (old & CR_KEYSEL) >> CR_KEYSEL_SHIFT;
        let new_sel = (new & CR_KEYSEL) >> CR_KEYSEL_SHIFT;
        state.cr = (new & !CR_EN) | (state.cr & CR_EN);
        if !frozen && (new_sel != old_sel || (new_sel != 0 && !state.keyvalid())) {
            // "When the application software changes the key selection …
            // the key registers are immediately erased and the KEYVALID flag
            // cleared"; a repeated non-zero value reloads only if KEYVALID is
            // clear.
            if new_sel != old_sel {
                state.erase_key();
            }
            if new_sel != KEYSEL_SOFTWARE {
                self.load_hardware_key(state, attrs);
            }
        }
        let was_on = old & CR_EN != 0;
        let want_on = new & CR_EN != 0;
        if !want_on {
            state.cr &= !CR_EN;
            state.din_count = 0;
            state.dout_left = 0;
            return;
        }
        if was_on {
            return;
        }
        // "The bit cannot be set as long as KEYVALID = 0."
        if !state.keyvalid() {
            return;
        }
        state.cr |= CR_EN;
        state.din_count = 0;
        state.dout_left = 0;
        state.core_key = state.key;
        if state.mode() == MODE_PREPARE {
            // Key preparation: "The SAES is disabled by hardware when the
            // derivation key is available."
            state.isr |= IS_CCF;
            state.cr &= !CR_EN;
        }
    }

    /// One block in, a block (or a key half) out.
    fn process(&self, state: &mut State) {
        let core = Core::new(&state.core_key, state.key_words());
        let input = to_block(&state.din);
        let cbc = state.chmod() == 1;
        let mut block = input;
        let out = match state.mode() {
            MODE_DECRYPT => {
                core.decrypt(&mut block);
                if cbc {
                    let iv = iv_block(&state.iv);
                    for (b, v) in block.iter_mut().zip(iv) {
                        *b ^= v;
                    }
                    state.iv = iv_words(&input);
                }
                block
            }
            _ => {
                if cbc {
                    let iv = iv_block(&state.iv);
                    for (b, v) in block.iter_mut().zip(iv) {
                        *b ^= v;
                    }
                }
                core.encrypt(&mut block);
                if cbc {
                    state.iv = iv_words(&block);
                }
                block
            }
        };
        let words = from_block(&out);
        state.isr |= IS_CCF;
        if state.unwrapping() {
            // The result is a key: 128 bits a block into the registers,
            // `KEY[255:128]` first for a 256-bit key.
            let n = state.key_words();
            let base = if n == 8 && state.unwrapped == 0 { 4 } else { 0 };
            for (i, w) in words.iter().enumerate() {
                state.key[base + 3 - i] = *w;
            }
            state.unwrapped += 1;
            if usize::from(state.unwrapped) * 4 >= n {
                state.unwrapped = 0;
                state.sr |= SR_KEYVALID;
                state.cr &= !CR_KEYSEL;
                state.order = KeyOrder::None;
            } else {
                state.sr &= !SR_KEYVALID;
            }
            return;
        }
        state.dout = words;
        state.dout_left = 4;
    }

    fn write_key(&self, state: &mut State, index: usize, value: u32, attrs: MemAttrs) {
        if state.keysel() != KEYSEL_SOFTWARE {
            if !state.keyvalid() {
                // "if KEYSEL is different from 0 and KEYVALID = 0, the key is
                // directly loaded … hence writes to key register is ignored
                // and KEIF is set".
                state.isr |= IS_KEIF;
            }
            return;
        }
        let n = state.key_words();
        if state.enabled() || index >= n {
            return;
        }
        let last = (n - 1) as u8;
        let i = index as u8;
        let in_order = match state.order {
            KeyOrder::None => i == 0 || i == last,
            KeyOrder::Up(want) | KeyOrder::Down(want) => i == want,
        };
        if !in_order {
            // "SAES_KEYRx register write does not respect the correct order".
            state.isr |= IS_KEIF;
            state.erase_key();
            return;
        }
        state.sr &= !SR_KEYVALID;
        state.key[index] = value;
        let ascending = match state.order {
            KeyOrder::None => i == 0,
            KeyOrder::Up(_) => true,
            KeyOrder::Down(_) => false,
        };
        let complete = if ascending { i == last } else { i == 0 };
        if !complete {
            state.order = if ascending {
                KeyOrder::Up(i + 1)
            } else {
                KeyOrder::Down(i - 1)
            };
            return;
        }
        state.order = KeyOrder::None;
        // "KEIF must be cleared by the application software, otherwise
        // KEYVALID cannot be set."
        if state.isr & IS_KEIF == 0 {
            state.sr |= SR_KEYVALID;
            state.owner_secure = attrs.secure;
        }
    }

    fn read_register(&self, offset: u64, attrs: MemAttrs) -> u32 {
        let mut state = self.state.lock();
        if !attrs.debug {
            self.check_erasure(&mut state);
            if offset == CR && state.protected() && attrs.secure != state.owner_secure {
                state.key_error();
            }
        }
        match offset {
            CR => state.cr,
            SR => state.sr_value(),
            DOUTR => {
                if attrs.debug {
                    let k = usize::from(4 - state.dout_left.min(4));
                    return if state.dout_left > 0 {
                        state.swap(state.dout[k])
                    } else {
                        0
                    };
                }
                if state.protected() && attrs.secure != state.owner_secure {
                    state.key_error();
                    return 0;
                }
                if !state.enabled() {
                    return 0;
                }
                if state.unwrapping() || state.dout_left == 0 {
                    state.sr |= SR_RDERR;
                    state.isr |= IS_RWEIF;
                    return 0;
                }
                let k = usize::from(4 - state.dout_left);
                state.dout_left -= 1;
                state.swap(state.dout[k])
            }
            o if (IVR0..IVR0 + 16).contains(&o) => state.iv[((o - IVR0) / 4) as usize],
            IER => state.ier,
            ISR => state.isr,
            // `DINR`, the key registers and `ICR` are write-only.
            _ => 0,
        }
    }

    fn write_register(&self, offset: u64, value: u32, attrs: MemAttrs) {
        let mut state = self.state.lock();
        self.check_erasure(&mut state);
        if state.cr & CR_IPRST != 0 && !(offset == CR && value & CR_IPRST == 0) {
            // Held in reset: "The bit must be low while writing any
            // configuration registers".
            return;
        }
        match offset {
            CR => {
                // IPRST is how SAES is handed to another security context,
                // so it is honoured whoever asks; anything else from the
                // wrong context is a key error.
                if value & CR_IPRST == 0 && state.protected() && attrs.secure != state.owner_secure
                {
                    state.key_error();
                    return;
                }
                self.write_cr(&mut state, value, attrs);
            }
            DINR => {
                if !state.enabled() || state.mode() == MODE_PREPARE {
                    return;
                }
                if state.dout_left > 0 {
                    state.sr |= SR_WRERR;
                    state.isr |= IS_RWEIF;
                    return;
                }
                let k = usize::from(state.din_count);
                state.din[k] = state.swap(value);
                state.din_count += 1;
                if state.din_count == 4 {
                    state.din_count = 0;
                    self.process(&mut state);
                }
            }
            o if (KEYR0..KEYR0 + 16).contains(&o) => {
                self.write_key(&mut state, ((o - KEYR0) / 4) as usize, value, attrs);
            }
            o if (KEYR4..KEYR4 + 16).contains(&o) => {
                self.write_key(&mut state, 4 + ((o - KEYR4) / 4) as usize, value, attrs);
            }
            o if (IVR0..IVR0 + 16).contains(&o) => {
                // "Write operations to the SAES_IVRx registers when the SAES
                // peripheral is enabled have no effect".
                if !state.enabled() {
                    state.iv[((o - IVR0) / 4) as usize] = value;
                }
            }
            IER => state.ier = value & IS_MASK,
            ICR => {
                state.isr &= !(value & IS_MASK);
                if value & IS_RWEIF != 0 {
                    state.sr &= !(SR_RDERR | SR_WRERR);
                }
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
        let value = self.read_register(offset, attrs);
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
            // A debug write would feed a block or move a key.
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            return Ok(());
        }
        let value = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        self.write_register(offset, value, attrs);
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

/// An STM32U5 SAES.
#[derive(Debug)]
pub struct Saes {
    shared: Arc<Shared>,
    region: RegionRef,
    /// The TAMP object whose BHK this block loads, by path.
    tamp: Option<String>,
}

impl Saes {
    /// Validate `props` and build the block.
    ///
    /// * `seed` — what the root hardware unique key is drawn from (default
    ///   1, as the boards' `seed` parameter).
    /// * `tamp` — a link to the `st.tamp` whose backup registers hold the
    ///   boot hardware key. Without one, `KEYSEL` = BHK fails with `KEIF`.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown or malformed property.
    pub fn new(props: &Props) -> Result<Saes> {
        let mut r = props.reader();
        let seed: u64 = r.or("seed", 1)?;
        let tamp = r.optional_link("tamp")?.map(ToString::to_string);
        r.finish()?;
        let mut saes = Saes::build(seed);
        saes.tamp = tamp;
        Ok(saes)
    }

    /// Build one directly, its RHUK drawn from `seed`.
    #[must_use]
    pub fn build(seed: u64) -> Saes {
        let mut h = Sha256::new();
        h.update(b"rsemu st.saes RHUK");
        h.update(&seed.to_le_bytes());
        let mut rhuk = [0u8; 32];
        rhuk.copy_from_slice(h.finalize().as_ref());
        let shared = Arc::new(Shared {
            rhuk,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            secrets: Mutex::with_rank(LockRank::LEAF, None),
            erasures_seen: AtomicU32::new(0),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            dma_in: Mutex::with_rank(LockRank::WIRE, None),
            dma_out: Mutex::with_rank(LockRank::WIRE, None),
            levels: [const { AtomicBool::new(false) }; 3],
            gate: ClockGate::new(),
        });
        let region = Arc::new(Region::io(
            "saes",
            REGISTER_BYTES,
            Arc::clone(&shared) as Arc<dyn MemOps>,
        ));
        Saes {
            shared,
            region,
            tamp: None,
        }
    }

    /// Give this block the TAMP whose secrets it uses — what the `tamp` link
    /// does at bind time.
    pub fn attach_secrets(&self, secrets: Arc<DeviceSecrets>) {
        self.shared
            .erasures_seen
            .store(secrets.erasures(), Ordering::Relaxed);
        *self.shared.secrets.lock() = Some(secrets);
    }

    /// `SAES_SR`, without side effects.
    #[must_use]
    pub fn status(&self) -> u32 {
        self.shared.state.lock().sr_value()
    }

    /// The DMA request levels, `(in, out)`.
    #[must_use]
    pub fn dma_requesting(&self) -> (bool, bool) {
        self.shared.state.lock().dma()
    }
}

impl Device for Saes {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: `map` places the region, `wire` the pins, and the
        // `tamp` link is resolved at bind.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // SAES is not in the backup domain: every reset is a reset.
        *self.shared.state.lock() = State::reset();
        self.shared.drive(true);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = {
            let mut state = self.shared.state.lock();
            // An erasure TAMP published and nobody has looked at yet is part
            // of this state.
            self.shared.check_erasure(&mut state);
            state.clone()
        };
        for word in [state.cr, state.sr, state.isr, state.ier] {
            w.write_u32(word)?;
        }
        for word in state
            .key
            .iter()
            .chain(&state.iv)
            .chain(&state.din)
            .chain(&state.dout)
            .chain(&state.core_key)
        {
            w.write_u32(*word)?;
        }
        w.write_u8(state.din_count)?;
        w.write_u8(state.dout_left)?;
        let (kind, at) = match state.order {
            KeyOrder::None => (0, 0),
            KeyOrder::Up(k) => (1, k),
            KeyOrder::Down(k) => (2, k),
        };
        w.write_u8(kind)?;
        w.write_u8(at)?;
        w.write_bool(state.owner_secure)?;
        w.write_u8(state.unwrapped)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::reset();
        s.cr = r.read_u32()? & CR_MASK;
        s.sr = r.read_u32()? & (SR_RDERR | SR_WRERR | SR_KEYVALID);
        s.isr = r.read_u32()? & IS_MASK;
        s.ier = r.read_u32()? & IS_MASK;
        for word in s.key.iter_mut() {
            *word = r.read_u32()?;
        }
        for word in s.iv.iter_mut() {
            *word = r.read_u32()?;
        }
        for word in s.din.iter_mut() {
            *word = r.read_u32()?;
        }
        for word in s.dout.iter_mut() {
            *word = r.read_u32()?;
        }
        for word in s.core_key.iter_mut() {
            *word = r.read_u32()?;
        }
        s.din_count = r.read_u8()?;
        s.dout_left = r.read_u8()?;
        let kind = r.read_u8()?;
        let at = r.read_u8()?;
        s.order = match kind {
            0 => KeyOrder::None,
            1 => KeyOrder::Up(at),
            2 => KeyOrder::Down(at),
            other => {
                return Err(Error::State(format!(
                    "st.saes: key write order {other}, which no write produces"
                )));
            }
        };
        s.owner_secure = r.read_bool()?;
        s.unwrapped = r.read_u8()?;
        if s.din_count > 3 || s.dout_left > 4 || s.unwrapped > 1 {
            return Err(Error::State(String::from(
                "st.saes: a data phase no sequence of accesses reaches",
            )));
        }
        *self.shared.state.lock() = s;
        let secrets = self.shared.secrets.lock().clone();
        if let Some(secrets) = secrets {
            self.shared
                .erasures_seen
                .store(secrets.erasures(), Ordering::Relaxed);
        }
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
                        "st.saes drives `{}`, `{}` and `{}`",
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

impl Instance for Saes {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        if let Some(tamp) = &self.tamp {
            let secrets = ctx
                .export_as::<DeviceSecrets>(tamp, TAMP_SECRETS)
                .map_err(|e| Error::Config {
                    at: ctx.path().to_string(),
                    message: format!("`tamp` must name an st.tamp: {e}"),
                })?;
            self.attach_secrets(secrets);
        }
        Ok(())
    }
}

/// The `st.saes` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32U5 secure AES coprocessor: AES-128/256 ECB and CBC with key preparation, \
              DATATYPE swaps, software, DHUK, BHK, DHUK^BHK and test keys, key protection, \
              wrapped-key unwrap into the key registers, and DMA requests",
    properties: &[
        PropertySpec {
            name: "seed",
            kind: ValueKind::Uint,
            required: false,
            summary: "what the root hardware unique key, and so the DHUK, is drawn from \
                      (default 1)",
        },
        PropertySpec {
            name: "tamp",
            kind: ValueKind::Link,
            required: false,
            summary: "the st.tamp holding the boot hardware key in BKP0R-BKP7R",
        },
    ],
    construct: |props| Ok(Box::new(Saes::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Saes::new(props)?)))
}

/// What the validator should know about `st.saes`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("seed", ValueKind::Uint))
        .prop(PropSchema::new("tamp", ValueKind::Link))
        .region("")
        .region("regs")
        .port(pin::IRQ, PortDir::Out)
        .port(pin::DMA_IN, PortDir::Out)
        .port(pin::DMA_OUT, PortDir::Out);
    // `RCC_AHB2ENR1.SAESEN` and `RCC_AHB2RSTR1.SAESRST`.
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
