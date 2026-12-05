//! The AES accelerator of the ESP32 (`0x3ff01000`) and the ESP32-S3
//! (`0x6003a000`), one class for both: the `chip` property picks the layout.
//! One block per start, in the cipher's raw (ECB) form; the cipher itself is
//! `purecrypto`'s FIPS 197 AES.
//!
//! **ESP32** — TRM v5.9 chapter 14 (AES Accelerator), offsets from
//! `soc/hwcrypto_reg.h`:
//!
//! * `AES_MODE` (`0x08`, bits 2:0) picks AES-128/192/256 encryption (0-2)
//!   or decryption (4-6), Table 14.3-1; 3 and 7 are not operations, and a
//!   start in either changes nothing.
//! * `AES_KEY_0..7` (`0x10`-`0x2c`) hold the key and `AES_TEXT_0..3`
//!   (`0x30`-`0x3c`) the block, replaced in place by the result (§14.3.2).
//! * `AES_ENDIAN` (`0x40`, bits 5:0, reset `0x3f`) says how those bytes map
//!   onto FIPS 197's key words and State (§14.3.3, Tables 14.3-2 to 14.3-5):
//!   bits 1:0 for the key, 3:2 for the input text, 5:4 for the output text.
//!   In each pair the high bit keeps register order (register *i* is word
//!   *i*; clear, the order is reversed) and the low bit takes a word's bytes
//!   least significant first (clear, most significant first). The reset
//!   value is plain memory order.
//! * `AES_START` (`0x00`) runs the operation; `AES_IDLE` (`0x04`) reads 1.
//!
//! **ESP32-S3** — TRM v1.8 chapter 19 (AES Accelerator), Typical AES mode
//! (§19.4), offsets from `soc/hwcrypto_reg.h`:
//!
//! * `AES_KEY_0..7` (`0x00`-`0x1c`), `AES_TEXT_IN_0..3` (`0x20`-`0x2c`) and
//!   the read-only `AES_TEXT_OUT_0..3` (`0x30`-`0x3c`), all in memory byte
//!   order (Tables 19.4-2 to 19.4-4).
//! * `AES_MODE` (`0x40`): AES-128 or AES-256, encrypt (0, 2) or decrypt
//!   (4, 6), Table 19.3-2; the reserved values start nothing.
//! * `AES_TRIGGER` (`0x48`) runs the operation when `AES_DMA_ENABLE`
//!   (`0x90`) is 0; `AES_STATE` (`0x4c`) reads 0, idle.
//! * Stored and otherwise inert: `AES_ENDIAN` (`0x44`, in the header and
//!   absent from the TRM), `AES_IV_MEM` (`0x50`-`0x5f`) and the words after
//!   it, `AES_DMA_ENABLE`, `AES_BLOCK_MODE`, `AES_BLOCK_NUM`, `AES_INC_SEL`,
//!   `AES_AAD_BLOCK_NUM`, `AES_REMAINDER_BIT_NUM`, `AES_INT_ENA` and
//!   `AES_DATE` (`0xb4`); `AES_CONTINUE`, `AES_INT_CLR` and `AES_DMA_EXIT`
//!   are write-only and do nothing.
//!
//! **Timing**: a start finishes the block before the write returns, so the
//! idle/state register never shows the engine working.
//!
//! **Not modelled**: the S3's DMA-AES mode — the block cipher modes
//! (CBC/OFB/CTR/CFB), GDMA transfers and the completion interrupt that only
//! that mode raises. A trigger with `AES_DMA_ENABLE` set does nothing, and
//! `irq` stays low on both parts (the ESP32 block has no interrupt). Nor is
//! the Digital Signature block that borrows the engine on the S3.

use alloc::boxed::Box;
use alloc::sync::Arc;
use core::fmt;

use purecrypto::cipher::{Aes128, Aes192, Aes256, BlockCipher};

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
pub const CLASS_NAME: &str = "esp32.aes";

const STATE_VERSION: u32 = 1;

/// The register window.
pub const WINDOW_LEN: u64 = 0x1000;

/// Registers modelled: everything below `0x100`.
const WORDS: usize = 64;

/// ESP32: `AES_START_REG`.
pub const ESP32_START: u32 = 0x00;
/// ESP32: `AES_IDLE_REG`.
pub const ESP32_IDLE: u32 = 0x04;
/// ESP32: `AES_MODE_REG`.
pub const ESP32_MODE: u32 = 0x08;
/// ESP32: `AES_KEY_0_REG`.
pub const ESP32_KEY: u32 = 0x10;
/// ESP32: `AES_TEXT_0_REG`.
pub const ESP32_TEXT: u32 = 0x30;
/// ESP32: `AES_ENDIAN_REG`.
pub const ESP32_ENDIAN: u32 = 0x40;
const ESP32_ENDIAN_RESET: u32 = 0x3f;

/// ESP32-S3: `AES_KEY_0_REG`.
pub const S3_KEY: u32 = 0x00;
/// ESP32-S3: `AES_TEXT_IN_0_REG`.
pub const S3_TEXT_IN: u32 = 0x20;
/// ESP32-S3: `AES_TEXT_OUT_0_REG`.
pub const S3_TEXT_OUT: u32 = 0x30;
/// ESP32-S3: `AES_MODE_REG`.
pub const S3_MODE: u32 = 0x40;
const S3_ENDIAN: u32 = 0x44;
/// ESP32-S3: `AES_TRIGGER_REG`.
pub const S3_TRIGGER: u32 = 0x48;
/// ESP32-S3: `AES_STATE_REG`.
pub const S3_STATE: u32 = 0x4c;
/// ESP32-S3: `AES_DMA_ENABLE_REG`.
pub const S3_DMA_ENABLE: u32 = 0x90;
const S3_BLOCK_MODE: u32 = 0x94;
const S3_INC_SEL: u32 = 0x9c;
const S3_CONTINUE: u32 = 0xa8;
const S3_INT_CLR: u32 = 0xac;
const S3_INT_ENA: u32 = 0xb0;
const S3_DMA_EXIT: u32 = 0xb8;

/// A key schedule of any of the three sizes.
enum Cipher {
    A128(Aes128),
    A192(Aes192),
    A256(Aes256),
}

impl Cipher {
    /// The cipher for `mode` (bits 1:0 the size, bit 2 decryption) and
    /// `key`, if the mode is an operation on `chip`.
    fn new(chip: Chip, mode: u32, key: &[u8; 32]) -> Option<(Cipher, bool)> {
        let decrypt = mode & 4 != 0;
        let cipher = match (mode & 3, chip) {
            (0, _) => {
                let mut k = [0u8; 16];
                k.copy_from_slice(&key[..16]);
                Cipher::A128(Aes128::new(&k))
            }
            (1, Chip::Esp32) => {
                let mut k = [0u8; 24];
                k.copy_from_slice(&key[..24]);
                Cipher::A192(Aes192::new(&k))
            }
            (2, _) => Cipher::A256(Aes256::new(key)),
            _ => return None,
        };
        Some((cipher, decrypt))
    }

    fn run(&self, decrypt: bool, block: &mut [u8; 16]) {
        match (self, decrypt) {
            (Cipher::A128(c), false) => c.encrypt_block(block),
            (Cipher::A128(c), true) => c.decrypt_block(block),
            (Cipher::A192(c), false) => c.encrypt_block(block),
            (Cipher::A192(c), true) => c.decrypt_block(block),
            (Cipher::A256(c), false) => c.encrypt_block(block),
            (Cipher::A256(c), true) => c.decrypt_block(block),
        }
    }
}

/// Key words per mode: 4, 6 or 8 (by bits 1:0 of the mode).
const fn key_words(mode: u32) -> usize {
    match mode & 3 {
        0 => 4,
        1 => 6,
        _ => 8,
    }
}

/// Gather `n` registers into bytes under an ESP32 endianness pair (`order`
/// keeps register order, `lsb` takes a word's low byte first): FIPS byte
/// `4i + j` is byte `j` of word `i`.
fn gather(regs: &[u32], n: usize, order: bool, lsb: bool, out: &mut [u8]) {
    for i in 0..n {
        let r = regs[if order { i } else { n - 1 - i }];
        let b = if lsb {
            r.to_le_bytes()
        } else {
            r.to_be_bytes()
        };
        out[4 * i..4 * i + 4].copy_from_slice(&b);
    }
}

/// The inverse of [`gather`].
fn scatter(bytes: &[u8], n: usize, order: bool, lsb: bool, regs: &mut [u32]) {
    for i in 0..n {
        let b = [
            bytes[4 * i],
            bytes[4 * i + 1],
            bytes[4 * i + 2],
            bytes[4 * i + 3],
        ];
        regs[if order { i } else { n - 1 - i }] = if lsb {
            u32::from_le_bytes(b)
        } else {
            u32::from_be_bytes(b)
        };
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// The register file below `0x100`, by word.
    words: [u32; WORDS],
}

impl State {
    fn reset(chip: Chip) -> State {
        let mut words = [0; WORDS];
        if chip == Chip::Esp32 {
            words[(ESP32_ENDIAN / 4) as usize] = ESP32_ENDIAN_RESET;
        }
        State { words }
    }

    fn slice(&self, offset: u32, n: usize) -> &[u32] {
        let i = (offset / 4) as usize;
        &self.words[i..i + n]
    }

    /// ESP32: `AES_START` (§14.3.4).
    fn esp32_start(&mut self) {
        let mode = self.words[(ESP32_MODE / 4) as usize] & 7;
        let e = self.words[(ESP32_ENDIAN / 4) as usize];
        let nk = key_words(mode);
        let mut key = [0u8; 32];
        gather(
            self.slice(ESP32_KEY, 8),
            nk,
            e & 2 != 0,
            e & 1 != 0,
            &mut key,
        );
        let Some((cipher, decrypt)) = Cipher::new(Chip::Esp32, mode, &key) else {
            return;
        };
        let mut block = [0u8; 16];
        gather(
            self.slice(ESP32_TEXT, 4),
            4,
            e & 8 != 0,
            e & 4 != 0,
            &mut block,
        );
        cipher.run(decrypt, &mut block);
        let t = (ESP32_TEXT / 4) as usize;
        scatter(
            &block,
            4,
            e & 0x20 != 0,
            e & 0x10 != 0,
            &mut self.words[t..t + 4],
        );
    }

    /// S3: `AES_TRIGGER` in Typical mode (§19.4.2).
    fn s3_trigger(&mut self) {
        if self.words[(S3_DMA_ENABLE / 4) as usize] & 1 != 0 {
            // DMA-AES: not modelled.
            return;
        }
        let mode = self.words[(S3_MODE / 4) as usize] & 7;
        let mut key = [0u8; 32];
        gather(self.slice(S3_KEY, 8), 8, true, true, &mut key);
        let Some((cipher, decrypt)) = Cipher::new(Chip::Esp32S3, mode, &key) else {
            return;
        };
        let mut block = [0u8; 16];
        gather(self.slice(S3_TEXT_IN, 4), 4, true, true, &mut block);
        cipher.run(decrypt, &mut block);
        let t = (S3_TEXT_OUT / 4) as usize;
        scatter(&block, 4, true, true, &mut self.words[t..t + 4]);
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
    /// Drive `irq`. Only DMA-AES (not modelled) interrupts, so it is low.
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
        match (self.chip, offset) {
            (Chip::Esp32, ESP32_START) => 0,
            (Chip::Esp32, ESP32_IDLE) => 1,
            (Chip::Esp32, 0x44..) => 0,
            (Chip::Esp32S3, S3_TRIGGER | S3_STATE | S3_CONTINUE | S3_INT_CLR | S3_DMA_EXIT) => 0,
            _ => s.words[i],
        }
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        let i = (offset / 4) as usize;
        if i >= WORDS {
            return;
        }
        let go = value & mask & 1 != 0;
        let mut s = self.state.lock();
        let field = match (self.chip, offset) {
            (Chip::Esp32, ESP32_START) => {
                if go {
                    s.esp32_start();
                }
                return;
            }
            (Chip::Esp32, ESP32_MODE) => 0x7,
            (Chip::Esp32, ESP32_ENDIAN) => 0x3f,
            (Chip::Esp32, ESP32_KEY..=0x3c) => !0,
            (Chip::Esp32, _) => return,
            (Chip::Esp32S3, S3_TRIGGER) => {
                if go {
                    s.s3_trigger();
                }
                return;
            }
            (
                Chip::Esp32S3,
                S3_TEXT_OUT..=0x3c | S3_STATE | S3_CONTINUE | S3_INT_CLR | S3_DMA_EXIT,
            ) => {
                return;
            }
            (Chip::Esp32S3, S3_MODE | S3_BLOCK_MODE) => 0x7,
            (Chip::Esp32S3, S3_ENDIAN) => 0x3f,
            (Chip::Esp32S3, S3_DMA_ENABLE | S3_INC_SEL | S3_INT_ENA) => 0x1,
            (Chip::Esp32S3, _) => !0,
        };
        s.words[i] = merge(s.words[i], value, mask) & field;
    }
}

/// The AES accelerator.
pub struct Aes {
    regs: Arc<Regs>,
    region: RegionRef,
}

impl fmt::Debug for Aes {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Aes")
            .field("chip", &self.regs.chip)
            .finish_non_exhaustive()
    }
}

impl Aes {
    /// The accelerator of `chip`, out of reset.
    #[must_use]
    pub fn for_chip(chip: Chip) -> Aes {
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
        Aes { regs, region }
    }

    /// Build one from properties: `chip` (`"esp32"`, the default, or
    /// `"esp32s3"`).
    ///
    /// # Errors
    ///
    /// If `chip` names neither part, or another property was given.
    pub fn new(props: &Props) -> Result<Aes> {
        let mut r = props.reader();
        let chip = Chip::from_reader(&mut r)?;
        r.finish()?;
        Ok(Aes::for_chip(chip))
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

/// The `esp32.aes` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32/ESP32-S3 AES accelerator: one AES-128/192/256 block per start, CPU-driven",
    properties: &[PropertySpec {
        name: "chip",
        kind: ValueKind::Str,
        required: false,
        summary: "the part's register layout: \"esp32\" (default) or \"esp32s3\"",
    }],
    construct: |props| Ok(Box::new(Aes::new(props)?)),
};

impl Device for Aes {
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
        *self.regs.state.lock() = s;
        self.regs.irq.forget();
        self.regs.refresh();
        Ok(())
    }
}

impl Instance for Aes {}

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
    use crate::dev::esp32::testutil::snapshot_round_trip;
    use alloc::vec::Vec;

    fn hex(s: &str) -> Vec<u8> {
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
            .collect()
    }

    /// FIPS 197 Appendix C: the plaintext, and (key, ciphertext) per size.
    const PLAIN: &str = "00112233445566778899aabbccddeeff";
    const C1: (&str, &str) = (
        "000102030405060708090a0b0c0d0e0f",
        "69c4e0d86a7b0430d8cdb78070b4c55a",
    );
    const C2: (&str, &str) = (
        "000102030405060708090a0b0c0d0e0f1011121314151617",
        "dda97ca4864cdfe06eaf70a0ec0d7191",
    );
    const C3: (&str, &str) = (
        "000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f",
        "8ea2b7ca516745bfeafc49904b496089",
    );

    fn le_words(bytes: &[u8]) -> Vec<u32> {
        bytes
            .chunks(4)
            .map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]]))
            .collect()
    }

    fn esp32_run(aes: &Aes, mode: u32, key: &[u32], text: &[u32]) -> [u32; 4] {
        aes.regs.write(ESP32_MODE, mode, !0);
        for (i, k) in key.iter().enumerate() {
            aes.regs.write(ESP32_KEY + 4 * i as u32, *k, !0);
        }
        for (i, t) in text.iter().enumerate() {
            aes.regs.write(ESP32_TEXT + 4 * i as u32, *t, !0);
        }
        aes.regs.write(ESP32_START, 1, !0);
        assert_eq!(aes.peek(ESP32_IDLE), 1);
        core::array::from_fn(|i| aes.peek(ESP32_TEXT + 4 * i as u32))
    }

    #[test]
    fn esp32_matches_fips_197_in_memory_order() {
        let aes = Aes::for_chip(Chip::Esp32);
        assert_eq!(aes.peek(ESP32_ENDIAN), 0x3f);
        for (size, (key, ct)) in [C1, C2, C3].into_iter().enumerate() {
            let size = size as u32;
            let k = le_words(&hex(key));
            let out = esp32_run(&aes, size, &k, &le_words(&hex(PLAIN)));
            assert_eq!(out.to_vec(), le_words(&hex(ct)), "encrypt, mode {size}");
            let back = esp32_run(&aes, size | 4, &k, &out);
            assert_eq!(back.to_vec(), le_words(&hex(PLAIN)), "decrypt, mode {size}");
        }
    }

    #[test]
    fn esp32_endianness_zero_reverses_words_and_bytes() {
        let aes = Aes::for_chip(Chip::Esp32);
        aes.regs.write(ESP32_ENDIAN, 0, !0);
        // With every endianness bit clear, register n-1-i holds word i,
        // most significant byte first (Tables 14.3-2 and 14.3-5).
        let be_rev = |bytes: &[u8]| -> Vec<u32> {
            let mut w: Vec<u32> = bytes
                .chunks(4)
                .map(|c| u32::from_be_bytes([c[0], c[1], c[2], c[3]]))
                .collect();
            w.reverse();
            w
        };
        let out = esp32_run(&aes, 2, &be_rev(&hex(C3.0)), &be_rev(&hex(PLAIN)));
        assert_eq!(out.to_vec(), be_rev(&hex(C3.1)));
        // Mixed: input text in memory order (bits 3:2 set), output reversed.
        aes.regs.write(ESP32_ENDIAN, 0x0f, !0);
        let out = esp32_run(&aes, 0, &le_words(&hex(C1.0)), &le_words(&hex(PLAIN)));
        assert_eq!(out.to_vec(), be_rev(&hex(C1.1)));
    }

    #[test]
    fn esp32_reserved_modes_change_nothing() {
        let aes = Aes::for_chip(Chip::Esp32);
        let out = esp32_run(&aes, 3, &[1; 8], &[5, 6, 7, 8]);
        assert_eq!(out, [5, 6, 7, 8]);
    }

    #[test]
    fn s3_typical_mode_matches_fips_197() {
        let aes = Aes::for_chip(Chip::Esp32S3);
        for (mode, (key, ct)) in [(0, C1), (2, C3)] {
            for (i, k) in le_words(&hex(key)).iter().enumerate() {
                aes.regs.write(S3_KEY + 4 * i as u32, *k, !0);
            }
            for (i, t) in le_words(&hex(PLAIN)).iter().enumerate() {
                aes.regs.write(S3_TEXT_IN + 4 * i as u32, *t, !0);
            }
            aes.regs.write(S3_MODE, mode, !0);
            aes.regs.write(S3_TRIGGER, 1, !0);
            assert_eq!(aes.peek(S3_STATE), 0);
            let out: Vec<u32> = (0..4).map(|i| aes.peek(S3_TEXT_OUT + 4 * i)).collect();
            assert_eq!(out, le_words(&hex(ct)));
            // Decrypt: feed the result back in.
            for (i, t) in out.iter().enumerate() {
                aes.regs.write(S3_TEXT_IN + 4 * i as u32, *t, !0);
            }
            aes.regs.write(S3_MODE, mode | 4, !0);
            aes.regs.write(S3_TRIGGER, 1, !0);
            let back: Vec<u32> = (0..4).map(|i| aes.peek(S3_TEXT_OUT + 4 * i)).collect();
            assert_eq!(back, le_words(&hex(PLAIN)));
        }
    }

    #[test]
    fn s3_dma_mode_and_reserved_sizes_start_nothing() {
        let aes = Aes::for_chip(Chip::Esp32S3);
        aes.regs.write(S3_TEXT_IN, 0x1234, !0);
        aes.regs.write(S3_MODE, 1, !0);
        aes.regs.write(S3_TRIGGER, 1, !0);
        assert_eq!(aes.peek(S3_TEXT_OUT), 0, "AES-192 is reserved on the S3");
        aes.regs.write(S3_MODE, 0, !0);
        aes.regs.write(S3_DMA_ENABLE, 1, !0);
        aes.regs.write(S3_TRIGGER, 1, !0);
        assert_eq!(aes.peek(S3_TEXT_OUT), 0, "DMA-AES is not modelled");
        aes.regs.write(S3_TEXT_OUT, 9, !0);
        assert_eq!(aes.peek(S3_TEXT_OUT), 0, "TEXT_OUT is read-only");
        aes.regs.write(0x50, 0xfeed, !0);
        assert_eq!(aes.peek(0x50), 0xfeed, "IV_MEM is stored");
    }

    #[test]
    fn a_snapshot_round_trips() {
        for chip in [Chip::Esp32, Chip::Esp32S3] {
            let aes = Aes::for_chip(chip);
            for i in 0..16 {
                aes.regs.write(4 * i, i * 0x0101_0101, !0);
            }
            aes.regs.write(0x48, 1, !0);
            aes.regs.write(0, 1, !0);
            let restored = Aes::for_chip(chip);
            snapshot_round_trip(&aes, &restored, CLASS_NAME, STATE_VERSION);
            let want = aes.regs.state.lock().clone();
            assert_eq!(*restored.regs.state.lock(), want);
        }
    }
}
