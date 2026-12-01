//! The RP2350 SHA-256 accelerator (`SHA256`, datasheet §12.13).
//!
//! A real SHA-256 compression function (FIPS 180-4 §6.2.2) behind three kinds
//! of register:
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `CSR` | `START` (bit 0, self-clearing), `WDATA_RDY` (1, RO), `SUM_VLD` (2, RO), `ERR_WDATA_NOT_RDY` (4, WC), `DMA_SIZE` (9:8), `BSWAP` (12). Resets to `0x1206` |
//! | `0x04` | `WDATA` | message data: word, halfword or byte writes. Reads zero |
//! | `0x08`… | `SUM0`…`SUM7` | the eight working hash words, `H0` first |
//!
//! The block does **not** pad. Software writes whole 512-bit blocks, having
//! appended the `0x80`, the zeros and the 64-bit length itself (§12.13.1), as
//! pico-sdk's `pico_sha256` does. `START` loads the initial hash value
//! (FIPS 180-4 §5.3.3) and clears the block counters; every sixteenth word
//! written runs one compression and updates `SUM0-7`.
//!
//! # Data assembly (§12.13.3)
//!
//! `WDATA` is the one register here where a narrow write is *not* a
//! replicated whole-register write. The bus interface accumulates byte and
//! halfword writes in a 32-bit shift register, little-endian — the first byte
//! written is the least significant — and passes the word on when it has 32
//! bits. So four byte writes, two halfword writes and one word write of the
//! same buffer give the same message word. Mixing sizes so that a write takes
//! the level past 32 bits drops the oldest data, silently, as on hardware.
//!
//! `BSWAP` (set out of reset) byte-swaps each assembled word on its way to
//! the message schedule: SHA-256 wants the first byte of a buffer in the
//! *most* significant position, and a little-endian bus put it in the least.
//! Clear it to feed big-endian message words directly. `SUM0-7` are never
//! swapped; `sha256_get_result` swaps them in software.
//!
//! # Timing
//!
//! The hardware takes 57 cycles to digest a block, with `WDATA_RDY` low. Here
//! a block is digested inside the write that completes it, so:
//!
//! * `WDATA_RDY` always reads 1, and `ERR_WDATA_NOT_RDY` is never raised;
//! * `SUM_VLD` is low exactly while a block is partly written, and high
//!   again from the write of its sixteenth word.
//!
//! Every polling loop in `hardware_sha256` accepts that. The boot ROM does
//! not poll at all, and reads `SUM0` in the middle of a block ("contents are
//! undefined when `SUM_VLD` is 0"): it gets the hash as of the last completed
//! block.
//!
//! # The `RESETS` line
//!
//! `reset` is the input for `RESETS.RESET.SHA256` (bit 17;
//! [`resetin`]), which the boot ROM pulses before it hashes
//! anything. Its rising edge puts `CSR` back to its reset value and clears
//! the working hash, the block being assembled and the narrow-write shift
//! register, so `SUM0-7` read zero until the next `START`; a held block
//! reads zero and drops writes.
//!
//! # Not modelled
//!
//! * **The DREQ.** `DMA_SIZE` is storage. A DMA channel paced by
//!   `DREQ_SHA256` (which is how `pico_sha256` runs with `use_dma`) needs the
//!   DMA model to treat that request as always asserted — which is true of
//!   this block, since it is always ready.
//! * Access control: the block answers every requester.
//!
//! Through the XOR/SET/CLR aliases `CSR` behaves as the SDK uses it:
//! `hw_set_bits(START)` starts, `hw_write_masked` changes `DMA_SIZE`,
//! `hw_set_bits`/`hw_clear_bits` change `BSWAP`. A write to `WDATA` through
//! an alias is a plain data write.
//!
//! Sources: the RP2350 datasheet §12.13; NIST FIPS 180-4 for the algorithm
//! and its constants; pico-sdk `hardware/regs/sha256.h`, `hardware_sha256`
//! and `pico_sha256` (BSD-3-Clause) for the masks and for how firmware
//! drives the block. None of its code is reproduced.

use alloc::boxed::Box;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::Props;
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::WireId;
use crate::dev::rp2::alias::{AliasOp, BLOCK_BYTES};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::machine::Instance;
use crate::machine::validate::ClassSchema;

const CLASS_NAME: &str = "rp.sha256";
/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
const STATE_VERSION: u32 = 2;

const CSR: u64 = 0x00;
const WDATA: u64 = 0x04;
const SUM0: u64 = 0x08;
const SUM7: u64 = 0x24;

const CSR_START: u32 = 1 << 0;
const CSR_WDATA_RDY: u32 = 1 << 1;
const CSR_SUM_VLD: u32 = 1 << 2;
const CSR_DMA_SIZE: u32 = 0b11 << 8;
const CSR_BSWAP: u32 = 1 << 12;
/// The read/write configuration fields.
const CSR_CONFIG: u32 = CSR_DMA_SIZE | CSR_BSWAP;
/// `CSR` configuration out of reset: `BSWAP` set, `DMA_SIZE` = 2 (32-bit).
const CSR_CONFIG_RESET: u32 = CSR_BSWAP | (2 << 8);

/// The initial hash value (FIPS 180-4 §5.3.3): the fractional parts of the
/// square roots of the first eight primes.
const H0: [u32; 8] = [
    0x6a09_e667,
    0xbb67_ae85,
    0x3c6e_f372,
    0xa54f_f53a,
    0x510e_527f,
    0x9b05_688c,
    0x1f83_d9ab,
    0x5be0_cd19,
];

/// The round constants (FIPS 180-4 §4.2.2): the fractional parts of the cube
/// roots of the first sixty-four primes.
const K: [u32; 64] = [
    0x428a_2f98,
    0x7137_4491,
    0xb5c0_fbcf,
    0xe9b5_dba5,
    0x3956_c25b,
    0x59f1_11f1,
    0x923f_82a4,
    0xab1c_5ed5,
    0xd807_aa98,
    0x1283_5b01,
    0x2431_85be,
    0x550c_7dc3,
    0x72be_5d74,
    0x80de_b1fe,
    0x9bdc_06a7,
    0xc19b_f174,
    0xe49b_69c1,
    0xefbe_4786,
    0x0fc1_9dc6,
    0x240c_a1cc,
    0x2de9_2c6f,
    0x4a74_84aa,
    0x5cb0_a9dc,
    0x76f9_88da,
    0x983e_5152,
    0xa831_c66d,
    0xb003_27c8,
    0xbf59_7fc7,
    0xc6e0_0bf3,
    0xd5a7_9147,
    0x06ca_6351,
    0x1429_2967,
    0x27b7_0a85,
    0x2e1b_2138,
    0x4d2c_6dfc,
    0x5338_0d13,
    0x650a_7354,
    0x766a_0abb,
    0x81c2_c92e,
    0x9272_2c85,
    0xa2bf_e8a1,
    0xa81a_664b,
    0xc24b_8b70,
    0xc76c_51a3,
    0xd192_e819,
    0xd699_0624,
    0xf40e_3585,
    0x106a_a070,
    0x19a4_c116,
    0x1e37_6c08,
    0x2748_774c,
    0x34b0_bcb5,
    0x391c_0cb3,
    0x4ed8_aa4a,
    0x5b9c_ca4f,
    0x682e_6ff3,
    0x748f_82ee,
    0x78a5_636f,
    0x84c8_7814,
    0x8cc7_0208,
    0x90be_fffa,
    0xa450_6ceb,
    0xbef9_a3f7,
    0xc671_78f2,
];

/// One application of the SHA-256 compression function (FIPS 180-4 §6.2.2)
/// to the sixteen big-endian message words of `block`.
fn compress(h: &mut [u32; 8], block: &[u32; 16]) {
    let mut w = [0u32; 64];
    w[..16].copy_from_slice(block);
    for t in 16..64 {
        let s0 = w[t - 15].rotate_right(7) ^ w[t - 15].rotate_right(18) ^ (w[t - 15] >> 3);
        let s1 = w[t - 2].rotate_right(17) ^ w[t - 2].rotate_right(19) ^ (w[t - 2] >> 10);
        // Addition modulo 2^32 is the algorithm, not an accident.
        w[t] = w[t - 16]
            .wrapping_add(s0)
            .wrapping_add(w[t - 7])
            .wrapping_add(s1);
    }
    let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut hh] = *h;
    for t in 0..64 {
        let big_s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
        let ch = (e & f) ^ (!e & g);
        let t1 = hh
            .wrapping_add(big_s1)
            .wrapping_add(ch)
            .wrapping_add(K[t])
            .wrapping_add(w[t]);
        let big_s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
        let maj = (a & b) ^ (a & c) ^ (b & c);
        let t2 = big_s0.wrapping_add(maj);
        hh = g;
        g = f;
        f = e;
        e = d.wrapping_add(t1);
        d = c;
        c = b;
        b = a;
        a = t1.wrapping_add(t2);
    }
    for (word, add) in h.iter_mut().zip([a, b, c, d, e, f, g, hh]) {
        *word = word.wrapping_add(add);
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    /// `CSR`'s read/write fields: `BSWAP` and `DMA_SIZE`.
    config: u32,
    /// The working hash, which is what `SUM0-7` read.
    h: [u32; 8],
    /// The message words of the block being written.
    block: [u32; 16],
    /// How many of them have arrived: 0..16.
    words: u8,
    /// The bus interface's shift register for narrow writes.
    shift: u32,
    /// How many bytes it holds: 0..4.
    level: u8,
}

impl State {
    const POWER_ON: State = State {
        config: CSR_CONFIG_RESET,
        // SUM0-7 reset to zero; START is what loads the initial value.
        h: [0; 8],
        block: [0; 16],
        words: 0,
        shift: 0,
        level: 0,
    };

    fn start(&mut self) {
        self.h = H0;
        self.block = [0; 16];
        self.words = 0;
        self.shift = 0;
        self.level = 0;
    }

    fn csr(&self) -> u32 {
        let mut csr = self.config | CSR_WDATA_RDY;
        if self.words == 0 && self.level == 0 {
            csr |= CSR_SUM_VLD;
        }
        csr
    }

    /// A write of `src` (1, 2 or 4 bytes) to `WDATA`.
    fn push(&mut self, src: &[u8]) {
        for &byte in src {
            // Little-endian assembly: each byte enters at the top and the
            // first one written ends up least significant.
            self.shift = (self.shift >> 8) | (u32::from(byte) << 24);
        }
        self.level += src.len() as u8;
        if self.level < 4 {
            return;
        }
        // At or past 32 bits: what is in the register is the word, and
        // anything a mixed-size write pushed out of it is gone (§12.13.3).
        self.level = 0;
        let word = if self.config & CSR_BSWAP != 0 {
            self.shift.swap_bytes()
        } else {
            self.shift
        };
        self.block[usize::from(self.words)] = word;
        self.words += 1;
        if self.words == 16 {
            compress(&mut self.h, &self.block);
            self.words = 0;
        }
    }
}

#[derive(Debug)]
struct Registers {
    state: Mutex<State>,
    /// The `RESETS` line.
    reset: ResetInput,
}

impl Resettable for Registers {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn line_reset(&self) {
        *self.state.lock() = State::POWER_ON;
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        // No read here has a side effect, so a debug read needs no care.
        let lane = (offset & 3) as usize;
        if lane + dst.len() > 4 {
            return Err(BusError::BadAccess);
        }
        if self.reset.held() {
            // Held in reset: every register reads zero (`resetin`).
            dst.fill(0);
            return Ok(());
        }
        let (reg, _) = AliasOp::split(offset & !3);
        let state = self.state.lock();
        let value = match reg {
            CSR => state.csr(),
            SUM0..=SUM7 => state.h[((reg - SUM0) / 4) as usize],
            // WDATA is write-only; the rest of the block is empty.
            _ => 0,
        };
        dst.copy_from_slice(&value.to_le_bytes()[lane..lane + dst.len()]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !matches!(src.len(), 1 | 2 | 4) || (offset & 3) as usize + src.len() > 4 {
            return Err(BusError::BadAccess);
        }
        if self.reset.held() {
            // Held in reset: the write is dropped.
            return Ok(());
        }
        if attrs.debug {
            // A debug write here would start a hash or feed one; neither can
            // be made harmless, so it is refused rather than guessed at.
            return Err(BusError::BadAccess);
        }
        let (reg, op) = AliasOp::split(offset & !3);
        let mut state = self.state.lock();
        match reg {
            CSR => {
                // Everything but WDATA follows the ordinary rule (§2.1.5): a
                // narrow write is replicated across the data bus.
                let wdata = match *src {
                    [a] => u32::from_le_bytes([a, a, a, a]),
                    [a, b] => u32::from_le_bytes([a, b, a, b]),
                    [a, b, c, d] => u32::from_le_bytes([a, b, c, d]),
                    _ => return Err(BusError::BadAccess),
                };
                state.config = op.apply(state.config, wdata) & CSR_CONFIG;
                // START always reads 0, so the strobe is what the alias
                // leaves of it. ERR_WDATA_NOT_RDY is never set: nothing to
                // clear.
                if op.apply(0, wdata) & CSR_START != 0 {
                    state.start();
                }
            }
            WDATA => state.push(src),
            _ => {}
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

/// The RP2350 SHA-256 accelerator.
#[derive(Debug)]
pub struct Sha256 {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Sha256 {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property was given: this class takes none.
    pub fn new(props: &Props) -> Result<Sha256> {
        props.reader().finish()?;
        Ok(Sha256::default())
    }
}

#[cfg(test)]
impl Sha256 {
    /// The register block, for a sibling's test that drives both devices.
    pub(crate) fn ops(&self) -> Arc<dyn MemOps> {
        Arc::clone(&self.regs) as Arc<dyn MemOps>
    }
}

impl Default for Sha256 {
    fn default() -> Sha256 {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::POWER_ON),
            reset: ResetInput::new(),
        });
        let region = Arc::new(Region::io(
            "sha256",
            BLOCK_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Sha256 { regs, region }
    }
}

impl Device for Sha256 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::POWER_ON;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.regs.reset.save(w)?;
        let state = *self.regs.state.lock();
        w.write_u32(state.config)?;
        for word in state.h.iter().chain(&state.block) {
            w.write_u32(*word)?;
        }
        w.write_u8(state.words)?;
        w.write_u32(state.shift)?;
        w.write_u8(state.level)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.regs.reset.load(r)?;
        let mut state = State::POWER_ON;
        state.config = r.read_u32()? & CSR_CONFIG;
        for word in state.h.iter_mut().chain(&mut state.block) {
            *word = r.read_u32()?;
        }
        state.words = r.read_u8()?;
        state.shift = r.read_u32()?;
        state.level = r.read_u8()?;
        if state.words >= 16 || state.level >= 4 {
            return Err(Error::State(alloc::format!(
                "SHA-256 snapshot is {} word(s) and {} byte(s) into a block",
                state.words,
                state.level
            )));
        }
        *self.regs.state.lock() = state;
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        resetin::sink(&self.regs, port, sources)
    }
}

impl Instance for Sha256 {}

/// The `rp.sha256` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 SHA-256 accelerator: a real compression function over software-padded \
              blocks, digested inside the write that completes each one",
    properties: &[],
    construct: |props| Ok(Box::new(Sha256::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Sha256::new(props)?)))
}

/// What the validator should know about `rp.sha256`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![resetin::port(
        ClassSchema::new(CLASS_NAME).region("").region("regs"),
    )]
}

#[cfg(test)]
mod tests {
    use super::*;

    const XOR: u64 = 0x1000;
    const SET: u64 = 0x2000;
    const CLR: u64 = 0x3000;

    /// FIPS 180-4 / NIST example digests.
    const ABC: [u32; 8] = [
        0xba78_16bf,
        0x8f01_cfea,
        0x4141_40de,
        0x5dae_2223,
        0xb003_61a3,
        0x9617_7a9c,
        0xb410_ff61,
        0xf200_15ad,
    ];
    const TWO_BLOCK_MESSAGE: &[u8] = b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
    const TWO_BLOCK: [u32; 8] = [
        0x248d_6a61,
        0xd206_38b8,
        0xe5c0_2693,
        0x0c3e_6039,
        0xa33c_e459,
        0x64ff_2167,
        0xf6ec_edd4,
        0x19db_06c1,
    ];

    fn read(dev: &Sha256, offset: u64) -> u32 {
        let mut w = [0u8; 4];
        dev.regs.read(offset, &mut w, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(w)
    }

    fn write(dev: &Sha256, offset: u64, value: u32) {
        dev.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn sums(dev: &Sha256) -> [u32; 8] {
        core::array::from_fn(|i| read(dev, SUM0 + 4 * i as u64))
    }

    /// What `pico_sha256_finish` appends: 0x80, zeros, the bit length
    /// big-endian, to a whole number of 64-byte blocks.
    fn padded(message: &[u8]) -> Vec<u8> {
        let mut out = message.to_vec();
        out.push(0x80);
        while out.len() % 64 != 56 {
            out.push(0);
        }
        out.extend_from_slice(&(message.len() as u64 * 8).to_be_bytes());
        out
    }

    /// Feed `message` the way `pico_sha256` does without DMA: start, then
    /// word writes of the buffer as the little-endian CPU loads it.
    fn digest_le_words(dev: &Sha256, message: &[u8]) -> [u32; 8] {
        // sha256_set_bswap(true); sha256_start();
        write(dev, SET + CSR, CSR_BSWAP);
        write(dev, SET + CSR, CSR_START);
        for chunk in padded(message).chunks(4) {
            assert_ne!(read(dev, CSR) & CSR_WDATA_RDY, 0);
            write(dev, WDATA, u32::from_le_bytes(chunk.try_into().unwrap()));
        }
        assert_ne!(read(dev, CSR) & CSR_SUM_VLD, 0);
        sums(dev)
    }

    #[test]
    fn reset_values() {
        let dev = Sha256::default();
        assert_eq!(read(&dev, CSR), 0x1206);
        assert_eq!(read(&dev, WDATA), 0);
        assert_eq!(sums(&dev), [0; 8]);
    }

    #[test]
    fn start_loads_the_initial_hash_value() {
        let dev = Sha256::default();
        // The boot ROM's write: BSWAP | DMA_SIZE=2 | SUM_VLD | WDATA_RDY | START.
        write(&dev, CSR, 0x1207);
        assert_eq!(read(&dev, CSR), 0x1206);
        assert_eq!(sums(&dev), H0);
        // A CLR-alias write of START is not a start.
        write(&dev, WDATA, 0);
        write(&dev, CLR + CSR, CSR_START);
        assert_eq!(read(&dev, CSR) & CSR_SUM_VLD, 0);
    }

    #[test]
    fn fips_vectors_with_bswap() {
        let dev = Sha256::default();
        assert_eq!(digest_le_words(&dev, b"abc"), ABC);
        assert_eq!(digest_le_words(&dev, TWO_BLOCK_MESSAGE), TWO_BLOCK);
        // And again: START really does start over.
        assert_eq!(digest_le_words(&dev, b"abc"), ABC);
    }

    #[test]
    fn fips_vectors_without_bswap() {
        let dev = Sha256::default();
        for (message, expect) in [(&b"abc"[..], ABC), (TWO_BLOCK_MESSAGE, TWO_BLOCK)] {
            // sha256_set_bswap(false): preformatted big-endian message words.
            write(&dev, CLR + CSR, CSR_BSWAP);
            write(&dev, SET + CSR, CSR_START);
            assert_eq!(read(&dev, CSR), 0x0206);
            for chunk in padded(message).chunks(4) {
                write(&dev, WDATA, u32::from_be_bytes(chunk.try_into().unwrap()));
            }
            assert_eq!(sums(&dev), expect);
        }
    }

    #[test]
    fn byte_and_halfword_writes_assemble_little_endian() {
        let dev = Sha256::default();
        let data = padded(TWO_BLOCK_MESSAGE);
        for size in [1usize, 2] {
            // sha256_set_dma_size(size): hw_write_masked through the XOR alias.
            let want = (size as u32 - 1) << 8;
            write(&dev, XOR + CSR, (read(&dev, CSR) ^ want) & CSR_DMA_SIZE);
            assert_eq!(read(&dev, CSR) & CSR_DMA_SIZE, want);
            write(&dev, SET + CSR, CSR_START);
            for chunk in data.chunks(size) {
                dev.regs.write(WDATA, chunk, MemAttrs::DEFAULT).unwrap();
            }
            assert_eq!(sums(&dev), TWO_BLOCK, "{size}-byte writes");
            assert_ne!(read(&dev, CSR) & CSR_SUM_VLD, 0);
        }
    }

    #[test]
    fn sum_vld_is_low_while_a_block_is_partly_written() {
        let dev = Sha256::default();
        write(&dev, CSR, 0x1207);
        assert_ne!(read(&dev, CSR) & CSR_SUM_VLD, 0);
        dev.regs.write(WDATA, &[0x61], MemAttrs::DEFAULT).unwrap();
        assert_eq!(read(&dev, CSR) & CSR_SUM_VLD, 0);
        for _ in 0..3 {
            dev.regs.write(WDATA, &[0], MemAttrs::DEFAULT).unwrap();
        }
        for _ in 0..14 {
            write(&dev, WDATA, 0);
            assert_eq!(read(&dev, CSR) & CSR_SUM_VLD, 0);
            // Mid-block, SUM still shows the last completed state.
            assert_eq!(sums(&dev), H0);
        }
        write(&dev, WDATA, 0);
        assert_eq!(read(&dev, CSR), 0x1206);
        assert_ne!(sums(&dev), H0);
    }

    #[test]
    fn a_debug_access_changes_nothing() {
        let dev = Sha256::default();
        write(&dev, CSR, 0x1207);
        let mut w = [0u8; 4];
        dev.regs.read(SUM0, &mut w, MemAttrs::DEBUG).unwrap();
        assert_eq!(u32::from_le_bytes(w), H0[0]);
        assert_eq!(
            dev.regs.write(WDATA, &[0; 4], MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        assert_ne!(read(&dev, CSR) & CSR_SUM_VLD, 0);
    }

    #[test]
    fn a_snapshot_taken_mid_block_round_trips_and_finishes_the_same_hash() {
        let saved = Sha256::default();
        let data = padded(TWO_BLOCK_MESSAGE);
        write(&saved, CLR + CSR, CSR_DMA_SIZE);
        write(&saved, SET + CSR, CSR_START);
        // 64 + 9 bytes: one block digested, two words and a byte pending.
        for byte in &data[..73] {
            saved.regs.write(WDATA, &[*byte], MemAttrs::DEFAULT).unwrap();
        }
        let restored = Sha256::default();
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_ne!(before, State::POWER_ON);
        for byte in &data[73..] {
            restored
                .regs
                .write(WDATA, &[*byte], MemAttrs::DEFAULT)
                .unwrap();
        }
        assert_eq!(sums(&restored), TWO_BLOCK);
        Device::reset(&saved, ResetKind::Cold);
        assert_eq!(*saved.regs.state.lock(), State::POWER_ON);
    }


    #[test]
    fn the_resets_line_clears_the_hash_and_holds_the_block_deaf() {
        use crate::dev::rp2::resetin::testkit as line;

        let dev = Sha256::default();
        let pin = line::released(&dev);
        assert_eq!(digest_le_words(&dev, b"abc"), ABC);
        write(&dev, CLR + CSR, CSR_BSWAP);
        // Half a word of the next message in the shift register.
        dev.regs.write(WDATA, &[1, 2], MemAttrs::DEFAULT).unwrap();

        // What the boot ROM does first: SET then CLR of RESETS.RESET.SHA256.
        line::set(&pin, true);
        assert_eq!(read(&dev, CSR), 0, "a held block reads zero");
        assert_eq!(sums(&dev), [0; 8]);
        write(&dev, SET + CSR, CSR_START);
        write(&dev, WDATA, 0x6162_6380);
        // A debug write is refused by a live block; a held one drops it too.
        assert!(dev.regs.write(WDATA, &[0; 4], MemAttrs::DEBUG).is_ok());

        line::set(&pin, false);
        assert_eq!(read(&dev, CSR), 0x1206);
        assert_eq!(sums(&dev), [0; 8], "SUM resets to zero, not to H0");
        // And it hashes again, from a clean shift register.
        assert_eq!(digest_le_words(&dev, TWO_BLOCK_MESSAGE), TWO_BLOCK);
    }
}
