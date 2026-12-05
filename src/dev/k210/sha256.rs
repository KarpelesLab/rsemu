//! The K210 SHA-256 accelerator (`k210.sha256`, `SHA256_BASE_ADDR`
//! 0x502C0000).
//!
//! A real SHA-256 compression function (FIPS 180-4 §6.2.2, from
//! `digest`) behind the register block the SDK's
//! `sha256.h` describes as `sha256_t`:
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00`–`0x1c` | `sha_result[0..8]` | the working hash, **last word first** and byte-swapped (below) |
//! | `0x20` | `sha_data_in1` | message data, one 32-bit word per write. Reads zero |
//! | `0x28` | `sha_num_reg` | `sha_data_cnt` (15:0): how many 512-bit blocks the message has; `sha_data_num` (31:16, RO): how many have been digested |
//! | `0x2c` | `sha_function_reg_0` | `sha_en` (0): write 1 to start, reads 1 when done; `sha_overflow` (8, RO); `sha_endian` (16) |
//! | `0x34` | `sha_function_reg_1` | `dma_en` (0); `fifo_in_full` (8, RO) |
//!
//! # The block does not pad
//!
//! `sha256_init(context, input_len)` writes `sha_data_cnt` as
//! `(input_len + 64 + 8) / 64` — the number of blocks the message has once
//! padded — and `sha256_final` appends the `0x80`, the zeros and the 64-bit
//! bit length in software, then feeds them through `sha_data_in1` like any
//! other data. So the hardware is told only how many blocks to expect; it
//! digests every sixteenth word written and raises `sha_en` (read as the
//! done flag) when `sha_data_num` reaches `sha_data_cnt`. That is exactly
//! what is modelled.
//!
//! # Byte order
//!
//! * **Input.** `sha256_update` writes the buffer as the little-endian CPU
//!   loads it, with `sha_endian` = 1 ("big endian"). So with `sha_endian`
//!   set each written word is byte-swapped on its way to the message
//!   schedule, putting the first byte of the buffer most significant as
//!   FIPS 180-4 wants. With it clear the word is taken as written `[?]`
//!   (the header names the bit; no driver clears it).
//! * **Output.** `sha256_final` stores `sha_result[7 - i]` as the `i`th
//!   little-endian word of the digest, so `sha_result[7 - i]` holds `H[i]`
//!   byte-swapped. The result registers are not affected by `sha_endian`
//!   `[?]`: the SDK only reads them with it set.
//!
//! # Starting
//!
//! Every write of `sha_function_reg_0` with `sha_en` set starts over: the
//! initial hash value (§5.3.3), `sha_data_num` and the overflow flag
//! cleared. The SDK's own read-modify-writes (`sha_endian = 1` reads the
//! done flag back as `sha_en`) therefore restart a finished block, which is
//! harmless because `sha256_init` writes `sha_en` immediately afterwards.
//! On hardware `sysctl_reset(SYSCTL_RESET_SHA)` precedes all of this; there
//! is no reset input here yet (the sysctl's per-block resets are not wired
//! to it), so the write is what clears the block.
//!
//! A word written while no hash is running, or after the last block, is
//! dropped and, in the second case, sets `sha_overflow` `[?]` (the header
//! names the flag "calculation overflow" and says no more).
//!
//! # Timing and DMA
//!
//! A block is digested inside the write that completes it, so
//! `fifo_in_full` always reads 0 and the done flag rises with the last word.
//! `rx-req` (the DMA request the sysctl's `SHA_RX_REQ` selector routes to a
//! DMAC channel) is high while `dma_en` is set and a hash is running and
//! wants more words: the block is always ready for one.
//!
//! Sources: the Kendryte standalone SDK (Copyright 2018 Canaan Inc.,
//! Apache-2.0) `lib/drivers/include/sha256.h` for the register layout and
//! `lib/drivers/sha256.c` for how firmware drives it, `platform.h` for the
//! address; NIST FIPS 180-4. None of the SDK's code is reproduced.

use alloc::boxed::Box;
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

use super::digest;

const CLASS_NAME: &str = "k210.sha256";
const STATE_VERSION: u32 = 1;

/// The register block's size.
const BLOCK_BYTES: u64 = 0x100;

const RESULT0: u64 = 0x00;
const RESULT7: u64 = 0x1c;
const DATA_IN: u64 = 0x20;
const NUM_REG: u64 = 0x28;
const FUNC0: u64 = 0x2c;
const FUNC1: u64 = 0x34;

const FUNC0_EN: u32 = 1 << 0;
const FUNC0_OVERFLOW: u32 = 1 << 8;
const FUNC0_ENDIAN: u32 = 1 << 16;
const FUNC1_DMA_EN: u32 = 1 << 0;

/// The DMA request output.
const RX_REQ_PIN: &str = "rx-req";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    /// `sha_data_cnt`.
    count: u16,
    /// `sha_data_num`: blocks digested since the start.
    done_blocks: u16,
    /// `sha_endian`.
    endian: bool,
    /// `dma_en`.
    dma: bool,
    /// A hash has been started.
    running: bool,
    overflow: bool,
    /// The working hash, `H[0]` first.
    h: [u32; 8],
    /// The block being written.
    block: [u32; 16],
    words: u8,
}

impl State {
    const POWER_ON: State = State {
        count: 0,
        done_blocks: 0,
        endian: false,
        dma: false,
        running: false,
        overflow: false,
        h: [0; 8],
        block: [0; 16],
        words: 0,
    };

    fn finished(&self) -> bool {
        self.running && self.done_blocks >= self.count
    }

    fn start(&mut self) {
        self.running = true;
        self.overflow = false;
        self.done_blocks = 0;
        self.h = digest::H0;
        self.block = [0; 16];
        self.words = 0;
    }

    fn func0(&self) -> u32 {
        let mut v = 0;
        if self.finished() {
            v |= FUNC0_EN;
        }
        if self.overflow {
            v |= FUNC0_OVERFLOW;
        }
        if self.endian {
            v |= FUNC0_ENDIAN;
        }
        v
    }

    fn push(&mut self, word: u32) {
        if !self.running {
            return;
        }
        if self.finished() {
            self.overflow = true;
            return;
        }
        let word = if self.endian { word.swap_bytes() } else { word };
        self.block[usize::from(self.words)] = word;
        self.words += 1;
        if self.words == 16 {
            digest::compress(&mut self.h, &self.block);
            self.words = 0;
            self.done_blocks = self.done_blocks.wrapping_add(1);
        }
    }

    fn rx_req(&self) -> bool {
        self.dma && self.running && !self.finished()
    }
}

#[derive(Debug)]
struct Registers {
    state: Mutex<State>,
    rx_req: Mutex<Option<WireSource>>,
}

impl Registers {
    /// Drive `rx-req`. Called with no lock held.
    fn refresh(&self) {
        let level = self.state.lock().rx_req();
        let line = self.rx_req.lock().clone();
        if let Some(line) = line {
            line.set(Level::from_bool(level));
        }
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        // No read here has a side effect, so a debug read needs no care.
        let lane = (offset & 3) as usize;
        if lane + dst.len() > 4 {
            return Err(BusError::BadAccess);
        }
        let state = self.state.lock();
        let value = match offset & !3 {
            reg @ RESULT0..=RESULT7 => {
                let i = ((reg - RESULT0) / 4) as usize;
                state.h[7 - i].swap_bytes()
            }
            NUM_REG => u32::from(state.count) | (u32::from(state.done_blocks) << 16),
            FUNC0 => state.func0(),
            FUNC1 => u32::from(state.dma),
            _ => 0,
        };
        dst.copy_from_slice(&value.to_le_bytes()[lane..lane + dst.len()]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if src.len() != 4 || offset & 3 != 0 {
            // `sha256_t` is accessed as whole words; a narrow write of a
            // bitfield register is compiled to a word read-modify-write.
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A debug write would start a hash or feed one: refused.
            return Err(BusError::BadAccess);
        }
        let value = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        {
            let mut state = self.state.lock();
            match offset {
                DATA_IN => state.push(value),
                NUM_REG => state.count = value as u16,
                FUNC0 => {
                    state.endian = value & FUNC0_ENDIAN != 0;
                    if value & FUNC0_EN != 0 {
                        state.start();
                    }
                }
                FUNC1 => state.dma = value & FUNC1_DMA_EN != 0,
                _ => {}
            }
        }
        self.refresh();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

/// The K210 SHA-256 accelerator.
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

impl Default for Sha256 {
    fn default() -> Sha256 {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::POWER_ON),
            rx_req: Mutex::with_rank(LockRank::WIRE, None),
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
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.regs.state.lock();
        w.write_u16(s.count)?;
        w.write_u16(s.done_blocks)?;
        w.write_bool(s.endian)?;
        w.write_bool(s.dma)?;
        w.write_bool(s.running)?;
        w.write_bool(s.overflow)?;
        for word in s.h.iter().chain(&s.block) {
            w.write_u32(*word)?;
        }
        w.write_u8(s.words)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::POWER_ON;
        s.count = r.read_u16()?;
        s.done_blocks = r.read_u16()?;
        s.endian = r.read_bool()?;
        s.dma = r.read_bool()?;
        s.running = r.read_bool()?;
        s.overflow = r.read_bool()?;
        for word in s.h.iter_mut().chain(&mut s.block) {
            *word = r.read_u32()?;
        }
        s.words = r.read_u8()?;
        if s.words >= 16 {
            return Err(Error::State(alloc::format!(
                "K210 SHA-256 snapshot is {} words into a 16-word block",
                s.words
            )));
        }
        *self.regs.state.lock() = s;
        self.regs.refresh();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != RX_REQ_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: alloc::format!("the K210 SHA-256 block drives only `{RX_REQ_PIN}`"),
            });
        }
        *self.regs.rx_req.lock() = Some(source);
        self.regs.refresh();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == RX_REQ_PIN {
            self.regs.refresh();
        }
    }
}

impl Instance for Sha256 {}

/// The `k210.sha256` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Kendryte K210 SHA-256 accelerator: a real compression function over \
              software-padded blocks, with the block count, done flag and DMA request",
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

/// What the validator should know about `k210.sha256`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .region("")
            .region("regs")
            .port(RX_REQ_PIN, PortDir::Out),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::sync::{AtomicU32, Ordering};
    use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};

    const ABC: &str = "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad";
    const TWO_BLOCK_MESSAGE: &[u8] = b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
    const TWO_BLOCK: &str = "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1";

    fn hex(bytes: &[u8]) -> alloc::string::String {
        bytes.iter().map(|b| alloc::format!("{b:02x}")).collect()
    }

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

    /// `sha256_init`: the block count, DMA off, `sha_endian = 1` and
    /// `sha_en = 1` as the read-modify-writes the bitfields compile to.
    fn init(dev: &Sha256, input_len: usize) {
        let cnt = ((input_len + 64 + 8) / 64) as u32;
        write(dev, NUM_REG, (read(dev, NUM_REG) & !0xffff) | cnt);
        write(dev, FUNC1, read(dev, FUNC1) & !FUNC1_DMA_EN);
        write(dev, FUNC0, read(dev, FUNC0) | FUNC0_ENDIAN);
        write(dev, FUNC0, read(dev, FUNC0) | FUNC0_EN);
    }

    /// What `sha256_update` + `sha256_final` put through `sha_data_in1`.
    fn padded(message: &[u8]) -> Vec<u8> {
        let mut out = message.to_vec();
        out.push(0x80);
        while out.len() % 64 != 56 {
            out.push(0);
        }
        out.extend_from_slice(&(message.len() as u64 * 8).to_be_bytes());
        out
    }

    /// `sha256_hard_calculate`, register for register.
    fn hard_calculate(dev: &Sha256, message: &[u8]) -> [u8; 32] {
        init(dev, message.len());
        for chunk in padded(message).chunks(4) {
            assert_eq!(read(dev, FUNC1) & (1 << 8), 0, "fifo_in_full");
            write(dev, DATA_IN, u32::from_le_bytes(chunk.try_into().unwrap()));
        }
        assert_ne!(read(dev, FUNC0) & FUNC0_EN, 0, "done");
        let mut out = [0u8; 32];
        for i in 0..8 {
            let word = read(dev, RESULT0 + 4 * (7 - i as u64));
            out[4 * i..4 * i + 4].copy_from_slice(&word.to_le_bytes());
        }
        out
    }

    #[test]
    fn fips_180_4_vectors_through_the_sdk_sequence() {
        let dev = Sha256::default();
        assert_eq!(hex(&hard_calculate(&dev, b"abc")), ABC);
        assert_eq!(hex(&hard_calculate(&dev, TWO_BLOCK_MESSAGE)), TWO_BLOCK);
        // Again: the second init really does start over.
        assert_eq!(hex(&hard_calculate(&dev, b"abc")), ABC);
        // And a longer, multi-block message against the reference function.
        let long: Vec<u8> = (0..1000u32).map(|i| (i * 7) as u8).collect();
        assert_eq!(hard_calculate(&dev, &long), digest::sha256(&long));
        assert_eq!(hard_calculate(&dev, b""), digest::sha256(b""));
    }

    #[test]
    fn the_done_flag_waits_for_the_counted_blocks() {
        let dev = Sha256::default();
        assert_eq!(read(&dev, FUNC0), 0);
        init(&dev, TWO_BLOCK_MESSAGE.len());
        assert_eq!(read(&dev, NUM_REG) & 0xffff, 2);
        let data = padded(TWO_BLOCK_MESSAGE);
        for chunk in data[..64].chunks(4) {
            write(&dev, DATA_IN, u32::from_le_bytes(chunk.try_into().unwrap()));
        }
        assert_eq!(read(&dev, FUNC0) & FUNC0_EN, 0, "one block of two");
        assert_eq!(read(&dev, NUM_REG) >> 16, 1);
        for chunk in data[64..].chunks(4) {
            write(&dev, DATA_IN, u32::from_le_bytes(chunk.try_into().unwrap()));
        }
        assert_eq!(read(&dev, FUNC0), FUNC0_EN | FUNC0_ENDIAN);
        // A word too many: dropped, and the overflow flag says so.
        write(&dev, DATA_IN, 0);
        assert_ne!(read(&dev, FUNC0) & FUNC0_OVERFLOW, 0);
    }

    #[derive(Debug, Default)]
    struct Probe(AtomicU32);

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.0.store(u32::from(level.is_high()), Ordering::Relaxed);
        }
    }

    #[test]
    fn rx_req_asks_for_words_while_a_dma_fed_hash_runs() {
        let dev = Sha256::default();
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        dev.connect(RX_REQ_PIN, WireSource::new(wire, id)).unwrap();
        assert_eq!(probe.0.load(Ordering::Relaxed), 0);
        init(&dev, 3);
        assert_eq!(probe.0.load(Ordering::Relaxed), 0, "DMA disabled");
        write(&dev, FUNC1, FUNC1_DMA_EN);
        assert_eq!(probe.0.load(Ordering::Relaxed), 1);
        for chunk in padded(b"abc").chunks(4) {
            write(&dev, DATA_IN, u32::from_le_bytes(chunk.try_into().unwrap()));
        }
        assert_eq!(probe.0.load(Ordering::Relaxed), 0, "done: no more wanted");
    }

    #[test]
    fn a_debug_access_changes_nothing() {
        let dev = Sha256::default();
        init(&dev, 3);
        let before = *dev.regs.state.lock();
        let mut w = [0u8; 4];
        for offset in (0..0x40).step_by(4) {
            dev.regs.read(offset, &mut w, MemAttrs::DEBUG).unwrap();
        }
        assert_eq!(
            dev.regs.write(DATA_IN, &[0; 4], MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        assert_eq!(*dev.regs.state.lock(), before);
    }

    #[test]
    fn a_snapshot_taken_mid_block_round_trips_and_finishes_the_same_hash() {
        let saved = Sha256::default();
        init(&saved, TWO_BLOCK_MESSAGE.len());
        let data = padded(TWO_BLOCK_MESSAGE);
        // One block digested and three words of the next.
        for chunk in data[..76].chunks(4) {
            write(
                &saved,
                DATA_IN,
                u32::from_le_bytes(chunk.try_into().unwrap()),
            );
        }
        let restored = Sha256::default();
        crate::dev::k210::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        for chunk in data[76..].chunks(4) {
            write(
                &restored,
                DATA_IN,
                u32::from_le_bytes(chunk.try_into().unwrap()),
            );
        }
        let mut out = [0u8; 32];
        for i in 0..8 {
            let word = read(&restored, RESULT0 + 4 * (7 - i as u64));
            out[4 * i..4 * i + 4].copy_from_slice(&word.to_le_bytes());
        }
        assert_eq!(hex(&out), TWO_BLOCK);
        Device::reset(&saved, ResetKind::Cold);
        assert_eq!(*saved.regs.state.lock(), State::POWER_ON);
    }
}
