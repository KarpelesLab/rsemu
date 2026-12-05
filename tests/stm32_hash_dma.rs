//! `st.hash` fed by a DMA controller on a board, past its first block.
//!
//! Issue #148: with `CR.DMAE` set the request used to fall at sixteen words,
//! the full FIFO. But the block is only taken when a **seventeenth** word
//! arrives (RM0090 §25.3.3: `HASH_DIN` and the FIFO "form a FIFO of a 17-word
//! length"; RM0456 §51.4.4 the same), so the controller stopped, nothing wrote
//! the seventeenth word, and a DMA-fed digest stalled after sixty-four bytes —
//! the Trezor Safe 5 bootloader on `stm32u585-tz` hashing its firmware through
//! GPDMA1 polled forever.
//!
//! Two controllers, because the request reaches each a different way:
//!
//! * **`st.dma`**, the F4's stream controller. RM0090 Table 44 puts `HASH_IN`
//!   on DMA2 stream 7, channel 2, so the board below wires `hash.dma ->
//!   dma2.req7c2`. The board is `machines/tests/stm32f4-hash.machine` with
//!   the DMA2 controller added and the hash processor built as `v2` — an
//!   F43x's block, which has `ALGO[1]` and `MDMAT` (RM0090 §25.4.1's F43xxx
//!   `HASH_CR`) and so SHA-256.
//! * **`st.gpdma`**, the U5's GPDMA1, on the shipped `stm32u585` board.
//!   RM0456 Table 137 gives `hash_in_dma` request **89**. The board may not
//!   draw that wire yet (U5 placements are tracked separately), so the test
//!   adds `wire hash.dma -> gpdma1.req89` when the description lacks it.
//!
//! Each moves 256 bytes — four whole blocks, so every block boundary is a
//! sixteen-word stop and the last block is the one `DCAL` takes — then writes
//! `DCAL` itself, as a driver does with `MDMAT` set, and compares the digest.
//! The digest of bytes `00..FF` is from a third-party SHA-256 used as a black
//! box. A CPU-fed run of the same message on each board is the regression for
//! the path that never involved a request.

#![cfg(all(
    feature = "cpu-arm-v7m",
    any(
        all(
            feature = "dev-stm32-hash",
            feature = "dev-stm32-rng",
            feature = "dev-stm32-dma"
        ),
        all(feature = "machine-stm32u585", feature = "dev-stm32-gpdma")
    )
))]
// With only one of the two boards built, the other's helpers go unused.
#![cfg_attr(
    not(all(
        feature = "dev-stm32-hash",
        feature = "dev-stm32-rng",
        feature = "dev-stm32-dma",
        feature = "machine-stm32u585",
        feature = "dev-stm32-gpdma"
    )),
    allow(dead_code)
)]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// SHA-256 of the 256 bytes `00, 01, …, FF`.
const DIGEST: [u32; 8] = [
    0x40af_f2e9,
    0xd2d8_922e,
    0x47af_d464,
    0x8e69_6749,
    0x7158_785f,
    0xbd1d_a870,
    0xe711_0266,
    0xbf94_4880,
];

/// The message: 64 little-endian words, as a byte buffer reads.
fn message() -> Vec<u8> {
    (0..=255u8).collect()
}

// `HASH_CR` (RM0090 §25.4.1 for the F43x, RM0456 §51.6.1 for the U5).
const CR_INIT: u64 = 1 << 2;
const CR_DMAE: u64 = 1 << 3;
const CR_DATATYPE_BYTE: u64 = 0b10 << 4;
const CR_MDMAT: u64 = 1 << 13;
const STR_DCAL: u64 = 1 << 8;
const SR_DCIS: u64 = 1 << 1;

const R_CR: u64 = 0x00;
const R_DIN: u64 = 0x04;
const R_STR: u64 = 0x08;
const R_SR: u64 = 0x24;
/// The wide digest window, `HR0..HR7`.
const R_HR: u64 = 0x310;

fn load(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}"))
}

fn store(m: &Machine, addr: u64, value: u64) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U32, value, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}"));
}

/// Put `bytes` in RAM at `at`, a word at a time.
fn place(m: &Machine, at: u64, bytes: &[u8]) {
    for (i, chunk) in bytes.chunks(4).enumerate() {
        let mut w = [0u8; 4];
        w[..chunk.len()].copy_from_slice(chunk);
        store(m, at + i as u64 * 4, u64::from(u32::from_le_bytes(w)));
    }
}

/// `DCAL`, then the eight digest words.
fn finish(m: &Machine, hash: u64) -> [u32; 8] {
    store(m, hash + R_STR, STR_DCAL);
    assert_eq!(
        load(m, hash + R_SR) & SR_DCIS,
        SR_DCIS,
        "the digest is ready"
    );
    core::array::from_fn(|i| load(m, hash + R_HR + i as u64 * 4) as u32)
}

/// The same message through `DIN` by the CPU's hand, no request involved.
fn cpu_fed(m: &Machine, hash: u64, algo: u64) -> [u32; 8] {
    store(m, hash + R_CR, CR_INIT | CR_DATATYPE_BYTE | algo);
    for chunk in message().chunks(4) {
        store(
            m,
            hash + R_DIN,
            u64::from(u32::from_le_bytes(chunk.try_into().unwrap())),
        );
    }
    finish(m, hash)
}

/// A firmware image that parks the core: `SP`, a reset vector, `b .`.
fn parked(stack: u32, entry_offset: u32, base: u32) -> Vec<u8> {
    let mut image = vec![0u8; (entry_offset + 2) as usize];
    image[0..4].copy_from_slice(&stack.to_le_bytes());
    image[4..8].copy_from_slice(&((base + entry_offset) | 1).to_le_bytes());
    let at = entry_offset as usize;
    image[at..at + 2].copy_from_slice(&0xe7feu16.to_le_bytes());
    image
}

fn build(name: &str, source: &str, firmware: Vec<u8>) -> Machine {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(name, source, &registry, &options)
        .unwrap_or_else(|e| panic!("{name} does not realize: {e}"))
}

/// Run in 100 µs steps until `done` says so, or give up after 50 ms.
fn run_until(m: &mut Machine, what: &str, done: impl Fn(&Machine) -> bool) {
    for _ in 0..500 {
        if done(m) {
            return;
        }
        m.run_for(GlobalTime::from_nanos(100_000)).expect("it runs");
    }
    panic!("{what} never finished");
}

// ---------------------------------------------------------------------------
// The F43x shape: DMA2 stream 7, channel 2
// ---------------------------------------------------------------------------

#[cfg(all(
    feature = "dev-stm32-hash",
    feature = "dev-stm32-rng",
    feature = "dev-stm32-dma"
))]
mod f4 {
    use super::*;

    const HASH: u64 = 0x5006_0400;
    /// DMA2 (RM0090 Table 1).
    const DMA2: u64 = 0x4002_6400;
    /// `DMA_HISR`, and stream 7's `TCIF` in it (RM0090 §10.5.2).
    const HISR: u64 = DMA2 + 0x04;
    const TCIF7: u64 = 1 << 27;
    /// Stream 7's registers: `0x10 + 0x18 × 7` (RM0090 §10.5.5–§10.5.8).
    const S7: u64 = DMA2 + 0x10 + 0x18 * 7;
    const SXCR: u64 = S7;
    const SXNDTR: u64 = S7 + 0x04;
    const SXPAR: u64 = S7 + 0x08;
    const SXM0AR: u64 = S7 + 0x0c;
    /// `CHSEL = 2`, `MSIZE` and `PSIZE` word, `MINC`, `DIR` memory to
    /// peripheral, `EN` (RM0090 §10.5.5).
    const SXCR_RUN: u64 = (2 << 25) | (0b10 << 13) | (0b10 << 11) | (1 << 10) | (0b01 << 6) | 1;
    /// `ALGO = 11`, SHA-256: `ALGO[1]` at 18, `ALGO[0]` at 7.
    const SHA256: u64 = (1 << 18) | (1 << 7);
    const BUFFER: u64 = 0x2000_1000;

    fn board() -> String {
        let base = include_str!("../machines/tests/stm32f4-hash.machine");
        let f4 = r#"object hash "st.hash" { variant = "f4" }"#;
        assert!(base.contains(f4), "the test board changed shape");
        let added = concat!(
            r#"object hash "st.hash" { variant = "v2" }"#,
            "\n  object dma2 \"st.dma\" { clock = sysclk, space = mem, variant = \"stream\" }",
            "\n  map mem 0x40026400 size 0xd0 = dma2",
            "\n  wire hash.dma -> dma2.req7c2",
        );
        base.replace(f4, added)
    }

    fn boot() -> Machine {
        build(
            "stm32f43x-hash-dma",
            &board(),
            parked(0x2000_4000, 0x100, 0),
        )
    }

    #[test]
    fn dma2_stream7_feeds_a_four_block_sha256_to_the_right_digest() {
        let mut m = boot();
        place(&m, BUFFER, &message());
        store(&m, SXPAR, HASH + R_DIN);
        store(&m, SXM0AR, BUFFER);
        store(&m, SXNDTR, 64);
        store(
            &m,
            HASH + R_CR,
            CR_INIT | CR_DMAE | CR_MDMAT | CR_DATATYPE_BYTE | SHA256,
        );
        store(&m, SXCR, SXCR_RUN);
        run_until(&mut m, "the stream", |m| load(m, HISR) & TCIF7 != 0);
        assert_eq!(load(&m, SXNDTR), 0, "all sixty-four words moved");
        assert_eq!(finish(&m, HASH), DIGEST);
    }

    #[test]
    fn the_cpu_fed_digest_is_the_same_and_asks_for_no_dma() {
        let mut m = boot();
        store(&m, SXPAR, HASH + R_DIN);
        store(&m, SXM0AR, BUFFER);
        store(&m, SXNDTR, 64);
        store(&m, SXCR, SXCR_RUN);
        assert_eq!(cpu_fed(&m, HASH, SHA256), DIGEST);
        // No `DMAE`, no request: the armed stream moved nothing.
        m.run_for(GlobalTime::from_nanos(1_000_000))
            .expect("it runs");
        assert_eq!(load(&m, SXNDTR), 64);
    }
}

// ---------------------------------------------------------------------------
// The U585: GPDMA1 request 89
// ---------------------------------------------------------------------------

#[cfg(all(feature = "machine-stm32u585", feature = "dev-stm32-gpdma"))]
mod u5 {
    use super::*;

    /// `HASH_BASE_NS`, `GPDMA1_BASE_NS` and `RCC_BASE_NS` (ST CMSIS
    /// `stm32u585xx.h`).
    const HASH: u64 = 0x420c_0400;
    const GPDMA1: u64 = 0x4002_0000;
    const RCC: u64 = 0x4602_0c00;
    /// `RCC_AHB1ENR.GPDMA1EN` (bit 0) and `RCC_AHB2ENR1.HASHEN` (bit 17).
    const AHB1ENR: u64 = RCC + 0x88;
    const AHB2ENR1: u64 = RCC + 0x8c;
    /// Channel 0's registers, from `GPDMA1_Channel0_BASE_NS` (+0x50).
    const C0: u64 = GPDMA1 + 0x50;
    const CXSR: u64 = C0 + 0x10;
    const CXCR: u64 = C0 + 0x14;
    const CXTR1: u64 = C0 + 0x40;
    const CXTR2: u64 = C0 + 0x44;
    const CXBR1: u64 = C0 + 0x48;
    const CXSAR: u64 = C0 + 0x4c;
    const CXDAR: u64 = C0 + 0x50;
    /// `SDW_LOG2 = DDW_LOG2 = 2` (words), `SINC`; the destination is fixed.
    const TR1_WORDS: u64 = 2 | (1 << 3) | (2 << 16);
    /// `REQSEL = 89` (`hash_in_dma`, RM0456 Table 137), `DREQ`: the request
    /// is the destination's.
    const TR2_HASH_IN: u64 = 89 | (1 << 10);
    const SR_TCF: u64 = 1 << 8;
    /// `ALGO[1:0] = 11`, SHA-256, at bits 18:17 on the U5.
    const SHA256: u64 = 0b11 << 17;
    const BUFFER: u64 = 0x2000_8000;

    fn board() -> String {
        let entry = catalog::machine("stm32u585").expect("this build ships the board");
        let source = entry.source.to_string();
        if source.contains("hash.dma") {
            return source;
        }
        let end = source.rfind('}').expect("a machine block");
        format!(
            "{}  wire hash.dma -> gpdma1.req89\n{}",
            &source[..end],
            &source[end..]
        )
    }

    fn boot() -> Machine {
        let m = build(
            "stm32u585",
            &board(),
            parked(0x2000_4000, 0x200, 0x0800_0000),
        );
        store(&m, AHB1ENR, 1);
        store(&m, AHB2ENR1, 1 << 17);
        m
    }

    #[test]
    fn gpdma1_feeds_a_four_block_sha256_to_the_right_digest() {
        let mut m = boot();
        place(&m, BUFFER, &message());
        store(&m, CXTR1, TR1_WORDS);
        store(&m, CXTR2, TR2_HASH_IN);
        store(&m, CXBR1, 256);
        store(&m, CXSAR, BUFFER);
        store(&m, CXDAR, HASH + R_DIN);
        // `CR = 0x00063028` less `INIT` is what the Trezor bootloader runs:
        // SHA-256, bytes, `MDMAT`, `DMAE`.
        store(
            &m,
            HASH + R_CR,
            CR_INIT | CR_DMAE | CR_MDMAT | CR_DATATYPE_BYTE | SHA256,
        );
        store(&m, CXCR, 1);
        run_until(&mut m, "GPDMA1 channel 0", |m| load(m, CXSR) & SR_TCF != 0);
        assert_eq!(load(&m, CXBR1) & 0xffff, 0, "all 256 bytes moved");
        assert_eq!(load(&m, CXSAR), BUFFER + 256);
        assert_eq!(finish(&m, HASH), DIGEST);
    }

    #[test]
    fn the_cpu_fed_digest_is_the_same() {
        let m = boot();
        assert_eq!(cpu_fed(&m, HASH, SHA256), DIGEST);
    }
}
