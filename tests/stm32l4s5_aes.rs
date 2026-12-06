//! The L4S5's AES accelerator (`st.aes`, RM0432 §36) run by firmware:
//! NIST's known answers for every chaining mode, through the board's own
//! RCC gate, interrupt line and DMAMUX.
//!
//! The firmware (`tests/fixtures/stm32l4s5/aes.S`, GNU as for
//! `-mcpu=cortex-m4`; [`PLAYER`] is `objcopy -O binary -j .text` of it) plays
//! a script of 32-bit stores, polls and loads that this file writes into
//! flash: the register sequences of RM0432 §36.4 for each mode, which a
//! driver would make. Every access is the core's own, through the bus.
//!
//! Vectors: FIPS 197 Appendix C.1, SP 800-38A Appendix F (ECB, CBC, CTR),
//! the GCM specification's test case 4 that SP 800-38D cites, CAVP's
//! `gcmEncryptExtIV128` (GMAC), SP 800-38C Appendix C Example 2 (CCM).

#![cfg(feature = "machine-stm32l4s5")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// `aes.S`, assembled.
const PLAYER: [u8; 72] = [
    0x0e, 0x4c, 0x4f, 0xf0, 0x00, 0x55, 0x54, 0xf8, 0x04, 0x0b, 0x01, 0x28, 0x07, 0xd0, 0x02, 0x28,
    0x08, 0xd0, 0x03, 0x28, 0x0b, 0xd0, 0x0a, 0x49, 0x0a, 0x4a, 0x11, 0x60, 0xfe, 0xe7, 0x06, 0xcc,
    0x0a, 0x60, 0xf0, 0xe7, 0x06, 0xcc, 0x0b, 0x68, 0x13, 0x42, 0xfc, 0xd0, 0xeb, 0xe7, 0x54, 0xf8,
    0x04, 0x1b, 0x0b, 0x68, 0x45, 0xf8, 0x04, 0x3b, 0xe5, 0xe7, 0x00, 0x00, 0x00, 0x10, 0x00, 0x08,
    0xfe, 0xca, 0x0d, 0x60, 0xfc, 0x0f, 0x00, 0x20,
];

/// Where the script goes, in flash, and where the output lands, in SRAM1.
const SCRIPT: usize = 0x1000;
const OUT: u32 = 0x2000_0000;
const DONE: u32 = 0x2000_0ffc;

/// `RCC_BASE` and the two enable registers (RM0432 §6.4.16, §6.4.17).
const RCC_AHB1ENR: u32 = 0x4002_1048;
const RCC_AHB2ENR: u32 = 0x4002_104c;
/// `AES_BASE` and its registers (RM0432 §36.7).
const AES: u32 = 0x5006_0000;
const CR: u32 = AES;
const SR: u32 = AES + 0x04;
const DINR: u32 = AES + 0x08;
const DOUTR: u32 = AES + 0x0c;
const KEYR0: u32 = AES + 0x10;
const IVR0: u32 = AES + 0x20;
const KEYR4: u32 = AES + 0x30;
/// `NVIC_ISPR2`: interrupts 64–95; `AES_IRQn` is 79.
const NVIC_ISPR2: u32 = 0xe000_e208;
/// DMA1 and DMAMUX1 (`DMA1_BASE`, `DMAMUX1_BASE`).
const DMA1: u32 = 0x4002_0000;
const DMAMUX1: u32 = 0x4002_0800;

// `AES_CR` fields.
const EN: u32 = 1;
const DATATYPE_BYTE: u32 = 2 << 1;
const MODE_DERIVE: u32 = 1 << 3;
const MODE_DECRYPT: u32 = 2 << 3;
const CCFC: u32 = 1 << 7;
const CCFIE: u32 = 1 << 9;
const DMAINEN: u32 = 1 << 11;
const DMAOUTEN: u32 = 1 << 12;
const KEYSIZE: u32 = 1 << 18;
const CCF: u32 = 1;

fn chmod(c: u32) -> u32 {
    ((c & 3) << 5) | if c & 4 != 0 { 1 << 16 } else { 0 }
}

fn phase(p: u32) -> u32 {
    p << 13
}

fn npblb(n: u32) -> u32 {
    n << 20
}

fn hex(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

fn be(b: &[u8]) -> u32 {
    u32::from_be_bytes([b[0], b[1], b[2], b[3]])
}

/// The script, and how many words it will leave at [`OUT`].
#[derive(Default)]
struct Script {
    words: Vec<u32>,
    reads: usize,
}

impl Script {
    fn w(&mut self, addr: u32, value: u32) {
        self.words.extend([1, addr, value]);
    }

    fn poll(&mut self, addr: u32, mask: u32) {
        self.words.extend([2, addr, mask]);
    }

    fn r(&mut self, addr: u32) -> usize {
        self.words.extend([3, addr]);
        self.reads += 1;
        self.reads - 1
    }

    /// The key: `KEYR(n-1)` takes the first bytes.
    fn key(&mut self, key: &[u8]) {
        let n = key.len() / 4;
        for i in 0..n {
            let reg = if i < 4 {
                KEYR0 + 4 * i as u32
            } else {
                KEYR4 + 4 * (i as u32 - 4)
            };
            self.w(reg, be(&key[(n - 1 - i) * 4..]));
        }
    }

    fn iv(&mut self, iv: &[u8]) {
        for i in 0..4 {
            self.w(IVR0 + 4 * i as u32, be(&iv[(3 - i) * 4..]));
        }
    }

    /// One block in (zero-padded), the most significant word first.
    fn put(&mut self, block: &[u8]) {
        let mut b = [0u8; 16];
        b[..block.len()].copy_from_slice(block);
        for i in 0..4 {
            self.w(DINR, be(&b[i * 4..]));
        }
    }

    /// Wait for `CCF` and clear it with `CCFC`, `cr` being `CR` as it stands.
    fn ccf(&mut self, cr: u32) {
        self.poll(SR, CCF);
        self.w(CR, cr | CCFC);
    }

    /// Four `DOUTR` reads; where the first landed.
    fn get(&mut self) -> usize {
        let first = self.r(DOUTR);
        for _ in 0..3 {
            self.r(DOUTR);
        }
        first
    }

    fn end(&mut self) {
        self.words.push(0);
    }
}

fn boot(script: &Script) -> Machine {
    let mut image = vec![0u8; SCRIPT + script.words.len() * 4];
    image[0..4].copy_from_slice(&0x2003_0000u32.to_le_bytes());
    image[4..8].copy_from_slice(&0x0800_0101u32.to_le_bytes());
    image[0x100..0x100 + PLAYER.len()].copy_from_slice(&PLAYER);
    for (i, w) in script.words.iter().enumerate() {
        image[SCRIPT + i * 4..SCRIPT + i * 4 + 4].copy_from_slice(&w.to_le_bytes());
    }
    let entry = catalog::machine("stm32l4s5").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image);
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("stm32l4s5 does not realize: {e}"))
}

fn peek(m: &Machine, addr: u32) -> u32 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}")) as u32
}

/// Run the script to its end and hand back what it read.
fn run(script: &Script) -> (Machine, Vec<u32>) {
    let mut m = boot(script);
    m.run_for(GlobalTime::from_nanos(5_000_000))
        .expect("it runs");
    assert_eq!(peek(&m, DONE), 0x600d_cafe, "the script finished");
    let out = (0..script.reads)
        .map(|i| peek(&m, OUT + 4 * i as u32))
        .collect();
    (m, out)
}

/// The bytes of `n` words of output from `at`, as the block they read.
fn bytes(out: &[u32], at: usize, n: usize) -> Vec<u8> {
    out[at..at + n]
        .iter()
        .flat_map(|w| w.to_be_bytes())
        .collect()
}

#[test]
fn firmware_runs_fips_197_and_sp_800_38a_through_the_gated_block() {
    let mut s = Script::default();
    // Before AESEN the block reads zero and drops writes (RM0432 §6.4.17).
    s.w(CR, EN);
    let gated = s.r(CR);
    s.w(RCC_AHB2ENR, 1 << 16);
    let ungated = s.r(CR);

    // FIPS 197 C.1, encrypted, with CCFIE: AES_IRQn pends.
    let key = hex("000102030405060708090a0b0c0d0e0f");
    s.key(&key);
    s.w(CR, CCFIE | EN);
    s.put(&hex("00112233445566778899aabbccddeeff"));
    s.poll(SR, CCF);
    let ispr = s.r(NVIC_ISPR2);
    s.w(CR, EN | CCFC);
    let ecb = s.get();
    // And back: Mode 2, which clears EN by itself, then Mode 3.
    s.w(CR, 0);
    s.w(CR, MODE_DERIVE | EN);
    s.ccf(0);
    s.w(CR, MODE_DECRYPT | EN);
    s.put(&hex("69c4e0d86a7b0430d8cdb78070b4c55a"));
    s.ccf(MODE_DECRYPT | EN);
    let ecb_back = s.get();
    s.w(CR, 0);

    // SP 800-38A F.2.1, CBC-AES128.Encrypt, with DATATYPE = bytes: what a
    // little-endian core stores from memory.
    s.key(&hex("2b7e151628aed2a6abf7158809cf4f3c"));
    s.iv(&hex("000102030405060708090a0b0c0d0e0f"));
    let cbc_cr = chmod(1) | DATATYPE_BYTE | EN;
    s.w(CR, cbc_cr);
    let pt = hex("6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e51");
    let mut cbc = Vec::new();
    for block in pt.chunks(16) {
        for c in block.chunks(4) {
            s.w(DINR, u32::from_le_bytes([c[0], c[1], c[2], c[3]]));
        }
        s.ccf(cbc_cr);
        cbc.push(s.get());
    }
    s.w(CR, 0);

    // SP 800-38A F.5.5, CTR-AES256.Encrypt.
    s.key(&hex(
        "603deb1015ca71be2b73aef0857d77811f352c073b6108d72d9810a30914dff4",
    ));
    s.iv(&hex("f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff"));
    let ctr_cr = chmod(2) | KEYSIZE | EN;
    s.w(CR, ctr_cr);
    let mut ctr = Vec::new();
    for block in pt.chunks(16) {
        s.put(block);
        s.ccf(ctr_cr);
        ctr.push(s.get());
    }
    s.w(CR, 0);
    s.end();

    let (_m, out) = run(&s);
    assert_eq!(out[gated], 0, "gated: the write was dropped");
    assert_eq!(out[ungated], 0);
    assert_ne!(out[ispr] & (1 << (79 - 64)), 0, "AES_IRQn, 79");
    assert_eq!(bytes(&out, ecb, 4), hex("69c4e0d86a7b0430d8cdb78070b4c55a"));
    assert_eq!(
        bytes(&out, ecb_back, 4),
        hex("00112233445566778899aabbccddeeff")
    );
    // DATATYPE = bytes: each word read is the little-endian memory image.
    let cbc: Vec<u8> = cbc
        .iter()
        .flat_map(|&at| out[at..at + 4].iter().flat_map(|w| w.to_le_bytes()))
        .collect();
    assert_eq!(
        cbc,
        hex("7649abac8119b246cee98e9b12e9197d5086cb9b507219ee95db113a917678b2")
    );
    let ctr: Vec<u8> = ctr.iter().flat_map(|&at| bytes(&out, at, 4)).collect();
    assert_eq!(
        ctr,
        hex("601ec313775789a5b7a7f504bbf3d228f443e3ca4d62b59aca84e990cacaf5c5")
    );
}

/// GCM's four phases (RM0432 §36.4.10): init, header, payload with `NPBLB`
/// on the last partial block, final with the bit lengths.
fn gcm(
    s: &mut Script,
    key: &[u8],
    iv: &[u8],
    aad: &[u8],
    pt: &[u8],
) -> (Vec<(usize, usize)>, usize) {
    s.key(key);
    let mut j = [0u8; 16];
    j[..12].copy_from_slice(iv);
    j[15] = 2;
    s.iv(&j);
    let base = chmod(3);
    s.w(CR, base | EN);
    s.ccf(base);
    let header = base | phase(1) | EN;
    if !aad.is_empty() {
        s.w(CR, header);
        for block in aad.chunks(16) {
            s.put(block);
            s.ccf(header);
        }
    }
    let mut out = Vec::new();
    for block in pt.chunks(16) {
        let cr = base | phase(2) | npblb(16 - block.len() as u32) | EN;
        s.w(CR, cr);
        s.put(block);
        s.ccf(cr);
        out.push((s.get(), block.len()));
    }
    let fin = base | phase(3) | EN;
    s.w(CR, fin);
    let mut len = [0u8; 16];
    len[..8].copy_from_slice(&(aad.len() as u64 * 8).to_be_bytes());
    len[8..].copy_from_slice(&(pt.len() as u64 * 8).to_be_bytes());
    s.put(&len);
    s.ccf(fin);
    let tag = s.get();
    s.w(CR, 0);
    (out, tag)
}

#[test]
fn firmware_runs_gcm_gmac_and_ccm_known_answers() {
    let mut s = Script::default();
    s.w(RCC_AHB2ENR, 1 << 16);
    let (gcm_ct, gcm_tag) = gcm(
        &mut s,
        &hex("feffe9928665731c6d6a8f9467308308"),
        &hex("cafebabefacedbaddecaf888"),
        &hex("feedfacedeadbeeffeedfacedeadbeefabaddad2"),
        &hex(
            "d9313225f88406e5a55909c5aff5269a86a7a9531534f7da2e4c303d8a318a72\
             1c3c0c95956809532fcf0e2449a6b525b16aedf5aa0de657ba637b39",
        ),
    );
    let (_, gmac_tag) = gcm(
        &mut s,
        &hex("77be63708971c4e240d1cb79e8d77feb"),
        &hex("e0e00f19fed7ba0136a797f3"),
        &hex("7a43ec1d9c0a5a78a0b16533a6213cab"),
        &[],
    );

    // SP 800-38C C.2: Tlen 48, Nlen 64, Alen 128, Plen 128. B0's flags are
    // Adata, (t - 2) / 2 and q - 1, then the nonce and the payload length.
    s.key(&hex("404142434445464748494a4b4c4d4e4f"));
    let mut b0 = [0u8; 16];
    b0[0] = (1 << 6) | (2 << 3) | 6;
    b0[1..9].copy_from_slice(&hex("1011121314151617"));
    b0[15] = 16;
    s.iv(&b0);
    let base = chmod(4);
    s.w(CR, base | EN);
    s.ccf(base);
    let header = base | phase(1) | EN;
    s.w(CR, header);
    let mut a = vec![0u8, 16];
    a.extend(hex("000102030405060708090a0b0c0d0e0f"));
    for block in a.chunks(16) {
        s.put(block);
        s.ccf(header);
    }
    let payload = base | phase(2) | EN;
    s.w(CR, payload);
    s.put(&hex("202122232425262728292a2b2c2d2e2f"));
    s.ccf(payload);
    let ccm_ct = s.get();
    let fin = base | phase(3) | EN;
    s.w(CR, fin);
    s.ccf(fin);
    let ccm_tag = s.get();
    s.end();

    let (_m, out) = run(&s);
    let ct: Vec<u8> = gcm_ct
        .iter()
        .flat_map(|&(at, n)| bytes(&out, at, 4)[..n].to_vec())
        .collect();
    assert_eq!(
        ct,
        hex(
            "42831ec2217774244b7221b784d0d49ce3aa212f2c02a4e035c17e2329aca12e\
             21d514b25466931c7d8f6a5aac84aa051ba30b396a0aac973d58e091"
        )
    );
    assert_eq!(
        bytes(&out, gcm_tag, 4),
        hex("5bc94fbc3221a5db94fae95ae7121a47")
    );
    assert_eq!(
        bytes(&out, gmac_tag, 4),
        hex("209fcc8d3675ed938e9c7166709dd946")
    );
    assert_eq!(
        bytes(&out, ccm_ct, 4),
        hex("d2a1f0e051ea5f62081a7792073d593d")
    );
    assert_eq!(bytes(&out, ccm_tag, 4)[..6], hex("1fc64fbfaccd")[..]);
}

#[test]
fn dma_feeds_and_drains_the_block_through_dmamux_inputs_91_and_92() {
    // SP 800-38A F.1.1, ECB-AES128.Encrypt, two blocks: DMA1 channel 1
    // (DMAMUX1 channel 0, AES_IN) from SRAM to DINR, channel 2 (DMAMUX
    // channel 1, AES_OUT) from DOUTR back to SRAM.
    const SRC: u32 = 0x2000_0400;
    const DST: u32 = 0x2000_0500;
    let mut s = Script::default();
    s.w(RCC_AHB1ENR, 1 | (1 << 2)); // DMA1EN, DMAMUX1EN
    s.w(RCC_AHB2ENR, 1 << 16);
    let pt = hex("6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e51");
    for (i, c) in pt.chunks(4).enumerate() {
        s.w(SRC + 4 * i as u32, be(c));
    }
    s.w(DMAMUX1, 91);
    s.w(DMAMUX1 + 4, 92);
    let ccr = |dir: u32| dir | (1 << 7) | (2 << 8) | (2 << 10) | 1; // MINC, 32/32, EN
    s.w(DMA1 + 0x0c, 8);
    s.w(DMA1 + 0x10, DINR);
    s.w(DMA1 + 0x14, SRC);
    s.w(DMA1 + 0x20, 8);
    s.w(DMA1 + 0x24, DOUTR);
    s.w(DMA1 + 0x28, DST);
    s.w(DMA1 + 0x1c, ccr(0)); // peripheral to memory
    s.w(DMA1 + 0x08, ccr(1 << 4)); // DIR: memory to peripheral
    s.key(&hex("2b7e151628aed2a6abf7158809cf4f3c"));
    s.w(CR, DMAINEN | DMAOUTEN | EN);
    s.poll(DMA1, 1 << 5); // ISR.TCIF2
    let first = s.r(DST);
    for i in 1..8 {
        s.r(DST + 4 * i);
    }
    s.end();
    let (_m, out) = run(&s);
    assert_eq!(
        bytes(&out, first, 8),
        hex("3ad77bb40d7a3660a89ecaf32466ef97f5d3d58503b9699de785895a96fdbaaf")
    );
}

#[test]
fn a_board_snapshot_taken_mid_message_round_trips() {
    let mut s = Script::default();
    s.w(RCC_AHB2ENR, 1 << 16);
    gcm(
        &mut s,
        &hex("feffe9928665731c6d6a8f9467308308"),
        &hex("cafebabefacedbaddecaf888"),
        &hex("feedfacedeadbeeffeedfacedeadbeefabaddad2"),
        &hex("d9313225f88406e5a55909c5aff5269a"),
    );
    s.end();
    let mut m = boot(&s);
    m.run_for(GlobalTime::from_nanos(20_000)).expect("it runs");
    let bytes = m.save().expect("a snapshot");
    let mut restored = boot(&s);
    restored.load(&bytes).expect("it loads");
    assert_eq!(restored.save().expect("a snapshot"), bytes);
    m.run_for(GlobalTime::from_nanos(2_000_000))
        .expect("it runs");
    restored
        .run_for(GlobalTime::from_nanos(2_000_000))
        .expect("it runs");
    assert_eq!(peek(&m, DONE), 0x600d_cafe);
    assert_eq!(
        restored.state_hash().expect("a hash"),
        m.state_hash().expect("a hash")
    );
}
