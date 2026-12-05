//! The `stm32h753` board's crypto blocks, over the bus.
//!
//! The H753 is the H743 with CRYP and HASH (RM0433 §35, §36); everything the
//! two share is `tests/stm32h7_peripherals.rs`'s, which runs on both. Here:
//!
//! * the board realizes, identifies as the RM0433 line (`DEV_ID` 0x450), and
//!   both blocks sit behind `RCC_AHB2ENR`'s `CRYPEN` (4) and `HASHEN` (5);
//! * HASH digests FIPS 180-4's "abc" to its SHA-256 (Appendix B.1 of the
//!   standard's examples), the way ST's HAL drives it — `DATATYPE` = bytes,
//!   `NBLW` = 24, `DCAL` — and the digest is read at `HASH_DIGEST_BASE`;
//! * CRYP enciphers FIPS 197 Appendix C.1's AES-128 block in ECB, and SP
//!   800-38A F.2.1's first two CBC blocks, and deciphers them back through
//!   the key-preparation mode.
//!
//! Every address and bit is `stm32h753xx.h`'s (cmsis-device-h7,
//! Apache-2.0).

#![cfg(feature = "machine-stm32h753")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32h753";

/// `b .` at the reset vector: SP = the top of the DTCM, PC = 0x08000008 | 1.
const IDLE: [u8; 10] = [0x00, 0x00, 0x02, 0x20, 0x09, 0x00, 0x00, 0x08, 0xfe, 0xe7];

const RCC_AHB2ENR: u64 = 0x5802_4400 + 0xdc;
const CRYP: u64 = 0x4802_1000;
const HASH: u64 = 0x4802_1400;
const HASH_DIGEST: u64 = 0x4802_1710;

/// The core's execution engine for this run: the board's default, the
/// interpreter, unless `RSEMU_V7M_ENGINE` names another — which is how every
/// test in this file is run again under `engine = "jit"` and `"jit-host"`,
/// the translated engines that must leave the guest exactly where the
/// interpreter does (`cpu::arm::v7m::engine`).
fn engine_from_env(options: &mut rsemu::machine::BuildOptions) {
    if let Ok(engine) = std::env::var("RSEMU_V7M_ENGINE") {
        options
            .resolve
            .params
            .push((String::from("engine"), engine));
    }
}

fn boot() -> Machine {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    engine_from_env(&mut options);
    options.realize.media.insert("firmware", IDLE.to_vec());
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"))
}

fn rd(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}"))
}

fn wr(m: &Machine, addr: u64, value: u64) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U32, value, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("write {addr:#x}: {e:?}"));
}

fn run_us(m: &mut Machine, us: u64) {
    m.run_for(GlobalTime::from_nanos(us * 1_000))
        .expect("it runs");
}

#[test]
fn the_board_is_an_rm0433_part_with_its_crypto_blocks_gated() {
    let mut m = boot();
    run_us(&mut m, 10);
    assert_eq!(rd(&m, 0x5C00_1000), 0x2003_0450, "DBGMCU_IDCODE");
    // Gated out of reset: a write does not take.
    wr(&m, HASH + 0x20, 0x3);
    assert_eq!(rd(&m, HASH + 0x20), 0, "HASH_IMR without HASHEN");
    wr(&m, RCC_AHB2ENR, rd(&m, RCC_AHB2ENR) | (1 << 5) | (1 << 4));
    wr(&m, HASH + 0x20, 0x3);
    assert_eq!(rd(&m, HASH + 0x20), 0x3, "HASH_IMR with HASHEN");
    // CRYP_SR out of reset: the input FIFO empty and not full.
    assert_eq!(rd(&m, CRYP + 0x04) & 0x3, 0x3, "CRYP_SR: IFEM, IFNF");
}

#[test]
fn hash_digests_abc_to_its_sha_256() {
    let mut m = boot();
    run_us(&mut m, 10);
    wr(&m, RCC_AHB2ENR, rd(&m, RCC_AHB2ENR) | (1 << 5));
    // CR: ALGO = 11 (bits 18 and 7, SHA-256), DATATYPE = 10 (bytes), INIT.
    wr(&m, HASH, (1 << 18) | (1 << 7) | (0b10 << 4) | (1 << 2));
    // "abc" as the little-endian word a byte buffer reads as.
    wr(&m, HASH + 0x04, 0x0063_6261);
    // STR: NBLW = 24 valid bits, DCAL.
    wr(&m, HASH + 0x08, (1 << 8) | 24);
    run_us(&mut m, 10);
    assert_ne!(rd(&m, HASH + 0x24) & 0x2, 0, "SR.DCIS: the digest is ready");
    let digest: Vec<u64> = (0..8).map(|i| rd(&m, HASH_DIGEST + 4 * i)).collect();
    assert_eq!(
        digest,
        [
            0xba78_16bf,
            0x8f01_cfea,
            0x4141_40de,
            0x5dae_2223,
            0xb003_61a3,
            0x9617_7a9c,
            0xb410_ff61,
            0xf200_15ad
        ],
        "FIPS 180-4's SHA-256(\"abc\")"
    );
}

/// `CRYP_CR` fields (RM0433 §35.7.1).
const CR_ALGODIR: u64 = 1 << 2;
const CR_AES_ECB: u64 = 0b100 << 3;
const CR_AES_CBC: u64 = 0b101 << 3;
const CR_AES_KEY: u64 = 0b111 << 3;
const CR_CRYPEN: u64 = 1 << 15;

fn words(hex: u128) -> [u64; 4] {
    [
        (hex >> 96) as u32 as u64,
        (hex >> 64) as u32 as u64,
        (hex >> 32) as u32 as u64,
        hex as u32 as u64,
    ]
}

/// An AES-128 key into `K2LR`..`K3RR` (the low 128 bits of the key block),
/// most significant word first.
fn key128(m: &Machine, key: u128) {
    for (i, w) in words(key).into_iter().enumerate() {
        wr(m, CRYP + 0x30 + 4 * i as u64, w);
    }
}

/// One block through `DIN`, and back out of `DOUT`.
fn block(m: &mut Machine, data: u128) -> u128 {
    for w in words(data) {
        wr(m, CRYP + 0x08, w);
    }
    run_us(m, 1);
    assert_ne!(rd(m, CRYP + 0x04) & 0x4, 0, "SR.OFNE: a block is out");
    (0..4).fold(0u128, |acc, _| {
        (acc << 32) | u128::from(rd(m, CRYP + 0x0c) as u32)
    })
}

/// Run the key-preparation mode (`ALGOMODE` = 0111), which a decryption in
/// ECB or CBC needs first, and wait for `CRYPEN` to drop (§35.4.7).
fn prepare_key(m: &mut Machine) {
    wr(m, CRYP, CR_AES_KEY);
    wr(m, CRYP, CR_AES_KEY | CR_CRYPEN);
    run_us(m, 1);
    assert_eq!(rd(m, CRYP) & CR_CRYPEN, 0, "the key schedule is done");
}

#[test]
fn cryp_enciphers_and_deciphers_fips_197_c1_in_ecb() {
    let mut m = boot();
    run_us(&mut m, 10);
    wr(&m, RCC_AHB2ENR, rd(&m, RCC_AHB2ENR) | (1 << 4));
    key128(&m, 0x0001_0203_0405_0607_0809_0a0b_0c0d_0e0f);
    wr(&m, CRYP, CR_AES_ECB);
    wr(&m, CRYP, CR_AES_ECB | CR_CRYPEN);
    let ct = block(&mut m, 0x0011_2233_4455_6677_8899_aabb_ccdd_eeff);
    assert_eq!(
        ct, 0x69c4_e0d8_6a7b_0430_d8cd_b780_70b4_c55a,
        "FIPS 197 C.1"
    );
    wr(&m, CRYP, 0);
    prepare_key(&mut m);
    wr(&m, CRYP, CR_ALGODIR | CR_AES_ECB | CR_CRYPEN);
    assert_eq!(block(&mut m, ct), 0x0011_2233_4455_6677_8899_aabb_ccdd_eeff);
}

#[test]
fn cryp_chains_sp_800_38a_f21_in_cbc() {
    let mut m = boot();
    run_us(&mut m, 10);
    wr(&m, RCC_AHB2ENR, rd(&m, RCC_AHB2ENR) | (1 << 4));
    let key = 0x2b7e_1516_28ae_d2a6_abf7_1588_09cf_4f3c;
    let iv = 0x0001_0203_0405_0607_0809_0a0b_0c0d_0e0f;
    let pt = [
        0x6bc1_bee2_2e40_9f96_e93d_7e11_7393_172a,
        0xae2d_8a57_1e03_ac9c_9eb7_6fac_45af_8e51,
    ];
    let ct = [
        0x7649_abac_8119_b246_cee9_8e9b_12e9_197d,
        0x5086_cb9b_5072_19ee_95db_113a_9176_78b2,
    ];
    let load_iv = |m: &Machine| {
        for (i, w) in words(iv).into_iter().enumerate() {
            wr(m, CRYP + 0x40 + 4 * i as u64, w);
        }
    };
    key128(&m, key);
    load_iv(&m);
    wr(&m, CRYP, CR_AES_CBC | CR_CRYPEN);
    assert_eq!(block(&mut m, pt[0]), ct[0], "SP 800-38A F.2.1 block 1");
    assert_eq!(block(&mut m, pt[1]), ct[1], "block 2");
    // The IV registers hold the chaining value: the last ciphertext.
    assert_eq!(rd(&m, CRYP + 0x4c), ct[1] as u32 as u64, "IV1RR");
    wr(&m, CRYP, 0);
    prepare_key(&mut m);
    load_iv(&m);
    wr(&m, CRYP, CR_ALGODIR | CR_AES_CBC | CR_CRYPEN);
    assert_eq!(block(&mut m, ct[0]), pt[0], "F.2.2 block 1");
    assert_eq!(block(&mut m, ct[1]), pt[1], "block 2");
}

#[test]
fn the_h753_snapshots_mid_message_and_restores_to_an_identical_state_hash() {
    let mut m = boot();
    run_us(&mut m, 10);
    wr(&m, RCC_AHB2ENR, rd(&m, RCC_AHB2ENR) | (1 << 5) | (1 << 4));
    wr(&m, HASH, (1 << 18) | (1 << 7) | (0b10 << 4) | (1 << 2));
    wr(&m, HASH + 0x04, 0x0063_6261);
    key128(&m, 0x0001_0203_0405_0607_0809_0a0b_0c0d_0e0f);
    wr(&m, CRYP, CR_AES_ECB | CR_CRYPEN);
    wr(&m, CRYP + 0x08, 0x0011_2233);
    run_us(&mut m, 10);
    let bytes = m.save().expect("the machine snapshots");
    let before = m.state_hash().expect("a hash");
    let mut other = boot();
    other.load(&bytes).expect("the snapshot loads");
    assert_eq!(other.state_hash().expect("a hash"), before);
    // Both half-done messages finish where they would have.
    for w in [0x4455_6677, 0x8899_aabb, 0xccdd_eeff] {
        wr(&other, CRYP + 0x08, w);
    }
    run_us(&mut other, 1);
    let ct = (0..4).fold(0u128, |acc, _| {
        (acc << 32) | u128::from(rd(&other, CRYP + 0x0c) as u32)
    });
    assert_eq!(ct, 0x69c4_e0d8_6a7b_0430_d8cd_b780_70b4_c55a);
    wr(&other, HASH + 0x08, (1 << 8) | 24);
    run_us(&mut other, 1);
    assert_eq!(rd(&other, HASH_DIGEST), 0xba78_16bf);
}
