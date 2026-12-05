//! `st.cryp` against published known answers.
//!
//! AES: FIPS 197 Appendix C (C.1–C.3), SP 800-38A Appendix F (F.2.1/F.2.2
//! CBC, F.5.1 CTR). DES/TDES: SP 800-20 Table A.1 (the variable-plaintext
//! known-answer test, whose TDEA keys are all `01..01`). GCM: the test cases
//! of McGrew and Viega's GCM specification (the submission SP 800-38D
//! cites), cross-checked against `purecrypto`'s GCM as a black box. CCM:
//! SP 800-38C Appendix C, Example 1 — the vector RM0433 §35.4.15 itself
//! reprints.

use super::*;

use alloc::vec::Vec;
use core::sync::atomic::{AtomicBool, Ordering};

use crate::core::props::Value;
use crate::core::registry::Registry;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::{Wire, WireIdAllocator, WireSink};

// ---------------------------------------------------------------------------
// Driving the block the way firmware does
// ---------------------------------------------------------------------------

fn read(d: &Cryp, offset: u64, attrs: MemAttrs) -> u32 {
    let mut buf = [0u8; 4];
    d.regs
        .read(offset, &mut buf, attrs)
        .expect("a word read of a decoded register");
    u32::from_le_bytes(buf)
}

fn peek(d: &Cryp, offset: u64) -> u32 {
    read(d, offset, MemAttrs::DEFAULT)
}

fn poke(d: &Cryp, offset: u64, value: u32) {
    d.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write of a decoded register");
}

fn hex(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

fn be_words(bytes: &[u8]) -> Vec<u32> {
    bytes
        .chunks(4)
        .map(|c| {
            let mut w = [0u8; 4];
            w[..c.len()].copy_from_slice(c);
            u32::from_be_bytes(w)
        })
        .collect()
}

fn to_bytes(words: &[u32]) -> Vec<u8> {
    words.iter().flat_map(|w| w.to_be_bytes()).collect()
}

const fn mode_bits(mode: u32) -> u32 {
    ((mode & 0x7) << CR_ALGOMODE_SHIFT) | if mode & 8 != 0 { CR_ALGOMODE3 } else { 0 }
}

/// `KEYSIZE` for a key of `len` bytes.
fn keysize(len: usize) -> u32 {
    match len {
        16 => 0,
        24 => 1,
        _ => 2,
    }
}

/// Load an AES key right-aligned in `K0LR..K3RR` (Table 291).
fn load_aes_key(d: &Cryp, key: &[u8]) {
    let words = be_words(key);
    let first = 8 - words.len();
    for (i, w) in words.iter().enumerate() {
        poke(d, R_K + ((first + i) as u64) * 4, *w);
    }
}

fn load_iv(d: &Cryp, iv: &[u8]) {
    for (i, w) in be_words(iv).iter().enumerate() {
        poke(d, R_IV + i as u64 * 4, *w);
    }
}

/// Feed `data` (whole blocks) and drain the result, as a polling driver does.
fn run(d: &Cryp, data: &[u32], block_words: usize) -> Vec<u32> {
    let mut out = Vec::new();
    for block in data.chunks(block_words) {
        for w in block {
            poke(d, R_DIN, *w);
        }
        while peek(d, R_SR) & SR_OFNE != 0 {
            out.push(peek(d, R_DOUT));
        }
    }
    out
}

/// One whole AES operation in `mode` (`ECB`/`CBC`/`CTR`), no swapping.
fn aes(mode: u32, decrypt: bool, key: &[u8], iv: &[u8], data: &[u8]) -> Vec<u8> {
    let d = Cryp::build();
    let ks = keysize(key.len()) << CR_KEYSIZE_SHIFT;
    load_aes_key(&d, key);
    if decrypt && mode != 6 {
        // §35.4.7: prepare the key first.
        poke(&d, R_CR, mode_bits(7) | ks);
        poke(&d, R_CR, mode_bits(7) | ks | CR_CRYPEN);
        assert_eq!(
            peek(&d, R_CR) & CR_CRYPEN,
            0,
            "key preparation clears CRYPEN"
        );
        assert_eq!(peek(&d, R_SR) & (1 << 4), 0, "and is not busy afterwards");
    }
    let dir = if decrypt { CR_ALGODIR } else { 0 };
    poke(&d, R_CR, mode_bits(mode) | ks | dir);
    if !iv.is_empty() {
        load_iv(&d, iv);
    }
    poke(&d, R_CR, mode_bits(mode) | ks | dir | CR_FFLUSH);
    poke(&d, R_CR, mode_bits(mode) | ks | dir | CR_CRYPEN);
    to_bytes(&run(&d, &be_words(data), 4))
}

// ---------------------------------------------------------------------------
// AES
// ---------------------------------------------------------------------------

#[test]
fn the_computed_sbox_is_fips_197s() {
    // FIPS 197 Figure 7, a few spot values.
    assert_eq!(SBOX[0x00], 0x63);
    assert_eq!(SBOX[0x01], 0x7c);
    assert_eq!(SBOX[0x53], 0xed);
    assert_eq!(SBOX[0xff], 0x16);
}

#[test]
fn key_expansion_matches_fips_197_appendix_a() {
    // A.1: the last word of the AES-128 schedule of 2b7e1516... is b6630ca6.
    let key = be_words(&hex("2b7e151628aed2a6abf7158809cf4f3c"));
    let last = prepare(&key);
    assert_eq!(last[3], 0xb663_0ca6);
    assert_eq!(&unprepare(&last[..4])[..4], &key[..]);
    // A.3: AES-256's last word is 706c631e; and the inverse round-trips.
    let key = be_words(&hex(
        "603deb1015ca71be2b73aef0857d77811f352c073b6108d72d9810a30914dff4",
    ));
    let last = prepare(&key);
    assert_eq!(last[7], 0x706c_631e);
    assert_eq!(&unprepare(&last)[..], &key[..]);
    // A.2: AES-192's last word is 01002202.
    let key = be_words(&hex("8e73b0f7da0e6452c810f32b809079e562f8ead2522c6b7b"));
    let last = prepare(&key);
    assert_eq!(last[5], 0x0100_2202);
    assert_eq!(&unprepare(&last[..6])[..6], &key[..]);
}

#[test]
fn aes_ecb_matches_fips_197_appendix_c() {
    let pt = hex("00112233445566778899aabbccddeeff");
    for (key, ct) in [
        (
            "000102030405060708090a0b0c0d0e0f",
            "69c4e0d86a7b0430d8cdb78070b4c55a",
        ),
        (
            "000102030405060708090a0b0c0d0e0f1011121314151617",
            "dda97ca4864cdfe06eaf70a0ec0d7191",
        ),
        (
            "000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f",
            "8ea2b7ca516745bfeafc49904b496089",
        ),
    ] {
        let key = hex(key);
        assert_eq!(
            aes(4, false, &key, &[], &pt),
            hex(ct),
            "encrypt, {key:02x?}"
        );
        assert_eq!(aes(4, true, &key, &[], &hex(ct)), pt, "decrypt, {key:02x?}");
    }
}

#[test]
fn an_unprepared_decryption_key_gives_the_wrong_plaintext() {
    let d = Cryp::build();
    load_aes_key(&d, &hex("000102030405060708090a0b0c0d0e0f"));
    poke(&d, R_CR, mode_bits(4) | CR_ALGODIR | CR_CRYPEN);
    let out = to_bytes(&run(
        &d,
        &be_words(&hex("69c4e0d86a7b0430d8cdb78070b4c55a")),
        4,
    ));
    assert_ne!(out, hex("00112233445566778899aabbccddeeff"));
}

const SP800_38A_KEY: &str = "2b7e151628aed2a6abf7158809cf4f3c";
const SP800_38A_PT: &str = "6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e51\
                            30c81c46a35ce411e5fbc1191a0a52eff69f2445df4f9b17ad2b417be66c3710";

#[test]
fn aes_cbc_matches_sp_800_38a_f2_and_leaves_the_chaining_value_in_the_ivs() {
    let key = hex(SP800_38A_KEY);
    let iv = hex("000102030405060708090a0b0c0d0e0f");
    let ct = hex(
        "7649abac8119b246cee98e9b12e9197d5086cb9b507219ee95db113a917678b2\
         73bed6b8e3c1743b7116e69e222295163ff1caa1681fac09120eca307586e1a7",
    );
    let pt = hex(SP800_38A_PT);
    assert_eq!(aes(5, false, &key, &iv, &pt), ct);
    assert_eq!(aes(5, true, &key, &iv, &ct), pt);

    // §35.7.17: the IV registers move after every block, so after one block
    // of encryption they hold that block's ciphertext — what a driver saves
    // to suspend the message.
    let d = Cryp::build();
    load_aes_key(&d, &key);
    load_iv(&d, &iv);
    poke(&d, R_CR, mode_bits(5) | CR_CRYPEN);
    run(&d, &be_words(&pt[..16]), 4);
    let ivs: Vec<u32> = (0..4).map(|i| peek(&d, R_IV + i * 4)).collect();
    assert_eq!(to_bytes(&ivs), ct[..16]);
}

#[test]
fn aes_ctr_matches_sp_800_38a_f5() {
    let key = hex(SP800_38A_KEY);
    let ctr = hex("f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff");
    let ct = hex(
        "874d6191b620e3261bef6864990db6ce9806f66b7970fdff8617187bb9fffdff\
         5ae4df3edbd5d35e5b4f09020db03eab1e031dda2fbe03d1792170a0f3009cee",
    );
    let pt = hex(SP800_38A_PT);
    assert_eq!(aes(6, false, &key, &ctr, &pt), ct);
    // CTR decryption is the same operation; ALGODIR is "don't care".
    assert_eq!(aes(6, true, &key, &ctr, &ct), pt);
}

// ---------------------------------------------------------------------------
// DES and TDES
// ---------------------------------------------------------------------------

/// SP 800-20 Table A.1, the first three rounds of the variable-plaintext
/// known-answer test: key `01..01`, plaintext a single set bit.
const SP800_20_A1: [(u64, u64); 3] = [
    (0x8000_0000_0000_0000, 0x95f8_a5e5_dd31_d900),
    (0x4000_0000_0000_0000, 0xdd7f_121c_a501_5619),
    (0x2000_0000_0000_0000, 0x2e86_5310_4f38_34ea),
];

fn des_run(mode: u32, decrypt: bool, keys: [u64; 3], iv: u64, data: &[u64]) -> Vec<u64> {
    let d = Cryp::build();
    for (i, k) in keys.iter().enumerate() {
        poke(&d, R_K + 8 + i as u64 * 8, (k >> 32) as u32);
        poke(&d, R_K + 12 + i as u64 * 8, *k as u32);
    }
    poke(&d, R_IV, (iv >> 32) as u32);
    poke(&d, R_IV + 4, iv as u32);
    let dir = if decrypt { CR_ALGODIR } else { 0 };
    poke(&d, R_CR, mode_bits(mode) | dir | CR_CRYPEN);
    let words: Vec<u32> = data
        .iter()
        .flat_map(|v| [(v >> 32) as u32, *v as u32])
        .collect();
    run(&d, &words, 2)
        .chunks(2)
        .map(|w| (u64::from(w[0]) << 32) | u64::from(w[1]))
        .collect()
}

#[test]
fn des_and_tdes_ecb_match_sp_800_20() {
    let k = 0x0101_0101_0101_0101;
    for (pt, ct) in SP800_20_A1 {
        assert_eq!(des_run(2, false, [k, 0, 0], 0, &[pt]), [ct], "DES-ECB");
        assert_eq!(
            des_run(2, true, [k, 0, 0], 0, &[ct]),
            [pt],
            "DES-ECB decrypt"
        );
        // SP 800-20 is a TDEA test: with K1 = K2 = K3 TDES is single DES.
        assert_eq!(des_run(0, false, [k, k, k], 0, &[pt]), [ct], "TDES-ECB");
    }
}

#[test]
fn tdes_is_encrypt_decrypt_encrypt_over_three_keys() {
    // FIPS 46-3: E_K3(D_K2(E_K1(P))), checked against single-DES steps on
    // the same block.
    let (k1, k2, k3) = (
        0x0123_4567_89ab_cdef,
        0x2345_6789_abcd_ef01,
        0x4567_89ab_cdef_0123,
    );
    let p = 0x5468_6520_7175_6663;
    let a = des_run(2, false, [k1, 0, 0], 0, &[p])[0];
    let b = des_run(2, true, [k2, 0, 0], 0, &[a])[0];
    let c = des_run(2, false, [k3, 0, 0], 0, &[b])[0];
    assert_eq!(des_run(0, false, [k1, k2, k3], 0, &[p]), [c]);
    assert_eq!(des_run(0, true, [k1, k2, k3], 0, &[c]), [p]);
}

#[test]
fn des_cbc_chains_through_iv0() {
    let k = 0x0101_0101_0101_0101;
    let iv = 0x1234_5678_9abc_def0;
    let (p0, c0) = SP800_20_A1[0];
    // CBC's first block is ECB of P xor IV.
    let ct = des_run(3, false, [k, 0, 0], iv, &[p0 ^ iv, SP800_20_A1[1].0 ^ c0]);
    assert_eq!(ct, [c0, SP800_20_A1[1].1]);
    let pt = des_run(3, true, [k, 0, 0], iv, &ct);
    assert_eq!(pt, [p0 ^ iv, SP800_20_A1[1].0 ^ c0]);
}

// ---------------------------------------------------------------------------
// GCM and CCM
// ---------------------------------------------------------------------------

/// Run a whole GCM message through the four phases of §35.4.13, with
/// `DATATYPE = 10` and a byte buffer, as firmware does. Returns `(C, T)`.
fn gcm(decrypt: bool, key: &[u8], iv96: &[u8], aad: &[u8], data: &[u8]) -> (Vec<u8>, Vec<u8>) {
    let d = Cryp::build();
    let ks = keysize(key.len()) << CR_KEYSIZE_SHIFT;
    let dt = 2 << CR_DATATYPE_SHIFT;
    let base = mode_bits(8) | ks | dt;
    let ph = |p: u32| p << CR_GCM_CCMPH_SHIFT;
    load_aes_key(&d, key);
    let mut icb = iv96.to_vec();
    icb.extend_from_slice(&[0, 0, 0, 2]);
    load_iv(&d, &icb);
    // Init: CRYPEN clears itself.
    poke(&d, R_CR, base | ph(0) | CR_CRYPEN);
    assert_eq!(peek(&d, R_CR) & CR_CRYPEN, 0, "GCM init clears CRYPEN");
    let feed = |bytes: &[u8]| -> Vec<u8> {
        let mut out = Vec::new();
        for chunk in bytes.chunks(16) {
            let mut block = [0u8; 16];
            block[..chunk.len()].copy_from_slice(chunk);
            for w in block.chunks(4) {
                poke(&d, R_DIN, u32::from_le_bytes([w[0], w[1], w[2], w[3]]));
            }
            while peek(&d, R_SR) & SR_OFNE != 0 {
                out.extend_from_slice(&peek(&d, R_DOUT).to_le_bytes());
            }
        }
        out
    };
    if !aad.is_empty() {
        poke(&d, R_CR, base | ph(1) | CR_CRYPEN);
        assert!(feed(aad).is_empty(), "the header phase outputs nothing");
    }
    let mut c = Vec::new();
    if !data.is_empty() {
        let dir = if decrypt { CR_ALGODIR } else { 0 };
        poke(&d, R_CR, base | ph(2) | dir);
        poke(&d, R_CR, base | ph(2) | dir | CR_CRYPEN);
        let whole = data.len() / 16 * 16;
        c.extend(feed(&data[..whole]));
        if whole < data.len() {
            let pad = (16 - (data.len() - whole)) as u32;
            poke(
                &d,
                R_CR,
                base | ph(2) | dir | CR_CRYPEN | (pad << CR_NPBLB_SHIFT),
            );
            c.extend(feed(&data[whole..]));
        }
        c.truncate(data.len());
    }
    poke(&d, R_CR, base | ph(3) | CR_CRYPEN);
    let mut lens = [0u8; 16];
    lens[..8].copy_from_slice(&(aad.len() as u64 * 8).to_be_bytes());
    lens[8..].copy_from_slice(&(data.len() as u64 * 8).to_be_bytes());
    let tag = feed(&lens);
    (c, tag)
}

const GCM_KEY: &str = "feffe9928665731c6d6a8f9467308308";
const GCM_IV: &str = "cafebabefacedbaddecaf888";
const GCM_P: &str = "d9313225f88406e5a55909c5aff5269a86a7a9531534f7da2e4c303d8a318a72\
                     1c3c0c95956809532fcf0e2449a6b525b16aedf5aa0de657ba637b391aafd255";
const GCM_C: &str = "42831ec2217774244b7221b784d0d49ce3aa212f2c02a4e035c17e2329aca12e\
                     21d514b25466931c7d8f6a5aac84aa051ba30b396a0aac973d58e091473f5985";

#[test]
fn gcm_matches_the_specifications_test_cases() {
    // Test Case 2: zero key, one zero block.
    let (c, t) = gcm(false, &[0; 16], &[0; 12], &[], &[0; 16]);
    assert_eq!(c, hex("0388dace60b6a392f328c2b971b2fe78"));
    assert_eq!(t, hex("ab6e47d42cec13bdf53a67b21257bddf"));

    // Test Case 3: four whole blocks, no AAD.
    let (c, t) = gcm(false, &hex(GCM_KEY), &hex(GCM_IV), &[], &hex(GCM_P));
    assert_eq!(c, hex(GCM_C));
    assert_eq!(t, hex("4d5c2af327cd64a62cf35abd2ba6fab4"));

    // Test Case 4: twenty bytes of AAD and a sixty-byte payload, so the last
    // block carries NPBLB = 4.
    let aad = hex("feedfacedeadbeeffeedfacedeadbeefabaddad2");
    let p = &hex(GCM_P)[..60];
    let (c, t) = gcm(false, &hex(GCM_KEY), &hex(GCM_IV), &aad, p);
    assert_eq!(c, hex(GCM_C)[..60]);
    assert_eq!(t, hex("5bc94fbc3221a5db94fae95ae7121a47"));

    // Decryption gives the plaintext back and the same tag.
    let (pt, t2) = gcm(true, &hex(GCM_KEY), &hex(GCM_IV), &aad, &c);
    assert_eq!(pt, p);
    assert_eq!(t2, t);
}

#[test]
fn gmac_and_gcm_agree_with_purecrypto_as_a_black_box() {
    use purecrypto::cipher::{Aes256Gcm, Gcm};
    let key: Vec<u8> = (0u8..32).collect();
    let iv: Vec<u8> = (100u8..112).collect();
    let aad: Vec<u8> = (0u8..37).map(|i| i.wrapping_mul(7)).collect();
    let msg: Vec<u8> = (0u8..53).map(|i| i.wrapping_mul(13)).collect();
    let mut k = [0u8; 32];
    k.copy_from_slice(&key);
    let oracle: Aes256Gcm = Gcm::new(Aes256::new(&k));

    let mut buf = msg.clone();
    let tag = oracle.encrypt(&iv, &aad, &mut buf);
    let (c, t) = gcm(false, &key, &iv, &aad, &msg);
    assert_eq!(c, buf);
    assert_eq!(t, tag);

    // GMAC: header only.
    let mut empty = [0u8; 0];
    let tag = oracle.encrypt(&iv, &aad, &mut empty);
    let (c, t) = gcm(false, &key, &iv, &aad, &[]);
    assert!(c.is_empty());
    assert_eq!(t, tag);
}

#[test]
fn ccm_matches_sp_800_38c_example_1() {
    // K, N, A, P and the expected C || T are SP 800-38C C.1, which RM0433
    // §35.4.15 reprints with B0, B1 and CTR0/CTR1.
    let d = Cryp::build();
    let base = mode_bits(9) | (2 << CR_DATATYPE_SHIFT);
    let ph = |p: u32| p << CR_GCM_CCMPH_SHIFT;
    let feed = |bytes: &[u8]| -> Vec<u8> {
        let mut out = Vec::new();
        for w in bytes.chunks(4) {
            poke(&d, R_DIN, u32::from_le_bytes([w[0], w[1], w[2], w[3]]));
        }
        while peek(&d, R_SR) & SR_OFNE != 0 {
            out.extend_from_slice(&peek(&d, R_DOUT).to_le_bytes());
        }
        out
    };
    load_aes_key(&d, &hex("404142434445464748494a4b4c4d4e4f"));
    // Table 288: CTR1 is B0 with the flag bits and Q zeroed, plus one.
    load_iv(&d, &hex("07101112131415160000000000000001"));
    poke(&d, R_CR, base | ph(0) | CR_CRYPEN);
    assert!(feed(&hex("4f101112131415160000000000000004")).is_empty());
    assert_eq!(peek(&d, R_CR) & CR_CRYPEN, 0, "CCM init clears CRYPEN");
    poke(&d, R_CR, base | ph(1) | CR_CRYPEN);
    assert!(feed(&hex("00080001020304050607000000000000")).is_empty());
    poke(&d, R_CR, base | ph(2));
    poke(&d, R_CR, base | ph(2) | CR_CRYPEN);
    let c = feed(&hex("20212223000000000000000000000000"));
    assert_eq!(c[..4], hex("7162015b")[..]);
    poke(&d, R_CR, base | ph(3) | CR_CRYPEN);
    let t = feed(&hex("07101112131415160000000000000000"));
    assert_eq!(t[..4], hex("4dac255d")[..]);
}

// ---------------------------------------------------------------------------
// The data path, flags, interrupts and DMA
// ---------------------------------------------------------------------------

#[test]
fn datatype_swaps_follow_table_290() {
    // Table 290: the bytes 4E 6F 77 20 written as a little-endian word with
    // DATATYPE = 10 reach the core as 0x4E6F7720 — the same block as the
    // big-endian word with no swap.
    let key = hex("000102030405060708090a0b0c0d0e0f");
    let pt = hex("00112233445566778899aabbccddeeff");
    let d = Cryp::build();
    load_aes_key(&d, &key);
    poke(
        &d,
        R_CR,
        mode_bits(4) | (2 << CR_DATATYPE_SHIFT) | CR_CRYPEN,
    );
    for w in pt.chunks(4) {
        poke(&d, R_DIN, u32::from_le_bytes([w[0], w[1], w[2], w[3]]));
    }
    let out: Vec<u8> = (0..4)
        .flat_map(|_| peek(&d, R_DOUT).to_le_bytes())
        .collect();
    assert_eq!(out, hex("69c4e0d86a7b0430d8cdb78070b4c55a"));

    assert_eq!(swap(0x2077_6f4e, 2), 0x4e6f_7720);
    assert_eq!(swap(0x7720_4e6f, 1), 0x4e6f_7720);
    assert_eq!(swap(0x04ee_f672, 3), 0x4e6f_7720);
}

#[test]
fn the_fifo_flags_and_ffflush() {
    let d = Cryp::build();
    assert_eq!(peek(&d, R_SR), SR_IFEM | SR_IFNF, "reset value 0x3");
    assert_eq!(peek(&d, R_RISR), IM_IN, "reset value 0x1");
    // Disabled, the IN FIFO just fills.
    for i in 0..8 {
        poke(&d, R_DIN, i);
    }
    assert_eq!(peek(&d, R_SR), 0, "full: neither empty nor not-full");
    // §35.7.3: reading DIN with CRYPEN clear pops it, oldest first.
    assert_eq!(peek(&d, R_DIN), 0);
    assert_eq!(peek(&d, R_DIN), 1);
    // FFLUSH empties both and reads zero.
    poke(&d, R_CR, CR_FFLUSH);
    assert_eq!(peek(&d, R_SR), SR_IFEM | SR_IFNF);
    assert_eq!(peek(&d, R_CR) & CR_FFLUSH, 0);

    // Two AES blocks fill the OUT FIFO; a third waits in the IN FIFO.
    load_aes_key(&d, &[0; 16]);
    poke(&d, R_CR, mode_bits(4) | CR_CRYPEN);
    for _ in 0..12 {
        poke(&d, R_DIN, 0);
    }
    assert_eq!(peek(&d, R_SR), SR_OFNE | SR_OFFU | SR_IFNF);
    // Draining one block lets the third through.
    for _ in 0..4 {
        peek(&d, R_DOUT);
    }
    assert_eq!(peek(&d, R_SR), SR_OFNE | SR_OFFU | SR_IFNF | SR_IFEM);
}

#[derive(Debug, Default)]
struct Probe {
    high: AtomicBool,
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.high.store(level.is_high(), Ordering::Relaxed);
    }
}

fn watch(d: &Cryp, port: &str) -> Arc<Probe> {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(d, port, WireSource::new(wire, id)).expect("a pin this block drives");
    probe
}

#[test]
fn interrupts_follow_the_fifos_and_inmis_needs_crypen() {
    let d = Cryp::build();
    let irq = watch(&d, pin::IRQ);
    poke(&d, R_IMSCR, IM_IN | IM_OUT);
    assert!(
        !irq.high.load(Ordering::Relaxed),
        "INMIS is off while disabled"
    );
    assert_eq!(peek(&d, R_MISR), 0);
    load_aes_key(&d, &[0; 16]);
    poke(&d, R_CR, mode_bits(4) | CR_CRYPEN);
    assert!(irq.high.load(Ordering::Relaxed), "input service: < 4 words");
    assert_eq!(peek(&d, R_MISR), IM_IN);
    for _ in 0..4 {
        poke(&d, R_DIN, 0);
    }
    assert_eq!(peek(&d, R_MISR), IM_IN | IM_OUT);
    poke(&d, R_IMSCR, IM_OUT);
    poke(&d, R_CR, mode_bits(4));
    assert!(
        irq.high.load(Ordering::Relaxed),
        "OUTMIS is not gated by CRYPEN"
    );
    for _ in 0..4 {
        peek(&d, R_DOUT);
    }
    assert!(!irq.high.load(Ordering::Relaxed));
}

#[test]
fn the_dma_requests_are_levels_gated_by_crypen() {
    let d = Cryp::build();
    let din = watch(&d, pin::DMA_IN);
    let dout = watch(&d, pin::DMA_OUT);
    load_aes_key(&d, &[0; 16]);
    poke(&d, R_DMACR, DMACR_DIEN | DMACR_DOEN);
    assert!(!din.high.load(Ordering::Relaxed), "disabled: no requests");
    poke(&d, R_CR, mode_bits(4) | CR_CRYPEN);
    assert!(din.high.load(Ordering::Relaxed));
    assert!(!dout.high.load(Ordering::Relaxed));
    for _ in 0..4 {
        poke(&d, R_DIN, 0);
    }
    assert!(dout.high.load(Ordering::Relaxed));
    assert!(d.dma_out_requesting());
    for _ in 0..4 {
        peek(&d, R_DOUT);
    }
    assert!(!dout.high.load(Ordering::Relaxed));
    poke(&d, R_DMACR, 0);
    assert!(!din.high.load(Ordering::Relaxed));
}

#[test]
fn a_debug_read_pops_nothing() {
    let d = Cryp::build();
    load_aes_key(&d, &hex("000102030405060708090a0b0c0d0e0f"));
    poke(&d, R_CR, mode_bits(4) | CR_CRYPEN);
    for w in be_words(&hex("00112233445566778899aabbccddeeff")) {
        poke(&d, R_DIN, w);
    }
    let before = *d.regs.state.lock();
    for off in [R_CR, R_SR, R_DIN, R_DOUT, R_RISR, R_MISR, R_IV] {
        read(&d, off, MemAttrs::DEBUG);
    }
    assert_eq!(read(&d, R_DOUT, MemAttrs::DEBUG), 0x69c4_e0d8);
    assert_eq!(*d.regs.state.lock(), before);
    assert_eq!(peek(&d, R_DOUT), 0x69c4_e0d8);
    assert_eq!(peek(&d, R_DOUT), 0x6a7b_0430, "the real read popped");
    assert!(
        d.regs.write(R_DIN, &[0; 4], MemAttrs::DEBUG).is_err(),
        "a debug write is refused"
    );
}

#[test]
fn the_key_registers_are_write_only_and_holes_fault() {
    let d = Cryp::build();
    poke(&d, R_K, 0x1234_5678);
    assert_eq!(peek(&d, R_K), 0);
    let mut buf = [0u8; 4];
    assert!(d.regs.read(0x90, &mut buf, MemAttrs::DEFAULT).is_err());
    assert!(d.regs.read(0x0a, &mut buf, MemAttrs::DEFAULT).is_err());
}

#[test]
fn properties_and_registration() {
    assert!(Cryp::new(&Props::new()).is_ok());
    assert!(Cryp::new(&Props::new().with("variant", Value::from("h7"))).is_err());
    let mut reg = Registry::new();
    register(&mut reg).expect("a fresh registry");
    assert!(reg.get(CLASS_NAME).is_some());
    assert_eq!(schema().class, CLASS_NAME);
}

#[test]
fn reset_clears_everything() {
    let d = Cryp::build();
    poke(&d, R_IV, 7);
    poke(&d, R_CR, mode_bits(5) | CR_CRYPEN);
    poke(&d, R_DIN, 1);
    Device::reset(&d, ResetKind::Cold);
    assert_eq!(peek(&d, R_CR), 0);
    assert_eq!(peek(&d, R_IV), 0);
    assert_eq!(peek(&d, R_SR), SR_IFEM | SR_IFNF);
}

// ---------------------------------------------------------------------------
// The clock gate
// ---------------------------------------------------------------------------

#[test]
fn a_gated_block_reads_zero_and_drops_writes() {
    let d = Cryp::build();
    poke(&d, R_IV, 0xdead_beef);
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let enable = Device::sink(&d, gate::ENABLE_PIN, &[id]).expect("a gate pin");
    assert_eq!(peek(&d, R_IV), 0, "gated: reads zero");
    poke(&d, R_IV, 1);
    enable.sink.set_level(id, 0, Level::High);
    assert_eq!(peek(&d, R_IV), 0xdead_beef, "the write was dropped");
}

// ---------------------------------------------------------------------------
// Snapshots
// ---------------------------------------------------------------------------

fn snapshot(d: &Cryp) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("cryp", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("cryp", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(d, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(d: &Cryp, bytes: &[u8]) {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("cryp", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(d, &mut chunk.reader()).unwrap();
}

/// FNV-1a over a snapshot: the state hash two machines are compared by.
fn state_hash(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |h, &b| {
        (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3)
    })
}

#[test]
fn a_snapshot_mid_message_round_trips_to_the_same_state_hash() {
    // A GCM message stopped part way through its payload, with words left in
    // both FIFOs.
    let key = hex(GCM_KEY);
    let saved = Cryp::build();
    let base = mode_bits(8) | (2 << CR_DATATYPE_SHIFT);
    load_aes_key(&saved, &key);
    let mut icb = hex(GCM_IV);
    icb.extend_from_slice(&[0, 0, 0, 2]);
    load_iv(&saved, &icb);
    poke(&saved, R_CR, base | CR_CRYPEN);
    poke(&saved, R_CR, base | (2 << CR_GCM_CCMPH_SHIFT) | CR_CRYPEN);
    poke(&saved, R_IMSCR, IM_OUT);
    let p = hex(GCM_P);
    for w in p[..24].chunks(4) {
        poke(&saved, R_DIN, u32::from_le_bytes([w[0], w[1], w[2], w[3]]));
    }
    let before = snapshot(&saved);

    let restored = Cryp::build();
    restore(&restored, &before);
    let after = snapshot(&restored);
    assert_eq!(state_hash(&after), state_hash(&before));
    let restored_state = *restored.regs.state.lock();
    let saved_state = *saved.regs.state.lock();
    assert_eq!(restored_state, saved_state);
    assert_eq!(restored.irq_level(), saved.irq_level());

    // And the restored block finishes the message correctly.
    let mut out = Vec::new();
    for _ in 0..4 {
        out.extend_from_slice(&peek(&restored, R_DOUT).to_le_bytes());
    }
    for w in p[24..].chunks(4) {
        poke(
            &restored,
            R_DIN,
            u32::from_le_bytes([w[0], w[1], w[2], w[3]]),
        );
        while peek(&restored, R_SR) & SR_OFNE != 0 {
            out.extend_from_slice(&peek(&restored, R_DOUT).to_le_bytes());
        }
    }
    assert_eq!(out, hex(GCM_C));
}
