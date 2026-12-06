//! `st.aes` driven through its registers, against the published vectors:
//! FIPS 197 Appendix C, SP 800-38A Appendix F, SP 800-38D's test cases (from
//! McGrew and Viega's GCM specification, which NIST publishes with it) and
//! a CAVP GMAC vector, and SP 800-38C Appendix C.

use super::*;
use alloc::vec::Vec;

use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

/// `MODE = 10`, decryption.
const MODE_DECRYPT: u32 = 2;

fn hex(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

fn rd(a: &Aes, offset: u64) -> u32 {
    let mut b = [0u8; 4];
    a.shared
        .read(offset, &mut b, MemAttrs::DEFAULT)
        .expect("a word read");
    u32::from_le_bytes(b)
}

fn wr(a: &Aes, offset: u64, value: u32) {
    a.shared
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write");
}

fn be(b: &[u8]) -> u32 {
    u32::from_be_bytes([b[0], b[1], b[2], b[3]])
}

/// The key into `KEYR0..`: the last register takes the first bytes.
fn load_key(a: &Aes, key: &[u8]) {
    let n = key.len() / 4;
    for i in 0..n {
        let reg = if i < 4 {
            KEYR0 + 4 * i as u64
        } else {
            KEYR4 + 4 * (i as u64 - 4)
        };
        wr(a, reg, be(&key[(n - 1 - i) * 4..]));
    }
}

fn load_iv(a: &Aes, iv: &[u8; 16]) {
    for i in 0..4 {
        wr(a, IVR0 + 4 * i as u64, be(&iv[(3 - i as usize) * 4..]));
    }
}

/// One block in, most significant word first, `DATATYPE` none.
fn put(a: &Aes, block: &[u8]) {
    let mut b = [0u8; 16];
    b[..block.len()].copy_from_slice(block);
    for i in 0..4 {
        wr(a, DINR, be(&b[i * 4..]));
    }
}

fn get(a: &Aes) -> [u8; 16] {
    let mut b = [0u8; 16];
    for i in 0..4 {
        b[i * 4..i * 4 + 4].copy_from_slice(&rd(a, DOUTR).to_be_bytes());
    }
    b
}

fn chmod(c: u32) -> u32 {
    ((c & 3) << 5) | if c & 4 != 0 { CR_CHMOD_HIGH } else { 0 }
}

fn keysize(key: &[u8]) -> u32 {
    if key.len() == 32 { CR_KEYSIZE } else { 0 }
}

fn wait_ccf(a: &Aes) {
    assert_eq!(rd(a, SR) & SR_CCF, SR_CCF, "CCF");
    let cr = rd(a, CR);
    wr(a, CR, cr | CR_CCFC);
    assert_eq!(rd(a, SR) & SR_CCF, 0, "CCFC clears it");
}

/// ECB, CBC or CTR over whole blocks, one way.
fn simple(c: u32, mode: u32, key: &[u8], iv: &[u8; 16], data: &[u8]) -> Vec<u8> {
    let a = Aes::build();
    load_key(&a, key);
    load_iv(&a, iv);
    let base = chmod(c) | keysize(key);
    if mode == MODE_DECRYPT && c != CHMOD_CTR {
        // RM0432's Mode 2, then Mode 3.
        wr(&a, CR, base | (MODE_DERIVE << CR_MODE_SHIFT) | CR_EN);
        assert_eq!(rd(&a, CR) & CR_EN, 0, "EN falls after the derivation");
        wait_ccf(&a);
    }
    wr(&a, CR, base | (mode << CR_MODE_SHIFT) | CR_EN);
    let mut out = Vec::new();
    for block in data.chunks(16) {
        put(&a, block);
        wait_ccf(&a);
        out.extend_from_slice(&get(&a));
    }
    out
}

#[test]
fn fips_197_appendix_c_both_ways_with_128_and_256_bit_keys() {
    let pt = hex("00112233445566778899aabbccddeeff");
    for (key, ct) in [
        (
            "000102030405060708090a0b0c0d0e0f",
            "69c4e0d86a7b0430d8cdb78070b4c55a",
        ),
        (
            "000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f",
            "8ea2b7ca516745bfeafc49904b496089",
        ),
    ] {
        let key = hex(key);
        assert_eq!(
            simple(CHMOD_ECB, MODE_ENCRYPT, &key, &[0; 16], &pt),
            hex(ct)
        );
        assert_eq!(
            simple(CHMOD_ECB, MODE_DECRYPT, &key, &[0; 16], &hex(ct)),
            pt
        );
    }
}

const SP38A_KEY: &str = "2b7e151628aed2a6abf7158809cf4f3c";
const SP38A_PT: &str = "6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e51";

#[test]
fn sp_800_38a_f_2_1_cbc_and_its_iv_chains() {
    let iv: [u8; 16] = core::array::from_fn(|i| i as u8);
    let ct = hex("7649abac8119b246cee98e9b12e9197d5086cb9b507219ee95db113a917678b2");
    let key = hex(SP38A_KEY);
    assert_eq!(
        simple(CHMOD_CBC, MODE_ENCRYPT, &key, &iv, &hex(SP38A_PT)),
        ct
    );
    assert_eq!(
        simple(CHMOD_CBC, MODE_DECRYPT, &key, &iv, &ct),
        hex(SP38A_PT)
    );
}

#[test]
fn sp_800_38a_f_5_ctr_with_128_and_256_bit_keys() {
    let ctr: [u8; 16] = hex("f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff").try_into().unwrap();
    for (key, ct) in [
        (
            SP38A_KEY,
            "874d6191b620e3261bef6864990db6ce9806f66b7970fdff8617187bb9fffdff",
        ),
        (
            "603deb1015ca71be2b73aef0857d77811f352c073b6108d72d9810a30914dff4",
            "601ec313775789a5b7a7f504bbf3d228f443e3ca4d62b59aca84e990cacaf5c5",
        ),
    ] {
        let key = hex(key);
        assert_eq!(
            simple(CHMOD_CTR, MODE_ENCRYPT, &key, &ctr, &hex(SP38A_PT)),
            hex(ct)
        );
        assert_eq!(
            simple(CHMOD_CTR, MODE_DECRYPT, &key, &ctr, &hex(ct)),
            hex(SP38A_PT)
        );
    }
}

/// GCM (or GMAC, with no payload) through the four phases: the output and
/// the tag.
fn gcm(key: &[u8], iv: &[u8], aad: &[u8], data: &[u8], decrypt: bool) -> (Vec<u8>, [u8; 16]) {
    let a = Aes::build();
    load_key(&a, key);
    let mut j = [0u8; 16];
    j[..12].copy_from_slice(iv);
    j[15] = 2;
    load_iv(&a, &j);
    let mode = if decrypt { MODE_DECRYPT } else { MODE_ENCRYPT };
    let base = chmod(CHMOD_GCM) | keysize(key) | (mode << CR_MODE_SHIFT);
    wr(&a, CR, base | CR_EN);
    assert_eq!(rd(&a, CR) & CR_EN, 0, "the init phase clears EN");
    wait_ccf(&a);
    let mut on = false;
    if !aad.is_empty() {
        wr(&a, CR, base | (PHASE_HEADER << CR_GCMPH_SHIFT) | CR_EN);
        on = true;
        for block in aad.chunks(16) {
            put(&a, block);
            wait_ccf(&a);
            assert_eq!(rd(&a, DOUTR), 0, "nothing to read in the header phase");
            assert_eq!(rd(&a, SR) & SR_RDERR, SR_RDERR);
            let cr = rd(&a, CR);
            wr(&a, CR, cr | CR_ERRC);
        }
    }
    let mut out = Vec::new();
    if !data.is_empty() {
        let payload = base | (PHASE_PAYLOAD << CR_GCMPH_SHIFT) | CR_EN;
        wr(&a, CR, payload);
        if !on {
            assert_eq!(rd(&a, CR) & CR_EN, CR_EN);
        }
        on = true;
        for block in data.chunks(16) {
            let pad = 16 - block.len() as u32;
            wr(&a, CR, payload | (pad << CR_NPBLB_SHIFT));
            put(&a, block);
            wait_ccf(&a);
            let got = get(&a);
            assert!(got[block.len()..].iter().all(|&b| b == 0), "NPBLB zeroes");
            out.extend_from_slice(&got[..block.len()]);
        }
    }
    let _ = on;
    wr(&a, CR, base | (PHASE_FINAL << CR_GCMPH_SHIFT) | CR_EN);
    let mut len = [0u8; 16];
    len[..8].copy_from_slice(&(aad.len() as u64 * 8).to_be_bytes());
    len[8..].copy_from_slice(&(data.len() as u64 * 8).to_be_bytes());
    put(&a, &len);
    wait_ccf(&a);
    (out, get(&a))
}

const GCM4_KEY: &str = "feffe9928665731c6d6a8f9467308308";
const GCM4_IV: &str = "cafebabefacedbaddecaf888";
const GCM4_PT: &str = "d9313225f88406e5a55909c5aff5269a86a7a9531534f7da2e4c303d8a318a721c3c0c95956809532fcf0e2449a6b525b16aedf5aa0de657ba637b39";
const GCM4_AAD: &str = "feedfacedeadbeeffeedfacedeadbeefabaddad2";
const GCM4_CT: &str = "42831ec2217774244b7221b784d0d49ce3aa212f2c02a4e035c17e2329aca12e21d514b25466931c7d8f6a5aac84aa051ba30b396a0aac973d58e091";
const GCM4_TAG: &str = "5bc94fbc3221a5db94fae95ae7121a47";

#[test]
fn gcm_test_case_4_partial_blocks_both_ways() {
    let (ct, tag) = gcm(
        &hex(GCM4_KEY),
        &hex(GCM4_IV),
        &hex(GCM4_AAD),
        &hex(GCM4_PT),
        false,
    );
    assert_eq!(ct, hex(GCM4_CT));
    assert_eq!(tag.to_vec(), hex(GCM4_TAG));
    let (pt, tag) = gcm(
        &hex(GCM4_KEY),
        &hex(GCM4_IV),
        &hex(GCM4_AAD),
        &hex(GCM4_CT),
        true,
    );
    assert_eq!(pt, hex(GCM4_PT));
    assert_eq!(
        tag.to_vec(),
        hex(GCM4_TAG),
        "the same tag over the ciphertext"
    );
}

#[test]
fn gmac_cavp_vector_is_gcm_with_no_payload() {
    // CAVP gcmEncryptExtIV128, PTlen 0, AADlen 128, Count 0.
    let (out, tag) = gcm(
        &hex("77be63708971c4e240d1cb79e8d77feb"),
        &hex("e0e00f19fed7ba0136a797f3"),
        &hex("7a43ec1d9c0a5a78a0b16533a6213cab"),
        &[],
        false,
    );
    assert!(out.is_empty());
    assert_eq!(tag.to_vec(), hex("209fcc8d3675ed938e9c7166709dd946"));
}

/// CCM as SP 800-38C §A.2 formats it: `B0` into the IV registers, the
/// associated data with its two-byte length prefix, the payload; then the
/// full 16-byte tag, of which the first `t` bytes are the MAC.
fn ccm(
    key: &[u8],
    nonce: &[u8],
    aad: &[u8],
    data: &[u8],
    t: usize,
    decrypt: bool,
) -> (Vec<u8>, Vec<u8>) {
    let a = Aes::build();
    load_key(&a, key);
    let q = 15 - nonce.len();
    let mut b0 = [0u8; 16];
    b0[0] = (u8::from(!aad.is_empty()) << 6) | ((((t - 2) / 2) as u8) << 3) | (q as u8 - 1);
    b0[1..1 + nonce.len()].copy_from_slice(nonce);
    let len = (data.len() as u64).to_be_bytes();
    b0[16 - q..].copy_from_slice(&len[8 - q..]);
    load_iv(&a, &b0);
    let mode = if decrypt { MODE_DECRYPT } else { MODE_ENCRYPT };
    let base = chmod(CHMOD_CCM) | keysize(key) | (mode << CR_MODE_SHIFT);
    wr(&a, CR, base | CR_EN);
    assert_eq!(rd(&a, CR) & CR_EN, 0);
    wait_ccf(&a);
    if !aad.is_empty() {
        let mut formatted = Vec::new();
        formatted.extend_from_slice(&(aad.len() as u16).to_be_bytes());
        formatted.extend_from_slice(aad);
        while formatted.len() % 16 != 0 {
            formatted.push(0);
        }
        wr(&a, CR, base | (PHASE_HEADER << CR_GCMPH_SHIFT) | CR_EN);
        for block in formatted.chunks(16) {
            put(&a, block);
            wait_ccf(&a);
        }
    }
    let payload = base | (PHASE_PAYLOAD << CR_GCMPH_SHIFT) | CR_EN;
    let mut out = Vec::new();
    for block in data.chunks(16) {
        let pad = 16 - block.len() as u32;
        wr(&a, CR, payload | (pad << CR_NPBLB_SHIFT));
        put(&a, block);
        wait_ccf(&a);
        out.extend_from_slice(&get(&a)[..block.len()]);
    }
    wr(&a, CR, base | (PHASE_FINAL << CR_GCMPH_SHIFT) | CR_EN);
    wait_ccf(&a);
    (out, get(&a)[..t].to_vec())
}

#[test]
fn sp_800_38c_appendix_c_examples_1_and_2_both_ways() {
    let key = hex("404142434445464748494a4b4c4d4e4f");
    for (nonce, aad, pt, ct, tag) in [
        (
            "10111213141516",
            "0001020304050607",
            "20212223",
            "7162015b",
            "4dac255d",
        ),
        (
            "1011121314151617",
            "000102030405060708090a0b0c0d0e0f",
            "202122232425262728292a2b2c2d2e2f",
            "d2a1f0e051ea5f62081a7792073d593d",
            "1fc64fbfaccd",
        ),
    ] {
        let t = tag.len() / 2;
        let (c, tg) = ccm(&key, &hex(nonce), &hex(aad), &hex(pt), t, false);
        assert_eq!((c, tg), (hex(ct), hex(tag)), "encrypt {nonce}");
        let (p, tg) = ccm(&key, &hex(nonce), &hex(aad), &hex(ct), t, true);
        assert_eq!((p, tg), (hex(pt), hex(tag)), "decrypt {nonce}");
    }
}

#[test]
fn a_ccm_final_phase_takes_and_ignores_a_counter_block_written_back() {
    let a = Aes::build();
    load_key(&a, &hex("404142434445464748494a4b4c4d4e4f"));
    // B0 for a 16-byte tag, a 7-byte nonce and nothing to authenticate, as
    // `ccm` formats it.
    let nonce = hex("11000000000000");
    let mut b0 = [0u8; 16];
    b0[0] = (7 << 3) | 7;
    b0[1] = 0x11;
    load_iv(&a, &b0);
    let base = chmod(CHMOD_CCM);
    wr(&a, CR, base | CR_EN);
    wait_ccf(&a);
    wr(&a, CR, base | (PHASE_FINAL << CR_GCMPH_SHIFT) | CR_EN);
    put(&a, &[0; 16]);
    assert_eq!(rd(&a, SR) & SR_WRERR, 0);
    let tag = get(&a);
    let key = hex("404142434445464748494a4b4c4d4e4f");
    assert_eq!(tag.to_vec(), ccm(&key, &nonce, &[], &[], 16, false).1);
}

#[test]
fn datatype_byte_swap_takes_little_endian_memory_words() {
    // `DATATYPE = 10`: the words a little-endian core loads from memory.
    let a = Aes::build();
    load_key(&a, &hex("000102030405060708090a0b0c0d0e0f"));
    wr(&a, CR, (2 << CR_DATATYPE_SHIFT) | CR_EN);
    let pt = hex("00112233445566778899aabbccddeeff");
    for c in pt.chunks(4) {
        wr(&a, DINR, u32::from_le_bytes([c[0], c[1], c[2], c[3]]));
    }
    let mut out = Vec::new();
    for _ in 0..4 {
        out.extend_from_slice(&rd(&a, DOUTR).to_le_bytes());
    }
    assert_eq!(out, hex("69c4e0d86a7b0430d8cdb78070b4c55a"));
}

#[test]
fn rderr_and_wrerr_raise_the_error_interrupt_and_errc_clears_them() {
    let a = Aes::build();
    wr(&a, CR, CR_EN | CR_ERRIE | CR_CCFIE);
    assert_eq!(rd(&a, DOUTR), 0);
    assert_eq!(rd(&a, SR) & SR_RDERR, SR_RDERR);
    assert!(a.shared.state.lock().irq());
    for _ in 0..4 {
        wr(&a, DINR, 0);
    }
    wr(&a, DINR, 0);
    assert_eq!(rd(&a, SR), SR_CCF | SR_RDERR | SR_WRERR);
    wr(&a, CR, CR_EN | CR_ERRC | CR_CCFC);
    assert_eq!(rd(&a, SR), 0);
    assert!(!a.shared.state.lock().irq());
    assert_eq!(rd(&a, CR) & (CR_ERRC | CR_CCFC), 0, "actions, not storage");
}

#[test]
fn the_dma_requests_follow_the_data_phases() {
    let a = Aes::build();
    assert_eq!(a.dma_requesting(), (false, false));
    wr(&a, CR, CR_EN | CR_DMAINEN | CR_DMAOUTEN);
    assert_eq!(a.dma_requesting(), (true, false));
    for _ in 0..4 {
        wr(&a, DINR, 0);
    }
    assert_eq!(a.dma_requesting(), (false, true));
    for _ in 0..4 {
        let _ = rd(&a, DOUTR);
    }
    assert_eq!(a.dma_requesting(), (true, false));
    // A GCM init phase takes no data.
    wr(&a, CR, 0);
    wr(&a, CR, chmod(CHMOD_GCM) | CR_DMAINEN);
    assert_eq!(a.dma_requesting(), (false, false));
}

#[test]
fn a_debug_read_of_doutr_moves_nothing_and_a_debug_write_is_refused() {
    let a = Aes::build();
    load_key(&a, &hex("000102030405060708090a0b0c0d0e0f"));
    wr(&a, CR, CR_EN);
    put(&a, &hex("00112233445566778899aabbccddeeff"));
    let mut b = [0u8; 4];
    a.shared.read(DOUTR, &mut b, MemAttrs::DEBUG).unwrap();
    assert_eq!(u32::from_le_bytes(b), 0x69c4_e0d8);
    assert_eq!(a.shared.state.lock().dout_left, 4);
    assert!(a.shared.write(CR, &[0; 4], MemAttrs::DEBUG).is_err());
    assert_eq!(get(&a).to_vec(), hex("69c4e0d86a7b0430d8cdb78070b4c55a"));
    // And a narrow access is a bus error.
    assert!(a.shared.read(SR, &mut [0u8; 2], MemAttrs::DEFAULT).is_err());
}

fn save(a: &Aes) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("aes", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("aes", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(a, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(a: &Aes, bytes: &[u8]) {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("aes", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(a, &mut chunk.reader()).unwrap();
}

#[test]
fn a_gcm_message_saved_mid_payload_finishes_identically_after_a_load() {
    // GCM test case 4 up to the second payload block, saved, restored into a
    // fresh device, and finished there: the state hashes and the tag agree.
    let a = Aes::build();
    load_key(&a, &hex(GCM4_KEY));
    let mut j = [0u8; 16];
    j[..12].copy_from_slice(&hex(GCM4_IV));
    j[15] = 2;
    load_iv(&a, &j);
    let base = chmod(CHMOD_GCM);
    wr(&a, CR, base | CR_EN);
    wait_ccf(&a);
    wr(&a, CR, base | (PHASE_HEADER << CR_GCMPH_SHIFT) | CR_EN);
    for block in hex(GCM4_AAD).chunks(16) {
        put(&a, block);
        wait_ccf(&a);
    }
    let payload = base | (PHASE_PAYLOAD << CR_GCMPH_SHIFT) | CR_EN;
    wr(&a, CR, payload);
    let pt = hex(GCM4_PT);
    put(&a, &pt[..16]);
    let _ = get(&a);
    // Mid-block: two words of the second block in.
    wr(&a, DINR, be(&pt[16..]));
    wr(&a, DINR, be(&pt[20..]));
    wr(&a, SUSP0R + 4, 0x1234_5678);
    let bytes = save(&a);
    let b = Aes::build();
    restore(&b, &bytes);
    assert_eq!(save(&b), bytes, "identical state");
    let restored = b.shared.state.lock().clone();
    assert_eq!(restored, *a.shared.state.lock());
    for dev in [&a, &b] {
        wr(dev, DINR, be(&pt[24..]));
        wr(dev, DINR, be(&pt[28..]));
        let _ = get(dev);
        put(dev, &pt[32..48]);
        let _ = get(dev);
        wr(dev, CR, payload | (4 << CR_NPBLB_SHIFT));
        put(dev, &pt[48..]);
        let _ = get(dev);
        wr(dev, CR, base | (PHASE_FINAL << CR_GCMPH_SHIFT) | CR_EN);
        let mut len = [0u8; 16];
        len[7] = 20 * 8;
        len[8..].copy_from_slice(&(60u64 * 8).to_be_bytes());
        put(dev, &len);
        assert_eq!(get(dev).to_vec(), hex(GCM4_TAG));
    }
    assert_eq!(save(&a), save(&b));
}

#[test]
fn a_reset_and_the_rcc_reset_put_everything_back() {
    let a = Aes::build();
    load_key(&a, &hex("000102030405060708090a0b0c0d0e0f"));
    wr(&a, CR, CR_EN);
    Device::reset(&a, ResetKind::Warm);
    assert_eq!(*a.shared.state.lock(), State::reset());
    wr(&a, IVR0, 7);
    a.shared.gate_reset();
    assert_eq!(rd(&a, IVR0), 0);
}
