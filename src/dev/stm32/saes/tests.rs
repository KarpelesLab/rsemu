//! `st.saes` driven through its registers, against the published vectors.

use super::*;
use alloc::vec::Vec;

use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn secure() -> MemAttrs {
    MemAttrs::DEFAULT.with_secure(true).with_privileged(true)
}

fn non_secure() -> MemAttrs {
    MemAttrs::DEFAULT.with_secure(false).with_privileged(true)
}

fn rd(s: &Saes, offset: u64) -> u32 {
    rd_as(s, offset, secure())
}

fn rd_as(s: &Saes, offset: u64, attrs: MemAttrs) -> u32 {
    let mut b = [0u8; 4];
    s.shared.read(offset, &mut b, attrs).expect("a word read");
    u32::from_le_bytes(b)
}

fn wr(s: &Saes, offset: u64, value: u32) {
    wr_as(s, offset, value, secure());
}

fn wr_as(s: &Saes, offset: u64, value: u32, attrs: MemAttrs) {
    s.shared
        .write(offset, &value.to_le_bytes(), attrs)
        .expect("a word write");
}

/// Hex to bytes.
fn hex(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

/// A key's bytes into `KEYRx`, as Table 480 lays them out: the last
/// register written is `KEYR0`, `KEY[31:0]`... written in ascending order.
fn load_key(s: &Saes, key: &[u8]) {
    let n = key.len() / 4;
    for i in 0..n {
        // KEYR i holds key bytes from the end.
        let at = (n - 1 - i) * 4;
        let w = u32::from_be_bytes([key[at], key[at + 1], key[at + 2], key[at + 3]]);
        let off = if i < 4 {
            KEYR0 + 4 * i as u64
        } else {
            KEYR4 + 4 * (i as u64 - 4)
        };
        wr(s, off, w);
    }
}

fn load_iv(s: &Saes, iv: &[u8]) {
    for i in 0..4 {
        let at = (3 - i) * 4;
        wr(
            s,
            IVR0 + 4 * i as u64,
            u32::from_be_bytes([iv[at], iv[at + 1], iv[at + 2], iv[at + 3]]),
        );
    }
}

/// Feed one block (four words, MSB first) and read the result.
fn block(s: &Saes, data: &[u8]) -> Vec<u8> {
    for i in 0..4 {
        let w = u32::from_be_bytes([
            data[i * 4],
            data[i * 4 + 1],
            data[i * 4 + 2],
            data[i * 4 + 3],
        ]);
        wr(s, DINR, w);
    }
    assert_ne!(rd(s, SR) & SR_CCF, 0, "CCF after the fourth word");
    let mut out = Vec::new();
    for _ in 0..4 {
        out.extend_from_slice(&rd(s, DOUTR).to_be_bytes());
    }
    wr(s, ICR, IS_CCF);
    out
}

const MODE1: u32 = 0;
const MODE2: u32 = 1 << CR_MODE_SHIFT;
const MODE3: u32 = 2 << CR_MODE_SHIFT;
const CBC: u32 = 1 << 5;

#[test]
fn fips_197_aes_128_encrypts_and_decrypts() {
    // FIPS 197 Appendix C.1.
    let s = Saes::build(1);
    let key = hex("000102030405060708090a0b0c0d0e0f");
    let pt = hex("00112233445566778899aabbccddeeff");
    let ct = hex("69c4e0d86a7b0430d8cdb78070b4c55a");
    wr(&s, CR, MODE1);
    load_key(&s, &key);
    assert_ne!(rd(&s, SR) & SR_KEYVALID, 0);
    wr(&s, CR, MODE1 | CR_EN);
    assert_eq!(block(&s, &pt), ct);
    // Decryption: Mode 2 prepares the key, EN falls by itself, then Mode 3.
    wr(&s, CR, MODE2);
    wr(&s, CR, MODE2 | CR_EN);
    assert_ne!(rd(&s, SR) & SR_CCF, 0, "§50.4.5: CCF when the key is ready");
    assert_eq!(rd(&s, CR) & CR_EN, 0, "and EN cleared by hardware");
    wr(&s, ICR, IS_CCF);
    wr(&s, CR, MODE3);
    wr(&s, CR, MODE3 | CR_EN);
    assert_eq!(block(&s, &ct), pt);
}

#[test]
fn fips_197_aes_256() {
    // FIPS 197 Appendix C.3.
    let s = Saes::build(1);
    let key = hex("000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f");
    let pt = hex("00112233445566778899aabbccddeeff");
    let ct = hex("8ea2b7ca516745bfeafc49904b496089");
    wr(&s, CR, MODE1 | CR_KEYSIZE);
    load_key(&s, &key);
    wr(&s, CR, MODE1 | CR_KEYSIZE | CR_EN);
    assert_eq!(block(&s, &pt), ct);
}

#[test]
fn sp800_38a_cbc_aes_128_both_ways() {
    // SP 800-38A F.2.1 / F.2.2, the first two blocks.
    let key = hex("2b7e151628aed2a6abf7158809cf4f3c");
    let iv = hex("000102030405060708090a0b0c0d0e0f");
    let p1 = hex("6bc1bee22e409f96e93d7e117393172a");
    let p2 = hex("ae2d8a571e03ac9c9eb76fac45af8e51");
    let c1 = hex("7649abac8119b246cee98e9b12e9197d");
    let c2 = hex("5086cb9b507219ee95db113a917678b2");
    let s = Saes::build(1);
    wr(&s, CR, MODE1 | CBC);
    load_key(&s, &key);
    load_iv(&s, &iv);
    wr(&s, CR, MODE1 | CBC | CR_EN);
    assert_eq!(block(&s, &p1), c1);
    // The IV registers read back the chaining value: C1.
    assert_eq!(
        rd(&s, IVR0 + 12).to_be_bytes(),
        [c1[0], c1[1], c1[2], c1[3]]
    );
    assert_eq!(block(&s, &p2), c2);
    wr(&s, CR, MODE2 | CBC);
    wr(&s, CR, MODE2 | CBC | CR_EN);
    wr(&s, ICR, IS_CCF);
    wr(&s, CR, MODE3 | CBC);
    load_iv(&s, &iv);
    wr(&s, CR, MODE3 | CBC | CR_EN);
    assert_eq!(block(&s, &c1), p1);
    assert_eq!(block(&s, &c2), p2);
}

#[test]
fn datatype_swaps_the_data_and_not_the_key() {
    // Byte swapping (DATATYPE = 10): little-endian memory words go in as
    // they are and the block is the bytes in memory order.
    let s = Saes::build(1);
    let key = hex("000102030405060708090a0b0c0d0e0f");
    let pt = hex("00112233445566778899aabbccddeeff");
    let ct = hex("69c4e0d86a7b0430d8cdb78070b4c55a");
    let byte = 2 << CR_DATATYPE_SHIFT;
    wr(&s, CR, MODE1 | byte);
    load_key(&s, &key);
    wr(&s, CR, MODE1 | byte | CR_EN);
    for chunk in pt.chunks(4) {
        wr(
            &s,
            DINR,
            u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]),
        );
    }
    let mut out = Vec::new();
    for _ in 0..4 {
        out.extend_from_slice(&rd(&s, DOUTR).to_le_bytes());
    }
    assert_eq!(out, ct);
}

#[test]
fn a_key_is_written_in_order_or_it_is_a_key_error() {
    let s = Saes::build(1);
    let key = hex("000102030405060708090a0b0c0d0e0f");
    // Descending is as good as ascending.
    for i in (0..4).rev() {
        let at = (3 - i) * 4;
        wr(
            &s,
            KEYR0 + 4 * i as u64,
            u32::from_be_bytes([key[at], key[at + 1], key[at + 2], key[at + 3]]),
        );
    }
    assert_ne!(rd(&s, SR) & SR_KEYVALID, 0);
    wr(&s, CR, CR_EN);
    assert_eq!(
        block(&s, &hex("00112233445566778899aabbccddeeff")),
        hex("69c4e0d86a7b0430d8cdb78070b4c55a")
    );
    // Out of order: KEIF, no key, and EN refuses to set.
    let s = Saes::build(1);
    wr(&s, KEYR0 + 4, 1);
    assert_ne!(rd(&s, ISR) & IS_KEIF, 0, "KEYR1 first is out of order");
    wr(&s, KEYR0, 0);
    wr(&s, KEYR0 + 4, 0);
    wr(&s, KEYR0 + 8, 0);
    wr(&s, KEYR0 + 12, 0);
    assert_eq!(rd(&s, SR) & SR_KEYVALID, 0, "not while KEIF stands");
    wr(&s, CR, CR_EN);
    assert_eq!(rd(&s, CR) & CR_EN, 0, "EN cannot be set without KEYVALID");
    wr(&s, ICR, IS_KEIF);
    for i in 0..4 {
        wr(&s, KEYR0 + 4 * i, 0);
    }
    assert_ne!(rd(&s, SR) & SR_KEYVALID, 0);
}

#[test]
fn unexpected_reads_and_writes_are_flagged() {
    let s = Saes::build(1);
    wr(
        &s,
        CR,
        MODE1 | (KEYSEL_TEST << CR_KEYSEL_SHIFT) | CR_KEYSIZE,
    );
    assert_ne!(rd(&s, SR) & SR_KEYVALID, 0, "the test key loads at once");
    wr(
        &s,
        CR,
        MODE1 | (KEYSEL_TEST << CR_KEYSEL_SHIFT) | CR_KEYSIZE | CR_EN,
    );
    wr(&s, IER, 0b10);
    assert_eq!(rd(&s, DOUTR), 0, "nothing to read yet");
    assert_eq!(rd(&s, SR) & (SR_RDERR | SR_WRERR), SR_RDERR);
    assert_ne!(rd(&s, ISR) & IS_RWEIF, 0);
    assert!(s.shared.state.lock().irq());
    for _ in 0..4 {
        wr(&s, DINR, 0);
    }
    wr(&s, DINR, 0);
    assert_ne!(rd(&s, SR) & SR_WRERR, 0, "a write while the result waits");
    wr(&s, ICR, IS_RWEIF);
    assert_eq!(rd(&s, SR) & (SR_RDERR | SR_WRERR), 0, "RWEIF clears both");
    // AES-256 of zero under 0xA5 * 32, against purecrypto directly.
    let mut expect = [0u8; 16];
    Aes256::new(&[0xa5; 32]).encrypt_block(&mut expect);
    let mut out = Vec::new();
    for _ in 0..4 {
        out.extend_from_slice(&rd(&s, DOUTR).to_be_bytes());
    }
    assert_eq!(out, expect);
}

#[test]
fn the_dhuk_is_stable_per_board_and_depends_on_its_context() {
    let encrypt_zero = |s: &Saes, attrs: MemAttrs| -> u32 {
        wr_as(s, CR, CR_IPRST, attrs);
        wr_as(s, CR, MODE1 | (KEYSEL_DHUK << CR_KEYSEL_SHIFT), attrs);
        wr_as(
            s,
            CR,
            MODE1 | (KEYSEL_DHUK << CR_KEYSEL_SHIFT) | CR_EN,
            attrs,
        );
        for _ in 0..4 {
            wr_as(s, DINR, 0, attrs);
        }
        rd_as(s, DOUTR, attrs)
    };
    let a = Saes::build(7);
    let b = Saes::build(7);
    let c = Saes::build(8);
    assert_eq!(
        encrypt_zero(&a, secure()),
        encrypt_zero(&b, secure()),
        "same seed"
    );
    assert_ne!(
        encrypt_zero(&a, secure()),
        encrypt_zero(&c, secure()),
        "another board"
    );
    assert_ne!(
        encrypt_zero(&a, secure()),
        encrypt_zero(&a, non_secure()),
        "a Non-secure SAES uses a Non-secure DHUK"
    );
    assert_ne!(
        encrypt_zero(&a, secure()),
        encrypt_zero(
            &a,
            MemAttrs::DEFAULT.with_secure(true).with_privileged(false)
        ),
        "and privilege is part of it"
    );
    let key = [0u32; 8];
    assert_eq!(a.shared.state.lock().key[4..], key[4..], "128 bits only");
}

#[test]
fn a_wrapped_key_unwraps_into_the_key_registers() {
    let s = Saes::build(3);
    let secret = hex("2b7e151628aed2a6abf7158809cf4f3c");
    let dhuk = KEYSEL_DHUK << CR_KEYSEL_SHIFT;
    let wrapped_mode = 1 << CR_KMOD_SHIFT;
    // Wrap: encrypt the key under the DHUK in Wrapped-key mode.
    wr(&s, CR, MODE1 | wrapped_mode | dhuk);
    assert_ne!(rd(&s, SR) & SR_KEYVALID, 0);
    wr(&s, CR, MODE1 | wrapped_mode | dhuk | CR_EN);
    let wrapped = block(&s, &secret);
    assert_ne!(wrapped, secret);
    // Unwrap: Mode 2 with the DHUK, then Mode 3 with the wrapped key in.
    wr(&s, CR, CR_IPRST);
    wr(&s, CR, MODE2 | wrapped_mode | dhuk);
    wr(&s, CR, MODE2 | wrapped_mode | dhuk | CR_EN);
    wr(&s, ICR, IS_CCF);
    wr(&s, CR, MODE3 | wrapped_mode | dhuk);
    wr(&s, CR, MODE3 | wrapped_mode | dhuk | CR_EN);
    for i in 0..4 {
        wr(
            &s,
            DINR,
            u32::from_be_bytes([
                wrapped[i * 4],
                wrapped[i * 4 + 1],
                wrapped[i * 4 + 2],
                wrapped[i * 4 + 3],
            ]),
        );
    }
    assert_ne!(rd(&s, SR) & SR_CCF, 0);
    assert_eq!(rd(&s, DOUTR), 0, "the result is not readable");
    assert_ne!(rd(&s, SR) & SR_RDERR, 0, "and trying is a read error");
    assert_eq!(
        rd(&s, CR) & CR_KEYSEL,
        0,
        "KEYSEL cleared: the unwrapped key is in use"
    );
    assert_ne!(rd(&s, SR) & SR_KEYVALID, 0);
    // Use it: SP 800-38A F.1.1's first ECB block under that key.
    wr(&s, ICR, IS_CCF | IS_RWEIF);
    wr(&s, CR, MODE1);
    wr(&s, CR, MODE1 | CR_EN);
    assert_eq!(
        block(&s, &hex("6bc1bee22e409f96e93d7e117393172a")),
        hex("3ad77bb40d7a3660a89ecaf32466ef97")
    );
}

#[cfg(feature = "dev-stm32-tamp")]
#[test]
fn the_boot_hardware_key_comes_from_tamp_until_a_tamper_erases_it() {
    let tamp = crate::dev::stm32::tamp::Tamp::build(true);
    let s = Saes::build(1);
    s.attach_secrets(Arc::clone(tamp.secrets()));
    let key = hex("000102030405060708090a0b0c0d0e0f");
    let tamp_regs = tamp.region("").unwrap();
    let crate::core::space::RegionKind::Io(ops) = tamp_regs.kind() else {
        unreachable!()
    };
    // BKP0R is KEY[31:0] (Table 480).
    for i in 0..4 {
        let at = (3 - i) * 4;
        let w = u32::from_be_bytes([key[at], key[at + 1], key[at + 2], key[at + 3]]);
        ops.write(0x100 + 4 * i as u64, &w.to_le_bytes(), secure())
            .unwrap();
    }
    ops.write(0x20, &(1u32 << 30).to_le_bytes(), secure())
        .unwrap(); // BHKLOCK
    let bhk = KEYSEL_BHK << CR_KEYSEL_SHIFT;
    wr(&s, CR, MODE1 | bhk);
    assert_ne!(rd(&s, SR) & SR_KEYVALID, 0, "the BHK loaded over its bus");
    wr(&s, CR, MODE1 | bhk | CR_EN);
    assert_eq!(
        block(&s, &hex("00112233445566778899aabbccddeeff")),
        hex("69c4e0d86a7b0430d8cdb78070b4c55a")
    );
    // The selected key is protected: a Non-secure access to CR is a key
    // error, and the key is gone.
    assert_eq!(rd_as(&s, CR, non_secure()) & CR_EN, 0);
    assert_ne!(rd(&s, ISR) & IS_KEIF, 0);
    assert_eq!(rd(&s, SR) & SR_KEYVALID, 0);
    wr(&s, ICR, IS_KEIF);
    // Reload it, then a confirmed tamper erases the device secrets.
    wr(&s, CR, MODE1 | bhk);
    assert_ne!(rd(&s, SR) & SR_KEYVALID, 0);
    ops.write(0x00, &1u32.to_le_bytes(), secure()).unwrap(); // TAMP1E
    tamp.set_input(0, true);
    assert_eq!(rd(&s, SR) & SR_KEYVALID, 0, "a tamper erases SAES's key");
    // While the flag stands the bus is blocked: KEIF.
    wr(&s, CR, MODE1);
    wr(&s, CR, MODE1 | bhk);
    assert_ne!(rd(&s, ISR) & IS_KEIF, 0);
}

#[test]
fn iprst_resets_everything_but_itself() {
    let s = Saes::build(1);
    wr(&s, CR, MODE1 | (KEYSEL_TEST << CR_KEYSEL_SHIFT));
    load_iv(&s, &[0x11; 16]);
    wr(&s, IER, 0xf);
    wr(&s, CR, CR_IPRST);
    assert_eq!(rd(&s, CR), CR_IPRST);
    assert_eq!(rd(&s, SR), 0);
    assert_eq!(rd(&s, IER), 0, "held in reset");
    wr(&s, IER, 1);
    assert_eq!(
        rd(&s, IER),
        0,
        "configuration writes wait for IPRST to clear"
    );
    wr(&s, CR, 0);
    wr(&s, IER, 1);
    assert_eq!(rd(&s, IER), 1);
}

#[test]
fn the_dma_requests_follow_the_phases() {
    let s = Saes::build(1);
    wr(&s, CR, MODE1 | (KEYSEL_TEST << CR_KEYSEL_SHIFT));
    assert_eq!(s.dma_requesting(), (false, false), "not enabled");
    let on = MODE1 | (KEYSEL_TEST << CR_KEYSEL_SHIFT) | CR_EN | CR_DMAINEN | CR_DMAOUTEN;
    wr(&s, CR, on);
    assert_eq!(s.dma_requesting(), (true, false), "the input phase");
    for _ in 0..4 {
        wr(&s, DINR, 0);
    }
    assert_eq!(s.dma_requesting(), (false, true), "the output phase");
    for _ in 0..4 {
        rd(&s, DOUTR);
    }
    assert_eq!(s.dma_requesting(), (true, false), "and the next input");
}

fn save(s: &Saes) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("saes", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("saes", CLASS.name, CLASS.version).unwrap();
        s.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn a_snapshot_mid_block_round_trips() {
    let s = Saes::build(1);
    wr(&s, CR, MODE1 | CBC);
    load_key(&s, &hex("2b7e151628aed2a6abf7158809cf4f3c"));
    load_iv(&s, &hex("000102030405060708090a0b0c0d0e0f"));
    wr(&s, CR, MODE1 | CBC | CR_EN);
    let p1 = hex("6bc1bee22e409f96e93d7e117393172a");
    for i in 0..2 {
        wr(
            &s,
            DINR,
            u32::from_be_bytes([p1[i * 4], p1[i * 4 + 1], p1[i * 4 + 2], p1[i * 4 + 3]]),
        );
    }
    let bytes = save(&s);
    let other = Saes::build(1);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("saes", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    assert_eq!(save(&other), bytes, "an identical state hash");
    for i in 2..4 {
        wr(
            &other,
            DINR,
            u32::from_be_bytes([p1[i * 4], p1[i * 4 + 1], p1[i * 4 + 2], p1[i * 4 + 3]]),
        );
    }
    let mut out = Vec::new();
    for _ in 0..4 {
        out.extend_from_slice(&rd(&other, DOUTR).to_be_bytes());
    }
    assert_eq!(
        out,
        hex("7649abac8119b246cee98e9b12e9197d"),
        "it finishes the block"
    );
}
