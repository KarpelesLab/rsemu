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
