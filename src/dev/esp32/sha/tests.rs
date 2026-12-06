use super::*;
use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};
use alloc::vec::Vec;

/// FIPS 180-4 padding of `msg`, for a `block`-byte algorithm.
fn pad(msg: &[u8], block: usize) -> Vec<u8> {
    let len_field = block / 8;
    let mut m = msg.to_vec();
    m.push(0x80);
    while m.len() % block != block - len_field {
        m.push(0);
    }
    let bits = (msg.len() as u128) * 8;
    m.extend_from_slice(&bits.to_be_bytes()[16 - len_field..]);
    m
}

/// Hash `msg` on an ESP32 with control group `group`, returning the
/// digest as bytes.
fn esp32_hash(sha: &Sha, group: u32, msg: &[u8], out_words: usize) -> Vec<u8> {
    let wide = group >= 2;
    let blk = if wide { 128 } else { 64 };
    let ctl = ESP32_SHA1_START + 0x10 * group;
    for (n, chunk) in pad(msg, blk).chunks(blk).enumerate() {
        for (i, w) in chunk.chunks(4).enumerate() {
            let v = u32::from_be_bytes([w[0], w[1], w[2], w[3]]);
            sha.regs.write(ESP32_TEXT + 4 * i as u32, v, !0);
        }
        let op = if n == 0 { 0 } else { 4 };
        sha.regs.write(ctl + op, 1, !0);
        assert_eq!(sha.peek(ctl + 0xc), 0, "never busy");
    }
    sha.regs.write(ctl + 8, 1, !0);
    (0..out_words)
        .flat_map(|i| sha.peek(ESP32_TEXT + 4 * i as u32).to_be_bytes())
        .collect()
}

/// Hash `msg` on an S3 in `mode`, returning `SHA_H` as bytes.
fn s3_hash(sha: &Sha, mode: u32, msg: &[u8], out_bytes: usize) -> Vec<u8> {
    let blk = if Alg::from_mode(mode).wide() { 128 } else { 64 };
    sha.regs.write(S3_MODE, mode, !0);
    for (n, chunk) in pad(msg, blk).chunks(blk).enumerate() {
        for (i, w) in chunk.chunks(4).enumerate() {
            let v = u32::from_le_bytes([w[0], w[1], w[2], w[3]]);
            sha.regs.write(S3_M + 4 * i as u32, v, !0);
        }
        let reg = if n == 0 && mode != 7 {
            S3_START
        } else {
            S3_CONTINUE
        };
        sha.regs.write(reg, 1, !0);
    }
    (0..16)
        .flat_map(|i| sha.peek(S3_H + 4 * i).to_le_bytes())
        .take(out_bytes)
        .collect()
}

fn hex(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

const ABC: &[u8] = b"abc";
const TWO_BLOCK: &[u8] = b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
const TWO_BLOCK_WIDE: &[u8] = b"abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmnoijklmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu";

#[test]
fn esp32_matches_the_fips_180_examples() {
    let sha = Sha::for_chip(Chip::Esp32);
    // FIPS 180-4 examples (NIST CSRC "SHA_All" example values).
    assert_eq!(
        esp32_hash(&sha, 0, ABC, 5),
        hex("a9993e364706816aba3e25717850c26c9cd0d89d")
    );
    assert_eq!(
        esp32_hash(&sha, 1, TWO_BLOCK, 8),
        hex("248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1")
    );
    assert_eq!(
        esp32_hash(&sha, 2, ABC, 12),
        hex(
            "cb00753f45a35e8bb5a03d699ac65007272c32ab0eded1631a8b605a43ff5bed\
                 8086072ba1e7cc2358baeca134c825a7"
        )
    );
    assert_eq!(
        esp32_hash(&sha, 3, TWO_BLOCK_WIDE, 16),
        hex(
            "8e959b75dae313da8cf4f72814fc143f8f7779c6eb9f7fa17299aeadb6889018\
                 501d289e4900f7e4331b99dec4b5433ac7d329eeb6dd26545e96e55b874be909"
        )
    );
}

#[test]
fn esp32_engines_are_independent() {
    let sha = Sha::for_chip(Chip::Esp32);
    // Start a SHA-256, run a whole SHA-1 in between, finish the SHA-256.
    let long: Vec<u8> = (0..200u32).map(|i| i as u8).collect();
    let padded = pad(&long, 64);
    let write_block = |chunk: &[u8]| {
        for (i, w) in chunk.chunks(4).enumerate() {
            let v = u32::from_be_bytes([w[0], w[1], w[2], w[3]]);
            sha.regs.write(4 * i as u32, v, !0);
        }
    };
    write_block(&padded[..64]);
    sha.regs.write(0x90, 1, !0);
    let one = esp32_hash(&sha, 0, ABC, 5);
    assert_eq!(one, purecrypto::hash::sha1(ABC));
    for chunk in padded[64..].chunks(64) {
        write_block(chunk);
        sha.regs.write(0x94, 1, !0);
    }
    sha.regs.write(0x98, 1, !0);
    let got: Vec<u8> = (0..8).flat_map(|i| sha.peek(4 * i).to_be_bytes()).collect();
    assert_eq!(got, purecrypto::hash::sha256(&long));
}

#[test]
fn s3_matches_purecrypto_in_every_fixed_mode() {
    use purecrypto::hash as h;
    let sha = Sha::for_chip(Chip::Esp32S3);
    let msg: Vec<u8> = (0..300u32).map(|i| (i * 7) as u8).collect();
    assert_eq!(s3_hash(&sha, 0, &msg, 20), h::sha1(&msg));
    assert_eq!(s3_hash(&sha, 1, &msg, 28), h::sha224(&msg));
    assert_eq!(s3_hash(&sha, 2, &msg, 32), h::sha256(&msg));
    assert_eq!(s3_hash(&sha, 3, &msg, 48), h::sha384(&msg));
    assert_eq!(s3_hash(&sha, 4, &msg, 64), h::sha512(&msg));
    assert_eq!(s3_hash(&sha, 5, &msg, 28), h::sha512_224(&msg));
    assert_eq!(s3_hash(&sha, 6, &msg, 32), h::sha512_256(&msg));
    assert_eq!(
        s3_hash(&sha, 2, ABC, 32),
        hex("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad")
    );
}

/// The `t_string`/`t_length` pair for t, per §18.4.1.3.
fn t_regs(t: u32) -> (u32, u32) {
    let digits: Vec<u8> = alloc::format!("{t}").into_bytes();
    let mut s = [0u8; 4];
    s[..digits.len()].copy_from_slice(&digits);
    s[digits.len()] = 0x80;
    (u32::from_be_bytes(s), 64 + 8 * digits.len() as u32)
}

#[test]
fn s3_sha512_t_derives_the_standard_initial_values() {
    let sha = Sha::for_chip(Chip::Esp32S3);
    // The TRM's own examples of t_string.
    assert_eq!(t_regs(8), (0x3880_0000, 0x48));
    assert_eq!(t_regs(56), (0x3536_8000, 0x50));
    assert_eq!(t_regs(231), (0x3233_3180, 0x58));
    // t = 224 and 256 must yield FIPS 180-4's §5.3.6 constants.
    for (t, alg) in [(224, Alg::Sha512_224), (256, Alg::Sha512_256)] {
        let (string, len) = t_regs(t);
        sha.regs.write(S3_MODE, 7, !0);
        sha.regs.write(S3_T_STRING, string, !0);
        sha.regs.write(S3_T_LENGTH, len, !0);
        sha.regs.write(S3_START, 1, !0);
        assert_eq!(sha.regs.state.lock().s3_state(Alg::Sha512T), alg.iv());
    }
    // And a whole SHA-512/256 through mode 7 matches mode 6.
    let (string, len) = t_regs(256);
    sha.regs.write(S3_T_STRING, string, !0);
    sha.regs.write(S3_T_LENGTH, len, !0);
    sha.regs.write(S3_MODE, 7, !0);
    sha.regs.write(S3_START, 1, !0);
    let got = s3_hash(&sha, 7, ABC, 32);
    assert_eq!(got, purecrypto::hash::sha512_256(ABC));
}

#[test]
fn s3_registers_reset_and_store() {
    let sha = Sha::for_chip(Chip::Esp32S3);
    let irq = Probe::new();
    sha.connect("irq", probe_wire(&irq)).unwrap();
    sha.announce("");
    assert_eq!(sha.peek(S3_DATE), S3_DATE_RESET);
    assert_eq!(sha.peek(S3_BUSY), 0);
    sha.regs.write(S3_MODE, 0xff, 0xff);
    assert_eq!(sha.peek(S3_MODE), 7);
    // Narrow writes merge into the word.
    sha.regs.write(S3_M, 0xab00, 0xff00);
    assert_eq!(sha.peek(S3_M), 0xab00);
    // DMA-SHA is not modelled: it starts nothing and raises nothing.
    sha.regs.write(S3_INT_ENA, 1, !0);
    sha.regs.write(S3_DMA_START, 1, !0);
    assert!(!irq.high());
    assert_eq!(sha.peek(S3_H), 0);
}

#[test]
fn esp32_writes_past_the_control_groups_do_nothing() {
    let sha = Sha::for_chip(Chip::Esp32);
    for off in (0xc0..0x100).step_by(4) {
        sha.regs.write(off, 1, !0);
    }
    assert_eq!(sha.peek(0xc0), 0);
}

#[test]
fn a_snapshot_round_trips() {
    for chip in [Chip::Esp32, Chip::Esp32S3] {
        let sha = Sha::for_chip(chip);
        for i in 0..32 {
            sha.regs
                .write(0x80 * u32::from(chip == Chip::Esp32S3) + 4 * i, i, !0);
        }
        if chip == Chip::Esp32 {
            sha.regs.write(0xb0, 1, !0);
        } else {
            sha.regs.write(S3_MODE, 4, !0);
            sha.regs.write(S3_START, 1, !0);
        }
        let restored = Sha::for_chip(chip);
        snapshot_round_trip(&sha, &restored, CLASS_NAME, STATE_VERSION);
        let want = sha.regs.state.lock().clone();
        assert_eq!(*restored.regs.state.lock(), want);
    }
}
