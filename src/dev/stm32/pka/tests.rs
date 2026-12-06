//! `st.pka` driven through its registers and RAM, against published vectors.

use super::*;
use alloc::vec::Vec;

use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn attrs() -> MemAttrs {
    MemAttrs::DEFAULT
}

fn rd(p: &Pka, offset: u64) -> u32 {
    let mut b = [0u8; 4];
    p.shared.read(offset, &mut b, attrs()).expect("a word read");
    u32::from_le_bytes(b)
}

fn wr(p: &Pka, offset: u64, value: u32) {
    p.shared
        .write(offset, &value.to_le_bytes(), attrs())
        .expect("a word write");
}

/// Hex (most significant first) to a big number.
fn big(hex: &str) -> Big {
    let digits: Vec<u8> = hex.bytes().collect();
    let padded = if digits.len() % 2 == 1 {
        let mut v = Vec::from(&b"0"[..]);
        v.extend_from_slice(&digits);
        v
    } else {
        digits
    };
    let bytes: Vec<u8> = padded
        .chunks(2)
        .map(|c| u8::from_str_radix(core::str::from_utf8(c).unwrap(), 16).unwrap())
        .collect();
    Big::from_be_bytes(&bytes)
}

/// Write `v` as `w` 64-bit words at `off`, then the zero word, through the bus.
fn put(p: &Pka, off: u64, v: &Big, w: usize) {
    let limbs = v.as_limbs();
    for k in 0..=w {
        let l = if k < w {
            limbs.get(k).copied().unwrap_or(0)
        } else {
            0
        };
        wr(p, off + 8 * k as u64, l as u32);
        wr(p, off + 8 * k as u64 + 4, (l >> 32) as u32);
    }
}

fn put_u64(p: &Pka, off: u64, v: u64) {
    wr(p, off, v as u32);
    wr(p, off + 4, (v >> 32) as u32);
}

fn get(p: &Pka, off: u64, w: usize) -> Big {
    let limbs = (0..w)
        .map(|k| {
            u64::from(rd(p, off + 8 * k as u64)) | (u64::from(rd(p, off + 8 * k as u64 + 4)) << 32)
        })
        .collect();
    Big::from_limbs(limbs)
}

fn get_u64(p: &Pka, off: u64) -> u64 {
    u64::from(rd(p, off)) | (u64::from(rd(p, off + 4)) << 32)
}

fn enabled() -> Pka {
    let p = Pka::build();
    wr(&p, CR, CR_EN);
    assert_ne!(rd(&p, SR) & SR_INITOK, 0, "INITOK with EN");
    p
}

/// Start `m` and wait for it, as a driver does.
fn start(p: &Pka, m: u32) {
    wr(p, CR, CR_EN | (m << CR_MODE_SHIFT) | CR_START);
    let sr = rd(p, SR);
    assert_ne!(sr & SR_PROCENDF, 0, "PROCENDF for mode {m:#x}");
    assert_eq!(sr & SR_OPERRF, 0);
    wr(p, CLRFR, SR_PROCENDF);
    assert_eq!(rd(p, SR) & SR_PROCENDF, 0, "PROCENDFC clears it");
}

// -- P-256 (FIPS 186-4 D.1.2.3) ------------------------------------------------

const P256_P: &str = "ffffffff00000001000000000000000000000000ffffffffffffffffffffffff";
const P256_B: &str = "5ac635d8aa3a93e7b3ebbd55769886bc651d06b0cc53b0f63bce3c3e27d2604b";
const P256_N: &str = "ffffffff00000000ffffffffffffffffbce6faada7179e84f3b9cac2fc632551";
const P256_GX: &str = "6b17d1f2e12c4247f8bce6e563a440f277037d812deb33a0f4a13945d898c296";
const P256_GY: &str = "4fe342e2fe1a7f9b8ee7eb4a7c0f9e162bce33576b315ececbb6406837bf51f5";
const P256_2GX: &str = "7cf27b188d034f7e8a52380304b51ac3c08969e277f21b35a60b48fc47669978";
const P256_2GY: &str = "07775510db8ed040293d9ac69f7430dbba7dade63ce982299e04b79d227873d1";
const P256_3GX: &str = "5ecbe4d1a6330a44c8f7ef951d4bf165e6c6b721efada985fb41661bc6e7fd6c";
const P256_3GY: &str = "8734640c4998ff7e374b06ce1a64a2ecd82ab036384fb83d9a79b127a27d5032";
const P256_7GX: &str = "8e533b6fa0bf7b4625bb30667c01fb607ef9f8b8a80fef5b300628703187b2a3";
const P256_7GY: &str = "73eb1dbde03318366d069f83a6f5900053c73633cb041b21c55e1a86c1f400b4";

// RFC 6979 A.2.5, P-256 with SHA-256, message "sample".
const RFC_X: &str = "c9afa9d845ba75166b5c215767b1d6934e50c3db36e89b127b8a622b120f6721";
const RFC_UX: &str = "60fed4ba255a9d31c961eb74c6356d68c049b8923b61fa6ce669622e60f29fb6";
const RFC_UY: &str = "7903fe1008b8bc99a41ae9e95628bc64f2f1b20c2d7e9f5177a3c294d4462299";
const RFC_H: &str = "af2bdbe1aa9b6ec1e2ade1d694f41fc71a831d0268e9891562113d8a62add1bf";
const RFC_K: &str = "a6e3c57dd01abe90086538398355dd4c3b17aa873382b0f24d6129493d8aad60";
const RFC_R: &str = "efd48b2aacb6a8fd1140dd9cd45e81d69d2c877b56aaf991c34d0ea84eaf3716";
const RFC_S: &str = "f7cb1c942d657c41d436c7a1b6e29f65f3e900dbb9aff4064dc4ab2f843acda8";

/// The P-256 curve into the offsets the scalar multiplication and the
/// signature share, `a = -3` as sign and magnitude.
fn p256_mul_curve(p: &Pka) {
    put_u64(p, 0x400, 256);
    put_u64(p, 0x408, 256);
    put_u64(p, 0x410, 1);
    put(p, 0x418, &Big::from_u64(3), 4);
    put(p, 0x520, &big(P256_B), 4);
    put(p, 0x1088, &big(P256_P), 4);
    put(p, 0xf88, &big(P256_N), 4);
}

#[test]
fn scalar_multiplication_finds_the_generator_multiples() {
    let p = enabled();
    for (k, x, y) in [
        (2u64, P256_2GX, P256_2GY),
        (3, P256_3GX, P256_3GY),
        (7, P256_7GX, P256_7GY),
    ] {
        p256_mul_curve(&p);
        put(&p, 0x12a0, &Big::from_u64(k), 4);
        put(&p, 0x578, &big(P256_GX), 4);
        put(&p, 0x470, &big(P256_GY), 4);
        start(&p, mode::ECC_MUL);
        assert_eq!(get_u64(&p, 0x680), status::OK);
        assert_eq!(get(&p, 0x578, 4), big(x), "{k}G x");
        assert_eq!(get(&p, 0x5d0, 4), big(y), "{k}G y");
        // Protected: the inputs are gone.
        assert_eq!(get(&p, 0x1088, 4), zero(), "the RAM is cleared");
    }
    // The RFC 6979 public key is x·G.
    p256_mul_curve(&p);
    put(&p, 0x12a0, &big(RFC_X), 4);
    put(&p, 0x578, &big(P256_GX), 4);
    put(&p, 0x470, &big(P256_GY), 4);
    start(&p, mode::ECC_MUL);
    assert_eq!(get(&p, 0x578, 4), big(RFC_UX));
    assert_eq!(get(&p, 0x5d0, 4), big(RFC_UY));
}

#[test]
fn scalar_multiplication_refuses_a_point_off_the_curve() {
    let p = enabled();
    p256_mul_curve(&p);
    put(&p, 0x12a0, &Big::from_u64(2), 4);
    put(&p, 0x578, &big(P256_GX), 4);
    put(&p, 0x470, &big(P256_GX), 4);
    start(&p, mode::ECC_MUL);
    assert_eq!(get_u64(&p, 0x680), status::FAILED);
}

#[test]
fn point_check_answers_all_three_ways() {
    let p = enabled();
    let setup = |x: &str, y: &str| {
        put_u64(&p, 0x408, 256);
        put_u64(&p, 0x410, 1);
        put(&p, 0x418, &Big::from_u64(3), 4);
        put(&p, 0x520, &big(P256_B), 4);
        put(&p, 0x470, &big(P256_P), 4);
        put(&p, 0x578, &big(x), 4);
        put(&p, 0x5d0, &big(y), 4);
    };
    setup(P256_GX, P256_GY);
    start(&p, mode::POINT_CHECK);
    assert_eq!(get_u64(&p, 0x680), status::OK);
    setup(P256_GX, P256_2GY);
    start(&p, mode::POINT_CHECK);
    assert_eq!(get_u64(&p, 0x680), status::INVALID);
    setup(P256_P, P256_GY);
    start(&p, mode::POINT_CHECK);
    assert_eq!(get_u64(&p, 0x680), status::RANGE);
    // a = p - 3 with a positive sign is the same curve (§53.5.1).
    setup(P256_GX, P256_GY);
    put_u64(&p, 0x410, 0);
    put(&p, 0x418, &big(P256_P).sub(&Big::from_u64(3)), 4);
    start(&p, mode::POINT_CHECK);
    assert_eq!(get_u64(&p, 0x680), status::OK);
}

#[test]
fn ecdsa_sign_matches_rfc_6979() {
    let p = enabled();
    p256_mul_curve(&p);
    put(&p, 0x12a0, &big(RFC_K), 4);
    put(&p, 0x578, &big(P256_GX), 4);
    put(&p, 0x470, &big(P256_GY), 4);
    put(&p, 0xfe8, &big(RFC_H), 4);
    put(&p, 0xf28, &big(RFC_X), 4);
    start(&p, mode::ECDSA_SIGN);
    assert_eq!(get_u64(&p, 0xfe0), status::OK);
    assert_eq!(get(&p, 0x730, 4), big(RFC_R));
    assert_eq!(get(&p, 0x788, 4), big(RFC_S));
    // The extended output: kG, whose x is r here.
    assert_eq!(get(&p, 0x1400, 4), big(RFC_R));
    assert_eq!(get(&p, 0xf28, 4), zero(), "the private key is erased");
}

fn verify(p: &Pka, r: &str, s: &str) -> u64 {
    put_u64(p, 0x408, 256);
    put_u64(p, 0x4c8, 256);
    put_u64(p, 0x468, 1);
    put(p, 0x470, &Big::from_u64(3), 4);
    put(p, 0x4d0, &big(P256_P), 4);
    put(p, 0x678, &big(P256_GX), 4);
    put(p, 0x6d0, &big(P256_GY), 4);
    put(p, 0x12f8, &big(RFC_UX), 4);
    put(p, 0x1350, &big(RFC_UY), 4);
    put(p, 0x10e0, &big(r), 4);
    put(p, 0xc68, &big(s), 4);
    put(p, 0x13a8, &big(RFC_H), 4);
    put(p, 0x1088, &big(P256_N), 4);
    start(p, mode::ECDSA_VERIFY);
    get_u64(p, 0x5d0)
}

#[test]
fn ecdsa_verify_accepts_rfc_6979_and_nothing_else() {
    let p = enabled();
    assert_eq!(verify(&p, RFC_R, RFC_S), status::OK);
    assert_eq!(get(&p, 0x578, 4), big(RFC_R), "the computed r");
    assert_eq!(verify(&p, RFC_R, RFC_R), status::INVALID);
    assert_eq!(verify(&p, "0", RFC_S), status::INVALID);
    assert_eq!(verify(&p, P256_N, RFC_S), status::INVALID);
}

/// Write a Jacobian point `(x, y, 1)` at `off`.
fn put_point(p: &Pka, off: u64, x: &str, y: &str) {
    put(p, off, &big(x), 4);
    put(p, off + 0x58, &big(y), 4);
    put(p, off + 0xb0, &one(), 4);
}

fn p256_short_curve(p: &Pka) {
    put_u64(p, 0x400, 256);
    put_u64(p, 0x408, 256);
    put_u64(p, 0x410, 1);
    put(p, 0x418, &Big::from_u64(3), 4);
    put(p, 0x470, &big(P256_P), 4);
}

#[test]
fn complete_addition_then_projective_to_affine() {
    let p = enabled();
    p256_short_curve(&p);
    put_point(&p, 0x628, P256_GX, P256_GY);
    put_point(&p, 0x730, P256_2GX, P256_2GY);
    start(&p, mode::ECC_ADD);
    // The output is where projective-to-affine reads its input.
    start(&p, mode::PROJ_TO_AFFINE);
    assert_eq!(get_u64(&p, 0x680), status::OK);
    assert_eq!(get(&p, 0x578, 4), big(P256_3GX));
    assert_eq!(get(&p, 0x5d0, 4), big(P256_3GY));
    // P + (-P) is the point at infinity, Z = 0.
    let neg = big(P256_P).sub(&big(P256_GY));
    p256_short_curve(&p);
    put_point(&p, 0x628, P256_GX, P256_GY);
    put(&p, 0x730, &big(P256_GX), 4);
    put(&p, 0x788, &neg, 4);
    put(&p, 0x7e0, &one(), 4);
    start(&p, mode::ECC_ADD);
    assert_eq!(get(&p, 0xe10, 4), zero());
    start(&p, mode::PROJ_TO_AFFINE);
    assert_eq!(get_u64(&p, 0x680), status::INVALID);
}

#[test]
fn projective_to_affine_divides_by_z() {
    let p = enabled();
    p256_short_curve(&p);
    let f = Field::new(&big(P256_P)).unwrap();
    let z = Big::from_u64(0x1234_5678);
    put(&p, 0xd60, &f.mul(&big(P256_GX), &z), 4);
    put(&p, 0xdb8, &f.mul(&big(P256_GY), &z), 4);
    put(&p, 0xe10, &z, 4);
    start(&p, mode::PROJ_TO_AFFINE);
    assert_eq!(get(&p, 0x578, 4), big(P256_GX));
    assert_eq!(get(&p, 0x5d0, 4), big(P256_GY));
}

#[test]
fn the_double_base_ladder_sums_two_multiples() {
    let p = enabled();
    p256_short_curve(&p);
    // 3·G + 2·(2G) = 7G.
    put(&p, 0x520, &Big::from_u64(3), 4);
    put(&p, 0x578, &Big::from_u64(2), 4);
    put_point(&p, 0x628, P256_GX, P256_GY);
    put_point(&p, 0x730, P256_2GX, P256_2GY);
    start(&p, mode::ECC_LADDER);
    assert_eq!(get_u64(&p, 0x520), status::OK);
    assert_eq!(get(&p, 0x578, 4), big(P256_7GX));
    assert_eq!(get(&p, 0x5d0, 4), big(P256_7GY));
}

// -- integers ------------------------------------------------------------------

#[test]
fn modular_exponentiation_textbook_rsa() {
    let p = enabled();
    // n = 61·53, e = 17: 65^17 mod 3233 = 2790.
    for m in [mode::MODEXP, mode::MODEXP_FAST] {
        put_u64(&p, 0x400, 5);
        put_u64(&p, 0x408, 12);
        put(&p, 0xc68, &Big::from_u64(65), 1);
        put(&p, 0xe78, &Big::from_u64(17), 1);
        put(&p, 0x1088, &Big::from_u64(3233), 1);
        start(&p, m);
        assert_eq!(get(&p, 0x838, 1), Big::from_u64(2790), "mode {m:#x}");
    }
}

// n = (2^127 - 1)(2^89 - 1), e = 65537, and its private exponent and CRT
// parameters.
const RSA_N: &str = "ffffffffffffffffffffff7ffffffffe0000000000000000000001";
const RSA_D: &str = "802a7fd5802a7fd5802a7f5555aaaa535500aaff5500aaff5500ad";
const RSA_A: &str = "123456789abcdef0fedcba9876543210";
const RSA_C: &str = "5a05cf06a92f792a537fb2f9cee16d8f850542163644415f217cbd";

#[test]
fn rsa_round_trip_through_every_exponentiation() {
    let p = enabled();
    put_u64(&p, 0x400, 17);
    put_u64(&p, 0x408, 216);
    put(&p, 0xc68, &big(RSA_A), 4);
    put(&p, 0xe78, &Big::from_u64(65537), 4);
    put(&p, 0x1088, &big(RSA_N), 4);
    start(&p, mode::MODEXP);
    assert_eq!(get(&p, 0x838, 4), big(RSA_C), "encryption");

    // Decryption, protected.
    put_u64(&p, 0x400, 216);
    put_u64(&p, 0x408, 216);
    put(&p, 0x16c8, &big(RSA_C), 4);
    put(&p, 0x14b8, &big(RSA_D), 4);
    put(&p, 0x838, &big(RSA_N), 4);
    start(&p, mode::MODEXP_PROTECTED);
    assert_eq!(get_u64(&p, 0x1298), status::OK);
    assert_eq!(get(&p, 0x838, 4), big(RSA_A), "decryption");
    assert_eq!(get(&p, 0x14b8, 4), zero(), "the exponent is erased");

    // And by the CRT.
    put_u64(&p, 0x408, 216);
    put(&p, 0x730, &big("5555aaaa5555aaaa5555aaaa5555aaa9"), 2);
    put(&p, 0xe78, &big("17f80807f7f80807f7f807f"), 2);
    put(&p, 0x948, &big("80040020020010008008004002001"), 2);
    put(&p, 0xb60, &pow2(127).sub(&one()), 2);
    put(&p, 0x1088, &pow2(89).sub(&one()), 2);
    put(&p, 0x12a0, &big(RSA_C), 4);
    start(&p, mode::RSA_CRT);
    assert_eq!(get(&p, 0x838, 4), big(RSA_A), "CRT decryption");
}

#[test]
fn montgomery_parameter_and_multiplication_agree() {
    let p = enabled();
    let n = big(RSA_N);
    put_u64(&p, 0x408, 216);
    put(&p, 0x1088, &n, 4);
    start(&p, mode::MONTGOMERY_PARAM);
    let r2 = get(&p, 0x620, 4);
    assert_eq!(r2, modulo(&pow2(512), &n), "R = 2^256 for four words");
    // §53.4.5 example 2: A×B mod n = (A × R² mod n) × B.
    let a = big("1111111122222222333333334444444455555555");
    let b = big("abcdefabcdefabcdef");
    put(&p, 0xa50, &a, 4);
    put(&p, 0xc68, &r2, 4);
    start(&p, mode::MONT_MUL);
    let ar = get(&p, 0xe78, 4);
    put(&p, 0xa50, &ar, 4);
    put(&p, 0xc68, &b, 4);
    start(&p, mode::MONT_MUL);
    assert_eq!(get(&p, 0xe78, 4), modulo(&a.mul(&b), &n));
}

#[test]
fn modular_and_arithmetic_operations() {
    let p = enabled();
    let n = Big::from_u64(1_000_003);
    let run_op = |m: u32, a: u64, b: u64| {
        put_u64(&p, 0x400, 64);
        put_u64(&p, 0x408, 20);
        put(&p, 0xa50, &Big::from_u64(a), 1);
        put(&p, 0xc68, &Big::from_u64(b), 1);
        put(&p, 0x1088, &n, 1);
        start(&p, m);
    };
    run_op(mode::MOD_ADD, 999_999, 10);
    assert_eq!(get(&p, 0xe78, 1), Big::from_u64(6));
    run_op(mode::MOD_SUB, 5, 10);
    assert_eq!(get(&p, 0xe78, 1), Big::from_u64(999_998));
    run_op(mode::MOD_INV, 2, 1_000_003);
    assert_eq!(get(&p, 0xe78, 1), Big::from_u64(500_002));
    run_op(mode::MOD_REDUCE, 1_999_999, 1_000_003);
    assert_eq!(get(&p, 0xe78, 1), Big::from_u64(999_996));
    run_op(mode::ADD, 0xf_ffff, 1);
    assert_eq!(get(&p, 0xe78, 1), Big::from_u64(0x10_0000));
    run_op(mode::MUL, 0xf_ffff, 0xf_ffff);
    assert_eq!(get(&p, 0xe78, 1), Big::from_u64(0xf_ffff * 0xf_ffff));
    run_op(mode::SUB, 10, 3);
    assert_eq!(get_u64(&p, 0xe78), 7);
    // Below zero: wrapped at the 32-bit word, the next word all ones.
    run_op(mode::SUB, 3, 10);
    assert_eq!(rd(&p, 0xe78), 0xffff_fff9);
    assert_eq!(rd(&p, 0xe7c), 0xffff_ffff);
    for (a, b, want) in [
        (5, 5, status::EQUAL),
        (6, 5, status::GREATER),
        (4, 5, status::LESS),
    ] {
        run_op(mode::CMP, a, b);
        assert_eq!(get_u64(&p, 0xe78), want);
    }
}

// -- the register interface ----------------------------------------------------

#[test]
fn an_illegal_mode_is_operrf_and_is_not_written() {
    let p = enabled();
    wr(&p, CR, CR_EN | (mode::MUL << CR_MODE_SHIFT));
    wr(
        &p,
        CR,
        CR_EN | (0x3e << CR_MODE_SHIFT) | CR_START | (1 << 21),
    );
    assert_ne!(rd(&p, SR) & SR_OPERRF, 0);
    assert_eq!(rd(&p, SR) & SR_PROCENDF, 0, "nothing ran");
    assert_eq!(
        (rd(&p, CR) & CR_MODE) >> CR_MODE_SHIFT,
        mode::MUL,
        "MODE kept"
    );
    assert!(p.shared.state.lock().irq(), "OPERRIE raises the interrupt");
    // While OPERRF stands nothing starts.
    wr(&p, CR, CR_EN | (mode::MUL << CR_MODE_SHIFT) | CR_START);
    assert_eq!(rd(&p, SR) & SR_PROCENDF, 0);
    wr(&p, CLRFR, SR_OPERRF);
    wr(&p, CR, CR_EN | (mode::MUL << CR_MODE_SHIFT) | CR_START);
    assert_ne!(rd(&p, SR) & SR_PROCENDF, 0);
}

#[test]
fn start_without_en_does_nothing_and_en_clear_resets_the_status() {
    let p = Pka::build();
    wr(&p, CR, (mode::ADD << CR_MODE_SHIFT) | CR_START);
    assert_eq!(rd(&p, SR), 0);
    wr(&p, CR, CR_EN | (mode::ADD << CR_MODE_SHIFT) | CR_START);
    assert_eq!(rd(&p, SR), SR_INITOK | SR_PROCENDF);
    assert_eq!(rd(&p, CR) & CR_START, 0, "START reads zero");
    wr(&p, CR, 0);
    assert_eq!(rd(&p, SR), 0);
}

#[test]
fn unmapped_addresses_are_addrerrf_but_not_to_a_debugger() {
    let p = enabled();
    let mut b = [0u8; 4];
    p.shared
        .read(0x100, &mut b, MemAttrs::DEFAULT.with_debug(true))
        .unwrap();
    assert_eq!(rd(&p, SR) & SR_ADDRERRF, 0, "a debug read changes nothing");
    assert_eq!(rd(&p, 0x100), 0);
    assert_ne!(rd(&p, SR) & SR_ADDRERRF, 0);
    wr(&p, CLRFR, SR_ADDRERRF);
    wr(&p, RAM_END, 1);
    assert_ne!(rd(&p, SR) & SR_ADDRERRF, 0);
    // Narrow accesses are bus errors.
    assert!(p.shared.read(RAM_BASE, &mut b[..2], attrs()).is_err());
    assert!(p.shared.write(RAM_BASE, &b[..1], attrs()).is_err());
}

#[test]
fn hostile_operands_do_not_panic() {
    let p = enabled();
    // Zero and even moduli, absurd lengths, every operation.
    for len in [0u64, 1, 64, 4096, u64::MAX] {
        for m in 0..0x40 {
            if !mode::legal(m) {
                continue;
            }
            for off in (0x400..0x500u64).step_by(8) {
                put_u64(&p, off, len);
            }
            put_u64(&p, 0x1088, 2);
            put_u64(&p, 0x470, 4);
            wr(&p, CR, CR_EN | (m << CR_MODE_SHIFT) | CR_START);
            assert_ne!(rd(&p, SR) & SR_PROCENDF, 0);
            wr(&p, CLRFR, SR_PROCENDF);
        }
    }
}

fn save(p: &Pka) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("pka", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("pka", CLASS.name, CLASS.version).unwrap();
        p.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn a_snapshot_with_operands_loaded_round_trips() {
    let p = enabled();
    put_u64(&p, 0x408, 12);
    put_u64(&p, 0x400, 5);
    put(&p, 0xc68, &Big::from_u64(65), 1);
    put(&p, 0xe78, &Big::from_u64(17), 1);
    put(&p, 0x1088, &Big::from_u64(3233), 1);
    wr(&p, CR, CR_EN | CR_PROCENDIE);
    let bytes = save(&p);
    let other = Pka::build();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("pka", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    assert_eq!(save(&other), bytes, "an identical state hash");
    wr(&other, CR, CR_EN | CR_PROCENDIE | CR_START);
    assert!(other.shared.state.lock().irq(), "PROCENDIE");
    assert_eq!(get(&other, 0x838, 1), Big::from_u64(2790));
}
