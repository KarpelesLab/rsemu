//! `samd51.pukcc`: the stub ROM, the calling convention, and each service
//! against values computed independently: P-256, K-163 and B-163 from FIPS
//! 186-4 §D.1 with the RFC 6979 §A.2.5, §A.2.8 and §A.2.13 signatures of
//! "sample"; FIPS 186-2 Appendix 5 for the generator's `G`; and, where no
//! published vector fits, values from Python's own integers.

use super::*;
use crate::core::device::Device;
use alloc::vec::Vec;

fn hex(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

/// A big-endian hex number as the library keeps it: little-endian, `len`
/// bytes.
fn le(s: &str, len: usize) -> Vec<u8> {
    let mut b = hex(s);
    b.reverse();
    b.resize(len, 0);
    b
}

const P: &str = "ffffffff00000001000000000000000000000000ffffffffffffffffffffffff";
const A: &str = "ffffffff00000001000000000000000000000000fffffffffffffffffffffffc";
const B: &str = "5ac635d8aa3a93e7b3ebbd55769886bc651d06b0cc53b0f63bce3c3e27d2604b";
const ORDER: &str = "ffffffff00000000ffffffffffffffffbce6faada7179e84f3b9cac2fc632551";
const GX: &str = "6b17d1f2e12c4247f8bce6e563a440f277037d812deb33a0f4a13945d898c296";
const GY: &str = "4fe342e2fe1a7f9b8ee7eb4a7c0f9e162bce33576b315ececbb6406837bf51f5";
const QX: &str = "60fed4ba255a9d31c961eb74c6356d68c049b8923b61fa6ce669622e60f29fb6";
const QY: &str = "7903fe1008b8bc99a41ae9e95628bc64f2f1b20c2d7e9f5177a3c294d4462299";
const D: &str = "c9afa9d845ba75166b5c215767b1d6934e50c3db36e89b127b8a622b120f6721";
const K: &str = "a6e3c57dd01abe90086538398355dd4c3b17aa873382b0f24d6129493d8aad60";
const HASH: &str = "af2bdbe1aa9b6ec1e2ade1d694f41fc71a831d0268e9891562113d8a62add1bf";
const R: &str = "efd48b2aacb6a8fd1140dd9cd45e81d69d2c877b56aaf991c34d0ea84eaf3716";
const S: &str = "f7cb1c942d657c41d436c7a1b6e29f65f3e900dbb9aff4064dc4ab2f843acda8";
const ONE: &str = "01";

/// The parameter block lives in the Crypto RAM's last 128 bytes, which no
/// test's operands reach, so no bus is needed.
const BLOCK: u32 = CRAM_BASE + 0xf00;

fn cram_poke(p: &Block<Pukcc>, at: u32, bytes: &[u8]) {
    let off = (at - CRAM_BASE) as usize;
    p.peripheral().state.lock().cram[off..off + bytes.len()].copy_from_slice(bytes);
}

fn cram_peek(p: &Block<Pukcc>, at: u32, len: usize) -> Vec<u8> {
    let off = (at - CRAM_BASE) as usize;
    p.peripheral().state.lock().cram[off..off + len].to_vec()
}

/// Call `service` the way the stub does: the header, then `ENTRY` and
/// `PARAM`. Returns the status.
fn call(p: &Block<Pukcc>, service: &str, option: u16, specific: u32, params: &[u8]) -> u16 {
    let mut head = [0u8; 16];
    head[0] = service_code(service).unwrap();
    head[2..4].copy_from_slice(&option.to_le_bytes());
    head[4..8].copy_from_slice(&specific.to_le_bytes());
    head[8..10].copy_from_slice(&0xc001u16.to_le_bytes());
    cram_poke(p, BLOCK, &head);
    cram_poke(p, BLOCK + 16, params);
    let entry = service_entry(service).unwrap() - ROM_BASE - 1;
    p.poke(ENTRY, entry);
    p.poke(PARAM, BLOCK);
    u16::from_le_bytes(cram_peek(p, BLOCK + 8, 2).try_into().unwrap())
}

fn specific(p: &Block<Pukcc>) -> u32 {
    u32::from_le_bytes(cram_peek(p, BLOCK + 4, 4).try_into().unwrap())
}

/// Little-endian u16 fields, in order.
fn fields(f: &[u16]) -> Vec<u8> {
    f.iter().flat_map(|v| v.to_le_bytes()).collect()
}

fn nu1(at: u32) -> u16 {
    at as u16
}

fn pukcc() -> Block<Pukcc> {
    build(&Props::new()).unwrap()
}

#[test]
fn the_rom_is_our_stub_and_pukccsr_is_never_busy() {
    let p = pukcc();
    let rom_word = |off: u32| p.shared().run(|pk, ctx| pk.window_read(ctx, 0, off, u32::MAX, true));
    // Slot 0x54 (SelfTest): movs r1, #0x54; b.n 0x100.
    assert_eq!(rom_word(0x54), 0xe053_2154);
    assert_eq!(rom_word(0x100), 0x6011_4a01);
    assert_eq!(rom_word(0x108), 0x4200_3100);
    assert_eq!(p.peek(PUKCCSR) & 1, 0);
    assert_eq!(service_entry("ZpEcDsaVerifyFast"), Some(0x0200_002d));
}

#[test]
fn selftest_reports_the_values_firmware_checks() {
    let p = pukcc();
    cram_poke(&p, CRAM_BASE, &[0xaa; 64]);
    assert_eq!(call(&p, "SelfTest", 0, 0, &[]), 0);
    let out = cram_peek(&p, BLOCK + 16, 17);
    assert_eq!(u32::from_le_bytes(out[0..4].try_into().unwrap()), 0x0407_0100);
    assert_eq!(u32::from_le_bytes(out[8..12].try_into().unwrap()), 0x6e70_ddd2);
    assert_eq!(u32::from_le_bytes(out[12..16].try_into().unwrap()), 0x25c8_d64f);
    assert_eq!(out[16], 3);
    assert_eq!(cram_peek(&p, CRAM_BASE, 4), [0; 4], "the Crypto RAM is cleared");
}

#[test]
fn a_slot_that_disagrees_with_the_service_code_is_refused() {
    let p = pukcc();
    let mut head = [0u8; 16];
    head[0] = service_code("SelfTest").unwrap();
    cram_poke(&p, BLOCK, &head);
    p.poke(ENTRY, 0x2c);
    p.poke(PARAM, BLOCK);
    assert_eq!(u16::from_le_bytes(cram_peek(&p, BLOCK + 8, 2).try_into().unwrap()), 0xc106);
    head[0] = 0x01;
    cram_poke(&p, BLOCK, &head);
    p.poke(PARAM, BLOCK);
    assert_eq!(u16::from_le_bytes(cram_peek(&p, BLOCK + 8, 2).try_into().unwrap()), 0xc002);
}

/// The P-256 layout every ECC test uses: modulus, `a`, `b`, order, then
/// points of three 36-byte coordinates.
const L: usize = 32;
const W: u32 = (L + 4) as u32;
const MODB: u32 = CRAM_BASE;
const AB: u32 = MODB + W;
const BB: u32 = AB + W;
const ORDB: u32 = BB + W;
const PTA: u32 = ORDB + W;
const PTB: u32 = PTA + 3 * W;
const HASHB: u32 = PTB + 3 * W;
const KB: u32 = HASHB + W;
const DB: u32 = KB + W;
const SIGB: u32 = DB + W;
const CNSB: u32 = SIGB + 2 * W;
const WORK: u32 = CNSB + W + 8;

fn curve(p: &Block<Pukcc>) {
    cram_poke(p, MODB, &le(P, L + 4));
    cram_poke(p, AB, &le(A, L + 4));
    cram_poke(p, BB, &le(B, L + 4));
    cram_poke(p, ORDB, &le(ORDER, L + 4));
}

fn point(p: &Block<Pukcc>, at: u32, x: &str, y: &str, z: &str) {
    cram_poke(p, at, &le(x, L + 4));
    cram_poke(p, at + W, &le(y, L + 4));
    cram_poke(p, at + 2 * W, &le(z, L + 4));
}

#[test]
fn ecdsa_generates_and_verifies_the_rfc_6979_signature() {
    let p = pukcc();
    curve(&p);
    point(&p, PTA, GX, GY, ONE);
    cram_poke(&p, KB, &le(K, L + 4));
    cram_poke(&p, DB, &le(D, L + 4));
    cram_poke(&p, HASHB, &le(HASH, L + 4));
    let generate = fields(&[
        nu1(PTA),
        nu1(ORDB),
        nu1(MODB),
        nu1(CNSB),
        nu1(DB),
        nu1(KB),
        nu1(AB),
        nu1(HASHB),
        nu1(WORK),
        L as u16,
        L as u16,
    ]);
    assert_eq!(call(&p, "ZpEcDsaGenerateFast", 0, 0, &generate), 0);
    assert_eq!(cram_peek(&p, PTA, L + 4), le(R, L + 4));
    assert_eq!(cram_peek(&p, PTA + W, L + 4), le(S, L + 4));

    // Verify, with BitBox02's own layout habits: Cns left as it is.
    cram_poke(&p, SIGB, &le(R, L + 4));
    cram_poke(&p, SIGB + W, &le(S, L + 4));
    point(&p, PTA, GX, GY, ONE);
    point(&p, PTB, QX, QY, ONE);
    let verify = fields(&[
        nu1(PTA),
        nu1(ORDB),
        nu1(MODB),
        nu1(CNSB),
        nu1(PTB),
        nu1(SIGB),
        nu1(AB),
        nu1(HASHB),
        nu1(WORK),
        L as u16,
        L as u16,
    ]);
    assert_eq!(call(&p, "ZpEcDsaVerifyFast", 0, 0, &verify), 0);
    // A different hash is a wrong signature, a warning.
    cram_poke(&p, HASHB, &le(ONE, L + 4));
    point(&p, PTA, GX, GY, ONE);
    point(&p, PTB, QX, QY, ONE);
    assert_eq!(call(&p, "ZpEcDsaVerifyFast", 0, 0, &verify), 0x8002);
}

#[test]
fn k_out_of_range_is_a_wrong_select_number() {
    let p = pukcc();
    curve(&p);
    point(&p, PTA, GX, GY, ONE);
    cram_poke(&p, KB, &le(ORDER, L + 4));
    let generate = fields(&[
        nu1(PTA),
        nu1(ORDB),
        nu1(MODB),
        nu1(CNSB),
        nu1(DB),
        nu1(KB),
        nu1(AB),
        nu1(HASHB),
        nu1(WORK),
        L as u16,
        L as u16,
    ]);
    assert_eq!(call(&p, "ZpEcDsaGenerateFast", 0, 0, &generate), 0x8003);
}

#[test]
fn scalar_multiplication_doubling_addition_and_conversion_agree() {
    let p = pukcc();
    curve(&p);
    // 5G by multiplication.
    point(&p, PTA, GX, GY, ONE);
    cram_poke(&p, KB, &le("05", L + 4));
    let mul = fields(&[nu1(PTA), nu1(MODB), nu1(CNSB), nu1(KB), nu1(AB), nu1(WORK), L as u16, L as u16]);
    assert_eq!(call(&p, "ZpEccMulFast", 0, 0, &mul), 0);
    let five_x = "51590b7a515140d2d784c85608668fdfef8c82fd1f5be52421554a0dc3d033ed";
    let five_y = "e0c17da8904a727d8ae1bf36bf8a79260d012f00d4d80888d1d0bb44fda16da4";
    assert_eq!(cram_peek(&p, PTA, L + 4), le(five_x, L + 4));
    assert_eq!(cram_peek(&p, PTA + W, L + 4), le(five_y, L + 4));

    // 2G + 2G + G = 5G, through doubling and addition, then randomised and
    // converted back.
    point(&p, PTA, GX, GY, ONE);
    let dbl = fields(&[nu1(PTA), nu1(MODB), nu1(CNSB), nu1(AB), nu1(WORK), L as u16]);
    assert_eq!(call(&p, "ZpEccDblFast", 0, 0, &dbl), 0);
    assert_eq!(call(&p, "ZpEccDblFast", 0, 0, &dbl), 0); // 4G
    point(&p, PTB, GX, GY, ONE);
    let add = fields(&[nu1(PTA), nu1(PTB), nu1(MODB), nu1(CNSB), L as u16, nu1(WORK)]);
    assert_eq!(call(&p, "ZpEccAddFast", 0, 0, &add), 0);
    cram_poke(&p, KB, &le("01234567", L + 4));
    let rnd = fields(&[nu1(MODB), nu1(CNSB), L as u16, nu1(PTA), nu1(KB), nu1(WORK)]);
    assert_eq!(call(&p, "ZpEcRandomiseCoordinate", 0, 0, &rnd), 0);
    assert_ne!(cram_peek(&p, PTA + 2 * W, L + 4), le(ONE, L + 4), "Z moved");
    let on = fields(&[nu1(MODB), nu1(CNSB), L as u16, nu1(AB), nu1(BB), nu1(PTA), nu1(WORK)]);
    assert_eq!(call(&p, "ZpEcPointIsOnCurve", 0, 0, &on), 0);
    let conv = fields(&[nu1(MODB), nu1(CNSB), L as u16, nu1(PTA), 0, nu1(WORK)]);
    assert_eq!(call(&p, "ZpEcConvProjToAffine", 0, 0, &conv), 0);
    assert_eq!(cram_peek(&p, PTA, L + 4), le(five_x, L + 4));
    assert_eq!(cram_peek(&p, PTA + W, L + 4), le(five_y, L + 4));

    // A point off the curve, and one at infinity.
    point(&p, PTA, GX, GX, ONE);
    assert_eq!(call(&p, "ZpEcPointIsOnCurve", 0, 0, &on), 0x8004);
    point(&p, PTA, GX, GY, "00");
    assert_eq!(call(&p, "ZpEcConvProjToAffine", 0, 0, &conv), 0x8001);
    // G - G is the point at infinity.
    point(&p, PTA, GX, GY, ONE);
    let addsub = [fields(&[nu1(MODB), nu1(CNSB), L as u16, nu1(PTA), nu1(PTB), nu1(WORK), 0]), fields(&[0x10])].concat();
    assert_eq!(call(&p, "ZpEccAddSubFast", 0, 0, &addsub), 0);
    assert_eq!(cram_peek(&p, PTA + 2 * W, L + 4), [0; L + 4]);
}

#[test]
fn the_arithmetic_services() {
    let p = pukcc();
    let x = CRAM_BASE;
    let y = x + 0x40;
    let r = y + 0x40;
    let z = r + 0x80;
    // Fill and FastCopy.
    let fill = [fields(&[0, 0, 0, 0, 0, 0, nu1(x), 8]), 0x1122_3344u32.to_le_bytes().to_vec()].concat();
    assert_eq!(call(&p, "Fill", 0, 0, &fill), 0);
    assert_eq!(cram_peek(&p, x, 8), [0x44, 0x33, 0x22, 0x11, 0x44, 0x33, 0x22, 0x11]);
    let copy = fields(&[0, 0, 0, nu1(x), 0, 0, nu1(y), 16, 8]);
    assert_eq!(call(&p, "FastCopy", 0, 0, &copy), 0);
    assert_eq!(cram_peek(&p, y, 16), [cram_peek(&p, x, 8), alloc::vec![0; 8]].concat());
    // Swap.
    cram_poke(&p, r, &[9; 8]);
    let swap = fields(&[0, 0, 0, nu1(x), nu1(r), 0, 0, 0, 8]);
    assert_eq!(call(&p, "Swap", 0, 0, &swap), 0);
    assert_eq!(cram_peek(&p, x, 8), [9; 8]);
    // Comp: Y - X, borrow and zero.
    cram_poke(&p, x, &le("05", 8));
    cram_poke(&p, y, &le("03", 8));
    let comp = fields(&[0, 0, 0, nu1(x), nu1(y), 0, 0, 8, 8]);
    assert_eq!(call(&p, "Comp", 0, 0, &comp), 0);
    assert_eq!(specific(&p) & (CARRY_OUT | ZERO), CARRY_OUT);
    cram_poke(&p, y, &le("05", 8));
    assert_eq!(call(&p, "Comp", 0, 0, &comp), 0);
    assert_eq!(specific(&p) & (CARRY_OUT | ZERO), ZERO);
    // Fmult: 0x10000000_00000001 × 3 + 1 (ADD_1: carry option 1 | force 0x10).
    cram_poke(&p, x, &le("1000000000000001", 8));
    cram_poke(&p, y, &le("03", 4));
    let fmult = fields(&[0, 0, 0, nu1(x), nu1(y), nu1(z), nu1(r), 8, 4]);
    let option = 1 | (0x11 << 2);
    assert_eq!(call(&p, "Fmult", option, 0, &fmult), 0);
    assert_eq!(cram_peek(&p, r, 12), le("3000000000000004", 12));
    // Div: 1000 / 7.
    cram_poke(&p, x, &le("03e8", 8));
    cram_poke(&p, y, &le("07", 4));
    let div = fields(&[nu1(y), 0, 4, nu1(r), 0, nu1(z), nu1(x), 0, 0, 8]);
    assert_eq!(call(&p, "Div", 0, 0, &div), 0);
    assert_eq!(cram_peek(&p, r, 4), le("06", 4));
    assert_eq!(cram_peek(&p, z, 8), le("8e", 8));
    // GCD: the inverse of 3 modulo 7 is 5.
    cram_poke(&p, x, &le("03", 8));
    cram_poke(&p, y, &le("07", 8));
    let gcd = fields(&[0, 0, 0, nu1(x), nu1(y), nu1(r), nu1(z), 8]);
    assert_eq!(call(&p, "GCD", 0, 0, &gcd), 0);
    assert_eq!(cram_peek(&p, r, 8), le("05", 8));
    assert_eq!(cram_peek(&p, z, 12), le("01", 12));
}

#[test]
fn redmod_and_expmod() {
    let p = pukcc();
    let n = CRAM_BASE;
    let x = n + 0x20;
    let r = x + 0x40;
    let cns = r + 0x40;
    let e = cns + 0x40;
    // N = 2^89 - 1, a prime: 3^(N-1) ≡ 1.
    let modulus = "01ffffffffffffffffffffff";
    cram_poke(&p, n, &le(modulus, 16));
    cram_poke(&p, x, &le("03", 16 + 12));
    // The exponent behind its zero spill word (§43.3.5.2.4, note 2).
    let exponent = [alloc::vec![0; 4], le("01fffffffffffffffffffffe", 12)].concat();
    cram_poke(&p, e, &exponent);
    let expmod = |blinding: u16| {
        [
            fields(&[nu1(x), nu1(n), nu1(cns), 0]),
            e.to_le_bytes().to_vec(),
            fields(&[12, 12, blinding, 0]),
        ]
        .concat()
    };
    assert_eq!(call(&p, "ExpMod", 0x06, 0, &expmod(0)), 0);
    assert_eq!(cram_peek(&p, x, 16), le("01", 16));
    // 3^5 = 243, with the exponent masked by 0x5a, spill word and all.
    cram_poke(&p, x, &le("03", 16 + 12));
    let masked: Vec<u8> = [alloc::vec![0; 4], le("05", 12)].concat().iter().map(|b| b ^ 0x5a).collect();
    cram_poke(&p, e, &masked);
    assert_eq!(call(&p, "ExpMod", 0x06, 0, &expmod(0x5a)), 0);
    assert_eq!(cram_peek(&p, x, 16), le("f3", 16));
    // RedMod: reduce 2^100 into R, and the setup writes something.
    cram_poke(&p, x, &le("10000000000000000000000000", 32));
    let redmod = fields(&[nu1(n), nu1(cns), 12, nu1(r), 0, 0, nu1(x)]);
    assert_eq!(call(&p, "RedMod", 0x0200, 0, &redmod), 0);
    // 2^100 mod (2^89 - 1) = 2^11.
    assert_eq!(cram_peek(&p, r, 16), le("0800", 16));
    assert_eq!(call(&p, "RedMod", 0x0100, 0, &redmod), 0);
    assert_ne!(cram_peek(&p, cns, 24), [0; 24]);
    assert_eq!(call(&p, "RedMod", 0x0000, 0, &redmod), 0xc003);
    // Smult with a reduction leaves its result in X: 4·2^88 mod (2^89 − 1)
    // = 2.
    cram_poke(&p, x, &le("010000000000000000000000", 16));
    let smult = [fields(&[nu1(n), nu1(cns), 12, nu1(x), 32, nu1(r), nu1(r), 12]), 4u32.to_le_bytes().to_vec()].concat();
    assert_eq!(call(&p, "Smult", 1 | (0x09 << 2) | 0x0200, 0, &smult), 0);
    assert_eq!(cram_peek(&p, x, 16), le("02", 16));
}

#[test]
fn parameter_checks_answer_with_their_codes() {
    let p = pukcc();
    curve(&p);
    let mul = fields(&[2, nu1(MODB), nu1(CNSB), nu1(KB), nu1(AB), nu1(WORK), L as u16, L as u16]);
    assert_eq!(call(&p, "ZpEccMulFast", 0, 0, &mul), 0xc015, "misaligned");
    let mul = fields(&[nu1(PTA), nu1(MODB), nu1(CNSB), nu1(KB), nu1(AB), nu1(WORK), 10, L as u16]);
    assert_eq!(call(&p, "ZpEccMulFast", 0, 0, &mul), 0xc014, "a length under twelve");
    let mul = fields(&[0x0f00, nu1(MODB), nu1(CNSB), nu1(KB), nu1(AB), nu1(WORK), L as u16, L as u16]);
    assert_eq!(call(&p, "ZpEccMulFast", 0, 0, &mul), 0xc011, "outside the Crypto RAM");
}

#[test]
fn a_snapshot_round_trips_and_debug_reads_change_nothing() {
    let a = pukcc();
    a.shared().run(|pk, ctx| pk.window_write(ctx, 1, 0x10, 0xdead_beef, u32::MAX));
    a.poke(ENTRY, 0x54);
    assert_eq!(a.peek(PUKCCSR), 0);
    let b = pukcc();
    periph::round_trip(&a, &b);
    assert_eq!(cram_peek(&b, CRAM_BASE + 0x10, 4), 0xdead_beefu32.to_le_bytes());
    assert_eq!(b.peek(ENTRY), 0x54);
    b.reset(ResetKind::Warm);
    assert_eq!(cram_peek(&b, CRAM_BASE + 0x10, 4), [0; 4]);
}

// -- GF(2ⁿ) -------------------------------------------------------------------

/// A NIST binary curve (FIPS 186-4 §D.1.3.2) and an RFC 6979 key pair and
/// SHA-256 "sample" signature on it (§A.2.8, §A.2.13).
struct BinCurve {
    poly: &'static str,
    a: &'static str,
    b: &'static str,
    gx: &'static str,
    gy: &'static str,
    order: &'static str,
    d: &'static str,
    ux: &'static str,
    uy: &'static str,
    k: &'static str,
    r: &'static str,
    s: &'static str,
}

/// x¹⁶³ + x⁷ + x⁶ + x³ + 1.
const F163: &str = "0800000000000000000000000000000000000000c9";
/// SHA-256("sample") cut to its leftmost 163 bits, as RFC 6979 §2.4's
/// bits2int has it; the caller of the library does this.
const E163: &str = "05795edf0d54db760f156f0eb4a7a0fe38d418e813";

const K163: BinCurve = BinCurve {
    poly: F163,
    a: "01",
    b: "01",
    gx: "02fe13c0537bbc11acaa07d793de4e6d5e5c94eee8",
    gy: "0289070fb05d38ff58321f2e800536d538ccdaa3d9",
    order: "04000000000000000000020108a2e0cc0d99f8a5ef",
    d: "009a4d6792295a7f730fc3f2b49cbc0f62e862272f",
    ux: "079aee090db05ec252d5cb4452f356be198a4ff96f",
    uy: "0782e29634ddc9a31ef40386e896baa18b53afa5a3",
    k: "023af4074c90a02b3fe61d286d5c87f425e6bdd81b",
    r: "0113a63990598a3828c407c0f4d2438d990df99a7f",
    s: "01313a2e03f5412ddb296a22e2c455335545672d9f",
};

const B163: BinCurve = BinCurve {
    poly: F163,
    a: "01",
    b: "020a601907b8c953ca1481eb10512f78744a3205fd",
    gx: "03f0eba16286a2d57ea0991168d4994637e8343e36",
    gy: "00d51fbc6c71a0094fa2cdd545b11c5c0c797324f1",
    order: "040000000000000000000292fe77e70c12a4234c33",
    d: "035318fc447d48d7e6bc93b48617dddedf26aa658f",
    ux: "0126cf562d95a1d77d387ba75a3ea3a1407f23425a",
    uy: "07d7cb5273c94da8ca93049afda18721c24672bd71",
    k: "03d7086a59e6981064a9cdb684653f3a81b6ec0f0b",
    r: "0134e00f78fc1cb9501675d91c401de20ddf228cdc",
    s: "0373273aec6c36cb7bafbb1903a5f5ea6a1d50b624",
};

/// The GF(2¹⁶³) layout: 24-byte numbers in 28-byte slots.
const BL: usize = 24;
const BW: u32 = (BL + 4) as u32;
const BMOD: u32 = CRAM_BASE;
const BCNS: u32 = BMOD + BW;
const BAB: u32 = BCNS + BW + 8;
const BORD: u32 = BAB + 2 * BW;
const BPTA: u32 = BORD + BW;
const BPTB: u32 = BPTA + 3 * BW;
const BSIG: u32 = BPTB + 3 * BW;
const BHASH: u32 = BSIG + 2 * BW;
const BD: u32 = BHASH + BW;
const BK: u32 = BD + BW;
const BWORK: u32 = BK + BW;

fn bin_curve(p: &Block<Pukcc>, c: &BinCurve) {
    cram_poke(p, BMOD, &le(c.poly, BL + 4));
    cram_poke(p, BAB, &le(c.a, BL + 4));
    cram_poke(p, BAB + BW, &le(c.b, BL + 4));
    cram_poke(p, BORD, &le(c.order, BL + 4));
}

fn bin_point(p: &Block<Pukcc>, at: u32, x: &str, y: &str, z: &str) {
    cram_poke(p, at, &le(x, BL + 4));
    cram_poke(p, at + BW, &le(y, BL + 4));
    cram_poke(p, at + 2 * BW, &le(z, BL + 4));
}

fn bin_ecdsa(c: &BinCurve) {
    let p = pukcc();
    bin_curve(&p, c);
    // dG is the published public key, on the curve.
    bin_point(&p, BPTA, c.gx, c.gy, ONE);
    cram_poke(&p, BK, &le(c.d, BL + 4));
    let mul = fields(&[nu1(BPTA), nu1(BMOD), nu1(BCNS), nu1(BK), nu1(BAB), nu1(BWORK), BL as u16, BL as u16]);
    assert_eq!(call(&p, "GF2NEccMulFast", 0, 0, &mul), 0);
    assert_eq!(cram_peek(&p, BPTA, BL + 4), le(c.ux, BL + 4));
    assert_eq!(cram_peek(&p, BPTA + BW, BL + 4), le(c.uy, BL + 4));
    let on = fields(&[nu1(BMOD), nu1(BCNS), BL as u16, nu1(BAB), nu1(BAB + BW), nu1(BPTA), nu1(BWORK), 0, 0]);
    assert_eq!(call(&p, "GF2NEcPointIsOnCurve", 0, 0, &on), 0);

    // The RFC 6979 signature from its k.
    bin_point(&p, BPTA, c.gx, c.gy, ONE);
    cram_poke(&p, BD, &le(c.d, BL + 4));
    cram_poke(&p, BK, &le(c.k, BL + 4));
    cram_poke(&p, BHASH, &le(E163, BL + 4));
    let block = |key: u32, ks: u32| {
        fields(&[
            nu1(BPTA),
            nu1(BORD),
            nu1(BMOD),
            nu1(BCNS),
            nu1(key),
            nu1(ks),
            nu1(BAB),
            nu1(BHASH),
            nu1(BWORK),
            BL as u16,
            BL as u16,
            0,
        ])
    };
    assert_eq!(call(&p, "GF2NEcDsaGenerateFast", 0, 0, &block(BD, BK)), 0);
    assert_eq!(cram_peek(&p, BPTA, BL + 4), le(c.r, BL + 4));
    assert_eq!(cram_peek(&p, BPTA + BW, BL + 4), le(c.s, BL + 4));

    // Verified against the public key; a changed hash is a wrong signature.
    bin_point(&p, BPTA, c.gx, c.gy, ONE);
    bin_point(&p, BPTB, c.ux, c.uy, ONE);
    cram_poke(&p, BSIG, &le(c.r, BL + 4));
    cram_poke(&p, BSIG + BW, &le(c.s, BL + 4));
    assert_eq!(call(&p, "GF2NEcDsaVerifyFast", 0, 0, &block(BPTB, BSIG)), 0);
    cram_poke(&p, BHASH, &le(ONE, BL + 4));
    assert_eq!(call(&p, "GF2NEcDsaVerifyFast", 0, 0, &block(BPTB, BSIG)), 0x8002);
}

#[test]
fn gf2n_ecdsa_reproduces_rfc_6979_on_k163() {
    bin_ecdsa(&K163);
}

#[test]
fn gf2n_ecdsa_reproduces_rfc_6979_on_b163() {
    bin_ecdsa(&B163);
}

#[test]
fn gf2n_doubling_addition_randomising_and_conversion_agree() {
    let p = pukcc();
    let c = &B163;
    bin_curve(&p, c);
    // 3G by multiplication.
    bin_point(&p, BPTB, c.gx, c.gy, ONE);
    cram_poke(&p, BK, &le("03", BL + 4));
    let mul = fields(&[nu1(BPTB), nu1(BMOD), nu1(BCNS), nu1(BK), nu1(BAB), nu1(BWORK), BL as u16, BL as u16]);
    assert_eq!(call(&p, "GF2NEccMulFast", 0, 0, &mul), 0);
    let three = cram_peek(&p, BPTB, 3 * BW as usize);
    // 2G + G, through doubling and addition.
    bin_point(&p, BPTA, c.gx, c.gy, ONE);
    let dbl = fields(&[nu1(BPTA), nu1(BMOD), nu1(BCNS), nu1(BAB), nu1(BWORK), BL as u16, 0, 0]);
    assert_eq!(call(&p, "GF2NEccDblFast", 0, 0, &dbl), 0);
    bin_point(&p, BPTB, c.gx, c.gy, ONE);
    let add = fields(&[nu1(BPTA), nu1(BPTB), nu1(BMOD), nu1(BCNS), BL as u16, nu1(BWORK), nu1(BAB), 0]);
    assert_eq!(call(&p, "GF2NEccAddFast", 0, 0, &add), 0);
    assert_eq!(cram_peek(&p, BPTA, 3 * BW as usize), three);
    // Randomised, still on the curve, and back to affine.
    cram_poke(&p, BK, &le("0123456789abcdef", BL + 4));
    let rnd = fields(&[nu1(BMOD), nu1(BCNS), BL as u16, nu1(BPTA), nu1(BK), nu1(BWORK), 0, 0, 0, 0]);
    assert_eq!(call(&p, "GF2NEcRandomiseCoordinate", 0, 0, &rnd), 0);
    assert_ne!(cram_peek(&p, BPTA + 2 * BW, BL + 4), le(ONE, BL + 4), "Z moved");
    let on = fields(&[nu1(BMOD), nu1(BCNS), BL as u16, nu1(BAB), nu1(BAB + BW), nu1(BPTA), nu1(BWORK), 0, 0]);
    assert_eq!(call(&p, "GF2NEcPointIsOnCurve", 0, 0, &on), 0);
    let conv = fields(&[nu1(BMOD), nu1(BCNS), BL as u16, nu1(BPTA), 0, nu1(BWORK), 0, 0, 0, 0]);
    assert_eq!(call(&p, "GF2NEcConvProjToAffine", 0, 0, &conv), 0);
    assert_eq!(cram_peek(&p, BPTA, 3 * BW as usize), three);
    // Affine to projective sets Z to one.
    cram_poke(&p, BPTA + 2 * BW, &le("77", BL + 4));
    assert_eq!(call(&p, "GF2NEcConvAffineToProjective", 0, 0, &conv), 0);
    assert_eq!(cram_peek(&p, BPTA, 3 * BW as usize), three);
    // Off the curve, and at infinity; G + (−G) is infinity.
    bin_point(&p, BPTA, c.gx, c.gx, ONE);
    assert_eq!(call(&p, "GF2NEcPointIsOnCurve", 0, 0, &on), 0x8004);
    bin_point(&p, BPTA, c.gx, c.gy, "00");
    assert_eq!(call(&p, "GF2NEcConvProjToAffine", 0, 0, &conv), 0x8001);
    let neg_y: Vec<u8> = le(c.gx, BL + 4).iter().zip(le(c.gy, BL + 4)).map(|(x, y)| x ^ y).collect();
    bin_point(&p, BPTA, c.gx, c.gy, ONE);
    cram_poke(&p, BPTB + BW, &neg_y);
    assert_eq!(call(&p, "GF2NEccAddFast", 0, 0, &add), 0);
    assert_eq!(cram_peek(&p, BPTA + 2 * BW, BL + 4), [0; BL + 4]);
}

#[test]
fn the_arithmetic_services_over_gf2n() {
    let p = pukcc();
    let x = CRAM_BASE;
    let y = x + 0x40;
    let r = y + 0x40;
    let z = r + 0x80;
    let n = z + 0x80;
    // Fmult: (x + 1)·(x + 1) + 1 = x² — the carry is added as a polynomial.
    cram_poke(&p, x, &le("03", 8));
    cram_poke(&p, y, &le("03", 4));
    let fmult = fields(&[0, 0, 0, nu1(x), nu1(y), nu1(z), nu1(r), 8, 4]);
    assert_eq!(call(&p, "Fmult", 1 | (0x11 << 2), GF2N, &fmult), 0);
    assert_eq!(cram_peek(&p, r, 12), le("04", 12));
    assert_eq!(specific(&p) & CARRY_OUT, 0);
    // Smult with accumulation is an XOR when the multiplier is one.
    cram_poke(&p, x, &le("f0f0", 8));
    cram_poke(&p, z, &le("ff00", 8));
    let smult = [fields(&[0, 0, 0, nu1(x), 8, nu1(z), nu1(r), 8]), 1u32.to_le_bytes().to_vec()].concat();
    assert_eq!(call(&p, "Smult", 2 | (0x09 << 2), GF2N, &smult), 0);
    assert_eq!(cram_peek(&p, r, 8), le("0ff0", 8));
    // Square: (x⁴ + x + 1)² = x⁸ + x² + 1.
    cram_poke(&p, x, &le("13", 8));
    let square = fields(&[0, 0, 0, nu1(x), 0, nu1(z), nu1(r), 0, 8]);
    assert_eq!(call(&p, "Square", 1 | (0x09 << 2), GF2N, &square), 0);
    assert_eq!(cram_peek(&p, r, 16), le("0105", 16));
    // Div: (x⁸ + 1) / (x + 1) = x⁷ + … + 1, remainder 0.
    cram_poke(&p, x, &le("0101", 8));
    cram_poke(&p, y, &le("03", 4));
    let div = fields(&[nu1(y), 0, 4, nu1(r), 0, nu1(z), nu1(x), 0, 0, 8]);
    assert_eq!(call(&p, "Div", 0, GF2N, &div), 0);
    assert_eq!(cram_peek(&p, r, 4), [0; 4]);
    assert_eq!(cram_peek(&p, z, 8), le("ff", 8));
    // GCD: {53}⁻¹ = {CA} modulo the AES polynomial (FIPS 197 §4.2).
    cram_poke(&p, x, &le("53", 8));
    cram_poke(&p, y, &le("011b", 8));
    let gcd = fields(&[0, 0, 0, nu1(x), nu1(y), nu1(r), nu1(z), 8]);
    assert_eq!(call(&p, "GCD", 0, GF2N, &gcd), 0);
    assert_eq!(cram_peek(&p, r, 8), le("ca", 8));
    assert_eq!(cram_peek(&p, z, 12), le("01", 12));
    // RedMod: x¹⁶³ mod (x¹⁶³ + x⁷ + x⁶ + x³ + 1) = x⁷ + x⁶ + x³ + 1.
    cram_poke(&p, n, &le(F163, BL + 4));
    cram_poke(&p, x, &le("080000000000000000000000000000000000000000", 2 * BL + 8));
    let redmod = fields(&[nu1(n), nu1(y), BL as u16, nu1(r), 0, 0, nu1(x)]);
    assert_eq!(call(&p, "RedMod", 0x0200, GF2N, &redmod), 0);
    assert_eq!(cram_peek(&p, r, BL + 4), le("c9", BL + 4));
}

// -- CRT, PrimeGen, Rng, QuickDualMul -------------------------------------------

#[test]
fn crt_decrypts_an_rsa_ciphertext() {
    // p = 2¹²⁷ − 1, q = 2¹⁰⁷ − 1, e = 65537; the ciphertext, EP, EQ and
    // P⁻¹ mod Q from Python's own pow().
    let p = pukcc();
    let (x, m, pre, e) = (CRAM_BASE, CRAM_BASE + 0x40, CRAM_BASE + 0x80, CRAM_BASE + 0x200);
    cram_poke(&p, m, &le("7fffffffffffffffffffffffffffffff", 20));
    cram_poke(&p, m + 20, &le("07ffffffffffffffffffffffffff", 20));
    cram_poke(&p, pre, &le("07dfbf7dfbf7dfbf7dfbf7dfbf7d", 16));
    cram_poke(
        &p,
        x,
        &le("0273ac487add2ff235e41d0327a6b9224210534ab0f5fd69835b8995968a", 48),
    );
    let exps = [
        alloc::vec![0; 4],
        le("5555aaaa5555aaaa5555aaaa5555aaa9", 16),
        alloc::vec![0; 4],
        le("056a5a95a56a5a95a56a5a95a569", 16),
    ]
    .concat();
    let masked: Vec<u8> = exps.iter().map(|b| b ^ 0xc3).collect();
    cram_poke(&p, e, &masked);
    let crt = [
        fields(&[nu1(x), nu1(m), nu1(pre), 0]),
        e.to_le_bytes().to_vec(),
        fields(&[16, 16, 0xc3, 0]),
    ]
    .concat();
    assert_eq!(call(&p, "CRT", 0x06, 0, &crt), 0);
    assert_eq!(cram_peek(&p, x, 40), le("0123456789abcdef0011223344556677", 40));
    assert_eq!(call(&p, "CRT", 0x05, 0, &crt), 0xc003, "both calculus modes");
}

#[test]
fn primegen_tests_and_generates() {
    let p = pukcc();
    let n = CRAM_BASE + 0x10;
    let block = |rounds: u16, inc: u16| fields(&[0x1100, nu1(n), 0x1200, 0x1300, 0, 0x1400, 20, 0, rounds, inc]);
    // 2¹²⁷ − 1 is prime; 2¹²⁷ + 1 is divisible by 3.
    cram_poke(&p, n, &le("7fffffffffffffffffffffffffffffff", 24));
    assert_eq!(call(&p, "PrimeGen", 0x06, 0, &block(8, 0)), 0x4002);
    cram_poke(&p, n, &le("80000000000000000000000000000001", 24));
    assert_eq!(call(&p, "PrimeGen", 0x06, 0, &block(8, 0)), 0x4001);
    // The first prime above 2¹²⁸ is 2¹²⁸ + 51 (checked in Python).
    cram_poke(&p, n, &le("0100000000000000000000000000000000", 24));
    assert_eq!(call(&p, "PrimeGen", 0x04, 0, &block(8, 40)), 0x4001, "too small an increment");
    cram_poke(&p, n, &le("0100000000000000000000000000000000", 24));
    assert_eq!(call(&p, "PrimeGen", 0x04, 0, &block(8, 100)), 0x4002);
    assert_eq!(cram_peek(&p, n, 24), le("0100000000000000000000000000000033", 24));
}

#[test]
fn rng_draws_the_stream_and_runs_the_fips_186_2_generator() {
    // The hardware option: the seeded stream, so the same seed gives the
    // same words.
    let get = fields(&[0, 0, 0, 0, 0, 0, nu1(CRAM_BASE), 16, 0, 0]);
    let a = pukcc();
    assert_eq!(call(&a, "Rng", 0x02, 0, &get), 0);
    let b = pukcc();
    assert_eq!(call(&b, "Rng", 0x02, 0, &get), 0);
    assert_eq!(cram_peek(&a, CRAM_BASE, 16), cram_peek(&b, CRAM_BASE, 16));
    assert_ne!(cram_peek(&a, CRAM_BASE, 16), [0; 16]);

    // G itself, against FIPS 186-2 Appendix 5's example: x = G(t, XKEY)
    // mod q.
    let q = N::from_le(&le("c773218c737ec8ee993b4f2ded30f48edace915f", 20));
    let xkey = N::from_le(&le("bd029bbe7f51960bcf9edb2b61f06f0feb5a38b6", 20));
    assert_eq!(
        Call::g_sha1(&xkey, 20).rem(&q),
        N::from_le(&le("2070b3223dba372fde1c0ffc7b2e3b498b260614", 20))
    );

    // The generator with a 192-bit key and two different seeds; the
    // expected values from an independent Python implementation.
    let p = pukcc();
    let (xk, xs, qb, rb, w2) = (CRAM_BASE, CRAM_BASE + 0x20, CRAM_BASE + 0x60, CRAM_BASE + 0x80, CRAM_BASE + 0x100);
    cram_poke(&p, xk, &le("0123456789abcdeffedcba98765432100f1e2d3c4b5a6978", 24));
    cram_poke(&p, xs, &le("1111111122222222333333334444444455555555", 24));
    cram_poke(&p, xs + 24, &le("99999999aaaaaaaabbbbbbbbccccccccdddddddd", 24));
    cram_poke(&p, qb, &le("c773218c737ec8ee993b4f2ded30f48edace915f", 24));
    let x931 = fields(&[nu1(xk), 0x1200, 24, nu1(xs), nu1(w2), nu1(qb), nu1(rb), 20, 1, 0]);
    assert_eq!(call(&p, "Rng", 0x04, 0, &x931), 0);
    let x = le("49d68d6a0d4ab019b96cb72ff508a256d7e8c026", 20);
    assert_eq!(cram_peek(&p, rb, 20), x);
    assert_eq!(cram_peek(&p, xs, 20), x);
    assert_eq!(cram_peek(&p, xk, 24), le("012345689c25dcbc47e1904676ca56fd2dbd320062d99a0a", 24));
    let short = fields(&[nu1(xk), 0x1200, 16, nu1(xs), nu1(w2), nu1(qb), nu1(rb), 20, 1, 0]);
    assert_eq!(call(&p, "Rng", 0x04, 0, &short), 0xc014);
    assert_eq!(call(&p, "Rng", 0x01, 0, &x931), 0xc003, "a reserved option");
}

#[test]
fn quick_dual_mul_puts_k1a_plus_k2b_behind_a() {
    let p = pukcc();
    // P, then Cns; G twice; K1 = 2, K2 = 3; a, then the result and the
    // workspace.
    let (mc, pa, pb, k, aw) = (CRAM_BASE, CRAM_BASE + 0x80, CRAM_BASE + 0x100, CRAM_BASE + 0x180, CRAM_BASE + 0x200);
    cram_poke(&p, mc, &le(P, L + 4));
    for at in [pa, pb] {
        cram_poke(&p, at, &le(GX, L + 4));
        cram_poke(&p, at + W, &le(GY, L + 4));
        cram_poke(&p, at + 2 * W, &le(ONE, L + 4));
    }
    cram_poke(&p, k, &le("02", L + 4));
    cram_poke(&p, k + W, &le("03", L + 4));
    cram_poke(&p, aw, &le(A, L + 4));
    let block = [
        [mc, pa, pb, k, aw].iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>(),
        fields(&[L as u16, L as u16]),
    ]
    .concat();
    // Windows of 2 and 3, scalars in the Crypto RAM.
    assert_eq!(call(&p, "ZpEccQuickDualMulFast", 0x32, 0, &block), 0);
    let five_x = "51590b7a515140d2d784c85608668fdfef8c82fd1f5be52421554a0dc3d033ed";
    let five_y = "e0c17da8904a727d8ae1bf36bf8a79260d012f00d4d80888d1d0bb44fda16da4";
    assert_eq!(cram_peek(&p, aw + W, L + 4), le(five_x, L + 4));
    assert_eq!(cram_peek(&p, aw + 2 * W, L + 4), le(five_y, L + 4));
    assert_eq!(cram_peek(&p, aw + 3 * W, L + 4), le(ONE, L + 4));
    assert_eq!(call(&p, "ZpEccQuickDualMulFast", 0x0011, 0, &block), 0xc003, "a window of one");
}

#[test]
fn the_stream_is_in_the_snapshot_and_a_reset_rewinds_it() {
    let get = fields(&[0, 0, 0, 0, 0, 0, nu1(CRAM_BASE), 8, 0, 0]);
    let a = pukcc();
    assert_eq!(call(&a, "Rng", 0x02, 0, &get), 0);
    let first = cram_peek(&a, CRAM_BASE, 8);
    let b = pukcc();
    periph::round_trip(&a, &b);
    assert_eq!(call(&a, "Rng", 0x02, 0, &get), 0);
    assert_eq!(call(&b, "Rng", 0x02, 0, &get), 0);
    assert_eq!(cram_peek(&a, CRAM_BASE, 8), cram_peek(&b, CRAM_BASE, 8));
    assert_ne!(cram_peek(&a, CRAM_BASE, 8), first);
    a.reset(ResetKind::Warm);
    assert_eq!(call(&a, "Rng", 0x02, 0, &get), 0);
    assert_eq!(cram_peek(&a, CRAM_BASE, 8), first);
}
