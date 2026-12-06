//! `samd51.pukcc`: the stub ROM, the calling convention, and each service
//! against values computed independently (P-256 from FIPS 186-4 D.1.2.3,
//! the RFC 6979 A.2.5 signature of "sample").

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
