use super::*;
use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

// An independent reference: schoolbook arithmetic with binary long
// division, no Montgomery anywhere.

fn ge(a: &[u32], b: &[u32]) -> bool {
    !less(a, b)
}

fn sub_in(a: &mut [u32], b: &[u32]) {
    let mut borrow = 0i64;
    for (x, y) in a.iter_mut().zip(b) {
        let d = i64::from(*x) - i64::from(*y) - borrow;
        *x = d as u32;
        borrow = i64::from(d < 0);
    }
}

/// `a` mod `m`, `m.len()` words, by shift-and-subtract.
fn reduce(a: &[u32], m: &[u32]) -> Vec<u32> {
    let n = m.len();
    let mut r = vec![0u32; n + 1];
    let mut mm = m.to_vec();
    mm.push(0);
    for bit in (0..32 * a.len()).rev() {
        let mut carry = a[bit / 32] >> (bit % 32) & 1;
        for w in &mut r {
            let next = *w >> 31;
            *w = *w << 1 | carry;
            carry = next;
        }
        if ge(&r, &mm) {
            sub_in(&mut r, &mm);
        }
    }
    r.truncate(n);
    r
}

fn mulmod(a: &[u32], b: &[u32], m: &[u32]) -> Vec<u32> {
    reduce(&mul(a, b), m)
}

fn powmod(x: &[u32], y: &[u32], m: &[u32]) -> Vec<u32> {
    let n = m.len();
    let mut one = vec![0u32; n];
    one[0] = 1;
    let mut acc = reduce(&one, m);
    let x = reduce(x, m);
    for bit in (0..32 * y.len()).rev() {
        acc = mulmod(&acc, &acc, m);
        if y[bit / 32] >> (bit % 32) & 1 != 0 {
            acc = mulmod(&acc, &x, m);
        }
    }
    acc
}

/// −m⁻¹ mod 2³² by Newton's iteration.
fn m_prime(m0: u32) -> u32 {
    let mut inv = m0;
    for _ in 0..5 {
        inv = inv.wrapping_mul(2u32.wrapping_sub(m0.wrapping_mul(inv)));
    }
    inv.wrapping_neg()
}

/// R² mod m.
fn r2(m: &[u32]) -> Vec<u32> {
    let mut big = vec![0u32; 2 * m.len() + 1];
    big[2 * m.len()] = 1;
    reduce(&big, m)
}

/// Deterministic filler (xorshift32).
fn numbers(seed: u32, n: usize) -> Vec<u32> {
    let mut s = seed;
    (0..n)
        .map(|_| {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            s
        })
        .collect()
}

fn load(rsa: &Rsa, base: u32, words: &[u32]) {
    for (i, w) in words.iter().enumerate() {
        rsa.regs.write(base + 4 * i as u32, *w, !0);
    }
}

fn z(rsa: &Rsa, n: usize) -> Vec<u32> {
    (0..n).map(|i| rsa.peek(Z_MEM + 4 * i as u32)).collect()
}

/// A modulus: odd, top bit set, below every operand's natural range.
fn modulus(seed: u32, n: usize) -> Vec<u32> {
    let mut m = numbers(seed, n);
    m[0] |= 1;
    m[n - 1] |= 0x8000_0000;
    m
}

#[test]
fn s3_textbook_modexp() {
    // 4^13 mod 497 = 445, one 32-bit word.
    let rsa = Rsa::for_chip(Chip::Esp32S3);
    rsa.regs.write(S3_MODE, 0, !0);
    rsa.regs.write(M_PRIME, m_prime(497), !0);
    load(&rsa, M_MEM, &[497]);
    load(&rsa, X_MEM, &[4]);
    load(&rsa, Y_MEM, &[13]);
    load(&rsa, Z_MEM, &[((1u128 << 64) % 497) as u32]);
    rsa.regs.write(S3_MODEXP_START, 1, !0);
    assert_eq!(z(&rsa, 1), [445]);
    assert_eq!(rsa.peek(S3_IDLE), 1);
}

#[test]
fn esp32_modexp_512_matches_the_reference() {
    let rsa = Rsa::for_chip(Chip::Esp32);
    let irq = Probe::new();
    rsa.connect("irq", probe_wire(&irq)).unwrap();
    rsa.announce("");
    let n = 16;
    let m = modulus(1, n);
    let x = reduce(&numbers(2, n), &m);
    // A full-width exponent would make the reference slow in debug
    // builds; 65537 and a 64-bit one exercise the same paths.
    for y in [vec![65537u32], numbers(3, 2)] {
        let mut yy = y.clone();
        yy.resize(n, 0);
        rsa.regs.write(ESP32_MODEXP_MODE, 0, !0);
        load(&rsa, M_MEM, &m);
        load(&rsa, X_MEM, &x);
        load(&rsa, Y_MEM, &yy);
        load(&rsa, Z_MEM, &r2(&m));
        rsa.regs.write(M_PRIME, m_prime(m[0]), !0);
        rsa.regs.write(ESP32_MODEXP_START, 1, !0);
        assert_eq!(z(&rsa, n), powmod(&x, &y, &m));
        assert_eq!(rsa.peek(ESP32_INTERRUPT), 1);
        assert!(irq.high());
        rsa.regs.write(ESP32_INTERRUPT, 1, !0);
        assert_eq!(rsa.peek(ESP32_INTERRUPT), 0);
        assert!(!irq.high());
    }
    assert_eq!(irq.rises(), 2, "one edge per operation");
    assert_eq!(rsa.peek(ESP32_CLEAN), 1);
}

#[test]
fn esp32_two_round_modmult_and_multiplication() {
    let rsa = Rsa::for_chip(Chip::Esp32);
    let n = 32; // 1024 bits
    let m = modulus(4, n);
    let x = reduce(&numbers(5, n), &m);
    let y = reduce(&numbers(6, n), &m);
    // §15.3.3: X and r first, then Y in X's place.
    rsa.regs.write(ESP32_MULT_MODE, 1, !0);
    load(&rsa, M_MEM, &m);
    load(&rsa, X_MEM, &x);
    load(&rsa, Z_MEM, &r2(&m));
    rsa.regs.write(M_PRIME, m_prime(m[0]), !0);
    rsa.regs.write(ESP32_MULT_START, 1, !0);
    rsa.regs.write(ESP32_INTERRUPT, 1, !0);
    load(&rsa, X_MEM, &y);
    rsa.regs.write(ESP32_MULT_START, 1, !0);
    assert_eq!(z(&rsa, n), mulmod(&x, &y, &m));

    // §15.3.4: 1024 × 1024 → 2048 bits, mode 2048/512 − 1 + 8 = 11.
    let a = numbers(7, n);
    let b = numbers(8, n);
    let mut xh = a.clone();
    xh.resize(2 * n, 0);
    let mut yh = vec![0u32; n];
    yh.extend_from_slice(&b);
    rsa.regs.write(ESP32_MULT_MODE, 11, !0);
    load(&rsa, X_MEM, &xh);
    load(&rsa, Z_MEM, &yh);
    rsa.regs.write(ESP32_MULT_START, 1, !0);
    assert_eq!(z(&rsa, 2 * n), mul(&a, &b));
}

#[test]
fn s3_modmult_mult_and_search() {
    let rsa = Rsa::for_chip(Chip::Esp32S3);
    let irq = Probe::new();
    rsa.connect("irq", probe_wire(&irq)).unwrap();
    rsa.announce("");
    let n = 6; // 192 bits: any multiple of 32 is allowed
    let m = modulus(9, n);
    let x = reduce(&numbers(10, n), &m);
    let y = reduce(&numbers(11, n), &m);
    rsa.regs.write(S3_MODE, n as u32 - 1, !0);
    rsa.regs.write(M_PRIME, m_prime(m[0]), !0);
    load(&rsa, M_MEM, &m);
    load(&rsa, X_MEM, &x);
    load(&rsa, Y_MEM, &y);
    load(&rsa, Z_MEM, &r2(&m));
    rsa.regs.write(S3_MODMULT_START, 1, !0);
    assert_eq!(z(&rsa, n), mulmod(&x, &y, &m));
    assert!(irq.high(), "interrupt enabled out of reset");
    rsa.regs.write(S3_CLEAR_INTERRUPT, 1, !0);
    assert!(!irq.high());

    // Search: Y = 0b1011 with the position at bit 3 is exact; at bit 1
    // the top bits are dropped, giving X^3.
    let mut e = vec![0u32; n];
    e[0] = 0b1011;
    load(&rsa, Y_MEM, &e);
    rsa.regs.write(S3_SEARCH_ENABLE, 1, !0);
    rsa.regs.write(S3_CONSTANT_TIME, 0, !0);
    for (pos, exp) in [(3, 0b1011u32), (1, 0b11)] {
        load(&rsa, X_MEM, &x);
        load(&rsa, Z_MEM, &r2(&m));
        rsa.regs.write(S3_SEARCH_POS, pos, !0);
        rsa.regs.write(S3_MODEXP_START, 1, !0);
        assert_eq!(z(&rsa, n), powmod(&x, &[exp], &m));
    }

    // Multiplication, mode 2N/32 − 1.
    rsa.regs.write(S3_INTERRUPT_ENA, 0, !0);
    let a = numbers(12, n);
    let b = numbers(13, n);
    let mut yh = vec![0u32; n];
    yh.extend_from_slice(&b);
    rsa.regs.write(S3_MODE, 2 * n as u32 - 1, !0);
    load(&rsa, X_MEM, &a);
    load(&rsa, Z_MEM, &yh);
    rsa.regs.write(S3_MULT_START, 1, !0);
    assert_eq!(z(&rsa, 2 * n), mul(&a, &b));
    assert!(!irq.high(), "masked");
}

#[test]
fn s3_registers_and_write_only_memories() {
    let rsa = Rsa::for_chip(Chip::Esp32S3);
    assert_eq!(rsa.peek(S3_DATE), S3_DATE_RESET);
    assert_eq!(rsa.peek(S3_CONSTANT_TIME), 1);
    assert_eq!(rsa.peek(S3_INTERRUPT_ENA), 1);
    assert_eq!(rsa.peek(S3_CLEAN), 1);
    rsa.regs.write(X_MEM + 8, 0x55, !0);
    assert_eq!(
        rsa.regs.read(X_MEM + 8, false),
        0,
        "write-only to the guest"
    );
    assert_eq!(rsa.peek(X_MEM + 8), 0x55, "visible to a debugger");
    rsa.regs.write(Z_MEM, 0x66, 0xff);
    assert_eq!(rsa.regs.read(Z_MEM, false), 0x66);
}

#[test]
fn a_snapshot_round_trips() {
    for chip in [Chip::Esp32, Chip::Esp32S3] {
        let rsa = Rsa::for_chip(chip);
        load(&rsa, M_MEM, &modulus(20, 16));
        load(&rsa, X_MEM, &numbers(21, 16));
        load(&rsa, Y_MEM, &numbers(22, 3));
        rsa.regs.write(M_PRIME, 0x1234_5678, !0);
        rsa.regs.write(0x80c, 1, !0);
        rsa.regs.write(0x828, 77, !0);
        let restored = Rsa::for_chip(chip);
        snapshot_round_trip(&rsa, &restored, CLASS_NAME, STATE_VERSION);
        let want = rsa.regs.state.lock().clone();
        assert_eq!(*restored.regs.state.lock(), want);
    }
}
