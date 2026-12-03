//! pico-sdk's `double` arithmetic on the double-precision coprocessor,
//! against the host's, over a large pseudo-random corpus.
//!
//! `tests/rp2350_coproc.rs` checks a hand-picked table of operands result by
//! result. This is the other half: `tests/fixtures/rp2350-sdk/dcp_random.c`
//! draws about a hundred thousand operand pairs from a generator — spread
//! over the whole format, with the shapes that find rounding defects mixed in
//! (few significant bits, runs of ones, the edges of the range, the special
//! values) — puts each through add, subtract, multiply, divide, square root,
//! `fma`, the comparisons and the conversions, and prints one hash per
//! operation per 2048 pairs. This test draws the same operands and computes
//! the same hashes with the host's IEEE 754 arithmetic.
//!
//! The model's divide and square-root estimate tables are its own (the
//! datasheet does not print the silicon's), so what this proves is that the
//! SDK's correctly rounded sequences come out correctly rounded *on the
//! model* everywhere the corpus reaches — which is the property firmware
//! depends on. The one departure from IEEE 754 is the coprocessor's
//! (datasheet §3.6.2): denormals are zero, as operands and as results.
//!
//! ```sh
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_dcp_random
//! ```

#![cfg(feature = "machine-rp2350a")]

use std::path::PathBuf;

use rsemu::core::clock::GlobalTime;
use rsemu::host::chardev::ports;
use rsemu::machine::catalog;

const CHUNKS: usize = 48;
const PER_CHUNK: usize = 2048;

/// The fixture's generator: xorshift64.
struct Gen(u64);

impl Gen {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }

    fn wide(&mut self) -> u64 {
        let r = self.next();
        let (sign, kind, e) = (r >> 63, (r >> 56) & 15, (r >> 44) & 0x7ff);
        let m = self.next();
        match kind {
            0 => m,
            1 => SPECIALS[(e & 15) as usize],
            2 => make(sign, 1 + e % 70, m),
            3 => make(sign, 0x7fe - e % 70, m),
            4 => make(sign, 0x3ff - 40 + e % 80, m & !(!0u64 >> (1 + (r & 31)))),
            5 => make(sign, 0x3ff - 40 + e % 80, m | (!0u64 >> (12 + (r & 31)))),
            6 => make(sign, 0x3ff + e % 64, m),
            _ => make(sign, 0x3ff - 60 + e % 120, m),
        }
    }

    fn middle(&mut self) -> u64 {
        let r = self.next();
        let mut m = self.next();
        if (r >> 56) & 7 == 0 {
            m &= !(!0u64 >> (1 + (r & 31)));
        }
        make(r >> 63, 0x3ff - 100 + ((r >> 44) & 0x7ff) % 200, m)
    }
}

const SPECIALS: [u64; 16] = [
    0x0000000000000000,
    0x8000000000000000,
    0x7ff0000000000000,
    0xfff0000000000000,
    0x7ff8000000000000,
    0x0000000000000001,
    0x000fffffffffffff,
    0x0010000000000000,
    0x0010000000000001,
    0x7fefffffffffffff,
    0x3ff0000000000000,
    0xbff0000000000000,
    0x3fefffffffffffff,
    0x3ff0000000000001,
    0x4340000000000000,
    0x433fffffffffffff,
];

fn make(sign: u64, exponent: u64, mantissa: u64) -> u64 {
    sign << 63 | (exponent & 0x7ff) << 52 | (mantissa & 0x000f_ffff_ffff_ffff)
}

fn fold(mut h: u64, v: u64) -> u64 {
    for i in 0..8 {
        h ^= (v >> (8 * i)) & 0xff;
        h = h.wrapping_mul(0x100_0000_01b3);
    }
    h
}

fn fold_double(h: u64, x: f64) -> u64 {
    fold(
        h,
        if x.is_nan() {
            0x7ff8_0000_0000_0000
        } else {
            x.to_bits()
        },
    )
}

/// A denormal is a zero of its sign.
fn flush(x: f64) -> f64 {
    if x.is_subnormal() {
        0f64.copysign(x)
    } else {
        x
    }
}

/// A product or quotient rounded to 53 bits whatever its exponent and only
/// then flushed: where the host's answer is in or beside the denormal range
/// — where it rounded to fewer bits — redo it 300 binary places up.
fn scaled(x: f64, y: f64, op: impl Fn(f64, f64) -> f64) -> f64 {
    let (x, y) = (flush(x), flush(y));
    let r = op(x, y);
    if r == 0.0 && (x == 0.0 || y == 0.0 || !y.is_finite()) {
        return r;
    }
    if !r.is_finite() || r.abs() > f64::MIN_POSITIVE * 4.0 {
        return r;
    }
    let up = 2f64.powi(300);
    let high = op(x * up, y);
    if high.abs() < f64::MIN_POSITIVE * up {
        0f64.copysign(high)
    } else {
        high / up
    }
}

const OPS: [&str; 10] = [
    "add",
    "subtract",
    "multiply",
    "divide",
    "sqrt",
    "fma",
    "compare",
    "double to integer",
    "double to float",
    "integer to double",
];

/// What the fixture prints for one chunk, computed here.
fn chunk(g: &mut Gen) -> [u64; 10] {
    let mut h = [0xcbf2_9ce4_8422_2325u64; 10];
    for _ in 0..PER_CHUNK {
        let (x, y) = (f64::from_bits(g.wide()), f64::from_bits(g.wide()));
        let (fx, fy) = (flush(x), flush(y));
        h[0] = fold_double(h[0], flush(fx + fy));
        h[1] = fold_double(h[1], flush(fx - fy));
        h[2] = fold_double(h[2], scaled(x, y, |a, b| a * b));
        h[3] = fold_double(h[3], scaled(x, y, |a, b| a / b));
        h[4] = fold_double(h[4], fx.sqrt());
        h[6] = fold(
            h[6],
            u64::from(fx < fy)
                | u64::from(fx <= fy) << 1
                | u64::from(fx == fy) << 2
                | u64::from(fx >= fy) << 3
                | u64::from(fx > fy) << 4,
        );
        if !x.is_nan() {
            h[7] = fold(h[7], u64::from(fx as i32 as u32));
            h[7] = fold(h[7], u64::from(fx as u32));
            h[7] = fold(h[7], fx as i64 as u64);
            h[7] = fold(h[7], fx as u64);
        }
        let single = fx as f32;
        let single = if single.is_subnormal() {
            0f32.copysign(single)
        } else {
            single
        };
        h[8] = fold(
            h[8],
            if single.is_nan() {
                0x7fc0_0000
            } else {
                u64::from(single.to_bits())
            },
        );
        h[8] = fold_double(h[8], f64::from(single));
        let bits = y.to_bits();
        h[9] = fold_double(h[9], bits as i64 as f64);
        h[9] = fold_double(h[9], bits as f64);
        h[9] = fold_double(h[9], f64::from(bits as i32));
        h[9] = fold_double(h[9], f64::from(bits as u32));
        let (p, q, r) = (
            f64::from_bits(g.middle()),
            f64::from_bits(g.middle()),
            f64::from_bits(g.middle()),
        );
        h[5] = fold_double(h[5], p.mul_add(q, r));
    }
    h
}

#[test]
fn a_hundred_thousand_random_doubles_come_out_as_the_host_computes_them() {
    let Some(dir) = std::env::var_os("RSEMU_RP2350_DIR").map(PathBuf::from) else {
        eprintln!("RSEMU_RP2350_DIR is not set: skipping (scripts/fetch-testdata.sh rp2350)");
        return;
    };
    let firmware = std::fs::read(dir.join("build-sdk/dcp_random.bin"))
        .unwrap_or_else(|e| panic!("dcp_random.bin: {e} (rerun scripts/fetch-testdata.sh rp2350)"));
    let rom = std::fs::read(dir.join("bootrom-a2/bootrom-combined.bin")).expect("the ROM image");
    let entry = catalog::machine("rp2350a").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("bootrom", rom);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let mut machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("rp2350a does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("UART0 opened it");
    let mut out = String::new();
    for _ in 0..60_000 {
        machine
            .run_for(GlobalTime::from_nanos(1_000_000))
            .expect("it runs");
        out.push_str(&String::from_utf8_lossy(&console.drain()));
        if out.contains("done\r\n") {
            break;
        }
    }
    assert!(out.contains("done\r\n"), "it did not finish: {out:?}");
    let mut g = Gen(0x9e37_79b9_7f4a_7c15);
    let mut seen = 0;
    let mut wrong = Vec::new();
    for line in out.lines() {
        let fields: Vec<&str> = line.split_whitespace().collect();
        if fields.first() != Some(&"c") {
            continue;
        }
        assert_eq!(fields[1].parse::<usize>().unwrap(), seen, "{line}");
        let want = chunk(&mut g);
        for (op, (got, want)) in fields[2..].iter().zip(want).enumerate() {
            let got = u64::from_str_radix(got, 16).expect("a hash");
            if got != want {
                wrong.push(format!("chunk {seen}: {}", OPS[op]));
            }
        }
        seen += 1;
    }
    assert_eq!(seen, CHUNKS, "{out:?}");
    assert!(wrong.is_empty(), "{} hashes differ: {wrong:?}", wrong.len());
}
