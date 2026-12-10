//! Tests for the JPEG codec: the decoder against T.81 and a reference
//! inverse DCT, the register file against RM0399 §36.
//!
//! The images are made here, by a small baseline encoder written from T.81
//! (Annex B's syntax, F.1.2's Huffman coding, C.2's code assignment): it
//! takes quantized coefficients rather than pixels, so every block's
//! expected samples follow from A.3.3 directly.

use super::decode::{
    AC_CHR_BITS, AC_CHR_VALS, AC_LUM_BITS, AC_LUM_VALS, DC_CHR_BITS, DC_LUM_BITS, DC_VALS, Huffman,
    ZIGZAG, idct, zigzag_reference,
};
use super::*;

use alloc::vec::Vec;

use crate::core::props::{Props, Value};
use crate::core::registry::Registry;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::AtomicU32;
use crate::core::wire::{Wire, WireIdAllocator, WireSink};

// ---------------------------------------------------------------------------
// a baseline encoder
// ---------------------------------------------------------------------------

/// C.2: each value's code and length.
fn codes(bits: &[u8; 16], vals: &[u8]) -> [(u16, u8); 256] {
    let mut out = [(0u16, 0u8); 256];
    let (mut code, mut k) = (0u16, 0);
    for len in 1..=16u8 {
        for _ in 0..bits[usize::from(len) - 1] {
            out[usize::from(vals[k])] = (code, len);
            code += 1;
            k += 1;
        }
        code <<= 1;
    }
    out
}

/// F.1.2.3: bits most significant first, a zero stuffed after each `0xff`.
#[derive(Default)]
struct BitWriter {
    out: Vec<u8>,
    acc: u32,
    n: u32,
}

impl BitWriter {
    fn put(&mut self, value: u32, len: u32) {
        for i in (0..len).rev() {
            self.acc = (self.acc << 1) | ((value >> i) & 1);
            self.n += 1;
            if self.n == 8 {
                let byte = self.acc as u8;
                self.out.push(byte);
                if byte == 0xff {
                    self.out.push(0);
                }
                self.acc = 0;
                self.n = 0;
            }
        }
    }

    /// Pad the last byte with ones (F.1.2.3).
    fn flush(&mut self) {
        while self.n != 0 {
            self.put(1, 1);
        }
    }
}

/// The category `SSSS` of a value and its additional bits (F.1.2.1).
fn category(v: i32) -> (u32, u32) {
    let s = 32 - v.unsigned_abs().leading_zeros();
    let bits = if v < 0 { (v - 1) as u32 } else { v as u32 };
    (s, bits & ((1 << s) - 1))
}

/// One component of a test image: sampling factors and its tables (0 for
/// the first component, 1 for the others).
#[derive(Clone, Copy)]
struct Comp {
    h: u8,
    v: u8,
    table: u8,
}

struct Image {
    width: u16,
    height: u16,
    comps: Vec<Comp>,
    qt: [[u8; 64]; 2],
    /// Each MCU's blocks in codec order, quantized, in zig-zag order.
    mcus: Vec<Vec<[i32; 64]>>,
    dht: bool,
    restart: u16,
}

impl Image {
    fn encode(&self) -> Vec<u8> {
        let tables = [
            (
                codes(&DC_LUM_BITS, &DC_VALS),
                codes(&AC_LUM_BITS, &AC_LUM_VALS),
            ),
            (
                codes(&DC_CHR_BITS, &DC_VALS),
                codes(&AC_CHR_BITS, &AC_CHR_VALS),
            ),
        ];
        let mut out = vec![0xff, 0xd8];
        // An APP0 the codec skips.
        out.extend([0xff, 0xe0, 0x00, 0x06, b'r', b's', b'e', b'm']);
        let seg = |out: &mut Vec<u8>, m: u8, body: &[u8]| {
            out.extend([0xff, m]);
            out.extend(((body.len() + 2) as u16).to_be_bytes());
            out.extend(body);
        };
        let mut dqt = Vec::new();
        for (t, q) in self.qt.iter().enumerate() {
            dqt.push(t as u8);
            dqt.extend(q);
        }
        seg(&mut out, 0xdb, &dqt);
        let mut sof = vec![8];
        sof.extend(self.height.to_be_bytes());
        sof.extend(self.width.to_be_bytes());
        sof.push(self.comps.len() as u8);
        for (i, c) in self.comps.iter().enumerate() {
            sof.extend([i as u8 + 1, (c.h << 4) | c.v, c.table]);
        }
        seg(&mut out, 0xc0, &sof);
        if self.dht {
            let mut dht = Vec::new();
            for (class, id, bits, vals) in [
                (0u8, 0u8, &DC_LUM_BITS, &DC_VALS[..]),
                (1, 0, &AC_LUM_BITS, &AC_LUM_VALS[..]),
                (0, 1, &DC_CHR_BITS, &DC_VALS[..]),
                (1, 1, &AC_CHR_BITS, &AC_CHR_VALS[..]),
            ] {
                dht.push((class << 4) | id);
                dht.extend(bits);
                dht.extend(vals);
            }
            seg(&mut out, 0xc4, &dht);
        }
        if self.restart > 0 {
            seg(&mut out, 0xdd, &self.restart.to_be_bytes());
        }
        let mut sos = vec![self.comps.len() as u8];
        for (i, c) in self.comps.iter().enumerate() {
            sos.extend([i as u8 + 1, (c.table << 4) | c.table]);
        }
        sos.extend([0, 63, 0]);
        seg(&mut out, 0xda, &sos);

        let mut w = BitWriter::default();
        let mut pred = vec![0i32; self.comps.len()];
        for (m, mcu) in self.mcus.iter().enumerate() {
            if self.restart > 0 && m > 0 && m % usize::from(self.restart) == 0 {
                w.flush();
                w.out
                    .extend([0xff, 0xd0 + ((m / usize::from(self.restart) - 1) % 8) as u8]);
                pred.iter_mut().for_each(|p| *p = 0);
            }
            let mut blocks = mcu.iter();
            for (ci, c) in self.comps.iter().enumerate() {
                let n = if self.comps.len() == 1 { 1 } else { c.h * c.v };
                let (dc, ac) = &tables[usize::from(c.table)];
                for _ in 0..n {
                    let zz = blocks.next().expect("a block");
                    let (s, bits) = category(zz[0] - pred[ci]);
                    pred[ci] = zz[0];
                    let (code, len) = dc[s as usize];
                    w.put(u32::from(code), u32::from(len));
                    w.put(bits, s);
                    let mut run = 0;
                    for &v in &zz[1..] {
                        if v == 0 {
                            run += 1;
                            continue;
                        }
                        while run > 15 {
                            let (code, len) = ac[0xf0];
                            w.put(u32::from(code), u32::from(len));
                            run -= 16;
                        }
                        let (s, bits) = category(v);
                        let (code, len) = ac[((run << 4) | s) as usize];
                        w.put(u32::from(code), u32::from(len));
                        w.put(bits, s);
                        run = 0;
                    }
                    if run > 0 {
                        let (code, len) = ac[0];
                        w.put(u32::from(code), u32::from(len));
                    }
                }
            }
        }
        w.flush();
        out.extend(w.out);
        out.extend([0xff, 0xd9]);
        out
    }

    /// What the codec should put in its output FIFO, as bytes: each block
    /// through a floating-point A.3.3.
    fn expected(&self) -> Vec<u8> {
        let mut out = Vec::new();
        for mcu in &self.mcus {
            let mut blocks = mcu.iter();
            for c in &self.comps {
                let n = if self.comps.len() == 1 { 1 } else { c.h * c.v };
                for _ in 0..n {
                    let zz = blocks.next().unwrap();
                    let q = &self.qt[usize::from(c.table)];
                    let mut f = [0f64; 64];
                    for k in 0..64 {
                        f[usize::from(ZIGZAG[k])] = f64::from(zz[k] * i32::from(q[k]));
                    }
                    out.extend(reference_idct(&f));
                }
            }
        }
        out
    }
}

fn reference_idct(f: &[f64; 64]) -> [u8; 64] {
    let c = |u: usize| {
        if u == 0 {
            core::f64::consts::FRAC_1_SQRT_2
        } else {
            1.0
        }
    };
    let mut out = [0u8; 64];
    for y in 0..8 {
        for x in 0..8 {
            let mut s = 0.0;
            for v in 0..8 {
                for u in 0..8 {
                    s += c(u)
                        * c(v)
                        * f[v * 8 + u]
                        * libm_cos((2 * x + 1) as f64 * u as f64 * core::f64::consts::PI / 16.0)
                        * libm_cos((2 * y + 1) as f64 * v as f64 * core::f64::consts::PI / 16.0);
                }
            }
            let v = s / 4.0 + 128.0;
            let rounded = if v >= 0.0 {
                (v + 0.5) as i64
            } else {
                (v - 0.5) as i64
            };
            out[y * 8 + x] = rounded.clamp(0, 255) as u8;
        }
    }
    out
}

/// `cos`, without `std`: a Taylor series after reducing into [-π, π].
fn libm_cos(x: f64) -> f64 {
    let tau = 2.0 * core::f64::consts::PI;
    let mut x = x % tau;
    if x > core::f64::consts::PI {
        x -= tau;
    }
    let (mut term, mut sum) = (1.0, 1.0);
    for n in 1..30 {
        term *= -x * x / f64::from((2 * n - 1) * (2 * n));
        sum += term;
    }
    sum
}

/// A deterministic stream of small numbers.
struct Lcg(u32);

impl Lcg {
    fn next(&mut self, span: i32) -> i32 {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        ((self.0 >> 16) % (2 * span as u32 + 1)) as i32 - span
    }
}

/// A block with a DC value and a few low-frequency AC terms.
fn block(rng: &mut Lcg) -> [i32; 64] {
    let mut zz = [0i32; 64];
    zz[0] = rng.next(40);
    for coef in &mut zz[1..12] {
        if rng.next(2) != 0 {
            *coef = rng.next(12);
        }
    }
    // One far out, past a run of more than sixteen zeros (ZRL).
    zz[40] = rng.next(3);
    zz
}

fn qtables() -> [[u8; 64]; 2] {
    let mut qt = [[0u8; 64]; 2];
    for k in 0..64 {
        qt[0][k] = 2 + (k / 4) as u8;
        qt[1][k] = 3 + (k / 3) as u8;
    }
    qt
}

fn image(width: u16, height: u16, comps: Vec<Comp>, dht: bool, restart: u16, seed: u32) -> Image {
    let hmax = comps.iter().map(|c| c.h).max().unwrap();
    let vmax = comps.iter().map(|c| c.v).max().unwrap();
    let (mx, my) = if comps.len() == 1 {
        (width.div_ceil(8), height.div_ceil(8))
    } else {
        (
            width.div_ceil(8 * u16::from(hmax)),
            height.div_ceil(8 * u16::from(vmax)),
        )
    };
    let per: u8 = if comps.len() == 1 {
        1
    } else {
        comps.iter().map(|c| c.h * c.v).sum()
    };
    let mut rng = Lcg(seed);
    let mcus = (0..u32::from(mx) * u32::from(my))
        .map(|_| (0..per).map(|_| block(&mut rng)).collect())
        .collect();
    Image {
        width,
        height,
        comps,
        qt: qtables(),
        mcus,
        dht,
        restart,
    }
}

fn ycbcr(h: u8, v: u8) -> Vec<Comp> {
    vec![
        Comp { h, v, table: 0 },
        Comp {
            h: 1,
            v: 1,
            table: 1,
        },
        Comp {
            h: 1,
            v: 1,
            table: 1,
        },
    ]
}

fn gray() -> Vec<Comp> {
    vec![Comp {
        h: 1,
        v: 1,
        table: 0,
    }]
}

// ---------------------------------------------------------------------------
// the rig
// ---------------------------------------------------------------------------

#[derive(Debug, Default)]
struct Probe {
    high: AtomicU32,
}

impl Probe {
    fn is_high(&self) -> bool {
        self.high.load(Ordering::Relaxed) != 0
    }
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.high
            .store(u32::from(level.is_high()), Ordering::Relaxed);
    }
}

struct Rig {
    dev: Jpeg,
    regs: Registers,
    probes: Vec<Arc<Probe>>,
    _wires: Vec<Arc<Wire>>,
}

impl Rig {
    fn new() -> Rig {
        Rig::with_variant(Variant::H7)
    }

    fn with_variant(variant: Variant) -> Rig {
        let dev = Jpeg::with_variant(variant);
        let regs = Registers {
            shared: Arc::clone(&dev.shared),
        };
        let ids = WireIdAllocator::new();
        let mut probes = Vec::new();
        let mut wires = Vec::new();
        for pin in OUTPUTS {
            let id = ids.alloc();
            let probe = Arc::new(Probe::default());
            let wire = Wire::builder()
                .source(id)
                .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
                .build_shared();
            Device::connect(&dev, pin, WireSource::new(Arc::clone(&wire), id)).unwrap();
            probes.push(probe);
            wires.push(wire);
        }
        Rig {
            dev,
            regs,
            probes,
            _wires: wires,
        }
    }

    fn pin(&self, name: &str) -> bool {
        let i = OUTPUTS.iter().position(|p| *p == name).unwrap();
        self.probes[i].is_high()
    }

    fn poke(&self, offset: u64, value: u32) {
        self.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a word write");
    }

    fn peek(&self, offset: u64) -> u32 {
        let mut bytes = [0u8; 4];
        self.regs
            .read(offset, &mut bytes, MemAttrs::DEFAULT)
            .expect("a word read");
        u32::from_le_bytes(bytes)
    }

    fn peek_debug(&self, offset: u64) -> u32 {
        let mut bytes = [0u8; 4];
        self.regs
            .read(offset, &mut bytes, MemAttrs::DEBUG)
            .expect("a debug read");
        u32::from_le_bytes(bytes)
    }

    fn tick(&self, ticks: u64) {
        let now = Device::current_tick(&self.dev);
        Device::advance_to(&self.dev, now + ticks);
    }

    fn now(&self) -> u64 {
        Device::current_tick(&self.dev)
    }

    /// Enable the codec for a decode with the header in the stream.
    fn arm(&self, cr: u32) {
        self.poke(CR, CR_JCEN | cr);
        self.poke(CONFR1, CONFR1_DE | CONFR1_HDR);
        self.poke(CR, CR_JCEN | CR_IFF | CR_OFF | cr);
        self.poke(CONFR0, CONFR0_START);
    }

    /// Feed `stream` through `DIR` as the FIFO takes it, `chunk` words at
    /// most between two looks at the clock, and drain `DOR`, until the end of
    /// the conversion. Returns the output bytes.
    fn run(&self, stream: &[u8], chunk: usize) -> Vec<u8> {
        let words: Vec<u32> = stream
            .chunks(4)
            .map(|c| {
                let mut w = [0u8; 4];
                w[..c.len()].copy_from_slice(c);
                u32::from_le_bytes(w)
            })
            .collect();
        let mut next = 0;
        let mut out = Vec::new();
        for _ in 0..1_000_000 {
            let mut fed = 0;
            while next < words.len() && fed < chunk && self.peek(SR) & SR_IFNFF != 0 {
                self.poke(DIR, words[next]);
                next += 1;
                fed += 1;
            }
            while self.peek(SR) & SR_OFNEF != 0 {
                out.extend(self.peek(DOR).to_le_bytes());
            }
            let sr = self.peek(SR);
            if sr & SR_EOCF != 0 && sr & SR_OFNEF == 0 {
                return out;
            }
            match Device::next_event_tick(&self.dev) {
                Some(at) => Device::advance_to(&self.dev, at),
                None => self.tick(1),
            }
        }
        panic!("the conversion never ended");
    }
}

fn assert_close(got: &[u8], want: &[u8]) {
    assert_eq!(got.len(), want.len(), "output length");
    for (i, (g, w)) in got.iter().zip(want).enumerate() {
        assert!(
            (i32::from(*g) - i32::from(*w)).abs() <= 1,
            "sample {i} (block {}, ({}, {})): {g} against {w}",
            i / 64,
            i % 8,
            (i % 64) / 8
        );
    }
}

fn hash(bytes: &[u8]) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for &b in bytes {
        h = (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
    }
    h
}

fn snapshot(dev: &Jpeg) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("jpeg", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("jpeg", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(dev, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(dev: &Jpeg, bytes: &[u8]) {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("jpeg", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(dev, &mut chunk.reader()).unwrap();
}

// ---------------------------------------------------------------------------
// the decoder's parts
// ---------------------------------------------------------------------------

#[test]
fn the_zigzag_table_is_figure_a6() {
    assert_eq!(ZIGZAG, zigzag_reference());
}

#[test]
fn the_annex_k_tables_are_complete_prefix_codes() {
    for (bits, vals) in [
        (&DC_LUM_BITS, &DC_VALS[..]),
        (&DC_CHR_BITS, &DC_VALS[..]),
        (&AC_LUM_BITS, &AC_LUM_VALS[..]),
        (&AC_CHR_BITS, &AC_CHR_VALS[..]),
    ] {
        assert!(Huffman::new(bits, vals).is_some());
        let total: usize = bits.iter().map(|&b| usize::from(b)).sum();
        assert_eq!(total, vals.len());
    }
    // Too many codes of one length is not a table.
    let mut bits = [0u8; 16];
    bits[0] = 3;
    assert!(Huffman::new(&bits, &[0, 1, 2]).is_none());
}

#[test]
fn the_integer_idct_is_within_one_of_a33() {
    let mut rng = Lcg(7);
    for _ in 0..200 {
        let mut coef = [0i32; 64];
        let mut f = [0f64; 64];
        for k in 0..64 {
            let span = if k == 0 {
                1000
            } else {
                200 / (1 + k as i32 / 4)
            };
            let v = rng.next(span);
            coef[k] = v;
            f[k] = f64::from(v);
        }
        let got = idct(&coef);
        let want = reference_idct(&f);
        assert_close(&got, &want);
    }
}

// ---------------------------------------------------------------------------
// decoding through the registers
// ---------------------------------------------------------------------------

#[test]
fn a_420_image_decodes_into_mcus_of_four_y_blocks_then_cb_and_cr() {
    let img = image(32, 16, ycbcr(2, 2), true, 0, 1);
    let rig = Rig::new();
    rig.arm(0);
    let out = rig.run(&img.encode(), usize::MAX);
    assert_eq!(out.len(), 2 * 6 * 64, "two MCUs of six blocks");
    assert_close(&out, &img.expected());

    // The header, as the codec read it.
    let confr1 = rig.peek(CONFR1);
    assert_eq!(confr1 & 3, 2, "NF: three components");
    assert_eq!((confr1 >> 4) & 3, 0b01, "COLSPACE: YCbCr");
    assert_eq!((confr1 >> 6) & 3, 2, "NS: three in the scan");
    assert_eq!(confr1 & (CONFR1_DE | CONFR1_HDR), CONFR1_DE | CONFR1_HDR);
    assert_eq!(confr1 >> 16, 16, "YSIZE");
    assert_eq!(rig.peek(CONFR2), 1, "NMCU: two, less one");
    assert_eq!(rig.peek(CONFR3) >> 16, 32, "XSIZE");
    // Y: HSF 2, VSF 2, NB 3, QT 0, tables 0; Cb/Cr: 1x1, NB 0, QT 1, tables 1.
    assert_eq!(rig.peek(CONFR4), 0x2230);
    assert_eq!(rig.peek(CONFR4 + 4), 0x1107);
    assert_eq!(rig.peek(CONFR4 + 8), 0x1107);
    let sr = rig.peek(SR);
    assert_ne!(sr & SR_HPDF, 0, "HPDF");
    assert_ne!(sr & SR_EOCF, 0, "EOCF");
    assert_eq!(sr & SR_COF, 0, "COF falls with EOCF");
    // DQT went into QMEM, zig-zag order, least significant byte first.
    assert_eq!(rig.peek(QMEM0), u32::from_le_bytes([2, 2, 2, 2]));
    assert_eq!(rig.peek(QMEM0 + 0x40 + 4), u32::from_le_bytes([4, 4, 5, 5]));
    rig.poke(CFR, SR_EOCF | SR_HPDF);
    assert_eq!(rig.peek(SR) & (SR_EOCF | SR_HPDF), 0, "CFR clears both");
}

#[test]
fn a_422_and_a_444_image_decode_in_their_layouts() {
    for (h, v, per) in [(2u8, 1u8, 4usize), (1, 1, 3)] {
        let img = image(24, 16, ycbcr(h, v), true, 0, 9 + u32::from(h));
        let rig = Rig::new();
        rig.arm(0);
        let out = rig.run(&img.encode(), 3);
        let mcus = img.mcus.len();
        assert_eq!(out.len(), mcus * per * 64, "{h}x{v}");
        assert_close(&out, &img.expected());
        assert_eq!((rig.peek(CONFR4) >> 4) & 0xf, (u32::from(h * v)) - 1, "NB");
    }
}

#[test]
fn a_gray_image_with_restarts_and_no_dht_uses_annex_k() {
    // Width 20: three blocks a row, the last cut by the edge; a restart
    // marker after every second MCU; the tables from Annex K, not a DHT.
    let img = image(20, 16, gray(), false, 2, 3);
    assert_eq!(img.mcus.len(), 6);
    let rig = Rig::new();
    rig.arm(0);
    let out = rig.run(&img.encode(), 1);
    assert_close(&out, &img.expected());
    assert_eq!(rig.peek(CONFR1) & 0x33, 0, "NF 0, grayscale");
    assert_eq!(rig.peek(CONFR2), 5);
    assert_eq!(rig.peek(CONFR4) >> 4 & 0xf, 0, "one block an MCU");
}

#[test]
fn the_output_is_the_same_however_the_stream_is_cut() {
    let img = image(16, 16, ycbcr(2, 2), true, 1, 5);
    let stream = img.encode();
    let whole = {
        let rig = Rig::new();
        rig.arm(0);
        rig.run(&stream, usize::MAX)
    };
    for chunk in [1, 2, 7] {
        let rig = Rig::new();
        rig.arm(0);
        assert_eq!(rig.run(&stream, chunk), whole, "{chunk} words at a time");
    }
}

#[test]
fn decoding_takes_time_from_the_clock() {
    // SOI, APP0, DQT, SOF0, SOS, then one block: three segments the codec
    // reads (16 ticks each; APP0 is skipped for nothing) and a block (64).
    let img = image(8, 8, gray(), false, 0, 11);
    let rig = Rig::new();
    rig.arm(CR_EOCIE);
    for chunk in img.encode().chunks(4) {
        let mut w = [0u8; 4];
        w[..chunk.len()].copy_from_slice(chunk);
        rig.poke(DIR, u32::from_le_bytes(w));
    }
    let start = rig.now();
    assert_eq!(Device::next_event_tick(&rig.dev), Some(start + 16));
    rig.tick(3 * 16 + 63);
    assert_eq!(rig.peek(SR) & (SR_OFNEF | SR_EOCF), 0, "a tick short");
    assert_ne!(rig.peek(SR) & SR_HPDF, 0, "the header is read");
    assert!(!rig.pin(IRQ_PIN));
    rig.tick(1);
    let sr = rig.peek(SR);
    assert_ne!(sr & SR_EOCF, 0, "EOCF on the block's last tick");
    assert_ne!(sr & SR_OFTF, 0, "sixteen words out");
    assert!(rig.pin(IRQ_PIN), "EOCIE");
    assert_eq!(Device::next_event_tick(&rig.dev), None);
}

#[test]
fn on_the_h7_the_mdma_triggers_follow_the_flags() {
    // RM0399 §35.3.3: no enable on the trigger side; §35.5.6: CR bits 15
    // and 12:7 are reserved.
    let rig = Rig::new();
    assert!(!rig.pin(IFT_PIN), "no JCEN, no trigger");
    rig.poke(CR, CR_JCEN | CR_EOCIE | CR_HPDIE);
    assert!(rig.pin(IFT_PIN) && rig.pin(IFNF_PIN), "empty input FIFO");
    assert!(!rig.pin(OFT_PIN) && !rig.pin(OFNE_PIN) && !rig.pin(EOC_PIN));
    rig.poke(CR, 0xffff_ffff);
    assert_eq!(rig.peek(CR), CR_JCEN | 0x7e, "the reserved bits read zero");
    for i in 0..9 {
        rig.poke(DIR, i);
    }
    assert!(
        !rig.pin(IFT_PIN) && rig.pin(IFNF_PIN),
        "above the threshold"
    );
    rig.poke(CR, 0);
    assert!(!rig.pin(IFT_PIN) && !rig.pin(IFNF_PIN), "JCEN cleared");
}

#[test]
fn on_the_h7_a_decode_drives_the_output_triggers_with_no_dma_enable() {
    let img = image(8, 8, gray(), false, 0, 2);
    let rig = Rig::new();
    // What the firmware of #234 writes: JCEN | EOCIE | HPDIE, nothing else.
    rig.arm(CR_EOCIE | CR_HPDIE);
    for chunk in img.encode().chunks(4) {
        let mut w = [0u8; 4];
        w[..chunk.len()].copy_from_slice(chunk);
        rig.poke(DIR, u32::from_le_bytes(w));
    }
    rig.tick(10_000);
    assert!(rig.pin(OFT_PIN) && rig.pin(OFNE_PIN) && rig.pin(EOC_PIN));
}

#[test]
fn the_class_takes_a_variant() {
    let u5 = Jpeg::new(&Props::new().with("variant", Value::from("u5"))).unwrap();
    assert_eq!(u5.variant(), Variant::U5);
    assert_eq!(Jpeg::new(&Props::new()).unwrap().variant(), Variant::H7);
    assert!(Jpeg::new(&Props::new().with("variant", Value::from("f7"))).is_err());
}

#[test]
fn on_the_u5_the_fifo_flags_drive_the_requests_only_when_enabled() {
    let rig = Rig::with_variant(Variant::U5);
    rig.poke(CR, CR_JCEN);
    let sr = rig.peek(SR);
    assert_eq!(sr & (SR_IFTF | SR_IFNFF), SR_IFTF | SR_IFNFF, "empty input");
    assert!(!rig.pin(IFT_PIN), "no IDMAEN, no request");
    rig.poke(CR, CR_JCEN | CR_IDMAEN | CR_ODMAEN);
    assert!(rig.pin(IFT_PIN) && rig.pin(IFNF_PIN));
    assert!(!rig.pin(OFT_PIN) && !rig.pin(OFNE_PIN));
    // Not started: the FIFO keeps what is written.
    for i in 0..9 {
        rig.poke(DIR, i);
    }
    assert_eq!(rig.peek(SR) & SR_IFTF, 0, "nine words: above the threshold");
    assert!(!rig.pin(IFT_PIN) && rig.pin(IFNF_PIN));
    for i in 0..7 {
        rig.poke(DIR, i);
    }
    assert_eq!(rig.peek(SR) & SR_IFNFF, 0, "sixteen: full");
    assert!(!rig.pin(IFNF_PIN));
    rig.poke(CR, CR_JCEN | CR_IDMAEN | CR_IFTIE | CR_IFF);
    assert_eq!(
        rig.peek(SR) & (SR_IFTF | SR_IFNFF),
        SR_IFTF | SR_IFNFF,
        "flushed"
    );
    assert!(rig.pin(IRQ_PIN), "IFTIE with IFTF");
    assert_eq!(rig.peek(CR) & (CR_IFF | CR_OFF), 0, "the flushes read zero");
    rig.poke(CR, 0);
    assert!(!rig.pin(IFT_PIN) && !rig.pin(IRQ_PIN));
}

#[test]
fn the_output_requests_follow_the_output_fifo() {
    let img = image(8, 8, gray(), false, 0, 2);
    let rig = Rig::new();
    rig.arm(CR_ODMAEN);
    for chunk in img.encode().chunks(4) {
        let mut w = [0u8; 4];
        w[..chunk.len()].copy_from_slice(chunk);
        rig.poke(DIR, u32::from_le_bytes(w));
    }
    rig.tick(10_000);
    assert!(rig.pin(OFT_PIN) && rig.pin(OFNE_PIN), "sixteen words");
    assert!(rig.pin(EOC_PIN));
    for _ in 0..9 {
        rig.peek(DOR);
    }
    assert!(!rig.pin(OFT_PIN) && rig.pin(OFNE_PIN), "seven left");
    for _ in 0..7 {
        rig.peek(DOR);
    }
    assert!(!rig.pin(OFNE_PIN));
    assert_eq!(rig.peek(DOR), 0, "an empty FIFO reads zero");
}

#[test]
fn a_debug_read_of_dor_does_not_pop_and_a_debug_write_is_refused() {
    let img = image(8, 8, gray(), true, 0, 4);
    let rig = Rig::new();
    rig.arm(0);
    for chunk in img.encode().chunks(4) {
        let mut w = [0u8; 4];
        w[..chunk.len()].copy_from_slice(chunk);
        rig.poke(DIR, u32::from_le_bytes(w));
    }
    rig.tick(10_000);
    let before = rig.peek_debug(SR);
    let first = rig.peek_debug(DOR);
    assert_eq!(rig.peek_debug(DOR), first);
    assert_eq!(rig.peek_debug(SR), before);
    assert_eq!(rig.peek(DOR), first, "the guest gets the same word");
    assert!(
        rig.regs
            .write(CONFR0, &1u32.to_le_bytes(), MemAttrs::DEBUG)
            .is_err()
    );
}

#[test]
fn a_snapshot_mid_decode_round_trips_to_the_same_state_hash() {
    let img = image(32, 16, ycbcr(2, 2), true, 0, 21);
    let stream = img.encode();
    let saved = Rig::new();
    saved.arm(CR_EOCIE);
    // Half the stream in, part of the way through the first MCU.
    let words: Vec<u32> = stream
        .chunks(4)
        .map(|c| {
            let mut w = [0u8; 4];
            w[..c.len()].copy_from_slice(c);
            u32::from_le_bytes(w)
        })
        .collect();
    let half = words.len() / 2;
    for &w in &words[..half] {
        saved.poke(DIR, w);
    }
    saved.tick(5 * 16 + 100);
    let bytes = snapshot(&saved.dev);

    let restored = Rig::new();
    restore(&restored.dev, &bytes);
    assert_eq!(
        hash(&snapshot(&restored.dev)),
        hash(&bytes),
        "the state hash"
    );
    let image = |rig: &Rig| -> Vec<u32> { (0..0x200).map(|i| rig.peek_debug(i * 4)).collect() };
    assert_eq!(image(&saved), image(&restored));
    assert_eq!(
        Device::next_event_tick(&saved.dev),
        Device::next_event_tick(&restored.dev)
    );
    for rig in [&saved, &restored] {
        for &w in &words[half..] {
            rig.poke(DIR, w);
        }
    }
    let rest = |rig: &Rig| rig.run(&[], 0);
    assert_eq!(rest(&saved), rest(&restored));
    assert_eq!(hash(&snapshot(&saved.dev)), hash(&snapshot(&restored.dev)));
}

#[test]
fn an_encode_takes_its_input_and_ends_without_output() {
    let rig = Rig::new();
    rig.poke(CR, CR_JCEN);
    // Grayscale, two MCUs of one block: 128 bytes.
    rig.poke(CONFR1, 0);
    rig.poke(CONFR2, 1);
    rig.poke(CONFR4, 0);
    rig.poke(CONFR0, CONFR0_START);
    assert_ne!(rig.peek(SR) & SR_COF, 0);
    for i in 0..31 {
        rig.poke(DIR, i);
    }
    assert_eq!(rig.peek(SR) & SR_EOCF, 0);
    rig.poke(DIR, 31);
    let sr = rig.peek(SR);
    assert_eq!(sr & (SR_EOCF | SR_COF | SR_OFNEF), SR_EOCF);
}

#[test]
fn a_progressive_image_ends_at_once_without_a_header() {
    let rig = Rig::new();
    rig.arm(0);
    let mut stream = vec![
        0xff, 0xd8, 0xff, 0xc2, 0x00, 0x0b, 8, 0, 8, 0, 8, 1, 1, 0x11, 0,
    ];
    stream.extend([0xff, 0xd9, 0, 0]);
    let out = rig.run(&stream, usize::MAX);
    assert!(out.is_empty());
    assert_eq!(rig.peek(SR) & SR_HPDF, 0);
}

#[test]
fn stopping_and_switching_off_end_a_conversion() {
    let rig = Rig::new();
    rig.arm(0);
    assert!(rig.dev.is_busy());
    rig.poke(CONFR0, 0);
    assert!(!rig.dev.is_busy());
    assert_eq!(rig.peek(SR) & SR_EOCF, 0, "stopped, not ended");
    rig.poke(CONFR0, CONFR0_START);
    rig.poke(DIR, 0x1234);
    rig.poke(CR, 0);
    assert!(!rig.dev.is_busy());
    rig.poke(CONFR0, CONFR0_START);
    assert!(!rig.dev.is_busy(), "no JCEN, no start");
}

#[test]
fn a_raw_scan_decodes_as_the_confr_registers_describe_it() {
    // HDR clear: the stream is the entropy-coded data alone, the frame what
    // software wrote, the tables QMEM and Annex K.
    let img = image(16, 8, gray(), false, 0, 13);
    let stream = img.encode();
    let sos = stream
        .windows(2)
        .position(|w| w == [0xff, 0xda])
        .expect("an SOS");
    let ecs = &stream[sos + 2 + 8..];
    let rig = Rig::new();
    rig.poke(CR, CR_JCEN);
    for (t, q) in img.qt.iter().enumerate() {
        for (i, c) in q.chunks(4).enumerate() {
            rig.poke(
                QMEM0 + 0x40 * t as u64 + 4 * i as u64,
                u32::from_le_bytes([c[0], c[1], c[2], c[3]]),
            );
        }
    }
    rig.poke(CONFR1, CONFR1_DE | (8 << 16));
    rig.poke(CONFR2, 1);
    rig.poke(CONFR3, 16 << 16);
    rig.poke(CONFR4, (1 << 12) | (1 << 8));
    rig.poke(CONFR0, CONFR0_START);
    let out = rig.run(ecs, usize::MAX);
    assert_close(&out, &img.expected());
}

#[test]
fn a_reset_puts_the_registers_back_but_not_time() {
    let rig = Rig::new();
    rig.arm(CR_EOCIE);
    rig.poke(QMEM0, 0x0102_0304);
    rig.tick(5);
    Device::reset(&rig.dev, ResetKind::Cold);
    assert_eq!(rig.peek(CR), 0);
    assert_eq!(rig.peek(QMEM0), 0);
    assert_eq!(rig.peek(SR), SR_IFTF | SR_IFNFF, "RM0399's reset value, 6");
    assert_eq!(rig.now(), 5);
    assert!(!rig.dev.is_busy());
}

#[test]
fn a_gated_block_reads_zero() {
    let rig = Rig::new();
    let pin = Device::sink(&rig.dev, gate::ENABLE_PIN, &[WireId::new(9)]).expect("enable");
    pin.sink.set_level(WireId::new(9), 0, Level::Low);
    rig.poke(CR, CR_JCEN);
    assert_eq!(rig.peek(SR), 0);
    pin.sink.set_level(WireId::new(9), 0, Level::High);
    assert_eq!(rig.peek(CR), 0, "the write did not take");
    assert_eq!(rig.peek(SR), SR_IFTF | SR_IFNFF);
}

#[test]
fn the_class_is_registrable_and_agrees_with_its_schema() {
    let mut reg = Registry::new();
    register(&mut reg).unwrap();
    assert!(register(&mut reg).is_err());
    let device = reg.create(CLASS_NAME, &Props::new()).unwrap();
    assert_eq!(device.class().name, CLASS_NAME);
    let schema = schema();
    for pin in OUTPUTS {
        assert_eq!(schema.port_named(pin).map(|p| p.dir), Some(PortDir::Out));
    }
    assert!(schema.port_named(gate::ENABLE_PIN).is_some());
    let dev = Jpeg::new_codec();
    assert!(Device::is_lazy(&dev));
    assert_eq!(Device::region(&dev, "").map(|r| r.len()), Some(WINDOW));
}

#[test]
fn the_decoder_counts_its_mcus() {
    let img = image(16, 16, ycbcr(2, 2), true, 0, 1);
    let mut dec = Decoder::new();
    dec.start();
    dec.absorb(&img.encode());
    let mut qmem = [0u32; 64];
    let mut out = Vec::new();
    loop {
        match dec.step(&mut qmem, &mut out) {
            Step::Done => break,
            Step::NeedMore => panic!("the whole stream is there"),
            _ => {}
        }
    }
    assert_eq!(dec.progress(), (1, 1));
    assert_eq!(out.len(), 6 * 16);
}
