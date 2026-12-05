//! A QR-code camera on the `stm32f427` board, end to end.
//!
//! A **Cortex-M4 running hand-assembled Thumb-2** configures a GalaxyCore
//! GC0308 over SCCB on I2C1 — reads its chip ID, turns its outputs on, selects
//! RGB565 and a 32×24 crop window — then arms DMA2 stream 1 on channel 1 at
//! `DCMI_DR`, starts a DCMI snapshot, waits for `FRAME` and the stream's
//! `TCIF1`, counts the frame and goes round again. The host puts a picture in
//! front of the lens through the sensor's scene, and the claims are:
//!
//! 1. **The captured buffer is the host's picture, converted.** Byte for byte
//!    what `camera::render` makes of it in the sensor's configured format and
//!    window — so the DCMI latched, packed and the DMA moved every word, in
//!    order.
//! 2. **A picture change is a recorded input and replays bit for bit.** Shown
//!    through the record/replay seam mid-run, it changes the captured frame;
//!    the recording, out through the file format and back into a fresh
//!    machine, lands at the same instants and ends on the same state hash.
//! 3. **A snapshot taken mid-capture resumes.** Saved while the stream is part
//!    way through a frame and loaded into a fresh machine, the capture
//!    completes there exactly as it does in the original.

#![cfg(all(feature = "machine-stm32f427", feature = "dev-stm32-dcmi"))]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::device::ResetKind;
use rsemu::core::hosts::HostObjects;
use rsemu::core::record::{InputLog, Recorder};
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::camera::scene::{self, Scene};
use rsemu::dev::camera::{Image, PixelFormat, Render, flatten, render};
use rsemu::machine::{Machine, catalog};

/// The sensor, spliced into the shipped board on I2C1, plugged into the
/// DCMI's port.
const SENSOR: &str = r#"
  object cam "camera.sensor" { model = "gc0308", bus = i2cbus, port = "dvp0", scene = "camera" }
"#;

const I2C1: u32 = 0x4000_5400;
const RCC_AHB2ENR: u32 = 0x4002_3834;
const DMA2: u32 = 0x4002_6400;
const DCMI: u32 = 0x5005_0000;

/// Where the frame lands, the chip ID, and the frame counter.
const BUF: u32 = 0x2000_1000;
const ID_AT: u64 = 0x2000_0100;
const COUNT_AT: u32 = 0x2000_0104;

const WIDTH: u32 = 32;
const HEIGHT: u32 = 24;
/// RGB565: two bytes a pixel.
const FRAME_BYTES: u32 = WIDTH * HEIGHT * 2;

const ENTRY: u32 = 0x100;
const DATA_ADDR: u32 = 0x400;
const STACK: u32 = 0x2002_0000;

/// What the firmware writes to the sensor, `(register, value)` (GC0308
/// datasheet §6): page 0, outputs on (`output_en`), RGB565
/// (`Output_format`), and a crop window of 32×24 from the corner.
const INIT: [(u8, u8); 8] = [
    (0xfe, 0x00),
    (0x25, 0x0f),
    (0x24, 0x06),
    (0x46, 0x80),
    (0x49, 0x00),
    (0x4a, HEIGHT as u8),
    (0x4b, 0x00),
    (0x4c, WIDTH as u8),
];

// `SR1`/`CR1` bits, RM0090 §25.6.
const SB: u16 = 1 << 0;
const ADDR: u16 = 1 << 1;
const BTF: u16 = 1 << 2;
const RXNE: u16 = 1 << 6;
const TXE: u16 = 1 << 7;
const PE: u16 = 1 << 0;
const START: u16 = 1 << 8;
const STOP: u16 = 1 << 9;
const ACK: u16 = 1 << 10;
const CR1: u16 = 0x00;
const DR: u16 = 0x10;
const SR1: u16 = 0x14;
const SR2: u16 = 0x18;
const CCR: u16 = 0x1c;

// DMA2 stream 1 (RM0090 §10.5): `LISR`, `LIFCR`, and the stream's block.
const LISR: u16 = 0x00;
const LIFCR: u16 = 0x08;
const S1CR: u16 = 0x10 + 0x18;
const S1NDTR: u16 = S1CR + 4;
const S1PAR: u16 = S1CR + 8;
const S1M0AR: u16 = S1CR + 0x0c;

// ---------------------------------------------------------------------------
// the same small Thumb-2 table tests/stm32f407_i2c.rs keeps (DDI 0403 A7.7)
// ---------------------------------------------------------------------------

fn movw(d: u16, imm16: u16) -> [u16; 2] {
    let i = (imm16 >> 11) & 1;
    let imm4 = (imm16 >> 12) & 0xf;
    let imm3 = (imm16 >> 8) & 7;
    let imm8 = imm16 & 0xff;
    [0xf240 | (i << 10) | imm4, (imm3 << 12) | (d << 8) | imm8]
}

fn movt(d: u16, imm16: u16) -> [u16; 2] {
    let [a, b] = movw(d, imm16);
    [a | 0x0080, b]
}

fn str_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6000 | ((off / 4) << 6) | (n << 3) | t
}

fn ldr_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6800 | ((off / 4) << 6) | (n << 3) | t
}

fn ldrb_imm(t: u16, n: u16, off: u16) -> u16 {
    0x7800 | (off << 6) | (n << 3) | t
}

fn strb_imm(t: u16, n: u16, off: u16) -> u16 {
    0x7000 | (off << 6) | (n << 3) | t
}

fn movs(d: u16, imm8: u16) -> u16 {
    0x2000 | (d << 8) | imm8
}

fn cmp(n: u16, imm8: u16) -> u16 {
    0x2800 | (n << 8) | imm8
}

fn ands(dn: u16, m: u16) -> u16 {
    0x4000 | (m << 3) | dn
}

fn adds(d: u16, n: u16, imm3: u16) -> u16 {
    0x1c00 | (imm3 << 6) | (n << 3) | d
}

fn subs(d: u16, n: u16, imm3: u16) -> u16 {
    0x1e00 | (imm3 << 6) | (n << 3) | d
}

fn bcond(cond: u16, at: usize, target: usize) -> u16 {
    let delta = (target as isize - (at as isize + 2)) as i16;
    assert!((-128..128).contains(&delta), "branch out of range");
    0xd000 | (cond << 8) | (delta as u16 & 0xff)
}

fn beq(at: usize, target: usize) -> u16 {
    bcond(0, at, target)
}

fn bne(at: usize, target: usize) -> u16 {
    bcond(1, at, target)
}

fn b(at: usize, target: usize) -> u16 {
    let delta = (target as isize - (at as isize + 2)) as i16;
    assert!((-1024..1024).contains(&delta), "branch out of range");
    0xe000 | (delta as u16 & 0x7ff)
}

struct Asm {
    code: Vec<u16>,
}

impl Asm {
    fn at(&self) -> usize {
        self.code.len()
    }

    fn push(&mut self, half: u16) {
        self.code.push(half);
    }

    fn extend(&mut self, halves: [u16; 2]) {
        self.code.extend(halves);
    }

    fn li(&mut self, r: u16, value: u32) {
        self.extend(movw(r, value as u16));
        self.extend(movt(r, (value >> 16) as u16));
    }

    /// Spin until `[r{base} + off] & mask` is non-zero. Clobbers r5, r6.
    fn wait_set(&mut self, base: u16, off: u16, mask: u16) {
        let top = self.at();
        self.push(ldr_imm(5, base, off));
        self.extend(movw(6, mask));
        self.push(ands(5, 6));
        self.push(cmp(5, 0));
        let at = self.at();
        self.push(beq(at, top));
    }

    /// `EV5`: START, wait `SB`, read `SR1`, send the address byte.
    fn start(&mut self, address: u16) {
        self.extend(movw(1, PE | ACK | START));
        self.push(str_imm(1, 0, CR1));
        self.wait_set(0, SR1, SB);
        self.push(ldr_imm(5, 0, SR1));
        self.push(movs(1, address));
        self.push(str_imm(1, 0, DR));
    }

    /// `EV6`: wait `ADDR`, read `SR1` and `SR2`.
    fn clear_addr(&mut self) {
        self.wait_set(0, SR1, ADDR);
        self.push(ldr_imm(5, 0, SR1));
        self.push(ldr_imm(5, 0, SR2));
    }

    /// Wait for `MSL` to clear after a STOP.
    fn wait_idle(&mut self) {
        let top = self.at();
        self.push(ldr_imm(5, 0, SR2));
        self.push(movs(6, 1));
        self.push(ands(5, 6));
        self.push(cmp(5, 0));
        let at = self.at();
        self.push(bne(at, top));
    }
}

/// The firmware. Registers: r0 I2C1, r2/r4 loop state, r7 DMA2, r8-free.
///
/// ```text
///   RCC_AHB2ENR = DCMIEN
///   I2C1: CCR = 210, CR1 = PE
///   for (reg, val) in INIT: START 0x42 reg val STOP        ; SCCB 3-phase write
///   START 0x42 0x00, START 0x43, read two bytes -> ID_AT   ; chip ID
/// loop:
///   DMA2: LIFCR = stream 1's flags; S1CR = 0; S1PAR = DCMI_DR; S1M0AR = BUF;
///         S1NDTR = FRAME_BYTES / 4; S1CR = CHSEL 1 | words | MINC | EN
///   DCMI: ICR = all; CR = ENABLE | CAPTURE | CM
///   wait DCMI_RIS.FRAME; wait LISR.TCIF1; *COUNT_AT += 1; b loop
/// ```
fn firmware() -> Vec<u8> {
    let mut a = Asm { code: Vec::new() };
    a.li(1, RCC_AHB2ENR);
    a.push(movs(2, 1));
    a.push(str_imm(2, 1, 0));

    a.li(0, I2C1);
    a.extend(movw(1, 210));
    a.push(str_imm(1, 0, CCR));
    a.push(movs(1, PE));
    a.push(str_imm(1, 0, CR1));

    // The init table.
    a.extend(movw(2, DATA_ADDR as u16));
    a.push(movs(4, INIT.len() as u16));
    let wloop = a.at();
    a.start(0x42);
    a.clear_addr();
    a.wait_set(0, SR1, TXE);
    a.push(ldrb_imm(3, 2, 0));
    a.push(str_imm(3, 0, DR));
    a.wait_set(0, SR1, TXE);
    a.push(ldrb_imm(3, 2, 1));
    a.push(str_imm(3, 0, DR));
    a.wait_set(0, SR1, BTF);
    a.extend(movw(1, PE | ACK | STOP));
    a.push(str_imm(1, 0, CR1));
    a.wait_idle();
    a.push(adds(2, 2, 2));
    a.push(subs(4, 4, 1));
    let at = a.at();
    a.push(bne(at, wloop));

    // The chip ID: a write of the register pointer, then a two-byte read.
    a.start(0x42);
    a.clear_addr();
    a.wait_set(0, SR1, TXE);
    a.push(movs(1, 0x00));
    a.push(str_imm(1, 0, DR));
    a.wait_set(0, SR1, BTF);
    a.start(0x43);
    a.clear_addr();
    a.li(3, ID_AT as u32);
    a.push(movs(4, 2));
    let rloop = a.at();
    a.push(cmp(4, 1));
    let skip = a.at();
    a.push(0);
    a.extend(movw(1, PE | STOP));
    a.push(str_imm(1, 0, CR1));
    let more = a.at();
    a.code[skip] = bne(skip, more);
    a.wait_set(0, SR1, RXNE);
    a.push(ldr_imm(1, 0, DR));
    a.push(strb_imm(1, 3, 0));
    a.push(adds(3, 3, 1));
    a.push(subs(4, 4, 1));
    let at = a.at();
    a.push(bne(at, rloop));
    a.wait_idle();

    // The capture loop.
    a.li(7, DMA2);
    a.li(0, DCMI);
    let top = a.at();
    a.extend(movw(1, 0x0f40));
    a.push(str_imm(1, 7, LIFCR));
    a.push(movs(1, 0));
    a.push(str_imm(1, 7, S1CR));
    a.li(1, DCMI + 0x28);
    a.push(str_imm(1, 7, S1PAR));
    a.li(1, BUF);
    a.push(str_imm(1, 7, S1M0AR));
    a.extend(movw(1, (FRAME_BYTES / 4) as u16));
    a.push(str_imm(1, 7, S1NDTR));
    // CHSEL = 1, MSIZE = PSIZE = word, MINC, EN; DIR = peripheral to memory.
    a.li(1, (1 << 25) | (0b10 << 13) | (0b10 << 11) | (1 << 10) | 1);
    a.push(str_imm(1, 7, S1CR));
    a.push(movs(1, 0x1f));
    a.push(str_imm(1, 0, 0x14));
    a.extend(movw(1, 0x4003));
    a.push(str_imm(1, 0, 0x00));
    a.wait_set(0, 0x08, 1);
    a.wait_set(7, LISR, 1 << 11);
    a.li(1, COUNT_AT);
    a.push(ldr_imm(2, 1, 0));
    a.push(adds(2, 2, 1));
    a.push(str_imm(2, 1, 0));
    let at = a.at();
    a.push(b(at, top));

    let mut image = vec![0u8; DATA_ADDR as usize + INIT.len() * 2];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY | 1).to_le_bytes());
    let entry = ENTRY as usize;
    assert!(
        entry + a.code.len() * 2 <= DATA_ADDR as usize,
        "the program is too long"
    );
    for (i, half) in a.code.iter().enumerate() {
        image[entry + i * 2..entry + i * 2 + 2].copy_from_slice(&half.to_le_bytes());
    }
    for (i, (reg, val)) in INIT.iter().enumerate() {
        image[DATA_ADDR as usize + 2 * i] = *reg;
        image[DATA_ADDR as usize + 2 * i + 1] = *val;
    }
    image
}

// ---------------------------------------------------------------------------

fn board() -> String {
    let entry = catalog::machine("stm32f427").expect("this build ships the board");
    let end = entry.source.rfind('}').expect("a machine block");
    format!("{}{SENSOR}{}", &entry.source[..end], &entry.source[end..])
}

/// The board with `hosts`, its camera scene registered with `recorder`.
fn boot(recorder: &Arc<Recorder>) -> (Machine, Arc<Scene>) {
    let hosts = Arc::new(HostObjects::new());
    let scene = scene::open(&hosts, scene::DEFAULT_SCENE).expect("a scene before the build");
    recorder
        .register(scene::channel(scene::DEFAULT_SCENE), scene::sink(&scene))
        .expect("a fresh recorder takes channels");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", firmware());
    options.realize.hosts = hosts;
    options
        .resolve
        .params
        .push((String::from("i2clink"), String::from("transactional")));
    let registry = catalog::registry().expect("a registry");
    let mut m = rsemu::machine::build("stm32f427-camera", &board(), &registry, &options)
        .unwrap_or_else(|e| panic!("the board does not realize: {e}"));
    m.set_recorder(Arc::clone(recorder))
        .expect("the board runs deterministically");
    m.reset(ResetKind::Cold);
    m.sweep();
    (m, scene)
}

fn peek(m: &Machine, addr: u64, width: Width) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, width, MemAttrs::DEBUG)
        .expect("a mapped address")
}

fn buffer(m: &Machine) -> Vec<u8> {
    (0..u64::from(FRAME_BYTES))
        .map(|i| peek(m, u64::from(BUF) + i, Width::U8) as u8)
        .collect()
}

fn frames(m: &Machine) -> u64 {
    peek(m, u64::from(COUNT_AT), Width::U32)
}

/// A 32x24 grey picture: a QR-like grid of 4-pixel modules from `seed`.
fn picture(seed: u32) -> Image {
    let mut px = Vec::with_capacity((WIDTH * HEIGHT) as usize);
    for y in 0..HEIGHT {
        for x in 0..WIDTH {
            let m = (x / 4) * 7 + (y / 4) * 13 + seed;
            px.push(if m.wrapping_mul(2_654_435_761) >> 31 == 1 {
                0
            } else {
                255
            });
        }
    }
    Image::gray8(WIDTH, HEIGHT, px).expect("a picture")
}

/// What the firmware's configuration makes of `image`.
fn expected(image: &Image) -> Vec<u8> {
    flatten(&render(
        Some(image),
        &Render::new(PixelFormat::Rgb565 { swap: false }, WIDTH, HEIGHT),
    ))
}

const SLICE: GlobalTime = GlobalTime::from_nanos(1_000_000);

fn run_until(m: &mut Machine, frames_wanted: u64) {
    let mut ms = 0;
    while frames(m) < frames_wanted {
        assert!(ms < 500, "only {} frame(s) in {ms} ms", frames(m));
        m.run_for(SLICE).expect("it runs");
        ms += 1;
    }
}

#[test]
fn firmware_reads_the_chip_id_and_captures_the_host_picture_by_dma() {
    let recorder = Arc::new(Recorder::recording());
    let (mut m, _scene) = boot(&recorder);
    let qr = picture(1);
    recorder
        .post(
            &scene::channel(scene::DEFAULT_SCENE),
            &scene::payload(Some(&qr)),
        )
        .expect("a registered channel");
    run_until(&mut m, 2);
    assert_eq!(
        (peek(&m, ID_AT, Width::U8), peek(&m, ID_AT + 1, Width::U8)),
        (0x9b, 0x6a),
        "the GC0308's Chip_ID and its Hb default"
    );
    assert_eq!(
        buffer(&m),
        expected(&qr),
        "the host picture, converted to RGB565"
    );
}

/// Run `slices` milliseconds, posting `script[i]` (if any) before slice `i`.
fn drive(m: &mut Machine, recorder: &Recorder, script: &[Option<Image>]) -> (u64, Vec<u8>) {
    let channel = scene::channel(scene::DEFAULT_SCENE);
    for step in script {
        if let Some(image) = step {
            recorder
                .post(&channel, &scene::payload(Some(image)))
                .expect("a registered channel");
        }
        m.run_for(SLICE).expect("it runs");
    }
    (m.state_hash().expect("deterministic"), buffer(m))
}

#[test]
fn a_recorded_picture_change_replays_bit_for_bit() {
    let (a, b) = (picture(1), picture(2));
    let mut script: Vec<Option<Image>> = vec![None; 40];
    script[0] = Some(a.clone());
    script[20] = Some(b.clone());

    let recorder = Arc::new(Recorder::recording());
    let (mut m, _) = boot(&recorder);
    let (hash, buf) = drive(&mut m, &recorder, &script);
    assert_eq!(
        buf,
        expected(&b),
        "the frame after the change shows the new picture"
    );
    assert!(frames(&m) > 4, "frames went on being captured");

    let bytes = recorder.log().encode().expect("a recording encodes");
    let log = InputLog::decode(&bytes).expect("and decodes");
    assert_eq!(log.events().len(), 2);
    assert_eq!(log.events()[0].channel.to_string(), "camera:camera");
    let instants: Vec<GlobalTime> = log.events().iter().map(|e| e.at).collect();

    let replay = Arc::new(Recorder::replaying(log));
    let (mut r, _) = boot(&replay);
    let (rhash, rbuf) = drive(&mut r, &replay, &vec![None; 40]);
    assert_eq!(replay.cursor(), 2, "both pictures were shown");
    assert_eq!(
        replay
            .log()
            .events()
            .iter()
            .map(|e| e.at)
            .collect::<Vec<_>>(),
        instants
    );
    assert_eq!(rbuf, buf);
    assert_eq!(frames(&r), frames(&m));
    assert_eq!(rhash, hash, "the same machine, bit for bit");
}

#[test]
fn a_snapshot_taken_mid_capture_completes_the_frame_after_a_load() {
    let recorder = Arc::new(Recorder::recording());
    let (mut m, _) = boot(&recorder);
    let qr = picture(3);
    recorder
        .post(
            &scene::channel(scene::DEFAULT_SCENE),
            &scene::payload(Some(&qr)),
        )
        .expect("a registered channel");
    run_until(&mut m, 1);
    // Step finely until the stream is part way through the next frame.
    let step = GlobalTime::from_nanos(20_000);
    let words = u64::from(FRAME_BYTES / 4);
    let ndtr = |m: &Machine| peek(m, u64::from(DMA2 + u32::from(S1NDTR)), Width::U32);
    let mut n = 0;
    while !(1..words).contains(&ndtr(&m)) {
        assert!(n < 100_000, "never caught a capture in flight");
        m.run_for(step).expect("it runs");
        n += 1;
    }
    let mid = ndtr(&m);
    let saved = m.save().expect("a snapshot");

    let other = Arc::new(Recorder::recording());
    let (mut back, scene) = boot(&other);
    back.load(&saved).expect("the snapshot loads");
    assert_eq!(
        scene.image().as_deref(),
        Some(&qr),
        "the picture came with it"
    );
    assert_eq!(ndtr(&back), mid);
    assert_eq!(back.state_hash().unwrap(), m.state_hash().unwrap());

    let done = frames(&m) + 1;
    run_until(&mut m, done);
    run_until(&mut back, done);
    assert_eq!(buffer(&back), expected(&qr));
    assert_eq!(buffer(&back), buffer(&m));
    for _ in 0..5 {
        m.run_for(SLICE).unwrap();
        back.run_for(SLICE).unwrap();
    }
    assert_eq!(back.state_hash().unwrap(), m.state_hash().unwrap());
}
