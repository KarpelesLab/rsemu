//! Tests for the DMA2D, against RM0090 §11's description of each behaviour.

use super::*;

use alloc::vec::Vec;

use crate::core::props::Value;
use crate::core::registry::Registry;
use crate::core::space::{RamStore, Region as MemRegion};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::AtomicU32;
use crate::core::wire::{Wire, WireIdAllocator, WireSink};

/// Where the RAM under every rig starts, and how much there is.
const RAM: u32 = 0x2000_0000;
const RAM_LEN: u64 = 0x1_0000;

/// Where the tests put their source, background, output and CLUT images.
const SRC: u32 = RAM;
const BG: u32 = RAM + 0x2000;
const DST: u32 = RAM + 0x4000;
const CLUT_IMG: u32 = RAM + 0x8000;

/// `CR.MODE` codes.
const M2M: u32 = 0 << 16;
const M2M_PFC: u32 = 1 << 16;
const M2M_BLEND: u32 = 2 << 16;
const R2M: u32 = 3 << 16;
const BLEND_FIXED_FG: u32 = 4 << 16;

/// `CR.TCIE`, `CR.TWIE`, `CR.CEIE`, `CR.TEIE`, `CR.CTCIE`.
const TEIE: u32 = 1 << 8;
const TCIE: u32 = 1 << 9;
const TWIE: u32 = 1 << 10;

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

/// An accelerator with RAM under it and a probe on its interrupt.
struct Rig {
    dev: Dma2d,
    space: Arc<AddressSpace>,
    regs: Registers,
    irq: Arc<Probe>,
    _wire: Arc<Wire>,
}

impl Rig {
    fn new(variant: Variant) -> Rig {
        let space = Arc::new(AddressSpace::new("mem", 32));
        {
            let mut topo = space.topology();
            topo.map(
                Arc::new(MemRegion::ram("ram", Arc::new(RamStore::new(RAM_LEN)))),
                u64::from(RAM),
            )
            .expect("maps");
        }
        let dev = Dma2d::with_variant(variant);
        dev.attach_bus(&space, RequesterId::ANONYMOUS);
        let regs = Registers {
            shared: Arc::clone(&dev.shared),
        };
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let irq = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&irq) as Arc<dyn WireSink>, 0)
            .build_shared();
        Device::connect(&dev, IRQ_PIN, WireSource::new(Arc::clone(&wire), id)).unwrap();
        Rig {
            dev,
            space,
            regs,
            irq,
            _wire: wire,
        }
    }

    fn f4() -> Rig {
        Rig::new(Variant::F4)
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

    fn isr(&self) -> u32 {
        self.peek(ISR)
    }

    /// Let `ticks` cycles of the accelerator's clock pass.
    fn tick(&self, ticks: u64) {
        let now = Device::current_tick(&self.dev);
        Device::advance_to(&self.dev, now + ticks);
    }

    /// Run until nothing is in progress, and say how many ticks that took.
    fn finish(&self) -> u64 {
        let start = Device::current_tick(&self.dev);
        for _ in 0..10_000 {
            if !self.dev.is_busy() {
                break;
            }
            let next = Device::next_event_tick(&self.dev).expect("busy means an event");
            Device::advance_to(&self.dev, next);
        }
        assert!(!self.dev.is_busy(), "it finishes");
        Device::current_tick(&self.dev) - start
    }

    fn put(&self, addr: u32, width: Width, value: u64) {
        self.space
            .write(u64::from(addr), width, value, MemAttrs::DEFAULT)
            .expect("mapped");
    }

    fn get(&self, addr: u32, width: Width) -> u64 {
        self.space
            .read(u64::from(addr), width, MemAttrs::DEFAULT)
            .expect("mapped")
    }

    fn fill(&self, addr: u32, len: u32, byte: u8) {
        for i in 0..len {
            self.put(addr + i, Width::U8, u64::from(byte));
        }
    }
}

/// `NLR` for `pl` pixels by `nl` lines.
const fn nlr(pl: u32, nl: u32) -> u32 {
    (pl << 16) | nl
}

/// FNV-1a over a snapshot: the state hash the round-trip tests compare.
fn hash(bytes: &[u8]) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for &b in bytes {
        h = (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
    }
    h
}

fn snapshot(dev: &Dma2d) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("dma2d", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("dma2d", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(dev, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(dev: &Dma2d, bytes: &[u8]) {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("dma2d", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(dev, &mut chunk.reader()).unwrap();
}

// ---------------------------------------------------------------------------
// register-to-memory
// ---------------------------------------------------------------------------

#[test]
fn r2m_fills_a_10x10_rgb565_rectangle_with_a_line_offset() {
    let rig = Rig::f4();
    // A 16-pixel-wide RGB565 framebuffer, painted grey, and a 10x10 red
    // rectangle at (0, 0) of it: the line offset is the six pixels between.
    rig.fill(DST, 16 * 12 * 2, 0x55);
    rig.poke(OPFCCR, CM_RGB565);
    // OCOLR is in the output format; the bits above sixteen are not written.
    rig.poke(OCOLR, 0xdead_f800);
    rig.poke(OMAR, DST);
    rig.poke(OOR, 6);
    rig.poke(NLR, nlr(10, 10));
    rig.poke(CR, R2M | CR_START);
    assert_eq!(
        rig.peek(CR) & CR_START,
        CR_START,
        "START reads one while running"
    );

    // One access per pixel, so a hundred ticks.
    rig.tick(99);
    assert_eq!(rig.isr() & ISR_TCIF, 0, "not done after 99 ticks");
    rig.tick(1);
    assert_eq!(rig.isr() & ISR_TCIF, ISR_TCIF);
    assert_eq!(rig.peek(CR) & CR_START, 0, "START clears at the end");

    for y in 0..12u32 {
        for x in 0..16u32 {
            let px = rig.get(DST + (y * 16 + x) * 2, Width::U16);
            if y < 10 && x < 10 {
                assert_eq!(px, 0xf800, "({x}, {y}) is filled");
            } else {
                assert_eq!(px, 0x5555, "({x}, {y}) is outside and untouched");
            }
        }
    }
}

#[test]
fn r2m_writes_rgb888_and_argb8888_as_they_are_laid_out() {
    let rig = Rig::f4();
    rig.fill(DST, 16, 0);
    rig.poke(OPFCCR, CM_RGB888);
    rig.poke(OCOLR, 0x00_11_22_33);
    rig.poke(OMAR, DST + 1); // RGB888 has no alignment to keep
    rig.poke(NLR, nlr(2, 1));
    rig.poke(CR, R2M | CR_START);
    rig.finish();
    let bytes: Vec<u8> = (0..8).map(|i| rig.get(DST + i, Width::U8) as u8).collect();
    assert_eq!(
        bytes,
        [0, 0x33, 0x22, 0x11, 0x33, 0x22, 0x11, 0],
        "blue first"
    );
}

// ---------------------------------------------------------------------------
// memory-to-memory
// ---------------------------------------------------------------------------

#[test]
fn m2m_copies_a_rectangle_between_two_strides() {
    let rig = Rig::f4();
    // A 4x3 ARGB8888 block out of a 6-wide source into an 8-wide target.
    for i in 0..18u32 {
        rig.put(SRC + i * 4, Width::U32, u64::from(0xa000_0000 | i));
    }
    rig.fill(DST, 8 * 3 * 4, 0);
    rig.poke(FGPFCCR, CM_ARGB8888);
    rig.poke(FGMAR, SRC);
    rig.poke(FGOR, 2);
    rig.poke(OMAR, DST);
    rig.poke(OOR, 4);
    rig.poke(NLR, nlr(4, 3));
    rig.poke(CR, M2M | CR_START);
    assert_eq!(rig.finish(), 24, "two accesses a pixel");
    for y in 0..3u32 {
        for x in 0..8u32 {
            let got = rig.get(DST + (y * 8 + x) * 4, Width::U32) as u32;
            let want = if x < 4 { 0xa000_0000 | (y * 6 + x) } else { 0 };
            assert_eq!(got, want, "({x}, {y})");
        }
    }
}

#[test]
fn m2m_moves_four_bit_pixels_as_they_are() {
    let rig = Rig::f4();
    rig.put(SRC, Width::U16, 0x4321);
    rig.fill(DST, 4, 0);
    rig.poke(FGPFCCR, CM_L4);
    rig.poke(FGMAR, SRC);
    rig.poke(OMAR, DST);
    rig.poke(NLR, nlr(4, 1));
    rig.poke(CR, M2M | CR_START);
    rig.finish();
    assert_eq!(rig.get(DST, Width::U16), 0x4321);
}

// ---------------------------------------------------------------------------
// pixel format conversion
// ---------------------------------------------------------------------------

#[test]
fn m2m_pfc_turns_a8_into_rgb565_with_fgcolr() {
    let rig = Rig::f4();
    for (i, a) in [0x00u8, 0x80, 0xff].iter().enumerate() {
        rig.put(SRC + i as u32, Width::U8, u64::from(*a));
    }
    rig.poke(FGPFCCR, CM_A8);
    rig.poke(FGCOLR, 0x00ff_8040);
    rig.poke(FGMAR, SRC);
    rig.poke(OPFCCR, CM_RGB565);
    rig.poke(OMAR, DST);
    rig.poke(NLR, nlr(3, 1));
    rig.poke(CR, M2M_PFC | CR_START);
    rig.finish();
    // RGB565 has no alpha: every pixel is FGCOLR, truncated to 5-6-5.
    let want = (0x1f << 11) | ((0x80 >> 2) << 5) | (0x40 >> 3);
    for i in 0..3 {
        assert_eq!(rig.get(DST + i * 2, Width::U16), want);
    }

    // The same into ARGB4444 keeps the alpha: A8's value, top nibble.
    rig.poke(OPFCCR, CM_ARGB4444);
    rig.poke(CR, M2M_PFC | CR_START);
    rig.finish();
    let alphas: Vec<u64> = (0..3)
        .map(|i| rig.get(DST + i * 2, Width::U16) >> 12)
        .collect();
    assert_eq!(alphas, [0x0, 0x8, 0xf]);
}

#[test]
fn a4_puts_pixel_zero_in_the_low_nibble() {
    let rig = Rig::f4();
    // RM0090 §11.3.4's data order: A0 in bits 3:0, A1 in bits 7:4.
    rig.put(SRC, Width::U8, 0x1f);
    rig.poke(FGPFCCR, CM_A4);
    rig.poke(FGCOLR, 0x0012_3456);
    rig.poke(FGMAR, SRC);
    rig.poke(OPFCCR, CM_ARGB8888);
    rig.poke(OMAR, DST);
    rig.poke(NLR, nlr(2, 1));
    rig.poke(CR, M2M_PFC | CR_START);
    rig.finish();
    assert_eq!(rig.get(DST, Width::U32), 0xff12_3456, "pixel 0 is 0xF");
    assert_eq!(rig.get(DST + 4, Width::U32), 0x1112_3456, "pixel 1 is 0x1");
}

#[test]
fn narrow_components_widen_by_copying_their_top_bits_down() {
    let rig = Rig::f4();
    // RGB565 full scale and a mid value; ARGB1555 with A set and clear;
    // ARGB4444 0x8421.
    for (cm, raw, want) in [
        (CM_RGB565, 0xffffu32, 0xffff_ffffu32),
        (CM_RGB565, 0x8410, 0xff84_8284),
        (CM_ARGB1555, 0xfc00, 0xffff_0000),
        (CM_ARGB1555, 0x001f, 0x0000_00ff),
        (CM_ARGB4444, 0x8421, 0x8844_2211),
    ] {
        rig.put(SRC, Width::U16, u64::from(raw));
        rig.poke(FGPFCCR, cm);
        rig.poke(FGMAR, SRC);
        rig.poke(OPFCCR, CM_ARGB8888);
        rig.poke(OMAR, DST);
        rig.poke(NLR, nlr(1, 1));
        rig.poke(CR, M2M_PFC | CR_START);
        rig.finish();
        assert_eq!(rig.get(DST, Width::U32) as u32, want, "{cm} {raw:#06x}");
    }
}

#[test]
fn the_alpha_modes_keep_replace_and_multiply() {
    let rig = Rig::f4();
    rig.put(SRC, Width::U32, 0x80ab_cdef);
    rig.poke(FGMAR, SRC);
    rig.poke(OPFCCR, CM_ARGB8888);
    rig.poke(OMAR, DST);
    rig.poke(NLR, nlr(1, 1));
    // ALPHA = 0x40 in every case; AM picks what it does.
    for (am, want) in [(0, 0x80), (1, 0x40), (2, 0x80 * 0x40 / 255), (3, 0x80)] {
        rig.poke(FGPFCCR, (0x40 << 24) | (am << 16) | CM_ARGB8888);
        rig.poke(CR, M2M_PFC | CR_START);
        rig.finish();
        assert_eq!(
            rig.get(DST, Width::U32) as u32,
            (want << 24) | 0x00ab_cdef,
            "AM = {am}"
        );
    }
}

// ---------------------------------------------------------------------------
// the CLUT
// ---------------------------------------------------------------------------

#[test]
fn l8_goes_through_a_clut_loaded_from_memory() {
    let rig = Rig::f4();
    let table = [0xff00_0000u32, 0x80ff_0000, 0x4000_ff00, 0x2000_00ff];
    for (i, v) in table.iter().enumerate() {
        rig.put(CLUT_IMG + i as u32 * 4, Width::U32, u64::from(*v));
    }
    rig.poke(FGCMAR, CLUT_IMG);
    // CS = 3: four entries, ARGB8888, START.
    rig.poke(FGPFCCR, (3 << 8) | PFCCR_START | CM_L8);
    assert_eq!(rig.peek(FGPFCCR) & PFCCR_START, PFCCR_START);
    rig.tick(3);
    assert_eq!(rig.isr() & ISR_CTCIF, 0, "an entry a tick");
    rig.tick(1);
    assert_eq!(rig.isr() & ISR_CTCIF, ISR_CTCIF, "CTCIF after four");
    assert_eq!(rig.peek(FGPFCCR) & PFCCR_START, 0);
    for (i, v) in table.iter().enumerate() {
        assert_eq!(rig.peek(FGCLUT + i as u64 * 4), *v, "the CLUT reads back");
    }

    for (i, l) in [3u8, 1, 0, 2].iter().enumerate() {
        rig.put(SRC + i as u32, Width::U8, u64::from(*l));
    }
    rig.poke(FGMAR, SRC);
    rig.poke(OPFCCR, CM_ARGB8888);
    rig.poke(OMAR, DST);
    rig.poke(NLR, nlr(4, 1));
    rig.poke(CR, M2M_PFC | CR_START);
    rig.finish();
    for (i, l) in [3usize, 1, 0, 2].iter().enumerate() {
        assert_eq!(rig.get(DST + i as u32 * 4, Width::U32) as u32, table[*l]);
    }
}

#[test]
fn an_rgb888_clut_is_packed_and_opaque() {
    let rig = Rig::f4();
    // Two entries of three bytes each, blue first: 0x112233 and 0x445566.
    for (i, b) in [0x33u8, 0x22, 0x11, 0x66, 0x55, 0x44].iter().enumerate() {
        rig.put(CLUT_IMG + 1 + i as u32, Width::U8, u64::from(*b));
    }
    // Byte-aligned is fine for RGB888 (`CCM` set).
    rig.poke(FGCMAR, CLUT_IMG + 1);
    rig.poke(FGPFCCR, (1 << 8) | PFCCR_CCM | PFCCR_START | CM_L4);
    rig.finish();
    assert_eq!(rig.isr() & (ISR_CTCIF | ISR_CEIF), ISR_CTCIF);
    rig.put(SRC, Width::U8, 0x01); // pixel 0 = 1, pixel 1 = 0
    rig.poke(FGMAR, SRC);
    rig.poke(OPFCCR, CM_ARGB8888);
    rig.poke(OMAR, DST);
    rig.poke(NLR, nlr(2, 1));
    rig.poke(CR, M2M_PFC | CR_START);
    rig.finish();
    assert_eq!(rig.get(DST, Width::U32), 0xff44_5566);
    assert_eq!(rig.get(DST + 4, Width::U32), 0xff11_2233);
}

#[test]
fn touching_a_clut_while_it_loads_is_caeif() {
    let rig = Rig::f4();
    rig.poke(FGCMAR, CLUT_IMG);
    rig.poke(CR, 1 << 11); // CAEIE
    rig.poke(FGPFCCR, (255 << 8) | PFCCR_START);
    rig.tick(10);
    // A debugger looks without consequence.
    let _ = rig.peek_debug(FGCLUT);
    assert_eq!(rig.peek_debug(ISR) & ISR_CAEIF, 0);
    assert!(!rig.irq.is_high());
    // The CPU does not.
    assert_eq!(rig.peek(FGCLUT), 0);
    assert_eq!(rig.isr() & ISR_CAEIF, ISR_CAEIF);
    assert!(rig.irq.is_high(), "CAEIE");
    rig.poke(IFCR, ISR_CAEIF);
    rig.poke(FGCLUT + 8, 0x1234_5678);
    assert_eq!(
        rig.isr() & ISR_CAEIF,
        ISR_CAEIF,
        "a write too, and it is lost"
    );
    // The other layer's CLUT is free.
    rig.poke(IFCR, ISR_CAEIF);
    rig.poke(BGCLUT, 0x1234_5678);
    assert_eq!(rig.peek(BGCLUT), 0x1234_5678);
    assert_eq!(rig.isr() & ISR_CAEIF, 0);
    rig.finish();
    rig.poke(FGCLUT + 8, 0x1234_5678);
    assert_eq!(rig.peek(FGCLUT + 8), 0x1234_5678, "loaded: the CPU's again");
}

// ---------------------------------------------------------------------------
// blending
// ---------------------------------------------------------------------------

#[test]
fn blending_follows_the_manuals_equations_with_partial_alpha() {
    let rig = Rig::f4();
    // FG half-transparent red over three-quarter blue.
    rig.put(SRC, Width::U32, 0x80ff_0000);
    rig.put(BG, Width::U32, 0xc000_00ff);
    // And a second pixel: an opaque FG whose alpha AM = 10 multiplies by
    // 0x80, over an opaque BG.
    rig.put(SRC + 4, Width::U32, 0xff00_ff00);
    rig.put(BG + 4, Width::U32, 0xff00_0000);
    rig.poke(FGPFCCR, CM_ARGB8888);
    rig.poke(FGMAR, SRC);
    rig.poke(BGPFCCR, CM_ARGB8888);
    rig.poke(BGMAR, BG);
    rig.poke(OPFCCR, CM_ARGB8888);
    rig.poke(OMAR, DST);
    rig.poke(NLR, nlr(1, 1));
    rig.poke(CR, M2M_BLEND | CR_START);
    assert_eq!(rig.finish(), 3, "three accesses for a blended pixel");

    // αMult = 128·192/255 = 96, αOUT = 128 + 192 − 96 = 224,
    // R = 255·128/224 = 145, B = (255·192 − 255·96)/224 = 109.
    assert_eq!(rig.get(DST, Width::U32), 0xe091_006d);

    rig.poke(FGMAR, SRC + 4);
    rig.poke(BGMAR, BG + 4);
    rig.poke(FGPFCCR, (0x80 << 24) | (2 << 16) | CM_ARGB8888);
    rig.poke(CR, M2M_BLEND | CR_START);
    rig.finish();
    // αFG = 255·128/255 = 128, αBG = 255: αMult = 128, αOUT = 255;
    // G = 255·128/255 = 128.
    assert_eq!(rig.get(DST, Width::U32), 0xff00_8000);
    assert_eq!(blend(0, 0), 0, "two transparent layers make nothing");
}

#[test]
fn blending_converts_each_layer_and_the_output() {
    let rig = Rig::f4();
    // A8 text in white over an RGB565 background, out as RGB565.
    rig.put(SRC, Width::U8, 0xff);
    rig.put(SRC + 1, Width::U8, 0x00);
    rig.put(BG, Width::U16, 0x001f);
    rig.put(BG + 2, Width::U16, 0x001f);
    rig.poke(FGPFCCR, CM_A8);
    rig.poke(FGCOLR, 0x00ff_ffff);
    rig.poke(FGMAR, SRC);
    rig.poke(BGPFCCR, CM_RGB565);
    rig.poke(BGMAR, BG);
    rig.poke(OPFCCR, CM_RGB565);
    rig.poke(OMAR, DST);
    rig.poke(NLR, nlr(2, 1));
    rig.poke(CR, M2M_BLEND | CR_START);
    rig.finish();
    assert_eq!(rig.get(DST, Width::U16), 0xffff, "opaque white over blue");
    assert_eq!(
        rig.get(DST + 2, Width::U16),
        0x001f,
        "transparent: blue stays"
    );
}

// ---------------------------------------------------------------------------
// completion, the interrupt, abort, suspend, the watermark and dead time
// ---------------------------------------------------------------------------

/// Arm a register-to-memory fill, with the watermark out of the way.
fn arm_fill(rig: &Rig, pl: u32, nl: u32, cr: u32) {
    rig.poke(LWR, 0xffff);
    rig.poke(OPFCCR, CM_ARGB8888);
    rig.poke(OCOLR, 0x1234_5678);
    rig.poke(OMAR, DST);
    rig.poke(NLR, nlr(pl, nl));
    rig.poke(CR, R2M | CR_START | cr);
}

#[test]
fn tcif_raises_the_interrupt_and_ifcr_drops_it() {
    let rig = Rig::f4();
    arm_fill(&rig, 4, 4, TCIE);
    assert_eq!(
        Device::next_event_tick(&rig.dev),
        Some(16),
        "the end is an event"
    );
    assert!(!rig.irq.is_high());
    rig.tick(16);
    assert!(rig.irq.is_high());
    assert_eq!(Device::next_event_tick(&rig.dev), None, "idle again");
    rig.poke(IFCR, ISR_TCIF);
    assert_eq!(rig.isr(), 0);
    assert!(!rig.irq.is_high());
}

#[test]
fn abort_stops_a_transfer_mid_way_without_a_flag() {
    let rig = Rig::f4();
    rig.fill(DST, 10 * 4 * 4, 0);
    arm_fill(&rig, 10, 4, TCIE);
    rig.tick(15);
    rig.poke(CR, CR_ABORT | TCIE);
    assert_eq!(
        rig.peek(CR) & (CR_START | CR_ABORT),
        0,
        "START and ABORT read zero"
    );
    assert_eq!(rig.isr(), 0, "an abort raises nothing");
    assert!(!rig.dev.is_busy());
    rig.tick(1000);
    let written = (0..40)
        .filter(|i| rig.get(DST + i * 4, Width::U32) == 0x1234_5678)
        .count();
    assert_eq!(written, 15, "what was written stays; nothing more is");
    assert!(!rig.irq.is_high());
}

#[test]
fn suspend_holds_the_transfer_where_it_stands() {
    let rig = Rig::f4();
    arm_fill(&rig, 10, 1, 0);
    rig.tick(4);
    rig.poke(CR, CR_SUSP);
    assert_eq!(rig.peek(CR) & (CR_START | CR_SUSP), CR_START | CR_SUSP);
    assert_eq!(Device::next_event_tick(&rig.dev), None);
    rig.tick(100);
    assert_eq!(rig.isr() & ISR_TCIF, 0, "suspended");
    rig.poke(CR, 0);
    assert_eq!(rig.finish(), 6, "the six pixels it had left");
    assert_eq!(rig.isr() & ISR_TCIF, ISR_TCIF);
}

#[test]
fn the_line_watermark_rises_at_the_end_of_line_lw() {
    let rig = Rig::f4();
    rig.poke(LWR, 2);
    rig.poke(OPFCCR, CM_ARGB8888);
    rig.poke(OMAR, DST);
    rig.poke(NLR, nlr(5, 10));
    rig.poke(CR, R2M | CR_START | TWIE);
    // Lines 0, 1 and 2 are fifteen pixels: the event is there.
    assert_eq!(Device::next_event_tick(&rig.dev), Some(15));
    rig.tick(14);
    assert_eq!(rig.isr() & ISR_TWIF, 0);
    rig.tick(1);
    assert_eq!(rig.isr() & ISR_TWIF, ISR_TWIF);
    assert!(rig.irq.is_high(), "TWIE");
    assert_eq!(rig.isr() & ISR_TCIF, 0, "and the transfer goes on");
    rig.finish();
    assert_eq!(rig.isr() & ISR_TCIF, ISR_TCIF);
}

#[test]
fn amtcr_adds_dead_time_to_every_access() {
    let rig = Rig::f4();
    rig.poke(AMTCR, (3 << 8) | 1);
    rig.poke(FGPFCCR, CM_ARGB8888);
    rig.poke(FGMAR, SRC);
    rig.poke(OMAR, DST);
    rig.poke(NLR, nlr(5, 1));
    rig.poke(CR, M2M | CR_START);
    assert_eq!(
        rig.finish(),
        5 * 2 * 4,
        "two accesses of 1 + DT cycles a pixel"
    );
    // Disabled, the dead time is stored and costs nothing.
    rig.poke(AMTCR, 3 << 8);
    rig.poke(CR, M2M | CR_START);
    assert_eq!(rig.finish(), 10);
}

#[test]
fn a_bus_fault_is_teif_and_ends_the_transfer() {
    let rig = Rig::f4();
    rig.poke(OPFCCR, CM_ARGB8888);
    // The last 8 bytes of RAM, then nothing.
    rig.poke(OMAR, RAM + RAM_LEN as u32 - 8);
    rig.poke(NLR, nlr(4, 1));
    rig.poke(CR, R2M | CR_START | TEIE);
    rig.tick(100);
    assert_eq!(rig.isr(), ISR_TEIF);
    assert_eq!(rig.peek(CR) & CR_START, 0);
    assert!(rig.irq.is_high());
    // A CLUT loaded from nowhere is the same.
    rig.poke(IFCR, ISR_ALL);
    rig.poke(FGCMAR, 0x3000_0000);
    rig.poke(FGPFCCR, PFCCR_START);
    rig.tick(10);
    assert_eq!(rig.isr(), ISR_TEIF);
    assert_eq!(rig.peek(FGPFCCR) & PFCCR_START, 0);
}

#[test]
fn a_clut_load_runs_before_the_transfer_that_was_queued_behind_it() {
    let rig = Rig::f4();
    rig.put(CLUT_IMG, Width::U32, 0xff00_00ff);
    rig.put(SRC, Width::U8, 0);
    rig.poke(FGCMAR, CLUT_IMG);
    rig.poke(FGPFCCR, PFCCR_START | CM_L8); // one entry
    rig.poke(FGMAR, SRC);
    rig.poke(OPFCCR, CM_ARGB8888);
    rig.poke(OMAR, DST);
    rig.poke(NLR, nlr(1, 1));
    rig.poke(CR, M2M_PFC | CR_START);
    assert_eq!(rig.finish(), 1 + 2);
    assert_eq!(
        rig.isr(),
        ISR_CTCIF | ISR_TWIF | ISR_TCIF,
        "LWR resets to zero, so line 0 is the watermark"
    );
    assert_eq!(
        rig.get(DST, Width::U32),
        0xff00_00ff,
        "through the new entry"
    );
}

// ---------------------------------------------------------------------------
// configuration errors and write protection
// ---------------------------------------------------------------------------

#[test]
fn the_configuration_errors_of_section_11_4_refuse_to_start() {
    // Each case: a register to spoil, its value, and the mode to start.
    type Spoil = (&'static str, u32, Vec<(u64, u32)>);
    let cases: Vec<Spoil> = alloc::vec![
        ("NL = 0", R2M, alloc::vec![(NLR, nlr(4, 0))]),
        ("PL = 0", R2M, alloc::vec![(NLR, nlr(0, 4))]),
        (
            "FGMAR unaligned for ARGB8888",
            M2M_PFC,
            alloc::vec![(FGMAR, SRC + 2)]
        ),
        (
            "FGMAR unaligned for RGB565",
            M2M,
            alloc::vec![(FGPFCCR, CM_RGB565), (FGMAR, SRC + 1)]
        ),
        ("reserved FG CM", M2M_PFC, alloc::vec![(FGPFCCR, 11)]),
        (
            "odd PL with L4",
            M2M_PFC,
            alloc::vec![(FGPFCCR, CM_L4), (NLR, nlr(3, 1))]
        ),
        (
            "odd FGOR with A4",
            M2M_PFC,
            alloc::vec![(FGPFCCR, CM_A4), (FGOR, 1)]
        ),
        ("BGMAR unaligned", M2M_BLEND, alloc::vec![(BGMAR, BG + 1)]),
        ("reserved BG CM", M2M_BLEND, alloc::vec![(BGPFCCR, 15)]),
        ("reserved output CM", R2M, alloc::vec![(OPFCCR, 5)]),
        (
            "OMAR unaligned for the output",
            R2M,
            alloc::vec![(OMAR, DST + 2)]
        ),
    ];
    for (what, mode, spoil) in &cases {
        let rig = Rig::f4();
        rig.poke(FGPFCCR, CM_ARGB8888);
        rig.poke(FGMAR, SRC);
        rig.poke(BGPFCCR, CM_ARGB8888);
        rig.poke(BGMAR, BG);
        rig.poke(OPFCCR, CM_ARGB8888);
        rig.poke(OMAR, DST);
        rig.poke(NLR, nlr(4, 1));
        for (reg, value) in spoil {
            rig.poke(*reg, *value);
        }
        rig.poke(CR, mode | CR_START | (1 << 13));
        assert_eq!(rig.isr(), ISR_CEIF, "{what}");
        assert_eq!(rig.peek(CR) & CR_START, 0, "{what}: not started");
        assert!(rig.irq.is_high(), "{what}: CEIE");
    }

    // What is *not* an error: M2M does not check OMAR or the output CM, and
    // R2M does not look at the foreground.
    let rig = Rig::f4();
    rig.poke(FGPFCCR, CM_RGB888);
    rig.poke(FGMAR, SRC + 1);
    rig.poke(OPFCCR, 7);
    rig.poke(OMAR, DST + 1);
    rig.poke(NLR, nlr(1, 1));
    rig.poke(CR, M2M | CR_START);
    assert_eq!(rig.isr() & ISR_CEIF, 0);
    rig.finish();
    rig.poke(FGPFCCR, 12);
    rig.poke(OPFCCR, CM_ARGB8888);
    rig.poke(OMAR, DST);
    rig.poke(CR, R2M | CR_START);
    assert_eq!(rig.isr() & ISR_CEIF, 0);

    // A word-aligned CLUT address for an ARGB8888 CLUT.
    let rig = Rig::f4();
    rig.poke(FGCMAR, CLUT_IMG + 2);
    rig.poke(FGPFCCR, PFCCR_START);
    assert_eq!(rig.isr(), ISR_CEIF);
    assert_eq!(rig.peek(FGPFCCR) & PFCCR_START, 0);
    rig.poke(FGPFCCR, PFCCR_START | PFCCR_CCM);
    assert_eq!(
        rig.peek(FGPFCCR) & PFCCR_START,
        PFCCR_START,
        "RGB888 is any byte"
    );
}

#[test]
fn the_configuration_is_read_only_while_a_transfer_runs() {
    let rig = Rig::f4();
    arm_fill(&rig, 10, 10, 0);
    rig.poke(OMAR, RAM);
    rig.poke(NLR, nlr(1, 1));
    rig.poke(OCOLR, 0);
    rig.poke(CR, M2M | CR_START | TCIE);
    assert_eq!(rig.peek(OMAR), DST);
    assert_eq!(rig.peek(NLR), nlr(10, 10));
    assert_eq!(rig.peek(OCOLR), 0x1234_5678);
    assert_eq!(
        rig.peek(CR),
        R2M | CR_START | TCIE,
        "only the enables moved"
    );
    rig.finish();
    rig.poke(OMAR, RAM);
    assert_eq!(rig.peek(OMAR), RAM, "and writable once it is done");
}

#[test]
fn reserved_bits_read_as_zero() {
    let rig = Rig::f4();
    for (reg, want) in [
        (CR, 0x0003_3f02),
        (FGOR, 0x3fff),
        (FGPFCCR, 0xff03_ff1f),
        (FGCOLR, 0x00ff_ffff),
        (OPFCCR, 0x7),
        (NLR, 0x3fff_ffff),
        (LWR, 0xffff),
        (AMTCR, 0xff01),
        (0x50, 0),
        (0x3fc, 0),
    ] {
        // Every bit but `CR.START` and `xGPFCCR.START`, which would start
        // something rather than be stored.
        rig.poke(reg, 0xffff_ffde);
        assert_eq!(rig.peek(reg), want & 0xffff_ffde, "{reg:#x}");
        rig.poke(IFCR, ISR_ALL);
        rig.poke(CR, 0);
    }
}

// ---------------------------------------------------------------------------
// the variants
// ---------------------------------------------------------------------------

#[test]
fn the_f7_inverts_alpha_and_swaps_red_and_blue() {
    let rig = Rig::new(Variant::F7);
    rig.put(SRC, Width::U32, 0x20aa_bbcc);
    rig.poke(FGPFCCR, PFCCR_AI | PFCCR_RBS | CM_ARGB8888);
    rig.poke(FGMAR, SRC);
    rig.poke(OPFCCR, CM_ARGB8888);
    rig.poke(OMAR, DST);
    rig.poke(NLR, nlr(1, 1));
    rig.poke(CR, M2M_PFC | CR_START);
    rig.finish();
    assert_eq!(rig.get(DST, Width::U32), 0xdfcc_bbaa);
    // And on the output side.
    rig.poke(FGPFCCR, CM_ARGB8888);
    rig.poke(OPFCCR, OPFCCR_AI | OPFCCR_RBS | CM_ARGB8888);
    rig.poke(CR, M2M_PFC | CR_START);
    rig.finish();
    assert_eq!(rig.get(DST, Width::U32), 0xdfcc_bbaa);

    // The F4 has neither bit.
    let f4 = Rig::f4();
    f4.poke(FGPFCCR, PFCCR_AI | PFCCR_RBS);
    assert_eq!(f4.peek(FGPFCCR), 0);
}

#[test]
fn the_u5_counts_line_offsets_in_bytes_with_lom() {
    let rig = Rig::new(Variant::U5);
    rig.fill(DST, 64, 0);
    rig.poke(OPFCCR, CM_RGB565);
    rig.poke(OCOLR, 0xffff);
    rig.poke(OMAR, DST);
    // Two pixels (four bytes) a line, then ten bytes to the next.
    rig.poke(OOR, 10);
    rig.poke(NLR, nlr(2, 2));
    rig.poke(CR, R2M | CR_LOM | CR_START);
    rig.finish();
    assert_eq!(rig.get(DST, Width::U32), 0xffff_ffff);
    assert_eq!(rig.get(DST + 4, Width::U32), 0);
    assert_eq!(rig.get(DST + 14, Width::U16), 0xffff, "line 1 at 4 + 10");
    assert_eq!(rig.get(DST + 16, Width::U16), 0xffff);
    assert_eq!(rig.get(DST + 18, Width::U16), 0);
    // LOM and the third MODE bit do not exist on the F4.
    let f4 = Rig::f4();
    f4.poke(CR, CR_LOM | (7 << 16));
    assert_eq!(f4.peek(CR), 3 << 16);
}

#[test]
fn the_u5_blends_over_a_fixed_foreground() {
    let rig = Rig::new(Variant::U5);
    rig.put(BG, Width::U32, 0xff00_00ff);
    rig.poke(FGPFCCR, 0x8000_0000);
    rig.poke(FGCOLR, 0x00ff_0000);
    rig.poke(BGPFCCR, CM_ARGB8888);
    rig.poke(BGMAR, BG);
    // An FGMAR the mode does not read, so nothing checks it.
    rig.poke(FGMAR, 3);
    rig.poke(OPFCCR, CM_ARGB8888);
    rig.poke(OMAR, DST);
    rig.poke(NLR, nlr(1, 1));
    rig.poke(CR, BLEND_FIXED_FG | CR_START);
    assert_eq!(rig.finish(), 2);
    assert_eq!(
        rig.get(DST, Width::U32) as u32,
        blend(0x80ff_0000, 0xff00_00ff)
    );
    // `110` is reserved.
    rig.poke(CR, (6 << 16) | CR_START);
    assert_eq!(rig.isr() & ISR_CEIF, ISR_CEIF);
}

// ---------------------------------------------------------------------------
// the H7's YCbCr foreground (RM0399 §19.3.13, §19.3.14)
// ---------------------------------------------------------------------------

/// `FGPFCCR.CSS`.
const CSS_444: u32 = 0 << 18;
const CSS_422: u32 = 1 << 18;
const CSS_420: u32 = 2 << 18;

/// Lay a `width` × `height` image out as the JPEG codec does, in MCUs of
/// Table 148's block order: each MCU's Y blocks left to right then top to
/// bottom, then its Cb block and its Cr block, the MCUs in raster order.
/// `luma(x, y)` is a pixel's Y; `chroma(mcu, cx, cy)` an MCU's chroma
/// sample `(cb, cr)`.
fn mcu_image(
    css: u32,
    width: u32,
    height: u32,
    luma: impl Fn(u32, u32) -> u8,
    chroma: impl Fn(u32, u32, u32) -> (u8, u8),
) -> Vec<u8> {
    let (mw, mh) = match css {
        CSS_444 => (8, 8),
        CSS_422 => (16, 8),
        _ => (16, 16),
    };
    let mut out = Vec::new();
    for mrow in 0..height / mh {
        for mcol in 0..width / mw {
            for by in 0..mh / 8 {
                for bx in 0..mw / 8 {
                    for i in 0..64 {
                        out.push(luma(mcol * mw + bx * 8 + i % 8, mrow * mh + by * 8 + i / 8));
                    }
                }
            }
            let mcu = mrow * (width / mw) + mcol;
            for cr in [false, true] {
                for i in 0..64 {
                    let (b, r) = chroma(mcu, i % 8, i / 8);
                    out.push(if cr { r } else { b });
                }
            }
        }
    }
    out
}

/// An H7 rig with `image` at `SRC`, set to convert it (`pl` × `nl`) into
/// `out_cm` at `DST`.
fn ycbcr_rig(image: &[u8], fgpfccr: u32, out_cm: u32, pl: u32, nl: u32) -> Rig {
    let rig = Rig::new(Variant::H7);
    for (i, &b) in image.iter().enumerate() {
        rig.put(SRC + i as u32, Width::U8, u64::from(b));
    }
    rig.poke(FGPFCCR, fgpfccr);
    rig.poke(FGMAR, SRC);
    rig.poke(OPFCCR, out_cm);
    rig.poke(OMAR, DST);
    rig.poke(NLR, nlr(pl, nl));
    rig
}

#[test]
fn the_h7_converts_an_mcu_ordered_420_foreground_to_rgb565() {
    // Two 4:2:0 MCUs side by side: 32 × 16. Gray (chroma 128) but for four
    // chroma samples, whose 2 × 2 pixels take the colours below.
    let luma = |x: u32, y: u32| match (x / 16, x % 16 >= 8 && y >= 8) {
        (0, true) => 60, // MCU 0's Y4
        (0, false) => 128,
        _ => 100,
    };
    let chroma = |mcu: u32, cx: u32, cy: u32| match (mcu, cx, cy) {
        (0, 0, 0) => (128, 255),
        (0, 4, 4) => (160, 70),
        (1, 7, 7) => (255, 128),
        (1, 3, 5) => (90, 200),
        _ => (128, 128),
    };
    let image = mcu_image(CSS_420, 32, 16, luma, chroma);
    assert_eq!(image.len(), 2 * 384);
    let rig = ycbcr_rig(&image, CSS_420 | CM_YCBCR, CM_RGB565, 32, 16);
    rig.poke(CR, M2M_PFC | CR_START);
    rig.finish();
    assert_eq!(rig.isr() & (ISR_TCIF | ISR_CEIF), ISR_TCIF);
    let px = |x: u32, y: u32| rig.get(DST + 2 * (y * 32 + x), Width::U16) as u32;
    // The values are T.871 §7's equations worked exactly, rounded to the
    // nearest and clamped, then cut to 5:6:5.
    for (x, y, want, what) in [
        // Y 128, Cr 255: (255, 37, 128).
        (0, 0, 0xf930, "MCU 0, chroma (0, 0)"),
        (1, 1, 0xf930, "the same sample, down and across"),
        (2, 0, 0x8410, "the next sample: gray 128"),
        // Y 60, Cb 160, Cr 70: (0, 90, 117).
        (8, 8, 0x02ce, "MCU 0's Y4, chroma (4, 4)"),
        (9, 9, 0x02ce, "MCU 0's Y4, chroma (4, 4), down and across"),
        (10, 8, 0x39e7, "gray 60"),
        (7, 8, 0x8410, "MCU 0's Y3 at gray 128"),
        // Y 128 in MCU 1 is 100; Cb 255: (100, 56, 255).
        (30, 14, 0x61df, "MCU 1, chroma (7, 7)"),
        (31, 15, 0x61df, "MCU 1, chroma (7, 7), the last pixel"),
        // Y 100, Cb 90, Cr 200: (201, 62, 33).
        (22, 10, 0xc9e4, "MCU 1, chroma (3, 5)"),
        (23, 11, 0xc9e4, "MCU 1, chroma (3, 5), down and across"),
        (16, 0, 0x632c, "MCU 1 at gray 100"),
    ] {
        assert_eq!(px(x, y), want, "({x}, {y}): {what}");
    }
}

#[test]
fn every_subsampling_puts_each_pixel_where_table_148_says() {
    // Distinct lumas and gray chroma: the ARGB8888 output is the luma itself
    // in each of R, G and B, so every pixel's source byte is checked.
    let luma = |x: u32, y: u32| (x * 7 + y * 29 + 3) as u8;
    for (css, w, h) in [(CSS_444, 24, 16), (CSS_422, 32, 16), (CSS_420, 32, 32)] {
        let image = mcu_image(css, w, h, luma, |_, _, _| (128, 128));
        let rig = ycbcr_rig(&image, css | CM_YCBCR, CM_ARGB8888, w, h);
        rig.poke(CR, M2M_PFC | CR_START);
        rig.finish();
        for y in 0..h {
            for x in 0..w {
                let l = u32::from(luma(x, y));
                assert_eq!(
                    rig.get(DST + 4 * (y * w + x), Width::U32) as u32,
                    0xff00_0000 | l << 16 | l << 8 | l,
                    "CSS {}: ({x}, {y})",
                    css >> 18
                );
            }
        }
    }
    // 4:2:2's chroma is one sample a pixel pair, every line its own: Cb 255
    // at (3, 5) is pixels 6 and 7 of line 5, nothing above or below.
    let image = mcu_image(
        CSS_422,
        16,
        8,
        |_, _| 128,
        |_, cx, cy| {
            if (cx, cy) == (3, 5) {
                (255, 128)
            } else {
                (128, 128)
            }
        },
    );
    let rig = ycbcr_rig(&image, CSS_422 | CM_YCBCR, CM_ARGB8888, 16, 8);
    rig.poke(CR, M2M_PFC | CR_START);
    rig.finish();
    let px = |x: u32, y: u32| rig.get(DST + 4 * (y * 16 + x), Width::U32) as u32;
    assert_eq!(px(6, 5), 0xff80_54ff);
    assert_eq!(px(7, 5), 0xff80_54ff);
    assert_eq!(px(6, 4), 0xff80_8080);
    assert_eq!(px(8, 5), 0xff80_8080);
}

#[test]
fn a_ycbcr_pixel_is_opaque_before_am_and_strides_by_pl_plus_lo() {
    // Two 4:4:4 MCUs across the image, of which the transfer takes the
    // first eight pixels of each line: PL 8, LO 8.
    let luma = |x: u32, y: u32| (x + 16 * y) as u8;
    let image = mcu_image(CSS_444, 16, 8, luma, |_, _, _| (128, 128));
    let rig = ycbcr_rig(&image, CSS_444 | CM_YCBCR, CM_ARGB8888, 8, 8);
    rig.poke(FGOR, 8);
    rig.poke(CR, M2M_PFC | CR_START);
    rig.finish();
    assert_eq!(rig.isr() & ISR_CEIF, 0);
    for y in 0..8 {
        for x in 0..8 {
            let l = u32::from(luma(x, y));
            assert_eq!(
                rig.get(DST + 4 * (y * 8 + x), Width::U32) as u32,
                0xff00_0000 | l << 16 | l << 8 | l
            );
        }
    }
    // AM = 01 replaces the 0xFF; AM = 10 multiplies it.
    rig.poke(FGPFCCR, 0x4001_0000 | CSS_444 | CM_YCBCR);
    rig.poke(CR, M2M_PFC | CR_START);
    rig.finish();
    assert_eq!(rig.get(DST, Width::U32) >> 24, 0x40);
    rig.poke(FGPFCCR, 0x4002_0000 | CSS_444 | CM_YCBCR);
    rig.poke(CR, M2M_PFC | CR_START);
    rig.finish();
    assert_eq!(rig.get(DST, Width::U32) >> 24, 0x40);
}

#[test]
fn the_ycbcr_configuration_errors_are_those_of_section_19_3_13() {
    let image = alloc::vec![0x80; 4 * 384];
    let refused = |rig: &Rig, cr: u32, what: &str| {
        rig.poke(IFCR, ISR_ALL);
        rig.poke(CR, cr | CR_START);
        assert_eq!(rig.isr() & ISR_CEIF, ISR_CEIF, "{what}: CEIF");
        assert!(!rig.dev.is_busy(), "{what}: nothing starts");
    };
    let accepted = |rig: &Rig, cr: u32, what: &str| {
        rig.poke(IFCR, ISR_ALL);
        rig.poke(CR, cr | CR_START);
        assert_eq!(rig.isr() & ISR_CEIF, 0, "{what}: no CEIF");
        rig.finish();
        assert_eq!(rig.isr() & ISR_TCIF, ISR_TCIF, "{what}: done");
    };

    // Memory-to-memory: there is no YCbCr output to copy into.
    let rig = ycbcr_rig(&image, CSS_420 | CM_YCBCR, CM_RGB565, 16, 16);
    refused(&rig, M2M, "M2M");
    accepted(&rig, M2M_PFC, "PFC");

    // 4:4:4 wants PL + LO a multiple of 8, the others of 16.
    let rig = ycbcr_rig(&image, CSS_444 | CM_YCBCR, CM_RGB565, 12, 8);
    refused(&rig, M2M_PFC, "4:4:4, PL 12");
    rig.poke(FGOR, 4);
    accepted(&rig, M2M_PFC, "4:4:4, PL 12 + LO 4");
    for css in [CSS_422, CSS_420] {
        let rig = ycbcr_rig(&image, css | CM_YCBCR, CM_RGB565, 8, 8);
        refused(&rig, M2M_PFC, "PL 8");
        rig.poke(FGOR, 8);
        accepted(&rig, M2M_PFC, "PL 8 + LO 8");
    }

    // The reserved CSS.
    let rig = ycbcr_rig(&image, (3 << 18) | CM_YCBCR, CM_RGB565, 16, 16);
    refused(&rig, M2M_PFC, "CSS 11");

    // A CLUT load with the foreground in YCbCr: refused, nothing loads.
    let rig = Rig::new(Variant::H7);
    rig.poke(FGCMAR, CLUT_IMG);
    rig.poke(FGPFCCR, CSS_420 | CM_YCBCR | PFCCR_START);
    assert_eq!(rig.isr() & ISR_CEIF, ISR_CEIF, "a CLUT load");
    assert_eq!(rig.peek(FGPFCCR) & PFCCR_START, 0);
    assert!(!rig.dev.is_busy());

    // The background has no YCbCr, and no CSS bits.
    let rig = ycbcr_rig(&image, CM_ARGB8888, CM_RGB565, 16, 16);
    rig.poke(BGPFCCR, CSS_420 | CM_YCBCR);
    assert_eq!(rig.peek(BGPFCCR), CM_YCBCR, "BGPFCCR has no CSS");
    rig.poke(BGMAR, BG);
    refused(&rig, M2M_BLEND, "a YCbCr background");
    assert_eq!(rig.peek(FGPFCCR), CM_ARGB8888);
    rig.poke(FGPFCCR, CSS_420 | CM_ARGB8888);
    assert_eq!(rig.peek(FGPFCCR), CSS_420 | CM_ARGB8888, "FGPFCCR has");

    // Nor has the U5's block (RM0456; `stm32u585xx.h` has no CSS): 1011 is
    // a reserved mode there, as before.
    let rig = Rig::new(Variant::U5);
    for (i, &b) in image.iter().enumerate() {
        rig.put(SRC + i as u32, Width::U8, u64::from(b));
    }
    rig.poke(FGPFCCR, CSS_420 | CM_YCBCR);
    assert_eq!(rig.peek(FGPFCCR), CM_YCBCR, "no CSS on the U5");
    rig.poke(FGMAR, SRC);
    rig.poke(OPFCCR, CM_RGB565);
    rig.poke(OMAR, DST);
    rig.poke(NLR, nlr(16, 16));
    refused(&rig, M2M_PFC, "the U5");
}

#[test]
fn the_conversion_is_t871_worked_exactly() {
    // Gray, the corners and a few colours, against the equations of T.871
    // §7 worked by hand to the nearest integer and clamped.
    for ((y, cb, cr), rgb) in [
        ((0, 128, 128), 0x00_0000),
        ((255, 128, 128), 0xff_ffff),
        ((128, 128, 255), 0xff_2580),
        ((128, 255, 128), 0x80_54ff),
        ((128, 0, 0), 0x00_ff00),
        ((76, 85, 255), 0xfe_0000),
        ((29, 255, 107), 0x00_00fe),
        ((100, 90, 200), 0xc9_3e21),
        ((60, 160, 70), 0x00_5a75),
        // Close to a half: 0.344136 · 126 + 0.714136 · 31 = 65.499352, so
        // G is 65 — where sixteen-bit fixed-point coefficients give 66.
        ((0, 2, 97), 0x00_4100),
    ] {
        assert_eq!(ycbcr_to_rgb(y, cb, cr), rgb, "Y {y} Cb {cb} Cr {cr}");
    }
}

// ---------------------------------------------------------------------------
// debug, reset, the gate, the snapshot, the class
// ---------------------------------------------------------------------------

#[test]
fn a_debug_read_changes_nothing_and_a_debug_write_is_refused() {
    let rig = Rig::f4();
    arm_fill(&rig, 10, 1, 0);
    rig.tick(3);
    let before = snapshot(&rig.dev);
    for offset in (0..WINDOW).step_by(4) {
        let _ = rig.peek_debug(offset);
    }
    assert_eq!(hash(&snapshot(&rig.dev)), hash(&before));
    assert!(
        rig.regs
            .write(IFCR, &ISR_ALL.to_le_bytes(), MemAttrs::DEBUG)
            .is_err()
    );
    assert!(
        rig.regs
            .write(CR, &CR_ABORT.to_le_bytes(), MemAttrs::DEBUG)
            .is_err()
    );
    assert!(rig.dev.is_busy());
}

#[test]
fn a_snapshot_mid_transfer_round_trips_to_the_same_state_hash() {
    let saved = Rig::f4();
    // A blend through a CLUT, stopped part way through.
    saved.put(CLUT_IMG, Width::U32, 0x80ff_0000);
    saved.put(CLUT_IMG + 4, Width::U32, 0xff00_ff00);
    saved.poke(FGCMAR, CLUT_IMG);
    saved.poke(FGPFCCR, (1 << 8) | PFCCR_START | CM_L8);
    saved.finish();
    for i in 0..20u32 {
        saved.put(SRC + i, Width::U8, u64::from(i % 2));
        saved.put(BG + i * 4, Width::U32, 0xff00_00ff);
    }
    saved.poke(FGMAR, SRC);
    saved.poke(BGPFCCR, CM_ARGB8888);
    saved.poke(BGMAR, BG);
    saved.poke(OPFCCR, CM_RGB565);
    saved.poke(OMAR, DST);
    saved.poke(NLR, nlr(5, 4));
    saved.poke(LWR, 3);
    saved.poke(AMTCR, (1 << 8) | 1);
    saved.poke(CR, M2M_BLEND | CR_START | TCIE);
    saved.tick(29); // 4 pixels at 6 ticks, and 5 ticks of credit toward the 5th
    let bytes = snapshot(&saved.dev);

    let restored = Rig::f4();
    restore(&restored.dev, &bytes);
    assert_eq!(
        hash(&snapshot(&restored.dev)),
        hash(&bytes),
        "the state hash"
    );
    let image =
        |rig: &Rig| -> Vec<u32> { (0..WINDOW / 4).map(|i| rig.peek_debug(i * 4)).collect() };
    assert_eq!(image(&saved), image(&restored));
    assert_eq!(
        Device::next_event_tick(&saved.dev),
        Device::next_event_tick(&restored.dev)
    );

    // Both finish on the same tick and paint the same pixels from the one
    // they stopped at; give the restored rig the same source images.
    for i in 0..20u32 {
        restored.put(SRC + i, Width::U8, u64::from(i % 2));
        restored.put(BG + i * 4, Width::U32, 0xff00_00ff);
    }
    let a = saved.finish();
    let b = restored.finish();
    assert_eq!(a, b);
    assert_eq!(a, 20 * 6 - 29);
    for i in 4..20u32 {
        assert_eq!(
            saved.get(DST + i * 2, Width::U16),
            restored.get(DST + i * 2, Width::U16),
            "pixel {i}"
        );
    }
    assert_eq!(restored.get(DST, Width::U16), 0, "and did not start over");
    assert_eq!(hash(&snapshot(&saved.dev)), hash(&snapshot(&restored.dev)));
}

#[test]
fn a_reset_puts_everything_back_but_time() {
    let rig = Rig::f4();
    rig.poke(FGCLUT, 0x1234_5678);
    arm_fill(&rig, 10, 10, TCIE);
    rig.tick(7);
    Device::reset(&rig.dev, ResetKind::Cold);
    assert!(!rig.dev.is_busy());
    assert_eq!(rig.peek(CR), 0);
    assert_eq!(rig.peek(FGCLUT), 0);
    assert_eq!(Device::current_tick(&rig.dev), 7);
    assert_eq!(Device::next_event_tick(&rig.dev), None);
}

#[test]
fn a_gated_block_reads_zero_and_its_transfer_waits() {
    let rig = Rig::f4();
    let pin = Device::sink(&rig.dev, gate::ENABLE_PIN, &[WireId::new(9)]).expect("enable");
    pin.sink.set_level(WireId::new(9), 0, Level::High);
    arm_fill(&rig, 10, 1, 0);
    rig.tick(4);
    pin.sink.set_level(WireId::new(9), 0, Level::Low);
    assert_eq!(rig.peek(CR), 0, "DMA2DEN clear: reads zero");
    assert_eq!(Device::next_event_tick(&rig.dev), None);
    rig.tick(100);
    pin.sink.set_level(WireId::new(9), 0, Level::High);
    assert_eq!(rig.isr() & ISR_TCIF, 0, "no clock, no pixels");
    assert_eq!(rig.finish(), 6);
}

#[test]
fn the_class_is_registrable_and_agrees_with_its_schema() {
    let mut reg = Registry::new();
    register(&mut reg).unwrap();
    assert!(register(&mut reg).is_err());
    let device = reg.create(CLASS_NAME, &Props::new()).unwrap();
    assert_eq!(device.class().name, CLASS_NAME);
    let u5 = Dma2d::new(&Props::new().with("variant", Value::from("u5"))).unwrap();
    assert_eq!(u5.variant(), Variant::U5);
    assert!(Dma2d::new(&Props::new().with("variant", Value::from("h9"))).is_err());

    let schema = schema();
    assert_eq!(
        schema.port_named(IRQ_PIN).map(|p| p.dir),
        Some(PortDir::Out)
    );
    assert!(schema.port_named(gate::ENABLE_PIN).is_some());
    assert!(schema.port_named(gate::RESET_PIN).is_some());
    let dev = Dma2d::with_variant(Variant::F4);
    assert!(Device::is_lazy(&dev));
    assert_eq!(Device::region(&dev, "").map(|r| r.len()), Some(WINDOW));
}

// ---------------------------------------------------------------------------
// TrustZone: the attribute a TZSC gives the master
// ---------------------------------------------------------------------------

/// A block that records the security and privilege of each write.
#[derive(Debug, Default)]
struct AttrProbe {
    /// Bit 0: a Non-secure unprivileged write was seen; bit 1: a Secure
    /// privileged one; bit 2: anything else.
    seen: AtomicU32,
}

impl MemOps for AttrProbe {
    fn read(&self, _offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        dst.fill(0);
        Ok(())
    }

    fn write(&self, _offset: u64, _src: &[u8], attrs: MemAttrs) -> MemResult {
        let bit = match (attrs.secure, attrs.privileged) {
            (false, false) => 1,
            (true, true) => 2,
            _ => 4,
        };
        self.seen.fetch_or(bit, Ordering::Relaxed);
        Ok(())
    }
}

#[test]
fn every_access_carries_the_attribute_the_tzsc_publishes() {
    use crate::dev::stm32::master::{MasterAttrs, TZSC_MASTER};
    let rig = Rig::new(Variant::U5);
    let probe = Arc::new(AttrProbe::default());
    rig.space
        .topology()
        .map(
            Arc::new(MemRegion::io(
                "probe",
                0x100,
                Arc::clone(&probe) as Arc<dyn MemOps>,
            )),
            0x3000_0000,
        )
        .expect("maps");
    let Some(Export::Opaque(handle)) = Device::export(&rig.dev, TZSC_MASTER) else {
        panic!("the DMA2D publishes its master attribute");
    };
    let master = Arc::clone(&handle)
        .downcast::<MasterAttrs>()
        .expect("as a MasterAttrs");
    let fill = || {
        rig.poke(OPFCCR, CM_ARGB8888);
        rig.poke(OMAR, 0x3000_0000);
        rig.poke(NLR, nlr(1, 1));
        rig.poke(CR, R2M | CR_START);
        rig.finish();
    };
    // Out of reset, and on every board no TZSC links: Non-secure,
    // unprivileged.
    fill();
    assert_eq!(probe.seen.swap(0, Ordering::Relaxed), 1);
    master.set(true, true);
    fill();
    assert_eq!(probe.seen.swap(0, Ordering::Relaxed), 2);
    // The cell is not chip state: the snapshot is the same either way.
    let secure = snapshot(&rig.dev);
    master.set(false, false);
    assert_eq!(snapshot(&rig.dev), secure);
}
