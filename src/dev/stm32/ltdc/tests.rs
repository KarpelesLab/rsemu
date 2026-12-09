//! Tests for the LTDC, against RM0433 §32's description of each behaviour.

use super::*;

use alloc::vec::Vec;

use crate::core::props::Value;
use crate::core::registry::Registry;
use crate::core::space::{RamStore, Region as MemRegion};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::AtomicU32;
use crate::core::wire::{Wire, WireIdAllocator, WireSink};
use crate::dev::lcd::panel::read_frame;

/// Where the RAM under every rig starts, and how much there is.
const RAM: u32 = 0x2400_0000;
const RAM_LEN: u64 = 0x2_0000;

/// Where the tests put the two layers' frame buffers.
const FB1: u32 = RAM;
const FB2: u32 = RAM + 0x8000;

const L1: u64 = LAYER1;
const L2: u64 = LAYER1 + LAYER_STRIDE;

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

/// A controller with RAM under it and probes on both interrupt lines.
struct Rig {
    dev: Ltdc,
    space: Arc<AddressSpace>,
    regs: Registers,
    irq: Arc<Probe>,
    err: Arc<Probe>,
    _wires: [Arc<Wire>; 2],
}

impl Rig {
    fn new(width: u32, height: u32) -> Rig {
        let space = Arc::new(AddressSpace::new("mem", 32));
        space
            .topology()
            .map(
                Arc::new(MemRegion::ram("ram", Arc::new(RamStore::new(RAM_LEN)))),
                u64::from(RAM),
            )
            .expect("maps");
        let dev = Ltdc::with_glass(width, height);
        dev.attach_bus(&space, RequesterId::ANONYMOUS);
        let regs = Registers {
            shared: Arc::clone(&dev.shared),
        };
        let ids = WireIdAllocator::new();
        let probe = |pin: &str| {
            let id = ids.alloc();
            let probe = Arc::new(Probe::default());
            let wire = Wire::builder()
                .source(id)
                .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
                .build_shared();
            Device::connect(&dev, pin, WireSource::new(Arc::clone(&wire), id)).unwrap();
            (probe, wire)
        };
        let (irq, w1) = probe(IRQ_PIN);
        let (err, w2) = probe(ERR_PIN);
        Rig {
            dev,
            space,
            regs,
            irq,
            err,
            _wires: [w1, w2],
        }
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

    /// Let `ticks` pixel clocks pass.
    fn tick(&self, ticks: u64) {
        let now = Device::current_tick(&self.dev);
        Device::advance_to(&self.dev, now + ticks);
    }

    fn put(&self, addr: u32, width: Width, value: u64) {
        self.space
            .write(u64::from(addr), width, value, MemAttrs::DEFAULT)
            .expect("mapped");
    }

    /// RM0433 §32.4.1's worked example scaled down: HSYNC 2 pixels, HBP 3,
    /// `w` active pixels, HFP 4; VSYNC 1 line, VBP 2, `h` active lines,
    /// VFP 3. So a line is `w + 9` pixel clocks and a frame `h + 6` lines.
    fn timings(&self, w: u32, h: u32) {
        let (hsw, hbp, hfp) = (2, 3, 4);
        let (vsh, vbp, vfp) = (1, 2, 3);
        self.poke(SSCR, ((hsw - 1) << 16) | (vsh - 1));
        self.poke(BPCR, ((hsw + hbp - 1) << 16) | (vsh + vbp - 1));
        self.poke(AWCR, ((hsw + hbp + w - 1) << 16) | (vsh + vbp + h - 1));
        self.poke(
            TWCR,
            ((hsw + hbp + w + hfp - 1) << 16) | (vsh + vbp + h + vfp - 1),
        );
    }

    /// A layer covering the active area from its top-left, `w` × `h`, in
    /// format `pf` at `fb`.
    fn layer(&self, base: u64, fb: u32, pf: u32, w: u32, h: u32) {
        let bpp = bytes_per_pixel(pf) as u32;
        // AHBP = 4, AVBP = 2 in `timings`.
        self.poke(base + LWHPCR, ((4 + w) << 16) | 5);
        self.poke(base + LWVPCR, ((2 + h) << 16) | 3);
        self.poke(base + LPFCR, pf);
        self.poke(base + LCFBAR, fb);
        self.poke(base + LCFBLR, ((w * bpp) << 16) | (w * bpp + 7));
        self.poke(base + LCFBLNR, h);
        self.poke(base + LCR, LCR_LEN);
    }

    fn frame(&self) -> Vec<Vec<[u8; 3]>> {
        read_frame(&self.dev)
    }
}

/// FNV-1a: the hash a picture or a snapshot is compared by.
fn hash(bytes: &[u8]) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for &b in bytes {
        h = (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
    }
    h
}

fn picture_hash(rows: &[Vec<[u8; 3]>]) -> u64 {
    let bytes: Vec<u8> = rows.iter().flatten().flatten().copied().collect();
    hash(&bytes)
}

fn snapshot(dev: &Ltdc) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("ltdc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("ltdc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(dev, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(dev: &Ltdc, bytes: &[u8]) {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("ltdc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(dev, &mut chunk.reader()).unwrap();
}

// ---------------------------------------------------------------------------
// registers
// ---------------------------------------------------------------------------

#[test]
fn the_registers_reset_to_the_manual_s_values() {
    let rig = Rig::new(8, 4);
    for offset in [SSCR, BPCR, AWCR, TWCR, SRCR, BCCR, IER, ISR, LIPCR] {
        assert_eq!(rig.peek(offset), 0, "{offset:#x}");
    }
    assert_eq!(rig.peek(GCR), 0x0000_2220, "GCR");
    assert_eq!(rig.peek(CDSR), 0x0000_000f, "CDSR");
    for base in [L1, L2] {
        assert_eq!(rig.peek(base + LCACR), 0xff, "LxCACR");
        assert_eq!(rig.peek(base + LBFCR), 0x0607, "LxBFCR");
        assert_eq!(rig.peek(base + LCR), 0);
    }
}

#[test]
fn reserved_bits_read_zero_and_the_gaps_ignore_writes() {
    let rig = Rig::new(8, 4);
    rig.poke(SSCR, 0xffff_ffff);
    assert_eq!(rig.peek(SSCR), 0x0fff_07ff);
    rig.poke(GCR, 0xffff_fffe);
    assert_eq!(rig.peek(GCR), 0xf001_2220, "DRW/DGW/DBW are read-only");
    rig.poke(IER, 0xffff_ffff);
    assert_eq!(rig.peek(IER), 0xf);
    for gap in [0x00, 0x04, 0x1c, 0x20, 0x28, 0x30, 0x4c, 0x80, 0x200, 0xffc] {
        rig.poke(gap, 0xffff_ffff);
        assert_eq!(rig.peek(gap), 0, "{gap:#x}");
    }
    // LxCLUTWR is write-only.
    rig.poke(L1 + LCLUTWR, 0x05aa_bbcc);
    assert_eq!(rig.peek(L1 + LCLUTWR), 0);
    // A byte access is not a register access.
    let mut byte = [0u8; 1];
    assert_eq!(
        rig.regs.read(GCR, &mut byte, MemAttrs::DEFAULT),
        Err(BusError::BadAccess)
    );
}

#[test]
fn layer_registers_are_shadowed_until_an_immediate_reload() {
    let rig = Rig::new(8, 4);
    rig.poke(L1 + LCFBAR, 0x1234_5678);
    rig.poke(L2 + LCACR, 0x80);
    // "The shadow registers read back the active values."
    assert_eq!(rig.peek(L1 + LCFBAR), 0);
    assert_eq!(rig.peek(L2 + LCACR), 0xff);
    rig.poke(SRCR, SRCR_IMR);
    assert_eq!(rig.peek(L1 + LCFBAR), 0x1234_5678);
    assert_eq!(rig.peek(L2 + LCACR), 0x80);
    assert_eq!(rig.peek(SRCR), 0, "IMR clears once the reload is done");
    assert_eq!(rig.peek(ISR), 0, "an immediate reload raises no flag");
}

#[test]
fn a_vertical_blanking_reload_waits_for_line_aah_plus_one() {
    let rig = Rig::new(8, 4);
    rig.timings(8, 4); // AAH = 1 + 2 + 4 - 1 = 6; TOTALH = 9; line = 17 px.
    rig.poke(IER, ISR_RRIF);
    rig.poke(GCR, GCR_LTDCEN);
    rig.poke(L1 + LCFBAR, FB2);
    rig.poke(SRCR, SRCR_VBR);
    assert_eq!(rig.peek(SRCR), SRCR_VBR);
    // Writing zero cannot cancel it.
    rig.poke(SRCR, 0);
    assert_eq!(rig.peek(SRCR), SRCR_VBR);

    // Enabled, the generator stood at the last pixel of the frame; the
    // reload is the first pixel of line 7: 1 + 7 lines of 17 pixels.
    let at = 1 + 7 * 17;
    assert_eq!(Device::next_event_tick(&rig.dev), Some(at));
    rig.tick(at - 1);
    assert_eq!(rig.peek(L1 + LCFBAR), 0, "not yet");
    assert!(!rig.irq.is_high());
    rig.tick(1);
    assert_eq!(rig.peek(L1 + LCFBAR), FB2);
    assert_eq!(rig.peek(SRCR), 0);
    // LIPOS resets to zero, so line 0 raised LIF on the way: a flag, with
    // its enable clear.
    assert_eq!(rig.peek(ISR), ISR_RRIF | ISR_LIF);
    assert!(rig.irq.is_high(), "RRIF with RRIE");
    assert_eq!(rig.peek(CPSR), 7, "x 0, y 7");
    rig.poke(ICR, ISR_RRIF | ISR_LIF);
    assert!(!rig.irq.is_high());
    assert_eq!(Device::next_event_tick(&rig.dev), None, "nothing enabled");
}

#[test]
fn a_disabled_controller_holds_the_last_pixel_and_waits_to_reload() {
    let rig = Rig::new(8, 4);
    rig.timings(8, 4);
    // Held "at X = total width - 1, Y = total height - 1".
    assert_eq!(rig.peek(CPSR), (16 << 16) | 9);
    rig.poke(SRCR, SRCR_VBR);
    rig.tick(10_000);
    assert_eq!(rig.peek(SRCR), SRCR_VBR, "no blanking while disabled");
    assert_eq!(rig.dev.frames(), 0);
    assert_eq!(rig.peek(CDSR), 0xf);
}

// ---------------------------------------------------------------------------
// timing
// ---------------------------------------------------------------------------

#[test]
fn the_position_and_display_status_walk_the_programmed_timings() {
    let rig = Rig::new(8, 4);
    rig.timings(8, 4);
    rig.poke(GCR, GCR_LTDCEN);
    rig.tick(1);
    // (0, 0): HSYNC and VSYNC.
    assert_eq!(rig.peek(CPSR), 0);
    assert_eq!(rig.peek(CDSR), 0b1100);
    // (5, 3): the first active pixel of the first active line.
    rig.tick(3 * 17 + 5);
    assert_eq!(rig.peek(CPSR), (5 << 16) | 3);
    assert_eq!(rig.peek(CDSR), 0b0011, "VDES and HDES");
    // (13, 3): past AAW = 12, the front porch.
    rig.tick(8);
    assert_eq!(rig.peek(CPSR), (13 << 16) | 3);
    assert_eq!(rig.peek(CDSR), 0b0001);
    // A frame is 17 × 10 pixel clocks.
    assert_eq!(rig.dev.frame_ticks(), 170);
}

#[test]
fn the_line_interrupt_rises_on_the_first_pixel_clock_of_lipos() {
    let rig = Rig::new(8, 4);
    rig.timings(8, 4);
    rig.poke(LIPCR, 5);
    rig.poke(IER, ISR_LIF);
    rig.poke(GCR, GCR_LTDCEN);
    let first = 1 + 5 * 17;
    assert_eq!(Device::next_event_tick(&rig.dev), Some(first));
    Device::advance_to(&rig.dev, first - 1);
    assert!(!rig.irq.is_high());
    assert_eq!(rig.peek(ISR) & ISR_LIF, 0);
    Device::advance_to(&rig.dev, first);
    assert!(rig.irq.is_high());
    assert_eq!(rig.peek(CPSR), 5, "(0, 5)");
    rig.poke(ICR, ISR_LIF);
    assert!(!rig.irq.is_high());
    // And again one frame later.
    assert_eq!(Device::next_event_tick(&rig.dev), Some(first + 170));
    Device::advance_to(&rig.dev, first + 170);
    assert!(rig.irq.is_high());
    // A LIPOS past TOTALH is never reached.
    rig.poke(ICR, ISR_LIF);
    rig.poke(LIPCR, 10);
    assert_eq!(Device::next_event_tick(&rig.dev), None);
    rig.tick(10_000);
    assert!(!rig.irq.is_high());
}

#[test]
fn frames_are_counted_at_vertical_blanking_however_far_time_jumps() {
    let rig = Rig::new(8, 4);
    rig.timings(8, 4);
    rig.poke(GCR, GCR_LTDCEN);
    // Line 7 of the first frame is 1 + 7 × 17 clocks in.
    rig.tick(7 * 17);
    assert_eq!(rig.dev.frames(), 0);
    rig.tick(1);
    assert_eq!(rig.dev.frames(), 1);
    // A thousand frames in one step, and one more pixel clock.
    rig.tick(170 * 1000 + 1);
    assert_eq!(rig.dev.frames(), 1001);
    assert_eq!(rig.peek(CPSR), (1 << 16) | 7);
    assert_eq!(Panel::generation(&rig.dev), 1001);
}

// ---------------------------------------------------------------------------
// the picture
// ---------------------------------------------------------------------------

/// An 8 × 4 RGB565 gradient: red across, green down, blue fixed.
fn rgb565_gradient(rig: &Rig, fb: u32) {
    for y in 0..4u32 {
        for x in 0..8u32 {
            let px = ((x * 4) << 11) | ((y * 16) << 5) | 0x0a;
            rig.put(fb + (y * 8 + x) * 2, Width::U16, u64::from(px));
        }
    }
}

#[test]
fn a_layer_scans_out_its_frame_buffer_to_a_known_picture() {
    let rig = Rig::new(8, 4);
    rig.timings(8, 4);
    rgb565_gradient(&rig, FB1);
    rig.layer(L1, FB1, PF_RGB565, 8, 4);
    rig.poke(SRCR, SRCR_IMR);
    assert!(
        rig.frame().iter().flatten().all(|p| *p == [0, 0, 0]),
        "black until LTDCEN"
    );
    rig.poke(GCR, GCR_LTDCEN);

    let frame = rig.frame();
    // Bit replication: R = 4x over five bits, G = 16y over six.
    assert_eq!(frame[0][0], [0x00, 0x00, 0x52]);
    assert_eq!(frame[3][7], [widen(28, 5) as u8, widen(48, 6) as u8, 0x52]);
    assert_eq!(frame[1][2], [widen(8, 5) as u8, widen(16, 6) as u8, 0x52]);
    assert_eq!(picture_hash(&frame), 0x133f_92a6_9e7a_8005);
}

#[test]
fn a_larger_glass_shows_black_beyond_the_active_area() {
    let rig = Rig::new(10, 6);
    rig.timings(8, 4);
    rgb565_gradient(&rig, FB1);
    rig.layer(L1, FB1, PF_RGB565, 8, 4);
    rig.poke(BCCR, 0x0011_2233);
    rig.poke(SRCR, SRCR_IMR);
    rig.poke(GCR, GCR_LTDCEN);
    let frame = rig.frame();
    assert_eq!(frame.len(), 6);
    assert_eq!(frame[0][8], [0, 0, 0]);
    assert_eq!(frame[5][0], [0, 0, 0]);
    assert_ne!(frame[3][7], [0, 0, 0]);
}

#[test]
fn the_window_default_colour_and_background_fill_the_rest() {
    let rig = Rig::new(8, 4);
    rig.timings(8, 4);
    rig.poke(BCCR, 0x0010_2030);
    // A 2 × 2 ARGB8888 window at active (3, 1): timing (8, 4)-(9, 5).
    for i in 0..4 {
        rig.put(FB1 + i * 4, Width::U32, 0xff_c0_c0_c0);
    }
    rig.poke(L1 + LWHPCR, (9 << 16) | 8);
    rig.poke(L1 + LWVPCR, (5 << 16) | 4);
    rig.poke(L1 + LPFCR, PF_ARGB8888);
    rig.poke(L1 + LCFBAR, FB1);
    rig.poke(L1 + LCFBLR, (8 << 16) | (8 + 7));
    rig.poke(L1 + LCFBLNR, 2);
    rig.poke(L1 + LCR, LCR_LEN);
    // Opaque default colour, blended with constant alpha: shows outside.
    rig.poke(L1 + LDCCR, 0xff_00_00_ff);
    rig.poke(L1 + LBFCR, (0b100 << 8) | 0b101);
    rig.poke(SRCR, SRCR_IMR);
    rig.poke(GCR, GCR_LTDCEN);
    let frame = rig.frame();
    assert_eq!(frame[1][3], [0xc0, 0xc0, 0xc0], "inside the window");
    assert_eq!(frame[2][4], [0xc0, 0xc0, 0xc0]);
    assert_eq!(frame[0][0], [0, 0, 0xff], "the default colour outside it");
    // Back to the reset factors: the transparent default shows the
    // background.
    rig.poke(L1 + LBFCR, 0x607);
    rig.poke(L1 + LDCCR, 0);
    rig.poke(SRCR, SRCR_IMR);
    assert_eq!(rig.frame()[0][0], [0x10, 0x20, 0x30]);
    // A disabled layer is its default colour everywhere.
    rig.poke(L1 + LCR, 0);
    rig.poke(L1 + LDCCR, 0xff_ff_00_00);
    rig.poke(SRCR, SRCR_IMR);
    assert_eq!(rig.frame()[1][3], [0xff, 0, 0]);
}

#[test]
fn blending_is_the_manual_s_formula_with_its_worked_example() {
    // "The constant alpha programmed in LTDC_LxCACR is 240 (0xF0) ... C:
    // current layer color is 128. Cs: background color is 48 ... = 123."
    let rig = Rig::new(1, 1);
    rig.timings(1, 1);
    rig.poke(BCCR, 0x0030_3030);
    rig.put(FB1, Width::U32, 0xff80_8080);
    rig.layer(L1, FB1, PF_ARGB8888, 1, 1);
    rig.poke(L1 + LCACR, 0xf0);
    rig.poke(L1 + LBFCR, (0b100 << 8) | 0b101);
    rig.poke(SRCR, SRCR_IMR);
    rig.poke(GCR, GCR_LTDCEN);
    assert_eq!(rig.frame()[0][0], [123, 123, 123]);

    // Pixel alpha × constant alpha: alpha 0x80 at CONSTA 0xFF over a black
    // background is half of 0xFE.
    rig.poke(BCCR, 0);
    rig.put(FB1, Width::U32, 0x80fe_fefe);
    rig.poke(L1 + LBFCR, 0x607);
    rig.poke(L1 + LCACR, 0xff);
    rig.poke(SRCR, SRCR_IMR);
    // 0x80 × 0xFF / 0xFF = 0x80; 0x80 × 0xFE / 0xFF = 127.
    assert_eq!(rig.frame()[0][0], [127, 127, 127]);

    // Layer 2 over layer 1: an opaque layer 2 hides it.
    rig.put(FB2, Width::U32, 0xff00_ff00);
    rig.layer(L2, FB2, PF_ARGB8888, 1, 1);
    rig.poke(SRCR, SRCR_IMR);
    assert_eq!(rig.frame()[0][0], [0, 0xff, 0]);
}

#[test]
fn colour_keying_makes_a_matching_pixel_transparent() {
    let rig = Rig::new(2, 1);
    rig.timings(2, 1);
    rig.poke(BCCR, 0x0000_00ff);
    // RGB565 mid-yellow 0x8400 is 0x848200 after replication: the manual's
    // own example.
    rig.put(FB1, Width::U16, 0x8400);
    rig.put(FB1 + 2, Width::U16, 0xffff);
    rig.layer(L1, FB1, PF_RGB565, 2, 1);
    rig.poke(L1 + LCKCR, 0x0084_8200);
    rig.poke(L1 + LCR, LCR_LEN | LCR_COLKEN);
    rig.poke(SRCR, SRCR_IMR);
    rig.poke(GCR, GCR_LTDCEN);
    let row = &rig.frame()[0];
    assert_eq!(row[0], [0, 0, 0xff], "keyed out: the background shows");
    assert_eq!(row[1], [0xff, 0xff, 0xff]);
}

#[test]
fn the_l_formats_go_through_the_clut() {
    let rig = Rig::new(4, 1);
    rig.timings(4, 1);
    // L8 index 7 -> a CLUT colour; without CLUTEN, a grey.
    rig.put(FB1, Width::U32, 0x0000_0007);
    rig.layer(L1, FB1, PF_L8, 4, 1);
    rig.poke(L1 + LCLUTWR, (7 << 24) | 0x0012_3456);
    rig.poke(SRCR, SRCR_IMR);
    rig.poke(GCR, GCR_LTDCEN);
    assert_eq!(rig.frame()[0][0], [7, 7, 7], "CLUTEN clear");
    rig.poke(L1 + LCR, LCR_LEN | LCR_CLUTEN);
    rig.poke(SRCR, SRCR_IMR);
    assert_eq!(rig.frame()[0][0], [0x12, 0x34, 0x56]);

    // AL44: alpha high, L low, and the CLUT address is L replicated.
    rig.put(FB1, Width::U8, 0xf3);
    rig.poke(L1 + LPFCR, PF_AL44);
    rig.poke(L1 + LCLUTWR, (0x33 << 24) | 0x00ab_cdef);
    rig.poke(SRCR, SRCR_IMR);
    assert_eq!(rig.frame()[0][0], [0xab, 0xcd, 0xef]);
}

#[test]
fn every_direct_format_widens_by_bit_replication() {
    assert_eq!(widen(0x1f, 5), 0xff);
    assert_eq!(widen(0x10, 5), 0x84);
    assert_eq!(widen(0x3f, 6), 0xff);
    assert_eq!(widen(0x1, 1), 0xff);
    assert_eq!(widen(0xa, 4), 0xaa);
    assert_eq!(convert(PF_RGB888, &[0x11, 0x22, 0x33], None), 0xff33_2211);
    assert_eq!(convert(PF_ARGB1555, &[0x00, 0x80], None), 0xff00_0000);
    assert_eq!(convert(PF_ARGB4444, &[0x21, 0x43], None), 0x4433_2211);
    assert_eq!(convert(PF_AL88, &[0x40, 0x80], None), 0x8040_4040);
}

// ---------------------------------------------------------------------------
// errors
// ---------------------------------------------------------------------------

#[test]
fn a_line_length_too_short_for_the_window_is_an_underrun() {
    let rig = Rig::new(8, 4);
    rig.timings(8, 4);
    rig.layer(L1, FB1, PF_RGB565, 8, 4);
    // Seven pixels' worth for an eight-pixel window.
    rig.poke(L1 + LCFBLR, (16 << 16) | (14 + 7));
    rig.poke(IER, ISR_FUIF);
    rig.poke(SRCR, SRCR_IMR);
    rig.poke(GCR, GCR_LTDCEN);
    // The first active line, AVBP + 1 = 3.
    let at = 1 + 3 * 17;
    assert_eq!(Device::next_event_tick(&rig.dev), Some(at));
    Device::advance_to(&rig.dev, at);
    assert_eq!(rig.peek(ISR) & !ISR_LIF, ISR_FUIF);
    assert!(rig.err.is_high());
    assert!(!rig.irq.is_high(), "an error is on the error line");
}

#[test]
fn a_frame_buffer_the_bus_refuses_is_a_transfer_error() {
    let rig = Rig::new(8, 4);
    rig.timings(8, 4);
    rig.layer(L1, 0x6000_0000, PF_RGB565, 8, 4);
    rig.poke(IER, ISR_TERRIF);
    rig.poke(SRCR, SRCR_IMR);
    rig.poke(GCR, GCR_LTDCEN);
    rig.tick(1 + 3 * 17);
    assert_eq!(rig.peek(ISR) & !ISR_LIF, ISR_TERRIF);
    assert!(rig.err.is_high());
    rig.poke(ICR, ISR_TERRIF);
    assert!(!rig.err.is_high());
    // A layer over memory that answers raises nothing.
    rig.poke(L1 + LCFBAR, FB1);
    rig.poke(SRCR, SRCR_IMR);
    rig.tick(170);
    assert_eq!(rig.peek(ISR) & !ISR_LIF, 0);
}

// ---------------------------------------------------------------------------
// debug, snapshot, reset, gate, class
// ---------------------------------------------------------------------------

#[test]
fn a_debug_read_changes_nothing_and_a_debug_write_is_refused() {
    let rig = Rig::new(8, 4);
    rig.timings(8, 4);
    rig.poke(LIPCR, 2);
    rig.poke(GCR, GCR_LTDCEN);
    rig.tick(100);
    let before = snapshot(&rig.dev);
    for offset in (0..0x150).step_by(4) {
        rig.peek_debug(offset);
    }
    let _ = rig.frame();
    assert_eq!(hash(&snapshot(&rig.dev)), hash(&before));
    assert_eq!(
        rig.regs.write(GCR, &0u32.to_le_bytes(), MemAttrs::DEBUG),
        Err(BusError::BadAccess)
    );
    assert_eq!(rig.peek(GCR) & GCR_LTDCEN, GCR_LTDCEN);
}

#[test]
fn a_snapshot_round_trips_to_the_same_state_hash() {
    let rig = Rig::new(8, 4);
    rig.timings(8, 4);
    rgb565_gradient(&rig, FB1);
    rig.layer(L1, FB1, PF_L8, 8, 4);
    rig.poke(L1 + LCLUTWR, (3 << 24) | 0x0001_0203);
    rig.poke(SRCR, SRCR_IMR);
    rig.poke(L2 + LCFBAR, FB2); // a shadow still waiting
    rig.poke(SRCR, SRCR_VBR);
    rig.poke(IER, 0xf);
    rig.poke(GCR, GCR_LTDCEN);
    rig.tick(42);
    let bytes = snapshot(&rig.dev);

    let restored = Rig::new(8, 4);
    restore(&restored.dev, &bytes);
    assert_eq!(
        hash(&snapshot(&restored.dev)),
        hash(&bytes),
        "the state hash"
    );
    assert_eq!(restored.peek(CPSR), rig.peek(CPSR));
    assert_eq!(restored.peek(SRCR), SRCR_VBR);
    assert_eq!(
        Device::next_event_tick(&restored.dev),
        Device::next_event_tick(&rig.dev)
    );
    // And they go on the same way.
    rig.tick(500);
    restored.tick(500);
    assert_eq!(hash(&snapshot(&rig.dev)), hash(&snapshot(&restored.dev)));
}

#[test]
fn a_reset_puts_everything_back_but_time() {
    let rig = Rig::new(8, 4);
    rig.timings(8, 4);
    rig.poke(GCR, GCR_LTDCEN);
    rig.tick(1000);
    Device::reset(&rig.dev, ResetKind::Warm);
    assert_eq!(rig.peek(GCR), 0x2220);
    assert_eq!(rig.peek(TWCR), 0);
    assert_eq!(rig.dev.frames(), 0);
    assert_eq!(Device::current_tick(&rig.dev), 1000);
}

#[test]
fn a_gated_block_reads_zero_and_its_generator_stands_still() {
    let rig = Rig::new(8, 4);
    let pin = Device::sink(&rig.dev, gate::ENABLE_PIN, &[WireId::new(9)]).expect("enable");
    pin.sink.set_level(WireId::new(9), 0, Level::High);
    rig.timings(8, 4);
    rig.layer(L1, FB1, PF_RGB565, 8, 4);
    rig.poke(SRCR, SRCR_IMR);
    rig.poke(LIPCR, 5);
    rig.poke(IER, ISR_LIF);
    rig.poke(GCR, GCR_LTDCEN);
    rig.tick(6);
    let cpsr = rig.peek(CPSR);
    pin.sink.set_level(WireId::new(9), 0, Level::Low);
    assert_eq!(rig.peek(GCR), 0, "LTDCEN clear in the RCC: reads zero");
    assert_eq!(Device::next_event_tick(&rig.dev), None);
    assert!(rig.frame().iter().flatten().all(|p| *p == [0, 0, 0]));
    rig.tick(1000);
    pin.sink.set_level(WireId::new(9), 0, Level::High);
    assert_eq!(rig.peek(CPSR), cpsr, "no clock, no pixels");
    assert_eq!(rig.dev.frames(), 0);
}

#[test]
fn the_class_is_registrable_and_agrees_with_its_schema() {
    let mut reg = Registry::new();
    register(&mut reg).unwrap();
    assert!(register(&mut reg).is_err());
    let device = reg.create(CLASS_NAME, &Props::new()).unwrap();
    assert_eq!(device.class().name, CLASS_NAME);
    let panel = Ltdc::new(
        &Props::new()
            .with("width", Value::from(480u64))
            .with("height", Value::from(800u64)),
    )
    .unwrap();
    assert_eq!(Panel::geometry(&panel), (480, 800));
    assert_eq!(
        Panel::geometry(&Ltdc::new(&Props::new()).unwrap()),
        (480, 272)
    );
    assert!(Ltdc::new(&Props::new().with("width", Value::from(0u64))).is_err());
    assert!(Ltdc::new(&Props::new().with("depth", Value::from(1u64))).is_err());

    let schema = schema();
    assert_eq!(
        schema.port_named(IRQ_PIN).map(|p| p.dir),
        Some(PortDir::Out)
    );
    assert_eq!(
        schema.port_named(ERR_PIN).map(|p| p.dir),
        Some(PortDir::Out)
    );
    assert!(schema.port_named(gate::ENABLE_PIN).is_some());
    assert!(schema.port_named(gate::RESET_PIN).is_some());
    let dev = Ltdc::with_glass(8, 4);
    assert!(Device::is_lazy(&dev));
    assert_eq!(Device::region(&dev, "").map(|r| r.len()), Some(WINDOW));
    let built = (LTDC_PANEL.construct)(&Props::new()).unwrap();
    assert_eq!(built.panel.geometry(), (480, 272));
}

#[cfg(feature = "bus-dsi")]
#[test]
fn the_pixel_source_is_the_active_area_whatever_the_glass() {
    use crate::bus::dsi::SourcePort;
    use crate::core::device::{Export, ExportId};
    // A glass narrower than the active area: the panel seam crops, the DSI
    // output does not.
    let rig = Rig::new(2, 2);
    let Some(Export::Opaque(handle)) = Device::export(&rig.dev, ExportId::PIXEL_SOURCE) else {
        panic!("an LTDC publishes its output");
    };
    let source = Arc::clone(&handle.downcast::<SourcePort>().unwrap().0);
    assert_eq!(source.active_size(), (0, 0), "not running");
    rig.timings(8, 4);
    rgb565_gradient(&rig, FB1);
    rig.layer(L1, FB1, PF_RGB565, 8, 4);
    rig.poke(SRCR, SRCR_IMR);
    rig.poke(GCR, GCR_LTDCEN);
    assert_eq!(source.active_size(), (8, 4));
    let mut line = vec![[0u8; 3]; 8];
    source.read_line(3, &mut line);
    let mut glass = vec![[0u8; 3]; 8];
    Panel::read_row(&rig.dev, 1, &mut glass);
    assert_eq!(glass[2..], [[0; 3]; 6], "the glass is two wide");
    let mut wide = vec![[0u8; 3]; 8];
    compose(&rig.dev.shared, 8, 4, 3, &mut wide);
    assert_eq!(line, wide);
    assert_ne!(line[7], [0; 3], "the last column is there");
}

/// [`State::frames_within`] — what a host reads when the controller was
/// passed by (`Shared::frames_now`) — is what walking there counts, from
/// every phase of the frame, for spans short of a line to many frames.
#[test]
fn counting_frames_forward_is_walking_there() {
    let mut st = State::reset(0);
    st.sscr = (1 << 16) | 1;
    st.bpcr = (3 << 16) | 3;
    st.awcr = (13 << 16) | 9;
    st.twcr = (16 << 16) | 11;
    let frame = st.timing().frame_ticks();
    // Enabled: held at the last pixel, so the next clock starts line 0.
    st.gcr = GCR_LTDCEN;
    st.x = 16;
    st.y = 11;
    for _ in 0..(2 * frame) {
        for elapsed in (0..3 * frame).chain([10 * frame - 1, 10 * frame, 10 * frame + 5]) {
            let mut walked = st.clone();
            walked.run(elapsed);
            assert_eq!(
                walked.frames - st.frames,
                st.frames_within(elapsed),
                "{elapsed} clocks from ({}, {})",
                st.x,
                st.y
            );
        }
        st.run(1);
    }
    assert!(st.frames >= 2);
}
