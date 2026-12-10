//! `st.rcc`, register by register.
//!
//! The device is lazily advanced, so nothing here has a scheduler: a test
//! drives [`Device::advance_to`] itself, which is exactly what the scheduler
//! would do when a guest access syncs the device. That keeps the tests
//! deterministic and independent of the machine layer.

use super::*;

use crate::core::props::Value;
use crate::core::registry::Registry;
use crate::core::space::MemAttrs;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::{Wire, WireIdAllocator};

// -- F4 register offsets, as a test writes them ------------------------------

const CR: u64 = 0x00;
const PLLCFGR: u64 = 0x04;
const CFGR: u64 = 0x08;
const AHB1RSTR: u64 = 0x10;
const APB1ENR: u64 = 0x40;
const CIR: u64 = 0x0c;
const BDCR: u64 = 0x70;
const CSR: u64 = 0x74;

const CR_HSION: u32 = 1 << 0;
const CR_HSIRDY: u32 = 1 << 1;
const CR_HSEON: u32 = 1 << 16;
const CR_HSERDY: u32 = 1 << 17;
const CR_PLLON: u32 = 1 << 24;
const CR_PLLRDY: u32 = 1 << 25;

/// How many ticks the tests give an oscillator.
const DELAY: u64 = 16;

fn f4() -> Rcc {
    Rcc::with_config(Variant::F4, Frequencies::default(), DELAY)
}

fn l4() -> Rcc {
    Rcc::with_config(Variant::L4, Frequencies::default(), DELAY)
}

fn peek(rcc: &Rcc, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    rcc.regs
        .read(offset, &mut buf, MemAttrs::DEFAULT)
        .expect("a word read");
    u32::from_le_bytes(buf)
}

fn peek_debug(rcc: &Rcc, offset: u64) -> u32 {
    let mut buf = [0u8; 4];
    rcc.regs
        .read(offset, &mut buf, MemAttrs::DEBUG)
        .expect("a debug word read");
    u32::from_le_bytes(buf)
}

fn poke(rcc: &Rcc, offset: u64, value: u32) {
    rcc.regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write");
}

/// Run the device forward `ticks` ticks, as a scheduler catch-up would.
fn tick(rcc: &Rcc, ticks: u64) {
    let now = Device::current_tick(rcc);
    Device::advance_to(rcc, now + ticks);
}

/// A wire with one source, so a pin has something to drive.
fn probe() -> (Arc<Wire>, WireSource, Arc<LevelProbe>) {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let sink = Arc::new(LevelProbe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&sink) as Arc<dyn WireSink>, 0)
        .build_shared();
    (Arc::clone(&wire), WireSource::new(wire, id), sink)
}

/// Somewhere for a driven level to land.
#[derive(Debug, Default)]
struct LevelProbe {
    high: AtomicU32,
}

impl LevelProbe {
    fn is_high(&self) -> bool {
        self.high.load(Ordering::Relaxed) != 0
    }
}

impl WireSink for LevelProbe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.high
            .store(u32::from(level.is_high()), Ordering::Relaxed);
    }
}

// ---------------------------------------------------------------------------
// The clock interrupt
// ---------------------------------------------------------------------------

#[test]
fn a_ready_bit_raises_the_interrupt_only_when_its_enable_is_set() {
    // RM0090 §7.3.5: "Set by hardware when the HSE clock becomes stable and
    // HSERDYIE is set." The enable is part of the setting condition, not a
    // mask over an already-set flag.
    let rcc = f4();
    let (_wire, source, probe) = probe();
    Device::connect(&rcc, IRQ_PIN, source).expect("an RCC drives `irq`");
    assert!(!probe.is_high(), "nothing has happened yet");

    poke(&rcc, CR, CR_HSION | CR_HSEON);
    tick(&rcc, DELAY);
    assert_eq!(peek(&rcc, CR) & CR_HSERDY, CR_HSERDY, "the crystal arrived");
    assert_eq!(peek(&rcc, CIR), 0, "and nobody asked to be told");
    assert!(!probe.is_high());

    // HSERDYIE is bit 3 + 8; arm it and start the PLL instead.
    poke(&rcc, CIR, 1 << (4 + 8));
    poke(&rcc, CR, CR_HSION | CR_HSEON | CR_PLLON);
    tick(&rcc, DELAY);
    assert_eq!(peek(&rcc, CR) & CR_PLLRDY, CR_PLLRDY);
    assert_eq!(peek(&rcc, CIR) & 0xff, 1 << 4, "PLLRDYF, and only it");
    assert!(probe.is_high(), "and the line is up");
}

#[test]
fn a_cir_flag_is_cleared_by_the_bit_sixteen_places_above_it() {
    let rcc = f4();
    let (_wire, source, probe) = probe();
    Device::connect(&rcc, IRQ_PIN, source).expect("`irq`");
    poke(&rcc, CIR, 1 << (4 + 8));
    poke(&rcc, CR, CR_HSION | CR_PLLON);
    tick(&rcc, DELAY);
    assert!(probe.is_high());

    // A write of one to PLLRDYC (bit 20) clears PLLRDYF (bit 4); the flags
    // themselves are read-only, so writing one there does nothing at all.
    poke(&rcc, CIR, (1 << (4 + 8)) | (1 << 4));
    assert_eq!(
        peek(&rcc, CIR) & 0xff,
        1 << 4,
        "a flag is not guest-writable"
    );
    assert!(probe.is_high());

    poke(&rcc, CIR, (1 << (4 + 8)) | (1 << (4 + 16)));
    assert_eq!(peek(&rcc, CIR) & 0xff, 0, "cleared");
    assert_eq!(
        peek(&rcc, CIR),
        1 << (4 + 8),
        "and the clear bit reads zero"
    );
    assert!(!probe.is_high(), "so the line goes down");
}

#[test]
fn the_l4_splits_the_same_logic_into_three_registers() {
    // RM0351 §6.4.5–§6.4.7: `CIER` at 0x18, `CIFR` at 0x1c (read-only) and
    // `CICR` at 0x20 (write one to clear, reads zero). The bit positions are
    // the L4's own — `MSIRDYF` is bit 2 and `PLLRDYF` is bit 5, not the F4's 4.
    const CIER: u64 = 0x18;
    const CIFR: u64 = 0x1c;
    const CICR: u64 = 0x20;
    let rcc = l4();
    let (_wire, source, probe) = probe();
    Device::connect(&rcc, IRQ_PIN, source).expect("`irq`");

    poke(&rcc, CIER, 1 << 5);
    poke(&rcc, CR, (1 << 0) | (1 << 24));
    tick(&rcc, DELAY);
    assert_eq!(peek(&rcc, CIFR), 1 << 5, "PLLRDYF");
    assert!(probe.is_high());

    poke(&rcc, CIFR, 0);
    assert_eq!(peek(&rcc, CIFR), 1 << 5, "`CIFR` is read-only");
    poke(&rcc, CICR, 1 << 5);
    assert_eq!(peek(&rcc, CIFR), 0);
    assert_eq!(peek(&rcc, CICR), 0, "`CICR` holds nothing of its own");
    assert!(!probe.is_high());
}

// ---------------------------------------------------------------------------
// Ready bits
// ---------------------------------------------------------------------------

#[test]
fn hserdy_follows_hseon_after_the_startup_delay() {
    let rcc = f4();
    // Out of reset the part runs from the HSI and says so.
    assert_eq!(
        peek(&rcc, CR) & (CR_HSION | CR_HSIRDY),
        CR_HSION | CR_HSIRDY
    );
    assert_eq!(peek(&rcc, CR) & CR_HSERDY, 0);

    poke(&rcc, CR, peek(&rcc, CR) | CR_HSEON);
    assert_eq!(
        peek(&rcc, CR) & CR_HSERDY,
        0,
        "a crystal is not ready on the very next read"
    );
    tick(&rcc, DELAY - 1);
    assert_eq!(peek(&rcc, CR) & CR_HSERDY, 0, "nor one tick early");
    tick(&rcc, 1);
    assert_eq!(peek(&rcc, CR) & CR_HSERDY, CR_HSERDY, "and ready on time");

    // "Cleared by hardware when the oscillator is switched off."
    poke(&rcc, CR, peek(&rcc, CR) & !CR_HSEON);
    assert_eq!(peek(&rcc, CR) & CR_HSERDY, 0);
}

#[test]
fn a_ready_bit_cannot_be_set_by_the_guest() {
    let rcc = f4();
    poke(&rcc, CR, !CR_HSEON);
    assert_eq!(
        peek(&rcc, CR) & CR_HSERDY,
        0,
        "HSERDY is the hardware's answer, not storage"
    );
    // The writable bits did land.
    assert_eq!(peek(&rcc, CR) & (1 << 19), 1 << 19, "CSSON is writable");
}

#[test]
fn the_l4_hsi_ready_bit_is_two_places_above_its_enable() {
    // RM0351 §6.4.1: HSION is bit 8 and HSIRDY is bit 10, because bit 9 is
    // HSIKERON. Getting this wrong makes every L4 startup hang.
    let rcc = l4();
    poke(&rcc, CR, peek(&rcc, CR) | (1 << 8));
    tick(&rcc, DELAY);
    assert_eq!(peek(&rcc, CR) & (1 << 10), 1 << 10);
    assert_eq!(peek(&rcc, CR) & (1 << 9), 0, "HSIKERON was not asked for");
}

// ---------------------------------------------------------------------------
// The switch
// ---------------------------------------------------------------------------

#[test]
fn sws_does_not_switch_to_a_pll_that_is_not_ready() {
    let rcc = f4();
    // SW = 10 is the PLL on an F4, and the PLL has not been started.
    poke(&rcc, CFGR, 0b10);
    tick(&rcc, 8);
    assert_eq!(
        peek(&rcc, CFGR) & 0b11,
        0,
        "the write is ignored, as on hardware"
    );
    assert_eq!(peek(&rcc, CFGR) & 0b1100, 0, "so SWS never moves");

    // Start it, and the same write is now accepted.
    poke(&rcc, CR, peek(&rcc, CR) | CR_PLLON);
    tick(&rcc, DELAY);
    assert_eq!(peek(&rcc, CR) & CR_PLLRDY, CR_PLLRDY);
    poke(&rcc, CFGR, 0b10);
    assert_eq!(peek(&rcc, CFGR) & 0b11, 0b10, "SW took");
    assert_eq!(peek(&rcc, CFGR) & 0b1100, 0, "SWS is one tick behind");
    tick(&rcc, 1);
    assert_eq!(peek(&rcc, CFGR) & 0b1100, 0b10 << 2, "and then it agrees");
}

#[test]
fn the_vendor_clock_config_sequence_terminates() {
    // The `SystemInit`/`SystemClock_Config` shape, as a bounded loop: every
    // spin below is the one a RAM window makes infinite.
    let rcc = f4();
    let mut budget = 10_000;
    let mut spin = |f: &mut dyn FnMut() -> bool| {
        while !f() {
            tick(&rcc, 1);
            budget -= 1;
            assert!(budget > 0, "the spin did not terminate");
        }
    };

    poke(&rcc, CR, peek(&rcc, CR) | CR_HSEON);
    spin(&mut || peek(&rcc, CR) & CR_HSERDY != 0);

    // HSE 8 MHz, M = 8, N = 336, P = /2, Q = 7 — the Discovery board's 168 MHz
    // (RM0090 §7.3.2, and the numbers `machines/stm32f407.machine` writes).
    poke(&rcc, PLLCFGR, (1 << 22) | (7 << 24) | (336 << 6) | 8);
    poke(&rcc, CR, peek(&rcc, CR) | CR_PLLON);
    spin(&mut || peek(&rcc, CR) & CR_PLLRDY != 0);

    // HPRE = /1, PPRE1 = /4, PPRE2 = /2, SW = PLL.
    poke(&rcc, CFGR, (5 << 10) | (4 << 13) | 0b10);
    spin(&mut || peek(&rcc, CFGR) & 0b1100 == 0b10 << 2);

    let clocks = rcc.clocks();
    assert_eq!(
        clocks.rate(ClockOutput::SYSCLK),
        Rational::integer(168_000_000),
        "8 MHz / 8 * 336 / 2"
    );
    assert_eq!(
        clocks.rate(ClockOutput::HCLK),
        Rational::integer(168_000_000)
    );
    assert_eq!(
        clocks.rate(ClockOutput::PCLK1),
        Rational::integer(42_000_000)
    );
    assert_eq!(
        clocks.rate(ClockOutput::PCLK2),
        Rational::integer(84_000_000)
    );
    // "If APBx prescaler is 1, timer clock = PCLKx, else 2 × PCLKx."
    assert_eq!(
        clocks.rate(ClockOutput::TIMCLK1),
        Rational::integer(84_000_000)
    );
    // VCO / Q = 336 MHz / 7 = 48 MHz, which is what the USB core wants.
    assert_eq!(
        clocks.rate(ClockOutput::PLL48),
        Rational::integer(48_000_000)
    );
}

fn f2() -> Rcc {
    Rcc::with_config(Variant::F2, Frequencies::default(), DELAY)
}

#[test]
fn an_f2_resets_without_the_f4s_ccm_clock_and_with_its_plli2s() {
    let rcc = f2();
    // RM0033 §5.3.10: `AHB1ENR` "Reset value: 0x0000 0000" — no CCM data
    // RAM, so no `CCMDATARAMEN` (bit 20) set, where an F4 has `0x0010_0000`.
    assert_eq!(peek(&rcc, 0x30), 0);
    assert_eq!(peek(&f4(), 0x30), 0x0010_0000);
    // §5.3.1, §5.3.2, §5.3.21 and §5.3.23.
    assert_eq!(peek(&rcc, CR), 0x0000_0083);
    assert_eq!(peek(&rcc, PLLCFGR), 0x2400_3010);
    assert_eq!(peek(&rcc, CSR), 0x0e00_0000);
    assert_eq!(peek(&rcc, 0x84), 0x2000_3000, "PLLI2SCFGR");
    // The block stops after `PLLI2SCFGR`: there is no `DCKCFGR`.
    assert_eq!(Variant::F2.register_bytes(), 0x88);
}

#[test]
fn an_f2_has_no_pllsai_to_come_ready() {
    // RM0033 §5.3.1: `CR` bits 31:28 are reserved, so the F42x's `PLLSAION`
    // (28) produces no `PLLSAIRDY` (29). `PLLI2S` (26/27) is there.
    let rcc = f2();
    poke(&rcc, CR, peek(&rcc, CR) | 1 << 28 | 1 << 26);
    tick(&rcc, DELAY);
    assert_eq!(peek(&rcc, CR) & 1 << 29, 0, "no PLLSAIRDY");
    assert_ne!(peek(&rcc, CR) & 1 << 27, 0, "PLLI2SRDY");
}

#[test]
fn an_f2_runs_the_pll_up_to_its_120_mhz() {
    // The configuration the F2's ceilings are built around — RM0033 §5.2:
    // "The maximum frequency of the AHB domain is 120 MHz. The maximum
    // allowed frequency of the high-speed APB2 domain is 60 MHz. The maximum
    // allowed frequency of the low-speed APB1 domain is 30 MHz" — from
    // HSE 8 MHz, M = 8, N = 240, P = /2, Q = 5, with
    // HPRE = /1, PPRE1 = /4, PPRE2 = /2. The PLL arithmetic is the F4's.
    let rcc = f2();
    poke(&rcc, CR, peek(&rcc, CR) | CR_HSEON);
    tick(&rcc, DELAY);
    poke(&rcc, PLLCFGR, (1 << 22) | (5 << 24) | (240 << 6) | 8);
    poke(&rcc, CR, peek(&rcc, CR) | CR_PLLON);
    tick(&rcc, DELAY);
    poke(&rcc, CFGR, (5 << 10) | (4 << 13) | 0b10);
    tick(&rcc, 1);
    assert_eq!(peek(&rcc, CFGR) & 0b1100, 0b10 << 2, "SWS = PLL");

    let clocks = rcc.clocks();
    for (out, hz) in [
        (ClockOutput::SYSCLK, 120_000_000),
        (ClockOutput::HCLK, 120_000_000),
        (ClockOutput::PCLK1, 30_000_000),
        (ClockOutput::PCLK2, 60_000_000),
        (ClockOutput::TIMCLK1, 60_000_000),
        (ClockOutput::TIMCLK2, 120_000_000),
        // 240 MHz / 5: the 48 MHz the OTG FS and SDIO want.
        (ClockOutput::PLL48, 48_000_000),
    ] {
        assert_eq!(clocks.rate(out), Rational::integer(hz), "{out:?}");
    }
}

#[test]
fn an_f2_snapshot_round_trips_to_identical_state() {
    let saved = f2();
    saved.set_dbp(true);
    poke(&saved, CR, peek(&saved, CR) | CR_HSEON);
    tick(&saved, DELAY);
    poke(&saved, PLLCFGR, (1 << 22) | (5 << 24) | (240 << 6) | 8);
    poke(&saved, CR, peek(&saved, CR) | CR_PLLON);
    tick(&saved, DELAY);
    poke(&saved, CFGR, (5 << 10) | (4 << 13) | 0b10);
    poke(&saved, 0x34, 1 << 7); // AHB2ENR.OTGFSEN

    let mut shape = MachineShape::new();
    shape.add_device("rcc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("rcc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = f2();
    restored.set_dbp(true);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("rcc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    let words = Variant::F2.register_bytes() / 4;
    let before: Vec<u32> = (0..words).map(|i| peek_debug(&saved, i * 4)).collect();
    let after: Vec<u32> = (0..words).map(|i| peek_debug(&restored, i * 4)).collect();
    assert_eq!(before, after, "every register came across");
    tick(&restored, DELAY);
    assert_eq!(
        restored.clocks().rate(ClockOutput::SYSCLK),
        Rational::integer(120_000_000)
    );
}

#[test]
fn the_l4_pll_output_frequency_is_what_the_registers_say() {
    // MSI at 4 MHz, M = 1, N = 40, R = /2 → 80 MHz, which is the L4's maximum
    // and the configuration every L4 example uses (RM0351 §6.4.4).
    let rcc = l4();
    let clocks = rcc.clocks();
    assert_eq!(
        clocks.rate(ClockOutput::SYSCLK),
        Rational::integer(4_000_000),
        "an L4 boots on a 4 MHz MSI"
    );

    // PLLSRC = MSI, PLLM = 0 (÷1), PLLN = 40, PLLR = 00 (÷2), PLLREN.
    poke(&rcc, 0x0c, (1 << 24) | (40 << 8) | 1);
    poke(&rcc, CR, peek(&rcc, CR) | CR_PLLON);
    tick(&rcc, DELAY);
    // SW = 11 is the PLL on an L4.
    poke(&rcc, CFGR, 0b11);
    tick(&rcc, 1);
    assert_eq!(peek(&rcc, CFGR) & 0b1100, 0b11 << 2);
    assert_eq!(
        clocks.rate(ClockOutput::SYSCLK),
        Rational::integer(80_000_000)
    );
}

#[test]
fn a_prescaler_change_moves_the_wire_without_touching_the_source() {
    let rcc = f4();
    let clocks = rcc.clocks();
    let before = clocks.generation();
    // HPRE = /4 (field 9) on the HSI the part boots from.
    poke(&rcc, CFGR, 9 << 4);
    assert_eq!(
        clocks.rate(ClockOutput::SYSCLK),
        Rational::integer(16_000_000),
        "the source did not move"
    );
    assert_eq!(clocks.rate(ClockOutput::HCLK), Rational::integer(4_000_000));
    assert!(clocks.generation() > before, "and a consumer can notice");
}

// ---------------------------------------------------------------------------
// The gate wires
// ---------------------------------------------------------------------------

#[test]
fn a_peripheral_enable_bit_is_a_wire() {
    let rcc = f4();
    let (_wire, source, probe) = probe();
    // `APB1ENR` bit 17 is USART2EN (RM0090 §7.3.13).
    Device::connect(&rcc, "apb1en17", source).expect("apb1en17");
    assert!(!probe.is_high(), "gated out of reset");

    poke(&rcc, APB1ENR, 1 << 17);
    assert!(probe.is_high(), "the peripheral has its clock");
    assert_eq!(rcc.gate("apb1en", 17), Some(true));

    poke(&rcc, APB1ENR, 0);
    assert!(!probe.is_high());
    assert_eq!(rcc.gate("apb1en", 17), Some(false));
}

#[test]
fn a_peripheral_reset_bit_is_a_separate_wire() {
    let rcc = f4();
    let (_wire, source, probe) = probe();
    // `AHB1RSTR` bit 0 is GPIOARST.
    Device::connect(&rcc, "ahb1rst0", source).expect("ahb1rst0");
    poke(&rcc, AHB1RSTR, 1);
    assert!(probe.is_high(), "the reset line is pulled");
    poke(&rcc, AHB1RSTR, 0);
    assert!(!probe.is_high(), "and released");
}

#[test]
fn a_bank_this_variant_does_not_have_is_refused() {
    let rcc = f4();
    let (_w, source, _p) = probe();
    // `apb1enb` is the L4's `APB1ENR2`; an F4 has one APB1 enable word.
    assert!(Device::connect(&rcc, "apb1enb0", source).is_err());
    let (_w, source, _p) = probe();
    assert!(Device::connect(&rcc, "apb1en32", source).is_err());
    let (_w, source, _p) = probe();
    assert!(Device::connect(&rcc, "nonsense", source).is_err());

    let rcc = l4();
    let (_w, source, probe) = probe();
    Device::connect(&rcc, "apb1enb0", source).expect("the L4 has APB1ENR2");
    // `APB1ENR2` is at +0x5c on an L4.
    poke(&rcc, 0x5c, 1);
    assert!(probe.is_high());
}

#[test]
fn the_bank_pin_names_cannot_collide() {
    // `apb1en21` is `APB1ENR` bit 21 and nothing else. Were the L4's second
    // word called `apb1en2`, this spelling would be two pins.
    let layout = Variant::L4.layout();
    assert_eq!(
        parse_bank_pin(layout, "apb1en21"),
        bank_key(layout, "apb1en", 21)
    );
    assert_eq!(
        parse_bank_pin(layout, "apb1enb1"),
        bank_key(layout, "apb1enb", 1)
    );
    assert_ne!(
        parse_bank_pin(layout, "apb1en21"),
        parse_bank_pin(layout, "apb1enb1")
    );
}

// ---------------------------------------------------------------------------
// The backup domain
// ---------------------------------------------------------------------------

#[test]
fn a_crystal_the_board_does_not_fit_never_comes_ready() {
    // `lse = 0`, `hse = 0`: nothing on the pins, so LSEON and HSEON start
    // nothing, and the internal oscillators are unaffected.
    let freq = Frequencies {
        hse: 0,
        lse: 0,
        ..Frequencies::default()
    };
    let rcc = Rcc::with_config(Variant::F4, freq, DELAY);
    rcc.set_dbp(true);
    poke(&rcc, BDCR, 1);
    poke(&rcc, CR, peek(&rcc, CR) | (1 << 16));
    tick(&rcc, 100 * DELAY);
    assert_eq!(peek(&rcc, BDCR) & 0b10, 0, "no LSERDY");
    assert_eq!(peek(&rcc, CR) & (1 << 17), 0, "no HSERDY");
    assert_ne!(peek(&rcc, CR) & (1 << 1), 0, "HSIRDY as ever");
}

#[test]
fn bdcr_is_read_only_until_pwr_dbp_is_set() {
    let rcc = f4();
    rcc.set_dbp(false);
    // RTCSEL = LSE, RTCEN, LSEON.
    poke(&rcc, BDCR, (1 << 15) | (1 << 8) | 1);
    assert_eq!(peek(&rcc, BDCR), 0, "every bit of the write was dropped");

    rcc.set_dbp(true);
    poke(&rcc, BDCR, (1 << 15) | (1 << 8) | 1);
    assert_eq!(
        peek(&rcc, BDCR) & ((1 << 15) | (1 << 8) | 1),
        (1 << 15) | (1 << 8) | 1
    );
    tick(&rcc, DELAY);
    assert_eq!(peek(&rcc, BDCR) & 0b10, 0b10, "LSERDY came up");
    assert_eq!(
        rcc.clocks().rate(ClockOutput::RTCCLK),
        Rational::integer(32_768),
        "and the RTC has its clock"
    );
}

#[test]
fn an_unwired_dbp_leaves_the_backup_domain_open() {
    // A board with no `st.pwr` has nothing modelling the protection. A domain
    // that could never be opened would be a board bug wearing a device bug's
    // clothes, so it is open and the module documentation says so.
    let rcc = f4();
    poke(&rcc, BDCR, 1);
    assert_eq!(peek(&rcc, BDCR) & 1, 1);
}

#[test]
fn bdrst_clears_the_backup_domain() {
    let rcc = f4();
    rcc.set_dbp(true);
    poke(&rcc, BDCR, (1 << 15) | (1 << 8) | 1);
    tick(&rcc, DELAY);
    assert_ne!(peek(&rcc, BDCR) & 0b10, 0);

    let (_w, source, probe) = probe();
    Device::connect(&rcc, RTCEN_PIN, source).expect("rtcen");
    assert!(probe.is_high(), "RTCEN is a wire the RTC can watch");

    poke(&rcc, BDCR, 1 << 16);
    assert_eq!(peek(&rcc, BDCR), 1 << 16, "nothing else survives BDRST");
    assert!(!probe.is_high());
    assert_eq!(rcc.clocks().rate(ClockOutput::RTCCLK), Rational::integer(0));
}

#[test]
fn rtcsel_is_write_once_until_a_backup_domain_reset() {
    // RM0351 §6.4.29: "Once the RTC clock source has been selected, it cannot
    // be changed anymore unless the Backup domain is reset". The rest of the
    // register stays writable.
    const L4_BDCR: u64 = 0x90;
    let rcc = l4();
    poke(&rcc, L4_BDCR, (1 << 15) | (0b01 << 8) | 1);
    tick(&rcc, DELAY);
    assert_eq!(
        rcc.clocks().rate(ClockOutput::RTCCLK),
        Rational::integer(32_768)
    );

    poke(&rcc, L4_BDCR, (1 << 15) | (0b11 << 8) | 1);
    assert_eq!((peek(&rcc, L4_BDCR) >> 8) & 0b11, 0b01, "still the LSE");
    poke(&rcc, L4_BDCR, (1 << 15) | 1);
    assert_eq!(
        (peek(&rcc, L4_BDCR) >> 8) & 0b11,
        0b01,
        "a store of zero does not deselect it either"
    );
    assert_eq!(
        rcc.clocks().rate(ClockOutput::RTCCLK),
        Rational::integer(32_768)
    );
    poke(&rcc, L4_BDCR, 1);
    assert_eq!(peek(&rcc, L4_BDCR) & (1 << 15), 0, "RTCEN is not latched");
    assert_eq!(rcc.clocks().rate(ClockOutput::RTCCLK), Rational::integer(0));

    // BDRST frees it, and the next selection sticks in its turn.
    poke(&rcc, L4_BDCR, 1 << 16);
    poke(&rcc, L4_BDCR, 0);
    assert_eq!(peek(&rcc, L4_BDCR) & (0b11 << 8), 0);
    poke(&rcc, L4_BDCR, 0b10 << 8);
    poke(&rcc, L4_BDCR, 0b01 << 8);
    assert_eq!((peek(&rcc, L4_BDCR) >> 8) & 0b11, 0b10);
}

#[test]
fn rtcen_is_high_only_while_the_selected_rtc_clock_runs() {
    // RM0351 §6.4.29: RTCSEL picks the source, RTCEN lets it through. With
    // the source not running there is no RTCCLK however RTCEN stands, and the
    // pin an RTC stops on says so.
    const L4_BDCR: u64 = 0x90;
    const L4_CSR: u64 = 0x94;
    let rcc = l4();
    let (_w, source, probe) = probe();
    Device::connect(&rcc, RTCEN_PIN, source).expect("rtcen");
    assert!(!probe.is_high(), "out of reset: no clock selected");

    poke(&rcc, L4_BDCR, (1 << 15) | (0b01 << 8));
    tick(&rcc, 100 * DELAY);
    assert!(
        !probe.is_high(),
        "RTCEN and LSE selected, but LSEON never set"
    );
    assert_eq!(rcc.clocks().rate(ClockOutput::RTCCLK), Rational::integer(0));

    poke(&rcc, L4_BDCR, (1 << 15) | (0b01 << 8) | 1);
    assert!(!probe.is_high(), "the LSE is still starting");
    tick(&rcc, DELAY);
    assert!(probe.is_high(), "LSERDY: the RTC has its clock");
    assert_eq!(
        rcc.clocks().rate(ClockOutput::RTCCLK),
        Rational::integer(32_768)
    );

    poke(&rcc, L4_BDCR, (0b01 << 8) | 1);
    assert!(!probe.is_high(), "RTCEN clear");

    // The LSI lives in CSR; choosing it needs a backup-domain reset first.
    poke(&rcc, L4_BDCR, 1 << 16);
    poke(&rcc, L4_BDCR, (1 << 15) | (0b10 << 8));
    tick(&rcc, DELAY);
    assert!(!probe.is_high(), "LSI selected, not started");
    poke(&rcc, L4_CSR, 1);
    tick(&rcc, DELAY);
    assert!(probe.is_high(), "LSIRDY");
    assert_eq!(
        rcc.clocks().rate(ClockOutput::RTCCLK),
        Rational::integer(32_000)
    );
}

#[test]
fn the_rtcclk_domain_is_rated_against_the_lse_crystal() {
    // `RTCSEL` = 11 on an L4 is HSE / 32 (RM0351 §6.4.29): an 8 MHz can is
    // 250 kHz, rated against the LSE crystal the domain hangs off.
    const L4_BDCR: u64 = 0x90;
    let rcc = Rcc::with_outputs(
        Variant::L4,
        Frequencies::default(),
        DELAY,
        alloc::vec![(ClockOutput::RTCCLK, String::from("rtcclk"))],
    );
    let mut forest = crate::core::clock::ClockForest::new();
    let lse = forest
        .add_oscillator("lse", Rational::integer(32_768))
        .expect("a crystal");
    let rtcclk = forest.add_domain("rtcclk", lse, 1, 1).expect("32768 Hz");
    *rcc.regs.domains.lock() = alloc::vec![(ClockOutput::RTCCLK, rtcclk)];
    let control = Arc::new(ClockControl::new());
    Device::attach_clock_control(&rcc, Arc::clone(&control));
    assert!(
        control.take().is_empty(),
        "no RTCCLK out of reset: the domain keeps its declared shape"
    );

    poke(&rcc, CR, peek(&rcc, CR) | CR_HSEON);
    tick(&rcc, DELAY);
    let _ = control.take();
    poke(&rcc, L4_BDCR, (1 << 15) | (0b11 << 8));
    let batch = control.take();
    assert_eq!(batch.len(), 1);
    assert_eq!(batch[0].domain, rtcclk);
    assert_eq!(batch[0].ratio(), Rational::new(250_000, 32_768).unwrap());

    // And the LSE itself, once it is running: unity.
    poke(&rcc, L4_BDCR, 1 << 16);
    poke(&rcc, L4_BDCR, (1 << 15) | (0b01 << 8) | 1);
    tick(&rcc, DELAY);
    let batch = control.take();
    assert_eq!(batch.len(), 1);
    assert_eq!(batch[0].ratio(), Rational::ONE);
}

#[test]
fn a_warm_reset_keeps_the_backup_domain_and_a_cold_one_does_not() {
    let rcc = f4();
    rcc.set_dbp(true);
    poke(&rcc, BDCR, (1 << 8) | 1);
    Device::reset(&rcc, ResetKind::Warm);
    assert_eq!(peek(&rcc, BDCR) & 1, 1, "battery-backed state survives");
    Device::reset(&rcc, ResetKind::Cold);
    assert_eq!(peek(&rcc, BDCR), 0, "a power-on does not");
}

// ---------------------------------------------------------------------------
// Reset causes
// ---------------------------------------------------------------------------

#[test]
fn an_iwdg_reset_sets_iwdgrstf_and_rmvf_clears_it() {
    let rcc = f4();
    // A power-on leaves BOR, pin and POR set (RM0090 §7.3.21).
    assert_eq!(peek(&rcc, CSR) & 0xff00_0000, 0x0e00_0000);

    let src = WireId::new(1);
    let pin = Device::sink(&rcc, "iwdgrst", &[src]).expect("iwdgrst");
    assert_eq!(pin.line, 29);
    pin.sink.set_level(src, 29, Level::High);
    assert_eq!(peek(&rcc, CSR) & (1 << 29), 1 << 29);

    // "RMVF: remove reset flag … cleared by software by writing 1", and the
    // bit itself never reads back.
    poke(&rcc, CSR, 1 << 24);
    assert_eq!(peek(&rcc, CSR) & 0xff00_0000, 0);
    assert_eq!(peek(&rcc, CSR) & (1 << 24), 0);
}

#[test]
fn the_l4_puts_its_reset_flags_and_rmvf_somewhere_else() {
    let rcc = l4();
    assert!(
        Device::sink(&rcc, "porrst", &[WireId::new(1)]).is_none(),
        "an L4 has no PORRSTF"
    );
    let src = WireId::new(1);
    let pin = Device::sink(&rcc, "oblrst", &[src]).expect("oblrst");
    assert_eq!(pin.line, 25, "OBLRSTF is bit 25 on an L4");
    pin.sink.set_level(src, 25, Level::High);
    assert_eq!(peek(&rcc, 0x94) & (1 << 25), 1 << 25);
    poke(&rcc, 0x94, 1 << 23);
    assert_eq!(peek(&rcc, 0x94) & 0xff00_0000, 0);
}

// ---------------------------------------------------------------------------
// The framework contract
// ---------------------------------------------------------------------------

#[test]
fn a_debug_access_changes_nothing() {
    let rcc = f4();
    poke(&rcc, CR, peek(&rcc, CR) | CR_HSEON);
    // Invariant 5: a debug read does not advance the device, so it cannot make
    // a ready bit come true that a guest read has not yet earned.
    assert_eq!(peek_debug(&rcc, CR) & CR_HSERDY, 0);
    assert_eq!(Device::current_tick(&rcc), 0);

    // And a debug write is refused rather than starting an oscillator.
    assert_eq!(
        rcc.regs.write(CR, &0u32.to_le_bytes(), MemAttrs::DEBUG),
        Err(BusError::BadAccess)
    );
    assert_eq!(peek(&rcc, CR) & CR_HSEON, CR_HSEON);
}

#[test]
fn only_a_full_word_is_a_legal_access() {
    let rcc = f4();
    let mut byte = [0u8; 1];
    assert_eq!(
        rcc.regs.read(CR, &mut byte, MemAttrs::DEFAULT),
        Err(BusError::BadAccess)
    );
    assert_eq!(
        rcc.regs.constraints(),
        AccessConstraints::word(Width::U32, Endian::Little)
    );
}

#[test]
fn the_next_event_is_always_in_the_future() {
    let rcc = f4();
    assert_eq!(Device::next_event_tick(&rcc), None);
    poke(&rcc, CR, peek(&rcc, CR) | CR_HSEON);
    assert_eq!(Device::next_event_tick(&rcc), Some(DELAY));
    tick(&rcc, DELAY);
    assert_eq!(
        Device::next_event_tick(&rcc),
        None,
        "a deadline that has passed is not an event"
    );
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let saved = f4();
    saved.set_dbp(true);
    poke(&saved, CR, peek(&saved, CR) | CR_HSEON);
    tick(&saved, DELAY);
    poke(&saved, PLLCFGR, (1 << 22) | (7 << 24) | (336 << 6) | 8);
    poke(&saved, CR, peek(&saved, CR) | CR_PLLON);
    tick(&saved, DELAY);
    poke(&saved, CFGR, (5 << 10) | (4 << 13) | 0b10);
    poke(&saved, APB1ENR, 1 << 17);
    poke(&saved, BDCR, (1 << 15) | (1 << 8) | 1);
    // Saved mid-transition on purpose: the LSE's deadline and the pending
    // `SWS` switch are both architectural, and a snapshot that dropped them
    // would come back with a spin that never ends.
    assert_eq!(peek(&saved, CFGR) & 0b1100, 0);

    let mut shape = MachineShape::new();
    shape.add_device("rcc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("rcc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = f4();
    restored.set_dbp(true);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("rcc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    let words = Variant::F4.register_bytes() / 4;
    let before: Vec<u32> = (0..words).map(|i| peek_debug(&saved, i * 4)).collect();
    let after: Vec<u32> = (0..words).map(|i| peek_debug(&restored, i * 4)).collect();
    assert_eq!(before, after, "every register came across");
    assert_eq!(
        Device::current_tick(&saved),
        Device::current_tick(&restored)
    );
    assert_eq!(
        Device::next_event_tick(&saved),
        Device::next_event_tick(&restored),
        "and so did what is still pending"
    );
    assert_eq!(
        saved.clocks().rate(ClockOutput::SYSCLK),
        restored.clocks().rate(ClockOutput::SYSCLK),
        "the rate table is derived, and it was derived again"
    );

    // The pending work really does complete on the other side.
    tick(&restored, DELAY);
    assert_eq!(peek(&restored, CFGR) & 0b1100, 0b10 << 2);
    assert_eq!(peek(&restored, BDCR) & 0b10, 0b10);
    assert_eq!(
        restored.clocks().rate(ClockOutput::SYSCLK),
        Rational::integer(168_000_000)
    );
}

#[test]
fn a_property_this_class_does_not_know_is_a_typo() {
    let props = Props::new().with("variant", Value::from("l4"));
    assert_eq!(Rcc::new(&props).unwrap().variant(), Variant::L4);
    assert_eq!(Rcc::new(&Props::new()).unwrap().variant(), Variant::F4);
    assert!(Rcc::new(&Props::new().with("variant", Value::from("h5"))).is_err());
    assert!(Rcc::new(&Props::new().with("readydelay", Value::from(4u64))).is_err());

    // A board with a 25 MHz can gets 25 MHz arithmetic.
    let rcc = Rcc::new(&Props::new().with("hse", Value::from(25_000_000u64))).unwrap();
    poke(&rcc, CR, peek(&rcc, CR) | CR_HSEON);
    tick(&rcc, DELAY);
    poke(&rcc, CFGR, 1);
    tick(&rcc, 1);
    assert_eq!(
        rcc.clocks().rate(ClockOutput::SYSCLK),
        Rational::integer(25_000_000)
    );
}

#[test]
fn the_class_is_registrable_and_agrees_with_its_schema() {
    let mut reg = Registry::new();
    register(&mut reg).unwrap();
    assert!(register(&mut reg).is_err(), "twice is a collision");
    let device = reg.create(CLASS_NAME, &Props::new()).unwrap();
    assert_eq!(device.class().name, CLASS_NAME);

    let schema = schema();
    assert_eq!(schema.port_named(DBP_PIN).map(|p| p.dir), Some(PortDir::In));
    assert_eq!(
        schema.port_named(RTCEN_PIN).map(|p| p.dir),
        Some(PortDir::Out)
    );
    for pin in ["ahb1en0", "apb2en31", "apb1rstb7", "iwdgrst"] {
        assert!(schema.port_named(pin).is_some(), "{pin} is declared");
    }
    assert!(schema.port_named("apb2en32").is_none());

    let rcc = f4();
    assert!(Device::region(&rcc, "").is_some());
    assert!(Device::region(&rcc, "regs").is_some());
    assert!(Device::region(&rcc, "fifo").is_none());
    assert!(Device::export(&rcc, ExportId::CLOCK_TREE).is_some());
    assert!(Device::export(&rcc, ExportId::TIMEBASE).is_none());
    assert!(Device::is_lazy(&rcc));
}

#[test]
fn the_export_is_the_handle_a_consumer_downcasts_to() {
    let rcc = f4();
    let export = Device::export(&rcc, ExportId::CLOCK_TREE).expect("clock tree");
    let handle = Arc::clone(export.opaque().expect("opaque"))
        .downcast::<Clocks>()
        .expect("a Clocks");
    assert_eq!(
        handle.rate(ClockOutput::SYSCLK),
        Rational::integer(16_000_000),
        "the HSI the part boots on"
    );
    assert!(Arc::ptr_eq(&handle, &rcc.clocks()));
}

#[cfg(feature = "dev-stm32-pwr")]
#[test]
fn pwr_dbp_reaches_the_rcc_over_a_wire() {
    // The coupling the issue asks for, wired the way a board would wire it:
    // `wire pwr.dbp -> rcc.dbp`. Neither device holds a lock across the hop —
    // PWR drives the level after its critical section and the RCC's sink
    // stores it in an atomic — so the ranked lock order is never tested.
    use crate::dev::stm32::pwr::{self, Pwr};

    let rcc = f4();
    let pwr = Pwr::with_config(pwr::Variant::F4, 8);

    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let sink = Device::sink(&rcc, DBP_PIN, &[id]).expect("rcc.dbp");
    let wire = Wire::builder()
        .source(id)
        .sink_weak(Arc::downgrade(&sink.sink), sink.line)
        .build_shared();
    Device::connect(&pwr, pwr::DBP_PIN, WireSource::new(wire, id)).expect("pwr.dbp");

    poke(&rcc, BDCR, 1);
    assert_eq!(peek(&rcc, BDCR), 0, "protected while DBP is clear");

    // `PWR_CR.DBP` is bit 8 on both families, and this takes the write path
    // firmware takes, wire included.
    pwr.set_dbp(true);
    assert!(pwr.dbp());

    poke(&rcc, BDCR, 1);
    assert_eq!(peek(&rcc, BDCR) & 1, 1, "and open once DBP arrives");
}

// -- the clock-control seam ---------------------------------------------------

/// An instance wired to four fabricated domains, bypassing the machine layer:
/// `bind` is what fills this in on a real board, and its only input is a
/// `DomainId` per named output.
fn driving() -> (Rcc, Arc<ClockControl>) {
    let rcc = Rcc::with_outputs(
        Variant::F4,
        Frequencies::default(),
        DELAY,
        alloc::vec![
            (ClockOutput::SYSCLK, String::from("sysclk")),
            (ClockOutput::HCLK, String::from("hclk")),
            (ClockOutput::PCLK1, String::from("pclk1")),
            (ClockOutput::PCLK2, String::from("pclk2")),
            (ClockOutput::TIMCLK1, String::from("timclk1")),
            (ClockOutput::TIMCLK2, String::from("timclk2")),
        ],
    );
    let mut forest = crate::core::clock::ClockForest::new();
    let hse = forest
        .add_oscillator("hse", Rational::integer(8_000_000))
        .expect("a crystal");
    let sys = forest.add_domain("sysclk", hse, 2, 1).expect("hse * 2");
    let hclk = forest.add_domain("hclk", sys, 1, 1).expect("sysclk");
    let pclk1 = forest.add_domain("pclk1", hclk, 1, 4).expect("hclk / 4");
    let pclk2 = forest.add_domain("pclk2", hclk, 1, 2).expect("hclk / 2");
    let tim1 = forest
        .add_domain("timclk1", pclk1, 2, 1)
        .expect("pclk1 * 2");
    let tim2 = forest
        .add_domain("timclk2", pclk2, 2, 1)
        .expect("pclk2 * 2");
    *rcc.regs.domains.lock() = alloc::vec![
        (ClockOutput::SYSCLK, sys),
        (ClockOutput::HCLK, hclk),
        (ClockOutput::PCLK1, pclk1),
        (ClockOutput::PCLK2, pclk2),
        (ClockOutput::TIMCLK1, tim1),
        (ClockOutput::TIMCLK2, tim2),
    ];
    let control = Arc::new(ClockControl::new());
    Device::attach_clock_control(&rcc, Arc::clone(&control));
    (rcc, control)
}

#[test]
fn attaching_the_seam_asks_for_the_reset_tree_at_once() {
    // A part comes out of reset on HSI with every prescaler at one, and a
    // machine file's declared ratios are not that. Asking only on the next
    // register write would leave the domains wrong until the guest happened to
    // touch `CFGR`.
    let (_rcc, control) = driving();
    let batch = control.take();
    assert_eq!(batch.len(), 6, "every named output is asked for");
    // 16 MHz off an 8 MHz reference, then unity all the way down: HSI, no
    // prescaling. Domain ids are 1..4 in creation order.
    assert_eq!(batch[0].ratio(), Rational::integer(2));
    for r in &batch[1..] {
        assert_eq!(r.ratio(), Rational::ONE);
    }
}

#[test]
fn the_pll_and_the_prescalers_become_exact_ratios_of_their_parents() {
    // RM0090 §7.3.2's own worked example: HSE 8 MHz, M=8, N=336, P=2. The
    // device already computed 168 MHz; what this asserts is what it asks the
    // forest for, which is a ratio and never a frequency.
    let (rcc, control) = driving();
    let _ = control.take();

    poke(&rcc, CR, CR_HSION | CR_HSEON);
    rcc.advance_to(DELAY + 1);
    poke(&rcc, PLLCFGR, 8 | (336 << 6) | (1 << 22));
    poke(&rcc, CR, CR_HSION | CR_HSEON | CR_PLLON);
    rcc.advance_to(2 * DELAY + 2);
    // HPRE 1, PPRE1 4, PPRE2 2, SW = PLL.
    poke(&rcc, CFGR, (5 << 10) | (4 << 13) | 2);
    rcc.advance_to(2 * DELAY + 4);
    assert_eq!(
        rcc.clocks().rate(ClockOutput::SYSCLK),
        Rational::integer(168_000_000)
    );

    let batch = control.take();
    let of = |out: ClockOutput| {
        let domain = rcc
            .regs
            .domains
            .lock()
            .iter()
            .find(|(o, _)| *o == out)
            .map(|(_, d)| *d)
            .expect("a driven output");
        batch
            .iter()
            .find(|r| r.domain == domain)
            .expect("a request for it")
            .ratio()
    };
    // SYSCLK against the crystal, HCLK against SYSCLK, and both APB clocks
    // against HCLK — never against each other, and never against absolute time.
    assert_eq!(of(ClockOutput::SYSCLK), Rational::integer(21));
    assert_eq!(of(ClockOutput::HCLK), Rational::ONE);
    assert_eq!(of(ClockOutput::PCLK1), Rational::new(1, 4).unwrap());
    assert_eq!(of(ClockOutput::PCLK2), Rational::new(1, 2).unwrap());
    // "If the APB prescaler is 1 the timer clock is PCLKx, else 2 x PCLKx"
    // (RM0090 7.2). Both prescalers are above one here, so both timer clocks
    // are their bus clock doubled — and each is rated against *its own* bus.
    assert_eq!(of(ClockOutput::TIMCLK1), Rational::integer(2));
    assert_eq!(of(ClockOutput::TIMCLK2), Rational::integer(2));
}

#[test]
fn an_output_nobody_named_is_driven_by_nothing() {
    // Every board in `machines/` is in this state, and none of them may change
    // because the seam exists.
    let rcc = f4();
    let control = Arc::new(ClockControl::new());
    Device::attach_clock_control(&rcc, Arc::clone(&control));
    poke(&rcc, CFGR, 7 << 10);
    rcc.advance_to(DELAY + 1);
    assert!(
        !control.is_pending(),
        "an unwired controller drives nothing"
    );
}

// ---------------------------------------------------------------------------
// The U5 (RM0456 §11; ST CMSIS `stm32u585xx.h`, `RCC_TypeDef`)
// ---------------------------------------------------------------------------

mod u5 {
    use super::*;

    pub(super) const CR: u64 = 0x00;
    pub(super) const ICSCR1: u64 = 0x08;
    pub(super) const CFGR1: u64 = 0x1c;
    pub(super) const CFGR2: u64 = 0x20;
    pub(super) const CFGR3: u64 = 0x24;
    pub(super) const PLL1CFGR: u64 = 0x28;
    pub(super) const PLL1DIVR: u64 = 0x34;
    pub(super) const PLL1FRACR: u64 = 0x38;
    pub(super) const CIER: u64 = 0x50;
    pub(super) const CIFR: u64 = 0x54;
    pub(super) const CICR: u64 = 0x58;
    pub(super) const AHB2ENR2: u64 = 0x90;
    pub(super) const AHB3ENR: u64 = 0x94;
    pub(super) const APB3ENR: u64 = 0xa8;
    pub(super) const APB3RSTR: u64 = 0x80;
    pub(super) const BDCR: u64 = 0xf0;
    pub(super) const CSR: u64 = 0xf4;

    pub(super) const CR_MSISRDY: u32 = 1 << 2;
    pub(super) const CR_MSIKON: u32 = 1 << 4;
    pub(super) const CR_HSION: u32 = 1 << 8;
    pub(super) const CR_HSIRDY: u32 = 1 << 10;
    pub(super) const CR_HSI48ON: u32 = 1 << 12;
    pub(super) const CR_HSI48RDY: u32 = 1 << 13;
    pub(super) const CR_HSEON: u32 = 1 << 16;
    pub(super) const CR_HSERDY: u32 = 1 << 17;
    pub(super) const CR_PLL1ON: u32 = 1 << 24;
    pub(super) const CR_PLL1RDY: u32 = 1 << 25;
    pub(super) const CR_PLL2ON: u32 = 1 << 26;
    pub(super) const CR_PLL2RDY: u32 = 1 << 27;

    pub(super) fn rcc() -> Rcc {
        Rcc::with_config(
            Variant::U5,
            Frequencies {
                // The B-U585I-IOT02A's 16 MHz can.
                hse: 16_000_000,
                ..Frequencies::default()
            },
            DELAY,
        )
    }

    /// `PLL1DIVR` from the HAL's *real* factors, each stored as value − 1.
    pub(super) fn divr(n: u32, p: u32, q: u32, r: u32) -> u32 {
        (n - 1) | ((p - 1) << 9) | ((q - 1) << 16) | ((r - 1) << 24)
    }

    /// Run `SystemClock_Config` as CubeMX writes it for a U585 at 160 MHz:
    /// MSIS at 4 MHz into PLL1 with M = 1, N = 80, R = 2.
    pub(super) fn clock_config(rcc: &Rcc) {
        // PLL1SRC = MSIS, PLL1RGE = 4–8 MHz, M = 1, PLL1MBOOST = ÷1, REN|QEN.
        poke(rcc, PLL1CFGR, 1 | (1 << 2) | (1 << 17) | (1 << 18));
        poke(rcc, PLL1DIVR, divr(80, 2, 2, 2));
        poke(rcc, CR, peek(rcc, CR) | CR_PLL1ON);
        let mut spins = 0;
        while peek(rcc, CR) & CR_PLL1RDY == 0 {
            tick(rcc, 1);
            spins += 1;
            assert!(spins < 1000, "PLL1RDY never came");
        }
        // HPRE = PPRE1 = PPRE2 = ÷1, PPRE3 = ÷2.
        poke(rcc, CFGR2, 0);
        poke(rcc, CFGR3, 4 << 4);
        poke(rcc, CFGR1, (peek(rcc, CFGR1) & !0b11) | 0b11);
        while peek(rcc, CFGR1) & 0b1100 != 0b1100 {
            tick(rcc, 1);
            spins += 1;
            assert!(spins < 1000, "SWS never followed SW");
        }
    }
}

#[test]
fn a_u5_boots_on_the_4mhz_msis() {
    let rcc = u5::rcc();
    assert_eq!(
        peek(&rcc, u5::CR),
        0x0000_0035,
        "MSIS and MSIK on and ready"
    );
    assert_eq!(peek(&rcc, u5::CFGR1) & 0b1111, 0, "SW = SWS = MSIS");
    assert_eq!(peek(&rcc, u5::PLL1DIVR), 0x0101_0280);
    let clocks = rcc.clocks();
    for out in [
        ClockOutput::SYSCLK,
        ClockOutput::HCLK,
        ClockOutput::PCLK1,
        ClockOutput::PCLK2,
        ClockOutput::PCLK3,
    ] {
        assert_eq!(clocks.rate(out), Rational::integer(4_000_000), "{out}");
    }
}

#[test]
fn the_u5_lptim_kernel_clocks_follow_ccipr3() {
    const CCIPR3: u64 = 0xe8;
    let rcc = u5::rcc();
    let clocks = rcc.clocks();
    // Out of reset both selectors are 00: MSIK, at 4 MHz.
    assert_eq!(
        clocks.rate(ClockOutput::LPTIM1),
        Rational::integer(4_000_000)
    );
    assert_eq!(
        clocks.rate(ClockOutput::LPTIM34),
        Rational::integer(4_000_000)
    );
    // 0xA00: LPTIM1SEL = LPTIM34SEL = 10, HSI16 — whether or not HSION
    // stands, since the kernel clock request starts it.
    poke(&rcc, CCIPR3, 0xa00);
    assert_eq!(
        clocks.rate(ClockOutput::LPTIM1),
        Rational::integer(16_000_000)
    );
    assert_eq!(
        clocks.rate(ClockOutput::LPTIM34),
        Rational::integer(16_000_000)
    );
    // LPTIM1SEL = 01, the LSI: nothing until LSIRDY. LPTIM34SEL = 11, the
    // LSE: the same until LSERDY.
    poke(&rcc, CCIPR3, 0x700);
    assert!(clocks.rate(ClockOutput::LPTIM1).is_zero());
    assert!(clocks.rate(ClockOutput::LPTIM34).is_zero());
    // MSIK follows MSIKRANGE once MSIRGSEL is set: range 0 is 48 MHz.
    poke(&rcc, CCIPR3, 0);
    poke(&rcc, u5::ICSCR1, 1 << 23);
    assert_eq!(
        clocks.rate(ClockOutput::LPTIM1),
        Rational::integer(48_000_000)
    );
    assert_eq!(ClockOutput::LPTIM34.name(), Some("lptim34clk"));
}

#[test]
fn the_u5_msis_range_follows_msirgsel() {
    let rcc = u5::rcc();
    // With MSIRGSEL clear the range is `CSR.MSISSRANGE`; writing a new
    // `ICSCR1.MSISRANGE` does nothing until MSIRGSEL says to look there.
    poke(&rcc, u5::ICSCR1, 0x0400_0000);
    assert_eq!(
        rcc.clocks().rate(ClockOutput::SYSCLK),
        Rational::integer(4_000_000)
    );
    // Range 0 is 48 MHz.
    poke(&rcc, u5::ICSCR1, 1 << 23);
    assert_eq!(
        rcc.clocks().rate(ClockOutput::SYSCLK),
        Rational::integer(48_000_000)
    );
    // Range 6 is 4 MHz ÷ 3, exactly, not ST's rounded 1 330 000.
    poke(&rcc, u5::ICSCR1, (1 << 23) | (6 << 28));
    assert_eq!(
        rcc.clocks().rate(ClockOutput::SYSCLK),
        Rational::integer(4_000_000).checked_scale(1, 3).unwrap()
    );
}

#[test]
fn the_u5_vendor_clock_config_reaches_160mhz() {
    let rcc = u5::rcc();
    u5::clock_config(&rcc);
    let clocks = rcc.clocks();
    assert_eq!(
        clocks.rate(ClockOutput::SYSCLK),
        Rational::integer(160_000_000)
    );
    assert_eq!(
        clocks.rate(ClockOutput::HCLK),
        Rational::integer(160_000_000)
    );
    assert_eq!(
        clocks.rate(ClockOutput::PCLK1),
        Rational::integer(160_000_000)
    );
    assert_eq!(
        clocks.rate(ClockOutput::PCLK3),
        Rational::integer(80_000_000)
    );
    assert_eq!(
        clocks.rate(ClockOutput::TIMCLK1),
        Rational::integer(160_000_000)
    );
    // PLL1Q = 320 MHz / 2.
    assert_eq!(
        clocks.rate(ClockOutput::PLL48),
        Rational::integer(160_000_000)
    );

    // And APB1 at ÷4 gives the timers twice that.
    poke(&rcc, u5::CFGR2, 5 << 4);
    assert_eq!(
        clocks.rate(ClockOutput::PCLK1),
        Rational::integer(40_000_000)
    );
    assert_eq!(
        clocks.rate(ClockOutput::TIMCLK1),
        Rational::integer(80_000_000)
    );
}

#[test]
fn the_u5_pll1_takes_its_fraction_only_behind_fracen() {
    let rcc = u5::rcc();
    poke(&rcc, u5::CR, peek(&rcc, u5::CR) | u5::CR_HSEON);
    tick(&rcc, DELAY);
    assert_ne!(peek(&rcc, u5::CR) & u5::CR_HSERDY, 0);
    // HSE 16 MHz, M = 2, N = 20 + 4096/8192, R = 1: VCO = 8 × 20.5 = 164.
    poke(&rcc, u5::PLL1DIVR, u5::divr(20, 2, 2, 1));
    poke(&rcc, u5::PLL1FRACR, 4096 << 3);
    poke(&rcc, u5::PLL1CFGR, 3 | (1 << 8) | (1 << 18));
    poke(&rcc, u5::CR, peek(&rcc, u5::CR) | u5::CR_PLL1ON);
    tick(&rcc, DELAY);
    poke(&rcc, u5::CFGR1, 0b11);
    tick(&rcc, 1);
    assert_eq!(
        rcc.clocks().rate(ClockOutput::SYSCLK),
        Rational::integer(160_000_000),
        "FRACEN clear: the fraction is ignored"
    );
    poke(&rcc, u5::PLL1CFGR, 3 | (1 << 4) | (1 << 8) | (1 << 18));
    assert_eq!(
        rcc.clocks().rate(ClockOutput::SYSCLK),
        Rational::integer(164_000_000)
    );
    // PLL1MBOOST divides the booster's clock, not the VCO's input.
    poke(
        &rcc,
        u5::PLL1CFGR,
        3 | (1 << 4) | (1 << 8) | (3 << 12) | (1 << 18),
    );
    assert_eq!(
        rcc.clocks().rate(ClockOutput::SYSCLK),
        Rational::integer(164_000_000)
    );
}

#[test]
fn a_u5_switch_to_a_pll_that_is_not_ready_is_refused() {
    let rcc = u5::rcc();
    poke(&rcc, u5::CFGR1, 0b11);
    tick(&rcc, 2);
    assert_eq!(peek(&rcc, u5::CFGR1) & 0b1111, 0, "SW refused, SWS unmoved");
    poke(&rcc, u5::CR, peek(&rcc, u5::CR) | u5::CR_HSION);
    tick(&rcc, DELAY);
    assert_ne!(peek(&rcc, u5::CR) & u5::CR_HSIRDY, 0);
    poke(&rcc, u5::CFGR1, 0b01);
    tick(&rcc, 1);
    assert_eq!(peek(&rcc, u5::CFGR1) & 0b1111, 0b0101);
    assert_eq!(
        rcc.clocks().rate(ClockOutput::SYSCLK),
        Rational::integer(16_000_000)
    );
}

#[test]
fn every_u5_oscillator_the_hal_polls_comes_ready() {
    let rcc = u5::rcc();
    rcc.set_dbp(true);
    poke(
        &rcc,
        u5::CR,
        peek(&rcc, u5::CR) | u5::CR_HSI48ON | u5::CR_PLL2ON | (1 << 14) | (1 << 28),
    );
    poke(&rcc, u5::BDCR, 1 | (1 << 7) | (1 << 26));
    tick(&rcc, DELAY);
    let cr = peek(&rcc, u5::CR);
    for (name, bit) in [
        ("HSI48RDY", u5::CR_HSI48RDY),
        ("PLL2RDY", u5::CR_PLL2RDY),
        ("SHSIRDY", 1 << 15),
        ("PLL3RDY", 1 << 29),
        ("MSISRDY", u5::CR_MSISRDY),
    ] {
        assert_ne!(cr & bit, 0, "{name}");
    }
    let bdcr = peek(&rcc, u5::BDCR);
    assert_ne!(bdcr & (1 << 1), 0, "LSERDY");
    assert_ne!(bdcr & (1 << 11), 0, "LSESYSRDY");
    assert_ne!(bdcr & (1 << 27), 0, "LSIRDY — in BDCR on a U5");

    // And each drops the moment its enable does.
    poke(&rcc, u5::CR, cr & !(u5::CR_MSIKON | u5::CR_PLL2ON));
    assert_eq!(peek(&rcc, u5::CR) & ((1 << 5) | u5::CR_PLL2RDY), 0);
}

#[test]
fn the_u5_lsi_is_behind_the_backup_domain_protection() {
    let rcc = u5::rcc();
    rcc.set_dbp(false);
    poke(&rcc, u5::BDCR, 1 << 26);
    tick(&rcc, DELAY);
    assert_eq!(peek(&rcc, u5::BDCR), 0, "dropped while DBP is clear");
    rcc.set_dbp(true);
    // LSI ÷ 128 to the RTC.
    poke(&rcc, u5::BDCR, (1 << 26) | (1 << 28) | (2 << 8) | (1 << 15));
    tick(&rcc, DELAY);
    assert_eq!(
        rcc.clocks().rate(ClockOutput::RTCCLK),
        Rational::integer(32_000).checked_scale(1, 128).unwrap()
    );
}

#[test]
fn the_u5_clock_interrupt_has_msik_at_eleven() {
    let rcc = u5::rcc();
    let (_wire, source, probe) = probe();
    Device::connect(&rcc, IRQ_PIN, source).unwrap();
    poke(&rcc, u5::CIER, 1 << 11);
    poke(&rcc, u5::CR, peek(&rcc, u5::CR) & !u5::CR_MSIKON);
    poke(&rcc, u5::CR, peek(&rcc, u5::CR) | u5::CR_MSIKON);
    tick(&rcc, DELAY);
    assert_eq!(peek(&rcc, u5::CIFR), 1 << 11, "MSIKRDYF");
    assert!(probe.is_high());
    poke(&rcc, u5::CIFR, 0);
    assert_eq!(peek(&rcc, u5::CIFR), 1 << 11, "CIFR is read-only");
    poke(&rcc, u5::CICR, 1 << 11);
    assert_eq!(peek(&rcc, u5::CIFR), 0);
    assert!(!probe.is_high());
}

#[test]
fn the_u5_gate_banks_are_where_the_header_puts_them() {
    let rcc = u5::rcc();
    // `ahb3en2` is `AHB3ENR.PWREN`: the wire a U5 board runs to `st.pwr`.
    for (pin, reg, bit) in [
        ("ahb3en2", u5::AHB3ENR, 2),
        ("ahb2enb0", u5::AHB2ENR2, 0),
        ("apb3en6", u5::APB3ENR, 6),
        ("apb3rst6", u5::APB3RSTR, 6),
        ("apb1en17", 0x9c, 17),
        ("apb1enb1", 0xa0, 1),
        ("ahb2en0", 0x8c, 0),
        ("apb2en14", 0xa4, 14),
        ("ahb1en1", 0x88, 1),
    ] {
        let (_w, source, probe) = probe();
        Device::connect(&rcc, pin, source).unwrap_or_else(|e| panic!("{pin}: {e}"));
        assert!(!probe.is_high(), "{pin} starts low");
        poke(&rcc, reg, 1 << bit);
        assert!(probe.is_high(), "{pin} follows its bit");
        poke(&rcc, reg, 0);
    }
    // The new prefixes are refused by the families that do not have them.
    let (_w, source, _p) = probe();
    assert!(Device::connect(&l4(), "apb3en0", source).is_err());
    let (_w, source, _p) = probe();
    assert!(Device::connect(&f4(), "ahb2enb0", source).is_err());
    let layout = Variant::U5.layout();
    assert_ne!(
        parse_bank_pin(layout, "ahb2en1"),
        parse_bank_pin(layout, "ahb2enb1")
    );
    let schema = schema();
    for pin in ["ahb2enb31", "apb3en0", "ahb2rstb3", "apb3rst31"] {
        assert!(schema.port_named(pin).is_some(), "{pin} is declared");
    }
}

#[test]
fn the_u5_reset_flags_and_rmvf() {
    let rcc = u5::rcc();
    assert_eq!(
        peek(&rcc, u5::CSR),
        0x0c00_4400,
        "PIN + BOR, MSI ranges 4 MHz"
    );
    assert!(Device::sink(&rcc, "fwrst", &[WireId::new(1)]).is_none());
    let src = WireId::new(1);
    let pin = Device::sink(&rcc, "iwdgrst", &[src]).expect("iwdgrst");
    pin.sink.set_level(src, pin.line, Level::High);
    assert_ne!(peek(&rcc, u5::CSR) & (1 << 29), 0);
    poke(&rcc, u5::CSR, peek(&rcc, u5::CSR) | (1 << 23));
    assert_eq!(peek(&rcc, u5::CSR) & 0xff80_0000, 0);
    assert_eq!(peek(&rcc, u5::CSR) & 0xffff, 0x4400, "the ranges stay");
}

#[test]
fn a_u5_snapshot_round_trips_to_identical_state() {
    let saved = u5::rcc();
    saved.set_dbp(true);
    u5::clock_config(&saved);
    poke(&saved, u5::BDCR, 1 | (1 << 26));
    poke(&saved, u5::CR, peek(&saved, u5::CR) | u5::CR_HSI48ON);
    // Mid-transition: three ready deadlines pending.
    assert_eq!(peek(&saved, u5::CR) & u5::CR_HSI48RDY, 0);

    let mut shape = MachineShape::new();
    shape.add_device("rcc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("rcc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = u5::rcc();
    restored.set_dbp(true);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("rcc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    let words = Variant::U5.register_bytes() / 4;
    let before: Vec<u32> = (0..words).map(|i| peek_debug(&saved, i * 4)).collect();
    let after: Vec<u32> = (0..words).map(|i| peek_debug(&restored, i * 4)).collect();
    assert_eq!(before, after);
    assert_eq!(
        Device::next_event_tick(&saved),
        Device::next_event_tick(&restored)
    );
    assert_eq!(
        restored.clocks().rate(ClockOutput::SYSCLK),
        Rational::integer(160_000_000)
    );
    tick(&restored, DELAY);
    assert_ne!(peek(&restored, u5::CR) & u5::CR_HSI48RDY, 0);
    assert_eq!(
        peek(&restored, u5::BDCR) & ((1 << 1) | (1 << 27)),
        (1 << 1) | (1 << 27)
    );
}

#[test]
fn the_u5_variant_is_a_property() {
    let props = Props::new()
        .with("variant", Value::from("u5"))
        .with("pclk3", Value::from("pclk3"));
    let rcc = Rcc::new(&props).unwrap();
    assert_eq!(rcc.variant(), Variant::U5);
    assert_eq!(
        Device::region(&rcc, "").map(|r| r.len()),
        Some(0x118),
        "through PRIVCFGR"
    );
}

#[test]
fn an_l4_resets_with_the_flash_clock_on_and_every_sleep_enable_set() {
    // RM0351 Rev 11 §6.4.16: `RCC_AHB1ENR` "Reset value: 0x0000 0100";
    // §6.4.22–§6.4.27 for the STM32L47x/L48x `xxxSMENR` reset values.
    let rcc = l4();
    assert_eq!(peek(&rcc, 0x48), 0x0000_0100, "AHB1ENR: FLASHEN");
    for (offset, value) in [
        (0x68, 0x0001_1303),
        (0x6c, 0x0005_32ff),
        (0x70, 0x0000_0101),
        (0x78, 0xf2fe_ca3f),
        (0x7c, 0x0000_0025),
        (0x80, 0x0167_7c01),
    ] {
        assert_eq!(peek(&rcc, offset), value, "SMENR at {offset:#x}");
    }
    // The other enable words reset clear, and a system reset puts all of it
    // back.
    for offset in [0x4c, 0x50, 0x58, 0x5c, 0x60] {
        assert_eq!(peek(&rcc, offset), 0, "{offset:#x}");
    }
    poke(&rcc, 0x48, 0);
    poke(&rcc, 0x68, 0);
    Device::reset(&rcc, ResetKind::Warm);
    assert_eq!(peek(&rcc, 0x48), 0x0000_0100);
    assert_eq!(peek(&rcc, 0x68), 0x0001_1303);
}

#[test]
fn an_l49_resets_with_its_own_values_and_has_an_hsi48() {
    // RM0351 Rev 11 §6.4.19 and §6.4.22–§6.4.26, the "for STM32L49x/L4Ax
    // devices" rows; §6.4.31 for `CRRCR`; §6.4.6 for `HSI48RDYF` at 10.
    const CRRCR: u64 = 0x98;
    const CIER: u64 = 0x18;
    const CIFR: u64 = 0x1c;
    let rcc = Rcc::with_config(Variant::L49, Frequencies::default(), DELAY);
    for (offset, value) in [
        (0x48, 0x0000_0100),
        (0x58, 0x0000_0400),
        (0x68, 0x0003_1303),
        (0x6c, 0x0007_73ff),
        (0x70, 0x0000_0101),
        (0x78, 0xf7fe_ce3f),
        (0x7c, 0x0000_0027),
        (0x80, 0x0167_7c01),
    ] {
        assert_eq!(peek(&rcc, offset), value, "reset value at {offset:#x}");
    }
    assert_eq!(
        peek(&rcc, CR) & 0xff,
        0x63,
        "it boots on the MSI as an L47x"
    );

    poke(&rcc, CIER, 1 << 10);
    poke(&rcc, CRRCR, 1);
    assert_eq!(peek(&rcc, CRRCR) & 2, 0, "not ready on the next read");
    tick(&rcc, DELAY);
    assert_eq!(peek(&rcc, CRRCR) & 3, 3, "HSI48ON | HSI48RDY");
    assert_eq!(peek(&rcc, CIFR) & (1 << 10), 1 << 10, "HSI48RDYF");
    poke(&rcc, CRRCR, 0);
    assert_eq!(peek(&rcc, CRRCR) & 2, 0, "and off with HSI48ON");

    // An L47x has no HSI48: the bit is storage there and nothing answers.
    let l47 = l4();
    poke(&l47, CRRCR, 1);
    tick(&l47, DELAY);
    assert_eq!(peek(&l47, CRRCR) & 2, 0);

    let props = Props::new().with("variant", Value::from("l49"));
    assert_eq!(Rcc::new(&props).unwrap().variant(), Variant::L49);
}

#[test]
fn an_l4plus_has_its_reset_values_a_four_bit_pllm_and_dlycfgr() {
    // RM0432 Rev 9 §6.4: the L4+ reset values, `PLLM` at [7:4] (§6.4.4) and
    // `DLYCFGR` at +0xA4 (§6.4.33).
    let rcc = Rcc::with_config(Variant::L4Plus, Frequencies::default(), DELAY);
    for (offset, value) in [
        (0x48, 0x0000_0100),
        (0x58, 0x0000_0400),
        (0x68, 0x0007_1307),
        (0x6c, 0x0057_77ff),
        (0x70, 0x0000_0301),
        (0x78, 0xf3fe_cc3f),
        (0x7c, 0x0000_0023),
        (0x80, 0x0d67_7801),
    ] {
        assert_eq!(peek(&rcc, offset), value, "reset value at {offset:#x}");
    }
    poke(&rcc, 0xa4, 0x77);
    assert_eq!(peek(&rcc, 0xa4), 0x77, "DLYCFGR");

    // HSI16 ÷ 16 (PLLM = 1111) × 60 ÷ 2 = 30 MHz. An L47x reads PLLM as
    // three bits, 111, and gets twice that.
    let pll = |rcc: &Rcc| {
        poke(rcc, CR, peek(rcc, CR) | 1 << 8);
        tick(rcc, DELAY);
        // PLLSRC = HSI16, PLLM = 15, PLLN = 60, PLLR = /2, PLLREN.
        poke(rcc, 0x0c, (1 << 24) | (60 << 8) | (15 << 4) | 2);
        poke(rcc, CR, peek(rcc, CR) | CR_PLLON);
        tick(rcc, DELAY);
        poke(rcc, CFGR, 0b11);
        tick(rcc, 1);
        rcc.clocks().rate(ClockOutput::SYSCLK)
    };
    assert_eq!(pll(&rcc), Rational::integer(30_000_000));
    assert_eq!(pll(&l4()), Rational::integer(60_000_000));

    let props = Props::new().with("variant", Value::from("l4plus"));
    assert_eq!(Rcc::new(&props).unwrap().variant(), Variant::L4Plus);
}

// ---------------------------------------------------------------------------
// The WB (RM0434; ST CMSIS `stm32wb55xx.h`, `RCC_TypeDef`; reset values from
// ST's `STM32WB55_CM4.svd`)
// ---------------------------------------------------------------------------

mod wb {
    use super::*;

    pub(super) const CR: u64 = 0x00;
    pub(super) const CFGR: u64 = 0x08;
    pub(super) const PLLCFGR: u64 = 0x0c;
    pub(super) const CIER: u64 = 0x18;
    pub(super) const CIFR: u64 = 0x1c;
    pub(super) const CICR: u64 = 0x20;
    pub(super) const SMPSCR: u64 = 0x24;
    pub(super) const APB3RSTR: u64 = 0x44;
    pub(super) const AHB3ENR: u64 = 0x50;
    pub(super) const BDCR: u64 = 0x90;
    pub(super) const CSR: u64 = 0x94;
    pub(super) const CRRCR: u64 = 0x98;
    pub(super) const HSECR: u64 = 0x9c;
    pub(super) const EXTCFGR: u64 = 0x108;
    pub(super) const C2AHB3ENR: u64 = 0x150;

    pub(super) const CR_MSIRDY: u32 = 1 << 1;
    pub(super) const CR_HSION: u32 = 1 << 8;
    pub(super) const CR_HSIKERON: u32 = 1 << 9;
    pub(super) const CR_HSIRDY: u32 = 1 << 10;
    pub(super) const CR_HSIKERDY: u32 = 1 << 12;
    pub(super) const CR_HSEON: u32 = 1 << 16;
    pub(super) const CR_HSERDY: u32 = 1 << 17;
    pub(super) const CR_HSEPRE: u32 = 1 << 20;
    pub(super) const CR_PLLON: u32 = 1 << 24;
    pub(super) const CR_PLLRDY: u32 = 1 << 25;
    pub(super) const CR_PLLSAI1ON: u32 = 1 << 26;
    pub(super) const CR_PLLSAI1RDY: u32 = 1 << 27;

    pub(super) const HPREF: u32 = 1 << 16;
    pub(super) const PPRE1F: u32 = 1 << 17;
    pub(super) const PPRE2F: u32 = 1 << 18;
    pub(super) const SHDHPREF: u32 = 1 << 16;
    pub(super) const C2HPREF: u32 = 1 << 17;

    pub(super) fn rcc() -> Rcc {
        Rcc::with_config(
            Variant::WB,
            Frequencies {
                // The P-NUCLEO-WB55's 32 MHz radio crystal.
                hse: 32_000_000,
                ..Frequencies::default()
            },
            DELAY,
        )
    }

    /// `PLLCFGR` from the HAL's *real* factors: M, Q and R stored as
    /// value − 1, N as itself, with `PLLQEN` and `PLLREN` set.
    pub(super) fn pllcfgr(src: u32, m: u32, n: u32, q: u32, r: u32) -> u32 {
        src | ((m - 1) << 4) | (n << 8) | (1 << 24) | ((q - 1) << 25) | (1 << 28) | ((r - 1) << 29)
    }

    /// Spin on `reg & mask == want` as a HAL wait loop does, one tick a poll.
    pub(super) fn wait(rcc: &Rcc, reg: u64, mask: u32, want: u32, what: &str) {
        let mut spins = 0;
        while peek(rcc, reg) & mask != want {
            tick(rcc, 1);
            spins += 1;
            assert!(spins < 1000, "{what} never came");
        }
    }

    /// `HAL_RCC_ClockConfig`'s order: each prescaler written and its flag
    /// waited on, then `SW` and a wait on `SWS`.
    pub(super) fn clock_config(rcc: &Rcc, hpre: u32, c2hpre: u32, shdhpre: u32, sw: u32) {
        poke(rcc, CFGR, (peek(rcc, CFGR) & !(0xf << 4)) | (hpre << 4));
        wait(rcc, CFGR, HPREF, HPREF, "HPREF");
        poke(
            rcc,
            EXTCFGR,
            (peek(rcc, EXTCFGR) & !(0xf << 4)) | (c2hpre << 4),
        );
        wait(rcc, EXTCFGR, C2HPREF, C2HPREF, "C2HPREF");
        poke(rcc, EXTCFGR, (peek(rcc, EXTCFGR) & !0xf) | shdhpre);
        wait(rcc, EXTCFGR, SHDHPREF, SHDHPREF, "SHDHPREF");
        poke(rcc, CFGR, peek(rcc, CFGR) & !(0x3f << 8));
        wait(rcc, CFGR, PPRE1F | PPRE2F, PPRE1F | PPRE2F, "PPRExF");
        poke(rcc, CFGR, (peek(rcc, CFGR) & !0b11) | sw);
        wait(rcc, CFGR, 0b1100, sw << 2, "SWS");
    }

    /// Oscillators on, waited for as `HAL_RCC_OscConfig` waits.
    pub(super) fn start(rcc: &Rcc, on: u32, rdy: u32) {
        poke(rcc, CR, peek(rcc, CR) | on);
        wait(rcc, CR, rdy, rdy, "a ready bit");
    }
}

#[test]
fn a_wb_boots_on_the_4mhz_msi() {
    let rcc = wb::rcc();
    for (name, reg, value) in [
        ("CR", wb::CR, 0x0000_0063),
        ("ICSCR", 0x04, 0x4000_0000),
        ("CFGR", wb::CFGR, 0x0007_0000),
        ("PLLCFGR", wb::PLLCFGR, 0x2204_0100),
        ("PLLSAI1CFGR", 0x10, 0x2204_0100),
        ("SMPSCR", wb::SMPSCR, 0x0000_0301),
        ("AHB3ENR", wb::AHB3ENR, 0x0208_0000),
        ("APB1ENR1", 0x58, 0x0000_0400),
        ("AHB1SMENR", 0x68, 0x0001_1207),
        ("APB1SMENR1", 0x78, 0x85a0_4e01),
        ("CSR", wb::CSR, 0x0c00_0000),
        ("HSECR", wb::HSECR, 0x0000_0030),
        ("EXTCFGR", wb::EXTCFGR, 0x0003_0000),
        ("C2AHB3ENR", wb::C2AHB3ENR, 0x0208_0000),
        ("C2APB1ENR1", 0x158, 0x0000_0400),
        ("C2AHB3SMENR", 0x170, 0x0307_0000),
        ("C2APB3SMENR", 0x184, 0x0000_0003),
        // RM0434 over the SVD, both times.
        ("AHB1ENR", 0x48, 0),
        ("C2AHB1SMENR", 0x168, 0x0001_1007),
        ("AHB2SMENR", 0x6c, 0x0001_209f),
        ("AHB3SMENR", 0x70, 0x0307_0100),
        ("APB1SMENR2", 0x7c, 0x0000_0021),
        ("APB2SMENR", 0x80, 0x0026_5800),
        ("C2AHB2SMENR", 0x16c, 0x0001_209f),
        ("C2APB1SMENR1", 0x178, 0x85a0_4601),
        ("C2APB1SMENR2", 0x17c, 0x0000_0021),
        ("C2APB2SMENR", 0x180, 0x0026_5800),
        ("C2APB3ENR", 0x164, 0),
    ] {
        assert_eq!(peek(&rcc, reg), value, "{name}");
    }
    let clocks = rcc.clocks();
    for out in [
        ClockOutput::SYSCLK,
        ClockOutput::HCLK,
        ClockOutput::HCLK2,
        ClockOutput::HCLK4,
        ClockOutput::PCLK1,
        ClockOutput::PCLK2,
        ClockOutput::TIMCLK1,
        ClockOutput::TIMCLK2,
    ] {
        assert_eq!(clocks.rate(out), Rational::integer(4_000_000), "{out}");
    }
    assert!(clocks.rate(ClockOutput::PCLK3).is_zero(), "no APB3 clock");
    assert!(clocks.rate(ClockOutput::PLL48).is_zero());
    // The two new outputs exist only on a WB.
    assert!(l4().clocks().rate(ClockOutput::HCLK2).is_zero());
    assert!(f4().clocks().rate(ClockOutput::HCLK4).is_zero());
}

#[test]
fn the_wb_msi_range_is_always_cr_s() {
    let rcc = wb::rcc();
    // No MSIRGSEL to set: range 11 in `CR` is 48 MHz at once.
    poke(&rcc, wb::CR, (peek(&rcc, wb::CR) & !0xf0) | (11 << 4));
    assert_eq!(
        rcc.clocks().rate(ClockOutput::SYSCLK),
        Rational::integer(48_000_000)
    );
    // 12…15 are "not allowed (hardware write protection)" (RM0434 §6.4.1):
    // the write's other bits land and the range does not move.
    poke(
        &rcc,
        wb::CR,
        (peek(&rcc, wb::CR) & !0xf0) | (12 << 4) | wb::CR_HSION,
    );
    assert_eq!((peek(&rcc, wb::CR) >> 4) & 0xf, 11);
    assert_ne!(peek(&rcc, wb::CR) & wb::CR_HSION, 0);
    assert_eq!(
        rcc.clocks().rate(ClockOutput::SYSCLK),
        Rational::integer(48_000_000)
    );
}

#[test]
fn every_wb_prescaler_flag_drops_on_a_change_and_comes_back() {
    let rcc = wb::rcc();
    let flags = |rcc: &Rcc| peek(rcc, wb::CFGR) & (0b111 << 16);
    // HPRE ÷2: `HPREF` and only it goes clear, then comes back.
    poke(&rcc, wb::CFGR, 0x8 << 4);
    assert_eq!(flags(&rcc), wb::PPRE1F | wb::PPRE2F);
    tick(&rcc, 1);
    assert_eq!(flags(&rcc), 0b111 << 16);
    // PPRE1 and PPRE2 at once.
    poke(&rcc, wb::CFGR, (0x8 << 4) | (4 << 8) | (5 << 11));
    assert_eq!(flags(&rcc), wb::HPREF);
    tick(&rcc, 1);
    assert_eq!(flags(&rcc), 0b111 << 16);
    // Writing the fields as they stand is not a change.
    poke(&rcc, wb::CFGR, (0x8 << 4) | (4 << 8) | (5 << 11));
    assert_eq!(flags(&rcc), 0b111 << 16);
    // The flags are the hardware's: `CLEAR_REG(RCC->CFGR)` cannot clear
    // them, it can only move every prescaler back and so clear all three for
    // a tick.
    poke(&rcc, wb::CFGR, 0);
    assert_eq!(flags(&rcc), 0);
    tick(&rcc, 1);
    assert_eq!(peek(&rcc, wb::CFGR), 0b111 << 16);

    // `EXTCFGR`: C2HPRE clears `C2HPREF`, SHDHPRE clears `SHDHPREF`.
    poke(&rcc, wb::EXTCFGR, 0x8 << 4);
    assert_eq!(peek(&rcc, wb::EXTCFGR), wb::SHDHPREF | (0x8 << 4));
    assert_eq!(
        Device::next_event_tick(&rcc),
        Some(Device::current_tick(&rcc) + 1),
        "the flag's return is a scheduled event"
    );
    tick(&rcc, 1);
    assert_eq!(peek(&rcc, wb::EXTCFGR), 0x0003_0000 | (0x8 << 4));
    poke(&rcc, wb::EXTCFGR, (0x8 << 4) | 0x9);
    assert_eq!(peek(&rcc, wb::EXTCFGR) & (0b11 << 16), wb::C2HPREF);
    tick(&rcc, 1);
    assert_eq!(peek(&rcc, wb::EXTCFGR) & (0b11 << 16), 0b11 << 16);
    // `RFCSS` is the hardware's too.
    poke(&rcc, wb::EXTCFGR, peek(&rcc, wb::EXTCFGR) | (1 << 20));
    assert_eq!(peek(&rcc, wb::EXTCFGR) & (1 << 20), 0);
}

#[test]
fn the_wb_ahb_prescalers_have_the_wb_table() {
    let rcc = wb::rcc();
    // MSI range 11, 48 MHz, so every divisor in the table divides evenly.
    poke(&rcc, wb::CR, (peek(&rcc, wb::CR) & !0xf0) | (11 << 4));
    for (field, div) in [
        (0b0000, 1),
        (0b0001, 3),
        (0b0010, 5),
        (0b0011, 1),
        (0b0100, 1),
        (0b0101, 6),
        (0b0110, 10),
        (0b0111, 32),
        (0b1000, 2),
        (0b1001, 4),
        (0b1011, 16),
        (0b1111, 512),
    ] {
        let want = Rational::integer(48_000_000).checked_scale(1, div).unwrap();
        poke(&rcc, wb::CFGR, field << 4);
        poke(&rcc, wb::EXTCFGR, (field << 4) | field);
        let clocks = rcc.clocks();
        assert_eq!(clocks.rate(ClockOutput::HCLK), want, "HPRE {field:04b}");
        assert_eq!(clocks.rate(ClockOutput::HCLK2), want, "C2HPRE {field:04b}");
        assert_eq!(clocks.rate(ClockOutput::HCLK4), want, "SHDHPRE {field:04b}");
        assert_eq!(
            clocks.rate(ClockOutput::SYSCLK),
            Rational::integer(48_000_000)
        );
    }
    // The three are independent: CPU2 and the flash do not follow HPRE.
    poke(&rcc, wb::CFGR, 0x8 << 4);
    poke(&rcc, wb::EXTCFGR, (0x9 << 4) | 0x1);
    let clocks = rcc.clocks();
    assert_eq!(
        clocks.rate(ClockOutput::HCLK),
        Rational::integer(24_000_000)
    );
    assert_eq!(
        clocks.rate(ClockOutput::HCLK2),
        Rational::integer(12_000_000)
    );
    assert_eq!(
        clocks.rate(ClockOutput::HCLK4),
        Rational::integer(16_000_000)
    );
    // And the APB clocks hang off HCLK1.
    assert_eq!(
        clocks.rate(ClockOutput::PCLK1),
        Rational::integer(24_000_000)
    );
}

#[test]
fn the_wb_vendor_clock_config_reaches_64mhz_from_the_hse() {
    // CubeMX's P-NUCLEO-WB55 default: HSE 32 MHz into the PLL with M = 2,
    // N = 8, R = 2 (VCO 128 MHz), Q = 2, CPU2 at ÷2.
    let rcc = wb::rcc();
    wb::start(&rcc, wb::CR_HSEON, wb::CR_HSERDY);
    poke(&rcc, wb::PLLCFGR, wb::pllcfgr(3, 2, 8, 2, 2));
    wb::start(&rcc, wb::CR_PLLON, wb::CR_PLLRDY);
    wb::clock_config(&rcc, 0, 0x8, 0, 0b11);
    let clocks = rcc.clocks();
    for (out, hz) in [
        (ClockOutput::SYSCLK, 64_000_000),
        (ClockOutput::HCLK, 64_000_000),
        (ClockOutput::HCLK2, 32_000_000),
        (ClockOutput::HCLK4, 64_000_000),
        (ClockOutput::PCLK1, 64_000_000),
        (ClockOutput::PCLK2, 64_000_000),
        (ClockOutput::TIMCLK1, 64_000_000),
        (ClockOutput::TIMCLK2, 64_000_000),
        (ClockOutput::PLL48, 64_000_000),
    ] {
        assert_eq!(clocks.rate(out), Rational::integer(hz), "{out}");
    }
    // APB1 at ÷4 doubles the timers.
    poke(&rcc, wb::CFGR, peek(&rcc, wb::CFGR) | (5 << 8));
    assert_eq!(
        clocks.rate(ClockOutput::PCLK1),
        Rational::integer(16_000_000)
    );
    assert_eq!(
        clocks.rate(ClockOutput::TIMCLK1),
        Rational::integer(32_000_000)
    );
}

#[test]
fn the_wb_pll_reaches_64mhz_from_the_msi() {
    let rcc = wb::rcc();
    // MSI 4 MHz, M = 1, N = 32, R = 2.
    poke(&rcc, wb::PLLCFGR, wb::pllcfgr(1, 1, 32, 4, 2));
    wb::start(&rcc, wb::CR_PLLON, wb::CR_PLLRDY);
    wb::clock_config(&rcc, 0, 0x8, 0, 0b11);
    let clocks = rcc.clocks();
    assert_eq!(
        clocks.rate(ClockOutput::SYSCLK),
        Rational::integer(64_000_000)
    );
    assert_eq!(
        clocks.rate(ClockOutput::HCLK2),
        Rational::integer(32_000_000)
    );
    assert_eq!(
        clocks.rate(ClockOutput::PLL48),
        Rational::integer(32_000_000),
        "Q = 4 off a 128 MHz VCO"
    );
    // Without `PLLREN` there is no system output.
    poke(&rcc, wb::PLLCFGR, wb::pllcfgr(1, 1, 32, 4, 2) & !(1 << 28));
    assert!(clocks.rate(ClockOutput::SYSCLK).is_zero());
}

#[test]
fn hsepre_halves_the_crystal_into_sysclk_and_the_pll() {
    let rcc = wb::rcc();
    rcc.set_dbp(true);
    wb::start(&rcc, wb::CR_HSEON | wb::CR_HSEPRE, wb::CR_HSERDY);
    poke(&rcc, wb::CFGR, 0b10);
    tick(&rcc, 1);
    assert_eq!(peek(&rcc, wb::CFGR) & 0b1100, 0b1000);
    assert_eq!(
        rcc.clocks().rate(ClockOutput::SYSCLK),
        Rational::integer(16_000_000)
    );
    // The PLL sees 16 MHz too: M = 1, N = 8, R = 2 is 64 MHz, not 128.
    poke(&rcc, wb::PLLCFGR, wb::pllcfgr(3, 1, 8, 2, 2));
    wb::start(&rcc, wb::CR_PLLON, wb::CR_PLLRDY);
    poke(&rcc, wb::CFGR, 0b11);
    tick(&rcc, 1);
    assert_eq!(
        rcc.clocks().rate(ClockOutput::SYSCLK),
        Rational::integer(64_000_000)
    );
    // The RTC's HSE ÷ 32 takes the undivided crystal.
    poke(&rcc, wb::BDCR, (3 << 8) | (1 << 15));
    assert_eq!(
        rcc.clocks().rate(ClockOutput::RTCCLK),
        Rational::integer(1_000_000)
    );
}

#[test]
fn a_wb_switch_to_a_source_that_is_not_ready_is_refused() {
    let rcc = wb::rcc();
    poke(&rcc, wb::CFGR, 0b11);
    tick(&rcc, 2);
    assert_eq!(peek(&rcc, wb::CFGR) & 0b1111, 0, "SW refused, SWS unmoved");
    poke(&rcc, wb::CFGR, 0b10);
    tick(&rcc, 2);
    assert_eq!(peek(&rcc, wb::CFGR) & 0b1111, 0, "no HSE either");
    wb::start(&rcc, wb::CR_HSION, wb::CR_HSIRDY);
    poke(&rcc, wb::CFGR, 0b01);
    tick(&rcc, 1);
    assert_eq!(peek(&rcc, wb::CFGR) & 0b1111, 0b0101);
    assert_eq!(
        rcc.clocks().rate(ClockOutput::SYSCLK),
        Rational::integer(16_000_000)
    );
}

#[test]
fn every_wb_oscillator_the_hal_polls_comes_ready() {
    let rcc = wb::rcc();
    rcc.set_dbp(true);
    poke(
        &rcc,
        wb::CR,
        peek(&rcc, wb::CR) | wb::CR_HSION | wb::CR_HSIKERON | wb::CR_PLLSAI1ON,
    );
    poke(&rcc, wb::BDCR, 1);
    poke(&rcc, wb::CSR, (1 << 0) | (1 << 2));
    poke(&rcc, wb::CRRCR, 1);
    tick(&rcc, DELAY);
    let cr = peek(&rcc, wb::CR);
    for (name, bit) in [
        ("MSIRDY", wb::CR_MSIRDY),
        ("HSIRDY", wb::CR_HSIRDY),
        ("HSIKERDY", wb::CR_HSIKERDY),
        ("PLLSAI1RDY", wb::CR_PLLSAI1RDY),
    ] {
        assert_ne!(cr & bit, 0, "{name}");
    }
    assert_ne!(peek(&rcc, wb::BDCR) & (1 << 1), 0, "LSERDY");
    let csr = peek(&rcc, wb::CSR);
    assert_ne!(csr & (1 << 1), 0, "LSI1RDY");
    assert_ne!(csr & (1 << 3), 0, "LSI2RDY");
    assert_ne!(peek(&rcc, wb::CRRCR) & (1 << 1), 0, "HSI48RDY");

    // `LSI2ON` is "enable and selection" (RM0434 §6.4.31): with both on,
    // the LSI is LSI2.
    poke(&rcc, wb::BDCR, 1 | (2 << 8) | (1 << 15));
    assert_eq!(
        rcc.clocks().rate(ClockOutput::RTCCLK),
        Rational::integer(32_000)
    );
    poke(&rcc, wb::CSR, 1 << 2);
    assert_eq!(peek(&rcc, wb::CSR) & 0b1111, 0b1100, "LSI1 off, LSI2 on");
    assert_eq!(
        rcc.clocks().rate(ClockOutput::RTCCLK),
        Rational::integer(32_000)
    );
    // LSI1 running and LSI2 selected but not yet ready: no LSI at all.
    poke(&rcc, wb::CSR, 1);
    tick(&rcc, DELAY);
    poke(&rcc, wb::CSR, 1 | (1 << 2));
    assert_eq!(peek(&rcc, wb::CSR) & 0b1111, 0b0111);
    assert!(rcc.clocks().rate(ClockOutput::RTCCLK).is_zero());
    tick(&rcc, DELAY);
    assert_eq!(
        rcc.clocks().rate(ClockOutput::RTCCLK),
        Rational::integer(32_000)
    );
    // And with LSI2 deselected, LSI1 is the LSI again.
    poke(&rcc, wb::CSR, 1);
    assert_eq!(
        rcc.clocks().rate(ClockOutput::RTCCLK),
        Rational::integer(32_000)
    );

    // And each drops the moment its enable does.
    poke(&rcc, wb::CSR, 0);
    assert_eq!(peek(&rcc, wb::CSR) & 0b1111, 0);
    poke(&rcc, wb::CRRCR, 0);
    assert_eq!(peek(&rcc, wb::CRRCR), 0);
    poke(&rcc, wb::CR, peek(&rcc, wb::CR) & !wb::CR_HSIKERON);
    assert_eq!(peek(&rcc, wb::CR) & wb::CR_HSIKERDY, 0);
    assert!(rcc.clocks().rate(ClockOutput::RTCCLK).is_zero());
}

#[test]
fn the_wb_clock_interrupt_has_hsi48_at_ten_and_lsi2_at_eleven() {
    let rcc = wb::rcc();
    let (_wire, source, probe) = probe();
    Device::connect(&rcc, IRQ_PIN, source).unwrap();
    poke(&rcc, wb::CIER, (1 << 10) | (1 << 11));
    poke(&rcc, wb::CSR, 1 << 2);
    poke(&rcc, wb::CRRCR, 1);
    tick(&rcc, DELAY);
    assert_eq!(peek(&rcc, wb::CIFR), (1 << 10) | (1 << 11));
    assert!(probe.is_high());
    poke(&rcc, wb::CIFR, 0);
    assert_eq!(peek(&rcc, wb::CIFR), (1 << 10) | (1 << 11), "read-only");
    poke(&rcc, wb::CICR, 1 << 11);
    assert_eq!(peek(&rcc, wb::CIFR), 1 << 10);
    assert!(probe.is_high());
    poke(&rcc, wb::CICR, 1 << 10);
    assert_eq!(peek(&rcc, wb::CIFR), 0);
    assert!(!probe.is_high());

    // LSI1 and the PLL keep the L4's positions, 0 and 5.
    poke(&rcc, wb::CIER, 1 | (1 << 5));
    poke(&rcc, wb::CSR, 1);
    poke(&rcc, wb::PLLCFGR, wb::pllcfgr(1, 1, 32, 2, 2));
    poke(&rcc, wb::CR, peek(&rcc, wb::CR) | wb::CR_PLLON);
    tick(&rcc, DELAY);
    assert_eq!(peek(&rcc, wb::CIFR), 1 | (1 << 5));
}

#[test]
fn the_wb_gate_banks_are_where_the_header_puts_them() {
    let rcc = wb::rcc();
    for (bank, reg, bit) in [
        ("ahb1en", 0x48, 0),
        ("ahb2en", 0x4c, 0),
        ("ahb3en", wb::AHB3ENR, 20),
        ("apb1en", 0x58, 21),
        ("apb1enb", 0x5c, 0),
        ("apb2en", 0x60, 14),
        ("ahb1rst", 0x28, 0),
        ("ahb2rst", 0x2c, 0),
        ("ahb3rst", 0x30, 20),
        ("apb1rst", 0x38, 21),
        ("apb1rstb", 0x3c, 0),
        ("apb2rst", 0x40, 14),
        ("apb3rst", wb::APB3RSTR, 0),
        ("c2ahb1en", 0x148, 9),
        ("c2ahb2en", 0x14c, 0),
        ("c2ahb3en", wb::C2AHB3ENR, 20),
        ("c2apb1en", 0x158, 21),
        ("c2apb1enb", 0x15c, 0),
        ("c2apb2en", 0x160, 14),
        ("c2apb3en", 0x164, 0),
    ] {
        let pin = format!("{bank}{bit}");
        let (_w, source, probe) = probe();
        Device::connect(&rcc, &pin, source).unwrap_or_else(|e| panic!("{pin}: {e}"));
        let reset = peek(&rcc, reg);
        poke(&rcc, reg, 0);
        assert!(!probe.is_high(), "{pin} low with its bit clear");
        assert_eq!(rcc.gate(bank, bit), Some(false));
        poke(&rcc, reg, 1 << bit);
        assert!(probe.is_high(), "{pin} follows its bit");
        assert_eq!(rcc.gate(bank, bit), Some(true));
        poke(&rcc, reg, reset);
    }

    // HSEM and FLASH are clocked out of reset, for both CPUs, and so is the
    // RTC's APB interface; IPCC is not.
    for pin in [
        "ahb3en19",
        "ahb3en25",
        "c2ahb3en19",
        "c2ahb3en25",
        "apb1en10",
    ] {
        let (_w, source, probe) = probe();
        Device::connect(&rcc, pin, source).unwrap();
        assert!(probe.is_high(), "{pin} is on out of reset");
    }
    let (_w, source, ipcc) = probe();
    Device::connect(&rcc, "ahb3en20", source).unwrap();
    assert!(!ipcc.is_high(), "IPCC is not");

    // CPU2's banks are a WB's, and nobody else has them.
    for other in [f4(), l4(), u5::rcc()] {
        let (_w, source, _p) = probe();
        assert!(Device::connect(&other, "c2ahb3en19", source).is_err());
    }
    // A WB has no APB3 enable word and no second AHB2 word.
    for pin in ["apb3en0", "ahb2enb0"] {
        let (_w, source, _p) = probe();
        assert!(Device::connect(&rcc, pin, source).is_err(), "{pin}");
    }
    let layout = Variant::WB.layout();
    assert_ne!(
        parse_bank_pin(layout, "c2ahb1en3"),
        parse_bank_pin(layout, "ahb1en3")
    );
    assert_ne!(
        parse_bank_pin(layout, "c2apb1en21"),
        parse_bank_pin(layout, "c2apb1enb1")
    );
    let schema = schema();
    for pin in ["c2ahb1en0", "c2ahb3en31", "c2apb1enb0", "c2apb3en1"] {
        assert!(schema.port_named(pin).is_some(), "{pin} is declared");
    }
}

#[test]
fn the_wb_smps_clock_follows_smpsen_the_hse_and_smpssel() {
    // RM0434 §6.4.9, rule by rule.
    let rcc = wb::rcc();
    // "Whenever the SMPS step-down converter is disabled in PWR_CR5.SMPSEN,
    // no clock is used" — and nothing drives `smpsen` yet.
    assert_eq!(peek(&rcc, wb::SMPSCR), 0x301);
    poke(&rcc, wb::SMPSCR, 0x10);
    assert_eq!(peek(&rcc, wb::SMPSCR), 0x310, "SMPSDIV kept, SWS = none");

    let src = WireId::new(1);
    let pin = Device::sink(&rcc, SMPSEN_PIN, &[src]).expect("a WB has `smpsen`");
    pin.sink.set_level(src, pin.line, Level::High);
    // HSI selected while the HSI is off: no clock.
    assert_eq!(peek(&rcc, wb::SMPSCR), 0x310);
    wb::start(&rcc, wb::CR_HSION, wb::CR_HSIRDY);
    assert_eq!(peek(&rcc, wb::SMPSCR), 0x010, "HSI16");
    // MSI is running from reset.
    poke(&rcc, wb::SMPSCR, 0x01);
    assert_eq!(peek(&rcc, wb::SMPSCR), 0x101, "MSI");
    // The status is the hardware's.
    poke(&rcc, wb::SMPSCR, 0x201);
    assert_eq!(peek(&rcc, wb::SMPSCR), 0x101);
    // The reserved selection is no clock.
    poke(&rcc, wb::SMPSCR, 0x03);
    assert_eq!(peek(&rcc, wb::SMPSCR), 0x303);
    // "Whenever the HSE is active the HSE is used regardless of the settings
    // in SMPSSEL."
    wb::start(&rcc, wb::CR_HSEON, wb::CR_HSERDY);
    assert_eq!(peek(&rcc, wb::SMPSCR), 0x203);
    poke(&rcc, wb::SMPSCR, 0x01);
    assert_eq!(peek(&rcc, wb::SMPSCR), 0x201);
    // The SMPS switched off again: no clock, whatever is running.
    pin.sink.set_level(src, pin.line, Level::Low);
    assert_eq!(peek(&rcc, wb::SMPSCR), 0x301);

    // `smpsen` is a WB's pin.
    assert!(Device::sink(&l4(), SMPSEN_PIN, &[src]).is_none());
    assert_eq!(
        schema().port_named(SMPSEN_PIN).map(|p| p.dir),
        Some(PortDir::In)
    );
}

#[test]
fn the_wb_hsecr_takes_the_key_for_one_write() {
    let rcc = wb::rcc();
    poke(&rcc, wb::HSECR, 0x2a << 8);
    assert_eq!(peek(&rcc, wb::HSECR), 0x30, "locked: dropped");
    poke(&rcc, wb::HSECR, 0xcafe_cafe);
    assert_eq!(peek(&rcc, wb::HSECR), 0x31, "UNLOCKED");
    // `LL_RCC_HSE_SetCapacitorTuning`'s read-modify-write.
    poke(
        &rcc,
        wb::HSECR,
        (peek(&rcc, wb::HSECR) & !0x3f00) | (0x2a << 8),
    );
    assert_eq!(peek(&rcc, wb::HSECR), (0x2a << 8) | 0x30, "landed, locked");
    poke(&rcc, wb::HSECR, 0);
    assert_eq!(peek(&rcc, wb::HSECR), (0x2a << 8) | 0x30, "locked again");
}

#[test]
fn the_wb_csr_holds_the_radio_reset_and_wakeup_clock() {
    let rcc = wb::rcc();
    // `RFWKPSEL` = HSE ÷ 1024 and `LSI2TRIM` are storage.
    poke(&rcc, wb::CSR, (0b11 << 14) | (0x5 << 8));
    assert_eq!(peek(&rcc, wb::CSR), 0x0c00_0000 | (0b11 << 14) | (0x5 << 8));
    // `RFRSTS` cannot be written; it is `APB3RSTR.RFRST`.
    poke(&rcc, wb::CSR, peek(&rcc, wb::CSR) | (1 << 16));
    assert_eq!(peek(&rcc, wb::CSR) & (1 << 16), 0);
    poke(&rcc, wb::APB3RSTR, 1);
    assert_ne!(peek(&rcc, wb::CSR) & (1 << 16), 0, "the radio is held");
    poke(&rcc, wb::APB3RSTR, 0);
    assert_eq!(peek(&rcc, wb::CSR) & (1 << 16), 0, "and released");
}

#[test]
fn the_wb_reset_flags_and_rmvf() {
    let rcc = wb::rcc();
    assert!(Device::sink(&rcc, "fwrst", &[WireId::new(1)]).is_none());
    assert!(Device::sink(&rcc, "porrst", &[WireId::new(1)]).is_none());
    let src = WireId::new(1);
    for (pin, bit) in [
        ("oblrst", 25),
        ("sftrst", 28),
        ("iwdgrst", 29),
        ("wwdgrst", 30),
        ("lpwrrst", 31),
    ] {
        let sink = Device::sink(&rcc, pin, &[src]).expect("a reset cause");
        sink.sink.set_level(src, sink.line, Level::High);
        assert_ne!(peek(&rcc, wb::CSR) & (1 << bit), 0, "{pin}");
    }
    poke(
        &rcc,
        wb::CSR,
        peek(&rcc, wb::CSR) | (1 << 23) | (0b01 << 14),
    );
    assert_eq!(
        peek(&rcc, wb::CSR),
        0b01 << 14,
        "every flag gone, RFWKPSEL kept"
    );
}

#[test]
fn a_wb_snapshot_round_trips_to_identical_state() {
    let saved = wb::rcc();
    saved.set_dbp(true);
    wb::start(&saved, wb::CR_HSEON, wb::CR_HSERDY);
    poke(&saved, wb::PLLCFGR, wb::pllcfgr(3, 2, 8, 2, 2));
    wb::start(&saved, wb::CR_PLLON, wb::CR_PLLRDY);
    wb::clock_config(&saved, 0, 0x8, 0, 0b11);
    poke(&saved, 0x15c, 1);
    poke(&saved, wb::HSECR, 0xcafe_cafe);
    // Mid-transition: LSI2 and HSI48 are starting and C2HPREF is clear.
    poke(&saved, wb::CSR, 1 << 2);
    poke(&saved, wb::CRRCR, 1);
    poke(&saved, wb::EXTCFGR, 0x9 << 4);
    assert_eq!(peek(&saved, wb::EXTCFGR) & wb::C2HPREF, 0);

    let mut shape = MachineShape::new();
    shape.add_device("rcc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("rcc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = wb::rcc();
    restored.set_dbp(true);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("rcc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    let words = Variant::WB.register_bytes() / 4;
    let before: Vec<u32> = (0..words).map(|i| peek_debug(&saved, i * 4)).collect();
    let after: Vec<u32> = (0..words).map(|i| peek_debug(&restored, i * 4)).collect();
    assert_eq!(before, after);
    let held = *saved.regs.state.lock();
    assert_eq!(held, *restored.regs.state.lock(), "deadlines and all");
    assert_eq!(
        Device::next_event_tick(&saved),
        Device::next_event_tick(&restored)
    );
    for out in [ClockOutput::SYSCLK, ClockOutput::HCLK2, ClockOutput::HCLK4] {
        assert_eq!(
            saved.clocks().rate(out),
            restored.clocks().rate(out),
            "{out}"
        );
    }
    assert_eq!(
        restored.clocks().rate(ClockOutput::HCLK2),
        Rational::integer(16_000_000)
    );
    // The pending work completes on the other side, and the key survived.
    tick(&restored, DELAY);
    assert_ne!(peek(&restored, wb::EXTCFGR) & wb::C2HPREF, 0);
    assert_ne!(peek(&restored, wb::CSR) & (1 << 3), 0);
    assert_ne!(peek(&restored, wb::CRRCR) & (1 << 1), 0);
    poke(&restored, wb::HSECR, 0x2a << 8);
    assert_eq!(peek(&restored, wb::HSECR), 0x2a << 8);
}

#[test]
fn the_wb_drives_cpu2_s_clock_domain_against_sysclk() {
    let rcc = Rcc::with_outputs(
        Variant::WB,
        Frequencies {
            hse: 32_000_000,
            ..Frequencies::default()
        },
        DELAY,
        alloc::vec![
            (ClockOutput::SYSCLK, String::from("sysclk")),
            (ClockOutput::HCLK2, String::from("hclk2")),
            (ClockOutput::HCLK4, String::from("hclk4")),
        ],
    );
    let mut forest = crate::core::clock::ClockForest::new();
    let hse = forest
        .add_oscillator("hse", Rational::integer(32_000_000))
        .unwrap();
    let sys = forest.add_domain("sysclk", hse, 1, 8).unwrap();
    let c2 = forest.add_domain("hclk2", sys, 1, 1).unwrap();
    let shd = forest.add_domain("hclk4", sys, 1, 1).unwrap();
    *rcc.regs.domains.lock() = alloc::vec![
        (ClockOutput::SYSCLK, sys),
        (ClockOutput::HCLK2, c2),
        (ClockOutput::HCLK4, shd),
    ];
    let control = Arc::new(ClockControl::new());
    Device::attach_clock_control(&rcc, Arc::clone(&control));
    let batch = control.take();
    assert_eq!(batch.len(), 3);
    assert_eq!(batch[0].ratio(), Rational::new(1, 8).unwrap(), "4 MHz MSI");

    poke(&rcc, wb::EXTCFGR, (0x8 << 4) | 0x1);
    let batch = control.take();
    let of = |domain| {
        batch
            .iter()
            .find(|r| r.domain == domain)
            .expect("a request")
            .ratio()
    };
    assert_eq!(of(c2), Rational::new(1, 2).unwrap(), "CPU2: SYSCLK ÷ 2");
    assert_eq!(of(shd), Rational::new(1, 3).unwrap(), "the flash: ÷ 3");
}

#[test]
fn the_wb_variant_is_a_property() {
    let props = Props::new()
        .with("variant", Value::from("wb"))
        .with("hse", Value::from(32_000_000u64))
        .with("hclk2", Value::from("cpu2clk"))
        .with("hclk4", Value::from("flashclk"));
    let rcc = Rcc::new(&props).unwrap();
    assert_eq!(rcc.variant(), Variant::WB);
    assert_eq!(
        Device::region(&rcc, "").map(|r| r.len()),
        Some(0x188),
        "through C2APB3SMENR"
    );
    assert_eq!(rcc.regs.named.len(), 2);
}

// ---------------------------------------------------------------------------
// The reset controller
// ---------------------------------------------------------------------------

/// RM0434 §6.1.2: every internal source resets the part through the NRST
/// pad, so its flag never comes alone.
#[test]
fn every_reset_cause_latches_pinrstf_with_its_own_flag() {
    let src = WireId::new(1);
    for (pin, bit) in [("sftrst", 28), ("iwdgrst", 29), ("wwdgrst", 30)] {
        let rcc = wb::rcc();
        // Out of reset `CSR` reads BORRSTF | PINRSTF; firmware clears them.
        poke(&rcc, wb::CSR, 1 << 23);
        assert_eq!(peek(&rcc, wb::CSR) & 0xff00_0000, 0);
        let sink = Device::sink(&rcc, pin, &[src]).expect("a reset cause");
        sink.sink.set_level(src, sink.line, Level::High);
        sink.sink.set_level(src, sink.line, Level::Low);
        assert_eq!(
            peek(&rcc, wb::CSR) & 0xff00_0000,
            1 << bit | 1 << 26,
            "{pin}: its flag and PINRSTF"
        );
        // The system reset that follows keeps the record of why.
        Device::reset(&rcc, ResetKind::Warm);
        assert_eq!(peek(&rcc, wb::CSR) & 0xff00_0000, 1 << bit | 1 << 26);
    }
}

#[test]
fn with_system_reset_a_cause_resets_the_machine_once_an_edge() {
    use crate::core::device::MachineReset;
    let props = Props::new()
        .with("variant", Value::from("wb"))
        .with("system-reset", Value::from(true));
    let rcc = Rcc::new(&props).expect("the property is known");
    let machine = Arc::new(MachineReset::default());
    *rcc.regs.machine.lock() = Some(Arc::clone(&machine));
    let src = WireId::new(1);
    let sink = Device::sink(&rcc, "sftrst", &[src]).expect("sftrst");
    sink.sink.set_level(src, sink.line, Level::Low);
    assert_eq!(machine.take(), None, "low is quiet");
    sink.sink.set_level(src, sink.line, Level::High);
    assert_eq!(
        machine.take(),
        Some(ResetKind::Warm),
        "the rising edge asks"
    );
    sink.sink.set_level(src, sink.line, Level::High);
    assert_eq!(machine.take(), None, "holding it high asks once");
    assert_ne!(peek(&rcc, wb::CSR) & (1 << 28), 0, "and SFTRSTF is latched");
}

/// RM0434 §6.4.31: the flags are "reset … by POR only". A brown-out is the
/// supply returning, so it leaves the register's reset value and nothing an
/// earlier reset recorded — what firmware reads after leaving Shutdown.
#[test]
fn a_brown_out_leaves_borrstf_and_pinrstf_alone() {
    let rcc = wb::rcc();
    let src = WireId::new(1);
    let sft = Device::sink(&rcc, "sftrst", &[src]).expect("sftrst");
    sft.sink.set_level(src, sft.line, Level::High);
    sft.sink.set_level(src, sft.line, Level::Low);
    assert_eq!(peek(&rcc, wb::CSR) >> 24, 0x1c, "BOR | PIN | SFT");
    let bor = Device::sink(&rcc, "borrst", &[WireId::new(2)]).expect("borrst");
    bor.sink.set_level(WireId::new(2), bor.line, Level::High);
    bor.sink.set_level(WireId::new(2), bor.line, Level::Low);
    assert_eq!(peek(&rcc, wb::CSR) >> 24, 0x0c, "BORRSTF | PINRSTF");
    // And the wake reset that follows keeps it.
    Device::reset(&rcc, ResetKind::Wake);
    assert_eq!(peek(&rcc, wb::CSR) >> 24, 0x0c);
}

// ---------------------------------------------------------------------------
// The C0 (RM0490 §6.4; `RCC_*` in ST CMSIS `stm32c011xx.h`)
// ---------------------------------------------------------------------------

mod c0 {
    use super::*;

    pub(super) const CR: u64 = 0x00;
    pub(super) const CFGR: u64 = 0x08;
    pub(super) const CIER: u64 = 0x18;
    pub(super) const CIFR: u64 = 0x1c;
    pub(super) const CICR: u64 = 0x20;
    pub(super) const IOPENR: u64 = 0x34;
    pub(super) const APBENR2: u64 = 0x40;
    pub(super) const CSR1: u64 = 0x5c;
    pub(super) const CSR2: u64 = 0x60;

    pub(super) const CR_HSEON: u32 = 1 << 16;
    pub(super) const CR_HSERDY: u32 = 1 << 17;

    /// A C0 as the board builds it: no HSE fitted, the 48 MHz RC.
    pub(super) fn rcc() -> Rcc {
        Rcc::with_config(
            Variant::C0,
            Frequencies {
                hse: 0,
                hsi: 48_000_000,
                ..Frequencies::default()
            },
            DELAY,
        )
    }
}

#[test]
fn a_c0_boots_on_hsisys_at_12mhz() {
    let rcc = c0::rcc();
    for (name, reg, value) in [
        // RM0490 §6.4.1: "Power-on reset value: 0x0000 1540".
        ("CR", c0::CR, 0x0000_1540),
        ("ICSCR", 0x04, 0x0000_4000),
        ("CFGR", c0::CFGR, 0),
        ("AHBENR", 0x38, 0x0000_0100),
        ("IOPSMENR", 0x44, 0x0000_002f),
        ("AHBSMENR", 0x48, 0x0000_1301),
        ("APBSMENR1", 0x4c, 0x186f_7c03),
        ("APBSMENR2", 0x50, 0x0017_d801),
        ("CSR2", c0::CSR2, 0x0c00_0000),
    ] {
        assert_eq!(peek(&rcc, reg), value, "{name}");
    }
    let clocks = rcc.clocks();
    for out in [
        ClockOutput::SYSCLK,
        ClockOutput::HCLK,
        ClockOutput::PCLK1,
        ClockOutput::PCLK2,
        ClockOutput::TIMCLK1,
        ClockOutput::TIMCLK2,
    ] {
        assert_eq!(clocks.rate(out), Rational::integer(12_000_000), "{out}");
    }
    assert_eq!(
        Device::region(&rcc, "").map(|r| r.len()),
        Some(0x64),
        "through CSR2"
    );
}

#[test]
fn the_c0_hsidiv_and_one_apb_prescaler_set_the_tree() {
    let rcc = c0::rcc();
    // HSIDIV = 000: 48 MHz. HPRE = 1000 (÷2), PPRE = 100 (÷2).
    poke(&rcc, c0::CR, 0x0000_0140);
    poke(&rcc, c0::CFGR, (0x8 << 8) | (0x4 << 12));
    let clocks = rcc.clocks();
    assert_eq!(
        clocks.rate(ClockOutput::SYSCLK),
        Rational::integer(48_000_000)
    );
    assert_eq!(
        clocks.rate(ClockOutput::HCLK),
        Rational::integer(24_000_000)
    );
    for out in [ClockOutput::PCLK1, ClockOutput::PCLK2] {
        assert_eq!(clocks.rate(out), Rational::integer(12_000_000), "{out}");
    }
    // The timers count PCLK doubled when the APB is divided (RM0490 §6.2).
    for out in [ClockOutput::TIMCLK1, ClockOutput::TIMCLK2] {
        assert_eq!(clocks.rate(out), Rational::integer(24_000_000), "{out}");
    }
    assert!(clocks.rate(ClockOutput::PLL48).is_zero(), "no PLL on a C0");
}

#[test]
fn a_c0_switch_moves_sws_at_bits_5_to_3() {
    let rcc = c0::rcc();
    // LSI is off, so `SW = 011` is refused and `SW` keeps 000.
    poke(&rcc, c0::CFGR, 0b011);
    assert_eq!(peek(&rcc, c0::CFGR) & 0x3f, 0);
    // Start the LSI (`CSR2.LSION`), then switch: `SWS` follows a tick later.
    poke(&rcc, c0::CSR2, 1);
    tick(&rcc, DELAY);
    assert_ne!(peek(&rcc, c0::CSR2) & 0b10, 0, "LSIRDY");
    poke(&rcc, c0::CFGR, 0b011);
    tick(&rcc, 1);
    assert_eq!(peek(&rcc, c0::CFGR) & 0x3f, 0b011_011, "SWS = SW = LSI");
    assert_eq!(
        rcc.clocks().rate(ClockOutput::SYSCLK),
        Rational::integer(32_000)
    );
    // A write cannot set `SWS` itself, and 010 (the C071's HSIUSB48) is
    // reserved here.
    poke(&rcc, c0::CFGR, 0b111_010);
    assert_eq!(peek(&rcc, c0::CFGR) & 0x3f, 0b011_011);
}

#[test]
fn a_c0_with_no_crystal_never_readies_its_hse() {
    let rcc = c0::rcc();
    poke(&rcc, c0::CIER, 1 << 4);
    poke(&rcc, c0::CR, 0x1540 | c0::CR_HSEON);
    tick(&rcc, 10 * DELAY);
    assert_eq!(peek(&rcc, c0::CR) & c0::CR_HSERDY, 0);
    poke(&rcc, c0::CFGR, 0b001);
    assert_eq!(peek(&rcc, c0::CFGR) & 0x7, 0, "HSE refused");
    // With a crystal it comes, and raises `HSERDYF` (bit 4) under its enable.
    let fitted = Rcc::with_config(
        Variant::C0,
        Frequencies {
            hse: 24_000_000,
            hsi: 48_000_000,
            ..Frequencies::default()
        },
        DELAY,
    );
    poke(&fitted, c0::CIER, 1 << 4);
    poke(&fitted, c0::CR, 0x1540 | c0::CR_HSEON);
    tick(&fitted, DELAY);
    assert_ne!(peek(&fitted, c0::CR) & c0::CR_HSERDY, 0);
    assert_eq!(peek(&fitted, c0::CIFR), 1 << 4);
    poke(&fitted, c0::CICR, 1 << 4);
    assert_eq!(peek(&fitted, c0::CIFR), 0);
}

#[test]
fn the_c0_gate_banks_are_where_the_header_puts_them() {
    let rcc = c0::rcc();
    for (bank, reg, bit) in [
        ("iopen", c0::IOPENR, 0),
        ("ahb1en", 0x38, 12),
        ("apb1en", 0x3c, 21),
        ("apb2en", c0::APBENR2, 14),
        ("ioprst", 0x24, 5),
        ("ahb1rst", 0x28, 0),
        ("apb1rst", 0x2c, 1),
        ("apb2rst", 0x30, 11),
    ] {
        let pin = format!("{bank}{bit}");
        let (_w, source, probe) = probe();
        Device::connect(&rcc, &pin, source).unwrap_or_else(|e| panic!("{pin}: {e}"));
        poke(&rcc, reg, 0);
        assert!(!probe.is_high(), "{pin} low with its bit clear");
        poke(&rcc, reg, 1 << bit);
        assert!(probe.is_high(), "{pin} follows its bit");
    }
    let (_w, source, _probe) = probe();
    assert!(
        Device::connect(&rcc, "apb1enb0", source).is_err(),
        "a C0 has no second APB1 word"
    );
}

#[test]
fn the_c0_rtc_and_lse_live_in_csr1() {
    let rcc = c0::rcc();
    let (_w, source, rtcen) = probe();
    Device::connect(&rcc, RTCEN_PIN, source).unwrap();
    // LSEON, then RTCSEL = LSE and RTCEN.
    poke(&rcc, c0::CSR1, 1);
    tick(&rcc, DELAY);
    assert_ne!(peek(&rcc, c0::CSR1) & 0b10, 0, "LSERDY");
    poke(&rcc, c0::CSR1, 1 | (1 << 8) | (1 << 15));
    assert!(rtcen.is_high());
    assert_eq!(
        rcc.clocks().rate(ClockOutput::RTCCLK),
        Rational::integer(32_768)
    );
}

#[test]
fn the_c0_reset_flags_and_rmvf() {
    let rcc = c0::rcc();
    let src = WireId::new(1);
    let sft = Device::sink(&rcc, "sftrst", &[src]).expect("sftrst");
    sft.sink.set_level(src, sft.line, Level::High);
    assert_eq!(peek(&rcc, c0::CSR2) >> 24, 0x1c, "PWR | PIN | SFT");
    assert!(Device::sink(&rcc, "fwrst", &[src]).is_none(), "no firewall");
    poke(&rcc, c0::CSR2, 1 << 23);
    assert_eq!(peek(&rcc, c0::CSR2) >> 24, 0, "RMVF clears them all");
}

#[test]
fn a_c0_snapshot_round_trips_to_identical_state() {
    let saved = c0::rcc();
    poke(&saved, c0::CR, 0x0000_0940);
    poke(&saved, c0::CFGR, 0x9 << 8);
    poke(&saved, c0::IOPENR, 0x23);
    // Mid-transition: the LSI is starting.
    poke(&saved, c0::CSR2, 1);

    let mut shape = MachineShape::new();
    shape.add_device("rcc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("rcc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = c0::rcc();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("rcc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    let words = Variant::C0.register_bytes() / 4;
    let before: Vec<u32> = (0..words).map(|i| peek_debug(&saved, i * 4)).collect();
    let after: Vec<u32> = (0..words).map(|i| peek_debug(&restored, i * 4)).collect();
    assert_eq!(before, after);
    let held = *saved.regs.state.lock();
    assert_eq!(held, *restored.regs.state.lock());
    assert_eq!(
        restored.clocks().rate(ClockOutput::HCLK),
        Rational::integer(6_000_000),
        "HSIDIV ÷2, HPRE ÷4"
    );
    tick(&restored, DELAY);
    assert_ne!(peek(&restored, c0::CSR2) & 0b10, 0, "the LSI still arrives");
}

#[test]
fn the_c0_drives_its_domains_against_the_48mhz_rc() {
    let rcc = Rcc::with_outputs(
        Variant::C0,
        Frequencies {
            hse: 0,
            hsi: 48_000_000,
            ..Frequencies::default()
        },
        DELAY,
        alloc::vec![(ClockOutput::SYSCLK, String::from("sysclk"))],
    );
    let mut forest = crate::core::clock::ClockForest::new();
    let hsi = forest
        .add_oscillator("hsi48", Rational::integer(48_000_000))
        .unwrap();
    let sys = forest.add_domain("sysclk", hsi, 1, 4).unwrap();
    *rcc.regs.domains.lock() = alloc::vec![(ClockOutput::SYSCLK, sys)];
    let control = Arc::new(ClockControl::new());
    Device::attach_clock_control(&rcc, Arc::clone(&control));
    let batch = control.take();
    assert_eq!(batch[0].ratio(), Rational::new(1, 4).unwrap(), "12 MHz");
    poke(&rcc, c0::CR, 0x0000_0140);
    let batch = control.take();
    assert_eq!(batch[0].ratio(), Rational::integer(1), "48 MHz");
}

#[test]
fn an_rcc_output_may_be_a_link() {
    // What a `template` writes: `sysclk = sysclk`, resolved to the
    // instance's own object and handed over as a link.
    let props = Props::new()
        .with("variant", Value::from("c0"))
        .with("hsi", Value::from(48_000_000u64))
        .with(
            "sysclk",
            Value::Link(crate::core::props::Link::new("main.sysclk").unwrap()),
        )
        .with("hclk", Value::from("hclk"));
    let rcc = Rcc::new(&props).unwrap();
    assert_eq!(rcc.variant(), Variant::C0);
    assert_eq!(
        rcc.regs.named,
        alloc::vec![
            (ClockOutput::SYSCLK, String::from("main.sysclk")),
            (ClockOutput::HCLK, String::from("hclk")),
        ]
    );
}

// -- the H7 (RM0433 §8.7; `stm32h743xx.h`) ------------------------------------

mod h7 {
    use super::*;

    pub(super) const CR: u64 = 0x00;
    pub(super) const CFGR: u64 = 0x10;
    pub(super) const D1CFGR: u64 = 0x18;
    pub(super) const D2CFGR: u64 = 0x1c;
    pub(super) const D3CFGR: u64 = 0x20;
    pub(super) const PLLCKSELR: u64 = 0x28;
    pub(super) const PLLCFGR: u64 = 0x2c;
    pub(super) const PLL1DIVR: u64 = 0x30;
    pub(super) const PLL1FRACR: u64 = 0x34;
    pub(super) const CIER: u64 = 0x60;
    pub(super) const CIFR: u64 = 0x64;
    pub(super) const RSR: u64 = 0xd0;
    pub(super) const AHB4ENR: u64 = 0xe0;
    pub(super) const C1_AHB4ENR: u64 = 0x140;

    pub(super) fn rcc() -> Rcc {
        Rcc::with_config(
            Variant::H7,
            Frequencies {
                hsi: 64_000_000,
                ..Frequencies::default()
            },
            DELAY,
        )
    }

    pub(super) fn hz(rcc: &Rcc, out: ClockOutput) -> Rational {
        rcc.clocks().rate(out)
    }

    /// Switch `on` on and wait for `rdy`.
    pub(super) fn start(rcc: &Rcc, on: u32, rdy: u32) {
        poke(rcc, CR, peek(rcc, CR) | on);
        tick(rcc, DELAY);
        assert_ne!(peek(rcc, CR) & rdy, 0, "{rdy:#x} came true");
    }

    /// What `SystemClock_Config` for a NUCLEO-H743ZI2 does at 480 MHz: the
    /// 8 MHz HSE, PLL1 M = 1, N = 120, P = 2, Q = 4 — a 960 MHz VCO —
    /// D1CPRE /1, HPRE /2, every APB /2, then SW = PLL1.
    pub(super) fn pll_480(rcc: &Rcc) {
        start(rcc, 1 << 16, 1 << 17);
        poke(rcc, PLLCKSELR, (1 << 4) | 0b10);
        // DIVP1EN, DIVQ1EN, DIVR1EN; RGE = 3 (8–16 MHz input), wide VCO.
        poke(rcc, PLLCFGR, (0b111 << 16) | (0b11 << 2));
        poke(rcc, PLL1DIVR, (1 << 24) | (3 << 16) | (1 << 9) | 119);
        start(rcc, 1 << 24, 1 << 25);
        poke(rcc, D1CFGR, (0b100 << 4) | 0b1000);
        poke(rcc, D2CFGR, (0b100 << 8) | (0b100 << 4));
        poke(rcc, D3CFGR, 0b100 << 4);
        poke(rcc, CFGR, 3);
        tick(rcc, 1);
    }
}

#[test]
fn an_h7_boots_on_the_64_mhz_hsi_with_both_domains_clocked() {
    let rcc = h7::rcc();
    // HSION, HSIRDY, HSIDIVF, D1CKRDY, D2CKRDY.
    assert_eq!(peek(&rcc, h7::CR), 0xc025);
    assert_eq!(peek(&rcc, h7::PLLCKSELR), 0x0202_0200);
    assert_eq!(peek(&rcc, h7::PLL1DIVR), 0x0101_0280);
    assert_eq!(peek(&rcc, h7::RSR), 0x00fe_0000, "RM0433 Table 65");
    for out in [
        ClockOutput::SYSCLK,
        ClockOutput::CPUCLK,
        ClockOutput::HCLK,
        ClockOutput::PCLK1,
        ClockOutput::PCLK2,
        ClockOutput::PCLK3,
        ClockOutput::PCLK4,
        ClockOutput::TIMCLK1,
    ] {
        assert_eq!(h7::hz(&rcc, out), Rational::integer(64_000_000), "{out}");
    }
    // The domain-ready bits are the hardware's.
    poke(&rcc, h7::CR, 1);
    assert_eq!(peek(&rcc, h7::CR) & 0xc000, 0xc000);
}

#[test]
fn an_h7_runs_the_hal_pll_sequence_to_480_mhz() {
    let rcc = h7::rcc();
    h7::pll_480(&rcc);
    assert_eq!((peek(&rcc, h7::CFGR) >> 3) & 0b111, 3, "SWS: PLL1");
    let mhz = |n: u64| Rational::integer(n * 1_000_000);
    assert_eq!(h7::hz(&rcc, ClockOutput::SYSCLK), mhz(480));
    assert_eq!(h7::hz(&rcc, ClockOutput::CPUCLK), mhz(480));
    assert_eq!(h7::hz(&rcc, ClockOutput::HCLK), mhz(240));
    for out in [
        ClockOutput::PCLK1,
        ClockOutput::PCLK2,
        ClockOutput::PCLK3,
        ClockOutput::PCLK4,
    ] {
        assert_eq!(h7::hz(&rcc, out), mhz(120), "{out}");
    }
    // D2PPREx /2 and TIMPRE clear: the timers run at HCLK.
    assert_eq!(h7::hz(&rcc, ClockOutput::TIMCLK1), mhz(240));
    assert_eq!(h7::hz(&rcc, ClockOutput::PLL48), mhz(240), "VCO / Q");
    // The fraction adds 1/8192 of the reference per step, exactly.
    poke(&rcc, h7::PLL1FRACR, 4096 << 3);
    poke(&rcc, h7::PLLCFGR, peek(&rcc, h7::PLLCFGR) | 1);
    assert_eq!(
        h7::hz(&rcc, ClockOutput::SYSCLK),
        Rational::integer(482_000_000)
    );
}

#[test]
fn an_h7_usart_kernel_clocks_follow_their_selectors() {
    // `D2CCIP2R` and `D3CCIPR` (RM0433 §8.7): out of reset each USART kernel
    // clock is its bus clock.
    const D2CCIP2R: u64 = 0x54;
    const D3CCIPR: u64 = 0x58;
    const PLL2DIVR: u64 = 0x38;
    const BDCR: u64 = 0x70;
    let rcc = h7::rcc();
    h7::pll_480(&rcc);
    let mhz = |n: u64| Rational::integer(n * 1_000_000);
    assert_eq!(h7::hz(&rcc, ClockOutput::USART234578), mhz(120), "pclk1");
    assert_eq!(h7::hz(&rcc, ClockOutput::USART16), mhz(120), "pclk2");
    assert_eq!(h7::hz(&rcc, ClockOutput::LPUART1), mhz(120), "pclk4");
    // APB1 alone to /4: only the USART2-8 clock follows it.
    poke(&rcc, h7::D2CFGR, (0b100 << 8) | (0b101 << 4));
    assert_eq!(h7::hz(&rcc, ClockOutput::USART234578), mhz(60));
    assert_eq!(h7::hz(&rcc, ClockOutput::USART16), mhz(120));

    // USART234578SEL = 011, hsi_ker_ck: the 64 MHz HSI, which the PLL
    // switch left running.
    poke(&rcc, D2CCIP2R, 0b011);
    assert_eq!(h7::hz(&rcc, ClockOutput::USART234578), mhz(64));
    // USART16SEL = 100, csi_ker_ck: nothing until the CSI is ready.
    poke(&rcc, D2CCIP2R, 0b100 << 3);
    assert_eq!(h7::hz(&rcc, ClockOutput::USART16), Rational::integer(0));
    assert_eq!(
        h7::hz(&rcc, ClockOutput::USART234578),
        mhz(60),
        "back to pclk1"
    );
    h7::start(&rcc, 1 << 7, 1 << 8);
    assert_eq!(h7::hz(&rcc, ClockOutput::USART16), mhz(4));

    // USART16SEL = 001, pll2_q_ck: DIVM2 = 4 off the 8 MHz HSE, N = 200,
    // Q = 5 — an 80 MHz Q from a 400 MHz VCO, once PLL2 is ready and
    // DIVQ2EN (20) stands.
    poke(&rcc, D2CCIP2R, 0b001 << 3);
    poke(&rcc, h7::PLLCKSELR, (4 << 12) | (1 << 4) | 0b10);
    poke(&rcc, PLL2DIVR, (4 << 16) | 199);
    assert_eq!(
        h7::hz(&rcc, ClockOutput::USART16),
        Rational::integer(0),
        "PLL2 off"
    );
    h7::start(&rcc, 1 << 26, 1 << 27);
    assert_eq!(
        h7::hz(&rcc, ClockOutput::USART16),
        Rational::integer(0),
        "DIVQ2EN clear"
    );
    poke(&rcc, h7::PLLCFGR, peek(&rcc, h7::PLLCFGR) | (1 << 20));
    assert_eq!(h7::hz(&rcc, ClockOutput::USART16), mhz(80));
    assert_eq!(
        h7::hz(&rcc, ClockOutput::SYSCLK),
        mhz(480),
        "PLL1 untouched"
    );

    // LPUART1SEL = 101, lse_ck, once LSERDY.
    poke(&rcc, D3CCIPR, 0b101);
    assert_eq!(h7::hz(&rcc, ClockOutput::LPUART1), Rational::integer(0));
    poke(&rcc, BDCR, 1);
    tick(&rcc, DELAY);
    assert_eq!(
        h7::hz(&rcc, ClockOutput::LPUART1),
        Rational::integer(32_768)
    );
    // A reserved encoding gives nothing.
    poke(&rcc, D3CCIPR, 0b110);
    assert_eq!(h7::hz(&rcc, ClockOutput::LPUART1), Rational::integer(0));
}

#[test]
fn an_h7_timer_clock_follows_timpre() {
    let rcc = h7::rcc();
    // D2PPRE1 /4: HCLK / 4 = 16 MHz on APB1, the timers at 2 × that …
    poke(&rcc, h7::D2CFGR, 0b101 << 4);
    let mhz = |n: u64| Rational::integer(n * 1_000_000);
    assert_eq!(h7::hz(&rcc, ClockOutput::PCLK1), mhz(16));
    assert_eq!(h7::hz(&rcc, ClockOutput::TIMCLK1), mhz(32));
    // … and with TIMPRE, HCLK itself up to /4.
    poke(&rcc, h7::CFGR, 1 << 15);
    assert_eq!(h7::hz(&rcc, ClockOutput::TIMCLK1), mhz(64));
    // /8 with TIMPRE: 4 × PCLK1.
    poke(&rcc, h7::D2CFGR, 0b110 << 4);
    assert_eq!(h7::hz(&rcc, ClockOutput::TIMCLK1), mhz(32));
}

#[test]
fn an_h7_hsi_divider_answers_with_hsidivf() {
    let rcc = h7::rcc();
    poke(&rcc, h7::CR, peek(&rcc, h7::CR) | (0b01 << 3));
    assert_eq!(peek(&rcc, h7::CR) & (1 << 5), 0, "HSIDIVF clears at once");
    tick(&rcc, 1);
    assert_ne!(peek(&rcc, h7::CR) & (1 << 5), 0, "and comes back");
    assert_eq!(
        h7::hz(&rcc, ClockOutput::SYSCLK),
        Rational::integer(32_000_000)
    );
}

#[test]
fn an_h7_refuses_a_switch_to_a_source_that_is_not_ready() {
    let rcc = h7::rcc();
    poke(&rcc, h7::CFGR, 1);
    assert_eq!(peek(&rcc, h7::CFGR) & 0x3f, 0, "the CSI is off: refused");
    h7::start(&rcc, 1 << 7, 1 << 8);
    poke(&rcc, h7::CFGR, 1);
    tick(&rcc, 1);
    assert_eq!(peek(&rcc, h7::CFGR) & 0x3f, (1 << 3) | 1, "SWS = CSI");
    assert_eq!(
        h7::hz(&rcc, ClockOutput::SYSCLK),
        Rational::integer(4_000_000)
    );
    // `1xx` is reserved.
    poke(&rcc, h7::CFGR, 4);
    assert_eq!(peek(&rcc, h7::CFGR) & 0x7, 1);
}

#[test]
fn an_h7_raises_its_ready_flags_in_cifr() {
    let rcc = h7::rcc();
    // PLL1RDYIE (6).
    poke(&rcc, h7::CIER, 1 << 6);
    poke(&rcc, h7::PLLCKSELR, 4 << 4); // the HSI, DIVM1 = 4
    h7::start(&rcc, 1 << 24, 1 << 25);
    assert_eq!(peek(&rcc, h7::CIFR), 1 << 6);
}

#[test]
fn an_h7_gate_bank_answers_at_both_offsets_and_rsr_clears_with_rmvf() {
    let rcc = h7::rcc();
    poke(&rcc, h7::C1_AHB4ENR, 1);
    assert_eq!(peek(&rcc, h7::AHB4ENR), 1, "RCC_C1_AHB4ENR is RCC_AHB4ENR");
    assert_eq!(rcc.gate("ahb4en", 0), Some(true));
    poke(&rcc, h7::AHB4ENR, 1 << 3);
    assert_eq!(peek(&rcc, h7::C1_AHB4ENR), 1 << 3);
    // The flags are read-only; RMVF (16) clears them, and reads zero.
    poke(&rcc, h7::RSR, 0);
    assert_eq!(peek(&rcc, h7::RSR), 0x00fe_0000);
    poke(&rcc, h7::RSR + 0x60, 1 << 16);
    assert_eq!(peek(&rcc, h7::RSR), 0);
}

#[test]
fn an_h7_snapshot_round_trips_to_identical_state() {
    let saved = h7::rcc();
    h7::pll_480(&saved);
    poke(&saved, h7::CR, peek(&saved, h7::CR) | (1 << 28)); // PLL3 starting
    let mut shape = MachineShape::new();
    shape.add_device("rcc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("rcc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = h7::rcc();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("rcc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    let held = *saved.regs.state.lock();
    assert_eq!(held, *restored.regs.state.lock());
    assert_eq!(
        restored.clocks().rate(ClockOutput::CPUCLK),
        Rational::integer(480_000_000)
    );
    tick(&restored, DELAY);
    assert_ne!(peek(&restored, h7::CR) & (1 << 29), 0, "PLL3RDY");
}

// -- the dual-core H7 (RM0399 §9.7; `stm32h747xx.h`) ----------------------------

fn h7_dual() -> Rcc {
    Rcc::h7_dual_core(
        Frequencies {
            hsi: 64_000_000,
            ..Frequencies::default()
        },
        DELAY,
    )
}

/// `RCC_GCR`, and the M4's `RCC_C2_RSR` and `RCC_C2_APB3ENR`.
const H7_GCR: u64 = 0xa0;
const H7_C2_RSR: u64 = 0x190;
const H7_APB3ENR: u64 = 0xe4;
const H7_C2_APB3ENR: u64 = 0x1a4;

#[test]
fn a_dual_core_h7_clocks_a_peripheral_either_core_allocates() {
    let rcc = h7_dual();
    let (_wire, source, probe) = probe();
    // `APB3ENR` bit 4 is DSIEN (`RCC_APB3ENR_DSIEN_Pos`).
    Device::connect(&rcc, "apb3en4", source).expect("apb3en4");
    assert!(!probe.is_high(), "gated out of reset");
    // The M4's allocation alone clocks it.
    poke(&rcc, H7_C2_APB3ENR, 1 << 4);
    assert_eq!(
        peek(&rcc, H7_C2_APB3ENR),
        1 << 4,
        "the M4's bank is storage"
    );
    assert_eq!(peek(&rcc, H7_APB3ENR), 0, "and is not the M7's");
    assert!(probe.is_high());
    assert_eq!(rcc.gate("apb3en", 4), Some(true));
    // So does the M7's, through the common word or its C1 alias.
    poke(&rcc, H7_C2_APB3ENR, 0);
    assert!(!probe.is_high());
    poke(&rcc, H7_APB3ENR + 0x60, 1 << 4);
    assert_eq!(
        peek(&rcc, H7_APB3ENR),
        1 << 4,
        "RCC_C1_APB3ENR is the M7's word"
    );
    assert!(probe.is_high());
}

#[test]
fn a_dual_core_h7_gcr_is_set_only_and_its_m4_reset_flags_clear_with_rmvf() {
    let rcc = h7_dual();
    assert_eq!(peek(&rcc, H7_GCR), 0);
    // BOOT_C2: the M7 releases a held M4. "rw1": a zero clears nothing.
    poke(&rcc, H7_GCR, 1 << 3);
    poke(&rcc, H7_GCR, 0);
    assert_eq!(peek(&rcc, H7_GCR), 1 << 3);
    poke(&rcc, H7_GCR, 0xffff_ffff);
    assert_eq!(peek(&rcc, H7_GCR), 0xf, "four bits, the rest reserved");
    // RSR comes up as on the single core; RCC_C2_RSR is the same word, and the
    // M4's flags are flags RMVF clears.
    assert_eq!(peek(&rcc, h7::RSR), 0x00fe_0000);
    assert_eq!(peek(&rcc, H7_C2_RSR), 0x00fe_0000);
    poke(&rcc, h7::RSR, 1 << 16);
    assert_eq!(peek(&rcc, H7_C2_RSR), 0);
    // A warm reset clears GCR ("cleared by hardware after a system reset").
    Device::reset(&rcc, ResetKind::Warm);
    assert_eq!(peek(&rcc, H7_GCR), 0);
}

#[test]
fn a_single_core_h7_has_no_m4_bank_and_cores_2_needs_the_h7_map() {
    let f4 = Props::new()
        .with("variant", Value::from("f4"))
        .with("cores", Value::from(2u64));
    assert!(Rcc::new(&f4).is_err(), "an F4 has one core's map");
    let h7 = |cores: u64| {
        Props::new()
            .with("variant", Value::from("h7"))
            .with("cores", Value::from(cores))
    };
    assert!(Rcc::new(&h7(3)).is_err());
    let rcc = Rcc::new(&h7(2)).expect("a dual-core H7");
    assert_eq!(rcc.region.len(), 0x1e0);
    assert_eq!(h7::rcc().region.len(), 0x180);
}

#[test]
fn a_dual_core_h7_snapshot_round_trips_to_identical_state() {
    let saved = h7_dual();
    h7::pll_480(&saved);
    poke(&saved, H7_GCR, 1 << 3);
    poke(&saved, H7_C2_APB3ENR, 1 << 4);
    let mut shape = MachineShape::new();
    shape.add_device("rcc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("rcc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = h7_dual();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("rcc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    let held = *saved.regs.state.lock();
    assert_eq!(held, *restored.regs.state.lock());
    assert_eq!(peek(&restored, H7_C2_APB3ENR), 1 << 4);
    assert_eq!(peek(&restored, H7_GCR), 1 << 3);
}

/// `dev`'s snapshot chunk body, as this build writes it.
fn mig_body(dev: &dyn Device) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("d", dev.class().name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("d", dev.class().name, dev.class().version).unwrap();
        dev.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load(
            "d",
            dev.class().name,
            dev.class().version,
            &Migrations::new(),
        )
        .unwrap();
    let mut r = chunk.reader();
    r.take(r.remaining()).unwrap().to_vec()
}

/// `body` as a chunk of `version`, loaded into `into` through the shipped
/// migration table — the route `Machine::load` takes.
fn mig_load(into: &dyn Device, version: u32, body: &[u8]) {
    let mut shape = MachineShape::new();
    shape.add_device("d", into.class().name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("d", into.class().name, version).unwrap();
        chunk.write_all(body).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let table = {
        let mut m = crate::core::state::Migrations::new();
        crate::dev::stm32::rcc::migrations(&mut m).expect("the component's migrations");
        m
    };
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("d", into.class().name, into.class().version, &table)
        .unwrap();
    into.load(&mut chunk.reader()).unwrap();
}

#[test]
fn a_v3_snapshot_of_a_single_core_board_loads() {
    for saved in [f4(), h7::rcc()] {
        if saved.variant() == Variant::H7 {
            h7::pll_480(&saved);
        } else {
            poke(&saved, 0x30, 1 << 4); // AHB1ENR.GPIOEEN
        }
        let v4 = mig_body(&saved);
        // v3: ninety-eight words, then the deadlines and the tick.
        let mut v3 = v4[..0x62 * 4].to_vec();
        v3.extend_from_slice(&v4[WORDS * 4..]);
        let restored = if saved.variant() == Variant::H7 {
            h7::rcc()
        } else {
            f4()
        };
        mig_load(&restored, 3, &v3);
        let held = *saved.regs.state.lock();
        assert_eq!(held, *restored.regs.state.lock());
        assert_eq!(mig_body(&restored), v4, "and it saves as v4");
    }
}
