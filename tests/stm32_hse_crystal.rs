//! The HSE crystal is one board fact, and an STM32 machine takes it as one
//! parameter (rsemu#238).
//!
//! `st.rcc` rates every PLL output against the crystal. It used to learn the
//! crystal from an `hse` property that had to repeat the machine file's
//! `osc hse`, so a board that fitted another crystal and changed only one of
//! the two had every PLL output scaled by their ratio, silently: on the
//! Trezor Safe 7's 32 MHz crystal, under a 16 MHz `hse`, the bootloader's
//! 160 MHz PLL ran the core at 80 MHz and its SysTick at 500 Hz. Now the
//! machine file has `param hse-hz`, `st.rcc` takes the crystal from the `osc`
//! it is clocked from, and an `hse` property that disagrees with the tree is
//! refused at build time.
//!
//! The program programs PLL1 the way that bootloader does — HSE, M = 2,
//! N = 10, R = 1: `RCC_PLL1CFGR` = `0x0004010F`, `RCC_PLL1DIVR` = `0x809`
//! (RM0456 Rev 7 §11.8.29, §11.8.32) — switches `SYSCLK` to it
//! (`RCC_CFGR1.SW` = 3, §11.8.6), and runs SysTick off the processor clock
//! with a reload of 159 999: a 1 kHz tick on a 160 MHz core.
//!
//! Hand-assembled Thumb (ARMv7-M Architecture Reference Manual, DDI 0403,
//! A7.7). No emulator source of any licence was consulted.

#![cfg(feature = "machine-stm32u5g9-tz")]

use rsemu::core::clock::{GlobalTime, Rational};
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::machine::DeviceEntry;
use rsemu::machine::{Machine, build, catalog};

const BOARD: &str = "stm32u5g9-tz";

/// `RCC_BASE_NS` (`stm32u5g9xx.h`).
const RCC: u32 = 0x4602_0c00;
const RCC_CR: u16 = 0x00;
const RCC_CFGR1: u16 = 0x1c;
const RCC_PLL1CFGR: u16 = 0x28;
const RCC_PLL1DIVR: u16 = 0x34;
const CR_HSEON: u32 = 1 << 16;
const CR_HSERDY: u32 = 1 << 17;
const CR_PLL1ON: u32 = 1 << 24;
const CR_PLL1RDY: u32 = 1 << 25;
const SYSTICK: u32 = 0xe000_e010;

/// The SysTick handler's count, in SRAM1's Secure alias.
const COUNT: u32 = 0x3000_0000;
/// Set once the core is on PLL1 and SysTick is running.
const READY: u32 = 0x3000_0004;
const STACK: u32 = 0x3003_0000;
/// The flash's Secure alias, where the core boots (SECBOOTADD0).
const BOOT: u32 = 0x0c00_0000;
/// The vector table runs to SysTick, exception 15.
const TABLE: usize = 16 * 4;

/// A Thumb image under construction.
struct Asm(Vec<u8>);

impl Asm {
    fn code(&mut self, halfwords: &[u16]) {
        for h in halfwords {
            self.0.extend_from_slice(&h.to_le_bytes());
        }
    }

    /// The address of the next instruction, with the Thumb bit.
    fn here(&self) -> u32 {
        BOOT + self.0.len() as u32 + 1
    }

    /// `movw rd, #lo16` then `movt rd, #hi16` (T3 and T1, A7.7.76/A7.7.79).
    fn mov32(&mut self, rd: u16, value: u32) {
        for (op, imm) in [(0xf240u16, value & 0xffff), (0xf2c0, value >> 16)] {
            let imm = imm as u16;
            self.code(&[
                op | (imm >> 11 & 1) << 10 | imm >> 12,
                (imm >> 8 & 7) << 12 | rd << 8 | (imm & 0xff),
            ]);
        }
    }

    /// `ldr rt, [rn, #off]` (T1, A7.7.42).
    fn ldr(&mut self, rt: u16, rn: u16, off: u16) {
        self.code(&[0x6800 | (off / 4) << 6 | rn << 3 | rt]);
    }

    /// `str rt, [rn, #off]` (T1, A7.7.158).
    fn str(&mut self, rt: u16, rn: u16, off: u16) {
        self.code(&[0x6000 | (off / 4) << 6 | rn << 3 | rt]);
    }

    /// Store `value` to `[rn, #off]` through `r2`.
    fn poke(&mut self, rn: u16, off: u16, value: u32) {
        self.mov32(2, value);
        self.str(2, rn, off);
    }

    /// `[rn, #off] |= bits`, through `r2` and `r3`.
    fn set(&mut self, rn: u16, off: u16, bits: u32) {
        self.ldr(2, rn, off);
        self.mov32(3, bits);
        self.code(&[0x431a]); // orrs r2, r3
        self.str(2, rn, off);
    }

    /// Spin until every bit of `mask` reads set in `[rn, #off]`:
    /// `ldr r2 ; ands r2, r3 ; cmp r2, r3 ; bne` back to the load.
    fn wait(&mut self, rn: u16, off: u16, mask: u32) {
        self.mov32(3, mask);
        self.ldr(2, rn, off);
        self.code(&[0x401a, 0x429a, 0xd1fb]);
    }
}

/// The bootloader's clock setup, then SysTick at 1 ms of a 160 MHz core.
fn firmware() -> Vec<u8> {
    let mut a = Asm(vec![0; TABLE]);
    // SysTick: count[COUNT] += 1, and return.
    let handler = a.here();
    a.mov32(0, COUNT);
    a.ldr(1, 0, 0);
    a.code(&[0x3101]); // adds r1, #1
    a.str(1, 0, 0);
    a.code(&[0x4770]); // bx lr

    let reset = a.here();
    a.mov32(4, RCC);
    a.set(4, RCC_CR, CR_HSEON);
    a.wait(4, RCC_CR, CR_HSERDY);
    a.poke(4, RCC_PLL1CFGR, 0x0004_010f);
    a.poke(4, RCC_PLL1DIVR, 0x0000_0809);
    a.set(4, RCC_CR, CR_PLL1ON);
    a.wait(4, RCC_CR, CR_PLL1RDY);
    a.set(4, RCC_CFGR1, 3); // SW = PLL1
    a.wait(4, RCC_CFGR1, 3 << 2); // SWS = PLL1
    a.mov32(1, SYSTICK);
    a.poke(1, 4, 159_999); // SYST_RVR
    a.poke(1, 8, 0); // SYST_CVR
    a.poke(1, 0, 0b111); // SYST_CSR: CLKSOURCE = processor, TICKINT, ENABLE
    a.mov32(0, READY);
    a.poke(0, 0, 1);
    a.code(&[0xe7fe]); // b .

    a.0[0..4].copy_from_slice(&STACK.to_le_bytes());
    a.0[4..8].copy_from_slice(&reset.to_le_bytes());
    a.0[0x3c..0x40].copy_from_slice(&handler.to_le_bytes());
    a.0
}

/// The catalog board, with `hse-hz` overridden when `crystal` is given.
fn boot(crystal: Option<u64>) -> Machine {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    if let Some(hz) = crystal {
        options
            .resolve
            .params
            .push((String::from("hse-hz"), hz.to_string()));
    }
    options.realize.media.insert("firmware", firmware());
    let registry = catalog::registry().expect("a registry");
    build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"))
}

fn word(m: &Machine, addr: u32) -> u32 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}")) as u32
}

fn hz(m: &Machine, object: &str) -> Rational {
    let domain = m
        .device(object)
        .and_then(DeviceEntry::domain)
        .unwrap_or_else(|| panic!("`{object}` has a clock domain"));
    m.clocks()
        .domain_frequency(domain)
        .expect("a rate for every domain")
}

fn ms(m: &mut Machine, n: u64) {
    m.run_for(GlobalTime::from_nanos(n * 1_000_000))
        .expect("it runs");
}

/// Boot, let the program reach its loop, and count SysTick interrupts over
/// ten milliseconds.
fn run(crystal: Option<u64>) -> (Machine, u32) {
    let mut m = boot(crystal);
    ms(&mut m, 2);
    assert_eq!(word(&m, READY), 1, "the program never got onto PLL1");
    let start = word(&m, COUNT);
    ms(&mut m, 10);
    let ticks = word(&m, COUNT) - start;
    (m, ticks)
}

#[test]
fn a_32_mhz_crystal_is_one_parameter() {
    let (m, ticks) = run(Some(32_000_000));
    // 32 MHz / M 2 × N 10 / R 1: the bootloader's 160 MHz.
    assert_eq!(hz(&m, "sysclk"), Rational::integer(160_000_000));
    assert_eq!(hz(&m, "hclk"), Rational::integer(160_000_000));
    assert_eq!(hz(&m, "cpu"), Rational::integer(160_000_000));
    // 160 000 cycles a tick is a millisecond: ten of them in 10 ms.
    assert!(
        (9..=10).contains(&ticks),
        "SysTick fired {ticks} times in 10 ms"
    );

    // The domains that are not the crystal stay where they were: HSI48,
    // the LTDC's pixel clock, the flash interface's ticks.
    assert_eq!(hz(&m, "rng"), Rational::integer(48_000_000));
    assert_eq!(hz(&m, "otgfs"), Rational::integer(48_000_000));
    assert_eq!(hz(&m, "pixclk"), Rational::integer(25_000_000));
    assert_eq!(hz(&m, "laneclk"), Rational::integer(62_500_000));
    assert_eq!(hz(&m, "eflash"), Rational::integer(16_000_000));
    // And RCC itself is clocked from the crystal it now reads.
    assert_eq!(hz(&m, "rcc"), Rational::integer(32_000_000));
}

#[test]
fn the_discovery_kits_crystal_is_the_default() {
    // The same program on the default 16 MHz: half the PLL, half the ticks —
    // what the guest really would see on that crystal.
    let (m, ticks) = run(None);
    assert_eq!(hz(&m, "sysclk"), Rational::integer(80_000_000));
    assert!(
        (4..=5).contains(&ticks),
        "SysTick fired {ticks} times in 10 ms"
    );
    assert_eq!(hz(&m, "rng"), Rational::integer(48_000_000));
    assert_eq!(hz(&m, "rcc"), Rational::integer(16_000_000));
}

/// A crystal, the U5's `SYSCLK` node, and an RCC told about the crystal
/// with `hse = {hse}`.
fn inline(osc: u64, hse: Option<u64>) -> Result<Machine, String> {
    let hse = hse.map_or(String::new(), |h| format!("hse = {h},"));
    let src = format!(
        r#"
machine "hse-check" {{
  osc hse = {osc} Hz
  osc lse = 32768 Hz
  object sysclk "clock" {{ clock = hse / 4 }}
  object rtcclk "clock" {{ clock = lse }}
  object rcc "st.rcc" {{
    clock = hse, variant = "u5", {hse} lse = 32768,
    sysclk = "sysclk", rtcclk = "rtcclk"
  }}
}}
"#
    );
    let registry = catalog::registry().expect("a registry");
    let options = catalog::build_options().expect("the catalog binds");
    build("hse-check.machine", &src, &registry, &options).map_err(|e| e.to_string())
}

#[test]
fn an_hse_property_that_disagrees_with_the_tree_is_refused() {
    // The issue's trap: the `osc` says 32 MHz, the property 16. Every PLL
    // output would have come out doubled; now the build says so.
    let err = inline(32_000_000, Some(16_000_000)).expect_err("a mismatch must not build");
    assert!(
        err.contains("sysclk") && err.contains("32000000") && err.contains("16000000"),
        "{err}"
    );
    // A property that agrees is still accepted, and none at all is the
    // crystal the controller is clocked from.
    inline(32_000_000, Some(32_000_000)).expect("an agreeing `hse` builds");
    inline(32_000_000, None).expect("no `hse` builds");
}

#[test]
fn rtcclk_is_checked_against_the_lse() {
    let src = r#"
machine "lse-check" {
  osc hse = 16000000 Hz
  osc lse = 32000 Hz
  object rtcclk "clock" { clock = lse }
  object rcc "st.rcc" { clock = hse, variant = "u5", lse = 32768, rtcclk = "rtcclk" }
}
"#;
    let registry = catalog::registry().expect("a registry");
    let options = catalog::build_options().expect("the catalog binds");
    let err = build("lse-check.machine", src, &registry, &options)
        .expect_err("an LSE that disagrees must not build")
        .to_string();
    assert!(err.contains("rtcclk") && err.contains("32768"), "{err}");
}
