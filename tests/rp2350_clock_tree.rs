//! The RP2350 clock blocks driving real clock domains, end to end.
//!
//! `src/dev/rp2/clocks.rs` has the unit tests for what `rp.clocks` computes.
//! This file builds the four blocks from a machine description — the same
//! lines an `rp2350a` board needs — and asserts what the **scheduler** ends
//! up believing: that the producers were found by name at bind time, that
//! the XOSC's startup delay runs in scheduler time, and that the `clock`
//! objects are re-rated as the registers move.
//!
//! The register sequence is the A4 boot ROM's and then pico-sdk 2.2.0's
//! `runtime_init_clocks` (BSD-3-Clause), from the RP2350 datasheet chapter 8.
//! No emulator source of any licence was consulted.

#![cfg(all(feature = "dev-rp2350", feature = "std"))]

use rsemu::core::clock::{GlobalTime, Rational};
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::machine::DeviceEntry;
use rsemu::machine::{Machine, build, catalog};

const CLOCKS: u64 = 0x4001_0000;
const XOSC: u64 = 0x4004_8000;
const PLL_SYS: u64 = 0x4005_0000;
const PLL_USB: u64 = 0x4005_8000;
const ROSC: u64 = 0x400e_8000;

/// The atomic aliases (datasheet §2.1.3).
const XOR: u64 = 0x1000;
const SET: u64 = 0x2000;
const CLR: u64 = 0x3000;

const CLK_REF: u64 = CLOCKS + 0x30;
const CLK_SYS: u64 = CLOCKS + 0x3c;
const CLK_PERI: u64 = CLOCKS + 0x48;
const CLK_HSTX: u64 = CLOCKS + 0x54;
const CLK_USB: u64 = CLOCKS + 0x60;
const CLK_ADC: u64 = CLOCKS + 0x6c;
const DIV: u64 = 4;
const SELECTED: u64 = 8;
const ENABLE: u64 = 1 << 11;

const SRC: &str = r#"
machine "rp2350-clock-tree" {
  osc xtal = 12000000 Hz

  space mem { width = 32 }

  # The generators, each declared against the crystal at its power-on rate:
  # everything runs from the ring oscillator, nominally 11 MHz.
  object clk_ref  "clock" { clock = xtal * 11 / 12 }
  object clk_sys  "clock" { clock = xtal * 11 / 12 }
  object clk_peri "clock" { clock = xtal * 11 / 12 }
  object clk_hstx "clock" { clock = xtal * 11 / 12 }
  object clk_usb  "clock" { clock = xtal * 4 }
  object clk_adc  "clock" { clock = xtal * 4 }

  object xosc    "rp.xosc" { clock = xtal }
  object rosc    "rp.rosc" { clock = xtal, seed = 1 }
  object pll_sys "rp.pll"  { }
  object pll_usb "rp.pll"  { }
  object clocks  "rp.clocks" {
    xosc = "xosc", rosc = "rosc", pll-sys = "pll_sys", pll-usb = "pll_usb"
    clk-ref = "clk_ref", clk-sys = "clk_sys", clk-peri = "clk_peri"
    clk-hstx = "clk_hstx", clk-usb = "clk_usb", clk-adc = "clk_adc"
  }

  map mem 0x40010000 size 0x4000 = clocks
  map mem 0x40048000 size 0x4000 = xosc
  map mem 0x40050000 size 0x4000 = pll_sys
  map mem 0x40058000 size 0x4000 = pll_usb
  map mem 0x400e8000 size 0x4000 = rosc
}
"#;

fn machine() -> Machine {
    let registry = catalog::registry().expect("the catalog registers");
    let options = catalog::build_options().expect("the catalog binds");
    match build("rp2350-clock-tree.machine", SRC, &registry, &options) {
        Ok(m) => m,
        Err(e) => panic!("{e}"),
    }
}

fn poke(m: &Machine, addr: u64, value: u64) {
    m.space("mem")
        .expect("mem")
        .write(
            addr,
            Width::U32,
            value,
            MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
        )
        .expect("a word write");
}

fn peek(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("mem")
        .read(
            addr,
            Width::U32,
            MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
        )
        .expect("a word read")
}

fn hz(m: &Machine, object: &str) -> Rational {
    let domain = m
        .device(object)
        .and_then(DeviceEntry::domain)
        .expect("a clock node has a domain");
    m.clocks()
        .domain_frequency(domain)
        .expect("a rate for every domain")
}

fn mhz(n: u64) -> Rational {
    Rational::integer(n * 1_000_000)
}

/// Run for `micros`: every clock request is applied at a round boundary.
fn run(m: &mut Machine, micros: u64) {
    m.run_for(GlobalTime::from_nanos(micros * 1000))
        .expect("runs");
}

/// pico-sdk's `pll_init`.
fn pll_init(m: &mut Machine, pll: u64, fbdiv: u64, post1: u64, post2: u64) {
    poke(m, pll, 1);
    poke(m, pll + 0x08, fbdiv);
    poke(m, pll + 0x04 + CLR, 0x21);
    assert_ne!(peek(m, pll) & (1 << 31), 0, "CS.LOCK");
    poke(m, pll + 0x0c, (post1 << 16) | (post2 << 12));
    poke(m, pll + 0x04 + CLR, 0x08);
}

/// pico-sdk's `clock_configure_undivided`.
fn clock_configure(m: &mut Machine, clock: u64, glitchless: bool, src: u64, auxsrc: u64) {
    if glitchless && src == 1 {
        poke(m, clock + CLR, 3);
        assert_ne!(peek(m, clock + SELECTED) & 1, 0);
    } else {
        poke(m, clock + CLR, ENABLE);
    }
    poke(m, clock + XOR, (peek(m, clock) ^ (auxsrc << 5)) & 0xe0);
    if glitchless {
        poke(m, clock + XOR, (peek(m, clock) ^ src) & 3);
        assert_ne!(peek(m, clock + SELECTED) & (1 << src), 0);
    }
    poke(m, clock + SET, ENABLE);
    poke(m, clock + DIV, 1 << 16);
}

/// What the boot ROM and then pico-sdk's `runtime_init_clocks` do to a part
/// out of reset: clk_sys and clk_peri end on PLL_SYS at 150 MHz.
fn bring_up(m: &mut Machine) {
    // The boot ROM: CLK_REF_DIV = 4, ROSC.DIV = 2, if ROSC.CTRL is at reset.
    assert_eq!(peek(m, ROSC), 0x00fa_baa0);
    poke(m, CLK_REF + DIV, 0x5404_0000);
    poke(m, ROSC + 0x14, 0x0fab_aa02);
    run(m, 10);
    assert_eq!(hz(m, "clk_sys"), mhz(44));
    assert_eq!(hz(m, "clk_ref"), mhz(11));

    // `xosc_init`: the wait for STABLE is 47 × 6 × 256 crystal cycles, 6 ms.
    poke(m, XOSC, 0xaa0);
    poke(m, XOSC + 0x0c, 47 * 6);
    poke(m, XOSC + SET, 0xfab << 12);
    assert_eq!(peek(m, XOSC + 0x04) & (1 << 31), 0);
    run(m, 6_000);
    assert_eq!(peek(m, XOSC + 0x04) & (1 << 31), 0, "stable early");
    run(m, 100);
    assert_ne!(peek(m, XOSC + 0x04) & (1 << 31), 0, "never stable");

    // Both glitchless muxes back to their first input.
    poke(m, CLK_SYS + CLR, 1);
    assert_eq!(peek(m, CLK_SYS + SELECTED), 1);
    poke(m, CLK_REF + CLR, 3);
    assert_eq!(peek(m, CLK_REF + SELECTED), 1);

    pll_init(m, PLL_SYS, 125, 5, 2);
    pll_init(m, PLL_USB, 100, 5, 5);

    clock_configure(m, CLK_REF, true, 2, 0);
    clock_configure(m, CLK_SYS, true, 1, 0);
    clock_configure(m, CLK_USB, false, 0, 0);
    clock_configure(m, CLK_ADC, false, 0, 0);
    clock_configure(m, CLK_PERI, false, 0, 0);
    clock_configure(m, CLK_HSTX, false, 0, 0);
    run(m, 10);
}

/// A machine restored from `snapshot`, which must then be in that state.
fn restored(snapshot: &[u8]) -> Machine {
    let mut m = machine();
    m.load(snapshot).expect("it loads");
    assert!(m.save().expect("it saves") == snapshot, "as saved");
    m
}

/// Both machines run on, in slices that end inside rounds, and stay one.
fn assert_they_run_alike(a: &mut Machine, b: &mut Machine, what: &str) {
    for n in 0..40 {
        for m in [&mut *a, &mut *b] {
            m.run_for(GlobalTime::from_nanos(33_331 + 7 * n))
                .expect("runs");
        }
        let osc = a.clocks().oscillators().next().expect("the crystal");
        assert_eq!(
            a.clocks().unit_position(osc).expect("a position"),
            b.clocks().unit_position(osc).expect("a position"),
            "{what}: the crystal, slice {n}"
        );
        assert_eq!(
            a.state_hash().expect("a hash"),
            b.state_hash().expect("a hash"),
            "{what}: slice {n}"
        );
    }
}

/// The clock tree a snapshot is taken with is not all in `rp.clocks`'s
/// registers, and a restored machine has to get the rest from the snapshot.
///
/// Three things were left to chance, and a watchdog reboot — here
/// `Machine::reset`, which is what the watchdog asks for — loses all three:
///
/// * the crystal's tree counts in the finest unit any rating it has **ever**
///   had needs, so after the reboot it is still on the unit of 150 MHz while
///   a freshly built board is not, and the saved position was read in the
///   wrong one;
/// * a generator that is switched off asks for no rating and its domain
///   keeps the last one: clk_peri is at 150 MHz after the reboot with
///   `CLK_PERI_CTRL` back at zero, and nothing in any device chunk says so;
/// * a domain re-rated mid-run starts its ticks from where the tree stood,
///   not from the tree's origin.
///
/// Each restore here gave a machine whose snapshot was byte for byte the
/// saved one and which then ran differently.
#[test]
fn a_restored_machine_has_the_clock_tree_the_saved_one_had() {
    let mut m = machine();
    run(&mut m, 137);
    let at_power_on = m.save().expect("it saves");

    bring_up(&mut m);
    run(&mut m, 1_234);
    assert_eq!(hz(&m, "clk_peri"), mhz(150));
    // At 150 MHz: a restore re-rates a fresh tree in one step where this one
    // took several, and has to land on the same unit and the same phases.
    let fast = m.save().expect("it saves");
    let mut resumed = restored(&fast);
    assert_eq!(hz(&resumed, "clk_sys"), mhz(150));
    assert_they_run_alike(&mut m, &mut resumed, "at 150 MHz");

    // The reboot: every register back at its power-on value.
    m.reset(rsemu::core::device::ResetKind::Cold);
    run(&mut m, 517);
    assert_eq!(hz(&m, "clk_sys"), mhz(11));
    assert_eq!(
        hz(&m, "clk_peri"),
        mhz(150),
        "switched off, and still rated as it last ran"
    );
    let osc = m.clocks().oscillators().next().expect("the crystal");
    let unit = m.clocks().unit_rate(osc).expect("a rate");
    assert_ne!(
        unit,
        machine().clocks().unit_rate(osc).expect("a rate"),
        "the tree is on a finer unit than a board that has never run faster"
    );
    let rebooted = m.save().expect("it saves");
    let mut resumed = restored(&rebooted);
    assert_eq!(hz(&resumed, "clk_peri"), mhz(150));
    assert_eq!(resumed.clocks().unit_rate(osc).expect("a rate"), unit);
    assert_they_run_alike(&mut m, &mut resumed, "after the reboot");

    // And backwards, which is a rewind: the machine that has been through
    // all of that takes the snapshot from before any of it.
    let mut fresh = restored(&at_power_on);
    m.load(&at_power_on).expect("it loads");
    assert!(m.save().expect("it saves") == at_power_on, "as saved");
    assert_eq!(hz(&m, "clk_peri"), mhz(11), "the declared rating again");
    assert_eq!(
        m.clocks().unit_rate(osc).expect("a rate"),
        fresh.clocks().unit_rate(osc).expect("a rate")
    );
    assert_they_run_alike(&mut fresh, &mut m, "rewound to power-on");
}

#[test]
fn the_boot_rom_and_the_sdk_re_rate_the_scheduler() {
    let mut m = machine();

    // Out of reset: the ring oscillator, 11 MHz, on clk_ref and clk_sys.
    // Generators that are not enabled keep what the machine file declared.
    assert_eq!(hz(&m, "clk_ref"), mhz(11));
    assert_eq!(hz(&m, "clk_sys"), mhz(11));

    bring_up(&mut m);

    assert_eq!(hz(&m, "clk_ref"), mhz(12));
    assert_eq!(hz(&m, "clk_sys"), mhz(150));
    assert_eq!(hz(&m, "clk_peri"), mhz(150));
    assert_eq!(hz(&m, "clk_hstx"), mhz(150));
    assert_eq!(hz(&m, "clk_usb"), mhz(48));
    assert_eq!(hz(&m, "clk_adc"), mhz(48));

    // `frequency_count_khz(clk_sys)`.
    poke(&m, CLOCKS + 0x8c, 12_000);
    poke(&m, CLOCKS + 0xa0, 9);
    assert_ne!(peek(&m, CLOCKS + 0xa4) & (1 << 4), 0, "FC0_STATUS.DONE");
    assert_eq!(peek(&m, CLOCKS + 0xa8) >> 5, 150_000);

    // XOSC.COUNT: 1200 crystal cycles are 100 µs.
    poke(&m, XOSC + 0x10, 1200);
    run(&mut m, 90);
    assert_eq!(peek(&m, XOSC + 0x10), 1);
    run(&mut m, 20);
    assert_eq!(peek(&m, XOSC + 0x10), 0);
}
