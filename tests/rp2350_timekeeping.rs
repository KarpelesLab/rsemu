//! The RP2350 tick chain, end to end: `rp.ticks` re-rating and gating real
//! clock domains that `rp.timer` and `rp.watchdog` are lazily advanced on,
//! and the watchdog's reset going round the whole machine.
//!
//! The unit tests in `src/dev/rp2/` drive each device's `advance_to` by hand.
//! This file asserts what the **scheduler** makes of the same devices: that a
//! timer on `clock = tick_timer0` counts microseconds of virtual time once
//! firmware has started its tick, at the rate `CYCLES` says, and not before.
//!
//! The machine is written inline: it is a statement about the seam, not a
//! board. `clk_ref` is a fixed 12 MHz here; on the real machine `rp.clocks`
//! re-rates it.
//!
//! Sources: the RP2350 datasheet §8.5, §12.8, §12.9, §12.10; pico-sdk's
//! `hardware_ticks`, `hardware_timer`, `hardware_watchdog` and
//! `hardware_powman` (BSD-3-Clause). No emulator source of any licence was
//! consulted.

#![cfg(feature = "dev-rp2350")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, build, catalog};

const TIMER0: u64 = 0x400b_0000;
const WATCHDOG: u64 = 0x400d_8000;
const POWMAN: u64 = 0x4010_0000;
const TICKS: u64 = 0x4010_8000;

const SET: u64 = 0x2000;
const CLR: u64 = 0x3000;

const TIMERAWL: u64 = TIMER0 + 0x28;
const ALARM0: u64 = TIMER0 + 0x10;
const ARMED: u64 = TIMER0 + 0x20;
const INTR: u64 = TIMER0 + 0x3c;

const TICKS_TIMER0: u64 = TICKS + 0x18;
const TICKS_WATCHDOG: u64 = TICKS + 0x30;

const SRC: &str = r#"
machine "rp2350-time" {
  osc xosc = 12000000 Hz

  space mem { width = 32 }

  object clk_ref       "clock" { clock = xosc }
  object tick_timer0   "clock" { clock = clk_ref / 12 }
  object tick_watchdog "clock" { clock = clk_ref / 12 }

  object ticks "rp.ticks" { timer0 = "tick_timer0", watchdog = "tick_watchdog" }
  object timer0   "rp.timer"    { clock = tick_timer0 }
  object watchdog "rp.watchdog" { clock = tick_watchdog }
  object powman   "rp.powman"   { clock = xosc / 12000 }

  map mem 0x400b0000 size 0x4000 = timer0
  map mem 0x400d8000 size 0x4000 = watchdog
  map mem 0x40100000 size 0x4000 = powman
  map mem 0x40108000 size 0x4000 = ticks

  wire ticks.timer0   -> timer0.enable
  wire ticks.watchdog -> watchdog.enable
}
"#;

fn machine() -> Machine {
    let registry = catalog::registry().expect("the catalog registers");
    let options = catalog::build_options().expect("the catalog binds");
    match build("rp2350-time.machine", SRC, &registry, &options) {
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

/// Run for `us` microseconds, give or take: [`GlobalTime`] is binary
/// fixed-point, so a span of whole microseconds is a hair short of them and a
/// counter read afterwards may be one tick behind. The exact tick an event
/// lands on is what the unit tests assert; these assert the rate.
fn run_us(m: &mut Machine, us: u64) {
    m.run_for(GlobalTime::from_nanos(us * 1000)).expect("runs");
}

/// The SDK's `tick_start`.
fn tick_start(m: &Machine, generator: u64, cycles: u64) {
    poke(m, generator + 4, cycles);
    poke(m, generator, 1);
}

#[test]
fn a_timer_counts_microseconds_once_its_tick_is_started() {
    let mut m = machine();
    run_us(&mut m, 500);
    assert_eq!(peek(&m, TIMERAWL), 0, "the ROM starts no tick");

    tick_start(&m, TICKS_TIMER0, 12);
    let start = peek(&m, TIMERAWL);
    run_us(&mut m, 1000);
    assert!((999..=1000).contains(&(peek(&m, TIMERAWL) - start)));

    // `tick_stop`, through the CLR alias.
    poke(&m, CLR + TICKS_TIMER0, 1);
    let stopped = peek(&m, TIMERAWL);
    run_us(&mut m, 1000);
    assert_eq!(peek(&m, TIMERAWL), stopped);
}

#[test]
fn cycles_sets_the_rate_the_timer_counts_at() {
    let mut m = machine();
    // 24 cycles of a 12 MHz reference: a 2 µs tick.
    tick_start(&m, TICKS_TIMER0, 24);
    // The re-rate lands at the next scheduling boundary.
    run_us(&mut m, 10);
    let start = peek(&m, TIMERAWL);
    run_us(&mut m, 1000);
    assert!((499..=500).contains(&(peek(&m, TIMERAWL) - start)));
}

#[test]
fn an_alarm_fires_when_the_scheduler_reaches_it() {
    let mut m = machine();
    tick_start(&m, TICKS_TIMER0, 12);
    run_us(&mut m, 100);
    let now = peek(&m, TIMERAWL);
    poke(&m, ALARM0, now + 300);
    poke(&m, ALARM0 + 4, now + 5000);
    assert_eq!(peek(&m, ARMED), 0b11);
    run_us(&mut m, 298);
    assert_eq!(peek(&m, INTR), 0);
    assert_eq!(peek(&m, ARMED), 0b11);
    run_us(&mut m, 3);
    assert_eq!(peek(&m, INTR), 0b01);
    assert_eq!(peek(&m, ARMED), 0b10);
    poke(&m, CLR + INTR, 0b01);
    assert_eq!(peek(&m, INTR), 0);
}

#[test]
fn a_watchdog_reboot_resets_the_machine_and_keeps_its_scratch() {
    let mut m = machine();
    tick_start(&m, TICKS_TIMER0, 12);
    tick_start(&m, TICKS_WATCHDOG, 12);
    poke(&m, POWMAN + 0xb0, 0x600d_cafe);
    // `watchdog_reboot(pc, sp, 1)`.
    poke(&m, WATCHDOG + 0x1c, 0xb007_c0d3);
    poke(&m, WATCHDOG + 0x28, 0x2000_0101);
    poke(&m, WATCHDOG + 0x04, 1000);
    poke(&m, SET + WATCHDOG, 1 << 30);
    run_us(&mut m, 900);
    assert!((100..=101).contains(&(peek(&m, WATCHDOG) & 0x00ff_ffff)));
    assert_eq!(peek(&m, WATCHDOG + 0x08), 0);
    assert_ne!(peek(&m, TIMERAWL), 0);

    run_us(&mut m, 200);
    // The whole machine was reset: the watchdog is stopped, the tick
    // generators are off again and the timer is back at zero…
    assert_eq!(peek(&m, WATCHDOG), 0x0700_0000);
    assert_eq!(peek(&m, TICKS_TIMER0), 0);
    assert_eq!(peek(&m, TIMERAWL), 0);
    // …and what the boot ROM reads next is still there.
    assert_eq!(peek(&m, WATCHDOG + 0x08), 1, "REASON.TIMER");
    assert_eq!(peek(&m, WATCHDOG + 0x1c), 0xb007_c0d3);
    assert_eq!(peek(&m, WATCHDOG + 0x28), 0x2000_0101);
    assert_eq!(peek(&m, POWMAN + 0xb0), 0x600d_cafe);
    run_us(&mut m, 2000);
    assert_eq!(peek(&m, WATCHDOG + 0x08), 1, "and it does not fire again");
}

#[test]
fn the_always_on_timer_counts_milliseconds() {
    let mut m = machine();
    // `powman_timer_start`.
    poke(&m, SET + POWMAN + 0x88, 0x5afe_0002);
    run_us(&mut m, 25_000);
    assert!((24..=25).contains(&peek(&m, POWMAN + 0x74)));
}
