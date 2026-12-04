//! `st.rtc` counting on the RTCCLK `st.rcc` selects, end to end.
//!
//! An RTC hung off an `osc lse` of its own keeps time whatever the guest has
//! done to `RCC_BDCR`, which no part does. Hung off `st.rcc`'s `rtcclk`
//! output, with `rtcen` wired, it counts what `RTCSEL` chose, at that
//! oscillator's rate, and only once `RTCEN` is set and the oscillator is
//! running (RM0351 §6.2.14, §6.4.29).
//!
//! The machine is written inline, as `stm32_clock_tree.rs`'s is: an L4 RCC and
//! RTC at their RM0351 addresses and nothing else, so every register the test
//! touches is one a vendor `HAL_RCCEx_PeriphCLKConfig` and `HAL_RTC_Init`
//! touch, in the same order. No emulator source of any licence was consulted.

#![cfg(all(feature = "dev-stm32-rcc", feature = "dev-stm32-rtc"))]

use rsemu::core::clock::{GlobalTime, Rational};
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::machine::DeviceEntry;
use rsemu::machine::{Machine, build, catalog};

/// `RCC_BASE` and `RTC_BASE` on an L4 (RM0351 Table 2).
const RCC: u64 = 0x4002_1000;
const RTC: u64 = 0x4000_2800;

/// RM0351 §6.4.1, §6.4.29 and §6.4.30.
const RCC_CR: u64 = RCC;
const RCC_BDCR: u64 = RCC + 0x90;
const RCC_CSR: u64 = RCC + 0x94;
const CR_HSEON: u64 = 1 << 16;
const CR_HSERDY: u64 = 1 << 17;
const BDCR_LSEON: u64 = 1 << 0;
const BDCR_LSERDY: u64 = 1 << 1;
const BDCR_RTCSEL_LSE: u64 = 0b01 << 8;
const BDCR_RTCSEL_LSI: u64 = 0b10 << 8;
const BDCR_RTCSEL_HSE: u64 = 0b11 << 8;
const BDCR_RTCEN: u64 = 1 << 15;
const CSR_LSION: u64 = 1 << 0;
const CSR_LSIRDY: u64 = 1 << 1;

/// RM0351 §37.6.
const RTC_TR: u64 = RTC;
const RTC_DR: u64 = RTC + 0x04;
const RTC_ISR: u64 = RTC + 0x0c;
const RTC_PRER: u64 = RTC + 0x10;
const RTC_WPR: u64 = RTC + 0x24;
const ISR_INITF: u64 = 1 << 6;
const ISR_INIT: u64 = 1 << 7;

/// The two crystals, the RTCCLK node hung off the LSE, and the two devices. `dbp` is left unwired, which leaves the backup domain open.
const SRC: &str = r#"
machine "rtc-clock" {
  osc hse = 8000000 Hz
  osc lse = 32768 Hz

  space mem { width = 32 }

  object rtcclk "clock" { clock = lse }

  object rcc "st.rcc" {
    clock   = hse
    variant = "l4"
    hse     = 8000000
    lsi     = 32000
    lse     = 32768
    rtcclk  = "rtcclk"
  }
  object rtc "st.rtc" { clock = rtcclk }

  map mem 0x40021000 size 0xa0  = rcc
  map mem 0x40002800 size 0xd0  = rtc
  wire rcc.rtcen -> rtc.rtcen
  wire rcc.bdrst -> rtc.bdrst
}
"#;

fn machine() -> Machine {
    let registry = catalog::registry().expect("the catalog registers");
    let options = catalog::build_options().expect("the catalog binds");
    match build("rtc-clock.machine", SRC, &registry, &options) {
        Ok(m) => m,
        Err(e) => panic!("{e}"),
    }
}

fn poke(m: &Machine, addr: u64, value: u64) {
    m.space("mem")
        .expect("mem")
        .write(addr, Width::U32, value, MemAttrs::DEFAULT)
        .expect("a word write");
}

fn peek(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("mem")
        .read(addr, Width::U32, MemAttrs::DEFAULT)
        .expect("a word read")
}

fn rtcclk(m: &Machine) -> Rational {
    let domain = m
        .device("rtcclk")
        .and_then(DeviceEntry::domain)
        .expect("a clock node has a domain");
    m.clocks().domain_frequency(domain).expect("a rate")
}

fn run(m: &mut Machine, nanos: u64) {
    m.run_for(GlobalTime::from_nanos(nanos)).expect("runs");
}

/// A millisecond: past every oscillator's ready delay, and past the round
/// boundary a re-rating is applied at.
fn a_moment(m: &mut Machine) {
    run(m, 1_000_000);
}

/// The time of day, read the way a driver reads it: `TR`, then `DR` to
/// release the shadow lock (RM0351 §37.3.7).
fn time_of_day(m: &Machine) -> u64 {
    let tr = peek(m, RTC_TR);
    let _ = peek(m, RTC_DR);
    tr
}

/// `TR`'s seconds and minutes as a count of seconds.
fn seconds(tr: u64) -> u64 {
    let su = tr & 0xf;
    let st = (tr >> 4) & 0x7;
    let mnu = (tr >> 8) & 0xf;
    let mnt = (tr >> 12) & 0x7;
    (mnt * 10 + mnu) * 60 + st * 10 + su
}

#[test]
fn rtcclk_is_stopped_out_of_a_backup_domain_reset() {
    // `RTCSEL` is "no clock" and `RTCEN` clear: the calendar does not move.
    let mut m = machine();
    a_moment(&mut m);
    run(&mut m, 3_000_000_000);
    assert_eq!(time_of_day(&m), 0, "midnight, three seconds on");
}

#[test]
fn selecting_an_oscillator_that_is_not_running_gives_no_clock() {
    // LSE selected and the clock enabled, but `LSEON` never written: there is
    // nothing on RTCCLK, so nothing to count.
    let mut m = machine();
    poke(&m, RCC_BDCR, BDCR_RTCSEL_LSE | BDCR_RTCEN);
    a_moment(&mut m);
    assert_eq!(peek(&m, RCC_BDCR) & BDCR_LSERDY, 0);
    run(&mut m, 3_000_000_000);
    assert_eq!(time_of_day(&m), 0);

    // The same for the LSI, which lives in `CSR` and was never started either.
    poke(&m, RCC_BDCR, 1 << 16); // BDRST, to be allowed to choose again
    poke(&m, RCC_BDCR, 0);
    poke(&m, RCC_BDCR, BDCR_RTCSEL_LSI | BDCR_RTCEN);
    a_moment(&mut m);
    assert_eq!(peek(&m, RCC_CSR) & CSR_LSIRDY, 0);

    // Started, it runs: 32 kHz, against which the reset prescalers' 32768
    // cycles are a little over a second.
    poke(&m, RCC_CSR, CSR_LSION);
    a_moment(&mut m);
    assert_ne!(peek(&m, RCC_CSR) & CSR_LSIRDY, 0);
    a_moment(&mut m);
    assert_eq!(rtcclk(&m), Rational::integer(32_000));
}

#[test]
fn starting_the_lse_starts_the_calendar() {
    let mut m = machine();
    poke(&m, RCC_BDCR, BDCR_RTCSEL_LSE | BDCR_RTCEN);
    run(&mut m, 2_000_000_000);
    assert_eq!(time_of_day(&m), 0, "stopped while the LSE is off");

    poke(&m, RCC_BDCR, peek(&m, RCC_BDCR) | BDCR_LSEON);
    a_moment(&mut m);
    assert_ne!(peek(&m, RCC_BDCR) & BDCR_LSERDY, 0, "LSERDY came up");
    a_moment(&mut m);
    assert_eq!(rtcclk(&m), Rational::integer(32_768));

    // The reset prescalers divide by 128 × 256: a second a second.
    run(&mut m, 5_000_000_000);
    assert_eq!(seconds(time_of_day(&m)), 5);

    // Clearing `RTCEN` stops it again, where it stood.
    poke(&m, RCC_BDCR, peek(&m, RCC_BDCR) & !BDCR_RTCEN);
    a_moment(&mut m);
    let held = time_of_day(&m);
    run(&mut m, 3_000_000_000);
    assert_eq!(time_of_day(&m), held, "RTCEN clear holds the calendar");
}

#[test]
fn hse_over_32_counts_at_its_own_rate_through_the_prescalers() {
    // RM0351 §6.4.29: `RTCSEL` = 11 is HSE / 32, here 250 kHz. A driver on
    // that clock programs PREDIV_A = 124 and PREDIV_S = 1999 for 1 Hz.
    let mut m = machine();
    poke(&m, RCC_CR, peek(&m, RCC_CR) | CR_HSEON);
    a_moment(&mut m);
    assert_ne!(peek(&m, RCC_CR) & CR_HSERDY, 0);
    poke(&m, RCC_BDCR, BDCR_RTCSEL_HSE | BDCR_RTCEN);
    a_moment(&mut m);
    assert_eq!(rtcclk(&m), Rational::integer(250_000));

    poke(&m, RTC_WPR, 0xca);
    poke(&m, RTC_WPR, 0x53);
    poke(&m, RTC_ISR, ISR_INIT);
    a_moment(&mut m);
    assert_ne!(peek(&m, RTC_ISR) & ISR_INITF, 0, "INITF on a running clock");
    poke(&m, RTC_PRER, 1999);
    poke(&m, RTC_PRER, (124 << 16) | 1999);
    poke(&m, RTC_ISR, 0);
    poke(&m, RTC_WPR, 0xff);
    let start = seconds(time_of_day(&m));

    run(&mut m, 7_000_000_000);
    assert_eq!(seconds(time_of_day(&m)) - start, 7);
}

#[test]
fn a_stopped_calendar_reads_zero_however_long_the_run() {
    // No oscillator, then an hour of virtual time: still midnight.
    let mut m = machine();
    poke(&m, RCC_BDCR, BDCR_RTCSEL_LSE | BDCR_RTCEN);
    for _ in 0..60 {
        run(&mut m, 60_000_000_000);
    }
    assert_eq!(time_of_day(&m), 0);
}

#[test]
fn a_snapshot_keeps_the_rtc_clock_stopped_or_running() {
    // Whether RTCCLK runs is RCC's registers and the `rtcen` level, and the
    // rate is the `rtcclk` domain's rating: all three come back.
    let mut stopped = machine();
    poke(&stopped, RCC_BDCR, BDCR_RTCSEL_LSE | BDCR_RTCEN);
    a_moment(&mut stopped);
    let image = stopped.save().expect("saves");

    let mut running = machine();
    poke(
        &running,
        RCC_BDCR,
        BDCR_RTCSEL_LSE | BDCR_RTCEN | BDCR_LSEON,
    );
    a_moment(&mut running);
    a_moment(&mut running);

    // Loading the stopped one over a running machine stops it.
    running.load(&image).expect("loads");
    assert_eq!(running.state_hash().unwrap(), stopped.state_hash().unwrap());
    a_moment(&mut running);
    run(&mut running, 2_000_000_000);
    assert_eq!(time_of_day(&running), 0);

    // And the other way about: a running RTC restored into a fresh machine
    // keeps counting at the LSE's rate.
    let mut source = machine();
    poke(&source, RCC_BDCR, BDCR_RTCSEL_LSE | BDCR_RTCEN | BDCR_LSEON);
    a_moment(&mut source);
    run(&mut source, 2_000_000_000);
    let image = source.save().expect("saves");
    let mut restored = machine();
    restored.load(&image).expect("loads");
    assert_eq!(restored.state_hash().unwrap(), source.state_hash().unwrap());
    run(&mut source, 3_000_000_000);
    run(&mut restored, 3_000_000_000);
    assert_eq!(time_of_day(&restored), time_of_day(&source));
    assert!(seconds(time_of_day(&restored)) >= 4);
}
