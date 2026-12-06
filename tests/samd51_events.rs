//! The `samd51j20a` board's event system and waveform outputs, end to end.
//!
//! One bare-metal program sets up three paths and sleeps:
//!
//! * the RTC's 32 Hz period event, through an asynchronous EVSYS channel,
//!   counted by TC0 (`EVACT = COUNT`);
//! * TC1's overflow every millisecond, through a resynchronised channel on
//!   its rising edges, toggling PA16 by the PORT's event action;
//! * TCC2 generating single-slope PWM on PA14, a 25% duty cycle, read back
//!   through the pin's input buffer.
//!
//! The program is assembled by GNU as for `-mcpu=cortex-m4` from the source
//! written out beside the bytes, and linked at 0x400; `image` puts the
//! vector table in front of it.

#![cfg(feature = "machine-samd51j20a")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// The initial stack pointer: the top of SRAM.
const STACK: u32 = 0x2004_0000;
/// Where the program is linked.
const ENTRY: usize = 0x400;

/// ```text
/// @ RTC_PER2 (32 Hz of the 1.024 kHz CLK_RTC_OSC OSC32KCTRL resets to) on
/// @ asynchronous channel 0 to TC0's EVU, which counts events. TC1_OVF
/// @ (MFRQ, every millisecond) on channel 1, resynchronised, rising edges,
/// @ to PORT_EV0, which toggles PA16. TCC2 in NPWM with PER = 99
/// @ and CC0 = 25 on PA14 (function F, TCC2/WO[0]). The core sleeps in WFI.
///         .syntax unified
///         .thumb
///         .equ RTC,   0x40002400
///         .equ TC0,   0x40003800
///         .equ TC1,   0x40003c00
///         .equ PORT,  0x41008000
///         .equ EVSYS, 0x4100e000
///         .equ TCC2,  0x42000c00
/// reset:
///         ldr     r0, =EVSYS
///         movs    r1, #1
///         str     r1, [r0, #0x1d0]        @ USER44 (TC0 EVU): channel 0
///         movw    r1, #0x0206
///         str     r1, [r0, #0x20]         @ CHANNEL0: ASYNCHRONOUS, RTC_PER2
///         movs    r1, #2
///         str     r1, [r0, #0x124]        @ USER1 (PORT EV0): channel 1
///         movw    r1, #0x054c
///         str     r1, [r0, #0x28]         @ CHANNEL1: RESYNC, RISING, TC1_OVF
///         ldr     r0, =PORT
///         mov     r1, #0x10000
///         str     r1, [r0, #0x08]         @ DIRSET: PA16
///         movs    r1, #0xf0
///         str     r1, [r0, #0x2c]         @ EVCTRL: PORTEI0, TGL, PID 16
///         movs    r1, #5
///         strb    r1, [r0, #0x37]         @ PMUX7: PA14 on function F
///         movs    r1, #3
///         strb    r1, [r0, #0x4e]         @ PINCFG14: PMUXEN | INEN
///         ldr     r0, =RTC
///         movs    r1, #0x04
///         str     r1, [r0, #0x04]         @ EVCTRL: PEREO2
///         movw    r1, #0x0102
///         strh    r1, [r0, #0x00]         @ CTRLA: MODE0, DIV1, ENABLE
///         ldr     r0, =TC0
///         movs    r1, #0x22
///         strh    r1, [r0, #0x06]         @ EVCTRL: TCEI, EVACT = COUNT
///         movs    r1, #2
///         str     r1, [r0, #0x00]         @ CTRLA: COUNT16, ENABLE
///         ldr     r0, =TC1
///         movs    r1, #1
///         strb    r1, [r0, #0x0c]         @ WAVE: MFRQ
///         movw    r1, #47999
///         strh    r1, [r0, #0x1c]         @ CC0: 1 ms of 48 MHz
///         mov     r1, #0x100
///         strh    r1, [r0, #0x06]         @ EVCTRL: OVFEO
///         movs    r1, #2
///         str     r1, [r0, #0x00]         @ CTRLA: ENABLE
///         ldr     r0, =TCC2
///         movs    r1, #2
///         str     r1, [r0, #0x3c]         @ WAVE: NPWM
///         movs    r1, #99
///         str     r1, [r0, #0x40]         @ PER
///         movs    r1, #25
///         str     r1, [r0, #0x44]         @ CC0
///         movw    r1, #0x0502
///         str     r1, [r0, #0x00]         @ CTRLA: DIV64, ENABLE
/// 1:      wfi
///         b       1b
/// ```
const EVENTS: [u8; 144] = [
    0x1d, 0x48, 0x01, 0x21, 0xc0, 0xf8, 0xd0, 0x11, 0x40, 0xf2, 0x06, 0x21, 0x01, 0x62, 0x02, 0x21,
    0xc0, 0xf8, 0x24, 0x11, 0x40, 0xf2, 0x4c, 0x51, 0x81, 0x62, 0x18, 0x48, 0x4f, 0xf4, 0x80, 0x31,
    0x81, 0x60, 0xf0, 0x21, 0xc1, 0x62, 0x05, 0x21, 0x80, 0xf8, 0x37, 0x10, 0x03, 0x21, 0x80, 0xf8,
    0x4e, 0x10, 0x13, 0x48, 0x04, 0x21, 0x41, 0x60, 0x40, 0xf2, 0x02, 0x11, 0x01, 0x80, 0x11, 0x48,
    0x22, 0x21, 0xc1, 0x80, 0x02, 0x21, 0x01, 0x60, 0x0f, 0x48, 0x01, 0x21, 0x01, 0x73, 0x4b, 0xf6,
    0x7f, 0x31, 0x81, 0x83, 0x4f, 0xf4, 0x80, 0x71, 0xc1, 0x80, 0x02, 0x21, 0x01, 0x60, 0x0b, 0x48,
    0x02, 0x21, 0xc1, 0x63, 0x63, 0x21, 0x01, 0x64, 0x19, 0x21, 0x41, 0x64, 0x40, 0xf2, 0x02, 0x51,
    0x01, 0x60, 0x30, 0xbf, 0xfd, 0xe7, 0x00, 0x00, 0x00, 0xe0, 0x00, 0x41, 0x00, 0x80, 0x00, 0x41,
    0x00, 0x24, 0x00, 0x40, 0x00, 0x38, 0x00, 0x40, 0x00, 0x3c, 0x00, 0x40, 0x00, 0x0c, 0x00, 0x42,
];

fn image(program: &[u8]) -> Vec<u8> {
    let mut image = vec![0u8; ENTRY + program.len()];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY as u32 | 1).to_le_bytes());
    image[ENTRY..].copy_from_slice(program);
    image
}

/// `RSEMU_V7M_ENGINE` picks the core's engine, as in `samd51_board.rs`.
fn engine_from_env(options: &mut rsemu::machine::BuildOptions) {
    if let Ok(engine) = std::env::var("RSEMU_V7M_ENGINE") {
        options
            .resolve
            .params
            .push((String::from("engine"), engine));
    }
}

fn boot(firmware: Vec<u8>) -> Machine {
    let entry = catalog::machine("samd51j20a").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    engine_from_env(&mut options);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("samd51j20a does not realize: {e}"))
}

fn run_us(m: &mut Machine, us: u64) {
    m.run_for(GlobalTime::from_nanos(us * 1000))
        .expect("it runs");
}

fn peek(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .expect("something answers")
}

/// Boot the program and let it set everything up.
fn booted() -> Machine {
    let mut m = boot(image(&EVENTS));
    run_us(&mut m, 5_000);
    assert_eq!(peek(&m, TCC2_CTRLA), 0x502, "the program has run");
    m
}

const TC0_COUNT: u64 = 0x4000_3814;
const PORT_OUT: u64 = 0x4100_8010;
const PORT_IN: u64 = 0x4100_8020;
const EVSYS_CHINTFLAG1: u64 = 0x4100_e02c;
const TCC2_CTRLA: u64 = 0x4200_0c00;

#[test]
fn rtc_periods_are_counted_by_a_tc_through_the_event_system() {
    let mut m = booted();
    let start = peek(&m, TC0_COUNT) & 0xffff;
    // 32 events a second.
    run_us(&mut m, 1_000_000);
    assert_eq!((peek(&m, TC0_COUNT) & 0xffff) - start, 32);
}

#[test]
fn a_tc_overflow_toggles_a_pin_by_the_ports_event_action() {
    let mut m = booted();
    let pa16 = |m: &Machine| peek(m, PORT_OUT) >> 16 & 1;
    let mut last = pa16(&m);
    let mut toggles = 0;
    // Every 100 µs for 10 ms.
    for _ in 0..100 {
        run_us(&mut m, 100);
        let now = pa16(&m);
        toggles += u32::from(now != last);
        last = now;
    }
    assert_eq!(toggles, 10, "one toggle a millisecond");
    assert_eq!(
        peek(&m, EVSYS_CHINTFLAG1) >> 16 & 0x2,
        0x2,
        "CHINTFLAG1.EVD"
    );
}

#[test]
fn tcc2_drives_a_quarter_duty_pwm_onto_its_pin() {
    let mut m = booted();
    // 48 MHz / 64 / 100: a period of 133.3 µs; sample every microsecond
    // for ten periods.
    let mut high = 0;
    let samples = 1333;
    for _ in 0..samples {
        run_us(&mut m, 1);
        high += peek(&m, PORT_IN) >> 14 & 1;
    }
    assert!(
        (high as i64 - samples / 4).abs() <= 10,
        "{high} of {samples} samples high: not a 25% duty cycle"
    );
}

#[test]
fn a_snapshot_restores_the_event_routing() {
    let mut a = booted();
    run_us(&mut a, 40_000);
    let snapshot = a.save().expect("a snapshot");
    let hash = a.state_hash().expect("a hash");
    let mut b = boot(image(&EVENTS));
    b.load(&snapshot).expect("it restores");
    assert_eq!(b.state_hash().expect("a hash"), hash);
    run_us(&mut a, 60_000);
    run_us(&mut b, 60_000);
    assert_eq!(peek(&a, TC0_COUNT), peek(&b, TC0_COUNT));
    assert_eq!(peek(&a, PORT_OUT), peek(&b, PORT_OUT));
    assert_eq!(
        a.state_hash().expect("a hash"),
        b.state_hash().expect("a hash"),
        "and runs on alike"
    );
}
