//! The `samd51j20a` board's DAC, AC and FREQM, end to end, with no corpus.
//!
//! * DAC0 converts a value and ADC0 converts DAC0's output back through its
//!   internal input; the AC compares a level the host puts on AIN0 with
//!   DAC0, drives the result onto PA12, and follows DAC0 as it moves.
//! * The FREQM counts the 48 MHz DFLL against a 32.768 kHz reference.
//!
//! The programs are assembled by GNU as for `-mcpu=cortex-m4` from the
//! source written out beside the bytes, and linked at 0x400; `image` puts the
//! vector table in front of them, as in `samd51_board.rs`.

#![cfg(feature = "machine-samd51j20a")]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::samd51::ac::{AC_PORT, Ac};
use rsemu::dev::samd51::dac::{DAC_PORT, Dac};
use rsemu::dev::samd51::periph::Shared;
use rsemu::machine::{Machine, catalog};

/// The initial stack pointer: the top of SRAM.
const STACK: u32 = 0x2004_0000;
/// Where the programs are linked.
const ENTRY: usize = 0x400;

/// ```text
/// @ GCLK channels 32 (AC), 40 (ADC0) and 42 (DAC) on generator 0. DAC0
/// @ converts 2048; ADC0 converts its DAC input against VDDANA into 0x20001000.
/// @ AC comparator 0, continuous, compares AIN0 (the host's level) with DAC0,
/// @ its output on PA12 (function M): STATUSA at 0x20001004 and PORT.IN at
/// @ 0x20001008. Then DAC0 converts 4095, the comparator falls, and STATUSA
/// @ and PORT.IN go to 0x2000100c and 0x20001010; 0x600d at 0x20001100.
///         .syntax unified
///         .thumb
///         .equ GCLK, 0x40001c00
///         .equ PORT, 0x41008000
///         .equ AC,   0x42002000
///         .equ ADC0, 0x43001c00
///         .equ DAC,  0x43002400
/// reset:
///         ldr     r0, =GCLK
///         movs    r1, #0x40               @ CHEN, generator 0
///         str     r1, [r0, #0x100]        @ PCHCTRL32: AC
///         str     r1, [r0, #0x120]        @ PCHCTRL40: ADC0
///         str     r1, [r0, #0x128]        @ PCHCTRL42: DAC
///         ldr     r0, =DAC
///         movs    r1, #2
///         strh    r1, [r0, #0x0c]         @ DACCTRL0: ENABLE
///         strb    r1, [r0, #0x00]         @ CTRLA: ENABLE
/// 1:      ldrb    r1, [r0, #0x07]         @ STATUS
///         tst     r1, #1
///         beq     1b                      @ until READY0
///         movw    r1, #2048
///         strh    r1, [r0, #0x10]         @ DATA0
/// 1:      ldrb    r1, [r0, #0x07]
///         tst     r1, #4
///         beq     1b                      @ until EOC0
///         ldr     r2, =ADC0
///         movs    r1, #3
///         strb    r1, [r2, #0x08]         @ REFCTRL: INTVCC1 (VDDANA)
///         movs    r1, #0x1e
///         strh    r1, [r2, #0x04]         @ INPUTCTRL: MUXPOS = DAC
///         movs    r1, #2
///         strh    r1, [r2, #0x00]         @ CTRLA: ENABLE
///         strb    r1, [r2, #0x14]         @ SWTRIG: START
/// 1:      ldrb    r1, [r2, #0x2e]         @ INTFLAG
///         tst     r1, #1
///         beq     1b                      @ until RESRDY
///         ldrh    r1, [r2, #0x40]         @ RESULT
///         ldr     r4, =0x20001000
///         str     r1, [r4, #0]
///         ldr     r3, =PORT
///         movs    r1, #0x0c
///         strb    r1, [r3, #0x36]         @ PMUX6: PA12 on function M
///         movs    r1, #3
///         strb    r1, [r3, #0x4c]         @ PINCFG12: PMUXEN, INEN
///         ldr     r2, =AC
///         ldr     r1, =0x20030702         @ OUT SYNC, SPEED, MUXNEG DAC, MUXPOS PIN0, ENABLE
///         str     r1, [r2, #0x10]         @ COMPCTRL0
///         movs    r1, #2
///         strb    r1, [r2, #0x00]         @ CTRLA: ENABLE
/// 1:      ldrb    r1, [r2, #0x08]         @ STATUSB
///         tst     r1, #1
///         beq     1b                      @ until READY0
///         ldrb    r1, [r2, #0x07]         @ STATUSA
///         str     r1, [r4, #4]
///         ldr     r1, [r3, #0x20]         @ IN
///         str     r1, [r4, #8]
///         movw    r1, #4095
///         strh    r1, [r0, #0x10]         @ DATA0
/// 1:      ldrb    r1, [r2, #0x07]
///         tst     r1, #1
///         bne     1b                      @ until STATE0 falls
///         str     r1, [r4, #12]
///         ldr     r1, [r3, #0x20]
///         str     r1, [r4, #16]
///         movw    r1, #0x600d
///         str     r1, [r4, #0x100]
/// done:   b       done
///         .ltorg
/// ```
const ANALOG: [u8; 180] = [
    0x25, 0x48, 0x40, 0x21, 0xc0, 0xf8, 0x00, 0x11, 0xc0, 0xf8, 0x20, 0x11, 0xc0, 0xf8, 0x28, 0x11,
    0x22, 0x48, 0x02, 0x21, 0x81, 0x81, 0x01, 0x70, 0xc1, 0x79, 0x11, 0xf0, 0x01, 0x0f, 0xfb, 0xd0,
    0x40, 0xf6, 0x00, 0x01, 0x01, 0x82, 0xc1, 0x79, 0x11, 0xf0, 0x04, 0x0f, 0xfb, 0xd0, 0x1c, 0x4a,
    0x03, 0x21, 0x11, 0x72, 0x1e, 0x21, 0x91, 0x80, 0x02, 0x21, 0x11, 0x80, 0x11, 0x75, 0x92, 0xf8,
    0x2e, 0x10, 0x11, 0xf0, 0x01, 0x0f, 0xfa, 0xd0, 0xb2, 0xf8, 0x40, 0x10, 0x15, 0x4c, 0x21, 0x60,
    0x15, 0x4b, 0x0c, 0x21, 0x83, 0xf8, 0x36, 0x10, 0x03, 0x21, 0x83, 0xf8, 0x4c, 0x10, 0x13, 0x4a,
    0x13, 0x49, 0x11, 0x61, 0x02, 0x21, 0x11, 0x70, 0x11, 0x7a, 0x11, 0xf0, 0x01, 0x0f, 0xfb, 0xd0,
    0xd1, 0x79, 0x61, 0x60, 0x19, 0x6a, 0xa1, 0x60, 0x40, 0xf6, 0xff, 0x71, 0x01, 0x82, 0xd1, 0x79,
    0x11, 0xf0, 0x01, 0x0f, 0xfb, 0xd1, 0xe1, 0x60, 0x19, 0x6a, 0x21, 0x61, 0x46, 0xf2, 0x0d, 0x01,
    0xc4, 0xf8, 0x00, 0x11, 0xfe, 0xe7, 0x00, 0x00, 0x00, 0x1c, 0x00, 0x40, 0x00, 0x24, 0x00, 0x43,
    0x00, 0x1c, 0x00, 0x43, 0x00, 0x10, 0x00, 0x20, 0x00, 0x80, 0x00, 0x41, 0x00, 0x20, 0x00, 0x42,
    0x02, 0x07, 0x03, 0x20,
];

/// ```text
/// @ Generator 3 on OSCULP32K (32.768 kHz) for channel 6, FREQM's reference;
/// @ channel 5, the measured clock, on generator 0 (the DFLL48M, 48 MHz). The
/// @ FREQM counts for REFNUM = 100 reference periods; VALUE and INTFLAG go to
/// @ 0x20001000 and 0x20001004, then 0x600d to 0x20001100.
///         .syntax unified
///         .thumb
///         .equ GCLK,  0x40001c00
///         .equ FREQM, 0x40002c00
/// reset:
///         ldr     r0, =GCLK
///         movw    r1, #0x104              @ GENEN, SRC = OSCULP32K
///         str     r1, [r0, #0x2c]         @ GENCTRL3
///         movs    r1, #0x40               @ CHEN, generator 0
///         str     r1, [r0, #0x94]         @ PCHCTRL5: FREQM_MSR
///         movs    r1, #0x43               @ CHEN, generator 3
///         str     r1, [r0, #0x98]         @ PCHCTRL6: FREQM_REF
///         ldr     r0, =FREQM
///         movs    r1, #100
///         strh    r1, [r0, #0x02]         @ CFGA: REFNUM
///         movs    r1, #2
///         strb    r1, [r0, #0x00]         @ CTRLA: ENABLE
///         movs    r1, #1
///         strb    r1, [r0, #0x01]         @ CTRLB: START
/// 1:      ldrb    r1, [r0, #0x0b]         @ STATUS
///         tst     r1, #1
///         bne     1b                      @ until BUSY falls
///         ldr     r4, =0x20001000
///         ldr     r1, [r0, #0x10]         @ VALUE
///         str     r1, [r4, #0]
///         ldrb    r1, [r0, #0x0a]         @ INTFLAG
///         str     r1, [r4, #4]
///         movw    r1, #0x600d
///         str     r1, [r4, #0x100]
/// done:   b       done
///         .ltorg
/// ```
const FREQM: [u8; 76] = [
    0x0f, 0x48, 0x40, 0xf2, 0x04, 0x11, 0xc1, 0x62, 0x40, 0x21, 0xc0, 0xf8, 0x94, 0x10, 0x43, 0x21,
    0xc0, 0xf8, 0x98, 0x10, 0x0b, 0x48, 0x64, 0x21, 0x41, 0x80, 0x02, 0x21, 0x01, 0x70, 0x01, 0x21,
    0x41, 0x70, 0xc1, 0x7a, 0x11, 0xf0, 0x01, 0x0f, 0xfb, 0xd1, 0x07, 0x4c, 0x01, 0x69, 0x21, 0x60,
    0x81, 0x7a, 0x61, 0x60, 0x46, 0xf2, 0x0d, 0x01, 0xc4, 0xf8, 0x00, 0x11, 0xfe, 0xe7, 0x00, 0x00,
    0x00, 0x1c, 0x00, 0x40, 0x00, 0x2c, 0x00, 0x40, 0x00, 0x10, 0x00, 0x20,
];

/// A flash image: the vector table — the stack and the reset vector at
/// `ENTRY` — then `program` at `ENTRY`.
fn image(program: &[u8]) -> Vec<u8> {
    let mut image = vec![0u8; ENTRY + program.len()];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY as u32 | 1).to_le_bytes());
    image[ENTRY..].copy_from_slice(program);
    image
}

/// The core's execution engine for this run: the board's default, the
/// interpreter, unless `RSEMU_V7M_ENGINE` names another.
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

/// The handle the device at `path` publishes as `port`, as a `T`.
fn handle<T: std::any::Any + Send + Sync>(
    m: &Machine,
    path: &str,
    port: rsemu::core::device::ExportId,
) -> Arc<T> {
    let export = m
        .device(path)
        .unwrap_or_else(|| panic!("the board has `{path}`"))
        .device()
        .export(port)
        .expect("it publishes its handle");
    Arc::clone(export.opaque().expect("an opaque handle"))
        .downcast::<T>()
        .expect("the handle's type")
}

#[test]
fn the_dac_feeds_the_adc_and_the_ac_follows_it() {
    let mut m = boot(image(&ANALOG));
    handle::<Shared<Ac>>(&m, "ac", AC_PORT)
        .p
        .set_millivolts(0, 2000);
    run_us(&mut m, 3_000);
    assert_eq!(peek(&m, 0x2000_1100), 0x600d, "the program finished");
    // 2048 × 3300 / 4095 = 1650 mV, and back: 1650 × 4096 / 3300.
    assert_eq!(peek(&m, 0x2000_1000), 2048, "ADC0 read DAC0's output");
    assert_eq!(
        peek(&m, 0x2000_1004) & 1,
        1,
        "2.0 V on AIN0 is above 1.65 V"
    );
    assert_eq!(peek(&m, 0x2000_1008) >> 12 & 1, 1, "and PA12 is high");
    assert_eq!(peek(&m, 0x2000_100c) & 1, 0, "below 3.3 V");
    assert_eq!(peek(&m, 0x2000_1010) >> 12 & 1, 0, "and PA12 is low");
    let dac = handle::<Shared<Dac>>(&m, "dac", DAC_PORT);
    assert_eq!(dac.p.millivolts(0), Some(3300));
    assert_eq!(dac.p.millivolts(1), None, "DAC1 never enabled");
}

#[test]
fn the_freqm_counts_the_dfll_against_the_ulp_oscillator() {
    let mut m = boot(image(&FREQM));
    run_us(&mut m, 6_000);
    assert_eq!(peek(&m, 0x2000_1100), 0x600d, "the measurement ended");
    // 100 × 48 MHz / 32.768 kHz = 146484.375.
    assert_eq!(peek(&m, 0x2000_1000), 146_484);
    assert_eq!(peek(&m, 0x2000_1004), 1, "INTFLAG.DONE");
}

#[test]
fn a_snapshot_carries_the_analog_levels() {
    let firmware = image(&ANALOG);
    let mut a = boot(firmware.clone());
    handle::<Shared<Ac>>(&a, "ac", AC_PORT)
        .p
        .set_millivolts(0, 2000);
    run_us(&mut a, 1_000);
    let snapshot = a.save().expect("a snapshot");
    let hash = a.state_hash().expect("a hash");
    let mut b = boot(firmware);
    b.load(&snapshot).expect("it restores");
    assert_eq!(b.state_hash().expect("a hash"), hash);
    run_us(&mut a, 2_000);
    run_us(&mut b, 2_000);
    assert_eq!(
        b.state_hash().unwrap(),
        a.state_hash().unwrap(),
        "and runs on alike"
    );
    assert_eq!(peek(&b, 0x2000_1100), 0x600d);
}
