//! Two Cortex-M33 cores on one crystal and an `rp.timer` on a tick derived
//! from it: that the timer is **read where the reading core stands**, and
//! that an alarm reaches a sleeping core **on the alarm's tick** — not at the
//! scheduling round's boundary, which on a crystal two processors share is
//! where a lazily advanced device is otherwise caught up to
//! (`Scheduler::arm_live_cursors`, "Not on a shared crystal").
//!
//! This is the smallest form of what pico-sdk's `sleep_ms` rests on. Its
//! `sleep_until` arms an alarm a few microseconds short of the target, waits
//! for it in `WFE`, and closes the gap in `busy_wait_until`, a loop on
//! `TIMERAWH`/`TIMERAWL`. With the counter read at the round's start that
//! loop ended at the first round boundary past its target — a `sleep_ms(105)`
//! measured 105 407 µs — and an alarm armed in the middle of a round was not
//! looked at until the round closed. `tests/rp2350_timing.rs` asserts the
//! same thing through the SDK itself.
//!
//! Each program measures the wait twice: with the timer, and with the core's
//! own SysTick, which counts the processor clock and so is an independent
//! account of how long the core really waited — 150 cycles a microsecond.
//!
//! The machine is written inline: it is a statement about the seam, not a
//! board. The programs are assembled by hand (Armv8-M Architecture Reference
//! Manual, DDI 0553, for the encodings; the RP2350 datasheet §12.8 for the
//! timer). No emulator source of any licence was consulted.

#![cfg(all(feature = "cpu-arm-v8m", feature = "dev-rp2350"))]

use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::arm::v7m::ArmV7m;
use rsemu::machine::{Machine, catalog};

/// The board, less its second core: `SECOND_CORE` goes where the marker is.
const BOARD: &str = r#"
machine "rp2350-sleep" {
  osc xosc = 12000000 Hz
  space mem { width = 32 }

  # 150 MHz and a microsecond, both off the one crystal, as pico-sdk leaves
  # an RP2350.
  object clk_sys     "clock" { clock = xosc * 25 / 2 }
  object tick_timer0 "clock" { clock = xosc / 12 }

  object cpu0 "cpu.arm.v7m" {
    clock = clk_sys, space = mem
    part = "cortex-m33", security = "secure-only"
    idau = "rp2350", sau-regions = 8, mpu-regions = 8
  }
  @SECOND_CORE@

  object sram   "ram"      { size = 64K }
  object timer0 "rp.timer" { clock = tick_timer0 }
  map mem 0x00000000 size 64K    = sram
  map mem 0x400b0000 size 0x4000 = timer0

  wire timer0.irq0 -> cpu0.irq0
  wire timer0.irq1 -> cpu0.irq1
}
"#;

const SECOND_CORE: &str = r#"object cpu1 "cpu.arm.v7m" {
    clock = clk_sys, space = mem
    part = "cortex-m33", security = "secure-only"
    idau = "rp2350", sau-regions = 8, mpu-regions = 8
  }"#;

const STACK: u32 = 0x8000;
const CORE0: u32 = 0x1000;
const CORE1: u32 = 0x2000;
const FAULT: u32 = 0x3000;
const ALARM0_HANDLER: u32 = 0x3100;
const ALARM1_HANDLER: u32 = 0x3200;

const TIMER0: u32 = 0x400b_0000;
const TIMER_INTR: u64 = 0x400b_003c;
const TIMER_ARMED: u64 = 0x400b_0020;
const TIMER_INTE: u64 = 0x400b_0040;
const SYST_CSR: u32 = 0xe000_e010;
const NVIC_ISER0: u32 = 0xe000_e100;

/// Processor cycles in a microsecond.
const CYCLES_PER_US: u32 = 150;

/// What the second core does while the first one waits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Other {
    /// `b .`
    Busy,
    /// `wfi` for ever.
    Asleep,
    /// There is no second core. The first then has its crystal to itself
    /// and the scheduler catches the timer up to it as it runs, so this is
    /// the case that was always right — and has to stay the same to the
    /// cycle now that the timer also answers from where its reader stands.
    Absent,
}

const OTHERS: [Other; 3] = [Other::Busy, Other::Asleep, Other::Absent];

fn board(other: Other) -> (Machine, Arc<ArmV7m>, Option<Arc<ArmV7m>>) {
    let cores: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    bindings.replace("cpu.arm.v7m", move |props| {
        let cpu = Arc::new(ArmV7m::from_props(props)?);
        kept.push(&cpu);
        Ok(cpu)
    });
    let options = rsemu::machine::BuildOptions::new()
        .with_classes(catalog::classes())
        .with_bindings(bindings);
    let registry = catalog::registry().expect("a registry");
    let second = if other == Other::Absent {
        ""
    } else {
        SECOND_CORE
    };
    let source = BOARD.replace("@SECOND_CORE@", second);
    let machine = rsemu::machine::build("rp2350-sleep.machine", &source, &registry, &options)
        .unwrap_or_else(|e| panic!("the fixture does not realize: {e}"));
    let all = cores.all();
    assert_eq!(all.len(), if other == Other::Absent { 1 } else { 2 });
    (machine, Arc::clone(&all[0]), all.get(1).cloned())
}

fn load(cpu: &ArmV7m, addr: u32, code: &[u16]) {
    let space = cpu.space().expect("a bound core has a space");
    for (i, half) in code.iter().enumerate() {
        space
            .write_bytes(
                u64::from(addr) + 2 * i as u64,
                &half.to_le_bytes(),
                MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
            )
            .expect("RAM");
    }
}

fn word(cpu: &ArmV7m, addr: u32, value: u32) {
    cpu.space()
        .unwrap()
        .write_bytes(
            u64::from(addr),
            &value.to_le_bytes(),
            MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
        )
        .expect("RAM");
}

fn peek(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("mem")
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .expect("a word read")
}

/// Both cores out of reset through one vector table, core 0 at `CORE0` and
/// core 1 at `CORE1` doing `other`; core 0 with `r0` on the timer, `r1` on
/// SysTick, and SysTick free-running on the processor clock.
fn boot(cpu0: &ArmV7m, cpu1: Option<&ArmV7m>, other: Other) {
    word(cpu0, 0, STACK);
    word(cpu0, 4, CORE0 | 1);
    for n in 2..16 {
        word(cpu0, n * 4, FAULT | 1);
    }
    word(cpu0, 16 * 4, ALARM0_HANDLER | 1);
    word(cpu0, 17 * 4, ALARM1_HANDLER | 1);
    load(cpu0, FAULT, &[0xe7fe]); // b .
    match other {
        Other::Busy => load(cpu0, CORE1, &[0xe7fe]), // b .
        Other::Asleep => load(cpu0, CORE1, &[0xbf30, 0xe7fd]), // wfi ; b .-2
        Other::Absent => {}
    }
    cpu0.step();
    if let Some(cpu1) = cpu1 {
        cpu1.step();
        cpu1.set_pc(CORE1);
        cpu1.set_reg(13, STACK - 0x1000);
    }
    assert_eq!(cpu0.pc(), CORE0);
    cpu0.set_reg(0, TIMER0);
    cpu0.set_reg(1, SYST_CSR);
    cpu0.with_sys(|s| {
        // `SYST_RVR`, `SYST_CVR`, then `SYST_CSR` = ENABLE | CLKSOURCE.
        assert!(s.write_word(SYST_CSR + 4, 0x00ff_ffff));
        assert!(s.write_word(SYST_CSR + 8, 0));
        assert!(s.write_word(SYST_CSR, 0b101));
    });
}

/// SysTick counts down through 24 bits: the cycles from reading `from` to
/// reading `to`.
fn cycles(from: u32, to: u32) -> u32 {
    from.wrapping_sub(to) & 0x00ff_ffff
}

/// A busy wait on the timer — `busy_wait_until` — ends on its target, and
/// took the processor that long.
fn busy_wait(other: Other, burn: u32, wait_us: u32) {
    let (mut machine, cpu0, cpu1) = board(other);
    // Burn `r2` iterations first, so that the wait starts and ends in the
    // middle of a scheduling round rather than on its edge.
    //
    //  0: subs r2, #1
    //  2: bne  0
    //  4: ldr  r2, [r0, #0x28]     ; t0 = TIMERAWL
    //  6: ldr  r4, [r1, #8]        ; SYST_CVR
    //  8: adds r3, r2, r7          ; target = t0 + wait
    //  a: ldr  r5, [r0, #0x28]
    //  c: cmp  r5, r3
    //  e: bcc  a
    // 10: ldr  r6, [r1, #8]        ; SYST_CVR
    // 12: b    .
    load(
        &cpu0,
        CORE0,
        &[
            0x3a01, 0xd1fd, 0x6a82, 0x688c, 0x19d3, 0x6a85, 0x429d, 0xd3fc, 0x688e, 0xe7fe,
        ],
    );
    boot(&cpu0, cpu1.as_deref(), other);
    cpu0.set_reg(2, burn);
    cpu0.set_reg(7, wait_us);
    machine
        .run_for(GlobalTime::from_nanos(4_000_000))
        .expect("it runs");
    assert_eq!(cpu0.pc(), CORE0 + 0x12, "{other:?}: the wait is over");

    let (t0, target, seen) = (cpu0.reg(2), cpu0.reg(3), cpu0.reg(5));
    assert!(t0 % 1000 > 50, "{other:?}: t0 = {t0} is not mid-round");
    // One trip round the loop is a few cycles of a 150-cycle tick, so the
    // first reading at or past the target is the target.
    assert_eq!(
        seen, target,
        "{other:?}: from {t0}, the loop left at {seen}"
    );
    // The first reading fell somewhere inside its tick, so the wait is up
    // to one tick short of `wait_us` whole ones, and a few cycles of loop
    // long.
    let took = cycles(cpu0.reg(4), cpu0.reg(6));
    let whole = wait_us * CYCLES_PER_US;
    assert!(
        (whole - CYCLES_PER_US..=whole + 16).contains(&took),
        "{other:?}: a {wait_us} us wait took {took} cycles"
    );
}

#[test]
fn a_busy_wait_on_the_timer_ends_on_its_target() {
    for other in OTHERS {
        busy_wait(other, 20_000, 250);
        busy_wait(other, 31_000, 1_700);
    }
}

/// An alarm armed in the middle of a round wakes `wfi` on its tick, with
/// another alarm's interrupt taken and returned from on the way.
fn alarm_wakes(other: Other, burn: u32, wait_us: u32, unrelated_us: u32) {
    let (mut machine, cpu0, cpu1) = board(other);
    //  0: subs r2, #1
    //  2: bne  0
    //  4: ldr  r2, [r0, #0x28]     ; t0 = TIMERAWL
    //  6: adds r3, r2, r7          ; target = t0 + wait
    //  8: adds r5, r2, r6
    //  a: str  r5, [r0, #0x14]     ; ALARM1 = t0 + unrelated
    //  c: str  r3, [r0, #0x10]     ; ALARM0 = target
    //  e: ldr  r4, [r1, #8]        ; SYST_CVR
    // 10: wfi
    // 12: cmp  r7, #0              ; cleared by ALARM0's handler
    // 14: bne  10
    // 16: b    .
    load(
        &cpu0,
        CORE0,
        &[
            0x3a01, 0xd1fd, 0x6a82, 0x19d3, 0x1995, 0x6145, 0x6103, 0x688c, 0xbf30, 0x2f00, 0xd1fc,
            0xe7fe,
        ],
    );
    // r4-r7 are not stacked, so what a handler leaves in them stays.
    //
    //     ldr  r6, [r1, #8]        ; SYST_CVR
    //     ldr  r5, [r0, #0x28]     ; TIMERAWL
    //     movs r7, #1
    //     str  r7, [r0, #0x3c]     ; INTR: acknowledge alarm 0
    //     movs r7, #0
    //     bx   lr
    load(
        &cpu0,
        ALARM0_HANDLER,
        &[0x688e, 0x6a85, 0x2701, 0x63c7, 0x2700, 0x4770],
    );
    //     movs r2, #2
    //     str  r2, [r0, #0x3c]     ; INTR: acknowledge alarm 1
    //     bx   lr
    load(&cpu0, ALARM1_HANDLER, &[0x2202, 0x63c2, 0x4770]);
    boot(&cpu0, cpu1.as_deref(), other);
    cpu0.set_reg(2, burn);
    cpu0.set_reg(6, unrelated_us);
    cpu0.set_reg(7, wait_us);
    cpu0.with_sys(|s| assert!(s.write_word(NVIC_ISER0, 0b11)));
    machine
        .space("mem")
        .expect("mem")
        .write(
            TIMER_INTE,
            Width::U32,
            0b11,
            MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
        )
        .expect("INTE");
    machine
        .run_for(GlobalTime::from_nanos(5_000_000))
        .expect("it runs");
    assert_eq!(cpu0.pc(), CORE0 + 0x16, "{other:?}: woken, and done");
    assert_eq!(peek(&machine, TIMER_INTR), 0, "both were acknowledged");
    assert_eq!(peek(&machine, TIMER_ARMED), 0);

    let target = cpu0.reg(3);
    let t0 = target.wrapping_sub(wait_us);
    assert!(t0 % 1000 > 50, "{other:?}: t0 = {t0} is not mid-round");
    // The handler's first instructions run a dozen cycles after the alarm:
    // exception entry, and the load before this one.
    let seen = cpu0.reg(5);
    assert_eq!(
        seen, target,
        "{other:?}: armed at {t0} for {target}, the handler read {seen}"
    );
    // From arming to the handler: the wait, less where in its tick the
    // first reading fell, plus exception entry.
    let took = cycles(cpu0.reg(4), cpu0.reg(6));
    let whole = wait_us * CYCLES_PER_US;
    assert!(
        (whole - CYCLES_PER_US - 8..=whole + 40).contains(&took),
        "{other:?}: a {wait_us} us alarm arrived after {took} cycles"
    );
}

#[test]
fn an_alarm_wakes_a_sleeping_core_on_its_tick() {
    for other in OTHERS {
        // Inside one round; across a round boundary; and with the other
        // alarm's interrupt first, last and in between.
        alarm_wakes(other, 20_000, 300, 100);
        alarm_wakes(other, 20_000, 1_300, 1_000);
        alarm_wakes(other, 31_000, 50, 2_000);
        alarm_wakes(other, 31_000, 2_250, 17);
    }
}
