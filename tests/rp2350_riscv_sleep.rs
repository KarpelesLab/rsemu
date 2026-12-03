//! `tests/rp2350_sleep.rs` on the Hazard3 cores: two harts on one crystal
//! and an `rp.timer` on a tick derived from it, with the timer **read where
//! the reading hart stands** and an alarm reaching a hart asleep in `wfi`
//! **on the alarm's tick**, not at the scheduling round's boundary.
//!
//! The Arm test's programs and assertions, for the other processor pair. Each
//! program measures the wait twice: with the timer, and with the hart's own
//! `mcycle`, which counts the processor clock and so is an independent
//! account of how long the hart really waited — 150 cycles a microsecond.
//! The alarms reach the hart as Xh3irq external interrupts 0 and 1, as
//! TIMER0's do on an RP2350 (datasheet §3.2), and one handler at `mtvec`
//! tells them apart by `INTR`.
//!
//! The machine is written inline: it is a statement about the seam, not a
//! board. The programs are assembled by hand (the RISC-V unprivileged ISA
//! manual for the encodings, the RP2350 datasheet §3.8 for Hazard3's
//! interrupt controller and §12.8 for the timer), and checked against
//! binutils' disassembler. No emulator source of any licence was consulted.

#![cfg(all(feature = "cpu-riscv", feature = "dev-rp2350"))]

use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::riscv::Hart;
use rsemu::machine::{Machine, catalog};

/// The board, less its second hart: `SECOND_CORE` goes where the marker is.
const BOARD: &str = r#"
machine "rp2350-riscv-sleep" {
  osc xosc = 12000000 Hz
  space mem { width = 32 }

  # 150 MHz and a microsecond, both off the one crystal, as pico-sdk leaves
  # an RP2350.
  object clk_sys     "clock" { clock = xosc * 25 / 2 }
  object tick_timer0 "clock" { clock = xosc / 12 }

  object cpu0 "cpu.riscv" {
    clock = clk_sys, space = mem
    part = "hazard3", hartid = 0, reset = 0x1000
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

const SECOND_CORE: &str = r#"object cpu1 "cpu.riscv" {
    clock = clk_sys, space = mem
    part = "hazard3", hartid = 1, reset = 0x2000
  }"#;

const CORE0: u32 = 0x1000;
const CORE1: u32 = 0x2000;
const HANDLER: u32 = 0x3000;

const TIMER0: u32 = 0x400b_0000;
const TIMER_INTR: u64 = 0x400b_003c;
const TIMER_ARMED: u64 = 0x400b_0020;
const TIMER_INTE: u64 = 0x400b_0040;

// The registers the programs use (the standard ABI numbering).
const A0: u32 = 10;
const A2: u32 = 12;
const A3: u32 = 13;
const A4: u32 = 14;
const A5: u32 = 15;
const A6: u32 = 16;
const A7: u32 = 17;

/// `mstatus.MIE`, and `mie.MEIE` (the privileged ISA manual).
const MSTATUS_MIE: u64 = 1 << 3;
const MIE_MEIE: u64 = 1 << 11;

/// Processor cycles in a microsecond.
const CYCLES_PER_US: u32 = 150;

/// What the second hart does while the first one waits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Other {
    /// `j .`
    Busy,
    /// `wfi` for ever.
    Asleep,
    /// There is no second hart: the case that was always right, and has to
    /// stay so to the cycle.
    Absent,
}

const OTHERS: [Other; 3] = [Other::Busy, Other::Asleep, Other::Absent];

fn board(other: Other) -> (Machine, Arc<Hart>, Option<Arc<Hart>>) {
    let cores: Arc<Captured<Hart>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    bindings.replace("cpu.riscv", move |props| {
        let cpu = Arc::new(Hart::from_props(props)?);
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
    let machine = rsemu::machine::build("rp2350-riscv-sleep.machine", &source, &registry, &options)
        .unwrap_or_else(|e| panic!("the fixture does not realize: {e}"));
    let all = cores.all();
    assert_eq!(all.len(), if other == Other::Absent { 1 } else { 2 });
    (machine, Arc::clone(&all[0]), all.get(1).cloned())
}

fn load(m: &Machine, addr: u32, code: &[u32]) {
    let space = m.space("mem").expect("mem");
    for (i, word) in code.iter().enumerate() {
        space
            .write_bytes(
                u64::from(addr) + 4 * i as u64,
                &word.to_le_bytes(),
                MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
            )
            .expect("RAM");
    }
}

fn peek(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("mem")
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .expect("a word read")
}

/// The interrupt handler: alarm 0 records `mcycle` in `a6` and `TIMERAWL`
/// in `a5`, acknowledges, and clears `a7`; alarm 1 is acknowledged.
///
/// ```text
///  0: lw    t0, 60(a0)      ; INTR
///  4: andi  t1, t0, 1
///  8: beq   t1, zero, 0x24
///  c: csrr  a6, mcycle
/// 10: lw    a5, 40(a0)      ; TIMERAWL
/// 14: li    t1, 1
/// 18: sw    t1, 60(a0)      ; INTR: acknowledge alarm 0
/// 1c: li    a7, 0
/// 20: mret
/// 24: li    t1, 2
/// 28: sw    t1, 60(a0)      ; INTR: acknowledge alarm 1
/// 2c: mret
/// ```
const HANDLER_CODE: [u32; 12] = [
    0x03c5_2283,
    0x0012_f313,
    0x0003_0e63,
    0xb000_2873,
    0x0285_2783,
    0x0010_0313,
    0x0265_2e23,
    0x0000_0893,
    0x3020_0073,
    0x0020_0313,
    0x0265_2e23,
    0x3020_0073,
];

/// Both harts out of reset, hart 0 at `CORE0` with `a0` on the timer,
/// `mcycle` counting and interrupts through `HANDLER`; hart 1 at `CORE1`
/// doing `other`.
fn boot(m: &Machine, cpu0: &Hart, other: Other) {
    load(m, HANDLER, &HANDLER_CODE);
    match other {
        Other::Busy => load(m, CORE1, &[0x0000_006f]), // j .
        Other::Asleep => load(m, CORE1, &[0x1050_0073, 0xffdf_f06f]), // wfi ; j .-4
        Other::Absent => {}
    }
    assert_eq!(cpu0.pc(), u64::from(CORE0));
    cpu0.set_x(A0, u64::from(TIMER0));
    let mut csrs = cpu0.csrs();
    csrs.mcountinhibit = 0;
    csrs.mtvec = u64::from(HANDLER);
    csrs.mie = MIE_MEIE;
    csrs.mstatus |= MSTATUS_MIE;
    // Xh3irq: external interrupts 0 and 1 enabled, at priority 0.
    csrs.meiea = 0b11;
    cpu0.set_csrs(csrs);
}

/// `mcycle` counts up through 32 bits: the cycles from reading `from` to
/// reading `to`.
fn cycles(from: u32, to: u32) -> u32 {
    to.wrapping_sub(from)
}

fn reg(cpu: &Hart, n: u32) -> u32 {
    cpu.x(n) as u32
}

/// A busy wait on the timer — `busy_wait_until` — ends on its target, and
/// took the processor that long.
fn busy_wait(other: Other, burn: u32, wait_us: u32) {
    let (mut machine, cpu0, _cpu1) = board(other);
    // Burn `a2` iterations first, so that the wait starts and ends in the
    // middle of a scheduling round rather than on its edge.
    //
    //  0: addi  a2, a2, -1
    //  4: bnez  a2, 0
    //  8: lw    a2, 40(a0)       ; t0 = TIMERAWL
    //  c: csrr  a4, mcycle
    // 10: add   a3, a2, a7       ; target = t0 + wait
    // 14: lw    a5, 40(a0)
    // 18: bltu  a5, a3, 14
    // 1c: csrr  a6, mcycle
    // 20: j     .
    load(
        &machine,
        CORE0,
        &[
            0xfff6_0613,
            0xfe06_1ee3,
            0x0285_2603,
            0xb000_2773,
            0x0116_06b3,
            0x0285_2783,
            0xfed7_eee3,
            0xb000_2873,
            0x0000_006f,
        ],
    );
    boot(&machine, &cpu0, other);
    cpu0.set_x(A2, u64::from(burn));
    cpu0.set_x(A7, u64::from(wait_us));
    machine
        .run_for(GlobalTime::from_nanos(4_000_000))
        .expect("it runs");
    assert_eq!(
        cpu0.pc(),
        u64::from(CORE0 + 0x20),
        "{other:?}: the wait is over"
    );

    let (t0, target, seen) = (reg(&cpu0, A2), reg(&cpu0, A3), reg(&cpu0, A5));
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
    let took = cycles(reg(&cpu0, A4), reg(&cpu0, A6));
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
    let (mut machine, cpu0, _cpu1) = board(other);
    //  0: addi  a2, a2, -1
    //  4: bnez  a2, 0
    //  8: lw    a2, 40(a0)       ; t0 = TIMERAWL
    //  c: add   a3, a2, a7       ; target = t0 + wait
    // 10: add   a5, a2, a6
    // 14: sw    a5, 20(a0)       ; ALARM1 = t0 + unrelated
    // 18: sw    a3, 16(a0)       ; ALARM0 = target
    // 1c: csrr  a4, mcycle
    // 20: wfi
    // 24: bnez  a7, 20           ; cleared by alarm 0's handler
    // 28: j     .
    load(
        &machine,
        CORE0,
        &[
            0xfff6_0613,
            0xfe06_1ee3,
            0x0285_2603,
            0x0116_06b3,
            0x0106_07b3,
            0x00f5_2a23,
            0x00d5_2823,
            0xb000_2773,
            0x1050_0073,
            0xfe08_9ee3,
            0x0000_006f,
        ],
    );
    boot(&machine, &cpu0, other);
    cpu0.set_x(A2, u64::from(burn));
    cpu0.set_x(A6, u64::from(unrelated_us));
    cpu0.set_x(A7, u64::from(wait_us));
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
    assert_eq!(
        cpu0.pc(),
        u64::from(CORE0 + 0x28),
        "{other:?}: woken, and done"
    );
    assert_eq!(peek(&machine, TIMER_INTR), 0, "both were acknowledged");
    assert_eq!(peek(&machine, TIMER_ARMED), 0);

    let target = reg(&cpu0, A3);
    let t0 = target.wrapping_sub(wait_us);
    assert!(t0 % 1000 > 50, "{other:?}: t0 = {t0} is not mid-round");
    // The handler's first instructions run a few cycles after the alarm:
    // the trap, and the load and branch before this one.
    let seen = reg(&cpu0, A5);
    assert_eq!(
        seen, target,
        "{other:?}: armed at {t0} for {target}, the handler read {seen}"
    );
    // From arming to the handler: the wait, less where in its tick the
    // first reading fell, plus the trap.
    let took = cycles(reg(&cpu0, A4), reg(&cpu0, A6));
    let whole = wait_us * CYCLES_PER_US;
    assert!(
        (whole - CYCLES_PER_US - 8..=whole + 40).contains(&took),
        "{other:?}: a {wait_us} us alarm arrived after {took} cycles"
    );
}

#[test]
fn an_alarm_wakes_a_sleeping_hart_on_its_tick() {
    for other in OTHERS {
        // Inside one round; across a round boundary; and with the other
        // alarm's interrupt first, last and in between.
        alarm_wakes(other, 20_000, 300, 100);
        alarm_wakes(other, 20_000, 1_300, 1_000);
        alarm_wakes(other, 31_000, 50, 2_000);
        alarm_wakes(other, 31_000, 2_250, 17);
    }
}
