//! A timer an ARM core arms inside a scheduler round fires on its own tick,
//! not at the end of that round — on the A-profile interpreter (`raspi0`'s
//! ARM1176) and on the AArch64 core under every engine it has.
//!
//! A round's end is fixed before any runnable executes, from the events the
//! machine's lazily-advanced devices have at that moment. A guest write to a
//! BCM2835 system-timer compare register gives the timer an event the round
//! was not bounded by, and the timer drives its match output when it is
//! caught up: at an access to it, or at the round's close. A core that arms
//! it and then runs out of RAM touches nothing that would catch the timer up,
//! so before the core asked the scheduler whether an access had moved the
//! end of its budget in (`core::sched::TickCursor::settle`), the interrupt
//! arrived wherever the round happened to end — up to a millisecond late on
//! the quantum used here, twenty times the interval armed.
//!
//! Each program reads the counter (`CLO`), arms compare 1 `ALARM` counts
//! ahead, and counts in a register until the interrupt; the handler records
//! the core's own cycle counter. The assertions are that the cycle the
//! handler runs on is the same on a quantum far shorter than the interval
//! (where the event is known when the round that holds it begins, so it was
//! always exact) and on one far longer (where it is not), under both the
//! deterministic and the dispatched round, and that it is the interval after
//! the arming store. On the AArch64 core the translated engines are held to
//! the interpreter's record and state hash as well.
//!
//! Broadcom, *BCM2835 ARM Peripherals* (2012), §12.1 for the system timer
//! (`CS` at 0x00, `CLO` at 0x04, compare 1 at 0x10, "write 1 to clear") and
//! §7.5 for the interrupt controller (`Enable IRQs 1` at 0x10, `Disable IRQs
//! 1` at 0x1c); the errata's p113 for system-timer match `n` being GPU IRQ
//! `n`. ARM1176JZF-S TRM (DDI 0301) §3.2.51 for `PMNC` and §3.2.52 for
//! `CCNT`; ARM ARM (DDI 0100I) A4 for the ARM encodings and A2.6 for the IRQ
//! vector and its `SUBS PC, LR, #4` return. Arm ARM for A-profile (DDI 0487)
//! C6 for the A64 encodings and D1.10 for the vector table's layout.

#![cfg(feature = "std")]

#[cfg(any(
    feature = "machine-raspi0",
    all(feature = "cpu-arm-a64", feature = "dev-bcm2835")
))]
use rsemu::{
    core::{clock::GlobalTime, sched::ThreadingMode, space::MemAttrs, value::Width},
    machine::Machine,
};

/// What the handler recorded.
#[cfg(any(
    feature = "machine-raspi0",
    all(feature = "cpu-arm-a64", feature = "dev-bcm2835")
))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Fired {
    /// How many times it ran.
    taken: u64,
    /// The cycle counter just before the arming store.
    armed: u64,
    /// The cycle counter at the handler's first instruction.
    seen: u64,
    /// Turns of the counting loop before the interrupt.
    counted: u64,
}

/// Both threading modes a round can be run under.
#[cfg(any(
    feature = "machine-raspi0",
    all(feature = "cpu-arm-a64", feature = "dev-bcm2835")
))]
const MODES: [ThreadingMode; 2] = [ThreadingMode::Deterministic, ThreadingMode::Parallel];

/// Run `m` for three milliseconds and read the handler's record, words of
/// `width` at `record`, and the machine's state hash.
#[cfg(any(
    feature = "machine-raspi0",
    all(feature = "cpu-arm-a64", feature = "dev-bcm2835")
))]
fn fired(
    mut m: Machine,
    mode: ThreadingMode,
    record: u64,
    width: Width,
    what: &str,
) -> (Fired, Option<u64>) {
    m.run_for(GlobalTime::from_nanos(3_000_000))
        .expect("the machine runs");
    let mem = m.space("mem").expect("the memory space");
    let step = width.bytes();
    let peek = |i: u64| {
        mem.read(record + i * step, width, MemAttrs::DEBUG)
            .expect("a mapped word")
    };
    let out = Fired {
        armed: peek(0),
        seen: peek(1),
        counted: peek(2),
        taken: peek(3),
    };
    println!(
        "-- {what}: taken {}, armed at cycle {}, handler at cycle {} ({} after arming), \
         {} turns counted",
        out.taken,
        out.armed,
        out.seen,
        out.seen.wrapping_sub(out.armed),
        out.counted
    );
    // A dispatched round's hash is refused as not reproducible (ROADMAP.md
    // §4.2), so only a deterministic machine is hashed.
    let hash = (mode == ThreadingMode::Deterministic)
        .then(|| m.state_hash().expect("a deterministic machine hashes"));
    (out, hash)
}

// ---------------------------------------------------------------------------
// raspi0: the ARM1176 interpreter
// ---------------------------------------------------------------------------

#[cfg(feature = "machine-raspi0")]
mod raspi0 {
    use super::*;
    use rsemu::machine::catalog;

    /// Where the handler leaves its record: `[armed, seen, counted, taken]`,
    /// one word each, a page above where the hand-off loads the kernel.
    const RECORD: u32 = 0x9000;
    /// Where `bcm2835.boot` loads `kernel.img`, and so where this runs.
    const LOAD: u32 = 0x8000;
    /// The instruction slot the IRQ handler sits at.
    const HANDLER: usize = 40;
    /// Turns of a two-instruction spin before arming.
    const SPIN: u32 = 1_234;

    /// The interval armed, in counts of the 1 MHz system timer.
    const ALARM: u32 = 50;
    /// The same interval in cycles of the board's 1 GHz core.
    const ALARM_CYCLES: u64 = 50_000;

    const PERI: u32 = 0x2000_0000;
    const ST: u32 = PERI + 0x3000;
    const IC: u32 = PERI + 0xb200;

    // Registers.
    const R0: u32 = 0;
    const R1: u32 = 1;
    const R2: u32 = 2;
    const R4: u32 = 4;
    const R5: u32 = 5;
    const R8: u32 = 8;
    const R9: u32 = 9;
    const R10: u32 = 10;
    const R11: u32 = 11;
    const SP: u32 = 13;
    const LR: u32 = 14;
    const PC: u32 = 15;

    const AL: u32 = 0xe000_0000;

    /// `MSR CPSR_c, #imm`.
    fn msr_c(imm: u32) -> u32 {
        AL | 0x0321_f000 | imm
    }
    /// `MOV rd, #imm`, for an immediate the encoding can rotate into place.
    fn mov(rd: u32, imm: u32) -> u32 {
        for rot in 0..16 {
            let v = imm.rotate_left(2 * rot);
            if v < 256 {
                return AL | 0x03a0_0000 | (rd << 12) | (rot << 8) | v;
            }
        }
        panic!("{imm:#x} is not an ARM immediate");
    }
    /// `ADD rd, rn, #imm8`.
    fn add(rd: u32, rn: u32, imm: u32) -> u32 {
        assert!(imm < 256);
        AL | 0x0280_0000 | (rn << 16) | (rd << 12) | imm
    }
    /// `SUBS rd, rn, #imm8`.
    fn subs(rd: u32, rn: u32, imm: u32) -> u32 {
        assert!(imm < 256);
        AL | 0x0250_0000 | (rn << 16) | (rd << 12) | imm
    }
    /// `LDR rt, [rn, #imm]`.
    fn ldr(rt: u32, rn: u32, imm: u32) -> u32 {
        AL | 0x0590_0000 | (rn << 16) | (rt << 12) | imm
    }
    /// `STR rt, [rn, #imm]`.
    fn str(rt: u32, rn: u32, imm: u32) -> u32 {
        AL | 0x0580_0000 | (rn << 16) | (rt << 12) | imm
    }
    /// A branch from slot `from` to slot `to`, under condition `cond`.
    fn b(cond: u32, from: usize, to: usize) -> u32 {
        let off = (to as i32 - from as i32 - 2) as u32 & 0x00ff_ffff;
        cond | 0x0a00_0000 | off
    }
    const NE: u32 = 0x1000_0000;
    /// `MCR p15, 0, rt, c15, c12, opc2` — the ARM1176's `PMNC` (0) and
    /// `CCNT` (1).
    fn mcr_pm(rt: u32, opc2: u32) -> u32 {
        AL | 0x0e0f_0f1c | (rt << 12) | (opc2 << 5)
    }
    /// `MRC p15, 0, rt, c15, c12, opc2`.
    fn mrc_pm(rt: u32, opc2: u32) -> u32 {
        AL | 0x0e1f_0f1c | (rt << 12) | (opc2 << 5)
    }

    /// The kernel image, arming compare 1 `alarm` counts ahead.
    fn program(alarm: u32) -> Vec<u8> {
        // Literals after the handler, loaded PC-relative: slot `at` reads
        // literal `n`.
        const LITS: usize = HANDLER + 16;
        let lit = |rt: u32, at: usize, n: usize| {
            let target = (LITS + n) * 4;
            let pc = at * 4 + 8;
            ldr(rt, PC, (target - pc) as u32)
        };
        let mut p = vec![
            msr_c(0xd2), // IRQ mode, IRQ and FIQ masked
            mov(SP, 0x4000),
            msr_c(0xd3), // SVC mode
            mov(R0, 0),
            mov(R8, 0),
            lit(R1, 5, 0), // `LDR PC, [PC, #24]`
            str(R1, R0, 0x18),
            lit(R1, 7, 1), // the handler's address
            str(R1, R0, 0x38),
            mov(R1, 1), // PMNC.E: the cycle counter runs
            mcr_pm(R1, 0),
            lit(R11, 11, 2), // RECORD
            lit(R4, 12, 3),  // the interrupt controller
            mov(R1, 2),
            str(R1, R4, 0x10), // enable GPU IRQ 1, system-timer match 1
            lit(R5, 15, 4),    // the system timer
            lit(R0, 16, 5),    // SPIN
            // Land the arming store well inside a round on either quantum:
            // on the long one, a few microseconds past the start of the
            // first.
            subs(R0, R0, 1),
            b(NE, 18, 17),
            msr_c(0x53),       // SVC mode, IRQ unmasked
            ldr(R2, R5, 0x04), // CLO
            add(R2, R2, alarm),
            mrc_pm(R9, 1),     // the cycle it is armed on
            str(R2, R5, 0x10), // arm compare 1
            add(R8, R8, 1),    // loop: count
            b(AL, 25, 24),
        ];
        assert_eq!(p.len(), 26);
        p.resize(HANDLER, mov(R0, 0));
        p.extend([
            mrc_pm(R10, 1),
            str(R9, R11, 0),
            str(R10, R11, 4),
            str(R8, R11, 8),
            ldr(R1, R11, 12),
            add(R1, R1, 1),
            str(R1, R11, 12),
            mov(R1, 2),
            str(R1, R5, 0x00), // clear M1
            str(R1, R4, 0x1c), // and disable the source
            subs(PC, LR, 4),
        ]);
        p.resize(LITS, mov(R0, 0));
        p.extend([0xe59f_f018, LOAD + HANDLER as u32 * 4, RECORD, IC, ST, SPIN]);
        p.iter().flat_map(|w| w.to_le_bytes()).collect()
    }

    fn board(quantum_ns: u64, mode: ThreadingMode, alarm: u32) -> Machine {
        let entry = catalog::machine("raspi0").expect("this build ships raspi0");
        let mut options = catalog::build_options()
            .expect("the catalog agrees with itself")
            .with_media("kernel", program(alarm));
        options.realize.scheduler.quantum = GlobalTime::from_nanos(quantum_ns);
        options.realize.threading = Some(mode);
        let registry = catalog::registry().expect("a registry");
        rsemu::machine::build(entry.name, entry.source, &registry, &options)
            .unwrap_or_else(|e| panic!("raspi0 does not build: {e}"))
    }

    fn run(quantum_ns: u64, mode: ThreadingMode, alarm: u32) -> (Fired, Option<u64>) {
        fired(
            board(quantum_ns, mode, alarm),
            mode,
            u64::from(RECORD),
            Width::U32,
            &format!("raspi0, {mode:?}, quantum {quantum_ns} ns, alarm {alarm}"),
        )
    }

    /// The handler runs on the same cycle whatever the quantum, and that cycle
    /// is the interval after the arming store.
    ///
    /// Exactly, under the deterministic round.
    ///
    /// The dispatched round is held only to the short quantum here, and the
    /// reason is the scheduler's rather than the core's. `raspi0` has other
    /// runnables, and a dispatched round runs them alongside the core; the
    /// timer then takes a guest access where the round began rather than
    /// where the core stands (`core::sched::LazyLink::accessor_tick`), and an
    /// event a device armed from there is not offered as a stop
    /// (`Scheduler::stop_view`: "Such a device waits for the round's close,
    /// as it did before a round could end early"). Measured: the program
    /// reads `CLO` four counts early on the first five-microsecond round, and
    /// on one-millisecond dispatched rounds the handler runs at the round's
    /// end. The core asks after every instruction all the same; the
    /// single-runnable AArch64 board below shows a dispatched round ending
    /// at the event when the scheduler offers it.
    #[test]
    fn a_system_timer_armed_mid_round_interrupts_the_arm1176_on_its_own_tick() {
        let (want, _) = run(5_000, ThreadingMode::Deterministic, ALARM);
        assert_eq!(want.taken, 1, "the interrupt was taken once");
        let latency = want.seen - want.armed;
        // `CLO` is read a few cycles before the arming store, and the match
        // lands on the count boundary: the interval less up to one count.
        assert!(
            (ALARM_CYCLES - 1_000..=ALARM_CYCLES + 100).contains(&latency),
            "on five-microsecond rounds the handler ran {latency} cycles after the \
             arming store, not about {ALARM_CYCLES}"
        );
        let (long, _) = run(1_000_000, ThreadingMode::Deterministic, ALARM);
        assert_eq!(
            long, want,
            "on one-millisecond rounds the timer fired elsewhere than on \
             five-microsecond ones -- at the end of the round it was armed in"
        );

        // Dispatched: on the compare's own tick, from the count it read.
        let (par, _) = run(5_000, ThreadingMode::Parallel, ALARM);
        assert_eq!(par.taken, 1, "dispatched: the interrupt was taken once");
        let latency = par.seen - par.armed;
        assert!(
            (ALARM_CYCLES - 6_000..=ALARM_CYCLES + 100).contains(&latency),
            "dispatched, on five-microsecond rounds the handler ran {latency} cycles \
             after the arming store, not about {ALARM_CYCLES}"
        );
    }
}

// ---------------------------------------------------------------------------
// AArch64: the interpreter and both translating engines
// ---------------------------------------------------------------------------

#[cfg(all(feature = "cpu-arm-a64", feature = "dev-bcm2835"))]
mod a64 {
    use super::*;

    /// A one-core AArch64 board with the BCM2835 system timer as its only
    /// device, its match-1 output wired straight to the core's IRQ input.
    /// The timer is the lazily-advanced device on hand; `arm64-virt`'s own
    /// devices are not lazily advanced, so a round there is never ended by
    /// one. The core runs at 100 MHz and `cntdiv = 1`, so `CNTPCT_EL0` is the
    /// core's own cycle count.
    const BOARD: &str = r#"
machine "a64-midround" {
  param engine = "interp"
  osc core  = 100000000 Hz
  osc stclk = 1000000 Hz
  space mem { width = 64 }
  object cpu "cpu.arm.a64" {
    clock  = core
    space  = mem
    engine = engine
    cpu    = "cortex-a53"
    reset  = 0
    cntfrq = 100000000
    cntdiv = 1
  }
  object rom "rom" { size = 64K, image = "code" }
  object ram "ram" { size = 64K }
  object systimer "bcm2835.systimer" { clock = stclk }
  map mem 0x00000000 size 64K  = rom
  map mem 0x09000000 size 0x1c = systimer
  map mem 0x40000000 size 64K  = ram
  wire systimer.m1 -> cpu.irq
}
"#;

    /// Where the handler leaves its record: `[armed, seen, counted, taken]`,
    /// one doubleword each, at the bottom of RAM.
    const RECORD: u64 = 0x4000_0000;
    /// Turns of a two-instruction spin before arming.
    const SPIN: u32 = 1_234;
    /// The interval armed, in counts of the 1 MHz system timer.
    const ALARM: u32 = 50;
    /// The same interval in cycles of the 100 MHz core.
    const ALARM_CYCLES: u64 = 5_000;

    /// `MOVZ xd, #imm16, LSL #shift`.
    fn movz(rd: u32, imm: u32, shift: u32) -> u32 {
        0xd280_0000 | ((shift / 16) << 21) | (imm << 5) | rd
    }
    /// `ADD xd, xn, #imm12` (or the W form, with `sf` clear).
    fn add(sf: bool, rd: u32, rn: u32, imm: u32) -> u32 {
        (if sf { 0x9100_0000 } else { 0x1100_0000 }) | (imm << 10) | (rn << 5) | rd
    }
    /// `SUBS xd, xn, #imm12`.
    fn subs(rd: u32, rn: u32, imm: u32) -> u32 {
        0xf100_0000 | (imm << 10) | (rn << 5) | rd
    }
    /// `LDR wt, [xn, #imm]`.
    fn ldr_w(rt: u32, rn: u32, imm: u32) -> u32 {
        0xb940_0000 | ((imm / 4) << 10) | (rn << 5) | rt
    }
    /// `STR wt, [xn, #imm]`.
    fn str_w(rt: u32, rn: u32, imm: u32) -> u32 {
        0xb900_0000 | ((imm / 4) << 10) | (rn << 5) | rt
    }
    /// `LDR xt, [xn, #imm]`.
    fn ldr_x(rt: u32, rn: u32, imm: u32) -> u32 {
        0xf940_0000 | ((imm / 8) << 10) | (rn << 5) | rt
    }
    /// `STR xt, [xn, #imm]`.
    fn str_x(rt: u32, rn: u32, imm: u32) -> u32 {
        0xf900_0000 | ((imm / 8) << 10) | (rn << 5) | rt
    }
    /// `B.NE` back by `back` instructions.
    fn b_ne_back(back: i32) -> u32 {
        0x5400_0001 | (((-back) as u32 & 0x7ffff) << 5)
    }
    /// `B` back by `back` instructions.
    fn b_back(back: i32) -> u32 {
        0x1400_0000 | ((-back) as u32 & 0x03ff_ffff)
    }
    /// `MRS xt, CNTPCT_EL0`.
    fn mrs_cntpct(rt: u32) -> u32 {
        0xd53b_e020 | rt
    }
    /// `MSR VBAR_EL1, xt`.
    fn msr_vbar(rt: u32) -> u32 {
        0xd518_c000 | rt
    }
    const ISB: u32 = 0xd503_3fdf;
    /// `MSR DAIFClr, #2`: unmask IRQ.
    const UNMASK_IRQ: u32 = 0xd503_42ff;
    const ERET: u32 = 0xd69f_03e0;

    /// The vector table, 2 KiB-aligned in ROM.
    const VBAR: u32 = 0x800;

    /// The program, at the reset address, arming compare 1 `alarm` counts
    /// ahead.
    ///
    /// The arming store opens the block the counting loop chains on to
    /// (`MRS CNTPCT_EL0` before it is interpreted), so under a translating
    /// engine it is a store *inside* a run of blocks, with the chain running
    /// on past the event unless the end of the budget moved in under it.
    fn program(alarm: u32) -> Vec<u8> {
        let (x0, x1, x2, x5, x8, x9, x10, x11) = (0, 1, 2, 5, 8, 9, 10, 11);
        let main = vec![
            movz(x11, 0x4000, 16), // RECORD
            movz(x5, 0x0900, 16),  // the system timer
            movz(x8, 0, 0),
            movz(x0, VBAR, 0),
            msr_vbar(x0),
            ISB,
            // Land the arming store well inside a round on either quantum.
            movz(x0, SPIN, 0),
            subs(x0, x0, 1),
            b_ne_back(1),
            UNMASK_IRQ,
            ldr_w(x2, x5, 0x04), // CLO
            add(false, x2, x2, alarm),
            mrs_cntpct(x9),       // the cycle it is armed on
            str_w(x2, x5, 0x10),  // arm compare 1
            add(true, x8, x8, 1), // loop: count
            b_back(1),
        ];
        // "Current EL with SP_ELx", IRQ: VBAR + 0x280.
        let handler = vec![
            mrs_cntpct(x10),
            str_x(x9, x11, 0),
            str_x(x10, x11, 8),
            str_x(x8, x11, 16),
            ldr_x(x1, x11, 24),
            add(true, x1, x1, 1),
            str_x(x1, x11, 24),
            movz(x1, 2, 0),
            str_w(x1, x5, 0x00), // clear M1, which drops the line
            ERET,
        ];
        let mut image = vec![0u32; (VBAR as usize + 0x280) / 4];
        image[..main.len()].copy_from_slice(&main);
        image.extend(handler);
        image.iter().flat_map(|w| w.to_le_bytes()).collect()
    }

    fn board(engine: &str, quantum_ns: u64, mode: ThreadingMode, alarm: u32) -> Machine {
        let mut options = rsemu::machine::catalog::build_options()
            .expect("this build's classes")
            .with_param("engine", engine);
        options.realize.media.insert("code", program(alarm));
        options.realize.scheduler.quantum = GlobalTime::from_nanos(quantum_ns);
        options.realize.threading = Some(mode);
        let registry = rsemu::machine::catalog::registry().expect("this build's registry");
        rsemu::machine::build("a64-midround.machine", BOARD, &registry, &options)
            .unwrap_or_else(|e| panic!("the board does not build with engine={engine}: {e}"))
    }

    fn run(engine: &str, quantum_ns: u64, mode: ThreadingMode, alarm: u32) -> (Fired, Option<u64>) {
        fired(
            board(engine, quantum_ns, mode, alarm),
            mode,
            RECORD,
            Width::U64,
            &format!("a64 {engine}, {mode:?}, quantum {quantum_ns} ns, alarm {alarm}"),
        )
    }

    fn engines() -> Vec<&'static str> {
        let mut out = vec!["interp"];
        if cfg!(all(feature = "cpu-arm-a64-lift", feature = "jit")) {
            out.extend(["jit", "jit-host"]);
        }
        out
    }

    /// The handler runs on the same cycle whatever the quantum, whichever way
    /// the round is run and whichever engine runs the core, and that cycle
    /// is the interval after the arming store.
    #[test]
    fn a_system_timer_armed_mid_round_interrupts_an_a64_core_on_its_own_tick() {
        let (want, _) = run("interp", 5_000, ThreadingMode::Deterministic, ALARM);
        assert_eq!(want.taken, 1, "the interrupt was taken once");
        let latency = want.seen - want.armed;
        // The match lands on a count boundary: the interval less up to one
        // count of 100 cycles.
        assert!(
            (ALARM_CYCLES - 100..=ALARM_CYCLES + 20).contains(&latency),
            "on five-microsecond rounds the handler ran {latency} cycles after the \
             arming store, not about {ALARM_CYCLES}"
        );
        for engine in engines() {
            for mode in MODES {
                for quantum in [5_000, 1_000_000] {
                    let (got, _) = run(engine, quantum, mode, ALARM);
                    assert_eq!(
                        got, want,
                        "{engine}, {mode:?} on {quantum} ns rounds took the interrupt \
                         elsewhere than the interpreter on deterministic five-microsecond \
                         rounds -- at the end of the round it was armed in"
                    );
                }
            }
        }
    }

    /// Every engine stops on the same instruction when the end of its budget
    /// moves in a few instructions ahead, inside the chain of translated
    /// blocks that made the arming store, and the machines hash alike.
    #[test]
    fn every_a64_engine_stops_where_a_timer_armed_inside_a_block_fires() {
        for mode in MODES {
            let (want, want_hash) = run("interp", 1_000_000, mode, 2);
            let (short, _) = run("interp", 5_000, mode, 2);
            assert_eq!(want.taken, 1, "{mode:?}: the interrupt was taken once");
            assert_eq!(want, short, "{mode:?}: the quantum moved the interrupt");
            assert!(
                want.seen - want.armed <= 220,
                "{mode:?}: the handler ran {} cycles after a store that armed the timer \
                 two counts ahead",
                want.seen - want.armed
            );
            for engine in engines().into_iter().skip(1) {
                let (got, hash) = run(engine, 1_000_000, mode, 2);
                assert_eq!(
                    got, want,
                    "{mode:?}: `engine = \"{engine}\"` took the interrupt elsewhere than \
                     the interpreter"
                );
                if mode == ThreadingMode::Deterministic {
                    assert_eq!(
                        hash, want_hash,
                        "`engine = \"{engine}\"` and the interpreter part company where a \
                         round ends at the event the core armed"
                    );
                }
            }
        }
    }
}
