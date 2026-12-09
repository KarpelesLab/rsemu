//! A clock change the guest asks RCC for lands **at the write**, and not at
//! whatever scheduling boundary the rest of the machine happens to make next.
//!
//! A re-rating is applied by the scheduler, between rounds
//! (`Scheduler::apply_clock_requests`). Until the request ended the turn of
//! the processor that made it (`ClockControl::ending_turns`), it waited for
//! the next round boundary, and where that was depended on every other
//! device on the board: on Foundation Passport an unwatched PWM timer ended
//! a round every ten cycles and the change landed at once, and once that
//! timer stopped ending rounds the same firmware ran up to a millisecond at
//! the old rate (rsemu#219).
//!
//! The hardware puts the change a fixed handful of cycles after the write:
//! RM0090 §7.3.3 `RCC_CFGR` has a prescaler dividing by its new factor
//! "from 1 to 16 AHB cycles after" the write. So the program here halves
//! TIM2's clock against the core's — `PPRE1` from ÷1 to ÷4, which on an F4
//! takes the APB1 timer clock from `HCLK` to `2 × HCLK / 4` (RM0090 §7.2,
//! "the timer clock frequencies are automatically set … twice the APB
//! frequency") — and measures TIM2 against SysTick, which counts the
//! processor clock, over a stretch before the write and one after it. The
//! stretch after must count at the new ratio from its first instruction.
//!
//! The second claim is the one that makes the first a property of the
//! machine rather than of a lucky round: the same program, run beside a
//! timer that ends a round every few cycles, measures exactly the same
//! numbers — on every engine the build has. Some of those rounds end inside
//! the instruction that writes `CFGR`; the change then waits the few cycles
//! to the write rather than land early, and the third claim is that a
//! snapshot taken in that gap resumes to the same end.
//!
//! Hand-assembled Thumb (ARMv7-M Architecture Reference Manual, DDI 0403,
//! A7.7); register addresses from RM0090. No emulator source of any licence
//! was consulted.

#![cfg(feature = "machine-stm32f407")]

use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::arm::v7m::{ArmV7m, Engine};
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32f407";
const FLASH: u32 = 0x0800_0000;
const STACK_TOP: u32 = 0x2000_8000;
/// Where the program leaves what it measured: [`SLOTS`] words.
const RESULTS: u32 = 0x2000_0100;
const SLOTS: usize = 9;

const RCC_CFGR: u32 = 0x4002_3808;
const RCC_APB1ENR: u32 = 0x4002_3840;
/// `PPRE1` = `101`, APB1 = `HCLK` ÷ 4 (RM0090 §7.3.3, bits 12:10).
const PPRE1_DIV4: u32 = 0b101 << 10;
const TIM2: u32 = 0x4000_0000;
const TIM3: u32 = 0x4000_0400;
const SYSTICK: u32 = 0xe000_e010;

// TIMx register offsets.
const CR1: u16 = 0x00;
const DIER: u16 = 0x0c;
const SR: u16 = 0x10;
const EGR: u16 = 0x14;
const CNT: u16 = 0x24;
const PSC: u16 = 0x28;
const ARR: u16 = 0x2c;

/// The engines every case runs.
#[cfg(all(feature = "cpu-arm-v7m-lift", feature = "jit"))]
const ENGINES: &[Engine] = &[Engine::Interp, Engine::Jit, Engine::JitHost];
#[cfg(not(all(feature = "cpu-arm-v7m-lift", feature = "jit")))]
const ENGINES: &[Engine] = &[Engine::Interp];

/// A Thumb image under construction.
struct Asm(Vec<u8>);

impl Asm {
    fn code(&mut self, halfwords: &[u16]) {
        for h in halfwords {
            self.0.extend_from_slice(&h.to_le_bytes());
        }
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

    /// `subs r2, #1 ; bne .-2`, `count` times round.
    fn burn(&mut self, count: u32) {
        self.mov32(2, count);
        self.code(&[0x3a01, 0xd1fd]);
    }

    /// Read `TIM2_CNT` and then `SYST_CVR` into `slot` and `slot + 1`.
    /// `r0` is TIM2, `r1` SysTick, `r7` the results.
    fn sample(&mut self, slot: u16) {
        self.ldr(2, 0, CNT);
        self.ldr(3, 1, 8);
        self.str(2, 7, 4 * slot);
        self.str(3, 7, 4 * (slot + 1));
    }
}

/// The program: TIM2 and SysTick free-running at the core's rate, a stretch
/// measured on both, `PPRE1` to ÷4, and a second stretch measured on both.
fn firmware() -> Vec<u8> {
    let mut a = Asm(vec![0; 8]);
    let reset = FLASH + a.0.len() as u32 + 1;
    a.mov32(7, RESULTS);
    a.mov32(4, RCC_APB1ENR & !0xff);
    a.set(4, (RCC_APB1ENR & 0xff) as u16, 1); // TIM2EN
    a.mov32(1, SYSTICK);
    a.poke(1, 4, 0x00ff_ffff); // SYST_RVR
    a.poke(1, 8, 0); // SYST_CVR
    a.poke(1, 0, 0b101); // SYST_CSR: CLKSOURCE = processor, ENABLE
    a.mov32(0, TIM2);
    a.poke(0, ARR, 0xffff_ffff);
    a.poke(0, PSC, 0);
    a.poke(0, EGR, 1); // UG
    a.poke(0, SR, 0);
    a.poke(0, CR1, 1); // CEN
    a.burn(50);
    a.sample(0);
    a.burn(500);
    a.sample(2);
    // The write under test, then straight on to the next sample.
    a.set(4, (RCC_CFGR & 0xff) as u16, PPRE1_DIV4);
    a.sample(4);
    a.burn(500);
    a.sample(6);
    a.mov32(2, 1);
    a.str(2, 7, 4 * 8);
    a.code(&[0xe7fe]); // b .
    a.0[..4].copy_from_slice(&STACK_TOP.to_le_bytes());
    a.0[4..8].copy_from_slice(&reset.to_le_bytes());
    a.0
}

fn boot(engine: Engine) -> Machine {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    let cores: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    options.bindings.replace("cpu.arm.v7m", move |props| {
        let cpu = Arc::new(ArmV7m::from_props(props)?.with_engine(engine));
        kept.push(&cpu);
        Ok(cpu)
    });
    options.realize.media.insert("firmware", firmware());
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"))
}

fn word(m: &Machine, addr: u32) -> u32 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}")) as u32
}

fn poke(m: &Machine, addr: u32, value: u32) {
    m.space("mem")
        .expect("the memory space")
        .write(
            u64::from(addr),
            Width::U32,
            u64::from(value),
            MemAttrs::DEFAULT,
        )
        .unwrap_or_else(|e| panic!("write {addr:#x}: {e:?}"));
}

/// Set TIM3 — which the program never touches — running with its update
/// interrupt enabled and an `arr + 1`-cycle period, so that every overflow
/// is an event and ends a scheduling round.
fn busy_tim3(m: &Machine, arr: u32) {
    poke(m, RCC_APB1ENR, word(m, RCC_APB1ENR) | 1 << 1); // TIM3EN
    let t = |off: u16| TIM3 + u32::from(off);
    poke(m, t(ARR), arr);
    poke(m, t(DIER), 1); // UIE
    poke(m, t(EGR), 1);
    poke(m, t(CR1), 1);
}

/// What the program left, once it has finished.
fn results(m: &Machine, case: &str) -> [u32; SLOTS] {
    let out: [u32; SLOTS] = core::array::from_fn(|i| word(m, RESULTS + 4 * i as u32));
    assert_eq!(out[8], 1, "{case}: the program did not finish");
    out
}

/// How long every case runs: twice what the program needs.
const END_NS: u64 = 2_000_000;

/// Run the program on `engine` and return what it left, beside a busy TIM3
/// of period `busy` when there is one.
fn run(engine: Engine, busy: Option<u32>) -> [u32; SLOTS] {
    let mut m = boot(engine);
    if let Some(arr) = busy {
        busy_tim3(&m, arr);
    }
    m.run_for(GlobalTime::from_nanos(END_NS)).expect("it runs");
    results(&m, &format!("{engine:?}, busy {busy:?}"))
}

/// SysTick counts down through 24 bits: the cycles from `from` to `to`.
fn cycles(from: u32, to: u32) -> u32 {
    from.wrapping_sub(to) & 0x00ff_ffff
}

#[test]
fn a_prescaler_write_rerates_the_timer_from_the_next_instruction() {
    for &engine in ENGINES {
        let r = run(engine, None);
        let (before_tim, before_sys) = (r[2].wrapping_sub(r[0]), cycles(r[1], r[3]));
        let (after_tim, after_sys) = (r[6].wrapping_sub(r[4]), cycles(r[5], r[7]));
        // Both stretches are well over a thousand cycles: long enough that
        // a change landing a round late would have the second one count at
        // the old ratio throughout.
        assert!(before_sys > 1000 && after_sys > 1000, "{engine:?}: {r:?}");
        // Before: TIM2 on `HCLK`, one count a cycle.
        assert!(
            before_tim.abs_diff(before_sys) <= 2,
            "{engine:?}: before the write TIM2 counted {before_tim} in {before_sys} cycles"
        );
        // After: one count every two cycles, from the first instruction.
        assert!(
            (2 * after_tim).abs_diff(after_sys) <= 2,
            "{engine:?}: after the write TIM2 counted {after_tim} in {after_sys} cycles"
        );
        // And across the write itself, a handful of counts — nothing like
        // the stretch a round boundary would have put between them.
        let across = r[4].wrapping_sub(r[2]);
        assert!(across < 40, "{engine:?}: {across} counts across the write");
    }
}

/// What a clock change landing somewhere else would move: everything the
/// program measured up to the second stretch's closing read of TIM2.
///
/// That last read is left out, and so is the SysTick reading after it. An
/// access across the APB1 bridge at `PCLK1 = HCLK / 4` holds the core until
/// the bridge's next clock edges, and where the bridge places the core
/// among those edges comes from the scheduler's live view, which counts
/// from a floor taken at each round's start. With a round starting between
/// two `PCLK1` edges that floor drops a fraction, and the access waits a
/// cycle or two more or less — whichever device started the round. That is
/// a property of the bridge's view of the core, not of where the clock
/// change landed: it shows the same with `PPRE1` set before anything is
/// measured, and no clock change in the run at all.
fn landing(r: &[u32; SLOTS]) -> &[u32] {
    &r[..7]
}

#[test]
fn where_a_clock_change_lands_does_not_depend_on_other_devices() {
    let reference = run(Engine::Interp, None);
    for &engine in ENGINES {
        // Periods of 3 to 30 cycles put the busy timer's events at every
        // sort of place against the program's instructions — some of them
        // inside the very instruction that writes `CFGR`.
        for busy in [
            None,
            Some(2),
            Some(3),
            Some(4),
            Some(6),
            Some(13),
            Some(19),
            Some(29),
        ] {
            let got = run(engine, busy);
            assert_eq!(
                landing(&got),
                landing(&reference),
                "{engine:?}, with a timer ending rounds: {busy:?}"
            );
        }
    }
}

#[test]
fn a_snapshot_between_a_round_and_the_write_it_ended_inside_resumes_exactly() {
    // When a round ends inside the instruction that writes `CFGR`, the
    // change waits a few cycles for the write (`Scheduler::clock_hold`),
    // and a snapshot taken in between has to carry it: a machine loaded
    // from it must finish exactly as the one that ran on.
    let reference = run(Engine::Interp, None);
    let end = GlobalTime::from_nanos(END_NS);
    let mut held = 0;
    for arr in 2..40 {
        let mut a = boot(Engine::Interp);
        busy_tim3(&a, arr);
        while a.scheduler().clock_hold().is_none() && a.now() < end {
            a.run_quantum().expect("it runs");
        }
        if a.scheduler().clock_hold().is_none() {
            continue;
        }
        held += 1;
        let bytes = a.save().expect("the board snapshots");
        let mut b = boot(Engine::Interp);
        b.load(&bytes).expect("the snapshot loads");
        assert_eq!(b.scheduler().clock_hold(), a.scheduler().clock_hold());
        assert_eq!(
            b.state_hash().unwrap(),
            a.state_hash().unwrap(),
            "period {arr}"
        );
        a.run_until(end).expect("it runs");
        b.run_until(end).expect("it runs");
        let (ran, loaded) = (results(&a, "ran on"), results(&b, "loaded"));
        assert_eq!(loaded, ran, "period {arr}");
        assert_eq!(landing(&ran), landing(&reference), "period {arr}");
        assert_eq!(
            b.state_hash().unwrap(),
            a.state_hash().unwrap(),
            "period {arr}"
        );
    }
    assert!(held > 0, "no period ended a round inside the write");
}
