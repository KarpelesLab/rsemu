//! What an access across the APB1 bridge costs the core does not depend on
//! where the scheduler's rounds happen to start.
//!
//! With `PCLK1 = HCLK / 4`, a load from an APB1 peripheral holds the core
//! until the bridge's transfer ends on a `PCLK1` edge (ARM IHI 0024 §3.3; ST
//! RM0090 §2.1.11 and §7.2), so the cost is nine to twelve core cycles
//! depending on where among `PCLK1`'s edges the core stands. That phase is a
//! property of the clock tree: `HCLK` and `PCLK1` are both divided from the
//! one crystal, and the bridge's clock edge falls every fourth core cycle
//! from reset, forever.
//!
//! The bridge learns where the core stands from the scheduler's live view of
//! the core. That view counted `PCLK1` ticks from a floor taken at each
//! round's start and dropped the fraction of a tick the core stood past it
//! (rsemu#219): a round that began between two `PCLK1` edges placed the core
//! up to a `PCLK1` tick short, and the access waited a cycle or two longer or
//! shorter. Where rounds start depends on every other device on the board, so
//! the same program measured different cycle counts beside a timer it never
//! touched.
//!
//! The program here sets `PPRE1` to ÷4 and then makes a long run of APB1
//! reads at varied phases, timing every one with SysTick. The claim: the
//! numbers, and the machine's state, are the same beside a timer that ends a
//! round every few cycles as without it, on every engine the build has.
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
/// Where the program leaves what it measured: two words per read, the
/// closing SysTick, then a done flag.
const RESULTS: u32 = 0x2000_0100;
/// How many APB1 reads the program times.
const READS: usize = 48;
const SLOTS: usize = 2 * READS + 2;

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
}

/// The program: SysTick on the processor clock, TIM2 running, `PPRE1` to
/// ÷4, then [`READS`] reads of `TIM2_CNT`, each bracketed by SysTick, with
/// a few cycles of other work between them so that they start at every
/// phase against `PCLK1`. Each read leaves `(SysTick before, TIM2_CNT)`,
/// and the SysTick before the next one closes it.
fn firmware() -> Vec<u8> {
    let mut a = Asm(vec![0; 8]);
    let reset = FLASH + a.0.len() as u32 + 1;
    a.mov32(7, RESULTS);
    a.mov32(4, RCC_APB1ENR & !0xff);
    a.set(4, (RCC_APB1ENR & 0xff) as u16, 1); // TIM2EN
    a.set(4, (RCC_CFGR & 0xff) as u16, PPRE1_DIV4);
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
    a.burn(20);
    for i in 0..READS {
        a.ldr(3, 1, 8); // SYST_CVR
        a.ldr(5, 0, CNT); // the APB1 read
        a.str(3, 7, 0);
        a.str(5, 7, 4);
        a.code(&[0x3708]); // adds r7, #8
        // One to five passes of a two-instruction loop: the next read
        // starts at a different phase against `PCLK1`.
        a.burn((i % 5) as u32 + 1);
        if i % 7 == 3 {
            // A posted write between, which the next read waits behind.
            a.poke(0, ARR, 0xffff_ffff);
        }
    }
    a.ldr(3, 1, 8);
    a.str(3, 7, 0);
    a.mov32(7, RESULTS + 4 * (SLOTS as u32 - 1));
    a.mov32(2, 1);
    a.str(2, 7, 0);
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
/// interrupt enabled and an `arr + 1`-tick period, so that every overflow
/// is an event and ends a scheduling round.
fn busy_tim3(m: &Machine, arr: u32) {
    poke(m, RCC_APB1ENR, word(m, RCC_APB1ENR) | 1 << 1); // TIM3EN
    let t = |off: u16| TIM3 + u32::from(off);
    poke(m, t(ARR), arr);
    poke(m, t(DIER), 1); // UIE
    poke(m, t(EGR), 1);
    poke(m, t(CR1), 1);
}

/// How long every case runs: well past what the program needs.
const END_NS: u64 = 1_000_000;

/// Run the program on `engine`, beside a busy TIM3 of period `busy` when
/// there is one, and return what it left.
fn run(engine: Engine, busy: Option<u32>) -> Vec<u32> {
    let mut m = boot(engine);
    if let Some(arr) = busy {
        busy_tim3(&m, arr);
    }
    m.run_for(GlobalTime::from_nanos(END_NS)).expect("it runs");
    let out: Vec<u32> = (0..SLOTS)
        .map(|i| word(&m, RESULTS + 4 * i as u32))
        .collect();
    assert_eq!(
        out[SLOTS - 1],
        1,
        "{engine:?}, busy {busy:?}: the program did not finish"
    );
    out
}

/// SysTick counts down through 24 bits: the cycles from `from` to `to`.
fn cycles(from: u32, to: u32) -> u32 {
    from.wrapping_sub(to) & 0x00ff_ffff
}

/// The core cycles each timed stretch took: one APB1 read plus the fixed
/// work around it.
fn costs(r: &[u32]) -> Vec<u32> {
    (0..READS).map(|i| cycles(r[2 * i], r[2 * i + 2])).collect()
}

#[test]
fn an_apb_read_costs_the_same_wherever_rounds_start() {
    let reference = run(Engine::Interp, None);
    let base = costs(&reference);
    // The bridge is doing something: the stretches differ by phase, and a
    // `PCLK1 = HCLK / 4` read is never as cheap as an SRAM one.
    assert!(
        base.iter().min() != base.iter().max(),
        "every stretch cost the same: {base:?}"
    );
    for &engine in ENGINES {
        for busy in [
            None,
            Some(2),
            Some(3),
            Some(4),
            Some(5),
            Some(6),
            Some(7),
            Some(13),
            Some(19),
            Some(29),
        ] {
            let got = run(engine, busy);
            assert_eq!(
                costs(&got),
                base,
                "{engine:?}, beside a timer ending rounds every {busy:?}: per-read cycles"
            );
            assert_eq!(
                got, reference,
                "{engine:?}, beside a timer ending rounds every {busy:?}"
            );
        }
    }
}
