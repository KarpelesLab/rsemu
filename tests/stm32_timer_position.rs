//! `st.tim` on a crystal the core shares: that `TIMx_CNT` is **read where the
//! reading core stands**, that a compare armed in the middle of a scheduling
//! round interrupts **on its tick**, and that a count started in the middle
//! of one starts **at the instruction that started it**.
//!
//! An STM32's DMA controller is a runnable on the core's own crystal — on
//! `stm32f407`, `stm32l476`, `stm32wb35` and `stm32wb55`, the catalog boards
//! that have one; `stm32u575` and `stm32u585` have none, and their core
//! always has its crystal to itself — and
//! while one of its streams is enabled the scheduler gives the core no live
//! view of the board's lazily advanced devices (`Scheduler::arm_live_cursors`,
//! "Not on a shared crystal"): they stand where the round began. Firmware
//! that keeps a stream enabled — a circular receive on a USART is one for as
//! long as it runs — then read a timer that moved once a round. Before
//! `st.tim` placed its accesses (`LazyLink::accessor_tick`), on `stm32f407`
//! with a stream enabled and waiting:
//!
//! * a 250 µs busy wait on `TIM2_CNT` begun in the middle of a round took
//!   until the round's boundary, and one of 1 700 µs until the second
//!   boundary after it;
//! * a compare armed 300 µs ahead reached its handler when the round closed;
//! * a counter enabled in the middle of a round had counted from the round's
//!   start and was looked at when the round closed: the handler of a 0.3 ms
//!   period ran 0.5 ms after the write and found the counter a third of the
//!   way into its next period.
//!
//! `st.wwdg`, `st.iwdg` and `st.rtc` had the same flaw and are held to the
//! same thing here: a loop on `WWDG_CR` waiting for the window to open, on
//! `IWDG_SR` waiting for a prescaler write to take, and on `RTC_SSR` waiting
//! for the sub-second count to move each ended at a round boundary.
//!
//! The same programs with no stream enabled are the control: the core then
//! has its crystal to itself, as on every round of firmware that does not
//! use DMA, and those were always right.
//!
//! Each program measures its wait twice: with the timer, and with the
//! core's own SysTick, which counts the processor clock and is an independent
//! account of how long the core really waited.
//!
//! The last two tests drive the board as an embedder does: `run_for` in
//! five-microsecond slices, at a five-microsecond quantum as well as the
//! default, looking at `TIM2_CNT` and an update handler's tally between
//! calls. They hold every slice to the count virtual time gives — for a
//! counter started by a write with a stream enabled, and for one whose
//! `TIM2EN` the core takes away and gives back. Before the timer was taken
//! to each edge of its clock gate, a 5 µs quantum showed the second counter
//! eight counts ahead after the clock came back (350 for 342, on
//! `stm32l476`).
//!
//! The boards are the catalog's, built as `rsemu run` builds them. The
//! programs are assembled by hand (ARMv7-M Architecture Reference Manual,
//! DDI 0403, A7.7 for the encodings; RM0090 §18 and RM0351 §31 for the
//! timer, RM0090 §10 and RM0351 §11 for the DMA registers). No emulator
//! source of any licence was consulted.

#![cfg(all(
    feature = "machine-stm32f407",
    feature = "machine-stm32l476",
    feature = "machine-stm32wb55"
))]

use rsemu::core::clock::GlobalTime;
use rsemu::core::sched::ThreadingMode;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

const FLASH: u32 = 0x0800_0000;
const STACK_TOP: u32 = 0x2000_8000;
/// Where a program leaves what it measured.
const RESULTS: u32 = 0x2000_0100;
/// Where the DMA stream would put a word, if it were ever asked for one.
const DMA_BUFFER: u32 = 0x2000_1000;
const TIM2: u32 = 0x4000_0000;
/// `stm32f407`'s TIM1 (RM0090 Table 1), whose `TRGO` that board wires to
/// `TIM2`'s `ITR0`.
const TIM1: u32 = 0x4001_0000;
const SYSTICK: u32 = 0xe000_e010;
const NVIC_ISER0: u32 = 0xe000_e100;
const WWDG: u32 = 0x4000_2c00;
const IWDG: u32 = 0x4000_3000;
const RTC: u32 = 0x4000_2800;
/// Both boards' LSI, which the independent watchdog counts.
const LSI_HZ: u32 = 32_000;
/// TIM2's vector: interrupt 28 on both parts.
const TIM2_VECTOR: usize = 16 + 28;

// TIMx register offsets.
const CR1: u16 = 0x00;
const CR2: u16 = 0x04;
const SMCR: u16 = 0x08;
const DIER: u16 = 0x0c;
const SR: u16 = 0x10;
const EGR: u16 = 0x14;
const CNT: u16 = 0x24;
const PSC: u16 = 0x28;
const ARR: u16 = 0x2c;
const CCR1: u16 = 0x34;

/// What differs between two parts, as far as these programs are concerned.
#[derive(Debug)]
struct Board {
    name: &'static str,
    /// The core's rate out of reset, which no program here changes.
    hclk: u32,
    /// TIM2's kernel clock at that rate.
    timclk: u32,
    /// The RCC register holding `TIM2EN` in bit 0, `WWDGEN` in bit 11 and
    /// `PWREN` in bit 28.
    tim2en: u32,
    /// The APB1 clock, which the window watchdog counts.
    pclk1: u32,
    /// `RCC_BDCR`.
    bdcr: u32,
    /// `PWR_CR` on an F4 and `PWR_CR1` on the others, with `DBP` in bit 8.
    pwr_cr: u32,
    /// The RCC register and bit that clock DMA1.
    dma_en: (u32, u32),
    /// DMA1's first stream or channel: `CR`, `NDTR`, `PAR` and `MAR` at 0,
    /// 4, 8 and 12 from here in both generations of the controller.
    dma_unit: u32,
}

const BOARDS: &[Board] = &[
    Board {
        name: "stm32f407",
        // Out of reset, on the 16 MHz HSI with every prescaler at /1.
        hclk: 16_000_000,
        timclk: 16_000_000,
        tim2en: 0x4002_3840, // RCC_APB1ENR
        pclk1: 16_000_000,
        bdcr: 0x4002_3870,
        pwr_cr: 0x4000_7000,
        dma_en: (0x4002_3830, 1 << 21), // RCC_AHB1ENR.DMA1EN
        dma_unit: 0x4002_6010,          // DMA1_S0CR
    },
    Board {
        name: "stm32l476",
        hclk: 4_000_000,
        timclk: 4_000_000,
        tim2en: 0x4002_1058, // RCC_APB1ENR1
        pclk1: 4_000_000,
        bdcr: 0x4002_1090,
        pwr_cr: 0x4000_7000,
        dma_en: (0x4002_1048, 1 << 0), // RCC_AHB1ENR.DMA1EN
        dma_unit: 0x4002_0008,         // DMA1_CCR1
    },
    // Out of reset, on the 4 MHz MSI.
    Board {
        name: "stm32wb55",
        hclk: 4_000_000,
        timclk: 4_000_000,
        tim2en: 0x5800_0058, // RCC_APB1ENR1
        pclk1: 4_000_000,
        bdcr: 0x5800_0090,
        pwr_cr: 0x5800_0400,
        dma_en: (0x5800_0048, 1 << 0), // RCC_AHB1ENR.DMA1EN
        dma_unit: 0x4002_0008,         // DMA1_CCR1
    },
];

impl Board {
    /// Processor cycles in one count of a timer prescaled by `psc`.
    fn cycles_per_count(&self, psc: u32) -> u32 {
        self.hclk / self.timclk * (psc + 1)
    }

    /// The prescaler that makes TIM2 count microseconds.
    fn micros_psc(&self) -> u32 {
        self.timclk / 1_000_000 - 1
    }

    /// Processor cycles in a scheduling round: a millisecond.
    fn round(&self) -> u32 {
        self.hclk / 1000
    }
}

/// Whether a DMA stream is enabled beside the core.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Dma {
    /// Enabled, with one word to move and a request that never comes: the
    /// controller is a second runnable on the core's crystal.
    Waiting,
    /// Never touched. The core has its crystal to itself and the scheduler
    /// catches the timer up to it as it runs — the case that was always
    /// right, and has to stay so.
    Off,
}

/// Run one measurement with the stream waiting and with it off, and require
/// the same numbers of both, to the cycle: a controller with nothing to move
/// changes nothing a program can measure.
fn same_either_way(board: &Board, measure: impl Fn(Dma) -> [u32; 5]) {
    same_within(board, 0, measure);
}

/// [`same_either_way`] for a device on a crystal of its own — the LSI, the
/// LSE — where the two ways of placing an access agree to within a few
/// instructions rather than to the cycle (18 cycles of 168 MHz, measured):
/// the registers must match and the two SysTick readings be within `cycles`.
fn same_within(board: &Board, cycles: u32, measure: impl Fn(Dma) -> [u32; 5]) {
    let shared = measure(Dma::Waiting);
    let alone = measure(Dma::Off);
    for (i, (a, b)) in shared.iter().zip(alone).enumerate() {
        // `r4` and `r6` are the SysTick readings in every program here.
        let allowed = if matches!(i, 2 | 4) { cycles } else { 0 };
        assert!(
            a.abs_diff(b) <= allowed,
            "{}: with a stream waiting {shared:?}, and without {alone:?}",
            board.name
        );
    }
}

// ---------------------------------------------------------------------------
// a very small Thumb assembler
// ---------------------------------------------------------------------------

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

    /// `movs rd, #imm8` (T1, A7.7.76).
    fn movs(&mut self, rd: u16, imm: u16) {
        self.code(&[0x2000 | rd << 8 | imm]);
    }

    /// Store `value` to `[rn, #off]` through `r2`.
    fn poke(&mut self, rn: u16, off: u16, value: u32) {
        if value < 0x100 {
            self.movs(2, value as u16);
        } else {
            self.mov32(2, value);
        }
        self.str(2, rn, off);
    }

    /// The offset of the next instruction.
    fn at(&self) -> usize {
        self.0.len()
    }

    /// A branch back to `target` with condition `op` (`0xd100` is `bne`,
    /// `0xd300` is `bcc`): `imm8`, doubled, from this instruction plus four.
    fn back(&mut self, op: u16, target: usize) {
        let delta = (target as isize - (self.at() as isize + 4)) / 2;
        self.code(&[op | (delta as u16 & 0xff)]);
    }

    /// `subs r2, #1 ; bne .-2`, `count` times round.
    fn burn(&mut self, count: u32) {
        self.mov32(2, count);
        let top = self.at();
        self.code(&[0x3a01]);
        self.back(0xd100, top);
    }

    /// Leave `r2`..`r6` and a completion mark in [`RESULTS`], and stop.
    fn finish(&mut self) {
        self.mov32(7, RESULTS);
        for (i, r) in (2..=6).enumerate() {
            self.str(r, 7, 4 * i as u16);
        }
        self.movs(2, 1);
        self.str(2, 7, 20);
        self.code(&[0xe7fe]); // b .
    }
}

/// What every program starts with: the clocks to TIM2 and DMA1, the stream
/// if there is to be one, SysTick free-running on the processor clock, and
/// TIM2 loaded with `psc` and `arr` and stopped. Leaves `r0` on TIM2 and
/// `r1` on SysTick.
fn prologue(code: &mut Asm, board: &Board, dma: Dma, psc: u32, arr: u32) {
    // TIM2EN, with WWDGEN and PWREN for the programs that want them.
    for (reg, bit) in [(board.tim2en, 1 | 1 << 11 | 1 << 28), board.dma_en] {
        code.mov32(0, reg);
        code.ldr(1, 0, 0);
        code.mov32(2, bit);
        code.code(&[0x4311]); // orrs r1, r2
        code.str(1, 0, 0);
    }
    if dma == Dma::Waiting {
        code.mov32(0, board.dma_unit);
        code.poke(0, 4, 1); // NDTR
        code.poke(0, 8, TIM2 + u32::from(CCR1)); // PAR
        code.poke(0, 12, DMA_BUFFER); // MAR
        code.poke(0, 0, 1); // CR: EN, peripheral to memory, nothing else
    }
    code.mov32(1, SYSTICK);
    code.poke(1, 4, 0x00ff_ffff); // SYST_RVR
    code.poke(1, 8, 0); // SYST_CVR
    code.poke(1, 0, 0b101); // SYST_CSR: CLKSOURCE | ENABLE
    code.mov32(0, TIM2);
    code.poke(0, ARR, arr);
    code.poke(0, PSC, psc);
    code.poke(0, EGR, 1); // UG: load both
    code.poke(0, SR, 0);
}

/// Let TIM2's interrupt through the NVIC, with `dier` enabling it. `r3` is
/// free before a program's measurement starts.
fn interrupts(code: &mut Asm, dier: u32) {
    code.mov32(3, NVIC_ISER0);
    code.poke(3, 0, 1 << 28);
    code.poke(0, DIER, dier);
}

/// A vector table with `reset` and `tim2` in it, every other vector on a
/// `b .`, then `handler` and `program` — given the address `program` will
/// run at — in that order.
fn image(handler: &[u16], program: impl FnOnce(&mut Asm)) -> Vec<u8> {
    const VECTORS: usize = TIM2_VECTOR + 1;
    let mut code = Asm(vec![0; VECTORS * 4]);
    let spin = FLASH + code.at() as u32 + 1;
    code.code(&[0xe7fe]);
    let tim2 = FLASH + code.at() as u32 + 1;
    code.code(handler);
    if !code.at().is_multiple_of(4) {
        code.code(&[0xbf00]); // nop
    }
    let reset = FLASH + code.at() as u32 + 1;
    program(&mut code);
    for vector in 0..VECTORS {
        let word = match vector {
            0 => STACK_TOP,
            1 => reset,
            TIM2_VECTOR => tim2,
            _ => spin,
        };
        code.0[vector * 4..vector * 4 + 4].copy_from_slice(&word.to_le_bytes());
    }
    code.0
}

// ---------------------------------------------------------------------------
// running one
// ---------------------------------------------------------------------------

fn boot(board: &Board, image: Vec<u8>) -> Machine {
    let entry = catalog::machine(board.name).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image);
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{} does not realize: {e}", board.name))
}

fn word(m: &Machine, addr: u32) -> u32 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}")) as u32
}

/// Run `image` for `millis` and return what it left: `r2`..`r6`.
fn run(board: &Board, dma: Dma, image: Vec<u8>, millis: u64) -> [u32; 5] {
    let mut m = boot(board, image);
    m.run_for(GlobalTime::from_nanos(millis * 1_000_000))
        .expect("it runs");
    assert_eq!(
        word(&m, RESULTS + 20),
        1,
        "{}, {dma:?}: the program did not finish",
        board.name
    );
    // The stream is what makes this the case it claims to be.
    assert_eq!(
        word(&m, board.dma_unit) & 1,
        u32::from(dma == Dma::Waiting),
        "{}, {dma:?}: the stream's EN",
        board.name
    );
    [0, 4, 8, 12, 16].map(|off| word(&m, RESULTS + off))
}

/// SysTick counts down through 24 bits: the cycles from reading `from` to
/// reading `to`.
fn cycles(from: u32, to: u32) -> u32 {
    from.wrapping_sub(to) & 0x00ff_ffff
}

/// How many counts a few instructions can straddle: none at 168 cycles a
/// count, a few at four.
fn counts_in(board: &Board, psc: u32, cycles: u32) -> u32 {
    cycles.div_ceil(board.cycles_per_count(psc))
}

/// What a trip round a polling loop, or an exception entry and the load
/// after it, may cost in processor cycles. Generous: the claim is about a
/// millisecond.
const SLACK: u32 = 40;

// ---------------------------------------------------------------------------
// the three claims
// ---------------------------------------------------------------------------

/// A busy wait on the counter — the body of every microsecond delay — ends
/// on its target, and took the processor that long.
fn busy_wait(board: &Board, dma: Dma, burn: u32, wait_us: u32) -> [u32; 5] {
    let psc = board.micros_psc();
    //          <prologue>
    //          movs r2, #1
    //          str  r2, [r0, #CR1]     ; CEN
    //          mov32 r7, wait
    //          <burn>
    //          ldr  r2, [r0, #CNT]     ; t0
    //          ldr  r4, [r1, #8]       ; SYST_CVR
    //          adds r3, r2, r7         ; target = t0 + wait
    //    1:    ldr  r5, [r0, #CNT]
    //          cmp  r5, r3
    //          bcc  1b
    //          ldr  r6, [r1, #8]       ; SYST_CVR
    //          <finish>
    let image = image(&[0xe7fe], |code| {
        prologue(code, board, dma, psc, 0xffff_ffff);
        code.poke(0, CR1, 1);
        code.mov32(7, wait_us);
        code.burn(burn);
        code.ldr(2, 0, CNT);
        code.ldr(4, 1, 8);
        code.code(&[0x19d3]); // adds r3, r2, r7
        let top = code.at();
        code.ldr(5, 0, CNT);
        code.code(&[0x429d]); // cmp r5, r3
        code.back(0xd300, top);
        code.ldr(6, 1, 8);
        code.finish();
    });
    let got = run(board, dma, image, 6);
    let [t0, target, s0, seen, s1] = got;
    let label = format!("{}, {dma:?}, burn {burn}", board.name);
    assert_eq!(target, t0.wrapping_add(wait_us));
    // The first reading at or past the target is the target, give or take
    // what one trip round the loop spans.
    let late = seen.wrapping_sub(target);
    assert!(
        late <= counts_in(board, psc, SLACK),
        "{label}: from {t0}, a wait for {target} left the loop at {seen}"
    );
    // The first reading fell somewhere inside its count, so the wait is up
    // to one count short of `wait_us` whole ones, and a trip of the loop
    // long.
    let took = cycles(s0, s1);
    let per = board.cycles_per_count(psc);
    let whole = wait_us * per;
    assert!(
        (whole - per..=whole + per + SLACK).contains(&took),
        "{label}: a {wait_us} us wait took {took} cycles, not {whole}"
    );
    got
}

#[test]
fn a_busy_wait_on_the_counter_ends_on_its_target() {
    for board in BOARDS {
        // Rounds are a millisecond and a trip of the burn loop is four
        // cycles, so these start halfway into the second round and a fifth
        // of the way into the third. Not in the first: the stream was
        // enabled during it, and a round is shared or not as it begins.
        let round = board.round();
        for (burn, wait) in [(round * 3 / 8, 250), (round * 11 / 20, 1_700)] {
            same_either_way(board, |dma| busy_wait(board, dma, burn, wait));
        }
    }
}

/// A compare armed in the middle of a round interrupts on its count.
fn compare_interrupts(board: &Board, dma: Dma, burn: u32, wait_us: u32) -> [u32; 5] {
    let psc = board.micros_psc();
    // r4-r7 are not stacked, so what the handler leaves in them stays.
    //
    //  tim2:   ldr  r6, [r1, #8]       ; SYST_CVR
    //          ldr  r5, [r0, #CNT]
    //          movs r7, #0
    //          str  r7, [r0, #SR]      ; acknowledge
    //          bx   lr
    //
    //  reset:  <prologue> <interrupts: CC1IE>
    //          movs r2, #1
    //          str  r2, [r0, #CR1]     ; CEN
    //          mov32 r7, wait
    //          <burn>
    //          ldr  r2, [r0, #CNT]     ; t0
    //          adds r3, r2, r7         ; target = t0 + wait
    //          str  r3, [r0, #CCR1]
    //          ldr  r4, [r1, #8]       ; SYST_CVR
    //    1:    wfi
    //          cmp  r7, #0             ; cleared by the handler
    //          bne  1b
    //          <finish>
    let mut handler = Asm(Vec::new());
    handler.ldr(6, 1, 8);
    handler.ldr(5, 0, CNT);
    handler.movs(7, 0);
    handler.str(7, 0, SR);
    handler.code(&[0x4770]);
    let handler: Vec<u16> = handler
        .0
        .chunks(2)
        .map(|b| u16::from_le_bytes([b[0], b[1]]))
        .collect();
    let image = image(&handler, |code| {
        prologue(code, board, dma, psc, 0xffff_ffff);
        interrupts(code, 1 << 1);
        code.poke(0, CR1, 1);
        code.mov32(7, wait_us);
        code.burn(burn);
        code.ldr(2, 0, CNT);
        code.code(&[0x19d3]); // adds r3, r2, r7
        code.str(3, 0, CCR1);
        code.ldr(4, 1, 8);
        let top = code.at();
        code.code(&[0xbf30, 0x2f00]); // wfi ; cmp r7, #0
        code.back(0xd100, top);
        code.finish();
    });
    let got = run(board, dma, image, 6);
    let [t0, target, s0, seen, s1] = got;
    let label = format!("{}, {dma:?}, burn {burn}", board.name);
    assert_eq!(target, t0.wrapping_add(wait_us));
    // The handler's first instructions run a dozen cycles after the match:
    // exception entry, and the load before this one.
    let late = seen.wrapping_sub(target);
    assert!(
        late <= counts_in(board, psc, SLACK),
        "{label}: armed at {t0} for {target}, the handler read {seen}"
    );
    let took = cycles(s0, s1);
    let per = board.cycles_per_count(psc);
    let whole = wait_us * per;
    assert!(
        (whole - per - SLACK..=whole + per + SLACK).contains(&took),
        "{label}: a {wait_us} us compare arrived after {took} cycles, not {whole}"
    );
    got
}

#[test]
fn a_compare_armed_mid_round_interrupts_on_its_count() {
    for board in BOARDS {
        let round = board.round();
        // Inside one round, and across a round boundary.
        for (burn, wait) in [(round * 3 / 8, 300), (round * 11 / 20, 1_300)] {
            same_either_way(board, |dma| compare_interrupts(board, dma, burn, wait));
        }
    }
}

/// A counter enabled in the middle of a round counts from the instruction
/// that enabled it: its first update comes one period after the write.
fn a_period(board: &Board, dma: Dma, burn: u32, period: u32) -> [u32; 5] {
    //  tim2:   ldr  r6, [r1, #8]       ; SYST_CVR
    //          ldr  r5, [r0, #CNT]
    //          movs r7, #0
    //          str  r7, [r0, #CR1]     ; stop
    //          str  r7, [r0, #SR]      ; acknowledge
    //          bx   lr
    //
    //  reset:  <prologue: ARR = period - 1> <interrupts: UIE>
    //          movs r7, #1
    //          <burn>
    //          ldr  r3, [r0, #CNT]     ; zero: it is not counting yet
    //          ldr  r4, [r1, #8]       ; SYST_CVR
    //          str  r7, [r0, #CR1]     ; CEN
    //    1:    wfi
    //          cmp  r7, #0
    //          bne  1b
    //          <finish>
    let mut handler = Asm(Vec::new());
    handler.ldr(6, 1, 8);
    handler.ldr(5, 0, CNT);
    handler.movs(7, 0);
    handler.str(7, 0, CR1);
    handler.str(7, 0, SR);
    handler.code(&[0x4770]);
    let handler: Vec<u16> = handler
        .0
        .chunks(2)
        .map(|b| u16::from_le_bytes([b[0], b[1]]))
        .collect();
    let image = image(&handler, |code| {
        prologue(code, board, dma, 0, period - 1);
        interrupts(code, 1 << 0);
        code.movs(7, 1);
        code.burn(burn);
        code.ldr(3, 0, CNT);
        code.ldr(4, 1, 8);
        code.str(7, 0, CR1);
        let top = code.at();
        code.code(&[0xbf30, 0x2f00]); // wfi ; cmp r7, #0
        code.back(0xd100, top);
        code.finish();
    });
    let got = run(board, dma, image, 6);
    let [_, before, s0, seen, s1] = got;
    let label = format!("{}, {dma:?}, burn {burn}", board.name);
    assert_eq!(before, 0, "{label}: stopped, the counter stands at zero");
    // The counter wrapped to zero at the update and the handler read it a
    // dozen cycles on.
    assert!(
        seen <= counts_in(board, 0, SLACK),
        "{label}: the handler read {seen} after the update"
    );
    let took = cycles(s0, s1);
    let per = board.cycles_per_count(0);
    let whole = period * per;
    assert!(
        (whole - per..=whole + per + SLACK).contains(&took),
        "{label}: a period of {period} counts took {took} cycles, not {whole}"
    );
    got
}

#[test]
fn a_counter_enabled_mid_round_counts_from_the_write() {
    for board in BOARDS {
        let round = board.round();
        // In timer counts: 0.3 and 1.3 of a round.
        let per_round = board.timclk / 1000;
        for (burn, period) in [
            (round * 3 / 8, per_round * 3 / 10),
            (round * 11 / 20, per_round * 13 / 10),
        ] {
            same_either_way(board, |dma| a_period(board, dma, burn, period));
        }
    }
}

// ---------------------------------------------------------------------------
// the watchdogs and the calendar
// ---------------------------------------------------------------------------

/// A loop on `WWDG_CR` waiting for the window to open leaves on the
/// decrement that opened it, and the refresh it then writes is accepted.
fn window_opens(board: &Board, dma: Dma, burn: u32) -> [u32; 5] {
    // Five decrements of 4096 PCLK1 cycles from the top of the count.
    const DECREMENTS: u32 = 5;
    //          <prologue>
    //          mov32 r0, WWDG
    //          str  #0x7a, [r0, #4]    ; CFR: W = 0x7a, WDGTB = 0
    //          <burn>
    //          str  #0xff, [r0]        ; CR: WDGA, T = 0x7f
    //          ldr  r4, [r1, #8]       ; SYST_CVR
    //    1:    ldr  r5, [r0]
    //          cmp  r5, #0xfa          ; WDGA | W
    //          bhi  1b
    //          ldr  r6, [r1, #8]       ; SYST_CVR
    //          str  #0xff, [r0]        ; refresh, inside the window
    //          ldr  r3, [r0]
    //          <finish>
    let image = image(&[0xe7fe], |code| {
        prologue(code, board, dma, 0, 0xffff_ffff);
        code.mov32(0, WWDG);
        code.poke(0, 4, 0x7a);
        code.burn(burn);
        code.poke(0, 0, 0xff);
        code.ldr(4, 1, 8);
        let top = code.at();
        code.ldr(5, 0, 0);
        code.code(&[0x2dfa]); // cmp r5, #0xfa
        code.back(0xd800, top);
        code.ldr(6, 1, 8);
        code.poke(0, 0, 0xff);
        code.ldr(3, 0, 0);
        code.finish();
    });
    let per = board.hclk / board.pclk1 * 4096;
    let whole = DECREMENTS * per;
    // Long enough to get there — the burn is up to two and a quarter rounds
    // — and too short for the watchdog to run out after the refresh and
    // start the program again.
    let millis = u64::from(3 + whole / board.round());
    let got = run(board, dma, image, millis);
    let [_, after, s0, seen, s1] = got;
    let label = format!("{}, {dma:?}, burn {burn}", board.name);
    assert_eq!(seen, 0xfa, "{label}: the first count inside the window");
    assert_eq!(after, 0xff, "{label}: the refresh was taken");
    let took = cycles(s0, s1);
    assert!(
        (whole - SLACK..=whole + SLACK).contains(&took),
        "{label}: {DECREMENTS} decrements took {took} cycles, not {whole}"
    );
    got
}

#[test]
fn a_wait_for_the_watchdog_window_ends_on_its_decrement() {
    for board in BOARDS {
        let round = board.round();
        for burn in [round * 3 / 8, round * 11 / 20] {
            same_either_way(board, |dma| window_opens(board, dma, burn));
        }
    }
}

/// A loop on `IWDG_SR` waiting for a prescaler write to cross into the LSI
/// domain — what `HAL_IWDG_Init` does — leaves when it has: five LSI cycles.
fn prescaler_update(board: &Board, dma: Dma, burn: u32) -> [u32; 5] {
    //          <prologue>
    //          mov32 r0, IWDG
    //          <burn>
    //          str  #0x5555, [r0]      ; KR: unlock
    //          str  #1, [r0, #4]       ; PR
    //          ldr  r4, [r1, #8]       ; SYST_CVR
    //          ldr  r3, [r0, #0xc]     ; SR: PVU
    //    1:    ldr  r5, [r0, #0xc]
    //          cmp  r5, #0
    //          bne  1b
    //          ldr  r6, [r1, #8]       ; SYST_CVR
    //          <finish>
    let image = image(&[0xe7fe], |code| {
        prologue(code, board, dma, 0, 0xffff_ffff);
        code.mov32(0, IWDG);
        code.burn(burn);
        code.poke(0, 0, 0x5555);
        code.poke(0, 4, 1);
        code.ldr(4, 1, 8);
        code.ldr(3, 0, 0xc);
        let top = code.at();
        code.ldr(5, 0, 0xc);
        code.code(&[0x2d00]); // cmp r5, #0
        code.back(0xd100, top);
        code.ldr(6, 1, 8);
        code.finish();
    });
    let got = run(board, dma, image, 6);
    let [_, busy, s0, seen, s1] = got;
    let label = format!("{}, {dma:?}, burn {burn}", board.name);
    assert_eq!(busy, 1, "{label}: PVU stands after the write");
    assert_eq!(seen, 0);
    // The write fell somewhere inside an LSI cycle, so the flag stands for
    // between four and five whole ones.
    let took = cycles(s0, s1);
    let per = board.hclk / LSI_HZ;
    assert!(
        (4 * per - SLACK..=5 * per + SLACK).contains(&took),
        "{label}: PVU stood for {took} cycles, not five LSI cycles of {per}"
    );
    got
}

#[test]
fn a_wait_for_the_watchdog_prescaler_ends_when_it_has_crossed() {
    for board in BOARDS {
        let round = board.round();
        for burn in [round * 3 / 8, round * 11 / 20] {
            same_within(board, SLACK, |dma| prescaler_update(board, dma, burn));
        }
    }
}

/// A loop on `RTC_SSR` waiting for the sub-second count to move leaves when
/// it moves: within one of its periods, 1/256 s with the reset prescalers.
fn subsecond_moves(board: &Board, dma: Dma, burn: u32) -> [u32; 5] {
    //          <PWREN>
    //          mov32 r0, pwr_cr
    //          str  #0x100, [r0]       ; DBP
    //          mov32 r0, bdcr
    //          str  #1, [r0]           ; LSEON
    //    0:    ldr  r5, [r0]
    //          lsls r5, r5, #30        ; LSERDY into N
    //          bpl  0b
    //          <prologue>
    //          mov32 r0, bdcr
    //          str  #0x8101, [r0]      ; RTCEN | RTCSEL = LSE | LSEON
    //          mov32 r0, RTC
    //          str  #0xca, [r0, #0x24] ; WPR
    //          str  #0x53, [r0, #0x24]
    //          str  #0x20, [r0, #8]    ; CR: BYPSHAD
    //          <burn>
    //          ldr  r3, [r0, #0x28]    ; SSR
    //          ldr  r4, [r1, #8]       ; SYST_CVR
    //    1:    ldr  r5, [r0, #0x28]
    //          cmp  r5, r3
    //          beq  1b
    //          ldr  r6, [r1, #8]       ; SYST_CVR
    //          <finish>
    let image = image(&[0xe7fe], |code| {
        // Until the LSE is ready there is no RTCCLK and RCC holds the RTC's
        // `rtcen` low (RM0351 §6.2.14), so start it and wait for it as
        // firmware does — before the stream is enabled, so that both runs
        // reach the measurement below with the calendar already running.
        code.mov32(0, board.tim2en);
        code.ldr(1, 0, 0);
        code.mov32(2, 1 << 28); // PWREN
        code.code(&[0x4311]); // orrs r1, r2
        code.str(1, 0, 0);
        code.mov32(0, board.pwr_cr);
        code.poke(0, 0, 0x100);
        code.mov32(0, board.bdcr);
        code.poke(0, 0, 1);
        let ready = code.at();
        code.ldr(5, 0, 0);
        code.code(&[0x07ad]); // lsls r5, r5, #30
        code.back(0xd500, ready); // bpl
        prologue(code, board, dma, 0, 0xffff_ffff);
        code.mov32(0, board.bdcr);
        code.poke(0, 0, 0x8101);
        code.mov32(0, RTC);
        code.poke(0, 0x24, 0xca);
        code.poke(0, 0x24, 0x53);
        code.poke(0, 8, 0x20);
        code.burn(burn);
        code.ldr(3, 0, 0x28);
        code.ldr(4, 1, 8);
        let top = code.at();
        code.ldr(5, 0, 0x28);
        code.code(&[0x429d]); // cmp r5, r3
        code.back(0xd000, top);
        code.ldr(6, 1, 8);
        code.finish();
    });
    let got = run(board, dma, image, 8);
    let [_, first, s0, seen, s1] = got;
    let label = format!("{}, {dma:?}, burn {burn}", board.name);
    // It counts down, through eight bits with the reset `PREDIV_S`.
    assert_eq!(
        seen,
        first.wrapping_sub(1) & 0xff,
        "{label}: SSR went from {first} to {seen}"
    );
    let took = cycles(s0, s1);
    assert!(
        took <= board.hclk / 256 + SLACK,
        "{label}: SSR took {took} cycles to move"
    );
    got
}

#[test]
fn a_wait_for_the_subsecond_count_ends_when_it_moves() {
    for board in BOARDS {
        let round = board.round();
        for burn in [round * 3 / 8, round * 11 / 20] {
            same_within(board, SLACK, |dma| subsecond_moves(board, dma, burn));
        }
    }
}

// ---------------------------------------------------------------------------
// driven from outside, in short slices
// ---------------------------------------------------------------------------

/// Where the update handler keeps its tally: how many updates it has taken,
/// and what `TIM2_CNT` and `SYST_CVR` read on entry to the last one.
const TALLY: u32 = 0x2000_0200;

/// A period of `TIM2` in timer counts in the programs below: a quarter of a
/// millisecond at 4 MHz, fifty five-microsecond slices.
const PERIOD: u32 = 1_000;

/// The update handler: note when it ran, count the update, acknowledge.
///
/// ```text
///  tim2:  mov32 r3, TALLY
///         ldr  r2, [r1, #8]       ; SYST_CVR
///         str  r2, [r3, #8]
///         ldr  r2, [r0, #CNT]     ; how many counts since the update
///         str  r2, [r3, #4]
///         ldr  r2, [r3, #0]
///         adds r2, #1
///         str  r2, [r3, #0]
///         movs r2, #0
///         str  r2, [r0, #SR]      ; acknowledge
///         bx   lr
/// ```
fn tally_handler() -> Vec<u16> {
    let mut handler = Asm(Vec::new());
    handler.mov32(3, TALLY);
    handler.ldr(2, 1, 8);
    handler.str(2, 3, 8);
    handler.ldr(2, 0, CNT);
    handler.str(2, 3, 4);
    handler.ldr(2, 3, 0);
    handler.code(&[0x3201]); // adds r2, #1
    handler.str(2, 3, 0);
    handler.movs(2, 0);
    handler.str(2, 0, SR);
    handler.code(&[0x4770]);
    handler
        .0
        .chunks(2)
        .map(|b| u16::from_le_bytes([b[0], b[1]]))
        .collect()
}

/// `TIM2` free-running with `ARR = PERIOD - 1` and its update interrupt
/// enabled, started by the core in the middle of a round; with `gate`, the
/// core then takes `TIM2EN` away after one burn and gives it back after the
/// other.
///
/// ```text
///  reset: <prologue: ARR = PERIOD - 1> <interrupts: UIE>
///         mov32 r5, RCC_APB1ENR(1)
///         ldr  r6, [r5]           ; TIM2EN set
///         mov  r7, r6
///         movs r2, #1
///         bics r7, r2             ; TIM2EN clear
///         <burn>
///         movs r2, #1
///         mov32 r3, RESULTS
///         ldr  r4, [r1, #8]       ; SYST_CVR
///         str  r2, [r0, #CR1]     ; CEN
///         str  r4, [r3, #0]
///   gate: <burn>
///         mov32 r3, RESULTS
///         ldr  r4, [r1, #8]
///         str  r7, [r5]           ; TIM2EN clear: the counter stops
///         str  r4, [r3, #4]
///         <burn>
///         mov32 r3, RESULTS
///         ldr  r4, [r1, #8]
///         str  r6, [r5]           ; TIM2EN set: it goes on from there
///         str  r4, [r3, #8]
///         mov32 r3, RESULTS
///         movs r2, #1
///         str  r2, [r3, #20]      ; done
///    1:   wfi
///         b    1b
/// ```
///
/// Each of the three writes is the instruction after a `SYST_CVR` read, so
/// the cycles between two readings are the cycles between their writes.
///
/// With [`Start::Trigger`] the `CEN` write goes to `TIM1` instead, whose
/// `TRGO` starts `TIM2`, and there is no gate.
fn slices_program(
    board: &Board,
    dma: Dma,
    burn: u32,
    gate: Option<(u32, u32)>,
    start: Start,
) -> Vec<u8> {
    assert!(
        gate.is_none() || start == Start::Cen,
        "r7 is one or the other"
    );
    image(&tally_handler(), |code| {
        prologue(code, board, dma, 0, PERIOD - 1);
        interrupts(code, 1 << 0);
        code.mov32(5, board.tim2en);
        code.ldr(6, 5, 0);
        code.code(&[0x4637]); // mov r7, r6
        code.movs(2, 1);
        code.code(&[0x4397]); // bics r7, r2
        let starter = match start {
            Start::Cen => 0,
            Start::Trigger => {
                // TIM2_SMCR: TS = 000 (ITR0), SMS = 110 (trigger mode).
                code.poke(0, SMCR, 0b110);
                // TIM1_CR2: MMS = 001, TRGO is CNT_EN.
                code.mov32(7, TIM1);
                code.poke(7, CR2, 0b001 << 4);
                7
            }
        };
        code.burn(burn);
        code.movs(2, 1);
        code.mov32(3, RESULTS);
        code.ldr(4, 1, 8);
        code.str(2, starter, CR1);
        code.str(4, 3, 0);
        if let Some((off, on)) = gate {
            code.burn(off);
            code.mov32(3, RESULTS);
            code.ldr(4, 1, 8);
            code.str(7, 5, 0);
            code.str(4, 3, 4);
            code.burn(on);
            code.mov32(3, RESULTS);
            code.ldr(4, 1, 8);
            code.str(6, 5, 0);
            code.str(4, 3, 8);
        }
        code.mov32(3, RESULTS);
        code.movs(2, 1);
        code.str(2, 3, 20);
        // wfi ; b.n .-2 (T2, A7.7.12: imm11, from this instruction plus
        // four, so -6 bytes is 0x7fd).
        code.code(&[0xbf30, 0xe7fd]);
    })
}

/// What starts `TIM2` counting in [`slices_program`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Start {
    /// The core writes `TIM2_CR1.CEN`.
    Cen,
    /// The core writes `TIM1_CR1.CEN`, with `TIM1_CR2.MMS = 001` (`TRGO` is
    /// the counter enable, `CNT_EN`) and `TIM2` a slave in trigger mode on
    /// `ITR0` (`SMCR.SMS = 110`: the counter starts at a rising edge of
    /// `TRGI`); RM0090 §17.4.2, §18.4.2 and §18.4.3. `TRGO` reaches `TIM2`
    /// on a wire, not as an access.
    Trigger,
}

/// What an embedder sees between two `run_for` calls.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Sample {
    /// The core's cycle, from reset.
    at: u64,
    /// `TIM2_CNT`, by a debug read that moves nothing.
    cnt: u32,
    /// Updates the handler has taken.
    updates: u32,
    /// What `TIM2_CNT` read on entry to the last of them.
    entry_cnt: u32,
    /// What `SYST_CVR` read on entry to the last of them.
    entry_systick: u32,
}

/// The core's cycle count, from reset.
fn core_cycle(m: &Machine) -> u64 {
    let cpu = m
        .device("cpu")
        .and_then(|d| d.domain())
        .expect("the core has a clock domain");
    m.clocks().ticks(cpu).expect("a tick count")
}

/// One run, as [`in_slices`] reports it.
#[derive(Debug)]
struct Run {
    label: String,
    samples: Vec<Sample>,
    /// The `SYST_CVR` readings before the `CEN` write and the two gate
    /// writes.
    stored: [u32; 3],
}

impl Run {
    fn last(&self) -> Sample {
        *self.samples.last().expect("a sample")
    }

    /// The cycles from the `CEN` write to the first and to the second gate
    /// write.
    fn gate(&self) -> (u64, u64) {
        let [s0, s1, s2] = self.stored;
        (u64::from(cycles(s0, s1)), u64::from(cycles(s0, s2)))
    }

    /// The core cycle the `CEN` write took effect on, as the counter tells
    /// it: the first sample in which it has counted, less what it counted.
    /// Every other sample is then held to that.
    fn start(&self) -> u64 {
        let first = self
            .samples
            .iter()
            .find(|s| s.cnt != 0)
            .unwrap_or_else(|| panic!("{}: the counter never moved", self.label));
        assert_eq!(first.updates, 0, "{}: the first count seen", self.label);
        first.at - u64::from(first.cnt)
    }
}

/// Boot `image` with rounds of `quantum_ns` and drive it as an embedder
/// does: `run_for(slice_ns)` again and again, looking at the board between
/// calls, until three milliseconds have passed.
fn in_slices(board: &Board, dma: Dma, image: Vec<u8>, quantum_ns: u64, slice_ns: u64) -> Run {
    in_slices_under(
        board,
        dma,
        image,
        quantum_ns,
        slice_ns,
        ThreadingMode::Deterministic,
        0,
    )
}

/// [`in_slices`] with the rounds run under `mode`, on a pool of `workers`
/// (which only [`ThreadingMode::Parallel`] reads: with none, a dispatched
/// round runs its jobs inline, one after another, on the host thread).
fn in_slices_under(
    board: &Board,
    dma: Dma,
    image: Vec<u8>,
    quantum_ns: u64,
    slice_ns: u64,
    mode: ThreadingMode,
    workers: usize,
) -> Run {
    const MICROS: u64 = 3_000;
    let entry = catalog::machine(board.name).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image);
    options.realize.scheduler.quantum = GlobalTime::from_nanos(quantum_ns);
    options.realize.threading = Some(mode);
    if mode == ThreadingMode::Parallel {
        options.realize.scheduler.workers = workers;
    }
    let registry = catalog::registry().expect("a registry");
    let mut m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{} does not realize: {e}", board.name));
    let label = format!(
        "{}, {dma:?}, {mode:?} with {workers} workers, quantum {quantum_ns} ns, slices of \
         {slice_ns} ns",
        board.name
    );
    let mut samples = Vec::new();
    let mut elapsed = 0;
    while elapsed < MICROS * 1_000 {
        m.run_for(GlobalTime::from_nanos(slice_ns))
            .expect("it runs");
        elapsed += slice_ns;
        samples.push(Sample {
            at: core_cycle(&m),
            cnt: word(&m, TIM2 + u32::from(CNT)),
            updates: word(&m, TALLY),
            entry_cnt: word(&m, TALLY + 4),
            entry_systick: word(&m, TALLY + 8),
        });
    }
    // `run_for` may return with up to a round elapsed and not yet executed;
    // the next call executes it.
    let whole = MICROS * u64::from(board.hclk) / 1_000_000;
    let round = quantum_ns * u64::from(board.hclk) / 1_000_000_000;
    assert!(
        core_cycle(&m) + round >= whole,
        "{label}: the core ran the span: {} of {whole} cycles",
        core_cycle(&m)
    );
    assert_eq!(word(&m, RESULTS + 20), 1, "{label}: the program finished");
    assert_eq!(
        word(&m, board.dma_unit) & 1,
        u32::from(dma == Dma::Waiting),
        "{label}: the stream's EN"
    );
    if mode == ThreadingMode::Parallel {
        // The case this run claims to be: rounds dispatched to workers, in
        // which the core and the controller may be in their `run` calls at
        // once, or with none, run inline. Whether two calls overlapped in a
        // given round is the host's to decide, so that is not what is
        // asserted. A build without `std` has no threads to start, so its
        // pool runs every job inline: there it is what was asked for that
        // is checked, and the workers only where they can exist.
        let pool = m.scheduler().pool().expect("a dispatching mode has a pool");
        assert_eq!(
            pool.requested_workers(),
            workers,
            "{label}: the pool asked for"
        );
        if cfg!(feature = "std") {
            assert_eq!(
                pool.workers(),
                workers,
                "{label}: the pool the rounds were dispatched to"
            );
        }
    }
    let stored = [0, 4, 8].map(|off| word(&m, RESULTS + off));
    Run {
        label,
        samples,
        stored,
    }
}

/// What `TIM2_CNT` reads, and how many updates the counter has made, at
/// core cycle `at`: counting from `start`, and standing still between
/// `gap`'s two cycles if there is one, both counted from `start`. Only the
/// boards whose timer counts at the core's rate are run, so a count is a
/// cycle.
fn expected(start: u64, gap: Option<(u64, u64)>, at: u64) -> Option<(u32, u32)> {
    let since = at.checked_sub(start)?;
    let counts = match gap {
        Some((off, _)) if since < off => since,
        // The block reads as zero without its clock.
        Some((off, on)) if since < on => return Some((0, off as u32 / PERIOD)),
        Some((off, on)) => off + since - on,
        None => since,
    } as u32;
    Some((counts % PERIOD, counts / PERIOD))
}

/// How late the last update's handler ran: in cycles, from the `CEN` write
/// to the handler's `SYST_CVR` read, less the periods counted and the
/// cycles the clock was away; and in counts, what it read of `TIM2_CNT`.
fn lateness(run: &Run, gap: Option<(u64, u64)>) -> (u64, u32) {
    let last = run.last();
    assert!(last.updates > 2, "{}: {last:?}", run.label);
    let away = gap.map_or(0, |(off, on)| on - off);
    let since = u64::from(cycles(run.stored[0], last.entry_systick));
    let lateness = since - away - u64::from(last.updates) * u64::from(PERIOD);
    (lateness, last.entry_cnt)
}

/// Every sample of `run` against the arithmetic: the count `TIM2_CNT` holds,
/// to the count, and the update tally, give or take the one whose handler is
/// still on its way.
fn check_samples(run: &Run, start: u64, gap: Option<(u64, u64)>) {
    let mut checked = 0;
    for s in &run.samples {
        let Some((cnt, updates)) = expected(start, gap, s.at) else {
            continue;
        };
        checked += 1;
        let label = &run.label;
        assert_eq!(
            s.cnt, cnt,
            "{label}: TIM2_CNT at cycle {} (started at {start}, gap {gap:?}): {s:?}",
            s.at
        );
        // The handler counts an update some twenty cycles after it.
        let on_its_way = cnt <= 2 * SLACK && s.updates + 1 == updates;
        assert!(
            s.updates == updates || on_its_way,
            "{label}: {updates} updates by cycle {}: {s:?}",
            s.at
        );
    }
    assert!(checked > 0, "{}: no sample after the start", run.label);
}

/// The boards whose `TIM2` counts at the core's rate out of reset: the
/// arithmetic above is in cycles.
fn one_to_one() -> impl Iterator<Item = &'static Board> {
    BOARDS.iter().filter(|b| b.hclk == b.timclk)
}

/// Each run of one program is held to that program's other runs: the same
/// `SYST_CVR` readings before its writes, so the same instructions on the
/// same cycles, and handlers exactly as late after their updates.
fn same_program(board: &Board, runs: &[(Run, (u64, u32))]) {
    let (first, late) = &runs[0];
    for (run, l) in runs {
        assert_eq!(
            run.stored, first.stored,
            "{}: the program's writes on the same cycles as in {}",
            run.label, first.label
        );
        assert_eq!(
            l, late,
            "{}: the handler as late after its update as in {}",
            run.label, first.label
        );
    }
    assert!(
        late.0 <= u64::from(SLACK),
        "{}: a handler {late:?} after its update",
        board.name
    );
}

/// A timer the core starts with a register write counts from that write,
/// and its update interrupts arrive on their counts, when the board is
/// driven in five-microsecond `run_for` slices at a five-microsecond
/// quantum with a DMA stream enabled: the core then shares its crystal,
/// and nothing catches the timer up along it (`LazyHandle::writer_tick`
/// places the write).
///
/// The control is the core alone on its crystal, which was always right: a
/// different program (no stream is enabled), so what has to agree with it
/// is how late each handler runs after its update — counted from the `CEN`
/// write by the handler's own `SYST_CVR` reading, so independently of where
/// the counter says it started. Then each run with the stream enabled, in
/// five-microsecond slices at a five-microsecond and at a millisecond
/// quantum and in one call at a millisecond quantum, is held to the
/// arithmetic at every slice: `TIM2_CNT` is the cycles since the write,
/// modulo the period, and the update tally their quotient.
#[test]
fn a_timer_started_by_a_write_counts_from_it_in_short_slices() {
    for board in one_to_one() {
        let burn = board.round() * 3 / 8;
        let image = slices_program(board, Dma::Off, burn, None, Start::Cen);
        let alone = in_slices(board, Dma::Off, image, 5_000, 5_000);
        check_samples(&alone, alone.start(), None);
        let control = lateness(&alone, None);
        let mut runs = Vec::new();
        for (quantum, slice) in [(5_000, 5_000), (1_000_000, 5_000), (1_000_000, 3_000_000)] {
            let image = slices_program(board, Dma::Waiting, burn, None, Start::Cen);
            let run = in_slices(board, Dma::Waiting, image, quantum, slice);
            let late = lateness(&run, None);
            assert_eq!(
                late, control,
                "{}: the handler as late after its update as in {}",
                run.label, alone.label
            );
            // One program, so one start: the first run's slices tell it, and
            // the runs after it are held to the same.
            let start = runs
                .first()
                .map_or_else(|| run.start(), |(r, _): &(Run, _)| r.start());
            check_samples(&run, start, None);
            runs.push((run, late));
        }
        same_program(board, &runs);
    }
}

/// A timer whose clock the RCC takes away and gives back stands still in
/// between and goes on from there, and the update the returning clock
/// brings interrupts on its count — in five-microsecond slices at a
/// five-microsecond quantum, in the same slices at a millisecond one, and
/// in one call.
///
/// No stream is enabled, so the core has its crystal to itself; the next
/// test is the same with one.
#[test]
fn a_timer_without_its_clock_stands_still_and_goes_on() {
    // The F407 board wires no peripheral's clock gate but the USB cores'
    // (docs/platforms/stm32f407.md): its TIM2 counts with `TIM2EN` clear.
    for board in one_to_one().filter(|b| b.name != "stm32f407") {
        let burn = board.round() * 3 / 8;
        // At four cycles a trip: about 80 and 200 counts of the period.
        let gate = Some((board.round() / 48, board.round() / 20));
        let mut runs = Vec::new();
        for (quantum, slice) in [(5_000, 5_000), (1_000_000, 5_000), (1_000_000, 3_000_000)] {
            let image = slices_program(board, Dma::Off, burn, gate, Start::Cen);
            let run = in_slices(board, Dma::Off, image, quantum, slice);
            let start = runs
                .first()
                .map_or_else(|| run.start(), |(r, _): &(Run, _)| r.start());
            let gap = run.gate();
            check_samples(&run, start, Some(gap));
            let late = lateness(&run, Some(gap));
            runs.push((run, late));
        }
        same_program(board, &runs);
    }
}

/// The same timer with a DMA stream waiting: the clock gate's two edges
/// reach the timer on a wire from `st.rcc`, which carries no requester, and
/// on the crystal the stream makes a shared one they used to land where the
/// round began (`LazyHandle::input_tick` now says where the `RCC` write
/// stands). Each run is held to the arithmetic at every slice, and to the
/// core-alone control by how late the handler runs after its update.
#[test]
fn a_timer_without_its_clock_stands_still_with_a_stream_waiting() {
    for board in one_to_one().filter(|b| b.name != "stm32f407") {
        let burn = board.round() * 3 / 8;
        let gate = Some((board.round() / 48, board.round() / 20));
        let image = slices_program(board, Dma::Off, burn, gate, Start::Cen);
        let alone = in_slices(board, Dma::Off, image, 5_000, 5_000);
        let gap = alone.gate();
        check_samples(&alone, alone.start(), Some(gap));
        let control = lateness(&alone, Some(gap));
        let mut runs = Vec::new();
        for (quantum, slice) in [(5_000, 5_000), (1_000_000, 5_000), (1_000_000, 3_000_000)] {
            let image = slices_program(board, Dma::Waiting, burn, gate, Start::Cen);
            let run = in_slices(board, Dma::Waiting, image, quantum, slice);
            let gap = run.gate();
            let late = lateness(&run, Some(gap));
            assert_eq!(
                late, control,
                "{}: the handler as late after its update as in {}",
                run.label, alone.label
            );
            let start = runs
                .first()
                .map_or_else(|| run.start(), |(r, _): &(Run, _)| r.start());
            check_samples(&run, start, Some(gap));
            runs.push((run, late));
        }
        same_program(board, &runs);
    }
}

/// A timer started by another timer's `TRGO` on its `ITR0` counts from the
/// write that started the master, with a DMA stream waiting as without one:
/// the trigger reaches the slave on a wire, as the clock gate does, and
/// used to land where the round began (`LazyHandle::input_tick`). Only
/// `stm32f407` wires `TIM1`'s `TRGO` to `TIM2`.
#[test]
fn a_timer_triggered_by_another_counts_from_the_write_with_a_stream_waiting() {
    for board in one_to_one().filter(|b| b.name == "stm32f407") {
        let burn = board.round() * 3 / 8;
        let image = slices_program(board, Dma::Off, burn, None, Start::Trigger);
        let alone = in_slices(board, Dma::Off, image, 5_000, 5_000);
        check_samples(&alone, alone.start(), None);
        let control = lateness(&alone, None);
        let mut runs = Vec::new();
        for (quantum, slice) in [(5_000, 5_000), (1_000_000, 5_000), (1_000_000, 3_000_000)] {
            let image = slices_program(board, Dma::Waiting, burn, None, Start::Trigger);
            let run = in_slices(board, Dma::Waiting, image, quantum, slice);
            let late = lateness(&run, None);
            assert_eq!(
                late, control,
                "{}: the handler as late after its update as in {}",
                run.label, alone.label
            );
            let start = runs
                .first()
                .map_or_else(|| run.start(), |(r, _): &(Run, _)| r.start());
            check_samples(&run, start, None);
            runs.push((run, late));
        }
        same_program(board, &runs);
    }
}

/// The clock gate's two edges and the trigger, with a stream waiting, in
/// **dispatched** rounds ([`ThreadingMode::Parallel`]): the core and the
/// DMA controller execute at once, so the timer may not be carried to where
/// the `RCC` or `TIM1` write stands — the controller could be executing the
/// start of the round at that instant. The edge is recorded at that tick
/// (`LazyHandle::input_tick`) and applied when the timer's catch-up passes
/// it. Each run is held to the arithmetic at every slice and to the
/// deterministic core-alone control by how late the handler runs.
///
/// And with no workers, where a dispatched round runs its jobs inline on
/// the host thread, one after another. The same program reads the same
/// counters, slice for slice, in deterministic rounds, in dispatched ones
/// with workers and in dispatched ones without. Inline, stm32f407's handler
/// read `TIM2_CNT` two counts early (26 against 28): the timer, on the
/// crystal the core shares with the stream, was armed along the cursor of a
/// runnable alone on another crystal, and the timer's link took that view
/// for the core's and kept answering its accesses from a cursor that was
/// not moving.
#[test]
fn gate_and_trigger_edges_land_on_their_writes_in_dispatched_rounds() {
    for board in one_to_one() {
        let burn = board.round() * 3 / 8;
        // The F407 board draws no clock gate for TIM2, but it is the one
        // that wires TIM1's TRGO to TIM2's ITR0.
        let (gate, start) = if board.name == "stm32f407" {
            (None, Start::Trigger)
        } else {
            (Some((board.round() / 48, board.round() / 20)), Start::Cen)
        };
        let image = slices_program(board, Dma::Off, burn, gate, start);
        let alone = in_slices(board, Dma::Off, image, 5_000, 5_000);
        let gap = gate.map(|_| alone.gate());
        check_samples(&alone, alone.start(), gap);
        let control = lateness(&alone, gap);
        let mut runs = Vec::new();
        for (quantum, slice) in [(5_000, 5_000), (1_000_000, 5_000), (1_000_000, 3_000_000)] {
            // The first run's label and samples, for the others to match.
            let mut same: Option<(String, Vec<Sample>)> = None;
            for (mode, workers) in [
                (ThreadingMode::Deterministic, 0),
                (ThreadingMode::Parallel, 2),
                (ThreadingMode::Parallel, 0),
            ] {
                let image = slices_program(board, Dma::Waiting, burn, gate, start);
                let run =
                    in_slices_under(board, Dma::Waiting, image, quantum, slice, mode, workers);
                let gap = gate.map(|_| run.gate());
                let late = lateness(&run, gap);
                assert_eq!(
                    late, control,
                    "{}: the handler as late after its update as in {}",
                    run.label, alone.label
                );
                let start = runs
                    .first()
                    .map_or_else(|| run.start(), |(r, _): &(Run, _)| r.start());
                check_samples(&run, start, gap);
                match &same {
                    Some((label, samples)) => assert_eq!(
                        &run.samples, samples,
                        "{}: the counters read as in {label}",
                        run.label
                    ),
                    None => same = Some((run.label.clone(), run.samples.clone())),
                }
                runs.push((run, late));
            }
        }
        same_program(board, &runs);
    }
}
