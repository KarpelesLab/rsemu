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
        hclk: 168_000_000,
        timclk: 84_000_000,
        tim2en: 0x4002_3840, // RCC_APB1ENR
        pclk1: 42_000_000,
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
    //          <prologue>
    //          mov32 r0, pwr_cr
    //          str  #0x100, [r0]       ; DBP
    //          mov32 r0, bdcr
    //          str  #1, [r0]           ; LSEON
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
        prologue(code, board, dma, 0, 0xffff_ffff);
        code.mov32(0, board.pwr_cr);
        code.poke(0, 0, 0x100);
        code.mov32(0, board.bdcr);
        code.poke(0, 0, 1);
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
