//! Does a whole Cortex-M board run in real time?
//!
//! The bar this measures against: an embedded Cortex-M clocked at 60–70 MHz
//! has to run at the speed of the silicon, which is **70 M guest cycles per
//! wall second on a whole board**, one thread, release build. The interpreter
//! benchmarks time a bare core against a RAM; this one times everything a
//! catalog board puts around it — the scheduler's rounds, the clock forest,
//! every lazily-advanced peripheral's catch-up, the other runnables on the
//! crystal — because a board that is 0.5× real time with a core that is 0.6×
//! has a second problem the core's own number cannot show.
//!
//! # What it runs
//!
//! Catalog boards, built exactly as `rsemu run` builds them, with a firmware
//! this file assembles ([`image`]). One row per board and workload:
//!
//! | workload | what the firmware does |
//! | --- | --- |
//! | `busy` | a load/add/store loop on SRAM, nothing enabled |
//! | `systick` | the same, with SysTick at 1 kHz and a counting handler |
//! | `tim` | the same, plus TIM2 at 10 kHz with its update interrupt |
//! | `poll` | a loop reading a USART's and the RTC's status registers |
//! | `wait` | a loop reading a running TIM2's counter and status register |
//! | `wait-dma` | the same with a DMA stream enabled and waiting for a request |
//!
//! On `stm32wb55` every workload first switches the clock tree to the 64 MHz
//! the part runs at with its radio on — HSE, PLL ×8 ÷2 ÷2, `SW = PLL` — and
//! `busy-msi` is the same busy loop left on the reset 4 MHz MSI, for the
//! contrast. `stm32f407` declares a fixed 168 MHz core.
//!
//! `wait-dma` is the `wait` loop on a crystal the core **shares**: an enabled
//! `st.dma` stream is a second runnable on it, so the scheduler gives the
//! core no live view and the timer is placed where its reader stands by the
//! link's other path (`LazyLink::accessor_tick`).
//!
//! # What it reports
//!
//! **Guest cycles per wall second** — ticks of the core's own clock domain
//! over the span, so a core the scheduler starved shows as a low number rather
//! than a fast one — and the **real-time ratio**, virtual time over wall time.
//! Median, minimum and maximum over the runs: other things run on the host and
//! a mean hides it.
//!
//! `--census` adds the accounting a profile has to be divided by, from an
//! untimed pass of the same span one round at a time: rounds per virtual
//! second, what ended them, which lazily-advanced device's next event was the
//! soonest when a round began, and the budgets the core was handed.
//!
//! # Running it
//!
//! ```text
//! cargo bench --bench board_realtime
//! cargo bench --bench board_realtime -- --runs 9 --millis 500
//! cargo bench --bench board_realtime -- --only wb55 --census
//! cargo bench --bench board_realtime -- --smoke          # CI: does it still work
//! cargo bench --bench board_realtime -- --dump /tmp/fw   # the images, to disassemble
//! ```
//!
//! **`cargo bench` only**, for the reason `benches/frame_time.rs` gives.
//!
//! # Why it checks the guest
//!
//! Each row asserts what its firmware should have done by the end of the
//! warm-up — the core's rate, the interrupt counts, the loop counter. A
//! firmware that fell into its fault handler is a `b .`, which is the fastest
//! workload there is, and would read as a speed-up.
//!
//! # Where a `wait` access goes
//!
//! `valgrind --tool=callgrind` on `--only stm32wb55/wait --runs 1 --millis 30`:
//! host instructions per read of a `TIM2` register, of which the loop makes
//! two in four guest instructions, so each read carries one of the other two
//! with it. 799 846 reads in the profile. *Before* is the timer caught up
//! through its slot by stepping, 1 931 108 642 instructions in all; *now* it
//! takes itself to the tick of the access by arithmetic
//! (`LazyLink::sync_with`, `st.tim`'s `glide`), 1 138 435 115.
//!
//! | where | before | now |
//! | --- | ---: | ---: |
//! | the core: `run_steps` (227 an instruction, two of them), `execute`, `load_store`, `read_mem`, the `adds` and the `b` | 818 | 818 |
//! | the address space: `AddressSpace::read`, `FlatEntry::read_value`, `Endian::load` | 265 | 265 |
//! | `st.tim`'s own `MemOps::read` and `read_register` | 135 | 115 |
//! | finding the tick: the link, the slot and five virtual calls before; the link's copy of the slot's numbers now | 326 | 113 |
//! | getting there: `Tim::advance_to` before, `glide` and `step` now | 843 | 82 |
//! | a read, all told | 2 387 | 1 393 |
//!
//! What the 843 were: the stepping loop 235, `drive_pins` 261 to learn that
//! no pin moved, `publish` 115 to recompute a next event that had not moved
//! either, `settle_outputs` 89, `settle_filters` 64, `settle_matches` 62,
//! `step` 17. A timer on the core's own clock has a new tick to reach on
//! every access, so none of it was skipped by being *caught up*.
//!
//! The first two lines are the floor for any register, and the `poll` row is
//! what it looks like: 1 238 instructions a read with both devices answering
//! in 100 to 200. The wall clock moved further than the count — 0.50x to
//! 1.03x of real time — because most of what went was locked instructions.
//!
//! # What the other rows say about the other devices
//!
//! `stm32.spi`, `st.i2c`, `st.i2c-v2`, `st.usart`, `st.usbfs`, `st.flash`
//! and `st.wb-cpu2` still keep their catch-up handle behind a lock, which an
//! access to one of them takes. In the `poll`, `systick` and `tim` rows that
//! costs nothing, because no firmware here touches them: an untimed USART
//! returns before the lock, and what is left of them is the catch-up at the
//! end of each round, under 0.1 % of the `tim` row (USB 0.39 M, I2C 0.19 M
//! and SPI 0.13 M instructions of 851 M) and less of the others. A row that
//! polls one of them is what would show a link paying for it.
//!
//! # What it does not have
//!
//! No row with idle skipping (`core::idle`) on (a board file can now ask for it with `idle-skip = true`; these do not): the switch is
//! `ArmV7m::set_idle_skip`, on the concrete core, and a catalog board hands
//! out `dyn Device`. None of these loops is one it would skip anyway — each
//! moves a register every iteration.

use std::collections::BTreeMap;
use std::time::Instant;

use rsemu::core::clock::GlobalTime;
use rsemu::core::sched::Ended;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// Where every board here maps the start of its flash.
const FLASH: u32 = 0x0800_0000;
/// Three words of SRAM the firmware counts in: SysTick interrupts, TIM2
/// interrupts, and the busy loop's running sum.
const COUNTERS: u32 = 0x2000_0000;
/// The initial stack pointer: 32 KiB up, inside SRAM1 on both parts.
const STACK_TOP: u32 = 0x2000_8000;
/// TIM2, at the start of APB1 on both parts.
const TIM2: u32 = 0x4000_0000;
/// TIM2's interrupt rate in the `tim` workload.
const TIM2_HZ: u64 = 10_000;

/// What differs between two parts, as far as this firmware is concerned.
struct Board {
    /// The catalog name.
    name: &'static str,
    /// The core's rate out of reset.
    reset_hclk: u64,
    /// The core's rate once the firmware has set the clocks up.
    hclk: u64,
    /// TIM2's kernel clock at that point.
    timclk: u64,
    /// Whether the firmware has to switch to the PLL to get there.
    pll: bool,
    /// The RCC register holding `TIM2EN` in bit 0.
    tim2en: u32,
    /// The RCC register and bit that clock the USART the `poll` loop reads.
    usart_en: (u32, u32),
    /// That USART's status register, and the RTC's.
    status: [u32; 2],
    /// The RCC register and bit that clock a DMA controller on the core's
    /// crystal, and that controller's first stream or channel — `CR`,
    /// `NDTR`, `PAR` and `M0AR` at 0, 4, 8 and 12 from it.
    dma: Option<(u32, u32, u32)>,
}

const BOARDS: &[Board] = &[
    Board {
        name: "stm32wb55",
        reset_hclk: 4_000_000,
        hclk: 64_000_000,
        timclk: 64_000_000,
        pll: true,
        tim2en: 0x5800_0058,                           // RCC_APB1ENR1
        usart_en: (0x5800_0060, 1 << 14),              // RCC_APB2ENR.USART1EN
        status: [0x4001_381c, 0x4000_280c],            // USART1_ISR, RTC_ISR
        dma: Some((0x5800_0048, 1 << 0, 0x4002_0008)), // AHB1ENR.DMA1EN, DMA1_CCR1
    },
    Board {
        name: "stm32f407",
        reset_hclk: 168_000_000,
        hclk: 168_000_000,
        timclk: 84_000_000,
        pll: false,
        tim2en: 0x4002_3840,                            // RCC_APB1ENR
        usart_en: (0x4002_3840, 1 << 17),               // RCC_APB1ENR.USART2EN
        status: [0x4000_4400, 0x4000_280c],             // USART2_SR, RTC_ISR
        dma: Some((0x4002_3830, 1 << 21, 0x4002_6010)), // AHB1ENR.DMA1EN, DMA1_S0CR
    },
];

/// What the firmware does once the clocks are set up.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Workload {
    /// The busy loop at the reset clock: no PLL, nothing enabled.
    BusyReset,
    /// The busy loop.
    Busy,
    /// The busy loop under a 1 kHz SysTick.
    SysTick,
    /// The busy loop under SysTick and a 10 kHz TIM2 update interrupt.
    Tim,
    /// A loop reading two peripherals' status registers.
    Poll,
    /// A loop reading a free-running timer's counter and its status
    /// register: what a firmware's delay loop is made of. The timer ticks
    /// at the core's own rate or half of it, so unlike the RTC it has
    /// somewhere new to be on every access.
    Wait,
    /// [`Workload::Wait`] beside an enabled DMA stream that never gets its
    /// request: a second runnable on the core's crystal.
    WaitDma,
}

impl Workload {
    fn name(self) -> &'static str {
        match self {
            Workload::BusyReset => "busy-msi",
            Workload::Busy => "busy",
            Workload::SysTick => "systick",
            Workload::Tim => "tim",
            Workload::Poll => "poll",
            Workload::Wait => "wait",
            Workload::WaitDma => "wait-dma",
        }
    }

    fn systick(self) -> bool {
        matches!(self, Workload::SysTick | Workload::Tim)
    }
}

// ---------------------------------------------------------------------------
// the firmware
// ---------------------------------------------------------------------------

/// A Thumb image under construction: halfwords, little-endian.
struct Asm(Vec<u8>);

impl Asm {
    fn word(&mut self, w: u32) {
        self.0.extend_from_slice(&w.to_le_bytes());
    }

    fn code(&mut self, halfwords: &[u16]) {
        for h in halfwords {
            self.0.extend_from_slice(&h.to_le_bytes());
        }
    }

    /// `movw rd, #lo16` then `movt rd, #hi16` (encoding T3 and T1, ARMv7-M
    /// ARM A7.7.76 and A7.7.79): a 32-bit constant with no literal pool, so
    /// every fragment below is position-independent.
    fn mov32(&mut self, rd: u16, value: u32) {
        for (op, imm) in [(0xf240u16, value & 0xffff), (0xf2c0, value >> 16)] {
            let imm = imm as u16;
            self.code(&[
                op | (imm >> 11 & 1) << 10 | imm >> 12,
                (imm >> 8 & 7) << 12 | rd << 8 | (imm & 0xff),
            ]);
        }
    }

    /// The Thumb address of the next instruction.
    fn here(&self) -> u32 {
        FLASH + self.0.len() as u32 + 1
    }
}

/// The firmware for one row.
///
/// A vector table of 45 words — through TIM2's, interrupt 28 on both parts —
/// then, in order (`mov32` is the `movw`/`movt` pair of [`Asm::mov32`]):
///
/// ```text
/// spin:    b    .                   ; every vector not named below
///
/// systick: mov32 r0, COUNTERS
///          ldr  r1, [r0]
///          adds r1, #1
///          str  r1, [r0]
///          bx   lr
///
/// tim2:    mov32 r0, TIM2
///          movs r1, #0
///          str  r1, [r0, #0x10]     ; TIM2_SR: clear UIF
///          mov32 r0, COUNTERS
///          ldr  r1, [r0, #4]
///          adds r1, #1
///          str  r1, [r0, #4]
///          bx   lr
///
/// reset:                            ; -- a board with `pll`: 64 MHz off HSE
///          mov32 r0, 0x58000000     ; RCC
///          ldr  r1, [r0]
///          orr  r1, r1, #0x10000    ; CR.HSEON
///          str  r1, [r0]
/// 1:       ldr  r1, [r0]
///          tst  r1, #0x20000        ; CR.HSERDY
///          beq  1b
///          mov32 r1, 0x30000813     ; PLLCFGR: R = /2, REN, N = 8, M = /2, SRC = HSE
///          str  r1, [r0, #0x0c]
///          ldr  r1, [r0]
///          orr  r1, r1, #0x1000000  ; CR.PLLON
///          str  r1, [r0]
/// 2:       ldr  r1, [r0]
///          tst  r1, #0x2000000      ; CR.PLLRDY
///          beq  2b
///          mov32 r2, 0x58004000     ; FLASH_ACR
///          movs r1, #3
///          str  r1, [r2]            ; LATENCY = 3
///          ldr  r1, [r0, #8]
///          orr  r1, r1, #3          ; CFGR.SW = PLL
///          str  r1, [r0, #8]
/// 3:       ldr  r1, [r0, #8]
///          and  r1, r1, #0xc
///          cmp  r1, #0xc            ; CFGR.SWS = PLL
///          bne  3b
///                                   ; -- `systick` and `tim`
///          mov32 r0, 0xe000e010     ; SysTick
///          mov32 r1, hclk / 1000 - 1
///          str  r1, [r0, #4]        ; SYST_RVR
///          movs r1, #0
///          str  r1, [r0, #8]        ; SYST_CVR
///          movs r1, #7
///          str  r1, [r0]            ; SYST_CSR: CLKSOURCE | TICKINT | ENABLE
///                                   ; -- `tim`
///          mov32 r0, tim2en
///          ldr  r1, [r0]
///          orr  r1, r1, #1          ; TIM2EN
///          str  r1, [r0]
///          mov32 r0, TIM2
///          mov32 r1, timclk / 10000 - 1
///          str  r1, [r0, #0x2c]     ; TIM2_ARR
///          movs r1, #1
///          str  r1, [r0, #0x14]     ; TIM2_EGR.UG: load it
///          movs r1, #0
///          str  r1, [r0, #0x10]     ; TIM2_SR
///          movs r1, #1
///          str  r1, [r0, #0x0c]     ; TIM2_DIER.UIE
///          str  r1, [r0]            ; TIM2_CR1.CEN
///          mov32 r0, 0xe000e100     ; NVIC_ISER0
///          mov32 r1, 0x10000000     ; interrupt 28
///          str  r1, [r0]
///                                   ; -- `poll`
///          mov32 r0, usart_en.0
///          ldr  r1, [r0]
///          mov32 r2, usart_en.1
///          orrs r1, r2
///          str  r1, [r0]
///          mov32 r4, status[0]
///          mov32 r5, status[1]
///          movs r0, #0
/// poll:    ldr  r1, [r4]
///          ldr  r2, [r5]
///          adds r0, #1
///          b    poll
///                                   ; -- `wait-dma`, then as `wait`
///          mov32 r0, dma.0
///          ldr  r1, [r0]
///          mov32 r2, dma.1
///          orrs r1, r2
///          str  r1, [r0]
///          mov32 r0, dma.2
///          movs r1, #1
///          str  r1, [r0, #4]        ; NDTR = 1
///          mov32 r1, COUNTERS + 0x1000
///          str  r1, [r0, #12]       ; M0AR
///          mov32 r1, TIM2 + 0x34
///          str  r1, [r0, #8]        ; PAR
///          movs r1, #1
///          str  r1, [r0]            ; CR.EN, peripheral to memory
///                                   ; -- `wait`
///          mov32 r0, tim2en
///          ldr  r1, [r0]
///          orr  r1, r1, #1
///          str  r1, [r0]
///          mov32 r0, TIM2
///          mov32 r1, 0xffffffff
///          str  r1, [r0, #0x2c]     ; TIM2_ARR
///          movs r1, #1
///          str  r1, [r0, #0x14]     ; TIM2_EGR.UG: load it
///          movs r1, #0
///          str  r1, [r0, #0x10]     ; TIM2_SR
///          movs r1, #1
///          str  r1, [r0]            ; TIM2_CR1.CEN
///          mov32 r4, TIM2 + 0x24    ; TIM2_CNT
///          mov32 r5, TIM2 + 0x10    ; TIM2_SR
///          movs r0, #0
/// wait:    ldr  r1, [r4]
///          ldr  r2, [r5]
///          adds r0, #1
///          b    wait
///                                   ; -- every other workload
///          mov32 r2, COUNTERS + 8
///          movs r0, #0
/// busy:    adds r0, #1
///          ldr  r1, [r2]
///          adds r1, r1, r0
///          str  r1, [r2]
///          cmp  r0, #0
///          bne  busy
///          b    busy
/// ```
///
/// The fixed halfwords are what an assembler makes of that listing; `--dump`
/// writes the images out for anyone who would rather check than believe it.
fn image(board: &Board, workload: Workload) -> Vec<u8> {
    let mut code = Asm(Vec::new());
    // The table is filled in once the handlers have addresses.
    const VECTORS: usize = 45;
    code.0.resize(VECTORS * 4, 0);

    let spin = code.here();
    code.code(&[0xe7fe]);

    let systick = code.here();
    code.mov32(0, COUNTERS);
    code.code(&[0x6801, 0x3101, 0x6001, 0x4770]);

    let tim2 = code.here();
    code.mov32(0, TIM2);
    code.code(&[0x2100, 0x6101]);
    code.mov32(0, COUNTERS);
    code.code(&[0x6841, 0x3101, 0x6041, 0x4770]);

    let reset = code.here();
    if board.pll && workload != Workload::BusyReset {
        code.mov32(0, 0x5800_0000);
        code.code(&[0x6801, 0xf441, 0x3180, 0x6001]);
        code.code(&[0x6801, 0xf411, 0x3f00, 0xd0fb]);
        code.mov32(1, 0x3000_0813);
        code.code(&[0x60c1, 0x6801, 0xf041, 0x7180, 0x6001]);
        code.code(&[0x6801, 0xf011, 0x7f00, 0xd0fb]);
        code.mov32(2, 0x5800_4000);
        code.code(&[0x2103, 0x6011, 0x6881, 0xf041, 0x0103, 0x6081]);
        code.code(&[0x6881, 0xf001, 0x010c, 0x290c, 0xd1fa]);
    }
    if workload.systick() {
        code.mov32(0, 0xe000_e010);
        code.mov32(1, (board.hclk / 1000 - 1) as u32);
        code.code(&[0x6041, 0x2100, 0x6081, 0x2107, 0x6001]);
    }
    if workload == Workload::Tim {
        code.mov32(0, board.tim2en);
        code.code(&[0x6801, 0xf041, 0x0101, 0x6001]);
        code.mov32(0, TIM2);
        code.mov32(1, (board.timclk / TIM2_HZ - 1) as u32);
        code.code(&[
            0x62c1, 0x2101, 0x6141, 0x2100, 0x6101, 0x2101, 0x60c1, 0x6001,
        ]);
        code.mov32(0, 0xe000_e100);
        code.mov32(1, 0x1000_0000);
        code.code(&[0x6001]);
    }
    if workload == Workload::Poll {
        code.mov32(0, board.usart_en.0);
        code.code(&[0x6801]);
        code.mov32(2, board.usart_en.1);
        code.code(&[0x4311, 0x6001]);
        code.mov32(4, board.status[0]);
        code.mov32(5, board.status[1]);
        code.code(&[0x2000, 0x6821, 0x682a, 0x3001, 0xe7fb]);
    } else if matches!(workload, Workload::Wait | Workload::WaitDma) {
        if workload == Workload::WaitDma {
            let (en, bit, unit) = board.dma.expect("a row only where there is a controller");
            code.mov32(0, en);
            code.code(&[0x6801]);
            code.mov32(2, bit);
            code.code(&[0x4311, 0x6001]);
            code.mov32(0, unit);
            code.code(&[0x2101, 0x6041]);
            code.mov32(1, COUNTERS + 0x1000);
            code.code(&[0x60c1]);
            code.mov32(1, TIM2 + 0x34);
            code.code(&[0x6081, 0x2101, 0x6001]);
        }
        code.mov32(0, board.tim2en);
        code.code(&[0x6801, 0xf041, 0x0101, 0x6001]);
        code.mov32(0, TIM2);
        code.mov32(1, 0xffff_ffff);
        code.code(&[0x62c1, 0x2101, 0x6141, 0x2100, 0x6101, 0x2101, 0x6001]);
        code.mov32(4, TIM2 + 0x24);
        code.mov32(5, TIM2 + 0x10);
        code.code(&[0x2000, 0x6821, 0x682a, 0x3001, 0xe7fb]);
    } else {
        code.mov32(2, COUNTERS + 8);
        code.code(&[
            0x2000, 0x3001, 0x6811, 0x1809, 0x6011, 0x2800, 0xd1f9, 0xe7f8,
        ]);
    }

    let mut table = Asm(Vec::new());
    table.word(STACK_TOP);
    table.word(reset);
    for vector in 2..VECTORS {
        table.word(match vector {
            15 => systick,
            44 => tim2,
            _ => spin,
        });
    }
    code.0[..VECTORS * 4].copy_from_slice(&table.0);
    code.0
}

// ---------------------------------------------------------------------------
// measurement
// ---------------------------------------------------------------------------

fn boot(board: &Board, workload: Workload) -> Machine {
    let entry = catalog::machine(board.name).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options
        .realize
        .media
        .insert("firmware", image(board, workload));
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{} does not realize: {e}", board.name))
}

fn word(m: &Machine, addr: u32) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}"))
}

/// Ticks the core's own clock domain has counted.
fn cpu_ticks(m: &Machine) -> u64 {
    let domain = m
        .device("cpu")
        .and_then(|d| d.domain())
        .expect("the core has a clock domain");
    m.clocks().ticks(domain).expect("the forest knows it")
}

/// The core's rate, in hertz, as the forest has it now.
fn cpu_hz(m: &Machine) -> u64 {
    let domain = m
        .device("cpu")
        .and_then(|d| d.domain())
        .expect("the core has a clock domain");
    let f = m.clocks().domain_frequency(domain).expect("a frequency");
    f.num() / f.den()
}

fn nanos(ns: u64) -> GlobalTime {
    GlobalTime::from_nanos(ns)
}

/// Virtual time the firmware gets to set itself up in, in milliseconds.
const WARM_UP_MS: u64 = 20;

/// Boot a row and run it through its warm-up, checking the guest got where
/// its listing says.
fn warmed(board: &Board, workload: Workload) -> Machine {
    let mut m = boot(board, workload);
    m.run_for(nanos(WARM_UP_MS * 1_000_000)).expect("it runs");
    let hz = cpu_hz(&m);
    let expect = if workload == Workload::BusyReset {
        board.reset_hclk
    } else {
        board.hclk
    };
    assert_eq!(
        hz,
        expect,
        "{}/{}: the core's rate",
        board.name,
        workload.name()
    );
    m
}

/// What the firmware must have done over `ms` of virtual time ending now,
/// given the counters as they stood when the span began.
fn check_guest(board: &Board, workload: Workload, m: &Machine, before: [u64; 3], ms: u64) {
    let now = counters(m);
    let label = format!("{}/{}", board.name, workload.name());
    if workload.systick() {
        let got = now[0] - before[0];
        assert!(got.abs_diff(ms) <= 1, "{label}: {got} SysTicks in {ms} ms");
    }
    if workload == Workload::Tim {
        let got = now[1] - before[1];
        let want = ms * TIM2_HZ / 1000;
        assert!(
            got.abs_diff(want) <= 1,
            "{label}: {got} TIM2 updates, not {want}"
        );
    }
    if let (Workload::WaitDma, Some((_, _, unit))) = (workload, board.dma) {
        assert_eq!(word(m, unit) & 1, 1, "{label}: the stream is not enabled");
    }
    if matches!(workload, Workload::Wait | Workload::WaitDma) {
        // The counter the loop reads is running: a debug read finds it where
        // the last round left it, a whole warm-up and more from zero.
        let cnt = word(m, TIM2 + 0x24);
        let least = WARM_UP_MS * board.timclk / 2000;
        assert!(cnt >= least, "{label}: TIM2_CNT at {cnt}, not past {least}");
    } else if workload != Workload::Poll {
        assert_ne!(now[2], before[2], "{label}: the busy loop did not run");
    }
}

fn counters(m: &Machine) -> [u64; 3] {
    [
        word(m, COUNTERS),
        word(m, COUNTERS + 4),
        word(m, COUNTERS + 8),
    ]
}

/// One row's timed runs.
struct Measured {
    hz: u64,
    /// Per run: guest cycles per wall second.
    rate: Vec<f64>,
    /// Per run: virtual seconds per wall second.
    ratio: Vec<f64>,
}

fn measure(board: &Board, workload: Workload, runs: usize, ms: u64) -> Measured {
    let mut m = warmed(board, workload);
    let mut out = Measured {
        hz: cpu_hz(&m),
        rate: Vec::new(),
        ratio: Vec::new(),
    };
    for _ in 0..runs {
        let before = counters(&m);
        let ticks = cpu_ticks(&m);
        let started = Instant::now();
        m.run_for(nanos(ms * 1_000_000)).expect("it runs");
        let wall = started.elapsed().as_secs_f64();
        out.rate.push((cpu_ticks(&m) - ticks) as f64 / wall);
        out.ratio.push(ms as f64 / 1000.0 / wall);
        check_guest(board, workload, &m, before, ms);
    }
    out
}

/// `(median, min, max)`.
fn spread(samples: &[f64]) -> (f64, f64, f64) {
    let mut s = samples.to_vec();
    s.sort_by(f64::total_cmp);
    (s[s.len() / 2], s[0], s[s.len() - 1])
}

// ---------------------------------------------------------------------------
// the census
// ---------------------------------------------------------------------------

/// The same span one round at a time, counting instead of timing.
fn census(board: &Board, workload: Workload, ms: u64) {
    let mut m = warmed(board, workload);
    let cpu = m
        .device("cpu")
        .and_then(|d| d.runnable())
        .expect("the core is a runnable");
    let end = m.now().saturating_add(nanos(ms * 1_000_000));
    let mut rounds = 0u64;
    let mut ended: BTreeMap<String, u64> = BTreeMap::new();
    let mut soonest: BTreeMap<String, u64> = BTreeMap::new();
    let mut budgets: Vec<u64> = Vec::new();
    let mut fired = 0u64;
    while m.now() < end {
        // Which lazily-advanced device's own next event is the soonest, as
        // `Scheduler::lazy_deadline` will see it: what a `lazy` round ends on.
        let mut first: Option<(GlobalTime, &str)> = None;
        for d in m.devices() {
            let (Some(_), Some(domain)) = (d.lazy(), d.domain()) else {
                continue;
            };
            let Some(tick) = d.device().next_event_tick() else {
                continue;
            };
            let Ok(at) = m.clocks().global_time_of_tick(domain, tick) else {
                continue;
            };
            if at > m.now() && first.is_none_or(|(best, _)| at < best) {
                first = Some((at, d.path()));
            }
        }
        let first = first.map(|(_, path)| path.to_owned());
        let report = m.run_quantum().expect("a round runs");
        rounds += 1;
        fired += report.fired.len() as u64;
        *ended.entry(report.ended.to_string()).or_default() += 1;
        if report.ended == Ended::LAZY {
            *soonest.entry(first.unwrap_or_default()).or_default() += 1;
        }
        for (id, ticks) in &report.consumed {
            if *id == cpu {
                budgets.push(*ticks);
            }
        }
    }
    budgets.sort_unstable();
    let per_second = |n: u64| n as f64 * 1000.0 / ms as f64;
    println!(
        "    census    {:.0} rounds per virtual second, {:.0} queued events fired",
        per_second(rounds),
        per_second(fired)
    );
    let why: Vec<String> = ended.iter().map(|(k, v)| format!("{k} {v}")).collect();
    println!("      ended by    {}", why.join(", "));
    if !soonest.is_empty() {
        let who: Vec<String> = soonest.iter().map(|(k, v)| format!("{k} {v}")).collect();
        println!("      lazy rounds {}", who.join(", "));
    }
    if let (Some(min), Some(max)) = (budgets.first(), budgets.last()) {
        println!(
            "      core budget min {min}, median {}, max {max} ticks over {} rounds",
            budgets[budgets.len() / 2],
            budgets.len()
        );
    }
    let lazy = m.devices().iter().filter(|d| d.lazy().is_some()).count();
    let runnable = m
        .devices()
        .iter()
        .filter(|d| d.runnable().is_some())
        .count();
    println!(
        "      board       {} devices, {lazy} lazily advanced, {runnable} runnable",
        m.devices().len()
    );
}

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------

fn main() {
    let args = Args::parse(std::env::args().skip(1));
    if let Some(dir) = &args.dump {
        for board in BOARDS {
            for workload in workloads(board) {
                let path = format!("{dir}/{}-{}.bin", board.name, workload.name());
                std::fs::write(&path, image(board, workload)).expect("the image is written");
                println!("wrote {path}");
            }
        }
        return;
    }
    let (runs, ms) = if args.smoke {
        (1, 5)
    } else {
        (args.runs, args.millis)
    };
    println!("rsemu board real-time benchmark");
    println!("  host      {}", host());
    println!("  profile   {}", profile());
    println!(
        "  {runs} run(s) of {ms} ms of virtual time per row, after {WARM_UP_MS} ms of warm-up"
    );
    println!("  the bar: 1.00x real time, and 70 M cycles/s for a 64 MHz part");
    println!();
    println!(
        "  {:<10} {:<9} {:>7}   {:>31}   {:>22}",
        "board", "workload", "core", "M cycles / wall s (min-max)", "x real time (min-max)"
    );
    let mut ran = 0usize;
    for board in BOARDS {
        for workload in workloads(board) {
            let label = format!("{}/{}", board.name, workload.name());
            if args
                .only
                .as_deref()
                .is_some_and(|only| !label.contains(only))
            {
                continue;
            }
            ran += 1;
            let got = measure(board, workload, runs, ms);
            let (rate, rate_min, rate_max) = spread(&got.rate);
            let (ratio, ratio_min, ratio_max) = spread(&got.ratio);
            println!(
                "  {:<10} {:<9} {:>4} MHz   {:>9.2} ({:>7.2} - {:>7.2})   {:>7.3} ({:.3} - {:.3})",
                board.name,
                workload.name(),
                got.hz / 1_000_000,
                rate / 1e6,
                rate_min / 1e6,
                rate_max / 1e6,
                ratio,
                ratio_min,
                ratio_max
            );
            if args.census {
                census(board, workload, ms);
            }
        }
    }
    if ran == 0 {
        println!("`--only {}` matched no row", args.only.unwrap_or_default());
        std::process::exit(1);
    }
}

fn workloads(board: &Board) -> Vec<Workload> {
    let mut all = Vec::new();
    if board.pll {
        all.push(Workload::BusyReset);
    }
    all.extend([
        Workload::Busy,
        Workload::SysTick,
        Workload::Tim,
        Workload::Poll,
        Workload::Wait,
    ]);
    if board.dma.is_some() {
        all.push(Workload::WaitDma);
    }
    all
}

fn host() -> String {
    let model = std::fs::read_to_string("/proc/cpuinfo")
        .ok()
        .and_then(|text| {
            text.lines()
                .find(|l| l.starts_with("model name"))
                .and_then(|l| l.split_once(':'))
                .map(|(_, v)| v.trim().to_owned())
        })
        .unwrap_or_else(|| String::from("unknown CPU"));
    format!(
        "{model} ({} {})",
        std::env::consts::OS,
        std::env::consts::ARCH
    )
}

fn profile() -> &'static str {
    if cfg!(debug_assertions) {
        "DEBUG — every number below is meaningless; use `cargo bench`"
    } else {
        "optimised (debug assertions off)"
    }
}

/// The benchmark's own command line, hand-parsed.
struct Args {
    runs: usize,
    millis: u64,
    only: Option<String>,
    census: bool,
    smoke: bool,
    dump: Option<String>,
}

impl Args {
    fn parse<I: Iterator<Item = String>>(mut args: I) -> Args {
        // Five runs is the fewest a median and a spread mean anything over;
        // 200 ms is 12.8 M cycles of a 64 MHz core, long enough that a run is
        // hundreds of rounds and short enough that five of them are seconds.
        let mut out = Args {
            runs: 5,
            millis: 200,
            only: None,
            census: false,
            smoke: false,
            dump: None,
        };
        while let Some(arg) = args.next() {
            match arg.as_str() {
                "--runs" => out.runs = number(args.next(), "--runs").max(1) as usize,
                "--millis" => out.millis = number(args.next(), "--millis").max(1),
                "--only" => out.only = args.next(),
                "--dump" => out.dump = args.next(),
                "--census" => out.census = true,
                "--smoke" => out.smoke = true,
                // `cargo bench` passes this to every bench target.
                "--bench" => {}
                other => {
                    eprintln!("unknown argument `{other}`");
                    std::process::exit(2);
                }
            }
        }
        out
    }
}

fn number(value: Option<String>, flag: &str) -> u64 {
    value.and_then(|v| v.parse().ok()).unwrap_or_else(|| {
        eprintln!("{flag} takes a number");
        std::process::exit(2);
    })
}
