//! The `stm32l476` board, end to end, with no corpus.
//!
//! What `cargo test` always proves about the first STM32L4 board, with
//! firmware small enough to read in a doc comment and the rest played from
//! the host over the board's own bus — every access an ordinary, non-debug
//! one, so the clock gates see exactly what firmware would do:
//!
//! * the board realizes out of the catalog, and its memory map is RM0351's
//!   Table 1 and Figure 3;
//! * firmware runs from flash through the boot alias at zero and prints on
//!   USART2, the console — once `RCC_APB1ENR1.USART2EN` is set, and not
//!   before;
//! * a GPIO port is deaf until `RCC_AHB2ENR` clocks it, and then a write to
//!   `BSRR`/`BRR` moves the pin;
//! * SysTick and TIM2 interrupt the core — TIM2 through `wire tim2.irq ->
//!   cpu.irq28`, 28 being `TIM2_IRQn` — and their handlers run;
//! * `SYSRESETREQ` resets the chip through the RCC, and `RCC_CSR` says why;
//! * the independent watchdog's reset lands in `RCC_CSR` too;
//! * the clock tree follows the PLL sequence ST's HAL programs, from the
//!   4 MHz MSI to 80 MHz;
//! * a pin's edge crosses the SYSCFG mux into EXTI;
//! * DMA1 copies memory to memory, and USART2's receive request reaches DMA1
//!   channel 6 only when `CSELR` selects it (RM0351 Table 46);
//! * the serial buses, the card host and LPUART1 take the init a HAL gives
//!   them;
//! * the FMC's registers are at `0xA0000000` and its bank 1 at `0x60000000`,
//!   and an 8080-style panel an embedder maps behind NE1 sees exactly the
//!   command and data cycles the firmware makes — after `FMCEN` and `MBKEN`,
//!   and not before (RM0351 §16).
//!
//! Every address and bit number below is `stm32l476xx.h`'s (cmsis-device-l4
//! v1.7.5, Apache-2.0); reset values and tables are RM0351 Rev 11's, cited
//! where they are asserted. The firmware listings are `GNU as` output with
//! the source alongside.

#![cfg(feature = "machine-stm32l476")]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32l476";

const RCC: u64 = 0x4002_1000;
const RCC_CR: u64 = RCC;
const RCC_CFGR: u64 = RCC + 0x08;
const RCC_PLLCFGR: u64 = RCC + 0x0C;
const RCC_AHB2ENR: u64 = RCC + 0x4C;
const RCC_APB1ENR1: u64 = RCC + 0x58;
const RCC_APB2ENR: u64 = RCC + 0x60;
const RCC_CSR: u64 = RCC + 0x94;
const GPIOA: u64 = 0x4800_0000;
const GPIOC: u64 = 0x4800_0800;
const TIM2: u64 = 0x4000_0000;

/// The initial stack pointer: the top of SRAM1's 96 KiB.
const STACK: u32 = 0x2001_8000;

/// SP, PC = 0x08000008 | 1, then `b .`.
const IDLE: [u8; 10] = [0x00, 0x80, 0x01, 0x20, 0x09, 0x00, 0x00, 0x08, 0xfe, 0xe7];

/// The core's execution engine for this run: the board's default, the
/// interpreter, unless `RSEMU_V7M_ENGINE` names another — which is how every
/// test in this file is run again under `engine = "jit"` and `"jit-host"`,
/// the translated engines that must leave the guest exactly where the
/// interpreter does (`cpu::arm::v7m::engine`).
fn engine_from_env(options: &mut rsemu::machine::BuildOptions) {
    if let Ok(engine) = std::env::var("RSEMU_V7M_ENGINE") {
        options
            .resolve
            .params
            .push((String::from("engine"), engine));
    }
}

/// The board running `image` from the start of flash, and the far end of
/// USART2, the console.
fn boot(image: &[u8]) -> (Machine, Arc<CharPort>) {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    engine_from_env(&mut options);
    options.realize.media.insert("firmware", image.to_vec());
    let registry = catalog::registry().expect("a registry");
    let m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    let port = ports::open(&options.realize.hosts, "console").expect("USART2 opened it");
    (m, port)
}

fn try_rd(m: &Machine, addr: u64) -> Option<u64> {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEFAULT)
        .ok()
}

fn rd(m: &Machine, addr: u64) -> u64 {
    try_rd(m, addr).unwrap_or_else(|| panic!("read {addr:#x}: nothing answers"))
}

fn wr(m: &Machine, addr: u64, value: u64) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U32, value, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("write {addr:#x}: {e:?}"));
}

fn run_ms(m: &mut Machine, ms: u64) {
    m.run_for(GlobalTime::from_nanos(ms * 1_000_000))
        .expect("it runs");
}

/// Run for `ms` emulated milliseconds and return what reached the console.
fn run(m: &mut Machine, port: &CharPort, ms: u64) -> String {
    run_ms(m, ms);
    String::from_utf8_lossy(&port.drain()).into_owned()
}

#[test]
fn the_board_realizes_with_the_memory_map_the_header_gives_it() {
    assert!(
        catalog::machines().iter().any(|e| e.name == BOARD),
        "`rsemu machines` lists it"
    );
    let (m, _console) = boot(&IDLE);
    // Flash at FLASH_BASE and, through SYSCFG's boot alias, at zero.
    assert_eq!(rd(&m, 0x0800_0000), u64::from(STACK));
    assert_eq!(rd(&m, 0x0000_0000), u64::from(STACK), "the alias at zero");
    assert_eq!(rd(&m, 0x0000_0004), 0x0800_0009);
    assert!(try_rd(&m, 0x080F_FFFC).is_some(), "FLASH_END is 0x080FFFFF");
    assert!(try_rd(&m, 0x0810_0000).is_none());
    // SRAM1 is 96 KiB at SRAM1_BASE and SRAM2 32 KiB at SRAM2_BASE.
    wr(&m, 0x2001_7FFC, 0x1234_5678);
    assert_eq!(rd(&m, 0x2001_7FFC), 0x1234_5678);
    assert!(try_rd(&m, 0x2001_8000).is_none(), "SRAM1 ends at 96 KiB");
    wr(&m, 0x1000_7FFC, 0x9abc_def0);
    assert_eq!(rd(&m, 0x1000_7FFC), 0x9abc_def0);
    assert!(try_rd(&m, 0x1000_8000).is_none(), "SRAM2 ends at 32 KiB");

    // The factory signature, where the HAL and LL look.
    let half = |addr| {
        m.space("mem")
            .unwrap()
            .read(addr, Width::U16, MemAttrs::DEFAULT)
            .unwrap()
    };
    assert_eq!(half(0x1FFF_75E0), 1024, "FLASHSIZE_BASE, in KiB");
    assert_eq!(rd(&m, 0x1FFF_7500) & 0x1f, 0, "PACKAGE_BASE: LQFP64");
    let uid: Vec<u64> = (0..3).map(|k| rd(&m, 0x1FFF_7590 + 4 * k)).collect();
    assert_ne!(uid, vec![0, 0, 0], "UID_BASE: drawn from the seed");

    // The OTP area reads blank (RM0351 Table 8: 0x1FFF 7000 - 0x1FFF 73FF).
    assert_eq!(rd(&m, 0x1FFF_7000), 0xFFFF_FFFF);
    assert_eq!(rd(&m, 0x1FFF_73FC), 0xFFFF_FFFF, "its last word");
    assert!(try_rd(&m, 0x1FFF_7400).is_none());

    // RCC out of reset: MSI on and ready at range 6, and SYSCLK on it; the
    // flash interface clocked (§6.4.16: "Reset value: 0x0000 0100").
    assert_eq!(rd(&m, RCC_CR) & 0xff, 0x63, "MSION | MSIRDY, MSIRANGE 6");
    assert_eq!(rd(&m, RCC_CFGR) & 0xc, 0, "SWS = MSI");
    assert_eq!(rd(&m, RCC + 0x48), 0x100, "AHB1ENR: FLASHEN");
    // EXTI's masks reset with the direct lines enabled (§14.5.1, §14.5.7).
    assert_eq!(rd(&m, 0x4001_0400), 0xFF82_0000, "EXTI_IMR1");
    assert_eq!(rd(&m, 0x4001_0420), 0x87, "EXTI_IMR2");
    // DBGMCU is at 0xE0042000 with the L4's five words.
    assert_eq!(rd(&m, 0xE004_2000) & 0xfff, 0x415);
    assert!(try_rd(&m, 0xE004_2010).is_some(), "APB2FZ");
    assert!(try_rd(&m, 0xE004_2014).is_none());

    // ADC1-3 are placed, their common block at +0x300 (`ADC123_COMMON_BASE`).
    assert!(try_rd(&m, 0x5004_0000).is_some(), "ADC1");
    assert!(try_rd(&m, 0x5004_0308).is_some(), "ADC_CCR");

    // What has no class is not mapped, so firmware that needs it finds out:
    // CAN1, LPTIM1, QUADSPI and the firewall.
    for (addr, what) in [
        (0x4000_6400u64, "CAN1"),
        (0x4000_7C00, "LPTIM1"),
        (0xA000_1000, "QUADSPI"),
        (0x4001_1C00, "FIREWALL"),
    ] {
        assert!(try_rd(&m, addr).is_none(), "{what} at {addr:#x}");
    }
}

/// Enables USART2's clock, then prints through it:
///
/// ```text
/// 08: 4c0b       ldr   r4, =0x40021000   @ RCC
/// 0a: 2101       movs  r1, #1
/// 0c: 0449       lsls  r1, r1, #17       @ APB1ENR1.USART2EN
/// 0e: 65a1       str   r1, [r4, #0x58]
/// 10: 4d0a       ldr   r5, =0x40004400   @ USART2
/// 12: 2109       movs  r1, #9            @ CR1: UE | TE
/// 14: 6029       str   r1, [r5, #0]
/// 16: a206       adr   r2, msg
/// 18: 7813  next: ldrb r3, [r2]
/// 1a: 2b00       cmp   r3, #0
/// 1c: d006       beq   done
/// 1e: 69ee  wait: ldr  r6, [r5, #0x1c]   @ ISR
/// 20: 2780       movs  r7, #0x80         @ TXE
/// 22: 423e       tst   r6, r7
/// 24: d0fb       beq   wait
/// 26: 62ab       str   r3, [r5, #0x28]   @ TDR
/// 28: 3201       adds  r2, #1
/// 2a: e7f5       b     next
/// 2c: e7fe  done: b    done
/// 30: "L4!\n\0"  msg, then the literal pool at 0x38
/// ```
const PRINT: [u8; 64] = [
    0x00, 0x80, 0x01, 0x20, 0x09, 0x00, 0x00, 0x08, // SP, PC
    0x0b, 0x4c, 0x01, 0x21, 0x49, 0x04, 0xa1, 0x65, //
    0x0a, 0x4d, 0x09, 0x21, 0x29, 0x60, 0x06, 0xa2, //
    0x13, 0x78, 0x00, 0x2b, 0x06, 0xd0, 0xee, 0x69, //
    0x80, 0x27, 0x3e, 0x42, 0xfb, 0xd0, 0xab, 0x62, //
    0x01, 0x32, 0xf5, 0xe7, 0xfe, 0xe7, 0x00, 0xbf, //
    0x4c, 0x34, 0x21, 0x0a, 0x00, 0x00, 0x00, 0xbf, //
    0x00, 0x10, 0x02, 0x40, 0x00, 0x44, 0x00, 0x40, //
];

/// Where `str r1, [r4, #0x58]` — the clock enable — sits in [`PRINT`].
const PRINT_CLOCK_ENABLE: usize = 0x0e;

#[test]
fn firmware_boots_from_flash_and_prints_on_usart2_once_it_has_its_clock() {
    let (mut m, port) = boot(&PRINT);
    assert_eq!(rd(&m, RCC_APB1ENR1) & 1 << 17, 0, "USART2EN is clear");
    // The USART moves at most one character per scheduler round, as on the
    // other STM32 boards, so four characters want a few rounds.
    assert_eq!(run(&mut m, &port, 20), "L4!\n");
    assert_ne!(rd(&m, RCC_APB1ENR1) & 1 << 17, 0, "the firmware set it");
    // CR1 reads back UE | TE through the gate the firmware opened.
    assert_eq!(rd(&m, 0x4000_4400) & 0x9, 0x9);
}

#[test]
fn a_usart_whose_clock_was_never_enabled_says_nothing() {
    let mut image = PRINT;
    // A NOP where the RCC write was.
    image[PRINT_CLOCK_ENABLE..PRINT_CLOCK_ENABLE + 2].copy_from_slice(&[0x00, 0xbf]);
    let (mut m, port) = boot(&image);
    assert_eq!(
        run(&mut m, &port, 20),
        "",
        "USART2 is gated off by RCC out of reset"
    );
    assert_eq!(rd(&m, 0x4000_4400), 0, "and CR1 kept nothing");
}

#[test]
fn a_gpio_port_is_deaf_until_rcc_clocks_it_and_then_a_write_moves_the_pin() {
    const MODER: u64 = GPIOA;
    const IDR: u64 = GPIOA + 0x10;
    const ODR: u64 = GPIOA + 0x14;
    const BSRR: u64 = GPIOA + 0x18;
    const BRR: u64 = GPIOA + 0x28;
    const ASCR: u64 = GPIOA + 0x2C;
    let (m, _console) = boot(&IDLE);
    // Gated: the block answers with nothing and keeps nothing.
    assert_eq!(rd(&m, MODER), 0, "GPIOAEN is clear out of reset");
    wr(&m, BSRR, 1 << 5);
    assert_eq!(rd(&m, ODR), 0);
    wr(&m, RCC_AHB2ENR, rd(&m, RCC_AHB2ENR) | 1);
    assert_eq!(rd(&m, ODR), 0, "the gated write was dropped, not queued");
    // RM0351 §8.5.1, §8.5.3 and §8.5.4, port A: the debug pins, the rest
    // analog.
    assert_eq!(rd(&m, MODER), 0xabff_ffff, "GPIOA_MODER");
    assert_eq!(rd(&m, GPIOA + 0x08), 0x0c00_0000, "GPIOA_OSPEEDR");
    assert_eq!(rd(&m, GPIOA + 0x0C), 0x6400_0000, "GPIOA_PUPDR");

    // PA5 as an output, set through BSRR and cleared through BRR.
    wr(&m, MODER, 0xabff_f7ff);
    wr(&m, BSRR, 1 << 5);
    assert_eq!(rd(&m, ODR), 1 << 5);
    assert_ne!(rd(&m, IDR) & 1 << 5, 0, "the pin itself is high");
    wr(&m, BRR, 1 << 5);
    assert_eq!(rd(&m, ODR), 0);
    assert_eq!(rd(&m, IDR) & 1 << 5, 0, "and low again");
    // ASCR is there, which is what HAL_GPIO_Init writes for an analog pin.
    wr(&m, ASCR, 1 << 4);
    assert_eq!(rd(&m, ASCR), 1 << 4);

    // AHB2RSTR.GPIOARST puts the port back.
    wr(&m, RCC + 0x2C, 1);
    wr(&m, RCC + 0x2C, 0);
    assert_eq!(rd(&m, MODER), 0xabff_ffff);
    assert_eq!(rd(&m, ASCR), 0);

    // The other ports' reset values (§8.5.1): B has its two debug pins, C to
    // G are all analog, and H is "0x0000 000F", the two pins it has.
    wr(&m, RCC_AHB2ENR, 0xff);
    let moder = |n: u64| rd(&m, GPIOA + 0x400 * n);
    assert_eq!(moder(1), 0xffff_febf, "GPIOB_MODER");
    assert_eq!(rd(&m, GPIOA + 0x400 + 0x0C), 0x0000_0100, "GPIOB_PUPDR");
    for n in 2..7 {
        assert_eq!(moder(n), 0xffff_ffff, "port {n}");
    }
    assert_eq!(moder(7), 0x0000_000f, "GPIOH_MODER");
}

/// Where the reset handler of [`irq_image`] starts.
const IRQ_ENTRY: usize = 0xb4;

/// Counts SysTicks and TIM2 updates, toggling PA5 on each of the latter. The
/// vector table is built by [`irq_image`]; this is the code from 0xb4:
///
/// ```text
/// b4: 4c0d       ldr   r4, =0x40021000   @ RCC
/// b6: 2001       movs  r0, #1
/// b8: 64e0       str   r0, [r4, #0x4c]   @ AHB2ENR  = GPIOAEN
/// ba: 65a0       str   r0, [r4, #0x58]   @ APB1ENR1 = TIM2EN
/// bc: f04f 4590  mov.w r5, #0x48000000   @ GPIOA
/// c0: 490b       ldr   r1, =0xabfff7ff   @ MODER: PA5 output, the rest as at reset
/// c2: 6029       str   r1, [r5, #0]
/// c4: 2120       movs  r1, #0x20
/// c6: 61a9       str   r1, [r5, #0x18]   @ BSRR: set PA5
/// c8: 0786       lsls  r6, r0, #30       @ TIM2, 0x40000000
/// ca: f240 31e7  movw  r1, #999
/// ce: 62f1       str   r1, [r6, #0x2c]   @ ARR: an update every 1000 counts
/// d0: 60f0       str   r0, [r6, #0x0c]   @ DIER = UIE
/// d2: 6030       str   r0, [r6, #0]      @ CR1  = CEN
/// d4: 4907       ldr   r1, =0xe000e100   @ NVIC_ISER0
/// d6: 0702       lsls  r2, r0, #28
/// d8: 600a       str   r2, [r1, #0]      @ enable interrupt 28
/// da: 4907       ldr   r1, =0xe000e010   @ SysTick
/// dc: f640 729f  movw  r2, #3999
/// e0: 604a       str   r2, [r1, #4]      @ LOAD: every 4000 core clocks
/// e2: 2207       movs  r2, #7
/// e4: 600a       str   r2, [r1, #0]      @ CTRL = CLKSOURCE | TICKINT | ENABLE
/// e6: bf30  idle: wfi
/// e8: e7fd       b     idle
/// ec: literal pool
///
/// 100: 480b  systick: ldr r0, =0x20000100
/// 102: 6801       ldr   r1, [r0, #0]
/// 104: 3101       adds  r1, #1
/// 106: 6001       str   r1, [r0, #0]     @ SRAM1 + 0x100: SysTick count
/// 108: 4770       bx    lr
///
/// 110: 2001  tim2: movs r0, #1
/// 112: 0780       lsls  r0, r0, #30      @ TIM2
/// 114: 2100       movs  r1, #0
/// 116: 6101       str   r1, [r0, #0x10]  @ SR = 0: clear UIF
/// 118: 4805       ldr   r0, =0x20000100
/// 11a: 6841       ldr   r1, [r0, #4]
/// 11c: 3101       adds  r1, #1
/// 11e: 6041       str   r1, [r0, #4]     @ SRAM1 + 0x104: TIM2 update count
/// 120: f04f 4090  mov.w r0, #0x48000000
/// 124: 6941       ldr   r1, [r0, #0x14]
/// 126: 2220       movs  r2, #0x20
/// 128: 4051       eors  r1, r2
/// 12a: 6141       str   r1, [r0, #0x14]  @ ODR: toggle PA5
/// 12c: 4770       bx    lr
/// 130: literal pool
/// ```
const IRQ_CODE: [u8; 0x80] = [
    0x0d, 0x4c, 0x01, 0x20, 0xe0, 0x64, 0xa0, 0x65, 0x4f, 0xf0, 0x90, 0x45, //
    0x0b, 0x49, 0x29, 0x60, 0x20, 0x21, 0xa9, 0x61, 0x86, 0x07, 0x40, 0xf2, //
    0xe7, 0x31, 0xf1, 0x62, 0xf0, 0x60, 0x30, 0x60, 0x07, 0x49, 0x02, 0x07, //
    0x0a, 0x60, 0x07, 0x49, 0x40, 0xf6, 0x9f, 0x72, 0x4a, 0x60, 0x07, 0x22, //
    0x0a, 0x60, 0x30, 0xbf, 0xfd, 0xe7, 0x00, 0xbf, 0x00, 0x10, 0x02, 0x40, //
    0xff, 0xf7, 0xff, 0xab, 0x00, 0xe1, 0x00, 0xe0, 0x10, 0xe0, 0x00, 0xe0, //
    0x00, 0x00, 0x00, 0x00, 0x0b, 0x48, 0x01, 0x68, 0x01, 0x31, 0x01, 0x60, //
    0x70, 0x47, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x20, 0x80, 0x07, //
    0x00, 0x21, 0x01, 0x61, 0x05, 0x48, 0x41, 0x68, 0x01, 0x31, 0x41, 0x60, //
    0x4f, 0xf0, 0x90, 0x40, 0x41, 0x69, 0x20, 0x22, 0x51, 0x40, 0x41, 0x61, //
    0x70, 0x47, 0x00, 0xbf, 0x00, 0x01, 0x00, 0x20, //
];

/// [`IRQ_CODE`] under its vector table: SP, reset, SysTick at exception 15
/// and TIM2 at exception 16 + `TIM2_IRQn` (28).
fn irq_image() -> Vec<u8> {
    let mut image = vec![0u8; IRQ_ENTRY];
    let mut vector = |n: usize, value: u32| {
        image[4 * n..4 * n + 4].copy_from_slice(&value.to_le_bytes());
    };
    vector(0, STACK);
    vector(1, 0x0800_00b5);
    vector(15, 0x0800_0101);
    vector(16 + 28, 0x0800_0111);
    image.extend_from_slice(&IRQ_CODE);
    image
}

#[test]
fn systick_and_tim2_interrupt_the_core_and_their_handlers_run() {
    const SYSTICKS: u64 = 0x2000_0100;
    const TIM2_UPDATES: u64 = 0x2000_0104;
    let (mut m, _console) = boot(&irq_image());
    assert_eq!((rd(&m, SYSTICKS), rd(&m, TIM2_UPDATES)), (0, 0));
    run_ms(&mut m, 10);
    // The core and TIM2 both run at the reset 4 MHz: a SysTick every 4000
    // clocks is one a millisecond, and an update every 1000 counts is four.
    // Counted from reset, so the last of each is the one still on its way.
    let ticks = rd(&m, SYSTICKS);
    let updates = rd(&m, TIM2_UPDATES);
    assert!((9..=11).contains(&ticks), "{ticks} SysTicks in 10 ms");
    assert!(
        (39..=41).contains(&updates),
        "{updates} TIM2 updates in 10 ms"
    );
    // The handler really ran each time: it toggles PA5, which reset left
    // set. (And it cleared UIF, or the count would not be one per update.)
    let total = rd(&m, TIM2_UPDATES);
    let pa5 = rd(&m, GPIOA + 0x14) >> 5 & 1;
    assert_eq!(pa5, (total + 1) & 1, "PA5 after {total} toggles");
}

/// Firmware that resets itself once: unless `RCC_CSR.SFTRSTF` says it
/// already has, it sets `RCC_AHB2ENR.GPIOAEN` and writes `AIRCR.SYSRESETREQ`.
///
/// ```text
/// 08: 4805       ldr  r0, =0x40021094   @ RCC_CSR
/// 0a: 6801       ldr  r1, [r0]
/// 0c: 00c9       lsls r1, r1, #3        @ SFTRSTF (28) into N
/// 0e: d405       bmi  done
/// 10: 4804       ldr  r0, =0x4002104c   @ RCC_AHB2ENR
/// 12: 2101       movs r1, #1
/// 14: 6001       str  r1, [r0]          @ GPIOAEN: something the reset must undo
/// 16: 4804       ldr  r0, =0xe000ed0c   @ AIRCR
/// 18: 4904       ldr  r1, =0x05fa0004   @ VECTKEY | SYSRESETREQ
/// 1a: 6001       str  r1, [r0]
/// 1c: e7fe  done: b   .
/// ```
const RESET_ONCE: [u8; 48] = [
    0x00, 0x80, 0x01, 0x20, 0x09, 0x00, 0x00, 0x08, // SP, PC
    0x05, 0x48, 0x01, 0x68, 0xc9, 0x00, 0x05, 0xd4, //
    0x04, 0x48, 0x01, 0x21, 0x01, 0x60, 0x04, 0x48, //
    0x04, 0x49, 0x01, 0x60, 0xfe, 0xe7, 0x00, 0xbf, //
    0x94, 0x10, 0x02, 0x40, 0x4c, 0x10, 0x02, 0x40, //
    0x0c, 0xed, 0x00, 0xe0, 0x04, 0x00, 0xfa, 0x05, //
];

/// `NVIC_SystemReset()` on the board: the core's `sysresetreq` reaches
/// `rcc.sftrst`, the RCC latches the cause and resets the chip. Firmware
/// comes back up reading `SFTRSTF | PINRSTF` — `st.rcc` documents why the
/// pin flag comes with every cause — on top of the power-on `BORRSTF`, and
/// finds the peripherals reset with it: the enable bit it had set reads clear.
/// TIM2 keeps its programmed rate from the instruction that enables it, not
/// from the first scheduler round that happens to end after it.
///
/// The firmware sets `CR1.CEN` a few microseconds after reset, inside the
/// first one-millisecond round, and that round's end was fixed while TIM2
/// still had no event. The timer was then first caught up when the round
/// ended, so every period that had elapsed arrived as a single update
/// interrupt, and the three it swallowed were never made up: counted from
/// reset this read 0, 4, 8, 12 where the hardware gives 3, 7, 11, 15 — an
/// update every 250 µs, the fourth of each millisecond landing just after
/// the millisecond is over.
///
/// Run to absolute instants rather than a millisecond at a time. A span of
/// `run_for` is rounded to the timeline's unit before it is added, so eight
/// of them stop a few units short of the eighth millisecond's grid point and
/// decline the round that ends on it; the count would then be the one a
/// quarter of a millisecond earlier.
#[test]
fn tim2_updates_arrive_at_the_programmed_rate_from_reset() {
    const TIM2_UPDATES: u64 = 0x2000_0104;
    let (mut m, _console) = boot(&irq_image());
    for ms in 1..=8u64 {
        m.run_until(GlobalTime::from_nanos(ms * 1_000_000))
            .expect("it runs");
        assert_eq!(
            rd(&m, TIM2_UPDATES),
            4 * ms - 1,
            "TIM2 updates after {ms} ms"
        );
    }
}

/// TIM2 counts its first period from the instruction that sets `CEN`, not
/// from where the scheduler round that instruction ran in began.
///
/// A register write lands at the tick the device was last caught up to. With
/// a second runnable on the processor's crystal — and `st.dma` is one, on
/// every STM32 board — no device is caught up inside a round, so the write
/// landed at the round's start and the timer's first update came 1 000 clocks
/// after *that*: about forty core clocks early here, and up to a whole round
/// early for a timer enabled late in one. With no DMA channel enabled the
/// controllers are idle and do not count (`Runnable::idle`), the processor
/// has the crystal to itself, and the write lands on the cycle it is made on.
///
/// Measured against a second machine stepped one core clock at a time, which
/// is how the cycle of the enabling `str` is found without trusting the
/// arithmetic under test.
#[test]
fn tim2_counts_its_first_period_from_the_instruction_that_enables_it() {
    const CR1: u64 = TIM2;
    const SR: u64 = TIM2 + 0x10;
    let peek = |m: &Machine, addr: u64| {
        m.space("mem")
            .expect("the memory space")
            .read(addr, Width::U32, MemAttrs::DEBUG)
            .expect("TIM2 answers")
    };
    let core_clocks = |m: &Machine| {
        let cpu = m
            .device("cpu")
            .and_then(|d| d.domain())
            .expect("the core has a clock domain");
        m.clocks().ticks(cpu).expect("a tick count")
    };

    // The reset MSI is 4 MHz, so a core clock is 250 ns.
    let (mut fine, _console) = boot(&irq_image());
    let mut enabled_at = None;
    for clock in 1..=400u64 {
        fine.step_until(GlobalTime::from_nanos(clock * 250))
            .expect("it steps");
        if peek(&fine, CR1) & 1 != 0 {
            enabled_at = Some(core_clocks(&fine));
            break;
        }
    }
    let enabled_at = enabled_at.expect("the firmware sets CEN within 100 µs");
    assert!(enabled_at > 20, "well inside the first round: {enabled_at}");

    // One whole round, which ends on TIM2's first update.
    let (mut m, _console) = boot(&irq_image());
    m.run_quantum().expect("a round");
    assert_ne!(peek(&m, SR) & 1, 0, "UIF: the round ended on the update");
    let period = core_clocks(&m) - enabled_at;
    // ARR is 999 and TIM2's kernel clock is the core's: 1 000 core clocks.
    // The slack is the `str` itself — the stepped machine sees `CEN` from the
    // clock the instruction began on, and the access is its second.
    assert!(
        (1_000..=1_003).contains(&period),
        "the first update came {period} core clocks after CEN was set at {enabled_at}"
    );
}

/// Firmware that starts a memory-to-memory DMA transfer by itself, a few
/// instructions after reset — in the middle of the first scheduler round:
///
/// ```text
/// 08: 4c06       ldr  r4, =0x40021000   @ RCC
/// 0a: 2001       movs r0, #1
/// 0c: 64a0       str  r0, [r4, #0x48]   @ AHB1ENR = DMA1EN
/// 0e: 4d06       ldr  r5, =0x40020000   @ DMA1
/// 10: 4906       ldr  r1, =0x20000200
/// 12: 6129       str  r1, [r5, #0x10]   @ CPAR1: the source, in SRAM1
/// 14: 4906       ldr  r1, =0x10000200
/// 16: 6169       str  r1, [r5, #0x14]   @ CMAR1: the destination, in SRAM2
/// 18: 2104       movs r1, #4
/// 1a: 60e9       str  r1, [r5, #0x0c]   @ CNDTR1: four words
/// 1c: 4905       ldr  r1, =0x00004ac1   @ MEM2MEM, 32-bit both sides, MINC, PINC, EN
/// 1e: 60a9       str  r1, [r5, #0x08]   @ CCR1
/// 20: e7fe       b    .
/// 22: bf00       nop
/// 24: literal pool
/// ```
const DMA_START: [u8; 0x38] = [
    0x00, 0x80, 0x01, 0x20, 0x09, 0x00, 0x00, 0x08, //
    0x06, 0x4c, 0x01, 0x20, 0xa0, 0x64, 0x06, 0x4d, 0x06, 0x49, 0x29, 0x61, //
    0x06, 0x49, 0x69, 0x61, 0x04, 0x21, 0xe9, 0x60, 0x05, 0x49, 0xa9, 0x60, //
    0xfe, 0xe7, 0x00, 0xbf, //
    0x00, 0x10, 0x02, 0x40, 0x00, 0x00, 0x02, 0x40, 0x00, 0x02, 0x00, 0x20, //
    0x00, 0x02, 0x00, 0x10, 0xc1, 0x4a, 0x00, 0x00, //
];

/// A DMA channel the firmware enables in the middle of a round still copies
/// what it was told to.
///
/// The controller was idle when the round began, so it sits that round out
/// (`Runnable::idle`): the scheduler asked it once, before the processor ran,
/// and does not ask again when the processor sets `EN`. The transfer starts
/// with the next round and runs to its end.
#[test]
fn a_dma_transfer_the_firmware_starts_mid_round_still_completes() {
    const DMA1: u64 = 0x4002_0000;
    const ISR: u64 = DMA1;
    const CCR1: u64 = DMA1 + 0x08;
    const CNDTR1: u64 = DMA1 + 0x0C;
    const SRC: u64 = 0x2000_0200;
    const DST: u64 = 0x1000_0200;
    let (mut m, _console) = boot(&DMA_START);
    for k in 0..4 {
        wr(&m, SRC + 4 * k, 0xc0de_0000 + k);
    }
    run_ms(&mut m, 3);
    assert_eq!(rd(&m, CCR1) & 0x4ac0, 0x4ac0, "the firmware configured it");
    for k in 0..4 {
        assert_eq!(rd(&m, DST + 4 * k), 0xc0de_0000 + k, "word {k}");
    }
    assert_eq!(rd(&m, CNDTR1), 0);
    assert_ne!(rd(&m, ISR) & 1 << 1, 0, "TCIF1");
}

/// A run cut inside the round TIM2 is enabled in reaches the state of the
/// same run taken whole.
///
/// The first call stops 300 µs in, which is inside the first round and so
/// declines it: virtual time is at 300 µs and nothing has executed. The
/// round then runs and ends on TIM2's first update, 250 µs in — before the
/// instant virtual time already stands at. The updates between there and
/// 300 µs' worth of later calls have to end rounds of their own exactly as
/// they do when nobody stopped in between (`Scheduler::reached`).
#[test]
fn a_run_cut_inside_the_round_tim2_starts_in_is_the_run_taken_whole() {
    let us = |n: u64| GlobalTime::from_nanos(n * 1_000);
    let (mut whole, _console) = boot(&irq_image());
    whole.run_until(us(3_100)).expect("it runs");

    let (mut cut, _console) = boot(&irq_image());
    for at in [300, 450, 1_050, 2_600, 3_100] {
        cut.run_until(us(at)).expect("it runs");
    }
    assert_eq!(cut.now(), whole.now());
    assert_eq!(cut.scheduler().reached(), whole.scheduler().reached());
    assert_eq!(
        cut.state_hash().expect("a hash"),
        whole.state_hash().expect("a hash")
    );
}

/// A snapshot taken while the machine stands behind virtual time restores to
/// a machine that goes on exactly as the saved one does.
#[test]
fn a_snapshot_taken_behind_virtual_time_round_trips_on_the_board() {
    let us = |n: u64| GlobalTime::from_nanos(n * 1_000);
    let (mut m, _console) = boot(&irq_image());
    // Declined at 300 µs, and then one round by hand: it ends on TIM2's
    // first update, behind where virtual time stands.
    m.run_for(us(300)).expect("it runs");
    m.run_quantum().expect("a round");
    assert_eq!(m.now(), us(300));
    assert!(
        m.scheduler().reached() < m.now(),
        "the round ended early, behind virtual time"
    );
    let saved = m.save().expect("a snapshot");

    let (mut restored, _console) = boot(&irq_image());
    restored.load(&saved).expect("it loads");
    assert_eq!(restored.scheduler().reached(), m.scheduler().reached());
    assert_eq!(restored.save().expect("a snapshot"), saved);

    m.run_for(us(2_000)).expect("it runs");
    restored.run_for(us(2_000)).expect("it runs");
    assert_eq!(
        restored.state_hash().expect("a hash"),
        m.state_hash().expect("a hash")
    );
}

#[test]
fn a_software_reset_resets_the_chip_and_says_why_in_rcc_csr() {
    let (mut m, _console) = boot(&RESET_ONCE);
    assert_eq!(rd(&m, RCC_CSR) >> 24, 0x0c, "BORRSTF | PINRSTF");
    assert_eq!(rd(&m, RCC_AHB2ENR) & 1, 0);
    run_ms(&mut m, 5);
    assert_eq!(rd(&m, RCC_CSR) >> 24, 0x1c, "SFTRSTF joins them, once");
    assert_eq!(rd(&m, RCC_AHB2ENR) & 1, 0, "the RCC was reset too");
    // RMVF (bit 23) clears the flags, as firmware does once it has read them.
    wr(&m, RCC_CSR, rd(&m, RCC_CSR) | 1 << 23);
    assert_eq!(rd(&m, RCC_CSR) >> 24, 0);
}

#[test]
fn the_independent_watchdog_resets_the_chip_and_rcc_csr_says_so() {
    const IWDG: u64 = 0x4000_3000;
    let (mut m, _console) = boot(&IDLE);
    wr(&m, RCC_CSR, rd(&m, RCC_CSR) | 1 << 23);
    wr(&m, RCC_AHB2ENR, 1);
    // Start it (0xCCCC), unlock (0x5555), and reload from 10: at the reset
    // prescaler of /4 on the 32 kHz LSI that is 1.25 ms.
    wr(&m, IWDG, 0xCCCC);
    wr(&m, IWDG, 0x5555);
    wr(&m, IWDG + 0x08, 10);
    wr(&m, IWDG, 0xAAAA);
    run_ms(&mut m, 1);
    assert_eq!(rd(&m, RCC_CSR) >> 24, 0, "not yet");
    run_ms(&mut m, 5);
    // IWDGRSTF is bit 29; PINRSTF (26) comes with it.
    assert_eq!(rd(&m, RCC_CSR) >> 24, 0x24, "IWDGRSTF | PINRSTF");
    assert_eq!(rd(&m, RCC_AHB2ENR) & 1, 0, "and the chip was reset");
}

/// What `SystemClock_Config` does for 80 MHz from HSI16, in the order ST's
/// HAL does it: HSI on and ready, the PLL programmed and locked, the flash
/// latency raised, then the switch. TIM2 is the witness that the tree moved.
#[test]
fn the_clock_tree_follows_the_pll_from_the_msi_to_80_mhz() {
    const FLASH_ACR: u64 = 0x4002_2000;
    const CNT: u64 = TIM2 + 0x24;
    let (mut m, _console) = boot(&IDLE);
    wr(&m, RCC_APB1ENR1, rd(&m, RCC_APB1ENR1) | 1);
    wr(&m, TIM2 + 0x2C, 0xffff_ffff); // ARR: TIM2 is the 32-bit one
    wr(&m, TIM2, 1); // CEN
    let before = rd(&m, CNT);
    run_ms(&mut m, 2);
    let at_msi = rd(&m, CNT) - before;
    assert!(
        (7_900..=8_100).contains(&at_msi),
        "2 ms at 4 MHz is 8000 counts, not {at_msi}"
    );

    // HSION (8), then HSIRDY (10).
    wr(&m, RCC_CR, rd(&m, RCC_CR) | 1 << 8);
    run_ms(&mut m, 1);
    assert_ne!(rd(&m, RCC_CR) & 1 << 10, 0, "HSIRDY");
    // PLLSRC = HSI16 (2), PLLM = /1, PLLN = 10, PLLR = /2, PLLREN (24).
    wr(&m, RCC_PLLCFGR, 2 | 10 << 8 | 1 << 24);
    wr(&m, RCC_CR, rd(&m, RCC_CR) | 1 << 24);
    run_ms(&mut m, 1);
    assert_ne!(rd(&m, RCC_CR) & 1 << 25, 0, "PLLRDY");
    // Four wait states, read back as the HAL reads it back.
    wr(&m, FLASH_ACR, rd(&m, FLASH_ACR) & !7 | 4);
    assert_eq!(rd(&m, FLASH_ACR) & 7, 4, "FLASH_ACR.LATENCY");
    // SW = PLL (3); SWS (3:2) follows.
    wr(&m, RCC_CFGR, rd(&m, RCC_CFGR) & !3 | 3);
    run_ms(&mut m, 1);
    assert_eq!(rd(&m, RCC_CFGR) >> 2 & 3, 3, "SWS = PLL");

    let before = rd(&m, CNT);
    run_ms(&mut m, 2);
    let at_pll = rd(&m, CNT) - before;
    assert!(
        (158_000..=162_000).contains(&at_pll),
        "2 ms at 80 MHz is 160000 counts, not {at_pll}"
    );
}

/// The seam the board has three objects for: a port drives a pin, SYSCFG's
/// `EXTICR` chooses which port's pin 13 is EXTI line 13, and only then does an
/// edge there reach `PR1`. PC13 in output mode lets the port drive its own
/// pin, which is the only source of an edge on a board with nothing attached.
#[test]
fn a_pin_edge_crosses_the_syscfg_mux_into_exti() {
    const SYSCFG_EXTICR4: u64 = 0x4001_0014;
    const EXTI: u64 = 0x4001_0400;
    const IMR1: u64 = EXTI;
    const RTSR1: u64 = EXTI + 0x08;
    const PR1: u64 = EXTI + 0x14;
    const BSRR: u64 = GPIOC + 0x18;
    let (m, _console) = boot(&IDLE);
    // Without SYSCFGEN the mux register keeps nothing.
    wr(&m, SYSCFG_EXTICR4, 2 << 4);
    assert_eq!(rd(&m, SYSCFG_EXTICR4), 0, "SYSCFG is gated");
    // GPIOCEN, SYSCFGEN; PC13 an output; line 13 rising edge, unmasked.
    wr(&m, RCC_AHB2ENR, rd(&m, RCC_AHB2ENR) | 1 << 2);
    wr(&m, RCC_APB2ENR, rd(&m, RCC_APB2ENR) | 1);
    wr(&m, GPIOC, rd(&m, GPIOC) & !(3 << 26) | 1 << 26);
    wr(&m, RTSR1, 1 << 13);
    wr(&m, IMR1, rd(&m, IMR1) | 1 << 13);

    // EXTICR4 comes out of reset naming port A, and PA13 is not moving.
    wr(&m, BSRR, 1 << 13);
    assert_eq!(rd(&m, PR1) & 1 << 13, 0, "EXTICR4 still names port A");
    wr(&m, BSRR, 1 << 29);
    // Line 13 from port C (2), then the edge.
    wr(&m, SYSCFG_EXTICR4, 2 << 4);
    assert_eq!(rd(&m, PR1) & 1 << 13, 0, "PC13 is low: no edge yet");
    wr(&m, BSRR, 1 << 13);
    assert_ne!(rd(&m, PR1) & 1 << 13, 0, "EXTI latched line 13");
    // Write one to clear.
    wr(&m, PR1, 1 << 13);
    assert_eq!(rd(&m, PR1) & 1 << 13, 0);
    // The second bank answers: an L476 has forty lines.
    assert!(try_rd(&m, EXTI + 0x34).is_some(), "PR2");
}

/// The DMA controllers are placed and gated, and with no request line wired
/// to them what they can do is what `MEM2MEM` does: copy.
#[test]
fn dma1_copies_memory_to_memory_once_it_has_its_clock() {
    const AHB1ENR: u64 = RCC + 0x48;
    const DMA1: u64 = 0x4002_0000;
    const ISR: u64 = DMA1;
    const CCR1: u64 = DMA1 + 0x08;
    const CNDTR1: u64 = DMA1 + 0x0C;
    const CPAR1: u64 = DMA1 + 0x10;
    const CMAR1: u64 = DMA1 + 0x14;
    const SRC: u64 = 0x2000_0200;
    const DST: u64 = 0x1000_0200; // SRAM2
    let (mut m, _console) = boot(&IDLE);
    for k in 0..4 {
        wr(&m, SRC + 4 * k, 0xc0de_0000 + k);
    }
    wr(&m, CNDTR1, 4);
    assert_eq!(rd(&m, CNDTR1), 0, "DMA1 is gated");
    wr(&m, AHB1ENR, rd(&m, AHB1ENR) | 1);
    wr(&m, CPAR1, SRC);
    wr(&m, CMAR1, DST);
    wr(&m, CNDTR1, 4);
    // MEM2MEM (14), 32-bit both sides (MSIZE 11:10, PSIZE 9:8), MINC (7),
    // PINC (6), read from "peripheral" (DIR = 0), EN.
    wr(&m, CCR1, 1 << 14 | 2 << 10 | 2 << 8 | 1 << 7 | 1 << 6 | 1);
    run_ms(&mut m, 2);
    for k in 0..4 {
        assert_eq!(rd(&m, DST + 4 * k), 0xc0de_0000 + k, "word {k}");
    }
    assert_eq!(rd(&m, CNDTR1), 0);
    assert_ne!(rd(&m, ISR) & 1 << 1, 0, "TCIF1");
}

/// The circular-buffer reception every Cube UART driver uses, on the console.
/// RM0351 Table 46 puts `USART2_RX` on DMA1 channel 6 under `CxS` = 0010, so
/// the ring fills only once `CSELR`'s sixth nibble says 2.
#[test]
fn usart2_receives_into_a_circular_dma_ring_once_cselr_selects_it() {
    const AHB1ENR: u64 = RCC + 0x48;
    const DMA1: u64 = 0x4002_0000;
    const CCR6: u64 = DMA1 + 0x08 + 0x14 * 5;
    const CNDTR6: u64 = CCR6 + 0x04;
    const CPAR6: u64 = CCR6 + 0x08;
    const CMAR6: u64 = CCR6 + 0x0C;
    const CSELR: u64 = DMA1 + 0xA8;
    const USART2: u64 = 0x4000_4400;
    const RING: u64 = 0x2000_1000;
    let (mut m, port) = boot(&IDLE);
    wr(&m, AHB1ENR, rd(&m, AHB1ENR) | 1);
    wr(&m, RCC_APB1ENR1, rd(&m, RCC_APB1ENR1) | 1 << 17);
    // Peripheral-to-memory, bytes, MINC, CIRC, 8 entries, from RDR.
    wr(&m, CPAR6, USART2 + 0x24);
    wr(&m, CMAR6, RING);
    wr(&m, CNDTR6, 8);
    wr(&m, CCR6, 1 << 7 | 1 << 5 | 1);
    // USART2: CR3.DMAR, then UE | RE | TE.
    wr(&m, USART2 + 0x08, 1 << 6);
    wr(&m, USART2, 1 | 1 << 2 | 1 << 3);

    // CSELR resets to zero, which on channel 6 is DFSDM1_FLT2: not us.
    port.feed(b"h");
    run_ms(&mut m, 20);
    assert_eq!(rd(&m, CNDTR6), 8, "channel 6 is listening to request 0");
    // C6S = 0010.
    wr(&m, CSELR, 2 << 20);
    port.feed(b"ello");
    run_ms(&mut m, 20);
    let ring: Vec<u8> = (0..5)
        .map(|i| {
            m.space("mem")
                .unwrap()
                .read(RING + i, Width::U8, MemAttrs::DEFAULT)
                .unwrap() as u8
        })
        .collect();
    assert_eq!(ring, b"hello");
    assert_eq!(rd(&m, CNDTR6), 3, "five of eight taken");
}

#[test]
fn the_serial_buses_and_the_card_host_are_placed_gated_and_take_an_init() {
    const I2C: [u64; 3] = [0x4000_5400, 0x4000_5800, 0x4000_5C00];
    const SPI1: u64 = 0x4001_3000;
    const SPI: [u64; 2] = [0x4000_3800, 0x4000_3C00];
    const SDMMC1: u64 = 0x4001_2800;
    const LPUART1: u64 = 0x4000_8000;
    let (m, _console) = boot(&IDLE);
    // Out of reset the clocks are off: the registers read zero and keep
    // nothing.
    wr(&m, I2C[0] + 0x10, 0x1090_9CEC);
    assert_eq!(rd(&m, I2C[0] + 0x10), 0, "I2C1 is gated");
    // I2C1–3 (21–23), SPI2/SPI3 (14, 15); SPI1 (12), SDMMC1 (10); LPUART1.
    wr(&m, RCC_APB1ENR1, rd(&m, RCC_APB1ENR1) | 7 << 21 | 3 << 14);
    wr(&m, RCC_APB2ENR, rd(&m, RCC_APB2ENR) | 1 << 12 | 1 << 10);
    wr(&m, RCC + 0x5C, 1);
    // HAL_I2C_Init: PE off, TIMINGR, CR2, then PE on.
    for i2c in I2C {
        wr(&m, i2c, rd(&m, i2c) & !1);
        wr(&m, i2c + 0x10, 0x1090_9CEC);
        wr(&m, i2c + 0x04, 1 << 25 | 1 << 15);
        wr(&m, i2c, rd(&m, i2c) | 1);
        assert_eq!(rd(&m, i2c + 0x10), 0x1090_9CEC, "TIMINGR at {i2c:#x}");
        assert_eq!(rd(&m, i2c) & 1, 1, "PE at {i2c:#x}");
    }
    // HAL_SPI_Init's CR1/CR2 for a master, 8-bit frames.
    for spi in [SPI1, SPI[0], SPI[1]] {
        wr(&m, spi + 0x04, 0x0700);
        wr(&m, spi, 1 << 2 | 1 << 9 | 1 << 8);
        assert_eq!(rd(&m, spi) & 0x304, 0x304, "CR1 at {spi:#x}");
    }
    // SDMMC1 powers up (POWER.PWRCTRL = 11) with no card in the slot.
    wr(&m, SDMMC1, 3);
    assert_eq!(rd(&m, SDMMC1) & 3, 3, "SDMMC_POWER");
    // LPUART1's BRR is twenty bits wide: 256 × 80 MHz / 115200 fits.
    wr(&m, LPUART1 + 0x0C, 177_778);
    assert_eq!(rd(&m, LPUART1 + 0x0C), 177_778);
}

// ---------------------------------------------------------------------------
// USB OTG FS (RM0351 Rev 11 §47)
// ---------------------------------------------------------------------------

/// The OTG_FS block as a guest device stack drives it, and the host on the
/// other end of the cable.
///
/// There is no firmware image here: the device side is played over the
/// board's bus, one ordinary register access at a time, and what it writes is
/// what ST's low-level driver writes — `USB_CoreInit`, `USB_SetCurrentMode`,
/// `USB_DevInit`, `USB_DevConnect`, the `USBRST` and `ENUMDNE` branches of
/// `HAL_PCD_IRQHandler`, `USB_EP0_OutStart`, `USB_EPStartXfer`,
/// `PCD_WriteEmptyTxFifo` and `USB_SetDevAddress` (stm32l4xx-hal-driver
/// v1.13.6, BSD-3-Clause; read for the sequence, not copied) — in the order
/// RM0351 §47.16.3 and §47.16.5 give. The host side is the named USB bus
/// `usb`, which the test opens and puts tokens on.
///
/// Offsets are `USB_OTG_GlobalTypeDef`'s and the `USB_OTG_*_BASE` definitions
/// of `stm32l476xx.h`; bit positions are its `USB_OTG_*_Pos`.
mod otg_fs {
    use super::*;
    use rsemu::bus::usb::{DeviceAddress, SetupPacket, Status, UsbBus, buses};

    /// `USB_OTG_FS_PERIPH_BASE`.
    const OTG: u64 = 0x5000_0000;
    const GOTGCTL: u64 = OTG;
    const GAHBCFG: u64 = OTG + 0x008;
    const GUSBCFG: u64 = OTG + 0x00C;
    const GRSTCTL: u64 = OTG + 0x010;
    const GINTSTS: u64 = OTG + 0x014;
    const GINTMSK: u64 = OTG + 0x018;
    const GRXSTSP: u64 = OTG + 0x020;
    const GRXFSIZ: u64 = OTG + 0x024;
    const DIEPTXF0: u64 = OTG + 0x028;
    const GCCFG: u64 = OTG + 0x038;
    const CID: u64 = OTG + 0x03C;
    const HPTXFSIZ: u64 = OTG + 0x100;
    const DIEPTXF1: u64 = OTG + 0x104;
    /// `USB_OTG_DEVICE_BASE`.
    const DCFG: u64 = OTG + 0x800;
    const DCTL: u64 = OTG + 0x804;
    const DSTS: u64 = OTG + 0x808;
    const DIEPMSK: u64 = OTG + 0x810;
    const DOEPMSK: u64 = OTG + 0x814;
    const DAINT: u64 = OTG + 0x818;
    const DAINTMSK: u64 = OTG + 0x81C;
    const DIEPEMPMSK: u64 = OTG + 0x834;
    /// `USB_OTG_IN_ENDPOINT_BASE` and `USB_OTG_OUT_ENDPOINT_BASE`; endpoint
    /// *n* is `0x20 * n` further on.
    const DIEPCTL0: u64 = OTG + 0x900;
    const DIEPINT0: u64 = OTG + 0x908;
    const DIEPTSIZ0: u64 = OTG + 0x910;
    const DTXFSTS0: u64 = OTG + 0x918;
    const DOEPCTL0: u64 = OTG + 0xB00;
    const DOEPINT0: u64 = OTG + 0xB08;
    const DOEPTSIZ0: u64 = OTG + 0xB10;
    /// `USB_OTG_PCGCCTL_BASE`.
    const PCGCCTL: u64 = OTG + 0xE00;
    /// `USB_OTG_FIFO_BASE`: endpoint zero's push and pop window.
    const FIFO0: u64 = OTG + 0x1000;

    const PHYSEL: u64 = 1 << 6;
    const FHMOD: u64 = 1 << 29;
    const FDMOD: u64 = 1 << 30;
    const CSRST: u64 = 1;
    const RXFFLSH: u64 = 1 << 4;
    const TXFFLSH: u64 = 1 << 5;
    const AHBIDL: u64 = 1 << 31;
    const PWRDWN: u64 = 1 << 16;
    const VBDEN: u64 = 1 << 21;
    const BVALOEN: u64 = 1 << 6;
    const BVALOVAL: u64 = 1 << 7;
    const BSVLD: u64 = 1 << 19;
    /// `GOTGCTL.ASVLD`: "A-session valid … Only accessible in host mode"
    /// (RM0351 §47.15.1).
    const ASVLD: u64 = 1 << 18;
    /// `GINTSTS.SRQINT`: "In device mode, this interrupt is asserted when
    /// VBUS is in the valid range for a B-peripheral device" (§47.15.6).
    const SRQINT: u64 = 1 << 30;
    /// `GINTSTS.OTGINT`, and `GOTGINT` with its `SEDET`: "Session end
    /// detected" (§47.15.2).
    const OTGINT: u64 = 1 << 2;
    const GOTGINT: u64 = OTG + 0x004;
    const SEDET: u64 = 1 << 2;
    const SDIS: u64 = 1 << 1;
    const CGINAK: u64 = 1 << 8;
    const CMOD: u64 = 1;
    const MMIS: u64 = 1 << 1;
    const RXFLVL: u64 = 1 << 4;
    const USBRST: u64 = 1 << 12;
    const ENUMDNE: u64 = 1 << 13;
    const IEPINT: u64 = 1 << 18;
    const OEPINT: u64 = 1 << 19;
    const XFRC: u64 = 1;
    const STUP: u64 = 1 << 3;
    const TXFE: u64 = 1 << 7;
    const STALL: u64 = 1 << 21;
    const CNAK: u64 = 1 << 26;
    const SNAK: u64 = 1 << 27;
    const EPENA: u64 = 1 << 31;
    /// `GRXSTSP.PKTSTS` (RM0351 §47.15.10): "0011: OUT transfer completed",
    /// "0100: SETUP transaction completed", "0110: SETUP data packet
    /// received".
    const STS_OUT_DONE: u64 = 0b0011;
    const STS_SETUP_DONE: u64 = 0b0100;
    const STS_SETUP_DATA: u64 = 0b0110;

    /// `RCC_AHB2RSTR`.
    const RCC_AHB2RSTR: u64 = RCC + 0x2C;
    /// `RCC_AHB2ENR_OTGFSEN_Pos` and `RCC_AHB2RSTR_OTGFSRST_Pos`.
    const OTGFS_BIT: u64 = 1 << 12;
    /// `PWR_CR2`, and `PWR_CR2_USV_Pos`.
    const PWR_CR2: u64 = 0x4000_7004;
    const USV: u64 = 1 << 10;

    /// The device descriptor **the firmware** answers with. Nothing in the
    /// emulator knows these bytes: they go out because the test, playing the
    /// firmware, pushed them into endpoint zero's FIFO.
    const DEVICE: [u8; 18] = [
        18, 0x01, 0x00, 0x02, 0x02, 0x00, 0x00, 64, 0x83, 0x04, 0x40, 0x57, 0x00, 0x02, 1, 2, 3, 1,
    ];
    /// The first nine bytes of its configuration descriptor: one interface,
    /// self-powered, 100 mA.
    const CONFIG: [u8; 9] = [9, 0x02, 32, 0, 1, 1, 0, 0xC0, 50];

    /// The board idling, and the far end of its USB cable.
    fn board() -> (Machine, Arc<UsbBus>) {
        board_running(&IDLE)
    }

    /// The board running `image`, and the far end of its USB cable.
    fn board_running(image: &[u8]) -> (Machine, Arc<UsbBus>) {
        let entry = catalog::machine(BOARD).expect("this build ships the board");
        let mut options = catalog::build_options().expect("the catalog agrees with itself");
        engine_from_env(&mut options);
        engine_from_env(&mut options);
        options.realize.media.insert("firmware", image.to_vec());
        let registry = catalog::registry().expect("a registry");
        let m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
            .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
        let bus = buses::get(&options.realize.hosts, "usb")
            .expect("the host table")
            .expect("the board opened the `usb` bus");
        (m, bus)
    }

    fn set(m: &Machine, addr: u64, bits: u64) {
        wr(m, addr, rd(m, addr) | bits);
    }

    fn clear(m: &Machine, addr: u64, bits: u64) {
        wr(m, addr, rd(m, addr) & !bits);
    }

    /// What a board's `HAL_PCD_MspInit` does before the block is touched:
    /// the VDDUSB supply-valid bit, then the block's clock.
    fn power_and_clock(m: &Machine) {
        set(m, RCC_APB1ENR1, 1 << 28); // PWREN
        set(m, PWR_CR2, USV);
        set(m, RCC_AHB2ENR, OTGFS_BIT);
    }

    /// `USB_FlushTxFifo(num)`.
    fn flush_tx(m: &Machine, num: u64) {
        assert_ne!(rd(m, GRSTCTL) & AHBIDL, 0, "the AHB master is idle");
        wr(m, GRSTCTL, TXFFLSH | num << 6);
        assert_eq!(rd(m, GRSTCTL) & TXFFLSH, 0, "TXFFLSH self-clears");
    }

    /// `USB_CoreInit`, `USB_SetCurrentMode(USB_DEVICE_MODE)`, `USB_DevInit`
    /// with V<sub>BUS</sub> sensing off and six endpoints, the FIFO sizing of
    /// `HAL_PCDEx_SetRxFiFo`/`SetTxFiFo`, and everything of `HAL_PCD_Start`
    /// but the connect.
    fn init(m: &Machine) {
        // USB_CoreInit: select the FS PHY, core soft reset, PHY out of
        // power-down.
        set(m, GUSBCFG, PHYSEL);
        assert_ne!(rd(m, GRSTCTL) & AHBIDL, 0);
        set(m, GRSTCTL, CSRST);
        assert_eq!(rd(m, GRSTCTL) & CSRST, 0, "CSRST self-clears");
        set(m, GCCFG, PWRDWN);
        // USB_SetCurrentMode: force device mode and wait for it.
        clear(m, GUSBCFG, FHMOD | FDMOD);
        set(m, GUSBCFG, FDMOD);
        assert_eq!(rd(m, GINTSTS) & CMOD, 0, "CMOD: device mode");
        // USB_DevInit.
        for i in 0..15 {
            wr(m, DIEPTXF1 + 4 * i, 0);
        }
        set(m, DCTL, SDIS);
        clear(m, GCCFG, VBDEN);
        set(m, GOTGCTL, BVALOEN);
        set(m, GOTGCTL, BVALOVAL);
        wr(m, PCGCCTL, 0);
        set(m, DCFG, 3); // USB_SetDevSpeed(USB_OTG_SPEED_FULL)
        flush_tx(m, 0x10);
        wr(m, GRSTCTL, RXFFLSH);
        assert_eq!(rd(m, GRSTCTL) & RXFFLSH, 0, "RXFFLSH self-clears");
        wr(m, DIEPMSK, 0);
        wr(m, DOEPMSK, 0);
        wr(m, DAINTMSK, 0);
        for ep in 0..6 {
            assert_eq!(rd(m, DIEPCTL0 + 0x20 * ep) & EPENA, 0);
            wr(m, DIEPCTL0 + 0x20 * ep, 0);
            wr(m, DIEPTSIZ0 + 0x20 * ep, 0);
            wr(m, DIEPINT0 + 0x20 * ep, 0xFB7F);
            assert_eq!(rd(m, DOEPCTL0 + 0x20 * ep) & EPENA, 0);
            wr(m, DOEPCTL0 + 0x20 * ep, 0);
            wr(m, DOEPTSIZ0 + 0x20 * ep, 0);
            wr(m, DOEPINT0 + 0x20 * ep, 0xFB7F);
        }
        wr(m, GINTMSK, 0);
        wr(m, GINTSTS, 0xBFFF_FFFF);
        // RXFLVLM; then USBSUSPM, USBRST, ENUMDNEM, IEPINT, OEPINT,
        // IISOIXFRM, PXFRM_IISOOXFRM and WUIM.
        set(m, GINTMSK, RXFLVL);
        set(
            m,
            GINTMSK,
            1 << 11 | USBRST | ENUMDNE | IEPINT | OEPINT | 1 << 20 | 1 << 21 | 1 << 31,
        );
        // HAL_PCDEx_SetRxFiFo(0x80), HAL_PCDEx_SetTxFiFo(0, 0x40).
        wr(m, GRXFSIZ, 0x80);
        wr(m, DIEPTXF0, 0x40 << 16 | 0x80);
        // __HAL_PCD_ENABLE: GAHBCFG.GINT.
        set(m, GAHBCFG, 1);
    }

    /// `USB_DevConnect`.
    fn connect(m: &Machine) {
        clear(m, PCGCCTL, 0x3);
        clear(m, DCTL, SDIS);
    }

    /// `USB_EP0_OutStart`: one packet, 24 bytes, three setup packets.
    fn ep0_out_start(m: &Machine) {
        wr(m, DOEPTSIZ0, 0);
        set(m, DOEPTSIZ0, 1 << 19);
        set(m, DOEPTSIZ0, 3 * 8);
        set(m, DOEPTSIZ0, 3 << 29);
    }

    /// The `USBRST` and `ENUMDNE` branches of `HAL_PCD_IRQHandler`.
    fn on_reset(m: &Machine) {
        let pending = rd(m, GINTSTS);
        assert_ne!(pending & USBRST, 0, "GINTSTS.USBRST");
        assert_ne!(pending & ENUMDNE, 0, "GINTSTS.ENUMDNE");
        clear(m, DCTL, 1); // RWUSIG
        flush_tx(m, 0x10);
        for ep in 0..6 {
            wr(m, DIEPINT0 + 0x20 * ep, 0xFB7F);
            clear(m, DIEPCTL0 + 0x20 * ep, STALL);
            wr(m, DOEPINT0 + 0x20 * ep, 0xFB7F);
            clear(m, DOEPCTL0 + 0x20 * ep, STALL);
            set(m, DOEPCTL0 + 0x20 * ep, SNAK);
        }
        set(m, DAINTMSK, 0x10001);
        // STUPM, XFRCM, EPDM, OTEPSPRM, NAKM; then TOM, XFRCM, EPDM.
        set(m, DOEPMSK, STUP | XFRC | 1 << 1 | 1 << 5 | 1 << 13);
        set(m, DIEPMSK, 1 << 3 | XFRC | 1 << 1);
        clear(m, DCFG, 0x7f << 4);
        ep0_out_start(m);
        wr(m, GINTSTS, USBRST);
        // ENUMDNE: USB_ActivateSetup, then the speed.
        clear(m, DIEPCTL0, 0x7ff);
        set(m, DCTL, CGINAK);
        assert_eq!(
            rd(m, DSTS) >> 1 & 3,
            3,
            "DSTS.ENUMSPD: \"11: Full speed using embedded FS PHY\" (§47.15.37)"
        );
        wr(m, GINTSTS, ENUMDNE);
    }

    /// The `RXFLVL` branch: one status word, and the bytes behind it.
    fn pop(m: &Machine) -> Option<(u64, u64, Vec<u8>)> {
        if rd(m, GINTSTS) & RXFLVL == 0 {
            return None;
        }
        let status = rd(m, GRXSTSP);
        let count = (status >> 4 & 0x7ff) as usize;
        let mut bytes = Vec::new();
        for _ in 0..count.div_ceil(4) {
            bytes.extend_from_slice(&(rd(m, FIFO0) as u32).to_le_bytes());
        }
        bytes.truncate(count);
        Some((status >> 17 & 0xf, status & 0xf, bytes))
    }

    /// A setup packet, the way the handler takes one: the data word, the
    /// "setup stage done" word, then `DOEPINT0.STUP` through `DAINT`.
    fn take_setup(m: &Machine) -> Vec<u8> {
        let (kind, ep, bytes) = pop(m).expect("RXFLVL: the setup packet");
        assert_eq!((kind, ep), (STS_SETUP_DATA, 0));
        let (kind, ep, rest) = pop(m).expect("RXFLVL: setup stage done");
        assert_eq!((kind, ep, rest.len()), (STS_SETUP_DONE, 0, 0));
        assert_ne!(rd(m, GINTSTS) & OEPINT, 0, "GINTSTS.OEPINT");
        assert_ne!(rd(m, DAINT) & 1 << 16, 0, "DAINT: OUT endpoint 0");
        assert_ne!(rd(m, DOEPINT0) & STUP, 0, "DOEPINT0.STUP");
        wr(m, DOEPINT0, STUP);
        assert_eq!(
            rd(m, GINTSTS) & OEPINT,
            0,
            "and clearing it clears the tree"
        );
        bytes
    }

    /// `USB_EPStartXfer` for an `IN` on endpoint zero, and — for a transfer
    /// with bytes in it — `PCD_WriteEmptyTxFifo` from the `TXFE` interrupt.
    fn ep0_send(m: &Machine, bytes: &[u8]) {
        clear(m, DIEPTSIZ0, 0x7_ffff);
        clear(m, DIEPTSIZ0, 0x3ff << 19);
        set(m, DIEPTSIZ0, 1 << 19);
        set(m, DIEPTSIZ0, bytes.len() as u64);
        set(m, DIEPCTL0, CNAK | EPENA);
        if bytes.is_empty() {
            return;
        }
        set(m, DIEPEMPMSK, 1);
        assert_ne!(rd(m, GINTSTS) & IEPINT, 0, "GINTSTS.IEPINT, from TXFE");
        assert_ne!(rd(m, DIEPINT0) & TXFE, 0, "DIEPINT0.TXFE");
        assert!(rd(m, DTXFSTS0) & 0xffff >= bytes.len().div_ceil(4) as u64);
        for word in bytes.chunks(4) {
            let mut full = [0u8; 4];
            full[..word.len()].copy_from_slice(word);
            wr(m, FIFO0, u64::from(u32::from_le_bytes(full)));
        }
        clear(m, DIEPEMPMSK, 1);
    }

    /// The `IEPINT` branch once the host has taken the packet.
    fn ep0_sent(m: &Machine) {
        assert_ne!(rd(m, GINTSTS) & IEPINT, 0, "GINTSTS.IEPINT");
        assert_ne!(rd(m, DAINT) & 1, 0, "DAINT: IN endpoint 0");
        assert_ne!(rd(m, DIEPINT0) & XFRC, 0, "DIEPINT0.XFRC");
        wr(m, DIEPINT0, XFRC);
        assert_eq!(rd(m, DIEPCTL0) & EPENA, 0, "the core cleared EPENA");
    }

    /// `USB_EPStartXfer` for the zero-length status `OUT` of a control read.
    fn ep0_expect_status(m: &Machine) {
        clear(m, DOEPTSIZ0, 0x7_ffff);
        clear(m, DOEPTSIZ0, 0x3ff << 19);
        set(m, DOEPTSIZ0, 64);
        set(m, DOEPTSIZ0, 1 << 19);
        set(m, DOEPCTL0, CNAK | EPENA);
    }

    /// The status stage arrived: drain the FIFO, acknowledge `XFRC`, and get
    /// ready for the next setup packet.
    fn ep0_status_done(m: &Machine) {
        let mut done = false;
        while let Some((kind, ep, bytes)) = pop(m) {
            assert_eq!((ep, bytes.len()), (0, 0));
            done |= kind == STS_OUT_DONE;
        }
        assert!(done, "GRXSTSP: OUT transfer completed");
        assert_ne!(rd(m, DOEPINT0) & XFRC, 0, "DOEPINT0.XFRC");
        wr(m, DOEPINT0, XFRC);
        ep0_out_start(m);
    }

    /// A standard device-to-host `GET_DESCRIPTOR` (USB 2.0 §9.4.3).
    fn get_descriptor(kind: u8, length: u16) -> SetupPacket {
        SetupPacket {
            request_type: 0x80,
            request: 0x06,
            value: u16::from(kind) << 8,
            index: 0,
            length,
        }
    }

    /// One control read, both ends: the host's three stages and the
    /// firmware's answer to each. Returns what the host received.
    fn control_read(
        m: &Machine,
        bus: &UsbBus,
        at: DeviceAddress,
        request: SetupPacket,
        reply: &[u8],
    ) -> Vec<u8> {
        assert_eq!(bus.setup(at, 0, request), Status::Ack, "SETUP is ACKed");
        assert_eq!(take_setup(m), request.encode(), "the firmware read it");
        let mut data = [0u8; 64];
        assert_eq!(
            bus.read(at, 0, &mut data).status,
            Status::Nak,
            "IN before the firmware has answered: NAK"
        );
        ep0_send(m, reply);
        let got = bus.read(at, 0, &mut data);
        assert_eq!(got.status, Status::Ack, "IN: the data stage");
        ep0_sent(m);
        ep0_expect_status(m);
        assert_eq!(bus.write(at, 0, &[]).status, Status::Ack, "OUT: status");
        ep0_status_done(m);
        data[..got.len as usize].to_vec()
    }

    #[test]
    fn the_otg_fs_is_placed_gated_and_resets_as_rm0351_says() {
        let (m, _bus) = board();
        // RM0351 Table 1: "0x5000 0000 - 0x5003 FFFF 256 KB OTG_FS". The
        // ADC's kilobyte at 0x5004 0000 is the next thing up, and its gated
        // `ADC_ISR` reads zero, which no OTG register past `GOTGCTL` would
        // have to.
        assert!(try_rd(&m, OTG).is_some(), "it no longer BusFaults");
        assert!(try_rd(&m, OTG + 0x3_FFFC).is_some(), "its last word");
        assert_eq!(rd(&m, OTG + 0x4_0000), 0, "ADC1_ISR, gated");

        // RCC_AHB2ENR.OTGFSEN resets clear: the block reads zero and keeps
        // nothing.
        assert_eq!(rd(&m, GUSBCFG), 0, "gated");
        wr(&m, GINTMSK, 0xFFFF_FFFF);
        set(&m, RCC_AHB2ENR, OTGFS_BIT);
        assert_eq!(rd(&m, GINTMSK), 0, "the gated write was lost");

        // The reset values, each from its register's section of §47.15.
        for (name, addr, value) in [
            ("GUSBCFG", GUSBCFG, 0x0000_1440),
            ("GRSTCTL", GRSTCTL, 0x8000_0000),
            ("GRXFSIZ", GRXFSIZ, 0x0000_0200),
            ("DIEPTXF0", DIEPTXF0, 0x0200_0200),
            ("CID", CID, 0x0000_2000),
            ("HPTXFSIZ", HPTXFSIZ, 0x0200_0400),
            ("DIEPTXF1", DIEPTXF1, 0x0200_0400),
            ("DIEPTXF5", DIEPTXF1 + 16, 0x0200_0C00),
            ("GCCFG", GCCFG, 0),
        ] {
            assert_eq!(rd(&m, addr), value, "{name}");
        }
        // No role forced: this model comes up a host (the ID pin is not
        // modelled), so the device block is the other role's until FDMOD.
        assert_eq!(rd(&m, GINTSTS) & CMOD, CMOD);
        set(&m, GUSBCFG, FDMOD);
        assert_eq!(rd(&m, DCTL), 0x0000_0002, "DCTL: soft-disconnected");
        // Six endpoints (Table 322): endpoint 5 keeps a packet size, and
        // there is no endpoint 6.
        wr(&m, DIEPCTL0 + 0x20 * 5, 64);
        assert_eq!(rd(&m, DIEPCTL0 + 0x20 * 5), 64);
        wr(&m, DIEPCTL0 + 0x20 * 6, 64);
        assert_eq!(rd(&m, DIEPCTL0 + 0x20 * 6), 0);

        // PWR_CR2.USV is stored (RM0351 §5.4.2), and gates nothing here.
        set(&m, RCC_APB1ENR1, 1 << 28);
        set(&m, PWR_CR2, USV);
        assert_eq!(rd(&m, PWR_CR2) & USV, USV);

        // RCC_AHB2RSTR.OTGFSRST: the register file goes back, and the block
        // is deaf while the bit stands.
        wr(&m, GINTMSK, 0x0000_3000);
        set(&m, RCC_AHB2RSTR, OTGFS_BIT);
        assert_eq!(rd(&m, GUSBCFG), 0, "held in reset");
        clear(&m, RCC_AHB2RSTR, OTGFS_BIT);
        assert_eq!(rd(&m, GINTMSK), 0);
        assert_eq!(rd(&m, GUSBCFG), 0x0000_1440);
    }

    #[test]
    fn the_otg_fs_stays_off_the_bus_without_its_phy_or_a_b_session() {
        let (m, bus) = board();
        power_and_clock(&m);
        set(&m, GUSBCFG, FDMOD);
        clear(&m, DCTL, SDIS);
        assert!(!bus.connected(0), "GCCFG.PWRDWN is clear: no transceiver");
        set(&m, GCCFG, PWRDWN);
        assert!(!bus.connected(0), "no VBDEN and no override: no B-session");
        assert_eq!(rd(&m, GOTGCTL) & (BSVLD | ASVLD), 0, "no session valid");
        assert_eq!(rd(&m, GINTSTS) & SRQINT, 0, "and none announced");
        // A host resetting the port reaches nobody: no USBRST.
        bus.reset_port(0);
        bus.set_enabled(0, true);
        assert_eq!(rd(&m, GINTSTS) & (USBRST | ENUMDNE), 0);

        set(&m, GOTGCTL, BVALOEN | BVALOVAL);
        assert_eq!(rd(&m, GOTGCTL) & BSVLD, BSVLD);
        assert_eq!(rd(&m, GINTSTS) & SRQINT, SRQINT, "GINTSTS.SRQINT");
        assert!(bus.connected(0));
        wr(&m, GINTSTS, SRQINT);
        // The other route: the comparators, with a cable assumed.
        wr(&m, GOTGCTL, 0);
        assert!(!bus.connected(0));
        assert_eq!(rd(&m, GOTGINT) & SEDET, SEDET, "GOTGINT.SEDET");
        assert_eq!(rd(&m, GINTSTS) & OTGINT, OTGINT, "GINTSTS.OTGINT");
        set(&m, GCCFG, VBDEN);
        assert!(bus.connected(0));
        assert_eq!(rd(&m, GINTSTS) & SRQINT, SRQINT);
        // And now the host's reset arrives.
        bus.reset_port(0);
        assert_eq!(rd(&m, GINTSTS) & (USBRST | ENUMDNE), USBRST | ENUMDNE);
        // Pulling the block's reset is a disconnect the host sees.
        set(&m, RCC_AHB2RSTR, OTGFS_BIT);
        assert!(!bus.connected(0));
    }

    #[test]
    fn the_otg_fs_enumerates_as_a_full_speed_device() {
        let (m, bus) = board();
        assert!(!bus.connected(0), "nothing on the bus out of reset");
        power_and_clock(&m);
        init(&m);
        assert!(!bus.connected(0), "initialised, soft-disconnected");
        connect(&m);
        assert!(bus.connected(0), "DCTL.SDIS clear: the pull-up is on");
        assert_eq!(
            bus.speed(0),
            Some(rsemu::bus::usb::Speed::Full),
            "a full-speed device"
        );

        // The host resets the port and enables it.
        bus.reset_port(0);
        bus.set_enabled(0, true);
        on_reset(&m);

        // GET_DESCRIPTOR(DEVICE), 64 bytes asked for, at the default address.
        let zero = DeviceAddress::DEFAULT;
        let got = control_read(&m, &bus, zero, get_descriptor(1, 64), &DEVICE);
        assert_eq!(got, DEVICE, "the eighteen bytes the firmware pushed");

        // SET_ADDRESS(5): no data stage; the status stage is an IN.
        let five = DeviceAddress(5);
        let request = SetupPacket {
            request_type: 0x00,
            request: 0x05,
            value: 5,
            index: 0,
            length: 0,
        };
        assert_eq!(bus.setup(zero, 0, request), Status::Ack);
        assert_eq!(take_setup(&m), [0x00, 0x05, 0x05, 0x00, 0, 0, 0, 0]);
        // USB_SetDevAddress, then the zero-length status packet (RM0351
        // §47.16.5, "Endpoint initialization on SetAddress command").
        clear(&m, DCFG, 0x7f << 4);
        set(&m, DCFG, 5 << 4);
        ep0_send(&m, &[]);
        let mut none = [0u8; 64];
        assert_eq!(
            bus.read(five, 0, &mut none).status,
            Status::NoDevice,
            "not at 5 until the status stage has gone out"
        );
        let status = bus.read(zero, 0, &mut none);
        assert_eq!((status.status, status.len), (Status::Ack, 0));
        ep0_sent(&m);
        ep0_out_start(&m);
        assert_eq!(
            bus.setup(zero, 0, get_descriptor(1, 18)),
            Status::NoDevice,
            "address zero is vacated"
        );

        // One more control read, at the new address.
        let got = control_read(&m, &bus, five, get_descriptor(2, 9), &CONFIG);
        assert_eq!(got, CONFIG);
        // And the device descriptor again, as a host does once addressed.
        let got = control_read(&m, &bus, five, get_descriptor(1, 18), &DEVICE);
        assert_eq!(got, DEVICE);

        assert_eq!(
            rd(&m, GINTSTS) & MMIS,
            0,
            "none of that touched a host-mode register"
        );
    }

    /// Enables `OTG_FS_IRQn` in the NVIC and waits; the handler records what
    /// `OTG_GINTSTS` held, masks the block's interrupts so that the level
    /// drops, and counts.
    ///
    /// ```text
    /// 160: 4802  reset: ldr r0, =0xe000e108   @ NVIC_ISER2: interrupts 64 to 95
    /// 162: 2108       movs  r1, #8
    /// 164: 6001       str   r1, [r0, #0]      @ enable interrupt 67, OTG_FS_IRQn
    /// 166: bf30  idle: wfi
    /// 168: e7fd       b     idle
    /// 16c: literal pool
    ///
    /// 180: 4804  otg: ldr   r0, =0x50000014   @ OTG_GINTSTS
    /// 182: 6801       ldr   r1, [r0, #0]
    /// 184: 4a04       ldr   r2, =0x20000100
    /// 186: 6051       str   r1, [r2, #4]      @ SRAM1 + 0x104: what was pending
    /// 188: 2100       movs  r1, #0
    /// 18a: 6041       str   r1, [r0, #4]      @ OTG_GINTMSK = 0: the line drops
    /// 18c: 6811       ldr   r1, [r2, #0]
    /// 18e: 3101       adds  r1, #1
    /// 190: 6011       str   r1, [r2, #0]      @ SRAM1 + 0x100: how many times
    /// 192: 4770       bx    lr
    /// 194: literal pool
    /// ```
    const OTG_IRQ_CODE: [u8; 60] = [
        0x02, 0x48, 0x08, 0x21, 0x01, 0x60, 0x30, 0xbf, 0xfd, 0xe7, 0x00, 0xbf, //
        0x08, 0xe1, 0x00, 0xe0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x48, 0x01, 0x68, //
        0x04, 0x4a, 0x51, 0x60, 0x00, 0x21, 0x41, 0x60, 0x11, 0x68, 0x01, 0x31, //
        0x11, 0x60, 0x70, 0x47, 0x14, 0x00, 0x00, 0x50, 0x00, 0x01, 0x00, 0x20, //
    ];

    /// [`OTG_IRQ_CODE`] at `0x160` under its vector table: SP, reset, and the
    /// handler at exception 16 + `OTG_FS_IRQn` (67) — offset `0x14C`, where
    /// RM0351 Table 61 puts "OTG_FS global interrupt".
    fn otg_irq_image() -> Vec<u8> {
        let mut image = vec![0u8; 0x160];
        let mut vector = |n: usize, value: u32| {
            image[4 * n..4 * n + 4].copy_from_slice(&value.to_le_bytes());
        };
        vector(0, STACK);
        vector(1, 0x0800_0161);
        vector(16 + 67, 0x0800_0181);
        image.extend_from_slice(&OTG_IRQ_CODE);
        image
    }

    #[test]
    fn a_usb_reset_interrupts_the_core_on_vector_67() {
        const COUNT: u64 = 0x2000_0100;
        const SEEN: u64 = 0x2000_0104;
        let (mut m, bus) = board_running(&otg_irq_image());
        power_and_clock(&m);
        init(&m);
        connect(&m);
        run_ms(&mut m, 5);
        assert_eq!(rd(&m, COUNT), 0, "connected, and nothing to report yet");

        bus.reset_port(0);
        run_ms(&mut m, 5);
        assert_eq!(rd(&m, COUNT), 1, "the handler at 0x14C ran, once");
        assert_eq!(
            rd(&m, SEEN) & (USBRST | ENUMDNE),
            USBRST | ENUMDNE,
            "and found USBRST and ENUMDNE in OTG_GINTSTS"
        );
        assert_eq!(rd(&m, GINTMSK), 0, "it masked the block");

        // GAHBCFG.GINT is the gate on the line: with it clear a second reset
        // interrupts nobody, however the mask stands.
        clear(&m, GAHBCFG, 1);
        wr(&m, GINTMSK, USBRST | ENUMDNE);
        bus.reset_port(0);
        run_ms(&mut m, 5);
        assert_eq!(rd(&m, COUNT), 1);
    }

    /// The other bring-up: V<sub>BUS</sub> sensing **on**, which is
    /// `USB_DevInit` with `vbus_sensing_enable` set. What each bit is, is
    /// RM0351's:
    ///
    /// | Write | RM0351 |
    /// | --- | --- |
    /// | `GUSBCFG` \|= `0x40` | §47.15.4: "Bit 6 PHYSEL: Full Speed serial transceiver mode select. This bit is always 1 with read-only access" |
    /// | `GRSTCTL` \|= 1, polled | §47.15.5: "Bit 0 CSRST: Core soft reset … This is a self-clearing bit"; "Bit 31 AHBIDL: AHB master idle" |
    /// | `GCCFG` \|= `0x1_0000` | §47.15.15: "Bit 16 PWRDWN … 1 = USB FS PHY enabled" |
    /// | `GUSBCFG` \|= `0x4000_0000` | §47.15.4: "Bit 30 FDMOD: Force device mode" |
    /// | `DIEPTXFx` = 0, `+0x104`…`+0x120` | §47.15.21 has five, to `+0x114`; the three beyond are reserved |
    /// | `GCCFG` \|= `0x20_0000` | §47.15.15: "Bit 21 VBDEN: USB VBUS detection enable" |
    /// | `PCGCCTL` = 0 | §47.15.56: `STPPCLK` and `GATEHCLK` clear |
    /// | `DCFG` \|= 3 | §47.15.35: "11: Full speed (USB 1.1 transceiver clock is 48 MHz)" |
    /// | `GRSTCTL` = `0x420` | §47.15.5: `TXFFLSH` (5) with `TXFNUM` (10:6) = "10000: Flush all the transmit FIFOs in device or host mode" |
    /// | `GRSTCTL` = `0x10` | §47.15.5: "Bit 4 RXFFLSH: Rx FIFO flush" |
    /// | `DAINTMSK` = `0xFFFF_FFFF` | §47.15.41: every `OEPM` and `IEPM` bit |
    /// | `DIEPINTn`, `DOEPINTn` = `0xFF` | §47.15.47, §47.15.52: the `rc_w1` bits of the low byte |
    ///
    /// The `GUSBCFG` and `GCCFG` writes are taken to be bit *sets*, as ST's
    /// driver makes them. Written as whole-register values the second
    /// `GCCFG` write would clear `PWRDWN`, and the end of this test shows
    /// what that does: no transceiver, so no device on the bus.
    ///
    /// With `VBDEN` set and no override, whether there is a B-session is
    /// what the comparators see. Nothing drives V<sub>BUS</sub> in this
    /// fabric, so the rule is: **enabled comparators see a cable** — the
    /// device connects, and a host that opens the bus finds it.
    #[test]
    fn the_otg_fs_comes_up_with_vbus_sensing_and_answers_a_host() {
        let (m, bus) = board();
        power_and_clock(&m);

        clear(&m, GAHBCFG, 1);
        set(&m, GUSBCFG, 0x40);
        assert_ne!(rd(&m, GRSTCTL) & AHBIDL, 0, "AHBIDL before the reset");
        set(&m, GRSTCTL, CSRST);
        assert_eq!(rd(&m, GRSTCTL) & CSRST, 0, "CSRST has cleared");
        assert_ne!(rd(&m, GRSTCTL) & AHBIDL, 0, "AHBIDL after it");
        set(&m, GCCFG, 0x1_0000);
        set(&m, GUSBCFG, 0x4000_0000);
        assert_eq!(
            rd(&m, GINTSTS) & CMOD,
            0,
            "CMOD reads device mode at the next read: the model has no 25 ms"
        );
        // Eight of them, to +0x120: three more than the part has. None is
        // a BusFault — `wr` would panic — and the three keep nothing.
        for x in 0..8 {
            wr(&m, DIEPTXF1 + 4 * x, 0);
        }
        assert_eq!(rd(&m, DIEPTXF1 + 4 * 7), 0);
        assert_eq!(rd(&m, GOTGCTL) & BSVLD, 0, "before VBDEN: no session");
        assert_eq!(rd(&m, GINTSTS) & SRQINT, 0);
        set(&m, GCCFG, 0x20_0000);
        // The firmware reads GOTGCTL twice during its init: B-session valid
        // both times, A-session not (a host-mode bit), and SRQINT standing.
        for _ in 0..2 {
            assert_eq!(rd(&m, GOTGCTL) & (BSVLD | ASVLD), BSVLD);
        }
        assert_eq!(rd(&m, GINTSTS) & SRQINT, SRQINT, "GINTSTS.SRQINT");
        wr(&m, PCGCCTL, 0);
        set(&m, DCFG, 3);
        wr(&m, GRSTCTL, 0x420);
        assert_eq!(rd(&m, GRSTCTL), 0x8000_0000, "TXFFLSH cleared, AHBIDL");
        wr(&m, GRSTCTL, 0x10);
        assert_eq!(rd(&m, GRSTCTL), 0x8000_0000, "RXFFLSH cleared, AHBIDL");
        wr(&m, DIEPMSK, 0);
        wr(&m, DOEPMSK, 0);
        wr(&m, DAINTMSK, 0xFFFF_FFFF);
        assert_eq!(rd(&m, DAINTMSK), 0xFFFF_FFFF);
        // Every endpoint slot the register map has room for, the ten past
        // the part's six included: stride 0x20 from +0x900 and +0xB00.
        for ep in 0..16 {
            wr(&m, DIEPCTL0 + 0x20 * ep, 0);
            wr(&m, DIEPINT0 + 0x20 * ep, 0xFF);
            wr(&m, DOEPCTL0 + 0x20 * ep, 0);
            wr(&m, DOEPINT0 + 0x20 * ep, 0xFF);
        }
        // The registers of the block this model does not implement take a
        // write without complaint too: GLPMCFG, GPWRDN, GADPCTL.
        for unimplemented in [OTG + 0x054, OTG + 0x058, OTG + 0x060] {
            wr(&m, unimplemented, 0);
            assert_eq!(rd(&m, unimplemented), 0);
        }
        wr(&m, GRXFSIZ, 0x80);
        wr(&m, DIEPTXF0, 0x40 << 16 | 0x80);
        assert!(!bus.connected(0), "DCTL.SDIS is still set");
        clear(&m, DCTL, SDIS);

        // VBDEN, no override, a cable assumed: a B-session, and a connect.
        assert_eq!(rd(&m, GOTGCTL) & (BVALOEN | BVALOVAL), 0);
        assert_eq!(rd(&m, GOTGCTL) & BSVLD, BSVLD, "GOTGCTL.BSVLD");
        assert!(bus.connected(0), "the host finds a device on the bus");

        // The super-loop polls GINTSTS for the host's reset.
        assert_eq!(rd(&m, GINTSTS) & (USBRST | ENUMDNE), 0);
        bus.reset_port(0);
        bus.set_enabled(0, true);
        assert_eq!(
            rd(&m, GINTSTS) & (USBRST | ENUMDNE),
            USBRST | ENUMDNE,
            "GINTSTS: USBRST and ENUMDNE"
        );
        wr(&m, GINTSTS, USBRST | ENUMDNE);
        ep0_out_start(&m);

        // GET_DESCRIPTOR(DEVICE) arrives through RXFLVL and GRXSTSP.
        let request = get_descriptor(1, 18);
        assert_eq!(rd(&m, GINTSTS) & RXFLVL, 0);
        assert_eq!(bus.setup(DeviceAddress::DEFAULT, 0, request), Status::Ack);
        let (kind, ep, bytes) = pop(&m).expect("GINTSTS.RXFLVL");
        assert_eq!((kind, ep), (STS_SETUP_DATA, 0));
        assert_eq!(bytes, [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x12, 0x00]);
        let (kind, ep, _) = pop(&m).expect("the setup-stage-done word");
        assert_eq!((kind, ep), (STS_SETUP_DONE, 0));
        // DOEPMSK is zero in this sequence, so STUP is in DOEPINT0 and not
        // in GINTSTS.OEPINT: a polling firmware reads it where it is.
        assert_ne!(rd(&m, DOEPINT0) & STUP, 0, "DOEPINT0.STUP");
        assert_eq!(rd(&m, GINTSTS) & OEPINT, 0, "masked by DOEPMSK = 0");
        wr(&m, DOEPINT0, 0xFF);

        // And the IN response.
        ep0_send(&m, &DEVICE);
        let mut data = [0u8; 64];
        let got = bus.read(DeviceAddress::DEFAULT, 0, &mut data);
        assert_eq!((got.status, got.len), (Status::Ack, 18));
        assert_eq!(&data[..18], &DEVICE);

        // GCCFG *written* 0x20_0000 rather than OR-ed loses PWRDWN, and
        // with it the transceiver.
        wr(&m, GCCFG, 0x20_0000);
        assert!(!bus.connected(0), "VBDEN alone: the PHY is in power-down");
        wr(&m, GCCFG, 0x21_0000);
        assert!(bus.connected(0));
    }
}

// ---------------------------------------------------------------------------
// The FMC: registers at 0xA0000000, bank 1 at 0x60000000, and an 8080-style
// panel on the far side of NE1.
// ---------------------------------------------------------------------------

/// One cycle on the FMC's external bus, as the device on it saw it: the
/// offset within bank 1 (HADDR[27:0]), the width in bytes, and the data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FmcCycle {
    Read { at: u64, len: usize },
    Write { at: u64, len: usize, value: u64 },
}

/// What an embedder maps into `fmcbus`: here, a recorder that answers every
/// read with `0x9488`.
#[derive(Debug, Default)]
struct FmcFarEnd {
    seen: std::sync::Mutex<Vec<FmcCycle>>,
}

impl FmcFarEnd {
    fn take(&self) -> Vec<FmcCycle> {
        std::mem::take(&mut *self.seen.lock().unwrap())
    }
}

impl rsemu::core::space::MemOps for FmcFarEnd {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> rsemu::core::space::MemResult {
        self.seen.lock().unwrap().push(FmcCycle::Read {
            at: offset,
            len: dst.len(),
        });
        for (slot, byte) in dst.iter_mut().zip(0x9488u16.to_le_bytes()) {
            *slot = byte;
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], _attrs: MemAttrs) -> rsemu::core::space::MemResult {
        let mut bytes = [0u8; 8];
        bytes[..src.len()].copy_from_slice(src);
        self.seen.lock().unwrap().push(FmcCycle::Write {
            at: offset,
            len: src.len(),
            value: u64::from_le_bytes(bytes),
        });
        Ok(())
    }
}

#[test]
fn the_fmc_drives_an_8080_panel_on_ne1_once_it_is_clocked_and_enabled() {
    use rsemu::core::error::BusError;
    use rsemu::core::space::Region;

    // RM0351 §6.4.18: "Address offset: 0x50", "Bit 0 FMCEN".
    const RCC_AHB3ENR: u64 = RCC + 0x50;
    // Figure 3: "FMC registers" at "0xA000 0000"; `FMC_R_BASE`.
    const FMC_BCR1: u64 = 0xA000_0000;
    const FMC_BTR1: u64 = 0xA000_0004;
    const FMC_BCR2: u64 = 0xA000_0008;
    const FMC_BWTR1: u64 = 0xA000_0104;
    // Figure 37: bank 1 at "0x6000 0000"; `FMC_BANK1_1`, `FMC_BANK1_2`.
    const NE1: u64 = 0x6000_0000;
    const NE2: u64 = 0x6400_0000;
    // The panel's D/CX on FMC_A16. Sixteen data lines, so the pin is HADDR
    // bit 17 (Table 67: "HADDR[25:1] >> 1").
    const LCD_CMD: u64 = NE1;
    const LCD_DATA: u64 = NE1 + 0x0002_0000;

    let (m, _console) = boot(&IDLE);
    let mem = m.space("mem").expect("the memory space");
    let rd16 = |addr: u64| mem.read(addr, Width::U16, MemAttrs::DEFAULT);
    let wr16 = |addr: u64, value: u64| mem.write(addr, Width::U16, value, MemAttrs::DEFAULT);

    // The embedder's half: its own device on the external bus, behind NE1.
    let panel = Arc::new(FmcFarEnd::default());
    m.space("fmcbus")
        .expect("the board declares the FMC's external bus")
        .topology()
        .map(
            Region::io(
                "panel",
                1 << 26,
                Arc::clone(&panel) as Arc<dyn rsemu::core::space::MemOps>,
            ),
            0,
        )
        .expect("the panel maps at NE1");

    // No `RCC_AHB3ENR.FMCEN`: the registers read zero and keep nothing, and
    // the window is shut (this model's choice; the manual is silent).
    assert_eq!(rd(&m, FMC_BCR1), 0, "the FMC is gated");
    wr(&m, FMC_BCR1, 0x1011);
    assert!(wr16(LCD_CMD, 0x2c).is_err());
    assert!(panel.take().is_empty());

    wr(&m, RCC_AHB3ENR, rd(&m, RCC_AHB3ENR) | 1);
    // RM0351 §16.6.6: "Reset value: 0x0000 30DB, 0x0000 30D2, …" and BTRx,
    // BWTRx "0x0FFF FFFF".
    assert_eq!(rd(&m, FMC_BCR1), 0x0000_30DB, "the gated write was lost");
    assert_eq!(rd(&m, FMC_BCR2), 0x0000_30D2);
    assert_eq!(rd(&m, FMC_BTR1), 0x0FFF_FFFF);
    assert_eq!(rd(&m, FMC_BWTR1), 0x0FFF_FFFF);
    assert!(try_rd(&m, 0xA000_0120).is_none(), "past BWTR4");
    assert!(try_rd(&m, 0x8000_0000).is_none(), "bank 3 is not mapped");

    // "After reset Bank1 is enabled, all others are disabled. Accessing a
    // disabled bank causes an ERROR on AHB bus."
    assert_eq!(wr16(NE2, 0x2c), Err(BusError::Unassigned));
    assert_eq!(rd16(NE2), Err(BusError::Unassigned));
    assert!(panel.take().is_empty());

    // What `FMC_NORSRAM_Init` does first: the bank off while it is set up.
    // The same command write now goes nowhere and faults.
    wr(&m, FMC_BCR1, rd(&m, FMC_BCR1) & !1);
    assert_eq!(wr16(LCD_CMD, 0x2c), Err(BusError::Unassigned));
    assert_eq!(wr16(LCD_DATA, 0xf800), Err(BusError::Unassigned));
    assert!(panel.take().is_empty(), "nothing reached the panel");

    // An SRAM-type bank, sixteen data lines, writes enabled, still off:
    // MTYP = 00, MWID = 01, WREN. Then the timing — ADDSET 1, DATAST 5,
    // BUSTURN 0 — which is stored and costs no time, and BWTR left alone
    // because EXTMOD is clear.
    wr(&m, FMC_BCR1, 1 << 4 | 1 << 12);
    wr(&m, FMC_BTR1, 0x0000_0501);
    assert_eq!(rd(&m, FMC_BTR1), 0x0000_0501);
    // `__FMC_NORSRAM_ENABLE`: MBKEN. Reserved bit 7 keeps its reset one.
    wr(&m, FMC_BCR1, rd(&m, FMC_BCR1) | 1);
    assert_eq!(rd(&m, FMC_BCR1), 0x0000_1091);

    // Column address set, four parameters; memory write, three pixels.
    wr16(LCD_CMD, 0x2a).expect("a command");
    for parameter in [0x00, 0x00, 0x01, 0x3f] {
        wr16(LCD_DATA, parameter).expect("a parameter");
    }
    wr16(LCD_CMD, 0x2c).expect("a command");
    for pixel in [0xf800, 0x07e0, 0x001f] {
        wr16(LCD_DATA, pixel).expect("a pixel");
    }
    // Read display ID: a command, then a read strobe at the data address.
    wr16(LCD_CMD, 0x04).expect("a command");
    assert_eq!(rd16(LCD_DATA), Ok(0x9488));

    let command = |value| FmcCycle::Write {
        at: 0,
        len: 2,
        value,
    };
    let data = |value| FmcCycle::Write {
        at: 0x0002_0000,
        len: 2,
        value,
    };
    assert_eq!(
        panel.take(),
        [
            command(0x2a),
            data(0x00),
            data(0x00),
            data(0x01),
            data(0x3f),
            command(0x2c),
            data(0xf800),
            data(0x07e0),
            data(0x001f),
            command(0x04),
            FmcCycle::Read {
                at: 0x0002_0000,
                len: 2
            },
        ],
        "exactly the cycles the firmware made, in order"
    );

    // A 32-bit store is two cycles on a sixteen-bit bus, low half first.
    wr(&m, LCD_DATA, 0x1234_5678);
    assert_eq!(
        panel.take(),
        [
            FmcCycle::Write {
                at: 0x0002_0000,
                len: 2,
                value: 0x5678
            },
            FmcCycle::Write {
                at: 0x0002_0002,
                len: 2,
                value: 0x1234
            },
        ]
    );

    // `FMC_NORSRAM_WriteOperation_Disable`: WREN clear, and a write is an
    // error ("an AHB error is reported") while a read still goes out.
    wr(&m, FMC_BCR1, rd(&m, FMC_BCR1) & !(1 << 12));
    assert_eq!(wr16(LCD_DATA, 0xffff), Err(BusError::Protected));
    assert_eq!(rd16(LCD_DATA), Ok(0x9488));
    assert_eq!(panel.take().len(), 1);

    // NE2, enabled, has nothing on it on this board: it reads zero.
    wr(&m, FMC_BCR2, 1 | 1 << 4 | 1 << 12);
    assert_eq!(rd16(NE2), Ok(0));
    wr16(NE2, 0xffff).expect("a write to an empty bus is dropped");
    assert!(
        panel.take().is_empty(),
        "NE2 is not the panel's chip select"
    );

    // `RCC_AHB3RSTR.FMCRST` (§6.4.12, "Address offset: 0x30", bit 0) puts
    // the register file back.
    wr(&m, RCC + 0x30, 1);
    wr(&m, RCC + 0x30, 0);
    assert_eq!(rd(&m, FMC_BCR1), 0x0000_30DB);
    assert_eq!(rd(&m, FMC_BCR2), 0x0000_30D2);
    assert_eq!(rd(&m, FMC_BTR1), 0x0FFF_FFFF);
}
