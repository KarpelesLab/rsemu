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
//!   them.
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

/// The board running `image` from the start of flash, and the far end of
/// USART2, the console.
fn boot(image: &[u8]) -> (Machine, Arc<CharPort>) {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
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

    // What has no class is not mapped, so firmware that needs it finds out:
    // ADC1, CAN1, LPTIM1, QUADSPI, the OTG FS core and the firewall.
    for (addr, what) in [
        (0x5004_0000u64, "ADC1"),
        (0x4000_6400, "CAN1"),
        (0x4000_7C00, "LPTIM1"),
        (0xA000_1000, "QUADSPI"),
        (0x5000_0000, "USB OTG FS"),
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
    // Measured over a window, not from reset: counted from reset TIM2 comes
    // up three or four updates short in the first two milliseconds and runs
    // at the programmed rate from then on. The rate is what the wiring
    // decides.
    run_ms(&mut m, 5);
    let (ticks0, updates0) = (rd(&m, SYSTICKS), rd(&m, TIM2_UPDATES));
    assert!(ticks0 > 0 && updates0 > 0, "both handlers have run");
    run_ms(&mut m, 10);
    // The core and TIM2 both run at the reset 4 MHz: a SysTick every 4000
    // clocks is one a millisecond, and an update every 1000 counts is four.
    let ticks = rd(&m, SYSTICKS) - ticks0;
    let updates = rd(&m, TIM2_UPDATES) - updates0;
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
