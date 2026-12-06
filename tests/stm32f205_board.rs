//! The `stm32f205` board, end to end, with no corpus.
//!
//! What `cargo test` always proves about the STM32F2 board — the F4's
//! predecessor, on a Cortex-M3 — with firmware small enough to read in a doc
//! comment and the rest played from the host over the board's own bus:
//!
//! * the board realizes out of the catalog with DS6329's memory sizes for an
//!   F205RE — 512 KiB of flash, 112 + 16 KiB of SRAM, 4 KiB of backup SRAM —
//!   and RM0033's map, with no CCM RAM, no CRYP and no HASH;
//! * a bare-metal image reads `DBGMCU_IDCODE` and finds the F2's `0x411`, and
//!   `CPUID` a Cortex-M3 r2p0;
//! * an FPU instruction is a UsageFault with `UFSR.NOCP`, even after the
//!   firmware has written `CPACR` to enable CP10 and CP11;
//! * firmware prints on USART2 once `RCC_APB1ENR.USART2EN` is set;
//! * the F2's RCC and PWR reset values: no `CCMDATARAMEN`, no `VOS`;
//! * the clock tree follows the PLL from the 16 MHz HSI to 120 MHz, the
//!   F2's ceiling, with the three flash wait states RM0033 Table 3 asks for;
//! * USB OTG FS and SPI1 are placed, and deaf until RCC clocks them;
//! * in device mode, `SET_ADDRESS` completes at address zero and leaves the
//!   device at the new address whichever order firmware writes `DCFG.DAD`
//!   and arms the status stage in;
//! * a snapshot round-trips on the board.
//!
//! Every address and bit number below is `stm32f205xx.h`'s (cmsis-device-f2,
//! Apache-2.0); reset values and tables are RM0033 Rev 10's, cited where they
//! are asserted. The firmware listings are `GNU as` output with the source
//! alongside.

#![cfg(feature = "machine-stm32f205")]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32f205";

const RCC: u64 = 0x4002_3800;
const RCC_CR: u64 = RCC;
const RCC_PLLCFGR: u64 = RCC + 0x04;
const RCC_CFGR: u64 = RCC + 0x08;
const RCC_AHB1ENR: u64 = RCC + 0x30;
const RCC_AHB2ENR: u64 = RCC + 0x34;
const RCC_APB1ENR: u64 = RCC + 0x40;
const RCC_APB2ENR: u64 = RCC + 0x44;
const FLASH_ACR: u64 = 0x4002_3C00;
const PWR_CR: u64 = 0x4000_7000;
const PWR_CSR: u64 = 0x4000_7004;
const TIM2: u64 = 0x4000_0000;
const DBGMCU_IDCODE: u64 = 0xE004_2000;

/// SP at the top of SRAM2, PC = 0x08000008 | 1, then `b .`.
const IDLE: [u8; 10] = [0x00, 0x00, 0x02, 0x20, 0x09, 0x00, 0x00, 0x08, 0xfe, 0xe7];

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

#[test]
fn the_board_has_the_memory_an_f205re_has_and_nothing_an_f4_adds() {
    assert!(
        catalog::machines().iter().any(|e| e.name == BOARD),
        "`rsemu machines` lists it"
    );
    let (m, _console) = boot(&IDLE);

    // Flash: DS6329 Table 2, 512 KiB on an F205xE, at FLASH_BASE and,
    // through SYSCFG's boot alias, at zero.
    assert_eq!(rd(&m, 0x0800_0000), 0x2002_0000);
    assert_eq!(rd(&m, 0x0000_0000), 0x2002_0000, "the alias at zero");
    assert_eq!(rd(&m, 0x0000_0004), 0x0800_0009);
    assert!(
        try_rd(&m, 0x0807_FFFC).is_some(),
        "the last word of 512 KiB"
    );
    assert!(try_rd(&m, 0x0808_0000).is_none(), "and nothing past it");
    // The flash size register says the same, in KiB (RM0033 §33.2).
    let half = |addr| {
        m.space("mem")
            .unwrap()
            .read(addr, Width::U16, MemAttrs::DEFAULT)
            .unwrap()
    };
    assert_eq!(half(0x1FFF_7A22), 512, "FLASHSIZE_BASE");
    let uid: Vec<u64> = (0..3).map(|k| rd(&m, 0x1FFF_7A10 + 4 * k)).collect();
    assert_ne!(uid, vec![0, 0, 0], "UID_BASE: drawn from the seed");
    // The OTP area reads blank: 528 bytes from FLASH_OTP_BASE.
    assert_eq!(rd(&m, 0x1FFF_7800), 0xFFFF_FFFF);
    assert_eq!(rd(&m, 0x1FFF_7A0C), 0xFFFF_FFFF, "its last lock word");

    // SRAM: "(112+16)" Kbytes — SRAM1 at 0x20000000, SRAM2 abutting it at
    // SRAM2_BASE 0x2001C000, 128 KiB in one run.
    for (addr, value) in [
        (0x2000_0000u64, 0x1111_1111u64),
        (0x2001_BFFC, 0x2222_2222),
        (0x2001_C000, 0x3333_3333),
        (0x2001_FFFC, 0x4444_4444),
    ] {
        wr(&m, addr, value);
        assert_eq!(rd(&m, addr), value, "SRAM at {addr:#x}");
    }
    assert!(try_rd(&m, 0x2002_0000).is_none(), "SRAM ends at 128 KiB");
    // Backup SRAM: 4 KiB at BKPSRAM_BASE.
    wr(&m, 0x4002_4FFC, 0x5555_5555);
    assert_eq!(rd(&m, 0x4002_4FFC), 0x5555_5555);
    assert!(try_rd(&m, 0x4002_5000).is_none());

    // What an F4 has and an F2 does not: CCM data RAM at 0x10000000, and on
    // an F205 (as opposed to an F215/F217) the CRYP and HASH processors.
    // The RNG is an F205's (DS6329 Table 2).
    for (addr, what) in [
        (0x1000_0000u64, "CCM RAM"),
        (0x5006_0000, "CRYP"),
        (0x5006_0400, "HASH"),
    ] {
        assert!(try_rd(&m, addr).is_none(), "{what} at {addr:#x}");
    }
    assert!(try_rd(&m, 0x5006_0800).is_some(), "RNG_BASE");

    // DBGMCU, as the host reads it: DEV_ID 0x411 (RM0033 §32.6.1).
    assert_eq!(rd(&m, DBGMCU_IDCODE) & 0xfff, 0x411);
}

/// Reads `DBGMCU_IDCODE` and `CPUID` into the first two words of SRAM:
///
/// ```text
/// 08: 4804       ldr   r0, =0xE0042000   @ DBGMCU_IDCODE
/// 0a: 6801       ldr   r1, [r0]
/// 0c: f04f 5200  mov.w r2, #0x20000000
/// 10: 6011       str   r1, [r2]
/// 12: 4803       ldr   r0, =0xE000ED00   @ CPUID
/// 14: 6801       ldr   r1, [r0]
/// 16: 6051       str   r1, [r2, #4]
/// 18: e7fe       b     .
/// 1c: the literal pool
/// ```
const IDCODE: [u8; 36] = [
    0x00, 0x00, 0x02, 0x20, 0x09, 0x00, 0x00, 0x08, //
    0x04, 0x48, 0x01, 0x68, 0x4f, 0xf0, 0x00, 0x52, //
    0x11, 0x60, 0x03, 0x48, 0x01, 0x68, 0x51, 0x60, //
    0xfe, 0xe7, 0x00, 0x00, 0x00, 0x20, 0x04, 0xe0, //
    0x00, 0xed, 0x00, 0xe0,
];

#[test]
fn a_bare_metal_image_reads_the_f2_idcode_and_a_cortex_m3_cpuid() {
    let (mut m, _console) = boot(&IDCODE);
    run_ms(&mut m, 1);
    let idcode = rd(&m, 0x2000_0000);
    // "Bits 11:0 DEV_ID[11:0]: Device identifier … The device ID is 0x411"
    // (RM0033 §32.6.1), and the revision the board file gives.
    assert_eq!(idcode & 0xfff, 0x411, "DEV_ID, read {idcode:#x}");
    assert_eq!(idcode >> 16, 0x2001, "REV_ID: revision Y");
    // Arm, variant 2, Cortex-M3 (0xC23), revision 0: the r2p0 that RM0033
    // §32 and the header's `__CM3_REV 0x0200` name.
    assert_eq!(rd(&m, 0x2000_0004), 0x412F_C230, "CPUID");
}

/// Enables the UsageFault, writes `CPACR` to give CP10 and CP11 full access,
/// and executes `VMOV s0, r1`. The UsageFault handler stores `CFSR` and the
/// stacked PC; a HardFault would store `0xDEADDEAD` instead, and the word at
/// `+12` is only written if the `VMOV` does not fault at all.
///
/// ```text
/// 00: vectors — SP, reset 0x21, HardFault 0x81, UsageFault 0x61
/// 20: 480a       ldr   r0, =0xE000ED24   @ SHCSR
/// 22: 6801       ldr   r1, [r0]
/// 24: f441 2180  orr.w r1, r1, #0x40000  @ USGFAULTENA
/// 28: 6001       str   r1, [r0]
/// 2a: 4809       ldr   r0, =0xE000ED88   @ CPACR
/// 2c: f44f 0170  mov.w r1, #0xF00000     @ CP10, CP11: full access
/// 30: 6001       str   r1, [r0]
/// 32: f3bf 8f4f  dsb   sy
/// 36: f3bf 8f6f  isb   sy
/// 3a: 6801       ldr   r1, [r0]
/// 3c: f04f 5200  mov.w r2, #0x20000000
/// 40: 6091       str   r1, [r2, #8]      @ CPACR as it reads back
/// 42: ee00 1a10  vmov  s0, r1
/// 46: 2301       movs  r3, #1
/// 48: 60d3       str   r3, [r2, #12]
/// 4a: e7fe       b     .
/// 60: 480a       ldr   r0, =0xE000ED28   @ usage: CFSR
/// 62: 6801       ldr   r1, [r0]
/// 64: f04f 5200  mov.w r2, #0x20000000
/// 68: 6011       str   r1, [r2]
/// 6a: 9806       ldr   r0, [sp, #24]     @ the stacked PC
/// 6c: 6050       str   r0, [r2, #4]
/// 6e: e7fe       b     .
/// 80: f04f 5200  mov.w r2, #0x20000000   @ hardfault
/// 84: 4902       ldr   r1, =0xDEADDEAD
/// 86: 6011       str   r1, [r2]
/// 88: e7fe       b     .
/// ```
const NOCP: [u8; 148] = [
    0x00, 0x00, 0x02, 0x20, 0x21, 0x00, 0x00, 0x08, //
    0x00, 0x00, 0x00, 0x00, 0x81, 0x00, 0x00, 0x08, //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //
    0x61, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, //
    0x0a, 0x48, 0x01, 0x68, 0x41, 0xf4, 0x80, 0x21, //
    0x01, 0x60, 0x09, 0x48, 0x4f, 0xf4, 0x70, 0x01, //
    0x01, 0x60, 0xbf, 0xf3, 0x4f, 0x8f, 0xbf, 0xf3, //
    0x6f, 0x8f, 0x01, 0x68, 0x4f, 0xf0, 0x00, 0x52, //
    0x91, 0x60, 0x00, 0xee, 0x10, 0x1a, 0x01, 0x23, //
    0xd3, 0x60, 0xfe, 0xe7, 0x24, 0xed, 0x00, 0xe0, //
    0x88, 0xed, 0x00, 0xe0, 0x00, 0x00, 0x00, 0x00, //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //
    0x0a, 0x48, 0x01, 0x68, 0x4f, 0xf0, 0x00, 0x52, //
    0x11, 0x60, 0x06, 0x98, 0x50, 0x60, 0xfe, 0xe7, //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //
    0x4f, 0xf0, 0x00, 0x52, 0x02, 0x49, 0x11, 0x60, //
    0xfe, 0xe7, 0x00, 0x00, 0x28, 0xed, 0x00, 0xe0, //
    0xad, 0xde, 0xad, 0xde,
];

#[test]
fn an_fpu_instruction_is_a_nocp_usage_fault_on_this_core() {
    /// `CFSR.UFSR.NOCP`: "the processor has attempted to access a
    /// coprocessor" that is not there (ARMv7-M ARM, B3.2.15).
    const NOCP_BIT: u64 = 1 << (16 + 3);
    let (mut m, _console) = boot(&NOCP);
    run_ms(&mut m, 1);
    let cfsr = rd(&m, 0x2000_0000);
    assert_ne!(
        cfsr, 0xDEAD_DEAD,
        "a UsageFault, not escalated to HardFault"
    );
    assert_eq!(cfsr, NOCP_BIT, "CFSR is UFSR.NOCP and nothing else");
    assert_eq!(rd(&m, 0x2000_0004), 0x0800_0042, "taken on the VMOV");
    // A part with no FPU has CP10 and CP11 RAZ/WI in CPACR: the write that
    // would have enabled them took nothing.
    assert_eq!(rd(&m, 0x2000_0008), 0, "CPACR");
    assert_eq!(rd(&m, 0x2000_000C), 0, "nothing ran past the VMOV");
}

/// Enables USART2's clock, then prints through it:
///
/// ```text
/// 08: 4c0b       ldr   r4, =0x40023800   @ RCC
/// 0a: 2101       movs  r1, #1
/// 0c: 0449       lsls  r1, r1, #17       @ APB1ENR.USART2EN
/// 0e: 6421       str   r1, [r4, #0x40]
/// 10: 4d0a       ldr   r5, =0x40004400   @ USART2
/// 12: f242 0108  movw  r1, #0x2008       @ CR1: UE | TE
/// 16: 60e9       str   r1, [r5, #0x0c]
/// 18: a205       adr   r2, msg
/// 1a: 7813  next: ldrb r3, [r2]
/// 1c: 2b00       cmp   r3, #0
/// 1e: d006       beq   done
/// 20: 682e  wait: ldr  r6, [r5]          @ SR
/// 22: 2780       movs  r7, #0x80         @ TXE
/// 24: 423e       tst   r6, r7
/// 26: d0fb       beq   wait
/// 28: 606b       str   r3, [r5, #4]      @ DR
/// 2a: 3201       adds  r2, #1
/// 2c: e7f5       b     next
/// 2e: e7fe  done: b    done
/// 30: "F2!\n\0"  msg, then the literal pool at 0x38
/// ```
const PRINT: [u8; 64] = [
    0x00, 0x00, 0x02, 0x20, 0x09, 0x00, 0x00, 0x08, //
    0x0b, 0x4c, 0x01, 0x21, 0x49, 0x04, 0x21, 0x64, //
    0x0a, 0x4d, 0x42, 0xf2, 0x08, 0x01, 0xe9, 0x60, //
    0x05, 0xa2, 0x13, 0x78, 0x00, 0x2b, 0x06, 0xd0, //
    0x2e, 0x68, 0x80, 0x27, 0x3e, 0x42, 0xfb, 0xd0, //
    0x6b, 0x60, 0x01, 0x32, 0xf5, 0xe7, 0xfe, 0xe7, //
    0x46, 0x32, 0x21, 0x0a, 0x00, 0x00, 0x00, 0xbf, //
    0x00, 0x38, 0x02, 0x40, 0x00, 0x44, 0x00, 0x40, //
];

/// Where `str r1, [r4, #0x40]` — the clock enable — sits in [`PRINT`].
const PRINT_CLOCK_ENABLE: usize = 0x0e;

#[test]
fn firmware_prints_on_usart2_once_it_has_its_clock() {
    let (mut m, port) = boot(&PRINT);
    assert_eq!(rd(&m, RCC_APB1ENR) & 1 << 17, 0, "USART2EN is clear");
    run_ms(&mut m, 20);
    assert_eq!(String::from_utf8_lossy(&port.drain()), "F2!\n");

    // And with the RCC write replaced by a NOP, nothing comes out.
    let mut image = PRINT;
    image[PRINT_CLOCK_ENABLE..PRINT_CLOCK_ENABLE + 2].copy_from_slice(&[0x00, 0xbf]);
    let (mut m, port) = boot(&image);
    run_ms(&mut m, 20);
    assert_eq!(port.drain(), b"", "USART2 is gated off out of reset");
}

#[test]
fn rcc_and_pwr_come_up_as_an_f2s_do() {
    let (m, _console) = boot(&IDLE);
    // RCC (RM0033 §5.3): HSI on and ready, SYSCLK on it; the F4's
    // CCMDATARAMEN is not set because there is no CCM.
    assert_eq!(rd(&m, RCC_CR) & 0x3, 0x3, "HSION | HSIRDY");
    assert_eq!(rd(&m, RCC_CFGR) & 0xc, 0, "SWS = HSI");
    assert_eq!(rd(&m, RCC_PLLCFGR), 0x2400_3010);
    assert_eq!(rd(&m, RCC_AHB1ENR), 0, "AHB1ENR: Reset value: 0x0000 0000");
    assert_eq!(rd(&m, RCC + 0x84), 0x2000_3000, "PLLI2SCFGR");
    assert!(try_rd(&m, RCC + 0x8C).is_none(), "no DCKCFGR");
    // FLASH_ACR at zero wait states, as the 16 MHz HSI needs (§2.3.4).
    assert_eq!(rd(&m, FLASH_ACR), 0);
    // PWR (§4.4), once its clock is on: no VOS and no VOSRDY, where an F405
    // reads 0x4000 in both.
    wr(&m, RCC_APB1ENR, rd(&m, RCC_APB1ENR) | 1 << 28);
    assert_eq!(rd(&m, PWR_CR), 0);
    assert_eq!(rd(&m, PWR_CSR), 0);
    wr(&m, PWR_CR, 1 << 14);
    assert_eq!(rd(&m, PWR_CR), 0, "VOS is a reserved bit");
}

/// The 120 MHz configuration ST's F2 HAL examples use, in the order RM0033
/// §2.3.4 asks for it: HSE on, the PLL programmed and locked, the flash
/// latency raised to Table 3's three wait states, the prescalers, then the
/// switch. TIM2 — on APB1 at /4, so counting at twice 30 MHz — is the
/// witness that the tree moved.
#[test]
fn the_clock_tree_follows_the_pll_from_the_hsi_to_120_mhz() {
    const CNT: u64 = TIM2 + 0x24;
    let (mut m, _console) = boot(&IDLE);
    wr(&m, RCC_APB1ENR, rd(&m, RCC_APB1ENR) | 1);
    wr(&m, TIM2 + 0x2C, 0xffff_ffff); // ARR: TIM2 is a 32-bit timer
    wr(&m, TIM2, 1); // CEN
    let before = rd(&m, CNT);
    run_ms(&mut m, 2);
    let at_hsi = rd(&m, CNT) - before;
    assert!(
        (31_500..=32_500).contains(&at_hsi),
        "2 ms at 16 MHz is 32000 counts, not {at_hsi}"
    );

    // HSEON (16), then HSERDY (17).
    wr(&m, RCC_CR, rd(&m, RCC_CR) | 1 << 16);
    run_ms(&mut m, 1);
    assert_ne!(rd(&m, RCC_CR) & 1 << 17, 0, "HSERDY");
    // PLLSRC = HSE (22), M = 8, N = 240, P = /2 (00), Q = 5: 120 MHz and
    // 48 MHz from an 8 MHz crystal.
    wr(&m, RCC_PLLCFGR, 1 << 22 | 5 << 24 | 240 << 6 | 8);
    wr(&m, RCC_CR, rd(&m, RCC_CR) | 1 << 24);
    run_ms(&mut m, 1);
    assert_ne!(rd(&m, RCC_CR) & 1 << 25, 0, "PLLRDY");
    // Three wait states for 90 < HCLK ≤ 120 MHz at 2.7–3.6 V (Table 3), with
    // the prefetch and both caches, read back as the HAL reads it back.
    wr(&m, FLASH_ACR, 1 << 10 | 1 << 9 | 1 << 8 | 3);
    assert_eq!(rd(&m, FLASH_ACR) & 7, 3, "FLASH_ACR.LATENCY");
    // HPRE /1, PPRE1 /4 (101), PPRE2 /2 (100): HCLK 120, APB1 30, APB2 60 —
    // each domain at its ceiling (§5.2). SW = PLL (10); SWS follows.
    wr(&m, RCC_CFGR, 0b101 << 10 | 0b100 << 13 | 0b10);
    run_ms(&mut m, 1);
    assert_eq!(rd(&m, RCC_CFGR) >> 2 & 3, 0b10, "SWS = PLL");

    let before = rd(&m, CNT);
    run_ms(&mut m, 2);
    let at_pll = rd(&m, CNT) - before;
    assert!(
        (118_000..=122_000).contains(&at_pll),
        "2 ms at 60 MHz (APB1 at 30 MHz, timers doubled) is 120000 counts, not {at_pll}"
    );
}

#[test]
fn usb_otg_fs_and_spi1_are_placed_and_deaf_until_rcc_clocks_them() {
    const OTG_FS: u64 = 0x5000_0000;
    const GUSBCFG: u64 = OTG_FS + 0x0C;
    const GINTSTS: u64 = OTG_FS + 0x14;
    const CID: u64 = OTG_FS + 0x3C;
    const SPI1: u64 = 0x4001_3000;
    let (m, _console) = boot(&IDLE);

    // Gated: the block reads zero and drops writes.
    assert_eq!(rd(&m, CID), 0, "OTG FS before OTGFSEN");
    assert_eq!(rd(&m, SPI1 + 0x08), 0, "SPI1 before SPI1EN");

    // AHB2ENR.OTGFSEN (7): RM0033 §29.16.2, "Reset value: 0x0000 1200".
    wr(&m, RCC_AHB2ENR, rd(&m, RCC_AHB2ENR) | 1 << 7);
    assert_eq!(rd(&m, CID), 0x1200, "OTG_FS_CID");
    // FDMOD (30): forced device mode, and GINTSTS.CMOD says so.
    wr(&m, GUSBCFG, rd(&m, GUSBCFG) | 1 << 30);
    assert_eq!(rd(&m, GINTSTS) & 1, 0, "CMOD: device mode");

    // APB2ENR.SPI1EN (12): SR comes up with TXE set (RM0033 §25.5.3).
    wr(&m, RCC_APB2ENR, rd(&m, RCC_APB2ENR) | 1 << 12);
    assert_eq!(rd(&m, SPI1 + 0x08), 0x0002, "SPI1_SR: TXE");
}

/// A snapshot restores to a machine that goes on exactly as the saved one
/// does, with the F2 variants of RCC and PWR in it.
#[test]
fn a_snapshot_round_trips_on_the_board() {
    let (mut m, _console) = boot(&PRINT);
    run_ms(&mut m, 3);
    let saved = m.save().expect("a snapshot");

    let (mut restored, _console) = boot(&PRINT);
    restored.load(&saved).expect("it loads");
    assert_eq!(restored.save().expect("a snapshot"), saved);

    run_ms(&mut m, 5);
    run_ms(&mut restored, 5);
    assert_eq!(
        restored.state_hash().expect("a hash"),
        m.state_hash().expect("a hash")
    );
}

// ---------------------------------------------------------------------------
// USB OTG FS in device mode: SET_ADDRESS (rsemu #98)
// ---------------------------------------------------------------------------

mod set_address {
    use super::*;
    use rsemu::bus::usb::{ControlTransfer, DeviceAddress, UsbBus, buses, host};

    const OTG: u64 = 0x5000_0000;
    const GUSBCFG: u64 = OTG + 0x00C;
    const GINTSTS: u64 = OTG + 0x014;
    const GRXSTSP: u64 = OTG + 0x020;
    const GRXFSIZ: u64 = OTG + 0x024;
    const GNPTXFSIZ: u64 = OTG + 0x028;
    const DCFG: u64 = OTG + 0x800;
    const DCTL: u64 = OTG + 0x804;
    const DIEPCTL0: u64 = OTG + 0x900;
    const DIEPINT0: u64 = OTG + 0x908;
    const DIEPTSIZ0: u64 = OTG + 0x910;
    const DOEPCTL0: u64 = OTG + 0xB00;
    const DOEPTSIZ0: u64 = OTG + 0xB10;
    const FIFO0: u64 = OTG + 0x1000;
    /// `EPENA | CNAK`.
    const EP_ARM: u64 = 1 << 31 | 1 << 26;
    /// `DCFG.DSPD = 11b`, full speed on the internal transceiver.
    const DSPD_FULL: u64 = 3;

    /// The board, with the far end of its USB cable: the bus the machine
    /// file plugs `otgfs` into.
    fn boot_usb() -> (Machine, Arc<UsbBus>) {
        let entry = catalog::machine(BOARD).expect("this build ships the board");
        let mut options = catalog::build_options().expect("the catalog agrees with itself");
        super::engine_from_env(&mut options);
        options.realize.media.insert("firmware", IDLE.to_vec());
        let bus = buses::open(&options.realize.hosts, "usb", 1).expect("a USB bus");
        let registry = catalog::registry().expect("a registry");
        let m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
            .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
        (m, bus)
    }

    /// What a bare-metal device stack does to get on the bus (RM0033, the
    /// OTG_FS "Device initialization"), then what the host does when it sees
    /// it: reset the port and enable it.
    fn plug_in(m: &Machine, bus: &UsbBus) {
        wr(m, RCC_AHB2ENR, rd(m, RCC_AHB2ENR) | 1 << 7); // OTGFSEN
        wr(m, GUSBCFG, rd(m, GUSBCFG) | 1 << 30); // FDMOD
        wr(m, DCFG, DSPD_FULL);
        wr(m, GRXFSIZ, 128);
        wr(m, GNPTXFSIZ, 64 << 16 | 128);
        wr(m, DCTL, 0); // soft connect
        assert!(bus.connected(0), "the device is on the bus");
        bus.reset_port(0);
        bus.set_enabled(0, true);
        wr(m, GINTSTS, 1 << 12 | 1 << 13); // USBRST | ENUMDNE
        wr(m, DOEPTSIZ0, 1 << 29 | 1 << 19 | 64);
        wr(m, DOEPCTL0, EP_ARM);
    }

    /// The setup handler's reads: `GRXSTSP` and the eight bytes behind it,
    /// then the setup-complete word.
    fn take_setup(m: &Machine) -> [u8; 8] {
        let status = rd(m, GRXSTSP);
        assert_eq!(status >> 17 & 0xf, 0b0110, "PKTSTS: SETUP data");
        let mut bytes = [0u8; 8];
        bytes[..4].copy_from_slice(&(rd(m, FIFO0) as u32).to_le_bytes());
        bytes[4..].copy_from_slice(&(rd(m, FIFO0) as u32).to_le_bytes());
        assert_eq!(rd(m, GRXSTSP) >> 17 & 0xf, 0b0100, "setup complete");
        bytes
    }

    /// The zero-length status `IN` on endpoint zero.
    fn arm_status_in(m: &Machine) {
        wr(m, DIEPTSIZ0, 1 << 19);
        wr(m, DIEPCTL0, EP_ARM);
    }

    fn step_until_done(bus: &UsbBus, xfer: &mut ControlTransfer) {
        for _ in 0..8 {
            if xfer.step(bus, DeviceAddress::DEFAULT, 64).is_finished() {
                return;
            }
        }
        panic!("the transfer never finished: {xfer:?}");
    }

    #[test]
    fn set_address_completes_at_address_zero_when_dad_is_written_first() {
        // RM0033's OTG_FS device programming model, "Endpoint initialization
        // on SetAddress command": "1. Program the OTG_FS_DCFG register with
        // the device address received in the SetAddress command. 2. Program
        // the core to send out a status IN packet."
        let (m, bus) = boot_usb();
        plug_in(&m, &bus);
        let mut xfer = ControlTransfer::host_to_device(host::set_address(DeviceAddress(5)), &[]);
        assert!(!xfer.step(&bus, DeviceAddress::DEFAULT, 64).is_finished());
        assert_eq!(take_setup(&m), [0x00, 0x05, 5, 0, 0, 0, 0, 0]);
        wr(&m, DCFG, DSPD_FULL | 5 << 4);
        arm_status_in(&m);

        step_until_done(&bus, &mut xfer);
        assert_eq!(xfer.failure(), None, "the status stage reached the device");
        assert!(
            bus.find(DeviceAddress(5)).is_some(),
            "the device is at five"
        );
        assert!(bus.find(DeviceAddress::DEFAULT).is_none());

        // A bus reset returns it to zero.
        bus.reset_port(0);
        bus.set_enabled(0, true);
        assert!(bus.find(DeviceAddress::DEFAULT).is_some());
        assert!(bus.find(DeviceAddress(5)).is_none());
    }

    #[test]
    fn set_address_also_ends_at_five_when_dad_is_written_after_the_status_stage() {
        let (m, bus) = boot_usb();
        plug_in(&m, &bus);
        let mut xfer = ControlTransfer::host_to_device(host::set_address(DeviceAddress(5)), &[]);
        assert!(!xfer.step(&bus, DeviceAddress::DEFAULT, 64).is_finished());
        let _ = take_setup(&m);
        arm_status_in(&m);
        step_until_done(&bus, &mut xfer);
        assert_eq!(xfer.failure(), None);
        // `DAD` from the status stage's `XFRC` interrupt.
        assert_ne!(rd(&m, DIEPINT0) & 1, 0, "DIEPINT0.XFRC");
        wr(&m, DCFG, DSPD_FULL | 5 << 4);
        assert!(bus.find(DeviceAddress(5)).is_some());
        assert!(bus.find(DeviceAddress::DEFAULT).is_none());
    }
}

/// Issue #94: the option bytes answer at 0x1FFFC000 (RM0033 §2.3.3 Table 2;
/// the layout is RM0090 Table 16's, the F405's interface being the F2's),
/// and follow an `OPTCR` program the way the Trezor Model One boot loader
/// makes one — `RDP` to level 2, sectors 0 and 1 write-protected.
#[test]
fn the_option_bytes_read_at_0x1fffc000_and_follow_an_optcr_program() {
    const OPTKEYR: u64 = FLASH_ACR + 0x08;
    const SR: u64 = FLASH_ACR + 0x0C;
    const OPTCR: u64 = FLASH_ACR + 0x14;
    let (mut m, _console) = boot(&IDLE);

    // RDP level 0 and the factory user byte — `OPTCR`'s reset value
    // 0x0FFFAAED, with the bits Table 16 marks "not used" (4, 1:0) set —
    // then every sector's nWRP under "0xF: Not used".
    assert_eq!(rd(&m, 0x1FFF_C000) & 0xFFFF, 0xAAFF);
    assert_eq!(rd(&m, 0x1FFF_C008) & 0xFFFF, 0xFFFF);
    assert!(try_rd(&m, 0x1FFE_C000).is_none(), "an F2 has one bank");

    wr(&m, OPTKEYR, 0x0819_2A3B);
    wr(&m, OPTKEYR, 0x4C5D_6E7F);
    let optcr = (rd(&m, OPTCR) & !0x0FFF_FF00) | 0xFFC << 16 | 0xCC << 8;
    wr(&m, OPTCR, optcr | 1 << 1); // OPTSTRT
    run_ms(&mut m, 1);
    assert_eq!(rd(&m, SR) & 1 << 16, 0, "BSY has cleared");
    assert_eq!(rd(&m, 0x1FFF_C000) >> 8 & 0xFF, 0xCC, "RDP");
    assert_eq!(rd(&m, 0x1FFF_C008) & 0xFFFF, 0xFFFC, "nWRP");

    // Read-only: a store changes nothing.
    wr(&m, 0x1FFF_C000, 0xAAFF);
    assert_eq!(rd(&m, 0x1FFF_C000) >> 8 & 0xFF, 0xCC);
}

/// The OTP area (RM0033 §2.3.3) programs through the flash interface's `PG`.
#[test]
fn the_otp_area_programs_through_the_flash_interface() {
    const KEYR: u64 = FLASH_ACR + 0x04;
    const CR: u64 = FLASH_ACR + 0x10;
    let (mut m, _console) = boot(&IDLE);
    wr(&m, 0x1FFF_7800, 0);
    assert_eq!(rd(&m, 0x1FFF_7800), 0xFFFF_FFFF, "not without PG");

    wr(&m, KEYR, 0x4567_0123);
    wr(&m, KEYR, 0xCDEF_89AB);
    wr(&m, CR, 1 | 0b10 << 8); // PG, PSIZE x32
    wr(&m, 0x1FFF_7800, 0x5A5A_1234);
    run_ms(&mut m, 1);
    assert_eq!(rd(&m, 0x1FFF_7800), 0x5A5A_1234);
}

// ---------------------------------------------------------------------------
// The flash stall (RM0033 §2.3, RM0090 §3.5)
// ---------------------------------------------------------------------------

/// The program time the stall tests give `eflash`, in core cycles: long
/// enough that no instruction sequence below could hide it.
const PROGRAM_TIME: u32 = 4000;

/// Core cycles to `eflash` ticks. `eflash` counts the 8 MHz HSE (the rate
/// its `clock-hz` names), and the core runs from the 16 MHz HSI out of
/// reset: two cycles a tick.
fn hse_ticks(cycles: u32) -> u32 {
    cycles / 2
}

/// The board with `eflash` given `extra` properties, running `image`.
fn boot_with_flash(image: &[u8], extra: &str) -> Machine {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let anchor = "    size    = flash\n    image   = \"firmware\"\n";
    assert!(
        entry.source.contains(anchor),
        "eflash moved in the machine file"
    );
    let source = entry
        .source
        .replacen(anchor, &format!("{anchor}{extra}\n"), 1);
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    engine_from_env(&mut options);
    options.realize.media.insert("firmware", image.to_vec());
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, &source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"))
}

/// `MOVW Rd, #imm16` then `MOVT Rd, #imm16` (DDI 0403 A7.7.76, A7.7.79,
/// encoding T3 and T1): a 32-bit constant into a register.
fn mov32(code: &mut Vec<u16>, d: u16, value: u32) {
    for (half, top) in [(value as u16, 0), ((value >> 16) as u16, 0x0080)] {
        let i = (half >> 11) & 1;
        let imm4 = (half >> 12) & 0xf;
        let imm3 = (half >> 8) & 7;
        let imm8 = half & 0xff;
        code.push(0xf240 | top | (i << 10) | imm4);
        code.push((imm3 << 12) | (d << 8) | imm8);
    }
}

/// `STR Rt, [Rn, #imm]` and `LDR Rt, [Rn, #imm]`, encoding T1 (A7.7.158,
/// A7.7.42): low registers, a word offset under 128.
const fn str_imm(t: u16, n: u16, imm: u16) -> u16 {
    0x6000 | ((imm / 4) << 6) | (n << 3) | t
}
const fn ldr_imm(t: u16, n: u16, imm: u16) -> u16 {
    0x6800 | ((imm / 4) << 6) | (n << 3) | t
}

/// The vector table, `code` at `0x0800_0008`, and the rest of sector 0.
fn image_of(code: &[u16]) -> Vec<u8> {
    let mut image = IDLE[..8].to_vec();
    for half in code {
        image.extend_from_slice(&half.to_le_bytes());
    }
    image
}

const FLASH_KEYR: u32 = 0x4002_3C04;
const FLASH_SR: u64 = 0x4002_3C0C;
const FLASH_CR: u32 = 0x4002_3C10;
/// Where the firmware leaves what it measured.
const RESULTS: u32 = 0x2000_0000;

/// Unlock the interface and enable `DWT_CYCCNT`; `r0` = `FLASH_KEYR`, `r2` =
/// `DWT_CTRL` afterwards.
fn prologue(code: &mut Vec<u16>) {
    mov32(code, 0, FLASH_KEYR);
    mov32(code, 1, 0x4567_0123);
    code.push(str_imm(1, 0, 0));
    mov32(code, 1, 0xCDEF_89AB);
    code.push(str_imm(1, 0, 0));
    // `DEMCR.TRCENA` (DDI 0403 C1.6.5), then `DWT_CTRL.CYCCNTENA`.
    mov32(code, 2, 0xE000_EDFC);
    mov32(code, 3, 1 << 24);
    code.push(str_imm(3, 2, 0));
    mov32(code, 2, 0xE000_1000);
    code.push(0x2301); // movs r3, #1
    code.push(str_imm(3, 2, 0));
}

#[test]
fn a_word_programmed_and_the_next_stored_at_once_both_land_and_the_core_waits() {
    // What Trezor One 1.6.2–1.9.3 do: `PG`, a word, the next word without
    // polling `BSY`, then read back. The second store is an access to the
    // flash while the first program runs, so it stalls until that program
    // ends (RM0033 §2.3) — the core's cycle count says so — and then
    // programs, with no `PGSERR`.
    let mut code = Vec::new();
    prologue(&mut code);
    mov32(&mut code, 1, 1 | 0b10 << 8); // PG, PSIZE x32
    mov32(&mut code, 0, FLASH_CR);
    code.push(str_imm(1, 0, 0));
    mov32(&mut code, 4, 0x0800_4000);
    mov32(&mut code, 5, 0x1234_5678);
    mov32(&mut code, 6, 0x9ABC_DEF0);
    code.push(ldr_imm(7, 2, 4)); // CYCCNT before
    code.push(str_imm(5, 4, 0));
    code.push(str_imm(6, 4, 4));
    code.push(ldr_imm(1, 4, 0)); // read back at once
    code.push(ldr_imm(3, 2, 4)); // CYCCNT after
    mov32(&mut code, 6, RESULTS);
    code.push(str_imm(7, 6, 0));
    code.push(str_imm(3, 6, 4));
    code.push(str_imm(1, 6, 8));
    code.push(0xe7fe); // b .

    let mut m = boot_with_flash(
        &image_of(&code),
        &format!("    program-time = {}", hse_ticks(PROGRAM_TIME)),
    );
    run_ms(&mut m, 2);
    let before = rd(&m, u64::from(RESULTS));
    let after = rd(&m, u64::from(RESULTS) + 4);
    assert_eq!(rd(&m, u64::from(RESULTS) + 8), 0x1234_5678, "the read-back");
    assert!(
        after.wrapping_sub(before) & 0xffff_ffff >= u64::from(PROGRAM_TIME),
        "the core did not wait for the first program: {} cycles",
        after.wrapping_sub(before) & 0xffff_ffff
    );
    assert_eq!(rd(&m, 0x0800_4000), 0x1234_5678);
    assert_eq!(rd(&m, 0x0800_4004), 0x9ABC_DEF0);
    let sr = rd(&m, FLASH_SR);
    assert_eq!(sr & 0xf3, 0x01, "EOP and no error: SR = {sr:#x}");
}

#[test]
fn a_guarded_read_of_a_sector_being_erased_waits_and_sees_it_erased() {
    // With a read side the device sees (`read-guard`), a load from the sector
    // under erase is held until the erase ends, and reads ones.
    const ERASE_TIME: u32 = 20_000;
    let mut code = Vec::new();
    prologue(&mut code);
    mov32(&mut code, 4, 0x0800_4000);
    mov32(&mut code, 0, FLASH_CR);
    // SER, SNB = 1, PSIZE x32, then STRT.
    mov32(&mut code, 1, 1 << 1 | 1 << 3 | 0b10 << 8);
    code.push(str_imm(1, 0, 0));
    mov32(&mut code, 1, 1 << 16 | 1 << 1 | 1 << 3 | 0b10 << 8);
    code.push(ldr_imm(7, 2, 4)); // CYCCNT before
    code.push(str_imm(1, 0, 0));
    code.push(ldr_imm(1, 4, 0)); // a load from the sector
    code.push(ldr_imm(3, 2, 4)); // CYCCNT after
    mov32(&mut code, 6, RESULTS);
    code.push(str_imm(7, 6, 0));
    code.push(str_imm(3, 6, 4));
    code.push(str_imm(1, 6, 8));
    code.push(0xe7fe); // b .

    let mut image = image_of(&code);
    image.resize(0x4000, 0xff);
    image.extend_from_slice(&[0u8; 16]);
    let mut m = boot_with_flash(
        &image,
        &format!(
            "    read-guard = true\n    erase-time = {}",
            hse_ticks(ERASE_TIME)
        ),
    );
    run_ms(&mut m, 2);
    let before = rd(&m, u64::from(RESULTS));
    let after = rd(&m, u64::from(RESULTS) + 4);
    assert_eq!(
        rd(&m, u64::from(RESULTS) + 8),
        0xffff_ffff,
        "post-erase content"
    );
    assert!(
        after.wrapping_sub(before) & 0xffff_ffff >= u64::from(ERASE_TIME),
        "the load did not wait for the erase: {} cycles",
        after.wrapping_sub(before) & 0xffff_ffff
    );
    assert_eq!(rd(&m, FLASH_SR) & 0xf3, 0x01);
}
