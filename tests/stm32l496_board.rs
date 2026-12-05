//! The `stm32l496` board, end to end, with no corpus.
//!
//! What `cargo test` always proves about the L49x half of RM0351, beyond what
//! `tests/stm32l4_board.rs` proves of the generator's other output:
//!
//! * the board realizes out of the catalog with RM0351's Table 2 map — SRAM1
//!   256 KiB, SRAM2 64 KiB at 0x10000000 *and* straight after SRAM1, the
//!   blocks the L47x lacks at their addresses, and the reset values the
//!   manual gives the L49x where it gives two;
//! * a bare-metal image reads `DBGMCU_IDCODE` 0x461, writes and reads back
//!   the last word of SRAM1 and of SRAM2, and takes a BusFault just past
//!   each of SRAM2's two windows, with `BFAR` saying where;
//! * the firewall is in the core's bus path and enforced on real code: a
//!   routine entered through its call gate reads the protected data and
//!   returns, and the same read from outside resets the chip with
//!   `RCC_CSR.FWRSTF` set;
//! * the HSI48 answers its ready bit, and the CRS and ADC1-3 are placed.
//!
//! Every address and bit number below is `stm32l496xx.h`'s (cmsis-device-l4
//! v1.7.5, Apache-2.0); reset values and tables are RM0351 Rev 11's, cited
//! where they are asserted. The firmware listings are `GNU as` output with
//! the source alongside.

#![cfg(feature = "machine-stm32l496")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32l496";

const RCC: u64 = 0x4002_1000;
const RCC_CSR: u64 = RCC + 0x94;
const RCC_CRRCR: u64 = RCC + 0x98;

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

/// SP, PC = 0x08000008 | 1, then `b .`.
const IDLE: [u8; 10] = [0x00, 0x00, 0x04, 0x20, 0x09, 0x00, 0x00, 0x08, 0xfe, 0xe7];

fn boot(image: &[u8]) -> Machine {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    engine_from_env(&mut options);
    options.realize.media.insert("firmware", image.to_vec());
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"))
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
fn the_board_realizes_with_the_l49x_memory_map() {
    assert!(
        catalog::machines().iter().any(|e| e.name == BOARD),
        "`rsemu machines` lists it"
    );
    let m = boot(&IDLE);
    // The core and the DMA controllers see the map through the firewall.
    assert!(m.space("cpubus").is_some());
    assert!(m.space("dmabus").is_some());

    assert_eq!(rd(&m, 0x0000_0000), 0x2004_0000, "the alias at zero");
    assert!(try_rd(&m, 0x080F_FFFC).is_some(), "FLASH_END is 0x080FFFFF");
    assert!(try_rd(&m, 0x0810_0000).is_none());

    // SRAM1 is 256 KiB (DS11585 §3.5), SRAM2 64 KiB at SRAM2_BASE and again
    // at 0x20040000: "On STM32L49x/L4Ax devices, the SRAM2 is aliased at
    // address 0x2004 0000, offering a continuous address space with the
    // SRAM1" (RM0351 §2.4).
    wr(&m, 0x2003_FFFC, 0x1234_5678);
    assert_eq!(rd(&m, 0x2003_FFFC), 0x1234_5678);
    wr(&m, 0x1000_0000, 0xfeed_f00d);
    assert_eq!(rd(&m, 0x2004_0000), 0xfeed_f00d, "one SRAM2, two windows");
    wr(&m, 0x2004_FFFC, 0x0bad_cafe);
    assert_eq!(rd(&m, 0x1000_FFFC), 0x0bad_cafe);
    assert!(try_rd(&m, 0x1001_0000).is_none(), "SRAM2 ends at 64 KiB");
    assert!(try_rd(&m, 0x2005_0000).is_none(), "and so does its alias");

    // The signature: 1 MiB, LQFP64 (RM0351 §49.3: "00000: LQFP64").
    let half = m
        .space("mem")
        .unwrap()
        .read(0x1FFF_75E0, Width::U16, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(half, 1024, "FLASHSIZE_BASE, in KiB");
    assert_eq!(rd(&m, 0x1FFF_7500) & 0x1f, 0, "PACKAGE_BASE: LQFP64");

    // DEV_ID "0x461 for STM32L49x/L4Ax devices", REV_ID "0x2000: Rev B"
    // (RM0351 §48.6.1).
    assert_eq!(rd(&m, 0xE004_2000), 0x2000_0461);

    // The L49x's reset values where RM0351 gives two: EXTI_IMR2 "0x0000 0187
    // for STM32L49x/L4Ax devices" (§14.5.7), RCC_APB1ENR1 "0x0000 0400"
    // (§6.4.19) and RCC_AHB2SMENR "0x0007 73FF" (§6.4.23).
    assert_eq!(rd(&m, 0x4001_0420), 0x187, "EXTI_IMR2");
    assert_eq!(rd(&m, RCC + 0x58), 0x400, "APB1ENR1: RTCAPBEN");
    assert_eq!(rd(&m, RCC + 0x6C), 0x0007_73FF, "AHB2SMENR");
    // GPIOI's MODER: "0x00FF FFFF (for port I)" (§8.5.1) — and port H is a
    // whole port on this line.
    wr(&m, RCC + 0x4C, 0x180); // AHB2ENR: GPIOHEN | GPIOIEN
    assert_eq!(rd(&m, 0x4800_2000), 0x00FF_FFFF, "GPIOI_MODER");
    assert_eq!(rd(&m, 0x4800_1C00), 0xFFFF_FFFF, "GPIOH_MODER");

    // What the L47x lacks and the class tree has: I2C4 (once APB1ENR2.I2C4EN
    // clocks it, its TIMINGR takes a value) and the firewall's registers.
    wr(&m, RCC + 0x5C, 1 << 1);
    wr(&m, 0x4000_8410, 0x1090_9CEC);
    assert_eq!(rd(&m, 0x4000_8410), 0x1090_9CEC, "I2C4_TIMINGR");
    assert!(try_rd(&m, 0x4001_1C20).is_some(), "FW_CR");

    // And what it lacks and the tree does not: CAN2, DMA2D and DCMI.
    for (addr, what) in [
        (0x4000_6800u64, "CAN2"),
        (0x4002_B000, "DMA2D"),
        (0x5005_0000, "DCMI"),
    ] {
        assert!(try_rd(&m, addr).is_none(), "{what} at {addr:#x}");
    }
}

/// Reads its IDCODE, writes and reads back the last word of SRAM1 and of
/// SRAM2, and loads from just past SRAM2 and just past SRAM2's alias — the
/// two words past what this die has. The HardFault handler counts each fault,
/// keeps `BFAR`, and steps over the 16-bit load. Results at 0x20000000:
/// IDCODE, the two words read back, the fault count, the two `BFAR`s.
///
/// ```text
/// 00: 20040000 08000011 08000011 08000039     SP, reset, NMI, HardFault
/// 10: f04f 5700  mov.w r7, #0x20000000        @ results
/// 14: 480e       ldr   r0, =0xE0042000        @ DBGMCU_IDCODE
/// 16: 6801       ldr   r1, [r0]
/// 18: 6039       str   r1, [r7, #0]
/// 1a: 480e       ldr   r0, =0x2003FFFC        @ SRAM1's last word
/// 1c: 490e       ldr   r1, =0x11223344
/// 1e: 6001       str   r1, [r0]
/// 20: 6802       ldr   r2, [r0]
/// 22: 607a       str   r2, [r7, #4]
/// 24: 480d       ldr   r0, =0x1000FFFC        @ SRAM2's last word
/// 26: 490e       ldr   r1, =0x55667788
/// 28: 6001       str   r1, [r0]
/// 2a: 6802       ldr   r2, [r0]
/// 2c: 60ba       str   r2, [r7, #8]
/// 2e: 480d       ldr   r0, =0x10010000        @ just past SRAM2: faults
/// 30: 6802       ldr   r2, [r0]
/// 32: 480d       ldr   r0, =0x20050000        @ just past its alias: faults
/// 34: 6802       ldr   r2, [r0]
/// 36: e7fe  done: b    done
/// 38: 480c  hardfault: ldr r0, =0xE000ED38    @ BFAR
/// 3a: 6801       ldr   r1, [r0]
/// 3c: 68fa       ldr   r2, [r7, #12]          @ the fault count
/// 3e: 3201       adds  r2, #1
/// 40: 60fa       str   r2, [r7, #12]
/// 42: 0093       lsls  r3, r2, #2
/// 44: 330c       adds  r3, #12
/// 46: 50f9       str   r1, [r7, r3]           @ +16, +20
/// 48: 9806       ldr   r0, [sp, #24]          @ the stacked PC
/// 4a: 3002       adds  r0, #2                 @ past the 16-bit load
/// 4c: 9006       str   r0, [sp, #24]
/// 4e: 4770       bx    lr
/// 50: the literal pool
/// ```
const MEMORY: [u8; 112] = [
    0x00, 0x00, 0x04, 0x20, 0x11, 0x00, 0x00, 0x08, 0x11, 0x00, 0x00, 0x08, //
    0x39, 0x00, 0x00, 0x08, 0x4f, 0xf0, 0x00, 0x57, 0x0e, 0x48, 0x01, 0x68, //
    0x39, 0x60, 0x0e, 0x48, 0x0e, 0x49, 0x01, 0x60, 0x02, 0x68, 0x7a, 0x60, //
    0x0d, 0x48, 0x0e, 0x49, 0x01, 0x60, 0x02, 0x68, 0xba, 0x60, 0x0d, 0x48, //
    0x02, 0x68, 0x0d, 0x48, 0x02, 0x68, 0xfe, 0xe7, 0x0c, 0x48, 0x01, 0x68, //
    0xfa, 0x68, 0x01, 0x32, 0xfa, 0x60, 0x93, 0x00, 0x0c, 0x33, 0xf9, 0x50, //
    0x06, 0x98, 0x02, 0x30, 0x06, 0x90, 0x70, 0x47, 0x00, 0x20, 0x04, 0xe0, //
    0xfc, 0xff, 0x03, 0x20, 0x44, 0x33, 0x22, 0x11, 0xfc, 0xff, 0x00, 0x10, //
    0x88, 0x77, 0x66, 0x55, 0x00, 0x00, 0x01, 0x10, 0x00, 0x00, 0x05, 0x20, //
    0x38, 0xed, 0x00, 0xe0,
];

#[test]
fn a_bare_metal_image_reads_idcode_0x461_and_faults_just_past_the_srams() {
    let mut m = boot(&MEMORY);
    run_ms(&mut m, 1);
    let at = |off: u64| rd(&m, 0x2000_0000 + off);
    assert_eq!(at(0) & 0xfff, 0x461, "DBGMCU_IDCODE.DEV_ID");
    assert_eq!(at(4), 0x1122_3344, "SRAM1's last word, 0x2003FFFC");
    assert_eq!(at(8), 0x5566_7788, "SRAM2's last word, 0x1000FFFC");
    assert_eq!(at(12), 2, "two faults, one past each of SRAM2's windows");
    assert_eq!(at(16), 0x1001_0000, "BFAR: just past SRAM2");
    assert_eq!(at(20), 0x2005_0000, "BFAR: just past its alias");
}

/// A bootloader's use of the firewall, in miniature: program the code segment
/// (0x08001000, 256 bytes) and the non-volatile data segment (0x08002000,
/// 256 bytes) with `FWEN` clocking the block, clear `SYSCFG_CFGR1.FWDIS`,
/// call the protected routine through its gate at `CSSA + 4`, and keep what
/// it returns; then read the protected data from outside, which resets the
/// chip. The phase lives in SRAM2, which a system reset keeps, and the second
/// boot keeps `RCC_CSR`. Results at 0x10000000: the phase, the word the
/// routine read, a word never written, `RCC_CSR` after the reset.
///
/// ```text
/// 0000: 20040000 08000011 08000011 08000063   SP, reset, NMI, HardFault
/// 0010: f04f 5780  mov.w r7, #0x10000000      @ results, in SRAM2
/// 0014: 6838       ldr   r0, [r7, #0]         @ the phase
/// 0016: 2802       cmp   r0, #2
/// 0018: d01d       beq   after
/// 001a: 4c12       ldr   r4, =0x40021000      @ RCC
/// 001c: 2181       movs  r1, #0x81            @ APB2ENR: FWEN | SYSCFGEN
/// 001e: 6621       str   r1, [r4, #0x60]
/// 0020: 4d11       ldr   r5, =0x40011C00      @ FIREWALL
/// 0022: f44f 5180  mov.w r1, #0x1000
/// 0026: 6029       str   r1, [r5, #0x00]      @ CSSA
/// 0028: f45f 7180  movs.w r1, #0x100
/// 002c: 6069       str   r1, [r5, #0x04]      @ CSL
/// 002e: f44f 5100  mov.w r1, #0x2000
/// 0032: 60a9       str   r1, [r5, #0x08]      @ NVDSSA
/// 0034: f45f 7180  movs.w r1, #0x100
/// 0038: 60e9       str   r1, [r5, #0x0c]      @ NVDSL
/// 003a: 4e0c       ldr   r6, =0x40010004      @ SYSCFG_CFGR1
/// 003c: 2100       movs  r1, #0
/// 003e: 6031       str   r1, [r6]             @ FWDIS = 0
/// 0040: 2001       movs  r0, #1
/// 0042: 6038       str   r0, [r7, #0]         @ phase 1
/// 0044: 4b0a       ldr   r3, =0x08001005      @ the gate, CSSA + 4
/// 0046: 4798       blx   r3
/// 0048: 6078       str   r0, [r7, #4]
/// 004a: 2002       movs  r0, #2
/// 004c: 6038       str   r0, [r7, #0]         @ phase 2
/// 004e: 4809       ldr   r0, =0x08002000      @ the protected data
/// 0050: 6801       ldr   r1, [r0]             @ from outside: a reset
/// 0052: 60b9       str   r1, [r7, #8]
/// 0054: e7fe hang: b     hang
/// 0056: 4c03 after: ldr  r4, =0x40021000
/// 0058: f8d4 1094  ldr.w r1, [r4, #0x94]      @ RCC_CSR
/// 005c: 60f9       str   r1, [r7, #12]
/// 005e: 2003       movs  r0, #3
/// 0060: 6038       str   r0, [r7, #0]         @ phase 3
/// 0062: e7fe fault: b    fault                @ also the HardFault handler
/// 0064: the literal pool
///
/// 1000: bf00 bf00  nop; nop                   @ the dummy word
/// 1004: bf00 bf00  nop; nop                   @ the gate's second word
/// 1008: bf00 bf00  nop; nop                   @ its third: open
/// 100c: 4902       ldr   r1, =0x08002000
/// 100e: 6808       ldr   r0, [r1]             @ the protected data
/// 1010: 4902       ldr   r1, =0x40011C20      @ FW_CR
/// 1012: 2201       movs  r2, #1
/// 1014: 600a       str   r2, [r1]             @ FPA
/// 1016: 4770       bx    lr                   @ the fetch outside closes it
/// 1018: the literal pool
///
/// 2000: c0ffee42                              @ the protected data
/// ```
const CALLER: [u8; 0x78] = [
    0x00, 0x00, 0x04, 0x20, 0x11, 0x00, 0x00, 0x08, 0x11, 0x00, 0x00, 0x08, //
    0x63, 0x00, 0x00, 0x08, 0x4f, 0xf0, 0x80, 0x57, 0x38, 0x68, 0x02, 0x28, //
    0x1d, 0xd0, 0x12, 0x4c, 0x81, 0x21, 0x21, 0x66, 0x11, 0x4d, 0x4f, 0xf4, //
    0x80, 0x51, 0x29, 0x60, 0x5f, 0xf4, 0x80, 0x71, 0x69, 0x60, 0x4f, 0xf4, //
    0x00, 0x51, 0xa9, 0x60, 0x5f, 0xf4, 0x80, 0x71, 0xe9, 0x60, 0x0c, 0x4e, //
    0x00, 0x21, 0x31, 0x60, 0x01, 0x20, 0x38, 0x60, 0x0a, 0x4b, 0x98, 0x47, //
    0x78, 0x60, 0x02, 0x20, 0x38, 0x60, 0x09, 0x48, 0x01, 0x68, 0xb9, 0x60, //
    0xfe, 0xe7, 0x03, 0x4c, 0xd4, 0xf8, 0x94, 0x10, 0xf9, 0x60, 0x03, 0x20, //
    0x38, 0x60, 0xfe, 0xe7, 0x00, 0x10, 0x02, 0x40, 0x00, 0x1c, 0x01, 0x40, //
    0x04, 0x00, 0x01, 0x40, 0x05, 0x10, 0x00, 0x08, 0x00, 0x20, 0x00, 0x08, //
];

/// The protected routine, at 0x08001000.
const PROTECTED: [u8; 0x20] = [
    0x00, 0xbf, 0x00, 0xbf, 0x00, 0xbf, 0x00, 0xbf, 0x00, 0xbf, 0x00, 0xbf, //
    0x02, 0x49, 0x08, 0x68, 0x02, 0x49, 0x01, 0x22, 0x0a, 0x60, 0x70, 0x47, //
    0x00, 0x20, 0x00, 0x08, 0x20, 0x1c, 0x01, 0x40,
];

/// `RCC_CSR.FWRSTF` (RM0351 §6.4.30).
const FWRSTF: u64 = 1 << 24;

#[test]
fn the_firewall_lets_the_call_gate_in_and_resets_a_read_from_outside() {
    let mut image = vec![0u8; 0x2004];
    image[..CALLER.len()].copy_from_slice(&CALLER);
    image[0x1000..0x1000 + PROTECTED.len()].copy_from_slice(&PROTECTED);
    image[0x2000..].copy_from_slice(&0xc0ff_ee42u32.to_le_bytes());
    let mut m = boot(&image);
    run_ms(&mut m, 2);

    let at = |off: u64| rd(&m, 0x1000_0000 + off);
    assert_eq!(
        at(4),
        0xc0ff_ee42,
        "the routine entered through CSSA + 4 read the protected data"
    );
    assert_eq!(at(8), 0, "the read from outside never completed");
    assert_eq!(at(0), 3, "the chip came back up and took the second path");
    assert_ne!(
        at(12) & FWRSTF,
        0,
        "and RCC_CSR says the firewall reset it: {:#x}",
        at(12)
    );
    // The reset put the firewall back to sleep: FWDIS is set again, as the
    // block reads once SYSCFGEN — cleared by the same reset — clocks it.
    wr(&m, RCC + 0x60, 1);
    assert_eq!(rd(&m, 0x4001_0004) & 1, 1, "SYSCFG_CFGR1.FWDIS");
}

#[test]
fn the_hsi48_comes_ready_when_it_is_switched_on() {
    // RM0351 §6.4.31: CRRCR.HSI48ON at bit 0, HSI48RDY at bit 1, "present on
    // L496/L4A6 devices only".
    let mut m = boot(&IDLE);
    assert_eq!(rd(&m, RCC_CRRCR) & 3, 0);
    wr(&m, RCC_CRRCR, 1);
    run_ms(&mut m, 1);
    assert_eq!(rd(&m, RCC_CRRCR) & 3, 3);
    // And the reset flags are an L4's, FWRSTF among them, all clear of it.
    assert_eq!(rd(&m, RCC_CSR) & FWRSTF, 0);
}

#[test]
fn the_crs_and_the_three_adcs_answer_once_clocked() {
    const RCC_AHB2ENR: u64 = RCC + 0x4c;
    const RCC_APB1ENR1: u64 = RCC + 0x58;
    const CRS: u64 = 0x4000_6000;
    const ADC1: u64 = 0x5004_0000;
    let m = boot(&IDLE);
    // RCC_APB1ENR1.CRSEN, bit 24; RCC_AHB2ENR.ADCEN, bit 13.
    wr(&m, RCC_APB1ENR1, rd(&m, RCC_APB1ENR1) | 1 << 24);
    wr(&m, RCC_AHB2ENR, rd(&m, RCC_AHB2ENR) | 1 << 13);
    // CRS_CFGR out of reset: SYNCSRC = USB SOF, FELIM 0x22, RELOAD 0xBB7F.
    assert_eq!(rd(&m, CRS + 0x04), 0x2022_bb7f);
    // CR.SWSYNC: the expected sync arrives on time (ISR.SYNCOKF | ESYNCF).
    wr(&m, CRS, rd(&m, CRS) | 1 << 7);
    assert_eq!(rd(&m, CRS + 0x08) & 0xf, 0x9);
    // ADC_CR resets to DEEPPWD in all three files (ADC1, +0x100, +0x200).
    for n in 0..3 {
        assert_eq!(rd(&m, ADC1 + 0x100 * n + 0x08), 0x2000_0000, "ADC{}", n + 1);
    }
}

/// Issue #97: both option-byte areas (RM0351 §3.4.1 Tables 12 and 13) read
/// each stored option word followed by its complement, to a guest and to a
/// debugger alike, and follow an option program and `OBL_LAUNCH`; the 28 KiB
/// system memory (Table 8) reads its fill without a fault and ignores writes.
/// What the Coldcard Mk3 boot loader hashes on every boot.
#[test]
fn the_option_bytes_and_the_system_memory_read_as_a_boot_loader_hashes_them() {
    const FLASH: u64 = 0x4002_2000;
    const KEYR: u64 = FLASH + 0x08;
    const OPTKEYR: u64 = FLASH + 0x0C;
    const CR: u64 = FLASH + 0x14;
    const OPTR: u64 = FLASH + 0x20;
    const NBOOT0: u64 = 1 << 27;
    let mut m = boot(&IDLE);
    let space = m.space("mem").expect("the memory space");
    let debug = |addr: u64| {
        space
            .read(addr, Width::U32, MemAttrs::DEBUG)
            .expect("a debug read")
    };

    // `OPTR` as ST ships it, "0xFFEF F8AA", then the four bank 1 ranges and
    // the four of bank 2 behind an unused double word — each and its
    // complement, to a guest and to a debugger.
    let optr = rd(&m, OPTR);
    assert_eq!(optr, 0xffef_f8aa);
    let bank1 = [
        optr,
        rd(&m, FLASH + 0x24),
        rd(&m, FLASH + 0x28),
        rd(&m, FLASH + 0x2C),
        rd(&m, FLASH + 0x30),
    ];
    let bank2 = [
        u64::from(u32::MAX),
        rd(&m, FLASH + 0x44),
        rd(&m, FLASH + 0x48),
        rd(&m, FLASH + 0x4C),
        rd(&m, FLASH + 0x50),
    ];
    for (base, words) in [(0x1FFF_7800u64, bank1), (0x1FFF_F800, bank2)] {
        for (row, value) in words.into_iter().enumerate() {
            let at = base + 8 * row as u64;
            let complement = if base == 0x1FFF_F800 && row == 0 {
                value
            } else {
                !value & 0xffff_ffff
            };
            assert_eq!(rd(&m, at), value, "{at:#x}");
            assert_eq!(rd(&m, at + 4), complement, "{:#x}", at + 4);
            assert_eq!(debug(at), value);
            assert_eq!(debug(at + 4), complement);
        }
    }

    // Program `nBOOT0` clear, `OPTSTRT`, then `OBL_LAUNCH`.
    wr(&m, KEYR, 0x4567_0123);
    wr(&m, KEYR, 0xCDEF_89AB);
    wr(&m, OPTKEYR, 0x0819_2A3B);
    wr(&m, OPTKEYR, 0x4C5D_6E7F);
    wr(&m, OPTR, optr & !NBOOT0);
    assert_eq!(rd(&m, 0x1FFF_7800), optr, "not before it is programmed");
    wr(&m, CR, 1 << 17); // OPTSTRT
    run_ms(&mut m, 1);
    assert_eq!(rd(&m, 0x1FFF_7800), optr & !NBOOT0);
    assert_eq!(rd(&m, 0x1FFF_7804), !(optr & !NBOOT0) & 0xffff_ffff);
    wr(&m, CR, 1 << 27); // OBL_LAUNCH: the part resets and reloads
    run_ms(&mut m, 1);
    assert_eq!(rd(&m, OPTR), optr & !NBOOT0, "loaded into the register");
    assert_eq!(rd(&m, 0x1FFF_7800), optr & !NBOOT0);

    // The system memory: 28 KiB of its fill, read-only, and nothing after.
    assert_eq!(rd(&m, 0x1FFF_0000), 0xFFFF_FFFF);
    assert_eq!(rd(&m, 0x1FFF_6FFC), 0xFFFF_FFFF, "its last word");
    assert!(try_rd(&m, 0x1FFF_7000 - 0x10).is_some());
    wr(&m, 0x1FFF_0000, 0);
    assert_eq!(rd(&m, 0x1FFF_0000), 0xFFFF_FFFF, "a store is dropped");
    let mut bytes = [0u8; 0x7000];
    m.space("mem")
        .expect("the memory space")
        .read_bytes(0x1FFF_0000, &mut bytes, MemAttrs::DEFAULT)
        .expect("one block read of the whole of it");
    assert!(bytes.iter().all(|&b| b == 0xff));
}

/// A dump of the user's own part, bound to the optional `sysmem` slot, is
/// what the system memory reads instead of the fill.
#[test]
fn a_dump_bound_to_sysmem_replaces_the_fill() {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    engine_from_env(&mut options);
    options.realize.media.insert("firmware", IDLE.to_vec());
    options
        .realize
        .media
        .insert("sysmem", [0x12u8, 0x34, 0x56, 0x78].to_vec());
    let registry = catalog::registry().expect("a registry");
    let m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    assert_eq!(rd(&m, 0x1FFF_0000), 0x7856_3412);
    assert_eq!(rd(&m, 0x1FFF_0004), 0xFFFF_FFFF, "the fill past the dump");
}
