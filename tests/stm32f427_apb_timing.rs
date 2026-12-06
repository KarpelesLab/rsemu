//! What a poll of an APB peripheral costs on the `stm32f427`, and the bounded
//! I2C wait that depends on it (issue #153).
//!
//! The firmware below brings the part up the way a hardware wallet's
//! bootloader does — SYSCLK 120 MHz from the PLL, AHB /1, APB1 /4 (30 MHz),
//! APB2 /2 — and I2C1 at 100 kHz in standard mode (`CR2.FREQ = 30`,
//! `CCR = 150`, `TRISE = 31`; RM0090 §27.6.8, §27.6.9). It then makes the
//! classic v1 address phase with the poll bounded by an iteration count,
//! 1000 reads of `SR1`, as that firmware does.
//!
//! On the part that bound is enough, and on the model it was not:
//!
//! * **The clock tree follows RCC.** With the PLL at 120 MHz the core runs at
//!   120 MHz and PCLK1 at 30 MHz, so I2C1's 100 kHz is 100 kHz and not the
//!   140 kHz `CCR = 150` gives against a fixed 42 MHz.
//! * **An APB read costs the APB transfer.** The address phase is nine SCL
//!   periods, 90 µs, which is 10 800 core cycles; a poll that cost the
//!   eight-odd cycles the core's own timing gives ran out after about 8 000.
//!   Behind the AHB-to-APB bridge a read takes SETUP and ACCESS, two PCLK1
//!   cycles from the first PCLK1 edge after the access (ARM IHI 0024 §3.3),
//!   so at PCLK1 = HCLK / 4 a load of `SR1` holds the core for eight to
//!   twelve cycles beyond a load from SRAM.
//!
//! Every test runs again under `RSEMU_V7M_ENGINE=jit` and `jit-host`, the
//! translated engines that must leave the guest where the interpreter does.
//!
//! The firmware is `GNU as` output with the source alongside. Addresses and
//! bits are `stm32f427xx.h`'s (Apache-2.0), checked against RM0090.

#![cfg(all(feature = "machine-stm32f427", feature = "dev-at24c"))]

use rsemu::core::clock::{GlobalTime, Rational};
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::machine::DeviceEntry;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32f427";

/// ```text
/// 08000008: ldr   r1, =0x40023C00          @ FLASH_ACR
///           movw  r0, #0x0703              @ 3 WS, PRFTEN, ICEN, DCEN
///           str   r0, [r1]
///           ldr   r1, =0x40023800          @ RCC
///           ldr r0,[r1]; orr r0,#0x10000; str r0,[r1]        @ HSEON
/// 1:        ldr r0,[r1]; tst r0,#0x20000; beq 1b             @ HSERDY
///           ldr   r0, =0x05403C08          @ PLLCFGR: M 8, N 240, P /2, Q 5, HSE
///           str   r0, [r1, #4]
///           ldr r0,[r1]; orr r0,#0x1000000; str r0,[r1]      @ PLLON
/// 1:        ldr r0,[r1]; tst r0,#0x2000000; beq 1b           @ PLLRDY
///           movw  r0, #0x9402              @ CFGR: PPRE2 /2, PPRE1 /4, SW PLL
///           str   r0, [r1, #8]
/// 1:        ldr r0,[r1,#8]; and r0,#0xC; cmp r0,#8; bne 1b   @ SWS = PLL
///           ldr r0,[r1,#0x40]; orr r0,#0x200000; str r0,[r1,#0x40] @ I2C1EN
///           ldr r1, =0xE000EDFC; ldr r0,[r1]; orr r0,#0x1000000; str r0,[r1] @ TRCENA
///           ldr r6, =0xE0001000; ldr r0,[r6]; orr r0,#1; str r0,[r6]       @ CYCCNTENA
///           ldr   r5, =0x40005400          @ I2C1
///           movs r0,#30;  str r0,[r5,#4]   @ CR2.FREQ
///           movs r0,#150; str r0,[r5,#0x1C] @ CCR
///           movs r0,#31;  str r0,[r5,#0x20] @ TRISE
///           movs r0,#1;   str r0,[r5]      @ PE
///           mov.w r7, #0x20000000          @ results
///           ldr.w r8, [r6, #4]             @ a hundred loads of SR1
///           movs  r4, #100
/// 1:        ldr r0,[r5,#0x14]; subs r4,#1; bne 1b
///           ldr.w r9, [r6, #4]             @ and a hundred of SRAM
///           movs  r4, #100
/// 1:        ldr r0,[r7,#0x40]; subs r4,#1; bne 1b
///           ldr.w r10, [r6, #4]
///           sub r0,r9,r8;  str r0,[r7,#0]
///           sub r0,r10,r9; str r0,[r7,#4]
///           ldr r0,[r5]; orr r0,#0x100; str r0,[r5]          @ START
/// 1:        ldr r0,[r5,#0x14]; tst r0,#1; beq 1b             @ SB
///           ldr.w r8, [r6, #4]
///           movs r0,#0xA0; str r0,[r5,#0x10]                 @ DR = 0x50 << 1
///           mov.w r4, #1000
/// poll:     ldr   r0, [r5, #0x14]          @ SR1
///           tst   r0, #2                   @ ADDR
///           bne   got
///           subs  r4, #1
///           bne   poll
///           b     done
/// got:      ldr.w r9,[r6,#4]; sub r0,r9,r8; str r0,[r7,#8]
///           ldr   r0, [r5, #0x18]          @ SR2: clears ADDR
/// done:     str   r4, [r7, #12]            @ polls left
///           ldr r0,[r5]; orr r0,#0x200; str r0,[r5]          @ STOP
///           movs r0,#1; str r0,[r7,#16]
///           b     .
/// ```
const FIRMWARE: [u8; 256] = [
    0x00, 0x00, 0x02, 0x20, 0x09, 0x00, 0x00, 0x08, 0x37, 0x49, 0x40, 0xf2, //
    0x03, 0x70, 0x08, 0x60, 0x36, 0x49, 0x08, 0x68, 0x40, 0xf4, 0x80, 0x30, //
    0x08, 0x60, 0x08, 0x68, 0x10, 0xf4, 0x00, 0x3f, 0xfb, 0xd0, 0x33, 0x48, //
    0x48, 0x60, 0x08, 0x68, 0x40, 0xf0, 0x80, 0x70, 0x08, 0x60, 0x08, 0x68, //
    0x10, 0xf0, 0x00, 0x7f, 0xfb, 0xd0, 0x49, 0xf2, 0x02, 0x40, 0x88, 0x60, //
    0x88, 0x68, 0x00, 0xf0, 0x0c, 0x00, 0x08, 0x28, 0xfa, 0xd1, 0x08, 0x6c, //
    0x40, 0xf4, 0x00, 0x10, 0x08, 0x64, 0x29, 0x49, 0x08, 0x68, 0x40, 0xf0, //
    0x80, 0x70, 0x08, 0x60, 0x27, 0x4e, 0x30, 0x68, 0x40, 0xf0, 0x01, 0x00, //
    0x30, 0x60, 0x26, 0x4d, 0x1e, 0x20, 0x68, 0x60, 0x96, 0x20, 0xe8, 0x61, //
    0x1f, 0x20, 0x28, 0x62, 0x01, 0x20, 0x28, 0x60, 0x4f, 0xf0, 0x00, 0x57, //
    0xd6, 0xf8, 0x04, 0x80, 0x64, 0x24, 0x68, 0x69, 0x01, 0x3c, 0xfc, 0xd1, //
    0xd6, 0xf8, 0x04, 0x90, 0x64, 0x24, 0x38, 0x6c, 0x01, 0x3c, 0xfc, 0xd1, //
    0xd6, 0xf8, 0x04, 0xa0, 0xa9, 0xeb, 0x08, 0x00, 0x38, 0x60, 0xaa, 0xeb, //
    0x09, 0x00, 0x78, 0x60, 0x28, 0x68, 0x40, 0xf4, 0x80, 0x70, 0x28, 0x60, //
    0x68, 0x69, 0x10, 0xf0, 0x01, 0x0f, 0xfb, 0xd0, 0xd6, 0xf8, 0x04, 0x80, //
    0xa0, 0x20, 0x28, 0x61, 0x4f, 0xf4, 0x7a, 0x74, 0x68, 0x69, 0x10, 0xf0, //
    0x02, 0x0f, 0x02, 0xd1, 0x01, 0x3c, 0xf9, 0xd1, 0x05, 0xe0, 0xd6, 0xf8, //
    0x04, 0x90, 0xa9, 0xeb, 0x08, 0x00, 0xb8, 0x60, 0xa8, 0x69, 0xfc, 0x60, //
    0x28, 0x68, 0x40, 0xf4, 0x00, 0x70, 0x28, 0x60, 0x01, 0x20, 0x38, 0x61, //
    0xfe, 0xe7, 0x00, 0x00, 0x00, 0x3c, 0x02, 0x40, 0x00, 0x38, 0x02, 0x40, //
    0x08, 0x3c, 0x40, 0x05, 0xfc, 0xed, 0x00, 0xe0, 0x00, 0x10, 0x00, 0xe0, //
    0x00, 0x54, 0x00, 0x40, //
];

/// The board with an AT24C EEPROM answering 0x50 on I2C1, the target the
/// address phase is made to.
fn boot() -> Machine {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let at = entry.source.rfind('}').expect("a machine block");
    let source = format!(
        "{}  object eeprom \"atmel.at24c\" {{ clock = hse / 8, chip = 0, bus = i2cbus }}\n}}\n",
        &entry.source[..at]
    );
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    // The transactional link: a transfer costs the same virtual time as on
    // the wired one, and the firmware need not route PB6/PB7 to I2C1.
    options
        .resolve
        .params
        .push((String::from("i2clink"), String::from("transactional")));
    if let Ok(engine) = std::env::var("RSEMU_V7M_ENGINE") {
        options
            .resolve
            .params
            .push((String::from("engine"), engine));
    }
    options.realize.media.insert("firmware", FIRMWARE.to_vec());
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(BOARD, &source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"))
}

fn rd(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}"))
}

fn hz(m: &Machine, object: &str) -> Rational {
    let domain = m
        .device(object)
        .and_then(DeviceEntry::domain)
        .expect("a clocked object has a domain");
    m.clocks()
        .domain_frequency(domain)
        .expect("a rate for every domain")
}

/// The firmware, run to its end.
fn run() -> Machine {
    let mut m = boot();
    m.run_for(GlobalTime::from_nanos(2_000_000))
        .expect("it runs");
    assert_eq!(rd(&m, 0x2000_0010), 1, "the firmware ran to its end");
    m
}

#[test]
fn the_core_and_i2c1_run_at_the_rates_rcc_was_programmed_for() {
    let m = run();
    assert_eq!(hz(&m, "cpu"), Rational::integer(120_000_000), "SYSCLK");
    assert_eq!(hz(&m, "i2c1"), Rational::integer(30_000_000), "PCLK1");
}

#[test]
fn a_read_of_an_apb1_register_costs_the_transfer_behind_the_bridge() {
    let m = run();
    let apb = rd(&m, 0x2000_0000);
    let sram = rd(&m, 0x2000_0004);
    // A hundred iterations each; the loops differ in the load alone. Behind
    // PCLK1 = HCLK / 4, a read ends two PCLK1 cycles after the first PCLK1
    // edge past the access: more than eight core cycles and at most twelve.
    let extra = apb - sram;
    assert!(
        (800..=1200).contains(&extra),
        "SR1 cost {apb} cycles a hundred times and SRAM {sram}: {extra} more"
    );
}

#[test]
fn the_bounded_address_poll_sees_addr_before_it_gives_up() {
    let m = run();
    let left = rd(&m, 0x2000_000C);
    assert!(left > 0, "1000 polls of SR1 ran out before ADDR");
    // DR written to ADDR seen: the address byte and its acknowledge, nine
    // SCL periods of 10 µs at 120 MHz, 10 800 cycles, give or take a
    // poll — the I2C runs at the 100 kHz CCR asks for against PCLK1.
    let cycles = rd(&m, 0x2000_0008);
    assert!(
        (10_000..=12_000).contains(&cycles),
        "ADDR {cycles} cycles after the address was written, {left} polls left"
    );
}
