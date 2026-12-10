//! LPTIM1/LPTIM3, RAMCFG and the 4 MiB part's last flash registers on the
//! `stm32u5g9-tz` machine (rsemu/rsemu#236).
//!
//! The firmware does what the issue reports a Secure bootloader doing, at
//! the Secure aliases: it clocks LPTIM1 and LPTIM3 (`RCC_APB3ENR` =
//! `0x1800`, bits 11 and 12), puts both kernel clocks on HSI16
//! (`RCC_CCIPR3` = `0xA00`: `LPTIM1SEL` and `LPTIM34SEL` = `10`), then on
//! each timer writes `ICR` = `0x80` (`UECF`), `CR` = `0x5` (`ENABLE`,
//! `CNTSTRT`), a compare of 16000 and `ARR` = `0xFFFF`, and waits for the
//! compare flag — a millisecond of a 16 MHz counter. Offsets and bits are
//! `LPTIM_TypeDef`/`LPTIM_*_Pos` in ST CMSIS `stm32u5g9xx.h` (Apache-2.0);
//! the Thumb encodings are those `tests/stm32u5g9_board.rs` uses, checked
//! against the ARMv7-M ARM (DDI 0403, A7.7).

#![cfg(feature = "machine-stm32u5g9-tz")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

const RCC_S: u32 = 0x5602_0c00;
const RCC_AHB1ENR: u32 = RCC_S + 0x88;
const RCC_APB3ENR: u32 = RCC_S + 0xa8;
const RCC_CCIPR3: u32 = RCC_S + 0xe8;
const LPTIM1_S: u32 = 0x5600_4400;
const LPTIM3_S: u32 = 0x5600_4800;
const ISR: u32 = 0x00;
const ICR: u32 = 0x04;
const DIER: u32 = 0x08;
const CR: u32 = 0x10;
const CCR1: u32 = 0x14;
const ARR: u32 = 0x18;
const CNT: u32 = 0x1c;
const RCR: u32 = 0x28;
const CCR2: u32 = 0x34;
/// `NVIC_ISPR2`: external interrupts 64-95; `LPTIM1_IRQn` is 67.
const NVIC_ISPR2: u32 = 0xe000_e208;
const OUT: u32 = 0x3000_0000;
const STACK: u32 = 0x3003_0000;
const ENTRY: u32 = 0x0c00_0100;

fn movw(d: u16, imm16: u16) -> [u16; 2] {
    let i = (imm16 >> 11) & 1;
    let imm4 = (imm16 >> 12) & 0xf;
    let imm3 = (imm16 >> 8) & 7;
    let imm8 = imm16 & 0xff;
    [0xf240 | (i << 10) | imm4, (imm3 << 12) | (d << 8) | imm8]
}

fn movt(d: u16, imm16: u16) -> [u16; 2] {
    let [a, b] = movw(d, imm16);
    [a | 0x0080, b]
}

fn mov32(code: &mut Vec<u16>, d: u16, value: u32) {
    code.extend(movw(d, value as u16));
    code.extend(movt(d, (value >> 16) as u16));
}

fn str_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6000 | ((off / 4) << 6) | (n << 3) | t
}

fn ldr_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6800 | ((off / 4) << 6) | (n << 3) | t
}

fn store(code: &mut Vec<u16>, addr: u32, value: u32) {
    mov32(code, 0, addr);
    mov32(code, 1, value);
    code.push(str_imm(1, 0, 0));
}

/// Spin until bit `bit` of the word at `addr` is set: `LDR r6, [r0]`,
/// `LSRS r6, r6, #bit+1` (the bit into carry), `BCC` back to the load.
fn poll_bit(code: &mut Vec<u16>, addr: u32, bit: u16) {
    mov32(code, 0, addr);
    code.push(ldr_imm(6, 0, 0));
    code.push(0x0800 | (((bit + 1) & 0x1f) << 6) | (6 << 3) | 6);
    code.push(0xd3fc);
}

/// `*(OUT + off) = *addr`.
fn record(code: &mut Vec<u16>, addr: u32, off: u16) {
    mov32(code, 0, addr);
    code.push(ldr_imm(7, 0, 0));
    mov32(code, 5, OUT);
    code.push(str_imm(7, 5, off));
}

fn image(code: &[u16]) -> Vec<u8> {
    let offset = (ENTRY - 0x0c00_0000) as usize;
    let mut image = vec![0u8; offset + code.len() * 2];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY | 1).to_le_bytes());
    for (i, half) in code.iter().enumerate() {
        let at = offset + i * 2;
        image[at..at + 2].copy_from_slice(&half.to_le_bytes());
    }
    image
}

fn timebase_firmware() -> Vec<u8> {
    let mut code = Vec::new();
    store(&mut code, RCC_APB3ENR, 0x1800);
    store(&mut code, RCC_CCIPR3, 0xa00);
    for (lptim, ccr) in [(LPTIM1_S, CCR1), (LPTIM3_S, CCR2)] {
        store(&mut code, lptim + ICR, 0x80);
        store(&mut code, lptim + CR, 0x5);
        store(&mut code, lptim + ccr, 16_000);
        store(&mut code, lptim + ARR, 0xffff);
        store(&mut code, lptim + RCR, 0);
        // Counting from CNTSTRT on, under the reset ARR of 1 and a compare of
        // 0 until the writes above landed, it has met CCRx already; clear
        // the compare flags so the wait below is for 16000.
        store(&mut code, lptim + ICR, (1 << 9) | 1);
    }
    // CC1IE on LPTIM1: its compare pends LPTIM1_IRQn.
    store(&mut code, LPTIM1_S + DIER, 1);
    poll_bit(&mut code, LPTIM1_S + ISR, 8); // REPOK
    poll_bit(&mut code, LPTIM3_S + ISR, 8);
    poll_bit(&mut code, LPTIM1_S + ISR, 0); // CC1IF
    record(&mut code, LPTIM1_S + CNT, 0);
    poll_bit(&mut code, LPTIM3_S + ISR, 9); // CC2IF
    record(&mut code, LPTIM3_S + CNT, 4);
    record(&mut code, LPTIM1_S + ISR, 8);
    record(&mut code, NVIC_ISPR2, 16);
    store(&mut code, OUT + 12, 0x600d_f00d);
    code.push(0xe7fe);
    image(&code)
}

fn build(firmware: Vec<u8>) -> Machine {
    let entry = catalog::machine("stm32u5g9-tz").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("stm32u5g9-tz does not realize: {e}"))
}

fn peek(m: &Machine, addr: u32) -> Option<u64> {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .ok()
}

/// A Secure, privileged access, as the Secure image makes.
const S: MemAttrs = MemAttrs::DEFAULT.with_secure(true).with_privileged(true);

fn write(m: &Machine, addr: u32, value: u32) {
    m.space("mem")
        .unwrap()
        .write(u64::from(addr), Width::U32, u64::from(value), S)
        .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}"));
}

fn read(m: &Machine, addr: u32) -> u64 {
    m.space("mem")
        .unwrap()
        .read(u64::from(addr), Width::U32, S)
        .unwrap_or_else(|e| panic!("{addr:#x}: {e:?}"))
}

#[test]
fn lptim1_and_lptim3_count_hsi16_and_raise_their_flags() {
    let mut m = build(timebase_firmware());
    m.run_for(GlobalTime::from_nanos(5_000_000))
        .expect("it runs");
    assert_eq!(
        peek(&m, OUT + 12),
        Some(0x600d_f00d),
        "the firmware finished"
    );
    let cnt1 = peek(&m, OUT).unwrap();
    let cnt3 = peek(&m, OUT + 4).unwrap();
    assert!((16_000..20_000).contains(&cnt1), "LPTIM1 CNT {cnt1}");
    assert!((16_000..20_000).contains(&cnt3), "LPTIM3 CNT {cnt3}");
    let isr = peek(&m, OUT + 8).unwrap();
    // CC1IF, CMP1OK, ARROK, REPOK; DIEROK.
    for (bit, name) in [
        (0, "CC1IF"),
        (3, "CMP1OK"),
        (4, "ARROK"),
        (8, "REPOK"),
        (24, "DIEROK"),
    ] {
        assert_ne!(isr & (1 << bit), 0, "LPTIM1_ISR.{name} in {isr:#x}");
    }
    let ispr2 = peek(&m, OUT + 16).unwrap();
    assert_ne!(ispr2 & (1 << (67 - 64)), 0, "LPTIM1_IRQn pending");

    // A millisecond of HSI16 is 16000 counts, exactly, on both: the counter
    // is worked out from time, not polled.
    m.flush().unwrap();
    let before = [
        peek(&m, LPTIM1_S + CNT).unwrap(),
        peek(&m, LPTIM3_S + CNT).unwrap(),
    ];
    m.run_for(GlobalTime::from_nanos(1_000_000))
        .expect("it runs");
    m.flush().unwrap();
    let after = [
        peek(&m, LPTIM1_S + CNT).unwrap(),
        peek(&m, LPTIM3_S + CNT).unwrap(),
    ];
    for (b, a) in before.iter().zip(after) {
        assert_eq!((a + 0x1_0000 - b) & 0xffff, 16_000, "{b} -> {a}");
    }

    // The running board snapshots and restores to the same state.
    let bytes = m.save().expect("it saves");
    let mut other = build(timebase_firmware());
    other.load(&bytes).expect("it loads");
    assert_eq!(other.state_hash().unwrap(), m.state_hash().unwrap());
    m.run_for(GlobalTime::from_nanos(700_000)).unwrap();
    other.run_for(GlobalTime::from_nanos(700_000)).unwrap();
    assert_eq!(other.state_hash().unwrap(), m.state_hash().unwrap());
}

#[test]
fn an_unclocked_lptim_reads_zero_and_lptim4_is_mapped_at_both_aliases() {
    let m = build(image(&[0xe7fe]));
    assert_eq!(peek(&m, LPTIM1_S + ARR), Some(0), "LPTIM1EN clear");
    write(&m, RCC_APB3ENR, 1 << 13);
    assert_eq!(read(&m, 0x5600_4c00 + ARR), 1, "LPTIM4_ARR's reset value");
    assert_eq!(peek(&m, 0x4600_4c00 + ARR), Some(1), "the Non-secure alias");
}

#[test]
fn ramcfg_reads_back_and_erases_sram6_and_the_flash_decodes_privbb2r8() {
    let m = build(image(&[0xe7fe]));
    let ramcfg = 0x5002_6000u32;
    // Gated by RCC_AHB1ENR.RAMCFGEN (bit 17).
    write(&m, ramcfg + 0x100 + 0x18, 0xffff);
    assert_eq!(read(&m, ramcfg + 0x100 + 0x18), 0);
    write(&m, RCC_AHB1ENR, 1 << 17);
    // The backup SRAM's set, at +0x100, where the bootloader faulted.
    write(&m, ramcfg + 0x100 + 0x18, 0xffff);
    assert_eq!(read(&m, ramcfg + 0x100 + 0x18), 0xffff, "WPR1 reads back");
    // SRAM6's set erases SRAM6 behind the erase key.
    let sram6 = 0x3027_0000u32;
    write(&m, sram6, 0x1234_5678);
    write(&m, sram6 + 0x7fffc, 0x1234_5678);
    let set6 = ramcfg + 6 * 0x40;
    write(&m, set6, 1 << 8);
    assert_eq!(read(&m, sram6), 0x1234_5678, "no key, no erase");
    write(&m, set6 + 0x28, 0xca);
    write(&m, set6 + 0x28, 0x53);
    write(&m, set6, 1 << 8);
    assert_eq!(read(&m, set6 + 0x08) & (1 << 8), 0, "SRAMBUSY clear");
    assert_eq!(read(&m, sram6), 0);
    assert_eq!(read(&m, sram6 + 0x7fffc), 0);

    // FLASH_PRIVBB2R5-R8 at +0x100-+0x10C on the 4 MiB part.
    let flash = 0x5002_2000u32;
    for (i, off) in [0x100u32, 0x104, 0x108, 0x10c].into_iter().enumerate() {
        write(&m, flash + off, 0xa5a5_0000 | i as u32);
        assert_eq!(read(&m, flash + off), 0xa5a5_0000 | i as u64, "{off:#x}");
    }
    // And SECBB1R8 at +0x9C, a Secure write.
    write(&m, flash + 0x9c, 0x8000_0001);
    assert_eq!(read(&m, flash + 0x9c), 0x8000_0001);
}
