//! The `stm32f427` board's USB OTG cores, end to end: what the Trezor Model T
//! firmware does with OTG HS before it configures it, through a machine built
//! out of the catalog.
//!
//! * Both cores are gated by RCC — `AHB1ENR.OTGHSEN` (bit 29) and
//!   `AHB2ENR.OTGFSEN` (bit 7), RM0090 §7.3.10 and §7.3.11 — and answer with
//!   their `CID` reset values once clocked: `0x1100` for HS, `0x1200` for FS
//!   (§35.12.2, §34.16.2).
//! * A word stored into OTG HS's direct-access FIFO RAM at 0x40060000 (+0x20000,
//!   §35.12.1 Figure 415) reads back.
//! * OTG HS's global interrupt reaches position 77 (`OTG_HS`, Table 62).
//!
//! The firmware is assembled here from Thumb-2 encodings checked by hand
//! against the ARMv7-M ARM (DDI 0403, A7.7), as `tests/stm32f427_board.rs`
//! does.

#![cfg(feature = "machine-stm32f427")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::display::panel::capture;
use rsemu::machine::{Machine, catalog};

const RCC_AHB1ENR: u32 = 0x4002_3830;
const RCC_AHB2ENR: u32 = 0x4002_3834;
const OTG_HS: u32 = 0x4004_0000;
const OTG_FS: u32 = 0x5000_0000;
/// OTG HS's direct-access FIFO RAM.
const OTG_HS_RAM: u32 = OTG_HS + 0x2_0000;
/// `NVIC_ISPR2`: external interrupts 64–95, so position 77 is bit 13.
const NVIC_ISPR2: u32 = 0xe000_e208;
/// Where the program leaves what it read: the bottom of SRAM3.
const OUT: u32 = 0x2002_0000;
const STACK: u32 = 0x2003_0000;
const ENTRY: u32 = 0x100;

/// `MOVW Rd, #imm16` — encoding T3, DDI 0403 A7.7.76.
fn movw(d: u16, imm16: u16) -> [u16; 2] {
    let i = (imm16 >> 11) & 1;
    let imm4 = (imm16 >> 12) & 0xf;
    let imm3 = (imm16 >> 8) & 7;
    let imm8 = imm16 & 0xff;
    [0xf240 | (i << 10) | imm4, (imm3 << 12) | (d << 8) | imm8]
}

/// `MOVT Rd, #imm16` — encoding T1, DDI 0403 A7.7.79.
fn movt(d: u16, imm16: u16) -> [u16; 2] {
    let [a, b] = movw(d, imm16);
    [a | 0x0080, b]
}

fn mov32(code: &mut Vec<u16>, d: u16, value: u32) {
    code.extend(movw(d, value as u16));
    code.extend(movt(d, (value >> 16) as u16));
}

/// `STR Rt, [Rn, #imm5*4]` — encoding T1, A7.7.158.
fn str_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6000 | ((off / 4) << 6) | (n << 3) | t
}

/// `LDR Rt, [Rn, #imm5*4]` — encoding T1, A7.7.42.
fn ldr_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6800 | ((off / 4) << 6) | (n << 3) | t
}

/// The firmware image.
///
/// ```text
///   str  RCC_AHB1ENR = OTGHSEN
///   str  RCC_AHB2ENR = OTGFSEN
///   str  OTG_HS_RAM  = 0xCAFEF00D        ; the direct-access window
///   str  OTG_HS.GAHBCFG = GINTMSK        ; the global interrupt enable
///   str  OTG_HS.GINTMSK = MMISM          ; mode mismatch
///   ldr  OTG_HS.DCFG                     ; a device register, in host mode
///   ldr  OTG_HS_RAM  -> OUT + 0
///   ldr  NVIC_ISPR2  -> OUT + 4
///   b    .
/// ```
fn firmware() -> Vec<u8> {
    let mut code: Vec<u16> = Vec::new();
    mov32(&mut code, 0, RCC_AHB1ENR);
    mov32(&mut code, 1, 1 << 29);
    code.push(str_imm(1, 0, 0));
    mov32(&mut code, 0, RCC_AHB2ENR);
    mov32(&mut code, 1, 1 << 7);
    code.push(str_imm(1, 0, 0));

    mov32(&mut code, 0, OTG_HS_RAM);
    mov32(&mut code, 1, 0xcafe_f00d);
    code.push(str_imm(1, 0, 0));

    mov32(&mut code, 0, OTG_HS);
    mov32(&mut code, 1, 1);
    code.push(str_imm(1, 0, 0x08)); // GAHBCFG.GINTMSK
    mov32(&mut code, 1, 1 << 1);
    code.push(str_imm(1, 0, 0x18)); // GINTMSK.MMISM
    mov32(&mut code, 0, OTG_HS + 0x800);
    code.push(ldr_imm(3, 0, 0)); // DCFG: the other role's register

    mov32(&mut code, 2, OUT);
    mov32(&mut code, 0, OTG_HS_RAM);
    code.push(ldr_imm(6, 0, 0));
    code.push(str_imm(6, 2, 0));
    mov32(&mut code, 5, NVIC_ISPR2);
    code.push(ldr_imm(7, 5, 0));
    code.push(str_imm(7, 2, 4));
    code.push(0xe7fe); // b .

    let mut image = vec![0u8; ENTRY as usize + code.len() * 2];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY | 1).to_le_bytes());
    for (i, half) in code.iter().enumerate() {
        let at = ENTRY as usize + i * 2;
        image[at..at + 2].copy_from_slice(&half.to_le_bytes());
    }
    image
}

fn boot() -> Machine {
    let entry = catalog::machine("stm32f427").expect("this build ships stm32f427");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", firmware());
    capture::install(&mut options).expect("the interception installs");
    let registry = catalog::registry().expect("a registry");
    match rsemu::machine::build(entry.name, entry.source, &registry, &options) {
        Ok(m) => m,
        Err(e) => panic!("the board does not realize: {e}"),
    }
}

fn peek(m: &Machine, addr: u32) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .expect("a mapped address")
}

#[test]
fn otg_hs_is_gated_keeps_its_fifo_ram_and_raises_position_77() {
    let mut m = boot();
    // Before the firmware's first instruction both cores are unclocked: they
    // answer, with nothing.
    assert_eq!(peek(&m, OTG_HS + 0x3c), 0, "OTG_HS_CID before OTGHSEN");
    assert_eq!(peek(&m, OTG_FS + 0x3c), 0, "OTG_FS_CID before OTGFSEN");

    m.run_for(GlobalTime::from_nanos(1_000_000))
        .expect("it runs");

    assert_eq!(peek(&m, OTG_HS + 0x3c), 0x1100, "OTG_HS_CID");
    assert_eq!(peek(&m, OTG_FS + 0x3c), 0x1200, "OTG_FS_CID");
    assert_eq!(peek(&m, OUT), 0xcafe_f00d, "the direct-access RAM");
    assert_eq!(
        peek(&m, OUT + 4) & (1 << 13),
        1 << 13,
        "OTG_HS, position 77, pending in NVIC_ISPR2"
    );
    // The whole of the 256 KiB block answers: the last word of the window.
    assert_eq!(peek(&m, OTG_HS + 0x3_fffc), 0);
}
