//! `NVIC_SystemReset()` on the F4 and U5 boards, end to end.
//!
//! The core pulses `sysresetreq` when the guest writes `AIRCR` with
//! `VECTKEY = 0x05FA` and `SYSRESETREQ` set (DDI 0403 B3.2.6), and the board
//! decides what that does. On the part it is a system reset: the core
//! restarts through its vector table and `RCC_CSR` reads back `SFTRSTF`, with
//! `PINRSTF` beside it because every internal source resets through the NRST
//! pad (RM0090 §6.1.2 and §7.3.21; RM0386 §6.1.2; RM0456 §11). A board file
//! that leaves `cpu.sysresetreq` unwired passes every unit test in the tree
//! and spins forever on the `b .` after the store — which is what the F4 and
//! U5 boards did until this file existed.
//!
//! The program is branch-free and does the same thing on every boot: record
//! `RCC_CSR` and bump a boot counter at the bottom of SRAM, then request the
//! reset. SRAM survives, because the reset reaches the core through a
//! `wire.or` and not the RAM, so the counter says how many boots there were
//! and the recorded word says what the last one found.
//!
//! Each board is gated on its own feature.

#![cfg(any(
    feature = "machine-stm32f407",
    feature = "machine-stm32f427",
    feature = "machine-stm32f469",
    feature = "machine-stm32u575",
    feature = "machine-stm32u585",
    feature = "machine-stm32u585-tz"
))]
// Each builder serves only the boards of its family, and a build may have
// the other family's features off.
#![allow(dead_code)]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// `RCC_CSR.PINRSTF`, bit 26 on both families (RM0090 §7.3.21, RM0456 §11, `RCC_CSR`).
const PINRSTF: u64 = 1 << 26;
/// `RCC_CSR.SFTRSTF`, bit 28 on both families.
const SFTRSTF: u64 = 1 << 28;
/// `IWDGRSTF` and `WWDGRSTF`, bits 29 and 30 on both families.
const WDGRSTF: u64 = 3 << 29;

/// `SCB_AIRCR` (DDI 0403 B3.2.6).
const AIRCR: u32 = 0xe000_ed0c;
/// `VECTKEY` with `SYSRESETREQ`: what `NVIC_SystemReset()` writes.
const SYSRESETREQ: u32 = 0x05fa_0004;

/// Where the program's entry point is, as an offset into the image.
const ENTRY: usize = 0x100;

/// What differs between the boards: where things are as the booting core
/// sees them.
struct Board {
    name: &'static str,
    /// Where the vector table's entry address points (the image's base).
    base: u32,
    /// The initial stack pointer.
    stack: u32,
    /// `RCC_CSR`'s address.
    csr: u32,
    /// The bottom of SRAM, where the program leaves its evidence.
    sram: u32,
}

/// The F4s alias their boot memory at zero and keep SRAM1 at `0x20000000`.
fn f4(name: &'static str) -> Board {
    Board {
        name,
        base: 0,
        stack: 0x2002_0000,
        csr: 0x4002_3800 + 0x74,
        sram: 0x2000_0000,
    }
}

/// A U5 boots through `VTOR` at flash; `RCC_CSR` is at `+0xF4` (RM0456
/// §11, the RCC register map). `secure` is the TrustZone board, which boots Secure and so uses
/// the Secure aliases — SRAM1 is Secure out of reset there.
fn u5(name: &'static str, secure: bool) -> Board {
    let alias = if secure { 0x1000_0000 } else { 0 };
    Board {
        name,
        base: if secure { 0x0c00_0000 } else { 0x0800_0000 },
        stack: 0x2003_0000 + alias,
        csr: 0x4602_0c00 + alias + 0xf4,
        sram: 0x2000_0000 + alias,
    }
}

// ---------------------------------------------------------------------------
// A very small Thumb-2 assembler; each encoding is DDI 0403 A7.7's
// ---------------------------------------------------------------------------

/// `MOVW Rd, #imm16` — encoding T3, A7.7.76.
fn movw(d: u16, imm16: u16) -> [u16; 2] {
    let i = (imm16 >> 11) & 1;
    let imm4 = (imm16 >> 12) & 0xf;
    let imm3 = (imm16 >> 8) & 7;
    let imm8 = imm16 & 0xff;
    [0xf240 | (i << 10) | imm4, (imm3 << 12) | (d << 8) | imm8]
}

/// `MOVT Rd, #imm16` — encoding T1, A7.7.79.
fn movt(d: u16, imm16: u16) -> [u16; 2] {
    let [a, b] = movw(d, imm16);
    [a | 0x0080, b]
}

/// `STR Rt, [Rn, #imm5*4]` — encoding T1, A7.7.158.
fn str_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6000 | ((off / 4) << 6) | (n << 3) | t
}

/// `LDR Rt, [Rn, #imm5*4]` — encoding T1, A7.7.42.
fn ldr_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6800 | ((off / 4) << 6) | (n << 3) | t
}

/// `ADDS Rdn, #imm8` — encoding T2, A7.7.3.
fn adds(dn: u16, imm8: u16) -> u16 {
    0x3000 | (dn << 8) | imm8
}

/// `B .` — encoding T2, A7.7.12: branch to self.
fn spin() -> u16 {
    0xe7fe
}

/// `MOVW` then `MOVT`.
fn load32(d: u16, value: u32) -> Vec<u16> {
    let mut out = Vec::new();
    out.extend(movw(d, value as u16));
    out.extend(movt(d, (value >> 16) as u16));
    out
}

/// ```text
///   entry: SRAM[0] = RCC_CSR          ; what this boot found
///          SRAM[4] += 1               ; how many boots there have been
///          AIRCR = 0x05FA0004         ; NVIC_SystemReset()
///          b .                        ; where an unwired board stays
/// ```
fn firmware(b: &Board) -> Vec<u8> {
    let mut main: Vec<u16> = Vec::new();
    main.extend(load32(0, b.csr));
    main.push(ldr_imm(1, 0, 0));
    main.extend(load32(2, b.sram));
    main.push(str_imm(1, 2, 0));
    main.push(ldr_imm(3, 2, 4));
    main.push(adds(3, 1));
    main.push(str_imm(3, 2, 4));
    main.extend(load32(0, AIRCR));
    main.extend(load32(1, SYSRESETREQ));
    main.push(str_imm(1, 0, 0));
    main.push(spin());

    let mut image = vec![0u8; ENTRY + main.len() * 2];
    image[0..4].copy_from_slice(&b.stack.to_le_bytes());
    image[4..8].copy_from_slice(&((b.base + ENTRY as u32) | 1).to_le_bytes());
    for (i, half) in main.iter().enumerate() {
        image[ENTRY + i * 2..ENTRY + i * 2 + 2].copy_from_slice(&half.to_le_bytes());
    }
    image
}

fn peek(m: &Machine, addr: u32) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .expect("a mapped word")
}

/// Boot `b` on the program, run it, and check that it reset itself.
fn software_reset_restarts(b: &Board) {
    let entry = catalog::machine(b.name).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", firmware(b));
    let registry = catalog::registry().expect("a registry");
    let mut m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{} does not realize: {e}", b.name));

    // A power-on leaves no software-reset flag.
    assert_eq!(
        peek(&m, b.csr) & SFTRSTF,
        0,
        "{}: SFTRSTF at power-on",
        b.name
    );

    m.run_for(GlobalTime::from_nanos(1_000_000))
        .expect("the machine runs");

    let boots = peek(&m, b.sram + 4);
    assert!(
        boots >= 2,
        "{}: {boots} boot(s) — SYSRESETREQ did not restart the core",
        b.name
    );
    let seen = peek(&m, b.sram);
    assert_eq!(
        seen & (SFTRSTF | PINRSTF),
        SFTRSTF | PINRSTF,
        "{}: the firmware came back up without SFTRSTF | PINRSTF in RCC_CSR ({seen:#010x})",
        b.name
    );
    assert_eq!(
        seen & WDGRSTF,
        0,
        "{}: a software reset set a watchdog's flag ({seen:#010x})",
        b.name
    );
    assert_ne!(peek(&m, b.csr) & SFTRSTF, 0, "{}: RCC_CSR.SFTRSTF", b.name);
}

#[cfg(feature = "machine-stm32f407")]
#[test]
fn stm32f407_system_reset_request_resets_the_part() {
    software_reset_restarts(&f4("stm32f407"));
}

#[cfg(feature = "machine-stm32f427")]
#[test]
fn stm32f427_system_reset_request_resets_the_part() {
    software_reset_restarts(&f4("stm32f427"));
}

#[cfg(feature = "machine-stm32f469")]
#[test]
fn stm32f469_system_reset_request_resets_the_part() {
    software_reset_restarts(&f4("stm32f469"));
}

#[cfg(feature = "machine-stm32u575")]
#[test]
fn stm32u575_system_reset_request_resets_the_part() {
    software_reset_restarts(&u5("stm32u575", false));
}

#[cfg(feature = "machine-stm32u585")]
#[test]
fn stm32u585_system_reset_request_resets_the_part() {
    software_reset_restarts(&u5("stm32u585", false));
}

#[cfg(feature = "machine-stm32u585-tz")]
#[test]
fn stm32u585_tz_system_reset_request_resets_the_part() {
    software_reset_restarts(&u5("stm32u585-tz", true));
}
