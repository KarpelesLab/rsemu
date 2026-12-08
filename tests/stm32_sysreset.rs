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
//! "All registers to their reset values except the reset flags in the clock
//! controller CSR register and the registers in the Backup domain" — so the
//! reset reaches every peripheral, not the core alone. Until the boards set
//! `system-reset = true` on their RCC it reached the core alone, and a
//! USART configured before `NVIC_SystemReset()` was still configured after
//! it, which firmware that sets a peripheral up from its reset state does
//! not survive.
//!
//! The program is branch-free and does the same thing on every boot: record
//! `RCC_CSR`; record a USART's `CR1` and then enable the USART; bump a
//! backup-domain register and a boot counter at the bottom of SRAM; then
//! request the reset. SRAM survives a system reset, and so does the backup
//! domain, so the counters say how many boots there were and the recorded
//! words say what the last one found.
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
    /// Stores made on every boot before the probe: the clock gates of the
    /// blocks it touches, and the backup domain's write unlock.
    setup: &'static [(u32, u32)],
    /// A USART's `CR1` — USART2 on an F4, USART1 on a U5 — which resets to
    /// zero on both families.
    cr1: u32,
    /// What the program writes to it: `UE | TE | RE`.
    cr1_on: u32,
    /// A backup register, which a system reset leaves alone.
    bkp: u32,
}

/// The F4s alias their boot memory at zero and keep SRAM1 at `0x20000000`.
fn f4(name: &'static str) -> Board {
    Board {
        name,
        base: 0,
        stack: 0x2002_0000,
        csr: 0x4002_3800 + 0x74,
        sram: 0x2000_0000,
        setup: &[
            // RCC_APB1ENR.PWREN and USART2EN (RM0090 §7.3.13).
            (0x4002_3800 + 0x40, 1 << 28 | 1 << 17),
            // PWR_CR.DBP: the backup domain takes writes (§5.4.1).
            (0x4000_7000, 1 << 8),
        ],
        // USART2, the one every F4 board has, is on APB1 at 0x40004400;
        // CR1 is at +0x0C, UE is bit 13 (RM0090 §30.6.4).
        cr1: 0x4000_4400 + 0x0c,
        cr1_on: 1 << 13 | 1 << 3 | 1 << 2,
        // RTC_BKP0R (§26.6.20).
        bkp: 0x4000_2800 + 0x50,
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
        // The peripherals below are reached through their Non-secure
        // addresses on both boards; they are Non-secure out of reset.
        setup: &[
            // RCC_AHB3ENR.PWREN, RCC_APB2ENR.USART1EN, RCC_APB3ENR.RTCAPBEN
            // (RM0456 §11, the RCC register map).
            (0x4602_0c00 + 0x94, 1 << 2),
            (0x4602_0c00 + 0xa4, 1 << 14),
            (0x4602_0c00 + 0xa8, 1 << 21),
            // PWR_DBPR.DBP (RM0456 §10, the PWR register map).
            (0x4602_0800 + 0x28, 1),
        ],
        // USART1 at 0x40013800; CR1 is at +0, UE is bit 0.
        cr1: 0x4001_3800,
        cr1_on: 1 << 3 | 1 << 2 | 1,
        // TAMP_BKP0R (RM0456 §64).
        bkp: 0x4600_7c00 + 0x100,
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
///          *setup = …                 ; clock gates, backup-domain unlock
///          SRAM[8] = CR1              ; what this boot found
///          CR1 = UE | TE | RE
///          SRAM[12] = CR1             ; that the write took
///          BKP += 1                   ; a backup-domain boot counter
///          SRAM[16] = BKP             ; read back through the bus
///          SRAM[4] += 1               ; how many boots there have been
///          AIRCR = 0x05FA0004         ; NVIC_SystemReset()
///          b .                        ; where an unwired board stays
/// ```
///
/// The boot counter is the last thing written, so a count of two means the
/// words before it were recorded by a boot that followed a reset.
fn firmware(b: &Board) -> Vec<u8> {
    let mut main: Vec<u16> = Vec::new();
    main.extend(load32(0, b.csr));
    main.push(ldr_imm(1, 0, 0));
    main.extend(load32(2, b.sram));
    main.push(str_imm(1, 2, 0));
    for &(addr, value) in b.setup {
        main.extend(load32(0, addr));
        main.extend(load32(1, value));
        main.push(str_imm(1, 0, 0));
    }
    main.extend(load32(0, b.cr1));
    main.push(ldr_imm(1, 0, 0));
    main.push(str_imm(1, 2, 8));
    main.extend(load32(1, b.cr1_on));
    main.push(str_imm(1, 0, 0));
    main.push(ldr_imm(1, 0, 0));
    main.push(str_imm(1, 2, 12));
    main.extend(load32(0, b.bkp));
    main.push(ldr_imm(1, 0, 0));
    main.push(adds(1, 1));
    main.push(str_imm(1, 0, 0));
    main.push(ldr_imm(1, 0, 0));
    main.push(str_imm(1, 2, 16));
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

    // A system reset is taken at a quantum boundary, so give the run
    // several of them.
    m.run_for(GlobalTime::from_nanos(10_000_000))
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

    // The write took, so a zero below is the reset's doing and not a
    // register that ignores the program.
    assert_eq!(
        peek(&m, b.sram + 12),
        u64::from(b.cr1_on),
        "{}: USART CR1 did not take the write",
        b.name
    );
    assert_eq!(
        peek(&m, b.sram + 8),
        0,
        "{}: USART CR1 kept its value through the system reset",
        b.name
    );
    // The backup domain kept counting: one per boot, and possibly the one
    // a boot in progress has already added. Read back by the firmware rather than peeked: the run may end just
    // after a reset, with the register's clock gate closed again.
    let bkp = peek(&m, b.sram + 16);
    assert!(
        bkp == boots || bkp == boots + 1,
        "{}: the backup register counted {bkp} boot(s) of {boots} — the backup domain was reset",
        b.name
    );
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
