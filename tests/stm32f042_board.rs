//! The `stm32f042` board, end to end, with no corpus.
//!
//! * The board realizes out of the catalog with RM0091's memory map and
//!   reset values where firmware looks first.
//! * A bare-metal image **blinks a GPIO under a timer interrupt** on the
//!   8 MHz reset clock, and again with SYSCLK moved to HSI48, which the
//!   F0's own RCC (`st.rcc-f0`) re-rates the timer for.
//! * USART2, the console, prints.
//! * `SYSRESETREQ` resets the board and leaves `SFTRSTF | PINRSTF` in
//!   `RCC_CSR`.
//! * **The Ledger Nano S pairing**: a board that includes
//!   `stm32f042-chip.machine` and `st31h320-chip.machine` from the catalog
//!   (`ShippedIncludes`), USART1 on the `iso7816` link to the ST31's IART
//!   and PA10 on its RST. The F042 releases RST and sends a byte in
//!   Smartcard mode; the ST31, asleep in standby, wakes on it and stores
//!   it.
//!
//! Every program here is ARMv6-M Thumb, assembled by the few helpers below
//! (encodings from the ARMv6-M ARM, DDI 0419E, A6.7). Addresses and bits are
//! `stm32f042x6.h`'s (Apache-2.0); reset values are RM0091 Rev 10's.

#![cfg(feature = "machine-stm32f042")]

use std::collections::BTreeMap;
use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

const RCC: u32 = 0x4002_1000;
const RCC_CFGR: u16 = 0x04;
const RCC_AHBENR: u16 = 0x14;
#[cfg(feature = "machine-st31h320")]
const RCC_APB2ENR: u16 = 0x18;
const RCC_APB1ENR: u16 = 0x1c;
const RCC_CSR: u32 = 0x24;
const RCC_CR2: u16 = 0x34;
const FLASH: u32 = 0x4002_2000;
const GPIOA: u32 = 0x4800_0000;
const TIM3: u32 = 0x4000_0400;
#[cfg(feature = "machine-st31h320")]
const USART1: u32 = 0x4001_3800;
const USART2: u32 = 0x4000_4400;
const NVIC_ISER: u32 = 0xe000_e100;
const AIRCR: u32 = 0xe000_ed0c;

const SRAM: u32 = 0x2000_0000;
/// The top of the 6 KiB of SRAM: the initial stack pointer.
const STACK: u32 = SRAM + 0x1800;
const COUNTER: u32 = SRAM + 0x100;

/// Code starts after the vector table: 16 system entries and 32 IRQs.
const CODE: u32 = 0x0800_0100;
/// Where [`image`] puts its `data`.
const DATA: u32 = 0x0800_0400;

// ---------------------------------------------------------------------------
// A small ARMv6-M assembler
// ---------------------------------------------------------------------------

/// Thumb-16, with labels, forward branches and a literal pool.
#[derive(Default)]
struct Asm {
    code: Vec<u16>,
    labels: BTreeMap<&'static str, usize>,
    /// (halfword index, label, condition or `None` for `B`)
    branches: Vec<(usize, &'static str, Option<u16>)>,
    /// (halfword index, register, value)
    literals: Vec<(usize, u16, u32)>,
}

const EQ: u16 = 0x0;
const NE: u16 = 0x1;
const HI: u16 = 0x8;

impl Asm {
    fn h(&mut self, half: u16) -> &mut Self {
        self.code.push(half);
        self
    }
    fn label(&mut self, name: &'static str) -> &mut Self {
        self.labels.insert(name, self.code.len());
        self
    }
    /// `LDR rt, =value`, from the pool.
    fn li(&mut self, rt: u16, value: u32) -> &mut Self {
        self.literals.push((self.code.len(), rt, value));
        self.h(0x4800 | rt << 8)
    }
    fn movs(&mut self, rd: u16, imm: u16) -> &mut Self {
        self.h(0x2000 | rd << 8 | imm)
    }
    fn adds(&mut self, rdn: u16, imm: u16) -> &mut Self {
        self.h(0x3000 | rdn << 8 | imm)
    }
    #[cfg_attr(not(feature = "machine-st31h320"), allow(dead_code))]
    fn subs(&mut self, rdn: u16, imm: u16) -> &mut Self {
        self.h(0x3800 | rdn << 8 | imm)
    }
    fn ands(&mut self, rdn: u16, rm: u16) -> &mut Self {
        self.h(0x4000 | rm << 3 | rdn)
    }
    fn eors(&mut self, rdn: u16, rm: u16) -> &mut Self {
        self.h(0x4040 | rm << 3 | rdn)
    }
    fn orrs(&mut self, rdn: u16, rm: u16) -> &mut Self {
        self.h(0x4300 | rm << 3 | rdn)
    }
    fn tst(&mut self, rn: u16, rm: u16) -> &mut Self {
        self.h(0x4200 | rm << 3 | rn)
    }
    /// `CMP rn, #imm`.
    fn cmp_i(&mut self, rn: u16, imm: u16) -> &mut Self {
        self.h(0x2800 | rn << 8 | imm)
    }
    /// `LDR rt, [rn, #off]`, `off` a multiple of four below 128.
    fn ldr(&mut self, rt: u16, rn: u16, off: u16) -> &mut Self {
        self.h(0x6800 | (off / 4) << 6 | rn << 3 | rt)
    }
    fn str(&mut self, rt: u16, rn: u16, off: u16) -> &mut Self {
        self.h(0x6000 | (off / 4) << 6 | rn << 3 | rt)
    }
    fn ldrb(&mut self, rt: u16, rn: u16) -> &mut Self {
        self.h(0x7800 | rn << 3 | rt)
    }
    fn b(&mut self, to: &'static str) -> &mut Self {
        self.branches.push((self.code.len(), to, None));
        self.h(0xe000)
    }
    fn bcc(&mut self, cond: u16, to: &'static str) -> &mut Self {
        self.branches.push((self.code.len(), to, Some(cond)));
        self.h(0xd000 | cond << 8)
    }
    fn bx_lr(&mut self) -> &mut Self {
        self.h(0x4770)
    }
    fn wfi(&mut self) -> &mut Self {
        self.h(0xbf30)
    }
    fn cpsie_i(&mut self) -> &mut Self {
        self.h(0xb662)
    }
    /// Spin until `bit` of the word at `[rn, #off]` is set, using r1 and r2.
    fn wait_set(&mut self, rn: u16, off: u16, bit: u16, label: &'static str) -> &mut Self {
        self.label(label).ldr(1, rn, off).movs(2, bit).tst(1, 2);
        self.bcc(EQ, label)
    }

    /// Resolve branches, append the literal pool, and return the bytes and
    /// each label's address.
    fn finish(&self, base: u32) -> (Vec<u8>, BTreeMap<&'static str, u32>) {
        let mut code = self.code.clone();
        if code.len() % 2 == 1 {
            code.push(0xbf00);
        }
        let pool = code.len();
        let mut pool_words: Vec<u32> = Vec::new();
        for &(at, rt, value) in &self.literals {
            let slot = pool_words
                .iter()
                .position(|v| *v == value)
                .unwrap_or_else(|| {
                    pool_words.push(value);
                    pool_words.len() - 1
                });
            let lit = base + 2 * pool as u32 + 4 * slot as u32;
            let pc = (base + 2 * at as u32 + 4) & !3;
            let off = (lit - pc) / 4;
            assert!(off < 256, "literal out of reach");
            code[at] = 0x4800 | rt << 8 | off as u16;
        }
        for &(at, to, cond) in &self.branches {
            let target = self.labels[to] as i32;
            let off = target - (at as i32 + 2);
            code[at] = match cond {
                None => {
                    assert!((-1024..1024).contains(&off));
                    0xe000 | (off as u16 & 0x7ff)
                }
                Some(c) => {
                    assert!((-128..128).contains(&off));
                    0xd000 | c << 8 | (off as u16 & 0xff)
                }
            };
        }
        let mut bytes: Vec<u8> = code.iter().flat_map(|h| h.to_le_bytes()).collect();
        for w in pool_words {
            bytes.extend_from_slice(&w.to_le_bytes());
        }
        let labels = self
            .labels
            .iter()
            .map(|(k, v)| (*k, base + 2 * *v as u32))
            .collect();
        (bytes, labels)
    }
}

/// A flash image: the vector table, `code` at [`CODE`], and `vectors`
/// naming which IRQ number runs which label.
fn image(asm: &Asm, irqs: &[(u32, &'static str)], data: &[u8]) -> Vec<u8> {
    let (code, labels) = asm.finish(CODE);
    let mut img = vec![0u8; (CODE - 0x0800_0000) as usize];
    img[0..4].copy_from_slice(&STACK.to_le_bytes());
    img[4..8].copy_from_slice(&(labels["reset"] | 1).to_le_bytes());
    for &(irq, label) in irqs {
        let at = 4 * (16 + irq) as usize;
        img[at..at + 4].copy_from_slice(&(labels[label] | 1).to_le_bytes());
    }
    img.extend_from_slice(&code);
    img.resize(0x400, 0xff);
    img.extend_from_slice(data);
    img
}

// ---------------------------------------------------------------------------
// Running
// ---------------------------------------------------------------------------

fn peek(m: &Machine, space: &str, addr: u32, width: Width) -> u64 {
    m.space(space)
        .unwrap_or_else(|| panic!("no space `{space}`"))
        .read(u64::from(addr), width, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("read {addr:#x} in {space}: {e:?}"))
}

fn rd(m: &Machine, addr: u32) -> u64 {
    peek(m, "mcu.mem", addr, Width::U32)
}

fn run_us(m: &mut Machine, us: u64) {
    m.run_for(GlobalTime::from_nanos(us * 1_000))
        .expect("it runs");
}

/// The catalog board running `firmware`, and the far end of USART2.
fn boot(firmware: Vec<u8>) -> (Machine, Arc<CharPort>) {
    let entry = catalog::machine("stm32f042").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    let m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("stm32f042 does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").expect("USART2 opened it");
    (m, console)
}

fn idle() -> Vec<u8> {
    let mut a = Asm::default();
    a.label("reset").b("reset");
    image(&a, &[], &[])
}

// ---------------------------------------------------------------------------
// The board
// ---------------------------------------------------------------------------

#[test]
fn the_board_realizes_with_rm0091_s_map_and_reset_values() {
    let (m, _console) = boot(idle());
    assert_eq!(rd(&m, 0x0800_0000), u64::from(STACK));
    assert_eq!(rd(&m, 0), u64::from(STACK), "the boot alias at zero");
    let want = [
        ("RCC_CR: HSI on and ready, HSITRIM 16", RCC, 0x83),
        ("RCC_CFGR", RCC + 0x04, 0),
        ("RCC_AHBENR: SRAM and FLITF", RCC + 0x14, 0x14),
        ("RCC_CSR: PORRSTF, PINRSTF", RCC + RCC_CSR, 0x0c00_0000),
        ("RCC_CR2: HSI14TRIM 16", RCC + 0x34, 0x80),
        ("FLASH_ACR", FLASH, 0x30),
        ("FLASH_CR: LOCK", FLASH + 0x10, 0x80),
        ("FLASH_OBR: factory option bytes", FLASH + 0x1c, 0x00ff_ff00),
    ];
    for (name, addr, value) in want {
        assert_eq!(rd(&m, addr), value, "{name}");
    }
    assert!(m.entropy_meters().is_empty(), "an F042 has no TRNG");
    assert_eq!(rd(&m, 0x4001_5800) & 0xfff, 0x445, "DBGMCU_IDCODE.DEV_ID");
    assert_eq!(
        peek(&m, "mcu.mem", 0x1fff_f7cc, Width::U16),
        32,
        "FLASH_SIZE, in KiB"
    );
    // The UID is seeded, not zero.
    let uid = [0x1fff_f7ac, 0x1fff_f7b0, 0x1fff_f7b4].map(|a| rd(&m, a));
    assert!(uid.iter().any(|w| *w != 0), "UID {uid:x?}");
}

/// A program that blinks PA5 from TIM3's update interrupt, one update every
/// `psc + 1` × 1000 clocks.
fn blink(prologue: impl FnOnce(&mut Asm), psc: u16) -> Vec<u8> {
    let mut a = Asm::default();
    a.label("reset");
    prologue(&mut a);
    // GPIOA and TIM3 clocks; SRAM and FLITF stay on.
    a.li(0, RCC).li(1, 0x14 | 1 << 17).str(1, 0, RCC_AHBENR);
    a.movs(1, 2).str(1, 0, RCC_APB1ENR);
    // PA5 as a push-pull output: MODER[11:10] = 01.
    a.li(0, GPIOA).ldr(1, 0, 0x00);
    a.li(2, 1 << 10).orrs(1, 2).str(1, 0, 0x00);
    a.li(0, TIM3);
    a.movs(1, psc).str(1, 0, 0x28);
    a.li(1, 999).str(1, 0, 0x2c);
    a.movs(1, 1).str(1, 0, 0x0c).str(1, 0, 0x00);
    // TIM3_IRQn is 16.
    a.li(0, NVIC_ISER).li(1, 1 << 16).str(1, 0, 0);
    a.cpsie_i();
    a.label("idle").wfi().b("idle");

    a.label("tim3");
    a.li(0, TIM3).movs(1, 0).str(1, 0, 0x10);
    a.li(0, GPIOA)
        .ldr(1, 0, 0x14)
        .movs(2, 0x20)
        .eors(1, 2)
        .str(1, 0, 0x14);
    a.li(0, COUNTER).ldr(1, 0, 0).adds(1, 1).str(1, 0, 0);
    a.bx_lr();
    image(&a, &[(16, "tim3")], &[])
}

/// Ten milliseconds of `firmware`: how many updates, and how many times PA5
/// changed at the millisecond samples.
fn updates(firmware: Vec<u8>) -> (u64, usize) {
    let (mut m, _console) = boot(firmware);
    let mut levels = Vec::new();
    for _ in 0..10 {
        run_us(&mut m, 1_000);
        levels.push(rd(&m, GPIOA + 0x14) & 0x20 != 0);
    }
    let toggles = levels.windows(2).filter(|w| w[0] != w[1]).count();
    (rd(&m, COUNTER), toggles)
}

#[test]
fn a_timer_interrupt_blinks_pa5_on_the_reset_clock() {
    // 8 MHz HSI / 8 / 1000: an update a millisecond.
    let (count, toggles) = updates(blink(|_| {}, 7));
    assert!((9..=11).contains(&count), "ten milliseconds: {count}");
    assert!(toggles >= 8, "PA5 blinks: {toggles} toggles");
}

#[test]
fn hsi48_as_sysclk_re_rates_the_timer() {
    // HSI48 on, wait for it, one wait state, then SW = 11. The timer is
    // programmed for 48 MHz: on the 8 MHz reset clock it would count one
    // update in six milliseconds.
    let (count, _) = updates(blink(
        |a| {
            a.li(0, FLASH).movs(1, 0x11).str(1, 0, 0x00);
            a.li(0, RCC).li(1, 1 << 16).str(1, 0, RCC_CR2);
            a.label("hsi48")
                .ldr(1, 0, RCC_CR2)
                .li(2, 1 << 17)
                .tst(1, 2)
                .bcc(EQ, "hsi48");
            a.movs(1, 3).str(1, 0, RCC_CFGR);
            a.label("sws")
                .ldr(1, 0, RCC_CFGR)
                .movs(2, 0x0c)
                .ands(1, 2)
                .cmp_i(1, 0x0c)
                .bcc(NE, "sws");
        },
        47,
    ));
    assert!(
        (9..=11).contains(&count),
        "ten milliseconds at 48 MHz: {count}"
    );
}

#[test]
fn usart2_is_the_console() {
    let mut a = Asm::default();
    a.label("reset");
    a.li(0, RCC).li(1, 1 << 17).str(1, 0, RCC_APB1ENR);
    // UE | TE.
    a.li(0, USART2).movs(1, 0x09).str(1, 0, 0x00);
    a.li(3, DATA);
    a.label("next").ldrb(1, 3).cmp_i(1, 0).bcc(EQ, "done");
    a.wait_set(0, 0x1c, 0x80, "txe");
    a.ldrb(1, 3).str(1, 0, 0x28).adds(3, 1).b("next");
    a.label("done").b("done");
    let (mut m, console) = boot(image(&a, &[], b"F0!\n\0"));
    run_us(&mut m, 10_000);
    assert_eq!(String::from_utf8_lossy(&console.drain()), "F0!\n");
}

#[test]
fn sysresetreq_resets_the_board_and_latches_its_cause() {
    // Count boots in SRAM, which a warm reset keeps, and ask for a reset
    // on the first. With `system-reset` the core restarts at once through
    // `cpu.reset` and again when the machine reset lands at the quantum
    // boundary, so the second and later boots stop.
    let mut a = Asm::default();
    a.label("reset");
    a.li(0, COUNTER).ldr(1, 0, 0).adds(1, 1).str(1, 0, 0);
    a.cmp_i(1, 1).bcc(HI, "done");
    a.li(0, AIRCR).li(1, 0x05fa_0004).str(1, 0, 0);
    a.label("done").b("done");
    let (mut m, _console) = boot(image(&a, &[], &[]));
    run_us(&mut m, 2_000);
    let boots = rd(&m, COUNTER);
    assert!((2..=3).contains(&boots), "{boots} boots");
    assert_eq!(
        rd(&m, RCC + RCC_CSR) >> 24,
        0x1c,
        "SFTRSTF | PORRSTF | PINRSTF"
    );
}

#[test]
fn a_snapshot_round_trips_on_the_board() {
    let firmware = blink(|_| {}, 7);
    let (mut m, _console) = boot(firmware.clone());
    run_us(&mut m, 3_500);
    let saved = m.save().expect("a snapshot");
    let (mut restored, _console) = boot(firmware);
    restored.load(&saved).expect("it loads");
    assert_eq!(restored.save().expect("a snapshot"), saved);
    run_us(&mut m, 2_000);
    run_us(&mut restored, 2_000);
    assert_eq!(
        restored.state_hash().expect("a hash"),
        m.state_hash().expect("a hash")
    );
}

// ---------------------------------------------------------------------------
// Two chips: the Ledger Nano S pairing
// ---------------------------------------------------------------------------

/// The F042 and the ST31H320 as a Nano S carries them: USART1 in Smartcard
/// mode on IO, PA10 on RST. Both chips come from the catalog's templates.
#[cfg(feature = "machine-st31h320")]
const PAIR: &str = r#"
include "stm32f042-chip.machine"
include "st31h320-chip.machine"

machine "f042-st31" {
  instance mcu = stm32f042(firmware = "mcu-flash", usart1-link = "iso7816")
  instance se  = st31h320(link = "iso7816", side = "b", ext-hz = 12000000)
  wire mcu.gpioa.p10 -> se.sec.rst-pin { pull = "down" }
}
"#;

/// `tests/fixtures/st31h320/standby.s`, as `tests/st31h320_board.rs` has
/// it: sleeps in standby until a character arrives on IO, then stores it at
/// `0x2000_100C` and `0x5CA1_AB1E` at `0x2000_1010`.
#[cfg(feature = "machine-st31h320")]
const STANDBY: [u8; 152] = [
    0x19, 0x48, 0x02, 0x21, 0x01, 0x60, 0x19, 0x4f, 0x19, 0x48, 0x00, 0x21, 0x01, 0x60, 0x19, 0x48,
    0x04, 0x21, 0x01, 0x60, 0x18, 0x48, 0x04, 0x21, 0x81, 0x60, 0x01, 0x21, 0x41, 0x62, 0x00, 0x21,
    0x81, 0x62, 0x05, 0x21, 0x81, 0x60, 0x15, 0x48, 0x15, 0x49, 0xc1, 0x60, 0x15, 0x49, 0x41, 0x60,
    0x01, 0x21, 0x81, 0x60, 0x01, 0x68, 0x39, 0x60, 0x13, 0x4a, 0x04, 0x21, 0x11, 0x60, 0x40, 0xbf,
    0x20, 0xbf, 0x20, 0xbf, 0x01, 0x68, 0x79, 0x60, 0x00, 0x21, 0x11, 0x60, 0x0f, 0x48, 0x01, 0x68,
    0xb9, 0x60, 0x09, 0x48, 0x81, 0x6a, 0x00, 0x29, 0xfc, 0xd0, 0x0d, 0x48, 0x01, 0x78, 0xf9, 0x60,
    0x0c, 0x49, 0x39, 0x61, 0xfe, 0xe7, 0x00, 0x00, 0x08, 0x2b, 0x00, 0x40, 0x00, 0x10, 0x00, 0x20,
    0x94, 0x55, 0x00, 0x40, 0x94, 0x21, 0x00, 0x40, 0x00, 0x25, 0x00, 0x40, 0x00, 0x20, 0x00, 0x40,
    0x00, 0x02, 0x00, 0x00, 0xff, 0xff, 0x00, 0x00, 0x10, 0xed, 0x00, 0xe0, 0x80, 0x27, 0x00, 0x40,
    0x00, 0xc0, 0x00, 0x41, 0x1e, 0xab, 0xa1, 0x5c,
];

#[cfg(feature = "machine-st31h320")]
#[test]
fn an_f042_wakes_an_st31_over_its_smartcard_line() {
    let mut a = Asm::default();
    a.label("reset");
    // GPIOA and USART1 clocks.
    a.li(0, RCC).li(1, 0x14 | 1 << 17).str(1, 0, RCC_AHBENR);
    a.li(1, 1 << 14).str(1, 0, RCC_APB2ENR);
    // PA10 a push-pull output, driven high: the SE's RST released.
    a.li(0, GPIOA).ldr(1, 0, 0x00);
    a.li(2, 1 << 20).orrs(1, 2).str(1, 0, 0x00);
    a.li(1, 1 << 10).str(1, 0, 0x18);
    // USART1 in Smartcard mode: BRR 372 (one ETU of a 1 MHz card clock at
    // 8 MHz PCLK, near enough), CR3.SCEN, then UE | TE | RE.
    a.li(0, USART1).li(1, 372).str(1, 0, 0x0c);
    a.movs(1, 0x20).str(1, 0, 0x08);
    a.movs(1, 0x0d).str(1, 0, 0x00);
    // Give the SE time to boot and fall asleep, then send one byte.
    a.li(3, 40_000);
    a.label("wait").subs(3, 1).bcc(NE, "wait");
    a.movs(1, 0x5a).str(1, 0, 0x28);
    a.label("done").b("done");

    let mut flash = vec![0xffu8; 0x100];
    flash.extend_from_slice(&STANDBY);
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options
        .realize
        .media
        .insert("mcu-flash", image(&a, &[], &[]));
    options.realize.media.insert("st31-flash", flash);
    let registry = catalog::registry().expect("a registry");
    // `build` resolves `include` through the catalog's shipped descriptions
    // (`BuildOptions::includes`, filled by `build_options`).
    let mut m = rsemu::machine::build("f042-st31.machine", PAIR, &registry, &options)
        .unwrap_or_else(|e| panic!("the pair does not realize: {e}"));
    assert!(m.device("mcu.cpu").is_some() && m.device("se.sec").is_some());

    let se = |m: &Machine, addr| peek(m, "se.mem", addr, Width::U32);
    let mut elapsed = 0;
    while se(&m, 0x2000_1010) != 0x5ca1_ab1e && elapsed < 100_000 {
        run_us(&mut m, 1_000);
        elapsed += 1_000;
    }
    assert_eq!(
        se(&m, 0x2000_1010),
        0x5ca1_ab1e,
        "the SE never finished ({elapsed} us)"
    );
    assert_eq!(se(&m, 0x2000_1008) & 4, 4, "STBY_STAT.IART_WAKEUP");
    assert_eq!(se(&m, 0x2000_100c), 0x5a, "the byte the F042 sent");

    // One random source on the board, and it is the ST31's: the F042 has no
    // TRNG.
    let meters: Vec<&str> = m.entropy_meters().into_iter().map(|(p, _)| p).collect();
    assert_eq!(meters, ["se.sec"]);
    assert!(m.entropy_meter("se.sec").is_some());
}
