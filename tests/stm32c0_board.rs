//! The `stm32c011` board, end to end, with no corpus.
//!
//! * The board realizes out of the catalog with RM0490's memory map and
//!   reset values where firmware looks first.
//! * A bare-metal image **blinks a GPIO under a timer interrupt**: TIM3's
//!   update, through `wire tim3.irq -> cpu.irq16`, toggles PA5 once a
//!   millisecond on a Cortex-M0+ running from the 12 MHz reset clock.
//! * Two C011s on one board (`machines/tests/stm32c011-pair.machine`, the
//!   chip `template` instantiated twice): **an I2C transaction from the
//!   second machine round-trips** — `main`'s I2C1, a master, writes four
//!   bytes to `copro`'s I2C1, a slave whose firmware stores them, and reads
//!   four back, which that firmware sends inverted. Both directions are
//!   checked in both chips' SRAM.
//! * The same pair with a **blank** `copro`: it fails the empty check and
//!   boots the system bootloader, and `main`, as the host, installs an
//!   application over I2C with AN4221's frames — Get ID, the mass erase,
//!   two 256-byte Write Memory blocks (block 0 last), Read Memory, Go — after
//!   which the application blinks PA5.
//!
//! Every program here is ARMv6-M Thumb, assembled by the few helpers below
//! (encodings from the ARMv6-M ARM, DDI 0419E, A6.7). Addresses and bits are
//! `stm32c011xx.h`'s (cmsis-device-c0 v1.4.1, Apache-2.0); reset values are
//! RM0490 Rev 6's.

#![cfg(feature = "machine-stm32c011")]

use std::collections::BTreeMap;

use rsemu::core::Registry;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::sources::MemoryLoader;
use rsemu::machine::{BuildOptions, Machine, catalog};

const RCC: u32 = 0x4002_1000;
const RCC_IOPENR: u32 = 0x34;
const RCC_APBENR1: u32 = 0x3c;
const GPIOA: u32 = 0x5000_0000;
const TIM3: u32 = 0x4000_0400;
const I2C1: u32 = 0x4000_5400;
const NVIC_ISER: u32 = 0xe000_e100;

const SRAM: u32 = 0x2000_0000;
/// The top of the 6 KiB of SRAM: the initial stack pointer.
const STACK: u32 = SRAM + 0x1800;
/// Where the programs keep a counter, a buffer and a "done" mark.
const COUNTER: u32 = SRAM + 0x100;
const BUF: u32 = SRAM + 0x200;
const MARK: u32 = SRAM + 0x300;
const DONE: u64 = 0xa5;

/// Code starts after the vector table: 16 system entries and 32 IRQs.
const CODE: u32 = 0x0800_0100;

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
    fn subs(&mut self, rdn: u16, imm: u16) -> &mut Self {
        self.h(0x3800 | rdn << 8 | imm)
    }
    fn mov(&mut self, rd: u16, rm: u16) -> &mut Self {
        self.h(0x4600 | rm << 3 | rd)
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
    /// `CMP rn, rm`, both low registers.
    fn cmp(&mut self, rn: u16, rm: u16) -> &mut Self {
        self.h(0x4280 | rm << 3 | rn)
    }
    /// `LSLS rd, rm, #imm`.
    fn lsls(&mut self, rd: u16, rm: u16, imm: u16) -> &mut Self {
        self.h(imm << 6 | rm << 3 | rd)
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
    fn strb(&mut self, rt: u16, rn: u16) -> &mut Self {
        self.h(0x7000 | rn << 3 | rt)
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

/// Where [`image`] puts its `data`.
const DATA: u32 = 0x0800_0400;

// ---------------------------------------------------------------------------
// Running
// ---------------------------------------------------------------------------

fn peek(m: &Machine, space: &str, addr: u32, width: Width) -> u64 {
    m.space(space)
        .unwrap_or_else(|| panic!("no space `{space}`"))
        .read(u64::from(addr), width, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("read {addr:#x} in {space}: {e:?}"))
}

fn run_us(m: &mut Machine, us: u64) {
    m.run_for(GlobalTime::from_nanos(us * 1_000))
        .expect("it runs");
}

fn boot(firmware: Vec<u8>) -> Machine {
    let entry = catalog::machine("stm32c011").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("stm32c011 does not realize: {e}"))
}

// ---------------------------------------------------------------------------
// The board
// ---------------------------------------------------------------------------

#[test]
fn the_board_realizes_with_rm0490_s_map_and_reset_values() {
    let mut a = Asm::default();
    a.label("reset").b("reset");
    let m = boot(image(&a, &[], &[]));
    let rd = |addr| peek(&m, "mem", addr, Width::U32);
    assert_eq!(rd(0x0800_0000), u64::from(STACK));
    assert_eq!(rd(0x0000_0000), u64::from(STACK), "the boot alias at zero");
    assert_eq!(
        rd(RCC),
        0x0000_1540,
        "RCC_CR: HSI48 on and ready, HSIDIV /4"
    );
    assert_eq!(rd(RCC + 0x38), 0x0000_0100, "RCC_AHBENR: the flash");
    assert_eq!(rd(0x4002_2000), 0x0004_0600, "FLASH_ACR");
    assert_eq!(rd(0x4002_2014), 0xc000_0000, "FLASH_CR: both locks");
    assert_eq!(rd(0x4002_2020), 0x3fef_feaa, "FLASH_OPTR, as shipped");
    assert_eq!(rd(0x4001_5800) & 0xfff, 0x443, "DBG_IDCODE.DEV_ID");
    assert_eq!(
        peek(&m, "mem", 0x1fff_75a0, Width::U16),
        32,
        "FLASHSIZE_BASE, in KiB"
    );
    assert_eq!(rd(0x1fff_7500) & 0xf, 4, "PCKR: TSSOP20");
}

#[test]
fn a_timer_interrupt_blinks_pa5() {
    let mut a = Asm::default();
    a.label("reset");
    // GPIOA and TIM3 clocks.
    a.li(0, RCC).movs(1, 1).str(1, 0, RCC_IOPENR as u16);
    a.movs(1, 2).str(1, 0, RCC_APBENR1 as u16);
    // PA5 as a push-pull output: MODER[11:10] = 01.
    a.li(0, GPIOA).ldr(1, 0, 0x00);
    a.li(2, !(3 << 10)).ands(1, 2);
    a.li(2, 1 << 10).orrs(1, 2).str(1, 0, 0x00);
    // TIM3: 12 MHz / 12 / 1000 = an update every millisecond.
    a.li(0, TIM3);
    a.movs(1, 11).str(1, 0, 0x28);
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

    let mut m = boot(image(&a, &[(16, "tim3")], &[]));
    let mut levels = Vec::new();
    for _ in 0..10 {
        run_us(&mut m, 1_000);
        levels.push(peek(&m, "mem", GPIOA + 0x14, Width::U32) & 0x20 != 0);
    }
    let count = peek(&m, "mem", COUNTER, Width::U32);
    assert!(
        (9..=11).contains(&count),
        "one update a millisecond, ten milliseconds: {count}"
    );
    let toggles = levels.windows(2).filter(|w| w[0] != w[1]).count();
    assert!(toggles >= 8, "PA5 blinks: {levels:?}");
    // The pin itself follows ODR, through the port's mux.
    assert_eq!(
        peek(&m, "mem", GPIOA + 0x10, Width::U32) & 0x20,
        peek(&m, "mem", GPIOA + 0x14, Width::U32) & 0x20,
        "IDR reads back the driven level"
    );
}

// ---------------------------------------------------------------------------
// Two chips on one bus
// ---------------------------------------------------------------------------

/// The slave's seven-bit address, shifted into `OAR1`/`CR2.SADD` form.
const ADDR8: u32 = 0x42 << 1;
/// 100 kHz from 12 MHz: PRESC = 2, SCLL = 19, SCLH = 15 (RM0490 §24.4.10).
const TIMINGR: u32 = 0x2000_0f13;
const PAYLOAD: [u8; 4] = [0x11, 0x5a, 0xc3, 0x7e];

const ISR: u16 = 0x18;
const ICR: u16 = 0x1c;
const ISR_TXIS: u16 = 1 << 1;
const ISR_RXNE: u16 = 1 << 2;
const ISR_ADDR: u16 = 1 << 3;
const ISR_NACKF: u16 = 1 << 4;
const ISR_STOPF: u16 = 1 << 5;

/// Clock I2C1, program its timing, and leave its base in r4.
fn i2c_init(a: &mut Asm) {
    a.li(0, RCC).li(1, 1 << 21).str(1, 0, RCC_APBENR1 as u16);
    a.li(4, I2C1).li(1, TIMINGR).str(1, 4, 0x10);
}

/// The master: write [`PAYLOAD`], retrying while nobody answers, then read
/// four bytes into [`BUF`] and leave the mark.
fn master() -> Vec<u8> {
    let mut a = Asm::default();
    a.label("reset");
    i2c_init(&mut a);
    a.movs(1, 1).str(1, 4, 0x00); // PE
    a.label("write");
    // SADD, NBYTES = 4, AUTOEND, START; RD_WRN = 0.
    a.li(1, ADDR8 | 4 << 16 | 1 << 25 | 1 << 13).str(1, 4, 0x04);
    a.li(5, DATA).movs(6, 4);
    a.label("wbyte").ldr(1, 4, ISR).movs(2, ISR_NACKF).tst(1, 2);
    a.bcc(NE, "nack");
    a.movs(2, ISR_TXIS).tst(1, 2).bcc(EQ, "wbyte");
    a.ldrb(1, 5)
        .str(1, 4, 0x28)
        .adds(5, 1)
        .subs(6, 1)
        .bcc(NE, "wbyte");
    a.wait_set(4, ISR, ISR_STOPF, "wstop");
    a.str(2, 4, ICR).b("read");
    // Not there yet: wait for the STOP the hardware sends, clear, retry.
    a.wait_set(4, ISR, ISR_STOPF, "nack");
    a.movs(1, ISR_NACKF | ISR_STOPF).str(1, 4, ICR).b("write");

    a.label("read");
    a.li(1, ADDR8 | 1 << 10 | 4 << 16 | 1 << 25 | 1 << 13)
        .str(1, 4, 0x04);
    a.li(5, BUF).movs(6, 4);
    a.wait_set(4, ISR, ISR_RXNE, "rbyte");
    a.ldr(1, 4, 0x24)
        .strb(1, 5)
        .adds(5, 1)
        .subs(6, 1)
        .bcc(NE, "rbyte");
    a.wait_set(4, ISR, ISR_STOPF, "rstop");
    a.str(2, 4, ICR);
    a.li(0, MARK).movs(1, DONE as u16).str(1, 0, 0);
    a.label("done").b("done");
    image(&a, &[], &PAYLOAD)
}

/// The slave at 0x42: what a master writes goes to [`BUF`]; what a master
/// reads is that, inverted.
fn slave() -> Vec<u8> {
    let mut a = Asm::default();
    a.label("reset");
    i2c_init(&mut a);
    a.li(1, 1 << 15 | ADDR8).str(1, 4, 0x08); // OAR1: OA1EN, OA1
    a.movs(1, 1).str(1, 4, 0x00); // PE
    a.li(7, BUF);
    a.label("idle").ldr(1, 4, ISR).movs(2, ISR_ADDR).tst(1, 2);
    a.bcc(EQ, "idle");
    a.str(2, 4, ICR); // ADDRCF; the stretch ends
    a.mov(5, 7);
    a.li(2, 1 << 16).tst(1, 2).bcc(NE, "tx"); // ISR.DIR

    a.label("rx").ldr(1, 4, ISR).movs(2, ISR_RXNE).tst(1, 2);
    a.bcc(EQ, "rx_stop");
    a.ldr(1, 4, 0x24).strb(1, 5).adds(5, 1).b("rx");
    a.label("rx_stop")
        .movs(2, ISR_STOPF)
        .tst(1, 2)
        .bcc(EQ, "rx");
    a.str(2, 4, ICR).b("idle");

    a.label("tx").ldr(1, 4, ISR).movs(2, ISR_TXIS).tst(1, 2);
    a.bcc(EQ, "tx_nack");
    a.ldrb(1, 5)
        .movs(2, 0xff)
        .eors(1, 2)
        .str(1, 4, 0x28)
        .adds(5, 1)
        .b("tx");
    a.label("tx_nack")
        .movs(2, ISR_NACKF)
        .tst(1, 2)
        .bcc(EQ, "tx_stop");
    a.str(2, 4, ICR);
    a.label("tx_stop")
        .movs(2, ISR_STOPF)
        .tst(1, 2)
        .bcc(EQ, "tx");
    a.str(2, 4, ICR);
    // Flush whatever was loaded for a byte the master never took.
    a.movs(2, 1).str(2, 4, ISR).b("idle");
    image(&a, &[], &[])
}

#[test]
fn an_i2c_transaction_from_a_second_machine_round_trips() {
    let chip = include_str!("../machines/stm32c011-chip.machine");
    let board = include_str!("../machines/tests/stm32c011-pair.machine");
    let mut loader = MemoryLoader::new().with("stm32c011-chip.machine", chip);
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("main", master());
    options.realize.media.insert("copro", slave());
    let registry = catalog::registry().expect("a registry");
    let mut m = rsemu::machine::build_with_includes(
        "stm32c011-pair.machine",
        board,
        &mut loader,
        &registry,
        &options,
    )
    .unwrap_or_else(|e| panic!("the pair does not realize: {e}"));
    assert!(m.device("main.cpu").is_some() && m.device("copro.cpu").is_some());

    // Two START/address/four-byte/STOP legs at 100 kHz are under a
    // millisecond; the loop is a condition so a slower scheduler only waits.
    let mut elapsed = 0;
    while peek(&m, "main.mem", MARK, Width::U32) != DONE && elapsed < 50_000 {
        run_us(&mut m, 500);
        elapsed += 500;
    }
    assert_eq!(
        peek(&m, "main.mem", MARK, Width::U32),
        DONE,
        "the master never finished ({elapsed} us)"
    );
    let bytes = |space: &str| -> Vec<u8> {
        (0..4)
            .map(|i| peek(&m, space, BUF + i, Width::U8) as u8)
            .collect()
    };
    assert_eq!(
        bytes("copro.mem"),
        PAYLOAD,
        "the slave firmware got the write"
    );
    let back: Vec<u8> = PAYLOAD.iter().map(|b| !b).collect();
    assert_eq!(bytes("main.mem"), back, "and answered the read");
}

// ---------------------------------------------------------------------------
// The system bootloader, driven by the other chip
// ---------------------------------------------------------------------------

/// AN2606 Table 11: the C011 bootloader's seven-bit address, as `CR2.SADD`.
const BL_SADD: u32 = 0x64 << 1;
const CR2_RD_WRN: u32 = 1 << 10;
const CR2_START: u32 = 1 << 13;
const CR2_RELOAD: u32 = 1 << 24;
const CR2_AUTOEND: u32 = 1 << 25;
const ISR_TCR: u16 = 1 << 7;
/// AN4221 §2.
const BL_ACK: u16 = 0x79;
const BL_BUSY: u16 = 0x76;
const FAILED: u64 = 0xee;

/// The script the host runs, one op at a time. `0`: done.
const OP_DONE: u8 = 0;
/// `1, len (two bytes, little-endian), bytes`: one Send frame.
const OP_SEND: u8 = 1;
/// `2`: one Wait-for-ACK frame, polled again while it reads BUSY.
const OP_ACK: u8 = 2;
/// `3, n`: one Receive frame of `n` bytes, kept at [`BUF`] onwards.
const OP_RECV: u8 = 3;

/// `CR2` for the next stretch of a Send frame: at most 255 bytes, with
/// `RELOAD` while more than that remain (RM0490 §24.4.9). `r7` holds what
/// remains; clobbers r0 and r1.
fn send_cr2(a: &mut Asm, start: bool, big: &'static str, set: &'static str) {
    let start = if start { CR2_START } else { 0 };
    a.movs(0, 255).cmp(7, 0).bcc(HI, big);
    a.mov(0, 7).li(1, BL_SADD | CR2_AUTOEND | start).b(set);
    a.label(big).li(1, BL_SADD | CR2_RELOAD | start);
    a.label(set).lsls(0, 0, 16).orrs(0, 1).str(0, 4, 0x04);
}

/// The host: an AN4221 interpreter over I2C1. It runs the script at
/// [`DATA`] and leaves [`DONE`] at [`MARK`], or [`FAILED`] and the byte it
/// choked on at `MARK + 4`.
fn host(script: &[u8]) -> Vec<u8> {
    let mut a = Asm::default();
    a.label("reset");
    i2c_init(&mut a);
    a.movs(1, 1).str(1, 4, 0x00); // PE
    a.li(5, DATA).li(6, BUF);

    a.label("next").ldrb(0, 5).adds(5, 1);
    a.cmp_i(0, u16::from(OP_SEND)).bcc(EQ, "send");
    a.cmp_i(0, u16::from(OP_ACK)).bcc(EQ, "ack");
    a.cmp_i(0, u16::from(OP_RECV)).bcc(EQ, "recv");
    a.li(0, MARK).movs(1, DONE as u16).str(1, 0, 0);
    a.label("done").b("done");

    // Send: r7 = what remains, r3 and r8 the frame's start and length, for
    // a retry.
    a.label("send").ldrb(7, 5).adds(5, 1).ldrb(0, 5).adds(5, 1);
    a.lsls(0, 0, 8).orrs(7, 0);
    a.mov(3, 5).h(0x46b8); // MOV r8, r7
    a.label("sstart");
    send_cr2(&mut a, true, "sbig", "sset");
    a.label("sbyte").cmp_i(7, 0).bcc(EQ, "sstop");
    a.ldr(1, 4, ISR)
        .movs(2, ISR_NACKF)
        .tst(1, 2)
        .bcc(NE, "snack");
    a.movs(2, ISR_TCR).tst(1, 2).bcc(NE, "sreload");
    a.movs(2, ISR_TXIS).tst(1, 2).bcc(EQ, "sbyte");
    a.ldrb(0, 5)
        .str(0, 4, 0x28)
        .adds(5, 1)
        .subs(7, 1)
        .b("sbyte");
    a.label("sreload");
    send_cr2(&mut a, false, "rbig", "rset");
    a.b("sbyte");
    a.wait_set(4, ISR, ISR_STOPF, "sstop");
    a.str(2, 4, ICR).b("next");
    // Not listening (still busy): wait out the STOP, and send it again.
    a.wait_set(4, ISR, ISR_STOPF, "snack");
    a.movs(1, ISR_NACKF | ISR_STOPF).str(1, 4, ICR);
    a.mov(5, 3).h(0x4647); // MOV r7, r8
    a.b("sstart");

    // Wait for ACK: one byte, again while it is BUSY.
    a.label("ack")
        .li(1, BL_SADD | CR2_RD_WRN | 1 << 16 | CR2_AUTOEND | CR2_START)
        .str(1, 4, 0x04);
    a.label("arx")
        .ldr(1, 4, ISR)
        .movs(2, ISR_NACKF)
        .tst(1, 2)
        .bcc(NE, "anack");
    a.movs(2, ISR_RXNE).tst(1, 2).bcc(EQ, "arx");
    a.ldr(0, 4, 0x24);
    a.wait_set(4, ISR, ISR_STOPF, "astop");
    a.str(2, 4, ICR);
    a.cmp_i(0, BL_BUSY).bcc(EQ, "ack");
    a.cmp_i(0, BL_ACK).bcc(EQ, "next");
    a.li(1, MARK)
        .str(0, 1, 4)
        .movs(0, FAILED as u16)
        .str(0, 1, 0);
    a.label("hang").b("hang");
    a.wait_set(4, ISR, ISR_STOPF, "anack");
    a.movs(1, ISR_NACKF | ISR_STOPF).str(1, 4, ICR).b("ack");

    // Receive n bytes into the buffer.
    a.label("recv").ldrb(7, 5).adds(5, 1);
    a.mov(0, 7).lsls(0, 0, 16);
    a.li(1, BL_SADD | CR2_RD_WRN | CR2_AUTOEND | CR2_START)
        .orrs(0, 1)
        .str(0, 4, 0x04);
    a.wait_set(4, ISR, ISR_RXNE, "rbyte");
    a.ldr(0, 4, 0x24)
        .strb(0, 6)
        .adds(6, 1)
        .subs(7, 1)
        .bcc(NE, "rbyte");
    a.wait_set(4, ISR, ISR_STOPF, "rstop");
    a.str(2, 4, ICR).b("next");
    image(&a, &[], script)
}

/// AN4221's frames, as a script for [`host`].
#[derive(Default)]
struct Script(Vec<u8>);

impl Script {
    fn send(&mut self, bytes: &[u8]) -> &mut Self {
        self.0.push(OP_SEND);
        self.0
            .extend_from_slice(&(bytes.len() as u16).to_le_bytes());
        self.0.extend_from_slice(bytes);
        self
    }
    fn ack(&mut self) -> &mut Self {
        self.0.push(OP_ACK);
        self
    }
    fn recv(&mut self, n: u8) -> &mut Self {
        self.0.extend_from_slice(&[OP_RECV, n]);
        self
    }
    /// Command frame, and its ACK.
    fn command(&mut self, cmd: u8) -> &mut Self {
        self.send(&[cmd, !cmd]).ack()
    }
    /// Address frame, and its ACK.
    fn address(&mut self, addr: u32) -> &mut Self {
        let b = addr.to_be_bytes();
        self.send(&[b[0], b[1], b[2], b[3], b[0] ^ b[1] ^ b[2] ^ b[3]])
            .ack()
    }
    /// No-Stretch Write Memory of one block, polled through BUSY.
    fn write(&mut self, addr: u32, data: &[u8]) -> &mut Self {
        self.command(0x32).address(addr);
        let mut frame = vec![(data.len() - 1) as u8];
        frame.extend_from_slice(data);
        frame.push(frame.iter().fold(0, |x, b| x ^ b));
        self.send(&frame).ack()
    }
}

/// The application the host installs: PA5 toggled, and a counter bumped,
/// on every pass of a delay loop. No interrupts, so `VTOR` can stay where
/// the bootloader left it.
fn blinker() -> Vec<u8> {
    let mut a = Asm::default();
    a.label("reset");
    a.li(0, RCC).movs(1, 1).str(1, 0, RCC_IOPENR as u16);
    a.li(0, GPIOA).ldr(1, 0, 0x00);
    a.li(2, !(3 << 10)).ands(1, 2);
    a.li(2, 1 << 10).orrs(1, 2).str(1, 0, 0x00);
    a.li(4, COUNTER).movs(1, 0).str(1, 4, 0);
    a.label("blink");
    a.ldr(1, 0, 0x14).movs(2, 0x20).eors(1, 2).str(1, 0, 0x14);
    a.ldr(1, 4, 0).adds(1, 1).str(1, 4, 0);
    a.li(3, 2000);
    a.label("delay").subs(3, 1).bcc(NE, "delay");
    a.b("blink");
    let mut img = image(&a, &[], &[]);
    img.truncate(0x200);
    img
}

#[test]
fn a_host_chip_installs_firmware_through_the_system_bootloader_and_it_runs() {
    let app = blinker();
    assert_eq!(app.len(), 512, "two 256-byte blocks");
    let mut script = Script::default();
    // Get ID: ACK, N = 1 and the PID, ACK.
    script.command(0x02).recv(3).ack();
    // No-Stretch mass erase, polled through BUSY.
    script.command(0x45).send(&[0xff, 0xff, 0x00]).ack();
    // Block 1 first and block 0 last, so that a part losing power half way
    // through still fails the empty check and boots the bootloader again.
    script.write(0x0800_0100, &app[256..]);
    script.write(0x0800_0000, &app[..256]);
    // Read the first sixteen bytes back.
    script.command(0x11).address(0x0800_0000);
    script.send(&[0x0f, 0xf0]).ack().recv(16);
    // Go.
    script.command(0x21).address(0x0800_0000);
    script.0.push(OP_DONE);

    let chip = include_str!("../machines/stm32c011-chip.machine");
    let board = include_str!("../machines/tests/stm32c011-pair.machine");
    let mut loader = MemoryLoader::new().with("stm32c011-chip.machine", chip);
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("main", host(&script.0));
    // A blank part, as the factory ships it.
    options.realize.media.insert("copro", Vec::new());
    let registry = catalog::registry().expect("a registry");
    let mut m = rsemu::machine::build_with_includes(
        "stm32c011-pair.machine",
        board,
        &mut loader,
        &registry,
        &options,
    )
    .unwrap_or_else(|e| panic!("the pair does not realize: {e}"));

    // A blank copro fails the empty check and boots its bootloader: system
    // memory is at zero, and its reset vector is the ROM's. (SYSCFG's own
    // registers read zero until the firmware clocks it; the alias does not.)
    assert_eq!(
        peek(&m, "copro.mem", 0x4002_2000, Width::U32) & 1 << 16,
        1 << 16,
        "FLASH_ACR.EMPTY"
    );
    assert_eq!(peek(&m, "copro.mem", 0x0000_0004, Width::U32), 0x1fff_00c1);
    assert_eq!(peek(&m, "copro.mem", 0x0800_0000, Width::U32), 0xffff_ffff);
    // And the main chip, which has firmware, boots it.
    assert_eq!(
        peek(&m, "main.mem", 0x0000_0000, Width::U32),
        u64::from(STACK)
    );

    // About 600 bytes at 100 kHz and a 22 ms mass erase.
    let mut elapsed = 0;
    while peek(&m, "main.mem", MARK, Width::U32) == 0 && elapsed < 500_000 {
        run_us(&mut m, 1_000);
        elapsed += 1_000;
    }
    assert_eq!(
        peek(&m, "main.mem", MARK, Width::U32),
        DONE,
        "the host never finished ({elapsed} us; it choked on {:#x})",
        peek(&m, "main.mem", MARK + 4, Width::U32)
    );
    let got: Vec<u8> = (0..19)
        .map(|i| peek(&m, "main.mem", BUF + i, Width::U8) as u8)
        .collect();
    assert_eq!(&got[..3], &[0x01, 0x04, 0x43], "Get ID: the C011's 0x443");
    assert_eq!(&got[3..], &app[..16], "Read Memory");
    let flash: Vec<u8> = (0..512)
        .map(|i| peek(&m, "copro.mem", 0x0800_0000 + i, Width::U8) as u8)
        .collect();
    assert_eq!(flash, app, "the flash holds the image");

    // And the application runs: PA5 blinks and the counter climbs.
    run_us(&mut m, 100);
    let before = peek(&m, "copro.mem", COUNTER, Width::U32);
    let mut levels = Vec::new();
    for _ in 0..8 {
        run_us(&mut m, 500);
        levels.push(peek(&m, "copro.mem", GPIOA + 0x14, Width::U32) & 0x20 != 0);
    }
    let after = peek(&m, "copro.mem", COUNTER, Width::U32);
    assert!(
        after > before + 4,
        "the application runs: {before} -> {after}"
    );
    assert!(
        levels.windows(2).any(|w| w[0] != w[1]),
        "PA5 blinks: {levels:?}"
    );
    // What the bootloader leaves: system memory still at zero, so the
    // application owns VTOR (AN4221 §2.5).
    assert_eq!(peek(&m, "copro.mem", 0x0000_0004, Width::U32), 0x1fff_00c1);
}

// ---------------------------------------------------------------------------
// The chip template from another crate, and its NRST pad
// ---------------------------------------------------------------------------

#[test]
fn the_chip_template_ships_with_the_catalog() {
    let text = include_str!("../machines/stm32c011-chip.machine");
    for name in ["stm32c011", "stm32c011-chip", "stm32c011-chip.machine"] {
        assert_eq!(catalog::template(name), Some(text), "{name}");
    }
    assert!(
        catalog::templates()
            .iter()
            .any(|(stem, _)| *stem == "stm32c011-chip")
    );
    assert_eq!(catalog::template("stm32c011-board"), None);
}

/// A board no catalog knows: the C011 as an instance, its NRST on an
/// open-drain pin of a GPIO port the test drives through `ctl`. Built with
/// [`rsemu::machine::build`], whose only loader is the catalog's shipped
/// descriptions (`BuildOptions::includes`, from `catalog::build_options`).
const NRST_BOARD: &str = r#"
include "stm32c011-chip.machine"

machine "nrst-board" {
  space ctl { width = 32 }
  object pins "st.gpio" { variant = "wb" }
  map ctl 0x0 size 0x2c = pins

  instance gpu = stm32c011(firmware = "gpu-firmware", system-reset = false)
  wire pins.p6 -> gpu.rcc.nrst { pull = "up" }
}
"#;

/// `RCC_CSR2`: the reset flags (RM0490). `RMVF` clears them.
const RCC_CSR2: u16 = 0x60;
const CSR2_RMVF: u32 = 1 << 23;
const CSR2_PINRSTF: u64 = 1 << 26;
const CSR2_PWRRSTF: u64 = 1 << 27;
/// What the firmware keeps across a reset: `RCC_CSR2` as it found it, and
/// how many times it has come up.
const BOOT_CSR: u32 = SRAM + 0x400;
const BOOTS: u32 = SRAM + 0x404;
/// `EXTI_IMR1`, which no clock gate hides: "Reset value: 0xFFF8 0000"
/// (RM0490 §14.5.12). The firmware opens every mask.
const EXTI_IMR1: u32 = 0x4002_1880;
const IMR1_RESET: u64 = 0xfff8_0000;

/// Records `RCC_CSR2` and counts the boot, clears the flags, turns GPIOA's
/// clock on and opens `EXTI_IMR1`, then counts in [`COUNTER`] for ever.
fn nrst_firmware() -> Vec<u8> {
    let mut a = Asm::default();
    a.label("reset");
    a.li(0, RCC).ldr(1, 0, RCC_CSR2);
    a.li(4, BOOT_CSR).str(1, 4, 0);
    a.ldr(2, 4, 4).adds(2, 1).str(2, 4, 4);
    a.li(2, CSR2_RMVF).orrs(1, 2).str(1, 0, RCC_CSR2);
    a.movs(1, 1).str(1, 0, RCC_IOPENR as u16);
    a.li(0, EXTI_IMR1).li(1, 0xffff_ffff).str(1, 0, 0);
    a.li(4, COUNTER).movs(1, 0).str(1, 4, 0);
    a.label("count");
    a.ldr(1, 4, 0).adds(1, 1).str(1, 4, 0);
    a.b("count");
    image(&a, &[], &[])
}

fn ctl_write(m: &Machine, offset: u64, value: u64) {
    m.space("ctl")
        .expect("the board's control space")
        .write(offset, Width::U32, value, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("write {offset:#x}: {e:?}"));
}

/// The options the board is built from. One value builds every board a test
/// wants: each built machine has its own reset request, so a held pad on one
/// is not a reset of another.
fn nrst_options() -> BuildOptions {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options
        .realize
        .media
        .insert("gpu-firmware", nrst_firmware());
    options
}

fn nrst_board(options: &BuildOptions, registry: &Registry) -> Machine {
    rsemu::machine::build("nrst-board.machine", NRST_BOARD, registry, options)
        .unwrap_or_else(|e| panic!("the board does not realize: {e}"))
}

#[test]
fn nrst_held_low_holds_the_chip_and_its_release_boots_it_from_reset() {
    let options = nrst_options();
    let registry = catalog::registry().expect("a registry");
    let mut m = nrst_board(&options, &registry);

    // Up from power-on, NRST pulled high.
    run_us(&mut m, 1_000);
    assert_eq!(peek(&m, "gpu.mem", BOOTS, Width::U32), 1);
    let power_on = peek(&m, "gpu.mem", BOOT_CSR, Width::U32);
    assert_eq!(power_on & CSR2_PWRRSTF, CSR2_PWRRSTF, "{power_on:#x}");
    assert_ne!(peek(&m, "gpu.mem", COUNTER, Width::U32), 0, "it runs");
    let opened = |m: &Machine| {
        (
            peek(m, "gpu.mem", RCC + RCC_IOPENR, Width::U32),
            peek(m, "gpu.mem", EXTI_IMR1, Width::U32),
        )
    };
    assert_eq!(opened(&m), (1, 0xffff_ffff));
    assert_eq!(
        peek(&m, "gpu.mem", RCC + u32::from(RCC_CSR2), Width::U32) & 0xfe00_0000,
        0,
        "the firmware cleared the flags"
    );

    // Pin 6 an open-drain output driving 0: NRST low.
    ctl_write(&m, 0x14, 0);
    ctl_write(&m, 0x04, 1 << 6);
    ctl_write(&m, 0x00, 1 << 12);
    run_us(&mut m, 200);
    let held = peek(&m, "gpu.mem", COUNTER, Width::U32);
    run_us(&mut m, 1_000);
    assert_eq!(
        peek(&m, "gpu.mem", COUNTER, Width::U32),
        held,
        "held in reset, the core runs nothing"
    );
    assert_eq!(
        peek(&m, "gpu.mem", BOOTS, Width::U32),
        1,
        "and has not booted"
    );
    assert_eq!(
        opened(&m),
        (0, IMR1_RESET),
        "the peripherals are reset with it"
    );
    assert_eq!(
        peek(&m, "gpu.mem", RCC + u32::from(RCC_CSR2), Width::U32) & CSR2_PINRSTF,
        CSR2_PINRSTF,
        "PINRSTF latched"
    );
    // Nothing outside the chip was reset: the pin is still driving low.
    assert_eq!(peek(&m, "ctl", 0x00, Width::U32), 1 << 12);

    // A snapshot taken while the pad is held restores into a fresh board as
    // held, not as a new falling edge: the two machines stay in step.
    let mut twin = nrst_board(&options, &registry);
    twin.load(&m.save().expect("save")).expect("load");
    assert_eq!(twin.state_hash().unwrap(), m.state_hash().unwrap());
    run_us(&mut m, 300);
    run_us(&mut twin, 300);
    assert_eq!(twin.state_hash().unwrap(), m.state_hash().unwrap());

    // Released: the core boots through its reset vector.
    ctl_write(&m, 0x14, 1 << 6);
    ctl_write(&twin, 0x14, 1 << 6);
    run_us(&mut m, 1_000);
    run_us(&mut twin, 1_000);
    assert_eq!(twin.state_hash().unwrap(), m.state_hash().unwrap());
    assert_eq!(peek(&m, "gpu.mem", BOOTS, Width::U32), 2, "booted again");
    let pin = peek(&m, "gpu.mem", BOOT_CSR, Width::U32);
    assert_eq!(
        pin & 0xfe00_0000,
        CSR2_PINRSTF,
        "a pin reset alone: {pin:#x}"
    );
    assert_ne!(peek(&m, "gpu.mem", COUNTER, Width::U32), 0, "and runs");
    assert_eq!(opened(&m), (1, 0xffff_ffff));
}

// ---------------------------------------------------------------------------
// Two boards from one set of options reset independently
// ---------------------------------------------------------------------------

/// `SCB_AIRCR` (DDI 0419E B3.2.6) and what `NVIC_SystemReset()` writes to it:
/// `VECTKEY` with `SYSRESETREQ`.
const AIRCR: u32 = 0xe000_ed0c;
const SYSRESETREQ: u32 = 0x05fa_0004;
/// A word the test pokes into one board's SRAM: that board resets itself on
/// every boot, the other never does. SRAM survives the reset, so it stays
/// armed.
const TRIGGER: u32 = SRAM + 0x408;
const ARMED: u32 = 0x05e7_0b07;

/// Counts the boot in [`BOOTS`]; then, if [`TRIGGER`] is armed, asks for a
/// system reset, and otherwise counts in [`COUNTER`] for ever.
fn reset_if_armed_firmware() -> Vec<u8> {
    let mut a = Asm::default();
    a.label("reset");
    a.li(4, BOOTS).ldr(1, 4, 0).adds(1, 1).str(1, 4, 0);
    a.li(0, TRIGGER)
        .ldr(1, 0, 0)
        .li(2, ARMED)
        .cmp(1, 2)
        .bcc(NE, "count");
    a.li(0, AIRCR).li(1, SYSRESETREQ).str(1, 0, 0);
    a.label("wait").b("wait");
    a.label("count");
    a.li(4, COUNTER).movs(1, 0).str(1, 4, 0);
    a.label("loop");
    a.ldr(1, 4, 0).adds(1, 1).str(1, 4, 0);
    a.b("loop");
    image(&a, &[], &[])
}

/// Two `stm32c011`s built from **one** options value are two machines: a
/// `SYSRESETREQ` on one (`system-reset = true`, so the RCC files it on the
/// machine's reset request) resets that one and nothing else.
///
/// The machine-reset request used to live in the options' host-object table,
/// so both boards held the same one, and whichever reached a quantum boundary
/// first carried out the other's reset. The boards run on two threads at once
/// here, which is where that showed: the quiet board rebooted under the
/// requesting one's resets. It is then compared with a third board built on
/// options of its own, run the same span, which nothing could have reached.
#[test]
fn a_system_reset_on_one_board_leaves_a_board_built_from_the_same_options_alone() {
    let entry = catalog::machine("stm32c011").expect("this build ships the board");
    let registry = catalog::registry().expect("a registry");
    let options = {
        let mut options = catalog::build_options().expect("the catalog agrees with itself");
        options
            .realize
            .media
            .insert("firmware", reset_if_armed_firmware());
        options
    };
    let build = |options: &BuildOptions| {
        rsemu::machine::build(entry.name, entry.source, &registry, options)
            .unwrap_or_else(|e| panic!("stm32c011 does not realize: {e}"))
    };
    let mut resetting = build(&options);
    let mut quiet = build(&options);
    let mut alone = boot(reset_if_armed_firmware());
    assert!(
        !std::sync::Arc::ptr_eq(
            resetting.reset_request().expect("a reset request"),
            quiet.reset_request().expect("a reset request"),
        ),
        "each machine has a reset request of its own"
    );
    resetting
        .space("mem")
        .expect("the memory space")
        .write(
            u64::from(TRIGGER),
            Width::U32,
            u64::from(ARMED),
            MemAttrs::DEFAULT,
        )
        .expect("SRAM");

    std::thread::scope(|s| {
        s.spawn(|| run_us(&mut resetting, 2_000));
        s.spawn(|| run_us(&mut quiet, 2_000));
    });
    run_us(&mut alone, 2_000);

    let boots = peek(&resetting, "mem", BOOTS, Width::U32);
    assert!(boots >= 3, "the armed board reset itself: {boots} boot(s)");
    // Every boot but the one in progress ended in a whole-board reset, taken
    // at the instruction that asked for it, so the core never restarts
    // without the board.
    let resets = resetting.requested_resets();
    assert!(
        resets == boots - 1 || resets == boots,
        "and the board with it, each time: {resets} reset(s) for {boots} boot(s)"
    );
    assert_eq!(
        peek(&resetting, "mem", COUNTER, Width::U32),
        0,
        "and never counted"
    );

    assert_eq!(quiet.requested_resets(), 0, "the other board was not reset");
    assert_eq!(peek(&quiet, "mem", BOOTS, Width::U32), 1, "and booted once");
    assert_ne!(peek(&quiet, "mem", COUNTER, Width::U32), 0, "it runs");
    assert_eq!(
        quiet.state_hash().expect("hash"),
        alone.state_hash().expect("hash"),
        "and is exactly the board nothing shared its options with"
    );

    // A request the host files outside any run reaches its own machine, even
    // when the other runs first.
    let request = std::sync::Arc::clone(quiet.reset_request().expect("a reset request"));
    request.request();
    run_us(&mut resetting, 2_000);
    assert_eq!(quiet.requested_resets(), 0);
    // Two rounds: the reset is carried out at a round's closing boundary, and
    // the core comes up through its vectors in the one after.
    run_us(&mut quiet, 3_000);
    assert_eq!(quiet.requested_resets(), 1, "the request was its own");
    assert_eq!(peek(&quiet, "mem", BOOTS, Width::U32), 2, "and it rebooted");
}

// ---------------------------------------------------------------------------
// Back into the bootloader through FLASH_ACR.EMPTY (#237)
// ---------------------------------------------------------------------------

/// `FLASH_ACR` and its `EMPTY` bit (RM0490 §4.7.1).
const FLASH_ACR: u32 = 0x4002_2000;
const ACR_EMPTY: u32 = 1 << 16;
/// The system-memory reset vector: `st.sysboot`'s idle loop, Thumb.
const ROM_RESET: u64 = 0x1fff_00c1;

/// Counts the boot in [`BOOTS`] and sets `FLASH_ACR.EMPTY`; then, if
/// [`TRIGGER`] is armed, asks for a system reset, and otherwise counts in
/// [`COUNTER`] for ever. What firmware on these parts does to come back up in
/// the ROM bootloader without touching the option bytes (RM0490 Table 9,
/// note 1: "Boot forced to system memory when EMPTY flag ... is set").
fn arm_bootloader_firmware() -> Vec<u8> {
    let mut a = Asm::default();
    a.label("reset");
    a.li(4, BOOTS).ldr(1, 4, 0).adds(1, 1).str(1, 4, 0);
    a.li(0, FLASH_ACR)
        .ldr(1, 0, 0)
        .li(2, ACR_EMPTY)
        .orrs(1, 2)
        .str(1, 0, 0);
    a.li(0, TRIGGER)
        .ldr(1, 0, 0)
        .li(2, ARMED)
        .cmp(1, 2)
        .bcc(NE, "count");
    a.li(0, AIRCR).li(1, SYSRESETREQ).str(1, 0, 0);
    a.label("wait").b("wait");
    a.label("count");
    a.li(4, COUNTER).movs(1, 0).str(1, 4, 0);
    a.label("loop");
    a.ldr(1, 4, 0).adds(1, 1).str(1, 4, 0);
    a.b("loop");
    image(&a, &[], &[])
}

/// "The system reset has no impact on this flag" (RM0490 Rev 6 §3.1.4): an
/// application that sets `FLASH_ACR.EMPTY` and resets with `SYSRESETREQ`
/// comes back up in system memory, which `st.sysboot` decides on.
#[test]
fn software_sets_flash_empty_and_a_system_reset_boots_the_bootloader() {
    let mut m = boot(arm_bootloader_firmware());
    assert_eq!(
        peek(&m, "mem", FLASH_ACR, Width::U32) & u64::from(ACR_EMPTY),
        0,
        "a programmed part"
    );
    assert_ne!(peek(&m, "mem", 0x4, Width::U32), ROM_RESET, "boots flash");
    m.space("mem")
        .expect("the memory space")
        .write(
            u64::from(TRIGGER),
            Width::U32,
            u64::from(ARMED),
            MemAttrs::DEFAULT,
        )
        .expect("SRAM");
    run_us(&mut m, 2_000);

    // SYSRESETREQ is a system reset: the core comes out of it with the rest
    // of the chip, the boot latch included, so the application boots once
    // and the very next boot is system memory's. The round ends at the
    // `AIRCR` store and the board reset is taken there, before the core
    // fetches a vector (`MachineReset::request`); it used to restart on the
    // pulse alone and boot the application again a few hundred times before
    // the quantum boundary.
    assert_eq!(m.requested_resets(), 1, "the board was reset once");
    assert_eq!(
        peek(&m, "mem", BOOTS, Width::U32),
        1,
        "the application booted exactly once"
    );
    run_us(&mut m, 2_000);
    assert_eq!(
        peek(&m, "mem", BOOTS, Width::U32),
        1,
        "the application did not come back"
    );
    assert_eq!(
        peek(&m, "mem", FLASH_ACR, Width::U32) & u64::from(ACR_EMPTY),
        u64::from(ACR_EMPTY),
        "EMPTY survived the system reset"
    );
    assert_eq!(
        peek(&m, "mem", 0x4, Width::U32),
        ROM_RESET,
        "system memory is at zero"
    );
    assert_eq!(peek(&m, "mem", COUNTER, Width::U32), 0, "and never counted");

    // A power-on reset reruns the empty check: the part is programmed, so
    // the boot decision goes back to the main flash.
    m.reset(rsemu::core::ResetKind::Cold);
    assert_eq!(
        peek(&m, "mem", FLASH_ACR, Width::U32) & u64::from(ACR_EMPTY),
        0,
        "the power-on empty check sees the application"
    );
    assert_eq!(
        peek(&m, "mem", 0x4, Width::U32) & !1,
        u64::from(CODE),
        "the main flash is at zero"
    );
}

/// A power-on reset that moves the boot decision — from system memory, where
/// `FLASH_ACR.EMPTY` sent the last system reset, back to the main flash once
/// the empty check reruns — boots the core where the decision now points.
///
/// The core takes its vectors through SYSCFG's alias at zero, which follows
/// what `st.sysboot` latches at its own reset (RM0490 §3.1, Table 9; §9.1.1
/// `MEM_MODE`, "After reset these bits take the value selected by the actual
/// boot mode configuration"). So no vector may be fetched before every device
/// has been reset — the core's sequence runs at its first step, after
/// `Machine::reset` has been through them all — and a reset a device asked
/// for before the power cycle must not be carried out after it, rebooting
/// the freshly powered part a second time.
#[test]
fn a_power_on_reset_boots_from_the_memory_its_boot_decision_maps() {
    let mut m = boot(arm_bootloader_firmware());
    m.space("mem")
        .expect("the memory space")
        .write(
            u64::from(TRIGGER),
            Width::U32,
            u64::from(ARMED),
            MemAttrs::DEFAULT,
        )
        .expect("SRAM");
    run_us(&mut m, 2_000);
    assert_eq!(peek(&m, "mem", 0x4, Width::U32), ROM_RESET, "in the ROM");
    assert_eq!(m.requested_resets(), 1);

    // A reset somebody asked for and the machine has not yet carried out,
    // then the power cycle.
    m.reset_request().expect("a reset request").request();
    m.reset(rsemu::core::ResetKind::Cold);
    assert_eq!(
        peek(&m, "mem", 0x4, Width::U32) & !1,
        u64::from(CODE),
        "the main flash is at zero"
    );
    run_us(&mut m, 1_000);
    assert_eq!(
        peek(&m, "mem", BOOTS, Width::U32),
        1,
        "the application booted, from the main flash, once"
    );
    assert_ne!(peek(&m, "mem", COUNTER, Width::U32), 0, "and runs");
    assert_eq!(
        m.requested_resets(),
        1,
        "the request from before the power cycle was dropped with it"
    );
}

/// The same through the NRST pad, as a host chip that reflashes this one
/// does: the application sets `EMPTY`, the pad pulses, the bootloader runs.
#[test]
fn software_sets_flash_empty_and_an_nrst_pulse_boots_the_bootloader() {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options
        .realize
        .media
        .insert("gpu-firmware", arm_bootloader_firmware());
    let registry = catalog::registry().expect("a registry");
    let mut m = nrst_board(&options, &registry);
    run_us(&mut m, 1_000);
    assert_eq!(peek(&m, "gpu.mem", BOOTS, Width::U32), 1);
    assert_ne!(peek(&m, "gpu.mem", COUNTER, Width::U32), 0, "it runs");

    // NRST low, then released.
    ctl_write(&m, 0x14, 0);
    ctl_write(&m, 0x04, 1 << 6);
    ctl_write(&m, 0x00, 1 << 12);
    run_us(&mut m, 200);
    ctl_write(&m, 0x14, 1 << 6);
    run_us(&mut m, 1_000);

    assert_eq!(
        peek(&m, "gpu.mem", FLASH_ACR, Width::U32) & u64::from(ACR_EMPTY),
        u64::from(ACR_EMPTY),
        "EMPTY survived the pin reset"
    );
    assert_eq!(peek(&m, "gpu.mem", 0x4, Width::U32), ROM_RESET);
    assert_eq!(
        peek(&m, "gpu.mem", BOOTS, Width::U32),
        1,
        "the application did not come back"
    );
}

// ---------------------------------------------------------------------------
// The AHB-to-APB bridge (#217)
// ---------------------------------------------------------------------------

const SPI1: u32 = 0x4001_3000;
const RCC_APBENR2: u32 = 0x40;
/// SysTick: `SYST_CSR`, with `SYST_RVR` at +4 and `SYST_CVR` at +8
/// (ARMv6-M ARM, B3.3).
const SYST: u32 = 0xe000_e010;

/// A hundred each of: loads of `SPI1_SR`, loads from SRAM, stores to
/// `SPI1_CRCPR`, stores to SRAM, timed with SysTick on the core clock. The
/// five `SYST_CVR` readings go to [`MARK`] and [`DONE`] after them.
fn apb_cost_firmware() -> Vec<u8> {
    let mut a = Asm::default();
    a.label("reset");
    a.li(0, RCC).li(1, 1 << 12).str(1, 0, RCC_APBENR2 as u16);
    a.li(6, SYST).li(1, 0x00ff_ffff).str(1, 6, 4);
    a.movs(1, 0).str(1, 6, 8).movs(1, 5).str(1, 6, 0);
    a.li(5, SPI1).li(7, MARK);
    a.ldr(3, 6, 8).str(3, 7, 0);
    a.movs(4, 100)
        .label("apb_rd")
        .ldr(0, 5, 0x08)
        .subs(4, 1)
        .bcc(NE, "apb_rd");
    a.ldr(3, 6, 8).str(3, 7, 4);
    a.movs(4, 100)
        .label("ram_rd")
        .ldr(0, 7, 0x40)
        .subs(4, 1)
        .bcc(NE, "ram_rd");
    a.ldr(3, 6, 8).str(3, 7, 8);
    a.movs(4, 100)
        .label("apb_wr")
        .str(4, 5, 0x10)
        .subs(4, 1)
        .bcc(NE, "apb_wr");
    a.ldr(3, 6, 8).str(3, 7, 12);
    a.movs(4, 100)
        .label("ram_wr")
        .str(4, 7, 0x44)
        .subs(4, 1)
        .bcc(NE, "ram_wr");
    a.ldr(3, 6, 8).str(3, 7, 16);
    a.movs(1, DONE as u16).str(1, 7, 20);
    a.label("end").b("end");
    image(&a, &[], &[])
}

/// The C011's APB peripherals sit behind its AHB-to-APB bridge (RM0490
/// §2.1, Figure 1): an access costs the core SETUP + ACCESS, two PCLK
/// cycles at the least (ARM IHI 0024 §3), and on the Cortex-M0+, which has
/// no write buffer, a store pays it as a load does.
#[test]
fn an_apb_access_costs_the_m0plus_at_least_two_pclk_cycles_read_or_write() {
    let mut m = boot(apb_cost_firmware());
    run_us(&mut m, 2_000);
    let at = |i: u32| peek(&m, "mem", MARK + 4 * i, Width::U32);
    assert_eq!(at(5), DONE, "the firmware ran to its end");
    // SysTick counts down.
    let span = |i: u32| at(i).wrapping_sub(at(i + 1)) & 0x00ff_ffff;
    let (apb_rd, ram_rd, apb_wr, ram_wr) = (span(0), span(1), span(2), span(3));
    // Out of reset PCLK = HCLK = 12 MHz, so a transfer is two core cycles
    // from the first PCLK edge after the access: two to three more than an
    // SRAM access, a hundred times over.
    assert!(
        (ram_rd + 200..=ram_rd + 300).contains(&apb_rd),
        "a hundred SPI1_SR loads took {apb_rd} cycles, SRAM loads {ram_rd}"
    );
    assert!(
        (ram_wr + 200..=ram_wr + 300).contains(&apb_wr),
        "a hundred SPI1_CRCPR stores took {apb_wr} cycles, SRAM stores {ram_wr}: \
         a store on the M0+ waits for its transfer"
    );
}
