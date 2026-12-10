//! Two MCUs on one board: an STM32L4S5 and an STM32C011 "GPU" co-processor
//! (`machines/tests/stm32l4s5-gpu.machine`, rsemu#184), with firmware on
//! both, on one scheduler.
//!
//! * The L4S5 **bit-bangs I2C** on PB6/PB7 to the C011's system bootloader
//!   through an `i2c.bridge`: Get ID, Read Memory of the bootloader ID, the
//!   mass erase, two 256-byte Write Memory blocks (block 0 last), the first
//!   page read back, and Go — installing the C011's drawing firmware the way
//!   a product's main MCU does.
//! * **Both chips draw on one ST7789** through its shared SPI lines. The L4S5
//!   draws, hands the bus over (its pads to input, `G_CTRL` low), the C011
//!   draws while it holds `G_BUSY`, and the L4S5 takes the bus back and draws
//!   again. The frame memory is hashed at each step, and no net on the shared
//!   lines sees two drivers fight.
//! * A **snapshot** of the two-chip machine taken between the two owners
//!   resumes into the same state, frame and all.
//! * Two pads driving one panel line against each other is **counted** on the
//!   net and resolves as the wire does; nothing panics.
//!
//! Every program is Thumb-16 plus `BL` (which ARMv6-M and ARMv7-M share),
//! assembled by the small assembler below from the encodings in the ARMv6-M
//! ARM (DDI 0419E, A6.7). Addresses and bits: `stm32l4s5xx.h` (cmsis-device-l4,
//! Apache-2.0) and RM0432 for the L4S5, `stm32c011xx.h` (cmsis-device-c0,
//! Apache-2.0) and RM0490 for the C011, AN4221 for the bootloader's frames,
//! and the ST7789V datasheet's command list for the panel.

#![cfg(all(
    feature = "machine-stm32l4s5",
    feature = "machine-stm32c011",
    feature = "dev-i2c-bridge",
    feature = "dev-st77xx"
))]

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::sitronix::st77xx::St77xx;
use rsemu::machine::realize::Instance;
use rsemu::machine::sources::MemoryLoader;
use rsemu::machine::{Machine, catalog};

// ---------------------------------------------------------------------------
// The two chips' registers
// ---------------------------------------------------------------------------

/// L4S5 (RM0432 Table 1, §6.4, §8.4).
mod l4 {
    pub(super) const RCC: u32 = 0x4002_1000;
    pub(super) const RCC_AHB2ENR: u16 = 0x4c;
    pub(super) const RCC_APB2ENR: u16 = 0x60;
    pub(super) const GPIOA: u32 = 0x4800_0000;
    pub(super) const GPIOB: u32 = 0x4800_0400;
    pub(super) const GPIOE: u32 = 0x4800_1000;
    pub(super) const SPI1: u32 = 0x4001_3000;
    pub(super) const FLASH: u32 = 0x0800_0000;
    pub(super) const STACK: u32 = 0x2003_0000;
    /// Past the 16 system vectors and 95 interrupts.
    pub(super) const CODE: u32 = FLASH + 0x200;
    pub(super) const DATA: u32 = FLASH + 0x1000;
    pub(super) const MARK: u32 = 0x2000_0100;
    pub(super) const BUF: u32 = 0x2000_0200;
}

/// C011 (RM0490 §2.2, §6.4, §8.4).
mod c0 {
    pub(super) const RCC: u32 = 0x4002_1000;
    pub(super) const RCC_IOPENR: u16 = 0x34;
    pub(super) const RCC_APBENR2: u16 = 0x40;
    pub(super) const GPIOA: u32 = 0x5000_0000;
    pub(super) const SPI1: u32 = 0x4001_3000;
    pub(super) const FLASH: u32 = 0x0800_0000;
    pub(super) const STACK: u32 = 0x2000_1800;
    pub(super) const CODE: u32 = FLASH + 0x10;
    /// The panel script, inside the two blocks the host installs.
    pub(super) const SCRIPT: u32 = FLASH + 0x1a0;
    pub(super) const COUNTER: u32 = 0x2000_0100;
}

/// GPIO register offsets, common to both (`GPIO_TypeDef`).
const MODER: u16 = 0x00;
const OTYPER: u16 = 0x04;
const IDR: u16 = 0x10;
const BSRR: u16 = 0x18;
const AFRL: u16 = 0x20;

/// SPI register offsets and bits, the F7-style block both chips carry
/// (RM0432 §52.6, RM0490 §26.7).
const SPI_CR1: u16 = 0x00;
const SPI_CR2: u16 = 0x04;
const SPI_SR: u16 = 0x08;
const SPI_DR: u16 = 0x0c;
/// MSTR, BR = /2, SPE, SSI, SSM; mode 0, MSB first.
const CR1_ON: u32 = 1 << 2 | 1 << 6 | 1 << 8 | 1 << 9;
/// DS = 8 bits, FRXTH so RXNE comes per byte.
const CR2_8BIT: u32 = 0x7 << 8 | 1 << 12;

/// AN4221 §2: the C011 bootloader's seven-bit address and its answers.
const BL_ADDR: u16 = 0x64;
const BL_ACK: u16 = 0x79;
const BL_BUSY: u16 = 0x76;
/// AN2606: the bootloader ID byte, at the end of the C011's system memory.
const BL_ID_ADDR: u32 = 0x1fff_17fe;
const BL_ID: u8 = 0x51;

const FAILED: u64 = 0xee;

/// The marks the main firmware leaves at [`l4::MARK`].
const M_INSTALLED: u64 = 1;
const M_DREW: u64 = 2;
const M_GPU_DREW: u64 = 3;
const M_DREW_AGAIN: u64 = 4;

// ---------------------------------------------------------------------------
// A small Thumb assembler: labels, branches, BL and literal pools
// ---------------------------------------------------------------------------

#[derive(Clone, Copy)]
enum Jump {
    B,
    Cond(u16),
    Bl,
}

#[derive(Default)]
struct Asm {
    code: Vec<u16>,
    labels: BTreeMap<String, usize>,
    jumps: Vec<(usize, String, Jump)>,
    /// Literal loads still waiting for a pool: (halfword, register, value).
    pending: Vec<(usize, u16, u32)>,
    /// Literal loads placed: (halfword, register, halfword of the word).
    placed: Vec<(usize, u16, usize)>,
    fresh: usize,
}

const EQ: u16 = 0x0;
const NE: u16 = 0x1;
const CC: u16 = 0x3;
const MI: u16 = 0x4;
const PL: u16 = 0x5;

impl Asm {
    fn h(&mut self, half: u16) -> &mut Self {
        self.code.push(half);
        self
    }
    fn label(&mut self, name: &str) -> &mut Self {
        assert!(
            self.labels
                .insert(name.to_string(), self.code.len())
                .is_none(),
            "label {name} twice"
        );
        self
    }
    fn fresh(&mut self) -> String {
        self.fresh += 1;
        format!(".L{}", self.fresh)
    }
    /// `LDR rt, =value`, from the next pool.
    fn li(&mut self, rt: u16, value: u32) -> &mut Self {
        if value < 256 {
            return self.movs(rt, value as u16);
        }
        self.pending.push((self.code.len(), rt, value));
        self.h(0x4800 | rt << 8)
    }
    /// Put the pending literals here. `jump` branches over them, for a pool
    /// in the middle of straight-line code.
    fn pool(&mut self, jump: bool) -> &mut Self {
        if self.pending.is_empty() {
            return self;
        }
        let over = self.fresh();
        if jump {
            self.b(&over);
        }
        if self.code.len() % 2 == 1 {
            self.h(0xbf00);
        }
        let mut words: Vec<(u32, usize)> = Vec::new();
        for (at, rt, value) in std::mem::take(&mut self.pending) {
            let slot = match words.iter().find(|(v, _)| *v == value) {
                Some((_, slot)) => *slot,
                None => {
                    let slot = self.code.len();
                    self.code.push(value as u16);
                    self.code.push((value >> 16) as u16);
                    words.push((value, slot));
                    slot
                }
            };
            self.placed.push((at, rt, slot));
        }
        self.label(&over)
    }
    fn movs(&mut self, rd: u16, imm: u16) -> &mut Self {
        assert!(imm < 256);
        self.h(0x2000 | rd << 8 | imm)
    }
    fn adds(&mut self, rdn: u16, imm: u16) -> &mut Self {
        self.h(0x3000 | rdn << 8 | imm)
    }
    fn subs(&mut self, rdn: u16, imm: u16) -> &mut Self {
        self.h(0x3800 | rdn << 8 | imm)
    }
    /// `MOV rd, rm`, any registers.
    fn mov(&mut self, rd: u16, rm: u16) -> &mut Self {
        self.h(0x4600 | (rd & 8) << 4 | rm << 3 | (rd & 7))
    }
    fn ands(&mut self, rdn: u16, rm: u16) -> &mut Self {
        self.h(0x4000 | rm << 3 | rdn)
    }
    fn orrs(&mut self, rdn: u16, rm: u16) -> &mut Self {
        self.h(0x4300 | rm << 3 | rdn)
    }
    fn tst(&mut self, rn: u16, rm: u16) -> &mut Self {
        self.h(0x4200 | rm << 3 | rn)
    }
    fn cmp_i(&mut self, rn: u16, imm: u16) -> &mut Self {
        self.h(0x2800 | rn << 8 | imm)
    }
    fn lsls(&mut self, rd: u16, rm: u16, imm: u16) -> &mut Self {
        self.h(imm << 6 | rm << 3 | rd)
    }
    fn lsrs(&mut self, rd: u16, rm: u16, imm: u16) -> &mut Self {
        self.h(0x0800 | imm << 6 | rm << 3 | rd)
    }
    /// `LDR rt, [rn, #off]`.
    fn ldr(&mut self, rt: u16, rn: u16, off: u16) -> &mut Self {
        assert!(off.is_multiple_of(4) && off < 128);
        self.h(0x6800 | (off / 4) << 6 | rn << 3 | rt)
    }
    fn str(&mut self, rt: u16, rn: u16, off: u16) -> &mut Self {
        assert!(off.is_multiple_of(4) && off < 128);
        self.h(0x6000 | (off / 4) << 6 | rn << 3 | rt)
    }
    fn ldrb(&mut self, rt: u16, rn: u16, off: u16) -> &mut Self {
        assert!(off < 32);
        self.h(0x7800 | off << 6 | rn << 3 | rt)
    }
    fn strb(&mut self, rt: u16, rn: u16, off: u16) -> &mut Self {
        assert!(off < 32);
        self.h(0x7000 | off << 6 | rn << 3 | rt)
    }
    /// `PUSH {r4-r7, lr}`.
    fn push(&mut self) -> &mut Self {
        self.h(0xb5f0)
    }
    /// `POP {r4-r7, pc}`.
    fn pop(&mut self) -> &mut Self {
        self.h(0xbdf0)
    }
    fn bx_lr(&mut self) -> &mut Self {
        self.h(0x4770)
    }
    fn b(&mut self, to: &str) -> &mut Self {
        self.jumps.push((self.code.len(), to.to_string(), Jump::B));
        self.h(0xe000)
    }
    fn bcc(&mut self, cond: u16, to: &str) -> &mut Self {
        self.jumps
            .push((self.code.len(), to.to_string(), Jump::Cond(cond)));
        self.h(0xd000 | cond << 8)
    }
    fn bl(&mut self, to: &str) -> &mut Self {
        self.jumps.push((self.code.len(), to.to_string(), Jump::Bl));
        self.h(0xf000).h(0xf800)
    }
    /// Store `value` to `[rn, #off]`, through r1.
    fn put(&mut self, rn: u16, off: u16, value: u32) -> &mut Self {
        self.li(1, value).str(1, rn, off)
    }
    /// Read-modify-write `[rn, #off]`: clear `clear`, set `set`. r1, r2.
    fn modify(&mut self, rn: u16, off: u16, clear: u32, set: u32) -> &mut Self {
        self.ldr(1, rn, off).li(2, !clear).ands(1, 2);
        if set != 0 {
            self.li(2, set).orrs(1, 2);
        }
        self.str(1, rn, off)
    }
    /// Spin while `bit` of `[rn, #off]` is (`set`) or is not set. r1, r2.
    fn spin(&mut self, rn: u16, off: u16, bit: u32, while_set: bool) -> &mut Self {
        let top = self.fresh();
        self.label(&top).ldr(1, rn, off).li(2, bit).tst(1, 2);
        self.bcc(if while_set { NE } else { EQ }, &top)
    }

    /// Resolve everything at `base` and return the bytes.
    fn finish(mut self, base: u32) -> Vec<u8> {
        self.pool(false);
        let mut code = self.code.clone();
        for &(at, rt, slot) in &self.placed {
            let lit = base + 2 * slot as u32;
            let pc = (base + 2 * at as u32 + 4) & !3;
            assert!(
                lit >= pc && (lit - pc).is_multiple_of(4),
                "a literal before its load"
            );
            let off = (lit - pc) / 4;
            assert!(off < 256, "literal out of reach: put a pool nearer");
            code[at] = 0x4800 | rt << 8 | off as u16;
        }
        for (at, to, jump) in &self.jumps {
            let target = *self
                .labels
                .get(to)
                .unwrap_or_else(|| panic!("no label {to}")) as i32;
            let off = target - (*at as i32 + 2);
            match jump {
                Jump::B => {
                    assert!((-1024..1024).contains(&off), "b {to} out of reach");
                    code[*at] = 0xe000 | (off as u16 & 0x7ff);
                }
                Jump::Cond(c) => {
                    assert!((-128..128).contains(&off), "b.cond {to} out of reach");
                    code[*at] = 0xd000 | c << 8 | (off as u16 & 0xff);
                }
                Jump::Bl => {
                    // T1 with I1 = I2 = S, so J1 = J2 = 1: reach ±4 MiB.
                    let off = off as u32;
                    code[*at] = 0xf000 | ((off >> 11) as u16 & 0x7ff);
                    code[*at + 1] = 0xf800 | (off as u16 & 0x7ff);
                }
            }
        }
        code.iter().flat_map(|h| h.to_le_bytes()).collect()
    }
}

/// A flash image: SP and the reset vector at the base, `code` at `code_at`.
fn image(stack: u32, base: u32, code_at: u32, code: &[u8]) -> Vec<u8> {
    let mut img = vec![0u8; (code_at - base) as usize];
    img[0..4].copy_from_slice(&stack.to_le_bytes());
    img[4..8].copy_from_slice(&(code_at | 1).to_le_bytes());
    img.extend_from_slice(code);
    img
}

// ---------------------------------------------------------------------------
// Shared routines: the SPI byte and the panel script interpreter
// ---------------------------------------------------------------------------

/// `panel_run` (r0 = a script) and its helpers, for a chip with its SPI at
/// `spi`, the panel's CS and D/C on pins `cs` and `dc` of the port at
/// `gpio`.
///
/// A script is bytes: `1 c` a command, `2 d` a parameter, `3 nl nh cl ch`
/// `n` pixels of colour `ch:cl` (RGB565, high byte first on the wire), `0`
/// the end. CS is held low for the whole script. D/C moves only with the
/// shifter idle, which the ST7789 needs: it samples D/CX with the eighth
/// bit (ST7789V §8.4.2).
fn panel_routines(a: &mut Asm, spi: u32, gpio: u32, cs: u32, dc: u32) {
    // r4 = SPI, r6 = GPIO, r5 = script, r7 = count. Leaf helpers clobber
    // r1 and r2 only.
    a.label("panel_run").push().mov(5, 0).li(4, spi).li(6, gpio);
    a.put(6, BSRR, 1 << (cs + 16));
    a.label("pr_next").ldrb(0, 5, 0).adds(5, 1);
    a.cmp_i(0, 1).bcc(EQ, "pr_cmd");
    a.cmp_i(0, 2).bcc(EQ, "pr_data");
    a.cmp_i(0, 3).bcc(EQ, "pr_fill");
    a.bl("spi_idle").put(6, BSRR, 1 << cs).pop();
    a.label("pr_cmd")
        .bl("spi_idle")
        .put(6, BSRR, 1 << (dc + 16));
    a.ldrb(0, 5, 0).adds(5, 1).bl("spi_tx").b("pr_next");
    a.label("pr_data").bl("spi_idle").put(6, BSRR, 1 << dc);
    a.ldrb(0, 5, 0).adds(5, 1).bl("spi_tx").b("pr_next");
    a.label("pr_fill")
        .ldrb(7, 5, 1)
        .lsls(7, 7, 8)
        .ldrb(0, 5, 0)
        .orrs(7, 0);
    a.bl("spi_idle").put(6, BSRR, 1 << dc);
    a.label("pf_px")
        .ldrb(0, 5, 3)
        .bl("spi_tx")
        .ldrb(0, 5, 2)
        .bl("spi_tx");
    a.subs(7, 1).bcc(NE, "pf_px");
    a.adds(5, 4).b("pr_next");
    a.pool(false);
    // One byte out, and its echo drained, so the next waits for this one.
    a.label("spi_tx");
    a.spin(4, SPI_SR, 1 << 1, false);
    a.strb(0, 4, SPI_DR);
    a.spin(4, SPI_SR, 1 << 0, false);
    a.ldrb(1, 4, SPI_DR).bx_lr();
    a.label("spi_idle");
    a.spin(4, SPI_SR, 1 << 7, true);
    a.bx_lr();
    a.pool(false);
}

/// A panel script.
#[derive(Default, Clone)]
struct Panel(Vec<u8>);

impl Panel {
    fn cmd(&mut self, c: u8, params: &[u8]) -> &mut Self {
        self.0.extend_from_slice(&[1, c]);
        for p in params {
            self.0.extend_from_slice(&[2, *p]);
        }
        self
    }
    /// Fill the window `x0..=x1` by `y0..=y1` with `colour` (RGB565).
    fn rect(&mut self, x0: u16, y0: u16, x1: u16, y1: u16, colour: u16) -> &mut Self {
        let [xh0, xl0] = x0.to_be_bytes();
        let [xh1, xl1] = x1.to_be_bytes();
        let [yh0, yl0] = y0.to_be_bytes();
        let [yh1, yl1] = y1.to_be_bytes();
        self.cmd(0x2a, &[xh0, xl0, xh1, xl1]); // CASET
        self.cmd(0x2b, &[yh0, yl0, yh1, yl1]); // RASET
        self.cmd(0x2c, &[]); // RAMWR
        let n = (x1 - x0 + 1) * (y1 - y0 + 1);
        let [cl, ch] = colour.to_le_bytes();
        let [nl, nh] = n.to_le_bytes();
        self.0.extend_from_slice(&[3, nl, nh, cl, ch]);
        self
    }
    fn end(&self) -> Vec<u8> {
        let mut v = self.0.clone();
        v.push(0);
        v
    }
}

const RED: u16 = 0xf800;
const GREEN: u16 = 0x07e0;
const BLUE: u16 = 0x001f;

/// What the L4S5 draws first: wake the panel, 5-6-5 pixels, a red square.
fn main_first() -> Vec<u8> {
    Panel::default()
        .cmd(0x11, &[]) // SLPOUT
        .cmd(0x3a, &[0x05]) // COLMOD: 16 bits a pixel
        .cmd(0x29, &[]) // DISPON
        .rect(0, 0, 15, 15, RED)
        .end()
}

/// What the C011 draws when the bus is handed to it.
fn gpu_draw() -> Vec<u8> {
    Panel::default().rect(16, 16, 31, 31, GREEN).end()
}

/// What the L4S5 draws once it has the bus back.
fn main_second() -> Vec<u8> {
    Panel::default().rect(32, 0, 47, 15, BLUE).end()
}

// ---------------------------------------------------------------------------
// The C011's firmware: draw whenever G_CTRL is low
// ---------------------------------------------------------------------------

/// Two 256-byte blocks: wait for `G_CTRL` (PA0) low, raise `G_BUSY` (PA3),
/// take PA4-PA7, draw, release them, drop `G_BUSY`, count, wait for
/// `G_CTRL` high, and again. No interrupts, so `VTOR` can stay where the
/// bootloader left it (AN4221 §2.5).
fn gpu_firmware() -> Vec<u8> {
    // PA4 CS and PA6 D/C outputs, PA5 SCK and PA7 MOSI alternate (AF0).
    const PINS: u32 = 3 << 8 | 3 << 10 | 3 << 12 | 3 << 14;
    const OWNED: u32 = 1 << 8 | 2 << 10 | 1 << 12 | 2 << 14;
    let mut a = Asm::default();
    a.li(0, c0::RCC).put(0, c0::RCC_IOPENR, 1);
    a.put(0, c0::RCC_APBENR2, 1 << 12);
    a.li(0, c0::GPIOA).put(0, BSRR, 1 << (3 + 16));
    // PA0 input, PA3 output.
    a.modify(0, MODER, 3 | 3 << 6, 1 << 6);
    a.li(0, c0::SPI1)
        .put(0, SPI_CR2, CR2_8BIT)
        .put(0, SPI_CR1, CR1_ON);
    a.label("loop").li(0, c0::GPIOA);
    a.spin(0, IDR, 1, true);
    a.put(0, BSRR, 1 << 3);
    a.put(0, BSRR, 1 << 4).put(0, AFRL, 0);
    a.modify(0, MODER, PINS, OWNED);
    a.li(0, c0::SCRIPT).bl("panel_run");
    a.li(0, c0::GPIOA).modify(0, MODER, PINS, 0);
    a.put(0, BSRR, 1 << (3 + 16));
    a.li(3, c0::COUNTER).ldr(1, 3, 0).adds(1, 1).str(1, 3, 0);
    a.spin(0, IDR, 1, false);
    a.b("loop");
    a.pool(false);
    panel_routines(&mut a, c0::SPI1, c0::GPIOA, 4, 6);
    let code = a.finish(c0::CODE);
    let mut img = image(c0::STACK, c0::FLASH, c0::CODE, &code);
    let script_at = (c0::SCRIPT - c0::FLASH) as usize;
    assert!(img.len() <= script_at, "the code runs into the script");
    img.resize(script_at, 0xff);
    img.extend_from_slice(&gpu_draw());
    assert!(img.len() <= 512, "two blocks");
    img.resize(512, 0xff);
    img
}

// ---------------------------------------------------------------------------
// The L4S5's firmware
// ---------------------------------------------------------------------------

/// The bootloader script's operations, for `bl_run`.
const OP_DONE: u8 = 0;
/// `1, len (u16 LE), bytes`: one write transaction (a Send frame), again
/// while the address is refused.
const OP_SEND: u8 = 1;
/// `2`: read one byte, again while it is BUSY; fail unless it is ACK.
const OP_ACK: u8 = 2;
/// `3, n (u16 LE)`: read `n` bytes into the buffer.
const OP_RECV: u8 = 3;

/// AN4221's frames as a script for `bl_run`.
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
    fn recv(&mut self, n: u16) -> &mut Self {
        self.0.push(OP_RECV);
        self.0.extend_from_slice(&n.to_le_bytes());
        self
    }
    fn command(&mut self, cmd: u8) -> &mut Self {
        self.send(&[cmd, !cmd]).ack()
    }
    fn address(&mut self, addr: u32) -> &mut Self {
        let b = addr.to_be_bytes();
        self.send(&[b[0], b[1], b[2], b[3], b[0] ^ b[1] ^ b[2] ^ b[3]])
            .ack()
    }
    /// Read Memory: `n` bytes (1 to 256) at `addr`.
    fn read(&mut self, addr: u32, n: u16) -> &mut Self {
        let len = (n - 1) as u8;
        self.command(0x11)
            .address(addr)
            .send(&[len, !len])
            .ack()
            .recv(n)
    }
    /// No-Stretch Write Memory of one block, polled through BUSY.
    fn write(&mut self, addr: u32, data: &[u8]) -> &mut Self {
        self.command(0x32).address(addr);
        let mut frame = vec![(data.len() - 1) as u8];
        frame.extend_from_slice(data);
        frame.push(frame.iter().fold(0, |x, b| x ^ b));
        self.send(&frame).ack()
    }
    fn end(&self) -> Vec<u8> {
        let mut v = self.0.clone();
        v.push(OP_DONE);
        v
    }
}

/// What the L4S5 tells the bootloader: identify, install `app`, read the
/// first page back, Go.
fn install_script(app: &[u8]) -> Vec<u8> {
    let mut s = Script::default();
    // Get ID: ACK, N = 1 and the PID, ACK.
    s.command(0x02).recv(3).ack();
    s.read(BL_ID_ADDR, 1);
    // The No-Stretch mass erase (gpu.md: "mass-erase (0x45, 0xFFFF)").
    s.command(0x45).send(&[0xff, 0xff, 0x00]).ack();
    // Block 0 last, so a part that loses power half way stays blank.
    s.write(0x0800_0100, &app[256..]);
    s.write(0x0800_0000, &app[..256]);
    s.read(0x0800_0000, 256);
    s.command(0x21).address(0x0800_0000);
    s.end()
}

/// The bit-banged I2C primitives and `bl_run` (r0 = a script), on PB6
/// (SCL) and PB7 (SDA), open-drain: a one is a release and a read is the
/// net. SCL is read back after every release, so a stretching target holds
/// the host (UM10204 §3.1.9).
fn i2c_routines(a: &mut Asm) {
    const SCL_SET: u32 = 1 << 6;
    const SCL_CLR: u32 = 1 << 22;
    const SDA_SET: u32 = 1 << 7;
    const SDA_CLR: u32 = 1 << 23;
    // r4 = GPIOB throughout.
    a.label("scl_high").put(4, BSRR, SCL_SET);
    a.label("sh_wait")
        .ldr(1, 4, IDR)
        .lsls(1, 1, 25)
        .bcc(PL, "sh_wait");
    a.bx_lr();
    a.label("scl_low").put(4, BSRR, SCL_CLR).bx_lr();
    // START: SDA falls while SCL is high (§3.1.4).
    a.label("i2c_start")
        .push()
        .put(4, BSRR, SDA_SET)
        .bl("scl_high");
    a.put(4, BSRR, SDA_CLR).bl("scl_low").pop();
    // STOP: SDA rises while SCL is high.
    a.label("i2c_stop")
        .push()
        .put(4, BSRR, SDA_CLR)
        .bl("scl_high");
    a.put(4, BSRR, SDA_SET).pop();
    a.pool(false);
    // r0 = byte out; returns r0 = 0 for ACK. r3 counts.
    a.label("i2c_tx").push().movs(3, 8);
    a.label("tx_bit").movs(1, 0x80).tst(0, 1).bcc(EQ, "tx_zero");
    a.put(4, BSRR, SDA_SET).b("tx_clk");
    a.label("tx_zero").put(4, BSRR, SDA_CLR);
    a.label("tx_clk").bl("scl_high").bl("scl_low");
    a.lsls(0, 0, 1).subs(3, 1).bcc(NE, "tx_bit");
    a.put(4, BSRR, SDA_SET).bl("scl_high");
    a.ldr(0, 4, IDR).lsls(0, 0, 24).lsrs(0, 0, 31);
    a.bl("scl_low").pop();
    // r0 = non-zero to NACK; returns the byte in r0. r2 counts, r3 shifts.
    a.label("i2c_rx").push().mov(7, 0).put(4, BSRR, SDA_SET);
    a.movs(3, 0).movs(2, 8);
    a.label("rx_bit").bl("scl_high");
    a.ldr(1, 4, IDR).lsls(1, 1, 24).lsrs(1, 1, 31);
    a.lsls(3, 3, 1).orrs(3, 1).bl("scl_low");
    a.subs(2, 1).bcc(NE, "rx_bit");
    a.cmp_i(7, 0).bcc(NE, "rx_nack");
    a.put(4, BSRR, SDA_CLR).b("rx_ackd");
    a.label("rx_nack").put(4, BSRR, SDA_SET);
    a.label("rx_ackd").bl("scl_high").bl("scl_low");
    a.put(4, BSRR, SDA_SET).mov(0, 3).pop();
    a.pool(false);

    // The AN4221 interpreter. r5 = script, r6 = buffer, r7 = count, r8/r9
    // a Send frame's start and length for a retry.
    a.label("bl_run")
        .push()
        .mov(5, 0)
        .li(4, l4::GPIOB)
        .li(6, l4::BUF);
    a.label("br_next").ldrb(0, 5, 0).adds(5, 1);
    a.cmp_i(0, u16::from(OP_SEND)).bcc(EQ, "br_send");
    a.cmp_i(0, u16::from(OP_ACK)).bcc(EQ, "br_ack");
    a.cmp_i(0, u16::from(OP_RECV)).bcc(EQ, "br_recv");
    a.pop();
    // Send.
    a.label("br_send")
        .ldrb(7, 5, 0)
        .ldrb(0, 5, 1)
        .lsls(0, 0, 8)
        .orrs(7, 0);
    a.adds(5, 2).mov(8, 5).mov(9, 7);
    a.label("bs_start").bl("i2c_start").movs(0, BL_ADDR << 1);
    a.bl("i2c_tx").cmp_i(0, 0).bcc(NE, "bs_nack");
    a.label("bs_byte").cmp_i(7, 0).bcc(EQ, "bs_stop");
    a.ldrb(0, 5, 0)
        .adds(5, 1)
        .subs(7, 1)
        .bl("i2c_tx")
        .b("bs_byte");
    a.label("bs_stop").bl("i2c_stop").b("br_next");
    // Not listening yet (still busy): STOP and send it again.
    a.label("bs_nack")
        .bl("i2c_stop")
        .mov(5, 8)
        .mov(7, 9)
        .b("bs_start");
    // Wait for ACK.
    a.label("br_ack").bl("i2c_start").movs(0, BL_ADDR << 1 | 1);
    a.bl("i2c_tx").cmp_i(0, 0).bcc(NE, "ba_nack");
    a.movs(0, 1)
        .bl("i2c_rx")
        .mov(10, 0)
        .bl("i2c_stop")
        .mov(0, 10);
    a.cmp_i(0, BL_BUSY).bcc(EQ, "br_ack");
    a.cmp_i(0, BL_ACK).bcc(EQ, "br_next");
    a.li(1, l4::MARK)
        .str(0, 1, 4)
        .movs(0, FAILED as u16)
        .str(0, 1, 0);
    a.label("hang").b("hang");
    a.label("ba_nack").bl("i2c_stop").b("br_ack");
    // Receive n bytes into the buffer: ACK all but the last.
    a.label("br_recv")
        .ldrb(7, 5, 0)
        .ldrb(0, 5, 1)
        .lsls(0, 0, 8)
        .orrs(7, 0);
    a.adds(5, 2)
        .bl("i2c_start")
        .movs(0, BL_ADDR << 1 | 1)
        .bl("i2c_tx");
    a.label("rv_byte")
        .subs(7, 1)
        .movs(0, 0)
        .cmp_i(7, 0)
        .bcc(NE, "rv_go");
    a.movs(0, 1);
    a.label("rv_go").bl("i2c_rx").strb(0, 6, 0).adds(6, 1);
    a.cmp_i(7, 0).bcc(NE, "rv_byte");
    a.bl("i2c_stop").b("br_next");
    a.pool(false);
}

/// Where the main firmware keeps its scripts.
const BL_SCRIPT: u32 = l4::DATA;
const PANEL_FIRST: u32 = l4::DATA + 0x800;
const PANEL_SECOND: u32 = l4::DATA + 0x900;

/// The L4S5: install the GPU's firmware, draw, hand the panel over, take
/// it back, draw again. Each step leaves a mark at [`l4::MARK`].
fn main_firmware(gpu: &[u8]) -> Vec<u8> {
    // PA4 CS and PA8 D/C outputs, PA5 SCK and PA7 MOSI alternate (AF5).
    const PINS: u32 = 3 << 8 | 3 << 10 | 3 << 14 | 3 << 16;
    const OWNED: u32 = 1 << 8 | 2 << 10 | 2 << 14 | 1 << 16;
    let mut a = Asm::default();
    a.li(0, l4::RCC)
        .put(0, l4::RCC_AHB2ENR, 1 | 1 << 1 | 1 << 4);
    a.put(0, l4::RCC_APB2ENR, 1 << 12);
    // PB6/PB7 open-drain outputs, released.
    a.li(0, l4::GPIOB).modify(0, OTYPER, 0, 3 << 6);
    a.put(0, BSRR, 3 << 6)
        .modify(0, MODER, 0xf << 12, 0x5 << 12);
    // PE5 (G_CTRL) an open-drain output, released: the main chip owns the
    // panel. PE2 (G_BUSY) an input.
    a.li(0, l4::GPIOE).modify(0, OTYPER, 0, 1 << 5);
    a.put(0, BSRR, 1 << 5)
        .modify(0, MODER, 3 << 10 | 3 << 4, 1 << 10);
    a.pool(true);
    a.li(0, BL_SCRIPT).bl("bl_run");
    a.li(0, l4::MARK).movs(1, M_INSTALLED as u16).str(1, 0, 0);
    // The panel: take the pins, start SPI1, draw.
    a.bl("take_bus");
    a.li(0, l4::SPI1)
        .put(0, SPI_CR2, CR2_8BIT)
        .put(0, SPI_CR1, CR1_ON);
    a.li(0, PANEL_FIRST).bl("panel_run");
    a.li(0, l4::MARK).movs(1, M_DREW as u16).str(1, 0, 0);
    // Wait for the test to say go (`MARK + 8` non-zero), so the frame it
    // hashes at this mark is this draw alone whichever chip's turn the
    // scheduler runs first.
    a.label("go_wait")
        .ldr(1, 0, 8)
        .cmp_i(1, 0)
        .bcc(EQ, "go_wait");
    // Hand over: every panel pad to input, then G_CTRL low (gpu.md: "SCK,
    // MOSI, CS and D/C must all be high-impedance before G_CTRL=0").
    a.li(0, l4::GPIOA).modify(0, MODER, PINS, 0);
    a.li(0, l4::GPIOE).put(0, BSRR, 1 << (5 + 16));
    a.spin(0, IDR, 1 << 2, false);
    a.spin(0, IDR, 1 << 2, true);
    a.li(3, l4::MARK).movs(1, M_GPU_DREW as u16).str(1, 3, 0);
    // And again before taking it back (`MARK + 8` at 2 or more).
    a.label("go_back")
        .ldr(1, 3, 8)
        .cmp_i(1, 2)
        .bcc(CC, "go_back");
    // Take it back: G_CTRL high, wait out G_BUSY, CS high before it drives.
    a.put(0, BSRR, 1 << 5).spin(0, IDR, 1 << 2, true);
    a.bl("take_bus");
    a.li(0, PANEL_SECOND).bl("panel_run");
    a.li(0, l4::MARK).movs(1, M_DREW_AGAIN as u16).str(1, 0, 0);
    a.label("done").b("done");
    a.pool(false);
    a.label("take_bus").li(0, l4::GPIOA).put(0, BSRR, 1 << 4);
    a.put(0, AFRL, 5 << 20 | 5 << 28)
        .modify(0, MODER, PINS, OWNED)
        .bx_lr();
    a.pool(false);
    i2c_routines(&mut a);
    panel_routines(&mut a, l4::SPI1, l4::GPIOA, 4, 8);
    let code = a.finish(l4::CODE);

    let mut img = image(l4::STACK, l4::FLASH, l4::CODE, &code);
    let place = |img: &mut Vec<u8>, at: u32, bytes: &[u8]| {
        let at = (at - l4::FLASH) as usize;
        assert!(img.len() <= at, "{:#x} bytes run into {at:#x}", img.len());
        img.resize(at, 0xff);
        img.extend_from_slice(bytes);
    };
    let script = install_script(gpu);
    assert!(script.len() <= 0x800);
    place(&mut img, BL_SCRIPT, &script);
    place(&mut img, PANEL_FIRST, &main_first());
    place(&mut img, PANEL_SECOND, &main_second());
    img
}

// ---------------------------------------------------------------------------
// The board
// ---------------------------------------------------------------------------

/// Build the board with `main` in the L4S5 and a blank C011, keeping a
/// handle on the panel.
fn board(main: Vec<u8>) -> (Machine, Arc<St77xx>) {
    board_with(main, Vec::new(), None)
}

/// [`board`] with `gpu` in the C011's flash (empty: a blank part) and, if
/// given, the run's own scheduler quantum.
fn board_with(main: Vec<u8>, gpu: Vec<u8>, quantum: Option<GlobalTime>) -> (Machine, Arc<St77xx>) {
    let l4s5 = catalog::machine("stm32l4s5").expect("this build ships the L4S5");
    let chip = include_str!("../machines/stm32c011-chip.machine");
    let text = include_str!("../machines/tests/stm32l4s5-gpu.machine");
    let mut loader = MemoryLoader::new()
        .with("stm32l4s5.machine", l4s5.source)
        .with("stm32c011-chip.machine", chip);
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", main);
    // Empty is a blank part, as the factory ships it: it boots the
    // bootloader.
    options.realize.media.insert("gpu-firmware", gpu);
    if let Some(quantum) = quantum {
        options.realize.scheduler.quantum = quantum;
    }
    let captured: Arc<Mutex<Option<Arc<St77xx>>>> = Arc::new(Mutex::new(None));
    let keep = Arc::clone(&captured);
    options.bindings.replace(
        "sitronix.st77xx",
        move |props| -> rsemu::Result<Arc<dyn Instance>> {
            let tft = Arc::new(St77xx::new(props)?);
            *keep.lock().unwrap() = Some(Arc::clone(&tft));
            Ok(tft)
        },
    );
    let registry = catalog::registry().expect("a registry");
    let m = rsemu::machine::build_with_includes(
        "stm32l4s5-gpu.machine",
        text,
        &mut loader,
        &registry,
        &options,
    )
    .unwrap_or_else(|e| panic!("the two-chip board does not realize: {e}"));
    let lcd = captured.lock().unwrap().take().expect("a panel");
    (m, lcd)
}

fn peek(m: &Machine, space: &str, addr: u32, width: Width) -> u64 {
    m.space(space)
        .unwrap_or_else(|| panic!("no space `{space}`"))
        .read(u64::from(addr), width, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("read {addr:#x} in {space}: {e:?}"))
}

fn poke(m: &Machine, space: &str, addr: u32, value: u32) {
    m.space(space)
        .unwrap_or_else(|| panic!("no space `{space}`"))
        .write(
            u64::from(addr),
            Width::U32,
            u64::from(value),
            MemAttrs::DEFAULT,
        )
        .unwrap_or_else(|e| panic!("write {addr:#x} in {space}: {e:?}"));
}

fn run_us(m: &mut Machine, us: u64) {
    m.run_for(GlobalTime::from_nanos(us * 1_000))
        .expect("it runs");
}

/// Let the main firmware go on past step `step`: 1 hands the panel over
/// (it waits at [`M_DREW`]), 2 takes it back (at [`M_GPU_DREW`]).
fn go(m: &Machine, step: u32) {
    poke(m, "mem", l4::MARK + 8, step);
}

fn mark(m: &Machine) -> u64 {
    peek(m, "mem", l4::MARK, Width::U32)
}

/// Run until the main firmware leaves `want` (or fails), at most `limit_us`.
fn run_to(m: &mut Machine, want: u64, limit_us: u64) {
    let mut elapsed = 0;
    while mark(m) < want && mark(m) != FAILED && elapsed < limit_us {
        run_us(m, 250);
        elapsed += 250;
    }
    assert_eq!(
        mark(m),
        want,
        "the main firmware did not reach mark {want} in {elapsed} us (it choked on {:#x})",
        peek(m, "mem", l4::MARK + 4, Width::U32)
    );
}

/// FNV-1a over the whole frame memory, three bytes a pixel.
fn frame_hash(lcd: &St77xx) -> u64 {
    let (w, h) = lcd.memory_size();
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for y in 0..h {
        for x in 0..w {
            for b in lcd.memory_pixel(x, y).expect("in frame memory") {
                hash = (hash ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
            }
        }
    }
    hash
}

/// The pixel at `(x, y)` as 5-6-5, from frame memory's three six-bit
/// channels.
fn rgb565(lcd: &St77xx, x: u32, y: u32) -> u16 {
    let [r, g, b] = lcd.memory_pixel(x, y).expect("in frame memory");
    u16::from(r >> 1) << 11 | u16::from(g) << 5 | u16::from(b >> 1)
}

/// The nets the panel's four lines are on, by the L4S5 pad that drives each.
fn panel_nets(m: &Machine) -> Vec<(&'static str, u64)> {
    let gpioa = m.device_index("gpioa").expect("gpioa");
    ["p4", "p5", "p7", "p8"]
        .into_iter()
        .map(|port| {
            let net = m
                .nets()
                .iter()
                .find(|n| {
                    n.sources()
                        .iter()
                        .any(|p| p.device == gpioa && p.port == port)
                })
                .unwrap_or_else(|| panic!("no net for gpioa.{port}"));
            (port, net.wire().contention() as u64)
        })
        .collect()
}

#[test]
fn the_main_chip_installs_the_gpu_and_both_draw_on_the_shared_panel() {
    let app = gpu_firmware();
    let (mut m, lcd) = board(main_firmware(&app));
    assert!(m.device("cpu").is_some() && m.device("gpu.cpu").is_some());
    // The blank C011 boots its bootloader: system memory at zero.
    assert_eq!(
        peek(&m, "gpu.mem", 0x0000_0004, Width::U32),
        0x1fff_00c1,
        "the C011 starts in ST's ROM"
    );

    // -- the bootloader, bit-banged -------------------------------------
    run_to(&mut m, M_INSTALLED, 400_000);
    let buf: Vec<u8> = (0..260)
        .map(|i| peek(&m, "mem", l4::BUF + i, Width::U8) as u8)
        .collect();
    assert_eq!(&buf[..3], &[0x01, 0x04, 0x43], "Get ID: the C011's 0x443");
    assert_eq!(buf[3], BL_ID, "the bootloader ID byte (AN2606)");
    assert_eq!(&buf[4..], &app[..256], "the first page read back");
    let flash: Vec<u8> = (0..512)
        .map(|i| peek(&m, "gpu.mem", 0x0800_0000 + i, Width::U8) as u8)
        .collect();
    assert_eq!(flash, app, "the C011's flash holds the image");

    // -- the main chip draws ---------------------------------------------
    run_to(&mut m, M_DREW, 200_000);
    assert_eq!(rgb565(&lcd, 0, 0), RED);
    assert_eq!(rgb565(&lcd, 15, 15), RED);
    assert_eq!(rgb565(&lcd, 16, 16), 0, "nothing of the GPU's yet");
    let first = frame_hash(&lcd);
    go(&m, 1);

    // -- the GPU draws while it holds the bus ----------------------------
    run_to(&mut m, M_GPU_DREW, 200_000);
    assert_eq!(peek(&m, "gpu.mem", c0::COUNTER, Width::U32), 1, "one frame");
    assert_eq!(rgb565(&lcd, 16, 16), GREEN);
    assert_eq!(rgb565(&lcd, 31, 31), GREEN);
    assert_eq!(rgb565(&lcd, 0, 0), RED, "and left the main chip's alone");
    assert_eq!(
        rgb565(&lcd, 32, 0),
        0,
        "and the main chip waits to take it back"
    );
    let second = frame_hash(&lcd);
    go(&m, 2);

    // -- the main chip takes it back -------------------------------------
    run_to(&mut m, M_DREW_AGAIN, 200_000);
    assert_eq!(rgb565(&lcd, 32, 0), BLUE);
    assert_eq!(rgb565(&lcd, 47, 15), BLUE);
    assert_eq!(rgb565(&lcd, 16, 16), GREEN);
    let third = frame_hash(&lcd);

    // Three different pictures, and the regression values for them.
    assert!(first != second && second != third);
    assert_eq!(
        [first, second, third],
        FRAME_HASHES,
        "{first:#018x} {second:#018x} {third:#018x}"
    );
    // The hand-overs were clean: no pad ever drove against the other.
    for (port, fights) in panel_nets(&m) {
        assert_eq!(fights, 0, "gpioa.{port}'s net saw two drivers fight");
    }
}

/// The frame memory's FNV-1a after each of the three draws. The main
/// firmware waits for the test at each mark (`go`), so each is that draw
/// alone, however the scheduler orders the two chips' turns. Without the
/// wait the second could hold whatever of the main chip's blue square it
/// had drawn by the time the test looked, and changed when the order did.
const FRAME_HASHES: [u64; 3] = [
    0x1ea0_df64_3efa_3b25,
    0xac35_2e4c_511a_8625,
    0x0d4a_f611_3cf6_4e25,
];

#[test]
fn a_snapshot_of_the_two_chip_board_resumes_into_the_same_state() {
    let app = gpu_firmware();
    let main = main_firmware(&app);
    let (mut m, lcd) = board(main.clone());
    run_to(&mut m, M_DREW, 600_000);
    let bytes = m.save().expect("the two-chip board saves");

    let (mut other, other_lcd) = board(main);
    other.load(&bytes).expect("and loads");
    assert_eq!(other.state_hash().unwrap(), m.state_hash().unwrap());
    assert_eq!(
        frame_hash(&other_lcd),
        frame_hash(&lcd),
        "the frame came too"
    );

    // Both run on through the GPU's turn and the main chip's second draw.
    go(&m, 2);
    go(&other, 2);
    run_us(&mut m, 60_000);
    run_us(&mut other, 60_000);
    assert_eq!(mark(&m), M_DREW_AGAIN, "the original finished");
    assert_eq!(mark(&other), M_DREW_AGAIN, "the restored one finished");
    assert_eq!(other.state_hash().unwrap(), m.state_hash().unwrap());
    assert_eq!(frame_hash(&other_lcd), frame_hash(&lcd));
}

#[test]
fn two_pads_fighting_on_a_panel_line_is_counted_not_fatal() {
    // No firmware on either chip that touches the panel: the test drives the
    // two pads itself, with plain register writes through each chip's space.
    let (mut m, _lcd) = board(Vec::new());
    let sck = |m: &Machine| {
        panel_nets(m)
            .into_iter()
            .find(|(p, _)| *p == "p5")
            .expect("the SCK net")
            .1
    };
    assert_eq!(sck(&m), 0);
    // Clock both ports, then PA5 a push-pull output on each: high on the
    // L4S5, low on the C011.
    poke(&m, "mem", l4::RCC + u32::from(l4::RCC_AHB2ENR), 1);
    poke(&m, "gpu.mem", c0::RCC + u32::from(c0::RCC_IOPENR), 1);
    poke(&m, "mem", l4::GPIOA + u32::from(BSRR), 1 << 5);
    poke(&m, "gpu.mem", c0::GPIOA + u32::from(BSRR), 1 << (5 + 16));
    let moder = |m: &Machine, space: &str, base: u32| {
        let v = peek(m, space, base, Width::U32) as u32;
        poke(m, space, base, v & !(3 << 10) | 1 << 10);
    };
    moder(&m, "mem", l4::GPIOA);
    moder(&m, "gpu.mem", c0::GPIOA);
    assert!(sck(&m) > 0, "the fight is counted on the net");
    // Equal strength both ways: the net resolves low, as a wired line does
    // when one stage sinks what the other sources.
    assert_eq!(
        peek(&m, "gpu.mem", c0::GPIOA + u32::from(IDR), Width::U32) & 1 << 5,
        0
    );
    run_us(&mut m, 100);
}

// ---------------------------------------------------------------------------
// The C011's own I2C slave, polled, under the default quantum (rsemu#215)
// ---------------------------------------------------------------------------

/// The C011's I2C1 (RM0490 §2.2, §23.7).
mod c0i2c {
    pub(super) const BASE: u32 = 0x4000_5400;
    pub(super) const RCC_APBENR1: u16 = 0x3c;
    pub(super) const I2C1EN: u32 = 1 << 21;
    pub(super) const CR1: u16 = 0x00;
    pub(super) const OAR1: u16 = 0x08;
    pub(super) const ISR: u16 = 0x18;
    pub(super) const ICR: u16 = 0x1c;
    pub(super) const RXDR: u16 = 0x24;
    pub(super) const TXDR: u16 = 0x28;
    pub(super) const TXIS: u16 = 1 << 1;
    pub(super) const RXNE: u16 = 1 << 2;
    pub(super) const ADDR: u16 = 1 << 3;
    pub(super) const NACKF: u16 = 1 << 4;
    pub(super) const STOPF: u16 = 1 << 5;
}

/// The C011 firmware's slave address, and what it answers command `0x76`
/// with.
const GPU_ADDR: u16 = 0x65;
const GPU_CMD: u16 = 0x76;
const GPU_REPLY: &[u8; 6] = b"1.3.3\0";
/// Where the C011 keeps its reply, in flash.
const GPU_REPLY_AT: u32 = c0::FLASH + 0x1c0;
/// The C011 firmware's "not ready" padding, in flash.
const GPU_NOT_READY: u32 = GPU_REPLY_AT + 0x10;
/// The C011 counts STOPs here and keeps the last byte written to it at +4.
const GPU_STOPS: u32 = c0::COUNTER;

/// The C011 as a polled I2C slave at [`GPU_ADDR`]: no interrupts, a main
/// loop that looks at `I2C_ISR` and serves `ADDR`, `RXNE`, `TXIS`, `STOPF`
/// and `NACKF` in turn, then spends a while on other work. The block
/// stretches SCL until software has served what it asked for (RM0490,
/// I2C slave clock stretching), so every byte of a transaction waits for
/// this loop.
fn gpu_slave_firmware() -> Vec<u8> {
    gpu_slave_firmware_with(false)
}

/// [`gpu_slave_firmware`], or with `exec_on_stop` the way the Coldcard Q's
/// GPU firmware answers a command (rsemu#233): the reply is not ready until
/// the loop has served the write's `STOPF` and executed the command, and a
/// read addressed before that gets [`GPU_NOT_READY`]'s `FF` padding. The
/// loop still looks at `ADDR` first, so a read whose `ADDR` is already set
/// when the loop first sees the write's `STOPF` is answered `FF`, which is
/// what the firmware would answer on silicon had the C011 not run between
/// the STOP and the read.
fn gpu_slave_firmware_with(exec_on_stop: bool) -> Vec<u8> {
    let mut a = Asm::default();
    a.li(0, c0::RCC)
        .modify(0, c0i2c::RCC_APBENR1, 0, c0i2c::I2C1EN);
    a.li(0, c0i2c::BASE);
    a.put(0, c0i2c::OAR1, 1 << 15 | u32::from(GPU_ADDR) << 1);
    a.put(0, c0i2c::CR1, 1);
    a.li(3, GPU_STOPS).movs(1, 0).str(1, 3, 0);
    a.li(6, GPU_REPLY_AT).li(7, GPU_NOT_READY);
    a.label("g_loop").ldr(1, 0, c0i2c::ISR);
    a.movs(2, c0i2c::ADDR).tst(1, 2).bcc(NE, "g_addr");
    a.movs(2, c0i2c::RXNE).tst(1, 2).bcc(NE, "g_rxne");
    a.movs(2, c0i2c::TXIS).tst(1, 2).bcc(NE, "g_txis");
    a.movs(2, c0i2c::STOPF).tst(1, 2).bcc(NE, "g_stopf");
    a.movs(2, c0i2c::NACKF).tst(1, 2).bcc(NE, "g_nackf");
    // Other work: about ten microseconds at 12 MHz.
    a.movs(5, 40);
    a.label("g_work").subs(5, 1).bcc(NE, "g_work");
    a.b("g_loop");
    // A new transaction: rewind the reply.
    a.label("g_addr");
    if exec_on_stop {
        a.mov(6, 7);
    } else {
        a.li(6, GPU_REPLY_AT);
    }
    a.movs(2, c0i2c::ADDR).str(2, 0, c0i2c::ICR).b("g_loop");
    a.label("g_rxne")
        .ldr(2, 0, c0i2c::RXDR)
        .str(2, 3, 4)
        .b("g_loop");
    a.label("g_txis").ldrb(2, 6, 0).adds(6, 1);
    a.str(2, 0, c0i2c::TXDR).b("g_loop");
    a.label("g_stopf")
        .movs(2, c0i2c::STOPF)
        .str(2, 0, c0i2c::ICR);
    a.ldr(2, 3, 0).adds(2, 1).str(2, 3, 0);
    if exec_on_stop {
        // Execute what was written: the version command readies the reply,
        // anything else (the read's own STOP) leaves it not ready.
        a.li(7, GPU_NOT_READY).ldr(2, 3, 4).cmp_i(2, GPU_CMD);
        a.bcc(NE, "g_loop");
        a.li(7, GPU_REPLY_AT).movs(2, 0).str(2, 3, 4);
    }
    a.b("g_loop");
    a.label("g_nackf")
        .movs(2, c0i2c::NACKF)
        .str(2, 0, c0i2c::ICR);
    a.b("g_loop");
    a.pool(false);
    let code = a.finish(c0::CODE);
    let mut img = image(c0::STACK, c0::FLASH, c0::CODE, &code);
    let at = (GPU_REPLY_AT - c0::FLASH) as usize;
    assert!(img.len() <= at, "the code runs into the reply");
    img.resize(at, 0xff);
    img.extend_from_slice(GPU_REPLY);
    img.resize((GPU_NOT_READY - c0::FLASH) as usize + GPU_REPLY.len(), 0xff);
    img
}

/// What the host leaves at [`l4::MARK`] when the C011 does not acknowledge
/// its address.
const NACKED: u64 = 0xed;

/// The host's wait for the C011 to boot: a few milliseconds at 4 MHz.
const GPU_BOOT_LOOPS: u32 = 4_000;

/// How many times the host looks at SCL after releasing it before it
/// gives up on a stretching target: some 450 us at the L4S5's 4 MHz, under
/// the default 1 ms quantum and far over what the C011's loop takes to
/// serve a byte.
const SCL_PATIENCE: u16 = 255;

/// The L4S5 bit-banging the C011's slave on PB6/PB7 the way a driver with
/// a clock-stretch timeout does: write [`GPU_CMD`], STOP, then read
/// [`GPU_REPLY`]'s length into [`l4::BUF`] and leave [`M_INSTALLED`] at
/// [`l4::MARK`]. A stretch that outlasts [`SCL_PATIENCE`] leaves
/// [`FAILED`] there instead; `MARK + 4` counts the SCL releases that
/// were seen.
fn gpu_slave_host_firmware() -> Vec<u8> {
    gpu_slave_host_firmware_with(0)
}

/// [`gpu_slave_host_firmware`] with `gap` turns of a delay loop (about a
/// microsecond each at the L4S5's 4 MHz) between the write's STOP and the
/// read's START: the time a driver spends between the two.
fn gpu_slave_host_firmware_with(gap: u32) -> Vec<u8> {
    const SCL_SET: u32 = 1 << 6;
    const SCL_CLR: u32 = 1 << 22;
    const SDA_SET: u32 = 1 << 7;
    const SDA_CLR: u32 = 1 << 23;
    let mut a = Asm::default();
    a.li(0, l4::RCC).put(0, l4::RCC_AHB2ENR, 1 << 1);
    a.li(0, l4::GPIOB).modify(0, OTYPER, 0, 3 << 6);
    a.put(0, BSRR, 3 << 6)
        .modify(0, MODER, 0xf << 12, 0x5 << 12);
    a.li(0, l4::MARK).movs(1, 0).str(1, 0, 4);
    a.li(4, l4::GPIOB).li(6, l4::BUF);
    // Give the C011 time to boot and set its slave up: a few milliseconds,
    // so the transaction starts in the middle of some round.
    a.li(5, GPU_BOOT_LOOPS);
    a.label("h_boot").subs(5, 1).bcc(NE, "h_boot");
    // Write the command.
    a.bl("i2c_start").movs(0, GPU_ADDR << 1).bl("i2c_tx");
    a.cmp_i(0, 0).bcc(NE, "nacked");
    a.movs(0, GPU_CMD).bl("i2c_tx").bl("i2c_stop");
    if gap > 0 {
        a.li(5, gap);
        a.label("h_gap").subs(5, 1).bcc(NE, "h_gap");
    }
    // Read the answer: ACK all but the last byte.
    a.bl("i2c_start").movs(0, GPU_ADDR << 1 | 1).bl("i2c_tx");
    a.cmp_i(0, 0).bcc(NE, "nacked");
    a.movs(7, GPU_REPLY.len() as u16);
    a.label("h_byte")
        .subs(7, 1)
        .movs(0, 0)
        .cmp_i(7, 0)
        .bcc(NE, "h_go");
    a.movs(0, 1);
    a.label("h_go").bl("i2c_rx").strb(0, 6, 0).adds(6, 1);
    a.cmp_i(7, 0).bcc(NE, "h_byte");
    a.bl("i2c_stop");
    a.li(0, l4::MARK).movs(1, M_INSTALLED as u16).str(1, 0, 0);
    a.label("h_done").b("h_done");
    a.label("fail")
        .li(0, l4::MARK)
        .movs(1, FAILED as u16)
        .str(1, 0, 0);
    a.label("h_hang").b("h_hang");
    a.label("nacked")
        .li(0, l4::MARK)
        .movs(1, NACKED as u16)
        .str(1, 0, 0);
    a.b("h_hang");
    a.pool(false);

    // Release SCL and wait for it, at most SCL_PATIENCE looks. r1, r5.
    a.label("scl_high")
        .put(4, BSRR, SCL_SET)
        .movs(5, SCL_PATIENCE);
    a.label("sh_wait")
        .ldr(1, 4, IDR)
        .lsls(1, 1, 25)
        .bcc(MI, "sh_ok");
    a.subs(5, 1).bcc(NE, "sh_wait").b("fail");
    a.label("sh_ok")
        .li(1, l4::MARK)
        .ldr(5, 1, 4)
        .adds(5, 1)
        .str(5, 1, 4);
    a.bx_lr();
    a.label("scl_low").put(4, BSRR, SCL_CLR).bx_lr();
    a.label("i2c_start")
        .push()
        .put(4, BSRR, SDA_SET)
        .bl("scl_high");
    a.put(4, BSRR, SDA_CLR).bl("scl_low").pop();
    a.label("i2c_stop")
        .push()
        .put(4, BSRR, SDA_CLR)
        .bl("scl_high");
    a.put(4, BSRR, SDA_SET).pop();
    a.pool(false);
    // r0 = byte out; returns r0 = 0 for ACK. r3 counts.
    a.label("i2c_tx").push().movs(3, 8);
    a.label("tx_bit").movs(1, 0x80).tst(0, 1).bcc(EQ, "tx_zero");
    a.put(4, BSRR, SDA_SET).b("tx_clk");
    a.label("tx_zero").put(4, BSRR, SDA_CLR);
    a.label("tx_clk").bl("scl_high").bl("scl_low");
    a.lsls(0, 0, 1).subs(3, 1).bcc(NE, "tx_bit");
    a.put(4, BSRR, SDA_SET).bl("scl_high");
    a.ldr(0, 4, IDR).lsls(0, 0, 24).lsrs(0, 0, 31);
    a.bl("scl_low").pop();
    // r0 = non-zero to NACK; returns the byte in r0. r2 counts, r3 shifts.
    a.label("i2c_rx").push().mov(7, 0).put(4, BSRR, SDA_SET);
    a.movs(3, 0).movs(2, 8);
    a.label("rx_bit").bl("scl_high");
    a.ldr(1, 4, IDR).lsls(1, 1, 24).lsrs(1, 1, 31);
    a.lsls(3, 3, 1).orrs(3, 1).bl("scl_low");
    a.subs(2, 1).bcc(NE, "rx_bit");
    a.cmp_i(7, 0).bcc(NE, "rx_nack");
    a.put(4, BSRR, SDA_CLR).b("rx_ackd");
    a.label("rx_nack").put(4, BSRR, SDA_SET);
    a.label("rx_ackd").bl("scl_high").bl("scl_low");
    a.put(4, BSRR, SDA_SET).mov(0, 3).pop();
    a.pool(false);
    let code = a.finish(l4::CODE);
    image(l4::STACK, l4::FLASH, l4::CODE, &code)
}

/// Run the host's write-then-read against the C011's polled slave: the
/// bytes it read, or how many SCL releases it saw before a stretch
/// outlasted its patience.
fn read_gpu_slave(quantum: Option<GlobalTime>) -> (Machine, Result<Vec<u8>, u64>) {
    run_gpu_slave(gpu_slave_host_firmware(), gpu_slave_firmware(), quantum)
}

/// Run `host` against `gpu` until the host finishes or fails.
fn run_gpu_slave(
    host: Vec<u8>,
    gpu: Vec<u8>,
    quantum: Option<GlobalTime>,
) -> (Machine, Result<Vec<u8>, u64>) {
    let (mut m, _lcd) = board_with(host, gpu, quantum);
    let mut elapsed = 0;
    while mark(&m) == 0 && elapsed < 20_000 {
        run_us(&mut m, 250);
        elapsed += 250;
    }
    let got = match mark(&m) {
        M_INSTALLED => Ok((0..GPU_REPLY.len() as u32)
            .map(|i| peek(&m, "mem", l4::BUF + i, Width::U8) as u8)
            .collect()),
        FAILED => Err(peek(&m, "mem", l4::MARK + 4, Width::U32)),
        NACKED => panic!("the C011 did not acknowledge its address: not up yet?"),
        other => panic!("the host neither finished nor failed in {elapsed} us (mark {other})"),
    };
    (m, got)
}

/// rsemu#215: under the default 1 ms quantum, a bit-banged transaction to
/// the C011's own polled slave is not lost to the C011 not having run yet
/// when it stretches SCL.
#[test]
fn a_bit_banged_read_of_the_c011s_polled_slave_survives_the_default_quantum() {
    let (m, got) = read_gpu_slave(None);
    assert_eq!(
        got.as_deref(),
        Ok(&GPU_REPLY[..]),
        "the host gave up on a stretch (Err: the SCL releases it saw)"
    );
    assert_eq!(
        peek(&m, "gpu.mem", GPU_STOPS + 4, Width::U32),
        u64::from(GPU_CMD)
    );
    assert_eq!(peek(&m, "gpu.mem", GPU_STOPS, Width::U32), 2, "two STOPs");
}

/// The same transaction with the run's quantum cut to 20 us, which is how
/// an embedder worked around #215.
#[test]
fn a_bit_banged_read_of_the_c011s_polled_slave_at_a_fine_quantum() {
    let (_m, got) = read_gpu_slave(Some(GlobalTime::from_nanos(20_000)));
    assert_eq!(got.as_deref(), Ok(&GPU_REPLY[..]));
}

/// The host's pause between the write's STOP and the read's START in the
/// #233 case: about a hundred microseconds, the C011's loop many times over.
const GPU_GAP_LOOPS: u32 = 100;

/// rsemu#233: under the default quantum, a polled C011 that executes its
/// command when it serves the write's `STOPF` has done so by the time the
/// read that follows the STOP is addressed, as it has on silicon, where the
/// C011 runs throughout the host's pause rather than at the end of its turn.
#[test]
fn a_read_after_a_stop_finds_the_command_the_c011_executed_on_stopf() {
    let (m, got) = run_gpu_slave(
        gpu_slave_host_firmware_with(GPU_GAP_LOOPS),
        gpu_slave_firmware_with(true),
        None,
    );
    assert_eq!(
        got.as_deref(),
        Ok(&GPU_REPLY[..]),
        "the read was answered before the C011 served the write's STOPF"
    );
    assert_eq!(peek(&m, "gpu.mem", GPU_STOPS, Width::U32), 2, "two STOPs");
}

/// The same at a 20 us quantum, which is how an embedder worked around #233.
#[test]
fn a_read_after_a_stop_at_a_fine_quantum() {
    let (_m, got) = run_gpu_slave(
        gpu_slave_host_firmware_with(GPU_GAP_LOOPS),
        gpu_slave_firmware_with(true),
        Some(GlobalTime::from_nanos(20_000)),
    );
    assert_eq!(got.as_deref(), Ok(&GPU_REPLY[..]));
}

// ---------------------------------------------------------------------------
// A chip select raised on `FTLVL == 00` (#217)
// ---------------------------------------------------------------------------

/// A C011 firmware that frames every command and every run of parameters
/// in a chip select of its own, and closes each the way the Coldcard Q's
/// GPU firmware does: wait for `SPI_SR.FTLVL == 00`, then raise CS. It never
/// waits for `BSY` and never drains the receive side.
///
/// The script is `1 c` a command, `2 n d…` `n` data bytes, `0` the end;
/// at the end it counts at [`c0::COUNTER`].
fn cs_on_ftlvl_firmware(script: &[u8]) -> Vec<u8> {
    const PINS: u32 = 3 << 8 | 3 << 10 | 3 << 12 | 3 << 14;
    const OWNED: u32 = 1 << 8 | 2 << 10 | 1 << 12 | 2 << 14;
    const SCRIPT: u32 = c0::FLASH + 0x400;
    const CS: u32 = 4;
    const DC: u32 = 6;
    let mut a = Asm::default();
    a.li(0, c0::RCC).put(0, c0::RCC_IOPENR, 1);
    a.put(0, c0::RCC_APBENR2, 1 << 12);
    a.li(6, c0::GPIOA).put(6, BSRR, 1 << CS).put(6, AFRL, 0);
    a.modify(6, MODER, PINS, OWNED);
    a.li(4, c0::SPI1)
        .put(4, SPI_CR2, CR2_8BIT)
        .put(4, SPI_CR1, CR1_ON);
    a.li(5, SCRIPT);
    a.label("next").ldrb(0, 5, 0).adds(5, 1);
    a.cmp_i(0, 1).bcc(EQ, "cmd");
    a.cmp_i(0, 2).bcc(EQ, "data");
    a.li(3, c0::COUNTER).ldr(1, 3, 0).adds(1, 1).str(1, 3, 0);
    a.label("end").b("end");
    a.pool(false);
    a.label("cmd")
        .put(6, BSRR, 1 << (DC + 16))
        .put(6, BSRR, 1 << (CS + 16));
    a.ldrb(0, 5, 0).adds(5, 1).strb(0, 4, SPI_DR).b("close");
    a.label("data")
        .put(6, BSRR, 1 << DC)
        .put(6, BSRR, 1 << (CS + 16));
    a.ldrb(7, 5, 0).adds(5, 1);
    a.label("byte").spin(4, SPI_SR, 1 << 1, false);
    a.ldrb(0, 5, 0).adds(5, 1).strb(0, 4, SPI_DR);
    a.subs(7, 1).bcc(NE, "byte");
    // FTLVL == 00, then CS up: the last byte is in the shifter, and the
    // time it has left is what the poll and the store cost.
    a.label("close").spin(4, SPI_SR, 3 << 11, true);
    a.put(6, BSRR, 1 << CS).b("next");
    a.pool(false);
    let code = a.finish(c0::CODE);
    let mut img = image(c0::STACK, c0::FLASH, c0::CODE, &code);
    let at = (SCRIPT - c0::FLASH) as usize;
    assert!(img.len() <= at, "the code runs into the script");
    img.resize(at, 0xff);
    img.extend_from_slice(script);
    img
}

/// A script for [`cs_on_ftlvl_firmware`]: wake, 5-6-5, and fill
/// `x0..=x1` by `y0..=y1` with `colour`.
fn cs_script(x0: u8, y0: u8, x1: u8, y1: u8, colour: u16) -> Vec<u8> {
    let mut s = vec![1, 0x11, 1, 0x3a, 2, 1, 0x05];
    s.extend_from_slice(&[1, 0x2a, 2, 4, 0, x0, 0, x1]); // CASET
    s.extend_from_slice(&[1, 0x2b, 2, 4, 0, y0, 0, y1]); // RASET
    s.extend_from_slice(&[1, 0x2c]); // RAMWR
    let n = usize::from(x1 - x0 + 1) * usize::from(y1 - y0 + 1);
    let [hi, lo] = colour.to_be_bytes();
    s.extend_from_slice(&[2, u8::try_from(2 * n).expect("one run")]);
    for _ in 0..n {
        s.extend_from_slice(&[hi, lo]);
    }
    s.push(0);
    s
}

/// An L4S5 that leaves the panel alone.
fn idle_main() -> Vec<u8> {
    let mut a = Asm::default();
    a.label("idle").b("idle");
    image(l4::STACK, l4::FLASH, l4::CODE, &a.finish(l4::CODE))
}

/// The C011's SPI1 sits behind its AHB-to-APB bridge and its core has no
/// write buffer, so the poll of `FTLVL` and the store to `DR` before it each
/// cost a transfer, and a CS raised as soon as `FTLVL` reads `00` lands after
/// the last byte has shifted out: every command and parameter reaches the
/// panel whole (ST7789V §8.4.2), and the rectangle lands in its window.
#[test]
fn a_chip_select_raised_on_an_empty_tx_fifo_leaves_the_last_byte_whole() {
    let (x0, y0, x1, y1) = (8, 8, 11, 11);
    let fw = cs_on_ftlvl_firmware(&cs_script(x0, y0, x1, y1, RED));
    let (mut m, lcd) = board_with(idle_main(), fw, None);
    let mut elapsed = 0;
    while peek(&m, "gpu.mem", c0::COUNTER, Width::U32) == 0 && elapsed < 20_000 {
        run_us(&mut m, 250);
        elapsed += 250;
    }
    assert_eq!(
        peek(&m, "gpu.mem", c0::COUNTER, Width::U32),
        1,
        "the C011 ran its script"
    );
    for y in u32::from(y0)..=u32::from(y1) {
        for x in u32::from(x0)..=u32::from(x1) {
            assert_eq!(rgb565(&lcd, x, y), RED, "({x}, {y}) inside the window");
        }
    }
    for (x, y) in [(7, 8), (12, 8), (8, 7), (8, 12), (0, 0)] {
        assert_eq!(rgb565(&lcd, x, y), 0, "({x}, {y}) outside it");
    }
}
