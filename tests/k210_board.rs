//! The `k210` board end to end: the boot ROM loading an image onto both
//! harts at once, its `printf`, UARTHS output, the FPIOA routing a
//! GPIOHS pin to the panel's D/CX, the SPI0 path into the ST7789, a DVP frame
//! landing in SRAM, privileged-specification 1.9.1 CSRs from firmware, and
//! a board snapshot that resumes into the same state.
//!
//! The firmware is assembled here, a few dozen instructions each, rather
//! than built with a toolchain: the tests need no download and no compiler,
//! and each program says exactly which register it touches. Addresses and
//! fields are the Kendryte standalone SDK's (Apache-2.0) `platform.h`,
//! `uarths.h`, `fpioa.h`, `gpiohs.h`, `spi.h` and `dvp.h`.

#![cfg(feature = "machine-k210")]

use std::collections::BTreeMap;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::chardev::ports;
use rsemu::machine::{Machine, catalog};

// ---------------------------------------------------------------------------
// A small assembler: enough RV64I to write board firmware with labels.
// ---------------------------------------------------------------------------

const ZERO: u32 = 0;
const RA: u32 = 1;
const SP: u32 = 2;
const T0: u32 = 5;
const T1: u32 = 6;
const T2: u32 = 7;
const A0: u32 = 10;
const A1: u32 = 11;
const A2: u32 = 12;
const A3: u32 = 13;
const A4: u32 = 14;
const A5: u32 = 15;
const A6: u32 = 16;
const A7: u32 = 17;

enum Item {
    Word(u32),
    Branch {
        funct3: u32,
        rs1: u32,
        rs2: u32,
        label: &'static str,
    },
    Jump {
        label: &'static str,
    },
}

#[derive(Default)]
struct Asm {
    items: Vec<Item>,
    labels: BTreeMap<&'static str, usize>,
}

const fn i_type(opcode: u32, funct3: u32, rd: u32, rs1: u32, imm: i32) -> u32 {
    ((imm as u32 & 0xfff) << 20) | (rs1 << 15) | (funct3 << 12) | (rd << 7) | opcode
}

impl Asm {
    fn word(&mut self, w: u32) -> &mut Self {
        self.items.push(Item::Word(w));
        self
    }
    fn label(&mut self, name: &'static str) -> &mut Self {
        self.labels.insert(name, self.items.len());
        self
    }
    /// `li rd, value` for any value a `lui`/`addi` pair reaches, plus
    /// `0x8000_0000`-and-up addresses through a shift.
    fn li(&mut self, rd: u32, value: u64) -> &mut Self {
        let v = value as i64;
        if (-2048..2048).contains(&v) {
            return self.word(i_type(0x13, 0, rd, ZERO, v as i32));
        }
        if (0x8000_0000..0x1_0000_0000).contains(&value) {
            // Build it below 2 GiB and add the top bit by a shift and an or.
            self.li(rd, value & 0x7fff_ffff);
            self.li(T2, 1);
            self.word(i_type(0x13, 1, T2, T2, 31));
            return self.word(0x33 | (rd << 7) | (6 << 12) | (rd << 15) | (T2 << 20));
        }
        let lo = ((value as i32) << 20) >> 20;
        let hi = (value as i32).wrapping_sub(lo) as u32;
        self.word(0x37 | (rd << 7) | (hi & 0xffff_f000));
        if lo != 0 {
            self.word(i_type(0x13, 0, rd, rd, lo));
        }
        self
    }
    fn sw(&mut self, rs2: u32, rs1: u32, imm: i32) -> &mut Self {
        let imm = imm as u32;
        self.word(
            0x23 | ((imm & 0x1f) << 7) | (2 << 12) | (rs1 << 15) | (rs2 << 20) | ((imm >> 5) << 25),
        )
    }
    fn sd(&mut self, rs2: u32, rs1: u32, imm: i32) -> &mut Self {
        let imm = imm as u32;
        self.word(
            0x23 | ((imm & 0x1f) << 7) | (3 << 12) | (rs1 << 15) | (rs2 << 20) | ((imm >> 5) << 25),
        )
    }
    fn lw(&mut self, rd: u32, rs1: u32, imm: i32) -> &mut Self {
        self.word(i_type(0x03, 2, rd, rs1, imm))
    }
    fn csrr(&mut self, rd: u32, csr: u32) -> &mut Self {
        self.word(i_type(0x73, 2, rd, ZERO, csr as i32))
    }
    fn csrw(&mut self, csr: u32, rs1: u32) -> &mut Self {
        self.word(i_type(0x73, 1, ZERO, rs1, csr as i32))
    }
    fn andi(&mut self, rd: u32, rs1: u32, imm: i32) -> &mut Self {
        self.word(i_type(0x13, 7, rd, rs1, imm))
    }
    fn bne(&mut self, rs1: u32, rs2: u32, label: &'static str) -> &mut Self {
        self.items.push(Item::Branch {
            funct3: 1,
            rs1,
            rs2,
            label,
        });
        self
    }
    fn beq(&mut self, rs1: u32, rs2: u32, label: &'static str) -> &mut Self {
        self.items.push(Item::Branch {
            funct3: 0,
            rs1,
            rs2,
            label,
        });
        self
    }
    fn j(&mut self, label: &'static str) -> &mut Self {
        self.items.push(Item::Jump { label });
        self
    }
    fn wfi(&mut self) -> &mut Self {
        self.word(0x1050_0073)
    }
    /// Write the low byte of `value` to the 32-bit register at `addr`.
    fn store(&mut self, addr: u64, value: u64) -> &mut Self {
        self.li(T0, addr).li(T1, value).sw(T1, T0, 0)
    }

    fn bytes(&self) -> Vec<u8> {
        let mut out = Vec::new();
        for (n, item) in self.items.iter().enumerate() {
            let target = |label: &str| -> i32 {
                let at = *self
                    .labels
                    .get(label)
                    .unwrap_or_else(|| panic!("no label {label}"));
                (at as i32 - n as i32) * 4
            };
            let w = match item {
                Item::Word(w) => *w,
                Item::Branch {
                    funct3,
                    rs1,
                    rs2,
                    label,
                } => {
                    let imm = target(label) as u32;
                    (((imm >> 12) & 1) << 31)
                        | (((imm >> 5) & 0x3f) << 25)
                        | (rs2 << 20)
                        | (rs1 << 15)
                        | (funct3 << 12)
                        | (((imm >> 1) & 0xf) << 8)
                        | (((imm >> 11) & 1) << 7)
                        | 0x63
                }
                Item::Jump { label } => {
                    let imm = target(label) as u32;
                    (((imm >> 20) & 1) << 31)
                        | (((imm >> 1) & 0x3ff) << 21)
                        | (((imm >> 11) & 1) << 20)
                        | (((imm >> 12) & 0xff) << 12)
                        | 0x6f
                }
            };
            out.extend_from_slice(&w.to_le_bytes());
        }
        out
    }
}

// ---------------------------------------------------------------------------
// The board
// ---------------------------------------------------------------------------

const UARTHS: u64 = 0x3800_0000;
const GPIOHS: u64 = 0x3800_1000;
const CLINT: u64 = 0x0200_0000;
const FPIOA: u64 = 0x502b_0000;
/// Where the firmware leaves results for the test to read.
const MAILBOX: u64 = 0x8010_0000;

const MHARTID: u32 = 0xf14;
const MISA: u32 = 0x301;
const SPTBR: u32 = 0x180;
const MSTATUS: u32 = 0x300;
const MUCOUNTEREN: u32 = 0x320;

fn board(slot: &str, image: Vec<u8>) -> (Machine, rsemu::machine::BuildOptions) {
    board_with(&[], slot, image)
}

fn board_with(
    params: &[(&str, &str)],
    slot: &str,
    image: Vec<u8>,
) -> (Machine, rsemu::machine::BuildOptions) {
    let entry = catalog::machine("k210").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    // Both slots bound, the one not under test empty, as the CLI binds it.
    options.realize.media.insert("firmware", Vec::new());
    options.realize.media.insert("flash", Vec::new());
    options.realize.media.insert(slot, image);
    for (name, value) in params {
        options
            .resolve
            .params
            .push((String::from(*name), String::from(*value)));
    }
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("k210 does not realize: {e}"));
    (machine, options)
}

fn run(m: &mut Machine, micros: u64) {
    m.run_for(GlobalTime::from_nanos(micros * 1000))
        .expect("it runs");
}

fn peek(m: &Machine, at: u64, width: Width) -> u64 {
    m.space("mem")
        .expect("one space")
        .read(at, width, MemAttrs::DEBUG)
        .expect("mapped")
}

fn poke(m: &Machine, at: u64, value: u64) {
    m.space("mem")
        .expect("one space")
        .write(at, Width::U32, value, MemAttrs::DEFAULT)
        .expect("mapped");
}

/// The two-hart program, Kboot's hand-off: both harts arrive from the ROM
/// together, with no IPI. Hart 1 leaves its `mhartid` and sets a flag; hart
/// 0 waits for the flag (as Kboot's core 0 does), then enables UARTHS,
/// prints `A`, leaves its 1.9.1 CSR readings in the mailbox and sets a
/// second flag, on which hart 1 prints `B`.
fn two_hart_program() -> Vec<u8> {
    let mut a = Asm::default();
    a.csrr(A0, MHARTID).bne(A0, ZERO, "hart1");
    a.li(A1, MAILBOX);
    a.label("wait0")
        .lw(T1, A1, 40)
        .bne(T1, ZERO, "go0")
        .j("wait0");
    a.label("go0");
    // txctrl.txen; the divisor the SDK sets for 115200 at 390 MHz.
    a.store(UARTHS + 0x08, 1).store(UARTHS + 0x18, 3384);
    a.store(UARTHS, u64::from(b'A'));
    // 1.9.1: misa, sptbr (page number only), mstatus.VM, mucounteren.
    a.li(A1, MAILBOX);
    a.csrr(A2, MISA).sd(A2, A1, 0);
    a.li(A2, 0x1234)
        .csrw(SPTBR, A2)
        .csrr(A2, SPTBR)
        .sd(A2, A1, 8);
    a.li(A2, 5)
        .csrw(MUCOUNTEREN, A2)
        .csrr(A2, MUCOUNTEREN)
        .sd(A2, A1, 16);
    a.li(A2, 9 << 24)
        .csrw(MSTATUS, A2)
        .csrr(A2, MSTATUS)
        .sd(A2, A1, 24);
    a.li(A2, 0).csrw(MSTATUS, A2);
    a.li(A2, 1).sw(A2, A1, 44);
    a.label("idle").wfi().j("idle");
    a.label("hart1");
    a.li(A1, MAILBOX).sd(A0, A1, 32);
    a.li(A2, 1).sw(A2, A1, 40);
    a.label("wait1")
        .lw(T1, A1, 44)
        .bne(T1, ZERO, "go1")
        .j("wait1");
    a.label("go1");
    a.store(UARTHS, u64::from(b'B'));
    a.label("idle1").wfi().j("idle1");
    a.bytes()
}

#[test]
fn both_harts_start_together_and_uarths_prints() {
    let (mut m, options) = board("firmware", two_hart_program());
    let console = ports::open(&options.realize.hosts, "console").expect("UARTHS opened it");
    let mut out = String::new();
    for _ in 0..50 {
        run(&mut m, 100);
        out.push_str(&String::from_utf8_lossy(&console.drain()));
        if out.len() >= 2 {
            break;
        }
    }
    assert_eq!(out, "AB", "hart 0 prints, then hart 1 once flagged");
    assert_eq!(
        peek(&m, MAILBOX + 32, Width::U64),
        1,
        "hart 1 ran the image"
    );
    // Nobody sent an IPI.
    assert_eq!(peek(&m, CLINT + 4, Width::U32), 0);
}

/// Kboot's stage 0 and 1 print through the ROM's `printf` at its fixed
/// address, and `printk` beside it: a call with more arguments than `a1`…`a7`
/// hold, so the last ones are on the stack, then a `printk`, then the
/// `NULL` format Kboot's stage 0 starts with. Each return value goes to the
/// mailbox.
fn rom_printf_program() -> Vec<u8> {
    const FMT: u64 = 0x8020_0000;
    const FMT2: u64 = 0x8020_0100;
    const STR: u64 = 0x8020_0200;
    let fmt = b"* Loading app from flash at 0x%08X (%u B) %s %c%d %x %lx %lx|%d\n\0";
    let fmt2 = b"* Starting at 0x%08X ...\n\0";
    let mut a = Asm::default();
    a.csrr(A0, MHARTID).bne(A0, ZERO, "park");
    for (base, bytes) in [(FMT, &fmt[..]), (FMT2, &fmt2[..]), (STR, &b"kboot\0"[..])] {
        for (n, chunk) in bytes.chunks(4).enumerate() {
            let mut w = [0u8; 4];
            w[..chunk.len()].copy_from_slice(chunk);
            a.store(base + 4 * n as u64, u64::from(u32::from_le_bytes(w)));
        }
    }
    // Two stack arguments: the caller's 16 bytes at its sp.
    a.word(i_type(0x13, 0, SP, SP, -16));
    a.li(T1, 0xdead_beef).sd(T1, SP, 0);
    a.li(T1, (-5i64) as u64).sd(T1, SP, 8);
    a.li(A0, FMT).li(A1, 0x10000).li(A2, 1_234_567).li(A3, STR);
    a.li(A4, u64::from(b'!'))
        .li(A5, (-42i64) as u64)
        .li(A6, 0xabc);
    a.li(A7, 0x1234_5678);
    a.li(T0, 0x8800_1418).word(i_type(0x67, 0, RA, T0, 0)); // jalr ra, t0
    a.word(i_type(0x13, 0, SP, SP, 16));
    a.li(A1, MAILBOX).sd(A0, A1, 0);
    a.li(A0, FMT2).li(A1, 0x8000_0000);
    a.li(T0, 0x8800_16b0).word(i_type(0x67, 0, RA, T0, 0));
    a.li(A1, MAILBOX).sd(A0, A1, 8);
    a.li(A0, 0);
    a.li(T0, 0x8800_1418).word(i_type(0x67, 0, RA, T0, 0));
    a.li(A1, MAILBOX).sd(A0, A1, 16);
    a.li(T1, 1).sd(T1, A1, 24);
    a.label("idle").wfi().j("idle");
    a.label("park").wfi().j("park");
    a.bytes()
}

#[test]
fn the_rom_printf_prints_on_uarths_for_kboot() {
    let (mut m, options) = board("firmware", rom_printf_program());
    let console = ports::open(&options.realize.hosts, "console").expect("UARTHS opened it");
    let mut out = String::new();
    for _ in 0..200 {
        run(&mut m, 1000);
        out.push_str(&String::from_utf8_lossy(&console.drain()));
        if peek(&m, MAILBOX + 24, Width::U64) == 1 {
            break;
        }
    }
    out.push_str(&String::from_utf8_lossy(&console.drain()));
    let first = "* Loading app from flash at 0x00010000 (1234567 B) kboot !-42 abc \
                 12345678 deadbeef|-5\n";
    let second = "* Starting at 0x80000000 ...\n";
    assert_eq!(out, format!("{first}{second}"));
    assert_eq!(peek(&m, MAILBOX, Width::U64), first.len() as u64);
    assert_eq!(peek(&m, MAILBOX + 8, Width::U64), second.len() as u64);
    assert_eq!(peek(&m, MAILBOX + 16, Width::U64), 0, "printf(NULL)");
}

#[test]
fn the_1_9_1_csrs_from_firmware() {
    let (mut m, _) = board("firmware", two_hart_program());
    run(&mut m, 2000);
    let misa = peek(&m, MAILBOX, Width::U64);
    assert_eq!(misa >> 62, 2, "RV64");
    for letter in "acdfimsu".bytes() {
        assert_ne!(misa & (1 << (letter - b'a')), 0, "{}", letter as char);
    }
    assert_eq!(peek(&m, MAILBOX + 8, Width::U64), 0x1234, "sptbr");
    assert_eq!(
        peek(&m, MAILBOX + 16, Width::U64),
        5,
        "mucounteren at 0x320"
    );
    assert_eq!(
        peek(&m, MAILBOX + 24, Width::U64) >> 24 & 0x1f,
        9,
        "mstatus.VM = Sv39"
    );
}

#[test]
fn a_kflash_image_in_the_flash_boots_the_same_way() {
    let (mut m, options) = board("flash", kflash(&two_hart_program()));
    let console = ports::open(&options.realize.hosts, "console").unwrap();
    run(&mut m, 3000);
    assert_eq!(String::from_utf8_lossy(&console.drain()), "AB");
}

#[test]
fn a_blank_flash_parks_both_harts_in_the_rom() {
    let (mut m, options) = board("flash", vec![]);
    let console = ports::open(&options.realize.hosts, "console").unwrap();
    run(&mut m, 1000);
    assert!(console.drain().is_empty());
    assert_eq!(peek(&m, MAILBOX + 32, Width::U64), 0);
}

/// `machine` built with only the slots in `media` bound — none bound empty
/// on its behalf, as a library caller binds them (issue #191).
fn bound_alone(machine: &str, media: &[(&str, Vec<u8>)]) -> String {
    let entry = catalog::machine(machine).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    for (slot, image) in media {
        options.realize.media.insert(*slot, image.clone());
    }
    let registry = catalog::registry().expect("a registry");
    let mut m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{machine} does not realize: {e}"));
    let console = ports::open(&options.realize.hosts, "console").unwrap();
    run(&mut m, 3000);
    String::from_utf8_lossy(&console.drain()).into_owned()
}

/// `app` as kflash.py writes it at flash address 0.
fn kflash(app: &[u8]) -> Vec<u8> {
    let mut image = vec![0u8];
    image.extend_from_slice(&(app.len() as u32).to_le_bytes());
    image.extend_from_slice(app);
    let digest = sha256(&image);
    image.extend_from_slice(&digest);
    image
}

#[test]
fn the_flash_slot_alone_boots_with_firmware_unbound() {
    // The documented `--media flash=...` boot: `firmware` is optional, so
    // leaving it unbound is the empty application and the ROM reads flash.
    let flash = kflash(&two_hart_program());
    for machine in ["k210-soc", "k210"] {
        assert_eq!(bound_alone(machine, &[("flash", flash.clone())]), "AB");
    }
}

#[cfg(feature = "machine-m5stickv")]
#[test]
fn the_m5stickv_boots_from_the_flash_slot_alone() {
    let flash = kflash(&two_hart_program());
    assert_eq!(bound_alone("m5stickv", &[("flash", flash)]), "AB");
}

#[test]
fn the_firmware_slot_alone_boots_with_flash_unbound() {
    assert_eq!(
        bound_alone("k210", &[("firmware", two_hart_program())]),
        "AB"
    );
}

#[test]
fn nothing_bound_parks_the_harts_rather_than_failing_the_build() {
    assert_eq!(bound_alone("k210", &[]), "");
}

#[test]
fn a_board_snapshot_resumes_into_the_same_state() {
    let (mut m, _) = board("firmware", two_hart_program());
    run(&mut m, 30);
    let bytes = m.save().expect("a deterministic board saves");
    let (mut other, _) = board("firmware", two_hart_program());
    other.load(&bytes).expect("and loads");
    assert_eq!(other.state_hash().unwrap(), m.state_hash().unwrap());
    run(&mut m, 2000);
    run(&mut other, 2000);
    let hash = m.state_hash().unwrap();
    assert_eq!(
        other.state_hash().unwrap(),
        hash,
        "the two runs stay in step"
    );
    // The board's regression value: any change to what this firmware leaves
    // behind on the board moves it.
    assert_eq!(hash, TWO_HART_HASH, "{hash:#018x}");
}

/// The state hash after the two-hart program runs 2.03 ms. Moved for issue
/// #166 by three intended changes: the program itself (hart 1 now arrives
/// with hart 0 and they meet on mailbox flags), the boot ROM (UARTHS set up,
/// stacks, both harts released), and the board's new `xip-spi3` net and
/// 16 MiB SPI3 window. Moved again by the bottom page (`page0`) the chip
/// gained for the M5StickV's MaixPy; splitting the board into `k210-soc` and
/// `k210` alone leaves it where it was. Moved by `flash.spinor`'s v3 chunk,
/// which appends an N25Q's registers to every part's state.
const TWO_HART_HASH: u64 = 0x086c_cb35_2e7e_80fd;

#[cfg(all(feature = "cpu-riscv-lift", feature = "jit"))]
#[test]
fn the_translated_engine_and_the_interpreter_hash_alike() {
    // `part = "k210"` runs on the translated engine too. Sleep skipping and
    // coupling are the interpreter's alone, so both engines run without
    // them here, and then they are the same machine at every checkpoint.
    // Uncoupled, each hart spins out a whole quantum on the other's flag, so
    // the handshake takes a few milliseconds.
    let hashes = |engine: &str| {
        let (mut m, options) = board_with(
            &[
                ("engine", engine),
                ("idle-skip", "false"),
                ("interleave", "0"),
            ],
            "firmware",
            two_hart_program(),
        );
        let console = ports::open(&options.realize.hosts, "console").unwrap();
        let mut out = Vec::new();
        for _ in 0..20 {
            run(&mut m, 1000);
            out.push(m.state_hash().unwrap());
        }
        (out, String::from_utf8_lossy(&console.drain()).into_owned())
    };
    let (interp, printed) = hashes("interp");
    assert_eq!(printed, "AB");
    assert_eq!(hashes("jit"), (interp, printed));
}

/// `FUNC_GPIOHS0` (SDK `fpioa.h`).
const FUNC_GPIOHS0: u64 = 24;

#[test]
fn the_fpioa_routes_a_gpiohs_pin_to_a_pad() {
    // Firmware's view: IO38 (the panel's D/CX on a Maix board) set to
    // GPIOHS2, driven high and then low. GPIOHS reads its own pin back
    // through the pad, which is what `gpiohs_get_pin` does.
    let mut a = Asm::default();
    a.store(FPIOA + 38 * 4, (FUNC_GPIOHS0 + 2) | (1 << 12) | (1 << 20));
    a.store(GPIOHS + 0x04, 1 << 2) // input_en
        .store(GPIOHS + 0x08, 1 << 2) // output_en
        .store(GPIOHS + 0x0c, 1 << 2); // output_val
    a.li(A1, MAILBOX);
    a.li(T0, GPIOHS)
        .lw(A2, T0, 0)
        .andi(A2, A2, 4)
        .sd(A2, A1, 40);
    a.store(GPIOHS + 0x0c, 0);
    a.li(T0, GPIOHS)
        .lw(A2, T0, 0)
        .andi(A2, A2, 4)
        .sd(A2, A1, 48);
    a.label("idle").wfi().j("idle");
    let (mut m, _) = board("firmware", a.bytes());
    run(&mut m, 500);
    assert_eq!(peek(&m, MAILBOX + 40, Width::U64), 4, "high on the pad");
    assert_eq!(peek(&m, MAILBOX + 48, Width::U64), 0, "and low again");
}

// ---------------------------------------------------------------------------
// SPI0 into the panel, D/CX on a GPIOHS pin through the FPIOA
// ---------------------------------------------------------------------------

const SPI0: u64 = 0x5200_0000;
const SPI_CTRLR0: u64 = 0x00;
const SPI_SSIENR: u64 = 0x08;
const SPI_SER: u64 = 0x10;
const SPI_BAUDR: u64 = 0x14;
const SPI_SR: u64 = 0x28;
const SPI_DR: u64 = 0x60;
/// `sr`: busy, and transmit FIFO empty.
const SR_BUSY: u64 = 1 << 0;
const SR_TFE: u64 = 1 << 2;
/// The panel's glass and the square painted in it.
const SQUARE: u32 = 16;

/// One byte to the panel, with D/CX as given, waiting for it to leave.
fn lcd_byte(m: &mut Machine, data_not_command: bool, byte: u8) {
    poke(m, GPIOHS + 0x0c, if data_not_command { 1 << 2 } else { 0 });
    poke(m, SPI0 + SPI_DR, u64::from(byte));
    for _ in 0..1000 {
        let sr = peek(m, SPI0 + SPI_SR, Width::U32);
        if sr & SR_TFE != 0 && sr & SR_BUSY == 0 {
            return;
        }
        run(m, 1);
    }
    panic!("SPI0 never drained");
}

fn lcd_command(m: &mut Machine, byte: u8, args: &[u8]) {
    lcd_byte(m, false, byte);
    for a in args {
        lcd_byte(m, true, *a);
    }
}

#[test]
fn spi0_paints_the_panel_with_d_cx_from_a_gpiohs_pin() {
    use rsemu::host::display::panel::capture;
    use rsemu::host::display::{PixelFormat, Scanout, Surface};

    let entry = catalog::machine("k210").unwrap();
    let mut options = catalog::build_options().unwrap();
    options.realize.media.insert("firmware", Vec::new());
    options.realize.media.insert("flash", Vec::new());
    capture::install(&mut options).expect("the interception installs");
    let registry = catalog::registry().unwrap();
    let m = rsemu::machine::build(entry.name, entry.source, &registry, &options).unwrap();
    let picture = capture::take(&options.realize.hosts).expect("the board has a panel");

    // What the SDK's LCD driver does: IO38 to GPIOHS2 as D/CX, IO37 (RESX)
    // to GPIOHS3 held high, SPI0 in 8-bit transmit-only standard frames on
    // chip select 3 (SPI0_SS3, which a Maix board routes to the panel).
    poke(&m, FPIOA + 38 * 4, (FUNC_GPIOHS0 + 2) | (1 << 12));
    poke(&m, FPIOA + 37 * 4, (FUNC_GPIOHS0 + 3) | (1 << 12));
    poke(&m, GPIOHS + 0x08, (1 << 2) | (1 << 3));
    poke(&m, GPIOHS + 0x0c, 1 << 3);
    // ctrlr0: transmit only (tmod 1 at bit 8), 8-bit frames (dfs 7 at bit 16).
    poke(&m, SPI0 + SPI_SSIENR, 0);
    poke(&m, SPI0 + SPI_CTRLR0, (1 << 8) | (7 << 16));
    poke(&m, SPI0 + SPI_BAUDR, 4);
    poke(&m, SPI0 + SPI_SER, 1 << 3);
    poke(&m, SPI0 + SPI_SSIENR, 1);
    let mut m = m;

    lcd_command(&mut m, 0x11, &[]); // SLPOUT
    lcd_command(&mut m, 0x3a, &[0x55]); // COLMOD 5-6-5
    lcd_command(&mut m, 0x36, &[0x00]); // MADCTL
    lcd_command(&mut m, 0x29, &[]); // DISPON
    lcd_command(&mut m, 0x2a, &[0, 0, 0, (SQUARE - 1) as u8]);
    lcd_command(&mut m, 0x2b, &[0, 0, 0, (SQUARE - 1) as u8]);
    lcd_command(&mut m, 0x2c, &[]); // RAMWR
    for _ in 0..SQUARE * SQUARE {
        lcd_byte(&mut m, true, 0x07); // pure green, 07E0h
        lcd_byte(&mut m, true, 0xe0);
    }

    let mut surface = Surface::new(PixelFormat::RGB888, 240, 320);
    picture.capture(&mut surface);
    // 07E0h's green low bit is 1, so `RAMCTRL.EPF = 11` (the reset) gives red
    // and blue a sixth bit of 1: 01h, which widens to 04h (ST7789VW §9.2.1).
    assert_eq!(surface.get(0, 0), Some([4, 0xff, 4]));
    assert_eq!(surface.get(SQUARE - 1, SQUARE - 1), Some([4, 0xff, 4]));
    assert_eq!(surface.get(SQUARE, 0), Some([0, 0, 0]));
    assert_eq!(surface.get(0, SQUARE), Some([0, 0, 0]));
}

// ---------------------------------------------------------------------------
// The DVP: one frame into SRAM
// ---------------------------------------------------------------------------

const DVP: u64 = 0x5043_0000;

#[test]
fn the_dvp_captures_a_frame_into_sram() {
    // `dvp_init`/`dvp_set_image_size`/`dvp_set_display_addr` as the SDK
    // writes them: the sensor clock on, out of reset and power-down, RGB565
    // (format 0), 4-word bursts, 64 pixels a line (two bursts of 32), eight
    // lines, display output only, automatic mode — a frame every period
    // with no DVP_EN handshake. With no sensor on the port the frames are
    // the block's colour bars.
    const FRAME: u64 = 0x8020_0000;
    let (mut m, _) = board("firmware", Vec::new());
    poke(&m, DVP + 0x10, 3 | (1 << 8) | (1 << 16)); // cmos_cfg
    poke(&m, DVP + 0x28, FRAME); // rgb_addr
    let cfg = (1 << 3) | (1 << 4) | (1 << 8) | (2 << 12) | (8 << 20);
    poke(&m, DVP, cfg);
    // Two frame periods of 1/30 s.
    run(&mut m, 70_000);
    assert_ne!(
        peek(&m, DVP + 0x20, Width::U32) & (1 << 8),
        0,
        "a frame finished"
    );
    // Two pixels a word, the first in the high half; the first bar is white
    // and the last (pixels 56-63) black.
    assert_eq!(peek(&m, FRAME, Width::U32), 0xffff_ffff);
    assert_eq!(peek(&m, FRAME + 4 * 31, Width::U32), 0);
    // The second bar, yellow: 5-6-5 FFE0h.
    assert_eq!(peek(&m, FRAME + 4 * 4, Width::U32), 0xffe0_ffe0);
    // And the last line is there too.
    assert_eq!(peek(&m, FRAME + 7 * 128, Width::U32), 0xffff_ffff);
}

/// FIPS 180-4 SHA-256, for building a kflash image here.
fn sha256(message: &[u8]) -> [u8; 32] {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
        0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
        0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
        0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
        0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
        0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];
    let mut h: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
        0x5be0cd19,
    ];
    let mut data = message.to_vec();
    data.push(0x80);
    while data.len() % 64 != 56 {
        data.push(0);
    }
    data.extend_from_slice(&(message.len() as u64 * 8).to_be_bytes());
    for block in data.chunks(64) {
        let mut w = [0u32; 64];
        for t in 0..16 {
            w[t] = u32::from_be_bytes(block[4 * t..4 * t + 4].try_into().unwrap());
        }
        for t in 16..64 {
            let s0 = w[t - 15].rotate_right(7) ^ w[t - 15].rotate_right(18) ^ (w[t - 15] >> 3);
            let s1 = w[t - 2].rotate_right(17) ^ w[t - 2].rotate_right(19) ^ (w[t - 2] >> 10);
            w[t] = w[t - 16]
                .wrapping_add(s0)
                .wrapping_add(w[t - 7])
                .wrapping_add(s1);
        }
        let mut v = h;
        for t in 0..64 {
            let s1 = v[4].rotate_right(6) ^ v[4].rotate_right(11) ^ v[4].rotate_right(25);
            let ch = (v[4] & v[5]) ^ (!v[4] & v[6]);
            let t1 = v[7]
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(K[t])
                .wrapping_add(w[t]);
            let s0 = v[0].rotate_right(2) ^ v[0].rotate_right(13) ^ v[0].rotate_right(22);
            let maj = (v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]);
            let t2 = s0.wrapping_add(maj);
            v = [
                t1.wrapping_add(t2),
                v[0],
                v[1],
                v[2],
                v[3].wrapping_add(t1),
                v[4],
                v[5],
                v[6],
            ];
        }
        for (x, y) in h.iter_mut().zip(v) {
            *x = x.wrapping_add(y);
        }
    }
    let mut out = [0u8; 32];
    for (o, x) in out.chunks_mut(4).zip(h) {
        o.copy_from_slice(&x.to_be_bytes());
    }
    out
}

// ---------------------------------------------------------------------------
// SPI3 and the DMAC: a quad EEPROM read of the boot flash into SRAM
// ---------------------------------------------------------------------------

const SYSCTL: u64 = 0x5044_0000;
const DMAC: u64 = 0x5000_0000;
const SPI3: u64 = 0x5400_0000;

/// The flash's bytes, a pattern no two nearby bytes of which agree.
fn flash_pattern(len: usize) -> Vec<u8> {
    (0..len)
        .map(|i| (i.wrapping_mul(7) ^ (i >> 8) ^ 0x5a) as u8)
        .collect()
}

/// What the SDK's `spi_receive_data_normal_dma` (Apache-2.0) does for
/// MaixPy's flash driver reading `frames` bytes at `addr` in quad I/O
/// (`EBh`): SPI3 in EEPROM mode, quad, 8-bit frames, `NDF` frames to
/// receive, both DMA enables, `dmardlr` 0; DMAC channel 1 draining `dr` into
/// SRAM one 32-bit item a request (`MSIZE` 1), channel 0 feeding the
/// instruction and the address from SRAM; the sysctl routing SSI3's RX
/// request to channel 1 and its TX request to channel 0. Then it waits for
/// channel 1's enable to clear, and leaves `risr` and the channel's
/// `intstatus` in the mailbox.
fn eeprom_dma_program(addr: u32, frames: u32, dst: u64) -> Vec<u8> {
    const CMD: u64 = 0x8030_0000;
    let mut a = Asm::default();
    a.csrr(A0, MHARTID).bne(A0, ZERO, "park");
    // The command words channel 0 sends: the instruction, then the 24-bit
    // address and the mode byte as one 32-bit address phase.
    a.store(CMD, 0xeb).store(CMD + 4, u64::from(addr) << 8);
    // sysctl dma_sel0: channel 0 <- SSI3_TX (7), channel 1 <- SSI3_RX (6).
    a.store(SYSCTL + 0x64, 7 | (6 << 6));
    // SPI3, disabled while it is programmed.
    a.store(SPI3 + 0x08, 0);
    a.store(SPI3 + 0x14, 0x10); // baudr
    // ctrlr0: DFS 8 bits, TMOD 3 (EEPROM read) at 10, SPI_FRF quad at 22.
    a.store(SPI3, 7 | (3 << 10) | (2 << 22));
    // spi_ctrlr0: TRANS_TYPE 1, ADDR_L 8 (32 bits), INST_L 2 (8 bits),
    // WAIT_CYCLES 4.
    a.store(SPI3 + 0xf4, 1 | (8 << 2) | (2 << 8) | (4 << 11));
    a.store(SPI3 + 0x04, u64::from(frames - 1)); // ctrlr1
    a.store(SPI3 + 0x4c, 3); // dmacr
    a.store(SPI3 + 0x54, 0); // dmardlr
    a.store(SPI3 + 0x08, 1);
    // DMAC_EN | INT_EN.
    a.store(DMAC + 0x10, 3);
    // Channel 1: dr -> SRAM, 32-bit items, source fixed, MSIZE 1, a
    // peripheral-to-memory block (TT_FC 2) with the source on hardware
    // handshake interface 1 and the destination on software.
    let ch1 = DMAC + 0x200;
    a.store(ch1, SPI3 + 0x60).store(ch1 + 4, 0);
    a.store(ch1 + 0x08, dst & 0xffff_ffff).store(ch1 + 0x0c, 0);
    a.store(ch1 + 0x10, u64::from(frames - 1));
    a.store(ch1 + 0x18, (1 << 4) | (2 << 8) | (2 << 11));
    a.store(ch1 + 0x20, 0);
    a.store(ch1 + 0x24, 2 | (1 << 4) | (1 << 7) | (1 << 12));
    a.store(ch1 + 0x80, 0xffff_ffff); // intstatus_en
    a.store(DMAC + 0x18, (1 << 1) | (1 << 9));
    // Channel 0: SRAM -> dr, two 32-bit items in a burst of 4 (MSIZE code
    // 1), destination fixed, memory-to-peripheral (TT_FC 1), destination on
    // hardware handshake interface 0.
    let ch0 = DMAC + 0x100;
    a.store(ch0, CMD & 0xffff_ffff).store(ch0 + 4, 0);
    a.store(ch0 + 0x08, SPI3 + 0x60).store(ch0 + 0x0c, 0);
    a.store(ch0 + 0x10, 1);
    a.store(
        ch0 + 0x18,
        (1 << 6) | (2 << 8) | (2 << 11) | (1 << 14) | (1 << 18),
    );
    a.store(ch0 + 0x20, 0);
    a.store(ch0 + 0x24, 1 | (1 << 3));
    a.store(DMAC + 0x18, 1 | (1 << 8));
    // ser: the transfer starts.
    a.store(SPI3 + 0x10, 1);
    // dmac_wait_done: poll chen for channel 1.
    a.li(T0, DMAC + 0x18);
    a.label("wait")
        .lw(T1, T0, 0)
        .andi(T1, T1, 2)
        .bne(T1, ZERO, "wait");
    a.li(A1, MAILBOX);
    a.li(T0, SPI3 + 0x34).lw(T1, T0, 0).sd(T1, A1, 0);
    a.li(T0, ch1 + 0x88).lw(T1, T0, 0).sd(T1, A1, 8);
    a.li(T1, 1).sd(T1, A1, 16);
    a.label("idle").wfi().j("idle");
    a.label("park").wfi().j("park");
    a.bytes()
}

#[test]
fn a_quad_eeprom_read_under_dma_keeps_pace_with_spi3() {
    // The read MaixPy's SPIFFS format makes on its first boot (issue #166):
    // 4096 frames in one block, which overflowed the RX FIFO after its first
    // 32 entries.
    const AT: u32 = 0x1_0000;
    const FRAMES: u32 = 4096;
    const DST: u64 = 0x8020_0000;
    let flash = flash_pattern(0x2_0000);
    let entry = catalog::machine("k210").unwrap();
    let mut options = catalog::build_options().unwrap();
    options
        .realize
        .media
        .insert("firmware", eeprom_dma_program(AT, FRAMES, DST));
    options.realize.media.insert("flash", flash.clone());
    let registry = catalog::registry().unwrap();
    let mut m = rsemu::machine::build(entry.name, entry.source, &registry, &options).unwrap();
    for _ in 0..100 {
        run(&mut m, 1000);
        if peek(&m, MAILBOX + 16, Width::U64) == 1 {
            break;
        }
    }
    assert_eq!(
        peek(&m, MAILBOX + 16, Width::U64),
        1,
        "channel 1 never finished: status {:#x}, risr {:#x}",
        peek(&m, DMAC + 0x230, Width::U64),
        peek(&m, SPI3 + 0x34, Width::U32)
    );
    assert_eq!(
        peek(&m, MAILBOX, Width::U64) & 8,
        0,
        "RXO: the RX FIFO overflowed"
    );
    assert_ne!(peek(&m, MAILBOX + 8, Width::U64) & 2, 0, "DMA_TFR_DONE");
    for i in 0..u64::from(FRAMES) {
        let got = peek(&m, DST + 4 * i, Width::U32);
        assert_eq!(got, u64::from(flash[AT as usize + i as usize]), "item {i}");
    }
}

/// Kboot's first stage (`selfcustody/Kboot`, Apache-2.0,
/// `src/bootloader_lo/main.c`): SPI3 set up for XIP with quad I/O reads
/// (`EBh`, a mode byte, four wait cycles), `peri.spi3_xip_en` set, and the
/// flash then read as memory through SPI3's window — a byte, a halfword, a
/// word and a doubleword, each left in the mailbox.
fn xip_program() -> Vec<u8> {
    let mut a = Asm::default();
    a.csrr(A0, MHARTID).bne(A0, ZERO, "park");
    a.store(SPI3 + 0x08, 0); // ssienr
    a.store(SPI3 + 0x14, 9); // baudr
    a.store(SPI3, 7 | (2 << 22)); // ctrlr0: 8-bit frames, quad
    let xip_ctrl = (1 << 29)
        | (2 << 26)
        | (1 << 23)
        | (1 << 22)
        | (4 << 13)
        | (1 << 12)
        | (2 << 9)
        | (6 << 4)
        | (1 << 2)
        | 2;
    a.store(SPI3 + 0x108, xip_ctrl);
    a.store(SPI3 + 0x100, 0xeb); // xip_incr_inst
    a.store(SPI3 + 0xfc, 0); // xip_mode_bits
    a.store(SPI3 + 0x10c, 1); // xip_ser
    a.store(SPI3 + 0x08, 1);
    a.store(SYSCTL + 0x58, 1 << 15); // peri.spi3_xip_en
    a.li(A1, MAILBOX);
    a.li(T0, SPI3 + 0x1005);
    a.word(i_type(0x03, 4, T1, T0, 0)).sd(T1, A1, 0); // lbu
    a.li(T0, SPI3 + 0x2002);
    a.word(i_type(0x03, 5, T1, T0, 0)).sd(T1, A1, 8); // lhu
    a.li(T0, SPI3 + 0x10);
    a.word(i_type(0x03, 6, T1, T0, 0)).sd(T1, A1, 16); // lwu: below 0x1000 too
    a.li(T0, SPI3 + 0xf_fff8);
    a.word(i_type(0x03, 3, T1, T0, 0)).sd(T1, A1, 24); // ld
    // XIP off: the window's foot is the registers again (`ctrlr0`).
    a.store(SYSCTL + 0x58, 0);
    a.li(T0, SPI3);
    a.word(i_type(0x03, 6, T1, T0, 0)).sd(T1, A1, 32);
    a.li(T1, 1).sd(T1, A1, 40);
    a.label("idle").wfi().j("idle");
    a.label("park").wfi().j("park");
    a.bytes()
}

#[test]
fn spi3_reads_the_flash_as_memory_through_xip() {
    let flash = flash_pattern(0x10_0000);
    let entry = catalog::machine("k210").unwrap();
    let mut options = catalog::build_options().unwrap();
    options.realize.media.insert("firmware", xip_program());
    options.realize.media.insert("flash", flash.clone());
    let registry = catalog::registry().unwrap();
    let mut m = rsemu::machine::build(entry.name, entry.source, &registry, &options).unwrap();
    run(&mut m, 1000);
    assert_eq!(
        peek(&m, MAILBOX + 40, Width::U64),
        1,
        "the program finished"
    );
    // One frame of the access's size, first byte most significant: the
    // order Kboot's configuration-sector word reads expect.
    let be = |at: usize, n: usize| {
        flash[at..at + n]
            .iter()
            .fold(0u64, |acc, b| (acc << 8) | u64::from(*b))
    };
    assert_eq!(peek(&m, MAILBOX, Width::U64), be(0x1005, 1));
    assert_eq!(peek(&m, MAILBOX + 8, Width::U64), be(0x2002, 2));
    assert_eq!(peek(&m, MAILBOX + 16, Width::U64), be(0x10, 4));
    // A doubleword is two words, the lower address in the low half.
    assert_eq!(
        peek(&m, MAILBOX + 24, Width::U64),
        be(0xf_fff8, 4) | (be(0xf_fffc, 4) << 32)
    );
    assert_eq!(
        peek(&m, MAILBOX + 32, Width::U64),
        7 | (2 << 22),
        "ctrlr0, with XIP off"
    );
}

// ---------------------------------------------------------------------------
// Idle-loop skipping: exact, and it happens
// ---------------------------------------------------------------------------

/// The board with `idle-skip` as given, its two harts captured.
fn board_with_harts(
    idle_skip: bool,
    image: Vec<u8>,
) -> (Machine, Vec<std::sync::Arc<rsemu::cpu::riscv::Hart>>) {
    use std::sync::Arc;

    use rsemu::core::Captured;
    use rsemu::cpu::riscv::Hart;

    let harts: Arc<Captured<Hart>> = Arc::new(Captured::new());
    let kept = Arc::clone(&harts);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    bindings.replace("cpu.riscv", move |props| {
        let hart = Arc::new(Hart::from_props(props)?);
        kept.push(&hart);
        Ok(hart)
    });
    let mut options = rsemu::machine::BuildOptions::new()
        .with_classes(catalog::classes())
        .with_bindings(bindings)
        .with_includes(catalog::includes());
    options.realize.media.insert("firmware", image);
    options.realize.media.insert("flash", Vec::new());
    options.resolve.params.push((
        String::from("idle-skip"),
        String::from(if idle_skip { "true" } else { "false" }),
    ));
    let entry = catalog::machine("k210").expect("this build ships the board");
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("k210 does not realize: {e}"));
    let harts = harts.all();
    assert_eq!(harts.len(), 2);
    (machine, harts)
}

/// Hart 1 waits on a flag in SRAM the way MaixPy's second core waits for
/// work — a load and a branch, back to the load — while hart 0 counts a
/// register down and then sets the flag; hart 1 then leaves a mark.
fn flag_wait_program() -> Vec<u8> {
    const COUNT: i32 = 1800;
    let mut a = Asm::default();
    a.csrr(A0, MHARTID).bne(A0, ZERO, "hart1");
    a.li(T0, COUNT as u64);
    a.label("count")
        .word(i_type(0x13, 0, T0, T0, -1))
        .bne(T0, ZERO, "count");
    a.li(T0, 600);
    a.label("count2")
        .word(i_type(0x13, 0, T0, T0, -1))
        .bne(T0, ZERO, "count2");
    a.li(A1, MAILBOX).li(T1, 1).sd(T1, A1, 48);
    a.label("idle").wfi().j("idle");
    a.label("hart1");
    a.li(A1, MAILBOX);
    a.label("spin")
        .word(i_type(0x03, 3, T1, A1, 48)) // ld t1, 48(a1)
        .beq(T1, ZERO, "spin");
    a.li(T1, 1).sd(T1, A1, 56);
    a.label("idle1").wfi().j("idle1");
    a.bytes()
}

#[test]
fn an_idle_loop_is_skipped_and_the_board_is_where_running_it_leaves_it() {
    // `core::idle` on the K210's harts: the same board, the same program,
    // with idle skipping off and on, in step a slice of guest time at a time
    // — slices that fall inside the harts' 300-cycle turns as well as on
    // them — and the whole machine's state hash equal after every one.
    let (mut off, off_harts) = board_with_harts(false, flag_wait_program());
    let (mut on, on_harts) = board_with_harts(true, flag_wait_program());
    let slices = [1_300u64, 170, 2_900, 61];
    for n in 0..60 {
        let ns = slices[n % slices.len()];
        for m in [&mut off, &mut on] {
            m.run_for(GlobalTime::from_nanos(ns)).expect("it runs");
        }
        assert_eq!(
            off.state_hash().unwrap(),
            on.state_hash().unwrap(),
            "slice {n}: the state hash, idle skipping off and on"
        );
    }
    assert_eq!(
        peek(&on, MAILBOX + 48, Width::U64),
        1,
        "hart 0 set the flag"
    );
    assert_eq!(peek(&on, MAILBOX + 56, Width::U64), 1, "hart 1 saw it");
    assert_eq!(off_harts[1].idle_stats().0, 0, "skipping is off");
    assert!(on_harts[1].idle_stats().0 > 0, "hart 1's wait was skipped");
}
