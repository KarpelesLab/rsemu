//! The `stm32l496` board's touch sensing controller, driven by firmware.
//!
//! Issue #197: a firmware that senses a keypad with the TSC (RM0351 §26)
//! enables `RCC_AHB1ENR.TSCEN`, sets up its sampling capacitors, channels and
//! groups, unmasks `EOAIE` and `TSC_IRQn` (position 77) and waits for the
//! interrupt — it never polls `TSC_ISR`. The image below does exactly that,
//! with the issue's keypad wiring — rows on `G1_IO1..IO3` and `G4_IO1`,
//! columns on `G2_IO1..IO3` — and acquires one channel per group: `G1_IO1`,
//! `G2_IO1` and `G4_IO1`. Its handler copies the counters out, clears `EOAF`
//! through `TSC_ICR` and starts the next acquisition. The test then touches
//! electrodes through the host port and watches the counts the handler saw.
//!
//! Addresses and bit positions are RM0351 Rev 11's: Table 2 (TSC at
//! 0x4002_4000), Table 61 (position 77, vector 0x174), §6.4.16 (`TSCEN`, bit
//! 16 of `RCC_AHB1ENR` at RCC + 0x48), §26.6 (the register map).

#![cfg(feature = "machine-stm32l496")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::stm32::tsc::{DEFAULT_BASELINE, DEFAULT_TOUCH_DELTA, channel, touch};
use rsemu::machine::{BuildOptions, Machine, catalog};

const BOARD: &str = "stm32l496";

const TSC: u32 = 0x4002_4000;
const RCC_AHB1ENR: u32 = 0x4002_1048;
/// `NVIC_ISER2`: positions 64–95.
const NVIC_ISER2: u32 = 0xe000_e108;
/// Where the handler leaves what it saw: the interrupt count, then
/// `IOG1CR`, `IOG2CR`, `IOG4CR` and `IOGCSR`.
const RESULTS: u32 = 0x2000_0100;
const STACK: u32 = 0x2000_8000;
const ENTRY: u32 = 0x200;
const HANDLER: u32 = 0x300;

/// `CR`: `CTPH = CTPL = 1`, `PGPSC = /4`, `MCV = 16383`, `TSCE`, `START`.
const CR_START: u32 = (1 << 28) | (1 << 24) | (2 << 12) | (6 << 5) | 0b11;

/// The keypad the issue describes: rows `G1_IO1..IO3`, `G4_IO1`; columns
/// `G2_IO1..IO3`.
const KEYS: &str = "1=G1_IO1+G2_IO1, 2=G1_IO1+G2_IO2, 3=G1_IO1+G2_IO3, \
                    4=G1_IO2+G2_IO1, 5=G1_IO2+G2_IO2, 6=G1_IO2+G2_IO3, \
                    7=G1_IO3+G2_IO1, 8=G1_IO3+G2_IO2, 9=G1_IO3+G2_IO3, \
                    *=G4_IO1+G2_IO1, 0=G4_IO1+G2_IO2, #=G4_IO1+G2_IO3";

// ---------------------------------------------------------------------------
// A very small Thumb-2 assembler (DDI 0403)
// ---------------------------------------------------------------------------

/// `MOVW Rd, #imm16` — T3, A7.7.76.
fn movw(d: u16, imm16: u16) -> [u16; 2] {
    let i = (imm16 >> 11) & 1;
    let imm4 = (imm16 >> 12) & 0xf;
    let imm3 = (imm16 >> 8) & 7;
    let imm8 = imm16 & 0xff;
    [0xf240 | (i << 10) | imm4, (imm3 << 12) | (d << 8) | imm8]
}

/// `MOVT Rd, #imm16` — T1, A7.7.79.
fn movt(d: u16, imm16: u16) -> [u16; 2] {
    let [a, b] = movw(d, imm16);
    [a | 0x0080, b]
}

fn mov32(code: &mut Vec<u16>, d: u16, value: u32) {
    code.extend(movw(d, value as u16));
    code.extend(movt(d, (value >> 16) as u16));
}

/// `STR Rt, [Rn, #imm5*4]` — T1, A7.7.158.
fn str_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6000 | ((off / 4) << 6) | (n << 3) | t
}

/// `LDR Rt, [Rn, #imm5*4]` — T1, A7.7.42.
fn ldr_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6800 | ((off / 4) << 6) | (n << 3) | t
}

fn image() -> Vec<u8> {
    let tsc_io = |g: usize, io: usize| 1u32 << channel(g, io);
    // Sampling capacitors on G1_IO4, G2_IO4 and G4_IO2; one channel a group.
    let ioscr = tsc_io(1, 4) | tsc_io(2, 4) | tsc_io(4, 2);
    let ioccr = tsc_io(1, 1) | tsc_io(2, 1) | tsc_io(4, 1);

    let mut main: Vec<u16> = Vec::new();
    mov32(&mut main, 0, RCC_AHB1ENR);
    mov32(&mut main, 1, 0x0001_0100); // FLASHEN (its reset value) | TSCEN
    main.push(str_imm(1, 0, 0));
    mov32(&mut main, 0, TSC);
    mov32(&mut main, 1, ioscr);
    main.push(str_imm(1, 0, 0x20));
    mov32(&mut main, 1, ioccr);
    main.push(str_imm(1, 0, 0x28));
    mov32(&mut main, 1, 0b1011); // G1E, G2E, G4E
    main.push(str_imm(1, 0, 0x30));
    main.push(0x2101); // movs r1, #1: EOAIE
    main.push(str_imm(1, 0, 0x04));
    mov32(&mut main, 2, NVIC_ISER2);
    mov32(&mut main, 1, 1 << (77 - 64));
    main.push(str_imm(1, 2, 0));
    mov32(&mut main, 1, CR_START);
    main.push(str_imm(1, 0, 0));
    main.push(0xe7fe); // b .

    let mut isr: Vec<u16> = Vec::new();
    mov32(&mut isr, 0, TSC);
    mov32(&mut isr, 3, RESULTS);
    for (from, to) in [(0x34, 4), (0x38, 8), (0x40, 12), (0x30, 16)] {
        isr.push(ldr_imm(1, 0, from));
        isr.push(str_imm(1, 3, to));
    }
    isr.push(ldr_imm(1, 3, 0));
    isr.push(0x3101); // adds r1, #1
    isr.push(str_imm(1, 3, 0));
    isr.push(0x2101); // movs r1, #1: EOAIC
    isr.push(str_imm(1, 0, 0x08));
    isr.push(ldr_imm(1, 0, 0)); // CR
    isr.push(0x2202); // movs r2, #2: START
    isr.push(0x4311); // orrs r1, r2
    isr.push(str_imm(1, 0, 0));
    isr.push(0x4770); // bx lr

    let mut out = vec![0u8; 0x400];
    out[0..4].copy_from_slice(&STACK.to_le_bytes());
    out[4..8].copy_from_slice(&(ENTRY | 1).to_le_bytes());
    // Position 77: exception 93, at 0x174 ("0x0000 0174", Table 61).
    out[0x174..0x178].copy_from_slice(&(HANDLER | 1).to_le_bytes());
    for (base, code) in [(ENTRY, &main), (HANDLER, &isr)] {
        for (i, half) in code.iter().enumerate() {
            let at = base as usize + 2 * i;
            out[at..at + 2].copy_from_slice(&half.to_le_bytes());
        }
    }
    out
}

fn boot(keys: &str) -> (Machine, BuildOptions) {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options
        .resolve
        .params
        .push((String::from("tsc-keys"), String::from(keys)));
    options.realize.media.insert("firmware", image());
    let registry = catalog::registry().expect("a registry");
    let m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    (m, options)
}

fn rd(m: &Machine, addr: u32) -> u32 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}")) as u32
}

fn run_ms(m: &mut Machine, ms: u64) {
    m.run_for(GlobalTime::from_nanos(ms * 1_000_000))
        .expect("it runs");
}

/// What the handler last saw: interrupts taken, then G1, G2, G4, IOGCSR.
fn seen(m: &Machine) -> (u32, [u32; 3], u32) {
    (
        rd(m, RESULTS),
        [rd(m, RESULTS + 4), rd(m, RESULTS + 8), rd(m, RESULTS + 12)],
        rd(m, RESULTS + 16),
    )
}

/// Run until the handler has run twice more, so what it last saw is an
/// acquisition started after whatever the test changed.
fn settle(m: &mut Machine) -> [u32; 3] {
    let before = seen(m).0;
    for _ in 0..100 {
        run_ms(m, 5);
        if seen(m).0 >= before + 2 {
            return seen(m).1;
        }
    }
    panic!("the TSC interrupt stopped arriving");
}

const IDLE: u32 = DEFAULT_BASELINE;
const TOUCHED: u32 = DEFAULT_BASELINE - DEFAULT_TOUCH_DELTA;

#[test]
fn a_firmware_takes_irq_77_and_reads_a_key_press_as_two_low_counts() {
    let (mut m, options) = boot(KEYS);
    run_ms(&mut m, 20);
    let (taken, counts, iogcsr) = seen(&m);
    assert!(taken >= 2, "TSC_IRQn taken {taken} times");
    assert_eq!(counts, [IDLE; 3], "an idle panel reads a flat baseline");
    assert_eq!(iogcsr, 0x000b_000b, "G1S, G2S and G4S with their enables");
    // ~18 HCLK per transfer at the reset 4 MHz: 4.5 ms an acquisition.
    assert!(taken <= 5, "{taken} acquisitions in 20 ms is too fast");

    let electrodes = touch::open(&options.realize.hosts, "tsc").expect("the TSC's port");
    assert_eq!(electrodes.key_names().len(), 12, "the board's keys");

    // Key 1: row G1_IO1 and column G2_IO1, both read low; G4 does not.
    assert!(electrodes.press("1", true));
    assert_eq!(settle(&mut m), [TOUCHED, TOUCHED, IDLE]);
    assert!(electrodes.press("1", false));
    assert_eq!(settle(&mut m), [IDLE; 3]);

    // `*`: row G4_IO1 and column G2_IO1.
    assert!(electrodes.press("*", true));
    assert_eq!(settle(&mut m), [IDLE, TOUCHED, TOUCHED]);
    electrodes.press("*", false);

    // A finger on a channel this acquisition does not select changes
    // nothing; selecting it does.
    electrodes.set_touched(channel(1, 2), true);
    assert_eq!(settle(&mut m), [IDLE; 3]);
    let mem = m.space("mem").expect("the memory space");
    let ioccr = (1u64 << channel(1, 2)) | (1 << channel(2, 1)) | (1 << channel(4, 1));
    mem.write(u64::from(TSC + 0x28), Width::U32, ioccr, MemAttrs::DEFAULT)
        .expect("TSC_IOCCR");
    assert_eq!(settle(&mut m), [TOUCHED, IDLE, IDLE]);
}

#[test]
fn the_block_is_gated_and_placed_on_the_l476_and_l4s5_too() {
    for board in ["stm32l476", "stm32l496", "stm32l4s5"] {
        let Some(entry) = catalog::machine(board) else {
            continue;
        };
        let mut options = catalog::build_options().expect("the catalog agrees with itself");
        options
            .realize
            .media
            .insert("firmware", vec![0, 0, 0, 0x20, 9, 0, 0, 8, 0xfe, 0xe7]);
        let registry = catalog::registry().expect("a registry");
        let m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
            .unwrap_or_else(|e| panic!("{board} does not realize: {e}"));
        let mem = m.space("mem").expect("the memory space");
        let ioh = u64::from(TSC + 0x10);
        // TSCEN clear out of reset: the block answers zero (RCC gate).
        assert_eq!(
            mem.read(ioh, Width::U32, MemAttrs::DEFAULT).unwrap(),
            0,
            "{board}"
        );
        mem.write(
            u64::from(RCC_AHB1ENR),
            Width::U32,
            0x0001_0100,
            MemAttrs::DEFAULT,
        )
        .unwrap();
        assert_eq!(
            mem.read(ioh, Width::U32, MemAttrs::DEFAULT).unwrap(),
            0xffff_ffff,
            "{board}: TSC_IOHCR's reset value"
        );
    }
}
