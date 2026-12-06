//! The `samd51j20a` board's ADCs, end to end, with no corpus.
//!
//! * ADC0, its generic clock enabled, converts the scaled I/O supply and
//!   the bandgap against VDDANA, one conversion per RESRDY interrupt, while
//!   the core sleeps.
//! * ADC0 free-running feeds a DMAC channel through its RESRDY request.
//!
//! The programs are assembled by GNU as for `-mcpu=cortex-m4` from the
//! source written out beside the bytes, and linked at 0x400; `image` puts the
//! vector table in front of them, as in `samd51_board.rs`.

#![cfg(feature = "machine-samd51j20a")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

/// The initial stack pointer: the top of SRAM.
const STACK: u32 = 0x2004_0000;
/// Where the programs are linked.
const ENTRY: usize = 0x400;

/// SCALEDIOVCC (a quarter of 3.3 V) against VDDANA (3.3 V), twelve bits.
const SCALED_IO: u64 = 825 * 4096 / 3300;
/// The 1.1 V bandgap against VDDANA.
const BANDGAP: u64 = 1100 * 4096 / 3300;

/// ```text
/// @ GCLK channel 40 (ADC0) on generator 0. ADC0 against INTVCC1 (VDDANA,
/// @ 3.3 V), RESRDY interrupt on; each conversion's result is stored at
/// @ 0x20001000 + 2n by the handler, which alternates the input between
/// @ SCALEDIOVCC and BANDGAP and starts the next, four times. The core sleeps.
///         .syntax unified
///         .thumb
///         .equ GCLK,       0x40001c00
///         .equ ADC0,       0x43001c00
///         .equ NVIC_ISER3, 0xe000e10c     @ IRQs 96-127: ADC0_RESRDY (119) is bit 23
/// reset:
///         ldr     r0, =GCLK
///         movs    r1, #0x40               @ CHEN, GEN 0
///         str     r1, [r0, #0x120]        @ PCHCTRL40
///         ldr     r0, =ADC0
///         movs    r1, #3
///         strb    r1, [r0, #0x08]         @ REFCTRL: INTVCC1
///         movs    r1, #0x1a
///         strh    r1, [r0, #0x04]         @ INPUTCTRL: SCALEDIOVCC
///         movs    r1, #1
///         strb    r1, [r0, #0x2d]         @ INTENSET: RESRDY
///         movs    r1, #2
///         strh    r1, [r0, #0x00]         @ CTRLA: ENABLE, DIV2
///         ldr     r1, =NVIC_ISER3
///         mov     r2, #0x800000
///         str     r2, [r1]
///         movs    r1, #2
///         strb    r1, [r0, #0x14]         @ SWTRIG: START
/// idle:   wfi
///         b       idle
///         .ltorg
///
/// isr_adc:
///         ldr     r0, =ADC0
///         ldrh    r1, [r0, #0x40]         @ RESULT (clears RESRDY)
///         ldr     r2, =0x20001000
///         ldr     r3, [r2, #0x10]         @ the count
///         lsls    r12, r3, #1
///         strh    r1, [r2, r12]
///         adds    r3, r3, #1
///         str     r3, [r2, #0x10]
///         cmp     r3, #4
///         beq     1f
///         ldrh    r1, [r0, #0x04]
///         eor     r1, r1, #1              @ 0x1a <-> 0x1b
///         strh    r1, [r0, #0x04]
///         movs    r1, #2
///         strb    r1, [r0, #0x14]         @ SWTRIG: START
/// 1:      bx      lr
///         .ltorg
/// ```
const ADCIRQ: [u8; 104] = [
    0x0a, 0x48, 0x40, 0x21, 0xc0, 0xf8, 0x20, 0x11, 0x09, 0x48, 0x03, 0x21, 0x01, 0x72, 0x1a, 0x21,
    0x81, 0x80, 0x01, 0x21, 0x80, 0xf8, 0x2d, 0x10, 0x02, 0x21, 0x01, 0x80, 0x05, 0x49, 0x4f, 0xf4,
    0x00, 0x02, 0x0a, 0x60, 0x02, 0x21, 0x01, 0x75, 0x30, 0xbf, 0xfd, 0xe7, 0x00, 0x1c, 0x00, 0x40,
    0x00, 0x1c, 0x00, 0x43, 0x0c, 0xe1, 0x00, 0xe0, 0x09, 0x48, 0xb0, 0xf8, 0x40, 0x10, 0x09, 0x4a,
    0x13, 0x69, 0x5f, 0xea, 0x43, 0x0c, 0x22, 0xf8, 0x0c, 0x10, 0x01, 0x33, 0x13, 0x61, 0x04, 0x2b,
    0x05, 0xd0, 0x81, 0x88, 0x81, 0xf0, 0x01, 0x01, 0x81, 0x80, 0x02, 0x21, 0x01, 0x75, 0x70, 0x47,
    0x00, 0x1c, 0x00, 0x43, 0x00, 0x10, 0x00, 0x20,
];
const ADCIRQ_ADC: u32 = 0x438;

/// ```text
/// @ ADC0 free-running on SCALEDIOVCC against INTVCC1, its RESRDY request
/// @ (DMAC trigger 68) feeding DMAC channel 0: eight halfword beats of RESULT
/// @ to 0x20001000, a burst per request. TCMPL polled, then ADC0 disabled and
/// @ 0x600d written at 0x20001100.
///         .syntax unified
///         .thumb
///         .equ ADC0, 0x43001c00
///         .equ DMAC, 0x4100a000
/// reset:
///         ldr     r0, =0x20000000         @ the descriptor section
///         ldr     r1, =0x20000100         @ the write-back section
///         ldr     r2, =0x00080909         @ BTCNT 8 | DSTINC, halfwords, BLOCKACT INT, VALID
///         str     r2, [r0, #0]
///         ldr     r2, =ADC0 + 0x40
///         str     r2, [r0, #4]            @ SRCADDR: RESULT, fixed
///         ldr     r2, =0x20001010
///         str     r2, [r0, #8]            @ DSTADDR: the end of the destination
///         movs    r2, #0
///         str     r2, [r0, #12]           @ DESCADDR: the last block
///         ldr     r3, =DMAC
///         str     r0, [r3, #0x34]         @ BASEADDR
///         str     r1, [r3, #0x38]         @ WRBADDR
///         movs    r2, #2
///         strh    r2, [r3, #0x00]         @ CTRL: DMAENABLE
///         ldr     r2, =0x00204402         @ ENABLE, TRIGSRC 68 (ADC0 RESRDY), TRIGACT BURST
///         str     r2, [r3, #0x40]         @ CHCTRLA0
///         ldr     r0, =ADC0
///         movs    r1, #3
///         strb    r1, [r0, #0x08]         @ REFCTRL: INTVCC1
///         movs    r1, #0x1a
///         strh    r1, [r0, #0x04]         @ INPUTCTRL: SCALEDIOVCC
///         movs    r1, #2
///         strh    r1, [r0, #0x06]         @ CTRLB: FREERUN
///         strh    r1, [r0, #0x00]         @ CTRLA: ENABLE
///         strb    r1, [r0, #0x14]         @ SWTRIG: START
/// 1:      ldrb    r2, [r3, #0x4e]         @ CHINTFLAG0
///         tst     r2, #2
///         beq     1b                      @ until TCMPL
///         movs    r1, #0
///         strh    r1, [r0, #0x00]         @ CTRLA: disabled
///         ldr     r4, =0x20001100
///         movw    r5, #0x600d
///         str     r5, [r4]
/// done:   b       done
///         .ltorg
/// ```
const ADCDMA: [u8; 112] = [
    0x4f, 0xf0, 0x00, 0x50, 0x12, 0x49, 0x13, 0x4a, 0x02, 0x60, 0x13, 0x4a, 0x42, 0x60, 0x13, 0x4a,
    0x82, 0x60, 0x00, 0x22, 0xc2, 0x60, 0x12, 0x4b, 0x58, 0x63, 0x99, 0x63, 0x02, 0x22, 0x1a, 0x80,
    0x10, 0x4a, 0x1a, 0x64, 0x10, 0x48, 0x03, 0x21, 0x01, 0x72, 0x1a, 0x21, 0x81, 0x80, 0x02, 0x21,
    0xc1, 0x80, 0x01, 0x80, 0x01, 0x75, 0x93, 0xf8, 0x4e, 0x20, 0x12, 0xf0, 0x02, 0x0f, 0xfa, 0xd0,
    0x00, 0x21, 0x01, 0x80, 0x09, 0x4c, 0x46, 0xf2, 0x0d, 0x05, 0x25, 0x60, 0xfe, 0xe7, 0x00, 0x00,
    0x00, 0x01, 0x00, 0x20, 0x09, 0x09, 0x08, 0x00, 0x40, 0x1c, 0x00, 0x43, 0x10, 0x10, 0x00, 0x20,
    0x00, 0xa0, 0x00, 0x41, 0x02, 0x44, 0x20, 0x00, 0x00, 0x1c, 0x00, 0x43, 0x00, 0x11, 0x00, 0x20,
];

/// A flash image: the vector table — the stack, the reset vector at
/// `ENTRY`, and each `(irq, handler)` — then `program` at `ENTRY`.
fn image(program: &[u8], handlers: &[(usize, u32)]) -> Vec<u8> {
    let mut image = vec![0u8; ENTRY + program.len()];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY as u32 | 1).to_le_bytes());
    for &(irq, handler) in handlers {
        let at = 4 * (16 + irq);
        image[at..at + 4].copy_from_slice(&(handler | 1).to_le_bytes());
    }
    image[ENTRY..].copy_from_slice(program);
    image
}

/// The core's execution engine: the board's default, the interpreter,
/// unless `RSEMU_V7M_ENGINE` names another.
fn engine_from_env(options: &mut rsemu::machine::BuildOptions) {
    if let Ok(engine) = std::env::var("RSEMU_V7M_ENGINE") {
        options
            .resolve
            .params
            .push((String::from("engine"), engine));
    }
}

fn boot(firmware: Vec<u8>) -> Machine {
    let entry = catalog::machine("samd51j20a").expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    engine_from_env(&mut options);
    options.realize.media.insert("firmware", firmware);
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("samd51j20a does not realize: {e}"))
}

fn run_us(m: &mut Machine, us: u64) {
    m.run_for(GlobalTime::from_nanos(us * 1000))
        .expect("it runs");
}

fn peek(m: &Machine, addr: u64, width: Width) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, width, MemAttrs::DEBUG)
        .expect("something answers")
}

#[test]
fn adc0_converts_on_its_resrdy_interrupt() {
    let mut m = boot(image(&ADCIRQ, &[(119, ADCIRQ_ADC)]));
    run_us(&mut m, 3000);
    assert_eq!(peek(&m, 0x2000_1010, Width::U32), 4, "four conversions");
    let results: Vec<u64> = (0..4)
        .map(|n| peek(&m, 0x2000_1000 + 2 * n, Width::U16))
        .collect();
    assert_eq!(results, [SCALED_IO, BANDGAP, SCALED_IO, BANDGAP]);
}

#[test]
fn a_free_running_adc0_feeds_the_dmac() {
    let mut m = boot(image(&ADCDMA, &[]));
    run_us(&mut m, 3000);
    assert_eq!(
        peek(&m, 0x2000_1100, Width::U32),
        0x600d,
        "the block completed"
    );
    for n in 0..8 {
        assert_eq!(peek(&m, 0x2000_1000 + 2 * n, Width::U16), SCALED_IO);
    }
    assert_eq!(peek(&m, 0x4300_1c2f, Width::U8) & 1, 0, "disabled, idle");
}
