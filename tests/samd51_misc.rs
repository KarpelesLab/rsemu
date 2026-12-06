//! The `samd51j20a` board's CCL, PDEC, PCC and I2S, end to end.
//!
//! * The CCL inverts a pin onto another, through the PORT's function N.
//! * The PDEC decodes a quadrature pattern the program drives onto its pins'
//!   pulls, and reports the change of direction.
//! * The PCC packs bytes a host feeds its link, and a DMAC channel takes the
//!   words on its request.
//! * The I2S sends two slots to its host link and receives two from it.
//!
//! The programs are assembled by GNU as for `-mcpu=cortex-m4` from the
//! source written out beside the bytes, and linked at 0x400; `image` puts the
//! vector table in front of them.

#![cfg(feature = "machine-samd51j20a")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::machine::{BuildOptions, Machine, catalog};

/// The initial stack pointer: the top of SRAM.
const STACK: u32 = 0x2004_0000;
/// Where the programs are linked.
const ENTRY: usize = 0x400;

/// ```text
/// @ CCL LUT0 as an inverter: IN0 from PA04 (function N), OUT0 onto PA07
/// @ (function N). PA04's level is its pull, set by OUT; PA07's input buffer
/// @ reads what the LUT drives. PA07's IN bit is stored with PA04 low, then
/// @ with it high, at 0x20001000 and 0x20001004; 0x600d at 0x20001100.
///         .syntax unified
///         .thumb
///         .equ PORT, 0x41008000
///         .equ CCL,  0x42003800
/// reset:
///         ldr     r0, =PORT
///         movs    r1, #0xdd               @ function N on PA04 and PA05
///         strb    r1, [r0, #0x32]         @ PMUX2
///         movs    r1, #0xd0               @ function N on PA07 (odd)
///         strb    r1, [r0, #0x33]         @ PMUX3
///         movs    r1, #0x05               @ PMUXEN | PULLEN
///         strb    r1, [r0, #0x44]         @ PINCFG4
///         movs    r1, #0x03               @ PMUXEN | INEN
///         strb    r1, [r0, #0x47]         @ PINCFG7
///         ldr     r2, =CCL
///         ldr     r1, =0x01000402         @ TRUTH 0b01, INSEL0 IO, ENABLE
///         str     r1, [r2, #0x08]         @ LUTCTRL0
///         movs    r1, #0x02
///         strb    r1, [r2, #0x00]         @ CTRL: ENABLE
///         ldr     r3, =0x20001000
///         ldr     r1, [r0, #0x20]         @ IN
///         lsrs    r1, r1, #7
///         ands    r1, r1, #1
///         str     r1, [r3, #0]            @ PA04 low: PA07 high
///         movs    r1, #0x10
///         str     r1, [r0, #0x18]         @ OUTSET PA04: the pull-up
///         ldr     r1, [r0, #0x20]
///         lsrs    r1, r1, #7
///         ands    r1, r1, #1
///         str     r1, [r3, #4]            @ PA04 high: PA07 low
///         ldr     r4, =0x20001100
///         movw    r5, #0x600d
///         str     r5, [r4]
/// done:   b       done
///         .ltorg
/// ```
const CCL: [u8; 92] = [
    0x11, 0x48, 0xdd, 0x21, 0x80, 0xf8, 0x32, 0x10, 0xd0, 0x21, 0x80, 0xf8, 0x33, 0x10, 0x05, 0x21,
    0x80, 0xf8, 0x44, 0x10, 0x03, 0x21, 0x80, 0xf8, 0x47, 0x10, 0x0c, 0x4a, 0x0c, 0x49, 0x91, 0x60,
    0x02, 0x21, 0x11, 0x70, 0x0b, 0x4b, 0x01, 0x6a, 0xc9, 0x09, 0x11, 0xf0, 0x01, 0x01, 0x19, 0x60,
    0x10, 0x21, 0x81, 0x61, 0x01, 0x6a, 0xc9, 0x09, 0x11, 0xf0, 0x01, 0x01, 0x59, 0x60, 0x06, 0x4c,
    0x46, 0xf2, 0x0d, 0x05, 0x25, 0x60, 0xfe, 0xe7, 0x00, 0x80, 0x00, 0x41, 0x00, 0x38, 0x00, 0x42,
    0x02, 0x04, 0x00, 0x01, 0x00, 0x10, 0x00, 0x20, 0x00, 0x11, 0x00, 0x20,
];
/// ```text
/// @ PDEC in QDEC X4 on its pins: phase A on PA24, phase B on PA25, the index
/// @ on PB22 held high, all on function G with their pulls driven by OUT.
/// @ Three cycles of the Gray sequence forward, then one step back twice:
/// @ COUNT and STATUS stored at 0x20001000 and 0x20001004; 0x600d at
/// @ 0x20001100.
///         .syntax unified
///         .thumb
///         .equ PORT, 0x41008000
///         .equ PDEC, 0x42001c00
///         .equ A, 1 << 24
///         .equ B, 1 << 25
/// reset:
///         ldr     r0, =PORT
///         movs    r1, #0x66
///         strb    r1, [r0, #0x3c]         @ PMUX12: function G on PA24, PA25
///         movs    r1, #0x05               @ PMUXEN | PULLEN
///         strb    r1, [r0, #0x58]         @ PINCFG24
///         strb    r1, [r0, #0x59]         @ PINCFG25
///         movs    r1, #0x06
///         strb    r1, [r0, #0xbb]         @ group B PMUX11: function G on PB22
///         movs    r1, #0x05
///         strb    r1, [r0, #0xd6]         @ group B PINCFG22
///         ldr     r1, =1 << 22
///         str     r1, [r0, #0x98]         @ group B OUTSET: the index high
///         ldr     r2, =PDEC
///         ldr     r1, =0x00070002         @ PINEN0-2, QDEC X4, ENABLE
///         str     r1, [r2, #0x00]         @ CTRLA
///         movs    r1, #0x80               @ CMD START
///         strb    r1, [r2, #0x05]         @ CTRLBSET
///         ldr     r4, =A
///         ldr     r5, =B
///         movs    r6, #3
/// 1:      str     r4, [r0, #0x18]         @ A up
///         str     r5, [r0, #0x18]         @ B up
///         str     r4, [r0, #0x14]         @ A down
///         str     r5, [r0, #0x14]         @ B down
///         subs    r6, r6, #1
///         bne     1b
///         str     r5, [r0, #0x18]         @ B up first: one step back
///         str     r4, [r0, #0x18]         @ A up: another
///         ldr     r3, =0x20001000
///         ldr     r1, [r2, #0x1c]         @ COUNT
///         str     r1, [r3, #0]
///         ldrh    r1, [r2, #0x0c]         @ STATUS
///         str     r1, [r3, #4]
///         ldr     r4, =0x20001100
///         movw    r5, #0x600d
///         str     r5, [r4]
/// done:   b       done
///         .ltorg
/// ```
const PDEC: [u8; 116] = [
    0x17, 0x48, 0x66, 0x21, 0x80, 0xf8, 0x3c, 0x10, 0x05, 0x21, 0x80, 0xf8, 0x58, 0x10, 0x80, 0xf8,
    0x59, 0x10, 0x06, 0x21, 0x80, 0xf8, 0xbb, 0x10, 0x05, 0x21, 0x80, 0xf8, 0xd6, 0x10, 0x4f, 0xf4,
    0x80, 0x01, 0xc0, 0xf8, 0x98, 0x10, 0x0f, 0x4a, 0x0f, 0x49, 0x11, 0x60, 0x80, 0x21, 0x51, 0x71,
    0x4f, 0xf0, 0x80, 0x74, 0x4f, 0xf0, 0x00, 0x75, 0x03, 0x26, 0x84, 0x61, 0x85, 0x61, 0x44, 0x61,
    0x45, 0x61, 0x01, 0x3e, 0xf9, 0xd1, 0x85, 0x61, 0x84, 0x61, 0x08, 0x4b, 0xd1, 0x69, 0x19, 0x60,
    0x91, 0x89, 0x59, 0x60, 0x06, 0x4c, 0x46, 0xf2, 0x0d, 0x05, 0x25, 0x60, 0xfe, 0xe7, 0x00, 0x00,
    0x00, 0x80, 0x00, 0x41, 0x00, 0x1c, 0x00, 0x42, 0x02, 0x00, 0x07, 0x00, 0x00, 0x10, 0x00, 0x20,
    0x00, 0x11, 0x00, 0x20,
];
/// ```text
/// @ PCC capturing four bytes a word (DSIZE 4, 8-bit), and DMAC channel 0 on
/// @ PCC_DMAC_ID_RX (80) moving two words from RHR to 0x20001000; TCMPL
/// @ polled, then 0x600d at 0x20001100. The host feeds the bytes.
///         .syntax unified
///         .thumb
///         .equ DMAC, 0x4100a000
///         .equ PCC,  0x43002c00
/// reset:
///         ldr     r0, =0x20000000         @ the descriptor section
///         ldr     r1, =0x20000100         @ the write-back section
///         ldr     r2, =0x00020a09         @ BTCNT 2 | DSTINC, words, BLOCKACT INT, VALID
///         str     r2, [r0, #0]
///         ldr     r2, =PCC + 0x14
///         str     r2, [r0, #4]            @ SRCADDR: RHR
///         ldr     r2, =0x20001008
///         str     r2, [r0, #8]            @ DSTADDR: the end of the buffer
///         movs    r2, #0
///         str     r2, [r0, #12]
///         ldr     r3, =DMAC
///         str     r0, [r3, #0x34]         @ BASEADDR
///         str     r1, [r3, #0x38]         @ WRBADDR
///         movs    r2, #2
///         strh    r2, [r3, #0x00]         @ CTRL: DMAENABLE
///         ldr     r2, =0x00205002         @ TRIGACT burst, TRIGSRC 80, ENABLE
///         str     r2, [r3, #0x40]         @ CHCTRLA0
///         ldr     r4, =PCC
///         movs    r2, #0x20               @ DSIZE 4
///         str     r2, [r4, #0x00]         @ MR
///         movs    r2, #0x21               @ and PCEN
///         str     r2, [r4, #0x00]
/// 1:      ldrb    r2, [r3, #0x4e]         @ CHINTFLAG0
///         tst     r2, #2
///         beq     1b                      @ until TCMPL
///         ldr     r4, =0x20001100
///         movw    r5, #0x600d
///         str     r5, [r4]
/// done:   b       done
///         .ltorg
/// ```
const PCC: [u8; 100] = [
    0x4f, 0xf0, 0x00, 0x50, 0x0f, 0x49, 0x10, 0x4a, 0x02, 0x60, 0x10, 0x4a, 0x42, 0x60, 0x10, 0x4a,
    0x82, 0x60, 0x00, 0x22, 0xc2, 0x60, 0x0f, 0x4b, 0x58, 0x63, 0x99, 0x63, 0x02, 0x22, 0x1a, 0x80,
    0x0d, 0x4a, 0x1a, 0x64, 0x0d, 0x4c, 0x20, 0x22, 0x22, 0x60, 0x21, 0x22, 0x22, 0x60, 0x93, 0xf8,
    0x4e, 0x20, 0x12, 0xf0, 0x02, 0x0f, 0xfa, 0xd0, 0x09, 0x4c, 0x46, 0xf2, 0x0d, 0x05, 0x25, 0x60,
    0xfe, 0xe7, 0x00, 0x00, 0x00, 0x01, 0x00, 0x20, 0x09, 0x0a, 0x02, 0x00, 0x14, 0x2c, 0x00, 0x43,
    0x08, 0x10, 0x00, 0x20, 0x00, 0xa0, 0x00, 0x41, 0x02, 0x50, 0x20, 0x00, 0x00, 0x2c, 0x00, 0x43,
    0x00, 0x11, 0x00, 0x20,
];
/// ```text
/// @ I2S: two 16-bit slots on clock unit 0, both serializers, slow enough for
/// @ a polling loop to keep up. 0x1234 and
/// @ 0x5678 are written to TXDATA as TXRDY0 asks for them; the first two
/// @ words received are stored at 0x20001000 and 0x20001004; 0x600d at
/// @ 0x20001100. The host link supplies and collects the slots.
///         .syntax unified
///         .thumb
///         .equ I2S, 0x43002800
/// reset:
///         ldr     r0, =I2S
///         ldr     r1, =0x003f0005         @ MCKDIV 63, NBSLOTS 1, SLOTSIZE 16:
///                                         @ 1024 GCLK clocks a slot
///         str     r1, [r0, #0x04]         @ CLKCTRL0
///         mov     r1, #0x400              @ DATASIZE 16
///         str     r1, [r0, #0x20]         @ TXCTRL
///         str     r1, [r0, #0x24]         @ RXCTRL
///         movs    r1, #0x36               @ RXEN | TXEN | CKEN0 | ENABLE
///         strb    r1, [r0, #0x00]         @ CTRLA
///         movw    r2, #0x1234
///         bl      send
///         movw    r2, #0x5678
///         bl      send
///         ldr     r3, =0x20001000
///         bl      receive
///         str     r1, [r3, #0]
///         bl      receive
///         str     r1, [r3, #4]
///         ldr     r4, =0x20001100
///         movw    r5, #0x600d
///         str     r5, [r4]
/// done:   b       done
/// send:
/// 1:      ldrh    r1, [r0, #0x14]         @ INTFLAG
///         tst     r1, #0x100              @ TXRDY0
///         beq     1b
///         str     r2, [r0, #0x30]         @ TXDATA
///         bx      lr
/// receive:
/// 1:      ldrh    r1, [r0, #0x14]
///         tst     r1, #0x01               @ RXRDY0
///         beq     1b
///         ldr     r1, [r0, #0x34]         @ RXDATA
///         bx      lr
///         .ltorg
/// ```
const I2S: [u8; 100] = [
    0x14, 0x48, 0x15, 0x49, 0x41, 0x60, 0x4f, 0xf4, 0x80, 0x61, 0x01, 0x62, 0x41, 0x62, 0x36, 0x21,
    0x01, 0x70, 0x41, 0xf2, 0x34, 0x22, 0x00, 0xf0, 0x10, 0xf8, 0x45, 0xf2, 0x78, 0x62, 0x00, 0xf0,
    0x0c, 0xf8, 0x0e, 0x4b, 0x00, 0xf0, 0x0f, 0xf8, 0x19, 0x60, 0x00, 0xf0, 0x0c, 0xf8, 0x59, 0x60,
    0x0b, 0x4c, 0x46, 0xf2, 0x0d, 0x05, 0x25, 0x60, 0xfe, 0xe7, 0x81, 0x8a, 0x11, 0xf4, 0x80, 0x7f,
    0xfb, 0xd0, 0x02, 0x63, 0x70, 0x47, 0x81, 0x8a, 0x11, 0xf0, 0x01, 0x0f, 0xfb, 0xd0, 0x41, 0x6b,
    0x70, 0x47, 0x00, 0x00, 0x00, 0x28, 0x00, 0x43, 0x05, 0x00, 0x3f, 0x00, 0x00, 0x10, 0x00, 0x20,
    0x00, 0x11, 0x00, 0x20,
];
/// A flash image: the stack and the reset vector, then `program` at `ENTRY`.
fn image(program: &[u8]) -> Vec<u8> {
    let mut image = vec![0u8; ENTRY + program.len()];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY as u32 | 1).to_le_bytes());
    image[ENTRY..].copy_from_slice(program);
    image
}

/// The board's build options with `program` as the firmware, under the
/// engine `RSEMU_V7M_ENGINE` names, if it names one.
fn options(program: &[u8]) -> BuildOptions {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    if let Ok(engine) = std::env::var("RSEMU_V7M_ENGINE") {
        options
            .resolve
            .params
            .push((String::from("engine"), engine));
    }
    options.realize.media.insert("firmware", image(program));
    options
}

fn build(options: &BuildOptions) -> Machine {
    let entry = catalog::machine("samd51j20a").expect("this build ships the board");
    let registry = catalog::registry().expect("a registry");
    rsemu::machine::build(entry.name, entry.source, &registry, options)
        .unwrap_or_else(|e| panic!("samd51j20a does not realize: {e}"))
}

fn run_us(m: &mut Machine, us: u64) {
    m.run_for(GlobalTime::from_nanos(us * 1000))
        .expect("it runs");
}

fn word(m: &Machine, addr: u64) -> u32 {
    let mut b = [0u8; 4];
    m.space("mem")
        .expect("the memory space")
        .read_bytes(addr, &mut b, MemAttrs::DEBUG)
        .expect("something answers");
    u32::from_le_bytes(b)
}

#[test]
fn the_ccl_inverts_a_pin_onto_another() {
    let mut m = build(&options(&CCL));
    run_us(&mut m, 2_000);
    assert_eq!(word(&m, 0x2000_1100), 0x600d, "the program finished");
    assert_eq!(word(&m, 0x2000_1000), 1, "PA04 low: PA07 high");
    assert_eq!(word(&m, 0x2000_1004), 0, "PA04 high: PA07 low");
}

#[test]
fn the_pdec_decodes_quadrature_on_its_pins() {
    let mut m = build(&options(&PDEC));
    run_us(&mut m, 2_000);
    assert_eq!(word(&m, 0x2000_1100), 0x600d, "the program finished");
    // Twelve steps forward, two back.
    assert_eq!(word(&m, 0x2000_1000), 10);
    // Running (STOP clear) and counter-clockwise, confirmed by the second
    // step back.
    assert_eq!(word(&m, 0x2000_1004), 0x80);
}

#[test]
fn the_pcc_packs_host_bytes_for_the_dmac() {
    use rsemu::dev::samd51::pcc::{PccSample, open_link};
    let options = options(&PCC);
    let link = open_link(&options.realize.hosts, "pcc").expect("the PCC's link");
    for b in 0x10..0x18u16 {
        link.push(PccSample::new(b));
    }
    let mut m = build(&options);
    run_us(&mut m, 2_000);
    assert_eq!(word(&m, 0x2000_1100), 0x600d, "TCMPL came");
    assert_eq!(word(&m, 0x2000_1000), 0x1312_1110);
    assert_eq!(word(&m, 0x2000_1004), 0x1716_1514);
    assert_eq!(link.pending(), 0);
}

#[test]
fn the_i2s_trades_slots_with_its_link() {
    use rsemu::dev::samd51::i2s::open_link;
    let options = options(&I2S);
    let link = open_link(&options.realize.hosts, "i2s").expect("the I2S's link");
    link.push_rx(&[0xaaaa, 0xbbbb]);
    let mut m = build(&options);
    run_us(&mut m, 2_000);
    assert_eq!(word(&m, 0x2000_1100), 0x600d, "the program finished");
    assert_eq!(word(&m, 0x2000_1000), 0xaaaa);
    assert_eq!(word(&m, 0x2000_1004), 0xbbbb);
    let sent = link.take_tx();
    assert_eq!(
        &sent[..2],
        &[(0, 0x1234), (1, 0x5678)],
        "then underruns: {sent:x?}"
    );
    assert!(sent[2..].iter().all(|&(_, w)| w == 0));
}
