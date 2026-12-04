//! The `stm32f427` board's DMA2D, end to end: a bare-metal image switches the
//! accelerator's clock on in `RCC_AHB1ENR`, has it fill a rectangle, waits
//! for `TCIF`, and finds its interrupt pending at position 90.
//!
//! Each of those is a fact of the board file rather than of the device —
//! the address 0x4002B000 (RM0090 §2.3 Table 1), `DMA2DEN` at bit 23 of
//! `AHB1ENR` (§6.3.10), `DMA2D_IRQn` = 90 (Table 62), and the bus it masters —
//! so it is checked through a machine built out of the catalog. The firmware
//! is assembled here, a handful of Thumb-2 encodings checked by hand against
//! the ARMv7-M ARM (DDI 0403, A7.7), as `tests/stm32f427_board.rs` does.

#![cfg(feature = "machine-stm32f427")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::display::panel::capture;
use rsemu::machine::{Machine, catalog};

/// `RCC_AHB1ENR` (RM0090 §6.3.10): `DMA2DEN` is bit 23.
const RCC_AHB1ENR: u32 = 0x4002_3830;
/// The DMA2D's register block (RM0090 Table 1).
const DMA2D: u32 = 0x4002_b000;
/// `NVIC_ISPR2`: external interrupts 64–95, so position 90 is bit 26.
const NVIC_ISPR2: u32 = 0xe000_e208;
/// Where the rectangle goes: a 16-pixel-wide RGB565 framebuffer in SRAM1.
const FB: u32 = 0x2000_1000;
/// Where the program leaves what it read: the bottom of SRAM3.
const OUT: u32 = 0x2002_0000;
/// The top of SRAM3, which is the top of contiguous SRAM.
const STACK: u32 = 0x2003_0000;
/// Where the program starts.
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

/// A 32-bit constant into `Rd`: `MOVW` then `MOVT`.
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
///   str  RCC_AHB1ENR = DMA2DEN | CCMDATARAMEN
///   str  DMA2D.LWR    = 0xFFFF          ; no watermark
///   str  DMA2D.OPFCCR = RGB565
///   str  DMA2D.OCOLR  = 0x07E0          ; green
///   str  DMA2D.OMAR   = FB
///   str  DMA2D.OOR    = 6               ; ten of every sixteen pixels
///   str  DMA2D.NLR    = PL 10, NL 10
///   str  DMA2D.CR     = R2M | TCIE | START
/// poll: ldr r6, DMA2D.ISR ; cmp r6, #0 ; beq poll
///   str  r6 -> OUT + 0
///   ldr  NVIC_ISPR2 -> OUT + 4
///   b    .
/// ```
fn firmware() -> Vec<u8> {
    let mut code: Vec<u16> = Vec::new();
    mov32(&mut code, 0, RCC_AHB1ENR);
    mov32(&mut code, 1, (1 << 23) | (1 << 20));
    code.push(str_imm(1, 0, 0));

    mov32(&mut code, 0, DMA2D);
    for (offset, value) in [
        (0x48, 0xffff),                   // LWR
        (0x34, 2),                        // OPFCCR: RGB565
        (0x38, 0x07e0),                   // OCOLR
        (0x3c, FB),                       // OMAR
        (0x40, 6),                        // OOR
        (0x44, (10 << 16) | 10),          // NLR
        (0x00, (3 << 16) | (1 << 9) | 1), // CR: R2M, TCIE, START
    ] {
        mov32(&mut code, 1, value);
        code.push(str_imm(1, 0, offset));
    }
    // poll: ldr r6, [r0, #4] ; cmp r6, #0 ; beq poll (back eight bytes from
    // the branch's PC, which is its own address plus four).
    code.push(ldr_imm(6, 0, 4));
    code.push(0x2e00); // CMP r6, #0 — A7.7.27 T1
    code.push(0xd0fc); // BEQ -8 — A7.7.12 T1
    mov32(&mut code, 2, OUT);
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

fn peek(m: &Machine, addr: u32, width: Width) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), width, MemAttrs::DEBUG)
        .expect("a mapped address")
}

#[test]
fn the_firmware_fills_a_rectangle_through_dma2d_and_sees_tcif_and_position_90() {
    let mut m = boot();
    m.run_for(GlobalTime::from_nanos(1_000_000))
        .expect("it runs");

    // `TCIF` and nothing else: no configuration error, no bus fault.
    assert_eq!(peek(&m, OUT, Width::U32), 1 << 1, "ISR after the fill");
    assert_eq!(
        peek(&m, OUT + 4, Width::U32) & (1 << 26),
        1 << 26,
        "DMA2D_IRQn, 90, pending in NVIC_ISPR2"
    );
    for y in 0..11u32 {
        for x in 0..16u32 {
            let px = peek(&m, FB + (y * 16 + x) * 2, Width::U16);
            let want = if y < 10 && x < 10 { 0x07e0 } else { 0 };
            assert_eq!(px, want, "pixel ({x}, {y})");
        }
    }
    // `CR.START` came back down.
    assert_eq!(peek(&m, DMA2D, Width::U32) & 1, 0);
}

#[test]
fn the_dma2d_is_gated_by_ahb1enr_and_cannot_reach_ccm() {
    let m = boot();
    let mem = m.space("mem").unwrap();
    // Before the firmware's first instruction `DMA2DEN` is clear: the block
    // reads zero and a write is lost.
    mem.write(
        u64::from(DMA2D) + 0x3c,
        Width::U32,
        0x1234,
        MemAttrs::DEFAULT,
    )
    .unwrap();
    assert_eq!(peek(&m, DMA2D + 0x3c, Width::U32), 0);
    mem.write(
        u64::from(RCC_AHB1ENR),
        Width::U32,
        1 << 23,
        MemAttrs::DEFAULT,
    )
    .unwrap();
    mem.write(
        u64::from(DMA2D) + 0x3c,
        Width::U32,
        0x1234,
        MemAttrs::DEFAULT,
    )
    .unwrap();
    assert_eq!(peek(&m, DMA2D + 0x3c, Width::U32), 0x1234, "OMAR, clocked");

    // A fill into CCM is a bus fault on the DMA2D's side of the matrix.
    for (offset, value) in [
        (0x34u64, 0u32),       // ARGB8888
        (0x3c, 0x1000_0000),   // OMAR: CCM
        (0x44, (1 << 16) | 1), // one pixel
        (0x00, (3 << 16) | 1), // R2M, START
    ] {
        mem.write(
            u64::from(DMA2D) + offset,
            Width::U32,
            u64::from(value),
            MemAttrs::DEFAULT,
        )
        .unwrap();
    }
    let mut m = m;
    m.run_for(GlobalTime::from_nanos(10_000)).expect("it runs");
    assert_eq!(peek(&m, DMA2D + 4, Width::U32) & 1, 1, "TEIF");
}
