//! A USART's receive DMA on the STM32L4S5, through the DMAMUX, fed a burst
//! by a link (#189) — `tests/stm32f427_usart_dma.rs` on a part whose
//! requests reach the controller through a router.
//!
//! USART2 on a `link`, `CR3.DMAR`, DMAMUX1 channel 0 on request 26
//! (`USART2_RX`, RM0432 Table 54 and the board's `usart2.dma-rx ->
//! dmamux.req26`) feeding DMA1 channel 1 in circular byte mode into a
//! 256-byte ring. The far end writes a 12-byte frame into the link at once,
//! and the whole frame must reach the ring in order, a character time apart,
//! with `ORE` clear: an unsynchronized DMAMUX channel passes the request
//! straight through (RM0432 §14.3.2), so the controller sees `RXNE` when the
//! USART raises it.
//!
//! The firmware polls `CNDTR1` and logs `DWT_CYCCNT` each time it moves.
//! Sources: RM0432 Rev 9 §6.4 (RCC), §11 (DMA), §14 (DMAMUX), §50 (USART);
//! the Thumb encodings from the ARMv7-M ARM (DDI 0403, A7.7).

#![cfg(feature = "machine-stm32l4s5")]

use rsemu::bus::uart::{Side, links};
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::chardev::CharDevice;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32l4s5";

const RCC_AHB1ENR: u64 = 0x4002_1048;
const RCC_APB1ENR1: u64 = 0x4002_1058;
const USART2: u64 = 0x4000_4400;
const DMA1: u64 = 0x4002_0000;
/// Channel 1's registers: `CCR1` at 0x08.
const CH1: u64 = DMA1 + 0x08;
const DMAMUX1: u64 = 0x4002_0800;
/// `USART2_RX` (RM0432 Table 54).
const USART2_RX: u64 = 26;
const RING: u32 = 0x2000_2000;
const LOG: u32 = 0x2000_1000;
const NOW: u32 = 0x2000_0f00;
const STACK: u32 = 0x2001_0000;
const ENTRY: u32 = 0x100;

const FRAME: [u8; 12] = [
    0x5a, 0xa5, 0x00, 0x08, 0x06, 0x05, 0x31, 0x2e, 0x35, 0x2e, 0x33, 0xc3,
];

/// The core's clock out of reset: MSI, 4 MHz (RM0432 §6.2.3).
const CORE_HZ: u64 = 4_000_000;
/// One character on this board's USARTs: `uartclk`, 11 520 a second.
const CHAR_NS: u64 = 1_000_000_000 / 11_520;

fn movw(d: u16, imm16: u16) -> [u16; 2] {
    let i = (imm16 >> 11) & 1;
    let imm4 = (imm16 >> 12) & 0xf;
    let imm3 = (imm16 >> 8) & 7;
    let imm8 = imm16 & 0xff;
    [0xf240 | (i << 10) | imm4, (imm3 << 12) | (d << 8) | imm8]
}

fn mov32(code: &mut Vec<u16>, d: u16, value: u32) {
    code.extend(movw(d, value as u16));
    let [a, b] = movw(d, (value >> 16) as u16);
    code.extend([a | 0x0080, b]); // MOVT
}

/// `STR Rt, [Rn, #imm5*4]`, T1.
fn str_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6000 | ((off / 4) << 6) | (n << 3) | t
}

/// `LDR Rt, [Rn, #imm5*4]`, T1.
fn ldr_imm(t: u16, n: u16, off: u16) -> u16 {
    0x6800 | ((off / 4) << 6) | (n << 3) | t
}

/// The watcher, as on the F427: `CYCCNT` to `NOW` every poll, and to the
/// next `LOG` slot whenever `CNDTR1` has moved.
fn firmware() -> Vec<u8> {
    let mut code: Vec<u16> = Vec::new();
    mov32(&mut code, 0, 0xe000_edfc); // DEMCR
    mov32(&mut code, 1, 1 << 24); // TRCENA
    code.push(str_imm(1, 0, 0));
    mov32(&mut code, 0, 0xe000_1000); // DWT_CTRL
    mov32(&mut code, 1, 1); // CYCCNTENA
    code.push(str_imm(1, 0, 0));
    mov32(&mut code, 5, (CH1 + 4) as u32);
    mov32(&mut code, 6, 0xe000_1004);
    mov32(&mut code, 7, LOG);
    mov32(&mut code, 3, NOW);
    code.push(ldr_imm(4, 5, 0));
    let top = code.len();
    code.push(ldr_imm(1, 6, 0));
    code.push(str_imm(1, 3, 0));
    code.push(ldr_imm(0, 5, 0));
    code.push(0x42a0); // cmp r0, r4
    let here = code.len();
    let off = (top as i32 - (here as i32 + 2)) as u16 & 0xff;
    code.push(0xd000 | off); // beq top
    code.push(str_imm(1, 7, 0));
    code.push(0x3704); // adds r7, #4
    code.push(0x4604); // mov r4, r0
    let here = code.len();
    let off = (top as i32 - (here as i32 + 2)) as u16 & 0x7ff;
    code.push(0xe000 | off); // b top

    let mut image = vec![0u8; 0x400];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY | 1).to_le_bytes());
    for (i, half) in code.iter().enumerate() {
        let at = ENTRY as usize + i * 2;
        image[at..at + 2].copy_from_slice(&half.to_le_bytes());
    }
    image
}

fn boot() -> (Machine, std::sync::Arc<rsemu::bus::uart::LinkEnd>) {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let console =
        r#"object usart2  "st.usart" { clock = uartclk, variant = "u5", port = console }"#;
    assert!(entry.source.contains(console), "USART2's object moved");
    let source = entry.source.replacen(
        console,
        r#"object usart2  "st.usart" { clock = uartclk, variant = "u5", link = "peer" }"#,
        1,
    );
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", firmware());
    let registry = catalog::registry().expect("a registry");
    let m = rsemu::machine::build(BOARD, &source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    let link = links::open(&options.realize.hosts, "peer").expect("USART2 opened it");
    (m, link.end(Side::B))
}

fn store(m: &Machine, addr: u64, value: u64) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U32, value, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("write {addr:#x}: {e:?}"));
}

fn peek(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}"))
}

fn peek8(m: &Machine, addr: u64) -> u8 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U8, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}")) as u8
}

#[test]
fn a_burst_from_a_link_reaches_the_ring_through_the_dmamux() {
    let (mut m, peer) = boot();
    store(&m, RCC_AHB1ENR, peek(&m, RCC_AHB1ENR) | 1 | 1 << 2); // DMA1EN, DMAMUX1EN
    store(&m, RCC_APB1ENR1, peek(&m, RCC_APB1ENR1) | 1 << 17); // USART2EN
    store(&m, USART2 + 0x0c, 0x23); // BRR: 115 200 Bd at 4 MHz, not read here
    store(&m, USART2 + 0x08, 1 << 6); // CR3.DMAR
    store(&m, DMAMUX1, USART2_RX); // C0CR: DMA1 channel 1 hears USART2_RX
    store(&m, CH1 + 0x08, USART2 + 0x24); // CPAR1 = &RDR
    store(&m, CH1 + 0x0c, u64::from(RING)); // CMAR1
    store(&m, CH1 + 0x04, 0x100); // CNDTR1
    store(&m, CH1, 2 << 12 | 1 << 7 | 1 << 5 | 1); // PL high, MINC, CIRC, EN
    store(&m, USART2, 1 << 3 | 1 << 2 | 1); // TE, RE, UE

    // A whole quantum first, as on the F427, so the frame is written where
    // a round ends.
    m.run_for(GlobalTime::from_nanos(1_000_000))
        .expect("it runs");
    let written = peek(&m, u64::from(NOW));
    assert_ne!(written, 0, "the watcher is running");
    assert_eq!(peer.write(&FRAME), FRAME.len());
    m.run_for(GlobalTime::from_nanos(2_000_000))
        .expect("it runs");

    let ring: Vec<u8> = (0..FRAME.len() as u64)
        .map(|i| peek8(&m, u64::from(RING) + i))
        .collect();
    assert_eq!(ring, FRAME, "the whole frame, in order");
    assert_eq!(peek(&m, CH1 + 4), 0x100 - FRAME.len() as u64, "CNDTR1");
    let isr = peek(&m, USART2 + 0x1c);
    assert_eq!(isr & (1 << 3), 0, "ORE clear: ISR = {isr:#x}");

    let seen: Vec<u64> = (0..FRAME.len() as u64)
        .map(|i| peek(&m, u64::from(LOG) + 4 * i))
        .collect();
    assert_eq!(
        peek(&m, u64::from(LOG) + 4 * FRAME.len() as u64),
        0,
        "CNDTR1 moved once per byte: {seen:?}"
    );
    assert!(
        seen.iter().all(|&cycle| cycle != 0),
        "CNDTR1 moved fewer times than there are bytes: the core saw the frame \
         land in bunches ({seen:?})"
    );
    let ns = |cycles: u64| cycles * 1_000_000_000 / CORE_HZ;
    let gaps: Vec<u64> = seen.windows(2).map(|w| ns(w[1] - w[0])).collect();
    for (i, &gap) in gaps.iter().enumerate() {
        assert!(
            gap * 10 >= CHAR_NS * 8 && gap * 10 <= CHAR_NS * 12,
            "byte {} came {gap} ns after byte {i}, not a character time \
             ({CHAR_NS} ns): {gaps:?}",
            i + 1
        );
    }
    let whole = ns(seen[FRAME.len() - 1] - written);
    let twelve = CHAR_NS * FRAME.len() as u64;
    assert!(
        whole >= twelve - CHAR_NS && whole <= twelve + CHAR_NS,
        "the frame was in memory {whole} ns after the peer wrote it, not {twelve}"
    );
}
