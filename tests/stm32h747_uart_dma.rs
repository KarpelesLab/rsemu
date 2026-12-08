//! UART4 on the stm32h747 through DMAMUX1, on a kernel clock the RCC drives
//! (rsemu #222).
//!
//! The OneKey Pro talks to its co-processor on UART4: `HAL_UART_Transmit_DMA`
//! out, `HAL_UART_Receive_DMA` in circular mode, a frame taken on the
//! receiver timeout. That needs three things of the board, one test each:
//!
//! * `uart4.dma-tx` reaches `dmamux1.req64` (`uart4_tx_dma`), so a stream
//!   DMAMUX1 points at request 64 empties a buffer onto the line;
//! * `uart4.dma-rx` reaches `dmamux1.req63` (`uart4_rx_dma`), and with
//!   `timing = "brr"` on a real kernel clock `RTOF` sets `RTOR.RTO` bit times
//!   after the last frame — at 115 200 Bd, not at the one character a tick of
//!   a placeholder clock gave;
//! * the kernel clock is `RCC_D2CCIP2R.USART234578SEL`'s choice: `rcc_pclk1`
//!   out of reset, following `D2PPRE1`, or `hsi_ker_ck` when selected, so a
//!   `BRR` computed from either gives the baud rate it was computed for.
//!
//! The far end of UART4 is a `bus::uart` link the test holds. The core
//! turns the clocks on and spins; the test programs the peripherals through
//! the bus as firmware would, in HAL's order.
//!
//! Sources: RM0399 §9.7 (RCC: `D2CFGR`, `D2CCIP2R`, `AHB1ENR`, `APB1LENR`),
//! §16.5 (the DMA's stream registers), §18 (DMAMUX1's `CxCR`; Table 124 for
//! `uart4_rx_dma` = 63, `uart4_tx_dma` = 64) and §50 (USART: `BRR`, `RTOR`,
//! `CR2.RTOEN`, `ISR.RTOF`, `CR3.DMAR`/`DMAT`).

#![cfg(feature = "machine-stm32h747")]

use std::sync::Arc;

use rsemu::bus::uart::{LinkEnd, Side, links};
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::chardev::CharDevice;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32h747";

const RCC: u64 = 0x5802_4400;
const RCC_D2CFGR: u64 = RCC + 0x1c;
const RCC_D2CCIP2R: u64 = RCC + 0x54;
const RCC_AHB1ENR: u64 = RCC + 0xd8;
const RCC_APB1LENR: u64 = RCC + 0xe8;
/// `UART4EN`, `RCC_APB1LENR` bit 19.
const UART4EN: u64 = 1 << 19;

const UART4: u64 = 0x4000_4c00;
const CR1: u64 = UART4;
const CR2: u64 = UART4 + 0x04;
const CR3: u64 = UART4 + 0x08;
const BRR: u64 = UART4 + 0x0c;
const RTOR: u64 = UART4 + 0x14;
const ISR: u64 = UART4 + 0x1c;
const RDR: u64 = UART4 + 0x24;
const TDR: u64 = UART4 + 0x28;
const CR1_UE: u64 = 1;
const CR1_RE: u64 = 1 << 2;
const CR1_TE: u64 = 1 << 3;
const CR2_RTOEN: u64 = 1 << 23;
const CR3_DMAR: u64 = 1 << 6;
const CR3_DMAT: u64 = 1 << 7;
const ISR_ORE: u64 = 1 << 3;
const ISR_RTOF: u64 = 1 << 11;

const DMA1: u64 = 0x4002_0000;
const DMAMUX1: u64 = 0x4002_0800;
/// `uart4_rx_dma` and `uart4_tx_dma` (RM0399 Table 124).
const UART4_RX: u64 = 63;
const UART4_TX: u64 = 64;

/// Buffers in the AXI SRAM, which DMA1 reaches (the DTCM it does not).
const TX_BUF: u64 = 0x2400_0000;
const RING: u64 = 0x2400_1000;

/// The flash, where the M7 boots from (`BOOT_CM7_ADD0`): the address 0 is
/// the ITCM on an H7, not an alias of it.
const FLASH: u32 = 0x0800_0000;
const STACK: u32 = 0x2002_0000;
const ENTRY: u32 = 0x400;

/// 115 200 Bd, 8N1: ten bits a character.
const BAUD: u64 = 115_200;
const BIT_NS: u64 = 1_000_000_000 / BAUD;
const CHAR_NS: u64 = 10 * BIT_NS;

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

/// The firmware: clock DMA1 and UART4, then spin.
fn firmware() -> Vec<u8> {
    let mut code: Vec<u16> = Vec::new();
    mov32(&mut code, 0, RCC_AHB1ENR as u32);
    mov32(&mut code, 1, 1); // DMA1EN
    code.push(0x6001); // str r1, [r0]
    mov32(&mut code, 0, RCC_APB1LENR as u32);
    mov32(&mut code, 1, UART4EN as u32);
    code.push(0x6001); // str r1, [r0]
    code.push(0xe7fe); // b .
    let mut image = vec![0u8; ENTRY as usize + code.len() * 2];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&((FLASH + ENTRY) | 1).to_le_bytes());
    for (i, half) in code.iter().enumerate() {
        let at = ENTRY as usize + i * 2;
        image[at..at + 2].copy_from_slice(&half.to_le_bytes());
    }
    image
}

/// The board with UART4 on a link whose far end the test holds.
fn boot() -> (Machine, Arc<LinkEnd>) {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let uart4 = r#"object uart4   "st.usart" { clock = usart234578clk, timing = "brr", variant = "u5", port = "uart4" }"#;
    assert!(entry.source.contains(uart4), "UART4's object moved");
    let source = entry.source.replacen(
        uart4,
        r#"object uart4   "st.usart" { clock = usart234578clk, timing = "brr", variant = "u5", link = "peer" }"#,
        1,
    );
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", firmware());
    let registry = catalog::registry().expect("a registry");
    let m = rsemu::machine::build(BOARD, &source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    let link = links::open(&options.realize.hosts, "peer").expect("UART4 opened it");
    let mut m = m;
    // The M7's first instruction is about a millisecond of virtual time in
    // on this board (`tests/stm32h7_peripherals.rs`).
    run_ns(&mut m, 2_000_000);
    (m, link.end(Side::B))
}

fn store(m: &Machine, addr: u64, value: u64) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U32, value, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("write {addr:#x}: {e:?}"));
}

fn store8(m: &Machine, addr: u64, value: u8) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U8, u64::from(value), MemAttrs::DEFAULT)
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

fn run_ns(m: &mut Machine, ns: u64) {
    m.run_for(GlobalTime::from_nanos(ns)).expect("it runs");
}

/// Stream `n`'s registers: `SxCR` at `0x10 + 0x18 n`, then `NDTR`, `PAR`,
/// `M0AR`.
fn stream(n: u64) -> u64 {
    DMA1 + 0x10 + 0x18 * n
}

/// The firmware has turned the clocks on: DMA1 (which clocks DMAMUX1 too)
/// and UART4.
fn clock_on(m: &Machine) {
    assert_eq!(peek(m, RCC_AHB1ENR) & 1, 1, "DMA1EN");
    assert_eq!(peek(m, RCC_APB1LENR) & UART4EN, UART4EN, "UART4EN");
}

/// `HAL_UART_Transmit_DMA` of `data` on stream 0, DMAMUX1 channel 0, with
/// UART4's `BRR` at `brr`; the bytes are put in `TX_BUF` first.
fn transmit_dma(m: &Machine, brr: u64, data: &[u8]) {
    for (i, &b) in data.iter().enumerate() {
        store8(m, TX_BUF + i as u64, b);
    }
    store(m, BRR, brr);
    store(m, CR1, CR1_UE | CR1_TE);
    store(m, DMAMUX1, UART4_TX); // C0CR
    let s0 = stream(0);
    store(m, s0 + 0x04, data.len() as u64); // NDTR
    store(m, s0 + 0x08, TDR); // PAR
    store(m, s0 + 0x0c, TX_BUF); // M0AR
    // DIR = memory to peripheral (01), MINC, EN.
    store(m, s0, 1 << 10 | 1 << 6 | 1);
    store(m, CR3, CR3_DMAT);
}

/// Read what the far end has been sent so far.
fn drain(peer: &LinkEnd, into: &mut Vec<u8>) {
    let mut buf = [0u8; 64];
    loop {
        let n = peer.read(&mut buf);
        if n == 0 {
            break;
        }
        into.extend_from_slice(&buf[..n]);
    }
}

/// Run in `step`-nanosecond slices until `n` bytes have reached the far end,
/// and return them with the instant each slice that brought one ended.
fn collect(
    m: &mut Machine,
    peer: &LinkEnd,
    n: usize,
    step: u64,
    limit: u64,
) -> (Vec<u8>, Vec<u64>) {
    let start = m.now().as_nanos();
    let mut got = Vec::new();
    let mut at = Vec::new();
    while got.len() < n {
        assert!(
            m.now().as_nanos() - start < limit,
            "only {} of {n} bytes after {limit} ns: {got:02x?}",
            got.len()
        );
        run_ns(m, step);
        let before = got.len();
        drain(peer, &mut got);
        for _ in before..got.len() {
            at.push(m.now().as_nanos() - start);
        }
    }
    (got, at)
}

#[test]
fn uart4_transmits_a_buffer_by_dma_through_dmamux1_request_64() {
    let (mut m, peer) = boot();
    clock_on(&m);
    // `rcc_pclk1` out of reset: the 64 MHz HSI, every prescaler /1.
    // USARTDIV = 64 000 000 / 115 200, rounded.
    let data = b"OneKey\r\n";
    transmit_dma(&m, 556, data);
    let (got, at) = collect(&mut m, &peer, data.len(), 10_000, 5_000_000);
    assert_eq!(got, data, "the buffer, in order, on the line");
    assert_eq!(peek(&m, stream(0) + 0x04), 0, "NDTR ran down");
    // A character time apart: the last of eight no sooner than seven
    // characters after the first, and the whole lot within nine.
    let first = at[0];
    let last = at[data.len() - 1];
    assert!(
        last - first + 10_000 >= 7 * CHAR_NS && last <= 9 * CHAR_NS + 10_000,
        "eight characters at 115 200 Bd take {} ns; they came at {at:?}",
        8 * CHAR_NS
    );
}

#[test]
fn uart4_receives_by_circular_dma_on_request_63_and_times_out_at_115200_baud() {
    let (mut m, peer) = boot();
    clock_on(&m);
    // HAL_UART_Receive_DMA in circular mode with the receiver timeout on:
    // twenty bit times, two characters.
    const RTO_BITS: u64 = 20;
    store(&m, BRR, 556);
    store(&m, RTOR, RTO_BITS);
    store(&m, CR2, CR2_RTOEN);
    store(&m, CR1, CR1_UE | CR1_RE | CR1_TE);
    store(&m, DMAMUX1 + 0x04, UART4_RX); // C1CR: stream 1
    let s1 = stream(1);
    store(&m, s1 + 0x04, 0x100);
    store(&m, s1 + 0x08, RDR);
    store(&m, s1 + 0x0c, RING);
    // DIR = peripheral to memory, MINC, CIRC, EN.
    store(&m, s1, 1 << 10 | 1 << 8 | 1);
    store(&m, CR3, CR3_DMAR);

    run_ns(&mut m, 200_000);
    assert_eq!(
        peek(&m, ISR) & ISR_RTOF,
        0,
        "no timeout on a line that never moved"
    );

    const FRAME: [u8; 12] = [
        0x5a, 0xa5, 0x00, 0x08, 0x06, 0x05, 0x31, 0x2e, 0x35, 0x2e, 0x33, 0xc3,
    ];
    assert_eq!(peer.write(&FRAME), FRAME.len());
    let written = m.now().as_nanos();
    const STEP: u64 = 2_000;
    // (instant, NDTR) at every slice where NDTR moved.
    let mut moves: Vec<(u64, u64)> = Vec::new();
    let mut ndtr = 0x100;
    let mut timed_out = None;
    while timed_out.is_none() {
        assert!(
            m.now().as_nanos() - written < 10_000_000,
            "no RTOF 10 ms after the frame; ISR = {:#x}, NDTR = {ndtr}",
            peek(&m, ISR)
        );
        run_ns(&mut m, STEP);
        let now = m.now().as_nanos() - written;
        let n = peek(&m, s1 + 0x04);
        if n != ndtr {
            moves.push((now, n));
            ndtr = n;
        }
        if peek(&m, ISR) & ISR_RTOF != 0 {
            timed_out = Some(now);
        }
    }
    let timed_out = timed_out.unwrap_or_default();

    let ring: Vec<u8> = (0..FRAME.len() as u64)
        .map(|i| peek8(&m, RING + i))
        .collect();
    assert_eq!(ring, FRAME, "the whole frame in the ring, in order");
    assert_eq!(
        ndtr,
        0x100 - FRAME.len() as u64,
        "NDTR: the frame, nothing more"
    );
    assert_eq!(peek(&m, ISR) & ISR_ORE, 0, "no overrun");

    // One byte a character time. Where the first frame starts is where the
    // receiver was last brought up to date before the test wrote the frame
    // between two runs, which can be earlier than the write: the bytes
    // that had ended by then land together in the first slice, and the
    // next lands a character after a frame that ended inside it. From there
    // every move is a single byte, a character after the one before.
    assert!(moves.len() >= 4, "the frame landed in bunches: {moves:?}");
    for pair in moves[1..].windows(2) {
        let [(was, before), (at, after)] = [pair[0], pair[1]];
        assert_eq!(
            before - after,
            1,
            "one byte at a time after the first: {moves:?}"
        );
        let gap = at - was;
        assert!(
            gap + STEP >= CHAR_NS && gap <= CHAR_NS + STEP,
            "{gap} ns between two bytes, not a character time ({CHAR_NS} ns): {moves:?}"
        );
    }
    // RTOF twenty bit times after the last stop bit, which ends no more
    // than half a bit after the byte is sampled into `RDR`: a timeout of
    // two characters, not of the seconds a placeholder clock made it.
    let landed = moves.last().map_or(0, |&(at, _)| at);
    let gap = timed_out - landed;
    let (low, high) = (RTO_BITS * BIT_NS, RTO_BITS * BIT_NS + BIT_NS / 2);
    assert!(
        gap + STEP >= low && gap <= high + STEP,
        "RTOF came {gap} ns after the last byte, not {low}-{high} ({RTO_BITS} bit times)"
    );
}

/// The time eight bytes written to `TDR` one by one, each on `TXE`, take
/// to reach the far end, with UART4's `BRR` at `brr`.
fn eight_bytes_ns(m: &mut Machine, peer: &LinkEnd, brr: u64) -> u64 {
    store(m, BRR, brr);
    store(m, CR1, CR1_UE | CR1_TE);
    let start = m.now().as_nanos();
    let mut got = Vec::new();
    for b in 0..8u8 {
        while peek(m, ISR) & (1 << 7) == 0 {
            run_ns(m, 1_000);
        }
        store(m, TDR, u64::from(b'0' + b));
    }
    while got.len() < 8 {
        run_ns(m, 1_000);
        drain(peer, &mut got);
        assert!(m.now().as_nanos() - start < 50_000_000, "stuck at {got:?}");
    }
    assert_eq!(got, b"01234567");
    store(m, CR1, 0);
    m.now().as_nanos() - start
}

#[test]
fn uart4_kernel_clock_follows_the_rcc_selection() {
    let (mut m, peer) = boot();
    clock_on(&m);
    let eight = 8 * CHAR_NS;
    let near = |ns: u64| ns + 2_000 >= eight && ns <= eight + 2_000;

    // rcc_pclk1 at 64 MHz: BRR 556 is 115 200 Bd.
    let ns = eight_bytes_ns(&mut m, &peer, 556);
    assert!(near(ns), "pclk1 = 64 MHz, BRR 556: {ns} ns, not ~{eight}");

    // D2PPRE1 = /2: pclk1 is 32 MHz, and the HAL computes BRR 278 from it.
    store(&m, RCC_D2CFGR, 0b100 << 4);
    let ns = eight_bytes_ns(&mut m, &peer, 278);
    assert!(near(ns), "pclk1 = 32 MHz, BRR 278: {ns} ns, not ~{eight}");
    // The same BRR on half the clock is half the rate.
    let ns = eight_bytes_ns(&mut m, &peer, 556);
    assert!(
        ns + 4_000 >= 2 * eight && ns <= 2 * eight + 4_000,
        "pclk1 = 32 MHz, BRR 556: {ns} ns, not ~{}",
        2 * eight
    );

    // USART234578SEL = 011: hsi_ker_ck, 64 MHz whatever APB1 is divided by.
    store(&m, RCC_D2CCIP2R, 0b011);
    let ns = eight_bytes_ns(&mut m, &peer, 556);
    assert!(
        near(ns),
        "hsi_ker_ck = 64 MHz, BRR 556: {ns} ns, not ~{eight}"
    );
}
