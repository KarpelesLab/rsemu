//! A USART's receive DMA on the `stm32f427`, fed a burst by a link (#189).
//!
//! USART2 on a `link`, `CR3.DMAR`, and DMA1 stream 5 channel 4 (RM0090
//! Table 42) in circular byte mode into a 256-byte ring: `S5CR` =
//! 0x08030501, `CHSEL` 4, `PL` high, `MINC`, `CIRC`, `EN` — what the
//! OneKey Classic 1S programs. The far end writes a 12-byte frame into the
//! link at once.
//!
//! On the part a stream takes `DR` within a few AHB cycles of `RXNE`
//! (RM0090 §10.3.5-10.3.6) and each character takes its own character time
//! on the wire, so the whole frame reaches the ring, in order, with `ORE`
//! clear, a character time apart. The model used to land one character per
//! scheduler round and serve the stream once a round, so the frame arrived
//! over several milliseconds and a character could be lost.
//!
//! The firmware only watches: it polls `S5NDTR` and logs `DWT_CYCCNT` each
//! time it moves, so the log says when, in the core's own cycles, each byte
//! became visible. The USART and the stream are set up by the test with
//! guest stores before the first instruction runs.
//!
//! The Thumb encodings are from the ARMv7-M ARM (DDI 0403, A7.7); the
//! addresses and bits from RM0090 and `stm32f427xx.h` (Apache-2.0).

#![cfg(feature = "machine-stm32f427")]

use rsemu::bus::uart::{Side, links};
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::chardev::CharDevice;
use rsemu::machine::{Machine, catalog};

const RCC_AHB1ENR: u64 = 0x4002_3830;
const RCC_APB1ENR: u64 = 0x4002_3840;
const USART2: u64 = 0x4000_4400;
const DMA1: u64 = 0x4002_6000;
/// Stream 5's registers: `SxCR` at 0x10 + 0x18 × 5.
const S5: u64 = DMA1 + 0x10 + 0x18 * 5;
const RING: u32 = 0x2000_2000;
const LOG: u32 = 0x2000_1000;
/// Where the watcher keeps `CYCCNT` as of its last poll.
const NOW: u32 = 0x2000_0f00;
const STACK: u32 = 0x2001_0000;
const ENTRY: u32 = 0x100;

/// The frame the OneKey's peer answers with (#189).
const FRAME: [u8; 12] = [
    0x5a, 0xa5, 0x00, 0x08, 0x06, 0x05, 0x31, 0x2e, 0x35, 0x2e, 0x33, 0xc3,
];

/// The core's clock out of reset: HSI, 16 MHz (RM0090 §7.2).
const CORE_HZ: u64 = 16_000_000;
/// One character on this board's USART: `uartclk / 160`, 11 520 a second —
/// 115 200 Bd at ten bits a frame.
const CHAR_NS: u64 = 1_000_000_000 * 160 / 1_843_200;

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

/// The watcher.
///
/// ```text
///         str  1<<24 -> DEMCR            ; TRCENA
///         str  1     -> DWT_CTRL         ; CYCCNTENA
///         r3 = NOW, r5 = &S5NDTR, r6 = &CYCCNT, r7 = LOG
///         ldr  r4, [r5]
/// loop:   ldr  r1, [r6]
///         str  r1, [r3]                  ; the core's clock, for the test
///         ldr  r0, [r5]
///         cmp  r0, r4
///         beq  loop
///         str  r1, [r7]
///         adds r7, #4
///         mov  r4, r0
///         b    loop
/// ```
fn firmware() -> Vec<u8> {
    let mut code: Vec<u16> = Vec::new();
    mov32(&mut code, 0, 0xe000_edfc);
    mov32(&mut code, 1, 1 << 24);
    code.push(str_imm(1, 0, 0));
    mov32(&mut code, 0, 0xe000_1000);
    mov32(&mut code, 1, 1);
    code.push(str_imm(1, 0, 0));
    mov32(&mut code, 5, (S5 + 4) as u32);
    mov32(&mut code, 6, 0xe000_1004);
    mov32(&mut code, 7, LOG);
    mov32(&mut code, 3, NOW);
    code.push(ldr_imm(4, 5, 0));
    let top = code.len();
    code.push(ldr_imm(1, 6, 0));
    code.push(str_imm(1, 3, 0));
    code.push(ldr_imm(0, 5, 0));
    code.push(0x42a0); // cmp r0, r4
    // beq top: the offset is from this instruction's address + 4.
    let here = code.len();
    let off = (top as i32 - (here as i32 + 2)) as u16 & 0xff;
    code.push(0xd000 | off);
    code.push(str_imm(1, 7, 0));
    code.push(0x3704); // adds r7, #4
    code.push(0x4604); // mov r4, r0
    let here = code.len();
    let off = (top as i32 - (here as i32 + 2)) as u16 & 0x7ff;
    code.push(0xe000 | off);

    let mut image = vec![0u8; 0x400];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY | 1).to_le_bytes());
    for (i, half) in code.iter().enumerate() {
        let at = ENTRY as usize + i * 2;
        image[at..at + 2].copy_from_slice(&half.to_le_bytes());
    }
    image
}

/// The board, with USART2 on the link `peer` instead of the console.
fn boot() -> (Machine, std::sync::Arc<rsemu::bus::uart::LinkEnd>) {
    let entry = catalog::machine("stm32f427").expect("this build ships stm32f427");
    let console = "    port    = console\n    variant = \"f4\"";
    assert!(entry.source.contains(console), "USART2's object moved");
    let source = entry
        .source
        .replacen(console, "    link    = \"peer\"\n    variant = \"f4\"", 1);
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", firmware());
    let registry = catalog::registry().expect("a registry");
    let m = rsemu::machine::build(entry.name, &source, &registry, &options)
        .unwrap_or_else(|e| panic!("the board does not realize: {e}"));
    let link = links::open(&options.realize.hosts, "peer").expect("USART2 opened it");
    (m, link.end(Side::B))
}

fn store(m: &Machine, addr: u64, value: u64) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U32, value, MemAttrs::DEFAULT)
        .expect("a mapped address");
}

fn peek(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .expect("a mapped address")
}

fn peek8(m: &Machine, addr: u64) -> u8 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U8, MemAttrs::DEBUG)
        .expect("a mapped address") as u8
}

/// What the OneKey's driver does: clocks, USART2 at 115 200 Bd from a
/// 30 MHz PCLK1 (`BRR` = 0x104, which this board's character clock does not
/// read), `DMAR`, then the stream, then `UE | TE | RE`.
fn arm(m: &Machine) {
    store(m, RCC_AHB1ENR, 1 << 21); // DMA1EN
    store(m, RCC_APB1ENR, 1 << 17); // USART2EN
    store(m, USART2 + 0x08, 0x104); // BRR
    store(m, USART2 + 0x14, 1 << 6); // CR3.DMAR
    store(m, S5 + 0x08, USART2 + 0x04); // PAR = &DR
    store(m, S5 + 0x0c, u64::from(RING)); // M0AR
    store(m, S5 + 0x04, 0x100); // NDTR
    store(m, S5, 0x0803_0501); // CHSEL 4, PL high, MINC, CIRC, EN
    store(m, USART2 + 0x0c, 0x200c); // UE | TE | RE
}

#[test]
fn a_burst_from_a_link_reaches_the_ring_whole_a_character_time_apart() {
    let (mut m, peer) = boot();
    arm(&m);
    // Let the watcher start, then the peer answers all at once. A whole
    // scheduler quantum first, so the frame is written where a round ends:
    // a caller's deadline inside a round declines it (`Scheduler::reached`),
    // and the line would then start the frame where that round began.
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
    assert_eq!(peek(&m, S5 + 4), 0x100 - FRAME.len() as u64, "S5NDTR");
    let sr = peek(&m, USART2);
    assert_eq!(sr & (1 << 3), 0, "ORE clear: SR = {sr:#x}");

    // When the core saw each byte arrive: one log entry per move of NDTR.
    let seen: Vec<u64> = (0..FRAME.len() as u64)
        .map(|i| peek(&m, u64::from(LOG) + 4 * i))
        .collect();
    assert_eq!(
        peek(&m, u64::from(LOG) + 4 * FRAME.len() as u64),
        0,
        "NDTR moved once per byte: {seen:?}"
    );
    assert!(
        seen.iter().all(|&cycle| cycle != 0),
        "NDTR moved fewer times than there are bytes: the core saw the frame \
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
    let span = ns(seen[FRAME.len() - 1] - seen[0]);
    let want = CHAR_NS * (FRAME.len() as u64 - 1);
    assert!(
        span * 100 >= want * 95 && span * 100 <= want * 105,
        "the frame took {span} ns from the first byte to the last, not {want}"
    );
    // And from the peer's write to the last byte, twelve character times
    // (1.04 ms), give or take the one the first byte started in.
    let whole = ns(seen[FRAME.len() - 1] - written);
    let twelve = CHAR_NS * FRAME.len() as u64;
    assert!(
        whole >= twelve - CHAR_NS && whole <= twelve + CHAR_NS,
        "the frame was in memory {whole} ns after the peer wrote it, not {twelve}"
    );
}

/// Half way through the frame: the line, the bytes still on the link and
/// the stream travel in the snapshot, and the restored board finishes the
/// frame exactly as the original does.
#[test]
fn a_snapshot_taken_mid_frame_finishes_it_the_same() {
    let (mut m, peer) = boot();
    arm(&m);
    m.run_for(GlobalTime::from_nanos(1_000_000))
        .expect("it runs");
    assert_eq!(peer.write(&FRAME), FRAME.len());
    m.run_for(GlobalTime::from_nanos(500_000)).expect("it runs");
    let moved = 0x100 - peek(&m, S5 + 4);
    assert!(
        (1..FRAME.len() as u64).contains(&moved),
        "mid-frame: {moved} bytes moved"
    );

    let saved = m.save().expect("a snapshot");
    let (mut restored, _peer) = boot();
    restored.load(&saved).expect("it loads");
    assert_eq!(restored.save().expect("a snapshot"), saved);
    for machine in [&mut m, &mut restored] {
        machine
            .run_for(GlobalTime::from_nanos(1_500_000))
            .expect("it runs");
    }
    assert_eq!(
        restored.state_hash().expect("a hash"),
        m.state_hash().expect("a hash")
    );
    let ring: Vec<u8> = (0..FRAME.len() as u64)
        .map(|i| peek8(&restored, u64::from(RING) + i))
        .collect();
    assert_eq!(ring, FRAME, "the restored board finished the frame");
}
