//! The nRF52 RADIO on both boards, end to end, with an emulated peer on the
//! air (issue #72, scope item 3).
//!
//! * A bare-metal image sends an ADV_IND on channel 37, started by a TIMER
//!   compare through the PPI: the air door sees the exact PDU, and its first
//!   and last bits at the exact ticks the PS's timing gives — pinned to the
//!   TIMER's own captures of `READY` and `END`, and to an absolute instant.
//! * A connection-style exchange: the image transmits an empty LL data PDU
//!   with `READY_START | END_DISABLE | DISABLED_RXEN`, the peer's answer is
//!   posted through the record/replay seam, and the radio hears it starting
//!   exactly 150 µs (TIFS) after its own last bit, with `CRCSTATUS` set.
//! * The same exchange recorded and replayed: the injected packet is a
//!   recorded input, and a fresh machine driven only by the log reaches the
//!   same state hash with the packet in RAM. Without the post, nothing is
//!   received — so the replay's agreement is about the packet, not about a
//!   door that drops everything.
//!
//! The programs are assembled by GNU as 2.47 for `-mcpu=cortex-m4`; the
//! source is beside each array. Both boot straight from flash: a two-word
//! vector table at zero, the code at 0x100. Both configure the radio with:
//!
//! ```text
//! @ r0 = RADIO; BLE 1 Mbit/s, access address AA, CRC init CRCI, channel FREQ
//!   movs  r1, #3
//!   str.w r1, [r0, #0x510]   @ MODE = Ble_1Mbit
//!   movw  r1, #0x0108
//!   str.w r1, [r0, #0x514]   @ PCNF0: S0LEN 1, LFLEN 8
//!   ldr   r1, =0x02030025
//!   str.w r1, [r0, #0x518]   @ PCNF1: WHITEEN, BALEN 3, MAXLEN 37
//!   ldr   r1, =((AA << 8) & 0xffffffff)
//!   str.w r1, [r0, #0x51c]   @ BASE0
//!   movs  r1, #(AA >> 24)
//!   str.w r1, [r0, #0x524]   @ PREFIX0.AP0
//!   movs  r1, #1
//!   str.w r1, [r0, #0x530]   @ RXADDRESSES = 1 (TXADDRESS resets to 0)
//!   movw  r1, #0x0103
//!   str.w r1, [r0, #0x534]   @ CRCCNF: 3 bytes, SKIPADDR
//!   movw  r1, #0x065b
//!   str.w r1, [r0, #0x538]   @ CRCPOLY
//!   ldr   r1, =CRCI
//!   str.w r1, [r0, #0x53c]   @ CRCINIT
//!   movs  r1, #FREQ
//!   str.w r1, [r0, #0x508]   @ FREQUENCY
//!   movs  r1, #WHITE
//!   str.w r1, [r0, #0x554]   @ DATAWHITEIV
//!   movs  r1, #150
//!   str.w r1, [r0, #0x544]   @ TIFS
//! ```

#![cfg(all(feature = "machine-nrf52832", feature = "machine-nrf52840"))]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::record::{InputLog, Recorder};
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::nrf52::air::{self, Air, Injection};
use rsemu::machine::{Machine, catalog};

/// The initial stack pointer: the top of the 52832's RAM.
const STACK: u32 = 0x2001_0000;
/// The programs' entry point.
const ENTRY: usize = 0x100;

/// The advertising access address (Bluetooth Core Vol 6 Part B §2.1.2).
const ADV_AA: u32 = 0x8e89_bed6;

/// The ADV_IND the image sends: header 0x40 (ADV_IND, TxAdd random), length
/// 9, AdvA C0:FF:EE:00:11:22 least significant byte first, Flags 02 01 06.
const ADV_IND: [u8; 11] = [
    0x40, 0x09, 0x22, 0x11, 0x00, 0xee, 0xff, 0xc0, 0x02, 0x01, 0x06,
];

/// Advertise once: TIMER0 at 16 MHz, `CC[0]` = 1600; PPI channel 0 from its
/// compare to `TASKS_TXEN`, channel 1 from `EVENTS_READY` to
/// `TASKS_CAPTURE[1]`, channel 2 from `EVENTS_END` to `TASKS_CAPTURE[2]`;
/// `SHORTS` = `READY_START | END_DISABLE`. Then `WFI` forever.
///
/// ```text
/// .equ AA, 0x8E89BED6 ; .equ CRCI, 0x555555 ; .equ FREQ, 2 ; .equ WHITE, 37
///   ldr   r0, =0x40001000    @ RADIO
///   (the radio configuration above)
///   ldr   r2, =0x20001000    @ the packet, copied to RAM
///   adr   r3, adv
///   ldm   r3, {r4, r5, r6}
///   stm   r2, {r4, r5, r6}
///   str.w r2, [r0, #0x504]   @ PACKETPTR
///   movs  r1, #3
///   str.w r1, [r0, #0x200]   @ SHORTS: READY_START, END_DISABLE
///   ldr   r2, =0x4001f000    @ PPI
///   ldr   r3, =0x40008140    @ TIMER0 EVENTS_COMPARE[0]
///   str.w r3, [r2, #0x510]   @ CH[0].EEP
///   str.w r0, [r2, #0x514]   @ CH[0].TEP = RADIO TASKS_TXEN
///   ldr   r3, =0x40001100    @ RADIO EVENTS_READY
///   str.w r3, [r2, #0x518]   @ CH[1].EEP
///   ldr   r3, =0x40008044    @ TIMER0 TASKS_CAPTURE[1]
///   str.w r3, [r2, #0x51c]   @ CH[1].TEP
///   ldr   r3, =0x4000110c    @ RADIO EVENTS_END
///   str.w r3, [r2, #0x520]   @ CH[2].EEP
///   ldr   r3, =0x40008048    @ TIMER0 TASKS_CAPTURE[2]
///   str.w r3, [r2, #0x524]   @ CH[2].TEP
///   movs  r1, #7
///   str.w r1, [r2, #0x504]   @ CHENSET = 0..2
///   ldr   r0, =0x40008000    @ TIMER0
///   movs  r1, #0
///   str.w r1, [r0, #0x510]   @ PRESCALER = 0: 16 MHz
///   movs  r1, #3
///   str.w r1, [r0, #0x508]   @ BITMODE = 32 bits
///   movw  r1, #1600
///   str.w r1, [r0, #0x540]   @ CC[0] = 100 us
///   movs  r1, #1
///   str   r1, [r0, #0]       @ TASKS_START
/// idle:
///   wfi
///   b     idle
/// .align 2
/// adv: .byte 0x40, 0x09, 0x22, 0x11, 0x00, 0xee, 0xff, 0xc0, 0x02, 0x01, 0x06, 0x00
/// ```
const ADV_PROGRAM: [u8; 236] = [
    0x2e, 0x48, 0x03, 0x21, 0xc0, 0xf8, 0x10, 0x15, 0x40, 0xf2, 0x08, 0x11, 0xc0, 0xf8, 0x14, 0x15,
    0x2b, 0x49, 0xc0, 0xf8, 0x18, 0x15, 0x2b, 0x49, 0xc0, 0xf8, 0x1c, 0x15, 0x8e, 0x21, 0xc0, 0xf8,
    0x24, 0x15, 0x01, 0x21, 0xc0, 0xf8, 0x30, 0x15, 0x40, 0xf2, 0x03, 0x11, 0xc0, 0xf8, 0x34, 0x15,
    0x40, 0xf2, 0x5b, 0x61, 0xc0, 0xf8, 0x38, 0x15, 0x23, 0x49, 0xc0, 0xf8, 0x3c, 0x15, 0x02, 0x21,
    0xc0, 0xf8, 0x08, 0x15, 0x25, 0x21, 0xc0, 0xf8, 0x54, 0x15, 0x96, 0x21, 0xc0, 0xf8, 0x44, 0x15,
    0x1e, 0x4a, 0x17, 0xa3, 0x93, 0xe8, 0x70, 0x00, 0x82, 0xe8, 0x70, 0x00, 0xc0, 0xf8, 0x04, 0x25,
    0x03, 0x21, 0xc0, 0xf8, 0x00, 0x12, 0x1a, 0x4a, 0x1a, 0x4b, 0xc2, 0xf8, 0x10, 0x35, 0xc2, 0xf8,
    0x14, 0x05, 0x19, 0x4b, 0xc2, 0xf8, 0x18, 0x35, 0x18, 0x4b, 0xc2, 0xf8, 0x1c, 0x35, 0x18, 0x4b,
    0xc2, 0xf8, 0x20, 0x35, 0x17, 0x4b, 0xc2, 0xf8, 0x24, 0x35, 0x07, 0x21, 0xc2, 0xf8, 0x04, 0x15,
    0x15, 0x48, 0x00, 0x21, 0xc0, 0xf8, 0x10, 0x15, 0x03, 0x21, 0xc0, 0xf8, 0x08, 0x15, 0x40, 0xf2,
    0x40, 0x61, 0xc0, 0xf8, 0x40, 0x15, 0x01, 0x21, 0x01, 0x60, 0x30, 0xbf, 0xfd, 0xe7, 0x00, 0xbf,
    0x40, 0x09, 0x22, 0x11, 0x00, 0xee, 0xff, 0xc0, 0x02, 0x01, 0x06, 0x00, 0x00, 0x10, 0x00, 0x40,
    0x25, 0x00, 0x03, 0x02, 0x00, 0xd6, 0xbe, 0x89, 0x55, 0x55, 0x55, 0x00, 0x00, 0x10, 0x00, 0x20,
    0x00, 0xf0, 0x01, 0x40, 0x40, 0x81, 0x00, 0x40, 0x00, 0x11, 0x00, 0x40, 0x44, 0x80, 0x00, 0x40,
    0x0c, 0x11, 0x00, 0x40, 0x48, 0x80, 0x00, 0x40, 0x00, 0x80, 0x00, 0x40,
];

/// The connection-style exchange's access address (its CRC init, 0x123456, is
/// in the image): what a `CONNECT_IND` would have handed both ends.
const CONN_AA: u32 = 0x7176_4129;
/// Data channel 0, 2404 MHz.
const CONN_MHZ: u16 = 2404;

/// Transmit an empty LL data PDU, turn around into receive by the
/// shortcuts, move `PACKETPTR` to the receive buffer while the radio turns
/// around, wait for the second `END` and keep `CRCSTATUS` at 0x20001200.
///
/// ```text
/// .equ AA, 0x71764129 ; .equ CRCI, 0x123456 ; .equ FREQ, 4 ; .equ WHITE, 0
///   ldr   r0, =0x40001000    @ RADIO
///   (the radio configuration above)
///   ldr   r2, =0x20001000    @ TX: an empty LL data PDU, LLID 1
///   movs  r1, #1
///   strh  r1, [r2]
///   str.w r2, [r0, #0x504]   @ PACKETPTR
///   movs  r1, #0xb
///   str.w r1, [r0, #0x200]   @ SHORTS: READY_START, END_DISABLE, DISABLED_RXEN
///   movs  r1, #1
///   str   r1, [r0, #0]       @ TASKS_TXEN
/// tx:
///   ldr.w r1, [r0, #0x10c]   @ EVENTS_END
///   cmp   r1, #0
///   beq   tx
///   movs  r1, #0
///   str.w r1, [r0, #0x10c]
///   ldr   r2, =0x20001100    @ RX into here
///   str.w r2, [r0, #0x504]   @ PACKETPTR, sampled at the RX START
/// rx:
///   ldr.w r1, [r0, #0x10c]
///   cmp   r1, #0
///   beq   rx
///   ldr.w r1, [r0, #0x400]   @ CRCSTATUS
///   ldr   r2, =0x20001200
///   str   r1, [r2]           @ kept where the test can see it
/// idle:
///   wfi
///   b     idle
/// ```
const CONN_PROGRAM: [u8; 168] = [
    0x22, 0x48, 0x03, 0x21, 0xc0, 0xf8, 0x10, 0x15, 0x40, 0xf2, 0x08, 0x11, 0xc0, 0xf8, 0x14, 0x15,
    0x1f, 0x49, 0xc0, 0xf8, 0x18, 0x15, 0x1f, 0x49, 0xc0, 0xf8, 0x1c, 0x15, 0x71, 0x21, 0xc0, 0xf8,
    0x24, 0x15, 0x01, 0x21, 0xc0, 0xf8, 0x30, 0x15, 0x40, 0xf2, 0x03, 0x11, 0xc0, 0xf8, 0x34, 0x15,
    0x40, 0xf2, 0x5b, 0x61, 0xc0, 0xf8, 0x38, 0x15, 0x17, 0x49, 0xc0, 0xf8, 0x3c, 0x15, 0x04, 0x21,
    0xc0, 0xf8, 0x08, 0x15, 0x00, 0x21, 0xc0, 0xf8, 0x54, 0x15, 0x96, 0x21, 0xc0, 0xf8, 0x44, 0x15,
    0x12, 0x4a, 0x01, 0x21, 0x11, 0x80, 0xc0, 0xf8, 0x04, 0x25, 0x0b, 0x21, 0xc0, 0xf8, 0x00, 0x12,
    0x01, 0x21, 0x01, 0x60, 0xd0, 0xf8, 0x0c, 0x11, 0x00, 0x29, 0xfb, 0xd0, 0x00, 0x21, 0xc0, 0xf8,
    0x0c, 0x11, 0x0b, 0x4a, 0xc0, 0xf8, 0x04, 0x25, 0xd0, 0xf8, 0x0c, 0x11, 0x00, 0x29, 0xfb, 0xd0,
    0xd0, 0xf8, 0x00, 0x14, 0x07, 0x4a, 0x11, 0x60, 0x30, 0xbf, 0xfd, 0xe7, 0x00, 0x10, 0x00, 0x40,
    0x25, 0x00, 0x03, 0x02, 0x00, 0x29, 0x41, 0x76, 0x56, 0x34, 0x12, 0x00, 0x00, 0x10, 0x00, 0x20,
    0x00, 0x11, 0x00, 0x20, 0x00, 0x12, 0x00, 0x20,
];

/// The peer's answer: an LL data PDU, LLID 2 with NESN set, five bytes.
const REPLY: [u8; 7] = [0x06, 0x05, 0x01, 0x00, 0x04, 0x00, 0x2a];

/// Ticks of the radio's 16 MHz domain in a microsecond.
const US: u64 = 16;

/// A flash image: the vector table and `program` at `ENTRY`.
fn image(program: &[u8]) -> Vec<u8> {
    let mut image = vec![0xffu8; ENTRY + program.len()];
    image[0..4].copy_from_slice(&STACK.to_le_bytes());
    image[4..8].copy_from_slice(&(ENTRY as u32 | 1).to_le_bytes());
    image[ENTRY..].copy_from_slice(program);
    image
}

/// The scheduler quantum the boards run at here.
///
/// A host can only post at a round boundary, and `run_until` does not cut a
/// round, so a peer that must answer inside the 150 µs turnaround needs the
/// rounds shorter than that: the default 1 ms quantum would put its reply on
/// the air after the image had been listening for most of a millisecond.
/// Choosing it is the embedder's half of answering in time (`air`'s module
/// documentation).
const QUANTUM_US: u64 = 10;

/// `board` with `program`, built onto `recorder` (realize seals the host
/// table and wires the air door to it), and the air.
fn boot(board: &str, program: &[u8], recorder: &Arc<Recorder>) -> (Machine, Arc<Air>) {
    let entry = catalog::machine(board).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image(program));
    options.realize.recorder = Some(Arc::clone(recorder));
    options.realize.scheduler.quantum = us(QUANTUM_US);
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{board} does not realize: {e}"));
    let air = air::open(&options.realize.hosts, air::DEFAULT_AIR).expect("the radio opened it");
    assert!(air.is_bound(), "{board}: the radio is on its air");
    (machine, air)
}

fn us(n: u64) -> GlobalTime {
    GlobalTime::from_nanos(n * 1_000)
}

fn peek(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .expect("something answers")
}

fn bytes(m: &Machine, addr: u64, len: usize) -> Vec<u8> {
    (0..len)
        .map(|i| {
            m.space("mem")
                .unwrap()
                .read(addr + i as u64, Width::U8, MemAttrs::DEBUG)
                .unwrap() as u8
        })
        .collect()
}

#[test]
fn an_adv_ind_on_channel_37_reaches_the_air_at_the_exact_tick() {
    for board in ["nrf52832", "nrf52840"] {
        let recorder = Arc::new(Recorder::recording());
        let (mut m, air) = boot(board, &ADV_PROGRAM, &recorder);
        m.run_until(us(1_000)).expect("it runs");
        let sent = air.drain();
        assert_eq!(sent.len(), 1, "{board}: one advertisement");
        let t = &sent[0];
        assert_eq!(t.frequency_mhz, 2402, "channel 37");
        assert_eq!(t.address, u64::from(ADV_AA));
        assert_eq!(t.address_len, 4);
        assert_eq!(t.pdu, ADV_IND, "{board}: the exact PDU");
        assert_eq!(t.mode, 3, "Ble_1Mbit");
        assert_eq!(t.whitening, Some(0x40 | 37));

        // The TIMER saw it too, through the PPI: READY tTXEN = 140 µs after
        // the compare that started it, END one preamble byte, four address
        // bytes, two header bytes, nine payload bytes and three CRC bytes
        // later, at 1 µs a bit.
        let compare = peek(&m, 0x4000_8540);
        let ready = peek(&m, 0x4000_8544);
        let end = peek(&m, 0x4000_8548);
        assert_eq!(compare, 1600);
        assert_eq!(ready, 1600 + 140 * US, "{board}: tTXEN after the compare");
        let bits = 8 * (1 + 4 + 2 + 9 + 3);
        assert_eq!(end - ready, bits * US, "{board}: one bit a microsecond");

        // And at an absolute instant. Capture TIMER0 now — 1 ms, tick 16000
        // of the 16 MHz domain — to find the tick it started on.
        let mem = m.space("mem").unwrap();
        mem.write(0x4000_804c, Width::U32, 1, MemAttrs::DEFAULT)
            .expect("TASKS_CAPTURE[3]");
        let counted = peek(&m, 0x4000_854c);
        let started = 1_000 * US - counted;
        assert_eq!(
            (t.start_tick, t.end_tick),
            (started + ready, started + end),
            "{board}: the first bit at READY (READY_START), the last at END"
        );
        assert_eq!(t.start_picos(), t.start_tick * 62_500);
        // END_DISABLE put it away again.
        assert_eq!(peek(&m, 0x4000_1550), 0, "{board}: STATE Disabled");
        assert_eq!(peek(&m, 0x4000_1110), 1, "{board}: EVENTS_DISABLED");
        assert!(recorder.log().is_empty(), "nothing was injected");
    }
}

/// Run the exchange: slices of 10 µs until the image has transmitted, then
/// `reply` (if any) is posted, and the run goes on to 2 ms.
fn exchange(
    m: &mut Machine,
    air: &Air,
    recorder: &Recorder,
    reply: Option<&[u8]>,
) -> (Vec<air::Transmission>, Vec<air::Reception>) {
    let channel = air::channel(air::DEFAULT_AIR);
    let mut sent = Vec::new();
    let mut at = 0;
    while at < 2_000 {
        at += 10;
        m.run_until(us(at)).expect("it runs");
        let new = air.drain();
        if !new.is_empty() {
            if let Some(pdu) = reply {
                let mut p = Injection::ble(CONN_MHZ, CONN_AA, pdu);
                p.rssi = 47; // unread: the image takes no RSSI sample
                assert!(recorder.post(&channel, &p.encode()).expect("a channel"));
            }
            sent.extend(new);
        }
    }
    (sent, air.heard())
}

#[test]
fn a_connection_style_exchange_turns_around_in_tifs_and_hears_the_peer() {
    for board in ["nrf52832", "nrf52840"] {
        let recorder = Arc::new(Recorder::recording());
        let (mut m, air) = boot(board, &CONN_PROGRAM, &recorder);
        let (sent, heard) = exchange(&mut m, &air, &recorder, Some(&REPLY));
        assert_eq!(sent.len(), 1, "{board}");
        let tx = &sent[0];
        assert_eq!(tx.pdu, [0x01, 0x00], "{board}: the empty PDU");
        assert_eq!(
            (tx.frequency_mhz, tx.address),
            (CONN_MHZ, u64::from(CONN_AA))
        );
        assert_eq!(tx.end_tick - tx.start_tick, 8 * (1 + 4 + 2 + 3) * US);
        assert_eq!(heard.len(), 1, "{board}: the peer was heard");
        let rx = heard[0];
        assert_eq!(
            rx.start_tick,
            tx.end_tick + 150 * US,
            "{board}: listening TIFS after the last bit, by the shortcuts"
        );
        assert_eq!(rx.end_tick - rx.start_tick, 8 * (1 + 4 + 7 + 3) * US);
        assert!(rx.crc_ok);
        assert_eq!(
            bytes(&m, 0x2000_1100, REPLY.len()),
            REPLY,
            "{board}: in RAM"
        );
        assert_eq!(peek(&m, 0x4000_1400), 1, "{board}: CRCSTATUS CRCOk");
        assert_eq!(peek(&m, 0x4000_1130), 1, "{board}: EVENTS_CRCOK");
        assert_eq!(peek(&m, 0x2000_1200), 1, "{board}: the image read CRCOk");
    }
}

#[test]
fn an_injected_packet_replays_from_the_log_to_the_same_state() {
    // Recorded.
    let recorder = Arc::new(Recorder::recording());
    let (mut m, air) = boot("nrf52840", &CONN_PROGRAM, &recorder);
    let (_, heard) = exchange(&mut m, &air, &recorder, Some(&REPLY));
    assert_eq!(heard.len(), 1);
    let hash = m.state_hash().expect("deterministic");
    let log = InputLog::decode(&recorder.log().encode().expect("encodes")).expect("decodes");
    assert_eq!(log.len(), 1, "one injected packet, one event");

    // Without it, nothing is heard and the run ends elsewhere.
    let quiet = Arc::new(Recorder::recording());
    let (mut q, qair) = boot("nrf52840", &CONN_PROGRAM, &quiet);
    let (_, none) = exchange(&mut q, &qair, &quiet, None);
    assert!(none.is_empty());
    assert_eq!(peek(&q, 0x2000_1200), 0, "the image is still waiting");
    assert_ne!(q.state_hash().unwrap(), hash, "the packet changed the run");

    // Replayed: a fresh machine, the log, no posting.
    let replay = Arc::new(Recorder::replaying(log));
    let (mut r, rair) = boot("nrf52840", &CONN_PROGRAM, &replay);
    let (_, again) = exchange(&mut r, &rair, &replay, None);
    assert_eq!(again, heard, "heard at the same ticks");
    assert_eq!(bytes(&r, 0x2000_1100, REPLY.len()), REPLY);
    assert_eq!(r.state_hash().unwrap(), hash, "the same machine");
}
