//! Record and replay across mid-round stops, on the `stm32l476`.
//!
//! A round's end is planned from the events the lazily advanced devices have
//! when it begins, and a runnable that gives a device a new event inside the
//! round ends the round there instead (`TickCursor::settle`). Such a round
//! can close *behind* an instant a caller had already run virtual time to,
//! and several round tops then stand on one instant (`Scheduler::reached`).
//! The record/replay seam stamps an input with the virtual time of the round
//! top that drained it, and replays it at the first top that has reached the
//! stamp — so the two mechanisms meet exactly where a caller slices a run
//! finely, and nothing else checks that they agree.
//!
//! This file drives real firmware between five-microsecond `run_until`
//! slices, feeds the console bytes through the seam while it runs, and holds
//! three claims:
//!
//! 1. **The stops happen.** TIM2 runs in one-pulse mode and its handler
//!    re-arms it, so every period begins with an event the round was not
//!    planned with. The run counts them (`Scheduler::mid_round_stops`) and
//!    a run that took none would not be testing anything.
//! 2. **A recording replays bit for bit, at the same host slicing.** The
//!    state hash at every checkpoint, what the guest printed by then, and
//!    the final state all match, and every recorded event was delivered.
//! 3. **And at a different host slicing.** Where the host stops the machine
//!    is not guest-visible: replayed in seven-microsecond slices, or one
//!    call per checkpoint, the recording reaches the same states.
//!
//! # The firmware
//!
//! Assembled with `arm-none-eabi-as -mcpu=cortex-m4 -mthumb`; the listing is
//! beside the bytes. It runs on the reset 4 MHz MSI.
//!
//! * TIM2 (`TIM2_IRQn` 28) in one-pulse mode, update interrupt enabled. The
//!   handler clears `SR`, counts the update, logs the main loop's iteration
//!   count at that update into a ring of 64 words, and sets `CR1.OPM | CEN`
//!   again — a new event, mid-round, every period.
//! * USART2 (`USART2_IRQn` 38) with `RXNEIE`. The handler reads `RDR`, folds
//!   the byte into a checksum, queues it for echo, and sets TIM2's `ARR` from
//!   it, so *when* a byte arrives changes every later period.
//! * The main loop polls: it counts its iterations, samples `TIM2_CNT`, and
//!   polls `USART2_ISR.TXE` to echo a queued byte through `TDR`.
//!
//! Every register address and bit is ST's `stm32l476xx.h` (cmsis-device-l4
//! v1.7.5, Apache-2.0), checked against **RM0351** Rev 11: TIM2 §31.4
//! (`CR1.OPM` bit 3, `CEN` bit 0, `DIER.UIE` bit 0, `ARR` at `+0x2C`), USART
//! §40.8 (`CR1` `UE`/`RE`/`TE`/`RXNEIE` bits 0/2/3/5, `ISR.TXE` bit 7, `RDR`
//! `+0x24`, `TDR` `+0x28`), and the vector table (Table 61). The Thumb-2
//! encodings are the assembler's. No emulator source of any licence was
//! consulted (`ROADMAP.md` §1).

#![cfg(feature = "machine-stm32l476")]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::record::{InputLog, Recorder};
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32l476";

/// Where the program starts, in flash and in the image.
const CODE: usize = 0x100;
/// Flash, where the boot alias at zero points.
const FLASH: u32 = 0x0800_0000;

/// The program, from `CODE` on.
///
/// ```text
/// 100: 274c       ldr  r4, =0x40021000    @ RCC
/// 102: 6da0       ldr  r0, [r4, #0x58]    @ APB1ENR1
/// 104: 4927       ldr  r1, =0x00020001    @ USART2EN | TIM2EN
/// 106: 4308       orrs r0, r1
/// 108: 65a0       str  r0, [r4, #0x58]
/// 10a: f04f 4580  mov.w r5, #0x40000000   @ TIM2
/// 10e: f240 10f3  movw r0, #499
/// 112: 62e8       str  r0, [r5, #0x2c]    @ ARR: 500 clocks, 125 us at 4 MHz
/// 114: 2001       movs r0, #1
/// 116: 60e8       str  r0, [r5, #0x0c]    @ DIER = UIE
/// 118: 4e23       ldr  r6, =0x40004400    @ USART2
/// 11a: 202d       movs r0, #0x2d
/// 11c: 6030       str  r0, [r6, #0x00]    @ CR1 = RXNEIE | TE | RE | UE
/// 11e: 4823       ldr  r0, =0xe000e100    @ NVIC_ISER0
/// 120: f04f 5180  mov.w r1, #0x10000000
/// 124: 6001       str  r1, [r0, #0]       @ TIM2_IRQn 28
/// 126: 2140       movs r1, #0x40
/// 128: 6041       str  r1, [r0, #4]       @ USART2_IRQn 38
/// 12a: 2009       movs r0, #9
/// 12c: 6028       str  r0, [r5, #0x00]    @ CR1 = OPM | CEN
/// 12e: 4f20       ldr  r7, =0x20000100    @ the variables
///             loop:
/// 130: 6878       ldr  r0, [r7, #4]
/// 132: 3001       adds r0, #1
/// 134: 6078       str  r0, [r7, #4]       @ spins++
/// 136: 6a68       ldr  r0, [r5, #0x24]
/// 138: 6178       str  r0, [r7, #0x14]    @ last CNT seen
/// 13a: 69f1       ldr  r1, [r6, #0x1c]    @ ISR
/// 13c: 0609       lsls r1, r1, #24        @ TXE (7) into N
/// 13e: d5f7       bpl  loop
/// 140: b672       cpsid i
/// 142: 68f8       ldr  r0, [r7, #0x0c]    @ pending echo: bit 8 set, byte below
/// 144: 0a41       lsrs r1, r0, #9
/// 146: d302       bcc  none
/// 148: 62b0       str  r0, [r6, #0x28]    @ TDR = byte
/// 14a: 2000       movs r0, #0
/// 14c: 60f8       str  r0, [r7, #0x0c]
///             none:
/// 14e: b662       cpsie i
/// 150: e7ee       b    loop
///             tim2_irq:
/// 152: f04f 4080  mov.w r0, #0x40000000
/// 156: 2100       movs r1, #0
/// 158: 6101       str  r1, [r0, #0x10]    @ SR = 0: UIF cleared
/// 15a: 4a15       ldr  r2, =0x20000100
/// 15c: 6811       ldr  r1, [r2, #0]
/// 15e: 3101       adds r1, #1
/// 160: 6011       str  r1, [r2, #0]       @ updates++
/// 162: f001 013f  and  r1, r1, #63
/// 166: 6853       ldr  r3, [r2, #4]       @ spins, at this update
/// 168: eb02 0181  add  r1, r2, r1, lsl #2
/// 16c: 620b       str  r3, [r1, #0x20]    @ log[updates % 64] = spins
/// 16e: 2109       movs r1, #9
/// 170: 6001       str  r1, [r0, #0x00]    @ CR1 = OPM | CEN: the next pulse
/// 172: 4770       bx   lr
///             usart2_irq:
/// 174: 480c       ldr  r0, =0x40004400
/// 176: 6a41       ldr  r1, [r0, #0x24]    @ RDR: clears RXNE
/// 178: b2c9       uxtb r1, r1
/// 17a: 4a0d       ldr  r2, =0x20000100
/// 17c: 6893       ldr  r3, [r2, #0x08]
/// 17e: 201f       movs r0, #31
/// 180: 4343       muls r3, r0
/// 182: 185b       adds r3, r1
/// 184: 6093       str  r3, [r2, #0x08]    @ checksum = checksum * 31 + byte
/// 186: 6913       ldr  r3, [r2, #0x10]
/// 188: 3301       adds r3, #1
/// 18a: 6113       str  r3, [r2, #0x10]    @ received++
/// 18c: f441 7380  orr  r3, r1, #0x100
/// 190: 60d3       str  r3, [r2, #0x0c]    @ echo it from the main loop
/// 192: f04f 4080  mov.w r0, #0x40000000
/// 196: 008b       lsls r3, r1, #2
/// 198: 33c8       adds r3, #200
/// 19a: 62c3       str  r3, [r0, #0x2c]    @ ARR = 200 + 4 * byte
/// 19c: 4770       bx   lr
/// 19e: literal pool
/// ```
const PROGRAM: [u8; 180] = [
    0x27, 0x4c, 0xa0, 0x6d, 0x27, 0x49, 0x08, 0x43, 0xa0, 0x65, 0x4f, 0xf0, //
    0x80, 0x45, 0x40, 0xf2, 0xf3, 0x10, 0xe8, 0x62, 0x01, 0x20, 0xe8, 0x60, //
    0x23, 0x4e, 0x2d, 0x20, 0x30, 0x60, 0x23, 0x48, 0x4f, 0xf0, 0x80, 0x51, //
    0x01, 0x60, 0x40, 0x21, 0x41, 0x60, 0x09, 0x20, 0x28, 0x60, 0x20, 0x4f, //
    0x78, 0x68, 0x01, 0x30, 0x78, 0x60, 0x68, 0x6a, 0x78, 0x61, 0xf1, 0x69, //
    0x09, 0x06, 0xf7, 0xd5, 0x72, 0xb6, 0xf8, 0x68, 0x41, 0x0a, 0x02, 0xd3, //
    0xb0, 0x62, 0x00, 0x20, 0xf8, 0x60, 0x62, 0xb6, 0xee, 0xe7, 0x4f, 0xf0, //
    0x80, 0x40, 0x00, 0x21, 0x01, 0x61, 0x15, 0x4a, 0x11, 0x68, 0x01, 0x31, //
    0x11, 0x60, 0x01, 0xf0, 0x3f, 0x01, 0x53, 0x68, 0x02, 0xeb, 0x81, 0x01, //
    0x0b, 0x62, 0x09, 0x21, 0x01, 0x60, 0x70, 0x47, 0x0c, 0x48, 0x41, 0x6a, //
    0xc9, 0xb2, 0x0d, 0x4a, 0x93, 0x68, 0x1f, 0x20, 0x43, 0x43, 0x5b, 0x18, //
    0x93, 0x60, 0x13, 0x69, 0x01, 0x33, 0x13, 0x61, 0x41, 0xf4, 0x80, 0x73, //
    0xd3, 0x60, 0x4f, 0xf0, 0x80, 0x40, 0x8b, 0x00, 0xc8, 0x33, 0xc3, 0x62, //
    0x70, 0x47, 0x00, 0x00, 0x00, 0x10, 0x02, 0x40, 0x01, 0x00, 0x02, 0x00, //
    0x00, 0x44, 0x00, 0x40, 0x00, 0xe1, 0x00, 0xe0, 0x00, 0x01, 0x00, 0x20, //
];

/// The image: the vector table, then [`PROGRAM`] at [`CODE`].
fn image() -> Vec<u8> {
    let mut image = vec![0u8; CODE];
    let mut vector = |n: usize, value: u32| {
        image[4 * n..4 * n + 4].copy_from_slice(&value.to_le_bytes());
    };
    vector(0, 0x2001_8000); // the top of SRAM1
    vector(1, FLASH + 0x100 + 1); // reset
    vector(16 + 28, FLASH + 0x152 + 1); // TIM2
    vector(16 + 38, FLASH + 0x174 + 1); // USART2
    image.extend_from_slice(&PROGRAM);
    image
}

/// The firmware's variables, in SRAM1.
const VARS: u64 = 0x2000_0100;
const UPDATES: u64 = VARS;
const SPINS: u64 = VARS + 0x04;
const CHECKSUM: u64 = VARS + 0x08;
const RECEIVED: u64 = VARS + 0x10;

/// The board, built onto `recorder` — realize seals the host-object table and
/// wires the console USART2 opened to it — and the console's far end.
fn board(recorder: &Arc<Recorder>) -> (Machine, Arc<CharPort>) {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", image());
    options.realize.recorder = Some(Arc::clone(recorder));
    let registry = catalog::registry().expect("a registry");
    let m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize onto a recorder: {e}"));
    let port = ports::open(&options.realize.hosts, "console").expect("USART2 opened it");
    (m, port)
}

fn rd(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}"))
}

fn us(n: u64) -> GlobalTime {
    GlobalTime::from_nanos(n * 1_000)
}

/// The host's slice in the recorded run.
const SLICE_US: u64 = 5;
/// How often the run is compared.
const CHECKPOINT_US: u64 = 250;
/// How long it runs.
const END_US: u64 = 6_000;

/// What the host types, and the slice it types it before. Spread so that some
/// bytes arrive mid-period, some in a burst, and the last one late.
const TYPED: [(u64, &[u8]); 6] = [
    (115, b"A"),
    (730, b"zq"),
    (1_405, b"\x07"),
    (2_250, b"hello"),
    (3_995, b"\xff"),
    (5_120, b"!"),
];

/// What a run looked like from outside, at every checkpoint.
#[derive(Debug, PartialEq, Eq)]
struct Timeline {
    /// `(instant, state hash, everything printed so far)`, per checkpoint.
    checkpoints: Vec<(GlobalTime, u64, Vec<u8>)>,
    /// The final state hash.
    end: u64,
}

/// Run from reset to [`END_US`], stopping every `slice_us` and at every
/// checkpoint, posting [`TYPED`] when `post` is set.
///
/// Absolute instants rather than `run_for`: a span is rounded to the
/// timeline's unit before it is added, so a run of spans would drift off the
/// checkpoints it is compared at.
fn drive(
    m: &mut Machine,
    port: &CharPort,
    recorder: &Recorder,
    slice_us: u64,
    post: bool,
) -> Timeline {
    let channel = ports::channel("console");
    let mut printed = Vec::new();
    let mut checkpoints = Vec::new();
    let mut at = 0u64;
    while at < END_US {
        if post {
            for (when, bytes) in TYPED {
                if when == at {
                    assert!(
                        recorder
                            .post(&channel, bytes)
                            .expect("the console is a channel"),
                        "a recording takes live input"
                    );
                }
            }
        }
        let next_checkpoint = (at / CHECKPOINT_US + 1) * CHECKPOINT_US;
        at = (at + slice_us).min(next_checkpoint);
        m.run_until(us(at)).expect("it runs");
        printed.extend_from_slice(&port.drain());
        if at == next_checkpoint {
            checkpoints.push((
                m.now(),
                m.state_hash().expect("deterministic mode hashes"),
                printed.clone(),
            ));
        }
    }
    Timeline {
        checkpoints,
        end: m.state_hash().expect("a hash"),
    }
}

/// Record the run at the five-microsecond slice, and hand back what it looked
/// like, the log through the file format, and how many stops it took.
fn record() -> (Timeline, InputLog, u64, Machine) {
    let recorder = Arc::new(Recorder::recording());
    let (mut m, port) = board(&recorder);
    let timeline = drive(&mut m, &port, &recorder, SLICE_US, true);
    let bytes = recorder.log().encode().expect("a recording encodes");
    let log = InputLog::decode(&bytes).expect("and decodes");
    let stops = m.scheduler().mid_round_stops();
    (timeline, log, stops, m)
}

/// Replay `log` at `slice_us`, and how many stops that took.
fn replay(log: &InputLog, slice_us: u64) -> (Timeline, u64, Machine) {
    let replay = Arc::new(Recorder::replaying(log.clone()));
    let (mut m, port) = board(&replay);
    let timeline = drive(&mut m, &port, &replay, slice_us, false);
    assert_eq!(
        replay.cursor(),
        log.len(),
        "every recorded event was delivered (slice {slice_us} us)"
    );
    let stops = m.scheduler().mid_round_stops();
    (timeline, stops, m)
}

/// The firmware did what it is there to do, so the run is a real one: TIM2
/// re-armed itself every period, and every byte typed arrived, in order.
fn assert_the_run_is_real(m: &Machine, timeline: &Timeline, stops: u64) {
    let updates = rd(m, UPDATES);
    // A period is 501 clocks before the first byte and 201 + 4 * byte after
    // it, at 4 MHz: between 50 and 305 us.
    assert!(
        updates >= 20,
        "TIM2 re-armed itself through the run: {updates} updates"
    );
    assert!(rd(m, SPINS) > 500, "the main loop polled");
    let typed: Vec<u8> = TYPED.iter().flat_map(|(_, b)| b.iter().copied()).collect();
    assert_eq!(
        rd(m, RECEIVED),
        typed.len() as u64,
        "every byte typed reached RDR"
    );
    let checksum = typed
        .iter()
        .fold(0u32, |c, &b| c.wrapping_mul(31).wrapping_add(u32::from(b)));
    assert_eq!(rd(m, CHECKSUM), u64::from(checksum), "in order");
    let (_, _, printed) = timeline.checkpoints.last().expect("checkpoints");
    // The echo is a one-byte mailbox the main loop empties at the transmit
    // rate, and a burst arrives at the receive rate, so some bytes of a burst
    // are overwritten before they go: which ones is a function of timing,
    // and that makes the output a timeline of its own. What it must be is a
    // part of what was typed, in order.
    let mut rest = typed.iter();
    assert!(
        !printed.is_empty() && printed.iter().all(|b| rest.any(|t| t == b)),
        "the echo {printed:?} is a subsequence of {typed:?}"
    );
    // Each update re-arms TIM2 from its handler, inside a round planned while
    // TIM2 had no event. Some of those rounds would have ended on that event
    // anyway; most must have been ended early by it.
    assert!(
        stops >= updates / 2,
        "{stops} mid-round stops for {updates} re-arms: the run is not \
         exercising what it is here to exercise"
    );
}

#[test]
fn typing_at_the_board_changes_where_it_ends_up() {
    // The control: a seam that dropped every byte would satisfy every
    // comparison below.
    let (typed, ..) = record();
    let recorder = Arc::new(Recorder::recording());
    let (mut m, port) = board(&recorder);
    let quiet = drive(&mut m, &port, &recorder, SLICE_US, false);
    assert_ne!(quiet.end, typed.end, "the input reached the guest");
    assert!(recorder.log().is_empty());
}

#[test]
fn a_recording_across_mid_round_stops_replays_bit_for_bit() {
    let (recorded, log, stops, m) = record();
    assert_eq!(log.len(), TYPED.len(), "one logged event per post");
    assert_the_run_is_real(&m, &recorded, stops);

    let (replayed, replay_stops, r) = replay(&log, SLICE_US);
    assert_eq!(
        replayed, recorded,
        "the same timeline, checkpoint by checkpoint"
    );
    assert_eq!(r.now(), m.now());
    assert_eq!(r.scheduler().reached(), m.scheduler().reached());
    assert_eq!(
        replay_stops, stops,
        "and the same rounds, stopped the same way"
    );
}

#[test]
fn a_recording_replays_identically_at_another_host_slicing() {
    let (recorded, log, stops, m) = record();
    assert_the_run_is_real(&m, &recorded, stops);

    // Seven microseconds: never on the recording's slice boundaries except
    // where both meet a checkpoint. And one call per checkpoint: the host
    // stops the machine fifty times less often.
    for slice in [7, CHECKPOINT_US] {
        let (replayed, replay_stops, r) = replay(&log, slice);
        assert!(replay_stops > 0, "slice {slice} us took no mid-round stop");
        for (k, (want, got)) in recorded
            .checkpoints
            .iter()
            .zip(&replayed.checkpoints)
            .enumerate()
        {
            assert_eq!(
                got, want,
                "checkpoint {k} at {:?}, replayed in {slice} us slices",
                want.0
            );
        }
        assert_eq!(replayed, recorded, "slice {slice} us");
        assert_eq!(r.now(), m.now());
    }
}
