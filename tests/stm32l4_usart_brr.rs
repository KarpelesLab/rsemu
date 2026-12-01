//! A `timing = "brr"` USART on the `stm32l476` board, reconfigured by its
//! firmware while the host has bytes queued for it.
//!
//! The board file's USART1 is replaced by one in Smartcard mode's usual
//! configuration — the `u5` register file, `timing = "brr"` on `PCLK2`,
//! `smartcard-echo` — and the firmware polls `ISR`; no interrupt is enabled.
//! The host feeds five bytes while the receiver is already on at one baud
//! rate, and the firmware then sets the USART up again at another, the way a
//! driver does between two exchanges: `UE` cleared and set, `RE` toggled,
//! `BRR` rewritten, the peripheral reset through the RCC.
//!
//! What has to hold, whatever the scheduler's quantum:
//!
//! * every byte the host queued arrives, in order — a reconfiguration takes
//!   nothing from the host's queue;
//! * they arrive one frame apart **at the bit time programmed last**, the
//!   first a frame after the receiver was last switched on;
//! * `IDLE` sets one frame after the last. RM0351 Rev 11 §40.8.8: "This bit
//!   is set by hardware when an Idle line is detected", and "the IDLE bit
//!   will not be set again until the RXNE bit has been set";
//! * the run taken in 50 µs slices and the run taken whole reach one state.
//!
//! `dev::stm32::usart`'s `Line::hold_back` has the rule and the manual's
//! wording it rests on; its unit tests hold the same at the device.
//!
//! The firmware is a twelve-instruction interpreter and a script the test
//! writes after it, so each case reads as the register accesses it makes.

#![cfg(feature = "machine-stm32l476")]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32l476";

const RCC_APB2RSTR: u32 = 0x4002_1040;
const RCC_APB1ENR1: u32 = 0x4002_1058;
const RCC_APB2ENR: u32 = 0x4002_1060;
/// `USART1EN` and `USART1RST`: bit 14 of both (`stm32l476xx.h`).
const USART1_BIT: u32 = 1 << 14;
const TIM2_CR1: u32 = 0x4000_0000;
const USART1: u32 = 0x4001_3800;
const CR1: u32 = USART1;
const CR3: u32 = USART1 + 0x08;
const BRR: u32 = USART1 + 0x0c;
/// `USART_RQR` (RM0351 §40.8.7): `RXFRQ` flushes the receive data.
const RQR: u32 = USART1 + 0x18;
const GTPR: u32 = USART1 + 0x10;
const ISR: u32 = USART1 + 0x1c;
const RDR: u32 = USART1 + 0x24;
const TDR: u32 = USART1 + 0x28;

/// `UE`, `RE`, `TE`, `RXNEIE`, `PCE`, `M`, `OVER8`.
const CR1_ON: u32 = 0x942d;
/// `SCEN`, `ONEBIT`, `SCARCNT` = 3.
const CR3_SMARTCARD: u32 = 0x30_0820;
/// Oversampling by 8: a bit is `0x1170 / 2` = 2232 kernel clocks.
const BRR_SLOW: u32 = 0x1170;
/// A bit is 96 kernel clocks.
const BRR_FAST: u32 = 0xc0;

const IDLE: u64 = 1 << 4;
const RXNE: u32 = 1 << 5;
const TXE: u32 = 1 << 7;

/// SRAM1: how many bytes the firmware has taken, where it has got to, the
/// host's go-ahead, and the bytes.
const COUNT: u32 = 0x2000_0100;
const PHASE: u32 = 0x2000_0104;
const GO: u32 = 0x2000_0108;
const LOG: u64 = 0x2000_0110;

/// One frame at [`BRR_SLOW`] on the reset 4 MHz clock, in microseconds: a
/// start bit, nine data bits (`M`, the parity bit among them) and one stop
/// bit of 2232 clocks each is 24 552 clocks.
const FRAME_US: u64 = 6_138;

const MESSAGE: [u8; 5] = [0x3b, 0x11, 0x22, 0x33, 0x44];

/// The board file's USART1, and what this test puts in its place.
const STOCK: &str =
    r#"object usart1  "st.usart" { clock = uartclk, variant = "f7", port = "usart1" }"#;
const TIMED: &str = r#"object usart1  "st.usart" { clock = pclk2, variant = "u5", port = "se", timing = "brr", smartcard-echo = true }"#;

/// The vector table and an interpreter for the script that follows it: three
/// words an operation — what to do, an address, a value.
///
/// ```text
/// 08: a714       adr   r7, script
/// 0a: 4b13       ldr   r3, =0x20000100   @ the count, and the bytes from +0x10
/// 0c: cf07 next: ldmia r7!, {r0, r1, r2} @ an operation, an address, a value
/// 0e: 2801       cmp   r0, #1
/// 10: d00a       beq   write
/// 12: 2802       cmp   r0, #2
/// 14: d00a       beq   set
/// 16: 2803       cmp   r0, #3
/// 18: d010       beq   take
/// 1a: 2804       cmp   r0, #4
/// 1c: d015       beq   spin
/// 1e: 2805       cmp   r0, #5
/// 20: d008       beq   clear
/// 22: 2806       cmp   r0, #6
/// 24: d015       beq   back
/// 26: e7fe halt: b     halt              @ 0: stop
/// 28: 600a write: str  r2, [r1]          @ 1: store the value
/// 2a: e7ef       b     next
/// 2c: 680c set:  ldr   r4, [r1]          @ 2: poll until a bit of the value is set
/// 2e: 4214       tst   r4, r2
/// 30: d0fc       beq   set
/// 32: e7eb       b     next
/// 34: 680c clear: ldr  r4, [r1]          @ 5: poll until the value's bits are clear
/// 36: 4214       tst   r4, r2
/// 38: d1fc       bne   clear
/// 3a: e7e7       b     next
/// 3c: 680c take: ldr   r4, [r1]          @ 3: load, and append the low byte
/// 3e: 681d       ldr   r5, [r3]
/// 40: 195e       adds  r6, r3, r5
/// 42: 7434       strb  r4, [r6, #0x10]
/// 44: 3501       adds  r5, #1
/// 46: 601d       str   r5, [r3]
/// 48: e7e0       b     next
/// 4a: 680c spin: ldr   r4, [r1]          @ 4: load, the value's number of times
/// 4c: 3a01       subs  r2, #1
/// 4e: d1fc       bne   spin
/// 50: e7dc       b     next
/// 52: 1abf back: subs  r7, r7, r2        @ 6: go back the value's number of bytes
/// 54: e7da       b     next
/// 58: literal pool; 5c: script
/// ```
const INTERPRETER: [u8; 0x5c] = [
    0x00, 0x80, 0x01, 0x20, 0x09, 0x00, 0x00, 0x08, 0x14, 0xa7, 0x13, 0x4b, //
    0x07, 0xcf, 0x01, 0x28, 0x0a, 0xd0, 0x02, 0x28, 0x0a, 0xd0, 0x03, 0x28, //
    0x10, 0xd0, 0x04, 0x28, 0x15, 0xd0, 0x05, 0x28, 0x08, 0xd0, 0x06, 0x28, //
    0x15, 0xd0, 0xfe, 0xe7, 0x0a, 0x60, 0xef, 0xe7, 0x0c, 0x68, 0x14, 0x42, //
    0xfc, 0xd0, 0xeb, 0xe7, 0x0c, 0x68, 0x14, 0x42, 0xfc, 0xd1, 0xe7, 0xe7, //
    0x0c, 0x68, 0x1d, 0x68, 0x5e, 0x19, 0x34, 0x74, 0x01, 0x35, 0x1d, 0x60, //
    0xe0, 0xe7, 0x0c, 0x68, 0x01, 0x3a, 0xfc, 0xd1, 0xdc, 0xe7, 0xbf, 0x1a, //
    0xda, 0xe7, 0x00, 0xbf, 0x00, 0x01, 0x00, 0x20, //
];

/// What the firmware does, an access at a time.
#[derive(Default)]
struct Script(Vec<u8>);

impl Script {
    fn op(&mut self, op: u32, addr: u32, value: u32) -> &mut Script {
        for word in [op, addr, value] {
            self.0.extend_from_slice(&word.to_le_bytes());
        }
        self
    }

    fn write(&mut self, addr: u32, value: u32) -> &mut Script {
        self.op(1, addr, value)
    }

    /// Poll `addr` until a bit of `mask` is set.
    fn until_set(&mut self, addr: u32, mask: u32) -> &mut Script {
        self.op(2, addr, mask)
    }

    /// Read `addr` and log its low byte.
    fn take(&mut self, addr: u32) -> &mut Script {
        self.op(3, addr, 0)
    }

    /// Say where the script has got to.
    fn phase(&mut self, n: u32) -> &mut Script {
        self.write(PHASE, n)
    }

    /// Wait for `RXNE` and read `RDR`, `n` times.
    fn receive(&mut self, n: usize) -> &mut Script {
        for _ in 0..n {
            self.until_set(ISR, RXNE).take(RDR);
        }
        self
    }

    fn image(&self) -> Vec<u8> {
        let mut image = INTERPRETER.to_vec();
        image.extend_from_slice(&self.0);
        // Operation 0: stop.
        image.extend_from_slice(&[0; 12]);
        image
    }
}

/// The board with [`TIMED`] for its USART1, running `script`, and the far end
/// of that USART's port.
fn boot(script: &Script, quantum_us: u64) -> (Machine, Arc<CharPort>) {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let source = entry.source.replace(STOCK, TIMED);
    assert_ne!(source, entry.source, "the board file's USART1 line");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", script.image());
    options.realize.scheduler.quantum = us(quantum_us);
    let registry = catalog::registry().expect("a registry");
    let m = rsemu::machine::build(entry.name, &source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    let port = ports::open(&options.realize.hosts, "se").expect("USART1 opened it");
    (m, port)
}

fn peek(m: &Machine, addr: u32) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(u64::from(addr), Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("peek {addr:#x}: {e:?}"))
}

fn wr(m: &Machine, addr: u32, value: u64) {
    m.space("mem")
        .expect("the memory space")
        .write(u64::from(addr), Width::U32, value, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("write {addr:#x}: {e:?}"));
}

fn us(n: u64) -> GlobalTime {
    GlobalTime::from_nanos(n * 1_000)
}

fn log(m: &Machine) -> Vec<u8> {
    (0..peek(m, COUNT))
        .map(|i| {
            m.space("mem")
                .expect("the memory space")
                .read(LOG + i, Width::U8, MemAttrs::DEBUG)
                .expect("SRAM1") as u8
        })
        .collect()
}

/// The firmware of every case: the USART on at [`BRR_FAST`] and TIM2
/// counting, then — once the host says so — `reconfigure`, five bytes
/// received by polling, and one sent.
fn firmware(reconfigure: &[(u32, u32)]) -> Script {
    let mut s = Script::default();
    s.write(RCC_APB2ENR, USART1_BIT)
        .write(RCC_APB1ENR1, 1)
        .write(CR3, CR3_SMARTCARD)
        .write(GTPR, 3)
        .write(BRR, BRR_FAST)
        .write(CR1, CR1_ON)
        .write(TIM2_CR1, 1)
        .phase(1)
        .until_set(GO, 1);
    for &(addr, value) in reconfigure {
        s.write(addr, value);
    }
    s.phase(2).receive(MESSAGE.len()).phase(3);
    s.until_set(ISR, TXE).write(TDR, 0x55).phase(4);
    s
}

/// The whole of the USART's configuration, as a driver writes it after a
/// reset or with `UE` clear.
const SET_UP: [(u32, u32); 4] = [
    (CR3, CR3_SMARTCARD),
    (GTPR, 3),
    (BRR, BRR_SLOW),
    (CR1, CR1_ON),
];

/// The reconfigurations under test. Each ends with the receiver on at
/// [`BRR_SLOW`].
fn reconfigurations() -> Vec<(&'static str, Vec<(u32, u32)>)> {
    let off = (CR1, CR1_ON & !1);
    let deaf = (CR1, CR1_ON & !(1 << 2));
    let on = (CR1, CR1_ON);
    let slow = (BRR, BRR_SLOW);
    vec![
        // RM0351 §40.8.4: "This register can only be written when the USART
        // is disabled (UE=0)" — and the set-up run twice, as a driver that
        // initialises and then re-initialises does.
        (
            "UE cleared around BRR, twice",
            vec![off, slow, on, off, slow, on],
        ),
        ("BRR rewritten twice with UE set", vec![slow, slow]),
        // A driver that brings the block up before it has programmed a rate,
        // flushes and reads `RDR` there, and only then sets the rate: with
        // `BRR` at zero there is no sampling clock (RM0351 §40.5.4,
        // "USARTDIV must be greater than or equal to 16d"), so the flushes
        // find nothing.
        (
            "enabled with BRR at zero and flushed, then the rate",
            vec![
                off,
                (BRR, 0),
                on,
                (RQR, 0xffff_ffff),
                off,
                on,
                (RQR, 0xffff_ffff),
                (RQR, 0xffff_ffff),
                off,
                slow,
                on,
            ],
        ),
        (
            "RE toggled five times",
            [deaf, on].repeat(5).into_iter().chain([slow]).collect(),
        ),
        (
            "UE toggled five times",
            [off, on]
                .repeat(5)
                .into_iter()
                .chain([off, slow, on])
                .collect(),
        ),
        (
            "reset through the RCC",
            [(RCC_APB2RSTR, USART1_BIT), (RCC_APB2RSTR, 0)]
                .into_iter()
                .chain(SET_UP)
                .collect(),
        ),
    ]
}

/// Run `m` to the instant the firmware reports `phase`, in 50 µs slices, and
/// return that instant in microseconds.
fn run_to_phase(m: &mut Machine, phase: u64, limit_us: u64) -> u64 {
    loop {
        let now = m.now().as_nanos() / 1_000;
        if peek(m, PHASE) >= phase {
            return now;
        }
        assert!(now < limit_us, "phase {phase} not reached by {limit_us} µs");
        m.run_until(us(now + 50)).expect("it runs");
    }
}

#[test]
fn host_input_queued_before_a_reconfiguration_arrives_whole_at_the_new_rate() {
    for quantum in [5, 50, 1_000] {
        for (name, reconfigure) in reconfigurations() {
            let case = format!("{name}, {quantum} µs quantum");
            let (mut m, port) = boot(&firmware(&reconfigure), quantum);
            run_to_phase(&mut m, 1, 5_000);
            assert_eq!(peek(&m, ISR), 0x60_00c0, "{case}: on and quiet");
            // The receiver is on, at the fast rate, when the bytes are
            // queued; the firmware reconfigures in the slice that follows.
            assert_eq!(port.feed(&MESSAGE), MESSAGE.len());
            wr(&m, GO, 1);
            let began = run_to_phase(&mut m, 2, 10_000);

            // Each byte, at the slice it was first seen taken in.
            let mut arrivals = Vec::new();
            while arrivals.len() < MESSAGE.len() {
                let now = m.now().as_nanos() / 1_000;
                assert!(
                    now < began + 8 * FRAME_US,
                    "{case}: {:02x?} taken by {now} µs, {} left in the port",
                    log(&m),
                    port.pending_input()
                );
                m.run_until(us(now + 50)).expect("it runs");
                while (arrivals.len() as u64) < peek(&m, COUNT) {
                    arrivals.push(now + 50);
                }
            }
            assert_eq!(log(&m), MESSAGE, "{case}");
            assert_eq!(port.pending_input(), 0, "{case}");
            // One frame apart at the rate programmed last, the first a frame
            // after the receiver came back. The slack is the slice the
            // arrival is observed in, the quantum the firmware's go-ahead
            // was seen in, and the poll that takes the byte.
            let slack = 150 + quantum;
            let mut from = began;
            for (n, &at) in arrivals.iter().enumerate() {
                let gap = at - from;
                assert!(
                    gap + slack >= FRAME_US && gap <= FRAME_US + slack,
                    "{case}: byte {n} came {gap} µs after the one before; a frame is {FRAME_US} µs \
                     ({arrivals:?} from {began})"
                );
                from = at;
            }

            // The firmware goes on to transmit, and the line goes idle one
            // frame after the last byte in — its own, heard on the one wire.
            run_to_phase(&mut m, 4, arrivals[4] + 1_000);
            let now = m.now().as_nanos() / 1_000;
            m.run_until(us(now + 3 * FRAME_US)).expect("it runs");
            assert_eq!(port.drain(), [0x55], "{case}");
            assert_ne!(peek(&m, ISR) & IDLE, 0, "{case}: IDLE");
        }
    }
}

/// The same exchange taken in 50 µs slices and taken whole from the instant
/// the bytes are queued: one state, and the same state twice.
#[test]
fn the_reconfigured_reception_is_the_same_run_sliced_or_whole() {
    let (_, reconfigure) = reconfigurations().swap_remove(0);
    for quantum in [5, 50, 1_000] {
        let run = |slice_us: Option<u64>| {
            let (mut m, port) = boot(&firmware(&reconfigure), quantum);
            m.run_until(us(1_000)).expect("it runs");
            assert_eq!(peek(&m, PHASE), 1);
            port.feed(&MESSAGE);
            wr(&m, GO, 1);
            let end = 1_000 + 8 * FRAME_US;
            match slice_us {
                Some(slice) => {
                    for at in (1_000 + slice..=end).step_by(slice as usize) {
                        m.run_until(us(at)).expect("it runs");
                    }
                    m.run_until(us(end)).expect("it runs");
                }
                None => m.run_until(us(end)).expect("it runs"),
            }
            assert_eq!(log(&m), MESSAGE, "{quantum} µs quantum, {slice_us:?}");
            (m.state_hash().expect("a hash"), port.drain())
        };
        let whole = run(None);
        assert_eq!(whole.1, [0x55]);
        assert_eq!(run(Some(50)), whole, "{quantum} µs quantum: 50 µs slices");
        assert_eq!(run(Some(700)), whole, "{quantum} µs quantum: 700 µs slices");
        assert_eq!(run(None), whole, "{quantum} µs quantum: a second run");
    }
}
