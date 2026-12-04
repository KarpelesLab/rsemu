//! When an `st.i2c-v2` transfer ends on the STM32L476 board, measured by the
//! firmware itself, with the board driven from outside the way an embedder
//! drives it: short `run_for` slices at a five-microsecond quantum.
//!
//! The lazily-advanced I2C controller has to place a guest write at the
//! instruction that made it. On a crystal the core shares with another
//! runnable — `st.dma` as soon as one of its channels is enabled — the
//! scheduler gives no device a live view of the core's position
//! (`Scheduler::arm_live_cursors`, *Not on a shared crystal*), so a device
//! that does not ask (`LazyHandle::writer_tick`) takes the write where the
//! round began, and every SCL edge after it is early by however far into the
//! round the core had got. Nor will the scheduler end a round at an edge
//! such a device arms (`LazySlot::places_writes_for`), so at a millisecond
//! quantum an address phase took a whole round per edge.
//!
//! The firmware stamps `DWT_CYCCNT` after the store to `I2C_CR2` that starts
//! a transfer and again after the read of `I2C_ISR` that finds `STOPF`, and
//! keeps every difference. Those are core clocks, and with every prescaler at
//! one, `PCLK1` ticks too: the board runs the MSI at 48 MHz (range 11).
#![cfg(feature = "machine-stm32l476")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32l476";

const RCC: u64 = 0x4002_1000;
const RCC_AHB1ENR: u64 = RCC + 0x48;
const RCC_APB1ENR1: u64 = RCC + 0x58;
const DMA1: u64 = 0x4002_0000;
const I2C1: u64 = 0x4000_5400;
const I2C_TIMINGR: u64 = 0x10;
/// Where the firmware keeps its count, and after it, one latency a transfer.
const RESULT: u64 = 0x2000_0100;

/// Core clocks a second, once [`boot`] has moved the MSI.
const HZ: u64 = 48_000_000;
/// How long each run lasts.
const MS: u64 = 2;
/// `I2C_CR2`: `SADD` = 0x50 << 1, `NBYTES` = 1, `AUTOEND`, `START` (RM0351
/// §39.9.2). Nothing on the board's I2C1 answers 0x50.
const CR2: u32 = 0x0201_20a0;

/// Write `I2C_CR2` to start a transfer to an address nobody answers, wait for
/// `STOPF`, keep how many core clocks that took, clear the flags, again:
///
/// ```text
/// 08: 4c0d       ldr   r4, =0x40005400   @ I2C1
/// 0a: 4e0e       ldr   r6, =0x20000100   @ RESULT
/// 0c: 4b0e       ldr   r3, =CR2
/// 0e: 4f0f       ldr   r7, =0xe0001004   @ DWT_CYCCNT
/// 10: 480f       ldr   r0, =0xe000edfc   @ DEMCR
/// 12: f04f 7180  mov.w r1, #0x01000000   @ TRCENA
/// 16: 6001       str   r1, [r0]
/// 18: 2101       movs  r1, #1
/// 1a: f847 1c04  str.w r1, [r7, #-4]     @ DWT_CTRL.CYCCNTENA
/// 1e: 2230       movs  r2, #0x30         @ ICR: STOPCF | NACKCF
/// 20: 2500       movs  r5, #0
/// 22: 6063 next: str   r3, [r4, #4]      @ CR2: the transfer starts here
/// 24: 6839       ldr   r1, [r7]          @ first stamp
/// 26: 69a0 wait: ldr   r0, [r4, #0x18]   @ ISR
/// 28: 0680       lsls  r0, r0, #26       @ STOPF into N
/// 2a: d5fc       bpl   wait
/// 2c: 6838       ldr   r0, [r7]          @ second stamp
/// 2e: 1a40       subs  r0, r0, r1
/// 30: 61e2       str   r2, [r4, #0x1c]   @ ICR
/// 32: 00a9       lsls  r1, r5, #2
/// 34: 1989       adds  r1, r1, r6
/// 36: 6088       str   r0, [r1, #8]      @ RESULT + 8 + 4n: this latency
/// 38: 3501       adds  r5, #1
/// 3a: 6035       str   r5, [r6]          @ RESULT: transfers finished
/// 3c: e7f1       b     next
/// ```
fn firmware() -> Vec<u8> {
    let mut image: Vec<u8> = vec![0x00, 0x80, 0x01, 0x20, 0x09, 0x00, 0x00, 0x08];
    for half in [
        0x4c0d_u16, 0x4e0e, 0x4b0e, 0x4f0f, 0x480f, 0xf04f, 0x7180, 0x6001, 0x2101, 0xf847, 0x1c04,
        0x2230, 0x2500, 0x6063, 0x6839, 0x69a0, 0x0680, 0xd5fc, 0x6838, 0x1a40, 0x61e2, 0x00a9,
        0x1989, 0x6088, 0x3501, 0x6035, 0xe7f1, 0x0000,
    ] {
        image.extend_from_slice(&half.to_le_bytes());
    }
    for word in [I2C1 as u32, RESULT as u32, CR2, 0xe000_1004, 0xe000_edfc] {
        image.extend_from_slice(&word.to_le_bytes());
    }
    image
}

/// A debug read: looking at the result must not move the device looked at.
fn rd(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}"))
}

fn wr(m: &Machine, addr: u64, value: u64) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U32, value, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("write {addr:#x}: {e:?}"));
}

/// The board at 48 MHz with rounds of `quantum_ns`, I2C1 enabled with SCL
/// half periods of `half` `PCLK1` ticks, and — if `dma` — a DMA channel
/// enabled and waiting for a request that never comes.
fn boot(quantum_ns: u64, dma: bool, half: u64) -> Machine {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", firmware());
    options.realize.scheduler.quantum = GlobalTime::from_nanos(quantum_ns);
    let registry = catalog::registry().expect("a registry");
    let m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    // RCC_CR: MSIRANGE = 11 and MSIRGSEL (RM0351 §6.4.1).
    wr(&m, RCC, rd(&m, RCC) & !0xf0 | 0xb0 | 1 << 3);
    if dma {
        // DMA1 channel 6, peripheral-to-memory, circular, listening to a
        // request line nothing raises.
        const CCR6: u64 = DMA1 + 0x08 + 0x14 * 5;
        wr(&m, RCC_AHB1ENR, rd(&m, RCC_AHB1ENR) | 1);
        wr(&m, CCR6 + 0x08, 0x4000_4424);
        wr(&m, CCR6 + 0x0C, 0x2000_1000);
        wr(&m, CCR6 + 0x04, 8);
        wr(&m, CCR6, 1 << 7 | 1 << 5 | 1);
    }
    wr(&m, RCC_APB1ENR1, rd(&m, RCC_APB1ENR1) | 1 << 21);
    // PRESC = 0, SCLH = SCLL = half - 1: "tSCLH = (SCLH + 1) x tPRESC",
    // "tSCLL = (SCLL + 1) x tPRESC" (RM0351 §39.9.5).
    wr(&m, I2C1 + I2C_TIMINGR, (half - 1) << 8 | (half - 1));
    wr(&m, I2C1, 1); // CR1.PE
    m
}

/// Bring the board to `MS` milliseconds from reset: in one call, or as an
/// embedder does, in `run_for` slices of `slice_ns` and a last call that
/// lands on the deadline.
fn drive(m: &mut Machine, slice_ns: Option<u64>) {
    let end = GlobalTime::from_nanos(MS * 1_000_000);
    if let Some(slice) = slice_ns {
        for _ in 0..MS * 1_000_000 / slice {
            m.run_for(GlobalTime::from_nanos(slice)).expect("it runs");
        }
    }
    m.run_until(end).expect("it runs");
    let cpu = m
        .device("cpu")
        .and_then(|d| d.domain())
        .expect("the core has a clock domain");
    assert_eq!(
        m.clocks().ticks(cpu).expect("a tick count"),
        MS * HZ / 1_000,
        "the core is at 48 MHz and at the deadline"
    );
}

/// How many transfers the firmware finished, and each one's latency.
fn record(m: &Machine) -> (u64, Vec<u64>) {
    let n = rd(m, RESULT);
    (n, (0..n).map(|i| rd(m, RESULT + 8 + 4 * i)).collect())
}

/// A transfer to an absent address takes its 24 SCL half periods from the
/// store that started it, at any quantum and with a DMA channel enabled.
///
/// The transfer is a START, the address byte with its acknowledge bit — which
/// nobody drives, so it reads as a NACK — and the STOP: "When a NACK is
/// received, the TXIS flag is not set and a STOP condition is automatically
/// sent. The NACKF flag of the I2C_ISR register is set" (RM0351 §39.4.9). The
/// controller charges a START four half periods, a byte eighteen (nine bit
/// slots) and a STOP two (`bus::i2c`, `START_HALF_PERIODS` and its
/// neighbours, after UM10204 §3.1.4–§3.1.6), so with SCLL = SCLH the bus
/// costs 24 half periods: 480 ticks at a half period of 20, 960 at 40. The
/// firmware sees six of its own core clocks on top of that at both rates,
/// and spends nineteen more on its bookkeeping, so 96 000 ticks hold 190
/// transfers of 505 and 97 of 985.
///
/// Every transfer of every run must report exactly that. The reference is a
/// one-millisecond quantum run in one call with the DMA idle, where the core
/// is alone on its crystal and catch-up follows it.
///
/// Before the controller placed a write at its writer, the runs with a DMA
/// channel enabled read: at a millisecond quantum, one transfer of 47 982
/// clocks — an edge per round — and at five microseconds, 199 and 99
/// transfers whose latencies alternated 462/468 and 942/948, a STOPF seen
/// before the bus could have carried the address.
#[test]
fn an_i2c_transfer_takes_its_bit_times_from_the_write_whatever_the_quantum() {
    for (half, transfers) in [(20, 190), (40, 97)] {
        let latency = 24 * half + 6;
        let mut reference = boot(1_000_000, false, half);
        drive(&mut reference, None);
        let (n, latencies) = record(&reference);
        assert_eq!(n, transfers, "reference transfers, half period {half}");
        assert!(
            latencies.iter().all(|&l| l == latency),
            "reference latencies, half period {half}: {latencies:?}"
        );
        for (quantum, slice, dma) in [
            (1_000_000, None, true),
            (5_000, Some(5_000), false),
            (5_000, Some(5_000), true),
            (5_000, Some(20_000), false),
            (5_000, Some(20_000), true),
        ] {
            let what = format!(
                "half period {half}, quantum {quantum} ns, slices {slice:?}, DMA channel enabled: {dma}"
            );
            let mut m = boot(quantum, dma, half);
            drive(&mut m, slice);
            let (got_n, got) = record(&m);
            assert_eq!(got_n, transfers, "transfers: {what}");
            if let Some(bad) = got.iter().position(|&l| l != latency) {
                panic!(
                    "transfer {bad} took {} core clocks, not {latency}: {what}",
                    got[bad]
                );
            }
        }
    }
}
