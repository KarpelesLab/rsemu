//! When an `st.i2c` (the v1 block) START and address byte end on the
//! STM32F407 board, measured by the firmware itself, with the board driven
//! from outside the way an embedder drives it: short `run_for` slices at a
//! five-microsecond quantum.
//!
//! The lazily-advanced I2C controller has to place a guest write at the
//! instruction that made it. On a crystal the core shares with another
//! runnable — `st.dma` as soon as one of its streams is enabled — the
//! scheduler gives no device a live view of the core's position
//! (`Scheduler::arm_live_cursors`, *Not on a shared crystal*), so a device
//! that does not ask (`LazyHandle::writer_tick`) takes the write where the
//! round began, and every SCL edge after it is placed from there. Nor will
//! the scheduler end a round at an edge such a device arms
//! (`LazySlot::places_writes_for`), so a millisecond quantum did not finish
//! a single transfer.
//!
//! The firmware stamps `DWT_CYCCNT` after the store to `CR1` that asks for
//! a START and after the read of `SR1` that finds `SB`, and again after the
//! store of the address to `DR` and the read that finds `AF`, and keeps both
//! differences for every transfer. Nothing here programs RCC, so the core
//! and `I2C1` run where the part comes out of reset: on the 16 MHz HSI with
//! every prescaler at /1 (RM0090 §7.2), one `PCLK1` tick a core clock.
#![cfg(feature = "machine-stm32f407")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32f407";

const RCC_AHB1ENR: u64 = 0x4002_3830;
const RCC_APB1ENR: u64 = 0x4002_3840;
const DMA1: u64 = 0x4002_6000;
const I2C1: u64 = 0x4000_5400;
const I2C_CR2: u64 = 0x04;
const I2C_CCR: u64 = 0x1c;
/// Where the firmware keeps its count, and after it two latencies a transfer.
const RESULT: u64 = 0x2000_0100;

/// Core clocks a second.
const HZ: u64 = 16_000_000;
/// Core clocks a `PCLK1` tick.
const PER_TICK: u64 = 1;
/// How long each run lasts, in microseconds.
const US: u64 = 2_000;

/// Ask for a START, wait for `SB`, send the address 0x10 — which nothing on
/// the board's bus answers — wait for `AF`, clear it, STOP, wait for `MSL` to
/// fall, again:
///
/// ```text
/// 08: 4c15       ldr   r4, =0x40005400   @ I2C1
/// 0a: 4e16       ldr   r6, =0x20000100   @ RESULT
/// 0c: 4f16       ldr   r7, =0xe0001004   @ DWT_CYCCNT
/// 0e: 4817       ldr   r0, =0xe000edfc   @ DEMCR
/// 10: f04f 7180  mov.w r1, #0x01000000   @ TRCENA
/// 14: 6001       str   r1, [r0]
/// 16: 2101       movs  r1, #1
/// 18: f847 1c04  str.w r1, [r7, #-4]     @ DWT_CTRL.CYCCNTENA
/// 1c: 2500       movs  r5, #0
/// 1e: f240 1001 next: movw r0, #0x101    @ PE | START
/// 22: 6020       str   r0, [r4]          @ CR1
/// 24: 6839       ldr   r1, [r7]
/// 26: 6960 w1:   ldr   r0, [r4, #0x14]   @ SR1
/// 28: 07c0       lsls  r0, r0, #31       @ SB into N
/// 2a: d5fc       bpl   w1
/// 2c: 6838       ldr   r0, [r7]
/// 2e: 1a42       subs  r2, r0, r1        @ the START's latency
/// 30: 2020       movs  r0, #0x20         @ 0x10, write
/// 32: 6120       str   r0, [r4, #0x10]   @ DR (SR1 was just read: EV5)
/// 34: 6839       ldr   r1, [r7]
/// 36: 6960 w2:   ldr   r0, [r4, #0x14]   @ SR1
/// 38: 0540       lsls  r0, r0, #21       @ AF into N
/// 3a: d5fc       bpl   w2
/// 3c: 6838       ldr   r0, [r7]
/// 3e: 1a43       subs  r3, r0, r1        @ the address byte's latency
/// 40: 2000       movs  r0, #0
/// 42: 6160       str   r0, [r4, #0x14]   @ SR1: AF cleared
/// 44: f240 2001  movw  r0, #0x201        @ PE | STOP
/// 48: 6020       str   r0, [r4]
/// 4a: 69a0 w3:   ldr   r0, [r4, #0x18]   @ SR2
/// 4c: 07c0       lsls  r0, r0, #31       @ MSL into N
/// 4e: d4fc       bmi   w3
/// 50: 00e9       lsls  r1, r5, #3
/// 52: 1989       adds  r1, r1, r6
/// 54: 608a       str   r2, [r1, #8]      @ RESULT + 8 + 8n
/// 56: 60cb       str   r3, [r1, #12]     @ RESULT + 12 + 8n
/// 58: 3501       adds  r5, #1
/// 5a: 6035       str   r5, [r6]          @ RESULT: transfers finished
/// 5c: e7df       b     next
/// ```
fn firmware() -> Vec<u8> {
    let mut image: Vec<u8> = vec![0x00, 0x00, 0x02, 0x20, 0x09, 0x00, 0x00, 0x08];
    for half in [
        0x4c15_u16, 0x4e16, 0x4f16, 0x4817, 0xf04f, 0x7180, 0x6001, 0x2101, 0xf847, 0x1c04, 0x2500,
        0xf240, 0x1001, 0x6020, 0x6839, 0x6960, 0x07c0, 0xd5fc, 0x6838, 0x1a42, 0x2020, 0x6120,
        0x6839, 0x6960, 0x0540, 0xd5fc, 0x6838, 0x1a43, 0x2000, 0x6160, 0xf240, 0x2001, 0x6020,
        0x69a0, 0x07c0, 0xd4fc, 0x00e9, 0x1989, 0x608a, 0x60cb, 0x3501, 0x6035, 0xe7df, 0x0000,
    ] {
        image.extend_from_slice(&half.to_le_bytes());
    }
    for word in [I2C1 as u32, RESULT as u32, 0xe000_1004, 0xe000_edfc] {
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

/// The board with rounds of `quantum_ns`, I2C1 enabled in standard mode with
/// `CCR` = `ccr`, and — if `dma` — a DMA stream enabled and waiting for a
/// request that never comes.
fn boot(quantum_ns: u64, dma: bool, ccr: u64) -> Machine {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", firmware());
    options.realize.scheduler.quantum = GlobalTime::from_nanos(quantum_ns);
    let registry = catalog::registry().expect("a registry");
    let m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    if dma {
        // DMA1 stream 0, channel 0, peripheral-to-memory, circular.
        const S0CR: u64 = DMA1 + 0x10;
        wr(&m, RCC_AHB1ENR, rd(&m, RCC_AHB1ENR) | 1 << 21);
        wr(&m, S0CR + 0x08, I2C1 + 0x10);
        wr(&m, S0CR + 0x0C, 0x2000_1000);
        wr(&m, S0CR + 0x04, 8);
        wr(&m, S0CR, 1 << 10 | 1 << 8 | 1);
    }
    wr(&m, RCC_APB1ENR, rd(&m, RCC_APB1ENR) | 1 << 21);
    wr(&m, I2C1 + I2C_CR2, 16); // FREQ: APB1 out of reset, 16 MHz
    wr(&m, I2C1 + I2C_CCR, ccr); // F/S = 0: standard mode
    wr(&m, I2C1, 1); // CR1.PE
    m
}

/// Bring the board to [`US`] from reset: in one call, or as an embedder does,
/// in `run_for` slices of `slice_ns` and a last call that lands on the
/// deadline.
fn drive(m: &mut Machine, slice_ns: Option<u64>) {
    let end = GlobalTime::from_nanos(US * 1_000);
    if let Some(slice) = slice_ns {
        for _ in 0..US * 1_000 / slice {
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
        US * HZ / 1_000_000,
        "the core is at 16 MHz and at the deadline"
    );
}

/// Each transfer's START and address-byte latencies, in core clocks.
fn record(m: &Machine) -> Vec<(u64, u64)> {
    (0..rd(m, RESULT))
        .map(|i| (rd(m, RESULT + 8 + 8 * i), rd(m, RESULT + 12 + 8 * i)))
        .collect()
}

/// A START and an address byte take their SCL half periods from the store
/// that asked for them, at any quantum and with a DMA stream enabled.
///
/// In standard mode a half period is `CCR` ticks of `PCLK1` — "Thigh = Tlow =
/// CCR × TPCLK1" (RM0090 §25.6.8, `I2C_CCR`; the manual is not among the
/// local extracts, and this is the formula `src/dev/stm32/i2c.rs` and
/// `tests/stm32f407_i2c.rs` quote). The controller charges a START four half
/// periods and a byte with its acknowledge eighteen (`bus::i2c`,
/// `START_HALF_PERIODS` and `BYTE_HALF_PERIODS`, after UM10204 §3.1.4–§3.1.6),
/// so `SB` follows the store to `CR1` by `4 × CCR` `PCLK1` ticks and `AF`
/// the store to `DR` by `18 × CCR`. What the firmware measures adds its own
/// few clocks of polling, each read of `SR1` held for its APB transfer
/// behind the bridge — so each latency is within
/// `[bus - 4, bus + 12)`, and every transfer of every run must report the
/// same sequence as the reference: a one-millisecond quantum run in one call
/// with the DMA idle, where the core is alone on its crystal and catch-up
/// follows it.
///
/// Before the controller placed a write at its writer — on the board's old
/// fixed 168 MHz tree, `PCLK1` at 42 MHz — the runs with a DMA stream
/// enabled read: at a millisecond quantum, not one transfer in two
/// milliseconds; at five microseconds, 133 transfers at either `CCR`, every
/// START taking 822 or 828 core clocks — a SCL edge per round — and at
/// `CCR` = 20 every address byte 1 434, less than the 1 440 its bits take.
#[test]
fn an_i2c_start_and_address_take_their_bit_times_whatever_the_quantum() {
    for (ccr, transfers) in [(10, 110), (20, 59)] {
        let start = 4 * ccr * PER_TICK;
        let byte = 18 * ccr * PER_TICK;
        let mut reference = boot(1_000_000, false, ccr);
        drive(&mut reference, None);
        let expected = record(&reference);
        assert_eq!(expected.len(), transfers, "reference transfers, CCR {ccr}");
        for (i, &(s, b)) in expected.iter().enumerate() {
            assert!(
                (start - 4..start + 12).contains(&s),
                "reference START {i} took {s} core clocks, CCR {ccr}"
            );
            assert!(
                (byte - 4..byte + 12).contains(&b),
                "reference address byte {i} took {b} core clocks, CCR {ccr}"
            );
        }
        for (quantum, slice, dma) in [
            (1_000_000, None, true),
            (5_000, Some(5_000), false),
            (5_000, Some(5_000), true),
            (5_000, Some(20_000), false),
            (5_000, Some(20_000), true),
        ] {
            let what = format!(
                "CCR {ccr}, quantum {quantum} ns, slices {slice:?}, DMA stream enabled: {dma}"
            );
            let mut m = boot(quantum, dma, ccr);
            drive(&mut m, slice);
            let got = record(&m);
            assert_eq!(got.len(), transfers, "transfers: {what}");
            if let Some(bad) = got.iter().zip(&expected).position(|(g, e)| g != e) {
                panic!(
                    "transfer {bad} took {:?} core clocks (START, address), not {:?}: {what}",
                    got[bad], expected[bad]
                );
            }
        }
    }
}
