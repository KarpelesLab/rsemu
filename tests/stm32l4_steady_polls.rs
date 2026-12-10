//! A driver's status poll on an STM32L4 is skipped, and the skip ends where
//! spinning would have (#87).
//!
//! Three loops a firmware spends its waits in, each on the `stm32l476` board
//! with idle skipping off and on, run in step:
//!
//! * `RNG_SR.DRDY`, twenty words drawn one after another;
//! * `SPI_SR.BSY` after each frame written to a master's `DR`;
//! * a `timing = "brr"` USART's `ISR`: `TXE` before each byte sent, `TC`
//!   after the last, and `RXNE` for each byte the host sent — every one of
//!   them a wait on a frame in flight.
//!
//! Each status register reads the same until the device's own next event — a
//! word ready, a frame ended — which the device publishes, so a skip stops
//! short of it. After every slice the two machines must agree on the core's
//! cycle count and program counter and on the whole-machine state hash; the
//! skipping one must have skipped while the firmware was still waiting.
//!
//! Every case runs twice more with a DMA channel enabled. An enabled channel
//! is a second runnable on the core's crystal, which takes the core's live
//! view of its devices away (`Scheduler::arm_live_cursors`): the SPI and the
//! USART then apply an access where the reader stands, and a skip is bounded
//! through the read view they ask for instead.
//!
//! The firmware is the operation interpreter `tests/stm32l4_usart_brr.rs`
//! uses — twelve instructions and a script — so each case reads as the
//! register accesses it makes. Register addresses and bits from ST RM0351
//! Rev 11 (the RCC, DMA, RNG, SPI and USART chapters). No
//! emulator source of any licence was consulted.

#![cfg(feature = "machine-stm32l476")]

use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::arm::v7m::{ArmV7m, Engine};
use rsemu::host::chardev::{CharPort, ports};
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32l476";

/// The engines every case runs: the interpreter, and the translated ones the
/// build has, each held to the interpreter's hash after every slice.
#[cfg(all(feature = "cpu-arm-v7m-lift", feature = "jit"))]
const ENGINES: &[Engine] = &[Engine::Interp, Engine::Jit, Engine::JitHost];
#[cfg(not(all(feature = "cpu-arm-v7m-lift", feature = "jit")))]
const ENGINES: &[Engine] = &[Engine::Interp];

const RCC_AHB1ENR: u32 = 0x4002_1048;
const RCC_AHB2ENR: u32 = 0x4002_104c;
const RCC_APB2ENR: u32 = 0x4002_1060;
/// `DMA1EN`, with `FLASHEN` (bit 8), which `AHB1ENR` resets with.
const AHB1ENR_DMA1: u32 = 0x101;
const AHB2ENR_RNG: u32 = 1 << 18;
const APB2ENR_SPI1: u32 = 1 << 12;
const APB2ENR_USART1: u32 = 1 << 14;

const DMA1_CCR1: u32 = 0x4002_0008;
const DMA1_CNDTR1: u32 = 0x4002_000c;
const DMA1_CPAR1: u32 = 0x4002_0010;
const DMA1_CMAR1: u32 = 0x4002_0014;

const RNG_CR: u32 = 0x5006_0800;
const RNG_SR: u32 = 0x5006_0804;
const RNG_DR: u32 = 0x5006_0808;
const RNGEN: u32 = 1 << 2;
const DRDY: u32 = 1 << 0;

const SPI1_CR1: u32 = 0x4001_3000;
const SPI1_CR2: u32 = 0x4001_3004;
const SPI1_SR: u32 = 0x4001_3008;
const SPI1_DR: u32 = 0x4001_300c;
/// `SPE`, `SSM`, `SSI`, `MSTR` and `BR` = 7, `fPCLK / 256`: an eight-bit
/// frame is 2048 core cycles.
const SPI_CR1_ON: u32 = (1 << 6) | (1 << 9) | (1 << 8) | (1 << 2) | (7 << 3);
/// `DS` = 8 bits, `FRXTH`.
const SPI_CR2_8BIT: u32 = 0x1700;
const BSY: u32 = 1 << 7;

const USART1_CR1: u32 = 0x4001_3800;
const USART1_BRR: u32 = 0x4001_380c;
const USART1_ISR: u32 = 0x4001_381c;
const USART1_RDR: u32 = 0x4001_3824;
const USART1_TDR: u32 = 0x4001_3828;
/// `UE`, `RE`, `TE`.
const USART_CR1_ON: u32 = 0xd;
/// 9 600 baud off the reset 4 MHz `PCLK2`: a ten-bit frame is 4 160 cycles.
const USART_BRR: u32 = 416;
const RXNE: u32 = 1 << 5;
const TC: u32 = 1 << 6;
const TXE: u32 = 1 << 7;

/// SRAM1: how many bytes the firmware has logged, where it has got to, and
/// the bytes.
const COUNT: u32 = 0x2000_0100;
const PHASE: u32 = 0x2000_0104;
const LOG: u64 = 0x2000_0110;
/// Where the script says it has finished.
const DONE: u32 = 9;

/// The board file's RNG and USART1, and what this test puts in their place:
/// an RNG whose words take long enough to wait for at 4 MHz, and a USART
/// whose frames take the time `BRR` says.
const STOCK_RNG: &str = r#"object rng  "st.rng"  { clock = hse * 8000000 / hse-hz, seed = seed }"#;
const SLOW_RNG: &str =
    r#"object rng  "st.rng"  { clock = hse * 8000000 / hse-hz, seed = seed, latency = 8000 }"#;
const STOCK_USART: &str =
    r#"object usart1  "st.usart" { clock = uartclk, variant = "f7", port = "usart1" }"#;
const TIMED_USART: &str =
    r#"object usart1  "st.usart" { clock = pclk2, variant = "f7", port = "se", timing = "brr" }"#;

/// What the host sends the USART before the firmware starts.
const MESSAGE: [u8; 3] = [0x3b, 0x11, 0x22];

/// The vector table and the interpreter of `tests/stm32l4_usart_brr.rs`:
/// three words an operation — 1 store, 2 poll until a bit of the value is
/// set, 3 load and log the low byte, 5 poll until the value's bits are
/// clear, 0 stop.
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

    fn until_set(&mut self, addr: u32, mask: u32) -> &mut Script {
        self.op(2, addr, mask)
    }

    fn take(&mut self, addr: u32) -> &mut Script {
        self.op(3, addr, 0)
    }

    fn until_clear(&mut self, addr: u32, mask: u32) -> &mut Script {
        self.op(5, addr, mask)
    }

    fn image(&self) -> Vec<u8> {
        let mut image = INTERPRETER.to_vec();
        image.extend_from_slice(&self.0);
        image.extend_from_slice(&[0; 12]);
        image
    }
}

/// Which wait the firmware is made of.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Wait {
    Rng,
    Spi,
    Usart,
}

fn firmware(wait: Wait, dma: bool) -> Script {
    let mut s = Script::default();
    if dma {
        // A channel that is enabled and never requested: a second runnable
        // on the core's crystal for the rest of the run.
        s.write(RCC_AHB1ENR, AHB1ENR_DMA1)
            .write(DMA1_CNDTR1, 1)
            .write(DMA1_CPAR1, 0x4000_0024)
            .write(DMA1_CMAR1, 0x2000_1000)
            .write(DMA1_CCR1, 1);
    }
    match wait {
        Wait::Rng => {
            s.write(RCC_AHB2ENR, AHB2ENR_RNG).write(RNG_CR, RNGEN);
            for _ in 0..20 {
                s.until_set(RNG_SR, DRDY).take(RNG_DR);
            }
        }
        Wait::Spi => {
            s.write(RCC_APB2ENR, APB2ENR_SPI1)
                .write(SPI1_CR2, SPI_CR2_8BIT)
                .write(SPI1_CR1, SPI_CR1_ON);
            for _ in 0..10 {
                s.write(SPI1_DR, 0xa5).until_clear(SPI1_SR, BSY);
            }
        }
        Wait::Usart => {
            s.write(RCC_APB2ENR, APB2ENR_USART1)
                .write(USART1_BRR, USART_BRR)
                .write(USART1_CR1, USART_CR1_ON);
            for byte in 0x41..0x45 {
                s.until_set(USART1_ISR, TXE).write(USART1_TDR, byte);
            }
            s.until_set(USART1_ISR, TC);
            for _ in MESSAGE {
                s.until_set(USART1_ISR, RXNE).take(USART1_RDR);
            }
        }
    }
    s.write(PHASE, DONE);
    s
}

struct Board {
    machine: Machine,
    cpu: Arc<ArmV7m>,
    port: Arc<CharPort>,
}

fn boot(wait: Wait, dma: bool, skip: bool, engine: Engine) -> Board {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let source = entry
        .source
        .replace(STOCK_RNG, SLOW_RNG)
        .replace(STOCK_USART, TIMED_USART);
    assert!(
        source.contains(SLOW_RNG) && source.contains(TIMED_USART),
        "the board file's RNG and USART1 lines"
    );
    let cores: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.bindings.replace("cpu.arm.v7m", move |props| {
        let cpu = Arc::new(ArmV7m::from_props(props)?.with_engine(engine));
        cpu.set_idle_skip(skip);
        kept.push(&cpu);
        Ok(cpu)
    });
    options
        .realize
        .media
        .insert("firmware", firmware(wait, dma).image());
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(entry.name, &source, &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    let port = ports::open(&options.realize.hosts, "se").expect("USART1 opened it");
    if wait == Wait::Usart {
        assert_eq!(port.feed(&MESSAGE), MESSAGE.len());
    }
    let cpu = cores.all().pop().expect("one core");
    Board { machine, cpu, port }
}

fn peek(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("peek {addr:#x}: {e:?}"))
}

/// Slice lengths in nanoseconds: none a multiple of another or of the
/// scheduler's round, so the machines are compared at every sort of place.
const SLICE_NS: [u64; 4] = [271_000, 1_000, 733_000, 97_300];

/// Run `wait` with skipping off and on, in step, to the end of its script;
/// return the skipping machine's log and its skips made while waiting.
fn agree(wait: Wait, dma: bool) -> (Vec<u8>, u64) {
    let case = format!("{wait:?}, dma {dma}");
    let mut off = boot(wait, dma, false, Engine::Interp);
    let mut on = boot(wait, dma, true, Engine::Interp);
    // The translated engines, skipping off and on, held to the interpreter.
    let mut others: Vec<(Engine, bool, Board)> = ENGINES[1..]
        .iter()
        .flat_map(|&e| {
            [
                (e, false, boot(wait, dma, false, e)),
                (e, true, boot(wait, dma, true, e)),
            ]
        })
        .collect();
    let mut waiting_skips = 0;
    for n in 0.. {
        assert!(n < 400, "{case}: the script did not finish");
        let slice = GlobalTime::from_nanos(SLICE_NS[n % SLICE_NS.len()]);
        for b in [&mut off, &mut on]
            .into_iter()
            .chain(others.iter_mut().map(|(_, _, b)| b))
        {
            b.machine.run_for(slice).expect("it runs");
        }
        for (engine, skip, b) in &others {
            assert_eq!(
                (off.cpu.cycles(), off.cpu.pc()),
                (b.cpu.cycles(), b.cpu.pc()),
                "{case}: (cycles, pc) after slice {n}, interp and {engine:?} skip {skip}"
            );
            assert_eq!(
                off.machine.state_hash().expect("deterministic"),
                b.machine.state_hash().expect("deterministic"),
                "{case}: the state hash after slice {n}, interp and {engine:?} skip {skip}"
            );
            if *skip {
                assert_eq!(
                    on.cpu.idle_stats().0,
                    b.cpu.idle_stats().0,
                    "{case}: {engine:?} skipped a different number of times"
                );
            }
        }
        assert_eq!(
            (off.cpu.cycles(), off.cpu.pc()),
            (on.cpu.cycles(), on.cpu.pc()),
            "{case}: (cycles, pc) after slice {n}, off and on"
        );
        assert_eq!(
            off.machine.state_hash().expect("deterministic"),
            on.machine.state_hash().expect("deterministic"),
            "{case}: the state hash after slice {n}"
        );
        if peek(&on.machine, u64::from(PHASE)) == u64::from(DONE) {
            break;
        }
        waiting_skips = on.cpu.idle_stats().0;
    }
    assert_eq!(off.cpu.idle_stats().0, 0, "skipping is off");
    let got = on.port.drain();
    assert_eq!(off.port.drain(), got, "{case}: what the host got");
    for (engine, skip, b) in &others {
        assert_eq!(
            b.port.drain(),
            got,
            "{case}: what the host got, {engine:?} skip {skip}"
        );
    }
    let logged = (0..peek(&on.machine, u64::from(COUNT)))
        .map(|i| {
            on.machine
                .space("mem")
                .expect("mem")
                .read(LOG + i, Width::U8, MemAttrs::DEBUG)
                .expect("SRAM1") as u8
        })
        .collect();
    (logged, waiting_skips)
}

#[test]
fn an_rng_poll_is_skipped_to_the_word() {
    for dma in [false, true] {
        let (log, skips) = agree(Wait::Rng, dma);
        assert_eq!(log.len(), 20, "dma {dma}");
        assert!(skips > 0, "dma {dma}: no skips while waiting");
    }
}

#[test]
fn an_spi_poll_is_skipped_to_the_end_of_the_frame() {
    for dma in [false, true] {
        let (_, skips) = agree(Wait::Spi, dma);
        assert!(skips > 0, "dma {dma}: no skips while waiting");
    }
}

#[test]
fn a_timed_usart_poll_is_skipped_to_the_end_of_the_frame() {
    for dma in [false, true] {
        let (log, skips) = agree(Wait::Usart, dma);
        assert_eq!(log, MESSAGE, "dma {dma}");
        assert!(skips > 0, "dma {dma}: no skips while waiting");
    }
}

/// Host time to the end of each script, skipping off and on.
///
/// ```text
/// cargo test --release --test stm32l4_steady_polls -- --ignored --nocapture
/// ```
#[test]
#[ignore = "a measurement, not a check"]
fn poll_wall_time() {
    for wait in [Wait::Rng, Wait::Spi, Wait::Usart] {
        for dma in [false, true] {
            for skip in [false, true] {
                let mut b = boot(wait, dma, skip, Engine::Interp);
                let start = std::time::Instant::now();
                let mut n = 0;
                while peek(&b.machine, u64::from(PHASE)) != u64::from(DONE) {
                    b.machine
                        .run_for(GlobalTime::from_nanos(100_000))
                        .expect("it runs");
                    n += 1;
                    assert!(n < 100_000, "{wait:?}: the script did not finish");
                }
                let wall = start.elapsed().as_secs_f64() * 1e6;
                let guest = b.machine.now().as_nanos() as f64 / 1e3;
                println!(
                    "{wait:?}, dma {dma}, skip {skip}: {wall:.0} µs of host time for {guest:.0} µs \
                     of guest time, {} skips",
                    b.cpu.idle_stats().0
                );
            }
        }
    }
}
