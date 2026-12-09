//! What a scheduler round costs on an `stm32h753` that keeps SPI4, DMA1, a
//! timer interrupt and an I²C v2 transfer running while its core computes
//! (#219).
//!
//! The board is the catalog part with SPI4 on its `wired` link to a
//! W25Q-class NOR whose chip select is a GPIO (PE11), and an AT24C EEPROM on
//! I2C2's two nets. The firmware (GNU as `-mcpu=cortex-m7 -mthumb`, linked at
//! `0x0800_0000`) loops for ever:
//!
//! * PE11 low; DMA1 stream 0 (DMAMUX1 channel 0 = `spi4_rx_dma`, request 83)
//!   and stream 1 (channel 1 = `spi4_tx_dma`, 84) armed for 64 bytes each;
//!   `TSIZE` = 64, `RXDMAEN`/`TXDMAEN`, `SPE`, `CSTART` — a `03h` read of the
//!   NOR's first 60 bytes;
//! * a 40-iteration arithmetic loop between polls of `SR`, until `EOT`;
//! * `EOTC`/`TXTFC`, `SPE` off, the DMA enables off, PE11 high;
//! * on I2C2: `RXDR` drained when `RXNE`, and a four-byte read of address
//!   `0x50` (`AUTOEND`) started when the bus is not busy;
//! * a pass counter at `0x2000_0000`.
//!
//! TIM2 raises its update interrupt at 10 kHz (`ARR` = 6399 at 64 MHz); the
//! handler clears `SR` and counts at `0x2000_0004`. Received I²C bytes are
//! counted at `0x2000_0008`.
//!
//! ```text
//! reset @ 0x300:  RCC AHB1ENR |= DMA1EN|DMA2EN; AHB4ENR |= GPIOEEN;
//!                 APB1LENR |= TIM2EN|I2C2EN; APB2ENR |= SPI4EN
//!                 GPIOE MODER = 0xff7fffff; BSRR = 1<<11
//!                 *(u32 *)0x24000000 = 3                   @ the 03h command
//!                 DMAMUX1 C0CR = 83; C1CR = 84
//!                 SPI4 CFG2 = SSM|MASTER
//!                 I2C2 TIMINGR = 0x70320309; CR1 = PE
//!                 TIM2 ARR = 6399; DIER = UIE; CR1 = CEN; ISER0 = 1<<28; cpsie i
//! main:           GPIOE BSRR = 1<<27
//!                 DMA1 LIFCR = ~0
//!                 S0NDTR = 64; S0PAR = SPI4_RXDR; S0M0AR = 0x24000100; S0CR = 0x401
//!                 S1NDTR = 64; S1PAR = SPI4_TXDR; S1M0AR = 0x24000000; S1CR = 0x441
//!                 SPI4 CR2 = 64; CFG1 = 7|RXDMAEN|TXDMAEN; CR1 = SSI|SPE; CR1 |= CSTART
//! wait_eot:       r3 = 40
//! spin:           add r7,r3; eor r7,r7,r7,ror #3; subs r3,#1; bne spin
//!                 if !(SPI4 SR & EOT) goto wait_eot
//!                 SPI4 IFCR = EOTC|TXTFC; CR1 = SSI; CFG1 = 7; GPIOE BSRR = 1<<11
//!                 isr = I2C2 ISR
//!                 if isr & RXNE { (void)RXDR; OUT[2]++ }
//!                 if !(isr & BUSY) { ICR = 0x3f38; CR2 = 0xa0|RD_WRN|4<<16|AUTOEND|START }
//!                 OUT[0]++; b main
//! tim2_isr:       TIM2 SR = 0; OUT[1]++; dsb; bx lr
//! ```
//!
//! Register addresses and bits: ST RM0433 Rev 9 §8 (RCC), §11 (GPIO), §15
//! (DMA streams), §17 (DMAMUX1, Table 124), §38 (TIM2), §47 (I2C), §50
//! (SPI), checked against `stm32h753xx.h` (cmsis-device-h7, Apache-2.0); the
//! encodings are the assembler's. No emulator source of any licence was
//! consulted.

#![cfg(all(
    feature = "machine-stm32h753",
    feature = "dev-flash-spinor",
    feature = "dev-at24c"
))]

use std::sync::Arc;

use rsemu::bus::spi::Link;
use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::arm::v7m::ArmV7m;
use rsemu::dev::stm32::i2c_v2::Stm32I2cV2;
use rsemu::dev::stm32::spi_h7::Stm32SpiH7;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32h753";

/// The code from `reset` on, at `0x0800_0300`.
const CODE: &[u16] = &[
    0x4854, 0xf8d0, 0x10d8, 0xf041, 0x0103, 0xf8c0, 0x10d8, 0xf8d0, //
    0x10e0, 0xf041, 0x0110, 0xf8c0, 0x10e0, 0xf8d0, 0x10e8, 0xf041, //
    0x0101, 0xf441, 0x0180, 0xf8c0, 0x10e8, 0xf8d0, 0x10f0, 0xf441, //
    0x5100, 0xf8c0, 0x10f0, 0x4848, 0xf46f, 0x0100, 0x6001, 0xf44f, //
    0x6100, 0x6181, 0xf04f, 0x5010, 0xf04f, 0x0103, 0x6001, 0x4843, //
    0xf04f, 0x0153, 0x6001, 0xf04f, 0x0154, 0x6041, 0x4840, 0xf04f, //
    0x6188, 0x60c1, 0x483f, 0x4940, 0x6101, 0xf04f, 0x0101, 0x6001, //
    0xf04f, 0x4080, 0xf641, 0x01ff, 0x62c1, 0xf04f, 0x0101, 0x60c1, //
    0x6001, 0x483a, 0xf04f, 0x5180, 0x6001, 0xb662, 0x4c32, 0xf04f, //
    0x6100, 0x61a1, 0x4d36, 0xf04f, 0x31ff, 0x60a9, 0xf04f, 0x0140, //
    0x6169, 0x4a34, 0x61aa, 0x4a34, 0x61ea, 0xf240, 0x4201, 0x612a, //
    0x62e9, 0x4a32, 0x632a, 0xf04f, 0x5210, 0x636a, 0xf240, 0x4241, //
    0x62aa, 0x4e27, 0x6071, 0xf24c, 0x0207, 0x60b2, 0xf241, 0x0201, //
    0x6032, 0xf241, 0x2201, 0x6032, 0xf04f, 0x0328, 0x441f, 0xea87, //
    0x07f7, 0x3b01, 0xd1fa, 0x6972, 0xf012, 0x0f08, 0xd0f4, 0xf04f, //
    0x0218, 0x61b2, 0xf44f, 0x5280, 0x6032, 0xf04f, 0x0207, 0x60b2, //
    0xf44f, 0x6100, 0x61a1, 0x4817, 0x6982, 0xf012, 0x0f04, 0xd005, //
    0x6a43, 0xf04f, 0x5300, 0x6899, 0x3101, 0x6099, 0xf412, 0x4f00, //
    0xd104, 0xf643, 0x7338, 0x61c3, 0x4b15, 0x6043, 0xf04f, 0x5300, //
    0x6819, 0x3101, 0x6019, 0xe7a9, 0xf04f, 0x4080, 0xf04f, 0x0100, //
    0x6101, 0xf04f, 0x5000, 0x6841, 0x3101, 0x6041, 0xf3bf, 0x8f4f, //
    0x4770, 0xe7fe, 0x4400, 0x5802, 0x1000, 0x5802, 0x0800, 0x4002, //
    0x3400, 0x4001, 0x5800, 0x4000, 0x0309, 0x7032, 0xe100, 0xe000, //
    0x0000, 0x4002, 0x3430, 0x4001, 0x0100, 0x2400, 0x3420, 0x4001, //
    0x24a0, 0x0204, //
];

const FLASH: u32 = 0x0800_0000;
const RESET: u32 = 0x300;
const TIM2_ISR: u32 = 0x438;
const FAULT: u32 = 0x452;
/// TIM2 is IRQ 28 (RM0433 Table 145), vector 44.
const TIM2_VECTOR: usize = 16 + 28;

/// Where the firmware counts its passes, TIM2 interrupts and I²C bytes.
const OUT: u64 = 0x2000_0000;

fn firmware() -> Vec<u8> {
    let mut image = vec![0u8; RESET as usize + 2 * CODE.len()];
    let mut word = |at: usize, value: u32| image[at..at + 4].copy_from_slice(&value.to_le_bytes());
    word(0, 0x2002_0000);
    word(4, FLASH + RESET + 1);
    for vector in 2..(16 + 150) {
        let handler = if vector == TIM2_VECTOR {
            TIM2_ISR
        } else {
            FAULT
        };
        word(4 * vector, FLASH + handler + 1);
    }
    for (i, h) in CODE.iter().enumerate() {
        let at = RESET as usize + 2 * i;
        image[at..at + 2].copy_from_slice(&h.to_le_bytes());
    }
    image
}

/// The catalog board with SPI4 on wires to a NOR selected by PE11, and an
/// EEPROM on I2C2.
fn source() -> String {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let transactional =
        "object spi4 \"stm32.spi-h7\" { clock = pclk2, link = \"transactional\", bus = spi4-bus,";
    assert!(entry.source.contains(transactional), "the catalog's SPI4");
    let mut text = entry.source.replace(
        transactional,
        "object spi4 \"stm32.spi-h7\" { clock = pclk2, link = \"wired\", bus = spi4-bus,",
    );
    let end = text.rfind('}').expect("a machine block");
    text.insert_str(
        end,
        "  object nor \"flash.spinor\" { size = 1M }\n\
         \x20 wire spi4.sck  -> nor.sck\n\
         \x20 wire spi4.mosi -> nor.mosi\n\
         \x20 wire gpioe.p11 -> nor.cs\n\
         \x20 wire nor.miso  -> spi4.miso\n\
         \x20 object eeprom \"atmel.at24c\" { clock = hse / 8, chip = 0 }\n\
         \x20 wire i2c2.scl   -> eeprom.scl\n\
         \x20 wire eeprom.scl -> i2c2.scl\n\
         \x20 wire i2c2.sda   -> eeprom.sda\n\
         \x20 wire eeprom.sda -> i2c2.sda\n",
    );
    text
}

fn boot(engine: &str) -> Machine {
    // `RSEMU_EVERY_ROUND=1` measures the same board with every lazily
    // advanced device caught up at every round's close, the cost
    // `Device::quiet_between_events` saves.
    let every_round = std::env::var_os("RSEMU_EVERY_ROUND").is_some();
    let per_edge = std::env::var_os("RSEMU_PER_EDGE").is_some();
    boot_with(engine, per_edge, every_round).machine
}

struct Board {
    machine: Machine,
    cpu: Arc<ArmV7m>,
    spis: Vec<Arc<Stm32SpiH7>>,
    i2cs: Vec<Arc<Stm32I2cV2>>,
}

/// The board on `engine`, with every H7 SPI and I²C v2 kept to one event
/// per wired edge when `per_edge` is set (`Stm32SpiH7::deliver_per_edge`,
/// `Stm32I2cV2::deliver_per_edge`), and every
/// lazily advanced device caught up at every round's close when
/// `every_round` is (`RealizeOptions::catch_up_every_round`).
fn boot_with(engine: &str, per_edge: bool, every_round: bool) -> Board {
    let cores: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let spis: Arc<Captured<Stm32SpiH7>> = Arc::new(Captured::new());
    let i2cs: Arc<Captured<Stm32I2cV2>> = Arc::new(Captured::new());
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options
        .resolve
        .params
        .push((String::from("engine"), String::from(engine)));
    let kept = Arc::clone(&cores);
    options.bindings.replace("cpu.arm.v7m", move |props| {
        let cpu = Arc::new(ArmV7m::from_props(props)?);
        kept.push(&cpu);
        Ok(cpu)
    });
    let kept = Arc::clone(&spis);
    options.bindings.replace("stm32.spi-h7", move |props| {
        let spi = Arc::new(Stm32SpiH7::new(props)?);
        spi.deliver_per_edge(per_edge);
        kept.push(&spi);
        Ok(spi)
    });
    let kept = Arc::clone(&i2cs);
    options.bindings.replace("st.i2c-v2", move |props| {
        let i2c = Arc::new(Stm32I2cV2::new(props)?);
        i2c.deliver_per_edge(per_edge);
        kept.push(&i2c);
        Ok(i2c)
    });
    options.realize.media.insert("firmware", firmware());
    options.realize.catch_up_every_round = every_round;
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(BOARD, &source(), &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    let cpu = cores.all().pop().expect("one core");
    Board {
        machine,
        cpu,
        spis: spis.all(),
        i2cs: i2cs.all(),
    }
}

fn peek(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("peek {addr:#x}: {e:?}"))
}

/// The engines this build has.
const ENGINES: &[&str] = if cfg!(all(feature = "cpu-arm-v7m-lift", feature = "jit")) {
    &["interp", "jit-host"]
} else {
    &["interp"]
};

/// The devices whose events ended the most rounds, by name.
fn round_ends(m: &Machine) -> (u64, Vec<(String, u64)>) {
    let (rounds, ends) = m.scheduler().round_stats();
    let mut named: Vec<(String, u64)> = m
        .devices()
        .iter()
        .filter_map(|d| {
            let n = *ends.get(d.lazy()?.index())?;
            (n > 0).then(|| (d.path().to_owned(), n))
        })
        .collect();
    named.sort_by_key(|a| std::cmp::Reverse(a.1));
    (rounds, named)
}

/// Host time per virtual millisecond, on every engine (`RSEMU_EVERY_ROUND`
/// and `RSEMU_PER_EDGE` as [`boot`] says). `RSEMU_ROUND_MS`
/// sets how many virtual milliseconds are timed (default 20), after 2 ms of
/// boot.
#[test]
#[ignore = "a measurement, not a check: run with --ignored --nocapture"]
fn host_time() {
    let guest_ms: u64 = std::env::var("RSEMU_ROUND_MS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(20);
    for &engine in ENGINES {
        let mut m = boot(engine);
        m.run_for(GlobalTime::from_nanos(2_000_000))
            .expect("it boots");
        // What a round's close catches up every time, quiet or not
        // (`Device::quiet_between_events`).
        let every: Vec<&str> = m
            .devices()
            .iter()
            .filter(|d| d.lazy().is_some() && !d.device().quiet_between_events())
            .map(|d| d.path())
            .collect();
        eprintln!(
            "{engine}: {} lazy devices caught up every round: {every:?}",
            every.len()
        );
        let (rounds0, _) = m.scheduler().round_stats();
        let passes0 = peek(&m, OUT);
        let start = std::time::Instant::now();
        m.run_for(GlobalTime::from_nanos(guest_ms * 1_000_000))
            .expect("it runs");
        let took = start.elapsed();
        let (rounds, ends) = round_ends(&m);
        eprintln!(
            "{engine}: {guest_ms} ms in {took:?} ({:.3} s per 100 ms), {} rounds/ms, \
             {} passes, {} timer irqs, {} i2c bytes; round ends {ends:?}",
            took.as_secs_f64() * 100.0 / guest_ms as f64,
            (rounds - rounds0) / guest_ms,
            peek(&m, OUT) - passes0,
            peek(&m, OUT + 4),
            peek(&m, OUT + 8),
        );
    }
}

/// A machine's snapshot: FNV-1a over every chunk, with the scheduler's
/// round-robin cursor taken out, and the chunks by path.
struct MachineState {
    hash: u64,
    chunks: Vec<(String, Vec<u8>)>,
}

/// Where the round-robin cursor sits in the `/sched` chunk
/// (`machine::save_sched`: the instant, 16 bytes, the event sequence
/// counter, 8, then the cursor, 8). It moves on once a round, so it counts
/// them, and fewer rounds is the whole of what frame-level delivery changes.
const CURSOR_AT: std::ops::Range<usize> = 24..32;

fn machine_state(m: &Machine) -> MachineState {
    let bytes = m.save().expect("a snapshot");
    let reader = rsemu::core::state::StateReader::new(&bytes).expect("it parses");
    let mut chunks = Vec::new();
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for info in reader.chunks() {
        let mut data = reader.load_raw(info.path).expect("a chunk").2.to_vec();
        if info.path == "/sched" {
            data[CURSOR_AT].fill(0);
        }
        for byte in info.path.bytes().chain(data.iter().copied()) {
            hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3);
        }
        chunks.push((info.path.to_owned(), data));
    }
    MachineState { hash, chunks }
}

impl MachineState {
    fn chunk(&self, path: &str) -> Option<&[u8]> {
        self.chunks
            .iter()
            .find(|(p, _)| p == path)
            .map(|(_, data)| data.as_slice())
    }

    /// The chunks that differ from `other`'s, for a failure message.
    fn differing(&self, other: &MachineState) -> Vec<String> {
        self.chunks
            .iter()
            .zip(&other.chunks)
            .filter(|(a, b)| a != b)
            .map(|(a, b)| {
                let at = a.1.iter().zip(&b.1).position(|(x, y)| x != y).unwrap_or(0);
                format!(
                    "{} at {at}: {:?} vs {:?}",
                    a.0,
                    &a.1[at..(at + 12).min(a.1.len())],
                    &b.1[at..(at + 12).min(b.1.len())]
                )
            })
            .collect()
    }
}

/// Where SPI4 stands, the domain tick its chunk saves first.
fn spi4_tick(state: &MachineState) -> &[u8] {
    &state.chunk("spi4").expect("SPI4")[..8]
}

/// The wired SPI, SPI4.
fn spi4(board: &Board) -> &Stm32SpiH7 {
    board
        .spis
        .iter()
        .find(|s| s.link() == Link::Wired)
        .expect("SPI4 on its wires")
}

/// Slice lengths in nanoseconds, none a multiple of another or of a frame
/// (eight bits at /2 of 64 MHz, 250 ns), so the boards are compared at every
/// sort of place, mid-frame most of all.
const SLICE_NS: [u64; 5] = [7_250, 1_015, 13_250, 2_765, 31_000];

/// SPI4 delivering a frame per scheduler event and I2C2 an operation per
/// event, and both one per edge, are the same machine (#219): the same core
/// at every cut, cycle for cycle, and the same whole-machine state wherever
/// SPI4 stands at one tick on both boards — every net, the NOR's shift
/// register, the EEPROM's, both DMA streams, TIM2's interrupts and I2C2's
/// bytes included.
#[test]
fn frame_level_delivery_is_per_edge_delivery() {
    let mut boards = [
        boot_with("interp", true, false),
        boot_with("interp", false, false),
    ];
    let (mut compared, mut mid_transfer, mut at_ns) = (0, 0, 0);
    for n in 0..400 {
        at_ns += SLICE_NS[n % SLICE_NS.len()];
        let deadline = GlobalTime::from_nanos(at_ns);
        for b in &mut boards {
            // Cut at the instant: where rounds end is what the deliveries
            // differ in, so `run_for` would leave each at a different one.
            b.machine.step_until(deadline).expect("it runs");
        }
        let (edges, frames) = (&boards[0], &boards[1]);
        assert_eq!(
            (frames.cpu.cycles(), frames.cpu.pc()),
            (edges.cpu.cycles(), edges.cpu.pc()),
            "(cycles, pc) after slice {n}"
        );
        let (a, b) = (
            machine_state(&edges.machine),
            machine_state(&frames.machine),
        );
        assert_eq!(a.chunk("cpu"), b.chunk("cpu"), "the core after slice {n}");
        if spi4_tick(&a) == spi4_tick(&b) {
            assert_eq!(
                a.hash,
                b.hash,
                "the state after slice {n}; chunks that differ: {:?}",
                a.differing(&b)
            );
            compared += 1;
            let ctsize = spi4(frames).status() >> 16;
            if (1..64).contains(&ctsize) {
                mid_transfer += 1;
            }
        }
    }
    let (edges, frames) = (&boards[0], &boards[1]);
    let passes = peek(&frames.machine, OUT);
    assert!(passes > 20, "the firmware got round its loop: {passes}");
    assert_eq!(passes, peek(&edges.machine, OUT));
    assert!(peek(&frames.machine, OUT + 4) > 10, "TIM2 interrupted");
    assert!(peek(&frames.machine, OUT + 8) > 10, "I2C2 read bytes");
    assert!(compared > 100, "compared {compared} times");
    assert!(
        mid_transfer > 20,
        "compared {mid_transfer} times with a transfer under way"
    );
    assert!(spi4(frames).frame_level(), "SPI4 delivers frame-level");
    assert!(!spi4(edges).frame_level());
    let whole = |b: &Board| b.i2cs.iter().map(|i| i.whole_operations()).sum::<u64>();
    assert!(whole(frames) > 100, "I2C2 delivered operations whole");
    assert_eq!(whole(edges), 0);
    let (per_edge, _) = edges.machine.scheduler().round_stats();
    let (per_frame, _) = frames.machine.scheduler().round_stats();
    assert!(
        per_frame * 4 < per_edge,
        "{per_frame} rounds against {per_edge} one edge at a time"
    );
}

/// Every device that declares itself quiet between events
/// (`Device::quiet_between_events`) left where it stands by a round's
/// close, and every device caught up at every close, are the same machine
/// (#219): the same core at every cut, cycle for cycle, the same rounds,
/// and the same whole-machine state — a snapshot catches every device up
/// first, which is the promise's second half (two catch-ups compose) put to
/// work at every cut.
#[test]
fn quiet_devices_are_devices_caught_up_every_round() {
    let mut boards = [
        boot_with("interp", false, true),
        boot_with("interp", false, false),
    ];
    let quiet: Vec<&str> = boards[1]
        .machine
        .devices()
        .iter()
        .filter(|d| d.lazy().is_some() && d.device().quiet_between_events())
        .map(|d| d.path())
        .collect();
    for device in [
        "rcc", "pwr", "eflash", "tim2", "tim3", "i2c2", "eeprom", "iwdg", "wwdg", "rng", "rtc",
        "otg1", "spi4", "usart1", "usart3", "lpuart1", "ltdc",
    ] {
        assert!(quiet.contains(&device), "{device} is quiet: {quiet:?}");
    }
    let mut at_ns = 0;
    for n in 0..300 {
        at_ns += SLICE_NS[n % SLICE_NS.len()];
        let deadline = GlobalTime::from_nanos(at_ns);
        for b in &mut boards {
            b.machine.step_until(deadline).expect("it runs");
        }
        let (every, quiet) = (&boards[0], &boards[1]);
        assert_eq!(
            (quiet.cpu.cycles(), quiet.cpu.pc()),
            (every.cpu.cycles(), every.cpu.pc()),
            "(cycles, pc) after slice {n}"
        );
        assert_eq!(
            quiet.machine.scheduler().round_stats().0,
            every.machine.scheduler().round_stats().0,
            "rounds after slice {n}"
        );
        let (a, b) = (machine_state(&every.machine), machine_state(&quiet.machine));
        assert_eq!(
            a.hash,
            b.hash,
            "the state after slice {n}; chunks that differ: {:?}",
            a.differing(&b)
        );
    }
    let (every, quiet) = (&boards[0], &boards[1]);
    for at in [OUT, OUT + 4, OUT + 8] {
        assert_eq!(peek(&quiet.machine, at), peek(&every.machine, at));
    }
    assert!(
        peek(&quiet.machine, OUT) > 20,
        "the firmware got round its loop"
    );
    assert!(peek(&quiet.machine, OUT + 4) > 10, "TIM2 interrupted");
    assert!(peek(&quiet.machine, OUT + 8) > 10, "I2C2 read bytes");
}
