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

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex as StdMutex};

use rsemu::bus::spi::{Format, Link, SlavePins, SpiSlave, pin as spi_pin};
use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::device::{Device, DeviceClass, RealizeCtx, ResetKind, SinkPin};
use rsemu::core::space::MemAttrs;
use rsemu::core::space::RamStore;
use rsemu::core::state::{ChunkWriter, Sink};
use rsemu::core::value::Width;
use rsemu::core::wire::{Level, WireId, WireSource};
use rsemu::cpu::arm::v7m::ArmV7m;
use rsemu::dev::stm32::i2c_v2::Stm32I2cV2;
use rsemu::dev::stm32::spi_h7::Stm32SpiH7;
use rsemu::machine::realize::Instance;
use rsemu::machine::{BuildOptions, Machine, catalog};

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
    image(CODE, TIM2_ISR, FAULT)
}

/// A vector table at `0x0800_0000` with TIM2's entry at `tim2_isr`, every
/// other at `fault`, and `code` from `reset` on.
fn image(code: &[u16], tim2_isr: u32, fault: u32) -> Vec<u8> {
    let mut image = vec![0u8; RESET as usize + 2 * code.len()];
    let mut word = |at: usize, value: u32| image[at..at + 4].copy_from_slice(&value.to_le_bytes());
    word(0, 0x2002_0000);
    word(4, FLASH + RESET + 1);
    for vector in 2..(16 + 150) {
        let handler = if vector == TIM2_VECTOR {
            tim2_isr
        } else {
            fault
        };
        word(4 * vector, FLASH + handler + 1);
    }
    for (i, h) in code.iter().enumerate() {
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
    // `RSEMU_ROUND_FW=poll` runs the NOR-polling firmware
    // ([`POLL_CODE`]) instead of the DMA-driven one.
    let image = if std::env::var("RSEMU_ROUND_FW").is_ok_and(|v| v == "poll") {
        poll_firmware()
    } else {
        firmware()
    };
    boot_image(
        engine,
        per_edge,
        every_round,
        &image,
        &source(),
        None,
        |_| {},
    )
    .machine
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
    boot_image(
        engine,
        per_edge,
        every_round,
        &firmware(),
        &source(),
        None,
        |_| {},
    )
}

/// [`boot_with`] for any firmware `image` on any board `text`, with the
/// test's own part ([`ReadyPart`]) in the registry when `ready_claims`
/// says what it is to declare.
fn boot_image(
    engine: &str,
    per_edge: bool,
    every_round: bool,
    image: &[u8],
    text: &str,
    ready_claims: Option<bool>,
    more: impl FnOnce(&mut BuildOptions),
) -> Board {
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
    options.realize.media.insert("firmware", image.to_vec());
    options.realize.catch_up_every_round = every_round;
    let mut registry = catalog::registry().expect("a registry");
    if let Some(claims) = ready_claims {
        options
            .bindings
            .bind(READY_CLASS.name, move |_| {
                Ok(Arc::new(ReadyPart::new(claims)))
            })
            .expect("the part is a new class");
        registry.add(&READY_CLASS).expect("the part is a new class");
    }
    more(&mut options);
    let machine = rsemu::machine::build(BOARD, text, &registry, &options)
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

/// Host time per virtual millisecond, on every engine (`RSEMU_EVERY_ROUND`,
/// `RSEMU_PER_EDGE` and `RSEMU_ROUND_FW` as [`boot`] says). `RSEMU_ROUND_MS`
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

// ---------------------------------------------------------------------------
// A NOR polled with no interrupt or DMA enable (#219)
// ---------------------------------------------------------------------------

/// The polling firmware, from `reset` on at `0x0800_0300`: SPI4 one byte at
/// a time, `TXP` and `RXP` polled for each, no `IER` or DMA enable, the
/// NOR's select on PE11. It loops for ever:
///
/// * `06h` (write enable), started with `CSTART` and left alone for a
///   40-iteration loop — well past the frame's end, touching no SPI
///   register — before PE12 is sampled from `GPIOE_IDR` and counted at
///   `0x2000_0010`; then `EOT`, `SPE` off, PE11 high;
/// * `02h` at `0x100 + 4 × (pass mod 64)`: the pass count's four bytes;
/// * a status poll: `05h` and two status bytes in one select, until `BUSY`
///   (bit 0 of the second) is clear and at least three times, counted at
///   `0x2000_000c`;
/// * every 32nd pass, `06h` and `20h` (sector erase) at 0, and the poll;
/// * `03h` at the programmed address, its four data bytes folded into
///   `0x2000_0008` (`x = data ^ ror(x, 5)`), and the pass counted at
///   `0x2000_0000`.
///
/// ```text
/// reset @ 0x300:  RCC AHB4ENR |= GPIOEEN; APB1LENR |= TIM2EN; APB2ENR |= SPI4EN
///                 GPIOE MODER = 0xfc7fffff (PE11 out, PE12 in); BSRR = 1<<11
///                 SPI4 CFG2 = SSM|MASTER; CFG1 = 7
///                 TIM2 ARR = 6399; DIER = UIE; CR1 = CEN; ISER0 = 1<<28; cpsie i
/// main:           wren; program(pass); wait_ready
///                 if pass % 32 == 0 { wren; erase(0); wait_ready }
///                 read(addr); OUT[2] = data ^ ror(OUT[2], 5); OUT[0]++
/// xfer(n):        BSRR = 1<<27; CR2 = n; CR1 = SSI|SPE; CR1 |= CSTART
///                 n × { until SR.TXP; TXDR = tx[i]; until SR.RXP; rx[i] = RXDR }
///                 until SR.EOT; IFCR = EOTC|TXTFC; CR1 = SSI; BSRR = 1<<11
/// wren:           BSRR = 1<<27; CR2 = 1; CR1 = SSI|SPE; TXDR = 06h; CR1 |= CSTART
///                 spin 40; OUT[4] += IDR.12
///                 until SR.EOT; (void)RXDR; IFCR = EOTC|TXTFC; CR1 = SSI; BSRR = 1<<11
/// wait_ready:     k = 3; do { xfer(05h, -, -); OUT[3]++ } while rx[2] & 1 || --k
/// ```
///
/// TIM2 interrupts as in [`CODE`]'s firmware. W25Q128JV datasheet rev. F
/// §8.2.5 (`06h`), §8.2.4 (`05h`, repeated while CS stays low), §8.2.13
/// (`02h`), §8.2.15 (`20h`), §8.2.6 (`03h`); RM0433 §50.11 for `CR1`,
/// `CR2`, `CFG1`, `CFG2`, `SR` and `IFCR`, and §11.4 for `GPIOx_IDR`.
/// Assembled with GNU `as -mcpu=cortex-m7 -mthumb`, linked at
/// `0x0800_0000`.
const POLL_CODE: &[u16] = &[
    0x487c, 0xf8d0, 0x10e0, 0xf041, 0x0110, 0xf8c0, 0x10e0, 0xf8d0, //
    0x10e8, 0xf041, 0x0101, 0xf8c0, 0x10e8, 0xf8d0, 0x10f0, 0xf441, //
    0x5100, 0xf8c0, 0x10f0, 0x4c74, 0xf06f, 0x7160, 0x6021, 0xf44f, //
    0x6100, 0x61a1, 0x4d71, 0xf04f, 0x6188, 0x60e9, 0xf04f, 0x0107, //
    0x60a9, 0xf04f, 0x4080, 0xf641, 0x01ff, 0x62c1, 0xf04f, 0x0101, //
    0x60c1, 0x6001, 0x486a, 0xf04f, 0x5180, 0x6001, 0xb662, 0xf04f, //
    0x5600, 0x4f68, 0xf8df, 0x91a0, 0xf000, 0xf874, 0x6830, 0xf000, //
    0x083f, 0xea4f, 0x0888, 0xf508, 0x7880, 0xf04f, 0x0102, 0x7039, //
    0xf04f, 0x0100, 0x7079, 0xea4f, 0x2118, 0x70b9, 0xf887, 0x8003, //
    0x6078, 0xf04f, 0x0208, 0xf000, 0xf830, 0xf000, 0xf885, 0x6830, //
    0xf010, 0x0f1f, 0xd10f, 0xf000, 0xf855, 0xf04f, 0x0120, 0x7039, //
    0xf04f, 0x0100, 0x7079, 0x70b9, 0x70f9, 0xf04f, 0x0204, 0xf000, //
    0xf81c, 0xf000, 0xf871, 0xf04f, 0x0103, 0x7039, 0xf04f, 0x0100, //
    0x7079, 0xea4f, 0x2118, 0x70b9, 0xf887, 0x8003, 0xf04f, 0x0208, //
    0xf000, 0xf80b, 0xf8d9, 0x1004, 0x68b2, 0xea81, 0x1272, 0x60b2, //
    0x6830, 0xf100, 0x0001, 0x6030, 0xe7b6, 0xf04f, 0x6100, 0x61a1, //
    0x606a, 0xf241, 0x0101, 0x6029, 0xf241, 0x2101, 0x6029, 0xf04f, //
    0x0300, 0x6969, 0xf011, 0x0f02, 0xd0fb, 0x5cf9, 0xf885, 0x1020, //
    0x6969, 0xf011, 0x0f01, 0xd0fb, 0xf895, 0x1030, 0xf809, 0x1003, //
    0xf103, 0x0301, 0x4293, 0xd1ec, 0x6969, 0xf011, 0x0f08, 0xd0fb, //
    0xf04f, 0x0118, 0x61a9, 0xf241, 0x0100, 0x6029, 0xf44f, 0x6100, //
    0x61a1, 0x4770, 0xf04f, 0x6100, 0x61a1, 0xf04f, 0x0101, 0x6069, //
    0xf241, 0x0101, 0x6029, 0xf04f, 0x0106, 0xf885, 0x1020, 0xf241, //
    0x2101, 0x6029, 0xf04f, 0x0328, 0x3b01, 0xd1fd, 0x6921, 0xf3c1, //
    0x3100, 0x6932, 0x440a, 0x6132, 0x6969, 0xf011, 0x0f08, 0xd0fb, //
    0xf895, 0x1030, 0xf04f, 0x0118, 0x61a9, 0xf241, 0x0100, 0x6029, //
    0xf44f, 0x6100, 0x61a1, 0x4770, 0xb500, 0xf04f, 0x0a03, 0xf04f, //
    0x0105, 0x7039, 0xf04f, 0x0203, 0xf7ff, 0xff9f, 0x68f1, 0xf101, //
    0x0101, 0x60f1, 0xf899, 0x1002, 0xf011, 0x0f01, 0xd1ef, 0xf1ba, //
    0x0a01, 0xd1ec, 0xbd00, 0xf04f, 0x4080, 0xf04f, 0x0100, 0x6101, //
    0xf04f, 0x5000, 0x6841, 0xf101, 0x0101, 0x6041, 0xf3bf, 0x8f4f, //
    0x4770, 0xe7fe, 0x4400, 0x5802, 0x1000, 0x5802, 0x3400, 0x4001, //
    0xe100, 0xe000, 0x0100, 0x2000, 0x0200, 0x2000, //
];
const POLL_TIM2_ISR: u32 = 0x4d6;
const POLL_FAULT: u32 = 0x4f2;

fn poll_firmware() -> Vec<u8> {
    image(POLL_CODE, POLL_TIM2_ISR, POLL_FAULT)
}

/// What [`compare`] counted.
#[derive(Debug)]
struct Compared {
    /// Cuts at which the whole-machine state was compared.
    whole: u32,
}

/// Run a per-edge board and a frame-level one in step for `slices` cuts,
/// and say where they first differ: the core at every cut, the whole
/// machine wherever SPI4 stands at one tick on both.
fn compare(boards: &mut [Board; 2], slices: usize) -> Result<Compared, String> {
    let (mut whole, mut at_ns) = (0, 0);
    for n in 0..slices {
        at_ns += SLICE_NS[n % SLICE_NS.len()];
        let deadline = GlobalTime::from_nanos(at_ns);
        for b in boards.iter_mut() {
            b.machine.step_until(deadline).expect("it runs");
        }
        let (edges, frames) = (&boards[0], &boards[1]);
        let (a, b) = (
            machine_state(&edges.machine),
            machine_state(&frames.machine),
        );
        if (frames.cpu.cycles(), frames.cpu.pc()) != (edges.cpu.cycles(), edges.cpu.pc())
            || a.chunk("cpu") != b.chunk("cpu")
        {
            return Err(format!("the core after slice {n}"));
        }
        // Where every lazily advanced device stands, as `positions` has
        // it: with fewer rounds on one board, the devices a round's close
        // passed by may stand a tick short of the core's overshoot past the
        // instant on one board and not the other, until the next access.
        if positions(&a) == positions(&b) {
            if a.hash != b.hash {
                return Err(format!(
                    "the state after slice {n}; chunks that differ: {:?}",
                    a.differing(&b)
                ));
            }
            whole += 1;
        }
    }
    Ok(Compared { whole })
}

/// Where the lazily advanced devices stand: the domain tick SPI4, SPI1 (on
/// `pclk2`), I2C2 (on `pclk1`) and USART1 save first.
fn positions(state: &MachineState) -> Vec<&[u8]> {
    [("spi4", 0), ("spi1", 0), ("i2c2", 0), ("usart1", 59)]
        .iter()
        .map(|&(path, at)| &state.chunk(path).expect("a device")[at..at + 8])
        .collect()
}

/// How many rounds a device ended, by path.
fn ended_by(m: &Machine, path: &str) -> u64 {
    round_ends(m)
        .1
        .iter()
        .find(|(p, _)| p == path)
        .map_or(0, |(_, n)| *n)
}

/// A NOR polled through a frame-level SPI4 with no interrupt or DMA enable
/// is the per-edge machine at every cut (#219), and its frames' ends are no
/// longer scheduler events: the flash declares that nothing but its master
/// sees it (`SpiSlave::seen_only_through_master`), so it takes each frame at
/// the next poll or at its chip select's edge.
#[test]
fn a_polled_nor_is_the_per_edge_nor_without_an_event_per_frame() {
    let image = poll_firmware();
    let mut boards = [
        boot_image("interp", true, false, &image, &source(), None, |_| {}),
        boot_image("interp", false, false, &image, &source(), None, |_| {}),
    ];
    let compared = compare(&mut boards, 400).unwrap_or_else(|e| panic!("{e}"));
    let (edges, frames) = (&boards[0], &boards[1]);
    let passes = peek(&frames.machine, OUT);
    assert!(
        passes > 32,
        "the firmware got through a sector erase: {passes}"
    );
    for at in [OUT, OUT + 4, OUT + 8, OUT + 12, OUT + 16] {
        assert_eq!(peek(&frames.machine, at), peek(&edges.machine, at));
    }
    assert!(
        peek(&frames.machine, OUT + 12) >= 3 * passes,
        "the status was polled"
    );
    assert!(peek(&frames.machine, OUT + 4) > 10, "TIM2 interrupted");
    assert_ne!(peek(&frames.machine, OUT + 8), 0, "the reads came back");
    assert!(compared.whole > 100, "compared {compared:?}");
    assert!(spi4(frames).frame_level(), "SPI4 delivers frame-level");
    // Each pass is a dozen frames and more; the per-edge board ends a round
    // at every edge of each, the frame-level one at none of them.
    assert_eq!(ended_by(&frames.machine, "spi4"), 0, "SPI4 ended rounds");
    assert!(ended_by(&edges.machine, "spi4") > 100 * passes);
}

/// A write enable and then a four-byte page program at `0x200`
/// (`DE AD BE EF`) on SPI4 with its own `NSS` (`SSOE`) as the NOR's select,
/// `TSIZE` frames each; the write enable's `EOT` is polled, the program's
/// is not — the core spins for ever once `CSTART` is set, touching nothing.
/// So the select rises, and the program commits, at the program's `EOT`,
/// inside whatever catches SPI4 up next.
///
/// ```text
/// reset @ 0x300:  RCC APB2ENR |= SPI4EN; SPI4 CFG2 = SSOE|MASTER; CFG1 = 7
///                 CR2 = 1; CR1 = SPE; TXDR = 06h; CR1 |= CSTART
///                 until SR.EOT; (void)RXDR; IFCR = EOTC|TXTFC; CR1 = 0
///                 CR2 = 8; CR1 = SPE; TXDR = 02h 00h 02h 00h DEh ADh BEh EFh
///                 CR1 |= CSTART; b .
/// ```
///
/// RM0433 §50.4.7 (`SSOE`: "SS is ... released at the end of the
/// transfer") and §50.11; W25Q128JV §8.2.5 and §8.2.13. Assembled with GNU
/// `as -mcpu=cortex-m7 -mthumb`, linked at `0x0800_0000`.
const FLUSH_CODE: &[u16] = &[
    0x481f, 0xf8d0, 0x10f0, 0xf441, 0x5100, 0xf8c0, 0x10f0, 0x4d1d, //
    0xf04f, 0x5101, 0x60e9, 0xf04f, 0x0107, 0x60a9, 0xf04f, 0x0101, //
    0x6069, 0x6029, 0xf04f, 0x0106, 0xf885, 0x1020, 0xf240, 0x2101, //
    0x6029, 0x6969, 0xf011, 0x0f08, 0xd0fb, 0xf895, 0x1030, 0xf04f, //
    0x0118, 0x61a9, 0xf04f, 0x0100, 0x6029, 0xf04f, 0x0108, 0x6069, //
    0xf04f, 0x0101, 0x6029, 0xa207, 0xf04f, 0x0300, 0x5cd1, 0xf885, //
    0x1020, 0xf103, 0x0301, 0x2b08, 0xd1f8, 0xf240, 0x2101, 0x6029, //
    0xe7fe, 0xbf00, 0x0002, 0x0002, 0xadde, 0xefbe, 0xe7fe, 0x0000, //
    0x4400, 0x5802, 0x3400, 0x4001, //
];
const FLUSH_FAULT: u32 = 0x37c;

/// The flash a run leaves behind reaches the host at its end, frames
/// delivered late or not (`SpiSlave::seen_only_through_master`). Nothing
/// the firmware does catches SPI4 up after the program's last frame — no
/// poll, no GPIO — and a machine flush, unlike a snapshot, catches nothing
/// up by itself. Today the close of the round the `CSTART` write fell in
/// catches the block up anyway (the write marked it), so this holds either
/// way; the part's own flush brings its master to the present first so that
/// it does not rest on where rounds end.
#[test]
fn a_flush_catches_the_master_up_first() {
    let image = image(FLUSH_CODE, FLUSH_FAULT, FLUSH_FAULT);
    let text = source()
        .replace("wire gpioe.p11 -> nor.cs", "wire spi4.nss -> nor.cs")
        .replace(
            "object nor \"flash.spinor\" { size = 1M }",
            "object nor \"flash.spinor\" { size = 1M, image = \"nor\" }",
        );
    let flushed = |per_edge: bool| {
        let medium = Arc::new(RamStore::new(1 << 20));
        medium.fill(0, 1 << 20, 0xff).expect("erased");
        let held = Arc::clone(&medium);
        let mut board = boot_image("interp", per_edge, false, &image, &text, None, move |o| {
            rsemu::dev::medium::install(&o.realize.hosts, "nor", held)
                .expect("nothing else claimed the slot");
            o.realize.media.insert("nor", Vec::new());
        });
        board
            .machine
            .run_for(GlobalTime::from_nanos(2_000_000))
            .expect("it runs");
        let lazy = spi4(&board).frame_level();
        board.machine.flush().expect("a flush");
        let mut bytes = [0u8; 4];
        medium.read_at(0x200, &mut bytes).expect("in range");
        (bytes, lazy)
    };
    let (edges, _) = flushed(true);
    let (frames, lazy) = flushed(false);
    assert_eq!(
        edges,
        [0xde, 0xad, 0xbe, 0xef],
        "the per-edge board programmed"
    );
    assert!(lazy, "SPI4 delivered frame-level");
    assert_eq!(frames, edges, "the frame-level board's flush");
}

// ---------------------------------------------------------------------------
// A part that must not declare it
// ---------------------------------------------------------------------------

/// A frame-level part with a ready pin: `ready` toggles at every word it
/// takes. Something besides the master — PE12's input — sees that, so the
/// honest answer to `SpiSlave::seen_only_through_master` is no; `claims`
/// says what it answers instead.
///
/// (Its `frame_level` is a lie too, strictly: the pin is an output besides
/// MISO. A frame-end event masks that one here, because the firmware looks
/// at PE12 long after the frame's last edge; nothing masks the other.)
#[derive(Debug)]
struct ReadyPart {
    shared: Arc<ReadyShared>,
    pins: Arc<SlavePins>,
}

#[derive(Debug)]
struct ReadyShared {
    claims: bool,
    level: AtomicBool,
    ready: StdMutex<Option<WireSource>>,
}

impl SpiSlave for ReadyShared {
    fn format(&self) -> Format {
        Format::DEFAULT
    }

    fn select(&self, _selected: bool) {}

    fn transfer(&self, _mosi: u32) -> u32 {
        let level = !self.level.fetch_xor(true, Ordering::Relaxed);
        let port = self.ready.lock().expect("not poisoned").clone();
        if let Some(port) = port {
            port.set(Level::from_bool(level));
        }
        0
    }

    fn peek(&self) -> u32 {
        // Zero on MISO, so the firmware's status poll reads "not busy".
        0
    }

    fn frame_level(&self) -> bool {
        true
    }

    fn seen_only_through_master(&self) -> bool {
        self.claims
    }
}

impl ReadyPart {
    fn new(claims: bool) -> ReadyPart {
        let shared = Arc::new(ReadyShared {
            claims,
            level: AtomicBool::new(false),
            ready: StdMutex::new(None),
        });
        let pins = Arc::new(SlavePins::new(Arc::clone(&shared) as Arc<dyn SpiSlave>));
        ReadyPart { shared, pins }
    }
}

impl Device for ReadyPart {
    fn class(&self) -> &'static DeviceClass {
        &READY_CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> rsemu::core::error::Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.shared.level.store(false, Ordering::Relaxed);
        self.pins.reset();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> rsemu::core::error::Result<()> {
        w.write_bool(self.shared.level.load(Ordering::Relaxed))
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        let line = match port {
            spi_pin::SCK_NAME => spi_pin::SCK,
            spi_pin::MOSI_NAME => spi_pin::MOSI,
            spi_pin::CS_NAME => spi_pin::CS,
            _ => return None,
        };
        Some(SinkPin {
            sink: self.pins.sink(line),
            line,
        })
    }

    fn connect(&self, port: &str, source: WireSource) -> rsemu::core::error::Result<()> {
        match port {
            "ready" => *self.shared.ready.lock().expect("not poisoned") = Some(source),
            spi_pin::MISO_NAME => self.pins.connect_miso(source),
            _ => {}
        }
        Ok(())
    }

    fn announce(&self, port: &str) {
        match port {
            "ready" => {
                let port = self.shared.ready.lock().expect("not poisoned").clone();
                if let Some(port) = port {
                    port.set(Level::from_bool(self.shared.level.load(Ordering::Relaxed)));
                }
            }
            spi_pin::MISO_NAME => self.pins.publish_miso(),
            _ => {}
        }
    }
}

impl Instance for ReadyPart {}

static READY_CLASS: DeviceClass = DeviceClass {
    name: "test.ready-part",
    version: 1,
    summary: "a frame-level SPI part whose ready pin toggles at every word",
    properties: &[],
    construct: |_| -> rsemu::core::error::Result<Box<dyn Device>> {
        Ok(Box::new(ReadyPart::new(false)))
    },
};

/// The polling board with [`ReadyPart`] where the NOR was, its `ready` on
/// PE12.
fn ready_source() -> String {
    let text = source();
    let nor = "  object nor \"flash.spinor\" { size = 1M }\n\
               \x20 wire spi4.sck  -> nor.sck\n\
               \x20 wire spi4.mosi -> nor.mosi\n\
               \x20 wire gpioe.p11 -> nor.cs\n\
               \x20 wire nor.miso  -> spi4.miso\n";
    assert!(text.contains(nor), "the NOR's lines");
    text.replace(
        nor,
        "  object part \"test.ready-part\" { }\n\
         \x20 wire spi4.sck   -> part.sck\n\
         \x20 wire spi4.mosi  -> part.mosi\n\
         \x20 wire gpioe.p11  -> part.cs\n\
         \x20 wire part.miso  -> spi4.miso\n\
         \x20 wire part.ready -> gpioe.in12\n",
    )
}

/// The equivalence above is not vacuous. A part whose state something
/// besides its master can see — here a ready pin on PE12 — keeps the frame
/// end an event when it answers honestly, and the boards agree; when it
/// claims nobody else sees it, the firmware samples PE12 before the frame
/// that toggled it has reached the part, and the comparison fails.
#[test]
fn a_part_with_a_ready_pin_must_not_declare_itself_unseen() {
    let image = poll_firmware();
    let text = ready_source();
    let mut honest = [
        boot_image("interp", true, false, &image, &text, Some(false), |_| {}),
        boot_image("interp", false, false, &image, &text, Some(false), |_| {}),
    ];
    let compared = compare(&mut honest, 150).unwrap_or_else(|e| panic!("honest: {e}"));
    assert!(compared.whole > 20, "honest: compared {compared:?}");
    assert!(spi4(&honest[1]).frame_level(), "honest: frame-level");
    // An even number of words between one write enable's and the next, so
    // PE12 reads high after every one, once a pass and twice on an erase.
    let samples = peek(&honest[1].machine, OUT + 16);
    let passes = peek(&honest[1].machine, OUT);
    assert!(passes > 5, "the firmware got round its loop: {passes}");
    assert!(
        samples >= passes,
        "PE12 was seen high {samples} times in {passes} passes"
    );
    let mut lying = [
        boot_image("interp", true, false, &image, &text, Some(true), |_| {}),
        boot_image("interp", false, false, &image, &text, Some(true), |_| {}),
    ];
    let failed = compare(&mut lying, 150);
    assert!(
        failed.is_err(),
        "a part claiming no other observer, with one, went unnoticed: {failed:?}"
    );
}
