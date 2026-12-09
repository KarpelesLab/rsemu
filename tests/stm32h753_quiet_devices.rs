//! A round's close may pass by a device that declares itself quiet between
//! events (`Device::quiet_between_events`), and the machine must not be able
//! to tell (#219).
//!
//! The board is the catalog `stm32h753` with an AT24C EEPROM on I2C2's two
//! nets, run twice side by side: once as built, and once with every lazily
//! advanced device caught up at every round's close
//! (`RealizeOptions::catch_up_every_round`). The firmware (GNU as
//! `-mcpu=cortex-m7 -mthumb`, linked at `0x0800_0000`) gives as many of the
//! quiet classes as it can an event to have while the core computes:
//!
//! ```text
//! reset @ 0x300:  RCC AHB2ENR |= RNGEN; APB1LENR |= I2C2EN|TIM3EN|TIM2EN
//!                 RCC CR |= CSION|HSI48ON; wait CSIRDY && HSI48RDY
//!                 PWR CR3 = LDOEN; wait CSR1.ACTVOSRDY
//!                 PWR D3CR = VOS 3; wait D3CR.VOSRDY
//!                 IWDG1 KR = 0xcccc
//!                 RNG CR = RNGEN|IE
//!                 TIM3 CR1 = CEN                          @ nothing outside sees it
//!                 I2C2 TIMINGR = 0x70320309; CR1 = PE
//!                 TIM2 ARR = 6399; DIER = UIE; CR1 = CEN
//!                 ISER0 = 1<<28 (TIM2); ISER2 = 1<<16 (HASH_RNG); cpsie i
//! main:           IWDG1 KR = 0xaaaa; OUT[3] = TIM3 CNT
//!                 a 40-iteration arithmetic loop
//!                 isr = I2C2 ISR
//!                 if isr & RXNE  { (void)RXDR; OUT[2]++ }
//!                 if isr & TXIS  { OUT[5]++; TXDR = OUT[5] == 1 ? 0x10 : OUT[0] }
//!                 if isr & NACKF { OUT[6]++ }             @ an acknowledge poll refused
//!                 if !(isr & BUSY) {
//!                     ICR = 0x3f38
//!                     if OUT[0] % 16 == 0 { OUT[5] = 0; CR2 = 0xa0|2<<16|AUTOEND|START }
//!                     else                { CR2 = 0xa0|RD_WRN|4<<16|AUTOEND|START }
//!                 }
//!                 OUT[0]++; b main
//! tim2_isr:       TIM2 SR = 0; OUT[1]++; dsb; bx lr
//! rng_isr:        (void)RNG DR; OUT[4]++; dsb; bx lr
//! ```
//!
//! So the RCC's and the PWR's ready deadlines, the IWDG counting down under
//! reloads, the RNG's words, TIM2's updates, a timer nobody watches, the
//! I²C controller's transfers and the EEPROM's write cycle — which every
//! read in the next five milliseconds finds busy, and is refused — all
//! happen while the round's close leaves the quiet ones where they stand.
//!
//! Register addresses and bits: ST RM0433 Rev 9 §6 (PWR), §8 (RCC), §34
//! (RNG), §38-§39 (TIM2, TIM3), §45 (IWDG), §47 (I2C), with
//! `stm32h753xx.h` (cmsis-device-h7, Apache-2.0); Microchip AT24C datasheet
//! §5.3 for the acknowledge polling. The encodings are the assembler's. No
//! emulator source of any licence was consulted.

#![cfg(all(feature = "machine-stm32h753", feature = "dev-at24c"))]

use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::arm::v7m::ArmV7m;
use rsemu::dev::stm32::i2c_v2::Stm32I2cV2;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = "stm32h753";

/// The code from `reset` on, at `0x0800_0300`.
const CODE: &[u16] = &[
    0x484b, 0xf8d0, 0x10dc, 0xf041, 0x0140, 0xf8c0, 0x10dc, 0xf8d0, //
    0x10e8, 0x4a48, 0xea41, 0x0102, 0xf8c0, 0x10e8, 0x6801, 0xf441, //
    0x5184, 0x6001, 0x6801, 0xf401, 0x5104, 0xf5b1, 0x5f04, 0xd1f9, //
    0x4841, 0x2102, 0x60c1, 0x6841, 0xf411, 0x5f00, 0xd0fb, 0xf44f, //
    0x4140, 0x6181, 0x6981, 0xf411, 0x5f00, 0xd0fb, 0x483b, 0xf64c, //
    0x41cc, 0x6001, 0x483a, 0x210c, 0x6001, 0x483a, 0x2101, 0x6001, //
    0x4839, 0x493a, 0x6101, 0x2101, 0x6001, 0xf04f, 0x4080, 0xf641, //
    0x01ff, 0x62c1, 0x2101, 0x60c1, 0x6001, 0x4835, 0xf04f, 0x5180, //
    0x6001, 0xf44f, 0x3180, 0x6081, 0xb662, 0xf04f, 0x5400, 0x4d2e, //
    0x4e2a, 0x4f2c, 0xf64a, 0x21aa, 0x6031, 0x6a79, 0x60e1, 0x2328, //
    0x4498, 0xea88, 0x08f8, 0x3b01, 0xd1fa, 0x69aa, 0xf012, 0x0f04, //
    0xd003, 0x6a69, 0x68a1, 0x3101, 0x60a1, 0xf012, 0x0f02, 0xd007, //
    0x6961, 0x3101, 0x6161, 0x2901, 0xbf0c, 0x2110, 0x6821, 0x62a9, //
    0xf012, 0x0f10, 0xd002, 0x69a1, 0x3101, 0x61a1, 0xf412, 0x4f00, //
    0xd10d, 0xf643, 0x7138, 0x61e9, 0x6821, 0xf011, 0x0f0f, 0xd104, //
    0x2100, 0x6161, 0x4917, 0x6069, 0xe001, 0x4917, 0x6069, 0x6821, //
    0x3101, 0x6021, 0xe7c6, 0xf04f, 0x4080, 0x2100, 0x6101, 0x4813, //
    0x6801, 0x3101, 0x6001, 0xf3bf, 0x8f4f, 0x4770, 0x4808, 0x6881, //
    0x480f, 0x6801, 0x3101, 0x6001, 0xf3bf, 0x8f4f, 0x4770, 0xe7fe, //
    0x4400, 0x5802, 0x0003, 0x0040, 0x4800, 0x5802, 0x4800, 0x5800, //
    0x1800, 0x4802, 0x0400, 0x4000, 0x5800, 0x4000, 0x0309, 0x7032, //
    0xe100, 0xe000, 0x20a0, 0x0202, 0x24a0, 0x0204, 0x0004, 0x2000, //
    0x0010, 0x2000, //
];

const FLASH: u32 = 0x0800_0000;
const RESET: u32 = 0x300;
const TIM2_ISR: u32 = 0x406;
const RNG_ISR: u32 = 0x41c;
const FAULT: u32 = 0x42e;
/// TIM2 is IRQ 28 and HASH_RNG IRQ 80 (RM0433 Table 145).
const TIM2_VECTOR: usize = 16 + 28;
const RNG_VECTOR: usize = 16 + 80;

/// Where the firmware counts: passes, TIM2 interrupts, I²C bytes read,
/// `TIM3_CNT`, RNG interrupts, bytes written this write, refused polls.
const OUT: u64 = 0x2000_0000;

fn firmware() -> Vec<u8> {
    let mut image = vec![0u8; RESET as usize + 2 * CODE.len()];
    let mut word = |at: usize, value: u32| image[at..at + 4].copy_from_slice(&value.to_le_bytes());
    word(0, 0x2002_0000);
    word(4, FLASH + RESET + 1);
    for vector in 2..(16 + 150) {
        let handler = match vector {
            TIM2_VECTOR => TIM2_ISR,
            RNG_VECTOR => RNG_ISR,
            _ => FAULT,
        };
        word(4 * vector, FLASH + handler + 1);
    }
    for (i, h) in CODE.iter().enumerate() {
        let at = RESET as usize + 2 * i;
        image[at..at + 2].copy_from_slice(&h.to_le_bytes());
    }
    image
}

/// The catalog board with an EEPROM on I2C2.
fn source() -> String {
    let entry = catalog::machine(BOARD).expect("this build ships the board");
    let mut text = entry.source.to_owned();
    let end = text.rfind('}').expect("a machine block");
    text.insert_str(
        end,
        "  object eeprom \"atmel.at24c\" { clock = hse / 8, chip = 0 }\n\
         \x20 wire i2c2.scl   -> eeprom.scl\n\
         \x20 wire eeprom.scl -> i2c2.scl\n\
         \x20 wire i2c2.sda   -> eeprom.sda\n\
         \x20 wire eeprom.sda -> i2c2.sda\n",
    );
    text
}

struct Board {
    machine: Machine,
    cpu: Arc<ArmV7m>,
    i2cs: Vec<Arc<Stm32I2cV2>>,
}

/// The board, with every lazily advanced device caught up at every round's
/// close when `every_round` is set, and every I²C v2 kept to one event per
/// wired edge when `per_edge` is (`Stm32I2cV2::deliver_per_edge`).
fn boot(every_round: bool, per_edge: bool) -> Board {
    let cores: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let i2cs: Arc<Captured<Stm32I2cV2>> = Arc::new(Captured::new());
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    let kept = Arc::clone(&cores);
    options.bindings.replace("cpu.arm.v7m", move |props| {
        let cpu = Arc::new(ArmV7m::from_props(props)?);
        kept.push(&cpu);
        Ok(cpu)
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
        i2cs: i2cs.all(),
    }
}

fn peek(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEBUG)
        .unwrap_or_else(|e| panic!("peek {addr:#x}: {e:?}"))
}

/// FNV-1a over every chunk of a snapshot, and the chunks by path. A
/// snapshot catches every device up first, so it is also where a device a
/// round's close left behind is held to the composition promise.
fn snapshot(m: &Machine) -> (u64, Vec<(String, Vec<u8>)>) {
    let bytes = m.save().expect("a snapshot");
    let reader = rsemu::core::state::StateReader::new(&bytes).expect("it parses");
    let mut chunks = Vec::new();
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for info in reader.chunks() {
        let mut data = reader.load_raw(info.path).expect("a chunk").2.to_vec();
        if info.path == "/sched" {
            // The round-robin cursor (`machine::save_sched`: the instant, 16
            // bytes, the event sequence counter, 8, then the cursor, 8). It
            // moves on once a round, so it counts them, and fewer rounds is
            // the whole of what delivering an operation whole changes; the
            // rounds are compared on their own where they must agree.
            data[24..32].fill(0);
        }
        for byte in info.path.bytes().chain(data.iter().copied()) {
            hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3);
        }
        chunks.push((info.path.to_owned(), data));
    }
    (hash, chunks)
}

/// The chunks that differ, for a failure message.
fn differing(a: &[(String, Vec<u8>)], b: &[(String, Vec<u8>)]) -> Vec<String> {
    a.iter()
        .zip(b)
        .filter(|(x, y)| x != y)
        .map(|(x, y)| {
            let at = x.1.iter().zip(&y.1).position(|(p, q)| p != q).unwrap_or(0);
            format!(
                "{} at {at}: {:?} vs {:?}",
                x.0,
                &x.1[at..(at + 12).min(x.1.len())],
                &y.1[at..(at + 12).min(y.1.len())]
            )
        })
        .collect()
}

/// Slice lengths in nanoseconds, none a multiple of another, so the boards
/// are compared at every sort of place.
const SLICE_NS: [u64; 5] = [21_750, 3_045, 39_750, 8_295, 93_000];

/// Run `boards` side by side in slices, holding the second to the first at
/// every cut: the core cycle for cycle, and the whole-machine state. With
/// `same_rounds`, the number of scheduler rounds too.
fn side_by_side(boards: &mut [Board; 2], same_rounds: bool) {
    let (mut at_ns, mut compared) = (0, 0);
    for n in 0..250 {
        at_ns += SLICE_NS[n % SLICE_NS.len()];
        let deadline = GlobalTime::from_nanos(at_ns);
        for b in boards.iter_mut() {
            b.machine.step_until(deadline).expect("it runs");
        }
        let (reference, other) = (&boards[0], &boards[1]);
        assert_eq!(
            (other.cpu.cycles(), other.cpu.pc()),
            (reference.cpu.cycles(), reference.cpu.pc()),
            "(cycles, pc) after slice {n}"
        );
        if same_rounds {
            assert_eq!(
                other.machine.scheduler().round_stats().0,
                reference.machine.scheduler().round_stats().0,
                "rounds after slice {n}"
            );
        }
        let (a, b) = (snapshot(&reference.machine), snapshot(&other.machine));
        if same_rounds {
            assert!(
                a.0 == b.0,
                "the state after slice {n}; chunks that differ: {:?}",
                differing(&a.1, &b.1)
            );
        } else {
            // Every chunk but the IWDG's. It counts the LSI, a crystal of
            // its own, and a write on another crystal reaches a lazily
            // advanced device where the round began (the IWDG's *Where an
            // access happens*): a reload's prescaler phase follows where
            // rounds start, which is what fewer rounds move. That is the
            // round granularity of a second crystal, not a difference
            // between the two deliveries, and a different quantum moves it
            // the same way.
            let keep = |c: &[(String, Vec<u8>)]| -> Vec<(String, Vec<u8>)> {
                c.iter().filter(|(p, _)| p != "iwdg").cloned().collect()
            };
            let (a, b) = (keep(&a.1), keep(&b.1));
            // Compared where both stand on one instant: a cut lands inside
            // a round, and where rounds end is what the deliveries differ
            // in, so the boards may be handed back a few ticks apart
            // (`frame_level_delivery_is_per_edge_delivery` in
            // `stm32h753_round_cost.rs` does the same). I2C2's tick is the
            // instant its domain stands on once the snapshot caught it up.
            let tick = |c: &[(String, Vec<u8>)]| {
                c.iter()
                    .find(|(p, _)| p == "i2c2")
                    .map(|(_, d)| d[..8].to_vec())
            };
            if tick(&a) == tick(&b) {
                assert!(
                    a == b,
                    "the state after slice {n}; chunks that differ: {:?}",
                    differing(&a, &b)
                );
                compared += 1;
            }
        }
    }
    if !same_rounds {
        assert!(compared > 100, "compared {compared} times");
    }
    let (reference, other) = (&boards[0], &boards[1]);
    let counts: Vec<u64> = (0..7).map(|i| peek(&other.machine, OUT + 4 * i)).collect();
    let expected: Vec<u64> = (0..7)
        .map(|i| peek(&reference.machine, OUT + 4 * i))
        .collect();
    assert_eq!(counts, expected);
    assert!(
        counts[0] > 100,
        "the firmware got round its loop: {counts:?}"
    );
    assert!(counts[1] > 50, "TIM2 interrupted: {counts:?}");
    assert!(counts[2] > 10, "I2C2 read bytes: {counts:?}");
    assert!(counts[4] > 10, "the RNG interrupted: {counts:?}");
    assert!(
        counts[6] > 10,
        "the EEPROM refused polls in its write cycle: {counts:?}"
    );
}

/// Quiet devices left behind by a round's close, against every device
/// caught up at every close.
#[test]
fn quiet_devices_are_devices_caught_up_every_round() {
    let mut boards = [boot(true, false), boot(false, false)];
    let quiet: Vec<&str> = boards[1]
        .machine
        .devices()
        .iter()
        .filter(|d| d.lazy().is_some() && d.device().quiet_between_events())
        .map(|d| d.path())
        .collect();
    for device in [
        "rcc", "pwr", "eflash", "iwdg", "wwdg", "rng", "rtc", "dcmi", "tim2", "tim3", "i2c2",
        "eeprom", "otg1", "sdmmc1", "jpeg",
    ] {
        assert!(quiet.contains(&device), "{device} is quiet: {quiet:?}");
    }
    side_by_side(&mut boards, true);
}

/// I2C2 delivering an operation's edges whole where the EEPROM allows, and
/// one event per edge, are the same machine — through the EEPROM's write
/// cycle, when it does not allow, and the acknowledge polls it refuses.
#[test]
fn whole_operations_are_edges() {
    let mut boards = [boot(false, true), boot(false, false)];
    side_by_side(&mut boards, false);
    let whole = |b: &Board| b.i2cs.iter().map(|i| i.whole_operations()).sum::<u64>();
    assert!(whole(&boards[1]) > 100, "I2C2 delivered operations whole");
    assert_eq!(whole(&boards[0]), 0);
    let (per_edge, _) = boards[0].machine.scheduler().round_stats();
    let (whole_ops, _) = boards[1].machine.scheduler().round_stats();
    assert!(
        whole_ops < per_edge,
        "{whole_ops} rounds against {per_edge} one edge at a time"
    );
}
