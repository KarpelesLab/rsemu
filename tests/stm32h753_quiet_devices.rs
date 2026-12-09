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
//! A second firmware (`DISPLAY_CODE`) does the same for USART2, which the
//! host types at between two rounds, and the LTDC scanning out, with DMA2D
//! and MDMA — quiet only while idle (`LazyHandle::set_quiet`) — moving
//! memory the core reads as they go; it is held to the reference after
//! every round, and through the record/replay seam.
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
use rsemu::core::record::{InputLog, Recorder};
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::arm::v7m::ArmV7m;
use rsemu::dev::stm32::i2c_v2::Stm32I2cV2;
use rsemu::dev::stm32::ltdc::Ltdc;
use rsemu::host::chardev::{CharPort, ports};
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
    image(
        CODE,
        &[(TIM2_VECTOR, TIM2_ISR), (RNG_VECTOR, RNG_ISR)],
        FAULT,
    )
}

/// A flash image: the vector table, `code` at [`RESET`], every vector not in
/// `handlers` going to `fault`.
fn image(code: &[u16], handlers: &[(usize, u32)], fault: u32) -> Vec<u8> {
    let mut image = vec![0u8; RESET as usize + 2 * code.len()];
    let mut word = |at: usize, value: u32| image[at..at + 4].copy_from_slice(&value.to_le_bytes());
    word(0, 0x2002_0000);
    word(4, FLASH + RESET + 1);
    for vector in 2..(16 + 150) {
        let handler = handlers
            .iter()
            .find(|(v, _)| *v == vector)
            .map_or(fault, |(_, h)| *h);
        word(4 * vector, FLASH + handler + 1);
    }
    for (i, h) in code.iter().enumerate() {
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
    ltdc: Arc<Ltdc>,
    /// The host end of USART2's character port.
    usart2: Arc<CharPort>,
}

/// The board, with every lazily advanced device caught up at every round's
/// close when `every_round` is set, and every I²C v2 kept to one event per
/// wired edge when `per_edge` is (`Stm32I2cV2::deliver_per_edge`).
fn boot(every_round: bool, per_edge: bool) -> Board {
    boot_with(firmware(), every_round, per_edge, None)
}

/// [`boot`], running `image`, built onto `recorder` if one is given.
fn boot_with(
    image: Vec<u8>,
    every_round: bool,
    per_edge: bool,
    recorder: Option<&Arc<Recorder>>,
) -> Board {
    let cores: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let ltdcs: Arc<Captured<Ltdc>> = Arc::new(Captured::new());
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
    let kept = Arc::clone(&ltdcs);
    options.bindings.replace("st.ltdc", move |props| {
        let ltdc = Arc::new(Ltdc::new(props)?);
        kept.push(&ltdc);
        Ok(ltdc)
    });
    options.realize.media.insert("firmware", image);
    options.realize.catch_up_every_round = every_round;
    options.realize.recorder = recorder.cloned();
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build(BOARD, &source(), &registry, &options)
        .unwrap_or_else(|e| panic!("{BOARD} does not realize: {e}"));
    let cpu = cores.all().pop().expect("one core");
    let usart2 = ports::open(&options.realize.hosts, "usart2").expect("USART2 opened its port");
    Board {
        machine,
        cpu,
        i2cs: i2cs.all(),
        ltdc: ltdcs.all().pop().expect("one LTDC"),
        usart2,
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
}

/// What the first firmware counted, the same on both boards and enough of it.
fn first_firmware_counted(boards: &[Board; 2]) {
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
    first_firmware_counted(&boards);
}

/// I2C2 delivering an operation's edges whole where the EEPROM allows, and
/// one event per edge, are the same machine — through the EEPROM's write
/// cycle, when it does not allow, and the acknowledge polls it refuses.
#[test]
fn whole_operations_are_edges() {
    let mut boards = [boot(false, true), boot(false, false)];
    side_by_side(&mut boards, false);
    first_firmware_counted(&boards);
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

/// The second firmware (GNU as `-mcpu=cortex-m7 -mthumb`, linked at
/// `0x0800_0000`), from `reset` on at `0x0800_0300`: a serial line the host
/// types at, a display scanning out, and the two blitters moving memory the
/// core reads while they move it.
///
/// ```text
/// reset @ 0x300:  RCC APB1LENR |= USART2EN; APB3ENR |= LTDCEN
///                 RCC AHB3ENR |= DMA2DEN|MDMAEN
///                 USART2 BRR = 64; CR1 = UE|RE|TE         @ 1 MBd at 64 MHz
///                 LTDC SSCR = 1/1; BPCR = 3/3; AWCR = 35/19; TWCR = 39/23
///                 L1WHPCR = 35/4; L1WVPCR = 19/4; L1PFCR = RGB565
///                 L1CFBAR = 0x24000000; L1CFBLR = 64/71; L1CFBLNR = 16
///                 L1CR = LEN; SRCR = IMR; LIPCR = 10; IER = LIE; GCR = LTDCEN
///                 DMA2D OPFCCR = ARGB8888; OOR = 0
///                 MDMA C0TCR = SWRM|TRGM block|TLEN 128|words, both incrementing
///                 ISER2 = 1<<24 (LTDC); cpsie i
/// main:           if USART2 ISR & RXNE { b = RDR; TDR = b; OUT[1]++; OUT[2] = b ^ ror(OUT[2], 5) }
///                 if OUT[0] % 16 == 0 {
///                     OUT[3] ^= LTDC CPSR
///                     if !(DMA2D CR & START) {                @ a 128 x 64 fill
///                         IFCR = 0x3f; OCOLR = OUT[0]; OMAR = 0x24010000
///                         NLR = 128/64; CR = R2M|START; OUT[4]++
///                     }
///                     if !(MDMA C0CR & EN) {                  @ 16 KiB of it, copied
///                         C0IFCR = 0x1f; C0BNDTR = 16384
///                         C0SAR = 0x24010000; C0DAR = 0x24020000
///                         C0CR = EN|SWRQ; OUT[5]++
///                     }
///                     OUT[7] = (*0x24014000 ^ *0x24022000) ^ ror(OUT[7], 3)
///                 }
///                 a 20-iteration arithmetic loop
///                 OUT[0]++; b main
/// ltdc_isr:       LTDC ICR = CLIF; OUT[6]++; dsb; bx lr
/// ```
///
/// Register addresses and bits: ST RM0433 Rev 9 §8 (RCC), §14 (MDMA), §19
/// (DMA2D), §32 (LTDC), §48 (USART), with `stm32h753xx.h` (cmsis-device-h7,
/// Apache-2.0). The encodings are the assembler's.
const DISPLAY_CODE: &[u16] = &[
    0x4854, 0xf8d0, 0x10e8, 0xf441, 0x3100, 0xf8c0, 0x10e8, 0xf8d0, //
    0x10e4, 0xf041, 0x0108, 0xf8c0, 0x10e4, 0xf8d0, 0x10d4, 0xf041, //
    0x0111, 0xf8c0, 0x10d4, 0x484c, 0x2140, 0x60c1, 0x210d, 0x6001, //
    0x484a, 0xf04f, 0x1101, 0x6081, 0xf04f, 0x1103, 0x60c1, 0x4948, //
    0x6101, 0x4948, 0x6141, 0x4948, 0xf8c0, 0x1088, 0x4947, 0xf8c0, //
    0x108c, 0x2102, 0xf8c0, 0x1094, 0xf04f, 0x5110, 0xf8c0, 0x10ac, //
    0x4943, 0xf8c0, 0x10b0, 0x2110, 0xf8c0, 0x10b4, 0x2101, 0xf8c0, //
    0x1084, 0x6241, 0x210a, 0x6401, 0x2101, 0x6341, 0x6181, 0x483d, //
    0x2100, 0x6341, 0x6401, 0xf04f, 0x40a4, 0x493b, 0x6501, 0x483b, //
    0xf04f, 0x7180, 0x6001, 0xb662, 0xf04f, 0x5400, 0x482e, 0x69c2, //
    0xf012, 0x0f20, 0xd008, 0x6a41, 0x6281, 0x6863, 0x3301, 0x6063, //
    0x68a3, 0xea81, 0x1373, 0x60a3, 0x6823, 0xf013, 0x0f0f, 0xd133, //
    0x4826, 0x6c41, 0x68e2, 0x404a, 0x60e2, 0x482a, 0x6801, 0xf011, //
    0x0f01, 0xd10b, 0x213f, 0x6081, 0x6383, 0x4929, 0x63c1, 0x4929, //
    0x6441, 0x4929, 0x6001, 0x6921, 0x3101, 0x6121, 0xf04f, 0x40a4, //
    0x6cc1, 0xf011, 0x0f01, 0xd10e, 0x211f, 0x6441, 0xf44f, 0x4180, //
    0x6541, 0x491f, 0x6581, 0x4921, 0x65c1, 0xf04f, 0x1101, 0x64c1, //
    0x6961, 0x3101, 0x6161, 0x481e, 0x6801, 0x481e, 0x6802, 0x4051, //
    0x69e2, 0xea81, 0x02f2, 0x61e2, 0x2314, 0x441f, 0xea87, 0x07f7, //
    0x3b01, 0xd1fa, 0x6823, 0x3301, 0x6023, 0xe7af, 0x4807, 0x2101, //
    0x63c1, 0xf04f, 0x5200, 0x6991, 0x3101, 0x6191, 0xf3bf, 0x8f4f, //
    0x4770, 0xe7fe, 0x4400, 0x5802, 0x4400, 0x4000, 0x1000, 0x5000, //
    0x0013, 0x0023, 0x0017, 0x0027, 0x0004, 0x0023, 0x0004, 0x0013, //
    0x0047, 0x0040, 0x1000, 0x5200, 0x0aaa, 0x51fc, 0xe108, 0xe000, //
    0x0000, 0x2401, 0x0040, 0x0080, 0x0001, 0x0003, 0x0000, 0x2402, //
    0x4000, 0x2401, 0x2000, 0x2402, //
];

const LTDC_ISR: u32 = 0x43c;
const DISPLAY_FAULT: u32 = 0x452;
/// The LTDC is IRQ 88 (RM0433 Table 145).
const LTDC_VECTOR: usize = 16 + 88;

fn display_firmware() -> Vec<u8> {
    image(DISPLAY_CODE, &[(LTDC_VECTOR, LTDC_ISR)], DISPLAY_FAULT)
}

/// Words of DMA2D's fill (at `0x2401_0000`, 128 x 64 ARGB8888) and of
/// MDMA's copy of its first 16 KiB (to `0x2402_0000`), at the start, the
/// middle and the end of each.
const BLIT_PROBES: [u64; 6] = [
    0x2401_0000,
    0x2401_4000,
    0x2401_7ffc,
    0x2402_0000,
    0x2402_2000,
    0x2402_3ffc,
];

/// How many scheduler rounds [`serial_and_display_are_devices_caught_up_every_round`]
/// runs one at a time.
const QUANTA: u64 = 12_000;

/// USART2 and the LTDC left behind by a round's close, against every device
/// caught up at every close — held to each other **after every round**, not
/// only where a run hands the machine back.
///
/// That is the point of driving it with `run_quantum`: `step_until` and
/// `run_until` catch every device up before they return, so a host reading
/// between two of them sees nothing a quiet device left behind. Between two
/// rounds it does. So after each round the core and the round count must
/// agree, and so must [`Ltdc::frames`] — the count a host redraws on and a
/// DSI panel reads, which moves at every vertical blanking whether or not
/// the controller was caught up there. And it is between two rounds that the
/// host types at USART2: a byte's frame starts no earlier than where the
/// receiver last found the port empty, so the receiver must have looked
/// where a round's close would have made it look (the port's arrival
/// notice, `CharDevice::listen`).
///
/// DMA2D and MDMA are quiet only while idle: they move memory between their
/// events, and the core reads it here while they do, so each turns the
/// promise off while it has work (`LazyHandle::set_quiet`) and is caught up
/// at every close until the work ends. They are in the firmware so that the
/// two boards are held to each other through every start and end of it.
#[test]
fn serial_and_display_are_devices_caught_up_every_round() {
    let mut boards = [
        boot_with(display_firmware(), true, false, None),
        boot_with(display_firmware(), false, false, None),
    ];
    let quiet = |name: &str| {
        boards[1]
            .machine
            .devices()
            .iter()
            .find(|d| d.path() == name)
            .is_some_and(|d| d.lazy().is_some() && d.device().quiet_between_events())
    };
    for device in [
        "usart1", "usart2", "usart3", "uart4", "lpuart1", "ltdc", "dma2d", "mdma",
    ] {
        assert!(quiet(device), "{device} is quiet");
    }

    let mut typed = 0u32;
    let mut echoed: [Vec<u8>; 2] = [Vec::new(), Vec::new()];
    let mut snapshots = 0;
    for q in 0..QUANTA {
        for b in boards.iter_mut() {
            b.machine.run_quantum().expect("it runs");
        }
        let (reference, other) = (&boards[0], &boards[1]);
        assert_eq!(
            (other.cpu.cycles(), other.cpu.pc()),
            (reference.cpu.cycles(), reference.cpu.pc()),
            "(cycles, pc) after round {q}"
        );
        assert_eq!(
            other.machine.scheduler().round_stats().0,
            reference.machine.scheduler().round_stats().0,
            "rounds after round {q}"
        );
        assert_eq!(
            other.ltdc.frames(),
            reference.ltdc.frames(),
            "frames after round {q}"
        );
        // DMA2D's fill and MDMA's copy as they stand between two rounds:
        // what the core would read at this instant, and what a close that
        // passed a busy engine by would leave short.
        for addr in BLIT_PROBES {
            assert_eq!(
                peek(&other.machine, addr),
                peek(&reference.machine, addr),
                "{addr:#x} after round {q}"
            );
        }
        if q % 211 == 37 {
            // A burst the receiver takes a frame at a time, longer than its
            // one-byte `RDR` — so some land while the core is busy elsewhere
            // and wait, and some are typed while the line is still busy.
            let burst: Vec<u8> = (0..5).map(|i| (q as u8).wrapping_add(i * 37)).collect();
            for b in &boards {
                assert_eq!(b.usart2.feed(&burst), burst.len());
            }
            typed += 5;
        }
        if q % 1499 == 0 {
            let (a, b) = (snapshot(&boards[0].machine), snapshot(&boards[1].machine));
            assert!(
                a.0 == b.0,
                "the state after round {q}; chunks that differ: {:?}",
                differing(&a.1, &b.1)
            );
            snapshots += 1;
        }
        for (b, out) in boards.iter().zip(echoed.iter_mut()) {
            b.usart2.drain_into(out);
        }
        assert_eq!(echoed[1], echoed[0], "what USART2 echoed after round {q}");
    }
    assert!(snapshots >= 8);

    let (reference, other) = (&boards[0], &boards[1]);
    let counts: Vec<u64> = (0..8).map(|i| peek(&other.machine, OUT + 4 * i)).collect();
    let expected: Vec<u64> = (0..8)
        .map(|i| peek(&reference.machine, OUT + 4 * i))
        .collect();
    assert_eq!(counts, expected);
    assert!(
        counts[0] > 1000,
        "the firmware got round its loop: {counts:?}"
    );
    assert!(
        counts[1] > u64::from(typed) / 2,
        "USART2 received {} of the {typed} bytes typed: {counts:?}",
        counts[1]
    );
    assert!(echoed[0].len() as u64 > u64::from(typed) / 2);
    assert!(counts[4] > 3, "DMA2D filled: {counts:?}");
    assert!(counts[5] > 3, "MDMA copied: {counts:?}");
    assert!(
        counts[6] > 20,
        "the LTDC raised its line interrupt: {counts:?}"
    );
    assert!(
        reference.ltdc.frames() > 20,
        "the LTDC scanned out {} frames",
        reference.ltdc.frames()
    );
}

/// What the host types at USART2 through the record/replay seam, and the
/// microsecond it is posted before.
const TYPED: [(u64, &[u8]); 5] = [
    (95, b"A"),
    (410, b"zq"),
    (1_045, b"hello"),
    (1_730, b"\xff\x00\x7f"),
    (2_455, b"!"),
];

/// How long [`typed_input_replays_on_a_quiet_receiver`] runs, and where it
/// compares.
const REPLAY_END_US: u64 = 3_000;
const REPLAY_CHECKPOINT_US: u64 = 125;

/// Run to [`REPLAY_END_US`] in `slice_us` slices, posting [`TYPED`] when
/// `post` is set; at every checkpoint, the instant, the state hash and what
/// USART2 has echoed so far.
fn drive_typed(
    b: &mut Board,
    recorder: &Recorder,
    slice_us: u64,
    post: bool,
) -> Vec<(GlobalTime, u64, Vec<u8>)> {
    let channel = ports::channel("usart2");
    let mut echoed = Vec::new();
    let mut checkpoints = Vec::new();
    let mut at = 0u64;
    while at < REPLAY_END_US {
        if post {
            for (when, bytes) in TYPED {
                if (at..at + slice_us).contains(&when) {
                    assert!(recorder.post(&channel, bytes).expect("USART2 is a channel"));
                }
            }
        }
        let next = (at / REPLAY_CHECKPOINT_US + 1) * REPLAY_CHECKPOINT_US;
        at = (at + slice_us).min(next);
        b.machine
            .run_until(GlobalTime::from_nanos(at * 1_000))
            .expect("it runs");
        b.usart2.drain_into(&mut echoed);
        if at == next {
            checkpoints.push((
                b.machine.now(),
                b.machine.state_hash().expect("a hash"),
                echoed.clone(),
            ));
        }
    }
    checkpoints
}

/// Typed input reaches a quiet USART2 between two rounds, from the
/// record/replay seam (`Machine::pump_inputs`) — and a replay, cut into other
/// slices, on a board that passes the receiver by and on one that catches
/// every device up every round, is the recording.
#[test]
fn typed_input_replays_on_a_quiet_receiver() {
    let recorder = Arc::new(Recorder::recording());
    let mut recorded = boot_with(display_firmware(), false, false, Some(&recorder));
    let timeline = drive_typed(&mut recorded, &recorder, 7, true);
    let log = InputLog::decode(&recorder.log().encode().expect("it encodes")).expect("it decodes");
    let typed: usize = TYPED.iter().map(|(_, b)| b.len()).sum();
    assert_eq!(
        timeline.last().map(|c| c.2.len()),
        Some(typed),
        "every byte typed was received and echoed"
    );
    for (every_round, slice_us) in [(false, 23), (true, 13)] {
        let replay = Arc::new(Recorder::replaying(log.clone()));
        let mut b = boot_with(display_firmware(), every_round, false, Some(&replay));
        let again = drive_typed(&mut b, &replay, slice_us, false);
        for (n, (x, y)) in timeline.iter().zip(&again).enumerate() {
            assert_eq!(
                x, y,
                "checkpoint {n}, replayed at {slice_us} us, every round {every_round}"
            );
        }
        assert_eq!(again.len(), timeline.len());
    }
}

/// A run that ends at a quantum leaves a quiet device where the round's close
/// found it, and `Machine::flush` is what a host calls when it stops: what it
/// pushes out has to be what a device caught up every round would push, so it
/// brings every lazily advanced device to the present first.
#[test]
fn flush_catches_quiet_devices_up() {
    let mut board = boot(false, false);
    let m = &mut board.machine;
    let lazy: Vec<_> = m
        .devices()
        .iter()
        .filter_map(|d| Some((d.path().to_string(), d.lazy()?)))
        .collect();
    let handles: Vec<_> = lazy
        .iter()
        .map(|(path, id)| {
            (
                path.clone(),
                m.scheduler().lazy_handle(*id).expect("a handle"),
            )
        })
        .collect();
    let behind = |handles: &[(String, rsemu::core::sched::LazyHandle)], m: &Machine| {
        handles
            .iter()
            .filter(|(_, h)| {
                let present = m.clocks().ticks(h.domain()).expect("a domain");
                h.current_tick().expect("not in catch-up") < present
            })
            .map(|(path, _)| path.clone())
            .collect::<Vec<_>>()
    };
    let mut left = Vec::new();
    for _ in 0..2000 {
        m.run_quantum().expect("the board runs");
        left = behind(&handles, m);
        if !left.is_empty() {
            break;
        }
    }
    assert!(!left.is_empty(), "a quantum left some quiet device behind");
    m.flush().expect("every device flushed");
    assert_eq!(
        behind(&handles, m),
        Vec::<String>::new(),
        "after flush, from {left:?}"
    );
}
