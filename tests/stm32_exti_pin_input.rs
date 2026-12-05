//! An edge a board drives onto a GPIO pin reaches the EXTI line the
//! `SYSCFG_EXTICR` mux selects, exactly when `IDR` sees it (#116).
//!
//! The shipped STM32 boards feed the mux from each port's own pin
//! (`wire gpioc.p4 -> syscfg.pc4`), and a board drives a pin from outside in
//! one of two ways:
//!
//! * **two nets**: something drives `gpioX.in{n}` on a net of its own (the
//!   Trezor Model T's touch controller, `wire tp.int -> gpioc.in4`). `IDR`
//!   read that level and the mux never did, because an input pin's `p{n}`
//!   presented its pull resistor and nothing else;
//! * **one net**: `p{n}`, `in{n}` and the mux on one resolved net, as a
//!   keypad column or a button to `gnd` is wired (`tests/stm32f205_button.rs`).
//!
//! Both must set `EXTI_PR` and raise the line's interrupt. Here the outside
//! driver is a one-key `keypad.matrix` whose row is `gnd`, so the press
//! crosses the record/replay seam as any key does. The accesses are made over
//! the bus rather than by running a program, as `tests/stm32f205_button.rs`
//! does: what is under test is copper and two register blocks.
//!
//! Sources: ST **RM0090** §8.3 (the I/O structure, Figure 26: one Schmitt
//! trigger ahead of `IDR` and the EXTI input), §9.2.3–§9.2.6
//! (`SYSCFG_EXTICR1`–`4`), §12.2.5 (the GPIO lines' mapping) and §12.3
//! (`EXTI_IMR`/`RTSR`/`FTSR`/`PR`); ST **RM0351** §8.3, §9.2 and §14 for the
//! L4's same arrangement. Base addresses are from ST CMSIS `stm32f427xx.h`,
//! `stm32f205xx.h` and `stm32l476xx.h` (Apache-2.0).

#![cfg(feature = "dev-keypad-matrix")]
// A build with one of the three boards leaves the others' constants unused.
#![allow(dead_code)]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::device::ResetKind;
use rsemu::core::hosts::HostObjects;
#[cfg(feature = "machine-stm32f427")]
use rsemu::core::record::{InputLog, Recorder};
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::core::wire::Level;
use rsemu::dev::keypad::{Keys, keys};
use rsemu::machine::{Machine, catalog};

/// The host keypad port the switch opens.
const PORT: &str = "sw";

/// SP at the top of SRAM, PC = 0x08000008 | 1, then `b .`.
const IDLE: [u8; 10] = [0x00, 0x00, 0x02, 0x20, 0x09, 0x00, 0x00, 0x08, 0xfe, 0xe7];

const RUN: GlobalTime = GlobalTime::from_nanos(200_000);

/// One family's addresses: where the registers this test touches live.
#[derive(Debug, Clone, Copy)]
struct Chip {
    board: &'static str,
    /// The RCC enable register for GPIOC and its bit.
    gpio_en: (u64, u64),
    /// The RCC enable register for SYSCFG and its bit.
    syscfg_en: (u64, u64),
    gpioc: u64,
    syscfg: u64,
    exti: u64,
}

/// STM32F427: RM0090 §7.3.10 (`AHB1ENR.GPIOCEN`, bit 2) and §7.3.14
/// (`APB2ENR.SYSCFGEN`, bit 14).
const F427: Chip = Chip {
    board: "stm32f427",
    gpio_en: (0x4002_3830, 1 << 2),
    syscfg_en: (0x4002_3844, 1 << 14),
    gpioc: 0x4002_0800,
    syscfg: 0x4001_3800,
    exti: 0x4001_3c00,
};

/// STM32F205: the F4's map (RM0033 §5.3.10, §5.3.14).
const F205: Chip = Chip {
    board: "stm32f205",
    gpio_en: (0x4002_3830, 1 << 2),
    syscfg_en: (0x4002_3844, 1 << 14),
    gpioc: 0x4002_0800,
    syscfg: 0x4001_3800,
    exti: 0x4001_3c00,
};

/// STM32L476: RM0351 §6.4.17 (`AHB2ENR.GPIOCEN`, bit 2) and §6.4.21
/// (`APB2ENR.SYSCFGEN`, bit 0).
const L476: Chip = Chip {
    board: "stm32l476",
    gpio_en: (0x4002_104c, 1 << 2),
    syscfg_en: (0x4002_1060, 1 << 0),
    gpioc: 0x4800_0800,
    syscfg: 0x4001_0000,
    exti: 0x4001_0400,
};

const MODER: u64 = 0x00;
const PUPDR: u64 = 0x0c;
const IDR: u64 = 0x10;
const BSRR: u64 = 0x18;
/// `SYSCFG_EXTICR2`: lines 4–7, four bits each.
const EXTICR2: u64 = 0x0c;
/// `EXTI_IMR` (`IMR1` on the L4) and friends: the same offsets on both.
const IMR: u64 = 0x00;
const RTSR: u64 = 0x08;
const FTSR: u64 = 0x0c;
const PR: u64 = 0x14;
/// `EXTICR` field value for port C.
const PORT_C: u64 = 2;

/// A switch from `pin` of port C to ground, on a net of its own into
/// `gpioc.in{pin}`: the two-net arrangement of #116. The net's pull-up is
/// the board's resistor, so `in{pin}` idles high and a press is a falling
/// edge, a release a rising one.
fn two_nets(pin: u32) -> String {
    format!(
        r#"
  object sw "keypad.matrix" {{ rows = 1, cols = 1, layout = "key", keys = "sw" }}
  wire gnd -> sw.row0
  wire sw.col0 -> gpioc.in{pin} {{ pull = "up" }}
"#
    )
}

/// The same switch with `p{pin}`, `in{pin}` and (through the board's own
/// `gpioc.p{pin} -> syscfg.pc{pin}`) the mux all on one net, held high by the
/// pad's `PUPDR` pull-up: `tests/stm32f205_button.rs`'s circuit.
fn one_net(pin: u32) -> String {
    format!(
        r#"
  object sw "keypad.matrix" {{ rows = 1, cols = 1, layout = "key", keys = "sw" }}
  wire gnd -> sw.row0
  wire gpioc.p{pin} -> sw.col0 {{ pull = "none" }}
  wire sw.col0 -> gpioc.in{pin}
"#
    )
}

/// The shipped board with `extra` spliced in before its closing brace.
fn board(chip: Chip, extra: &str) -> String {
    let entry = catalog::machine(chip.board).expect("this build ships the board");
    let end = entry.source.rfind('}').expect("a machine block");
    format!("{}{extra}{}", &entry.source[..end], &entry.source[end..])
}

fn boot(chip: Chip, extra: &str, hosts: &Arc<HostObjects>) -> Machine {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", IDLE.to_vec());
    options.realize.hosts = Arc::clone(hosts);
    let registry = catalog::registry().expect("a registry");
    let name = format!("{}-exti-pin", chip.board);
    let mut m = rsemu::machine::build(&name, &board(chip, extra), &registry, &options)
        .unwrap_or_else(|e| panic!("the board does not realize: {e}"));
    m.reset(ResetKind::Cold);
    m
}

fn rd(m: &Machine, addr: u64) -> u64 {
    m.space("mem")
        .expect("the memory space")
        .read(addr, Width::U32, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("read {addr:#x}: {e:?}"))
}

fn wr(m: &Machine, addr: u64, value: u64) {
    m.space("mem")
        .expect("the memory space")
        .write(addr, Width::U32, value, MemAttrs::DEFAULT)
        .unwrap_or_else(|e| panic!("write {addr:#x}: {e:?}"));
}

fn pad(hosts: &Arc<HostObjects>) -> Arc<Keys> {
    keys::open(hosts, PORT).expect("the switch's port")
}

/// What `exti.irq{line}` is at: the net the EXTI drives toward the NVIC.
fn irq(m: &Machine, line: u32) -> Level {
    let port = format!("irq{line}");
    m.nets()
        .iter()
        .find(|net| {
            net.sources()
                .iter()
                .any(|pin| pin.port == port && m.devices()[pin.device].path() == "exti")
        })
        .expect("the board wires the EXTI line to the NVIC")
        .wire()
        .resolve_net()
}

/// What firmware does before it can take an interrupt from PC`pin`: clock
/// the port and SYSCFG, make the pin an input with `pull` (`PUPDR` bits),
/// point line `pin` at port C, and arm the edges in `edges` (`RTSR`/`FTSR`
/// offsets). `PR` is cleared last, so the selection's own republish is not
/// what the test sees.
fn arm(m: &Machine, chip: Chip, pin: u32, pull: u64, edges: &[u64]) {
    assert!((4..8).contains(&pin), "EXTICR2 holds lines 4-7");
    wr(m, chip.gpio_en.0, rd(m, chip.gpio_en.0) | chip.gpio_en.1);
    wr(
        m,
        chip.syscfg_en.0,
        rd(m, chip.syscfg_en.0) | chip.syscfg_en.1,
    );
    let field = u64::from(pin) * 2;
    let moder = rd(m, chip.gpioc + MODER) & !(0b11 << field);
    wr(m, chip.gpioc + MODER, moder);
    let pupdr = rd(m, chip.gpioc + PUPDR) & !(0b11 << field);
    wr(m, chip.gpioc + PUPDR, pupdr | (pull << field));
    let nibble = u64::from(pin - 4) * 4;
    wr(m, chip.syscfg + EXTICR2, PORT_C << nibble);
    assert_eq!(rd(m, chip.syscfg + EXTICR2), PORT_C << nibble);
    for &edge in edges {
        wr(m, chip.exti + edge, rd(m, chip.exti + edge) | (1 << pin));
    }
    wr(m, chip.exti + IMR, rd(m, chip.exti + IMR) | (1 << pin));
    wr(m, chip.exti + PR, 1 << pin);
}

fn idr(m: &Machine, chip: Chip, pin: u32) -> u64 {
    (rd(m, chip.gpioc + IDR) >> pin) & 1
}

fn pending(m: &Machine, chip: Chip, pin: u32) -> u64 {
    (rd(m, chip.exti + PR) >> pin) & 1
}

fn press(m: &mut Machine, pad: &Keys, held: bool) {
    assert!(pad.press("key", held), "the board names its key");
    m.run_for(RUN).expect("it runs");
}

/// #116's own reproduction, on `chip`: a rising edge on `gpioc.in4` sets
/// `EXTI_PR` bit 4 and raises EXTI4 (position 10, `exti.irq4 -> cpu.irq10`).
fn a_rising_edge_on_in4_reaches_exti4(chip: Chip) {
    let hosts = Arc::new(HostObjects::new());
    let mut m = boot(chip, &two_nets(4), &hosts);
    arm(&m, chip, 4, 0, &[RTSR]);
    assert_eq!(idr(&m, chip, 4), 1, "the board's pull-up holds in4 high");
    assert_eq!(pending(&m, chip, 4), 0);
    assert_eq!(irq(&m, 4), Level::Low);

    let pad = pad(&hosts);
    press(&mut m, &pad, true);
    assert_eq!(idr(&m, chip, 4), 0, "the switch grounds in4");
    assert_eq!(
        pending(&m, chip, 4),
        0,
        "a falling edge, and only RTSR is armed"
    );

    press(&mut m, &pad, false);
    assert_eq!(idr(&m, chip, 4), 1);
    assert_eq!(
        pending(&m, chip, 4),
        1,
        "{}: the rising edge latched",
        chip.board
    );
    assert_eq!(irq(&m, 4), Level::High, "and EXTI4 is raised");

    wr(&m, chip.exti + PR, 1 << 4);
    assert_eq!(irq(&m, 4), Level::Low, "writing one to PR clears it");
}

/// The other half of the issue: with PC4 an output the port drives the pin,
/// `IDR` reads `ODR`, and an edge on `in4` reaches neither `IDR` nor EXTI.
fn an_output_pin_keeps_in4_away_from_exti4(chip: Chip) {
    let hosts = Arc::new(HostObjects::new());
    let mut m = boot(chip, &two_nets(4), &hosts);
    arm(&m, chip, 4, 0, &[RTSR, FTSR]);
    wr(&m, chip.gpioc + BSRR, 1 << (4 + 16));
    let moder = rd(&m, chip.gpioc + MODER) | (0b01 << 8);
    wr(&m, chip.gpioc + MODER, moder);
    // Going from input (in4 high) to an output driving zero is a real edge
    // on the pad; clear it before the part of the claim that matters.
    wr(&m, chip.exti + PR, 1 << 4);

    let pad = pad(&hosts);
    press(&mut m, &pad, true);
    press(&mut m, &pad, false);
    assert_eq!(idr(&m, chip, 4), 0, "IDR reads ODR");
    assert_eq!(
        pending(&m, chip, 4),
        0,
        "{}: nothing reached EXTI",
        chip.board
    );
    assert_eq!(irq(&m, 4), Level::Low);
}

/// One press and one release is one falling and one rising edge: each
/// latches `PR` once, and after it is cleared nothing latches it again — no
/// second copy of either edge arrives by another path.
fn each_edge_is_counted_once(chip: Chip) {
    let hosts = Arc::new(HostObjects::new());
    let mut m = boot(chip, &two_nets(4), &hosts);
    arm(&m, chip, 4, 0, &[RTSR, FTSR]);
    let pad = pad(&hosts);

    press(&mut m, &pad, true);
    assert_eq!(pending(&m, chip, 4), 1, "the falling edge");
    wr(&m, chip.exti + PR, 1 << 4);
    m.run_for(RUN).expect("it runs");
    assert_eq!(pending(&m, chip, 4), 0, "and no echo of it");

    // Holding the key is a level, not an edge.
    press(&mut m, &pad, true);
    assert_eq!(pending(&m, chip, 4), 0);

    press(&mut m, &pad, false);
    assert_eq!(pending(&m, chip, 4), 1, "the rising edge");
    wr(&m, chip.exti + PR, 1 << 4);
    m.run_for(RUN).expect("it runs");
    assert_eq!(pending(&m, chip, 4), 0, "and no echo of that either");
}

#[cfg(feature = "machine-stm32f427")]
mod f4 {
    use super::*;

    #[test]
    fn a_rising_edge_on_in4_reaches_exti4() {
        super::a_rising_edge_on_in4_reaches_exti4(F427);
    }

    #[test]
    fn an_output_pin_keeps_in4_away_from_exti4() {
        super::an_output_pin_keeps_in4_away_from_exti4(F427);
    }

    #[test]
    fn each_edge_is_counted_once() {
        super::each_edge_is_counted_once(F427);
    }

    /// The press crosses the record/replay seam and replays to the same
    /// `PR`, the same interrupt level and the same state hash.
    #[test]
    fn a_recorded_press_replays_to_the_same_interrupt() {
        let chip = F427;
        let record = |recorder: &Arc<Recorder>| {
            let hosts = Arc::new(HostObjects::new());
            let pad = keys::open(&hosts, PORT).expect("open before the build");
            recorder
                .register(keys::channel(PORT), keys::sink(&pad))
                .expect("the switch's door");
            let mut m = boot(chip, &two_nets(4), &hosts);
            m.set_recorder(Arc::clone(recorder))
                .expect("a deterministic board takes a recorder");
            arm(&m, chip, 4, 0, &[FTSR]);
            m
        };

        let recorder = Arc::new(Recorder::recording());
        let mut m = record(&recorder);
        recorder
            .post(&keys::channel(PORT), &[0, 1])
            .expect("a registered channel");
        m.run_for(RUN).expect("it runs");
        assert_eq!(pending(&m, chip, 4), 1, "the press latched");
        assert_eq!(irq(&m, 4), Level::High);
        let hash = m.state_hash().expect("a hash");
        let at = m.now();

        let log = InputLog::decode(&recorder.log().encode().expect("the log encodes"))
            .expect("and decodes");
        let replay = Arc::new(Recorder::replaying(log));
        let mut replayed = record(&replay);
        replayed.run_for(RUN).expect("it runs");
        assert_eq!(replayed.now(), at);
        assert_eq!(pending(&replayed, chip, 4), 1);
        assert_eq!(irq(&replayed, 4), Level::High);
        assert_eq!(replayed.state_hash().expect("a hash"), hash);
    }
}

#[cfg(feature = "machine-stm32l476")]
mod l4 {
    use super::*;

    #[test]
    fn a_rising_edge_on_in4_reaches_exti4() {
        super::a_rising_edge_on_in4_reaches_exti4(L476);
    }

    #[test]
    fn an_output_pin_keeps_in4_away_from_exti4() {
        super::an_output_pin_keeps_in4_away_from_exti4(L476);
    }

    #[test]
    fn each_edge_is_counted_once() {
        super::each_edge_is_counted_once(L476);
    }
}

/// A push-button to `gnd` through a keypad on one net with the pin (the
/// Trezor Model One's PC5), read through the pad's pull-up: a press is a
/// falling edge on EXTI5, which `EXTI9_5` shares.
#[cfg(feature = "machine-stm32f205")]
#[test]
fn a_button_to_ground_raises_exti5_on_an_f205() {
    let chip = F205;
    let hosts = Arc::new(HostObjects::new());
    let mut m = boot(chip, &one_net(5), &hosts);
    // PUPDR = 01: the pad's pull-up is all that holds a released button high.
    arm(&m, chip, 5, 0b01, &[FTSR]);
    assert_eq!(idr(&m, chip, 5), 1);
    assert_eq!(pending(&m, chip, 5), 0);

    let pad = pad(&hosts);
    press(&mut m, &pad, true);
    assert_eq!(idr(&m, chip, 5), 0);
    assert_eq!(pending(&m, chip, 5), 1, "the press latched EXTI5");
    assert_eq!(irq(&m, 5), Level::High);
    wr(&m, chip.exti + PR, 1 << 5);
    assert_eq!(irq(&m, 5), Level::Low);

    press(&mut m, &pad, false);
    assert_eq!(idr(&m, chip, 5), 1);
    assert_eq!(
        pending(&m, chip, 5),
        0,
        "a release is a rising edge, not armed"
    );
}

/// The same button on an F4, through `gpioc.in4` on its own net as well as
/// one net: both arrangements of a button to ground interrupt.
#[cfg(feature = "machine-stm32f427")]
#[test]
fn a_button_to_ground_raises_exti4_on_an_f4_either_way() {
    for extra in [one_net(4), two_nets(4)] {
        let chip = F427;
        let hosts = Arc::new(HostObjects::new());
        let mut m = boot(chip, &extra, &hosts);
        arm(&m, chip, 4, 0b01, &[FTSR]);
        assert_eq!(idr(&m, chip, 4), 1);
        let pad = pad(&hosts);
        press(&mut m, &pad, true);
        assert_eq!(idr(&m, chip, 4), 0);
        assert_eq!(pending(&m, chip, 4), 1, "{extra}");
        assert_eq!(irq(&m, 4), Level::High);
    }
}
