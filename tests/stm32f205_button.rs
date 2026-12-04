//! A push-button to ground on an `stm32f205`, read through the pad's own
//! pull-up — the commonest input circuit there is, and the Trezor Model One's
//! two buttons (PC5 and PC2; wltemu's `trezor-t1b1` board).
//!
//! What it proves is that `gnd` is a net like any other once it is built:
//!
//! * `wire gnd -> buttons.row0` holds the switches' common side low, so a held
//!   key pulls its column low and a released one leaves it to the pad;
//! * `GPIOx_PUPDR = 01` is the only thing that holds the pin high — the net
//!   carries `pull = "none"`, so with the pull-up off a released button reads
//!   whatever a floating pin reads, and with it on, `IDR` reads 1 released and
//!   0 pressed (RM0033 §6.3.1, §6.4.4);
//! * the press crosses the record/replay seam like any keypad key and replays
//!   to the same `IDR` and the same state hash, and the machine snapshots and
//!   restores with the button held.
//!
//! The board is the shipped one with three lines of buttons spliced in, rather
//! than a copy of it: the point is that the circuit is three statements on a
//! board that did not have it. The accesses are made over the bus rather than
//! by running a program, the choice `tests/stm32_clock_gate.rs` makes, because
//! what is under test is copper, not an assembler.
//!
//! Sources: ST **RM0033** Rev 10, §6.4.4 (`GPIOx_PUPDR`), §6.4.5 (`GPIOx_IDR`)
//! and §5.3.10 (`RCC_AHB1ENR.GPIOCEN`, bit 2); the base addresses are
//! `stm32f205xx.h`'s (cmsis-device-f2, Apache-2.0).

#![cfg(all(feature = "machine-stm32f205", feature = "dev-keypad-matrix"))]

use std::sync::Arc;

use rsemu::core::clock::GlobalTime;
use rsemu::core::device::ResetKind;
use rsemu::core::hosts::HostObjects;
use rsemu::core::record::{InputLog, Recorder};
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::dev::keypad::{Keys, keys};
use rsemu::machine::{Machine, catalog};

/// The host keypad port the buttons open: what a recording's channel says.
const PORT: &str = "buttons";

/// Two buttons to ground, as the Trezor Model One wires them. Spliced into the
/// shipped board before its closing brace.
const BUTTONS: &str = r#"
  # Two push-buttons, each a switch from a GPIO pin to ground: a 1x2 matrix
  # whose one row is the ground rail. The nets carry no resistor of their own
  # (`pull = "none"` only makes them resolve), so what holds a released pin high
  # is the pad's PUPDR pull-up, as on the real board.
  object buttons "keypad.matrix" { rows = 1, cols = 2, layout = "left,right", keys = "buttons" }
  wire gnd -> buttons.row0
  wire gpioc.p5     -> buttons.col0 { pull = "none" }
  wire buttons.col0 -> gpioc.in5
  wire gpioc.p2     -> buttons.col1 { pull = "none" }
  wire buttons.col1 -> gpioc.in2
"#;

const RCC_AHB1ENR: u64 = 0x4002_3800 + 0x30;
/// `RCC_AHB1ENR.GPIOCEN`.
const GPIOCEN: u64 = 1 << 2;
const GPIOC: u64 = 0x4002_0800;
const PUPDR: u64 = GPIOC + 0x0c;
const IDR: u64 = GPIOC + 0x10;
/// `PUPDR = 01` on PC5 and PC2: pull-up.
const PULL_UPS: u64 = (0b01 << (5 * 2)) | (0b01 << (2 * 2));

/// SP at the top of SRAM, PC = 0x08000008 | 1, then `b .`.
const IDLE: [u8; 10] = [0x00, 0x00, 0x02, 0x20, 0x09, 0x00, 0x00, 0x08, 0xfe, 0xe7];

/// The shipped board's source with [`BUTTONS`] in it.
fn board() -> String {
    let entry = catalog::machine("stm32f205").expect("this build ships the board");
    let end = entry.source.rfind('}').expect("a machine block");
    format!("{}{BUTTONS}{}", &entry.source[..end], &entry.source[end..])
}

/// The board, idling, with `hosts` as its host objects.
fn boot(hosts: &Arc<HostObjects>) -> Machine {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", IDLE.to_vec());
    options.realize.hosts = Arc::clone(hosts);
    let registry = catalog::registry().expect("a registry");
    let mut m = rsemu::machine::build("stm32f205-buttons", &board(), &registry, &options)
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

/// Clock GPIOC and put the pull-ups on PC5 and PC2, as the firmware does.
fn pull_up(m: &Machine) {
    wr(m, RCC_AHB1ENR, rd(m, RCC_AHB1ENR) | GPIOCEN);
    wr(m, PUPDR, rd(m, PUPDR) | PULL_UPS);
}

/// `IDR`'s PC5 and PC2 bits, as `(left, right)`.
fn pins(m: &Machine) -> (u64, u64) {
    let idr = rd(m, IDR);
    ((idr >> 5) & 1, (idr >> 2) & 1)
}

fn pad(hosts: &Arc<HostObjects>) -> Arc<Keys> {
    keys::open(hosts, PORT).expect("the buttons' port")
}

const RUN: GlobalTime = GlobalTime::from_nanos(200_000);

#[test]
fn a_button_to_ground_reads_one_released_and_zero_pressed_through_the_pull_up() {
    let hosts = Arc::new(HostObjects::new());
    let mut m = boot(&hosts);
    pull_up(&m);
    assert_eq!(
        pins(&m),
        (1, 1),
        "both released: the pull-ups hold the pins"
    );

    let pad = pad(&hosts);
    assert!(pad.press("left", true), "the board names its buttons");
    m.run_for(RUN).expect("it runs");
    assert_eq!(pins(&m), (0, 1), "`left` shorts PC5 to ground");

    assert!(pad.press("right", true));
    assert_eq!(pins(&m), (0, 0), "both held");

    assert!(pad.press("left", false));
    assert_eq!(pins(&m), (1, 0), "a released button gives the pin back");
    assert!(pad.press("right", false));
    assert_eq!(pins(&m), (1, 1));
}

#[test]
fn without_the_pull_up_a_released_button_does_not_read_high() {
    // The other half of the claim: nothing on the net but the pad holds the
    // pin high, so this is the pad's resistor being read and not a pull the
    // machine file put on the copper.
    let hosts = Arc::new(HostObjects::new());
    let m = boot(&hosts);
    wr(&m, RCC_AHB1ENR, rd(&m, RCC_AHB1ENR) | GPIOCEN);
    assert_eq!(
        pins(&m),
        (0, 0),
        "a floating pin, as the net model reads one"
    );
    wr(&m, PUPDR, PULL_UPS);
    assert_eq!(pins(&m), (1, 1));
}

#[test]
fn a_held_button_survives_a_reset_and_a_snapshot() {
    let hosts = Arc::new(HostObjects::new());
    let mut m = boot(&hosts);
    pull_up(&m);
    assert!(pad(&hosts).press("right", true));
    m.run_for(RUN).expect("it runs");
    assert_eq!(pins(&m), (1, 0));
    let saved = m.save().expect("a snapshot");

    // A fresh board, nobody touching it: the snapshot carries the press.
    let hosts2 = Arc::new(HostObjects::new());
    let mut restored = boot(&hosts2);
    restored.load(&saved).expect("it loads");
    assert_eq!(
        pins(&restored),
        (1, 0),
        "the restored pin is still grounded"
    );
    assert_eq!(
        restored.state_hash().expect("a hash"),
        m.state_hash().expect("a hash")
    );

    // A warm reset puts PUPDR back to zero but does not let go of the button,
    // and ground is still ground.
    m.reset(ResetKind::Warm);
    pull_up(&m);
    assert_eq!(pins(&m), (1, 0));
}

#[test]
fn a_recorded_press_replays_to_the_same_pins_and_the_same_state_hash() {
    let record = |recorder: &Arc<Recorder>| {
        let hosts = Arc::new(HostObjects::new());
        let pad = keys::open(&hosts, PORT).expect("open before the build");
        recorder
            .register(keys::channel(PORT), keys::sink(&pad))
            .expect("the buttons' door");
        let mut m = boot(&hosts);
        m.set_recorder(Arc::clone(recorder))
            .expect("a deterministic board takes a recorder");
        pull_up(&m);
        m
    };

    let recorder = Arc::new(Recorder::recording());
    let mut m = record(&recorder);
    // Key index 0 is `left`, held. Posted rather than pressed, so it travels
    // the recorded path.
    recorder
        .post(&keys::channel(PORT), &[0, 1])
        .expect("a registered channel");
    m.run_for(RUN).expect("it runs");
    assert_eq!(pins(&m), (0, 1));
    assert_eq!(recorder.log().len(), 1, "one press, one logged event");
    let hash = m.state_hash().expect("a hash");
    let at = m.now();

    let log =
        InputLog::decode(&recorder.log().encode().expect("the log encodes")).expect("and decodes");
    assert_eq!(log.events()[0].channel.to_string(), "keypad:buttons");
    let replay = Arc::new(Recorder::replaying(log));
    let mut replayed = record(&replay);
    replayed.run_for(RUN).expect("it runs");
    assert_eq!(replayed.now(), at);
    assert_eq!(pins(&replayed), (0, 1));
    assert_eq!(replayed.state_hash().expect("a hash"), hash);
    assert_eq!(replay.cursor(), 1);
}
