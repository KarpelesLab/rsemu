//! A GPIO driving a device's input pin through a `wire` statement reaches the
//! pin (#232).
//!
//! A machine's nets hold every sink **weakly** (`core::device`), so a device
//! whose `sink` built the pin on the fly and kept nothing handed the net a
//! reference that was dead before the first edge: the wire delivered to
//! nothing and the pin never moved. Unit tests that called `set_level` on the
//! sink they were handed could not see it — they held the only strong
//! reference. These tests go through a built machine instead: each part is
//! spliced into the shipped `stm32f427` board with one of its inputs wired to
//! a port D pin, and the pin is moved by ordinary bus writes to `GPIOD_BSRR`.
//!
//! Sources: ST **RM0090** §7.3.10 (`RCC_AHB1ENR`), §8.4.1 (`GPIOx_MODER`),
//! §8.4.5 (`GPIOx_IDR`) and §8.4.7 (`GPIOx_BSRR`); base addresses from ST
//! CMSIS `stm32f427xx.h` (Apache-2.0).

#![cfg(feature = "machine-stm32f427")]
// A build with only some of the parts leaves the shared helpers unused.
#![allow(dead_code)]

use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::device::ResetKind;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::machine::{Bindings, Machine, catalog};

/// SP at the top of SRAM, PC = 0x08000008 | 1, then `b .`.
const IDLE: [u8; 10] = [0x00, 0x00, 0x02, 0x20, 0x09, 0x00, 0x00, 0x08, 0xfe, 0xe7];

const RCC_AHB1ENR: u64 = 0x4002_3830;
const GPIOD: u64 = 0x4002_0c00;
const MODER: u64 = 0x00;
const IDR: u64 = 0x10;
const BSRR: u64 = 0x18;

/// The shipped board with `extra` spliced in before its closing brace.
fn board(extra: &str) -> String {
    let entry = catalog::machine("stm32f427").expect("this build ships the board");
    let end = entry.source.rfind('}').expect("a machine block");
    format!("{}{extra}{}", &entry.source[..end], &entry.source[end..])
}

/// Build the board with `extra`, letting `intercept` capture what it builds.
fn boot(name: &str, extra: &str, intercept: impl FnOnce(&mut Bindings)) -> Machine {
    let mut options = catalog::build_options().expect("the catalog agrees with itself");
    options.realize.media.insert("firmware", IDLE.to_vec());
    intercept(&mut options.bindings);
    let registry = catalog::registry().expect("a registry");
    let mut m = rsemu::machine::build(name, &board(extra), &registry, &options)
        .unwrap_or_else(|e| panic!("the board does not realize: {e}"));
    m.reset(ResetKind::Cold);
    m.sweep();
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

/// Clock port D and make each of `pins` a push-pull output, driven high
/// before its mode is set so no pin ever glitches low.
fn outputs(m: &Machine, pins: &[u32]) {
    wr(m, RCC_AHB1ENR, rd(m, RCC_AHB1ENR) | 1 << 3);
    let mut moder = rd(m, GPIOD + MODER);
    for &n in pins {
        wr(m, GPIOD + BSRR, 1 << n);
        moder = moder & !(3 << (2 * n)) | 1 << (2 * n);
    }
    wr(m, GPIOD + MODER, moder);
}

/// Drive PD`n` to `high`, and check `IDR` agrees.
fn drive(m: &Machine, n: u32, high: bool) {
    wr(m, GPIOD + BSRR, if high { 1 << n } else { 1 << (n + 16) });
    assert_eq!(rd(m, GPIOD + IDR) >> n & 1, u64::from(high), "PD{n}");
}

/// `infineon.optiga`'s `rst` and `vcc`: the issue's own reproduction.
#[cfg(feature = "dev-optiga")]
#[test]
fn a_gpio_holds_the_optiga_in_reset_through_a_wire() {
    use rsemu::dev::infineon::optiga::Optiga;

    let parts: Arc<Captured<Optiga>> = Arc::new(Captured::new());
    let build = || {
        let kept = Arc::clone(&parts);
        boot(
            "stm32f427-optiga-rst",
            r#"
  object optiga "infineon.optiga" { bus = "i2c2", seed = 7 }
  wire gpiod.p9  -> optiga.rst
  wire gpiod.p10 -> optiga.vcc
"#,
            move |b| {
                b.replace("infineon.optiga", move |props| {
                    let part = Arc::new(Optiga::new(props)?);
                    kept.push(&part);
                    Ok(part)
                });
            },
        )
    };
    let m = build();
    let optiga = parts.last().expect("the binding captured the part");

    outputs(&m, &[9, 10]);
    assert!(!optiga.held_in_reset(), "both pins high");
    drive(&m, 9, false);
    assert!(optiga.held_in_reset(), "PD9 low holds RST low");
    drive(&m, 9, true);
    assert!(!optiga.held_in_reset(), "PD9 high releases it");
    drive(&m, 10, false);
    assert!(optiga.held_in_reset(), "PD10 low takes the supply away");
    drive(&m, 10, true);
    assert!(!optiga.held_in_reset());

    // Saved held in reset and loaded into a fresh board: still held, and its
    // own GPIO still reaches the pin.
    drive(&m, 9, false);
    let bytes = m.save().expect("the board saves");
    let mut other = build();
    let restored = parts.last().expect("the binding captured the second part");
    assert!(!Arc::ptr_eq(&optiga, &restored));
    other
        .load(&bytes)
        .expect("a fresh board loads the snapshot");
    assert!(restored.held_in_reset(), "held across the round trip");
    assert_eq!(
        other.save().expect("saves again"),
        bytes,
        "an identical state"
    );
    drive(&other, 9, true);
    assert!(
        !restored.held_in_reset(),
        "PD9 high releases the restored part"
    );
}

/// `camera.sensor`'s `pwdn` and `resetb`, as `m5stickv.machine` wires them.
#[cfg(feature = "dev-camera")]
#[test]
fn a_gpio_powers_down_and_resets_a_camera_sensor_through_a_wire() {
    use rsemu::dev::camera::{CameraSensor, Sensor};

    let parts: Arc<Captured<Sensor>> = Arc::new(Captured::new());
    let kept = Arc::clone(&parts);
    let m = boot(
        "stm32f427-camera-pins",
        r#"
  object cam "camera.sensor" { model = "ovm7690", bus = "i2c2" }
  wire gpiod.p11 -> cam.pwdn
  wire gpiod.p12 -> cam.resetb
"#,
        move |b| {
            b.replace("camera.sensor", move |props| {
                let part = Arc::new(Sensor::new(props)?);
                kept.push(&part);
                Ok(part)
            });
        },
    );
    let cam = parts.last().expect("the binding captured the sensor");

    outputs(&m, &[11, 12]);
    drive(&m, 11, false);
    assert!(cam.core().frame().is_some(), "powered and out of reset");
    drive(&m, 11, true);
    assert!(cam.core().frame().is_none(), "PD11 high powers it down");
    drive(&m, 11, false);
    assert!(cam.core().frame().is_some());
    drive(&m, 12, false);
    assert!(cam.core().frame().is_none(), "PD12 low holds it in reset");
    drive(&m, 12, true);
    assert!(cam.core().frame().is_some());
}

/// `snes.ppu`'s `EXTLATCH`: a falling edge latches the counters (`STAT78`
/// bit 6). No shipped board wires the pin, so the GPIO stands in for the
/// controller port's line.
#[cfg(feature = "dev-snes")]
#[test]
fn a_gpio_latches_the_snes_ppu_counters_through_a_wire() {
    use rsemu::dev::snes::ppu::{STAT78, SnesPpu};

    let parts: Arc<Captured<SnesPpu>> = Arc::new(Captured::new());
    let kept = Arc::clone(&parts);
    let m = boot(
        "stm32f427-snes-extlatch",
        r#"
  object ppu "snes.ppu" { clock = hclk }
  wire gpiod.p13 -> ppu.extlatch
"#,
        move |b| {
            b.replace("snes.ppu", move |props| {
                let part = Arc::new(SnesPpu::from_props(props)?);
                kept.push(&part);
                Ok(part)
            });
        },
    );
    let ppu = parts.last().expect("the binding captured the PPU");

    assert_eq!(ppu.peek_register(STAT78, 0) & 0x40, 0, "nothing latched");
    outputs(&m, &[13]);
    drive(&m, 13, false);
    assert_eq!(
        ppu.peek_register(STAT78, 0) & 0x40,
        0x40,
        "the falling edge on PD13 latched the counters"
    );
}
