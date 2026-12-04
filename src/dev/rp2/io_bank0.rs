//! The RP2350 user IO bank (`IO_BANK0`, datasheet §9.11.1).
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x000 + 8n` | `GPIOn_STATUS` | read-only: `OUTTOPAD`, `OETOPAD`, `INFROMPAD`, `IRQTOPROC` |
//! | `0x004 + 8n` | `GPIOn_CTRL` | `FUNCSEL`, `OUTOVER`, `OEOVER`, `INOVER`, `IRQOVER`. Resets to `0x1f` |
//! | `0x200` | `IRQSUMMARY_{PROC0,PROC1,DORMANT_WAKE}_{SECURE,NONSECURE}{0,1}` | one bit per pin with an interrupt pending |
//! | `0x230` | `INTR0`–`INTR5` | raw events, four bits a pin; the edge bits are write-one-to-clear |
//! | `0x248` | `PROC0_INTE`/`INTF`/`INTS` `0`–`5` | enable, force, status for processor 0 |
//! | `0x290` | `PROC1_INTE`/`INTF`/`INTS` `0`–`5` | the same for processor 1 |
//! | `0x2d8` | `DORMANT_WAKE_INTE`/`INTF`/`INTS` `0`–`5` | the same for dormant wake |
//!
//! The register file decodes all 48 pins of the QFN-80 package; `pins` says
//! how many have a pad behind them — 30 on an RP2350A (QFN-60), the default.
//! A `CTRL` beyond that stores what is written and drives nothing, its
//! `STATUS` reads zero and it raises no event.
//!
//! This class **owns the pins**: `gpio0` … `gpio{pins-1}` are the machine's
//! GPIO pins, each bidirectional, and `irq0`/`irq1` are `IO_IRQ_BANK0` to
//! each processor (NVIC line 21) for the pins Secure code has, `irq_ns0`/
//! `irq_ns1` `IO_IRQ_BANK0_NS` (line 22) for those `ACCESSCTRL.GPIO_NSMASK`
//! grants to Non-secure code. A Non-secure access (or one from the core
//! `FORCE_CORE_NS` names) sees and changes only granted pins: another pin's
//! `CTRL`, `STATUS` and interrupt fields read zero and ignore writes
//! (§10.6.1). [`pins`](super::pins) has the whole pin
//! model — the mux, the pads, the isolation latches, the interrupts — and
//! says what is not modelled; `rp.pads` and `rp.sio` reach this bank by
//! naming this object.
//!
//! Given a clock — clk_sys — the block is also where the *time* of a pin is
//! kept: a peripheral whose output is a waveform (a PWM slice, a UART's TX)
//! has each edge put on its own cycle for as long as something observes the
//! pin, which a `wire` on it is one way of doing ([`pins`](super::pins),
//! "Waveforms"). Without a clock the pins carry levels only.
//!
//! ```text
//! object io_bank0 "rp.io-bank0" { clock = clk_sys }
//! map mem 0x40028000 size 0x4000 = io_bank0
//! wire io_bank0.irq0 -> cpu0.irq21
//! wire io_bank0.irq1 -> cpu1.irq21
//! wire io_bank0.irq_ns0 -> cpu0.irq22
//! wire io_bank0.irq_ns1 -> cpu1.irq22
//!
//! # A jumper: what GP2 drives, GP3 reads.
//! wire io_bank0.gpio2 -> io_bank0.gpio3
//!
//! # An LED, or anything else that only listens: the pin drives.
//! wire io_bank0.gpio25 -> led.in
//!
//! # A button to ground read through the pad's own pull-up (a one-key
//! # `keypad.matrix`, whose other conductor a second pin or a tie holds low).
//! # The net resolves itself, so "nobody is driving" is a state and the pull
//! # decides it; and there are two statements because a pin is bidirectional
//! # and a `wire` statement is not.
//! wire io_bank0.gpio15 -> button.col0 { pull = "none" }
//! wire button.col0 -> io_bank0.gpio15
//! ```
//!
//! `reset` is the input for `RESETS.RESET.IO_BANK0` (bit 6): its rising edge
//! returns every `GPIOn_CTRL` to `0x1f` and clears the interrupt enables,
//! forces and latched edges, so every pin stops being driven by a function;
//! the pads, the SIO's output words and the pins' outside levels are not
//! this block's and stay. [`pins`](super::pins), "The `RESETS` lines".
//!
//! Sources: the RP2350 datasheet §9; pico-sdk `hardware/regs/io_bank0.h`
//! (BSD-3-Clause). No emulator source of any licence was consulted.

use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{DeviceClass, PropertySpec};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::dev::rp2::pins::{IoBank, MAX_PINS, PinBank, PinNames, boxed};
use crate::dev::rp2::resetin;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

const CLASS_NAME: &str = "rp.io-bank0";
/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
/// 3: the chunk ends with the pins an embedder holds and the levels it holds
/// them at ([`PinBank::set_external`]), the pins a board pulls up, the
/// bank's place in its clock domain, and what each peripheral function last
/// presented to the mux.
/// 4: the tick up to which the edges of waveforms nobody observes are in
/// `INTR`, after the edge words.
const STATE_VERSION: u32 = 4;

/// How many user GPIOs an RP2350A (QFN-60) bonds out.
pub const RP2350A_PINS: usize = 30;

/// Validate `props` and build the block.
///
/// # Errors
///
/// [`Error::Property`](crate::core::error::Error::Property) for a `pins`
/// outside 1–48 or a property this class does not know.
pub fn new(props: &Props) -> Result<IoBank> {
    let mut r = props.reader();
    let pins = r.or_range("pins", RP2350A_PINS as u64, 1..=MAX_PINS as u64)?;
    r.finish()?;
    Ok(with_pins(pins as usize))
}

/// Build the block with `pins` user GPIOs.
#[must_use]
pub fn with_pins(pins: usize) -> IoBank {
    IoBank::new(&CLASS, PinBank::bank0(pins), PinNames::Bank("gpio"))
}

/// The `rp.io-bank0` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 IO_BANK0: the user GPIO pins, their function mux and their interrupts",
    properties: &[PropertySpec {
        name: "pins",
        kind: ValueKind::Uint,
        required: false,
        summary: "how many user GPIOs the package bonds out: 30 (RP2350A, the default) or 48",
    }],
    construct: |props| boxed(new(props)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(new(props)?)))
}

/// What the validator should know about `rp.io-bank0`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![resetin::port(
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("pins", ValueKind::Uint).range(1, MAX_PINS as u64))
            .region("")
            .region("regs")
            .port_bank("gpio", PortDir::InOut, MAX_PINS as u32)
            .port_bank("irq", PortDir::Out, 2)
            .port_bank("irq_ns", PortDir::Out, 2)
            .port(crate::dev::rp2::pins::DORMANT_WAKE_PIN, PortDir::Out),
    )]
}
