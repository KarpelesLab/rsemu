//! The RP2350 QSPI IO bank (`IO_QSPI`, datasheet §9.11.2).
//!
//! [`io_bank0`](super::io_bank0)'s shape for the eight pins that are not
//! user GPIOs, in this order — which is also their order in the top byte of
//! the SIO's `GPIO_HI_*` registers:
//!
//! | Pin | Port | `STATUS`/`CTRL` at | `GPIO_HI_*` bit |
//! | --- | --- | --- | --- |
//! | 0 | `dp` | `0x00` | 24 (USB DP) |
//! | 1 | `dm` | `0x08` | 25 (USB DM) |
//! | 2 | `sclk` | `0x10` | 26 |
//! | 3 | `ss` | `0x18` | 27 (QSPI CSn) |
//! | 4–7 | `sd0`–`sd3` | `0x20`–`0x38` | 28–31 |
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x200` | `IRQSUMMARY_{PROC0,PROC1,DORMANT_WAKE}_{SECURE,NONSECURE}` |
//! | `0x218` | `INTR` |
//! | `0x21c` | `PROC0_INTE`, `INTF`, `INTS` |
//! | `0x228` | `PROC1_INTE`, `INTF`, `INTS` |
//! | `0x234` | `DORMANT_WAKE_INTE`, `INTF`, `INTS` |
//!
//! `irq0`/`irq1` are `IO_IRQ_QSPI` to each processor (NVIC line 23), and
//! `irq_ns0`/`irq_ns1` `IO_IRQ_QSPI_NS` (line 24) for the pins granted to
//! Non-secure code, as for `rp.io-bank0`. `reset`
//! is the input for `RESETS.RESET.IO_QSPI` (bit 7), exactly as
//! [`io_bank0`](super::io_bank0)'s is for its own bit.
//!
//! **The flash is not behind these pins.** Function 0 here is the XIP
//! interface (QMI), and like every function but the SIO's it is not routed
//! through the pin model: QMI talks to its flash directly. What these pins
//! are for is what firmware *reads* off them. `ss` comes up pulled high with
//! its input enabled, so the SIO's `GPIO_HI_IN` bit 27 reads 1 — the boot
//! ROM samples it 21 times and takes the BOOTSEL path if it is low. A board
//! with a BOOTSEL button wires it to `ss`; `sd1` is the one the ROM reads to
//! choose UART over USB boot.
//!
//! `bootsel = true` is that button held down, for a board with no net to
//! build one from: `ss` is driven low from outside the chip
//! ([`PinBank::set_external`]) for as long as the object lives. A Pico's
//! button grounds CSn through a resistor, which overrules the pad's pull-up
//! and nothing else — and nothing else is modelled on this pin, because the
//! flash is not behind it. Datasheet §5.2.8 has the ROM enter BOOTSEL when
//! it finds QSPI CSn low as it boots. It is a property rather than state: a
//! snapshot does not carry it, and a machine built with it holds the pin
//! whatever it is restored from.
//!
//! `uart-boot = true` is the other strap the ROM reads (§5.8): `ss` held
//! low *and* `sd1` held high from outside, which selects the UART
//! bootloader on SD2 (TX) and SD3 (RX) instead of USB. Like `bootsel`, a
//! property and not state.
//!
//! USB DP and DM have no pad control register; their pads are modelled with
//! the input enabled, no pull and no isolation.
//!
//! ```text
//! object io_qspi "rp.io-qspi" { }
//! map mem 0x40030000 size 0x4000 = io_qspi
//! wire io_qspi.irq0 -> cpu0.irq23
//! wire io_qspi.irq1 -> cpu1.irq23
//! ```
//!
//! Sources: the RP2350 datasheet §9.3 and §9.11.2; pico-sdk
//! `hardware/regs/io_qspi.h` (BSD-3-Clause). No emulator source of any
//! licence was consulted.

use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{DeviceClass, PropertySpec};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::dev::rp2::pins::{IoBank, PinBank, PinNames, boxed};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

const CLASS_NAME: &str = "rp.io-qspi";
/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
/// 3: the chunk ends with the pins an embedder holds and the levels it holds
/// them at ([`PinBank::set_external`]), the pins a board pulls up, the
/// bank's place in its clock domain, and what each peripheral function last
/// presented to the mux.
/// 4: the tick up to which the edges of waveforms nobody observes are in
/// `INTR`, after the edge words.
const STATE_VERSION: u32 = 4;

/// The pins' port names, in pin order.
pub const PIN_NAMES: [&str; 8] = ["dp", "dm", "sclk", "ss", "sd0", "sd1", "sd2", "sd3"];

/// Which pin is QSPI chip select.
pub const PIN_SS: usize = 3;
/// Which pin is QSPI SD1, the UART-boot strap.
pub const PIN_SD1: usize = 5;

/// Validate `props` and build the block.
///
/// # Errors
///
/// [`Error::Property`](crate::core::error::Error::Property) if `bootsel` is
/// not a boolean, or a property this class does not know was given.
pub fn new(props: &Props) -> Result<IoBank> {
    let mut r = props.reader();
    let bootsel = r.or("bootsel", false)?;
    let uart_boot = r.or("uart-boot", false)?;
    r.finish()?;
    let io = build();
    if uart_boot {
        io.bank().set_external(PIN_SD1, Some(true));
    }
    if bootsel || uart_boot {
        // No wire is connected yet, so this moves nothing outside the bank.
        io.bank().set_external(PIN_SS, Some(false));
    }
    Ok(io)
}

/// Build the block.
#[must_use]
pub fn build() -> IoBank {
    IoBank::new(&CLASS, PinBank::qspi(), PinNames::Named(&PIN_NAMES))
}

/// The `rp.io-qspi` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 IO_QSPI: the USB DP/DM and QSPI pins, their function mux and interrupts",
    properties: &[PropertySpec {
        name: "bootsel",
        kind: ValueKind::Bool,
        required: false,
        summary: "the BOOTSEL button is held: QSPI CSn is pulled low from outside (default false)",
    },
    PropertySpec {
        name: "uart-boot",
        kind: ValueKind::Bool,
        required: false,
        summary: "the UART boot strap: QSPI CSn held low and SD1 held high from outside, so the \
                  boot ROM's UART bootloader runs on SD2/SD3 (default false)",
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

/// What the validator should know about `rp.io-qspi`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .region("")
        .region("regs")
        .prop(PropSchema::new("bootsel", ValueKind::Bool))
        .prop(PropSchema::new("uart-boot", ValueKind::Bool))
        .port_bank("irq", PortDir::Out, 2)
        .port_bank("irq_ns", PortDir::Out, 2)
        .port(crate::dev::rp2::pins::DORMANT_WAKE_PIN, PortDir::Out);
    for name in PIN_NAMES {
        schema = schema.port(name, PortDir::InOut);
    }
    vec![crate::dev::rp2::resetin::port(schema)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::{Device, ResetKind};
    use crate::core::space::MemAttrs;

    fn with(bootsel: bool) -> IoBank {
        new(&Props::new().with("bootsel", bootsel)).unwrap()
    }

    /// CSn reads high off its reset pull-up, and low while the button holds
    /// it — through a reset too, because a button is not the chip's state.
    #[test]
    fn the_bootsel_button_holds_chip_select_low() {
        let ss = 1u64 << PIN_SS;
        let free = with(false);
        let idle = free.bank().inputs(MemAttrs::DEFAULT);
        assert_ne!(idle & ss, 0);

        let held = with(true);
        assert_eq!(held.bank().inputs(MemAttrs::DEFAULT), idle & !ss);
        held.reset(ResetKind::Cold);
        assert_eq!(held.bank().inputs(MemAttrs::DEFAULT), idle & !ss);
    }

    #[test]
    fn an_unknown_property_is_refused() {
        assert!(new(&Props::new().with("button", true)).is_err());
    }
}
