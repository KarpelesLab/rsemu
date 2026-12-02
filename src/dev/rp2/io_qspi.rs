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
//! `irq0`/`irq1` are `IO_IRQ_QSPI` to each processor (NVIC line 23). `reset`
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

use crate::core::device::DeviceClass;
use crate::core::error::Result;
use crate::core::props::Props;
use crate::dev::rp2::pins::{IoBank, PinBank, PinNames, boxed};
use crate::machine::validate::{ClassSchema, PortDir};

const CLASS_NAME: &str = "rp.io-qspi";
/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
/// 3: the chunk ends with the pins an embedder holds and the levels it holds
/// them at ([`PinBank::set_external`]), the pins a board pulls up, the
/// bank's place in its clock domain, and what each peripheral function last
/// presented to the mux.
const STATE_VERSION: u32 = 3;

/// The pins' port names, in pin order.
pub const PIN_NAMES: [&str; 8] = ["dp", "dm", "sclk", "ss", "sd0", "sd1", "sd2", "sd3"];

/// Which pin is QSPI chip select.
pub const PIN_SS: usize = 3;

/// Validate `props` and build the block.
///
/// # Errors
///
/// [`Error::Property`](crate::core::error::Error::Property) if a property
/// was given: this class takes none.
pub fn new(props: &Props) -> Result<IoBank> {
    props.reader().finish()?;
    Ok(build())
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
    properties: &[],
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
        .port_bank("irq", PortDir::Out, 2);
    for name in PIN_NAMES {
        schema = schema.port(name, PortDir::InOut);
    }
    vec![crate::dev::rp2::resetin::port(schema)]
}
