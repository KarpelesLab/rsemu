//! Kendryte K210 peripherals.
//!
//! The blocks of the K210 — a dual-core RV64GC SoC from Canaan, the chip
//! under the Sipeed Maix modules, the M5StickV and the other boards Krux runs
//! on — as separate device classes a `.machine` file places at the addresses
//! the datasheet gives them. `machines/k210.machine` is that file. The two
//! processors are `cpu.riscv` with `part = "k210"`, and the CLINT and PLIC are
//! [`crate::dev::riscv`]'s.
//!
//! | Module | Class | Covers |
//! | --- | --- | --- |
//! | [`sysctl`] | `k210.sysctl` | PLL0–2, clock selects, dividers and gates, soft and peripheral resets, the DMA handshake selector |
//! | [`fpioa`] | `k210.fpioa` | the field-programmable IO array: 48 pads, each muxed to one of 256 functions |
//! | [`gpiohs`] | `k210.gpiohs` | the 32 high-speed GPIOs and their per-pin interrupts |
//! | [`gpio`] | `k210.gpio` | the 8 DW_apb_gpio pins |
//! | [`uarths`] | `k210.uarths` | the high-speed UART |
//! | [`uart`] | `k210.uart` | UART1–3, DW_apb_uart (16550-class) |
//! | [`i2c`] | `k210.i2c` | I2C0–2, DW_apb_i2c |
//! | [`spi`] | `k210.spi` | SPI0, SPI1 and SPI3, DW_apb_ssi masters, with the LCD and flash paths |
//! | [`dmac`] | `k210.dmac` | the six-channel DW_axi_dmac |
//! | [`timer`] | `k210.timer` | TIMER0–2, DW_apb_timers with four channels each |
//! | [`wdt`] | `k210.wdt` | WDT0/WDT1, DW_apb_wdt |
//! | [`rtc`] | `k210.rtc` | the real-time clock |
//! | [`sha256`] | `k210.sha256` | the SHA-256 accelerator |
//! | [`aes`] | `k210.aes` | the AES accelerator |
//! | [`otp`] | `k210.otp` | the one-time-programmable fuse block |
//! | [`dvp`] | `k210.dvp` | the digital video port and its SCCB master |
//! | [`boot`] | `k210.boot` | the mask ROM, behaviourally: load the image from SPI flash and start the harts |
//!
//! # Sources
//!
//! * The **Kendryte K210 datasheet** (Canaan) for the memory map, the
//!   interrupt table and each block's behaviour.
//! * The **Kendryte standalone SDK** (Copyright 2018 Canaan Inc.,
//!   Apache-2.0), `lib/bsp/include/platform.h` and
//!   `lib/drivers/include/*.h`, for register offsets, field layouts and the
//!   interrupt and DMA-request numbering, and its drivers for how firmware
//!   drives each block. None of its code is reproduced.
//! * The Synopsys DW_apb_ssi, DW_apb_i2c, DW_apb_uart, DW_apb_timers and
//!   DW_axi_dmac databooks for the DesignWare blocks.
//!
//! No emulator source of any licence was consulted (`ROADMAP.md` §1).

use alloc::vec::Vec;

use crate::core::error::Result;
use crate::machine::validate::ClassSchema;

/// Declare the class modules and the three aggregators over them. One name
/// per line, so that two changes adding a block each touch different lines.
macro_rules! classes {
    ($($module:ident,)*) => {
        $(pub mod $module;)*

        /// Add every class in this module to a registry.
        ///
        /// # Errors
        ///
        /// If something already claimed one of the names.
        pub fn register_classes(registry: &mut crate::core::Registry) -> Result<()> {
            $($module::register(registry)?;)*
            Ok(())
        }

        /// Bind every class in this module into the machine graph.
        ///
        /// # Errors
        ///
        /// If one of the classes is already bound.
        pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
            $($module::bind(bindings)?;)*
            Ok(())
        }

        /// What the validator should know about every class here.
        #[must_use]
        pub fn schemas() -> Vec<ClassSchema> {
            let mut out = Vec::new();
            $(out.extend($module::schemas());)*
            out
        }
    };
}

pub(crate) mod digest;
pub(crate) mod printf;

classes! {
    sysctl,
    fpioa,
    gpiohs,
    gpio,
    uarths,
    uart,
    i2c,
    spi,
    dmac,
    timer,
    wdt,
    rtc,
    sha256,
    aes,
    otp,
    dvp,
    boot,
}

/// What every block's snapshot test does: save `saved`, load it into
/// `restored`. The caller then compares the two.
#[cfg(test)]
pub(crate) fn round_trip(
    saved: &dyn crate::core::device::Device,
    restored: &dyn crate::core::device::Device,
) {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    let class = saved.class();
    let mut shape = MachineShape::new();
    shape.add_device("dev", class.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("dev", class.name, class.version).unwrap();
        saved.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("dev", class.name, class.version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();
    restored.after_load();
}

pub mod machines;

/// Register the K210 family with a
/// [`Catalog`](crate::machine::Catalog), under the family key `dev-k210`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
pub fn register(c: &mut crate::machine::Catalog) -> crate::core::Result<()> {
    c.family("dev-k210", |c| {
        c.add_classes(register_classes, bind, schemas())?;
        machines::register(c)?;
        Ok(())
    })
}
