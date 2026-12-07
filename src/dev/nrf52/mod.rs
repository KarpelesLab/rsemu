//! Nordic Semiconductor nRF52 peripherals (nRF52832, nRF52840).
//!
//! The blocks an nRF52 is built from, as separate device classes a `.machine`
//! file places at the addresses the Product Specification gives them. Every
//! one of them except the GPIO ports, the PPI and the NVMC is the same shape —
//! tasks, events, shortcuts and an interrupt per instance — so that shape is
//! written once, in [`periph`], and each class supplies only what is its own.
//!
//! | Module | Class | Covers |
//! | --- | --- | --- |
//! | [`periph`] | — | tasks, events, `SHORTS`, `INTEN`, the interrupt, EasyDMA, PPI publication, snapshot framing |
//! | [`gpio`] | `nrf.gpio` | GPIO P0/P1 and GPIOTE: pin configuration, SENSE/LATCH/DETECT, eight task and event channels, a wire per pin |
//! | [`ppi`] | `nrf.ppi` | the Programmable Peripheral Interconnect: 32 channels, forks, groups, the 12 pre-programmed channels |
//! | [`absent`] | `nrf.absent` | a block not modelled: reads zero, ignores writes |
//! | [`radio`] | `nrf.radio` | the 2.4 GHz RADIO at packet level: state machine, shortcuts, bit-rate timing, TIFS, EasyDMA, CRC, device address match |
//! | [`air`] | — | the RADIO's door to the embedder: packets out, packets in through the record/replay seam |
//! | [`ccm`] | `nrf.ccm` | CCM and AAR on ID 15: Bluetooth LE AES-CCM packets, resolvable-address resolution |
//! | [`ecb`] | `nrf.ecb` | AES-128 ECB by EasyDMA |
//! | [`egu`] | `nrf.egu` | EGU0–5 / SWI0–5: sixteen trigger tasks and their events |
//! | [`ficr`] | `nrf.ficr` | the factory page: part code, sizes, device ID and BLE roots from the seed |
//! | [`nvmc`] | `nrf.nvmc` | the NVMC and the flash and UICR it programs and erases |
//! | [`power`] | `nrf.power` | CLOCK and POWER: oscillator tasks, `RESETREAS`, retained registers, the reset inputs |
//! | [`rng`] | `nrf.rng` | the RNG: seeded, timed bytes |
//! | [`rtc`] | `nrf.rtc` | RTC0–2: 24-bit LFCLK counter, compares, `EVTEN` |
//! | [`serial`] | `nrf.serial` | a shared serial instance: UARTE/UART, SPIM, SPIS, TWIM by `ENABLE` |
//! | [`temp`] | `nrf.temp` | the die temperature sensor |
//! | [`timer`] | `nrf.timer` | TIMER0–4: timer and counter modes, prescaler, bit modes, compare/capture, shortcuts |
//! | [`wdt`] | `nrf.wdt` | the watchdog: reload requests, `TIMEOUT`, the chip reset |
//!
//! Not here: the analogue blocks, NFCT, I2S, PDM, PWM, QDEC, MWU, and on the
//! nRF52840 USBD, QSPI and CryptoCell; boards map them as `nrf.absent`.
//! `docs/platforms/nrf52.md` has the account.
//!
//! # Sources
//!
//! * Nordic **nRF52832 Product Specification** v1.4 and **nRF52840 Product
//!   Specification** v1.7, for behaviour; each module cites its chapter.
//! * Nordic's MDK, as shipped in **nrfx v4.7.1** (`bsp/stable/mdk/nrf52`:
//!   `nrf52.svd`, `nrf52840.svd`, `nrf52.h`, `nrf52840.h`, the vector
//!   headers), **BSD-3-Clause**, © 2010–2026 Nordic Semiconductor ASA — the
//!   licence was checked on the repository and on each file before it was
//!   opened — for register offsets, reset values and interrupt numbers. None
//!   of its code is reproduced.
//!
//! * For [`radio`], [`air`] and [`ccm`]: the **nRF52840 Product
//!   Specification** v1.1 (§6.20, §6.4, §6.2) and the MDK's `nrf52.svd` and
//!   `nrf52840.svd` as shipped in **nrfx 2.0.0** (BSD-3-Clause, © Nordic
//!   Semiconductor ASA); the **Bluetooth Core Specification** v5.4 for the
//!   CCM nonce and blocks (Vol 6 Part E §2), its sample data (Vol 6 Part C §1)
//!   and `ah` (Vol 3 Part H §2.2.2).
//!
//! No emulator source of any licence was consulted (`ROADMAP.md` §1).
//!
//! `no_std + alloc`, no `unsafe`. The feature brings `bus-spi` and `bus-i2c`
//! for the serial instances and `purecrypto` for the AES behind ECB, CCM and
//! AAR.

use alloc::vec::Vec;

use crate::core::error::Result;
use crate::machine::validate::ClassSchema;

/// The `register`/`bind`/`schemas` trio for a class whose block is built by
/// `$build(props)` and described by `$schema`.
macro_rules! glue {
    ($build:path, $schema:expr) => {
        /// Add [`CLASS`] to a registry.
        ///
        /// # Errors
        ///
        /// If the name is taken.
        pub fn register(registry: &mut crate::core::Registry) -> crate::core::error::Result<()> {
            registry.add(&CLASS)
        }

        /// Bind [`CLASS`] into the machine graph.
        ///
        /// # Errors
        ///
        /// If the class is already bound.
        pub fn bind(bindings: &mut crate::machine::Bindings) -> crate::core::error::Result<()> {
            bindings.bind(CLASS.name, |props| {
                Ok(alloc::sync::Arc::new($build(props)?))
            })
        }

        /// What the validator should know about the class.
        #[must_use]
        pub fn schemas() -> alloc::vec::Vec<crate::machine::validate::ClassSchema> {
            alloc::vec![$schema]
        }
    };
}

pub mod air;
pub mod periph;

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

classes! {
    absent,
    ccm,
    ecb,
    egu,
    ficr,
    gpio,
    nvmc,
    power,
    ppi,
    radio,
    rng,
    rtc,
    serial,
    temp,
    timer,
    wdt,
}

pub mod machines;

/// Register the nRF52 family with a
/// [`Catalog`](crate::machine::Catalog), under the family key `dev-nrf52`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
pub fn register(c: &mut crate::machine::Catalog) -> crate::core::Result<()> {
    c.family("dev-nrf52", |c| {
        c.add_classes(register_classes, bind, schemas())?;
        machines::register(c)?;
        Ok(())
    })
}
