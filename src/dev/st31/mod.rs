//! The STMicroelectronics ST31H320 secure microcontroller.
//!
//! A contact-only (ISO 7816) secure MCU around an Arm SecurCore SC000. The
//! classes here are its blocks, and `machines/st31h320-chip.machine` puts
//! them together; `docs/platforms/st31h320.md` has the account of the chip,
//! what is modelled, and what was measured on silicon. Where a measurement
//! and the hardware notes disagree, the measurement wins.
//!
//! | Class | Module | Block |
//! | --- | --- | --- |
//! | `st31.core` | [`core`] | `cpu.arm.v7m` (`part = "sc000"`) with the vendor entry points serviced in Rust |
//! | `st31.rom` | [`rom`] | the readable boot ROM, or a stand-in vector table, and the hidden ROM behind it |
//! | `st31.nvm` | [`nvm`] | user flash, the system area, protected flash and OTP, and the flash controller |
//! | `st31.sec` | [`sec`] | the security controller: resets, the TRNG, address errors, the NMI |
//! | `st31.timer` | [`timer`] | one of the three general-purpose timers |
//! | `st31.wdt` | [`wdt`] | the watchdog |
//! | `st31.crc` | [`crc`] | the CRC unit |
//! | `st31.aes` | [`aes`] | the AES engine |
//! | `st31.edes` | [`edes`] | the DES/3DES engine |
//! | `st31.nescrypt` | [`nescrypt`] | the NESCRYPT big-number coprocessor and its RAM |
//! | `st31.iart` | [`iart`] | the ISO 7816 IART on IO0, as a byte-level uart link |
//! | `st31.clk`, `st31.sysinfo`, `st31.stby`, `st31.cs` | [`regfile`] | the register files that only hold state |
//!
//! [`common`] and [`sysarea`] are helpers: the shared register/pin plumbing,
//! and the stand-in system area used when a board has no image of it.

pub mod aes;
pub mod common;
pub mod core;
pub mod crc;
pub mod edes;
pub mod iart;
pub mod nescrypt;
pub mod nvm;
pub mod regfile;
pub mod rom;
pub mod sec;
pub mod sysarea;
pub mod timer;
pub mod wdt;

use alloc::vec::Vec;

use crate::core::Registry;
use crate::core::error::Result;
use crate::machine::Bindings;
use crate::machine::validate::ClassSchema;

/// Add every ST31 class to `registry`.
///
/// # Errors
///
/// If a name is already taken.
pub fn register(registry: &mut Registry) -> Result<()> {
    crc::register(registry)?;
    core::register(registry)?;
    nescrypt::register(registry)?;
    regfile::register(registry)?;
    iart::register(registry)?;
    rom::register(registry)?;
    nvm::register(registry)?;
    edes::register(registry)?;
    aes::register(registry)?;
    sec::register(registry)?;
    wdt::register(registry)?;
    timer::register(registry)?;
    Ok(())
}

/// Bind every ST31 class.
///
/// # Errors
///
/// If a class is already bound.
pub fn bind(bindings: &mut Bindings) -> Result<()> {
    crc::bind(bindings)?;
    core::bind(bindings)?;
    nescrypt::bind(bindings)?;
    regfile::bind(bindings)?;
    iart::bind(bindings)?;
    rom::bind(bindings)?;
    nvm::bind(bindings)?;
    edes::bind(bindings)?;
    aes::bind(bindings)?;
    sec::bind(bindings)?;
    wdt::bind(bindings)?;
    timer::bind(bindings)?;
    Ok(())
}

/// Every ST31 class's schema, for the validator.
pub fn schemas() -> Vec<ClassSchema> {
    let mut out = alloc::vec![
        crc::schema(),
        core::schema(),
        nescrypt::schema(),
        iart::schema(),
        rom::schema(),
        nvm::schema(),
        edes::schema(),
        aes::schema(),
        sec::schema(),
        wdt::schema(),
        timer::schema(),
    ];
    out.extend(regfile::schemas());
    out
}
