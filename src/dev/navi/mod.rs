//! Peers on the Toyota Alphard navigation unit's boards that are not SoC
//! peripherals: the chips the Aisin computer board talks to over its serial
//! lines, modelled as far as the SoC can observe them.
//!
//! | Module | Class | Covers |
//! | --- | --- | --- |
//! | [`psc`] | `navi.psc` | the base board MCU's power-supply-control protocol peer |
//! | [`dcdcad`] | `navi.dcdcad` | the DC-DC/ADC monitor on HSPI channel 0 |
//! | [`kwiboot`] | `navi.kwiboot` | boots the product system from a `LOADING.KWI`, no flash needed |
//! | [`scac`] | `navi.scac` | the SCAC security coprocessor, present and holding no keys |
//! | [`tab`] | `navi.tab` | the audio microcontroller on TAB-II: panel keys and steering switches |
//!
//! [`kwi`] reads the KWI container `kwiboot` boots from.

use alloc::vec::Vec;

use crate::core::error::Result;
use crate::machine::validate::ClassSchema;

pub mod dcdcad;
pub mod input;
pub mod kwi;
pub mod kwiboot;
pub mod psc;
pub mod scac;
pub mod tab;

pub use dcdcad::Dcdcad;
pub use kwiboot::KwiBoot;
pub use psc::Psc;
pub use scac::Scac;
pub use tab::Tab;

/// Register the navigation unit's board parts with a
/// [`Catalog`](crate::machine::Catalog), under the family key `dev-navi`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
pub fn register(c: &mut crate::machine::Catalog) -> crate::core::Result<()> {
    c.family("dev-navi", |c| {
        c.add_classes(register_classes, bind, schemas())?;
        psc::migrations(c.migrations_mut())?;
        c.add_input_hook(input::HOOK);
        Ok(())
    })
}

/// Add every class here to a registry.
///
/// # Errors
///
/// If something already claimed one of the names.
pub fn register_classes(registry: &mut crate::core::Registry) -> Result<()> {
    psc::register(registry)?;
    kwiboot::register(registry)?;
    scac::register(registry)?;
    tab::register(registry)?;
    dcdcad::register(registry)
}

/// Bind every class here into the machine graph.
///
/// # Errors
///
/// If one of the names is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    psc::bind(bindings)?;
    kwiboot::bind(bindings)?;
    scac::bind(bindings)?;
    tab::bind(bindings)?;
    dcdcad::bind(bindings)
}

/// Every class's validator schema.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    alloc::vec![
        psc::schema(),
        dcdcad::schema(),
        kwiboot::schema(),
        scac::schema()
    ]
}
