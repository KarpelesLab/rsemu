//! UltraChip display controllers.
//!
//! | Module | Feature | Covers |
//! | --- | --- | --- |
//! | [`uc81xx`] | `dev-uc81xx` | a UC81xx-class SPI e-paper timing controller: windowed grey image memory and a timed refresh |
//!
//! A **smart panel** like the ones in [`crate::dev::solomon`]: the picture
//! lives in the controller, which is what [`crate::dev::lcd::panel`] is for.
//! Unlike them it has two pictures — image memory and the glass — and a
//! refresh that takes time.
//!
//! `no_std + alloc`, no dependencies, and nothing here names a colour space or
//! a host facility.

#[cfg(feature = "dev-uc81xx")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-uc81xx")))]
pub mod uc81xx;

use crate::core::error::Result;

/// Add every class in this module to a registry.
///
/// # Errors
///
/// [`crate::Error::Config`] if something already claimed a name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    #[cfg(feature = "dev-uc81xx")]
    uc81xx::register(registry)?;
    let _ = registry;
    Ok(())
}

/// Bind every class in this module into the machine graph.
///
/// # Errors
///
/// [`crate::Error::Config`] if a class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    #[cfg(feature = "dev-uc81xx")]
    uc81xx::bind(bindings)?;
    let _ = bindings;
    Ok(())
}

/// What the validator should know about this module's classes.
#[must_use]
pub fn schemas() -> alloc::vec::Vec<crate::machine::validate::ClassSchema> {
    #[cfg(feature = "dev-uc81xx")]
    return alloc::vec![uc81xx::schema()];
    #[cfg(not(feature = "dev-uc81xx"))]
    alloc::vec::Vec::new()
}
