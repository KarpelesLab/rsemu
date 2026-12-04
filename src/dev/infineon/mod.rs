//! Infineon parts.
//!
//! | Module | Feature | Covers |
//! | --- | --- | --- |
//! | [`optiga`] | `dev-optiga` | the OPTIGA™ Trust M secure element on I²C |
//!
//! `no_std + alloc`. [`optiga`] pulls `purecrypto` for SHA-2, HMAC, AES and
//! P-256, as the ATECC secure element in `dev::atmel` does.

#[cfg(feature = "dev-optiga")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-optiga")))]
pub mod optiga;

use crate::core::error::Result;

/// Add every class in this module to a registry.
///
/// # Errors
///
/// [`crate::Error::Config`] if something already claimed one of the names.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    #[cfg(feature = "dev-optiga")]
    optiga::register(registry)?;
    let _ = registry;
    Ok(())
}

/// Bind every class in this module into the machine graph.
///
/// # Errors
///
/// [`crate::Error::Config`] if a class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    #[cfg(feature = "dev-optiga")]
    optiga::bind(bindings)?;
    let _ = bindings;
    Ok(())
}

/// What the validator should know about every class here.
#[must_use]
pub fn schemas() -> alloc::vec::Vec<crate::machine::validate::ClassSchema> {
    alloc::vec![
        #[cfg(feature = "dev-optiga")]
        optiga::schema(),
    ]
}
