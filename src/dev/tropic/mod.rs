//! Tropic Square parts.
//!
//! | Module | Feature | Covers |
//! | --- | --- | --- |
//! | [`tropic01`] | `dev-tropic01` | the TROPIC01 secure element on SPI |
//!
//! `no_std + alloc`. [`tropic01`] pulls `purecrypto` for X25519, Ed25519,
//! P-256, AES-256-GCM, SHA-256/512, HMAC and KMAC, which is what the part's
//! secure channel and its key slots are made of.

#[cfg(feature = "dev-tropic01")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-tropic01")))]
pub mod tropic01;

use crate::core::error::Result;

/// Add every class in this module to a registry.
///
/// # Errors
///
/// [`crate::Error::Config`] if something already claimed one of the names.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    #[cfg(feature = "dev-tropic01")]
    tropic01::register(registry)?;
    let _ = registry;
    Ok(())
}

/// Bind every class in this module into the machine graph.
///
/// # Errors
///
/// [`crate::Error::Config`] if a class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    #[cfg(feature = "dev-tropic01")]
    tropic01::bind(bindings)?;
    let _ = bindings;
    Ok(())
}

/// What the validator should know about every class here.
#[must_use]
pub fn schemas() -> alloc::vec::Vec<crate::machine::validate::ClassSchema> {
    alloc::vec![
        #[cfg(feature = "dev-tropic01")]
        tropic01::schema(),
    ]
}
