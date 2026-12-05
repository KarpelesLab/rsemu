//! Placeholder for the K210 `sha256` block, filled in by its own change.

use alloc::vec::Vec;

use crate::core::error::Result;
use crate::machine::validate::ClassSchema;

/// Add this module's classes to a registry.
///
/// # Errors
///
/// If something already claimed one of the names.
pub fn register(_registry: &mut crate::core::Registry) -> Result<()> {
    Ok(())
}

/// Bind this module's classes into the machine graph.
///
/// # Errors
///
/// If one of the classes is already bound.
pub fn bind(_bindings: &mut crate::machine::Bindings) -> Result<()> {
    Ok(())
}

/// What the validator should know about this module's classes.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    Vec::new()
}
