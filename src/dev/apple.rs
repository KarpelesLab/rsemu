//! The `dev-apple` family's registration (`docs/split/design.md` §1.2,
//! row 43): the Apple 1's MC6821 and monitor socket, and the WDC parts of a
//! 6502 breadboard computer.
//!
//! The family spans two modules of [`crate::dev`], each under its own
//! feature, so its `register` lives here, always compiled, with one `#[cfg]`
//! arm per component.

pub mod machines;

/// Register the `dev-apple` components this build has with a
/// [`Catalog`](crate::machine::Catalog), under the family key `dev-apple`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
// Every component is optional, and a build with none of them still
// compiles this module.
#[allow(unused_variables)]
pub fn register(c: &mut crate::machine::Catalog) -> crate::core::Result<()> {
    c.family("dev-apple", |c| {
        #[cfg(feature = "dev-apple1")]
        c.add_classes(
            crate::dev::apple1::register,
            crate::dev::apple1::bind,
            crate::dev::apple1::schemas(),
        )?;
        #[cfg(feature = "dev-wdc")]
        c.add_classes(
            crate::dev::wdc::register,
            crate::dev::wdc::bind,
            crate::dev::wdc::schemas(),
        )?;
        machines::register(c)?;
        Ok(())
    })
}
