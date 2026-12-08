//! The `dev-secure` family's registration (`docs/split/design.md` §1.2,
//! row 27): secure elements and NFC — the Atmel EEPROM and ATECC, OPTIGA,
//! TROPIC01, the DS28C36, the ST31 and the ST25/ST21 NFC parts.
//!
//! The family spans several modules of [`crate::dev`], none of which is
//! compiled for every member, so its `register` lives here, always compiled,
//! with one `#[cfg]` arm per component.

pub mod machines;

/// Register the `dev-secure` components this build has with a
/// [`Catalog`](crate::machine::Catalog), under the family key `dev-secure`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
// Every component is optional, and a build with none still compiles this
// module.
#[allow(unused_variables)]
pub fn register(c: &mut crate::machine::Catalog) -> crate::core::Result<()> {
    c.family("dev-secure", |c| {
        #[cfg(any(feature = "dev-at24c", feature = "dev-atecc"))]
        c.add_classes(
            crate::dev::atmel::register,
            crate::dev::atmel::bind,
            crate::dev::atmel::schemas(),
        )?;
        #[cfg(feature = "dev-st25dv")]
        c.add_classes(
            crate::dev::st25dv::register,
            crate::dev::st25dv::bind,
            [crate::dev::st25dv::schema()],
        )?;
        #[cfg(feature = "dev-st25r3916")]
        c.add_classes(
            crate::dev::st25r3916::register,
            crate::dev::st25r3916::bind,
            [crate::dev::st25r3916::schema()],
        )?;
        #[cfg(feature = "dev-optiga")]
        c.add_classes(
            crate::dev::infineon::register,
            crate::dev::infineon::bind,
            crate::dev::infineon::schemas(),
        )?;
        #[cfg(feature = "dev-tropic01")]
        c.add_classes(
            crate::dev::tropic::register,
            crate::dev::tropic::bind,
            crate::dev::tropic::schemas(),
        )?;
        #[cfg(feature = "dev-ds28c36")]
        c.add_classes(
            crate::dev::ds28c36::register,
            crate::dev::ds28c36::bind,
            [crate::dev::ds28c36::schema()],
        )?;
        #[cfg(feature = "dev-st31")]
        c.add_classes(
            crate::dev::st31::register,
            crate::dev::st31::bind,
            crate::dev::st31::schemas(),
        )?;
        #[cfg(feature = "dev-st21nfc")]
        c.add_classes(
            crate::dev::st21nfc::register,
            crate::dev::st21nfc::bind,
            [crate::dev::st21nfc::schema()],
        )?;
        #[cfg(feature = "dev-atecc")]
        crate::dev::atmel::atecc::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-st25dv")]
        crate::dev::st25dv::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-optiga")]
        crate::dev::infineon::optiga::migrations(c.migrations_mut())?;
        machines::register(c)?;
        Ok(())
    })
}
