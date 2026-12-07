//! The `bus` family's registration (`docs/split/design.md` §1.2, row 5): the
//! bus components that are device classes of their own — the SPI controller
//! and the APB bridge.
//!
//! [`crate::bus`] is the family's module, but its root only declares the
//! bus modules, each under its own feature; the registration lives here,
//! always compiled, with one `#[cfg]` arm per component.

/// Register the bus classes this build has with a
/// [`Catalog`](crate::machine::Catalog), under the family key `bus`: its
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
    c.family("bus", |c| {
        #[cfg(feature = "dev-apb-bridge")]
        c.add_classes(
            crate::dev::apb_bridge::register,
            crate::dev::apb_bridge::bind,
            [crate::dev::apb_bridge::schema()],
        )?;
        #[cfg(feature = "bus-spi")]
        c.add_classes(
            crate::bus::spi::controller::register,
            crate::bus::spi::controller::bind,
            [crate::bus::spi::controller::schema()],
        )?;
        Ok(())
    })
}
