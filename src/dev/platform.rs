//! The `dev-platform` family's registration (`docs/split/design.md` §1.2,
//! row 22): the generic boards' devices — the RISC-V and AArch64 `virt`
//! boards' interrupt controllers and device-tree generators, virtio, the
//! 16550, the watchdog pin, the Linux boot stubs and printk sink, and the
//! NE2000.
//!
//! The family spans several modules of [`crate::dev`], none of which is
//! compiled for every member, so its `register` lives here, always compiled,
//! with one `#[cfg]` arm per component.

pub mod machines;

/// Register the `dev-platform` components this build has with a
/// [`Catalog`](crate::machine::Catalog), under the family key `dev-platform`: its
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
    c.family("dev-platform", |c| {
        #[cfg(feature = "dev-arm")]
        c.add_classes(
            crate::dev::arm::register,
            crate::dev::arm::bind,
            crate::dev::arm::schemas(),
        )?;
        #[cfg(feature = "dev-riscv")]
        c.add_classes(
            crate::dev::riscv::register,
            crate::dev::riscv::bind,
            crate::dev::riscv::schemas(),
        )?;
        #[cfg(feature = "dev-virtio")]
        c.add_classes(
            crate::dev::virtio::register,
            crate::dev::virtio::bind,
            crate::dev::virtio::schemas(),
        )?;
        #[cfg(feature = "dev-uart-ns16550")]
        c.add_classes(
            crate::dev::uart::ns16550::register,
            crate::dev::uart::ns16550::bind,
            [crate::dev::uart::ns16550::schema()],
        )?;
        #[cfg(feature = "dev-watchdog-pin")]
        c.add_classes(
            crate::dev::watchdog::register,
            crate::dev::watchdog::bind,
            [crate::dev::watchdog::schema()],
        )?;
        #[cfg(feature = "dev-linux-printk")]
        c.add_classes(
            crate::dev::linux_printk::register,
            crate::dev::linux_printk::bind,
            [crate::dev::linux_printk::schema()],
        )?;
        #[cfg(feature = "dev-ne2000")]
        c.add_classes(
            crate::dev::net::ne2000::register,
            crate::dev::net::ne2000::bind,
            [crate::dev::net::ne2000::schema()],
        )?;
        #[cfg(feature = "dev-linuxboot")]
        c.add_classes(
            crate::dev::linuxboot::register,
            crate::dev::linuxboot::bind,
            [crate::dev::linuxboot::schema()],
        )?;
        machines::register(c)?;
        Ok(())
    })
}
