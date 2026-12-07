//! The `dev-storage` family's registration (`docs/split/design.md` §1.2,
//! row 23): disks, their controllers and the media behind them — NOR flash,
//! PSRAM, SD, ATA, AHCI, NVMe, SCSI and its three controllers, and DfuSe
//! images.
//!
//! The family spans several modules of [`crate::dev`], none of which is
//! compiled for every member, so its `register` lives here, always compiled,
//! with one `#[cfg]` arm per component.

/// Register the `dev-storage` components this build has with a
/// [`Catalog`](crate::machine::Catalog), under the family key `dev-storage`: its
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
    c.family("dev-storage", |c| {
        #[cfg(any(feature = "dev-flash-cfi", feature = "dev-flash-spinor"))]
        c.add_classes(
            crate::dev::flash::register,
            crate::dev::flash::bind,
            crate::dev::flash::schemas(),
        )?;
        #[cfg(feature = "dev-psram-qspi")]
        c.add_classes(
            crate::dev::psram::register,
            crate::dev::psram::bind,
            [crate::dev::psram::schema()],
        )?;
        #[cfg(feature = "dev-sd-card")]
        c.add_classes(
            crate::dev::sd::register,
            crate::dev::sd::bind,
            crate::dev::sd::schemas(),
        )?;
        #[cfg(feature = "dev-ata-disk")]
        c.add_classes(
            crate::dev::ata::register,
            crate::dev::ata::bind,
            crate::dev::ata::schemas(),
        )?;
        #[cfg(feature = "dev-scsi")]
        c.add_classes(
            crate::dev::scsi::register,
            crate::dev::scsi::bind,
            crate::dev::scsi::schemas(),
        )?;
        #[cfg(feature = "dev-wd33c93")]
        c.add_classes(
            crate::dev::wd33c93::register,
            crate::dev::wd33c93::bind,
            [crate::dev::wd33c93::schema()],
        )?;
        #[cfg(feature = "dev-ncr53c710")]
        c.add_classes(
            crate::dev::ncr53c710::register,
            crate::dev::ncr53c710::bind,
            [crate::dev::ncr53c710::schema()],
        )?;
        #[cfg(feature = "dev-ncr5380")]
        c.add_classes(
            crate::dev::ncr5380::register,
            crate::dev::ncr5380::bind,
            [crate::dev::ncr5380::schema()],
        )?;
        #[cfg(feature = "dev-ahci")]
        c.add_classes(
            crate::dev::ahci::register,
            crate::dev::ahci::bind,
            [crate::dev::ahci::schema()],
        )?;
        #[cfg(feature = "dev-nvme")]
        c.add_classes(
            crate::dev::nvme::register,
            crate::dev::nvme::bind,
            [crate::dev::nvme::schema()],
        )?;
        #[cfg(feature = "dev-dfuse")]
        c.add_classes(
            crate::dev::dfuse::register,
            crate::dev::dfuse::bind,
            [crate::dev::dfuse::schema()],
        )?;
        #[cfg(feature = "dev-flash-spinor")]
        crate::dev::flash::spinor::migrations(c.migrations_mut())?;
        Ok(())
    })
}
