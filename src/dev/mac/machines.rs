//! The boards the `dev-mac` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

/// A Macintosh Plus, when this build has the board classes.
///
/// A 7.8336 MHz 68000 on a big-endian 24-bit space, main memory at zero behind
/// the ROM overlay and repeating through its window, the 128 KiB ROM socket at
/// `$40_0000`, a 6522 VIA at `$EF_E1FE`, a Z8530 in two windows at `$9F_FFF8`
/// and `$BF_FFF9`, and the video circuit reading a 512 x 342 one-bit screen out
/// of the top of main memory. The `macrom` slot takes the ROM image, which must
/// be exactly 128 KiB. `-p ram=4M` gives the fully expanded machine. With no
/// disk it reaches the ROM's insert-disk screen. The `floppy` slot takes a
/// 400K or 800K image and `hd0` a SCSI disk for the NCR 5380 at `$58_0000`;
/// no bytes in either is an empty drive and an empty cable.
/// `machines/mac-plus.machine` carries the wiring, and
/// `docs/platforms/mac-plus.md` the ledger.
#[cfg(feature = "machine-mac-plus")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-mac-plus")))]
pub static MAC_PLUS: CatalogEntry = CatalogEntry {
    name: "mac-plus",
    summary: "a Macintosh Plus: a 7.83 MHz 68000, the ROM overlay at zero, a 6522 at $EFE1FE, \
              and 512x342 one-bit video read out of main memory",
    media: &["macrom", "floppy", "hd0"],
    source: include_str!("../../../machines/mac-plus.machine"),
};

/// A Macintosh Classic, when this build has the board classes.
///
/// The Plus's shape with the three differences that matter: a **512 KiB** ROM
/// socket, a **SWIM** in the disk controller's window rather than an IWM, and
/// **ADB** rather than the Plus's serial keyboard. The SWIM is what makes the
/// board able to read a **1.44 MB** high-density disk, so this is the compact
/// Macintosh that boots Mac OS off a system disk people actually have. The
/// `macrom` slot takes the 512 KiB ROM image and `floppy` takes a 1.44 MB,
/// 800K or 400K image. `machines/mac-classic.machine` carries the wiring and
/// `docs/platforms/mac-classic.md` the ledger.
#[cfg(feature = "machine-mac-classic")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-mac-classic")))]
pub static MAC_CLASSIC: CatalogEntry = CatalogEntry {
    name: "mac-classic",
    summary: "a Macintosh Classic: a 7.83 MHz 68000, a 512 KiB ROM, a SWIM that reads 1.44 MB \
              disks, ADB, and 512x342 one-bit video read out of main memory",
    media: &["macrom", "floppy"],
    source: include_str!("../../../machines/mac-classic.machine"),
};

/// Add this family's boards, chip templates and built-in images to `c`, and
/// register the families the boards' descriptions name.
///
/// # Errors
///
/// If a board or template of the same name and different text is already in
/// the catalog, or registering a family fails.
#[allow(unused_variables)]
pub(crate) fn register(c: &mut Catalog) -> crate::core::Result<()> {
    #[cfg(feature = "machine-mac-plus")]
    {
        crate::cpu::m68k::register(c)?;
        crate::dev::storage::register(c)?;
        c.add_machine(&MAC_PLUS)?;
    }
    #[cfg(feature = "machine-mac-classic")]
    {
        crate::cpu::m68k::register(c)?;
        c.add_machine(&MAC_CLASSIC)?;
    }
    Ok(())
}
