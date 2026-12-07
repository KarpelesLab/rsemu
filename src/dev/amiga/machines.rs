//! The boards the `dev-amiga` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

/// A Commodore Amiga 500, when this build has the board classes.
///
/// A 68000, chip RAM at zero behind the `OVL` overlay, both 8520 CIAs, Agnus,
/// Denise and Paula on the custom-chip register space at `$DFF000`, the
/// internal drive, the keyboard and the mouse. The `kickstart` slot takes the
/// ROM image in the socket at `$F8_0000`: 512 KiB by default, and
/// `-p kickstart-size=256K` for a Kickstart 1.x, which the socket repeats
/// through its window as the board does. `-p slow-ram=512K` fits an A501 in
/// the trapdoor. The `ext` slot fills a window at `$E0_0000` that a real A500
/// does not have, for AROS's second ROM half; bound to no bytes, which the
/// front ends do, the board is exactly the one without it. Kickstart 1.3, 2.04
/// and 3.1 reach their insert-disk screens and AROS its desktop.
/// `machines/amiga-a500.machine` carries the wiring, and
/// `docs/platforms/amiga.md` the ledger.
#[cfg(feature = "machine-amiga-a500")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a500")))]
pub static AMIGA_A500: CatalogEntry = CatalogEntry {
    name: "amiga-a500",
    summary: "an Amiga 500's memory map: a 7.09 MHz 68000, chip RAM under the OVL overlay, the \
              $DFF000 custom-chip space, a Kickstart socket",
    media: &["kickstart", "df0", "ext"],
    source: include_str!("../../../machines/amiga-a500.machine"),
};

/// A Commodore Amiga 600, when this build has the board classes and Gayle.
///
/// The A500's 68000 and chipset with 1 MiB of chip RAM and Gayle in Gary's
/// place: an IDE drive on the `hd0` slot behind Gayle's chip selects, its
/// interrupt on `INT2`, the overlay Gayle keeps for itself, and no trapdoor
/// RAM, clock or extended-ROM window. The `kickstart` slot takes the ROM,
/// `hd0` a whole-disk image with a Rigid Disk Block, `df0` a floppy; both
/// drives may be empty. `machines/amiga-a600.machine` carries the wiring, and
/// `docs/platforms/amiga.md` the ledger.
#[cfg(feature = "machine-amiga-a600")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a600")))]
pub static AMIGA_A600: CatalogEntry = CatalogEntry {
    name: "amiga-a600",
    summary: "an Amiga 600: the A500's chipset with 1 MiB of chip RAM, Gayle, and an IDE hard \
              disk",
    media: &["kickstart", "hd0", "df0"],
    source: include_str!("../../../machines/amiga-a600.machine"),
};

/// A Commodore Amiga 1200, when this build has the board classes and Gayle.
///
/// The AA chip set — Alice (`revision = "aga"` on `amiga.agnus`) and Lisa (the
/// same on `amiga.denise`) — around a 68EC020 at 14.19 MHz, with 2 MiB of chip
/// RAM and the A600's Gayle: an IDE drive on the `hd0` slot, the overlay Gayle
/// keeps for itself, no trapdoor RAM and no clock. Eight bitplanes, a
/// 256-entry 24-bit colour table and HAM8. The `kickstart` slot takes the ROM,
/// `hd0` a whole-disk image with a Rigid Disk Block, `df0` a floppy; both
/// drives may be empty. `machines/amiga-a1200.machine` carries the wiring, and
/// `docs/platforms/amiga.md` the ledger.
#[cfg(feature = "machine-amiga-a1200")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a1200")))]
pub static AMIGA_A1200: CatalogEntry = CatalogEntry {
    name: "amiga-a1200",
    summary: "an Amiga 1200: the AA chip set (Alice, Lisa) around a 68EC020, with 2 MiB of chip \
              RAM, Gayle, and an IDE hard disk",
    media: &["kickstart", "hd0", "df0"],
    source: include_str!("../../../machines/amiga-a1200.machine"),
};

/// A Commodore Amiga 3000, when this build has the board classes and SCSI.
///
/// A 68030 at 25 MHz with a 68882, the Enhanced Chip Set, 2 MiB of chip RAM in
/// a 32-bit address space, the motherboard's battery-backed clock — and SCSI
/// where the A600 has IDE: a `wd.33c93` behind an `amiga.sdmac`, with a
/// `scsi.disk` on the `hd0` slot. The `kickstart` slot takes the ROM, `hd0` a
/// whole-disk image with a Rigid Disk Block, `df0` a floppy; both drives may be
/// empty. `machines/amiga-a3000.machine` carries the wiring, and
/// `docs/platforms/amiga.md` the ledger.
#[cfg(feature = "machine-amiga-a3000")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a3000")))]
pub static AMIGA_A3000: CatalogEntry = CatalogEntry {
    name: "amiga-a3000",
    summary: "an Amiga 3000: a 68030 and a 68882, ECS, 2 MiB of chip RAM and 4 MiB of fast, and \
              a WD33C93A SCSI hard disk",
    media: &["kickstart", "hd0", "df0"],
    source: include_str!("../../../machines/amiga-a3000.machine"),
};

/// A Commodore Amiga 4000, when this build has the board classes and its IDE
/// port.
///
/// A 68040 with its on-chip FPU, the AA chip set — Alice and Lisa — 2 MiB of
/// chip RAM and motherboard fast RAM behind Ramsey in a 32-bit address space,
/// the battery-backed clock, and the A4000's own IDE port with an `ata.disk`
/// on the `hd0` slot. The `kickstart` slot takes the ROM, `hd0` a whole-disk
/// image with a Rigid Disk Block, `df0` a floppy; both drives may be empty.
/// `machines/amiga-a4000.machine` carries the wiring, and
/// `docs/platforms/amiga.md` the ledger.
#[cfg(feature = "machine-amiga-a4000")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a4000")))]
pub static AMIGA_A4000: CatalogEntry = CatalogEntry {
    name: "amiga-a4000",
    summary: "an Amiga 4000: a 68040, the AA chip set, 2 MiB of chip RAM with motherboard fast \
              RAM, and an IDE hard disk",
    media: &["kickstart", "hd0", "df0"],
    source: include_str!("../../../machines/amiga-a4000.machine"),
};

/// A Commodore Amiga 4000T, when this build has the board classes, its IDE
/// port and an NCR 53C710.
///
/// The A4000's board in a tower, with a SCSI I/O processor on the motherboard
/// beside the IDE port: an `ncr.53c710` at `$00DD0040`, its register file
/// mirrored three times because the board decodes six address lines, with a
/// `scsi.disk` on the `scsi0` slot and an `ata.disk` on `hd0`. Both drives may
/// be empty. This is the board `amiga-os-310-a4000t.rom` is for — on an
/// `amiga-a4000` that ROM finds the IDE drive and then stops, looking for this
/// chip. `machines/amiga-a4000t.machine` carries the wiring, and
/// `docs/platforms/amiga.md` the ledger.
#[cfg(feature = "machine-amiga-a4000t")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a4000t")))]
pub static AMIGA_A4000T: CatalogEntry = CatalogEntry {
    name: "amiga-a4000t",
    summary: "an Amiga 4000T: the A4000's 68040 and AA chip set with an NCR 53C710 SCSI I/O \
              processor on the motherboard as well as the IDE port",
    media: &["kickstart", "scsi0", "hd0", "df0"],
    source: include_str!("../../../machines/amiga-a4000t.machine"),
};

/// A Commodore Amiga 500+, when this build has the board classes.
///
/// The A500 with the Enhanced Chip Set — an 8375 Agnus and an 8373 Denise —
/// and 1 MiB of chip RAM on the board; `-p chip-ram=2M` is the trapdoor card
/// that makes it 2 MiB. The `kickstart` slot takes a 512 KiB ROM: 2.04 is the
/// 500+'s own. No `ext` window: a real 500+ has none.
/// `machines/amiga-a500plus.machine` carries the wiring, and the *ECS* section
/// of `docs/platforms/amiga.md` the ledger.
#[cfg(feature = "machine-amiga-a500plus")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a500plus")))]
pub static AMIGA_A500PLUS: CatalogEntry = CatalogEntry {
    name: "amiga-a500plus",
    summary: "an Amiga 500+: the A500 with the Enhanced Chip Set (8375 Agnus, 8373 Denise) and \
              1 MiB of chip RAM",
    media: &["kickstart", "df0"],
    source: include_str!("../../../machines/amiga-a500plus.machine"),
};

/// A Commodore Amiga CD32, when this build has the board classes and Akiko.
///
/// The A1200's AA chip set and 68EC020 with 2 MiB of chip RAM, no floppy, no
/// IDE port and no keyboard: a CD32 has none of the three. Akiko at
/// `$B80000` carries the chunky-to-planar corner turn, the CD-ROM
/// controller and the EEPROM's two wires; the drive takes a disc on the `cd0`
/// slot and the joypad sits on the second controller port. The ROM comes in
/// two halves — the `kickstart` slot for Kickstart 3.1 and `ext` for the part
/// holding `cd.device` and the boot animation — and with an empty tray the
/// machine runs that animation. `machines/amiga-cd32.machine` carries the
/// wiring, and `docs/platforms/amiga.md` the ledger.
#[cfg(feature = "machine-amiga-cd32")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-cd32")))]
pub static AMIGA_CD32: CatalogEntry = CatalogEntry {
    name: "amiga-cd32",
    summary: "an Amiga CD32: the AA chip set and a 68EC020 with 2 MiB of chip RAM, Akiko, a \
              CD-ROM drive and a joypad",
    media: &["kickstart", "ext", "cd0"],
    source: include_str!("../../../machines/amiga-cd32.machine"),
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
    #[cfg(feature = "machine-amiga-a500")]
    {
        crate::cpu::m68k::register(c)?;
        c.add_machine(&AMIGA_A500)?;
    }
    #[cfg(feature = "machine-amiga-a600")]
    {
        crate::cpu::m68k::register(c)?;
        crate::dev::storage::register(c)?;
        c.add_machine(&AMIGA_A600)?;
    }
    #[cfg(feature = "machine-amiga-a1200")]
    {
        crate::cpu::m68k::register(c)?;
        crate::dev::storage::register(c)?;
        c.add_machine(&AMIGA_A1200)?;
    }
    #[cfg(feature = "machine-amiga-a3000")]
    {
        crate::cpu::m68k::register(c)?;
        crate::dev::storage::register(c)?;
        c.add_machine(&AMIGA_A3000)?;
    }
    #[cfg(feature = "machine-amiga-a4000")]
    {
        crate::cpu::m68k::register(c)?;
        crate::dev::storage::register(c)?;
        c.add_machine(&AMIGA_A4000)?;
    }
    #[cfg(feature = "machine-amiga-a4000t")]
    {
        crate::cpu::m68k::register(c)?;
        crate::dev::storage::register(c)?;
        c.add_machine(&AMIGA_A4000T)?;
    }
    #[cfg(feature = "machine-amiga-a500plus")]
    {
        crate::cpu::m68k::register(c)?;
        c.add_machine(&AMIGA_A500PLUS)?;
    }
    #[cfg(feature = "machine-amiga-cd32")]
    {
        crate::cpu::m68k::register(c)?;
        c.add_machine(&AMIGA_CD32)?;
    }
    Ok(())
}
