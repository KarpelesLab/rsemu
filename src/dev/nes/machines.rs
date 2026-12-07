//! The boards the `dev-nes` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

/// The NTSC NES, when this build has a 6502 and a cartridge to put in it.
#[cfg(feature = "machine-nes")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-nes")))]
pub static NES_NTSC: CatalogEntry = CatalogEntry {
    name: "nes-ntsc",
    summary: "Nintendo Entertainment System / Famicom, NTSC (RP2C02 at 60 Hz)",
    media: &["cart"],
    source: include_str!("../../../machines/nes-ntsc.machine"),
};

/// The PAL NES: the same board with a different crystal and different
/// dividers.
///
/// Its own file rather than a parameter of the NTSC one. The region changes the
/// oscillator, both clock dividers and the PPU's frame geometry at once, and
/// §4.2 makes the oscillator topology part of the machine's identity — a
/// snapshot records it, and two machines that differ in it are not the same
/// machine wearing a flag.
#[cfg(feature = "machine-nes")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-nes")))]
pub static NES_PAL: CatalogEntry = CatalogEntry {
    name: "nes-pal",
    summary: "Nintendo Entertainment System, PAL (RP2C07 at 50 Hz, 312 scanlines)",
    media: &["cart"],
    source: include_str!("../../../machines/nes-pal.machine"),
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
    #[cfg(feature = "machine-nes")]
    {
        crate::cpu::mos6502::register(c)?;
        c.add_machine(&NES_NTSC)?;
        c.add_machine(&NES_PAL)?;
    }
    Ok(())
}
