//! The boards the `dev-snes` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

/// The NTSC Super Nintendo / Super Famicom: a 5A22, the S-PPU, the audio
/// unit and a cartridge. The `cart` slot takes the ROM image.
#[cfg(feature = "machine-snes")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-snes")))]
pub static SNES_NTSC: CatalogEntry = CatalogEntry {
    name: "snes-ntsc",
    summary: "Super Nintendo / Super Famicom, NTSC (65C816 5A22, S-PPU at 60 Hz, SPC700 + S-DSP)",
    media: &["cart"],
    source: include_str!("../../../machines/snes-ntsc.machine"),
};

/// The PAL Super Nintendo: the same board on the PAL master crystal.
#[cfg(feature = "machine-snes")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-snes")))]
pub static SNES_PAL: CatalogEntry = CatalogEntry {
    name: "snes-pal",
    summary: "Super Nintendo, PAL (the same board on a 21.281 MHz master, S-PPU at 50 Hz)",
    media: &["cart"],
    source: include_str!("../../../machines/snes-pal.machine"),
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
    #[cfg(feature = "machine-snes")]
    {
        crate::cpu::w65c816::register(c)?;
        c.add_machine(&SNES_NTSC)?;
        c.add_machine(&SNES_PAL)?;
    }
    Ok(())
}
