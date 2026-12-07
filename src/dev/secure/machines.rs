//! The boards the `dev-secure` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

/// An ST31H320 secure microcontroller on its own: IO0 on the uart link
/// `iso7816`, which a host opens. Only `st31-flash`, the user flash, is
/// required; the boot ROM (`st31-rom`) and the system area (`st31-sys`) have
/// stand-ins.
#[cfg(feature = "machine-st31h320")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-st31h320")))]
pub static ST31H320: CatalogEntry = CatalogEntry {
    name: "st31h320",
    summary: "ST31H320: SC000 secure MCU at 27.5 MHz, 320 KiB flash, 10 KiB RAM, ISO 7816 IO0, \
              AES, DES, NESCRYPT",
    media: &["st31-flash", "st31-rom", "st31-sys"],
    source: include_str!("../../../machines/st31h320.machine"),
};

/// The `st31h320-chip` chip template, for a board to `include`.
#[cfg(feature = "machine-st31h320")]
static ST31H320_CHIP: &str = include_str!("../../../machines/st31h320-chip.machine");

/// Add this family's boards, chip templates and built-in images to `c`, and
/// register the families the boards' descriptions name.
///
/// # Errors
///
/// If a board or template of the same name and different text is already in
/// the catalog, or registering a family fails.
#[allow(unused_variables)]
pub(crate) fn register(c: &mut Catalog) -> crate::core::Result<()> {
    #[cfg(feature = "machine-st31h320")]
    {
        c.add_machine(&ST31H320)?;
        c.add_template("st31h320-chip", ST31H320_CHIP)?;
    }
    Ok(())
}
