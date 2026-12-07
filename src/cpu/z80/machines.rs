//! The boards the `cpu-z80` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

/// A minimal Z80 board, when this build has a Z80.
///
/// A synthetic board rather than a product: ROM at the reset vector, RAM above
/// it, and a second address space for the 64 KiB of ports `IN` and `OUT` reach.
/// It is where the Z80's separate I/O space is actually exercised through a
/// machine file. The `firmware` slot takes whatever should be at `0x0000`.
#[cfg(feature = "machine-z80-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-z80-mini")))]
pub static Z80_MINI: CatalogEntry = CatalogEntry {
    name: "z80-mini",
    summary: "a minimal Z80 board: ROM, RAM, and the separate 64 KiB port space IN and OUT reach",
    media: &["firmware"],
    source: include_str!("../../../machines/z80-mini.machine"),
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
    #[cfg(feature = "machine-z80-mini")]
    {
        c.add_machine(&Z80_MINI)?;
    }
    Ok(())
}
