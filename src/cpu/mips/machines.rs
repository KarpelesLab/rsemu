//! The boards the `cpu-mips` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

/// A minimal R3000A board, when this build has a MIPS core.
///
/// A synthetic board rather than a product: a 32-bit **physical** space, a
/// boot ROM at `0x1FC0_0000` where the `kseg1` reset vector points, and RAM at
/// physical zero — which the processor's own segment map makes visible at
/// `0x0000_0000`, `0x8000_0000` and `0xA000_0000` alike. The `firmware` slot
/// takes whatever should answer at `0xBFC0_0000`.
#[cfg(feature = "machine-mips-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-mips-mini")))]
pub static MIPS_MINI: CatalogEntry = CatalogEntry {
    name: "mips-mini",
    summary: "a minimal MIPS R3000A board: 25 MHz, a physical 32-bit space, a kseg1 boot ROM, RAM",
    media: &["firmware"],
    source: include_str!("../../../machines/mips-mini.machine"),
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
    #[cfg(feature = "machine-mips-mini")]
    {
        c.add_machine(&MIPS_MINI)?;
    }
    Ok(())
}
