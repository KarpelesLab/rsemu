//! The boards the `dev-samd51` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

/// A Microchip ATSAMD51J20A, the BitBox02's part: a Cortex-M4F that boots
/// straight from flash at zero on the 48 MHz DFLL, with SERCOM0 as the
/// console and the USB device on the `usb` bus. The `firmware` slot takes the
/// flash image.
#[cfg(feature = "machine-samd51j20a")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-samd51j20a")))]
pub static SAMD51J20A: CatalogEntry = CatalogEntry {
    name: "samd51j20a",
    summary: "ATSAMD51J20A: Cortex-M4F up to 120 MHz, 1 MiB flash, 256 KiB SRAM, SERCOM, USB device, \
              TRNG, AES, ICM",
    media: &["firmware"],
    source: include_str!("../../../machines/samd51j20a.machine"),
};

/// The BitBox02: the ATSAMD51J20A board with its secure chip and touch
/// sliders, for a released BitBox02 firmware.
#[cfg(feature = "machine-bitbox02")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-bitbox02")))]
pub static BITBOX02: CatalogEntry = CatalogEntry {
    name: "bitbox02",
    summary: "BitBox02: an ATSAMD51J20A with a provisioned ATECC608A on SERCOM5 and the touch \
              sliders on the PTC",
    media: &["firmware"],
    source: include_str!("../../../machines/bitbox02.machine"),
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
    #[cfg(feature = "machine-samd51j20a")]
    {
        crate::cpu::arm::register(c)?;
        crate::dev::storage::register(c)?;
        c.add_machine(&SAMD51J20A)?;
    }
    #[cfg(feature = "machine-bitbox02")]
    {
        crate::cpu::arm::register(c)?;
        crate::dev::display::register(c)?;
        crate::dev::secure::register(c)?;
        crate::dev::storage::register(c)?;
        c.add_machine(&BITBOX02)?;
    }
    Ok(())
}
