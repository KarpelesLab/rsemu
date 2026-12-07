//! The boards the `dev-nrf52` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

/// A Nordic nRF52832-QFAA, as on the nRF52 DK: a Cortex-M4F at 64 MHz that
/// boots straight from flash at zero, with UARTE0 as the console. The
/// `firmware` slot takes the flash image. The RADIO is not modelled.
#[cfg(feature = "machine-nrf52832")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-nrf52832")))]
pub static NRF52832: CatalogEntry = CatalogEntry {
    name: "nrf52832",
    summary: "nRF52832-QFAA: Cortex-M4F at 64 MHz, 512 KiB flash, 64 KiB RAM, PPI, UARTE0 (no RADIO)",
    media: &["firmware"],
    source: include_str!("../../../machines/nrf52832.machine"),
};

/// A Nordic nRF52840-QIAA, as on the nRF52840 DK: the 52832's core with
/// 1 MiB of flash, 256 KiB of RAM, a second GPIO port and more instances. The
/// `firmware` slot takes the flash image. The RADIO, USBD and QSPI are not
/// modelled.
#[cfg(feature = "machine-nrf52840")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-nrf52840")))]
pub static NRF52840: CatalogEntry = CatalogEntry {
    name: "nrf52840",
    summary: "nRF52840-QIAA: Cortex-M4F at 64 MHz, 1 MiB flash, 256 KiB RAM, P0/P1, PPI, UARTE0/1 (no RADIO, USBD, QSPI)",
    media: &["firmware"],
    source: include_str!("../../../machines/nrf52840.machine"),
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
    #[cfg(feature = "machine-nrf52832")]
    {
        crate::cpu::arm::register(c)?;
        c.add_machine(&NRF52832)?;
    }
    #[cfg(feature = "machine-nrf52840")]
    {
        crate::cpu::arm::register(c)?;
        c.add_machine(&NRF52840)?;
    }
    Ok(())
}
