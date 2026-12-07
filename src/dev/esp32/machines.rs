//! The boards the `dev-esp32` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

/// An Espressif ESP32-D0WDQ6-V3 wired as the Blockstream Jade v1.1: two
/// Xtensa LX6 cores, 4 MiB of flash and 4 MiB of PSRAM behind the cache, the
/// Jade's ST7789. `flash` takes the flash contents; the ESP-IDF app image at
/// `app-offset` boots directly, with no part of Espressif's ROM. `rom` takes
/// the user's own ROM image for firmware that calls into it.
#[cfg(feature = "machine-esp32")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-esp32")))]
pub static ESP32: CatalogEntry = CatalogEntry {
    name: "esp32",
    summary: "Espressif ESP32 (Blockstream Jade v1.1): two Xtensa LX6 cores, an ESP-IDF app image booted off the flash",
    media: &["flash", "rom", "rom-data"],
    source: include_str!("../../../machines/esp32.machine"),
};

/// An Espressif ESP32-S3-PICO-1-N8R8 wired as the Blockstream Jade Plus: two
/// Xtensa LX7 cores, 8 MiB of flash and 8 MiB of PSRAM in the package behind
/// the cache MMU, the Jade Plus's ST7789 and camera interface.
#[cfg(feature = "machine-esp32s3")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-esp32s3")))]
pub static ESP32S3: CatalogEntry = CatalogEntry {
    name: "esp32s3",
    summary: "Espressif ESP32-S3 (Blockstream Jade Plus): two Xtensa LX7 cores, flash and PSRAM behind the MMU",
    media: &["flash", "rom"],
    source: include_str!("../../../machines/esp32s3.machine"),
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
    #[cfg(feature = "machine-esp32")]
    {
        crate::cpu::xtensa::register(c)?;
        crate::dev::display::register(c)?;
        crate::dev::periph::register(c)?;
        crate::dev::storage::register(c)?;
        c.add_machine(&ESP32)?;
    }
    #[cfg(feature = "machine-esp32s3")]
    {
        crate::cpu::xtensa::register(c)?;
        crate::dev::display::register(c)?;
        crate::dev::periph::register(c)?;
        crate::dev::storage::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&ESP32S3)?;
    }
    Ok(())
}
