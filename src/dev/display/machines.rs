//! The boards the `dev-display` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

/// The `oled-spi` board, when this build has the SPI bus and an SSD1306.
///
/// A synthetic board rather than a product: the smallest machine around the
/// first display device in the tree that owns its own framebuffer. It has no
/// processor, for the reason `nvme-mini` has none — a test drives the
/// controller's registers through the address space directly, which is how a
/// driver reaches them anyway.
#[cfg(feature = "machine-oled-spi")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-oled-spi")))]
pub static OLED_SPI: CatalogEntry = CatalogEntry {
    name: "oled-spi",
    summary: "the smallest SSD1306 board: an SPI controller and a 128x64 OLED that owns its picture",
    media: &[],
    source: include_str!("../../../machines/oled-spi.machine"),
};

/// The `tft-spi` board, when this build has the SPI bus and an ST77xx.
///
/// `oled-spi`'s colour twin, and the same shape: no processor, one controller,
/// one panel that owns its own frame memory.
#[cfg(feature = "machine-tft-spi")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-tft-spi")))]
pub static TFT_SPI: CatalogEntry = CatalogEntry {
    name: "tft-spi",
    summary: "the smallest ST7789 board: an SPI controller and a 240x240 TFT that owns its picture",
    media: &[],
    source: include_str!("../../../machines/tft-spi.machine"),
};

/// The `spi-panel` board, when this build has a hart, the SPI bus and the
/// display devices.
///
/// A synthetic board rather than a product: the smallest machine that exercises
/// a whole display path, and the place the SPI bus and the ST7272A are actually
/// run. The `firmware` slot takes whatever should be at `0x00000000`, where the
/// hart resets to.
#[cfg(feature = "machine-spi-panel")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-spi-panel")))]
pub static SPI_PANEL: CatalogEntry = CatalogEntry {
    name: "spi-panel",
    summary: "a minimal SoC-shaped board: RV32, SPI, a Sitronix ST7272A panel and a scanout engine",
    media: &["firmware"],
    source: include_str!("../../../machines/spi-panel.machine"),
};

/// The `spi-panel` board's own demonstration program.
#[cfg(feature = "machine-spi-panel")]
static SPI_PANEL_IMAGES: [BuiltinImage; 1] = [BuiltinImage {
    name: "panel-demo",
    summary: "the board's own RV32 program: configure the panel, paint a gradient, scan it out",
    slot: "firmware",
    bytes: crate::dev::lcd::demo::PANEL_DEMO,
}];

/// Add this family's boards, chip templates and built-in images to `c`, and
/// register the families the boards' descriptions name.
///
/// # Errors
///
/// If a board or template of the same name and different text is already in
/// the catalog, or registering a family fails.
#[allow(unused_variables)]
pub(crate) fn register(c: &mut Catalog) -> crate::core::Result<()> {
    #[cfg(feature = "machine-oled-spi")]
    {
        crate::bus::family::register(c)?;
        c.add_machine(&OLED_SPI)?;
    }
    #[cfg(feature = "machine-tft-spi")]
    {
        crate::bus::family::register(c)?;
        c.add_machine(&TFT_SPI)?;
    }
    #[cfg(feature = "machine-spi-panel")]
    {
        crate::bus::family::register(c)?;
        crate::cpu::riscv::register(c)?;
        c.add_machine(&SPI_PANEL)?;
        c.add_builtins(SPI_PANEL.name, &SPI_PANEL_IMAGES);
    }
    Ok(())
}
