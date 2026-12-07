//! The boards the `dev-bcm2835` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

/// A Raspberry Pi Zero: a Broadcom BCM2835 with its ARM1176JZF-S and 512 MiB,
/// the board SeedSigner runs on. The SD card (`--drive sd=...`) boots as the
/// Pi's firmware would boot it — config.txt, the kernel and the device tree
/// off its FAT partition — and the `kernel` slot takes a bare-metal
/// `kernel.img` instead.
#[cfg(feature = "machine-raspi0")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-raspi0")))]
pub static RASPI0: CatalogEntry = CatalogEntry {
    name: "raspi0",
    summary: "Raspberry Pi Zero: BCM2835, ARM1176JZF-S, booting Linux off an SD card's FAT partition",
    media: &["kernel"],
    source: include_str!("../../../machines/raspi0.machine"),
};

/// A SeedSigner: the [`RASPI0`] board with the Waveshare 1.3″ LCD HAT on its
/// header — the ST7789 panel on SPI0 as the display, the joystick and three
/// keys on GPIO. Its description `include`s raspi0's and `extends` it.
#[cfg(feature = "machine-seedsigner")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-seedsigner")))]
pub static SEEDSIGNER: CatalogEntry = CatalogEntry {
    name: "seedsigner",
    summary: "SeedSigner: a Raspberry Pi Zero with the Waveshare 1.3\" ST7789 joystick HAT",
    media: &["kernel"],
    source: include_str!("../../../machines/seedsigner.machine"),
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
    #[cfg(feature = "machine-raspi0")]
    {
        crate::cpu::arm::register(c)?;
        crate::dev::platform::register(c)?;
        crate::dev::storage::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&RASPI0)?;
    }
    #[cfg(feature = "machine-seedsigner")]
    {
        crate::cpu::arm::register(c)?;
        crate::dev::display::register(c)?;
        crate::dev::periph::register(c)?;
        crate::dev::platform::register(c)?;
        crate::dev::storage::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&SEEDSIGNER)?;
    }
    Ok(())
}
