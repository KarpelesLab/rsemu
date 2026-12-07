//! Solomon Systech display controllers.
//!
//! | Module | Feature | Covers |
//! | --- | --- | --- |
//! | [`ssd1306`] | `dev-ssd1306` | the SSD1306/SSD1309/SSD1312 monochrome OLED, and the Sino Wealth SH1106 that every driver treats as one and the 128 × 128 SH1107 |
//! | [`ssd1322`] | `dev-ssd1322` | the SSD1322 sixteen-level greyscale OLED, on the 8080 bus (mapped or GPIO pins) or SPI |
//! | [`ssd16xx`] | `dev-ssd16xx` | an SSD16xx-class black-and-white e-paper controller: an update latches the glass, and a `BUSY` pin says for how long |
//!
//! These are **smart panels**: the picture lives in the controller's own
//! display RAM, not in guest memory, which is what [`crate::dev::lcd::panel`] is for.
//!
//! `no_std + alloc`, no dependencies, and nothing here names a colour space or
//! a host facility.

#[cfg(feature = "dev-ssd1306")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-ssd1306")))]
pub mod ssd1306;

#[cfg(feature = "dev-ssd1322")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-ssd1322")))]
pub mod ssd1322;

#[cfg(feature = "dev-ssd16xx")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-ssd16xx")))]
pub mod ssd16xx;

use crate::core::error::Result;

/// Add every class in this module to a registry.
///
/// # Errors
///
/// [`crate::Error::Config`] if something already claimed a name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    #[cfg(feature = "dev-ssd1306")]
    ssd1306::register(registry)?;
    #[cfg(feature = "dev-ssd1322")]
    ssd1322::register(registry)?;
    #[cfg(feature = "dev-ssd16xx")]
    ssd16xx::register(registry)?;
    let _ = registry;
    Ok(())
}

/// Bind every class in this module into the machine graph.
///
/// # Errors
///
/// [`crate::Error::Config`] if a class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    #[cfg(feature = "dev-ssd1306")]
    ssd1306::bind(bindings)?;
    #[cfg(feature = "dev-ssd1322")]
    ssd1322::bind(bindings)?;
    #[cfg(feature = "dev-ssd16xx")]
    ssd16xx::bind(bindings)?;
    let _ = bindings;
    Ok(())
}

/// What the validator should know about this module's classes.
#[must_use]
pub fn schemas() -> alloc::vec::Vec<crate::machine::validate::ClassSchema> {
    alloc::vec![
        #[cfg(feature = "dev-ssd1306")]
        ssd1306::schema(),
        #[cfg(feature = "dev-ssd1322")]
        ssd1322::schema(),
        #[cfg(feature = "dev-ssd16xx")]
        ssd16xx::schema(),
    ]
}
