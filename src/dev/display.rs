//! The `dev-display` family's registration (`docs/split/design.md` §1.2,
//! row 24): display controllers and panels — the generic LCD controller,
//! Sitronix, Solomon, Ilitek and UltraChip panel drivers, the Sharp memory
//! LCD and the DSI panels.
//!
//! The family spans several modules of [`crate::dev`], none of which is
//! compiled for every member, so its `register` lives here, always compiled,
//! with one `#[cfg]` arm per component.

pub mod machines;

/// Register the `dev-display` components this build has with a
/// [`Catalog`](crate::machine::Catalog), under the family key `dev-display`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
// Every component is optional, and a build with none still compiles this
// module.
#[allow(unused_variables)]
pub fn register(c: &mut crate::machine::Catalog) -> crate::core::Result<()> {
    c.family("dev-display", |c| {
        #[cfg(feature = "dev-dsi-panel")]
        c.add_classes(
            crate::dev::dsipanel::register,
            crate::dev::dsipanel::bind,
            crate::dev::dsipanel::schemas(),
        )?;
        #[cfg(feature = "dev-sharp-memlcd")]
        c.add_classes(
            crate::dev::sharp_memlcd::register,
            crate::dev::sharp_memlcd::bind,
            [crate::dev::sharp_memlcd::schema()],
        )?;
        #[cfg(any(feature = "dev-st7272a", feature = "dev-st77xx"))]
        c.add_classes(
            crate::dev::sitronix::register,
            crate::dev::sitronix::bind,
            crate::dev::sitronix::schemas(),
        )?;
        #[cfg(feature = "dev-ili9488")]
        c.add_classes(
            crate::dev::ilitek::register,
            crate::dev::ilitek::bind,
            crate::dev::ilitek::schemas(),
        )?;
        #[cfg(any(
            feature = "dev-ssd1306",
            feature = "dev-ssd1322",
            feature = "dev-ssd16xx"
        ))]
        c.add_classes(
            crate::dev::solomon::register,
            crate::dev::solomon::bind,
            crate::dev::solomon::schemas(),
        )?;
        #[cfg(feature = "dev-uc81xx")]
        c.add_classes(
            crate::dev::ultrachip::register,
            crate::dev::ultrachip::bind,
            crate::dev::ultrachip::schemas(),
        )?;
        #[cfg(feature = "dev-lcdc")]
        c.add_classes(
            crate::dev::lcd::register,
            crate::dev::lcd::bind,
            crate::dev::lcd::schemas(),
        )?;
        #[cfg(feature = "dev-st77xx")]
        crate::dev::sitronix::st77xx::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-ili9488")]
        crate::dev::ilitek::ili9488::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-ssd1306")]
        crate::dev::solomon::ssd1306::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-lcdc")]
        c.add_display_hook(crate::dev::lcd::display::HOOK);
        #[cfg(any(
            feature = "dev-ssd1306",
            feature = "dev-ssd16xx",
            feature = "dev-ssd1322",
            feature = "dev-st77xx",
            feature = "dev-uc81xx",
            feature = "dev-ili9488",
            feature = "dev-sharp-memlcd",
            feature = "dev-stm32-ltdc",
            feature = "dev-dsi-panel"
        ))]
        c.add_display_hook(crate::dev::lcd::panel_display::HOOK);
        machines::register(c)?;
        Ok(())
    })
}
