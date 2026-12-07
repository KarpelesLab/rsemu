//! The boards the `dev-rp2` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

/// A Raspberry Pi RP2350A with a Pico 2's crystal and flash around it.
///
/// Two Cortex-M33 cores that boot Raspberry Pi's mask ROM from the `bootrom`
/// slot — the real image, BSD-3-Clause, fetched by
/// `scripts/fetch-testdata.sh rp2350` rather than shipped here — which then
/// finds the `firmware` image (the raw flash contents) and launches it.
#[cfg(feature = "machine-rp2350a")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-rp2350a")))]
pub static RP2350A: CatalogEntry = CatalogEntry {
    name: "rp2350a",
    summary: "Raspberry Pi RP2350A (Pico 2): two Cortex-M33, 520 KiB SRAM, 4 MiB QSPI flash, boots the real mask ROM",
    media: &["bootrom", "firmware"],
    source: include_str!("../../../machines/rp2350a.machine"),
};

/// The same RP2350A running on its two Hazard3 RISC-V cores: the chip with
/// `ARCHSEL` selecting RISC-V, as the boot ROM leaves it for an image built
/// with `PICO_PLATFORM=rp2350-riscv`. The same mask ROM image boots it, from
/// its RISC-V entry point.
#[cfg(feature = "machine-rp2350a-riscv")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-rp2350a-riscv")))]
pub static RP2350A_RISCV: CatalogEntry = CatalogEntry {
    name: "rp2350a-riscv",
    summary: "Raspberry Pi RP2350A (Pico 2) on its RISC-V cores: two Hazard3, 520 KiB SRAM, 4 MiB QSPI flash, boots the real mask ROM",
    media: &["bootrom", "firmware"],
    source: include_str!("../../../machines/rp2350a-riscv.machine"),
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
    #[cfg(feature = "machine-rp2350a")]
    {
        crate::cpu::arm::register(c)?;
        crate::dev::storage::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&RP2350A)?;
    }
    #[cfg(feature = "machine-rp2350a-riscv")]
    {
        crate::cpu::riscv::register(c)?;
        crate::dev::storage::register(c)?;
        crate::dev::usb::register(c)?;
        c.add_machine(&RP2350A_RISCV)?;
    }
    Ok(())
}
