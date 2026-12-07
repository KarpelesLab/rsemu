//! The boards the `dev-apple` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

/// The Apple 1, when this build has a 6502 and the board's chips.
///
/// The `rom` slot has a default nothing else does: `rsemu run apple1` with no
/// `--rom` binds [`RSMON`](crate::dev::apple1::RSMON), rsemu's own monitor, so
/// the machine demonstrates itself without a ROM of unclear provenance.
#[cfg(feature = "machine-apple1")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-apple1")))]
pub static APPLE1: CatalogEntry = CatalogEntry {
    name: "apple1",
    summary: "Apple 1 (1976): 6502, 4K RAM, MC6821 keyboard and display",
    media: &["rom"],
    source: include_str!("../../../machines/apple1.machine"),
};

/// Ben Eater's 6502 breadboard computer, when this build has a 6502 and the
/// board's chips.
///
/// The `rom` slot has a default: `rsemu run beneater-6502` with no `--rom`
/// binds [`RSMON_IMAGE`](crate::dev::wdc::RSMON_IMAGE), rsemu's own monitor,
/// and `--monitor wozmon` binds the 1976 Woz Monitor instead.
#[cfg(feature = "machine-beneater")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-beneater")))]
pub static BENEATER_6502: CatalogEntry = CatalogEntry {
    name: "beneater-6502",
    summary: "Ben Eater's 6502 breadboard computer: 1 MHz, 16K RAM, 65C51 serial, 65C22",
    media: &["rom"],
    source: include_str!("../../../machines/beneater-6502.machine"),
};

/// The Apple 1's socket: rsemu's own monitor, and nothing of unclear
/// provenance.
#[cfg(feature = "machine-apple1")]
static APPLE1_IMAGES: [BuiltinImage; 1] = [BuiltinImage {
    name: "rsmon",
    summary: "RSMON, rsemu's own 256-byte monitor: examine, deposit, run",
    slot: "rom",
    bytes: crate::dev::apple1::RSMON.as_slice(),
}];

/// Ben Eater's EEPROM socket, and the one machine that offers a choice.
#[cfg(feature = "machine-beneater")]
static BENEATER_IMAGES: [BuiltinImage; 2] = [
    BuiltinImage {
        name: "rsmon",
        summary: "RSMON/serial, rsemu's own monitor over the 65C51 at 19200 baud",
        slot: "rom",
        bytes: crate::dev::wdc::RSMON_IMAGE.as_slice(),
    },
    BuiltinImage {
        name: "wozmon",
        summary: "the Woz Monitor of 1976, re-plumbed onto the ACIA (public domain)",
        slot: "rom",
        bytes: crate::dev::wdc::WOZMON_IMAGE.as_slice(),
    },
];

/// Add this family's boards, chip templates and built-in images to `c`, and
/// register the families the boards' descriptions name.
///
/// # Errors
///
/// If a board or template of the same name and different text is already in
/// the catalog, or registering a family fails.
#[allow(unused_variables)]
pub(crate) fn register(c: &mut Catalog) -> crate::core::Result<()> {
    #[cfg(feature = "machine-apple1")]
    {
        crate::cpu::mos6502::register(c)?;
        c.add_machine(&APPLE1)?;
        c.add_builtins(APPLE1.name, &APPLE1_IMAGES);
    }
    #[cfg(feature = "machine-beneater")]
    {
        crate::cpu::mos6502::register(c)?;
        c.add_machine(&BENEATER_6502)?;
        c.add_builtins(BENEATER_6502.name, &BENEATER_IMAGES);
    }
    Ok(())
}
