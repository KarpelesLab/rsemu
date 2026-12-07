//! The boards the `dev-sms` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

/// The NTSC Master System, when this build has a Z80 and the console's chips.
///
/// The other half of phase 4's genericity proof (`ROADMAP.md` §13): a Z80 with
/// a **separate I/O address space**, a VDP and control pads that live in it
/// rather than in memory, and one address that is the sound chip on a write and
/// the VDP's counters on a read.
#[cfg(feature = "machine-sms")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-sms")))]
pub static SMS_NTSC: CatalogEntry = CatalogEntry {
    name: "sms-ntsc",
    summary: "Sega Master System (NTSC): Z80 at 3.58 MHz, 315-5124 VDP, SN76489, 262 lines",
    media: &["cart"],
    source: include_str!("../../../machines/sms-ntsc.machine"),
};

/// The PAL Master System.
///
/// A second file rather than a parameter, for the same reason `nes-pal` is: the
/// region changes the oscillator *and* the frame — 313 lines against 262 — and
/// `ROADMAP.md` §4.2 makes that part of the machine's identity.
#[cfg(feature = "machine-sms")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-sms")))]
pub static SMS_PAL: CatalogEntry = CatalogEntry {
    name: "sms-pal",
    summary: "Sega Master System (PAL): Z80 at 3.55 MHz, 315-5246 VDP, SN76489, 313 lines",
    media: &["cart"],
    source: include_str!("../../../machines/sms-pal.machine"),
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
    #[cfg(feature = "machine-sms")]
    {
        crate::cpu::z80::register(c)?;
        c.add_machine(&SMS_NTSC)?;
        c.add_machine(&SMS_PAL)?;
    }
    Ok(())
}
