//! Commodore Amiga: the memory map, and the seam the custom chips plug into.
//!
//! This module is the *board* and the chips on it. The board's classes are
//! here with `dev-amiga`, and so is every chip but the three named with a
//! feature of their own:
//!
//! | class | what it is |
//! | --- | --- |
//! | [`custom`] | the register window at `$DFF000`, the appendix's table, and the subscription seam a chip attaches through |
//! | [`gary`] | the address decode: the `OVL` overlay at zero, bank 6 (an A501's slow RAM or the chip registers again) and a window at `$E0_0000` for AROS's second ROM half |
//! | `ramsey` | the A3000's memory controller, as software can see it — the control register Kickstart's memory sizing spins on, and the version register |
//! | `sdmac` | the A3000's Super DMAC — the SCSI data path into 32-bit memory, and the two addresses the `wd.33c93` sits behind |
//! | `ide` | `dev-amiga-ide`: the A4000's IDE port — the chip selects and byte swap in front of an `ata.disk` at `$00DD2020`, and the interrupt register at `$00DD3020` |
//! | `gayle` | `dev-amiga-gayle`: the A600's gate array — the IDE port's chip selects and byte swap in front of an `ata.disk`, the card and IDE interrupt registers at `$DA8000`, the identification register, and the overlay it clears on the first CIA write |
//! | [`cia_decode`] | one 8520's decode — register select on A8–A11, one byte lane of the data bus |
//! | `akiko` | Akiko — the CD32's gate array: the chunky-to-planar corner turn, the CD-ROM controller and the serial EEPROM's two wires, at `$B80000` |
//! | `cd32pad` | the CD32's eleven-button controller — four switches to ground, two buttons, and a shift register the machine clocks for the other seven |
//! | `cdrom` | the CD32's CD-ROM drive — a disc of 2048-byte user data or 2352-byte frames, and a one-track table of contents |
//! | `agnus` | Agnus — the beam counters and sync, `DMACON`, the copper, the blitter, and every DMA transfer |
//! | [`paula`] | Paula — interrupts onto the 68000's levels, the disk controller, the UART, the four audio channels |
//! | [`floppy`] | `dev-amiga-floppy`: a floppy drive — the mechanism on the CIA ports, raw MFM cells for Paula |
//! | [`adf`] | `dev-amiga-floppy`: not a class — an ADF's sectors encoded as the MFM tracks `trackdisk.device` reads, and decoded back |
//! | `denise` | Denise — the colour table, playfields, sprites and collisions, driven a line at a time by whatever counts the beam |
//! | `keyboard` | the keyboard — Appendix G's `KCLK`/`KDAT` protocol, keyed from the host through the record/replay seam |
//! | `mouse` | the mouse — host motion as quadrature transitions for Denise's counters, and three buttons |
//! | `rtc` | an A500+'s battery-backed clock, the Oki MSM6242B at `$DC_0000` |
//!
//! plus [`regs`], which is Appendix B of the hardware manual as data and is
//! what makes the first of those a decode rather than three scattered ones, and
//! [`dma`], the lock-free half of Agnus's chip-RAM DMA.
//!
//! # The map
//!
//! From Appendix D of the *Amiga Hardware Reference Manual*, for an A500 or
//! A2000, as far as `machines/amiga-a500.machine` describes it:
//!
//! | address | what |
//! | --- | --- |
//! | `$00_0000`–`$07_FFFF` | chip RAM (512 KiB; `$08_0000`–`$0F_FFFF` is the second 512 KiB on a 1 MiB machine) |
//! | `$BF_D000`–`$BF_DF00` | the 8520-B CIA, **even** byte addresses only |
//! | `$BF_E001`–`$BF_EF01` | the 8520-A CIA, **odd** byte addresses only |
//! | `$DF_F000`–`$DF_FFFF` | the custom chip registers |
//! | `$F8_0000`–`$FF_FFFF` | the system ROM |
//!
//! Two notes on that last row, because it is the one most often quoted wrong.
//! The appendix as printed says `$FC_0000`–`$FF_FFFF`, 256 KiB — it describes
//! the machine of its edition, whose Kickstart is 256 KiB. A 512 KiB Kickstart
//! occupies `$F8_0000` upwards, which is why the board takes the base as a
//! parameter and derives it from the image size rather than writing a constant
//! down.
//!
//! And at reset the ROM is *also* at zero. See [`gary`] for how that is
//! expressed and why it is a decoder rather than a pair of mappings.
//!
//! # What is here and what is not
//!
//! Deliberately absent from this module: where a disk image comes from (a
//! file, an Amiga Forever disc — `host::media::adf`), the serial port's host
//! end and the video output's, which are host adapters. What an image *means*
//! to the drive is here, in [`adf`]. The 8520s
//! are `mos.8520` in [`dev::mos`](crate::dev::mos). The custom register space
//! answers and counts what it could not route
//! ([`custom::CustomBus::unclaimed`]), which is a measurement of how much
//! chipset is still missing rather than a pretence that none is.
//!
//! # Provenance
//!
//! Everything here is written from the *Amiga Hardware Reference Manual*
//! (Commodore-Amiga Inc., 3rd edition) — Appendix B for the register table and
//! its legend, Appendix D for the address map — and from the M68000 User's
//! Manual for the reset sequence. **No Amiga emulator source was consulted**:
//! every one the author is aware of (UAE and its descendants, vAmiga) is GPL,
//! and AROS is MPL-derived weak copyleft. `ROADMAP.md` §1.

pub mod agnus;
pub mod akiko;
/// The host side of the audio seam: this family's Paula as an
/// [`AudioSource`](crate::host::audio::AudioSource), and its audio hook.
pub mod audio;
pub mod cd32pad;
pub mod cdrom;
pub mod cia_decode;
pub mod custom;
pub mod denise;
/// The host side of the scanout seam: this family's Denise as a
/// [`Scanout`](crate::host::display::Scanout), and its display hook.
pub mod display;
pub mod dma;
pub mod gary;
#[cfg(feature = "dev-amiga-gayle")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-amiga-gayle")))]
pub mod gayle;
#[cfg(feature = "dev-amiga-ide")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-amiga-ide")))]
pub mod ide;
pub mod keyboard;
pub mod mouse;
pub mod ramsey;
pub mod regs;
pub mod rtc;
pub mod sdmac;

pub mod paula;

#[cfg(feature = "dev-amiga-floppy")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-amiga-floppy")))]
pub mod floppy;

#[cfg(feature = "dev-amiga-floppy")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-amiga-floppy")))]
pub mod adf;

use crate::core::error::Result;

pub mod machines;

/// Register the Amiga family (its board and custom chips, and its CIAs) with a
/// [`Catalog`](crate::machine::Catalog), under the family key `dev-amiga`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
pub fn register(c: &mut crate::machine::Catalog) -> crate::core::Result<()> {
    c.family("dev-amiga", |c| {
        c.add_classes(register_classes, bind, schemas())?;
        akiko::migrations(c.migrations_mut())?;
        #[cfg(feature = "dev-mos8520")]
        crate::dev::mos::register(c)?;
        c.add_display_hook(display::HOOK);
        c.add_audio_hook(audio::HOOK);
        machines::register(c)?;
        Ok(())
    })
}

/// Add every class in this module to a registry.
///
/// # Errors
///
/// If something already claimed one of the names.
pub fn register_classes(registry: &mut crate::core::Registry) -> Result<()> {
    akiko::register(registry)?;
    cd32pad::register(registry)?;
    cdrom::register(registry)?;
    cia_decode::register(registry)?;
    custom::register(registry)?;
    denise::register(registry)?;
    gary::register(registry)?;
    #[cfg(feature = "dev-amiga-gayle")]
    gayle::register(registry)?;
    #[cfg(feature = "dev-amiga-ide")]
    ide::register(registry)?;
    ramsey::register(registry)?;
    sdmac::register(registry)?;
    paula::register(registry)?;
    #[cfg(feature = "dev-amiga-floppy")]
    floppy::register(registry)?;
    agnus::register(registry)?;
    rtc::register(registry)?;
    keyboard::register(registry)?;
    mouse::register(registry)?;
    Ok(())
}

/// Bind every class in this module into the machine graph.
///
/// # Errors
///
/// If one of the classes is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    akiko::bind(bindings)?;
    cd32pad::bind(bindings)?;
    cdrom::bind(bindings)?;
    cia_decode::bind(bindings)?;
    custom::bind(bindings)?;
    denise::bind(bindings)?;
    gary::bind(bindings)?;
    #[cfg(feature = "dev-amiga-gayle")]
    gayle::bind(bindings)?;
    #[cfg(feature = "dev-amiga-ide")]
    ide::bind(bindings)?;
    ramsey::bind(bindings)?;
    sdmac::bind(bindings)?;
    paula::bind(bindings)?;
    #[cfg(feature = "dev-amiga-floppy")]
    floppy::bind(bindings)?;
    agnus::bind(bindings)?;
    rtc::bind(bindings)?;
    keyboard::bind(bindings)?;
    mouse::bind(bindings)?;
    Ok(())
}

/// What the validator should know about this module's classes.
#[must_use]
pub fn schemas() -> alloc::vec::Vec<crate::machine::validate::ClassSchema> {
    #[allow(unused_mut)]
    let mut schemas = alloc::vec![cia_decode::schema(), custom::schema(), gary::schema()];
    schemas.push(akiko::schema());
    schemas.push(cd32pad::schema());
    schemas.push(cdrom::schema());
    #[cfg(feature = "dev-amiga-gayle")]
    schemas.push(gayle::schema());
    #[cfg(feature = "dev-amiga-ide")]
    schemas.push(ide::schema());
    schemas.push(ramsey::schema());
    schemas.push(sdmac::schema());
    schemas.push(paula::schema());
    #[cfg(feature = "dev-amiga-floppy")]
    schemas.push(floppy::schema());
    schemas.push(denise::schema());
    schemas.push(agnus::schema());
    schemas.push(rtc::schema());
    schemas.push(keyboard::schema());
    schemas.push(mouse::schema());
    schemas
}
