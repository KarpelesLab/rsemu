//! Nintendo Super Famicom / SNES devices.
//!
//! | Module | Class | Covers |
//! | --- | --- | --- |
//! | [`cart`] | `snes.cart` | the cartridge: LoROM/HiROM/ExHiROM decoding, SRAM, header detection |
//! | [`wram`] | `snes.wram` | 128 KiB of work RAM and its `WMDATA`/`WMADD` port on the B-bus |
//! | [`dsp`] | — | the S-DSP: eight BRR voices, envelopes, noise, echo and FIR (`dev-snes`) |
//! | [`apu`] | `snes.apu` | the S-SMP: SPC700, audio RAM, timers, the CPU ports, the boot ROM (`dev-snes`) |
//! | [`dsp_seam`] | — | what the S-SMP needs of the S-DSP, and the S-DSP of audio RAM |
//! | [`scpu`] | `snes.scpu` | the 5A22's peripherals: NMI/IRQ timers, DMA/HDMA, multiply/divide, joypads, bus speed (`dev-snes`) |
//! | [`input`] | — | the pad seam: what the host holds on the two controllers (`dev-snes`) |
//! | [`ppu`] | `snes.ppu` | the S-PPU (5C77 + 5C78): registers, VRAM/CGRAM/OAM, modes 0-7, sprites, windows, colour math, beam timing |

pub mod cart;

pub mod wram;

pub mod dsp_seam;

pub mod dsp;

pub mod apu;

/// The host side of the audio seam: this family's S-DSP as an
/// [`AudioSource`](crate::host::audio::AudioSource), and its audio hook.
pub mod audio;

pub mod input;

pub mod ppu;
pub mod scpu;

/// The host side of the scanout seam: this family's PPU as a
/// [`Scanout`](crate::host::display::Scanout), and its display hook.
pub mod display;

use alloc::vec::Vec;

use crate::core::error::Result;

pub mod machines;

/// Register the Super NES family with a
/// [`Catalog`](crate::machine::Catalog), under the family key `dev-snes`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
pub fn register(c: &mut crate::machine::Catalog) -> crate::core::Result<()> {
    c.family("dev-snes", |c| {
        c.add_classes(register_classes, bind, schemas())?;
        scpu::migrations(c.migrations_mut())?;
        c.add_pad_hook(input::pads::HOOK);
        c.add_display_hook(display::HOOK);
        c.add_audio_hook(audio::HOOK);
        machines::register(c)?;
        Ok(())
    })
}

/// Add every SNES class this build has to a registry.
///
/// # Errors
///
/// If something already claimed one of the names.
// The DSP has no class of its own; a DSP-only build has nothing to add.
pub fn register_classes(registry: &mut crate::core::Registry) -> Result<()> {
    cart::register(registry)?;
    wram::register(registry)?;
    ppu::register(registry)?;
    apu::register(registry)?;
    scpu::register(registry)?;
    Ok(())
}

/// Bind every SNES class this build has into the machine graph.
///
/// # Errors
///
/// If one of the classes is already bound.
// The DSP has no class of its own; a DSP-only build has nothing to add.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    cart::bind(bindings)?;
    wram::bind(bindings)?;
    ppu::bind(bindings)?;
    apu::bind(bindings)?;
    scpu::bind(bindings)?;
    Ok(())
}

/// What the validator should know about every SNES class this build has.
#[must_use]
#[allow(unused_mut, clippy::vec_init_then_push)]
pub fn schemas() -> Vec<crate::machine::validate::ClassSchema> {
    let mut out = Vec::new();
    out.extend([cart::schema(), wram::schema()]);
    out.push(ppu::schema());
    out.push(apu::schema());
    out.push(scpu::schema());
    out
}
