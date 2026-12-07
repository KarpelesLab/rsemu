//! The chips an IBM PC/AT-class machine is built from.
//!
//! Everything here is a part somebody could buy: two 8259A interrupt
//! controllers, an 8254 timer, an 8042 keyboard controller, an MC146818 RTC,
//! two 8237A DMA controllers, a 6845-derived CRTC with a character generator in
//! front of it, and a µPD765 floppy controller — plus two things that are not
//! parts at all: [`ide`], which is address decode and a cable, because an IDE
//! drive's controller is on the drive, and [`debugcon`], which is a port a
//! virtual machine answers so a firmware can find somewhere to put its log.
//! None of it is PC-specific in itself —
//! the PC is the *wiring*, and that lives in `machines/pc-at.machine`, not in
//! Rust.
//!
//! # Sources
//!
//! Every file cites its own, but the shared ones are:
//!
//! * *IBM Personal Computer AT Technical Reference* (1984) — the board: which
//!   chip answers which port, which IRQ each device lands on, and the system
//!   control ports that are not chips at all.
//! * The Intel component data sheets for the 8259A, 8253/8254, 8237A and 8042,
//!   and the Motorola MC146818 and MC6845 data sheets.
//! * Ralf Brown's Interrupt List, ports section, for the register-level
//!   behaviour the data sheets leave to the board.
//! * The OSDev wiki, for the same facts restated by people who have tested
//!   them.
//!
//! **No emulator source was consulted for any of it** (`CLAUDE.md`, provenance).
//!
//! # The board's I/O map
//!
//! The addresses are the AT's, and they are written once — in the machine file.
//! A device here knows only the offset within its own register block:
//!
//! ```text
//!   0x000-0x00f  DMA controller 1        (byte channels 0-3)
//!   0x020-0x021  interrupt controller 1  (master)
//!   0x022-0x023  interrupt mode configuration register (APIC boards only)
//!   0x040-0x043  8254 timer
//!   0x060,0x064  8042 keyboard controller
//!   0x061        system control port B   (speaker gate, timer 2 out, refresh)
//!   0x070-0x071  MC146818 RTC and CMOS   (plus the NMI mask, in bit 7 of 0x70)
//!   0x080-0x08f  DMA page registers
//!   0x092        system control port A   (A20 gate, fast reset)
//!   0x0a0-0x0a1  interrupt controller 2  (slave, cascaded onto IR2)
//!   0x0c0-0x0df  DMA controller 2        (word channels 4-7)
//!   0x170-0x177  IDE, secondary channel  (command block)
//!   0x1f0-0x1f7  IDE, primary channel    (command block)
//!   0x376        IDE, secondary channel  (control block)
//!   0x3b4-0x3b5  CRTC, monochrome        }  one chip; which pair answers is
//!   0x3d4-0x3d5  CRTC, colour            }  a board-level decode
//!   0x3f0-0x3f5  floppy controller
//!   0x3f6        IDE, primary channel    (control block)
//!   0x3f7        floppy digital input / configuration control
//! ```
//!
//! The floppy's window has a hole in it at `0x3f6`, and that is the board's
//! doing rather than an accident: the diskette adapter decodes `0x3f0-0x3f5`
//! and `0x3f7`, and `0x3f6` belongs to the fixed-disk adapter.
//!
//! # Conventions every chip here follows
//!
//! * State behind one [`Mutex`](crate::core::sync::Mutex) at
//!   [`LockRank::DEVICE`](crate::core::sync::LockRank::DEVICE); output pins at
//!   [`LEAF`](crate::core::sync::LockRank::LEAF), so a line can be driven with
//!   nothing else held. Never drive a wire with the state lock held — that is
//!   the re-entrancy contract, and an 8259A whose `INT` output re-enters its
//!   own port handler is exactly the case it exists for.
//! * `MemAttrs::debug` suppresses every side effect. A debugger that reads the
//!   8259A's IRR must not pop the 8042's output buffer or clear the RTC's
//!   interrupt flags.
//! * One [`DeviceClass`](crate::core::DeviceClass) per part, `save`/`load` for
//!   its architectural state, and a round-trip test beside it.

pub mod dma;
pub mod kbc;
pub mod pic;
pub mod pit;
pub mod rom;
pub mod rtc;
pub mod sysctl;

pub mod apic;

pub mod ioapic;

pub mod imcr;

pub mod debugcon;

pub mod hpet;

#[cfg(feature = "dev-pc-pci")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-pc-pci")))]
pub mod pmc;

#[cfg(feature = "dev-pc-pci")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-pc-pci")))]
pub mod vgapci;

/// The host side of the scanout seam: this family's video adapter as a
/// [`Scanout`](crate::host::display::Scanout), and its display hook.
pub mod display;
pub mod video;

pub mod fdc;

#[cfg(feature = "dev-pc-ide")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-pc-ide")))]
pub mod ide;

#[cfg(feature = "dev-pc-ide-pci")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-pc-ide-pci")))]
pub mod idepci;

use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::core::error::Result;
use crate::core::registry::Registry;
use crate::core::space::MemOps;
use crate::machine::realize::Bindings;
use crate::machine::validate::ClassSchema;

/// A window of I/O space one chip decodes *inside* another chip's window.
///
/// The contract behind
/// [`ExportId::PORT_PASSTHROUGH`](crate::core::device::ExportId::PORT_PASSTHROUGH),
/// and it exists because a PC's `0xcf8`-`0xcfb` is claimed by the north bridge
/// for a Dword access and its `0xcf9` byte by the south bridge for a byte
/// access — two chips, one address, told apart by the byte enables. An
/// [`AddressSpace`](crate::core::space::AddressSpace) decodes by address alone,
/// so the chip that needs all four bytes holds them and passes the rest on.
///
/// The [`MemOps`] inside is addressed at the **same offsets as the outer
/// window**, so a chip decoding `0xcf9` answers at offset 1 of a window based
/// at `0xcf8`.
#[derive(Debug)]
pub struct PortPassthrough(Arc<dyn MemOps>);

impl PortPassthrough {
    /// Wrap `ops` as a pass-through window.
    #[must_use]
    pub fn new(ops: Arc<dyn MemOps>) -> PortPassthrough {
        PortPassthrough(ops)
    }

    /// What answers the cycles the outer chip does not claim.
    #[must_use]
    pub fn ops(&self) -> &Arc<dyn MemOps> {
        &self.0
    }
}

pub mod machines;

/// Register the PC family: the PC/AT chips and the q35 chipset with a
/// [`Catalog`](crate::machine::Catalog), under the family key `dev-pc`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
pub fn register(c: &mut crate::machine::Catalog) -> crate::core::Result<()> {
    c.family("dev-pc", |c| {
        c.add_classes(register_classes, bind, schemas())?;
        #[cfg(feature = "dev-q35")]
        c.add_classes(
            crate::dev::q35::register,
            crate::dev::q35::bind,
            crate::dev::q35::schemas(),
        )?;
        c.add_display_hook(display::HOOK);
        machines::register(c)?;
        Ok(())
    })
}

/// Add every class in this module to a registry.
///
/// # Errors
///
/// [`Error::Config`](crate::core::Error::Config) if a name is already claimed.
pub fn register_classes(reg: &mut Registry) -> Result<()> {
    dma::register(reg)?;
    kbc::register(reg)?;
    pic::register(reg)?;
    pit::register(reg)?;
    rom::register(reg)?;
    rtc::register(reg)?;
    sysctl::register(reg)?;
    {
        apic::register(reg)?;
        ioapic::register(reg)?;
        imcr::register(reg)?;
    }
    debugcon::register(reg)?;
    hpet::register(reg)?;
    #[cfg(feature = "dev-pc-pci")]
    pmc::register(reg)?;
    #[cfg(feature = "dev-pc-pci")]
    vgapci::register(reg)?;
    video::register(reg)?;
    fdc::register(reg)?;
    #[cfg(feature = "dev-pc-ide")]
    ide::register(reg)?;
    #[cfg(feature = "dev-pc-ide-pci")]
    idepci::register(reg)?;
    Ok(())
}

/// Bind every class in this module into the machine graph.
///
/// # Errors
///
/// [`Error::Config`](crate::core::Error::Config) if a name is bound twice.
pub fn bind(b: &mut Bindings) -> Result<()> {
    dma::bind(b)?;
    kbc::bind(b)?;
    pic::bind(b)?;
    pit::bind(b)?;
    rom::bind(b)?;
    rtc::bind(b)?;
    sysctl::bind(b)?;
    {
        apic::bind(b)?;
        ioapic::bind(b)?;
        imcr::bind(b)?;
    }
    debugcon::bind(b)?;
    hpet::bind(b)?;
    #[cfg(feature = "dev-pc-pci")]
    pmc::bind(b)?;
    #[cfg(feature = "dev-pc-pci")]
    vgapci::bind(b)?;
    video::bind(b)?;
    fdc::bind(b)?;
    #[cfg(feature = "dev-pc-ide")]
    ide::bind(b)?;
    #[cfg(feature = "dev-pc-ide-pci")]
    idepci::bind(b)?;
    Ok(())
}

/// What the validator should know about every class in this module.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    #[allow(unused_mut)]
    let mut out = alloc::vec![
        dma::schema(),
        kbc::schema(),
        pic::schema(),
        pit::schema(),
        rom::schema(),
        rtc::schema(),
        sysctl::schema(),
    ];
    {
        out.push(apic::schema());
        out.push(ioapic::schema());
        out.push(imcr::schema());
    }
    out.push(debugcon::schema());
    out.push(hpet::schema());
    #[cfg(feature = "dev-pc-pci")]
    out.push(pmc::schema());
    #[cfg(feature = "dev-pc-pci")]
    out.push(vgapci::schema());
    out.push(video::schema());
    out.push(fdc::schema());
    #[cfg(feature = "dev-pc-ide")]
    out.push(ide::schema());
    #[cfg(feature = "dev-pc-ide-pci")]
    out.push(idepci::schema());
    out
}

/// The machine description this chipset was written for, compiled in so that a
/// build which can realize it always ships one that parses.
///
/// It is data, not code: a user copies `machines/pc-at.machine` and edits it.
pub const PC_AT: &str = include_str!("../../../machines/pc-at.machine");

#[cfg(test)]
mod tests;
