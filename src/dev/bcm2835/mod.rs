//! Broadcom BCM2835 on-chip peripherals: the SoC of the Raspberry Pi Zero.
//!
//! The BCM2835 is a VideoCore IV media processor with an ARM1176JZF-S beside
//! it. The ARM sees the peripherals at physical `0x20000000`; Broadcom's
//! document gives every address as the VideoCore *bus* address, `0x7e000000`
//! upwards, and a DMA engine is programmed with bus addresses too. So each
//! module here names its registers by their offset in the block, and the
//! machine file (`machines/raspi0.machine`) places the block at the ARM
//! physical address — bus address minus `0x5e000000`.
//!
//! | Module | Class | Covers |
//! | --- | --- | --- |
//! | [`intc`] | `bcm2835.intc` | the ARM interrupt controller: 64 GPU and 8 ARM sources, the shortcut bits, one FIQ source |
//! | [`systimer`] | `bcm2835.systimer` | the System Timer: a 64-bit 1 MHz counter and four compare channels, lazily advanced |
//! | [`armtimer`] | `bcm2835.armtimer` | the ARM Timer: an SP804-style down-counter on the APB clock with a pre-divider and a free-running counter |
//! | [`gpio`] | `bcm2835.gpio` | GPIO: 54 pins, function select, output latch, event detection, the pull sequence |
//! | [`aux`] | `bcm2835.aux` | the AUX block: the mini UART on a character port, and the SPI1/SPI2 masters |
//! | [`spi`] | `bcm2835.spi` | SPI0: the SPI master with 64-byte FIFOs, interrupt and DMA modes, LoSSI words |
//! | [`bsc`] | `bcm2835.bsc` | one BSC I2C master: 16-byte FIFO, interrupts, NACK as `ERR` |
//! | [`pwm`] | `bcm2835.pwm` | the PWM block's registers and FIFO, and its DMA request |
//! | [`dma`] | `bcm2835.dma` | the DMA controller: sixteen channels walking control-block chains in bus addresses, paced by the peripherals' DREQ lines |
//! | [`emmc`] | `bcm2835.emmc` | the EMMC (Arasan SDHCI) SD host: command engine, PIO data port, DMA request, driving a `sd.card` |
//! | [`mbox`] | `bcm2835.mbox` | the ARM/VideoCore mailbox, and a behavioural model of the firmware's property interface and framebuffer |
//! | [`vchiq`] | `bcm2835.vchiq` | VCHIQ, the VideoCore's end: the slot protocol and doorbells, and an MMAL camera fed from a host scene (a high-level boundary) |
//! | [`pm`] | `bcm2835.pm` | the power manager's watchdog, which resets the board, and the reset status it keeps |
//! | [`cm`] | `bcm2835.cm` | the clock manager: password-guarded control/divisor registers with the BUSY handshake |
//! | [`rng`] | `bcm2835.rng` | the hardware RNG: a seeded, reproducible stream |
//! | [`sdhost`] | `bcm2835.sdhost` | the SD host controller Broadcom does not document, the one the stock device tree gives the card: command engine, FIFO, DMA request |
//! | [`boot`] | `bcm2835.boot` | the firmware's hand-off: kernel, device tree, command line and `config.txt` off the SD card's FAT partition, and the stub that enters the kernel |
//! | [`fat`] | — | a read-only FAT12/16/32 reader for the boot partition (no class) |
//!
//! # Sources
//!
//! Broadcom, *BCM2835 ARM Peripherals* (2012), cited by chapter in each file,
//! and the public errata list maintained alongside it; the Raspberry Pi
//! Foundation's public documentation of the boot process, `config.txt`, and
//! the mailbox property interface. For [`vchiq`], the Raspberry Pi `userland`
//! headers (BSD 3-clause) for MMAL, and black-box observation of the
//! SeedSigner OS kernel for the VCHIQ slot protocol, as that module records.
//! No Linux driver, firmware, boot loader or emulator source of any licence
//! was consulted (`ROADMAP.md` §1).

use alloc::vec::Vec;

use crate::core::error::Result;
use crate::machine::validate::ClassSchema;

pub mod armtimer;
// `aux` is a reserved device name on Windows, so the file cannot be called
// `aux.rs` (a checkout there fails); the module keeps its name.
#[path = "auxiliary.rs"]
pub mod aux;
pub mod boot;
pub mod bsc;
pub mod cm;
/// The host side of the scanout seam: this family's VideoCore framebuffer as a
/// [`Scanout`](crate::host::display::Scanout), and its display hook.
pub mod display;
pub mod dma;
pub mod emmc;
pub mod fat;
pub mod gpio;
pub mod intc;
pub mod mbox;
pub mod pm;
pub mod pwm;
pub mod rng;
pub mod sdhost;
pub mod spi;
pub mod systimer;
pub mod vchiq;

pub use armtimer::ArmTimer;
pub use aux::Aux;
pub use boot::Boot;
pub use bsc::Bsc;
pub use cm::Cm;
pub use dma::Dma;
pub use emmc::Emmc;
pub use gpio::Gpio;
pub use intc::Intc;
pub use mbox::Mbox;
pub use pm::Pm;
pub use pwm::Pwm;
pub use rng::Rng;
pub use sdhost::SdHost;
pub use spi::Spi;
pub use systimer::SysTimer;

pub mod machines;

/// Register the BCM2835 family with a
/// [`Catalog`](crate::machine::Catalog), under the family key `dev-bcm2835`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
pub fn register(c: &mut crate::machine::Catalog) -> crate::core::Result<()> {
    c.family("dev-bcm2835", |c| {
        c.add_classes(register_classes, bind, schemas())?;
        c.add_display_hook(display::HOOK);
        machines::register(c)?;
        Ok(())
    })
}

/// Add every class here to a registry.
///
/// # Errors
///
/// If something already claimed one of the names.
pub fn register_classes(registry: &mut crate::core::Registry) -> Result<()> {
    armtimer::register(registry)?;
    aux::register(registry)?;
    boot::register(registry)?;
    bsc::register(registry)?;
    cm::register(registry)?;
    dma::register(registry)?;
    emmc::register(registry)?;
    gpio::register(registry)?;
    intc::register(registry)?;
    mbox::register(registry)?;
    pm::register(registry)?;
    pwm::register(registry)?;
    rng::register(registry)?;
    sdhost::register(registry)?;
    spi::register(registry)?;
    systimer::register(registry)?;
    vchiq::register(registry)
}

/// Bind every class here into the machine graph.
///
/// # Errors
///
/// If one of the names is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    armtimer::bind(bindings)?;
    aux::bind(bindings)?;
    boot::bind(bindings)?;
    bsc::bind(bindings)?;
    cm::bind(bindings)?;
    dma::bind(bindings)?;
    emmc::bind(bindings)?;
    gpio::bind(bindings)?;
    intc::bind(bindings)?;
    mbox::bind(bindings)?;
    pm::bind(bindings)?;
    pwm::bind(bindings)?;
    rng::bind(bindings)?;
    sdhost::bind(bindings)?;
    spi::bind(bindings)?;
    systimer::bind(bindings)?;
    vchiq::bind(bindings)
}

/// Every class's validator schema.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    alloc::vec![
        armtimer::schema(),
        aux::schema(),
        boot::schema(),
        bsc::schema(),
        cm::schema(),
        dma::schema(),
        emmc::schema(),
        gpio::schema(),
        intc::schema(),
        mbox::schema(),
        pm::schema(),
        pwm::schema(),
        rng::schema(),
        sdhost::schema(),
        spi::schema(),
        systimer::schema(),
        vchiq::schema(),
    ]
}
