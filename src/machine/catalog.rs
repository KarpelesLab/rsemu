//! What this build can emulate: its device classes and its shipped machines.
//!
//! A machine is a feature set (`ROADMAP.md` §3), so "which classes exist?" and
//! "which machines can this binary run?" are build-specific questions with
//! honest answers. This module is where they are answered, once, for the CLI,
//! the wasm shim, the tests and `rsemu describe` alike — three copies of a
//! registration list would drift apart on the first new device.
//!
//! # Registration is explicit
//!
//! One `#[cfg(feature = …)]` arm per *family* here, calling that family's
//! `register(&mut Catalog)`; one arm per *component* in the family's
//! `register`, calling the component's own `register` / `bind` / `schema`
//! (§4.4) and its snapshot `migrations`. No link-time magic, no inventory
//! crate: a class that is not named in its family's `register`, or a family
//! not named in [`compose`], is not in the build, and that is visible by
//! reading the two (`docs/split/design.md` §2.1).
//!
//! # Three tables, not one
//!
//! * [`registry`] — construction, and the `rsemu devices` listing. The table
//!   of record.
//! * [`bindings`] — the classes that take part in the memory map and the wire
//!   graph. See [`Bindings`] for why this is still separate.
//! * [`classes`] — what the *validator* checks a machine file against. It
//!   cannot be derived from the registry: `DeviceClass` declares a class's
//!   properties but not its pins or its mappable regions, so a table built
//!   from the registry alone would reject `map cpubus 0x8000 = cart.prg`.
//!
//! [`registry`]: registry()
//! [`bindings`]: bindings()
//! [`classes`]: classes()
//!
//! # The machine catalog
//!
//! `machines/*.machine` ships as **data** — a user copies one and edits it —
//! and the files this build knows how to realize are also compiled in, so
//! `rsemu run nes-ntsc` works from any directory and a wasm build has them
//! without a filesystem. A path on the command line still wins: the catalog is
//! a default, not a jail.

use alloc::string::String;
use alloc::vec::Vec;

use crate::core::error::Result;
use crate::core::registry::Registry;
use crate::machine::realize::Bindings;
use crate::machine::validate::ClassTable;
use crate::machine::{BuildOptions, Catalog, Includes, Machine};

pub use crate::machine::compose::{BuiltinImage, CatalogEntry};

/// The include loader over the descriptions this build ships.
///
/// `include "raspi0.machine"` finds the raspi0 entry's text: a bare file name, the
/// stem of a catalog entry plus `.machine`, with an optional `machines/` in
/// front for a description written beside the tree. It is what lets a board
/// `extends` another one compiled into the same binary — wasm and the C ABI
/// included, which have no filesystem. The chip [`templates`] are reachable
/// the same way: `include "stm32c011-chip.machine"` finds the STM32C011 as a
/// `template`, behind `machine-stm32c011`, for a board in any crate that
/// carries the chip beside another one. Nothing else is reachable through
/// it: a path that names no shipped description is an error saying which
/// ones there are.
///
/// The same table as [`includes`], which is what [`build_options`] puts in
/// [`BuildOptions::includes`] for [`build`](crate::machine::build) to read;
/// this loader is for a caller driving [`resolve`](crate::machine::resolve)
/// or [`build_with_includes`](crate::machine::build_with_includes) itself.
#[derive(Debug, Clone, Copy, Default)]
pub struct ShippedIncludes;

impl crate::machine::IncludeLoader for ShippedIncludes {
    fn load(
        &mut self,
        path: &str,
        from: &str,
    ) -> core::result::Result<crate::machine::sources::Included, String> {
        includes().load(path, from)
    }
}

/// Every description this build ships, as an `include` table: the
/// [`machines`] first, then the chip [`templates`].
///
/// [`build_options`] carries it as [`BuildOptions::includes`]; see
/// [`ShippedIncludes`] for what an `include` can name through it.
#[must_use]
pub fn includes() -> Includes {
    compose().map(|c| c.includes()).unwrap_or_default()
}

// The boards, re-exported from the families that ship them.
#[cfg(feature = "machine-m68k-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-m68k-mini")))]
pub use crate::cpu::m68k::machines::M68K_MINI;
#[cfg(feature = "machine-mips-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-mips-mini")))]
pub use crate::cpu::mips::machines::MIPS_MINI;
#[cfg(feature = "machine-z80-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-z80-mini")))]
pub use crate::cpu::z80::machines::Z80_MINI;
#[cfg(feature = "machine-amiga-a500")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a500")))]
pub use crate::dev::amiga::machines::AMIGA_A500;
#[cfg(feature = "machine-amiga-a500plus")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a500plus")))]
pub use crate::dev::amiga::machines::AMIGA_A500PLUS;
#[cfg(feature = "machine-amiga-a600")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a600")))]
pub use crate::dev::amiga::machines::AMIGA_A600;
#[cfg(feature = "machine-amiga-a1200")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a1200")))]
pub use crate::dev::amiga::machines::AMIGA_A1200;
#[cfg(feature = "machine-amiga-a3000")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a3000")))]
pub use crate::dev::amiga::machines::AMIGA_A3000;
#[cfg(feature = "machine-amiga-a4000")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a4000")))]
pub use crate::dev::amiga::machines::AMIGA_A4000;
#[cfg(feature = "machine-amiga-a4000t")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a4000t")))]
pub use crate::dev::amiga::machines::AMIGA_A4000T;
#[cfg(feature = "machine-amiga-cd32")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-cd32")))]
pub use crate::dev::amiga::machines::AMIGA_CD32;
#[cfg(feature = "machine-apple1")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-apple1")))]
pub use crate::dev::apple::machines::APPLE1;
#[cfg(feature = "machine-beneater")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-beneater")))]
pub use crate::dev::apple::machines::BENEATER_6502;
#[cfg(feature = "machine-oled-spi")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-oled-spi")))]
pub use crate::dev::display::machines::OLED_SPI;
#[cfg(feature = "machine-spi-panel")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-spi-panel")))]
pub use crate::dev::display::machines::SPI_PANEL;
#[cfg(feature = "machine-tft-spi")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-tft-spi")))]
pub use crate::dev::display::machines::TFT_SPI;
#[cfg(feature = "machine-gameboy")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-gameboy")))]
pub use crate::dev::gb::machines::GAMEBOY;
#[cfg(feature = "machine-mac-classic")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-mac-classic")))]
pub use crate::dev::mac::machines::MAC_CLASSIC;
#[cfg(feature = "machine-mac-plus")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-mac-plus")))]
pub use crate::dev::mac::machines::MAC_PLUS;
#[cfg(feature = "machine-nes")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-nes")))]
pub use crate::dev::nes::machines::NES_NTSC;
#[cfg(feature = "machine-nes")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-nes")))]
pub use crate::dev::nes::machines::NES_PAL;
#[cfg(feature = "machine-ahci-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-ahci-mini")))]
pub use crate::dev::pc::machines::AHCI_MINI;
#[cfg(feature = "machine-nvme-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-nvme-mini")))]
pub use crate::dev::pc::machines::NVME_MINI;
#[cfg(feature = "machine-pc-apic")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-pc-apic")))]
pub use crate::dev::pc::machines::PC_APIC;
#[cfg(feature = "machine-pc-at")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-pc-at")))]
pub use crate::dev::pc::machines::PC_AT;
#[cfg(feature = "machine-pc-at-smp")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-pc-at-smp")))]
pub use crate::dev::pc::machines::PC_AT_SMP;
#[cfg(feature = "machine-pc64")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-pc64")))]
pub use crate::dev::pc::machines::PC64;
#[cfg(feature = "machine-q35")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-q35")))]
pub use crate::dev::pc::machines::Q35;
#[cfg(feature = "machine-q35-linux")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-q35-linux")))]
pub use crate::dev::pc::machines::Q35_LINUX;
#[cfg(feature = "machine-q35-linux-smp")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-q35-linux-smp")))]
pub use crate::dev::pc::machines::Q35_LINUX_SMP;
#[cfg(feature = "machine-q35-uefi")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-q35-uefi")))]
pub use crate::dev::pc::machines::Q35_UEFI;
#[cfg(feature = "machine-xhci-pci-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-xhci-pci-mini")))]
pub use crate::dev::pc::machines::XHCI_PCI_MINI;
#[cfg(feature = "machine-a64-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-a64-mini")))]
pub use crate::dev::platform::machines::A64_MINI;
#[cfg(feature = "machine-arm64-virt")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-arm64-virt")))]
pub use crate::dev::platform::machines::ARM64_VIRT;
#[cfg(feature = "machine-arm64-virt")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-arm64-virt")))]
pub use crate::dev::platform::machines::ARM64_VIRT_SMP;
#[cfg(feature = "machine-arm926")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-arm926")))]
pub use crate::dev::platform::machines::ARM926;
#[cfg(feature = "machine-ne2k-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-ne2k-mini")))]
pub use crate::dev::platform::machines::NE2K_MINI;
#[cfg(feature = "machine-riscv-virt")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-riscv-virt")))]
pub use crate::dev::platform::machines::RISCV_VIRT;
#[cfg(feature = "machine-riscv-virt")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-riscv-virt")))]
pub use crate::dev::platform::machines::RISCV_VIRT_SMP;
#[cfg(feature = "machine-st31h320")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-st31h320")))]
pub use crate::dev::secure::machines::ST31H320;
#[cfg(feature = "machine-sms")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-sms")))]
pub use crate::dev::sms::machines::SMS_NTSC;
#[cfg(feature = "machine-sms")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-sms")))]
pub use crate::dev::sms::machines::SMS_PAL;
#[cfg(feature = "machine-snes")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-snes")))]
pub use crate::dev::snes::machines::SNES_NTSC;
#[cfg(feature = "machine-snes")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-snes")))]
pub use crate::dev::snes::machines::SNES_PAL;
#[cfg(feature = "machine-hub-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-hub-mini")))]
pub use crate::dev::usb::machines::HUB_MINI;
#[cfg(feature = "machine-usb-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-usb-mini")))]
pub use crate::dev::usb::machines::USB_MINI;
#[cfg(feature = "machine-xhci-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-xhci-mini")))]
pub use crate::dev::usb::machines::XHCI_MINI;

/// The `spi-flash` board, when this build has a hart, the SPI bus and the
/// serial-flash devices.
///
/// A synthetic board rather than a product: the smallest machine that drives a
/// serial flash *both* ways — indirectly, a byte at a time through an STM32 SPI
/// master, and by executing straight out of an OCTOSPI memory-mapped window.
/// The `firmware` slot takes whatever should be at the hart's reset vector.
#[cfg(feature = "machine-spi-flash")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-spi-flash")))]
pub static SPI_FLASH: CatalogEntry = CatalogEntry {
    name: "spi-flash",
    summary: "a serial-flash board: RV32, an STM32 SPI master, an OCTOSPI window and a W25Q part",
    media: &["firmware"],
    source: include_str!("../../machines/spi-flash.machine"),
};

/// The Aisin navigation computer in a Toyota Alphard: a Renesas R-Car Gen1
/// (Cortex-A9 MPCore) board whose 8 MiB NOR boots U-Boot, a Linux 2.6.35
/// kernel and a CramFS recovery root. The `flash` slot takes a dump of that
/// NOR; `docs/platforms/alphard-navi.md` records what runs and what does not.
#[cfg(feature = "machine-alphard-navi")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-alphard-navi")))]
pub static ALPHARD_NAVI: CatalogEntry = CatalogEntry {
    name: "alphard-navi",
    summary: "Toyota Alphard nav computer: R-Car Gen1 Cortex-A9, U-Boot + Linux 2.6.35 from NOR",
    media: &["flash", "kwi"],
    source: include_str!("../../machines/alphard-navi.machine"),
};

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
    source: include_str!("../../machines/raspi0.machine"),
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
    source: include_str!("../../machines/seedsigner.machine"),
};

/// An Espressif ESP32-D0WDQ6-V3 wired as the Blockstream Jade v1.1: two
/// Xtensa LX6 cores, 4 MiB of flash and 4 MiB of PSRAM behind the cache, the
/// Jade's ST7789. `flash` takes the flash contents; the ESP-IDF app image at
/// `app-offset` boots directly, with no part of Espressif's ROM. `rom` takes
/// the user's own ROM image for firmware that calls into it.
#[cfg(feature = "machine-esp32")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-esp32")))]
pub static ESP32: CatalogEntry = CatalogEntry {
    name: "esp32",
    summary: "Espressif ESP32 (Blockstream Jade v1.1): two Xtensa LX6 cores, an ESP-IDF app image booted off the flash",
    media: &["flash", "rom", "rom-data"],
    source: include_str!("../../machines/esp32.machine"),
};

/// An Espressif ESP32-S3-PICO-1-N8R8 wired as the Blockstream Jade Plus: two
/// Xtensa LX7 cores, 8 MiB of flash and 8 MiB of PSRAM in the package behind
/// the cache MMU, the Jade Plus's ST7789 and camera interface.
#[cfg(feature = "machine-esp32s3")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-esp32s3")))]
pub static ESP32S3: CatalogEntry = CatalogEntry {
    name: "esp32s3",
    summary: "Espressif ESP32-S3 (Blockstream Jade Plus): two Xtensa LX7 cores, flash and PSRAM behind the MMU",
    media: &["flash", "rom"],
    source: include_str!("../../machines/esp32s3.machine"),
};

/// An STM32F407VGT6 microcontroller, when this build has a Cortex-M core.
///
/// A real part rather than a synthetic board: the microcontroller on ST's own
/// STM32F4 Discovery. It is where an M-profile core is exercised through a
/// machine file, and where the answer to "how does a peripheral raise an
/// interrupt on a core whose NVIC is *inside* it" is written down — one line,
/// `wire usart2.irq -> cpu.irq38`, with the number out of RM0090's vector
/// table. The `firmware` slot takes the flash image the core boots from.
#[cfg(feature = "machine-stm32f407")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32f407")))]
pub static STM32F407: CatalogEntry = CatalogEntry {
    name: "stm32f407",
    summary: "STM32F407VGT6: Cortex-M4 at 168 MHz, 1 MiB flash, three SRAM banks, six GPIO ports, USART2",
    // Only `firmware` — the flash image, which the core fetches its initial
    // `SP` and `PC` out of through the boot alias at zero.
    media: &["firmware"],
    source: include_str!("../../machines/stm32f407.machine"),
};

/// An STM32F427VIT6: the F407 board's part grown into an F42x — IDCODE 0x419,
/// SRAM3, 2 MiB of dual-bank flash, the FMC — with an ST7789V on the FMC's
/// first chip select, driven over the 8080 parallel bus with `D/CX` on
/// `FMC_A16`. Derived from `stm32f407` by `scripts/gen-stm32f4-machines.py`.
/// The `firmware` slot takes the flash image.
#[cfg(feature = "machine-stm32f427")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32f427")))]
pub static STM32F427: CatalogEntry = CatalogEntry {
    name: "stm32f427",
    summary: "STM32F427VIT6: Cortex-M4F at 168 MHz, 2 MiB dual-bank flash, 192 + 64 KiB SRAM, an ST7789V 240x240 TFT on the FMC",
    media: &["firmware"],
    source: include_str!("../../machines/stm32f427.machine"),
};

/// An STM32F469NIH6 on an STM32F469I-DISCO: the F427 board grown into an
/// F469 — IDCODE 0x434, 320 KiB of SRAM, 16 MiB of SDRAM on the FMC — with
/// the LTDC and the DSI Host driving an Orise OTM8009A 480x800 panel, and an
/// FT6x06 touch controller. Derived from `stm32f427` by
/// `scripts/gen-stm32f4-machines.py`. The `firmware` slot takes the flash
/// image.
#[cfg(feature = "machine-stm32f469")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32f469")))]
pub static STM32F469: CatalogEntry = CatalogEntry {
    name: "stm32f469",
    summary: "STM32F469NIH6 (STM32F469I-DISCO): Cortex-M4F at 168 MHz, 2 MiB flash, 320 + 64 KiB SRAM, 16 MiB SDRAM, LTDC + DSI Host to an OTM8009A 480x800 panel",
    media: &["firmware"],
    source: include_str!("../../machines/stm32f469.machine"),
};

/// An STM32U575ZIT6Q microcontroller, when this build has a Cortex-M33.
///
/// The NUCLEO-U575ZI-Q's part, with TrustZone off: a Cortex-M33 that boots
/// through `VTOR` at 0x08000000 rather than a boot alias at zero, on a clock
/// tree `st.rcc` drives live from MSIS at 4 MHz. The `firmware` slot takes the
/// flash image.
#[cfg(feature = "machine-stm32u575")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32u575")))]
pub static STM32U575: CatalogEntry = CatalogEntry {
    name: "stm32u575",
    summary: "STM32U575ZIT6Q: Cortex-M33 up to 160 MHz, 2 MiB flash, 768 KiB SRAM, GPIO A-I, six U(S)ARTs",
    media: &["firmware"],
    source: include_str!("../../machines/stm32u575.machine"),
};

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
    source: include_str!("../../machines/rp2350a.machine"),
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
    source: include_str!("../../machines/rp2350a-riscv.machine"),
};

/// A Kendryte K210 on its own: two RV64GC harts of the privileged
/// specification 1.9.1, 8 MiB of SRAM and a 16 MiB boot flash on SPI3, with
/// no display — the base [`K210`] and [`M5STICKV`] extend. The `firmware`
/// slot takes an application `.bin`, loaded as the boot ROM would load it;
/// the `flash` slot takes the whole flash, which the ROM reads.
#[cfg(feature = "machine-k210")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-k210")))]
pub static K210_SOC: CatalogEntry = CatalogEntry {
    name: "k210-soc",
    summary: "Kendryte K210 alone: two RV64GC harts (privileged 1.9.1), 8 MiB SRAM, 16 MiB SPI flash; the base the K210 boards extend",
    media: &["firmware", "flash"],
    source: include_str!("../../machines/k210-soc.machine"),
};

/// A Kendryte K210 on a Sipeed Maix Dock/Go: [`K210_SOC`] with an ST7789
/// panel on SPI0 — the chip under the Maix modules and the other boards Krux
/// runs on. Its description `include`s k210-soc's and `extends` it.
#[cfg(feature = "machine-k210")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-k210")))]
pub static K210: CatalogEntry = CatalogEntry {
    name: "k210",
    summary: "Kendryte K210 (Maix, Krux boards): two RV64GC harts (privileged 1.9.1), 8 MiB SRAM, 16 MiB SPI flash, ST7789 panel",
    media: &["firmware", "flash"],
    source: include_str!("../../machines/k210.machine"),
};

/// M5Stack's StickV: [`K210_SOC`] with its 1.14" 135x240 ST7789 IPS panel,
/// the AXP192 power-management IC on I2C and the A and B buttons — the
/// smallest board Krux runs on. Its description `include`s k210-soc's and
/// `extends` it.
#[cfg(feature = "machine-m5stickv")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-m5stickv")))]
pub static M5STICKV: CatalogEntry = CatalogEntry {
    name: "m5stickv",
    summary: "M5Stack StickV: a K210 with a 135x240 ST7789 IPS panel, an AXP192 PMU and two buttons (Krux's M5StickV)",
    media: &["firmware", "flash"],
    source: include_str!("../../machines/m5stickv.machine"),
};

/// Sipeed's Maix Amigo: [`K210_SOC`] with its 3.5" 320x480 ILI9486 panel on
/// SPI0's octal 8-bit bus, the FT6x36 touch panel and the AXP173 PMU on I2C,
/// the OV7740 camera and three buttons — Krux's Amigo. Its description
/// `include`s k210-soc's and `extends` it.
#[cfg(feature = "machine-maix-amigo")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-maix-amigo")))]
pub static MAIX_AMIGO: CatalogEntry = CatalogEntry {
    name: "maix-amigo",
    summary: "Sipeed Maix Amigo: a K210 with a 320x480 ILI9486 panel, FT6x36 touch, an AXP173 PMU, an OV7740 camera and three buttons (Krux's Amigo)",
    media: &["firmware", "flash"],
    source: include_str!("../../machines/maix-amigo.machine"),
};

/// An STM32U585AII6Q microcontroller: the U575 plus the HASH processor, as on
/// the B-U585I-IOT02A Discovery kit.
#[cfg(feature = "machine-stm32u585")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32u585")))]
pub static STM32U585: CatalogEntry = CatalogEntry {
    name: "stm32u585",
    summary: "STM32U585AII6Q: the STM32U575 plus the HASH processor (SHA-1/224/256, MD5, HMAC)",
    media: &["firmware"],
    source: include_str!("../../machines/stm32u585.machine"),
};

/// The STM32U585AII6Q with TrustZone enabled (`TZEN = 1`): the core has both
/// security states and boots Secure at `SECBOOTADD0` (`0x0C000000`), every
/// memory and peripheral answers at its Secure alias too, and GTZC1/GTZC2
/// gate the securable peripherals and SRAM blocks by security and privilege.
#[cfg(feature = "machine-stm32u585-tz")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32u585-tz")))]
pub static STM32U585_TZ: CatalogEntry = CatalogEntry {
    name: "stm32u585-tz",
    summary: "STM32U585AII6Q with TrustZone on: Secure boot at 0x0C000000, Secure aliases, GTZC gating peripherals and SRAM",
    media: &["firmware"],
    source: include_str!("../../machines/stm32u585-tz.machine"),
};

/// An STM32WB55RG, as on ST's NUCLEO-WB55RG: a Cortex-M4F with its radio
/// coprocessor modelled as ST's wireless stack behind the IPCC mailbox, so
/// BLE firmware boots CPU2, builds its GATT database and advertises — with no
/// radio, so nothing is ever on the air. The `firmware` slot takes the flash
/// image.
#[cfg(feature = "machine-stm32wb55")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32wb55")))]
pub static STM32WB55: CatalogEntry = CatalogEntry {
    name: "stm32wb55",
    summary: "STM32WB55RG: Cortex-M4F at 64 MHz, 1 MiB flash, 256 KiB SRAM, and a BLE coprocessor with no radio",
    media: &["firmware"],
    source: include_str!("../../machines/stm32wb55.machine"),
};

/// An STM32WB35CE: the WB55 with 512 KiB of flash, 32 KiB of SRAM1 and no
/// GPIOD, LCD, SPI2 or TSC.
#[cfg(feature = "machine-stm32wb35")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32wb35")))]
pub static STM32WB35: CatalogEntry = CatalogEntry {
    name: "stm32wb35",
    summary: "STM32WB35CE: the STM32WB55 with 512 KiB flash and 96 KiB SRAM, no LCD, SPI2 or GPIOD",
    media: &["firmware"],
    source: include_str!("../../machines/stm32wb35.machine"),
};

/// An STM32L476RG, as on ST's NUCLEO-L476RG: a Cortex-M4F that boots on the
/// 4 MHz MSI through the alias at zero, with USART2 — that board's ST-LINK
/// virtual COM port — as the console. The `firmware` slot takes the flash
/// image.
#[cfg(feature = "machine-stm32l476")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32l476")))]
pub static STM32L476: CatalogEntry = CatalogEntry {
    name: "stm32l476",
    summary: "STM32L476RG: Cortex-M4F up to 80 MHz, 1 MiB flash, 96 + 32 KiB SRAM, GPIO A-H, USART2",
    media: &["firmware"],
    source: include_str!("../../machines/stm32l476.machine"),
};

/// An STM32C011F6: a Cortex-M0+ that boots on its 48 MHz RC divided by four,
/// with USART2 as the console. The `firmware` slot takes the flash image.
#[cfg(feature = "machine-stm32c011")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32c011")))]
pub static STM32C011: CatalogEntry = CatalogEntry {
    name: "stm32c011",
    summary: "STM32C011F6: Cortex-M0+ up to 48 MHz, 32 KiB flash, 6 KiB SRAM, GPIO A/B/C/F, \
              I2C1, SPI1, USART2",
    media: &["firmware"],
    source: include_str!("../../machines/stm32c011.machine"),
};

/// An STM32F042K6: a Cortex-M0 with 32 KiB of flash and 6 KiB of SRAM, a
/// crystal-less USB FS device, USART2 as the console and USART1 on the uart
/// link `iso7816`. The chip ships as the `stm32f042-chip` template too, for a
/// board that pairs it with a secure element.
#[cfg(feature = "machine-stm32f042")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32f042")))]
pub static STM32F042: CatalogEntry = CatalogEntry {
    name: "stm32f042",
    summary: "STM32F042K6: Cortex-M0 at 48 MHz, 32 KiB flash, 6 KiB SRAM, USB FS, USART2 console",
    media: &["firmware"],
    source: include_str!("../../machines/stm32f042.machine"),
};

/// An STM32F205RE: the F4's predecessor, a Cortex-M3 with no FPU that boots on
/// the 16 MHz HSI through the alias at zero, with USART2 as the console, USB
/// OTG FS as a device and SPI1 free for an OLED. The `firmware` slot takes the
/// flash image.
#[cfg(feature = "machine-stm32f205")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32f205")))]
pub static STM32F205: CatalogEntry = CatalogEntry {
    name: "stm32f205",
    summary: "STM32F205RE: Cortex-M3 up to 120 MHz, 512 KiB flash, 112 + 16 KiB SRAM, USART2, OTG FS",
    media: &["firmware"],
    source: include_str!("../../machines/stm32f205.machine"),
};

/// An STM32L496RG: the L49x/L4Ax half of RM0351, with 256 KiB of SRAM1, 64 KiB
/// of SRAM2 aliased straight after it, a fourth I2C, and the Firewall in the
/// core's bus path, so a bootloader's call gate is enforced. Boots on the
/// 4 MHz MSI through the alias at zero; the `firmware` slot takes the flash
/// image.
#[cfg(feature = "machine-stm32l496")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32l496")))]
pub static STM32L496: CatalogEntry = CatalogEntry {
    name: "stm32l496",
    summary: "STM32L496RG: Cortex-M4F up to 80 MHz, 1 MiB flash, 256 + 64 KiB SRAM, GPIO A-I, the firewall enforced",
    media: &["firmware"],
    source: include_str!("../../machines/stm32l496.machine"),
};

/// An STM32H743ZI, as on ST's NUCLEO-H743ZI2: a Cortex-M7 with its caches
/// and TCMs, booting from flash on the 64 MHz HSI, with USART3 — that board's
/// ST-LINK virtual COM port — as the console. The `firmware` slot takes the
/// flash image.
#[cfg(feature = "machine-stm32h743")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32h743")))]
pub static STM32H743: CatalogEntry = CatalogEntry {
    name: "stm32h743",
    summary: "STM32H743ZI: Cortex-M7 up to 480 MHz with L1 caches and TCMs, 2 MiB flash, 1 MiB SRAM, USART3",
    media: &["firmware"],
    source: include_str!("../../machines/stm32h743.machine"),
};

/// An STM32H753VI, the part in Foundation Passport: the H743 with its CRYP
/// and HASH accelerators, in the LQFP100. The `firmware` slot takes the flash
/// image.
#[cfg(feature = "machine-stm32h753")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32h753")))]
pub static STM32H753: CatalogEntry = CatalogEntry {
    name: "stm32h753",
    summary: "STM32H753VI: the H743 with CRYP (AES/DES/TDES) and HASH (SHA-1/2, MD5, HMAC)",
    media: &["firmware"],
    source: include_str!("../../machines/stm32h753.machine"),
};

/// An STM32H747XI, as on ST's STM32H747I-DISCO, from its Cortex-M7's side:
/// the H743's blocks plus the MIPI DSI Host at 0x50000000 driving a 480x800
/// DSI panel, the hardware semaphore, and the dual-core RCC, PWR and flash
/// option bytes. The Cortex-M4 is held. The `firmware` slot takes the flash
/// image.
#[cfg(feature = "machine-stm32h747")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32h747")))]
pub static STM32H747: CatalogEntry = CatalogEntry {
    name: "stm32h747",
    summary: "STM32H747XI (M7 side): the H743's blocks plus the MIPI DSI Host and a 480x800 DSI panel, HSEM",
    media: &["firmware"],
    source: include_str!("../../machines/stm32h747.machine"),
};

/// An STM32H757XI: the H747 board with its CRYP and HASH accelerators, as the
/// H753 is the H743. The `firmware` slot takes the flash image.
#[cfg(feature = "machine-stm32h757")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32h757")))]
pub static STM32H757: CatalogEntry = CatalogEntry {
    name: "stm32h757",
    summary: "STM32H757XI (M7 side): the H747 board with CRYP (AES/DES/TDES) and HASH (SHA-1/2, MD5, HMAC)",
    media: &["firmware"],
    source: include_str!("../../machines/stm32h757.machine"),
};

/// An STM32L4S5VI: the STM32L4+ of RM0432, with 2 MiB of dual-bank flash,
/// 640 KiB of SRAM in one run, the Firewall in the core's bus path, and both
/// OCTOSPIs behind their I/O manager, whose port 1 is the SPI bus `ospi-p1`.
/// Boots on the 4 MHz MSI through the alias at zero; the `firmware` slot takes
/// the flash image.
#[cfg(feature = "machine-stm32l4s5")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32l4s5")))]
pub static STM32L4S5: CatalogEntry = CatalogEntry {
    name: "stm32l4s5",
    summary: "STM32L4S5VI: Cortex-M4F up to 120 MHz, 2 MiB flash, 640 KiB SRAM, OCTOSPI, \
              the firewall enforced",
    media: &["firmware"],
    source: include_str!("../../machines/stm32l4s5.machine"),
};

/// A Nordic nRF52832-QFAA, as on the nRF52 DK: a Cortex-M4F at 64 MHz that
/// boots straight from flash at zero, with UARTE0 as the console. The
/// `firmware` slot takes the flash image. The RADIO is not modelled.
#[cfg(feature = "machine-nrf52832")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-nrf52832")))]
pub static NRF52832: CatalogEntry = CatalogEntry {
    name: "nrf52832",
    summary: "nRF52832-QFAA: Cortex-M4F at 64 MHz, 512 KiB flash, 64 KiB RAM, PPI, UARTE0 (no RADIO)",
    media: &["firmware"],
    source: include_str!("../../machines/nrf52832.machine"),
};

/// A Nordic nRF52840-QIAA, as on the nRF52840 DK: the 52832's core with
/// 1 MiB of flash, 256 KiB of RAM, a second GPIO port and more instances. The
/// `firmware` slot takes the flash image. The RADIO, USBD and QSPI are not
/// modelled.
#[cfg(feature = "machine-nrf52840")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-nrf52840")))]
pub static NRF52840: CatalogEntry = CatalogEntry {
    name: "nrf52840",
    summary: "nRF52840-QIAA: Cortex-M4F at 64 MHz, 1 MiB flash, 256 KiB RAM, P0/P1, PPI, UARTE0/1 (no RADIO, USBD, QSPI)",
    media: &["firmware"],
    source: include_str!("../../machines/nrf52840.machine"),
};

/// A Microchip ATSAMD51J20A, the BitBox02's part: a Cortex-M4F that boots
/// straight from flash at zero on the 48 MHz DFLL, with SERCOM0 as the
/// console and the USB device on the `usb` bus. The `firmware` slot takes the
/// flash image.
#[cfg(feature = "machine-samd51j20a")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-samd51j20a")))]
pub static SAMD51J20A: CatalogEntry = CatalogEntry {
    name: "samd51j20a",
    summary: "ATSAMD51J20A: Cortex-M4F up to 120 MHz, 1 MiB flash, 256 KiB SRAM, SERCOM, USB device, \
              TRNG, AES, ICM",
    media: &["firmware"],
    source: include_str!("../../machines/samd51j20a.machine"),
};

/// The BitBox02: the ATSAMD51J20A board with its secure chip and touch
/// sliders, for a released BitBox02 firmware.
#[cfg(feature = "machine-bitbox02")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-bitbox02")))]
pub static BITBOX02: CatalogEntry = CatalogEntry {
    name: "bitbox02",
    summary: "BitBox02: an ATSAMD51J20A with a provisioned ATECC608A on SERCOM5 and the touch \
              sliders on the PTC",
    media: &["firmware"],
    source: include_str!("../../machines/bitbox02.machine"),
};

/// The chip templates this build ships, as `(stem, text)`: descriptions that
/// hold only a `template`, for a board to `include` and instantiate.
///
/// They are not [`machines`] — there is nothing in one to run — but
/// [`ShippedIncludes`] finds them, so a catalog board can be the chip plus
/// its surroundings without a copy of the chip in its own file.
#[allow(unused_mut, clippy::vec_init_then_push)]
#[must_use]
pub fn templates() -> Vec<(&'static str, &'static str)> {
    compose()
        .expect("this build's families compose")
        .templates()
        .to_vec()
}

/// The text of one chip template this build ships, by name.
///
/// `name` is the template's own name (`"stm32c011"`, what `instance copro =
/// stm32c011()` calls), its file's stem (`"stm32c011-chip"`) or the file name
/// an `include` writes (`"stm32c011-chip.machine"`). `None` for a template
/// this build does not have — its machine feature is off — or never had.
///
/// The text is what [`ShippedIncludes`] serves for `include
/// "stm32c011-chip.machine"`, so a board in another crate can either build
/// through that loader or hand this text to a loader of its own.
#[must_use]
pub fn template(name: &str) -> Option<&'static str> {
    let file = name.strip_prefix("machines/").unwrap_or(name);
    let stem = file.strip_suffix(".machine").unwrap_or(file);
    templates()
        .into_iter()
        .find(|(t, _)| *t == stem || t.strip_suffix("-chip") == Some(stem))
        .map(|(_, text)| text)
}

/// Every machine this build can realize, in catalog order.
// One `#[cfg]`-gated push per shipped machine, which is what the lint is
// complaining about: a `vec![]` literal cannot carry an attribute on one of its
// elements, so the push form is the only one that expresses "this entry exists
// only in some builds".
#[allow(unused_mut, clippy::vec_init_then_push)]
#[must_use]
pub fn machines() -> Vec<&'static CatalogEntry> {
    compose()
        .expect("this build's families compose")
        .machines()
        .to_vec()
}

/// One shipped machine by name, with or without its `.machine` suffix.
#[must_use]
pub fn machine(name: &str) -> Option<&'static CatalogEntry> {
    compose().ok()?.machine(name)
}

/// The images this build carries for `machine`, the first being its default.
///
/// Empty for a machine that ships none, which is most of them: a PC's BIOS and
/// a cartridge are the user's to supply, and `ROADMAP.md` §1 is why rsemu will
/// not "helpfully" carry someone else's.
///
/// The order is the order a host offers them in, and index `0` is what a
/// machine gets when its slot is left unbound.
#[must_use]
pub fn builtins(machine: &str) -> &'static [BuiltinImage] {
    compose().map_or(&[], |c| c.builtins(machine))
}

/// The media slot rsemu's own legacy PC BIOS goes in, on the boards that take
/// it.
pub const GENERATED_BIOS_SLOT: &str = "bios";

/// Whether rsemu ships firmware for `machine`'s `bios` slot.
///
/// **The one list of which boards do**, for the three front ends that each
/// used to keep their own: the CLI's, the C ABI's and the browser's. They had
/// parted — the CLI learned that `pc-at-smp` boots on this firmware, and a
/// page or a C host building the same board was still refused over an unbound
/// `bios` slot.
///
/// `pc-at` and its two-processor twin, and only because `ROADMAP.md` phase 6a
/// said they must: every legacy PC BIOS anyone could otherwise reach for is
/// GPL, and running one is fine while shipping one is not. `machine` is a
/// catalog name or a path to a `.machine` file of that name; a build without
/// the `fw-pcbios` feature answers `false` for everything.
#[must_use]
pub fn has_generated_bios(machine: &str) -> bool {
    compose().is_ok_and(|c| c.generated_firmware(machine).is_some())
}

/// The firmware for `machine`'s `bios` slot, when the user left it unbound.
///
/// `None` unless [`has_generated_bios`]. Unlike a [`BuiltinImage`] these bytes
/// do not exist until somebody asks: the firmware's MP, ACPI and SMBIOS tables
/// describe the board it is about to run in, so it is assembled from `file`
/// and `text`, the description being built — a copy of `pc-at` with a second
/// processor added gets a table with two processors in it. A description the
/// firmware cannot read falls back to the shipped board's, so a table
/// generator is never the reason a machine will not start.
#[must_use]
pub fn generated_bios(machine: &str, file: &str, text: &str) -> Option<Vec<u8>> {
    let firmware = compose().ok()?.generated_firmware(machine)?;
    Some((firmware.generate)(file, text))
}

/// Every device class this build can construct: [`compose`]'s registry.
///
/// # Errors
///
/// As [`compose`]: [`Error::Config`](crate::core::Error::Config) if two
/// families claimed one class name, which is a bug in a family's `register`
/// rather than in a machine description.
pub fn registry() -> Result<Registry> {
    Ok(compose()?.registry().clone())
}

/// Every class that takes part in the memory map and the wire graph.
///
/// # The PPU and the APU
///
/// Both are **lazily advanced** (`ROADMAP.md` §4.2): they hold their own tick
/// and are caught up by whoever accesses them, through
/// [`LazyHandle`](crate::core::sched::LazyHandle). They were kept out of this
/// table until a class could *declare* that, because a PPU that is mapped and
/// wired and then never advanced reports VBlank clear forever — a worse machine
/// than one with no PPU at all, where the open bus at least reads as ones.
///
/// [`Device::is_lazy`](crate::core::Device::is_lazy) is that declaration, and
/// [`realize`](mod@crate::machine::realize) registers such a device on its clock
/// domain and hands it back the handle its own `MemOps` syncs through. So they
/// are bound.
///
/// # Errors
///
/// As [`registry`].
pub fn bindings() -> Result<Bindings> {
    Ok(compose()?.bindings().clone())
}

/// What the validator checks a machine file against: [`compose`]'s class
/// table.
///
/// # Panics
///
/// If the build's families do not compose — two of them claiming one class,
/// board or migration step — which is a bug in the build that every
/// [`registry`] caller and this module's tests report first.
#[must_use]
pub fn classes() -> ClassTable {
    compose()
        .expect("this build's families compose")
        .classes()
        .clone()
}

/// A family's entry point: `<family>::register`.
type Register = fn(&mut Catalog) -> Result<()>;

/// Every family this build composes, in the order [`compose`] registers
/// them, as `(key, register)`.
///
/// One `#[cfg]` arm per family, under the feature its module is compiled
/// for. Each family's `register` carries the arms for its own components —
/// classes, bindings, schemas and snapshot migrations — and registers the
/// families its boards need, so this list is pure composition.
#[allow(unused_mut, clippy::vec_init_then_push)]
fn families() -> Vec<(&'static str, Register)> {
    let mut out: Vec<(&'static str, Register)> = Vec::new();
    #[cfg(feature = "cpu-mos6502")]
    out.push(("cpu-mos6502", crate::cpu::mos6502::register));
    #[cfg(feature = "cpu-w65c816")]
    out.push(("cpu-w65c816", crate::cpu::w65c816::register));
    #[cfg(feature = "cpu-spc700")]
    out.push(("cpu-spc700", crate::cpu::spc700::register));
    #[cfg(feature = "cpu-sm83")]
    out.push(("cpu-sm83", crate::cpu::sm83::register));
    #[cfg(feature = "cpu-z80")]
    out.push(("cpu-z80", crate::cpu::z80::register));
    #[cfg(feature = "cpu-m68k")]
    out.push(("cpu-m68k", crate::cpu::m68k::register));
    #[cfg(feature = "cpu-mips")]
    out.push(("cpu-mips", crate::cpu::mips::register));
    #[cfg(feature = "cpu-xtensa")]
    out.push(("cpu-xtensa", crate::cpu::xtensa::register));
    #[cfg(feature = "cpu-sh4a")]
    out.push(("cpu-sh4a", crate::cpu::sh4a::register));
    #[cfg(feature = "cpu-riscv")]
    out.push(("cpu-riscv", crate::cpu::riscv::register));
    #[cfg(feature = "cpu-x86")]
    out.push(("cpu-x86", crate::cpu::x86::register));
    #[cfg(any(
        feature = "cpu-arm-a64",
        feature = "cpu-arm-aprofile",
        feature = "cpu-arm-v7m"
    ))]
    out.push(("cpu-arm", crate::cpu::arm::register));
    out.push(("bus", crate::bus::family::register));
    out.push(("dev-platform", crate::dev::platform::register));
    out.push(("dev-storage", crate::dev::storage::register));
    out.push(("dev-display", crate::dev::display::register));
    out.push(("dev-periph", crate::dev::periph::register));
    out.push(("dev-secure", crate::dev::secure::register));
    #[cfg(any(
        feature = "dev-usb-ehci",
        feature = "dev-usb-chipidea",
        feature = "dev-usb-dwc2",
        feature = "dev-usb-hid",
        feature = "dev-usb-cdc-host",
        feature = "dev-usb-msd",
        feature = "dev-usb-hub",
        feature = "dev-usb-xhci"
    ))]
    out.push(("dev-usb", crate::dev::usb::register));
    #[cfg(feature = "dev-nes")]
    out.push(("dev-nes", crate::dev::nes::register));
    #[cfg(feature = "dev-snes")]
    out.push(("dev-snes", crate::dev::snes::register));
    #[cfg(feature = "dev-gb")]
    out.push(("dev-gb", crate::dev::gb::register));
    #[cfg(feature = "dev-sms")]
    out.push(("dev-sms", crate::dev::sms::register));
    out.push(("dev-apple", crate::dev::apple::register));
    #[cfg(feature = "dev-amiga")]
    out.push(("dev-amiga", crate::dev::amiga::register));
    #[cfg(feature = "dev-mos8520")]
    out.push(("dev-mos", crate::dev::mos::register));
    #[cfg(feature = "dev-mac")]
    out.push(("dev-mac", crate::dev::mac::register));
    #[cfg(feature = "dev-pc")]
    out.push(("dev-pc", crate::dev::pc::register));
    #[cfg(any(
        feature = "dev-stm32",
        feature = "dev-stm32-dma",
        feature = "dev-stm32-dma2d",
        feature = "dev-stm32-ltdc",
        feature = "dev-stm32-dsi",
        feature = "dev-stm32-dmamux",
        feature = "dev-stm32-sdmmc",
        feature = "dev-stm32-sdio",
        feature = "dev-stm32-spi",
        feature = "dev-stm32-spi-h7",
        feature = "dev-stm32-octospi",
        feature = "dev-stm32-quadspi",
        feature = "dev-stm32-i2c",
        feature = "dev-stm32-i2c-v2",
        feature = "dev-stm32-tim",
        feature = "dev-stm32-exti",
        feature = "dev-stm32-firewall",
        feature = "dev-stm32-gtzc",
        feature = "dev-stm32-gpdma",
        feature = "dev-stm32-wdg",
        feature = "dev-stm32-dbgmcu",
        feature = "dev-stm32-crc",
        feature = "dev-stm32-fmc",
        feature = "dev-stm32-usbfs",
        feature = "dev-stm32-hash",
        feature = "dev-stm32-cryp",
        feature = "dev-stm32-saes",
        feature = "dev-stm32-aes",
        feature = "dev-stm32-pka",
        feature = "dev-stm32-flash",
        feature = "dev-stm32-flash-h7",
        feature = "dev-stm32-flash-f0",
        feature = "dev-stm32-rcc",
        feature = "dev-stm32-rcc-f0",
        feature = "dev-stm32-pwr",
        feature = "dev-stm32-icache",
        feature = "dev-stm32-rtc",
        feature = "dev-stm32-tamp",
        feature = "dev-stm32-rng",
        feature = "dev-stm32-ipcc",
        feature = "dev-stm32-hsem",
        feature = "dev-stm32-crs",
        feature = "dev-stm32-adc",
        feature = "dev-stm32-tsc",
        feature = "dev-stm32-wb-cpu2",
        feature = "machine-spi-flash"
    ))]
    out.push(("dev-stm32", crate::dev::stm32::register));
    #[cfg(feature = "dev-rp2350")]
    out.push(("dev-rp2", crate::dev::rp2::register));
    #[cfg(feature = "dev-k210")]
    out.push(("dev-k210", crate::dev::k210::register));
    #[cfg(feature = "dev-nrf52")]
    out.push(("dev-nrf52", crate::dev::nrf52::register));
    #[cfg(feature = "dev-samd51")]
    out.push(("dev-samd51", crate::dev::samd51::register));
    #[cfg(feature = "dev-esp32")]
    out.push(("dev-esp32", crate::dev::esp32::register));
    #[cfg(feature = "dev-bcm2835")]
    out.push(("dev-bcm2835", crate::dev::bcm2835::register));
    #[cfg(feature = "dev-rcar")]
    out.push(("dev-rcar", crate::dev::rcar::register));
    #[cfg(feature = "dev-sgx")]
    out.push(("dev-sgx", crate::dev::sgx::register));
    #[cfg(feature = "dev-navi")]
    out.push(("dev-navi", crate::dev::navi::register));
    out.push(("rsemu-boards", unmoved_boards));
    out
}

/// The boards, chip templates, built-in images and generated firmware no
/// family has taken over yet (`docs/split/design.md` §5, A5): emptied one
/// family at a time, then deleted.
#[allow(unused_variables)]
fn unmoved_boards(c: &mut Catalog) -> Result<()> {
    c.family("rsemu-boards", |c| {
        #[cfg(feature = "machine-alphard-navi")]
        c.add_machine(&ALPHARD_NAVI)?;
        #[cfg(feature = "machine-raspi0")]
        c.add_machine(&RASPI0)?;
        #[cfg(feature = "machine-seedsigner")]
        c.add_machine(&SEEDSIGNER)?;
        #[cfg(feature = "machine-esp32")]
        c.add_machine(&ESP32)?;
        #[cfg(feature = "machine-esp32s3")]
        c.add_machine(&ESP32S3)?;
        #[cfg(feature = "machine-spi-flash")]
        c.add_machine(&SPI_FLASH)?;
        #[cfg(feature = "machine-stm32f407")]
        c.add_machine(&STM32F407)?;
        #[cfg(feature = "machine-stm32f427")]
        c.add_machine(&STM32F427)?;
        #[cfg(feature = "machine-stm32f469")]
        c.add_machine(&STM32F469)?;
        #[cfg(feature = "machine-stm32u575")]
        c.add_machine(&STM32U575)?;
        #[cfg(feature = "machine-stm32u585")]
        c.add_machine(&STM32U585)?;
        #[cfg(feature = "machine-stm32u585-tz")]
        c.add_machine(&STM32U585_TZ)?;
        #[cfg(feature = "machine-stm32wb55")]
        c.add_machine(&STM32WB55)?;
        #[cfg(feature = "machine-stm32wb35")]
        c.add_machine(&STM32WB35)?;
        #[cfg(feature = "machine-stm32l476")]
        c.add_machine(&STM32L476)?;
        #[cfg(feature = "machine-stm32c011")]
        c.add_machine(&STM32C011)?;
        #[cfg(feature = "machine-stm32f042")]
        c.add_machine(&STM32F042)?;
        #[cfg(feature = "machine-stm32f205")]
        c.add_machine(&STM32F205)?;
        #[cfg(feature = "machine-stm32l496")]
        c.add_machine(&STM32L496)?;
        #[cfg(feature = "machine-stm32h743")]
        c.add_machine(&STM32H743)?;
        #[cfg(feature = "machine-stm32h753")]
        c.add_machine(&STM32H753)?;
        #[cfg(feature = "machine-stm32h747")]
        c.add_machine(&STM32H747)?;
        #[cfg(feature = "machine-stm32h757")]
        c.add_machine(&STM32H757)?;
        #[cfg(feature = "machine-stm32l4s5")]
        c.add_machine(&STM32L4S5)?;
        #[cfg(feature = "machine-nrf52832")]
        c.add_machine(&NRF52832)?;
        #[cfg(feature = "machine-nrf52840")]
        c.add_machine(&NRF52840)?;
        #[cfg(feature = "machine-samd51j20a")]
        c.add_machine(&SAMD51J20A)?;
        #[cfg(feature = "machine-bitbox02")]
        c.add_machine(&BITBOX02)?;
        #[cfg(feature = "machine-rp2350a")]
        c.add_machine(&RP2350A)?;
        #[cfg(feature = "machine-rp2350a-riscv")]
        c.add_machine(&RP2350A_RISCV)?;
        #[cfg(feature = "machine-k210")]
        c.add_machine(&K210_SOC)?;
        #[cfg(feature = "machine-k210")]
        c.add_machine(&K210)?;
        #[cfg(feature = "machine-m5stickv")]
        c.add_machine(&M5STICKV)?;
        #[cfg(feature = "machine-maix-amigo")]
        c.add_machine(&MAIX_AMIGO)?;
        #[cfg(feature = "machine-stm32f042")]
        c.add_template(
            "stm32f042-chip",
            include_str!("../../machines/stm32f042-chip.machine"),
        )?;
        #[cfg(feature = "machine-stm32c011")]
        c.add_template(
            "stm32c011-chip",
            include_str!("../../machines/stm32c011-chip.machine"),
        )?;
        Ok(())
    })
}

/// [`BuildOptions`] wired to this build's classes, bindings, shipped
/// descriptions ([`includes`]) and snapshot migrations
/// ([`default_migrations`](crate::machine::default_migrations)).
///
/// The caller adds media and parameter overrides; everything else about "what
/// this binary knows" is already here.
///
/// # Errors
///
/// As [`compose`], whose [`Catalog::build_options`] this is.
pub fn build_options() -> Result<BuildOptions> {
    Ok(compose()?.build_options())
}

/// This build's whole catalog as a [`Catalog`] value: every enabled
/// family's `register`, in `families()` order — their classes, bindings,
/// schemas, snapshot migrations, boards, chip templates, built-in images and
/// generated firmware.
///
/// Every other function here is a view of it: [`registry`], [`bindings`],
/// [`classes`], [`machines`], [`templates`], [`builtins`],
/// [`generated_bios`] and
/// [`default_migrations`](crate::machine::default_migrations) are its
/// tables, composed afresh on each call, and [`Catalog::build`] on it builds exactly what
/// [`build_catalog_with_hosts`] does.
///
/// # Errors
///
/// [`Error::Config`](crate::core::Error::Config) if two families claim one
/// class name or one board, and [`Error::State`](crate::core::Error::State)
/// if two claim one migration step: a bug in the build, not in a machine
/// description.
pub fn compose() -> Result<Catalog> {
    let mut catalog = Catalog::new();
    for (_, register) in families() {
        register(&mut catalog)?;
    }
    Ok(catalog)
}

/// Build a shipped machine by catalog name.
///
/// `media` binds the slots the description names: for the NES that is
/// `[("cart", &image)]`, which is what `--cart smb.nes` becomes.
///
/// # Errors
///
/// If the name is not in this build's catalog, or anything
/// [`build`](crate::machine::build) refuses — including a media slot the
/// caller did not bind.
pub fn build_catalog(name: &str, media: &[(&str, &[u8])]) -> Result<Machine> {
    build_catalog_with_hosts(name, media).map(|(machine, _)| machine)
}

/// Build a shipped machine and keep the host objects its devices opened.
///
/// The same build as [`build_catalog`], with the other end of every character
/// port, pad and signal the machine asked for — see
/// [`core::hosts`](crate::core::hosts). `build_catalog` drops that table, which
/// is right for a caller that only drives the machine and reads its snapshot,
/// and useless to one that wants to type at it.
///
/// # Errors
///
/// As [`build_catalog`].
pub fn build_catalog_with_hosts(
    name: &str,
    media: &[(&str, &[u8])],
) -> Result<(Machine, alloc::sync::Arc<crate::core::hosts::HostObjects>)> {
    let entry = machine(name).ok_or_else(|| unknown(name))?;
    let catalog = compose()?;
    let mut options = catalog.build_options();
    for (slot, bytes) in media {
        options.realize.media.insert(*slot, *bytes);
    }
    let machine = crate::machine::build(entry.name, entry.source, catalog.registry(), &options)?;
    Ok((machine, options.realize.hosts))
}

/// The error for a machine this build does not ship.
fn unknown(name: &str) -> crate::core::Error {
    let mut message = String::from("no machine named `");
    message.push_str(name);
    message.push_str("` in this build; it has ");
    let names: Vec<&str> = machines().into_iter().map(|m| m.name).collect();
    if names.is_empty() {
        message.push_str("none (enable a `machine-*` feature)");
    } else {
        for (i, n) in names.iter().enumerate() {
            if i != 0 {
                message.push_str(", ");
            }
            message.push('`');
            message.push_str(n);
            message.push('`');
        }
    }
    crate::core::Error::Config {
        at: String::from("catalog"),
        message,
    }
}

#[cfg(test)]
mod tests;
