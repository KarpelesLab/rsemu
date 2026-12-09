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
#[cfg(feature = "machine-raspi0")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-raspi0")))]
pub use crate::dev::bcm2835::machines::RASPI0;
#[cfg(feature = "machine-seedsigner")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-seedsigner")))]
pub use crate::dev::bcm2835::machines::SEEDSIGNER;
#[cfg(feature = "machine-oled-spi")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-oled-spi")))]
pub use crate::dev::display::machines::OLED_SPI;
#[cfg(feature = "machine-spi-panel")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-spi-panel")))]
pub use crate::dev::display::machines::SPI_PANEL;
#[cfg(feature = "machine-tft-spi")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-tft-spi")))]
pub use crate::dev::display::machines::TFT_SPI;
#[cfg(feature = "machine-esp32")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-esp32")))]
pub use crate::dev::esp32::machines::ESP32;
#[cfg(feature = "machine-esp32s3")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-esp32s3")))]
pub use crate::dev::esp32::machines::ESP32S3;
#[cfg(feature = "machine-gameboy")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-gameboy")))]
pub use crate::dev::gb::machines::GAMEBOY;
#[cfg(feature = "machine-k210")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-k210")))]
pub use crate::dev::k210::machines::K210;
#[cfg(feature = "machine-k210")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-k210")))]
pub use crate::dev::k210::machines::K210_SOC;
#[cfg(feature = "machine-m5stickv")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-m5stickv")))]
pub use crate::dev::k210::machines::M5STICKV;
#[cfg(feature = "machine-maix-amigo")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-maix-amigo")))]
pub use crate::dev::k210::machines::MAIX_AMIGO;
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
#[cfg(feature = "machine-nrf52832")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-nrf52832")))]
pub use crate::dev::nrf52::machines::NRF52832;
#[cfg(feature = "machine-nrf52840")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-nrf52840")))]
pub use crate::dev::nrf52::machines::NRF52840;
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
#[cfg(feature = "machine-alphard-navi")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-alphard-navi")))]
pub use crate::dev::rcar::machines::ALPHARD_NAVI;
#[cfg(feature = "machine-rp2350a")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-rp2350a")))]
pub use crate::dev::rp2::machines::RP2350A;
#[cfg(feature = "machine-rp2350a-riscv")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-rp2350a-riscv")))]
pub use crate::dev::rp2::machines::RP2350A_RISCV;
#[cfg(feature = "machine-bitbox02")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-bitbox02")))]
pub use crate::dev::samd51::machines::BITBOX02;
#[cfg(feature = "machine-samd51j20a")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-samd51j20a")))]
pub use crate::dev::samd51::machines::SAMD51J20A;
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
#[cfg(feature = "machine-spi-flash")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-spi-flash")))]
pub use crate::dev::stm32::machines::SPI_FLASH;
#[cfg(feature = "machine-stm32c011")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32c011")))]
pub use crate::dev::stm32::machines::STM32C011;
#[cfg(feature = "machine-stm32f042")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32f042")))]
pub use crate::dev::stm32::machines::STM32F042;
#[cfg(feature = "machine-stm32f205")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32f205")))]
pub use crate::dev::stm32::machines::STM32F205;
#[cfg(feature = "machine-stm32f407")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32f407")))]
pub use crate::dev::stm32::machines::STM32F407;
#[cfg(feature = "machine-stm32f427")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32f427")))]
pub use crate::dev::stm32::machines::STM32F427;
#[cfg(feature = "machine-stm32f469")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32f469")))]
pub use crate::dev::stm32::machines::STM32F469;
#[cfg(feature = "machine-stm32h743")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32h743")))]
pub use crate::dev::stm32::machines::STM32H743;
#[cfg(feature = "machine-stm32h747")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32h747")))]
pub use crate::dev::stm32::machines::STM32H747;
#[cfg(feature = "machine-stm32h753")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32h753")))]
pub use crate::dev::stm32::machines::STM32H753;
#[cfg(feature = "machine-stm32h757")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32h757")))]
pub use crate::dev::stm32::machines::STM32H757;
#[cfg(feature = "machine-stm32l4s5")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32l4s5")))]
pub use crate::dev::stm32::machines::STM32L4S5;
#[cfg(feature = "machine-stm32l476")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32l476")))]
pub use crate::dev::stm32::machines::STM32L476;
#[cfg(feature = "machine-stm32l496")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32l496")))]
pub use crate::dev::stm32::machines::STM32L496;
#[cfg(feature = "machine-stm32u5g9-tz")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32u5g9-tz")))]
pub use crate::dev::stm32::machines::STM32U5G9_TZ;
#[cfg(feature = "machine-stm32u575")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32u575")))]
pub use crate::dev::stm32::machines::STM32U575;
#[cfg(feature = "machine-stm32u585")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32u585")))]
pub use crate::dev::stm32::machines::STM32U585;
#[cfg(feature = "machine-stm32u585-tz")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32u585-tz")))]
pub use crate::dev::stm32::machines::STM32U585_TZ;
#[cfg(feature = "machine-stm32wb35")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32wb35")))]
pub use crate::dev::stm32::machines::STM32WB35;
#[cfg(feature = "machine-stm32wb55")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-stm32wb55")))]
pub use crate::dev::stm32::machines::STM32WB55;
#[cfg(feature = "machine-hub-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-hub-mini")))]
pub use crate::dev::usb::machines::HUB_MINI;
#[cfg(feature = "machine-usb-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-usb-mini")))]
pub use crate::dev::usb::machines::USB_MINI;
#[cfg(feature = "machine-xhci-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-xhci-mini")))]
pub use crate::dev::usb::machines::XHCI_MINI;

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

/// Every machine this build can realize, in catalog order ([`ORDER`]).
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
    out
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
    catalog.order_machines(ORDER);
    Ok(catalog)
}

/// The order [`compose`] lists the boards in: `rsemu machines`, the browser's
/// picker and the C ABI's machine index.
///
/// The families register their boards family by family, which is not an
/// order anybody chose; this is the one the catalog had when it was a single
/// list, kept so that the listing and the indices into it do not move. A new
/// board appends its name here. One that does not is listed after these, in
/// composition order — still deterministic, only not chosen.
pub const ORDER: &[&str] = &[
    "apple1",
    "a64-mini",
    "arm64-virt",
    "arm64-virt-smp",
    "alphard-navi",
    "arm926",
    "raspi0",
    "seedsigner",
    "esp32",
    "esp32s3",
    "beneater-6502",
    "gameboy",
    "m68k-mini",
    "mac-plus",
    "mac-classic",
    "amiga-a500",
    "amiga-a600",
    "amiga-a1200",
    "amiga-a3000",
    "amiga-a4000",
    "amiga-a4000t",
    "amiga-a500plus",
    "amiga-cd32",
    "mips-mini",
    "ne2k-mini",
    "ahci-mini",
    "nvme-mini",
    "pc-at",
    "pc-at-smp",
    "pc-apic",
    "q35",
    "q35-linux",
    "q35-linux-smp",
    "q35-uefi",
    "pc64",
    "nes-ntsc",
    "nes-pal",
    "riscv-virt",
    "riscv-virt-smp",
    "sms-ntsc",
    "sms-pal",
    "oled-spi",
    "tft-spi",
    "spi-panel",
    "spi-flash",
    "stm32f407",
    "stm32f427",
    "stm32f469",
    "stm32u575",
    "stm32u585",
    "stm32u585-tz",
    "snes-ntsc",
    "snes-pal",
    "stm32wb55",
    "stm32wb35",
    "stm32l476",
    "stm32c011",
    "st31h320",
    "stm32f042",
    "stm32f205",
    "stm32l496",
    "stm32h743",
    "stm32h753",
    "stm32h747",
    "stm32h757",
    "stm32l4s5",
    "nrf52832",
    "nrf52840",
    "samd51j20a",
    "bitbox02",
    "rp2350a",
    "rp2350a-riscv",
    "k210-soc",
    "k210",
    "m5stickv",
    "maix-amigo",
    "usb-mini",
    "xhci-mini",
    "xhci-pci-mini",
    "hub-mini",
    "z80-mini",
    "stm32u5g9-tz",
];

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
