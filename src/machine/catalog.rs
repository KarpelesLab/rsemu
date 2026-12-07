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
    let mut table = Includes::new();
    for m in machines() {
        table.insert(m.name, m.source);
    }
    for (name, source) in templates() {
        table.insert(name, source);
    }
    table
}

/// The NTSC NES, when this build has a 6502 and a cartridge to put in it.
#[cfg(feature = "machine-nes")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-nes")))]
pub static NES_NTSC: CatalogEntry = CatalogEntry {
    name: "nes-ntsc",
    summary: "Nintendo Entertainment System / Famicom, NTSC (RP2C02 at 60 Hz)",
    media: &["cart"],
    source: include_str!("../../machines/nes-ntsc.machine"),
};

/// The NTSC Super Nintendo / Super Famicom: a 5A22, the S-PPU, the audio
/// unit and a cartridge. The `cart` slot takes the ROM image.
#[cfg(feature = "machine-snes")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-snes")))]
pub static SNES_NTSC: CatalogEntry = CatalogEntry {
    name: "snes-ntsc",
    summary: "Super Nintendo / Super Famicom, NTSC (65C816 5A22, S-PPU at 60 Hz, SPC700 + S-DSP)",
    media: &["cart"],
    source: include_str!("../../machines/snes-ntsc.machine"),
};

/// The PAL Super Nintendo: the same board on the PAL master crystal.
#[cfg(feature = "machine-snes")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-snes")))]
pub static SNES_PAL: CatalogEntry = CatalogEntry {
    name: "snes-pal",
    summary: "Super Nintendo, PAL (the same board on a 21.281 MHz master, S-PPU at 50 Hz)",
    media: &["cart"],
    source: include_str!("../../machines/snes-pal.machine"),
};

/// The PAL NES: the same board with a different crystal and different
/// dividers.
///
/// Its own file rather than a parameter of the NTSC one. The region changes the
/// oscillator, both clock dividers and the PPU's frame geometry at once, and
/// §4.2 makes the oscillator topology part of the machine's identity — a
/// snapshot records it, and two machines that differ in it are not the same
/// machine wearing a flag.
#[cfg(feature = "machine-nes")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-nes")))]
pub static NES_PAL: CatalogEntry = CatalogEntry {
    name: "nes-pal",
    summary: "Nintendo Entertainment System, PAL (RP2C07 at 50 Hz, 312 scanlines)",
    media: &["cart"],
    source: include_str!("../../machines/nes-pal.machine"),
};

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
    source: include_str!("../../machines/apple1.machine"),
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
    source: include_str!("../../machines/beneater-6502.machine"),
};

/// The RISC-V `virt` board, when this build has a hart and the board's chips.
///
/// The first machine rsemu boots real system software on. The `firmware` slot
/// takes whatever should be at `0x80000000`: a bare-metal image, or OpenSBI,
/// or OpenSBI with a kernel payload attached. The device tree the guest is
/// handed is generated from the realized machine rather than shipped
/// (`docs/platforms/riscv-virt.md`).
#[cfg(feature = "machine-riscv-virt")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-riscv-virt")))]
pub static RISCV_VIRT: CatalogEntry = CatalogEntry {
    name: "riscv-virt",
    summary: "RISC-V `virt`: RV64GC hart, CLINT, PLIC, 16550, virtio-MMIO, NOR flash, DTB",
    // Only `firmware` is needed to come up. The rest are listed because they
    // are what a particular guest wants — the NOR banks for a UEFI build, the
    // ramdisk for a kernel that has to find a root filesystem, the disk image
    // for one that reads a real one — and unbound means the empty version of
    // each: blank flash, no initrd, a disk of zeroes. `rsemu run` binds them
    // empty so nobody has to say so.
    media: &["firmware", "flash0", "flash1", "initrd", "disk"],
    source: include_str!("../../machines/riscv-virt.machine"),
};

/// The same board with a second hart.
///
/// A separate entry rather than a parameter on [`RISCV_VIRT`] because the
/// description language declares objects and cannot be told how many to make.
/// The differences are a second `cpu.riscv`, `harts = 2` on the CLINT and the
/// PLIC — both of which were per-hart from the first commit, because RISC-V
/// gives every hart its own registers rather than banking one address — and
/// four more wires. Secondaries come up through SBI HSM, not off a spin table
/// (`docs/platforms/riscv-virt.md`).
#[cfg(feature = "machine-riscv-virt")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-riscv-virt")))]
pub static RISCV_VIRT_SMP: CatalogEntry = CatalogEntry {
    name: "riscv-virt-smp",
    summary: "RISC-V `virt` with two RV64GC harts, brought up through SBI HSM",
    media: &["firmware", "flash0", "flash1", "initrd", "disk"],
    source: include_str!("../../machines/riscv-virt-smp.machine"),
};

/// The Game Boy, when this build has an SM83 and the console's chips.
///
/// Phase 4's genericity proof (`ROADMAP.md` §13): a machine that is not
/// NES-shaped, realized by the same core.
#[cfg(feature = "machine-gameboy")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-gameboy")))]
pub static GAMEBOY: CatalogEntry = CatalogEntry {
    name: "gameboy",
    summary: "Nintendo Game Boy (DMG, 1989): SM83 at 4.194304 MHz, 160x144 LCD",
    media: &["cart"],
    source: include_str!("../../machines/gameboy.machine"),
};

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
    source: include_str!("../../machines/sms-ntsc.machine"),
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
    source: include_str!("../../machines/sms-pal.machine"),
};

/// The `spi-panel` board, when this build has a hart, the SPI bus and the
/// display devices.
///
/// A synthetic board rather than a product: the smallest machine that exercises
/// a whole display path, and the place the SPI bus and the ST7272A are actually
/// run. The `firmware` slot takes whatever should be at `0x00000000`, where the
/// hart resets to.
#[cfg(feature = "machine-spi-panel")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-spi-panel")))]
pub static SPI_PANEL: CatalogEntry = CatalogEntry {
    name: "spi-panel",
    summary: "a minimal SoC-shaped board: RV32, SPI, a Sitronix ST7272A panel and a scanout engine",
    media: &["firmware"],
    source: include_str!("../../machines/spi-panel.machine"),
};

/// The `oled-spi` board, when this build has the SPI bus and an SSD1306.
///
/// A synthetic board rather than a product: the smallest machine around the
/// first display device in the tree that owns its own framebuffer. It has no
/// processor, for the reason `nvme-mini` has none — a test drives the
/// controller's registers through the address space directly, which is how a
/// driver reaches them anyway.
#[cfg(feature = "machine-oled-spi")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-oled-spi")))]
pub static OLED_SPI: CatalogEntry = CatalogEntry {
    name: "oled-spi",
    summary: "the smallest SSD1306 board: an SPI controller and a 128x64 OLED that owns its picture",
    media: &[],
    source: include_str!("../../machines/oled-spi.machine"),
};

/// The `tft-spi` board, when this build has the SPI bus and an ST77xx.
///
/// `oled-spi`'s colour twin, and the same shape: no processor, one controller,
/// one panel that owns its own frame memory.
#[cfg(feature = "machine-tft-spi")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-tft-spi")))]
pub static TFT_SPI: CatalogEntry = CatalogEntry {
    name: "tft-spi",
    summary: "the smallest ST7789 board: an SPI controller and a 240x240 TFT that owns its picture",
    media: &[],
    source: include_str!("../../machines/tft-spi.machine"),
};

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

/// A bare ARM926EJ-S SoC skeleton, when this build has an A-profile core.
///
/// A synthetic board rather than a product: a boot ROM at the reset vector,
/// DRAM, and one peripheral aperture, with every address a parameter because an
/// ARM9 SoC's memory map belongs to the SoC and not to the architecture. It is
/// the starting point a downstream part copies and edits — the immediate one
/// being a Conexant DigiColor CX92755-class SoC, whose peripherals sit at
/// `0xf0000000`. The `firmware` slot takes whatever should be at `0x00000000`,
/// where the core resets to.
#[cfg(feature = "machine-arm926")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-arm926")))]
pub static ARM926: CatalogEntry = CatalogEntry {
    name: "arm926",
    summary: "a bare ARM926EJ-S SoC skeleton: ARMv5TE core, boot ROM, DRAM, one peripheral window",
    media: &["firmware"],
    source: include_str!("../../machines/arm926.machine"),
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

/// The PC/AT, when this build has an x86 core and the board's chips.
///
/// Held out of the catalog until now for one reason: the x86 core was registered
/// but not bound, so a machine file could not hand it an address space or wire
/// an interrupt to it. It can, so the board is here.
///
/// **No firmware is shipped and none will be.** The `bios` slot takes an image
/// the user supplies; `vgabios` and `floppy` likewise. A PC with no BIOS is a
/// board that realizes and executes open bus, which is a useful thing to be
/// able to look at and not a machine that boots.
///
/// `hd0` and `hd1` are the two drive bays on the primary IDE channel, and an
/// unbound one is an empty bay rather than an error: a PC with no hard disk is
/// an ordinary PC.
#[cfg(feature = "machine-pc-at")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-pc-at")))]
pub static PC_AT: CatalogEntry = CatalogEntry {
    name: "pc-at",
    summary: "IBM PC/AT-class board: x86, 8259As, 8254, MC146818, 8042, 8237s, VGA, floppy, IDE",
    media: &["bios", "vgabios", "floppy", "hd0", "hd1", "cdrom"],
    source: include_str!("../../machines/pc-at.machine"),
};

/// The same board with **two processors**.
///
/// `pc-at` address for address, plus a second `cpu.x86`, a second `pc.lapic`,
/// and one changed mapping: `0xfee00000` decodes to `lapic0.window` rather than
/// `lapic0.regs`, so each processor reaches *its own* local APIC through the
/// single architectural address the MP configuration table and the ACPI MADT
/// have room for.
///
/// That mapping is why this entry exists at all. Until the window did, a
/// two-processor AT was a board an operating system could enumerate and start
/// and then quietly mis-program — an application processor reading its own APIC
/// ID at `0xfee00000` read the bootstrap processor's — so the tree shipped no
/// such board and `tests/kvm_pc_at_smp.rs` patched the text at run time
/// instead. `docs/platforms/pc-at.md` has the argument; `tests/pc_at_smp.rs`
/// has the proof, including the negative control that fails on a board mapping
/// `lapic0.regs`.
///
/// The second processor comes up parked in wait-for-SIPI, as the MP
/// initialization protocol says (SDM Vol 3A §8.4.3), and runs only once
/// firmware sends it the specification's INIT/Start-Up pair.
///
/// **No firmware is shipped**, exactly as `pc-at` ships none: the `bios` slot
/// defaults to rsemu's own image and `--bios` displaces it.
#[cfg(feature = "machine-pc-at-smp")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-pc-at-smp")))]
pub static PC_AT_SMP: CatalogEntry = CatalogEntry {
    name: "pc-at-smp",
    summary: "the PC/AT board with two processors, each reaching its own local APIC at 0xfee00000",
    media: &["bios", "vgabios", "floppy", "hd0", "hd1", "cdrom"],
    source: include_str!("../../machines/pc-at-smp.machine"),
};

/// The same lineage stripped to its interrupt path: **two** x86s with a local
/// APIC each, the two 8259As, an I/O APIC and an HPET, and almost nothing else.
///
/// It is the tree's multiprocessor board. The second processor is an
/// application processor and does not execute the reset vector — its local APIC
/// parks it in wait-for-SIPI at power-up, as the MP initialization protocol does
/// (SDM Vol 3A 8.4.3) — so firmware starts it with the specification's
/// `INIT`/Start-Up sequence or it never runs at all.
///
/// `pc-at` carries all of that too, so this is not "the board with an APIC" —
/// it is the board with *only* the parts an APIC question involves. No video,
/// no disks, no PCI, no DMA: a machine for `tests/pc_apic.rs` and
/// `tests/pc_apic_smp.rs` to reason about a redirection entry on, where a
/// failure names the interrupt controller rather than whatever else happened to
/// be on the bus. The one structural difference from `pc-at` is that the master
/// 8259A's `INT` reaches `LINT0` directly rather than through an IMCR, so this
/// board is in virtual-wire mode from the first instruction — which is the
/// state an APIC test wants and the state a DOS-era firmware cannot boot in.
///
/// **No firmware is shipped.** The `bios` slot takes the user's own image.
#[cfg(feature = "machine-pc-apic")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-pc-apic")))]
pub static PC_APIC: CatalogEntry = CatalogEntry {
    name: "pc-apic",
    summary: "an SMP PC/AT interrupt path: two x86s, two local APICs, 8259As, I/O APIC, HPET",
    media: &["bios"],
    source: include_str!("../../machines/pc-apic.machine"),
};

/// The q35 board, when this build has an x86 core and the chipset.
///
/// `ROADMAP.md` phase 6b's board: the same legacy device set `pc-at` has,
/// behind an ICH9 south bridge and an 82Q35 north bridge, with a
/// memory-mapped configuration window and a **generated** set of ACPI tables.
///
/// It is the board and not the phase gate. A modern distribution booting to a
/// desktop also needs long mode, SSE and SMP, and the x86 core has none of the
/// three yet; what this entry buys is a machine those can be brought up
/// *against*, and a chipset that a firmware written this century recognises.
///
/// **No firmware is shipped.** The `bios` slot defaults to rsemu's own image,
/// exactly as `pc-at`'s does, and `--bios` displaces it.
#[cfg(feature = "machine-q35")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-q35")))]
pub static Q35: CatalogEntry = CatalogEntry {
    name: "q35",
    summary: "q35-class board: x86, 82Q35 MCH with ECAM, ICH9 LPC, APICs, HPET, VGA, IDE, ACPI",
    media: &["bios", "vgabios", "hd0", "hd1", "cdrom"],
    source: include_str!("../../machines/q35.machine"),
};

/// The q35 chipset with a kernel in the socket instead of a firmware.
///
/// [`Q35`] is a board for *firmware* and [`PC64`] is a board for a *kernel*,
/// and they cannot be one board: `x86.linuxboot` maps its reset stub at the top
/// of the address space, which is exactly where the firmware socket is. This is
/// the third — the ICH9, the (G)MCH with its ECAM window, the APICs, the HPET
/// and the generated ACPI tables, entered by `crate::dev::linuxboot`, with an
/// **NVM Express controller** on the PCI bus for the kernel to find a disk on.
///
/// **No firmware is shipped and none can be**: a `bzImage` bound to the
/// `kernel` slot is what executes after the reset vector.
#[cfg(feature = "machine-q35-linux")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-q35-linux")))]
pub static Q35_LINUX: CatalogEntry = CatalogEntry {
    name: "q35-linux",
    summary: "a q35 with no firmware: ECAM, ICH9, APICs, HPET, ACPI, an NVMe disk, and a kernel",
    media: &["kernel", "initrd", "nvme0"],
    source: include_str!("../../machines/q35-linux.machine"),
};

/// [`Q35_LINUX`]'s board with **two processors**.
///
/// The same five changes `machines/pc-at-smp.machine` makes to `pc-at` — a
/// second `cpu.x86`, a second `pc.lapic` that names it, the I/O APIC moved out
/// of its id, and `0xfee00000` decoding to `lapic0.window` rather than
/// `lapic0.regs` — plus the one a q35 needs and an AT does not: `q35.acpi` is
/// told how many processors there are, because a processor is not a region and
/// the table survey cannot count them.
///
/// A stock Linux kernel prints `smp: Brought up 1 node, 2 CPUs` on it and
/// `nproc` in the initramfs says `2`, measured under `--accel kvm`
/// (`tests/kvm_q35_linux_smp.rs`). Interpreted it builds and boots; how long
/// two interpreted x86s take to finish bringing the second one up is a
/// question the machine file answers rather than this one.
///
/// **No firmware is shipped and none can be**, exactly as [`Q35_LINUX`] ships
/// none: a `bzImage` bound to the `kernel` slot is what executes after the
/// reset vector.
#[cfg(feature = "machine-q35-linux-smp")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-q35-linux-smp")))]
pub static Q35_LINUX_SMP: CatalogEntry = CatalogEntry {
    name: "q35-linux-smp",
    summary: "the q35-linux board with two processors, each reaching its own local APIC",
    media: &["kernel", "initrd", "nvme0"],
    source: include_str!("../../machines/q35-linux-smp.machine"),
};

/// The q35 chipset with **two banks of NOR flash** where the ROM socket was.
///
/// [`Q35`]'s board, with the `pc.rom` sockets replaced by a read-only firmware
/// bank and a writable variable store, both `flash.cfi`, both ending at the top
/// of the address space so that the last sixteen bytes of the code bank are the
/// reset vector. That is the layout a split UEFI build — an OVMF `_CODE.fd`
/// beside its `_VARS.fd` — is compiled for, and it is the same arrangement
/// [`RISCV_VIRT`] already boots EDK II from one architecture over.
///
/// An **NVM Express controller** at `00:04.0` is the third slot: what a UEFI
/// boot manager searches for a FAT file system and the default file name
/// `\EFI\BOOT\BOOTX64.EFI` (UEFI 2.10 §3.5.1.1). The firmware enumerates it and
/// binds a driver to it, reads the FAT volume on it and launches the
/// application — and a `bzImage` placed there is entered through its own EFI
/// stub, by the firmware rather than by a loader.
///
/// It did not always. A BAR programmed through ECAM is programmed by a *memory*
/// access, so `Bars::sync`'s order-exempt `try_topology` could never succeed and
/// the retry it scheduled for the next configuration cycle could never succeed
/// either — a UEFI firmware on a q35 never touches `0xcf8`. The window decoded
/// nothing while answering its configuration space perfectly. The retry now runs
/// off the access path entirely, from `PciBus::settle` driven by `q35.mch`'s
/// clock domain, so it happens where a topology guard is actually available;
/// `docs/platforms/q35-uefi.md` has the hunt and `src/bus/pci/bar.rs` the
/// resulting one-scheduler-round bound.
///
/// **No firmware is shipped and none can be.** `--flash0` and `--flash1` bind
/// the two banks and `--drive nvme0=disk.img` the disk;
/// `docs/platforms/q35-uefi.md` says where a run of one gets to.
#[cfg(feature = "machine-q35-uefi")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-q35-uefi")))]
pub static Q35_UEFI: CatalogEntry = CatalogEntry {
    name: "q35-uefi",
    summary: "a q35 that boots UEFI: ECAM, ICH9, APICs, HPET, NVMe, and two NOR flash banks",
    media: &["flash0", "flash1", "nvme0"],
    source: include_str!("../../machines/q35-uefi.machine"),
};

/// A PC with a long-mode processor and a kernel loaded straight into it.
///
/// No firmware, no boot loader, no disk: a `bzImage` bound to the `kernel`
/// slot is written into memory and entered at its own 32-bit entry point
/// (`crate::dev::linuxboot`), which is the shortest path from power-on to a
/// modern kernel's own console output and therefore the shortest path to
/// finding out what `ROADMAP.md` phase 6b's core still cannot do.
///
/// The console is a 16550 on the character seam, so `console=ttyS0` is where
/// everything the guest says comes out.
#[cfg(feature = "machine-pc64")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-pc64")))]
pub static PC64: CatalogEntry = CatalogEntry {
    name: "pc64",
    summary: "a long-mode PC with no firmware: 8259As, 8254, MC146818, 16550, and a Linux kernel",
    media: &["kernel", "initrd"],
    source: include_str!("../../machines/pc64.machine"),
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

/// An ST31H320 secure microcontroller on its own: IO0 on the uart link
/// `iso7816`, which a host opens. Only `st31-flash`, the user flash, is
/// required; the boot ROM (`st31-rom`) and the system area (`st31-sys`) have
/// stand-ins.
#[cfg(feature = "machine-st31h320")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-st31h320")))]
pub static ST31H320: CatalogEntry = CatalogEntry {
    name: "st31h320",
    summary: "ST31H320: SC000 secure MCU at 27.5 MHz, 320 KiB flash, 10 KiB RAM, ISO 7816 IO0, \
              AES, DES, NESCRYPT",
    media: &["st31-flash", "st31-rom", "st31-sys"],
    source: include_str!("../../machines/st31h320.machine"),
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

/// A minimal Z80 board, when this build has a Z80.
///
/// A synthetic board rather than a product: ROM at the reset vector, RAM above
/// it, and a second address space for the 64 KiB of ports `IN` and `OUT` reach.
/// It is where the Z80's separate I/O space is actually exercised through a
/// machine file. The `firmware` slot takes whatever should be at `0x0000`.
#[cfg(feature = "machine-z80-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-z80-mini")))]
pub static Z80_MINI: CatalogEntry = CatalogEntry {
    name: "z80-mini",
    summary: "a minimal Z80 board: ROM, RAM, and the separate 64 KiB port space IN and OUT reach",
    media: &["firmware"],
    source: include_str!("../../machines/z80-mini.machine"),
};

/// A minimal Z80 board with an NE2000 on its port bus, when this build has
/// both.
///
/// A synthetic board rather than a product: it exists so that `net.ne2000` has
/// somewhere a real driver can run, executing `IN` and `OUT` through the
/// machine's own port space and taking the card's interrupt on `/INT`. The
/// `firmware` slot takes whatever should be at `0x0000`.
#[cfg(feature = "machine-ne2k-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-ne2k-mini")))]
pub static NE2K_MINI: CatalogEntry = CatalogEntry {
    name: "ne2k-mini",
    summary: "a minimal Z80 board with an NE2000 Ethernet card on its port bus",
    media: &["firmware"],
    source: include_str!("../../machines/ne2k-mini.machine"),
};

/// A minimal PCI board with a Serial ATA host bus adapter on it, when this
/// build has one.
///
/// A synthetic board rather than a product: RAM, a host bridge for the
/// configuration ports, an 8259A for the completion interrupt, an AHCI adapter,
/// and one ATA drive in its port 0 bay. It exists so that `ahci.hba` has
/// somewhere a driver can reach it the way a driver does — through
/// configuration cycles, an `ABAR` it places itself, and a command list in the
/// board's own RAM. The `sata0` slot takes the drive's contents.
#[cfg(feature = "machine-ahci-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-ahci-mini")))]
pub static AHCI_MINI: CatalogEntry = CatalogEntry {
    name: "ahci-mini",
    summary: "a minimal PCI board with an AHCI adapter and one SATA drive: RAM, a host bridge, \
              an 8259A",
    media: &["sata0"],
    source: include_str!("../../machines/ahci-mini.machine"),
};

/// A minimal PCI board with an NVM Express controller on it, when this build
/// has one.
///
/// A synthetic board rather than a product: RAM, a host bridge for the
/// configuration ports, an 8259A for the completion interrupt, and the
/// controller. It exists so that `nvme.controller` has somewhere a driver can
/// reach it the way a driver does — through configuration cycles, a base
/// address register it places itself, and queues in the board's own RAM. The
/// `nvme0` slot takes the namespace's contents.
#[cfg(feature = "machine-nvme-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-nvme-mini")))]
pub static NVME_MINI: CatalogEntry = CatalogEntry {
    name: "nvme-mini",
    summary: "a minimal PCI board with an NVM Express controller: RAM, a host bridge, an 8259A",
    media: &["nvme0"],
    source: include_str!("../../machines/nvme-mini.machine"),
};

/// The smallest board a real USB storage driver can run on, when this build has
/// an EHCI and a USB disk.
///
/// A synthetic board rather than a product: a RISC-V hart, RAM, a PLIC, an EHCI
/// host controller and a `usb.storage` device in its one root port. It exists so
/// that `usb.storage` has somewhere a driver can reach it the way a driver does
/// — reset the port, enumerate over the default pipe, then push a Command Block
/// Wrapper out of a bulk endpoint and pull a sector and a Command Status Wrapper
/// back in, with the controller's completion interrupt travelling a real wire
/// into a real interrupt controller.
///
/// **It has a processor and `nvme-mini` does not**, and the difference is the
/// device: an NVMe command completes inside the doorbell write that submitted
/// it, while an EHCI's schedule runs on its own clock a microframe at a time, so
/// the claim worth making about one needs a program executing. The `firmware`
/// slot takes that program; the `usb0` slot takes the disk's contents.
#[cfg(feature = "machine-usb-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-usb-mini")))]
pub static USB_MINI: CatalogEntry = CatalogEntry {
    name: "usb-mini",
    summary: "a minimal board with an EHCI and a USB mass storage device: a RISC-V hart, RAM, \
              a PLIC",
    media: &["firmware", "usb0"],
    source: include_str!("../../machines/usb-mini.machine"),
};

/// The same board with an **xHCI** on it, when this build has one.
///
/// Deliberately `usb-mini` with the controller swapped: the same hart, the same
/// PLIC, the same `usb.storage` device and the same medium behind it, so that a
/// guest reading a sector over rings and contexts is checked against the same
/// `Medium::read_at` as a guest reading it over queue heads. What it adds is
/// everything only a modern controller makes a driver do — a Device Context
/// Base Address Array, a command ring, an event ring with a segment table, an
/// Enable Slot and an Address Device — and the three-write acknowledgement
/// xHCI 1.2 §4.17 fixes the order of. The `firmware` slot takes the program;
/// the `usb0` slot takes the disk's contents.
#[cfg(feature = "machine-xhci-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-xhci-mini")))]
pub static XHCI_MINI: CatalogEntry = CatalogEntry {
    name: "xhci-mini",
    summary: "a minimal board with an xHCI and a USB mass storage device: a RISC-V hart, RAM, \
              a PLIC",
    media: &["firmware", "usb0"],
    source: include_str!("../../machines/xhci-mini.machine"),
};

/// The smallest board with a **screen and a mouse at once**, when this build
/// has an xHCI PCI function and a HID mouse.
///
/// A synthetic board rather than a product: RAM, a PCI host bridge for the
/// configuration ports, an 8259A for the completion interrupt, a VGA, an
/// `usb.xhci-pci` and a `usb.mouse` in its root port. It exists because
/// [`host::input::mouse::capture`](crate::host::input::mouse::capture) could
/// turn a VNC PointerEvent into a HID boot report and had nowhere to send it:
/// every board with a display was a PC, no USB controller had a PCI attachment,
/// and joining them was therefore not a machine-file edit. Here a driver
/// enumerates the fabric, matches class code `0C0330h`, sizes the base address
/// register, places the register block where it likes, sets Memory Space and
/// Bus Master, and reaches the mouse — which is what `pc-at` or `q35` would do
/// with the same two objects added.
#[cfg(feature = "machine-xhci-pci-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-xhci-pci-mini")))]
pub static XHCI_PCI_MINI: CatalogEntry = CatalogEntry {
    name: "xhci-pci-mini",
    summary: "a minimal PCI board with an xHCI function, a VGA and a USB mouse: RAM, a host bridge, an 8259A",
    media: &[],
    source: include_str!("../../machines/xhci-pci-mini.machine"),
};

/// The same board again with a **hub** between the controller and the disk,
/// when this build has one.
///
/// `usb-mini` with one object inserted: the same hart, the same PLIC, the same
/// EHCI and the same `usb.storage` behind the same medium — but the disk is on
/// port 2 of a hub rather than on a root port, so the sector the guest reads
/// travels through a tier that a flat list of root ports could not have
/// expressed. The disk deliberately sits where the hub's one-based port numbers
/// and the fabric's zero-based indices disagree, so a conversion bug fails
/// rather than cancelling out. The `firmware` slot takes the program; the `usb0`
/// slot takes the disk's contents.
#[cfg(feature = "machine-hub-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-hub-mini")))]
pub static HUB_MINI: CatalogEntry = CatalogEntry {
    name: "hub-mini",
    summary: "a minimal board with an EHCI, a USB hub and a mass storage device behind it: a \
              RISC-V hart, RAM, a PLIC",
    media: &["firmware", "usb0"],
    source: include_str!("../../machines/hub-mini.machine"),
};

/// A minimal MC68000 board, when this build has a 68000.
///
/// A synthetic board rather than a product: a big-endian 24-bit space, ROM at
/// zero holding the exception vector table, and RAM above it. The `firmware`
/// slot takes whatever should be at `0x000000` — whose first two longwords are
/// the reset stack pointer and the reset program counter.
#[cfg(feature = "machine-m68k-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-m68k-mini")))]
pub static M68K_MINI: CatalogEntry = CatalogEntry {
    name: "m68k-mini",
    summary: "a minimal MC68000 board: 8 MHz, a big-endian 24-bit space, ROM at the vectors, RAM",
    media: &["firmware"],
    source: include_str!("../../machines/m68k-mini.machine"),
};

/// A Macintosh Plus, when this build has the board classes.
///
/// A 7.8336 MHz 68000 on a big-endian 24-bit space, main memory at zero behind
/// the ROM overlay and repeating through its window, the 128 KiB ROM socket at
/// `$40_0000`, a 6522 VIA at `$EF_E1FE`, a Z8530 in two windows at `$9F_FFF8`
/// and `$BF_FFF9`, and the video circuit reading a 512 x 342 one-bit screen out
/// of the top of main memory. The `macrom` slot takes the ROM image, which must
/// be exactly 128 KiB. `-p ram=4M` gives the fully expanded machine. With no
/// disk it reaches the ROM's insert-disk screen. The `floppy` slot takes a
/// 400K or 800K image and `hd0` a SCSI disk for the NCR 5380 at `$58_0000`;
/// no bytes in either is an empty drive and an empty cable.
/// `machines/mac-plus.machine` carries the wiring, and
/// `docs/platforms/mac-plus.md` the ledger.
#[cfg(feature = "machine-mac-plus")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-mac-plus")))]
pub static MAC_PLUS: CatalogEntry = CatalogEntry {
    name: "mac-plus",
    summary: "a Macintosh Plus: a 7.83 MHz 68000, the ROM overlay at zero, a 6522 at $EFE1FE, \
              and 512x342 one-bit video read out of main memory",
    media: &["macrom", "floppy", "hd0"],
    source: include_str!("../../machines/mac-plus.machine"),
};

/// A Macintosh Classic, when this build has the board classes.
///
/// The Plus's shape with the three differences that matter: a **512 KiB** ROM
/// socket, a **SWIM** in the disk controller's window rather than an IWM, and
/// **ADB** rather than the Plus's serial keyboard. The SWIM is what makes the
/// board able to read a **1.44 MB** high-density disk, so this is the compact
/// Macintosh that boots Mac OS off a system disk people actually have. The
/// `macrom` slot takes the 512 KiB ROM image and `floppy` takes a 1.44 MB,
/// 800K or 400K image. `machines/mac-classic.machine` carries the wiring and
/// `docs/platforms/mac-classic.md` the ledger.
#[cfg(feature = "machine-mac-classic")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-mac-classic")))]
pub static MAC_CLASSIC: CatalogEntry = CatalogEntry {
    name: "mac-classic",
    summary: "a Macintosh Classic: a 7.83 MHz 68000, a 512 KiB ROM, a SWIM that reads 1.44 MB \
              disks, ADB, and 512x342 one-bit video read out of main memory",
    media: &["macrom", "floppy"],
    source: include_str!("../../machines/mac-classic.machine"),
};

/// A Commodore Amiga 500, when this build has the board classes.
///
/// A 68000, chip RAM at zero behind the `OVL` overlay, both 8520 CIAs, Agnus,
/// Denise and Paula on the custom-chip register space at `$DFF000`, the
/// internal drive, the keyboard and the mouse. The `kickstart` slot takes the
/// ROM image in the socket at `$F8_0000`: 512 KiB by default, and
/// `-p kickstart-size=256K` for a Kickstart 1.x, which the socket repeats
/// through its window as the board does. `-p slow-ram=512K` fits an A501 in
/// the trapdoor. The `ext` slot fills a window at `$E0_0000` that a real A500
/// does not have, for AROS's second ROM half; bound to no bytes, which the
/// front ends do, the board is exactly the one without it. Kickstart 1.3, 2.04
/// and 3.1 reach their insert-disk screens and AROS its desktop.
/// `machines/amiga-a500.machine` carries the wiring, and
/// `docs/platforms/amiga.md` the ledger.
#[cfg(feature = "machine-amiga-a500")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a500")))]
pub static AMIGA_A500: CatalogEntry = CatalogEntry {
    name: "amiga-a500",
    summary: "an Amiga 500's memory map: a 7.09 MHz 68000, chip RAM under the OVL overlay, the \
              $DFF000 custom-chip space, a Kickstart socket",
    media: &["kickstart", "df0", "ext"],
    source: include_str!("../../machines/amiga-a500.machine"),
};

/// A Commodore Amiga 600, when this build has the board classes and Gayle.
///
/// The A500's 68000 and chipset with 1 MiB of chip RAM and Gayle in Gary's
/// place: an IDE drive on the `hd0` slot behind Gayle's chip selects, its
/// interrupt on `INT2`, the overlay Gayle keeps for itself, and no trapdoor
/// RAM, clock or extended-ROM window. The `kickstart` slot takes the ROM,
/// `hd0` a whole-disk image with a Rigid Disk Block, `df0` a floppy; both
/// drives may be empty. `machines/amiga-a600.machine` carries the wiring, and
/// `docs/platforms/amiga.md` the ledger.
#[cfg(feature = "machine-amiga-a600")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a600")))]
pub static AMIGA_A600: CatalogEntry = CatalogEntry {
    name: "amiga-a600",
    summary: "an Amiga 600: the A500's chipset with 1 MiB of chip RAM, Gayle, and an IDE hard \
              disk",
    media: &["kickstart", "hd0", "df0"],
    source: include_str!("../../machines/amiga-a600.machine"),
};

/// A Commodore Amiga 3000, when this build has the board classes and SCSI.
///
/// A 68030 at 25 MHz with a 68882, the Enhanced Chip Set, 2 MiB of chip RAM in
/// a 32-bit address space, the motherboard's battery-backed clock — and SCSI
/// where the A600 has IDE: a `wd.33c93` behind an `amiga.sdmac`, with a
/// `scsi.disk` on the `hd0` slot. The `kickstart` slot takes the ROM, `hd0` a
/// whole-disk image with a Rigid Disk Block, `df0` a floppy; both drives may be
/// empty. `machines/amiga-a3000.machine` carries the wiring, and
/// `docs/platforms/amiga.md` the ledger.
#[cfg(feature = "machine-amiga-a3000")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a3000")))]
pub static AMIGA_A3000: CatalogEntry = CatalogEntry {
    name: "amiga-a3000",
    summary: "an Amiga 3000: a 68030 and a 68882, ECS, 2 MiB of chip RAM and 4 MiB of fast, and \
              a WD33C93A SCSI hard disk",
    media: &["kickstart", "hd0", "df0"],
    source: include_str!("../../machines/amiga-a3000.machine"),
};

/// A Commodore Amiga 4000, when this build has the board classes and its IDE
/// port.
///
/// A 68040 with its on-chip FPU, the AA chip set — Alice and Lisa — 2 MiB of
/// chip RAM and motherboard fast RAM behind Ramsey in a 32-bit address space,
/// the battery-backed clock, and the A4000's own IDE port with an `ata.disk`
/// on the `hd0` slot. The `kickstart` slot takes the ROM, `hd0` a whole-disk
/// image with a Rigid Disk Block, `df0` a floppy; both drives may be empty.
/// `machines/amiga-a4000.machine` carries the wiring, and
/// `docs/platforms/amiga.md` the ledger.
#[cfg(feature = "machine-amiga-a4000")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a4000")))]
pub static AMIGA_A4000: CatalogEntry = CatalogEntry {
    name: "amiga-a4000",
    summary: "an Amiga 4000: a 68040, the AA chip set, 2 MiB of chip RAM with motherboard fast \
              RAM, and an IDE hard disk",
    media: &["kickstart", "hd0", "df0"],
    source: include_str!("../../machines/amiga-a4000.machine"),
};

/// A Commodore Amiga 4000T, when this build has the board classes, its IDE
/// port and an NCR 53C710.
///
/// The A4000's board in a tower, with a SCSI I/O processor on the motherboard
/// beside the IDE port: an `ncr.53c710` at `$00DD0040`, its register file
/// mirrored three times because the board decodes six address lines, with a
/// `scsi.disk` on the `scsi0` slot and an `ata.disk` on `hd0`. Both drives may
/// be empty. This is the board `amiga-os-310-a4000t.rom` is for — on an
/// `amiga-a4000` that ROM finds the IDE drive and then stops, looking for this
/// chip. `machines/amiga-a4000t.machine` carries the wiring, and
/// `docs/platforms/amiga.md` the ledger.
#[cfg(feature = "machine-amiga-a4000t")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a4000t")))]
pub static AMIGA_A4000T: CatalogEntry = CatalogEntry {
    name: "amiga-a4000t",
    summary: "an Amiga 4000T: the A4000's 68040 and AA chip set with an NCR 53C710 SCSI I/O \
              processor on the motherboard as well as the IDE port",
    media: &["kickstart", "scsi0", "hd0", "df0"],
    source: include_str!("../../machines/amiga-a4000t.machine"),
};

/// A Commodore Amiga 1200, when this build has the board classes and Gayle.
///
/// The AA chip set — Alice (`revision = "aga"` on `amiga.agnus`) and Lisa (the
/// same on `amiga.denise`) — around a 68EC020 at 14.19 MHz, with 2 MiB of chip
/// RAM and the A600's Gayle: an IDE drive on the `hd0` slot, the overlay Gayle
/// keeps for itself, no trapdoor RAM and no clock. Eight bitplanes, a
/// 256-entry 24-bit colour table and HAM8. The `kickstart` slot takes the ROM,
/// `hd0` a whole-disk image with a Rigid Disk Block, `df0` a floppy; both
/// drives may be empty. `machines/amiga-a1200.machine` carries the wiring, and
/// `docs/platforms/amiga.md` the ledger.
#[cfg(feature = "machine-amiga-a1200")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a1200")))]
pub static AMIGA_A1200: CatalogEntry = CatalogEntry {
    name: "amiga-a1200",
    summary: "an Amiga 1200: the AA chip set (Alice, Lisa) around a 68EC020, with 2 MiB of chip \
              RAM, Gayle, and an IDE hard disk",
    media: &["kickstart", "hd0", "df0"],
    source: include_str!("../../machines/amiga-a1200.machine"),
};

/// A Commodore Amiga CD32, when this build has the board classes and Akiko.
///
/// The A1200's AA chip set and 68EC020 with 2 MiB of chip RAM, no floppy, no
/// IDE port and no keyboard: a CD32 has none of the three. Akiko at
/// `$B80000` carries the chunky-to-planar corner turn, the CD-ROM
/// controller and the EEPROM's two wires; the drive takes a disc on the `cd0`
/// slot and the joypad sits on the second controller port. The ROM comes in
/// two halves — the `kickstart` slot for Kickstart 3.1 and `ext` for the part
/// holding `cd.device` and the boot animation — and with an empty tray the
/// machine runs that animation. `machines/amiga-cd32.machine` carries the
/// wiring, and `docs/platforms/amiga.md` the ledger.
#[cfg(feature = "machine-amiga-cd32")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-cd32")))]
pub static AMIGA_CD32: CatalogEntry = CatalogEntry {
    name: "amiga-cd32",
    summary: "an Amiga CD32: the AA chip set and a 68EC020 with 2 MiB of chip RAM, Akiko, a \
              CD-ROM drive and a joypad",
    media: &["kickstart", "ext", "cd0"],
    source: include_str!("../../machines/amiga-cd32.machine"),
};

/// A Commodore Amiga 500+, when this build has the board classes.
///
/// The A500 with the Enhanced Chip Set — an 8375 Agnus and an 8373 Denise —
/// and 1 MiB of chip RAM on the board; `-p chip-ram=2M` is the trapdoor card
/// that makes it 2 MiB. The `kickstart` slot takes a 512 KiB ROM: 2.04 is the
/// 500+'s own. No `ext` window: a real 500+ has none.
/// `machines/amiga-a500plus.machine` carries the wiring, and the *ECS* section
/// of `docs/platforms/amiga.md` the ledger.
#[cfg(feature = "machine-amiga-a500plus")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-amiga-a500plus")))]
pub static AMIGA_A500PLUS: CatalogEntry = CatalogEntry {
    name: "amiga-a500plus",
    summary: "an Amiga 500+: the A500 with the Enhanced Chip Set (8375 Agnus, 8373 Denise) and \
              1 MiB of chip RAM",
    media: &["kickstart", "df0"],
    source: include_str!("../../machines/amiga-a500plus.machine"),
};

/// A minimal R3000A board, when this build has a MIPS core.
///
/// A synthetic board rather than a product: a 32-bit **physical** space, a
/// boot ROM at `0x1FC0_0000` where the `kseg1` reset vector points, and RAM at
/// physical zero — which the processor's own segment map makes visible at
/// `0x0000_0000`, `0x8000_0000` and `0xA000_0000` alike. The `firmware` slot
/// takes whatever should answer at `0xBFC0_0000`.
#[cfg(feature = "machine-mips-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-mips-mini")))]
pub static MIPS_MINI: CatalogEntry = CatalogEntry {
    name: "mips-mini",
    summary: "a minimal MIPS R3000A board: 25 MHz, a physical 32-bit space, a kseg1 boot ROM, RAM",
    media: &["firmware"],
    source: include_str!("../../machines/mips-mini.machine"),
};

/// A minimal AArch64 board, when this build has an A64 core.
///
/// A synthetic board rather than a product: a flat 64-bit **physical** space,
/// a boot ROM where `RVBAR_EL1` points, DRAM at `0x4000_0000` and one
/// peripheral aperture. AArch64 fixes no reset vector — it is
/// IMPLEMENTATION DEFINED — so `reset` is a parameter of the board rather than
/// a constant, and so is the part: `part = "cortex-a53"` has `FEAT_CRC32` and
/// floating point and no `FEAT_LSE`, `part = "neoverse-n1"` has all three, and
/// `part = "armv8.0"` has none of them.
#[cfg(feature = "machine-a64-mini")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-a64-mini")))]
pub static A64_MINI: CatalogEntry = CatalogEntry {
    name: "a64-mini",
    summary: "a minimal AArch64 board: 1 GHz, a flat 64-bit physical space, a boot ROM, DRAM",
    media: &["firmware"],
    source: include_str!("../../machines/a64-mini.machine"),
};

/// The AArch64 `virt` board, when this build has a core and the board's chips.
///
/// The board an `arm64` Linux kernel is pointed at. The `kernel` slot takes a
/// flat `Image` — not a `vmlinuz` and not a bzImage — and the `initrd` slot a
/// cpio archive; the device tree the guest is handed in `x0` is generated from
/// the realized machine rather than shipped (`docs/platforms/arm64-virt.md`).
#[cfg(feature = "machine-arm64-virt")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-arm64-virt")))]
pub static ARM64_VIRT: CatalogEntry = CatalogEntry {
    name: "arm64-virt",
    summary: "AArch64 `virt`: a Cortex-A53-class core, GICv2, PL011, PSCI, DTB",
    // Only `kernel` is needed to come up. `initrd` is a ramdisk for a kernel
    // that has to find a root filesystem in memory, and `disk` is the virtio
    // block device's platter for one that finds it on a disk instead; unbound
    // means no ramdisk and a blank disk of the machine file's `storage` size.
    media: &["kernel", "initrd", "disk"],
    source: include_str!("../../machines/arm64-virt.machine"),
};

/// The same board with a second processor.
///
/// A separate entry rather than a parameter on [`ARM64_VIRT`] because the
/// description language declares objects and cannot be told how many to make.
/// The differences are a second `cpu.arm.a64`, a GIC that knows which
/// processor each CPU interface belongs to, a generic timer wired per core,
/// and a boot ROM whose reset vector parks everything but the boot processor
/// on a spin table (`docs/platforms/arm64-virt.md`).
#[cfg(feature = "machine-arm64-virt")]
#[cfg_attr(docsrs, doc(cfg(feature = "machine-arm64-virt")))]
pub static ARM64_VIRT_SMP: CatalogEntry = CatalogEntry {
    name: "arm64-virt-smp",
    summary: "AArch64 `virt` with two Cortex-A53-class cores, brought up off a spin table",
    media: &["kernel", "initrd", "disk"],
    source: include_str!("../../machines/arm64-virt-smp.machine"),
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
    let mut out: Vec<(&'static str, &'static str)> = Vec::new();
    #[cfg(feature = "machine-st31h320")]
    out.push((
        "st31h320-chip",
        include_str!("../../machines/st31h320-chip.machine"),
    ));
    #[cfg(feature = "machine-stm32f042")]
    out.push((
        "stm32f042-chip",
        include_str!("../../machines/stm32f042-chip.machine"),
    ));
    #[cfg(feature = "machine-stm32c011")]
    out.push((
        "stm32c011-chip",
        include_str!("../../machines/stm32c011-chip.machine"),
    ));
    out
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
    let mut out: Vec<&'static CatalogEntry> = Vec::new();
    #[cfg(feature = "machine-apple1")]
    out.push(&APPLE1);
    #[cfg(feature = "machine-a64-mini")]
    out.push(&A64_MINI);
    #[cfg(feature = "machine-arm64-virt")]
    out.push(&ARM64_VIRT);
    #[cfg(feature = "machine-arm64-virt")]
    out.push(&ARM64_VIRT_SMP);
    #[cfg(feature = "machine-alphard-navi")]
    out.push(&ALPHARD_NAVI);
    #[cfg(feature = "machine-arm926")]
    out.push(&ARM926);
    #[cfg(feature = "machine-raspi0")]
    out.push(&RASPI0);
    #[cfg(feature = "machine-seedsigner")]
    out.push(&SEEDSIGNER);
    #[cfg(feature = "machine-esp32")]
    out.push(&ESP32);
    #[cfg(feature = "machine-esp32s3")]
    out.push(&ESP32S3);
    #[cfg(feature = "machine-beneater")]
    out.push(&BENEATER_6502);
    #[cfg(feature = "machine-gameboy")]
    out.push(&GAMEBOY);
    #[cfg(feature = "machine-m68k-mini")]
    out.push(&M68K_MINI);
    #[cfg(feature = "machine-mac-plus")]
    out.push(&MAC_PLUS);
    #[cfg(feature = "machine-mac-classic")]
    out.push(&MAC_CLASSIC);
    #[cfg(feature = "machine-amiga-a500")]
    out.push(&AMIGA_A500);
    #[cfg(feature = "machine-amiga-a600")]
    out.push(&AMIGA_A600);
    #[cfg(feature = "machine-amiga-a1200")]
    out.push(&AMIGA_A1200);
    #[cfg(feature = "machine-amiga-a3000")]
    out.push(&AMIGA_A3000);
    #[cfg(feature = "machine-amiga-a4000")]
    out.push(&AMIGA_A4000);
    #[cfg(feature = "machine-amiga-a4000t")]
    out.push(&AMIGA_A4000T);
    #[cfg(feature = "machine-amiga-a500plus")]
    out.push(&AMIGA_A500PLUS);
    #[cfg(feature = "machine-amiga-cd32")]
    out.push(&AMIGA_CD32);
    #[cfg(feature = "machine-mips-mini")]
    out.push(&MIPS_MINI);
    #[cfg(feature = "machine-ne2k-mini")]
    out.push(&NE2K_MINI);
    #[cfg(feature = "machine-ahci-mini")]
    out.push(&AHCI_MINI);
    #[cfg(feature = "machine-nvme-mini")]
    out.push(&NVME_MINI);
    #[cfg(feature = "machine-pc-at")]
    out.push(&PC_AT);
    #[cfg(feature = "machine-pc-at-smp")]
    out.push(&PC_AT_SMP);
    #[cfg(feature = "machine-pc-apic")]
    out.push(&PC_APIC);
    #[cfg(feature = "machine-q35")]
    out.push(&Q35);
    #[cfg(feature = "machine-q35-linux")]
    out.push(&Q35_LINUX);
    #[cfg(feature = "machine-q35-linux-smp")]
    out.push(&Q35_LINUX_SMP);
    #[cfg(feature = "machine-q35-uefi")]
    out.push(&Q35_UEFI);
    #[cfg(feature = "machine-pc64")]
    out.push(&PC64);
    #[cfg(feature = "machine-nes")]
    out.push(&NES_NTSC);
    #[cfg(feature = "machine-nes")]
    out.push(&NES_PAL);
    #[cfg(feature = "machine-riscv-virt")]
    out.push(&RISCV_VIRT);
    #[cfg(feature = "machine-riscv-virt")]
    out.push(&RISCV_VIRT_SMP);
    #[cfg(feature = "machine-sms")]
    out.push(&SMS_NTSC);
    #[cfg(feature = "machine-sms")]
    out.push(&SMS_PAL);
    #[cfg(feature = "machine-oled-spi")]
    out.push(&OLED_SPI);
    #[cfg(feature = "machine-tft-spi")]
    out.push(&TFT_SPI);
    #[cfg(feature = "machine-spi-panel")]
    out.push(&SPI_PANEL);
    #[cfg(feature = "machine-spi-flash")]
    out.push(&SPI_FLASH);
    #[cfg(feature = "machine-stm32f407")]
    out.push(&STM32F407);
    #[cfg(feature = "machine-stm32f427")]
    out.push(&STM32F427);
    #[cfg(feature = "machine-stm32f469")]
    out.push(&STM32F469);
    #[cfg(feature = "machine-stm32u575")]
    out.push(&STM32U575);
    #[cfg(feature = "machine-stm32u585")]
    out.push(&STM32U585);
    #[cfg(feature = "machine-stm32u585-tz")]
    out.push(&STM32U585_TZ);
    #[cfg(feature = "machine-snes")]
    out.push(&SNES_NTSC);
    #[cfg(feature = "machine-snes")]
    out.push(&SNES_PAL);
    #[cfg(feature = "machine-stm32wb55")]
    out.push(&STM32WB55);
    #[cfg(feature = "machine-stm32wb35")]
    out.push(&STM32WB35);
    #[cfg(feature = "machine-stm32l476")]
    out.push(&STM32L476);
    #[cfg(feature = "machine-stm32c011")]
    out.push(&STM32C011);
    #[cfg(feature = "machine-st31h320")]
    out.push(&ST31H320);
    #[cfg(feature = "machine-stm32f042")]
    out.push(&STM32F042);
    #[cfg(feature = "machine-stm32f205")]
    out.push(&STM32F205);
    #[cfg(feature = "machine-stm32l496")]
    out.push(&STM32L496);
    #[cfg(feature = "machine-stm32h743")]
    out.push(&STM32H743);
    #[cfg(feature = "machine-stm32h753")]
    out.push(&STM32H753);
    #[cfg(feature = "machine-stm32h747")]
    out.push(&STM32H747);
    #[cfg(feature = "machine-stm32h757")]
    out.push(&STM32H757);
    #[cfg(feature = "machine-stm32l4s5")]
    out.push(&STM32L4S5);
    #[cfg(feature = "machine-nrf52832")]
    out.push(&NRF52832);
    #[cfg(feature = "machine-nrf52840")]
    out.push(&NRF52840);
    #[cfg(feature = "machine-samd51j20a")]
    out.push(&SAMD51J20A);
    #[cfg(feature = "machine-bitbox02")]
    out.push(&BITBOX02);
    #[cfg(feature = "machine-rp2350a")]
    out.push(&RP2350A);
    #[cfg(feature = "machine-rp2350a-riscv")]
    out.push(&RP2350A_RISCV);
    #[cfg(feature = "machine-k210")]
    out.push(&K210_SOC);
    #[cfg(feature = "machine-k210")]
    out.push(&K210);
    #[cfg(feature = "machine-m5stickv")]
    out.push(&M5STICKV);
    #[cfg(feature = "machine-maix-amigo")]
    out.push(&MAIX_AMIGO);
    #[cfg(feature = "machine-usb-mini")]
    out.push(&USB_MINI);
    #[cfg(feature = "machine-xhci-mini")]
    out.push(&XHCI_MINI);
    #[cfg(feature = "machine-xhci-pci-mini")]
    out.push(&XHCI_PCI_MINI);
    #[cfg(feature = "machine-hub-mini")]
    out.push(&HUB_MINI);
    #[cfg(feature = "machine-z80-mini")]
    out.push(&Z80_MINI);
    out
}

/// One shipped machine by name, with or without its `.machine` suffix.
#[must_use]
pub fn machine(name: &str) -> Option<&'static CatalogEntry> {
    let stem = name.strip_suffix(".machine").unwrap_or(name);
    machines().into_iter().find(|m| m.name == stem)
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
    let stem = machine.strip_suffix(".machine").unwrap_or(machine);
    match stem {
        #[cfg(feature = "machine-apple1")]
        "apple1" => &APPLE1_IMAGES,
        #[cfg(feature = "machine-beneater")]
        "beneater-6502" => &BENEATER_IMAGES,
        #[cfg(feature = "machine-spi-panel")]
        "spi-panel" => &SPI_PANEL_IMAGES,
        _ => &[],
    }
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
    let file = machine.rsplit('/').next().unwrap_or(machine);
    let stem = file.strip_suffix(".machine").unwrap_or(file);
    match stem {
        // `pc-at-smp` is `pc-at` with a second processor, which is the board
        // this firmware's generated MP and ACPI tables exist to describe
        // (`tests/pc_at_smp.rs` boots it on exactly this image).
        #[cfg(all(feature = "fw-pcbios", feature = "machine-pc-at"))]
        "pc-at" | "pc-at-smp" => true,
        _ => false,
    }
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
    if !has_generated_bios(machine) {
        return None;
    }
    #[cfg(feature = "fw-pcbios")]
    {
        Some(pcbios_image(file, text))
    }
    #[cfg(not(feature = "fw-pcbios"))]
    {
        let _ = (file, text);
        None
    }
}

/// rsemu's own BIOS, assembled for the description `file`/`text`, or the
/// shipped board's when the firmware cannot read that description.
#[cfg(feature = "fw-pcbios")]
fn pcbios_image(file: &str, text: &str) -> Vec<u8> {
    crate::fw::pcbios::image_for_machine(file, text).unwrap_or_else(|_| crate::fw::pcbios::image())
}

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

/// The `spi-panel` board's own demonstration program.
#[cfg(feature = "machine-spi-panel")]
static SPI_PANEL_IMAGES: [BuiltinImage; 1] = [BuiltinImage {
    name: "panel-demo",
    summary: "the board's own RV32 program: configure the panel, paint a gradient, scan it out",
    slot: "firmware",
    bytes: crate::dev::lcd::demo::PANEL_DEMO,
}];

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
    out.push(("rsemu-unmoved", unmoved));
    out
}

/// The registrations no family has taken over yet (`docs/split/design.md`
/// §5, A4): emptied one family at a time, then deleted.
#[allow(unused_variables)]
fn unmoved(c: &mut Catalog) -> Result<()> {
    c.family("rsemu-unmoved", |c| {
        let reg = c.registry_mut();

        #[cfg(feature = "dev-gb")]
        crate::dev::gb::register(reg)?;
        #[cfg(feature = "dev-snes")]
        crate::dev::snes::register(reg)?;
        #[cfg(feature = "dev-sms")]
        crate::dev::sms::register(reg)?;
        #[cfg(feature = "dev-nes")]
        crate::dev::cart::nrom::register(reg)?;
        #[cfg(feature = "dev-nes")]
        crate::dev::nes::register(reg)?;
        #[cfg(feature = "dev-nes")]
        crate::dev::ppu::register(reg)?;
        #[cfg(feature = "dev-nes")]
        crate::dev::apu::register(reg)?;
        #[cfg(any(feature = "dev-at24c", feature = "dev-atecc"))]
        crate::dev::atmel::register(reg)?;
        #[cfg(feature = "dev-st25dv")]
        crate::dev::st25dv::register(reg)?;
        #[cfg(feature = "dev-st25r3916")]
        crate::dev::st25r3916::register(reg)?;
        #[cfg(feature = "dev-optiga")]
        crate::dev::infineon::register(reg)?;
        #[cfg(feature = "dev-tropic01")]
        crate::dev::tropic::register(reg)?;
        #[cfg(feature = "dev-ds28c36")]
        crate::dev::ds28c36::register(reg)?;
        #[cfg(feature = "dev-st31")]
        crate::dev::st31::register(reg)?;
        #[cfg(feature = "dev-apple1")]
        crate::dev::apple1::register(reg)?;
        #[cfg(feature = "dev-amiga")]
        crate::dev::amiga::register(reg)?;
        #[cfg(feature = "dev-mac")]
        crate::dev::mac::register(reg)?;
        #[cfg(feature = "dev-arm")]
        crate::dev::arm::register(reg)?;
        #[cfg(feature = "dev-riscv")]
        crate::dev::riscv::register(reg)?;
        #[cfg(feature = "dev-virtio")]
        crate::dev::virtio::register(reg)?;
        #[cfg(feature = "dev-uart-ns16550")]
        crate::dev::uart::ns16550::register(reg)?;
        #[cfg(feature = "dev-rcar")]
        crate::dev::rcar::register(reg)?;
        #[cfg(feature = "dev-bcm2835")]
        crate::dev::bcm2835::register(reg)?;
        #[cfg(feature = "dev-esp32")]
        crate::dev::esp32::register(reg)?;
        #[cfg(feature = "dev-watchdog-pin")]
        crate::dev::watchdog::register(reg)?;
        #[cfg(feature = "dev-apb-bridge")]
        crate::dev::apb_bridge::register(reg)?;
        #[cfg(feature = "dev-i2c-regfile")]
        crate::dev::i2c_regfile::register(reg)?;
        #[cfg(feature = "dev-i2c-bridge")]
        crate::dev::i2c_bridge::register(reg)?;
        #[cfg(feature = "dev-ak77xx")]
        crate::dev::ak77xx::register(reg)?;
        #[cfg(feature = "dev-bu21023")]
        crate::dev::bu21023::register(reg)?;
        #[cfg(feature = "dev-ft6x06")]
        crate::dev::ft6x06::register(reg)?;
        #[cfg(feature = "dev-gt911")]
        crate::dev::gt911::register(reg)?;
        #[cfg(feature = "dev-cst3xx")]
        crate::dev::cst3xx::register(reg)?;
        #[cfg(feature = "dev-thd89")]
        crate::dev::thd89::register(reg)?;
        #[cfg(feature = "dev-dsi-panel")]
        crate::dev::dsipanel::register(reg)?;
        #[cfg(feature = "dev-camera")]
        crate::dev::camera::sensor::register(reg)?;
        #[cfg(feature = "dev-rx8581")]
        crate::dev::rx8581::register(reg)?;
        #[cfg(feature = "dev-stc3115")]
        crate::dev::stc3115::register(reg)?;
        #[cfg(feature = "dev-st21nfc")]
        crate::dev::st21nfc::register(reg)?;
        #[cfg(feature = "dev-pca9420")]
        crate::dev::pca9420::register(reg)?;
        #[cfg(feature = "dev-sgm7220")]
        crate::dev::sgm7220::register(reg)?;
        #[cfg(feature = "dev-bq2560x")]
        crate::dev::bq2560x::register(reg)?;
        #[cfg(feature = "dev-gm65")]
        crate::dev::gm65::register(reg)?;
        #[cfg(feature = "dev-sharp-memlcd")]
        crate::dev::sharp_memlcd::register(reg)?;
        #[cfg(feature = "dev-axp192")]
        crate::dev::axp192::register(reg)?;
        #[cfg(feature = "dev-adp5587")]
        crate::dev::adp5587::register(reg)?;
        #[cfg(feature = "dev-linux-printk")]
        crate::dev::linux_printk::register(reg)?;
        #[cfg(feature = "dev-sgx")]
        crate::dev::sgx::register(reg)?;
        #[cfg(feature = "dev-navi")]
        crate::dev::navi::register(reg)?;
        #[cfg(any(feature = "dev-flash-cfi", feature = "dev-flash-spinor"))]
        crate::dev::flash::register(reg)?;
        #[cfg(feature = "dev-psram-qspi")]
        crate::dev::psram::register(reg)?;
        #[cfg(feature = "dev-sd-card")]
        crate::dev::sd::register(reg)?;
        #[cfg(feature = "dev-keypad-matrix")]
        crate::dev::keypad::register(reg)?;
        #[cfg(feature = "dev-ata-disk")]
        crate::dev::ata::register(reg)?;
        #[cfg(feature = "dev-scsi")]
        crate::dev::scsi::register(reg)?;
        #[cfg(feature = "dev-wd33c93")]
        crate::dev::wd33c93::register(reg)?;
        #[cfg(feature = "dev-ncr53c710")]
        crate::dev::ncr53c710::register(reg)?;
        #[cfg(feature = "dev-ncr5380")]
        crate::dev::ncr5380::register(reg)?;
        #[cfg(feature = "dev-wdc")]
        crate::dev::wdc::register(reg)?;
        #[cfg(feature = "dev-mos8520")]
        crate::dev::mos::register(reg)?;
        #[cfg(feature = "dev-ne2000")]
        crate::dev::net::ne2000::register(reg)?;
        #[cfg(feature = "dev-ahci")]
        crate::dev::ahci::register(reg)?;
        #[cfg(feature = "dev-nvme")]
        crate::dev::nvme::register(reg)?;
        #[cfg(feature = "dev-pc")]
        crate::dev::pc::register(reg)?;
        #[cfg(feature = "dev-q35")]
        crate::dev::q35::register(reg)?;
        #[cfg(feature = "dev-linuxboot")]
        crate::dev::linuxboot::register(reg)?;
        #[cfg(feature = "dev-dfuse")]
        crate::dev::dfuse::register(reg)?;
        #[cfg(feature = "bus-spi")]
        crate::bus::spi::controller::register(reg)?;
        #[cfg(any(feature = "dev-st7272a", feature = "dev-st77xx"))]
        crate::dev::sitronix::register(reg)?;
        #[cfg(feature = "dev-ili9488")]
        crate::dev::ilitek::register(reg)?;
        #[cfg(any(
            feature = "dev-ssd1306",
            feature = "dev-ssd1322",
            feature = "dev-ssd16xx"
        ))]
        crate::dev::solomon::register(reg)?;
        #[cfg(feature = "dev-uc81xx")]
        crate::dev::ultrachip::register(reg)?;
        #[cfg(any(
            feature = "dev-stm32",
            feature = "dev-stm32-dma",
            feature = "dev-stm32-dma2d",
            feature = "dev-stm32-ltdc",
            feature = "dev-stm32-dmamux",
            feature = "dev-stm32-sdmmc",
            feature = "dev-stm32-sdio",
            feature = "dev-stm32-spi",
            feature = "dev-stm32-octospi",
            feature = "dev-stm32-i2c",
            feature = "dev-stm32-tim",
            feature = "dev-stm32-i2c-v2",
            feature = "dev-stm32-exti",
            feature = "dev-stm32-firewall",
            feature = "dev-stm32-gtzc",
            feature = "dev-stm32-gpdma",
            feature = "dev-stm32-wdg",
            feature = "dev-stm32-dbgmcu",
            feature = "dev-stm32-crc",
            feature = "dev-stm32-fmc",
            feature = "dev-stm32-hash",
            feature = "dev-stm32-flash",
            feature = "dev-stm32-rcc",
            feature = "dev-stm32-pwr",
            feature = "dev-stm32-icache",
            feature = "dev-stm32-rtc",
            feature = "dev-stm32-rng",
            feature = "dev-stm32-ipcc",
            feature = "dev-stm32-hsem",
            feature = "dev-stm32-crs",
            feature = "dev-stm32-adc",
            feature = "dev-stm32-tsc",
            feature = "dev-stm32-wb-cpu2",
            feature = "machine-spi-flash"
        ))]
        crate::dev::stm32::register(reg)?;
        #[cfg(feature = "dev-rp2350")]
        crate::dev::rp2::register(reg)?;
        #[cfg(feature = "dev-k210")]
        crate::dev::k210::register(reg)?;
        #[cfg(feature = "dev-nrf52")]
        crate::dev::nrf52::register(reg)?;
        #[cfg(feature = "dev-samd51")]
        crate::dev::samd51::register(reg)?;
        #[cfg(feature = "dev-lcdc")]
        crate::dev::lcd::register(reg)?;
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
        crate::dev::usb::register(reg)?;
        let b = c.bindings_mut();
        #[cfg(feature = "dev-gb")]
        crate::dev::gb::bind(b)?;
        #[cfg(feature = "dev-snes")]
        crate::dev::snes::bind(b)?;
        #[cfg(feature = "dev-sms")]
        crate::dev::sms::bind(b)?;
        #[cfg(feature = "dev-nes")]
        crate::dev::cart::nrom::bind(b)?;
        #[cfg(feature = "dev-nes")]
        crate::dev::nes::bind(b)?;
        #[cfg(feature = "dev-nes")]
        crate::dev::ppu::bind(b)?;
        #[cfg(feature = "dev-nes")]
        crate::dev::apu::bind(b)?;
        #[cfg(any(feature = "dev-at24c", feature = "dev-atecc"))]
        crate::dev::atmel::bind(b)?;
        #[cfg(feature = "dev-st25dv")]
        crate::dev::st25dv::bind(b)?;
        #[cfg(feature = "dev-st25r3916")]
        crate::dev::st25r3916::bind(b)?;
        #[cfg(feature = "dev-optiga")]
        crate::dev::infineon::bind(b)?;
        #[cfg(feature = "dev-tropic01")]
        crate::dev::tropic::bind(b)?;
        #[cfg(feature = "dev-ds28c36")]
        crate::dev::ds28c36::bind(b)?;
        #[cfg(feature = "dev-st31")]
        crate::dev::st31::bind(b)?;
        #[cfg(feature = "dev-apple1")]
        crate::dev::apple1::bind(b)?;
        #[cfg(feature = "dev-amiga")]
        crate::dev::amiga::bind(b)?;
        #[cfg(feature = "dev-mac")]
        crate::dev::mac::bind(b)?;
        #[cfg(feature = "dev-arm")]
        crate::dev::arm::bind(b)?;
        #[cfg(feature = "dev-riscv")]
        crate::dev::riscv::bind(b)?;
        #[cfg(feature = "dev-virtio")]
        crate::dev::virtio::bind(b)?;
        #[cfg(feature = "dev-uart-ns16550")]
        crate::dev::uart::ns16550::bind(b)?;
        #[cfg(feature = "dev-rcar")]
        crate::dev::rcar::bind(b)?;
        #[cfg(feature = "dev-bcm2835")]
        crate::dev::bcm2835::bind(b)?;
        #[cfg(feature = "dev-esp32")]
        crate::dev::esp32::bind(b)?;
        #[cfg(feature = "dev-watchdog-pin")]
        crate::dev::watchdog::bind(b)?;
        #[cfg(feature = "dev-apb-bridge")]
        crate::dev::apb_bridge::bind(b)?;
        #[cfg(feature = "dev-i2c-regfile")]
        crate::dev::i2c_regfile::bind(b)?;
        #[cfg(feature = "dev-i2c-bridge")]
        crate::dev::i2c_bridge::bind(b)?;
        #[cfg(feature = "dev-ak77xx")]
        crate::dev::ak77xx::bind(b)?;
        #[cfg(feature = "dev-bu21023")]
        crate::dev::bu21023::bind(b)?;
        #[cfg(feature = "dev-ft6x06")]
        crate::dev::ft6x06::bind(b)?;
        #[cfg(feature = "dev-gt911")]
        crate::dev::gt911::bind(b)?;
        #[cfg(feature = "dev-cst3xx")]
        crate::dev::cst3xx::bind(b)?;
        #[cfg(feature = "dev-thd89")]
        crate::dev::thd89::bind(b)?;
        #[cfg(feature = "dev-dsi-panel")]
        crate::dev::dsipanel::bind(b)?;
        #[cfg(feature = "dev-camera")]
        crate::dev::camera::sensor::bind(b)?;
        #[cfg(feature = "dev-rx8581")]
        crate::dev::rx8581::bind(b)?;
        #[cfg(feature = "dev-stc3115")]
        crate::dev::stc3115::bind(b)?;
        #[cfg(feature = "dev-st21nfc")]
        crate::dev::st21nfc::bind(b)?;
        #[cfg(feature = "dev-pca9420")]
        crate::dev::pca9420::bind(b)?;
        #[cfg(feature = "dev-sgm7220")]
        crate::dev::sgm7220::bind(b)?;
        #[cfg(feature = "dev-bq2560x")]
        crate::dev::bq2560x::bind(b)?;
        #[cfg(feature = "dev-gm65")]
        crate::dev::gm65::bind(b)?;
        #[cfg(feature = "dev-sharp-memlcd")]
        crate::dev::sharp_memlcd::bind(b)?;
        #[cfg(feature = "dev-axp192")]
        crate::dev::axp192::bind(b)?;
        #[cfg(feature = "dev-adp5587")]
        crate::dev::adp5587::bind(b)?;
        #[cfg(feature = "dev-linux-printk")]
        crate::dev::linux_printk::bind(b)?;
        #[cfg(feature = "dev-sgx")]
        crate::dev::sgx::bind(b)?;
        #[cfg(feature = "dev-navi")]
        crate::dev::navi::bind(b)?;
        #[cfg(any(feature = "dev-flash-cfi", feature = "dev-flash-spinor"))]
        crate::dev::flash::bind(b)?;
        #[cfg(feature = "dev-psram-qspi")]
        crate::dev::psram::bind(b)?;
        #[cfg(feature = "dev-sd-card")]
        crate::dev::sd::bind(b)?;
        #[cfg(feature = "dev-keypad-matrix")]
        crate::dev::keypad::bind(b)?;
        #[cfg(feature = "dev-ata-disk")]
        crate::dev::ata::bind(b)?;
        #[cfg(feature = "dev-scsi")]
        crate::dev::scsi::bind(b)?;
        #[cfg(feature = "dev-wd33c93")]
        crate::dev::wd33c93::bind(b)?;
        #[cfg(feature = "dev-ncr53c710")]
        crate::dev::ncr53c710::bind(b)?;
        #[cfg(feature = "dev-ncr5380")]
        crate::dev::ncr5380::bind(b)?;
        #[cfg(feature = "dev-wdc")]
        crate::dev::wdc::bind(b)?;
        #[cfg(feature = "dev-mos8520")]
        crate::dev::mos::bind(b)?;
        #[cfg(feature = "dev-ne2000")]
        crate::dev::net::ne2000::bind(b)?;
        #[cfg(feature = "dev-ahci")]
        crate::dev::ahci::bind(b)?;
        #[cfg(feature = "dev-nvme")]
        crate::dev::nvme::bind(b)?;
        #[cfg(feature = "dev-pc")]
        crate::dev::pc::bind(b)?;
        #[cfg(feature = "dev-q35")]
        crate::dev::q35::bind(b)?;
        #[cfg(feature = "dev-linuxboot")]
        crate::dev::linuxboot::bind(b)?;
        #[cfg(feature = "dev-dfuse")]
        crate::dev::dfuse::bind(b)?;
        #[cfg(feature = "bus-spi")]
        crate::bus::spi::controller::bind(b)?;
        #[cfg(any(feature = "dev-st7272a", feature = "dev-st77xx"))]
        crate::dev::sitronix::bind(b)?;
        #[cfg(feature = "dev-ili9488")]
        crate::dev::ilitek::bind(b)?;
        #[cfg(any(
            feature = "dev-ssd1306",
            feature = "dev-ssd1322",
            feature = "dev-ssd16xx"
        ))]
        crate::dev::solomon::bind(b)?;
        #[cfg(feature = "dev-uc81xx")]
        crate::dev::ultrachip::bind(b)?;
        #[cfg(any(
            feature = "dev-stm32",
            feature = "dev-stm32-dma",
            feature = "dev-stm32-dma2d",
            feature = "dev-stm32-ltdc",
            feature = "dev-stm32-dmamux",
            feature = "dev-stm32-sdmmc",
            feature = "dev-stm32-sdio",
            feature = "dev-stm32-spi",
            feature = "dev-stm32-octospi",
            feature = "dev-stm32-i2c",
            feature = "dev-stm32-tim",
            feature = "dev-stm32-i2c-v2",
            feature = "dev-stm32-exti",
            feature = "dev-stm32-firewall",
            feature = "dev-stm32-gtzc",
            feature = "dev-stm32-gpdma",
            feature = "dev-stm32-wdg",
            feature = "dev-stm32-dbgmcu",
            feature = "dev-stm32-crc",
            feature = "dev-stm32-fmc",
            feature = "dev-stm32-hash",
            feature = "dev-stm32-flash",
            feature = "dev-stm32-rcc",
            feature = "dev-stm32-pwr",
            feature = "dev-stm32-icache",
            feature = "dev-stm32-rtc",
            feature = "dev-stm32-rng",
            feature = "dev-stm32-ipcc",
            feature = "dev-stm32-hsem",
            feature = "dev-stm32-crs",
            feature = "dev-stm32-adc",
            feature = "dev-stm32-tsc",
            feature = "dev-stm32-wb-cpu2",
            feature = "machine-spi-flash"
        ))]
        crate::dev::stm32::bind(b)?;
        #[cfg(feature = "dev-rp2350")]
        crate::dev::rp2::bind(b)?;
        #[cfg(feature = "dev-k210")]
        crate::dev::k210::bind(b)?;
        #[cfg(feature = "dev-nrf52")]
        crate::dev::nrf52::bind(b)?;
        #[cfg(feature = "dev-samd51")]
        crate::dev::samd51::bind(b)?;
        #[cfg(feature = "dev-lcdc")]
        crate::dev::lcd::bind(b)?;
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
        crate::dev::usb::bind(b)?;
        let table = c.classes_mut();
        #[cfg(feature = "dev-gb")]
        for schema in crate::dev::gb::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-snes")]
        for schema in crate::dev::snes::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-sms")]
        for schema in crate::dev::sms::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-nes")]
        table.insert(crate::dev::cart::nrom::schema());
        #[cfg(feature = "dev-nes")]
        for schema in crate::dev::nes::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-nes")]
        table.insert(crate::dev::ppu::schema());
        #[cfg(feature = "dev-nes")]
        table.insert(crate::dev::apu::schema());
        #[cfg(any(feature = "dev-at24c", feature = "dev-atecc"))]
        for schema in crate::dev::atmel::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-st25dv")]
        table.insert(crate::dev::st25dv::schema());
        #[cfg(feature = "dev-st25r3916")]
        table.insert(crate::dev::st25r3916::schema());
        #[cfg(feature = "dev-optiga")]
        for schema in crate::dev::infineon::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-tropic01")]
        for schema in crate::dev::tropic::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-ds28c36")]
        table.insert(crate::dev::ds28c36::schema());
        #[cfg(feature = "dev-st31")]
        for schema in crate::dev::st31::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-amiga")]
        for schema in crate::dev::amiga::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-mac")]
        for schema in crate::dev::mac::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-apple1")]
        for schema in crate::dev::apple1::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-arm")]
        for schema in crate::dev::arm::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-ne2000")]
        table.insert(crate::dev::net::ne2000::schema());
        #[cfg(feature = "dev-ahci")]
        table.insert(crate::dev::ahci::schema());
        #[cfg(feature = "dev-nvme")]
        table.insert(crate::dev::nvme::schema());
        #[cfg(feature = "dev-riscv")]
        for schema in crate::dev::riscv::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-virtio")]
        for schema in crate::dev::virtio::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-uart-ns16550")]
        table.insert(crate::dev::uart::ns16550::schema());
        #[cfg(feature = "dev-rcar")]
        for schema in crate::dev::rcar::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-bcm2835")]
        for schema in crate::dev::bcm2835::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-esp32")]
        for schema in crate::dev::esp32::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-watchdog-pin")]
        table.insert(crate::dev::watchdog::schema());
        #[cfg(feature = "dev-apb-bridge")]
        table.insert(crate::dev::apb_bridge::schema());
        #[cfg(feature = "dev-i2c-regfile")]
        table.insert(crate::dev::i2c_regfile::schema());
        #[cfg(feature = "dev-i2c-bridge")]
        table.insert(crate::dev::i2c_bridge::schema());
        #[cfg(feature = "dev-ak77xx")]
        table.insert(crate::dev::ak77xx::schema());
        #[cfg(feature = "dev-bu21023")]
        table.insert(crate::dev::bu21023::schema());
        #[cfg(feature = "dev-ft6x06")]
        table.insert(crate::dev::ft6x06::schema());
        #[cfg(feature = "dev-gt911")]
        table.insert(crate::dev::gt911::schema());
        #[cfg(feature = "dev-cst3xx")]
        table.insert(crate::dev::cst3xx::schema());
        #[cfg(feature = "dev-thd89")]
        table.insert(crate::dev::thd89::schema());
        #[cfg(feature = "dev-dsi-panel")]
        for schema in crate::dev::dsipanel::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-camera")]
        table.insert(crate::dev::camera::sensor::schema());
        #[cfg(feature = "dev-rx8581")]
        table.insert(crate::dev::rx8581::schema());
        #[cfg(feature = "dev-stc3115")]
        table.insert(crate::dev::stc3115::schema());
        #[cfg(feature = "dev-st21nfc")]
        table.insert(crate::dev::st21nfc::schema());
        #[cfg(feature = "dev-pca9420")]
        table.insert(crate::dev::pca9420::schema());
        #[cfg(feature = "dev-sgm7220")]
        table.insert(crate::dev::sgm7220::schema());
        #[cfg(feature = "dev-bq2560x")]
        table.insert(crate::dev::bq2560x::schema());
        #[cfg(feature = "dev-gm65")]
        table.insert(crate::dev::gm65::schema());
        #[cfg(feature = "dev-sharp-memlcd")]
        table.insert(crate::dev::sharp_memlcd::schema());
        #[cfg(feature = "dev-axp192")]
        table.insert(crate::dev::axp192::schema());
        #[cfg(feature = "dev-adp5587")]
        table.insert(crate::dev::adp5587::schema());
        #[cfg(feature = "dev-linux-printk")]
        table.insert(crate::dev::linux_printk::schema());
        #[cfg(feature = "dev-sgx")]
        table.insert(crate::dev::sgx::schema());
        #[cfg(feature = "dev-navi")]
        for schema in crate::dev::navi::schemas() {
            table.insert(schema);
        }
        #[cfg(any(feature = "dev-flash-cfi", feature = "dev-flash-spinor"))]
        for schema in crate::dev::flash::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-psram-qspi")]
        table.insert(crate::dev::psram::schema());
        #[cfg(feature = "dev-sd-card")]
        for schema in crate::dev::sd::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-keypad-matrix")]
        table.insert(crate::dev::keypad::schema());
        #[cfg(feature = "dev-ata-disk")]
        for schema in crate::dev::ata::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-scsi")]
        for schema in crate::dev::scsi::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-wd33c93")]
        table.insert(crate::dev::wd33c93::schema());
        #[cfg(feature = "dev-ncr53c710")]
        table.insert(crate::dev::ncr53c710::schema());
        #[cfg(feature = "dev-ncr5380")]
        table.insert(crate::dev::ncr5380::schema());
        #[cfg(feature = "dev-wdc")]
        for schema in crate::dev::wdc::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-mos8520")]
        for schema in crate::dev::mos::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "bus-spi")]
        table.insert(crate::bus::spi::controller::schema());
        #[cfg(any(feature = "dev-st7272a", feature = "dev-st77xx"))]
        for schema in crate::dev::sitronix::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-ili9488")]
        for schema in crate::dev::ilitek::schemas() {
            table.insert(schema);
        }
        #[cfg(any(
            feature = "dev-ssd1306",
            feature = "dev-ssd1322",
            feature = "dev-ssd16xx"
        ))]
        for schema in crate::dev::solomon::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-uc81xx")]
        for schema in crate::dev::ultrachip::schemas() {
            table.insert(schema);
        }
        #[cfg(any(
            feature = "dev-stm32",
            feature = "dev-stm32-dma",
            feature = "dev-stm32-dma2d",
            feature = "dev-stm32-ltdc",
            feature = "dev-stm32-dmamux",
            feature = "dev-stm32-sdmmc",
            feature = "dev-stm32-sdio",
            feature = "dev-stm32-spi",
            feature = "dev-stm32-octospi",
            feature = "dev-stm32-i2c",
            feature = "dev-stm32-tim",
            feature = "dev-stm32-i2c-v2",
            feature = "dev-stm32-exti",
            feature = "dev-stm32-firewall",
            feature = "dev-stm32-gtzc",
            feature = "dev-stm32-gpdma",
            feature = "dev-stm32-wdg",
            feature = "dev-stm32-dbgmcu",
            feature = "dev-stm32-crc",
            feature = "dev-stm32-fmc",
            feature = "dev-stm32-hash",
            feature = "dev-stm32-flash",
            feature = "dev-stm32-rcc",
            feature = "dev-stm32-pwr",
            feature = "dev-stm32-icache",
            feature = "dev-stm32-rtc",
            feature = "dev-stm32-rng",
            feature = "dev-stm32-ipcc",
            feature = "dev-stm32-hsem",
            feature = "dev-stm32-crs",
            feature = "dev-stm32-adc",
            feature = "dev-stm32-tsc",
            feature = "dev-stm32-wb-cpu2",
            feature = "machine-spi-flash"
        ))]
        for schema in crate::dev::stm32::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-rp2350")]
        for schema in crate::dev::rp2::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-k210")]
        for schema in crate::dev::k210::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-nrf52")]
        for schema in crate::dev::nrf52::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-samd51")]
        for schema in crate::dev::samd51::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-pc")]
        for schema in crate::dev::pc::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-q35")]
        for schema in crate::dev::q35::schemas() {
            table.insert(schema);
        }
        #[cfg(feature = "dev-linuxboot")]
        table.insert(crate::dev::linuxboot::schema());
        #[cfg(feature = "dev-dfuse")]
        table.insert(crate::dev::dfuse::schema());
        #[cfg(feature = "dev-lcdc")]
        for schema in crate::dev::lcd::schemas() {
            table.insert(schema);
        }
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
        for schema in crate::dev::usb::schemas() {
            table.insert(schema);
        }
        let migrations = c.migrations_mut();
        #[cfg(feature = "dev-flash-spinor")]
        crate::dev::flash::spinor::migrations(migrations)?;
        #[cfg(feature = "dev-stm32-octospi")]
        crate::dev::stm32::octospi::migrations(migrations)?;
        #[cfg(feature = "dev-stm32")]
        crate::dev::stm32::usart::migrations(migrations)?;
        #[cfg(feature = "dev-stm32-flash")]
        crate::dev::stm32::flash::migrations(migrations)?;
        #[cfg(feature = "dev-usb-dwc2")]
        crate::dev::usb::dwc2::migrations(migrations)?;
        #[cfg(feature = "dev-stm32-sdio")]
        crate::dev::stm32::sdio::migrations(migrations)?;
        #[cfg(feature = "dev-stm32-sdmmc")]
        crate::dev::stm32::sdmmc::migrations(migrations)?;
        #[cfg(feature = "dev-stm32-i2c")]
        crate::dev::stm32::i2c::migrations(migrations)?;
        #[cfg(feature = "dev-stm32-sysboot")]
        crate::dev::stm32::sysboot::migrations(migrations)?;
        #[cfg(feature = "dev-atecc")]
        crate::dev::atmel::atecc::migrations(migrations)?;
        #[cfg(feature = "dev-st77xx")]
        crate::dev::sitronix::st77xx::migrations(migrations)?;
        #[cfg(feature = "dev-ili9488")]
        crate::dev::ilitek::ili9488::migrations(migrations)?;
        #[cfg(feature = "dev-nes")]
        crate::dev::apu::migrations(migrations)?;
        #[cfg(feature = "dev-nes")]
        crate::dev::ppu::migrations(migrations)?;
        #[cfg(feature = "dev-rcar")]
        crate::dev::rcar::scif::migrations(migrations)?;
        #[cfg(feature = "dev-navi")]
        crate::dev::navi::psc::migrations(migrations)?;
        #[cfg(feature = "dev-snes")]
        crate::dev::snes::scpu::migrations(migrations)?;
        #[cfg(feature = "dev-sgx")]
        crate::dev::sgx::migrations(migrations)?;
        #[cfg(feature = "dev-amiga")]
        crate::dev::amiga::akiko::migrations(migrations)?;
        #[cfg(feature = "dev-st25dv")]
        crate::dev::st25dv::migrations(migrations)?;
        #[cfg(feature = "dev-ssd1306")]
        crate::dev::solomon::ssd1306::migrations(migrations)?;
        #[cfg(feature = "dev-stm32-rcc")]
        crate::dev::stm32::rcc::migrations(migrations)?;
        #[cfg(feature = "dev-stm32-pwr")]
        crate::dev::stm32::pwr::migrations(migrations)?;
        #[cfg(feature = "dev-stm32-flash-h7")]
        crate::dev::stm32::flash_h7::migrations(migrations)?;
        #[cfg(feature = "dev-samd51")]
        crate::dev::samd51::sercom::migrations(migrations)?;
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
/// schemas and snapshot migrations — plus the [`machines`], [`templates`],
/// [`builtins`] and [`generated_bios`] this module still lists, under the
/// family key `rsemu` (`docs/split/design.md` §5, A5 moves those to the
/// families too).
///
/// [`registry`], [`bindings`], [`classes`] and
/// [`default_migrations`](crate::machine::default_migrations) are this
/// value's tables, and [`Catalog::build`] on it builds exactly what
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
    catalog.family("rsemu", |c| {
        for entry in machines() {
            c.add_machine(entry)?;
            let images = builtins(entry.name);
            if !images.is_empty() {
                c.add_builtins(entry.name, images);
            }
            #[cfg(feature = "fw-pcbios")]
            if has_generated_bios(entry.name) {
                c.add_generated_firmware(
                    entry.name,
                    crate::machine::GeneratedFirmware::new(GENERATED_BIOS_SLOT, pcbios_image),
                );
            }
        }
        for (name, source) in templates() {
            c.add_template(name, source)?;
        }
        Ok(())
    })?;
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
