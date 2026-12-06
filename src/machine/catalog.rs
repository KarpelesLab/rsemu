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
//! One `#[cfg(feature = …)]` arm per component, calling that component's own
//! `register` / `bind` / `schema` (§4.4). No link-time magic, no inventory
//! crate: a class that is not named here is not in the build, and that is
//! visible by reading the file.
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
use crate::machine::builtin;
use crate::machine::realize::Bindings;
use crate::machine::validate::ClassTable;
use crate::machine::{BuildOptions, Machine};

/// One machine description this build ships.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CatalogEntry {
    /// The name `rsemu run <name>` takes, and the file's stem under
    /// `machines/`.
    pub name: &'static str,
    /// One line for `rsemu machines`.
    pub summary: &'static str,
    /// The media slots the machine's description names, by slot name.
    ///
    /// `rsemu run … --media <slot>=<file>` binds any of them, and the common
    /// ones have a flag of their own (`--cart`, `--bios`, `--hd0`). Not every
    /// one is required: a host may bind an empty image to a drive bay or an
    /// option-ROM socket, and the CLI does so when the slot is left unnamed.
    pub media: &'static [&'static str],
    /// The description text itself.
    pub source: &'static str,
}

/// The include loader over the descriptions this build ships.
///
/// `include "raspi0.machine"` finds the raspi0 entry's text: a bare file name, the
/// stem of a catalog entry plus `.machine`, with an optional `machines/` in
/// front for a description written beside the tree. It is what lets a board
/// `extends` another one compiled into the same binary — wasm and the C ABI
/// included, which have no filesystem — and it is the loader
/// [`build`](crate::machine::build) uses. Nothing else is reachable through
/// it: a path that names no shipped machine is an error saying which ones
/// there are.
#[derive(Debug, Clone, Copy, Default)]
pub struct ShippedIncludes;

impl crate::machine::IncludeLoader for ShippedIncludes {
    fn load(
        &mut self,
        path: &str,
        _from: &str,
    ) -> core::result::Result<crate::machine::sources::Included, String> {
        let file = path.strip_prefix("machines/").unwrap_or(path);
        let found = file
            .strip_suffix(".machine")
            .and_then(|stem| machines().into_iter().find(|m| m.name == stem));
        match found {
            Some(entry) => Ok(crate::machine::sources::Included {
                name: alloc::format!("{}.machine", entry.name),
                text: String::from(entry.source),
            }),
            None => {
                let mut names = String::new();
                for (i, m) in machines().into_iter().enumerate() {
                    if i != 0 {
                        names.push_str(", ");
                    }
                    names.push('`');
                    names.push_str(m.name);
                    names.push_str(".machine`");
                }
                if names.is_empty() {
                    names.push_str("none");
                }
                Err(alloc::format!(
                    "cannot include `{path}`: it is not a description this build ships, and \
                     those are {names}"
                ))
            }
        }
    }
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

/// An image this build carries for one of a machine's media slots.
///
/// A machine that has one demonstrates itself with **nothing downloaded and no
/// licence question** (`ROADMAP.md` §1): rsemu's own monitors, and the 1976 Woz
/// Monitor, which is public domain (`dev::wdc::wozmon` records the
/// determination). It is what `rsemu run beneater-6502` binds when no `--rom`
/// is given and what `--monitor wozmon` selects instead, and — because the wasm
/// ABI has no command line — it is the only way a browser visitor can run one
/// of these at all.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BuiltinImage {
    /// How a host names it: `rsmon`, `wozmon`, the CLI's `--monitor <name>`.
    pub name: &'static str,
    /// One line about what it is, for a picker or a listing.
    pub summary: &'static str,
    /// Which of the machine's media slots it belongs in.
    pub slot: &'static str,
    /// The bytes themselves, compiled in.
    pub bytes: &'static [u8],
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
        Some(
            crate::fw::pcbios::image_for_machine(file, text)
                .unwrap_or_else(|_| crate::fw::pcbios::image()),
        )
    }
    #[cfg(not(feature = "fw-pcbios"))]
    {
        let _ = (file, text);
        None
    }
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

/// Every device class this build can construct.
///
/// # Errors
///
/// [`Error::Config`](crate::core::Error::Config) if two features claimed one
/// class name, which is a bug in this file rather than in a machine
/// description.
pub fn registry() -> Result<Registry> {
    let mut reg = Registry::new();
    builtin::register(&mut reg)?;
    #[cfg(feature = "cpu-mos6502")]
    crate::cpu::mos6502::register(&mut reg)?;
    #[cfg(feature = "cpu-w65c816")]
    crate::cpu::w65c816::register(&mut reg)?;
    #[cfg(feature = "cpu-sm83")]
    crate::cpu::sm83::register(&mut reg)?;
    #[cfg(feature = "cpu-spc700")]
    crate::cpu::spc700::register(&mut reg)?;
    #[cfg(feature = "dev-gb")]
    crate::dev::gb::register(&mut reg)?;
    #[cfg(any(
        feature = "dev-snes-cart",
        feature = "dev-snes-dsp",
        feature = "dev-snes-ppu"
    ))]
    crate::dev::snes::register(&mut reg)?;
    #[cfg(feature = "dev-sms")]
    crate::dev::sms::register(&mut reg)?;
    #[cfg(feature = "dev-nes-cart")]
    crate::dev::cart::nrom::register(&mut reg)?;
    #[cfg(feature = "dev-nes-io")]
    crate::dev::nes::register(&mut reg)?;
    #[cfg(feature = "dev-nes-ppu")]
    crate::dev::ppu::register(&mut reg)?;
    #[cfg(feature = "dev-nes-apu")]
    crate::dev::apu::register(&mut reg)?;
    #[cfg(any(feature = "dev-at24c", feature = "dev-atecc"))]
    crate::dev::atmel::register(&mut reg)?;
    #[cfg(feature = "dev-st25dv")]
    crate::dev::st25dv::register(&mut reg)?;
    #[cfg(feature = "dev-st25r3916")]
    crate::dev::st25r3916::register(&mut reg)?;
    #[cfg(feature = "dev-optiga")]
    crate::dev::infineon::register(&mut reg)?;
    #[cfg(feature = "dev-tropic01")]
    crate::dev::tropic::register(&mut reg)?;
    #[cfg(feature = "dev-ds28c36")]
    crate::dev::ds28c36::register(&mut reg)?;
    #[cfg(feature = "dev-apple1")]
    crate::dev::apple1::register(&mut reg)?;
    #[cfg(feature = "dev-amiga")]
    crate::dev::amiga::register(&mut reg)?;
    #[cfg(feature = "dev-mac")]
    crate::dev::mac::register(&mut reg)?;
    #[cfg(feature = "cpu-arm-a64")]
    crate::cpu::arm::a64::register(&mut reg)?;
    #[cfg(feature = "dev-arm")]
    crate::dev::arm::register(&mut reg)?;
    #[cfg(feature = "cpu-arm-aprofile")]
    crate::cpu::arm::aprofile::register(&mut reg)?;
    #[cfg(feature = "cpu-arm-aprofile")]
    crate::cpu::arm::aprofile::exclusive::register(&mut reg)?;
    #[cfg(feature = "cpu-arm-v7m")]
    crate::cpu::arm::v7m::register(&mut reg)?;
    #[cfg(feature = "cpu-z80")]
    crate::cpu::z80::register(&mut reg)?;
    #[cfg(feature = "cpu-m68k")]
    crate::cpu::m68k::register(&mut reg)?;
    #[cfg(feature = "cpu-mips")]
    crate::cpu::mips::register(&mut reg)?;
    #[cfg(feature = "cpu-xtensa")]
    crate::cpu::xtensa::register(&mut reg)?;
    #[cfg(feature = "cpu-sh4a")]
    crate::cpu::sh4a::register(&mut reg)?;
    #[cfg(feature = "cpu-riscv")]
    crate::cpu::riscv::register(&mut reg)?;
    #[cfg(feature = "dev-riscv")]
    crate::dev::riscv::register(&mut reg)?;
    #[cfg(feature = "dev-virtio")]
    crate::dev::virtio::register(&mut reg)?;
    #[cfg(feature = "dev-uart-ns16550")]
    crate::dev::uart::ns16550::register(&mut reg)?;
    #[cfg(feature = "dev-rcar")]
    crate::dev::rcar::register(&mut reg)?;
    #[cfg(feature = "dev-bcm2835")]
    crate::dev::bcm2835::register(&mut reg)?;
    #[cfg(feature = "dev-esp32")]
    crate::dev::esp32::register(&mut reg)?;
    #[cfg(feature = "dev-watchdog-pin")]
    crate::dev::watchdog::register(&mut reg)?;
    #[cfg(feature = "dev-apb-bridge")]
    crate::dev::apb_bridge::register(&mut reg)?;
    #[cfg(feature = "dev-i2c-regfile")]
    crate::dev::i2c_regfile::register(&mut reg)?;
    #[cfg(feature = "dev-i2c-bridge")]
    crate::dev::i2c_bridge::register(&mut reg)?;
    #[cfg(feature = "dev-ak77xx")]
    crate::dev::ak77xx::register(&mut reg)?;
    #[cfg(feature = "dev-bu21023")]
    crate::dev::bu21023::register(&mut reg)?;
    #[cfg(feature = "dev-ft6x06")]
    crate::dev::ft6x06::register(&mut reg)?;
    #[cfg(feature = "dev-gt911")]
    crate::dev::gt911::register(&mut reg)?;
    #[cfg(feature = "dev-cst3xx")]
    crate::dev::cst3xx::register(&mut reg)?;
    #[cfg(feature = "dev-thd89")]
    crate::dev::thd89::register(&mut reg)?;
    #[cfg(feature = "dev-dsi-panel")]
    crate::dev::dsipanel::register(&mut reg)?;
    #[cfg(feature = "dev-camera")]
    crate::dev::camera::sensor::register(&mut reg)?;
    #[cfg(feature = "dev-rx8581")]
    crate::dev::rx8581::register(&mut reg)?;
    #[cfg(feature = "dev-stc3115")]
    crate::dev::stc3115::register(&mut reg)?;
    #[cfg(feature = "dev-st21nfc")]
    crate::dev::st21nfc::register(&mut reg)?;
    #[cfg(feature = "dev-pca9420")]
    crate::dev::pca9420::register(&mut reg)?;
    #[cfg(feature = "dev-sgm7220")]
    crate::dev::sgm7220::register(&mut reg)?;
    #[cfg(feature = "dev-bq2560x")]
    crate::dev::bq2560x::register(&mut reg)?;
    #[cfg(feature = "dev-gm65")]
    crate::dev::gm65::register(&mut reg)?;
    #[cfg(feature = "dev-sharp-memlcd")]
    crate::dev::sharp_memlcd::register(&mut reg)?;
    #[cfg(feature = "dev-axp192")]
    crate::dev::axp192::register(&mut reg)?;
    #[cfg(feature = "dev-adp5587")]
    crate::dev::adp5587::register(&mut reg)?;
    #[cfg(feature = "dev-linux-printk")]
    crate::dev::linux_printk::register(&mut reg)?;
    #[cfg(feature = "dev-sgx")]
    crate::dev::sgx::register(&mut reg)?;
    #[cfg(feature = "dev-navi")]
    crate::dev::navi::register(&mut reg)?;
    #[cfg(any(feature = "dev-flash-cfi", feature = "dev-flash-spinor"))]
    crate::dev::flash::register(&mut reg)?;
    #[cfg(feature = "dev-psram-qspi")]
    crate::dev::psram::register(&mut reg)?;
    #[cfg(feature = "dev-sd-card")]
    crate::dev::sd::register(&mut reg)?;
    #[cfg(feature = "dev-keypad-matrix")]
    crate::dev::keypad::register(&mut reg)?;
    #[cfg(feature = "dev-ata-disk")]
    crate::dev::ata::register(&mut reg)?;
    #[cfg(feature = "dev-scsi")]
    crate::dev::scsi::register(&mut reg)?;
    #[cfg(feature = "dev-wd33c93")]
    crate::dev::wd33c93::register(&mut reg)?;
    #[cfg(feature = "dev-ncr53c710")]
    crate::dev::ncr53c710::register(&mut reg)?;
    #[cfg(feature = "dev-ncr5380")]
    crate::dev::ncr5380::register(&mut reg)?;
    #[cfg(feature = "dev-wdc")]
    crate::dev::wdc::register(&mut reg)?;
    #[cfg(feature = "dev-mos8520")]
    crate::dev::mos::register(&mut reg)?;
    #[cfg(feature = "dev-ne2000")]
    crate::dev::net::ne2000::register(&mut reg)?;
    #[cfg(feature = "dev-ahci")]
    crate::dev::ahci::register(&mut reg)?;
    #[cfg(feature = "dev-nvme")]
    crate::dev::nvme::register(&mut reg)?;
    #[cfg(feature = "cpu-x86")]
    crate::cpu::x86::register(&mut reg)?;
    #[cfg(feature = "dev-pc")]
    crate::dev::pc::register(&mut reg)?;
    #[cfg(feature = "dev-q35")]
    crate::dev::q35::register(&mut reg)?;
    #[cfg(feature = "dev-linuxboot")]
    crate::dev::linuxboot::register(&mut reg)?;
    #[cfg(feature = "dev-dfuse")]
    crate::dev::dfuse::register(&mut reg)?;
    #[cfg(feature = "bus-spi")]
    crate::bus::spi::controller::register(&mut reg)?;
    #[cfg(any(feature = "dev-st7272a", feature = "dev-st77xx"))]
    crate::dev::sitronix::register(&mut reg)?;
    #[cfg(feature = "dev-ili9488")]
    crate::dev::ilitek::register(&mut reg)?;
    #[cfg(any(
        feature = "dev-ssd1306",
        feature = "dev-ssd1322",
        feature = "dev-ssd16xx"
    ))]
    crate::dev::solomon::register(&mut reg)?;
    #[cfg(feature = "dev-uc81xx")]
    crate::dev::ultrachip::register(&mut reg)?;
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
        feature = "dev-stm32-wb-cpu2",
        feature = "machine-spi-flash"
    ))]
    crate::dev::stm32::register(&mut reg)?;
    #[cfg(feature = "dev-rp2350")]
    crate::dev::rp2::register(&mut reg)?;
    #[cfg(feature = "dev-k210")]
    crate::dev::k210::register(&mut reg)?;
    #[cfg(feature = "dev-nrf52")]
    crate::dev::nrf52::register(&mut reg)?;
    #[cfg(feature = "dev-samd51")]
    crate::dev::samd51::register(&mut reg)?;
    #[cfg(feature = "dev-lcdc")]
    crate::dev::lcd::register(&mut reg)?;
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
    crate::dev::usb::register(&mut reg)?;
    Ok(reg)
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
    let mut b = Bindings::new();
    builtin::bind(&mut b)?;
    #[cfg(feature = "cpu-mos6502")]
    crate::cpu::mos6502::bind(&mut b)?;
    #[cfg(feature = "cpu-w65c816")]
    crate::cpu::w65c816::bind(&mut b)?;
    #[cfg(feature = "cpu-sm83")]
    crate::cpu::sm83::bind(&mut b)?;
    #[cfg(feature = "cpu-spc700")]
    crate::cpu::spc700::bind(&mut b)?;
    #[cfg(feature = "dev-gb")]
    crate::dev::gb::bind(&mut b)?;
    #[cfg(any(
        feature = "dev-snes-cart",
        feature = "dev-snes-dsp",
        feature = "dev-snes-ppu"
    ))]
    crate::dev::snes::bind(&mut b)?;
    #[cfg(feature = "dev-sms")]
    crate::dev::sms::bind(&mut b)?;
    #[cfg(feature = "dev-nes-cart")]
    crate::dev::cart::nrom::bind(&mut b)?;
    #[cfg(feature = "dev-nes-io")]
    crate::dev::nes::bind(&mut b)?;
    #[cfg(feature = "dev-nes-ppu")]
    crate::dev::ppu::bind(&mut b)?;
    #[cfg(feature = "dev-nes-apu")]
    crate::dev::apu::bind(&mut b)?;
    #[cfg(any(feature = "dev-at24c", feature = "dev-atecc"))]
    crate::dev::atmel::bind(&mut b)?;
    #[cfg(feature = "dev-st25dv")]
    crate::dev::st25dv::bind(&mut b)?;
    #[cfg(feature = "dev-st25r3916")]
    crate::dev::st25r3916::bind(&mut b)?;
    #[cfg(feature = "dev-optiga")]
    crate::dev::infineon::bind(&mut b)?;
    #[cfg(feature = "dev-tropic01")]
    crate::dev::tropic::bind(&mut b)?;
    #[cfg(feature = "dev-ds28c36")]
    crate::dev::ds28c36::bind(&mut b)?;
    #[cfg(feature = "dev-apple1")]
    crate::dev::apple1::bind(&mut b)?;
    #[cfg(feature = "dev-amiga")]
    crate::dev::amiga::bind(&mut b)?;
    #[cfg(feature = "dev-mac")]
    crate::dev::mac::bind(&mut b)?;
    #[cfg(feature = "cpu-arm-a64")]
    crate::cpu::arm::a64::bind(&mut b)?;
    #[cfg(feature = "dev-arm")]
    crate::dev::arm::bind(&mut b)?;
    #[cfg(feature = "cpu-arm-aprofile")]
    crate::cpu::arm::aprofile::bind(&mut b)?;
    #[cfg(feature = "cpu-arm-aprofile")]
    crate::cpu::arm::aprofile::exclusive::bind(&mut b)?;
    #[cfg(feature = "cpu-arm-v7m")]
    crate::cpu::arm::v7m::bind(&mut b)?;
    #[cfg(feature = "cpu-z80")]
    crate::cpu::z80::bind(&mut b)?;
    #[cfg(feature = "cpu-m68k")]
    crate::cpu::m68k::bind(&mut b)?;
    #[cfg(feature = "cpu-mips")]
    crate::cpu::mips::bind(&mut b)?;
    #[cfg(feature = "cpu-xtensa")]
    crate::cpu::xtensa::bind(&mut b)?;
    #[cfg(feature = "cpu-sh4a")]
    crate::cpu::sh4a::bind(&mut b)?;
    #[cfg(feature = "cpu-riscv")]
    crate::cpu::riscv::bind(&mut b)?;
    #[cfg(feature = "dev-riscv")]
    crate::dev::riscv::bind(&mut b)?;
    #[cfg(feature = "dev-virtio")]
    crate::dev::virtio::bind(&mut b)?;
    #[cfg(feature = "dev-uart-ns16550")]
    crate::dev::uart::ns16550::bind(&mut b)?;
    #[cfg(feature = "dev-rcar")]
    crate::dev::rcar::bind(&mut b)?;
    #[cfg(feature = "dev-bcm2835")]
    crate::dev::bcm2835::bind(&mut b)?;
    #[cfg(feature = "dev-esp32")]
    crate::dev::esp32::bind(&mut b)?;
    #[cfg(feature = "dev-watchdog-pin")]
    crate::dev::watchdog::bind(&mut b)?;
    #[cfg(feature = "dev-apb-bridge")]
    crate::dev::apb_bridge::bind(&mut b)?;
    #[cfg(feature = "dev-i2c-regfile")]
    crate::dev::i2c_regfile::bind(&mut b)?;
    #[cfg(feature = "dev-i2c-bridge")]
    crate::dev::i2c_bridge::bind(&mut b)?;
    #[cfg(feature = "dev-ak77xx")]
    crate::dev::ak77xx::bind(&mut b)?;
    #[cfg(feature = "dev-bu21023")]
    crate::dev::bu21023::bind(&mut b)?;
    #[cfg(feature = "dev-ft6x06")]
    crate::dev::ft6x06::bind(&mut b)?;
    #[cfg(feature = "dev-gt911")]
    crate::dev::gt911::bind(&mut b)?;
    #[cfg(feature = "dev-cst3xx")]
    crate::dev::cst3xx::bind(&mut b)?;
    #[cfg(feature = "dev-thd89")]
    crate::dev::thd89::bind(&mut b)?;
    #[cfg(feature = "dev-dsi-panel")]
    crate::dev::dsipanel::bind(&mut b)?;
    #[cfg(feature = "dev-camera")]
    crate::dev::camera::sensor::bind(&mut b)?;
    #[cfg(feature = "dev-rx8581")]
    crate::dev::rx8581::bind(&mut b)?;
    #[cfg(feature = "dev-stc3115")]
    crate::dev::stc3115::bind(&mut b)?;
    #[cfg(feature = "dev-st21nfc")]
    crate::dev::st21nfc::bind(&mut b)?;
    #[cfg(feature = "dev-pca9420")]
    crate::dev::pca9420::bind(&mut b)?;
    #[cfg(feature = "dev-sgm7220")]
    crate::dev::sgm7220::bind(&mut b)?;
    #[cfg(feature = "dev-bq2560x")]
    crate::dev::bq2560x::bind(&mut b)?;
    #[cfg(feature = "dev-gm65")]
    crate::dev::gm65::bind(&mut b)?;
    #[cfg(feature = "dev-sharp-memlcd")]
    crate::dev::sharp_memlcd::bind(&mut b)?;
    #[cfg(feature = "dev-axp192")]
    crate::dev::axp192::bind(&mut b)?;
    #[cfg(feature = "dev-adp5587")]
    crate::dev::adp5587::bind(&mut b)?;
    #[cfg(feature = "dev-linux-printk")]
    crate::dev::linux_printk::bind(&mut b)?;
    #[cfg(feature = "dev-sgx")]
    crate::dev::sgx::bind(&mut b)?;
    #[cfg(feature = "dev-navi")]
    crate::dev::navi::bind(&mut b)?;
    #[cfg(any(feature = "dev-flash-cfi", feature = "dev-flash-spinor"))]
    crate::dev::flash::bind(&mut b)?;
    #[cfg(feature = "dev-psram-qspi")]
    crate::dev::psram::bind(&mut b)?;
    #[cfg(feature = "dev-sd-card")]
    crate::dev::sd::bind(&mut b)?;
    #[cfg(feature = "dev-keypad-matrix")]
    crate::dev::keypad::bind(&mut b)?;
    #[cfg(feature = "dev-ata-disk")]
    crate::dev::ata::bind(&mut b)?;
    #[cfg(feature = "dev-scsi")]
    crate::dev::scsi::bind(&mut b)?;
    #[cfg(feature = "dev-wd33c93")]
    crate::dev::wd33c93::bind(&mut b)?;
    #[cfg(feature = "dev-ncr53c710")]
    crate::dev::ncr53c710::bind(&mut b)?;
    #[cfg(feature = "dev-ncr5380")]
    crate::dev::ncr5380::bind(&mut b)?;
    #[cfg(feature = "dev-wdc")]
    crate::dev::wdc::bind(&mut b)?;
    #[cfg(feature = "dev-mos8520")]
    crate::dev::mos::bind(&mut b)?;
    #[cfg(feature = "dev-ne2000")]
    crate::dev::net::ne2000::bind(&mut b)?;
    #[cfg(feature = "dev-ahci")]
    crate::dev::ahci::bind(&mut b)?;
    #[cfg(feature = "dev-nvme")]
    crate::dev::nvme::bind(&mut b)?;
    #[cfg(feature = "cpu-x86")]
    crate::cpu::x86::bind(&mut b)?;
    #[cfg(feature = "dev-pc")]
    crate::dev::pc::bind(&mut b)?;
    #[cfg(feature = "dev-q35")]
    crate::dev::q35::bind(&mut b)?;
    #[cfg(feature = "dev-linuxboot")]
    crate::dev::linuxboot::bind(&mut b)?;
    #[cfg(feature = "dev-dfuse")]
    crate::dev::dfuse::bind(&mut b)?;
    #[cfg(feature = "bus-spi")]
    crate::bus::spi::controller::bind(&mut b)?;
    #[cfg(any(feature = "dev-st7272a", feature = "dev-st77xx"))]
    crate::dev::sitronix::bind(&mut b)?;
    #[cfg(feature = "dev-ili9488")]
    crate::dev::ilitek::bind(&mut b)?;
    #[cfg(any(
        feature = "dev-ssd1306",
        feature = "dev-ssd1322",
        feature = "dev-ssd16xx"
    ))]
    crate::dev::solomon::bind(&mut b)?;
    #[cfg(feature = "dev-uc81xx")]
    crate::dev::ultrachip::bind(&mut b)?;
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
        feature = "dev-stm32-wb-cpu2",
        feature = "machine-spi-flash"
    ))]
    crate::dev::stm32::bind(&mut b)?;
    #[cfg(feature = "dev-rp2350")]
    crate::dev::rp2::bind(&mut b)?;
    #[cfg(feature = "dev-k210")]
    crate::dev::k210::bind(&mut b)?;
    #[cfg(feature = "dev-nrf52")]
    crate::dev::nrf52::bind(&mut b)?;
    #[cfg(feature = "dev-samd51")]
    crate::dev::samd51::bind(&mut b)?;
    #[cfg(feature = "dev-lcdc")]
    crate::dev::lcd::bind(&mut b)?;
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
    crate::dev::usb::bind(&mut b)?;
    Ok(b)
}

/// What the validator checks a machine file against.
#[must_use]
pub fn classes() -> ClassTable {
    let mut table = ClassTable::new();
    for schema in builtin::schemas() {
        table.insert(schema);
    }
    #[cfg(feature = "cpu-mos6502")]
    table.insert(crate::cpu::mos6502::schema());
    #[cfg(feature = "cpu-w65c816")]
    table.insert(crate::cpu::w65c816::schema());
    #[cfg(feature = "cpu-sm83")]
    table.insert(crate::cpu::sm83::schema());
    #[cfg(feature = "cpu-spc700")]
    table.insert(crate::cpu::spc700::schema());
    #[cfg(feature = "dev-gb")]
    for schema in crate::dev::gb::schemas() {
        table.insert(schema);
    }
    #[cfg(any(
        feature = "dev-snes-cart",
        feature = "dev-snes-dsp",
        feature = "dev-snes-ppu"
    ))]
    for schema in crate::dev::snes::schemas() {
        table.insert(schema);
    }
    #[cfg(feature = "dev-sms")]
    for schema in crate::dev::sms::schemas() {
        table.insert(schema);
    }
    #[cfg(feature = "dev-nes-cart")]
    table.insert(crate::dev::cart::nrom::schema());
    #[cfg(feature = "dev-nes-io")]
    for schema in crate::dev::nes::schemas() {
        table.insert(schema);
    }
    #[cfg(feature = "dev-nes-ppu")]
    table.insert(crate::dev::ppu::schema());
    #[cfg(feature = "dev-nes-apu")]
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
    #[cfg(feature = "cpu-arm-a64")]
    table.insert(crate::cpu::arm::a64::schema());
    #[cfg(feature = "dev-arm")]
    for schema in crate::dev::arm::schemas() {
        table.insert(schema);
    }
    #[cfg(feature = "cpu-arm-aprofile")]
    table.insert(crate::cpu::arm::aprofile::schema());
    #[cfg(feature = "cpu-arm-aprofile")]
    table.insert(crate::cpu::arm::aprofile::exclusive::schema());
    #[cfg(feature = "cpu-arm-v7m")]
    table.insert(crate::cpu::arm::v7m::schema());
    #[cfg(feature = "cpu-z80")]
    table.insert(crate::cpu::z80::schema());
    #[cfg(feature = "dev-ne2000")]
    table.insert(crate::dev::net::ne2000::schema());
    #[cfg(feature = "dev-ahci")]
    table.insert(crate::dev::ahci::schema());
    #[cfg(feature = "dev-nvme")]
    table.insert(crate::dev::nvme::schema());
    #[cfg(feature = "cpu-m68k")]
    table.insert(crate::cpu::m68k::schema());
    #[cfg(feature = "cpu-mips")]
    table.insert(crate::cpu::mips::schema());
    #[cfg(feature = "cpu-xtensa")]
    table.insert(crate::cpu::xtensa::schema());
    #[cfg(feature = "cpu-sh4a")]
    table.insert(crate::cpu::sh4a::schema());
    #[cfg(feature = "cpu-riscv")]
    table.insert(crate::cpu::riscv::schema());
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
    #[cfg(feature = "cpu-x86")]
    for schema in crate::cpu::x86::schemas() {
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
    table
}

/// [`BuildOptions`] wired to this build's classes and bindings.
///
/// The caller adds media and parameter overrides; everything else about "what
/// this binary knows" is already here.
///
/// # Errors
///
/// As [`registry`].
pub fn build_options() -> Result<BuildOptions> {
    Ok(BuildOptions::new()
        .with_classes(classes())
        .with_bindings(bindings()?))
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
    let mut options = build_options()?;
    for (slot, bytes) in media {
        options.realize.media.insert(*slot, *bytes);
    }
    let machine = crate::machine::build(entry.name, entry.source, &registry()?, &options)?;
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
mod tests {
    use super::*;
    use alloc::string::ToString;

    /// One list of the boards rsemu ships firmware for, and it has both ATs.
    ///
    /// The CLI, the C ABI and the browser each kept their own, and the CLI's
    /// was the only one that had `pc-at-smp` in it.
    #[cfg(all(feature = "machine-pc-at-smp", feature = "fw-pcbios"))]
    #[test]
    fn both_ats_take_the_generated_bios_and_nothing_else_does() {
        for name in ["pc-at", "pc-at-smp", "boards/pc-at-smp.machine"] {
            assert!(has_generated_bios(name), "{name}");
        }
        for name in ["q35", "apple1", "pc-at-smp-copy", "", "pc-at.machine.bak"] {
            assert!(!has_generated_bios(name), "{name}");
            assert!(generated_bios(name, name, "").is_none(), "{name}");
        }
        let entry = machine("pc-at-smp").expect("in this build");
        assert!(entry.media.contains(&GENERATED_BIOS_SLOT));
        let image = generated_bios(entry.name, entry.name, entry.source).expect("an image");
        // Assembled for *this* board: the uniprocessor image is a different
        // ROM, because the tables in it say how many processors there are.
        assert_ne!(image, crate::fw::pcbios::image());
        // And a description the firmware cannot read still gets one.
        assert_eq!(
            generated_bios("pc-at", "pc-at", "not a machine"),
            Some(crate::fw::pcbios::image())
        );
    }

    #[test]
    fn the_registry_and_the_bindings_agree() {
        let reg = registry().expect("no class name collides");
        let bound = bindings().expect("no binding collides");
        // A class with a binding but no registry entry is invisible to
        // `rsemu devices` and to the validator, which is exactly the drift
        // the registry-is-the-table-of-record rule exists to prevent.
        for class in bound.classes() {
            assert!(
                reg.get(class).is_some(),
                "`{class}` is bound but not registered"
            );
        }
        assert!(reg.get("ram").is_some(), "the language's own class");
    }

    #[test]
    fn no_summary_has_a_gap_in_it() {
        // `rsemu machines` prints these verbatim. One of them was a string
        // literal continued over a line without its backslash, so the next
        // line's indentation was printed in the middle of the sentence.
        for entry in machines() {
            assert!(
                !entry.summary.contains("  ") && entry.summary.trim() == entry.summary,
                "{}: {:?}",
                entry.name,
                entry.summary
            );
        }
    }

    #[test]
    fn every_shipped_machine_realizes() {
        // The catalog's whole claim. A machine file that no longer parses, or
        // names a class this build dropped, fails here rather than in front of
        // a user.
        for entry in machines() {
            let media: Vec<(&str, &[u8])> = entry
                .media
                .iter()
                .map(|slot| (*slot, fixture(entry.name, slot)))
                .collect();
            match build_catalog(entry.name, &media) {
                Ok(machine) => assert_eq!(machine.name(), entry.name),
                Err(e) => panic!("{}: {e}", entry.name),
            }
        }
    }

    /// A board whose cores ask to be coupled is refused rather than run
    /// uncoupled in a threading mode that cannot couple them.
    #[cfg(feature = "machine-rp2350a")]
    #[test]
    fn a_coupled_board_refuses_parallel_threading() {
        let entry = machine("rp2350a").expect("shipped");
        let mut options = build_options().unwrap();
        for slot in entry.media {
            options
                .realize
                .media
                .insert(*slot, fixture(entry.name, slot));
        }
        options.realize.threading = Some(crate::core::sched::ThreadingMode::Parallel);
        let err = crate::machine::build(entry.name, entry.source, &registry().unwrap(), &options)
            .expect_err("parallel threading cannot couple the cores");
        assert!(err.to_string().contains("interleave"), "{err}");
    }

    /// Which chunks two snapshots of the same machine disagree about.
    fn differing_chunks(a: &[u8], b: &[u8]) -> Vec<String> {
        use crate::core::state::StateReader;
        let (ra, rb) = (
            StateReader::new(a).expect("a parses"),
            StateReader::new(b).expect("b parses"),
        );
        let mut out = Vec::new();
        for info in ra.chunks() {
            let (_, _, da) = ra.load_raw(info.path).expect("present");
            let Ok((_, _, db)) = rb.load_raw(info.path) else {
                out.push(alloc::format!("{} missing", info.path));
                continue;
            };
            if da != db {
                let at = da
                    .iter()
                    .zip(db)
                    .position(|(x, y)| x != y)
                    .unwrap_or_else(|| da.len().min(db.len()));
                out.push(alloc::format!(
                    "{} [{}] {}/{} bytes, differ from offset {at}",
                    info.path,
                    info.class,
                    da.len(),
                    db.len()
                ));
            }
        }
        out
    }

    /// Boards whose snapshot does not survive a restore, and why.
    ///
    /// A known-failures ledger that only ever shrinks (`CLAUDE.md`). An entry
    /// here is a defect that has been located, not a board that is excused.
    ///
    /// **Empty, and it got there by shrinking.** Its last entry was
    /// `spi-flash`: `flash.spinor` saved its command decoder and its array but
    /// not the bit-level shifter inside the `SlavePins` it holds, so a snapshot
    /// taken part way through a word restored a part whose shifter was at
    /// power-on and the guest diverged. The fix is `flash.spinor` v2, which
    /// appends the seven shifter fields `stm32.spi` on the other end of the bus
    /// was already saving, plus the v1 -> v2 step in `machine::migrate`.
    const RESUME_KNOWN_FAILURES: &[(&str, &str)] = &[];

    /// A smaller board, where the description offers the knob.
    ///
    /// [`Machine::save`](crate::machine::Machine::save) walks every byte of RAM
    /// and this test takes four snapshots of each board, so `arm64-virt`'s
    /// default half-gigabyte is two gigabytes of copying for a guest whose
    /// whole program is four instructions. `tests/workload` sizes `riscv-virt`
    /// down for the same reason and says the same thing about why.
    fn small_memory(source: &str) -> Vec<(String, String)> {
        /// The cap. Big enough for every fixture program in this file and for
        /// the firmware `machines/pc-at.machine` and `machines/q35*.machine`
        /// post with; small enough that a snapshot of it is cheap.
        const CAP: u64 = 16 * 1024 * 1024;
        ["ram", "extmem"]
            .iter()
            .filter(|p| declared_size(source, p).is_some_and(|n| n > CAP))
            .map(|p| ((*p).to_string(), String::from("16M")))
            .collect()
    }

    /// The size a description gives a `param`, in bytes.
    ///
    /// Deliberately a *cap* rather than a setting: `machines/apple1.machine`
    /// says `param ram = 4K` and handing it 16 MiB does not fit in a 16-bit
    /// bus, so a blanket override turns a memory saving into a build failure.
    fn declared_size(source: &str, param: &str) -> Option<u64> {
        let token = source
            .split(&alloc::format!("param {param} = "))
            .nth(1)?
            .split_whitespace()
            .next()?;
        let (digits, unit) = match token.as_bytes().last()? {
            b'K' | b'k' => (&token[..token.len() - 1], 1024),
            b'M' | b'm' => (&token[..token.len() - 1], 1024 * 1024),
            b'G' | b'g' => (&token[..token.len() - 1], 1024 * 1024 * 1024),
            _ => (token, 1),
        };
        digits.parse::<u64>().ok().map(|n| n * unit)
    }

    /// Every board this build ships, snapshotted mid-run and resumed on a board
    /// that has only ever been reset.
    ///
    /// The claim `ROADMAP.md` §4.5 makes and that no other test makes for more
    /// than a handful of boards: a snapshot is a *complete* description of the
    /// machine. Restoring and re-saving proves only that `save` is a function
    /// of the fields `save` writes, which is a tautology — running afterwards
    /// is what finds a field it never wrote. `tests/frame_hash.rs` has the same
    /// shape for the five workload boards and `tests/smp_snapshot.rs` for the
    /// four two-processor ones; this is all of them.
    ///
    /// # The span is two milliseconds and that cuts both ways
    ///
    /// Breadth is bought with brevity: every board, four snapshots each, in a
    /// unit test. But a snapshot only catches state that is *interesting at the
    /// instant it is taken*, and 2 ms is early. `tests/crosshost_snapshot.rs`
    /// runs this same shape over eleven of these boards at 20 ms and found a
    /// defect this misses — `apu.nes` does not save `Core::irq_out`, so a
    /// pending frame interrupt is lost across a restore, and the NTSC frame
    /// counter's first IRQ is about 16.7 ms in, which is 15 ms after this test
    /// has stopped looking. Widening the span here would be a fair change and
    /// it is not free: it lengthens every board's run, and the ledger below
    /// would stop being empty. Read the empty ledger as "nothing fails in the
    /// first two milliseconds", which is a real statement and a smaller one
    /// than it looks.
    #[test]
    fn every_shipped_machine_resumes_from_its_own_snapshot() {
        use crate::core::clock::GlobalTime;
        const SPAN: GlobalTime = GlobalTime::from_nanos(2_000_000);
        let mut report: Vec<String> = Vec::new();
        for entry in machines() {
            let params = small_memory(entry.source);
            let build = || {
                let mut options = build_options().expect("this build's classes");
                for slot in entry.media {
                    options
                        .realize
                        .media
                        .insert(*slot, fixture(entry.name, slot));
                }
                options.resolve.params.extend(params.iter().cloned());
                let registry = registry().expect("a registry");
                crate::machine::build(entry.name, entry.source, &registry, &options)
                    .unwrap_or_else(|e| panic!("{}: {e}", entry.name))
            };
            let (mut a, mut b) = (build(), build());
            a.run_for(SPAN).expect("it runs");
            let saved = a.save().expect("it snapshots");
            b.load(&saved).expect("a reset board takes the snapshot");
            let again = b.save().expect("and snapshots again");
            if saved != again {
                report.push(alloc::format!(
                    "{}: restore does not re-save: {:?}",
                    entry.name,
                    differing_chunks(&saved, &again)
                ));
            }
            a.run_for(SPAN).expect("the original runs on");
            b.run_for(SPAN).expect("the restored one runs on");
            let (after_a, after_b) = (a.save().expect("a saves"), b.save().expect("b saves"));
            if after_a != after_b {
                report.push(alloc::format!(
                    "{}: diverged after the restore: {:?}",
                    entry.name,
                    differing_chunks(&after_a, &after_b)
                ));
            }
        }

        // Split the report against the ledger, both ways: an unexpected failure
        // is a regression, and an expected one that stopped happening is an
        // entry somebody forgot to delete.
        let known: Vec<&str> = RESUME_KNOWN_FAILURES.iter().map(|(n, _)| *n).collect();
        let failed: Vec<&str> = report
            .iter()
            .map(|line| line.split(':').next().unwrap_or(""))
            .collect();
        let unexpected: Vec<&String> = report
            .iter()
            .filter(|line| !known.contains(&line.split(':').next().unwrap_or("")))
            .collect();
        assert!(
            unexpected.is_empty(),
            "a board stopped resuming from its own snapshot: {unexpected:#?}"
        );
        for (name, why) in RESUME_KNOWN_FAILURES {
            if !machines().iter().any(|m| m.name == *name) {
                continue; // not in this build's feature set
            }
            assert!(
                failed.contains(name),
                "`{name}` is in the known-failures ledger and now resumes \
                 correctly. Delete its entry — the ledger only shrinks. It said: {why}"
            );
        }
    }

    #[test]
    fn an_unknown_machine_lists_what_there_is() {
        let e = build_catalog("megadrive", &[])
            .expect_err("no megadrive")
            .to_string();
        assert!(e.contains("megadrive"), "{e}");
    }

    /// The CPU's architectural state, read back out of a snapshot.
    ///
    /// There is no route from a `dyn Device` to a `Mos6502` — `core::device`
    /// keeps `Any` out of the supertrait chain deliberately — so the way to
    /// see a core's registers from outside is the surface §4.5 already
    /// promises: its snapshot chunk. Reading it here doubles as a check that
    /// the chunk really is the architectural state, and it pins the layout to
    /// the class version so a bump cannot silently change what this decodes.
    // Gated on the *core*, but every caller is gated on a machine, so a build
    // with `cpu-mos6502` and no board leaves these unused. Enumerating the
    // boards in a `cfg` here would go stale the next time one lands, which is
    // the same rot the feature sweep itself had.
    #[cfg(feature = "cpu-mos6502")]
    #[allow(dead_code)]
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct CpuState {
        a: u8,
        x: u8,
        y: u8,
        s: u8,
        p: u8,
        pc: u16,
        cycles: u64,
        halted: bool,
        reset_pending: bool,
        faults: u64,
        last_fault: u16,
    }

    #[cfg(feature = "cpu-mos6502")]
    #[allow(dead_code)]
    fn cpu_state(machine: &Machine, path: &str) -> CpuState {
        use crate::core::state::{Migrations, Source, StateReader};
        let class = &crate::cpu::mos6502::CLASS;
        let bytes = machine.save().expect("a machine saves");
        let reader = StateReader::new(&bytes).expect("well formed");
        let chunk = reader
            .load(path, class.name, class.version, &Migrations::new())
            .expect("a chunk per device, keyed by instance path");
        let mut r = chunk.reader();
        let mut byte = || r.read_u8().expect("the chunk is not truncated");
        let (a, x, y, s, p) = (byte(), byte(), byte(), byte(), byte());
        let pc = r.read_u16().expect("pc");
        let cycles = r.read_u64().expect("cycles");
        let halted = r.read_bool().expect("halted");
        let reset_pending = r.read_bool().expect("reset_pending");
        let _pending_interrupt = r.read_u8().expect("pending");
        let _open_bus = r.read_u8().expect("open bus");
        let faults = r.read_u64().expect("faults");
        let last_fault = r.read_u16().expect("last fault");
        CpuState {
            a,
            x,
            y,
            s,
            p,
            pc,
            cycles,
            halted,
            reset_pending,
            faults,
            last_fault,
        }
    }

    /// One CPU-visible byte, read the way a debugger would.
    #[cfg(feature = "machine-nes")]
    fn peek(machine: &Machine, addr: u64) -> u8 {
        use crate::core::space::MemAttrs;
        use crate::core::value::Width;
        machine
            .space("cpubus")
            .expect("cpubus")
            .read(addr, Width::U8, MemAttrs::DEBUG)
            .expect("open bus answers everything") as u8
    }

    /// The reset vector is fetched from the cartridge and executed from.
    ///
    /// No corpus and no environment variable: the fixture is a generated NROM
    /// image whose vector points at `$C000` and whose only instruction is
    /// `JMP $C000`, so the CPU's program counter after any amount of running
    /// is exactly one known number. That makes this the test that fails when
    /// the memory map, the vector fetch or the scheduler wiring breaks —
    /// [`a_real_cartridge_boots_and_executes`] then says how far real software
    /// gets.
    ///
    /// [`a_real_cartridge_boots_and_executes`]: self::tests::a_real_cartridge_boots_and_executes
    #[cfg(feature = "machine-nes")]
    #[test]
    fn the_reset_vector_is_fetched_and_executed() {
        let mut machine =
            build_catalog("nes-ntsc", &[("cart", MINIMAL_NROM)]).expect("a minimal cart");

        // NROM-128: 16 KiB of PRG answers at $8000 *and* at $C000, because A14
        // is not connected. Both windows must show the same byte.
        assert_eq!(peek(&machine, 0xfffc), 0x00);
        assert_eq!(peek(&machine, 0xfffd), 0xc0);
        assert_eq!(peek(&machine, 0x8000), 0x4c, "JMP at the low window");
        assert_eq!(peek(&machine, 0xc000), 0x4c, "and at the high one");

        let before = cpu_state(&machine, "cpu");
        assert!(before.reset_pending);

        machine
            .run_for(crate::core::clock::GlobalTime::from_nanos(100_000))
            .expect("runs");

        let after = cpu_state(&machine, "cpu");
        assert!(!after.reset_pending, "the reset sequence ran");
        assert_eq!(
            after.pc, 0xc000,
            "the cpu is not executing the reset vector's target"
        );
        // The reset sequence pushes nothing but decrements S three times, from
        // the power-on 0 — so $FD, and it sets I.
        assert_eq!(after.s, 0xfd);
        assert_ne!(after.p & crate::cpu::mos6502::flags::I, 0);
        assert!(after.cycles >= 7 + 3, "reset plus at least one JMP");
        assert_eq!(after.faults, 0, "every access is answered");

        // 2 KiB of work RAM answers four times over $0000-$1FFF, which is the
        // one thing in this machine the cartridge does not provide.
        machine
            .space("cpubus")
            .expect("cpubus")
            .write(
                0x0003,
                crate::core::value::Width::U8,
                0xa5,
                crate::core::space::MemAttrs::DEFAULT,
            )
            .expect("wram is writable");
        for base in [0x0000u64, 0x0800, 0x1000, 0x1800] {
            assert_eq!(peek(&machine, base + 3), 0xa5, "mirror at {base:#06x}");
        }
    }

    /// A machine built from a `.machine` file snapshots and restores.
    #[cfg(feature = "machine-nes")]
    #[test]
    fn a_running_nes_round_trips_through_a_snapshot() {
        let mut machine =
            build_catalog("nes-ntsc", &[("cart", MINIMAL_NROM)]).expect("a minimal cart");
        machine
            .run_for(crate::core::clock::GlobalTime::from_nanos(100_000))
            .expect("runs");
        let saved = machine.save().expect("saves");
        let hash = machine.state_hash().expect("hashes");

        // Into a second machine built from the same description, which is the
        // case that matters: a save state is loaded by a fresh process.
        let mut restored =
            build_catalog("nes-ntsc", &[("cart", MINIMAL_NROM)]).expect("a minimal cart");
        assert_ne!(restored.state_hash().expect("hashes"), hash);
        restored.load(&saved).expect("loads");
        assert_eq!(restored.state_hash().expect("hashes"), hash);
        assert_eq!(cpu_state(&restored, "cpu"), cpu_state(&machine, "cpu"));

        // And it keeps running identically from there — the point of a
        // deterministic snapshot, and what the cycle debt is carried for.
        let span = crate::core::clock::GlobalTime::from_nanos(1_000_000);
        machine.run_for(span).expect("runs");
        restored.run_for(span).expect("runs");
        assert_eq!(
            restored.state_hash().expect("hashes"),
            machine.state_hash().expect("hashes")
        );
    }

    /// A whole NES boots from a real cartridge and retires instructions.
    ///
    /// The phase-3 milestone in one test: a `.machine` file, a real ROM bound
    /// to a media slot, a realized machine, and a 6502 fetching its reset
    /// vector out of PRG ROM and executing from it — through the scheduler,
    /// the address space and the region tree, with no hand-wiring anywhere.
    ///
    /// Gated on `RSEMU_NES_TEST_ROM`, like every other corpus (`CLAUDE.md`):
    /// point it at an iNES image. AccuracyCoin is the one this was written
    /// against — MIT, © 2025 Chris Siebert — but any NROM cartridge works.
    /// Without the variable the test passes trivially, so `cargo test` offline
    /// stays green.
    #[cfg(all(feature = "machine-nes", feature = "std"))]
    #[test]
    fn a_real_cartridge_boots_and_executes() {
        let Ok(path) = std::env::var("RSEMU_NES_TEST_ROM") else {
            println!("SKIP: set RSEMU_NES_TEST_ROM to an iNES image to run this");
            return;
        };
        let image = std::fs::read(&path).expect("RSEMU_NES_TEST_ROM is readable");
        let mut machine = match build_catalog("nes-ntsc", &[("cart", &image)]) {
            Ok(m) => m,
            Err(e) => panic!("{path}: {e}"),
        };

        // The machine came up cold, so the CPU owes a reset sequence and has
        // not fetched anything yet.
        let before = cpu_state(&machine, "cpu");
        assert!(before.reset_pending, "a cold machine owes a reset");
        assert_eq!(before.cycles, 0);

        // The reset vector, as the cartridge holds it. `$FFFC` is inside PRG
        // ROM, so this already proves the cart is mapped where the file says.
        let vector = u16::from(peek(&machine, 0xfffc)) | (u16::from(peek(&machine, 0xfffd)) << 8);
        assert!(
            vector >= 0x8000,
            "a reset vector of {vector:#06x} is not in cartridge space; is the ROM mapped?"
        );

        // A frame's worth of virtual time. Deterministic: the same span always
        // retires the same number of cycles, whatever the host is doing.
        let frame = crate::core::clock::GlobalTime::from_nanos(16_639_267);
        machine.run_for(frame).expect("the machine runs");

        let after = cpu_state(&machine, "cpu");
        let domain = machine
            .device("cpu")
            .and_then(crate::machine::machine::DeviceEntry::domain)
            .expect("the cpu has a clock domain");
        let ticks = machine.clocks().ticks(domain).expect("a tick count");

        println!(
            "nes-ntsc + {path}:\n  \
             reset vector ${vector:04x}\n  \
             {} cpu cycles in one frame ({ticks} domain ticks)\n  \
             {}\n  \
             {} refused access(es){}",
            after.cycles,
            regs_line(&after),
            after.faults,
            if after.faults == 0 {
                ""
            } else {
                " — the memory map has a hole the open-bus policy did not cover"
            },
        );

        assert!(!after.reset_pending, "the reset sequence must have run");
        assert!(
            after.cycles > 20_000,
            "only {} cycles in a frame; the cpu is not running",
            after.cycles
        );
        // The scheduler must not have been overrun or starved: one NTSC frame
        // is 29780.5 CPU cycles, and the debt mechanism keeps the core's own
        // count within one instruction of its domain's.
        assert!(
            after.cycles.abs_diff(ticks) <= 7,
            "cpu counted {} cycles but its domain advanced {ticks}",
            after.cycles
        );
        assert!(
            !after.halted,
            "a JAM opcode froze the core at ${:04x}",
            after.pc
        );
        // Every access is answered: RAM, the cartridge, or the open bus the
        // real console has. A refusal means the address space itself said no.
        assert_eq!(
            after.faults, 0,
            "bus fault at ${:04x} after {} cycles",
            after.last_fault, after.cycles
        );

        // -- and now the part the PPU makes possible -----------------------
        //
        // Two seconds of virtual time is far more than any NES ROM's init
        // needs: AccuracyCoin runs its whole first page of CPU tests and draws
        // its menu well inside one.
        for _ in 0..120 {
            machine.run_for(frame).expect("the machine runs");
        }
        let after = cpu_state(&machine, "cpu");
        let ppu_domain = machine
            .device("ppu")
            .and_then(crate::machine::machine::DeviceEntry::domain)
            .expect("the ppu has a clock domain");
        let dots = machine.clocks().ticks(ppu_domain).expect("a dot count");
        let ticks = machine.clocks().ticks(domain).expect("a tick count");
        println!(
            "  after 121 frames: {} PPU dots, {}\n  \
             {} tiles written to the first nametable",
            dots,
            regs_line(&after),
            nametable_tiles(&machine)
        );

        // Exactly three dots per CPU cycle, forever, by construction: both
        // counters descend from one crystal (`ROADMAP.md` §4.2). If this ever
        // drifts the split-screen effects in half the NES library break.
        assert_eq!(dots, ticks * 3, "the dot clock is not three times the CPU");
        assert_eq!(after.faults, 0, "bus fault at ${:04x}", after.last_fault);
        assert!(
            !after.halted,
            "a JAM opcode froze the core at ${:04x}",
            after.pc
        );

        // The ROM has finished its init, run its tests and drawn a screen.
        // Reaching this needs `$2002` to report vblank at the dot it is read
        // on, `$2006`/`$2007` to reach the nametables through the PPU's own
        // bus, and the NMI to arrive: an unadvanced PPU parks the wait loop at
        // the top of the reset path with a blank screen behind it.
        let tiles = nametable_tiles(&machine);
        assert!(
            tiles > 64,
            "only {tiles} non-blank tiles in the first nametable; the ROM never \
             drew anything"
        );
    }

    /// How many of the first nametable's 960 tiles are not the blank one.
    ///
    /// Read through the PPU's own address space with debug attributes, so
    /// counting them disturbs nothing.
    #[cfg(all(feature = "machine-nes", feature = "std"))]
    fn nametable_tiles(machine: &Machine) -> usize {
        use crate::core::space::MemAttrs;
        use crate::core::value::Width;
        let space = machine.space("ppubus").expect("ppubus");
        (0..960u64)
            .filter(|i| {
                let tile = space
                    .read(0x2000 + i, Width::U8, MemAttrs::DEBUG)
                    .unwrap_or(0);
                // `$24` is the blank tile in most ASCII-ish NES tile sets, and
                // `$00` is an unwritten nametable.
                tile != 0x24 && tile != 0x00
            })
            .count()
    }

    #[cfg(feature = "cpu-mos6502")]
    #[allow(dead_code)]
    fn regs_line(s: &CpuState) -> alloc::string::String {
        alloc::format!(
            "A:{:02x} X:{:02x} Y:{:02x} P:{:02x} SP:{:02x} PC:{:04x}",
            s.a,
            s.x,
            s.y,
            s.p,
            s.s,
            s.pc
        )
    }

    /// The whole point of the exercise: vblank is reported and the NMI fires.
    ///
    /// No corpus and no environment variable — the cartridge is generated here,
    /// so this runs on every `cargo test` and is the regression gate for
    /// sync-on-access end to end (`ROADMAP.md` §4.2). It proves three separate
    /// things, and each of them was broken before the PPU could declare itself
    /// lazily advanced:
    ///
    /// 1. **`$2002` reports vblank.** The ROM does what every NES game's init
    ///    does — polls `$2002` until bit 7 goes high, twice. With an unadvanced
    ///    PPU that loop never ends; with an unmapped one it falls straight
    ///    through on open bus, which looks like success and is not.
    /// 2. **The chip advances with nobody looking at it.** After enabling the
    ///    NMI the ROM sits in `JMP *` and touches no PPU register ever again.
    ///    Sync-on-access alone would leave it there forever.
    /// 3. **The NMI lands once per frame.** Not twice, which is what a level
    ///    re-announced at every catch-up boundary would produce, and not never.
    #[cfg(feature = "machine-nes")]
    #[test]
    fn vblank_is_reported_and_the_nmi_fires_once_a_frame() {
        let image = nmi_rom();
        let mut machine = build_catalog("nes-ntsc", &[("cart", &image)]).expect("a cart");
        // Six frames of virtual time. The first is spent in the warm-up
        // lockout, so `$2000` is only accepted from the second.
        let frame = crate::core::clock::GlobalTime::from_nanos(16_639_267);
        for _ in 0..6 {
            machine.run_for(frame).expect("runs");
        }

        assert_eq!(
            peek(&machine, 0x0001),
            1,
            "the vblank wait loop never ended"
        );
        let nmis = peek(&machine, 0x0000);
        // Frame 0 is the lockout, and the two `$2002` wait loops each cost a
        // frame — a poll that lands on the dot the flag would be set on reads
        // it clear and suppresses the set for that whole frame, which is the
        // hardware behaviour the vblank tests exist to pin. So three are
        // certain and six are the ceiling; what the assertion is really about
        // is that the count is neither zero nor doubled.
        assert!(
            (3..=6).contains(&nmis),
            "{nmis} NMIs in six frames; one per vblank is the answer"
        );

        // Another three frames: exactly three more.
        for _ in 0..3 {
            machine.run_for(frame).expect("runs");
        }
        assert_eq!(peek(&machine, 0x0000), nmis + 3);
    }

    /// A debug access advances nothing (`ROADMAP.md` §15, invariant 5).
    ///
    /// The catch-up hook sits at the top of the PPU's own `MemOps::read`, which
    /// is exactly where it would be easiest to move the chip's clock on a
    /// monitor read. It must not.
    #[cfg(all(feature = "machine-nes", feature = "dev-nes-ppu"))]
    #[test]
    fn a_debug_read_of_2002_advances_no_clock() {
        use crate::core::space::MemAttrs;
        use crate::core::value::Width;

        let mut machine = build_catalog("nes-ntsc", &[("cart", MINIMAL_NROM)]).expect("a cart");
        machine
            .run_for(crate::core::clock::GlobalTime::from_nanos(1_000_000))
            .expect("runs");
        // Catch-up did happen: the chip is standing exactly on its domain's
        // tick. Without that this test would pass vacuously.
        let domain = machine
            .device("ppu")
            .and_then(crate::machine::machine::DeviceEntry::domain)
            .expect("the ppu has a clock domain");
        let before = ppu_dots(&machine);
        assert_eq!(before, machine.clocks().ticks(domain).expect("ticks"));
        assert!(before > 0);

        for _ in 0..64 {
            let _ = peek(&machine, 0x2002);
        }
        assert_eq!(
            ppu_dots(&machine),
            before,
            "a debug read moved the dot clock"
        );

        // A debug *write* to a port with side effects is refused outright,
        // which is the same invariant seen from the other side.
        assert!(
            machine
                .space("cpubus")
                .expect("cpubus")
                .write(0x2000, Width::U8, 0x80, MemAttrs::DEBUG)
                .is_err()
        );
        assert_eq!(ppu_dots(&machine), before);
    }

    /// The PPU's dot counter, out of its snapshot chunk.
    #[cfg(all(feature = "machine-nes", feature = "dev-nes-ppu"))]
    fn ppu_dots(machine: &Machine) -> u64 {
        use crate::core::state::{Migrations, Source, StateReader};
        let class = &crate::dev::ppu::NES_PPU_CLASS;
        let bytes = machine.save().expect("a machine saves");
        let reader = StateReader::new(&bytes).expect("well formed");
        let chunk = reader
            .load("ppu", class.name, class.version, &Migrations::new())
            .expect("a chunk per device");
        chunk.reader().read_u64().expect("dots come first")
    }

    /// A cartridge whose init waits for two vblanks, enables the NMI and then
    /// does nothing at all — the shape of every NES game's reset path.
    ///
    /// `$00` counts NMIs and `$01` counts completions of the wait loop.
    #[cfg(feature = "machine-nes")]
    fn nmi_rom() -> alloc::vec::Vec<u8> {
        let mut image = alloc::vec![0u8; 16 + 16384 + 8192];
        image[..4].copy_from_slice(b"NES\x1a");
        image[4] = 1; // 16 KiB of PRG, which answers at $8000 and at $C000
        image[5] = 1; // 8 KiB of CHR
        let prg = &mut image[16..16 + 16384];
        let code: &[u8] = &[
            0x78, // $C000  SEI
            0xad, 0x02, 0x20, // $C001  LDA $2002   reset the address latch
            0xad, 0x02, 0x20, // $C004  LDA $2002
            0x10, 0xfb, //       $C007  BPL $C004   wait for vblank
            0xad, 0x02, 0x20, // $C009  LDA $2002
            0x10, 0xfb, //       $C00C  BPL $C009   and again
            0xee, 0x01, 0x00, // $C00E  INC $0001   the wait loop ended
            0xa9, 0x80, //       $C011  LDA #$80
            0x8d, 0x00, 0x20, // $C013  STA $2000   enable the NMI
            0x4c, 0x16, 0xc0, // $C016  JMP $C016   and never look again
        ];
        prg[..code.len()].copy_from_slice(code);
        // The handler, at $C020: count it and return. It deliberately does not
        // read $2002 — the request stays asserted for the whole of vblank, and
        // the CPU's edge latch is what must keep that from firing twice.
        prg[0x20..0x23].copy_from_slice(&[0xe6, 0x00, 0x40]); // INC $00 ; RTI
        // NMI $C020, RESET $C000, IRQ $C020.
        prg[0x3ffa..0x4000].copy_from_slice(&[0x20, 0xc0, 0x00, 0xc0, 0x20, 0xc0]);
        image
    }

    /// Something plausible to bind to a media slot, so the catalog can be
    /// realized without a corpus.
    fn fixture(machine: &str, slot: &str) -> &'static [u8] {
        match (machine, slot) {
            // Three machines take a slot called `cart` and they are not the
            // same kind of cartridge at all, which is why this is keyed by both.
            #[cfg(feature = "machine-gameboy")]
            ("gameboy", "cart") => minimal_gb(),
            // Four bytes are a whole LoROM image: they mirror through every
            // bank, so the reset vector at $00FFFC reads bytes 0-1 ($8002)
            // and $8002 holds `BRA -2`. `tests/snes_board.rs` has the
            // programs that do something.
            #[cfg(feature = "machine-snes")]
            ("snes-ntsc" | "snes-pal", "cart") => &[0x02, 0x80, 0x80, 0xFE],
            (_, "cart") => MINIMAL_NROM,
            // Each board's default monitor: rsemu's own, committed precisely so
            // that this needs no download and no licence question. The two are
            // different sizes — a 256-byte PROM socket against a 32 KiB EEPROM
            // — so the slot name alone does not decide it.
            #[cfg(feature = "machine-apple1")]
            ("apple1", "rom") => crate::dev::apple1::RSMON,
            #[cfg(feature = "machine-beneater")]
            ("beneater-6502", "rom") => crate::dev::wdc::RSMON_IMAGE,
            // A firmware image that fits in eight bytes: `wfi` then a branch
            // back to it, so the catalog's "every shipped machine realizes"
            // check needs no download and no toolchain. `dev::riscv::tests`
            // supplies the programs that actually do something.
            #[cfg(feature = "machine-riscv-virt")]
            ("riscv-virt" | "riscv-virt-smp", "firmware") => {
                &[0x73, 0x00, 0x50, 0x10, 0x6f, 0xf0, 0xdf, 0xff]
            }
            // Both NOR banks come up erased when nothing is put in them, which
            // is a board with blank parts soldered on — the state a factory
            // ships and the state a UEFI build initialises for itself.
            #[cfg(feature = "machine-riscv-virt")]
            ("riscv-virt" | "riscv-virt-smp", "flash0" | "flash1") => &[],
            // No ramdisk, which is what a bare-metal or disk-rooted boot has.
            // The `initrd` loader writes nothing for an empty image and the
            // boot ROM leaves `/chosen` without the two `linux,initrd-*`
            // properties, so a machine with this slot unbound is the machine
            // that existed before the slot did.
            #[cfg(feature = "machine-riscv-virt")]
            ("riscv-virt" | "riscv-virt-smp", "initrd") => &[],
            // And no disk image, which leaves the `size` in the machine file
            // to supply a blank one — a board with an unwritten disk in it.
            #[cfg(feature = "machine-riscv-virt")]
            ("riscv-virt" | "riscv-virt-smp", "disk") => &[],
            // The board's own demo: it configures the panel over SPI, paints a
            // gradient and enables the scanout engine. Assembled at compile
            // time by `dev::lcd::demo`, so it needs no toolchain either.
            #[cfg(feature = "machine-spi-panel")]
            ("spi-panel", "firmware") => crate::dev::lcd::demo::PANEL_DEMO,
            #[cfg(feature = "machine-spi-flash")]
            ("spi-flash", "firmware") => crate::dev::stm32::demo::SPI_FLASH_DEMO,
            // `B .` — the A64 branch-to-self, which is the whole four-byte
            // program needed to prove the board realizes and the core fetches.
            // `tests/a64_mini_board.rs` supplies the one that does something.
            #[cfg(feature = "machine-a64-mini")]
            ("a64-mini", "firmware") => &[0x00, 0x00, 0x00, 0x14],
            // `B .` — the ARM branch-to-self, which is the whole four-byte
            // program needed to prove the board realizes and the core fetches.
            // `tests/arm926_board.rs` supplies the one that does something.
            #[cfg(feature = "machine-arm926")]
            ("arm926", "firmware") => &[0xfe, 0xff, 0xff, 0xea],
            // `B .` loaded at 0x8000 and entered through the hand-off's stub:
            // a Pi with no card and the smallest kernel.img there is.
            // `tests/raspi0_board.rs` has the programs that do something.
            #[cfg(feature = "machine-raspi0")]
            ("raspi0", "kernel") => &[0xfe, 0xff, 0xff, 0xea],
            #[cfg(feature = "machine-seedsigner")]
            ("seedsigner", "kernel") => &[0xfe, 0xff, 0xff, 0xea],
            // A blank flash: the boot finds no app image and leaves the cores
            // at the stand-in ROM's reset vector, which parks. No ROM image,
            // which is the board this repository can ship. `tests/
            // esp32_board.rs` builds the app images that do something.
            #[cfg(feature = "machine-esp32")]
            ("esp32", "flash" | "rom" | "rom-data") => &[],
            #[cfg(feature = "machine-esp32s3")]
            ("esp32s3", "flash" | "rom") => &[],
            // The same `B .` at the reset vector: the real image is a dump of
            // a proprietary NOR, which nothing in this tree may carry.
            #[cfg(feature = "machine-alphard-navi")]
            ("alphard-navi", "flash") => &[0xfe, 0xff, 0xff, 0xea],
            // No KWI: the board boots its flash, which is the case the flash
            // fixture above exercises. `navi::kwiboot`'s own tests build a
            // synthetic KWI; a real one is a proprietary map-card file.
            #[cfg(feature = "machine-alphard-navi")]
            ("alphard-navi", "kwi") => &[],
            // The smallest thing `arm.loader`'s `format = "arm64"` accepts: a
            // 64-byte AArch64 `Image` header whose `code0` branches over it,
            // and `B .` on the far side. A bare `B .` would be *refused* here
            // rather than loaded, which is the point — this board checks the
            // header, and the check is what stops a `vmlinuz` being entered at
            // its gzip magic. `tests/a64_linux.rs` supplies a real kernel,
            // behind `RSEMU_ARM64_KERNEL`.
            #[cfg(feature = "machine-arm64-virt")]
            ("arm64-virt" | "arm64-virt-smp", "kernel") => &[
                0x10, 0x00, 0x00, 0x14, // code0: b .+0x40, over the header
                0x00, 0x00, 0x00, 0x00, // code1
                0, 0, 0, 0, 0, 0, 0, 0, // text_offset: 0, a relocatable kernel
                0x00, 0x10, 0, 0, 0, 0, 0, 0, // image_size: 4 KiB
                0, 0, 0, 0, 0, 0, 0, 0, // flags: little-endian, 4 KiB pages
                0, 0, 0, 0, 0, 0, 0, 0, // res2
                0, 0, 0, 0, 0, 0, 0, 0, // res3
                0, 0, 0, 0, 0, 0, 0, 0, // res4
                0x41, 0x52, 0x4d, 0x64, // magic: "ARM\x64"
                0, 0, 0, 0, // res5
                0x00, 0x00, 0x00, 0x14, // b .
            ],
            // No ramdisk, which is what a bare-metal boot has: the `initrd`
            // loader writes nothing for an empty image and the boot ROM leaves
            // `/chosen` without the two `linux,initrd-*` properties.
            #[cfg(feature = "machine-arm64-virt")]
            ("arm64-virt" | "arm64-virt-smp", "initrd") => &[],
            // And no disk image, which leaves the `size` in the machine file
            // to supply a blank one — a board with an unwritten disk in it.
            #[cfg(feature = "machine-arm64-virt")]
            ("arm64-virt" | "arm64-virt-smp", "disk") => &[],
            // The two words a Cortex-M4 fetches out of reset — an initial
            // stack pointer at the top of SRAM and a reset vector, with bit 0
            // set because there is no ARM state to interwork to — followed by
            // `B .`, the two-byte branch to itself at 0x08. Everything needed
            // to prove the board realizes and the core fetches; the program
            // that does something is in `tests/stm32f407_board.rs`.
            #[cfg(feature = "machine-stm32f407")]
            ("stm32f407", "firmware") => &[
                0x00, 0x00, 0x02, 0x20, // SP = 0x20020000, the top of SRAM2
                0x09, 0x00, 0x00, 0x00, // PC = 0x00000008 | 1
                0xfe, 0xe7, // b .
            ],
            // The F427 boots the same way; its stack is the top of SRAM3.
            // `tests/stm32f427_board.rs` has the programs that do something.
            #[cfg(feature = "machine-stm32f427")]
            ("stm32f427", "firmware") => &[
                0x00, 0x00, 0x03, 0x20, // SP = 0x20030000, the top of SRAM3
                0x09, 0x00, 0x00, 0x00, // PC = 0x00000008 | 1
                0xfe, 0xe7, // b .
            ],
            // The F469's SRAM3 tops out at 0x20050000.
            // `tests/stm32f469_board.rs` has the programs that do something.
            #[cfg(feature = "machine-stm32f469")]
            ("stm32f469", "firmware") => &[
                0x00, 0x00, 0x05, 0x20, // SP = 0x20050000, the top of SRAM3
                0x09, 0x00, 0x00, 0x00, // PC = 0x00000008 | 1
                0xfe, 0xe7, // b .
            ],
            // The same three things for a U5, at the address the core boots
            // through: `VTOR` resets to 0x08000000, where the flash image is
            // loaded, and nothing is mapped at zero. The stack is the top of
            // SRAM1. `tests/stm32u5_board.rs` has the program that does
            // something.
            #[cfg(feature = "machine-stm32u575")]
            ("stm32u575" | "stm32u585", "firmware") => &[
                0x00, 0x00, 0x03, 0x20, // SP = 0x20030000, the top of SRAM1
                0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
                0xfe, 0xe7, // b .
            ],
            // With TrustZone on, the core resets Secure through SECBOOTADD0,
            // the flash's Secure alias, and its stack is SRAM1's Secure alias
            // (every block of which resets Secure and privileged).
            // `tests/stm32u5_trustzone.rs` has the programs that do something.
            #[cfg(feature = "machine-stm32u585-tz")]
            ("stm32u585-tz", "firmware") => &[
                0x00, 0x00, 0x03, 0x30, // SP = 0x30030000, SRAM1's Secure top
                0x09, 0x00, 0x00, 0x0c, // PC = 0x0C000008 | 1
                0xfe, 0xe7, // b .
            ],
            // The same for a WB, which boots through the alias at zero onto
            // flash like an F4; the stack is the top of the smaller part's
            // SRAM1 (32 KiB on a WB35).
            #[cfg(feature = "machine-stm32wb55")]
            ("stm32wb55" | "stm32wb35", "firmware") => &[
                0x00, 0x80, 0x00, 0x20, // SP = 0x20008000
                0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
                0xfe, 0xe7, // b .
            ],
            // And for an L476, which boots through the alias at zero like the
            // WB; the stack is the top of SRAM1's 96 KiB.
            // `tests/stm32l4_board.rs` has the programs that do something.
            // And for an F205, which boots through the alias at zero like an
            // F4; the stack is the top of SRAM2, which abuts SRAM1's 112 KiB.
            // `tests/stm32f205_board.rs` has the programs that do something.
            #[cfg(feature = "machine-stm32f205")]
            ("stm32f205", "firmware") => &[
                0x00, 0x00, 0x02, 0x20, // SP = 0x20020000
                0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
                0xfe, 0xe7, // b .
            ],
            #[cfg(feature = "machine-stm32l476")]
            ("stm32l476", "firmware") => &[
                0x00, 0x80, 0x01, 0x20, // SP = 0x20018000
                0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
                0xfe, 0xe7, // b .
            ],
            // A C011 boots through the alias at zero too; the stack is the
            // top of its 6 KiB of SRAM. `tests/stm32c0_board.rs` has the
            // programs that do something.
            #[cfg(feature = "machine-stm32c011")]
            ("stm32c011", "firmware") => &[
                0x00, 0x18, 0x00, 0x20, // SP = 0x20001800
                0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
                0xfe, 0xe7, // b .
            ],
            // An L496 the same way, its stack at the top of SRAM1's 256 KiB.
            // `tests/stm32l496_board.rs` has the programs that do something.
            #[cfg(feature = "machine-stm32l496")]
            ("stm32l496", "firmware") => &[
                0x00, 0x00, 0x04, 0x20, // SP = 0x20040000
                0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
                0xfe, 0xe7, // b .
            ],
            // And for an H743, which boots through `VTOR` = 0x08000000 like a
            // U5, with the ITCM at zero; the stack is the top of the DTCM.
            // `tests/stm32h743_board.rs` has the programs that do something.
            #[cfg(feature = "machine-stm32h743")]
            ("stm32h743", "firmware") => &[
                0x00, 0x00, 0x02, 0x20, // SP = 0x20020000
                0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
                0xfe, 0xe7, // b .
            ],
            // The H753 is the same board with the crypto blocks;
            // `tests/stm32h753_board.rs` drives them.
            #[cfg(feature = "machine-stm32h753")]
            ("stm32h753", "firmware") => &[
                0x00, 0x00, 0x02, 0x20, // SP = 0x20020000
                0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
                0xfe, 0xe7, // b .
            ],
            // The H747 and H757 boot their M7 through `BOOT_CM7_ADD0` =
            // 0x0800 as the H743 does; `tests/stm32h747_board.rs` drives them.
            #[cfg(feature = "machine-stm32h747")]
            ("stm32h747", "firmware") => &[
                0x00, 0x00, 0x02, 0x20, // SP = 0x20020000
                0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
                0xfe, 0xe7, // b .
            ],
            #[cfg(feature = "machine-stm32h757")]
            ("stm32h757", "firmware") => &[
                0x00, 0x00, 0x02, 0x20, // SP = 0x20020000
                0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
                0xfe, 0xe7, // b .
            ],
            // An L4S5 too, its stack at the top of SRAM1's 192 KiB.
            // `tests/stm32l4s5_board.rs` has the programs that do something.
            #[cfg(feature = "machine-stm32l4s5")]
            ("stm32l4s5", "firmware") => &[
                0x00, 0x00, 0x03, 0x20, // SP = 0x20030000
                0x09, 0x00, 0x00, 0x08, // PC = 0x08000008 | 1
                0xfe, 0xe7, // b .
            ],
            // An nRF52 boots straight from flash at zero; the stack is the
            // top of the 52832's 64 KiB of RAM, which the 52840 has too.
            // `tests/nrf52_board.rs` has the programs that do something.
            #[cfg(any(feature = "machine-nrf52832", feature = "machine-nrf52840"))]
            ("nrf52832" | "nrf52840", "firmware") => &[
                0x00, 0x00, 0x01, 0x20, // SP = 0x20010000
                0x09, 0x00, 0x00, 0x00, // PC = 0x00000008 | 1
                0xfe, 0xe7, // b .
            ],
            // A SAM D51 boots straight from flash at zero; the stack is the
            // top of its 256 KiB of SRAM. `tests/samd51_board.rs` has the
            // programs that do something.
            #[cfg(feature = "machine-samd51j20a")]
            ("samd51j20a" | "bitbox02", "firmware") => &[
                0x00, 0x00, 0x04, 0x20, // SP = 0x20040000
                0x09, 0x00, 0x00, 0x00, // PC = 0x00000008 | 1
                0xfe, 0xe7, // b .
            ],
            // An RP2350 boots a mask ROM at zero. The real one is not ours to
            // ship, so this is a vector table and `b .` standing in for it,
            // and a blank flash. `tests/rp2350_sdk.rs` runs the real ROM.
            #[cfg(feature = "machine-rp2350a")]
            ("rp2350a", "bootrom") => &[
                0x00, 0x20, 0x08, 0x20, // SP = 0x20082000, the top of SRAM
                0x09, 0x00, 0x00, 0x00, // PC = 0x00000008 | 1
                0xfe, 0xe7, // b .
            ],
            #[cfg(feature = "machine-rp2350a")]
            ("rp2350a", "firmware") => &[],
            // The Hazard3 pair resets to 0x7dfc, the last word of the ROM's
            // RISC-V half. With no ROM that is a fetch of nothing, an
            // illegal instruction, and a trap to `mtvec` — more of the same —
            // which is all it takes to prove the board realizes and both
            // harts run. `tests/rp2350_riscv.rs` runs the real ROM.
            #[cfg(feature = "machine-rp2350a-riscv")]
            ("rp2350a-riscv", "bootrom" | "firmware") => &[],
            // A K210 with neither an application nor a flash image: the ROM
            // finds a blank flash and parks both harts, which is enough to
            // prove the board realizes. `tests/k210_board.rs` boots firmware.
            #[cfg(feature = "machine-k210")]
            ("k210" | "k210-soc", "firmware" | "flash") => &[],
            #[cfg(feature = "machine-m5stickv")]
            ("m5stickv", "firmware" | "flash") => &[],
            // `jal x0, 0` — the RV32 jump-to-itself, which is the whole
            // four-byte program needed to prove the board realizes and the hart
            // fetches. `tests/usb_msd.rs` supplies the one that enumerates a
            // disk and moves a sector.
            #[cfg(feature = "machine-usb-mini")]
            ("usb-mini", "firmware") => &[0x6f, 0x00, 0x00, 0x00],
            // No default disk contents, which leaves the `capacity` in the
            // machine file to supply a blank one — exactly as `nvme-mini` and
            // `ahci-mini` get, and a run that means something else says
            // `--drive usb0=disk.img`.
            #[cfg(feature = "machine-usb-mini")]
            ("usb-mini", "usb0") => &[],
            // The same four bytes and the same reasoning for the xHCI board: it
            // realizes and the hart fetches with them, and the driver that
            // enumerates a disk over rings lives in `tests/usb_xhci.rs`.
            #[cfg(feature = "machine-hub-mini")]
            ("hub-mini", "firmware") => &[0x6f, 0x00, 0x00, 0x00],
            #[cfg(feature = "machine-hub-mini")]
            ("hub-mini", "usb0") => &[],
            #[cfg(feature = "machine-xhci-mini")]
            ("xhci-mini", "firmware") => &[0x6f, 0x00, 0x00, 0x00],
            #[cfg(feature = "machine-xhci-mini")]
            ("xhci-mini", "usb0") => &[],
            // `JR -2` — the Z80 branch-to-self, which is the whole two-byte
            // program needed to prove the board realizes and the core fetches.
            // `tests/z80_mini_board.rs` supplies the one that does something.
            #[cfg(feature = "machine-z80-mini")]
            ("z80-mini", "firmware") => &[0x18, 0xfe],
            // The same two bytes, for the same reason: this board realizes and
            // fetches with them, and the driver that actually talks to the
            // NE2000 lives in `tests/ne2000_board.rs`.
            #[cfg(feature = "machine-ne2k-mini")]
            ("ne2k-mini", "firmware") => &[0x18, 0xfe],
            // No default namespace contents, which leaves the `disk` size in
            // the machine file to supply a blank one — a board with an
            // unwritten drive in it, exactly as `riscv-virt` gets.
            #[cfg(feature = "machine-nvme-mini")]
            ("nvme-mini", "nvme0") => &[],
            // The same, and for the same reason: the `disk` size in the machine
            // file supplies a blank drive, and a run that means something else
            // says `--drive sata0=disk.img`.
            #[cfg(feature = "machine-ahci-mini")]
            ("ahci-mini", "sata0") => &[],
            // The two longwords a 68000 fetches out of reset — a stack pointer
            // at the top of the board's RAM and a program counter at $000008 —
            // followed by `BRA .-0`, the two-byte branch to itself. Everything
            // needed to prove the board realizes and the core fetches; the
            // program that does something is in `tests/m68k_mini_board.rs`.
            // `j .` and its delay slot — the MIPS branch to itself, which is
            // two words rather than one because every transfer of control on
            // this architecture drags the instruction after it along. The
            // target field is 0xbfc00000 >> 2, masked to 26 bits; the top four
            // bits of the address come from the delay slot's program counter.
            // Everything needed to prove the board realizes and the core
            // fetches out of kseg1; the program that does something is in
            // `tests/mips_mini_board.rs`.
            #[cfg(feature = "machine-mips-mini")]
            ("mips-mini", "firmware") => &[
                0x00, 0x00, 0xf0, 0x0b, // j 0xbfc00000
                0x00, 0x00, 0x00, 0x00, // nop, in the delay slot
            ],
            // The same three things for the Amiga, out of the `OVL` overlay
            // rather than out of a ROM mapped at zero: at reset the Kickstart
            // socket is what answers at $000000, so the two reset longwords
            // are the first eight bytes of the *ROM image*. The stack pointer
            // is the top of the default 512 KiB of chip RAM.
            // `tests/amiga_a500_board.rs` is where the overlay is made to
            // flip and the custom register space is made to answer.
            // The same three things for a Macintosh, out of the overlay rather
            // than out of a ROM mapped at zero: at reset the ROM socket is
            // what answers at $000000, so the two reset longwords are the
            // first eight bytes of the *ROM image*. The stack pointer is the
            // top of the default 1 MiB of RAM. `tests/mac_plus_board.rs` is
            // where the overlay is made to flip and the VIA made to answer;
            // `tests/mac_plus.rs` boots the user's own ROM.
            #[cfg(feature = "machine-mac-plus")]
            ("mac-plus", "macrom") => &[
                0x00, 0x10, 0x00, 0x00, // SSP = $00100000
                0x00, 0x00, 0x00, 0x08, // PC  = $00000008
                0x60, 0xfe, // BRA .
            ],
            // And the Classic's, whose stack pointer is the top of its default
            // 1 MiB. `tests/mac_classic.rs` assembles the board around it and
            // checks that every chip answers where a real ROM was measured to
            // look for it, then boots the user's own ROM on it.
            #[cfg(feature = "machine-mac-classic")]
            ("mac-classic", "macrom") => &[
                0x00, 0x10, 0x00, 0x00, // SSP = $00100000
                0x00, 0x00, 0x00, 0x08, // PC  = $00000008
                0x60, 0xfe, // BRA .
            ],
            #[cfg(feature = "machine-amiga-a500")]
            ("amiga-a500", "kickstart") => &[
                0x00, 0x08, 0x00, 0x00, // SSP = $00080000
                0x00, 0x00, 0x00, 0x08, // PC  = $00000008
                0x60, 0xfe, // BRA .
            ],
            // The same, on the A600, whose stack pointer is the top of its
            // 1 MiB of chip RAM. `tests/amiga_a600_board.rs` is where Gayle is
            // exercised.
            #[cfg(feature = "machine-amiga-a600")]
            ("amiga-a600", "kickstart") => &[
                0x00, 0x10, 0x00, 0x00, // SSP = $00100000
                0x00, 0x00, 0x00, 0x08, // PC  = $00000008
                0x60, 0xfe, // BRA .
            ],
            // The same, on the A1200, whose stack pointer is the top of its
            // 2 MiB of chip RAM. `tests/amiga_a1200.rs` boots the user's ROM
            // on it; `tests/amiga_alice.rs` drives the chip set without one.
            // The same, on the A3000, whose stack pointer is the top of its
            // 2 MiB of chip RAM. `tests/amiga_a3000_board.rs` drives its SCSI
            // port without a ROM; `tests/amiga_a3000.rs` boots the user's.
            #[cfg(feature = "machine-amiga-a3000")]
            ("amiga-a3000", "kickstart") => &[
                0x00, 0x20, 0x00, 0x00, // SSP = $00200000
                0x00, 0x00, 0x00, 0x08, // PC  = $00000008
                0x60, 0xfe, // BRA .
            ],
            // The same, on the A4000, whose stack pointer is the top of its
            // 2 MiB of chip RAM. `tests/amiga_a4000_board.rs` drives its IDE
            // port without a ROM; `tests/amiga_a4000.rs` boots the user's.
            #[cfg(feature = "machine-amiga-a4000")]
            ("amiga-a4000", "kickstart") => &[
                0x00, 0x20, 0x00, 0x00, // SSP = $00200000
                0x00, 0x00, 0x00, 0x08, // PC  = $00000008
                0x60, 0xfe, // BRA .
            ],
            // And on the A4000T, which is that board with a SCSI I/O processor
            // on it. `tests/amiga_a4000t_board.rs` drives that processor
            // without a ROM; `tests/amiga_a4000t.rs` boots the user's.
            #[cfg(feature = "machine-amiga-a4000t")]
            ("amiga-a4000t", "kickstart") => &[
                0x00, 0x20, 0x00, 0x00, // SSP = $00200000
                0x00, 0x00, 0x00, 0x08, // PC  = $00000008
                0x60, 0xfe, // BRA .
            ],
            #[cfg(feature = "machine-amiga-a1200")]
            ("amiga-a1200", "kickstart") => &[
                0x00, 0x20, 0x00, 0x00, // SSP = $00200000
                0x00, 0x00, 0x00, 0x08, // PC  = $00000008
                0x60, 0xfe, // BRA .
            ],
            // The same, on the CD32, whose 2 MiB of chip RAM is soldered.
            // `tests/amiga_cd32.rs` boots the user's two-part CD32 ROM on it.
            #[cfg(feature = "machine-amiga-cd32")]
            ("amiga-cd32", "kickstart") => &[
                0x00, 0x20, 0x00, 0x00, // SSP = $00200000
                0x00, 0x00, 0x00, 0x08, // PC  = $00000008
                0x60, 0xfe, // BRA .
            ],
            // The same, with the stack at the top of the 500+'s 1 MiB.
            // `tests/amiga_a500plus.rs` runs real programs on it.
            #[cfg(feature = "machine-amiga-a500plus")]
            ("amiga-a500plus", "kickstart") => &[
                0x00, 0x10, 0x00, 0x00, // SSP = $00100000
                0x00, 0x00, 0x00, 0x08, // PC  = $00000008
                0x60, 0xfe, // BRA .
            ],
            #[cfg(feature = "machine-m68k-mini")]
            ("m68k-mini", "firmware") => &[
                0x00, 0x20, 0x00, 0x00, // SSP = $00200000
                0x00, 0x00, 0x00, 0x08, // PC  = $00000008
                0x60, 0xfe, // BRA .
            ],
            // No firmware is shipped for the PC and none ever will be, so what
            // this board gets is the right *shape*: a socket-sized image of
            // zeroes, which realizes and executes open bus. `tests/pc_at_board`
            // is where the board is actually exercised.
            #[cfg(feature = "machine-pc-at")]
            ("pc-at", "bios") => blank(128 * 1024),
            #[cfg(feature = "machine-pc-at")]
            ("pc-at", "vgabios") => blank(32 * 1024),
            #[cfg(feature = "machine-pc-at")]
            ("pc-at", "floppy") => blank(1_474_560),
            // Both IDE bays empty, which is what no bytes bound means: a PC
            // with no hard disk is an ordinary PC, and a drive would cost this
            // test its whole capacity in host memory. `tests/pc_at_ide` is
            // where a populated bay is exercised.
            #[cfg(feature = "machine-pc-at")]
            ("pc-at", "hd0" | "hd1") => &[],
            // And no disc in the CD-ROM drive, which is an open tray rather
            // than an absent drive: the guest finds the drive and is told
            // `MEDIUM NOT PRESENT`. `tests/pc_at_cdrom` puts an ISO in it.
            #[cfg(feature = "machine-pc-at")]
            ("pc-at", "cdrom") => &[],
            // The two-processor board takes the same sockets, for the same
            // reasons: it is `pc-at` with a second processor on it.
            #[cfg(feature = "machine-pc-at-smp")]
            ("pc-at-smp", "bios") => blank(128 * 1024),
            #[cfg(feature = "machine-pc-at-smp")]
            ("pc-at-smp", "vgabios") => blank(32 * 1024),
            #[cfg(feature = "machine-pc-at-smp")]
            ("pc-at-smp", "floppy") => blank(1_474_560),
            #[cfg(feature = "machine-pc-at-smp")]
            ("pc-at-smp", "hd0" | "hd1") => &[],
            #[cfg(feature = "machine-pc-at-smp")]
            ("pc-at-smp", "cdrom") => &[],
            #[cfg(feature = "machine-pc-apic")]
            ("pc-apic", "bios") => blank(128 * 1024),
            // The q35 board's BIOS socket is 64 KiB rather than `pc-at`'s 128,
            // because 0xe0000-0xeffff is where its ACPI tables go.
            #[cfg(feature = "machine-q35")]
            ("q35", "bios") => blank(64 * 1024),
            #[cfg(feature = "machine-q35")]
            ("q35", "vgabios") => blank(32 * 1024),
            #[cfg(feature = "machine-q35")]
            ("q35", "hd0" | "hd1") => &[],
            #[cfg(feature = "machine-q35")]
            ("q35", "cdrom") => &[],
            // No kernel and no ramdisk. An unbound `kernel` slot is a machine
            // with nothing to boot, which the loader treats as nothing to do
            // rather than as an error — so this proves the board realizes
            // without a 12 MiB fixture nobody could commit. `tests/pc64_linux`
            // is where a real one runs, behind `RSEMU_KERNEL`.
            #[cfg(feature = "machine-pc64")]
            ("pc64", "kernel" | "initrd") => &[],
            // The same, and an empty namespace image: the `disk` parameter
            // gives the controller its capacity, so a board with no bytes
            // bound still has a drive on it. `tests/q35_linux` is where a real
            // image goes, behind `RSEMU_DISK`.
            #[cfg(feature = "machine-q35-linux")]
            ("q35-linux", "kernel" | "initrd" | "nvme0") => &[],
            // The two-processor board takes the same three sockets, for the
            // same reasons: it is `q35-linux` with a second processor on it.
            #[cfg(feature = "machine-q35-linux-smp")]
            ("q35-linux-smp", "kernel" | "initrd" | "nvme0") => &[],
            // Two blank NOR banks and an empty namespace. A `flash.cfi` with no
            // image is an erased part, which is a board with the sockets
            // stuffed and nothing programmed into them — so this proves the
            // board realizes without a 2 MiB firmware nobody could commit — and
            // `disk` gives the NVMe controller its capacity with no bytes
            // bound. `tests/q35_uefi` is where a real firmware and a real disk
            // run, behind `RSEMU_OVMF_CODE` and `RSEMU_OVMF_DISK`.
            #[cfg(feature = "machine-q35-uefi")]
            ("q35-uefi", "flash0" | "flash1" | "nvme0") => &[],
            // An empty internal drive, which is what `rsemu run` and the wasm
            // front end bind when nobody names a disk: an A500 at the
            // insert-disk screen. `tests/amiga_adf.rs` puts a disk in it.
            #[cfg(feature = "machine-amiga-a500")]
            ("amiga-a500", "df0") => &[],
            // An empty extended-ROM window, which is the board without one:
            // only AROS brings a second ROM half.
            #[cfg(feature = "machine-amiga-a500")]
            ("amiga-a500", "ext") => &[],
            // An A600 with neither drive filled: no bytes is an empty IDE bay
            // and an empty DF0, the insert-disk screen.
            #[cfg(feature = "machine-amiga-a600")]
            ("amiga-a600", "hd0" | "df0") => &[],
            // An A1200 with neither drive filled, for the same reason.
            #[cfg(feature = "machine-amiga-a1200")]
            ("amiga-a1200", "hd0" | "df0") => &[],
            // An A3000 with neither drive filled: no bytes on `hd0` is an
            // empty SCSI address, which is the machine with its disk removed.
            #[cfg(feature = "machine-amiga-a3000")]
            ("amiga-a3000", "hd0" | "df0") => &[],
            // An A4000 with neither drive filled: no bytes on `hd0` is an
            // empty IDE bay, which is the machine with its disk taken out.
            #[cfg(feature = "machine-amiga-a4000")]
            ("amiga-a4000", "hd0" | "df0") => &[],
            // An A4000T with none of its three drives filled: no bytes on
            // `scsi0` is an empty cable address, on `hd0` an empty IDE bay, and
            // the board realizes with both ports fitted and nothing on them.
            #[cfg(feature = "machine-amiga-a4000t")]
            ("amiga-a4000t", "scsi0" | "hd0" | "df0") => &[],
            // A CD32 with no disc in the tray and no second ROM half: the
            // boot screen, which is what the machine does on its own. The
            // `ext` socket is a slot rather than a second image of the
            // Kickstart because the two halves are two parts on the board.
            #[cfg(feature = "machine-amiga-cd32")]
            ("amiga-cd32", "cd0" | "ext") => &[],
            // The 500+'s drive, empty for the same reason.
            #[cfg(feature = "machine-amiga-a500plus")]
            ("amiga-a500plus", "df0") => &[],
            // And the Plus's, which is the state a Macintosh draws a picture
            // for: an 800K image would be 819,200 bytes of fixture to say
            // nothing this needs said. `hd0` is the SCSI cable and the same
            // claim about it — no bytes is an address nobody answers at, which
            // is a Plus with nothing plugged into the port on the back.
            #[cfg(feature = "machine-mac-plus")]
            ("mac-plus", "floppy" | "hd0") => &[],
            // And the Classic's, for the same reason.
            #[cfg(feature = "machine-mac-classic")]
            ("mac-classic", "floppy") => &[],
            (m, other) => panic!("no fixture for `{m}`'s media slot `{other}`"),
        }
    }

    /// A run of zeroes of a given length, leaked once per length asked for.
    ///
    /// A media fixture has to outlive the machine that binds it, and the sizes
    /// wanted here are a socket's, not a constant's — so the array cannot be a
    /// `static`. Leaking a handful of buffers in a test process is the honest
    /// trade against threading a lifetime through the whole fixture table.
    #[cfg(any(
        feature = "machine-pc-at",
        feature = "machine-pc-at-smp",
        feature = "machine-pc-apic",
        feature = "machine-q35"
    ))]
    fn blank(len: usize) -> &'static [u8] {
        use crate::core::sync::Global;
        use alloc::collections::BTreeMap;

        // `Global`, not `Mutex`: this is a `static`, so libtest's threads reach
        // it as readily as one machine build does (`core::sync`). It also keeps
        // `std::sync` out of `machine/`, which CLAUDE.md forbids outright.
        static CACHE: Global<BTreeMap<usize, &'static [u8]>> = Global::new(BTreeMap::new());
        let mut cache = CACHE.lock();
        if let Some(image) = cache.get(&len).copied() {
            return image;
        }
        let image: &'static [u8] = alloc::vec![0u8; len].leak();
        cache.insert(len, image);
        image
    }

    /// The smallest legal Game Boy image: two 16 KiB banks, a correct header
    /// checksum, and a one-instruction program (`JR -2`, the smallest program
    /// that neither ends nor wanders). Generated, never vendored.
    #[cfg(feature = "machine-gameboy")]
    fn minimal_gb() -> &'static [u8] {
        use crate::core::sync::Global;

        // Built once and leaked rather than written out as a `static` array,
        // because the header checksum is computed over the image and the
        // generator is where that lives. `Global` for the same reason as
        // `blank` below.
        static IMAGE: Global<Option<&'static [u8]>> = Global::new(None);
        let mut slot = IMAGE.lock();
        if let Some(image) = *slot {
            return image;
        }
        let image: &'static [u8] =
            crate::dev::gb::cart::synthetic_image(2, 0x00, 0x00, &[0x18, 0xfe]).leak();
        *slot = Some(image);
        image
    }

    /// The smallest legal NROM image: an iNES header, 16 KiB of PRG, 8 KiB of
    /// CHR. Generated, never vendored.
    static MINIMAL_NROM: &[u8] = &{
        let mut image = [0u8; 16 + 16384 + 8192];
        image[0] = b'N';
        image[1] = b'E';
        image[2] = b'S';
        image[3] = 0x1a;
        image[4] = 1; // 16 KiB of PRG
        image[5] = 1; // 8 KiB of CHR
        // A reset vector at $C000 — the 16 KiB of PRG answers at both $8000
        // and $C000 — holding `JMP $C000`, so the program counter after any
        // amount of running is exactly one known number.
        image[16 + 0x3ffc] = 0x00;
        image[16 + 0x3ffd] = 0xc0;
        image[16] = 0x4c;
        image[17] = 0x00;
        image[18] = 0xc0;
        image
    };
}
