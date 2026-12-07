//! The boards the `dev-pc` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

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
    source: include_str!("../../../machines/ahci-mini.machine"),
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
    source: include_str!("../../../machines/nvme-mini.machine"),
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
    source: include_str!("../../../machines/pc-at.machine"),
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
    source: include_str!("../../../machines/pc-at-smp.machine"),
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
    source: include_str!("../../../machines/pc-apic.machine"),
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
    source: include_str!("../../../machines/q35.machine"),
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
    source: include_str!("../../../machines/q35-linux.machine"),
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
    source: include_str!("../../../machines/q35-linux-smp.machine"),
};

/// The q35 chipset with **two banks of NOR flash** where the ROM socket was.
///
/// [`Q35`]'s board, with the `pc.rom` sockets replaced by a read-only firmware
/// bank and a writable variable store, both `flash.cfi`, both ending at the top
/// of the address space so that the last sixteen bytes of the code bank are the
/// reset vector. That is the layout a split UEFI build — an OVMF `_CODE.fd`
/// beside its `_VARS.fd` — is compiled for, and it is the same arrangement
/// [`RISCV_VIRT`](crate::dev::platform::machines::RISCV_VIRT) already boots EDK
/// II from one architecture over.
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
    source: include_str!("../../../machines/q35-uefi.machine"),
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
    source: include_str!("../../../machines/pc64.machine"),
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
    source: include_str!("../../../machines/xhci-pci-mini.machine"),
};

/// rsemu's own BIOS, assembled for the description `file`/`text`, or the
/// shipped board's when the firmware cannot read that description.
#[cfg(all(feature = "fw-pcbios", feature = "machine-pc-at"))]
fn pcbios_image(file: &str, text: &str) -> alloc::vec::Vec<u8> {
    crate::fw::pcbios::image_for_machine(file, text).unwrap_or_else(|_| crate::fw::pcbios::image())
}

/// Add this family's boards, chip templates and built-in images to `c`, and
/// register the families the boards' descriptions name.
///
/// # Errors
///
/// If a board or template of the same name and different text is already in
/// the catalog, or registering a family fails.
#[allow(unused_variables)]
pub(crate) fn register(c: &mut Catalog) -> crate::core::Result<()> {
    #[cfg(feature = "machine-ahci-mini")]
    {
        crate::dev::storage::register(c)?;
        c.add_machine(&AHCI_MINI)?;
    }
    #[cfg(feature = "machine-nvme-mini")]
    {
        crate::dev::storage::register(c)?;
        c.add_machine(&NVME_MINI)?;
    }
    #[cfg(feature = "machine-pc-at")]
    {
        crate::cpu::x86::register(c)?;
        crate::dev::storage::register(c)?;
        c.add_machine(&PC_AT)?;
    }
    #[cfg(feature = "machine-pc-at-smp")]
    {
        crate::cpu::x86::register(c)?;
        crate::dev::storage::register(c)?;
        c.add_machine(&PC_AT_SMP)?;
    }
    #[cfg(feature = "machine-pc-apic")]
    {
        crate::cpu::x86::register(c)?;
        c.add_machine(&PC_APIC)?;
    }
    #[cfg(feature = "machine-q35")]
    {
        crate::cpu::x86::register(c)?;
        crate::dev::platform::register(c)?;
        crate::dev::storage::register(c)?;
        c.add_machine(&Q35)?;
    }
    #[cfg(feature = "machine-q35-linux")]
    {
        crate::cpu::x86::register(c)?;
        crate::dev::platform::register(c)?;
        crate::dev::storage::register(c)?;
        c.add_machine(&Q35_LINUX)?;
    }
    #[cfg(feature = "machine-q35-linux-smp")]
    {
        crate::cpu::x86::register(c)?;
        crate::dev::platform::register(c)?;
        crate::dev::storage::register(c)?;
        c.add_machine(&Q35_LINUX_SMP)?;
    }
    #[cfg(feature = "machine-q35-uefi")]
    {
        crate::cpu::x86::register(c)?;
        crate::dev::platform::register(c)?;
        crate::dev::storage::register(c)?;
        c.add_machine(&Q35_UEFI)?;
    }
    #[cfg(feature = "machine-pc64")]
    {
        crate::cpu::x86::register(c)?;
        crate::dev::platform::register(c)?;
        c.add_machine(&PC64)?;
    }
    #[cfg(feature = "machine-xhci-pci-mini")]
    {
        crate::dev::usb::register(c)?;
        c.add_machine(&XHCI_PCI_MINI)?;
    }
    // `pc-at-smp` is `pc-at` with a second processor, which is the board
    // this firmware's generated MP and ACPI tables exist to describe
    // (`tests/pc_at_smp.rs` boots it on exactly this image). Both names
    // get it whether or not the second board is in the build: a
    // description of that name read from a file is the same board.
    #[cfg(all(feature = "fw-pcbios", feature = "machine-pc-at"))]
    for board in ["pc-at", "pc-at-smp"] {
        c.add_generated_firmware(
            board,
            crate::machine::GeneratedFirmware::new("bios", pcbios_image),
        );
    }
    Ok(())
}
