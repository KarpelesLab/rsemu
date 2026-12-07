//! The boards the `dev-platform` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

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
    source: include_str!("../../../machines/a64-mini.machine"),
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
    source: include_str!("../../../machines/arm64-virt.machine"),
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
    source: include_str!("../../../machines/arm64-virt-smp.machine"),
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
    source: include_str!("../../../machines/arm926.machine"),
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
    source: include_str!("../../../machines/ne2k-mini.machine"),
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
    source: include_str!("../../../machines/riscv-virt.machine"),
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
    source: include_str!("../../../machines/riscv-virt-smp.machine"),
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
    #[cfg(feature = "machine-a64-mini")]
    {
        crate::cpu::arm::register(c)?;
        c.add_machine(&A64_MINI)?;
    }
    #[cfg(feature = "machine-arm64-virt")]
    {
        crate::cpu::arm::register(c)?;
        c.add_machine(&ARM64_VIRT)?;
        c.add_machine(&ARM64_VIRT_SMP)?;
    }
    #[cfg(feature = "machine-arm926")]
    {
        crate::cpu::arm::register(c)?;
        c.add_machine(&ARM926)?;
    }
    #[cfg(feature = "machine-ne2k-mini")]
    {
        crate::cpu::z80::register(c)?;
        c.add_machine(&NE2K_MINI)?;
    }
    #[cfg(feature = "machine-riscv-virt")]
    {
        crate::cpu::riscv::register(c)?;
        crate::dev::storage::register(c)?;
        c.add_machine(&RISCV_VIRT)?;
        c.add_machine(&RISCV_VIRT_SMP)?;
    }
    Ok(())
}
