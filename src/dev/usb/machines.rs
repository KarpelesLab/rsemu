//! The boards the `dev-usb` family ships (`docs/split/design.md` §5, A5):
//! their descriptions, compiled in, and what registering them adds to a
//! [`Catalog`] — each board under its own
//! `machine-*` feature, with the families its description names.

// Every board is optional; a build with none still compiles this module.
#[allow(unused_imports)]
use crate::machine::{BuiltinImage, Catalog, CatalogEntry};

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
    source: include_str!("../../../machines/usb-mini.machine"),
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
    source: include_str!("../../../machines/xhci-mini.machine"),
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
    source: include_str!("../../../machines/hub-mini.machine"),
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
    #[cfg(feature = "machine-usb-mini")]
    {
        crate::cpu::riscv::register(c)?;
        crate::dev::platform::register(c)?;
        c.add_machine(&USB_MINI)?;
    }
    #[cfg(feature = "machine-xhci-mini")]
    {
        crate::cpu::riscv::register(c)?;
        crate::dev::platform::register(c)?;
        c.add_machine(&XHCI_MINI)?;
    }
    #[cfg(feature = "machine-hub-mini")]
    {
        crate::cpu::riscv::register(c)?;
        crate::dev::platform::register(c)?;
        c.add_machine(&HUB_MINI)?;
    }
    Ok(())
}
