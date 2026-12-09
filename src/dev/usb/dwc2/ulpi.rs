//! The external ULPI PHY on an [`Variant::H7`](super::Variant::H7) core's
//! ULPI port, and `GPVNDCTL`, the core register software reaches it through.
//!
//! A ULPI PHY has a small register file of its own — identification, the
//! transceiver and interface controls, the OTG comparators' status — that
//! the link (this core) reads and writes over the ULPI bus. Software cannot
//! address it; it asks the core to, through the PHY Vendor Control register:
//!
//! ```text
//!   GPVNDCTL = NewRegReq | RegWr? | RegAddr << 16 | (VCtrl << 8) | RegData
//!   poll       GPVNDCTL.VStsDone
//!   read       GPVNDCTL.RegData            (a read access)
//! ```
//!
//! Modelled only when [`Params::ulpi`](super::Params::ulpi) fits a PHY to an
//! H7 core. Everywhere else `GPVNDCTL` reads zero and drops writes, as it
//! did before this module existed.
//!
//! # `GPVNDCTL`
//!
//! Offset `0x034`. ST's reference manuals leave the register out of their
//! OTG chapter (RM0433 §57.14 lists nothing between `GNPTXSTS` and
//! `GCCFG`); the layout is the Synopsys DWC_otg core's as vendor manuals that
//! document the register publish it — Intel's *Cyclone V Hard Processor
//! System Technical Reference Manual*, USB OTG controller chapter, register
//! `gpvndctl`:
//!
//! | bits | field | here |
//! | --- | --- | --- |
//! | 7:0 | `RegData` | the byte to write; after a read access, the byte read |
//! | 15:8 | `VCtrl` | stored; the extended register address, see below |
//! | 21:16 | `RegAddr` | the immediate ULPI register address |
//! | 22 | `RegWr` | one for a write access, zero for a read |
//! | 25 | `NewRegReq` | start the access; reads zero once it has completed |
//! | 26 | `VStsBsy` | an access is in progress — never, here |
//! | 27 | `VStsDone` | the last access completed; cleared by the next `NewRegReq` |
//! | 31 | `DisUlpiDrvr` | stored |
//!
//! **An access completes inside the write that requests it.** The ULPI bus
//! turnaround is a handful of 60 MHz PHY clocks, which no firmware can
//! observe except by polling `VStsBsy`/`VStsDone` — and both of those read
//! what a finished access leaves. So `VStsBsy` always reads zero, and
//! `VStsDone` is set by the write that carries `NewRegReq`. The access is
//! made whichever PHY `GUSBCFG.PHYSEL` selects: the PHY is on its port and
//! powered either way, and whether the core's ULPI interface clock would be
//! running with the embedded PHY selected is not something the manuals say.
//!
//! **Extended addresses** (ULPI 1.1 §4.2, "extended register set"):
//! `RegAddr = 0x2F` is the immediate address that announces an extended
//! access, and the extended address itself is carried in `VCtrl`. That
//! placement is *inferred*: the field is the one byte of `GPVNDCTL` left for
//! it, and the descriptions available call `VCtrl` the vendor control bus
//! without spelling the extended form out. Extended addresses `0x00`–`0x3F`
//! map onto the immediate register set (ULPI 1.1 §4.1); the rest of the
//! extended space reads zero and drops writes.
//!
//! # The register set (ULPI 1.1 §4.1, Table 34)
//!
//! | address | register | reset | here |
//! | --- | --- | --- | --- |
//! | `0x00`–`0x01` | Vendor ID low, high | — | [`Params::ulpi_vendor`](super::Params::ulpi_vendor) |
//! | `0x02`–`0x03` | Product ID low, high | — | [`Params::ulpi_product`](super::Params::ulpi_product) |
//! | `0x04`–`0x06` | Function Control (write, set, clear) | `0x41` | stored; `Reset` (bit 5) self-clears |
//! | `0x07`–`0x09` | Interface Control | `0x00` | stored |
//! | `0x0A`–`0x0C` | OTG Control | `0x06` | stored |
//! | `0x0D`–`0x0F` | USB Interrupt Enable Rising | `0x1F` | stored, bits 4:0 |
//! | `0x10`–`0x12` | USB Interrupt Enable Falling | `0x1F` | stored, bits 4:0 |
//! | `0x13` | USB Interrupt Status | — | live, below |
//! | `0x14` | USB Interrupt Latch | `0x00` | set on enabled edges, cleared by a read |
//! | `0x15` | Debug | `0x00` | `LineState`, below |
//! | `0x16`–`0x18` | Scratch Register | `0x00` | stored |
//!
//! Every read/write register has its *set* address one above and its
//! *clear* address two above: a write there ORs or clears the written bits,
//! and a read at either returns the register (§4.1). Addresses `0x19`–`0x3F`
//! — the carkit registers, the optional ones, `0x2F` itself when not used
//! as an extended access, and the vendor-specific range — read zero and drop
//! writes: the PHY this models is a plain one with none of them.
//!
//! **USB Interrupt Status** (`0x13`, §4.1.13): `HostDisconnect` (bit 0) is
//! zero — this PHY is a device's; `VbusValid` (bit 1) and `SessValid`
//! (bit 2) are set while a host is on the far side of the cable
//! ([`Dwc2::set_vbus`](super::Dwc2::set_vbus)), and `SessEnd` (bit 3) while
//! none is; `IdGnd` (bit 4) is the ID pin's level, and a B-device's ID pin
//! floats high, so it reads one. That holds whatever OTG Control's
//! `IdPullup` says: the 50 ms the specification gives the ID detector to
//! settle once the pull-up is enabled is not modelled.
//!
//! **USB Interrupt Latch** (`0x14`, §4.1.14): a status bit's rising edge
//! sets its latch bit when the rising enable has it, a falling edge when the
//! falling enable does. The RX CMD that would also carry the change over the
//! ULPI bus is the link's business and is not modelled, so every enabled edge
//! is latched. A read access returns the latch and clears it; a debugger's
//! read of `GPVNDCTL` makes no access at all (`MemAttrs::debug`), and a
//! debug *write* is refused by the register block before it gets here.
//!
//! **Debug** (`0x15`, §4.1.15): `LineState` (bits 1:0) is the full-speed
//! idle `J` state, `01`, while a host is attached and the device half has
//! its pull-up on the bus; `SE0` otherwise. This PHY runs at full speed only,
//! the fabric's, so the high-speed idle that would read `SE0` does not arise.
//!
//! Not modelled: low-power mode (`SuspendM` clear stops the PHY clock and
//! with it register access — here access goes on), the carkit and serial
//! modes, and any effect of the transceiver controls on the bus.
//!
//! # Reset
//!
//! The PHY is outside the core: `GRSTCTL.CSRST` resets `GPVNDCTL` and leaves
//! the PHY's registers alone. A machine reset, or the clock controller's
//! reset of the block, puts both back.
//!
//! # Sources
//!
//! The *UTMI+ Low Pin Interface (ULPI) Specification*, Revision 1.1
//! (October 2004), §4.1 and §4.2, for the register map, the reset values and
//! the set/clear addressing; the Cyclone V HPS Technical Reference Manual for
//! `GPVNDCTL`'s fields. No driver and no emulator source was consulted —
//! Linux's `dwc2` and `ulpi` drivers are GPL-2.0 and were not opened
//! (`ROADMAP.md` §1).

use crate::core::error::{Error, Result};
use crate::core::state::{Sink, Source};

/// `GPVNDCTL`, the PHY Vendor Control register.
pub(super) const GPVNDCTL: u64 = 0x034;

/// `RegData`, bits 7:0.
const REGDATA_MASK: u32 = 0xff;
/// `VCtrl`, bits 15:8: the extended register address.
const VCTRL_SHIFT: u32 = 8;
/// `RegAddr`, bits 21:16.
const REGADDR_SHIFT: u32 = 16;
/// `RegWr`, bit 22.
const REGWR: u32 = 1 << 22;
/// `NewRegReq`, bit 25.
const NEWREGREQ: u32 = 1 << 25;
/// `VStsDone`, bit 27.
const VSTSDONE: u32 = 1 << 27;
/// `DisUlpiDrvr`, bit 31.
const DISULPIDRVR: u32 = 1 << 31;
/// What a write stores: the data, `VCtrl`, the address, the direction and
/// `DisUlpiDrvr`. `NewRegReq` and the two status bits are the core's.
const GPVNDCTL_STORED: u32 = 0x007f_ffff | DISULPIDRVR;

/// The immediate address that announces an extended register access.
const EXTENDED: u8 = 0x2f;

/// Function Control.
const FUNC_CTRL: u8 = 0x04;
/// Interface Control.
const IFC_CTRL: u8 = 0x07;
/// OTG Control.
const OTG_CTRL: u8 = 0x0a;
/// USB Interrupt Enable Rising.
const IE_RISE: u8 = 0x0d;
/// USB Interrupt Enable Falling.
const IE_FALL: u8 = 0x10;
/// USB Interrupt Status.
pub(super) const INT_STATUS: u8 = 0x13;
/// USB Interrupt Latch.
pub(super) const INT_LATCH: u8 = 0x14;
/// Debug.
const DEBUG: u8 = 0x15;
/// Scratch Register.
const SCRATCH: u8 = 0x16;

/// Function Control's reset value: `XcvrSelect` = full speed, `SuspendM`
/// (§4.1.4).
const FUNC_CTRL_RESET: u8 = 0x41;
/// Function Control's `Reset`, bit 5: self-clearing, and "does not reset the
/// ULPI interface or ULPI register set" (§4.1.4).
const FUNC_CTRL_RESET_BIT: u8 = 1 << 5;
/// Function Control's bit 7 is reserved and reads zero.
const FUNC_CTRL_WRITABLE: u8 = 0x7f;
/// OTG Control's reset value: `DpPulldown` and `DmPulldown` (§4.1.6).
const OTG_CTRL_RESET: u8 = 0x06;
/// The five interrupt sources, bits 4:0 of the enables, status and latch.
const INT_SOURCES: u8 = 0x1f;

/// `VbusValid`, bit 1 of the interrupt registers.
pub(super) const VBUS_VALID: u8 = 1 << 1;
/// `SessValid`, bit 2.
pub(super) const SESS_VALID: u8 = 1 << 2;
/// `SessEnd`, bit 3.
pub(super) const SESS_END: u8 = 1 << 3;
/// `IdGnd`, bit 4.
pub(super) const ID_GND: u8 = 1 << 4;

/// How many words [`save`] writes when the PHY is fitted.
const SAVED_WORDS: u64 = 8;

/// The PHY's register file, and the core register that reaches it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct Phy {
    /// `GPVNDCTL` as it reads.
    pub(super) gpvndctl: u32,
    func_ctrl: u8,
    ifc_ctrl: u8,
    otg_ctrl: u8,
    ie_rise: u8,
    ie_fall: u8,
    latch: u8,
    scratch: u8,
}

/// What the PHY reports that is not its own storage: the identification the
/// board fitted it with, and the cable.
#[derive(Debug, Clone, Copy)]
pub(super) struct Sense {
    /// Vendor ID, the two bytes at `0x00`.
    pub(super) vendor: u16,
    /// Product ID, the two bytes at `0x02`.
    pub(super) product: u16,
    /// Whether a host is on the far side of the cable, powering V<sub>BUS</sub>.
    pub(super) vbus: bool,
    /// Whether the device half has its pull-up on the bus.
    pub(super) pulled_up: bool,
}

/// USB Interrupt Status for a B-device with V<sub>BUS</sub> `vbus`.
#[must_use]
pub(super) fn status(vbus: bool) -> u8 {
    if vbus {
        VBUS_VALID | SESS_VALID | ID_GND
    } else {
        SESS_END | ID_GND
    }
}

impl Phy {
    /// The PHY out of power-on, and `GPVNDCTL` out of reset.
    pub(super) fn reset() -> Phy {
        Phy {
            gpvndctl: 0,
            func_ctrl: FUNC_CTRL_RESET,
            ifc_ctrl: 0,
            otg_ctrl: OTG_CTRL_RESET,
            ie_rise: INT_SOURCES,
            ie_fall: INT_SOURCES,
            latch: 0,
            scratch: 0,
        }
    }

    /// A `GPVNDCTL` write: store the fields, and if it requests an access,
    /// make it.
    pub(super) fn write_gpvndctl(&mut self, value: u32, sense: Sense) {
        let mut next = (value & GPVNDCTL_STORED) | (self.gpvndctl & VSTSDONE);
        if value & NEWREGREQ != 0 {
            let immediate = ((value >> REGADDR_SHIFT) & 0x3f) as u8;
            let address = if immediate == EXTENDED {
                Some(((value >> VCTRL_SHIFT) & 0xff) as u8).filter(|&a| a < 0x40)
            } else {
                Some(immediate)
            };
            if value & REGWR != 0 {
                if let Some(address) = address {
                    self.write(address, value as u8);
                }
            } else {
                let data = address.map_or(0, |a| self.read(a, sense));
                next = (next & !REGDATA_MASK) | u32::from(data);
            }
            next |= VSTSDONE;
        }
        self.gpvndctl = next;
    }

    /// A ULPI register read access, with its side effect: reading the latch
    /// clears it (§4.1.14).
    pub(super) fn read(&mut self, address: u8, sense: Sense) -> u8 {
        let value = self.peek(address, sense);
        if address == INT_LATCH {
            self.latch = 0;
        }
        value
    }

    /// What `address` reads, changing nothing.
    #[must_use]
    pub(super) fn peek(&self, address: u8, sense: Sense) -> u8 {
        let [vendor_lo, vendor_hi] = sense.vendor.to_le_bytes();
        let [product_lo, product_hi] = sense.product.to_le_bytes();
        match address {
            0x00 => vendor_lo,
            0x01 => vendor_hi,
            0x02 => product_lo,
            0x03 => product_hi,
            0x04..=0x06 => self.func_ctrl,
            0x07..=0x09 => self.ifc_ctrl,
            0x0a..=0x0c => self.otg_ctrl,
            0x0d..=0x0f => self.ie_rise,
            0x10..=0x12 => self.ie_fall,
            INT_STATUS => status(sense.vbus),
            INT_LATCH => self.latch,
            DEBUG => u8::from(sense.vbus && sense.pulled_up),
            0x16..=0x18 => self.scratch,
            _ => 0,
        }
    }

    /// A ULPI register write access.
    pub(super) fn write(&mut self, address: u8, value: u8) {
        // The write, set and clear addresses of a register are base, +1, +2.
        let apply = |register: &mut u8, base: u8, mask: u8| {
            *register = match address - base {
                0 => value,
                1 => *register | value,
                _ => *register & !value,
            } & mask;
        };
        match address {
            0x04..=0x06 => {
                apply(&mut self.func_ctrl, FUNC_CTRL, FUNC_CTRL_WRITABLE);
                // The transceiver reset completes at once and clears itself.
                self.func_ctrl &= !FUNC_CTRL_RESET_BIT;
            }
            0x07..=0x09 => apply(&mut self.ifc_ctrl, IFC_CTRL, 0xff),
            0x0a..=0x0c => apply(&mut self.otg_ctrl, OTG_CTRL, 0xff),
            0x0d..=0x0f => apply(&mut self.ie_rise, IE_RISE, INT_SOURCES),
            0x10..=0x12 => apply(&mut self.ie_fall, IE_FALL, INT_SOURCES),
            0x16..=0x18 => apply(&mut self.scratch, SCRATCH, 0xff),
            // Identification, status, latch and debug are read-only; the
            // rest is not there.
            _ => {}
        }
    }

    /// Interrupt Status moved from `old` to `new`: latch the enabled edges.
    pub(super) fn sense(&mut self, old: u8, new: u8) {
        let rising = new & !old & self.ie_rise;
        let falling = old & !new & self.ie_fall;
        self.latch |= (rising | falling) & INT_SOURCES;
    }
}

/// Serialize `phy` — an empty sequence when none is fitted, so a core without
/// one saves what it always did, plus one length word.
///
/// # Errors
///
/// Whatever the sink refuses.
pub(super) fn save<S: Sink + ?Sized>(phy: &Phy, fitted: bool, w: &mut S) -> Result<()> {
    if !fitted {
        return w.write_seq_len(0);
    }
    w.write_seq_len(SAVED_WORDS)?;
    w.write_u32(phy.gpvndctl)?;
    for byte in [
        phy.func_ctrl,
        phy.ifc_ctrl,
        phy.otg_ctrl,
        phy.ie_rise,
        phy.ie_fall,
        phy.latch,
        phy.scratch,
    ] {
        w.write_u32(u32::from(byte))?;
    }
    Ok(())
}

/// Restore what [`save`] wrote. An empty sequence is a PHY out of reset,
/// which is what a version 7 chunk upgrades to.
///
/// # Errors
///
/// [`Error::State`] for a truncated chunk, a PHY state on a core with no PHY,
/// or a value no access could have left.
pub(super) fn load<'a, S: Source<'a> + ?Sized>(fitted: bool, r: &mut S) -> Result<Phy> {
    let count = r.read_seq_len(4)?;
    if count == 0 {
        return Ok(Phy::reset());
    }
    if !fitted || count != SAVED_WORDS {
        return Err(Error::State(alloc::format!(
            "usb.dwc2: a snapshot with {count} words of ULPI PHY state, not {}",
            if fitted { SAVED_WORDS } else { 0 }
        )));
    }
    let gpvndctl = r.read_u32()?;
    if gpvndctl & !(GPVNDCTL_STORED | VSTSDONE) != 0 {
        return Err(Error::State(alloc::format!(
            "usb.dwc2: a GPVNDCTL of {gpvndctl:#x}, with an access still requested"
        )));
    }
    let mut byte = |mask: u8| -> Result<u8> {
        let value = r.read_u32()?;
        u8::try_from(value)
            .ok()
            .filter(|b| b & !mask == 0)
            .ok_or_else(|| {
                Error::State(alloc::format!(
                    "usb.dwc2: a ULPI register of {value:#x}, with bits no write sets"
                ))
            })
    };
    Ok(Phy {
        gpvndctl,
        func_ctrl: byte(FUNC_CTRL_WRITABLE & !FUNC_CTRL_RESET_BIT)?,
        ifc_ctrl: byte(0xff)?,
        otg_ctrl: byte(0xff)?,
        ie_rise: byte(INT_SOURCES)?,
        ie_fall: byte(INT_SOURCES)?,
        latch: byte(INT_SOURCES)?,
        scratch: byte(0xff)?,
    })
}

#[cfg(test)]
mod tests {
    use super::super::*;
    use super::*;

    use crate::core::space::RegionKind;
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    /// `GUSBCFG` as a device-mode driver on the ULPI PHY leaves it: `FDMOD`,
    /// `TRDT` 5, `PHYSEL` clear.
    const USBCFG_DEVICE_ULPI: u32 = 0x4000_1410;

    struct Fixture {
        controller: Dwc2Controller,
        bus: Arc<UsbBus>,
        ops: Arc<dyn MemOps>,
    }

    /// An H7 core with a ULPI PHY fitted, or not.
    fn h7(ulpi: bool) -> Fixture {
        let bus = Arc::new(UsbBus::new(1));
        let controller = Dwc2Controller::with_variant(
            Arc::clone(&bus),
            Params {
                channels: 16,
                endpoints: 9,
                fifo_words: 1024,
                ulpi,
                ..Params::default()
            },
            ROOT_PORT,
            Variant::H7,
        );
        let region = controller.region("").expect("the register block");
        let ops = match region.kind() {
            RegionKind::Io(ops) => Arc::clone(ops),
            other => panic!("expected an io region, got {other:?}"),
        };
        Fixture {
            controller,
            bus,
            ops,
        }
    }

    impl Fixture {
        fn read_with(&self, offset: u64, attrs: MemAttrs) -> u32 {
            let mut bytes = [0u8; 4];
            self.ops
                .read(offset, &mut bytes, attrs)
                .expect("a register read");
            u32::from_le_bytes(bytes)
        }

        fn read(&self, offset: u64) -> u32 {
            self.read_with(offset, MemAttrs::DEFAULT)
        }

        fn write(&self, offset: u64, value: u32) {
            self.ops
                .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
                .expect("a register write");
        }

        /// A ULPI register read through `GPVNDCTL`, the way firmware makes
        /// one: request, poll `VStsDone`, take `RegData`.
        fn ulpi_read(&self, address: u8) -> u8 {
            self.write(GPVNDCTL, NEWREGREQ | (u32::from(address) << REGADDR_SHIFT));
            let value = self.read(GPVNDCTL);
            assert_ne!(value & VSTSDONE, 0, "the access completed");
            assert_eq!(value & (NEWREGREQ | (1 << 26)), 0, "and is not busy");
            value as u8
        }

        /// A ULPI register write through `GPVNDCTL`.
        fn ulpi_write(&self, address: u8, data: u8) {
            self.write(
                GPVNDCTL,
                NEWREGREQ | REGWR | (u32::from(address) << REGADDR_SHIFT) | u32::from(data),
            );
            assert_ne!(self.read(GPVNDCTL) & VSTSDONE, 0, "the access completed");
        }

        /// The latch, without a read clearing it.
        fn latch(&self) -> u8 {
            self.controller.core().state.lock().ulpi.latch
        }

        /// Device mode on the ULPI PHY, soft-connected.
        fn connect(&self) {
            self.write(GUSBCFG, USBCFG_DEVICE_ULPI);
            self.write(GCCFG, 0);
            self.write(0x804, 0); // DCTL: SDIS clear
        }

        fn snapshot(&self) -> Vec<u8> {
            let mut shape = MachineShape::new();
            shape.add_device("dwc2", CLASS_NAME).expect("a shape");
            let mut writer = StateWriter::new(shape);
            {
                let mut chunk = writer
                    .chunk("dwc2", CLASS_NAME, STATE_VERSION)
                    .expect("a chunk");
                self.controller.save(&mut chunk).expect("it saves");
            }
            writer.to_vec().expect("it encodes")
        }

        fn restore(&self, bytes: &[u8], steps: &Migrations) -> Result<()> {
            let reader = StateReader::new(bytes).expect("it decodes");
            let chunk = reader
                .load("dwc2", CLASS_NAME, STATE_VERSION, steps)
                .expect("the chunk is there");
            self.controller.load(&mut chunk.reader())
        }
    }

    #[test]
    fn a_scratch_write_through_gpvndctl_reads_back() {
        let f = h7(true);
        assert_eq!(f.read(GPVNDCTL), 0, "out of reset");
        f.ulpi_write(SCRATCH, 0xa5);
        assert_eq!(f.ulpi_read(SCRATCH), 0xa5);
        // The fields of the last request are what the register reads.
        assert_eq!(
            f.read(GPVNDCTL),
            VSTSDONE | (u32::from(SCRATCH) << REGADDR_SHIFT) | 0xa5
        );
    }

    #[test]
    fn identification_and_reset_values_are_ulpi_1_1s() {
        let f = h7(true);
        let id: Vec<u8> = (0..4).map(|a| f.ulpi_read(a)).collect();
        assert_eq!(id, [0x24, 0x04, 0x07, 0x00], "a USB3320 by default");
        assert_eq!(f.ulpi_read(FUNC_CTRL), 0x41);
        assert_eq!(f.ulpi_read(IFC_CTRL), 0x00);
        assert_eq!(f.ulpi_read(OTG_CTRL), 0x06);
        assert_eq!(f.ulpi_read(IE_RISE), 0x1f);
        assert_eq!(f.ulpi_read(IE_FALL), 0x1f);
        assert_eq!(f.ulpi_read(INT_LATCH), 0x00);
        assert_eq!(f.ulpi_read(SCRATCH), 0x00);
        // Read-only identification takes no write.
        f.ulpi_write(0x00, 0xff);
        assert_eq!(f.ulpi_read(0x00), 0x24);
    }

    #[test]
    fn set_and_clear_addresses_or_and_mask_the_register() {
        let f = h7(true);
        for base in [FUNC_CTRL, IFC_CTRL, OTG_CTRL, IE_RISE, IE_FALL, SCRATCH] {
            f.ulpi_write(base, 0x01);
            f.ulpi_write(base + 1, 0x02);
            assert_eq!(f.ulpi_read(base) & 0x03, 0x03, "{base:#x}: set");
            // A read at the set or clear address is the register.
            assert_eq!(f.ulpi_read(base + 1), f.ulpi_read(base), "{base:#x}");
            assert_eq!(f.ulpi_read(base + 2), f.ulpi_read(base), "{base:#x}");
            f.ulpi_write(base + 2, 0x01);
            assert_eq!(f.ulpi_read(base) & 0x03, 0x02, "{base:#x}: clear");
        }
        // The enables have five bits; Function Control's reserved bit 7
        // reads zero and its `Reset` clears itself.
        f.ulpi_write(IE_RISE, 0xff);
        assert_eq!(f.ulpi_read(IE_RISE), 0x1f);
        f.ulpi_write(FUNC_CTRL, 0xff);
        assert_eq!(f.ulpi_read(FUNC_CTRL), 0x5f);
    }

    #[test]
    fn an_extended_address_reaches_the_same_registers() {
        let f = h7(true);
        let extended = |address: u8, write: Option<u8>| {
            let mut value = NEWREGREQ
                | (u32::from(EXTENDED) << REGADDR_SHIFT)
                | (u32::from(address) << VCTRL_SHIFT);
            if let Some(data) = write {
                value |= REGWR | u32::from(data);
            }
            f.write(GPVNDCTL, value);
            f.read(GPVNDCTL) as u8
        };
        extended(SCRATCH, Some(0x3c));
        assert_eq!(f.ulpi_read(SCRATCH), 0x3c);
        assert_eq!(extended(0x02, None), 0x07);
        assert_eq!(extended(0x80, None), 0, "past the immediate set");
    }

    #[test]
    fn interrupt_status_follows_the_host_and_takes_the_gadget_with_it() {
        let f = h7(true);
        f.connect();
        assert!(f.bus.connected(ROOT_PORT), "on the bus with a host there");
        assert_eq!(
            f.ulpi_read(INT_STATUS),
            VBUS_VALID | SESS_VALID | ID_GND,
            "a B-device with V_BUS"
        );
        assert_eq!(f.ulpi_read(DEBUG) & 0x3, 0b01, "the J state");

        f.controller.core().set_vbus(false);
        assert_eq!(f.ulpi_read(INT_STATUS), SESS_END | ID_GND);
        assert!(!f.bus.connected(ROOT_PORT), "the session went with V_BUS");
        assert_ne!(f.read(GOTGINT) & OTGINT_SEDET, 0, "SEDET");
        assert_eq!(f.read(GOTGCTL) & OTGCTL_BSVLD, 0);
        assert_eq!(f.ulpi_read(DEBUG) & 0x3, 0, "SE0");

        f.controller.core().set_vbus(true);
        assert_eq!(f.ulpi_read(INT_STATUS), VBUS_VALID | SESS_VALID | ID_GND);
        assert!(f.bus.connected(ROOT_PORT), "back on with the host");
        assert_ne!(f.read(GINTSTS) & GINT_SRQINT, 0, "SRQINT");
    }

    #[test]
    fn the_latch_takes_enabled_edges_and_a_read_clears_it() {
        let f = h7(true);
        f.connect();
        assert_eq!(f.latch(), 0);
        f.controller.core().set_vbus(false);
        // VbusValid and SessValid fell, SessEnd rose; every edge is enabled
        // out of reset.
        assert_eq!(f.latch(), VBUS_VALID | SESS_VALID | SESS_END);
        assert_eq!(f.ulpi_read(INT_LATCH), VBUS_VALID | SESS_VALID | SESS_END);
        assert_eq!(f.ulpi_read(INT_LATCH), 0, "cleared by the read");

        // Only the rising edge of SessValid enabled, nothing falling.
        f.ulpi_write(IE_RISE, SESS_VALID);
        f.ulpi_write(IE_FALL, 0);
        f.controller.core().set_vbus(true);
        assert_eq!(f.ulpi_read(INT_LATCH), SESS_VALID);
        f.controller.core().set_vbus(false);
        assert_eq!(f.ulpi_read(INT_LATCH), 0, "falling edges are masked");
    }

    #[test]
    fn a_debug_access_starts_no_ulpi_access() {
        let f = h7(true);
        f.connect();
        f.ulpi_write(SCRATCH, 0x11);
        let before = f.read(GPVNDCTL);
        f.controller.core().set_vbus(false);
        let latched = f.latch();
        assert_ne!(latched, 0);
        assert_eq!(f.read_with(GPVNDCTL, MemAttrs::DEBUG), before);
        assert_eq!(f.latch(), latched, "a debug read cleared nothing");
        // A debug write — which could request a latch read — is refused.
        let request = NEWREGREQ | (u32::from(INT_LATCH) << REGADDR_SHIFT);
        assert!(
            f.ops
                .write(GPVNDCTL, &request.to_le_bytes(), MemAttrs::DEBUG)
                .is_err()
        );
        assert_eq!(f.latch(), latched);
        assert_eq!(f.read(GPVNDCTL), before);
    }

    #[test]
    fn without_a_phy_gpvndctl_is_what_it_was() {
        let f = h7(false);
        f.write(
            GPVNDCTL,
            NEWREGREQ | REGWR | (u32::from(SCRATCH) << REGADDR_SHIFT) | 7,
        );
        assert_eq!(f.read(GPVNDCTL), 0);
    }

    #[test]
    fn a_core_reset_keeps_the_phy_and_resets_gpvndctl() {
        let f = h7(true);
        f.ulpi_write(SCRATCH, 0x42);
        f.write(GRSTCTL, RSTCTL_CSRST);
        assert_eq!(f.read(GPVNDCTL), 0);
        assert_eq!(f.ulpi_read(SCRATCH), 0x42, "the PHY is another chip");
    }

    #[test]
    fn the_phy_round_trips_through_a_snapshot() {
        let f = h7(true);
        f.connect();
        f.ulpi_write(SCRATCH, 0x5a);
        f.ulpi_write(OTG_CTRL + 1, 0x01);
        f.ulpi_write(IE_FALL + 2, SESS_END);
        f.controller.core().set_vbus(false);
        let saved = f.snapshot();

        let g = h7(true);
        g.restore(&saved, &Migrations::new()).expect("it loads");
        assert_eq!(g.snapshot(), saved, "an identical state");
        assert_eq!(g.latch(), f.latch());
        assert_eq!(g.ulpi_read(SCRATCH), 0x5a);

        // A core with no PHY refuses a PHY's state rather than dropping it.
        assert!(h7(false).restore(&saved, &Migrations::new()).is_err());
    }

    #[test]
    fn a_v7_snapshot_upgrades_with_the_phy_out_of_reset() {
        let f = h7(true);
        let v8 = f.snapshot();
        let reader = StateReader::new(&v8).unwrap();
        let (_, _, body) = reader.load_raw("dwc2").unwrap();
        // The PHY's length word and its words, and version 9's empty
        // sequence of recorded gate edges after them.
        let phy = 8 + 4 * SAVED_WORDS as usize + 8;
        let mut shape = MachineShape::new();
        shape.add_device("dwc2", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        w.raw_chunk("dwc2", CLASS_NAME, 7, &body[..body.len() - phy])
            .unwrap();
        let v7 = w.to_vec().unwrap();

        let mut steps = Migrations::new();
        super::super::migrations(&mut steps).unwrap();
        let g = h7(true);
        g.ulpi_write(SCRATCH, 0x99);
        g.restore(&v7, &steps).expect("it upgrades");
        assert_eq!(g.ulpi_read(SCRATCH), 0, "the PHY out of reset");
    }
}
